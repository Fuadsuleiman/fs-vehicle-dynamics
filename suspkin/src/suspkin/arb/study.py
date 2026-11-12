"""Parametric anti-roll bar study (``suspkin.arbstudy/1``): bar options given as roll stiffness "at the wheels"
(N·m/deg, the axle roll stiffness the bar adds; the team's MATLAB convention) on an assumed bar geometry. For each
option the bar is sized on the geometry (``kinematics.size_bar_for_target``) and the vehicle's roll-stiffness split,
roll gradients (suspension and body-to-ground with tyres), LLTD, ARB wheel rate in roll, drop-link forces in the load
cases and the drop-link transmission angle over the stated travel are computed (s05, s09).

File format (paths relative to the file)::

    schema: suspkin.arbstudy/1
    axles: {front: corner.yaml, rear: corner.yaml}
    cases: loads.yaml               # optional: vehicle block and load cases (drop-link forces)
    bars: {front: <suspkin.arb/1>, rear: <suspkin.arb/1>}     # geometry; stiffness sized per option
    tube_id_over_od: 0.8            # optional tube option
    options: [{name, front, rear, springs_lbin: [f, r], source}]   # N·m/deg at the wheels; springs lb/in (optional)
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import yaml

from suspkin.arb.kinematics import arb_summary, size_bar_for_target, transmission_placard
from suspkin.arb.model import NMDEG_TO_NMMRAD, ARBError, ARBSpec, arb_from_dict, solid_diameter_for

SCHEMA = "suspkin.arbstudy/1"
LBIN_PER_NMM = 5.7101          # lb/in per N/mm (the team's constant, ulm019_arb_decision.m)


@dataclass
class ARBStudy:
    path: Path
    axles: dict[str, Path]
    cases: Path | None
    bars: dict[str, ARBSpec]
    options: list[dict[str, Any]]
    tube_id_over_od: float = 0.8


def load_arb_study(path: str | Path) -> ARBStudy:
    """Read a ``suspkin.arbstudy/1`` file. Raises ARBError."""
    p = Path(path)
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ARBError(f"{p}: cannot read ({exc})") from exc
    if not isinstance(doc, Mapping) or doc.get("schema") != SCHEMA:
        raise ARBError(f"{p}: schema must be {SCHEMA!r}")
    base = p.parent
    ax = doc.get("axles")
    if not isinstance(ax, Mapping) or set(ax) != {"front", "rear"}:
        raise ARBError(f"{p}: axles must map front and rear to hardpoint files")
    bars = {k: arb_from_dict(v, f"{p}: bars.{k}") for k, v in (doc.get("bars") or {}).items()}
    if not bars or set(bars) - {"front", "rear"}:
        raise ARBError(f"{p}: bars must give front and/or rear")
    opts = doc.get("options") or []
    if not isinstance(opts, list) or not opts:
        raise ARBError(f"{p}: options must be a non-empty list")
    for o in opts:
        if not isinstance(o, Mapping) or "name" not in o:
            raise ARBError(f"{p}: every option needs a name")
        for k in ("front", "rear"):
            v = o.get(k, 0.0)
            if not isinstance(v, (int, float)) or v < 0 or (v > 0 and k not in bars):
                raise ARBError(f"{p}: option {o['name']}: {k} must be >= 0 N·m/deg and needs bars.{k}")
    return ARBStudy(p, {k: base / v for k, v in ax.items()}, base / doc["cases"] if doc.get("cases") else None, bars,
                    [dict(o) for o in opts], float(doc.get("tube_id_over_od", 0.8)))


@dataclass
class OptionResult:
    """One bar option: per axle the sized bar and its ARB numbers, and the vehicle roll numbers (units in names)."""

    name: str
    source: str
    target_front_Nm_per_deg: float
    target_rear_Nm_per_deg: float
    spring_front_N_per_mm: float
    spring_rear_N_per_mm: float
    axle: dict[str, dict[str, float]] = field(default_factory=dict)
    roll: dict[str, float] = field(default_factory=dict)
    drop_link: dict[str, float] = field(default_factory=dict)
    placards: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def run_arb_study(study: ARBStudy, only: Sequence[str] | None = None, travel_mm: tuple[float, float] = (-20.0, 30.0),
                  loads: bool = True, progress: Callable[[int, int, str], None] | None = None) -> list[OptionResult]:
    """Evaluate every option (or ``only`` these names). Per axle: R_A (deg/mm), twist per roll (deg/deg), K_bar
    (N·m/deg at the bar), solid and tube steel diameters, K_φ,ARB closed form and from the vehicle roll solve, ARB
    wheel rate in roll, drop-link transmission angle at design and its minimum over ``travel_mm``; vehicle: roll
    stiffness split, suspension / series / body-to-ground roll gradients, LLTD (``vehicle.static.roll_stiffness``);
    drop-link forces: the largest |N| over the load cases at their case poses (``forces.cases.run_cases`` with the
    bar; a deflected case solves both corners of the axle together, ``arb.loads.deflected_axle_poses``)."""
    from suspkin.forces.cases import axle_from_file, load_cases, run_cases, vehicle_from
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.outputs.pose import solve_pose
    from suspkin.vehicle import build_vehicle
    from suspkin.vehicle.static import roll_stiffness
    if only is not None:
        if isinstance(only, str):
            only = [only]
        names = [o["name"] for o in study.options]
        bad = [n for n in only if n not in names]
        if bad or not only:
            raise ARBError(f"{study.path}: unknown ARB option(s) {bad} (options: {names})" if bad else
                           f"{study.path}: no ARB option selected (options: {names})")
    hfs = {k: load_hardpoints(v) for k, v in study.axles.items()}
    vm0 = build_vehicle(hfs["front"], hfs["rear"], arbs={"front": None, "rear": None})
    cf = load_cases(study.cases) if study.cases is not None else None
    veh_block = dict(cf.vehicle) if cf is not None else {}
    opts = [o for o in study.options if only is None or o["name"] in only]
    out: list[OptionResult] = []
    for n, o in enumerate(opts):
        if progress is not None:
            progress(n, len(opts), f"ARB option {o['name']}")
        sp = o.get("springs_lbin")
        rates = {"front": sp[0] / LBIN_PER_NMM, "rear": sp[1] / LBIN_PER_NMM} if sp else None
        res = OptionResult(o["name"], str(o.get("source", "")), float(o.get("front", 0.0)), float(o.get("rear", 0.0)),
                           rates["front"] if rates else math.nan, rates["rear"] if rates else math.nan)
        vm = vm0
        sized: dict[str, ARBSpec] = {}
        for ax in ("front", "rear"):
            target = float(o.get(ax, 0.0))
            if ax not in study.bars:
                continue
            L, _ = vm0.axle_corners(ax)
            corner = vm0.corners[L]
            T = vm0.track_mm(ax)
            spec_v = study.bars[ax].shifted(vm0.offsets[ax])
            model = corner.model
            if target > 0:
                spec_v = size_bar_for_target(spec_v, model, T, target)
            else:
                spec_v = spec_v.with_stiffness(type(spec_v.stiffness)(0.0, "no bar"))
            s = arb_summary(spec_v, model, T)
            mu_min = s.transmission_deg
            from suspkin.model.corner import build_corner
            sc = build_corner(model.hardpoints)            # wheel-centre driven corner for the travel check
            for z in (travel_mm[0], travel_mm[1]):
                pz = solve_pose(sc, wheel_centre_z=z)
                if pz.ok:
                    from suspkin.arb.kinematics import corner_arb_outputs
                    mu_min = min(mu_min, corner_arb_outputs(spec_v, sc, pz)["arb_transmission_deg"])
            codes, msgs = transmission_placard(mu_min)
            res.placards += [f"{ax}: {m}" for m in msgs]
            st = spec_v.stiffness
            tube = (solid_diameter_for(st.torsion_Nmm_per_rad, st.active_length_mm, st.shear_modulus_MPa,
                                       study.tube_id_over_od) if target > 0 else math.nan)
            res.axle[ax] = {"rate_deg_per_mm": s.rate_deg_per_mm, "twist_per_roll": s.twist_per_roll,
                            "k_bar_Nm_per_deg": s.k_bar_Nm_per_deg, "solid_od_mm": st.od_mm if target > 0 else math.nan,
                            "tube_od_mm": tube, "tube_id_mm": tube * study.tube_id_over_od,
                            "active_length_mm": st.active_length_mm, "k_phi_arb_Nm_per_deg": s.k_phi_Nm_per_deg,
                            "wheel_rate_roll_N_per_mm": s.wheel_rate_roll_N_per_mm,
                            "wheel_rate_one_sided_N_per_mm": s.wheel_rate_one_sided_N_per_mm,
                            "transmission_design_deg": s.transmission_deg, "transmission_min_deg": mu_min,
                            "lever_arm_mm": s.lever_arm_mm, "drop_link_length_mm": s.drop_link_length_mm}
            if target > 0:
                sized[ax] = spec_v
                vm = vm.with_arb(ax, spec_v, shift=False)
        rs = roll_stiffness(vm, veh_block, rates)
        for ax in ("front", "rear"):
            if ax in res.axle:
                res.axle[ax]["k_phi_arb_velocity_Nm_per_deg"] = getattr(rs, f"k_phi_arb_{ax}_velocity_Nmm_per_rad") / \
                    NMDEG_TO_NMMRAD
        res.roll = {"k_phi_front_Nm_per_deg": rs.k_phi_front_Nmm_per_rad / NMDEG_TO_NMMRAD,
                    "k_phi_rear_Nm_per_deg": rs.k_phi_rear_Nmm_per_rad / NMDEG_TO_NMMRAD,
                    "front_share_pct": rs.front_share_pct, "front_share_total_pct": rs.front_share_total_pct,
                    "roll_gradient_suspension_deg_per_g": rs.roll_gradient_suspension_deg_per_g,
                    "roll_gradient_series_deg_per_g": rs.roll_gradient_series_deg_per_g,
                    "roll_gradient_body_ground_deg_per_g": rs.roll_gradient_body_ground_deg_per_g,
                    "lltd_front_pct": rs.lltd_front_pct, "lltd_front_tyres_pct": rs.lltd_front_tyres_pct}
        if loads and cf is not None and sized:
            unshift = {ax: sp_.shifted(-vm0.offsets[ax]) for ax, sp_ in sized.items()}
            axles = {ax: axle_from_file(hfs[ax], rates[ax] if rates else None, unshift.get(ax)) for ax in hfs}
            v = vehicle_from(veh_block, axles)
            run = run_cases(axles, v, cf.cases, None, only_axles=list(sized))
            for r in run.results:
                if r.pose_source == "envelope":          # case poses only (the envelope pairs a moved corner with
                    continue                             # the other side's case pose: a one-sided twist)
                for mf in r.loads.members:
                    if mf.name == "arb_drop_link":
                        key = f"{r.axle}_max_abs_N"
                        if abs(mf.axial_N) > res.drop_link.get(key, -1.0):
                            res.drop_link[key] = abs(mf.axial_N)
                            res.drop_link[f"{r.axle}_case"] = f"{r.case} {r.corner}"   # type: ignore[assignment]
            res.drop_link["failed_solves"] = float(len(run.failed))
        out.append(res)
    return out


__all__ = ["ARBStudy", "LBIN_PER_NMM", "OptionResult", "SCHEMA", "load_arb_study", "run_arb_study"]
