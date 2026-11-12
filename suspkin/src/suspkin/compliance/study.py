"""Compliance study of a car (``suspkin.compliance/1``): per axle the K&C-style compliance coefficients, the deflection
screw, the per-element ranking of compliance steer, the stiffness each element needs to meet a target, and the
kinematic + compliant curves of the load cases (s09; ``compliance.corner``).

File format (paths relative to the file)::

    schema: suspkin.compliance/1
    axles: {front: corner.yaml, rear: corner.yaml}
    cases: loads.yaml                   # optional: load cases for the combined curves (and the vehicle block)
    hold: wheel_centre_z                # K&C rig: wheel-centre height held (default)
    target_steer_deg_per_kN: 0.1        # design guide
    bump_mm: [-20, -10, 0, 10, 20, 30]  # poses of the combined curves
    elements: {...}                     # compliance.model.spec_from_dict; every value an assumption
    axle_elements: {front: {...}}       # optional per-axle overrides of elements

Load conventions (left template, vehicle axes): "Fy inboard" is a lateral force toward the car centre at the disc
contact point (the outer wheel's cornering force); "Fx braking" a rearward force at the contact point reacted by an
outboard brake (spin torque on the upright); "Mz" an aligning moment about +z at the contact point (N·m). Toe-in and
camber top-out positive (s01), per kN or per N·m.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml

from suspkin.compliance.corner import CompliantCorner, cartesian_compliance
from suspkin.compliance.generic import AxleCompliance as _AxleLevel, compliant_corner
from suspkin.compliance.model import ComplianceError, CompliantSpec, spec_from_dict
from suspkin.forces.structure import PatchLoad, TorqueReaction
from suspkin.status import Status

SCHEMA = "suspkin.compliance/1"
UNIT_LOADS = {"fy_inboard": PatchLoad((0.0, -1000.0, 0.0)),
              "fx_braking": PatchLoad((-1000.0, 0.0, 0.0), fx_brake=-1000.0),
              "mz": PatchLoad((0.0, 0.0, 0.0), (0.0, 0.0, 1000.0))}


def lateral_steer_effect(axle: str, steer_fy_inboard_deg_per_kN: float) -> str:
    """Handling sense of the lateral-force compliance steer of an axle: 'understeer', 'oversteer' or 'neutral'.

    "Fy inboard" is the outer wheel's cornering force (toward the turn centre). Toe-in (+, s01) of the outer wheel
    turns its heading toward the car centreline, i.e. toward the inside of the turn, so the wheel steers INTO the
    turn (on the inner wheel the outboard force gives toe-out, again into the turn). Front wheels steering into the
    turn add to the driver's steer: compliance oversteer; rear wheels steering into the turn follow the front:
    compliance understeer (the usual lateral-force compliance-steer sense: front wheels steering out of the turn
    is understeer)."""
    if not math.isfinite(steer_fy_inboard_deg_per_kN) or steer_fy_inboard_deg_per_kN == 0.0:
        return "neutral"
    into_turn = steer_fy_inboard_deg_per_kN > 0.0
    if axle == "front":
        return "oversteer" if into_turn else "understeer"
    if axle == "rear":
        return "understeer" if into_turn else "oversteer"
    raise ValueError(f"axle must be front or rear, got {axle!r}")


@dataclass
class ComplianceStudy:
    path: Path
    axles: dict[str, Path]
    cases: Path | None
    hold: str | None
    target: float
    bump_mm: list[float]
    specs: dict[str, CompliantSpec]
    assumptions: list[str] = field(default_factory=list)


def load_compliance_study(path: str | Path) -> ComplianceStudy:
    """Read a ``suspkin.compliance/1`` file. Raises ComplianceError."""
    p = Path(path)
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ComplianceError(f"{p}: cannot read ({exc})") from exc
    if not isinstance(doc, Mapping) or doc.get("schema") != SCHEMA:
        raise ComplianceError(f"{p}: schema must be {SCHEMA!r}")
    ax = doc.get("axles")
    if not isinstance(ax, Mapping) or not ax or set(ax) - {"front", "rear"}:
        raise ComplianceError(f"{p}: axles must map front and/or rear to hardpoint files")
    base = p.parent
    hold = doc.get("hold", "wheel_centre_z")
    if hold not in ("wheel_centre_z", None, "none"):
        raise ComplianceError(f"{p}: hold must be wheel_centre_z or none")
    el = doc.get("elements") or {}
    specs = {}
    for a in ax:
        merged = dict(el)
        merged.update((doc.get("axle_elements") or {}).get(a, {}) or {})
        specs[a] = spec_from_dict(merged, f"{p}: elements ({a})")
    t = doc.get("target_steer_deg_per_kN", 0.1)
    if not isinstance(t, (int, float)) or t <= 0:
        raise ComplianceError(f"{p}: target_steer_deg_per_kN must be > 0")
    return ComplianceStudy(p, {k: base / v for k, v in ax.items()}, base / doc["cases"] if doc.get("cases") else None,
                           None if hold in (None, "none") else hold, float(t),
                           [float(z) for z in doc.get("bump_mm", [-20, -10, 0, 10, 20, 30])], specs,
                           [str(a) for a in el.get("assumptions", []) or []])


@dataclass
class AxleCompliance:
    """One axle's results (units in the names; per kN and per N·m of the UNIT_LOADS)."""

    axle: str
    coefficients: dict[str, float] = field(default_factory=dict)
    screw_fy: dict[str, Any] = field(default_factory=dict)
    ranking: dict[str, dict[str, float]] = field(default_factory=dict)   # load -> element -> deg per kN
    required: dict[str, dict[str, dict[str, float]]] = field(default_factory=dict)  # load -> element -> {...}
    curves: dict[str, dict[str, list[float]]] = field(default_factory=dict)
    cartesian_compliance: list[list[float]] = field(default_factory=list)
    bump_mm: list[float] = field(default_factory=list)
    status: str = Status.OK.value
    placards: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _element_rate(cc: CompliantCorner, name: str) -> float:
    """Current rate of an element or part (N/mm): 1/c for a member part, the largest eigenvalue of a node spring."""
    for e in cc.elements:
        if e.kind == "member":
            for nm, c in e.parts:
                if nm == name:
                    return 1.0 / c
        elif e.name == name:
            return float(np.linalg.eigvalsh(e.K).max()) if e.kind == "node" else 1.0 / e.c
    return math.nan


def axle_compliance(model: Any, q: Any, spec: CompliantSpec, spring_rate: float, hold: str | None, target: float,
                    axle: str = "") -> AxleCompliance:
    """Coefficients, screw, ranking and required stiffness at one pose of a left-template corner."""
    cc = compliant_corner(model, q, spec, hold=hold, spring_rate=spring_rate)   # any topology (parity 2)
    out = AxleCompliance(axle)
    for key, ld in UNIT_LOADS.items():
        d = cc.solve_linear(ld, TorqueReaction())
        if not d.ok:
            out.status = d.status.value
            out.placards.append(f"{key}: {d.status.value}")
        unit = "per_kN" if key != "mz" else "per_Nm"     # mz unit load is 1 N·m
        out.coefficients[f"steer_{key}_deg_{unit}"] = d.toe_deg
        out.coefficients[f"camber_{key}_deg_{unit}"] = d.camber_deg
        out.coefficients[f"wc_{key}_x_mm_{unit}"], out.coefficients[f"wc_{key}_y_mm_{unit}"], \
            out.coefficients[f"wc_{key}_z_mm_{unit}"] = (float(v) for v in d.wc_mm)
        if key == "fy_inboard":
            out.coefficients["lateral_stiffness_patch_N_per_mm"] = 1000.0 / abs(float(d.patch_mm[1]))
            out.screw_fy = {"e_hat": d.screw.e_hat.tolist(), "point_mm": d.screw.r.tolist(),
                            "pitch_mm_per_rad": d.screw.pitch, "angle_deg_per_kN": d.screw.h_deg}
        rk = cc.contributions(ld, "toe")
        out.ranking[key] = dict(sorted(rk.items(), key=lambda kv: -abs(kv[1])))
    for key in ("fy_inboard", "fx_braking"):
        total = abs(out.coefficients[f"steer_{key}_deg_per_kN"])
        req: dict[str, dict[str, float]] = {}
        for nm, share in out.ranking[key].items():
            rate = _element_rate(cc, nm)
            f = abs(share) / target
            req[nm] = {"share_deg_per_kN": share, "rate_N_per_mm": rate, "factor_alone": f,
                       "rate_alone_N_per_mm": rate * f if f > 1 else rate}
        req["_all_elements_together"] = {"share_deg_per_kN": total, "rate_N_per_mm": math.nan,
                                         "factor_alone": total / target, "rate_alone_N_per_mm": math.nan}
        out.required[key] = req
    out.cartesian_compliance = cartesian_compliance(cc).tolist()
    return out


def axle_level_compliance(model: Any, q: Any, spec: CompliantSpec, rates: Mapping[str, float], hold: str | None,
                          target: float, axle: str = "") -> AxleCompliance:
    """Compliance of a solid axle or twist beam (``compliance.generic.AxleCompliance``): each UNIT_LOAD on the left
    wheel alone (the K&C single-wheel input), the left wheel's coefficients with the corner keys, the right wheel's
    response with a ``_R`` suffix (the coupling through the axle), the Maxwell-Mohr ranking of the left wheel's
    toe, the required stiffness and the left wheel's 6 × 6 Cartesian compliance; plus the lateral force on both
    wheels together (``steer_fy_both_deg_per_kN_L`` / ``_R``)."""
    ac = _AxleLevel(model, q, spec, rates, hold=hold)
    out = AxleCompliance(axle)
    for key, ld in UNIT_LOADS.items():
        r = ac.solve_linear({"left": ld}, TorqueReaction())
        d, dr = r["left"], r["right"]
        if not d.ok:
            out.status = d.status.value
            out.placards.append(f"{key}: {d.status.value}")
        unit = "per_kN" if key != "mz" else "per_Nm"
        out.coefficients[f"steer_{key}_deg_{unit}"] = d.toe_deg
        out.coefficients[f"camber_{key}_deg_{unit}"] = d.camber_deg
        out.coefficients[f"steer_{key}_deg_{unit}_R"] = dr.toe_deg
        out.coefficients[f"camber_{key}_deg_{unit}_R"] = dr.camber_deg
        out.coefficients[f"wc_{key}_x_mm_{unit}"], out.coefficients[f"wc_{key}_y_mm_{unit}"], \
            out.coefficients[f"wc_{key}_z_mm_{unit}"] = (float(v) for v in d.wc_mm)
        if key == "fy_inboard":
            out.coefficients["lateral_stiffness_patch_N_per_mm"] = 1000.0 / abs(float(d.patch_mm[1]))
            out.screw_fy = {"e_hat": d.screw.e_hat.tolist(), "point_mm": d.screw.r.tolist(),
                            "pitch_mm_per_rad": d.screw.pitch, "angle_deg_per_kN": d.screw.h_deg}
        rk = ac.contributions({"left": ld}, "left", "toe", TorqueReaction())
        out.ranking[key] = dict(sorted(rk.items(), key=lambda kv: -abs(kv[1])))
    both = ac.solve_linear({"left": UNIT_LOADS["fy_inboard"], "right": PatchLoad((0.0, -1000.0, 0.0))})
    out.coefficients["steer_fy_both_deg_per_kN_L"] = both["left"].toe_deg
    out.coefficients["steer_fy_both_deg_per_kN_R"] = both["right"].toe_deg
    for key in ("fy_inboard", "fx_braking"):
        total = abs(out.coefficients[f"steer_{key}_deg_per_kN"])
        req: dict[str, dict[str, float]] = {}
        for nm, share in out.ranking[key].items():
            rate = _element_rate(ac, nm)
            f = abs(share) / target
            req[nm] = {"share_deg_per_kN": share, "rate_N_per_mm": rate, "factor_alone": f,
                       "rate_alone_N_per_mm": rate * f if f > 1 else rate}
        req["_all_elements_together"] = {"share_deg_per_kN": total, "rate_N_per_mm": math.nan,
                                         "factor_alone": total / target, "rate_alone_N_per_mm": math.nan}
        out.required[key] = req
    out.cartesian_compliance = ac.cartesian_compliance("left").tolist()
    out.placards.append("axle-level topology: single-wheel K&C inputs on the left wheel (coupling to the right in "
                        "the _R coefficients); no combined curves")
    return out


def combined_curves(axle: Any, spec: CompliantSpec, hold: str | None, loads: Mapping[str, tuple[PatchLoad, str]],
                    bumps: Sequence[float]) -> dict[str, dict[str, list[float]]]:
    """Kinematic and kinematic + compliant toe and camber over ``bumps`` for each case load {case: (load in the
    vehicle frame of the side, side)}: at each wheel-centre travel the rigid pose, then the linear compliant
    deflection under the case load with the wheel-centre height held (K&C convention)."""
    from suspkin.outputs.pose import solve_pose
    m = axle.model
    res: dict[str, dict[str, list[float]]] = {}
    poses = {}
    for z in bumps:
        p = solve_pose(m, wheel_centre_z=z)
        poses[z] = p
    for case, (ld, side) in loads.items():
        tl = ld.mirrored() if side == "right" else ld
        d = {"toe_kinematic_deg": [], "toe_total_deg": [], "camber_kinematic_deg": [], "camber_total_deg": []}
        for z in bumps:
            p = poses[z]
            if not p.ok:
                for k in d:
                    d[k].append(math.nan)
                continue
            w = p.wheel()
            cc = compliant_corner(m, p.q, spec, hold=hold, spring_rate=axle.spring_rate)
            df = cc.solve_linear(tl, TorqueReaction())
            d["toe_kinematic_deg"].append(float(w.toe_deg))
            d["camber_kinematic_deg"].append(float(w.camber_deg))
            d["toe_total_deg"].append(float(w.toe_deg) + df.toe_deg)
            d["camber_total_deg"].append(float(w.camber_deg) + df.camber_deg)
        res[case] = d
    return res


def run_compliance_study(st: ComplianceStudy, axles: Sequence[str] | None = None, curves: bool = True,
                         progress: Callable[[int, int, str], None] | None = None) -> dict[str, AxleCompliance]:
    """Every axle of the study (or ``axles``): coefficients at design and, with ``curves`` and a cases file, the
    combined curves of each case on the axle's two corners (left and right loads, both on the left template)."""
    from suspkin.forces.cases import axle_from_file, load_cases, tyre_loads, vehicle_from
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.outputs.pose import solve_pose
    if axles is not None:
        if isinstance(axles, str):
            axles = [axles]
        bad = [a for a in axles if a not in st.axles]
        if bad or not axles:
            raise ComplianceError(f"{st.path}: unknown axle(s) {bad} (study axles: {list(st.axles)})" if bad else
                                  f"{st.path}: no axle selected (study axles: {list(st.axles)})")
    use = [a for a in st.axles if axles is None or a in axles]
    from suspkin.forces.axle_loads import axle_from_axle_file
    from suspkin.vehicle.model import is_axle_file
    level = {a for a, p in st.axles.items() if is_axle_file(p)}          # solid axles, twist beams (parity 2)
    ax_objs = {a: (axle_from_axle_file(p, name=a) if a in level else axle_from_file(load_hardpoints(p)))
               for a, p in st.axles.items()}
    cf = load_cases(st.cases) if (curves and st.cases is not None) else None
    out: dict[str, AxleCompliance] = {}
    for n, a in enumerate(use):
        if progress is not None:
            progress(n, len(use), f"compliance {a}")
        ax = ax_objs[a]
        if a in level:
            from suspkin.topology.axle import solve_axle
            p0 = solve_axle(ax.model)
            out[a] = axle_level_compliance(ax.model, p0.q, st.specs[a], ax.spring_rates, st.hold, st.target, a)
            continue
        p0 = solve_pose(ax.model)
        r = axle_compliance(ax.model, p0.q, st.specs[a], ax.spring_rate, st.hold, st.target, a)
        if cf is not None and len(ax_objs) == 2:
            v = vehicle_from(cf.vehicle, ax_objs)
            loads: dict[str, tuple[PatchLoad, str]] = {}
            for case in cf.cases:
                if case.factors:
                    continue                          # impacts: single-wheel ratios, not a K&C load
                tl = tyre_loads(v, case, {cid: (a, sd) for cid, sd in ax.corners.items()})
                for cid, t in tl.items():
                    loads[f"{case.name} {cid}"] = (t.load, t.side)
            r.curves = combined_curves(ax, st.specs[a], st.hold, loads, st.bump_mm)
            r.bump_mm = list(st.bump_mm)
        out[a] = r
    return out


def compliance_run_arrays(res: Mapping[str, AxleCompliance]) -> dict[str, Any]:
    """RunResult layout: scalars per axle (dims ['axle']), ranking per axle and element (dims ['axle', 'element']),
    curves per axle, case and bump (dims ['axle', 'case', 'bump'])."""
    axles = list(res)
    outputs: dict[str, np.ndarray] = {}
    dims: dict[str, list[str]] = {}
    keys = sorted({k for r in res.values() for k in r.coefficients})
    for k in keys:
        outputs[f"compliance.{k}"] = np.array([res[a].coefficients.get(k, math.nan) for a in axles])
        dims[f"compliance.{k}"] = ["axle"]
    elements = sorted({e for r in res.values() for e in r.ranking.get("fy_inboard", {})})
    for load in UNIT_LOADS:
        arr = np.full((len(axles), len(elements)), np.nan)
        for i, a in enumerate(axles):
            for j, e in enumerate(elements):
                arr[i, j] = res[a].ranking.get(load, {}).get(e, np.nan)
        outputs[f"compliance.share_{load}_deg"] = arr
        dims[f"compliance.share_{load}_deg"] = ["axle", "element"]
    for load in ("fy_inboard", "fx_braking"):
        for q in ("factor_alone", "rate_N_per_mm", "rate_alone_N_per_mm"):
            arr = np.full((len(axles), len(elements)), np.nan)
            for i, a in enumerate(axles):
                for j, e in enumerate(elements):
                    arr[i, j] = res[a].required.get(load, {}).get(e, {}).get(q, np.nan)
            outputs[f"compliance.required_{load}_{q}"] = arr
            dims[f"compliance.required_{load}_{q}"] = ["axle", "element"]
    cases = sorted({c for r in res.values() for c in r.curves})
    bumps: list[float] = []
    labels = {"axle": axles, "element": elements, "case": cases}
    if cases:
        n_b = max(len(next(iter(r.curves.values()))["toe_total_deg"]) for r in res.values() if r.curves)
        for q in ("toe_kinematic_deg", "toe_total_deg", "camber_kinematic_deg", "camber_total_deg"):
            arr = np.full((len(axles), len(cases), n_b), np.nan)
            for i, a in enumerate(axles):
                for j, c in enumerate(cases):
                    if c in res[a].curves:
                        arr[i, j, :] = res[a].curves[c][q]
            outputs[f"compliance.curve_{q}"] = arr
            dims[f"compliance.curve_{q}"] = ["axle", "case", "bump"]
        bumps = next(r.bump_mm for r in res.values() if r.curves)[:n_b]
    status = [res[a].status for a in axles]
    return {"outputs": outputs, "dims": dims, "axes": {"axle": list(range(len(axles))), "element":
                                                       list(range(len(elements))), "case": list(range(len(cases))),
                                                       "bump": bumps},
            "labels": labels, "status": status, "placards": ["; ".join(res[a].placards) for a in axles],
            "meta": {"screw_fy": {a: res[a].screw_fy for a in axles},
                     "cartesian_compliance_wc": {a: res[a].cartesian_compliance for a in axles},
                     "conventions": "left template; toe-in and camber top-out positive; per kN of the UNIT_LOADS "
                                    "(Fy inboard at the contact point, Fx braking at the contact point with an "
                                    "outboard brake) and per N·m of Mz; wheel-centre height held (K&C)"}}


__all__ = ["AxleCompliance", "ComplianceStudy", "SCHEMA", "UNIT_LOADS", "axle_compliance", "axle_level_compliance",
           "combined_curves",
           "lateral_steer_effect",
           "compliance_run_arrays", "load_compliance_study", "run_compliance_study"]
