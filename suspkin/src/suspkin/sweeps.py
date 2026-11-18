"""Sweep API: a grid of wheel-centre bump × rack travel, every s02–s05 output per point, as a tidy table
(s12 "Data management" 1d: one row per sweep point, one column per output, units in the column name).

``sweep(corner, bump=(-30, 30, 1), steer=None)`` follows each grid line by Algorithm C continuation from the
design position (bump at zero rack, then rack at each bump), so the assembly branch is kept (s06), then
attaches the exact derivatives of every grid point (s07, ``outputs.pose``). A point the continuation did not
reach is returned with the failure status and NaN outputs, never as a stale point (s12 "Status codes").

The table is a pandas-free ``SweepTable``: a dict of numpy columns plus per-row status and placards, with a
header (tool version, input file and SHA-256, options) for the s12 version stamp and input echo.
"""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin import __version__
from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import CornerHardpoints, HardpointFile, load_hardpoints
from suspkin.outputs.axle import heave_roll_centre
from suspkin.outputs.instant import AntiConfig, anti_config_from_vehicle, anti_outputs, fvic, svic
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.outputs.steering import steer_state
from suspkin.outputs.transmission import TransmissionConfig, transmission_config
from suspkin.solver.continuation import ContinuationOptions, SweepResult, continuation
from suspkin.status import Status

Arr = NDArray[np.float64]

#: column -> unit (s12 1d). Rates are per mm of wheel-centre bump z_W; deg/m = 1000 × deg/mm.
UNITS: dict[str, str] = {
    "bump_mm": "mm", "rack_mm": "mm", "iterations": "-", "residual_inf_mm": "mm", "cond_scaled": "-",
    "wc_x_mm": "mm", "wc_y_mm": "mm", "wc_z_mm": "mm", "cp_x_mm": "mm", "cp_y_mm": "mm", "cp_z_mm": "mm",
    "camber_deg": "deg", "toe_deg": "deg", "steer_deg": "deg", "caster_deg": "deg", "kpi_deg": "deg",
    "caster_wheel_frame_deg": "deg", "kpi_wheel_frame_deg": "deg",
    "scrub_radius_mm": "mm", "trail_mm": "mm", "scrub_radius_locked_mm": "mm", "trail_locked_mm": "mm",
    "spindle_offset_mm": "mm", "hub_offset_x_mm": "mm", "bump_contact_mm": "mm",
    "half_track_change_mm": "mm", "half_track_change_locked_mm": "mm", "half_track_change_wc_mm": "mm",
    "wheel_recession_mm": "mm",
    "bump_camber_deg_per_m": "deg/m", "bump_steer_deg_per_m": "deg/m", "bump_caster_deg_per_m": "deg/m",
    "camber_quadratic_deg_per_m2": "deg/m^2", "toe_quadratic_deg_per_m2": "deg/m^2",
    "swing_arm_slope": "-", "pitch_arm_slope": "-", "recession_rate": "mm/mm",
    "fvic_y_mm": "mm", "fvic_z_mm": "mm", "fvic_at_infinity": "bool", "svic_x_mm": "mm", "svic_z_mm": "mm",
    "svic_at_infinity": "bool",
    "damper_length_mm": "mm", "motion_ratio": "-", "motion_ratio_sq": "-", "dmr_dz_per_m": "1/m",
    "rocker_angle_deg": "deg", "rocker_rate_deg_per_mm": "deg/mm", "pushrod_length_mm": "mm",
    "krc_y_mm": "mm", "krc_z_mm": "mm", "krc_velocity_form_z_mm": "mm", "krc_migration": "mm/mm",
    "anti_braking_pct": "%", "anti_driving_pct": "%", "anti_braking_full_share_pct": "%",
    "anti_driving_full_share_pct": "%",
    "toe_per_rack_deg_per_mm": "deg/mm", "delta_left_deg": "deg", "delta_right_deg": "deg",
    "ackermann_pct": "%", "steering_ratio": "deg/deg",
    "transmission_steer_link_deg": "deg", "transmission_rod_rocker_deg": "deg", "transmission_rod_arm_deg": "deg",
}


@dataclass
class SweepTable:
    """Tidy sweep result: ``columns[name]`` is a float array (one entry per row); ``status`` and ``placards``
    are per row; ``meta`` holds the input echo and version stamp; ``units`` the unit of each column."""

    columns: dict[str, Arr]
    status: list[Status]
    placards: list[str]
    meta: dict[str, Any] = field(default_factory=dict)
    units: dict[str, str] = field(default_factory=lambda: dict(UNITS))
    #: solved coordinates q per row (None for a row that did not solve), for drawing the pose (desktop app)
    q: list[Arr | None] = field(default_factory=list)

    def __len__(self) -> int:
        return len(self.status)

    def __getitem__(self, name: str) -> Arr:
        return self.columns[name]

    @property
    def ok(self) -> bool:
        """True when every row solved."""
        return all(s is Status.OK for s in self.status)

    def row(self, i: int) -> dict[str, Any]:
        """Row i as a dict (status and placards included)."""
        d: dict[str, Any] = {k: float(v[i]) for k, v in self.columns.items()}
        d["status"], d["placards"] = self.status[i].value, self.placards[i]
        return d

    def select(self, **where: float) -> "SweepTable":
        """Rows whose columns equal the given values (e.g. ``select(rack_mm=0.0)``)."""
        mask = np.ones(len(self), bool)
        for k, v in where.items():
            mask &= np.isclose(self.columns[k], v, rtol=0.0, atol=1e-9)
        idx = np.flatnonzero(mask)
        return SweepTable({k: v[idx] for k, v in self.columns.items()}, [self.status[i] for i in idx],
                          [self.placards[i] for i in idx], dict(self.meta), dict(self.units),
                          [self.q[i] for i in idx] if self.q else [])

    def to_csv(self, path: str | Path, digits: int = 12) -> None:
        """Write the table as CSV with a '# key: value' header (s12 golden-file content rule)."""
        names = list(self.columns)
        lines = [f"# {k}: {v}" for k, v in self.meta.items()]
        lines.append("# units: " + ", ".join(f"{n}={self.units.get(n, '')}" for n in names))
        lines.append(",".join(names + ["status", "placards"]))
        for i in range(len(self)):
            vals = []
            for n in names:
                x = float(self.columns[n][i])
                vals.append("NA" if not math.isfinite(x) else f"{x:.{digits}g}")
            vals += [self.status[i].value, '"' + self.placards[i].replace('"', "'") + '"']
            lines.append(",".join(vals))
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_csv(path: str | Path) -> SweepTable:
    """Read a CSV written by ``SweepTable.to_csv`` (used by the golden-file tests)."""
    import csv

    meta: dict[str, Any] = {}
    body: list[str] = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.startswith("# "):
            k, _, v = line[2:].partition(": ")
            meta[k] = v
        else:
            body.append(line)
    rows = list(csv.reader(body))
    head, data = rows[0], rows[1:]
    nums = head[:-2]
    cols = {n: np.array([math.nan if r[i] == "NA" else float(r[i]) for r in data]) for i, n in enumerate(nums)}
    return SweepTable(cols, [Status(r[-2]) for r in data], [r[-1] for r in data], meta)


# ------------------------------------------------------------------------------------------------ input

def _model_of(corner: Any, corner_id: str | None) -> tuple[CornerModel, HardpointFile | None, str]:
    """Accept a YAML path, a HardpointFile, a CornerHardpoints or a CornerModel."""
    if isinstance(corner, CornerModel):
        return corner, None, ""
    hf: HardpointFile | None = None
    src = ""
    if isinstance(corner, (str, Path)):
        src = str(corner)
        hf = load_hardpoints(corner)
        corner = hf
    if isinstance(corner, HardpointFile):
        hf = corner
        cid = corner_id or next((k for k, c in hf.corners.items() if c.side == "left"), next(iter(hf.corners)))
        corner = hf.corners[cid]
    if not isinstance(corner, CornerHardpoints):
        raise TypeError("corner must be a YAML path, HardpointFile, CornerHardpoints or CornerModel")
    return build_corner(corner), hf, src


def _grid(spec: Sequence[float] | None) -> list[float]:
    if spec is None:
        return [0.0]
    a, b, h = (float(x) for x in spec)
    if not all(math.isfinite(x) for x in (a, b, h)):
        raise ValueError(f"a sweep range must be finite numbers, got (start, stop, step) = {(a, b, h)}")
    if h <= 0 or b < a:
        raise ValueError("a sweep range is (start, stop, step) with stop >= start and step > 0")
    n = int(math.floor((b - a) / h + 1e-9))
    vals = sorted({round(a + i * h, 10) for i in range(n + 1)} | ({0.0} if a <= 0.0 <= b else set()))
    return vals


def _follow(model: CornerModel, q0: Arr, driver: str, values: Iterable[float], base: dict[str, float],
            options: ContinuationOptions) -> dict[float, tuple[Arr | None, Status, list[str]]]:
    """Continuation along one driver from base travel (where q0 is solved) to each value; both sides."""
    vals = sorted(set(values))
    out: dict[float, tuple[Arr | None, Status, list[str]]] = {}
    from suspkin.model.corner import driver_param
    from suspkin.solver.paths import LinearPath

    start = {driver_param(d): model.design_driver_values[d] + base.get(d, 0.0) for d in model.drivers}
    path = LinearPath(start, {driver_param(driver): 1.0})
    for side in (+1, -1):
        targets = [v for v in vals if side * v > 0]
        if 0.0 in vals and side > 0:
            out[0.0] = (q0, Status.OK, [])
        if not targets:
            continue
        end = max(targets) if side > 0 else min(targets)
        res: SweepResult = continuation(model.system, q0, path, end, 0.0, targets, options)
        for v in targets:
            pt = res.at(v)
            if pt is not None:
                out[v] = (pt.q, Status.OK, [f"D {w}" for w in pt.warnings])
            else:
                out[v] = (None, res.status, [f"D {res.status.value}: {res.message}"])
    return out


# ------------------------------------------------------------------------------------------------ rows

def _wheel_columns(pose: Pose, c: dict[str, float], anti: AntiConfig | None, axle: str | None) -> list[str]:
    """The wheel-output columns of a solved pose; returns the row's wheel-output placards (a status other than OK,
    e.g. DIVIDE_BY_ZERO: a spin axis nearly vertical or a horizontal steering axis, the affected outputs NaN)."""
    w = pose.wheel()
    plac = [] if w.status is Status.OK else [
        f"D {w.status.value}: wheel outputs (spin axis nearly vertical or steering axis horizontal): the affected "
        "outputs are NaN"]
    r = w.rates
    for k in ("camber_deg", "toe_deg", "steer_deg", "caster_deg", "kpi_deg", "caster_wheel_frame_deg",
              "kpi_wheel_frame_deg", "scrub_radius_mm", "trail_mm", "scrub_radius_locked_mm", "trail_locked_mm",
              "bump_contact_mm", "half_track_change_mm", "half_track_change_locked_mm",
              "half_track_change_wc_mm", "wheel_recession_mm"):
        c[k] = float(getattr(w, k))
    c["spindle_offset_mm"], c["hub_offset_x_mm"] = w.spindle_offset_mm, w.hub_offset_x_mm
    c["wc_x_mm"], c["wc_y_mm"], c["wc_z_mm"] = map(float, w.wheel_centre)
    c["cp_x_mm"], c["cp_y_mm"], c["cp_z_mm"] = map(float, w.contact_point)
    c["bump_camber_deg_per_m"] = 1000.0 * r["camber_per_mm"]
    c["bump_steer_deg_per_m"] = 1000.0 * r["toe_per_mm"]
    c["bump_caster_deg_per_m"] = 1000.0 * r["caster_per_mm"]
    c["camber_quadratic_deg_per_m2"] = 1e6 * r["camber_quadratic"]
    c["toe_quadratic_deg_per_m2"] = 1e6 * r["toe_quadratic"]
    vz = r["contact_point_velocity_z"]
    c["swing_arm_slope"] = r["contact_point_velocity_y"] / vz
    c["pitch_arm_slope"] = r["contact_point_velocity_x"] / vz
    c["recession_rate"] = r["recession_rate"]
    tw = pose.twist()
    vP = tw.velocity_at(w.contact_point)
    for name, ic in (("fvic", fvic(w.contact_point, vP, tw.omega)), ("svic", svic(w.contact_point, vP, tw.omega))):
        a, b = ("y", "z") if name == "fvic" else ("x", "z")
        c[f"{name}_{a}_mm"], c[f"{name}_{b}_mm"] = (math.nan, math.nan) if ic.point is None else map(float, ic.point)
        c[f"{name}_at_infinity"] = float(ic.at_infinity)
    if anti is not None and axle in ("front", "rear"):
        ao = anti_outputs(axle, vP, tw.v_ref, anti)
        c["anti_braking_pct"], c["anti_driving_pct"] = ao.braking_pct, ao.driving_pct
        c["anti_braking_full_share_pct"] = ao.braking_full_share_pct
        c["anti_driving_full_share_pct"] = ao.driving_full_share_pct
    if "rack_travel" in pose.qd:
        c["toe_per_rack_deg_per_mm"] = pose.wheel("rack_travel").rates["toe_per_mm"]
    return plac


def _motion_columns(pose: Pose, c: dict[str, float]) -> None:
    mo = motion_outputs(pose.model, pose.q, pose.bump(), pose.qdd)
    c["damper_length_mm"], c["motion_ratio"], c["motion_ratio_sq"] = (mo.damper_length_mm, mo.motion_ratio,
                                                                     mo.motion_ratio_sq)
    c["dmr_dz_per_m"] = 1000.0 * mo.dmr_dz_per_mm
    c["rocker_angle_deg"], c["rocker_rate_deg_per_mm"] = mo.rocker_angle_deg, mo.rocker_rate_deg_per_mm
    c["pushrod_length_mm"] = mo.pushrod_length_mm


def _damper_limits(hf: HardpointFile | None) -> tuple[float, float] | None:
    """(bump, rebound) damper travel from static, mm, from the file's vehicle block (``damper_travel_mm``, or
    ``damper_stroke_mm`` with ``damper_compressed_at_design_mm``; per axle)."""
    if hf is None:
        return None
    # the same source as the travel (suspkin.travel): damper_travel_mm, or the stroke and its design position
    from suspkin.travel import damper_available
    av = damper_available(hf.vehicle or {}, hf.axle)
    return None if av is None else (av[0], av[1])


def _travel_placard(c: dict[str, float], model: CornerModel, limits: tuple[float, float] | None) -> list[str]:
    """s11 placard C (limits of operation): the damper is beyond its stated bump or rebound travel."""
    if limits is None or not math.isfinite(c.get("damper_length_mm", math.nan)):
        return []
    d0 = model.system.state(model.q0).sc("s_d")
    comp = d0 - c["damper_length_mm"]
    if comp > limits[0]:
        return [f"C damper compressed {comp:.1f} mm, beyond the stated bump travel {limits[0]:g} mm"]
    if -comp > limits[1]:
        return [f"C damper extended {-comp:.1f} mm, beyond the stated rebound travel {limits[1]:g} mm"]
    return []


def _transmission_columns(pose: Pose, c: dict[str, float], cfg: TransmissionConfig) -> list[str]:
    """Transmission-angle channels (deg) and their s11 'D' placards (outputs.transmission, s12 placards)."""
    rep = pose.transmission(cfg)
    c.update(rep.channels())
    return [f"D {m}" for m in rep.messages]


def _anti_config(hf: HardpointFile | None, anti: AntiConfig | None | bool) -> AntiConfig | None:
    if isinstance(anti, AntiConfig):
        return anti
    if anti is False or hf is None:
        return None
    return anti_config_from_vehicle(hf.vehicle)


def sweep(corner: Any, bump: Sequence[float] | None = (-30.0, 30.0, 1.0), steer: Sequence[float] | None = None,
          corner_id: str | None = None, anti: AntiConfig | None | bool = None,
          options: ContinuationOptions | None = None, transmission: TransmissionConfig | None = None,
          progress: Any = None) -> SweepTable:
    """Sweep a corner over wheel-centre bump × rack travel and return every output per grid point.

    Parameters
    ----------
    corner : YAML path, ``HardpointFile``, ``CornerHardpoints`` or ``CornerModel`` (left template).
    bump : (start, stop, step) of wheel-centre travel z_W in mm (inclusive; 0 is always added if in range).
    steer : (start, stop, step) of rack travel in mm (positive toward +y), or None for no steer; needs a rack.
    corner_id : corner of a file (default: the first left corner).
    anti : an ``AntiConfig``; None builds one from the file's vehicle block (``anti_config_from_vehicle``: CG height,
        wheelbase, ``brake_reaction`` / ``drive_reaction`` / ``drive``, the brake and drive shares; without layout keys
        brakes outboard, rear drive outboard = hub motors); False disables the anti columns.
    transmission : transmission-angle placard thresholds; None takes them from the file's vehicle block
        (``transmission_angle_warning_deg`` / ``transmission_angle_critical_deg``), else the DEFAULT 20° / 10°.

    Returns a ``SweepTable`` (rows ordered by rack, then bump). ``placards`` carry the s11 codes: D for a
    solver failure, condition-number placard or transmission-angle placard (TRANSMISSION_WARNING /
    TRANSMISSION_CRITICAL, ``outputs.transmission``), C when the damper is beyond the file's stated travel. Rack-dependent columns: toe per mm of rack;
    for a symmetric steer grid also δ_L, δ_R, Ackermann % and steering ratio (s04, axle of mirrored
    template). The kinematic RC columns (symmetric heave) are filled on the zero-rack rows.
    Never raises on a solver failure (s12): failed points carry the status and NaN outputs.
    ``progress(i, n, label)`` (optional) is called once per grid point while the derivatives are attached; an
    exception it raises (the app layer's cancellation) propagates.
    """
    model, hf, src = _model_of(corner, corner_id)
    o = options or ContinuationOptions(h0=2.0, h_max=5.0)
    bumps, racks = _grid(bump), _grid(steer)
    if steer is not None and "rack_travel" not in model.drivers:
        raise ValueError("steer sweep needs a corner with a rack")
    if "wheel_centre_z" not in model.drivers:
        raise ValueError("sweep() drives the wheel-centre height; build the corner with the default drivers")
    axle = hf.axle if hf is not None else None
    anti_cfg = _anti_config(hf, anti)
    tcfg = transmission or transmission_config(hf.vehicle if hf is not None else None, source="vehicle block")
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    states: dict[tuple[float, float], tuple[Arr | None, Status, list[str]]] = {}
    for z in bumps:
        qz, st, warn = line[z]
        if qz is None or "rack_travel" not in model.drivers or racks == [0.0]:
            for r in racks:
                states[(z, r)] = (qz, st, warn) if r == 0.0 else (None, st, warn)
            continue
        for r, v in _follow(model, qz, "rack_travel", racks, {"wheel_centre_z": z}, o).items():
            states[(z, r)] = v
    poses: dict[tuple[float, float], Pose] = {}
    for n_done, (key, (q, st, _)) in enumerate(states.items()):
        if progress is not None:
            progress(n_done, len(states), f"bump {key[0]:g} rack {key[1]:g}")
        if q is not None:
            trav = {"wheel_centre_z": key[0]}
            if "rack_travel" in model.drivers:
                trav["rack_travel"] = key[1]
            poses[key] = solve_pose(model, q, **trav)
    meta = {"tool": f"suspkin {__version__}", "input": src or "<object>",
            "input_sha256": hashlib.sha256(Path(src).read_bytes()).hexdigest() if src else "",
            "corner": model.hardpoints.corner_id, "drivers": ",".join(model.drivers),
            "bump": f"{bump}", "steer": f"{steer}", "axle": axle or "",
            "anti": "none" if anti_cfg is None else "; ".join(anti_outputs(axle or "front", np.array([0, 0, 1.0]),
                                                                           np.array([0, 0, 1.0]),
                                                                           anti_cfg).assumptions),
            "conventions": "ISO 8855 (x fwd, y left, z up), left-wheel template, toe-in +, camber - top in, "
                           "MR = damper compression / wheel-centre bump",
            "placards": "s11 codes: C = outside the limits of operation (damper travel), D = solver warning or "
                        "failure (status, condition number, transmission angle)",
            "transmission_angle_placard": tcfg.label}
    return _assemble(model, racks, bumps, states, poses, anti_cfg, axle, hf, meta, tcfg)


def _assemble(model: CornerModel, racks: list[float], bumps: list[float], states: dict, poses: dict,
              anti: AntiConfig | None, axle: str | None, hf: HardpointFile | None,
              meta: dict[str, Any], tcfg: TransmissionConfig | None = None) -> SweepTable:
    rows: list[dict[str, float]] = []
    status: list[Status] = []
    plac: list[str] = []
    qs: list[Arr | None] = []
    travel_limits = _damper_limits(hf)
    L = hf.vehicle_value("wheelbase_mm") if hf else None
    cfac = hf.vehicle_value("c_factor_mm_per_rev") if hf else None
    for r in racks:
        for z in bumps:
            c: dict[str, float] = {"bump_mm": z, "rack_mm": r}
            q, st, warn = states[(z, r)]
            pose = poses.get((z, r))
            if pose is not None and not pose.ok:
                st, warn = pose.status, warn + [f"D {pose.status.value}: {pose.message}"]
            if pose is not None and pose.ok:
                c.update(iterations=float(pose.iterations), residual_inf_mm=float(pose.residual_inf),
                         cond_scaled=float(pose.cond_scaled))
                warn = warn + _wheel_columns(pose, c, anti, axle)
                _motion_columns(pose, c)
                warn = warn + _transmission_columns(pose, c, tcfg or TransmissionConfig())
                warn = warn + _travel_placard(c, model, travel_limits)
                if r == 0.0:
                    h = heave_roll_centre(model, z, pose)
                    c["krc_y_mm"], c["krc_z_mm"] = h.krc.y, h.krc.z
                    c["krc_velocity_form_z_mm"], c["krc_migration"] = h.z_velocity_form_mm, h.migration_dz_per_mm
                mirror = poses.get((z, -r))
                if mirror is not None and mirror.ok and "rack_travel" in model.drivers:
                    s = steer_state(model, r, z, L, cfac, poses=(pose, mirror))
                    c["delta_left_deg"], c["delta_right_deg"] = s.delta_left_deg, s.delta_right_deg
                    c["ackermann_pct"], c["steering_ratio"] = s.ackermann_pct, s.steering_ratio
            rows.append(c)
            status.append(st)
            plac.append("; ".join(warn))
            qs.append(None if pose is None or not pose.ok else np.asarray(pose.q, float).copy())
    names = [n for n in UNITS if any(n in rw for rw in rows)]
    cols = {n: np.array([rw.get(n, math.nan) for rw in rows], dtype=float) for n in names}
    return SweepTable(cols, status, plac, meta, q=qs)
