"""A solid axle or twist beam as one end of the vehicle (docs/build_notes_parity.md §6): the axle under a body motion
(heave, roll, pitch about a reference point, rigid tyres on flat ground, s01 signs as ``vehicle.VehicleMotion``), and
the roll-stiffness split of a mixed car (s05).

Body motion → axle pose (D40's construction, applied to an axle file): with R = R_y(θ) R_x(φ) about the reference
point c on the design ground (axle-file frame, z = 0 the ground) and the body raised by h, the ground seen from the
body is n_B = Rᵀ e_z, d_B = n_B·c − h. The axle's heave and roll drivers are replaced by the s06 geometric
contact-point driver of each wheel on that plane (``GroundContact``, D37), so both wheels stand on the ground; the
solved pose is then expressed as the axle's own (heave, roll) travel and evaluated by ``axle_outputs`` (exact
velocity columns), so the axle's roll centre, roll steer, camber and toe follow the vehicle motion. Pitch enters
through the plane's slope at the axle (a rear axle at x = −L/2 from a mid-wheelbase reference rises in nose-down
pitch). Steering a solid axle is not modelled (listed in the gaps).

``mixed_roll_split(front, rear)`` takes two ``forces.cases.Axle`` (a corner axle or an axle-level one,
``forces.axle_loads.axle_from_axle_file``), so a MacPherson front with a twist-beam rear or a double wishbone with a
four-link rear gets its roll-stiffness split, the roll gradient W_s h₂/(K_f + K_r − W_s h₂) and the lateral load
transfer by s05 with each axle's own kinematic roll centre and roll stiffness (springs, leaf rates, beam torsion,
ARB).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping

import numpy as np

from suspkin.solver.constraints import GroundContact, LinearDriver
from suspkin.solver.newton import solve_position
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status

EZ = np.array([0.0, 0.0, 1.0])


def ground_in_body(heave_mm: float, roll_deg: float, pitch_deg: float, ref: Any = (0.0, 0.0, 0.0)) -> tuple[Any, float]:
    """(n_B, d_B) of the flat ground seen from the body for a body motion about ``ref`` (on the design ground)."""
    phi, th = math.radians(roll_deg), math.radians(pitch_deg)
    Rx = np.array([[1, 0, 0], [0, math.cos(phi), -math.sin(phi)], [0, math.sin(phi), math.cos(phi)]])
    Ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
    R = Ry @ Rx
    n = R.T @ EZ
    c = np.asarray(ref, float)
    return n, float(n @ c - c[2] - heave_mm)


@dataclass
class AxleEndPose:
    """The axle at a body motion: the axle's own pose (``topology.axle.AxlePose`` with its velocity columns), its
    ``axle_outputs`` channels, the ground (n_B, d_B) and the contact residuals (mm)."""

    motion: dict[str, float]
    pose: Any
    outputs: dict[str, float]
    ground: tuple[Any, float]
    status: Status
    message: str = ""

    @property
    def ok(self) -> bool:
        return self.status is Status.OK


def _contact_system(model: Any, n: Any, d: float) -> tuple[ConstraintSystem, dict[str, float]]:
    S = model.system
    p = dict(model.p0)
    cons = [c for c in S.constraints if not (isinstance(c, LinearDriver) and c.target_param in ("drv:heave", "drv:roll"))]
    for s in ("L", "R"):
        names = (f"gnd:nx_{s}", f"gnd:ny_{s}", f"gnd:nz_{s}")
        for k, v in zip(names, n):
            p[k] = float(v)
        p[f"gnd:d_{s}"], p[f"gnd:R_{s}"] = d, model.loaded_radius
        cons.append(GroundContact(f"WC_{s}", f"SP_{s}", names, f"gnd:d_{s}", f"gnd:R_{s}",
                                  label=f"ground contact {s} (vehicle)"))
    return ConstraintSystem(S.points, S.scalars, S.fixed, cons, p, list(S.signature),
                            upright_keys=S.upright_keys), p


def axle_end_pose(model: Any, heave_mm: float = 0.0, roll_deg: float = 0.0, pitch_deg: float = 0.0,
                  ref: Any = (0.0, 0.0, 0.0), steps: int = 8) -> AxleEndPose:
    """The axle (``topology.axle.AxleModel``) under a body motion (module docstring): heave + body up, roll + right
    side down, pitch + nose down, about ``ref`` (mm, axle-file frame; a rear axle in a car with a mid-wheelbase
    reference has ref = (L/2, 0, 0)). The contact solve is stepped from design in ``steps`` increments (s06
    continuation by parameter steps). Never raises."""
    from suspkin.topology.axle import axle_outputs, solve_axle
    motion = {"heave_mm": heave_mm, "roll_deg": roll_deg, "pitch_deg": pitch_deg}
    q = np.asarray(model.q0, float)
    n = d = None
    for k in range(1, steps + 1):
        t = k / steps
        n, d = ground_in_body(t * heave_mm, t * roll_deg, t * pitch_deg, ref)
        S, p = _contact_system(model, n, d)
        r = solve_position(S, q, p)
        if not r.ok:
            return AxleEndPose(motion, None, {}, (n, d), r.status, f"contact solve failed at {t:.2f} of the motion: "
                                                                   f"{r.message}")
        q = r.q
    X = model.system.state(q)
    zl, zr = float(X.pt("WC_L")[2]), float(X.pt("WC_R")[2])
    heave = 0.5 * (zl + zr) - model.design_driver_values["heave"]
    drv_roll = (zl - zr) - model.design_driver_values["roll"]
    phi_axle = -math.degrees(math.asin(max(-1.0, min(1.0, drv_roll / model.track_wc))))
    kw = {}
    if "windup" in model.drivers:
        kw["windup_mm"] = 0.0
    pose = solve_axle(model, q, heave, phi_axle, **kw)
    if not pose.ok:
        return AxleEndPose(motion, pose, {}, (n, d), pose.status, pose.message)
    return AxleEndPose(motion, pose, axle_outputs(pose), (n, d), Status.OK)


def mixed_roll_split(front: Any, rear: Any, vehicle: Any) -> dict[str, Any]:
    """Roll-stiffness split, the s05 roll gradient (rad/g → deg/g) and the lateral load transfer per g of a car whose
    ends are any mix of corner axles and axle-level axles (``forces.cases.Axle``; ``vehicle`` a
    ``forces.cases.Vehicle`` for the sprung mass and CG). Rigid tyres (the suspension gradient). With the s05 stiffness
    margin K_φ/(W_s h₂) (``stiffness_margin``): no gradient (NaN) at a margin <= 1, a ``warnings`` entry below 2."""
    from suspkin.forces.cases import LoadCase, tyre_loads
    Kf, Kr = float(front.roll_stiffness_Nmm_per_rad), float(rear.roll_stiffness_Nmm_per_rad)
    Ws = vehicle.sprung_mass_kg * 9.81
    hs = vehicle.sprung_cg_height_mm
    bL = vehicle.sprung_front_fraction
    zf, zr = float(front.krc_height_mm), float(rear.krc_height_mm)
    h2 = hs - zf - (1 - bL) * (zr - zf)
    den = Kf + Kr - Ws * h2
    # s05 "Singularity" rule (review parity F10): report the stiffness margin K_φ/(W_s h₂) with the gradient, no
    # gradient for a margin <= 1, a warning below 2 (h₂ <= 0: no overturning moment, the margin is infinite)
    margin = (Kf + Kr) / (Ws * h2) if Ws * h2 > 0 else math.inf
    warnings: list[str] = []
    if margin <= 1.0:
        grad = math.nan
        warnings.append(f"stiffness margin {margin:.3g} <= 1: the body has no restoring moment (s05); no gradient")
    else:
        grad = math.degrees(Ws * h2 / den)
        if margin < 2.0:
            warnings.append(f"stiffness margin {margin:.3g} < 2 (s05 warning): the gradient is very sensitive to the "
                            "roll stiffness")
    corners = {f"{ax[0].upper()}{s[0].upper()}": (ax, s) for ax in (front.name, rear.name) for s in ("left", "right")}
    tl = tyre_loads(vehicle, LoadCase("lateral_1g", ay_g=1.0), corners)
    dF = {ax: 0.5 * abs(sum(t.load.force[2] * (1 if t.side == "right" else -1) for t in tl.values() if t.axle == ax))
          for ax in (front.name, rear.name)}
    tot = dF[front.name] + dF[rear.name]
    return {"k_phi_front_Nmm_per_rad": Kf, "k_phi_rear_Nmm_per_rad": Kr, "front_share_pct": 100.0 * Kf / (Kf + Kr),
            "h2_mm": h2, "roll_gradient_suspension_deg_per_g": grad,
            "load_transfer_front_N_per_g": dF[front.name], "load_transfer_rear_N_per_g": dF[rear.name],
            "lltd_front_pct": 100.0 * dF[front.name] / tot if tot else math.nan,
            "krc_front_mm": zf, "krc_rear_mm": zr, "stiffness_margin": margin, "warnings": warnings}


# ------------------------------------------------------------------------------------------------ in the vehicle

@dataclass
class AxleEnd:
    """A solid axle or twist beam as one end of a ``VehicleModel`` (parity 2, TOPOLOGIES gap 3): its model is built
    from the axle file with every point (and the ARB block's points) translated into the vehicle's body frame by
    ``offset`` (``vehicle.model.axle_offset`` of the two files' frames); ``wheels`` the corner names of its left and
    right wheel (RL, RR or FL, FR). The axle is not steered: the rack motion does not act on it."""

    name: str
    wheels: tuple[str, str]
    model: Any
    offset: Any
    source: str = ""

    def design_wheel_centre(self, wheel: str) -> Any:
        X = self.model.system.state(self.model.q0)
        return np.asarray(X.pt(f"WC_{self._side(wheel)}"), float)

    def design_contact(self, wheel: str, n: Any) -> Any:
        """Disc contact point of a wheel at design along the ground normal ``n`` (body frame)."""
        from suspkin.outputs.wheel import contact_point_disc
        X = self.model.system.state(self.model.q0)
        s = self._side(wheel)
        C = X.pt(f"WC_{s}")
        a = X.pt(f"SP_{s}") - C
        P, _, _ = contact_point_disc(C, a / np.linalg.norm(a), self.model.loaded_radius, np.asarray(n, float))
        return np.asarray(P, float)

    def _side(self, wheel: str) -> str:
        return "L" if wheel == self.wheels[0] else "R"


@dataclass
class AxleEndSolution:
    """An axle end at a vehicle body motion: the contact-driven configuration ``q`` (both wheels on the ground
    plane seen from the body), the axle's own pose at that configuration (``topology.axle.AxlePose``, exact velocity
    columns), its ``axle_outputs`` channels, status and placards."""

    name: str
    q: Any
    pose: Any
    outputs: dict[str, float]
    status: Status
    message: str = ""
    warnings: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return self.status is Status.OK and self.pose is not None


def axle_end_from_file(ah: Any, name: str, offset: Any, source: str = "") -> AxleEnd:
    """An ``AxleEnd`` from a loaded axle file (``topology.axle.AxleHardpoints``) translated by ``offset`` (mm)."""
    from dataclasses import replace as _replace

    from suspkin.topology.axle import build_axle
    off = np.asarray(offset, float)
    pts = {k: np.asarray(v, float) + off for k, v in ah.points.items()}
    arb = ah.arb.shifted(off) if getattr(ah, "arb", None) is not None else None
    model = build_axle(_replace(ah, points=pts, arb=arb))
    wheels = ("FL", "FR") if name == "front" else ("RL", "RR")
    return AxleEnd(name, wheels, model, off, source or ah.source)


def _vehicle_contact(vm: Any, end: AxleEnd, motion: Any) -> tuple[ConstraintSystem, dict[str, float]]:
    """The axle's contact system for a body motion: the vehicle's ground plane seen from the body (n_B, d_B) with
    each wheel's design ground level (``VehicleModel.levels``)."""
    n, d = vm.ground_plane(motion)
    n = np.real(np.asarray(n, complex)).astype(float)
    d = float(np.real(d))
    S, p = _contact_system(end.model, n, d)
    for s, w in zip(("L", "R"), end.wheels):
        p[f"gnd:d_{s}"] = d + (vm.levels[w] - vm.d0)
    return ConstraintSystem(S.points, S.scalars, S.fixed, S.constraints, p, list(S.signature),
                            upright_keys=S.upright_keys), p


def solve_axle_end(vm: Any, end: AxleEnd, motion: Any, start: AxleEndSolution | None = None,
                   start_motion: Any = None, step_mm: float = 2.0) -> AxleEndSolution:
    """The axle end at a vehicle ``motion`` (``vehicle.VehicleMotion``): the s06 contact driver on each wheel
    replaces the axle's heave and roll drivers (D55 as ``axle_end_pose``, here on the vehicle's fitted ground and
    reference point), stepped from ``start`` (default the design) along the straight motion line in steps of about
    ``step_mm`` of equivalent wheel travel (s06 continuation by parameter steps); then the axle's own pose and
    outputs at the solved configuration. Never raises."""
    from suspkin.topology.axle import axle_outputs, solve_axle
    from suspkin.vehicle.model import VehicleMotion
    m0 = start_motion if (start is not None and start.ok and start_motion is not None) else VehicleMotion()
    q = np.asarray(start.q if (start is not None and start.ok and start_motion is not None) else end.model.q0, float)
    v0, v1 = m0.vector(), motion.vector()
    dv = v1 - v0
    dv[3] = 0.0                                             # not steered
    W = max(abs(float(vm.design_contact(k)[1])) for k in vm.wheel_names())
    L = max(abs(dv[0]), abs(dv[1]) * math.pi / 180 * W, abs(dv[2]) * math.pi / 180 * 2000.0, 1e-12)
    steps = max(1, int(math.ceil(L / step_mm)))
    for k in range(1, steps + 1):
        mk = VehicleMotion.from_vector(v0 + (v1 - v0) * (k / steps))
        S, p = _vehicle_contact(vm, end, mk)
        r = solve_position(S, q, p)
        if not r.ok:
            return AxleEndSolution(end.name, q, None, {}, r.status,
                                   f"axle {end.name}: contact solve failed at {k}/{steps} of the motion: {r.message}")
        q = r.q
    model = end.model
    X = model.system.state(q)
    zl, zr = float(X.pt("WC_L")[2]), float(X.pt("WC_R")[2])
    heave = 0.5 * (zl + zr) - model.design_driver_values["heave"]
    drv = (zl - zr) - model.design_driver_values["roll"]
    phi = -math.degrees(math.asin(max(-1.0, min(1.0, drv / model.track_wc))))
    kw = {"windup_mm": 0.0} if "windup" in model.drivers else {}
    pose = solve_axle(model, q, heave, phi, **kw)
    if not pose.ok:
        return AxleEndSolution(end.name, q, None, {}, pose.status, pose.message)
    return AxleEndSolution(end.name, q, pose, axle_outputs(pose), Status.OK)


#: per-wheel channels of an axle end in a vehicle run (corner channel names, ``<wheel>.<name>``)
AXLE_WHEEL_KEYS = ("camber_deg", "toe_deg", "wc_x_mm", "wc_y_mm", "wc_z_mm", "half_track_change_mm",
                   "wheel_recession_mm")


def axle_end_channels(vm: Any, sol: AxleEndSolution, motion: Any, gradients: bool = True,
                      h: float = 1e-3) -> dict[str, float]:
    """Channels of a solved axle end in a vehicle run: per wheel ``<wheel>.<corner channel>`` (camber, toe-in and
    steer in vehicle signs, wheel centre and disc contact point in the body frame, bump, half-track change,
    recession, status) and, with ``gradients``, d(camber, toe, steer)/d(heave, roll, pitch) by central differences
    of re-solved axle ends at motion ± h (rack: 0, the axle is not steered); per axle ``<axle>.axle.<axle channel>``
    (every ``axle_outputs`` channel) and ``<axle>.krc_y_mm`` / ``<axle>.krc_z_mm`` (the axle's roll centre: the
    instant roll axis at the axle plane, the twist beam's swing-arm RC; body frame) for the roll axis."""
    from suspkin.outputs.wheel import contact_point_disc
    from suspkin.vehicle.model import MOTION_VARS, VehicleMotion
    out: dict[str, float] = {}
    if not sol.ok:
        return out
    end = vm.axle_ends[sol.name]
    o = sol.outputs
    X = end.model.system.state(sol.q)
    n, _ = vm.ground_plane(motion)
    n = np.real(np.asarray(n, complex)).astype(float)

    def wheel_vals(oo: Mapping[str, float]) -> dict[str, dict[str, float]]:
        res = {}
        for s, w in zip(("L", "R"), end.wheels):
            v = {k: float(oo[f"{k}_{s}"]) for k in AXLE_WHEEL_KEYS if f"{k}_{s}" in oo}
            v["steer_deg"] = -v["toe_deg"] if s == "L" else v["toe_deg"]     # yaw sense (s01)
            res[w] = v
        return res
    base = wheel_vals(o)
    for s, w in zip(("L", "R"), end.wheels):
        v = dict(base[w])
        C = X.pt(f"WC_{s}")
        a = X.pt(f"SP_{s}") - C
        P, _, _ = contact_point_disc(C, a / np.linalg.norm(a), end.model.loaded_radius, n)
        v.update({"cp_x_mm": float(P[0]), "cp_y_mm": float(P[1]), "cp_z_mm": float(P[2]),
                  "bump_wc_mm": float(C[2] - end.design_wheel_centre(w)[2]), "status_ok": 1.0})
        for k, val in v.items():
            out[f"{w}.{k}"] = val
    if gradients:
        steps = {"heave": h, "roll": h, "pitch": h}
        for i, var in enumerate(MOTION_VARS):
            if var == "rack":
                for w in end.wheels:
                    for k in ("camber_deg", "toe_deg", "steer_deg"):
                        out[f"{w}.{k}_per_rack"] = 0.0
                continue
            vals = []
            for sg in (1.0, -1.0):
                mv = motion.vector()
                mv[i] += sg * steps[var]
                r = solve_axle_end(vm, end, VehicleMotion.from_vector(mv), sol, motion, step_mm=10.0)
                vals.append(wheel_vals(r.outputs) if r.ok else None)
            if vals[0] is None or vals[1] is None:
                continue
            for w in end.wheels:
                for k in ("camber_deg", "toe_deg", "steer_deg"):
                    out[f"{w}.{k}_per_{var}"] = (vals[0][w][k] - vals[1][w][k]) / (2 * steps[var])
    for k, val in o.items():
        out[f"{sol.name}.axle.{k}"] = float(val)
    solid = "axle" in end.model.bodies
    out[f"{sol.name}.krc_y_mm"] = float(o.get("roll_centre_y_mm" if solid else "krc_y_mm", math.nan))
    out[f"{sol.name}.krc_z_mm"] = float(o.get("roll_centre_z_mm" if solid else "krc_z_mm", math.nan))
    return out


def axle_wheel_contact_kin(vm: Any, sol: AxleEndSolution, wheel: str, motion: Any) -> tuple[Any, Any]:
    """(P, v_P) of an axle end's wheel in the body frame: P the disc contact point along the ground normal seen from
    the body, v_P the velocity of the wheel's carrier point at P in the axle's heave motion (the heave column of the
    exact velocity solve, both wheels rising together; s03: the SVIC of an axle wheel, ``axle.svic_*``). The scale
    does not matter for the side-view line from P perpendicular to v_P (``vehicle.outputs`` pitch centre)."""
    from suspkin.outputs.rigid import upright_twist
    from suspkin.outputs.wheel import contact_point_disc
    from suspkin.topology.axle import wheel_body
    end = vm.axle_ends[sol.name]
    m = end.model
    S = m.system
    s = end._side(wheel)
    X = S.state(sol.pose.q)
    n, _ = vm.ground_plane(motion)
    n = np.real(np.asarray(n, complex)).astype(float)
    C = np.asarray(X.pt(f"WC_{s}"), float)
    a = X.pt(f"SP_{s}") - C
    P, _, _ = contact_point_disc(C, a / np.linalg.norm(a), m.loaded_radius, n)
    tw = upright_twist(X, S.velocity_state(sol.pose.qd["heave"]), None, wheel_body(m, s))
    return np.asarray(P, float), np.asarray(tw.velocity_at(P), float)


__all__ = ["AxleEnd", "axle_wheel_contact_kin", "AxleEndPose", "AxleEndSolution", "AXLE_WHEEL_KEYS", "axle_end_channels", "axle_end_from_file",
           "axle_end_pose", "ground_in_body", "mixed_roll_split", "solve_axle_end"]
