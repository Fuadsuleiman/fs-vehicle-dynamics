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
from dataclasses import dataclass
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


__all__ = ["AxleEndPose", "axle_end_pose", "ground_in_body", "mixed_roll_split"]
