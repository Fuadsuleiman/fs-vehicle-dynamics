"""Hardpoint sensitivity d(output)/d(hardpoint) by implicit differentiation (s07 "Hardpoint sensitivity by
implicit differentiation"), design parameter set.

At a converged pose q* (drivers held at their travel from design) and parameters b (the design-position
coordinates of every hardpoint, in mm, reference frame):

    Φ_q q_b = −Φ_b        (one LU factorisation, one back-substitution per hardpoint coordinate)
    dy/db   = y_q q_b + y_b

"Design" set (s07 table): a moved hardpoint enters every constant recomputed from the design geometry —
link lengths, revolute radii and plane offsets, Form L / Form B coefficients, the rack origin and the
driver design values (travel is measured from design). Φ_b is therefore the derivative of the explicit
residual function Φ(q*; b) of the model rebuilt from the perturbed hardpoints, taken by a central
difference of that explicit function at fixed q* (no solve is differenced, s07 "Differentiate the
converged equations, never the Newton iterations"). The output derivative is the directional derivative
of y along the linearised solution, d/dε y(q* + ε q_b; b + ε e_k), again a central difference of an
explicit function: for rate outputs (bump steer, MR) y includes a velocity solve at the perturbed point,
whose O(ε²) error cancels in the central difference. The result is checked against full re-solves in the
tests (s07 "Checking derivatives").
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from typing import Callable, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import CornerHardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.wheel import wheel_outputs
from suspkin.solver.velocity import factorise
from suspkin.status import Status

Arr = NDArray[np.float64]
OutputFn = Callable[[CornerModel, Arr, Mapping[str, float]], float]


def _rates(model: CornerModel, q: Arr, p: Mapping[str, float]):  # noqa: ANN202
    from suspkin.model.corner import driver_param

    fac = factorise(model.system, q, p)
    return fac.solve(model.system.nu(q, p, {driver_param("wheel_centre_z"): 1.0}))


def _wheel(attr: str) -> OutputFn:
    return lambda m, q, p: float(getattr(wheel_outputs(m, q), attr))


def _rate(key: str, scale: float = 1.0) -> OutputFn:
    return lambda m, q, p: scale * float(wheel_outputs(m, q, _rates(m, q, p)).rates[key])


def _mr(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    V = m.system.velocity_state(_rates(m, q, p))
    return -V.sc("s_d") / V.pt("WC")[2]


#: Built-in outputs: name -> function(model, q, params) (degrees, mm, deg/m as named).
OUTPUTS: dict[str, OutputFn] = {
    "camber_deg": _wheel("camber_deg"),
    "toe_deg": _wheel("toe_deg"),
    "caster_deg": _wheel("caster_deg"),
    "kpi_deg": _wheel("kpi_deg"),
    "scrub_radius_mm": _wheel("scrub_radius_mm"),
    "trail_mm": _wheel("trail_mm"),
    "half_track_change_mm": _wheel("half_track_change_mm"),
    "bump_camber_deg_per_m": _rate("camber_per_mm", 1000.0),
    "bump_steer_deg_per_m": _rate("toe_per_mm", 1000.0),
    "swing_arm_slope": _rate("half_track_rate"),
    "motion_ratio": _mr,
}


@dataclass(frozen=True)
class Sensitivity:
    """dy/db for each output (rows) and hardpoint coordinate (columns ``labels`` like 'LF.x'), at the pose
    with ``travel``; units output-unit per mm. ``status`` is not OK when the pose or a linear solve failed;
    ``cond_scaled`` is the conditioning flag that must accompany every sensitivity (s07)."""

    outputs: tuple[str, ...]
    labels: tuple[str, ...]
    matrix: Arr
    travel: dict[str, float]
    status: Status
    cond_scaled: float

    def get(self, output: str, point: str) -> Arr:
        """(d/dx, d/dy, d/dz) of ``output`` with respect to ``point``."""
        i = self.outputs.index(output)
        return np.array([self.matrix[i, self.labels.index(f"{point}.{c}")] for c in "xyz"])


def _moved(hp: CornerHardpoints, key: str, axis: int, eps: float) -> CornerHardpoints:
    pts = dict(hp.points)
    pts[key] = pts[key] + eps * np.eye(3)[axis]
    return dataclasses.replace(hp, points=pts)


def _params_at(model: CornerModel, travel: Mapping[str, float]) -> dict[str, float]:
    return model.params(**travel)


def hardpoint_sensitivity(model: CornerModel, outputs: Sequence[str | tuple[str, OutputFn]] = ("camber_deg",
                          "toe_deg"), points: Sequence[str] | None = None, eps: float = 1e-3,
                          **travel: float) -> Sensitivity:
    """Design-set hardpoint sensitivities at the given driver travel (mm from design), s07.

    ``outputs``: names of ``OUTPUTS`` or (name, function(model, q, params)) pairs. ``points``: hardpoint
    keys to differentiate (default: every point of the corner). ``eps`` (mm) is the step of the explicit
    central differences of Φ(q*; b) and y (truncation O(eps²), no solve differenced). Never raises on a
    solver failure: the returned ``status`` says what failed.
    """
    hp = model.hardpoints
    fns = [(o, OUTPUTS[o]) if isinstance(o, str) else o for o in outputs]
    keys = list(points) if points is not None else list(hp.points)
    labels = tuple(f"{k}.{c}" for k in keys for c in "xyz")
    pose = solve_pose(model, **travel)
    nan = np.full((len(fns), len(labels)), np.nan)
    if not pose.ok:
        return Sensitivity(tuple(n for n, _ in fns), labels, nan, dict(travel), pose.status, math.nan)
    q = pose.q
    fac = factorise(model.system, q, pose.p)
    out = np.empty((len(fns), len(labels)))
    col = 0
    for k in keys:
        for axis in range(3):
            mp, mm = (build_corner(_moved(hp, k, axis, s * eps), model.drivers) for s in (1.0, -1.0))
            pp, pm = _params_at(mp, travel), _params_at(mm, travel)
            phi_b = (mp.system.residual(q, pp) - mm.system.residual(q, pm)) / (2.0 * eps)
            qb = fac.solve(-phi_b)
            for i, (_, fn) in enumerate(fns):
                out[i, col] = (fn(mp, q + eps * qb, pp) - fn(mm, q - eps * qb, pm)) / (2.0 * eps)
            col += 1
    return Sensitivity(tuple(n for n, _ in fns), labels, out, dict(travel), Status.OK, pose.cond_scaled)


def sensitivity_by_resolve(model: CornerModel, output: str | tuple[str, OutputFn], point: str, axis: int,
                           h: float = 1e-2, **travel: float) -> float:
    """Check value: central difference of full nonlinear re-solves at b ± h (s07 test procedure steps 1–3),
    each warm-started from the nominal pose. Returns NaN when a perturbed pose fails."""
    fn = OUTPUTS[output] if isinstance(output, str) else output[1]
    base = solve_pose(model, **travel)
    vals = []
    for s in (1.0, -1.0):
        m = build_corner(_moved(model.hardpoints, point, axis, s * h), model.drivers)
        ps = solve_pose(m, base.q, **travel)
        if not ps.ok:
            return math.nan
        vals.append(fn(m, ps.q, ps.p))
    return (vals[0] - vals[1]) / (2.0 * h)
