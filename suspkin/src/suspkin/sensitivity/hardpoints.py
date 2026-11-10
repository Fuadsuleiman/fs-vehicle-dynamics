"""Hardpoint sensitivity d(output)/d(hardpoint) by implicit differentiation (s07 "Hardpoint sensitivity by
implicit differentiation"), design parameter set.

At a converged pose q* (drivers held at their travel from design) and parameters b (the design-position
coordinates of every hardpoint, in mm, reference frame):

    Φ_q q_b = −Φ_b        (one LU factorisation, one back-substitution per hardpoint coordinate)
    dy/db   = y_q q_b + y_b

"Design" set (s07 table): a moved hardpoint enters every constant recomputed from the design geometry —
link lengths, revolute radii and plane offsets, Form L / Form B coefficients, the rack origin and the
driver design values (travel is measured from design). Moving WC moves SP and CP with it (``CARRY``, D26), so
the spin axis keeps its direction, as in the stack-up and the design. Φ_b is therefore the derivative of the explicit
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

from suspkin.model.corner import CornerModel, build_corner, driver_param
from suspkin.model.hardpoints import CornerHardpoints
from suspkin.outputs.axle import heave_roll_centre
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.outputs.wheel import wheel_outputs
from suspkin.solver.velocity import factorise
from suspkin.status import Status

Arr = NDArray[np.float64]
OutputFn = Callable[[CornerModel, Arr, Mapping[str, float]], float]


def _rates(model: CornerModel, q: Arr, p: Mapping[str, float]):  # noqa: ANN202
    fac = factorise(model.system, q, p)
    return fac.solve(model.system.nu(q, p, {driver_param("wheel_centre_z"): 1.0}))


def _wheel(attr: str) -> OutputFn:
    return lambda m, q, p: float(getattr(wheel_outputs(m, q), attr))


def _rate(key: str, scale: float = 1.0) -> OutputFn:
    return lambda m, q, p: scale * float(wheel_outputs(m, q, _rates(m, q, p)).rates[key])


def _mr(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    V = m.system.velocity_state(_rates(m, q, p))
    return -V.sc("s_d") / V.pt("WC")[2]


def pose_at(model: CornerModel, q: Arr, p: Mapping[str, float]) -> Pose:
    """A ``Pose`` at coordinates ``q`` (converged, or q* + ε q_b on the linearised solution) with q′ for every
    driver and q″ for the bump driver, from one LU factorisation (s07 velocity and acceleration equations).
    Used by output functions that need the axle-level helpers (roll centre, migration, MR progression)."""
    fac = factorise(model.system, q, p)
    S = model.system
    qd = {d: fac.solve(S.nu(q, p, {driver_param(d): 1.0})) for d in model.drivers}
    qdd = None
    if "wheel_centre_z" in qd:
        qdd = fac.solve(S.gamma(q, qd["wheel_centre_z"], p, {driver_param("wheel_centre_z"): 1.0}))
    st = Status.OK if fac.status is Status.OK else fac.status
    return Pose(model, {}, np.asarray(q, float), dict(p), st, qd, qdd)


def _krc(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    """Kinematic RC height of the symmetric axle in heave (s03/s07 velocity form h = Z_P + Y_P v_y/v_z), mm."""
    return float(heave_roll_centre(m, pose=pose_at(m, q, p)).z_velocity_form_mm)


def _krc_migration(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    """Exact roll-centre migration dZ_K/dz_W (mm/mm) in symmetric heave (s03 "Roll-centre migration")."""
    return float(heave_roll_centre(m, pose=pose_at(m, q, p)).migration_dz_per_mm)


def _dmr(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    """Rising rate dMR/dz_W in 1/m (s05 "The rising-rate factor", from q″)."""
    ps = pose_at(m, q, p)
    return 1000.0 * motion_outputs(m, q, ps.qd["wheel_centre_z"], ps.qdd).dmr_dz_per_mm


def tie_rod_toggle_angle(m: CornerModel, q: Arr, p: Mapping[str, float] | None = None) -> float:
    """Tie-rod transmission angle μ (deg): the angle of the tie rod TRI→TRO out of the plane that holds the
    steering axis L→U (s02: LBJ→UBJ, LBJ→strut top, the multilink virtual kingpin) and the steering arm (the perpendicular from that axis to TRO).

    μ = asin(|d̂·t̂|) with d = TRO − TRI and t̂ = û × r⊥ the direction in which TRO moves when the upright
    steers about the axis. The tie-rod row d·(v_TRO − v_TRI) = 0 then gives ṡ (d·e_rack) = ω |r⊥| (d·t̂), so
    μ = 0 is the toggle (the rack is stationary while the wheel still steers, s04/s06 "singularities"). With
    the wheel centre held the upright turns about the instant steer axis rather than LBJ–UBJ, so μ is the
    geometric (kingpin-axis) measure; ``rack_per_steer`` is the exact velocity measure. 90° is ideal."""
    keys = getattr(m, "steer_axis_keys", ("LBJ", "UBJ"))
    if keys is None or "TRO" not in m.system.all_points(q):
        return math.nan                              # no steering axis or no steer link (trailing arms)
    X = m.system.state(q)
    L, U, T = X.pt(keys[0]), X.pt(keys[1]), X.pt("TRO")   # s02 L, U of the topology (review general #2)
    tri = X.pt("TRI")
    u = (U - L) / np.linalg.norm(U - L)
    r = T - L
    rp = r - (r @ u) * u
    t = np.cross(u, rp)
    d = T - tri
    c = abs(float(d @ t)) / (np.linalg.norm(d) * np.linalg.norm(t))
    return math.degrees(math.asin(min(1.0, c)))


def _rack_per_steer(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
    """|ds/dδ| (mm of rack per degree of wheel steer, wheel centre held), exact from the rack column of the
    velocity solution; tends to 0 at the tie-rod toggle (s04 steering ratio, inverted)."""
    fac = factorise(m.system, q, p)
    qd = fac.solve(m.system.nu(q, p, {driver_param("rack_travel"): 1.0}))
    return 1.0 / abs(float(wheel_outputs(m, q, qd).rates["toe_per_mm"]))


def _transmission(key: str) -> OutputFn:
    """Transmission angle μ (deg) of link ``key`` from the velocity solution (``outputs.transmission``: 90° ideal,
    0° toggle); the same angle the s12 transmission-angle placard uses. NaN when the corner has no such link."""
    def fn(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
        from suspkin.outputs.transmission import transmission_angles

        rep = transmission_angles(m, q, p)
        try:
            return float(rep.angle(key).angle_deg)
        except KeyError:
            return math.nan
    return fn


def _ground_point(axis: int) -> OutputFn:
    return lambda m, q, p: float(wheel_outputs(m, q).steer_axis_ground_point[axis])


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
    "half_track_change_wc_mm": _wheel("half_track_change_wc_mm"),
    "wheel_recession_mm": _wheel("wheel_recession_mm"),
    "spindle_offset_mm": _wheel("spindle_offset_mm"),
    "krc_height_mm": _krc,
    "krc_migration": _krc_migration,
    "dmr_dz_per_m": _dmr,
    "tie_rod_toggle_angle_deg": lambda m, q, p: tie_rod_toggle_angle(m, q, p),
    "rack_per_steer_mm_per_deg": _rack_per_steer,
    "transmission_steer_link_deg": _transmission("steer_link"),
    "transmission_rod_rocker_deg": _transmission("rod_rocker"),
    "transmission_rod_arm_deg": _transmission("rod_arm"),
    "steer_axis_ground_x_mm": _ground_point(0),
    "steer_axis_ground_y_mm": _ground_point(1),
}

#: Units of the built-in outputs (for tables).
OUTPUT_UNITS: dict[str, str] = {
    "camber_deg": "deg", "toe_deg": "deg", "caster_deg": "deg", "kpi_deg": "deg", "scrub_radius_mm": "mm",
    "trail_mm": "mm", "half_track_change_mm": "mm", "bump_camber_deg_per_m": "deg/m",
    "bump_steer_deg_per_m": "deg/m", "swing_arm_slope": "mm/mm", "motion_ratio": "-",
    "half_track_change_wc_mm": "mm", "wheel_recession_mm": "mm", "spindle_offset_mm": "mm",
    "krc_height_mm": "mm", "krc_migration": "mm/mm", "dmr_dz_per_m": "1/m", "tie_rod_toggle_angle_deg": "deg",
    "rack_per_steer_mm_per_deg": "mm/deg", "transmission_steer_link_deg": "deg", "transmission_rod_rocker_deg": "deg",
    "transmission_rod_arm_deg": "deg", "steer_axis_ground_x_mm": "mm", "steer_axis_ground_y_mm": "mm",
}

#: Points that move with another point when a coordinate is changed (design set): the wheel centre carries the
#: spin-axis point and a given contact point, so moving the hub translates the wheel and keeps the static
#: camber and toe (s07 "Adjusters": the alignment is reset on the built car).
CARRY: dict[str, tuple[str, ...]] = {"WC": ("SP", "CP")}

#: A hardpoint coordinate: (point key, axis 0 = x, 1 = y, 2 = z) in the reference frame.
Coord = tuple[str, int]


def coord_label(c: Coord) -> str:
    """'TRI.y' style label of a coordinate."""
    return f"{c[0]}.{'xyz'[c[1]]}"


def parse_coord(label: str) -> Coord:
    """Inverse of ``coord_label``; raises ValueError for a malformed label (user-facing boundary)."""
    key, _, ax = str(label).partition(".")
    if ax not in ("x", "y", "z") or not key:
        raise ValueError(f"coordinate '{label}' must look like 'TRI.y' (point key, then x, y or z)")
    return key, "xyz".index(ax)


def with_coordinates(hp: CornerHardpoints, deltas: Mapping[Coord, float],
                     carry: Mapping[str, Sequence[str]] = CARRY) -> CornerHardpoints:
    """A copy of ``hp`` with each coordinate (key, axis) moved by ``deltas[(key, axis)]`` mm (reference
    frame). Points listed in ``carry[key]`` move with ``key`` (default: SP and CP with WC)."""
    pts = {k: np.array(v, dtype=float) for k, v in hp.points.items()}
    for (key, axis), dv in deltas.items():
        if key not in pts:
            raise KeyError(f"point '{key}' is not in corner {hp.corner_id}")
        for k in (key, *carry.get(key, ())):
            if k in pts:
                pts[k][axis] += float(dv)
    return dataclasses.replace(hp, points=pts)


def sensitivities_at_poses(model: CornerModel, poses: Sequence[Pose], outputs: Sequence[Sequence[OutputFn]],
                           coords: Sequence[Coord], eps: float = 1e-3,
                           carry: Mapping[str, Sequence[str]] = CARRY) -> list[Arr]:
    """Design-set dy/db at several solved poses of one model, for a list of output functions per pose.

    Same method as ``hardpoint_sensitivity`` (s07: Φ_q q_b = −Φ_b, dy/db = y_q q_b + y_b, explicit central
    differences of Φ(q*; b) and y along the linearised solution, nothing re-solved). The perturbed models for
    each coordinate are built once and reused at every pose, so the cost is one LU factorisation per pose and
    one back-substitution per coordinate and pose. Returns one (n_outputs × n_coords) array per pose, NaN for
    a pose that is not OK. ``carry``: points that move with a coordinate (``CARRY``).
    """
    facs = [factorise(model.system, ps.q, ps.p) if ps.ok else None for ps in poses]
    out = [np.full((len(f), len(coords)), np.nan) for f in outputs]
    hp = model.hardpoints
    for j, (key, axis) in enumerate(coords):
        mp, mm = (build_corner(with_coordinates(hp, {(key, axis): s * eps}, carry), model.drivers)
                  for s in (1.0, -1.0))
        for i, ps in enumerate(poses):
            if facs[i] is None or facs[i].status is not Status.OK:
                continue
            out[i][:, j] = _column(facs[i], ps.q, mp, mm, ps.travel, outputs[i], eps)
    return out


def _column(fac, q: Arr, mp: CornerModel, mm: CornerModel, travel: Mapping[str, float],  # noqa: ANN001
            fns: Sequence[OutputFn], eps: float) -> Arr:
    """One column of dy/db: q_b from the factorised Φ_q, then the central difference of each output."""
    pp, pm = _params_at(mp, travel), _params_at(mm, travel)
    phi_b = (mp.system.residual(q, pp) - mm.system.residual(q, pm)) / (2.0 * eps)
    qb = fac.solve(-phi_b)
    return np.array([(fn(mp, q + eps * qb, pp) - fn(mm, q - eps * qb, pm)) / (2.0 * eps) for fn in fns])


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


def _params_at(model: CornerModel, travel: Mapping[str, float]) -> dict[str, float]:
    return model.params(**travel)


def hardpoint_sensitivity(model: CornerModel, outputs: Sequence[str | tuple[str, OutputFn]] = ("camber_deg",
                          "toe_deg"), points: Sequence[str] | None = None, eps: float = 1e-3,
                          carry: Mapping[str, Sequence[str]] = CARRY, **travel: float) -> Sensitivity:
    """Design-set hardpoint sensitivities at the given driver travel (mm from design), s07.

    ``outputs``: names of ``OUTPUTS`` or (name, function(model, q, params)) pairs. ``points``: hardpoint
    keys to differentiate (default: every point of the corner). ``eps`` (mm) is the step of the explicit
    central differences of Φ(q*; b) and y (truncation O(eps²), no solve differenced). Never raises on a
    solver failure: the returned ``status`` says what failed. ``carry``: points that move with a differentiated
    point, the same ``CARRY`` rule as the stack-up and the design (moving WC moves SP and CP, so the spin axis
    keeps its direction: s07 "Adjusters", deviation D26).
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
            mp, mm = (build_corner(with_coordinates(hp, {(k, axis): s * eps}, carry), model.drivers)
                      for s in (1.0, -1.0))
            out[:, col] = _column(fac, q, mp, mm, travel, [fn for _, fn in fns], eps)
            col += 1
    return Sensitivity(tuple(n for n, _ in fns), labels, out, dict(travel), Status.OK, pose.cond_scaled)


def sensitivity_by_resolve(model: CornerModel, output: str | tuple[str, OutputFn], point: str, axis: int,
                           h: float = 1e-2, carry: Mapping[str, Sequence[str]] = CARRY, **travel: float) -> float:
    """Check value: central difference of full nonlinear re-solves at b ± h (s07 test procedure steps 1–3),
    each warm-started from the nominal pose, with the same ``carry`` rule as ``hardpoint_sensitivity``. Returns
    NaN when a perturbed pose fails."""
    fn = OUTPUTS[output] if isinstance(output, str) else output[1]
    base = solve_pose(model, **travel)
    vals = []
    for s in (1.0, -1.0):
        m = build_corner(with_coordinates(model.hardpoints, {(point, axis): s * h}, carry), model.drivers)
        ps = solve_pose(m, base.q, **travel)
        if not ps.ok:
            return math.nan
        vals.append(fn(m, ps.q, ps.p))
    return (vals[0] - vals[1]) / (2.0 * h)
