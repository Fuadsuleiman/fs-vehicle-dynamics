"""Solving the vehicle at a body motion and over multi-dimensional motion grids (s06 Algorithm C).

``solve_motion`` reaches a motion from a solved start (default: the static design) by continuation of every
corner along the straight line in motion space; ``motion_sweep`` covers an N-dimensional grid (any of heave,
roll, pitch and rack) by continuation between grid neighbours, starting at the grid point nearest the design,
so every point is reached on the assembly branch. Every point carries a status (worst corner) and placards
(s11 'D' codes: continuation condition-number placards, failures, transmission-angle placards from
``outputs.transmission``). Nothing raises on a solver failure (s12).

Derivatives: for every corner the exact velocity solution Φ_q q′ = −Φ_p p′ (s07) is solved for each motion
variable (p′ = ∂p/∂v by complex step of ``VehicleModel.corner_params``) and for each corner driver, with one
LU factorisation.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.model.corner import driver_param
from suspkin.outputs.pose import Pose
from suspkin.outputs.transmission import TransmissionConfig
from suspkin.solver.continuation import ContinuationOptions, continuation
from suspkin.solver.paths import FunctionPath
from suspkin.solver.velocity import factorise
from suspkin.status import Status
from suspkin.vehicle.model import CORNERS, MOTION_VARS, VehicleModel, VehicleMotion, corner_status_worst

Arr = NDArray[np.float64]
#: continuation options for vehicle motion (s = equivalent wheel travel, mm)
DEFAULT_OPTIONS = ContinuationOptions(h0=2.0, h_max=5.0)
ProgressFn = Callable[[int, int, str], Any]


class Cancelled(Exception):
    """Raised by a progress callback wrapper to stop a long run (the app layer turns it into a status)."""


@dataclass
class CornerSolution:
    """One corner at a vehicle pose (left template): q, parameters, status and exact derivatives.
    ``qd_motion[v]`` = dq/dv for v in heave (per mm), roll and pitch (per deg), rack (per mm);
    ``pose`` is an ``outputs.pose.Pose`` with the corner's driver columns (``ground_contact``, ``rack_travel``)."""

    name: str
    q: Arr
    p: dict[str, float]
    status: Status
    qd_motion: dict[str, Arr] = field(default_factory=dict)
    pose: Pose | None = None
    warnings: list[str] = field(default_factory=list)
    iterations: int = 0
    cond_scaled: float = math.nan

    @property
    def ok(self) -> bool:
        return self.status is Status.OK and self.pose is not None and self.pose.ok


@dataclass
class VehiclePose:
    """The vehicle at one body motion: four corner solutions, overall status (worst corner) and placards."""

    vehicle: VehicleModel
    motion: VehicleMotion
    corners: dict[str, CornerSolution]
    status: Status
    placards: list[str] = field(default_factory=list)
    #: axle-level ends at this motion ('front' | 'rear' -> ``vehicle.axle_end.AxleEndSolution``; parity 2)
    axle_ends: dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status is Status.OK


def _path_length(vm: VehicleModel, dm: Arr) -> float:
    """Equivalent wheel travel (mm) of a motion step: max of |Δz|, |Δφ|·W, |Δθ|·X, |Δs| with W, X the largest
    lateral and longitudinal contact distances from the reference point (rad → mm)."""
    W = max(abs(vm.design_contact(k)[1]) for k in CORNERS)
    X = max(abs(vm.design_contact(k)[0] - vm.ref_point[0]) for k in CORNERS)
    return float(max(abs(dm[0]), abs(dm[1]) * math.pi / 180 * W, abs(dm[2]) * math.pi / 180 * X, abs(dm[3]), 1e-12))


def _motion_derivs(vm: VehicleModel, name: str, m: VehicleMotion, R: float) -> dict[str, dict[str, float]]:
    """∂(corner params)/∂v for each motion variable by complex step (exact to round-off)."""
    h = 1e-30
    base = m.vector().astype(complex)
    out = {}
    for i, v in enumerate(MOTION_VARS):
        mv = base.copy()
        mv[i] += 1j * h
        pc = vm.corner_params(name, tuple(mv), R)
        out[v] = {k: float(np.imag(x)) / h for k, x in pc.items()}
    return out


def corner_solution(vm: VehicleModel, name: str, m: VehicleMotion, q: Arr, iterations: int = 0,
                    warnings: Sequence[str] = ()) -> CornerSolution:
    """Attach parameters, the residual check and exact derivatives to a solved corner configuration."""
    c = vm.corners[name]
    model = c.model
    S = model.system
    R = vm.radius(name, m)
    p = model.params(overrides={k: float(np.real(x)) for k, x in vm.corner_params(name, m, R).items()})
    chk = S.checksum(q, p)
    if chk > 1e-6:
        return CornerSolution(name, q, p, Status.ACCURACY_LOST, warnings=[f"D checksum {chk:.3e} mm"])
    fac = factorise(S, q, p)
    if fac.status is not Status.OK:
        return CornerSolution(name, q, p, fac.status, warnings=["D singular Jacobian at the solved pose"])
    qd_m = {v: fac.solve(S.nu(q, p, dp)) for v, dp in _motion_derivs(vm, name, m, R).items()}
    qd = {d: fac.solve(S.nu(q, p, {driver_param(d): 1.0})) for d in model.drivers}
    travel = {d: model.driver_value(q, d) - model.design_driver_values[d] for d in model.drivers}
    pose = Pose(model, travel, q, p, Status.OK, qd, None, iterations, float(np.abs(S.row_scale(p) *
                                                                                S.residual(q, p)).max()))
    J = S.row_scale(p)[:, None] * S.jacobian(q, p)
    cond = float(np.linalg.cond(J))
    pose.cond_scaled = cond
    return CornerSolution(name, q, p, Status.OK, qd_m, pose, list(warnings), iterations, cond)


def _continue_corner(vm: VehicleModel, name: str, q_start: Arr, m0: VehicleMotion, m1: VehicleMotion,
                     options: ContinuationOptions) -> tuple[Arr | None, Status, str, int, list[str]]:
    """Algorithm C from (q_start at m0) to m1 along the straight motion line; s in equivalent mm."""
    model = vm.corners[name].model
    v0, v1 = m0.vector(), m1.vector()
    L = _path_length(vm, v1 - v0)
    R0, R1 = vm.radius(name, m0), vm.radius(name, m1)

    def f(s: complex) -> dict[str, Any]:
        t = s / L
        mv = tuple(v0 + (v1 - v0) * t)
        return vm.corner_params(name, mv, R0 + (R1 - R0) * t)

    path = FunctionPath(f)
    res = continuation(model.system, q_start, path, L, 0.0, (), options)
    if res.status is Status.OK:
        pt = res.points[-1]
        return pt.q, Status.OK, "", pt.iterations, [f"D {w}" for w in pt.warnings]
    return None, res.status, res.message, 0, [f"D {res.status.value}: {res.message}"]


def solve_motion(vm: VehicleModel, motion: VehicleMotion, start: VehiclePose | None = None,
                 options: ContinuationOptions | None = None, transmission: TransmissionConfig | None = None,
                 only: Sequence[str] | None = None) -> VehiclePose:
    """Solve every corner at ``motion`` by continuation from ``start`` (default: the static design).

    Returns a ``VehiclePose``; never raises on a solver failure (a corner that does not assemble carries its
    status, e.g. TRAVEL_LIMIT at a tie-rod toggle, and the pose status is the worst corner's)."""
    o = options or DEFAULT_OPTIONS
    m0 = start.motion if start is not None else VehicleMotion()
    sols: dict[str, CornerSolution] = {}
    if not np.all(np.isfinite(motion.vector())):        # s12: test the inputs first (audit-invariants #4)
        for name, c in vm.corners.items():
            sols[name] = CornerSolution(name, c.model.q0, {}, Status.INPUT_OUT_OF_RANGE,
                                        warnings=[f"non-finite body motion {motion.to_dict()}"])
        from suspkin.vehicle.axle_end import AxleEndSolution
        ends = {an: AxleEndSolution(e.name, e.model.q0, None, {}, Status.INPUT_OUT_OF_RANGE,
                                    f"axle {e.name}: non-finite body motion") for an, e in vm.axle_ends.items()}
        return _finish(vm, motion, sols, transmission, ends)
    for name, c in vm.corners.items():
        if only is not None and name not in only:
            sols[name] = start.corners[name] if start is not None else CornerSolution(name, c.model.q0, {},
                                                                                      Status.SUBROUTINE_FAILED)
            continue
        q0 = start.corners[name].q if (start is not None and start.corners[name].ok) else c.model.q0
        m_from = m0 if (start is not None and start.corners[name].ok) else VehicleMotion()
        q, st, msg, it, warn = _continue_corner(vm, name, q0, m_from, motion, o)
        if q is None:
            sols[name] = CornerSolution(name, q0, {}, st, warnings=warn)
            continue
        sols[name] = corner_solution(vm, name, motion, q, it, warn)
    ends: dict[str, Any] = {}
    if vm.axle_ends:                                  # solid axles / twist beams as vehicle ends (parity 2)
        from suspkin.vehicle.axle_end import solve_axle_end
        for an, e in vm.axle_ends.items():
            prev = start.axle_ends.get(an) if start is not None else None
            ends[an] = solve_axle_end(vm, e, motion, prev, m0 if prev is not None else None)
    return _finish(vm, motion, sols, transmission, ends)


def _finish(vm: VehicleModel, motion: VehicleMotion, sols: dict[str, CornerSolution],
            transmission: TransmissionConfig | None, ends: Mapping[str, Any] | None = None) -> VehiclePose:
    plac: list[str] = []
    for name, s in sols.items():
        plac += [f"{name}: {w}" for w in s.warnings]
        if s.ok:
            rep = s.pose.transmission(transmission)
            plac += [f"{name}: D {m}" for m in rep.messages]
    ends = dict(ends or {})
    for an, e in ends.items():
        if not e.ok:
            plac.append(f"{an} axle: {e.status.value}: {e.message}")
    st = corner_status_worst([sols[k].status for k in CORNERS if k in sols] + [e.status for e in ends.values()])
    return VehiclePose(vm, motion, sols, st, plac, ends)


# ------------------------------------------------------------------------------------------------ grids

@dataclass
class MotionGrid:
    """Solved N-D grid: ``axes`` {var: values} in grid order, ``poses[idx]`` for each multi-index."""

    vehicle: VehicleModel
    axes: dict[str, list[float]]
    base: VehicleMotion
    poses: dict[tuple[int, ...], VehiclePose]

    @property
    def shape(self) -> tuple[int, ...]:
        return tuple(len(v) for v in self.axes.values())

    def motion_at(self, idx: tuple[int, ...]) -> VehicleMotion:
        v = self.base.vector()
        for (name, vals), i in zip(self.axes.items(), idx):
            v[MOTION_VARS.index(name)] = vals[i]
        return VehicleMotion.from_vector(v)

    def indices(self) -> list[tuple[int, ...]]:
        return list(itertools.product(*(range(n) for n in self.shape)))


def motion_sweep(vm: VehicleModel, axes: Mapping[str, Sequence[float]], base: VehicleMotion | None = None,
                 options: ContinuationOptions | None = None, transmission: TransmissionConfig | None = None,
                 progress: ProgressFn | None = None) -> MotionGrid:
    """Solve an N-D grid of body motions (s06 Algorithm C between grid neighbours).

    ``axes`` maps motion variables ('heave' mm, 'roll' deg, 'pitch' deg, 'rack' mm) to value lists; variables
    not named keep ``base``. The grid point nearest the design is reached from the design; every other point is
    reached from an already-solved neighbour (breadth first), so a point beyond a fold (tie-rod toggle) fails
    with its status without spoiling the rest. ``progress(i, n, label)`` is called once per grid point; it may
    raise ``Cancelled``.
    """
    for k in axes:
        if k not in MOTION_VARS:
            raise ValueError(f"unknown motion variable '{k}'; choose from {MOTION_VARS}")
    ax = {k: [float(x) for x in v] for k, v in axes.items()}
    if any(len(v) == 0 for v in ax.values()):
        raise ValueError("every motion axis needs at least one value")
    grid = MotionGrid(vm, ax, base or VehicleMotion(), {})
    idxs = grid.indices()
    design = np.zeros(4)
    scale = np.array([1.0, 10.0, 10.0, 1.0])      # deg ~ 10 mm of wheel travel, for the nearest-point choice
    d = [float(np.linalg.norm((grid.motion_at(i).vector() - design) * scale)) for i in idxs]
    start = idxs[int(np.argmin(d))]
    order: list[tuple[tuple[int, ...], tuple[int, ...] | None]] = [(start, None)]
    seen = {start}
    k = 0
    while k < len(order):
        cur = order[k][0]
        k += 1
        for dim in range(len(cur)):
            for step in (-1, 1):
                nb = list(cur)
                nb[dim] += step
                nb_t = tuple(nb)
                if 0 <= nb[dim] < grid.shape[dim] and nb_t not in seen:
                    seen.add(nb_t)
                    order.append((nb_t, cur))
    n = len(order)
    for i, (idx, parent) in enumerate(order):
        if progress is not None:
            progress(i, n, f"grid point {idx}")
        st = grid.poses.get(parent) if parent is not None else None
        grid.poses[idx] = solve_motion(vm, grid.motion_at(idx), st if st is not None else _best_start(grid, idx),
                                       options, transmission)
    if progress is not None:
        progress(n, n, "done")
    return grid


def _best_start(grid: MotionGrid, idx: tuple[int, ...]) -> VehiclePose | None:
    """Nearest solved pose (grid distance) as a fallback start; None = the design."""
    best, bd = None, math.inf
    for j, p in grid.poses.items():
        if p.ok:
            dd = sum(abs(a - b) for a, b in zip(j, idx))
            if dd < bd:
                best, bd = p, dd
    return best
