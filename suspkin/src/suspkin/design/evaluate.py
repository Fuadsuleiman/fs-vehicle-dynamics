"""Nested evaluation of a design (s08 "Posing the problem", the nested approach of "García de Jalón's
simultaneous least-squares synthesis"): for a vector of free hardpoint coordinates, rebuild the corner, solve the
exact assembly at every travel point, evaluate the outputs, and form the exact design Jacobian from the s07
implicit differentiation (``sensitivity.sensitivities_at_poses``).

Travel points ("probes") are solved in order of distance from design, each warm-started from the nearest
solved point and stepped in at most ``STEP_MM`` (a continuation, s06 Algorithm C in spirit), or from the same
probe of the previous evaluation. Every solve is checked: Newton status, the s12 residual checksum (inside
``solve_pose``) and the branch signature against the design position (s06 "Branch tracking"); a failure makes
the evaluation not OK, which the optimiser sees as a finite penalty or a violated constraint, never as an
exception (s08: "a failed assembly is a rejected step").
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.design.engine import Problem
from suspkin.design.problem import DesignProblem, Quantity, TravelKey, travel_label
from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import CornerHardpoints
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.sensitivity.hardpoints import OUTPUTS, OutputFn, sensitivities_at_poses, with_coordinates
from suspkin.status import Status

Arr = NDArray[np.float64]
#: Largest travel step between warm starts, mm.
STEP_MM = 5.0
#: Floor of the penalty residual level for a failed assembly (dimensionless, in tolerances).
PENALTY_FLOOR = 1e3
#: Relative step of the central difference through a composite quantity's combine function.
COMBINE_REL_STEP = 1e-6


def _signature_ok(model: CornerModel, q: Arr, sig0: tuple[int, ...]) -> bool:
    sig = model.system.branch_signature(q)
    return all(a == b for a, b in zip(sig, sig0) if a != 0)


def solve_probes(model: CornerModel, keys: Sequence[TravelKey], warm: Mapping[TravelKey, Arr] | None = None
                 ) -> tuple[dict[TravelKey, Pose], Status, str]:
    """Solve the corner at every travel point. Returns (poses, status, message); status is the first failure.

    Each probe is tried from ``warm[key]`` (the previous evaluation) first, then stepped in from the nearest
    solved probe (design included) in steps of at most ``STEP_MM``. The branch signature must equal the
    design's (s06 "Branch tracking", s12 rule 6)."""
    sig0 = model.system.branch_signature(model.q0)
    solved: dict[TravelKey, Arr] = {(): model.q0}
    poses: dict[TravelKey, Pose] = {}
    drv = model.drivers

    def vec(k: TravelKey) -> Arr:
        d = dict(k)
        return np.array([d.get(x, 0.0) for x in drv])

    for key in sorted(set(keys), key=lambda k: float(np.abs(vec(k)).max(initial=0.0))):
        t = dict(key)
        pose = None
        if warm is not None and key in warm:
            ps = solve_pose(model, warm[key], **t)
            if ps.ok and _signature_ok(model, ps.q, sig0):
                pose = ps
        if pose is None:
            target = vec(key)
            near = min(solved, key=lambda k: float(np.abs(vec(k) - target).max(initial=0.0)))
            q, start = solved[near], vec(near)
            nstep = max(1, int(math.ceil(float(np.abs(target - start).max(initial=0.0)) / STEP_MM)))
            fail = None
            for i in range(1, nstep):
                ti = start + (target - start) * i / nstep
                res = model.solve(q_start=q, **dict(zip(drv, ti)))
                if not res.ok:
                    fail = res.status
                    break
                q = res.q
            ps = solve_pose(model, q, **t) if fail is None else None
            if ps is None or not ps.ok:
                st = fail if fail is not None else ps.status   # type: ignore[union-attr]
                return poses, st, f"no assembly at {travel_label(key)} ({st.value})"
            if not _signature_ok(model, ps.q, sig0):
                return poses, Status.BRANCH_JUMP, f"branch changed at {travel_label(key)}"
            pose = ps
        poses[key] = pose
        solved[key] = pose.q
    return poses, Status.OK, ""


def _probe_outputs(quantities: Sequence[Quantity]) -> dict[TravelKey, list[str]]:
    need: dict[TravelKey, list[str]] = {}
    for q in quantities:
        for key, out in q.probes:
            lst = need.setdefault(key, [])
            if out not in lst:
                lst.append(out)
    return need


def _combine(q: Quantity, y: Arr) -> float:
    return float(y[0]) if q.combine is None else float(q.combine(y))


def _combine_grad(q: Quantity, y: Arr) -> Arr:
    """∂(combine)/∂y by central differences of the explicit combine function (closed-form algebra, no solve)."""
    if q.combine is None:
        return np.ones(1)
    g = np.zeros(len(y))
    for i in range(len(y)):
        h = COMBINE_REL_STEP * max(1.0, abs(y[i]))
        yp, ym = y.copy(), y.copy()
        yp[i] += h
        ym[i] -= h
        g[i] = (q.combine(yp) - q.combine(ym)) / (2 * h)
    return g


def quantity_values(hp: CornerHardpoints, quantities: Sequence[Quantity], drivers: Sequence[str] | None = None,
                    outputs: Mapping[str, OutputFn] | None = None) -> tuple[Arr, Status]:
    """Values of ``quantities`` for a corner (used for 'hold' and 'reference' targets and for reports)."""
    model = build_corner(hp, drivers)
    fns = dict(OUTPUTS) if outputs is None else dict(outputs)
    need = _probe_outputs(quantities)
    poses, st, _ = solve_probes(model, list(need))
    if not st.ok:
        return np.full(len(quantities), np.nan), st
    vals = {(k, o): fns[o](model, poses[k].q, poses[k].p) for k, outs in need.items() for o in outs}
    return np.array([_combine(q, np.array([vals[p] for p in q.probes])) for q in quantities]), Status.OK


@dataclass
class Evaluation:
    """One evaluation of a design point x (mm). ``values`` holds every quantity (targets, then output
    constraints); ``dvalues`` (n_quantities × n_vars, per mm) is filled when the Jacobian was requested."""

    x: Arr
    ok: bool
    status: Status
    message: str
    hardpoints: CornerHardpoints
    model: CornerModel | None
    poses: dict[TravelKey, Pose] = field(default_factory=dict)
    values: Arr | None = None
    dvalues: Arr | None = None


class DesignEvaluator(Problem):
    """The design problem as an engine ``Problem`` in scaled variables z = (x − x_base)/D (s08 rule 1).

    Residuals: w_k (y_k − y*_k)/tol_k for each target, then √ρ z when regularisation is on (s08 "Otherwise
    regularise towards the baseline"). Inequalities: (y − lo)/scale, (hi − y)/scale for output constraints and
    the same for geometric constraints. ``tau`` scales the travel of ramped constraint probes (s08
    continuation in the targets, applied to a toggle constraint whose rack end does not assemble yet)."""

    def __init__(self, problem: DesignProblem, rho: float = 0.0) -> None:
        self.problem = problem
        V = problem.variables
        self.n = len(V)
        self.x_base = np.array([v.base for v in V])
        self.D = np.array([v.scale for v in V])
        self.lb = (np.array([v.lo for v in V]) - self.x_base) / self.D
        self.ub = (np.array([v.hi for v in V]) - self.x_base) / self.D
        self.var_names = [v.label for v in V]
        self.rho = float(rho)
        self.tau = 1.0
        self.targets = problem.targets
        self.ocons = problem.output_constraints
        self.gcons = problem.geometric_constraints
        self.ineq_names = [n for c in self.ocons + self.gcons for n in _bound_names(c)]
        self.eq_names = []
        self.least_squares = True
        self.hessian = None
        self.penalty = PENALTY_FLOOR
        self._cache: dict[tuple[bytes, float], Evaluation] = {}
        self._warm: dict[TravelKey, Arr] = {}
        self.n_evaluations = 0
        self.n_jacobians = 0
        self._tvals = np.array([t.value for t in self.targets])
        self._tol = np.array([t.tolerance for t in self.targets])
        self._w = np.array([t.weight for t in self.targets])

    # ------------------------------------------------------------------ geometry
    def x_of(self, z: Arr) -> Arr:
        return self.x_base + self.D * np.asarray(z, float)

    def z_of(self, x: Arr) -> Arr:
        return (np.asarray(x, float) - self.x_base) / self.D

    def hardpoints_at(self, x: Arr) -> CornerHardpoints:
        deltas = {v.coord: float(xi - v.base) for v, xi in zip(self.problem.variables, x)}
        return with_coordinates(self.problem.corner, deltas)

    def _quantities(self) -> list[Quantity]:
        return [t.quantity for t in self.targets] + [c.quantity for c in self.ocons]

    def _scaled(self, key: TravelKey, ramp: bool) -> TravelKey:
        if not ramp or self.tau == 1.0:
            return key
        return tuple((k, round(v * self.tau, 9)) for k, v in key)

    # ------------------------------------------------------------------ evaluation
    def evaluate(self, z: Arr, jac: bool = False) -> Evaluation:
        """Evaluate at scaled z (cached); with ``jac`` also the design Jacobian of every quantity."""
        z = np.asarray(z, float)
        ck = (z.tobytes(), self.tau)
        ev = self._cache.get(ck)
        if ev is not None and (not jac or ev.dvalues is not None or not ev.ok):
            return ev
        if ev is None:
            ev = self._evaluate_values(z)
            if len(self._cache) > 64:
                self._cache.clear()
            self._cache[ck] = ev
        if jac and ev.ok:
            self._evaluate_jacobian(ev)
        return ev

    def _evaluate_values(self, z: Arr) -> Evaluation:
        self.n_evaluations += 1
        x = self.x_of(z)
        hp = self.hardpoints_at(x)
        try:
            model = build_corner(hp, self.problem.drivers)
        except (ValueError, np.linalg.LinAlgError, FloatingPointError) as exc:  # degenerate geometry
            return Evaluation(x, False, Status.INPUT_OUT_OF_RANGE, f"corner cannot be built: {exc}", hp, None)
        qs = self._quantities()
        ramps = [False] * len(self.targets) + [c.quantity.ramp for c in self.ocons]
        need: dict[TravelKey, list[str]] = {}
        for q, rp in zip(qs, ramps):
            for key, out in q.probes:
                lst = need.setdefault(self._scaled(key, rp), [])
                if out not in lst:
                    lst.append(out)
        for key in self.problem.assembly:
            need.setdefault(key, [])
        with np.errstate(all="ignore"):
            poses, st, msg = solve_probes(model, list(need), self._warm)
        if not st.ok:
            return Evaluation(x, False, st, msg, hp, model, poses)
        fns = self.problem.outputs
        try:
            with np.errstate(all="raise"):
                vals = {(k, o): float(fns[o](model, poses[k].q, poses[k].p)) for k, outs in need.items()
                        for o in outs}
                values = np.array([_combine(q, np.array([vals[(self._scaled(k, rp), o)] for k, o in q.probes]))
                                   for q, rp in zip(qs, ramps)])
        except (FloatingPointError, ZeroDivisionError, ValueError) as exc:
            return Evaluation(x, False, Status.DIVIDE_BY_ZERO, f"output evaluation failed: {exc}", hp, model, poses)
        if not np.all(np.isfinite(values)):
            return Evaluation(x, False, Status.DIVIDE_BY_ZERO, "an output is not finite", hp, model, poses)
        self._warm = {k: p.q for k, p in poses.items()}
        return Evaluation(x, True, Status.OK, "", hp, model, poses, values)

    def _evaluate_jacobian(self, ev: Evaluation) -> None:
        self.n_jacobians += 1
        qs = self._quantities()
        ramps = [False] * len(self.targets) + [c.quantity.ramp for c in self.ocons]
        need: dict[TravelKey, list[str]] = {}
        for q, rp in zip(qs, ramps):
            for key, out in q.probes:
                lst = need.setdefault(self._scaled(key, rp), [])
                if out not in lst:
                    lst.append(out)
        keys = list(need)
        fns = self.problem.outputs
        mats = sensitivities_at_poses(ev.model, [ev.poses[k] for k in keys],    # type: ignore[arg-type]
                                      [[fns[o] for o in need[k]] for k in keys], self.problem.coords)
        rows = {(k, o): mats[i][j] for i, k in enumerate(keys) for j, o in enumerate(need[k])}
        vals = {}
        for k in keys:
            ps = ev.poses[k]
            for o in need[k]:
                vals[(k, o)] = float(fns[o](ev.model, ps.q, ps.p))
        dv = np.zeros((len(qs), self.n))
        for i, (q, rp) in enumerate(zip(qs, ramps)):
            pk = [(self._scaled(k, rp), o) for k, o in q.probes]
            y = np.array([vals[p] for p in pk])
            g = _combine_grad(q, y)
            dv[i] = g @ np.array([rows[p] for p in pk])
        ev.dvalues = dv

    # ------------------------------------------------------------------ Problem interface
    def ok(self, z: Arr) -> bool:
        return self.evaluate(z).ok

    def failure_message(self, z: Arr) -> str:
        return self.evaluate(z).message

    def _target_part(self, values: Arr) -> Arr:
        return self._w * (values[:len(self.targets)] - self._tvals) / self._tol

    def residuals(self, z: Arr) -> Arr:
        ev = self.evaluate(z)
        m = len(self.targets) + (self.n if self.rho > 0 else 0)
        if not ev.ok:
            return np.full(m, self.penalty)
        r = self._target_part(ev.values)  # type: ignore[arg-type]
        if self.rho > 0:
            r = np.concatenate([r, math.sqrt(self.rho) * np.asarray(z, float)])
        return r

    def jacobian(self, z: Arr) -> Arr:
        ev = self.evaluate(z, jac=True)
        m = len(self.targets) + (self.n if self.rho > 0 else 0)
        if not ev.ok:
            return np.zeros((m, self.n))
        J = (self._w / self._tol)[:, None] * ev.dvalues[:len(self.targets)] * self.D[None, :]  # type: ignore[index]
        if self.rho > 0:
            J = np.vstack([J, math.sqrt(self.rho) * np.eye(self.n)])
        return J

    def target_jacobian(self, z: Arr) -> Arr:
        """Scaled Jacobian of the target residuals only (no regularisation rows), for the rank report."""
        J = self.jacobian(z)
        return J[:len(self.targets)]

    def ineq(self, z: Arr) -> Arr:
        ev = self.evaluate(z)
        if not self.ineq_names:
            return np.zeros(0)
        if not ev.ok:
            return -np.ones(len(self.ineq_names))
        out = []
        nt = len(self.targets)
        for i, c in enumerate(self.ocons):
            y = ev.values[nt + i]  # type: ignore[index]
            out += _bound_values(c, y)
        for c in self.gcons:
            out += _bound_values(c, _distance(ev.hardpoints, c.points))
        return np.array(out)

    def ineq_jac(self, z: Arr) -> Arr:
        if not self.ineq_names:
            return np.zeros((0, self.n))
        ev = self.evaluate(z, jac=True)
        if not ev.ok:
            return np.zeros((len(self.ineq_names), self.n))
        rows = []
        nt = len(self.targets)
        for i, c in enumerate(self.ocons):
            rows += _bound_rows(c, ev.dvalues[nt + i] * self.D)  # type: ignore[index]
        for c in self.gcons:
            rows += _bound_rows(c, self._distance_grad(ev.x, c.points) * self.D)
        return np.array(rows)

    def _distance_grad(self, x: Arr, pts: tuple[str, str], h: float = 1e-6) -> Arr:
        """d|P_a − P_b|/dx (per mm) by central differences of the explicit distance (no solve)."""
        g = np.zeros(self.n)
        for j in range(self.n):
            e = np.zeros(self.n)
            e[j] = h
            g[j] = (_distance(self.hardpoints_at(x + e), pts) - _distance(self.hardpoints_at(x - e), pts)) / (2 * h)
        return g


def _distance(hp: CornerHardpoints, pts: tuple[str, str]) -> float:
    return float(np.linalg.norm(hp.points[pts[0]] - hp.points[pts[1]]))


def _bound_names(c) -> list[str]:  # noqa: ANN001
    return ([f"{c.name} >= {c.lo:g}"] if c.lo is not None else []) + (
        [f"{c.name} <= {c.hi:g}"] if c.hi is not None else [])


def _bound_values(c, y: float) -> list[float]:  # noqa: ANN001
    return ([(y - c.lo) / c.scale] if c.lo is not None else []) + ([(c.hi - y) / c.scale] if c.hi is not None else [])


def _bound_rows(c, dy: Arr) -> list[Arr]:  # noqa: ANN001
    return ([dy / c.scale] if c.lo is not None else []) + ([-dy / c.scale] if c.hi is not None else [])
