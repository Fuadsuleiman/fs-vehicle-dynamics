"""Algorithm C: natural-parameter continuation through travel (s06 "Continuation through travel").

The sweep parameter s moves the parameters along a ``ParameterPath`` (driver targets, optionally link
lengths). Each step predicts with q + h q′ + ½h² q″ from the factorised Jacobian (velocity solution),
corrects with Algorithm N, and accepts only if the status is OK, the branch signature is unchanged and
the corrector moved little. Step size: ×1.5 after ≤ 2 iterations, ÷2 after ≥ 5, ÷2 on rejection; stop
with ``TRAVEL_LIMIT`` below h_min, ``BRANCH_JUMP`` on a branch flip or a det J sign change.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.solver.newton import NewtonOptions, NewtonResult, solve_position
from suspkin.solver.paths import ParameterPath
from suspkin.solver.system import ConstraintSystem
from suspkin.solver.velocity import factorise
from suspkin.status import Status

Arr = NDArray[np.float64]


@dataclass(frozen=True)
class ContinuationOptions:
    """Constants of s06 Algorithm C (lengths in units of s, normally mm).

    ``jump_floor`` is the 1 mm floor of the corrector-move test ‖q − q_pred‖∞ ≤ max(1 mm, 0.2 h ‖q̇‖∞);
    set it smaller for textbook mechanisms in metres.
    """

    h0: float = 5.0
    h_min: float = 1e-3
    h_max: float = 10.0
    grow_iters: int = 2
    shrink_iters: int = 5
    jump_floor: float = 1.0
    jump_factor: float = 0.2
    predictor_order: int = 2
    soft_kappa_factor: float = 100.0
    hard_kappa: float = 1e8
    stop_on_det_change: bool = True
    newton: NewtonOptions = field(default_factory=NewtonOptions)


@dataclass
class SweepPoint:
    """One accepted point: s, q (mm), q′ = dq/ds (exact, velocity solve), parameters, Newton diagnostics."""

    s: float
    q: Arr
    qd: Arr
    params: dict[str, float]
    iterations: int
    residual_inf: float
    checksum: float
    cond_scaled: float
    det_sign: int
    h: float
    is_stop: bool = False
    warnings: list[str] = field(default_factory=list)


@dataclass
class SweepResult:
    """Accepted points in order of s, final status, the s actually reached, and the last failed attempt."""

    status: Status
    points: list[SweepPoint]
    s_reached: float
    kappa0: float
    message: str = ""
    last_attempt: NewtonResult | None = None

    def at(self, s: float, tol: float = 1e-9) -> SweepPoint | None:
        """The accepted point at s (within tol), or None."""
        for pt in self.points:
            if abs(pt.s - s) <= tol:
                return pt
        return None

    @property
    def stops(self) -> list[SweepPoint]:
        """Points that land on requested stop values."""
        return [pt for pt in self.points if pt.is_stop]


def _scaled_det_sign(system: ConstraintSystem, q: Arr, p: dict[str, float]) -> int:
    Js = system.row_scale(p)[:, None] * system.jacobian(q, p)
    sign, _ = np.linalg.slogdet(Js)
    return int(sign)


def _make_point(system: ConstraintSystem, path: ParameterPath, s: float, q: Arr, res: NewtonResult,
                h: float, is_stop: bool) -> tuple[SweepPoint, Arr]:
    p = system.p(path.values(s))
    fac = factorise(system, q, p)
    dp = path.d1(s)
    qd = fac.solve(system.nu(q, p, dp))
    qdd = fac.solve(system.gamma(q, qd, p, dp, path.d2(s)))
    pt = SweepPoint(s=s, q=q.copy(), qd=qd, params=p, iterations=res.iterations, residual_inf=res.residual_inf,
                    checksum=res.checksum, cond_scaled=res.cond_scaled,
                    det_sign=_scaled_det_sign(system, q, p), h=h, is_stop=is_stop)
    return pt, qdd


def continuation(system: ConstraintSystem, q0: ArrayLike, path: ParameterPath, s_end: float,
                 s_start: float = 0.0, stops: Sequence[float] = (),
                 options: ContinuationOptions | None = None) -> SweepResult:
    """Sweep one direction from s_start to s_end (s06 Algorithm C, steps 1–9).

    ``q0`` must be (close to) the solution at s_start; it is corrected first. ``stops`` are s values the
    sweep must land on exactly (e.g. the book's travel points); s_end is always a stop.
    Returns a ``SweepResult``; never raises on a solver failure.
    """
    o = options or ContinuationOptions()
    sgn = 1.0 if s_end >= s_start else -1.0
    targets = sorted({float(x) for x in list(stops) + [s_end] if sgn * (x - s_start) > 0 and sgn * (s_end - x) >= 0},
                     key=lambda x: sgn * x)                  # s_end == s_start: no step, a single point
    p0 = system.p(path.values(s_start))
    res0 = solve_position(system, q0, p0, o.newton)
    if not res0.ok:
        return SweepResult(res0.status, [], s_start, float("nan"), "start point did not converge", res0)
    sig0 = system.branch_signature(res0.q)
    pt0, qdd = _make_point(system, path, s_start, res0.q, res0, 0.0,
                           any(abs(t - s_start) < 1e-12 for t in list(stops) + ([s_end] if not targets else [])))
    kappa0 = res0.cond_scaled
    points = [pt0]
    s, q, qd, h = s_start, res0.q, pt0.qd, o.h0
    last_reason = ""
    newton_failed = False
    last: NewtonResult | None = None
    while targets:
        nxt = targets[0]
        step = min(h, sgn * (nxt - s))
        hit = abs(sgn * (nxt - s) - step) <= 1e-12 * max(1.0, abs(nxt))
        s_new = nxt if hit else s + sgn * step
        hs = s_new - s
        p_new = system.p(path.values(s_new))
        q_pred = q + hs * qd + (0.5 * hs * hs * qdd if o.predictor_order >= 2 else 0.0)
        q_pred = system.impose_drivers(q_pred, p_new)
        res = solve_position(system, q_pred, p_new, o.newton)
        last = res
        reason = ""
        if not res.ok:
            reason = f"Newton {res.status.value}"
        elif system.branch_signature(res.q) != sig0:
            reason = "branch signature changed"
        elif np.abs(res.q - q_pred).max() > max(o.jump_floor, o.jump_factor * abs(hs) * np.abs(qd).max()):
            reason = "corrector moved far from the predictor"
        if reason:                                                             # step 7
            last_reason = reason
            newton_failed = newton_failed or reason.startswith("Newton")
            h = 0.5 * step
            if h < o.h_min:
                # A fold: no assembly just beyond s (some attempt failed in Newton) -> TRAVEL_LIMIT; only
                # branch rejections down to h_min -> BRANCH_JUMP (see docs/theory_deviations.md).
                st = Status.TRAVEL_LIMIT if newton_failed else Status.BRANCH_JUMP
                return SweepResult(st, points, s, kappa0, f"stopped at s = {s:.6g}: {last_reason}", last)
            continue
        pt, qdd_new = _make_point(system, path, s_new, res.q, res, abs(hs), hit and any(
            abs(t - s_new) < 1e-12 * max(1.0, abs(t)) for t in list(stops) + [s_end]))
        if o.stop_on_det_change and pt.det_sign != points[-1].det_sign:      # step 8
            return SweepResult(Status.BRANCH_JUMP, points, s, kappa0,
                               f"det J changed sign between s = {s:.6g} and s = {s_new:.6g}: singular point crossed",
                               res)
        if pt.cond_scaled > o.hard_kappa:
            pt.warnings.append("HARD_PLACARD: scaled condition number above 1e8")
        elif pt.cond_scaled > o.soft_kappa_factor * kappa0:
            pt.warnings.append("SOFT_PLACARD: scaled condition number above 100 x design value")
        points.append(pt)                                                     # step 6
        newton_failed = False
        s, q, qd, qdd = s_new, res.q, pt.qd, qdd_new
        if hit:
            targets.pop(0)
        if res.iterations <= o.grow_iters:
            h = min(1.5 * h, o.h_max)
        elif res.iterations >= o.shrink_iters:
            h = 0.5 * h
    return SweepResult(Status.OK, points, s, kappa0, "", last)


def sweep(system: ConstraintSystem, q0: ArrayLike, path: ParameterPath, s_min: float, s_max: float,
          stops: Sequence[float] = (), options: ContinuationOptions | None = None) -> SweepResult:
    """Two-sided sweep from s = 0 (the design position): upward to s_max and, separately, downward to
    s_min (s06 Algorithm C step 9). Points are returned in increasing s; the status, message and
    ``s_reached`` are those of the first non-OK half (downward first). When both halves are OK,
    ``s_reached`` is the upward end (s_max), or s_min when there is no upward half."""
    up = continuation(system, q0, path, s_max, 0.0, [x for x in stops if x >= 0], options) if s_max > 0 else None
    dn = continuation(system, q0, path, s_min, 0.0, [x for x in stops if x <= 0], options) if s_min < 0 else None
    pts: list[SweepPoint] = []
    if dn is not None:
        pts += list(reversed(dn.points))
    if up is not None:
        pts += up.points[1:] if dn is not None else up.points
    halves = [r for r in (dn, up) if r is not None]
    if not halves:
        return continuation(system, q0, path, 0.0, 0.0, stops, options)
    bad = [r for r in halves if r.status is not Status.OK]
    first = bad[0] if bad else halves[0]
    s_reached = first.s_reached if bad else halves[-1].s_reached
    return SweepResult(first.status, pts, s_reached, halves[0].kappa0, first.message, first.last_attempt)


def with_newton(options: ContinuationOptions, **newton_changes: object) -> ContinuationOptions:
    """Copy of ``options`` with some Newton options replaced."""
    return replace(options, newton=replace(options.newton, **newton_changes))
