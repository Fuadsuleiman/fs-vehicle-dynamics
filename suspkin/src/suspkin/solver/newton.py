"""Algorithm N: Newton–Raphson with the s06 safeguards (s06 "Newton–Raphson: Algorithm N").

Scaled residual test on ‖DΦ‖∞ and ‖Δq‖∞, full step first then Armijo backtracking, Garwick's
round-off exit, iteration cap, Levenberg–Marquardt fallback, condition-number estimate, link-length
checksum after convergence, and status codes per s12. Never raises on a solver failure.
"""
from __future__ import annotations

import warnings
from dataclasses import dataclass, field
from typing import Callable, Mapping, Protocol

import numpy as np
import scipy.linalg as sla
from numpy.typing import ArrayLike, NDArray

from suspkin.status import Status

Arr = NDArray[np.float64]


class Problem(Protocol):
    """What Algorithm N needs from a system. ``ConstraintSystem`` implements it."""

    n: int
    m: int

    def residual(self, q: ArrayLike, p: Mapping[str, float]) -> Arr: ...

    def jacobian(self, q: ArrayLike, p: Mapping[str, float]) -> Arr: ...

    def row_scale(self, p: Mapping[str, float]) -> Arr: ...

    def checksum(self, q: ArrayLike, p: Mapping[str, float]) -> float: ...


@dataclass(frozen=True)
class NewtonOptions:
    """Tolerances and constants of s06 Algorithm N (all lengths in mm after row scaling).

    ``line_search=False`` and ``lm_fallback=False`` give plain Newton (used only to reproduce textbook
    iterate tables). ``jacobian_override`` replaces the analytic Jacobian (used by the
    wrong-Jacobian verification test of s06 "Test the convergence rate").
    """

    tol_r: float = 1e-10
    tol_x: float = 1e-10
    tol_g: float = 1e-6
    tol_check: float = 1e-9
    c1: float = 1e-4
    rho: float = 0.5
    n_trial: int = 10
    k_max: int = 25
    line_search: bool = True
    lm_fallback: bool = True
    lm_max_inner: int = 30
    linear_ratio_min: float = 0.1
    jacobian_override: Callable[[Arr, Mapping[str, float]], Arr] | None = None


@dataclass(frozen=True)
class IterRecord:
    """One iteration: index k, ‖DΦ(q_k)‖∞ (mm), ‖Δq_k‖∞ (mm), accepted step length α, method, and the
    iterate q_k at which the residual was evaluated."""

    k: int
    residual_inf: float
    step_inf: float
    alpha: float
    method: str
    q: Arr | None = None


@dataclass
class NewtonResult:
    """Outcome of one position solve (s06 N step 12 return list)."""

    q: Arr
    status: Status
    iterations: int
    residual_inf: float
    step_inf: float
    checksum: float
    cond_scaled: float
    sigma_min: float
    pivot_ratio: float
    history: list[IterRecord] = field(default_factory=list)
    flags: set[Status] = field(default_factory=set)
    message: str = ""

    @property
    def ok(self) -> bool:
        """True when the status is OK (the checksum passed)."""
        return self.status is Status.OK

    @property
    def step_ratios(self) -> list[float]:
        """‖Δq_k‖/‖Δq_{k−1}‖ over the history (linear-convergence diagnostic, s06 N step 10)."""
        s = [h.step_inf for h in self.history]
        return [s[i] / s[i - 1] for i in range(1, len(s)) if s[i - 1] > 0]

    @property
    def quadratic_ratios(self) -> list[float]:
        """‖Δq_k‖/‖Δq_{k−1}‖² (bounded for quadratic convergence, s06 N step 10)."""
        s = [h.step_inf for h in self.history]
        return [s[i] / s[i - 1] ** 2 for i in range(1, len(s)) if s[i - 1] > 0]


def _diagnostics(J: Arr, D: Arr) -> tuple[float, float, float]:
    """Scaled 2-norm condition number of DJ, σ_min, and LU pivot ratio min|u_ii|/max|u_ii| (s06 placards)."""
    Js = D[:, None] * J
    if not np.all(np.isfinite(Js)) or Js.size == 0:
        return float("inf"), 0.0, 0.0
    from suspkin.solver.rank import singular_values
    s = singular_values(Js)
    cond = float(s[0] / s[-1]) if s[-1] > 0 else float("inf")
    piv = 0.0
    if Js.shape[0] == Js.shape[1]:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            lu, _ = sla.lu_factor(Js, check_finite=False)
        d = np.abs(np.diag(lu))
        piv = float(d.min() / d.max()) if d.max() > 0 else 0.0
    return cond, float(s[-1]), piv


def _linear_flag(history: list[IterRecord], ratio_min: float) -> bool:
    """s06 N step 10 / LINEAR_CONVERGENCE: some run of four consecutive step ratios ‖Δq_k‖/‖Δq_{k−1}‖
    agrees to 10 % with a mean in [ratio_min, 1). A run is searched for, not only the tail, because at a
    singular root the last steps sit at the round-off floor and lose the constant ratio."""
    s = [h.step_inf for h in history if h.step_inf > 0]
    r = np.array([s[i] / s[i - 1] for i in range(1, len(s))])
    for i in range(len(r) - 3):
        w = r[i:i + 4]
        m = w.mean()
        if ratio_min <= m < 1.0 and np.all(np.abs(w - m) <= 0.1 * m):
            return True
    return False


class _Ctx:
    """Shared evaluation helpers for one solve."""

    def __init__(self, problem: Problem, p: Mapping[str, float], opts: NewtonOptions) -> None:
        self.pb, self.p, self.o = problem, p, opts
        self.D = np.asarray(problem.row_scale(p), dtype=float)

    def phi(self, q: Arr) -> Arr:
        return np.asarray(self.pb.residual(q, self.p), dtype=float)

    def jac(self, q: Arr) -> Arr:
        if self.o.jacobian_override is not None:
            return np.asarray(self.o.jacobian_override(q, self.p), dtype=float)
        return np.asarray(self.pb.jacobian(q, self.p), dtype=float)

    def merit(self, q: Arr) -> float:
        r = self.D * self.phi(q)
        return 0.5 * float(r @ r) if np.all(np.isfinite(r)) else float("inf")


def _finish(ctx: _Ctx, q: Arr, status: Status, k: int, hist: list[IterRecord], msg: str = "") -> NewtonResult:
    """s06 N step 12: link-length checksum, residual recomputation and diagnostics."""
    o = ctx.o
    phi = ctx.phi(q)
    r_inf = float(np.abs(ctx.D * phi).max(initial=0.0)) if np.all(np.isfinite(phi)) else float("inf")
    try:
        chk = float(ctx.pb.checksum(q, ctx.p))
    except (FloatingPointError, ValueError):
        chk = float("inf")
    J = ctx.jac(q)
    cond, smin, piv = _diagnostics(J, ctx.D)
    flags: set[Status] = set()
    if status is Status.OK and not (chk <= o.tol_check and r_inf <= o.tol_check):
        status = Status.ACCURACY_LOST
        msg = msg or f"checksum {chk:.3e} mm or residual {r_inf:.3e} mm exceeds tol_check {o.tol_check:g}"
    if _linear_flag(hist, o.linear_ratio_min):
        flags.add(Status.LINEAR_CONVERGENCE)
    step = hist[-1].step_inf if hist else 0.0
    return NewtonResult(q=q, status=status, iterations=k, residual_inf=r_inf, step_inf=step, checksum=chk,
                        cond_scaled=cond, sigma_min=smin, pivot_ratio=piv, history=hist, flags=flags,
                        message=msg)


def _lm(ctx: _Ctx, q: Arr, k0: int, hist: list[IterRecord]) -> NewtonResult:
    """s06 N step 11: Levenberg–Marquardt on DΦ, solved as the stacked least-squares problem
    [J_s; √λ S] p = −[r; 0] (Nocedal & Wright eq 10.31), λ0 = 1e-3 max diag, ×4 on rejection,
    ÷3 after a ratio above 0.75; NO_SOLUTION at a stationary point with ‖DΦ‖∞ > tol_check."""
    o, D = ctx.o, ctx.D
    lam: float | None = None
    stalled = 0
    q = q.copy()
    for k in range(k0, o.k_max):
        r = D * ctx.phi(q)
        Js = D[:, None] * ctx.jac(q)
        if not (np.all(np.isfinite(r)) and np.all(np.isfinite(Js))):
            return _finish(ctx, q, Status.NO_SOLUTION, k, hist, "non-finite residual or Jacobian in LM")
        g = Js.T @ r
        H = np.sum(Js * Js, axis=0)  # diag(J_sᵀ J_s)
        if lam is None:
            lam = 1e-3 * float(H.max()) if H.max() > 0 else 1e-3
        r_inf = float(np.abs(r).max())
        if r_inf <= o.tol_r and hist and hist[-1].step_inf <= o.tol_x:
            return _finish(ctx, q, Status.OK, k, hist)
        scale_g = 1e-12 * max(1.0, float(np.linalg.norm(r))) * max(float(np.linalg.norm(Js)), 1e-300)
        if float(np.linalg.norm(g)) <= scale_g:
            if r_inf > o.tol_check:
                return _finish(ctx, q, Status.NO_SOLUTION, k, hist,
                               f"merit function stationary at ||D Phi||inf = {r_inf:.3e} mm")
            # stationary with Phi = 0 to tol_check: a root where the Jacobian is singular (a solve that starts or
            # lands exactly on a lock-up root, where the zero pivot sent it here). No step can reduce a zero merit,
            # so without this exit LM would report NO_SOLUTION at a solution; _finish still checks the checksum.
            return _finish(ctx, q, Status.OK, k, hist)
        f0 = 0.5 * float(r @ r)
        q_k = q.copy()
        accepted = False
        for _ in range(o.lm_max_inner):
            S = np.sqrt(lam * np.maximum(H, 1e-300))
            A = np.vstack([Js, np.diag(S)])
            dq = np.linalg.lstsq(A, -np.concatenate([r, np.zeros(Js.shape[1])]), rcond=None)[0]
            pred = f0 - 0.5 * float(np.sum((r + Js @ dq) ** 2))
            ared = f0 - ctx.merit(q + dq)
            ratio = ared / pred if pred > 0 else -1.0
            if ratio > 1e-4:
                q = q + dq
                if ratio > 0.75:
                    lam /= 3.0
                accepted = True
                break
            lam *= 4.0
        if not accepted:
            return _finish(ctx, q, Status.NO_SOLUTION, k, hist, "LM could not reduce the merit function")
        # stationary point of f with Phi != 0 (s06 N step 11): three accepted LM steps that each reduce
        # f by less than 1e-6 relative while ||D Phi||inf stays above tol_check
        stalled = stalled + 1 if (ared < 1e-6 * f0 and r_inf > o.tol_check) else 0
        if stalled >= 3:
            hist.append(IterRecord(k, r_inf, float(np.abs(dq).max()), 1.0, "LM", q_k))
            return _finish(ctx, q, Status.NO_SOLUTION, k + 1, hist,
                           f"merit function stationary at ||D Phi||inf = {r_inf:.3e} mm")
        step = float(np.abs(dq).max())
        hist.append(IterRecord(k, r_inf, step, 1.0, "LM", q_k))
        r_new = float(np.abs(D * ctx.phi(q)).max())
        if r_new <= o.tol_r and step <= o.tol_x:
            return _finish(ctx, q, Status.OK, k + 1, hist)
    return _finish(ctx, q, Status.NOT_CONVERGED, o.k_max, hist, "iteration cap reached in LM")


def _newton_step(ctx: _Ctx, q: Arr, phi: Arr) -> Arr | None:
    """Steps 3–4: LU with partial pivoting; None if a pivot is exactly zero or values are not finite."""
    J = ctx.jac(q)
    if not (np.all(np.isfinite(J)) and np.all(np.isfinite(phi))) or J.shape[0] != J.shape[1]:
        return None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        lu, piv = sla.lu_factor(J, check_finite=False)
    if np.any(np.diag(lu) == 0.0):
        return None
    dq = sla.lu_solve((lu, piv), -phi, check_finite=False)
    return dq if np.all(np.isfinite(dq)) else None


def solve_position(problem: Problem, q0: ArrayLike, p: Mapping[str, float],
                   options: NewtonOptions | None = None) -> NewtonResult:
    """One position solve at fixed parameters p (driver targets, link lengths): s06 Algorithm N.

    Parameters
    ----------
    problem : square system (``ConstraintSystem`` with as many driver rows as DOF, or any ``Problem``).
    q0 : start (mm), usually the predictor of Algorithm C.
    p : full parameter dict (mm).

    Returns
    -------
    NewtonResult with q (mm), status (``Status``), iteration count, ‖DΦ‖∞ (mm), last step (mm),
    link checksum (mm), scaled condition number, σ_min, LU pivot ratio, per-iteration history and
    flags (``LINEAR_CONVERGENCE``). Never raises on a solver failure.
    """
    o = options or NewtonOptions()
    ctx = _Ctx(problem, p, o)
    q = np.array(q0, dtype=float)
    hist: list[IterRecord] = []
    d_prev: float | None = None
    with np.errstate(all="ignore"):
        bad = [k for k, v in p.items() if not np.isfinite(v)]
        if bad or not np.all(np.isfinite(q)):                          # s12: test inputs first (Dixon IE 1)
            return _finish(ctx, q, Status.INPUT_OUT_OF_RANGE, 0, hist,
                           f"non-finite parameter(s) {bad}" if bad else "non-finite start coordinates")
        for k in range(o.k_max):
            q_k = q.copy()
            phi = ctx.phi(q)                                               # step 2
            r = ctx.D * phi
            r_inf = float(np.abs(r).max(initial=0.0)) if np.all(np.isfinite(r)) else float("inf")
            f = 0.5 * float(r @ r) if np.isfinite(r_inf) else float("inf")
            dq = _newton_step(ctx, q, phi)                                 # steps 3–4
            if dq is None:
                if not o.lm_fallback:
                    return _finish(ctx, q, Status.SINGULAR_JACOBIAN, k, hist, "zero pivot")
                res = _lm(ctx, q, k, hist)                                 # step 11
                if res.status is Status.NO_SOLUTION and not np.isfinite(res.residual_inf):
                    res.status = Status.SINGULAR_JACOBIAN
                return res
            nd = float(np.abs(dq).max(initial=0.0))
            if r_inf <= o.tol_r and nd <= o.tol_x:                         # step 5
                hist.append(IterRecord(k, r_inf, nd, 1.0, "N", q_k))
                return _finish(ctx, q + dq, Status.OK, k + 1, hist)
            if d_prev is not None and nd < o.tol_g and nd >= d_prev:       # step 6 (Garwick)
                hist.append(IterRecord(k, r_inf, nd, 0.0, "garwick", q_k))
                st = Status.OK if r_inf <= o.tol_check else Status.ACCURACY_LOST
                return _finish(ctx, q, st, k, hist, "Garwick exit at the round-off floor")
            alpha = 1.0                                                    # step 7
            if o.line_search:                                              # step 8
                trials = 0
                while ctx.merit(q + alpha * dq) > (1.0 - 2.0 * o.c1 * alpha) * f and trials < o.n_trial:
                    alpha *= o.rho
                    trials += 1
                if trials == o.n_trial and ctx.merit(q + alpha * dq) > (1.0 - 2.0 * o.c1 * alpha) * f:
                    hist.append(IterRecord(k, r_inf, nd, 0.0, "N-rejected", q_k))
                    if not o.lm_fallback:
                        return _finish(ctx, q, Status.NOT_CONVERGED, k + 1, hist, "line search failed")
                    return _lm(ctx, q, k, hist)                            # step 11
            q = q + alpha * dq                                             # step 9
            d_prev = nd if alpha == 1.0 else None
            hist.append(IterRecord(k, r_inf, nd, alpha, "N", q_k))              # step 10
        return _finish(ctx, q, Status.NOT_CONVERGED, o.k_max, hist, "iteration cap k_max reached")


@dataclass
class GenericProblem:
    """A square system given by callables, for textbook cases that are not suspension corners
    (Haug Ex 4.3.1, Nikravesh Ex 3.13). Units are whatever the callables use; row scale is 1."""

    fun: Callable[[Arr], ArrayLike]
    jac: Callable[[Arr], ArrayLike]
    n: int

    def __post_init__(self) -> None:
        self.m = self.n

    def residual(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        return np.atleast_1d(np.asarray(self.fun(np.asarray(q, float)), dtype=float))

    def jacobian(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        return np.atleast_2d(np.asarray(self.jac(np.asarray(q, float)), dtype=float))

    def row_scale(self, p: Mapping[str, float]) -> Arr:
        return np.ones(self.m)

    def checksum(self, q: ArrayLike, p: Mapping[str, float]) -> float:
        return float(np.abs(self.residual(q, p)).max())
