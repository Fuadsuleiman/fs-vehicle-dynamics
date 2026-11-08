"""Optimisation engine for design from targets (s08 "Recommended engine", "KKT conditions, the stopping test
and the meaning of the multipliers", "Rank deficiency from redundant hardpoints", "Non-convexity, multi-start").

The engine works on a generic smooth problem in **scaled** variables z (s08 "Variable scaling" rule 1):

    min f(z)  with f = ½‖r(z)‖² (least squares) or a general f,
    c_i(z) ≥ 0 (inequalities, Nocedal's sign),  h_k(z) = 0 (equalities),  l ≤ z ≤ u (box).

* Bounds only, residual form: SciPy ``least_squares`` (trust-region reflective, the bounded Levenberg–Marquardt
  family of s08; exact Jacobian; x_scale = 1 because z is already scaled by the packaging box).
* General constraints: SLSQP (line-search SQP with BFGS, s08 "General constraints: SQP") or ``trust-constr``.
* After every local solve the KKT conditions are checked independently of the optimiser (s08 stopping test,
  Nocedal Alg 18.6): the multipliers are re-estimated by bounded linear least squares on the active set
  (λ ≥ 0 for inequalities and bounds, free for equalities), ``kkt_residual = ‖∇f − Aᵀλ‖∞`` is compared with
  ε_opt (1 + |f|) and the violation with ε_feas. With L = f − λᵀc a multiplier is the sensitivity of the optimal
  objective to relaxing its constraint: df*/dδ = −λ (s08 "Multipliers as sensitivities").
* Rank: the SVD of the scaled Jacobian; singular values below 1e-6 σ_max are null directions (s08 rule 1),
  reported by variable name.
* Second-order check: the reduced Hessian Zᵀ ∇²L Z on the null space of the active gradients (s08), with
  ∇²L = JᵀJ (Gauss–Newton, labelled approximate) for least squares, or a central difference of ∇L.

Nothing here raises on a failed evaluation: a problem object reports ``ok(z)``; the design evaluator returns a
finite penalty there (s08: a failed assembly is a rejected step).
"""
from __future__ import annotations

import math
import warnings
from dataclasses import dataclass, field
from enum import Enum
from typing import Sequence

import numpy as np
from numpy.typing import NDArray
from scipy import optimize
from scipy.stats import qmc

Arr = NDArray[np.float64]

#: s08 stopping-test defaults: ε_opt relative, ε_feas absolute in scaled constraint units.
EPS_OPT = 1e-6
EPS_FEAS = 1e-6
#: s08 rule 1: σ_i < 1e-6 σ_max is a null direction; below 1e-3 the direction is reported as weak.
NULL_RTOL = 1e-6
WEAK_RTOL = 1e-3


class DesignStatus(str, Enum):
    """Outcome of a design or a local optimisation run (s12 "Status codes, not crashes")."""

    CONVERGED = "CONVERGED"                    # KKT test met, feasible
    TARGETS_NOT_MET = "TARGETS_NOT_MET"        # converged, but some target residual exceeds its tolerance
    NOT_CONVERGED = "NOT_CONVERGED"            # feasible, KKT test not met (iteration cap, stall)
    INFEASIBLE = "INFEASIBLE"                  # constraints violated at the best point found
    START_NOT_ASSEMBLED = "START_NOT_ASSEMBLED"  # the start point cannot be assembled at some travel point
    ASSEMBLY_FAILED = "ASSEMBLY_FAILED"        # the final design does not assemble over the travel range
    INPUT_ERROR = "INPUT_ERROR"                # problem file rejected

    def __str__(self) -> str:  # pragma: no cover - cosmetic
        return self.value

    @property
    def ok(self) -> bool:
        """True for a converged, feasible design."""
        return self is DesignStatus.CONVERGED


class Problem:
    """Smooth problem in scaled variables. Subclass and override what applies; every method takes z (n,).

    ``residuals``/``jacobian`` define f = ½‖r‖²; otherwise override ``objective``/``gradient``. ``ineq`` and
    ``ineq_jac`` give c(z) ≥ 0 and its Jacobian (m × n); ``eq``/``eq_jac`` likewise for h(z) = 0.
    ``ok(z)`` is False where the model cannot be evaluated (a failed assembly)."""

    n: int = 0
    lb: Arr
    ub: Arr
    var_names: list[str]
    ineq_names: list[str]
    eq_names: list[str]
    least_squares: bool = True
    hessian = None   # optional callable z -> ∇²f (exact), used by the second-order check

    def residuals(self, z: Arr) -> Arr:  # pragma: no cover - interface
        raise NotImplementedError

    def jacobian(self, z: Arr) -> Arr:  # pragma: no cover - interface
        raise NotImplementedError

    def objective(self, z: Arr) -> float:
        r = self.residuals(z)
        return 0.5 * float(r @ r)

    def gradient(self, z: Arr) -> Arr:
        return self.jacobian(z).T @ self.residuals(z)

    def ineq(self, z: Arr) -> Arr:
        return np.zeros(0)

    def ineq_jac(self, z: Arr) -> Arr:
        return np.zeros((0, self.n))

    def eq(self, z: Arr) -> Arr:
        return np.zeros(0)

    def eq_jac(self, z: Arr) -> Arr:
        return np.zeros((0, self.n))

    def ok(self, z: Arr) -> bool:
        return True

    @property
    def has_constraints(self) -> bool:
        return bool(self.ineq_names) or bool(self.eq_names)


class FunctionProblem(Problem):
    """A ``Problem`` from plain callables (for textbook test problems). Each callable takes z."""

    def __init__(self, n: int, *, residuals=None, jacobian=None, objective=None, gradient=None,  # noqa: ANN001
                 ineq=None, ineq_jac=None, eq=None, eq_jac=None, lb=None, ub=None, hessian=None,
                 var_names: Sequence[str] | None = None) -> None:
        self.n = n
        self.lb = np.full(n, -np.inf) if lb is None else np.asarray(lb, float)
        self.ub = np.full(n, np.inf) if ub is None else np.asarray(ub, float)
        self.var_names = list(var_names) if var_names else [f"x{i + 1}" for i in range(n)]
        self._r, self._J, self._f, self._g = residuals, jacobian, objective, gradient
        self._c, self._A, self._h, self._Ah = ineq, ineq_jac, eq, eq_jac
        self.least_squares = residuals is not None
        self.hessian = hessian
        self.ineq_names = [f"c{i + 1}" for i in range(len(ineq(np.zeros(n))))] if ineq else []
        self.eq_names = [f"h{i + 1}" for i in range(len(eq(np.zeros(n))))] if eq else []

    def residuals(self, z: Arr) -> Arr:
        return np.asarray(self._r(z), float)

    def jacobian(self, z: Arr) -> Arr:
        return np.atleast_2d(np.asarray(self._J(z), float))

    def objective(self, z: Arr) -> float:
        return float(self._f(z)) if self._f else super().objective(z)

    def gradient(self, z: Arr) -> Arr:
        return np.asarray(self._g(z), float) if self._g else super().gradient(z)

    def ineq(self, z: Arr) -> Arr:
        return np.atleast_1d(np.asarray(self._c(z), float)) if self._c else np.zeros(0)

    def ineq_jac(self, z: Arr) -> Arr:
        return np.atleast_2d(np.asarray(self._A(z), float)) if self._A else np.zeros((0, self.n))

    def eq(self, z: Arr) -> Arr:
        return np.atleast_1d(np.asarray(self._h(z), float)) if self._h else np.zeros(0)

    def eq_jac(self, z: Arr) -> Arr:
        return np.atleast_2d(np.asarray(self._Ah(z), float)) if self._Ah else np.zeros((0, self.n))


@dataclass
class Multiplier:
    """One active constraint at the solution: λ ≥ 0 (inequality or bound) or free (equality), in objective
    units per unit of the (scaled) constraint; ``df_ddelta`` = −λ is the rate of change of the optimal
    objective when the constraint is relaxed by δ (s08)."""

    name: str
    kind: str            # 'ineq', 'eq', 'lower', 'upper'
    value: float         # constraint value (0 when active)
    multiplier: float

    @property
    def df_ddelta(self) -> float:
        return -self.multiplier


@dataclass
class RankReport:
    """SVD of the scaled Jacobian: singular values, null and weak directions as {variable: component}."""

    singular_values: Arr
    null_directions: list[dict[str, float]]
    weak_directions: list[dict[str, float]]

    @property
    def deficient(self) -> bool:
        return bool(self.null_directions)


@dataclass
class LocalResult:
    """One local optimisation from one start point (scaled variables)."""

    z0: Arr
    z: Arr
    f: float
    status: DesignStatus
    message: str
    method: str
    nfev: int = 0
    njev: int = 0
    kkt_residual: float = math.nan
    max_violation: float = 0.0
    multipliers: list[Multiplier] = field(default_factory=list)
    optimiser_multipliers: dict[str, float] = field(default_factory=dict)
    reduced_hessian_eigs: Arr | None = None
    reduced_hessian_note: str = ""
    rank: RankReport | None = None
    stages: list[str] = field(default_factory=list)


def _var_components(v: Arr, names: Sequence[str], keep: float = 0.05) -> dict[str, float]:
    i = np.argsort(-np.abs(v))
    return {names[k]: float(v[k]) for k in i if abs(v[k]) >= keep * abs(v[i[0]])}


def rank_report(J: Arr, names: Sequence[str]) -> RankReport:
    """s08 rule 1: SVD of the scaled J; directions with σ < 1e-6 σ_max (null) and < 1e-3 σ_max (weak)."""
    if J.size == 0:
        return RankReport(np.zeros(0), [], [])
    _, s, vt = np.linalg.svd(J, full_matrices=True)
    n = J.shape[1]
    sig = np.zeros(n)
    sig[:len(s)] = s
    smax = sig.max() if sig.size else 0.0
    null, weak = [], []
    for k in range(n):
        if sig[k] < NULL_RTOL * smax or smax == 0.0:
            null.append(_var_components(vt[k], names))
        elif sig[k] < WEAK_RTOL * smax:
            weak.append(_var_components(vt[k], names))
    return RankReport(sig, null, weak)


def _active_bounds(p: Problem, z: Arr) -> tuple[list[int], list[int]]:
    tol = 1e-8 * np.where(np.isfinite(p.ub - p.lb), p.ub - p.lb, 1.0) + 1e-10
    lo = [j for j in range(p.n) if np.isfinite(p.lb[j]) and z[j] - p.lb[j] <= tol[j]]
    hi = [j for j in range(p.n) if np.isfinite(p.ub[j]) and p.ub[j] - z[j] <= tol[j]]
    return lo, hi


def kkt_check(p: Problem, z: Arr, act_tol: float = 1e-6) -> tuple[float, float, list[Multiplier], Arr, float]:
    """Independent KKT check at z (s08, Nocedal Thm 12.1 with L = f − λᵀc).

    Returns (kkt_residual ‖∇f − Mλ‖∞, max violation, active multipliers, the active-gradient matrix M (n × k),
    f). Multipliers solve min ‖Mλ − ∇f‖ with λ ≥ 0 for inequalities and bounds and λ free for equalities."""
    f = p.objective(z)
    g = p.gradient(z)
    c, A = p.ineq(z), p.ineq_jac(z)
    h, Ah = p.eq(z), p.eq_jac(z)
    viol = max([0.0] + list(-c[c < 0]) + list(np.abs(h)))
    cols, meta, lo_b, hi_b = [], [], [], []
    for i, ci in enumerate(c):
        if ci <= act_tol:
            cols.append(A[i])
            meta.append(("ineq", p.ineq_names[i], float(ci)))
    for k, hk in enumerate(h):
        cols.append(Ah[k])
        meta.append(("eq", p.eq_names[k], float(hk)))
    lo, hi = _active_bounds(p, z)
    for j in lo:
        cols.append(np.eye(p.n)[j])
        meta.append(("lower", p.var_names[j], float(z[j] - p.lb[j])))
    for j in hi:
        cols.append(-np.eye(p.n)[j])
        meta.append(("upper", p.var_names[j], float(p.ub[j] - z[j])))
    if not cols:
        return float(np.abs(g).max(initial=0.0)), viol, [], np.zeros((p.n, 0)), f
    M = np.array(cols).T
    lb = np.array([-np.inf if m[0] == "eq" else 0.0 for m in meta])
    sol = optimize.lsq_linear(M, g, bounds=(lb, np.full(len(meta), np.inf)), method="bvls", tol=1e-14)
    lam = sol.x
    res = float(np.abs(g - M @ lam).max(initial=0.0))
    mults = [Multiplier(m[1], m[0], m[2], float(lv)) for m, lv in zip(meta, lam)]
    return res, viol, mults, M, f


def reduced_hessian(p: Problem, z: Arr, mults: list[Multiplier], M: Arr, h: float = 1e-5) -> tuple[Arr, str]:
    """Eigenvalues of Zᵀ ∇²L Z on the null space of the strongly active gradients (s08 second-order check).
    ∇²L = exact Hessian if the problem has one, JᵀJ (Gauss–Newton, approximate) for least squares, else a
    central difference of ∇f; the curvature of active nonlinear constraints, −Σλ∇²c, is added by central
    differences of their gradients."""
    n = p.n
    strong = [k for k, m in enumerate(mults) if m.kind == "eq" or m.multiplier > 1e-8]
    if strong:
        Q, R = np.linalg.qr(M[:, strong], mode="complete")
        rk = int(np.sum(np.abs(np.diag(R)) > 1e-10 * max(1.0, np.abs(R).max()))) if R.size else 0
        Z = Q[:, rk:]
    else:
        Z = np.eye(n)
    if Z.shape[1] == 0:
        return np.zeros(0), "no free directions (vertex)"
    if p.hessian is not None:
        H, note = np.asarray(p.hessian(z), float), "exact Hessian"
    elif p.least_squares:
        J = p.jacobian(z)
        H, note = J.T @ J, "approximate: Gauss-Newton J^T J"
    else:
        H = np.zeros((n, n))
        for j in range(n):
            e = np.zeros(n)
            e[j] = h
            H[:, j] = (p.gradient(z + e) - p.gradient(z - e)) / (2 * h)
        H, note = 0.5 * (H + H.T), "central difference of the gradient"
    ineq_l = {m.name: m.multiplier for m in mults if m.kind == "ineq" and m.multiplier > 0}
    eq_l = {m.name: m.multiplier for m in mults if m.kind == "eq"}
    if ineq_l or eq_l:
        Hc = np.zeros((n, n))
        for j in range(n):
            e = np.zeros(n)
            e[j] = h
            col = np.zeros(n)
            for jac, names, lam in ((p.ineq_jac, p.ineq_names, ineq_l), (p.eq_jac, p.eq_names, eq_l)):
                if not lam:
                    continue
                dA = (jac(z + e) - jac(z - e)) / (2 * h)
                for i, nm in enumerate(names):
                    if nm in lam:
                        col += lam[nm] * dA[i]
            Hc[:, j] = col
        H = H - 0.5 * (Hc + Hc.T)
        note += " minus sum(lambda Hess c) by differences"
    return np.linalg.eigvalsh(Z.T @ H @ Z), note


def _clip_inside(p: Problem, z: Arr) -> Arr:
    lb = np.where(np.isfinite(p.lb), p.lb, -1e300)
    ub = np.where(np.isfinite(p.ub), p.ub, 1e300)
    return np.minimum(np.maximum(z, lb), ub)


def local_solve(p: Problem, z0: Arr, method: str = "auto", max_iter: int = 200, ftol: float = 1e-12,
                second_order: bool = True, eps_opt: float = EPS_OPT, eps_feas: float = EPS_FEAS) -> LocalResult:
    """One local optimisation from ``z0`` (scaled), then the independent KKT, rank and second-order checks.

    ``method``: 'auto' (least squares when the problem is bounds-only least squares, SLSQP otherwise), 'lsq',
    'slsqp' or 'trust-constr'. Never raises on an evaluation failure (returns a status)."""
    z0 = _clip_inside(p, np.asarray(z0, float))
    if not p.ok(z0):
        return LocalResult(z0, z0, math.nan, DesignStatus.START_NOT_ASSEMBLED,
                           "the start point cannot be evaluated (assembly failed at a travel point)", method)
    if method == "auto":
        method = "lsq" if (p.least_squares and not p.has_constraints) else "slsqp"
    bounds = optimize.Bounds(p.lb, p.ub)
    opt_mult: dict[str, float] = {}
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        if method == "lsq":
            r = optimize.least_squares(p.residuals, z0, jac=p.jacobian, bounds=(p.lb, p.ub), method="trf",
                                       x_scale=1.0, ftol=ftol, xtol=ftol, gtol=ftol, max_nfev=max_iter)
            z, msg, nfev, njev = r.x, str(r.message), int(r.nfev), int(r.njev or 0)
        elif method == "slsqp":
            cons = []
            if p.ineq_names:
                cons.append({"type": "ineq", "fun": p.ineq, "jac": p.ineq_jac})
            if p.eq_names:
                cons.append({"type": "eq", "fun": p.eq, "jac": p.eq_jac})
            r = optimize.minimize(p.objective, z0, jac=p.gradient, method="SLSQP", bounds=bounds,
                                  constraints=cons, options={"maxiter": max_iter, "ftol": ftol})
            z, msg, nfev, njev = r.x, str(r.message), int(r.nfev), int(r.get("njev", 0))
            mm = r.get("multipliers")
            if isinstance(mm, dict):
                for key, names in (("ineq", p.ineq_names), ("eq", p.eq_names)):
                    for nm, v in zip(names, np.atleast_1d(mm.get(key, []))):
                        opt_mult[nm] = float(v)
        elif method == "trust-constr":
            cons = []
            if p.ineq_names:
                cons.append(optimize.NonlinearConstraint(p.ineq, 0.0, np.inf, jac=p.ineq_jac))
            if p.eq_names:
                cons.append(optimize.NonlinearConstraint(p.eq, 0.0, 0.0, jac=p.eq_jac))
            r = optimize.minimize(p.objective, z0, jac=p.gradient, method="trust-constr", bounds=bounds,
                                  constraints=cons, options={"maxiter": max_iter, "gtol": 1e-10, "xtol": 1e-12})
            z, msg, nfev, njev = r.x, str(r.message), int(r.nfev), int(r.get("njev", 0))
        else:
            raise ValueError(f"unknown method '{method}' (auto | lsq | slsqp | trust-constr)")
    z = _clip_inside(p, np.asarray(z, float))
    if not p.ok(z):
        return LocalResult(z0, z, math.nan, DesignStatus.ASSEMBLY_FAILED, f"{msg}; final point does not assemble",
                           method, nfev, njev)
    res, viol, mults, M, f = kkt_check(p, z)
    st = DesignStatus.CONVERGED
    if viol > eps_feas:
        st = DesignStatus.INFEASIBLE
    elif res > eps_opt * (1.0 + abs(f)):
        st = DesignStatus.NOT_CONVERGED
    out = LocalResult(z0, z, f, st, msg, method, nfev, njev, res, viol, mults, opt_mult)
    if p.least_squares:
        out.rank = rank_report(p.jacobian(z), p.var_names)
    if second_order and st is not DesignStatus.INFEASIBLE:
        out.reduced_hessian_eigs, out.reduced_hessian_note = reduced_hessian(p, z, mults, M)
    return out


def latin_hypercube(lb: Arr, ub: Arr, n: int, seed: int = 0) -> Arr:
    """n points of a Latin hypercube in the box (s08 "Multi-starts"); infinite bounds are replaced by ±1."""
    lo = np.where(np.isfinite(lb), lb, -1.0)
    hi = np.where(np.isfinite(ub), ub, 1.0)
    if n <= 0:
        return np.zeros((0, len(lb)))
    s = qmc.LatinHypercube(d=len(lb), seed=seed).random(n)
    return qmc.scale(s, lo, hi)


def _rank_key(r: LocalResult) -> tuple[int, float]:
    order = {DesignStatus.CONVERGED: 0, DesignStatus.TARGETS_NOT_MET: 0, DesignStatus.NOT_CONVERGED: 1,
             DesignStatus.INFEASIBLE: 2, DesignStatus.ASSEMBLY_FAILED: 3, DesignStatus.START_NOT_ASSEMBLED: 4}
    return order.get(r.status, 5), (r.f if math.isfinite(r.f) else math.inf) + 1e3 * r.max_violation


def multistart(p: Problem, z_seed: Arr, n_starts: int = 0, seed: int = 0, method: str = "auto",
               max_iter: int = 200, second_order: bool = True) -> tuple[LocalResult, list[LocalResult]]:
    """Run ``local_solve`` from the seed and from ``n_starts`` Latin-hypercube points in the box (s08); return
    (best, all runs sorted best first). The second-order check is done only on the best run."""
    starts = [np.asarray(z_seed, float)] + list(latin_hypercube(p.lb, p.ub, n_starts, seed))
    runs = [local_solve(p, z0, method, max_iter, second_order=False) for z0 in starts]
    runs.sort(key=_rank_key)
    best = runs[0]
    if second_order and best.status in (DesignStatus.CONVERGED, DesignStatus.NOT_CONVERGED):
        _, _, mults, M, _ = kkt_check(p, best.z)
        best.reduced_hessian_eigs, best.reduced_hessian_note = reduced_hessian(p, best.z, mults, M)
    return best, runs


def distinct_minima(runs: Sequence[LocalResult], tol: float = 0.05) -> list[LocalResult]:
    """Feasible local minima more than ``tol`` apart in scaled variables (∞-norm), best first (s08: two
    designs with similar f far apart are useful information)."""
    out: list[LocalResult] = []
    for r in runs:
        if r.status not in (DesignStatus.CONVERGED, DesignStatus.NOT_CONVERGED, DesignStatus.TARGETS_NOT_MET):
            continue
        if all(np.abs(r.z - o.z).max() > tol for o in out):
            out.append(r)
    return out
