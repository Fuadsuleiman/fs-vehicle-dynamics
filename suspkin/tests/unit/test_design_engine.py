"""Exit gate (f): the s08 / part2 G7 textbook optimisation cases through the design engine (suspkin.design.engine).

Each case runs through ``local_solve`` (or ``multistart``) and the independent KKT check, so the multipliers
compared here are the engine's own estimates on the active set (L = f − λᵀc, λ ≥ 0 for c ≥ 0), not SciPy's.
Expected values come from tests/reference/testcases/part2.yaml.
"""
import math

import numpy as np
import pytest

from suspkin.design.engine import (DesignStatus, FunctionProblem, kkt_check, latin_hypercube, local_solve,
                                   multistart, rank_report)


def _tol(case, key="default"):
    t = case["tolerance"]
    return t.get("by_key", {}).get(key, t["default"]).get("abs", 1e-6)


def _mult(res, name):
    return next(m.multiplier for m in res.multipliers if m.name == name)


def test_noc20_rosenbrock_least_squares_and_general_form(part2_cases):
    c = part2_cases["TC-NOC-20"]
    ls = FunctionProblem(2, residuals=lambda x: np.array([10 * (x[1] - x[0] ** 2), 1 - x[0]]),
                         jacobian=lambda x: np.array([[-20 * x[0], 10.0], [-1.0, 0.0]]))
    r = local_solve(ls, c["inputs"]["x0"])
    assert r.status is DesignStatus.CONVERGED and r.method == "lsq"
    assert np.allclose(r.z, c["expected"]["x_star"], atol=_tol(c)) and r.f < 1e-20
    gen = FunctionProblem(2, objective=lambda x: 100 * (x[1] - x[0] ** 2) ** 2 + (1 - x[0]) ** 2,
                          gradient=lambda x: np.array([-400 * x[0] * (x[1] - x[0] ** 2) - 2 * (1 - x[0]),
                                                       200 * (x[1] - x[0] ** 2)]))
    r = local_solve(gen, c["inputs"]["x0"], method="slsqp")
    assert np.allclose(r.z, c["expected"]["x_star"], atol=1e-3)


def test_noc21_equality_qp_multipliers(part2_cases):
    c = part2_cases["TC-NOC-21"]
    G, d = np.array(c["inputs"]["G"], float), np.array(c["inputs"]["d"], float)
    A, b = np.array(c["inputs"]["A"], float), np.array(c["inputs"]["b"], float)
    p = FunctionProblem(3, objective=lambda x: 0.5 * x @ G @ x + d @ x, gradient=lambda x: G @ x + d,
                        eq=lambda x: A @ x - b, eq_jac=lambda x: A, hessian=lambda x: G)
    r = local_solve(p, np.zeros(3))
    assert r.status is DesignStatus.CONVERGED
    assert np.allclose(r.z, c["expected"]["x_star"], atol=1e-8)
    lam = [_mult(r, "h1"), _mult(r, "h2")]
    assert np.allclose(lam, c["expected"]["lambda_star"], atol=1e-7)


def test_noc22_active_set_qp_corrected_multiplier(part2_cases):
    """x* = (1.4, 1.7) with constraint 1 active and λ₁ = 0.8 (the part2 correction of the book's 1.25)."""
    c = part2_cases["TC-NOC-22"]
    Ac = np.array([[1, -2], [-1, -2], [-1, 2], [1, 0], [0, 1]], float)
    bc = np.array([2, 6, 2, 0, 0], float)
    p = FunctionProblem(2, objective=lambda x: (x[0] - 1) ** 2 + (x[1] - 2.5) ** 2,
                        gradient=lambda x: np.array([2 * (x[0] - 1), 2 * (x[1] - 2.5)]),
                        ineq=lambda x: Ac @ x + bc, ineq_jac=lambda x: Ac)
    r = local_solve(p, c["inputs"]["x0"])
    assert r.status is DesignStatus.CONVERGED
    assert np.allclose(r.z, c["expected"]["x_star"], atol=_tol(c))
    active = [m.name for m in r.multipliers if m.multiplier > 1e-9]
    assert active == ["c1"] and abs(_mult(r, "c1") - c["expected"]["lambda_1"]) < _tol(c)


def _circle(extra=None):
    cons = [lambda x: 2 - x @ x] + ([extra[0]] if extra else [])
    jac = [lambda x: -2 * x] + ([extra[1]] if extra else [])
    return FunctionProblem(2, objective=lambda x: x[0] + x[1], gradient=lambda x: np.ones(2),
                           ineq=lambda x: np.array([f(x) for f in cons]), ineq_jac=lambda x: np.array([g(x) for g in jac]))


def test_noc23_kkt_examples_12_1_to_12_8(part2_cases):
    c = part2_cases["TC-NOC-23"]["expected"]
    tol = _tol(part2_cases["TC-NOC-23"])
    # 12.1: equality, multiplier sign is meaningful only for L = f − λ h
    p = FunctionProblem(2, objective=lambda x: x[0] + x[1], gradient=lambda x: np.ones(2),
                        eq=lambda x: np.array([x @ x - 2]), eq_jac=lambda x: np.array([2 * x]))
    r = local_solve(p, [-0.5, -1.5])
    assert np.allclose(r.z, c["ex12_1"]["x"], atol=tol) and abs(_mult(r, "h1") - c["ex12_1"]["lambda"]) < tol
    # 12.2: inequality, and the multiplier as a sensitivity: relaxing the disc to 2 + δ changes f* by −λ δ
    r = local_solve(_circle(), [0.5, -1.5])
    assert np.allclose(r.z, c["ex12_2"]["x"], atol=tol) and abs(_mult(r, "c1") - c["ex12_2"]["lambda"]) < tol
    dlt = 1e-4
    relaxed = FunctionProblem(2, objective=lambda x: x[0] + x[1], gradient=lambda x: np.ones(2),
                              ineq=lambda x: np.array([2 + dlt - x @ x]), ineq_jac=lambda x: np.array([-2 * x]))
    rr = local_solve(relaxed, [0.5, -1.5])
    assert abs((rr.f - r.f) / dlt - r.multipliers[0].df_ddelta) < 1e-4
    # 12.3
    r = local_solve(_circle((lambda x: x[1], lambda x: np.array([0.0, 1.0]))), [0.5, 0.5])
    assert np.allclose(r.z, c["ex12_3"]["x"], atol=tol)
    assert np.allclose([_mult(r, "c1"), _mult(r, "c2")], c["ex12_3"]["lambda"], atol=tol)
    # 12.4: diamond
    D = np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]], float)
    p = FunctionProblem(2, objective=lambda x: (x[0] - 1.5) ** 2 + (x[1] - 0.5) ** 4,
                        gradient=lambda x: np.array([2 * (x[0] - 1.5), 4 * (x[1] - 0.5) ** 3]),
                        ineq=lambda x: 1 + D @ x, ineq_jac=lambda x: D)
    r = local_solve(p, [0.0, 0.0])
    lam = [next((m.multiplier for m in r.multipliers if m.name == f"c{i}"), 0.0) for i in range(1, 5)]
    assert np.allclose(r.z, c["ex12_4"]["x"], atol=tol) and np.allclose(lam, c["ex12_4"]["lambda"], atol=tol)
    # 12.8: strict local minimum with an indefinite Hessian of the Lagrangian; reduced Hessian 1.4 > 0
    p = FunctionProblem(2, objective=lambda x: -0.1 * (x[0] - 4) ** 2 + x[1] ** 2,
                        gradient=lambda x: np.array([-0.2 * (x[0] - 4), 2 * x[1]]),
                        ineq=lambda x: np.array([x @ x - 1]), ineq_jac=lambda x: np.array([2 * x]),
                        hessian=lambda x: np.diag([-0.2, 2.0]))
    r = local_solve(p, [1.5, 0.3])
    assert np.allclose(r.z, c["ex12_8"]["x"], atol=tol) and abs(_mult(r, "c1") - c["ex12_8"]["lambda"]) < tol
    assert r.reduced_hessian_eigs.shape == (1,)
    assert abs(r.reduced_hessian_eigs[0] - c["ex12_8"]["projected_hessian"]) < 1e-6


def test_noc25_sqp_test_problem(part2_cases):
    c = part2_cases["TC-NOC-25"]

    def h(x):
        return np.array([x @ x - 10, x[1] * x[2] - 5 * x[3] * x[4], x[0] ** 3 + x[1] ** 3 + 1])

    def hj(x):
        return np.array([2 * x, [0, x[2], x[1], -5 * x[4], -5 * x[3]], [3 * x[0] ** 2, 3 * x[1] ** 2, 0, 0, 0]])

    def f(x):
        return math.exp(np.prod(x)) - 0.5 * (x[0] ** 3 + x[1] ** 3 + 1) ** 2

    def g(x):
        e = math.exp(np.prod(x))
        gp = np.array([np.prod(np.delete(x, i)) for i in range(5)]) * e
        s = x[0] ** 3 + x[1] ** 3 + 1
        gp[0] -= s * 3 * x[0] ** 2
        gp[1] -= s * 3 * x[1] ** 2
        return gp

    p = FunctionProblem(5, objective=f, gradient=g, eq=h, eq_jac=hj)
    r = local_solve(p, c["inputs"]["x0"])
    assert r.status is DesignStatus.CONVERGED
    assert np.allclose(r.z, c["expected"]["x_star"], atol=_tol(c)) and abs(r.f - c["expected"]["f_star"]) < _tol(c)


def test_noc31_extended_rosenbrock_least_squares(part2_cases):
    c = part2_cases["TC-NOC-31"]
    n = c["inputs"]["n"]

    def res(x):
        return np.concatenate([10 * (x[1::2] - x[0::2] ** 2), 1 - x[0::2]])

    def jac(x):
        J = np.zeros((n, n))
        for i in range(n // 2):
            J[i, 2 * i], J[i, 2 * i + 1] = -20 * x[2 * i], 10.0
            J[n // 2 + i, 2 * i] = -1.0
        return J

    r = local_solve(FunctionProblem(n, residuals=res, jacobian=jac), -np.ones(n))
    assert np.allclose(r.z, c["expected"]["x_star"], atol=_tol(c)) and r.f < c["tolerance"]["by_key"]["f_star"]["abs"]


def test_tho01_benchmarks_by_multistart_in_the_box(part2_cases):
    """Thomas et al. benchmark minima reached by the gradient engine with Latin-hypercube multi-start (s08);
    BO itself is not implemented (s08: not the default when exact gradients exist)."""
    c = part2_cases["TC-THO-01"]
    a, b, cc, r_, s, t = 1.0, 5.1 / (4 * math.pi ** 2), 5 / math.pi, 6.0, 10.0, 1 / (8 * math.pi)

    def br(x):
        return a * (x[1] - b * x[0] ** 2 + cc * x[0] - r_) ** 2 + s * (1 - t) * math.cos(x[0]) + s

    def brg(x):
        u = x[1] - b * x[0] ** 2 + cc * x[0] - r_
        return np.array([2 * a * u * (-2 * b * x[0] + cc) - s * (1 - t) * math.sin(x[0]), 2 * a * u])

    lb, ub = [c["inputs"]["branin_hoo"]["y1"][0], c["inputs"]["branin_hoo"]["y2"][0]], \
        [c["inputs"]["branin_hoo"]["y1"][1], c["inputs"]["branin_hoo"]["y2"][1]]
    p = FunctionProblem(2, objective=br, gradient=brg, lb=lb, ub=ub)
    best, runs = multistart(p, np.array([0.0, 0.0]), n_starts=12, seed=3, method="slsqp")
    assert abs(best.f - c["expected"]["branin_min"]) < _tol(c) and len(runs) == 13
    B = c["inputs"]["rosenbrock_box"]
    p = FunctionProblem(2, residuals=lambda x: np.array([10 * (x[1] - x[0] ** 2), 1 - x[0]]),
                        jacobian=lambda x: np.array([[-20 * x[0], 10.0], [-1.0, 0.0]]), lb=[B[0]] * 2, ub=[B[1]] * 2)
    best, _ = multistart(p, np.array([-1.2, 1.0]), n_starts=4, seed=1)
    assert best.f < _tol(c)


def test_bounds_multiplier_and_projected_gradient():
    """A bound multiplier is the outward component of ∇f (s08 'Bounds are constraints too')."""
    p = FunctionProblem(2, residuals=lambda x: np.array([x[0] - 3.0, x[1] + 1.0]), jacobian=lambda x: np.eye(2),
                        lb=[-1.0, 0.0], ub=[1.0, 2.0])
    r = local_solve(p, [0.0, 1.0])
    assert np.allclose(r.z, [1.0, 0.0])
    m = {(x.kind, x.name): x.multiplier for x in r.multipliers}
    assert abs(m[("upper", "x1")] - 2.0) < 1e-8 and abs(m[("lower", "x2")] - 1.0) < 1e-8
    res, viol, *_ = kkt_check(p, r.z)
    assert res < 1e-8 and viol == 0.0


def test_rank_report_names_the_null_direction():
    """s08 rule 1: a variable the residuals do not see is reported as a null direction by name."""
    J = np.array([[1.0, 0.0, 2.0], [0.0, 1.0, 0.0]])
    rk = rank_report(J, ["a", "b", "c"])
    assert rk.deficient and len(rk.null_directions) == 1
    d = rk.null_directions[0]
    assert set(d) == {"a", "c"} and abs(abs(d["c"]) / abs(d["a"]) - 0.5) < 1e-12


def test_latin_hypercube_stays_in_the_box():
    X = latin_hypercube(np.array([-1.0, 10.0]), np.array([1.0, 20.0]), 50, seed=2)
    assert X.shape == (50, 2) and X[:, 0].min() >= -1 and X[:, 0].max() <= 1 and X[:, 1].min() >= 10
    # one sample per stratum in each dimension
    assert len(set(np.floor((X[:, 0] + 1) / 2 * 50).astype(int))) == 50


@pytest.mark.parametrize("start", [7.0, math.nan])
def test_failed_start_is_a_status(start):
    """An evaluation that fails at the start returns START_NOT_ASSEMBLED, never an exception."""
    class P(FunctionProblem):
        def ok(self, z):
            return np.all(np.isfinite(z)) and z[0] < 5.0

    p = P(1, residuals=lambda x: np.array([x[0] - 1.0]), jacobian=lambda x: np.ones((1, 1)))
    r = local_solve(p, [start])
    assert r.status is DesignStatus.START_NOT_ASSEMBLED
