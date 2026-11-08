"""Algorithm N on textbook systems that are not suspension corners (s06 "Lock-up and bifurcation",
"Convergence diagnostics"; part 1 cases TC-HAU-02, TC-NIK-05, TC-HAU-03)."""
import math

import numpy as np
from verify_part1 import compare

from suspkin.solver import GenericProblem, NewtonOptions, solve_position
from suspkin.status import Status

PLAIN = NewtonOptions(line_search=False, lm_fallback=False)


def haug431(t):
    l2 = 0.5
    return GenericProblem(lambda q: [(q[0] - math.cos(t)) ** 2 + math.sin(t) ** 2 - l2],
                          lambda q: [[2.0 * (q[0] - math.cos(t))]], 1)


def test_haug_ex431_regular_root(part1_cases):
    """TC-HAU-02 case 1: quadratic convergence to (2 + sqrt 2)/2 with the book's iterates."""
    case = part1_cases["TC-HAU-02"]
    pb = haug431(0.0)
    res = solve_position(pb, [2.0], {})
    assert res.status is Status.OK and res.iterations == 5
    qs = [h.q[0] for h in res.history][:4]
    out = {"case1_q": qs, "case1_Phi": [pb.residual([x], {})[0] for x in qs],
           "case1_Phiq": [pb.jacobian([x], {})[0, 0] for x in qs], "case1_root": res.q[0]}
    exp = {k: case["expected"][k] for k in out}
    assert not compare(exp, out, case["tolerance"])
    assert Status.LINEAR_CONVERGENCE not in res.flags
    # bounded |dq_k|/|dq_k-1|^2, settling to f''/(2 f') = 1/sqrt(2) at the root (quadratic convergence)
    np.testing.assert_allclose(res.quadratic_ratios[:3], [2 / 3, 0.70588, 1 / math.sqrt(2)], atol=1e-4)


def test_haug_ex431_singular_root_is_linear(part1_cases):
    """TC-HAU-02 case 2: at the lock-up root the error halves each step; Algorithm N flags it."""
    case = part1_cases["TC-HAU-02"]
    root = math.sqrt(2) / 2
    res = solve_position(haug431(math.pi / 4), [1.0], {})
    assert res.status is Status.NOT_CONVERGED and res.iterations == 25
    assert Status.LINEAR_CONVERGENCE in res.flags
    err = [abs(h.q[0] - root) for h in res.history]
    first = next(i for i, e in enumerate(err) if e <= 1e-6)
    out = {"case2_error": err[:6], "case2_ratio": err[10] / err[9], "case2_iters_to_1em6": first}
    exp = {k: case["expected"][k] for k in out}
    assert not compare(exp, out, case["tolerance"])
    np.testing.assert_allclose(res.step_ratios[:15], 0.5, atol=1e-6)


def test_haug_ex431_no_solution_reported(part1_cases):
    """TC-HAU-02 case 3: beyond lock-up there is no root. Plain Newton meanders exactly as printed;
    Algorithm N must report failure (NO_SOLUTION), never return the last iterate as solved."""
    case = part1_cases["TC-HAU-02"]
    pb = haug431(3 * math.pi / 8)
    plain = solve_position(pb, [1.0], {}, NewtonOptions(line_search=False, lm_fallback=False, k_max=16))
    qs = [h.q[0] for h in plain.history]
    out = {"case3_q_first9": qs[:9], "case3_min_abs_Phi": min(abs(pb.residual([x], {})[0]) for x in qs)}
    exp = {k: case["expected"][k] for k in out}
    assert not compare(exp, out, case["tolerance"])
    assert plain.status is not Status.OK
    res = solve_position(pb, [1.0], {})
    assert res.status is Status.NO_SOLUTION
    assert abs(res.q[0] - math.cos(3 * math.pi / 8)) < 1e-6   # stationary point of the merit function
    assert res.residual_inf > 0.35


def test_nikravesh_ex313_iterates(part1_cases):
    """TC-NIK-05: two-unknown Newton iterates from the printed start; the start picks the branch."""
    case = part1_cases["TC-NIK-05"]
    p1 = math.radians(30.0)
    pb = GenericProblem(
        lambda x: [2 * math.cos(x[0]) - x[1] + 10 * math.cos(p1), 2 * math.sin(x[0]) - 4 + 10 * math.sin(p1)],
        lambda x: [[-2 * math.sin(x[0]), -1.0], [2 * math.cos(x[0]), 0.0]], 2)
    res = solve_position(pb, [5.59, 10.0], {})
    assert res.status is Status.OK
    its = [list(h.q) for h in res.history][:3]
    out = {"iterates": its, "residuals": [list(pb.residual(q, {})) for q in its], "solution": list(res.q)}
    assert not compare(case["expected"], out, case["tolerance"])
    np.testing.assert_allclose(res.q, [11 * math.pi / 6, 6 * math.sqrt(3)], atol=1e-12)


def test_haug_prob453_residual_history(part1_cases):
    """TC-HAU-03: Newton from the printed start to the exact answer, residual history and velocity."""
    case = part1_cases["TC-HAU-03"]
    w, t = math.pi, 1.0 / 3.0

    def f(q):
        p1, x2, y2, p2, p3 = q
        return [x2 - 4 * math.cos(p1) - 3 * math.cos(p2), y2 - 4 * math.sin(p1) - 3 * math.sin(p2),
                4 - 4 * math.cos(p1) - 6 * math.cos(p2) + 6 * math.cos(p3),
                4 * math.sin(p1) + 6 * math.sin(p2) - 6 * math.sin(p3), p1 - w * t]

    def jac(q):
        p1, x2, y2, p2, p3 = q
        return [[4 * math.sin(p1), 1, 0, 3 * math.sin(p2), 0], [-4 * math.cos(p1), 0, 1, -3 * math.cos(p2), 0],
                [4 * math.sin(p1), 0, 0, 6 * math.sin(p2), -6 * math.sin(p3)],
                [4 * math.cos(p1), 0, 0, 6 * math.cos(p2), -6 * math.cos(p3)], [1, 0, 0, 0, 0]]
    pb = GenericProblem(f, jac, 5)
    res = solve_position(pb, case["inputs"]["start"], {})
    assert res.status is Status.OK
    qdot = np.linalg.solve(pb.jacobian(res.q, {}), [0, 0, 0, 0, w])
    out = {"q": list(res.q), "qdot": list(qdot), "residual_history": [h.residual_inf for h in res.history][:4]}
    exp = {k: case["expected"][k] for k in out}
    assert not compare(exp, out, case["tolerance"])


def test_nocedal_1130_quadratic_steps():
    """s06 check: Nocedal & Wright (11.30) from (-0.5, 1.4); Algorithm N steps 0.44, 5.5e-2, 1.6e-4, 1.8e-8."""
    pb = GenericProblem(
        lambda x: [(x[0] + 3) * (x[1] ** 3 - 7) + 18, math.sin(x[1] * math.exp(x[0]) - 1)],
        lambda x: [[x[1] ** 3 - 7, 3 * (x[0] + 3) * x[1] ** 2],
                   [x[1] * math.exp(x[0]) * math.cos(x[1] * math.exp(x[0]) - 1),
                    math.exp(x[0]) * math.cos(x[1] * math.exp(x[0]) - 1)]], 2)
    res = solve_position(pb, [-0.5, 1.4], {})
    assert res.status is Status.OK and res.iterations == 5
    steps = [h.step_inf for h in res.history]
    np.testing.assert_allclose(steps[:4], [0.44, 5.5e-2, 1.6e-4, 1.8e-8], rtol=0.1)
    np.testing.assert_allclose(res.q, [0.0, 1.0], atol=1e-14)


def test_powell_degenerate_root_linear():
    """s06: Powell's example from (3, 1) reaches the singular root region with step ratio 0.5 and stops
    NOT_CONVERGED with the LINEAR_CONVERGENCE flag (no exact-line-search stall)."""
    pb = GenericProblem(lambda x: [x[0], 10 * x[0] / (x[0] + 0.1) + 2 * x[1] ** 2],
                        lambda x: [[1.0, 0.0], [(x[0] + 0.1) ** -2, 4 * x[1]]], 2)
    res = solve_position(pb, [3.0, 1.0], {})
    assert res.status is Status.NOT_CONVERGED
    assert Status.LINEAR_CONVERGENCE in res.flags
    assert np.abs(res.q).max() < 1e-5


def test_singular_start_does_not_raise():
    """A zero pivot goes to LM; with no root the status is a failure code, never an exception."""
    pb = GenericProblem(lambda x: [x[0] ** 2 + 1.0], lambda x: [[2 * x[0]]], 1)
    res = solve_position(pb, [0.0], {})
    assert res.status in (Status.NO_SOLUTION, Status.SINGULAR_JACOBIAN)


def test_nan_residual_does_not_raise():
    pb = GenericProblem(lambda x: [math.sqrt(x[0]) - 2.0 if x[0] >= 0 else float("nan")],
                        lambda x: [[0.5 / math.sqrt(x[0]) if x[0] > 0 else float("nan")]], 1)
    res = solve_position(pb, [-1.0], {})
    assert res.status is not Status.OK
