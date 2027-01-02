"""Audit (coverage and mutation testing, docs/review_audit_mutation.md): Algorithm N exits and the closed-form
sphere intersections on paths no other test reached. Every expectation is a textbook value or a property of the
problem (roots satisfy the equations, exact powers of two), never a recorded output."""
import math

import numpy as np
import pytest

from suspkin.geometry import points2shp, points3s
from suspkin.geometry.tripod import _solve_quadratic_inverted
from suspkin.solver import GenericProblem, NewtonOptions, solve_position
from suspkin.status import Status

# ------------------------------------------------------------------------------------- inverted quadratic formula


def test_quadratic_roots_are_cancellation_free():
    """Dixon §17.9 / Numerical Recipes §5.6: t² − 1e8 t + 1 = 0 has roots 1e8 and 1e-8; the textbook formula
    loses the small one entirely, the inverted form keeps both to full precision."""
    st, ts, disc = _solve_quadratic_inverted(1.0, -1e8, 1.0)
    assert st is Status.OK
    big, small = sorted(ts, reverse=True)
    assert big == pytest.approx(1e8, rel=1e-15)
    assert small == pytest.approx(1e-8, rel=1e-14)
    assert disc == pytest.approx(1e16 - 4.0, rel=1e-15)


@pytest.mark.parametrize("a, b, c", [(2.0, -3.0, -5.0), (1.0, 4.0, 3.0), (-1.5, 0.5, 2.0), (3.0, 0.0, -12.0)])
def test_quadratic_roots_satisfy_the_equation(a, b, c):
    st, ts, disc = _solve_quadratic_inverted(a, b, c)
    assert st is Status.OK and disc == pytest.approx(b * b - 4 * a * c)
    for t in ts:
        assert a * t * t + b * t + c == pytest.approx(0.0, abs=1e-12)
    assert sum(ts) == pytest.approx(-b / a) and ts[0] * ts[1] == pytest.approx(c / a)   # Vieta


def test_quadratic_degenerate_cases():
    assert _solve_quadratic_inverted(1.0, 0.0, 0.0)[:2] == (Status.OK, [0.0, 0.0])          # double root at 0
    assert _solve_quadratic_inverted(1.0, 0.0, 1.0)[0] is Status.NO_SOLUTION                # t² + 1 = 0
    assert _solve_quadratic_inverted(0.0, 2.0, 1.0)[0] is Status.DIVIDE_BY_ZERO             # not a quadratic
    assert _solve_quadratic_inverted(math.inf, 1.0, 1.0)[0] is Status.DIVIDE_BY_ZERO        # non-finite input
    st, ts, _ = _solve_quadratic_inverted(1.0, -2.0, 1.0)                                    # (t − 1)², disc = 0
    assert st is Status.OK and ts == [1.0, 1.0]


# ------------------------------------------------------------------------------------- tripod and Points2SHP

@pytest.mark.parametrize("seed", range(4))
def test_points3s_roots_are_mirror_images_at_the_given_distances(seed):
    """Dixon §15.24: the two roots lie at the three radii and are mirror images about the base plane."""
    rng = np.random.default_rng(seed)
    p = rng.normal(scale=200.0, size=(3, 3))
    target = p.mean(axis=0) + rng.normal(scale=150.0, size=3)
    r = [float(np.linalg.norm(target - pi)) for pi in p]
    res = points3s(p[0], p[1], p[2], *r)
    assert res.status is Status.OK and len(res.roots) == 2
    for root in res.roots:
        np.testing.assert_allclose([np.linalg.norm(root - pi) for pi in p], r, rtol=1e-11)
    assert min(np.linalg.norm(root - target) for root in res.roots) < 1e-8
    n = np.cross(p[1] - p[0], p[2] - p[0])
    n /= np.linalg.norm(n)
    d0, d1 = ((root - p[0]) @ n for root in res.roots)
    assert d0 == pytest.approx(-d1, abs=1e-8)
    mid = 0.5 * (res.roots[0] + res.roots[1])
    assert abs((mid - p[0]) @ n) < 1e-8


@pytest.mark.parametrize("p1, p2", [
    ([0.0, 0.0, 0.0], [300.0, 40.0, -20.0]),     # |du| > |dv|: solved for u
    ([0.0, 0.0, 0.0], [30.0, -250.0, 15.0]),     # |dv| > |du|: solved for v
    ([120.0, 220.0, 110.0], [-130.0, 230.0, 100.0]),
])
def test_points2shp_both_roots_on_both_spheres_and_the_plane(p1, p2):
    p1, p2 = np.array(p1), np.array(p2)
    target = np.array([80.0, 160.0, 60.0])
    r1, r2 = float(np.linalg.norm(target - p1)), float(np.linalg.norm(target - p2))
    res = points2shp(p1, p2, r1, r2, 60.0)
    assert res.status is Status.OK and len(res.roots) == 2
    for root in res.roots:
        assert root[2] == pytest.approx(60.0, abs=1e-12)
        assert np.linalg.norm(root - p1) == pytest.approx(r1, rel=1e-12)
        assert np.linalg.norm(root - p2) == pytest.approx(r2, rel=1e-12)
    assert min(np.linalg.norm(root - target) for root in res.roots) < 1e-9


def test_points3s_collinear_to_round_off_is_collinear():
    """Base points collinear up to a relative 5e-13 (far below what a typed hardpoint can mean) are COLLINEAR_POINTS:
    the test is relative to the base size (|n|² ≤ 1e-24 max(|u2|², |u3|²)²), so it holds at any length scale."""
    for s in (1e-2, 1.0, 1e3):
        p1, p2, p3 = np.zeros(3), np.array([1000.0, 0, 0]) * s, np.array([2000.0, 1e-9, 0]) * s
        assert points3s(p1, p2, p3, 1500.0 * s, 1200.0 * s, 1100.0 * s).status is Status.COLLINEAR_POINTS
        # a clearly non-collinear base at the same scale solves
        res = points3s(p1, p2, np.array([2000.0, 1e-3, 0]) * s, 1500.0 * s, 1200.0 * s, 1100.0 * s)
        assert res.status is not Status.COLLINEAR_POINTS


def test_points2shp_small_circles_near_tangency():
    """A sphere that only just reaches the plane cuts it in a small circle (here of radius 0.45 mm, r² − w² < 1 mm²):
    still two roots, exactly on both spheres and on the plane, not NO_SOLUTION."""
    z = 9.99
    p1, p2 = np.array([0.0, 0.0, 0.0]), np.array([0.5, 0.2, 0.0])
    r1 = 10.0
    target = np.array([0.3, math.sqrt(r1 * r1 - z * z - 0.09), z])      # on circle 1: x² + y² = r1² − z²
    r2 = float(np.linalg.norm(target - p2))
    res = points2shp(p1, p2, r1, r2, z)
    assert res.status is Status.OK
    for root in res.roots:
        assert root[2] == z
        assert np.linalg.norm(root - p1) == pytest.approx(r1, abs=1e-12)
        assert np.linalg.norm(root - p2) == pytest.approx(r2, abs=1e-12)
    assert min(np.linalg.norm(root - target) for root in res.roots) < 1e-9


def test_points2shp_degenerate_cases():
    # p2 straight above p1: the two circles are concentric in the plane, no radical line
    assert points2shp([0, 0, 0], [0, 0, 50], 100.0, 90.0, 20.0).status is Status.COLLINEAR_POINTS
    # the circles in the plane do not meet (radical line misses circle 1)
    assert points2shp([0, 0, 0], [500, 0, 0], 100.0, 100.0, 0.0).status is Status.NO_SOLUTION


# ------------------------------------------------------------------------------------- Algorithm N exits

def _sawtooth(c):
    """r(x) = x − 1 + c·sign(x − 1): the Newton map x ← 1 − c·sign(x − 1) jumps between 1 ± c forever, with
    constant steps 2c, so the residual can never fall below 2c (a round-off floor in exact powers of two)."""
    return GenericProblem(lambda x: [x[0] - 1.0 + c * float(np.sign(x[0] - 1.0))], lambda x: [[1.0]], 1)


def test_garwick_exit_above_tol_check_is_accuracy_lost():
    """s06 N step 6: steps below tol_g that stop shrinking end the solve at the round-off floor; a residual
    2c = 2^-26 mm > tol_check is ACCURACY_LOST, not OK and not a run to k_max."""
    c = 2.0 ** -27
    res = solve_position(_sawtooth(c), [2.0], {}, NewtonOptions(line_search=False))
    assert res.status is Status.ACCURACY_LOST
    assert [h.method for h in res.history] == ["N", "N", "garwick"]
    assert res.iterations == 2 and res.residual_inf == 2 * c


def test_garwick_exit_below_tol_check_is_ok():
    c = 2.0 ** -31        # 2c = 9.3e-10 mm: above tol_r (1e-10), below tol_check (1e-9)
    res = solve_position(_sawtooth(c), [2.0], {}, NewtonOptions(line_search=False))
    assert res.status is Status.OK and res.history[-1].method == "garwick"
    assert res.residual_inf == 2 * c and res.checksum == 2 * c


def test_plain_newton_zero_pivot_is_singular_jacobian():
    """Without the LM fallback an exact zero pivot ends the solve with SINGULAR_JACOBIAN (s06 N step 4)."""
    pb = GenericProblem(lambda x: [x[0] ** 2 + 1.0], lambda x: [[2.0 * x[0]]], 1)
    res = solve_position(pb, [0.0], {}, NewtonOptions(lm_fallback=False))
    assert res.status is Status.SINGULAR_JACOBIAN and res.iterations == 0


def test_line_search_failure_without_lm_is_not_converged():
    """A Jacobian of the wrong sign makes the Newton direction an ascent direction: Armijo backtracking fails
    after n_trial halvings and, without LM, the solve stops NOT_CONVERGED (s06 N step 8)."""
    pb = GenericProblem(lambda x: [x[0] - 1.0], lambda x: [[1.0]], 1)
    opts = NewtonOptions(lm_fallback=False, jacobian_override=lambda q, p: np.array([[-1.0]]))
    res = solve_position(pb, [3.0], {}, opts)
    assert res.status is Status.NOT_CONVERGED and res.history[-1].method == "N-rejected" and res.iterations == 1
    assert res.q[0] == 3.0          # no rejected step is applied
    # the same wrong Jacobian with the LM fallback: LM sees the same wrong slope and cannot reduce the merit
    res = solve_position(pb, [3.0], {}, NewtonOptions(jacobian_override=lambda q, p: np.array([[-1.0]])))
    assert res.status is not Status.OK


def test_newton_converges_quadratically_on_a_regular_root():
    """x² = 2 from 1.5: the error is squared every step (Newton), ending OK at √2 with step ratios
    ‖Δq_k‖/‖Δq_{k−1}‖² bounded near |f″/2f′| = 1/(2√2)."""
    pb = GenericProblem(lambda x: [x[0] ** 2 - 2.0], lambda x: [[2.0 * x[0]]], 1)
    res = solve_position(pb, [1.5], {})
    assert res.status is Status.OK and res.q[0] == pytest.approx(math.sqrt(2.0), abs=1e-15)
    assert len(res.history) == res.iterations and res.history[-1].method == "N"
    q = res.quadratic_ratios
    assert q[1] == pytest.approx(1 / (2 * math.sqrt(2.0)), rel=0.05)
    assert Status.LINEAR_CONVERGENCE not in res.flags


def test_a_start_exactly_at_a_lock_up_root_is_a_solution():
    """Haug Ex 4.3.1 at the lock-up angle t = π/4: the root x = cos t has Φ_q = 0 exactly, so the first LU pivot is
    zero and the solve goes to LM. The start already satisfies Φ = 0 (|Φ| ~ 1e-16): that is a solution, not
    NO_SOLUTION (the bug this audit fixed: no LM step can reduce a zero merit, and LM's converged test needed a
    previous small step). The singularity is still reported by the diagnostics (σ_min = 0)."""
    t = math.pi / 4
    pb = GenericProblem(lambda q: [(q[0] - math.cos(t)) ** 2 + math.sin(t) ** 2 - 0.5],
                        lambda q: [[2.0 * (q[0] - math.cos(t))]], 1)
    res = solve_position(pb, [math.cos(t)], {})
    assert res.status is Status.OK and res.q[0] == math.cos(t)
    assert res.sigma_min == 0.0 and math.isinf(res.cond_scaled)
    # x² = 0 from x = 0: the same situation in its simplest form
    res = solve_position(GenericProblem(lambda x: [x[0] ** 2], lambda x: [[2.0 * x[0]]], 1), [0.0], {})
    assert res.status is Status.OK and res.residual_inf == 0.0
    # landing exactly on a root whose Jacobian is singular after a Newton step: also OK (was NO_SOLUTION)
    pb = GenericProblem(lambda x: [x[0] - 1.0], lambda x: [[0.0 if x[0] == 1.0 else 1.0]], 1)
    res = solve_position(pb, [3.0], {})
    assert res.status is Status.OK and res.q[0] == 1.0 and [h.method for h in res.history] == ["N"]
    # a start at a point with no root and a zero pivot: the merit is stationary at |Φ| = 1 > tol_check, which s06
    # calls NO_SOLUTION (x² + 1 = 0 has no real root); SINGULAR_JACOBIAN is kept for a non-finite LM failure
    res = solve_position(GenericProblem(lambda x: [x[0] ** 2 + 1.0], lambda x: [[2.0 * x[0]]], 1), [0.0], {})
    assert res.status is Status.NO_SOLUTION and res.residual_inf == 1.0


def test_foot_on_axis_textbook():
    """Foot of the perpendicular from p onto the line ab, the unit axis from a towards b, and the distance."""
    from suspkin.geometry import foot_on_axis
    foot, e, r = foot_on_axis([3.0, 4.0, 7.0], [0.0, 0.0, 1.0], [0.0, 0.0, 11.0])
    np.testing.assert_allclose(foot, [0.0, 0.0, 7.0], atol=1e-15)
    np.testing.assert_allclose(e, [0.0, 0.0, 1.0], atol=1e-15)
    assert r == pytest.approx(5.0, abs=1e-14)
    foot, e, r = foot_on_axis([1.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 0.0, 0.0])
    np.testing.assert_allclose(foot, [0.5, 0.5, 0.0], atol=1e-15)
    np.testing.assert_allclose(e, -np.array([1.0, 1.0, 0.0]) / math.sqrt(2.0), atol=1e-15)
    assert r == pytest.approx(math.sqrt(0.5), abs=1e-15)


def test_column_normalised_condition_number():
    """s06 Form B placard: cond₂ after scaling each column to unit length. Column scaling cannot hide or create
    ill-conditioning of directions: orthogonal columns of any lengths give 1; two columns at angle θ give
    cot(θ/2) (singular values √(1 ± cos θ)); a zero or non-finite column is infinite."""
    from suspkin.geometry import column_normalised_cond
    assert column_normalised_cond(np.diag([1e-3, 5.0, 2e4])) == pytest.approx(1.0, abs=1e-12)
    th = math.radians(10.0)
    X = np.array([[3.0, 0.2 * math.cos(th)], [0.0, 0.2 * math.sin(th)], [0.0, 0.0]])
    assert column_normalised_cond(X) == pytest.approx(1.0 / math.tan(th / 2), rel=1e-12)
    # two nearly parallel columns (angle atan 1e-3) and a third orthogonal one: cot(θ/2) ≈ 2000
    R = np.array([[1.0, 1.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 7.0]])
    assert column_normalised_cond(R) == pytest.approx(1.0 / math.tan(math.atan(1e-3) / 2), rel=1e-9)
    assert column_normalised_cond(np.array([[1.0, 0.0], [0.0, 0.0]])) == math.inf
    # exactly parallel columns: σ_min = 0, an infinite condition number (not a division by zero)
    assert column_normalised_cond(np.array([[1.0, 2.0, 0.0], [0.0, 0.0, 3.0], [0.0, 0.0, 0.0]])) == math.inf
    assert column_normalised_cond(np.array([[1.0, np.nan], [0.0, 1.0]])) == math.inf


def test_newton_diagnostics_pivot_ratio_and_condition():
    """s06 placards at the solution: for the linear system diag(1, 4) q = b the scaled condition number is 4,
    σ_min = 1 and the LU pivot ratio min|u_ii|/max|u_ii| is 1/4."""
    pb = GenericProblem(lambda x: [x[0] - 1.0, 4.0 * (x[1] - 2.0)], lambda x: [[1.0, 0.0], [0.0, 4.0]], 2)
    res = solve_position(pb, [0.0, 0.0], {})
    assert res.status is Status.OK
    np.testing.assert_allclose(res.q, [1.0, 2.0], atol=1e-15)
    assert res.cond_scaled == pytest.approx(4.0, rel=1e-12)
    assert res.sigma_min == pytest.approx(1.0, rel=1e-12)
    assert res.pivot_ratio == pytest.approx(0.25, rel=1e-12)


def test_step_ratios_at_a_double_root_are_exactly_one_half():
    """x² = 0 by plain Newton halves x every step (x ← x/2): ‖Δq_k‖ = 2^-(k+1) exactly, so every step ratio is 1/2
    and ‖Δq_k‖/‖Δq_{k−1}‖² = 2^(k−1) grows without bound (the signature of a singular root, s06 N step 10)."""
    pb = GenericProblem(lambda x: [x[0] ** 2], lambda x: [[2.0 * x[0]]], 1)
    res = solve_position(pb, [1.0], {}, NewtonOptions(line_search=False, lm_fallback=False, k_max=12))
    steps = [h.step_inf for h in res.history]
    assert steps == [2.0 ** -(k + 1) for k in range(len(steps))]
    assert res.step_ratios == [0.5] * (len(steps) - 1)
    assert res.quadratic_ratios == [2.0 ** (k - 1) for k in range(1, len(steps))]
    assert Status.LINEAR_CONVERGENCE in res.flags


def test_armijo_backtracking_rescues_newton_on_arctan():
    """Nocedal & Wright §11.1: Newton on atan x = 0 diverges from |x0| > 1.39. From 1.5 the full step lands at
    −1.694 where |atan| is larger; one halving (α = ½, x = −0.097) satisfies Armijo, and the solve converges to 0.
    Plain Newton from the same start runs away."""
    pb = GenericProblem(lambda x: [math.atan(x[0])], lambda x: [[1.0 / (1.0 + x[0] ** 2)]], 1)
    res = solve_position(pb, [1.5], {})
    assert res.status is Status.OK and abs(res.q[0]) < 1e-12
    assert res.history[0].alpha == 0.5 and res.history[0].method == "N"
    assert all(h.alpha == 1.0 for h in res.history[1:])
    plain = solve_position(pb, [1.5], {}, NewtonOptions(line_search=False, lm_fallback=False))
    assert plain.status is not Status.OK
    assert abs(plain.history[-1].q[0]) > 1e3      # |x| grows every step: x ← x − (1 + x²) atan x


# ------------------------------------------------------------------------------------- Algorithm C

def _slider_crank(crank, rod, bx):
    from suspkin.solver import ConstraintSystem
    from suspkin.solver.constraints import Distance, PointDriver, PointTarget
    cons = [Distance("A", "B", "L:AB"), Distance("B", "C", "L:BC"),
            PointTarget("C", ("c_y", "c_z"), (1, 2)), PointTarget("B", ("b_z",), (2,)),
            PointDriver("B", np.array([1.0, 0.0, 0.0]), "drv:bx")]
    return ConstraintSystem(["B", "C"], [], {"A": np.zeros(3)}, cons,
                            {"L:AB": crank, "L:BC": rod, "c_y": 0.0, "c_z": 0.0, "b_z": 0.0, "drv:bx": bx})


def _crank_path():
    from suspkin.solver import FunctionPath
    return FunctionPath(lambda t: {"drv:bx": 2.0 * np.cos(np.pi / 4 + 2 * np.pi * t)},
                        df=lambda t: {"drv:bx": -4.0 * np.pi * math.sin(math.pi / 4 + 2 * math.pi * t)},
                        d2f=lambda t: {"drv:bx": -8.0 * np.pi ** 2 * math.cos(math.pi / 4 + 2 * math.pi * t)})


def _q_at(t, rod=1.9):
    ph = math.pi / 4 + 2 * math.pi * t
    B = 2.0 * np.array([math.cos(ph), math.sin(ph), 0.0])
    return np.r_[B, B[0] + math.sqrt(rod ** 2 - B[1] ** 2), 0.0, 0.0]


def test_continuation_placards_follow_the_condition_number():
    """s06 Algorithm C placards: a point whose scaled condition number exceeds 100 × the start value carries
    SOFT_PLACARD (HARD_PLACARD above 1e8), and no other point carries one. Approaching the lock-up of the
    slider-crank (rod 1.9 < crank 2, TC-HAU-06) the condition number grows without bound."""
    from suspkin.solver import ContinuationOptions, continuation
    t_lock = (math.asin(0.95) - math.pi / 4) / (2 * math.pi)
    opts = ContinuationOptions(h0=0.002, h_min=1e-8, h_max=0.004, jump_floor=0.05)
    res = continuation(_slider_crank(2.0, 1.9, 2.0 * math.cos(math.pi / 4)), _q_at(0.0), _crank_path(), 0.2, 0.0,
                       stops=[0.5 * t_lock, 0.9999 * t_lock, 0.999999 * t_lock], options=opts)
    k0 = res.kappa0
    assert res.points[0].cond_scaled == k0
    soft = [p for p in res.points if p.cond_scaled > 100.0 * k0]
    assert soft, "the sweep must get close enough to lock-up to trip the soft placard"
    for p in res.points:
        want = ["HARD_PLACARD"] if p.cond_scaled > 1e8 else (["SOFT_PLACARD"] if p.cond_scaled > 100.0 * k0 else [])
        assert [w.split(":")[0] for w in p.warnings] == want, (p.s, p.cond_scaled)


def test_continuation_from_an_off_design_start_lands_only_on_stops_ahead():
    """Stops behind the start or beyond the end are ignored; every stop ahead is landed on exactly, in order, and
    each accepted point is an exact solution of the path at its s (checked against the closed form)."""
    from suspkin.solver import ContinuationOptions, continuation
    t0 = 0.02
    opts = ContinuationOptions(h0=0.004, h_min=1e-8, h_max=0.004, jump_floor=0.05)
    res = continuation(_slider_crank(2.0, 1.9, 0.0), _q_at(t0), _crank_path(), 0.05, t0,
                       stops=[0.0, 0.01, 0.03, 0.045, 0.07], options=opts)
    assert res.status is Status.OK
    assert [p.s for p in res.stops] == [0.03, 0.045, 0.05]
    # the start itself is a stop only when asked for (not because −s_start is)
    with_start = continuation(_slider_crank(2.0, 1.9, 0.0), _q_at(t0), _crank_path(), 0.05, t0, stops=[t0, 0.03],
                              options=opts)
    assert [p.s for p in with_start.stops] == [t0, 0.03, 0.05]
    mirror = continuation(_slider_crank(2.0, 1.9, 0.0), _q_at(t0), _crank_path(), 0.05, t0, stops=[-t0], options=opts)
    assert [p.s for p in mirror.stops] == [0.05]
    s = [p.s for p in res.points]
    assert s[0] == t0 and s[-1] == 0.05 and all(b > a for a, b in zip(s, s[1:]))
    for p in res.points:
        np.testing.assert_allclose(p.q, _q_at(p.s), atol=1e-9)
    # downward from the same start: the mirror set of stops
    res = continuation(_slider_crank(2.0, 1.9, 0.0), _q_at(t0), _crank_path(), 0.0, t0,
                       stops=[0.03, 0.01, -0.01], options=opts)
    assert [p.s for p in res.stops] == [0.01, 0.0]
    for p in res.points:
        np.testing.assert_allclose(p.q, _q_at(p.s), atol=1e-9)


def test_sweep_with_fractional_travel_lands_every_stop_both_ways():
    """sweep() runs an upward and a downward half from s = 0; stops of either sign (fractions of a unit included)
    are landed on exactly and the points come back in increasing s."""
    from suspkin.solver import ContinuationOptions, sweep
    from suspkin.solver.continuation import continuation   # noqa: F401  (same module, the halves)
    opts = ContinuationOptions(h0=0.004, h_min=1e-8, h_max=0.004, jump_floor=0.05)
    res = sweep(_slider_crank(2.0, 1.9, 0.0), _q_at(0.0), _crank_path(), -0.03, 0.03, stops=[-0.02, 0.01, 0.025],
                options=opts)
    assert res.status is Status.OK
    assert [p.s for p in res.stops] == [-0.03, -0.02, 0.01, 0.025, 0.03]
    s = [p.s for p in res.points]
    assert all(b > a for a, b in zip(s, s[1:])) and s.count(0.0) == 1
    for p in res.points:
        np.testing.assert_allclose(p.q, _q_at(p.s), atol=1e-9)


def test_path_derivatives():
    """FunctionPath: complex-step d1 for numpy functions, a central difference when f rejects complex s
    (math.sin), and d2 as a difference of d1; LinearPath adds s·direction to the base (0 when the base lacks
    the key)."""
    from suspkin.solver import FunctionPath, LinearPath
    s = 0.7
    p = FunctionPath(lambda t: {"a": np.exp(t), "b": t ** 3 + t * t})       # neither even nor odd about 0
    assert p.d1(s)["a"] == pytest.approx(math.exp(s), rel=1e-15) and p.d1(s)["b"] == pytest.approx(3 * s * s + 2 * s)
    assert p.d2(s)["a"] == pytest.approx(math.exp(s), rel=1e-7) and p.d2(s)["b"] == pytest.approx(6 * s + 2, rel=1e-7)
    q = FunctionPath(lambda t: {"a": math.exp(t)})                          # rejects complex s: central differences
    assert q.d1(s)["a"] == pytest.approx(math.exp(s), rel=1e-7)
    assert q.d1(s)["a"] == pytest.approx(math.exp(s), rel=1e-7)             # the fallback is remembered
    assert q.d2(s)["a"] == pytest.approx(math.exp(s), rel=1e-5)
    lp = LinearPath({"x": 2.0}, {"x": 0.5, "y": -3.0})
    assert lp.values(4.0) == {"x": 4.0, "y": -12.0}
    assert lp.d1(4.0) == {"x": 0.5, "y": -3.0} and lp.d2(4.0) == {}


def test_assembled_system_derivatives_match_finite_differences():
    """ConstraintSystem.jacobian, .dphi_dp and .d2phi_dp2 (the ν and γ parameter terms) against differences of
    .residual, on the slider-crank with every parameter moved."""
    S = _slider_crank(2.0, 1.9, 1.2)
    q = _q_at(0.03) + np.array([0.01, -0.02, 0.003, 0.05, 0.01, -0.004])     # off the solution
    p = S.p({"drv:bx": 1.2})
    J = S.jacobian(q, p)
    h = 1e-6
    fd = np.column_stack([(S.residual(q + h * e, p) - S.residual(q - h * e, p)) / (2 * h) for e in np.eye(S.n)])
    np.testing.assert_allclose(J, fd, atol=1e-8)
    names = list(S.param_names)
    P1, P2 = S.dphi_dp(q, p), S.d2phi_dp2(q, p)
    for j, n in enumerate(names):
        hi, lo = dict(p), dict(p)
        hi[n] += 1e-4
        lo[n] -= 1e-4
        rh, r0, rl = S.residual(q, hi), S.residual(q, p), S.residual(q, lo)
        np.testing.assert_allclose(P1[:, j], (rh - rl) / 2e-4, atol=1e-8, err_msg=n)
        np.testing.assert_allclose(P2[:, j], (rh - 2 * r0 + rl) / 1e-8, atol=1e-4, err_msg=n)
    assert P2[0, names.index("L:AB")] == -2.0 and P2[1, names.index("L:BC")] == -2.0


@pytest.mark.parametrize("path", ["data/examples/double_wishbone_direct_acting.yaml",
                                  "data/examples/double_wishbone_pullrod.yaml"])
def test_closed_form_oracle_matches_newton_on_other_damper_mounts(path):
    """s06 oracle: Dixon's sphere intersections and rigid transfers reproduce the Newton solution, here for a
    damper on the upright (direct acting) and a pullrod rocker, which the existing oracle tests did not reach."""
    import os

    from suspkin.model import load_hardpoints
    from suspkin.model.corner import build_corner
    from suspkin.solver.oracle import corner_oracle
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    hf = load_hardpoints(os.path.join(root, path))
    m = build_corner([c for c in hf.corners.values() if c.side == "left"][0],
                     drivers=("lower_ball_joint_z", "rack_travel"))
    z0 = m.design_driver_values["lower_ball_joint_z"]
    res = m.sweep(-25.0, 25.0, stops=[-25.0, -10.0, 10.0, 25.0], lower_ball_joint_z=1.0)
    assert res.status is Status.OK
    for p in res.stops:
        o = corner_oracle(m, z0 + p.s)
        assert o.status is Status.OK
        np.testing.assert_allclose(o.q, p.q, atol=1e-8)
    pt = m.solve_by_continuation(lower_ball_joint_z=8.0, rack_travel=-6.0)
    np.testing.assert_allclose(corner_oracle(m, z0 + 8.0, -6.0).q, pt.q, atol=1e-8)


def test_numerical_rank_and_redundant_rows():
    """s06 rank decisions: σ_i > rtol·σ_max (scale-aware), pivoted QR of Jᵀ names the dependent rows."""
    from suspkin.solver.rank import numerical_rank, redundant_rows, singular_values
    assert numerical_rank([[5.0]]) == 1 and numerical_rank([[0.0]]) == 0 and numerical_rank(np.zeros((0, 3))) == 0
    assert numerical_rank(np.eye(3)) == 3 and numerical_rank(np.zeros((2, 2))) == 0
    assert numerical_rank([[1.0, 2.0], [2.0, 4.0]]) == 1
    assert numerical_rank(np.diag([1.0, 1e-12])) == 1 and numerical_rank(np.diag([1.0, 1e-12]), rtol=1e-13) == 2
    assert numerical_rank(1e-20 * np.eye(2)) == 2               # relative, not absolute
    np.testing.assert_allclose(singular_values([[3.0, 0.0], [0.0, -4.0]]), [4.0, 3.0])
    J = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]])     # row 2 = 2 × row 0
    assert redundant_rows(J) in ([0], [2]) and redundant_rows(np.eye(3)) == []


def test_a_corner_needs_one_driver_per_degree_of_freedom():
    """build_corner's contract: as many different drivers as the corner's mobility (bump, plus the rack when it
    steers); fewer gave an under-determined system that failed later with an IndexError inside a sweep."""
    import os

    from suspkin.model import load_hardpoints
    from suspkin.model.corner import build_corner
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    c = [c for c in load_hardpoints(os.path.join(root, "data/examples/double_wishbone_direct_acting.yaml"))
         .corners.values() if c.side == "left"][0]
    with pytest.raises(ValueError, match="degree"):
        build_corner(c, drivers=("lower_ball_joint_z",))
    with pytest.raises(ValueError, match="degree"):
        build_corner(c, drivers=("wheel_centre_z", "wheel_centre_z"))
    m = build_corner(c, drivers=("lower_ball_joint_z", "rack_travel"))
    assert m.system.n == m.system.m


def test_closed_form_oracle_with_the_damper_on_the_upright():
    """The oracle's rigid transfer of a damper end fixed on the upright (Form B on LBJ, UBJ, TRO) against Newton."""
    import copy
    import os

    import yaml

    from suspkin.model import load_hardpoints_dict
    from suspkin.model.corner import build_corner
    from suspkin.solver.oracle import corner_oracle
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    with open(os.path.join(root, "data/examples/double_wishbone_direct_acting.yaml"), encoding="utf-8") as fh:
        doc = copy.deepcopy(yaml.safe_load(fh))
    c = doc["corners"][0]
    c["topology"]["damper"]["attach"] = "upright"
    lbj = c["points"]["LBJ"]
    c["points"]["RD"] = [lbj[0] + 10.0, lbj[1] - 60.0, lbj[2] + 60.0]
    m = build_corner(list(load_hardpoints_dict(doc).corners.values())[0], drivers=("lower_ball_joint_z", "rack_travel"))
    z0 = m.design_driver_values["lower_ball_joint_z"]
    for dz, rack in ((10.0, 3.0), (-15.0, -5.0)):
        pt = m.solve_by_continuation(lower_ball_joint_z=dz, rack_travel=rack)
        o = corner_oracle(m, z0 + dz, rack)
        assert o.status is Status.OK
        np.testing.assert_allclose(o.q, pt.q, atol=1e-8)


def test_velocity_and_acceleration_of_the_slider_crank_closed_form():
    """s07 Φ_q q′ = −Φ_p p′ and Φ_q q″ = γ on the slider-crank driven along t: B on the crank circle and
    C = (B_x + √(L² − B_y²), 0, 0); q′ and q″ against the analytic derivatives of that closed form."""
    from suspkin.solver.velocity import acceleration, driver_derivatives, factorise, velocity
    S = _slider_crank(2.0, 1.9, 0.0)
    path = _crank_path()
    t = 0.03
    p = S.p(path.values(t))
    q = solve_position(S, _q_at(t), p).q
    qd = velocity(S, q, p, path.d1(t))
    qdd = acceleration(S, q, qd, p, path.d1(t), path.d2(t))
    h = 1e-5
    np.testing.assert_allclose(qd, (_q_at(t + h) - _q_at(t - h)) / (2 * h), rtol=1e-7, atol=1e-7)
    np.testing.assert_allclose(qdd, (_q_at(t + h) - 2 * _q_at(t) + _q_at(t - h)) / h ** 2, rtol=1e-4, atol=1e-3)
    fac = factorise(S, q, p)
    assert fac.status is Status.OK
    np.testing.assert_allclose(velocity(S, q, p, path.d1(t), fac), qd)
    dd = driver_derivatives(S, q, p, fac)
    np.testing.assert_allclose(dd["drv:bx"] * path.d1(t)["drv:bx"], qd, rtol=1e-12, atol=1e-12)


def test_factorise_refuses_a_non_square_or_non_finite_jacobian():
    from suspkin.solver import ConstraintSystem
    from suspkin.solver.constraints import Distance
    from suspkin.solver.velocity import factorise
    S = ConstraintSystem(["B"], [], {"A": np.zeros(3)}, [Distance("A", "B", "L")], {"L": 1.0})   # 1 row, 3 unknowns
    f = factorise(S, np.array([1.0, 0.0, 0.0]), S.p())
    assert f.status is Status.SINGULAR_JACOBIAN and np.all(np.isnan(f.solve(np.ones(1))))
    S2 = _slider_crank(2.0, 1.9, 0.0)
    q = _q_at(0.0)
    q[0] = np.nan
    assert factorise(S2, q, S2.p()).status is Status.SINGULAR_JACOBIAN


def test_convergence_needs_a_small_residual_and_a_small_step():
    """s06 N step 5: converged only when both ‖DΦ‖∞ ≤ tol_r and ‖Δq‖∞ ≤ tol_x. Near the double root of x² = 0 the
    residual is already below tol_r at x = 1e-6 while the Newton step (x/2) is not: the solve must go on halving
    x until the step is small, not stop at the first small residual."""
    pb = GenericProblem(lambda x: [x[0] ** 2], lambda x: [[2.0 * x[0]]], 1)
    res = solve_position(pb, [1e-6], {}, NewtonOptions(k_max=60))
    assert res.status is Status.OK
    assert abs(res.q[0]) < 1e-9 and res.iterations > 5
    assert res.history[0].residual_inf == pytest.approx(1e-12) and res.history[0].step_inf == pytest.approx(5e-7)


def test_a_step_accepted_at_the_last_halving_is_taken():
    """Armijo backtracking that succeeds exactly at the n_trial-th halving accepts that step (α = 2^-10), it does not
    count as a line-search failure. A Jacobian 1500× too flat makes the Newton step 1500× too long: α = 2^-9 still
    overshoots past the root, α = 2^-10 lands within it."""
    pb = GenericProblem(lambda x: [x[0] - 1.0], lambda x: [[1.0]], 1)
    opts = NewtonOptions(lm_fallback=False, jacobian_override=lambda q, p: np.array([[1.0 / 1500.0]]))
    res = solve_position(pb, [2.0], {}, opts)
    assert res.history[0].method == "N" and res.history[0].alpha == 2.0 ** -10
    assert res.history[0].q[0] == 2.0 and len(res.history) >= 2
    assert res.history[1].q[0] == pytest.approx(2.0 - 1500.0 * 2.0 ** -10)
