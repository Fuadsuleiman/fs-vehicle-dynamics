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
    assert res.status is Status.NOT_CONVERGED and res.history[-1].method == "N-rejected"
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
    q = res.quadratic_ratios
    assert q[1] == pytest.approx(1 / (2 * math.sqrt(2.0)), rel=0.05)
    assert Status.LINEAR_CONVERGENCE not in res.flags
