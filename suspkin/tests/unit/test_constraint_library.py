"""s06 constraint library forms added for the topology library: Jacobian against central differences, γ against the
second difference along a straight path (constant-Hessian rule, s06), parameter derivatives, row selection."""
from __future__ import annotations

import math

import numpy as np
import pytest

from suspkin.solver.constraints import (Dot, LinearDriver, Parallel, PointOnPlane, Spherical, UnitVector, cross_rows,
                                        prismatic)
from suspkin.solver.system import ConstraintSystem

RNG = np.random.default_rng(7)


def _system(cons, points, fixed, params):
    return ConstraintSystem(points, [], fixed, cons, params)


def _fd_checks(S, q, p):
    J = S.jacobian(q, p)
    h = 1e-6
    Jn = np.zeros_like(J)
    for k in range(S.n):
        dq = np.zeros(S.n)
        dq[k] = h
        Jn[:, k] = (S.residual(q + dq, p) - S.residual(q - dq, p)) / (2 * h)
    assert np.max(np.abs(J - Jn)) <= 1e-6 * max(1.0, np.max(np.abs(J)))
    qd = RNG.normal(size=S.n)
    g = S.gamma(q, qd, p)
    hh = 1e-3
    d2 = (S.residual(q + hh * qd, p) - 2 * S.residual(q, p) + S.residual(q - hh * qd, p)) / hh ** 2
    np.testing.assert_allclose(g, -d2, rtol=1e-6, atol=1e-6)


def test_dot_parallel_spherical_unit_vector_and_plane_jacobians_and_gamma():
    pts = ["A", "B", "C", "U"]
    fixed = {"F": np.array([10.0, -20.0, 5.0])}
    q = RNG.normal(size=12) * 50
    q[9:12] = q[9:12] / np.linalg.norm(q[9:12])
    p = {"c": 3.0, "h": 1.0}
    cons = [Dot(("B", "A"), ("C", "A"), "c", label="dot-2 point differences"),
            Dot(("U",), ("C", "F"), "c", label="dot with a vector unknown and a fixed end"),
            Parallel(("F", "A"), ("B", "A"), (0, 1), 10.0),
            Parallel(("U",), ("C", "B"), (1, 2)),
            Spherical("A", "C"), UnitVector("U"), PointOnPlane("B", np.zeros(3), np.array([0.0, 1.0, 1.0]), "h")]
    S = _system(cons, pts, fixed, p)
    _fd_checks(S, q, p)
    dp = S.dphi_dp(q, p)
    assert dp[0, S.param_names.index("c")] == -1.0 and dp[-1, S.param_names.index("h")] == -1.0


def test_cross_rows_drops_the_largest_component_s06_example():
    """s06: for û = (0.05, 0.10, 0.99)/|·| the z row is the one to drop."""
    assert cross_rows([0.05, 0.10, 0.99]) == (0, 1)
    assert cross_rows([0.9, 0.1, -0.2]) == (1, 2)


def test_cylindrical_row_scale_is_the_point_to_axis_distance():
    """Parallel with a = T − A, b = B − A and scale 1/|b|: DΦ = distance of T from the line AB (mm)."""
    fixed = {"T": np.array([0.0, 3.0, 100.0])}
    S = _system([Parallel(("T", "A"), ("B", "A"), (0, 1), 100.0)], ["A", "B"], fixed, {})
    q = np.array([0, 0, 0, 0, 0, 100.0])
    r = S.row_scale({}) * S.residual(q, {})
    assert abs(np.linalg.norm(r) - 3.0) < 1e-12
    assert abs(S.length_errors(q, {})[0] - 3.0) < 1e-12


def test_prismatic_is_cylindrical_plus_one_anti_rotation_dot():
    cons = prismatic("A", "B", "T", ("F1", "A"), ("G1",), "c0", (0, 1), 100.0, 50.0, 1.0, label="strut")
    assert [c.m for c in cons] == [2, 1]
    fixed = {"T": np.array([0, 0, 100.0]), "G1": np.array([0.0, 1.0, 0.0])}
    S = _system(cons, ["A", "B", "F1"], fixed, {"c0": 0.0})
    q = np.array([0, 0, 0, 0, 0, 50.0, 50.0, 0, 0])
    assert np.allclose(S.residual(q, {"c0": 0.0}), 0.0)
    _fd_checks(S, q + RNG.normal(size=9) * 0.1, {"c0": 0.0})


def test_linear_driver_value_jacobian_and_nu():
    d = LinearDriver((("WL", np.array([0, 0, 0.5])), ("WR", np.array([0, 0, 0.5]))), "drv:heave")
    S = ConstraintSystem(["WL", "WR"], [], {}, [d], {"drv:heave": 0.0})
    q = np.array([0, 700, 300.0, 0, -700, 310.0])
    assert abs(d.value(S.state(q)) - 305.0) < 1e-12
    J = S.jacobian(q, {"drv:heave": 0.0})
    assert np.allclose(J, [[0, 0, 0.5, 0, 0, 0.5]])
    assert np.allclose(S.nu(q, {"drv:heave": 0.0}, {"drv:heave": 1.0}), [1.0])


@pytest.mark.parametrize("theta,expect", [(0.0, 0.0), (math.pi / 4, math.sqrt(0.5)), (math.pi / 2, 1.0)])
def test_dot_row_loses_rank_near_zero_angle_s06(theta, expect):
    """s06 "Where each form loses rank": the dot row's derivative along the relative rotation is −sin θ, so the
    library's Dot Jacobian applied to a rotation of v about z is 0 at θ = 0 and 1 at 90° (s06 our-check values)."""
    fixed = {"U": np.array([1.0, 0.0, 0.0])}
    S = ConstraintSystem(["V"], [], fixed, [Dot(("U",), ("V",), "c")], {"c": 0.0})
    v = np.array([math.cos(theta), math.sin(theta), 0.0])
    dv = np.array([-math.sin(theta), math.cos(theta), 0.0])          # d v / d θ
    assert abs(abs(float((S.jacobian(v, {"c": 0.0}) @ dv)[0])) - expect) < 1e-12
