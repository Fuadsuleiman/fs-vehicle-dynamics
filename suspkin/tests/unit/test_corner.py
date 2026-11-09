"""Point-coordinate corner model and its solver checks (s06; s07 "Checking derivatives"; s12)."""
import copy

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, PUSHROD_YAML

from suspkin.model import build_corner, load_hardpoints, load_hardpoints_dict
from suspkin.solver import ContinuationOptions, NewtonOptions, continuation, solve_position
from suspkin.solver.constraints import Distance
from suspkin.solver.oracle import corner_oracle
from suspkin.solver.rank import redundant_rows
from suspkin.solver.system import ConstraintSystem
from suspkin.solver.velocity import velocity
from suspkin.status import Status


@pytest.fixture(scope="module")
def pushrod():
    return build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])


@pytest.fixture(scope="module")
def blundell():
    return build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])


def _variant(doc, **topology):
    d = copy.deepcopy(doc)
    d["corners"][0]["topology"].update(topology)
    return build_corner(load_hardpoints_dict(d).corners["FL"])


# ----------------------------------------------------------------------------- DOF count (s06)

def test_reference_corner_dof_matches_s06(pushrod):
    """s06: n = 32 unknowns, m = 30 kinematic equations, f = 2 (heave and rack travel)."""
    S = pushrod.system
    assert (S.n, S.m_kinematic, pushrod.mobility) == (32, 30, 2)
    assert S.m == 32 and S.rank_kinematic(pushrod.q0, pushrod.p0) == 30
    assert pushrod.input_checks() == []
    assert np.abs(S.row_scale(pushrod.p0) * S.residual(pushrod.q0, pushrod.p0)).max() < 1e-10
    for name, cn in pushrod.basis_cond.items():
        assert cn < 2.0, name   # s06: column-normalised 1.55 (upright), about 1 for axis bases


def test_blundell_dof(blundell):
    S = blundell.system
    assert (S.n, S.m_kinematic, blundell.mobility) == (22, 21, 1)
    assert blundell.input_checks() == []


@pytest.mark.parametrize("topology,dof", [
    ({"rod": {"type": "pullrod", "attach": "upper_wishbone"}}, 2),
    ({"rod": {"type": "pushrod", "attach": "upright"}}, 2),
    ({"damper": {"attach": "lower_wishbone"}, "rod": "none"}, 2),
    ({"damper": "none"}, 2),
    ({"steering": {"type": "fixed_toe_link"}}, 1),
])
def test_topology_variants_assemble(pushrod_doc, topology, dof):
    m = _variant(pushrod_doc, **topology)
    assert m.mobility == dof and m.input_checks() == []
    res = m.sweep(-20.0, 20.0, stops=[-20, 20], wheel_centre_z=1.0)
    assert res.status is Status.OK
    assert max(p.checksum for p in res.points) <= 1e-9


def test_two_sided_sweep_reports_s_reached_of_the_half_that_stopped(blundell):
    """Review finding (continuation.py:201): when the downward half stops, s_reached is where it stopped,
    not the upward end. Blundell heave: the downward half leaves its branch near s = -185.9 mm."""
    res = blundell.sweep(-300.0, 20.0, wheel_centre_z=1.0)
    assert res.status is not Status.OK
    assert res.s_reached == pytest.approx(res.points[0].s, abs=1e-12)
    assert -300.0 < res.s_reached < -100.0 and f"{res.s_reached:.6g}" in res.message
    down_only = blundell.sweep(-20.0, 0.0, wheel_centre_z=1.0)
    assert down_only.status is Status.OK and down_only.s_reached == -20.0
    both = blundell.sweep(-20.0, 20.0, wheel_centre_z=1.0)
    assert both.status is Status.OK and both.s_reached == 20.0


def test_zero_length_sweep_returns_one_point(blundell):
    """Review finding (continuation.py:137): s_end == s_start made a zero step and a duplicate point."""
    for res in (blundell.sweep(0.0, 0.0, wheel_centre_z=1.0),
                continuation(blundell.system, blundell.q0, blundell.path(wheel_centre_z=1.0), 0.0, 0.0)):
        assert res.status is Status.OK and len(res.points) == 1 and res.points[0].s == 0.0
        assert res.points[0].is_stop and res.s_reached == 0.0


def test_unknown_driver_is_a_programming_error(blundell):
    with pytest.raises(ValueError):
        build_corner(blundell.hardpoints, drivers=("rack_travel",))


# ----------------------------------------------------------------------------- Algorithm N on the corner

def test_cold_step_quadratic_convergence(pushrod):
    """s06 Algorithm N check: cold +25 mm from design, OK in 6 iterations, residuals 25, 4.58, 0.379,
    3.24e-3, 2.34e-7, 8.5e-14 mm, |dq_k|/|dq_k-1|^2 about 1.1e-2 to 1.3e-2, checksum below 1e-9 mm."""
    res = pushrod.solve(wheel_centre_z=25.0)
    assert res.status is Status.OK and res.iterations == 6
    r = [h.residual_inf for h in res.history]
    np.testing.assert_allclose(r[:5], [25.0, 4.58, 0.379, 3.24e-3, 2.34e-7], rtol=0.01)
    assert r[5] < 1e-12
    q = res.quadratic_ratios[1:4]
    assert all(0.9e-2 < x < 1.4e-2 for x in q), q
    assert res.checksum < 1e-9 and Status.LINEAR_CONVERGENCE not in res.flags


def test_predictor_iteration_count(pushrod):
    """s06 "Expected iteration counts" and Oberkampf: from the second-order predictor a 5 mm step needs
    3 to 4 iterations (at most 5) on the reference corner."""
    res = pushrod.sweep(0.0, 35.0, stops=list(np.arange(5.0, 36.0, 5.0)),
                        options=ContinuationOptions(h0=5.0, h_max=5.0), wheel_centre_z=1.0)
    assert res.status is Status.OK
    its = [p.iterations for p in res.points[1:]]
    assert max(its) <= 5 and np.mean(its) <= 4.0, its


def test_wrong_jacobian_still_right_but_slower(pushrod):
    """s06 / Oberkampf §5.5.5: a 5 % error in one Jacobian entry gives the same positions but more
    iterations and a linear (constant-ratio) convergence; the iteration-count test catches it."""
    S, p = pushrod.system, pushrod.params(wheel_centre_z=10.0)

    def bad(q, pp):
        J = S.jacobian(q, pp)
        J[0, 0] *= 1.05
        J[3, 4] *= 1.05
        return J
    good = solve_position(S, pushrod.q0, p)
    wrong = solve_position(S, pushrod.q0, p, NewtonOptions(jacobian_override=bad))
    assert good.ok and wrong.ok
    assert np.abs(good.q - wrong.q).max() < 1e-9
    assert wrong.iterations >= good.iterations + 2
    late = wrong.quadratic_ratios[-3:]
    assert max(late) > 10 * max(good.quadratic_ratios[1:3])   # |dq_k|/|dq_k-1|^2 unbounded: not quadratic


def test_accuracy_lost_status(pushrod):
    """s06 N step 12: the checksum overrides OK with ACCURACY_LOST when it exceeds tol_check."""
    res = pushrod.solve(options=NewtonOptions(tol_check=1e-30), wheel_centre_z=5.0)
    assert res.status is Status.ACCURACY_LOST


@pytest.mark.parametrize("link,value", [("L:TRO-TRI", 2000.0), ("L:LBJ-UBJ", 5.0), ("L:PO-PI", 5000.0)])
def test_impossible_link_length_no_solution(pushrod, link, value):
    """No-assembly input returns NO_SOLUTION (or another failure status), never an exception or OK."""
    res = pushrod.solve(overrides={link: value})
    assert res.status in (Status.NO_SOLUTION, Status.NOT_CONVERGED)
    assert res.status is not Status.OK


def test_assembly_by_continuation_stops_at_reach(blundell):
    """s06 assembly method 1: continuation in a changed link length; an unreachable length ends with
    TRAVEL_LIMIT at the longest assemblable tie rod, with every accepted point valid."""
    from suspkin.solver import LinearPath
    L0 = blundell.p0["L:TRO-TRI"]
    path = LinearPath({"L:TRO-TRI": L0}, {"L:TRO-TRI": 1.0})
    res = continuation(blundell.system, blundell.q0, path, 400.0, 0.0)
    assert res.status is Status.TRAVEL_LIMIT
    assert 0.0 < res.s_reached < 400.0
    assert all(p.checksum <= 1e-9 for p in res.points)


# ----------------------------------------------------------------------------- Algorithm C on the corner

def test_travel_limit_at_rocker_over_centre(pushrod):
    """s06 Algorithm C check: the sweep runs to +35 mm then halves the step and stops with TRAVEL_LIMIT at
    z = 39.9243 mm; a direct solve at +41 mm from there returns NO_SOLUTION."""
    res = pushrod.sweep(0.0, 60.0, wheel_centre_z=1.0)
    assert res.status is Status.TRAVEL_LIMIT
    assert abs(res.s_reached - 39.9243) < 2e-3
    last = res.points[-1]
    assert last.cond_scaled > 50 * res.kappa0
    direct = pushrod.solve(q_start=last.q, wheel_centre_z=41.0)
    assert direct.status is Status.NO_SOLUTION


def test_branch_signature_detects_mirror_root(pushrod):
    """s06 input check 8: the mirror root of the UBJ tripod changes the triple-product signature."""
    S = pushrod.system
    sig0 = S.branch_signature(pushrod.q0)
    P = S.all_points(pushrod.q0)
    from suspkin.geometry import points3s
    r = points3s(P["UF"], P["UR"], P["LBJ"], *(np.linalg.norm(P["UBJ"] - P[k]) for k in ("UF", "UR", "LBJ")))
    other = min(r.roots, key=lambda x: x[2])
    q = pushrod.q0.copy()
    q[S.index("UBJ")] = other
    assert S.branch_signature(q) != sig0


def test_corrector_jump_is_branch_jump():
    """Algorithm C step 5: a corrector move far beyond the predictor is rejected; if it persists down to
    h_min the sweep stops with BRANCH_JUMP. Forced here with a zero floor and factor on a sharp turn."""
    from suspkin.solver import FunctionPath
    from suspkin.solver.constraints import PointDriver
    cons = [Distance("A", "B", "L"), Distance("B", "C", "L2"), PointDriver("B", [1.0, 0, 0], "bx"),
            PointDriver("B", [0, 0, 1.0], "bz"), PointDriver("C", [0, 1.0, 0], "cy"),
            PointDriver("C", [0, 0, 1.0], "cz")]
    S = ConstraintSystem(["B", "C"], [], {"A": np.zeros(3)}, cons,
                         {"L": 2.0, "L2": 3.5, "bx": 1.0, "bz": 0.0, "cy": 0.0, "cz": 0.0})
    q0 = np.r_[1.0, np.sqrt(3.0), 0.0, 1.0 + np.sqrt(3.5 ** 2 - 3.0), 0.0, 0.0]
    path = FunctionPath(lambda s: {"bx": 1.0 + s})
    opts = ContinuationOptions(h0=0.5, h_min=1e-3, jump_floor=0.0, jump_factor=0.0)
    res = continuation(S, q0, path, 0.5, 0.0, options=opts)
    assert res.status is Status.BRANCH_JUMP


# ----------------------------------------------------------------------------- oracle (s06)

def test_oracle_matches_newton_pushrod():
    """s06 oracle check: over z_LBJ = -40 .. +30 mm the closed form and Newton agree to about 1e-9 mm."""
    m = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"], drivers=("lower_ball_joint_z", "rack_travel"))
    z0 = m.design_driver_values["lower_ball_joint_z"]
    res = m.sweep(-40.0, 30.0, stops=list(np.arange(-40.0, 31.0, 10.0)), lower_ball_joint_z=1.0)
    assert res.status is Status.OK
    worst = 0.0
    for pt in res.stops:
        o = corner_oracle(m, z0 + pt.s)
        assert o.status is Status.OK
        worst = max(worst, np.abs(o.q - pt.q).max())
    assert worst < 1e-9


@pytest.mark.parametrize("rack", [-15.0, 10.0])
def test_oracle_matches_newton_with_rack_travel(rack):
    m = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"], drivers=("lower_ball_joint_z", "rack_travel"))
    pt = m.solve_by_continuation(lower_ball_joint_z=12.0, rack_travel=rack)
    o = corner_oracle(m, m.design_driver_values["lower_ball_joint_z"] + 12.0, rack)
    assert np.abs(o.q - pt.q).max() < 1e-9


def test_oracle_matches_newton_blundell():
    m = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"], drivers=("lower_ball_joint_z",))
    z0 = m.design_driver_values["lower_ball_joint_z"]
    res = m.sweep(-60.0, 90.0, stops=[-60.0, -30.0, 30.0, 60.0, 90.0], lower_ball_joint_z=1.0)
    assert res.status is Status.OK
    assert max(np.abs(corner_oracle(m, z0 + p.s).q - p.q).max() for p in res.stops) < 1e-9


def test_oracle_reports_no_solution(blundell):
    m = build_corner(blundell.hardpoints, drivers=("lower_ball_joint_z",))
    assert corner_oracle(m, 5000.0).status is Status.NO_SOLUTION


# ----------------------------------------------------------------------------- derivatives (s07)

def _fd_jacobian(S, q, p, h):
    cols = []
    for k in range(S.n):
        e = np.zeros(S.n)
        e[k] = h
        cols.append((S.residual(q + e, p) - S.residual(q - e, p)) / (2 * h))
    return np.column_stack(cols)


def _poses(model, travels):
    out = []
    for t in travels:
        pt = model.solve_by_continuation(**t)
        assert not hasattr(pt, "points"), t
        out.append((pt.q, pt.params))
    return out


@pytest.mark.parametrize("which", ["pushrod", "blundell"])
def test_analytic_jacobian_matches_central_differences(which, pushrod, blundell):
    """s07 "Checking derivatives": central differences with h ~ u^(1/3) x scale. The constraints are
    quadratic, so the central difference has no truncation error; agreement is at round-off level."""
    m = pushrod if which == "pushrod" else blundell
    trav = [{"wheel_centre_z": z} for z in (-30.0, 0.0, 20.0)]
    if which == "pushrod":
        trav += [{"wheel_centre_z": 15.0, "rack_travel": -12.0}]
    for q, p in [(m.q0, m.p0)] + _poses(m, trav[0:1] + trav[2:]):
        Ja = m.system.jacobian(q, p)
        Jn = _fd_jacobian(m.system, q, p, h=6e-6 * 500.0)
        assert np.abs(Ja - Jn).max() <= 1e-7 * np.abs(Ja).max()


def test_gamma_matches_finite_difference(pushrod):
    """γ = −(Φ_q q̇)_q q̇ (s06 library rule): matches a central difference of Φ_q along q̇."""
    S = pushrod.system
    (q, p), = _poses(pushrod, [{"wheel_centre_z": 18.0, "rack_travel": 5.0}])
    dp = {"drv:wheel_centre_z": 1.0, "drv:rack_travel": 0.3}
    qd = velocity(S, q, p, dp)
    h = 1e-4
    g_fd = -((S.jacobian(q + h * qd, p) - S.jacobian(q - h * qd, p)) / (2 * h)) @ qd
    np.testing.assert_allclose(S.gamma(q, qd, p, dp), g_fd, atol=1e-9)


def test_parameter_jacobian_matches_finite_difference(pushrod):
    S, q, p = pushrod.system, pushrod.q0, pushrod.p0
    Jp = S.dphi_dp(q, p)
    for k, name in enumerate(S.param_names):
        h = 1e-4 * max(1.0, abs(p[name]))
        pp, pm = dict(p), dict(p)
        pp[name] += h
        pm[name] -= h
        np.testing.assert_allclose(Jp[:, k], (S.residual(q, pp) - S.residual(q, pm)) / (2 * h), atol=1e-6)


@pytest.mark.parametrize("driver", ["wheel_centre_z", "rack_travel"])
def test_velocity_solution_is_exact_derivative(pushrod, driver):
    """s07: q′ = dq/ds from Φ_q q′ = −Φ_p p′ equals the central difference of converged positions."""
    base = {"wheel_centre_z": 12.0, "rack_travel": 4.0}
    pt = pushrod.solve_by_continuation(**base)
    qd = velocity(pushrod.system, pt.q, pt.params, {f"drv:{driver}": 1.0})
    h = 1e-3
    up = pushrod.solve(q_start=pt.q, **{**base, driver: base[driver] + h})
    dn = pushrod.solve(q_start=pt.q, **{**base, driver: base[driver] - h})
    np.testing.assert_allclose(qd, (up.q - dn.q) / (2 * h), atol=1e-7)


# ----------------------------------------------------------------------------- redundancy (s06)

def test_redundant_constraint_detected(pushrod):
    """s06 part 5: a distance from LBJ to the mid-point of the lower axis is implied by the two wishbone
    rows; rank stays 30 with 31 rows and pivoted QR leaves the added row out."""
    S0 = pushrod.system
    P = S0.all_points(pushrod.q0)
    M = 0.5 * (P["LF"] + P["LR"])
    kin = [c for c in S0.constraints if not c.label.startswith("driver")]
    drv = [c for c in S0.constraints if c.label.startswith("driver")]
    params = dict(pushrod.p0, **{"L:M-LBJ": float(np.linalg.norm(P["LBJ"] - M))})
    S = ConstraintSystem(S0.points, S0.scalars, {**S0.fixed, "M": M}, kin + [Distance("M", "LBJ", "L:M-LBJ")] + drv,
                         params, S0.signature)
    J = (S.row_scale(params)[:, None] * S.jacobian(pushrod.q0, params))[: S.m_kinematic]
    assert S.rank_kinematic(pushrod.q0, params) == 30 and S.m_kinematic == 31
    assert redundant_rows(J) == [30]
