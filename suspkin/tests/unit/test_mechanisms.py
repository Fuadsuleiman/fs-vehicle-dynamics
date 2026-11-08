"""Textbook mechanisms written in the s06 point-coordinate library and solved by Algorithms N and C:
slider-crank branches (TC-HAU-04), bifurcation and lock-up (TC-HAU-06), redundancy by rank (TC-HAU-07),
four-bar continuation over a revolution (TC-NIK-02), driven double pendulum (TC-HAU-01).
Planar mechanisms are 3-D point systems with z rows fixed to 0; units are the book's (m or generic)."""
import math

import numpy as np
from verify_part1 import compare

from suspkin.solver import ConstraintSystem, ContinuationOptions, FunctionPath, continuation, solve_position
from suspkin.solver.constraints import Distance, PointDriver, PointTarget
from suspkin.solver.rank import numerical_rank
from suspkin.solver.velocity import acceleration, factorise, velocity
from suspkin.status import Status

EX = np.array([1.0, 0.0, 0.0])
METRIC = ContinuationOptions(h0=0.01, h_min=1e-9, h_max=0.02, jump_floor=0.05)


def slider_crank(crank: float, rod: float, bx: float) -> ConstraintSystem:
    """Crank A-B about A = 0, rod B-C, slider C on the x axis, crank pin x driven (point coordinates)."""
    cons = [Distance("A", "B", "L:AB"), Distance("B", "C", "L:BC"),
            PointTarget("C", ("c_y", "c_z"), (1, 2)), PointTarget("B", ("b_z",), (2,)),
            PointDriver("B", EX, "drv:bx")]
    return ConstraintSystem(["B", "C"], [], {"A": np.zeros(3)}, cons,
                            {"L:AB": crank, "L:BC": rod, "c_y": 0.0, "c_z": 0.0, "b_z": 0.0, "drv:bx": bx})


def test_slider_crank_branches(part1_cases):
    """TC-HAU-04: from the right estimate Newton finds the printed pose; from the sign-error estimate it
    converges silently to the mirror branch (status OK). Branch retention must therefore come from
    continuation, not from Newton's status."""
    case = part1_cases["TC-HAU-04"]
    S = slider_crank(2.0, 3.5, 2.0 * math.cos(math.pi / 4))
    p = S.p()
    b_est = np.array([-0.5, 0.0, 0.0]) + 2.0 * np.array([math.cos(0.5), math.sin(0.5), 0.0])
    out = {}
    for tag, cx in (("right_branch", 5.0), ("wrong_branch", -5.0)):
        res = solve_position(S, np.r_[b_est, cx, 0.0, 0.0], p)
        assert res.status is Status.OK
        B, C = res.q[:3], res.q[3:]
        mid = 0.5 * (B + C)
        out[tag] = {"crank": [0.0, 0.0, math.atan2(B[1], B[0])],
                    "rod": [mid[0], mid[1], math.atan2(C[1] - B[1], C[0] - B[0])], "slider_x": C[0]}
    exp = {k: case["expected"][k] for k in out}
    assert not compare(exp, out, case["tolerance"])


def test_bifurcation_det_sign_change_stops_sweep():
    """TC-HAU-06 (equal links): sweeping the crank from 85 to 95 deg crosses the bifurcation at 90 deg.
    det J changes sign and sigma_min passes near zero; Algorithm C stops with BRANCH_JUMP."""
    S = slider_crank(1.0, 1.0, math.cos(math.radians(85)))
    path = FunctionPath(lambda s: {"drv:bx": np.cos(np.radians(s))})
    b0 = np.array([math.cos(math.radians(85)), math.sin(math.radians(85)), 0.0])
    q0 = np.r_[b0, 0.0, 0.0, 0.0]                        # branch with C at A (phi2 = pi/2 - phi1)
    res = continuation(S, q0, path, 95.0, 85.0, options=ContinuationOptions(h0=3.0, h_max=3.0, jump_floor=0.5))
    assert res.status is Status.BRANCH_JUMP and "det J changed sign" in res.message
    assert res.s_reached < 90.0
    near = solve_position(S, q0, S.p({"drv:bx": math.cos(math.radians(89.999))}))
    start = solve_position(S, q0, S.p())
    assert near.status is Status.OK and near.sigma_min < 1e-4 and start.sigma_min > 1e-2


def test_lock_up_travel_limit_and_velocity_growth(part1_cases):
    """TC-HAU-06 (rod 1.9 < crank 2): the crank pin follows phi1 = pi/4 + 2 pi t; Algorithm C stops with
    TRAVEL_LIMIT at the lock-up time, and the slider speed grows without bound as it is approached."""
    case = part1_cases["TC-HAU-06"]
    S = slider_crank(2.0, 1.9, 2.0 * math.cos(math.pi / 4))
    path = FunctionPath(lambda t: {"drv:bx": 2.0 * np.cos(np.pi / 4 + 2 * np.pi * t)},
                        df=lambda t: {"drv:bx": -4.0 * np.pi * math.sin(math.pi / 4 + 2 * math.pi * t)},
                        d2f=lambda t: {"drv:bx": -8.0 * np.pi ** 2 * math.cos(math.pi / 4 + 2 * math.pi * t)})
    b0 = np.array([math.sqrt(2), math.sqrt(2), 0.0])
    q0 = np.r_[b0, math.sqrt(2) + math.sqrt(1.9 ** 2 - 2.0), 0.0, 0.0]
    t_lock = (math.asin(0.95) - math.pi / 4) / (2 * math.pi)    # rod vertical: 2 sin(phi1) = 1.9
    opts = ContinuationOptions(h0=0.002, h_min=1e-8, h_max=0.004, jump_floor=0.05)
    res = continuation(S, q0, path, 0.2, 0.0, stops=[0.9 * t_lock, 0.999 * t_lock], options=opts)
    assert res.status is Status.TRAVEL_LIMIT
    assert abs(res.s_reached - t_lock) < 1e-5
    v = [abs(res.at(x, 1e-12).qd[3]) for x in (0.9 * t_lock, 0.999 * t_lock)]
    out = {"lockup_time_rod19_s": res.s_reached, "xdot_ratio_0p999_to_0p9": v[1] / v[0]}
    tol = {"default": {"abs": 1e-5}, "by_key": {"xdot_ratio_0p999_to_0p9": {"abs": 1e-3}}}
    assert not compare({k: case["expected"][k] for k in out}, out, tol)


def _fd_jac(f, q, h=1e-6):
    q = np.asarray(q, float)
    return np.column_stack([(np.asarray(f(q + h * e)) - np.asarray(f(q - h * e))) / (2 * h) for e in np.eye(len(q))])


def test_redundancy_by_rank(part1_cases):
    """TC-HAU-07: scale-aware SVD rank (relative tolerance 1e-9) detects consistent redundancy and the
    isolated singular configuration that recovers rank when perturbed."""
    case = part1_cases["TC-HAU-07"]

    def ex377(q):
        x, y, p = q
        return [x * x + y * y - 1, (x + math.cos(p) - 1) ** 2 + (y + math.sin(p)) ** 2 - 1,
                (x + 2 * math.cos(p) - 2) ** 2 + (y + 2 * math.sin(p)) ** 2 - 1]

    def ex461(q):
        p1, x2, y2, p2, p3 = q
        return [x2 - math.cos(p1) - math.cos(p2), y2 - math.sin(p1) - math.sin(p2), x2 - math.cos(p3) - 1,
                y2 - math.sin(p3), (x2 + math.cos(p2) - 2) ** 2 + (y2 + math.sin(p2)) ** 2 - 1]
    c = {"deg60": [math.pi / 3, 1 + math.cos(math.pi / 3), math.sin(math.pi / 3), 0.0, math.pi / 3],
         "flat": [0.0, 2.0, 0.0, 0.0, 0.0]}   # the YAML's 60 deg config is rounded to 4 digits
    pert = [0.01, 1 + math.cos(0.01), math.sin(0.01), 0.0, 0.01]
    out = {"ex377_rank": numerical_rank(_fd_jac(ex377, [math.cos(0.7), math.sin(0.7), 0.0])),
           "ex461_rank_60deg": numerical_rank(_fd_jac(ex461, c["deg60"])),
           "ex461_rank_flat": numerical_rank(_fd_jac(ex461, c["flat"])),
           "ex461_rank_flat_perturbed": numerical_rank(_fd_jac(ex461, pert))}
    assert not compare(case["expected"], out, case["tolerance"])


def _angle_rate(d, v, a=None):
    n2 = d @ d
    w = (d[0] * v[1] - d[1] * v[0]) / n2
    if a is None:
        return w
    return (d[0] * a[1] - d[1] * a[0]) / n2 - 2.0 * (d @ v) * w / n2


def test_four_bar_full_revolution(part1_cases):
    """TC-NIK-02: crank stepped through 40 steps of 0.025 s on one branch, with exact velocities and
    accelerations from the velocity and acceleration solves."""
    case = part1_cases["TC-NIK-02"]
    w = 2 * math.pi

    def crank(t):
        a = 2.36 + w * t
        return {"bx": 0.2 * np.cos(a), "by": 0.2 * np.sin(a), "bz": 0.0 * a}
    path = FunctionPath(crank, df=lambda t: {"bx": -0.2 * w * math.sin(2.36 + w * t),
                                             "by": 0.2 * w * math.cos(2.36 + w * t), "bz": 0.0},
                        d2f=lambda t: {"bx": -0.2 * w * w * math.cos(2.36 + w * t),
                                       "by": -0.2 * w * w * math.sin(2.36 + w * t), "bz": 0.0})
    D = np.array([0.35, 0.1, 0.0])
    cons = [PointTarget("B", ("bx", "by", "bz")), Distance("B", "C", "L:BC"), Distance("D", "C", "L:DC"),
            PointTarget("C", ("cz",), (2,))]
    S = ConstraintSystem(["B", "C"], [], {"D": D}, cons, {"L:BC": 0.4, "L:DC": 0.3, "cz": 0.0, **crank(0.0)},
                         signature=[])
    B0 = np.array([0.2 * math.cos(2.36), 0.2 * math.sin(2.36), 0.0])
    q0 = np.r_[B0, B0 + 0.4 * np.array([math.cos(0.57), math.sin(0.57), 0.0])]
    stops = [0.025 * k for k in range(41)]
    res = continuation(S, q0, path, 1.0, 0.0, stops=stops, options=METRIC)
    assert res.status is Status.OK
    rows = []
    for k in (0, 1, 2, 3, 39, 40):
        pt = res.at(0.025 * k)
        p = pt.params
        qdd = acceleration(S, pt.q, pt.qd, p, path.d1(pt.s), path.d2(pt.s))
        B, C, vB, vC, aB, aC = pt.q[:3], pt.q[3:], pt.qd[:3], pt.qd[3:], qdd[:3], qdd[3:]
        d2, d3 = C - B, C - D
        rows.append([2.36 + w * pt.s, math.atan2(d2[1], d2[0]), math.atan2(d3[1], d3[0]),
                     _angle_rate(d2, vC - vB), _angle_rate(d3, vC), _angle_rate(d2, vC - vB, aC - aB),
                     _angle_rate(d3, vC, aC)])
    assert not compare(case["expected"], {"table": rows}, case["tolerance"])   # rows 39-40: same branch


def test_driven_double_pendulum(part1_cases):
    """TC-HAU-01 (positions, velocities, accelerations). The first Newton step dq1, gamma and the
    iteration count are specific to Haug's angle coordinates and are not compared (n/a)."""
    case = part1_cases["TC-HAU-01"]

    def p1(t):
        a = math.pi * t / 6 + 5 * math.pi / 3
        return a, {"p1x": np.cos(a), "p1y": np.sin(a), "p1z": 0.0 * a}
    w = math.pi / 6
    df = {"p1x": -w * math.sin(5 * math.pi / 3), "p1y": w * math.cos(5 * math.pi / 3), "p1z": 0.0}
    ddf = {"p1x": -w * w * math.cos(5 * math.pi / 3), "p1y": -w * w * math.sin(5 * math.pi / 3), "p1z": 0.0}
    cons = [PointTarget("P1", ("p1x", "p1y", "p1z")), Distance("P1", "P2", "L:12"),
            PointTarget("P2", ("p2y", "p2z"), (1, 2))]
    S = ConstraintSystem(["P1", "P2"], [], {}, cons, {"L:12": 1.0, "p2y": -1.0, "p2z": 0.0, **p1(0.0)[1]})
    p = S.p()
    res = solve_position(S, [0.5, -0.866, 0.0, 1.5, -1.0, 0.0], p)
    assert res.status is Status.OK
    fac = factorise(S, res.q, p)
    qd = velocity(S, res.q, p, df, fac)
    qdd = acceleration(S, res.q, qd, p, df, ddf, fac)

    def coords(q, v, a):
        d = q[3:] - q[:3]
        phi2 = math.atan2(d[1], d[0]) % (2 * math.pi)
        return ([q[0], q[1], p1(0.0)[0], q[3], q[4], phi2],
                [v[0], v[1], w, v[3], v[4], _angle_rate(d, v[3:] - v[:3])],
                [a[0], a[1], 0.0, a[3], a[4], _angle_rate(d, v[3:] - v[:3], a[3:] - a[:3])])
    qq, vv, aa = coords(res.q, qd, qdd)
    out = {"q": qq, "qdot": vv, "qddot": aa}
    assert not compare({k: case["expected"][k] for k in out}, out, case["tolerance"])
