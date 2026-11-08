"""Phase 1b outputs (s02, s03, s04, s05) on the Blundell §4.10 corner and textbook cases.

Blundell values are the s02 test values (reference's ADAMS-verified solve). Book letters: D = UBJ, G = LBJ,
C = RD, J = TRI. The corner is driven by the wheel-centre height unless the s02 test says strut length.
"""
import copy
import math

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, load_yaml, mirrored_pair

from suspkin.model import build_corner, load_hardpoints, load_hardpoints_dict
from suspkin.outputs.axle import heave_roll_centre, kinematic_roll_centre, roll_state
from suspkin.outputs.instant import AntiConfig, anti_outputs, fvic, screw_axis, svic
from suspkin.outputs.motion import motion_outputs, wheel_rate
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.rigid import Twist
from suspkin.outputs.side import for_side
from suspkin.outputs.steering import ackermann_percent, ideal_outer_angle, instant_steer_axis, steer_state
from suspkin.outputs.wheel import wheel_outputs
from suspkin.solver.velocity import velocity
from suspkin.status import Status

DEG = 180.0 / math.pi


@pytest.fixture(scope="module")
def bl():
    return build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])


@pytest.fixture(scope="module")
def bl_design(bl):
    return solve_pose(bl)


@pytest.fixture(scope="module")
def strut():
    m = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"], drivers=("damper_length",))
    res = m.sweep(-100.0, 0.0, stops=[-50.0, -100.0], damper_length=1.0)
    assert res.status is Status.OK
    return m, res


@pytest.fixture(scope="module")
def bl_rack():
    """Blundell corner with the tie-rod inner point J on a rack along y (s02 steer tests)."""
    doc = load_yaml(BLUNDELL_YAML)
    doc["corners"][0]["topology"]["steering"] = {"type": "rack", "axis": [0, 1, 0]}
    return build_corner(next(iter(load_hardpoints_dict(doc).corners.values())),
                        drivers=("damper_length", "rack_travel"))


# ------------------------------------------------------------------------------------------- s02 wheel

def test_spindle_offset_and_identities(bl, strut):
    w = wheel_outputs(bl, bl.q0)
    assert w.spindle_offset_mm == pytest.approx(70.773, abs=1e-3)
    assert w.hub_offset_x_mm == pytest.approx(-0.829, abs=1e-3)
    assert w.identity_residual_mm < 1e-9
    assert w.spindle_offset_mm - w.scrub_radius_mm == pytest.approx(265 * math.tan(math.radians(w.kpi_deg)), abs=1e-9)
    m, res = strut
    w = wheel_outputs(m, res.at(-100.0).q)
    assert w.spindle_offset_mm == pytest.approx(71.193, abs=1e-3)
    assert w.hub_offset_x_mm == pytest.approx(-3.451, abs=1e-3)
    assert w.identity_residual_mm < 1e-9
    assert w.caster_deg == pytest.approx(7.6576, abs=1e-3) and w.kpi_deg == pytest.approx(10.3532, abs=1e-3)
    assert w.scrub_radius_locked_mm == pytest.approx(33.527, abs=1e-3)
    assert w.trail_locked_mm == pytest.approx(21.359, abs=1e-3)
    assert w.scrub_radius_mm == pytest.approx(33.825, abs=1e-3) and w.trail_mm == pytest.approx(31.802, abs=1e-3)
    assert w.spindle_offset_perp_mm == pytest.approx(w.spindle_offset_mm * math.cos(math.radians(w.kpi_deg)))


def test_ground_referenced_relations(bl):
    """s01 test: ground normal of a body rolled by phi (pitched by theta); zero static toe -> exact."""
    w0 = wheel_outputs(bl, bl.q0)
    same = wheel_outputs(bl, bl.q0, n=[0, 0, 1])
    assert same.camber_deg == w0.camber_deg and same.trail_mm == w0.trail_mm
    phi = math.radians(1.0)
    wr = wheel_outputs(bl, bl.q0, n=[0, math.sin(phi), math.cos(phi)])           # R_x(phi)^T e_z
    assert wr.camber_deg == pytest.approx(w0.camber_deg - 1.0, abs=1e-4)
    assert wr.kpi_deg == pytest.approx(w0.kpi_deg + 1.0, abs=1e-4)
    th = math.radians(1.0)
    wp = wheel_outputs(bl, bl.q0, n=[-math.sin(th), 0, math.cos(th)])            # R_y(theta)^T e_z
    assert wp.caster_deg == pytest.approx(w0.caster_deg - 1.0, abs=1e-4)


def test_bump_camber_and_steer_quadratic_terms(bl):
    """eps_BC2 = 1/2 gamma'' and eps_BS2 = 1/2 toe'' from q'' agree with differences of the exact rates."""
    for z in (0.0, 30.0):
        p0, pp, pm = (solve_pose(bl, wheel_centre_z=z + d) for d in (0.0, 0.05, -0.05))
        r0 = p0.wheel().rates
        for key in ("camber", "toe"):
            fd = (pp.wheel().rates[f"{key}_per_mm"] - pm.wheel().rates[f"{key}_per_mm"]) / 0.1
            assert r0[f"{key}_quadratic"] == pytest.approx(0.5 * fd, rel=1e-6, abs=1e-12)
    w = solve_pose(bl).wheel().rates
    assert math.radians(w["camber_per_mm"]) == pytest.approx(2.6066e-6, rel=1e-4)
    assert math.radians(w["toe_per_mm"]) == pytest.approx(4.2962e-7, rel=1e-4)


def test_right_wheel_wrapper_mirror_test(bl):
    """s01 test: mirror the Blundell corner, solve both in heave: physical outputs equal, delta_R = -delta_L."""
    doc = load_yaml(BLUNDELL_YAML)
    blk = doc["corners"][0]
    right = copy.deepcopy(blk)
    right.update(id="FR", side="right")
    for k, v in right["points"].items():
        right["points"][k] = [v[0], -v[1], v[2]]
    doc["corners"] = [blk, right]
    hf = load_hardpoints_dict(doc)
    mL, mR = build_corner(hf.corners["FL"]), build_corner(hf.corners["FR"])
    for z in (-20.0, 0.0, 25.0):
        pl, pr = solve_pose(mL, wheel_centre_z=z), solve_pose(mR, wheel_centre_z=z)
        L = for_side(pl.wheel(), "left")
        R = for_side(pr.wheel(), "right")
        for f in ("toe_deg", "camber_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm",
                  "spindle_offset_mm", "half_track_change_mm"):
            assert getattr(L, f) == pytest.approx(getattr(R, f), abs=1e-10), f
        assert R.steer_deg == pytest.approx(-L.steer_deg, abs=1e-12)
        assert R.wheel_centre[1] == pytest.approx(-L.wheel_centre[1]) and R.spin_axis[1] < 0
        assert R.rates["toe_per_mm"] == pytest.approx(L.rates["toe_per_mm"], abs=1e-12)
        assert R.omega[0] == pytest.approx(-L.omega[0]) and R.omega[1] == pytest.approx(L.omega[1])
    with pytest.raises(ValueError):
        for_side(L, "middle")


# ------------------------------------------------------------------------------------- instant centres

def test_instant_centres_blundell(bl, bl_design, strut):
    w, tw = bl_design.wheel(), bl_design.twist()
    assert tw.omega == pytest.approx([-2.607e-6, -2.8086e-4, -4.296e-7], rel=1e-3)
    vP = tw.velocity_at(w.contact_point)
    f = fvic(w.contact_point, vP, tw.omega)
    assert f.at_infinity and vP[1] / vP[2] == pytest.approx(0.032341, abs=1e-6)
    s = svic(w.contact_point, vP, tw.omega)
    assert not s.at_infinity and s.point == pytest.approx([-3560.5, 176.09], abs=0.05)
    assert s.point[1] / -s.point[0] == pytest.approx(vP[0] / vP[2], rel=1e-9)
    m, res = strut
    for stroke, fv, ratio, sv in ((-50.0, (-3823.5, -971.0), -0.23459, (-4010.8, 300.4)),
                                  (-100.0, (-907.8, -649.0), -0.52572, None)):
        pt = res.at(stroke)
        w = wheel_outputs(m, pt.q)
        from suspkin.outputs.rigid import upright_twist
        S = m.system
        t = upright_twist(S.state(pt.q), S.velocity_state(pt.qd))
        vP = t.velocity_at(w.contact_point)
        f = fvic(w.contact_point, vP, t.omega)
        assert f.point == pytest.approx(fv, abs=0.1) and vP[1] / vP[2] == pytest.approx(ratio, abs=1e-5)
        if sv:
            assert svic(w.contact_point, vP, t.omega).point == pytest.approx(sv, abs=0.1)
        # least-squares omega == direct three-point solve (s02)
        X, V = S.state(pt.q), S.velocity_state(pt.qd)
        d1, d2 = X.pt("LBJ") - X.pt("WC"), X.pt("UBJ") - X.pt("WC")
        w1, w2 = V.pt("LBJ") - V.pt("WC"), V.pt("UBJ") - V.pt("WC")
        A = np.vstack([np.cross(np.eye(3), -d) for d in (d1, d2)])  # omega x d = -d x omega
        direct = np.linalg.lstsq(A, np.concatenate([w1, w2]), rcond=None)[0]
        assert np.abs(direct - t.omega).max() < 1e-15 * 1e3


def test_screw_axis_knapczyk_and_blundell(bl_design):
    tw = Twist(ref=np.array([-1.9, 711.7, 20.0]) / 1000.0, omega=np.array([0.4835, 0.8718, 0.0785]),
               v_ref=np.array([-0.0933, -0.0129, 1.0426]))
    ax = screw_axis(tw)
    assert ax.direction == pytest.approx(np.array([0.4835, 0.8718, 0.0785]) / np.linalg.norm([0.4835, 0.8718, 0.0785]))
    assert ax.point == pytest.approx([0.9081, 0.2003, 0.0951], abs=2e-4)
    assert ax.pitch_mm_per_rad == pytest.approx(0.0255, abs=1e-4)
    ax = screw_axis(bl_design.twist())
    assert ax.direction == pytest.approx([-0.00928, -0.99996, -0.00153], abs=2e-5)
    assert ax.point == pytest.approx([-3560.0, 711.18, 175.01], abs=0.05)
    assert ax.pitch_mm_per_rad == pytest.approx(-122.2, abs=0.05)


def test_instant_steer_axis_through_ball_joints(bl_rack):
    """s02 test 3: strut locked, J driven in y: the steer axis passes through G and D, pitch 0, dir = +-u."""
    p = solve_pose(bl_rack)
    ax, cas, kpi = instant_steer_axis(p)
    X = bl_rack.system.state(p.q)
    G, D = X.pt("LBJ"), X.pt("UBJ")
    u = (D - G) / np.linalg.norm(D - G)
    for Q in (G, D):
        r = Q - ax.point
        assert np.linalg.norm(r - (r @ ax.direction) * ax.direction) < 1e-9
    assert abs(ax.pitch_mm_per_rad) < 1e-9
    assert abs(abs(ax.direction @ u) - 1.0) < 1e-12
    assert cas == pytest.approx(5.0270, abs=1e-4) and kpi == pytest.approx(8.1672, abs=1e-4)


def test_steered_caster_kpi_wheel_frame(bl_rack):
    """s02 "Steered caster and steered KPI": J moved +10 mm in y."""
    p = solve_pose(bl_rack, rack_travel=10.0)
    w = p.wheel()
    assert w.steer_deg == pytest.approx(-4.0874, abs=1e-4)
    assert w.caster_deg == pytest.approx(5.0270, abs=1e-4) and w.kpi_deg == pytest.approx(8.1672, abs=1e-4)
    assert w.caster_wheel_frame_deg == pytest.approx(4.4321, abs=1e-4)
    assert w.kpi_wheel_frame_deg == pytest.approx(8.4984, abs=1e-4)
    d, nu, la = (math.radians(v) for v in (w.steer_deg, w.caster_deg, w.kpi_deg))
    assert math.degrees(math.atan(math.tan(nu) * math.cos(d) + math.tan(la) * math.sin(d))) == \
        pytest.approx(w.caster_wheel_frame_deg, abs=1e-9)
    assert math.degrees(math.atan(-math.tan(nu) * math.sin(d) + math.tan(la) * math.cos(d))) == \
        pytest.approx(w.kpi_wheel_frame_deg, abs=1e-9)


# ----------------------------------------------------------------------------------------- roll centres

def test_krc_blundell_and_velocity_form(bl):
    h = heave_roll_centre(bl)
    assert h.krc.z == pytest.approx(0.032341 * 678.0, abs=1e-3)          # s03: 21.93 mm
    assert h.krc.y == pytest.approx(0.0, abs=1e-9)
    for z in (-30.0, 0.0, 40.0):
        h = heave_roll_centre(bl, z)
        assert h.status is Status.OK
        assert h.krc.z == pytest.approx(h.z_velocity_form_mm, abs=1e-9)    # Dixon velocity form == IC
        assert h.krc.irc_left_z == pytest.approx(h.krc.z, abs=1e-9)
        hp, hm = heave_roll_centre(bl, z + 0.01), heave_roll_centre(bl, z - 0.01)
        assert h.migration_dz_per_mm == pytest.approx((hp.krc.z - hm.krc.z) / 0.02, rel=1e-6)


def _synthetic_axle(T, eL, eR, zL=0.0, zR=0.0, wx=1e-3):
    """Contact points at Y = +-T/2, heights zL/zR (body frame); swing-arm lines rising inboard at eL/eR."""
    return ((np.array([0.0, T / 2, zL]), np.array([0.0, eL, 1.0]), np.array([wx, 0.0, 0.0])),
            (np.array([0.0, -T / 2, zR]), np.array([0.0, -eR, 1.0]), np.array([-wx, 0.0, 0.0])))


def test_krc_homogeneous_closed_forms():
    """s03 closed forms (Dixon eqs 8.7.7, 8.8.2-8.8.3; this reference's 1500 mm check) and the degenerate cases."""
    (PL, vL, wL), (PR, vR, wR) = _synthetic_axle(1500.0, 0.2, 0.1)
    rc = kinematic_roll_centre(PL, vL, wL, PR, vR, wR)
    assert rc.z == pytest.approx(1500 * 0.2 * 0.1 / 0.3) and rc.z == pytest.approx(100.0)
    assert rc.y == pytest.approx(750 * (0.2 - 0.1) / 0.3)
    assert 0.25 * 1500 * (0.2 + 0.1) == pytest.approx(112.5)            # H_roll (mean of IRCs), not Z_K
    assert 0.5 * (rc.irc_left_z + rc.irc_right_z) == pytest.approx(112.5)
    T, e0, z = 1400.0, 0.14, 30.0
    (PL, vL, wL), (PR, vR, wR) = _synthetic_axle(T, e0, 0.09, zL=z, zR=-10.0)
    rc = kinematic_roll_centre(PL, vL, wL, PR, vR, wR)
    eL, eR, zL, zR = e0, 0.09, z, -10.0
    assert rc.y == pytest.approx(((zL - zR) + 0.5 * T * (eL - eR)) / (eL + eR))
    assert rc.z == pytest.approx((zR * eL + zL * eR + T * eL * eR) / (eL + eR))
    # coincident along the ground (no scrub, omega_x = 0) -> (0, 0); parallel distinct -> at infinity
    rc = kinematic_roll_centre(*_synthetic_axle(1500.0, 0.0, 0.0, wx=0.0)[0], *_synthetic_axle(1500.0, 0.0, 0.0,
                                                                                               wx=0.0)[1])
    assert rc.coincident and (rc.y, rc.z) == (0.0, 0.0)
    (PL, vL, _), (PR, _, _) = _synthetic_axle(1500.0, 0.1, -0.1)
    rc = kinematic_roll_centre(PL, vL, np.zeros(3), PR, vL.copy(), np.zeros(3))
    assert rc.at_infinity and math.isnan(rc.z) and rc.sin_angle < 1e-12


def _dixon_roll_rc(T, e0, e1, phi):
    zR, zL = 0.5 * T * phi, -0.5 * T * phi
    (PL, vL, wL), (PR, vR, wR) = _synthetic_axle(T, e0 + e1 * zL, e0 + e1 * zR, zL, zR)
    rc = kinematic_roll_centre(PL, vL, wL, PR, vR, wR)
    return rc.y, rc.z


def test_tc_dix_05_roll_migration(part1_cases):
    """TC-DIX-05: KRC lateral and vertical migration in roll of a symmetric axle with eps = e0 + e1 z,
    through the homogeneous intersection (finite differences, step 1e-4 rad as the case states)."""
    case = part1_cases["TC-DIX-05"]
    h = case["inputs"]["finite_difference_step"]
    for ex in ("ex1", "ex2"):
        T, e0, e1 = (case["inputs"][ex][k] for k in ("T", "eps_BScd0", "eps_BScd1"))
        exp = case["expected"][ex]
        y0, z0 = _dixon_roll_rc(T, e0, e1, 0.0)
        yp, zp = _dixon_roll_rc(T, e0, e1, h)
        ym, zm = _dixon_roll_rc(T, e0, e1, -h)
        assert z0 == pytest.approx(exp["H0"], abs=1e-4)
        assert (yp - ym) / (2 * h) == pytest.approx(exp["eps_B1_Roll"], abs=1e-3)
        assert 0.5 * (zp - 2 * z0 + zm) / h ** 2 == pytest.approx(exp["eps_H2_Roll"], rel=1e-4)
        if "eps_B1_SB" in exp:                                           # single left bump, corrected form
            def sb(zl):
                (PL, vL, wL), (PR, vR, wR) = _synthetic_axle(T, e0 + e1 * zl, e0, zl, 0.0)
                return kinematic_roll_centre(PL, vL, wL, PR, vR, wR).y
            assert (sb(h) - sb(-h)) / (2 * h) == pytest.approx(exp["eps_B1_SB"], abs=1e-3)


def test_tc_dix_04_double_bump(part1_cases):
    case = part1_cases["TC-DIX-04"]
    T, e1, zA = case["inputs"]["T_m"], case["inputs"]["eps_BScd1_per_m"], case["inputs"]["z_A_m"]
    e0 = 0.1

    def H(z):
        (PL, vL, wL), (PR, vR, wR) = _synthetic_axle(T, e0 + e1 * z, e0 + e1 * z, z, z)
        return kinematic_roll_centre(PL, vL, wL, PR, vR, wR).z
    dH = H(zA) - H(0.0)
    assert dH * 1000 == pytest.approx(case["expected"]["dH_body_mm"], abs=1e-6)
    assert (dH - zA) * 1000 == pytest.approx(case["expected"]["dZ_ground_mm"], abs=1e-6)
    assert 1 + 0.5 * T * e1 == pytest.approx(0.58)


# ----------------------------------------------------------------------------------------------- roll

def test_roll_camber_and_steer_blundell(bl):
    """s02 roll test 1: T_W = 1356 mm; central difference of the two-corner roll solve over +-0.01 deg (O(h^2)
    truncation ~1e-8 deg/deg at that step, D16) and over +-0.001 deg to 1e-9."""
    r = roll_state(bl, 0.0)
    assert r.roll_steer == pytest.approx(678 * 4.2962e-7, rel=1e-4)
    assert r.roll_camber_left == pytest.approx(-1.7673e-3, rel=1e-4)
    assert r.roll_camber_right == pytest.approx(1.7673e-3, rel=1e-4)
    assert r.roll_camber_ground_left == pytest.approx(-1.001767, abs=1e-6)
    assert r.roll_camber_ground_right == pytest.approx(1.001767, abs=1e-6)
    assert r.placards and "rigid tyres" in r.placards[0]
    for phi, h, tol in ((0.0, 0.01, 2e-8), (0.0, 0.001, 1e-9), (2.0, 0.001, 1e-9)):
        r0, rp, rm = roll_state(bl, phi), roll_state(bl, phi + h), roll_state(bl, phi - h)
        assert rp.phi_deg == pytest.approx(phi + h, abs=1e-12)
        k = 1 / (2 * h)
        assert r0.roll_camber_left == pytest.approx((rp.camber_left_deg - rm.camber_left_deg) * k, abs=tol)
        assert r0.roll_camber_right == pytest.approx((rp.camber_right_deg - rm.camber_right_deg) * k, abs=tol)
        assert r0.roll_steer == pytest.approx((rp.steer_mean_deg - rm.steer_mean_deg) * k, abs=tol)
        assert r0.roll_camber_ground_left == pytest.approx(
            (rp.ground_camber_left_deg - rm.ground_camber_left_deg) * k, abs=tol)
        assert r0.roll_toe_left == pytest.approx((rp.toe_left_deg - rm.toe_left_deg) * k, abs=tol)


def test_roll_steer_dixon_linear_relation():
    """s02 roll test 2 / s04: eps_RS = T/2 x toe gradient; Dixon Fig 6.2.3 -4 deg/m, T = 1.40 m."""
    eps = 0.70 * (-4.0)                        # deg per rad of roll
    assert math.radians(eps) * 1 == pytest.approx(-0.0489, abs=1e-4)


# ----------------------------------------------------------------------------------------------- anti

def test_anti_percentages_textbook():
    # Milliken P10.6: 50 % anti-dive, 80 % front braking, l = 100 in, h = 15 in, outboard brakes
    cfg = AntiConfig(cg_height_mm=15.0, wheelbase_mm=100.0, brake_front_fraction=0.8, drive_front_fraction=0.0)
    t = math.tan(math.radians(5.356))
    a = anti_outputs("front", np.array([t, 0.0, 1.0]), np.array([0.0, 0.0, 1.0]), cfg)
    assert a.braking_pct == pytest.approx(50.0, abs=0.01) and a.braking_point == "contact"
    assert a.driving_point == "none" and math.isnan(a.driving_pct)
    # Gillespie Ch 7 Ex 1: solid-axle RWD 100 % anti-squat at e/d = h/L = 20.5/108.5
    cfg = AntiConfig(cg_height_mm=20.5, wheelbase_mm=108.5, brake_front_fraction=None, drive_front_fraction=0.0,
                     drive={"front": "none", "rear": "solid_axle"})
    a = anti_outputs("rear", np.array([-20.5 / 108.5, 0.0, 1.0]), np.array([0.0, 0.0, 1.0]), cfg)
    assert a.driving_pct == pytest.approx(100.0) and math.isnan(a.braking_pct)
    # inboard drive uses the wheel-centre line (Gillespie eq 7-19)
    cfg = AntiConfig(cg_height_mm=20.5, wheelbase_mm=108.5, drive_front_fraction=0.0,
                     drive={"front": "none", "rear": "inboard"})
    a = anti_outputs("rear", np.array([0.0, 0.0, 1.0]), np.array([-20.5 / 108.5, 0.0, 1.0]), cfg)
    assert a.driving_point == "centre" and a.driving_pct == pytest.approx(100.0)
    with pytest.raises(ValueError):
        anti_outputs("rear", np.ones(3), np.ones(3), AntiConfig(1.0, 1.0, drive={"rear": "magic", "front": "none"}))


def test_anti_dive_blundell(bl_design):
    tw, w = bl_design.twist(), bl_design.wheel()
    cfg = AntiConfig(cg_height_mm=500.0, wheelbase_mm=2700.0, brake_front_fraction=0.6)
    a = anti_outputs("front", tw.velocity_at(w.contact_point), tw.v_ref, cfg)
    assert a.tan_theta_contact == pytest.approx(0.049456, abs=1e-6)
    assert a.braking_pct == pytest.approx(100 * 0.6 * 0.049456 * 2700 / 500, rel=1e-5)


# ------------------------------------------------------------------------------------------ motion ratio

def test_motion_ratio_blundell_and_rising_rate(bl, bl_design):
    mo = motion_outputs(bl, bl_design.q, bl_design.bump(), bl_design.qdd)
    assert mo.motion_ratio == pytest.approx(1988.909 / 3366.0, rel=2e-4)     # s05 virtual-work value 0.591
    assert mo.motion_ratio_sq == pytest.approx(mo.motion_ratio ** 2)
    for z in (-20.0, 0.0, 35.0):
        p0, pp, pm = (solve_pose(bl, wheel_centre_z=z + d) for d in (0.0, 0.05, -0.05))
        mr = [motion_outputs(bl, p.q, p.bump(), p.qdd).motion_ratio for p in (pp, pm)]
        assert motion_outputs(bl, p0.q, p0.bump(), p0.qdd).dmr_dz_per_mm == pytest.approx((mr[0] - mr[1]) / 0.1,
                                                                                         rel=1e-6)


def test_motion_ratio_driver_independent(strut):
    """MR and dMR/dz per wheel-centre bump do not depend on the driver (chain rule through z_W(s))."""
    m, res = strut
    bl = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
    pt = res.at(-50.0)
    fac_qdd = None
    from suspkin.model.corner import driver_param
    from suspkin.solver.velocity import acceleration
    dp = {driver_param("damper_length"): 1.0}
    qdd = acceleration(m.system, pt.q, pt.qd, pt.params, dp)
    a = motion_outputs(m, pt.q, pt.qd, qdd)
    zw = wheel_outputs(m, pt.q).bump_wc_mm
    b_pose = solve_pose(bl, wheel_centre_z=zw)
    b = motion_outputs(bl, b_pose.q, b_pose.bump(), b_pose.qdd)
    assert a.motion_ratio == pytest.approx(b.motion_ratio, rel=1e-9)
    assert a.dmr_dz_per_mm == pytest.approx(b.dmr_dz_per_mm, rel=1e-7)
    del fac_qdd


def test_wheel_rate_dixon_table_14_14_1():
    assert wheel_rate(128.0, 0.5, 0.002, 8000.0) == pytest.approx(48.0)
    assert wheel_rate(31.96, 1 / 1.43) == pytest.approx(15.629, abs=1e-3)       # Blundell Case study 4


# ------------------------------------------------------------------------------------------- steering

def test_ackermann_definition():
    L, T = 1550.0, 1200.0
    di = math.radians(20.0)
    do = ideal_outer_angle(di, T, L)
    assert 1 / math.tan(do) - 1 / math.tan(di) == pytest.approx(T / L)
    assert ackermann_percent(di, do, T, L) == pytest.approx(100.0)
    assert ackermann_percent(di, di, T, L) == pytest.approx(0.0)
    assert ackermann_percent(-do, -di, T, L) == pytest.approx(100.0)            # right turn: right wheel inner
    assert math.isnan(ackermann_percent(math.radians(0.5), 0.0, T, L))
    # Dixon s5.2 check of the cot law radii
    dk, Lw = math.radians(35.0), 2800.0
    assert Lw / math.tan(dk) == pytest.approx(3998.8, abs=1.0) and Lw / math.sin(dk) == pytest.approx(4881.7, abs=1)


def test_ackermann_inner_wheel_is_the_turn_side_not_the_larger_angle():
    """Review regression (s04): the inner wheel is the one on the inside of the turn (left in a left turn,
    sign of the mean steer), so an outer wheel that steers more than the inner one (anti-Ackermann) must give
    a negative percentage, not be relabelled as the inner wheel."""
    L, T = 1550.0, 1200.0
    di = math.radians(20.0)
    do = ideal_outer_angle(di, T, L)
    anti = 100.0 * (do - di) / (do - ideal_outer_angle(do, T, L))                # inner = do, outer = di
    assert anti < 0.0
    assert ackermann_percent(do, di, T, L) == pytest.approx(anti)                # left turn, outer steers more
    assert ackermann_percent(-di, -do, T, L) == pytest.approx(anti)              # right turn, outer (left) more
    assert ackermann_percent(-do, -di, T, L) == pytest.approx(100.0)
    assert ackermann_percent(math.radians(10.0), math.radians(12.0), T, L) < 0.0


def _yaw_deg(model, pose, side):
    """Wheel yaw from the solved points alone (s01 vehicle frame, positive to the left): the angle of the
    axle line WC - SP from straight ahead. Independent of the s02 toe formula and of steer_state."""
    X = model.system.state(pose.q)
    d = X.pt("WC") - X.pt("SP")
    if side == "right":
        d = np.array([d[0], -d[1], d[2]])              # the right corner is solved in the left template
    sg = 1.0 if side == "left" else -1.0
    return math.degrees(math.atan2(-sg * d[0], sg * d[1]))


def test_steer_state_symmetry_ratio_and_differences(bl_rack):
    s0 = steer_state(bl_rack, 0.0, wheelbase=2700.0, c_factor=42.6)
    assert s0.delta_left_deg == pytest.approx(0.0, abs=1e-12) and math.isnan(s0.ackermann_pct)
    doc = load_yaml(BLUNDELL_YAML)
    doc["corners"][0]["topology"]["steering"] = {"type": "rack", "axis": [0, 1, 0]}
    _, hl, hr = mirrored_pair(doc)
    drv = ("damper_length", "rack_travel")
    mL, mR = build_corner(hl, drivers=drv), build_corner(hr, drivers=drv)
    for rack in (8.0, -8.0):
        s = steer_state(bl_rack, rack, wheelbase=2700.0, c_factor=42.6)
        # Review fix: the right wheel comes from the mirrored right corner built as its own model, and
        # both angles from the solved points, so a wrong mirror or sign in steer_state would fail here.
        pl, pr = solve_pose(mL, rack_travel=rack), solve_pose(mR, rack_travel=rack)
        pr_minus = solve_pose(mR, rack_travel=-rack)
        assert pl.ok and pr.ok and pr_minus.ok
        assert s.delta_left_deg == pytest.approx(_yaw_deg(mL, pl, "left"), abs=1e-10)
        assert s.delta_right_deg == pytest.approx(_yaw_deg(mR, pr, "right"), abs=1e-10)
        # mirror symmetry, left against right: delta_L(+r) = -delta_R(-r)
        assert _yaw_deg(mL, pl, "left") == pytest.approx(-_yaw_deg(mR, pr_minus, "right"), abs=1e-10)
        assert abs(s.delta_left_deg - s.delta_right_deg) > 0.01      # not trivially equal (Ackermann)
        sp, sm = (steer_state(bl_rack, rack + d, wheelbase=2700.0, c_factor=42.6) for d in (0.01, -0.01))
        assert s.ddelta_left_per_mm == pytest.approx((sp.delta_left_deg - sm.delta_left_deg) / 0.02, rel=1e-6)
        assert s.ddelta_right_per_mm == pytest.approx((sp.delta_right_deg - sm.delta_right_deg) / 0.02, rel=1e-6)
        dm = (sp.delta_mean_deg - sm.delta_mean_deg) / 0.02
        assert s.steering_ratio == pytest.approx((360.0 / 42.6) / dm, rel=1e-6)
        assert math.isfinite(s.ackermann_pct)
    # s02: J moved +10 mm in y steers the left wheel to delta = -4.0874 deg (toe-in)
    assert steer_state(bl_rack, 10.0).delta_left_deg == pytest.approx(-4.0874, abs=1e-4)


def test_velocity_helper_unchanged(bl):
    """Pose derivatives equal the solver's velocity function (no second implementation)."""
    p = solve_pose(bl, wheel_centre_z=12.0)
    from suspkin.model.corner import driver_param
    qd = velocity(bl.system, p.q, p.p, {driver_param("wheel_centre_z"): 1.0})
    assert np.abs(qd - p.bump()).max() < 1e-14


def test_tc_dix_02_steer_camber_exact(part1_cases):
    """TC-DIX-02: camber of a left wheel steered to delta = 30 deg (the steer of the rotated axis, as the case
    defines it) about a fixed axis with 1 deg caster or 1 deg KPI, by the s02 formulas on the rotated outward
    spin axis (exact; Dixon's 5.11.2-4 are not used)."""
    from scipy.optimize import brentq

    from suspkin.outputs.wheel import camber, toe_left
    case = part1_cases["TC-DIX-02"]

    def rot0(v, k, a):
        k = k / np.linalg.norm(k)
        return v * math.cos(a) + np.cross(k, v) * math.sin(a) + k * (k @ v) * (1 - math.cos(a))

    def rot(v, k, delta):                      # rotation angle that gives steer delta = -toe_L = delta
        ang = brentq(lambda t: -toe_left(rot0(v, k, t)) - delta, -1.5, 1.5, xtol=1e-15)
        return rot0(v, k, ang)
    a0 = np.array([0.0, 1.0, 0.0])
    d = math.radians(case["inputs"]["steer_deg"])
    one = math.radians(1.0)
    cas = np.array([-math.sin(one), 0.0, math.cos(one)])
    kpi = np.array([0.0, -math.sin(one), math.cos(one)])
    exp = case["expected"]
    tol = case["tolerance"]["default"]["abs"]
    assert math.degrees(camber(rot(a0, cas, d))) == pytest.approx(exp["caster_camber_change_deg_exact"], abs=tol)
    assert math.degrees(camber(rot(a0, cas, -d))) == pytest.approx(exp["caster_camber_change_deg_rightsteer_exact"],
                                                                    abs=tol)
    assert math.degrees(camber(rot(a0, kpi, d))) == pytest.approx(exp["kpi_camber_change_deg_exact"], abs=tol)
    assert math.degrees(camber(rot(a0, kpi, -d))) == pytest.approx(exp["kpi_camber_change_deg_rightsteer_exact"],
                                                                   abs=tol)


# ------------------------------------------------------------------------------------------- review regressions

def test_failed_pose_wheel_outputs_are_not_labelled_ok(bl):
    """Review regression (s12 rule 3, "never return a stale point as if solved"): a pose that could not be
    assembled must not hand out wheel outputs with status OK computed from its unsolved coordinates."""
    pose = solve_pose(bl, wheel_centre_z=1000.0)
    assert not pose.ok
    assert pose.wheel().status is pose.status
    nan_pose = solve_pose(bl, wheel_centre_z=float("nan"))
    assert not nan_pose.ok and nan_pose.wheel().status is not Status.OK



def test_failed_pose_twist_is_a_status_not_a_key_error(bl):
    """Review finding (pose.py:63): twist() on a failed pose raised KeyError (no derivatives)."""
    pose = solve_pose(bl, wheel_centre_z=1000.0)
    tw = pose.twist()
    assert not pose.ok and tw.status is pose.status
    assert np.isnan(tw.omega).all() and np.isnan(tw.v_ref).all()
    assert solve_pose(bl, wheel_centre_z=0.0).twist().status is Status.OK


def test_wheel_outputs_flag_non_finite_coordinates(bl):
    """Review regression (NaN propagation): NaN coordinates give NaN outputs, so the status must say so."""
    q = bl.q0.copy()
    q[0] = math.nan
    assert wheel_outputs(bl, q).status is Status.INPUT_OUT_OF_RANGE
    assert wheel_outputs(bl, bl.q0).status is Status.OK


def test_non_finite_travel_is_an_input_status(bl):
    """Review regression (s12 status codes): a NaN or inf driver target is bad input (Dixon IE 1), not a
    singular Jacobian, and the solver must say so without iterating."""
    for v in (math.nan, math.inf):
        assert solve_pose(bl, wheel_centre_z=v).status is Status.INPUT_OUT_OF_RANGE
        assert bl.solve(wheel_centre_z=v).status is Status.INPUT_OUT_OF_RANGE
