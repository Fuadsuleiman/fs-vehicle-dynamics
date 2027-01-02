"""Full-vehicle kinematics (suspkin.vehicle): ground-contact driver, zero motion, heave, roll, Gerrard and Dixon
roll centres, Blundell App. A, mirror symmetry, pitch centre and anti, Ackermann, grids and placards.

Every reference value comes from the theory test YAMLs (part1/part2), the PDF-check notes or an independent
derivation written in the test; none is taken from code output.
"""
from reportcmp import assert_same_report
import math
import os

import numpy as np
import pytest

from conftest import DATA, PUSHROD_YAML, REF, ROOT, load_yaml
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.axle import roll_state
from suspkin.outputs.instant import AntiConfig
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.steering import ackermann_percent, steer_state
from suspkin.outputs.wheel import wheel_outputs
from suspkin.solver.velocity import factorise
from suspkin.status import Status
from suspkin.vehicle import (LinearTyre, VehicleMotion, axle_outputs, build_vehicle, corner_outputs,
                             motion_sweep, pose_channels, roll_centre_migration, solve_motion, vehicle_outputs)
from suspkin.vehicle import closedform as cf
from suspkin.vehicle.outputs import _contact_kin

F_YAML = os.path.join(ROOT, "data", "ulm019_front.yaml")
R_YAML = os.path.join(ROOT, "data", "ulm019_rear.yaml")
GER = os.path.join(DATA, "gerrard_matched_corner.yaml")
APPA = (os.path.join(DATA, "blundell_appA_front.yaml"), os.path.join(DATA, "blundell_appA_rear.yaml"))


@pytest.fixture(scope="module")
def ulm():
    return build_vehicle(F_YAML, R_YAML)


@pytest.fixture(scope="module")
def ulm_level():
    """ULM019 with the design ground normal kept at the body e_z (no 0.0093° CAD pitch): exact comparisons."""
    return build_vehicle(F_YAML, R_YAML, ground_fit=False)


@pytest.fixture(scope="module")
def ulm_design(ulm):
    return solve_motion(ulm, VehicleMotion())


@pytest.fixture(scope="module")
def gerrard():
    return build_vehicle(GER, GER, offsets={"rear": (-2000.0, 0.0, 0.0)})


# ------------------------------------------------------------------------------------ contact driver (s06)

def test_ground_contact_driver_s06_values():
    """s06 driver table: on the illustrative corner at +20 mm wheel travel dz_WC/dz_contact = 0.999158 (R 230);
    the row and γ (including the mixed q-p terms of a tilted ground) agree with central differences."""
    hf = load_hardpoints(PUSHROD_YAML)
    hp = next(iter(hf.corners.values()))
    m = build_corner(hp, ("ground_contact", "rack_travel"))
    pw = solve_pose(build_corner(hp), wheel_centre_z=20.0)
    S = m.system
    con = next(c for c in S.constraints if type(c).__name__ == "GroundContact")
    p = {**m.p0, "drv:ground_contact": con.contact_height(S.state(pw.q), m.p0)}
    assert abs(S.residual(pw.q, p)).max() < 1e-9
    fac = factorise(S, pw.q, p)
    qd = fac.solve(S.nu(pw.q, p, {"drv:ground_contact": 1.0}))
    assert qd[S.index("WC")][2] == pytest.approx(0.999158, abs=5e-7)
    h = 1e-5
    row = S.m - 2
    J = S.jacobian(pw.q, p)
    for k in range(S.n):
        e = np.zeros(S.n)
        e[k] = h
        fd = (S.residual(pw.q + e, p)[row] - S.residual(pw.q - e, p)[row]) / (2 * h)
        assert J[row, k] == pytest.approx(fd, abs=1e-8)
    dp = {"gnd:ny": 1e-3, "gnd:nx": -4e-4, "drv:ground_contact": 0.3, "gnd:R": 0.1}
    q2 = fac.solve(S.nu(pw.q, p, dp))
    g = S.gamma(pw.q, q2, p, dp)[row]

    def phi(t):
        return S.residual(pw.q + t * q2, {k: v + t * dp.get(k, 0.0) for k, v in p.items()})[row]
    hh = 0.03
    assert g == pytest.approx(-(phi(hh) - 2 * phi(0.0) + phi(-hh)) / hh ** 2, rel=1e-6)


# ------------------------------------------------------------------------------------ design, heave, roll

def test_zero_motion_is_the_static_design(ulm, ulm_design):
    """Zero motion reproduces every corner's design configuration and its body-frame design outputs."""
    assert ulm_design.ok
    for k, sol in ulm_design.corners.items():
        m = ulm.corners[k].model
        assert np.abs(sol.q - m.q0).max() < 1e-9
        w = wheel_outputs(m, m.q0)
        c = corner_outputs(ulm_design, k, gradients=False)
        assert c["camber_deg"] == pytest.approx(w.camber_deg, abs=1e-12)
        assert c["toe_deg"] == pytest.approx(w.toe_deg, abs=1e-12)
        assert abs(c["bump_wc_mm"]) < 1e-9 and abs(c["tyre_deflection_mm"]) < 1e-9
    s = ulm.summary()
    # independent: the rear file's origin is the rear tyre bottom R03, Y = -17.05 against F03's -17.3 (Setup),
    # and the disc contact points sit 2.86e-4 (front) and 5.11e-4 mm (rear) above their tyre bottoms (D30)
    assert s["offsets_mm"]["rear"] == pytest.approx([0.0, 0.0, 0.25], abs=1e-12)
    rise = 0.25 + 5.11e-4 - 2.86e-4
    assert s["design_ground_pitch_deg"] == pytest.approx(-math.degrees(math.atan2(rise, s["wheelbase_mm"])),
                                                         abs=5e-8)


def test_pure_symmetric_heave_reproduces_the_single_corner_sweep(ulm):
    """A pure heave of the body reproduces the single-corner suspkin.sweep at the same wheel-centre travel."""
    from suspkin import sweep
    vp = solve_motion(ulm, VehicleMotion(heave_mm=-15.0))
    assert vp.ok
    for k, f in (("FL", F_YAML), ("RL", R_YAML)):
        c = corner_outputs(vp, k, gradients=False)
        z = c["bump_wc_mm"]
        assert 14.0 < z < 16.0                    # body down 15 mm: about 15 mm of bump
        t = sweep(f, bump=(z, z, 1.0), steer=None)
        i = int(np.flatnonzero(np.isclose(t["bump_mm"], z))[0])
        for ch in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm",
                   "half_track_change_mm", "wheel_recession_mm", "motion_ratio", "damper_length_mm"):
            assert c[ch] == pytest.approx(t[ch][i], abs=1e-8), ch
    # left and right are identical in heave (symmetric car)
    a, b = corner_outputs(vp, "FL", False), corner_outputs(vp, "FR", False)
    assert a["camber_deg"] == pytest.approx(b["camber_deg"], abs=1e-10)
    assert a["steer_deg"] == pytest.approx(-b["steer_deg"], abs=1e-10)


def test_body_gradients_equal_the_exact_rates(ulm):
    """The tangent-difference gradients equal the closed-form s02 rates of the exact velocity solution."""
    vp = solve_motion(ulm, VehicleMotion(roll_deg=1.5, rack_mm=4.0))
    sol = vp.corners["FL"]
    m = ulm.corners["FL"].model
    c = corner_outputs(vp, "FL")
    for v in ("roll", "heave", "rack"):
        r = wheel_outputs(m, sol.q, sol.qd_motion[v]).rates
        assert c[f"camber_deg_per_{v}"] == pytest.approx(r["camber_per_mm"], rel=1e-7, abs=1e-10)
        assert c[f"toe_deg_per_{v}"] == pytest.approx(r["toe_per_mm"], rel=1e-7, abs=1e-10)


def test_small_roll_matches_the_phase_1b_axle_roll_function(ulm, ulm_level):
    """At design the vehicle's roll camber and roll steer per suspension roll φ_S equal phase 1b roll_state
    (level design ground; with the fitted 0.0093° CAD pitch the KRC moves by 2e-3 mm)."""
    vp = solve_motion(ulm_level, VehicleMotion())
    assert axle_outputs(solve_motion(ulm, VehicleMotion()), "front")["krc_z_mm"] == pytest.approx(
        axle_outputs(vp, "front")["krc_z_mm"], abs=5e-3)
    for axle, f in (("front", F_YAML), ("rear", R_YAML)):
        hf = load_hardpoints(f)
        rs = roll_state(build_corner(next(c for c in hf.corners.values() if c.side == "left")), 0.0)
        a = axle_outputs(vp, axle)
        assert a["roll_steer_suspension_deg_per_deg"] == pytest.approx(rs.roll_steer, abs=2e-8)
        assert a["roll_camber_suspension_left_deg_per_deg"] == pytest.approx(rs.roll_camber_left, abs=2e-8)
        assert a["roll_camber_suspension_right_deg_per_deg"] == pytest.approx(rs.roll_camber_right, abs=2e-8)
        assert a["krc_z_mm"] - (0.25 if axle == "rear" else 0.0) == pytest.approx(rs.krc.z, abs=1e-9)
        # ground camber: s02 relation dγ_g/dφ = dγ/dφ ∓ 1 per vehicle roll (rigid tyres, small toe)
        assert a["roll_camber_ground_left_deg_per_deg"] == pytest.approx(a["roll_camber_left_deg_per_deg"] - 1,
                                                                         abs=2e-3)
        assert a["roll_camber_ground_right_deg_per_deg"] == pytest.approx(
            a["roll_camber_right_deg_per_deg"] + 1, abs=2e-3)


def _e0_e1(path):
    """Swing-arm slope ε0 = v_y/v_z at the disc point and ε1 = dε/dz_P (central difference over ±0.5 mm of
    contact bump), single corner (s02 ε_BScd,Y; Dixon's linear scrub-rate model)."""
    hf = load_hardpoints(path)
    m = build_corner(next(c for c in hf.corners.values() if c.side == "left"))

    def eps(z):
        w = solve_pose(m, wheel_centre_z=z).wheel()
        return w.rates["contact_point_velocity_y"] / w.rates["contact_point_velocity_z"], w.contact_point[2]
    e0, _ = eps(0.0)
    (ep, zp), (em, zm) = eps(0.5), eps(-0.5)
    return e0, (ep - em) / (zp - zm)


@pytest.mark.parametrize("which", ["ulm", "gerrard"])
def test_rolled_krc_matches_dixon(which, ulm, gerrard):
    """KRC of the rolled car against Dixon §8.8–8.9 (s03).

    (1) Exact: Dixon's double-bump intersection (eqs 8.8.2–8.8.3) with each side's own contact height, slope
    and the contact track, shifted to the contact mid-point, is the tool's homogeneous intersection.
    (2) Migration: dB/dφ at design equals Dixon's ε_B1,Roll = −½T(1 + ½Tε1)/ε0 plus the first-order contact
    scrub −½Tε0 that Dixon's constant-track model leaves out (independent derivation: both contact points move
    laterally by ε0 per unit bump, −ε0·½Tφ each in roll)."""
    vm, path = (ulm, F_YAML) if which == "ulm" else (gerrard, GER)
    for phi in (1.0, 3.0):
        vp = solve_motion(vm, VehicleMotion(roll_deg=phi))
        a = axle_outputs(vp, "front")
        PL, vL, _, _ = _contact_kin(vm, vp.corners["FL"])
        PR, vR, _, _ = _contact_kin(vm, vp.corners["FR"])
        T, ym = PL[1] - PR[1], 0.5 * (PL[1] + PR[1])
        B, H = cf.dixon_double_bump(T, PL[2], PR[2], vL[1] / vL[2], -vR[1] / vR[2])
        assert a["krc_y_mm"] == pytest.approx(ym + B, abs=1e-9)
        assert a["krc_z_mm"] == pytest.approx(H, abs=1e-9)
    e0, e1 = _e0_e1(path)
    T0 = vm.track_mm("front")
    dix = cf.dixon_roll_coefficients(T0, e0, e1)
    mig = roll_centre_migration(vm, VehicleMotion(), "front", 0.02)
    model = mig["krc_y_per_roll"] * 180 / math.pi                          # mm per rad of vehicle roll
    assert model == pytest.approx(dix["eps_B1_Roll"] - 0.5 * T0 * e0, rel=2e-3)
    assert axle_outputs(solve_motion(vm, VehicleMotion()), "front")["krc_z_mm"] == pytest.approx(dix["H0"], rel=1e-4)


def test_dixon_closed_forms_reproduce_tc_dix_05(part1_cases):
    """The closed-form oracles reproduce TC-DIX-05 (part1.yaml, corrected values)."""
    c = part1_cases["TC-DIX-05"]
    for ex in ("ex1", "ex2"):
        i, e = c["inputs"][ex], c["expected"][ex]
        d = cf.dixon_roll_coefficients(i["T"], i["eps_BScd0"], i["eps_BScd1"])
        assert d["H0"] == pytest.approx(e["H0"], abs=1e-4)
        assert d["eps_B1_Roll"] == pytest.approx(e["eps_B1_Roll"], rel=1e-3)
        assert d["eps_H2_Roll"] == pytest.approx(e["eps_H2_Roll"], rel=1e-4)
        if "c_P" in e:
            assert d["c_P"] == pytest.approx(e["c_P"], rel=1e-4)
    i = c["inputs"]["ex2"]
    assert cf.dixon_single_bump_lateral(i["T"], i["eps_BScd0"], i["eps_BScd0"], i["eps_BScd1"]) == pytest.approx(
        c["expected"]["ex2"]["eps_B1_SB"], abs=1e-3)
    # s03 correction 2 test value: −7.350
    assert 0.5 * 1.46 * cf.dixon_asymmetric_roll_lateral(1.46, 0.08, 0.05, -0.9, -0.6) / (0.5 * 1.46) == \
        pytest.approx(-7.350, abs=1e-3)


def test_gerrard_crc_eqs_10_11_on_the_matched_model(gerrard, part2_cases):
    """Gerrard (1999) eqs 10–11 hold on the matched model (T 1500, RCH 150, RCM 0.5): (1) the MBS form from
    the per-side IRCH, contact height and contact y equals the homogeneous KRC to round-off; (2) the corner's
    RCM = d(IRCH)/d(bump) is the matched 0.5 and the CRC lateral position follows eq 8 to first order; (3) the
    closed forms reproduce TC-GER-02 (part2.yaml)."""
    for phi in (0.5, 2.0, 4.0):
        vp = solve_motion(gerrard, VehicleMotion(roll_deg=phi))
        a = axle_outputs(vp, "front")
        assert a["crc_y_mm"] == pytest.approx(a["krc_y_mm"], abs=1e-9)
        assert a["crc_z_mm"] == pytest.approx(a["krc_z_mm"], abs=1e-9)
        PL, _, _, _ = _contact_kin(gerrard, vp.corners["FL"])
        PR, _, _, _ = _contact_kin(gerrard, vp.corners["FR"])
        y, z = cf.gerrard_crc_mbs(a["irc_left_z_mm"], a["irc_right_z_mm"], PL[2], PR[2], PL[1], PR[1])
        assert (y, z) == pytest.approx((a["krc_y_mm"], a["krc_z_mm"]), abs=1e-9)
    # RCM = d(IRCH)/d(b) of the single corner (Gerrard's definition): heave both wheels ±0.5 mm of contact bump
    from suspkin.outputs.axle import heave_roll_centre
    hf = load_hardpoints(GER)
    m = build_corner(next(c for c in hf.corners.values() if c.side == "left"))
    hp_, hm_ = heave_roll_centre(m, 0.5), heave_roll_centre(m, -0.5)
    zp = solve_pose(m, wheel_centre_z=0.5).wheel().contact_point[2]
    zm = solve_pose(m, wheel_centre_z=-0.5).wheel().contact_point[2]
    rcm = (hp_.krc.irc_left_z - hm_.krc.irc_left_z) / (zp - zm)
    assert rcm == pytest.approx(0.5, abs=1e-3)
    vp = solve_motion(gerrard, VehicleMotion(roll_deg=1.0))
    y8, _ = cf.gerrard_crc_pure_roll(1500.0, 150.0, rcm, math.radians(1.0))
    assert axle_outputs(vp, "front")["crc_y_mm"] == pytest.approx(y8, rel=1e-2)
    c = part2_cases["TC-GER-02"]
    i, e = c["inputs"], c["expected"]
    Y, Z = cf.gerrard_crc_pure_roll(i["T"], i["RCH"], i["RCM"], math.radians(i["roll_deg"]))
    assert Y == pytest.approx(e["pure_roll_y_crc"], abs=c["tolerance"]["default"]["abs"])
    assert Z == pytest.approx(e["pure_roll_z_crc"], abs=c["tolerance"]["default"]["abs"])
    bl, br = i["eq10_eq11_check"]["b_L"], i["eq10_eq11_check"]["b_R"]
    T, RCH, RCM = i["T"], i["RCH"], i["RCM"]
    # the case's frame has y to the right: ISO Y = −y. Eq 6 (ISO) and eq 10 with IRCH = RCH + RCM b at ±T/2
    y6, z6 = cf.gerrard_crc_rcm(T, RCH, RCM, bl, br)
    y10, z10 = cf.gerrard_crc_mbs(RCH + RCM * bl, RCH + RCM * br, bl, br, T / 2, -T / 2)
    assert -y6 == pytest.approx(e["eq10_equals_eq6_y_crc"], abs=1e-9)
    assert (y10, z10) == pytest.approx((y6, z6), abs=1e-12)


def test_blundell_appendix_a_vehicle_and_roll_centre_regression():
    """Blundell App. A swing-arm full vehicle: wheelbase and tracks from the geometry (notes B.8), FVIC at the
    Table A.16 swing-arm pivots, and the TC-BLU-08 roll-centre regression: the ground level that makes the
    model's kinematic RC equal Table A.17 is −153.6 (front) and −152.3 mm (rear), and the RC heights above
    it are 181.0 / 199.7 mm."""
    ref = load_yaml(os.path.join(REF, "blundell_appA.yaml"))
    e = ref["expected"]
    vm = build_vehicle(*APPA)
    tol = e["derived_tolerance"]
    assert vm.wheelbase_mm == pytest.approx(e["wheelbase_mm"], abs=tol)
    assert vm.track_mm("front") == pytest.approx(e["track_front_mm"], abs=tol)
    assert vm.track_mm("rear") == pytest.approx(e["track_rear_mm"], abs=tol)
    vp = solve_motion(vm, VehicleMotion())
    assert vp.ok
    for axle, nm, key, rc_key, g_key, h_key in (
            ("front", "FR", "front_right", "front_rc", "implied_ground_z_front", "rc_height_above_implied_ground_front"),
            ("rear", "RR", "rear_right", "rear_rc", "implied_ground_z_rear", "rc_height_above_implied_ground_rear")):
        from suspkin.outputs.instant import fvic
        P, vP, om, _ = _contact_kin(vm, vp.corners[nm])
        ic = fvic(P, vP, om)
        piv = ref["swing_arm_model"][key]["pivot"]               # book frame: y = −Y_B, z = Z_B + 153
        assert ic.point[0] == pytest.approx(-piv[1], abs=1e-9)
        assert ic.point[1] == pytest.approx(piv[2] + 153.0, abs=1e-9)
        a = axle_outputs(vp, axle)
        z_model = a["krc_z_mm"]                                   # height above the assumed ground −153
        # regression: the RC height scales with (IC height − ground), RC_book = g + t (IC_book − g)
        t = z_model / (ic.point[1])
        rc_book = ref["roll_stiffness_model"][rc_key][2]
        g = (rc_book - t * piv[2]) / (1.0 - t)
        assert g == pytest.approx(e[g_key], abs=e["implied_ground_tolerance"])
        assert rc_book - g == pytest.approx(e[h_key], abs=e["implied_ground_tolerance"])
        # independent line intersection at the assumed ground: contact (y_c, 0), IC (−Y_IC, Z_IC + 153)
        yc = ref["swing_arm_model"][key]["wheel_centre"][1]
        assert z_model == pytest.approx((piv[2] + 153.0) * yc / (yc - piv[1]), abs=1e-9)


def test_mirror_symmetry_roll_left_equals_minus_roll_right(ulm):
    """+roll on the left corner matches −roll on the right (physical signs kept; yaw-sense steer flips)."""
    vp, vm_ = solve_motion(ulm, VehicleMotion(roll_deg=2.0)), solve_motion(ulm, VehicleMotion(roll_deg=-2.0))
    for L, R in (("FL", "FR"), ("RL", "RR")):
        a, b = corner_outputs(vp, L), corner_outputs(vm_, R)
        for k in ("camber_deg", "ground_camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm",
                  "trail_mm", "bump_wc_mm", "half_track_change_mm", "motion_ratio"):
            assert a[k] == pytest.approx(b[k], abs=1e-9), k
        assert a["steer_deg"] == pytest.approx(-b["steer_deg"], abs=1e-9)
        assert a["wc_y_mm"] == pytest.approx(-b["wc_y_mm"], abs=1e-9)
        assert a["camber_deg_per_roll"] == pytest.approx(-b["camber_deg_per_roll"], abs=1e-7)   # odd in roll
    for axle in ("front", "rear"):
        p, m = axle_outputs(vp, axle), axle_outputs(vm_, axle)
        assert p["krc_y_mm"] == pytest.approx(-m["krc_y_mm"], abs=1e-8)
        assert p["krc_z_mm"] == pytest.approx(m["krc_z_mm"], abs=1e-8)
        assert p["roll_steer_deg_per_deg"] == pytest.approx(m["roll_steer_deg_per_deg"], abs=1e-7)


def test_pitch_centre_and_anti_agree_with_the_corner_outputs(ulm_level):
    """Anti % of the vehicle axles equal the phase-1b sweep's anti columns, and the pitch centre is the
    intersection of the side-view lines rebuilt independently from those anti percentages (s03: tan θ_g =
    anti_full / (100 L/H), front line rising rearward from its contact point, rear line rising forward)."""
    from suspkin import sweep
    ulm = ulm_level
    ulm_design = solve_motion(ulm, VehicleMotion())
    H = ulm.vehicle_data["cg_height_mm"]["value"]
    anti = AntiConfig(cg_height_mm=H, wheelbase_mm=ulm.wheelbase_mm)
    fa, ra = axle_outputs(ulm_design, "front", anti), axle_outputs(ulm_design, "rear", anti)
    tf = sweep(F_YAML, bump=None, anti=anti)
    tr = sweep(R_YAML, bump=None, anti=anti)
    assert fa["anti_braking_full_share_pct"] == pytest.approx(tf["anti_braking_full_share_pct"][0], abs=1e-9)
    assert ra["anti_driving_full_share_pct"] == pytest.approx(tr["anti_driving_full_share_pct"][0], abs=1e-9)
    assert ra["anti_braking_full_share_pct"] == pytest.approx(tr["anti_braking_full_share_pct"][0], abs=1e-9)
    k = 100.0 * ulm.wheelbase_mm / H
    tan_f = tf["anti_braking_full_share_pct"][0] / k          # contact-point line (outboard brakes)
    tan_r = tr["anti_braking_full_share_pct"][0] / k
    Pf, Pr = ulm.design_contact("FL"), ulm.design_contact("RL")
    # front line: z = zf + tan_f (xf − x); rear line: z = zr + tan_r (x − xr)
    x = (Pf[2] - Pr[2] + tan_f * Pf[0] + tan_r * Pr[0]) / (tan_f + tan_r)
    z = Pf[2] + tan_f * (Pf[0] - x)
    v = vehicle_outputs(ulm_design)
    assert v["pitch_centre_left_x_mm"] == pytest.approx(x, abs=1e-6)
    assert v["pitch_centre_left_z_mm"] == pytest.approx(z, abs=1e-6)
    assert v["pitch_centre_right_x_mm"] == pytest.approx(x, abs=1e-6)


def test_full_axle_ackermann_equals_phase_1b_at_zero_roll(ulm_level):
    """At zero roll the full-axle Ackermann equals the phase-1b steer_state on the same solved poses, and
    differs from the wheel-centre-held phase-1b value only by the steer jacking of the free corners."""
    ulm = ulm_level
    L = ulm.wheelbase_mm
    for rack in (10.0, -10.0, 20.0):
        vp = solve_motion(ulm, VehicleMotion(rack_mm=rack))
        a = axle_outputs(vp, "front")
        st = steer_state(ulm.corners["FL"].model, rack, 0.0, L, ulm.c_factor,
                         poses=(vp.corners["FL"].pose, vp.corners["FR"].pose))
        assert a["ackermann_pct"] == pytest.approx(st.ackermann_pct, abs=1e-4)
        # δ from straight ahead = steer_state's absolute δ minus the static steer of the wheel: δ0_L = −toe_L,
        # δ0_R = +toe_R (toe-in +, yaw-sense steer +left; s01). Review vehicle #4: this replaced a tautology.
        toe_l = corner_outputs(solve_motion(ulm, VehicleMotion()), "FL", gradients=False)["toe_deg"]
        toe_r = corner_outputs(solve_motion(ulm, VehicleMotion()), "FR", gradients=False)["toe_deg"]
        assert toe_l == pytest.approx(-0.27, abs=1e-6) and toe_r == pytest.approx(-0.27, abs=1e-6)
        assert a["delta_left_deg"] == pytest.approx(st.delta_left_deg - (-toe_l), abs=1e-9)
        assert a["delta_right_deg"] == pytest.approx(st.delta_right_deg - toe_r, abs=1e-9)
        hf = load_hardpoints(F_YAML)
        held = steer_state(build_corner(hf.corners["FL"]), rack, 0.0, L, ulm.c_factor)
        assert abs(a["ackermann_pct"] - held.ackermann_pct) < 0.5
        assert a["steering_wheel_angle_deg"] == pytest.approx(360.0 * rack / 82.0, abs=1e-12)
    # an independent cot-law check of the reported percentage from the reported angles and T
    a = axle_outputs(solve_motion(ulm, VehicleMotion(rack_mm=10.0)), "front")
    di, do = math.radians(abs(a["delta_right_deg"])), math.radians(abs(a["delta_left_deg"]))
    ideal = math.atan(1.0 / (1.0 / math.tan(di) + a["steer_axis_track_mm"] / L))
    assert a["ackermann_pct"] == pytest.approx(100 * (di - do) / (di - ideal), abs=1e-9)
    assert ackermann_percent(-do, -di, a["steer_axis_track_mm"], L) == pytest.approx(a["ackermann_pct"], abs=1e-9)


def test_multi_dimensional_grid_statuses_and_transmission_placards(ulm):
    """Roll × rack grid by continuation: every point has a status; beyond the inner tie-rod toggle (rack
    −27.9 mm, phase 1b/forces) the left front corner fails with TRAVEL_LIMIT while the rest of the grid
    solves; approaching it the transmission-angle placard is raised (D36: warning < 20°, critical < 10°)."""
    calls = []
    g = motion_sweep(ulm, {"roll": [-2.0, 0.0, 2.0], "rack": [-29.0, -26.0, 0.0, 26.0]},
                     progress=lambda i, n, s: calls.append((i, n)))
    assert calls[-1] == (12, 12)
    st = {i: p.status for i, p in g.poses.items()}
    assert st[(1, 2)] is Status.OK and st[(0, 3)] is Status.OK
    bad = g.poses[(1, 0)]
    assert bad.corners["FL"].status is Status.TRAVEL_LIMIT and bad.corners["FR"].ok and bad.corners["RL"].ok
    p26 = g.poses[(1, 1)]
    assert p26.ok and any("FL: D" in s and "TRANSMISSION" in s for s in p26.placards)
    assert not any("TRANSMISSION" in s for s in g.poses[(1, 2)].placards)


def test_linear_tyre_extension_point(ulm):
    """LinearTyre: 500 N more on FL with k_t = 88.37 N/mm (Setup sheet) gives 5.658 mm of tyre deflection and
    the FL wheel centre that much nearer the ground: a rebound of the wheel relative to the body (other corners
    unchanged)."""
    vm = build_vehicle(F_YAML, R_YAML, tyre=LinearTyre(88.37, {"FL": 500.0}))
    vp = solve_motion(vm, VehicleMotion())
    c = corner_outputs(vp, "FL", gradients=False)
    assert c["tyre_deflection_mm"] == pytest.approx(500.0 / 88.37, rel=1e-12)
    assert c["rolling_radius_mm"] == pytest.approx(vm.corners["FL"].model.loaded_radius - 500 / 88.37, abs=1e-9)
    assert c["bump_wc_mm"] == pytest.approx(-500.0 / 88.37, rel=3e-3)
    assert abs(corner_outputs(vp, "FR", gradients=False)["bump_wc_mm"]) < 1e-9


def test_asymmetric_car_and_explicit_right_corner(blundell_doc):
    """Both corners given explicitly with a 5 mm asymmetry: the vehicle builds, the ground fit keeps the
    zero-motion pose exact through per-corner levels, and the left/right outputs differ."""
    import copy
    from conftest import mirrored_pair
    doc = copy.deepcopy(blundell_doc)
    hf, _, _ = mirrored_pair(doc)
    d2 = copy.deepcopy(doc)
    d2["corners"][0].pop("symmetric_partner", None)
    right = copy.deepcopy(d2["corners"][0])
    right.update(id="FR", side="right")
    for k, v in right["points"].items():
        right["points"][k] = [v[0], -v[1], v[2]]
    right["points"]["LF"][2] += 5.0
    d2["corners"].append(right)
    vm = build_vehicle(d2, doc, offsets={"rear": (-2500.0, 0.0, 0.0)})
    vp = solve_motion(vm, VehicleMotion())
    assert vp.ok
    for k, s in vp.corners.items():
        assert np.abs(s.q - vm.corners[k].model.q0).max() < 1e-9
    vr = solve_motion(vm, VehicleMotion(roll_deg=1.0))
    a = axle_outputs(vr, "front")
    assert math.isfinite(a["krc_y_mm"])
    assert abs(corner_outputs(vr, "FL")["camber_deg_per_roll"] - corner_outputs(vr, "FR")["camber_deg_per_roll"]) > 1e-4


def test_pose_channels_and_roll_axis(ulm_design):
    """Channel names carry the corner / axle prefix; the roll axis passes through both KRCs."""
    ch = pose_channels(ulm_design)
    assert "FL.camber_deg" in ch and "front.krc_z_mm" in ch and "roll_axis_angle_deg" in ch
    vm = ulm_design.vehicle
    xf = 0.5 * (vm.design_contact("FL")[0] + vm.design_contact("FR")[0])
    xr = 0.5 * (vm.design_contact("RL")[0] + vm.design_contact("RR")[0])
    ang = math.degrees(math.atan2(ch["front.krc_z_mm"] - ch["rear.krc_z_mm"], xf - xr))
    assert ch["roll_axis_angle_deg"] == pytest.approx(ang, abs=1e-6)


def test_roll_stiffness_split_and_roll_gradient(ulm):
    """s05: K_φ = ½ k MR² T² per axle with the phase-1b motion ratios (1.066 / 0.976) and the contact track;
    the velocity form Σ k (∂x/∂φ)² from the vehicle roll solve agrees within 1 %; the roll gradient is
    W_s h₂ / (K_f + K_r − W_s h₂) with team-estimate mass and CG labelled by source."""
    import yaml
    from suspkin.vehicle.static import roll_stiffness
    doc = yaml.safe_load(open(os.path.join(ROOT, "studies", "ulm019_loads.yaml"), encoding="utf-8"))
    rs = roll_stiffness(ulm, doc.get("vehicle"))
    assert rs.motion_ratio_front == pytest.approx(1.066, abs=5e-4)
    assert rs.motion_ratio_rear == pytest.approx(0.976, abs=5e-4)
    for ax in ("front", "rear"):
        k, mr, T = getattr(rs, f"spring_rate_{ax}_N_per_mm"), getattr(rs, f"motion_ratio_{ax}"), ulm.track_mm(ax)
        assert k == pytest.approx(61.29)
        assert getattr(rs, f"k_phi_{ax}_Nmm_per_rad") == pytest.approx(0.5 * k * mr * mr * T * T, rel=1e-12)
        assert getattr(rs, f"k_phi_{ax}_velocity_Nmm_per_rad") == pytest.approx(
            getattr(rs, f"k_phi_{ax}_Nmm_per_rad"), rel=1e-2)
    Ws = rs.sprung_mass_kg * 9.81
    kk = rs.k_phi_front_Nmm_per_rad + rs.k_phi_rear_Nmm_per_rad
    assert rs.roll_gradient_deg_per_g == pytest.approx(math.degrees(Ws * rs.h2_mm / (kk - Ws * rs.h2_mm)), rel=1e-12)
    assert rs.front_share_pct == pytest.approx(100 * rs.k_phi_front_Nmm_per_rad / kk)
    assert rs.sprung_mass_kg == pytest.approx(380.0 - 4 * 19.5)
    assert rs.sources["mass_kg"] == "cases file" and "Estimate" in rs.sources["unsprung_mass_front_kg"]


def test_vehicle_from_the_workbook_equals_the_yaml_build(ulm):
    """The xlsx importer route builds the same vehicle as the committed ULM019 YAMLs."""
    from suspkin.vehicle import vehicle_from_xlsx
    xlsx = os.path.join(ROOT, "..", "Team", "Hardpoints", "FS_Car_Suspension_Input.xlsx")
    if not os.path.exists(xlsx):
        pytest.skip("team workbook not present")
    vx = vehicle_from_xlsx(xlsx)
    for k in ulm.corners:
        assert np.abs(vx.corners[k].model.q0 - ulm.corners[k].model.q0).max() < 1e-9
    assert vx.wheelbase_mm == pytest.approx(ulm.wheelbase_mm, abs=1e-9)


def test_ulm019_vehicle_report_is_current(tmp_path):
    """reports/ulm019_vehicle.md equals a fresh run of scripts/ulm019_vehicle_report.py (regeneration check, not
    evidence: the evidence is the tests above)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("vrep", os.path.join(ROOT, "scripts", "ulm019_vehicle_report.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    text = mod.main(tmp_path / "r.md")
    with open(os.path.join(ROOT, "reports", "ulm019_vehicle.md"), encoding="utf-8") as fh:
        assert_same_report(fh.read(), text)
