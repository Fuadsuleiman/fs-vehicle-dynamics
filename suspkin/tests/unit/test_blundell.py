"""Blundell & Harty §4.10 ADAMS double wishbone (part 2 TC-BLU-01, -02, -03; s02 tests; s12 table).

The book drives the corner by shortening the strut C-I (Blundell §4.10.6), so these tests drive by the
damper length (mixed coordinate s_d, s06), exactly as the book does. Book letters map to our keys:
C = RD (strut mount on the upper arm), D = UBJ, G = LBJ, H = TRO, P = CP (P_k), K = SP, L = WC.
Our origin is on the ground: book z = our z - 265.
"""
import math

import numpy as np
import pytest
from conftest import BLUNDELL_YAML
from verify_part1 import compare

from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs import projected_camber_change, projected_toe_change, wheel_outputs
from suspkin.solver.velocity import velocity
from suspkin.status import Status

BOOK = {"C": "RD", "D": "UBJ", "G": "LBJ", "H": "TRO", "P": "CP", "K": "SP", "L": "WC"}
SHIFT = np.array([0.0, 0.0, 265.0])
STROKES = [-1.0, -5.0, -10.0, -25.0, -50.0, -75.0, -100.0]


@pytest.fixture(scope="module")
def strut_model():
    return build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"], drivers=("damper_length",))


@pytest.fixture(scope="module")
def strut_sweep(strut_model):
    """20 equal 5 mm steps of the strut (TC-BLU-01 stepping) plus the TC-BLU-03 stroke points."""
    stops = sorted(set(np.linspace(-100.0, 0.0, 21).tolist()) | set(STROKES))
    res = strut_model.sweep(-100.0, 0.0, stops=stops, damper_length=1.0)
    assert res.status is Status.OK
    return res


def _book_points(model, q):
    P = model.system.all_points(q)
    return {b: P[k] - SHIFT for b, k in BOOK.items()}


def test_tc_blu_01_positions_and_angles(strut_model, strut_sweep, part2_cases):
    case = part2_cases["TC-BLU-01"]
    pt = strut_sweep.at(-100.0)
    w0 = wheel_outputs(strut_model, strut_model.q0)
    w = wheel_outputs(strut_model, pt.q)
    a0, a = w0.spin_axis, w.spin_axis
    toe_proj = math.degrees(projected_toe_change(a0, a))
    out = {
        "strut_length_initial_mm": strut_model.design_driver_values["damper_length"],
        "points_final": _book_points(strut_model, pt.q),
        "delta_steer_about_z_deg": -toe_proj,
        "delta_toe_deg": toe_proj,
        "delta_camber_deg": math.degrees(projected_camber_change(a0, a)),
        "contact_point_rise_mm": w.contact_locked_rise_mm,
        "delta_half_track_Pk_mm": w.half_track_change_locked_mm,
        "delta_half_track_disc_P_mm": w.half_track_change_mm,
    }
    fails = compare(case["expected"], out, case["tolerance"])
    assert not fails, fails
    assert pt.params["drv:damper_length"] == pytest.approx(out["strut_length_initial_mm"] - 100.0, abs=1e-12)


def test_tc_blu_01_positions_within_a_micrometre_of_adams(strut_sweep, strut_model, part2_cases):
    """Every ADAMS coordinate of Table 4.15 within 0.001 mm, except C_z (strut mount) at 0.0014 mm: the
    exact solution of the stated problem (also work/blun2/static_geom.py) gives 204.7516 against ADAMS
    204.753. Logged in docs/theory_deviations.md."""
    exp = part2_cases["TC-BLU-01"]["expected"]["points_final"]
    got = _book_points(strut_model, strut_sweep.at(-100.0).q)
    err = {k: np.abs(got[k] - np.array(v)) for k, v in exp.items()}
    worst = {k: float(e.max()) for k, e in err.items()}
    assert err["C"][2] < 0.0015
    err["C"][2] = 0.0
    assert max(float(e.max()) for e in err.values()) < 0.001, worst


def test_tc_blu_01_newton_effort(strut_sweep):
    """s06: 4 to 5 Newton iterations per 5 mm step quoted; with the second-order predictor we need <= 4."""
    its = [p.iterations for p in strut_sweep.points if p.s != 0.0]
    assert max(its) <= 4
    assert max(p.checksum for p in strut_sweep.points) <= 1e-9


def test_s02_wheel_outputs_at_design_and_full_bump(strut_model, strut_sweep):
    """s02 tests: 3-D camber, toe, caster, KPI, scrub and trail at design and at strut -100."""
    w0 = wheel_outputs(strut_model, strut_model.q0)
    assert w0.camber_deg == pytest.approx(0.0, abs=1e-12) and w0.toe_deg == pytest.approx(0.0, abs=1e-12)
    assert w0.caster_deg == pytest.approx(5.0270, abs=1e-4)
    assert w0.kpi_deg == pytest.approx(8.1672, abs=1e-4)
    assert w0.scrub_radius_mm == pytest.approx(32.741, abs=1e-3)
    assert w0.trail_mm == pytest.approx(22.481, abs=1e-3)
    np.testing.assert_allclose(w0.contact_point, [0.0, 678.0, 0.0], atol=1e-12)
    w = wheel_outputs(strut_model, strut_sweep.at(-100.0).q)
    np.testing.assert_allclose(w.wheel_centre, [-1.783, 628.199, 429.073], atol=1e-3)
    np.testing.assert_allclose(w.spin_axis, [0.031420, 0.998643, 0.041544], atol=1e-6)
    assert w.bump_wc_mm == pytest.approx(164.073, abs=1e-3)
    assert w.camber_deg == pytest.approx(-2.3810, abs=1e-4)             # 3-D definition
    assert abs(w.camber_deg - (-2.382)) <= 0.002                          # vs Blundell's projected value
    assert w.toe_deg == pytest.approx(1.8021, abs=1e-4)
    assert w.caster_deg == pytest.approx(7.6576, abs=1e-3)
    assert w.kpi_deg == pytest.approx(10.3532, abs=1e-3)
    np.testing.assert_allclose(w.contact_point, [-1.436, 639.203, 164.302], atol=1e-3)
    np.testing.assert_allclose(w.contact_point_locked, [8.979, 638.867, 164.506], atol=1e-3)
    assert w.scrub_radius_mm == pytest.approx(33.825, abs=2e-3) and w.trail_mm == pytest.approx(31.802, abs=2e-3)
    assert w.scrub_radius_locked_mm == pytest.approx(33.527, abs=2e-3)
    assert w.trail_locked_mm == pytest.approx(21.359, abs=2e-3)
    assert w.half_track_change_wc_mm == pytest.approx(-49.801, abs=1e-3)
    assert w.wheel_recession_mm == pytest.approx(1.783, abs=1e-3)
    assert w.damper_length_mm == pytest.approx(336.1032, abs=1e-4)


def test_tc_blu_03_bump_curve(strut_model, strut_sweep, part2_cases):
    case = part2_cases["TC-BLU-03"]
    a0 = wheel_outputs(strut_model, strut_model.q0).spin_axis
    rows = {k: [] for k in case["expected"]}
    for s in STROKES:
        w = wheel_outputs(strut_model, strut_sweep.at(s).q)
        rows["contact_point_rise_mm"].append(w.contact_locked_rise_mm)
        rows["delta_camber_deg"].append(math.degrees(projected_camber_change(a0, w.spin_axis)))
        rows["delta_toe_in_deg"].append(math.degrees(projected_toe_change(a0, w.spin_axis)))
        rows["delta_half_track_Pk_mm"].append(w.half_track_change_locked_mm)
        rows["delta_half_track_disc_P_mm"].append(w.half_track_change_mm)
        rows["delta_recession_x_mm"].append(w.contact_locked_fore_aft_mm)
    fails = compare(case["expected"], rows, case["tolerance"])
    assert not fails, fails


def test_tc_blu_02_velocities(part2_cases):
    """TC-BLU-02: velocity solve at design with V_Pz = 3366 mm/s at the locked contact point P.
    Driven by the locked contact-point height (s06 driver table), so q′ = dq/dz_P exactly."""
    case = part2_cases["TC-BLU-02"]
    m = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"], drivers=("contact_point_z",))
    VPz = case["inputs"]["input_velocity"]["value_mm_per_s"]
    qd = VPz * velocity(m.system, m.q0, m.p0, {"drv:contact_point_z": 1.0})
    S = m.system
    X, V = S.state(m.q0), S.velocity_state(qd)
    P = S.all_points(m.q0)

    def arm_omega(axis_a, axis_b, pt):
        e = (P[axis_b] - P[axis_a]) / np.linalg.norm(P[axis_b] - P[axis_a])
        r = P[pt] - P[axis_a]
        r_perp = r - (r @ e) * e
        return e * (np.cross(r_perp, V.pt(pt)) @ e) / (r_perp @ r_perp)
    w = wheel_outputs(m, m.q0, qd)
    sd_rate = V.sc("s_d")
    u_ic = (P["DC"] - P["RD"]) / np.linalg.norm(P["DC"] - P["RD"])
    vP = V.pt("CP")
    out = {
        "V_C": V.pt("RD"), "V_D": V.pt("UBJ"), "V_G": V.pt("LBJ"), "V_H": V.pt("TRO"), "V_P": vP,
        "omega2": arm_omega("LR", "LF", "LBJ"), "omega3": arm_omega("UR", "UF", "UBJ"), "omega4": w.omega,
        "damper_rel_velocity_C6C7": sd_rate * u_ic, "damper_speed_mm_per_s": abs(sd_rate),
        "derived_gradients": {
            "recession_dxP_dzP": vP[0] / vP[2], "half_track_dyP_dzP": vP[1] / vP[2],
            "camber_gain_deg_per_mm": math.degrees(-w.omega[0] / VPz),
            "toe_in_gain_deg_per_mm": math.degrees(-w.omega[2] / VPz),
            "caster_gain_deg_per_mm": math.degrees(-w.omega[1] / VPz),
            "damper_motion_ratio_per_contact_point": abs(sd_rate) / VPz},
    }
    fails = compare(case["expected"], out, case["tolerance"])
    assert not fails, fails
    assert X.pt("CP")[2] == pytest.approx(0.0)


def test_s02_rates_at_design_and_full_bump(strut_model, strut_sweep):
    """s02 bump-camber / bump-steer tests: exact rates per mm of wheel-centre travel from q′."""
    w0 = wheel_outputs(strut_model, strut_model.q0, strut_sweep.at(0.0).qd).rates_per_wheel_travel()
    assert math.radians(w0["camber_per_mm"]) == pytest.approx(2.6066e-6, rel=1e-4)
    assert math.radians(w0["toe_per_mm"]) == pytest.approx(4.2962e-7, rel=1e-4)
    assert w0["half_track_rate"] == pytest.approx(0.032341, abs=1e-6)
    assert w0["contact_point_velocity_x"] == pytest.approx(0.049456, abs=1e-6)
    assert w0["recession_rate"] == pytest.approx(0.024971, abs=1e-6)
    pt = strut_sweep.at(-100.0)
    w = wheel_outputs(strut_model, pt.q, pt.qd).rates_per_wheel_travel()
    assert math.radians(w["camber_per_mm"]) == pytest.approx(-6.5632e-4, rel=1e-4)
    assert math.radians(w["toe_per_mm"]) == pytest.approx(4.8572e-4, rel=1e-4)


def test_rates_agree_with_differences_of_the_curve(strut_model, strut_sweep):
    """s02 test 2: the exact rates at strut -50 agree with a central difference over +-0.5 mm of strut."""
    near = strut_model.sweep(-50.5, 0.0, stops=[-50.5, -49.5], damper_length=1.0)
    lo, hi = (wheel_outputs(strut_model, near.at(x).q) for x in (-50.5, -49.5))
    pt = strut_sweep.at(-50.0)
    rate = wheel_outputs(strut_model, pt.q, pt.qd).rates_per_wheel_travel()
    dz = hi.bump_wc_mm - lo.bump_wc_mm
    assert rate["camber_per_mm"] == pytest.approx((hi.camber_deg - lo.camber_deg) / dz, rel=1e-4)
    assert rate["toe_per_mm"] == pytest.approx((hi.toe_deg - lo.toe_deg) / dz, rel=1e-4)
