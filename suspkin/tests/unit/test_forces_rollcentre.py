"""Force-based roll centre, jacking, Morse & Starkey and Gerrard (s03, s09; TC-BAD-01, TC-GER-01..06).

The Gerrard-matched corner (data/reference/gerrard_matched_corner.yaml, from scripts/make_gerrard_matched_corner.py)
has Gerrard's example geometry: T = 1500 mm, RCH = 150 mm, RCM = 0.5, K_WR = 20 N/mm at design (TC-GER-06 / his
Appendix A: RCH 0.15 m, RCM 0.5). Its damper end lies in the lower arm's plane, so it uses bracket='plate'.
"""
import math
import os

import pytest
from conftest import BLUNDELL_YAML, DATA, ROOT

from suspkin.constants import G_STANDARD as GRAV  # g of the module (9.80665; it was 9.81, audit physics #6)
from suspkin.forces.rollcentre import (HalfVehicle, force_roll_centre, gerrard_cog_rise, gerrard_force_ratio,
                                       gerrard_jacking_eq13, gerrard_jacking_eq15, gerrard_roll_gain_eq5,
                                       gerrard_zero_jacking_rcm, morse_starkey, wheel_force_state)
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.axle import heave_roll_centre
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.status import Status

GERRARD = os.path.join(DATA, "gerrard_matched_corner.yaml")
ULM_F = os.path.join(ROOT, "data", "ulm019_front.yaml")


@pytest.fixture(scope="module")
def blundell():
    return build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])


@pytest.fixture(scope="module")
def gerrard():
    hf = load_hardpoints(GERRARD)
    return build_corner(hf.corners["FL"]), float(hf.vehicle_value("spring_rate_N_per_mm"))


@pytest.fixture(scope="module")
def ulm_front():
    return build_corner(load_hardpoints(ULM_F).corners["FL"])


def _states(m, zl=0.0, zr=0.0, bracket="truss"):
    return (wheel_force_state(m, solve_pose(m, wheel_centre_z=zl), "left", bracket),
            wheel_force_state(m, solve_pose(m, wheel_centre_z=zr), "right", bracket))


# ------------------------------------------------------------------------------------------- FBRC

def test_scrub_rate_from_link_loads_equals_the_velocity_solution(blundell, ulm_front):
    """s09: s = MR F_s,c / F_y from a locked-spring solve equals v_y/v_z from the velocity solve (Blundell 0.032341)."""
    for m in (blundell, ulm_front):
        for z in (-15.0, 0.0, 20.0):
            w = wheel_force_state(m, solve_pose(m, wheel_centre_z=z), "left")
            assert w.scrub_rate_link_loads == pytest.approx(w.scrub_rate_kinematic, rel=1e-10, abs=1e-13)
    w = wheel_force_state(blundell, solve_pose(blundell), "left")
    assert w.scrub_rate_link_loads == pytest.approx(0.032341, abs=1e-6)


@pytest.mark.parametrize("split", [(500.0, 500.0), (200.0, 800.0), (900.0, 100.0)])
def test_fbrc_routes_agree_and_equal_the_krc_for_a_symmetric_axle(blundell, ulm_front, split):
    """Badiru §2.6 / s09: for a mirror-symmetric axle at design the split drops out and FBRC = KRC; the 3-D
    link-load, 2-D moment and Dixon closed-form routes agree (Blundell h = 21.93 mm)."""
    for m, h_exp in ((blundell, 21.93), (ulm_front, None)):
        L, R = _states(m)
        f = force_roll_centre(L, R, *split)
        krc = heave_roll_centre(m).krc.z
        assert f.status is Status.OK
        for h in (f.h_link_loads, f.h_moment, f.h_dixon):
            assert h == pytest.approx(krc, abs=1e-9)
        if h_exp is not None:
            assert f.h_link_loads == pytest.approx(h_exp, abs=0.005)
        # jacking: zero for equal forces, else (F_o - F_i) s at design (s09, Gerrard eq 12)
        assert f.jacking_axle == pytest.approx(-(split[0] - split[1]) * L.scrub_rate_link_loads, abs=1e-9)
        assert f.jacking_axle == pytest.approx(f.net_link_vertical, rel=1e-9, abs=1e-9)


def test_fbrc_with_no_lateral_force_is_undefined(blundell):
    L, R = _states(blundell)
    f = force_roll_centre(L, R, 300.0, -300.0)
    assert f.status is Status.DIVIDE_BY_ZERO and math.isnan(f.h_moment)


def test_badiru_krc_equals_fbrc_only_without_load_transfer_and_they_diverge_as_it_grows(ulm_front):
    """Morse & Starkey half-vehicle on the ULM019 front: FBRC (moment form) → KRC as a_y → 0, and |FBRC − KRC|
    grows monotonically with a_y as the body rolls and the outer:inner split grows (Badiru §2.6; s03)."""
    hv = HalfVehicle(sprung_mass_kg=172.1 - 2 * 19.5, cg_height_mm=250.0, spring_rate=61.29, unsprung_mass_kg=19.5)
    gaps = []
    for a in (0.01, 0.25, 0.5, 1.0, 1.5):
        s = morse_starkey(ulm_front, hv, a)
        assert s.status is Status.OK, s.message
        assert s.fbrc.h_moment == pytest.approx(s.fbrc.h_dixon, abs=1e-9)        # Dixon closed form = moment form
        gaps.append(abs(s.fbrc.h_moment - s.fbrc.krc_z))
        assert s.fz_left + s.fz_right == pytest.approx((hv.sprung_mass_kg + 2 * hv.unsprung_mass_kg) * GRAV)
        assert s.fy_right > s.fy_left                                         # proportional split: outer > inner
    assert gaps[0] < 1e-3
    assert all(b > a for a, b in zip(gaps, gaps[1:]))
    # equal split at the same rolled state: smaller divergence than the proportional split
    s = morse_starkey(ulm_front, hv, 1.5)
    e = force_roll_centre(*_states(ulm_front, s.z_left, s.z_right), 1.0, 1.0)
    assert abs(e.h_moment - e.krc_z) < gaps[-1]


def test_morse_starkey_converges_to_spring_equilibrium_and_jacks_up(ulm_front):
    """Every spring carries F_s0 + k(ℓ0 − ℓ) at the converged state (s03 step 5); the ULM019 front (RC above the
    ground) jacks up with lateral acceleration (Morse & Starkey's qualitative check, TC-MOR-01)."""
    hv = HalfVehicle(sprung_mass_kg=133.1, cg_height_mm=250.0, spring_rate=61.29, unsprung_mass_kg=19.5)
    rises = []
    for a in (0.5, 1.0, 1.5):
        s = morse_starkey(ulm_front, hv, a)
        assert s.status is Status.OK and s.change < 1e-6
        assert s.roll_deg > 0                                                  # left turn: right side down
        rises.append(s.cg_rise_mm)
        assert s.fbrc.jacking_axle > 0
    assert all(b > a > 0 for a, b in zip(rises, rises[1:]))


# ------------------------------------------------------------------------------------------- Gerrard

def test_gerrard_closed_forms_reproduce_tc_ger(part2_cases):
    c3 = part2_cases["TC-GER-03"]
    i = c3["inputs"]
    for rch_key, vals in c3["expected"]["jacking_percent_axle_weight"].items():
        rch = float(rch_key.split("_")[1])
        for rcm, pct in zip(i["RCM_values"], vals):
            fj = gerrard_jacking_eq15(1.0, 1.0, i["H"], rch, i["T"], i["G_rad_per_g"], rcm)
            assert 100 * fj / GRAV == pytest.approx(pct, abs=0.06)
    c4 = part2_cases["TC-GER-04"]["inputs"]
    assert gerrard_zero_jacking_rcm(c4["H"], c4["RCH"], c4["T"], c4["G_rad_per_g"]) == pytest.approx(-1.238, abs=2e-3)
    c6 = part2_cases["TC-GER-06"]
    i6, e6 = c6["inputs"], c6["expected"]
    assert gerrard_roll_gain_eq5(i6["m_kg"], i6["H"], i6["RCH"], i6["T"], i6["K_WR_N_per_m"]) == pytest.approx(
        e6["roll_gain_eq5_rad_per_g"], rel=5e-3)                           # 2mg, not the printed 4mg
    fj = gerrard_jacking_eq15(i6["m_kg"], i6["a_g"], i6["H"], i6["RCH"], i6["T"], i6["G_rad_per_g"], i6["RCM"])
    assert fj == pytest.approx(e6["jacking_force_N"], rel=5e-3)
    assert 1000 * gerrard_cog_rise(fj, i6["K_WR_N_per_m"]) == pytest.approx(e6["cog_rise_mm"], rel=5e-3)
    c1 = part2_cases["TC-GER-01"]["inputs"]
    assert math.degrees(math.atan(2 * c1["RCH"] / c1["T"])) == pytest.approx(11.31, abs=0.005)


def test_gerrard_matched_corner_has_his_geometry(gerrard):
    m, k = gerrard
    h0 = heave_roll_centre(m)
    assert h0.krc.z == pytest.approx(150.0, abs=1e-6) and h0.track_contact_mm == pytest.approx(1500.0, abs=1e-9)
    rcm = (heave_roll_centre(m, 1.0).krc.irc_left_z - heave_roll_centre(m, -1.0).krc.irc_left_z) / 2
    assert rcm == pytest.approx(0.5, abs=1e-6)
    p = solve_pose(m)
    assert k * motion_outputs(m, p.q, p.bump()).motion_ratio ** 2 == pytest.approx(20.0, rel=1e-9)


def test_link_load_jacking_against_gerrard_eq12_and_eq15(gerrard):
    """Imposed roll θ = G a (G = 0.14 rad/g), lateral force ∝ vertical load (Gerrard's n), m = 1000 kg, H = 650 mm.
    (1) Gerrard eq 12 with each line's elevation from the model's own IRC (his MBS method, eq 10) equals the
    3-D link-load jacking exactly. (2) Eq 15 (constant RCH, RCM, no scrub) agrees within 6 % up to 0.5 g; at 1 g
    the link-load value is 34 % higher because IRCH(b) is not linear over ±105 mm of bump (Gerrard's own MBS model
    was 17 % above eq 15 at 1 g, Appendix A)."""
    m, _ = gerrard
    H, T, mass, G = 650.0, 1500.0, 1000.0, 0.14
    ratios = {}
    for a in (0.1, 0.25, 0.5, 1.0):
        b = G * a * T / 2
        n = gerrard_force_ratio(a, H, T)
        Fo, Fi = n * mass * GRAV * a / (1 + n), mass * GRAV * a / (1 + n)
        pl, pr = solve_pose(m, wheel_centre_z=-b), solve_pose(m, wheel_centre_z=b)
        L, R = wheel_force_state(m, pl, "left", "plate"), wheel_force_state(m, pr, "right", "plate")
        f = force_roll_centre(L, R, Fi, Fo)
        # eq 12 with tan β_i = |IRCH_i − z_P,i| / |Y_P,i| from each wheel's own swing-arm line (Gerrard eq 10)
        tan_o = (heave_roll_centre(m, b).krc.irc_left_z - R.P[2]) / abs(R.P[1])   # symmetric: right at +b
        tan_i = (heave_roll_centre(m, -b).krc.irc_left_z - L.P[2]) / abs(L.P[1])
        assert f.jacking_axle == pytest.approx(Fo * tan_o - Fi * tan_i, rel=1e-9)
        e15 = gerrard_jacking_eq15(mass, a, H / 1000, 0.15, T / 1000, G, 0.5)
        assert e15 == pytest.approx(gerrard_jacking_eq13(Fo, Fi, 150.0, 0.5, b, -b, T), rel=1e-9)
        ratios[a] = f.jacking_axle / e15
    assert all(abs(ratios[a] - 1) < 0.06 for a in (0.1, 0.25, 0.5))
    assert ratios[1.0] == pytest.approx(1.34, abs=0.01)


def test_roll_gain_reproduces_gerrard_eq5_with_2mg_not_4mg(gerrard):
    """Morse & Starkey half-vehicle with Gerrard's assumptions (CG fixed in the body, lateral force ∝ load,
    m = axle sprung mass 1000 kg, H = 650 mm): roll per g = 2 m g (H − RCH)/(T² K_WR) with the effective wheel rate
    K_WR = k MR² + F_s dMR/dz (s05/s09 geometric term), to 1e-5; the printed 4mg is twice that."""
    m, k = gerrard
    p = solve_pose(m)
    mo = motion_outputs(m, p.q, p.bump(), p.qdd)
    Fs0 = 0.5 * 1000 * GRAV / mo.motion_ratio
    K = k * mo.motion_ratio ** 2 + Fs0 * mo.dmr_dz_per_mm
    hv = HalfVehicle(sprung_mass_kg=1000.0, cg_height_mm=650.0, spring_rate=k, update_cg=False, bracket="plate")
    s = morse_starkey(m, hv, 0.1, tol=1e-9)
    assert s.status is Status.OK
    G_model = math.radians(s.roll_deg) / 0.1
    G2 = gerrard_roll_gain_eq5(1000.0, 0.65, 0.15, 1.5, K * 1000.0)
    assert G_model == pytest.approx(G2, rel=1e-5)
    assert G_model == pytest.approx(0.218, rel=0.025)           # TC-GER-06 value with the nominal 20 N/mm
    assert abs(G_model - 2 * G2) > 0.2                          # the printed 4mg (0.436) is refuted
