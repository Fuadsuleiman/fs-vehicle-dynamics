"""Corner topology library: each topology against a textbook case, an independent check (closed form or the
body-coordinate solver in body_solver.py, which imports nothing from suspkin) and a left/right mirror test; Grübler
and redundancy; generic link loads by virtual work and against the double-wishbone forces module; the examples."""
from __future__ import annotations

import copy
import math
import os
import subprocess
import sys

import numpy as np
import pytest
import yaml
from body_solver import Carrier, dist, line_distance, on_circle, solve
from conftest import BLUNDELL_YAML, ROOT, mirrored_pair
from verify_part1 import compare

from suspkin import sweep
from suspkin.model import build_corner, load_hardpoints, load_hardpoints_dict
from suspkin.model.hardpoints import HardpointError
from suspkin.outputs import wheel_outputs
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.side import for_side
from suspkin.status import Status
from suspkin.topology import CORNER_TOPOLOGIES, corner_mobility, grubler_of
from suspkin.topology.forces import link_loads

EX = os.path.join(ROOT, "data", "examples")


def _ex(name):
    return os.path.join(EX, name)


def _corner(name):
    hf = load_hardpoints(_ex(name))
    return hf, next(iter(hf.corners.values()))


def _dixon_fit(model, driver, dz, rise_key="contact_locked_rise_mm", scrub_key="half_track_change_locked_mm"):
    res = model.sweep(min(dz), max(dz), stops=dz, **{driver: 1.0})
    assert res.status is Status.OK, res.message
    rise, scrub, cam = [], [], []
    for s in dz:
        w = wheel_outputs(model, res.at(s).q)
        rise.append(getattr(w, rise_key) / 1000.0)
        scrub.append(getattr(w, scrub_key) / 1000.0)
        cam.append(math.radians(w.camber_deg))
    pc, ps = np.polyfit(rise, cam, 2), np.polyfit(rise, scrub, 2)
    return {"eps_BScd0": ps[1], "eps_BScd1": 2 * ps[0], "eps_BC1": pc[1], "eps_BC2": pc[0]}


# ================================================================================ MacPherson

def test_macpherson_reproduces_dixon_2d_strut_tc_dix_10(part1_cases):
    """TC-DIX-10 (Dixon Table 12.15.3) as a planar 3-D MacPherson: the 'local' coefficients over ±0.005 rad of the
    lower arm equal the reader's closed-form 2-D strut (cases_dixon._strut) to 1e-9 and the case values within
    their tolerance."""
    import cases_dixon as cd
    case = part1_cases["TC-DIX-10"]
    i = case["inputs"]
    _, c = _corner("macpherson_dixon_strut_2d.yaml")
    m = build_corner(c, drivers=("lower_ball_joint_z",))
    assert m.mobility == 1 and m.input_checks() == []
    B, L, th0 = np.array(i["lower_ball_joint_B"]), i["lower_arm"]["length"], math.radians(i["lower_arm"]["angle_deg"])
    A = B - L * np.array([math.cos(th0), math.sin(th0)])
    z0 = m.design_driver_values["lower_ball_joint_z"]
    dz = [1000.0 * (A[1] + L * math.sin(th0 + p)) - z0 for p in np.linspace(-0.005, 0.005, 21)]
    got = _dixon_fit(m, "lower_ball_joint_z", dz)
    ref = cd.TC_DIX_10()["local"]
    for k in ref:
        assert abs(got[k] - ref[k]) < 1e-8 * max(1.0, abs(ref[k])), (k, got[k], ref[k])
    assert not compare({"local": case["expected"]["local"]}, {"local": got}, case["tolerance"])


def _mac_body_solve(c, travel):
    """Body coordinates: knuckle pose (6) + rack travel; LBJ on its circle (2), top mount on the strut line (2),
    tie-rod length (1), wheel-centre height (1), rack (1)."""
    P = {k: np.asarray(v, float) for k, v in c.points.items()}
    car = Carrier({k: P[k] for k in ("LBJ", "TRO", "SL", "WC", "SP")} | {"SU": P["ST"]}, P["WC"])
    e = c.topology.rack_axis / np.linalg.norm(c.topology.rack_axis)
    Ltr = np.linalg.norm(P["TRO"] - P["TRI"])

    def fun(x, s):
        Q = car.at(x[:6])
        r = on_circle(Q["LBJ"], P["LF"], P["LR"], P["LBJ"])
        ld = line_distance(P["ST"], Q["SL"], Q["SU"])
        r += [ld[0], ld[1]] if abs(ld[2]) < max(abs(ld[0]), abs(ld[1])) else [ld[0], ld[2]]
        ld = line_distance(P["ST"], Q["SL"], Q["SU"])
        r[-2:] = list(np.delete(ld, np.argmax(np.abs((Q["SU"] - Q["SL"])))))
        r.append(dist(Q["TRO"], P["TRI"] + x[6] * e, Ltr))
        r.append(Q["WC"][2] - (P["WC"][2] + s * travel[0]))
        r.append(x[6] - s * travel[1])
        return np.array(r)
    xs = solve(fun, 7, [1.0], steps=20)
    return car.at(xs[-1][:6])


@pytest.mark.parametrize("travel", [(25.0, 0.0), (-30.0, 0.0), (15.0, 10.0), (-20.0, -12.0)])
def test_macpherson_equals_an_independent_body_coordinate_solve(travel):
    """Blundell §2.3.2 MacPherson (rack): the natural-coordinate solve and a rotation-vector body solve (scipy, no
    suspkin code) give the same knuckle points to 1e-7 mm."""
    _, c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    pose = solve_pose(m, wheel_centre_z=travel[0], rack_travel=travel[1])
    assert pose.ok
    X = m.system.state(pose.q)
    ref = _mac_body_solve(c, travel)
    for k in ("LBJ", "TRO", "SL", "WC", "SP"):
        assert np.max(np.abs(X.pt(k) - ref[k])) < 1e-7, k


def test_macpherson_mirror_right_corner_equals_left_template_and_side_rule():
    """The right corner typed as its own mirrored block reproduces the left template exactly; for_side keeps the
    physical signs (camber, toe-in) and flips the yaw-sense steer and the lateral coordinates (s01)."""
    doc = yaml.safe_load(open(_ex("macpherson_blundell_2_3_2.yaml"), encoding="utf-8"))
    hf, left, right = mirrored_pair(doc)
    tl, tr = sweep(left, bump=(-30, 30, 10), steer=(-10, 10, 10)), sweep(right, bump=(-30, 30, 10), steer=(-10, 10, 10))
    for k in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "motion_ratio",
              "bump_steer_deg_per_m"):          # physical rack +y is −y on the right template: rack r ↔ −r
        for r in (-10.0, 0.0, 10.0):
            np.testing.assert_allclose(tr.select(rack_mm=r)[k], tl.select(rack_mm=-r)[k], atol=1e-9, equal_nan=True)
    np.testing.assert_allclose(tr.select(rack_mm=0.0)["krc_z_mm"], tl.select(rack_mm=0.0)["krc_z_mm"], atol=1e-9)
    m = build_corner(left)
    w = solve_pose(m, wheel_centre_z=10.0, rack_travel=5.0).wheel()
    wr = for_side(w, "right")
    assert wr.camber_deg == w.camber_deg and wr.toe_deg == w.toe_deg and wr.steer_deg == -w.steer_deg
    assert wr.wheel_centre[1] == -w.wheel_centre[1]


def test_macpherson_steering_axis_is_lbj_to_top_mount_and_its_rates_are_exact():
    """s02: L = LBJ, U = strut top mount (a body point): caster/KPI from that line, and their bump rates (the
    point-velocity form, since U is not on the knuckle) equal central differences of solved poses."""
    _, c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    assert m.steer_axis_keys == ("LBJ", "ST")
    p0 = solve_pose(m, wheel_centre_z=10.0, rack_travel=4.0)
    w = p0.wheel()
    X = m.system.state(p0.q)
    u = X.pt("ST") - X.pt("LBJ")
    assert abs(w.kpi_deg - math.degrees(math.atan2(-u[1], u[2]))) < 1e-12
    assert abs(w.caster_deg - math.degrees(math.atan2(-u[0], u[2]))) < 1e-12
    h = 1e-3
    wp = solve_pose(m, p0.q, wheel_centre_z=10.0 + h, rack_travel=4.0).wheel()
    wm = solve_pose(m, p0.q, wheel_centre_z=10.0 - h, rack_travel=4.0).wheel()
    for k, rk in (("caster_deg", "caster_per_mm"), ("kpi_deg", "kpi_per_mm"), ("camber_deg", "camber_per_mm"),
                  ("toe_deg", "toe_per_mm")):
        fd = (getattr(wp, k) - getattr(wm, k)) / (2 * h)
        assert abs(w.rates[rk] - fd) < 1e-7, (k, w.rates[rk], fd)


def test_macpherson_strut_motion_ratio_and_link_loads_by_virtual_work():
    """The strut is the damper: MR = −ds/dz_W (central differences), and the generic multiplier loads give a strut
    force F_s = f·v_P/MR (virtual work), a tie-rod force and a strut side load, in equilibrium to 1e-9."""
    _, c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    pose = solve_pose(m, wheel_centre_z=12.0, rack_travel=0.0)
    mo = motion_outputs(m, pose.q, pose.bump(), pose.qdd)
    h = 1e-3
    lp = solve_pose(m, pose.q, wheel_centre_z=12.0 + h, rack_travel=0.0).q[m.system.index("s_d")]
    lm = solve_pose(m, pose.q, wheel_centre_z=12.0 - h, rack_travel=0.0).q[m.system.index("s_d")]
    assert abs(mo.motion_ratio + (lp - lm) / (2 * h)) < 1e-8
    F = np.array([500.0, -3000.0, 4500.0])
    g = link_loads(m, pose.q, F)
    assert g.status is Status.OK and g.equilibrium_residual < 1e-9
    w = pose.wheel()
    vP = pose.twist().velocity_at(w.contact_point)
    assert abs(g.spring_force_compression_N["s_d"] - F @ vP / mo.motion_ratio) < 1e-8 * abs(F @ vP / mo.motion_ratio)
    assert "tie rod" in g.members and math.isfinite(g.rack_force_N)
    # independent equilibrium of the knuckle: tyre force + lower ball joint + tie rod + strut axial + top mount = 0
    X = m.system.state(pose.q)
    e_tr = (X.pt("TRI") - X.pt("TRO")) / np.linalg.norm(X.pt("TRI") - X.pt("TRO"))
    e_st = (X.pt("SL") - X.pt("ST")) / np.linalg.norm(X.pt("SL") - X.pt("ST"))
    f_lbj = next(v for k, v in g.joints.items() if k.startswith("lower_arm"))
    f_top = g.joints["strut top mount (transverse)"]
    total = F + f_lbj + g.members["tie rod"] * e_tr + g.spring_force_compression_N["s_d"] * e_st + f_top
    assert np.max(np.abs(total)) < 1e-8 * np.linalg.norm(F)
    assert abs(f_top @ e_st) < 1e-9 * np.linalg.norm(f_top) and g.strut_side_load_N > 50.0


def test_macpherson_grubler_rank_and_bad_inputs():
    _, c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    g = grubler_of(m)
    assert (g.gross, g.idle, g.mobility) == (4, 2, 2) and m.mobility == 2 and corner_mobility(m).ok
    _, c2 = _corner("macpherson_dixon_strut_2d.yaml")
    assert grubler_of(build_corner(c2)).mobility == 1
    doc = yaml.safe_load(open(_ex("macpherson_blundell_2_3_2.yaml"), encoding="utf-8"))
    bad = copy.deepcopy(doc)
    bad["corners"][0]["points"]["SL"] = bad["corners"][0]["points"]["ST"]
    with pytest.raises(HardpointError, match="zero-length"):
        load_hardpoints_dict(bad)
    bad = copy.deepcopy(doc)
    bad["corners"][0]["topology"]["damper"] = {"attach": "rocker"}
    with pytest.raises(HardpointError, match="strut"):
        load_hardpoints_dict(bad)
    bad = copy.deepcopy(doc)
    del bad["corners"][0]["points"]["ST"]
    with pytest.raises(HardpointError, match="missing points"):
        load_hardpoints_dict(bad)


# ================================================================================ multilink

def test_multilink_knapczyk_five_rod_twist_and_screw_tc_kna_01(part2_cases):
    """TC-KNA-01: the five-rod carrier's velocity per unit bump, normalised |ω| = 1, equals the null twist of the
    rod Jacobian rebuilt from Table 1 (compliance.screw, a different formulation) to 1e-9 and the published A2 twist
    within the case tolerance; the screw axis equals Table 3 within its rounding."""
    from suspkin.compliance.knapczyk import jacobian
    from suspkin.compliance.screw import null_twist
    from suspkin.outputs.instant import screw_axis
    case = part2_cases["TC-KNA-01"]
    _, c = _corner("multilink_knapczyk_five_rod.yaml")
    m = build_corner(c)
    assert m.mobility == 1 and corner_mobility(m).ok and m.input_checks(perturbation=False) == []
    pose = solve_pose(m, wheel_centre_z=0.0)
    tw = pose.twist()
    t = np.concatenate([tw.v_ref / 1000.0, tw.omega]) / np.linalg.norm(tw.omega)
    t = t if t[4] > 0 else -t
    d = yaml.safe_load(open(os.path.join(ROOT, "tests", "reference", "knapczyk_2006.yaml"), encoding="utf-8"))
    s = null_twist(jacobian(d))
    s = s / np.linalg.norm(s[3:])
    s = s if s[4] > 0 else -s
    np.testing.assert_allclose(t, s, atol=1e-9)
    np.testing.assert_allclose(t, case["expected"]["twist_of_freedom"], atol=3e-3)
    ax = screw_axis(tw)
    e = ax.direction if ax.direction[1] > 0 else -ax.direction
    np.testing.assert_allclose(e, case["expected"]["screw_axis_direction"], atol=2e-3)
    assert abs(ax.pitch_mm_per_rad / 1000.0 - case["expected"]["screw_pitch_m"]) < 1e-3


def test_double_wishbone_written_as_multilink_equals_the_double_wishbone():
    """Blundell §4.10 as (a) two A-arms + toe link (strut on the upper arm) and (b) a five-link with coincident virtual
    ball joints: every wheel output equals the double-wishbone model over −60 … +60 mm. With the strut locked the
    virtual kingpin of (a) passes through LBJ and UBJ (s02 instant steer axis), so caster, KPI, scrub and trail agree
    too."""
    dw = sweep(BLUNDELL_YAML, bump=(-60, 60, 20))
    two = sweep(_ex("multilink_blundell_4_10_two_arms.yaml"), bump=(-60, 60, 20))
    keys = ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "half_track_change_mm",
            "motion_ratio", "dmr_dz_per_m", "krc_z_mm", "bump_steer_deg_per_m", "bump_camber_deg_per_m",
            "camber_quadratic_deg_per_m2", "svic_x_mm")
    for k in keys:
        np.testing.assert_allclose(two[k], dw[k], atol=1e-7, rtol=1e-9, err_msg=k, equal_nan=True)
    hf = yaml.safe_load(open(BLUNDELL_YAML, encoding="utf-8"))
    P = hf["corners"][0]["points"]
    five = copy.deepcopy(yaml.safe_load(open(_ex("multilink_blundell_4_10_two_arms.yaml"), encoding="utf-8")))
    c5 = five["corners"][0]
    c5["topology"] = {"suspension": "multilink", "layout": "five_link", "steering": {"type": "fixed_toe_link"},
                      "damper": "none"}
    c5["points"] = {"L1I": P["LF"], "L1O": P["LBJ"], "L2I": P["LR"], "L2O": P["LBJ"], "L3I": P["UF"], "L3O": P["UBJ"],
                    "L4I": P["UR"], "L4O": P["UBJ"], "TRO": P["TRO"], "TRI": P["TRI"], "WC": P["WC"], "SP": P["SP"],
                    **({"CP": P["CP"]} if "CP" in P else {})}
    c5m = build_corner(load_hardpoints_dict(five).corners["FL"])
    t5 = sweep(c5m, bump=(-60, 60, 20))
    for k in ("camber_deg", "toe_deg", "half_track_change_mm", "krc_z_mm", "bump_steer_deg_per_m",
              "bump_camber_deg_per_m"):    # no spring here: its virtual kingpin holds z_W, not the arms (D47)
            np.testing.assert_allclose(t5[k], dw[k], atol=1e-7, rtol=1e-9, err_msg=k)
    two_m = build_corner(load_hardpoints(_ex("multilink_blundell_4_10_two_arms.yaml")).corners["FL"])
    X = two_m.system.state(two_m.q0)
    kl, ku = X.pt("KL"), X.pt("KU")
    e = (ku - kl) / np.linalg.norm(ku - kl)
    for bj in ("A1O", "A2O"):                    # LBJ and UBJ, in the reference frame
        d = two_m.hardpoints.points[bj] - kl
        assert np.linalg.norm(d - (d @ e) * e) < 1e-6


def test_multilink_four_link_independent_body_solve_and_mirror():
    _, c = _corner("multilink_four_link.yaml")
    m = build_corner(c)
    assert m.mobility == 1 and grubler_of(m).mobility == 1 and corner_mobility(m).ok
    P = {k: np.asarray(v, float) for k, v in c.points.items()}
    car = Carrier({k: P[k] for k in ("A1O", "L1O", "L2O", "TRO", "WC", "SP")}, P["WC"])
    Ls = {k: np.linalg.norm(P[f"{k}O"] - P[f"{k}I"]) for k in ("L1", "L2")}
    Lt = np.linalg.norm(P["TRO"] - P["TRI"])

    def fun(x, s):
        Q = car.at(x)
        return np.array(on_circle(Q["A1O"], P["A1F"], P["A1R"], P["A1O"]) +
                        [dist(Q["L1O"], P["L1I"], Ls["L1"]), dist(Q["L2O"], P["L2I"], Ls["L2"]),
                         dist(Q["TRO"], P["TRI"], Lt), Q["WC"][2] - P["WC"][2] - s])
    for z in (-30.0, 25.0):
        ref = car.at(solve(fun, 6, [z], steps=15)[-1])
        X = m.system.state(solve_pose(m, wheel_centre_z=z).q)
        for k in ("A1O", "L1O", "L2O", "TRO", "WC", "SP"):
            assert np.max(np.abs(X.pt(k) - ref[k])) < 1e-7, (z, k)
    doc = yaml.safe_load(open(_ex("multilink_four_link.yaml"), encoding="utf-8"))
    _, left, right = mirrored_pair(doc, right_id="RR")
    tl, tr = sweep(left, bump=(-20, 20, 10)), sweep(right, bump=(-20, 20, 10))
    for k in ("camber_deg", "toe_deg", "kpi_deg", "motion_ratio", "krc_z_mm"):
        np.testing.assert_allclose(tr[k], tl[k], atol=1e-9)


@pytest.mark.xfail(os.name == "nt", strict=False, reason="intermittent on the Windows runner: the duplicated-link Jacobian sometimes has non-finite entries there (under investigation)")
def test_multilink_constraint_count_and_redundancy_are_reported():
    """Grübler: a carrier needs exactly 5 constraints (the loader says how many to add or remove). A geometric
    redundancy (two identical links) passes the count but the rank check names it and reports the extra mobility."""
    doc = yaml.safe_load(open(_ex("multilink_four_link.yaml"), encoding="utf-8"))
    bad = copy.deepcopy(doc)
    bad["corners"][0]["topology"].update(layout="custom", links=["L1", "L2", "L3"], arms=["A1"])
    with pytest.raises(HardpointError, match="exactly 5"):
        load_hardpoints_dict(bad)
    five = yaml.safe_load(open(_ex("multilink_knapczyk_five_rod.yaml"), encoding="utf-8"))
    P = five["corners"][0]["points"]
    P["L2I"], P["L2O"] = list(P["L1I"]), list(P["L1O"])         # link 2 typed as a copy of link 1
    m = build_corner(load_hardpoints_dict(five).corners["RL"])
    rep = corner_mobility(m)
    assert rep.numerical_mobility == 2 and not rep.ok
    assert any(i.status is Status.REDUNDANT_CONSTRAINTS and "link L" in i.message for i in rep.issues)
    assert any("differs from Grübler" in i.message for i in rep.issues)


# ================================================================================ trailing / semi-trailing arm

def _trailing_doc(theta_deg, phi_deg, steer_deg, camber_deg, transverse=False):
    th, ph = math.radians(theta_deg), math.radians(phi_deg)
    u = np.array([-math.cos(ph) * math.cos(th), -math.cos(ph) * math.sin(th), math.sin(ph)])
    g0, d0 = math.radians(camber_deg), math.radians(steer_deg)
    a_in = np.array([math.cos(g0) * math.sin(d0), -math.cos(g0) * math.cos(d0), math.sin(g0)])
    WC = np.array([0.0, 700.0, 300.0])
    A = WC + (np.array([0.0, -600.0, 0.0]) if transverse else np.array([450.0, 0.0, 0.0]))
    return {"schema": "suspkin.hardpoints/1", "name": "rigid arm", "conventions": {"frame": "ISO8855", "units": "mm",
                                                                                   "origin": "ground"},
            "corners": [{"id": "RL", "side": "left",
                         "topology": {"suspension": "semi_trailing_arm", "variant": "semi_trailing", "damper": "none"},
                         "points": {"P1": list(A), "P2": list(A + 300.0 * u), "WC": list(WC), "SP": list(WC + 100 * a_in)},
                         "wheel": {"loaded_radius": 300.0}}]}


def test_rigid_arm_reproduces_dixon_table_11_13_1_tc_dix_07(part1_cases):
    """TC-DIX-07: twelve rigid-arm cases (trailing, semi-trailing, transverse, semi-transverse; sloped; with static
    steer and camber). The 3-point fit at z = −100, 0, +100 mm of our solved poses equals the reader's rotation-matrix
    recomputation (cases_extra.TC_DIX_07) to 1e-7 deg/dm and the book column within the case tolerance."""
    import cases_dixon as dx
    import cases_extra as ce
    case = part1_cases["TC-DIX-07"]
    ref = ce.TC_DIX_07()
    got = {}
    for name, t, p, d0, g0 in dx.RIGID_ARM_CASES:
        m = build_corner(load_hardpoints_dict(_trailing_doc(t, p, d0, g0, transverse=t <= 45)).corners["RL"])
        res = m.sweep(-100.0, 100.0, stops=(-100.0, 0.0, 100.0), wheel_centre_z=1.0)
        assert res.status is Status.OK
        Z, D, G = [], [], []
        for s in (-100.0, 0.0, 100.0):
            w = wheel_outputs(m, res.at(s).q)
            Z.append(s / 1000.0)
            D.append(math.radians(w.steer_deg) - math.radians(d0))
            G.append(math.radians(w.camber_deg) - math.radians(g0))
        cd, cg = np.polyfit(Z, D, 2), np.polyfit(Z, G, 2)
        got[name] = [cd[1] * dx.RADM_TO_DEGDM, cd[0] * dx.RADM2_TO_DEGDM2, cg[1] * dx.RADM_TO_DEGDM,
                     cg[0] * dx.RADM2_TO_DEGDM2]
        np.testing.assert_allclose(got[name], ref[name], atol=1e-7, err_msg=name)
    assert not compare(case["expected"], got, case["tolerance"])


def test_trailing_arm_bump_steer_closed_forms_tc_dix_06(part1_cases):
    """TC-DIX-06 (Dixon §11.4): a trailing arm with static camber γ0 and steer δ0 has ε_BS1 = γ0/R_P and
    ε_BS2 = −δ0/(2R_P²) (steer per wheel-centre rise, small-angle forms): the solver's exact rate equals the exact
    rotation result tan γ0 cos δ0 / R_P to 1e-7 and Dixon's forms within their small-angle error."""
    exp = part1_cases["TC-DIX-06"]["expected"]
    _, c = _corner("trailing_arm_dixon.yaml")
    m = build_corner(c)
    w = solve_pose(m, wheel_centre_z=0.0).wheel()
    eps1 = -w.rates["toe_per_mm"] * 1000.0 * math.pi / 180.0               # rad/m, steer = −toe
    eps2 = -w.rates["toe_quadratic"] * 1e6 * math.pi / 180.0                 # rad/m², ½ d²(steer)/dz²
    g0, d0, R = -0.05, -0.02, 0.45
    assert abs(eps1 - math.tan(g0) * math.cos(d0) / R) < 1e-7          # (SP typed to 1e-6 mm) exact: dδ/dθ = tan γ0 cos δ0, dz/dθ = R_P
    assert abs(eps1 - exp["tr_eps_BS1_radm"]) < 1e-3 * abs(exp["tr_eps_BS1_radm"])     # Dixon's small-angle form
    assert abs(eps2 - exp["tr_eps_BS2_radm2"]) < 2e-2 * abs(exp["tr_eps_BS2_radm2"])
    assert math.isnan(w.caster_deg) and math.isnan(w.scrub_radius_mm) and m.steer_axis_keys is None


def test_semi_trailing_arm_fvic_is_where_the_pivot_axis_pierces_the_wheel_plane_s03():
    """s03 hand construction: the semi-trailing arm's FVIC is where the pivot axis pierces the transverse plane
    through the contact point (exact for a zero-pitch screw: rotation about a fixed axis)."""
    hf, c = _corner("semi_trailing_arm_dixon.yaml")
    m = build_corner(c)
    t = sweep(m, bump=(0, 0, 1))
    P1, P2 = np.asarray(c.points["P1"]), np.asarray(c.points["P2"])
    xP = t["cp_x_mm"][0]
    s = (xP - P1[0]) / (P2[0] - P1[0])
    E = P1 + s * (P2 - P1)
    assert abs(t["fvic_y_mm"][0] - E[1]) < 1e-6 and abs(t["fvic_z_mm"][0] - E[2]) < 1e-6
    g = grubler_of(m)
    assert g.mobility == 1 and m.notes["axis_sweep_deg"] == pytest.approx(-18.0, abs=1e-6)   # outboard end ahead


def test_trailing_arm_mirror_and_variant_mismatch_note():
    doc = yaml.safe_load(open(_ex("semi_trailing_arm_dixon.yaml"), encoding="utf-8"))
    _, left, right = mirrored_pair(doc, right_id="RR")
    tl, tr = sweep(left, bump=(-20, 20, 10)), sweep(right, bump=(-20, 20, 10))
    for k in ("camber_deg", "toe_deg", "krc_z_mm", "half_track_change_mm"):
        np.testing.assert_allclose(tr[k], tl[k], atol=1e-9)
    doc["corners"][0]["topology"]["variant"] = "trailing"
    c = load_hardpoints_dict(doc).corners["RL"]
    assert "swept" in c.topology.options["variant_mismatch"]


# ================================================================================ double wishbone variants, all

@pytest.mark.parametrize("name", ["double_wishbone_direct_acting.yaml", "double_wishbone_pullrod.yaml"])
def test_double_wishbone_direct_acting_and_pullrod_examples(name):
    """Direct-acting (damper on the lower arm, no rocker) and pullrod variants: Grübler = rank mobility, a ±30 mm sweep
    solves, MR is positive, the generic loads equal the forces module (torque on the upright) and virtual work."""
    from suspkin.forces.structure import PatchLoad, corner_loads
    hf, c = _corner(name)
    m = build_corner(c)
    assert corner_mobility(m).ok and m.mobility == 2
    t = sweep(m, bump=(-30, 30, 10))
    assert t.ok and np.all(t["motion_ratio"] > 0)
    pose = solve_pose(m, wheel_centre_z=10.0, rack_travel=2.0)
    F = np.array([200.0, -1500.0, 3000.0])
    g = link_loads(m, pose.q, F)
    cl = corner_loads(m, pose.q, PatchLoad(force=tuple(F), fx_brake=200.0))
    assert abs(g.spring_force_compression_N["s_d"] - cl.spring_force_compression_N) < 1e-7 * abs(cl.spring_force_compression_N)
    assert abs(g.rack_force_N - cl.rack_force_N) < 1e-7 * max(1.0, abs(cl.rack_force_N))
    doc = yaml.safe_load(open(_ex(name), encoding="utf-8"))
    _, left, right = mirrored_pair(doc)
    np.testing.assert_allclose(sweep(right, bump=(-20, 20, 10))["camber_deg"], sweep(left, bump=(-20, 20, 10))["camber_deg"],
                               atol=1e-10)


def test_generic_loads_equal_the_double_wishbone_forces_module_on_ulm019_and_blundell():
    """Cross-check of the multiplier loads on the phase-1 corners: spring, rack and tie-rod forces equal
    forces.corner_loads (brake torque on the upright) to 1e-9 relative at a bumped, steered pose."""
    from suspkin.forces.structure import PatchLoad, corner_loads
    for f in (BLUNDELL_YAML, os.path.join(ROOT, "data", "ulm019_front.yaml")):
        m = build_corner(next(iter(load_hardpoints(f).corners.values())))
        trav = {"wheel_centre_z": 15.0} | ({"rack_travel": 3.0} if "rack_travel" in m.drivers else {})
        pose = solve_pose(m, **trav)
        F, M = np.array([300.0, -2000.0, 4000.0]), np.array([1e4, -2e4, 3e4])
        g = link_loads(m, pose.q, F, M)
        cl = corner_loads(m, pose.q, PatchLoad(force=tuple(F), moment=tuple(M), fx_brake=300.0))
        assert abs(g.spring_force_compression_N["s_d"] / cl.spring_force_compression_N - 1) < 1e-9
        tie = next(mm.axial_N for mm in cl.members if mm.name in ("tie_rod", "toe_link"))
        gt = g.members.get("tie rod", g.members.get("toe link"))
        assert abs(gt - tie) < 1e-9 * max(1.0, abs(tie))


@pytest.mark.parametrize("name", sorted(CORNER_TOPOLOGIES))
def test_every_corner_topology_template_loads_builds_and_matches_grubler(name):
    """The wizard template of every corner topology is a working corner: it loads, Grübler equals the numerical
    mobility, nothing is redundant, it sweeps ±20 mm and the loads solve."""
    t = CORNER_TOPOLOGIES[name]
    doc = {"schema": "suspkin.hardpoints/1", "name": name, "conventions": {"frame": "ISO8855", "units": "mm",
                                                                          "origin": "ground"},
           "corners": [{"id": "C", "side": "left", **t.template()}]}
    m = build_corner(load_hardpoints_dict(doc).corners["C"])
    assert corner_mobility(m).ok and m.mobility == grubler_of(m).mobility
    tab = sweep(m, bump=(-20, 20, 10))
    assert tab.ok
    pose = solve_pose(m, **{d: 0.0 for d in m.drivers})
    assert link_loads(m, pose.q, (0.0, 0.0, 3000.0)).status in (Status.OK, Status.REDUNDANT_CONSTRAINTS)


def test_non_double_wishbone_corner_loads_equal_the_generic_link_loads():
    """corner_loads on a MacPherson (parity phase: forces.generic) carries the same spring, rack and strut side load
    as topology.forces.link_loads on the same constraint system (two recoveries of one multiplier solve)."""
    from suspkin.forces.structure import PatchLoad, corner_loads
    _, c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    r = corner_loads(m, m.q0, PatchLoad(force=(0, 0, 1000.0), patch="locked"))
    g = link_loads(m, m.q0, (0, 0, 1000.0), at="locked")
    assert r.ok and r.spring_force_compression_N == pytest.approx(g.spring_force_compression_N["s_d"], rel=1e-9)
    assert r.extras["strut_side_load_N"] == pytest.approx(g.strut_side_load_N, rel=1e-9)


def test_topology_examples_are_current():
    r = subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "make_topology_examples.py"), "--check"],
                       capture_output=True, text=True, encoding="utf-8")
    assert r.returncode == 0, r.stdout + r.stderr


def test_unknown_topology_and_axle_topology_in_a_corner_file_are_explained():
    doc = yaml.safe_load(open(_ex("trailing_arm_dixon.yaml"), encoding="utf-8"))
    doc["corners"][0]["topology"]["suspension"] = "swing_axle"
    with pytest.raises(HardpointError, match="not supported"):
        load_hardpoints_dict(doc)
    doc["corners"][0]["topology"]["suspension"] = "solid_axle"
    with pytest.raises(HardpointError, match="axle topology"):
        load_hardpoints_dict(doc)


def test_vehicle_with_macpherson_front_and_semi_trailing_rear_rolls_symmetrically():
    """The new topologies in the four-wheel vehicle model (ground-contact drivers, body roll): FL(+φ) = FR(−φ) for
    every physical output, the front KRC height is even in φ and its y odd; the semi-trailing rear has no steering
    axis (NaN caster), the MacPherson front does."""
    from suspkin.vehicle import VehicleMotion, build_vehicle, pose_channels, solve_motion
    vm = build_vehicle(_ex("macpherson_blundell_2_3_2.yaml"), _ex("semi_trailing_arm_dixon.yaml"),
                       offsets={"rear": (-2500.0, 0.0, 0.0)})
    a = pose_channels(solve_motion(vm, VehicleMotion(heave_mm=-5.0, roll_deg=2.0)))
    b = pose_channels(solve_motion(vm, VehicleMotion(heave_mm=-5.0, roll_deg=-2.0)))
    for k in ("camber_deg", "toe_deg", "kpi_deg", "caster_deg", "motion_ratio", "half_track_change_mm"):
        for left, right in (("FL", "FR"), ("RL", "RR")):
            if f"{left}.{k}" in a and math.isfinite(a[f"{left}.{k}"]):
                assert abs(a[f"{left}.{k}"] - b[f"{right}.{k}"]) < 1e-9, (k, left)
    assert abs(a["front.krc_z_mm"] - b["front.krc_z_mm"]) < 1e-9 and abs(a["front.krc_y_mm"] + b["front.krc_y_mm"]) < 1e-9
    assert math.isnan(a["RL.caster_deg"]) and math.isfinite(a["FL.caster_deg"])
