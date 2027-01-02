"""Axle topologies (solid axle: four-link, three-link + Panhard, Watt's linkage, Hotchkiss leaf; twist beam) against
Dixon's rigid axles (TC-DIX-11), Gillespie's roll-centre constructions (closed form), a semi-trailing-arm equivalence
for the twist beam, mirror tests, Grübler / rank and virtual work of the axle loads."""
from __future__ import annotations

import copy
import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT
from verify_part1 import compare

from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs.pose import solve_pose
from suspkin.status import Status
from suspkin.topology.axle import (AxleError, axle_from_dict, axle_link_loads, axle_outputs, axle_sweep, build_axle,
                                   load_axle, solve_axle)

EX = os.path.join(ROOT, "data", "examples")
AXLES = ["solid_axle_dixon_four_link.yaml", "solid_axle_dixon_panhard.yaml", "solid_axle_watts.yaml",
         "solid_axle_hotchkiss_leaf.yaml", "twist_beam.yaml"]


def _model(name):
    return build_axle(load_axle(os.path.join(EX, name)))


@pytest.fixture(scope="module")
def dixon():
    return {"axle1": _model("solid_axle_dixon_four_link.yaml"), "axle2": _model("solid_axle_dixon_panhard.yaml")}


@pytest.mark.parametrize("tag", ["axle1", "axle2"])
def test_dixon_rigid_axle_pose_at_heave_50_roll_6_tc_dix_11(dixon, tag, part1_cases):
    """TC-DIX-11: heave 0.05 m and axle roll 6° (Dixon roll right-hand about +x = body roll −6°): surge, sway and steer
    equal the case values within 2e-6 and the reader's Newton solve to 1e-9; the pitch about the wheel-centre line is
    the case's regression value (Dixon's printed pitch is a source error)."""
    import cases_dixon as cd
    ref = cd.TC_DIX_11()[tag]
    exp = part1_cases["TC-DIX-11"]["expected"][tag]
    p = solve_axle(dixon[tag], heave_mm=50.0, roll_deg=-6.0)
    assert p.ok
    o = axle_outputs(p)
    got = {"surge": o["axle_surge_mm"] / 1000.0, "sway": o["axle_sway_mm"] / 1000.0, "steer_deg": o["axle_steer_deg"]}
    for k, v in got.items():
        assert abs(v - ref[k]) < 1e-9 and abs(v - exp[k]) < 2e-6, (k, v, exp[k])
    assert abs(o["axle_roll_deg"] - 6.0) < 1e-12
    assert abs(o["axle_pitch_deg"] - ref["pitch_about_axle_line_deg"]) < 1e-9


@pytest.mark.parametrize("tag", ["axle1", "axle2"])
def test_dixon_rigid_axle_coefficient_fits_and_roll_scrub_rc(dixon, tag, part1_cases):
    """TC-DIX-11 fits: 11 points over heave ±0.1 m and axle roll ±0.1 rad, quadratic, C1 and C2 of surge, sway and
    steer; the roll-scrub RC height (C1 of the wheel-bottom lateral scrub per rad) left and right."""
    case = part1_cases["TC-DIX-11"]
    m = dixon[tag]
    hs = np.linspace(-0.1, 0.1, 11)
    fit = lambda x, y: np.polyfit(x, y, 2)[::-1][1:].tolist()   # noqa: E731
    H = [axle_outputs(solve_axle(m, heave_mm=h * 1000.0)) for h in hs]
    R = [axle_outputs(solve_axle(m, roll_deg=-math.degrees(r))) for r in hs]
    got = {}
    for name, rows in (("heave", H), ("roll", R)):
        got[f"{name}_surge"] = fit(hs, [o["axle_surge_mm"] / 1000 for o in rows])
        got[f"{name}_sway"] = fit(hs, [o["axle_sway_mm"] / 1000 for o in rows])
        got[f"{name}_steer"] = fit(hs, [math.radians(o["axle_steer_deg"]) for o in rows])
    # wheel bottom points (locked CP, 300 mm below the wheel centre in axle axes): lateral scrub
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        ys = []
        for r in hs:
            p = solve_axle(m, roll_deg=-math.degrees(r))
            X = m.system.state(p.q)
            ys.append(X.pt(f"CP_{side[0].upper()}")[1] / 1000.0 - 0.68 * sgn)
        got[f"roll_scrub_Y_{side}_C1"] = float(np.polyfit(hs, ys, 2)[1])
    exp = {k: v for k, v in case["expected"][tag].items() if k in got}
    fails = compare({tag: exp}, {tag: got}, case["tolerance"])
    assert not fails, fails


def _intersection_y0(a, b, c, d):
    """Where the lines a→b and c→d (a symmetric pair) cross the plane y = 0: (x, z) of each, averaged."""
    out = []
    for p, q in ((a, b), (c, d)):
        t = -p[1] / (q[1] - p[1])
        out.append(p + t * (q - p))
    return 0.5 * (out[0] + out[1])


def _axis_height_at_x0(K1, K2):
    t = (0.0 - K1[0]) / (K2[0] - K1[0])
    return K1[2] + t * (K2[2] - K1[2]), -(K2[2] - K1[2]) / (K2[0] - K1[0])


def test_gillespie_roll_axis_constructions_four_link_panhard_watts_leaf():
    """Gillespie's solid-axle constructions (closed form): the roll axis runs through the intersections of the link
    pairs (four-link), of the lower links and the Panhard rod's centre-plane crossing (three-link + Panhard), the
    lower links and the Watt's pivot, and through the leaf seats' lateral locator (Hotchkiss, parallel leaves). The
    solver's roll centre (instant roll axis at the axle plane), Dixon's roll-scrub height and the roll steer
    (axis inclination) equal them to 1e-9."""
    def P(doc, k):
        return np.asarray(doc["points"][k], float)
    cases = {}
    d = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_four_link.yaml"), encoding="utf-8"))
    cases["solid_axle_dixon_four_link.yaml"] = (_intersection_y0(P(d, "P1"), P(d, "P5"), P(d, "P4"), P(d, "P8")),
                                                _intersection_y0(P(d, "P2"), P(d, "P6"), P(d, "P3"), P(d, "P7")))
    d = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), encoding="utf-8"))
    Kl = _intersection_y0(P(d, "P1"), P(d, "P5"), P(d, "P4"), P(d, "P8"))
    a, b = P(d, "P3"), P(d, "P7")
    cases["solid_axle_dixon_panhard.yaml"] = (Kl, a + (-a[1] / (b[1] - a[1])) * (b - a))
    d = yaml.safe_load(open(os.path.join(EX, "solid_axle_watts.yaml"), encoding="utf-8"))
    cases["solid_axle_watts.yaml"] = (Kl, P(d, "WB"))
    for name, (K1, K2) in cases.items():
        o = axle_outputs(solve_axle(_model(name)))
        z, slope = _axis_height_at_x0(K1, K2)
        assert abs(o["roll_centre_z_mm"] - z) < 1e-9 and abs(o["roll_centre_y_mm"]) < 1e-9, name
        assert abs(o["roll_scrub_height_mm"] - z) < 1e-9, name
        assert abs(o["roll_steer_deg_per_deg"] - slope) < 1e-12, name
    o = axle_outputs(solve_axle(_model("solid_axle_hotchkiss_leaf.yaml")))
    assert abs(o["roll_centre_z_mm"] - 230.0) < 1e-9 and abs(o["roll_steer_deg_per_deg"] - (-0.14285714285714288)) < 1e-9


def test_four_link_roll_centre_reproduces_dixon_h():
    """The four-link's exact roll centre 395.576 mm sits within the fit error of Dixon's printed 0.395191 m."""
    o = axle_outputs(solve_axle(_model("solid_axle_dixon_four_link.yaml")))
    assert abs(o["roll_centre_z_mm"] / 1000.0 - 0.395191) < 5e-4


def test_axle_mirror_asymmetric_panhard():
    """Mirror the Panhard axle in y (the rod changes side, L and R swap): at body roll +φ the mirrored axle's left
    wheel equals the original's right wheel at −φ (camber, toe-in), the roll-centre y flips, the axle steer flips and
    roll steer (yaw per roll, both pseudo-scalars mirrored) keeps its sign."""
    doc = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), encoding="utf-8"))
    mir = copy.deepcopy(doc)
    sw = {}
    for k, v in doc["points"].items():
        k2 = k[:-2] + ("_R" if k.endswith("_L") else "_L") if k.endswith(("_L", "_R")) else k
        sw[k2] = [v[0], -v[1], v[2]]
    mir["points"] = sw
    for s in mir["topology"]["springs"]:
        s["name"] = "R" if s["name"] == "L" else "L"
        s["axle"], s["chassis"] = (x[:-2] + ("_R" if x.endswith("_L") else "_L") for x in (s["axle"], s["chassis"]))
    a, b = build_axle(axle_from_dict(doc)), build_axle(axle_from_dict(mir))
    for phi in (2.0, -3.0):
        oa, ob = axle_outputs(solve_axle(a, heave_mm=10.0, roll_deg=-phi)), axle_outputs(solve_axle(b, heave_mm=10.0, roll_deg=phi))
        for k in ("camber_deg", "toe_deg", "half_track_change_mm", "spring_mr_single_wheel"):
            assert abs(ob[f"{k}_L"] - oa[f"{k}_R"]) < 1e-9 and abs(ob[f"{k}_R"] - oa[f"{k}_L"]) < 1e-9, k
        assert abs(ob["roll_centre_y_mm"] + oa["roll_centre_y_mm"]) < 1e-8
        assert abs(ob["axle_steer_deg"] + oa["axle_steer_deg"]) < 1e-9
        assert abs(ob["roll_steer_deg_per_deg"] - oa["roll_steer_deg_per_deg"]) < 1e-9


def test_twist_beam_is_a_trailing_arm_in_heave_and_a_semi_trailing_arm_about_bush_to_shear_centre_in_roll():
    """Classical equivalence (Reimpell): in heave both halves turn about the bush line B_L–B_R; in pure roll the shear
    centre stays put and each half turns about its bush–shear-centre line. The twist beam's single-side rates equal
    those of trailing-arm corners about those axes to 1e-9 (an independent model: corner topology, Form L)."""
    m = _model("twist_beam.yaml")
    rep = m.mobility_report()
    assert m.mobility == 2 and rep.ok and rep.grubler.mobility == 2
    p = solve_axle(m)
    S = m.system
    X = S.state(p.q)
    doc = yaml.safe_load(open(os.path.join(EX, "twist_beam.yaml"), encoding="utf-8"))
    pts = doc["points"]
    BL, Sh, WC, SP = (np.asarray(pts[k], float) for k in ("B_L", "S", "WC_L", "SP_L"))
    BR = BL * np.array([1, -1, 1])
    assert np.allclose(X.pt("S"), Sh)

    def arm(P2):
        d = {"schema": "suspkin.hardpoints/1", "name": "eq", "conventions": {"frame": "ISO8855", "units": "mm",
                                                                             "origin": "g"},
             "corners": [{"id": "RL", "side": "left", "topology": {"suspension": "semi_trailing_arm",
                                                                    "variant": "semi_trailing", "damper": "none"},
                          "points": {"P1": list(BL), "P2": list(P2), "WC": list(WC), "SP": list(SP)},
                          "wheel": {"loaded_radius": 300.0}}]}
        return solve_pose(build_corner(load_hardpoints_dict(d).corners["RL"])).wheel().rates
    from suspkin.outputs.rigid import upright_twist
    for col, P2 in (("heave", BR), ("roll", Sh)):
        tw = upright_twist(X, S.velocity_state(p.qd[col]), None, m.bodies["left"])
        r = arm(P2)
        k = float(tw.v_ref[2])
        a = (X.pt("SP_L") - X.pt("WC_L"))
        a = -a / np.linalg.norm(a)
        adot = np.cross(tw.omega, a) / k
        assert abs(-adot[2] / math.cos(math.asin(-a[2])) * 180 / math.pi - r["camber_per_mm"]) < 1e-9, col
        if col == "roll":
            assert np.linalg.norm(S.velocity_state(p.qd[col]).pt("S")) < 1e-12


def test_twist_beam_heave_has_no_twist_and_roll_twists_the_beam():
    m = _model("twist_beam.yaml")
    t = axle_sweep(m, heave=(-20, 20, 20), roll=(-2, 2, 2))
    assert t.ok
    z = t.select(roll_deg=0.0)
    assert np.max(np.abs(z["beam_twist_deg"])) < 1e-9
    r = t.select(heave_mm=0.0)
    assert r["beam_twist_deg"][0] == pytest.approx(-r["beam_twist_deg"][2], abs=1e-9) and abs(r["beam_twist_deg"][2]) > 1


@pytest.mark.parametrize("name", AXLES)
def test_axle_examples_grubler_rank_sweep_and_virtual_work_of_the_loads(name):
    """Every axle example: Grübler = numerical mobility, no redundancy; a heave × roll sweep solves; the multiplier
    loads in equilibrium, and their spring forces satisfy virtual work over the heave and roll columns."""
    m = _model(name)
    rep = m.mobility_report()
    assert rep.ok and m.mobility == len(m.drivers) == rep.grubler.mobility
    assert axle_sweep(m, heave=(-30, 30, 30), roll=(-3, 3, 3)).ok
    p = solve_axle(m, heave_mm=8.0, roll_deg=1.5)
    fL, fR = np.array([300.0, 1200.0, 3500.0]), np.array([-200.0, 900.0, 2800.0])
    L = axle_link_loads(m, p.q, fL, fR)
    assert L.status is Status.OK and L.equilibrium_residual < 1e-9
    from suspkin.outputs.rigid import upright_twist
    from suspkin.outputs.wheel import contact_point_disc
    S = m.system
    X = S.state(p.q)
    for col in ("heave", "roll"):
        V = S.velocity_state(p.qd[col])
        ext = 0.0
        for side, f in (("L", fL), ("R", fR)):
            body = m.bodies.get("axle", m.bodies.get("left" if side == "L" else "right"))
            tw = upright_twist(X, V, None, body)
            a = X.pt(f"SP_{side}") - X.pt(f"WC_{side}")
            a = a / np.linalg.norm(a) * (1 if (a[1] > 0) == (side == "L") else -1)
            P, _, _ = contact_point_disc(X.pt(f"WC_{side}"), a, m.loaded_radius)
            ext += f @ tw.velocity_at(P)
        internal = sum(F * -float(p.qd[col][S.index(m.springs[n])]) for n, F in L.spring_force_compression_N.items())
        assert abs(ext - internal) < 1e-8 * max(1.0, abs(ext)), (col, ext, internal)


def test_axle_input_errors_are_explained():
    doc = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_four_link.yaml"), encoding="utf-8"))
    bad = copy.deepcopy(doc)
    bad["topology"]["locators"] = bad["topology"]["locators"][:3]
    with pytest.raises(AxleError, match="remove 3 freedoms, 4 needed"):
        axle_from_dict(bad)
    bad = copy.deepcopy(doc)
    bad["topology"]["locators"][0]["axle"] = "P99"
    with pytest.raises(AxleError, match="P99"):
        axle_from_dict(bad)
    bad = copy.deepcopy(doc)
    bad["topology"]["suspension"] = "macpherson"
    with pytest.raises(AxleError, match="corner topologies"):
        axle_from_dict(bad)
    bad = copy.deepcopy(doc)
    bad["points"]["P5"] = bad["points"]["P1"]
    with pytest.raises(AxleError, match="zero-length"):
        axle_from_dict(bad)
