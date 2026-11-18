"""Alignment adjusters (suspkin.alignment, docs/alignment.md): each adjuster's hardpoint mapping against hand
geometry, the target solves, the garage units and the schema."""
import copy
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.alignment import (AlignmentError, adjust_corner, axle_adjusters, corner_readouts, garage_text,
                               solve_targets, upper_joint_on_arm, validate_alignment)
from suspkin.alignment.adjust import shim_axis
from suspkin.alignment.schema import corner_settings
from suspkin.geometry.primitives import foot_on_axis
from suspkin.model.hardpoints import load_hardpoints, load_hardpoints_dict

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"


def _team_files():
    """The front and rear hardpoint files of the team example project (data/examples, not the generic car)."""
    from suspkin.app.project import load_project
    from suspkin.server.session import examples
    pid = next(k for k in examples() if not k.startswith("generic"))
    p = load_project(examples()[pid]["path"])
    return p.corners["front"], p.corners["rear"]


def left(hf):
    return next(c for c in hf.corners.values() if c.side == "left")


# A planar corner for hand geometry: both wishbone axes along x, the ball joints, the wheel centre and the spin axis in
# the plane x = 0, the tie rod's outer joint on the line through LBJ parallel to x, the pushrod on the lower wishbone.
# With the damper held, the lower wishbone (so LBJ) stays put; the upright then turns exactly about the x-line through
# LBJ and TRO under a camber shim, and exactly about the steering axis LBJ-UBJ under a tie-rod change.
PLANAR = {
    "schema": "suspkin.hardpoints/1", "name": "planar hand corner", "axle": "front",
    "conventions": {"frame": "ISO8855", "units": "mm", "origin": "ground, centreline, axle line"},
    "corners": [{"id": "FL", "side": "left", "symmetric_partner": "FR",
                 "topology": {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]},
                              "rod": {"type": "pushrod", "attach": "lower_wishbone"}, "damper": {"attach": "rocker"}},
                 "points": {"LF": [150.0, 250.0, 100.0], "LR": [-150.0, 250.0, 100.0], "UF": [120.0, 300.0, 300.0],
                            "UR": [-120.0, 300.0, 300.0], "LBJ": [0.0, 570.0, 100.0], "UBJ": [0.0, 545.0, 310.0],
                            "TRO": [-70.0, 570.0, 100.0], "TRI": [-70.0, 250.0, 100.0], "WC": [0.0, 600.0, 220.0],
                            "SP": [0.0, 550.0, 220.0], "PO": [-5.0, 525.0, 115.0], "PI": [-5.0, 285.0, 470.0],
                            "RA1": [-30.0, 255.0, 430.0], "RA2": [25.0, 257.0, 437.0], "RD": [0.0, 235.0, 500.0],
                            "DC": [0.0, 60.0, 470.0]},
                 "wheel": {"loaded_radius": 220.0}}],
}


def planar():
    return left(load_hardpoints_dict(copy.deepcopy(PLANAR), "planar"))


def _rot(axis, ang):
    """Rotation matrix about a unit axis (Rodrigues)."""
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def _camber(P):
    """Hand camber (deg, top outboard positive) of a left wheel from its spin axis: the wheel plane's tilt in front
    view."""
    a = (np.asarray(P["SP"]) - np.asarray(P["WC"]))
    a = -a / np.linalg.norm(a)                         # outboard
    return math.degrees(math.atan2(-a[2], a[1]))


def _toe(P):
    """Hand toe (deg, toe-in positive) of a left wheel: the spin axis turned in plan view."""
    a = (np.asarray(P["SP"]) - np.asarray(P["WC"]))
    a = -a / np.linalg.norm(a)                         # outboard, (0, 1, 0) at zero toe
    return math.degrees(math.atan2(a[0], a[1]))


# ------------------------------------------------------------------ camber shims
def test_a_shim_moves_the_ball_joint_by_exactly_its_thickness_along_the_axis():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    for axis in (None, [0.0, 1.0, 0.0], [0.2, 1.0, -0.3]):
        # (re-assembled below: the ball joint lands on the arm d along the axis, wherever the axis points)
        adj = axle_adjusters({"adjusters": {"front": {"camber_shim": {"axis": axis}}}} if axis else {}, "front")
        a = shim_axis(hp, adj)
        for d in (1.0, -0.5, 2.4):
            b = upper_joint_on_arm(hp, adj, {"camber_shim_mm": d})
            assert np.linalg.norm(b - hp.points["UBJ"]) == pytest.approx(abs(d), abs=1e-12)
            assert np.allclose((b - hp.points["UBJ"]) / d, a, atol=1e-12)
            res = adjust_corner(hp, adj, {"camber_shim_mm": d})
            foot, e, _ = foot_on_axis(hp.points["UBJ"], hp.points["UF"], hp.points["UR"])
            r = res.points["UBJ"] - foot
            assert r @ e == pytest.approx((b - foot) @ e, abs=1e-8)
            assert np.linalg.norm(r) == pytest.approx(np.linalg.norm(b - foot), abs=1e-8)
    # the default axis: the wishbone's own outboard direction, square to its pivot axis
    foot, e, _ = foot_on_axis(hp.points["UBJ"], hp.points["UF"], hp.points["UR"])
    a0 = shim_axis(hp, axle_adjusters({}, "front"))
    assert abs(a0 @ e) < 1e-12 and np.allclose(a0, (hp.points["UBJ"] - foot) / np.linalg.norm(hp.points["UBJ"] - foot))


def test_shim_reassembly_keeps_every_link_and_matches_the_hand_camber():
    hp = planar()
    P0 = {k: np.asarray(v, float) for k, v in hp.points.items()}
    adj = axle_adjusters({}, "front")
    d = 1.5
    res = adjust_corner(hp, adj, {"camber_shim_mm": d})
    P = res.points
    # the ball joint sits d further out on the upper wishbone: its radius about UF-UR grows by d, plane unchanged
    foot, e, R0 = foot_on_axis(P0["UBJ"], P0["UF"], P0["UR"])
    r = P["UBJ"] - foot
    assert np.linalg.norm(r - (r @ e) * e) == pytest.approx(R0 + d, abs=1e-8) and abs(r @ e) < 1e-8
    # the upright is rigid, the lower wishbone, tie rod, pushrod and damper keep their lengths and positions
    for a, b in (("LBJ", "UBJ"), ("LBJ", "TRO"), ("UBJ", "TRO"), ("WC", "SP"), ("LBJ", "WC"), ("TRO", "TRI"), ("PO", "PI"),
                 ("RD", "DC")):
        assert np.linalg.norm(P[a] - P[b]) == pytest.approx(np.linalg.norm(P0[a] - P0[b]), abs=1e-8), (a, b)
    assert np.allclose(P["LBJ"], P0["LBJ"], atol=1e-8) and np.allclose(P["TRO"], P0["TRO"], atol=1e-8)
    # hand: in the plane x = 0 the ball joint lands where the arm circle (centre (300, 300), radius R0 + d) meets the
    # upright circle about LBJ; the upright turns about the x-line LBJ-TRO by the angle between the two positions
    L = np.linalg.norm(P0["UBJ"] - P0["LBJ"])
    c, Rn = np.array([300.0, 300.0]), R0 + d
    l0 = P0["LBJ"][1:]
    dd = np.linalg.norm(c - l0)
    t = (Rn ** 2 - L ** 2 + dd ** 2) / (2 * dd)
    h = math.sqrt(Rn ** 2 - t ** 2)
    m = c + t * (l0 - c) / dd
    perp = np.array([-(l0 - c)[1], (l0 - c)[0]]) / dd
    cand = [m + h * perp, m - h * perp]
    u = min(cand, key=lambda q: np.linalg.norm(q - P0["UBJ"][1:]))
    assert np.allclose(P["UBJ"][1:], u, atol=1e-7)
    turn = math.atan2(u[1] - l0[1], u[0] - l0[0]) - math.atan2(P0["UBJ"][2] - l0[1], P0["UBJ"][1] - l0[0])
    R = _rot([1.0, 0.0, 0.0], turn)
    for k in ("WC", "SP"):
        assert np.allclose(P[k], P0["LBJ"] + R @ (P0[k] - P0["LBJ"]), atol=1e-7), k
    base = corner_readouts(hp, base=hp)
    # top outboard positive: more shims push the top out
    assert res.readouts["camber_deg"] - base["camber_deg"] == pytest.approx(_camber(P) - _camber(P0), abs=1e-7)
    assert res.readouts["camber_deg"] - base["camber_deg"] == pytest.approx(math.degrees(-turn), abs=1e-7)
    assert res.readouts["camber_deg"] > base["camber_deg"]
    assert res.readouts["toe_deg"] == pytest.approx(base["toe_deg"], abs=1e-7)        # no steer: TRO stayed put
    assert res.readouts["damper_length_mm"] == pytest.approx(base["damper_length_mm"], abs=1e-8)


# ------------------------------------------------------------------ tie rod / toe link
@pytest.mark.parametrize("turns,pitch", [(1.0, 1.25), (-2.0, 1.0), (0.5, 1.5)])
def test_one_turn_changes_the_link_length_by_the_pitch(turns, pitch):
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    adj = axle_adjusters({"adjusters": {"front": {"toe_link": {"pitch_mm": pitch}}}}, "front")
    res = adjust_corner(hp, adj, {"toe_turns": turns})
    L0 = np.linalg.norm(hp.points["TRO"] - hp.points["TRI"])
    L = np.linalg.norm(res.points["TRO"] - res.points["TRI"])
    assert L - L0 == pytest.approx(turns * pitch, abs=1e-9)
    assert res.link_change_mm == {"TRO-TRI": pytest.approx(turns * pitch)}
    assert np.allclose(res.points["TRI"], hp.points["TRI"], atol=1e-12)           # the rack stays centred


def test_tie_rod_turns_rotate_the_upright_about_the_steering_axis_by_hand():
    from scipy.optimize import brentq
    hp = planar()
    P0 = {k: np.asarray(v, float) for k, v in hp.points.items()}
    adj = axle_adjusters({}, "front")
    res = adjust_corner(hp, adj, {"toe_turns": 1.0})
    k = P0["UBJ"] - P0["LBJ"]
    L0 = np.linalg.norm(P0["TRO"] - P0["TRI"])

    def g(ang):
        q = P0["LBJ"] + _rot(k, ang) @ (P0["TRO"] - P0["LBJ"])
        return np.linalg.norm(q - P0["TRI"]) - (L0 + 1.25)
    ang = brentq(g, -0.3, 0.3, xtol=1e-14)
    R = _rot(k, ang)
    for key in ("TRO", "WC", "SP", "LBJ", "UBJ"):
        assert np.allclose(res.points[key], P0["LBJ"] + R @ (P0[key] - P0["LBJ"]), atol=1e-7), key
    base = corner_readouts(hp, base=hp)
    assert res.readouts["toe_deg"] - base["toe_deg"] == pytest.approx(_toe(res.points) - _toe(P0), abs=1e-7)
    # a longer tie rod behind the axle pushes the back of the wheel out: toe in
    assert res.readouts["toe_deg"] > base["toe_deg"]


# ------------------------------------------------------------------ push / pullrod, caster spacers
def test_rod_turns_change_the_rod_length_and_raise_the_car_with_the_damper_held():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    adj = axle_adjusters({}, "front")
    base = corner_readouts(hp, base=hp)
    res = adjust_corner(hp, adj, {"rod_turns": 2.0})
    L0 = np.linalg.norm(hp.points["PO"] - hp.points["PI"])
    assert np.linalg.norm(res.points["PO"] - res.points["PI"]) - L0 == pytest.approx(2.5, abs=1e-9)
    assert np.linalg.norm(res.points["RD"] - res.points["DC"]) == pytest.approx(
        np.linalg.norm(hp.points["RD"] - hp.points["DC"]), abs=1e-9)                  # the spring as at CAD
    # a longer pushrod pushes the wheel down from the body: the body sits higher by the contact point's drop
    assert res.readouts["ride_height_mm"] > 0
    assert res.readouts["ride_height_mm"] == pytest.approx(-(res.readouts["contact_z_mm"] - base["contact_z_mm"]))


def test_caster_spacers_move_the_upper_wishbone_along_its_pivots_by_exactly_c():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    with pytest.raises(AlignmentError, match="no caster spacers"):
        adjust_corner(hp, axle_adjusters({}, "front"), {"caster_mm": 2.0})
    adj = axle_adjusters({"adjusters": {"front": {"caster": {"spacer_mm": 2.0}}}}, "front")
    res = adjust_corner(hp, adj, {"caster_mm": 3.0})
    e = hp.points["UR"] - hp.points["UF"]
    e = e / np.linalg.norm(e)
    fwd = e if e[0] > 0 else -e
    for k in ("UF", "UR"):
        assert np.allclose(res.points[k] - hp.points[k], 3.0 * fwd, atol=1e-12)
    # the ball joint keeps its place on the arm: same radius about the moved pivot axis
    _, _, r0 = foot_on_axis(hp.points["UBJ"], hp.points["UF"], hp.points["UR"])
    _, _, r1 = foot_on_axis(res.points["UBJ"], res.points["UF"], res.points["UR"])
    assert r1 == pytest.approx(r0, abs=1e-8)
    base = corner_readouts(hp, base=hp)
    assert res.readouts["caster_deg"] < base["caster_deg"]          # the top of the steering axis moved forward


# ------------------------------------------------------------------ target solves
@pytest.mark.parametrize("which", ["generic", "team"])
def test_camber_and_toe_targets_are_reached_within_0_005_deg(which):
    files = (GENERIC / "front.yaml", GENERIC / "rear.yaml") if which == "generic" else _team_files()
    for f, ax in zip(files, ("front", "rear")):
        hp = left(load_hardpoints(f))
        adj = axle_adjusters({}, ax)
        base = corner_readouts(hp, base=hp)
        want = {"camber_deg": base["camber_deg"] - 0.8, "toe_deg": base["toe_deg"] + 0.15}
        r = solve_targets(hp, adj, {}, want)
        got = adjust_corner(hp, adj, r["settings"]).readouts
        for k, v in want.items():
            assert abs(got[k] - v) < 0.005, (f, k, got[k], v)
        # camber alone
        r = solve_targets(hp, adj, {}, {"camber_deg": -2.0})
        assert abs(adjust_corner(hp, adj, r["settings"]).readouts["camber_deg"] + 2.0) < 0.005
        assert r["settings"]["toe_turns"] == 0.0 and r["settings"]["camber_shim_mm"] < 0


def test_ride_height_target_and_out_of_reach_targets():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    adj = axle_adjusters({}, "front")
    r = solve_targets(hp, adj, {}, {"ride_height_mm": -3.0})
    assert adjust_corner(hp, adj, r["settings"]).readouts["ride_height_mm"] == pytest.approx(-3.0, abs=1e-3)
    assert r["settings"]["rod_turns"] < 0
    with pytest.raises(AlignmentError, match="out of reach of the camber shims"):
        solve_targets(hp, adj, {}, {"camber_deg": -20.0})


# ------------------------------------------------------------------ garage units and schema
def test_garage_text():
    adj = axle_adjusters({}, "front")
    assert garage_text("camber_shim_mm", 2.4, adj) == "add 2 shims of 1.0 mm plus 0.40 mm"
    assert garage_text("camber_shim_mm", -1.0, adj) == "remove 1 shim of 1.0 mm"
    stack = axle_adjusters({"adjusters": {"front": {"camber_shim": {"stack_mm": 3.0, "shim_mm": 0.5}}}}, "front")
    assert garage_text("camber_shim_mm", -0.75, stack) == "stack 4 shims of 0.5 mm plus 0.25 mm (CAD 6 shims of 0.5 mm)"
    assert garage_text("camber_shim_mm", -4.0, stack).startswith("not possible")
    assert garage_text("toe_turns", 0.8, adj) == "lengthen 0.80 turns (+1.00 mm, about 5 flats)"
    assert garage_text("rod_turns", -0.05, adj) == "shorten 0.05 turns (-0.06 mm, less than a flat)"
    tb = axle_adjusters({"adjusters": {"front": {"toe_link": {"thread": "turnbuckle"}}}}, "front")
    assert garage_text("toe_turns", 0.8, tb) == "lengthen 0.80 turns (+2.00 mm, about 5 flats, turnbuckle)"
    assert garage_text("toe_turns", 0.0, adj) == "as CAD"


def test_schema_defaults_settings_and_validation():
    a = axle_adjusters({}, "rear")
    assert a["camber_shim"]["shim_mm"] == 1.0 and a["toe_link"]["pitch_mm"] == 1.25 and a["caster"] is None
    st = {"front": {"camber_shim_mm": 1.0}, "corners": {"FR": {"camber_shim_mm": 2.0, "toe_turns": 0.5}}}
    assert corner_settings(st, "FL") == {"camber_shim_mm": 1.0, "toe_turns": 0.0, "rod_turns": 0.0, "caster_mm": 0.0}
    assert corner_settings(st, "FR")["camber_shim_mm"] == 2.0 and corner_settings(st, "RL")["camber_shim_mm"] == 0.0
    assert validate_alignment({"active": "baseline", "setups": {"baseline": {}, "wet": st}}) == []
    bad = validate_alignment({"setups": {"x": {"front": {"camber": 1}}, "bad/name": {}}, "active": "nope",
                              "adjusters": {"front": {"toe_link": {"pitch_mm": -1}}}})
    joined = " ".join(bad)
    for word in ("unknown setting", "setup name", "active 'nope'", "positive number"):
        assert word in joined, (word, bad)


def test_non_wishbone_corners_are_refused_with_the_reason():
    hf = load_hardpoints(ROOT / "data" / "examples" / "macpherson_blundell_2_3_2.yaml")
    with pytest.raises(AlignmentError, match="double wishbone"):
        adjust_corner(left(hf), axle_adjusters({}, "front"), {"camber_shim_mm": 1.0})


def test_yaml_round_trip_of_the_block():
    blk = {"adjusters": {"front": {"camber_shim": {"shim_mm": 0.5, "stack_mm": 2.0}, "caster": {"spacer_mm": 2.0}}},
           "active": "wet", "setups": {"baseline": {}, "wet": {"front": {"camber_shim_mm": -1.0}, "note": "rain"}}}
    assert yaml.safe_load(yaml.safe_dump(blk)) == blk and validate_alignment(blk) == []
