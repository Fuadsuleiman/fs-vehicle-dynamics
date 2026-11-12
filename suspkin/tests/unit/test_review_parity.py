"""Regression tests for the independent parity review (docs/review_parity.md, F1 ... F14). Each test failed before
its fix (docs/build_notes_parity2.md lists the fix commit per finding)."""
from __future__ import annotations

import copy
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.forces.axle_loads import axle_loads
from suspkin.forces.structure import PatchLoad
from suspkin.topology.axle import axle_from_dict, build_axle, solve_axle

EX = os.path.join(ROOT, "data", "examples")


def _doc(name):
    with open(os.path.join(EX, name), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


# ------------------------------------------------------------------------------------------------ F1

def _hand_free_body(doc, fx, fz, ratio, sigma):
    """The whole live axle (housing, differential, shafts, wheels) as one rigid body at the design pose, written from
    the file's points alone. External loads: each tyre's force at its patch P = WC − R e_z (wheels upright at
    design), the propshaft torque on the pinion, and the four locator and two spring forces along their members.

    Propshaft (hand derivation): forward drive spins the wheels about +y; a forward patch force F_x needs a half-shaft
    torque T = +R F_x on each wheel about +y. The propshaft turns at i times the wheel speed and carries ΣT / i. With
    σ = +1 ("clockwise seen from the front": looking rearward, along −x, the shaft turns clockwise, so its spin vector
    is −x) the shaft delivers that torque along −x into the pinion: the axle gets m = −σ ΣT / i e_x.
    Returns {member: tension N} and m_x."""
    P = {k: np.asarray(v, float) for k, v in doc["points"].items()}
    R = float(doc["wheel"]["loaded_radius"])
    cols, names = [], []
    for lc in doc["topology"]["locators"]:
        a, c = P[lc["axle"]], P[lc["chassis"]]
        u = (c - a) / np.linalg.norm(c - a)                       # unit tension pulls the axle end to the chassis
        cols.append(np.concatenate([u, np.cross(a, u)]))
        names.append(f'{lc["type"]}_{lc["name"]}')
    for sp in doc["topology"]["springs"]:
        a, c = P[sp["axle"]], P[sp["chassis"]]
        u = (c - a) / np.linalg.norm(c - a)
        cols.append(np.concatenate([u, np.cross(a, u)]))
        names.append("spring_" + sp["name"])
    b = np.zeros(6)
    T = 0.0
    for s in ("L", "R"):
        Pp = P[f"WC_{s}"] - np.array([0.0, 0.0, R])
        F = np.array([fx, 0.0, fz])
        b -= np.concatenate([F, np.cross(Pp, F)])
        T += R * fx
    mx = -sigma * T / ratio if ratio else 0.0
    b -= np.concatenate([np.zeros(3), [mx, 0.0, 0.0]])
    N = np.linalg.solve(np.column_stack(cols), b)
    return dict(zip(names, N)), mx


@pytest.mark.parametrize("name", ("solid_axle_dixon_panhard.yaml", "solid_axle_dixon_four_link.yaml"))
@pytest.mark.parametrize("sigma", (1.0, -1.0))
def test_f1_live_axle_drive_torque_reaction_sign_against_a_hand_free_body(name, sigma):
    """F1 (High): the propshaft reaction had the opposite sign to its documented ``pinion_sense``. Against the hand
    free body above: every member force, the sign of the axle roll reaction m_x (−x for σ = +1 forward drive), and
    the left/right spring asymmetry it causes. The load case prescribes the tyre forces, so the springs must hold
    the propshaft couple: the springs push down on the axle at y = ±s/2, and a couple +M e_x from them needs
    ΔC_R − ΔC_L = M / s. For σ = +1 (m_x = −M) the RIGHT spring compression rises and the left one falls by
    M / s = 300 000 / 900 = 333.3 N each (s = 900 mm, the links carry none of it at design). In the whole car the
    body's opposite couple is shared by both axles' springs, so the rear tyres see the rest: the classic right-rear
    unloading (checked here as the sign of m_x)."""
    doc = _doc(name)
    m = build_axle(axle_from_dict(doc, name))
    pose = solve_axle(m)
    fx, fz, i = 2000.0, 3000.0, 4.0
    ld = {s: PatchLoad((fx, 0.0, fz), fx_drive=fx) for s in ("left", "right")}
    base = axle_loads(m, pose.q, ld)
    r = axle_loads(m, pose.q, ld, final_drive_ratio=i, pinion_sense=sigma)
    assert r.ok and base.ok
    ref, mx = _hand_free_body(doc, fx, fz, i, sigma)
    ref0, _ = _hand_free_body(doc, fx, fz, None, sigma)
    assert r.applied["propshaft_reaction_Nmm"] == pytest.approx(mx, rel=1e-9)
    assert np.sign(r.applied["propshaft_reaction_Nmm"]) == -sigma               # roll reaction about −σ x
    assert r.extras["propshaft_reaction_Nmm"] == r.applied["propshaft_reaction_Nmm"]
    assert mx == pytest.approx(-sigma * 2 * 300.0 * fx / i)
    got = {mf.name: mf.axial_N for mf in r.members}
    for k, v in ref.items():
        assert got[k] == pytest.approx(v, rel=1e-7, abs=1e-6), k
    for k, v in ref0.items():
        assert {mf.name: mf.axial_N for mf in base.members}[k] == pytest.approx(v, rel=1e-7, abs=1e-6), k
    comp = {mf.name: -mf.axial_N for mf in r.members if mf.body == "spring"}
    comp0 = {mf.name: -mf.axial_N for mf in base.members if mf.body == "spring"}
    dL, dR = comp["spring_L"] - comp0["spring_L"], comp["spring_R"] - comp0["spring_R"]
    assert np.sign(dR) == sigma and np.sign(dL) == -sigma           # σ = +1: right spring compression rises
    assert dR == pytest.approx(sigma * 300000.0 / 900.0, rel=1e-9)
    assert dL == pytest.approx(-dR, rel=1e-9)


# ------------------------------------------------------------------------------------------------ F2, F3

def _corner(name):
    from suspkin.model import build_corner, load_hardpoints
    return build_corner(next(iter(load_hardpoints(os.path.join(EX, name)).corners.values())))


def _bar(D, attach, lever=150.0):
    from suspkin.arb.model import ARBSpec, BarStiffness
    D = np.asarray(D, float)
    return ARBSpec("u_bar", D, D + [0.0, 0.0, 150.0], D + [lever, 0.0, 150.0], D + [lever, -300.0, 150.0],
                   BarStiffness(1e6, "test"), attach)


@pytest.mark.parametrize("name,attach", [
    ("double_wishbone_direct_acting.yaml", "arm"), ("double_wishbone_direct_acting.yaml", "strut"),
    ("double_wishbone_direct_acting.yaml", "knuckle"), ("macpherson_blundell_2_3_2.yaml", "arm"),
    ("multilink_four_link.yaml", "arm"), ("multilink_four_link.yaml", "strut"),
    ("trailing_arm_dixon.yaml", "strut"), ("trailing_arm_dixon.yaml", "knuckle")])
def test_f2_carrier_alias_on_the_wrong_topology_is_refused_by_name(name, attach):
    """F2: 'arm' (a trailing arm), 'strut' / 'knuckle' (MacPherson) used to resolve silently to the wheel carrier on any
    topology; now refused, naming the corner's real bodies."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.model.corner import TopologyNotSupported
    m = _corner(name)
    spec = _bar(m.system.all_points(m.q0)["WC"] + [0.0, -100.0, 0.0], attach)
    with pytest.raises(TopologyNotSupported, match=f"attach: '{attach}' means") as ei:
        lever_state(spec, m, m.q0)
    assert "upright" in str(ei.value) and "points:A,B,C" in str(ei.value)
    if name.startswith("double_wishbone"):
        assert "lower_wishbone" in str(ei.value) and "'arm'" not in str(ei.value).split("bodies are")[1]


@pytest.mark.parametrize("name,attach,body", [
    ("macpherson_blundell_2_3_2.yaml", "strut", "carrier"), ("macpherson_blundell_2_3_2.yaml", "knuckle", "carrier"),
    ("macpherson_blundell_2_3_2.yaml", "lower_arm", "lower_arm"), ("trailing_arm_dixon.yaml", "arm", "carrier"),
    ("semi_trailing_arm_dixon.yaml", "arm", "carrier"), ("multilink_four_link.yaml", "arm_A1", "arm_A1"),
    ("double_wishbone_direct_acting.yaml", "lower_wishbone", "lower_wishbone")])
def test_f2_attachment_resolves_to_the_named_body(name, attach, body):
    """The resolved three points belong to the named body: the alias on its own topology is the carrier, an arm
    name is that arm (its moving point and two pivots)."""
    from suspkin.arb.kinematics import _rigid_bodies, attachment_points
    m = _corner(name)
    pts = attachment_points(attach, m)
    assert set(pts) <= _rigid_bodies(m)[body]


def test_f2_points_on_two_bodies_are_refused():
    from suspkin.arb.kinematics import attachment_points
    from suspkin.model.corner import TopologyNotSupported
    m = _corner("macpherson_blundell_2_3_2.yaml")
    with pytest.raises(TopologyNotSupported, match="not on one rigid body"):
        attachment_points("points:LF,TRO,WC", m)


def _twist_beam_closed_form(doc, D, r):
    """Twist-beam ARB in roll, by hand. In pure roll each half turns about its bush → shear-centre axis (the
    semi-trailing-arm equivalence, D48): half L turns about e = (S − B_L)/|S − B_L| through B_L. The roll driver is
    z_L − z_R of the wheel centres, so per unit driver the left wheel centre rises by ½: ω = ½ / (e × (WC_L − B_L))_z,
    and the left drop-link point rises by v_D = ω (e × (D − B_L))_z; the right half mirrors it (−v_D).
    The bar (lever radius r along +x from the drop link, bar axis along −y on the left half, vertical drop link):
    θ_L' = −v_D / r on the left template and θ_R' = −v_D / r on the mirrored right half, so θ_tw = θ_L + θ_R changes
    by −2 v_D / r per unit driver; body roll per unit driver is dφ = −1 / T_wc. Hence
    dθ_tw/dφ = 2 v_D T_wc / r and K_φ = K (dθ_tw/dφ)²."""
    P = {k: np.asarray(v, float) for k, v in doc["points"].items()}
    B, S, WC = P["B_L"], P["S"], P["WC_L"]
    e = (S - B) / np.linalg.norm(S - B)
    w = 0.5 / np.cross(e, WC - B)[2]
    vD = w * np.cross(e, D - B)[2]
    T = 2.0 * WC[1]
    return 2.0 * vD * T / r


def test_f3_twist_beam_arb_points_use_the_correct_half_closed_form_roll_stiffness():
    """F3: the right drop link of a 'points:A,B,C' bar on a twist beam used to stay rigid to the LEFT half (K_φ about
    4x off with ok = 1). Now the attachment is mirrored onto the right half; dθ_tw/dφ and K_φ match the closed form,
    the two drop-link points mirror each other in roll (v_D,z left = −right), and heave gives no twist."""
    from suspkin.arb.kinematics import axle_level_arb, lever_state, mirrored_spec
    doc = _doc("twist_beam.yaml")
    m = build_axle(axle_from_dict(doc, "twist_beam.yaml"))
    D = np.asarray(doc["points"]["SS_L"], float) + [60.0, 0.0, 0.0]
    r = 150.0
    spec = _bar(D, "points:WC_L,SP_L,SS_L", lever=r)    # bar axis r ahead of the lever end: ρ = −r e_x
    pose = solve_axle(m)
    rspec = mirrored_spec(spec, m)
    assert rspec.attach == "points:WC_R,SP_R,SS_R"
    left = lever_state(spec, m, pose.q, pose.qd["roll"])
    right = lever_state(rspec, m, pose.q, pose.qd["roll"])
    assert left.v_D[2] == pytest.approx(-right.v_D[2], rel=1e-9)
    a = axle_level_arb(spec, m, pose)
    ref = _twist_beam_closed_form(doc, D, r)
    assert a["ok"] == 1.0
    assert a["twist_per_roll"] == pytest.approx(ref, rel=1e-9)
    assert a["k_phi_Nmm_per_rad"] == pytest.approx(1e6 * ref ** 2, rel=1e-9)
    assert abs(a["twist_per_heave_rad_per_mm"]) < 1e-12
    h = 0.01                                           # and a central difference of the solved twist
    tp = axle_level_arb(spec, m, solve_axle(m, roll_deg=h))["twist_rad"]
    tm = axle_level_arb(spec, m, solve_axle(m, roll_deg=-h))["twist_rad"]
    assert a["twist_per_roll"] == pytest.approx((tp - tm) / (2 * np.radians(h)), rel=1e-6)


def test_f3_twist_beam_arb_points_without_a_mirror_or_across_halves_are_refused():
    from suspkin.arb.kinematics import axle_level_arb
    from suspkin.model.corner import TopologyNotSupported
    doc = _doc("twist_beam.yaml")
    m = build_axle(axle_from_dict(doc, "twist_beam.yaml"))
    D = np.asarray(doc["points"]["SS_L"], float)
    with pytest.raises(TopologyNotSupported, match="not all on one body|not on one rigid body"):
        axle_level_arb(_bar(D, "points:WC_L,WC_R,SS_L"), m, solve_axle(m))


# ------------------------------------------------------------------------------------------------ F4

def _axle_with_bar(name="solid_axle_dixon_panhard.yaml", k_Nm_deg=400.0):
    doc = _doc(name)
    P = doc["points"]
    D = (np.asarray(P["SS_L"], float) + [150.0, 0.0, 0.0]).tolist()
    r = 150.0
    doc["arb"] = {"type": "u_bar", "points": {"rocker_end": D, "lever_end": [D[0], D[1], D[2] + 150.0],
                                              "junction": [D[0] + r, D[1], D[2] + 150.0],
                                              "bearing": [D[0] + r, D[1] - 300.0, D[2] + 150.0]},
                  "stiffness": {"at_bar_Nm_per_deg": k_Nm_deg}}
    return doc, D, r


def test_f4_axle_file_arb_enters_the_roll_stiffness_and_the_mixed_roll_split(tmp_path):
    """F4: an axle-level end never included its ARB. With an ``arb`` block the axle's K_φ = springs + K_bar
    (2 y_D / r)² (closed form at design for a vertical drop link on a horizontal lever, review test of the parity
    phase), and ``mixed_roll_split`` sees it."""
    from suspkin.arb.model import NMDEG_TO_NMMRAD
    from suspkin.forces.axle_loads import axle_from_axle_file
    from suspkin.forces.cases import vehicle_from
    from suspkin.vehicle.axle_end import mixed_roll_split
    doc, D, r = _axle_with_bar()
    doc["vehicle"] = {"spring_rate_N_per_mm": 40.0}
    p0 = tmp_path / "plain.yaml"
    d0 = dict(doc)
    d0.pop("arb")
    p0.write_text(yaml.safe_dump(d0), encoding="utf-8")
    p1 = tmp_path / "bar.yaml"
    p1.write_text(yaml.safe_dump(doc), encoding="utf-8")
    a0, a1 = axle_from_axle_file(str(p0)), axle_from_axle_file(str(p1))
    K = 400.0 * NMDEG_TO_NMMRAD
    k_bar = K * (2.0 * D[1] / r) ** 2
    assert a1.arb_roll_stiffness_Nmm_per_rad == pytest.approx(k_bar, rel=1e-9)
    assert a1.roll_stiffness_Nmm_per_rad == pytest.approx(a0.roll_stiffness_Nmm_per_rad + k_bar, rel=1e-9)
    front = copy.copy(a0)
    front.name = "front"
    v = vehicle_from({"mass_kg": 1400.0, "cg_height_mm": 550.0, "front_weight_fraction": 0.5, "mu": 1.0,
                      "wheelbase_mm": 2600.0, "unsprung_mass_front_kg": 40.0, "unsprung_mass_rear_kg": 60.0},
                     {"front": front, "rear": a1})
    s0 = mixed_roll_split(front, a0, v)
    s1 = mixed_roll_split(front, a1, v)
    assert s1["k_phi_rear_Nmm_per_rad"] == pytest.approx(s0["k_phi_rear_Nmm_per_rad"] + k_bar, rel=1e-9)
    assert s1["front_share_pct"] < s0["front_share_pct"]


@pytest.mark.parametrize("roll", (2.0, -1.5))
def test_f4_axle_arb_drop_link_loads_by_virtual_work(roll):
    """The bar's drop-link forces act on the axle: at a rolled pose with no tyre load the locked springs hold the
    bar alone, Σ F_s (−∂ℓ_s/∂v) = −K θ_tw ∂θ_tw/∂v (virtual work of ½ K θ_tw²) for v = heave and roll; the whole
    axle balances with the bar's reactions as chassis pickups."""
    from suspkin.arb.kinematics import axle_level_arb
    doc, _, _ = _axle_with_bar()
    m = build_axle(axle_from_dict(doc, "bar"))
    pose = solve_axle(m, roll_deg=roll)
    r = axle_loads(m, pose.q, {})
    assert r.ok, r.message
    a = axle_level_arb(m.hardpoints.arb, m, pose)
    K = m.hardpoints.arb.stiffness.k_Nmm_per_rad
    dphi = -1.0 / m.track_wc
    rates = {"heave": a["twist_per_heave_rad_per_mm"], "roll": a["twist_per_roll"] * dphi}
    for col in ("heave", "roll"):
        lhs = sum(-mf.axial_N * -float(pose.qd[col][m.system.index(m.springs[mf.name.split("_", 1)[1]])])
                  for mf in r.members if mf.body == "spring")
        assert lhs == pytest.approx(-K * a["twist_rad"] * rates[col], rel=1e-7, abs=1e-6)
    assert max(max(v) for v in r.equilibrium.values()) < 1e-10
    assert abs(r.extras["arb_droplink_left_N"]) > 1.0 and np.sign(r.extras["arb_droplink_left_N"]) == \
        -np.sign(r.extras["arb_droplink_right_N"])
    assert {p.point for p in r.pickups["truss"]} >= {"arb_lever_left", "arb_lever_right"}


def test_f4_axle_arb_block_errors_are_named():
    from suspkin.topology.axle import AxleError
    doc, _, _ = _axle_with_bar("twist_beam.yaml")
    with pytest.raises(AxleError, match="points:A,B,C"):
        axle_from_dict(doc, "tb")
    doc["arb"]["attach"] = "points:WC_L,SP_L,NOPE"
    with pytest.raises(AxleError, match="NOPE"):
        axle_from_dict(doc, "tb")
    doc, _, _ = _axle_with_bar()
    doc["arb"]["stiffness"] = {"at_wheels_Nm_per_deg": 300.0}
    with pytest.raises(AxleError, match="at_bar_Nm_per_deg"):
        axle_from_dict(doc, "x")


# ------------------------------------------------------------------------------------------------ F6

def test_f6_leaf_counts_follow_the_standard_form_master_in_the_graduated_group():
    """F6: the standard (Bhandari §10.17 / Shigley) form counts the master leaf in the graduated group, n_f the EXTRA
    full-length leaves. "Master + 1 extra full + 3 graduated" is n_f = 1, n_g = 4: 3·1 + 2·4 = 11; the old reading
    (master as a full leaf: 3·2 + 2·3 = 12) overstated the rate by 12/11. Hand value for L 1000, b 50, t 8, E 206 000:
    k = 4 E b t³ · 11 / (3 L³)."""
    from suspkin.topology.stiffness import leaf_rate
    spec = {"span_mm": 1000.0, "width_mm": 50.0, "thickness_mm": 8.0, "extra_full_leaves": 1,
            "graduated_leaves_incl_master": 4}
    k = leaf_rate(spec).value
    assert k == pytest.approx(4 * 206000.0 * 50.0 * 512.0 * 11 / (3 * 1e9), rel=1e-12)
    assert k == pytest.approx(77.346133333, rel=1e-9)            # N/mm
    # a single master leaf alone is a uniform-strength plate of one leaf: 2 n_g = 2
    one = leaf_rate({**spec, "extra_full_leaves": 0, "graduated_leaves_incl_master": 1}).value
    assert one == pytest.approx(k * 2 / 11, rel=1e-12)


def test_f6_leaf_clamp_length_shortens_the_effective_span():
    """Optional U-bolt clamp: L_e = L − f_c l_c (default f_c = 2/3), k ∝ 1 / L_e³."""
    from suspkin.topology.stiffness import leaf_rate
    base = {"span_mm": 1200.0, "width_mm": 60.0, "thickness_mm": 7.0, "extra_full_leaves": 2,
            "graduated_leaves_incl_master": 3}
    k0 = leaf_rate(base).value
    k1 = leaf_rate({**base, "clamp_length_mm": 90.0}).value
    k2 = leaf_rate({**base, "clamp_length_mm": 90.0, "clamp_factor": 1.0}).value
    assert k1 == pytest.approx(k0 * (1200.0 / 1140.0) ** 3, rel=1e-12)
    assert k2 == pytest.approx(k0 * (1200.0 / 1110.0) ** 3, rel=1e-12)


@pytest.mark.parametrize("bad,match", [
    ({"full_leaves": 2, "graduated_leaves": 3}, "ambiguous"),
    ({"graduated_leaves_incl_master": 0}, ">= 1"),
    ({"graduated_leaves_incl_master": 2.5}, "whole number"),
    ({"graduated_leaves_incl_master": 3, "extra_full_leaves": -1}, ">= 0"),
    ({"graduated_leaves_incl_master": 3, "leaves": 4}, "unknown keys"),
    ({"extra_full_leaves": 2}, "graduated_leaves_incl_master is required"),
    ({"graduated_leaves_incl_master": 3, "clamp_length_mm": 2000.0}, "no effective span"),
])
def test_f6_leaf_inputs_are_validated(bad, match):
    from suspkin.topology.stiffness import StiffnessSpecError, leaf_rate
    with pytest.raises(StiffnessSpecError, match=match):
        leaf_rate({"span_mm": 1200.0, "width_mm": 60.0, "thickness_mm": 7.0, **bad})


# ------------------------------------------------------------------------------------------------ F7

ULM_F = os.path.join(ROOT, "data", "ulm019_front.yaml")


def _ulm_front_model():
    from suspkin.model import build_corner, load_hardpoints
    return build_corner(load_hardpoints(ULM_F).corners["FL"])


def test_f7_pair_distances_and_build_scene_never_use_a_silent_generic_rim():
    """F7: ``pair_distances`` / ``build_scene`` with the default envelope used the generic 13 in rim on a corner with
    no wheel spec (ULM019). Now the scene has no rim, no ~rim pair, and a pair that names the rim is a named input
    error."""
    from suspkin.clearance import load_envelope, pair_distances
    from suspkin.clearance.check import RimNotChecked
    from suspkin.clearance.scene import Pair, build_scene
    m = _ulm_front_model()
    env = load_envelope(None)
    assert "rim" not in {it.name for it in build_scene(m, m.q0, env)}
    d = pair_distances(m, m.q0, env)
    assert d and not [k for k in d if "rim" in k.split("~")]
    with pytest.raises(RimNotChecked, match="needs a rim: the corner has no wheel spec"):
        pair_distances(m, m.q0, env, [Pair("rod_end_TRO", "rim")])


def test_f7_the_rim_comes_from_the_wheel_spec_in_pair_distances():
    """With a wheel spec the API uses the car's rim: a 10 in rim on the generic FS car is closer to the links than
    the 13 in one (the same pair, a different number), and equals an envelope that names that rim explicitly."""
    from suspkin.clearance import envelope_from_dict, load_envelope, pair_distances
    from suspkin.model import build_corner, load_hardpoints_dict
    doc = _fs_front()
    m13 = build_corner(next(iter(load_hardpoints_dict(doc).corners.values())))
    doc["corners"][0]["wheel"]["rim_preset"] = "fs_10in"
    m10 = build_corner(next(iter(load_hardpoints_dict(doc).corners.values())))
    env = load_envelope(None)
    d13, d10 = pair_distances(m13, m13.q0, env), pair_distances(m10, m10.q0, env)
    k = "tie_rod~rim"
    assert d10[k][0] < d13[k][0] - 5.0
    named = envelope_from_dict({"schema": "suspkin.envelope/1", "rim": {"preset": "fs_10in"}})
    assert pair_distances(m13, m13.q0, named)[k][0] == pytest.approx(d10[k][0], abs=1e-9)


def _fs_front():
    with open(os.path.join(EX, "generic_fs_car", "front.yaml"), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def test_f7_design_min_clearance_to_the_rim_without_a_wheel_spec_is_a_named_input_error(tmp_path):
    """F7: ``min_clearance: rod_end_TRO~rim`` on ULM019 (no wheel spec) gave a bare KeyError ('input error:
    'rod_end_TRO~rim''). Now a DesignInputError says that the pair needs a rim, and the CLI prints it."""
    import subprocess
    import sys

    from suspkin.design import load_problem
    from suspkin.design.problem import DesignInputError
    prob = {"schema": "suspkin.design/1", "hardpoints": ULM_F, "corner": "FL",
            "variables": {"F11": {"z": [-5, 5]}},
            "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-10, 0, 10]}, "values": "hold"}],
            "constraints": [{"type": "min_clearance", "pair": "rod_end_TRO~rim", "min": 3.0}]}
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump(prob), encoding="utf-8")
    with pytest.raises(DesignInputError, match="needs a rim: the corner has no wheel spec"):
        load_problem(p)
    r = subprocess.run([sys.executable, "-m", "suspkin", "design", str(p)], capture_output=True, text=True, cwd=ROOT, encoding="utf-8")
    assert r.returncode != 0 and "needs a rim" in (r.stdout + r.stderr)


# ------------------------------------------------------------------------------------------------ F8

@pytest.mark.parametrize("topology", ["macpherson", "multilink", "trailing_arm", "semi_trailing_arm"])
def test_f8_every_remedy_names_the_topologys_own_parts(topology):
    """F8: the bump-steer remedy said "inner tie-rod (rack) point" on trailing arms (no tie rod), and a trailing arm's
    swing-arm remedy fell back to the double-wishbone "upper/lower arm length ratio". No remedy of a non-double-
    wishbone corner may now name double-wishbone parts; trailing arms never name a tie rod."""
    from types import SimpleNamespace

    from suspkin.diagnostics.checks import REMEDIES, remedies
    ctx = SimpleNamespace(hp=SimpleNamespace(topology=SimpleNamespace(suspension=topology)))
    for key in REMEDIES:
        text = " ".join(remedies(ctx, key)).lower()
        assert "upper/lower arm" not in text and "rocker" not in text and "wishbone" not in text, (key, text)
        if topology.endswith("trailing_arm"):
            assert "tie-rod (rack)" not in text and "inner tie-rod" not in text, (key, text)
    if topology.endswith("trailing_arm"):
        assert "pivot axis" in " ".join(remedies(ctx, "bump_steer"))
        assert "pivot axis" in " ".join(remedies(ctx, "swing_arm")) or "P1" in " ".join(remedies(ctx, "swing_arm"))


def test_f8_semi_trailing_bump_steer_finding_names_the_pivot_axis():
    """End to end: a semi-trailing arm with its axis swept hard steers in bump; the finding's remedy names the pivot
    axis, not a tie rod."""
    from suspkin.diagnostics import diagnose_file
    from suspkin.model import load_hardpoints_dict
    d = _doc("semi_trailing_arm_dixon.yaml")
    rep = diagnose_file(load_hardpoints_dict(d), only=["steering.bump_steer"], preset="fs")
    hits = [f for f in rep.findings if f.id == "steering.bump_steer"]
    assert hits, rep.skipped
    text = " ".join(hits[0].remedies)
    assert "pivot axis" in text and "tie-rod (rack)" not in text


# ------------------------------------------------------------------------------------------------ F9

def _cases(pose="deflected"):
    from suspkin.forces.cases import cases_from_dict
    return cases_from_dict({"schema": "suspkin.loadcases/1", "vehicle": {
        "mass_kg": 1400.0, "cg_height_mm": 550.0, "front_weight_fraction": 0.55, "mu": 1.0, "wheelbase_mm": 2600,
        "track_front_mm": 1500, "roll_stiffness_front": 4e7, "rc_height_front_mm": 80, "unsprung_mass_front_kg": 40,
        "unsprung_mass_rear_kg": 60, "unsprung_cg_front_mm": 300, "track_rear_mm": 1500, "roll_stiffness_rear": 4e7,
        "rc_height_rear_mm": 80, "unsprung_cg_rear_mm": 300},
        "cases": [{"name": "bump", "vertical_g": 2.5, "pose": pose}]})


def test_f9_deflected_axle_case_without_spring_rates_names_the_missing_rates(tmp_path):
    """F9: every axle example with the deflected case failed with only "pose did not solve (INPUT_OUT_OF_RANGE)";
    the cause is the missing spring rate. The message now names the springs and the key to set."""
    from suspkin.forces.axle_loads import axle_from_axle_file
    from suspkin.forces.cases import run_cases, vehicle_from
    p = tmp_path / "a.yaml"
    p.write_text(yaml.safe_dump(_doc("solid_axle_dixon_panhard.yaml")), encoding="utf-8")
    a = axle_from_axle_file(str(p))
    cf = _cases()
    run = run_cases({"rear": a}, vehicle_from(cf.vehicle, {"rear": a}), cf.cases, None)
    assert run.failed
    msg = run.failed[0].loads.message
    assert "spring rate" in msg and "['L', 'R']" in msg and "spring_rate_N_per_mm" in msg


def test_f9_deflected_corner_case_without_a_spring_rate_names_it():
    from suspkin.forces.cases import axle_from_file, run_cases, vehicle_from
    from suspkin.model import load_hardpoints_dict
    d = _fs_front()
    d["vehicle"].pop("spring_rate_N_per_mm")
    a = axle_from_file(load_hardpoints_dict(d))
    cf = _cases()
    run = run_cases({"front": a}, vehicle_from(cf.vehicle, {"front": a}), cf.cases, None)
    assert run.failed and all("needs the spring rate" in r.loads.message for r in run.failed)


# ------------------------------------------------------------------------------------------------ F10

def test_f10_mixed_roll_split_applies_the_s05_stiffness_margin_rule(tmp_path):
    """F10: s05 requires the margin K_φ/(W_s h₂) with the gradient, no gradient at a margin <= 1 and a warning below 2.
    A double-wishbone front with a Panhard rear, the two roll stiffnesses scaled to margins 5 (no warning), 1.5
    (warning; gradient W_s h₂/(K − W_s h₂) = 1/(1.5 − 1) = 2 rad/g) and 0.8 (no gradient)."""
    import math

    from suspkin.forces.axle_loads import axle_from_axle_file
    from suspkin.forces.cases import axle_from_file, vehicle_from
    from suspkin.model import load_hardpoints_dict
    from suspkin.vehicle.axle_end import mixed_roll_split
    F = axle_from_file(load_hardpoints_dict(_fs_front()))
    rd = _doc("solid_axle_dixon_panhard.yaml")
    rd["vehicle"] = {"spring_rate_N_per_mm": 35.0}
    p = tmp_path / "rear.yaml"
    p.write_text(yaml.safe_dump(rd), encoding="utf-8")
    R = axle_from_axle_file(str(p))
    v = vehicle_from({"mass_kg": 1200.0, "cg_height_mm": 520.0, "front_weight_fraction": 0.6, "wheelbase_mm": 2600.0,
                      "unsprung_mass_front_kg": 40.0, "unsprung_mass_rear_kg": 45.0, "category": "road"},
                     {"front": F, "rear": R})
    Wh2 = v.sprung_mass_kg * 9.81 * mixed_roll_split(F, R, v)["h2_mm"]
    out = {}
    for m in (5.0, 1.5, 0.8):
        f, r = copy.copy(F), copy.copy(R)
        f.roll_stiffness_Nmm_per_rad = r.roll_stiffness_Nmm_per_rad = 0.5 * m * Wh2
        out[m] = mixed_roll_split(f, r, v)
    assert out[5.0]["stiffness_margin"] == pytest.approx(5.0, rel=1e-12) and not out[5.0]["warnings"]
    assert out[1.5]["stiffness_margin"] == pytest.approx(1.5, rel=1e-12) and "< 2" in out[1.5]["warnings"][0]
    assert out[1.5]["roll_gradient_suspension_deg_per_g"] == pytest.approx(math.degrees(2.0), rel=1e-12)
    assert math.isnan(out[0.8]["roll_gradient_suspension_deg_per_g"]) and "<= 1" in out[0.8]["warnings"][0]


# ------------------------------------------------------------------------------------------------ F11

def test_f11_watts_linkage_against_a_hand_free_body():
    """F11: the Watt's linkage had no independent free-body test. The axle with its crank as one body (6 equations)
    plus the crank's moment balance about its pivot axis (the crank turns freely on the axle: Σ (WE_i − WB) × N_i û_i
    · a = 0), solved for the 3 links, the 2 Watt's rods and the 2 springs (7 × 7) from the file's points at design;
    tyre forces at P = WC − R e_z (brake on the housing, so the whole patch wrench acts on the axle)."""
    doc = _doc("solid_axle_watts.yaml")
    P = {k: np.asarray(v, float) for k, v in doc["points"].items()}
    m = build_axle(axle_from_dict(doc, "watts"))
    ld = {"left": PatchLoad((-800.0, 1400.0, 3600.0), fx_brake=-800.0, body_force=(0.0, 0.0, -300.0)),
          "right": PatchLoad((-600.0, 900.0, 2400.0), fx_brake=-600.0, body_force=(0.0, 0.0, -300.0))}
    r = axle_loads(m, solve_axle(m).q, ld)
    assert r.ok
    top = doc["topology"]
    w = next(lc for lc in top["locators"] if lc["type"] == "watts")
    a = np.asarray(w["pivot_axis"], float) / np.linalg.norm(w["pivot_axis"])
    members = [(f"link_{lc['name']}", lc["axle"], lc["chassis"]) for lc in top["locators"] if lc["type"] == "link"]
    members += [(f"watts_rod_{c}", e, c) for e, c in zip(w["ends"], w["chassis"])]
    members += [(f"spring_{s['name']}", s["axle"], s["chassis"]) for s in top["springs"]]
    A = np.zeros((7, 7))
    for j, (_, e, c) in enumerate(members):
        u = (P[c] - P[e]) / np.linalg.norm(P[c] - P[e])            # unit tension on the axle / crank end
        A[:3, j], A[3:6, j] = u, np.cross(P[e], u)
        if e in w["ends"]:
            A[6, j] = float(np.cross(P[e] - P[w["pivot"]], u) @ a)
    b = np.zeros(7)
    R = float(doc["wheel"]["loaded_radius"])
    for s, sd in (("left", "L"), ("right", "R")):
        C = P[f"WC_{sd}"]
        Pp = C - np.array([0.0, 0.0, R])
        F, Fb = np.asarray(ld[s].force), np.asarray(ld[s].body_force)
        b[:6] -= np.concatenate([F + Fb, np.cross(Pp, F) + np.cross(C, Fb)])
    N = np.linalg.solve(A, b)
    got = {mf.name: mf.axial_N for mf in r.members}
    for (name, _, _), n in zip(members, N):
        assert got[name] == pytest.approx(n, rel=1e-8, abs=1e-6), name
    assert N[3] == pytest.approx(-N[4], rel=1e-9)                 # a symmetric crank: equal and opposite rods


# ------------------------------------------------------------------------------------------------ F13

def test_f13_template_does_not_set_the_category_silently(tmp_path):
    """F13: ``template`` wrote ``vehicle.category: fs`` into every file, so a road car got μ 1.7 unless edited. Now the
    category is null unless chosen (``--category``), the file says to choose it, a cases run without μ is refused
    clearly, and the checker says that it used the default preset."""
    import subprocess
    import sys

    from suspkin.diagnostics import diagnose_file
    from suspkin.io.templates import write_template
    from suspkin.model import load_hardpoints
    p = write_template(tmp_path / "t.yaml", "macpherson")
    txt = p.read_text(encoding="utf-8")
    doc = yaml.safe_load(txt)
    assert doc["vehicle"]["category"] is None and "CHOOSE fs | club_race | road" in txt
    q = write_template(tmp_path / "r.yaml", "macpherson", category="road")
    assert yaml.safe_load(q.read_text(encoding="utf-8"))["vehicle"]["category"] == "road"
    with pytest.raises(ValueError, match="category"):
        write_template(tmp_path / "x.yaml", "macpherson", category="fsae")
    rep = diagnose_file(load_hardpoints(p), only=["geometry.kpi"])
    assert rep.meta["preset"] == "fs" and rep.meta["preset_source"].startswith("default fs")
    assert "default fs" in rep.table() and "default fs" in rep.to_markdown()
    r = subprocess.run([sys.executable, "-m", "suspkin", "template", "macpherson", "--out", str(tmp_path / "c.yaml"),
                        "--category", "club_race"], capture_output=True, text=True, cwd=ROOT, encoding="utf-8")
    assert r.returncode == 0 and yaml.safe_load((tmp_path / "c.yaml").read_text(encoding="utf-8"))["vehicle"]["category"] == "club_race"
    from suspkin.forces.cases import LoadCaseError, axle_from_file, vehicle_from
    a = axle_from_file(load_hardpoints(p), spring_rate=30.0)
    with pytest.raises(LoadCaseError, match="no tyre friction mu"):
        vehicle_from({k: v for k, v in _cases().vehicle.items() if k != "mu"}, {"front": a})


# ------------------------------------------------------------------------------------------------ F14

def test_f14_non_numeric_axle_point_is_reported_once():
    """F14 (#14 follow-on): a non-numeric axle point gave "must be a finite 3-vector" AND a spurious "point 'P1' is
    not in points"."""
    from suspkin.topology.axle import AxleError
    d = _doc("solid_axle_dixon_panhard.yaml")
    d["points"]["P1"] = ["a", 0, 0]
    with pytest.raises(AxleError) as ei:
        axle_from_dict(d, "x")
    msg = str(ei.value)
    assert "P1 must be a finite 3-vector" in msg and "'P1' is not in points" not in msg


def test_f14_strut_bending_is_labelled_at_sl_and_the_spring_is_coaxial():
    from suspkin.forces import generic
    doc = generic.__doc__
    assert "at whatever point SL is" in doc and "coaxial" in doc
