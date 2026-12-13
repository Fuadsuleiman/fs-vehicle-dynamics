"""Loads / FEA on every corner topology (docs/build_notes_parity.md §1): ``forces.corner_loads`` dispatches a
non-double-wishbone corner to ``forces.generic`` (the topology's own constraint system with the spring and rack
locked, s09). References:

* Blundell §4.10 written as a multilink (two A-arms + toe link, strut on the upper arm) against the MSC.ADAMS column
  of Table 4.14 (spherical + inline split) and the s09 truss split of the lower arm: a textbook case, independent of
  the double-wishbone structure code;
* a MacPherson knuckle free body solved here from the hardpoints alone (6 × 6 rigid-body equilibrium: lower-arm force
  in the arm plane, tie-rod axial force, spherical top-mount force), for the strut force, the strut side load and the
  pickups;
* virtual work (s09: F_s = f·v_P / MR) and virtual power for the rack force, on every topology with a spring;
* global and carrier equilibrium on random loads, both sides; the left/right mirror.
"""
from __future__ import annotations

import os

import numpy as np
import pytest
from conftest import REF, ROOT, load_yaml

from suspkin.forces.structure import PatchLoad, corner_loads
from suspkin.model import build_corner, load_hardpoints
from suspkin.model.corner import TopologyNotSupported
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.wheel import contact_point_disc, spin_axis
from suspkin.status import Status
from suspkin.topology.forces import point_map

EX = os.path.join(ROOT, "data", "examples")
ADAMS = load_yaml(os.path.join(REF, "blundell_4_10_adams_loads.yaml"))
SPRUNG = ("macpherson_blundell_2_3_2.yaml", "macpherson_dixon_strut_2d.yaml", "multilink_blundell_4_10_two_arms.yaml",
          "multilink_four_link.yaml", "trailing_arm_dixon.yaml")


def _corner(name, cid=None):
    hf = load_hardpoints(os.path.join(EX, name))
    return hf.corners[cid] if cid else next(iter(hf.corners.values()))


@pytest.fixture(scope="module")
def blu_ml():
    m = build_corner(_corner("multilink_blundell_4_10_two_arms.yaml"))
    return m, corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 10000.0), patch="locked"),
                           idealisation="spherical_inline")


def test_blundell_as_multilink_matches_the_adams_column(blu_ml):
    """Table 4.14 (ADAMS, spherical + inline): every force within 0.05 N (ADAMS prints ~6 figures, as the DW gate)."""
    m, r = blu_ml
    assert r.status is Status.OK
    pk = lambda p: -r.pickup(p, "spherical_inline").force_N   # noqa: E731 - force on the arm from the ground
    ours = {"F_A31": pk("A2F"), "F_B31": pk("A2R"), "F_E21": pk("A1F"), "F_F21": pk("A1R"),
            "F_C37": -r.pickup("DC").force_N, "F_D34": -r.joint("arm_A2_at_A2O").force_N,
            "F_G24": -r.joint("arm_A1_ball_joint_at_A1O").force_N, "F_H54": -r.joint("toe_link_at_TRO").force_N}
    worst = 0.0
    for key, ref in ADAMS["adams"].items():
        err = float(np.abs(ours[key] - np.asarray(ref)).max())
        worst = max(worst, err)
        assert err <= 0.05, (key, ours[key], ref)
    assert worst > 1e-3                                   # rounded book values: not a self-comparison
    assert r.spring_force_compression_N == pytest.approx(16923.847, abs=1e-3)
    assert r.member("toe_link").axial_N == pytest.approx(ADAMS["s09_members_N"]["N_HJ"], abs=1e-3)


def test_blundell_as_multilink_lower_arm_truss_split_is_s09(blu_ml):
    """The lower arm carries only its ball joint: its truss split (two pin-ended legs) equals s09's F_E21, F_F21 and
    the leg loads N_GE, N_GF; the upper arm carries the strut too, so it reports the equal split, labelled."""
    m, r = blu_ml
    for key, pt in (("F_E21", "A1F"), ("F_F21", "A1R")):
        assert np.allclose(-r.pickup(pt, "truss").force_N, ADAMS["s09_truss"][key], atol=2e-3)
        assert r.pickup(pt, "truss").idealisation == "truss"
    assert r.member("arm_A1_leg_A1F").axial_N == pytest.approx(ADAMS["s09_members_N"]["N_GE"], abs=1e-3)
    assert r.member("arm_A1_leg_A1R").axial_N == pytest.approx(ADAMS["s09_members_N"]["N_GF"], abs=1e-3)
    assert r.pickup("A2F", "truss").idealisation == "equal"


def _macpherson_free_body(P, load, at):
    """Independent knuckle + strut free body at the design hardpoints (no suspkin solve): unknowns a, b (lower-arm
    force on LBJ in the arm plane, along the legs LBJ→LF, LBJ→LR as tension), N_t (tie rod, tension) and the top-mount
    force T (3) on the strut; 6 equations of force and moment balance about the origin."""
    LBJ, LF, LR, TRO, TRI, ST = (P[k] for k in ("LBJ", "LF", "LR", "TRO", "TRI", "ST"))
    cols, pts = [], []
    for d, at_pt in (((LF - LBJ), LBJ), ((LR - LBJ), LBJ), ((TRI - TRO), TRO)):
        u = d / np.linalg.norm(d)
        cols.append(np.concatenate([u, np.cross(at_pt, u)]))
    for k in range(3):
        e = np.eye(3)[k]
        cols.append(np.concatenate([e, np.cross(ST, e)]))
    A = np.column_stack(cols)
    b = -np.concatenate([load, np.cross(at, load)])
    x = np.linalg.solve(A, b)
    return {"N_LF": x[0], "N_LR": x[1], "N_tie": x[2], "T": x[3:]}


def test_macpherson_loads_match_an_independent_knuckle_free_body():
    c = _corner("macpherson_blundell_2_3_2.yaml")
    m = build_corner(c)
    X = m.system.state(m.q0)
    P = {k: np.asarray(v, float) for k, v in c.points.items()}
    F = np.array([400.0, 1500.0, 4000.0])
    at = X.pt("CP")
    ref = _macpherson_free_body(P, F, at)
    r = corner_loads(m, m.q0, PatchLoad(force=tuple(F), fx_brake=F[0], patch="locked"))   # Fx braked on the knuckle
    assert r.ok, r.message
    u = (P["ST"] - P["SL"]) / np.linalg.norm(P["ST"] - P["SL"])
    T = ref["T"]                                          # force of the top mount on the strut
    assert r.spring_force_compression_N == pytest.approx(-float(T @ u), rel=1e-9)   # the mount pushes the strut down
    side = T - (T @ u) * u
    assert r.extras["strut_side_load_N"] == pytest.approx(float(np.linalg.norm(side)), rel=1e-9)
    assert r.extras["strut_bending_moment_SL_Nmm"] == pytest.approx(
        float(np.linalg.norm(side)) * float(np.linalg.norm(P["ST"] - P["SL"])), rel=1e-9)
    assert np.allclose(r.pickup("ST").force_N, -T, rtol=0, atol=1e-6 * np.linalg.norm(F))
    assert r.member("tie_rod").axial_N == pytest.approx(ref["N_tie"], rel=1e-9)
    assert r.member("lower_arm_leg_LF").axial_N == pytest.approx(ref["N_LF"], rel=1e-9)
    assert r.member("lower_arm_leg_LR").axial_N == pytest.approx(ref["N_LR"], rel=1e-9)


@pytest.mark.parametrize("name", SPRUNG)
def test_spring_force_by_virtual_work_on_every_topology(name):
    """s09 F_s,c = f·v_P / MR over travel (MR per wheel-centre bump, v_P the velocity of the patch point as a
    carrier point) for a combined tyre load with Fx braked on the carrier (D31: virtual work holds when the wheel
    is locked to it); 1e-9 relative."""
    m = build_corner(_corner(name))
    f = np.array([-600.0, 900.0, 3000.0])
    for z in (-20.0, 0.0, 15.0):
        pose = solve_pose(m, wheel_centre_z=z)
        assert pose.ok
        X = m.system.state(pose.q)
        Pc, _, _ = contact_point_disc(X.pt("WC"), spin_axis(m, X), m.loaded_radius)
        carrier = [k for k in m.upright_keys if k in m.system.points]
        vP = point_map(m.system, pose.q, Pc, carrier) @ pose.bump()
        mr = motion_outputs(m, pose.q, pose.bump()).motion_ratio
        r = corner_loads(m, pose.q, PatchLoad(force=tuple(f), fx_brake=f[0]))   # all Fx on the carrier (D31)
        assert r.ok, (name, r.message)
        assert r.spring_force_compression_N == pytest.approx(float(f @ vP) / mr, rel=1e-9)


def test_macpherson_rack_force_by_virtual_power():
    """s09 virtual power: the tie rod's force on the rack along its axis equals f·v_P for a unit rack travel with the
    spring held (velocity solve of the locked system, not the multipliers)."""
    from suspkin.forces.generic import _locked
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    pose = solve_pose(m, wheel_centre_z=10.0, rack_travel=8.0)
    L, pl = _locked(m, pose.q)
    J = L.jacobian(pose.q, pl)
    rhs = np.zeros(J.shape[0])
    rhs[-1] = 1.0                                         # the last row is the rack lock
    qd = np.linalg.solve(J, rhs)
    X = m.system.state(pose.q)
    Pc, _, _ = contact_point_disc(X.pt("WC"), spin_axis(m, X), m.loaded_radius)
    vP = point_map(m.system, pose.q, Pc, [k for k in m.upright_keys if k in m.system.points]) @ qd
    f = np.array([800.0, -1200.0, 2500.0])
    r = corner_loads(m, pose.q, PatchLoad(force=tuple(f), fx_brake=f[0]))
    assert r.rack_force_N == pytest.approx(float(f @ vP), rel=1e-8)


@pytest.mark.parametrize("name", SPRUNG)
def test_equilibrium_on_random_loads_both_sides(name):
    rng = np.random.default_rng(7)
    m = build_corner(_corner(name))
    for _ in range(4):
        z = float(rng.uniform(-20, 20))
        pose = solve_pose(m, wheel_centre_z=z)
        F = rng.uniform(-3000, 3000, 3)
        M = rng.uniform(-2e5, 2e5, 3)
        for side in ("left", "right"):
            r = corner_loads(m, pose.q, PatchLoad(force=tuple(F), moment=tuple(M), fx_brake=0.5 * F[0],
                                                  body_force=(0.0, 0.0, -200.0)), side=side)
            assert r.ok, r.message
            assert max(max(v) for v in r.equilibrium.values()) < 1e-10


@pytest.mark.parametrize("name", SPRUNG)
def test_left_right_mirror(name):
    m = build_corner(_corner(name))
    load = PatchLoad(force=(500.0, 1200.0, 3000.0), moment=(0.0, 1e4, -2e4))
    L = corner_loads(m, m.q0, load)
    R = corner_loads(m, m.q0, load.mirrored(), side="right")
    M = np.diag([1.0, -1.0, 1.0])
    for a, b in zip(L.pickups["truss"], R.pickups["truss"]):
        assert a.point == b.point
        assert np.allclose(M @ a.force_N, b.force_N, atol=1e-8) and np.allclose(M @ a.position_mm, b.position_mm)
    assert L.spring_force_compression_N == pytest.approx(R.spring_force_compression_N, rel=1e-12)


def test_cad_frame_vectors():
    """Pickup forces and positions in the CAD frame are the vehicle-frame vectors through the file's frame."""
    from suspkin.forces.structure import CadFrame
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    cad = CadFrame(np.array([[0, 1.0, 0], [0, 0, 1.0], [1.0, 0, 0]]),
                   "m", np.array([1.0, 2.0, 3.0]))
    r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 3000.0)), cad=cad)
    for pk in r.pickups["truss"]:
        assert np.allclose(pk.force_cad_N, cad.R.T @ pk.force_N)
        assert np.allclose(pk.position_cad, cad.R.T @ (pk.position_mm / 1000.0) + [1.0, 2.0, 3.0])


def test_unsprung_corner_reports_why_the_vertical_load_has_no_path():
    m = build_corner(_corner("semi_trailing_arm_dixon.yaml"))
    r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0)))
    assert r.status is Status.SINGULAR_JACOBIAN and "spring/damper" in r.message


def test_double_wishbone_structure_is_still_double_wishbone_only():
    """build_structure (truss arms, brackets, rocker truss) stays the double-wishbone structure; corner_loads no longer
    refuses other topologies."""
    from suspkin.forces.structure import build_structure
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    with pytest.raises(TopologyNotSupported):
        build_structure(m, m.q0)
    assert corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0))).ok


def test_mu_comes_from_the_category_or_the_tyre_spec_never_a_tool_default():
    """Review general #13: μ is the cases file's, the tyre spec's or the category preset's; a road car gets the road
    preset's 1.0, not FS's 1.7; without any of them the cases cannot run (named input error)."""
    from suspkin.forces.cases import LoadCaseError, TOOL_DEFAULTS, axle_from_file, vehicle_from
    from suspkin.library import preset
    assert "mu" not in TOOL_DEFAULTS
    hf = load_hardpoints(os.path.join(EX, "generic_fs_car", "front.yaml"))
    axles = {"front": axle_from_file(hf)}
    base = {"mass_kg": 1200.0, "cg_height_mm": 500.0, "front_weight_fraction": 0.6, "wheelbase_mm": 2600.0,
            "track_rear_mm": 1500.0, "roll_stiffness_rear": 3e7, "rc_height_rear_mm": 100.0,
            "unsprung_mass_front_kg": 40.0, "unsprung_mass_rear_kg": 40.0, "unsprung_cg_rear_mm": 300.0,
            "roll_stiffness_front": 4e7}
    v = vehicle_from(dict(base, category="road"), axles)
    assert v.mu == preset("load_cases", "road")["mu"] == 1.0 and "road" in v.sources["mu"]
    v = vehicle_from(dict(base, tyre={"mu": 1.25}), axles)
    assert v.mu == 1.25 and v.sources["mu"].startswith("tyre spec")
    assert vehicle_from(base, axles).sources["mu"].startswith("category preset fs")   # the file's vehicle.category
    import dataclasses
    bare = dataclasses.replace(axles["front"], hardpoint_file=dataclasses.replace(hf, vehicle={}))
    with pytest.raises(LoadCaseError, match="no tyre friction mu"):
        vehicle_from(base, {"front": bare})
