"""suspkin.forces corner load solve (s09): the Blundell §4.10 gate, virtual work, equilibrium, the transposed-
Jacobian relation by finite differences of virtual displacements, redundancy, linearity and singular poses.

Blundell letters: A = UF, B = UR, C = RD (strut mount on the upper arm), D = UBJ, E = LF, F = LR, G = LBJ, H = TRO,
I = DC, J = TRI, P = CP. F_XYZ = force at X on body Y from body Z (1 ground, 2 lower arm, 3 upper arm, 4 knuckle,
5 tie rod, 7 strut).
"""
import json
import math
import os
import warnings

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, DATA, REF, ROOT, load_yaml

from suspkin.forces import NonUniqueLoadsWarning, PatchLoad, TorqueReaction, build_structure, corner_loads
from suspkin.forces.structure import CadFrame, generalised_force, solve_multipliers, upright_wrench
from suspkin.model import build_corner, load_hardpoints
from suspkin.model.corner import driver_param
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.solver.constraints import FormB
from suspkin.solver.newton import solve_position
from suspkin.status import Status

ULM_F = os.path.join(ROOT, "data", "ulm019_front.yaml")
ULM_R = os.path.join(ROOT, "data", "ulm019_rear.yaml")
GERRARD = os.path.join(DATA, "gerrard_matched_corner.yaml")
ADAMS = load_yaml(os.path.join(REF, "blundell_4_10_adams_loads.yaml"))
F10K = PatchLoad(force=(0.0, 0.0, 10000.0), patch="locked")


@pytest.fixture(scope="module")
def blundell():
    return build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])


@pytest.fixture(scope="module")
def ulm_front():
    return build_corner(load_hardpoints(ULM_F).corners["FL"])


@pytest.fixture(scope="module")
def ulm_rear():
    return build_corner(load_hardpoints(ULM_R).corners["RL"])


@pytest.fixture(scope="module")
def blu_loads(blundell):
    return corner_loads(blundell, blundell.q0, F10K, idealisation="spherical_inline")


def _blundell_named(r):
    """Our results under Blundell's names (the spherical + inline split is the ADAMS idealisation)."""
    pk = lambda p: -r.pickup(p, "spherical_inline").force_N   # force on the arm from the ground  # noqa: E731
    return {"F_A31": pk("UF"), "F_B31": pk("UR"), "F_E21": pk("LF"), "F_F21": pk("LR"),
            "F_C37": r.joint("spring_damper_lower").force_N, "F_D34": -r.joint("upper_ball_joint").force_N,
            "F_G24": -r.joint("lower_ball_joint").force_N, "F_H54": -r.joint("toe_link_outer").force_N}


# ------------------------------------------------------------------------------------------- Blundell gate

def test_blundell_link_loads_match_the_adams_column(blu_loads):
    """Main gate: every load of Blundell Table 4.14 against the MSC.ADAMS column (not the hand columns). ADAMS
    prints about 6 significant figures; the exact solve differs from it by at most 0.043 N (pdf check), so 0.05 N."""
    r = blu_loads
    assert r.status is Status.OK and r.placards == []
    ours = _blundell_named(r)
    worst = 0.0
    for key, ref in ADAMS["adams"].items():
        err = np.abs(ours[key] - np.asarray(ref))
        worst = max(worst, float(err.max()))
        assert err.max() <= 0.05, (key, ours[key], ref)
    assert worst > 1e-3                          # the ADAMS column is rounded: this is not a self-comparison
    assert r.spring_force_compression_N == pytest.approx(16924.0, abs=1.0)
    assert 10000.0 / r.spring_force_compression_N == pytest.approx(0.5909, abs=5e-4)


def test_blundell_link_loads_match_tc_blu_06_exact_values(blu_loads, part2_cases):
    """TC-BLU-06 expected values (the exact solve, two hand-column typos corrected) at the case tolerance 0.01 N."""
    exp = part2_cases["TC-BLU-06"]["expected"]
    ours = _blundell_named(blu_loads)
    for key in ("F_A31", "F_B31", "F_C37", "F_D34", "F_E21", "F_F21", "F_G24", "F_H54"):
        np.testing.assert_allclose(ours[key], exp[key], atol=0.01, rtol=0, err_msg=key)
    # the hand column's typos are not reproduced: F_G24z -138.794 (not -138.979), F_H54z -15.423 (not -15.942)
    assert ours["F_G24"][2] == pytest.approx(-138.794, abs=1e-3)
    assert ours["F_H54"][2] == pytest.approx(-15.423, abs=1e-3)


def test_blundell_truss_split_and_member_loads_match_s09(blundell):
    r = corner_loads(blundell, blundell.q0, F10K)
    s = ADAMS["s09_truss"]
    for key, pt in (("F_A31", "UF"), ("F_B31", "UR"), ("F_E21", "LF"), ("F_F21", "LR")):
        np.testing.assert_allclose(-r.pickup(pt).force_N, s[key], atol=1e-3)
    n = ADAMS["s09_members_N"]
    names = {"N_GE": "lower_wishbone_front_leg", "N_GF": "lower_wishbone_rear_leg", "N_CA": "damper_bracket_UF",
             "N_CB": "damper_bracket_UR", "N_DA": "upper_wishbone_front_leg", "N_DB": "upper_wishbone_rear_leg",
             "N_CD": "damper_bracket_UBJ", "N_CI": "spring_damper", "N_HJ": "toe_link"}
    for key, name in names.items():
        assert r.member(name).axial_N == pytest.approx(n[key], abs=1e-3), key
    # the three splits share the y and z components and the resultant; only the mount-axis part differs (s09)
    eq = corner_loads(blundell, blundell.q0, F10K, idealisation="equal")
    np.testing.assert_allclose(-eq.pickup("LF").force_N, [-278.741, -1453.911, 47.583], atol=1e-3)
    for ide in ("truss", "spherical_inline", "equal"):
        tot = r.pickup("LF", ide).force_N + r.pickup("LR", ide).force_N
        np.testing.assert_allclose(tot, r.pickup("LF").force_N + r.pickup("LR").force_N, atol=1e-9)
    # the structure is 0-DOF and unique: rank = rows = coordinates; s09 quotes cond 72.4 for its bar model
    assert r.rank == r.n_rows and r.redundant_rows == []


def test_blundell_lateral_load_strut_motion_ratio_and_jacking(blundell):
    """s09 cross-checks: F_y = +1000 N at P, strut locked: compression 54.733 N = 1000 s/MR; F_J = -32.341 N."""
    s = ADAMS["s09_lateral_1000N"]
    r = corner_loads(blundell, blundell.q0, PatchLoad(force=(0.0, 1000.0, 0.0), patch="locked"))
    assert r.spring_force_compression_N == pytest.approx(s["strut_compression_N"], abs=1e-3)
    pose = solve_pose(blundell)
    mr = motion_outputs(blundell, pose.q, pose.bump()).motion_ratio
    assert mr == pytest.approx(s["motion_ratio"], abs=1e-6)
    vP = pose.twist().velocity_at(pose.wheel().contact_point)
    assert vP[1] / vP[2] == pytest.approx(s["scrub_rate"], abs=1e-6)
    jack = 0.0 - mr * r.spring_force_compression_N / vP[2]
    assert jack == pytest.approx(s["jacking_N"], abs=1e-3)
    assert jack == pytest.approx(-1000.0 * vP[1] / vP[2], rel=1e-10)   # virtual-power form (s09)


# ------------------------------------------------------------------------------------------- virtual work

@pytest.mark.parametrize("which", ["blundell", "ulm_front", "ulm_rear"])
def test_damper_force_is_wheel_load_over_motion_ratio_across_travel(which, request):
    """Virtual work (s09 "Wheel load to spring load"): F_s,c = F·v_P / MR, i.e. F_z/MR (times dz_P/dz_W) for a
    vertical load, against the existing motion-ratio output, over the travel range."""
    m = request.getfixturevalue(which)
    for z in (-20.0, -10.0, 0.0, 10.0, 25.0):
        pose = solve_pose(m, wheel_centre_z=z)
        assert pose.ok
        mr = motion_outputs(m, pose.q, pose.bump()).motion_ratio
        P = pose.wheel().contact_point
        vP = pose.twist().velocity_at(P)
        for F in ((0.0, 0.0, 1000.0), (-400.0, 700.0, 1500.0)):
            # Fx as an outboard brake force: the whole tyre wrench reaches the upright, as virtual work assumes
            r = corner_loads(m, pose.q, PatchLoad(force=F, fx_brake=F[0]), kappa_design=math.inf)
            assert r.ok
            assert r.spring_force_compression_N == pytest.approx(np.dot(F, vP) / mr, rel=1e-9, abs=1e-9)
        r = corner_loads(m, pose.q, PatchLoad(force=(0.0, 0.0, 1000.0)), kappa_design=math.inf)
        assert r.spring_force_compression_N == pytest.approx(1000.0 * vP[2] / mr, rel=1e-9)


# ------------------------------------------------------------------------------------------- equilibrium

def _random_load(rng):
    F = rng.uniform(-3000, 3000, 3)
    F[2] = abs(F[2]) + 500
    return PatchLoad(force=tuple(F), moment=tuple(rng.uniform(-2e5, 2e5, 3)), fx_brake=0.4 * F[0],
                     fx_drive=0.1 * F[0], body_force=tuple(rng.uniform(-300, 300, 3)))


@pytest.mark.parametrize("which", ["blundell", "ulm_front", "ulm_rear"])
def test_global_equilibrium_on_random_poses_and_wrenches(which, request):
    m = request.getfixturevalue(which)
    rng = np.random.default_rng(7)
    for _ in range(6):
        trav = {"wheel_centre_z": rng.uniform(-20, 25)}
        if "rack_travel" in m.drivers:
            trav["rack_travel"] = rng.uniform(-15, 15)
        pose = solve_pose(m, **trav)
        assert pose.ok
        ld = _random_load(rng)
        for side in ("left", "right"):
            reac = TorqueReaction(rng.choice(["outboard", "inboard"]), rng.choice(["outboard", "inboard"]))
            r = corner_loads(m, pose.q, ld, side=side, reaction=reac, kappa_design=math.inf)
            assert r.ok, r.message
            assert max(max(v) for v in r.equilibrium.values()) < 1e-9
            # independent whole-corner balance in the side's own frame: applied wrench + chassis reactions + the
            # spin torque taken by the driveshaft or the wheel inertia (about the spin axis)
            ap = r.applied
            F = np.asarray(ap["patch_force_N"]) + np.asarray(ap["body_force_N"])
            Fr = sum(p.force_N for p in r.pickups["truss"])
            np.testing.assert_allclose(F - Fr, 0.0, atol=1e-8 * np.linalg.norm(F))
            Mo = (np.cross(ap["patch_point_mm"], ap["patch_force_N"]) + np.asarray(ap["upright_moment_Nmm"]) +
                  np.cross(ap["wheel_centre_mm"], ap["body_force_N"]))
            Mr = sum(np.cross(p.position_mm, p.force_N) for p in r.pickups["truss"])
            np.testing.assert_allclose(Mo - Mr, 0.0, atol=1e-8 * np.linalg.norm(F) * 600)


def test_zero_load_gives_zero_forces_and_loads_scale_linearly(ulm_front):
    pose = solve_pose(ulm_front, wheel_centre_z=8.0, rack_travel=-6.0)
    z = corner_loads(ulm_front, pose.q, PatchLoad())
    assert z.ok and all(m.axial_N == 0.0 for m in z.members)
    assert all(np.all(p.force_N == 0.0) for p in z.pickups["truss"])
    ld = PatchLoad(force=(-800.0, 1200.0, 2100.0), moment=(0.0, 3e4, -2e4), fx_brake=-800.0,
                   body_force=(0.0, -150.0, -190.0))
    a = corner_loads(ulm_front, pose.q, ld)
    b = corner_loads(ulm_front, pose.q, ld.scaled(2.5))
    for ma, mb in zip(a.members, b.members):
        assert mb.axial_N == pytest.approx(2.5 * ma.axial_N, rel=1e-12, abs=1e-9)
    for pa, pb in zip(a.pickups["truss"], b.pickups["truss"]):
        np.testing.assert_allclose(pb.force_N, 2.5 * pa.force_N, rtol=1e-12, atol=1e-9)


def test_right_corner_is_the_mirror_of_the_left(ulm_front):
    pose = solve_pose(ulm_front, wheel_centre_z=5.0)
    ld = PatchLoad(force=(-500.0, 900.0, 1800.0), moment=(0.0, 0.0, -1.5e4), fx_brake=-500.0)
    L = corner_loads(ulm_front, pose.q, ld)
    R = corner_loads(ulm_front, pose.q, ld.mirrored(), side="right")
    M = np.diag([1.0, -1.0, 1.0])
    for ml, mr in zip(L.members, R.members):
        assert mr.axial_N == pytest.approx(ml.axial_N, rel=1e-12, abs=1e-9)
    for pl, pr in zip(L.pickups["truss"], R.pickups["truss"]):
        np.testing.assert_allclose(pr.force_N, M @ pl.force_N, atol=1e-9)
        np.testing.assert_allclose(pr.position_mm, M @ pl.position_mm, atol=1e-12)


def test_cad_frame_vectors(ulm_front):
    """Pickup positions map back to the typed Creo coordinates; forces rotate with R only (s01)."""
    hf = load_hardpoints(ULM_F)
    cad = CadFrame.from_file(hf)
    r = corner_loads(ulm_front, ulm_front.q0, PatchLoad(force=(300.0, 400.0, 2000.0)), cad=cad)
    doc = load_yaml(ULM_F)
    typed = doc["corners"][0]["points"]
    for pk in r.pickups["truss"]:
        np.testing.assert_allclose(pk.position_cad, typed[pk.point], atol=1e-9)
        # Creo: +Z forward, +Y up, +X left -> (FX, FY, FZ)_cad = (Fy, Fz, Fx)
        np.testing.assert_allclose(pk.force_cad_N, pk.force_N[[1, 2, 0]], atol=1e-12)
    rr = corner_loads(ulm_front, ulm_front.q0, PatchLoad(force=(300.0, -400.0, 2000.0)), side="right", cad=cad)
    for pk in rr.pickups["truss"]:
        assert pk.position_cad[0] == pytest.approx(-typed[pk.point][0], abs=1e-9)   # right side: CAD X mirrored


# ------------------------------------------------------------------------------------------- Jacobian relation

def _fd_member_force(S, Q, param, eps=1e-4):
    """N_k = Qᵀ dq/dL_k by central differences of full re-solves of the 0-DOF structure (s09 virtual power)."""
    qs = []
    for sgn in (1.0, -1.0):
        p = dict(S.p)
        p[param] += sgn * eps
        res = solve_position(S.system, S.q, p)
        assert res.ok
        qs.append(res.q)
    return float(Q @ (qs[0] - qs[1]) / (2 * eps))


@pytest.mark.parametrize("which", ["blundell", "ulm_front", "ulm_rear"])
def test_multipliers_equal_virtual_displacement_differences(which, request):
    """λ against the transposed-Jacobian relation: every member force equals the work of the applied load per unit
    lengthening of that member, by central differences of re-solved virtual displacements (s09 virtual power)."""
    m = request.getfixturevalue(which)
    trav = {"wheel_centre_z": 12.0}
    if "rack_travel" in m.drivers:
        trav["rack_travel"] = 7.0
    pose = solve_pose(m, **trav)
    S = build_structure(m, pose.q)
    w = upright_wrench(S, PatchLoad(force=(-600.0, 900.0, 2500.0), moment=(0.0, 2e4, 1e4)), TorqueReaction())
    Q = generalised_force(S, w)
    sol = solve_multipliers(S, Q)
    for mb in S.members:
        r0, _ = S.rows[mb.name]
        fd = _fd_member_force(S, Q, f"L:{mb.i}-{mb.j}")
        assert fd == pytest.approx(sol.lam[r0], rel=1e-6, abs=1e-6 * np.abs(sol.lam).max()), mb.name
    if "rack_lock" in S.rows:
        r0, _ = S.rows["rack_lock"]
        assert _fd_member_force(S, Q, "drv:rack_lock") == pytest.approx(sol.lam[r0], rel=1e-6)


def test_link_loads_against_the_independent_kinematic_model(ulm_front):
    """Independent check with the kinematic corner (revolutes as plane + sphere, Form B upright, s06): lengthen the
    tie rod / pushrod, change the damper length or the rack, re-solve the kinematics with the damper length and the
    rack held, and take the work of the patch force on the upright-fixed load point per unit change."""
    m0 = ulm_front
    pose = solve_pose(m0, wheel_centre_z=10.0, rack_travel=-8.0)
    F = np.array([-700.0, 1100.0, 2400.0])
    r = corner_loads(m0, pose.q, PatchLoad(force=tuple(F), fx_brake=F[0]))   # whole wrench on the upright
    X = m0.system.state(pose.q)
    P = pose.wheel().contact_point
    al, _ = FormB.coefficients(P, X.pt("LBJ"), X.pt("UBJ"), X.pt("TRO"))
    mk = build_corner(m0.hardpoints, drivers=("damper_length", "rack_travel"))
    s_d, rack = X.sc("s_d"), X.sc("rack")
    base = {driver_param("damper_length"): s_d, driver_param("rack_travel"): rack}

    def point(q):
        Y = mk.system.state(q)
        ri = Y.pt("LBJ")
        a, b = Y.pt("UBJ") - ri, Y.pt("TRO") - ri
        return ri + al[0] * a + al[1] * b + al[2] * np.cross(a, b)

    def work(param, eps=1e-4):
        out = []
        for sgn in (1.0, -1.0):
            p = {**mk.p0, **base}
            p[param] = p[param] + sgn * eps
            res = solve_position(mk.system, pose.q, p)
            assert res.ok
            out.append(point(res.q))
        return float(F @ (out[0] - out[1]) / (2 * eps))

    assert work("L:TRO-TRI") == pytest.approx(r.member("tie_rod").axial_N, rel=1e-6)
    assert work("L:PO-PI") == pytest.approx(r.member("pushrod").axial_N, rel=1e-6)
    assert work(driver_param("damper_length")) == pytest.approx(r.member("spring_damper").axial_N, rel=1e-6)
    # the work per unit rack travel is the tie rod's pull on the rack along +axis (the steering must resist it)
    assert work(driver_param("rack_travel")) == pytest.approx(r.rack_force_N, rel=1e-6)


# ------------------------------------------------------------------------------------------- torque reaction

def test_brake_and_drive_torque_reaction_location(ulm_front):
    """Outboard: the upright takes the spin torque (Fx x radius); inboard and free rolling: it does not, the
    driveshaft or the wheel inertia does (the upright then sees the force at the hub)."""
    pose = solve_pose(ulm_front)
    F = (-2000.0, 0.0, 1500.0)
    out = corner_loads(ulm_front, pose.q, PatchLoad(force=F, fx_brake=-2000.0))
    inb = corner_loads(ulm_front, pose.q, PatchLoad(force=F, fx_brake=-2000.0), reaction=TorqueReaction("inboard"))
    free = corner_loads(ulm_front, pose.q, PatchLoad(force=F))
    a = pose.wheel().spin_axis
    tau = out.applied["spin_torque_total_Nmm"]
    assert tau == pytest.approx(float(a @ np.cross(pose.wheel().contact_point - pose.wheel().wheel_centre,
                                                    np.asarray(F))), rel=1e-12)
    assert abs(tau) > 2000.0 * 200                  # about Fx R_L
    assert out.applied["spin_torque_inboard_Nmm"] == 0.0 and out.applied["spin_torque_free_rolling_Nmm"] == 0.0
    assert inb.applied["spin_torque_inboard_Nmm"] == pytest.approx(tau)
    np.testing.assert_allclose(inb.applied["upright_moment_Nmm"], -tau * a, atol=1e-6)
    for m1, m2 in zip(inb.members, free.members):     # inboard brake = free rolling as seen by the upright
        assert m1.axial_N == pytest.approx(m2.axial_N, abs=1e-9)
    assert abs(out.member("tie_rod").axial_N - inb.member("tie_rod").axial_N) > 1.0


# ------------------------------------------------------------------------------------------- redundancy

def test_redundant_rigid_arms_warn_and_name_the_mounts(blundell):
    with pytest.warns(NonUniqueLoadsWarning, match="NOT unique"):
        r = corner_loads(blundell, blundell.q0, F10K, arm_model="rigid")
    assert r.ok and "REDUNDANT_CONSTRAINTS" in r.placards
    assert r.n_rows - r.rank == 2                     # one per rigid arm on two sphericals (s09)
    assert {"mount_LF", "mount_LR", "mount_UF", "mount_UR"} <= set(r.redundant_rows)
    assert any("mounts affected: LF, LR, UF, UR" in w for w in r.warnings)
    t = corner_loads(blundell, blundell.q0, F10K)
    for name in ("lower_ball_joint", "upper_ball_joint", "toe_link_outer", "spring_damper_lower"):
        np.testing.assert_allclose(r.joint(name).force_N, t.joint(name).force_N, atol=1e-6)
    assert r.spring_force_compression_N == pytest.approx(t.spring_force_compression_N, rel=1e-12)
    for a, b in (("LF", "LR"), ("UF", "UR")):
        e = blundell.hardpoints.points[a] - blundell.hardpoints.points[b]
        e /= np.linalg.norm(e)
        d = r.pickup(a, "min_norm").force_N - t.pickup(a).force_N
        np.testing.assert_allclose(d - (d @ e) * e, 0.0, atol=1e-6)    # differs only along the mount axis
        np.testing.assert_allclose(r.pickup(a, "min_norm").force_N + r.pickup(b, "min_norm").force_N,
                                   t.pickup(a).force_N + t.pickup(b).force_N, atol=1e-6)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        corner_loads(blundell, blundell.q0, F10K)    # the truss model is determinate: no warning


# ------------------------------------------------------------------------------------------- singular poses

def test_loads_grow_without_crash_towards_the_front_tie_rod_toggle(ulm_front):
    """Near the toggle (rack -27.9 mm, s04/D24) the tie-rod load grows without bound: statuses and placards,
    never an exception; beyond it the pose does not assemble."""
    ld = PatchLoad(force=(0.0, 1000.0, 1000.0))
    prev = 0.0
    for rack in (-20.0, -25.0, -27.0, -27.5, -27.8, -27.9):
        pose = solve_pose(ulm_front, rack_travel=rack)
        assert pose.ok
        r = corner_loads(ulm_front, pose.q, ld)
        assert r.ok
        n = abs(r.member("tie_rod").axial_N)
        assert n > prev
        prev = n
    assert "LARGE_LOAD" in r.placards and r.cond > 10 * 14.0
    assert solve_pose(ulm_front, rack_travel=-28.5).status is not Status.OK


def test_singular_structure_is_a_status_not_an_exception():
    """A damper end in the plane of its arm cannot be braced by truss members: SINGULAR_JACOBIAN with advice; the
    plate bracket is regular and gives the same ball-joint and spring loads."""
    m = build_corner(load_hardpoints(GERRARD).corners["FL"])
    r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 500.0, 4000.0)))
    assert r.status is Status.SINGULAR_JACOBIAN and "bracket='plate'" in r.message
    p = corner_loads(m, m.q0, PatchLoad(force=(0.0, 500.0, 4000.0)), bracket="plate")
    assert p.ok
    blu = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
    a = corner_loads(blu, blu.q0, F10K)
    b = corner_loads(blu, blu.q0, F10K, bracket="plate")
    for name in ("lower_ball_joint", "upper_ball_joint", "toe_link_outer", "spring_damper_lower"):
        np.testing.assert_allclose(a.joint(name).force_N, b.joint(name).force_N, atol=1e-6)
    np.testing.assert_allclose(a.pickup("UF").force_N + a.pickup("UR").force_N,
                               b.pickup("UF").force_N + b.pickup("UR").force_N, atol=1e-6)


def test_bad_inputs_are_statuses(ulm_front):
    q = ulm_front.q0.copy()
    q[0] = np.nan
    assert corner_loads(ulm_front, q, PatchLoad(force=(0, 0, 1))).status is Status.INPUT_OUT_OF_RANGE
    assert corner_loads(ulm_front, ulm_front.q0, PatchLoad(force=(0, 0, np.inf))).status is Status.INPUT_OUT_OF_RANGE
    with pytest.raises(ValueError):
        corner_loads(ulm_front, ulm_front.q0, PatchLoad(), side="middle")
    with pytest.raises(ValueError):
        TorqueReaction("hub")


def test_result_is_json_serialisable(ulm_front):
    r = corner_loads(ulm_front, ulm_front.q0, PatchLoad(force=(10.0, 20.0, 30.0)))
    d = r.to_dict()
    s = json.dumps(d)
    assert '"status": "OK"' in s and d["members"][0]["name"] == "lower_wishbone_front_leg"
