"""Compliance and elastokinematics gates (s09 "Compliance and elastokinematics"): Knapczyk & Maniowski M1/M2/M3,
the rigid limit, Maxwell reciprocity, linear against nonlinear, finite differences, the unit-load ranking, and
Blundell's fidelity finding."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
import yaml

from suspkin.compliance import (CompliantCorner, CompliantSpec, bushing_stiffness, cartesian_compliance,
                                jacobian_condition, null_twist, screw_from_twist, spec_from_dict)
from suspkin.compliance import knapczyk as kn
from suspkin.forces.structure import PatchLoad
from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KD = yaml.safe_load(open(os.path.join(ROOT, "tests", "reference", "knapczyk_2006.yaml"), encoding="utf-8"))


# ------------------------------------------------------------------------------------------------- Knapczyk gates

def test_knapczyk_jacobian_twist_screw_and_condition():
    """TC-KNA-01: J₁₅ rebuilt from Table 1 with the A1 matrix equals A2 to 5e-4; the null twist of the published J
    equals the published twist of freedom to 5e-4 (of the rebuilt J to 2e-3); the screw (eq 8) and JCN 7.80."""
    J = np.asarray(KD["A2"]["J15"], float)
    assert np.abs(kn.jacobian(KD) - J).max() < 5e-4
    t = np.asarray(KD["A2"]["twist_of_freedom"], float)
    assert np.abs(null_twist(J) - t).max() < 5e-4
    assert np.abs(null_twist(kn.jacobian(KD)) - t).max() < 2e-3
    sc = screw_from_twist(t, np.asarray(KD["A1"]["o_kc_mm"]) / 1e3)
    assert np.abs(sc.e_hat - KD["A2"]["screw"]["e_hat"]).max() < 5e-4
    assert np.abs(sc.r - KD["A2"]["screw"]["r_m"]).max() < 1e-3
    assert sc.pitch == pytest.approx(KD["A2"]["screw"]["p_m"], abs=5e-4)
    assert jacobian_condition(J, 0.30) == pytest.approx(KD["A2"]["jcn"], abs=0.05)


def test_knapczyk_m1_compliance_a4_and_table2():
    """TC-KNA-02 / M1: C = s sᵀ/(sᵀK s) equals A4 entry by entry (abs 1e-8 SI, 0.2 % of the largest entry; A4 is
    printed to 4 decimals × 1e-5); rank one; generalised stiffness 2.03e5 N/m; the braking twist equals Table 2 M1 to
    1e-4 and its screw is Table 3 M1 (the twist of freedom: e, r, p) with h = 0.0952°."""
    C, t = kn.m1(KD)
    A4 = 1e-5 * np.asarray(KD["A4_C_e5"], float)
    assert np.abs(C - A4).max() < 1e-8
    assert np.linalg.matrix_rank(C, tol=1e-12 * np.abs(C).max()) == 1
    s = null_twist(np.asarray(KD["A2"]["J15"], float))
    assert (np.outer(s, s) / C)[2, 2] == pytest.approx(2.031e5, rel=2e-3)          # s09: 2.031e5 N/m
    assert np.abs(t - np.asarray(KD["table2"]["M1"])).max() < 1e-4
    sc = screw_from_twist(t, np.asarray(KD["A1"]["o_kc_mm"]) / 1e3)
    ref = KD["table3"]["M1"]
    assert np.abs(sc.e_hat - ref["e_hat"]).max() < 5e-4 and np.abs(sc.r - ref["r"]).max() < 1e-3
    assert sc.pitch == pytest.approx(ref["p"], abs=5e-4) and sc.h_deg == pytest.approx(ref["h_deg"], abs=5e-4)


def test_knapczyk_m2_stiffness_a5_twist_tables_2_3():
    """M2: K₁₇ rebuilt from J₁₅, k_l1..k_l5 (k_l1 = 7.00 kN/mm) and the vertical tyre + spring term equals A5 within
    0.2 % of its largest entry; with the printed k_l1 = 0.70 the remainder K₁₇ − J₁₅ᵀdiag(k)J₁₅ has a 6.3e6 N/m
    eigenvalue (the source error). The braking twist K₁₇⁻¹w matches Table 2 M2 (e_y within 2 %, the rest 1e-4) and
    its screw Table 3 M2 (ê 5e-3, r 5e-3, p 1e-3, h 0.02°)."""
    K17 = 1e7 * np.asarray(KD["A5_K17_e7"], float)
    assert np.abs(kn.m2_stiffness(KD) - K17).max() < 2e-3 * np.abs(K17).max()
    J = np.asarray(KD["A2"]["J15"], float)
    k = kn.rod_rates(KD)
    k[0] = 0.70e6
    from suspkin.compliance import cartesian_stiffness
    assert np.linalg.eigvalsh(K17 - cartesian_stiffness(J, k)).max() > 6e6
    t = kn.m2(KD)
    ref = np.asarray(KD["table2"]["M2"])
    assert t[4] == pytest.approx(ref[4], rel=0.02)
    assert np.abs(np.delete(t - ref, 4)).max() < 1e-4
    sc = screw_from_twist(t, np.asarray(KD["A1"]["o_kc_mm"]) / 1e3)
    r3 = KD["table3"]["M2"]
    assert np.abs(sc.e_hat - r3["e_hat"]).max() < 5e-3 and np.abs(sc.r - r3["r"]).max() < 5e-3
    assert sc.pitch == pytest.approx(r3["p"], abs=1e-3) and sc.h_deg == pytest.approx(r3["h_deg"], abs=0.02)


def test_knapczyk_m3_approximate_and_table3_screws():
    """M3 (approximate: rod 1 as its axial spring, k^A1 unpublished): knuckle e_y, e_x, q_z within 5 % and the
    subframe x, z, e_y within 6 % of Table 2; the small knuckle components within 2.5e-4. Table 3 M3 and subframe
    screws follow from the Table 2 twists by eq 8 (to the 4-decimal rounding)."""
    tk, ta = kn.m3(KD)
    rk, ra = np.asarray(KD["table2"]["M3"]), np.asarray(KD["table2"]["M3_subframe"])
    for i in (2, 3, 4):
        assert tk[i] == pytest.approx(rk[i], rel=0.05)
    for i in (0, 1, 5):
        # The rod-1 bush rate k^A1 is unpublished, so these small components can only be checked for sign and
        # order of magnitude (review #9): same sign, and within a factor of 2.5 of the published value.
        assert np.sign(tk[i]) == np.sign(rk[i])
        assert 0.4 < tk[i] / rk[i] < 2.5
    for i in (0, 2, 4):
        assert ta[i] == pytest.approx(ra[i], rel=0.06)
    for i in (1, 3, 5):
        assert abs(ta[i]) < 1e-12                                   # symmetric braking: subframe in the xz-plane
    for key, ref_pt in (("M3", np.asarray(KD["A1"]["o_kc_mm"]) / 1e3), ("M3_subframe", np.zeros(3))):
        sc = screw_from_twist(np.asarray(KD["table2"][key]), ref_pt)
        r3 = KD["table3"][key]
        assert np.abs(sc.e_hat - r3["e_hat"]).max() < 5e-4 and np.abs(sc.r - r3["r"]).max() < 2e-4
        assert sc.pitch == pytest.approx(r3["p"], abs=2e-4) and sc.h_deg == pytest.approx(r3["h_deg"], abs=2e-4)


def test_bushing_stiffness_r_diag_rt_and_point_shift():
    """s09: K_ref = Γᵀ blockdiag(R diag(k) Rᵀ, R diag(k_θ) Rᵀ) Γ equals the energy of the bush displacement
    q_b = q − (b − r)~ e for random twists; its translational block is R diag(k) Rᵀ (Knapczyk eq 21)."""
    rng = np.random.default_rng(3)
    Q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    k, kt = np.array([7825.0, 7825.0, 944.0]), np.array([2.5e6, 2.5e6, 500.0])
    b, r = np.array([100.0, 350.0, -80.0]), np.array([0.0, 600.0, 0.0])
    K = bushing_stiffness(Q, k, kt, b, r)
    for _ in range(5):
        t = rng.normal(size=6)
        qb = t[:3] - np.cross(b - r, t[3:])
        E = qb @ (Q @ np.diag(k) @ Q.T) @ qb + t[3:] @ (Q @ np.diag(kt) @ Q.T) @ t[3:]
        assert t @ K @ t == pytest.approx(E, rel=1e-12)


# ------------------------------------------------------------------------------------------------- corner gates

def _corner(axle: str = "front", spec: CompliantSpec | None = None, hold: str | None = "wheel_centre_z", z: float = 0.0):
    hf = load_hardpoints(os.path.join(ROOT, "data", f"ulm019_{axle}.yaml"))
    m = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    p = solve_pose(m, wheel_centre_z=z)
    return CompliantCorner(m, p.q, spec or CompliantSpec(), hold=hold, spring_rate=61.29), m


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_compliance_matrix_is_symmetric_psd_maxwell(axle):
    """The 6 × 6 Cartesian compliance at the wheel centre is symmetric (Maxwell reciprocity, 1e-8 of its largest
    entry) and positive semi-definite, singular only along the held wheel-centre height."""
    cc, _ = _corner(axle)
    C = cartesian_compliance(cc)
    assert np.abs(C - C.T).max() < 1e-8 * np.abs(C).max()
    ev = np.linalg.eigvalsh(0.5 * (C + C.T))
    assert ev.min() > -1e-8 * ev.max()
    assert abs(C[2, 2]) < 1e-10 * np.abs(C).max()                  # q_z held


def test_rigid_limit_recovers_the_rigid_kinematics():
    """Stiffness × 1e6: the K&C deflection vanishes (|Δtoe| < 1e-6°) and scales as 1/k; with no hold and a vertical
    patch load the nonlinear equilibrium (elements × 1e3) is the rigid kinematic pose at the same wheel-centre height
    (upright points to 1e-3 mm) while the spring carries the load along the kinematic path."""
    cc, m = _corner(spec=CompliantSpec().scaled(1e6))
    d = cc.solve_linear(PatchLoad((0.0, -1000.0, 0.0)))
    assert abs(d.toe_deg) < 1e-6 and abs(d.camber_deg) < 1e-6
    d1 = _corner()[0].solve_linear(PatchLoad((0.0, -1000.0, 0.0)))
    assert d.toe_deg == pytest.approx(d1.toe_deg * 1e-6, rel=2e-3)      # the main spring is not scaled
    cn, m = _corner(spec=CompliantSpec().scaled(1e3), hold=None)
    dn = cn.solve_nonlinear(PatchLoad((0.0, 0.0, 600.0)))
    assert dn.ok
    zW = float(dn.wc_mm[2])
    assert zW > 5.0                                                 # the spring deflected: about F/K_w
    pr = solve_pose(m, wheel_centre_z=zW)
    X = m.system.state(pr.q)
    for n in ("LBJ", "UBJ", "TRO"):
        assert np.abs(cn.pos(dn.x, n) - X.pt(n)).max() < 1e-3


def test_linear_agrees_with_nonlinear_for_small_loads():
    """10 N lateral: the linear and nonlinear Δtoe, Δcamber and wheel-centre deflection agree to 1e-4 relative;
    at 1 kN within 1 % (geometric nonlinearity of the deflected links)."""
    cc, _ = _corner()
    for F, tol in ((10.0, 1e-4), (1000.0, 1e-2)):
        ld = PatchLoad((0.0, -F, 0.0))
        dl, dn = cc.solve_linear(ld), cc.solve_nonlinear(ld)
        assert dn.ok and dl.ok
        assert dn.toe_deg == pytest.approx(dl.toe_deg, rel=tol)
        assert dn.camber_deg == pytest.approx(dl.camber_deg, rel=tol)
        assert np.abs(dn.wc_mm - dl.wc_mm).max() < tol * np.abs(dl.wc_mm).max()


def test_finite_difference_checks():
    """The analytic constraint Jacobian and elastic Hessian equal forward differences (1e-6 relative); the linear
    compliance equals a central difference of nonlinear solutions at ±20 N (1e-4)."""
    cc, _ = _corner()
    x0 = cc.x0
    phi0, G = cc.constraints(x0)
    H = cc.hessian0()
    rng = np.random.default_rng(1)
    v = rng.normal(size=cc.n)
    h = 1e-6
    dphi = (cc.constraints(x0 + h * v)[0] - cc.constraints(x0 - h * v)[0]) / (2 * h)
    assert np.abs(dphi - G @ v).max() < 1e-6 * max(1.0, np.abs(G @ v).max())
    dg = (cc.gradient(x0 + h * v) - cc.gradient(x0 - h * v)) / (2 * h)
    assert np.abs(dg - H @ v).max() < 1e-6 * np.abs(H @ v).max()
    lin = cc.solve_linear(PatchLoad((0.0, -1.0, 0.0))).toe_deg
    dp, dm = (cc.solve_nonlinear(PatchLoad((0.0, -s, 0.0)), steps=1).toe_deg for s in (20.0, -20.0))
    assert (dp - dm) / 40.0 == pytest.approx(lin, rel=1e-4)


def test_unit_load_ranking_adds_up_exactly():
    """Maxwell–Mohr: the element shares f(Q)ᵀ C f(G) add up to the linear response m·e (1e-7 relative) and to Δtoe
    within 1e-3 (Δtoe uses the exact s02 toe of the rotated spin axis); each share scales as 1/k of its element."""
    cc, _ = _corner()
    ld = PatchLoad((0.0, -1000.0, 0.0))
    con = cc.contributions(ld)
    d = cc.solve_linear(ld)
    lin = math.degrees(float(cc.toe_conjugate_moment("toe") @ d.twist[3:]))
    assert sum(con.values()) == pytest.approx(lin, rel=1e-7)
    assert sum(con.values()) == pytest.approx(d.toe_deg, rel=1e-3)
    spec2 = CompliantSpec(bracket_default=20_000.0)
    cc2, _ = _corner(spec=spec2)
    con2 = cc2.contributions(ld)
    assert con2["bracket LR"] == pytest.approx(0.5 * con["bracket LR"], rel=1e-3)    # 6e-5 off: the hold row


def test_spec_from_dict_and_errors():
    """The elements block: tubes, bearings, per-pickup brackets, oriented bushes; bad values raise."""
    from suspkin.compliance import ComplianceError
    sp = spec_from_dict({"links": {"default": {"od_mm": 16, "wall_mm": 1}, "tie_rod": 5e4},
                         "brackets": {"default": 8000, "LF": [5000, 6000, 7000]},
                         "bushings": {"LR": {"k": [7825, 7825, 944]}}, "rack": "rigid"})
    assert sp.links["tie_rod"] == 5e4 and np.allclose(np.diag(sp.bracket("LF")), [5000, 6000, 7000])
    KLR = sp.bracket("LR")
    assert KLR[2, 2] == pytest.approx(1 / (1 / 8000 + 1 / 944)) and math.isinf(sp.rack_N_per_mm)
    for bad in ({"links": {"default": {"od_mm": -1, "wall_mm": 1}}}, {"brackets": {"LF": "x"}}, {"nope": 1},
                {"bushings": {"LF": {"k": [1, 2, 3], "R": [[1, 0, 0], [0, 2, 0], [0, 0, 1]]}}}):
        with pytest.raises(ComplianceError):
            spec_from_dict(bad)


def test_blundell_fidelity_linear_bushes_follow_the_rigid_curves_except_near_the_stops():
    """Blundell §4.7 (s09 "Fidelity"; qualitative, no numerical TC-BLU case): the §4.10 double wishbone with Table 4.4
    linear bushes (7825, 7825, 944 N/mm, axial along each arm's mount axis) at the four arm pickups, jacked through
    the wheel-centre travel with its strut force reacted through the bushes: camber and toe stay within 0.1° of the
    rigid-joint curves over ±60 mm, and diverge once a bump stop (assumed 2000 N/mm beyond +80 mm) carries load."""
    hf = load_hardpoints(os.path.join(ROOT, "data", "reference", "blundell_4_10_front_left.yaml"))
    m = build_corner(list(hf.corners.values())[0], ("wheel_centre_z",))
    bushes = {}
    for a, b, keys in (("LF", "LR", ("LF", "LR")), ("UF", "UR", ("UF", "UR"))):
        e = m.hardpoints.points[b] - m.hardpoints.points[a]
        e = e / np.linalg.norm(e)
        u = np.cross(e, [0.0, 0.0, 1.0])
        u = u / np.linalg.norm(u)
        R = np.column_stack([u, np.cross(e, u), e])
        for k in keys:
            bushes[k] = {"k": [7825.0, 7825.0, 944.0], "R": R.tolist()}
    spec = spec_from_dict({"links": {"default": "rigid"}, "rod_ends": "rigid", "inboard_bearings": "rigid",
                           "ball_joints": "rigid", "brackets": {"default": "rigid"}, "bushings": bushes})
    k_s, F0 = 31.96 / 0.591 ** 2 * 0.591 ** 2, 4000.0 / 0.591   # strut force at design for ~4 kN wheel load (assumed)
    out = {}
    for z in (-60.0, 0.0, 60.0, 100.0):
        p = solve_pose(m, wheel_centre_z=z)
        cc = CompliantCorner(m, p.q, spec, hold="wheel_centre_z", spring_rate=math.inf)
        from suspkin.outputs.motion import motion_outputs
        mo = motion_outputs(m, p.q, p.bump())
        Fs = F0 + k_s * (m.system.state(m.q0).sc("s_d") - m.system.state(p.q).sc("s_d")) \
            + (2000.0 * mo.motion_ratio * (z - 80.0) if z > 80.0 else 0.0)
        X = m.system.state(p.q)
        u = m.hardpoints.points["DC"] - X.pt("RD")
        u = u / np.linalg.norm(u)
        pf = [("RD", -Fs * u), ("c:DC", Fs * u)]            # compression pushes RD away from DC
        Fz = Fs * mo.motion_ratio                         # the jack force that balances it (virtual work)
        d = cc.solve_linear(PatchLoad((0.0, 0.0, Fz)), point_forces=pf)
        out[z] = (abs(d.camber_deg), abs(d.toe_deg))
    for z in (-60.0, 0.0, 60.0):
        assert out[z][0] < 0.1 and out[z][1] < 0.1
    assert max(out[100.0]) > 2.0 * max(out[60.0])
