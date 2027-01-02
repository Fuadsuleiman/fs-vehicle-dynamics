"""Compliance of every topology (parity 2, TOPOLOGIES gap 1): the generic compliant-element assembly
(``compliance.generic``) on the corner topologies (MacPherson, multilink, trailing / semi-trailing arm) and the axle
topologies (solid axles, twist beam); the double wishbone keeps its s09 structure.

References, per topology family:
* Maxwell reciprocity: the 6 × 6 Cartesian compliance at the wheel centre is symmetric (every corner example, both
  wheels of every axle example);
* the rigid limit: every stiffness × 1e6 gives a compliance 1e6 times smaller;
* a hand-derived single-element case: one elastic element in an otherwise rigid structure releases one freedom of
  the kinematic mechanism. With λ that element's elongation and v the mechanism's velocity per unit λ (the
  kinematic model's own velocity solve with the travel drivers held, not the compliance assembly), virtual work
  gives k λ = F·v_P, so λ = F·v_P / k and Δtoe = λ · dtoe/dλ. Used for the MacPherson tie rod, a multilink link,
  a solid-axle locator and the twist beam's spring; the trailing arm's single bush is solved by hand as the
  rotation ω of the rigid arm about its rigid pivot P2 (bush displacement ω × (P1 − P2), the wheel-centre height and
  the damper length held): a 5 × 5 KKT system written in the test.
"""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
from conftest import ROOT

from suspkin.compliance.corner import cartesian_compliance
from suspkin.compliance.generic import AxleCompliance, GenericCompliantCorner, compliant_corner
from suspkin.compliance.model import CompliantSpec
from suspkin.forces.structure import PatchLoad
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.rigid import upright_twist
from suspkin.outputs.wheel import contact_point_disc, spin_axis, toe_left
from suspkin.solver.constraints import Distance
from suspkin.solver.velocity import velocity
from suspkin.topology.axle import build_axle, load_axle, solve_axle

EX = os.path.join(ROOT, "data", "examples")
CORNERS = ["macpherson_blundell_2_3_2.yaml", "macpherson_dixon_strut_2d.yaml", "multilink_four_link.yaml",
           "multilink_knapczyk_five_rod.yaml", "multilink_blundell_4_10_two_arms.yaml", "trailing_arm_dixon.yaml",
           "semi_trailing_arm_dixon.yaml"]
AXLES = ["solid_axle_dixon_four_link.yaml", "solid_axle_dixon_panhard.yaml", "solid_axle_watts.yaml",
         "solid_axle_hotchkiss_leaf.yaml", "twist_beam.yaml"]
FY = PatchLoad((0.0, -1000.0, 0.0))


def _corner(name, drivers=None):
    hp = next(iter(load_hardpoints(os.path.join(EX, name)).corners.values()))
    return build_corner(hp, drivers) if drivers else build_corner(hp)


def _rigid(**kw):
    """Everything rigid unless named (no link, rod-end, bearing, bracket or rack compliance)."""
    base = dict(link_default=None, rod_end=None, inboard_bearing=None, ball_joint=None,
                bracket_default=math.inf, rack_N_per_mm=math.inf)
    base.update(kw)
    return CompliantSpec(**base)


@pytest.mark.parametrize("name", CORNERS)
def test_corner_cartesian_compliance_is_symmetric_and_positive(name):
    m = _corner(name)
    p = solve_pose(m)
    cc = compliant_corner(m, p.q, CompliantSpec(spring_N_per_mm=30.0))
    assert isinstance(cc, GenericCompliantCorner)
    C = cartesian_compliance(cc)
    assert np.abs(C - C.T).max() <= 1e-9 * np.abs(C).max()
    assert np.linalg.eigvalsh(0.5 * (C + C.T)).min() > -1e-12 * np.abs(C).max()
    d = cc.solve_linear(FY)
    assert d.ok and math.isfinite(d.toe_deg)
    shares = cc.contributions(FY, "toe")                     # Maxwell-Mohr shares add up to the linear response
    lin = math.degrees(float(cc.toe_conjugate_moment("toe") @ d.twist[3:]))
    assert sum(shares.values()) == pytest.approx(lin, rel=1e-7)
    assert sum(shares.values()) == pytest.approx(d.toe_deg, rel=1e-3)   # the exact toe of the rotated axis


@pytest.mark.parametrize("name", AXLES)
def test_axle_cartesian_compliance_is_symmetric_per_wheel(name):
    m = build_axle(load_axle(os.path.join(EX, name)))
    p = solve_axle(m)
    ac = AxleCompliance(m, p.q, CompliantSpec(), {n: 30.0 for n in m.springs})
    for side in ("left", "right"):
        C = ac.cartesian_compliance(side)
        assert np.abs(C - C.T).max() <= 1e-9 * np.abs(C).max(), side
    r = ac.solve_linear({"left": FY})
    assert r["left"].ok
    shares = ac.contributions({"left": FY}, "left", "toe")
    lin = math.degrees(float(ac.toe_conjugate_moment("left", "toe") @ r["left"].twist[3:]))
    assert sum(shares.values()) == pytest.approx(lin, rel=1e-7)
    assert sum(shares.values()) == pytest.approx(r["left"].toe_deg, rel=1e-3)


@pytest.mark.parametrize("name", CORNERS + ["axle:" + a for a in AXLES])
def test_rigid_limit(name):
    """Every stiffness × 1e6 (the springs too): the deflection 1e6 times smaller (linear in the compliances)."""
    spec = CompliantSpec(spring_N_per_mm=30.0)
    if name.startswith("axle:"):
        m = build_axle(load_axle(os.path.join(EX, name[5:])))
        q = solve_axle(m).q
        a = AxleCompliance(m, q, spec, {n: 30.0 for n in m.springs}).solve_linear({"left": FY})["left"]
        b = AxleCompliance(m, q, spec.scaled(1e6), {n: 3e7 for n in m.springs}).solve_linear({"left": FY})["left"]
    else:
        m = _corner(name)
        q = solve_pose(m).q
        a = GenericCompliantCorner(m, q, spec, spring_rate=30.0).solve_linear(FY)
        b = GenericCompliantCorner(m, q, spec.scaled(1e6), spring_rate=3e7).solve_linear(FY)
    assert np.linalg.norm(a.twist) > 0
    assert b.twist == pytest.approx(a.twist / 1e6, rel=1e-5, abs=1e-14 * np.linalg.norm(a.twist))


def _released(m, q, p, length_param, carrier, wc, sp, sign=1.0):
    """The kinematic mechanism released along one link length: v per unit λ, the patch velocity, dtoe/dλ."""
    S = m.system
    qd = velocity(S, q, p, {length_param: 1.0})
    X, V = S.state(q), S.velocity_state(qd)
    tw = upright_twist(X, V, None, carrier)
    C = X.pt(wc)
    a = X.pt(sp) - C
    a = a / np.linalg.norm(a)
    a = a if a[1] * sign >= 0 else -a
    P, _, _ = contact_point_disc(C, a, m.loaded_radius)
    Mm = np.diag([1.0, sign, 1.0])
    h = 1e-7
    a1 = a + h * np.cross(tw.omega, a)
    dtoe = (toe_left(Mm @ (a1 / np.linalg.norm(a1))) - toe_left(Mm @ a)) / h
    return tw.velocity_at(P), math.degrees(dtoe), qd


@pytest.mark.parametrize("name,link", [("macpherson_blundell_2_3_2.yaml", "tie_rod"),
                                       ("multilink_knapczyk_five_rod.yaml", "link_l2"),
                                       ("multilink_four_link.yaml", "toe_link")])
def test_single_elastic_link_by_hand(name, link):
    """One elastic link (k = 2000 N/mm) in a rigid corner, the wheel-centre height and the rack held, no spring:
    Δtoe = (F·v_P / k) dtoe/dλ from the kinematic velocity per unit link length; and the link force = F·v_P."""
    m = _corner(name)
    pose = solve_pose(m)
    k = 2000.0
    cc = GenericCompliantCorner(m, pose.q, _rigid(links={link: k}), spring_rate=0.0)
    assert [e.name for e in cc.elements] == [link]
    d = cc.solve_linear(FY)
    assert d.ok
    c = next(c for c in m.system.constraints if isinstance(c, Distance) and c.label.replace(" ", "_").lower() == link)
    carrier = tuple(kk for kk in m.upright_keys if kk in m.system.points)
    vP, dtoe, _ = _released(m, pose.q, pose.p, c.length_param, carrier, "WC", "SP")
    work = float(np.asarray(FY.force) @ vP)
    assert d.forces[link] == pytest.approx(work, rel=1e-7)
    assert d.toe_deg == pytest.approx(work / k * dtoe, rel=1e-6)


def test_solid_axle_single_elastic_locator_by_hand():
    """Four-link axle, the lower-left link elastic, both wheel-centre heights held, no springs: the released
    mechanism is the axle's motion per unit link length with heave and roll held (the axle model's drivers)."""
    m = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_four_link.yaml")))
    pose = solve_axle(m)
    k = 3000.0
    ac = AxleCompliance(m, pose.q, _rigid(links={"link_lower_left": k}), {n: 0.0 for n in m.springs})
    assert [e.name for e in ac.elements] == ["link_lower_left"]
    load = PatchLoad((-800.0, 600.0, 0.0), fx_brake=-800.0)
    r = ac.solve_linear({"left": load})
    c = next(c for c in m.system.constraints if isinstance(c, Distance) and c.label == "link lower_left")
    carrier = tuple(kk for kk in m.bodies["axle"] if kk in m.system.points)
    vP, dtoe, qd = _released(m, pose.q, pose.p, c.length_param, carrier, "WC_L", "SP_L")
    # brake on the housing: the whole patch wrench acts on the axle
    work = float(np.asarray(load.force) @ vP)
    assert r["left"].forces["link_lower_left"] == pytest.approx(work, rel=1e-7)
    assert r["left"].toe_deg == pytest.approx(work / k * dtoe, rel=1e-6)
    vPr, dtoe_r, _ = _released(m, pose.q, pose.p, c.length_param, carrier, "WC_R", "SP_R", -1.0)
    assert r["right"].toe_deg == pytest.approx(work / k * dtoe_r, rel=1e-6)       # one rigid axle: coupled


def test_twist_beam_single_spring_by_hand():
    """Twist beam, rigid bushes and beam, the left spring elastic (k = 25 N/mm), only the right wheel-centre height
    held: the released freedom is the left wheel's travel with the right one fixed (heave ½ + roll driver 1 per mm
    of left travel). A vertical patch force F_z: k ℓ'² λ = F_z v_Pz with ℓ' the spring length rate, so the left
    wheel centre rises by λ = F_z v_Pz / (k ℓ'²) and the spring force is k ℓ' λ."""
    m = build_axle(load_axle(os.path.join(EX, "twist_beam.yaml")))
    pose = solve_axle(m)
    k = 25.0
    rates = {"L": k, "R": 0.0}
    ac = AxleCompliance(m, pose.q, _rigid(), rates, hold_points=["WC_R"])
    load = PatchLoad((0.0, 0.0, 500.0))
    r = ac.solve_linear({"left": load})
    qd = 0.5 * pose.qd["heave"] + 1.0 * pose.qd["roll"]
    S = m.system
    X, V = S.state(pose.q), S.velocity_state(qd)
    assert float(V.pt("WC_L")[2]) == pytest.approx(1.0, abs=1e-12) and abs(float(V.pt("WC_R")[2])) < 1e-12
    tw = upright_twist(X, V, None, tuple(kk for kk in m.bodies["left"] if kk in S.points))
    C = X.pt("WC_L")
    a = (X.pt("SP_L") - C) / np.linalg.norm(X.pt("SP_L") - C)
    P, _, _ = contact_point_disc(C, a, m.loaded_radius)
    vPz = float(tw.velocity_at(P)[2])
    lp = float(qd[S.index(m.springs["L"])])
    lam = 500.0 * vPz / (k * lp * lp)
    assert r["left"].wc_mm[2] == pytest.approx(lam * float(V.pt("WC_L")[2]), rel=1e-7)
    assert abs(r["left"].forces[f"spring {m.springs['L']}"]) == pytest.approx(abs(k * lp * lam), rel=1e-7)


def test_trailing_arm_single_bush_by_hand():
    """Trailing arm, a single isotropic bush at P1 (K = 4000 N/mm), the pivot P2 rigid (spherical), the wheel-centre
    height and the damper length held (no spring compliance): the arm turns about P2 by ω with
    min ½ K |ω × r₁|² − F·(ω × r_P) subject to e_z·(ω × r_W) = 0 and û_d·(ω × r_D) = 0 (r from P2; û_d the damper
    direction): a 5 × 5 KKT system. Δtoe from the rotated spin axis; the bush force K |δ|."""
    m = _corner("trailing_arm_dixon.yaml")
    pose = solve_pose(m)
    K = 4000.0
    spec = _rigid(brackets={"P1": np.eye(3) * K})
    cc = GenericCompliantCorner(m, pose.q, spec, spring_rate=None)          # no rate: the damper length is locked
    d = cc.solve_linear(FY)
    assert d.ok
    X = m.system.state(pose.q)
    P = m.system.all_points(pose.q)

    def sk(v):
        return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    r1, rW = P["P1"] - P["P2"], P["WC"] - P["P2"]
    a = spin_axis(m, X)
    Pp, _, _ = contact_point_disc(P["WC"], a, m.loaded_radius)
    rP, rD = Pp - P["P2"], P["RD"] - P["P2"]
    ud = (P["RD"] - P["DC"]) / np.linalg.norm(P["RD"] - P["DC"])
    A = K * sk(r1).T @ sk(r1)                     # δ1 = ω × r1 = −[r1]× ω
    b = sk(rP) @ np.asarray(FY.force)             # F·(ω × rP) = ωᵀ ([rP]× F)
    Cm = np.vstack([-(np.array([0, 0, 1.0]) @ sk(rW)), -(ud @ sk(rD))])
    KKT = np.block([[A, Cm.T], [Cm, np.zeros((2, 2))]])
    om = np.linalg.solve(KKT, np.r_[b, 0.0, 0.0])[:3]
    assert d.twist[3:] == pytest.approx(om, rel=1e-7, abs=1e-14)
    a1 = a + np.cross(om, a)
    assert d.toe_deg == pytest.approx(math.degrees(toe_left(a1 / np.linalg.norm(a1)) - toe_left(a)), rel=1e-6)
    assert np.linalg.norm(d.forces["bracket P1"]) == pytest.approx(K * np.linalg.norm(np.cross(om, r1)), rel=1e-7)


def test_double_wishbone_keeps_its_s09_structure():
    from suspkin.compliance.corner import CompliantCorner
    from conftest import PUSHROD_YAML
    m = build_corner(next(iter(load_hardpoints(PUSHROD_YAML).corners.values())))
    assert type(compliant_corner(m, m.q0, CompliantSpec())) is CompliantCorner


def test_compliance_study_runs_on_a_macpherson_and_a_solid_axle(tmp_path):
    """The compliance study on a non-double-wishbone corner (MacPherson front) and an axle file (Panhard rear): the
    coefficients, the ranking (summing to the steer) and the 6 × 6 per axle."""
    import shutil

    import yaml

    from suspkin.compliance.study import load_compliance_study, run_compliance_study
    for f in ("macpherson_blundell_2_3_2.yaml", "solid_axle_dixon_panhard.yaml"):
        shutil.copy(os.path.join(EX, f), tmp_path / f)
    d = yaml.safe_load((tmp_path / "solid_axle_dixon_panhard.yaml").read_text(encoding="utf-8"))
    d["vehicle"] = {"spring_rate_N_per_mm": 35.0}
    (tmp_path / "solid_axle_dixon_panhard.yaml").write_text(yaml.safe_dump(d), encoding="utf-8")
    (tmp_path / "st.yaml").write_text(yaml.safe_dump({
        "schema": "suspkin.compliance/1", "axles": {"front": "macpherson_blundell_2_3_2.yaml",
                                                    "rear": "solid_axle_dixon_panhard.yaml"},
        "elements": {"spring": 30.0}}), encoding="utf-8")
    res = run_compliance_study(load_compliance_study(tmp_path / "st.yaml"))
    for ax in ("front", "rear"):
        r = res[ax]
        assert r.status == "OK", r.placards
        s = r.coefficients["steer_fy_inboard_deg_per_kN"]
        assert math.isfinite(s) and sum(r.ranking["fy_inboard"].values()) == pytest.approx(s, rel=1e-3)
        C = np.array(r.cartesian_compliance)
        assert C.shape == (6, 6) and np.abs(C - C.T).max() <= 1e-9 * np.abs(C).max()
    assert "steer_fy_inboard_deg_per_kN_R" in res["rear"].coefficients
