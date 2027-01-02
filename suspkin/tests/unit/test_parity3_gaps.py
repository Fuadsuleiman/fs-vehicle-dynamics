"""Parity 3: the five remaining TOPOLOGIES gaps of parity 2, each against an independent reference.

1. Tolerance stack-up on axle files (``tolerance.axle_stack_up``, ``axle_monte_carlo``, ``run_tolerance`` on an axle
   file): for small tolerances the Monte Carlo spread under uniform sampling equals the RSS band / √3 (σ of a uniform
   ±t error is t/√3), within the sampling error of a standard deviation; the worst case W = Σ|S|t ≥ RSS everywhere.
2. Steered solid axle (kingpins, knuckles, track rod, drag link): the closed-form trapezoid (Ackermann) linkage — for
   the solved left steer angle the right one from the four-bar loop closure by hand — and the s04 % Ackermann by hand;
   the s04 sign convention (yaw sense, left turn +; the inner wheel steers more on a rear-arm trapezoid); the mirrored
   axle (drag link on the other side) gives the mirrored steer angles.
3. Axle clearance in the setup checker: the lower links moved into the rims is a critical ``axle.clearance`` and the
   highest finding; without a wheel spec the only finding is the "not checked" warning.
4. Ball joints in the generic compliance assembly: rigid by default; finite when given; the rigid limit as the ball
   joint stiffness → ∞ equals the default; the 6 × 6 compliance with finite ball joints is symmetric (Maxwell).
5. Pitch centre of a car with an axle end (s03): a symmetric four-link rear axle's side-view instant centre by hand
   (intersection of the side-view projections of the lower and upper links, the heave motion being planar), and the
   pitch centre on the line from the rear contact point through it and on the front corner's side-view line.
"""
from __future__ import annotations

import copy
import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

EX = os.path.join(ROOT, "data", "examples")


# ------------------------------------------------------------------------------------------------ 1. tolerance
def test_axle_tolerance_monte_carlo_agrees_with_rss_and_worst_case_bounds_it(tmp_path):
    from suspkin.tolerance import axle_monte_carlo, axle_stack_up, axle_tolerance_spec, run_tolerance
    from suspkin.topology.axle import build_axle, load_axle
    path = os.path.join(EX, "solid_axle_dixon_panhard.yaml")
    ah = load_axle(path)
    doc = {"schema": "suspkin.tolerance/1", "default": 0.01, "travel": {"heave": [-20.0, 20.0], "roll": [1.5]},
           "outputs": ["camber_deg_L", "toe_deg_L", "bump_steer_deg_per_m_L", "roll_centre_z_mm",
                       "roll_steer_deg_per_deg"]}
    spec = axle_tolerance_spec(doc, ah, build_axle(ah).drivers)
    assert ("SP_L", 0) not in spec.coords and ("WC_L", 2) in spec.coords
    st = axle_stack_up(ah, spec)
    assert all(s.ok for s in st.status) and np.all(np.isfinite(st.S))
    W, R = st.worst_case, st.rss
    assert np.all(W >= R - 1e-15) and np.all(W <= math.sqrt(len(spec.coords)) * R + 1e-15)
    n = 300
    mc = axle_monte_carlo(st, n)
    assert mc.n_failed == 0
    live = R > 1e-9 * np.maximum(1.0, np.abs(st.nominal))
    ratio = math.sqrt(3.0) * mc.sample_std[live] / R[live]
    assert np.all(np.abs(ratio - 1.0) < 4.0 / math.sqrt(2.0 * n)), ratio      # 4 standard errors of a sample σ
    assert np.all(mc.nonlinearity_ratio < 0.01) and not np.any(mc.second_order)
    # the CLI / app path: run_tolerance dispatches on the axle schema; shares sum to one
    tol = tmp_path / "tol.yaml"
    tol.write_text(yaml.safe_dump({**doc, "points": {"P3": 0.5}, "allowed": [
        {"output": "roll_centre_z_mm", "travel": {"heave": [20.0], "roll": [1.5]}, "band": 1.0}]}), encoding="utf-8")
    st2, m2, al = run_tolerance(path, tol, mc=0)
    assert m2 is None and al is not None and al.scale > 0
    i = st2.spec.outputs.index("roll_centre_z_mm")
    assert sum(s for _, s, _, _ in st2.shares("roll_centre_z_mm", 0)) == pytest.approx(1.0)
    assert st2.shares("roll_centre_z_mm", 0)[0][0] == "P3"                       # the 0.5 mm Panhard chassis end
    assert st2.worst_case[i, 0] > st.worst_case[spec.outputs.index("roll_centre_z_mm"), 1]
    from suspkin.tolerance import report_markdown, stack_csv_rows
    assert "rear axle (solid_axle)" in report_markdown(st2, None, al)
    assert stack_csv_rows(st2)[0]["unit"] in ("deg", "mm", "deg/m", "deg/deg")


# ------------------------------------------------------------------------------------------------ 2. steered axle
T_KP, ARM, BETA, ZK, WB = 1400.0, 150.0, math.radians(15.0), 300.0, 2500.0


def _steered(mirror: bool = False) -> dict:
    """A four-link front beam axle with vertical kingpins at y = ±T/2, rear steering arms of length a at β inward of
    the x axis (a trapezoid), the track rod TA_L–TA_R and a drag link from a lateral slider to one arm."""
    pts = {"P1": [600, 300, 250], "P2": [300, 200, 400], "P5": [100, 500, 200], "P6": [50, 70, 400],
           "KL_L": [0, T_KP / 2, ZK - 100], "KU_L": [0, T_KP / 2, ZK + 100], "WC_L": [0, 780, 300],
           "SP_L": [0, 680, 300], "TA_L": [-ARM * math.cos(BETA), T_KP / 2 - ARM * math.sin(BETA), ZK],
           "SS_L": [0, 450, 300], "SC_L": [0, 450, 600]}
    for k in list(pts):
        if k.endswith("_L"):
            pts[k[:-2] + "_R"] = [pts[k][0], -pts[k][1], pts[k][2]]
    pts.update(P3=[300, -200, 400], P4=[600, -300, 250], P7=[50, -70, 400], P8=[100, -500, 200])
    side = "R" if mirror else "L"
    pts["DL"] = [-ARM * math.cos(BETA), 0.0, ZK]
    return {"schema": "suspkin.axle/1", "name": "steered beam axle", "axle": "front",
            "conventions": {"frame": "ISO8855", "units": "mm", "origin": "ground, mid-track, axle line"},
            "topology": {"suspension": "solid_axle", "locators": [
                {"type": "link", "name": "lower_left", "chassis": "P1", "axle": "P5"},
                {"type": "link", "name": "upper_left", "chassis": "P2", "axle": "P6"},
                {"type": "link", "name": "upper_right", "chassis": "P3", "axle": "P7"},
                {"type": "link", "name": "lower_right", "chassis": "P4", "axle": "P8"}],
                "springs": [{"name": "L", "axle": "SS_L", "chassis": "SC_L"}, {"name": "R", "axle": "SS_R",
                                                                             "chassis": "SC_R"}],
                "steering": {"arms": ["TA_L", "TA_R"],
                             "drag_link": {"chassis": "DL", "arm": f"TA_{side}", "axis": [0, -1 if mirror else 1, 0]}}},
            "points": pts, "wheel": {"loaded_radius": 300.0}, "vehicle": {"wheelbase_mm": WB}}


def _trapezoid_right(dl: float) -> float:
    """Closed form: the right steer angle (yaw sense) of the trapezoid for a left steer angle ``dl`` (rad). Arm ends
    A_L(δ) = K_L + a R(δ) u_L, A_R(δ) = K_R + a R(δ) u_R with u_L = (−cos β, −sin β), u_R = (−cos β, +sin β); the
    track rod keeps |A_L − A_R| = ℓ = T − 2 a sin β. With D = A_L − K_R: D·R(δ_R)u_R = (|D|² + a² − ℓ²)/(2a), so
    δ_R = φ_D − φ_u ± acos(c / |D|) (the branch through δ_R = 0 at δ_L = 0)."""
    KL, KR = np.array([0.0, T_KP / 2]), np.array([0.0, -T_KP / 2])
    uL, uR = np.array([-math.cos(BETA), -math.sin(BETA)]), np.array([-math.cos(BETA), math.sin(BETA)])
    rot = lambda d, u: np.array([math.cos(d) * u[0] - math.sin(d) * u[1], math.sin(d) * u[0] + math.cos(d) * u[1]])
    ell = T_KP - 2 * ARM * math.sin(BETA)
    D = KL + ARM * rot(dl, uL) - KR
    c = (D @ D + ARM ** 2 - ell ** 2) / (2 * ARM)
    phi = math.atan2(D[1], D[0]) - math.atan2(uR[1], uR[0])
    cands = [phi + s * math.acos(c / math.hypot(*D)) for s in (1, -1)]
    cands = [math.atan2(math.sin(x), math.cos(x)) for x in cands]
    return min(cands, key=abs)


def test_steered_solid_axle_trapezoid_against_the_closed_form_and_s04_ackermann():
    from suspkin.outputs.steering import ideal_outer_angle
    from suspkin.topology.axle import axle_from_dict, axle_outputs, build_axle, solve_axle
    m = build_axle(axle_from_dict(_steered()))
    assert m.drivers == ("heave", "roll", "steer") and m.mobility == 3 == m.grubler.mobility
    assert not m.mobility_report().issues
    o0 = axle_outputs(solve_axle(m))
    assert o0["steer_deg_L"] == pytest.approx(0.0, abs=1e-12) and o0["steer_axis_track_mm"] == pytest.approx(T_KP)
    for s in (-40.0, -15.0, 8.0, 25.0, 40.0):
        o = axle_outputs(solve_axle(m, None, steer_mm=s))
        dl, dr = math.radians(o["steer_deg_L"]), math.radians(o["steer_deg_R"])
        assert math.degrees(dr) == pytest.approx(math.degrees(_trapezoid_right(dl)), abs=1e-8)
        # s04: yaw sense, δ_L = −Δtoe_L, δ_R = +Δtoe_R; the drag link pushed left (+y) turns the wheels right
        assert o["steer_deg_L"] == pytest.approx(-(o["toe_deg_L"] - o0["toe_deg_L"]), abs=1e-12)
        assert o["steer_deg_R"] == pytest.approx(o["toe_deg_R"] - o0["toe_deg_R"], abs=1e-12)
        assert np.sign(o["steer_deg_L"]) == -np.sign(s)
        inner, outer = (dl, dr) if dl + dr > 0 else (-dr, -dl)
        assert abs(inner) > abs(outer)                     # rear arms angled inward: pro-Ackermann
        ack = 100.0 * (inner - outer) / (inner - ideal_outer_angle(inner, T_KP, WB))
        assert o["ackermann_pct"] == pytest.approx(ack, abs=1e-9) and 0.0 < ack < 100.0
        assert o["camber_deg_L"] == pytest.approx(o0["camber_deg_L"], abs=1e-9)   # vertical kingpin, no camber


def test_steered_solid_axle_mirror_and_named_errors():
    from suspkin.topology.axle import AxleError, axle_from_dict, axle_outputs, build_axle, solve_axle
    m, mm = build_axle(axle_from_dict(_steered())), build_axle(axle_from_dict(_steered(mirror=True)))
    for s, h, r in ((20.0, 0.0, 0.0), (-30.0, 15.0, 0.0), (12.0, -10.0, 1.5)):
        o = axle_outputs(solve_axle(m, None, h, r, steer_mm=s))
        p = axle_outputs(solve_axle(mm, None, h, -r, steer_mm=s))
        assert p["steer_deg_L"] == pytest.approx(-o["steer_deg_R"], abs=1e-9)
        assert p["steer_deg_R"] == pytest.approx(-o["steer_deg_L"], abs=1e-9)
        assert p["camber_deg_L"] == pytest.approx(o["camber_deg_R"], abs=1e-9)
        assert p["toe_deg_L"] == pytest.approx(o["toe_deg_R"], abs=1e-9)
    from suspkin.clearance.axle import axle_clearance_sweep
    d = _steered()
    d["wheel"]["rim_preset"] = "road_16in"                # the track rod and drag link are in the clearance scene
    res = axle_clearance_sweep(build_axle(axle_from_dict(d)), heave=(-20.0, 20.0, 20.0), roll=(0.0, 0.0, 1.0))
    assert {"track_rod~rim_L", "drag_link~rim_L", "axle_tube~track_rod"} <= {r.pair for r in res.results}
    assert all(r.ok for r in res.results)
    d = _steered()
    del d["topology"]["steering"]["drag_link"]
    with pytest.raises(AxleError, match="drag_link"):
        axle_from_dict(d)
    tb = yaml.safe_load(open(os.path.join(EX, "twist_beam.yaml"), encoding="utf-8"))
    tb["topology"]["steering"] = _steered()["topology"]["steering"]
    with pytest.raises(AxleError, match="only a solid axle"):
        axle_from_dict(tb)


# ------------------------------------------------------------------------------------------------ 3. checker
def _axle_rep(doc):
    from suspkin.diagnostics.axle_checks import diagnose_axle
    from suspkin.diagnostics.thresholds import load_thresholds
    from suspkin.topology.axle import axle_from_dict
    return diagnose_axle(axle_from_dict(doc), load_thresholds("road"))


def test_axle_clearance_in_the_checker_bad_car_and_no_wheel_spec():
    SEVERITY_RANK = {"info": 0, "warning": 1, "critical": 2}
    four = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_four_link.yaml"), encoding="utf-8"))
    rep = _axle_rep(four)                              # no wheel spec: the named "not checked" warning only
    assert [(f.id, f.severity) for f in rep.findings] == [("axle.clearance", "warning")]
    assert "not checked" in rep.findings[0].title and rep.findings[0].data["rim"] == "missing"
    four["wheel"]["rim_preset"] = "road_16in"
    assert not _axle_rep(four).findings
    bad = copy.deepcopy(four)                          # the lower links 120 mm outboard, into the rims
    bad["points"].update(P5=[100, 620, 200], P1=[600, 420, 250], P8=[100, -620, 200], P4=[600, -420, 250])
    f = _axle_rep(bad).findings
    top = max(f, key=lambda x: SEVERITY_RANK[x.severity])
    assert top.id == "axle.clearance" and top.severity == "critical" and "rim" in top.title and top.measured < 0
    assert {x.id for x in f} == {"axle.clearance"}


# ------------------------------------------------------------------------------------------------ 4. ball joints
@pytest.mark.parametrize("name,joints", [("macpherson_blundell_2_3_2.yaml", {"LBJ"}),
                                         ("multilink_four_link.yaml", {"A1O"}),
                                         ("multilink_blundell_4_10_two_arms.yaml", {"A1O", "A2O"}),
                                         ("trailing_arm_dixon.yaml", set())])
def test_generic_ball_joints_rigid_default_rigid_limit_and_maxwell(name, joints):
    from suspkin.compliance.corner import cartesian_compliance
    from suspkin.compliance.generic import GenericCompliantCorner
    from suspkin.compliance.model import Bearing, CompliantSpec, spec_from_dict
    from suspkin.forces.structure import PatchLoad
    from suspkin.model import build_corner, load_hardpoints
    m = build_corner(next(iter(load_hardpoints(os.path.join(EX, name)).corners.values())))
    names = lambda cc: {e.name[len("ball joint "):] for e in cc.elements if e.name.startswith("ball joint")}
    rigid = GenericCompliantCorner(m, m.q0, CompliantSpec())
    assert not names(rigid)                            # the default: rigid ball joints
    soft = GenericCompliantCorner(m, m.q0, CompliantSpec(generic_ball_joint=Bearing(4000.0, 1500.0)))
    assert names(soft) == joints
    L = PatchLoad((800.0, -1500.0, 300.0), (0.0, 0.0, 2.0e4))
    d0 = rigid.solve_linear(L)
    for f in (1e4, 1e6, 1e8):                          # the rigid limit: error falls as 1/k
        cc = GenericCompliantCorner(m, m.q0, CompliantSpec(generic_ball_joint=Bearing(4000.0 * f, 1500.0 * f)))
        d = cc.solve_linear(L)
        assert np.abs(d.twist - d0.twist).max() <= 50.0 / f * np.abs(d0.twist).max()
    C = cartesian_compliance(soft)
    assert np.abs(C - C.T).max() <= 1e-9 * np.abs(C).max()           # Maxwell reciprocity
    if joints:
        assert soft.solve_linear(L).toe_deg != pytest.approx(d0.toe_deg, abs=1e-6)
        sp = spec_from_dict({"ball_joints": {"radial_N_per_mm": 4000.0, "axial_N_per_mm": 1500.0}})
        assert sp.generic_ball_joint == Bearing(4000.0, 1500.0)
        assert sp.scaled(2.0).generic_ball_joint == Bearing(8000.0, 3000.0)


# ------------------------------------------------------------------------------------------------ 5. pitch centre
def _four_link_rear() -> tuple[dict, tuple[float, float]]:
    """Symmetric four-link: lower links parallel to x in plan, chassis (500, ±400, 200) → axle (0, ±400, 150) (side
    view z = 150 + 0.1 x); upper links triangulated, chassis (400, ±150, 380) → axle (0, ±300, 400) (side view
    z = 400 − 0.05 x). By hand the side-view instant centre is x = 250 / 0.15 = 1666.67 mm, z = 316.67 mm."""
    pts = {"P1_L": [500, 400, 200], "P5_L": [0, 400, 150], "P2_L": [400, 150, 380], "P6_L": [0, 300, 400],
           "WC_L": [0, 700, 300], "SP_L": [0, 600, 300], "SS_L": [0, 450, 300], "SC_L": [0, 450, 600]}
    doc = {"schema": "suspkin.axle/1", "name": "hand four-link", "axle": "rear",
           "conventions": {"frame": "ISO8855", "units": "mm", "origin": "ground, mid-track, axle line"},
           "symmetric": True,
           "topology": {"suspension": "solid_axle", "locators": [
               {"type": "link", "name": f"{n}_{s}", "chassis": f"{c}_{s}", "axle": f"{a}_{s}"}
               for s in ("L", "R") for n, c, a in (("lower", "P1", "P5"), ("upper", "P2", "P6"))],
               "springs": [{"name": "L", "axle": "SS_L", "chassis": "SC_L"},
                           {"name": "R", "axle": "SS_R", "chassis": "SC_R"}]},
           "points": pts, "wheel": {"loaded_radius": 300.0}}
    x = 250.0 / 0.15
    return doc, (x, 150.0 + 0.1 * x)


def test_pitch_centre_of_a_car_with_an_axle_end_from_the_hand_four_link_svic(tmp_path):
    from suspkin.vehicle import VehicleMotion, build_vehicle, pose_channels
    from suspkin.vehicle.solve import solve_motion
    doc, (xe, ze) = _four_link_rear()
    rear = tmp_path / "rear.yaml"
    rear.write_text(yaml.safe_dump(doc), encoding="utf-8")
    wb = 2600.0
    vm = build_vehicle(os.path.join(EX, "double_wishbone_pullrod.yaml"), str(rear), offsets={"rear": (-wb, 0.0, 0.0)},
                       ref_point=(-wb / 2, 0.0, 0.0), ground_fit=False)
    ch = pose_channels(solve_motion(vm, VehicleMotion()), gradients=False)
    assert ch["rear.axle.svic_x_mm_L"] == pytest.approx(xe - wb, abs=1e-6)       # the axle's SVIC = hand IC
    assert ch["rear.axle.svic_z_mm_L"] == pytest.approx(ze, abs=1e-6)
    for side, f, r in (("left", "FL", "RL"), ("right", "FR", "RR")):
        X, Z = ch[f"pitch_centre_{side}_x_mm"], ch[f"pitch_centre_{side}_z_mm"]
        assert ch[f"pitch_centre_{side}_at_infinity"] == 0.0

        def on_line(px, pz, qx, qz):                   # (X, Z) on the line through (px, pz) and (qx, qz)
            return (qx - px) * (Z - pz) - (qz - pz) * (X - px)
        rx, rz = ch[f"{r}.cp_x_mm"], ch[f"{r}.cp_z_mm"]
        assert on_line(rx, rz, xe - wb, ze) == pytest.approx(0.0, abs=1e-6 * wb * wb)
        fx, fz = ch[f"{f}.cp_x_mm"], ch[f"{f}.cp_z_mm"]
        assert on_line(fx, fz, ch[f"front.svic_{side}_x_mm"], ch[f"front.svic_{side}_z_mm"]) == \
            pytest.approx(0.0, abs=1e-6 * wb * wb)
