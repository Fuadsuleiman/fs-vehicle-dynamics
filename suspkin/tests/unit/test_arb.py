"""Anti-roll bar: stiffness models, lever kinematics, motion ratio, roll stiffness, vehicle coupling, drop-link loads
(s05 "Damper ratio and ARB motion ratio", s09 "Rotational springs and ARBs", D36 transmission angle)."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
import yaml

from suspkin.arb import (ARBError, arb_from_dict, arb_summary, drop_link_forces, lever_state, size_bar_for_target,
                         torsion_rate)
from suspkin.arb.kinematics import corner_arb_outputs
from suspkin.arb.model import NMDEG_TO_NMMRAD, Blade, arb_from_file, default_active_length, series
from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
STUDY = os.path.join(ROOT, "studies", "ulm019_arb.yaml")
DEG = 180.0 / math.pi


def _bar(axle: str, k: float = 12.0) -> object:
    doc = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"][axle]
    doc = dict(doc, stiffness={"at_bar_Nm_per_deg": k})
    return arb_from_dict(doc)


@pytest.fixture(scope="module")
def front():
    hf = load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml"))
    return build_corner([c for c in hf.corners.values() if c.side == "left"][0])


def test_bar_stiffness_models():
    """G J / L with J = π(OD⁴ − ID⁴)/32 (Blundell eq 6.3, the Simscape template's comment); the T-bar's two half
    bars (2|J − B|); blades in series 1/K = 1/K_t + 2/(k_tip a²); bad sizes raise. The blade is checked here only
    flat (0°) and edge-on (90°), where the old I(θ) form and the unsymmetric-bending (free-tip) form agree; the
    angles in between, where the old form was wrong for a drop link with rod ends (audit physics #1), are
    ``test_blade_tip_rate_free_tip_unsymmetric_bending``."""
    k = torsion_rate(16.0, 13.0, 400.0, 79_300.0)
    assert k == pytest.approx(79_300.0 * math.pi * (16 ** 4 - 13 ** 4) / 32 / 400.0, rel=1e-14)
    assert torsion_rate(20.0, 0.0, 500.0) == pytest.approx(79_300.0 * math.pi * 20 ** 4 / 32 / 500, rel=1e-14)
    J, B = np.array([0.0, 200.0, 0.0]), np.array([0.0, 0.0, 0.0])
    assert default_active_length("t_bar", J, B) == 400.0 and default_active_length("u_bar", J, B) == 400.0
    bl = Blade(25.0, 4.0, 80.0, 0.0)
    kt0 = 3 * 210_000 * 25 * 4 ** 3 / 12 / 80 ** 3
    assert bl.tip_rate_N_per_mm() == pytest.approx(kt0, rel=1e-14)
    assert Blade(25.0, 4.0, 80.0, 90.0).tip_rate_N_per_mm() == pytest.approx(kt0 * (25 / 4) ** 2, rel=1e-12)
    doc = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"]["front"]
    blade = arb_from_dict(dict(doc, type="blade", blade={"width_mm": 25, "thickness_mm": 4, "length_mm": 100},
                               stiffness={"bar": {"od_mm": 16, "id_mm": 13}}))
    kb = Blade(25, 4, 100).rotational_rate_Nmm_per_rad()
    assert blade.stiffness.k_Nmm_per_rad == pytest.approx(series(blade.stiffness.torsion_Nmm_per_rad, kb / 2), rel=1e-14)
    assert blade.stiffness.active_length_mm == pytest.approx(2 * 214.04)
    with pytest.raises(ARBError):
        torsion_rate(10.0, 12.0, 100.0)
    with pytest.raises(ARBError):
        arb_from_dict(dict(doc, stiffness={"at_bar_Nm_per_deg": 1, "bar": {"od_mm": 1}}))
    with pytest.raises(ARBError):
        arb_from_dict(dict(doc, points={**doc["points"], "bearing": doc["points"]["junction"]}))


def _blade_rate_principal_axes(b, t, L, theta_deg, E, tip):
    """Independent blade tip rate along the drop-link force, from the principal-axis decomposition (no use of the
    code's formula): the tip stiffness matrix in the principal frame is diag(3EI₁/L³, 3EI₂/L³); rotated into the load
    frame (n along the force, l across it) it is K = R diag(k₁, k₂) Rᵀ. A guided tip (l held) has rate K_nn; a free
    tip (l free, the drop link's rod ends carry no force across the link) is the static condensation
    K_nn − K_nl²/K_ll. Checked against the compliance route: decompose F into the principal axes, deflect each by
    F_i L³/(3 E I_i) and project the deflection back on F."""
    I1, I2 = b * t ** 3 / 12.0, t * b ** 3 / 12.0
    k1, k2 = 3 * E * I1 / L ** 3, 3 * E * I2 / L ** 3
    th = math.radians(theta_deg)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])   # principal -> load frame
    K = R.T @ np.diag([k1, k2]) @ R          # load frame (n, l): n = cos θ e₁ + sin θ e₂
    n = np.array([math.cos(th), math.sin(th)])
    d = n[0] / k1 * np.array([1.0, 0.0]) + n[1] / k2 * np.array([0.0, 1.0])      # deflection per unit F (principal)
    k_compliance = 1.0 / float(n @ d)
    if tip == "guided":
        return float(K[0, 0])
    k_cond = float(K[0, 0] - K[0, 1] ** 2 / K[1, 1])
    assert k_cond == pytest.approx(k_compliance, rel=1e-12)
    return k_cond


@pytest.mark.parametrize("theta", [30.0, 45.0, 75.0])
def test_blade_tip_rate_free_tip_unsymmetric_bending(theta):
    """Audit physics #1 (D44): the drop link with rod ends leaves the blade tip free sideways, so the blade bends in
    unsymmetric bending: compliance along the load L³/(3E) (cos²θ/I₁ + sin²θ/I₂). The old form 3E I(θ)/L³ with
    I(θ) = I₁cos²θ + I₂sin²θ holds only for a tip guided on the load line; it is kept as ``tip: guided``. 25 × 3 ×
    80 mm steel blade: at 45° the free tip is 3E/L³ · 2 I₁I₂/(I₁ + I₂) = 136.46 N/mm (hand), the guided 2437.9."""
    b, t, L, E = 25.0, 3.0, 80.0, 210_000.0
    free = Blade(b, t, L, theta, E).tip_rate_N_per_mm()
    guided = Blade(b, t, L, theta, E, tip="guided").tip_rate_N_per_mm()
    assert free == pytest.approx(_blade_rate_principal_axes(b, t, L, theta, E, "free"), rel=1e-12)
    assert guided == pytest.approx(_blade_rate_principal_axes(b, t, L, theta, E, "guided"), rel=1e-12)
    assert free < guided
    if theta == 45.0:
        I1, I2 = b * t ** 3 / 12, t * b ** 3 / 12
        assert free == pytest.approx(3 * E / L ** 3 * 2 * I1 * I2 / (I1 + I2), rel=1e-12)
        assert free == pytest.approx(136.46, abs=0.01) and guided == pytest.approx(2437.87, abs=0.01)
    assert Blade(b, t, L, theta, E).rotational_rate_Nmm_per_rad() == pytest.approx(free * L * L, rel=1e-14)


def test_blade_free_and_guided_agree_flat_and_edge_on_and_bad_tip_raises():
    """At 0° and 90° the load is along a principal axis: no coupling, both tip conditions give 3EI₁/L³ and 3EI₂/L³."""
    for th, I in ((0.0, 25 * 4 ** 3 / 12), (90.0, 4 * 25 ** 3 / 12)):
        for tip in ("free", "guided"):
            assert Blade(25.0, 4.0, 80.0, th, tip=tip).tip_rate_N_per_mm() == pytest.approx(
                3 * 210_000 * I / 80 ** 3, rel=1e-12)
    with pytest.raises(ARBError, match="tip"):
        Blade(25.0, 4.0, 80.0, 30.0, tip="clamped")
    with pytest.raises(ARBError):
        Blade(0.0, 4.0, 80.0)


def test_blade_bar_end_to_end_stiffness_at_45_deg():
    """End to end (``suspkin.arb/1`` dict -> BarStiffness): 16 × 1.5 mm steel tube over 428.08 mm (the default
    active length |J_L − J_R|) in series with two 25 × 3 × 80 mm blades at 45°, tip free by default. Hand: K_t = G J/L,
    k_tip = 3E/L_b³ · 2 I₁I₂/(I₁+I₂), each blade k_tip L_b² at the bar, 1/K = 1/K_t + 2/(k_tip L_b²). ``tip: guided``
    in the blade block selects the old form."""
    doc = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"]["front"]
    blade = {"width_mm": 25, "thickness_mm": 3, "length_mm": 80, "angle_deg": 45}
    spec = arb_from_dict(dict(doc, type="blade", blade=blade, stiffness={"bar": {"od_mm": 16, "id_mm": 13}}))
    G, E, La, Lb = 79_300.0, 210_000.0, 2 * 214.04, 80.0
    Kt = G * math.pi * (16 ** 4 - 13 ** 4) / 32 / La
    I1, I2 = 25 * 3 ** 3 / 12, 3 * 25 ** 3 / 12
    kb = 3 * E / Lb ** 3 * 2 * I1 * I2 / (I1 + I2) * Lb ** 2
    K = 1.0 / (1.0 / Kt + 2.0 / kb)
    assert spec.blade.tip == "free"
    assert spec.stiffness.k_Nmm_per_rad == pytest.approx(K, rel=1e-6)
    assert spec.stiffness.k_Nm_per_deg == pytest.approx(K / NMDEG_TO_NMMRAD, rel=1e-6)
    g = arb_from_dict(dict(doc, type="blade", blade=dict(blade, tip="guided"), stiffness={"bar": {"od_mm": 16,
                                                                                               "id_mm": 13}}))
    kbg = 3 * E / Lb ** 3 * (I1 + I2) / 2 * Lb ** 2
    assert g.stiffness.k_Nmm_per_rad == pytest.approx(1.0 / (1.0 / Kt + 2.0 / kbg), rel=1e-6)
    assert spec.to_dict()["blade"]["tip"] == "free"
    with pytest.raises(ARBError, match="tip"):
        arb_from_dict(dict(doc, type="blade", blade=dict(blade, tip="slider"), stiffness={"bar": {"od_mm": 16}}))


def test_blade_bar_sizing_uses_the_free_tip(front):
    """size_bar_for_target with 45° blades: the torsion part is sized so torsion + two free-tip blades in series give
    the wheel target; the blade part is the free-tip rate (hand formula), not the guided one."""
    doc = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"]["front"]
    blade = {"width_mm": 25, "thickness_mm": 4, "length_mm": 80, "angle_deg": 45}
    spec = arb_from_dict(dict(doc, type="blade", blade=blade, stiffness={"at_bar_Nm_per_deg": 1.0}))
    T = 1209.36
    sized = size_bar_for_target(spec, front, T, 150.0)
    I1, I2 = 25 * 4 ** 3 / 12, 4 * 25 ** 3 / 12
    kb = 3 * 210_000 / 80 ** 3 * 2 * I1 * I2 / (I1 + I2) * 80 ** 2
    assert sized.stiffness.blade_Nmm_per_rad == pytest.approx(kb, rel=1e-12)
    assert arb_summary(sized, front, T).k_phi_Nm_per_deg == pytest.approx(150.0, rel=1e-9)
    kt = sized.stiffness.torsion_Nmm_per_rad
    assert 1.0 / sized.stiffness.k_Nmm_per_rad == pytest.approx(1.0 / kt + 2.0 / kb, rel=1e-12)


def test_simscape_four_point_lever_arb_is_the_same_model():
    """The Simscape template's AntiRollBar_Droplink_Rod_Lever4Points (Vehicle_data_dwpushrod.m, SuspA1): sSuspension
    (drop link on the bellcrank), sOutboard (lever end), sInboard (bar junction), sMount (bar bearing) are the four
    spreadsheet points; its "ARB Flex" revolute with k = 30.96 N·m/deg is the end-to-end bar stiffness."""
    pts = {"rocker_end": [-0.0143, 0.16591, 0.35], "lever_end": [0.14255, 0.162, 0.34],
           "junction": [0.126, 0.1595, 0.28], "bearing": [0.126, 0.08, 0.28]}
    spec = arb_from_dict({"type": "t_bar", "points": {k: [1e3 * x for x in v] for k, v in pts.items()},
                          "stiffness": {"at_bar_Nm_per_deg": 30.96}})
    assert abs(spec.axis[1]) == pytest.approx(1.0)               # the bar runs laterally, sInboard -> sMount
    assert spec.stiffness.k_Nmm_per_rad == pytest.approx(30.96 * NMDEG_TO_NMMRAD)
    assert spec.lever_arm_mm == pytest.approx(math.hypot(16.55, 60.0), abs=0.02)


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_lever_rate_and_transmission_against_differences(axle):
    """θ′ from the velocity solution equals a central difference of the closed-form lever angle (±0.01 mm) over
    travel; at design the assumed geometry has a 90° transmission angle and θ = 0 (design root)."""
    hf = load_hardpoints(os.path.join(ROOT, "data", f"ulm019_{axle}.yaml"))
    m = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    spec = _bar(axle)
    p0 = solve_pose(m)
    o = corner_arb_outputs(spec, m, p0)
    assert abs(o["arb_lever_angle_deg"]) < 1e-9 and o["arb_transmission_deg"] == pytest.approx(90.0, abs=1e-9)
    for z in (-20.0, 0.0, 25.0):
        p = solve_pose(m, wheel_centre_z=z)
        r = corner_arb_outputs(spec, m, p)["arb_rate_deg_per_mm"]
        th = [lever_state(spec, m, solve_pose(m, wheel_centre_z=z + s).q).theta for s in (0.01, -0.01)]
        assert r == pytest.approx((th[0] - th[1]) / 0.02 * DEG, rel=1e-6)
        # drop link length is preserved
        st = lever_state(spec, m, p.q)
        assert np.linalg.norm(st.L - st.D) == pytest.approx(spec.drop_link_length_mm, abs=1e-9)


def test_closed_form_wheel_rates_and_roll_stiffness_s05(front):
    """s05: K_φ,ARB = K_bar R_A² T², wheel rate 2 K_bar R_A² in pure roll, K_bar R_A² one-sided, 0 in heave; sizing
    for a wheel target returns that target."""
    spec = _bar("front", 12.0)
    T = 1209.36
    s = arb_summary(spec, front, T)
    ra = s.rate_deg_per_mm / DEG
    K = 12.0 * NMDEG_TO_NMMRAD
    assert s.k_phi_Nmm_per_rad == pytest.approx(K * ra * ra * T * T, rel=1e-14)
    assert s.wheel_rate_roll_N_per_mm == pytest.approx(2 * K * ra * ra)
    assert s.wheel_rate_one_sided_N_per_mm == pytest.approx(K * ra * ra) and s.wheel_rate_heave_N_per_mm == 0.0
    sized = size_bar_for_target(spec, front, T, 300.0)
    assert arb_summary(sized, front, T).k_phi_Nm_per_deg == pytest.approx(300.0, rel=1e-12)
    od = sized.stiffness.od_mm
    assert torsion_rate(od, 0.0, sized.stiffness.active_length_mm) == pytest.approx(sized.stiffness.k_Nmm_per_rad,
                                                                                    rel=1e-12)


@pytest.fixture(scope="module")
def vm_arb():
    from suspkin.vehicle import build_vehicle
    vm = build_vehicle(os.path.join(ROOT, "data", "ulm019_front.yaml"), os.path.join(ROOT, "data", "ulm019_rear.yaml"))
    return vm.with_arb("front", _bar("front", 12.0)).with_arb("rear", _bar("rear", 40.0))


def test_vehicle_bar_couples_in_roll_and_adds_nothing_in_heave(vm_arb):
    """Heave: no twist and dθ_tw/dz = 0 (both levers turn alike). Roll: dθ_tw/dφ from the roll columns equals a
    central difference of the twist over ±0.05° and is close to R_A T (contact vs wheel-centre track and scrub);
    the bar torque is K θ_tw."""
    from suspkin.vehicle import VehicleMotion, pose_channels, solve_motion
    ch = pose_channels(solve_motion(vm_arb, VehicleMotion(heave_mm=12.0)))
    for ax in ("front", "rear"):
        assert abs(ch[f"{ax}.arb_twist_deg"]) < 1e-9 and abs(ch[f"{ax}.arb_twist_per_heave_deg_per_mm"]) < 1e-9
        assert ch[f"{ax}.arb_droplink_left_N"] == pytest.approx(0.0, abs=1e-6)
    c0 = pose_channels(solve_motion(vm_arb, VehicleMotion()))
    tw = [pose_channels(solve_motion(vm_arb, VehicleMotion(roll_deg=s)))["front.arb_twist_deg"] for s in (0.05, -0.05)]
    assert c0["front.arb_twist_per_roll"] == pytest.approx((tw[0] - tw[1]) / 0.1, rel=1e-5)
    ra = c0["FL.arb_rate_deg_per_mm"] / DEG
    assert abs(c0["front.arb_twist_per_roll"]) == pytest.approx(abs(ra) * vm_arb.track_mm("front"), rel=0.02)
    c1 = pose_channels(solve_motion(vm_arb, VehicleMotion(roll_deg=1.5)))
    assert c1["front.arb_torque_Nm"] == pytest.approx(12.0 * c1["front.arb_twist_deg"], rel=1e-12)


def test_roll_stiffness_split_and_gradient_include_the_bars(vm_arb):
    """roll_stiffness adds K_bar R_A² T² to each axle (springs + ARB = suspension); the velocity form K (dθ_tw/dφ)²
    agrees within 1 %; the split moves toward the barred axle and every gradient drops."""
    from suspkin.vehicle.static import roll_stiffness
    veh = yaml.safe_load(open(os.path.join(ROOT, "studies", "ulm019_loads.yaml"), encoding="utf-8"))["vehicle"]
    rs = roll_stiffness(vm_arb, veh)
    from suspkin.vehicle import build_vehicle
    rs0 = roll_stiffness(build_vehicle(os.path.join(ROOT, "data", "ulm019_front.yaml"),
                                       os.path.join(ROOT, "data", "ulm019_rear.yaml")), veh)
    for ax in ("front", "rear"):
        tot = getattr(rs, f"k_phi_{ax}_Nmm_per_rad")
        assert tot == pytest.approx(getattr(rs, f"k_phi_springs_{ax}_Nmm_per_rad") +
                                    getattr(rs, f"k_phi_arb_{ax}_Nmm_per_rad"), rel=1e-14)
        assert getattr(rs, f"k_phi_arb_{ax}_velocity_Nmm_per_rad") == pytest.approx(
            getattr(rs, f"k_phi_arb_{ax}_Nmm_per_rad"), rel=1e-2)
        assert getattr(rs, f"k_phi_springs_{ax}_Nmm_per_rad") == pytest.approx(getattr(rs0, f"k_phi_{ax}_Nmm_per_rad"))
    Ws = rs.sprung_mass_kg * 9.81
    kk = rs.k_phi_front_Nmm_per_rad + rs.k_phi_rear_Nmm_per_rad
    assert rs.roll_gradient_deg_per_g == pytest.approx(math.degrees(Ws * rs.h2_mm / (kk - Ws * rs.h2_mm)), rel=1e-12)
    assert rs.roll_gradient_body_ground_deg_per_g < rs0.roll_gradient_body_ground_deg_per_g
    assert rs.roll_gradient_deg_per_g < rs0.roll_gradient_deg_per_g


def test_drop_link_force_by_virtual_work(vm_arb):
    """Lever equilibrium about the bar axis by virtual power: the drop-link force N (from the bar torque) times the
    rate of the drop-link end along the link equals the bar torque times the lever rate, N û·v_D = T θ′, on both
    sides of a rolled axle; the two links pull and push (opposite signs)."""
    from suspkin.vehicle import VehicleMotion, solve_motion
    vp = solve_motion(vm_arb, VehicleMotion(roll_deg=2.0))
    spec = vm_arb.arbs["front"]
    st = {}
    for n in ("FL", "FR"):
        sol = vp.corners[n]
        st[n] = lever_state(spec, vm_arb.corners[n].model, sol.q, sol.qd_motion["roll"])
    nl, nr = drop_link_forces(spec, st["FL"], st["FR"])
    K, th = spec.stiffness.k_Nmm_per_rad, st["FL"].theta - st["FR"].theta
    for N, s, T in ((nl, st["FL"], -K * th), (nr, st["FR"], K * th)):
        assert N * float(s.u @ s.v_D) == pytest.approx(T * s.rate, rel=1e-9)
    assert nl * nr < 0


def test_transmission_placard_near_toggle(front):
    """D36 placard for the drop link against the lever: a lever pointing along the drop link is near toggle."""
    from suspkin.arb.kinematics import transmission_placard
    doc = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"]["front"]
    P = doc["points"]
    J = np.array(P["lever_end"]) + [0.0, 0.0, 99.0] - [3.0, 0.0, 0.0]   # lever nearly along the (vertical) link
    spec = arb_from_dict(dict(doc, points={**P, "junction": J.tolist(), "bearing": (J - [0, 54, 0]).tolist()},
                              stiffness={"at_bar_Nm_per_deg": 10}))
    mu = corner_arb_outputs(spec, front, solve_pose(front))["arb_transmission_deg"]
    assert mu < 5.0
    codes, msgs = transmission_placard(mu)
    assert codes == ["TRANSMISSION_CRITICAL"] and "ARB drop link" in msgs[0]


def test_arb_from_hardpoint_file_rows():
    """The importer keeps the four ARB rows as extra_points; with the vehicle-block bar data they build the bar."""
    doc = yaml.safe_load(open(os.path.join(ROOT, "data", "ulm019_front.yaml"), encoding="utf-8"))
    bars = yaml.safe_load(open(STUDY, encoding="utf-8"))["bars"]["front"]["points"]
    from suspkin.arb.model import EXTRA_POINT_NAMES
    from suspkin.forces.structure import CadFrame
    from suspkin.model.hardpoints import load_hardpoints_dict
    cad = CadFrame.from_file(load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml")))   # file is in Creo axes
    for c in doc["corners"]:
        if c.get("side", "left") == "left":
            c.setdefault("extra_points", {}).update({EXTRA_POINT_NAMES[k]: [float(x) for x in cad.point(v)]
                                                     for k, v in bars.items()})
    doc["vehicle"]["arb_type"] = {"value": "U-bar"}
    doc["vehicle"]["arb_bar_od_mm"] = {"value": 16.0}
    doc["vehicle"]["arb_bar_id_mm"] = {"value": 13.0}
    hf = load_hardpoints_dict(doc)
    spec = arb_from_file(hf)
    assert spec is not None and spec.kind == "u_bar"
    assert spec.stiffness.k_Nmm_per_rad == pytest.approx(torsion_rate(16.0, 13.0, 2 * 214.04), rel=1e-9)
    assert np.allclose(spec.rocker_end, bars["rocker_end"], atol=1e-9)
    assert arb_from_file(load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml"))) is None


def test_load_cases_carry_the_drop_link(vm_arb):
    """Load cases with a front bar: the deflected axle is solved with both corners together; every solve is in
    equilibrium with the drop-link force on the rocker; a symmetric case gives no drop-link force; in cornering the
    links pull and push, the outer spring carries less than without the bar, and the drop link and the bar bearing
    appear in the members, pickups, envelope and FEA CSV."""
    from suspkin.forces.cases import axle_from_file, load_cases, loads_csv, run_cases, vehicle_from
    cf = load_cases(os.path.join(ROOT, "studies", "ulm019_loads.yaml"))
    hf = load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml"))
    cases = [c for c in cf.cases if c.name in ("cornering", "braking")]
    out = {}
    for arb in (None, _bar("front", 12.0)):
        ax = {"front": axle_from_file(hf, arb=arb)}
        v = vehicle_from(cf.vehicle, {**ax, "rear": axle_from_file(load_hardpoints(
            os.path.join(ROOT, "data", "ulm019_rear.yaml")))})
        out[arb is None] = run_cases(ax, v, cases, None)
    run = out[False]
    assert not run.failed
    res = {(r.case, r.corner): r for r in run.results if r.pose_source == "deflected"}
    for r in run.results:
        assert max(max(e) for e in r.loads.equilibrium.values()) < 1e-9
    assert res[("braking", "FL")].loads.member("arb_drop_link").axial_N == pytest.approx(0.0, abs=1e-6)
    nl = res[("cornering", "FL")].loads.member("arb_drop_link").axial_N
    nr = res[("cornering", "FR")].loads.member("arb_drop_link").axial_N
    assert nl * nr < 0 and abs(nl) > 100.0
    base = {(r.case, r.corner): r for r in out[True].results if r.pose_source == "deflected"}
    assert res[("cornering", "FR")].loads.spring_force_compression_N < \
        base[("cornering", "FR")].loads.spring_force_compression_N
    assert any(p.point == "ARB_B" for p in res[("cornering", "FL")].loads.pickups["truss"])
    assert "front:arb_drop_link" in run.envelope["tension"] or "front:arb_drop_link" in run.envelope["compression"]
    csv = loads_csv(run)
    assert "arb_drop_link" in csv and "ARB_B" in csv
