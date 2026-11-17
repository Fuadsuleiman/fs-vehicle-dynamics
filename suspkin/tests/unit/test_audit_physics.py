"""Regression tests of the independent physics audit (suspkin/audit-physics-fix): each finding asserts against a hand
calculation or an independent formula, never against the code's own earlier output.

#1 (blade ARB) lives in test_arb.py next to the other bar stiffness models.
"""
from __future__ import annotations

import copy
import math
import os

import numpy as np
import pytest
import yaml

from suspkin.diagnostics import diagnose_vehicle
from suspkin.model.hardpoints import load_hardpoints_dict

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")


def _doc(axle: str) -> dict:
    with open(os.path.join(GEN, f"{axle}.yaml"), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _files(spring: float | None = None, front_change=None, rear_change=None):  # noqa: ANN001, ANN202
    out = []
    for ax, ch in (("front", front_change), ("rear", rear_change)):
        d = copy.deepcopy(_doc(ax))
        if spring is not None:
            d["vehicle"]["spring_rate_N_per_mm"] = spring
        if ch is not None:
            ch(d)
        out.append(load_hardpoints_dict(d, os.path.join(GEN, f"{ax}.yaml")))
    return out


def _roll(spring: float):  # noqa: ANN202
    from suspkin.vehicle import build_vehicle
    from suspkin.vehicle.static import roll_stiffness
    f, r = _files(spring)
    return roll_stiffness(build_vehicle(f, r), {"mass_kg": 280.0, "cg_height_mm": 280.0, "front_weight_fraction": 0.47},
                          tyre_rate=95.0)


# ============================================================================== #2 roll stiffness margin <= 1

@pytest.fixture(scope="module")
def margin_per_N_per_mm() -> float:
    """Stiffness margin per N/mm of spring rate on the generic car. It has no anti-roll bar, so K_φ = Σ ½ k MR² T² is
    proportional to the spring rate k while W_s h₂ does not depend on it: margin(k) = k · margin(k₀)/k₀ (hand)."""
    rs = _roll(45.0)
    assert rs.stiffness_margin > 2.0
    return rs.stiffness_margin / 45.0


def test_roll_margin_scales_with_the_spring_rate_and_gradient_is_s05(margin_per_N_per_mm):
    """Hand: margin linear in k (no ARB); s05 gradient W_s h₂/(K − W_s h₂) = 1/(margin − 1) rad/g."""
    for k in (10.0, 30.0):
        rs = _roll(k)
        assert rs.stiffness_margin == pytest.approx(k * margin_per_N_per_mm, rel=1e-9)
        assert rs.roll_gradient_suspension_deg_per_g == pytest.approx(math.degrees(1.0 / (rs.stiffness_margin - 1.0)),
                                                                       rel=1e-9)


@pytest.mark.parametrize("target", [0.5, 0.8, 1.0])
def test_roll_margin_at_or_below_one_is_critical(margin_per_N_per_mm, target):
    """Audit #2: a margin <= 1 gave a NaN gradient that ``_range`` passed silently (a10_soft.py: 0.25 N/mm springs,
    margin 0.825, 0 findings). It is now critical, with the margin as the measured value."""
    k = target / margin_per_N_per_mm
    f, r = _files(k)
    rep = diagnose_vehicle(f, r, only=["vehicle.roll_gradient"], corners=False)
    crit = [x for x in rep.findings if x.severity == "critical"]
    assert len(crit) == 1, rep.table()
    assert "no roll restoring moment" in crit[0].title
    assert crit[0].measured == pytest.approx(target, rel=1e-6)


def test_roll_margin_below_two_warns_and_steep_gradient_is_critical(margin_per_N_per_mm):
    """Margin 1.5 (s05 warning below 2): the gradient 1/(1.5 − 1) rad/g = 114.6 deg/g is far past the FS critical
    2.5 deg/g band, so a critical gradient finding and a margin warning."""
    k = 1.5 / margin_per_N_per_mm
    f, r = _files(k)
    rep = diagnose_vehicle(f, r, only=["vehicle.roll_gradient"], corners=False)
    sev = sorted((x.severity, x.title) for x in rep.findings)
    assert any(s == "warning" and "margin below 2" in t for s, t in sev), sev
    grad = [x for x in rep.findings if x.data.get("column") is None and x.unit == "deg/g"]
    assert grad and grad[0].severity == "critical"
    assert grad[0].measured == pytest.approx(math.degrees(1.0 / 0.5), rel=1e-6)


def test_roll_gradient_critical_band_of_the_fs_preset():
    """The FS critical band: 2.5 deg/g suspension (1.5 g → 3.75°, ≈ 40 mm of wheel travel at a 600 mm half track,
    past the 25 mm checked travel) and 3.0 deg/g with tyres; below 0 (body leaning in) critical."""
    from suspkin.diagnostics.thresholds import load_thresholds
    th = load_thresholds("fs")
    assert th.range("roll_gradient_suspension_critical_deg_per_g") == (0.0, 2.5)
    assert th.range("roll_gradient_critical_deg_per_g") == (0.0, 3.0)
    lo, hi = th.range("roll_gradient_suspension_deg_per_g")
    clo, chi = th.range("roll_gradient_suspension_critical_deg_per_g")
    assert clo <= lo and chi >= hi
    assert math.degrees(math.radians(2.5 * 1.5)) * math.pi / 180 * 600 == pytest.approx(39.27, abs=0.01)


def test_roll_model_warnings_reach_the_checker(monkeypatch):
    """The RollStiffness warnings (other than the margin, reported as its own finding) were dropped: they are now
    info findings of vehicle.roll_gradient."""
    import suspkin.vehicle.static as st
    real = st.roll_stiffness

    def noted(*a, **k):  # noqa: ANN002, ANN003, ANN202
        rs = real(*a, **k)
        rs.warnings.append("test note: no second-order force term")
        return rs
    monkeypatch.setattr(st, "roll_stiffness", noted)
    f, r = _files()
    rep = diagnose_vehicle(f, r, only=["vehicle.roll_gradient"], corners=False)
    assert any(x.severity == "info" and "test note" in x.why for x in rep.findings), rep.table()


# ============================================================================== #3 anti layout and actual share

def _tilt_rear(d_mm: float):  # noqa: ANN202
    """a08_anti_rear.py: the rear arms' side-view tilt raised by ``d_mm`` at each pivot (front up, rear down)."""
    def ch(doc):  # noqa: ANN001, ANN202
        pts = doc["corners"][0]["points"]
        for k, s in (("LF", 1), ("LR", -1), ("UF", 1), ("UR", -1)):
            pts[k][2] += s * d_mm
    return ch


def _hand_tan(hf, axle: str, h: float = 0.01) -> tuple[float, float]:  # noqa: ANN001
    """Independent tan θ of the s03 force lines from finite differences of solved positions (no twist code): the
    wheel centre's path, and the path of the upright-fixed point at the design contact point P (the upright's rigid
    motion fitted to its points by Kabsch between z_W = ±h). Returns (tan θ_g contact, tan θ_c wheel centre) with
    s_a = +1 front, −1 rear: tan θ = s_a · dx/dz."""
    from suspkin.model.corner import build_corner
    from suspkin.outputs.pose import solve_pose
    m = build_corner(next(c for c in hf.corners.values() if c.side == "left"))
    up = [k for k in m.upright_keys if k in m.hardpoints.points] or list(m.upright_keys)
    P0 = solve_pose(m, wheel_centre_z=0.0).wheel().contact_point
    S = m.system

    def at(z):  # noqa: ANN001, ANN202
        q = solve_pose(m, wheel_centre_z=z).q
        st = S.state(q)
        return np.array([st.pt(k) for k in up]), np.asarray(st.pt("WC"), float)

    q0 = S.state(solve_pose(m, wheel_centre_z=0.0).q)
    X0 = np.array([q0.pt(k) for k in up])
    Pt = []
    Ct = []
    for z in (-h, h):
        X, C = at(z)
        a, b = X0 - X0.mean(0), X - X.mean(0)
        U, _, Vt = np.linalg.svd(a.T @ b)
        D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
        R = Vt.T @ D @ U.T
        Pt.append(R @ (P0 - X0.mean(0)) + X.mean(0))
        Ct.append(C)
    sa = 1.0 if axle == "front" else -1.0
    dP, dC = Pt[1] - Pt[0], Ct[1] - Ct[0]
    return sa * dP[0] / dP[2], sa * dC[0] / dC[2]


def test_rear_anti_lift_judged_on_the_actual_share_not_full_share():
    """a08 (d = 30 mm): the rear anti-lift full share is 116.9 % (this axle taking all the braking), which the
    checker judged critical against limits meant for the actual percentage. With brake_front_fraction 0.65 the rear
    takes 35 %: hand 0.35 · 100 · tan θ_g · L/H = 40.9 %, inside [0, 50]: no anti-lift finding."""
    from suspkin.outputs.instant import anti_config_from_vehicle
    from suspkin.sweeps import sweep
    f, r = _files(rear_change=_tilt_rear(30.0))
    tg, _ = _hand_tan(r, "rear")
    full = 100.0 * tg * 1550.0 / 280.0
    assert full == pytest.approx(116.9, abs=0.05)
    hand = 0.35 * full
    assert hand == pytest.approx(40.9, abs=0.05)
    veh = {"brake_front_fraction": 0.65}
    cfg = anti_config_from_vehicle({**r.vehicle, **veh})
    t = sweep(r, bump=(0.0, 0.0, 1.0), anti=cfg)
    assert float(t["anti_braking_pct"][0]) == pytest.approx(hand, rel=1e-5)
    assert float(t["anti_braking_full_share_pct"][0]) == pytest.approx(full, rel=1e-5)
    rep = diagnose_vehicle(f, r, vehicle=veh, only=["anti.pitch"])
    assert not [x for x in rep.findings if "anti-lift" in x.title], rep.table()
    # the hub-motor anti-squat of the same car is real: the rear takes all the drive (drive: rear) -> 116.9 % critical
    sq = [x for x in rep.findings if "anti-squat" in x.title]
    assert len(sq) == 1 and sq[0].severity == "critical" and sq[0].measured == pytest.approx(full, rel=1e-5)
    assert "rear outboard" in sq[0].data["layout"] and sq[0].data["basis"] == "actual"


def test_inboard_drive_negative_anti_squat_warns():
    """a02/a08 (d = 0): with the drive torque reacted inboard (a chassis diff and shafts) the force line starts at the
    wheel centre: hand 100 · tan θ_c · L/H = −0.6 %, below the [0, 70] % range: a warning stating the layout. The
    default hub-motor layout of the same car gives 23.2 % and no finding."""
    f, r = _files()
    tg, tc = _hand_tan(r, "rear")
    hand = 100.0 * tc * 1550.0 / 280.0
    assert hand == pytest.approx(-0.6, abs=0.05)
    veh = {"drive_reaction": {"rear": "inboard"}}
    rep = diagnose_vehicle(f, r, vehicle=veh, only=["anti.pitch"])
    sq = [x for x in rep.findings if "anti-squat" in x.title]
    assert len(sq) == 1 and sq[0].severity == "warning", rep.table()
    assert sq[0].measured == pytest.approx(hand, rel=1e-4)
    assert "drive rear inboard" in sq[0].data["layout"] and "rear inboard" in sq[0].why
    rep0 = diagnose_vehicle(f, r, only=["anti.pitch"])
    assert not rep0.findings, rep0.table()
    assert 100.0 * tg * 1550.0 / 280.0 == pytest.approx(23.2, abs=0.05)


def test_unknown_brake_split_full_share_is_an_upper_bound_not_a_critical():
    """Without brake_front_fraction only the full share exists. The actual value lies between 0 and it, so a full
    share above the range is an info asking for the split (never critical), and a negative one warns."""
    f, r = _files(rear_change=_tilt_rear(30.0))
    rep = diagnose_vehicle(f, r, only=["anti.pitch"])
    al = [x for x in rep.findings if "anti-lift" in x.title]
    assert len(al) == 1 and al[0].severity == "info" and al[0].data["basis"] == "full share", rep.table()
    assert "brake_front_fraction" in al[0].why
    f2, r2 = _files(rear_change=_tilt_rear(-20.0))
    rep2 = diagnose_vehicle(f2, r2, only=["anti.pitch"])
    neg = [x for x in rep2.findings if "anti-lift" in x.title]
    tg, _ = _hand_tan(r2, "rear")
    assert tg < 0
    assert len(neg) == 1 and neg[0].severity == "warning" and neg[0].measured == pytest.approx(
        100 * tg * 1550 / 280, rel=1e-4)


def test_anti_config_from_vehicle_layouts_and_defaults():
    """The layout keys reuse the load cases' vocabulary; without them the old defaults (outboard brakes, rear hub
    motors, shares unknown) are kept and said."""
    from suspkin.app.project import _SPECIAL
    from suspkin.outputs.instant import AntiConfig, anti_config_from_vehicle
    d = anti_config_from_vehicle({"cg_height_mm": 280.0, "wheelbase_mm": 1550.0})
    old = AntiConfig(280.0, 1550.0)
    assert (d.brakes, d.drive, d.brake_front_fraction, d.drive_front_fraction) == (
        old.brakes, old.drive, None, None)
    assert "default" in d.layout_text() and "hub motors" in d.layout_text()
    a = anti_config_from_vehicle({"cg_height_mm": {"value": 300}, "wheelbase_mm": 1600, "drive": "awd",
                                  "brake_reaction": "inboard", "drive_reaction": {"front": "inboard"}})
    assert a.brakes == {"front": "inboard", "rear": "inboard"}
    assert a.drive == {"front": "inboard", "rear": "outboard"} and a.drive_front_fraction is None
    fwd = anti_config_from_vehicle({"cg_height_mm": 300, "wheelbase_mm": 1600, "drive": "front"})
    assert fwd.drive == {"front": "outboard", "rear": "none"} and fwd.drive_front_fraction == 1.0
    assert anti_config_from_vehicle({"cg_height_mm": 300}) is None
    with pytest.raises(ValueError, match="brake_reaction"):
        anti_config_from_vehicle({"cg_height_mm": 300, "wheelbase_mm": 1600, "brake_reaction": {"front": "hub"}})
    with pytest.raises(ValueError, match="brake_front_fraction"):
        anti_config_from_vehicle({"cg_height_mm": 300, "wheelbase_mm": 1600, "brake_front_fraction": 1.5})
    assert _SPECIAL["brake_reaction"]({"front": "outboard", "rear": "inboard"})
    assert not _SPECIAL["drive_reaction"]({"rear": "hub"})


def test_layout_reaches_vehicle_outputs_design_and_load_cases():
    """Every caller builds its AntiConfig from the vehicle data: the vehicle-level ``anti_config_for``, the design
    problem's anti output (now from the wheel centre for an inboard drive) and the load cases' torque reaction."""
    from suspkin.design.problem import _anti_output
    from suspkin.forces.cases import vehicle_from
    from suspkin.forces.cases import axle_from_file
    from suspkin.model.corner import build_corner
    from suspkin.outputs.pose import solve_pose
    from suspkin.vehicle import build_vehicle
    from suspkin.vehicle.outputs import anti_config_for
    f, r = _files()
    vm = build_vehicle(f, r)
    cfg = anti_config_for(vm, {"drive_reaction": {"rear": "inboard"}})
    assert cfg.drive["rear"] == "inboard" and cfg.wheelbase_mm == pytest.approx(vm.wheelbase_mm)
    m = build_corner(r.corners["RL"])
    p = solve_pose(m, wheel_centre_z=0.0)
    fn = _anti_output("driving", "rear", {"cg_height_mm": 280.0, "wheelbase_mm": 1550.0,
                                         "drive_reaction": {"rear": "inboard"}}, "test")
    _, tc = _hand_tan(r, "rear")
    assert fn(m, p.q, m.params(wheel_centre_z=0.0)) == pytest.approx(100 * tc * 1550 / 280, rel=1e-4)
    d = copy.deepcopy(_doc("rear"))
    d["vehicle"]["drive_reaction"] = {"rear": "inboard"}
    rr = load_hardpoints_dict(d, os.path.join(GEN, "rear.yaml"))
    axles = {"front": axle_from_file(f), "rear": axle_from_file(rr)}
    v = vehicle_from({"mass_kg": 280.0, "cg_height_mm": 280.0, "front_weight_fraction": 0.47, "mu": 1.5}, axles)
    assert v.drive_reaction == {"front": "outboard", "rear": "inboard"}
