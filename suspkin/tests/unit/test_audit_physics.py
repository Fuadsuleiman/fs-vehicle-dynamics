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
