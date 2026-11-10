"""Knapczyk & Maniowski (2006) rig validation of the five-link (multilink) corner, Oberkampf & Roy style (s11).

Referent: Fig. 3 (kinematic rig, +-100 mm bounce, mean of 3 repetitions with +-2 sigma bounds) and Fig. 7
(compliance rig, f_x on both wheels, mean regression and +-2 sigma), digitised into validation/knapczyk/*.csv by
scripts/validation_knapczyk_digitise.py. These tests report and pin the validation metrics; they do not turn them
into pass/fail beyond the stated adequacy rule (s11: a metric carries no accuracy requirement).
"""
from __future__ import annotations

import os
import sys

# suspkin/ on the path for the adapters in suspkin/validation/ (no conftest here: tests/unit import names from the
# top-level tests/conftest.py, and a second conftest module would shadow it)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import math

import numpy as np
import pytest

from validation import knapczyk as K
from validation import metrics as M


@pytest.fixture(scope="module")
def table():
    return K.metrics_table()


# ------------------------------------------------------------------------------------------------ metric code

def test_route_a_reproduces_the_s11_worked_numbers():
    """s11 worked example (synthetic test vectors of work/ober3/camber_metric_demo.py) at z = +30 mm: three sweeps
    -1.630, -1.640, -1.590 deg give mean -1.6200, s = 0.0265, and with gamma_m(30) = -1.78 deg E~ = -0.1600 +- 0.0446
    (t_{0.05,2} = 2.920)."""
    y = np.array([-1.630, -1.640, -1.590])
    s = y.std(ddof=1)
    gm = -1.0 - 0.020 * 30 - 0.0002 * 900
    a = M.route_a([30.0, 31.0], [gm, gm], [y.mean()] * 2, [2 * s] * 2)
    assert abs(a.t - 2.920) < 1e-3
    assert abs(a.error[0] - (-0.1600)) < 1e-4 and abs(a.ci[0] - 0.0446) < 1e-4


def test_route_c_is_zero_inside_and_the_excess_outside():
    c = M.route_c([0, 1, 2], [0.0, 1.5, -0.4], [-1, -1, -1], [1, 1, 1])
    np.testing.assert_allclose(c.d, [0.0, 0.5, 0.0])
    assert c.fraction_inside == pytest.approx(2 / 3)


def test_adequacy_rule():
    assert M.adequacy(0.02, 0.03, 0.1) == "adequate"
    assert M.adequacy(0.09, 0.03, 0.1) == "inconclusive"
    assert M.adequacy(0.3, 0.1, 0.1) == "inadequate"


# ------------------------------------------------------------------------------------------------ data and model

def test_digitised_fig3_has_all_five_quantities_over_the_bounce_range():
    f = K.fig3()
    for q in K.QUANTITIES:
        d = f[q]
        assert d["o_z"].size >= 19, q
        assert d["o_z"].min() < -95 and d["o_z"].max() > 89, q
        assert np.all(d["upper"] > d["lower"]), q
        np.testing.assert_allclose(0.5 * (d["upper"] + d["lower"]), d["mean"], atol=1e-3)   # symmetric band


def test_suspkin_reproduces_the_published_datum_pose_a1():
    """At o_z = 20 mm (the datum) suspkin's knuckle pose equals A1: o = (-1.9, 711.7) mm, delta 0.155, gamma 0.957,
    phi 3.647 deg (A1 printed to 4 decimals: angles to 0.01 deg)."""
    p = K.predict([20.0])
    assert abs(p["o_x_mm"][0] + 1.9) < 1e-9 and abs(p["o_y_mm"][0] - 711.7) < 1e-9
    for k, v in (("delta_deg", 0.155), ("gamma_deg", 0.957), ("phi_deg", 3.647)):
        assert abs(p[k][0] - v) < 0.01, k


def test_pose_angles_follow_the_paper_definitions():
    """eqs 3-4 on a constructed rotation: R = Rz(delta) Rx(-gamma)... checked by its own definitions: a pure yaw
    gives delta, a pure rotation about the spin axis gives phi."""
    d = math.radians(2.0)
    Rz = np.array([[math.cos(d), -math.sin(d), 0], [math.sin(d), math.cos(d), 0], [0, 0, 1]])
    assert K.pose_angles(Rz) == pytest.approx((2.0, 0.0, 0.0), abs=1e-12)
    p = math.radians(3.0)
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    dd, g, ph = K.pose_angles(Ry)
    assert abs(dd) < 1e-12 and abs(g) < 1e-12 and abs(abs(ph) - 3.0) < 1e-12


def test_prediction_solves_over_the_whole_rig_range():
    p = K.predict(np.linspace(-100, 100, 21))
    for q in K.QUANTITIES:
        assert np.all(np.isfinite(p[q])), q


# ------------------------------------------------------------------------------------------------ the validation metric

#: pinned metric values (the numbers the report quotes; regenerate with scripts/validation_public_sources.py)
EXPECTED = {   # quantity: (|E|_avg, CI_avg, |E|_max, d_avg, fraction inside, incr |E|_avg, adequacy)
    "o_x_mm": (1.174, 0.759, 2.504, 0.420, 0.43, 1.297, "inconclusive"),
    "o_y_mm": (0.521, 1.248, 1.754, 0.007, 0.95, 0.453, "inconclusive"),
    "delta_deg": (0.196, 0.166, 0.241, 0.017, 0.30, 0.035, "inconclusive"),
    "gamma_deg": (0.345, 0.207, 0.421, 0.100, 0.00, 0.040, "inadequate"),
    "phi_deg": (0.275, 0.157, 0.610, 0.122, 0.24, 0.144, "inadequate"),
}


@pytest.mark.parametrize("q", K.QUANTITIES)
def test_fig3_validation_metrics(table, q):
    t = table[q]
    e = EXPECTED[q]
    got = (t["abs_avg"], t["ci_avg"], t["abs_max"], t["d_avg"], t["fraction_inside_band"], t["incr_abs_avg"])
    np.testing.assert_allclose(got, e[:6], atol=5e-3, err_msg=q)
    assert t["adequacy"] == e[6]


def test_angle_offsets_are_common_to_suspkin_and_the_papers_own_model():
    """The absolute camber-type angle gamma differs from the measurement by a nearly constant -0.34 deg; with that
    one offset removed (increments from the datum) the residual is 0.04 deg on average, inside the band. The paper's
    own model curve is offset from its own A1 datum too (gamma 1.57 vs 0.957 deg at o_z = 20 read from Fig. 3), so
    the figure's angle zero is not the car frame of A1: a referent definition issue, recorded, not calibrated away."""
    f = K.fig3()["gamma_deg"]
    pm = f["paper_model"]
    ok = np.isfinite(pm)
    at20 = float(np.interp(20.0, f["o_z"][ok], pm[ok]))
    assert at20 - 0.957 > 0.4
    assert K.metrics_table()["gamma_deg"]["incr_abs_avg"] < 0.05


# ------------------------------------------------------------------------------------------------ compliance rig

def test_fig7_compliance_m3_lies_inside_every_measured_band_and_m1_misses_ex():
    """Fig. 7 at f_x = -1 kN: suspkin's M3 knuckle displacement lies inside the measured +-2 sigma band of all six
    components (Route C d = 0); M1 (rigid joints, spring/tyre only) misses e_x, as the paper says."""
    t = K.compliance_table()
    for q, r in t.items():
        assert r["M3_d"] == 0.0, q
    assert t["ex_deg"]["M1_d"] > 0.05
    assert abs(t["ey_deg"]["M3_error"]) < abs(t["ey_deg"]["M2_error"]) < abs(t["ey_deg"]["M1_error"])
