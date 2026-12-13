"""RACE Software double-wishbone demo: third-party published values, used for comparison only (cross-tool
verification, a code comparison in O&R terms). Every KPI gets a verdict; differences are explained by definition
or listed as discrepancies (validation/race.py COMPARE, docs in reports/validation_public_sources.md)."""
from __future__ import annotations

import os
import sys

# suspkin/ on the path for the adapters in suspkin/validation/ (no conftest here: tests/unit import names from the
# top-level tests/conftest.py, and a second conftest module would shadow it)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import collections

import numpy as np
import pytest

from validation import race as R


@pytest.fixture(scope="module")
def rows():
    return {r["kpi"]: r for r in R.compare()}


def test_fixture_is_labelled_and_cited():
    pub = R.published()
    assert pub["label"] == "third-party published values, used for comparison only"
    assert pub["url"].startswith("https://race.software/") and str(pub["accessed"]) == "2026-11-10"
    assert len(pub["hardpoints_mm"]) == 17 and len(pub["kpis"]) == 55


def test_every_published_kpi_has_a_comparison_rule():
    assert set(R.COMPARE) == set(R.published()["kpis"])


def test_frame_inference_reproduces_the_hardpoint_geometry():
    """The inferred frame (X rearward, Y right, Z up, ground at Z = 800) puts the wheel at y = +750 (left), the
    contact point on the ground, the tie rod ahead of the axle (front steer) and gives positive caster."""
    d = R.hardpoints_doc()
    P = d["corners"][0]["points"]
    assert P["WC"] == [0.0, 750.0, 300.0] and P["CP"][2] == 0.0
    assert P["TRO"][0] > 0 and P["UBJ"][0] < P["LBJ"][0]


def test_verdict_counts(rows):
    """Pinned summary: of 55 published KPIs, 40 are compared: 15 agree to the printed precision, 7 agree within
    5 % (gradients and rates), 18 are discrepancies; 15 are not compared (compliance and inputs)."""
    c = collections.Counter(r["verdict"] for r in rows.values())
    assert c == {"agrees (printed precision)": 15, "agrees within 5 %": 7, "discrepancy": 18, "not compared": 15}


@pytest.mark.parametrize("kpi", ["damper_ratio", "spring_ratio", "arb_ratio", "arb_rate_at_droplink_single",
                                 "arb_rate_at_droplink_opposite", "castor_angle", "steering_ratio_on_centre",
                                 "lock_angle_full_right_rack", "lock_angle_full_left_rack", "bump_camber",
                                 "percent_ackermann_full_rack", "anti_dive_braking_angle",
                                 "anti_lift_traction_angle"])
def test_kpis_that_agree_to_the_printed_precision(rows, kpi):
    r = rows[kpi]
    assert abs(r["diff"]) <= r["half_unit"] + 1e-12, (kpi, r)


def test_definition_alignments_are_what_makes_them_agree(rows):
    """Without the identified definition, these would not agree: caster from the LBJ-UBJ line is 5.19 deg (RACE
    5.1, the instant steer axis gives 5.10); Ackermann with suspkin's steer-axis track is 20.65 % (RACE 20, the
    contact-patch track gives 20.25); lock angles carry the opposite sign; bump camber at design is -20.17 deg/m,
    the +-50 mm slope -20.34 (RACE -20.3)."""
    k = R.kpis()
    assert abs(k["castor_angle"] - 5.194) < 1e-3 and abs(k["castor_angle_instant_axis"] - 5.102) < 1e-3
    assert abs(k["percent_ackermann_full_rack"] - 20.654) < 1e-3
    assert abs(k["percent_ackermann_contact_track"] - 20.247) < 1e-3
    assert k["lock_angle_left_wheel_rack_minus"] < 0 < k["lock_angle_full_right_rack"]
    assert abs(k["bump_camber"] + 20.172) < 1e-3 and abs(k["bump_camber_fit_pm50"] + 20.337) < 1e-3


def test_discrepancies_are_the_listed_ones(rows):
    """The discrepancies, each explained in the report: static camber/toe and the static-geometry offsets (RACE's
    static pose differs from the rigid design pose: compliance under its static load, hypothesis), bump/roll steer
    on centre and at +25 mm (0.18-0.28 deg/m), the wheel rates (RACE ~8.7 N/mm higher: bush rates, hypothesis), the
    spring installed length (5.1 mm), RC height (1.2 mm)."""
    disc = {k for k, r in rows.items() if r["verdict"] == "discrepancy"}
    assert disc == {"static_camber", "static_toe", "track_width_at_contact_patch", "spring_installed_length",
                    "kingpin_inclination", "castor_trail", "scrub_radius", "wheel_centre_longitudinal_offset",
                    "wheel_centre_lateral_offset", "bump_steer_on_centre", "bump_steer_25mm_bump",
                    "roll_steer_on_centre", "roll_steer_25mm_bump", "wheel_rate_on_centre", "wheel_rate_25mm_bump",
                    "wheel_rate_25mm_rebound", "wheel_rate_in_roll", "roll_centre_height"}
    # the wheel-rate gap is one constant: the roll rate difference equals the on-centre one
    assert abs(rows["wheel_rate_in_roll"]["diff"] - rows["wheel_rate_on_centre"]["diff"]) < 0.1


def test_race_internal_consistency_used_to_infer_the_arb_roles():
    """RACE's own numbers: wheel rate in roll = on-centre wheel rate + ARB at drop link (opposite) x ARB ratio^2
    (28.4 + 39.7 x 0.49^2 = 37.93 vs 37.9), and 10000 N mm/deg over a 170 mm lever = 19.8 N/mm."""
    k = R.published()["kpis"]
    assert abs(k["wheel_rate_on_centre"][0] + k["arb_rate_at_droplink_opposite"][0] * k["arb_ratio"][0] ** 2
               - k["wheel_rate_in_roll"][0]) < 0.05
    assert abs(10000.0 * 180.0 / np.pi / 170.0 ** 2 - k["arb_rate_at_droplink_single"][0]) < 0.05
