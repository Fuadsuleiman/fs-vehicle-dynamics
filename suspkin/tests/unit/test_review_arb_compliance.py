"""Regression tests for the ARB / compliance review (docs/review_arb_compliance.md). Each test failed on a615d34
before its fix."""
import os

import pytest

from conftest import ROOT
from suspkin.app import ARBRequest, ComplianceRequest, new_project, run_arb, run_compliance

F_YAML = os.path.join(ROOT, "data", "ulm019_front.yaml")
R_YAML = os.path.join(ROOT, "data", "ulm019_rear.yaml")
ARB_STUDY = os.path.join(ROOT, "studies", "ulm019_arb.yaml")
COMP_STUDY = os.path.join(ROOT, "studies", "ulm019_compliance.yaml")


@pytest.fixture(scope="module")
def project(tmp_path_factory):
    d = tmp_path_factory.mktemp("rev_arbc")
    return new_project(d, "rev", F_YAML, R_YAML, sections={"arb_studies": {"s": ARB_STUDY},
                                                           "compliance_studies": {"c": COMP_STUDY}})


# ------------------------------------------------------------- review #1: unknown option / axle names were silent

def test_unknown_arb_option_is_an_input_error_naming_it(project):
    """A typo in an option name gave an empty FAILED run with no message (nothing to tell the user why)."""
    res = run_arb(project, ARBRequest("s", options=["Front 300", "Frnot 200"], loads=False))
    assert res.overall_status == "INPUT_ERROR"
    assert "Frnot 200" in res.message and "Front 300" in res.message      # the bad name and the valid ones


def test_unknown_compliance_axle_is_an_input_error_naming_it(project):
    """axles=['middle'] (or []) ran nothing and returned FAILED with nine all-NaN channels and no message."""
    for axles in (["middle"], []):
        res = run_compliance(project, ComplianceRequest("c", axles=axles, curves=False))
        assert res.overall_status == "INPUT_ERROR", axles
        assert "axle" in res.message and not res.outputs


# ------------------------------------------------- review #2: front toe-in under Fy was called compliance understeer

def test_lateral_compliance_steer_sense():
    """Fy inboard = the outer wheel's cornering force; toe-in of the outer wheel steers it into the turn: oversteer
    at the front, understeer at the rear (and the reverse for toe-out)."""
    from suspkin.compliance.study import lateral_steer_effect
    assert lateral_steer_effect("front", 0.095) == "oversteer"
    assert lateral_steer_effect("front", -0.05) == "understeer"
    assert lateral_steer_effect("rear", 0.027) == "understeer"
    assert lateral_steer_effect("rear", -0.02) == "oversteer"
    assert lateral_steer_effect("front", 0.0) == "neutral"


def test_compliance_report_names_the_front_toe_in_as_oversteer():
    """The committed report said '(compliance understeer on the outer wheel)' for the front's +0.095 °/kN toe-in."""
    with open(os.path.join(ROOT, "reports", "ulm019_compliance.md"), encoding="utf-8") as fh:
        text = fh.read()
    line = next(ln for ln in text.splitlines() if ln.startswith("- Under lateral force"))
    assert "front toes in" in line and "compliance oversteer" in line and "understeer on the outer wheel" not in line


# --------------------------------------------- review #6: the vehicle run ignored a project-level tyre-rate override

def test_vehicle_run_uses_the_project_tyre_rate(tmp_path):
    """project.vehicle tyre_vertical_stiffness_N_per_mm (like spring_rate_front/rear) reaches roll_stiffness: very
    stiff tyres make the body-to-ground gradient the suspension gradient; before, the file's 88.37 N/mm was always
    used (0.834 against 0.396 deg/g)."""
    from suspkin.app import VehicleMotionRequest, run_vehicle_motion
    p = new_project(tmp_path / "car", "t", F_YAML, R_YAML, vehicle={"tyre_vertical_stiffness_N_per_mm": 1e9})
    res = run_vehicle_motion(p, VehicleMotionRequest({"roll": [0.0]}, roll_stiffness=True))
    assert res.overall_status == "OK"
    assert float(res.outputs["tyre_rate_N_per_mm"]) == 1e9
    assert float(res.outputs["roll_gradient_body_ground_deg_per_g"]) == pytest.approx(
        float(res.outputs["roll_gradient_suspension_deg_per_g"]), rel=1e-4)
