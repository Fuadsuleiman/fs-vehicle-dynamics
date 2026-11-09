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
