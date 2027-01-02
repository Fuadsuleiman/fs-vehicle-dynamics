"""ARB and compliance runs through the application layer (run_arb, run_compliance): serialisable results, registry
coverage of every emitted channel, input errors as statuses; and the committed ULM019 reports are current."""
from __future__ import annotations

from reportcmp import assert_same_report
import importlib.util
import json
import os

import numpy as np
import pytest

from suspkin.app import (ARBRequest, ComplianceRequest, RunResult, VehicleMotionRequest, new_project, run_arb,
                         run_compliance, run_vehicle_motion, unregistered)

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


@pytest.fixture(scope="module")
def project(tmp_path_factory):
    d = tmp_path_factory.mktemp("proj")
    return new_project(d, "ULM019", os.path.join(ROOT, "data", "ulm019_front.yaml"),
                       os.path.join(ROOT, "data", "ulm019_rear.yaml"),
                       sections={"arb_studies": {"ulm019": os.path.join(ROOT, "studies", "ulm019_arb.yaml")},
                                 "compliance_studies": {"ulm019": os.path.join(ROOT, "studies",
                                                                               "ulm019_compliance.yaml")}})


def _roundtrip(res: RunResult) -> None:
    back = RunResult.from_json(res.to_json())
    assert back.equals(res) and type(back) is type(res)
    json.loads(res.to_json())                       # strict JSON


def test_run_arb(project):
    """Two options of the ULM019 study through run_arb: OK, one entry per option, every channel registered, JSON
    round trip, the front bar sized to its wheel target."""
    res = run_arb(project, ARBRequest("ulm019", options=["Today (no bar)", "Front 300"]))
    assert res.overall_status == "OK", res.message
    assert res.labels["option"] == ["Today (no bar)", "Front 300"]
    assert not unregistered(res.outputs.keys())
    assert res.outputs["arb.front_k_phi_arb_Nm_per_deg"][1] == pytest.approx(300.0, rel=1e-9)
    assert res.outputs["arb.front_share_pct"][1] > res.outputs["arb.front_share_pct"][0]
    _roundtrip(res)
    bad = run_arb(project, ARBRequest("nope"))
    assert bad.overall_status == "INPUT_ERROR"


def test_run_compliance(project):
    """run_compliance on the front axle with curves: OK, registered channels, dims and labels consistent, JSON."""
    res = run_compliance(project, ComplianceRequest("ulm019", axles=["front"]))
    assert res.overall_status == "OK", res.message
    assert not unregistered(res.outputs.keys())
    for k, v in res.outputs.items():
        assert np.ndim(v) == len(res.dims[k])
    assert res.labels["axle"] == ["front"]
    assert abs(res.outputs["compliance.steer_fy_inboard_deg_per_kN"][0]) > 0
    i = res.labels["case"].index("braking FL")
    toe = res.outputs["compliance.curve_toe_total_deg"][0, i]
    assert toe.shape == (6,) and np.all(np.isfinite(toe))
    _roundtrip(res)


def test_vehicle_channels_with_a_bar_are_registered():
    """A vehicle with bars emits ARB corner and axle channels and roll-stiffness fields, all in the registry."""
    import yaml
    from suspkin.arb import arb_from_dict
    from suspkin.vehicle import VehicleMotion, build_vehicle, pose_channels, solve_motion
    doc = yaml.safe_load(open(os.path.join(ROOT, "studies", "ulm019_arb.yaml"), encoding="utf-8"))
    spec = arb_from_dict(dict(doc["bars"]["front"], stiffness={"at_bar_Nm_per_deg": 10}))
    vm = build_vehicle(os.path.join(ROOT, "data", "ulm019_front.yaml"),
                       os.path.join(ROOT, "data", "ulm019_rear.yaml"), arbs={"front": spec})
    ch = pose_channels(solve_motion(vm, VehicleMotion(roll_deg=1.0)))
    assert "front.arb_twist_deg" in ch and "FL.arb_rate_deg_per_mm" in ch
    assert not unregistered(ch.keys())


def test_project_keeps_the_new_sections(project):
    """The project file round-trips the arb_studies and compliance_studies sections."""
    from suspkin.app import load_project
    p = project.save(project.path.parent / "p2.yaml")
    back = load_project(p)
    assert set(back.arb_studies) == {"ulm019"} and set(back.compliance_studies) == {"ulm019"}


@pytest.mark.parametrize("script,report", [("ulm019_arb_study.py", "ulm019_arb.md"),
                                           ("ulm019_compliance_study.py", "ulm019_compliance.md")])
def test_ulm019_reports_are_current(script, report, tmp_path):
    """The committed reports equal a fresh run of their scripts (regeneration check; the evidence is in
    test_arb.py and test_compliance.py)."""
    spec = importlib.util.spec_from_file_location("rep", os.path.join(ROOT, "scripts", script))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    text = mod.main(tmp_path / "r.md")
    with open(os.path.join(ROOT, "reports", report), encoding="utf-8") as fh:
        assert_same_report(fh.read(), text)
