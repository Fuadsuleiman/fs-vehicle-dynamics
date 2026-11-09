"""Regression tests for the vehicle / application-layer review (docs/review_vehicle.md). Each test failed on
917ef8c before its fix."""
import os

import pytest

from conftest import ROOT
from suspkin.app import ProjectError, ResultsStore, RunResult, new_project, project_from_dict

F_YAML = os.path.join(ROOT, "data", "ulm019_front.yaml")
R_YAML = os.path.join(ROOT, "data", "ulm019_rear.yaml")


def _doc(results_dir):
    return {"schema": "suspkin.project/1", "schema_version": 1, "name": "x",
            "corners": {"front": F_YAML, "rear": R_YAML}, "results_dir": results_dir}


# ------------------------------------------------------------------------ review #1: results outside the project

@pytest.mark.parametrize("rd", ["../outside", "runs/../../outside", "/tmp/suspkin_outside_abs"])
def test_results_dir_must_stay_inside_the_project_folder(tmp_path, rd):
    with pytest.raises(ProjectError) as e:
        project_from_dict(_doc(rd), tmp_path)
    assert any("results_dir" in i for i in e.value.issues)
    project_from_dict(_doc("runs/sub"), tmp_path)                 # a nested relative folder is fine


def test_store_never_writes_a_record_outside_its_folder(tmp_path):
    """A loaded record's run_id / kind / created are data: a '../' in them must not leave the results folder."""
    store = ResultsStore(tmp_path / "runs")
    r = RunResult(run_id="../../escaped", created="2026-01-01T00:00:00.000000Z")
    p = store.save(r)
    assert p.resolve().parent == (tmp_path / "runs").resolve()
    assert not list(tmp_path.glob("*escaped*"))
