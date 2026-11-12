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


# ------------------------------------------------------------------------ review #2: the CLI must never crash

def test_cli_never_raises_on_bad_values(tmp_path, capsys):
    from suspkin.__main__ import main
    folder = tmp_path / "cli"
    assert main(["project", "new", str(folder), "--front", F_YAML, "--rear", R_YAML]) == 0
    pf = str(folder / "project.yaml")
    (tmp_path / "req_list.yaml").write_text("- 1\n- 2\n", encoding="utf-8")
    (tmp_path / "req_int.yaml").write_text("5\n", encoding="utf-8")
    for argv in (["project", "run", pf, "vehicle_motion", "--set", "axes=1"],
                 ["project", "run", pf, "vehicle_motion", "--set", "base=3"],
                 ["project", "run", pf, "sweep", "--request", str(tmp_path / "req_list.yaml")],
                 ["project", "run", pf, "sweep", "--request", str(tmp_path / "req_int.yaml")]):
        assert main(argv) == 1, argv
    bad = tmp_path / "null_version.yaml"
    bad.write_text("schema: suspkin.project/1\nschema_version: null\nname: x\n", encoding="utf-8")
    assert main(["project", "list", str(bad)]) == 1
    # a damaged record in the results folder does not break the listing
    (folder / "runs" / "broken.json").write_text('{"schema": "suspkin.run/1"}', encoding="utf-8")
    (folder / "runs" / "list.json").write_text('[1, 2]', encoding="utf-8")
    assert main(["project", "list", pf]) == 0
    assert "input error" in capsys.readouterr().out


# ------------------------------------------------------------------------ review #3: inputs hash and number forms

def test_inputs_hash_ignores_int_float_and_signed_zero_forms():
    from suspkin.app.results import inputs_hash
    a = {"kind": "vehicle_motion", "request": {"axes": {"roll": [0, 1, 2], "rack": [-0.0]}, "gradients": True}}
    b = {"request": {"gradients": True, "axes": {"rack": [0.0], "roll": [0.0, 1.0, 2.0]}}, "kind": "vehicle_motion"}
    assert inputs_hash(a) == inputs_hash(b)
    c = {"kind": "vehicle_motion", "request": {"axes": {"roll": [0, 1, 2.5], "rack": [0.0]}, "gradients": True}}
    assert inputs_hash(c) != inputs_hash(a)
    assert inputs_hash({"x": True}) != inputs_hash({"x": 1})


# ------------------------------------------------------------------------ review #5: rear migration explanation

def test_report_explains_the_rear_migration_by_dixons_factor_not_by_parallel_lines():
    """The rear KRC migrates 4.5× the front although its swing-arm lines are the less parallel pair (sin 0.20 vs
    0.10): the report must give Dixon's (1 + ½Tε1)/ε0, recomputed here from the single-corner sweeps."""
    import re
    from test_vehicle import _e0_e1
    from suspkin.vehicle import build_vehicle
    text = open(os.path.join(ROOT, "reports", "ulm019_vehicle.md"), encoding="utf-8").read()
    assert "close to parallel (sin of their angle is small)" not in text
    m = re.search(r"\(1 \+ ½Tε1\)/ε0 = ([-+0-9.]+) \(front\), ([-+0-9.]+) \(rear\)", text)
    assert m, "Dixon factor missing from the report"
    vm = build_vehicle(F_YAML, R_YAML)
    for val, ax, path in ((m.group(1), "front", F_YAML), (m.group(2), "rear", R_YAML)):
        e0, e1 = _e0_e1(path)
        assert float(val) == pytest.approx((1 + 0.5 * vm.track_mm(ax) * e1) / e0, abs=0.01)
