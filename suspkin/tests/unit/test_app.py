"""Application layer (suspkin.app): project schema and migration, the six run functions, JSON round trip of
every result type, inputs-hash stability, progress and cancellation, the results store and compare, the
channel registry coverage of every emitted output, and the `python -m suspkin project` CLI."""
import copy
import json
import os
import shutil

import numpy as np
import pytest
import yaml

from conftest import BLUNDELL_YAML, ROOT
from suspkin.app import (RESULT_KINDS, CancelToken, ClearanceRequest, DesignRequest, LoadsRequest, ProjectError,
                         ResultsStore, RunResult, SweepRequest, ToleranceRequest, VehicleMotionRequest,
                         channels_markdown, compare, load_project, lookup, new_project, project_from_dict,
                         run_clearance, run_design, run_loads, run_sweep, run_tolerance, run_vehicle_motion,
                         unregistered)

F_YAML = os.path.join(ROOT, "data", "ulm019_front.yaml")
R_YAML = os.path.join(ROOT, "data", "ulm019_rear.yaml")



def _rel_or_abs(path, base):
    """A relative path where one exists; absolute across Windows drives (the temp folder may be on another drive)."""
    try:
        return os.path.relpath(path, base)
    except ValueError:
        return os.path.abspath(path)

def _small_files(tmp):
    """A two-case load file, a 2-variable Blundell design problem, a small tolerance spec and the envelope."""
    cases = {"schema": "suspkin.loadcases/1", "vehicle": {"mass_kg": 380.0, "cg_height_mm": 250.0,
                                                           "front_weight_fraction": 0.453, "mu": 1.7},
             "defaults": {"pose": "ride"},
             "cases": [{"name": "static_1g"}, {"name": "cornering", "ay_g": 1.2}]}
    (tmp / "cases.yaml").write_text(yaml.safe_dump(cases), encoding="utf-8")
    prob = {"schema": "suspkin.design/1", "name": "small", "hardpoints": _rel_or_abs(BLUNDELL_YAML, tmp),
            "variables": {"TRI": {"z": [-5, 5]}},
            "targets": [{"name": "toe", "output": "toe_deg", "travel": {"wheel_centre_z": [-20.0, 20.0]},
                         "values": [0.3, -0.3], "tolerance": 0.01}],
            "options": {"multistart": 0}}
    (tmp / "design.yaml").write_text(yaml.safe_dump(prob), encoding="utf-8")
    tol = {"schema": "suspkin.tolerance/1", "default": 0.5, "points": {},
           "outputs": ["toe_deg", "camber_deg"], "travel": {"wheel_centre_z": [0.0, 20.0]}, "monte_carlo": {"n": 4}}
    (tmp / "tol.yaml").write_text(yaml.safe_dump(tol), encoding="utf-8")
    return {"load_cases": {"small": tmp / "cases.yaml"}, "design_problems": {"small": tmp / "design.yaml"},
            "tolerance_specs": {"front": {"file": tmp / "tol.yaml", "axle": "front"}},
            "clearance_envelopes": {"ulm": os.path.join(ROOT, "studies", "ulm019_envelope.yaml")}}


@pytest.fixture(scope="module")
def proj(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("proj")
    return new_project(tmp / "car", "ULM019 test", F_YAML, R_YAML, _small_files(tmp),
                       vehicle={"cg_height_mm": 250.0, "c_factor_mm_per_rev": 82.0})


REQUESTS = {
    "sweep": lambda: (run_sweep, SweepRequest("front", (-10.0, 10.0, 10.0), (-5.0, 5.0, 5.0))),
    "vehicle_motion": lambda: (run_vehicle_motion, VehicleMotionRequest({"roll": [0.0, 1.0], "rack": [0.0, 10.0]},
                                                                        roll_stiffness=True, load_cases="small")),
    "loads": lambda: (run_loads, LoadsRequest("small", axles=["front"])),
    "design": lambda: (run_design, DesignRequest("small")),
    "tolerance": lambda: (run_tolerance, ToleranceRequest("front")),
    "clearance": lambda: (run_clearance, ClearanceRequest("front", "ulm", (-10.0, 10.0, 10.0), (-10.0, 10.0, 10.0))),
}


@pytest.fixture(scope="module")
def results(proj):
    return {k: f()[0](proj, f()[1]) for k, f in REQUESTS.items()}


# ------------------------------------------------------------------------------------------------ project

def test_project_round_trip_and_validation(proj, tmp_path):
    p = load_project(proj.path)
    assert p.name == "ULM019 test" and set(p.corners) == {"front", "rear"} and p.migrations == []
    assert p.corners["front"] == proj.corners["front"]
    doc = yaml.safe_load(open(proj.path, encoding="utf-8"))
    bad = copy.deepcopy(doc)
    bad["corners"] = {"front": doc["corners"]["front"]}
    bad["vehicle"] = {"mass_kg": "heavy", "colour": "red"}
    bad["extra"] = 1
    bad["load_cases"] = {"x": "nope.yaml"}
    with pytest.raises(ProjectError) as e:
        project_from_dict(bad, proj.base_dir)
    msg = " ".join(e.value.issues)
    for frag in ("corners must map exactly", "vehicle.mass_kg must be a finite number", "vehicle.colour: unknown",
                 "unknown key 'extra'", "load_cases.x: file 'nope.yaml' not found"):
        assert frag in msg, frag
    with pytest.raises(ProjectError):
        project_from_dict({**doc, "schema": "other/1"}, proj.base_dir)
    # JSON project files work too
    jp = proj.base_dir / "p.json"
    jp.write_text(json.dumps(doc), encoding="utf-8")
    assert load_project(jp).name == p.name


def test_project_migration_hook(proj):
    """A schema_version 0 document (corner files under 'hardpoints') is migrated to version 1."""
    doc = yaml.safe_load(open(proj.path, encoding="utf-8"))
    v0 = {k: v for k, v in doc.items() if k not in ("schema_version", "corners")}
    v0["hardpoints"] = doc["corners"]
    p = project_from_dict(v0, proj.base_dir)
    assert p.migrations == ["0->1"] and p.schema_version == 1 and p.corners == proj.corners


# ------------------------------------------------------------------------------------------------ runs

@pytest.mark.parametrize("kind", list(REQUESTS))
def test_every_run_kind_runs_and_round_trips_through_json(kind, results):
    r = results[kind]
    assert type(r) is RESULT_KINDS[kind]
    assert r.overall_status in ("OK", "PARTIAL"), r.message
    assert r.outputs and r.inputs_hash and r.version and r.timings["total_s"] > 0
    s = json.dumps(r.to_dict(), allow_nan=False)                 # strict JSON
    back = RunResult.from_json(s)
    assert type(back) is type(r) and back.equals(r)
    for k, v in r.outputs.items():
        np.testing.assert_array_equal(back.outputs[k], v)
        assert back.outputs[k].shape == v.shape and back.outputs[k].dtype == v.dtype
    assert len(r.status) == len(r.placards) or kind == "design"


def test_vehicle_motion_result_layout(results):
    r = results["vehicle_motion"]
    assert r.axes == {"roll": [0.0, 1.0], "rack": [0.0, 10.0]}
    assert r.outputs["front.krc_z_mm"].shape == (2, 2) and r.dims["front.krc_z_mm"] == ["roll", "rack"]
    assert r.outputs["roll_deg"].tolist() == [0.0, 1.0]
    assert r.outputs["roll_gradient_deg_per_g"].shape == ()
    assert len(r.status) == 4 and all(s == "OK" for s in r.status)
    # the zero-motion cell is the static design: phase-1b front KRC 29.0 mm
    assert abs(r.outputs["front.krc_z_mm"][0, 0] - 29.0) < 0.05


def test_inputs_hash_is_stable(proj, tmp_path):
    f, req = REQUESTS["sweep"]()
    a, b = f(proj, req), f(proj, SweepRequest("front", (-10.0, 10.0, 10.0), (-5.0, 5.0, 5.0), label="again"))
    assert a.inputs_hash == b.inputs_hash and a.run_id != b.run_id
    c = f(proj, SweepRequest("front", (-10.0, 10.0, 5.0), (-5.0, 5.0, 5.0)))
    assert c.inputs_hash != a.inputs_hash
    # the same project content in another folder gives the same hash (files are hashed by content, not path)
    own = tmp_path / "own"
    own.mkdir()
    shutil.copy(F_YAML, own / "front.yaml")
    shutil.copy(R_YAML, own / "rear.yaml")
    p1 = new_project(own, "ULM019 test", own / "front.yaml", own / "rear.yaml", vehicle=proj.vehicle)
    shutil.copytree(own, tmp_path / "elsewhere" / "deeper")
    p2 = load_project(tmp_path / "elsewhere" / "deeper" / "project.yaml")
    assert p2.corners["front"] != p1.corners["front"]
    assert f(p2, req).inputs_hash == f(p1, req).inputs_hash == a.inputs_hash
    # a changed corner file changes the hash
    d = yaml.safe_load(open(F_YAML, encoding="utf-8"))
    d["corners"][0]["points"]["TRO"][0] += 0.5
    fp = tmp_path / "front_moved.yaml"
    fp.write_text(yaml.safe_dump(d), encoding="utf-8")
    p3 = new_project(tmp_path / "moved", "ULM019 test", fp, R_YAML, vehicle=proj.vehicle)
    assert f(p3, req).inputs_hash != a.inputs_hash


def test_progress_callback_and_cancellation(proj):
    seen = []
    r = run_vehicle_motion(proj, VehicleMotionRequest({"roll": [0.0, 1.0, 2.0]}),
                           progress=lambda frac, msg: seen.append(frac))
    assert r.overall_status == "OK"
    assert seen[0] == 0.0 and seen[-1] == 1.0 and all(b >= a for a, b in zip(seen, seen[1:])) and len(seen) > 4
    tok = CancelToken()
    calls = []

    def prog(frac, msg):
        calls.append(frac)
        if len(calls) == 3:
            tok.cancel()
    rc = run_vehicle_motion(proj, VehicleMotionRequest({"roll": [0.0, 1.0, 2.0, 3.0]}), progress=prog, cancel=tok)
    assert rc.overall_status == "CANCELLED" and rc.outputs == {} and len(calls) == 3
    assert RunResult.from_json(rc.to_json()).overall_status == "CANCELLED"
    tok2 = CancelToken()
    tok2.cancel()
    assert run_loads(proj, LoadsRequest("small"), cancel=tok2).overall_status == "CANCELLED"


def test_bad_inputs_are_input_error_results_not_exceptions(proj):
    assert run_loads(proj, LoadsRequest("nope")).overall_status == "INPUT_ERROR"
    assert run_sweep(proj, SweepRequest("middle")).overall_status == "INPUT_ERROR"
    r = run_vehicle_motion(proj, VehicleMotionRequest({"yaw": [0.0]}))
    assert r.overall_status == "INPUT_ERROR" and "yaw" in r.message


# ------------------------------------------------------------------------------------------------ store

def test_results_store_list_load_and_compare_before_after(proj, tmp_path):
    """Save runs, list them, reload one, and compare a run before and after a design change (F11 moved)."""
    store = ResultsStore(proj)
    req = VehicleMotionRequest({"roll": [0.0, 2.0], "rack": [0.0, 10.0]})
    before = run_vehicle_motion(proj, req)
    d = yaml.safe_load(open(F_YAML, encoding="utf-8"))
    d["corners"][0]["points"]["TRO"][0] += 2.0                      # F11 (TRO), CAD X: 2 mm (lateral, Creo +X left)
    fp = tmp_path / "front_after.yaml"
    fp.write_text(yaml.safe_dump(d), encoding="utf-8")
    p_after = new_project(tmp_path / "after", proj.name, fp, R_YAML, vehicle=proj.vehicle)
    after = run_vehicle_motion(p_after, req)
    pa, pb = store.save(before), store.save(after)
    assert pa.exists() and pb.exists()
    ls = store.list()
    assert {before.run_id, after.run_id} <= {s.run_id for s in ls}
    assert store.load(before.run_id).equals(before)
    cmp = store.compare(before.run_id, after.run_id)
    assert not cmp.same_inputs
    assert any(k == "files.corners.front" for k, _, _ in cmp.input_changes)
    changed = {c.name for c in cmp.changed(1e-9)}
    assert "front.ackermann_pct" in changed and "FL.toe_deg" in changed
    assert "rear.krc_z_mm" not in changed                            # the rear is untouched
    same = compare(before, store.load(before.run_id))
    assert same.same_inputs and not same.changed(0.0) and "Run comparison" in cmp.to_markdown()
    json.dumps(cmp.to_dict(), allow_nan=False)


# ------------------------------------------------------------------------------------------------ registry

def test_channel_registry_covers_every_emitted_output(results):
    """Every output key of every run kind (and the tolerance output labels) has a registry entry. A new
    library output without an entry makes this test fail."""
    keys = set()
    for r in results.values():
        keys |= set(r.outputs)
    keys |= set(results["tolerance"].labels["output"])
    missing = unregistered(keys)
    assert not missing, f"channels without a registry entry: {missing}"
    assert lookup("definitely_not_a_channel_xyz") is None


def test_channel_registry_covers_the_library_output_tables():
    """Static coverage: the sweep column table, the sensitivity outputs, every vehicle pose channel (design,
    rolled + steered + pitched + heaved) and the roll-stiffness fields."""
    import dataclasses
    from suspkin.sensitivity.hardpoints import OUTPUTS
    from suspkin.sweeps import UNITS
    from suspkin.vehicle import VehicleMotion, anti_config_for, build_vehicle, pose_channels, solve_motion
    from suspkin.vehicle.static import RollStiffness
    keys = set(UNITS) | set(OUTPUTS)
    vm = build_vehicle(F_YAML, R_YAML)
    for m in (VehicleMotion(), VehicleMotion(-5.0, 1.5, 0.5, 8.0)):
        keys |= set(pose_channels(solve_motion(vm, m), anti_config_for(vm)))
    keys |= {f.name for f in dataclasses.fields(RollStiffness) if f.type in ("float", float)}
    assert not unregistered(keys), unregistered(keys)
    for k in ("FL.camber_deg", "front.krc_z_mm", "member.tie_rod.axial_N", "pickup.LF.Fx_N", "clearance.tie_rod-rim"):
        assert lookup(k) is not None, k


def test_channels_md_is_current():
    """docs/CHANNELS.md is generated from the registry (regeneration check, not evidence)."""
    with open(os.path.join(ROOT, "docs", "CHANNELS.md"), encoding="utf-8") as fh:
        assert fh.read() == channels_markdown()


# ------------------------------------------------------------------------------------------------ CLI

def test_cli_project_new_run_list_compare(tmp_path, capsys):
    from suspkin.__main__ import main
    folder = tmp_path / "cli"
    assert main(["project", "new", str(folder), "--name", "cli car", "--front", F_YAML, "--rear", R_YAML]) == 0
    pf = str(folder / "project.yaml")
    assert main(["project", "run", pf, "vehicle_motion", "--set", "axes.roll=0,1", "--label", "a"]) == 0
    assert main(["project", "run", pf, "sweep", "--set", "bump=-10,10,10", "--label", "b"]) == 0
    capsys.readouterr()
    assert main(["project", "list", pf]) == 0
    out = capsys.readouterr().out
    ids = [ln.split()[0] for ln in out.splitlines()[1:] if ln.strip()]
    assert len(ids) == 2 and "vehicle_motion" in out and "sweep" in out
    assert main(["project", "compare", pf, ids[0], ids[0]]) == 0
    assert "Run comparison" in capsys.readouterr().out
    assert main(["project", "run", pf, "loads", "--set", "cases=none"]) == 1          # input error
    assert main(["project", "list", str(tmp_path / "missing.yaml")]) == 1
