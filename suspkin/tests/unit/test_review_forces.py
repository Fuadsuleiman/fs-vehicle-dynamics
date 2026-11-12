"""Regression tests for the forces review (docs/review_forces.md). Each test failed before its fix."""
import io
import json
import math
import os
import re
import contextlib

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.__main__ import main
from suspkin.forces import PatchLoad, corner_loads
from suspkin.forces.cases import (SCHEMA, LoadCase, LoadCaseError, axles_from_files, cases_from_dict, run_cases,
                                  tyre_loads, vehicle_from)
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.status import Status

ULM_F = os.path.join(ROOT, "data", "ulm019_front.yaml")
ULM_R = os.path.join(ROOT, "data", "ulm019_rear.yaml")
CASES = os.path.join(ROOT, "studies", "ulm019_loads.yaml")


@pytest.fixture(scope="module")
def axles():
    return axles_from_files({"front": ULM_F, "rear": ULM_R})


@pytest.fixture(scope="module")
def vehicle(axles):
    return vehicle_from({"category": "fs"}, axles)


def _corners(axles):
    return {cid: (an, sd) for an, a in axles.items() for cid, sd in a.corners.items()}


# ------------------------------------------------------------------------------------------- review #1
def test_report_outer_wheel_tie_rod_uses_the_right_corner_load_once_mirrored(axles):
    """The report's outer-wheel (FR) tie-rod load at the lock: the FR cornering load is in the vehicle frame of the
    right corner, so it is passed with side='right' as it is (corner_loads mirrors it once). The report mirrored it
    twice, putting the lateral force outboard on the template (+113 N instead of -10 N)."""
    cf_v = vehicle_from(yaml.safe_load(open(CASES, encoding="utf-8"))["vehicle"], axles)
    t = tyre_loads(cf_v, LoadCase("cornering", ay_g=1.6), _corners(axles))["FR"].load
    m = axles["front"].model
    pose = solve_pose(m, rack_travel=27.9)
    want = corner_loads(m, pose.q, t, side="right").member("tie_rod").axial_N
    text = open(os.path.join(ROOT, "reports", "ulm019_loads.md"), encoding="utf-8").read()
    got = re.search(r"carries ([+\-−]?\d+) N in its tie rod", text)
    assert got is not None
    assert float(got.group(1).replace("−", "-")) == pytest.approx(want, abs=0.5)


# ------------------------------------------------------------------------------------------- review #2
def test_wheel_lift_placard_stays_on_the_lifting_corner(axles, vehicle):
    t = tyre_loads(vehicle, LoadCase("x", ay_g=3.0), _corners(axles))
    lifting = {cid for cid, x in t.items() if x.load.force[2] < 0}
    assert lifting == {"FL", "RL"}
    for cid, x in t.items():
        lifts = [p for p in x.placards if p.startswith("WHEEL_LIFT")]
        assert (len(lifts) == 1 and f" {cid} " in lifts[0]) if cid in lifting else lifts == [], (cid, x.placards)


# ------------------------------------------------------------------------------------------- review #3
BAD_CASES = [
    {"cases": [{"name": "a", "ay_g": 1.0, "pneumatic_trail_mm": "abc"}]},
    {"cases": [{"name": "a", "bump_mm": "x"}]},
    {"cases": [{"name": "a", "factors": [1, 2]}]},
    {"cases": [{"name": "a", "corners": "FL", "factors": {"fz": 2.0}}]},
    {"cases": [{"name": "a", "factors": {"fz": float("nan")}}]},
    {"cases": [{"name": "a", "factors": {"fx": float("inf")}}]},
    {"cases": [{"name": "a"}], "envelope": {"bump_mm": 5}},
    {"cases": [{"name": "a"}], "envelope": {"bump_mm": [float("nan")]}},
    {"cases": [{"name": "a"}], "envelope": [1, 2]},
    {"cases": [{"name": "a"}], "vehicle": [1, 2]},
    {"cases": [5]},
    {"cases": []},
]


@pytest.mark.parametrize("extra", BAD_CASES)
def test_bad_case_files_are_input_errors(extra):
    with pytest.raises(LoadCaseError):
        cases_from_dict({"schema": SCHEMA, **extra})


def test_unknown_corner_names_are_an_input_error_not_an_empty_run(axles, vehicle):
    with pytest.raises(LoadCaseError, match="XX"):
        run_cases(axles, vehicle, [LoadCase("p", corners=("XX",), factors={"fz": 2.0})], only_axles=["front"])
    # a corner of the other axle is valid: nothing to solve on this axle
    r = run_cases(axles, vehicle, [LoadCase("p", corners=("RL",), factors={"fz": 2.0})], only_axles=["front"])
    assert r.results == [] and r.failed == []


@pytest.mark.parametrize("extra", BAD_CASES[:4] + BAD_CASES[6:])
def test_loads_cli_never_crashes_on_a_bad_case_file(tmp_path, extra):
    doc = {"schema": SCHEMA, "axles": {"rear": ULM_R}, **extra}
    p = tmp_path / "c.yaml"
    p.write_text(yaml.safe_dump(doc), encoding="utf-8")
    with contextlib.redirect_stdout(io.StringIO()):
        assert main(["loads", ULM_F, "--cases", str(p), "--out", str(tmp_path / "o.csv")]) == 1


# ------------------------------------------------------------------------------------------- review #4
def test_failed_result_is_strict_json():
    m = build_corner(load_hardpoints(ULM_F).corners["FL"])
    r = corner_loads(m, np.full(m.system.n, np.nan), PatchLoad())
    assert r.status is Status.INPUT_OUT_OF_RANGE
    d = r.to_dict()
    s = json.dumps(d, allow_nan=False)
    assert json.loads(s) == d and d["cond"] is None


# ------------------------------------------------------------------------------------------- review #5
def test_csv_joint_rows_name_the_body_the_force_acts_on(axles, vehicle):
    from suspkin.forces.cases import loads_csv
    import csv
    run = run_cases(axles, vehicle, [LoadCase("s")], only_axles=["front"])
    text = loads_csv(run)
    assert any("on_body" in ln for ln in text.splitlines() if ln.startswith("#"))
    rows = list(csv.DictReader(io.StringIO("\n".join(ln for ln in text.splitlines() if not ln.startswith("#")))))
    j = {r["item"]: r for r in rows if r["record"] == "joint" and r["corner"] == "FL"}
    assert (j["lower_ball_joint"]["on_body"], j["lower_ball_joint"]["from_body"]) == ("upright", "lower_wishbone")
    assert (j["pushrod_outer"]["on_body"], j["pushrod_outer"]["from_body"]) == ("upper_wishbone", "pushrod")
    pk = [r for r in rows if r["record"] == "pickup"]
    assert pk and all(r["on_body"] == "chassis" for r in pk)
    assert run.results[0].loads.joint("lower_ball_joint").on_body == "upright"


# ------------------------------------------------------------------------------------------- review #6
def test_large_load_placard_is_relative_to_the_whole_applied_load():
    """A pure moment or a body force alone is not a 'large load' just because the tyre force is zero."""
    m = build_corner(load_hardpoints(ULM_F).corners["FL"])
    r = corner_loads(m, m.q0, PatchLoad(moment=(0.0, 0.0, 2.0e4)))
    assert r.ok and "LARGE_LOAD" not in r.placards
    r = corner_loads(m, m.q0, PatchLoad(body_force=(0.0, 0.0, -200.0)))
    assert r.ok and "LARGE_LOAD" not in r.placards
    assert math.isfinite(r.member("pushrod").axial_N)


# ------------------------------------------------------------------------------------------- review #7
def test_joint_rows_carry_cad_positions(axles, vehicle):
    """An upright FEA needs the ball-joint positions in the CAD frame; the joint rows left X_cad.. blank."""
    from suspkin.forces.cases import loads_csv
    import csv
    run = run_cases(axles, vehicle, [LoadCase("s")], only_axles=["front"])
    rows = list(csv.DictReader(io.StringIO("\n".join(ln for ln in loads_csv(run).splitlines()
                                                      if not ln.startswith("#")))))
    cad = axles["front"].cad
    for r in (r for r in rows if r["record"] == "joint"):
        v = np.array([float(r[k]) for k in ("x_mm", "y_mm", "z_mm")])
        np.testing.assert_allclose([float(r[k]) for k in ("X_cad", "Y_cad", "Z_cad")], cad.point(v), atol=2e-3)
    fl = next(r for r in rows if r["record"] == "joint" and r["corner"] == "FL" and r["item"] == "lower_ball_joint")
    typed = yaml.safe_load(open(ULM_F, encoding="utf-8"))["corners"][0]["points"]["LBJ"]       # design pose = the typed Creo point
    np.testing.assert_allclose([float(fl[k]) for k in ("X_cad", "Y_cad", "Z_cad")], typed, atol=2e-3)


# ------------------------------------------------------------------------------------------- review #8
def test_report_headline_qualifies_upper_leg_loads_with_the_plate_bracket_value():
    """The rear upper-rear leg 9.69 kN headline is a truss-bracket value (D29); the plate bracket gives about half.
    The headline must say so, with the plate value computed by the report script."""
    text = open(os.path.join(ROOT, "reports", "ulm019_loads.md"), encoding="utf-8").read()
    head = text.split("## 1.")[0]
    m = re.search(r"upper_wishbone_rear_leg 9\.69 kN tension \(pothole\) \[truss bracket; (\d+\.\d+) kN with the plate", head)
    assert m is not None
    assert float(m.group(1)) == pytest.approx(5.04, abs=0.01)
