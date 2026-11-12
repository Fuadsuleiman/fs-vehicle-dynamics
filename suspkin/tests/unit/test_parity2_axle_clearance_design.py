"""Axle-level clearance and design from targets (parity 2, TOPOLOGIES gaps 2 and 4).

References: the axle tube against a chassis box above it in heave and roll, by hand (a horizontal capsule of radius
r at the wheel-centre height under a box face: clearance = z_face − z_top of the tube's highest point inside the box's
y-extent); a locator against a rim from the wheel spec (and a named error without one); the CLI and app clearance on
an axle file; the axle design moves the Panhard rod to a roll-centre target and the written file re-solves to it; a
clearance constraint is respected; a rim pair without a wheel spec is a named input error.
"""
from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.clearance.axle import axle_clearance_sweep, axle_pair_distances, axle_scene
from suspkin.clearance.scene import envelope_from_dict
from suspkin.topology.axle import axle_from_dict, axle_outputs, build_axle, load_axle, solve_axle

EX = os.path.join(ROOT, "data", "examples")


def _doc(name):
    with open(os.path.join(EX, name), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def test_axle_tube_against_a_chassis_box_by_hand():
    """Four-link axle, the 75 mm tube WC_L → WC_R (z = 300 at design) under a box whose bottom face is at z = 420,
    |y| ≤ 200: in heave h the tube rises by h, so the clearance is 420 − (300 + h) − 37.5 exactly. In body roll the
    tube tilts and one end rises past the box's lower edge: the clearance is the common perpendicular of that edge
    and the tube's core line, less the radius (by hand below)."""
    env = envelope_from_dict({"schema": "suspkin.envelope/1", "rim": None,
                              "chassis": [{"name": "tank", "type": "box", "centre": [0.0, 0.0, 520.0],
                                           "half_size": [80.0, 200.0, 100.0]}]})
    m = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_four_link.yaml")))
    for h in (-20.0, 0.0, 25.0):
        p = solve_axle(m, heave_mm=h)
        d = axle_pair_distances(m, p.q, env)["axle_tube~tank"][0]
        assert d == pytest.approx(420.0 - (300.0 + h) - 37.5, abs=1e-6)
    p = solve_axle(m, roll_deg=2.0)
    X = m.system.state(p.q)
    L, R = X.pt("WC_L"), X.pt("WC_R")
    u = (R - L) / np.linalg.norm(R - L)
    t = (-200.0 - L[1]) / u[1] if u[1] != 0 else 0.0           # the tube's axis point at y = −200 (inside the box)
    z_axis = float((L + t * u)[2])
    zt = max(z_axis, float((L + ((200.0 - L[1]) / u[1]) * u)[2]))
    tilt = math.acos(abs(u[1]))                                 # the tube's angle to the y axis
    d = axle_pair_distances(m, p.q, env)["axle_tube~tank"][0]
    # the tube rises past the box's lower edge: the closest approach is the common perpendicular of that edge (a
    # line along x at y = ∓200, z = 420) and the core line (skew: the rolled axle also steers a little), less the
    # radius; ≈ (420 − z_core at the edge) cos(tilt)
    n = np.cross(np.array([1.0, 0.0, 0.0]), u)
    edge = min(abs(float((L - np.array([0.0, y, 420.0])) @ n)) / np.linalg.norm(n) for y in (-200.0, 200.0))
    assert d == pytest.approx(edge - 37.5, abs=1e-6)
    assert d == pytest.approx((420.0 - zt) * math.cos(tilt) - 37.5, abs=1e-3)
    res = axle_clearance_sweep(m, env, heave=(-20.0, 20.0, 20.0), roll=(-2.0, 2.0, 2.0))
    assert res.solved and min(r.min_mm for r in res.results if r.pair == "axle_tube~tank") < d + 1e-9


def test_axle_rims_come_from_the_wheel_spec():
    """With ``wheel.rim_preset`` the scene has both rims and the locators are paired with them; without a wheel spec
    no rim (never a silent generic rim) and a rim pair is a named input error."""
    d = _doc("solid_axle_dixon_panhard.yaml")
    d["wheel"]["rim_preset"] = "road_16in"
    m = build_axle(axle_from_dict(d, "a"))
    env = envelope_from_dict({"schema": "suspkin.envelope/1"})
    from suspkin.clearance.scene import resolve_rim
    e = resolve_rim(env, m.hardpoints)
    names = {it.name for it in axle_scene(m, m.q0, e)}
    assert {"rim_L", "rim_R"} <= names
    dd = axle_pair_distances(m, m.q0, env)
    assert "link_lower_left~rim_L" in dd and math.isfinite(dd["link_lower_left~rim_L"][0])
    m0 = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_panhard.yaml")))
    d0 = axle_pair_distances(m0, m0.q0, env)
    assert not [k for k in d0 if "rim" in k]
    from suspkin.clearance.check import RimNotChecked
    env2 = envelope_from_dict({"schema": "suspkin.envelope/1", "pairs": [["link_lower_left", "rim_L"]]})
    with pytest.raises(RimNotChecked, match="needs a rim"):
        axle_pair_distances(m0, m0.q0, env2)


def test_clearance_cli_and_app_on_an_axle_file(tmp_path):
    out = tmp_path / "c.csv"
    r = subprocess.run([sys.executable, "-m", "suspkin", "clearance", os.path.join(EX, "solid_axle_watts.yaml"),
                        "--bump", "-20", "20", "--step", "20", "--steer", "-2", "2", "--steer-step", "2",
                        "--out", str(out)], capture_output=True, text=True, cwd=ROOT, encoding="utf-8")
    assert r.returncode in (0, 2), r.stderr
    assert "axle heave" in out.read_text(encoding="utf-8") and "watts_rod_WC1" in out.read_text(encoding="utf-8")
    from suspkin.app.project import new_project
    from suspkin.app.runs import ClearanceRequest, run_clearance
    shutil.copy(os.path.join(EX, "solid_axle_watts.yaml"), tmp_path / "rear.yaml")
    shutil.copy(os.path.join(EX, "macpherson_blundell_2_3_2.yaml"), tmp_path / "front.yaml")
    proj = new_project(tmp_path / "proj", "mixed", tmp_path / "front.yaml", tmp_path / "rear.yaml")
    rr = run_clearance(proj, ClearanceRequest(axle="rear", bump=(-10.0, 10.0, 10.0), steer=(-1.0, 1.0, 1.0)))
    assert rr.overall_status == "OK"
    assert rr.axes["heave_mm"] == [-10.0, 0.0, 10.0] and rr.outputs["clearance.min_mm"].shape == (3, 3)


def _problem(tmp_path, extra=None):
    shutil.copy(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), tmp_path / "a.yaml")
    m = build_axle(load_axle(tmp_path / "a.yaml"))
    rc0 = axle_outputs(solve_axle(m))["roll_centre_z_mm"]
    doc = {"schema": "suspkin.design/1", "hardpoints": "a.yaml", "variables": {"P7": {"z": [-80, 80]}},
           "targets": [{"output": "roll_centre_z_mm", "value": rc0 + 30.0, "tolerance": 0.2}]}
    doc.update(extra or {})
    (tmp_path / "p.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    return tmp_path / "p.yaml", rc0


def test_axle_design_moves_the_panhard_rod_to_a_roll_centre_target(tmp_path):
    """One variable (the Panhard rod's axle end height), one target (the roll centre 30 mm higher): the design meets
    it and the written axle file, re-loaded and re-solved on its own, has that roll centre."""
    from suspkin.design.axle import load_axle_problem, run_axle_design
    p, rc0 = _problem(tmp_path)
    r = run_axle_design(load_axle_problem(p))
    assert r.status.ok and not r.warnings, (r.status, r.message, r.after)
    out = r.write_hardpoints(tmp_path / "designed.yaml")
    rc1 = axle_outputs(solve_axle(build_axle(load_axle(out))))["roll_centre_z_mm"]
    assert rc1 == pytest.approx(rc0 + 30.0, abs=0.2)
    assert r.moves["P7.z"][1] - r.moves["P7.z"][0] > 10.0
    cli = subprocess.run([sys.executable, "-m", "suspkin", "design", str(p), "--out", str(tmp_path / "cli.yaml")],
                         capture_output=True, text=True, cwd=ROOT, encoding="utf-8")
    assert cli.returncode == 0, cli.stdout + cli.stderr
    assert "roll_centre_z_mm" in (tmp_path / "cli.md").read_text(encoding="utf-8")


def test_axle_design_respects_a_clearance_constraint_and_names_bad_input(tmp_path):
    from suspkin.design.axle import load_axle_problem, run_axle_design
    from suspkin.design.problem import DesignInputError
    m = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_panhard.yaml")))
    env = envelope_from_dict({"schema": "suspkin.envelope/1"})
    c0 = axle_pair_distances(m, m.q0, env)["axle_tube~panhard_panhard"][0]
    p, rc0 = _problem(tmp_path, {"variables": {"P3": {"z": [-80, 80]}, "P7": {"z": [-80, 80]}},
                                 "constraints": [{"type": "min_clearance", "pair": "axle_tube~panhard_panhard",
                                                  "min": c0 + 10.0, "travel": {"heave": [0.0]}}]})
    r = run_axle_design(load_axle_problem(p))
    assert r.clearance["0:axle_tube~panhard_panhard"][1] >= c0 + 10.0 - 1e-3
    assert not r.warnings and r.after["0:roll_centre_z_mm"][0] == pytest.approx(rc0 + 30.0, abs=0.2)
    bad, _ = _problem(tmp_path, {"constraints": [{"type": "min_clearance", "pair": "panhard_panhard~rim_L"}]})
    with pytest.raises(DesignInputError, match="needs a rim"):
        load_axle_problem(bad)
    bad2, _ = _problem(tmp_path, {"targets": [{"output": "not_an_output", "value": 1.0}]})
    with pytest.raises(DesignInputError, match="not an axle output"):
        load_axle_problem(bad2)
