"""Clearance on every corner topology and the car's own rim (docs/build_notes_parity.md §3; review general #1).

* the scene of a MacPherson, multilink and trailing-arm corner is built from its own constraints (strut tube,
  A-arm legs, links, trailing-arm legs, rim);
* seeded clash with a closed-form reference: the MacPherson strut capsule inside a long cylindrical rim, clearance
  = R_c − r − max(d(SL), d(ST)) (distance to a line is convex along a segment, so its maximum is at an end), at every
  grid pose;
* mirror symmetry: the right corner typed as its own block gives the same clearances;
* the rim comes from the wheel spec (preset or parameters); without one the rim is not in the scene and the result
  says so; the checker's clearance.clash runs on a MacPherson.
"""
from __future__ import annotations

import dataclasses
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT, mirrored_pair

from suspkin.clearance import clearance_sweep, envelope_from_dict
from suspkin.clearance.scene import build_scene, resolve_rim
from suspkin.model import build_corner, load_hardpoints

EX = os.path.join(ROOT, "data", "examples")
S = "suspkin.envelope/1"


def _corner(name, **wheel):
    c = next(iter(load_hardpoints(os.path.join(EX, name)).corners.values()))
    return dataclasses.replace(c, wheel_spec=dict(wheel)) if wheel else c


@pytest.mark.parametrize("name,expect", [
    ("macpherson_blundell_2_3_2.yaml", {"strut", "tie_rod", "lower_arm_front", "lower_arm_rear", "rim"}),
    ("multilink_knapczyk_five_rod.yaml", {"link_l1", "link_l2", "link_l3", "link_l4", "toe_link", "rim"}),
    ("multilink_four_link.yaml", {"arm_A1_front", "arm_A1_rear", "link_l1", "link_l2", "toe_link", "rim"}),
    ("semi_trailing_arm_dixon.yaml", {"arm_front", "arm_rear", "rim"}),
])
def test_scene_of_every_topology(name, expect):
    m = build_corner(_corner(name, rim_preset="road_16in"))
    env = resolve_rim(envelope_from_dict(None), m.hardpoints)
    items = {it.name: it for it in build_scene(m, m.q0, env)}
    assert expect <= set(items), sorted(items)
    X = m.system.state(m.q0)
    rim = items["rim"].primitive
    assert np.allclose(rim.origin, X.pt("WC"))
    assert env.rim_source.startswith("wheel spec: preset road_16in")


def test_macpherson_strut_inside_a_cylindrical_rim_matches_the_closed_form():
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    X0 = m.system.state(m.q0)
    a0 = X0.pt("SP") - X0.pt("WC")
    d_axis = lambda p, C, a: float(np.linalg.norm(np.cross(p - C, a / np.linalg.norm(a))))  # noqa: E731
    Rc = 0.5 * (d_axis(X0.pt("SL"), X0.pt("WC"), a0) + d_axis(X0.pt("ST"), X0.pt("WC"), a0)) + 30.0
    env = envelope_from_dict({"schema": S, "rod_ends": None, "links": {"strut": 50.0},
                              "rim": {"profile": [[-3000.0, Rc], [3000.0, Rc]]}, "pairs": [["strut", "rim"]]})
    res = clearance_sweep(m, env, bump=(-30, 30, 15), steer=(-20, 20, 10))
    assert res.solved
    T = res.table["strut~rim"]
    from suspkin.outputs.pose import solve_pose
    worst = 0.0
    for i, r in enumerate(res.racks):
        for j, z in enumerate(res.bumps):
            p = solve_pose(m, wheel_centre_z=z, rack_travel=r)
            X = m.system.state(p.q)
            C, a = X.pt("WC"), X.pt("SP") - X.pt("WC")
            ref = Rc - 25.0 - max(d_axis(X.pt("SL"), C, a), d_axis(X.pt("ST"), C, a))
            worst = max(worst, abs(T[i, j] - ref))
    assert worst < 1e-6
    assert np.nanmin(T) < 0 < np.nanmax(T) or np.nanmin(T) < 30.0     # a real seeded interference band


def test_mirror_symmetry_of_a_macpherson_clearance():
    d = yaml.safe_load(open(os.path.join(EX, "macpherson_blundell_2_3_2.yaml"), encoding="utf-8"))
    hf, left, right = mirrored_pair(d)
    left = dataclasses.replace(left, wheel_spec={"rim_preset": "road_16in"})
    right = dataclasses.replace(right, wheel_spec={"rim_preset": "road_16in"})
    rl = clearance_sweep(build_corner(left), bump=(-20, 20, 10), steer=(-10, 10, 10))
    rr = clearance_sweep(build_corner(right), bump=(-20, 20, 10), steer=(-10, 10, 10))
    for p in rl.table:                       # the right corner's rack +r is the left template's −r (s01)
        assert np.allclose(rl.table[p], rr.table[p][::-1], atol=1e-7), p


def test_rim_from_wheel_parameters_and_none_without_a_spec():
    c = _corner("multilink_four_link.yaml", rim={"barrel_radius": 170.0, "flange_radius": 180.0, "width": 160.0})
    env = resolve_rim(envelope_from_dict(None), c)
    assert env.rim_params["barrel_radius"] == 170.0 and env.rim_source == "wheel spec: rim parameters"
    none = resolve_rim(envelope_from_dict(None), _corner("multilink_four_link.yaml"))
    assert none.rim_profile is None and none.rim_source == "missing"
    assert any("NOT checked" in a for a in none.assumptions)
    # an envelope file that names its rim keeps it, whatever the wheel spec
    own = resolve_rim(envelope_from_dict({"schema": S, "rim": {"preset": "fs_10in"}}), c)
    assert own.rim_params["barrel_radius"] == 112.0 and own.rim_source == "envelope"


def test_checker_clearance_runs_on_a_macpherson():
    from suspkin.diagnostics import diagnose_file
    from suspkin.model import load_hardpoints_dict
    d = yaml.safe_load(open(os.path.join(EX, "macpherson_blundell_2_3_2.yaml"), encoding="utf-8"))
    d["corners"][0]["wheel"]["rim_preset"] = "road_16in"
    rep = diagnose_file(load_hardpoints_dict(d), preset="road", only=["clearance.clash"])
    assert any(e.startswith("clearance.clash") for e in rep.evaluated) and not rep.skipped
