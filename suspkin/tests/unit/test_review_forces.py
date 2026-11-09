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
    return vehicle_from({}, axles)


def _corners(axles):
    return {cid: (an, sd) for an, a in axles.items() for cid, sd in a.corners.items()}


# ------------------------------------------------------------------------------------------- review #1
def test_report_outer_wheel_tie_rod_uses_the_right_corner_load_once_mirrored(axles):
    """The report's outer-wheel (FR) tie-rod load at the lock: the FR cornering load is in the vehicle frame of the
    right corner, so it is passed with side='right' as it is (corner_loads mirrors it once). The report mirrored it
    twice, putting the lateral force outboard on the template (+113 N instead of -10 N)."""
    cf_v = vehicle_from(yaml.safe_load(open(CASES))["vehicle"], axles)
    t = tyre_loads(cf_v, LoadCase("cornering", ay_g=1.6), _corners(axles))["FR"].load
    m = axles["front"].model
    pose = solve_pose(m, rack_travel=27.9)
    want = corner_loads(m, pose.q, t, side="right").member("tie_rod").axial_N
    text = open(os.path.join(ROOT, "reports", "ulm019_loads.md")).read()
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
