"""Design (s08) invariants on random steered corners.

* reversibility: move the tie-rod inner point TRI of a random car A by a few mm (car B); designing B's TRI (y, z)
  against car A's toe curve over the bump travel recovers A's TRI;
* frame and unit invariance: the same run on car B typed in a CAD frame, in inches, with an origin offset gives the
  same optimum (design variables and results are in the reference frame, docs/design_format.md).
"""
from __future__ import annotations

import copy
import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.design.problem import problem_from_dict
from suspkin.design.run import run_design
from suspkin.model import load_hardpoints_dict
from suspkin.outputs.pose import solve_pose

ZS = [-20.0, -10.0, 0.0, 10.0, 20.0]


@pytest.mark.parametrize("key,index", G.corner_cases(("dw_pushrod", "macpherson"), n=max(2, G.N_EXAMPLES)))
def test_design_recovers_a_moved_tie_rod_point_in_any_frame(key, index):
    a = G.cached_corner(key, index)
    toe = [solve_pose(a.model, wheel_centre_z=z).wheel().toe_deg for z in ZS]
    rng = np.random.default_rng([G.SEED, 61, index, G._stable(key)])
    shift = np.array([0.0, *rng.uniform(-4.0, 4.0, 2)])
    b = copy.deepcopy(a.doc)
    b["corners"][0]["points"]["TRI"] = [float(x) for x in np.asarray(a.doc["corners"][0]["points"]["TRI"]) + shift]
    prob = {"schema": "suspkin.design/1", "name": "recover TRI", "drivers": ["wheel_centre_z", "rack_travel"],
            "variables": {"TRI": {"y": [-10, 10], "z": [-10, 10]}},
            "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": ZS}, "values": toe, "tolerance": 0.001}],
            "options": {"multistart": 0, "regularisation": "off"}}
    fwd, up = G.random_cad_frame(rng)
    xs = []
    for d in (b, G.to_source_frame(b, fwd, up, "in", rng.uniform(-10, 10, 3))):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            res = run_design(problem_from_dict(prob, hardpoint_file=load_hardpoints_dict(d)))
        assert res.status.name in ("CONVERGED", "OK"), (res.status, res.message)
        xs.append(np.asarray(res.x, float))
    want = np.asarray(a.hp.points["TRI"])[1:]
    assert np.allclose(xs[0], want, atol=0.02), (xs[0], want)
    assert np.allclose(xs[1], xs[0], atol=1e-4)
