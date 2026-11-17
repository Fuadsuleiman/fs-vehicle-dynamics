"""Hardpoint sensitivity and tolerance stack-up invariants over random corners.

* implicit differentiation (s07) equals a central difference of full re-solves of the perturbed corner, for every
  built-in output on random coordinates;
* translation invariance: moving every hardpoint by the same amount along x (fore-aft) changes no body-referenced
  output, so the x-columns of dy/db sum to zero (the steer-axis ground x moves with the car: the sum is 1);
* the stack-up does not depend on the frame or the unit of the hardpoint file (isotropic tolerances, mm, reference
  frame as docs/design_format.md states), and the worst case is never below the RSS.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

import property_cars as G
from suspkin.model import load_hardpoints_dict
from suspkin.sensitivity.hardpoints import OUTPUTS, hardpoint_sensitivity, sensitivity_by_resolve
from suspkin.tolerance import stack_up, tolerance_spec

KEYS = ("dw_pushrod", "dw_pullrod", "dw_direct", "macpherson", "multilink_four_link", "trailing_arm")


def _outputs(model):
    outs = ["camber_deg", "toe_deg", "half_track_change_mm", "bump_steer_deg_per_m", "bump_camber_deg_per_m",
            "krc_height_mm", "swing_arm_slope", "wheel_recession_mm"]
    if model.steer_axis_keys is not None:
        outs += ["caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "steer_axis_ground_x_mm"]
    if "s_d" in model.system.scalars:
        outs += ["motion_ratio", "dmr_dz_per_m"]
    return outs


@pytest.mark.parametrize("key,index", G.corner_cases(KEYS))
def test_implicit_sensitivity_matches_resolve_and_is_translation_invariant(key, index):
    m = G.cached_corner(key, index).model
    outs = _outputs(m)
    pts = [k for k in m.hardpoints.points if k not in ("SP", "CP")]
    s = hardpoint_sensitivity(m, outs, pts, wheel_centre_z=10.0)
    assert s.status.name == "OK"
    rng = np.random.default_rng([G.SEED, 29, index, G._stable(key)])
    for o in rng.choice(outs, 3, replace=False):
        k = str(rng.choice(pts))
        ax = int(rng.integers(3))
        ref = sensitivity_by_resolve(m, str(o), k, ax, wheel_centre_z=10.0)
        got = s.matrix[s.outputs.index(str(o)), s.labels.index(f"{k}.{'xyz'[ax]}")]
        scale = max(1e-3, float(np.abs(s.matrix[s.outputs.index(str(o))]).max()))
        assert got == pytest.approx(ref, abs=2e-5 * scale + 1e-9), (o, k, ax)
    xs = [s.labels.index(f"{k}.x") for k in pts]
    for i, o in enumerate(outs):
        total = float(s.matrix[i, xs].sum())
        expect = 1.0 if o == "steer_axis_ground_x_mm" else 0.0
        scale = max(1.0, float(np.abs(s.matrix[i, xs]).max()))
        assert total == pytest.approx(expect, abs=1e-6 * scale), o


@pytest.mark.parametrize("key,index", G.corner_cases(("dw_pushrod", "macpherson", "multilink_four_link")))
def test_stack_up_is_frame_and_unit_invariant(key, index):
    rc = G.cached_corner(key, index)
    doc = {"schema": "suspkin.tolerance/1", "default": 0.5, "outputs": ["toe_deg", "camber_deg",
                                                                         "bump_steer_deg_per_m", "krc_height_mm"],
           "travel": {"wheel_centre_z": [-20.0, 0.0, 20.0]}, "monte_carlo": {"n": 0}}
    a = stack_up(rc.hp, tolerance_spec(doc, rc.hp, rc.model.drivers), rc.model.drivers)
    rng = np.random.default_rng([G.SEED, 31, index, G._stable(key)])
    fwd, up = G.random_cad_frame(rng)
    hp = next(iter(load_hardpoints_dict(G.to_source_frame(rc.doc, fwd, up, "m", rng.uniform(-0.5, 0.5, 3)))
                   .corners.values()))
    b = stack_up(hp, tolerance_spec(doc, hp, rc.model.drivers), rc.model.drivers)
    assert np.allclose(a.nominal, b.nominal, rtol=1e-7, atol=1e-8)
    assert np.allclose(a.worst_case, b.worst_case, rtol=1e-6, atol=1e-9)
    assert np.allclose(a.rss, b.rss, rtol=1e-6, atol=1e-9)
    assert np.all(a.worst_case >= a.rss - 1e-12)
    assert all(math.isfinite(x) for x in a.worst_case.ravel())
