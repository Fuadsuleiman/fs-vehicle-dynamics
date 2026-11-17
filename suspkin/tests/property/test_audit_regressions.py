"""Regression tests of the bugs found by the invariant audit (docs/review_audit_invariants.md). Each is the
smallest repro of one finding; the property tests that found them are in this directory."""
from __future__ import annotations

import math

import numpy as np
import pytest

import property_cars as G
from suspkin.outputs.axle import heave_roll_centre


# ------------------------------------------------------------------------------------------------ #1 KRC coincident
@pytest.mark.parametrize("z", [-15.0, 0.0, 12.0])
def test_1_coincident_swing_arm_lines_give_the_centre_plane_point_not_the_origin(z):
    """A trailing arm on a lateral pivot axis has ω_x = 0: both swing-arm lines are the horizontal line through the
    contact points. In heave that line is off the static ground, so the KRC must sit on it (Dixon's velocity form
    h = Z_P + Y_P v_y/v_z, which the module says agrees to round-off), not at the body origin (0, 0)."""
    m = G.random_corner("trailing_arm", 0).model
    hr = heave_roll_centre(m, z)
    assert hr.krc.coincident
    assert hr.krc.y == 0.0
    assert hr.krc.z == pytest.approx(hr.z_velocity_form_mm, abs=1e-9)
    assert hr.z_above_ground_line_mm == pytest.approx(0.0, abs=1e-9)
