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


# ------------------------------------------------------------------------------------------------ #2 Setup sheet
def test_2_front_weight_fraction_of_the_setup_sheet_is_read():
    """The generic FS car states front_weight_fraction in its hardpoint files' vehicle block (the Setup sheet).
    vehicle_from documents "cases file over Setup sheet over derived", but ignored that key and raised
    LoadCaseError, so roll_stiffness of the shipped example car failed unless a caller copied the key in."""
    from suspkin.forces.cases import axle_from_file, vehicle_from
    from suspkin.model import load_hardpoints
    from suspkin.vehicle import build_vehicle
    from suspkin.vehicle.static import roll_stiffness

    car = G.DATA / "examples" / "generic_fs_car"
    vm = build_vehicle(car / "front.yaml", car / "rear.yaml")
    rs = roll_stiffness(vm)
    assert math.isfinite(rs.roll_gradient_deg_per_g) and math.isfinite(rs.lltd_front_pct)
    assert rs.sources["front_weight_fraction"].startswith("Setup sheet")
    axles = {ax: axle_from_file(load_hardpoints(car / f"{ax}.yaml")) for ax in ("front", "rear")}
    v = vehicle_from({}, axles, require_mu=False)
    assert v.front_weight_fraction == pytest.approx(0.47)
    assert vehicle_from({"front_weight_fraction": 0.5}, axles, require_mu=False).front_weight_fraction == 0.5
