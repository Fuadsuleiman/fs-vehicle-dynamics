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


# ------------------------------------------------------------------------------------------------ #3 failed roll state
@pytest.mark.parametrize("phi", [math.nan, math.inf, 89.0])
def test_3_a_failed_roll_state_carries_its_status(phi):
    """roll_state on a roll that cannot be solved returned status None (one NaN too many shifted the status into the
    placards and NaN into krc), so the checker's camber-recovery check crashed on rs.status.value instead of
    reporting the roll as not applicable."""
    from suspkin.outputs.axle import roll_state
    from suspkin.status import Status

    rs = roll_state(G.random_corner("dw_pushrod", 0).model, phi)
    assert isinstance(rs.status, Status) and rs.status is not Status.OK
    assert rs.krc is None
    assert all(isinstance(p, str) for p in rs.placards)
    assert math.isnan(rs.camber_left_deg) and math.isnan(rs.roll_steer)


def test_3_checker_reports_an_unsolvable_roll_as_not_applicable(monkeypatch):
    from suspkin.diagnostics import checks
    from suspkin.diagnostics.context import CornerContext
    from suspkin.diagnostics.thresholds import load_thresholds
    from suspkin.outputs import axle
    from suspkin.status import Status

    monkeypatch.setattr(axle, "roll_state", lambda model, phi, *a, **k: axle._failed_roll(phi, 0.0,
                                                                                          Status.TRAVEL_LIMIT))
    ctx = CornerContext(G.random_corner("dw_pushrod", 0).hp, load_thresholds("fs"))
    with pytest.raises(checks.NotApplicable, match="TRAVEL_LIMIT"):
        checks.chk_camber_recovery(ctx)


# ------------------------------------------------------------------------------------------------ #4 vehicle motion
@pytest.mark.parametrize("field", ["heave_mm", "roll_deg", "pitch_deg", "rack_mm"])
@pytest.mark.parametrize("value", [math.inf, -math.inf, math.nan])
def test_4_non_finite_body_motion_returns_input_out_of_range(field, value):
    """solve_motion multiplied an infinite motion by 0 (invalid operation) inside the continuation path: with the
    s12 test setting numpy.seterr(all='raise') it raised FloatingPointError instead of returning the status."""
    import copy

    from suspkin.model import load_hardpoints_dict
    from suspkin.status import Status
    from suspkin.vehicle import VehicleMotion, build_vehicle, pose_channels, solve_motion

    fd = copy.deepcopy(G.random_corner("dw_pushrod", 0).doc)
    rd = copy.deepcopy(G.random_corner("dw_pushrod_rear", 0).doc)
    fd["corners"][0]["symmetric_partner"], rd["corners"][0]["symmetric_partner"] = "FR", "RR"
    vm = build_vehicle(load_hardpoints_dict(fd), load_hardpoints_dict(rd))
    vp = solve_motion(vm, VehicleMotion(**{field: value}))
    assert vp.status is Status.INPUT_OUT_OF_RANGE and not vp.ok
    assert pose_channels(vp) == {}
