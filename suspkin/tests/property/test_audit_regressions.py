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


# ------------------------------------------------------------------------------------------------ #5, #6 axle files
def test_5_symmetric_axle_file_in_a_cad_frame_mirrors_about_the_centre_plane():
    """A symmetric twist-beam file written in a +Z forward / +Y up frame: the loader mirrored the file's own second
    coordinate (CAD Y is up there), so the right half came out 1.5 m away and the axle did not solve."""
    from suspkin.topology.axle import axle_from_dict, build_axle, solve_axle

    doc = G.random_axle_doc("twist_beam", 0)
    a = axle_from_dict(doc)
    for fwd, up, off in (("+Z", "+Y", (0.0, 0.0, 0.0)), ("+X", "+Z", (0.0, 120.0, 0.0))):
        b = axle_from_dict(G.axle_to_source_frame(doc, fwd, up, "mm", np.array(off)))
        for k in ("WC_R", "SP_R", "B_R"):
            assert np.allclose(b.points[k], a.points[k], atol=1e-9), (fwd, k)
        assert solve_axle(build_axle(b), heave_mm=10.0).ok


def test_6_watts_pivot_axis_and_drag_link_axis_are_in_the_file_frame():
    """The Watt's crank pivot axis (and the steered axle's drag-link slide axis) were used as typed, as if the file
    were ISO 8855, while the points were rotated: in a +Z forward / +Y up file the crank axis came out lateral
    and the build failed as degenerate."""
    from suspkin.topology.axle import axle_from_dict, axle_outputs, build_axle, solve_axle

    doc = G.random_axle_doc("solid_watts", 0)
    ma = build_axle(axle_from_dict(doc))
    mb = build_axle(axle_from_dict(G.axle_to_source_frame(doc, "+Z", "+Y", "in", np.array([1.0, 2.0, 3.0]))))
    a, b = axle_outputs(solve_axle(ma, heave_mm=10.0, roll_deg=1.0)), axle_outputs(solve_axle(mb, heave_mm=10.0,
                                                                                               roll_deg=1.0))
    assert all(np.isclose(a[k], b[k], rtol=1e-7, atol=1e-7, equal_nan=True) for k in a)
    # the drag-link axis of a steered beam axle (tests/unit/test_parity3_gaps.py geometry, lateral slider)
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "unit"))
    from test_parity3_gaps import _steered
    s = _steered()
    sa = build_axle(axle_from_dict(s))
    sb = build_axle(axle_from_dict(G.axle_to_source_frame(s, "+Z", "+Y", "mm", np.zeros(3))))
    pa, pb = solve_axle(sa, steer_mm=8.0), solve_axle(sb, steer_mm=8.0)
    assert pa.ok and pb.ok
    oa, ob = axle_outputs(pa), axle_outputs(pb)
    assert oa["steer_deg_L"] == pytest.approx(ob["steer_deg_L"], abs=1e-9)
    assert oa["steer_deg_R"] == pytest.approx(ob["steer_deg_R"], abs=1e-9)


# ------------------------------------------------------------------------------------------------ #7 bicycle reference
def test_7_bicycle_roll_steer_uses_each_axles_suspension_roll(monkeypatch):
    """analytic.bicycle_understeer multiplied the roll steer per *suspension* roll (axle_data moves the wheels
    ∓(T/2)φ relative to the body) by the *body* roll gradient, which includes the tyre deflection, and used one roll
    for both axles. On a random pullrod-front car with 0.5 deg/deg of front roll steer the reference was 21 % off the
    simulated steady state (0.73 against 0.60 deg/g); with each axle's suspension roll it is within 4 %."""
    import math
    from types import SimpleNamespace

    from suspkin.dynamics import analytic

    G0 = analytic.G
    fake = {"front": SimpleNamespace(static_load=1300.0, steer_per_roll=-0.5),
            "rear": SimpleNamespace(static_load=1450.0, steer_per_roll=0.25)}
    roll = {"roll_gradient_deg_per_g": 1.4, "roll_gradient_susp_front_deg_per_g": 1.25,
            "roll_gradient_susp_rear_deg_per_g": 0.75}
    monkeypatch.setattr(analytic, "axle_data", lambda car: fake)
    monkeypatch.setattr(analytic, "roll_response", lambda car: roll)
    out = analytic.bicycle_understeer(None, (40000.0, 40000.0))
    assert out["K_roll_steer_deg_per_g"] == pytest.approx(0.25 * 0.75 + 0.5 * 1.25, rel=1e-12)
    k_tyre = math.degrees((1300.0 / 40000.0 - 1450.0 / 40000.0))
    assert out["K_tyre_deg_per_g"] == pytest.approx(k_tyre, rel=1e-12)
    assert G0 > 9.0


# ------------------------------------------------------------------------------------------------ #8 setup ranges
@pytest.mark.parametrize("key,value", [
    ("mass.unsprung_kg", [math.nan, 14.0]), ("mass.unsprung_kg", [-5.0, 14.0]), ("mass.unsprung_kg", [14.0]),
    ("mass.wheel_inertia_kgm2", [-0.1, 0.1]), ("mass.wheel_inertia_kgm2", [0.15, math.inf]),
    ("mass.cg_y_mm", math.nan), ("mass.gyration_roll_of_track", -0.25), ("mass.inertia", {"Ixx_kgm2": -3.0}),
    ("dampers.front.bump", [[0.0, 0.0], [0.1, math.nan]]), ("dampers.rear.rebound", [[0.0, 0.0], [0.1, -50.0]]),
    ("stops.front.bump_rate_N_per_mm", -150.0), ("stops.rear.bump_gap_mm", math.nan),
    ("stops.front.progression_mm", 0.0)])
def test_8_setup_refuses_non_physical_masses_dampers_and_stops(key, value):
    """These keys were not range-checked: a NaN or negative value reached the run as a numerical_failure, a raw
    RuntimeError from the static-equilibrium solve, or a run that completed with a bump stop pulling the wrong way."""
    from suspkin.dynamics.setup import SetupError, load_setup
    from suspkin.dynamics.validation import BASELINE

    with pytest.raises(SetupError, match=key.split(".")[0]):
        load_setup(BASELINE).with_values({key: value})


def test_8_the_baseline_and_its_linear_variant_still_validate():
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.validation import BASELINE, LINEAR_CASE

    load_setup(BASELINE).with_values(LINEAR_CASE)
