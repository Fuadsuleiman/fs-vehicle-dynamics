"""Verification of the vehicle-model extensions against analytical references (docs/dynamics_validation.md cases 22
to 27; suspkin.dynamics.validation_vehicle): compliance against the engine's compliance study, chassis twist against two
springs in series, steering torque against scrub and trail by hand, the 4-post rig against the 2-DOF quarter car,
the random road against its ISO 8608 class, and the constant aero map against the constant coefficients."""
from suspkin.dynamics import validation_vehicle as V


def _assert(rows):
    bad = [r for r in rows if not r["pass"]]
    assert not bad, "\n".join(f"{r['name']}: sim {r['sim']} vs {r['analytic']} (tol {r['tolerance']})" for r in bad)


def test_compliance_steer_and_camber_match_the_engine_study():
    _assert(V.compliance_case())


def test_chassis_twist_load_transfer_matches_springs_in_series():
    rows = V.twist_case()
    _assert(rows)
    shift = [r for r in rows if r["name"].startswith("LLTD shift")]
    assert all(r["sim"] < -0.01 for r in shift)        # a soft chassis moves the load transfer to the rear


def test_steering_torque_matches_the_hand_calculation():
    _assert(V.steering_case())


def test_four_post_rig_matches_the_quarter_car():
    _assert(V.quarter_car_case())


def test_random_road_psd_matches_its_iso_class():
    _assert(V.road_psd_case())


def test_constant_aero_map_is_the_constant_model_exactly():
    _assert(V.aero_case())


def test_cases_are_registered_with_the_validate_command():
    from suspkin.dynamics.validation import all_cases
    assert {"compliance", "chassis_twist", "steering_torque", "quarter_car", "road_psd", "aero_map"} <= set(all_cases())
