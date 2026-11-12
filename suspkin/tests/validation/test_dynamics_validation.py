"""Verification of the full-vehicle dynamics against analytical references (docs/dynamics_validation.md). Each case
returns the simulated and the analytical number with its tolerance (suspkin.dynamics.validation)."""
import pytest

from suspkin.dynamics import validation as V


def _assert(rows):
    bad = [r for r in rows if not r["pass"]]
    assert not bad, "\n".join(f"{r['name']}: sim {r['sim']} vs {r['analytic']} (tol {r['tolerance']})" for r in bad)


def test_understeer_gradient_against_the_bicycle_model():
    _assert(V.understeer_case())


def test_roll_gradient_and_lltd_with_and_without_a_front_arb():
    rows = V.roll_lltd_case()
    _assert(rows)
    shift = rows[-1]
    assert shift["sim"] > 0.03          # the ARB moves the load transfer forward


def test_heave_pitch_and_wheel_hop_frequencies():
    _assert(V.frequency_case())


def test_energy_and_momentum_without_damping_or_tyre_slip():
    _assert(V.energy_case())


def test_gyroscopic_roll_moment_of_the_spinning_wheels():
    _assert(V.gyro_case())


def test_step_steer_response_and_timestep_convergence():
    _assert(V.step_steer_case())


def test_fs_event_times_are_plausible():
    _assert(V.event_times_case())


def test_effective_anti_dive_matches_the_engine():
    _assert(V.anti_case())


def test_driver_hits_no_cones():
    _assert(V.driver_case())


def test_front_arb_gives_more_understeer_in_the_run_kpis():
    _assert(V.kpi_sign_case())


def test_link_loads_over_a_skidpad_run_match_the_quasi_static_solver_and_close():
    _assert(V.CASES["link_loads"]())


def test_rainflow_counting_matches_the_astm_e1049_example():
    _assert(V.CASES["rainflow"]())


def test_mf61_reduces_to_mf52_and_follows_the_pressure_equations():
    _assert(V.CASES["mf61_reduction"]())
    _assert(V.CASES["mf61_pressure"]())
    _assert(V.CASES["mf61_combined"]())


def test_tyre_thermal_reaches_the_analytical_steady_temperature():
    _assert(V.CASES["tyre_thermal"]())
