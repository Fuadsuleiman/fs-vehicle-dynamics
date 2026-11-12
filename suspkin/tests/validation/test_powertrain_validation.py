"""Verification of the electric powertrain and the racing line (docs/dynamics_validation.md §11-16): each case returns
the simulated and the reference number with its tolerance (suspkin.dynamics.validation_pt)."""
from suspkin.dynamics import validation_pt as V


def _assert(rows):
    bad = [r for r in rows if not r["pass"]]
    assert not bad, "\n".join(f"{r['name']}: sim {r['sim']} vs {r['analytic']} (tol {r['tolerance']})" for r in bad)


def test_straight_line_acceleration_against_the_envelope_integration():
    _assert(V.ev_accel_case())


def test_energy_balance_of_acceleration_and_regenerative_braking():
    _assert(V.ev_energy_case())


def test_torque_vectoring_moves_the_yaw_balance_and_the_understeer_gradient():
    rows = V.ev_tv_case()
    _assert(rows)
    k = [r["sim"] for r in rows if r["name"].startswith("understeer gradient")]
    assert k[0] > k[1] > k[2] > 0                      # less understeer with more gain, toward the neutral reference


def test_racing_line_on_a_ring_is_the_outer_circle_at_sqrt_ay_r():
    _assert(V.line_circle_case())


def test_racing_line_beats_the_centreline_through_a_wide_corner():
    _assert(V.line_corner_case())


def test_simulated_lap_on_the_optimised_line_against_the_qss_prediction():
    _assert(V.line_lap_case())
