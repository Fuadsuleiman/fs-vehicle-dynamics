"""Lumped tyre thermal model (suspkin.tyre.thermal): analytical steady state, the exact update, grip curve, run."""
import math

import numpy as np
import pytest

from suspkin.tyre.thermal import TyreThermal


def test_constant_slip_power_reaches_the_analytical_steady_temperature():
    th = TyreThermal(n=2)
    P, V = np.array([800.0, 2000.0]), np.array([10.0, 20.0])
    Tss = 25.0 + 0.6 * P / (4.0 + 1.2 * V)
    tau = 3000.0 / (4.0 + 1.2 * V)
    for _ in range(int(40 * tau.max())):
        th.advance(P, V, 1.0)
    assert th.T == pytest.approx(Tss, abs=1e-9)
    th = TyreThermal(n=1)
    for _ in range(5000):
        th.advance(P[:1], V[:1], 1e-3)
    assert float(th.T[0]) == pytest.approx(Tss[0] + (25.0 - Tss[0]) * math.exp(-5.0 / tau[0]), abs=1e-10)


def test_grip_curve_and_slip_power():
    th = TyreThermal()
    assert th.grip(np.array([80.0, 25.0, 300.0])) == pytest.approx([1.0, 0.9 - 5 / 30 * 0.1 + 0.0, 0.75], abs=0.02)
    assert TyreThermal.slip_power(np.array([1000.0]), np.array([1500.0]), np.array([0.05]), np.array([0.1]),
                                  np.array([15.0]))[0] == pytest.approx(1000 * 0.05 * 15 + 1500 * math.tan(0.1) * 15)
    with pytest.raises(ValueError):
        TyreThermal(grip_curve=[[10, 1.0], [5, 0.9]])
    assert TyreThermal.from_setup({"enabled": False}) is None


def test_a_run_with_the_thermal_model_logs_rising_temperatures_and_off_has_none():
    from suspkin.dynamics import tracks
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.simulate import simulate
    from suspkin.dynamics.validation import BASELINE
    s = load_setup(BASELINE)
    assert s.sources["tyre.thermal.heat_capacity_J_per_K"] == "unused"
    s = s.with_values({"tyre.thermal.enabled": True, "tyre.thermal.initial_C": 25.0})
    assert s.sources["tyre.thermal.heat_capacity_J_per_K"] == "assumed"
    car = build_car(s)
    tr = tracks.straight(400, width_m=400, speed=15.0)
    drv = OpenLoop(car, rack=lambda t: -4.0 if t > 0.3 else 0.0, v_target=15.0)
    r = simulate(car, tr, drv, t_max=3.0, stop_on=())
    T = r.channels["tyre_temp_FL"]
    assert T[0] == pytest.approx(25.0, abs=0.1) and T[-1] > T[0] + 0.05
    assert r.units["tyre_temp_FL"] == "°C" and "tyre_grip_scale_RR" in r.channels
    assert car.params.thermal.T[0] == pytest.approx(25.0)      # the car's own state is untouched (fresh per run)
    r0 = simulate(build_car(load_setup(BASELINE)), tr, OpenLoop(car, rack=lambda t: 0.0, v_target=15.0), t_max=0.5,
                  stop_on=())
    assert "tyre_temp_FL" not in r0.channels
