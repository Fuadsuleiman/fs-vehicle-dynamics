"""Electric powertrain (suspkin.dynamics.powertrain): motor envelope and derating, efficiency map, battery sag and
limits, regen blending, traction control, torque vectoring, the setup keys and the run channels."""
import math

import numpy as np
import pytest

from suspkin.dynamics import tracks
from suspkin.dynamics.build import build_car, load_car
from suspkin.dynamics.model import Inputs, Model, initial_state, static_equilibrium
from suspkin.dynamics.powertrain import EVPowertrain, EfficiencyMap, loss_table
from suspkin.dynamics.setup import SetupError, load_setup
from suspkin.dynamics.simulate import simulate
from suspkin.dynamics.validation import BASELINE


@pytest.fixture(scope="module")
def setup():
    return load_setup(BASELINE)


@pytest.fixture(scope="module")
def car():
    return load_car(BASELINE)


def pt_of(s, **ch):
    return EVPowertrain(s.with_values(ch) if ch else s)


def test_defaults_are_marked_assumed(setup):
    for k in ("powertrain.battery.capacity_Ah", "powertrain.motor.continuous_torque_Nm",
              "powertrain.torque_vectoring.gain_Nm_s_per_rad", "powertrain.regen.front_share"):
        assert setup.sources[k] == "assumed"


def test_motor_envelope_torque_then_power_then_speed(setup):
    pt = pt_of(setup)
    R = 0.23
    low = pt.wheel_limit(np.full(4, 5.0 / R))
    assert np.allclose(low, 21.0 * 13.0 * 0.97)                        # peak torque at low speed
    v = 32.0
    om = np.full(4, v / R)
    wm = 13.0 * v / R
    P = 35e3 * min(pt.V / 540.0, 1.0)
    assert np.allclose(pt.wheel_limit(om), P / wm * 13.0 * 0.97)        # power region, voltage scaled
    assert np.all(pt.wheel_limit(np.full(4, 20001 / 60 * 2 * math.pi / 13.0)) == 0.0)


def test_thermal_derating_to_the_continuous_envelope(setup):
    pt = pt_of(setup)
    om = np.full(4, 3.0 / 0.23)
    pt.temp_m[:] = 135.0                                                 # half way 120 -> 150 °C
    pt._der = pt.derate()
    assert np.allclose(pt.wheel_limit(om), (10.0 + 0.5 * 11.0) * 13.0 * 0.97)
    pt.temp_i[:] = 90.0                                                  # inverter past its end: continuous
    pt._der = pt.derate()
    assert np.allclose(pt.wheel_limit(om), 10.0 * 13.0 * 0.97)


def test_efficiency_map_from_the_loss_model_and_tables():
    T, n, eta = loss_table(21.0, 20000.0, 1.5, 360.0, 30.0)
    m = EfficiencyMap(T, n, eta)
    P = 10.0 * 10000 / 60 * 2 * math.pi
    L = 1.5 * 100 + 360.0 * 0.5 ** 1.5 + 30.0
    assert abs(float(m(np.array([10.0]), np.array([10000.0]))[0]) - P / (P + L)) < 2e-3
    assert 0.9 < float(eta.max()) < 0.98
    tab = EfficiencyMap([0, 10, 20], [0, 1000], [[0.5, 0.6], [0.7, 0.8], [0.9, 1.0]])
    assert float(tab(np.array([10.0]), np.array([1000.0]))[0]) == pytest.approx(0.8)
    assert float(tab(np.array([5.0]), np.array([500.0]))[0]) == pytest.approx(0.65)
    with pytest.raises(ValueError):
        EfficiencyMap([0, 10], [0, 1000], [[0.5, 0.6]])


def test_battery_sag_current_and_limits(setup):
    b = pt_of(setup).battery
    E = b.ocv()
    assert E == pytest.approx(140 * np.interp(0.95, b.soc_pts, b.cell_v))
    I = b.current(80e3)
    assert (E - I * b.R) * I == pytest.approx(80e3, rel=1e-9)           # terminal power
    assert I > 80e3 / E                                                  # sag: more current than at OCV
    Pmax = b.max_discharge_power()
    assert Pmax == pytest.approx(200.0 * (E - 200.0 * b.R))              # the 200 A limit binds
    Pch = b.max_charge_power()
    I_ch = min(60.0, (140 * 4.2 - E) / b.R)                             # nearly full: the maximum cell voltage
    assert I_ch < 60.0 and Pch == pytest.approx(I_ch * (E + I_ch * b.R))
    b.soc = 0.5
    assert b.max_charge_power() == pytest.approx(60.0 * (b.ocv() + 60.0 * b.R))
    b.soc = 1.0
    assert b.max_charge_power() == pytest.approx(0.0, abs=1e-6)         # full: the maximum cell voltage


def test_power_limit_is_the_rule_or_the_battery(setup):
    pt = pt_of(setup)
    assert pt.total_power == pytest.approx(80e3)
    pt2 = pt_of(setup, **{"powertrain.battery.max_discharge_A": 50.0})
    assert pt2.total_power < 30e3
    om = np.full(4, 25.0 / 0.23)
    T = pt2.torques(1.0, om, np.full(4, 700.0), np.zeros(4), 5e-3)
    assert pt2.dc_power(T, om)[0] <= pt2.total_power * 1.0001


def test_regen_keeps_each_axle_demand_and_the_charge_limit(setup):
    pt = pt_of(setup)
    om = np.full(4, 20.0 / 0.23)
    brake = np.array([300.0, 300.0, 150.0, 150.0])
    drive, fric = pt.regen(brake, om, 5e-3)
    assert np.all(drive <= 0) and np.all(fric >= -1e-9)
    assert np.allclose(-drive + fric, brake)                             # the brake balance is kept
    P, _ = pt.dc_power(drive, om)
    assert -P <= pt.battery.max_charge_power() * 1.0001                  # the charge limit binds here
    slow = pt.regen(brake, np.full(4, 1.0 / 0.23), 5e-3)
    assert np.allclose(slow[0], 0.0) and np.allclose(slow[1], brake)     # faded out near standstill
    off = pt_of(setup, **{"powertrain.regen.enabled": False}).regen(brake, om, 5e-3)
    assert np.allclose(off[0], 0.0)


def test_regen_front_share_moves_regen_between_axles(setup):
    setup = setup.with_values({"powertrain.battery.soc_start": 0.5})
    om = np.full(4, 20.0 / 0.23)
    brake = np.array([300.0, 300.0, 300.0, 300.0])
    f = pt_of(setup, **{"powertrain.regen.front_share": 1.0}).regen(brake, om, 5e-3)[0]
    r = pt_of(setup, **{"powertrain.regen.front_share": 0.0}).regen(brake, om, 5e-3)[0]
    assert -f[:2].sum() > -f[2:].sum() and -r[2:].sum() > -r[:2].sum()


def test_traction_control_pi_cuts_a_spinning_wheel_and_recovers(setup):
    pt = pt_of(setup)
    pt.fx_peak_table = None
    om = np.full(4, 5.0 / 0.23)
    fz = np.full(4, 700.0)
    slip = np.array([0.0, 0.0, 0.13, 0.0])
    T0 = pt.torques(1.0, om, fz, np.zeros(4), 5e-3)
    T1 = pt.torques(1.0, om, fz, slip, 5e-3)
    assert T1[2] < T0[2] - 80 and T1[0] == pytest.approx(T0[0])
    for _ in range(40):
        T2 = pt.torques(1.0, om, fz, slip, 5e-3)
    assert T2[2] < T1[2]                                                  # the integral keeps cutting
    for _ in range(200):
        T3 = pt.torques(1.0, om, fz, np.zeros(4), 5e-3)
    assert T3[2] == pytest.approx(T0[2])                                 # recovered
    off = pt_of(setup, **{"powertrain.traction_control.enabled": False})
    assert off.torques(1.0, om, fz, slip, 5e-3)[2] == pytest.approx(T0[2])


class _St:
    def __init__(self, r, V, rack):
        self.w = np.array([0.0, 0.0, r])
        self.V = np.array([V, 0.0, 0.0])
        self.rack = rack


def test_torque_vectoring_sign_sum_and_switch(setup):
    pt = pt_of(setup, **{"powertrain.torque_vectoring.enabled": True})
    pt.steer_table = (np.array([-25.0, 25.0]), np.array([-0.4, 0.4]))
    om = np.full(4, 15.0 / 0.23)
    fz = np.full(4, 700.0)
    pt.observe(_St(0.2, 15.0, 5.0), None)                               # left turn, yaw rate below the reference
    T = pt.torques(0.3, om, fz, np.zeros(4), 5e-3)
    assert pt.r_ref == pytest.approx(15.0 * 0.08 / pt.L) and pt.tv_M > 0
    assert T[1] > T[0] and T[3] > T[2]                                   # the outer (right) wheels drive harder
    off = pt_of(setup)
    off.steer_table = pt.steer_table
    off.observe(_St(0.2, 15.0, 5.0), None)
    T0 = off.torques(0.3, om, fz, np.zeros(4), 5e-3)
    assert T.sum() == pytest.approx(T0.sum(), rel=1e-9)                 # the total drive is unchanged
    assert pt.tv_M == pytest.approx((T[1] - T[0]) * pt.tracks[0] / pt._R_loaded / 2
                                    + (T[3] - T[2]) * pt.tracks[1] / pt._R_loaded / 2, rel=1e-9)
    pt.observe(_St(1.0, 15.0, 5.0), None)                               # beyond the reference: the other way
    T = pt.torques(0.3, om, fz, np.zeros(4), 5e-3)
    assert pt.tv_M < 0 and T[0] > T[1]


def test_setup_validation_of_the_powertrain_keys(setup):
    with pytest.raises(SetupError, match="torque vectoring needs a motor per wheel"):
        setup.with_values({"powertrain.layout": "rear_diff", "powertrain.torque_vectoring.enabled": True})
    with pytest.raises(SetupError, match="soc_start"):
        setup.with_values({"powertrain.battery.soc_start": 1.5})
    with pytest.raises(SetupError, match="motor_location"):
        setup.with_values({"powertrain.motor_location": "wing"})
    with pytest.raises(SetupError, match="continuous_torque"):
        setup.with_values({"powertrain.motor.continuous_torque_Nm": 30.0})
    with pytest.raises(SetupError, match="efficiency_map"):
        setup.with_values({"powertrain.motor.efficiency_map": {"torque_Nm": [0, 1]}})
    s = setup.with_values({"powertrain.motor.efficiency_map": "constant", "powertrain.motor.efficiency": 0.9})
    assert float(EVPowertrain(s).map(np.array([5.0]), np.array([3000.0]))[0]) == pytest.approx(0.9)


@pytest.mark.parametrize("layout,motors", [("hub4", 4), ("rear_hub2", 2), ("rear_diff", 1), ("front_diff", 1)])
def test_layouts_one_two_four_motors(setup, layout, motors):
    pt = pt_of(setup, **{"powertrain.layout": layout})
    assert pt.n_motors == motors
    lim = pt.wheel_limit(np.full(4, 10.0))
    assert np.count_nonzero(lim) == {4: 4, 2: 2, 1: 2}[motors]
    assert len(pt.motor_labels()) == motors


def test_inboard_motors_react_on_the_body(setup):
    s = setup.with_values({"powertrain.motor_location": "inboard"})
    car = build_car(s)
    hub = load_car(BASELINE)
    assert not car.params.powertrain.outboard and hub.params.powertrain.outboard
    assert np.all(car.params.J_r == 0.0)
    # the rotor's reflected inertia is in the spin equation only (no gyroscopic momentum on the upright)
    assert np.allclose(car.params.J_w, hub.params.J_w)
    assert np.allclose(car.params.J_body, hub.params.J_r * 13.0 ** 2)
    m = Model(car.params)
    st = static_equilibrium(m, initial_state(m, 10.0), solve_preload=False)
    ev_in = m.evaluate(st, Inputs(drive=np.full(4, 100.0)))
    ev_0 = m.evaluate(st, Inputs())
    assert np.allclose(ev_in["Q"][6:10], ev_0["Q"][6:10])               # no reaction on the uprights
    mh = Model(hub.params)
    sth = static_equilibrium(mh, initial_state(mh, 10.0), solve_preload=False)
    assert not np.allclose(mh.evaluate(sth, Inputs(drive=np.full(4, 100.0)))["Q"][6:10],
                           mh.evaluate(sth, Inputs())["Q"][6:10])


def test_run_logs_powertrain_channels_and_energy(car):
    r = simulate(car, tracks.acceleration(), t_max=2.0)
    c = r.channels
    for k in ("battery_voltage", "battery_current", "soc", "energy", "battery_power", "tv_yaw_moment",
              "motor_torque_FL", "motor_speed_RR", "motor_power_RL", "motor_temp_FR", "inverter_temp_FL",
              "tc_cut_RL", "derate_FL"):
        assert k in c and len(c[k]) == len(c["time"]), k
        assert k in r.units
    assert c["soc"][-1] < c["soc"][0]
    assert np.max(c["battery_power"]) <= 80.0 * 1.001
    assert np.min(c["battery_voltage"]) < c["battery_voltage"][0]       # sag under load
    s = r.summary
    assert s["energy_kWh"] > 0 and s["soc_end_pct"] < s["soc_start_pct"]
    assert s["energy_chemical_kWh"] == pytest.approx(s["energy_kWh"] + s["losses_kWh"]["battery_loss"], rel=1e-9)
    assert r.units["motor_speed_FL"] == "rpm"


def test_labels_of_the_new_keys():
    from suspkin.dynamics.labels import change_text
    assert change_text("powertrain.torque_vectoring.enabled", True) == "Torque vectoring on"
    assert change_text("powertrain.battery.capacity_Ah", 14.0) == "Pack capacity 14 Ah"


def test_envelope_for_the_app(setup):
    from suspkin.dynamics.powertrain import envelope
    e = envelope(setup)
    assert e["motors"] == 4 and len(e["speed_kmh"]) == len(e["peak_N"])
    assert all(c <= p + 1e-9 for c, p in zip(e["continuous_N"], e["peak_N"]))
    assert 5.0 < e["pack_energy_kWh"] < 9.0
    assert e["power_limit_kW"] == pytest.approx(80.0)
