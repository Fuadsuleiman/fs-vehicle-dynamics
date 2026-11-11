"""Full-vehicle dynamics: setup resolution, corner maps against the engine, tracks and timing, events, runs and
comparisons. The physics verification is in tests/validation/test_dynamics_validation.py."""
import math

import numpy as np
import pytest

from suspkin.dynamics import tracks
from suspkin.dynamics.build import build_car, load_car
from suspkin.dynamics.driver import OpenLoop
from suspkin.dynamics.elements import DamperTable, Powertrain, Stops
from suspkin.dynamics.model import Inputs, R_from_euler, euler_from_R
from suspkin.dynamics.setup import SetupError, load_setup, setup_from_dict
from suspkin.dynamics.simulate import simulate
from suspkin.dynamics.validation import BASELINE


@pytest.fixture(scope="module")
def car():
    return load_car(BASELINE)


# ------------------------------------------------------------------ setup

def test_values_come_from_the_setup_the_car_file_or_are_assumed():
    s = load_setup(BASELINE)
    assert s.sources["mass.total_kg"] == "car file" and s.get("mass.total_kg") == 280.0
    assert s.sources["springs.front.rate_N_per_mm"] == "car file"
    assert s.sources["aero.ClA_m2"] == "setup"
    assert "aero.air_density_kg_m3" in s.assumed
    assert "mass.total_kg" not in s.assumed


def test_with_values_and_validation():
    s = load_setup(BASELINE)
    s2 = s.with_values({"arb.front.at_bar_Nm_per_deg": 300, "springs.rear.rate_N_per_mm": 35})
    assert s2.get("arb.front.at_bar_Nm_per_deg") == 300 and s2.sources["springs.rear.rate_N_per_mm"] == "setup"
    with pytest.raises(SetupError, match="front_weight_fraction"):
        s.with_values({"mass.front_weight_fraction": 1.5})
    with pytest.raises(SetupError, match="layout"):
        s.with_values({"powertrain.layout": "jet"})
    with pytest.raises(SetupError, match="unknown sections"):
        setup_from_dict({**s.raw, "rocket": {}}, s.base_dir)
    with pytest.raises(SetupError, match="velocities"):
        s.with_values({"dampers.front.bump": [[0.1, 10.0], [0.0, 0.0]]})


def test_arb_stiffness_needs_a_geometry_or_a_ratio(car):
    s = load_setup(BASELINE).with_values({"arb.rear.geometry": None, "arb.rear.at_bar_Nm_per_deg": 100})
    with pytest.raises(SetupError, match="geometry"):
        build_car(s)
    c = build_car(s.with_values({"arb.rear.rate_deg_per_mm": 0.06}))
    # K_φ = K_bar (R_A T)² with R_A = 0.06 deg/mm, T = 1.2 m
    ra = math.radians(0.06) * 1e3
    assert c.info["k_phi_arb_Nm_per_deg"][1] == pytest.approx(100 * (ra * 1.2) ** 2, rel=1e-3)


def test_ride_height_mode_puts_the_static_pose_at_design(car):
    assert np.allclose(car.static.s, 0.0, atol=1e-6)
    p = car.params
    from suspkin.dynamics.model import Model
    ev = Model(p).evaluate(car.static, Inputs(), horizontal=False)
    assert ev["Fz"].sum() == pytest.approx(p.M_total * 9.80665, rel=1e-6)
    assert (ev["Fz"][0] + ev["Fz"][1]) / ev["Fz"].sum() == pytest.approx(0.47, abs=1e-3)


# ------------------------------------------------------------------ maps vs the engine

def test_maps_reproduce_the_engine_corner(car):
    from suspkin.sweeps import sweep
    t = sweep(str(car.setup.front_file), bump=(-20.0, 20.0, 10.0), steer=(-10.0, 10.0, 10.0))
    for i in range(len(t)):
        z, r = t["bump_mm"][i], t["rack_mm"][i]
        e = car.maps.evaluate(np.array([z, 0, 0, 0]) * 1e-3, r)
        assert e["camber"][0] == pytest.approx(math.radians(t["camber_deg"][i]), abs=2e-5)
        assert e["toe"][0] == pytest.approx(math.radians(t["toe_deg"][i]), abs=2e-5)
        assert e["L"][0] * 1e3 == pytest.approx(t["damper_length_mm"][i], abs=1e-3)
        assert -e["L_s"][0] == pytest.approx(t["motion_ratio"][i], abs=1e-4)
        assert e["W"][0, 1] * 1e3 == pytest.approx(t["wc_y_mm"][i], abs=1e-3)


def test_maps_interpolate_smoothly_between_grid_points(car):
    s = np.linspace(-0.03, 0.03, 241)
    W = np.array([car.maps.evaluate(np.array([x, x, x, x]), 3.3)["W"][0] for x in s])
    Ws = np.array([car.maps.evaluate(np.array([x, x, x, x]), 3.3)["W_s"][0] for x in s])
    # the interpolated derivative channel matches the derivative of the interpolated position
    assert np.max(np.abs(np.gradient(W[:, 1], s) - Ws[:, 1])[2:-2]) < 2e-3


def test_right_corner_is_the_mirror_at_negative_rack(car):
    e = car.maps.evaluate(np.full(4, 0.01), 5.0)
    e2 = car.maps.evaluate(np.full(4, 0.01), -5.0)
    assert e["W"][1, 1] == pytest.approx(-e2["W"][0, 1], abs=1e-9)
    assert e["toe"][1] == pytest.approx(e2["toe"][0], abs=1e-12)
    assert e["a"][1, 1] == pytest.approx(e2["a"][0, 1], abs=1e-12)        # both spin axes point left


# ------------------------------------------------------------------ elements

def test_damper_table_and_stops():
    d = DamperTable.from_tables([[0, 0], [0.05, 150], [0.3, 350]], [[0, 0], [0.05, 225], [0.3, 525]])
    assert d.force(np.array([0.025, -0.025, 0.6, -0.6])) == pytest.approx([75.0, -112.5, 590.0, -885.0])
    st = Stops(np.array([0.02]), np.array([150e3]), np.array([0.005]), np.array([0.025]), np.array([2e6]))
    fb, fd = st.force(np.array([0.025]))
    assert fb[0] == pytest.approx(150e3 * 0.005 * 2.0)
    fb, fd = st.force(np.array([-0.03]))
    assert fd[0] == pytest.approx(-2e6 * 0.005)


def test_powertrain_limits_and_power_cap():
    p = Powertrain("hub4", 21.0, 13.0, 35e3, 20000.0, 0.92, 80e3, tc_enabled=False)
    lim = p.wheel_limit(np.full(4, 10.0))
    assert lim == pytest.approx(np.full(4, 21 * 13 * 0.92))
    T = p.torques(1.0, np.full(4, 100.0), np.full(4, 700.0), np.zeros(4), 1e-3)
    assert float(np.sum(T * 100.0)) / 0.92 == pytest.approx(80e3, rel=1e-6)
    r = Powertrain("rear_diff", 60.0, 4.0, 80e3, 20000.0, 0.95, 80e3, tc_enabled=False)
    T = r.torques(1.0, np.full(4, 10.0), np.array([500.0, 500, 900, 700]), np.zeros(4), 1e-3)
    assert T[0] == T[1] == 0.0 and T[2] == pytest.approx(T[3])


def test_euler_round_trip():
    R = R_from_euler(0.1, -0.05, 2.0)
    assert euler_from_R(R) == pytest.approx((0.1, -0.05, 2.0))


# ------------------------------------------------------------------ tracks and timing

def test_skidpad_geometry_follows_the_rules():
    t = tracks.skidpad()
    R = t.info["radius_m"]
    assert R == pytest.approx(9.125)
    assert 2 * R + 2 * 1.5 == pytest.approx(21.25) and 2 * R - 2 * 1.5 == pytest.approx(15.25)
    # centres 18.25 m apart, both circles pass through the timing point (0, 0)
    c = np.array(t.info["centres_m"])
    assert np.linalg.norm(c[0] - c[1]) == pytest.approx(18.25)
    i = np.flatnonzero((t.s > t.timing["entry_m"] + 1) & (t.s < t.timing["entry_m"] + 2 * math.pi * R - 1))
    assert np.allclose(np.hypot(t.x[i] - c[0, 0], t.y[i] - c[0, 1]), R, atol=1e-6)
    assert np.all(t.kappa[i] < 0)                                    # right circle: clockwise
    j = np.flatnonzero((t.s > t.timing["gates_m"][2] + 1) & (t.s < t.timing["gates_m"][4] - 1))
    assert np.allclose(np.hypot(t.x[j] - c[1, 0], t.y[j] - c[1, 1]), R, atol=1e-6)
    assert t.timing["gates_m"][1] - t.timing["gates_m"][0] == pytest.approx(2 * math.pi * R, rel=1e-3)


def test_acceleration_track():
    t = tracks.acceleration()
    g = t.timing["gates_m"]
    assert g[1] - g[0] == pytest.approx(75.0)
    assert g[0] - t.start["s"] == pytest.approx(0.30)


def test_centreline_csv_and_closed_circuit(tmp_path):
    th = np.linspace(0, 2 * math.pi, 40, endpoint=False)
    rows = ["x,y,width"] + [f"{30 * math.cos(a):.4f},{20 * math.sin(a):.4f},4" for a in th]
    f = tmp_path / "oval.csv"
    f.write_text("\n".join(rows))
    t = tracks.from_csv(f)
    assert t.closed and t.timing["kind"] == "laps"
    assert 2 * math.pi * 20 < t.length < 2 * math.pi * 30
    assert np.allclose(t.hw_left, 2.0)
    s, lat, _ = t.project(30.5, 0.0)
    assert lat == pytest.approx(-0.5, abs=0.05)


def test_road_profiles():
    b = tracks.single_wheel_bump(30.0, 0.5, at_m=10.0)
    z, gx, _ = b.road(np.array([10.25, 10.25, 5.0]), np.array([0.6, -0.6, 0.6]))
    assert z == pytest.approx([0.03, 0.0, 0.0])
    s = tracks.sine_road(10.0, 4.0, "anti", start_m=0.0)
    z, _, _ = s.road(np.array([1.0, 1.0]), np.array([0.6, -0.6]))
    assert z[0] == pytest.approx(0.01) and z[1] == pytest.approx(-0.01)
    r = tracks.roughness(tracks.straight(100), "B")
    z, _, _ = r.road(np.linspace(0, 100, 2001), np.full(2001, 0.6))
    assert 0.001 < np.std(z) < 0.05


# ------------------------------------------------------------------ runs, events and comparison

def test_leaving_the_track_is_reported(car):
    t = tracks.from_points([[0, 0], [30, 0], [60, 0]], width_m=3.0, name="narrow straight")
    run = simulate(car, t, OpenLoop(car, rack=lambda tt: -8.0 if tt > 0.5 else 0.0, v_target=12.0), t_max=6.0)
    assert run.status == "off_track"
    assert any(e.kind == "off_track" for e in run.events)
    assert any(e.kind == "track_limit" for e in run.events)


def test_a_spin_is_reported(car):
    # all the braking on the rear axle in a turn: the rear locks and the car spins
    t = tracks.straight(300, width_m=300, speed=20.0)
    c2 = build_car(car.setup.with_values({"brakes.bias_front": 0.0}))

    def drv(st, ev, dt):
        return Inputs(-8.0 if st.t > 0.3 else 0.0, np.zeros(4), c2.params.brakes.torques(1.0 if st.t > 0.8 else 0.0))
    run = simulate(c2, t, drv, t_max=6.0)
    assert run.status == "spun" and run.events[-1].kind == "spin"


def test_bump_rig_runs_and_logs_every_channel(car, tmp_path):
    from suspkin.dynamics.runs import compare, list_runs, load_run, save_run
    from suspkin.dynamics.simulate import CHANNELS, PER_CORNER
    t = tracks.single_wheel_bump(30.0, 0.4, at_m=12.0, speed=12.0)
    run = simulate(car, t, OpenLoop(car, v_target=12.0), t_max=2.5)
    for k in CHANNELS:
        if k in PER_CORNER:
            assert all(f"{k}_{c}" in run.channels for c in ("FL", "FR", "RL", "RR"))
        else:
            assert k in run.channels
    # the left wheels see the bump: their damper travel exceeds the right ones'
    assert run.channels["damper_travel_FL"].max() > run.channels["damper_travel_FR"].max() + 5.0
    assert run.perf["realtime_factor"] > 0.5
    a = save_run(run, tmp_path, car.setup)
    s2 = car.setup.with_values({"springs.front.rate_N_per_mm": 35.0})
    car2 = build_car(s2)
    run2 = simulate(car2, t, OpenLoop(car2, v_target=12.0), t_max=2.5)
    b = save_run(run2, tmp_path, s2)
    assert {r["id"] for r in list_runs(tmp_path)} == {a, b}
    r1, doc = load_run(tmp_path, a)
    assert np.allclose(r1.channels["speed"], run.channels["speed"])
    cmp = compare(tmp_path, [a, b], channels=("damper_travel_FL",), x="time")
    keys = [d["key"] for d in cmp["setup_deltas"]]
    assert "springs.front.rate_N_per_mm" in keys
    assert len(cmp["channels"]["damper_travel_FL"]) == 2
