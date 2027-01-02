"""Vehicle-model extensions of the dynamics (suspkin.dynamics.ext): aero maps, road surfaces, the steering system,
elastokinematics (corner compliance, steering compliance, chassis twist), the 4-post rig, setup keys, labels, the CLI
and the server routes. The analytical verification is in tests/validation/test_dynamics_vehicle_validation.py."""
import math

import numpy as np
import pytest

from suspkin.dynamics import tracks
from suspkin.dynamics.aeromap import AeroMap, AeroMapError, Table2D, constant_map, parse_map
from suspkin.dynamics.build import build_car
from suspkin.dynamics.driver import OpenLoop
from suspkin.dynamics.model import Inputs, initial_state, static_equilibrium
from suspkin.dynamics.road import ISO_CLASSES, RoadError, attach, fit_class, iso8608_profile, make_feature, psd_welch
from suspkin.dynamics.setup import SetupError, load_setup
from suspkin.dynamics.simulate import simulate
from suspkin.dynamics.validation import BASELINE


@pytest.fixture(scope="module")
def setup():
    return load_setup(BASELINE)


@pytest.fixture(scope="module")
def rigid(setup):
    return build_car(setup)


@pytest.fixture(scope="module")
def compliant(setup):
    return build_car(setup.with_values({"compliance.enabled": True}))


# ------------------------------------------------------------------ aero maps

def test_table_is_exact_on_nodes_constant_and_linear_and_clamped():
    u, w = np.array([10.0, 30.0, 50.0]), np.array([20.0, 40.0, 60.0])
    U, W = np.meshgrid(u, w, indexing="ij")
    lin = 2.0 + 0.01 * U - 0.004 * W
    t = Table2D(u, w, np.stack((lin, np.full_like(lin, 1.2), lin ** 2), axis=2))
    for a, b in ((10, 20), (30, 40), (17.3, 51.2), (49.9, 20.1)):
        v = t(a, b)
        assert v[0] == pytest.approx(2.0 + 0.01 * a - 0.004 * b, abs=1e-12)     # linear: exact
        assert v[1] == 1.2                                                         # constant: exact
    assert t(30, 40)[2] == pytest.approx((2.0 + 0.3 - 0.16) ** 2)                  # nodes: exact
    assert t(-100, 500)[0] == pytest.approx(t(10, 60)[0])                          # clamped at the edges


def test_map_parsing_and_errors():
    m = constant_map(3.0, 1.2, 0.45)
    p = parse_map(m, 1.53)
    assert p["z"].shape == (3, 3, 3) and p["rh_design"] == (0.03, 0.04)
    bad = dict(m, ClA=[[1, 2]])
    with pytest.raises(AeroMapError, match="table"):
        parse_map(bad, 1.53)
    cop = {k: v for k, v in m.items() if k != "balance_front"}
    cop["cop_x_mm"] = [[765.0] * 3] * 3                                            # half the wheelbase
    assert parse_map(cop, 1.53)["z"][0, 0, 2] == pytest.approx(0.5)


def test_constant_aero_unchanged_and_map_reads_live_ride_height(setup, rigid):
    assert not isinstance(rigid.params.aero, AeroMap)                  # no map: the constant model, as before
    mp = constant_map(3.0, 1.2, 0.45)
    mp["ClA"] = [[3.0 + 0.05 * (u - 30) for _ in range(3)] for u in mp["front_ride_height_mm"]]
    car = build_car(setup.with_values({"aero.map": mp}))
    a = car.params.aero
    assert isinstance(a, AeroMap)
    Df, Dr, _ = a.forces(20.0, -0.010, 0.0)                            # 10 mm lower at the front
    q = 0.5 * a.rho * 400.0
    assert Df + Dr == pytest.approx(q * (3.0 - 0.5))
    assert car.info["aero"]["kind"] == "map"


# ------------------------------------------------------------------ road

def test_road_features_heights():
    t = attach(tracks.straight(200.0, width_m=10.0), [
        {"kind": "bump", "at_m": 30, "height_mm": 30, "length_m": 0.5, "side": "left"},
        {"kind": "kerb", "at_m": 60, "height_mm": 40, "length_m": 2.0, "from_l_m": 0.3, "to_l_m": 1.5},
        {"kind": "camber", "from_m": 100, "to_m": 150, "slope_pct": 2.0}])
    S = t.surface
    z, _, _ = S.surface_sl(np.array([30.25, 30.25, 61.0, 61.0, 120.0, 120.0]), np.array([0.6, -0.6, 0.6, -0.6, 1.0, -1.0]))
    assert z[0] == pytest.approx(0.030) and z[1] == 0.0                 # bump on the left only, peak mid-length
    assert z[2] == pytest.approx(0.040) and z[3] == 0.0                 # kerb across 0.3 to 1.5 m left
    assert z[4] == pytest.approx(0.02) and z[5] == pytest.approx(-0.02)  # 2 % cross slope, left up
    zz, gx, gy = t.road(np.array([20.125, 20.125]), np.array([0.6, -0.6]))  # world x = s − 10 on this straight
    assert gx[0] > 0 and gx[1] == 0.0                                   # rising flank of the bump
    g = S.grid()
    assert np.max(g["z_mm"]) == pytest.approx(60.0, abs=0.5)  # 2 % at 3 m left and len(g["x"]) == len(g["s_m"])
    assert t.info["road"][0]["kind"] == "bump"


def test_road_errors():
    with pytest.raises(RoadError, match="kind"):
        make_feature({"kind": "pothole"})
    with pytest.raises(RoadError, match="length_m"):
        make_feature({"kind": "bump", "at_m": 3, "length_m": 0})
    with pytest.raises(RoadError, match="class"):
        iso8608_profile("Z", 1, 100.0)


def test_iso_road_is_seeded_and_scales_by_class():
    x, a = iso8608_profile("C", 4, 500.0)
    _, b = iso8608_profile("C", 4, 500.0)
    _, c = iso8608_profile("C", 5, 500.0)
    _, d = iso8608_profile("D", 4, 500.0)
    assert np.array_equal(a, b) and not np.array_equal(a, c)
    assert np.std(d) == pytest.approx(2.0 * np.std(a), rel=1e-9)        # 4 × the PSD = 2 × the RMS
    n, G = psd_welch(x, a[0])
    assert fit_class(n, G)["class"] == "C"
    assert ISO_CLASSES["A"] == 16e-6 and ISO_CLASSES["D"] == 1024e-6


def test_a_run_over_a_bump_reads_it_and_logs_the_road(rigid):
    spec_road = [{"kind": "bump", "at_m": 25, "height_mm": 25, "length_m": 0.6, "side": "left"}]
    t = attach(tracks.straight(80.0, width_m=10.0, speed=12.0), spec_road)
    r = simulate(rigid, t, OpenLoop(rigid, v_target=12.0), t_max=3.0, stop_on=())
    c = r.channels
    assert c["road_z_FL"].max() > 20.0 and c["road_z_FR"].max() == 0.0
    assert c["damper_travel_FL"].max() > c["damper_travel_FR"].max() + 3.0


# ------------------------------------------------------------------ steering system

def test_rack_rates_match_the_engine(rigid, setup):
    from suspkin.dynamics.steering import _kabsch, _rotvec
    from suspkin.dynamics.elasto import _corner_model
    from suspkin.outputs.pose import solve_pose
    m = _corner_model(setup.front_file)
    X0 = m.system.state(solve_pose(m, wheel_centre_z=10.0, rack_travel=4.95).q)
    X1 = m.system.state(solve_pose(m, wheel_centre_z=10.0, rack_travel=5.05).q)
    keys = ("WC", "LBJ", "UBJ", "TRO")
    om = _rotvec(_kabsch(np.array([X0.pt(k) for k in keys]), np.array([X1.pt(k) for k in keys]))) / 0.1e-3
    vW = (X1.pt("WC") - X0.pt("WC")) / 0.1
    tab = rigid.params.ext.steering.table.evaluate(np.array([0.010, 0.010]), 5.0)
    assert tab[0, 3:6] == pytest.approx(om, rel=0.01, abs=0.05)
    assert tab[0, 0:3] == pytest.approx(vW, rel=0.01, abs=2e-3)
    # the right corner is the mirror at the opposite rack
    tr = rigid.params.ext.steering.table.evaluate(np.array([0.010, 0.010]), -5.0)
    assert tr[1, 3:6] == pytest.approx(om * np.array([1, -1, 1]), rel=0.01, abs=0.05)


def test_wheel_torque_c_factor_friction_and_assist(rigid):
    s = rigid.params.ext.steering
    assert s.sigma == -1.0                                  # this car: positive rack travel steers right
    t = s.wheel_torque(-100.0, 0.0)
    assert t == pytest.approx(-(100.0) * 0.09 / (2 * math.pi))
    assert s.wheel_torque(0.0, 50.0) == pytest.approx(-60.0 * 0.09 / (2 * math.pi), rel=1e-6)   # friction
    s2 = type(s)(s.c_factor, s.friction, 0.5, s.sigma, s.table, s.K_arb_front)
    assert s2.wheel_torque(-100.0, 0.0) == pytest.approx(0.5 * t)
    assert s.wheel_angle_deg(-90.0) == pytest.approx(360.0)


def test_steering_torque_in_a_turn_resists_the_steer(rigid):
    tr = tracks.straight(400, width_m=400, speed=15.0)
    r = simulate(rigid, tr, OpenLoop(rigid, rack=lambda t: -3.0 * min(t / 0.5, 1.0), v_target=15.0), t_max=3.0,
                 stop_on=())
    c = r.channels
    assert c["yaw_rate"][-1] > 5.0                         # a left turn
    assert c["steering_torque"][-1] > 1.0                  # the driver holds the wheel to the left
    assert c["steering_angle"][-1] == pytest.approx(math.degrees(3e-3 * 2 * math.pi / 0.09))
    assert r.summary["steering_torque_max_Nm"] > 1.0


# ------------------------------------------------------------------ compliance

def test_compliance_switch_and_state(rigid, compliant):
    assert rigid.params.ext.elasto is None
    el = compliant.params.ext.elasto
    assert el.corners is not None and el.twist is not None and math.isfinite(el.k_steer)
    m = compliant.model()
    st = static_equilibrium(m, initial_state(m, 15.0), solve_preload=False)
    assert st.cl is None
    for _ in range(20):
        st, ev = m.step(st, Inputs(rack=-3.0), 1e-3)
    assert st.cl is not None and len(st.cl) == 23
    assert np.any(ev["e"]["c_toe"] != 0.0)


def test_rigid_results_do_not_depend_on_the_compliance_values(setup):
    """With compliance off the model is the rigid one: the stiffness values change nothing."""
    tr = tracks.straight(400, width_m=400, speed=15.0)
    runs = []
    for ch in ({}, {"compliance.chassis_torsion_Nm_per_deg": 200.0, "compliance.front.rod_end_radial_N_per_mm": 500.0}):
        car = build_car(setup.with_values(ch))
        runs.append(simulate(car, tr, OpenLoop(car, rack=lambda t: -3.0 if t > 0.3 else 0.0, v_target=15.0),
                             t_max=1.5, stop_on=()).channels)
    assert all(np.array_equal(runs[0][k], runs[1][k]) for k in runs[0])


def test_per_link_rod_end_softens_the_tie_rod(setup):
    from suspkin.dynamics.elasto import _corner_model, coefficients_at, corner_spec
    from suspkin.outputs.pose import solve_pose
    m = _corner_model(setup.front_file)
    q = solve_pose(m).q
    base = setup.get("compliance.front")
    soft = dict(base, links={"tie_rod": {"rod_end_radial_N_per_mm": 3000.0}})
    c0 = coefficients_at(m, q, corner_spec(base), 45.0)
    c1 = coefficients_at(m, q, corner_spec(soft), 45.0)
    assert abs(c1[0, 1]) > 1.2 * abs(c0[0, 1])             # more compliance steer per lateral force
    sp = corner_spec(soft)
    assert sp.rod_end_of("tie_rod").radial_N_per_mm == 3000.0 and sp.rod_end_of("pushrod").radial_N_per_mm == 30000.0


def test_engine_spec_parses_per_link_bearings():
    from suspkin.compliance.model import spec_from_dict
    sp = spec_from_dict({"rod_ends": {"default": {"radial_N_per_mm": 25000, "axial_N_per_mm": 4000},
                                      "tie_rod": {"radial_N_per_mm": 12000, "axial_N_per_mm": 3000}},
                         "inboard_bearings": {"radial_N_per_mm": 35000, "axial_N_per_mm": 9000}})
    assert sp.rod_end.radial_N_per_mm == 25000 and sp.rod_end_of("tie_rod").radial_N_per_mm == 12000
    assert sp.inboard_bearing_of("lower_wishbone_front_leg").radial_N_per_mm == 35000
    assert sp.scaled(2.0).rod_end_of("tie_rod").radial_N_per_mm == 24000


def test_compliance_steer_makes_a_turn_understeer(rigid, compliant):
    tr = tracks.straight(400, width_m=400, speed=15.0)
    out = {}
    for k, car in (("rigid", rigid), ("compliant", compliant)):
        r = simulate(car, tr, OpenLoop(car, rack=lambda t: -3.0 * min(t / 0.5, 1.0), v_target=15.0), t_max=3.0,
                     stop_on=())
        out[k] = r.channels
    # the same rack steers the compliant car less (front compliance steer out of the turn and the rack compliance)
    assert out["compliant"]["ay"][-1] < out["rigid"]["ay"][-1]
    assert abs(out["compliant"]["rack_compliance"][-1]) > 0.01
    assert abs(out["compliant"]["chassis_twist"][-1]) > 0.0


def test_setup_validation_of_the_extension_keys(setup):
    with pytest.raises(SetupError, match="power_assist"):
        setup.with_values({"steering.power_assist": 1.5})
    with pytest.raises(SetupError, match="compliance.enabled"):
        setup.with_values({"compliance.enabled": "yes"})
    with pytest.raises(SetupError, match="tie_rod"):
        setup.with_values({"compliance.front.links": {"tie_rod": {"rod_end_radial_N_per_mm": -5}}})
    s = setup.with_values({"compliance.chassis_torsion_Nm_per_deg": None})
    assert s.get("compliance.chassis_torsion_Nm_per_deg") is None
    assert "compliance.front.rod_end_radial_N_per_mm" in setup.assumed


def test_labels():
    from suspkin.dynamics.labels import label, value_text
    assert label("compliance.enabled") == "Compliance" and value_text("compliance.enabled", True) == "on"
    assert label("steering.c_factor_mm_per_rev") == "C-factor"


# ------------------------------------------------------------------ 4-post rig

def test_rig_inputs_and_quarter_car():
    from suspkin.dynamics.rig import RigError, RigInput, quarter_car_frf
    r = RigInput({"input": "step", "height_mm": 10, "t0_s": 0.5, "pattern": "pitch", "settle_s": 1.0}, 1.53)
    z, v, u = r.posts(1.6)
    assert z == pytest.approx([0.01, 0.01, -0.01, -0.01]) and u == pytest.approx(0.01)
    iso = RigInput({"input": "iso", "speed": 10.0, "settle_s": 0.0, "duration_s": 5.0}, 1.53)
    zf = iso.posts(2.0)[0]
    zr = iso.posts(2.0 + 1.53 / 10.0)[0]
    assert zr[2] == pytest.approx(zf[0])                    # the rear post sees the front's road a wheelbase later
    with pytest.raises(RigError, match="pattern"):
        RigInput({"pattern": "bounce"}, 1.5)
    q = quarter_car_frf(np.array([1e-4]), 50.0, 14.0, 50000.0, 1500.0, 100000.0)
    assert abs(q["body"][0]) == pytest.approx(1.0, rel=1e-6) and abs(q["tyre_load"][0]) < 1.0


def test_rig_run_sweep(rigid):
    from suspkin.dynamics.rig import run_rig
    r = run_rig(rigid, {"input": "sine_sweep", "f0_hz": 1.0, "f1_hz": 20.0, "duration_s": 10.0, "amplitude_mm": 2.0})
    assert r.status == "completed" and r.meta["track_kind"] == "rig4"
    assert r.frames["posts"].shape[1] == 4
    s = r.summary
    assert 3.0 < s["body_resonance_FL_hz"] < 6.5 and 12.0 < s["wheel_hop_FL_hz"] < 22.0
    assert s["dFz_rms_FL_N"] > 10.0 and abs(s["roll_rms"]) < 1e-3          # heave: no roll
    assert len(s["frf"]["f_hz"]) == len(s["frf"]["heave"]["mag"])


# ------------------------------------------------------------------ CLI and server

def test_cli_compliance_and_rig(tmp_path, capsys):
    from suspkin.__main__ import main
    assert main(["dynamics", "compliance", str(BASELINE)]) == 0
    out = capsys.readouterr().out
    assert "compliance steer" in out and "steering arm" in out
    assert main(["dynamics", "run", str(BASELINE), "--track", "rig4", "--param", "input=step", "duration_s=1.5",
                 "--store", str(tmp_path)]) == 0
    assert "rig" in capsys.readouterr().out


def test_server_describe_track_and_replay(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path))
    from suspkin.server.sim import SimSession
    s = SimSession()
    d = s.describe()
    keys = {f["key"] for f in d["fields"]}
    assert {"compliance.enabled", "steering.c_factor_mm_per_rev", "aero.map"} <= keys
    assert any(l["name"] == "tie_rod" and l["end"] == "rod ends" for l in d["links"]["front"])
    assert d["aero"]["kind"] == "constant"
    g = s.track({"kind": "straight", "road": [{"kind": "bump", "at_m": 20, "height_mm": 30}]})
    assert max(max(r) for r in g["surface"]["z_mm"]) == pytest.approx(30.0, abs=0.5)
    from suspkin.dynamics.sweep import run_one
    res = run_one(s.raw, str(s.base_dir), {"kind": "rig4", "input": "step", "duration_s": 1.0}, store=str(tmp_path))
    rp = s.replay(res["id"])
    assert len(rp["posts_mm"]) == len(rp["t"]) and len(rp["posts_mm"][0]) == 4
    # on the rig the wheels still get their load arrows
    assert len(rp["forces"]["Fz"]) == len(rp["t"]) and max(rp["forces"]["Fz"][0]) > 300


def test_features_together_compliance_powertrain_loads_rig_and_road(setup, tmp_path):
    """The three feature sets in one run: compliance with the electric powertrain and the link-load recorder on a
    road with features, and the link loads of a 4-post rig run."""
    import copy

    from suspkin.dynamics.setup import set_value
    from suspkin.dynamics.sweep import run_one
    raw = copy.deepcopy(setup.raw)
    set_value(raw, "compliance.enabled", True)
    r = run_one(raw, str(setup.base_dir), {"kind": "straight", "duration_s": 2.5, "road": [
        {"kind": "bump", "at_m": 20, "height_mm": 20, "side": "left"}]}, store=str(tmp_path))
    assert r["status"] == "completed" and r["loads"]["status"] == "ok"
    assert r["summary"]["compliance_steer_max_deg"] > 0 and r["summary"]["energy_kWh"] > 0
    r = run_one(copy.deepcopy(setup.raw), str(setup.base_dir), {"kind": "rig4", "input": "step", "duration_s": 1.0},
                store=str(tmp_path))
    assert r["status"] == "completed" and r["loads"]["status"] == "ok"
