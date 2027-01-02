"""Regression tests for the independent review of the dynamics integration (F1 to F15): inboard-motor link loads and
spin inertia, torque vectoring on top of the load split, the MF 6.1 rolling-resistance moment, bounded ISO 8608
roads, comparisons with runs of a different channel set, the thermal grip in the QSS target, MF 6.1 tyre radius and
width, tyre-file pressure units, request validation, the strengthened validation cases, the compliant rack in the
link loads, the influence-cache temporary file, per-run state and the validation document."""
import copy
import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from suspkin.dynamics.build import build_car
from suspkin.dynamics.model import Inputs, Model
from suspkin.dynamics.setup import load_setup
from suspkin.dynamics.validation import BASELINE

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def setup():
    return load_setup(BASELINE)


@pytest.fixture(scope="module")
def inboard(setup):
    return build_car(setup.with_values({"powertrain.motor_location": "inboard", "powertrain.layout": "hub4"}))


@pytest.fixture(scope="module")
def hub(setup):
    return build_car(setup)


def _step_with_drive(car, drive=200.0):
    p = car.params
    m = Model(p)
    st = car.static.copy()
    st.V[0] = 15.0
    st.Om[:] = 15.0 / p.tyre.R0
    inp = Inputs(0.0, np.full(4, drive), np.zeros(4))
    _, ev = m.step(st, inp, 1e-3)
    return st, ev, inp


# ------------------------------------------------------------------ F1 inboard motors: no drive reaction on the upright

def test_f1_inboard_motor_drive_torque_is_not_reacted_on_the_upright(inboard, hub):
    from suspkin.dynamics.linkloads import LoadRecorder
    assert inboard.params.powertrain.outboard is False
    rec = LoadRecorder(inboard)
    assert rec.hub is False
    st, ev, inp = _step_with_drive(inboard)
    rec(st, ev, inp)
    assert np.all(rec.rows["T_out"][-1] == 0.0)            # outboard brakes, no braking: nothing on the upright
    # hub motors still react on the upright, as in the model's T_out
    rh = LoadRecorder(hub)
    st, ev, inp = _step_with_drive(hub)
    rh(st, ev, inp)
    assert np.allclose(rh.rows["T_out"][-1], 200.0)


# ------------------------------------------------------------------ F2 torque vectoring keeps the incoming split

def test_f2_torque_vectoring_with_zero_demand_keeps_the_load_split(setup):
    car = build_car(setup.with_values({"powertrain.torque_split": "load",
                                       "powertrain.traction_control.enabled": False}))
    om = np.full(4, 15.0 / 0.23)
    fz = np.array([400.0, 900.0, 500.0, 1100.0])
    out = {}
    for tv in (False, True):
        pt = copy.deepcopy(car.params.powertrain)
        pt.tv_on = tv
        pt._ctx = (0.0, 15.0, 0.0)
        out[tv] = pt.torques(0.3, om, fz, np.zeros(4), 5e-3)
        assert pt.tv_M == 0.0
    assert np.allclose(out[True], out[False])
    assert out[True][1] > 2.0 * out[True][0]                # the loaded wheel keeps its share
    # a yaw demand moves torque on top of the split, the axle sums kept
    pt = copy.deepcopy(car.params.powertrain)
    pt.tv_on = True
    pt._ctx = (-0.3, 15.0, 0.0)                              # yaw rate below the reference: + yaw moment
    T = pt.torques(0.3, om, fz, np.zeros(4), 5e-3)
    assert pt.tv_M > 0
    assert T[0] + T[1] == pytest.approx(out[False][0] + out[False][1])
    assert T[1] - T[0] > out[False][1] - out[False][0]


# ------------------------------------------------------------------ F3 MF 6.1 rolling resistance leads with Fz0

def _mf61_text(**coeff):
    from suspkin.tyre import SYNTHETIC_TYRE_MF61
    txt = SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8")
    for k, v in coeff.items():
        txt, n = re.subn(rf"^{k}(\s*)=\s*\S+", lambda m: f"{k}{m.group(1)}= {v!r}", txt, count=1, flags=re.M)
        assert n == 1, k
    return txt


@pytest.mark.parametrize("q7", [0.0, 0.85, 1.0])
def test_f3_mf61_rolling_resistance_follows_fz_over_fz0_to_the_qsy7(q7):
    from suspkin.tyre import parse_tir, tyre_from_tir
    # a synthetic coefficient set made here (not a real tyre): the synthetic 6.1 file with QSY7 and QSY2 changed
    t = tyre_from_tir(parse_tir(_mf61_text(QSY7=q7, QSY2=0.003), accept_mf61=True))
    F0, R0 = t.Fz0, t.R0
    c = t.tir.params
    for Fz in (0.5 * F0, F0, 2.0 * F0):
        f = t.forces(np.array([Fz]), np.array([0.02]), np.array([0.0]), np.array([0.0]), np.array([15.0]))
        s4 = t.forces4(np.array([Fz]), np.array([0.02]), np.array([0.0]), np.array([0.0]), np.array([15.0]))[4]
        v = 15.0 / t.LONGVL
        # Pacejka 2012 eq. 4.E70 at zero camber, nominal pressure, λ = 1
        want = -R0 * F0 * (c["QSY1"] + c["QSY2"] * float(f.Fx[0]) / F0 + c["QSY3"] * abs(v) + c["QSY4"] * v ** 4) \
            * (Fz / F0) ** q7
        assert float(f.My[0]) == pytest.approx(want, rel=1e-12)
        assert float(s4[0]) == pytest.approx(want, rel=1e-12)
    m1 = float(t.forces(np.array([F0]), 0.0, 0.0, 0.0, 15.0).My[0])
    m2 = float(t.forces(np.array([2 * F0]), 0.0, 0.0, 0.0, 15.0).My[0])
    assert m2 / m1 == pytest.approx(2.0 ** q7, rel=1e-12)


def test_f3_mf61_with_qsy7_one_is_the_mf52_rolling_resistance():
    from suspkin.tyre import SYNTHETIC_TYRE, load_tyre
    from suspkin.tyre import SYNTHETIC_TYRE_MF61
    t6 = load_tyre(SYNTHETIC_TYRE_MF61)
    assert t6.QSY7 == 1.0                                    # the synthetic 6.1 file: the 5.2 load law
    Fz = np.array([400.0, 1100.0, 2500.0])
    my = t6.forces(Fz, 0.0, 0.0, 0.0, 15.0).My
    assert np.allclose(my, -t6.R0 * Fz * t6.QSY1, rtol=1e-12)
    assert isinstance(load_tyre(SYNTHETIC_TYRE).QSY1, float)


# ------------------------------------------------------------------ F4 bounded ISO 8608 roads

def test_f4_iso_road_length_is_bounded_with_a_clean_error():
    from suspkin.dynamics.road import ISO_MAX_LENGTH_M, RoadError, iso8608_profile, make_feature
    from suspkin.server.session import SessionError
    from suspkin.server.sim import SimSession, route
    with pytest.raises(RoadError, match="at most 20 km"):
        make_feature({"kind": "iso8608", "class": "C", "to_m": ISO_MAX_LENGTH_M + 1.0})
    with pytest.raises(RoadError):
        iso8608_profile("C", 1, 1e12)
    with pytest.raises(RoadError):
        iso8608_profile("C", 1, float("inf"))
    f = make_feature({"kind": "iso8608", "class": "C", "from_m": 0.0, "to_m": 300.0})
    assert not isinstance(f._lists[0], list) and len(f._lists[0]) >= 300.0 / 0.05
    sim = SimSession()
    # the track preview runs in the server process: a SessionError (HTTP 400), not a MemoryError (500)
    with pytest.raises(SessionError, match="20 km"):
        route(sim, "POST", "/api/sim/track",
              {"track": {"kind": "straight", "length_m": 100.0, "road": [{"kind": "iso8608", "to_m": 1e12}]}})


def test_f4_rig_iso_road_length_and_speed_are_bounded():
    from suspkin.dynamics.rig import RigError, RigInput
    with pytest.raises(RigError, match="speed"):
        RigInput({"input": "iso", "speed": 1e9, "duration_s": 20.0}, 1.53)
    with pytest.raises(RigError, match="duration_s"):
        RigInput({"input": "iso", "speed": 15.0, "duration_s": 1e7}, 1.53)
    with pytest.raises(RigError, match="km"):
        RigInput({"input": "iso", "speed": 90.0, "duration_s": 300.0}, 1.53)
    assert RigInput({"input": "iso", "speed": 15.0, "duration_s": 2.0}, 1.53).iso is not None


# ------------------------------------------------------------------ F5 comparing runs with different channel sets

def test_f5_compare_tolerates_runs_without_the_optional_channels(tmp_path, hub, monkeypatch):
    from suspkin.dynamics import tracks
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.rig import run_rig
    from suspkin.dynamics.runs import compare, save_run
    from suspkin.dynamics.simulate import simulate
    from suspkin.server.sim import SimSession, route
    car = hub
    r1 = simulate(car, tracks.straight(100, speed=10.0), OpenLoop(car, v_target=10.0), t_max=0.6, stop_on=())
    # a run stored by an earlier version: none of the vehicle-extension channels
    old = copy.copy(r1)
    old.channels = {k: v for k, v in r1.channels.items()
                    if not k.startswith(("steering_torque", "rack_force", "compliance_", "ride_height", "aero_"))}
    rig = run_rig(car, {"input": "step", "duration_s": 0.3, "settle_s": 0.2})
    ids = [save_run(r, tmp_path, car.setup) for r in (r1, old, rig)]
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path))
    sim = SimSession()
    plot = ["time", "distance", "speed", "steering_torque", "rack_force", "aero_balance", "Fz_FL"]
    for rid in ids:
        d = route(sim, "POST", "/api/sim/channels", {"id": rid, "channels": ["time"], "optional": plot})
        assert "time" in d["channels"]
    d_old = route(sim, "POST", "/api/sim/channels", {"id": ids[1], "channels": ["time"], "optional": plot})
    assert "steering_torque" not in d_old["channels"] and "speed" in d_old["channels"]
    # a rig run has no distance: the comparison falls back to time instead of failing
    c = compare(tmp_path, [ids[0], ids[2]], ["speed", "Fz_FL"], "distance")
    assert c["x"] == "time" and c["channels"]["speed"][1] is None and c["channels"]["Fz_FL"][1] is not None
    assert compare(tmp_path, ids[:2], ["speed", "steering_torque"], "distance")["channels"]["steering_torque"][1] is None
    ui = (ROOT / "desktop/ui/src/sim/simapi.ts").read_text(encoding="utf-8")
    assert "catch(() => null as any)" not in ui and "Could not load the channels" in ui


# ------------------------------------------------------------------ F6 the thermal grip in the QSS target and report

def test_f6_qss_envelope_uses_the_initial_thermal_grip(setup, hub):
    from suspkin.dynamics.qss import QuasiStatic, _ggv_key, qss_params, thermal_grip_scale
    hot = build_car(setup.with_values({"tyre.thermal.enabled": True}))
    s = thermal_grip_scale(hot.params)
    assert s == pytest.approx(float(np.interp(25.0, [0.0, 30.0], [0.80, 0.90])))
    assert thermal_grip_scale(hub.params) is None and qss_params(hub.params) is hub.params
    q = QuasiStatic(hot)
    assert q.p.thermal is None
    assert q.p.tyre.LMUY == pytest.approx(hot.params.tyre.LMUY * s)
    assert q.p.tyre.LMUX == pytest.approx(hot.params.tyre.LMUX * s)
    fx, fy = q.capacity(np.full(4, 800.0), np.zeros(4))
    fx0, fy0 = QuasiStatic(hub).capacity(np.full(4, 800.0), np.zeros(4))
    assert np.allclose(fy / fy0, s, rtol=0.02)
    assert _ggv_key(hot) != _ggv_key(build_car(setup.with_values({"tyre.thermal.enabled": True,
                                                                  "tyre.thermal.initial_C": 80.0})))


def test_f6_traction_control_cap_follows_the_current_grip(setup):
    from suspkin.dynamics.simulate import run_params
    hot = build_car(setup.with_values({"tyre.thermal.enabled": True}))
    p = run_params(hot.params)
    pt = p.powertrain
    assert pt.tyre_thermal is p.thermal
    om, fz = np.full(4, 10.0 / 0.23), np.full(4, 700.0)
    T_hot = pt._traction(np.full(4, 400.0), fz, np.zeros(4), 1e-3)
    pt2 = copy.deepcopy(pt)
    pt2.tyre_thermal = None
    T_full = pt2._traction(np.full(4, 400.0), fz, np.zeros(4), 1e-3)
    assert np.allclose(T_hot, T_full * p.thermal.scale)
    assert build_car(setup).params.thermal is None            # off by default
    assert run_params(build_car(setup).params).powertrain.tyre_thermal is None
    _ = om


def test_f6_thermal_skidpad_reports_the_qss_on_the_starting_grip(setup):
    from suspkin.dynamics import tracks
    from suspkin.dynamics.simulate import simulate
    hot = build_car(setup.with_values({"tyre.thermal.enabled": True}))
    run = simulate(hot, tracks.skidpad())
    sm = run.summary
    assert sm["qss_tyre_grip_scale"] == pytest.approx(0.88333, abs=1e-4)
    assert sm["qss_time_s"] > 4.832 * 1.03                    # warm-tyre QSS was 4.832 s
    assert run.status == "completed"
    assert not any(e.kind == "track_limit" for e in run.events)


# ------------------------------------------------------------------ F7 body-mounted rotors: spin inertia only

def test_f7_inboard_rotor_inertia_enters_the_spin_equation_only(inboard, hub):
    from suspkin.dynamics.linkloads import LoadRecorder
    pi, ph = inboard.params, hub.params
    G, jr = float(ph.G_r[0]), float(ph.J_r[0])
    assert np.allclose(pi.J_w, ph.J_w) and np.all(pi.J_r == 0.0)
    assert np.allclose(pi.J_body, G * G * jr)
    assert ph.J_body is None
    rec = LoadRecorder(inboard)
    assert np.allclose(rec.Jg, pi.J_w) and np.allclose(rec.Jsum, pi.J_w)   # gyroscopic momentum: the wheel only
    ev = Model(pi).evaluate(inboard.static.copy(), Inputs())
    assert np.allclose(np.diag(ev["M"])[10:14], pi.J_w + G * G * jr)        # spin equation: wheel + reflected rotor
    assert np.allclose(ev["M"][3:6, 10:14], (pi.J_w[:, None] * ev["e"]["a"]).T)


def test_f7_diff_layout_rotor_inertia_enters_the_spin_equation_only(setup):
    car = build_car(setup.with_values({"powertrain.layout": "rear_diff"}))
    p = car.params
    assert np.allclose(p.J_w, 0.15)
    assert p.J_body[0] == 0.0 and p.J_body[2] > 0.0


# ------------------------------------------------------------------ F8 MF 6.1 radius and width

def test_f8_mf61_tyre_radius_and_width_are_read(setup):
    from suspkin.dynamics.powertrain import envelope
    from suspkin.dynamics.racing_line import setup_half_width
    from suspkin.tyre import SYNTHETIC_TYRE_MF61, load_tir
    s61 = setup.with_values({"tyre.file": str(SYNTHETIC_TYRE_MF61)})
    tir = load_tir(SYNTHETIC_TYRE_MF61, accept_mf61=True)
    assert envelope(s61)["wheel_radius_m"] == pytest.approx(tir.num("UNLOADED_RADIUS"))
    w = tir.num("WIDTH")
    assert setup_half_width(s61) - setup_half_width(setup) == pytest.approx(
        0.5 * (w - load_tir(setup.resolve_path(setup.get("tyre.file"))).num("WIDTH")))


# ------------------------------------------------------------------ F9 pressure units

def _with_pressure_unit(txt, unit):
    if re.search(r"^PRESSURE\s*=", txt, flags=re.M):
        return re.sub(r"^PRESSURE(\s*)=\s*'[^']*'", rf"PRESSURE\1= '{unit}'", txt, count=1, flags=re.M)
    return txt.replace("[UNITS]\n", f"[UNITS]\nPRESSURE                  = '{unit}'\n", 1)


def test_f9_mf52_file_with_an_unlisted_pressure_unit_still_loads():
    from suspkin.tyre import SYNTHETIC_TYRE, SYNTHETIC_TYRE_MF61, TyreFileError, parse_tir
    t5 = parse_tir(_with_pressure_unit(SYNTHETIC_TYRE.read_text(encoding="utf-8"), "furlong"))
    assert any("PRESSURE" in w for w in t5.warnings)
    parse_tir(_with_pressure_unit(SYNTHETIC_TYRE.read_text(encoding="utf-8"), "N/m2"))
    t6 = parse_tir(_with_pressure_unit(SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8"), "N/m2"), accept_mf61=True)
    assert t6.num("NOMPRES") == pytest.approx(83000.0)
    with pytest.raises(TyreFileError, match="PRESSURE"):
        parse_tir(_with_pressure_unit(SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8"), "furlong"), accept_mf61=True)


# ------------------------------------------------------------------ F10 request validation

@pytest.mark.parametrize("body", [{"channels": ["time"], "optional": [{}]}, {"channels": [{"x": 1}]},
                                  {"channels": "time"}, {"channels": ["time"], "step": {}}])
def test_f10_bad_channel_names_are_a_400(tmp_path, monkeypatch, hub, body):
    from suspkin.dynamics import tracks
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.runs import save_run
    from suspkin.dynamics.simulate import simulate
    from suspkin.server.session import SessionError
    from suspkin.server.sim import SimSession, route
    r = simulate(hub, tracks.straight(50, speed=10.0), OpenLoop(hub, v_target=10.0), t_max=0.2, stop_on=())
    rid = save_run(r, tmp_path, hub.setup)
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path))
    sim = SimSession()
    with pytest.raises(SessionError):
        route(sim, "POST", "/api/sim/channels", {"id": rid, **body})
    with pytest.raises(SessionError):
        route(sim, "POST", "/api/sim/compare", {"ids": [rid, rid], "channels": [{}]})


def test_f10_bad_link_load_channel_names_are_a_400(monkeypatch):
    from suspkin.dynamics import linkloads as LL
    from suspkin.server.session import SessionError
    from suspkin.server.sim import SimSession, route
    monkeypatch.setattr(LL, "load_loads", lambda store, rid: ({}, {"t": np.zeros(3), "a": np.ones(3)}))
    with pytest.raises(SessionError):
        route(SimSession(), "POST", "/api/sim/loads/channels", {"id": "x", "channels": [{}]})


# ------------------------------------------------------------------ F11 validation cases that catch wrong code

def _passes(rows):
    return all(r["pass"] for r in rows)


def test_f11_thermal_cases_are_independent_and_catch_a_wrong_heating_input(monkeypatch):
    from suspkin.dynamics import validation_ext as VE
    from suspkin.tyre.thermal import TyreThermal
    assert _passes(VE.thermal_ode_case()) and _passes(VE.thermal_heating_case())
    # a closed form with the wrong time constant (C halved inside the update) fails the RK4 reference
    orig_adv = TyreThermal.advance

    def adv(self, P, V, dt):
        self.heat_capacity_J_per_K *= 0.5
        try:
            orig_adv(self, P, V, dt)
        finally:
            self.heat_capacity_J_per_K *= 2.0
    monkeypatch.setattr(TyreThermal, "advance", adv)
    assert not _passes(VE.thermal_ode_case())
    monkeypatch.setattr(TyreThermal, "advance", orig_adv)
    # slip power from α in degrees (a units error) fails the model's heating check
    orig = TyreThermal.slip_power
    monkeypatch.setattr(TyreThermal, "slip_power", staticmethod(
        lambda Fx, Fy, k, a, V: orig(Fx, Fy, k, np.degrees(a) * 0.01, V)))
    assert not _passes(VE.thermal_heating_case())


def test_f11_mf61_combined_case_catches_wrong_terms(monkeypatch):
    from suspkin.dynamics import validation_ext as VE
    from suspkin.tyre import mf61
    rows = VE.mf61_combined_case()
    assert _passes(rows) and {r["name"].split()[4] for r in rows} == {"Fx", "Fy", "Mz", "Mx", "My"}
    assert VE.mf61_with(VE.MF61_PERTURB).params["QSY7"] == 0.85
    # the λ′μ of the vertical shifts left out (λ instead of λ′) fails at λμ = 0.8
    monkeypatch.setattr(mf61, "_lam_prime", lambda lam: lam)
    assert not _passes(VE.mf61_combined_case())


def test_f11_aero_map_case_catches_swapped_axes_and_a_wrong_sign(monkeypatch):
    from suspkin.dynamics import validation_vehicle as VV
    from suspkin.dynamics.aeromap import AeroMap
    assert _passes(VV.aero_hand_case())
    orig = AeroMap.coefficients
    monkeypatch.setattr(AeroMap, "coefficients", lambda self, f, r: orig(self, r, f))
    assert not _passes(VV.aero_hand_case())
    monkeypatch.setattr(AeroMap, "coefficients", lambda self, f, r: orig(self, 0.06 - f, 0.08 - r))
    assert not _passes(VV.aero_hand_case())


def test_f11_energy_point_case_catches_efficiency_inverted(hub, monkeypatch):
    import inspect
    import textwrap

    from suspkin.dynamics import powertrain as PT
    from suspkin.dynamics import validation_pt as VP
    assert _passes(VP.ev_power_point_case(hub))
    # the energy chain with η and 1/η swapped for the motor: the closure (chemical = losses + wheel work) still
    # holds, the point check does not
    src = textwrap.dedent(inspect.getsource(PT.EVPowertrain.flush))
    bad = src.replace("np.where(E_sh >= 0.0, E_sh / eta, E_sh * eta)", "np.where(E_sh >= 0.0, E_sh * eta, E_sh / eta)")
    assert bad != src
    ns: dict = {}
    exec(bad, vars(PT), ns)  # noqa: S102 - a mutation of the module's own function
    monkeypatch.setattr(PT.EVPowertrain, "flush", ns["flush"])
    rows = VP.ev_power_point_case(hub)
    assert not rows[0]["pass"] and not rows[1]["pass"]


# ------------------------------------------------------------------ F12 the compliant rack in the link loads

def test_f12_link_load_recorder_uses_the_compliant_rack(setup):
    from suspkin.dynamics.linkloads import LoadRecorder
    car = build_car(setup.with_values({"compliance.enabled": True}))
    p = car.params
    assert math.isfinite(p.ext.elasto.k_steer)
    st, ev, inp = _step_with_drive(car, 0.0)
    from suspkin.dynamics.ext import CL_N
    st.cl = np.zeros(CL_N) if st.cl is None else np.array(st.cl, float).copy()
    st.cl[10] = 400.0                                       # rack load: the compliant rack moves
    rec = LoadRecorder(car)
    rec(st, ev, inp)
    assert rec.rows["rack"][-1] == pytest.approx(p.ext.rack(st))
    assert abs(rec.rows["rack"][-1] - st.rack) > 1e-3
    assert "compliance toe and camber" in LoadRecorder.__doc__


# ------------------------------------------------------------------ F13 the influence-cache temporary file

def test_f13_influence_cache_temporary_file_is_per_process(tmp_path, monkeypatch):
    from suspkin.dynamics import linkloads as LL
    hf = tmp_path / "corner.yaml"
    hf.write_text("x", encoding="utf-8")
    monkeypatch.setattr(LL, "cache_dir", lambda: tmp_path / "maps", raising=False)
    import suspkin.dynamics.maps as M
    monkeypatch.setattr(M, "cache_dir", lambda: tmp_path / "maps")
    monkeypatch.setattr(LL, "build_axle_influence", lambda *a, **k: {"inf": 1})
    seen = []
    orig = Path.replace

    def rep(self, target):
        seen.append(self.name)
        return orig(self, target)
    monkeypatch.setattr(Path, "replace", rep)
    for pid in (101, 202):
        monkeypatch.setattr(LL.os, "getpid", lambda pid=pid: pid)
        LL.cached_axle_influence(hf, None, SimpleNamespace(s=[0.0], rack=[0.0]), None, {"p": pid}, "front")
    assert len(seen) == 2 and seen[0] != seen[1] and "101" in seen[0] and "202" in seen[1]


# ------------------------------------------------------------------ F14 per-run state

def test_f14_runs_do_not_share_logging_or_thermal_state(setup):
    from suspkin.dynamics.rig import RigInput, run_rig
    from suspkin.dynamics.simulate import run_params
    car = build_car(setup.with_values({"tyre.thermal.enabled": True, "compliance.enabled": True}))
    p = car.params
    q = run_params(p)
    assert q.ext is not p.ext and q.ext._last == (-1.0, 0.0)
    assert q.thermal is not p.thermal and q.powertrain is not p.powertrain
    if hasattr(p.aero, "last"):
        assert q.aero is not p.aero
    T0 = p.thermal.T.copy()
    run_rig(car, {"input": "step", "duration_s": 0.3, "settle_s": 0.2})
    assert np.array_equal(p.thermal.T, T0)                   # the rig stepped its own copy
    # the ISO post velocity during the fade-in is the derivative of the post height
    ri = RigInput({"input": "iso", "speed": 10.0, "duration_s": 2.0, "settle_s": 0.0}, 1.53)
    h = 1e-6
    for t in (0.02, 0.05, 0.08):
        z0, _, _ = ri.posts(t - h)
        z1, _, _ = ri.posts(t + h)
        _, v, _ = ri.posts(t)
        assert np.allclose(v[:2], (z1[:2] - z0[:2]) / (2 * h), rtol=1e-3, atol=1e-6)


# ------------------------------------------------------------------ F15 the validation document names real functions

def test_f15_validation_doc_names_existing_case_functions():
    import importlib
    doc = (ROOT / "docs/dynamics_validation.md").read_text(encoding="utf-8")
    refs = set(re.findall(r"(validation(?:_ext|_vehicle|_pt)?)\.(\w+_case)\b", doc))
    assert len(refs) >= 6
    for mod, fn in refs:
        assert hasattr(importlib.import_module(f"suspkin.dynamics.{mod}"), fn), f"{mod}.{fn}"
    for fn in ("compliance_case", "twist_case", "steering_case", "quarter_car_case", "road_psd_case", "aero_case"):
        assert ("validation_vehicle", fn) in refs
