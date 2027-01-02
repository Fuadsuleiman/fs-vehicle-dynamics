"""Handling manoeuvres (``dynamics.manoeuvres``): the courses against the standard's dimensions, the frequency
response estimate against a system with a known answer, and each manoeuvre run on the example car with its numbers
checked against the physics they stand for."""
from __future__ import annotations

import math
import tempfile
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.dynamics import manoeuvres as mv
from suspkin.dynamics.model import G
from suspkin.dynamics.runs import compare, load_run
from suspkin.dynamics.sweep import run_one, track_from_spec

ROOT = Path(__file__).resolve().parents[2]
SETUP = ROOT / "data" / "examples" / "generic_fs_car" / "dynamics" / "baseline.yaml"


@pytest.fixture(scope="module")
def raw():
    p = SETUP if SETUP.is_file() else next((ROOT / "data" / "examples" / "generic_fs_car" / "dynamics").glob("*.yaml"))
    return yaml.safe_load(p.read_text(encoding="utf-8")), str(p.parent)


@pytest.fixture(scope="module")
def store():
    with tempfile.TemporaryDirectory() as d:
        yield d


def drive(raw, store, spec):
    r = run_one(raw[0], raw[1], spec, store=store, loads=False)
    run, _doc = load_run(store, r["id"])
    return r, run, run.summary["manoeuvre"]


def kpi(m, kid):
    return next(k["value"] for k in m["kpis"] if k["id"] == kid)


# ------------------------------------------------------------------------------------------------- courses

def test_lane_change_course_is_iso_3888_2_for_the_cars_width():
    c = mv.lane_change_course(1.40)
    sec = c["sections"]
    assert [round(s["x1"] - s["x0"], 2) for s in sec] == [12.0, 13.5, 11.0, 12.5, 12.0]
    assert sec[0]["width_m"] == pytest.approx(1.1 * 1.40 + 0.25)
    assert sec[2]["width_m"] == pytest.approx(1.40 + 1.0)
    assert sec[4]["width_m"] == pytest.approx(3.0)                  # 1.3 w + 0.25 = 2.07, but never under 3 m
    assert mv.lane_change_course(2.2)["sections"][4]["width_m"] == pytest.approx(1.3 * 2.2 + 0.25)
    # the offset lane's near edge is 1 m beyond the entry lane's far edge
    near = sec[2]["centre_m"] - 0.5 * sec[2]["width_m"]
    far = sec[0]["centre_m"] + 0.5 * sec[0]["width_m"]
    assert near - far == pytest.approx(1.0)
    assert c["length_m"] == pytest.approx(61.0)


def test_the_lane_change_line_stays_clear_of_every_cone():
    t = track_from_spec({"kind": "lane_change", "speed": 15.0, "car_width_m": 1.40})
    c = t.info["course"]
    half = 0.70
    for s in c["sections"]:
        if s["width_m"] is None:
            continue
        m = (t.x >= s["x0"]) & (t.x <= s["x1"])
        room = 0.5 * s["width_m"] - half - np.abs(t.y[m] - s["centre_m"])
        assert room.min() >= mv.LANE_MARGIN_M - 0.02, s["name"]
    # it does change lane: all of the offset in the middle, back near the entry line at the end
    assert t.y.max() > c["offset_m"] - 0.6
    assert abs(t.y[-1]) < 1.0
    assert len(t.info["cones"]) >= 24 and t.start["speed"] == 15.0
    # the lanes are the track's edges: half a lane width either side inside the entry lane
    i = int(np.argmin(np.abs(t.x - 6.0)))
    assert t.hw_left[i] + t.hw_right[i] == pytest.approx(c["sections"][0]["width_m"], abs=0.02)


def test_the_slalom_line_passes_each_cone_on_its_side():
    spec = {"kind": "slalom", "speed": 11.0, "spacing_m": 9.0, "cones": 6, "room_m": 0.35, "car_width_m": 1.40}
    t = track_from_spec(spec)
    lay = t.info["layout"]
    assert lay["cone_x"][1] - lay["cone_x"][0] == pytest.approx(9.0) and len(lay["cone_x"]) == 6
    for cx, side in zip(lay["cone_x"], lay["side"]):
        y = float(np.interp(cx, t.x, t.y))
        sg = 1.0 if side == "left" else -1.0
        assert sg * y >= 0.70 + 0.35 - 0.03                          # the car's side 0.35 m clear of the cone
        assert sg * y < 0.70 + 0.35 + 0.25                           # and no wider than it needs
    assert lay["side"][:3] == ["left", "right", "left"]


def test_fields_are_checked_in_words():
    with pytest.raises(mv.ManoeuvreError, match="cone spacing must be between 5 and 30 m"):
        track_from_spec({"kind": "slalom", "spacing_m": 2.0})
    with pytest.raises(mv.ManoeuvreError, match="higher frequency"):
        track_from_spec({"kind": "freq_steer", "f0_Hz": 2.0, "f1_Hz": 1.0})
    with pytest.raises(mv.ManoeuvreError, match="must be a number"):
        track_from_spec({"kind": "lane_change", "speed": "fast"})
    assert mv.turn_speed({"radius_m": 30.0, "ay_g": 1.0}, "brake_in_turn") == pytest.approx(math.sqrt(G * 30.0))


# ------------------------------------------------------------------------------------------------- the estimate

def test_frequency_response_recovers_a_known_system():
    # a first-order lag K / (1 + s/w0) driven by the sweep itself: gain and phase are known at every frequency
    K, f_c = 3.0, 1.5
    ch = mv.Chirp(1.0, 0.25, 6.0, 30.0)
    dt = 0.01
    t = np.arange(0.0, ch.t0 + ch.T + 1.0, dt)
    u = np.array([ch(x) for x in t])
    y = np.zeros_like(u)
    w0 = 2 * math.pi * f_c
    for i in range(1, len(t)):                       # exact discretisation for a piecewise-constant input
        a = math.exp(-w0 * dt)
        y[i] = a * y[i - 1] + K * (1 - a) * u[i - 1]
    f = np.array([0.4, 0.8, 1.5, 3.0, 5.0])
    g, ph, coh = mv.frequency_response(t, u, y, f)
    want_g = K / np.sqrt(1 + (f / f_c) ** 2)
    # the half-sample hold of the discretisation adds a lag of 180 f dt degrees
    want_ph = -np.degrees(np.arctan(f / f_c)) - 180.0 * f * dt
    assert g == pytest.approx(want_g, rel=0.03)
    assert ph == pytest.approx(want_ph, abs=2.5)
    assert coh.min() > 0.98
    assert ch.frequency(ch.t0) == pytest.approx(0.25) and ch.frequency(ch.t0 + ch.T) == pytest.approx(6.0)
    assert ch(0.5) == 0.0 and ch(ch.t0 + ch.T + 0.1) == 0.0


# ------------------------------------------------------------------------------------------------- the runs

def test_steering_frequency_response_of_the_example_car(raw, store):
    r, run, m = drive(raw, store, {"kind": "freq_steer", "speed": 15.0, "rack_mm": 1.5, "duration_s": 20.0})
    assert r["status"] == "completed" and m["label"] == "Steering frequency response"
    L = 1.55
    g0 = kpi(m, "yaw_gain")
    # near the kinematic gain V / L (deg/s per deg), a little under it for an understeering car
    assert 0.8 * 15.0 / L < g0 < 1.15 * 15.0 / L
    # lateral acceleration gain is the yaw gain times V (a steady turn): g per deg
    assert kpi(m, "ay_gain") == pytest.approx(math.radians(g0) * 15.0 / G, rel=0.06)
    assert -40.0 < kpi(m, "yaw_lag_1Hz") < -3.0                      # a lag, of a small light car
    assert kpi(m, "ay_lag_1Hz") < 0 and kpi(m, "ay_delay") == pytest.approx(-kpi(m, "ay_lag_1Hz") / 360 * 1000, abs=1)
    assert kpi(m, "coherence") > 0.9 and kpi(m, "ay_peak") < 0.6
    frf = m["frf"]
    assert len(frf["f_Hz"]) == len(frf["yaw_rate"]["gain"]) == 30
    assert frf["yaw_rate"]["gain"][-1] < frf["yaw_rate"]["gain"][0]  # the gain falls off with frequency
    assert all(a >= b - 1.0 for a, b in zip(frf["yaw_rate"]["phase_deg"], frf["yaw_rate"]["phase_deg"][1:]))
    assert m["fields"]["speed"] == 15.0


def test_brake_in_a_turn_and_lift_off(raw, store):
    rb, run_b, mb = drive(raw, store, {"kind": "brake_in_turn", "radius_m": 30.0, "ay_g": 0.9, "decel_g": 0.5})
    assert rb["status"] == "completed"
    v0 = math.sqrt(0.9 * G * 30.0) * 3.6
    assert kpi(mb, "speed0") == pytest.approx(v0, rel=0.03)
    assert kpi(mb, "ay0") == pytest.approx(0.9, abs=0.06)
    assert kpi(mb, "decel") == pytest.approx(0.5, abs=0.08)           # the held pedal gives the wanted deceleration
    assert 0.0 < kpi(mb, "pedal") < 1.0
    assert 0.5 < kpi(mb, "yaw_ratio_1s") < 2.0
    # the rack is held from the brake on, and the brake is on
    t = np.asarray(run_b.channels["time"])
    after = t > mb["t0"] + 0.2
    assert np.ptp(np.asarray(run_b.channels["rack"])[after]) < 1e-6
    assert np.asarray(run_b.channels["brake"])[after].min() > 0.01
    assert np.asarray(run_b.channels["speed"])[-1] < 0.75 * v0

    rl, run_l, ml = drive(raw, store, {"kind": "lift_off", "radius_m": 30.0, "ay_g": 0.9})
    assert rl["status"] == "completed"
    after = np.asarray(run_l.channels["time"]) > ml["t0"] + 0.2
    assert np.asarray(run_l.channels["throttle"])[after].max() == 0.0
    assert np.asarray(run_l.channels["brake"])[after].max() == 0.0
    # drag and rolling resistance alone: a small deceleration, far less than the brake's, and a smaller answer
    assert 0.02 < kpi(ml, "decel") < 0.25
    assert abs(kpi(ml, "yaw_ratio_1s") - 1.0) < abs(kpi(mb, "yaw_ratio_1s") - 1.0) + 0.02
    assert any("coast regeneration is not modelled" in n for n in ml["notes"])
    # two runs of one manoeuvre compare by its numbers
    c = compare(store, [rb["id"], rl["id"]], channels=("speed",), x="time")
    assert any(k["key"] == "manoeuvre.yaw_ratio_1s" and len(k["values"]) == 2 for k in c["kpis"])


def test_double_lane_change_and_slalom(raw, store):
    r, run, m = drive(raw, store, {"kind": "lane_change", "speed": 15.0})
    assert r["status"] == "completed"
    assert kpi(m, "cones") == 0.0 and kpi(m, "room") > 0.0           # clean at 54 km/h
    assert kpi(m, "line_error") < 0.12                                # the driver holds the laid line
    assert 0.4 < kpi(m, "ay_peak") < 1.2
    assert kpi(m, "time") == pytest.approx(61.0 / 15.0, rel=0.05)     # the course's length at the held speed
    assert kpi(m, "speed_min") > 0.97 * 54.0
    assert any("ISO 3888-2" in n for n in m["notes"]) and any(n.startswith("Clean") for n in m["notes"])
    assert len(m["cones"]) >= 24

    rs, run_s, ms = drive(raw, store, {"kind": "slalom", "speed": 11.0, "spacing_m": 9.0, "cones": 6})
    assert rs["status"] == "completed"
    assert kpi(ms, "steer_f") == pytest.approx(11.0 / 18.0, rel=0.03)
    assert kpi(ms, "cones") == 0.0 and kpi(ms, "room") > 0.0
    assert 0.0 < kpi(ms, "yaw_lag") < 150.0                           # the yaw rate follows the steering
    assert kpi(ms, "ay_peak") > kpi(m, "ay_peak")                     # the slalom asks more of the car here
    # far too fast for 9 m: the car cannot hold the line, and the result says so
    rf, _run_f, mf = drive(raw, store, {"kind": "slalom", "speed": 20.0, "spacing_m": 9.0, "cones": 6})
    assert kpi(mf, "cones") >= 1.0 or rf["status"] == "spun"
    assert any("touched" in n or "spun" in n or "ended inside" in n for n in mf["notes"])
