"""Camber, ride height and tyre pressure in the Setup lab and the lap time study (0.5.0). Camber and ride height are
not setup values: the server solves the open car's alignment adjusters for them (as an alignment sweep of the
Simulation does) and the lab drives the car on that geometry; the CG follows the body with the ride height. Tyre
pressure is a setup value, offered only with an MF 6.1 tyre file."""
from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from suspkin.server.http import App
from suspkin.server.session import SessionError

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"
MF61 = ROOT / "data" / "tyres" / "synthetic_generic_fs_mf61.tir"


@pytest.fixture(scope="module")
def app(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("labalign")
    car = tmp / "car"
    car.mkdir()
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, car / f)
    # no recovery copies from this module's engine; set for this module only (the recovery tests come later in the
    # same process and need the default back)
    mp = pytest.MonkeyPatch()
    mp.setenv("SUSPKIN_AUTOSAVE", "0")
    try:
        a = App("t")
        a.route("POST", "/api/open", {"path": str(car / "project.yaml")})
        yield a
    finally:
        mp.undo()


@pytest.fixture(scope="module")
def base(app):
    return app.route("POST", "/api/lab/solve", {"changes": {}, "n": 9})


def knob(state: dict, kid: str) -> dict | None:
    return next((k for k in state["knobs"] if k["id"] == kid), None)


def test_the_knobs_carry_the_cars_alignment(app):
    st = app.route("GET", "/api/lab/state", {})
    for kid, unit in (("camber_front", "deg"), ("camber_rear", "deg"), ("ride_front", "mm"), ("ride_rear", "mm")):
        k = knob(st, kid)
        assert k is not None and k["typed"] is True and k["unit"] == unit and k["group"] == "alignment"
        assert k["min"] <= k["value"] <= k["max"]
    # the example car is drawn at zero camber and at its design ride height
    assert knob(st, "camber_front")["value"] == pytest.approx(0.0, abs=0.01)
    assert knob(st, "ride_front")["value"] == pytest.approx(0.0, abs=0.01)
    # its tyre file has no pressure terms: no pressure knob, and the state says why
    assert knob(st, "pressure") is None
    assert any("inflation pressure terms" in n for n in st["typed_notes"])


def test_a_camber_knob_sets_the_camber_the_wheels_run_at(app, base):
    r = app.route("POST", "/api/lab/solve", {"changes": {"camber_front": -2.0}, "n": 9})
    # straight ahead, the inclination of each wheel (left wheel: + = top leaning in, so -camber)
    c0, c1 = base["points"][0]["camber_deg"], r["points"][0]["camber_deg"]
    assert c1[0] - c0[0] == pytest.approx(2.0, abs=0.02)
    assert c1[1] - c0[1] == pytest.approx(-2.0, abs=0.02)
    assert c1[2] == pytest.approx(c0[2], abs=0.02) and c1[3] == pytest.approx(c0[3], abs=0.02)
    assert "front camber shims" in r["alignment"]
    assert any("static toe and Ackermann are not in it" in n for n in r["notes"])
    # negative camber on the front axle gives the front more grip: the balance moves towards oversteer
    assert r["kpi"]["understeer_gradient_deg_per_g"] < base["kpi"]["understeer_gradient_deg_per_g"]
    assert "alignment" not in base


def test_the_cg_follows_the_body_with_the_ride_height(app, base):
    r = app.route("POST", "/api/lab/solve", {"changes": {"ride_front": -10.0, "ride_rear": -10.0}, "n": 9})
    d = app.route("GET", "/api/sim/setup", {})
    val = {f["key"]: f["value"] for f in d["fields"]}
    M = float(val["mass.total_kg"])
    unsprung = 2.0 * float(val["mass.unsprung_kg.0"]) + 2.0 * float(val["mass.unsprung_kg.1"])
    want = base["cg_height_m"] - 0.010 * (M - unsprung) / M
    assert r["cg_height_m"] == pytest.approx(want, abs=2e-4)
    assert r["cg_height_m"] < base["cg_height_m"] - 0.005
    assert any("CG is" in n and "lower" in n for n in r["notes"])
    assert "rod" in r["alignment"]
    # a lower CG transfers less load: more lateral grip
    assert r["kpi"]["ay_max_g"] > base["kpi"]["ay_max_g"]
    # only the front lowered: the CG moves by the front's share of the sprung mass
    rf = app.route("POST", "/api/lab/solve", {"changes": {"ride_front": -10.0}, "n": 9})
    assert base["cg_height_m"] - 0.010 < rf["cg_height_m"] < base["cg_height_m"] - 0.002
    # a CG height typed in the lab is the height before the ride height change
    rc = app.route("POST", "/api/lab/solve", {"changes": {"ride_front": -10.0, "ride_rear": -10.0, "cg_height": 300.0}, "n": 9})
    assert rc["cg_height_m"] == pytest.approx(0.300 - 0.010 * (M - unsprung) / M, abs=2e-4)


def test_out_of_reach_and_out_of_range_are_said_in_words(app):
    with pytest.raises(SessionError, match="Front static camber must be between"):
        app.route("POST", "/api/lab/solve", {"changes": {"camber_front": -12.0}})
    with pytest.raises(SessionError, match="unknown setup knob"):
        app.route("POST", "/api/lab/solve", {"changes": {"toe_front": 0.1}})
    with pytest.raises(SessionError, match="no inflation pressure terms"):
        app.route("POST", "/api/lab/solve", {"changes": {"pressure": 90.0}})


def test_the_alignment_helper_solves_both_axles_together(app):
    kv = app._kin_alignment_many({"front.camber_deg": -1.5, "rear.camber_deg": -1.0, "front.ride_height_mm": -5.0})
    assert kv["edits"]["front"] and kv["edits"]["rear"]
    assert kv["ride_delta_mm"]["front"] == pytest.approx(-5.0, abs=0.01)
    assert abs(kv["ride_delta_mm"].get("rear", 0.0)) < 1.0          # camber shims move the ride height a little
    one = app._kin_alignment("front", "camber_deg", -1.5)           # the sweep's single value still works
    assert one["edits"]["front"] and "front camber_deg -1.5" in one["alignment"]["setup"]
    with pytest.raises(SessionError, match="front|rear"):
        app._kin_alignment_many({"middle.camber_deg": 1.0})


def test_the_lap_time_study_steps_camber_and_ride_height(app):
    info = app.route("GET", "/api/quick/info", {})
    ids = {s["id"]: s for s in info["steps"]}
    assert ids["camber_front"]["typed"] is True and ids["ride_rear"]["unit"] == "mm" and "pressure" in ids
    r = app.route("POST", "/api/quick/sensitivity", {"pct": 100, "steps": ["camber_front", "ride_rear", "pressure"]})
    rows = {x["id"]: x for x in r["rows"]}
    for kid in ("camber_front", "ride_rear"):
        assert "error" not in rows[kid], rows[kid]
        assert all(abs(v) < 5.0 for v in rows[kid]["dt"].values())
        assert any(abs(v) > 1e-4 for v in rows[kid]["dt"].values())
    # more negative front camber is faster on the skidpad of this car; a lower rear is not slower
    assert rows["camber_front"]["dt"]["skidpad"] < 0
    assert rows["ride_rear"]["dt"]["skidpad"] <= 1e-3
    # no pressure terms in the tyre file: the pressure row says why it has no number
    assert "no inflation pressure terms" in rows["pressure"]["error"]
    # the events of a setup with camber: timed on that alignment, and said so
    ev = app.route("POST", "/api/quick/events", {"pct": 100, "changes": {"camber_front": -2.0}})
    ev0 = app.route("POST", "/api/quick/events", {"pct": 100, "changes": {}})
    assert ev["events"]["skidpad"]["time_s"] < ev0["events"]["skidpad"]["time_s"]
    assert any("Alignment for this setup" in n for n in ev["notes"])


def test_pressure_is_a_knob_with_an_mf61_tyre(app):
    app.route("POST", "/api/sim/tyre", {"path": str(MF61)})
    try:
        st = app.route("GET", "/api/lab/state", {})
        k = knob(st, "pressure")
        assert k is not None and k["typed"] is True and k["unit"] == "kPa" and k["group"] == "tyre"
        assert k["min"] < k["value"] < k["max"]
        assert not any("inflation pressure terms" in n for n in st["typed_notes"])
        r0 = app.route("POST", "/api/lab/solve", {"changes": {}, "n": 9})
        r1 = app.route("POST", "/api/lab/solve", {"changes": {"pressure": k["value"] + 20.0}, "n": 9})
        assert r1["kpi"]["ay_max_g"] != pytest.approx(r0["kpi"]["ay_max_g"], abs=1e-5)
        # sent to the Simulation tab, the pressure is the setup's value there
        sent = app.route("POST", "/api/lab/apply", {"changes": {"pressure": k["value"] + 20.0, "camber_front": -1.0}})
        assert sent["changed"] == ["tyre.pressure_kPa"]              # camber is the car's alignment, not a setup value
        d = app.route("GET", "/api/sim/setup", {})
        assert next(f for f in d["fields"] if f["key"] == "tyre.pressure_kPa")["value"] == pytest.approx(k["value"] + 20.0)
        s = app.route("POST", "/api/quick/sensitivity", {"pct": 100, "steps": ["pressure"]})
        assert "error" not in s["rows"][0] and "skidpad" in s["rows"][0]["dt"]
    finally:
        app.route("POST", "/api/sim/setup", {"reset": True})


def test_the_study_takes_typed_step_sizes_and_extra_steps(app):
    r = app.route("POST", "/api/quick/sensitivity", {"pct": 100, "steps": ["mass"], "extra_steps": ["camber_front", "mass"],
                                                      "step_sizes": {"camber_front": -1.0}})
    rows = {x["id"]: x for x in r["rows"]}
    assert set(rows) == {"mass", "camber_front"}                    # each once
    assert rows["camber_front"]["step"] == -1.0 and rows["mass"]["step"] == 10.0
    half = app.route("POST", "/api/quick/sensitivity", {"pct": 100, "steps": ["camber_front"]})["rows"][0]
    # twice the step: more than the default step's gain on the skidpad, in the same direction
    assert rows["camber_front"]["dt"]["skidpad"] < half["dt"]["skidpad"] < 0
    with pytest.raises(SessionError, match="step_sizes"):
        app.route("POST", "/api/quick/sensitivity", {"step_sizes": {"mass": 5.0}})
    with pytest.raises(SessionError, match="extra_steps"):
        app.route("POST", "/api/quick/sensitivity", {"extra_steps": "camber_front"})
    zero = app.route("POST", "/api/quick/sensitivity", {"pct": 100, "steps": ["camber_front"], "step_sizes": {"camber_front": 0.0}})
    assert "must not be 0" in zero["rows"][0]["error"]
