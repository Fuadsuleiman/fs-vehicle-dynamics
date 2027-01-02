"""Undo of Simulation setup changes: a change answers with the id of the state it replaced, and ``restore`` goes back
to it exactly, so the unsaved mark follows; the Setup lab's "send to Simulation" is one such change."""
from __future__ import annotations

import copy
import shutil
from pathlib import Path

import pytest

from suspkin.server.http import App
from suspkin.server.session import SessionError

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_RECENT", str(tmp_path / "recent.json"))
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    car = tmp_path / "car"
    car.mkdir()
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, car / f)
    a = App("t")
    a.route("POST", "/api/open", {"path": str(car / "project.yaml")})
    return a


def value(desc: dict, key: str):
    return next(f for f in desc["fields"] if f["key"] == key)["value"]


def source(desc: dict, key: str):
    return next(f for f in desc["fields"] if f["key"] == key)["source"]


def test_a_change_is_undone_and_redone_exactly(app):
    d0 = app.route("GET", "/api/sim/setup", {})
    key = "mass.total_kg"
    m0, src0 = value(d0, key), source(d0, key)
    raw0 = copy.deepcopy(app.sim.raw)
    assert app.dirty()["simulation"] is False

    d1 = app.route("POST", "/api/sim/setup", {"changes": {key: m0 + 25.0}})
    assert value(d1, key) == pytest.approx(m0 + 25.0)
    assert isinstance(d1["undo"], int)
    assert app.dirty()["simulation"] is True

    # undo: the value, where it came from and the unsaved mark are all as before the change
    d2 = app.route("POST", "/api/sim/setup", {"restore": d1["undo"]})
    assert value(d2, key) == pytest.approx(m0)
    assert source(d2, key) == src0
    assert app.sim.raw == raw0
    assert app.dirty()["simulation"] is False

    # redo: the id the undo answered with is the way forward again
    d3 = app.route("POST", "/api/sim/setup", {"restore": d2["undo"]})
    assert value(d3, key) == pytest.approx(m0 + 25.0)
    assert app.dirty()["simulation"] is True


def test_steps_are_undone_in_any_order_of_depth(app):
    d0 = app.route("GET", "/api/sim/setup", {})
    m0 = value(d0, "mass.total_kg")
    h0 = value(d0, "mass.cg_height_mm")
    a = app.route("POST", "/api/sim/setup", {"changes": {"mass.total_kg": m0 + 10}})
    b = app.route("POST", "/api/sim/setup", {"changes": {"mass.cg_height_mm": h0 + 15}})
    back1 = app.route("POST", "/api/sim/setup", {"restore": b["undo"]})
    assert value(back1, "mass.cg_height_mm") == pytest.approx(h0)
    assert value(back1, "mass.total_kg") == pytest.approx(m0 + 10)
    back2 = app.route("POST", "/api/sim/setup", {"restore": a["undo"]})
    assert value(back2, "mass.total_kg") == pytest.approx(m0)
    assert value(back2, "mass.cg_height_mm") == pytest.approx(h0)


def test_a_replaced_setup_refuses_its_old_states(app):
    d0 = app.route("GET", "/api/sim/setup", {})
    d1 = app.route("POST", "/api/sim/setup", {"changes": {"mass.total_kg": value(d0, "mass.total_kg") + 5}})
    app.route("POST", "/api/sim/setup", {"reset": True})
    with pytest.raises(SessionError, match="no longer be undone"):
        app.route("POST", "/api/sim/setup", {"restore": d1["undo"]})
    with pytest.raises(SessionError, match="no longer be undone"):
        app.route("POST", "/api/sim/setup", {"restore": "nonsense"})
    with pytest.raises(SessionError, match="no longer be undone"):
        app.route("POST", "/api/sim/setup", {"restore": 99999})


def test_only_the_last_sixty_states_are_kept(app):
    d0 = app.route("GET", "/api/sim/setup", {})
    m0 = value(d0, "mass.total_kg")
    first = None
    for i in range(65):
        d = app.route("POST", "/api/sim/setup", {"changes": {"mass.total_kg": m0 + 1 + i}})
        first = first if first is not None else d["undo"]
    assert len(app.sim._snaps) == 60
    with pytest.raises(SessionError, match="no longer be undone"):
        app.route("POST", "/api/sim/setup", {"restore": first})


def test_the_lab_sending_a_setup_is_one_undo_step(app):
    d0 = app.route("GET", "/api/sim/setup", {})
    st = app.route("GET", "/api/lab/state", {})
    knob = next(k for k in st["knobs"] if k["id"] == "spring_front")
    k0 = value(d0, "springs.front.rate_N_per_mm")
    r = app.route("POST", "/api/lab/apply", {"changes": {"spring_front": knob["value"] + 2 * knob["step"]}})
    assert "springs.front.rate_N_per_mm" in r["changed"]
    assert isinstance(r["undo"], int)
    d1 = app.route("GET", "/api/sim/setup", {})
    assert value(d1, "springs.front.rate_N_per_mm") != pytest.approx(k0)
    d2 = app.route("POST", "/api/sim/setup", {"restore": r["undo"]})
    assert value(d2, "springs.front.rate_N_per_mm") == pytest.approx(k0)
    # nothing to send: no step
    assert app.route("POST", "/api/lab/apply", {"changes": {}})["undo"] is None


def test_every_description_of_the_setup_says_which_state_it_is(monkeypatch):
    """Answers reach the page in any order: each carries the session and a revision that rises with every change, so
    the page can drop a read that was made before a change and arrives after it."""
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    app = App("t")
    a = app.route("GET", "/api/sim/setup", {})
    assert isinstance(a["rev"], int) and isinstance(a["session"], str) and a["session"]
    again = app.route("GET", "/api/sim/setup", {})
    assert again["rev"] == a["rev"] and again["session"] == a["session"]          # a read is not a new state
    b = app.route("POST", "/api/sim/setup", {"changes": {"springs.front.rate_N_per_mm": 51.0}})
    assert b["rev"] > a["rev"]
    # a description made from the state before the change is older than the change's answer, whenever it arrives
    stale = app.sim.describe(app.sim.setup(), rev=a["rev"])
    assert stale["rev"] < b["rev"]
    c = app.route("POST", "/api/sim/setup", {"restore": b["undo"]})
    assert c["rev"] > b["rev"]                                                    # undo is a new state too
    d = app.route("POST", "/api/sim/setup", {"reset": True})
    assert d["rev"] > c["rev"] and d["session"] == a["session"]
