"""Autosave and crash recovery (``suspkin.app.recovery``): the unsaved work is copied to a file a moment after each
change, survives the loss of the engine process, and is put back on top of the car's files in a new one."""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np
import pytest

from suspkin.app import recovery
from suspkin.server.http import App

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"


def copy_car(dst: Path) -> Path:
    dst.mkdir(parents=True, exist_ok=True)
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, dst / f)
    return dst / "project.yaml"


@pytest.fixture
def rec(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_RECOVERY", str(tmp_path / "recovery"))
    monkeypatch.setenv("SUSPKIN_AUTOSAVE_DELAY_S", "0")          # a change is copied at once
    monkeypatch.setenv("SUSPKIN_RECENT", str(tmp_path / "recent.json"))
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    return tmp_path / "recovery"


def post(app: App, path: str, body: dict) -> dict:
    """A POST as the server makes it: the route, then the recovery copy follows the change."""
    out = app.route("POST", path, body)
    if not path.startswith(("/api/recovery/", "/api/save", "/api/sim/save")):
        app.autosave.mark()
    return out


def points(app: App, axle: str = "front") -> dict[str, list[float]]:
    """The editable chassis-side points of an axle (reference frame, mm)."""
    pts = app.session.describe()["axles"][axle]["points"]
    return {k: [float(x) for x in v["xyz"]] for k, v in sorted(pts.items()) if v["editable"] and v["kind"] == "inboard"}


def a_point(app: App, axle: str = "front") -> tuple[str, list[float]]:
    return next(iter(points(app, axle).items()))


def unsaved_work(app: App) -> dict:
    """Edits of every kind the app counts as unsaved; returns what was set."""
    key, xyz = a_point(app)
    moved = [xyz[0] + 3.0, xyz[1] - 2.0, xyz[2] + 1.5]
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": moved})
    post(app, "/api/car_data", {"values": {"spring_rate_front": 41.5}})
    post(app, "/api/alignment", {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 1.0}})
    post(app, "/api/ground", {"action": "points", "points": [{"name": "Skid plate", "kind": "chassis",
                                                               "xyz": [300.0, 0.0, 42.0]}]})
    app.route("GET", "/api/sim/setup", {})
    post(app, "/api/sim/setup", {"changes": {"mass.total_kg": 301.5}})
    return {"key": key, "moved": moved}


def test_nothing_unsaved_writes_nothing(rec, tmp_path):
    app = App("t")
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "car"))})
    assert recovery.take(app) is None and not list(rec.glob("*.json")) and recovery.pending() == []
    assert app.route("GET", "/api/recovery", {}) == {"pending": [], "open": None}


def test_every_kind_of_unsaved_work_comes_back_in_a_new_engine(rec, tmp_path):
    pp = copy_car(tmp_path / "car")
    before = {f.name: f.read_bytes() for f in pp.parent.glob("*.yaml")}
    app = App("t")
    post(app, "/api/open", {"path": str(pp)})
    did = unsaved_work(app)
    assert app.dirty() == {"kinematics": True, "simulation": True, "any": True, "name": app.session.project.name}
    files = list(rec.glob("*.json"))
    assert len(files) == 1
    snap = json.loads(files[0].read_text(encoding="utf-8"))
    assert snap["schema"] == recovery.SCHEMA and snap["edits"]["front"][did["key"]] == pytest.approx(did["moved"])
    # the car's own files are untouched: the copy says what changed on top of them
    assert {f.name: f.read_bytes() for f in pp.parent.glob("*.yaml")} == before
    cam = app.session.solve("FL", 0.0)["readouts"]["camber_deg"]
    sim_mass = app.sim.raw["mass"]["total_kg"]
    ground = app.session.project.ground_clearance
    align = app.session.alignment

    # the engine is gone (a crash, a power cut): a new one finds the copy and offers it
    app2 = App("t")
    p = app2.route("GET", "/api/recovery", {})["pending"]
    assert len(p) == 1 and p[0]["name"] == snap["car"]["name"] and p[0]["files_present"] and not p[0]["files_changed"]
    assert p[0]["what"] == ["1 hardpoint move", "car data, alignment and ground clearance points",
                            "the simulation setup"]
    # opening the car the usual way says a copy is waiting, and changes nothing
    opened = post(app2, "/api/open", {"path": str(pp)})
    assert opened["recovery"]["id"] == p[0]["id"] and not app2.dirty()["any"]
    assert len(list(rec.glob("*.json"))) == 1

    out = post(app2, "/api/recovery/apply", {"id": p[0]["id"]})
    assert out["restored"] == p[0]["what"] and out["skipped"] == []
    assert out["dirty"]["kinematics"] and out["dirty"]["simulation"]
    s2 = app2.session
    assert s2.edits["front"][did["key"]] == pytest.approx(did["moved"])
    assert s2.project.vehicle == app.session.project.vehicle and "41.5" in json.dumps(s2.project.vehicle)
    assert s2.alignment == align and s2.project.ground_clearance == ground
    assert s2.solve("FL", 0.0)["readouts"]["camber_deg"] == pytest.approx(cam, abs=1e-9)
    assert app2.sim.raw["mass"]["total_kg"] == pytest.approx(sim_mass) == pytest.approx(301.5)
    assert out["model"]["axles"]["front"]["points"][did["key"]]["xyz"] == pytest.approx(did["moved"])
    # still unsaved, so the copy stays until the work is saved
    assert len(list(rec.glob("*.json"))) == 1
    post(app2, "/api/save", {})
    assert not app2.dirty()["any"] and not list(rec.glob("*.json"))
    # and the saved files now hold it
    app3 = App("t")
    m = post(app3, "/api/open", {"path": str(pp)})
    assert m["recovery"] is None
    assert m["axles"]["front"]["points"][did["key"]]["xyz"] == pytest.approx(did["moved"], abs=1e-3)


def test_a_save_that_leaves_work_unsaved_keeps_the_copy_current(rec, tmp_path):
    pp = copy_car(tmp_path / "car")
    app = App("t")
    post(app, "/api/open", {"path": str(pp)})
    key, xyz = a_point(app)
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + 1.0, xyz[1], xyz[2]]})
    post(app, "/api/save", {})
    assert not list(rec.glob("*.json"))
    post(app, "/api/edit", {"axle": "rear", "key": a_point(app, "rear")[0],
                            "xyz": [a_point(app, "rear")[1][0] + 2.0, *a_point(app, "rear")[1][1:]]})
    snap = json.loads(next(rec.glob("*.json")).read_text(encoding="utf-8"))
    assert not snap["edits"]["front"] and len(snap["edits"]["rear"]) == 1


def test_choosing_to_lose_the_work_removes_the_copy(rec, tmp_path):
    app = App("t")
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "car"))})
    unsaved_work(app)
    assert len(list(rec.glob("*.json"))) == 1
    out = app.route("POST", "/api/recovery/discard", {})
    assert out == {"discarded": True, "pending": []} and not list(rec.glob("*.json"))
    # by id, from the start screen; an id that is not one is refused, a missing copy is not an error
    unsaved_work(app)
    rid = app.route("GET", "/api/recovery", {})["pending"][0]["id"]
    assert app.route("POST", "/api/recovery/discard", {"id": rid})["discarded"] is True
    assert app.route("POST", "/api/recovery/discard", {"id": rid})["discarded"] is False
    with pytest.raises(Exception, match="unknown recovery copy"):
        app.route("POST", "/api/recovery/discard", {"id": "../../etc/passwd"})
    with pytest.raises(Exception, match="unknown recovery copy"):
        app.route("POST", "/api/recovery/apply", {"id": "..\\x"})
    with pytest.raises(Exception, match="gone or cannot be read"):
        app.route("POST", "/api/recovery/apply", {"id": "0" * 20})


def test_the_copy_follows_the_last_change_and_one_car_has_one_copy(rec, tmp_path):
    app = App("t")
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "car"))})
    key, xyz = a_point(app)
    for dx in (1.0, 2.0, 3.0):
        post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + dx, xyz[1], xyz[2]]})
    files = list(rec.glob("*.json"))
    assert len(files) == 1
    assert json.loads(files[0].read_text(encoding="utf-8"))["edits"]["front"][key][0] == pytest.approx(xyz[0] + 3.0)
    # an edit undone back to the file's value leaves nothing unsaved: the copy is not rewritten with nothing in it,
    # and a second car gets a copy of its own
    stamp = files[0].stat().st_mtime_ns
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + 3.0, xyz[1], xyz[2]]})
    assert files[0].stat().st_mtime_ns == stamp                 # the same state is not written twice
    app.route("POST", "/api/recovery/discard", {})
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "car2"))})
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + 5.0, xyz[1], xyz[2]]})
    assert len(list(rec.glob("*.json"))) == 1 and list(rec.glob("*.json"))[0].name != files[0].name


def test_files_changed_since_and_moves_the_car_no_longer_takes(rec, tmp_path):
    pp = copy_car(tmp_path / "car")
    app = App("t")
    post(app, "/api/open", {"path": str(pp)})
    key, xyz = a_point(app)
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + 4.0, xyz[1], xyz[2]]})
    f = next(rec.glob("*.json"))
    snap = json.loads(f.read_text(encoding="utf-8"))
    # the copy also names a point the car does not have and a move that is not a position
    other = list(points(app))[1]
    snap["edits"]["front"]["NOT_A_POINT"] = [0.0, 0.0, 0.0]
    snap["edits"]["front"][other] = [1.0, 2.0]
    f.write_text(json.dumps(snap), encoding="utf-8")
    front = Path(snap["car"]["front"])
    front.write_text(front.read_text(encoding="utf-8") + "\n# touched\n", encoding="utf-8")
    app2 = App("t")
    row = app2.route("GET", "/api/recovery", {})["pending"][0]
    assert row["files_present"] and row["files_changed"]
    out = app2.route("POST", "/api/recovery/apply", {"id": row["id"]})
    assert out["restored"] == ["1 hardpoint move"]
    assert len(out["skipped"]) == 2 and any("NOT_A_POINT" in x for x in out["skipped"])
    assert app2.session.edits["front"] == {key: pytest.approx([xyz[0] + 4.0, xyz[1], xyz[2]])}
    # a car whose files are gone cannot be recovered, and says so
    shutil.rmtree(pp.parent)
    app3 = App("t")
    row = app3.route("GET", "/api/recovery", {})["pending"][0]
    assert row["files_present"] is False
    with pytest.raises(Exception, match="cannot be opened"):
        app3.route("POST", "/api/recovery/apply", {"id": row["id"]})


def test_the_setup_of_the_car_opened_before_is_not_this_cars_work(rec, tmp_path):
    app = App("t")
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "a"))})
    app.route("GET", "/api/sim/setup", {})
    post(app, "/api/sim/setup", {"changes": {"mass.total_kg": 333.0}})
    assert json.loads(next(rec.glob("*.json")).read_text(encoding="utf-8"))["simulation"]["raw"]["mass"]["total_kg"] == 333.0
    app.route("POST", "/api/recovery/discard", {})
    # another car is opened and edited before the Simulation is looked at again: its copy holds its move only
    post(app, "/api/open", {"path": str(copy_car(tmp_path / "b"))})
    key, xyz = a_point(app)
    post(app, "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + 1.0, xyz[1], xyz[2]]})
    snap = json.loads(next(rec.glob("*.json")).read_text(encoding="utf-8"))
    assert snap["simulation"] is None and snap["car"]["path"].endswith(str(Path("b") / "project.yaml"))


def test_the_delayed_writer_coalesces_a_burst(rec, tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_AUTOSAVE_DELAY_S", "0.3")
    app = App("t")
    app.route("POST", "/api/open", {"path": str(copy_car(tmp_path / "car"))})
    key, xyz = a_point(app)
    for dx in np.linspace(0.5, 5.0, 10):
        app.route("POST", "/api/edit", {"axle": "front", "key": key, "xyz": [xyz[0] + float(dx), xyz[1], xyz[2]]})
    writes = []
    import suspkin.app.saving as saving
    real = saving.write_atomic
    monkeypatch.setattr(saving, "write_atomic", lambda p, d: (writes.append(str(p)), real(p, d))[1])
    for _ in range(10):
        app.autosave.mark()                                     # ten changes in a burst: one write, a moment later
    assert not list(rec.glob("*.json")) and not writes
    import time
    for _ in range(60):
        if list(rec.glob("*.json")):
            break
        time.sleep(0.05)
    snap = json.loads(next(rec.glob("*.json")).read_text(encoding="utf-8"))
    assert snap["edits"]["front"][key][0] == pytest.approx(xyz[0] + 5.0) and len(writes) == 1
