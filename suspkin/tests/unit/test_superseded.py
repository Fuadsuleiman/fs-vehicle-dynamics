"""A table computed for a geometry the car no longer has is stopped, not finished: nobody reads it (the page drops a
table of an older generation), and finishing it only takes the processor from the table of the geometry on screen.
Opening cars or moving points in quick succession used to leave minutes of such work running in the engine."""
from __future__ import annotations

import shutil
import threading
import time
from pathlib import Path

import pytest

from suspkin.server.http import App
from suspkin.server.session import Superseded

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    car = tmp_path / "car"
    car.mkdir()
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, car / f)
    a = App("t")
    a.route("POST", "/api/open", {"path": str(car / "project.yaml")})
    return a


@pytest.mark.parametrize("which", ["bump", "roll"])
def test_a_table_of_an_earlier_geometry_is_stopped_when_the_geometry_changes(app, which):
    s = app.session
    started, out = threading.Event(), {}

    def progress(fraction, label):
        started.set()

    def work():
        t0 = time.perf_counter()
        try:
            if which == "bump":
                s.table("bump", "front", 0.0, -30.0, 30.0, 0.25, progress)
            else:
                s.roll_table(0.0, -3.0, 3.0, 0.05, progress)
            out["result"] = "finished"
        except Superseded as exc:
            out["result"] = "stopped"
            out["message"] = str(exc)
        out["seconds"] = time.perf_counter() - t0

    th = threading.Thread(target=work)
    th.start()
    assert started.wait(60), "the table never started"
    gen = s.generation
    # the geometry changes while the table is being computed: a hardpoint is moved
    model = app.route("GET", "/api/model", {})
    xyz = list(model["axles"]["front"]["points"]["UBJ"]["xyz"])
    xyz[2] += 1.0
    app.route("POST", "/api/edit", {"axle": "front", "key": "UBJ", "xyz": xyz})
    assert s.generation > gen
    th.join(30)
    assert not th.is_alive(), "the table of the old geometry was still being computed 30 s after the edit"
    assert out["result"] == "stopped" and "earlier geometry" in out["message"]
    # the table of the geometry the car has now is computed as usual, and kept
    t = s.table("bump", "front", 0.0, -5.0, 5.0, 1.0)
    assert t["generation"] == s.generation and t["rows"] == 11
    assert s.table("bump", "front", 0.0, -5.0, 5.0, 1.0) is t


def test_the_server_answers_a_stopped_table_with_409_and_writes_no_warning(monkeypatch, tmp_path):
    import json
    import urllib.error
    import urllib.request
    from suspkin.app import logs
    from suspkin.server.http import start_in_thread
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    httpd, app, port = start_in_thread("tok")
    try:
        warned = []
        monkeypatch.setattr(logs, "request", lambda method, path, status, seconds, error="": warned.append((path, status)))

        def call(path, body):
            req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=json.dumps(body).encode(), method="POST",
                                         headers={"X-Suspkin-Token": "tok", "Content-Type": "application/json"})
            try:
                with urllib.request.urlopen(req, timeout=120) as r:
                    return r.status, json.loads(r.read())
            except urllib.error.HTTPError as e:
                return e.code, json.loads(e.read())
        assert call("/api/open", {"example": "generic_fs_car"})[0] == 200

        def stale(*a, **k):
            raise Superseded("this table was for an earlier geometry of the car and is no longer needed")
        monkeypatch.setattr(app.session, "table", stale)
        status, body = call("/api/table", {"kind": "bump", "axle": "front"})
        assert status == 409 and body["kind"] == "Superseded" and "earlier geometry" in body["error"]
        assert ("/api/table", 409) not in warned and not any(st >= 400 for _p, st in warned)
    finally:
        httpd.shutdown()


# ------------------------------------------------------------------ a run's result is not lost at the last moment
class _FakeProcess:
    exitcode = 0

    def start(self):
        pass

    def is_alive(self):
        return False                                   # it has already ended when the engine first looks

    def join(self, timeout=None):
        pass

    def terminate(self):
        pass


def _fake_ctx(messages):
    import queue

    class Q:
        def __init__(self):
            self.n = 0

        def get(self, timeout=None):
            self.n += 1
            # nothing during the first wait; what the process sent just before it ended is there on the next read
            if self.n == 1 or self.n - 2 >= len(messages):
                raise queue.Empty
            return messages[self.n - 2]

    class Ctx:
        def Queue(self):
            return Q()

        def Process(self, **kwargs):
            return _FakeProcess()
    return Ctx()


def test_a_run_that_ended_just_after_sending_its_result_is_not_called_lost(monkeypatch):
    """The engine waits 0.1 s for a message from the simulation process, then looks whether it is alive. A process
    that sent its result and ended between the two was reported as "ended unexpectedly (exit code 0)" and the
    finished run was thrown away (seen under load, when the waiting thread is held up)."""
    from suspkin.server.sim import Job
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    app = App("t")
    sim = app.sim
    seen = []
    monkeypatch.setattr(sim, "_ctx", _fake_ctx([("p", 1.0, "done"), ("done", {"id": "run-1"})]))
    out = sim._spawn(Job("run", "a run"), {}, ".", {"kind": "skidpad"}, None, 10.0, "a run", lambda f, m: seen.append((f, m)))
    assert out == {"id": "run-1"} and seen == [(1.0, "done")]
    # an error the process sent last is the run's error, not "ended unexpectedly"
    monkeypatch.setattr(sim, "_ctx", _fake_ctx([("error", "GeometryRefused: the wheel axis is not a car's")]))
    with pytest.raises(RuntimeError, match="wheel axis"):
        sim._spawn(Job("run", "a run"), {}, ".", {"kind": "skidpad"}, None, 10.0, "a run", lambda f, m: None)
    # a process that ended without a word is still reported, with its exit code
    monkeypatch.setattr(sim, "_ctx", _fake_ctx([]))
    with pytest.raises(RuntimeError, match=r"ended unexpectedly \(exit code 0\)"):
        sim._spawn(Job("run", "a run"), {}, ".", {"kind": "skidpad"}, None, 10.0, "a run", lambda f, m: None)
