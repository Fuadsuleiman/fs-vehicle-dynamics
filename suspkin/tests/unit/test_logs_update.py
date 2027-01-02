"""The engine's log file, the problem report bundle and the update check (``suspkin.app.logs``, ``suspkin.app.update``)."""
from __future__ import annotations

import http.server
import json
import logging
import shutil
import threading
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import pytest

from suspkin.app import logs, update
from suspkin.server.http import App, start_in_thread

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"


@pytest.fixture
def logdir(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_LOGS", str(tmp_path / "logs"))
    monkeypatch.setenv("SUSPKIN_RECOVERY", str(tmp_path / "recovery"))
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    for h in [h for h in logs.LOG.handlers if isinstance(h, logging.FileHandler)]:
        logs.LOG.removeHandler(h)
        h.close()
    monkeypatch.setitem(logs._state, "file", None)
    monkeypatch.setitem(logs._state, "ui", 0)
    f = logs.setup()
    assert f == tmp_path / "logs" / "engine.log"
    yield f
    for h in [h for h in logs.LOG.handlers if isinstance(h, logging.FileHandler)]:
        logs.LOG.removeHandler(h)
        h.close()


def text(f: Path) -> str:
    for h in logs.LOG.handlers:
        h.flush()
    return f.read_text(encoding="utf-8")


def test_the_log_keeps_failures_slow_requests_and_what_matters(logdir):
    assert "engine " in text(logdir) and "started: python" in text(logdir)
    logs.request("POST", "/api/open", 200, 0.42)
    logs.request("POST", "/api/solve", 200, 0.004)            # made many times a second: not kept
    logs.request("GET", "/api/model", 200, 0.01)              # a plain read: not kept
    logs.request("POST", "/api/solve", 200, 4.2)              # unless it is slow
    logs.request("POST", "/api/edit", 400, 0.01, "The edit was refused: no valid geometry")
    t = text(logdir)
    assert "POST /api/open 420 ms" in t and "POST /api/solve took 4.2 s" in t
    assert "POST /api/edit refused (400): The edit was refused: no valid geometry" in t
    assert "/api/model" not in t and "/api/solve 4 ms" not in t
    assert logs.from_page({"message": "TypeError: x is undefined", "where": "Lab.tsx:12", "stack": "at f\nat g"}) == {"logged": True}
    assert "page: TypeError: x is undefined (Lab.tsx:12)" in text(logdir) and "at g" in text(logdir)


def test_an_unexpected_error_is_logged_with_where_it_came_from(logdir, monkeypatch):
    httpd, app, port = start_in_thread("tok")
    try:
        def boom(method, path, body):
            raise RuntimeError("something nobody planned for")
        monkeypatch.setattr(app, "route", boom)
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/model", headers={"X-Suspkin-Token": "tok"})
        with pytest.raises(urllib.error.HTTPError) as ei:
            urllib.request.urlopen(req)
        assert ei.value.code == 500
    finally:
        httpd.shutdown()
    t = text(logdir)
    assert "unexpected error on GET /api/model" in t and "RuntimeError: something nobody planned for" in t
    assert "Traceback (most recent call last)" in t and "in boom" in t


def test_the_report_bundle_holds_the_logs_and_never_a_tyre_or_cad_file(logdir, tmp_path):
    car = tmp_path / "car"
    car.mkdir()
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, car / f)
    (car / "secret.tir").write_text("[MODEL]\nFITTYP = 61\nPDY1 = 9.99\n", encoding="utf-8")
    (car / "assembly.step").write_text("ISO-10303-21;", encoding="utf-8")
    app = App("t")
    app.route("POST", "/api/open", {"path": str(car / "project.yaml")})
    app.route("GET", "/api/sim/setup", {})
    app.sim.raw.setdefault("tyre", {})["file"] = str(car / "secret.tir")
    logs.request("POST", "/api/edit", 400, 0.01, "refused for the test")
    out = app.route("POST", "/api/problem_report", {"path": str(tmp_path / "out" / "report"), "note": "It froze when I pressed Run.",
                                                     "page": {"app": "0.5.0", "tab": "simulation"}})
    assert out["path"].endswith("report.zip") and Path(out["path"]).is_file()
    with zipfile.ZipFile(out["path"]) as z:
        names = z.namelist()
        assert set(names) == {"README.txt", "system.json", "car.json", "what_happened.txt", "logs/engine.log"} == set(out["files"])
        assert "refused for the test" in z.read("logs/engine.log").decode()
        sysinfo = json.loads(z.read("system.json"))
        assert sysinfo["versions"]["engine"] and sysinfo["page"] == {"app": "0.5.0", "tab": "simulation"}
        carinfo = json.loads(z.read("car.json"))
        assert carinfo["open"] and carinfo["name"] and carinfo["simulation"]["tyre_file"] == "secret.tir"
        assert z.read("what_happened.txt").decode() == "It froze when I pressed Run."
        assert "has not been sent anywhere" in z.read("README.txt").decode()
        everything = b"".join(z.read(n) for n in names)
    assert b"PDY1" not in everything and b"9.99" not in everything and b"ISO-10303" not in everything
    # with the car's files: its YAML only
    out2 = app.route("POST", "/api/problem_report", {"path": str(tmp_path / "with_car.zip"), "include_car": True})
    with zipfile.ZipFile(out2["path"]) as z:
        car_files = sorted(n for n in z.namelist() if n.startswith("car/"))
        assert car_files == ["car/front.yaml", "car/project.yaml", "car/rear.yaml"]
        assert z.read("car/front.yaml") == (car / "front.yaml").read_bytes()
        assert not any(n.lower().endswith(logs.NEVER) for n in z.namelist())
    # a relative path would land wherever the engine runs: refused
    with pytest.raises(Exception, match="full path"):
        app.route("POST", "/api/problem_report", {"path": "report.zip"})
    about = app.route("GET", "/api/about", {})
    assert about["logging"] is True and about["log_dir"] == str(logdir.parent) and about["versions"]["python"]


def test_only_the_apps_own_folders_can_be_shown(logdir, monkeypatch):
    app = App("t")
    with pytest.raises(Exception, match="unknown folder"):
        app.route("POST", "/api/show_folder", {"which": "C:/Windows"})
    import os
    import subprocess
    opened = []
    monkeypatch.setattr(subprocess, "Popen", lambda cmd, *a, **k: opened.append(cmd))
    if os.name == "nt":
        monkeypatch.setattr(os, "startfile", lambda p: opened.append(["startfile", p]), raising=False)
    out = app.route("POST", "/api/show_folder", {"which": "logs"})
    assert out == {"opened": True, "path": str(logdir.parent)} and str(logdir.parent) in opened[0][-1]


# ------------------------------------------------------------------ update check
RELEASES = [
    {"tag_name": "suspkin-desktop-v0.3.2", "html_url": "https://github.com/x/y/releases/tag/suspkin-desktop-v0.3.2", "published_at": "2026-11-02T10:00:00Z"},
    {"tag_name": "suspkin-desktop-v0.10.1", "html_url": "https://github.com/x/y/releases/tag/suspkin-desktop-v0.10.1", "published_at": "2027-02-01T10:00:00Z"},
    {"tag_name": "suspkin-desktop-v0.9.0", "html_url": "https://github.com/x/y/releases/tag/suspkin-desktop-v0.9.0", "published_at": "2027-01-01T10:00:00Z"},
    {"tag_name": "suspkin-desktop-v0.11.0", "draft": True, "html_url": "https://github.com/x/y/d"},
    {"tag_name": "suspkin-desktop-v0.12.0", "prerelease": True, "html_url": "https://github.com/x/y/p"},
    {"tag_name": "other-tool-v9.9.9", "html_url": "https://github.com/x/y/o"},
    {"tag_name": "suspkin-desktop-vnext", "html_url": "https://github.com/x/y/n"},
    "not a release",
]


def test_versions_compare_as_numbers_and_only_published_desktop_releases_count():
    assert update.parse("0.4.0") == (0, 4, 0) and update.parse("suspkin-desktop-v0.10.1") == (0, 10, 1)
    assert update.parse("nonsense") is None and update.parse("") is None
    assert update.parse("0.10.0") > update.parse("0.9.9")          # not as text
    n = update.newest(RELEASES)
    assert n == {"version": "0.10.1", "tag": "suspkin-desktop-v0.10.1", "published": "2027-02-01",
                 "url": "https://github.com/x/y/releases/tag/suspkin-desktop-v0.10.1"}
    assert update.newest([]) is None and update.newest({"message": "rate limited"}) is None
    # a link that is not on github.com is never passed on
    assert update.newest([{"tag_name": "suspkin-desktop-v1.0.0", "html_url": "http://evil.example/x"}])["url"] == update.RELEASE_PAGE


@pytest.fixture
def release_list(tmp_path, monkeypatch):
    hits = []
    body = {"data": RELEASES}

    class H(http.server.BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            hits.append(self.headers.get("User-Agent"))
            raw = json.dumps(body["data"]).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def log_message(self, *a):
            pass
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    monkeypatch.setenv("SUSPKIN_UPDATE_CHECK", "1")
    monkeypatch.setenv("SUSPKIN_RELEASES_URL", f"http://127.0.0.1:{srv.server_address[1]}/releases")
    monkeypatch.setenv("SUSPKIN_UPDATE_CACHE", str(tmp_path / "update.json"))
    yield hits, body, srv
    srv.shutdown()


def test_the_check_says_newer_or_not_asks_once_a_day_and_survives_being_offline(release_list, monkeypatch, tmp_path):
    hits, body, srv = release_list
    a = update.check("0.5.0")
    assert a["checked"] and a["newer"] is True and a["latest"] == "0.10.1" and a["url"].endswith("v0.10.1")
    assert hits == ["suspkin"] and a["current"] == "0.5.0" and a["published"] == "2027-02-01"
    assert update.check("0.10.1")["newer"] is False and update.check("0.11.0")["newer"] is False
    assert len(hits) == 1                                        # answered from the day's cache
    body["data"] = RELEASES + [{"tag_name": "suspkin-desktop-v0.10.2", "html_url": "https://github.com/x/y/r"}]
    assert update.check("0.10.1")["newer"] is False and len(hits) == 1
    b = update.check("0.10.1", force=True)                       # asked by hand: asks now
    assert b["newer"] is True and b["latest"] == "0.10.2" and len(hits) == 2
    # a day later it asks again by itself
    c = json.loads((tmp_path / "update.json").read_text())
    c["at"] -= 2 * update.DAY_S
    (tmp_path / "update.json").write_text(json.dumps(c))
    update.check("0.10.1")
    assert len(hits) == 3
    # offline: the last answer is still given; with no answer at all it says it could not check, and raises nothing
    srv.shutdown()
    monkeypatch.setenv("SUSPKIN_RELEASES_URL", "http://127.0.0.1:9/none")
    d = update.check("0.5.0", force=True, timeout_s=0.5)
    assert d["checked"] and d["latest"] == "0.10.2" and d["newer"] is True
    (tmp_path / "update.json").unlink()
    e = update.check("0.5.0", force=True, timeout_s=0.5)
    assert e["checked"] is False and "could not be reached" in e["reason"] and e["page"] == update.RELEASE_PAGE
    # the route; switched off, it never asks
    app = App("t")
    assert app.route("POST", "/api/update", {"current": "0.5.0", "force": True})["checked"] is False
    monkeypatch.setenv("SUSPKIN_UPDATE_CHECK", "0")
    off = app.route("POST", "/api/update", {"current": "0.5.0", "force": True})
    assert off["checked"] is False and "switched off" in off["reason"]


def test_the_log_never_stops_the_engine_when_its_folder_cannot_be_written(tmp_path, monkeypatch):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    monkeypatch.setenv("SUSPKIN_LOGS", str(blocker / "logs"))       # a folder under a file: cannot be made
    for h in [h for h in logs.LOG.handlers if isinstance(h, logging.FileHandler)]:
        logs.LOG.removeHandler(h)
    monkeypatch.setitem(logs._state, "file", None)
    assert logs.setup() is None
    logs.request("POST", "/api/open", 400, 0.1, "x")                # no handler: nothing happens
    assert not any(isinstance(h, logging.FileHandler) for h in logging.getLogger("suspkin").handlers)
