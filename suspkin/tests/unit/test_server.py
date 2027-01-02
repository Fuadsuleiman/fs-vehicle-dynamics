"""Desktop-app server (``python -m suspkin serve``): every route over real HTTP against the bundled cars.

The numbers the app shows must be the engine's: the exact solve is compared with ``suspkin.sweeps.sweep``, the
checker with ``diagnose_path`` (what ``python -m suspkin check`` prints), the fine table with exact solves between
its rows (the interpolation tolerance the UI relies on)."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from suspkin.server.http import start_in_thread
from suspkin.server.session import Session, area_of, examples, parse_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ULM_PROJECT = os.path.join(ROOT, "data", "examples", "ulm019", "project.yaml")
FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")
REAR = os.path.join(ROOT, "data", "ulm019_rear.yaml")
TOKEN = "test-token"


@pytest.fixture(scope="module")
def server():
    httpd, app, port = start_in_thread(TOKEN)
    yield f"http://127.0.0.1:{port}", app
    httpd.shutdown()


def call(base, path, body=None, token=TOKEN):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, method="GET" if body is None else "POST")
    if token is not None:
        req.add_header("X-Suspkin-Token", token)
    req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_token_is_required(server):
    base, _ = server
    assert call(base, "/api/health", token=None)[0] == 401
    assert call(base, "/api/health", token="wrong")[0] == 401
    code, out = call(base, "/api/health")
    assert code == 200 and out["ok"]


def test_examples_are_bundled(server):
    base, _ = server
    code, out = call(base, "/api/examples")
    assert code == 200 and {"ulm019", "generic_fs_car"} <= set(out["examples"])


def test_open_errors_are_400_with_a_message(server):
    base, _ = server
    code, out = call(base, "/api/open", {"path": "/nonexistent/project.yaml"})
    assert code == 400 and out["error"]
    code, out = call(base, "/api/open", {"example": "nope"})
    assert code == 400 and "unknown example" in out["error"]
    code, out = call(base, "/api/open", {})
    assert code == 400


def test_open_a_hardpoint_pair(server):
    base, _ = server
    code, out = call(base, "/api/open", {"front": FRONT, "rear": REAR})
    assert code == 200
    assert set(out["axles"]) == {"front", "rear"}
    fr = out["axles"]["front"]
    assert fr["points"]["LF"]["kind"] == "inboard" and fr["points"]["LBJ"]["kind"] == "outboard"
    assert fr["points"]["LF"]["family"] == "lower" and fr["points"]["UBJ"]["family"] == "upper"
    assert fr["points"]["TRI"]["family"] == "tierod" and fr["points"]["DC"]["family"] == "rod"
    assert fr["points"]["LBJ"]["sheet_id"] == "F06"
    assert fr["wheel"]["default"] is True and "default visual size" in fr["wheel"]["source"]
    assert out["axles"]["rear"]["offset"][2] == pytest.approx(0.25)


def test_open_project_and_exact_solve_equals_the_sweep(server):
    from suspkin.sweeps import sweep
    base, _ = server
    code, model = call(base, "/api/open", {"example": "ulm019"})
    assert code == 200 and model["name"] == "ULM019"
    code, out = call(base, "/api/solve", {"corner": "FL", "bump": 12.5, "rack": 0.0})
    assert code == 200 and out["ok"] and out["status"] == "OK"
    t = sweep(FRONT, bump=(12.5, 12.5, 1.0), steer=(0.0, 0.0, 1.0))
    for k in ("camber_deg", "toe_deg", "motion_ratio", "damper_length_mm"):
        assert out["readouts"][k] == pytest.approx(float(t[k][0]), abs=1e-8)
    assert out["readouts"]["wheel_rate_N_per_mm"] == pytest.approx(61.29 * float(t["motion_ratio"][0]) ** 2, rel=1e-6)
    wc = np.array(out["points"]["WC"])
    assert wc[2] - 235.2 == pytest.approx(12.5, abs=1e-6)        # wheel-centre travel z_W is the bump
    assert out["readouts"]["residual_inf_mm"] < 1e-8
    code, st = call(base, "/api/status")
    assert st["last_solve"]["cond_scaled"] == pytest.approx(out["readouts"]["cond_scaled"])


def test_right_corner_is_the_mirror_at_opposite_rack(server):
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    _, fl = call(base, "/api/solve", {"corner": "FL", "bump": 5.0, "rack": -8.0})
    _, fr = call(base, "/api/solve", {"corner": "FR", "bump": 5.0, "rack": 8.0})
    assert fr["template_rack"] == -8.0
    assert fl["readouts"]["toe_deg"] == pytest.approx(fr["readouts"]["toe_deg"], abs=1e-10)


def test_bad_solve_requests(server):
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    assert call(base, "/api/solve", {"corner": "XX", "bump": 0})[0] == 400
    assert call(base, "/api/solve", {"corner": "FL", "bump": "a"})[0] == 400
    assert call(base, "/api/nowhere", {})[0] == 404


def test_fine_table_interpolates_to_the_exact_solve(server):
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    code, t = call(base, "/api/table", {"kind": "bump", "axle": "front", "at": 0.0, "lo": -30, "hi": 30, "step": 0.25})
    assert code == 200 and t["rows"] == 241 and all(s == "OK" for s in t["status"])
    assert t["limits"]["lo"]["status"] == "RANGE_END" and t["limits"]["hi"]["value"] == 30.0
    x = np.array(t["x"])
    worst = {}
    for b in (-21.13, -3.4, 7.77, 18.06):
        _, ex = call(base, "/api/solve", {"corner": "FL", "bump": b, "rack": 0.0})
        for k, tol in (("motion_ratio", 2e-4), ("camber_deg", 2e-4), ("toe_deg", 2e-4), ("damper_length_mm", 2e-3)):
            yi = float(np.interp(b, x, np.array(t["columns"][k], float)))
            worst[k] = max(worst.get(k, 0.0), abs(yi - ex["readouts"][k]))
            assert yi == pytest.approx(ex["readouts"][k], abs=tol), k
        pi = np.array([np.interp(b, x, [p[i] for p in t["points"]["UBJ"]]) for i in range(3)])
        assert np.linalg.norm(pi - np.array(ex["points"]["UBJ"])) < 5e-3
    assert t["compute_s"] > 0


def test_rack_limit_names_the_status(server):
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    code, t = call(base, "/api/table", {"kind": "rack", "axle": "front", "at": 0.0, "lo": -30, "hi": 30, "step": 0.25})
    assert code == 200
    lo = t["limits"]["lo"]
    assert lo["status"] == "TRAVEL_LIMIT" and -30 < lo["value"] < -20
    assert "TRAVEL_LIMIT" in lo["message"] and "Stopped at rack" in lo["message"]
    code, ex = call(base, "/api/solve", {"corner": "FL", "bump": 0.0, "rack": -29.5})
    assert code == 200 and not ex["ok"] and ex["status"] == "TRAVEL_LIMIT" and "TRAVEL_LIMIT" in ex["message"]
    assert ex["limit_axis"] == "rack" and ex["message"].startswith("Cannot reach rack -29.50 mm")
    assert "points" not in ex                                   # no geometry for a pose that did not solve
    assert call(base, "/api/table", {"kind": "rack", "axle": "rear"})[0] == 400       # the rear has a toe link


def test_roll_pose_and_table(server):
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    code, vp = call(base, "/api/vehicle", {"roll": 1.0, "rack": 0.0})
    assert code == 200 and vp["ok"]
    fl, fr = vp["corners"]["FL"]["readouts"], vp["corners"]["FR"]["readouts"]
    assert fl["bump_mm"] < 0 < fr["bump_mm"]                     # roll right side down: right in bump
    assert np.array(vp["corners"]["FR"]["points"]["WC"])[1] < 0
    code, rt = call(base, "/api/roll_table", {"rack": 0.0, "lo": -1, "hi": 1, "step": 0.5})
    assert code == 200 and rt["x"] == [-1.0, -0.5, 0.0, 0.5, 1.0]
    assert rt["poses"][4]["corners"]["FL"]["readouts"]["camber_deg"] == pytest.approx(
        vp["corners"]["FL"]["readouts"]["camber_deg"], abs=1e-9)


def test_edit_resolves_and_undo_restores(server):
    base, _ = server
    _, m0 = call(base, "/api/open", {"example": "ulm019"})
    _, a = call(base, "/api/solve", {"corner": "FL", "bump": 0.0, "rack": 0.0})
    p = m0["axles"]["front"]["points"]["TRI"]["xyz"]
    code, m1 = call(base, "/api/edit", {"axle": "front", "key": "TRI", "xyz": [p[0], p[1], p[2] + 5.0]})
    assert code == 200 and m1["edited"] and m1["generation"] > m0["generation"]
    _, b = call(base, "/api/solve", {"corner": "FL", "bump": 20.0, "rack": 0.0})
    _, b0 = call(base, "/api/solve", {"corner": "FL", "bump": 0.0, "rack": 0.0})
    assert b0["readouts"]["toe_deg"] == pytest.approx(a["readouts"]["toe_deg"], abs=1e-9)   # design toe unchanged
    assert b["ok"]
    code, m2 = call(base, "/api/edit", {"axle": "front", "key": "TRI", "xyz": None})
    assert code == 200 and not m2["edited"]
    assert call(base, "/api/edit", {"axle": "front", "key": "TRI", "xyz": [0, float("nan"), 0]})[0] == 400
    assert call(base, "/api/edit", {"axle": "front", "key": "NOPE", "xyz": [0, 0, 0]})[0] == 400
    ubj = m0["axles"]["front"]["points"]["UBJ"]["xyz"]
    code, out = call(base, "/api/edit", {"axle": "front", "key": "LBJ", "xyz": ubj})      # a degenerate upright
    assert code == 400 and out["error"].startswith("The edit was refused") and "division" not in out["error"]
    _, m3 = call(base, "/api/model")
    assert not m3["edited"]


def test_checker_matches_the_cli(server):
    from suspkin.diagnostics.run import diagnose_path
    base, _ = server
    call(base, "/api/open", {"example": "ulm019"})
    code, rep = call(base, "/api/check", {"preset": "fs"})
    assert code == 200
    cli = diagnose_path(ULM_PROJECT, "fs")
    got = [(f["id"], f["severity"], f["where"]["corner"], f["where"]["pose"]) for f in rep["findings"]]
    exp = [(f.id, f.severity, f.where["corner"], f.where["pose"]) for f in cli.sorted()]
    assert got == exp and rep["counts"] == cli.counts()
    c = cli.counts()
    # 48 run (steering.assumed and topology.skipped on each axle's left corner: clean here), 4 errors, 5 warnings
    assert rep["passed"] == len(cli.evaluated) - c["critical"] - c["warning"] == 39
    damper = next(f for f in rep["findings"] if f["id"] == "damper.stroke" and f["where"]["corner"] == "FL")
    # the travel follows the car (suspkin.travel): the finding is at the wheel travel where the damper tops out,
    # short of the preset's 25 mm rebound
    from suspkin.app.project import load_project
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.travel import vehicle_axle_travel
    tr = vehicle_axle_travel(load_hardpoints(load_project(ULM_PROJECT).corners["front"]), {}, "front")
    assert tr.rebound.source == "damper" and tr.rebound.value_mm < 25.0
    assert damper["pose"]["bump"] == pytest.approx(-tr.rebound.value_mm, abs=1e-3)
    assert damper["area"] == "Damper and motion ratio" and "rebound" in damper["title"]
    assert damper["why"] and damper["remedies"]
    assert call(base, "/api/check", {"preset": "nope"})[0] == 400


def test_parse_pose_and_area():
    assert parse_pose({"pose": "bump -25 mm, rack -30 mm"}) == {"bump": -25.0, "rack": -30.0, "roll": 0.0}
    assert parse_pose({"pose": "bump -25 … 25 mm"}, "<= 21.6 mm (rebound)")["bump"] == -25.0
    assert parse_pose({"pose": "bump -40 … 40 mm"}, "<= 35.4 mm (bump)")["bump"] == 40.0
    assert parse_pose({"pose": "roll ±1°"})["roll"] == 1.0
    assert parse_pose({"pose": "design"}) == {"bump": 0.0, "rack": 0.0, "roll": 0.0}
    assert area_of("steering.bump_steer") == "Steering"
    assert area_of("motion_ratio.range") == area_of("damper.stroke") == "Damper and motion ratio"


def test_event_stream_reports_progress(server):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    events: list[dict] = []

    def listen():
        with urllib.request.urlopen(f"{base}/api/events?token={TOKEN}", timeout=60) as r:
            for line in r:
                if line.startswith(b"data: "):
                    events.append(json.loads(line[6:]))
                    if events[-1].get("type") == "done":
                        return

    th = threading.Thread(target=listen, daemon=True)
    th.start()
    import time
    time.sleep(0.3)
    code, t = call(base, "/api/table", {"kind": "bump", "axle": "rear", "at": 0.0, "lo": -10, "hi": 10, "step": 1})
    th.join(30)
    assert code == 200
    assert any(e["type"] == "progress" for e in events) and events[-1]["type"] == "done" and events[-1]["ok"]


def test_session_without_a_car():
    s = Session()
    with pytest.raises(ValueError, match="no car is open"):
        s.solve("FL", 0.0)
    assert examples()


def test_serve_prints_port_and_token():
    env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, "src") + os.pathsep + os.environ.get("PYTHONPATH", ""))
    p = subprocess.Popen([sys.executable, "-m", "suspkin", "serve", "--port", "0", "--token", "t1"],
                         stdout=subprocess.PIPE, text=True, env=env, cwd=ROOT, encoding="utf-8")
    try:
        line = json.loads(p.stdout.readline())
        assert line["event"] == "listening" and line["token"] == "t1" and line["port"] > 0
        assert line["url"].endswith("/#token=t1")
        code, out = call(f"http://127.0.0.1:{line['port']}", "/api/health", token="t1")
        assert code == 200
    finally:
        p.terminate()
        p.wait(10)


def raw(port, data: bytes) -> bytes:
    """Send raw bytes, return the raw response (for malformed requests urllib will not make)."""
    import socket
    with socket.create_connection(("127.0.0.1", port), timeout=10) as so:
        so.sendall(data)
        so.shutdown(socket.SHUT_WR)
        out = b""
        while True:
            chunk = so.recv(65536)
            if not chunk:
                return out
            out += chunk


def test_body_limits_and_content_length(server):
    from suspkin.server.http import MAX_BODY
    base, _ = server
    port = int(base.rsplit(":", 1)[1])
    host = f"Host: 127.0.0.1:{port}\r\nX-Suspkin-Token: {TOKEN}\r\n".encode()
    r = raw(port, b"POST /api/solve HTTP/1.1\r\n" + host + f"Content-Length: {MAX_BODY + 1}\r\n\r\n".encode())
    assert r.startswith(b"HTTP/1.1 413")
    for bad in (b"-1", b"abc", b"1.5"):
        r = raw(port, b"POST /api/solve HTTP/1.1\r\n" + host + b"Content-Length: " + bad + b"\r\n\r\n")
        assert r.startswith(b"HTTP/1.1 400"), bad
        assert b"Traceback" not in r


def test_host_header_is_checked_and_the_page_has_no_token(tmp_path):
    (tmp_path / "index.html").write_text("<!doctype html><html><head></head><body>app</body></html>", encoding="utf-8")
    httpd, _, port = start_in_thread("secret-token-123", ui_dir=tmp_path)
    try:
        for path in (b"/", b"/api/health"):
            r = raw(port, b"GET " + path + b" HTTP/1.1\r\nHost: evil.example\r\nX-Suspkin-Token: secret-token-123\r\n\r\n")
            assert r.startswith(b"HTTP/1.1 421") and b"secret-token-123" not in r
        r = raw(port, b"POST /api/open HTTP/1.1\r\nHost: evil.example:%d\r\nX-Suspkin-Token: secret-token-123\r\n"
                b"Content-Length: 2\r\n\r\n{}" % port)
        assert r.startswith(b"HTTP/1.1 421")
        for h in (f"127.0.0.1:{port}", f"localhost:{port}"):
            r = raw(port, b"GET / HTTP/1.1\r\nHost: " + h.encode() + b"\r\n\r\n")
            assert r.startswith(b"HTTP/1.1 200") and b"app" in r and b"secret-token-123" not in r
    finally:
        httpd.shutdown()


def test_exit_with_stdin_stops_the_server_when_the_parent_goes():
    env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, "src") + os.pathsep + os.environ.get("PYTHONPATH", ""))
    p = subprocess.Popen([sys.executable, "-m", "suspkin", "serve", "--port", "0", "--exit-with-stdin"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env, cwd=ROOT, encoding="utf-8")
    try:
        assert json.loads(p.stdout.readline())["event"] == "listening"
        p.stdin.close()                               # the shell went away
        assert p.wait(10) == 0
    finally:
        if p.poll() is None:
            p.kill()
