"""Simulation routes of the desktop server: setup editing with sources, tyre loading, a run with progress events,
cancel, channels, replay with corner tables, compare and delete; over real HTTP."""
import json
import os
import threading
import time
import urllib.request

import pytest

from suspkin.server.http import start_in_thread

TOKEN = "sim-token"


@pytest.fixture(scope="module")
def server(tmp_path_factory):
    os.environ["SUSPKIN_SIM_STORE"] = str(tmp_path_factory.mktemp("sim_store"))
    httpd, app, port = start_in_thread(TOKEN)
    yield f"http://127.0.0.1:{port}", app
    httpd.shutdown()
    os.environ.pop("SUSPKIN_SIM_STORE", None)


def call(base, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, method="GET" if body is None else "POST")
    req.add_header("X-Suspkin-Token", TOKEN)
    req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=600) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_setup_fields_carry_their_source(server):
    base, _ = server
    code, out = call(base, "/api/sim/setup")
    assert code == 200
    f = {x["key"]: x for x in out["fields"]}
    assert f["mass.total_kg"]["source"] == "car file" and f["arb.front.at_bar_Nm_per_deg"]["source"] == "setup"
    assert out["tyre"]["synthetic"] and 1.5 < out["tyre"]["peak_mu_y"] < 2.0
    assert "LMUY" in out["grip_note"]
    assert f["aero.ClA_m2"]["source"] == "assumed"                # declared assumed by the baseline file
    assert any(lbl.startswith("Air density") for lbl in out["assumed_labels"])
    code, out = call(base, "/api/sim/setup", {"changes": {"arb.front.at_bar_Nm_per_deg": 150, "mass.unsprung_kg.1": 15,
                                                          "aero.ClA_m2": 3.2}})
    f = {x["key"]: x for x in out["fields"]}
    assert code == 200 and f["arb.front.at_bar_Nm_per_deg"]["value"] == 150 and f["mass.unsprung_kg.1"]["value"] == 15
    assert f["aero.ClA_m2"]["source"] == "setup"                  # an edit is the user's own value
    call(base, "/api/sim/setup", {"changes": {"aero.ClA_m2": 3.0}})
    code, out = call(base, "/api/sim/setup", {"changes": {"brakes.bias_front": 3}})
    assert code == 400 and "bias_front" in out["error"]
    code, out = call(base, "/api/sim/tyre", {"path": "/nonexistent/tyre.tir"})
    assert code == 400


def test_track_geometry(server):
    base, _ = server
    code, out = call(base, "/api/sim/track", {"track": {"kind": "skidpad"}})
    assert code == 200 and out["timing"]["kind"] == "skidpad" and len(out["left"]) == len(out["x"])
    code, out = call(base, "/api/sim/track", {"track": {"kind": "points", "xy": [[0, 0], [10, 0]]}})
    assert code == 400


def test_run_progress_channels_replay_compare(server):
    base, app = server
    seen = []
    q = app.events.subscribe()
    code, a = call(base, "/api/sim/run", {"track": {"kind": "bump", "height_mm": 25, "speed": 12}})
    assert code == 200
    done = app.sim.wait(a["job"])
    assert done["state"] == "done", done
    while not q.empty():
        seen.append(q.get_nowait())
    app.events.unsubscribe(q)
    assert any(e["type"] == "progress" and e.get("job") == a["job"] for e in seen)
    assert any(e["type"] == "done" and e.get("job") == a["job"] for e in seen)
    rid = done["result"]["id"]
    code, ch = call(base, "/api/sim/channels", {"id": rid, "channels": ["time", "damper_travel_FL", "Fz_FL"]})
    assert code == 200 and len(ch["channels"]["time"]) == len(ch["channels"]["Fz_FL"]) > 50
    assert ch["units"]["damper_travel_FL"] == "mm"
    code, rp = call(base, "/api/sim/replay", {"id": rid, "fps": 30})
    assert code == 200 and len(rp["q"][0]) == 4 and len(rp["s_mm"][0]) == 4
    assert "front" in rp["tables"] and rp["tables"]["front"]["names"]
    code, b = call(base, "/api/sim/setup", {"changes": {"springs.front.rate_N_per_mm": 35}})
    code, j = call(base, "/api/sim/run", {"track": {"kind": "bump", "height_mm": 25, "speed": 12}})
    rid2 = app.sim.wait(j["job"])["result"]["id"]
    code, cmp = call(base, "/api/sim/compare", {"ids": [rid, rid2], "channels": ["damper_travel_FL"], "x": "time"})
    d = next(d for d in cmp["setup_deltas"] if d["key"] == "springs.front.rate_N_per_mm")
    assert code == 200 and d["label"] == "Front spring" and d["texts"][1] == "35 N/mm"
    assert "·" not in cmp["names"][1] and "front spring 35 N/mm" in cmp["names"][1]
    code, runs = call(base, "/api/sim/runs")
    assert {rid, rid2} <= {r["id"] for r in runs["runs"]}
    assert call(base, "/api/sim/delete", {"id": rid2})[0] == 200
    assert call(base, "/api/sim/channels", {"id": rid2})[0] == 400


def test_cancel_stops_a_run(server):
    base, app = server
    code, j = call(base, "/api/sim/run", {"track": {"kind": "ramp_steer", "speed": 15}, "name": "long"})
    time.sleep(1.5)
    call(base, "/api/sim/cancel", {"job": j["job"]})
    out = app.sim.wait(j["job"])
    assert out["state"] == "cancelled" and out["result"]["status"] == "cancelled"


def test_run_ids_are_confined_to_the_store(server, tmp_path):
    base, _ = server
    victim = tmp_path / "victim"
    victim.mkdir()
    (victim / "run.json").write_text("{}")
    (victim / "precious.txt").write_text("keep")
    for bad in (str(victim), "../victim", "../../etc", "a/../b"):
        assert call(base, "/api/sim/delete", {"id": bad})[0] == 400
        assert call(base, "/api/sim/channels", {"id": bad})[0] == 400
        assert call(base, "/api/sim/replay", {"id": bad})[0] == 400
    assert call(base, "/api/sim/compare", {"ids": [str(victim), "../victim"]})[0] == 400
    assert (victim / "precious.txt").read_text() == "keep"


def test_sweep_cancel_stops_every_worker(server):
    base, app = server
    code, j = call(base, "/api/sim/sweep", {"key": "springs.front.rate_N_per_mm", "values": [35, 40, 45, 50],
                                            "track": {"kind": "ramp_steer", "speed": 15}})
    assert code == 200
    time.sleep(3.0)
    t0 = time.time()
    call(base, "/api/sim/cancel", {"job": j["job"]})
    out = app.sim.wait(j["job"], timeout=60)
    assert out["state"] == "cancelled" and time.time() - t0 < 15
    job = app.sim.jobs[j["job"]]
    assert all(not p.is_alive() for p in job.procs)


def test_two_runs_at_once_use_separate_processes(server):
    base, app = server
    ids = [call(base, "/api/sim/run", {"track": {"kind": "bump", "speed": 12}})[1]["job"] for _ in range(2)]
    outs = [app.sim.wait(i) for i in ids]
    assert all(o["state"] == "done" for o in outs)
    pids = {p.pid for i in ids for p in app.sim.jobs[i].procs}
    assert len(pids) == 2
