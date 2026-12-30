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
    # the tyre forces behind the arrows on the wheels: one row per frame, FL FR RL RR, with the grip at that load
    f = rp["forces"]
    assert {"Fx", "Fy", "Fz", "cap_x", "cap_y"} <= set(f)
    assert all(len(f[k]) == len(rp["t"]) and len(f[k][0]) == 4 for k in f)
    assert min(min(r) for r in f["Fz"]) >= 0 and max(max(r) for r in f["Fz"]) > 500
    i = len(rp["t"]) // 2
    k = min(range(len(ch["channels"]["time"])), key=lambda n: abs(ch["channels"]["time"][n] - rp["t"][i]))
    assert f["Fz"][i][0] == pytest.approx(ch["channels"]["Fz_FL"][k], rel=0.05, abs=30)
    assert all(c > 0 for c in f["cap_y"][i])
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
    (victim / "run.json").write_text("{}", encoding="utf-8")
    (victim / "precious.txt").write_text("keep", encoding="utf-8")
    for bad in (str(victim), "../victim", "../../etc", "a/../b"):
        assert call(base, "/api/sim/delete", {"id": bad})[0] == 400
        assert call(base, "/api/sim/channels", {"id": bad})[0] == 400
        assert call(base, "/api/sim/replay", {"id": bad})[0] == 400
    assert call(base, "/api/sim/compare", {"ids": [str(victim), "../victim"]})[0] == 400
    assert (victim / "precious.txt").read_text(encoding="utf-8") == "keep"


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


def _session_with(car):
    from suspkin.server.sim import SimSession
    return SimSession(opened_car=lambda: car)


def test_the_setup_follows_the_opened_car(tmp_path):
    from pathlib import Path
    from suspkin.server.sim import data_dir
    d = data_dir()
    ulm = {"name": "ULM019", "front": str(d / "ulm019_front.yaml"), "rear": str(d / "ulm019_rear.yaml"),
           "project": str(d / "examples" / "ulm019" / "project.yaml")}
    s = _session_with(ulm)
    out = s.describe()
    assert out["car"]["name"] == "ULM019" and out["car"]["mode"] == "car"
    assert Path(out["car"]["front"]).name == "ulm019_front.yaml"
    src = {f["key"]: f["source"] for f in out["fields"]}
    val = {f["key"]: f["value"] for f in out["fields"]}
    # the car's own values come from its files; everything else is assumed and tagged
    assert src["mass.total_kg"] == "car file" and val["mass.total_kg"] == 380.0
    assert src["springs.front.rate_N_per_mm"] == "car file" and val["springs.front.rate_N_per_mm"] == 61.29
    assert abs(val["mass.front_weight_fraction"] - (85.9 + 86.2) / 380.0) < 1e-3
    assert src["aero.ClA_m2"] == "assumed" and src["dampers.front.bump"] == "assumed"
    assert "tyre.file" in out["assumed"]
    # the user can switch to the generic example car and back
    g = s.use_car("generic")
    assert g["car"]["mode"] == "generic" and "generic" in g["car"]["name"].lower()
    assert s.describe()["car"]["mode"] == "generic"            # stays: the opened car did not change
    assert s.use_car("opened")["car"]["name"] == "ULM019"


def test_the_generic_car_opened_uses_its_own_bundled_setup():
    from suspkin.server.sim import data_dir
    d = data_dir() / "examples" / "generic_fs_car"
    s = _session_with({"name": "generic FS car", "front": str(d / "front.yaml"), "rear": str(d / "rear.yaml"),
                       "project": str(d / "project.yaml")})
    out = s.describe()
    assert out["name"] == "baseline" and out["car"]["mode"] == "car" and out["car"]["name"] == "generic FS car"


def test_a_topology_the_simulator_cannot_drive_says_so_and_falls_back():
    from suspkin.server.sim import data_dir
    f = data_dir() / "examples" / "solid_axle_watts.yaml"
    s = _session_with({"name": "Watts axle", "front": str(f), "rear": str(f), "project": None})
    out = s.describe()
    assert out["car"]["mode"] == "generic" and out["car"]["unsupported"]
    assert out["car"]["message"].startswith("Watts axle cannot be simulated")
    assert out["car"]["opened"] == "Watts axle"


def test_an_explicitly_loaded_setup_is_kept_while_the_car_stays_open():
    from suspkin.server.sim import data_dir, example_setups
    d = data_dir()
    s = _session_with({"name": "ULM019", "front": str(d / "ulm019_front.yaml"), "rear": str(d / "ulm019_rear.yaml"),
                       "project": None})
    s.load_setup(example="generic_fs_car/baseline")
    assert s.describe()["name"] == "baseline" and s.describe()["car"]["mode"] == "file"
    assert example_setups()
