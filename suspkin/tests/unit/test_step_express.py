"""The Import STEP express path ('Accept and check'), filling missing points from another file, mirroring, the live
check with its culprit, and the plain-words issues of the check step (``suspkin.server.step_import``,
``suspkin.cad.pick.fill``, ``suspkin.cad.pick.culprit``). Synthetic cars only (``suspkin.cad.demo``), never a team's
CAD. The engine-only tests (fit, scan, words) run without OpenCascade."""
import copy
import os
from dataclasses import replace

import numpy as np
import pytest
import yaml

from conftest import ROOT
from suspkin.cad.pick.culprit import explain, scan
from suspkin.cad.pick.fill import FillError, read_source, rigid_fit
from suspkin.model.frames import from_reference, rotation_from_axes
from suspkin.model.hardpoints import load_hardpoints

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
NO_FRONT_TIE_RODS = ("FL:tie_rod", "FR:tie_rod", "FL:steering", "FR:steering")


def _rotz(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])


def _roty(deg):
    """A pitch: the turn a symmetric axle file (a left corner and its mirrored partner) can hold."""
    a = np.radians(deg)
    return np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])


def _radial_tri(P):
    """A TRI on the line from TRO through the kingpin: the tie rod is radial to TRO's circle, so it locks."""
    k = P["UBJ"] - P["LBJ"]
    k = k / np.linalg.norm(k)
    f = P["LBJ"] + k * float((P["TRO"] - P["LBJ"]) @ k)
    u = (P["TRO"] - f) / np.linalg.norm(P["TRO"] - f)
    return P["TRO"] - u * np.linalg.norm(P["TRO"] - P["TRI"])


def _other_frame_file(path, shift=(12.0, 0.0, -7.0), turn_deg=0.4, drop=()):
    """The generic front axle written as a team might have it: CATIA axes (X rearward, Z up), metres, its own
    origin offset, and a car origin of its own (shifted and turned a little against ours)."""
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    c = doc["corners"][0]
    iso = {k: _roty(turn_deg) @ np.asarray(v, float) + np.asarray(shift) for k, v in c["points"].items()
           if k not in drop}
    R = rotation_from_axes("-X", "+Z")
    off = np.array([0.03, -0.015, 0.02])                 # m, the file's own origin offset
    src = from_reference(iso, R, "m", off)
    c["points"] = {k: [float(x) for x in v] for k, v in src.items()}
    c["topology"]["steering"]["axis"] = [float(x) for x in R.T @ np.array([0.0, 1.0, 0.0])]
    c.pop("wheel", None)
    c["wheel"] = {"loaded_radius": 0.23}
    c.pop("alignment", None)
    doc["conventions"] = {"frame": "CAD_AXES", "cad_axes": {"forward": "-X", "up": "+Z"}, "units": "m",
                          "origin": "the team's own", "origin_offset": [float(x) for x in off]}
    doc.pop("vehicle", None)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    return path


# ================================================================================================= no OpenCascade

def test_rigid_fit_recovers_a_motion_and_refuses_a_line():
    rng = np.random.default_rng(3)
    A = rng.normal(0.0, 300.0, (12, 3))
    R = _rotz(17.0) @ rotation_from_axes("+Z", "+Y")
    B = A @ R.T + [10.0, -20.0, 5.0]
    f = rigid_fit(A, B)
    assert f["ok"] and f["rms_mm"] < 1e-9 and np.allclose(f["R"], R, atol=1e-12)
    line = np.outer(np.arange(5.0), [1.0, 2.0, 3.0])
    assert not rigid_fit(line, line)["ok"] and not rigid_fit(A[:2], B[:2])["ok"]


def test_read_source_kinds(tmp_path):
    src = read_source(_other_frame_file(tmp_path / "team.yaml"))
    assert src["kind"] == "hardpoints"
    sides = {(c["axle"], c["side"]) for c in src["corners"]}
    assert sides == {("front", "left"), ("front", "right")}
    fl = next(c for c in src["corners"] if c["side"] == "left")
    fr = next(c for c in src["corners"] if c["side"] == "right")
    assert np.allclose(fr["points"]["TRO"], fl["points"]["TRO"] * [1, -1, 1])
    proj = tmp_path / "car.yaml"
    proj.write_text(yaml.safe_dump({"schema": "suspkin.project/1", "schema_version": 1, "name": "car",
                                    "corners": {"front": FRONT, "rear": REAR}, "vehicle": {}}), encoding="utf-8")
    assert {c["axle"] for c in read_source(proj)["corners"]} == {"front", "rear"}
    (tmp_path / "bad.yaml").write_text("schema: something/1\n", encoding="utf-8")
    with pytest.raises(FillError, match="not a suspkin hardpoint file"):
        read_source(tmp_path / "bad.yaml")


def test_read_source_team_workbook():
    xlsx = os.path.join(os.path.dirname(ROOT), "Team", "Hardpoints", "FS_Car_Suspension_Input.xlsx")
    if not os.path.exists(xlsx):
        pytest.skip("team workbook not in this checkout")
    src = read_source(xlsx)
    assert src["kind"] == "workbook"
    fl = next(c for c in src["corners"] if (c["axle"], c["side"]) == ("front", "left"))
    ref = next(c for c in load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml")).corners.values()
               if c.side == "left")
    for k in ("LF", "UBJ", "TRO", "TRI", "WC"):
        assert np.allclose(fl["points"][k], ref.points[k], atol=1e-6), k


def test_scan_names_the_locking_tie_rod_and_the_typed_point():
    hp = next(iter(load_hardpoints(FRONT).corners.values()))
    sc = scan(hp.points, hp.topology)
    assert sc["bump"]["up"]["lock"] is None and sc["bump"]["down"]["lock"] is None
    assert sc["rack"]["left"]["lock"] is None and sc["rack"]["right"]["lock"] is None
    P = dict(hp.points)
    P["TRI"] = _radial_tri(P)
    sc = scan(P, hp.topology)
    assert sc["bump"]["up"]["lock"] == "tie rod"
    src = {"TRI": {"score": 4, "label": "typed by hand"}, "TRO": {"score": 3, "label": "typed, from team.yaml"}}
    out = explain("FL", sc, {"bump": [5.0, 10.0, 15.0, 20.0, 25.0], "rack": []}, src, {"tie rod": 320.3}, "FR")
    assert out["key"] == "TRI" and out["culprits"][0] == "TRI"
    assert "tie rod" in out["text"] and "locks at +5 mm bump" in out["text"]
    assert "TRI is probably wrong (TRI typed by hand)" in out["text"]
    # both ends as suspect: both are named
    src2 = {"TRI": {"score": 3, "label": "typed, from a.yaml"}, "TRO": {"score": 3, "label": "typed, from a.yaml"}}
    assert "TRO or TRI is probably wrong" in explain("FL", sc, {"bump": [5.0]}, src2)["text"]


# ================================================================================================= routes

pytest.importorskip("OCP")

from suspkin.cad.demo import realistic_car  # noqa: E402


@pytest.fixture(scope="module")
def si_env(tmp_path_factory):
    from suspkin.server.http import App
    tmp = tmp_path_factory.mktemp("express")
    os.environ.setdefault("SUSPKIN_CACHE", str(tmp / "cache"))
    os.environ.setdefault("SUSPKIN_RECENT", str(tmp / "recent.json"))
    app = App("test")
    yield app, tmp
    app.step.worker.stop()


def _load(si, path):
    return si.load(str(path))


def test_express_clean_car_to_saved_project_in_one_sequence(si_env):
    """A clean car: read, Accept and check (frame, every proposal, the checks), save: three calls."""
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "clean.step", layout="creo", naming="unnamed", origin=(12.5, -30.0, 400.0))
    st = _load(si, tr["path"])
    assert st["summary"]["proposed"] == 64 and not st["frame"]["confirmed"]
    assert st["axes"] == {"aligned": True, "axes": {"X": "left", "Y": "up", "Z": "forward"}}
    st = si.express({"front": 230.0, "rear": 230.0})
    ex = st["express"]
    assert ex["next"] == 4 and not ex["missing"] and ex["n_accepted"] == 64 and ex["accepted"] == []
    assert st["validation"]["ok"], st["validation"]["errors"]
    assert st["frame"]["confirmed"] and st["summary"]["confirmed"] == 64
    out = si.export(app, str(tmp / "clean_proj.yaml"))
    assert len(out["written"]) == 4 and app.session.project is not None


def test_express_tyre_radius_when_none_given_and_suggestions_accepted(si_env):
    """No loaded radius typed: the CAD tyre's (said so); a member missing on one side is accepted as suggested and
    listed as accepted below high confidence; the export takes it (a suggested mirror image records its file)."""
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "rl.step", layout="creo", naming="named", omit=("RL:tie_rod",))
    _load(si, tr["path"])
    st = si.express(None)
    ex = st["express"]
    assert ex["next"] == 4 and any("tyre's radius in the CAD" in n for n in ex["notes"])
    acc = {(a["corner"], a["key"]) for a in ex["accepted"] if a["corner"]}
    assert {("RL", "TRO"), ("RL", "TRI")} <= acc
    assert all(a["confidence"] in ("medium", "low") for a in ex["accepted"] if a["corner"])
    v = st["validation"]
    assert v["ok"], v["errors"]
    assert all(i["fix"] and i["goto"] for i in v["issues"])
    si.export(app, str(tmp / "rl_proj.yaml"), open_=False)


def test_missing_tie_rods_filled_from_a_file_in_another_frame_then_pass(si_env, monkeypatch):
    monkeypatch.setenv("SUSPKIN_STEP_LIVE_SYNC", "1")
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "notie.step", layout="creo", naming="unnamed",
                       origin=(5.0, -20.0, 300.0), omit=NO_FRONT_TIE_RODS)
    _load(si, tr["path"])
    st = si.express({"front": 230.0, "rear": 230.0})
    ex = st["express"]
    assert ex["next"] == 3 and "validation" not in st
    assert {(m["corner"], m["key"]) for m in ex["missing"]} == {("FL", "TRO"), ("FL", "TRI"), ("FR", "TRO"),
                                                                 ("FR", "TRI")}
    assert st["live"]["FL"]["state"] == "incomplete"
    # a file of another car (or version): the fit is poor, nothing is filled
    bad = yaml.safe_load(open(_other_frame_file(tmp / "other.yaml"), encoding="utf-8"))
    for k in ("LF", "UBJ", "PI"):
        bad["corners"][0]["points"][k] = [x + 0.006 for x in bad["corners"][0]["points"][k]]   # 6 mm
    (tmp / "other.yaml").write_text(yaml.safe_dump(bad, sort_keys=False), encoding="utf-8")
    st = si.fill(str(tmp / "other.yaml"))
    assert not st["fill"]["ok"] and st["fill"]["poor"] and st["fill"]["rms_mm"] > 2.0
    assert "nothing was filled" in st["fill"]["message"]
    assert all(r["status"] == "missing" for r in st["corners"]["FL"]["rows"] if r["key"] in ("TRO", "TRI"))
    # the team's file: CATIA axes, metres, an origin and a small turn of its own
    st = si.fill(str(_other_frame_file(tmp / "team.yaml")))
    f = st["fill"]
    assert f["ok"] and f["rms_mm"] < 1e-6 and f["n_shared"] == 28, f
    assert sorted(f["filled"]) == ["FL TRI", "FL TRO", "FR TRI", "FR TRO"]
    for c in ("FL", "FR"):
        rows = {r["key"]: r for r in st["corners"][c]["rows"]}
        for k in ("TRO", "TRI"):
            r = rows[k]
            assert r["source"] == "typed" and r["confidence"] == "medium" and r["note"] == "from team.yaml"
            assert np.max(np.abs(np.asarray(r["point"]) - tr["points"][c][k])) < 1e-6, (c, k)
    st = si.live_wait()
    assert st["live"]["FL"]["state"] == "ok", st["live"]["FL"]
    assert "solves from -25 to +25 mm bump" in st["live"]["FL"]["text"]
    v = si.validate()
    assert v["ok"], v["errors"]
    assert any("filled from team.yaml" in i["text"] for i in v["issues"])
    si.export(app, str(tmp / "notie_proj.yaml"), open_=False)
    # mirror from the other side: FR TRO given again as the mirror of FL TRO
    si.unconfirm("FR", "TRO")
    row = next(r for r in si.state()["corners"]["FR"]["rows"] if r["key"] == "TRO")
    assert row["status"] == "missing" and row["mirror"] == "FL"
    st = si.mirror("FR", "TRO")
    r = next(r for r in st["corners"]["FR"]["rows"] if r["key"] == "TRO")
    assert r["how"] == "mirror" and r["confidence"] == "low" and r["note"] == "mirrored from FL TRO"
    assert np.max(np.abs(np.asarray(r["point"]) - tr["points"]["FR"]["TRO"])) < 1e-6
    # typed in the vehicle frame: the same point
    si.coords("FR", "TRO", [float(x) for x in tr["iso"]["FR"]["TRO"]], "vehicle")
    r = next(r for r in si.state()["corners"]["FR"]["rows"] if r["key"] == "TRO")
    assert np.max(np.abs(np.asarray(r["point"]) - tr["points"]["FR"]["TRO"])) < 1e-6 and r["how"] == "hand"


def test_wrong_typed_tri_gets_a_live_culprit_naming_tri(si_env, monkeypatch):
    monkeypatch.setenv("SUSPKIN_STEP_LIVE_SYNC", "1")
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "wrong.step", layout="creo", naming="unnamed", omit=NO_FRONT_TIE_RODS)
    _load(si, tr["path"])
    si.express({"front": 230.0, "rear": 230.0})
    si.fill(str(_other_frame_file(tmp / "team2.yaml")))
    assert si.live_wait()["live"]["FL"]["state"] == "ok"
    iso = {k: np.asarray(v, float) for k, v in tr["iso"]["FL"].items()}
    bad = _radial_tri(iso)
    st = si.coords("FL", "TRI", [float(x) for x in tr["R"].T @ bad + tr["origin"]])
    st = si.live_wait()
    lv = st["live"]["FL"]
    assert lv["state"] == "fail", lv
    p = lv["problems"][0]
    assert p["key"] == "TRI" and p["culprits"][0] == "TRI" and p["link"] == "tie rod"
    assert "the tie rod (TRO to TRI)" in p["text"] and "TRI is probably wrong (TRI typed by hand)" in p["text"]
    # the check step says the same, with where to go and what to do
    v = si.validate()
    assert not v["ok"]
    iss = [i for i in v["issues"] if "probably wrong" in i["text"]]
    assert iss and iss[0]["goto"] == {"step": 3, "corner": "FL", "key": "TRI"} and "Check TRI" in iss[0]["fix"]
    assert all(i["fix"] and i["goto"] for i in v["issues"])
