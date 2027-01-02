"""Guided entry (``server.guided``): the hardpoint workbook asked one value at a time. Typing a known car's points in
one by one, in a CAD frame of the user's own, gives that car back; the entry survives a restart; a wrong point is
warned about beside its step."""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np
import pytest

from suspkin.io.workbook import spec as S
from suspkin.io.workbook.fill import car_points
from suspkin.server.guided import GuidedEntry, store_path
from suspkin.server.http import App
from suspkin.server.session import SessionError

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"
# a CAD frame like many teams': X to the left, Y up, Z forward (in mm), the origin 1000 mm behind the front axle
FRAME = {"units": "mm", "forward": "+Z", "up": "+Y", "mirror": True}
ORIGIN_CAD = [0.0, 0.0, 1000.0]


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_GUIDED", str(tmp_path / "guided.json"))
    monkeypatch.setenv("SUSPKIN_RECENT", str(tmp_path / "recent.json"))
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    return App("t")


def to_cad(p_mm) -> list[float]:
    """A suspkin point (x forward, y left, z up; mm) in the test's CAD frame."""
    from suspkin.model.frames import rotation_from_axes
    R = rotation_from_axes(FRAME["forward"], FRAME["up"])
    return [float(v) for v in R.T @ np.asarray(p_mm, float) + np.array(ORIGIN_CAD)]


def example_points():
    opts, pts, _extra = car_points({"front": EXAMPLE / "front.yaml", "rear": EXAMPLE / "rear.yaml"})
    return opts, pts


def start(app, **over):
    opts, _ = example_points()
    body = {**FRAME, **over}
    for ax in ("front", "rear"):
        o = opts[ax]
        body[ax] = {"topology": o.topology, "layout": o.layout, "steering": o.steering}
    return app.route("POST", "/api/guided/start", body)


def test_the_steps_are_the_workbooks_rows_in_the_words_of_the_workbook(app):
    st = start(app)
    assert st["active"] and st["at"] == 0 and st["total"] == len(st["steps"]) > 40
    ids = [s["id"] for s in st["steps"]]
    assert ids[0] == "setup:car_name" and "origin" in ids[:4]
    # each needed point of the left corners, once; no right corners when the right side mirrors the left
    opts, _ = example_points()
    for ax, sheet in (("front", "FL"), ("rear", "RL")):
        want = {r.key for r in S.corner_rows(opts[ax]) if S.needed(r.key, opts[ax]) != "no"}
        got = {s["key"] for s in st["steps"] if s["kind"] == "point" and s["sheet"] == sheet}
        assert got == want
    assert not any(s.get("sheet") in ("FR", "RR") for s in st["steps"])
    first_point = next(s for s in st["steps"] if s["kind"] == "point")
    assert first_point["key"] == "WC" and first_point["label"] == "Wheel centre"      # the wheel first
    cp = next(s for s in st["steps"] if s.get("key") == "CP")
    assert cp["required"] is False                                                     # the contact patch is optional
    assert [g["name"] for g in st["groups"]][:2] == ["The car", "Front left corner"]
    assert st["groups"][-1]["name"] == "Car data"
    # the frame in words, for the labels of the three fields
    assert st["config"]["axes"] == {"X": "to the car's left", "Y": "up", "Z": "forward"}
    assert st["current"]["id"] == "setup:car_name" and st["can_finish"] is False
    # an asymmetric car is asked for its right corners too
    assert any(s.get("sheet") == "FR" for s in start(app, mirror=False)["steps"])


def test_typing_a_known_car_in_gives_that_car_back(app, tmp_path):
    opts, pts = example_points()
    st = start(app)
    st = app.route("POST", "/api/guided/set", {"id": "setup:car_name", "value": "Typed car"})
    assert st["at"] == 1 and st["car"] == "Typed car" and st["can_finish"] is True
    app.route("POST", "/api/guided/set", {"id": "origin", "value": ORIGIN_CAD})
    n_points = 0
    for s in st["steps"]:
        if s["kind"] != "point":
            continue
        ax = "front" if s["sheet"] == "FL" else "rear"
        p = pts[s["sheet"]].get(s["key"])
        if p is None:                                           # the example has no contact patch point: skipped
            st = app.route("POST", "/api/guided/set", {"id": s["id"], "value": None})
            continue
        st = app.route("POST", "/api/guided/set", {"id": s["id"], "value": [str(v) for v in to_cad(p)]})   # as typed
        n_points += 1
        assert not next(x for x in st["steps"] if x["id"] == s["id"])["warnings"], (s["id"], st["steps"])
        assert opts[ax] is not None
    assert n_points >= 28 and st["progress"]["done"] == n_points + 2
    # the picture of a point step: the reference corner in two views and the user's own points in the same two
    st = app.route("POST", "/api/guided/goto", {"at": next(s["n"] for s in st["steps"] if s["id"] == "point:FL:UBJ")})
    pic = st["current"]["picture"]
    assert pic["key"] == "UBJ" and set(pic["reference"]["points"]["UBJ"]) == {"front", "side"}
    assert any(m["family"] == "upper" and "UBJ" in m["keys"] for m in pic["reference"]["members"])
    own = pic["own"]["points"]["UBJ"]["mm"]
    assert own == pytest.approx([float(v) for v in pts["FL"]["UBJ"]], abs=1e-6)        # back in suspkin's frame
    assert ["UF", "UBJ"] in pic["own"]["lines"] and ["LBJ", "UBJ"] in pic["own"]["lines"]
    # no contact patch was given, so the loaded radius of each axle is needed, and the entry says so
    need = {x["id"]: x["required"] for x in st["steps"]}
    assert need["setup:front.loaded_radius"] is True and need["setup:rear.loaded_radius"] is True
    assert any("loaded tyre radius" in m for m in st["missing_required"])
    for ax, sheet in (("front", "FL"), ("rear", "RL")):
        st = app.route("POST", "/api/guided/set", {"id": f"setup:{ax}.loaded_radius", "value": float(pts[sheet]["WC"][2])})
    assert st["missing_required"] == []
    # car data: one value typed, the rest left for later
    app.route("POST", "/api/guided/set", {"id": "setup:car.mass_kg", "value": 281})

    out = app.route("POST", "/api/guided/finish", {"path": str(tmp_path / "typed.xlsx")})
    assert Path(out["path"]).is_file() and out["workbook"]["loaded"] and out["workbook"]["car"] == "Typed car"
    assert out["workbook"]["summary"]["missing"] == 0
    with pytest.raises(SessionError, match="already exist"):
        app.route("POST", "/api/guided/finish", {"path": str(tmp_path / "typed.xlsx")})
    # the workbook import's own checks pass and its export opens the car
    v = app.route("POST", "/api/workbook/validate", {})
    assert not [i for i in v["issues"] if i["severity"] == "error"], v["issues"]
    ex = app.route("POST", "/api/workbook/export", {"path": str(tmp_path / "car" / "typed.yaml")})
    assert ex["guided_done"] is True and ex["model"]["name"] == "Typed car"
    # the car is the example, point for point
    got = app.session.describe()["axles"]
    ref = App("t2")
    ref.route("POST", "/api/open", {"path": str(EXAMPLE / "project.yaml")})
    want = ref.session.describe()["axles"]
    for ax in ("front", "rear"):
        for k, p in want[ax]["points"].items():
            if k == "CP":
                continue
            assert got[ax]["points"][k]["xyz"] == pytest.approx(p["xyz"], abs=1e-3), (ax, k)
    assert app.session.project.vehicle.get("mass_kg") == 281
    # exported: the entry kept on disk is gone
    assert app.route("GET", "/api/guided/state", {}) == {"active": False, "waiting": None}
    assert not store_path().exists()


def test_a_wrong_point_is_warned_about_beside_its_step(app, tmp_path):
    opts, pts = example_points()
    start(app)
    app.route("POST", "/api/guided/set", {"id": "origin", "value": ORIGIN_CAD})
    wc = to_cad(pts["FL"]["WC"])
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": wc})
    assert not st["steps"][st["at"] - 1]["warnings"]
    # the left corner's ball joint typed with the sign of the lateral axis flipped
    lbj = to_cad(pts["FL"]["LBJ"])
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:LBJ", "value": [-lbj[0], lbj[1], lbj[2]], "stay": True})
    assert st["current"]["id"] == "point:FL:LBJ"
    assert any("on the car's right" in w and "sign of your X" in w for w in st["current"]["warnings"])
    # a pivot typed in metres into a millimetre entry: the wishbone would be far too short
    app.route("POST", "/api/guided/set", {"id": "point:FL:LBJ", "value": lbj})
    lf = to_cad(pts["FL"]["LF"])
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:LF", "value": [lbj[0] + 0.2, lbj[1], lbj[2] + 0.3], "stay": True})
    assert any("Lower wishbone, front leg would be" in w for w in st["current"]["warnings"])
    # two joints in one place
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:LF", "value": lbj, "stay": True})
    assert any("same place as Lower ball joint" in w for w in st["current"]["warnings"])
    # the wheel centre with the wrong origin: far off the ground
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": [wc[0], wc[1] + 900.0, wc[2]], "stay": True})
    assert any("above the ground" in w for w in st["current"]["warnings"])
    assert st["progress"]["warnings"] >= 2
    # Next is one call: a value that draws a warning stays on its row, one that draws none goes on to the next
    at = st["at"]
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": [wc[0], wc[1] + 900.0, wc[2]], "stay": "warned"})
    assert st["at"] == at and st["current"]["id"] == "point:FL:WC" and st["current"]["warnings"]
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": wc, "stay": "warned"})
    assert st["at"] == at + 1 and st["current"]["id"] != "point:FL:WC"
    # corrected, the warnings are gone
    app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": wc})
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:LF", "value": lf})
    assert st["progress"]["warnings"] == 0
    # not numbers: refused in words, the step keeps its value
    with pytest.raises(SessionError, match="Y is not a number"):
        app.route("POST", "/api/guided/set", {"id": "point:FL:LF", "value": [1, "abc", 3]})
    with pytest.raises(SessionError, match="needs a name"):
        app.route("POST", "/api/guided/set", {"id": "setup:car_name", "value": "  "})
    with pytest.raises(SessionError, match="one of"):
        app.route("POST", "/api/guided/set", {"id": "setup:category", "value": "rally"})
    with pytest.raises(SessionError, match="needs a name"):
        app.route("POST", "/api/guided/finish", {"path": str(tmp_path / "never.xlsx")})


def test_an_entry_survives_a_restart_and_can_be_discarded(app, tmp_path):
    _, pts = example_points()
    start(app)
    app.route("POST", "/api/guided/set", {"id": "setup:car_name", "value": "Half done"})
    app.route("POST", "/api/guided/set", {"id": "point:FL:WC", "value": to_cad(pts["FL"]["WC"])})
    st = app.route("POST", "/api/guided/set", {"id": "point:FL:SP", "value": None})          # skipped
    at = st["at"]
    doc = json.loads(store_path().read_text(encoding="utf-8"))
    assert doc["values"]["point:FL:SP"][1] == "skipped" and doc["values"]["setup:car_name"][0] == "Half done"
    # another engine process: nothing active, but the entry is waiting and resumes where it was
    again = App("t3")
    opt = again.route("GET", "/api/guided/options", {})
    assert opt["active"] is False and opt["waiting"]["name"] == "Half done" and opt["waiting"]["done"] == 2
    st2 = again.route("POST", "/api/guided/start", {"resume": True})
    assert st2["at"] == at and st2["car"] == "Half done"
    assert next(s for s in st2["steps"] if s["id"] == "point:FL:WC")["status"] == "done"
    assert next(s for s in st2["steps"] if s["id"] == "point:FL:SP")["status"] == "skipped"
    # going back and forward
    assert again.route("POST", "/api/guided/goto", {"at": 0})["current"]["id"] == "setup:car_name"
    assert again.route("POST", "/api/guided/goto", {"at": 10 ** 6})["current"] is None       # past the last: the end page
    assert again.route("POST", "/api/guided/discard", {}) == {"active": False}
    assert not store_path().exists()
    with pytest.raises(SessionError, match="no unfinished entry"):
        again.route("POST", "/api/guided/start", {"resume": True})
    with pytest.raises(SessionError, match="two different axes"):
        again.route("POST", "/api/guided/start", {"forward": "+X", "up": "-X"})
    assert isinstance(GuidedEntry().state(), dict) and shutil is not None
