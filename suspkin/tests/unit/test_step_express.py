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


def _generic_car():
    """The generic car's points, every corner on its own side (ISO 8855, mm)."""
    f = next(c for c in load_hardpoints(FRONT).corners.values() if c.side == "left")
    r = next(c for c in load_hardpoints(REAR).corners.values() if c.side == "left")
    M = np.array([1.0, -1.0, 1.0])
    P = {("FL", k): np.asarray(v, float) for k, v in f.points.items()}
    P.update({("FR", k): np.asarray(v, float) * M for k, v in f.points.items()})
    P.update({("RL", k): np.asarray(v, float) for k, v in r.points.items()})
    P.update({("RR", k): np.asarray(v, float) * M for k, v in r.points.items()})
    return P


# ================================================================================================= no OpenCascade

def test_rigid_fit_recovers_a_small_motion_and_refuses_a_large_turn():
    """Both point sets are in the STEP file's axes already: an origin shift and a small turn are fitted exactly; a
    turn of 107 deg (other axes) is refused, never fitted."""
    P = _generic_car()
    A = np.array([v for (c, k), v in P.items() if c in ("FL", "FR")])
    R = _roty(1.5) @ _rotz(-0.8)
    f = rigid_fit(A, A @ R.T + [10.0, -2.0, 5.0])
    assert f["ok"] and f["rms_mm"] < 1e-9 and np.allclose(f["R"], R, atol=1e-12) and f["angle_deg"] < 3.0
    R107 = _rotz(107.0)
    f = rigid_fit(A, A @ R107.T + [10.0, -20.0, 5.0])
    assert not f["ok"] and f["code"] == "turn" and "107" in f["why"]
    line = np.outer(np.arange(5.0), [1.0, 2.0, 3.0])
    assert rigid_fit(line, line)["code"] == "line" and rigid_fit(A[:2], A[:2])["code"] == "few"


def test_rigid_fit_never_fits_a_mirrored_or_swapped_file():
    """The reviewer's cases (review44/fit1.py): a coplanar shared set (the four wheel centres, any three points) fits a
    mirrored or left/right-swapped file exactly with a half turn, which put filled points 480 to 700 mm off at
    medium confidence. Coplanar sets, mirror images and large turns are refused."""
    P = _generic_car()
    mir = {k: v * [1.0, -1.0, 1.0] for k, v in P.items()}
    sw = {({"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}[c], k): v for (c, k), v in P.items()}
    wcs = [(c, "WC") for c in ("FL", "FR", "RL", "RR")]
    three = [("FL", "LF"), ("FL", "LR"), ("FL", "LBJ")]
    for name, shared, fp in (("4 WC mirrored", wcs, mir), ("4 WC swapped", wcs, sw), ("3 mirrored", three, mir),
                             ("3 correct", three, P)):
        f = rigid_fit([fp[s] for s in shared], [P[s] for s in shared])
        assert not f["ok"] and f["code"] == "plane", name
    every = [s for s in P if s[0] in ("FL", "FR")]
    for name, fp in (("mirrored", mir), ("swapped", sw)):
        f = rigid_fit([fp[s] for s in every], [P[s] for s in every])
        assert not f["ok"] and f["code"] in ("mirror", "turn"), (name, f.get("code"))
    # near-collinear: two points and one 2 mm off their line, 0.3 mm of noise: refused
    rng = np.random.default_rng(1)
    a, b = P[("FL", "LF")], P[("FL", "LR")]
    pts = np.array([a, b, (a + b) / 2 + [0.0, 0.0, 2.0]])
    assert rigid_fit(pts + rng.normal(0, 0.3, pts.shape), pts)["code"] == "line"


def test_rigid_fit_error_at_the_filled_points():
    """The residual turns into an error at the filled points that grows with their distance from the shared ones."""
    P = _generic_car()
    A = np.array([P[("FL", k)] for k in ("LF", "LR", "UF", "UR", "PI", "RA1", "RA2", "DC")])
    rng = np.random.default_rng(4)
    B = A + rng.normal(0.0, 0.5, A.shape)
    near = rigid_fit(A, B, [P[("FL", "TRI")]])
    far = rigid_fit(A, B, [P[("FL", "TRI")] + [0.0, 2000.0, 0.0]])
    assert near["ok"] and far["fill_err_mm"] > 3.0 * near["fill_err_mm"] and far["lever_mm"] > 2000.0


def test_axle_from_whole_words():
    from types import SimpleNamespace

    from suspkin.cad.pick.fill import _axle_of
    hf = SimpleNamespace(axle=None)
    assert [_axle_of(hf, c, None) for c in ("FL", "front_left", "RR-corner", "rear", "Rocker", "F1", "fl_rl")] == \
        ["front", "front", "rear", "rear", None, None, None]


def test_rod_type_none_parses():
    """A direct-acting damper corner as the STEP import writes it ({type: none}) loads (it crashed ``_keys``)."""
    from suspkin.cad.pick.session import _parse_block
    top, errs = _parse_block({"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]},
                              "rod": {"type": "none"}, "damper": {"attach": "lower_wishbone"}})
    assert not errs and top.rod is None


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


def test_read_source_reports_the_files_own_warnings(tmp_path):
    """A file with left and right swapped by a sign: the loader's warning reaches the report."""
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    for c in doc["corners"]:
        c["points"] = {k: [v[0], -v[1], v[2]] for k, v in c["points"].items()}
    (tmp_path / "mirrored.yaml").write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    src = read_source(tmp_path / "mirrored.yaml")
    assert any("wheel centre is not at y > 0" in n for n in src["notes"])


def _live_job(points, bad=None, sources=None):
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    c = doc["corners"][0]
    src = sources or {k: {"score": 0, "label": "from the CAD"} for k in c["points"]}
    if bad:
        src[bad] = {"score": 4, "label": "typed by hand"}
    return {"corner": "FL", "partner": "FR", "exported": True, "proposed": [], "other": {}, "sources": src,
            "doc": {"schema": "suspkin.hardpoints/1", "name": "x", "axle": "front",
                    "conventions": {"frame": "ISO8855", "units": "mm", "origin": "o"},
                    "corners": [{"id": "FL", "side": "left", "topology": c["topology"],
                                 "points": {k: [float(x) for x in v] for k, v in points.items()},
                                 "wheel": {"loaded_radius": 230.0}}]}}


def test_live_culprit_names_the_typed_point_or_no_one():
    """The reviewer's sweep (review44/culprit1.py): one point typed wrong by 15 to 60 mm at a time. When the corner
    does not solve, the culprit is the typed point, or nobody (a CAD point is never named): a typed RA1 made the
    pushrod lock and PO or PI, both exact CAD points, were blamed."""
    from suspkin.server.step_import import _live_check
    base = {k: np.asarray(v, float) for k, v in yaml.safe_load(open(FRONT, encoding="utf-8"))["corners"][0]
            ["points"].items()}
    rng = np.random.default_rng(0)
    named = {}
    for bad in ("UBJ", "LBJ", "RA1", "RA2", "PO", "LF", "TRI"):
        for _ in range(12):
            P = dict(base)
            P[bad] = P[bad] + rng.normal(0, 1, 3) * rng.uniform(15, 60)
            r = _live_check(_live_job(P, bad))
            if r["state"] != "fail":
                continue
            pr = r["problems"][0]
            assert pr["key"] in (bad, None), (bad, pr["text"])
            assert set(pr["culprits"]) <= {bad}, (bad, pr["culprits"])
            named[bad] = named.get(bad, 0) + (pr["key"] == bad)
    assert named.get("RA1", 0) > 0                  # the rocker axis is part of the pushrod's reach now


def test_culprit_sets_and_no_cad_point_blamed():
    hp = next(iter(load_hardpoints(FRONT).corners.values()))
    P = dict(hp.points)
    P["TRI"] = _radial_tri(P)
    sc = scan(P, hp.topology)
    cad = {k: {"score": 0, "label": "from the CAD"} for k in P}
    out = explain("FL", sc, {"bump": [5.0]}, cad)
    assert out["key"] is None and out["culprits"] == [] and "no typed or uncertain point is suspected" in out["text"]
    # the kingpin decides where TRO goes: a typed UBJ is the suspect of a locking tie rod
    src = dict(cad, UBJ={"score": 4, "label": "typed by hand"})
    out = explain("FL", sc, {"bump": [5.0]}, src)
    assert out["key"] == "UBJ" and "UBJ is probably wrong" in out["text"]
    from suspkin.cad.pick.culprit import link_keys
    assert set(link_keys("pushrod", {"rod_on": "lower_wishbone"})) == {"PO", "PI", "RA1", "RA2", "LF", "LR", "LBJ"}


def test_live_check_is_quick():
    """The reviewer's timing (review44/timing.py): a corner that solves and one that locks, each well under a few
    seconds (they run on every typed point)."""
    import time

    from suspkin.server.step_import import _live_check
    base = {k: np.asarray(v, float) for k, v in yaml.safe_load(open(FRONT, encoding="utf-8"))["corners"][0]
            ["points"].items()}
    t = time.perf_counter()
    assert _live_check(_live_job(base))["state"] == "ok"
    t_ok = time.perf_counter() - t
    P = dict(base)
    P["TRI"] = _radial_tri(P)
    t = time.perf_counter()
    r = _live_check(_live_job(P, "TRI"))
    t_fail = time.perf_counter() - t
    assert r["state"] == "fail" and r["problems"][0]["key"] == "TRI"
    assert t_ok < 10.0 and t_fail < 10.0, (t_ok, t_fail)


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


@pytest.fixture(autouse=True)
def _threaded_live(monkeypatch):
    """The live checks run in their background thread, as in the app (never the synchronous test switch)."""
    monkeypatch.delenv("SUSPKIN_STEP_LIVE_SYNC", raising=False)


def _row(st, c, k):
    return next(r for r in st["corners"][c]["rows"] if r["key"] == k)


def _express(si, lr=(230.0, 230.0)):
    """Accept and check, and Confirm the frame and continue when it stops at a frame below high confidence."""
    st = si.express(None if lr is None else {"front": lr[0], "rear": lr[1]})
    if st["express"]["next"] == 2:
        st = si.express(None if lr is None else {"front": lr[0], "rear": lr[1]}, frame_ok=True)
    return st


def _notie(tmp, name="notie", **kw):
    return realistic_car(FRONT, REAR, tmp / f"{name}.step", layout="creo", naming="unnamed",
                         origin=(5.0, -20.0, 320.0), omit=NO_FRONT_TIE_RODS, **kw)


def _cad(tr, c, k):
    return np.asarray(tr["points"][c][k], float)


def test_express_clean_car_to_saved_project_in_one_sequence(si_env):
    """A clean car (frame and every point high): read, Accept and check (frame, every proposal, the checks), save."""
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "clean.step", layout="creo", naming="unnamed", origin=(12.5, -30.0, 400.0))
    st = si.load(str(tr["path"]))
    assert st["summary"]["proposed"] == 64 and not st["frame"]["confirmed"] and st["frame"]["confidence"] == "high"
    assert st["axes"] == {"aligned": True, "axes": {"X": "left", "Y": "up", "Z": "forward"}}
    st = si.express({"front": 230.0, "rear": 230.0})
    ex = st["express"]
    assert ex["next"] == 4 and not ex["missing"] and ex["n_accepted"] == 64 and ex["accepted"] == []
    assert st["validation"]["ok"], st["validation"]["errors"]
    out = si.export(app, str(tmp / "clean_proj.yaml"))
    assert len(out["written"]) == 4 and app.session.project is not None


def test_express_stops_at_a_doubtful_frame_and_never_takes_low_points(si_env):
    """A frame below high stops at step 2 with the reason in one line (nothing accepted); Confirm the frame and
    continue goes on, with the frame first in the list and an item per axle whose uprights are free (the toe used and
    where it came from). A low point (a mirror image with nothing in the CAD to snap to) is never accepted."""
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "rl.step", layout="creo", naming="named",
                       omit=NO_FRONT_TIE_RODS + ("RL:tie_rod",))
    st = si.load(str(tr["path"]))
    conf = st["frame"]["confidence"]
    assert conf != "high"
    st = si.express(None)
    ex = st["express"]
    assert ex["next"] == 2 and ex["frame"]["confidence"] == conf and ex["frame"]["why"]
    assert "\n" not in st["message"] and "Confirm the frame and continue" in st["message"]
    assert not st["frame"]["confirmed"] and st["summary"]["confirmed"] == 0
    assert any("radius of the tyre drawn in the CAD" in n for n in ex["notes"])
    st = si.express(None, frame_ok=True)
    ex = st["express"]
    assert st["frame"]["confirmed"] and ex["accepted"][0]["kind"] == "frame"
    toe = [a for a in ex["accepted"] if a.get("kind") == "toe"]
    assert {a["axle"] for a in toe} >= {"front"} and all(a["step"] == 2 for a in toe)
    assert "nothing holds them in the CAD" in toe[0]["what"]
    low = {(x["corner"], x["key"]) for x in ex["low"]}
    assert ("RL", "TRI") in low                     # nothing on the chassis to snap it to: a mirror image, low
    assert ("RL", "TRO") in {(a["corner"], a["key"]) for a in ex["accepted"] if a.get("suggested")}   # its clevis
    assert not low & {(a["corner"], a["key"]) for a in ex["accepted"]}
    for c, k in low:
        assert _row(st, c, k)["status"] == "proposed"
    assert ex["next"] == 3 and all(a["confidence"] in ("medium", "high") for a in ex["accepted"] if a["corner"])


def test_express_toe_item_for_turned_free_uprights(si_env):
    """The reviewer's free uprights (review44/e2e_free.py): both front uprights sit turned 4 deg in the CAD: the
    list says they are turned back to 0 deg toe by default, and where that came from."""
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "free", options={"upright_turn_deg": {"FL": 4.0, "FR": 4.0}})
    si.load(str(tr["path"]))
    st = _express(si)
    toe = [a for a in st["express"]["accepted"] if a.get("kind") == "toe" and a["axle"] == "front"]
    assert toe and "+0.00 deg toe (the default: the steer removed, the static toe kept)" in toe[0]["what"]


def test_vehicle_frame_points_follow_the_origin(si_env):
    """The reviewer's 28 mm (review44/e2e_free.py): a point typed in the vehicle frame with the CAD tyre's radius as
    the loaded radius moved by the correction made later. It keeps its vehicle coordinates now; typing in the vehicle
    frame needs a confirmed frame; a frame change resets it (listed)."""
    from suspkin.server.step_import import StepImportError
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "veh")
    si.load(str(tr["path"]))
    v = [float(x) for x in tr["iso"]["FL"]["TRI"]]
    with pytest.raises(StepImportError, match="confirm the frame first"):
        si.coords("FL", "TRI", v, "vehicle")
    st = _express(si, None)                         # the CAD tyre's radius
    tyre = st["loaded_radius"]["front"]
    assert abs(tyre - 230.0) > 5.0
    si.coords("FL", "TRI", v, "vehicle")
    si.mirror("FR", "TRI")
    st = si.set_frame({"loaded_radius": {"front": 230.0, "rear": 230.0}})
    assert st["message"].startswith(f"The origin moved {abs(tyre - 230.0):.1f} mm") and "2 point(s)" in st["message"]
    assert np.max(np.abs(np.asarray(_row(st, "FL", "TRI")["point"]) - _cad(tr, "FL", "TRI"))) < 1e-6
    assert np.max(np.abs(np.asarray(_row(st, "FR", "TRI")["point"]) - _cad(tr, "FR", "TRI"))) < 1e-6
    assert np.max(np.abs(np.asarray(_row(st, "FL", "TRI")["vehicle"]) - v)) < 1e-6
    st = si.set_frame({"swap_front": True})
    assert any("typed in the vehicle frame or mirrored" in x for x in st["frame_change"]["reset"])


def test_fill_from_a_file_in_another_frame_and_its_gates(si_env):
    """The front tie rods are not in the CAD: filled from the team's file (CATIA axes, metres, its own origin and a
    small pitch). A mirrored file, a left/right swap, a poor one, a far origin: nothing filled, or filled at low
    confidence with Fill anyway; the worst points are always reported."""
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp)
    si.load(str(tr["path"]))
    st = _express(si)
    ex = st["express"]
    assert ex["next"] == 3 and "validation" not in st
    assert {(m["corner"], m["key"]) for m in ex["missing"]} == {("FL", "TRO"), ("FL", "TRI"), ("FR", "TRO"),
                                                                 ("FR", "TRI")}
    team = _other_frame_file(tmp / "team.yaml")

    def missing():
        return all(_row(si.state(), c, k)["status"] == "missing" for c in ("FL", "FR") for k in ("TRO", "TRI"))
    # mirrored (y negated) and left/right swapped files: refused, nothing filled, the file's own warning shown
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    for c in doc["corners"]:
        c["points"] = {k: [v[0], -v[1], v[2]] for k, v in c["points"].items()}
    (tmp / "mirrored.yaml").write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    f = si.fill(str(tmp / "mirrored.yaml"))["fill"]
    assert not f["ok"] and f["refused"] in ("mirror", "turn") and "y > 0" in f["message"] and missing()
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    doc["corners"][0].update(id="FR", side="right", symmetric_partner="FL")
    (tmp / "swapped.yaml").write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    f = si.fill(str(tmp / "swapped.yaml"))["fill"]
    assert not f["ok"] and f["refused"] in ("mirror", "turn") and missing()
    # one point 4 mm off: under the RMS limit, over the max one: refused with the worst point named
    bad = yaml.safe_load(open(team, encoding="utf-8"))
    bad["corners"][0]["points"]["PI"] = [x + 0.0023 for x in bad["corners"][0]["points"]["PI"]]
    (tmp / "poor.yaml").write_text(yaml.safe_dump(bad, sort_keys=False), encoding="utf-8")
    f = si.fill(str(tmp / "poor.yaml"))["fill"]
    assert not f["ok"] and f["poor"] and f["rms_mm"] < 2.0 and f["max_mm"] > 3.0, f
    assert f["worst"][0]["point"] in ("FL PI", "FR PI") and "nothing was filled" in f["message"] and missing()
    # Fill anyway: low confidence, the RMS in the note
    st = si.fill(str(tmp / "poor.yaml"), accept_poor=True)
    r = _row(st, "FL", "TRO")
    assert st["fill"]["ok"] and r["confidence"] == "low" and "poor alignment (RMS" in r["note"]
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            si.unconfirm(c, k)
    # an origin 80 mm away: asked, then filled exactly
    far = _other_frame_file(tmp / "far.yaml", shift=(80.0, 0.0, -7.0))
    f = si.fill(str(far))["fill"]
    assert not f["ok"] and f["shifted"] and missing()
    f = si.fill(str(far), accept_shift=True)["fill"]
    assert f["ok"] and f["rms_mm"] < 1e-6
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            si.unconfirm(c, k)
    # the team's file
    st = si.fill(str(team))
    f = st["fill"]
    assert f["ok"] and f["rms_mm"] < 1e-6 and f["n_shared"] == 28 and f["worst"], f
    assert sorted(f["filled"]) == ["FL TRI", "FL TRO", "FR TRI", "FR TRO"]
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            r = _row(st, c, k)
            assert r["source"] == "typed" and r["confidence"] == "medium" and r["note"] == "from team.yaml"
            assert np.max(np.abs(np.asarray(r["point"]) - _cad(tr, c, k))) < 1e-6, (c, k)
    st = si.live_wait()
    assert st["live"]["FL"]["state"] == "ok", st["live"]["FL"]
    v = si.validate()
    assert v["ok"], v["errors"]
    typed = [i for i in v["issues"] if "filled from team.yaml" in i["text"]]
    assert {i["goto"]["corner"] for i in typed} == {"FL", "FR"} and all("Check them" in i["fix"] for i in typed)
    si.export(app, str(tmp / "notie_proj.yaml"), open_=False)


def test_fill_refused_when_only_the_wheels_are_shared(si_env):
    """The reviewer's critical case (review44/e2e_mirror.py): a car whose CAD holds only its wheels shares only the
    four (coplanar) wheel centres with a file: never filled, even from a mirrored file."""
    app, tmp = si_env
    si = app.step
    mem = ["lower_wishbone", "upper_wishbone", "tie_rod", "steering", "rod", "rocker", "damper", "upright"]
    omit = tuple(f"{c}:{m}" for c in ("FL", "FR", "RL", "RR") for m in mem)
    tr = realistic_car(FRONT, REAR, tmp / "wheels.step", layout="creo", naming="named", omit=omit)
    si.load(str(tr["path"]))
    st = _express(si)
    assert st["express"]["next"] == 3
    for name, flip in (("front.yaml", 1.0), ("mirrored.yaml", -1.0)):
        doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
        for c in doc["corners"]:
            c["points"] = {k: [v[0], flip * v[1], v[2]] for k, v in c["points"].items()}
        (tmp / name).write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
        f = si.fill(str(tmp / name))["fill"]
        assert not f["ok"] and not f["filled"], (name, f["message"])
    st = si.state()
    assert all(r["status"] != "confirmed" or r["source"] != "typed" for c in st["corners"].values() for r in c["rows"])


def test_fill_with_a_unit_override(si_env):
    """The reviewer's metres case (review44/e2e_m.py): a model drawn in metres in a file that says mm (scale 1000):
    the fit works in mm, so its limits mean what they say, and the filled points land where they belong."""
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "m", unit="m")
    t = (tmp / "m.step").read_text(encoding="utf-8").replace("SI_UNIT($,.METRE.)", "SI_UNIT(.MILLI.,.METRE.)")
    (tmp / "m_as_mm.step").write_text(t, encoding="utf-8")
    si.load(str(tmp / "m_as_mm.step"))
    si.set_scale(1000.0)
    _express(si)
    st = si.fill(str(_other_frame_file(tmp / "team_m.yaml")))
    assert st["fill"]["ok"], st["fill"]["message"]
    assert np.max(np.abs(np.asarray(_row(st, "FL", "TRI")["point"]) * 1000.0 - _cad(tr, "FL", "TRI"))) < 1e-6


def test_wrong_typed_tri_gets_a_live_culprit_naming_tri(si_env):
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "wrong")
    si.load(str(tr["path"]))
    _express(si)
    si.fill(str(_other_frame_file(tmp / "team2.yaml")))
    assert si.live_wait()["live"]["FL"]["state"] == "ok"
    iso = {k: np.asarray(v, float) for k, v in tr["iso"]["FL"].items()}
    si.coords("FL", "TRI", [float(x) for x in tr["R"].T @ _radial_tri(iso) + tr["origin"]])
    lv = si.live_wait()["live"]["FL"]
    assert lv["state"] == "fail", lv
    p = lv["problems"][0]
    assert p["key"] == "TRI" and p["culprits"][0] == "TRI" and p["link"] == "tie rod"
    assert "the tie rod (TRO to TRI)" in p["text"] and "TRI is probably wrong (TRI typed by hand)" in p["text"]
    v = si.validate()
    assert not v["ok"]
    iss = [i for i in v["issues"] if "probably wrong" in i["text"]]
    assert iss and iss[0]["goto"] == {"step": 3, "corner": "FL", "key": "TRI"} and "Check TRI" in iss[0]["fix"]
    assert all(i["fix"] and i["goto"] for i in v["issues"])


def test_live_results_never_stale(si_env):
    """The reviewer's staleness (review44/e2e_stale.py), with the checks in their thread: after a swap of front and
    rear, after an undo of an alternative, and after typing fast (the superseded checks are dropped, one worker)."""
    import threading
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "stale")
    si.load(str(tr["path"]))
    _express(si)
    si.fill(str(_other_frame_file(tmp / "t.yaml")))
    iso = {k: np.asarray(v, float) for k, v in tr["iso"]["FL"].items()}
    bad = [float(x) for x in tr["R"].T @ _radial_tri(iso) + tr["origin"]]
    si.coords("FL", "TRI", bad)
    st = si.live_wait()
    assert st["live"]["FL"]["state"] == "fail"
    st = si.set_frame({"swap_front": True})
    assert all(v["state"] in ("running", "incomplete") for v in st["live"].values()), st["live"]
    st = si.live_wait()
    fl = st["live"].get("FL") or {}
    assert not (fl.get("state") == "fail" and "TRI typed by hand" in fl.get("text", "")), fl
    st = si.set_frame({"swap_front": True})
    st = si.set_frame({"confirm": True})
    st = si.live_wait()
    # an alternative chosen and undone: the live result is the proposal's again
    rows = {r["key"]: r for r in st["corners"]["RL"]["rows"]}
    k = next(k for k, r in rows.items() if r["alternatives"])
    before = st["live"]["RL"]
    si.choose("RL", k, 0)
    si.live_wait()
    st = si.unconfirm("RL", k)
    assert st["live"]["RL"]["state"] in ("running", "ok", "fail")
    st = si.live_wait()
    assert st["live"]["RL"]["state"] == before["state"] and st["live"]["RL"]["text"] == before["text"]
    # typing fast: one worker thread, the last point's result (the filled points were reset by the swaps: their rows
    # have no CAD proposal to follow; filled again)
    assert si.fill(str(tmp / "t.yaml"))["fill"]["ok"]
    good = [float(x) for x in _cad(tr, "FL", "TRI")]
    for i in range(6):
        si.coords("FL", "TRI", bad if i % 2 == 0 else good)
    n = sum(1 for t in threading.enumerate() if t.name == "suspkin-step-live")
    assert n <= 1
    st = si.live_wait()
    assert st["live"]["FL"]["state"] == "ok"


def test_express_puts_everything_back_when_it_fails(si_env, monkeypatch):
    from suspkin.server.step_import import StepImportError
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "rb.step", layout="creo", naming="unnamed")
    si.load(str(tr["path"]))
    lr0 = dict(si.loaded_radius)

    def boom():
        raise StepImportError("the checks broke")
    monkeypatch.setattr(si, "validate", boom)
    with pytest.raises(StepImportError, match="the checks broke"):
        si.express({"front": 230.0, "rear": 230.0})
    st = si.state()
    assert not st["frame"]["confirmed"] and st["summary"]["confirmed"] == 0 and si.loaded_radius == lr0


def test_skip_the_steering_not_designed_yet_saves_a_car_that_runs(si_env):
    """The user's car has no steering rack yet: the front tie rods are nowhere. 'Skip: not designed yet' assumes
    them for zero bump steer (three-position synthesis), labelled everywhere, and the car saves, loads and runs:
    zero bump steer at design, the setup checker's info item, the steering checks not run ('not measured')."""
    from suspkin.app.project import load_project
    from suspkin.cad.pick.assume import LABEL
    from suspkin.diagnostics.run import diagnose_corner
    from suspkin.sweeps import sweep
    app, tmp = si_env
    si = app.step
    tr = _notie(tmp, "norack")
    si.load(str(tr["path"]))
    st = si.express({"front": 230.0, "rear": 230.0})
    assert st["express"]["next"] == 2 and st["express"]["steering_only"] == ["front"]
    st = si.express({"front": 230.0, "rear": 230.0}, frame_ok=True, skip_steering=["front"])
    ex = st["express"]
    assert ex["next"] == 4 and st["validation"]["ok"], st["validation"]["errors"]
    assert any("front steering not designed" in a for a in st["validation"]["assumed"])
    hint = st["skipped"]["front"]["steering"]["hint"]
    assert "for zero bump steer the inner tie-rod points go at" in hint and "rack about" in hint
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            r = _row(st, c, k)
            assert r["how"] == "assumed" and r["confidence"] == "low" and r["note"] == LABEL
    assert not any("typed" in i["text"] and "TRO" in i["text"] for i in st["validation"]["issues"])
    out = si.export(app, str(tmp / "norack.yaml"))
    assert app.session.project is not None
    d = app.session.describe()
    assert d["axles"]["front"]["assumed"]["steering"] == ["TRI", "TRO"]
    assert d["axles"]["front"]["points"]["TRI"]["source"] == LABEL and "not measured" in \
        d["axles"]["front"]["points"]["TRI"]["note"]
    proj = load_project(tmp / "norack.yaml")
    assert "front steering not designed" in proj.raw["cad"]["assumed"]["front"]["steering"]["text"]
    picks = yaml.safe_load((tmp / "norack.picks.yaml").read_text(encoding="utf-8"))
    assert picks["points"]["FL"]["TRI"]["how"] == "assumed" and "steering" in picks["skipped"]["front"]
    hf = load_hardpoints(tmp / "norack_front.yaml")
    hp = next(c for c in hf.corners.values() if not c.mirrored)
    t = sweep(hf, bump=(-25.0, 25.0, 5.0))
    i0 = list(t["bump_mm"]).index(0.0)
    assert abs(float(t["bump_steer_deg_per_m"][i0])) < 0.05
    assert float(np.nanmax(t["toe_deg"]) - np.nanmin(t["toe_deg"])) < 0.02
    rep = diagnose_corner(hp, hf)
    assumed = [f for f in rep.findings if f.id == "steering.assumed"]
    assert assumed and assumed[0].severity == "info" and "not measured" in assumed[0].why
    assert any(k.startswith("steering.bump_steer") and "not measured" in v for k, v in rep.skipped.items())
    assert not [f for f in rep.findings if f.id.startswith("steering.") and f.id != "steering.assumed"]
    assert len(out["written"]) == 4


def test_skip_a_damper_and_a_symmetry_point(si_env):
    """A damper not designed yet is left out (the corner runs without it); a right-corner point only feeds the
    symmetry check, so it can be skipped; a wishbone point cannot."""
    from suspkin.server.step_import import StepImportError
    app, tmp = si_env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "skipd.step", layout="creo", naming="unnamed")
    si.load(str(tr["path"]))
    si.express({"front": 230.0, "rear": 230.0})
    st = si.skip("RL", "DC")
    assert st["topology"]["rear"]["damper"] == {"attach": "none"}
    assert not any(r["key"] in ("RD", "DC") for r in st["corners"]["RL"]["rows"])
    st = si.skip("FR", "LF")
    assert _row(st, "FR", "LF")["status"] == "skipped"
    with pytest.raises(StepImportError, match="cannot be skipped"):
        si.skip("FL", "LF")
    v = si.validate()
    assert v["ok"], v["errors"]
    assert any("rear damper is left out" in a for a in v["assumed"]) and any("FR LF skipped" in a for a in v["assumed"])
    st = si.skip("RL", "DC", undo=True)
    assert any(r["key"] == "DC" for r in st["corners"]["RL"]["rows"])


@pytest.mark.parametrize("layout,naming,off", [("creo", "unnamed", 0.5), ("creo", "named", 0.5), ("catia", "named", 0.9),
                                               ("solidworks", "odd", 0.3)])
def test_rod_end_on_a_bolted_clevis_is_high_and_exact(tmp_path, layout, naming, off):
    """A rod end whose CAD ball sits up to 1 mm off its bolted clevis (an assembly mate that is not exact) is the
    clevis point by rule: kept high, and on every synthetic car it is the hardpoint exactly (the confident-wrong rule
    holds). Beyond 1 mm it stays medium."""
    from suspkin.cad.pick import load_assembly
    from suspkin.cad.pick.detect import detect, label
    tr = realistic_car(FRONT, REAR, tmp_path / "c.step", layout=layout, naming=naming,
                       options={"rod_end_offset_mm": off, "toe_link_offset_mm": 1.4})
    lab = label(detect(load_assembly(tmp_path / "c.step", mesh=False)))
    raised = 0
    for c, cc in lab["corners"].items():
        for k, p in cc["proposals"].items():
            err = float(np.linalg.norm(p.point - tr["points"][c][k]))
            if p.confidence == "high":
                assert err < 1e-6, (c, k, err)
            if any("the clevis point is the rod end's hardpoint" in e for e in p.evidence):
                raised += 1
                assert err < 1e-9, (c, k, err)
            if any("disagree by 1.4" in e for e in p.evidence):
                assert p.confidence != "high", (c, k)
    # the four pushrod outer ends are raised; the unnamed car's offset pushrods are not recognised as pushrods at all
    # (missing, never wrong), so nothing is raised there and the exactness above is what holds
    assert raised == (0 if naming == "unnamed" else 4), raised
    if naming == "unnamed":
        assert all(cc["proposals"].get("PO") is None or cc["proposals"]["PO"].confidence != "high"
                   for cc in lab["corners"].values())


def _clevis_car(tmp_path, monkeypatch, name, *, ball_along=0.0, bolt_off=0.0):
    """A car whose rear toe-link rod ends are mated off their clevis: (a) the ball shifted ``ball_along`` mm along the
    bolt (an asymmetric spacer stack), or (b) the bolt part ``bolt_off`` mm off its lug bores."""
    import suspkin.cad.demo as demo
    cm0, re0, tb0, cyl0 = demo.corner_members, demo._rod_end, demo._tube_between, demo._cyl
    cur = {}

    def cm(P, top, tag, side, rack, options=None):
        cur["P"], cur["tag"] = P, tag
        return cm0(P, top, tag, side, rack, options)

    def on_link(c):
        P = cur.get("P")
        return P is not None and cur["tag"].startswith("R") and any(
            k in P and np.linalg.norm(np.asarray(c, float) - P[k]) < 1e-9 for k in ("TRO", "TRI"))

    def shifted(c):
        return np.asarray(c, float) + np.array([0.0, 0.0, ball_along]) if ball_along and on_link(c) else c

    def cyl(c, d, r, L):
        if bolt_off and abs(r - 3.5) < 1e-9 and abs(L - 24.0) < 1e-9 and on_link(c):
            c = np.asarray(c, float) + np.array([bolt_off, 0.0, 0.0])
        return cyl0(c, d, r, L)
    monkeypatch.setattr(demo, "corner_members", cm)
    monkeypatch.setattr(demo, "_rod_end", lambda c, toward, bolt, r: re0(shifted(c), shifted(toward), bolt, r))
    monkeypatch.setattr(demo, "_tube_between", lambda a, b, *args: tb0(shifted(a), shifted(b), *args))
    monkeypatch.setattr(demo, "_cyl", cyl)
    tr = realistic_car(FRONT, REAR, tmp_path / f"{name}.step", layout="creo", naming="named")
    monkeypatch.undo()
    return tr


@pytest.mark.parametrize("case", ["a_ball_along_the_bolt", "b_bolt_off_its_bores"])
def test_clevis_point_is_not_raised_when_the_ball_or_the_bolt_disagree(tmp_path, monkeypatch, case):
    """The clevis rule raises a rod end to high only when the ball, the bolt axis and the lug bores agree within
    0.1 mm: (a) the ball 0.8 mm along its bolt, (b) the bolt 0.5 mm off its bores stay medium."""
    from suspkin.cad.pick import load_assembly
    from suspkin.cad.pick.detect import detect, label
    tr = _clevis_car(tmp_path, monkeypatch, case, **({"ball_along": 0.8} if case.startswith("a") else {"bolt_off": 0.5}))
    det = detect(load_assembly(tmp_path / f"{case}.step", mesh=False))
    lab = label(det)
    for c in ("RL", "RR"):
        for k in ("TRO", "TRI"):
            p = lab["corners"][c]["proposals"][k]
            assert p is not None and p.confidence != "high", (c, k, p.confidence, p.evidence[:1])
            assert not any("the clevis point is the rod end's hardpoint" in e for e in p.evidence)
            j = det.joints[p.joint]
            if case.startswith("a") and j.clevis:
                assert j.clevis["axial"] > 0.5
