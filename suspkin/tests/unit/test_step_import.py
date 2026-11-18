"""Automatic hardpoint recognition (``suspkin.cad.pick.detect``) and the STEP import routes
(``suspkin.server.step_import``) on synthetic STEP assemblies built by ``suspkin.cad.demo.realistic_car`` (members
made of parts: bushes, spherical bearings, rod ends, a rocker with a pivot bore and eyes, a coil-over, an upright
with clevis lugs and a hub bearing bore, rim and tyre). Never a team's CAD. Skipped cleanly without OCP."""
import json
import os
import urllib.error
import urllib.request

import numpy as np
import pytest
import yaml

from conftest import ROOT

pytest.importorskip("OCP")

from suspkin.cad.demo import realistic_car  # noqa: E402
from suspkin.cad.pick import PickSession, load_assembly, relocate, typed_point  # noqa: E402
from suspkin.cad.pick.detect import detect, label, propose_bodies  # noqa: E402
from suspkin.model.corner import build_corner  # noqa: E402
from suspkin.model.frames import rotation_from_axes  # noqa: E402
from suspkin.model.hardpoints import load_hardpoints  # noqa: E402
from suspkin.server.visuals import body_points, chassis_points  # noqa: E402

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
PULL = os.path.join(ROOT, "data", "examples", "double_wishbone_pullrod.yaml")
TOL = 1e-3          # the brief: every hardpoint within 0.001 mm (measured: about 1e-12 mm)


def _car(tmp, name, front=FRONT, **kw):
    p = tmp / f"{name}.step"
    tr = realistic_car(front, REAR, p, **kw)
    return tr, load_assembly(p, mesh=False)


def _check_all(tr, det, frame=None, corners=("FL", "FR", "RL", "RR")):
    lab = label(det, frame)
    worst = 0.0
    for c in corners:
        cc = lab["corners"][c]
        assert not cc["missing"], (c, cc["missing"])
        assert set(cc["proposals"]) == set(tr["points"][c]), c
        for k, p in cc["proposals"].items():
            assert p.snap.status == "exact", (c, k)
            err = float(np.max(np.abs(p.point - tr["points"][c][k])))
            assert err < TOL, (c, k, err)
            worst = max(worst, err)
    return lab, worst


@pytest.fixture(scope="module")
def unnamed(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("unnamed")
    tr, asm = _car(tmp, "unnamed", layout="creo", naming="unnamed", origin=(12.5, -30.0, 400.0))
    return tr, asm, detect(asm)


def test_unnamed_pushrod_car_every_hardpoint_found_and_labelled(unnamed):
    tr, asm, det = unnamed
    assert len(det.wheels) == 4
    fr = det.frame
    assert (fr.forward_code, fr.up_code) == ("+Z", "+Y") and fr.confidence == "high"
    lab, worst = _check_all(tr, det)
    assert worst < 1e-9
    for c in ("FL", "RL"):
        assert all(p.confidence == "high" for p in lab["corners"][c]["proposals"].values())
    top = {c: lab["corners"][c]["topology"] for c in ("FL", "RL")}
    assert top["FL"]["steering"]["type"] == "rack" and top["RL"]["steering"]["type"] == "fixed_toe_link"
    assert top["FL"]["rod"] == {"type": "pushrod", "attach": "lower_wishbone"}
    # evidence and alternatives come with every proposal; nothing is assigned anywhere
    p = lab["corners"]["FL"]["proposals"]["LF"]
    assert any("bush" in e for e in p.evidence) and p.faces
    assert lab["corners"]["FL"]["proposals"]["LBJ"].alternatives


def test_pullrod_variant(tmp_path):
    tr, asm = _car(tmp_path, "pull", front=PULL, layout="iso8855", naming="named")
    lab, _ = _check_all(tr, detect(asm))
    assert lab["corners"]["FL"]["topology"]["rod"] == {"type": "pullrod", "attach": "upper_wishbone"}
    assert lab["corners"]["RL"]["topology"]["rod"] == {"type": "pushrod", "attach": "lower_wishbone"}


def test_odd_names_do_not_mislead(tmp_path):
    """Members named after other members (the lower arm called 'upper A-arm'), German and random part names."""
    tr, asm = _car(tmp_path, "odd", layout="solidworks", naming="odd")
    det = detect(asm)
    assert (det.frame.forward_code, det.frame.up_code) == ("-Z", "+Y")
    _check_all(tr, det)


@pytest.mark.parametrize("layout,unit", [("catia", "m"), ("iso8855", "in"), ("creo", "mm")])
def test_frames_and_units(tmp_path, layout, unit):
    tr, asm = _car(tmp_path, f"{layout}_{unit}", layout=layout, unit=unit, naming="unnamed", origin=(100.0, 20.0, -50.0))
    assert asm.units["step_length_unit"] == unit
    det = detect(asm)
    fwd, up = {"catia": ("-X", "+Z"), "iso8855": ("+X", "+Z"), "creo": ("+Z", "+Y")}[layout]
    assert (det.frame.forward_code, det.frame.up_code) == (fwd, up)
    _check_all(tr, det)


def test_car_off_the_cad_axes_gets_a_rotation(tmp_path):
    from scipy.spatial.transform import Rotation
    R = Rotation.from_euler("xyz", [3.0, -2.0, 25.0], degrees=True).as_matrix() @ rotation_from_axes("+Z", "+Y")
    tr, asm = _car(tmp_path, "rot", rotation=R, naming="unnamed")
    det = detect(asm)
    assert det.frame.forward_code is None and np.allclose(det.frame.R, R, atol=1e-9)
    _check_all(tr, det)


def test_missing_parts_are_reported_not_guessed(tmp_path):
    tr, asm = _car(tmp_path, "missing", naming="named", omit=("FL:tie_rod", "RL:damper"))
    lab = label(detect(asm))
    fl, rl = lab["corners"]["FL"], lab["corners"]["RL"]
    assert set(fl["missing"]) == {"TRO", "TRI"} and "tie rod" in fl["missing"]["TRO"]
    assert {"RD", "DC"} <= set(rl["missing"])
    for c, cc in lab["corners"].items():           # what was found is still exact
        for k, p in cc["proposals"].items():
            assert np.max(np.abs(p.point - tr["points"][c][k])) < TOL, (c, k)


def test_unit_hint_suggests_metres_for_a_tiny_model(tmp_path):
    """A model drawn in metres in a file whose header says mm: the hint suggests metres (x1000), and a detection
    with that unit override finds every hardpoint exactly (thresholds are in true mm)."""
    from suspkin.cad.pick.detect import unit_hint
    tr = realistic_car(FRONT, REAR, tmp_path / "m.step", layout="creo", naming="unnamed", unit="m")
    t = (tmp_path / "m.step").read_text(encoding="utf-8")
    t2 = t.replace("SI_UNIT($,.METRE.)", "SI_UNIT(.MILLI.,.METRE.)")
    assert t2 != t
    (tmp_path / "m_as_mm.step").write_text(t2, encoding="utf-8")
    asm = load_assembly(tmp_path / "m_as_mm.step", mesh=False)
    assert asm.units["step_length_unit"] == "mm"
    hint = unit_hint(asm)
    assert not hint["ok"] and hint["suggest_scale"] == 1000.0 and "metres" in hint["message"]
    det = detect(asm, scale=1000.0)
    lab = label(det)
    for c in ("FL", "FR", "RL", "RR"):
        cc = lab["corners"][c]
        assert not cc["missing"] and set(cc["proposals"]) == set(tr["points"][c])
        for k, p in cc["proposals"].items():
            assert np.max(np.abs(p.point * 1000.0 - tr["points"][c][k])) < TOL, (c, k)
            assert p.confidence == "high", (c, k)


def test_part_bodies_from_the_features(unnamed):
    tr, asm, det = unnamed
    bodies, fixed, spin = {}, {}, {}
    for ax, f in (("front", FRONT), ("rear", REAR)):
        m = build_corner(next(c for c in load_hardpoints(f).corners.values() if c.side == "left"))
        for c in (("FL", "FR") if ax == "front" else ("RL", "RR")):
            bodies[c], fixed[c] = body_points(m), chassis_points(m)
            spin[c] = (tr["points"][c]["WC"], tr["points"][c]["SP"])
    res = propose_bodies(det.features, det.names, tr["points"], bodies, fixed, spin)
    wrong = {n: (res.get(i, {}).get("body"), tr["bodies"][n]) for i, n in enumerate(det.names)
             if i in res and res[i]["body"] != tr["bodies"][n]}
    assert not wrong
    undecided = [n for i, n in enumerate(det.names) if i not in res]
    assert len(undecided) == 1 and tr["bodies"][undecided[0]] == "chassis"       # the frame tubes
    kinds = {res[i]["body"].split(":")[-1] for i in res}
    assert {"damper_body", "damper_shaft", "damper", "rack", "rocker", "upright", "tie_rod", "toe_link"} <= kinds


def test_revised_step_relocates_every_pick(tmp_path):
    """Picks confirmed on one STEP are found again in a revision where a member moved and the rest is unchanged."""
    tr, asm = _car(tmp_path, "rev_a", naming="named", layout="creo")
    lab = label(detect(asm))
    s = PickSession(lab["corners"]["FL"]["topology"], corner_id="FL", step=asm)
    for k, p in lab["corners"]["FL"]["proposals"].items():
        assert s.assign(k, p.snap)["ok"]
    s.assign_typed("CP", tr["points"]["FL"]["WC"] + np.array([0.0, -230.0, 0.0]))
    tr2 = realistic_car(FRONT, REAR, tmp_path / "rev_b.step", layout="creo", naming="named",
                        move={"FL:upper_wishbone": [0.0, 0.0, 2.0]})
    rep = relocate(s, tmp_path / "rev_b.step")
    st = {k: v["status"] for k, v in rep["points"].items()}
    assert set(st.values()) <= {"unchanged", "moved"}, st
    moved = {k for k, v in st.items() if v == "moved"}
    assert moved == {"UF", "UR", "UBJ"}
    for k in moved:
        assert np.allclose(rep["session"].assignments[k].point, tr2["points"]["FL"][k] + tr["R"].T @ [0, 0, 2.0],
                           atol=1e-9)
    assert rep["session"].assignments["CP"].status == "typed"


def test_typed_points_are_labelled_and_round_trip(tmp_path):
    tr, asm = _car(tmp_path, "typed", naming="named")
    lab = label(detect(asm))
    s = PickSession(lab["corners"]["FL"]["topology"], corner_id="FL", step=asm)
    assert s.assign_typed("LF", [1.0, 2.0, 3.0])["ok"]
    assert s.assignments["LF"].status == "typed" and not s.assignments["LF"].exact
    assert not typed_point([1.0, float("nan"), 0.0], asm.sha256).ok
    doc = s.to_picks()
    s2 = PickSession.from_picks(doc)
    assert s2.assignments["LF"].status == "typed"
    bad = json.loads(json.dumps(doc))
    bad["points"]["LF"]["status"] = "exact"
    with pytest.raises(ValueError):
        PickSession.from_picks(bad)


# ================================================================================================= server routes

@pytest.fixture(scope="module")
def server(tmp_path_factory):
    from suspkin.server.http import start_in_thread
    tmp = tmp_path_factory.mktemp("srv")
    os.environ.setdefault("SUSPKIN_CACHE", str(tmp / "cache"))
    os.environ.setdefault("SUSPKIN_RECENT", str(tmp / "recent.json"))
    tr = realistic_car(FRONT, REAR, tmp / "car.step", layout="creo", naming="unnamed", origin=(12.5, -30.0, 400.0))
    httpd, app, port = start_in_thread()
    yield f"http://127.0.0.1:{port}", app, tr, tmp
    app.step.worker.stop()
    httpd.shutdown()


def call(base, path, body=None):
    req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={"X-Suspkin-Token": "test", "Content-Type": "application/json"},
                                 method="GET" if body is None else "POST")
    try:
        with urllib.request.urlopen(req, timeout=600) as r:
            d = r.read()
            return r.status, json.loads(d) if r.headers["Content-Type"] == "application/json" else d
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_routes_errors_are_clear(server):
    base, app, tr, tmp = server
    assert call(base, "/api/step/state")[1]["loaded"] in (False, True)
    for body, msg in (({"path": ""}, "STEP file's path"), ({"path": "rel.step"}, "full path"),
                      ({"path": str(tmp / "none.step")}, "no such file"), ({"path": str(tmp / "recent.json")}, None)):
        code, out = call(base, "/api/step/load", body)
        assert code == 400 and (msg is None or msg in out["error"]), out


def test_routes_whole_import_and_open(server):
    base, app, tr, tmp = server
    code, st = call(base, "/api/step/load", {"path": str(tr["path"])})
    assert code == 200, st
    assert st["summary"] == {"confirmed": 0, "proposed": 64, "missing": 0, "high": 64, "skipped": 0, "found_auto": 0,
                             "found_auto_conf": {"high": 0, "medium": 0, "low": 0}}
    code, mesh = call(base, "/api/step/mesh")
    assert code == 200 and mesh[:4] == b"SKF1"
    # export before the frame and the points are confirmed: refused with the reasons
    code, out = call(base, "/api/step/export", {"path": str(tmp / "early.yaml")})
    assert code == 400 and "not confirmed" in out["error"]
    assert call(base, "/api/step/frame", {"confirm": True})[0] == 400          # the loaded radius is needed
    code, st = call(base, "/api/step/frame", {"loaded_radius": {"front": 230, "rear": 230}, "confirm": True})
    assert code == 200 and st["frame"]["confirmed"] and np.allclose(st["origin"], [12.5, -30.0, 400.0], atol=1e-9)
    # a click on the FL lower ball joint's sphere gives an exact preview; a fit is never assigned without consent
    row = next(r for r in st["corners"]["FL"]["rows"] if r["key"] == "LBJ")
    # the click is a mesh point, up to the chord error off the exact sphere: the centre does not depend on it
    hit = (np.asarray(tr["points"]["FL"]["LBJ"]) + [0.0, 13.0, 0.0]).tolist()
    code, pv = call(base, "/api/step/snap", {"face": row["faces"][0], "hit": hit})
    assert code == 200 and pv["results"][0]["status"] == "exact"
    assert np.allclose(pv["results"][0]["point"], tr["points"]["FL"]["LBJ"], atol=1e-9)
    code, st = call(base, "/api/step/assign", {"corner": "FL", "key": "LBJ", "face": row["faces"][0],
                                               "mode": "sphere_centre"})
    assert code == 200 and next(r for r in st["corners"]["FL"]["rows"] if r["key"] == "LBJ")["source"] == "picked"
    code, out = call(base, "/api/step/assign", {"corner": "FL", "key": "LBJ", "face": row["faces"][0],
                                                "mode": "sphere_fit"})
    assert code == 400 and "fit" in out["error"]
    assert call(base, "/api/step/choose", {"corner": "FL", "key": "LF", "index": 99})[0] == 400
    code, st = call(base, "/api/step/confirm", {"all_high": True})
    assert st["summary"]["confirmed"] == 64
    assert call(base, "/api/step/alias", {"corner": "FL", "key": "LBJ", "alias": "front lower ball joint"})[0] == 200
    code, v = call(base, "/api/step/validate", {})
    assert code == 200 and v["ok"], v["errors"]
    assert v["axles"]["front"]["kinematics"]["mobility"]["ok"]
    code, parts = call(base, "/api/step/parts", {})
    assert not [p for p in parts["parts"] if p["body"] and p["body"] != tr["bodies"][p["path"]]]
    code, out = call(base, "/api/step/parts", {"pattern": "*PRT000[1-3]", "body": "nonsense"})
    assert code == 400
    code, out = call(base, "/api/step/export", {"path": str(tmp / "car_proj.yaml")})
    assert code == 200, out
    assert {os.path.basename(f) for f in out["written"]} == {"car_proj_front.yaml", "car_proj_rear.yaml",
                                                             "car_proj.yaml", "car_proj.picks.yaml"}
    proj = yaml.safe_load((tmp / "car_proj.yaml").read_text(encoding="utf-8"))
    assert proj["cad"]["frame"] == {"forward": "+Z", "up": "+Y"} and proj["cad"]["step"] == "car.step"
    assert len(proj["cad"]["assign"]) == len(tr["bodies"])
    cad = out["cad"]
    assert all(p["body"] == tr["bodies"][p["path"]] for p in cad["parts"])
    assert app.session.project is not None and app.session.cad is not None
    # the opened car's kinematics are the known car's
    from suspkin.sweeps import sweep
    for ax in ("front", "rear"):
        a = sweep(str(tmp / f"car_proj_{ax}.yaml"), bump=(-25, 25, 5), steer=(-10, 10, 5) if ax == "front" else None)
        b = sweep(os.path.join(GEN, f"{ax}.yaml"), bump=(-25, 25, 5), steer=(-10, 10, 5) if ax == "front" else None)
        for k in ("camber_deg", "toe_deg", "krc_z_mm", "krc_y_mm", "motion_ratio"):
            assert np.nanmax(np.abs(np.asarray(a[k], float) - np.asarray(b[k], float))) < 1e-6, (ax, k)
    # exported again over existing files: refused unless overwrite
    code, out = call(base, "/api/step/export", {"path": str(tmp / "car_proj.yaml"), "open": False})
    assert code == 400 and "already exist" in out["error"]
    # the picks file restores every confirmed point on the same file
    call(base, "/api/step/load", {"path": str(tr["path"])})
    code, st = call(base, "/api/step/picks/load", {"path": str(tmp / "car_proj.picks.yaml")})
    assert code == 200 and st["summary"]["confirmed"] == 64 and st["frame"]["confirmed"]
    lbj = next(r for r in st["corners"]["FL"]["rows"] if r["key"] == "LBJ")
    assert lbj["alias"] == "front lower ball joint" and lbj["source"] == "picked"


def test_cad_rules_with_occurrences_and_length_scale():
    from suspkin.server.visuals import frame_matrix
    T = frame_matrix({"forward": "+Z", "up": "+Y"}, [1.0, 2.0, 3.0], 1000.0)
    assert np.allclose(T[:3, :3] @ [1.0, 2.0, 4.0] + T[:3, 3], [1000.0, 0.0, 0.0])


def test_frame_change_moves_picked_points_to_their_new_corner(server):
    """Swap front and rear relabels every corner (FL becomes RR) and the front/rear pivots: a picked and a typed
    point follow their physical feature to the new corner and name, and are flagged."""
    base, app, tr, tmp = server
    code, st = call(base, "/api/step/load", {"path": str(tr["path"])})
    assert code == 200
    row = next(r for r in st["corners"]["FL"]["rows"] if r["key"] == "LBJ")
    code, st = call(base, "/api/step/assign", {"corner": "FL", "key": "LBJ", "face": row["faces"][0],
                                               "mode": "sphere_centre"})
    assert code == 200
    uf = tr["points"]["FL"]["UF"].tolist()
    assert call(base, "/api/step/coords", {"corner": "FL", "key": "UF", "xyz": uf})[0] == 200
    code, st = call(base, "/api/step/frame", {"swap_front": True})
    assert code == 200
    assert sorted(st["frame_change"]["moved"]) == ["FL LBJ -> RR LBJ", "FL UF -> RR UR"]
    assert not st["frame_change"]["reset"]
    rows = {r["key"]: r for r in st["corners"]["RR"]["rows"]}
    assert rows["LBJ"]["source"] == "picked" and np.allclose(rows["LBJ"]["point"], tr["points"]["FL"]["LBJ"])
    assert rows["UR"]["source"] == "typed" and np.allclose(rows["UR"]["point"], uf)
    assert all(r["source"] not in ("picked", "typed") for r in st["corners"]["FL"]["rows"])
    code, st = call(base, "/api/step/frame", {"swap_front": True})            # and back
    rows = {r["key"]: r for r in st["corners"]["FL"]["rows"]}
    assert rows["LBJ"]["source"] == "picked" and rows["UF"]["source"] == "typed"


def test_picks_file_suffix_overwrite_and_validation(server):
    base, app, tr, tmp = server
    assert call(base, "/api/step/load", {"path": str(tr["path"])})[0] == 200
    code, out = call(base, "/api/step/picks/save", {"path": str(tmp / "mine.v2")})
    assert code == 200 and out["path"].endswith("mine.v2.yaml")
    code, out = call(base, "/api/step/picks/save", {"path": str(tmp / "mine.v2.yaml")})
    assert code == 400 and "already exist" in out["error"]
    assert call(base, "/api/step/picks/save", {"path": str(tmp / "mine.v2.yaml"), "overwrite": True})[0] == 200
    assert not [f for f in os.listdir(tmp) if f.endswith(".tmp")]
    # a picks file with a bad part changes nothing (validated before anything is applied)
    doc = yaml.safe_load((tmp / "mine.v2.yaml").read_text(encoding="utf-8"))
    st0 = call(base, "/api/step/state")[1]
    doc["topology"]["front"] = {"suspension": "double_wishbone", "steering": {"type": "nonsense"}}
    doc["loaded_radius"] = {"front": 999.0}
    (tmp / "bad.picks.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    code, out = call(base, "/api/step/picks/load", {"path": str(tmp / "bad.picks.yaml")})
    assert code == 400 and "not valid" in out["error"]
    st1 = call(base, "/api/step/state")[1]
    assert st1["topology"] == st0["topology"] and st1["loaded_radius"] == st0["loaded_radius"]


def test_picks_and_rules_are_fast_with_thousands_of_parts(tmp_path):
    """The part keys of the picks file and the project's assignment rules are linear in the number of parts (before:
    quadratic per change, 1.6 s for the rules of 5000 parts)."""
    import time
    from types import SimpleNamespace
    from suspkin.server.step_import import StepImport, _rules
    n = 5000
    inst = [{"index": i, "path": f"ASM/P{i % 2500:05d}", "display": f"P{i}", "occurrence": 1 + i // 2500,
             "n_faces": 3, "first_face": 3 * i} for i in range(n)]
    si = StepImport()
    si.info = {"path": str(tmp_path / "x.step"), "sha256": "abc", "instances": inst, "units": {}, "n_faces": 3 * n,
               "warnings": []}
    si.det = SimpleNamespace(wheels=[], notes=[], unit_hint={}, frame=None)
    si.part_changes = {i: "chassis" for i in range(0, n, 2)}
    t0 = time.perf_counter()
    rules = _rules([dict(x, body="chassis") for x in inst])
    si.save_picks(str(tmp_path / "big.picks.yaml"))
    si.part_changes = {}
    si.load_picks(str(tmp_path / "big.picks.yaml"))
    dt = time.perf_counter() - t0
    assert len(rules) == n and len(si.part_changes) == n // 2
    assert dt < 2.0, dt


def test_load_is_cancelled_at_once_and_reopening_never_hangs(server):
    """A file whose reading hangs: the state answers meanwhile (loading, progress), close and cancel stop it at once
    (the worker is killed), and the next load works."""
    import threading
    import time
    base, app, tr, tmp = server
    os.environ["SUSPKIN_TEST_STEP_HANG"] = "1"
    try:
        res = {}
        th = threading.Thread(target=lambda: res.update(r=call(base, "/api/step/load", {"path": str(tr["path"])})))
        th.start()
        time.sleep(1.5)
        t0 = time.perf_counter()
        code, st = call(base, "/api/step/state")
        assert code == 200 and st["loading"] and not st["loaded"] and st["progress"]["path"] == str(tr["path"])
        assert call(base, "/api/step/confirm", {"all_high": True})[0] == 400       # nothing to change meanwhile
        code, st = call(base, "/api/step/close", {})
        assert code == 200 and not st["loading"]
        th.join(10)
        assert not th.is_alive() and res["r"][0] == 400 and "cancelled" in res["r"][1]["error"]
        assert time.perf_counter() - t0 < 5.0
        # the background form answers at once; cancel stops it
        code, st = call(base, "/api/step/load", {"path": str(tr["path"]), "wait": False})
        assert code == 200 and st["loading"]
        t0 = time.perf_counter()
        code, st = call(base, "/api/step/cancel", {})
        assert code == 200 and not st["loading"] and time.perf_counter() - t0 < 3.0
    finally:
        del os.environ["SUSPKIN_TEST_STEP_HANG"]
    code, st = call(base, "/api/step/load", {"path": str(tr["path"])})
    assert code == 200 and st["loaded"] and st["summary"]["proposed"] == 64


def test_a_cancel_before_the_worker_call_still_stops_it():
    """A cancel that lands after the load began but before its worker call cleared the cancel flag: the call sees
    the load is no longer wanted and answers 'cancelled' instead of hanging."""
    import time

    from suspkin.server.step_import import StepImportError, StepWorker
    w = StepWorker()
    t0 = time.perf_counter()
    try:
        with pytest.raises(StepImportError, match="cancelled"):
            w.call("load", {"path": "unused.step", "hang": True}, stale=lambda: True)
    finally:
        w.stop()
    assert time.perf_counter() - t0 < 10.0 and not w.alive()
