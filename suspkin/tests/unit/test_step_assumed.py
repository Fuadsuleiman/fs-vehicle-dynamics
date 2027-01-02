"""The STEP import's assumed steering (the steering not designed yet) after the skip: it follows its geometry (placed
again on every point change), and once its points or the points it rests on move, nothing calls it assumed or zero
any more (the checker, describe, the report and the simulation measure it). The review's scripts as tests."""
from __future__ import annotations

import os

import numpy as np
import pytest
import yaml

from conftest import ROOT
from suspkin.cad.demo import realistic_car
from suspkin.model.hardpoints import load_hardpoints

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
NO_FRONT = ("FL:tie_rod", "FR:tie_rod", "FL:steering", "FR:steering")
NO_REAR = ("RL:tie_rod", "RR:tie_rod")
LR = {"front": 230.0, "rear": 230.0}


@pytest.fixture(scope="module")
def env(tmp_path_factory):
    from suspkin.server.http import App
    tmp = tmp_path_factory.mktemp("assumed")
    os.environ.setdefault("SUSPKIN_CACHE", str(tmp / "cache"))
    os.environ.setdefault("SUSPKIN_RECENT", str(tmp / "recent.json"))
    app = App("test")
    yield app, tmp
    app.step.worker.stop()


@pytest.fixture(autouse=True)
def _sync_live(monkeypatch):
    monkeypatch.setenv("SUSPKIN_STEP_LIVE_SYNC", "1")


def _row(st, c, k):
    return next(r for r in st["corners"][c]["rows"] if r["key"] == k)


def _bump(path_or_hf):
    from suspkin.sweeps import sweep
    hf = path_or_hf if hasattr(path_or_hf, "corners") else load_hardpoints(path_or_hf)
    t = sweep(hf, bump=(-25.0, 25.0, 5.0))
    i0 = list(t["bump_mm"]).index(0.0)
    return float(t["bump_steer_deg_per_m"][i0]), float(np.nanmax(t["toe_deg"]) - np.nanmin(t["toe_deg"]))


def _v(si, c, k):
    return np.asarray(si.to_vehicle(si._point(c, k)), float)


def _left(hf):
    return next(c for c in hf.corners.values() if not c.mirrored)


def _skipped_car(app, tmp, name, omit=NO_FRONT, which="front", **kw):
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / f"{name}.step", layout="creo", naming=kw.pop("naming", "named"),
                       origin=(5.0, -20.0, 320.0), omit=omit, **kw)
    si.load(str(tr["path"]))
    si.express(LR)
    st = si.express(LR, frame_ok=True, skip_steering=[which])
    assert st["express"]["next"] == 4 and st["validation"]["ok"], st["validation"]["errors"]
    return si, tr, st


@pytest.mark.parametrize("which", ["front", "rear"])
def test_t1_skip_on_a_rack_and_on_toe_links_gives_zero_bump_steer_on_both_corners(env, which):
    """t1: the rack (front) and the toe links (rear); both corners, and each corner as its own document."""
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, f"t1{which}", omit=NO_FRONT if which == "front" else NO_REAR, which=which,
                              naming="unnamed")
    rec = st["skipped"][which]["steering"]
    corners = ("FL", "FR") if which == "front" else ("RL", "RR")
    assert rec["corners"] == {c: ["TRO", "TRI"] for c in corners} and 100 < rec["tie_rod_mm"] < 700
    assert ("tie rods" if which == "front" else "toe links") in rec["text"]
    for c in corners:
        for k in ("TRO", "TRI"):
            assert _row(st, c, k)["how"] == "assumed"
        doc, why = si._corner_doc(c)
        assert doc is not None, why
        p = tmp / f"t1{which}_{c}.yaml"
        p.write_text(yaml.safe_dump(doc), encoding="utf-8")
        bs, rng = _bump(p)
        assert abs(bs) < 0.05 and rng < 0.02, (c, bs, rng)
    si.export(app, str(tmp / f"t1{which}.yaml"), overwrite=True)
    hf = load_hardpoints(tmp / f"t1{which}_{which}.yaml")
    asm = _left(hf).provenance["assumed"]
    assert asm["steering"] == ["TRI", "TRO"] and set(asm["values"]) == {"TRI", "TRO"} and asm["signature"]
    assert abs(_bump(hf)[0]) < 0.05


def test_t2_toe_set_after_the_skip_places_the_steering_again(env):
    """t2: free uprights turned in the CAD, the toe set after the skip: the assumed tie rods follow (zero again)."""
    from suspkin.diagnostics.run import diagnose_corner
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, "t2", naming="unnamed", options={"upright_turn_deg": {"FL": 4.0, "FR": 4.0}})
    tro0 = _v(si, "FL", "TRO")
    st = si.set_frame({"toe": {"front": 1.5}})
    assert _row(st, "FL", "TRO")["how"] == "assumed" and _row(st, "FL", "TRI")["how"] == "assumed"
    assert np.linalg.norm(_v(si, "FL", "TRO") - tro0) > 0.1     # placed again, not left behind
    st = si.express(LR, frame_ok=True)
    assert si.validate()["ok"]
    si.export(app, str(tmp / "t2.yaml"), overwrite=True)
    hf = load_hardpoints(tmp / "t2_front.yaml")
    assert abs(_bump(hf)[0]) < 0.05
    rep = diagnose_corner(_left(hf), hf)
    assert [(f.id, f.severity) for f in rep.findings if f.id.startswith("steering")] == [("steering.assumed", "info")]


@pytest.mark.parametrize("mode", ["same", "moved"])
def test_t3_revised_file_keeps_the_assumed_steering_and_places_it_again(env, mode):
    """t3: picks with an assumed steering on a revised STEP file: still assumed (how, note, low), the skip record
    back, and placed again on the moved wishbones (zero bump steer, not the old points)."""
    from suspkin.cad.pick.assume import LABEL
    from suspkin.diagnostics.run import diagnose_corner
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, f"t3a{mode}")
    si.save_picks(str(tmp / f"t3{mode}.picks.yaml"), overwrite=True)
    tri0 = _v(si, "FL", "TRI")
    mv = {} if mode == "same" else {f"{c}:{b}": [0.0, 0.0, 6.0] for c in ("FL", "FR")
                                    for b in ("upper_wishbone", "upright", "lower_wishbone")}
    tr2 = realistic_car(FRONT, REAR, tmp / f"t3b{mode}.step", layout="creo", naming="named", origin=(5.0, -20.0, 320.0),
                        omit=NO_FRONT, move=mv, options={"steering_wheel": True})
    si.load(str(tr2["path"]))
    st = si.load_picks(str(tmp / f"t3{mode}.picks.yaml"))
    assert not st["relocation"]["same_file"] and "front" in st["skipped"]
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            r = _row(st, c, k)
            assert (r["status"], r["how"], r["confidence"], r["note"]) == ("confirmed", "assumed", "low", LABEL), r
    si.express(LR, frame_ok=True)
    v = si.validate()
    assert v["ok"], v["errors"]
    assert any("front steering not designed" in a for a in v["assumed"])
    assert not [i for i in v["issues"] if "typed" in i["text"]]
    moved = float(np.linalg.norm(_v(si, "FL", "TRI") - tri0))
    assert (moved < 1e-6) if mode == "same" else (moved > 0.5)
    si.export(app, str(tmp / f"t3{mode}.yaml"), overwrite=True)
    hf = load_hardpoints(tmp / f"t3{mode}_front.yaml")
    assert abs(_bump(hf)[0]) < 0.05
    rep = diagnose_corner(_left(hf), hf)
    assert [(f.id, f.severity) for f in rep.findings if f.id.startswith("steering")] == [("steering.assumed", "info")]
    d = app.session.describe()
    assert d["axles"]["front"]["assumed"]["state"] == "assumed"
    assert d["axles"]["front"]["points"]["TRI"]["source"] == LABEL


def test_t4_main_app_edit_makes_the_assumed_steering_stale_and_measured(env, tmp_path):
    """t4: after the export, a wishbone point edited in the main app: describe, the checker and the report no longer
    call the steering assumed or zero; the bump steer is measured (and here, it is large)."""
    from suspkin.app.report import report_data, write_pdf, write_xlsx
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, "t4")
    si.export(app, str(tmp / "t4.yaml"), overwrite=True)
    s = app.session
    d = s.describe()
    assert d["axles"]["front"]["assumed"]["state"] == "assumed"
    rep = s.check("fs")
    assert [(f["id"], f["severity"]) for f in rep["findings"] if "steer" in f["id"]] == [("steering.assumed", "info")]
    assert any(k.startswith("steering.bump_steer [") for k in rep["skipped"])
    rd = report_data(s)
    static = {x["key"]: x for x in rd["axles"]["front"]["static"]}
    assert static["bump_steer_deg_per_m"]["assumed"] and static["bump_steer_deg_per_m"]["label"].endswith("(assumed)")
    assert static["toe_deg"]["assumed"] and not static.get("camber_deg", {}).get("assumed")
    assert rd["axles"]["front"]["steer"]["note"]
    assert {p["key"]: p["label"] for p in rd["axles"]["front"]["points"]}["TRI"].endswith("(assumed)")
    assert any(a["what"].startswith("Front steering") and a["value"] == "assumed for zero bump steer" for a in rd["assumed"])
    assert not rd["axles"]["rear"]["assumed_steering"]
    write_xlsx(rd, tmp_path / "r.xlsx")
    write_pdf(rd, tmp_path / "r.pdf")
    import openpyxl
    wb = openpyxl.load_workbook(tmp_path / "r.xlsx")
    cells = " ".join(str(c.value) for ws in wb for row in ws.iter_rows() for c in row if c.value is not None)
    assert "Bump steer (assumed)" in cells or "(assumed)" in cells
    assert "assumed for zero bump steer" in cells
    # the simulation setup and compare say it too
    from suspkin.app.compare import _assumptions
    from suspkin.cad.pick.assume import file_assumptions
    assert any("front steering assumed" in x for x in file_assumptions(tmp / "t4_front.yaml", tmp / "t4_rear.yaml"))
    assert any("steering assumed" in x for x in _assumptions(s)["front"]) and not _assumptions(s)["rear"]
    # the design moves on: the lower ball joint 20 mm up
    lbj = d["axles"]["front"]["points"]["LBJ"]["xyz"]
    s.edit("front", "LBJ", [lbj[0], lbj[1], lbj[2] + 20.0])
    assert abs(_bump(s.edited("front"))[0]) > 1.0
    d = s.describe()
    assert d["axles"]["front"]["assumed"]["state"] == "stale"
    assert "no longer gives zero bump steer" in d["axles"]["front"]["points"]["TRI"]["note"]
    rep = s.check("fs")
    steer = {f["id"]: f["severity"] for f in rep["findings"] if "steer" in f["id"]}
    assert steer.get("steering.assumed") == "warning" and steer.get("steering.bump_steer") in ("warning", "critical")
    assert not any(k.startswith("steering.bump_steer [") for k in rep["skipped"])
    rd = report_data(s)
    static = {x["key"]: x for x in rd["axles"]["front"]["static"]}
    assert "moved" in static["bump_steer_deg_per_m"]["label"] and abs(static["bump_steer_deg_per_m"]["value"]) > 1.0
    assert any(a["what"].startswith("Front steering") and a["value"] == "assumed, then moved" for a in rd["assumed"])
    assert any("assumed steering moved" in x for x in _assumptions(s)["front"])


@pytest.mark.parametrize("mode", ["ubj", "tro"])
def test_t5_wizard_edit_after_the_skip_places_the_steering_again(env, mode):
    """t5: in the wizard, after the skip, a corrected ball joint (the assumed tie rod placed again) or the real outer
    tie-rod point typed (only the inner point stays assumed, placed for it)."""
    from suspkin.diagnostics.run import diagnose_corner
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, f"t5{mode}")
    tri0 = _v(si, "FL", "TRI")
    if mode == "ubj":
        for c, sg in (("FL", 1), ("FR", -1)):
            v = _v(si, c, "UBJ")
            si.coords(c, "UBJ", [v[0], v[1] - sg * 15.0, v[2] + 10.0], "vehicle")
    else:
        for c in ("FL", "FR"):
            si.coords(c, "TRO", [float(x) for x in tr["iso"][c]["TRO"]], "vehicle")
    st = si.state()
    assert _row(st, "FL", "TRI")["how"] == "assumed"
    assert _row(st, "FL", "TRO")["how"] == ("assumed" if mode == "ubj" else "hand")
    assert np.linalg.norm(_v(si, "FL", "TRI") - tri0) > 1.0
    rec = st["skipped"]["front"]["steering"]
    assert rec["corners"] == ({"FL": ["TRO", "TRI"], "FR": ["TRO", "TRI"]} if mode == "ubj" else {"FL": ["TRI"], "FR": ["TRI"]})
    v = si.validate()
    assert v["ok"], v["errors"]
    si.export(app, str(tmp / f"t5{mode}.yaml"), overwrite=True)
    hf = load_hardpoints(tmp / f"t5{mode}_front.yaml")
    hp = _left(hf)
    assert hp.provenance["assumed"]["steering"] == (["TRI", "TRO"] if mode == "ubj" else ["TRI"])
    assert abs(_bump(hf)[0]) < 0.05
    rep = diagnose_corner(hp, hf)
    assert [(f.id, f.severity) for f in rep.findings if f.id.startswith("steering")] == [("steering.assumed", "info")]


def test_put_back_one_row_clears_the_skip_and_an_origin_move_does_not_assume_again(env):
    """Put back (or Undo on one assumed row): the row is missing again and stays so through an origin move; the skip
    record says only what is still assumed, and goes when nothing is."""
    app, tmp = env
    si, tr, st = _skipped_car(app, tmp, "putback")
    st = si.unconfirm("FL", "TRO")                       # Undo on one assumed row
    assert _row(st, "FL", "TRO")["status"] == "missing" and _row(st, "FL", "TRI")["how"] == "assumed"
    assert st["skipped"]["front"]["steering"]["corners"] == {"FL": ["TRI"], "FR": ["TRO", "TRI"]}
    st = si.set_frame({"loaded_radius": {"front": 236.0, "rear": 236.0}})     # the origin moves
    assert _row(st, "FL", "TRO")["status"] == "missing" and _row(st, "FL", "TRO")["how"] is None
    st = si.skip("FL", "TRI", undo=True)                 # Put back: every assumed row of the axle
    for c in ("FL", "FR"):
        for k in ("TRO", "TRI"):
            assert _row(st, c, k)["status"] == "missing" and _row(st, c, k)["how"] is None, (c, k)
    assert "front" not in (st.get("skipped") or {})
    st = si.set_frame({"loaded_radius": {"front": 230.0, "rear": 230.0}})
    assert all(_row(st, c, k)["status"] == "missing" for c in ("FL", "FR") for k in ("TRO", "TRI"))
    assert "front" not in (st.get("skipped") or {})
    assert not any("steering" in a for a in si.validate()["assumed"])


def test_skipping_one_side_never_replaces_the_other_sides_cad_tie_rod(env):
    """Only FL's tie rod is missing in the CAD: the skip assumes FL's and leaves FR's CAD points as they are; the
    project's cad.assumed names FL only."""
    from suspkin.app.project import load_project
    app, tmp = env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "oneside.step", layout="creo", naming="named", origin=(5.0, -20.0, 320.0),
                       omit=("FL:tie_rod",))
    si.load(str(tr["path"]))
    st = si.express(LR)
    if st["express"]["next"] == 2:
        st = si.express(LR, frame_ok=True)
    fr = {k: np.array(si._point("FR", k), float) for k in ("TRO", "TRI") if si._point("FR", k) is not None}
    st = si.skip("FL", "TRO")
    assert _row(st, "FL", "TRO")["how"] == "assumed"
    for k, p in fr.items():
        r = _row(st, "FR", k)
        assert r["how"] != "assumed" and np.allclose(si._point("FR", k), p), k
    assert set(st["skipped"]["front"]["steering"]["corners"]) == {"FL"}
    st = si.express(LR, frame_ok=True)
    assert si.validate()["ok"]
    si.export(app, str(tmp / "oneside.yaml"), overwrite=True)
    cad = load_project(tmp / "oneside.yaml").raw["cad"]["assumed"]["front"]["steering"]
    assert set(cad["corners"]) == {"FL"}


def test_t9_damper_skip_is_visible_after_the_export_and_can_be_put_back(env):
    """t9: a damper not designed yet, skipped: the hardpoint file says so (provenance), the checker reports it as an
    info item, describe has it; Put back restores the damper on what it was attached to."""
    app, tmp = env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "t9.step", layout="creo", naming="named", origin=(5.0, -20.0, 320.0),
                       omit=("RL:damper", "RR:damper"))
    si.load(str(tr["path"]))
    st = si.express(LR)
    if st["express"]["next"] == 2:
        st = si.express(LR, frame_ok=True)
    att0 = st["topology"]["rear"]["damper"]["attach"]
    st = si.skip("RL", "DC")
    assert st["topology"]["rear"]["damper"] == {"attach": "none"} and st["skipped"]["rear"]["damper"]["was"] == att0
    st = si.skip("RL", "DC", undo=True)
    assert st["topology"]["rear"]["damper"] == {"attach": att0} and "rear" not in (st.get("skipped") or {})
    assert any(r["key"] == "DC" for r in st["corners"]["RL"]["rows"])
    si.skip("RL", "DC")
    v = si.validate()
    assert v["ok"], v["errors"]
    si.export(app, str(tmp / "t9.yaml"), overwrite=True)
    hp = _left(load_hardpoints(tmp / "t9_rear.yaml"))
    assert hp.provenance["skipped"]["damper"]
    rep = app.session.check("fs")
    sk = [f for f in rep["findings"] if f["id"] == "topology.skipped"]
    assert sk and sk[0]["severity"] == "info" and "damper" in sk[0]["title"]
    assert app.session.describe()["axles"]["rear"]["skipped"]


def test_t8_zero_bump_steer_on_varied_geometry_and_its_refusals():
    """t8: the synthesis on other layouts (pullrod, direct acting, inclined axes, near-parallel arms, the outer
    point given at any height on the kingpin) is zero bump steer by the sweep; it raises, never falls back to 0."""
    from suspkin.cad.pick.assume import zero_bump_steer

    def corner(path):
        doc = yaml.safe_load(open(path, encoding="utf-8"))
        blk = next(b for b in doc["corners"] if b.get("side", "left") == "left" and "points" in b)
        return doc, blk["points"]

    def check(path, mod=None, tro=None, tmp=None):
        doc, pts = corner(path)
        if mod:
            mod(pts)
        P = {k: np.asarray(v, float) for k, v in pts.items() if k not in ("TRO", "TRI")}
        if tro is not None:
            P["TRO"] = np.asarray(tro, float)
        res = zero_bump_steer(P)
        pts["TRO"], pts["TRI"] = [float(x) for x in res["TRO"]], [float(x) for x in res["TRI"]]
        p = tmp / "t8.yaml"
        p.write_text(yaml.safe_dump(doc), encoding="utf-8")
        bs, rng = _bump(p)
        assert abs(bs) < 0.05 and rng < 0.02, (path, bs, rng)

    import tempfile
    from pathlib import Path
    tmp = Path(tempfile.mkdtemp())
    ex = os.path.join(ROOT, "data", "examples")
    for path in (FRONT, REAR, os.path.join(ex, "double_wishbone_pullrod.yaml"),
                 os.path.join(ex, "double_wishbone_direct_acting.yaml")):
        check(path, tmp=tmp)

    def anti(pts):
        for k, dz in (("UF", 25.0), ("UR", -25.0), ("LF", 15.0), ("LR", -15.0)):
            pts[k][2] += dz

    def parallel(pts):
        pts["UF"][1] = pts["LF"][1] + (pts["UBJ"][1] - pts["LBJ"][1])
        pts["UR"][1] = pts["UF"][1]
    check(FRONT, anti, tmp=tmp)
    check(FRONT, parallel, tmp=tmp)
    _, pts = corner(FRONT)
    lbj, ubj = np.asarray(pts["LBJ"], float), np.asarray(pts["UBJ"], float)
    for f in (0.0, 0.5, 1.0):
        check(FRONT, tro=lbj + f * (ubj - lbj) + np.array([-70.0, 0.0, 0.0]), tmp=tmp)
    # refusals, never a silent 0: a point missing, the ball joint on the wishbone's pivot axis, a tie rod longer
    # or shorter than any real one
    import suspkin.cad.pick.assume as assume
    P = {k: np.asarray(v, float) for k, v in pts.items() if k not in ("TRO", "TRI")}
    with pytest.raises(ValueError, match="is needed"):
        zero_bump_steer({k: v for k, v in P.items() if k != "UBJ"})
    lf, lr = P["LF"], P["LR"]
    with pytest.raises(ValueError):
        zero_bump_steer({**P, "LBJ": lf + 0.5 * (lr - lf)})
    old = assume.TIE_ROD_MM
    try:
        assume.TIE_ROD_MM = (100.0, 200.0)
        with pytest.raises(ValueError, match="mm long"):
            zero_bump_steer(P)
    finally:
        assume.TIE_ROD_MM = old


def test_assumed_status_follows_the_points():
    """The signature: unchanged points are assumed; a moved input is stale; a moved assumed point is stale for the
    rest; every assumed point moved is a designed steering (None). Frame-invariant (distances)."""
    from suspkin.cad.pick.assume import assumed_status, signature
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    pts = {k: np.asarray(v, float) for k, v in next(b for b in doc["corners"] if "points" in b)["points"].items()}
    rec = {"steering": ["TRI", "TRO"], "note": "n", "signature": signature(pts, ["TRI", "TRO"])}
    assert assumed_status(pts, rec)["state"] == "assumed"
    R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    assert assumed_status({k: R @ v + 7.0 for k, v in pts.items()}, rec)["state"] == "assumed"
    st = assumed_status({**pts, "UBJ": pts["UBJ"] + [0.0, 0.0, 2.0]}, rec)
    assert st["state"] == "stale" and "no longer gives zero bump steer" in st["note"]
    st = assumed_status({**pts, "TRO": pts["TRO"] + [0.0, 0.0, 2.0]}, rec)
    assert st["state"] == "stale" and st["keys"] == ["TRI"] and st["changed"] == ["TRO"]
    assert assumed_status({**pts, "TRO": pts["TRO"] + [0.0, 0.0, 2.0], "TRI": pts["TRI"] + [0.0, 1.0, 0.0]}, rec) is None


def test_skips_survive_a_relabel_and_an_undo_snapshot_and_a_topology_change_ends_a_damper_skip(env):
    """A symmetry skip is kept through a relabel (a toe change); the express undo snapshot puts the skips back; a
    topology that gives the axle a damper again ends its damper skip."""
    app, tmp = env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "skips.step", layout="creo", naming="named")
    si.load(str(tr["path"]))
    si.express(LR)
    si.express(LR, frame_ok=True)
    si.skip("FR", "LF")
    st = si.set_frame({"toe": {"front": 0.4}})                  # relabels the points
    assert _row(st, "FR", "LF")["status"] == "skipped"
    snap = si._snapshot()
    si.skip("RL", "DC")
    assert "damper" in si.state()["skipped"]["rear"]
    si._restore(snap)
    assert "rear" not in (si.state().get("skipped") or {})
    si.skip("RL", "DC")
    st = si.set_topology({"axle": "rear", "rod": "pushrod"})
    assert st["topology"]["rear"]["damper"] == {"attach": "rocker"} and "rear" not in (st.get("skipped") or {})


def test_zero_bump_steer_places_tro_for_a_kept_tri():
    """0.3.2 fix: only TRO assumed, TRI kept (CAD or mirrored). TRO used to go on the arm at the wheel centre's height
    with the kept TRI unchanged: about -130 deg/m of bump steer. Now TRO is placed for that TRI: the tie rod keeps
    its length over the three poses, and a sweep of the corner gives no bump steer."""
    from suspkin.cad.pick.assume import zero_bump_steer
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    blk = next(b for b in doc["corners"] if "points" in b)
    P = {k: np.asarray(v, float) for k, v in blk["points"].items()}
    res = zero_bump_steer({k: v for k, v in P.items() if k != "TRO"})
    assert res["tri_given"] and not res["tro_given"]
    assert np.allclose(res["TRI"], P["TRI"]) and res["check_mm"] < 1e-6
    doc2 = yaml.safe_load(open(FRONT, encoding="utf-8"))
    b2 = next(b for b in doc2["corners"] if "points" in b)
    b2["points"]["TRO"] = [float(x) for x in res["TRO"]]
    from suspkin.model.hardpoints import load_hardpoints_dict
    from suspkin.sweeps import sweep
    t = sweep(load_hardpoints_dict(doc2), bump=(-25.0, 25.0, 5.0))
    i0 = list(t["bump_mm"]).index(0.0)
    assert abs(float(t["bump_steer_deg_per_m"][i0])) < 0.05


def test_skip_the_outer_tie_rod_point_on_one_side_only_gives_zero_bump_steer(env):
    """The STEP wizard: the FR tie rod missing from the CAD (mirrored from FL by the express step), then FR TRO
    skipped alone. Before 0.3.2 the FR corner had -131 deg/m of bump steer; both corners are now zero."""
    app, tmp = env
    si = app.step
    tr = realistic_car(FRONT, REAR, tmp / "oneside.step", layout="creo", naming="unnamed",
                       origin=(5.0, -20.0, 320.0), omit=("FR:tie_rod",))
    si.load(str(tr["path"]))
    si.express(LR)
    si.express(LR, frame_ok=True)
    tri0 = _v(si, "FR", "TRI")
    st = si.skip("FR", "TRO")
    assert _row(st, "FR", "TRO")["how"] == "assumed" and _row(st, "FR", "TRI")["how"] != "assumed"
    assert np.allclose(_v(si, "FR", "TRI"), tri0)               # the kept inner point is not moved
    for c in ("FL", "FR"):
        doc, why = si._corner_doc(c)
        assert doc is not None, why
        p = tmp / f"oneside_{c}.yaml"
        p.write_text(yaml.safe_dump(doc), encoding="utf-8")
        bs, rng = _bump(p)
        assert abs(bs) < 0.05, (c, bs)
