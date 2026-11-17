"""Regression tests for the independent app review (desktop server, saving, compare, report, imports).

Each test names the finding it guards. The cars are copies of the bundled generic FS car in a temporary folder."""
from __future__ import annotations

import json
import math
import os
import shutil
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.server.session import Session, SessionError, _left

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"
TOKEN = "audit-token"


def generic_copy(folder: Path, thresholds: dict | None = None, name: str = "project.yaml") -> Path:
    """The generic car copied to ``folder`` (project, front, rear), optionally with a ``check_thresholds`` file."""
    folder.mkdir(parents=True, exist_ok=True)
    for f in ("front.yaml", "rear.yaml"):
        shutil.copy(GENERIC / f, folder / f)
    doc = yaml.safe_load((GENERIC / "project.yaml").read_text(encoding="utf-8"))
    if thresholds is not None:
        (folder / "limits").mkdir(exist_ok=True)
        (folder / "limits" / "th.yaml").write_text(yaml.safe_dump(thresholds), encoding="utf-8")
        doc["check_thresholds"] = "limits/th.yaml"
    p = folder / name
    p.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return p


def nudge(s: Session, axle: str = "front", key: str = "TRO", dx: float = 0.5) -> None:
    v = [float(x) for x in _left(s.files[axle]).points[key]]
    v[0] += dx
    s.edit(axle, key, v)


# ------------------------------------------------------------------ 1. check_thresholds after an edit
STRICT = {"short_link_warning_mm": 1000.0}          # every link is "short": one warning per link and corner


def test_checker_keeps_the_project_thresholds_after_an_edit(tmp_path):
    s = Session()
    s.open(str(generic_copy(tmp_path / "car", STRICT)))
    plain = Session()
    plain.open(str(generic_copy(tmp_path / "plain")))
    before = s.check("fs")["counts"]
    assert before["warning"] > plain.check("fs")["counts"]["warning"]       # the limits file is read
    nudge(s)
    after = s.check("fs")["counts"]
    assert after["warning"] >= before["warning"] - 2 and after["warning"] > 0
    assert s.thresholds_path() == (tmp_path / "car" / "limits" / "th.yaml")


def test_compare_and_report_use_the_project_thresholds(tmp_path):
    from suspkin.app.compare import compare
    a, b = Session(), Session()
    a.open(str(generic_copy(tmp_path / "a", STRICT)))
    b.open(str(generic_copy(tmp_path / "b", STRICT)))
    nudge(a)
    nudge(b, dx=-0.5)
    out = compare(a, b, "fs", True)
    assert out["checks"]["counts"]["a"]["warning"] > 0 and out["checks"]["counts"]["b"]["warning"] > 0


# ------------------------------------------------------------------ 2. Save as rebases check_thresholds
def test_save_as_rebases_check_thresholds(tmp_path):
    from suspkin.app.saving import save_kinematics
    s = Session()
    s.open(str(generic_copy(tmp_path / "car", STRICT)))
    want = s.check("fs")["counts"]
    out = tmp_path / "elsewhere" / "deeper" / "copy.yaml"
    out.parent.mkdir(parents=True)
    save_kinematics(s, str(out))
    doc = yaml.safe_load(out.read_text(encoding="utf-8"))
    assert (out.parent / doc["check_thresholds"]).resolve() == (tmp_path / "car" / "limits" / "th.yaml").resolve()
    assert s.check("fs")["counts"] == want                     # the session now works on the copy


def test_validate_project_reports_a_missing_thresholds_file(tmp_path):
    from suspkin.app.project import ProjectError, load_project
    p = generic_copy(tmp_path / "car", STRICT)
    (tmp_path / "car" / "limits" / "th.yaml").unlink()
    with pytest.raises(ProjectError, match="check_thresholds"):
        load_project(p)


# ------------------------------------------------------------------ 12. Save as rebases wheel.tyre_file
def test_save_as_rebases_relative_tyre_files(tmp_path):
    from suspkin.app.saving import save_kinematics
    p = generic_copy(tmp_path / "car")
    f = tmp_path / "car" / "front.yaml"
    text = f.read_text(encoding="utf-8")
    assert "wheel: {loaded_radius: 230.0, rim_preset: fs_13in}" in text
    f.write_text(text.replace("wheel: {loaded_radius: 230.0, rim_preset: fs_13in}",
                              "wheel: {loaded_radius: 230.0, rim_preset: fs_13in, tyre_file: tyres/front.dat}"),
                 encoding="utf-8")
    r = tmp_path / "car" / "rear.yaml"
    rt = r.read_text(encoding="utf-8")
    line = next(ln for ln in rt.splitlines() if ln.startswith("  wheel: {"))
    r.write_text(rt.replace(line, "  wheel:\n    loaded_radius: 230.0\n    rim_preset: fs_13in\n"
                                  "    tyre_file: 'my tyres/rear.dat'   # block style, quoted"), encoding="utf-8")
    s = Session()
    s.open(str(p))
    out = tmp_path / "other" / "copy.yaml"
    save_kinematics(s, str(out))
    for ax, want in (("front", tmp_path / "car" / "tyres" / "front.dat"),
                     ("rear", tmp_path / "car" / "my tyres" / "rear.dat")):
        saved = out.with_name(f"copy_{ax}.yaml")
        refs = [c["wheel"].get("tyre_file") for c in yaml.safe_load(saved.read_text(encoding="utf-8"))["corners"]
                if isinstance(c.get("wheel"), dict) and c["wheel"].get("tyre_file")]
        assert refs and all((saved.parent / t).resolve() == want.resolve() for t in refs), (ax, refs)
    assert "# the car's rim" in out.with_name("copy_front.yaml").read_text(encoding="utf-8")    # comments kept
    assert "# block style, quoted" in out.with_name("copy_rear.yaml").read_text(encoding="utf-8")


# ------------------------------------------------------------------ 3. simulation runs and unsaved Kinematics edits
def test_simulation_geometry_follows_the_unsaved_kinematics_edits(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    from suspkin.dynamics.maps import map_key
    from suspkin.dynamics.setup import setup_from_dict
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.server.http import App
    app = App("t")
    app.session.open(str(generic_copy(tmp_path / "car")))
    g0 = app.sim.describe()["geometry"]
    assert not g0["edited"] and "saved hardpoint files" in g0["label"]
    raw0 = app.sim.raw
    assert app.sim._geometry_raw(raw0)[0] is raw0                    # no edits: the setup as it is
    nudge(app.session, "front", "TRO", 0.5)
    want = [float(x) for x in app.session.edits["front"]["TRO"]]
    g = app.sim.describe()["geometry"]
    assert g["edited"] and "unsaved edits (front TRO)" in g["label"]
    raw, geo = app.sim._geometry_raw(app.sim.raw)
    st = setup_from_dict(raw, app.sim.base_dir, "t")
    assert Path(st.front_file).parent == Path(geo["snapshot"]) and Path(geo["snapshot"]).is_relative_to(tmp_path / "runs")
    assert np.allclose(_left(load_hardpoints(st.front_file)).points["TRO"], want)
    orig = tmp_path / "car" / "front.yaml"
    args = ("front", np.zeros(3), (-40, 40, 5), None, None)
    assert map_key(st.front_file, *args) != map_key(orig, *args)    # the corner maps are of the edited geometry
    assert map_key(st.rear_file, *args) == map_key(tmp_path / "car" / "rear.yaml", *args)
    assert app.sim.raw.get("car") == raw0.get("car")        # the setup document itself is untouched


def test_a_run_and_the_report_state_the_geometry_and_keep_to_the_car(tmp_path, monkeypatch):
    pytest.importorskip("reportlab")
    pytest.importorskip("openpyxl")
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    from suspkin.app.report import build_report
    from suspkin.server.http import App
    from suspkin.server.sim import SimSession
    app = App("t")
    app.session.open(str(generic_copy(tmp_path / "car")))
    nudge(app.session, "front", "TRO", 0.5)
    j = app.sim.start_run({"kind": "step_steer", "speed": 12.0}, t_max=1.0)["job"]
    o = app.sim.wait(j, 900)
    assert o["state"] == "done", o
    mine = o["result"]["id"]
    run = app.sim.channels(mine, ["time"])
    assert run["meta"]["geometry"]["edited"] and "front TRO" in run["meta"]["geometry"]["label"]
    other = SimSession()                                     # a run of another car (the bundled generic car)
    other.load_setup(example="generic_fs_car/baseline")
    o2 = other.wait(other.start_run({"kind": "step_steer", "speed": 12.0}, t_max=1.0)["job"], 900)
    assert o2["state"] == "done", o2
    r = build_report(app.session, tmp_path / "rep", "fs", app.sim, [mine, o2["result"]["id"]])
    simd = r["data"]["simulation"]
    assert [x["id"] for x in simd["runs"]] == [mine] and len(simd["left_out"]) == 1
    assert "front TRO" in simd["runs"][0]["geometry"]


# ------------------------------------------------------------------ 14. a cancelled sweep says how far it got
def test_a_cancelled_sweep_says_how_many_runs_finished(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    from suspkin.server.sim import SimSession
    events = []
    sim = SimSession(events.append)
    sim.load_setup(example="generic_fs_car/baseline")
    calls = []

    def fake(job, raw, base, spec, driver, t_max, name, prog, meta=None):
        calls.append(meta)
        if job.cancel.is_set():
            return None
        job.cancel.set()                                  # the user cancels while the first run finishes
        return {"id": "r1", "status": "ok"}
    monkeypatch.setattr(sim, "_spawn", fake)
    j = sim.start_sweep("arb.front.at_bar_Nm_per_deg", [0.0, 100.0, 200.0], {"kind": "step_steer", "speed": 12.0},
                        workers=1)["job"]
    o = sim.wait(j, 60)
    assert o["state"] == "cancelled" and o["message"] == "Sweep cancelled after 1 of 3 runs."
    done = [e for e in events if e.get("type") == "done" and e.get("job") == j]
    assert done and done[-1]["message"] == "Sweep cancelled after 1 of 3 runs."
    assert all(m and "geometry" in m for m in calls)


# ------------------------------------------------------------------ 4. compare in the body frame
def test_compare_hardpoints_are_in_the_body_frame(tmp_path):
    from suspkin.app.compare import compare, hardpoint_diff, layout_diff
    p = generic_copy(tmp_path / "b")
    r = tmp_path / "b" / "rear.yaml"
    t = r.read_text(encoding="utf-8")
    old = "origin: 'ground, centreline, front axle line'}"
    assert old in t
    r.write_text(t.replace(old, "origin: 'ground, centreline, front axle line', origin_offset: [100, 0, 0]}"),
                 encoding="utf-8")
    a, b = Session(), Session()
    a.open(str(generic_copy(tmp_path / "a")))
    b.open(str(p))
    rows = hardpoint_diff(a, b)
    assert not [x for x in rows if x["changed"]]          # the same car, its rear points in another frame
    lay = {(x["axle"], x["key"]): x for x in layout_diff(a, b)}
    assert lay[("rear", "offset")]["d"] == pytest.approx([-100.0, 0.0, 0.0]) and lay[("rear", "offset")]["changed"]
    assert lay[("vehicle", "wheelbase")]["d"] == pytest.approx(0.0)
    nudge(a, "rear", "WC", 2.0)
    ch = [x for x in hardpoint_diff(a, b) if x["changed"]]
    assert [(x["axle"], x["key"]) for x in ch] == [("rear", "WC")] and ch[0]["d"] == pytest.approx([2.0, 0, 0])
    # the description the ghost is drawn from (points + offset) agrees with the table's B
    d = b.describe()["axles"]["rear"]
    wc_b = [d["points"]["WC"]["xyz"][i] + d["offset"][i] for i in range(3)]
    assert ch[0]["b"] == pytest.approx(wc_b)
    assert "layout" in compare(a, b, with_checks=False)


# ------------------------------------------------------------------ server robustness (6, 7, 8)
@pytest.fixture(scope="module")
def server():
    from suspkin.server.http import start_in_thread
    httpd, app, port = start_in_thread(TOKEN)
    yield f"http://127.0.0.1:{port}", app
    httpd.shutdown()


def call(base, path, body=None, token=TOKEN, headers=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, method="GET" if body is None else "POST")
    if token is not None:
        req.add_header("X-Suspkin-Token", token)
    for k, v in (headers or {}).items():
        req.add_header(k, v)
    req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_tables_have_a_row_cap(server):
    base, _ = server
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    code, out = call(base, "/api/table", {"kind": "bump", "axle": "front", "lo": -400, "hi": 400, "step": 0.01})
    assert code == 400 and "at most 2001 rows" in out["error"]
    code, out = call(base, "/api/roll_table", {"rack": 0, "lo": -40, "hi": 40, "step": 0.001})
    assert code == 400 and "at most 2001 rows" in out["error"]
    code, out = call(base, "/api/compare/open", {"example": "generic_fs_car"})
    code, out = call(base, "/api/compare/table", {"kind": "rack", "axle": "front", "lo": -30, "hi": 30, "step": 0.001})
    assert code == 400 and "at most 2001 rows" in out["error"]
    code, out = call(base, "/api/table", {"kind": "bump", "axle": "front", "lo": -5, "hi": 5, "step": 0.5})
    assert code == 200 and out["rows"] == 21


def test_only_a_missing_route_is_a_404(server, monkeypatch):
    base, app = server
    assert call(base, "/api/nowhere", {})[0] == 404
    assert call(base, "/api/sim/nowhere", {})[0] == 404
    assert call(base, "/api/step/nowhere", {})[0] == 404

    def boom(*a, **k):
        raise KeyError("front_weight_fraction")
    monkeypatch.setattr(app.session, "check", boom)
    code, out = call(base, "/api/check", {"preset": "fs"})
    assert code == 400 and "front_weight_fraction" in out["error"] and out["kind"] == "KeyError"

    def idx(*a, **k):
        return [][1]
    monkeypatch.setattr(app.session, "vehicle_pose", idx)
    code, out = call(base, "/api/vehicle", {"roll": 0, "rack": 0})
    assert code == 400 and out["kind"] == "IndexError"


def test_a_non_ascii_token_is_refused_not_a_crash(server):
    base, _ = server
    req = urllib.request.Request(base + "/api/health?token=%C3%A9t%C3%A9", method="GET")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=30)
    assert e.value.code == 401
    raw = "été".encode("latin-1").decode("latin-1")          # a header byte above 0x7f
    assert call(base, "/api/health", token=raw)[0] == 401
    assert call(base, "/api/health")[0] == 200


@pytest.mark.parametrize("xyz", ["123", 5, [1, 2], [1, 2, 3, 4], [1, "2", 3], [True, 2, 3], {"x": 1}, [1, 2, None]])
def test_an_edit_needs_exactly_three_finite_numbers(server, xyz):
    base, app = server
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    code, out = call(base, "/api/edit", {"axle": "front", "key": "TRO", "xyz": xyz})
    assert code == 400 and "three finite numbers" in out["error"], (xyz, out)
    assert not any(app.session.edits.values())


# ------------------------------------------------------------------ 9. paths
def test_save_save_as_and_report_need_a_full_path(server):
    base, _ = server
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    for route in ("/api/save", "/api/sim/save", "/api/report"):
        code, out = call(base, route, {"path": "relative/car.yaml"})
        assert code == 400 and "full path" in out["error"], (route, out)
    code, out = call(base, "/api/health")
    assert Path(out["home"]).is_absolute() and Path(out["bundled"]).is_absolute()
    d = call(base, "/api/model")[1]
    assert Path(d["default_dir"]) == Path.home()                 # a bundled example: never its own folder


def test_report_paths_keep_dots_in_the_name():
    from suspkin.app.report import report_paths
    pdf, xlsx = report_paths("/x/car_v1.5")
    assert (pdf.name, xlsx.name) == ("car_v1.5.pdf", "car_v1.5.xlsx")
    assert report_paths("/x/car_v1.5.pdf")[0].name == "car_v1.5.pdf"
    assert report_paths("/x/car.XLSX")[1].name == "car.xlsx"


def test_save_as_keeps_dots_in_the_name(tmp_path):
    from suspkin.app.saving import save_kinematics
    s = Session()
    s.open(str(generic_copy(tmp_path / "car")))
    out = save_kinematics(s, str(tmp_path / "out" / "car_v1.5"))
    assert Path(out["path"]).name == "car_v1.5.yaml"


def test_the_report_never_overwrites_silently(server, tmp_path):
    pytest.importorskip("reportlab")
    pytest.importorskip("openpyxl")
    base, _ = server
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    (tmp_path / "r.pdf").write_bytes(b"mine")
    code, out = call(base, "/api/report", {"path": str(tmp_path / "r.pdf")})
    assert code == 400 and out["error"].startswith("already exist: r.pdf") and "Replace them?" in out["error"]
    assert (tmp_path / "r.pdf").read_bytes() == b"mine"
    code, out = call(base, "/api/report", {"path": str(tmp_path / "r.pdf"), "overwrite": True})
    assert code == 200 and Path(out["pdf"]).read_bytes()[:4] == b"%PDF"
    # 14: the summary names the rod and the damper in words
    import openpyxl
    ws = openpyxl.load_workbook(out["xlsx"])["Summary"]
    summ = {r[0]: r[1] for r in ws.iter_rows(values_only=True) if r[0]}
    assert summ["Front rod"] == "pushrod on the lower wishbone", summ
    assert summ["Front damper"] == "on the rocker" and summ["Rear damper"] == "on the rocker"


def test_the_step_export_refuses_the_bundled_folder(monkeypatch):
    from suspkin.app.saving import bundled_root
    from suspkin.server.step_import import StepImport, StepImportError
    si = StepImport()
    monkeypatch.setattr(si, "_need", lambda: None)
    monkeypatch.setattr(si, "validate", lambda: {"ok": True, "errors": []})
    target = bundled_root() / "examples" / "generic_fs_car" / "imported.yaml"
    with pytest.raises(StepImportError, match="bundled example"):
        si.export(None, str(target))
    assert not target.exists() and not target.with_name("imported_front.yaml").exists()
    with pytest.raises(StepImportError, match="bundled example"):
        si.save_picks(str(bundled_root() / "x.picks.yaml"))


# ------------------------------------------------------------------ 11. xlsx import, convert, templates
def _sheet_from_generic(incomplete_key: str | None = None):
    """A complete synthetic team sheet (ISO axes, mm) built from the generic car's front corner."""
    from suspkin.io.xlsx_import import EXPECTED_LABELS, POINT_ROWS, SetupItem, SheetPoint, SuspensionSheet
    gen = yaml.safe_load((GENERIC / "front.yaml").read_text(encoding="utf-8"))["corners"][0]["points"]
    gen = dict(gen, GROUND=[0.0, 600.0, 0.0])
    pts, inc = {}, {}
    for key, num in POINT_ROWS["front"].items():
        sid = f"F{num:02d}"
        grp, txt = EXPECTED_LABELS[key]
        xyz = tuple(float(x) for x in gen[key]) if key in gen else None
        if key == incomplete_key:
            xyz, inc[sid] = None, ["Y"]
        pts[sid] = SheetPoint(sid, "FL", grp, txt, xyz, "CAD", "")
    for key, num in POINT_ROWS["rear"].items():
        sid = f"R{num:02d}"
        grp, txt = EXPECTED_LABELS[key]
        pts[sid] = SheetPoint(sid, "RL", grp, txt, tuple(float(x) for x in gen[key]) if key in gen else None, "CAD", "")
    setup = [SetupItem("", "Units of the coordinates", "mm", "", "", ""),
             SetupItem("", "CAD axis pointing FORWARD", "+X", "", "", ""),
             SetupItem("", "CAD axis pointing UP", "+Z", "", "", ""), SetupItem("", "Side you measured", "Left", "", "", ""),
             SetupItem("", "Front layout", "Pushrod", "", "", ""),
             SetupItem("", "Front push/pullrod attaches to", "Lower wishbone", "", "", ""),
             SetupItem("", "Rear layout", "Pushrod", "", "", ""),
             SetupItem("", "Rear push/pullrod attaches to", "Lower wishbone", "", "", ""),
             SetupItem("", "Front static camber", -1.0, "deg", "", ""), SetupItem("", "Front static toe", 0.0, "deg", "", ""),
             SetupItem("", "Rear static camber", -1.0, "deg", "", ""), SetupItem("", "Rear static toe", 0.0, "deg", "", "")]
    return SuspensionSheet("synthetic.xlsx", "0" * 64, pts, setup, {}, inc)


def test_xlsx_partly_filled_row_is_incomplete_not_missing():
    from suspkin.io.xlsx_import import sheet_to_documents
    rep = sheet_to_documents(_sheet_from_generic("LR"))
    msgs = [i.message for i in rep.issues]
    assert any("F05 (LR) is incomplete: Y is blank" in m for m in msgs), msgs
    assert not any("missing" in m and "LR" in m for m in msgs), msgs


def test_xlsx_duplicate_row_ids_are_an_error(tmp_path):
    openpyxl = pytest.importorskip("openpyxl")
    from suspkin.io.xlsx_import import read_suspension_sheet, sheet_to_documents
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "Hardpoints"
    ws.append(["ID", "Corner", "Group", "Point", "How", "X", "Y", "Z", "Source", "Notes"])
    ws.append(["F01", "FL", "Reference", "Wheel centre", "", 0, 600, 230, "CAD", ""])
    ws.append(["F02", "FL", "Reference", "Spin axis", "", 0, 550, None, "CAD", ""])
    ws.append(["F01", "FL", "Reference", "Wheel centre", "", 1, 601, 231, "CAD", ""])
    st = wb.create_sheet("Setup")
    st.append(["Section", "Item", "Value", "Unit", "Source", "Notes"])
    wb.save(tmp_path / "w.xlsx")
    sh = read_suspension_sheet(tmp_path / "w.xlsx")
    assert sh.duplicates == {"F01": [2, 4]} and sh.points["F01"].xyz == (0.0, 600.0, 230.0)
    assert sh.incomplete == {"F02": ["Z"]}
    rep = sheet_to_documents(sh)
    assert any("F01 is on 2 rows (2, 4)" in i.message for i in rep.issues)


def test_xlsx_setup_unit_column_is_honoured():
    from suspkin.io.xlsx_import import ImportReport, SetupItem, _Collector, _setup_entry
    rep = ImportReport()
    c = _Collector(rep)
    e = _setup_entry(SetupItem("", "Front spring rate", 45000, "N/m", "", ""), "N/mm", None, c)
    assert e["value"] == pytest.approx(45.0) and e["unit"] == "N/mm" and any("converted" in w for w in rep.warnings)
    e = _setup_entry(SetupItem("", "CG height above ground", 0.28, "m", "", ""), "mm", None, c)
    assert e["value"] == pytest.approx(280.0)
    assert _setup_entry(SetupItem("", "Front damper travel", "30 / 25", "mm / mm", "", ""), "mm", None, c)["value"] == [30, 25]
    assert not rep.issues
    assert _setup_entry(SetupItem("", "Front spring rate", 250, "lbf/in", "", ""), "N/mm", None, c) is None
    assert any("lbf/in" in i.message for i in rep.issues)


def test_read_points_applies_a_hardpoint_files_frame_and_units(tmp_path):
    from suspkin.io.convert import read_points
    from suspkin.io.templates import template_document
    from suspkin.model.hardpoints import load_hardpoints_dict
    doc, _ = template_document("double_wishbone", units="m", forward="+Z", up="+Y", origin=(0.1, 0.0, 0.0))
    (tmp_path / "hp.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    got = read_points(tmp_path / "hp.yaml")
    want = next(iter(load_hardpoints_dict(yaml.safe_load(yaml.safe_dump(doc))).corners.values())).points
    assert set(got) >= {"WC", "LBJ"}
    for k in ("WC", "LBJ", "UF"):
        assert got[k] == pytest.approx(np.asarray(want[k], float))
    assert abs(got["WC"][1]) > 100                          # mm in the reference frame, not CAD metres


@pytest.mark.parametrize("ext", [".csv", ".xlsx"])
def test_templates_keep_the_vehicle_block(tmp_path, ext):
    if ext == ".xlsx":
        pytest.importorskip("openpyxl")
    from suspkin.io.templates import read_template, write_template
    from suspkin.model.hardpoints import load_hardpoints_dict
    p = write_template(tmp_path / f"t{ext}", "double_wishbone", category="club_race")
    doc = read_template(p)
    assert doc["vehicle"]["category"] == "club_race" and "wheelbase_mm" in doc["vehicle"]
    load_hardpoints_dict(doc)


def test_a_partly_filled_template_row_is_a_convert_error(tmp_path):
    openpyxl = pytest.importorskip("openpyxl")
    from suspkin.io.convert import ConvertError
    from suspkin.io.templates import read_template, write_template
    p = write_template(tmp_path / "t.xlsx", "double_wishbone")
    wb = openpyxl.load_workbook(p)
    wb["Hardpoints"].cell(3, 4).value = None              # y of the second point
    wb.save(p)
    with pytest.raises(ConvertError, match=r"row 3 \(\w+\): y is blank"):
        read_template(p)
    q = write_template(tmp_path / "t.csv", "double_wishbone")
    lines = q.read_text(encoding="utf-8").splitlines()
    i = next(j for j, ln in enumerate(lines) if ln.startswith("name,"))
    parts = lines[i + 1].split(",")
    parts[4] = ""
    lines[i + 1] = ",".join(parts)
    q.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with pytest.raises(ConvertError, match="z is blank"):
        read_template(q)


def test_rig_runs_list_no_lap_kpis(monkeypatch):
    import types

    from suspkin.app import report
    from suspkin.dynamics import runs as runs_mod

    def fake_load(store, rid):
        rig = rid == "rig"
        run = types.SimpleNamespace(
            name=rid, status="ok", timing={"kind": "none"} if rig else {"time_s": 4.9},
            summary={"v_max_kmh": 0.0, "ay_peak_g": 0.0, "heave_rms": 1.2} if rig else {"v_max_kmh": 70.0},
            meta={"track_kind": "rig4" if rig else "accel"}, channels={"time": [0.0, 1.0]}, events=[])
        return run, {"setup": {"front_file": "/x/f.yaml", "rear_file": "/x/r.yaml"}}
    monkeypatch.setattr(runs_mod, "load_run", fake_load)
    monkeypatch.setattr(runs_mod, "compare", lambda store, ids: {
        "names": ids, "setup_deltas": [], "kpis": [{"key": "time_s", "label": "time", "unit": "s", "values": [None, 4.9]},
                                                  {"key": "ay_peak_g", "label": "a", "unit": "g", "values": [None, None]}]})
    sim = types.SimpleNamespace(describe=lambda: {"name": "s", "car": {"name": "c"}, "fields": [], "tyre": {}},
                                raw={})
    out, _ = report._sim_section(sim, ["rig", "lap"], ["/x/f.yaml", "/x/r.yaml"])
    rig, lap = out["runs"]
    assert {k["key"] for k in rig["kpis"]} == {"heave_rms"}               # no lap time, speed or a_y of a rig
    assert {k["key"] for k in lap["kpis"]} == {"time_s", "v_max_kmh"}     # no empty KPI rows
    assert [k["key"] for k in out["deltas"]["kpis"]] == ["time_s"]
