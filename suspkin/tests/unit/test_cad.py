"""CAD link: STEP fixtures are generated with OpenCascade inside the tests (no committed binaries). Covers nested
sub-assemblies with non-identity placements, metres vs millimetres and a unit override, missing and duplicate names,
sphere and cylinder fits, the left/right mirror check, the diff against the previous file, and the exit gate:
YAML -> STEP -> YAML identical within 0.01 mm with identical solver outputs. Skipped cleanly without OCP."""
import os
import subprocess
import sys

import numpy as np
import pytest
import yaml

from conftest import BLUNDELL_YAML, ROOT

pytest.importorskip("OCP")

from suspkin.cad.link import (MAP_SCHEMA, cad_export, cad_import, cadmap_from_dict, export_points,  # noqa: E402
                              resolve_name)
from suspkin.cad.step import Node, placement, read_step, step_length_unit, write_step  # noqa: E402

XLSX = os.path.join(os.path.dirname(ROOT), "Team", "Hardpoints", "FS_Car_Suspension_Input.xlsx")
FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")
REAR = os.path.join(ROOT, "data", "ulm019_rear.yaml")
needs_xlsx = pytest.mark.skipif(not os.path.exists(XLSX), reason="team workbook not in this checkout")


def _rot(a, b, c):
    from scipy.spatial.transform import Rotation

    return Rotation.from_euler("xyz", [a, b, c], degrees=True).as_matrix()


T_SUB = placement(_rot(12.0, -35.0, 70.0), [250.0, -1200.0, 430.0])
T_SUBSUB = placement(_rot(-90.0, 15.0, 5.0), [-33.0, 18.5, 7.25])


def nested_step(path, points, unit="mm", scale=1.0, extra_shapes=None):
    """Write named points (mm, global) inside CAR / SUSPENSION (T_SUB) / CORNER (T_SUBSUB): each point is stored in
    the local coordinates of its sub-sub-assembly, so a reader that ignores placements gets them wrong. ``scale``
    multiplies every coordinate and placement offset (a mislabelled-unit file)."""
    Ts, Tss = T_SUB.copy(), T_SUBSUB.copy()
    Ts[:3, 3] *= scale
    Tss[:3, 3] *= scale
    Ti = np.linalg.inv(Ts @ Tss)
    local = {k: Ti[:3, :3] @ (scale * np.asarray(v, float)) + Ti[:3, 3] for k, v in points.items()}
    inner = Node("CORNER", Tss, points=local)
    sub = Node("SUSPENSION", Ts, children=[inner] + list(extra_shapes or []))
    write_step(path, Node("CAR", children=[sub]), unit)
    return local


def _rows_to_points(rows, prefix="HP_"):
    return {prefix + r["name"]: np.asarray(r["xyz"], float) for r in rows}


def _wb_map(**kw):
    return cadmap_from_dict({"schema": MAP_SCHEMA, "workbook": XLSX, **kw})


def _ref_points(path):
    from suspkin.model import load_hardpoints

    c = next(c for c in load_hardpoints(path).corners.values() if not c.mirrored)
    return {**c.points, **c.extra_points}


def test_naming_rule():
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"aliases": {"LOWER_BALL_JOINT_FL": "F06"}}})
    assert resolve_name("HP_F06", m) == ("F06", "left")
    assert resolve_name("hp_f06_r", m) == ("F06", "right")
    assert resolve_name("Lower Ball Joint FL", m) == ("F06", "left")
    assert resolve_name("HP_LBJ", m) == ("LBJ", "left")
    assert resolve_name("bracket (2)", m) is None
    p = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"pattern": r"PT-(?P<id>[FR]\d\d)(?P<side>-R)?"}})
    assert resolve_name("PT-R10-R", p) == ("R10", "right") and resolve_name("HP_F06", p) is None


def test_nested_placements_are_global(tmp_path):
    """The classic silent bug: points inside sub-assemblies with rotated, translated placements."""
    pts = {"HP_F06": np.array([559.79, 102.0, 5.99]), "HP_F11": np.array([531.0, 132.0, -48.1])}
    local = nested_step(tmp_path / "n.step", pts)
    got = {ns.names[-1]: ns.vertices[0] for ns in read_step(tmp_path / "n.step") if len(ns.vertices) == 1}
    for k, v in pts.items():
        assert np.allclose(got[k], v, atol=1e-9)
        assert np.linalg.norm(local[k] - v) > 100.0        # local coordinates are far off: the test is sensitive


@needs_xlsx
def test_gate_round_trip_workbook_both_axles(tmp_path):
    """Exit gate: ULM019 YAML (front + rear) -> STEP (Creo frame, nested placements) -> YAML through the workbook's
    Setup sheet: every point within 0.01 mm (in fact 1e-8) and the solver outputs identical."""
    from suspkin.model import load_hardpoints
    from suspkin.sweeps import sweep

    rows = export_points(FRONT) + export_points(REAR)
    assert {r["name"] for r in rows} >= {"F01", "F02", "F03", "F11", "R01", "R11"}
    nested_step(tmp_path / "car.step", _rows_to_points(rows))
    rep = cad_import(tmp_path / "car.step", _wb_map(), tmp_path / "ulm.yaml")
    assert rep.ok, rep.issues
    assert set(rep.written) == {"front", "rear"}
    assert rep.checks["wheelbase_mm"] == pytest.approx(1549.8, abs=1e-6)
    for ax, ref in (("front", FRONT), ("rear", REAR)):
        a, b = _ref_points(ref), _ref_points(rep.written[ax])
        assert set(a) == set(b)
        err = max(float(np.linalg.norm(a[k] - b[k])) for k in a)
        assert err < 0.01 and err < 1e-8         # STEP keeps 13 significant digits
        new = yaml.safe_load(open(rep.written[ax]))
        old = yaml.safe_load(open(ref))
        assert np.allclose(new["conventions"].pop("origin_offset"), old["conventions"].pop("origin_offset"),
                           atol=1e-8)                    # the ground through F03 / R03, as read back
        tn, to = new["corners"][0]["topology"], old["corners"][0]["topology"]
        if "axis" in to["steering"]:       # the rack axis is rebuilt from F10 - F12 as read back
            assert np.allclose(tn["steering"].pop("axis"), to["steering"].pop("axis"), atol=1e-10)
        assert new["conventions"] == old["conventions"] and tn == to
        assert new["corners"][0]["alignment"] == old["corners"][0]["alignment"]
        t0 = sweep(ref, bump=(-30, 30, 5), steer=(-20, 20, 10) if ax == "front" else None)
        t1 = sweep(rep.written[ax], bump=(-30, 30, 5), steer=(-20, 20, 10) if ax == "front" else None)
        assert t0.status == t1.status
        for col in t0.columns:
            assert np.allclose(t0[col], t1[col], rtol=1e-9, atol=1e-8, equal_nan=True), col
        assert load_hardpoints(rep.written[ax]).corners[old["corners"][0]["id"]].loaded_radius == pytest.approx(
            load_hardpoints(ref).corners[old["corners"][0]["id"]].loaded_radius, abs=1e-9)


def test_gate_round_trip_template_blundell(tmp_path):
    """Exit gate on a past car of the regression set (Blundell §4.10, ISO frame): YAML -> STEP (metres, point keys)
    -> YAML on the same template, identical within 0.01 mm and identical solver outputs."""
    from suspkin.sweeps import sweep

    cad_export(BLUNDELL_YAML, tmp_path / "b.step", tmp_path / "b.csv", names="key", unit="m")
    assert step_length_unit(tmp_path / "b.step") == ("m", 1000.0)
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "template": BLUNDELL_YAML})
    rep = cad_import(tmp_path / "b.step", m, tmp_path / "b.yaml")
    assert rep.ok, rep.issues
    a, b = _ref_points(BLUNDELL_YAML), _ref_points(tmp_path / "b.yaml")
    assert max(float(np.linalg.norm(a[k] - b[k])) for k in a) < 1e-8
    t0, t1 = sweep(BLUNDELL_YAML, bump=(-40, 40, 10)), sweep(str(tmp_path / "b.yaml"), bump=(-40, 40, 10))
    for col in t0.columns:
        assert np.allclose(t0[col], t1[col], rtol=1e-9, atol=1e-8, equal_nan=True), col
    head = (tmp_path / "b.csv").read_text().splitlines()
    assert head[3] == "name,sheet_id,key,corner,side,x,y,z" and any(ln.startswith("HP_LBJ,") for ln in head)


@needs_xlsx
def test_metres_and_millimetres_and_unit_override(tmp_path):
    rows = export_points(FRONT)
    pts = _rows_to_points(rows)
    nested_step(tmp_path / "mm.step", pts, "mm")
    nested_step(tmp_path / "m.step", pts, "m")
    assert step_length_unit(tmp_path / "mm.step")[0] == "mm" and step_length_unit(tmp_path / "m.step")[0] == "m"
    ra = cad_import(tmp_path / "mm.step", _wb_map(), tmp_path / "a.yaml")
    rb = cad_import(tmp_path / "m.step", _wb_map(), tmp_path / "b.yaml")
    assert ra.ok and rb.ok
    a, b = _ref_points(tmp_path / "a.yaml"), _ref_points(tmp_path / "b.yaml")
    assert max(float(np.linalg.norm(a[k] - b[k])) for k in a) < 1e-8
    # a mislabelled file: numbers in metres written under a millimetre header
    nested_step(tmp_path / "bad.step", pts, "mm", scale=1e-3)
    rbad = cad_import(tmp_path / "bad.step", _wb_map(), tmp_path / "bad.yaml")
    assert not rbad.ok and any("wrong length unit" in i.message for i in rbad.issues)
    assert not (tmp_path / "bad.yaml").exists()
    rfix = cad_import(tmp_path / "bad.step", _wb_map(units="m"), tmp_path / "fix.yaml")
    assert rfix.ok and any("units override" in w for w in rfix.warnings)
    c = _ref_points(tmp_path / "fix.yaml")
    assert max(float(np.linalg.norm(a[k] - c[k])) for k in a) < 1e-6


@needs_xlsx
def test_missing_and_duplicate_names(tmp_path):
    pts = _rows_to_points(export_points(FRONT))
    miss = {k: v for k, v in pts.items() if k != "HP_F06"}
    nested_step(tmp_path / "miss.step", miss)
    r = cad_import(tmp_path / "miss.step", _wb_map(), tmp_path / "x.yaml")
    assert not r.ok and any("F06 (LBJ)" in i.message for i in r.issues) and not (tmp_path / "x.yaml").exists()
    # duplicate at a different position: rejected; at the same position: a warning
    T = T_SUB @ T_SUBSUB
    Ti = np.linalg.inv(T)
    dup = Node("OTHER", T_SUBSUB, points={"HP_F06": Ti[:3, :3] @ (pts["HP_F06"] + [0, 0, 2.0]) + Ti[:3, 3]})
    nested_step(tmp_path / "dup.step", pts, extra_shapes=[dup])
    r = cad_import(tmp_path / "dup.step", _wb_map(), tmp_path / "x.yaml")
    assert not r.ok and any("duplicate name F06" in i.message and "2.000 mm apart" in i.message for i in r.issues)
    same = Node("OTHER", T_SUBSUB, points={"HP_F06": Ti[:3, :3] @ pts["HP_F06"] + Ti[:3, 3]})
    nested_step(tmp_path / "same.step", pts, extra_shapes=[same])
    r = cad_import(tmp_path / "same.step", _wb_map(), tmp_path / "x.yaml")
    assert r.ok and any("appears 2 times" in w for w in r.warnings)


def _bearing_shapes(centre, radius, axis_pt, axis_dir, bush_r, bush_len):
    """A spherical-bearing band (sphere cut by a slab) and a bush (cylinder), in global coordinates."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    c = gp_Pnt(*map(float, centre))
    sph = BRepPrimAPI_MakeSphere(c, radius).Shape()
    slab = BRepPrimAPI_MakeBox(gp_Pnt(c.X() - 50, c.Y() - 50, c.Z() - 0.45 * radius), 100.0, 100.0,
                               0.9 * radius).Shape()
    band = BRepAlgoAPI_Common(sph, slab).Shape()
    d = np.asarray(axis_dir, float) / np.linalg.norm(axis_dir)
    start = np.asarray(axis_pt, float) - 0.5 * bush_len * d
    cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*map(float, start)), gp_Dir(*map(float, d))), bush_r,
                                   bush_len).Shape()
    return band, cyl


@needs_xlsx
def test_spherical_bearing_and_bush_fits(tmp_path):
    """F06 (lower ball joint) only as a spherical-bearing band and F04 (front inboard pickup) only as a bush: the
    sphere centre and the cylinder axis ∩ mid-plane are recovered with their residuals reported."""
    pts = _rows_to_points(export_points(FRONT))
    band, cyl = _bearing_shapes(pts["HP_F06"], 11.0, pts["HP_F04"], [0.3, -0.1, 1.0], 9.0, 24.0)
    named = {k: v for k, v in pts.items() if k not in ("HP_F06", "HP_F04")}
    write_step(tmp_path / "fit.step", Node("CAR", children=[Node("CORNER", points=named),
                                                            Node("LBJ_BEARING", shape=band),
                                                            Node("LF_BUSH", shape=cyl)]))
    m = _wb_map(fits={"F06": {"shape": "LBJ_BEARING", "type": "sphere"},
                      "F04": {"shape": "LF_BUSH", "type": "cylinder"}})
    r = cad_import(tmp_path / "fit.step", m, tmp_path / "fit.yaml")
    assert r.ok, r.issues
    assert np.linalg.norm(np.array(r.fits["F06"]["point"]) - pts["HP_F06"]) < 1e-6
    assert np.linalg.norm(np.array(r.fits["F04"]["point"]) - pts["HP_F04"]) < 1e-6
    assert r.fits["F06"]["radius_mm"] == pytest.approx(11.0, abs=1e-6) and r.fits["F06"]["rms_mm"] < 1e-6
    assert r.fits["F04"]["radius_mm"] == pytest.approx(9.0, abs=1e-6)
    assert r.points["F06"]["how"] == "sphere fit" and "| F06 | LBJ_BEARING | sphere |" in r.to_markdown()
    a, b = _ref_points(FRONT), _ref_points(tmp_path / "fit.yaml")
    assert max(float(np.linalg.norm(a[k] - b[k])) for k in a) < 1e-6
    # a fit on the wrong surface type is an error, not a guess
    bad = _wb_map(fits={"F06": {"shape": "LF_BUSH", "type": "sphere"}, "F04": {"shape": "LF_BUSH",
                                                                               "type": "cylinder"}})
    r = cad_import(tmp_path / "fit.step", bad, tmp_path / "bad.yaml")
    assert not r.ok and any("has no sphere face" in i.message for i in r.issues)


@needs_xlsx
def test_left_right_mirror_check(tmp_path):
    rows = export_points(FRONT, both_sides=True)
    assert sum(r["side"] == "right" for r in rows) == len(rows) // 2
    pts = _rows_to_points(rows)
    nested_step(tmp_path / "lr.step", pts)
    r = cad_import(tmp_path / "lr.step", _wb_map(), tmp_path / "lr.yaml")
    assert r.ok and r.checks["left_right_max_mm"] < 1e-8 and not any("asymmetry" in w for w in r.warnings)
    pts["HP_F11_R"] = pts["HP_F11_R"] + np.array([0.0, 2.0, 0.0])
    nested_step(tmp_path / "asym.step", pts)
    r = cad_import(tmp_path / "asym.step", _wb_map(), tmp_path / "asym.yaml")
    assert r.ok and r.checks["left_right_max_mm"] == pytest.approx(2.0, abs=1e-8)
    assert any("asymmetry" in w and "F11 2.00 mm" in w for w in r.warnings)


@needs_xlsx
def test_diff_against_previous(tmp_path):
    pts = _rows_to_points(export_points(FRONT))
    pts["HP_F11"] = pts["HP_F11"] + np.array([1.5, 0.0, -2.0])      # Creo: +X left (y), +Z forward (x)
    nested_step(tmp_path / "mv.step", pts)
    r = cad_import(tmp_path / "mv.step", _wb_map(), tmp_path / "mv.yaml", previous=FRONT)
    assert r.ok
    moved = {d["point"]: d for d in r.diff if d["moved_mm"] > 1e-6}
    assert set(moved) == {"TRO"}
    assert np.allclose(moved["TRO"]["d"], [-2.0, 1.5, 0.0], atol=1e-8)
    assert r.checks["changed_points"] == 1 and any("TRO 2.500 mm" in w for w in r.warnings)


@needs_xlsx
def test_cli_cad_export_and_import(tmp_path):
    from suspkin.__main__ import main

    assert main(["cad-export", FRONT, "--out", str(tmp_path / "p.step"), "--csv", str(tmp_path / "p.csv")]) == 0
    (tmp_path / "map.yaml").write_text(f"schema: {MAP_SCHEMA}\nworkbook: {XLSX}\n")
    assert main(["cad-import", str(tmp_path / "p.step"), "--map", str(tmp_path / "map.yaml"), "--out",
                 str(tmp_path / "c.yaml"), "--report", str(tmp_path / "r.md")]) == 0
    assert "CAD import report" in (tmp_path / "r.md").read_text()
    (tmp_path / "badmap.yaml").write_text("schema: nope\n")
    assert main(["cad-import", str(tmp_path / "p.step"), "--map", str(tmp_path / "badmap.yaml"), "--out",
                 str(tmp_path / "c2.yaml")]) == 1


def test_core_works_without_ocp(tmp_path):
    """The core package, the clearance checker and the CSV export never import OpenCascade; the STEP calls say
    how to install it."""
    code = (
        "import sys; sys.modules['OCP'] = None\n"
        "import suspkin, suspkin.clearance, suspkin.cad, suspkin.export\n"
        "from suspkin.cad.link import export_points, cad_export\n"
        f"assert export_points({BLUNDELL_YAML!r})\n"
        "assert not suspkin.cad.have_ocp()\n"
        "try:\n"
        f"    cad_export({BLUNDELL_YAML!r}, {str(tmp_path / 'x.step')!r})\n"
        "except ImportError as e:\n"
        "    assert 'suspkin[cad]' in str(e); print('ok')\n")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip().endswith("ok")
