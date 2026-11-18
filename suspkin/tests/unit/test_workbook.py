"""The suspkin hardpoint workbook (suspkin.io.workbook, docs/hardpoint_workbook.md): the template for every topology
option recalculates without a formula error (LibreOffice, the xlsx skill's recalc.py when present), the generic FS car
typed into it in every CAD frame and unit imports to exactly its points (1e-9 mm), wrong and partial rows get the
right status, Checks result and importer message with sheet and cell, the skips of the STEP import, the pictures,
the CLI (and the team's old sheet, which still imports), and the app's routes."""
from __future__ import annotations

import copy
import json
import re
import shutil
from pathlib import Path

import numpy as np
import openpyxl
import pytest
import yaml

from suspkin.io.workbook import spec as S
from suspkin.io.workbook import pictures
from suspkin.io.workbook.fill import fill_workbook, template_from_project
from suspkin.io.workbook.reader import (FORMAT_SUSPKIN, FORMAT_TEAM, WorkbookError, detect_format, import_workbook,
                                        read_workbook, workbook_to_documents)
from suspkin.io.workbook.template import write_workbook
from suspkin.model.hardpoints import load_hardpoints

import xlsx_recalc

ROOT = Path(__file__).resolve().parents[2]
GEN = ROOT / "data" / "examples" / "generic_fs_car"
EX = ROOT / "data" / "examples"
TEAM = ROOT.parent / "Team" / "Hardpoints" / "FS_Car_Suspension_Input.xlsx"
needs_lo = pytest.mark.skipif(not xlsx_recalc.available(), reason="LibreOffice (soffice) is not installed")

#: every axle option, two per workbook (the front with a rack, the rear with fixed toe links)
OPTION_PAIRS = [(S.options_from_layout(lay, "rack"), S.options_from_layout(lay, "fixed_toe_link")) for lay in S.LAYOUTS]
OPTION_PAIRS += [
    (S.options_from_layout("", "rack", "macpherson"), S.options_from_layout("", "fixed_toe_link", "macpherson")),
    (S.options_from_layout("", "rack", "multilink", "five_link"),
     S.options_from_layout("", "fixed_toe_link", "multilink", "four_link", "none")),
    (S.options_from_layout("", "rack", "trailing_arm"), S.options_from_layout("", "rack", "semi_trailing_arm", None, "none")),
    (S.default_options("front"), S.options_from_layout("", "fixed_toe_link", "solid_axle")),
    (S.default_options("front"), S.options_from_layout("", "fixed_toe_link", "twist_beam")),
]


@pytest.fixture(scope="module")
def generic(tmp_path_factory):
    """The generic FS car: a filled workbook (mm, CAD = ISO 8855) and the car's loaded files."""
    d = tmp_path_factory.mktemp("generic")
    p = template_from_project(d / "generic.xlsx", GEN / "project.yaml")
    return p, {ax: load_hardpoints(GEN / f"{ax}.yaml") for ax in S.AXLES}


def _values(path):
    return openpyxl.load_workbook(path, data_only=True)


def _row_of(ws, key):
    return next(r for r in range(1, ws.max_row + 1) if ws.cell(r, 2).value == key)


def _checks(path):
    """The Checks sheet as (check, where, value, status, severity) rows."""
    ws = _values(path)["Checks"]
    return [(ws.cell(r, 1).value, ws.cell(r, 2).value, ws.cell(r, 3).value, ws.cell(r, 6).value, ws.cell(r, 7).value)
            for r in range(6, ws.max_row + 1) if ws.cell(r, 7).value is not None]


# ------------------------------------------------------------------------------------------------ template
@needs_lo
@pytest.mark.parametrize("front,rear", OPTION_PAIRS, ids=[f"{f.describe()} | {r.describe()}" for f, r in OPTION_PAIRS])
def test_template_for_every_option_recalculates_without_formula_errors(tmp_path, front, rear):
    p = write_workbook(tmp_path / "t.xlsx", front, rear)
    out = xlsx_recalc.recalc(p)
    assert out["status"] == "success" and out["total_errors"] == 0, out
    assert out["total_formulas"] > 300
    wb = _values(p)
    assert wb.sheetnames[:2] == ["README", "Setup"] and wb.sheetnames[-3:] == ["Checks", "Example", S.LISTS_SHEET]
    assert wb[S.LISTS_SHEET].sheet_state == "hidden"
    # the needed flag of every row, a live formula, equals the loader's definition for the options
    for ax, o in (("front", front), ("rear", rear)):
        sheets = [f"{ax.capitalize()} axle"] if o.is_axle else [S.LEFT_OF[ax]]
        for name in sheets:
            ws = wb[name]
            for r in range(7, ws.max_row + 1):
                k = ws.cell(r, 2).value
                if k:
                    assert ws.cell(r, 10).value == S.needed(k, o), (name, k)
                    assert ws.cell(r, 9).value == ("optional" if S.needed(k, o) == "optional" else
                                                   "missing" if S.needed(k, o) == "yes" else "not needed")
    # an empty workbook: the summary counts its errors; every font is Arial
    assert wb["Checks"]["A3"].value.startswith("Not ready: ") and "in red to fix before importing" in wb["Checks"]["A3"].value
    fonts = {c.font.name for ws in openpyxl.load_workbook(p).worksheets for row in ws.iter_rows() for c in row
             if c.value is not None}
    assert fonts == {"Arial"}


def test_template_rows_names_and_pictures(tmp_path):
    p = write_workbook(tmp_path / "t.xlsx", S.options_from_layout("pullrod:upper_wishbone", "rack"),
                       S.options_from_layout("none:upright", "fixed_toe_link"))
    wb = openpyxl.load_workbook(p)
    fl = wb["FL"]
    rows = {fl.cell(r, 2).value: r for r in range(7, fl.max_row + 1) if fl.cell(r, 2).value}
    assert list(rows) == list(S.DW_KEYS)
    assert fl.cell(rows["PO"], 3).value == "Pull rod outer"
    assert fl.cell(rows["RA1"], 4).value.startswith("On the rocker's pivot axis")
    assert fl.cell(rows["LF"], 4).value.startswith("Bolt axis of the front inboard pivot, midway between the two")
    assert len(fl._images) == len(S.DW_KEYS)                       # a picture beside every point
    rl = wb["RL"]
    rr = {rl.cell(r, 2).value: r for r in range(7, rl.max_row + 1) if rl.cell(r, 2).value}
    assert rl.cell(rr["TRO"], 3).value == "Toe link outer (fixed, no steering)"
    assert rl.cell(rr["RD"], 3).value == "Damper on the upright"
    # where a member's place varies by car, the text names the joint, and the picture says its place is indicative
    assert "at the mid-gap between the lugs" in rl.cell(rr["TRI"], 4).value
    assert "rod-end ball" in rl.cell(rr["TRO"], 4).value and "where it bolts to the upright" in rl.cell(rr["TRO"], 4).value
    assert "mid-gap of its bracket's lugs" in fl.cell(rows["PO"], 4).value
    assert pictures.placement_note("TRI", "toe link") == "Toe link: height and position indicative, they vary by car"
    assert "rocker" not in pictures.placement_note("RD", rocker=False).lower()
    assert "varies by car" in pictures.placement_note("PO") and pictures.placement_note("LF") == ""
    # a direct-acting corner has no rod or rocker: those rows say so instead of a picture
    assert len(rl._images) == len(S.DW_KEYS) - 4
    assert rl.cell(rr["PO"], 1).value.startswith("Not used by this layout")
    # input cells are light yellow; the Setup keys the importer reads are in the hidden column E
    assert fl.cell(rows["LF"], 5).fill.start_color.rgb.endswith("FFF8C5")
    st = wb["Setup"]
    assert st.column_dimensions["E"].hidden
    keys = [st.cell(r, 5).value for r in range(5, st.max_row + 1) if st.cell(r, 5).value]
    assert {"car_name", "units", "forward", "up", "origin_x", "mirror", "front.rod", "rear.damper",
            "car.spring_rate_front", "car.damper_compressed_at_design_mm.rear", "car.brake_front_fraction"} <= set(keys)
    # the picture of the axes, and one per default ground clearance point (0.3.2)
    assert len(st._images) == 1 + len(pictures.GROUND_IDS)
    # the other topologies: names and where to measure, no pictures
    q = write_workbook(tmp_path / "m.xlsx", S.options_from_layout("", "rack", "macpherson"),
                       S.options_from_layout("", "fixed_toe_link", "multilink", "five_link"))
    w2 = openpyxl.load_workbook(q)
    assert len(w2["FL"]._images) == 0 and w2["FL"]["A7"].value == "No picture for this topology."
    assert "no pictures" in " ".join(str(c.value) for row in w2["README"].iter_rows() for c in row if c.value).lower()
    names = {w2["FL"].cell(r, 2).value: w2["FL"].cell(r, 3).value for r in range(7, w2["FL"].max_row + 1)}
    assert names["ST"] == "Strut top mount" and names["SL"] == "Strut lower point"
    names = {w2["RL"].cell(r, 2).value: w2["RL"].cell(r, 3).value for r in range(7, w2["RL"].max_row + 1)}
    assert names["L1I"] == "Link 1, chassis end"


def test_template_refuses_what_the_importer_would_not_take(tmp_path):
    with pytest.raises(ValueError, match="units"):
        write_workbook(tmp_path / "a.xlsx", units="cm")
    with pytest.raises(ValueError, match="CAD axes"):
        write_workbook(tmp_path / "a.xlsx", forward="+Z", up="-Z")
    with pytest.raises(ValueError, match=".xlsx"):
        write_workbook(tmp_path / "a.csv")
    with pytest.raises(ValueError, match="layout"):
        S.options_from_layout("pushrod:rocker", "rack")


def test_plain_names_are_the_apps():
    """The workbook's plain names are the app's (desktop/ui/src/stepimport.ts NAMES)."""
    ts = (ROOT / "desktop" / "ui" / "src" / "stepimport.ts").read_text(encoding="utf-8")
    block = ts[ts.index("const NAMES"):ts.index("};", ts.index("const NAMES"))]
    names = dict(re.findall(r"(\w+): \['([^']+)'", block))
    assert names == {k: v[0] for k, v in S.PLAIN_NAMES.items()}
    o = S.options_from_layout("pullrod:upper_wishbone", "fixed_toe_link")
    assert S.plain_name("TRI", o) == "Toe link inner (fixed, no steering)"
    assert S.plain_name("PI", o) == "Pull rod inner"
    assert S.plain_name("RD", S.options_from_layout("none:lower_wishbone", "rack")) == "Damper on the lower wishbone"


# ------------------------------------------------------------------------------------------------ pictures
def test_pictures_exist_for_every_point_of_every_double_wishbone_variant():
    from PIL import Image
    n = 0
    for st, lay in pictures.variants():
        P = pictures.corner_points(st, lay)
        for k in pictures.keys_of(lay):
            p = pictures.picture_path(st, lay, k)
            assert p.is_file(), p
            im = Image.open(p).convert("RGB")
            assert im.size == pictures.SIZE
            # the point is drawn in red where it is, in the front and the side view
            a = np.asarray(im, int)
            for proj, ox in ((pictures.front_xy, 0), (pictures.side_xy, pictures.PANEL_W)):
                x, y = proj(P[k])
                box = a[int(y) - 6:int(y) + 7, int(x + ox) - 6:int(x + ox) + 7]
                red = (box[..., 0] > 170) & (box[..., 1] < 90) & (box[..., 2] < 90)
                assert red.sum() > 10, (st, lay, k, proj.__name__)
            n += 1
    assert n == 12 * len(S.DW_KEYS) + 6 * (len(S.DW_KEYS) - 4)
    assert pictures.axes_path().is_file()
    shipped = {p.name for p in pictures.IMG_DIR.glob("*.png")}
    # the axes picture and the ground clearance points' pictures (0.3.2) besides: nothing stale
    assert len(shipped) == n + 1 + len(pictures.GROUND_IDS)
    for pid in pictures.GROUND_IDS:
        assert pictures.ground_picture_path(pid).is_file()


def test_pictures_are_reproducible(tmp_path):
    """The shipped pictures are what the renderer draws. Everywhere: one picture per point of every variant, each
    one renders, and a changed drawing changes its record. Where the files are made (Linux), the drawing calls match
    the shipped record and the pixels a fresh render: elsewhere the label layout follows the platform's font metrics
    (FreeType widths), so the record differs by design while the shipped PNGs are the same files."""
    import sys

    from PIL import Image
    rec = json.loads((pictures.IMG_DIR / pictures.DRAWING_FILE).read_text(encoding="utf-8"))
    names = {pictures.picture_path(st, lay, k).name for st, lay in pictures.variants() for k in pictures.keys_of(lay)}
    ground = {pictures.ground_picture_path(pid).name for pid in pictures.GROUND_IDS}
    assert set(rec) == {p.name for p in pictures.IMG_DIR.glob("*.png")} == names | {"axes.png"} | ground
    assert pictures.drawing_hash("rack", "pushrod:lower_wishbone", "LF") != pictures.drawing_hash(
        "rack", "pushrod:lower_wishbone", "LR")
    if not sys.platform.startswith("linux"):
        return
    assert rec == pictures.drawing_hashes()
    for st, lay, k in (("rack", "pushrod:lower_wishbone", "LF"), ("fixed_toe_link", "pullrod:upper_wishbone", "RA2"),
                       ("rack", "none:upright", "DC")):
        fresh = tmp_path / "x.png"
        pictures.render(st, lay, k).save(fresh)
        assert pictures.difference(Image.open(fresh), Image.open(pictures.picture_path(st, lay, k))) < 0.5


# ------------------------------------------------------------------------------------------------ round trip
FRAMES = [(f, u) for f in S.AXIS_CODES for u in S.AXIS_CODES if f[1] != u[1]]


@pytest.mark.parametrize("units", S.UNIT_CHOICES)
@pytest.mark.parametrize("forward,up", FRAMES)
def test_generic_car_round_trip_every_frame_and_unit(tmp_path, generic, forward, up, units):
    """The generic FS car typed in any CAD frame and unit (an origin of its own) imports to exactly its points."""
    from suspkin.model.frames import UNITS
    origin = np.array([137.5, -42.25, 18.0]) / UNITS[units]
    p = template_from_project(tmp_path / "car.xlsx", GEN / "project.yaml", units, forward, up, origin)
    rep = import_workbook(p, tmp_path / "out")
    assert rep.ok, [x.line() for x in rep.problems]
    assert not rep.warnings, [x.line() for x in rep.warnings]
    for ax, want in generic[1].items():
        got = load_hardpoints(rep.written[ax])
        assert set(got.corners) == set(want.corners)
        for cid, c in want.corners.items():
            g = got.corners[cid]
            assert set(g.points) == set(c.points)
            err = max(float(np.max(np.abs(g.points[k] - c.points[k]))) for k in c.points)
            assert err <= 1e-9, (cid, err)
            assert abs(g.loaded_radius - c.loaded_radius) <= 1e-9
            assert g.topology.rod == c.topology.rod and g.topology.damper_on == c.topology.damper_on
            assert g.topology.steering == c.topology.steering
            assert np.allclose(g.topology.rack_axis, c.topology.rack_axis, atol=1e-12)
        doc = yaml.safe_load(Path(rep.written[ax]).read_text(encoding="utf-8"))
        assert doc["schema"] == "suspkin.hardpoints/1" and doc["conventions"]["frame"] == "CAD_AXES"
        assert doc["conventions"]["cad_axes"] == {"forward": forward, "up": up}
        assert doc["conventions"]["units"] == units


def test_round_trip_asymmetric_car_and_other_layouts(tmp_path):
    """An asymmetric workbook (the right corners typed) writes both corners; the pullrod and direct-acting example
    corners and the other corner topologies import to their points."""
    pairs = [("double_wishbone_pullrod.yaml", "double_wishbone_direct_acting.yaml"),
             ("macpherson_blundell_2_3_2.yaml", "multilink_knapczyk_five_rod.yaml"),
             ("double_wishbone_pullrod.yaml", "trailing_arm_dixon.yaml")]
    for i, (f, r) in enumerate(pairs):
        d = tmp_path / f"c{i}"
        d.mkdir()
        files = {}
        for ax, src in (("front", f), ("rear", r)):
            doc = yaml.safe_load((EX / src).read_text(encoding="utf-8"))
            doc["axle"] = ax
            blk = doc["corners"][0]
            blk.update(id=S.LEFT_OF[ax], symmetric_partner=S.RIGHT_OF[ax])
            if ax == "rear":                     # behind the front axle
                blk["points"] = {k: [v[0] - 1550.0, v[1], v[2]] for k, v in blk["points"].items()}
            (d / f"{ax}.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
            files[ax] = d / f"{ax}.yaml"
        (d / "p.yaml").write_text(yaml.safe_dump({"schema": "suspkin.project/1", "schema_version": 1, "name": "x",
                                                  "corners": {"front": "front.yaml", "rear": "rear.yaml"}}),
                                  encoding="utf-8")
        p = template_from_project(d / "w.xlsx", d / "p.yaml", "in", "-Y", "+X", (1.0, 2.0, -3.0), mirror=i != 0)
        rep = import_workbook(p, d / "out")
        assert rep.ok, [x.line() for x in rep.errors]
        for ax in S.AXLES:
            want, got = load_hardpoints(files[ax]), load_hardpoints(rep.written[ax])
            for cid, c in want.corners.items():
                err = max(float(np.max(np.abs(got.corners[cid].points[k] - c.points[k]))) for k in c.points)
                assert err <= 1e-9, (pairs[i], cid, err)
            doc = yaml.safe_load(Path(rep.written[ax]).read_text(encoding="utf-8"))
            assert len(doc["corners"]) == (2 if i == 0 else 1)          # asymmetric: both corners written
            if i == 0:
                assert doc["corners"][1]["side"] == "right" and "symmetric_partner" not in doc["corners"][0]


def test_axle_topology_workbook_imports(tmp_path):
    """A solid axle and a twist beam: the example axles typed in the axle sheet import as suspkin.axle/1."""
    from suspkin.topology.axle import axle_from_dict
    for topo in ("solid_axle", "twist_beam"):
        ex = S.axle_example(topo)
        front = yaml.safe_load((GEN / "front.yaml").read_text(encoding="utf-8"))["corners"][0]
        p = write_workbook(tmp_path / f"{topo}.xlsx", S.default_options("front"),
                           S.options_from_layout("", "fixed_toe_link", topo))
        pts = {k: [v[0] - 1550.0, v[1], v[2]] for k, v in ex["points"].items()}
        fill_workbook(p, p, {"FL": {k: v for k, v in front["points"].items()}, "Rear axle": pts},
                      {"car_name": topo, "front.loaded_radius": 230.0, "rear.loaded_radius": ex["wheel"]["loaded_radius"]})
        rep = import_workbook(p, tmp_path / topo)
        assert rep.ok, [x.line() for x in rep.errors]
        doc = yaml.safe_load(Path(rep.written["rear"]).read_text(encoding="utf-8"))
        assert doc["schema"] == "suspkin.axle/1" and doc["topology"] == ex["topology"]
        ah = axle_from_dict(doc)
        want = axle_from_dict(copy.deepcopy({**ex, "points": pts}))
        for k in ex["points"]:
            assert np.allclose(ah.points[k], want.points[k], atol=1e-9)


def test_imported_project_carries_the_car_data(tmp_path, generic):
    p = template_from_project(tmp_path / "c.xlsx", GEN / "project.yaml")
    fill_workbook(p, p, setup={"car.damper_stroke_mm.front": 57.0, "car.damper_compressed_at_design_mm.front": 20.0,
                               "car.bump_stop_gap_mm.rear": 12.0, "car.design_travel_mm.front.bump": 30.0,
                               "car.design_travel_mm.front.rebound": 25.0, "car.brake_front_fraction": 0.65,
                               "car.brake_reaction.rear": "inboard", "car.drive_reaction.rear": "inboard",
                               "category": "fs"})
    rep = import_workbook(p, tmp_path / "out", stem="my car")
    assert rep.ok, [x.line() for x in rep.errors]
    proj = yaml.safe_load(Path(rep.written["project"]).read_text(encoding="utf-8"))
    assert proj["corners"] == {"front": "my car_front.yaml", "rear": "my car_rear.yaml"}
    v = proj["vehicle"]
    assert v["spring_rate_front"] == 45.0 and v["mass_kg"] == 280.0 and v["front_weight_fraction"] == 0.47
    assert v["damper_stroke_mm"] == {"front": 57.0} and v["damper_compressed_at_design_mm"] == {"front": 20.0}
    assert v["bump_stop_gap_mm"] == {"rear": 12.0} and v["design_travel_mm"] == {"front": [30.0, 25.0]}
    assert v["brake_reaction"] == {"rear": "inboard"} and v["drive_reaction"] == {"rear": "inboard"}
    assert v["brake_front_fraction"] == 0.65 and v["drive"] == "rear"
    from suspkin.app.project import load_project
    load_project(rep.written["project"])                              # a valid project
    front = yaml.safe_load(Path(rep.written["front"]).read_text(encoding="utf-8"))
    assert front["vehicle"]["category"] == "fs" and front["vehicle"]["max_rack_travel_mm"] == 25.0
    assert front["vehicle"]["wheelbase_mm"]["value"] == 1550.0
    # each point's source note and cells
    pv = front["corners"][0]["provenance"]["points"]
    assert pv["UBJ"] == {"source": "from front.yaml", "sheet_id": "FL!E12:G12"}


def test_example_sheet_is_the_generic_car_and_is_not_read(tmp_path, generic):
    p = write_workbook(tmp_path / "t.xlsx")
    ws = openpyxl.load_workbook(p)["Example"]
    want = yaml.safe_load((GEN / "front.yaml").read_text(encoding="utf-8"))["corners"][0]["points"]
    got = {ws.cell(r, 2).value: [ws.cell(r, c).value for c in (5, 6, 7)] for r in range(1, ws.max_row + 1)
           if ws.cell(r, 1).value == "FL"}
    assert got == want
    data = read_workbook(p)
    assert "Example" not in data.sheets


# ------------------------------------------------------------------------------------------------ wrong rows
@needs_lo
def test_partial_and_wrong_rows_status_checks_and_importer(tmp_path, generic):
    """Partial and wrong rows: the right status and colour code, the Checks results after recalculation, and the
    importer names each with its sheet and cell."""
    p = Path(shutil.copy(generic[0], tmp_path / "bad.xlsx"))
    fl = read_workbook(p).sheets["FL"]
    lbj, ubj, tro, ra1 = (list(fl[k].raw) for k in ("LBJ", "UBJ", "TRO", "RA1"))
    fill_workbook(p, p, {"FL": {"UBJ": [ubj[0], None, ubj[2]],          # partial row
                                "LBJ": ["5.0 mm", lbj[1], lbj[2]],       # text in a number cell
                                "TRO": [tro[0], -tro[1], tro[2]],        # on the other side of the centreline
                                "RA2": ra1,                              # the rocker axis points coincide
                                "PI": [-5.0, 285.0, 1200.0]},            # a pushrod far too long
                        "RL": {"TRI": None, "UBJ": [-1560.0, None, 330.0]}},  # a blank and a partial row
                  {"front.loaded_radius": None})
    out = xlsx_recalc.recalc(p)
    assert out["total_errors"] == 0, out
    wb = _values(p)
    ws = wb["FL"]
    st = {ws.cell(r, 2).value: (ws.cell(r, 9).value, ws.cell(r, 15).value) for r in range(7, ws.max_row + 1)}
    assert st["UBJ"] == ("error: fill X, Y and Z", 2)
    assert st["LBJ"] == ("error: not a number", 2)
    # an outboard point far over the centreline: a sign slip, an error (a chassis point near it stays a check)
    assert st["TRO"][0].startswith("error: wrong side (y -560") and st["TRO"][1] == 2
    assert st["LF"] == ("ok", 0) and st["CP"] == ("optional", 3)
    # the colours: one conditional format per severity on the status column, from the hidden severity column
    # (read from the workbook as written: LibreOffice's own copy stores the formats its way)
    rules = [(r.formula[0], r.dxf.fill.fgColor.rgb) for cf in openpyxl.load_workbook(generic[0])["FL"].conditional_formatting
             for r in cf.rules]
    assert [(f, c[-6:]) for f, c in rules] == [(f'AND($O7<>"",$O7={k})', v[0]) for k, v in sorted(
        __import__("suspkin.io.workbook.template", fromlist=["SEV"]).SEV.items())]
    ch = _checks(p)

    def find(text, where):
        return next(r for r in ch if r[0].startswith(text) and r[1] == where)
    assert find("Every needed point", "FL")[3:] == ("error: 1 row(s) with text in a number cell", 2)
    assert find("Points on the corner's own side", "FL")[4] == 2
    assert find("Rocker axis points apart", "FL")[3:] == ("error: RA1 and RA2 are 0 mm apart: use the two bearing "
                                                          "mid-planes, as far apart as the rocker allows", 2)
    assert find("Pushrod (PO to PI)", "FL")[3].startswith("check: outside the usual range")
    assert find("Front loaded tyre radius", "Setup")[3].startswith("error: give it")
    assert find("TRO left and right", "FL, FR")[3] == "not compared"
    assert find("Every needed point", "RL")[3:] == ("error: 1 partial row(s), 1 missing: see the red rows of RL", 2)
    assert find("Every needed point", "FR")[3:] == ("not needed: mirrored from the left", 3)
    summary = wb["Checks"]["A3"].value
    assert re.match(r"Not ready: \d+ check\(s\) in red to fix before importing, \d+ in amber to look at", summary)
    # the importer: every problem with its sheet and cell
    rep = import_workbook(p)
    assert not rep.ok
    lines = {x.where: x for x in rep.problems}
    assert lines["FL!F12"].severity == "error" and "partial row" in lines["FL!F12"].text
    assert lines["FL!E11"].severity == "error" and "'5.0 mm' is not a number" in lines["FL!E11"].text
    assert lines["FL!F13"].severity == "error" and "other side of the centreline" in lines["FL!F13"].text
    assert lines["FL!E21"].severity == "error" and "RA1 and RA2 are 0.0 mm apart" in lines["FL!E21"].text
    assert any(x.where == "FL!E19" and "outside the usual" in x.text for x in rep.warnings)
    assert any(x.sheet == "Setup" and "loaded tyre radius" in x.text for x in rep.errors)
    assert lines["RL!F12"].severity == "error" and lines["RL!E14"].text == "TRI (Toe link inner (fixed, no steering)) is missing"
    assert not rep.written


@needs_lo
def test_setup_errors_unit_slip_and_symmetry(tmp_path, generic):
    """A frame that is not one, a unit slip and an asymmetric right side: no formula error, the Checks say so, and the
    importer names the cells."""
    p = Path(shutil.copy(generic[0], tmp_path / "frame.xlsx"))
    fill_workbook(p, p, setup={"up": "-X"})                         # forward +X, up -X: not a frame
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    ch = _checks(p)
    assert next(r for r in ch if r[0] == "CAD axes forward and up")[3:] == (
        "error: choose two different axes (+X ... -Z)", 2)
    rep = import_workbook(p)
    cell = next(x for x in rep.errors if "CAD axes" in x.text)
    assert cell.sheet == "Setup" and re.fullmatch(r"B\d+", cell.cell)
    # the numbers are in metres, the unit says mm
    q = template_from_project(tmp_path / "slip.xlsx", GEN / "project.yaml", "m")
    fill_workbook(q, q, setup={"units": "mm"})
    assert xlsx_recalc.recalc(q)["total_errors"] == 0
    slip = [r for r in _checks(q) if r[0] == "Coordinates in the unit chosen on Setup" and r[1] in ("FL", "RL")]
    assert all(r[3].startswith("error: every coordinate is under 20 mm") for r in slip)
    rep = import_workbook(q)
    assert any("every coordinate on FL is under 20 mm" in x.text and x.sheet == "Setup" for x in rep.errors)
    # an asymmetric car with its right side 2 mm off at the upper ball joint
    a = template_from_project(tmp_path / "asym.xlsx", GEN / "project.yaml", mirror=False)
    fr = read_workbook(a).sheets["FR"]
    ubj = list(fr["UBJ"].raw)
    fill_workbook(a, a, {"FR": {"UBJ": [ubj[0] + 2.0, ubj[1], ubj[2]]}})
    assert xlsx_recalc.recalc(a)["total_errors"] == 0
    sym = next(r for r in _checks(a) if r[0] == "UBJ left and right")
    assert abs(sym[2] - 2.0) < 1e-9 and sym[3].startswith("check: the right side is not the mirror image")
    assert next(r for r in _checks(a) if r[0] == "LF left and right")[3:] == ("ok", 0)
    rep = import_workbook(a)
    assert rep.ok
    w = next(x for x in rep.warnings if "left and right differ" in x.text)
    assert w.where == "FR!E12" and "UBJ 2.00 mm" in w.text
    # a complete car: every check green after recalculation
    g = Path(shutil.copy(generic[0], tmp_path / "ok.xlsx"))
    assert xlsx_recalc.recalc(g)["total_errors"] == 0
    assert _values(g)["Checks"]["A3"].value == "All checks pass: ready to import"
    assert {r[4] for r in _checks(g)} <= {0, 3}


def _copy(generic, tmp_path, name):
    return Path(shutil.copy(generic[0], tmp_path / name))


@needs_lo
def test_duplicate_rows_and_setup_items_are_errors(tmp_path, generic):
    """A symbol on two rows (a copied row, inserted anywhere) or a Setup item on two rows: an error naming both
    cells, in the importer and on the Checks sheet."""
    p = _copy(generic, tmp_path, "dup.xlsx")
    wb = openpyxl.load_workbook(p)
    ws = wb["FL"]
    for c in range(2, 9):
        ws.cell(31, c).value = ws.cell(_row_of(ws, "LBJ"), c).value
    ws.cell(31, 5).value = 45.0
    st = wb["Setup"]
    r = next(r for r in range(1, st.max_row + 1) if st.cell(r, 5).value == "units")
    last = st.max_row + 2
    st.cell(last, 5).value = "units"
    st.cell(last, 2).value = "in"
    wb.save(p)
    rep = import_workbook(p)
    assert not rep.ok
    lbj = next(x for x in rep.errors if x.key == "LBJ")
    assert lbj.text == "LBJ is on 2 rows: FL!B11 and FL!B31" and lbj.where == "FL!B31"
    u = next(x for x in rep.errors if "'units'" in x.text)
    assert f"Setup!B{r} and Setup!B{last}" in u.text
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    ch = _checks(p)
    assert next(x for x in ch if x[0] == "Every symbol on one row only" and x[1] == "FL")[3:] == (
        "error: 2 rows share a symbol: keep one row per symbol on FL", 2)
    assert next(x for x in ch if x[0] == "Every symbol on one row only" and x[1] == "RL")[4] == 0
    assert next(x for x in ch if x[0] == "Every Setup item on one row only")[4] == 2


@needs_lo
def test_wrong_side_corner_is_an_error(tmp_path, generic):
    """An asymmetric car whose right corner is typed with the left side's sign is an error (it would save two left
    corners); a single outboard point flipped is an error too, and so is a single chassis point across the
    centreline (a sign slip); a chassis point on the centreline is a check."""
    a = template_from_project(tmp_path / "a.xlsx", GEN / "project.yaml", mirror=False)
    fr = read_workbook(a).sheets["FR"]
    fill_workbook(a, a, {"FR": {k: [v.raw[0], -v.raw[1], v.raw[2]] for k, v in fr.items() if v.raw[0] is not None}})
    rep = import_workbook(a)
    e = next(x for x in rep.errors if x.corner == "FR")
    assert e.text.startswith("FR is on the other side of the centreline") and e.where == "FR!F15"   # WC's Y
    assert xlsx_recalc.recalc(a)["total_errors"] == 0
    row = next(x for x in _checks(a) if x[0] == "Points on the corner's own side" and x[1] == "FR")
    assert row[3].startswith("error: 16 point(s) on the other side") and row[4] == 2
    b = template_from_project(tmp_path / "b.xlsx", GEN / "project.yaml", mirror=False)
    tro = list(read_workbook(b).sheets["FR"]["TRO"].raw)
    dc = list(read_workbook(b).sheets["FL"]["DC"].raw)
    fill_workbook(b, b, {"FR": {"TRO": [tro[0], -tro[1], tro[2]]}, "FL": {"DC": [dc[0], -20.0, dc[2]]}})
    rep = import_workbook(b)
    # the two sign slips (the flipped TRO also leaves the upright's envelope and is no longer outboard of TRI);
    # (both sides typed) TRO and DC more than 10 mm from their mirror images are checks
    assert sorted({x.where for x in rep.errors}) == ["FL!F23", "FR!E13", "FR!F13"]
    assert sum("TRO is 1165 mm from WC" in x.text or "TRO is not outboard of TRI" in x.text for x in rep.errors) == 2
    assert next(x for x in rep.errors if x.where == "FL!F23").text == "DC is on the other side of the centreline (y -20.0 mm)"
    assert {x.where for x in rep.warnings if "probably measured on a face" in x.text} == {"FR!E13", "FR!E23"}
    assert xlsx_recalc.recalc(b)["total_errors"] == 0
    ws = _values(b)["FR"]
    assert ws.cell(_row_of(ws, "TRO"), 9).value.startswith("error: wrong side") and ws.cell(_row_of(ws, "TRO"), 15).value == 2
    ws = _values(b)["FL"]
    assert ws.cell(_row_of(ws, "DC"), 9).value.startswith("error: wrong side") and ws.cell(_row_of(ws, "DC"), 15).value == 2
    # on the centreline: a check
    c = template_from_project(tmp_path / "c.xlsx", GEN / "project.yaml", mirror=False)
    fill_workbook(c, c, {"FL": {"DC": [dc[0], 0.0, dc[2]]}, "FR": {"DC": [dc[0], 0.0, dc[2]]}})
    rep = import_workbook(c)
    assert not [x for x in rep.errors if "centreline" in x.text], [x.line() for x in rep.errors]
    assert any(x.where == "FL!E23" and "other side" in x.text for x in rep.warnings)
    assert xlsx_recalc.recalc(c)["total_errors"] == 0
    ws = _values(c)["FL"]
    assert ws.cell(_row_of(ws, "DC"), 9).value.startswith("check: wrong side") and ws.cell(_row_of(ws, "DC"), 15).value == 1
    # a mirrored workbook: right points typed for the symmetry check only stay checks
    m = Path(shutil.copy(generic[0], tmp_path / "m.xlsx"))
    fill_workbook(m, m, {"FR": {"TRO": tro}})
    assert import_workbook(m).ok


@needs_lo
@pytest.mark.parametrize("typed,unit,word", [("in", "mm", "inches"), ("m", "in", "metres"), ("mm", "m", "millimetres")])
def test_numbers_in_another_unit_are_named(tmp_path, typed, unit, word):
    """Inches typed with the unit set to mm (and the like): the track and the wheelbase fit the FS ranges only in
    the other unit, an error naming it, in the importer and on the Checks sheet."""
    p = template_from_project(tmp_path / "u.xlsx", GEN / "project.yaml", typed)
    fill_workbook(p, p, setup={"units": unit})
    rep = import_workbook(p)
    e = next(x for x in rep.errors if "look like" in x.text)
    assert e.text.startswith(f"the numbers look like {word}") and e.sheet == "Setup"
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    row = next(x for x in _checks(p) if x[0] == "The numbers are in the unit chosen (track and wheelbase)")
    assert row[3].endswith(f"these look like {word} (Units on Setup)") and row[4] == 2
    ok = template_from_project(tmp_path / "ok.xlsx", GEN / "project.yaml", typed)
    assert import_workbook(ok).ok


@needs_lo
def test_formulas_units_internal_values_and_layout(tmp_path, generic):
    """A formula with no saved value is said, in a point row and on Setup; ft is refused; a dropdown typed as its
    internal value is taken by the importer and the Checks alike; a layout other than the pictures' is a warning."""
    p = _copy(generic, tmp_path, "f.xlsx")
    wb = openpyxl.load_workbook(p)
    ws = wb["FL"]
    ws.cell(_row_of(ws, "WC"), 5).value = "=1+1"
    st = wb["Setup"]
    rows = {st.cell(r, 5).value: r for r in range(1, st.max_row + 1)}
    st.cell(rows["car.mass_kg"], 2).value = "=280"
    wb.save(p)
    rep = import_workbook(p)
    assert next(x for x in rep.errors if x.key == "WC").text == "WC (Wheel centre), X: a formula with no saved value"
    assert any("'car.mass_kg' is a formula with no saved value" in x.text for x in rep.errors)
    q = _copy(generic, tmp_path, "ft.xlsx")
    fill_workbook(q, q, setup={"units": "ft"})
    assert any(x.text == "the unit is 'ft'" for x in import_workbook(q).errors)
    v = _copy(generic, tmp_path, "v.xlsx")
    fill_workbook(v, v, setup={"rear.rod": "pullrod", "rear.rod_attach": "upper_wishbone", "units": "MM"})
    rep = import_workbook(v)
    assert rep.ok and rep.options["rear"].rod == "pullrod"
    w = next(x for x in rep.warnings if "pictures were drawn for" in x.text)
    assert w.sheet == "Setup" and "pullrod on the upper wishbone" in w.text
    assert xlsx_recalc.recalc(v)["total_errors"] == 0
    ch = _checks(v)
    assert next(x for x in ch if x[0] == "Rear push or pull rod")[4] == 0
    assert next(x for x in ch if x[0] == "Units")[4] == 0
    assert next(x for x in ch if x[0] == "Rear pictures match the layout")[4] == 1
    # the dropdowns use defined names (Excel 2007 refuses a list on another sheet)
    dv = [d.formula1 for d in openpyxl.load_workbook(generic[0])["Setup"].data_validations.dataValidation
          if d.type == "list"]
    assert dv and all(re.fullmatch(r"=?sk_list_\w+", f) for f in dv)


def test_step_fill_takes_a_partly_filled_workbook(tmp_path, generic):
    """The STEP import's fill takes the points a partly filled workbook gives, with its problems as notes."""
    from suspkin.cad.pick.fill import read_source
    p = _copy(generic, tmp_path, "part.xlsx")
    fill_workbook(p, p, {"FL": {"UBJ": [-10.0, None, 330.0], "TRO": None}})
    src = read_source(p)
    fl = next(c for c in src["corners"] if c["id"] == "FL")
    assert "UBJ" not in fl["points"] and "TRO" not in fl["points"]
    assert np.allclose(fl["points"]["LBJ"], [5.0, 570.0, 120.0])
    assert any("FL!F12" in n for n in src["notes"]) and any("TRO" in n for n in src["notes"])


def test_asymmetric_round_trip(tmp_path):
    """A car whose right corners are not the mirror of the left ones: FR and RR come back as typed."""
    d = tmp_path / "car"
    d.mkdir()
    for ax in S.AXLES:
        doc = yaml.safe_load((GEN / f"{ax}.yaml").read_text(encoding="utf-8"))
        left = doc["corners"][0]
        left.pop("symmetric_partner")
        right = copy.deepcopy(left)
        right.update(id=S.RIGHT_OF[ax], side="right")
        right["points"] = {k: [v[0] + (3.0 if k in ("UBJ", "TRO") else 0.0), -v[1] - (2.0 if k == "LBJ" else 0.0), v[2]]
                           for k, v in left["points"].items()}
        doc["corners"] = [left, right]
        (d / f"{ax}.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    shutil.copy(GEN / "project.yaml", d / "project.yaml")
    p = template_from_project(tmp_path / "a.xlsx", d / "project.yaml", "m", "+Z", "+Y", (0.1, 0.0, -0.2), mirror=False)
    rep = import_workbook(p, tmp_path / "out")
    assert rep.ok, [x.line() for x in rep.errors]
    assert any("left and right differ" in x.text for x in rep.warnings)
    for ax in S.AXLES:
        want, got = load_hardpoints(d / f"{ax}.yaml"), load_hardpoints(rep.written[ax])
        for cid in (S.LEFT_OF[ax], S.RIGHT_OF[ax]):
            for k, v in want.corners[cid].points.items():
                assert np.allclose(got.corners[cid].points[k], v, atol=1e-9), (cid, k)
        assert not np.allclose(got.corners[S.RIGHT_OF[ax]].points["UBJ"], got.corners[S.LEFT_OF[ax]].points["UBJ"])


def test_importer_messages_for_missing_and_ignored_points(tmp_path, generic):
    p = Path(shutil.copy(generic[0], tmp_path / "m.xlsx"))
    fill_workbook(p, p, {"RL": {"WC": None}}, {"rear.damper": "Lower wishbone", "car_name": None})
    rep = workbook_to_documents(read_workbook(p))
    assert [x.line() for x in rep.errors] == ["RL!E15: WC (Wheel centre) is missing. Type X, Y and Z"]
    ign = [x.where for x in rep.warnings if "does not use it" in x.text]
    assert ign == []                                                 # RD, DC are used by a damper on an arm too
    assert any(x.where == "Setup!B6" and "no name" in x.text for x in rep.warnings)
    fill_workbook(p, p, {"RL": {"WC": [-1550.0, 600.0, 230.0]}}, {"rear.rod": "None (direct-acting damper)",
                                                                   "rear.damper": "Rocker"})
    rep = workbook_to_documents(read_workbook(p))
    assert any(x.where.startswith("Setup!B") and "no push or pull rod" in x.text for x in rep.errors)
    fill_workbook(p, p, setup={"rear.damper": "Lower wishbone"})
    rep = workbook_to_documents(read_workbook(p))
    assert sorted(x.key for x in rep.warnings if "does not use it" in x.text) == ["PI", "PO", "RA1", "RA2"]


# ------------------------------------------------------------------------------------------------ skips
def test_skips_as_the_step_import(tmp_path, generic):
    """The front tie rods and rear toe links left blank: skipped, they are assumed for zero bump steer and say so;
    a blank damper on a rocker is left out; a right side typed with a gap mirrors the left."""
    from suspkin.cad.pick.assume import assumed_status
    p = Path(shutil.copy(generic[0], tmp_path / "s.xlsx"))
    fill_workbook(p, p, {"FL": {"TRO": None, "TRI": None}, "RL": {"TRI": None, "RD": None, "DC": None}},
                  {"forward": "+Z", "up": "+Y"})
    data = read_workbook(p)
    rep = workbook_to_documents(data)
    assert {(x.corner, x.key) for x in rep.errors} >= {("FL", "TRO"), ("FL", "TRI"), ("RL", "TRI"), ("RL", "RD")}
    assert "--skip-steering front" in next(x for x in rep.errors if x.key == "TRO").fix
    skip = {"steering": {"front", "rear"}, "damper": {"rear"}}
    # the frame is wrong for these numbers (they are ISO 8855): the corners land on the wrong side, an error even with
    # the skips; fixed back, the skips stay
    rep = workbook_to_documents(read_workbook(p), skip)
    assert not rep.ok and any("other side of the centreline" in x.text for x in rep.errors)
    fill_workbook(p, p, setup={"forward": "+X", "up": "+Z"})
    rep = workbook_to_documents(read_workbook(p), skip)
    assert rep.ok, [x.line() for x in rep.errors]
    assert any("tie rods assumed for zero bump steer" in t for t in rep.assumed)
    assert any("toe links (fixed, no steering) not designed" in t for t in rep.assumed)
    assert any("rear damper is left out" in t for t in rep.assumed)
    from suspkin.model.hardpoints import load_hardpoints_dict
    for ax, keys in (("front", ["TRI", "TRO"]), ("rear", ["TRI"])):
        doc = rep.documents[ax]
        hf = load_hardpoints_dict(copy.deepcopy(doc))
        hp = hf.corners[S.LEFT_OF[ax]]
        st = assumed_status(hp.points, hp.provenance["assumed"])
        assert st["state"] == "assumed" and st["keys"] == keys
        assert hp.provenance["points"][keys[0]]["source"].startswith("assumed")
    rear = rep.documents["rear"]["corners"][0]
    assert rear["topology"]["damper"] == {"attach": "none"} and "RD" not in rear["points"]
    assert rear["provenance"]["skipped"]["damper"].startswith("damper not designed yet")
    # the given rear TRO is kept, only TRI is placed
    assert rear["points"]["TRO"] == [-1620.0, 560.0, 150.0]
    # an asymmetric workbook with a gap on the right: the right side mirrors the left
    a = template_from_project(tmp_path / "a.xlsx", GEN / "project.yaml", mirror=False)
    fill_workbook(a, a, {"FR": {"UBJ": None}})
    assert not workbook_to_documents(read_workbook(a)).ok
    rep = workbook_to_documents(read_workbook(a), {"right": {"front"}})
    assert rep.ok and rep.documents["front"]["corners"][0]["symmetric_partner"] == "FR"
    assert len(rep.documents["front"]["corners"]) == 1 and len(rep.documents["rear"]["corners"]) == 2


# ------------------------------------------------------------------------------------------------ formats, CLI
def test_detect_format_and_team_sheet_still_imports(tmp_path, generic, capsys):
    from suspkin.__main__ import main
    assert detect_format(generic[0]) == FORMAT_SUSPKIN
    (tmp_path / "x.xlsx").write_bytes(b"not a workbook")
    with pytest.raises(WorkbookError, match="not an Excel workbook"):
        detect_format(tmp_path / "x.xlsx")
    wb = openpyxl.Workbook()
    wb.save(tmp_path / "other.xlsx")
    with pytest.raises(WorkbookError, match="neither a suspkin hardpoint workbook"):
        detect_format(tmp_path / "other.xlsx")
    assert main(["import-workbook", str(tmp_path / "other.xlsx"), "--out-dir", str(tmp_path / "o")]) == 1
    if not TEAM.exists():
        pytest.skip("team workbook not in this checkout")
    assert detect_format(TEAM) == FORMAT_TEAM
    with pytest.raises(WorkbookError, match="team's old suspension input sheet"):
        read_workbook(TEAM)
    # import-workbook on the team sheet writes exactly what import-xlsx writes
    assert main(["import-xlsx", str(TEAM), "--out-dir", str(tmp_path / "a")]) == 0
    assert main(["import-workbook", str(TEAM), "--out-dir", str(tmp_path / "b")]) == 0
    for f in sorted((tmp_path / "a").glob("*.yaml")):
        assert f.read_text(encoding="utf-8") == (tmp_path / "b" / f.name).read_text(encoding="utf-8")
    assert len(list((tmp_path / "a").glob("*.yaml"))) == 2


def test_step_import_fill_reads_the_workbook(generic):
    """The STEP import's "Fill missing from a hardpoint file" reads the workbook (in suspkin's frame, mm)."""
    from suspkin.cad.pick.fill import read_source
    src = read_source(generic[0])
    assert src["kind"] == "workbook"
    by = {(c["axle"], c["side"]): c["points"] for c in src["corners"]}
    for ax, hf in generic[1].items():
        c = hf.corners[S.LEFT_OF[ax]]
        for k, v in c.points.items():
            assert np.allclose(by[(ax, "left")][k], v, atol=1e-9)


def test_cli_template_and_import(tmp_path, capsys):
    from suspkin.__main__ import main
    out = tmp_path / "w.xlsx"
    assert main(["workbook-template", "--out", str(out), "--rear-layout", "pullrod:upper_wishbone", "--units", "in",
                 "--forward=-Y", "--up", "+X"]) == 0
    assert "rear: Double wishbone, pullrod on the upper wishbone" in capsys.readouterr().out
    data = read_workbook(out)
    assert data.setup["units"][0] == "in" and data.setup["forward"][0] == "-Y" and data.setup["up"][0] == "+X"
    assert data.generated["rear"].rod == "pullrod"
    assert main(["import-workbook", str(out), "--out-dir", str(tmp_path / "o")]) == 1
    text = capsys.readouterr().out
    assert "error: FL!E7: LF (Lower wishbone, front pivot) is missing" in text and "nothing written" in text
    assert not (tmp_path / "o").exists()
    filled = tmp_path / "f.xlsx"
    assert main(["workbook-template", "--fill-from", str(GEN / "project.yaml"), "--out", str(filled),
                 "--units", "m", "--forward", "+Z", "--up", "+Y"]) == 0
    fill_workbook(filled, filled, {"FL": {"TRO": None, "TRI": None}})
    assert main(["import-workbook", str(filled), "--out-dir", str(tmp_path / "o")]) == 1
    assert main(["import-workbook", str(filled), "--out-dir", str(tmp_path / "o"), "--skip-steering", "front",
                 "--stem", "car"]) == 0
    text = capsys.readouterr().out
    assert "assumed: front steering not designed" in text
    assert {p.name for p in (tmp_path / "o").glob("*.yaml")} == {"car.yaml", "car_front.yaml", "car_rear.yaml"}
    from suspkin.app.project import load_project
    assert load_project(tmp_path / "o" / "car.yaml").name == "generic FS car"


# ------------------------------------------------------------------------------------------------ the app
def test_app_routes_template_import_skip_check_save(tmp_path, generic):
    from suspkin.server.http import App
    app = App("t")
    opts = app.route("GET", "/api/workbook/options", {})
    assert [x["value"] for x in opts["layouts"]] == list(S.LAYOUTS)
    out = app.route("POST", "/api/workbook/template", {"path": str(tmp_path / "new"), "rear": {
        "layout": "none:upright", "steering": "fixed_toe_link"}, "units": "m"})
    assert out["path"].endswith("new.xlsx") and "direct-acting damper on the upright" in out["rear"]
    with pytest.raises(ValueError, match="already exist"):
        app.route("POST", "/api/workbook/template", {"path": out["path"]})
    with pytest.raises(ValueError, match="full path"):
        app.route("POST", "/api/workbook/template", {"path": "relative.xlsx"})
    p = Path(shutil.copy(generic[0], tmp_path / "g.xlsx"))
    fill_workbook(p, p, {"FL": {"TRO": None, "TRI": None}, "RL": {"RD": None, "DC": None}})
    st = app.route("POST", "/api/workbook/load", {"path": str(p)})
    assert st["kind"] == "suspkin" and st["summary"] == {"found": 28, "missing": 4, "skipped": 0, "assumed": 0}
    rows = {r["key"]: r for r in st["corners"]["FL"]["rows"]}
    assert rows["TRO"]["status"] == "missing" and rows["TRO"]["skip"] == "steering" and rows["TRO"]["cell"] == "FL!E13:G13"
    assert rows["LF"]["status"] == "confirmed" and rows["LF"]["how"] == "file"
    assert np.allclose(rows["LF"]["vehicle"], [150.0, 250.0, 112.0])
    assert st["corners"]["FR"]["mirrored"]
    v = app.route("POST", "/api/workbook/validate", {})
    assert not v["ok"]
    issue = next(i for i in v["issues"] if "TRO" in i["text"])
    assert issue["goto"] == {"step": 2, "corner": "FL", "key": "TRO"} and issue["cell"] == "FL!E13"
    with pytest.raises(ValueError, match="cannot be skipped"):
        app.route("POST", "/api/workbook/skip", {"corner": "FL", "key": "LF"})
    app.route("POST", "/api/workbook/skip", {"corner": "FL", "key": "TRI"})
    st = app.route("POST", "/api/workbook/skip", {"corner": "RL", "key": "DC"})
    assert st["summary"]["missing"] == 0 and st["summary"]["assumed"] == 2
    v = app.route("POST", "/api/workbook/validate", {})
    assert v["ok"], v["errors"]
    assert any("tie rods assumed" in t for t in v["assumed"]) and any("rear damper is left out" in t for t in v["assumed"])
    assert v["axles"]["front"]["kinematics"]["bump_ok"].startswith("11 of 11")
    with pytest.raises(ValueError, match="bundled"):
        app.route("POST", "/api/workbook/export", {"path": str(GEN / "x.yaml")})
    out = app.route("POST", "/api/workbook/export", {"path": str(tmp_path / "car" / "imported.yaml")})
    assert len(out["written"]) == 3 and out["model"]["name"] == "generic FS car"
    assert out["model"]["axles"]["front"]["assumed"]["state"] == "assumed"
    with pytest.raises(ValueError, match="already exist"):
        app.route("POST", "/api/workbook/export", {"path": str(tmp_path / "car" / "imported.yaml")})
    # put back: the tie rods are missing again
    st = app.route("POST", "/api/workbook/skip", {"corner": "FL", "key": "TRO", "undo": True})
    assert st["summary"]["missing"] == 2
    assert app.route("POST", "/api/workbook/close", {}) == {"loaded": False}
    if TEAM.exists():
        st = app.route("POST", "/api/workbook/load", {"path": str(TEAM)})
        assert st["kind"] == "team" and st["summary"]["missing"] == 0
        assert app.route("POST", "/api/workbook/validate", {})["ok"]


def test_skip_with_the_inner_tie_rod_typed_and_the_outer_blank_gives_zero_bump_steer(tmp_path):
    """Review 0.3.2: TRI typed, TRO blank, the front steering skipped. The importer dropped the typed TRI, placed TRO
    on the assumed arm and wrote back only TRO, so the corner had its typed TRI with that TRO: about -130 deg/m. TRO is
    now placed for the typed TRI: about 0 deg/m at design on both sides, the typed TRI kept."""
    from suspkin.model.hardpoints import load_hardpoints_dict
    from suspkin.sweeps import sweep
    p = template_from_project(tmp_path / "lr.xlsx", GEN / "project.yaml", mirror=False)
    fill_workbook(p, p, {"FL": {"TRO": None}, "FR": {"TRO": None}})
    rep = workbook_to_documents(read_workbook(p), {"steering": {"front"}})
    assert rep.ok, [x.line() for x in rep.errors]
    tri0 = np.asarray(next(c for c in load_hardpoints(GEN / "front.yaml").corners.values()
                           if c.side == "left").points["TRI"], float)
    seen = 0
    for blk in rep.documents["front"]["corners"]:
        M = np.array([1.0, -1.0, 1.0]) if blk["side"] == "right" else np.ones(3)
        assert blk["provenance"]["assumed"]["steering"] == ["TRO"]
        assert np.allclose(np.asarray(blk["points"]["TRI"], float) * M, tri0, atol=1e-6)   # the typed TRI is kept
        doc = copy.deepcopy(rep.documents["front"])
        b = copy.deepcopy(blk)
        b["points"] = {k: [float(x) for x in np.asarray(v, float) * M] for k, v in b["points"].items()}
        b["side"], b["id"] = "left", "FL"                               # the corner on the left template
        doc["corners"] = [b]
        t = sweep(load_hardpoints_dict(doc), bump=(-25.0, 25.0, 5.0))
        i0 = list(t["bump_mm"]).index(0.0)
        assert abs(float(t["bump_steer_deg_per_m"][i0])) < 0.05, (blk["id"], float(t["bump_steer_deg_per_m"][i0]))
        seen += 1
    assert seen == 2
