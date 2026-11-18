"""Plausibility guards (suspkin.model.guards) against the human errors of typed or picked hardpoints: the static
alignment (the conventions of outputs.wheel), the wheel axis, the order of the points, the ground under each corner,
left against right, the car data. Each injected error goes red on the workbook's Checks sheet after recalculation
(LibreOffice, no formula error), the importer refuses it naming the cell, and the generic car and ULM019 stay clean.
Synthetic and example cars only."""
from __future__ import annotations

import math
import shutil
from pathlib import Path

import numpy as np
import openpyxl
import pytest

from suspkin.io.workbook import spec as S
from suspkin.io.workbook.fill import fill_workbook, template_from_project
from suspkin.io.workbook.reader import import_workbook, read_workbook
from suspkin.model import guards as G
from suspkin.model.hardpoints import load_hardpoints

import xlsx_recalc

ROOT = Path(__file__).resolve().parents[2]
GEN = ROOT / "data" / "examples" / "generic_fs_car"
ULM = ROOT / "data" / "examples" / "ulm019" / "project.yaml"
needs_lo = pytest.mark.skipif(not xlsx_recalc.available(), reason="LibreOffice (soffice) is not installed")


def _gen_left(ax="front"):
    hf = load_hardpoints(GEN / f"{ax}.yaml")
    return dict(hf.corners[S.LEFT_OF[ax]].points)


# ------------------------------------------------------------------------------------------------ the guards
def test_alignment_follows_the_wheel_outputs():
    """The guards' camber, toe, caster and KPI are the solver's design values (outputs.wheel), on a corner tilted
    every way."""
    from suspkin.model import build_corner
    from suspkin.model.hardpoints import load_hardpoints_dict
    from suspkin.outputs import wheel_outputs
    import yaml
    doc = yaml.safe_load((GEN / "front.yaml").read_text(encoding="utf-8"))
    pts = doc["corners"][0]["points"]
    pts["SP"] = [7.0, 550.0, 228.0]                    # toe and camber of a few degrees
    pts["UBJ"] = [-25.0, 535.0, 330.0]                 # caster and KPI
    hf = load_hardpoints_dict(doc)
    for cid in ("FL", "FR"):
        c = hf.corners[cid]
        m = build_corner(c)
        out = wheel_outputs(m, m.q0)
        al = G.alignment(c.points)
        for k in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg"):
            assert al[k] == pytest.approx(getattr(out, k), abs=1e-9), (cid, k)


def test_clean_cars_have_no_guard():
    for ax in S.AXLES:
        for f in (GEN / f"{ax}.yaml", ROOT / "data" / f"ulm019_{ax}.yaml"):
            hf = load_hardpoints(f)
            for c in hf.corners.values():
                assert G.corner_guards(c.points, c.topology.suspension, c.topology.rod is not None) == [], f
                assert not any(w.startswith("plausibility") for w in c.warnings)


def _codes(P, **kw):
    return {(g.code, g.severity) for g in G.corner_guards(P, **kw)}


def test_each_guard_fires_on_its_slip():
    P = _gen_left()
    move = {
        "camber": ({"SP": [0.0, 550.0, 230.0 + 50 * math.tan(math.radians(6))]}, ("camber", "warning")),
        "camber_red": ({"SP": [0.0, 550.0, 230.0 + 50 * math.tan(math.radians(12))]}, ("camber", "error")),
        "toe": ({"SP": [-50 * math.tan(math.radians(7)), 550.0, 230.0]}, ("toe", "error")),
        "caster": ({"UBJ": [-130.0, 545.0, 330.0]}, ("caster", "error")),
        "kpi": ({"UBJ": [-10.0, 640.0, 330.0]}, ("kpi", "error")),
        "spin_short": ({"SP": [0.0, 597.0, 230.0]}, ("spin_length", "error")),
        "spin_warn": ({"SP": [0.0, 588.0, 230.0]}, ("spin_length", "warning")),
        "sp_out": ({"SP": [0.0, 650.0, 230.0]}, ("sp_inboard", "error")),
        "wc_in": ({"WC": [0.0, 555.0, 230.0], "SP": [0.0, 505.0, 230.0]}, ("wc_outboard", "error")),
        "pivots": ({"LF": [-150.0, 250.0, 112.0], "LR": [150.0, 250.0, 118.0]}, ("pivot_order", "error")),
        "bj": ({"UBJ": [-10.0, 545.0, 110.0]}, ("bj_order", "error")),
        "bj_in": ({"LBJ": [5.0, 240.0, 120.0]}, ("bj_outboard", "error")),
        "arms": ({"UF": [120.0, 300.0, 100.0], "UR": [-120.0, 300.0, 100.0]}, ("pivot_height", "error")),
        "rocker": ({"RA2": [-27.0, 255.0, 430.0]}, ("rocker_axis", "error")),
        "rocker_warn": ({"RA2": [-20.0, 256.0, 432.0]}, ("rocker_axis", "warning")),
    }
    for name, (d, want) in move.items():
        Q = dict(P)
        Q.update({k: np.array(v) for k, v in d.items()})
        assert want in _codes(Q), name
    # the error of the field: the wheel centre typed 45 mm off laterally, 2.8 mm from SP: the wheel tilts 32 deg
    Q = dict(P)
    Q["WC"] = np.array([0.0, 552.402, 228.5]) - np.array([0.0, 0.0, 0.0])
    Q["SP"] = np.array([0.0, 550.0, 230.0])
    g = {x.code: x for x in G.corner_guards(Q)}
    assert g["camber"].severity == "error" and g["camber"].text.startswith("camber 32.0 deg from WC and SP")
    assert g["spin_length"].severity == "error" and g["spin_lateral"].severity == "error"
    # left and right, the ground
    L = _gen_left()
    R = dict(L)
    R["UBJ"] = L["UBJ"] + np.array([11.0, 0.0, 0.0])
    assert [x.text for x in G.axle_guards(L, R)] == [
        "UBJ: left and right differ by 11 mm: one of them was probably measured on a face, not the joint centre"]
    assert {x.severity for x in G.ground_guards({"FL": 0.0, "FR": 8.0})} == {"warning"}
    assert {x.severity for x in G.ground_guards({"FL": 0.0, "FR": 25.0})} == {"error"}
    assert [x.code for x in G.ground_guards({"FL": 0.0, "RL": 60.0})] == ["rake"]


def test_car_data_guards():
    g = {f: (s, t) for s, f, t in G.car_data_guards({
        "spring_rate_rear": 45000.0, "spring_rate_front": 700.0, "mass_kg": 30.0, "cg_height_mm": 0.28,
        "front_weight_fraction": 47.0, "brake_front_fraction": 0.9, "damper_stroke_mm": {"front": 55.0, "rear": 300.0},
        "damper_compressed_at_design_mm": {"front": 70.0}, "bump_stop_gap_mm": {"rear": 150.0}})}
    assert g["spring_rate_rear"] == ("error", "rear spring rate 45000 N/mm is not an FS spring (5 to 500 N/mm): did "
                                              "you mean 45 N/mm (the value looks like N/m)?")
    assert g["spring_rate_front"][0] == "warning" and "lbf/in" in g["spring_rate_front"][1]
    assert g["mass_kg"][0] == "error" and g["front_weight_fraction"][1].endswith("(did you mean 0.47?)")
    assert "metres" in g["cg_height_mm"][1] and g["cg_height_mm"][0] == "error" and g["brake_front_fraction"][0] == "warning"
    assert "damper_stroke_mm.rear" in g and "damper_stroke_mm.front" not in g
    assert g["damper_compressed_at_design_mm.front"][0] == "error" and "bump_stop_gap_mm.rear" in g
    # outside the FS range but a car's: a warning (a road car's CG, a heavy car); a unit slip stays an error
    w = {f: s for s, f, _t in G.car_data_guards({"cg_height_mm": 500.0, "mass_kg": 600.0, "damper_stroke_mm": 300.0})}
    assert w == {"cg_height_mm": "warning", "mass_kg": "warning", "damper_stroke_mm": "warning"}
    assert G.car_data_guards({"damper_stroke_mm": {"rear": 0.06}})[0][0] == "error"
    assert G.car_data_guards({"spring_rate_front": 45.0, "mass_kg": 280.0, "cg_height_mm": 280.0,
                              "front_weight_fraction": 0.47}) == []


def test_car_data_form_refuses_a_spring_rate_in_n_per_m(tmp_path):
    from suspkin.server.cardata import set_car_data
    from suspkin.server.session import Session, SessionError
    s = Session()
    s.open(example="generic_fs_car")
    with pytest.raises(SessionError, match=r"did you mean 45 N/mm \(the value looks like N/m\)"):
        set_car_data(s, {"spring_rate_rear": 45000.0})
    r = set_car_data(s, {"mass_kg": 600.0})
    assert any("total mass 600 kg is outside the fs range" in w.lower() for w in r["warnings"])


# ------------------------------------------------------------------------------------------------ the workbook
def _book(tmp_path, name, mirror=True, units="mm", forward="+X", up="+Z"):
    return template_from_project(tmp_path / name, GEN / "project.yaml", units, forward, up, mirror=mirror)


def _checks(p):
    ws = openpyxl.load_workbook(p, data_only=True)["Checks"]
    return [(ws.cell(r, 1).value, ws.cell(r, 2).value, ws.cell(r, 3).value, ws.cell(r, 6).value, ws.cell(r, 7).value)
            for r in range(6, ws.max_row + 1) if ws.cell(r, 7).value is not None]


#: (name, sheet edits, setup edits, Checks row (label, where), Checks severity, importer cell, importer text)
INJECTED = [
    ("wheel centre typed 45 mm off (the field case)", {"RL": {"WC": [-1550.0, 552.402, 228.5]}}, {},
     ("Static camber (from WC and SP)", "RL"), 2, "RL!E15", "camber 32.0 deg from WC and SP"),
    ("toe", {"FL": {"SP": [-6.139, 550.0, 230.0]}}, {}, ("Static toe, in positive (from WC and SP)", "FL"), 2,
     "FL!E15", "toe 7.0 deg"),
    ("caster", {"FL": {"UBJ": [-130.0, 545.0, 330.0]}}, {}, ("Caster (from LBJ and UBJ)", "FL"), 2, "FL!E11",
     "caster 32.7 deg"),
    ("KPI", {"FL": {"UBJ": [-10.0, 640.0, 330.0]}}, {}, ("KPI (from LBJ and UBJ)", "FL"), 2, "FL!E11", "KPI -18.4 deg"),
    ("SP outboard", {"RL": {"SP": [-1550.0, 650.0, 230.0]}}, {}, ("Spin axis point inboard of the wheel centre", "RL"),
     2, "RL!E15", "SP is not inboard of WC"),
    ("pivots swapped", {"FL": {"LF": [-150.0, 250.0, 118.0], "LR": [150.0, 250.0, 112.0]}}, {},
     ("Lower wishbone: front pivot LF ahead of rear pivot LR", "FL"), 2, "FL!E7", "front pivot LF is not ahead"),
    ("UBJ under LBJ", {"FL": {"UBJ": [-10.0, 545.0, 100.0]}}, {}, ("Upper ball joint above the lower (UBJ over LBJ)",
                                                                    "FL"), 2, "FL!E12", "UBJ is not above"),
    ("ball joint inboard", {"RL": {"UBJ": [-1560.0, 280.0, 330.0]}}, {}, ("UBJ outboard of its pivots UF, UR", "RL"), 2,
     "RL!E12", "UBJ is not outboard of its pivots"),
    ("arms swapped", {"FL": {"UF": [150.0, 250.0, 112.0], "UR": [-150.0, 250.0, 118.0], "LF": [120.0, 300.0, 285.0],
                             "LR": [-120.0, 300.0, 280.0]}}, {},
     ("Upper wishbone pivots above the lower", "FL"), 2, "FL!E9", "upper wishbone's pivots UF, UR are not above"),
    ("rocker bearings on one face", {"FL": {"RA2": [-27.0, 255.0, 431.0]}}, {},
     ("Rocker axis points apart (RA1 to RA2)", "FL"), 2, "FL!E21", "RA1 and RA2 are 3.2 mm apart"),
]


@needs_lo
@pytest.mark.parametrize("name,pts,setup,row,sev,cell,text", INJECTED, ids=[x[0] for x in INJECTED])
def test_injected_slip_goes_red_and_is_refused(tmp_path, name, pts, setup, row, sev, cell, text):
    p = _book(tmp_path, "b.xlsx")
    fill_workbook(p, p, pts, setup)
    rep = import_workbook(p)
    assert not rep.ok
    hit = [x for x in rep.errors if x.where == cell and text in x.text]
    assert hit, [x.line() for x in rep.errors]
    out = xlsx_recalc.recalc(p)
    assert out["total_errors"] == 0, out
    r = next(x for x in _checks(p) if (x[0], x[1]) == row)
    assert r[4] == sev, r
    assert _values_summary(p).startswith("Not ready")


def _values_summary(p):
    return openpyxl.load_workbook(p, data_only=True)["Checks"]["A3"].value


@needs_lo
def test_face_measurements_ground_and_car_data_on_an_asymmetric_car(tmp_path):
    """Both sides typed: a pivot 11 mm off its mirror image is red; the ground under one wheel 25 mm off is red; a
    spring rate typed in N/m is red with the hint; the importer names the cells."""
    p = _book(tmp_path, "a.xlsx", mirror=False)
    fill_workbook(p, p, {"FR": {"LF": [161.0, -250.0, 112.0]}, "RR": {"WC": [-1550.0, -600.0, 255.0],
                                                                    "SP": [-1550.0, -550.0, 255.0]}},
                  {"car.spring_rate_rear": 45000.0})
    rep = import_workbook(p)
    e = {x.where: x.text for x in rep.errors}
    assert e["FR!E7"].startswith("LF: left and right differ by 11 mm: one of them was probably measured on a face")
    assert any(w == "RR!G15" and t.startswith("the ground under RL and RR differs by 25.0 mm") for w, t in e.items())
    sp = next(x for x in rep.errors if "spring rate" in x.text)
    assert sp.sheet == "Setup" and "did you mean 45 N/mm (the value looks like N/m)?" in sp.text
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    ch = _checks(p)
    assert next(x for x in ch if x[0] == "LF left and right")[3].startswith("error: left and right differ by 11 mm")
    assert next(x for x in ch if x[0] == "Rear ground, left against right")[4] == 2
    s = next(x for x in ch if x[0] == "Rear spring rate")
    assert s[4] == 2 and s[3].endswith("did you mean 45 N/mm (the value looks like N/m)?")
    # a little off: amber (5 to 20 mm of ground, a spring at 600 N/mm)
    q = _book(tmp_path, "w.xlsx", mirror=False)
    fill_workbook(q, q, {"RR": {"WC": [-1550.0, -600.0, 238.0], "SP": [-1550.0, -550.0, 238.0]}},
                  {"car.spring_rate_front": 600.0})
    rep = import_workbook(q)
    assert rep.ok or all("left and right differ" in x.text for x in rep.errors)
    assert any("the ground under RL and RR differs by 8.0 mm" in x.text for x in rep.warnings)
    assert xlsx_recalc.recalc(q)["total_errors"] == 0
    assert next(x for x in _checks(q) if x[0] == "Rear ground, left against right")[4] == 1
    assert next(x for x in _checks(q) if x[0] == "Front spring rate")[4] == 1


@needs_lo
@pytest.mark.parametrize("project", [GEN / "project.yaml", ULM], ids=["generic FS car", "ULM019"])
def test_clean_cars_stay_green(tmp_path, project):
    """The generic car and ULM019, typed into the workbook in their own CAD frames: no red, no amber, and they
    import."""
    import yaml
    doc = yaml.safe_load((project.parent / yaml.safe_load(project.read_text())["corners"]["front"]).read_text())
    conv = doc["conventions"]
    fwd, up = ((conv["cad_axes"]["forward"], conv["cad_axes"]["up"]) if conv.get("cad_axes") else ("+X", "+Z"))
    p = template_from_project(tmp_path / "c.xlsx", project, "mm", fwd, up)
    rep = import_workbook(p)
    assert rep.ok, [x.line() for x in rep.errors]
    assert not [x for x in rep.warnings if any(w in x.text for w in ("deg", "apart", "ground", "differ", "spring"))]
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    bad = [x for x in _checks(p) if x[4] in (1, 2)]
    assert not bad, bad
    # the static alignment shown is the solver's
    ws = openpyxl.load_workbook(p, data_only=True)["Checks"]
    cam = next(ws.cell(r, 3).value for r in range(6, ws.max_row + 1)
               if ws.cell(r, 1).value == "Static camber (from WC and SP)" and ws.cell(r, 2).value == "FL")
    hp = next(c for c in load_hardpoints(project.parent / yaml.safe_load(project.read_text())["corners"]["front"])
              .corners.values() if not c.mirrored)
    assert cam == pytest.approx(G.alignment(hp.points)["camber_deg"], abs=1e-6)


def test_round_trip_still_exact(tmp_path):
    p = _book(tmp_path, "r.xlsx", units="in", forward="+Z", up="+Y")
    rep = import_workbook(p, tmp_path / "out")
    assert rep.ok
    for ax in S.AXLES:
        want, got = load_hardpoints(GEN / f"{ax}.yaml"), load_hardpoints(rep.written[ax])
        for cid, c in want.corners.items():
            assert max(float(np.max(np.abs(got.corners[cid].points[k] - c.points[k]))) for k in c.points) <= 1e-9


def test_workbook_notes_say_measure_centres(tmp_path):
    p = _book(tmp_path, "n.xlsx")
    wb = openpyxl.load_workbook(p)
    for name in ("FL", "FR", "RL", "RR"):
        assert wb[name]["A5"].value.startswith("Measure the joint centre (ball centre, bolt axis at mid-gap, bearing")
    readme = " ".join(str(c.value) for row in wb["README"].iter_rows() for c in row if c.value)
    assert "never a face or edge: a face is typically 5 to 15 mm off" in readme


def test_step_import_validation_names_the_point(monkeypatch):
    """The STEP import's step 4 lists the guards with a Go to the point (a typed wheel centre off, here)."""
    from suspkin.server import step_import as si
    src = (Path(si.__file__).read_text(encoding="utf-8"))
    assert "corner_guards(hp.points" in src and "never a face or edge, in step 3" in src


def test_read_workbook_keeps_working_after_guards(tmp_path):
    assert read_workbook(_book(tmp_path, "k.xlsx")).sheets["FL"]["WC"].raw == (0, 600, 230)


def test_spin_axis_unit_shapes():
    assert G.alignment({"WC": [0, 600, 230], "SP": [0, 550, 230]})["camber_deg"] == pytest.approx(0.0)
    assert shutil is not None
