"""Plausibility guards (suspkin.model.guards) against the human errors of typed or picked hardpoints: the static
alignment (the conventions of outputs.wheel), the wheel axis, the order of the points, the ground under each corner,
left against right, the car data. Each injected error goes red on the workbook's Checks sheet after recalculation
(LibreOffice, no formula error), the importer refuses it naming the cell, and the generic car and ULM019 stay clean.
Synthetic and example cars only."""
from __future__ import annotations

import math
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
    """The guards' camber, toe, caster and KPI are the solver's design values (outputs.wheel), on a left corner and
    an independent right corner (not its mirror image), each tilted several ways."""
    import copy

    import yaml

    from suspkin.model import build_corner
    from suspkin.model.hardpoints import load_hardpoints_dict
    from suspkin.outputs import wheel_outputs
    base = yaml.safe_load((GEN / "front.yaml").read_text(encoding="utf-8"))
    left = base["corners"][0]
    left.pop("symmetric_partner", None)
    right = copy.deepcopy(left)
    right.update(id="FR", side="right")
    right["points"] = {k: [v[0], -v[1], v[2]] for k, v in left["points"].items()}
    tilts = [({"SP": [7.0, 550.0, 228.0], "UBJ": [-25.0, 535.0, 330.0]},       # toe in, camber, caster, KPI
              {"SP": [-4.0, -550.0, 233.0], "UBJ": [-12.0, -548.0, 330.0]}),     # the right side tilted otherwise
             ({"SP": [-3.0, 550.0, 233.0], "UBJ": [5.0, 552.0, 330.0]},
              {"SP": [6.0, -551.0, 226.0], "UBJ": [-30.0, -530.0, 330.0]}),
             ({"SP": [0.5, 550.0, 230.4]}, {"SP": [-0.5, -550.0, 229.6], "LBJ": [6.0, -570.0, 120.0]})]
    for i, (dl, dr) in enumerate(tilts):
        doc = copy.deepcopy(base)
        doc["corners"] = [copy.deepcopy(left), copy.deepcopy(right)]
        doc["corners"][0]["points"].update(dl)
        doc["corners"][1]["points"].update(dr)
        hf = load_hardpoints_dict(doc)
        seen = set()
        for cid in ("FL", "FR"):
            c = hf.corners[cid]
            m = build_corner(c)
            out = wheel_outputs(m, m.q0)
            al = G.alignment(c.points)
            for k in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg"):
                assert al[k] == pytest.approx(getattr(out, k), abs=1e-9), (i, cid, k)
            seen.add(tuple(round(al[k], 6) for k in sorted(al)))
        assert len(seen) == 2, i                          # the two sides really differ


def test_clean_cars_have_no_guard():
    for ax in S.AXLES:
        for f in (GEN / f"{ax}.yaml", ROOT / "data" / f"ulm019_{ax}.yaml"):
            hf = load_hardpoints(f)
            for c in hf.corners.values():
                assert G.corner_guards(c.points, **G.topology_args(c.topology)) == [], f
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
        "arms_level": ({"UF": [120.0, 300.0, 118.0], "UR": [-120.0, 300.0, 115.0]}, ("pivot_height", "warning")),
        "tro_in": ({"TRO": [-60.0, 230.0, 150.0]}, ("tro_outboard", "error")),
        "tro_inch": ({"TRO": [-2.4, 22.0, 5.9]}, ("envelope", "error")),
        "tro_z_sign": ({"TRO": [-60.0, 560.0, -150.0]}, ("envelope", "error")),
        "rocker": ({"RA2": [-27.0, 255.0, 430.0]}, ("rocker_axis", "error")),
        "rocker_warn": ({"RA2": [-20.0, 256.0, 432.0]}, ("rocker_axis", "warning")),
    }
    for name, (d, want) in move.items():
        Q = dict(P)
        Q.update({k: np.array(v) for k, v in d.items()})
        assert want in _codes(Q), name
    # an unsteered axle (fixed toe link): caster and KPI outside the usual range are a check, absurd ones an error
    R = _gen_left("rear")
    for ubj, want in (([-1520.0, 545.0, 330.0], "warning"),        # about -9 deg: a real rear can have it
                      ([-1400.0, 545.0, 330.0], "error")):         # about -35 deg: not a car's
        Q = dict(R)
        Q["UBJ"] = np.array(ubj)
        got = {x for x in _codes(Q, steering="fixed_toe_link") if x[0] == "caster"}
        assert got == {("caster", want)}, (G.alignment(Q)["caster_deg"], got)
        assert ("caster", "error") in _codes(Q, steering="rack")
    # PO in the upright's envelope only when it is on the upright or a wishbone
    Q = dict(P)
    Q["PO"] = np.array([0.0, 525.0, 600.0])
    assert ("envelope", "error") in _codes(Q, rod_attach="lower_wishbone")
    assert ("envelope", "error") not in _codes(Q)
    # bump steer at design
    assert G.bump_steer_guard(5.0) is None and G.bump_steer_guard(-25.0).severity == "warning"
    assert G.bump_steer_guard(89.0).severity == "error" and G.bump_steer_guard(None) is None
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
    assert [(x.severity, x.text) for x in G.axle_guards(L, R)] == [
        ("warning", "UBJ: left and right differ by 11 mm: one of them was probably measured on a face, not the joint "
                    "centre (or the car is asymmetric by design)")]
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
     ("Upper wishbone pivots above the lower", "FL"), 2, "FL!E9", "upper wishbone's pivots UF, UR are 168 mm below"),
    ("tie rod outer typed in inches", {"FL": {"TRO": [-2.362, 22.047, 5.906]}}, {},
     ("TRO within 350 mm of the wheel centre", "FL"), 2, "FL!E13", "TRO is 620 mm from WC"),
    ("toe link outer with the Z sign slipped", {"RL": {"TRO": [-1620.0, 560.0, -150.0]}}, {},
     ("TRO within 350 mm of the wheel centre", "RL"), 2, "RL!E13", "TRO is 388 mm from WC"),
    ("tie rod inner on the wrong side", {"FL": {"TRI": [-65.0, -240.0, 150.0]}}, {},
     ("Points on the corner's own side", "FL"), 2, "FL!F14", "TRI is on the other side of the centreline"),
    ("tie rod ends swapped", {"FL": {"TRO": [-65.0, 240.0, 150.0], "TRI": [-60.0, 560.0, 150.0]}}, {},
     ("Tie rod or toe link: TRO outboard of TRI", "FL"), 2, "FL!E13", "TRO is not outboard of TRI"),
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
    """Both sides typed: a pivot 11 mm off its mirror image is amber (measured on a face? or asymmetric by design);
    the ground under one wheel 25 mm off is red; a spring rate typed in N/m is red with the hint; the importer
    names the cells."""
    p = _book(tmp_path, "a.xlsx", mirror=False)
    fill_workbook(p, p, {"FR": {"LF": [161.0, -250.0, 112.0]}, "RR": {"WC": [-1550.0, -600.0, 255.0],
                                                                    "SP": [-1550.0, -550.0, 255.0]}},
                  {"car.spring_rate_rear": 45000.0})
    rep = import_workbook(p)
    e = {x.where: x.text for x in rep.errors}
    w = {x.where: x.text for x in rep.warnings}
    assert "FR!E7" not in e
    assert w["FR!E7"].startswith("LF: left and right differ by 11 mm: one of them was probably measured on a face")
    assert any(w == "RR!G15" and t.startswith("the ground under RL and RR differs by 25.0 mm") for w, t in e.items())
    sp = next(x for x in rep.errors if "spring rate" in x.text)
    assert sp.sheet == "Setup" and "did you mean 45 N/mm (the value looks like N/m)?" in sp.text
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    ch = _checks(p)
    lf = next(x for x in ch if x[0] == "LF left and right")
    assert lf[3].startswith("check: left and right differ by 11 mm") and lf[4] == 1
    assert next(x for x in ch if x[0] == "Rear ground, left against right")[4] == 2
    s = next(x for x in ch if x[0] == "Rear spring rate")
    assert s[4] == 2 and s[3].endswith("did you mean 45 N/mm (the value looks like N/m)?")
    # a little off: amber (5 to 20 mm of ground, a spring at 600 N/mm)
    q = _book(tmp_path, "w.xlsx", mirror=False)
    fill_workbook(q, q, {"RR": {"WC": [-1550.0, -600.0, 238.0], "SP": [-1550.0, -550.0, 238.0]}},
                  {"car.spring_rate_front": 600.0})
    rep = import_workbook(q)
    assert rep.ok, [x.line() for x in rep.errors]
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


def test_step_import_guards_every_corner_picked(tmp_path):
    """The STEP import's step 4 runs the guards on every corner that is not mirrored: a right corner picked on its
    own with the wheel centre typed off is named (with its point to go to), and its left is clean; bump steer too."""
    import copy

    import yaml

    from suspkin.model.hardpoints import load_hardpoints_dict
    from suspkin.server.step_import import guard_findings
    doc = yaml.safe_load((GEN / "rear.yaml").read_text(encoding="utf-8"))
    left = doc["corners"][0]
    left.pop("symmetric_partner", None)
    right = copy.deepcopy(left)
    right.update(id="RR", side="right")
    right["points"] = {k: [v[0], -v[1], v[2]] for k, v in left["points"].items()}
    right["points"]["WC"] = [-1550.0, -552.402, 228.5]
    doc["corners"] = [left, right]
    out = guard_findings(load_hardpoints_dict(doc))
    assert out and {c for _s, c, _t, _k in out} == {"RR"}
    sev, cid, text, key = out[0]
    assert (sev, cid, key) == ("error", "RR", "WC") and text.startswith("RR: camber 32.0 deg from WC and SP")
    # a mirrored right is its left: said once
    d2 = yaml.safe_load((GEN / "rear.yaml").read_text(encoding="utf-8"))
    d2["corners"][0]["points"]["TRI"] = [-1625.0, 300.0, 174.72]
    got = guard_findings(load_hardpoints_dict(d2))
    assert [(s_, c, k) for s_, c, _t, k in got] == [("error", "RL", "TRO")] and "bump steer 89 deg/m" in got[0][2]


def test_read_workbook_keeps_working_after_guards(tmp_path):
    assert read_workbook(_book(tmp_path, "k.xlsx")).sheets["FL"]["WC"].raw == (0, 600, 230)


def test_spin_axis_unit_shapes():
    assert G.alignment({"WC": [0, 600, 230], "SP": [0, 550, 230]})["camber_deg"] == pytest.approx(0.0)


# ------------------------------------------------------------------------------------------------ every bundled car
def _bundled_hardpoint_files():
    import yaml
    out = []
    for f in sorted((ROOT / "data").rglob("*.yaml")):
        try:
            d = yaml.safe_load(f.read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001 - not a YAML document of ours
            continue
        if isinstance(d, dict) and d.get("schema") == "suspkin.hardpoints/1":
            out.append(f)
    return out


def test_every_bundled_car_is_clean_of_reds():
    """Every bundled example and reference hardpoint file: no guard error (warnings may stand: theory references
    are not FS cars), no bump steer over the limit, and the simulation's geometry check passes."""
    from suspkin.dynamics import precheck as PC
    files = _bundled_hardpoint_files()
    assert len(files) >= 15
    for f in files:
        hf = load_hardpoints(f)
        for cid, c in G.distinct_corners(hf.corners):
            errs = [g.text for g in G.corner_guards(c.points, **G.topology_args(c.topology)) if g.severity == "error"]
            assert not errs, (f.name, cid, errs)
            bs = G.bump_steer_guard(G.design_bump_steer(hf, cid))
            assert bs is None or bs.severity == "warning", (f.name, cid, bs)
        cs = list(hf.corners.values())
        if len(cs) == 2:
            assert not [g for g in G.axle_guards(cs[0].points, cs[1].points) if g.severity == "error"], f.name
        assert PC.corner_issues(hf.corners) == [], f.name


#: bundled front and rear files typed into a workbook (as the review's sweep): (front, rear, right side mirrored)
PAIRS = [("reference/blundell_appA_front.yaml", "reference/blundell_appA_rear.yaml", False),
         ("examples/double_wishbone_pullrod.yaml", "examples/double_wishbone_direct_acting.yaml", True),
         ("examples/macpherson_blundell_2_3_2.yaml", "examples/multilink_four_link.yaml", True),
         ("reference/simscape_dwishbone_template.yaml", "examples/semi_trailing_arm_dixon.yaml", True),
         ("reference/gerrard_matched_corner.yaml", "examples/trailing_arm_dixon.yaml", True),
         ("reference/illustrative_pushrod_corner.yaml", "examples/multilink_knapczyk_five_rod.yaml", True),
         ("ulm019_front.yaml", "ulm019_rear.yaml", False)]


@needs_lo
@pytest.mark.parametrize("front,rear,mirror", PAIRS, ids=[p[0].split("/")[-1].removesuffix(".yaml") for p in PAIRS])
def test_bundled_cars_import_from_the_workbook_without_red(tmp_path, front, rear, mirror):
    """The same files typed into the workbook: they import (no error), and the Checks sheet has no red after a
    recalculation without formula errors."""
    import yaml
    (tmp_path / "p.yaml").write_text(yaml.safe_dump({
        "schema": "suspkin.project/1", "schema_version": 1, "name": "bundled",
        "corners": {"front": str(ROOT / "data" / front), "rear": str(ROOT / "data" / rear)}}), encoding="utf-8")
    p = template_from_project(tmp_path / "w.xlsx", tmp_path / "p.yaml", "mm", "+X", "+Z", mirror=mirror)
    rep = import_workbook(p)
    assert rep.ok, [x.line() for x in rep.errors]
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    red = [x for x in _checks(p) if x[4] == 2]
    assert not red, red


@needs_lo
def test_macpherson_wheel_centre_row_matches_the_importer(tmp_path):
    """A MacPherson axle: the sheet writes the wheel-centre-outboard row (LBJ and TRO), as the importer checks it."""
    import yaml
    (tmp_path / "p.yaml").write_text(yaml.safe_dump({
        "schema": "suspkin.project/1", "schema_version": 1, "name": "mac",
        "corners": {"front": str(ROOT / "data/examples/macpherson_blundell_2_3_2.yaml"),
                    "rear": str(ROOT / "data/examples/multilink_four_link.yaml")}}), encoding="utf-8")
    p = template_from_project(tmp_path / "m.xlsx", tmp_path / "p.yaml", "mm", "+X", "+Z")
    wb = openpyxl.load_workbook(p)
    row = next(r for r in range(6, wb["Checks"].max_row + 1)
               if wb["Checks"].cell(r, 1).value == "Wheel centre outboard of LBJ, TRO" and wb["Checks"].cell(r, 2).value == "FL")
    assert row
    ws = wb["FL"]
    r = next(r for r in range(7, ws.max_row + 1) if ws.cell(r, 2).value == "WC")
    sp = next(r for r in range(7, ws.max_row + 1) if ws.cell(r, 2).value == "SP")
    lbj_y = next(ws.cell(r, 6).value for r in range(7, ws.max_row + 1) if ws.cell(r, 2).value == "LBJ")
    wc = [ws.cell(r, c).value for c in (5, 6, 7)]
    spv = [ws.cell(sp, c).value for c in (5, 6, 7)]
    shift = wc[1] - lbj_y + 5.0                         # the wheel centre 5 mm inboard of the ball joint
    fill_workbook(p, p, {"FL": {"WC": [wc[0], wc[1] - shift, wc[2]], "SP": [spv[0], spv[1] - shift, spv[2]]}})
    rep = import_workbook(p)
    assert any("WC is not outboard of LBJ" in x.text for x in rep.errors), [x.line() for x in rep.errors]
    assert xlsx_recalc.recalc(p)["total_errors"] == 0
    got = next(x for x in _checks(p) if (x[0], x[1]) == ("Wheel centre outboard of LBJ, TRO", "FL"))
    assert got[4] == 2, got
