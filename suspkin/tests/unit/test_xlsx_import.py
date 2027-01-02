"""ULM019 spreadsheet import (suspkin.io.xlsx_import): the Creo -> ISO 8855 conversion, the static alignment,
the import checks of s06/s12, provenance, and rejection of a changed or incomplete sheet."""
import copy
import dataclasses
import math
import os

import numpy as np
import pytest
import yaml

from suspkin.io.xlsx_import import (SheetPoint, dump_document, import_xlsx, read_suspension_sheet,
                                    sheet_to_documents, spin_axis_from_alignment)
from suspkin.model import build_corner, load_hardpoints, load_hardpoints_dict
from suspkin.model.frames import FRAMES, rotation_from_axes
from suspkin.model.hardpoints import link_pairs
from suspkin.outputs import camber, toe_left

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
XLSX = os.path.join(os.path.dirname(ROOT), "Team", "Hardpoints", "FS_Car_Suspension_Input.xlsx")
DATA = os.path.join(ROOT, "data")

pytestmark = pytest.mark.skipif(not os.path.exists(XLSX), reason="team workbook not in this checkout")


@pytest.fixture(scope="module")
def sheet():
    return read_suspension_sheet(XLSX)


@pytest.fixture(scope="module")
def report(sheet):
    return sheet_to_documents(sheet)


def _corner(doc):
    return next(iter(load_hardpoints_dict(copy.deepcopy(doc)).corners.values()))


def _axis(c):
    a = c.points["WC"] - c.points["SP"]
    return a / np.linalg.norm(a)


def test_rotation_from_axes_matches_creo_frame():
    R = rotation_from_axes("+Z", "+Y")
    assert np.array_equal(R, FRAMES["CREO_ULM019"])
    assert np.isclose(np.linalg.det(R), 1.0)
    # every right-handed choice is a proper rotation; parallel or bad codes are rejected
    for f in ("+X", "-X", "+Y", "-Y", "+Z", "-Z"):
        for u in ("+X", "-X", "+Y", "-Y", "+Z", "-Z"):
            if f[1] == u[1]:
                with pytest.raises(ValueError):
                    rotation_from_axes(f, u)
            else:
                assert np.isclose(np.linalg.det(rotation_from_axes(f, u)), 1.0)
    with pytest.raises(ValueError):
        rotation_from_axes("+W", "+Y")


def test_import_ok_and_writes_nothing_without_out_dir(report):
    assert report.ok, report.issues
    assert set(report.documents) == {"front", "rear"}
    assert not report.written


def test_wheel_centre_height_and_ground(report):
    f, r = _corner(report.documents["front"]), _corner(report.documents["rear"])
    assert f.points["WC"][2] == pytest.approx(235.2, abs=1e-9)      # 217.9 - (-17.3), F01 over F03
    assert r.points["WC"][2] == pytest.approx(235.15, abs=1e-9)     # 218.1 - (-17.05), R01 over R03
    # hand transform of one point: F06 (X 559.79, Y 102, Z 5.99) -> (x = Z, y = X, z = Y + 17.3)
    assert np.allclose(f.points["LBJ"], [5.99, 559.79, 119.3], atol=1e-12)
    # x = 0 is the CAD front axle line, so the rear wheel centre sits at x = -1551
    assert r.points["WC"][0] == pytest.approx(-1551.0)
    assert report.documents["front"]["vehicle"]["wheelbase_mm"]["value"] == pytest.approx(1549.8)


def test_disc_contact_point_on_the_ground(report):
    for ax in ("front", "rear"):
        c = _corner(report.documents[ax])
        m = build_corner(c)
        P = m.system.state(m.q0).pt("CP")
        assert abs(P[2]) < 1e-3, (ax, P)    # disc lowest point at z = 0 (sheet values rounded to 0.01 mm)
        cad = c.extra_points["CP_CAD"]                                 # the CAD tyre-bottom point
        assert np.linalg.norm(P - cad) < 0.05


def test_static_alignment_setup_mode(report):
    f, r = _corner(report.documents["front"]), _corner(report.documents["rear"])
    assert math.degrees(camber(_axis(f))) == pytest.approx(-1.87, abs=1e-9)
    assert math.degrees(toe_left(_axis(f))) == pytest.approx(-0.27, abs=1e-9)
    assert math.degrees(camber(_axis(r))) == pytest.approx(-1.60, abs=1e-9)
    assert math.degrees(toe_left(_axis(r))) == pytest.approx(+0.06, abs=1e-9)
    assert not f.warnings and not r.warnings                           # stated alignment == points


def test_static_alignment_from_cad_spin_axis(sheet, report):
    """F01/F02 and R01/R02 as typed: camber and rear toe match the Setup sheet within the resolution of the typed
    points (0.01 mm over 50 mm = 0.011 deg); the front CAD toe is -0.49 deg (the 0.22 deg CAD steer offset the
    Setup notes describe) and is flagged."""
    rep = sheet_to_documents(sheet, alignment="cad")
    assert rep.ok
    f, r = _corner(rep.documents["front"]), _corner(rep.documents["rear"])
    res = math.degrees(0.01 / 50.0) + 1e-4
    assert math.degrees(camber(_axis(f))) == pytest.approx(-1.87, abs=res)
    assert math.degrees(camber(_axis(r))) == pytest.approx(-1.60, abs=res)
    assert math.degrees(toe_left(_axis(r))) == pytest.approx(+0.06, abs=res)
    assert math.degrees(toe_left(_axis(f))) == pytest.approx(-0.493, abs=0.001)
    assert any("F02" in w and "-0.493" in w for w in rep.warnings)
    assert any("F02" in w for w in report.warnings)                   # also flagged in setup mode


def test_left_side_positive_y(report):
    for ax in ("front", "rear"):
        c = _corner(report.documents[ax])
        assert all(v[1] > 0 for v in c.points.values()), ax
        assert report.checks[ax]["left_positive_y"]
        assert c.side == "left" and not c.mirrored


def test_link_lengths_preserved_exactly(sheet, report):
    for ax in ("front", "rear"):
        c = _corner(report.documents[ax])
        prov = report.documents[ax]["corners"][0]["provenance"]["points"]
        for i, j, _ in link_pairs(c.topology):
            if "SP" in (i, j):
                continue                                               # SP rebuilt from the Setup alignment
            pi = np.array(sheet.points[prov[i]["sheet_id"]].xyz)
            pj = np.array(sheet.points[prov[j]["sheet_id"]].xyz)
            assert abs(np.linalg.norm(c.points[j] - c.points[i]) - np.linalg.norm(pj - pi)) <= 1e-9, (ax, i, j)
        assert report.checks[ax]["max_length_error_mm"] <= 1e-9
        # |WC - SP| keeps the CAD spacing |F02 - F01|
        sp = np.array(sheet.points[prov["SP"]["sheet_id"]].xyz)
        wc = np.array(sheet.points[prov["WC"]["sheet_id"]].xyz)
        assert np.linalg.norm(c.points["SP"] - c.points["WC"]) == pytest.approx(np.linalg.norm(sp - wc), abs=1e-9)


def test_topology_symmetry_and_no_arb(report):
    fdoc, rdoc = report.documents["front"], report.documents["rear"]
    f, r = _corner(fdoc), _corner(rdoc)
    assert f.topology.steering == "rack" and np.allclose(f.topology.rack_axis, [0, 1, 0])
    assert r.topology.steering == "fixed_toe_link"                      # R10/R11 toe link
    for c in (f, r):
        assert c.topology.rod.kind == "pushrod" and c.topology.rod.attach == "upper_wishbone"
        assert c.topology.damper_on == "rocker"
        assert not any(k.startswith("ARB") for k in c.extra_points)  # blank ARB rows: no ARB
    hf = load_hardpoints_dict(copy.deepcopy(fdoc))
    assert set(hf.corners) == {"FL", "FR"}                               # Setup: symmetric = Yes
    assert set(load_hardpoints_dict(copy.deepcopy(rdoc)).corners) == {"RL", "RR"}
    assert report.checks["front"]["model_input_checks"] == ["OK"]


def test_source_column_recorded(report):
    prov = report.documents["rear"]["corners"][0]["provenance"]["points"]
    assert prov["LF"] == {"sheet_id": "R04", "group": "Lower wishbone", "point": "Front inboard pickup",
                          "source": "CAD", "note": "ULM019SUSP.stp; bracket on frame joint 60"}
    assert prov["GROUND"]["source"] == "Estimate"
    assert any("R01" in w and "estimate" in w for w in report.warnings)  # Source CAD, note says estimate
    veh = report.documents["front"]["vehicle"]
    assert veh["c_factor_mm_per_rev"]["value"] == 82.0 and veh["c_factor_mm_per_rev"]["source"] == "Estimate"
    assert veh["cg_height_mm"]["value"] == 250.0
    assert report.documents["rear"]["vehicle"]["loaded_radius_stated_mm"]["value"] == 223.4


def _with_point(sheet, pid, **changes):
    s = dataclasses.replace(sheet, points=dict(sheet.points))
    s.points[pid] = dataclasses.replace(s.points[pid], **changes)
    return s


def test_rejects_changed_layout_missing_point_and_partial_arb(sheet):
    rep = sheet_to_documents(_with_point(sheet, "F06", point="Something else"))
    assert not rep.ok and any("F06" in i.message and "layout" in i.message for i in rep.issues)
    rep = sheet_to_documents(_with_point(sheet, "R09", xyz=None))
    assert not rep.ok and any("R09" in i.message for i in rep.issues)
    rep = sheet_to_documents(_with_point(sheet, "F19", xyz=(1.0, 2.0, 3.0)))
    assert not rep.ok and any("anti-roll bar" in i.message for i in rep.issues)


def test_full_arb_is_kept_as_extra_points(sheet):
    s = sheet
    for k, pid in enumerate(("F19", "F20", "F21", "F22")):
        s = _with_point(s, pid, xyz=(100.0 + k, 500.0, -30.0 - 10 * k))
    rep = sheet_to_documents(s)
    assert rep.ok
    c = _corner(rep.documents["front"])
    assert {"ARB_DROPLINK_ROCKER", "ARB_MOUNT"} <= set(c.extra_points)
    assert any("not modelled" in w for w in rep.warnings)


def test_rejects_unknown_units_and_axes(sheet):
    def with_setup(prefix, value):
        s = dataclasses.replace(sheet, setup=list(sheet.setup))
        i = next(k for k, it in enumerate(s.setup) if it.item.startswith(prefix))
        s.setup[i] = dataclasses.replace(s.setup[i], value=value)
        return s
    assert not sheet_to_documents(with_setup("Units of the coordinates", "furlong")).ok
    assert not sheet_to_documents(with_setup("CAD axis pointing UP", "+Z")).ok   # parallel to forward
    assert not sheet_to_documents(with_setup("Side you measured", "Right")).ok


def test_other_cad_axes_give_the_same_car(sheet, report):
    """The same car typed in a CAD frame with -X forward and +Z up imports to the same reference points."""
    R_old = rotation_from_axes("+Z", "+Y")
    R_new = rotation_from_axes("-X", "+Z")
    M = R_new.T @ R_old                                              # old source coords -> new source coords
    pts = {k: dataclasses.replace(v, xyz=None if v.xyz is None else tuple(M @ np.array(v.xyz)))
           for k, v in sheet.points.items()}
    s = dataclasses.replace(sheet, points=pts, setup=list(sheet.setup))
    for prefix, val in (("CAD axis pointing FORWARD", "-X"), ("CAD axis pointing UP", "+Z")):
        i = next(k for k, it in enumerate(s.setup) if it.item.startswith(prefix))
        s.setup[i] = dataclasses.replace(s.setup[i], value=val)
    rep = sheet_to_documents(s)
    assert rep.ok, rep.issues
    for ax in ("front", "rear"):
        a, b = _corner(rep.documents[ax]), _corner(report.documents[ax])
        for k in a.points:
            assert np.allclose(a.points[k], b.points[k], atol=1e-9), (ax, k)


def test_committed_yaml_files_are_current(report):
    """data/ulm019_*.yaml must equal a fresh import (regenerate with `python -m suspkin import-xlsx`)."""
    for ax in ("front", "rear"):
        path = os.path.join(DATA, f"ulm019_{ax}.yaml")
        with open(path, encoding="utf-8") as fh:
            assert fh.read() == dump_document(report.documents[ax]), f"{path} is stale"
        hf = load_hardpoints(path)
        assert hf.vehicle_value("wheelbase_mm") == pytest.approx(1549.8)


def test_import_xlsx_writes_files(tmp_path):
    rep = import_xlsx(XLSX, tmp_path, stem="car")
    assert rep.ok and set(rep.written) == {"front", "rear"}
    doc = yaml.safe_load(open(rep.written["rear"], encoding="utf-8").read())
    assert doc["corners"][0]["topology"]["steering"]["type"] == "fixed_toe_link"


def test_spin_axis_from_alignment_round_trip():
    rng = np.random.default_rng(3)
    for _ in range(50):
        g, t = rng.uniform(-30, 30, 2)
        a = spin_axis_from_alignment(g, t)
        assert math.degrees(camber(a)) == pytest.approx(g, abs=1e-10)
        assert math.degrees(toe_left(a)) == pytest.approx(t, abs=1e-10)


def test_sheet_point_dataclass_frozen():
    p = SheetPoint("F01", "c", "g", "p", (1.0, 2.0, 3.0), "CAD", "")
    with pytest.raises(dataclasses.FrozenInstanceError):
        p.id = "x"
