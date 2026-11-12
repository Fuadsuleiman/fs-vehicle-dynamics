"""Project Chrono::Vehicle templates (BSD-3) in suspkin: geometric consistency now, cross-tool curves when the
reference CSVs exist.

Status: the Chrono reference curves are PENDING. ``pip install pychrono`` gives an unrelated timing library, the real
bindings are conda-only and could not be installed in the build environment (validation/chrono/SOURCE.md). What runs
here is verification of the conversion and of suspkin on Chrono's geometry: every rigid link length of the Chrono
JSON is kept at design and over travel, the design pose assembles with zero residual, Grübler equals the numerical
mobility, and the solid axle's locator set is diagnosed (5 constraints, mobility 1).
"""
from __future__ import annotations

import os
import sys

# suspkin/ on the path for the adapters in suspkin/validation/ (no conftest here: tests/unit import names from the
# top-level tests/conftest.py, and a second conftest module would shadow it)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import copy
import csv
import importlib
import math
import os

import numpy as np
import pytest

from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs.pose import solve_pose
from suspkin.topology import corner_mobility
from suspkin.topology.axle import AxleError, axle_from_dict, axle_sweep, build_axle, solve_axle
from validation import chrono as C

CORNERS = ["DoubleWishbone", "MacPhersonStrut", "MultiLink", "SemiTrailingArm"]
#: expected mobility with the rack as a driver (Chrono: wheel travel + steering; semi-trailing arm: travel only)
MOBILITY = {"DoubleWishbone": 2, "MacPhersonStrut": 2, "MultiLink": 2, "SemiTrailingArm": 1}
TRAVEL = np.arange(-60.0, 61.0, 10.0)


def _model(template):
    doc = C.load_case(template)
    hf = load_hardpoints_dict(copy.deepcopy(doc))
    return doc, build_corner(next(iter(hf.corners.values())))


def _pairs(key):
    a, b = key.split("-")
    return a, b


# ------------------------------------------------------------------------------------------------ reader

def test_reader_strips_comments_and_trailing_commas_but_not_inside_strings():
    text = '{\n "a": "x//y", // comment\n "b": [1, 2,],\n "c": {"d": 3,},\n}'
    import json
    assert json.loads(C.strip_json_comments(text)) == {"a": "x//y", "b": [1, 2], "c": {"d": 3}}


def test_every_copied_chrono_file_parses_and_names_its_template():
    for t, (susp, veh, ax, _) in C.CASES.items():
        d = C.read_json(C.DATA / "suspension" / susp)
        assert d["Template"] == t
        loc = C.suspension_location(C.read_json(C.DATA / "vehicle" / veh), susp, ax)
        assert loc.shape == (3,)


def test_non_zero_static_angles_are_rejected_not_guessed():
    d = C.read_json(C.DATA / "suspension" / "DoubleWishbone.json")
    d["Toe Angle (deg)"] = 0.5
    with pytest.raises(ValueError, match="not supported"):
        C.double_wishbone_doc(d)


# ------------------------------------------------------------------------------------------------ corners

@pytest.mark.parametrize("template", CORNERS)
def test_design_link_lengths_equal_the_chrono_json(template):
    """Every rigid distance of the Chrono template (computed from the JSON alone) equals the suspkin design
    distance between the mapped points to 1e-9 mm: the frame, unit and name map lose nothing."""
    doc, m = _model(template)
    raw = C.read_json(C.DATA / "suspension" / C.CASES[template][0])
    X = m.system.state(m.q0)
    for key, L in C.chrono_link_lengths(raw).items():
        a, b = _pairs(key)
        assert abs(float(np.linalg.norm(X.pt(a) - X.pt(b))) - L) < 1e-9, key


@pytest.mark.parametrize("template", CORNERS)
def test_design_pose_assembles_with_zero_residual_and_grubler_equals_rank(template):
    doc, m = _model(template)
    assert m.system.checksum(m.q0, m.p0) < 1e-9
    rep = corner_mobility(m)
    assert rep.grubler.mobility == rep.numerical_mobility == m.mobility == MOBILITY[template]
    assert rep.redundant == () and rep.ok
    assert m.input_checks() == []


@pytest.mark.parametrize("template", CORNERS)
def test_link_lengths_are_kept_over_plus_minus_60_mm_travel(template):
    """s12 residual check in Chrono's own terms: over +-60 mm of wheel travel (rack centred) every Chrono rigid
    distance stays at its design value to 1e-7 mm."""
    doc, m = _model(template)
    raw = C.read_json(C.DATA / "suspension" / C.CASES[template][0])
    L0 = C.chrono_link_lengths(raw)
    q = None
    for z in TRAVEL:
        kw = {"rack_travel": 0.0} if "rack_travel" in m.drivers else {}
        p = solve_pose(m, q, wheel_centre_z=float(z), **kw) if q is not None else solve_pose(m, wheel_centre_z=float(z), **kw)
        assert p.ok, (template, z, p.status)
        q = p.q
        X = m.system.state(p.q)
        assert abs(X.pt("WC")[2] - (m.system.state(m.q0).pt("WC")[2] + z)) < 1e-9
        for key, L in L0.items():
            a, b = _pairs(key)
            assert abs(float(np.linalg.norm(X.pt(a) - X.pt(b))) - L) < 1e-7, (template, z, key)


@pytest.mark.parametrize("template", CORNERS)
def test_comparison_post_processing_equals_suspkin_wheel_outputs(template):
    """The camber/toe post-processing applied to both tools (``spindle_angles``) equals suspkin's s02 wheel
    outputs, so a future Chrono-vs-suspkin difference cannot come from the comparison script."""
    doc, m = _model(template)
    cur = C.suspkin_curve(doc, [-40.0, 0.0, 40.0])
    for i, z in enumerate((-40.0, 0.0, 40.0)):
        w = solve_pose(m, wheel_centre_z=z, **({"rack_travel": 0.0} if "rack_travel" in m.drivers else {})).wheel()
        assert abs(cur["camber_deg"][i] - w.camber_deg) < 1e-12 and abs(cur["toe_deg"][i] - w.toe_deg) < 1e-12


def test_quaternion_y_axis_matches_a_known_rotation():
    """Chrono's quaternion (e0 = w) to the spindle y axis: a 10 deg rotation about z turns y to (-sin, cos, 0)."""
    th = math.radians(10.0)
    q = (math.cos(th / 2), 0.0, 0.0, math.sin(th / 2))
    np.testing.assert_allclose(C.quaternion_y_axis(*q), [-math.sin(th), math.cos(th), 0.0], atol=1e-15)
    cam, toe = C.spindle_angles(C.quaternion_y_axis(*q))
    assert abs(toe - (-10.0)) < 1e-12 and abs(cam) < 1e-12    # left wheel yawed left = toe-out (s02)


def test_suspkin_reference_curves_of_the_chrono_templates_are_smooth_and_complete():
    """The suspkin side of the pending comparison: every template solves at every travel point, and its camber is
    monotone in travel (the generic templates all gain negative camber in bump)."""
    for t in CORNERS:
        cur = C.suspkin_curve(C.load_case(t), TRAVEL)
        assert np.all(np.isfinite(cur["camber_deg"])), t
        assert np.all(np.diff(cur["camber_deg"]) < 0), t


# ------------------------------------------------------------------------------------------------ solid axle

def test_chrono_solid_axle_full_locator_set_is_rejected_with_the_count():
    """Chrono's SolidAxle: two lower + two upper links + track bar, each one distance constraint (universal at the
    chassis, spherical at the axle) = 5 on the rigid axle. suspkin's solid axle needs 4 (heave and roll) and says
    to remove 1."""
    with pytest.raises(AxleError, match="remove 1"):
        axle_from_dict(C.load_case("SolidAxle", include_trackbar=True))


def test_chrono_solid_axle_locators_have_rank_5_by_an_independent_screw_count():
    """Without suspkin: the 5 x 6 screw Jacobian of the locators at design has full rank 5, so the rigid-joint axle
    has one freedom (it heaves but cannot roll without compliance); smallest singular value well clear of 0."""
    rank, s = C.rigid_axle_locator_rank(C.read_json(C.DATA / "suspension" / "SolidAxle.json"))
    assert rank == 5
    assert s[-1] / s[0] > 5e-3


def test_chrono_solid_axle_four_links_alone_are_a_valid_two_freedom_axle():
    """The four links without the track bar: suspkin's numerical mobility 2 = Grübler, design assembles with zero
    residual, link lengths equal the JSON's, heave +-60 mm x roll +-2 deg solves."""
    ah = axle_from_dict(C.load_case("SolidAxle", include_trackbar=False))
    m = build_axle(ah)
    rep = m.mobility_report()
    assert m.mobility == 2 and rep.ok
    assert m.system.checksum(m.q0, m.params(**m.travel())) < 1e-9
    raw = C.read_json(C.DATA / "suspension" / "SolidAxle.json")
    L = C.chrono_link_lengths(raw)
    P = ah.points
    assert abs(np.linalg.norm(P["LLC_L"] - P["LLA_L"]) - L["LLC_L-LLA_L"]) < 1e-9
    assert abs(np.linalg.norm(P["ULC_R"] - P["ULA_R"]) - L["ULC_L-ULA_L"]) < 1e-9
    tab = axle_sweep(m, heave=(-60.0, 60.0, 30.0), roll=(-2.0, 2.0, 2.0))
    assert tab.ok and len(tab) == 15
    p = solve_axle(m, heave_mm=40.0, roll_deg=1.5)
    assert p.ok


# ------------------------------------------------------------------------------------------------ cross-tool curves

def _reference(template):
    path = C.DATA.parent / f"{template}_heave.csv"
    if not path.exists():
        pytest.skip(f"PENDING: no Chrono reference curve {path.name} (PyChrono not available when built; "
                    "scripts/validation_chrono_reference.py generates it)")
    with open(path, encoding="utf-8") as fh:
        rows = list(csv.DictReader(line for line in fh if not line.startswith("#")))
    return {k: np.array([float(r[k]) for r in rows]) for k in C.CURVE_COLUMNS}


@pytest.mark.parametrize("template", CORNERS)
def test_suspkin_equals_chrono_reference_curves(template):
    """Cross-tool verification (O&R: code comparison): camber and toe within 1e-3 deg, spindle position within
    1e-2 mm over the stored travel and rack points (the public-data notes' tolerances)."""
    ref = _reference(template)
    doc = C.load_case(template)
    for rack in np.unique(ref["rack_mm"]):
        sel = ref["rack_mm"] == rack
        z0 = ref["travel_mm"][sel]
        cur = C.suspkin_curve(doc, z0, rack_mm=float(rack))
        for k, tol in (("camber_deg", 1e-3), ("toe_deg", 1e-3), ("wc_x_mm", 1e-2), ("wc_y_mm", 1e-2),
                       ("wc_z_mm", 1e-2)):
            np.testing.assert_allclose(cur[k], ref[k][sel], atol=tol, err_msg=f"{template} rack {rack} {k}")


def test_reference_script_refuses_the_impostor_pychrono(monkeypatch):
    """scripts/validation_chrono_reference.py only runs on Project Chrono's bindings: the PyPI 'pychrono' timing
    library (metadata 'managing delays', author striatp) is refused, and so is a missing package."""
    import sys
    sys.path.insert(0, os.path.join(C.DATA.parents[2], "scripts"))
    ref = importlib.import_module("validation_chrono_reference")
    from importlib import metadata

    class Fake(dict):
        pass
    monkeypatch.setattr(metadata, "metadata", lambda name: Fake({"Summary": "A package for managing delays",
                                                                  "Version": "1.1.0",
                                                                  "Project-URL": "https://github.com/striatp/Pychrono"}))
    ok, why = ref.real_pychrono()
    assert not ok and "unrelated" in why

    def missing(name):
        raise metadata.PackageNotFoundError(name)
    monkeypatch.setattr(metadata, "metadata", missing)
    ok, why = ref.real_pychrono()
    assert not ok and "not installed" in why
