"""Hardpoint file format and loader validation (docs/hardpoint_format.md; s06 input checks; s01 transforms)."""
import numpy as np
import pytest
from conftest import BLUNDELL_YAML, PUSHROD_YAML

from suspkin.model import HardpointError, load_hardpoints, load_hardpoints_dict
from suspkin.model.frames import to_reference
from suspkin.status import Status


def _issues(doc):
    with pytest.raises(HardpointError) as exc:
        load_hardpoints_dict(doc)
    return exc.value.issues, str(exc.value)


def test_blundell_file_loads_and_shifts_origin():
    f = load_hardpoints(BLUNDELL_YAML)
    c = f.corners["FL"]
    assert c.side == "left" and not c.mirrored
    # s02 test: shifted so the ground is at z = 0: C = (0, 678, 265), L = G = (7, 620, 176)
    np.testing.assert_allclose(c.points["WC"], [0, 678, 265])
    np.testing.assert_allclose(c.points["LBJ"], [7, 620, 176])
    np.testing.assert_allclose(c.points["CP"], [0, 678, 0])
    assert c.topology.steering == "fixed_toe_link" and c.topology.rod is None
    assert c.topology.damper_on == "upper_wishbone"
    assert c.loaded_radius == 265.0
    assert c.warnings == ()


def test_axle_file_with_symmetric_partner():
    f = load_hardpoints(PUSHROD_YAML)
    assert set(f.corners) == {"FL", "FR"}
    fl, fr = f.corners["FL"], f.corners["FR"]
    assert fr.side == "right" and fr.mirrored and not fl.mirrored
    for k in fl.points:
        np.testing.assert_array_equal(fl.points[k], fr.points[k])
    assert fl.topology.rod.kind == "pushrod" and fl.topology.rod.attach == "lower_wishbone"
    assert fl.topology.damper_on == "rocker" and fl.topology.steering == "rack"


def test_right_corner_is_mirrored_onto_left_template(blundell_doc):
    blk = blundell_doc["corners"][0]
    blk["side"] = "right"
    blk["points"] = {k: [v[0], -v[1], v[2]] for k, v in blk["points"].items()}
    c = load_hardpoints_dict(blundell_doc).corners["FL"]
    assert c.mirrored
    np.testing.assert_allclose(c.points["WC"], [0, 678, 265])


def test_blundell_book_frame_transform():
    """s01 test: Blundell App. A front-right wheel centre (966.1, 743.9, 165.9) maps to (0, -743.9, 318.9)."""
    out = to_reference({"WC": [966.1, 743.9, 165.9]}, "BLUNDELL_BOOK", "mm", [966.1, 0.0, -153.0])
    np.testing.assert_allclose(out["WC"], [0.0, -743.9, 318.9], atol=1e-12)


def test_creo_frame_and_metres():
    out = to_reference({"p": [0.6, 0.2179, 0.1]}, "CREO_ULM019", "m")
    np.testing.assert_allclose(out["p"], [100.0, 600.0, 217.9])


def test_missing_point_rejected(blundell_doc):
    del blundell_doc["corners"][0]["points"]["UBJ"]
    issues, msg = _issues(blundell_doc)
    assert any("missing points ['UBJ']" in i.message for i in issues)
    assert "upper ball joint" in msg


def test_rocker_topology_needs_rocker_points(pushrod_doc):
    del pushrod_doc["corners"][0]["points"]["RA2"]
    issues, _ = _issues(pushrod_doc)
    assert any("RA2" in i.message and i.status is Status.INPUT_OUT_OF_RANGE for i in issues)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), "abc"])
def test_non_finite_value_rejected(blundell_doc, bad):
    blundell_doc["corners"][0]["points"]["LBJ"] = [7.0, bad, -89.0]
    issues, msg = _issues(blundell_doc)
    assert any("LBJ" in i.message for i in issues)


def test_wrong_vector_length_rejected(blundell_doc):
    blundell_doc["corners"][0]["points"]["LBJ"] = [7.0, 620.0]
    issues, _ = _issues(blundell_doc)
    assert any("LBJ must be a list of 3 numbers" in i.message for i in issues)


def test_zero_length_link_rejected(blundell_doc):
    blundell_doc["corners"][0]["points"]["TRI"] = [-156.0, 545.0, 178.5]   # 0.5 mm from TRO
    issues, msg = _issues(blundell_doc)
    assert any(i.status is Status.INPUT_OUT_OF_RANGE and "zero-length" in i.message and "TRO-TRI" in i.message
               for i in issues)


def test_zero_length_pivot_axis_rejected(blundell_doc):
    blundell_doc["corners"][0]["points"]["LR"] = [122.0, 345.0, -80.0]  # LR = LF
    issues, _ = _issues(blundell_doc)
    assert any("LF-LR" in i.message for i in issues)


def test_collinear_wishbone_rejected(blundell_doc):
    # put the lower ball joint on the lower pivot axis line (x varies, y and z equal to the pivots')
    blundell_doc["corners"][0]["points"]["LBJ"] = [300.0, 345.0, -80.0]
    issues, msg = _issues(blundell_doc)
    assert any(i.status is Status.COLLINEAR_POINTS and "lower wishbone" in i.message for i in issues)


def test_collinear_rocker_rejected(pushrod_doc):
    pushrod_doc["corners"][0]["points"]["PI"] = [75.0, 254.0, 446.0]   # on the RA1-RA2 line
    issues, _ = _issues(pushrod_doc)
    assert any(i.status is Status.COLLINEAR_POINTS and "rocker" in i.message for i in issues)


def test_collinear_upright_rejected(blundell_doc):
    pts = blundell_doc["corners"][0]["points"]
    g, d = np.array(pts["LBJ"]), np.array(pts["UBJ"])
    pts["TRO"] = list(g + 1.5 * (d - g))
    issues, _ = _issues(blundell_doc)
    assert any(i.status is Status.COLLINEAR_POINTS and "upright" in i.message for i in issues)


@pytest.mark.parametrize("key", ["frame", "units", "origin"])
def test_missing_convention_metadata_rejected(blundell_doc, key):
    del blundell_doc["conventions"][key]
    issues, _ = _issues(blundell_doc)
    assert any(f"conventions.{key} is missing" in i.message for i in issues)


def test_missing_conventions_block_rejected(blundell_doc):
    del blundell_doc["conventions"]
    issues, _ = _issues(blundell_doc)
    assert any("conventions block" in i.message for i in issues)


def test_unknown_frame_and_units_rejected(blundell_doc):
    blundell_doc["conventions"]["frame"] = "NED"
    blundell_doc["conventions"]["units"] = "furlong"
    issues, _ = _issues(blundell_doc)
    assert any("frame 'NED' unknown" in i.message for i in issues)
    assert any("units 'furlong' unknown" in i.message for i in issues)


def test_bad_schema_and_topology_rejected(blundell_doc):
    blundell_doc["schema"] = "other/1"
    blundell_doc["corners"][0]["topology"]["steering"] = "tiller"
    issues, _ = _issues(blundell_doc)
    assert any("schema" in i.message for i in issues)
    assert any("topology.steering" in i.message for i in issues)


def test_unknown_point_key_rejected(blundell_doc):
    blundell_doc["corners"][0]["points"]["XYZ"] = [0, 0, 0]
    issues, _ = _issues(blundell_doc)
    assert any("unknown point 'XYZ'" in i.message for i in issues)


def test_extra_points_kept(blundell_doc):
    blundell_doc["corners"][0]["extra_points"] = {"ARB": [1.0, 2.0, 3.0]}
    c = load_hardpoints_dict(blundell_doc).corners["FL"]
    np.testing.assert_allclose(c.extra_points["ARB"], [1.0, 2.0, 268.0])


def test_alignment_mismatch_is_a_warning(blundell_doc):
    blundell_doc["corners"][0]["alignment"]["camber_deg"] = -1.0
    c = load_hardpoints_dict(blundell_doc).corners["FL"]
    assert any("camber" in w for w in c.warnings)


def test_needs_radius_or_contact_point(blundell_doc):
    del blundell_doc["corners"][0]["wheel"]
    del blundell_doc["corners"][0]["points"]["CP"]
    issues, _ = _issues(blundell_doc)
    assert any("loaded_radius" in i.message for i in issues)


def test_all_problems_reported_together(blundell_doc):
    del blundell_doc["conventions"]["units"]
    del blundell_doc["corners"][0]["points"]["WC"]
    issues, msg = _issues(blundell_doc)
    assert len(issues) >= 2 and "problem(s)" in msg
