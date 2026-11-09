"""s06 input checks added in phase 1b: CAD_AXES frame, user-typed lengths (check 4), points on an axis
(check 3), manufacturing perturbation (check 7)."""
import copy

import numpy as np
import pytest

from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.model.hardpoints import HardpointError
from suspkin.status import Status


def _corner(doc):
    return next(iter(load_hardpoints_dict(doc).corners.values()))


def test_cad_axes_frame_equals_named_creo_frame(pushrod_doc):
    a = copy.deepcopy(pushrod_doc)
    # write the ISO points in a Creo-like frame: source = R^T r
    R = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    for k, v in a["corners"][0]["points"].items():
        a["corners"][0]["points"][k] = list(R.T @ np.array(v, float))
    a["corners"][0]["topology"]["steering"]["axis"] = list(R.T @ np.array([0.0, 1.0, 0.0]))
    b = copy.deepcopy(a)
    a["conventions"]["frame"] = "CAD_AXES"
    a["conventions"]["cad_axes"] = {"forward": "+Z", "up": "+Y"}
    b["conventions"]["frame"] = "CREO_ULM019"
    ca, cb, c0 = _corner(a), _corner(b), _corner(pushrod_doc)
    for k in c0.points:
        assert np.allclose(ca.points[k], c0.points[k], atol=1e-12)
        assert np.allclose(cb.points[k], c0.points[k], atol=1e-12)
    assert np.allclose(ca.topology.rack_axis, [0, 1, 0])


def test_cad_axes_frame_errors(pushrod_doc):
    d = copy.deepcopy(pushrod_doc)
    d["conventions"]["frame"] = "CAD_AXES"
    with pytest.raises(HardpointError, match="cad_axes"):
        load_hardpoints_dict(d)
    d["conventions"]["cad_axes"] = {"forward": "+Y", "up": "-Y"}
    with pytest.raises(HardpointError, match="parallel"):
        load_hardpoints_dict(d)


def test_stated_lengths_check4(pushrod_doc):
    d = copy.deepcopy(pushrod_doc)
    P = {k: np.array(v, float) for k, v in d["corners"][0]["points"].items()}
    L = float(np.linalg.norm(P["TRO"] - P["TRI"]))
    d["corners"][0]["lengths"] = {"TRO-TRI": L, "PO-PI": float(np.linalg.norm(P["PI"] - P["PO"]))}
    assert build_corner(_corner(copy.deepcopy(d))).input_checks(perturbation=False) == []
    d["corners"][0]["lengths"]["TRO-TRI"] = L + 0.01
    iss = build_corner(_corner(copy.deepcopy(d))).input_checks(perturbation=False)
    assert [i.status for i in iss] == [Status.INCONSISTENT_INPUT] and "TRO-TRI" in iss[0].message
    d["corners"][0]["lengths"] = {"TRO-XX": 3.0}
    with pytest.raises(HardpointError, match="TRO-XX"):
        load_hardpoints_dict(d)


def test_rack_centre_on_axis_check3(pushrod_doc):
    d = copy.deepcopy(pushrod_doc)
    tri = np.array(d["corners"][0]["points"]["TRI"], float)
    d["corners"][0]["extra_points"] = {"RACK_C": list(tri - np.array([0.0, tri[1], 0.0]))}
    assert build_corner(_corner(copy.deepcopy(d))).input_checks(perturbation=False) == []
    d["corners"][0]["extra_points"]["RACK_C"][2] += 0.5
    iss = build_corner(_corner(d)).input_checks(perturbation=False)
    assert iss and iss[0].status is Status.INCONSISTENT_INPUT and "rack line" in iss[0].message


def test_perturbation_check7(pushrod_doc, blundell_doc):
    for doc in (pushrod_doc, blundell_doc):
        m = build_corner(_corner(doc))
        assert m.perturbation_check() == []
        assert m.input_checks() == []
