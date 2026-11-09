"""Manufactured-solution test of the full corner (s06 "Manufactured solutions for a constraint solver";
theory work/ober2/mms_demo.py extended to every constraint group of the reference corner).

A smooth analytic rigid motion is prescribed for the upright (R(s), d(s)) and the rocker (rotation θ(s)
about its axis), plus an analytic rack travel. The wishbone plane offsets and radii, the pushrod and
tie-rod lengths and the driver targets then follow from the motion as functions of s: the "source
terms". Algorithm C must reproduce the manufactured coordinates q̂(s) to round-off, the velocity solve
must reproduce dq̂/ds, and the wheel outputs must equal their analytic values.
"""
import math

import numpy as np
import pytest
from conftest import PUSHROD_YAML

from suspkin.geometry.primitives import foot_on_axis
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs import wheel_outputs
from suspkin.solver import ContinuationOptions, FunctionPath, continuation
from suspkin.status import Status


def _rot(axis, ang):
    """Rodrigues rotation; complex-step safe (no abs, no norm)."""
    k = np.asarray(axis, float)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * (K @ K)


def _rx(a):
    return _rot([1.0, 0, 0], a)


def _ry(a):
    return _rot([0, 1.0, 0], a)


def _rz(a):
    return _rot([0, 0, 1.0], a)


def _len(v):
    return np.sqrt(np.sum(v * v))


@pytest.fixture(scope="module")
def mms():
    model = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])
    S = model.system
    P0 = S.all_points(model.q0)
    WC0 = P0["WC"]
    up_keys = ("LBJ", "UBJ", "TRO", "WC", "CP", "SP")
    A_l, e_l, _ = foot_on_axis(P0["LBJ"], P0["LF"], P0["LR"])
    A_u, e_u, _ = foot_on_axis(P0["UBJ"], P0["UF"], P0["UR"])
    A_r, e_r, _ = foot_on_axis(P0["PI"], P0["RA1"], P0["RA2"])
    po = [c for c in S.constraints if c.label.startswith("PO on")][0]
    e_rack = model.hardpoints.topology.rack_axis

    def motion(s):
        a = s / 40.0
        R = _rz(0.004 * np.sin(1.3 * a) + 0.002 * a) @ _ry(0.003 * np.cos(0.7 * a) - 0.003) @ _rx(-0.02 * a + 0.006 * a * a)
        d = np.array([1.5 * np.sin(0.9 * a), -3.0 * a * a + 2.0 * a, s + 0 * a])
        pts = {k: R @ (P0[k] - WC0) + WC0 + d for k in up_keys}
        b = pts["LBJ"] - po.O
        a1, a2, a3 = po.alpha
        pts["PO"] = po.O + a1 * po.e + a2 * b + a3 * np.cross(po.e, b)
        Rr = _rot(e_r, 0.25 * np.sin(0.8 * a) + 0.05 * a)
        pts["PI"] = A_r + Rr @ (P0["PI"] - A_r)
        pts["RD"] = A_r + Rr @ (P0["RD"] - A_r)
        rack = 3.0 * np.sin(0.6 * a) + 0.5 * a
        pts["TRI"] = P0["TRI"] + rack * e_rack
        return pts, rack, R

    def path_fn(s):
        pts, rack, _ = motion(s)
        dl, du = pts["LBJ"] - A_l, pts["UBJ"] - A_u
        return {"h:lower_wishbone": dl @ e_l, "R:lower_wishbone": _len(dl),
                "h:upper_wishbone": du @ e_u, "R:upper_wishbone": _len(du),
                "L:PO-PI": _len(pts["PO"] - pts["PI"]), "L:TRO-TRI": _len(pts["TRO"] - pts["TRI"]),
                "drv:wheel_centre_z": pts["WC"][2], "drv:rack_travel": rack}

    def qhat(s):
        pts, rack, _ = motion(s)
        vals = dict(pts)
        vals["rack"] = rack
        vals["s_d"] = _len(pts["RD"] - P0["DC"])
        return S.pack({k: np.real(v) for k, v in vals.items()}) if np.isrealobj(s) else None

    def qhat_d(s, h=1e-30):
        pts, rack, _ = motion(complex(s, h))
        vals = {k: np.imag(v) / h for k, v in pts.items()}
        vals["rack"] = np.imag(rack) / h
        vals["s_d"] = np.imag(_len(pts["RD"] - P0["DC"])) / h
        return S.pack(vals)
    return model, FunctionPath(path_fn), qhat, qhat_d, motion


@pytest.mark.parametrize("h", [5.0, 2.5])
def test_mms_positions_reproduced(mms, h):
    model, path, qhat, _, _ = mms
    np.testing.assert_allclose(qhat(0.0), model.q0, atol=1e-12)       # manufactured motion starts at design
    opts = ContinuationOptions(h0=h, h_max=h)
    stops = list(np.arange(-40.0, 40.0 + 1e-9, h))
    for end in (40.0, -40.0):
        res = continuation(model.system, model.q0, path, end, 0.0, stops, opts)
        assert res.status is Status.OK
        err = max(np.abs(p.q - qhat(p.s)).max() for p in res.points)
        assert err < 1e-9, err
        assert max(p.iterations for p in res.points[1:]) <= 5


def test_mms_velocities_reproduced(mms):
    model, path, _, qhat_d, _ = mms
    res = continuation(model.system, model.q0, path, 40.0, 0.0, [10.0, 25.0, 40.0], ContinuationOptions())
    assert res.status is Status.OK
    for p in res.stops:
        np.testing.assert_allclose(p.qd, qhat_d(p.s), atol=1e-9)


def test_mms_outputs_match_analytic(mms):
    """Camber and toe from the solved points equal those of the analytic spin axis R(s) a0."""
    model, path, _, _, motion = mms
    res = continuation(model.system, model.q0, path, 40.0, 0.0, [20.0, 40.0], ContinuationOptions())
    a0 = wheel_outputs(model, model.q0).spin_axis
    for p in res.stops:
        _, _, R = motion(p.s)
        a = np.real(R) @ a0
        w = wheel_outputs(model, p.q)
        assert w.camber_deg == pytest.approx(math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1]))), abs=1e-10)
        assert w.toe_deg == pytest.approx(math.degrees(math.atan2(a[0], a[1])), abs=1e-10)
