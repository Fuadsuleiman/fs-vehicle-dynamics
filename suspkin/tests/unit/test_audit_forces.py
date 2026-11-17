"""Audit (docs/review_audit_mutation.md): quasi-static corner loads checked by statics alone.

* Varignon: a point load F at X on the rigid upright and the equivalent wrench (F at the wheel centre plus the free
  couple (X − C) × F) must load every pickup and every member outside the upright identically, on every topology
  (the point-load path of ``forces.structure`` and ``forces.generic`` had no test).
* Whole-corner equilibrium: the forces the corner puts on the chassis add up to the external loads, and so do
  their moments.
"""
import os

import numpy as np
import pytest

from suspkin.forces.structure import PatchLoad, PointLoad, corner_loads
from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CORNERS = ["data/reference/illustrative_pushrod_corner.yaml", "data/examples/multilink_four_link.yaml",
           "data/examples/macpherson_blundell_2_3_2.yaml"]
UPRIGHT_MEMBER = ("upright_",)


@pytest.fixture(scope="module", params=CORNERS)
def corner(request):
    hf = load_hardpoints(os.path.join(ROOT, request.param))
    model = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    pose = solve_pose(model, wheel_centre_z=5.0)
    assert pose.ok
    return model, pose


def _pickups(res):
    return {pk.point: np.asarray(pk.force_N) for pk in res.pickups["truss"]}


def test_point_load_on_the_upright_equals_its_wrench_at_the_wheel_centre(corner):
    model, pose = corner
    C = model.system.state(pose.q).pt("WC")
    X = C + np.array([30.0, -40.0, 60.0])
    F = np.array([200.0, -500.0, 900.0])
    patch = (100.0, 300.0, 2000.0)
    a = corner_loads(model, pose.q, PatchLoad(force=patch), point_loads=[PointLoad("caliper", "upright", tuple(X),
                                                                                     tuple(F))])
    b = corner_loads(model, pose.q, PatchLoad(force=patch, body_force=tuple(F), moment=tuple(np.cross(X - C, F))))
    assert a.ok and b.ok
    pa, pb = _pickups(a), _pickups(b)
    assert set(pa) == set(pb)
    scale = max(float(np.abs(v).max()) for v in pb.values())
    for k in pb:
        np.testing.assert_allclose(pa[k], pb[k], atol=1e-9 * scale, err_msg=k)
    ma = {m.name: m.axial_N for m in a.members if not m.name.startswith(UPRIGHT_MEMBER)}
    mb = {m.name: m.axial_N for m in b.members if not m.name.startswith(UPRIGHT_MEMBER)}
    assert set(ma) == set(mb) and ma
    for k in mb:
        assert ma[k] == pytest.approx(mb[k], abs=1e-9 * scale), k
    # and the point load matters: the same patch load without it loads the corner differently
    c = corner_loads(model, pose.q, PatchLoad(force=patch))
    assert max(float(np.abs(_pickups(c)[k] - pb[k]).max()) for k in pb) > 1.0


def test_chassis_forces_balance_the_external_loads(corner):
    """Σ pickup forces = patch force + body force + point loads; Σ moments about the origin likewise (the patch
    force acting at the contact point the result reports, the free couple added). Fx is a braking force reacted
    on the upright (outboard brake), so no part of the load is a free-rolling spin torque."""
    model, pose = corner
    X = model.system.state(pose.q)
    C = X.pt("WC")
    Xp = C + np.array([-25.0, 15.0, -50.0])
    Fp = np.array([-300.0, 150.0, 400.0])
    patch, body, mom = np.array([-400.0, 1200.0, 2500.0]), np.array([0.0, 0.0, -150.0]), np.array([3e3, 5e3, -8e3])
    r = corner_loads(model, pose.q, PatchLoad(force=tuple(patch), moment=tuple(mom), body_force=tuple(body),
                                              fx_brake=-400.0),
                     point_loads=[PointLoad("p", "upright", tuple(Xp), tuple(Fp))])
    assert r.ok
    pk = r.pickups["truss"]
    total = sum((np.asarray(p.force_N) for p in pk), np.zeros(3))
    np.testing.assert_allclose(total, patch + body + Fp, atol=1e-8 * np.abs(patch).max())
    P = np.asarray(r.applied["patch_point_mm"])
    m_ext = np.cross(P, patch) + mom + np.cross(C, body) + np.cross(Xp, Fp)
    m_chassis = sum((np.cross(np.asarray(p.position_mm), np.asarray(p.force_N)) for p in pk), np.zeros(3))
    np.testing.assert_allclose(m_chassis, m_ext, atol=1e-8 * np.abs(m_ext).max())
