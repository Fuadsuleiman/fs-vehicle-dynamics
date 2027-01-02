"""Quasi-static load invariants over random corners of every topology with a spring (forces.corner_loads and the
generic link-load solve of the other topologies).

* static equilibrium of the whole corner: the forces on the chassis pickups balance the tyre patch force and the
  body force, and their moments balance about the origin;
* virtual work: the locked spring force equals (F_patch·v_P + F_body·v_C)/MR (Fz, Fy, and Fx when it is all braking
  on an outboard brake, D31);
* linearity and superposition of the load solve;
* mirror symmetry: a right corner under the mirrored load carries the mirrored pickup forces;
* frame and unit invariance: the same corner typed in another CAD frame and unit carries the same forces;
* a corner without a spring (five-rod multilink, semi-trailing arm example) refuses a vertical load with
  SINGULAR_JACOBIAN, never a number.
"""
from __future__ import annotations

import math
import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.forces import PatchLoad, corner_loads
from suspkin.forces.structure import TorqueReaction
from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.status import Status

SPRUNG = ("dw_pushrod", "dw_pullrod", "dw_direct", "dw_blundell", "macpherson", "multilink_four_link",
          "multilink_two_arms", "trailing_arm")
M = np.diag([1.0, -1.0, 1.0])


def _load(rng, brake=False):
    F = np.array([0.0, rng.uniform(-2500, 2500), rng.uniform(1500, 4500)])
    if brake:
        F[0] = rng.uniform(-3000, -500)
    return PatchLoad(force=tuple(F), body_force=tuple(rng.uniform(-200, 200, 3)),
                     fx_brake=float(F[0]) if brake else 0.0)


def _solve(model, load, side="left", **kw):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return corner_loads(model, kw.pop("q"), load, side=side, **kw)


def _balance(res):
    pk = res.pickups[res.idealisation]
    F = sum(p.force_N for p in pk)
    Mo = sum(np.cross(p.position_mm, p.force_N) for p in pk)
    ap = res.applied
    Fa = np.asarray(ap["patch_force_N"]) + np.asarray(ap["body_force_N"])
    Ma = (np.cross(ap["patch_point_mm"], ap["patch_force_N"]) + np.asarray(ap["patch_moment_Nmm"])
          + np.cross(ap["wheel_centre_mm"], ap["body_force_N"]))
    return F, Fa, Mo, Ma


@pytest.mark.parametrize("key,index", G.corner_cases(SPRUNG))
def test_corner_loads_balance_virtual_work_mirror_and_linearity(key, index):
    rc = G.cached_corner(key, index)
    m = rc.model
    rng = np.random.default_rng([G.SEED, 11, index, G._stable(key)])
    for z, brake in ((-10.0, False), (8.0, False), (3.0, True)):
        p = solve_pose(m, wheel_centre_z=z)
        L = _load(rng, brake)
        res = _solve(m, L, q=p.q, reaction=TorqueReaction("outboard", "outboard"))
        assert res.ok, (key, index, res.status, res.message)
        F, Fa, Mo, Ma = _balance(res)
        assert np.allclose(F, Fa, rtol=0, atol=1e-9 * np.abs(Fa).max()), (key, index, z, F, Fa)
        assert np.allclose(Mo, Ma, rtol=0, atol=1e-9 * np.abs(Ma).max()), (key, index, z, Mo, Ma)
        mo = motion_outputs(m, p.q, p.bump(), p.qdd)
        tw = p.twist()
        ap = res.applied
        work = (np.asarray(ap["patch_force_N"]) @ tw.velocity_at(np.asarray(ap["patch_point_mm"]))
                + np.asarray(ap["body_force_N"]) @ tw.v_ref)
        assert res.spring_force_compression_N == pytest.approx(work / mo.motion_ratio, rel=1e-8), (key, index, z)
        # superposition: L + 2 L' = res(L) + 2 res(L')
        L2 = _load(rng, brake)
        both = PatchLoad(tuple(np.add(L.force, np.multiply(2.0, L2.force))), (0.0, 0.0, 0.0),
                         L.fx_brake + 2.0 * L2.fx_brake, 0.0,
                         tuple(np.add(L.body_force, np.multiply(2.0, L2.body_force))))
        r2 = _solve(m, L2, q=p.q)
        rb = _solve(m, both, q=p.q)
        for a, b, c in zip(res.pickups[res.idealisation], r2.pickups[r2.idealisation], rb.pickups[rb.idealisation]):
            assert np.allclose(a.force_N + 2.0 * b.force_N, c.force_N, atol=1e-8 * (1 + np.abs(c.force_N).max()))
        # mirror: the right corner under the mirrored load
        Lr = PatchLoad(tuple(M @ np.asarray(L.force)), (0.0, 0.0, 0.0), L.fx_brake, 0.0, tuple(M @ np.asarray(L.body_force)))
        rr = _solve(m, Lr, side="right", q=p.q)
        assert rr.ok
        for a, b in zip(res.pickups[res.idealisation], rr.pickups[rr.idealisation]):
            assert a.point == b.point
            assert np.allclose(M @ a.force_N, b.force_N, atol=1e-9 * (1 + np.abs(a.force_N).max()))
            assert np.allclose(M @ a.position_mm, b.position_mm, atol=1e-9)
        assert rr.spring_force_compression_N == pytest.approx(res.spring_force_compression_N, rel=1e-12)


@pytest.mark.parametrize("key,index", G.corner_cases(("dw_pushrod", "macpherson", "multilink_four_link", "trailing_arm")))
def test_corner_loads_do_not_depend_on_the_input_frame_or_unit(key, index):
    rc = G.cached_corner(key, index)
    rng = np.random.default_rng([G.SEED, 13, index, G._stable(key)])
    fwd, up = G.random_cad_frame(rng)
    units = str(rng.choice(["m", "in"]))
    hp = next(iter(load_hardpoints_dict(G.to_source_frame(rc.doc, fwd, up, units, rng.uniform(-0.3, 0.3, 3)))
                   .corners.values()))
    m2 = build_corner(hp)
    L = _load(rng)
    p1, p2 = solve_pose(rc.model, wheel_centre_z=6.0), solve_pose(m2, wheel_centre_z=6.0)
    a, b = _solve(rc.model, L, q=p1.q), _solve(m2, L, q=p2.q)
    assert a.ok and b.ok
    for x, y in zip(a.pickups[a.idealisation], b.pickups[b.idealisation]):
        assert np.allclose(x.force_N, y.force_N, rtol=1e-7, atol=1e-6), (key, index, x.point)
    assert b.spring_force_compression_N == pytest.approx(a.spring_force_compression_N, rel=1e-8)


@pytest.mark.parametrize("key,index", G.corner_cases(("multilink_five_rod", "semi_trailing_arm")))
def test_a_corner_without_a_spring_refuses_a_vertical_load(key, index):
    m = G.cached_corner(key, index).model
    p = solve_pose(m, wheel_centre_z=0.0)
    res = _solve(m, PatchLoad(force=(0.0, 0.0, 3000.0)), q=p.q)
    assert res.status is Status.SINGULAR_JACOBIAN
    assert not res.ok


def test_non_finite_load_and_pose_are_refused_with_input_out_of_range():
    m = G.cached_corner("dw_pushrod", 0).model
    p = solve_pose(m, wheel_centre_z=0.0)
    for L, q in ((PatchLoad(force=(0.0, math.nan, 3000.0)), p.q), (PatchLoad(force=(0.0, 0.0, 3000.0)),
                                                                   np.where(np.arange(p.q.size) == 0, np.inf, p.q))):
        res = _solve(m, L, q=q)
        assert res.status is Status.INPUT_OUT_OF_RANGE


@pytest.mark.parametrize("index", [i for _, i in G.corner_cases(("dw_pushrod",))])
def test_left_and_right_turn_load_cases_mirror(index):
    """A symmetric car's left-turn case (braking in the turn, deflected poses) mirrors its right-turn case: FL ↔ FR,
    RL ↔ RR with the pickup forces mirrored in y, the same spring forces and the same deflected bumps."""
    import copy

    from suspkin.forces.cases import axle_from_file, cases_from_dict, run_cases, vehicle_from

    docs = []
    for key, partner in (("dw_pushrod", "FR"), ("dw_pushrod_rear", "RR")):
        d = copy.deepcopy(G.cached_corner(key, index).doc)
        d["corners"][0]["symmetric_partner"] = partner
        docs.append(load_hardpoints_dict(d))
    axles = {"front": axle_from_file(docs[0]), "rear": axle_from_file(docs[1])}
    cf = cases_from_dict({"schema": "suspkin.loadcases/1", "defaults": {"pose": "deflected"},
                          "cases": [{"name": "L", "ay_g": 1.2, "ax_g": -0.5}, {"name": "R", "ay_g": -1.2, "ax_g": -0.5}]})
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        run = run_cases(axles, vehicle_from({"mu": 1.7}, axles), cf.cases)
    assert not run.failed
    res = {(r.case, r.corner): r for r in run.results if r.pose_source != "envelope"}
    for c, o in (("FL", "FR"), ("FR", "FL"), ("RL", "RR"), ("RR", "RL")):
        a, b = res[("L", c)], res[("R", o)]
        assert a.bump_mm == pytest.approx(b.bump_mm, abs=1e-9)
        assert a.loads.spring_force_compression_N == pytest.approx(b.loads.spring_force_compression_N, rel=1e-9)
        for pa, pb in zip(a.loads.pickups[a.loads.idealisation], b.loads.pickups[b.loads.idealisation]):
            assert pa.point == pb.point
            assert np.allclose(M @ pa.force_N, pb.force_N, rtol=1e-9, atol=1e-6)
