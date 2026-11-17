"""Clearance invariants.

* frame and unit invariance: the clearance map of a random corner (the generic 13 in rim from the wheel spec) does
  not change when the same corner is typed in another CAD frame, in inches, with an origin offset;
* the closest-point primitives against brute force: capsule–capsule (including parallel cores), capsule–box and
  capsule–rim (solid of revolution) never report more clearance than a dense sampling of the capsule core finds,
  and not noticeably less when the primitives are apart.
"""
from __future__ import annotations

import copy
import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.clearance.check import clearance_sweep
from suspkin.clearance.geometry import (Box, Capsule, Revolved, capsule_box, capsule_capsule, capsule_revolved,
                                        polygon_sdf_many)
from suspkin.clearance.scene import DEFAULT_RIM, rim_profile
from suspkin.model import load_hardpoints_dict


@pytest.mark.parametrize("key,index", G.corner_cases(("dw_direct", "macpherson", "multilink_four_link",
                                                       "trailing_arm")))
def test_clearance_map_is_frame_and_unit_invariant(key, index):
    doc = copy.deepcopy(G.cached_corner(key, index).doc)
    doc["corners"][0]["wheel"]["rim_preset"] = "fs_13in"
    rng = np.random.default_rng([G.SEED, 41, index, G._stable(key)])
    fwd, up = G.random_cad_frame(rng)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        a = clearance_sweep(next(iter(load_hardpoints_dict(doc).corners.values())), None, bump=(-20, 20, 20),
                            steer=(-8, 8, 8))
        doc2 = G.to_source_frame(doc, fwd, up, "in", rng.uniform(-10, 10, 3))
        b = clearance_sweep(next(iter(load_hardpoints_dict(doc2).corners.values())), None, bump=(-20, 20, 20),
                            steer=(-8, 8, 8))
    assert a.meta["rim"].startswith("wheel spec") and [p.name for p in a.pairs] == [p.name for p in b.pairs]
    for k in a.table:
        assert np.allclose(a.table[k], b.table[k], atol=1e-8, equal_nan=True), k


def _rot(rng):
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    return q if np.linalg.det(q) > 0 else -q


def _box_sdf_many(box, X):
    L = (X - box.centre) @ np.asarray(box.axes).T
    q = np.abs(L) - box.half
    out = np.linalg.norm(np.maximum(q, 0.0), axis=1)
    return np.where(np.all(q <= 0, axis=1), q.max(axis=1), out)


def _seg_dist_many(X, a, b):
    ab = b - a
    s = np.clip((X - a) @ ab / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(X - (a + s[:, None] * ab), axis=1)


def test_closest_point_primitives_against_brute_force():
    rng = np.random.default_rng([G.SEED, 43])
    s = np.linspace(0.0, 1.0, 4001)
    for k in range(40 * max(1, G.N_EXAMPLES // 2)):
        a, b = rng.uniform(-100, 100, 3), rng.uniform(-100, 100, 3)
        c = Capsule(a, b, float(rng.uniform(1, 10)))
        X = a[None] + s[:, None] * (b - a)[None]
        a2 = rng.uniform(-100, 100, 3)
        b2 = a2 + (b - a) * rng.uniform(0.5, 1.5) if k % 4 == 0 else rng.uniform(-100, 100, 3)
        c2 = Capsule(a2, b2, float(rng.uniform(1, 10)))
        checks = [(capsule_capsule(c, c2).value, _seg_dist_many(X, a2, b2).min() - c2.radius - c.radius, 0.05)]
        box = Box(rng.uniform(-50, 50, 3), _rot(rng).T, rng.uniform(5, 40, 3))
        checks.append((capsule_box(c, box).value, _box_sdf_many(box, X).min() - c.radius, 0.05))
        rev = Revolved(rng.uniform(-30, 30, 3), _rot(rng)[:, 0], rim_profile(DEFAULT_RIM))
        V = X - rev.origin
        t = V @ rev.axis
        rho = np.linalg.norm(V - t[:, None] * rev.axis[None], axis=1)
        bf = polygon_sdf_many(rev.polygon(), np.column_stack([t, rho]))[0].min() - c.radius
        checks.append((capsule_revolved(c, rev).value, bf, 0.05))
        for i, (got, brute, slack) in enumerate(checks):
            assert got <= brute + 1e-7, (k, i, got, brute)
            if brute > 0:
                assert got >= brute - slack, (k, i, got, brute)
