"""Compliance invariants over random corners of every topology (the double wishbone's s09 structure and the generic
assembly of the others), K&C hold on the wheel-centre height.

* Maxwell–Betti reciprocity: the 6 × 6 wheel-centre compliance is symmetric and positive semi-definite;
* homogeneity: with a rigid spring, every element twice as stiff halves the compliance exactly; with the spring kept,
  a stiffer structure is never more compliant (C(k) − C(2k) positive semi-definite);
* frame and unit invariance: the same corner typed in another CAD frame and inches has the same compliance.
"""
from __future__ import annotations

import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.compliance.corner import cartesian_compliance
from suspkin.compliance.generic import compliant_corner
from suspkin.compliance.model import CompliantSpec
from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs.pose import solve_pose

KEYS = ("dw_pushrod", "dw_pullrod", "dw_direct", "macpherson", "multilink_four_link", "multilink_five_rod",
        "trailing_arm", "semi_trailing_arm")


def _C(model, q, spec):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return cartesian_compliance(compliant_corner(model, q, spec))


@pytest.mark.parametrize("key,index", G.corner_cases(KEYS))
def test_compliance_is_reciprocal_homogeneous_and_frame_invariant(key, index):
    rc = G.cached_corner(key, index)
    m = rc.model
    q = solve_pose(m, wheel_centre_z=5.0).q
    spec = CompliantSpec(spring_N_per_mm=40.0)
    C = _C(m, q, spec)
    s = np.abs(C).max()
    assert np.abs(C - C.T).max() <= 1e-10 * s
    ev = np.linalg.eigvalsh(0.5 * (C + C.T))
    assert ev.min() >= -1e-12 * ev.max()
    # stiffer structure, same spring: never more compliant
    D = C - _C(m, q, spec.scaled(2.0))
    ev = np.linalg.eigvalsh(0.5 * (D + D.T))
    assert ev.min() >= -1e-10 * s
    # rigid spring: exact homogeneity of degree −1
    rigid = CompliantSpec(spring_N_per_mm=None)
    Cr = _C(m, q, rigid)
    assert np.abs(2.0 * _C(m, q, rigid.scaled(2.0)) - Cr).max() <= 1e-9 * np.abs(Cr).max()
    # another CAD frame, inches, offset origin
    rng = np.random.default_rng([G.SEED, 23, index, G._stable(key)])
    fwd, up = G.random_cad_frame(rng)
    hp = next(iter(load_hardpoints_dict(G.to_source_frame(rc.doc, fwd, up, "in", rng.uniform(-20, 20, 3)))
                   .corners.values()))
    m2 = build_corner(hp)
    C2 = _C(m2, solve_pose(m2, wheel_centre_z=5.0).q, spec)
    assert np.abs(C2 - C).max() <= 1e-9 * s
