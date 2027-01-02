"""Axle-topology invariants (solid axle: four-link, Panhard, Watt's, Hotchkiss leaf; twist beam) over random axle
files (every point moved by U(−a, a); a symmetric file keeps its symmetry: only its *_L and unsided points move).

* frame, unit and origin invariance: the same axle typed in a random CAD_AXES frame, in m or inches, with an origin
  offset (a lateral component included) gives the same reference points and the same axle outputs in heave and in
  roll; for a ``symmetric: true`` file the loader's mirror must act on the vehicle centre plane, not on the file's
  own second coordinate;
* symmetric axles (Hotchkiss, twist beam) rolled +φ mirror the axle rolled −φ;
* closure: the axle solve returns to the design from a rolled, heaved pose.
"""
from __future__ import annotations

import numpy as np
import pytest

import property_cars as G
from suspkin.topology.axle import AxleError, axle_from_dict, axle_outputs, build_axle, solve_axle

CASES = [(k, i) for k in G.AXLE_BASES for i in range(max(1, G.N_EXAMPLES))]


def _axle(key, index):
    for t in range(20):
        doc = G.random_axle_doc(key, index, np.random.default_rng([G.SEED, 47, index, G._stable(key), t])
                                if index else None)
        try:
            ah = axle_from_dict(doc)
            m = build_axle(ah)
        except AxleError:
            continue
        if all(solve_axle(m, heave_mm=h, roll_deg=r).ok for h, r in ((15.0, 0.0), (-15.0, 0.0), (0.0, 2.0),
                                                                     (0.0, -2.0))):
            return doc, ah, m
    pytest.fail(f"no valid random axle for {key}#{index}")


@pytest.mark.parametrize("key,index", CASES)
def test_axle_outputs_do_not_depend_on_frame_units_or_origin(key, index):
    doc, ah, m = _axle(key, index)
    rng = np.random.default_rng([G.SEED, 53, index, G._stable(key)])
    for _ in range(2):
        fwd, up = G.random_cad_frame(rng)
        units = str(rng.choice(["mm", "m", "in"]))
        off = rng.uniform(-400, 400, 3) / {"mm": 1.0, "m": 1000.0, "in": 25.4}[units]
        ah2 = axle_from_dict(G.axle_to_source_frame(doc, fwd, up, units, off))
        assert set(ah2.points) == set(ah.points)
        for k, v in ah.points.items():
            assert np.allclose(ah2.points[k], v, atol=1e-8), (fwd, up, units, k)
        m2 = build_axle(ah2)
        for h, r in ((12.0, 0.0), (-8.0, 1.5)):
            a, b = axle_outputs(solve_axle(m, heave_mm=h, roll_deg=r)), axle_outputs(solve_axle(m2, heave_mm=h,
                                                                                                   roll_deg=r))
            bad = [k for k in a if not np.isclose(a[k], b.get(k, np.nan), rtol=1e-6, atol=1e-6, equal_nan=True)]
            assert not bad, (fwd, up, units, h, r, bad[:5])


@pytest.mark.parametrize("key,index", [c for c in CASES if c[0] in ("solid_leaf", "twist_beam")])
def test_symmetric_axle_rolled_both_ways_mirrors(key, index):
    _, _, m = _axle(key, index)
    for h, r in ((0.0, 1.5), (8.0, 2.5)):
        a, b = axle_outputs(solve_axle(m, heave_mm=h, roll_deg=r)), axle_outputs(solve_axle(m, heave_mm=h,
                                                                                               roll_deg=-r))
        for side_a, side_b in (("_L", "_R"), ("_R", "_L")):
            for q in ("camber_deg", "toe_deg", "wc_x_mm", "wc_z_mm", "half_track_change_mm"):
                assert a[q + side_a] == pytest.approx(b[q + side_b], rel=1e-7, abs=1e-7), (q, side_a)
            assert a["wc_y_mm" + side_a] == pytest.approx(-b["wc_y_mm" + side_b], rel=1e-7, abs=1e-7)


@pytest.mark.parametrize("key,index", CASES)
def test_axle_solve_returns_to_design(key, index):
    _, _, m = _axle(key, index)
    p = solve_axle(m, heave_mm=14.0, roll_deg=-2.0)
    back = solve_axle(m, p.q, heave_mm=0.0, roll_deg=0.0)
    assert back.ok and np.allclose(back.q, m.q0, atol=1e-7)
