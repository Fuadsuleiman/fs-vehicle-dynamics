"""Setup-checker invariants: the findings of a random (deliberately rough, ±15 mm) generic FS front corner do not
depend on the frame, the unit or the origin offset of its hardpoint file: the same checks run, the same findings
come out with the same severities and the same measured values. One random car by default (a checker run is ≈ 4 s);
``SUSPKIN_PROPERTY_EXAMPLES`` = n runs n − 1."""
from __future__ import annotations

import copy
import math
import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.diagnostics.run import diagnose_file
from suspkin.model import load_hardpoints_dict


def _rough(index):
    car = G.random_corner("dw_pushrod", index, amp=15.0)
    doc = copy.deepcopy(car.doc)
    blk = doc["corners"][0]
    blk["symmetric_partner"] = "FR"
    blk["wheel"]["rim_preset"] = "fs_13in"
    return doc


def _summary(rep):
    out = []
    for f in rep.findings:
        v = f.measured
        out.append((f.id, f.severity, round(v, 6) if isinstance(v, float) and math.isfinite(v) else v))
    return sorted(out, key=str), sorted(rep.evaluated), sorted(rep.skipped)


@pytest.mark.parametrize("index", list(range(1, max(2, G.N_EXAMPLES))))
def test_checker_findings_are_frame_and_unit_invariant(index):
    doc = _rough(index)
    rng = np.random.default_rng([G.SEED, 59, index])
    fwd, up = G.random_cad_frame(rng)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        a = _summary(diagnose_file(load_hardpoints_dict(doc)))
        b = _summary(diagnose_file(load_hardpoints_dict(G.to_source_frame(doc, fwd, up, "in",
                                                                          rng.uniform(-10, 10, 3)))))
    assert a[1] == b[1] and a[2] == b[2]
    assert len(a[0]) == len(b[0])
    for x, y in zip(a[0], b[0]):
        assert x[:2] == y[:2]
        if isinstance(x[2], float):
            assert x[2] == pytest.approx(y[2], rel=1e-5, abs=1e-5), x
        else:
            assert x[2] == y[2]
