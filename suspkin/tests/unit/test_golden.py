"""s12 golden-file regression tests: every golden case recomputed now must reproduce tests/golden/*.csv.

Comparison per column (s12 rule 3): positions and angles to 1e-6 mm / 1e-6 deg absolute; other columns to
1e-9 absolute plus 1e-7 relative; the scaled condition number to 1e-6 relative; Newton iterations within one
(platform round-off can shift a convergence test); residuals below 1e-9 mm in both. A changed status or a
new placard always fails. Regenerate only with `python scripts/regenerate_golden.py`, in its own commit.
"""
import importlib.util
import math
import os

import numpy as np
import pytest
from conftest import ROOT

from suspkin.sweeps import read_csv

GOLD = os.path.join(ROOT, "tests", "golden")
_spec = importlib.util.spec_from_file_location("regen", os.path.join(ROOT, "scripts", "regenerate_golden.py"))
regen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(regen)


@pytest.fixture(scope="module")
def fresh():
    return regen.cases()


def _tol(name, unit):
    if unit in ("mm", "deg"):
        return 1e-6, 0.0
    return 1e-9, 1e-7


@pytest.mark.parametrize("case", ["ulm019_front_heave", "ulm019_rear_heave", "ulm019_front_steer",
                                  "ulm019_front_roll", "ulm019_rear_roll", "blundell_heave"])
def test_golden(case, fresh):
    g = read_csv(os.path.join(GOLD, f"{case}.csv"))
    t = fresh[case]
    assert [s.value for s in t.status] == [s.value for s in g.status], "status changed"
    assert t.placards == g.placards, "placards changed"
    assert set(t.columns) == set(g.columns), "column set changed"
    units = dict(p.split("=", 1) for p in g.meta.get("units", "").split(", ") if "=" in p)
    for name, gv in g.columns.items():
        tv = t.columns[name]
        if name == "iterations":
            assert np.nanmax(np.abs(tv - gv)) <= 1
            continue
        if name == "residual_inf_mm":
            assert np.nanmax(tv) < 1e-9 and np.nanmax(gv) < 1e-9
            continue
        if name == "cond_scaled":
            assert np.allclose(tv, gv, rtol=1e-6, equal_nan=True)
            continue
        a, r = _tol(name, units.get(name, t.units.get(name, "")))
        ok = np.isclose(tv, gv, atol=a, rtol=r, equal_nan=True)
        assert ok.all(), (name, tv[~ok], gv[~ok])


def test_golden_headers_name_current_inputs(fresh):
    import hashlib
    for case in ("ulm019_front_heave", "ulm019_rear_heave", "blundell_heave"):
        g = read_csv(os.path.join(GOLD, f"{case}.csv"))
        path = os.path.join(ROOT, g.meta["input"])
        assert hashlib.sha256(open(path, "rb").read()).hexdigest() == g.meta["input_sha256"], case
        assert not math.isnan(float(g.columns["camber_deg"][0]))
