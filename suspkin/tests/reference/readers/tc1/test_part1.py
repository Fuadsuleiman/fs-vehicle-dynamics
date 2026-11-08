"""pytest adapter for testcases/part1.yaml.

Run from the repository root:  pytest -q work/tc1/test_part1.py
- test_schema: every case has the required keys and a known status, group and id prefix.
- test_reference: cases with a `reference` are recomputed by the independent scripts in work/tc1/
  and compared leaf by leaf with the YAML tolerance rule. The solver's own tests should reuse
  `load_cases()` and `compare()` with the solver output in place of the reference function.
"""
import importlib
import warnings

import pytest

from verify_part1 import REQUIRED, compare, load_cases

DOC = load_cases()
CASES = DOC["cases"]
IDS = [c["id"] for c in CASES]


@pytest.mark.parametrize("case", CASES, ids=IDS)
def test_schema(case):
    for key in REQUIRED:
        assert key in case, f"{case.get('id')} lacks {key}"
    assert case["status"] in ("verified", "reconstructed", "unverified")
    assert case["group"] in DOC["groups"]
    assert case["id"].startswith(("TC-DIX-", "TC-GDJ-", "TC-HAU-", "TC-NIK-"))
    if case["status"] != "unverified":
        assert "reference" in case


def test_core_suite_present():
    assert set(DOC["core_suite"]) <= set(IDS)
    assert len(IDS) == len(set(IDS))


@pytest.mark.parametrize("case", [c for c in CASES if "reference" in c],
                         ids=[c["id"] for c in CASES if "reference" in c])
def test_reference(case):
    mod, fn = case["reference"].split(".")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        out = getattr(importlib.import_module(mod), fn)()
    fails = compare(case["expected"], out, case["tolerance"])
    assert not fails, "\n".join(fails)
