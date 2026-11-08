"""Combined pytest suite for testcases/part1.yaml and testcases/part2.yaml.

Run:  pytest -q testcases/test_cases.py

Every computable case is recomputed by its checker and compared leaf by leaf with the YAML tolerance rule
  part 1: work/tc1/verify_part1.py (reference functions in work/tc1/cases_*.py)
  part 2: testcases/verify_part2.py
Rules:
  verified       must reproduce every expected leaf
  reconstructed  must reproduce every expected leaf
  unverified     recomputed leaves are compared; a mismatch is reported as xfail (the case is not an oracle)
Cases with no recomputation are skipped with the reason.
"""
import importlib
import os
import sys
import warnings

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
TC1 = os.path.join(HERE, "..", "readers", "tc1")  # suspkin copy: work/ -> readers/ (repo .gitignore ignores work/)
sys.path[:0] = [HERE, TC1]

import verify_part1 as v1  # noqa: E402
import verify_part2 as v2  # noqa: E402

DOC1, DOC2 = v1.load_cases(), v2.load_cases()
BY2 = {c["id"]: c for c in DOC2["cases"]}
ALL = [("part1", c) for c in DOC1["cases"]] + [("part2", c) for c in DOC2["cases"]]
STATUSES = ("verified", "reconstructed", "unverified")


@pytest.mark.parametrize("part,case", ALL, ids=[c["id"] for _, c in ALL])
def test_schema(part, case):
    for key in ("id", "source", "page", "tests", "inputs", "expected", "tolerance", "status", "notes"):
        assert key in case, f"{case.get('id')} lacks {key}"
    assert case["status"] in STATUSES


def test_unique_ids():
    ids = [c["id"] for _, c in ALL]
    assert len(ids) == len(set(ids))


def _part1(case):
    if "reference" not in case:
        pytest.skip("no reference computation")
    mod, fn = case["reference"].split(".")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        out = getattr(importlib.import_module(mod), fn)()
    return v1.compare(case["expected"], out, case["tolerance"]), []


def _part2(case):
    if case["id"] not in v2.CHECKS:
        pytest.skip("not computable from the YAML inputs")
    fails, missing, _ = v2.run_case(case, BY2)
    return fails, missing


@pytest.mark.parametrize("part,case", ALL, ids=[c["id"] for _, c in ALL])
def test_case(part, case):
    fails, missing = (_part1 if part == "part1" else _part2)(case)
    if case["status"] == "unverified":
        if fails:
            pytest.xfail("unverified case, recomputation disagrees: " + "; ".join(fails))
        return
    assert not fails, "\n".join(fails)
    assert not missing, f"{case['status']} case only partly recomputed: {missing}"
