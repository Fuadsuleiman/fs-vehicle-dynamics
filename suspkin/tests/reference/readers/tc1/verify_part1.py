"""Verify testcases/part1.yaml against the independent re-computations in work/tc1/.

Usage:  python3 work/tc1/verify_part1.py [CASE-ID ...]
Each case with a `reference: module.function` key is recomputed and every leaf of `expected` is
compared with the rule |actual - expected| <= abs + rel*|expected| (tolerance.default, overridden by
tolerance.by_key on the top-level or leaf key). Cases without a reference (status unverified) are listed.
"""
import importlib
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
YAML_PATH = os.path.join(ROOT, "testcases", "part1.yaml")
REQUIRED = ("id", "source", "page", "tests", "inputs", "expected", "tolerance", "status", "notes")


def load_cases(path=YAML_PATH):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _tol(tolerance, top, leaf):
    by = tolerance.get("by_key", {}) or {}
    t = by.get(leaf) or by.get(top) or tolerance.get("default", {})
    return float(t.get("abs", 0.0)), float(t.get("rel", 0.0))


def compare(expected, actual, tolerance, top=None, path=""):
    """Return a list of failure strings (empty when everything passes)."""
    fails = []
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            return [f"{path}: expected dict, got {type(actual).__name__}"]
        for k, v in expected.items():
            if k not in actual:
                fails.append(f"{path}/{k}: missing in computed output")
                continue
            fails += compare(v, actual[k], tolerance, top or k, f"{path}/{k}")
        return fails
    if isinstance(expected, (list, tuple)):
        a = list(actual) if not isinstance(actual, np.ndarray) else actual.tolist()
        if len(a) != len(expected):
            return [f"{path}: length {len(a)} != expected {len(expected)}"]
        for i, (e, x) in enumerate(zip(expected, a)):
            fails += compare(e, x, tolerance, top, f"{path}[{i}]")
        return fails
    leaf = path.rsplit("/", 1)[-1].split("[")[0]
    ab, rel = _tol(tolerance, top, leaf)
    x = float(actual)
    e = float(expected)
    if not abs(x - e) <= ab + rel * abs(e) + 1e-15:
        fails.append(f"{path}: computed {x:.10g}, expected {e:.10g} (abs {ab:g}, rel {rel:g})")
    return fails


def run_case(case):
    mod_name, fn_name = case["reference"].split(".")
    fn = getattr(importlib.import_module(mod_name), fn_name)
    return compare(case["expected"], fn(), case["tolerance"])


def main(ids=None):
    doc = load_cases()
    cases = doc["cases"]
    n_pass = n_fail = 0
    for c in cases:
        if ids and c["id"] not in ids:
            continue
        missing = [k for k in REQUIRED if k not in c]
        if missing:
            print(f"{c['id']}: SCHEMA missing {missing}")
            n_fail += 1
            continue
        if "reference" not in c:
            print(f"{c['id']:<11} {c['status']:<13} (no reference computation)")
            continue
        fails = run_case(c)
        flag = "PASS" if not fails else "FAIL"
        n_pass += not fails
        n_fail += bool(fails)
        print(f"{c['id']:<11} {c['status']:<13} {flag}")
        for f in fails:
            print("    ", f)
    core = doc.get("core_suite", [])
    ids_all = {c["id"] for c in cases}
    print(f"\n{n_pass} passed, {n_fail} failed; core suite {len(core)} cases, all present: {set(core) <= ids_all}")
    return n_fail


if __name__ == "__main__":
    sys.exit(1 if main(sys.argv[1:]) else 0)
