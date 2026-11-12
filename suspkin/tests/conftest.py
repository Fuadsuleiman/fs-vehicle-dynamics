"""Shared fixtures: paths to the reference data and the copied theory test cases."""
import copy
import os
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data", "reference")
REF = os.path.join(ROOT, "tests", "reference")
BLUNDELL_YAML = os.path.join(DATA, "blundell_4_10_front_left.yaml")
PUSHROD_YAML = os.path.join(DATA, "illustrative_pushrod_corner.yaml")
sys.path[:0] = [os.path.join(REF, "testcases"), os.path.join(REF, "readers", "tc1")]


def load_yaml(path):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def mirrored_pair(doc, right_id="FR", lateral_axis=1):
    """(left, right) corner hardpoints from a one-corner document, with the right corner typed in as its own
    block: every point mirrored in the lateral axis (index 1 for ISO y, 0 for the CAD X of the ULM019 files),
    the rack axis left as typed (it is the same physical rack). Used for real left/right symmetry tests."""
    from suspkin.model import load_hardpoints_dict

    d = copy.deepcopy(doc)
    left = d["corners"][0]
    left.pop("symmetric_partner", None)
    right = copy.deepcopy(left)
    right.update(id=right_id, side="right")
    for sec in ("points", "extra_points"):
        for k, v in right.get(sec, {}).items():
            right[sec][k] = [-c if i == lateral_axis else c for i, c in enumerate(v)]
    d["corners"] = [left, right]
    hf = load_hardpoints_dict(d)
    return hf, hf.corners[left["id"]], hf.corners[right_id]


@pytest.fixture
def blundell_doc():
    return copy.deepcopy(load_yaml(BLUNDELL_YAML))


@pytest.fixture
def pushrod_doc():
    return copy.deepcopy(load_yaml(PUSHROD_YAML))


@pytest.fixture(scope="session")
def part1_cases():
    import verify_part1 as v1
    return {c["id"]: c for c in v1.load_cases()["cases"]}


@pytest.fixture(scope="session")
def part2_cases():
    import verify_part2 as v2
    return {c["id"]: c for c in v2.load_cases()["cases"]}


@pytest.fixture(autouse=True)
def _raise_on_fp_errors():
    """s12: numpy.seterr(all="raise") in tests. Solver code that expects edge values uses errstate."""
    old = np.seterr(all="raise")
    yield
    np.seterr(**old)
