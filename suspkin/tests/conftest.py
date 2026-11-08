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
    with open(path) as fh:
        return yaml.safe_load(fh)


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
