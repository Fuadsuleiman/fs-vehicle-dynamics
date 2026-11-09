"""Regression tests from the phase-3 review (docs/review_phase3.md). Each test failed before its fix."""
import numpy as np
import pytest

from suspkin.cad.link import MAP_SCHEMA, cadmap_from_dict, resolve_name


def test_alias_with_spaces_resolves():
    """Review #1: docs/cad_link.md gives `"Tie rod outer FL": F11`; the CAD name is normalised (spaces -> _) but the
    alias key was not, so the documented alias never matched."""
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"aliases": {"Tie rod outer FL": "F11",
                                                                       "LOWER_BALL_JOINT_FL": "F06"}}})
    assert resolve_name("Tie rod outer FL", m) == ("F11", "left")
    assert resolve_name("tie  rod outer fl", m) == ("F11", "left")
    assert resolve_name("Lower Ball Joint FL", m) == ("F06", "left")

