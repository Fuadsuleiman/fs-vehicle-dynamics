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


def test_alias_is_tried_before_the_pattern():
    """Review #2: the docstring order is aliases, then pattern; with a pattern set, an alias name returned None."""
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"pattern": r"PT-(?P<id>[FR]\d\d)(?P<side>-R)?",
                                                           "aliases": {"LBJ centre": "F06"}}})
    assert resolve_name("LBJ centre", m) == ("F06", "left")
    assert resolve_name("PT-F06-R", m) == ("F06", "right")
    assert resolve_name("HP_F06", m) is None            # a pattern still restricts the other names
