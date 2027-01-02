"""Setup checker on every topology (review general #11): remedies name the parts of the corner's own topology."""
from __future__ import annotations

import os
from types import SimpleNamespace

import pytest
import yaml
from conftest import ROOT

from suspkin.diagnostics.checks import REMEDIES, remedies

EX = os.path.join(ROOT, "data", "examples")


def _ctx(topology):
    return SimpleNamespace(hp=SimpleNamespace(topology=SimpleNamespace(suspension=topology)))


def test_macpherson_remedies_name_the_strut_and_the_lower_arm_never_a_wishbone():
    for key in REMEDIES:
        text = " ".join(remedies(_ctx("macpherson"), key)).lower()
        assert "wishbone" not in text and "upper arm" not in text and "rocker" not in text, (key, text)
    assert "strut top mount" in " ".join(remedies(_ctx("macpherson"), "camber_recovery"))
    assert "lower-arm" in " ".join(remedies(_ctx("macpherson"), "rc_height"))


@pytest.mark.parametrize("topology,word", [("trailing_arm", "pivot"), ("semi_trailing_arm", "pivot"),
                                           ("multilink", "link")])
def test_other_topologies_name_their_own_parts(topology, word):
    for key in ("camber_recovery", "rc_height", "anti", "mr_level"):
        text = " ".join(remedies(_ctx(topology), key)).lower()
        assert "rocker" not in text and "upper/lower arm" not in text
    assert word in " ".join(remedies(_ctx(topology), "rc_height")).lower()


def test_double_wishbone_remedies_are_unchanged():
    assert remedies(_ctx("double_wishbone"), "camber_recovery")[0].startswith("shorten the upper arm")
    assert remedies(_ctx("double_wishbone"), "mr_level")[0].startswith("change the rocker arm lengths")


def test_a_macpherson_finding_carries_macpherson_remedies():
    from suspkin.diagnostics import diagnose_file
    from suspkin.model import load_hardpoints_dict
    d = yaml.safe_load(open(os.path.join(EX, "macpherson_blundell_2_3_2.yaml"), encoding="utf-8"))
    rep = diagnose_file(load_hardpoints_dict(d), only=["geometry.camber_recovery", "roll_centre.height",
                                                       "geometry.kpi", "geometry.caster", "motion_ratio.level"])
    for f in rep.findings:
        assert "wishbone" not in " ".join(f.remedies).lower(), (f.id, f.remedies)
