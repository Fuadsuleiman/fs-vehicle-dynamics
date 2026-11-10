"""Regression tests from the independent review of the general-tool phase (docs/review_general.md).

Each test failed before its fix. Analyses that are double-wishbone only must say so for another topology (not a
KeyError on a point name, not a wrong number), and the generic outputs must use the topology's own steering axis."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.model import build_corner, load_hardpoints
from suspkin.model.corner import TopologyNotSupported

EX = os.path.join(ROOT, "data", "examples")


def _corner(name):
    return next(iter(load_hardpoints(os.path.join(EX, name)).corners.values()))


NON_DW = ("macpherson_blundell_2_3_2.yaml", "multilink_four_link.yaml", "semi_trailing_arm_dixon.yaml")


# ------------------------------------------------------------------------------------------- review #1

@pytest.mark.parametrize("name", NON_DW)
def test_loads_structure_on_another_topology_says_not_supported(name):
    """The s09 corner structure (truss arms, brackets, pickups, FEA CSV) is double-wishbone only: building it for a
    MacPherson, multilink or trailing-arm corner raises TopologyNotSupported naming the topology and the generic
    alternative, not KeyError('UF'); corner_loads itself keeps returning a failed result with that reason."""
    from suspkin.forces.structure import PatchLoad, build_structure, corner_loads
    from suspkin.status import Status
    m = build_corner(_corner(name))
    with pytest.raises(TopologyNotSupported, match=m.topology_name) as ei:
        build_structure(m, m.q0)
    assert "link_loads" in str(ei.value)
    r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0)))
    assert r.status is Status.INPUT_OUT_OF_RANGE and "link_loads" in r.message


@pytest.mark.parametrize("name", NON_DW)
def test_clearance_on_another_topology_says_not_supported(name):
    from suspkin.clearance import clearance_sweep
    m = build_corner(_corner(name))
    with pytest.raises(TopologyNotSupported, match=m.topology_name):
        clearance_sweep(m, bump=(-10.0, 10.0, 10.0))


def test_compliance_corner_on_another_topology_says_not_supported():
    from suspkin.compliance import CompliantCorner, CompliantSpec
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    with pytest.raises(TopologyNotSupported, match="macpherson"):
        CompliantCorner(m, m.q0, CompliantSpec())


def test_cli_loads_and_clearance_name_the_topology(tmp_path, capsys):
    from suspkin.__main__ import main
    cases = tmp_path / "cases.yaml"
    cases.write_text(yaml.safe_dump({"schema": "suspkin.loadcases/1",
                                     "vehicle": {"mass_kg": 1200.0, "cg_height_mm": 500.0,
                                                 "front_weight_fraction": 0.6, "mu": 1.0},
                                     "cases": [{"name": "static_1g"}]}))
    f = os.path.join(EX, "macpherson_blundell_2_3_2.yaml")
    assert main(["loads", f, "--cases", str(cases), "--out", str(tmp_path / "l.csv")]) == 1
    out = capsys.readouterr().out
    assert "not supported for topology macpherson" in out and "'UF'" not in out
    assert main(["clearance", f]) == 1
    out = capsys.readouterr().out
    assert "not supported for topology macpherson" in out and "'UF'" not in out


def test_arb_on_a_body_the_topology_lacks_says_not_supported():
    """An ARB drop link on the 'upright' of a MacPherson corner (no UBJ): TopologyNotSupported, not KeyError."""
    from suspkin.arb.kinematics import _body_alpha
    from suspkin.arb.model import ARBSpec, BarStiffness
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    spec = ARBSpec("u_bar", np.array([0.0, 500.0, 200.0]), np.array([0.0, 500.0, 100.0]),
                   np.array([100.0, 500.0, 100.0]), np.array([100.0, 400.0, 100.0]),
                   BarStiffness(1e6, "test"), "upright")
    with pytest.raises(TopologyNotSupported, match="macpherson"):
        _body_alpha(spec, m)


def test_double_wishbone_loads_still_run():
    from suspkin.forces.structure import PatchLoad, corner_loads
    m = build_corner(next(iter(load_hardpoints(os.path.join(EX, "double_wishbone_pullrod.yaml")).corners.values())))
    assert corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0))).ok
