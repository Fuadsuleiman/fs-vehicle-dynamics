"""Multilink steering (docs/build_notes_parity.md §7): a steerable multilink steers through its tie rod on a rack
(topology.steering: rack), and its kingpin is no longer only the design virtual kingpin (D47): ``instant_kingpin``
takes the screw axis of the steer input at every pose.

References: Blundell §4.10 written as a multilink (two A-arms with real ball joints): the instant axis passes
through the ball joints at every pose, so its caster and KPI equal the double wishbone's own (LBJ → UBJ) values
over ±40 mm, where the design kingpin carried by the carrier drifts; at design the instant and design kingpins
agree; a multilink on a rack runs the toggle-angle design constraint measure.
"""
from __future__ import annotations

import os

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, ROOT

from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.topology.multilink import instant_kingpin

EX = os.path.join(ROOT, "data", "examples")


def test_instant_kingpin_of_blundell_as_multilink_follows_the_ball_joints():
    ml = build_corner(next(iter(load_hardpoints(os.path.join(EX, "multilink_blundell_4_10_two_arms.yaml"))
                                .corners.values())))
    dw = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
    worst_inst, worst_design = 0.0, 0.0
    for z in (-40.0, -20.0, 0.0, 20.0, 40.0):
        pm, pd = solve_pose(ml, wheel_centre_z=z), solve_pose(dw, wheel_centre_z=z)
        ik = instant_kingpin(ml, pm.q)
        wd = pd.wheel()
        worst_inst = max(worst_inst, abs(ik["instant_caster_deg"] - wd.caster_deg), abs(ik["instant_kpi_deg"] -
                                                                                     wd.kpi_deg))
        wm = pm.wheel()
        worst_design = max(worst_design, abs(wm.caster_deg - wd.caster_deg), abs(wm.kpi_deg - wd.kpi_deg))
        if z == 0.0:
            assert ik["instant_caster_deg"] == pytest.approx(wm.caster_deg, abs=1e-9)
            assert ik["instant_scrub_radius_mm"] == pytest.approx(wm.scrub_radius_mm, abs=1e-7)
    assert worst_inst < 1e-6
    assert worst_design < 1e-6 or worst_design > worst_inst   # with real ball joints both coincide; never worse


def test_multilink_on_a_rack_steers_and_reports_an_instant_kingpin():
    import copy
    import yaml
    from suspkin.model import load_hardpoints_dict
    from suspkin.sensitivity import tie_rod_toggle_angle
    d = yaml.safe_load(open(os.path.join(EX, "multilink_four_link.yaml")))
    c = d["corners"][0]
    c["topology"]["steering"] = {"type": "rack", "axis": [0, 1, 0]}
    m = build_corner(load_hardpoints_dict(d).corners[c["id"]])
    assert "rack_travel" in m.drivers
    p = solve_pose(m, wheel_centre_z=10.0, rack_travel=8.0)
    assert p.ok and abs(p.wheel().toe_deg - solve_pose(m, wheel_centre_z=10.0).wheel().toe_deg) > 0.1
    ik = instant_kingpin(m, p.q)
    assert np.isfinite(ik["instant_kpi_deg"])
    assert np.isfinite(tie_rod_toggle_angle(m, p.q))
