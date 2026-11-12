"""OpenSus FSAE hardpoints (A. C. Gray, GPL-3): LOCAL, OPTIONAL test. No OpenSus file or number is committed.

The data stay outside the repository (GPL-3 must not be mixed into this repo). The test reads them from
``$SUSPKIN_OPENSUS_DIR`` (default /home/claude/theory/validation_data/opensus_fsae, the team's local download) and
skips when the folder is absent. The MATLAB example is parsed as text (plain numeric literals only), never run.

OpenSus gives static geometry and no reference outputs, so this is a static-geometry verification: the corners
build, assemble with zero residual, Grübler = numerical mobility, sweep +-25 mm, and suspkin's caster and KPI at
design equal a closed-form construction from the two ball joints (s02 projected definitions).

OpenSus frame (read from the numbers; not documented): x rearward (front axle 0, rear 1530), y outboard to the
right, z up from the ground; right corners. To the suspkin left template in ISO 8855: (x, y, z) -> (-x, y, z)
(a 180 deg turn about z gives (-x, -y, z) for the right corner; mirroring to the left flips y back).
"""
from __future__ import annotations

import math
import os
import re
from pathlib import Path

import numpy as np
import pytest

from suspkin import sweep
from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.topology import corner_mobility

DIR = Path(os.environ.get("SUSPKIN_OPENSUS_DIR", "/home/claude/theory/validation_data/opensus_fsae"))
FILE = DIR / "Examples" / "SuspensionPlottingExample.m"
pytestmark = pytest.mark.skipif(not FILE.exists(), reason=f"OpenSus data not present ({FILE}); GPL-3 data are "
                                                          "local only, set SUSPKIN_OPENSUS_DIR")
NUM = r"[-+]?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?"
LINE = re.compile(rf"^geom\.(front|rear)\.right\.points\.(\w+)\s*=\s*\[\s*({NUM})\s+({NUM})\s+({NUM})\s*\];")
ROLE = {"UB": "UBJ", "LB": "LBJ", "OT": "TRO", "IT": "TRI", "UIF": "UF", "UIR": "UR", "LIF": "LF", "LIR": "LR",
        "WC": "WC", "CP": "CP"}


def _points() -> dict[str, dict[str, list[float]]]:
    out: dict[str, dict[str, list[float]]] = {"front": {}, "rear": {}}
    for line in FILE.read_text(encoding="utf-8").splitlines():
        m = LINE.match(line.strip())
        if m and m.group(2) in ROLE:
            x, y, z = (float(v) for v in m.group(3, 4, 5))
            out[m.group(1)][ROLE[m.group(2)]] = [-x, y, z]
    return out


def _doc(axle: str, P: dict[str, list[float]]) -> dict:
    P = dict(P)
    P["SP"] = [P["WC"][0], P["WC"][1] - 50.0, P["WC"][2]]
    steer = {"type": "rack", "axis": [0, 1, 0]} if axle == "front" else {"type": "fixed_toe_link"}
    return {"schema": "suspkin.hardpoints/1", "name": f"OpenSus FSAE {axle} (local, GPL-3, not committed)",
            "axle": axle, "conventions": {"frame": "ISO8855", "units": "mm", "origin": "OpenSus, x flipped"},
            "corners": [{"id": "FL" if axle == "front" else "RL", "side": "left",
                         "topology": {"suspension": "double_wishbone", "steering": steer, "rod": "none",
                                      "damper": "none"},
                         "points": P, "wheel": {"loaded_radius": P["WC"][2] - P["CP"][2]}}]}


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_opensus_corner_builds_assembles_and_sweeps(axle):
    P = _points()[axle]
    assert set(P) == set(ROLE.values()), sorted(P)
    hf = load_hardpoints_dict(_doc(axle, P))
    c = next(iter(hf.corners.values()))
    m = build_corner(c)
    assert m.system.checksum(m.q0, m.p0) < 1e-9
    rep = corner_mobility(m)
    assert rep.ok and rep.numerical_mobility == rep.grubler.mobility
    t = sweep(c, bump=(-25.0, 25.0, 5.0), anti=False)
    assert t.ok


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_opensus_static_caster_and_kpi_equal_the_ball_joint_construction(axle):
    """s02 projected definitions on the LBJ -> UBJ line, by hand: caster = atan2(-dx, dz), KPI = atan2(-dy, dz)."""
    P = _points()[axle]
    hf = load_hardpoints_dict(_doc(axle, P))
    c = next(iter(hf.corners.values()))
    r = sweep(c, bump=(0.0, 0.0, 1.0), anti=False).row(0)
    d = np.subtract(P["UBJ"], P["LBJ"])
    assert abs(r["caster_deg"] - math.degrees(math.atan2(-d[0], d[2]))) < 1e-9
    assert abs(r["kpi_deg"] - math.degrees(math.atan2(-d[1], d[2]))) < 1e-9
