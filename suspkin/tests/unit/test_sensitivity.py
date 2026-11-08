"""s07 hardpoint sensitivities (design parameter set) against central differences of full re-solves."""
import os

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, ROOT

from suspkin.model import build_corner, load_hardpoints
from suspkin.sensitivity import OUTPUTS, hardpoint_sensitivity, sensitivity_by_resolve
from suspkin.status import Status

ULM_FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")


@pytest.mark.parametrize("case", ["blundell", "ulm019_front"])
def test_sensitivity_matches_resolves(case):
    path, cid = (BLUNDELL_YAML, "FL") if case == "blundell" else (ULM_FRONT, "FL")
    m = build_corner(load_hardpoints(path).corners[cid])
    outs = ("toe_deg", "camber_deg", "kpi_deg", "trail_mm", "bump_steer_deg_per_m", "bump_camber_deg_per_m",
            "swing_arm_slope", "motion_ratio")
    pts = ["TRI", "LF", "UR", "TRO", "WC"] + (["PI", "RD"] if case != "blundell" else ["RD", "DC"])
    s = hardpoint_sensitivity(m, outs, points=pts, wheel_centre_z=20.0)
    assert s.status is Status.OK and np.isfinite(s.cond_scaled)
    for i, o in enumerate(outs):
        row = np.abs(s.matrix[i]).max()
        for j, lab in enumerate(s.labels):
            k, c = lab.split(".")
            fd = sensitivity_by_resolve(m, o, k, "xyz".index(c), h=1e-2, wheel_centre_z=20.0)
            assert abs(s.matrix[i, j] - fd) <= 1e-6 * row + 1e-12, (o, lab, s.matrix[i, j], fd)


def test_sensitivity_v_shape_step_study():
    """s07 step study: the implicit value does not depend on the explicit-difference step eps."""
    m = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
    vals = [hardpoint_sensitivity(m, ("toe_deg",), points=["TRI"], eps=e, wheel_centre_z=20.0).get("toe_deg", "TRI")
            for e in (1e-2, 1e-3, 1e-4)]
    assert np.abs(vals[0] - vals[2]).max() < 1e-9 and np.abs(vals[1] - vals[2]).max() < 1e-9


def test_sensitivity_failure_is_a_status():
    m = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
    s = hardpoint_sensitivity(m, ("toe_deg",), points=["TRI"], wheel_centre_z=5000.0)
    assert s.status is not Status.OK and np.isnan(s.matrix).all()
    assert set(OUTPUTS) >= {"toe_deg", "motion_ratio", "bump_steer_deg_per_m"}
