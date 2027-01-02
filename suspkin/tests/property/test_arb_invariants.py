"""Anti-roll bar invariants on random front corners with the generic car's U-bar on the rocker.

* the exact lever rate dθ/dz_W equals a central difference of the closed-form lever angle over solved poses;
* virtual work: the drop-link force on the rocker times the drop-link end's velocity equals −K θ_tw dθ_L/dz_W;
* the corner load solve with the drop-link force: the locked spring carries (F·v_P + f_D·v_D)/MR (virtual work of
  the whole corner with the bar as a known load).
"""
from __future__ import annotations

import warnings

import numpy as np
import pytest

import property_cars as G
from suspkin.arb.kinematics import bump_column, lever_state
from suspkin.arb.loads import drop_link_point_load
from suspkin.arb.model import BarStiffness, load_arb
from suspkin.forces import PatchLoad, corner_loads
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose

SPEC = load_arb(G.DATA / "examples" / "generic_fs_car" / "dynamics" / "arb_front.yaml").with_stiffness(
    BarStiffness(50000.0, "test"))


@pytest.mark.parametrize("key,index", G.corner_cases(("dw_pushrod",), n=max(3, G.N_EXAMPLES)))
def test_lever_rate_virtual_work_and_loads(key, index):
    m = G.cached_corner(key, index).model
    rng = np.random.default_rng([G.SEED, 37, index])
    for z in (-10.0, 0.0, 12.0):
        p = solve_pose(m, wheel_centre_z=z)
        col, _ = bump_column(m, p)
        st = lever_state(SPEC, m, p.q, col)
        assert st.ok
        h = 1e-3
        fd = (lever_state(SPEC, m, solve_pose(m, wheel_centre_z=z + h).q).theta
              - lever_state(SPEC, m, solve_pose(m, wheel_centre_z=z - h).q).theta) / (2 * h)
        assert st.rate == pytest.approx(fd, rel=1e-6)
        theta_other = float(rng.uniform(-0.03, 0.03))
        pl, info = drop_link_point_load(SPEC, m, p.q, theta_other, "left")
        work = float(np.asarray(pl.force) @ st.v_D)
        assert work == pytest.approx(-SPEC.stiffness.k_Nmm_per_rad * info["twist"] * st.rate, rel=1e-9, abs=1e-12)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            res = corner_loads(m, p.q, PatchLoad(force=(0.0, float(rng.uniform(-1500, 1500)), 3000.0)),
                               point_loads=[pl])
        assert res.ok
        mo = motion_outputs(m, p.q, p.bump(), p.qdd)
        vP = p.twist().velocity_at(np.asarray(res.applied["patch_point_mm"]))
        expect = (np.asarray(res.applied["patch_force_N"]) @ vP + work) / mo.motion_ratio
        assert res.spring_force_compression_N == pytest.approx(expect, rel=1e-9)
