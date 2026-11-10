"""Anti-roll bars on any topology's moving body (docs/build_notes_parity.md §4): a MacPherson lower arm or strut, a
multilink A-arm, a trailing arm, a solid axle, or any three named points ('points:A,B,C', the generic drop-link
attachment).

References: the exact lever rate (velocity column) against a central difference of the closed-form lever angle; a
solid axle with a vertical drop link on a horizontal lever: dθ_tw/dφ = 2 y_D / r at design (small-angle geometry),
no twist in heave, K_φ = K (dθ_tw/dφ)² against a central difference of the solved twist; loads with the drop-link
force by virtual work (F_s MR = f·v_P + f_D·v_D); an attachment the topology lacks is refused by name.
"""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
from conftest import ROOT

from suspkin.arb.kinematics import axle_level_arb, lever_state
from suspkin.arb.model import ARBSpec, BarStiffness
from suspkin.forces.structure import PatchLoad, PointLoad, corner_loads
from suspkin.model import build_corner, load_hardpoints
from suspkin.model.corner import TopologyNotSupported
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.topology.axle import build_axle, load_axle, solve_axle

EX = os.path.join(ROOT, "data", "examples")


def _model(name):
    return build_corner(next(iter(load_hardpoints(os.path.join(EX, name)).corners.values())))


def _spec(D, attach, lever=150.0):
    D = np.asarray(D, float)
    return ARBSpec("u_bar", D, D + [0.0, 0.0, 120.0], D + [-lever, 0.0, 120.0], D + [-lever, -300.0, 120.0],
                   BarStiffness(8e5, "test"), attach)


CASES = [
    ("macpherson_blundell_2_3_2.yaml", "lower_arm", lambda X: 0.6 * X["LBJ"] + 0.2 * (X["LF"] + X["LR"])),
    ("macpherson_blundell_2_3_2.yaml", "strut", lambda X: X["SL"] + [0.0, -40.0, 0.0]),
    ("multilink_four_link.yaml", "arm_A1", lambda X: 0.6 * X["A1O"] + 0.2 * (X["A1F"] + X["A1R"])),
    ("trailing_arm_dixon.yaml", "arm", lambda X: 0.5 * (X["WC"] + 0.5 * (X["P1"] + X["P2"]))),
    ("macpherson_blundell_2_3_2.yaml", "points:LBJ,LF,LR", lambda X: 0.5 * X["LBJ"] + 0.25 * (X["LF"] + X["LR"])),
]


@pytest.mark.parametrize("name,attach,where", CASES)
def test_lever_rate_equals_a_central_difference_on_every_topology(name, attach, where):
    m = _model(name)
    spec = _spec(where(m.system.all_points(m.q0)), attach)
    for z in (-15.0, 0.0, 12.0):
        p = solve_pose(m, wheel_centre_z=z)
        st = lever_state(spec, m, p.q, p.bump())
        assert st.ok
        h = 1e-3
        tp = lever_state(spec, m, solve_pose(m, wheel_centre_z=z + h).q).theta
        tm = lever_state(spec, m, solve_pose(m, wheel_centre_z=z - h).q).theta
        assert st.rate == pytest.approx((tp - tm) / (2 * h), rel=1e-6, abs=1e-10)


def test_solid_axle_bar_closed_form_heave_and_roll():
    m = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_panhard.yaml")))
    X = m.system.all_points(m.q0)
    D = X["SS_L"] + np.array([150.0, 0.0, 0.0])
    r = 150.0
    spec = ARBSpec("u_bar", D, D + [0.0, 0.0, 150.0], D + [r, 0.0, 150.0], D + [r, -300.0, 150.0],
                   BarStiffness(1e6, "test"), "axle")
    a0 = axle_level_arb(spec, m, solve_axle(m))
    assert a0["twist_per_roll"] == pytest.approx(2.0 * D[1] / r, rel=1e-9)
    assert abs(a0["twist_per_heave_rad_per_mm"]) < 1e-12
    h = 0.01
    tp = axle_level_arb(spec, m, solve_axle(m, roll_deg=h))["twist_rad"]
    tm = axle_level_arb(spec, m, solve_axle(m, roll_deg=-h))["twist_rad"]
    fd = (tp - tm) / (2 * math.radians(h))
    assert a0["twist_per_roll"] == pytest.approx(fd, rel=1e-6)
    assert a0["k_phi_Nmm_per_rad"] == pytest.approx(1e6 * fd ** 2, rel=1e-5)
    assert abs(axle_level_arb(spec, m, solve_axle(m, heave_mm=15.0))["twist_rad"]) < 1e-4


def test_macpherson_loads_with_a_drop_link_on_the_lower_arm_by_virtual_work():
    """A known drop-link force f_D at D on the lower arm: the locked strut carries F_s with
    F_s MR = f·v_P + f_D·v_D (v_D the drop-link point's velocity per unit bump, from the lever state)."""
    from suspkin.outputs.wheel import contact_point_disc, spin_axis
    from suspkin.topology.forces import point_map
    m = _model("macpherson_blundell_2_3_2.yaml")
    spec = _spec(CASES[0][2](m.system.all_points(m.q0)), "lower_arm")
    p = solve_pose(m, wheel_centre_z=8.0)
    st = lever_state(spec, m, p.q, p.bump())
    fD = 700.0 * st.u
    f = np.array([0.0, 600.0, 3000.0])
    pl = PointLoad("ARB_D", "lower_arm", st.D, fD, "arb_drop_link", 700.0, st.L)
    r = corner_loads(m, p.q, PatchLoad(force=tuple(f)), point_loads=[pl])
    assert r.ok, r.message
    X = m.system.state(p.q)
    Pc, _, _ = contact_point_disc(X.pt("WC"), spin_axis(m, X), m.loaded_radius)
    vP = point_map(m.system, p.q, Pc, [k for k in m.upright_keys if k in m.system.points]) @ p.bump()
    mr = motion_outputs(m, p.q, p.bump()).motion_ratio
    assert r.spring_force_compression_N * mr == pytest.approx(f @ vP + fD @ st.v_D, rel=1e-9)
    assert r.member("arb_drop_link").axial_N == 700.0


def test_attachment_the_topology_lacks_is_refused_by_name():
    m = _model("macpherson_blundell_2_3_2.yaml")
    spec = _spec(m.system.all_points(m.q0)["LBJ"], "upper_wishbone")
    with pytest.raises(TopologyNotSupported, match="lower_arm"):
        lever_state(spec, m, m.q0)
