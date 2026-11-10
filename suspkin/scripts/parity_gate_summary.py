"""Gate numbers of the parity phase (docs/build_notes_parity.md). Run from suspkin/: python scripts/parity_gate_summary.py
Every number printed here is also asserted (with its tolerance) by a test in tests/unit/test_parity_*.py."""
from __future__ import annotations

import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(HERE, "tests"), os.path.join(HERE, "tests", "unit")]
os.chdir(HERE)

from suspkin.forces.axle_loads import axle_loads, beam_twist  # noqa: E402
from suspkin.forces.structure import PatchLoad, corner_loads  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.motion import motion_outputs  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.outputs.wheel import contact_point_disc, spin_axis  # noqa: E402
from suspkin.topology.axle import axle_from_dict, build_axle, load_axle, solve_axle  # noqa: E402
from suspkin.topology.forces import point_map  # noqa: E402

EX = os.path.join("data", "examples")


def corner(name):
    return build_corner(next(iter(load_hardpoints(os.path.join(EX, name)).corners.values())))


# 1. Blundell 4.10 as a multilink against ADAMS
import test_parity_loads as TL  # noqa: E402

m = corner("multilink_blundell_4_10_two_arms.yaml")
r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 10000.0), patch="locked"), idealisation="spherical_inline")
pk = lambda p: -r.pickup(p, "spherical_inline").force_N  # noqa: E731
ours = {"F_A31": pk("A2F"), "F_B31": pk("A2R"), "F_E21": pk("A1F"), "F_F21": pk("A1R"), "F_C37": -r.pickup("DC").force_N,
        "F_D34": -r.joint("arm_A2_at_A2O").force_N, "F_G24": -r.joint("arm_A1_ball_joint_at_A1O").force_N,
        "F_H54": -r.joint("toe_link_at_TRO").force_N}
w = max(float(np.abs(ours[k] - np.asarray(v)).max()) for k, v in TL.ADAMS["adams"].items())
print(f"(1) Blundell 4.10 as a multilink vs ADAMS Table 4.14: worst {w:.4f} N; strut {r.spring_force_compression_N:.3f} N")

# 2. MacPherson vs the independent knuckle free body
c = next(iter(load_hardpoints(os.path.join(EX, "macpherson_blundell_2_3_2.yaml")).corners.values()))
mm = build_corner(c)
P = {k: np.asarray(v, float) for k, v in c.points.items()}
F = np.array([400.0, 1500.0, 4000.0])
ref = TL._macpherson_free_body(P, F, mm.system.state(mm.q0).pt("CP"))
rr = corner_loads(mm, mm.q0, PatchLoad(force=tuple(F), fx_brake=F[0], patch="locked"))
u = (P["ST"] - P["SL"]) / np.linalg.norm(P["ST"] - P["SL"])
side = ref["T"] - (ref["T"] @ u) * u
print(f"(2) MacPherson free body: strut {rr.spring_force_compression_N:.3f} N (ref {-ref['T'] @ u:.3f}), side load "
      f"{rr.extras['strut_side_load_N']:.3f} N (ref {np.linalg.norm(side):.3f}), bending at SL "
      f"{rr.extras['strut_bending_moment_SL_Nmm'] / 1000:.2f} N·m, tie rod {rr.member('tie_rod').axial_N:.3f} N "
      f"(ref {ref['N_tie']:.3f})")

# 3. virtual work on every sprung corner topology
worst = 0.0
for name in TL.SPRUNG:
    mo = corner(name)
    f = np.array([-600.0, 900.0, 3000.0])
    for z in (-20.0, 0.0, 15.0):
        pose = solve_pose(mo, wheel_centre_z=z)
        X = mo.system.state(pose.q)
        Pc, _, _ = contact_point_disc(X.pt("WC"), spin_axis(mo, X), mo.loaded_radius)
        vP = point_map(mo.system, pose.q, Pc, [k for k in mo.upright_keys if k in mo.system.points]) @ pose.bump()
        mr = motion_outputs(mo, pose.q, pose.bump()).motion_ratio
        lo = corner_loads(mo, pose.q, PatchLoad(force=tuple(f), fx_brake=f[0]))
        worst = max(worst, abs(lo.spring_force_compression_N - f @ vP / mr) / abs(f @ vP / mr))
print(f"(3) virtual work F_s = f·v_P/MR, 5 corner examples x 3 poses: worst relative {worst:.1e}")

# 4. axle free body (Panhard) and the leaf / beam models
import test_parity_axle_loads as TA  # noqa: E402

am = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_panhard.yaml")))
pose = solve_axle(am, heave_mm=-10.0, roll_deg=-2.0)
ld = TA._loads()
ra = axle_loads(am, pose.q, ld)
print(f"(4) Panhard axle loads: {', '.join(f'{x.name} {x.axial_N:.1f}' for x in ra.members)} N; "
      f"equilibrium {max(max(v) for v in ra.equilibrium.values()):.1e}")
from suspkin.topology.stiffness import leaf_rate  # noqa: E402

k = leaf_rate({"span_mm": 1200.0, "width_mm": 60.0, "thickness_mm": 7.0, "extra_full_leaves": 2,
               "graduated_leaves_incl_master": 3})
print(f"(5) leaf rate (L 1200, b 60, t 7, 2 extra full + 3 graduated incl. master): {k.value:.3f} N/mm")
tb = TA._model("twist_beam.yaml", TA._with_beam)
p0 = solve_axle(tb)
_, rr_ = beam_twist(tb, p0.q, p0.qd["roll"])
print(f"(6) twist beam: K_t {tb.notes['beam_torsion'].value / 1e6:.3f} kN·m/rad; dθ/dφ {rr_ * -tb.track_wc:.5f}")

# 7. ARB on a solid axle
from suspkin.arb.kinematics import axle_level_arb  # noqa: E402
from suspkin.arb.model import ARBSpec, BarStiffness  # noqa: E402

X = am.system.all_points(am.q0)
D = X["SS_L"] + np.array([150.0, 0.0, 0.0])
sp = ARBSpec("u_bar", D, D + [0.0, 0.0, 150.0], D + [150.0, 0.0, 150.0], D + [150.0, -300.0, 150.0],
             BarStiffness(1e6, "t"), "axle")
a0 = axle_level_arb(sp, am, solve_axle(am))
print(f"(7) solid-axle bar: dθ_tw/dφ {a0['twist_per_roll']:.9f} (closed form 2 y_D / r = {2 * D[1] / 150.0:.9f})")

# 8. instant kingpin of Blundell as a multilink vs the double wishbone
from conftest import BLUNDELL_YAML  # noqa: E402

from suspkin.topology.multilink import instant_kingpin  # noqa: E402

dw = build_corner(load_hardpoints(BLUNDELL_YAML).corners["FL"])
wk = 0.0
for z in (-40.0, -20.0, 0.0, 20.0, 40.0):
    pm, pd = solve_pose(m, wheel_centre_z=z), solve_pose(dw, wheel_centre_z=z)
    ik, wd = instant_kingpin(m, pm.q), pd.wheel()
    wk = max(wk, abs(ik["instant_caster_deg"] - wd.caster_deg), abs(ik["instant_kpi_deg"] - wd.kpi_deg))
print(f"(8) instant kingpin (Blundell multilink) vs LBJ-UBJ of the double wishbone, ±40 mm: worst {wk:.1e} deg")

# 9. axle end in the vehicle
from suspkin.vehicle.axle_end import axle_end_pose  # noqa: E402

e = axle_end_pose(am, roll_deg=2.0)
h = axle_end_pose(am, heave_mm=15.0)
print(f"(9) Panhard axle as a vehicle end: body roll 2° → axle roll {e.outputs['axle_roll_deg']:.5f}°, RC "
      f"{e.outputs['roll_centre_z_mm']:.2f} mm; body heave +15 → axle heave {h.outputs['heave_mm']:.6f} mm")
_ = (math, yaml, axle_from_dict)
