"""Print the headline verification numbers of phase 1a (every number in build_notes_phase1a.md comes
from here or from a test). Run from suspkin/:  python scripts/verification_summary.py"""
import math
import os
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs import projected_camber_change, projected_toe_change, wheel_outputs  # noqa: E402
from suspkin.solver.oracle import corner_oracle  # noqa: E402
from suspkin.solver.velocity import velocity  # noqa: E402

BL = os.path.join(ROOT, "data", "reference", "blundell_4_10_front_left.yaml")
PR = os.path.join(ROOT, "data", "reference", "illustrative_pushrod_corner.yaml")
cases = {c["id"]: c for c in yaml.safe_load(open(os.path.join(ROOT, "tests", "reference", "testcases",
                                                              "part2.yaml"), encoding="utf-8"))["cases"]}
BOOK = {"C": "RD", "D": "UBJ", "G": "LBJ", "H": "TRO", "P": "CP", "K": "SP", "L": "WC"}

m = build_corner(load_hardpoints(BL).corners["FL"], drivers=("damper_length",))
res = m.sweep(-100.0, 0.0, stops=list(np.linspace(-100, 0, 21)), damper_length=1.0)
pt = res.at(-100.0)
P = m.system.all_points(pt.q)
exp = cases["TC-BLU-01"]["expected"]["points_final"]
dev = {b: np.abs(P[k] - [0, 0, 265] - np.array(exp[b])) for b, k in BOOK.items()}
print(f"TC-BLU-01 sweep status {res.status.value}, Newton iterations per 5 mm step {sorted({p.iterations for p in res.points[1:]})}")
print("TC-BLU-01 max |position - ADAMS| per point (mm):", {b: round(float(d.max()), 5) for b, d in dev.items()})
allmax = max(float(d.max()) for d in dev.values())
dev["C"][2] = 0
print(f"  overall max {allmax:.5f} mm (C_z); all other coordinates max {max(float(d.max()) for d in dev.values()):.5f} mm")
a0, a = wheel_outputs(m, m.q0).spin_axis, wheel_outputs(m, pt.q).spin_axis
w = wheel_outputs(m, pt.q)
print(f"  toe change (book, projected) {math.degrees(projected_toe_change(a0, a)):+.5f} deg  [book +1.802]")
print(f"  camber change (book, projected) {math.degrees(projected_camber_change(a0, a)):+.5f} deg  [book -2.382]")
print(f"  camber 3-D (s02) {w.camber_deg:+.5f} deg, toe 3-D {w.toe_deg:+.5f} deg")
print(f"  max link checksum over the sweep {max(p.checksum for p in res.points):.2e} mm")

mv = build_corner(load_hardpoints(BL).corners["FL"], drivers=("contact_point_z",))
qd = 3366.0 * velocity(mv.system, mv.q0, mv.p0, {"drv:contact_point_z": 1.0})
V = mv.system.velocity_state(qd)
e2 = cases["TC-BLU-02"]["expected"]
rel = {k: float(np.abs(V.pt(BOOK[k[2]]) - e2[k]).max() / np.abs(e2[k]).max()) for k in ("V_C", "V_D", "V_G", "V_H", "V_P")}
print("TC-BLU-02 max |V - ADAMS| / max|V_ADAMS| per point:", {k: f"{v:.1e}" for k, v in rel.items()})
print(f"  damper speed {abs(V.sc('s_d')):.3f} mm/s [ADAMS-derived 1988.91]")

mo = build_corner(load_hardpoints(PR).corners["FL"], drivers=("lower_ball_joint_z", "rack_travel"))
z0 = mo.design_driver_values["lower_ball_joint_z"]
sw = mo.sweep(-40.0, 30.0, stops=list(np.arange(-40.0, 31.0, 10.0)), lower_ball_joint_z=1.0)
print(f"oracle vs Newton (s06 corner, z_LBJ -40..+30): {max(np.abs(corner_oracle(mo, z0 + p.s).q - p.q).max() for p in sw.stops):.1e} mm")
mp = build_corner(load_hardpoints(PR).corners["FL"])
print(f"s06 corner n={mp.system.n} m_kin={mp.system.m_kinematic} f={mp.mobility}")
r = mp.sweep(0.0, 60.0, wheel_centre_z=1.0)
print(f"s06 corner bump sweep: {r.status.value} at z = {r.s_reached:.4f} mm")
