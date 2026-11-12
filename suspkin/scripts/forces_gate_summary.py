"""Print the forces gate values quoted in docs/build_notes_forces.md (suspkin.forces, s09).

Run from suspkin/:  python scripts/forces_gate_summary.py
"""
from __future__ import annotations

import math
import sys
import warnings
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.forces import NonUniqueLoadsWarning, PatchLoad, build_structure, corner_loads  # noqa: E402
from suspkin.forces.rollcentre import (HalfVehicle, force_roll_centre, gerrard_force_ratio,  # noqa: E402
                                       gerrard_jacking_eq15, gerrard_roll_gain_eq5, morse_starkey,
                                       wheel_force_state)
from suspkin.forces.structure import TorqueReaction, generalised_force, solve_multipliers, upright_wrench  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.axle import heave_roll_centre  # noqa: E402
from suspkin.outputs.motion import motion_outputs  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.solver.newton import solve_position  # noqa: E402

BLU = ROOT / "data" / "reference" / "blundell_4_10_front_left.yaml"
GER = ROOT / "data" / "reference" / "gerrard_matched_corner.yaml"
ULM = {"ULM019 front": (ROOT / "data" / "ulm019_front.yaml", "FL"), "ULM019 rear": (ROOT / "data" / "ulm019_rear.yaml",
                                                                                    "RL")}
ADAMS = yaml.safe_load((ROOT / "tests" / "reference" / "blundell_4_10_adams_loads.yaml").read_text(encoding="utf-8"))


def blundell_gate() -> None:
    m = build_corner(load_hardpoints(BLU).corners["FL"])
    r = corner_loads(m, m.q0, PatchLoad(force=(0, 0, 10000.0), patch="locked"), idealisation="spherical_inline")
    pk = lambda p: -r.pickup(p, "spherical_inline").force_N  # noqa: E731
    ours = {"F_A31": pk("UF"), "F_B31": pk("UR"), "F_E21": pk("LF"), "F_F21": pk("LR"),
            "F_C37": r.joint("spring_damper_lower").force_N, "F_D34": -r.joint("upper_ball_joint").force_N,
            "F_G24": -r.joint("lower_ball_joint").force_N, "F_H54": -r.joint("toe_link_outer").force_N}
    print("Blundell §4.10, 10 kN at P, ADAMS column (Table 4.14):")
    worst = 0.0
    for k, ref in ADAMS["adams"].items():
        e = float(np.abs(ours[k] - np.asarray(ref)).max())
        worst = max(worst, e)
        print(f"  {k}: ours {np.array2string(ours[k], precision=3)}  ADAMS {ref}  max |diff| {e:.4f} N")
    print(f"  worst {worst:.4f} N; strut {r.spring_force_compression_N:.3f} N; ratio "
          f"{10000 / r.spring_force_compression_N:.6f}; cond {r.cond:.2f}; status {r.status.value}")
    t = corner_loads(m, m.q0, PatchLoad(force=(0, 0, 10000.0), patch="locked"))
    s = ADAMS["s09_truss"]
    e = max(float(np.abs(-t.pickup(p).force_N - np.asarray(s[k])).max())
            for k, p in (("F_A31", "UF"), ("F_B31", "UR"), ("F_E21", "LF"), ("F_F21", "LR")))
    print(f"  truss split vs s09: max |diff| {e:.2e} N")
    with warnings.catch_warnings(record=True) as W:
        warnings.simplefilter("always")
        rr = corner_loads(m, m.q0, PatchLoad(force=(0, 0, 10000.0), patch="locked"), arm_model="rigid")
    print(f"  rigid two-spherical arms: rank {rr.rank} of {rr.n_rows} rows, warnings "
          f"{sum(isinstance(w.message, NonUniqueLoadsWarning) for w in W)}, redundant rows {rr.redundant_rows}")
    d = max(float(np.abs(rr.joint(j).force_N - t.joint(j).force_N).max()) for j in
            ("lower_ball_joint", "upper_ball_joint", "toe_link_outer", "spring_damper_lower"))
    print(f"  ball-joint, toe-link and strut loads rigid vs truss: max |diff| {d:.2e} N")


def virtual_work_and_fd() -> None:
    corners = {"Blundell": (BLU, "FL"), **ULM}
    for name, (f, cid) in corners.items():
        m = build_corner(load_hardpoints(f).corners[cid])
        vw = 0.0
        for z in (-20.0, -10.0, 0.0, 10.0, 25.0):
            p = solve_pose(m, wheel_centre_z=z)
            mr = motion_outputs(m, p.q, p.bump()).motion_ratio
            vP = p.twist().velocity_at(p.wheel().contact_point)
            for F in ((0.0, 0.0, 1000.0), (-400.0, 700.0, 1500.0)):
                r = corner_loads(m, p.q, PatchLoad(force=F, fx_brake=F[0]), kappa_design=math.inf)
                vw = max(vw, abs(r.spring_force_compression_N / (np.dot(F, vP) / mr) - 1))
        trav = {"wheel_centre_z": 12.0, **({"rack_travel": 7.0} if "rack_travel" in m.drivers else {})}
        p = solve_pose(m, **trav)
        S = build_structure(m, p.q)
        Q = generalised_force(S, upright_wrench(S, PatchLoad(force=(-600.0, 900.0, 2500.0), moment=(0, 2e4, 1e4)),
                                                TorqueReaction()))
        sol = solve_multipliers(S, Q)
        fd = 0.0
        for mb in S.members:
            qs = []
            for sg in (1, -1):
                pp = dict(S.p)
                pp[f"L:{mb.i}-{mb.j}"] += sg * 1e-4
                qs.append(solve_position(S.system, S.q, pp).q)
            n_fd = float(Q @ (qs[0] - qs[1]) / 2e-4)
            fd = max(fd, abs(n_fd - sol.lam[S.rows[mb.name][0]]) / np.abs(sol.lam).max())
        rng = np.random.default_rng(7)
        eqw = 0.0
        for _ in range(6):
            tr = {"wheel_centre_z": rng.uniform(-20, 25), **({"rack_travel": rng.uniform(-15, 15)}
                                                             if "rack_travel" in m.drivers else {})}
            p = solve_pose(m, **tr)
            F = rng.uniform(-3000, 3000, 3)
            ld = PatchLoad(force=tuple(F), moment=tuple(rng.uniform(-2e5, 2e5, 3)), fx_brake=0.4 * F[0],
                           body_force=tuple(rng.uniform(-300, 300, 3)))
            for side in ("left", "right"):
                r = corner_loads(m, p.q, ld, side=side, kappa_design=math.inf)
                eqw = max(eqw, max(max(v) for v in r.equilibrium.values()))
        print(f"{name}: virtual work max rel error {vw:.1e}; FD virtual displacement max error {fd:.1e} of the "
              f"largest member force; worst body equilibrium residual {eqw:.1e} (12 random poses/wrenches)")


def rollcentre_gates() -> None:
    m = build_corner(load_hardpoints(BLU).corners["FL"])
    L, R = (wheel_force_state(m, solve_pose(m), s) for s in ("left", "right"))
    f = force_roll_centre(L, R, 200.0, 800.0)
    print(f"Blundell FBRC (200:800 split): 3-D {f.h_link_loads:.4f}, moment {f.h_moment:.4f}, Dixon {f.h_dixon:.4f}, "
          f"KRC {heave_roll_centre(m).krc.z:.4f} mm")
    u = build_corner(load_hardpoints(ULM["ULM019 front"][0]).corners["FL"])
    hv = HalfVehicle(133.1, 250.0, 61.29, 19.5)
    gaps = [(a, morse_starkey(u, hv, a)) for a in (0.01, 0.5, 1.0, 1.5)]
    print("ULM019 front |FBRC − KRC| vs a_y: " + ", ".join(f"{a:g} g {abs(s.fbrc.h_moment - s.fbrc.krc_z):.4f} mm"
                                                           for a, s in gaps))
    hf = load_hardpoints(GER)
    g = build_corner(hf.corners["FL"])
    k = float(hf.vehicle_value("spring_rate_N_per_mm"))
    out = []
    for a in (0.1, 0.25, 0.5, 1.0):
        b = 0.14 * a * 750.0
        n = gerrard_force_ratio(a, 650.0, 1500.0)
        Fo, Fi = n * 9810 * a / (1 + n), 9810 * a / (1 + n)
        Lw = wheel_force_state(g, solve_pose(g, wheel_centre_z=-b), "left", "plate")
        Rw = wheel_force_state(g, solve_pose(g, wheel_centre_z=b), "right", "plate")
        fj = force_roll_centre(Lw, Rw, Fi, Fo).jacking_axle
        out.append(f"{a:g} g {fj:.1f} N / eq15 {gerrard_jacking_eq15(1000, a, .65, .15, 1.5, .14, .5):.1f} N")
    print("Gerrard-matched corner, link-load jacking vs eq 15 (RCH 150, RCM 0.5, G 0.14): " + "; ".join(out))
    p = solve_pose(g)
    mo = motion_outputs(g, p.q, p.bump(), p.qdd)
    K = k * mo.motion_ratio ** 2 + 0.5 * 9810 / mo.motion_ratio * mo.dmr_dz_per_mm
    s = morse_starkey(g, HalfVehicle(1000.0, 650.0, k, update_cg=False, bracket="plate"), 0.1, tol=1e-9)
    G = math.radians(s.roll_deg) / 0.1
    print(f"  roll gain {G:.6f} rad/g; eq 5 with 2mg and K_eff {K:.4f} N/mm: {gerrard_roll_gain_eq5(1000, .65, .15, 1.5, K * 1e3):.6f};"
          f" with the printed 4mg: {2 * gerrard_roll_gain_eq5(1000, .65, .15, 1.5, K * 1e3):.6f}")


if __name__ == "__main__":
    blundell_gate()
    virtual_work_and_fd()
    rollcentre_gates()
