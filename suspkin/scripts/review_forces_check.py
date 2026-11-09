"""Independent check of the suspkin.forces headline numbers (review of branch suspkin/forces).

Does NOT import suspkin.forces. The kinematics (solved point positions) come from suspkin's pose solver, which was
reviewed in phases 1-3; the statics are written here from scratch in a different formulation from the code's
transposed-Jacobian multiplier solve:

* upright: 6 rigid-body equations (force and moment) in 6 unknowns: the two lower-leg forces (the lower arm is a
  2-leg truss meeting at LBJ), the 3 components of the upper ball-joint force and the tie-rod / toe-link force;
* upper arm: moment balance about its pivot axis UF-UR gives the pushrod force; the truss bracket at PO (PO braced to
  UF, UR, UBJ, s09) and node UBJ then give the upper-leg forces;
* rocker: moment balance about RA1-RA2 gives the damper force.

Tyre loads are recomputed from s05 (rigid-body longitudinal transfer, s05 lateral split) with the team estimates.
Blundell §4.10 is checked from the s09 table coordinates alone (no suspkin at all).

Run from suspkin/:  python scripts/review_forces_check.py
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402

G = 9.81


def u(a, b):
    d = np.asarray(b, float) - np.asarray(a, float)
    return d / np.linalg.norm(d)


def axis_moment(r, f, a, b):
    """Moment of force f at r about the axis through a and b."""
    e = u(a, b)
    return float(e @ np.cross(np.asarray(r) - a, f))


def statics(P, patch, F, wc=None, Fb=np.zeros(3), damper_on="rocker", M=np.zeros(3)):
    """Independent statics. P: dict of points (vehicle frame, left template). F at ``patch`` (rigid on the
    upright: outboard brake / no free-rolling Fx); Fb at ``wc``. Returns axial forces (tension +)."""
    LBJ, UBJ, TRO = P["LBJ"], P["UBJ"], P["TRO"]
    cols = []
    # unknowns: N_LF, N_LR, Fubj_x, Fubj_y, Fubj_z, N_tie  (force ON the upright)
    dirs = [(LBJ, u(LBJ, P["LF"])), (LBJ, u(LBJ, P["LR"])), (UBJ, np.eye(3)[0]), (UBJ, np.eye(3)[1]),
            (UBJ, np.eye(3)[2]), (TRO, u(TRO, P["TRI"]))]
    for r, d in dirs:
        cols.append(np.concatenate([d, np.cross(r, d)]))
    A = np.array(cols).T
    ext_f = F + Fb
    ext_m = np.cross(patch, F) + (np.cross(wc, Fb) if wc is not None else 0.0) + M
    x = np.linalg.solve(A, -np.concatenate([ext_f, ext_m]))
    N_LF, N_LR, N_tie = x[0], x[1], x[5]
    Fubj = x[2:5]                                  # on the upright from the upper arm
    out = {"lower_front_leg": N_LF, "lower_rear_leg": N_LR, "tie": N_tie, "F_ubj": Fubj,
           "F_lbj": N_LF * u(LBJ, P["LF"]) + N_LR * u(LBJ, P["LR"])}
    fa = -Fubj                                     # upright on the upper arm
    if damper_on == "rocker":
        PO, PI = P["PO"], P["PI"]
        # upper arm about UF-UR: fa at UBJ + N_push u(PO->PI) at PO = 0
        m_bj = axis_moment(UBJ, fa, P["UF"], P["UR"])
        m_unit = axis_moment(PO, u(PO, PI), P["UF"], P["UR"])
        N_push = -m_bj / m_unit
        rod_f, rod_pt, rod_dir = N_push, PO, u(PO, PI)
        # rocker about RA1-RA2: pushrod on rocker at PI = N_push u(PI->PO); damper on rocker at RD = N_d u(RD->DC)
        m1 = axis_moment(PI, N_push * u(PI, PO), P["RA1"], P["RA2"])
        m2 = axis_moment(P["RD"], u(P["RD"], P["DC"]), P["RA1"], P["RA2"])
        out["pushrod"] = N_push
        out["damper"] = -m1 / m2
    else:                                          # damper on the upper arm (Blundell)
        RD = P["RD"]
        m_bj = axis_moment(UBJ, fa, P["UF"], P["UR"])
        m_unit = axis_moment(RD, u(RD, P["DC"]), P["UF"], P["UR"])
        N_d = -m_bj / m_unit
        out["damper"] = N_d
        rod_f, rod_pt, rod_dir = N_d, RD, u(RD, P["DC"])
    # bracket node (PO or RD): rod + 3 bracket members = 0
    B = np.array([u(rod_pt, P[k]) for k in ("UF", "UR", "UBJ")]).T
    nb = np.linalg.solve(B, -rod_f * rod_dir)
    out["bracket"] = dict(zip(("UF", "UR", "UBJ"), nb))
    # node UBJ: fa (upright on the pin) + bracket(UBJ->rodpt) + legs = 0
    C = np.array([u(UBJ, P["UF"]), u(UBJ, P["UR"])]).T
    rhs = -(fa + nb[2] * u(UBJ, rod_pt))
    legs, res, *_ = np.linalg.lstsq(C, rhs, rcond=None)
    out["upper_front_leg"], out["upper_rear_leg"] = legs
    out["ubj_node_residual"] = float(np.linalg.norm(C @ legs - rhs))
    return out


# ----------------------------------------------------------------------------------------------- Blundell 4.10
def blundell():
    p = {"UF": (103, 350, 142), "UR": (-127, 350, 128), "RD": (-12, 491, 104), "UBJ": (-12, 589, 127),
         "LF": (122, 345, -80), "LR": (-108, 345, -80), "LBJ": (7, 620, -89), "TRO": (-156, 545, 178),
         "DC": (-15, 500, 540), "TRI": (-156, 317, 186), "CP": (0, 678, -265)}
    P = {k: np.array(v, float) for k, v in p.items()}
    r = statics(P, P["CP"], np.array([0, 0, 10000.0]), damper_on="upper")
    # ADAMS Table 4.14 (notes B5): F_C37 = force at C on strut from upper arm... compare magnitudes / members
    print("Blundell 4.10 (independent, s09 coordinates only)")
    print(f"  strut N_CI {r['damper']:.3f} N (s09 -16923.847); tie rod N_HJ {r['tie']:.3f} (s09 +439.824)")
    print(f"  N_GE {r['lower_front_leg']:.3f} (1576.637), N_GF {r['lower_rear_leg']:.3f} (3022.276)")
    print(f"  N_DA {r['upper_front_leg']:.3f} (-22746.888), N_DB {r['upper_rear_leg']:.3f} (-23996.507)")
    print(f"  F_D34 = -F_ubj(on upright) -> on arm from upright {-r['F_ubj']} (ADAMS -557.482, -4680.49, 10154.2)")
    print(f"  F_G24 {-r['F_lbj']} (ADAMS 557.482, 4240.93, -138.794)")
    print(f"  brackets CA {r['bracket']['UF']:.3f} (24332.415) CB {r['bracket']['UR']:.3f} (24210.614) "
          f"CD {r['bracket']['UBJ']:.3f} (38424.057)")
    return r


# ----------------------------------------------------------------------------------------------- ULM019
def disc_patch(C, a, R):
    n = np.array([0.0, 0.0, 1.0])
    d = n - (n @ a) * a
    return C - R * d / np.linalg.norm(d)


def ulm_points(model, bump, rack):
    trav = {"wheel_centre_z": bump}
    if "rack_travel" in model.drivers:
        trav["rack_travel"] = rack
    pose = solve_pose(model, **trav)
    assert pose.ok, (bump, rack, pose.status)
    P = {k: np.asarray(v, float) for k, v in model.system.all_points(pose.q).items()}
    a = u(P["WC"], P["SP"])
    return P, disc_patch(P["WC"], a, model.loaded_radius)


def tyre_loads_s05(case, axle, side):
    """Independent s05 tyre loads with the team estimates (380 kg, h 250, 45.3 % front, 19.5 kg unsprung)."""
    m, h, L, ff, mu = 380.0, 250.0, 1549.8, 0.453, 19.5
    W = m * G
    stat = {"front": 0.5 * W * ff, "rear": 0.5 * W * (1 - ff)}
    if case == "pothole":
        fz0 = stat[axle]
        return np.array([-4.27 * fz0, 0.0, 3.32 * fz0]), np.array([0.0, 0.0, -mu * G])
    if case == "braking":
        ax = -1.6
        dl = m * G * ax * h / L
        fz = {"front": 0.5 * (W * ff - dl), "rear": 0.5 * (W * (1 - ff) + dl)}
        fx = {k: ax * fz[k] for k in fz}           # ideal braking: Fx/Fz = a_x on every wheel
        return np.array([fx[axle], 0.0, fz[axle]]), np.array([-mu * G * ax, 0.0, -mu * G])
    raise ValueError(case)


def cornering_s05(models, ay=1.6):
    """s05 lateral transfer (moment balance, gravity term split by roll stiffness), written out here."""
    from suspkin.outputs.axle import heave_roll_centre
    from suspkin.outputs.motion import motion_outputs
    m, h, L, ff, mu, k = 380.0, 250.0, 1549.8, 0.453, 19.5, 61.29
    T, z, K, zu = {}, {}, {}, {}
    for ax, mod in models.items():
        p = solve_pose(mod)
        hr = heave_roll_centre(mod, pose=p)
        mr = motion_outputs(mod, p.q, p.bump()).motion_ratio
        T[ax], z[ax] = hr.track_contact_mm, hr.krc.z
        K[ax] = 0.5 * k * mr ** 2 * T[ax] ** 2
        zu[ax] = float(mod.system.state(p.q).pt("WC")[2])
    ms = m - 4 * mu
    hs = (m * h - 2 * mu * (zu["front"] + zu["rear"])) / ms
    bL = (m * ff - 2 * mu) / ms
    Ws = ms * G
    h2 = hs - z["front"] - (1 - bL) * (z["rear"] - z["front"])
    den = K["front"] + K["rear"] - Ws * h2
    out = {}
    for ax, share, Kx in (("front", bL, K["front"]), ("rear", 1 - bL, K["rear"])):
        dF = ay * (Ws / T[ax] * (h2 * Kx / den + share * z[ax]) + zu[ax] * 2 * mu * G / T[ax])
        st = 0.5 * m * G * (ff if ax == "front" else 1 - ff)
        fy_axle = m * G * ay * (ff if ax == "front" else 1 - ff)
        for sd, sgn in (("L", -1), ("R", 1)):
            fz = st + sgn * dF
            out[ax[0].upper() + sd] = (round(fy_axle * fz / (2 * st)), round(fz))
    return out


def main() -> None:
    blundell()
    hf = {"front": load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml")),
          "rear": load_hardpoints(os.path.join(ROOT, "data", "ulm019_rear.yaml"))}
    mod = {"front": build_corner(hf["front"].corners["FL"]), "rear": build_corner(hf["rear"].corners["RL"])}
    print("\nULM019 cornering 1.6 g tyre loads (Fy, Fz) by s05, written out:", cornering_s05(mod),
          "(report table 2: FL (335, 210), FR (2367, 1479), RL (620, 387), RR (2643, 1652))")
    print("\nULM019 headline numbers (independent statics, truss idealisation)")
    checks = [("front", "pothole", 30, -20, "lower_front_leg", 8820), ("front", "pothole", 30, -20,
              "upper_rear_leg", 6500), ("front", "pothole", -20, 20, "pushrod", -4061),
              ("rear", "pothole", 30, 0, "upper_rear_leg", 9689), ("rear", "pothole", 30, 0, "lower_front_leg", 8926),
              ("rear", "pothole", -20, 0, "pushrod", -5540), ("front", "braking", 0, -20, "tie", -1663)]
    for axle, case, b, rk, item, rep in checks:
        P, patch = ulm_points(mod[axle], b, rk)
        F, Fb = tyre_loads_s05(case, axle, "left")
        r = statics(P, patch, F, P["WC"], Fb)
        print(f"  {axle:5s} {case:8s} bump {b:+3d} rack {rk:+4d} {item:16s} {r[item]:10.1f} N (report {rep:+d}) "
              f"[F = {np.round(F, 1)}, UBJ node residual {r['ubj_node_residual']:.1e}]")
    # envelope maxima over the report grid for the pothole case (independent search)
    print("\n  pothole envelope over bump [-20..30] x rack [-20..20] (front) / rack 0 (rear):")
    for axle in ("front", "rear"):
        best = {}
        for b in (-20, -10, 0, 10, 20, 30):
            for rk in ((-20, -10, 0, 10, 20) if axle == "front" else (0,)):
                P, patch = ulm_points(mod[axle], b, rk)
                F, Fb = tyre_loads_s05("pothole", axle, "left")
                r = statics(P, patch, F, P["WC"], Fb)
                for k in ("lower_front_leg", "upper_rear_leg", "pushrod"):
                    v = r[k] if k != "pushrod" else -r[k]
                    if k not in best or v > best[k][0]:
                        best[k] = (v, b, rk)
        print(f"   {axle}: " + "; ".join(f"{k} {v:.1f} N at bump {b:+d} rack {rk:+d}" for k, (v, b, rk) in best.items()))
    # tie rod toward the toggle, braking at ride height
    print("\n  front tie rod, braking load at ride height, toward the toggle (rack -27.907):")
    F, Fb = tyre_loads_s05("braking", "front", "left")
    for rk in (0.0, -20.0, -25.0, -27.0, -27.5, -27.8, -27.9, -27.905):
        P, patch = ulm_points(mod["front"], 0.0, rk)
        r = statics(P, patch, F, P["WC"], Fb)
        print(f"   rack {rk:8.3f}  N_tie {r['tie']:10.1f} N")
    # outer (right) wheel tie rod at the same lock, cornering 1.6 g outer load, correct mirror
    print("\n  outer wheel (FR) tie rod at template rack +27.9 mm, cornering 1.6 g (inboard Fy on the template):")
    P, patch = ulm_points(mod["front"], 0.0, 27.9)
    # FR cornering tyre load from the report table 2: (0, 2367, 1479) true frame, Fy inboard on the right wheel;
    # on the left template the inboard direction is -y; Mz = -t_p Fy (t_p 10 mm) mirrors to -Mz on the template
    Ft = np.array([0.0, -2366.6, 1479.4])
    r = statics(P, patch, Ft, P["WC"], np.array([0.0, 19.5 * G * 1.6, -19.5 * G]))
    print(f"   without the aligning torque: N_tie {r['tie']:.1f} N")
    r = statics(P, patch, Ft, P["WC"], np.array([0.0, 19.5 * G * 1.6, -19.5 * G]), M=np.array([0.0, 0.0, 23666.0]))
    print(f"   with Mz = -t_p Fy (template +23666 N mm): N_tie {r['tie']:.1f} N (report before review #1: +113 N)")


if __name__ == "__main__":
    main()
