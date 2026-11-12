"""Reviewer's independent topology checks (docs/review_general.md; no suspkin code in the reference solves).

Run from suspkin/:  python scripts/review_general_indep_checks.py

Formulations differ from both suspkin (natural coordinates) and tests/unit/body_solver.py (rotation vector +
translation, least squares):
  * MacPherson: lower-arm angle theta (closed-form LBJ on its circle) + unit quaternion of the knuckle about LBJ,
    solved with scipy.optimize.fsolve (5 unknowns, 5 equations);
  * five-link: ZYX Euler angles + translation of the carrier, fsolve on 5 link lengths + WC height;
  * Panhard solid axle: ZYX Euler angles + translation of the axle, fsolve on 4 link lengths + heave + roll drivers;
    roll centre by finite differences of the solved pose (instant roll axis crossing x = 0).
Camber, toe and contact-point half-track are recomputed here with the reviewer's own formulas.
"""
import math
import sys

import numpy as np
import yaml
from scipy.optimize import fsolve

import os
EX = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data", "examples") + os.sep


def qrot(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def euler(a):
    yaw, pitch, roll = a
    cz, sz, cy, sy, cx, sx = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx


def wheel_angles(WC, SP, left=True):
    """camber (deg, negative top in), toe-in (deg), disc contact point for loaded radius."""
    a = SP - WC
    a = a / np.linalg.norm(a)
    if (a[1] < 0) == left:
        a = -a                                   # outward
    if not left:
        a = a * np.array([1, -1, 1])             # mirror the right wheel to the left template
    cam = math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])))
    toe = math.degrees(math.atan2(a[0], a[1]))
    return cam, toe


def contact(WC, SP, R, left=True):
    a = SP - WC
    a = a / np.linalg.norm(a)
    n = np.array([0, 0, 1.0])
    u = -n + (n @ a) * a
    u /= np.linalg.norm(u)
    return WC + R * u


# ----------------------------------------------------------------------------------------- MacPherson
def macpherson_ref(P, dz_list, rack=0.0, R_L=270.0, rack_axis=np.array([0, 1.0, 0])):
    LF, LR, ST = P["LF"], P["LR"], P["ST"]
    e = (LR - LF) / np.linalg.norm(LR - LF)
    foot = LF + ((P["LBJ"] - LF) @ e) * e
    r0 = P["LBJ"] - foot
    rad = np.linalg.norm(r0)
    u0 = r0 / rad
    v0 = np.cross(e, u0)
    knuckle = {k: P[k] - P["LBJ"] for k in ("TRO", "SL", "WC", "SP")}
    knuckle["SU"] = P["ST"] - P["LBJ"]
    Ltr = np.linalg.norm(P["TRO"] - P["TRI"])

    def pose(x):
        th, q = x[0], x[1:5]
        LBJ = foot + rad * (math.cos(th) * u0 + math.sin(th) * v0)
        R = qrot(q)
        return {"LBJ": LBJ, **{k: LBJ + R @ v for k, v in knuckle.items()}}

    out = []
    x = np.array([0.0, 1.0, 0, 0, 0])
    for dz in dz_list:
        def F(x):
            Q = pose(x)
            ax = Q["SU"] - Q["SL"]
            ax /= np.linalg.norm(ax)
            d = ST - Q["SL"]
            perp = d - (d @ ax) * ax                   # top mount on the strut axis: 3 comps, 2 independent
            # use two components of perp in a frame normal to the axis
            t1 = np.cross(ax, [1.0, 0, 0]); t1 /= np.linalg.norm(t1)
            t2 = np.cross(ax, t1)
            return [perp @ t1, perp @ t2,
                    np.linalg.norm(Q["TRO"] - (P["TRI"] + rack * rack_axis)) - Ltr,
                    np.dot(x[1:5], x[1:5]) - 1.0,
                    Q["WC"][2] - (P["WC"][2] + dz)]
        x, info, ier, msg = fsolve(F, x, xtol=1e-13, full_output=True)
        assert max(abs(np.array(F(x)))) < 1e-9, msg
        Q = pose(x)
        cam, toe = wheel_angles(Q["WC"], Q["SP"])
        CPt = contact(Q["WC"], Q["SP"], R_L)
        out.append((dz, cam, toe, CPt[1], Q))
    return out


def run_macpherson():
    from suspkin.model import build_corner, load_hardpoints
    from suspkin.outputs.pose import solve_pose
    doc = yaml.safe_load(open(EX + "macpherson_blundell_2_3_2.yaml", encoding="utf-8"))
    P = {k: np.array(v, float) for k, v in doc["corners"][0]["points"].items()}
    c = next(iter(load_hardpoints(EX + "macpherson_blundell_2_3_2.yaml").corners.values()))
    m = build_corner(c)
    rows = []
    for rack in (0.0, 15.0):
        ups = macpherson_ref(P, [10, 20, 30, 40, 50, 60, 70, 80], rack=rack)
        dns = macpherson_ref(P, [-10, -20, -30, -40, -50, -60, -70, -80], rack=rack)
        ref0 = macpherson_ref(P, [0.0], rack=rack)[0]
        y0 = contact(P["WC"], P["SP"], 270.0)[1]
        for dz, cam, toe, cy, Q in sorted(dns + [ref0] + ups, key=lambda r: r[0]):
            pose = solve_pose(m, wheel_centre_z=dz, rack_travel=rack)
            w = pose.wheel()
            X = m.system.state(pose.q)
            dpt = max(np.max(np.abs(X.pt(k) - Q[k])) for k in ("LBJ", "TRO", "SL", "WC", "SP"))
            rows.append((rack, dz, cam, w.camber_deg, toe, w.toe_deg, cy - y0, w.half_track_change_mm, dpt))
    return rows


# ----------------------------------------------------------------------------------------- five-link
def fivelink_ref(P, dz_list, R_L=300.0):
    C0 = P["WC"]
    carrier = {k: P[k] - C0 for k in ("L1O", "L2O", "L3O", "L4O", "TRO", "WC", "SP")}
    links = [("L1I", "L1O"), ("L2I", "L2O"), ("L3I", "L3O"), ("L4I", "L4O"), ("TRI", "TRO")]
    L = {o: np.linalg.norm(P[o] - P[i]) for i, o in links}

    def pose(x):
        R = euler(x[:3])
        return {k: C0 + x[3:] + R @ v for k, v in carrier.items()}
    out, x = [], np.zeros(6)
    for dz in dz_list:
        def F(x):
            Q = pose(x)
            return [np.linalg.norm(Q[o] - P[i]) - L[o] for i, o in links] + [Q["WC"][2] - (C0[2] + dz)]
        x, info, ier, msg = fsolve(F, x, xtol=1e-13, full_output=True)
        assert max(abs(np.array(F(x)))) < 1e-8, (dz, msg)
        Q = pose(x)
        cam, toe = wheel_angles(Q["WC"], Q["SP"])
        out.append((dz, cam, toe, contact(Q["WC"], Q["SP"], R_L)[1], Q))
    return out


def run_fivelink():
    from suspkin.model import build_corner, load_hardpoints
    from suspkin.outputs.pose import solve_pose
    doc = yaml.safe_load(open(EX + "multilink_knapczyk_five_rod.yaml", encoding="utf-8"))
    P = {k: np.array(v, float) for k, v in doc["corners"][0]["points"].items()}
    c = next(iter(load_hardpoints(EX + "multilink_knapczyk_five_rod.yaml").corners.values()))
    m = build_corner(c)
    ref = fivelink_ref(P, [-10 * i for i in range(1, 9)])[::-1] + fivelink_ref(P, [0.0]) + \
        fivelink_ref(P, [10 * i for i in range(1, 9)])
    y0 = contact(P["WC"], P["SP"], 300.0)[1]
    rows = []
    for dz, cam, toe, cy, Q in ref:
        pose = solve_pose(m, wheel_centre_z=dz)
        w = pose.wheel()
        X = m.system.state(pose.q)
        dpt = max(np.max(np.abs(X.pt(k) - Q[k])) for k in ("L1O", "L2O", "L3O", "L4O", "TRO", "WC", "SP"))
        rows.append((0.0, dz, cam, w.camber_deg, toe, w.toe_deg, cy - y0, w.half_track_change_mm, dpt))
    return rows


# ----------------------------------------------------------------------------------------- Panhard axle
def panhard_ref(P, targets, R_L=300.0):
    C0 = 0.5 * (P["WC_L"] + P["WC_R"])
    names = ("WC_L", "WC_R", "SP_L", "SP_R", "P5", "P6", "P7", "P8")
    body = {k: P[k] - C0 for k in names}
    links = [("P1", "P5"), ("P2", "P6"), ("P3", "P7"), ("P4", "P8")]
    L = {o: np.linalg.norm(P[o] - P[i]) for i, o in links}
    T = np.linalg.norm(P["WC_L"] - P["WC_R"])

    def pose(x):
        R = euler(x[:3])
        return {k: C0 + x[3:] + R @ v for k, v in body.items()}

    def solve(h, phi, x):
        def F(x):
            Q = pose(x)
            return [np.linalg.norm(Q[o] - P[i]) - L[o] for i, o in links] + [
                0.5 * (Q["WC_L"][2] + Q["WC_R"][2]) - (C0[2] + h),
                (Q["WC_L"][2] - Q["WC_R"][2]) - (-T * math.sin(math.radians(phi)))]
        from scipy.optimize import least_squares
        x = least_squares(lambda y: np.array(F(y)), x, xtol=1e-15, ftol=1e-15, gtol=1e-15, method="lm").x
        assert max(abs(np.array(F(x)))) < 1e-8, (h, phi, F(x))
        return x
    out = []
    for h, phi in targets:
        x = np.zeros(6)
        for s in np.linspace(0, 1, 9)[1:]:
            x = solve(s * h, s * phi, x)
        Q = pose(x)
        # roll centre: finite-difference twist in roll at fixed heave, instant axis crossing x = AC_x
        eps = 1e-4
        xp, xm = solve(h, phi + eps, x), solve(h, phi - eps, x)
        Rp, Rm = euler(xp[:3]), euler(xm[:3])
        Wm = (Rp - Rm) @ euler(x[:3]).T / (2 * eps)
        w = np.array([Wm[2, 1], Wm[0, 2], Wm[1, 0]])
        AC = C0 + x[3:]
        vAC = ((C0 + xp[3:]) - (C0 + xm[3:])) / (2 * eps)
        # point on the axis nearest AC: r = AC + w x v / |w|^2
        r = AC + np.cross(w, vAC) / (w @ w)
        d = w / np.linalg.norm(w)
        K = r + (AC[0] - r[0]) / d[0] * d
        camL, toeL = wheel_angles(Q["WC_L"], Q["SP_L"], True)
        camR, toeR = wheel_angles(Q["WC_R"], Q["SP_R"], False)
        cpL = contact(Q["WC_L"], Q["SP_L"], R_L)
        cpR = contact(Q["WC_R"], Q["SP_R"], R_L)
        out.append(dict(h=h, phi=phi, camL=camL, toeL=toeL, camR=camR, toeR=toeR, cpLy=cpL[1], cpRy=cpR[1],
                        rc_y=K[1], rc_z=K[2], roll_steer=w[2] / -w[0], Q=Q))
    return out


def run_panhard():
    from suspkin.topology.axle import axle_outputs, build_axle, load_axle, solve_axle
    doc = yaml.safe_load(open(EX + "solid_axle_dixon_panhard.yaml", encoding="utf-8"))
    P = {k: np.array(v, float) for k, v in doc["points"].items()}
    m = build_axle(load_axle(EX + "solid_axle_dixon_panhard.yaml"))
    cp0L = contact(P["WC_L"], P["SP_L"], 300.0)[1]
    cp0R = contact(P["WC_R"], P["SP_R"], 300.0)[1]
    targets = [(0, 0), (30, 0), (-30, 0), (0, 3), (0, -3), (25, 4), (-20, -5), (50, 6)]
    rows = []
    for r in panhard_ref(P, targets):
        pose = solve_axle(m, heave_mm=r["h"], roll_deg=r["phi"])
        o = axle_outputs(pose)
        X = m.system.state(pose.q)
        dpt = max(np.max(np.abs(X.pt(k) - r["Q"][k])) for k in r["Q"])
        rows.append((r["h"], r["phi"], r["camL"], o["camber_deg_L"], r["toeL"], o["toe_deg_L"],
                     r["camR"], o["camber_deg_R"], r["toeR"], o["toe_deg_R"],
                     r["cpLy"] - cp0L, o["half_track_change_mm_L"], -(r["cpRy"] - cp0R), o["half_track_change_mm_R"],
                     r["rc_z"], o["roll_centre_z_mm"], r["rc_y"], o["roll_centre_y_mm"],
                     r["roll_steer"], o["roll_steer_deg_per_deg"], dpt))
    return rows


if __name__ == "__main__":
    np.set_printoptions(precision=6, suppress=True)
    print("MacPherson (Blundell 2.3.2 example): rack, dz, camber ref/suspkin, toe ref/suspkin, dtrack ref/suspkin, max point err")
    rows = run_macpherson()
    for r in rows:
        print("  " + " ".join(f"{v:10.5f}" for v in r[:8]) + f"  {r[8]:.1e}")
    print("  max |d camber| %.2e  |d toe| %.2e  |d track| %.2e  pts %.2e" % (
        max(abs(r[2] - r[3]) for r in rows), max(abs(r[4] - r[5]) for r in rows),
        max(abs(r[6] - r[7]) for r in rows), max(r[8] for r in rows)))
    print("Five-link (Knapczyk): dz, camber ref/suspkin, toe ref/suspkin, dtrack ref/suspkin, max point err")
    rows = run_fivelink()
    for r in rows:
        print("  " + " ".join(f"{v:10.5f}" for v in r[1:8]) + f"  {r[8]:.1e}")
    print("  max |d camber| %.2e  |d toe| %.2e  |d track| %.2e  pts %.2e" % (
        max(abs(r[2] - r[3]) for r in rows), max(abs(r[4] - r[5]) for r in rows),
        max(abs(r[6] - r[7]) for r in rows), max(r[8] for r in rows)))
    print("Panhard axle (Dixon axle 2): h, phi, camL r/s, toeL r/s, camR r/s, toeR r/s, htL r/s, htR r/s, RCz r/s, RCy r/s, rollsteer r/s, pts")
    rows = run_panhard()
    for r in rows:
        print("  " + " ".join(f"{v:9.4f}" for v in r[:20]) + f"  {r[20]:.1e}")
    for i, nm in ((2, "camL"), (4, "toeL"), (6, "camR"), (8, "toeR"), (10, "htL"), (12, "htR"), (14, "RCz"), (16, "RCy"), (18, "rollsteer")):
        print(f"  max |d {nm}| = {max(abs(r[i] - r[i + 1]) for r in rows):.2e}")
    print(f"  max point err {max(r[20] for r in rows):.2e}")
