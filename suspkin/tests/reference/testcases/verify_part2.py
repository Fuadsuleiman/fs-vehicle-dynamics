"""Independent checker for testcases/part2.yaml (vehicle and optimisation sources).

Usage:   python3 testcases/verify_part2.py [CASE-ID ...]

Every computable case (inputs plus a formula or method) has a function below that recomputes the
expected block from the YAML inputs, using the formula in notes/ or a first-principles derivation.
The Blundell & Harty Case Study 5 cases (TC-BLU-01/02/03/06/07) use a point-coordinate distance-
constraint model written here from scratch; the reader scripts in work/blun2/ use body coordinates
and are a second, separate reproduction.

Comparison rule (same as work/tc1/verify_part1.py): |actual - expected| <= abs + rel*|expected|,
tolerance.default overridden by tolerance.by_key on the leaf key, then on the top-level key.

Result per case:
  PASS     every expected leaf recomputed and within tolerance
  PARTIAL  every recomputed leaf passes, but some expected leaves have no recomputation
  FAIL     at least one recomputed leaf is out of tolerance
  -        no recomputation (inputs given only in the notes, or data with no formula)
"""
import os
import sys
import warnings

import numpy as np
import yaml
from scipy.optimize import brentq, line_search, minimize, minimize_scalar

HERE = os.path.dirname(os.path.abspath(__file__))
YAML_PATH = os.path.join(HERE, "part2.yaml")
DEG = np.pi / 180.0
CHECKS = {}


def case(cid):
    def deco(fn):
        CHECKS[cid] = fn
        return fn
    return deco


def load_cases(path=YAML_PATH):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


# ----------------------------------------------------------------------------- comparison
def _tol(tolerance, top, leaf):
    by = tolerance.get("by_key", {}) or {}
    t = by.get(leaf) or by.get(top) or tolerance.get("default", {})
    return float(t.get("abs", 0.0)), float(t.get("rel", 0.0))


def compare(expected, actual, tolerance, top=None, path=""):
    """Return (failures, missing, n_checked)."""
    fails, missing, n = [], [], 0
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            return [f"{path}: expected dict, got {type(actual).__name__}"], [], 0
        for k, v in expected.items():
            if k not in actual:
                missing.append(f"{path}/{k}")
                continue
            f, m, c = compare(v, actual[k], tolerance, top or k, f"{path}/{k}")
            fails += f; missing += m; n += c
        return fails, missing, n
    if isinstance(expected, (list, tuple)):
        a = actual.tolist() if isinstance(actual, np.ndarray) else list(actual)
        if len(a) != len(expected):
            return [f"{path}: length {len(a)} != expected {len(expected)}"], [], 0
        for i, (e, x) in enumerate(zip(expected, a)):
            f, m, c = compare(e, x, tolerance, top, f"{path}[{i}]")
            fails += f; missing += m; n += c
        return fails, missing, n
    leaf = path.rsplit("/", 1)[-1].split("[")[0]
    if isinstance(expected, (bool, str)):
        return ([] if actual == expected else [f"{path}: computed {actual!r}, expected {expected!r}"]), [], 1
    ab, rel = _tol(tolerance, top, leaf)
    x, e = float(actual), float(expected)
    if not abs(x - e) <= ab + rel * abs(e) + 1e-15:
        fails.append(f"{path}: computed {x:.10g}, expected {e:.10g} (abs {ab:g}, rel {rel:g})")
    return fails, missing, 1


def run_case(c, by_id):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        out = CHECKS[c["id"]](c["inputs"], by_id)
    return compare(c["expected"], out, c["tolerance"])


# ----------------------------------------------------------------------------- helpers
def sk(r):
    return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])


def Rx(a): return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
def Ry(a): return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
def Rz(a): return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


def axis_rate(axis, pairs):
    """Scalar s with w = s*axis_hat that best fits v = w x r for the (r, v) pairs."""
    u = np.asarray(axis, float) / np.linalg.norm(axis)
    A = np.concatenate([np.cross(u, r) for r, v in pairs]); b = np.concatenate([v for r, v in pairs])
    return float(A @ b / (A @ A)) * u


def rigid_rate(pairs):
    """Least-squares w with v = w x r = -sk(r) w for all (r, v) pairs."""
    A = np.vstack([-sk(r) for r, v in pairs]); b = np.concatenate([v for r, v in pairs])
    return np.linalg.lstsq(A, b, rcond=None)[0]


# ----------------------------------------------------------------------------- Blundell CS5 point model
class CS5:
    """Distance-constraint (point-coordinate) model of the Case Study 5 front double wishbone."""

    def __init__(self, inp):
        hp = inp["hardpoints"]
        self.X0 = {k: np.array(v, float) for k, v in hp.items()}
        self.mov = list(inp["moving_points"])
        self.idx = {k: i for i, k in enumerate(self.mov)}
        self.cons = [tuple(c) for c in inp["distance_constraints"]]
        self.L = {c: np.linalg.norm(self.X0[c[0]] - self.X0[c[1]]) for c in self.cons}
        self.drv = tuple(inp["driver"]["points"]) if "driver" in inp else ("C", "I")
        self.L_drv0 = np.linalg.norm(self.X0[self.drv[0]] - self.X0[self.drv[1]])
        self.n = 3 * len(self.mov)

    def pts(self, q):
        X = dict(self.X0)
        for k, i in self.idx.items():
            X[k] = q[3 * i:3 * i + 3]
        return X

    def q0(self):
        return np.concatenate([self.X0[k] for k in self.mov])

    def _row(self, a, b, d):
        row = np.zeros(self.n)
        if a in self.idx: row[3 * self.idx[a]:3 * self.idx[a] + 3] += d
        if b in self.idx: row[3 * self.idx[b]:3 * self.idx[b] + 3] -= d
        return row

    def jac(self, q, driver_rows):
        X = self.pts(q)
        J = [self._row(a, b, 2 * (X[a] - X[b])) for a, b in self.cons]
        return np.array(J + driver_rows(X))

    def solve_strut(self, target, q):
        """Newton on the 20 distances plus strut length = target."""
        a, b = self.drv
        for _ in range(60):
            X = self.pts(q)
            r = [(X[i] - X[j]) @ (X[i] - X[j]) - self.L[(i, j)] ** 2 for i, j in self.cons]
            r.append((X[a] - X[b]) @ (X[a] - X[b]) - target ** 2)
            J = self.jac(q, lambda X: [self._row(a, b, 2 * (X[a] - X[b]))])
            dq = np.linalg.solve(J, -np.array(r)); q = q + dq
            if np.max(abs(dq)) < 1e-11:
                break
        return q

    def sweep(self, change, steps_per_mm=0.2):
        q = self.q0(); cur = 0.0
        out = {}
        for ch in sorted(change, key=lambda c: -c):  # 0 -> most negative
            n = max(1, int(np.ceil(abs(ch - cur) * steps_per_mm)))
            for t in np.linspace(cur, ch, n + 1)[1:]:
                q = self.solve_strut(self.L_drv0 + t, q)
            cur = ch; out[ch] = q.copy()
        return out

    def outputs(self, q):
        X = self.pts(q); X0 = self.X0
        kl0 = X0["L"] - X0["K"]; kl = X["L"] - X["K"]
        c2 = lambda a, b: a[0] * b[1] - a[1] * b[0]
        steer = np.arctan2(c2(kl0[:2], kl[:2]), kl0[:2] @ kl[:2]) / DEG       # about +z
        rot_x = np.arctan2(c2(kl0[1:], kl[1:]), kl0[1:] @ kl[1:]) / DEG       # about +x
        def disc(Xs):  # lowest point of the rigid wheel disc (radius |P - L| at design) = disc contact point
            u = (Xs["L"] - Xs["K"]) / np.linalg.norm(Xs["L"] - Xs["K"]); d = np.array([0, 0, -1.0]) - u * (-u[2])
            return Xs["L"] + np.linalg.norm(X0["P"] - X0["L"]) * d / np.linalg.norm(d)
        dd = disc(X) - disc(X0)
        return dict(steer=steer, toe=-steer, camber=-rot_x, rise=X["P"][2] - X0["P"][2], half_track_disc=dd[1],
                    half_track=X["P"][1] - X0["P"][1], recession=X["P"][0] - X0["P"][0])

    def kin_derivs(self, VPz, APz=0.0):
        """Velocities and accelerations of all moving points at the design position, P_z driven."""
        q = self.q0(); X = self.pts(q); ip = 3 * self.idx["P"] + 2
        def drv(X):
            r = np.zeros(self.n); r[ip] = 1.0; return [r]
        J = self.jac(q, drv)
        v = np.linalg.solve(J, np.r_[np.zeros(len(self.cons)), VPz])
        V = {k: v[3 * i:3 * i + 3] for k, i in self.idx.items()}
        for k in X:
            V.setdefault(k, np.zeros(3))
        rhs = [-2 * (V[a] - V[b]) @ (V[a] - V[b]) for a, b in self.cons] + [APz]
        acc = np.linalg.solve(J, np.array(rhs))
        A = {k: acc[3 * i:3 * i + 3] for k, i in self.idx.items()}
        for k in X:
            A.setdefault(k, np.zeros(3))
        return X, V, A


def _cs5_inputs(by_id):
    return by_id["TC-BLU-01"]["inputs"]


@case("TC-BLU-01")
def tc_blu_01(inp, by_id):
    m = CS5(inp)
    q = m.sweep([inp["driver"]["change_mm"]])[inp["driver"]["change_mm"]]
    X = m.pts(q); o = m.outputs(q)
    return dict(strut_length_initial_mm=m.L_drv0, points_final={k: X[k] for k in m.mov},
                delta_steer_about_z_deg=o["steer"], delta_toe_deg=o["toe"], delta_camber_deg=o["camber"],
                contact_point_rise_mm=o["rise"], delta_half_track_Pk_mm=o["half_track"],
                delta_half_track_disc_P_mm=o["half_track_disc"])


@case("TC-BLU-03")
def tc_blu_03(inp, by_id):
    base = dict(_cs5_inputs(by_id)); base["driver"] = inp["driver"]
    m = CS5(base); qs = m.sweep(inp["driver"]["change_mm"])
    outs = [m.outputs(qs[c]) for c in inp["driver"]["change_mm"]]
    return dict(contact_point_rise_mm=[o["rise"] for o in outs], delta_camber_deg=[o["camber"] for o in outs],
                delta_toe_in_deg=[o["toe"] for o in outs], delta_half_track_Pk_mm=[o["half_track"] for o in outs],
                delta_half_track_disc_P_mm=[o["half_track_disc"] for o in outs],
                delta_recession_x_mm=[o["recession"] for o in outs])


def _cs5_velocity(by_id, VPz):
    m = CS5(_cs5_inputs(by_id)); X, V, A = m.kin_derivs(VPz)
    w2 = axis_rate(X["E"] - X["F"], [(X["G"] - X["E"], V["G"])])
    w3 = axis_rate(X["A"] - X["B"], [(X["C"] - X["A"], V["C"]), (X["D"] - X["A"], V["D"])])
    w4 = rigid_rate([(X[k] - X["G"], V[k] - V["G"]) for k in "DHPKL"])
    return m, X, V, A, w2, w3, w4


@case("TC-BLU-02")
def tc_blu_02(inp, by_id):
    VPz = inp["input_velocity"]["value_mm_per_s"]
    m, X, V, A, w2, w3, w4 = _cs5_velocity(by_id, VPz)
    r = X["C"] - X["I"]
    rel = -(V["C"] @ r) / (r @ r) * r          # V_C6 - V_C7: strut upper (no spin) minus lower at C
    sp = np.linalg.norm(rel)
    k = 1 / DEG / VPz
    return dict(V_C=V["C"], V_D=V["D"], V_G=V["G"], V_H=V["H"], V_P=V["P"], omega2=w2, omega3=w3, omega4=w4,
                damper_rel_velocity_C6C7=rel, damper_speed_mm_per_s=sp,
                derived_gradients=dict(recession_dxP_dzP=V["P"][0] / VPz, half_track_dyP_dzP=V["P"][1] / VPz,
                                       camber_gain_deg_per_mm=-w4[0] * k, toe_in_gain_deg_per_mm=-w4[2] * k,
                                       caster_gain_deg_per_mm=-w4[1] * k,
                                       damper_motion_ratio_per_contact_point=sp / VPz))


@case("TC-BLU-07")
def tc_blu_07(inp, by_id):
    VPz = by_id["TC-BLU-02"]["inputs"]["input_velocity"]["value_mm_per_s"]
    m, X, V, A, w2, w3, w4 = _cs5_velocity(by_id, VPz)
    cen = lambda w, r: np.cross(w, np.cross(w, r))
    def axis_acc(axis, w, pts):
        return axis_rate(axis, [(X[p] - X[o], A[p] - cen(w, X[p] - X[o])) for p, o in pts])
    a2 = axis_acc(X["E"] - X["F"], w2, [("G", "E")])
    a3 = axis_acc(X["A"] - X["B"], w3, [("C", "A"), ("D", "A")])
    a4 = rigid_rate([(X[k] - X["G"], A[k] - A["G"] - cen(w4, X[k] - X["G"])) for k in "DHPKL"])
    r = X["C"] - X["I"]; rd = V["C"]; rdd = A["C"]; rr = r @ r
    w6 = np.cross(r, rd) / rr                                   # strut upper part, no spin
    a6 = np.cross(r, rdd) / rr - 2 * (r @ rd) * np.cross(r, rd) / rr ** 2
    AC6 = np.cross(a6, r) + cen(w6, r)
    return dict(alpha2=a2, alpha3=a3, alpha4=a4, alpha6=a6, A_C=A["C"], A_D=A["D"], A_G=A["G"], A_H=A["H"],
                A_P=A["P"], A_C6C7=AC6 - A["C"])


@case("TC-BLU-06")
def tc_blu_06(inp, by_id):
    X = {k: np.array(v, float) for k, v in _cs5_inputs(by_id)["hardpoints"].items()}
    FP = np.array(inp["load"]["force_N"], float)
    uS = (X["C"] - X["I"]) / np.linalg.norm(X["C"] - X["I"]); uT = (X["H"] - X["J"]) / np.linalg.norm(X["H"] - X["J"])
    N = 20
    def blk(i):
        M = np.zeros((3, N)); M[:, i:i + 3] = np.eye(3); return M
    def axial(i, u):
        M = np.zeros((3, N)); M[:, i] = u; return M
    FA, FB, FD34, FE, FF, FG24 = (blk(3 * k) for k in range(6))
    FC37, FH54 = axial(18, uS), axial(19, uT)
    Z = np.zeros(3)
    bodies = {2: [("E", FE, Z), ("F", FF, Z), ("G", FG24, Z)],
              3: [("A", FA, Z), ("B", FB, Z), ("C", FC37, Z), ("D", FD34, Z)],
              4: [("P", np.zeros((3, N)), FP), ("D", -FD34, Z), ("G", -FG24, Z), ("H", -FH54, Z)]}
    rows, rhs = [], []
    for b, items in bodies.items():
        Fs = sum(M for _, M, _ in items); f0 = sum(f for _, _, f in items)
        Ms = sum(sk(X[p]) @ M for p, M, _ in items); m0 = sum(np.cross(X[p], f) for p, _, f in items)
        rows += [Fs, Ms]; rhs += [-f0, -m0]
    rows += [((X["A"] - X["B"]) @ FB)[None], ((X["E"] - X["F"]) @ FF)[None]]; rhs += [np.zeros(1), np.zeros(1)]
    x = np.linalg.solve(np.vstack(rows), np.concatenate(rhs))
    f = lambda M: M @ x
    s = np.linalg.norm(f(FC37))
    return dict(F_A31=f(FA), F_B31=f(FB), F_C37=f(FC37), F_D34=f(FD34), F_E21=f(FE), F_F21=f(FF), F_G24=f(FG24),
                F_H54=f(FH54), strut_axial_N=s, force_ratio_patch_over_strut=np.linalg.norm(FP) / s)


@case("TC-BLU-04")
def tc_blu_04(inp, by_id):
    A, B, C = (np.array(inp[k], float) for k in "ABC")
    rA, rB, rC = (inp["lengths"][k] for k in ("DA", "DB", "DC"))
    ex = (B - A) / np.linalg.norm(B - A); i = ex @ (C - A)
    ey = C - A - i * ex; ey /= np.linalg.norm(ey); ez = np.cross(ex, ey)
    d = np.linalg.norm(B - A); j = ey @ (C - A)
    x = (rA ** 2 - rB ** 2 + d ** 2) / (2 * d)
    y = (rA ** 2 - rC ** 2 + i ** 2 + j ** 2) / (2 * j) - i / j * x
    z = np.sqrt(rA ** 2 - x ** 2 - y ** 2)
    roots = [A + x * ex + y * ey + s * z * ez for s in (1, -1)]
    g = np.array(inp["initial_guess_root1"], float)
    roots.sort(key=lambda p: np.linalg.norm(p - g))
    return dict(root1=roots[0], root2=roots[1])


@case("TC-KNA-01")
def tc_kna_01(inp, by_id):
    J = np.array(inp["J15"], float)
    out = {}
    if "R_kc_A1" in inp:   # rebuild J15 from Table 1 with the published A1 orientation (no fitted rotation)
        R = np.array(inp["R_kc_A1"], float); ok = np.array(inp["reference_point_B6_mm"], float)
        tb = inp["joint_coordinates_table1_mm"]; ob = ok - R @ np.array(tb["b_knuckle_frame"]["b6"], float)
        rows = []
        for i in range(1, 6):
            bc = ob + R @ np.array(tb["b_knuckle_frame"][f"b{i}"], float)
            d = bc - np.array(tb["a_body_frame"][f"a{i}"], float); lh = d / np.linalg.norm(d)
            rows.append(np.r_[lh, np.cross((bc - ok) / 1000, lh)])
        out["jacobian_rebuilt_from_table1"] = np.array(rows)
    t = np.linalg.svd(J)[2][-1]; t = t / np.linalg.norm(t[3:]); t = t * np.sign(t[4])
    q, e = t[:3], t[3:]
    S = np.diag([1, 1, 1] + [1 / inp["characteristic_length_m"]] * 3)
    out.update(twist_of_freedom=t, screw_axis_direction=e / np.linalg.norm(e),
               screw_axis_point_m=np.cross(e, q) / (e @ e) + np.array(inp["reference_point_B6_mm"]) / 1000,  # car frame
               screw_pitch_m=e @ q / (e @ e),
               jacobian_condition_number=np.linalg.cond(J @ S))
    return out


@case("TC-KNA-02")
def tc_kna_02(inp, by_id):
    # Compliance matrix A4 of Knapczyk & Maniowski (2006), as transcribed in work/papers/knapczyk_check.py
    C = inp["compliance_A4_scale"] * np.array([
        [0.0043, 0.0006, -0.0479, -0.0222, -0.0400, -0.0036], [0.0006, 0.0001, -0.0066, -0.0031, -0.0055, -0.0005],
        [-0.0479, -0.0066, 0.5351, 0.2482, 0.4474, 0.0403], [-0.0222, -0.0031, 0.2482, 0.1151, 0.2075, 0.0187],
        [-0.0400, -0.0055, 0.4474, 0.2075, 0.3741, 0.0337], [-0.0036, -0.0005, 0.0403, 0.0187, 0.0337, 0.0030]])
    t = np.array(by_id["TC-KNA-01"]["expected"]["twist_of_freedom"], float)
    good = np.abs(C) >= 0.01 * inp["compliance_A4_scale"]
    return dict(generalised_stiffness_along_screw_N_per_m=float(np.median((np.outer(t, t) / np.where(good, C, 1))[good])))


@case("TC-BLU-05")
def tc_blu_05(inp, by_id):
    rem = inp["removed_per_joint"]
    return {k: 6 * m["moving_parts"] - sum(rem[j] * n for j, n in m.items() if j != "moving_parts")
            for k, m in inp["models"].items()}


@case("TC-MOR-01")
def tc_mor_01(inp, by_id):
    p = inp["pinned_model"]
    return dict(pinned_tyre_mobility=3 * (p["n"] - 1) - 2 * p["j1"] - p["j2"])


# ----------------------------------------------------------------------------- G2 roll centre
def _line_int(p1, d1, p2, d2):
    s = np.linalg.solve(np.c_[d1, -d2], p2 - p1)
    return p1 + s[0] * d1


@case("TC-BAD-01")
def tc_bad_01(inp, by_id):
    T = inp["track_T"]; out = {}
    for name, c in inp["cases"].items():
        # left patch (-T/2, 0) rising inboard (+y) at tan1; right patch (+T/2, 0) rising inboard (-y) at tan2
        p = _line_int(np.array([-T / 2, 0]), np.array([1, c["tan_theta1"]]), np.array([T / 2, 0]), np.array([-1, c["tan_theta2"]]))
        out[name] = dict(y_rc=p[0], h_rc=p[1])
    return out


@case("TC-GER-01")
def tc_ger_01(inp, by_id):
    b = np.arctan2(inp["RCH"], inp["T"] / 2)
    return dict(beta_deg=b / DEG, vertical_component_per_unit_lateral_force=np.tan(b))


@case("TC-GER-02")
def tc_ger_02(inp, by_id):
    RCH, RCM, T = inp["RCH"], inp["RCM"], inp["T"]
    def crc(bL, bR):  # direct intersection of the two patch-to-IRC lines (patches stay at -/+T/2)
        pL, pR = np.array([-T / 2, bL]), np.array([T / 2, bR])
        return _line_int(pL, np.array([0, RCH + RCM * bL]) - pL, pR, np.array([0, RCH + RCM * bR]) - pR)
    th = inp["roll_deg"] * DEG; b = th * T / 2
    p = crc(b, -b)
    bL, bR = inp["eq10_eq11_check"]["b_L"], inp["eq10_eq11_check"]["b_R"]
    IL, IR = RCH + RCM * bL, RCH + RCM * bR
    y10 = (IL - IR) / ((bR - IR) / (T / 2) - (bL - IL) / (-T / 2))     # Gerrard eq. 10
    y6 = RCM * (bR - bL) * T / (4 * RCH + 2 * (RCM - 1) * (bL + bR))   # reconstructed eq. 6
    assert abs(y10 - crc(bL, bR)[0]) < 1e-12 and abs(y10 - y6) < 1e-12
    return dict(pure_roll_y_crc=p[0], pure_roll_z_crc=p[1], eq10_equals_eq6_y_crc=y10)


def _fj(H, RCH, T, G, RCM, a=1.0):
    return a ** 2 * (4 * H * RCH / T ** 2 + G * (RCM - 1))   # Gerrard eq. 15, per unit m g


@case("TC-GER-03")
def tc_ger_03(inp, by_id):
    return dict(jacking_percent_axle_weight={
        f"RCH_{r}": [100 * _fj(inp["H"], r, inp["T"], inp["G_rad_per_g"], m, inp["lateral_acc_g"]) for m in inp["RCM_values"]]
        for r in inp["RCH_values"]})


@case("TC-GER-04")
def tc_ger_04(inp, by_id):
    H, RCH, G, T, K, m, g, p = (inp[k] for k in ("H", "RCH", "G_rad_per_g", "T", "K_WR_N_per_m", "m_kg", "g", "payload_factor_p"))
    # eq. 19: m g a^2 [..] + m g a theta = 0 with theta = G a; solve for RCM numerically
    rcm0 = brentq(lambda R: _fj(H, RCH, T, G, R) + G, -10, 10)
    rcm_load = 2 * K * (H - RCH) / (p * m * g)
    db = (p - 1) * m * g / (2 * K)
    return dict(RCM_zero_jacking=rcm0, RCM_load_compensating=rcm_load,
                roll_gain_ratio_with_zero_jacking_RCM_under_payload=p * (H - RCH - rcm0 * db) / (H - RCH))


@case("TC-GER-05")
def tc_ger_05(inp, by_id):
    H, G, T, a = inp["H"], inp["G_rad_per_g"], inp["T"], inp["alpha_deg"] * DEG
    def rcm(RCH):  # Gerrard eq. 25 as printed (PDF p.9), theta = G sin(alpha)
        return -(1 / (1 + np.cos(a)) + 4 * RCH * H / (T ** 2 * np.cos(a))) / G
    return {f"RCM_zero_jacking_RCH_{r}": rcm(r) for r in inp["RCH_values"]}


@case("TC-GER-06")
def tc_ger_06(inp, by_id):
    m, g, H, RCH, RCM, T, K, G, a = (inp[k] for k in ("m_kg", "g", "H", "RCH", "RCM", "T", "K_WR_N_per_m", "G_rad_per_g", "a_g"))
    FJ = m * g * _fj(H, RCH, T, G, RCM, a)
    return dict(roll_gain_eq5_rad_per_g=2 * m * g * (H - RCH) / (T ** 2 * K), jacking_force_N=FJ, cog_rise_mm=1000 * FJ / (2 * K))


@case("TC-GIL-01")
def tc_gil_01(inp, by_id):
    t = inp["track_t"]
    # IC at infinity: the patch-to-IC line is parallel to the arms
    return {k: dict(h_rc=t / 2 * np.tan(c["arm_angle_deg"] * DEG)) for k, c in inp["cases"].items()}


@case("TC-BLU-08")
def tc_blu_08(inp, by_id):
    out = {}
    for side in ("front", "rear"):
        s = inp[side]
        # line through (contact_y, g) and (IC_y, IC_z) passes through (0, RC_z): solve for g
        f = -s["contact_y"] / (s["IC_y"] - s["contact_y"])
        out[f"implied_ground_z_{side}"] = (s["RC_z"] - f * s["IC_z"]) / (1 - f)
    return out


# ----------------------------------------------------------------------------- G3 anti geometry
@case("TC-GIL-10")
def tc_gil_10(inp, by_id):
    hL = inp["h"] / inp["L"]
    return dict(e_over_d_100pct_anti_squat=hL, e_over_d_full_anti_pitch=hL * (1 + inp["K_r_lb_per_in"] / inp["K_f_lb_per_in"]))


@case("TC-GIL-11")
def tc_gil_11(inp, by_id):
    h, L = inp["h"], inp["L"]
    e1 = inp["ex1"]; c1 = e1["W"] * h / L ** 2   # Ex 1, Eq 7-18: rear terms cancel at e/d = h/L (100 % anti-squat)
    ex1 = c1 * (1 / e1["K_f"] + (1 - L * e1["e_over_d"] / h) / e1["K_r"]) if "e_over_d" in e1 else c1 / e1["K_f"]
    W = inp["ex2_fwd"]["W"]; c = W * h / L ** 2
    Kf, Kr = inp["ex2_fwd"]["K_f"], inp["ex2_fwd"]["K_r"]
    return dict(ex1_pitch_deg_per_g_at_100pct_AS=ex1 / DEG,
                ex2_pitch_deg_per_g_no_anti_lift=c * (1 / Kf + 1 / Kr) / DEG,
                ex2_pitch_deg_per_g_full_anti_lift=c / Kr / DEG)


@case("TC-MIL-10")
def tc_mil_10(inp, by_id):
    tan = inp["target_anti_dive"] * inp["h_in"] / (inp["front_brake_fraction"] * inp["L_in"])
    return dict(svic_angle_from_front_contact_deg=np.arctan(tan) / DEG)


@case("TC-MIL-11")
def tc_mil_11(inp, by_id):
    y, R, dU, dL, G, L, h = (inp[k] for k in ("y", "R", "d_U", "d_L", "G", "L", "h"))
    tU = -(dU * R / (y * dL * G) - h / L); tL = h / L - R / (y * G)          # Shope, Milliken P17.3
    B = (dU - dL) / (tL - tU); Hh = dL + B * tL                              # intersect the link lines
    return dict(theta_U_deg=np.arctan(tU) / DEG, theta_L_deg=np.arctan(tL) / DEG, svic_ahead_of_axle_B_in=B,
                svic_height_H_in=Hh, anti_squat_pct=100 * (Hh / B) / (h / L))


@case("TC-MIL-12")
def tc_mil_12(inp, by_id):
    y, H, R, dU, dL = (inp[k] for k in ("y", "H", "R", "d_U", "d_L"))
    p, q = dU - H, H - dL
    B = [y * G * (H - q) / R for G in inp["G_values"]]
    return dict(B_in=B, theta_U_deg=[np.arctan(-p / b) / DEG for b in B], theta_L_deg=[np.arctan(q / b) / DEG for b in B])


# ----------------------------------------------------------------------------- G4 steering
@case("TC-MIL-20")
def tc_mil_20(inp, by_id):
    A = lambda psi, th, ph: Rz(psi) @ Ry(th) @ Rx(ph)
    Ar = A(0, 0, inp["roll_deg"] * DEG); As = A(inp["steer_deg"] * DEG, 0, 0)
    F = Ar.T @ As @ np.array(inp["tyre_force_lb"], float); r = Ar.T @ np.array(inp["contact_point_ft"], float)
    return dict(F_body_lb=F, r_body_ft=r, M_cg_lb_ft=np.cross(r, F))


@case("TC-GIL-20")
def tc_gil_20(inp, by_id):
    return dict(ackermann_deg=[inp["L_in"] / (12 * R) / DEG for R in inp["R_ft"]])


@case("TC-MIL-21")
def tc_mil_21(inp, by_id):
    d = inp["wheelbase_in"] / (12 * inp["R_ft"]) / DEG
    return dict(road_wheel_deg=d, handwheel_deg=d * inp["steering_ratio"])


@case("TC-BLU-20")
def tc_blu_20(inp, by_id):
    V, ay, L, t = inp["V_m_per_s"], inp["Ay_g"] * inp["g"], inp["L_m"], inp["track_m_assumed"]
    R = V ** 2 / ay
    return dict(yaw_rate_deg_per_s=ay / V / DEG, radius_m=R, mean_steer_deg=L / R / DEG,
                inner_minus_outer_deg=(np.arctan(L / (R - t / 2)) - np.arctan(L / (R + t / 2))) / DEG)


@case("TC-GIL-21")
def tc_gil_21(inp, by_id):
    return dict(toe_length_in=(inp["toe_left_deg"] + inp["toe_right_deg"]) * inp["tyre_diameter_in"] / 57.3)


@case("TC-MIL-22")
def tc_mil_22(inp, by_id):
    r = np.array([-inp["mechanical_trail_in"] / 12, 0, 0])   # SAE tyre axes, ft
    M = lambda s: np.cross(r, [0, s["F_y_lb"], 0])[2] + s["M_z_lb_ft"]
    return dict(inside_lb_ft=abs(M(inp["inside"])), outside_lb_ft=abs(M(inp["outside"])))


@case("TC-MIL-23")
def tc_mil_23(inp, by_id):
    # rim force F = (front load x 1 g x trail) / (ratio x wheel radius)
    t_ft = inp["rim_force_gradient_lb_per_g"] * inp["steering_ratio"] * inp["wheel_radius_ft"] / inp["front_load_lb"]
    return dict(mechanical_trail_in=12 * t_ft)


@case("TC-GIL-22")
def tc_gil_22(inp, by_id):
    d, lam, nu = inp["d_in"], inp["lambda_deg"] * DEG, inp["nu_deg"] * DEG
    return dict(kpi_term_in_lb=[-(inp["F_zl_lb"] + inp["F_zr_lb"]) * d * np.sin(lam) * np.sin(s * DEG) for s in inp["steer_deg"]],
                caster_term_in_lb_at_0deg=(inp["F_zl_lb"] - inp["F_zr_lb"]) * d * np.sin(nu))


@case("TC-GIL-23")
def tc_gil_23(inp, by_id):
    eps_r = inp["trailing_arm_angle_deg"] * DEG               # Gillespie (SAE): epsilon = beta (rad), solid axle
    # Eq 6-57: K_roll_steer = (eps_f - eps_r) dphi/day, front eps_f = 0; positive = understeer
    return dict(roll_steer_coefficient_SAE=eps_r, K_roll_steer_deg_per_g=(0.0 - eps_r) * inp["roll_gradient_deg_per_g"])


@case("TC-BLU-21")
def tc_blu_21(inp, by_id):
    c1 = inp["coupler_1"]
    return dict(coupler_1_rack_mm_per_deg=c1["rack_mm"] / c1["column_deg"], coupler_2_rack_mm_per_rev=360 / inp["coupler_2"]["column_deg_per_mm"])


# ----------------------------------------------------------------------------- G5 rates
def series(a, b):
    return a * b / (a + b)


def unseries(total, b):  # k such that series(k, b) = total
    return total * b / (b - total)


IN_LB_RAD_TO_LB_FT_DEG = DEG / 12


@case("TC-BLU-30")
def tc_blu_30(inp, by_id):
    MR = 1 / inp["book_ratio_printed"]; kw = inp["k_spring_N_per_mm"] * MR ** 2
    rr = series(kw, inp["k_tyre_N_per_mm"])
    f = lambda k, m: np.sqrt(k * 1e3 / m) / (2 * np.pi)
    return dict(MR_spring_over_wheel=MR, MR_squared=MR ** 2, wheel_rate_N_per_mm=kw, ride_rate_N_per_mm=rr,
                ride_frequency_Hz=f(rr, inp["sprung_mass_kg"]),
                full_model_modal_frequency_Hz=f(inp["modal"]["stiffness_N_per_mm"], inp["modal"]["mass_kg"]))


@case("TC-BLU-31")
def tc_blu_31(inp, by_id):
    mb, mw, kt, ks = inp["m_body_kg"], inp["m_wheel_kg"], inp["k_tyre_N_per_m"], inp["k_spring_N_per_m"]
    K = np.array([[ks, -ks], [-ks, ks + kt]]); M = np.diag([mb, mw])
    w = np.sqrt(np.sort(np.linalg.eigvals(np.linalg.solve(M, K)).real)) / (2 * np.pi)
    ke = series(ks, kt)
    return dict(exact_ride_Hz=w[0], exact_hop_Hz=w[1], approx_ride_Hz=np.sqrt(ke / mb) / (2 * np.pi),
                approx_hop_Hz=np.sqrt((ks + kt) / mw) / (2 * np.pi), k_equivalent_N_per_m=ke)


@case("TC-MIL-30")
def tc_mil_30(inp, by_id):
    k = (inp["l2"] / inp["l1"]) ** 2
    return dict(rate_ratio={n: [k * np.cos((t2 + ph) * DEG) ** 2 / np.cos((t1 + ph) * DEG) ** 2 for ph in inp["phi_deg"]]
                            for n, (t1, t2) in inp["angle_pairs_deg"].items()})


@case("TC-MIL-31")
def tc_mil_31(inp, by_id):
    g = inp["g_ft_s2"] * 12; Kt = inp["tyre_rate_lb_per_in"]
    W = inp["front_axle_weight_lb"] + inp["rear_axle_weight_lb"]
    Kphi = W * inp["h_in"] / 12 / inp["roll_gradient_deg_per_g"]
    rr = lambda f, Wx: (2 * np.pi * f) ** 2 * Wx / g
    kwf = unseries(rr(inp["f_front_Hz"], inp["front_axle_weight_lb"]), Kt)
    kwr = unseries(rr(inp["f_rear_Hz"], inp["rear_axle_weight_lb"]), Kt)
    roll = lambda k, t: 0.5 * k * t ** 2 * IN_LB_RAD_TO_LB_FT_DEG
    kt_roll = roll(Kt, inp["track_in"]); sf = roll(kwf, inp["track_in"]); sr = roll(kwr, inp["rear_spring_track_in"])
    need_f = unseries(inp["front_roll_share"] * Kphi, kt_roll); need_r = unseries((1 - inp["front_roll_share"]) * Kphi, kt_roll)
    return dict(K_phi_total_lb_ft_per_deg=Kphi, wheel_rate_front_lb_per_in=kwf, wheel_rate_rear_lb_per_in=kwr,
                tyre_roll_stiffness_lb_ft_per_deg=kt_roll, spring_roll_front_lb_ft_per_deg=sf, spring_roll_rear_lb_ft_per_deg=sr,
                arb_front_lb_ft_per_deg=need_f - sf, arb_rear_lb_ft_per_deg=need_r - sr)


@case("TC-MIL-32")
def tc_mil_32(inp, by_id):
    rr = (2 * np.pi * inp["f_Hz"]) ** 2 * inp["corner_weight_lb"] / (inp["g"] * 12)
    kw = unseries(round(rr, 1), inp["K_T_lb_per_in"])
    roll = lambda k: 0.5 * k * inp["t_in"] ** 2 * IN_LB_RAD_TO_LB_FT_DEG
    tot = (inp["W_lb"] - inp["unsprung_lb"]) * inp["h_ft"] / inp["roll_gradient_deg_per_g"]
    return dict(ride_rate_lb_per_in=rr, wheel_rate_lb_per_in=kw, spring_roll_stiffness_lb_ft_per_deg=roll(kw),
                total_roll_stiffness_lb_ft_per_deg=tot, arb_lb_ft_per_deg=tot - roll(kw),
                tyre_roll_stiffness_lb_ft_per_deg=roll(inp["K_T_lb_per_in"]))


@case("TC-MIL-33")
def tc_mil_33(inp, by_id):
    s = 0.5 * inp["K_W_lb_per_in"] * (12 * inp["t_ft"]) ** 2 * IN_LB_RAD_TO_LB_FT_DEG
    return dict(spring_part_lb_ft_per_deg=s, K_aux_lb_ft_per_deg=inp["target_lb_ft_per_deg"] - s)


@case("TC-MIL-34")
def tc_mil_34(inp, by_id):
    W, ff = inp["W_lb"], inp["front_fraction"]; sd = inp["static_deflection_in"]
    kf = W * ff / 2 / sd["front"]; kr = W * (1 - ff) / 2 / sd["rear"]
    roll = lambda k: 0.5 * k * (12 * inp["t_ft"]) ** 2 * IN_LB_RAD_TO_LB_FT_DEG
    tot = W * inp["h_ft"] / inp["roll_gradient_deg_per_g"]
    front = tot - roll(kr)                  # no rear bar
    return dict(wheel_rate_front_lb_per_in=kf, wheel_rate_rear_lb_per_in=kr, spring_roll_front_lb_ft_per_deg=roll(kf),
                spring_roll_rear_lb_ft_per_deg=roll(kr), front_arb_lb_ft_per_deg=front - roll(kf), front_roll_distribution=front / tot)


@case("TC-MIL-35")
def tc_mil_35(inp, by_id):
    r1 = series(inp["K_W"], inp["K_T_plus_1psi"])
    return dict(ride_rate=series(inp["K_W"], inp["K_T"]), ride_rate_plus_1psi=r1, equivalent_K_W=unseries(r1, inp["K_T"]))


@case("TC-GIL-30")
def tc_gil_30(inp, by_id):
    out = {}
    for s, tag in (("front", "front"), ("rear", "rear")):
        rr = series(inp[s]["K_s"], inp["K_t"])
        out[f"RR_{tag}"] = rr; out[f"f_{tag}_Hz"] = np.sqrt(rr * inp["g_in_s2"] / inp[s]["W"]) / (2 * np.pi)
    return out


@case("TC-GIL-31")
def tc_gil_31(inp, by_id):
    Kr = 0.5 * inp["K_s_lb_per_in"] * inp["s_in"] ** 2
    Wh = inp["W_lb"] * inp["h1_in_used"]
    rg = Wh / (inp["K_phi_f_in_lb_per_deg"] / DEG + Kr - Wh) / DEG
    return dict(K_phi_r_in_lb_per_rad=Kr, K_phi_r_in_lb_per_deg=Kr * DEG, roll_gradient_deg_per_g=rg,
                K_camber_deg_per_g=inp["C_gamma_over_C_alpha"] * inp["dgamma_dphi_front"] * rg)


@case("TC-GIL-32")
def tc_gil_32(inp, by_id):
    g = inp["g_in_s2"]; Wf, Wr = 2 * inp["W_f_per_wheel"], 2 * inp["W_r_per_wheel"]; W = Wf + Wr
    Kf, Kr = 2 * inp["K_f_per_wheel"], 2 * inp["K_r_per_wheel"]; L = inp["L_in"]
    M = W / g; b = L * Wr / W; c = L - b; k2 = inp["DI"] * b * c
    al = (Kf + Kr) / M; be = (Kr * c - Kf * b) / M; ga = (Kf * b ** 2 + Kr * c ** 2) / (M * k2)
    # det([[al - w2, be], [be/k2, ga - w2]]) = 0
    w2 = np.sort(np.roots([1, -(al + ga), al * ga - be ** 2 / k2]).real)[::-1]
    return dict(M=M, b_in=b, k2_in2=k2, alpha=al, beta=be, gamma=ga, f1_Hz=np.sqrt(w2[0]) / (2 * np.pi),
                f2_Hz=np.sqrt(w2[1]) / (2 * np.pi), centre_mode2_in=be / (w2[1] - al))


@case("TC-MIL-36")
def tc_mil_36(inp, by_id):
    K = inp["corner_weight_lb"] / inp["static_deflection_in"]; m = inp["corner_weight_lb"] / inp["g_in_s2"]
    cw = inp["zeta_assumed"] * 2 * np.sqrt(K * m)
    return dict(c_wheel_lb_s_per_in=cw, c_damper_lb_s_per_in=cw / inp["damper_leverage"] ** 2,
                wheel_force_lb=cw * inp["pothole_velocity_in_s"])


@case("TC-GIL-33")
def tc_gil_33(inp, by_id):
    w = inp["wheel_hop"]
    return dict(f_static_Hz=[np.sqrt(386.0 / d) / (2 * np.pi) for d in inp["static_deflection_in"]],
                f_hop_Hz=np.sqrt((w["K_t"] + w["K_s"]) * w["g"] / w["W_a_lb"]) / (2 * np.pi))


# ----------------------------------------------------------------------------- G6 solver numerics
def _eval_expr(expr, names):
    return eval("lambda " + ",".join(names) + ": " + expr, {"sin": np.sin, "cos": np.cos, "exp": np.exp, "np": np})


@case("TC-NOC-01")
def tc_noc_01(inp, by_id):
    r = lambda x: np.array([(x[0] + 3) * (x[1] ** 3 - 7) + 18, np.sin(x[1] * np.exp(x[0]) - 1)])
    J = lambda x: np.array([[x[1] ** 3 - 7, 3 * (x[0] + 3) * x[1] ** 2],
                            [np.cos(x[1] * np.exp(x[0]) - 1) * x[1] * np.exp(x[0]), np.cos(x[1] * np.exp(x[0]) - 1) * np.exp(x[0])]])
    xs = np.array(inp["root"], float); x = np.array(inp["x0"], float); en, rn = [], []
    for _ in range(4):
        en.append(np.linalg.norm(x - xs)); rn.append(np.linalg.norm(r(x))); x = x - np.linalg.solve(J(x), r(x))
    x = np.array(inp["x0"], float); B = J(x); eb = []
    for _ in range(8):
        eb.append(np.linalg.norm(x - xs)); s = -np.linalg.solve(B, r(x)); y = r(x + s) - r(x)
        B = B + np.outer(y - B @ s, s) / (s @ s); x = x + s
    return dict(newton_error_norms=en, newton_residual_norms=rn, broyden_error_norms=eb)


@case("TC-NOC-02")
def tc_noc_02(inp, by_id):
    f = lambda x: np.sin(5 * x) - x
    root = brentq(f, 0.3, 0.7)
    # spurious minimiser of 0.5 r^2: r' = 5 cos 5x - 1 = 0 with r != 0
    xm = brentq(lambda x: 5 * np.cos(5 * x) - 1, 1.4, 1.6)
    return dict(positive_root=root, spurious_merit_minimum=xm)


@case("TC-NOC-03")
def tc_noc_03(inp, by_id):
    x = inp["cycling"]["x0"]; it = []
    for _ in range(4):
        x = x - (-x ** 5 + x ** 3 + 4 * x) / (-5 * x ** 4 + 3 * x ** 2 + 4); it.append(x)
    r = lambda x: np.array([x[0], 10 * x[0] / (x[0] + 0.1) + 2 * x[1] ** 2])
    J = lambda x: np.array([[1, 0], [1 / (x[0] + 0.1) ** 2, 4 * x[1]]])
    x = np.array(inp["powell"]["x0"], float)
    for _ in range(200):
        p = -np.linalg.solve(J(x), r(x))
        amax = 1e3 if p[0] >= 0 else min(1e3, (x[0] + 0.1) / -p[0] * (1 - 1e-9))
        phi = lambda a: 0.5 * np.sum(r(x + a * p) ** 2)
        a = minimize_scalar(phi, bounds=(0, amax), method="bounded", options={"xatol": 1e-14}).x
        x = x + a * p
        if abs(x[1]) < 1e-9:
            break
    return dict(cycling_iterates=it, powell_limit=x)


@case("TC-NOC-04")
def tc_noc_04(inp, by_id):
    out = {}
    for q in inp["q_values"]:
        x = inp["x0"]; xs = []
        for _ in range(20):
            xs.append(x); x = x - x ** q / (q * x ** (q - 1))
        out[f"error_ratio_q{q}"] = xs[-1] / xs[-2]
    return out


@case("TC-NOC-05")
def tc_noc_05(inp, by_id):
    A = np.array(inp["A"], float)
    return dict(x=np.linalg.solve(A, inp["b"]), x_perturbed=np.linalg.solve(A, inp["b_perturbed"]), condition_number=np.linalg.cond(A))


@case("TC-NOC-06")
def tc_noc_06(inp, by_id):
    # lambda x^2 + (1 - lambda) x + (2 - 3 lambda) = 0 has no real root where the discriminant is negative
    disc = lambda l: (1 - l) ** 2 - 4 * l * (2 - 3 * l)
    ls = np.linspace(0, 1, 2001); d = disc(ls); k = np.where(np.diff(np.sign(d)))[0]
    return dict(no_real_root_lambda_interval=[brentq(disc, ls[i], ls[i + 1]) for i in k])


@case("TC-NOC-07")
def tc_noc_07(inp, by_id):
    f = lambda x: (x[0] * x[1] * np.sin(x[2]) + np.exp(x[0] * x[1])) / x[2]
    x = np.array(inp["x"], complex); h = 1e-30
    g = [f(x + 1j * h * np.eye(3)[i]).imag / h for i in range(3)]   # complex step
    return dict(f=f(x).real, gradient=g)


@case("TC-NOC-08")
def tc_noc_08(inp, by_id):
    g = np.array(inp["modification"]["grad"], float); H = np.diag(inp["modification"]["hessian_diag"])
    p = -np.linalg.solve(H, g)
    # f = 10 (x2 - x1^2)^2 + (1 - x1)^2, derivatives by hand; checked against complex-step differences
    f = lambda x: 10 * (x[1] - x[0] ** 2) ** 2 + (1 - x[0]) ** 2
    x1, x2 = inp["p20"]["x"]
    grad = np.array([-40 * x1 * (x2 - x1 ** 2) - 2 * (1 - x1), 20 * (x2 - x1 ** 2)])
    hess = np.array([[-40 * (x2 - x1 ** 2) + 80 * x1 ** 2 + 2, -40 * x1], [-40 * x1, 20.0]])
    cs = [f(np.array([x1, x2], complex) + 1e-30j * np.eye(2)[i]).imag / 1e-30 for i in range(2)]
    assert np.allclose(cs, grad, atol=1e-12)
    return dict(newton_step=p, directional_derivative=g @ p, p20_gradient=grad, p20_hessian=hess)


# ----------------------------------------------------------------------------- G7 optimisation
def _rosen(x):
    return 100 * (x[1] - x[0] ** 2) ** 2 + (1 - x[0]) ** 2
def _rosen_g(x):
    return np.array([-400 * x[0] * (x[1] - x[0] ** 2) - 2 * (1 - x[0]), 200 * (x[1] - x[0] ** 2)])
def _rosen_h(x):
    return np.array([[1200 * x[0] ** 2 - 400 * x[1] + 2, -400 * x[0]], [-400 * x[0], 200]])


def _descent(x0, direction, quasi=False, maxit=20000, tol=1e-5):
    x = np.array(x0, float); H = np.eye(2); g = _rosen_g(x); k = 0
    while np.linalg.norm(g) > tol and k < maxit:
        p = -H @ g if quasi else direction(x, g)
        a = line_search(_rosen, _rosen_g, x, p, gfk=g, c1=1e-4, c2=0.9)[0]
        if a is None:
            a = 1e-3
        s = a * p; xn = x + s; gn = _rosen_g(xn); y = gn - g
        if quasi:
            if k == 0:
                H = (y @ s) / (y @ y) * np.eye(2)
            rho = 1 / (y @ s); I = np.eye(2)
            H = (I - rho * np.outer(s, y)) @ H @ (I - rho * np.outer(y, s)) + rho * np.outer(s, s)
        x, g, k = xn, gn, k + 1
    return x, k


@case("TC-NOC-20")
def tc_noc_20(inp, by_id):
    x0 = inp["x0"]
    xs, n_sd = _descent(x0, lambda x, g: -g)
    xb, n_bfgs = _descent(x0, None, quasi=True)
    xn, n_n = _descent(x0, lambda x, g: -np.linalg.solve(_rosen_h(x), g))
    return dict(x_star=xb, f_star=_rosen(xb), iterations=dict(steepest_descent=n_sd, bfgs=n_bfgs, newton=n_n))


@case("TC-NOC-21")
def tc_noc_21(inp, by_id):
    G, d, A, b = (np.array(inp[k], float) for k in ("G", "d", "A", "b"))
    K = np.block([[G, -A.T], [A, np.zeros((2, 2))]])
    s = np.linalg.solve(K, np.r_[-d, b])
    return dict(x_star=s[:3], lambda_star=s[3:])


def _kkt(fun, grad, cons, x0, eq=()):
    """Local solve by SLSQP, then multipliers of the active constraints from grad f = sum lambda_i grad c_i."""
    cl = [{"type": "eq" if i in eq else "ineq", "fun": c} for i, (c, _) in enumerate(cons)]
    x = minimize(fun, x0, constraints=cl, method="SLSQP", tol=1e-14, options={"maxiter": 500}).x
    act = [i for i, (c, _) in enumerate(cons) if i in eq or abs(c(x)) < 1e-7]
    Ag = np.array([cons[i][1](x) for i in act]).T
    lam = np.linalg.lstsq(Ag, grad(x), rcond=None)[0]
    full = np.zeros(len(cons)); full[act] = lam
    return x, full, act


@case("TC-NOC-22")
def tc_noc_22(inp, by_id):
    q = lambda x: (x[0] - 1) ** 2 + (x[1] - 2.5) ** 2; gq = lambda x: np.array([2 * (x[0] - 1), 2 * (x[1] - 2.5)])
    rows = [(1, -2, 2), (-1, -2, 6), (-1, 2, 2), (1, 0, 0), (0, 1, 0)]
    cons = [(lambda x, a=a: a[0] * x[0] + a[1] * x[1] + a[2], lambda x, a=a: np.array(a[:2], float)) for a in rows]
    x, lam, act = _kkt(q, gq, cons, inp["x0"])
    return dict(x_star=x, lambda_1=lam[0], active_set=[i + 1 for i in act])


@case("TC-NOC-23")
def tc_noc_23(inp, by_id):
    out = {}
    f1 = lambda x: x[0] + x[1]; g1 = lambda x: np.array([1.0, 1.0])
    circ = (lambda x: x[0] ** 2 + x[1] ** 2 - 2, lambda x: np.array([2 * x[0], 2 * x[1]]))
    disk = (lambda x: 2 - x[0] ** 2 - x[1] ** 2, lambda x: np.array([-2 * x[0], -2 * x[1]]))
    x, l, _ = _kkt(f1, g1, [circ], [-0.8, -1.2], eq=(0,)); out["ex12_1"] = dict(x=x, **{"lambda": l[0]})
    x, l, _ = _kkt(f1, g1, [disk], [-0.8, -1.2]); out["ex12_2"] = dict(x=x, **{"lambda": l[0]})
    x, l, _ = _kkt(f1, g1, [disk, (lambda x: x[1], lambda x: np.array([0.0, 1.0]))], [-1.2, 0.3]); out["ex12_3"] = dict(x=x, **{"lambda": l})
    f4 = lambda x: (x[0] - 1.5) ** 2 + (x[1] - 0.5) ** 4; g4 = lambda x: np.array([2 * (x[0] - 1.5), 4 * (x[1] - 0.5) ** 3])
    c4 = [(lambda x, s=s: 1 + s[0] * x[0] + s[1] * x[1], lambda x, s=s: np.array(s, float)) for s in [(-1, -1), (-1, 1), (1, -1), (1, 1)]]
    x, l, _ = _kkt(f4, g4, c4, [0.0, 0.0]); out["ex12_4"] = dict(x=x, **{"lambda": l})
    f8 = lambda x: -0.1 * (x[0] - 4) ** 2 + x[1] ** 2; g8 = lambda x: np.array([-0.2 * (x[0] - 4), 2 * x[1]])
    c8 = (lambda x: x[0] ** 2 + x[1] ** 2 - 1, lambda x: np.array([2 * x[0], 2 * x[1]]))
    x, l, _ = _kkt(f8, g8, [c8], [1.05, 0.05])
    HL = np.diag([-0.2, 2.0]) - l[0] * np.diag([2.0, 2.0]); a = c8[1](x); z = np.array([-a[1], a[0]]) / np.linalg.norm(a)
    out["ex12_8"] = dict(x=x, projected_hessian=z @ HL @ z, **{"lambda": l[0]})
    return out


@case("TC-NOC-24")
def tc_noc_24(inp, by_id):
    def stationary(lam, mu):
        # d/dt [2t - lam(2t^2-2) + (1/(2mu))(2t^2-2)^2] = 0  ->  (8/mu) t^3 - 4 lam t - (8/mu) t + 2 = 0
        rts = np.roots([8 / mu, 0, -4 * lam - 8 / mu, 2]); return np.sort(rts[abs(rts.imag) < 1e-12].real)
    s = stationary(0.0, inp["ex17_1"]["mu"])
    mu = inp["ex17_2"]["mu"]
    xb = brentq(lambda x: 1 - mu / x + mu / (1 - x), 1e-12, 0.5)
    s4 = stationary(inp["ex17_4"]["lambda_k"], inp["ex17_4"]["mu"])
    return dict(ex17_1_minimiser_t=s[0], ex17_1_local_max_t=s[1], ex17_2_x_mu=xb, ex17_4_minimiser_t=s4[0])


@case("TC-NOC-25")
def tc_noc_25(inp, by_id):
    f = lambda x: np.exp(np.prod(x)) - 0.5 * (x[0] ** 3 + x[1] ** 3 + 1) ** 2
    cons = [{"type": "eq", "fun": lambda x: np.sum(x ** 2) - 10}, {"type": "eq", "fun": lambda x: x[1] * x[2] - 5 * x[3] * x[4]},
            {"type": "eq", "fun": lambda x: x[0] ** 3 + x[1] ** 3 + 1}]
    r = minimize(f, inp["x0"], constraints=cons, method="SLSQP", tol=1e-14, options={"maxiter": 500})
    return dict(x_star=r.x, f_star=r.fun)


@case("TC-NOC-26")
def tc_noc_26(inp, by_id):
    f = lambda x: 2 * (x @ x - 1) - x[0]; c = lambda x: x @ x - 1
    gf = lambda x: np.array([4 * x[0] - 1, 4 * x[1]]); gc = lambda x: 2 * x
    xs = np.array([1.0, 0.0]); lam_s = gf(xs) @ gc(xs) / (gc(xs) @ gc(xs))
    th = inp["theta_deg"] * DEG; x = np.array([np.cos(th), np.sin(th)])
    K = np.block([[np.eye(2), -gc(x)[:, None]], [gc(x)[None, :], np.zeros((1, 1))]])     # B = I
    p = np.linalg.solve(K, np.r_[-gf(x), -c(x)])[:2]
    return dict(x_star=xs, lambda_star=lam_s, error_ratio=np.linalg.norm(x + p - xs) / np.linalg.norm(x - xs) ** 2,
                constraint_after_step=c(x + p), f_increase=f(x + p) - f(x))


@case("TC-NOC-27")
def tc_noc_27(inp, by_id):
    q = lambda x: 0.5 * x[0] ** 2 - 0.5 * x[1] ** 2; gq = lambda x: np.array([x[0], -x[1]])
    rows = [(0, 1, 0), (1, 2, -2), (5, -4, 10), (-1, 0, 3)]      # a.x + c >= 0
    feas = lambda x: all(a * x[0] + b * x[1] + cc >= -1e-9 for a, b, cc in rows)
    cand = []
    for i in range(4):                 # vertices
        for j in range(i + 1, 4):
            M = np.array([rows[i][:2], rows[j][:2]], float)
            if abs(np.linalg.det(M)) > 1e-12:
                v = np.linalg.solve(M, [-rows[i][2], -rows[j][2]])
                if feas(v): cand.append(v)
    x = min(cand, key=q)               # q is concave along x2, so the minimum is at a vertex
    act = [i for i, (a, b, cc) in enumerate(rows) if abs(a * x[0] + b * x[1] + cc) < 1e-9]
    lam = np.linalg.solve(np.array([rows[i][:2] for i in act], float).T, gq(x))
    L = dict(zip([i + 1 for i in act], lam))
    return dict(x_star=x, lambda_3=L.get(3, 0.0), lambda_4=L.get(4, 0.0))


@case("TC-NOC-28")
def tc_noc_28(inp, by_id):
    A = np.array(inp["A"], float); Am = A + np.diag(inp["E_diag"])
    e = np.sort(np.linalg.eigvalsh(Am))
    return dict(eig_A=np.sort(np.linalg.eigvalsh(A)), eig_modified=e, cond_modified=e[-1] / e[0])


@case("TC-NOC-29")
def tc_noc_29(inp, by_id):
    xk = inp["inconsistent"]["x_k"]
    upper = 1 - xk                         # x_k + p <= 1
    lower = -xk ** 2 / (2 * xk)            # x_k^2 + 2 x_k p >= 0
    # Fletcher: y^2 = (x-1)^3 >= 0 forces x >= 1; f = x^2 + (x-1)^3 has f' = 2x + 3(x-1)^2 > 0 on x >= 1
    xs = np.linspace(1, 10, 1001); assert np.all(2 * xs + 3 * (xs - 1) ** 2 > 0)
    return dict(inconsistent_bounds_on_p=dict(upper=upper, lower=lower), fletcher_solution=[1.0, np.sqrt(0.0)])


@case("TC-THO-01")
def tc_tho_01(inp, by_id):
    def branin(y):
        a, b, c, r, s, t = 1, 5.1 / (4 * np.pi ** 2), 5 / np.pi, 6, 10, 1 / (8 * np.pi)
        return a * (y[1] - b * y[0] ** 2 + c * y[0] - r) ** 2 + s * (1 - t) * np.cos(y[0]) + s
    bb = inp["branin_hoo"]; best = np.inf
    for u in np.linspace(*bb["y1"], 7):
        for v in np.linspace(*bb["y2"], 7):
            r = minimize(branin, [u, v], method="L-BFGS-B", bounds=[bb["y1"], bb["y2"]], options={"ftol": 1e-15, "gtol": 1e-12})
            best = min(best, r.fun)
    lo, hi = inp["rosenbrock_box"]
    r = minimize(_rosen, [0.0, 0.0], jac=_rosen_g, method="L-BFGS-B", bounds=[(lo, hi)] * 2, options={"gtol": 1e-12, "ftol": 1e-20})
    return dict(branin_min=best, rosenbrock_min=r.fun)


@case("TC-NOC-30")
def tc_noc_30(inp, by_id):
    f = lambda x: x[0] ** 3 + 3 * x[0] * x[1] ** 2
    g = lambda x: np.array([3 * x[0] ** 2 + 3 * x[1] ** 2, 6 * x[0] * x[1]])
    x, p = np.array(inp["x"], float), np.array(inp["p"], float)
    a = brentq(lambda a: f(x) + g(x + a * p) @ p - f(x + p), 1e-9, 1)   # mean value theorem, first-order form
    return dict(f_x_plus_p=f(x + p), alpha=a)


@case("TC-NOC-31")
def tc_noc_31(inp, by_id):
    n = inp["n"]
    def f(x):
        o, e = x[0::2], x[1::2]; return np.sum(100 * (e - o ** 2) ** 2 + (1 - o) ** 2)
    def g(x):
        o, e = x[0::2], x[1::2]; gr = np.zeros_like(x)
        gr[0::2] = -400 * o * (e - o ** 2) - 2 * (1 - o); gr[1::2] = 200 * (e - o ** 2); return gr
    r = minimize(f, -np.ones(n), jac=g, method="L-BFGS-B", options={"gtol": 1e-8, "ftol": 1e-20, "maxiter": 10000})
    return dict(x_star=r.x, f_star=r.fun)


# ----------------------------------------------------------------------------- G8 loads (BLU-06 above)
@case("TC-BLU-40")
def tc_blu_40(inp, by_id):
    W = inp["static_wheel_load_N"]
    # only the bump and rebound rows follow from a formula (multiples of the static load); the rest is table data
    return dict(loadcases_N=dict(bump_3g=[0, 0, 3 * W], rebound_2g=[0, 0, -2 * W]), bump_3g_check_N=3 * W)


# ----------------------------------------------------------------------------- G9 load transfer
@case("TC-MIL-40")
def tc_mil_40(inp, by_id):
    W, ff, ay = inp["W_lb"], inp["front_fraction"], inp["Ay_g"]
    flt_f = 2 * ay * inp["h_eF_in"] / inp["t_F_in"]; flt_r = 2 * ay * inp["h_eR_in"] / inp["t_R_in"]
    wf, wr = W * ff / 2, W * (1 - ff) / 2
    return dict(FLT_front=flt_f, FLT_rear=flt_r, F_zLF=wf * (1 + flt_f), F_zRF=wf * (1 - flt_f), F_zLR=wr * (1 + flt_r),
                F_zRR=wr * (1 - flt_r), lift_Ay_g=min(inp["t_F_in"] / (2 * inp["h_eF_in"]), inp["t_R_in"] / (2 * inp["h_eR_in"])))


@case("TC-MIL-41")
def tc_mil_41(inp, by_id):
    W, t, h, zR = inp["W_s_lb"], inp["t_in"], inp["h_in"], inp["z_RR_in"]; out = {}
    for name, c in inp["cases"].items():
        fF = c["KF_over_KR"] / (1 + c["KF_over_KR"]); a = c["a_over_l"]; row = []
        for zF in inp["z_RF_in"]:
            H = h - zF - a * (zR - zF)
            row += [W / t * (H * fF + (1 - a) * zF), W / t * (H * (1 - fF) + a * zR)]
        out[name] = row
    return dict(dW_lb_per_g=out)


@case("TC-MIL-42")
def tc_mil_42(inp, by_id):
    a = inp["p18_2"]; b = inp["p18_4"]; c = inp["p10_5"]; d = inp["p20_1"]
    V = b["V_mph"] * 22 / 15; ay = V ** 2 / (b["R_ft"] * b["g"]); th = b["bank_deg"] * DEG
    dF = c["W"] * c["h"] / c["L"]                       # front gain at 1 g, three-wheeler: 2 front corners, 1 rear
    front = 2 * c["corner_lb"] + dF; rear = c["corner_lb"] - dF
    dW = d["mu"] * d["W"] * d["h"] / d["L"]
    return dict(p18_2=dict(static_front_wheel=a["W"] * a["front_fraction"] / 2, static_rear_wheel=a["W"] * (1 - a["front_fraction"]) / 2,
                           longitudinal_LT=a["h"] / a["L"] * a["W"] * a["A"], lateral_LT=a["h"] / a["t"] * a["W"] * a["A"]),
                p18_4=dict(Ay_g=ay, normal_load=b["W"] * (np.cos(th) + ay * np.sin(th)), in_plane_lateral=b["W"] * (ay * np.cos(th) - np.sin(th))),
                p10_5=dict(front_brake_fraction=front / (front + rear)),
                p20_1=dict(delta_W=dW, front_brake_fraction=(d["W"] / 2 + dW) / d["W"]))


@case("TC-MIL-43")
def tc_mil_43(inp, by_id):
    W = inp["W_lb"]; out = {}
    # (a) all corners equal -> CG; (b) same CG plus the wedge equation -> corners. Order LF, RF, LR, RR.
    a_over_l = (2 * W / 4) / W; y_over_t = (2 * W / 4) / W
    for k in inp["k_values_lb"]:
        M = np.array([[1, 1, 1, 1], [0, 0, 1, 1], [0, 1, 0, 1], [-1, 1, 1, -1]], float)
        F = np.linalg.solve(M, [W, a_over_l * W, y_over_t * W, k])
        out[f"k_{int(k)}"] = dict(F_zLF=F[0], F_zRF=F[1], F_zLR=F[2], F_zRR=F[3], a_over_l=(F[2] + F[3]) / W, y_over_t=(F[1] + F[3]) / W)
    return out


@case("TC-GIL-40")
def tc_gil_40(inp, by_id):
    e1, e2 = inp["ex1_1"], inp["ex1_2"]
    W = e2["Wfs"] + e2["Wrs"]; c = e2["L"] * e2["Wfs"] / W; th = np.arctan(e2["grade"])
    dyn = W * (e2["h"] * e2["ax_ft_s2"] / e2["g"] + e2["h"] * np.sin(th)) / e2["L"]
    return dict(ex1_1_b_in=e1["L"] * e1["Wrs"] / (e1["Wfs"] + e1["Wrs"]),
                ex1_2_Wf=W * c * np.cos(th) / e2["L"] - dyn, ex1_2_Wr=W * (e2["L"] - c) * np.cos(th) / e2["L"] + dyn)


@case("TC-GIL-41")
def tc_gil_41(inp, by_id):
    v = inp["valve"]; out = {k: [] for k in ("P_r", "F_xf", "F_xr", "D_x_g", "W_f", "mu_f", "mu_r", "efficiency")}
    for Pf in inp["P_f_psi"]:
        Pr = Pf if Pf <= v["knee_psi"] else v["knee_psi"] + v["slope"] * (Pf - v["knee_psi"])
        Fxf = 2 * inp["front_gain"] * Pf / inp["r"]; Fxr = 2 * inp["rear_gain"] * Pr / inp["r"]
        D = (Fxf + Fxr) / inp["W"]; dW = D * inp["W"] * inp["h"] / inp["L"]
        Wf, Wr = inp["Wfs"] + dW, inp["Wrs"] - dW; mf, mr = Fxf / Wf, Fxr / Wr
        for k, x in zip(out, (Pr, Fxf, Fxr, D, Wf, mf, mr, D / max(mf, mr))):
            out[k].append(x)
    return out


@case("TC-GIL-42")
def tc_gil_42(inp, by_id):
    v, tr, mu = inp["van"], inp["trailer"], inp["mu"]
    W = v["Wf"] + v["Wr"]; L = v["L"]; b = L * v["Wr"] / W; c = L - b
    Wb = tr["axle"] + tr["hitch"]; f = tr["hitch"] * tr["Lt"] / Wb      # trailer CG ahead of its axle
    def loads(th):     # Gillespie Ex 1-3 eqs (1)-(4), small angles: sin = th, cos = 1
        Fxb = Wb * th
        Fzb = (Wb * f - Wb * tr["h3"] * th + Fxb * v["h2"]) / tr["Lt"]
        Wf = (W * c - W * v["h1"] * th - Fzb * v["d"] - Fxb * v["h2"]) / L
        Wr = (W * v["h1"] * th + W * b + Fzb * (L + v["d"]) + Fxb * v["h2"]) / L
        return Wf, Wr
    fwd = brentq(lambda th: mu * loads(th)[0] - (W + Wb) * th, 0, 0.5)
    rwd = brentq(lambda th: mu * loads(th)[1] - (W + Wb) * th, 0, 0.5)
    return dict(fwd_grade=fwd, rwd_grade=rwd, awd_grade=mu * W / (W + Wb))


@case("TC-GIL-43")
def tc_gil_43(inp, by_id):
    out = dict(threshold_factor=1 / (1 + inp["R_phi_rad_per_g"] * (1 - inp["hr_over_h"])))
    if "tip" in inp:   # rigid vehicle tips when the CG is over the outer contact line: tan(phi) = (t/2)/h
        out["rigid_tip_angle_deg"] = np.degrees(np.arctan2(inp["tip"]["t_in"] / 2, inp["tip"]["h_in"]))
    return out


# ----------------------------------------------------------------------------- G10 background
@case("TC-GIL-50")
def tc_gil_50(inp, by_id):
    g = 32.2; L = inp["L_ft"]; Cf, Cr = inp["C_alpha_f"], inp["C_alpha_r"]
    K = inp["Wf_per_wheel"] / Cf - inp["Wr_per_wheel"] / Cr
    V = 88.0; den = 1 + K * V ** 2 / (57.3 * L * g)
    b = L * inp["Wr_per_wheel"] / (inp["Wf_per_wheel"] + inp["Wr_per_wheel"])
    out = dict(K_deg_per_g=K, V_char_ft_s=np.sqrt(57.3 * L * g / K), ay_gain_60mph_g_per_deg=V ** 2 / (57.3 * L * g) / den,
               yaw_gain_60mph=V / L / den, neutral_steer_point_ft=Cr * L / (Cf + Cr) - b)
    if "W_f_axle" in inp:   # Eq 6-23: beta = 57.3 c/R - W_r V^2/(C_alpha_r,axle g R), c = CG to rear axle
        Wf, Wr, R, Vb = inp["W_f_axle"], inp["W_r_axle"], inp["R_ft"], inp["V_ft_s"]
        c_cg = L * Wf / (Wf + Wr)
        out["sideslip_R800_60mph_deg"] = 57.3 * c_cg / R - Wr * Vb ** 2 / (2 * Cr * g * R)
    return out


@case("TC-GIL-52")
def tc_gil_52(inp, by_id):
    e = inp["ex3_1"]; m = e["W"] / 32.2; D = e["F_b"] / m; C = inp["ex3_2"]["C"]
    return dict(Dx_ft_s2=D, SD_ft=e["V0_ft_s"] ** 2 / (2 * D), ts_s=e["V0_ft_s"] / D, energy_ft_lb=0.5 * m * e["V0_ft_s"] ** 2,
                SD_with_drag_ft=m / (2 * C) * np.log(1 + C * e["V0_ft_s"] ** 2 / e["F_b"]))


@case("TC-GIL-53")
def tc_gil_53(inp, by_id):
    w = inp["wheelbase_filter"]; fV = w["V_mph"] * 22 / 15 / w["L_ft"]
    return dict(bounce_nulls_Hz=[(n - 0.5) * fV for n in (1, 2, 3)], pitch_nulls_Hz=[n * fV for n in (1, 2, 3)])


@case("TC-GIL-54")
def tc_gil_54(inp, by_id):
    s = inp["shm"]; w = 2 * np.pi * s["f_Hz"]; ff = inp["energy_free_fall"]; ng = inp["energy_no_gravity"]
    a_ff = ff["S_g_in"] / ff["S_in"]; a_ng = ng["V_i_in_s"] ** 2 / (2 * ng["g_in_s2"] * ng["S_in"])
    return dict(accel_g=inp["accel_vs_deflection"]["sudden_push_in"] / inp["accel_vs_deflection"]["static_deflection_in"],
                shm_velocity_in_s=w * s["amplitude_in"], shm_accel_g=w ** 2 * s["amplitude_in"] / s["g_in_s2"],
                coulomb_amplitude_after_one_cycle_in=inp["coulomb"]["x0_in"] - 4 * inp["coulomb"]["F_over_k_in"],
                damped_over_undamped_frequency=np.sqrt(1 - inp["viscous"]["b"] ** 2),
                free_fall_a_g=a_ff, free_fall_efficiency=(a_ff + 1) / (ff["A_g"] + 1),
                no_gravity_a_g=a_ng, no_gravity_efficiency=a_ng / ng["A_g"],
                janeway_amplitude_in=2 / inp["janeway"]["f_Hz"] ** 3)


@case("TC-BLU-50")
def tc_blu_50(inp, by_id):
    r = inp["relax"]; dz = r["Fz_N"] / r["kz_N_per_mm"]; Re = r["Ru_mm"] - dz / 3
    R, g = inp["circle_R_m"], inp["g"]
    ay = lambda laps: 4 * np.pi ** 2 * R / (np.array(laps) ** 2 * g)
    A, B = ay(inp["laps_A_s"]), ay(inp["laps_B_s"])
    out = dict(deflection_mm=dz, Re_mm=Re, lag_s=np.pi * Re / 1000 / (r["V_kmh"] / 3.6),   # half a revolution
               mean_Ay_A_g=A.mean(), mean_Ay_B_g=B.mean(), std_sample_g=A.std(ddof=1))
    if "alias" in inp:
        out["alias_Hz"] = abs(inp["alias"]["f_signal_Hz"] - inp["alias"]["f_sample_Hz"])
    return out


@case("TC-ZIE-01")
def tc_zie_01(inp, by_id):
    V = inp["V_kmh"] / 3.6
    return dict(downforce_kgf=0.5 * inp["rho"] * inp["C_L"] * inp["A_m2"] * V ** 2 / 9.81,
                sprung_mass_kg=inp["total_mass_kg"] - 4 * inp["unsprung_per_wheel_kg"])


# ----------------------------------------------------------------------------- Oberkampf & Roy (TC-OBR)
def _osc_state(m, c, k, x0, v0, F0, t_on, t_off, t):
    """Exact (x, v, a) of m x'' + c x' + k x = F(t), F = F0 on [t_on, t_off] else 0 (piecewise matrix exponential)."""
    from scipy.linalg import expm
    A = np.array([[0.0, 1.0], [-k / m, -c / m]])
    z, tt = np.array([x0, v0], float), 0.0
    for t1, F in ((t_on, 0.0), (t_off, F0), (np.inf, 0.0)):
        t1 = min(t1, t)
        if t1 > tt:
            M = np.zeros((3, 3)); M[:2, :2] = A; M[1, 2] = F / m
            E = expm(M * (t1 - tt)); z = E[:2, :2] @ z + E[:2, 2]; tt = t1
        if tt >= t:
            break
    F_now = F0 if t_on <= t <= t_off else 0.0
    return z[0], z[1], (F_now - c * z[1] - k * z[0]) / m


def _osc_args(inp):
    return (inp["c_Ns_per_m"], inp["k_N_per_m"], inp["x0_m"], inp["v0_m_per_s"], inp["F_N"], inp["F_on_s"], inp["F_off_s"])


@case("TC-OBR-01")
def _obr01(inp, _):
    ms = np.random.default_rng(inp["seed"]).normal(inp["m_mean_kg"], inp["m_sd_kg"], inp["n_samples"])
    out = {}
    for t, tag in ((1.0, "t1"), (5.0, "t5")):
        S = np.array([_osc_state(m, *_osc_args(inp), t) for m in ms])
        for j, q in enumerate(("x", "v", "a")):
            out[f"{tag}_{q}_mean"] = S[:, j].mean(); out[f"{tag}_{q}_sd"] = S[:, j].std(ddof=1)
    return out


@case("TC-OBR-02")
def _obr02(inp, _):
    lo, hi = inp["m_interval_kg"]
    ms = np.linspace(lo, hi, inp["grid_points"])
    out = {}
    for t, tag in ((1.0, "t1"), (5.0, "t5")):
        S = np.array([_osc_state(m, *_osc_args(inp), t) for m in ms])
        for j, q in enumerate(("x", "v", "a")):
            out[f"{tag}_{q}_min"] = S[:, j].min(); out[f"{tag}_{q}_max"] = S[:, j].max()
    return out


@case("TC-OBR-03")
def _obr03(inp, _):
    from scipy import stats
    v = np.array(inp["V_exp_cm_per_min"], float); ym = inp["y_model_cm_per_min"]; n = v.size
    yb, s = v.mean(), v.std(ddof=1)
    t = stats.t.ppf(1 - (1 - inp["confidence"]) / 2, n - 1); h = t * s / np.sqrt(n); E = ym - yb
    return dict(n=n, ybar_e=yb, s=s, t_0p05_nu=t, half_width=h, E_tilde=E, mu_low=yb - h, mu_high=yb + h,
                E_low=E - h, E_high=E + h)


@case("TC-OBR-04")
def _obr04(inp, _):
    from scipy import stats
    from scipy.interpolate import CubicSpline
    T = np.array(inp["T_C"], float); V = np.array(inp["V_exp_cm_per_min"], float); n = T.size
    th2, th1 = np.polyfit(T, V, 1)
    res = V - (th1 + th2 * T)
    s = np.sqrt(res @ res / (n - 2))
    R2 = 1 - res @ res / np.sum((V - V.mean()) ** 2)
    F = stats.f.ppf(inp["confidence"], 2, n - 2)
    xb, sx2 = T.mean(), T.var(ddof=1)
    x = np.linspace(T.min(), T.max(), 40001)
    ye = th1 + th2 * x
    sci = s * np.sqrt(2 * F * (1 / n + (x - xb) ** 2 / ((n - 1) * sx2)))
    ym = CubicSpline(inp["model_T_C"], inp["model_V_cm_per_min"], bc_type="natural")(x)
    rel = np.abs((ym - ye) / ye); i = int(np.argmax(rel)); L = x[-1] - x[0]
    return dict(theta1=th1, theta2=th2, s_n_minus_2=s, R2=R2, F_2_7_0p9=F, xbar=xb, sx2=sx2, sqrt_2F=np.sqrt(2 * F),
                t_0p05_8=stats.t.ppf(0.95, n - 1), SCI_coefficient=s * np.sqrt(2 * F) / np.sqrt(n),
                SCI_factor=n / ((n - 1) * sx2), ci_avg_rel=np.trapezoid(np.abs(sci / ye), x) / L,
                ci_max_rel=abs(sci[i] / ye[i]), x_hat_C=x[i], avg_rel_error=np.trapezoid(rel, x) / L,
                max_rel_error=rel[i])


@case("TC-OBR-05")
def _obr05(inp, _):
    r, f = inp["sigma_random"], inp["sigma_flowfield"]
    tot = {k: float(np.hypot(r[k], f[k])) for k in r}
    p, q = inp["repeat_pair"]
    d1 = (p - q) / 2; eq1111 = (d1 ** 2 + d1 ** 2) / (2 * 1); unbiased = (p - q) ** 2 / (2 * 1)
    return dict(sigma_total=tot, pct_random={k: 100 * r[k] ** 2 / tot[k] ** 2 for k in r},
                pct_flowfield={k: 100 * f[k] ** 2 / tot[k] ** 2 for k in r}, eq11_11_over_unbiased=eq1111 / unbiased)


@case("TC-OBR-06")
def _obr06(inp, _):
    s = inp["sigma_norm"]; tot2 = sum(v ** 2 for v in s.values())
    return dict(sigma_total=np.sqrt(tot2), pct={k: 100 * v ** 2 / tot2 for k, v in s.items()},
                total_residuals=sum(inp["residual_counts"].values()))


@case("TC-OBR-07")
def _obr07(inp, _):
    P0 = {k: np.array(v, float) for k, v in inp["upright_design_mm"].items()}
    CH = {k: np.array(v, float) for k, v in inp["chassis_mm"].items()}
    c0 = np.array(inp["rotation_centre_mm"], float)
    names = ["LBJ", "UBJ", "TRO"]; ix = {k: 3 * i for i, k in enumerate(names)}
    links = [tuple(l) for l in inp["links"]]; inner = [tuple(l) for l in inp["upright_distances"]]

    def qhat(s):
        a = s / 40.0
        R = Rz(0.004 * np.sin(1.3 * a) + 0.002 * a) @ Ry(0.003 * np.cos(0.7 * a)) @ Rx(-0.02 * a + 0.006 * a * a)
        d = np.array([1.5 * np.sin(0.9 * a), -3.0 * a * a + 2.0 * a, s])
        return np.concatenate([R @ (P0[k] - c0) + c0 + d for k in names])

    def pts(q):
        return {k: q[ix[k]:ix[k] + 3] for k in names}

    def lengths(s):  # the manufactured "source terms": squared lengths as functions of travel
        P = pts(qhat(s))
        return ([np.sum((P[k] - CH[a]) ** 2) for k, a in links], [np.sum((P[a] - P[b]) ** 2) for a, b in inner], P["LBJ"][2])

    def phi(q, L):
        Lc, Li, z = L; P = pts(q)
        r = [(np.sum((P[k] - CH[a]) ** 2) - L2) / (2 * np.sqrt(L2)) for (k, a), L2 in zip(links, Lc)]
        r += [(np.sum((P[a] - P[b]) ** 2) - L2) / (2 * np.sqrt(L2)) for (a, b), L2 in zip(inner, Li)]
        return np.array(r + [P["LBJ"][2] - z])

    def jac(q, L, bug):
        Lc, Li, _ = L; P = pts(q); J = np.zeros((9, 9)); row = 0
        for (k, a), L2 in zip(links, Lc):
            J[row, ix[k]:ix[k] + 3] = (P[k] - CH[a]) / np.sqrt(L2); row += 1
        for (a, b), L2 in zip(inner, Li):
            g = (P[a] - P[b]) / np.sqrt(L2); J[row, ix[a]:ix[a] + 3] = g; J[row, ix[b]:ix[b] + 3] = -g; row += 1
        J[8, ix["LBJ"] + 2] = 1.0; J[0, 0] *= 1 + bug
        return J

    tol = inp["newton_tol_mm"]

    def newton(q, L, bug=0.0):
        for k in range(1, 41):
            dq = np.linalg.solve(jac(q, L, bug), -phi(q, L)); q = q + dq
            if np.abs(phi(q, L)).max() < tol and np.abs(dq).max() < tol:
                return q, k
        return q, 40

    def sweep(h, bug=0.0):
        s_lo, s_hi = inp["travel_mm"]; q = qhat(s_lo); err, its = 0.0, []
        for s in np.arange(s_lo + h, s_hi + 1e-9, h):
            q, k = newton(q, lengths(s), bug); err = max(err, np.abs(q - qhat(s)).max()); its.append(k)
        return err, its

    e5, it5 = sweep(inp["steps_mm"][0]); e25, it25 = sweep(inp["steps_mm"][1])
    eb, itb = sweep(inp["steps_mm"][0], inp["jacobian_bug"])

    def ang(q):
        v = q[ix["UBJ"]:ix["UBJ"] + 3] - q[ix["LBJ"]:ix["LBJ"] + 3]
        return np.degrees(np.arctan2(v[1], v[2]))

    s0, hs = inp["fd"]["s0_mm"], inp["fd"]["h_mm"]
    solve = lambda s: newton(qhat(s) + 0.3, lengths(s))[0]
    D = [(ang(solve(s0 + h)) - ang(solve(s0 - h))) / (2 * h) for h in hs]
    e = 1e-2
    exact = (-ang(qhat(s0 + 2 * e)) + 8 * ang(qhat(s0 + e)) - 8 * ang(qhat(s0 - e)) + ang(qhat(s0 - 2 * e))) / (12 * e)
    err = [d - exact for d in D]
    p_hat = [np.log(abs(err[i] / err[i + 1])) / np.log(2) for i in range(len(err) - 1)]
    f3, f2, f1 = D[-3], D[-2], D[-1]; r = 2.0
    ph = np.log((f3 - f2) / (f2 - f1)) / np.log(r); fb = f1 + (f1 - f2) / (r ** ph - 1)
    gci = 1.25 / (r ** 2 - 1) * abs(f2 - f1)
    return dict(max_pos_err_h5_mm=e5, max_pos_err_h2p5_mm=e25, newton_its_max=max(it5 + it25),
                max_pos_err_bug_mm=eb, bug_its_min=min(itb), bug_its_max=max(itb), p_hat=p_hat, p_hat_3grid=ph,
                re_effectivity=(f1 - fb) / (f1 - exact), gci_conservative=bool(gci >= abs(f1 - exact)))


@case("TC-OBR-08")
def _obr08(inp, _):
    flat = [x for sub in inp["subsystems"] for x in sub]
    cx = inp["cap_example"]; cap = min(cx["cv"], cx["sv"]) + 2
    r1 = inp["release1_projected"]
    return dict(triple=[min(flat), sum(flat) / len(flat), max(flat)], cap_example_val=min(cx["val"], cap),
                cap_example_uq=min(cx["uq"], cap), release1_triple=[min(r1), sum(r1) / len(r1), max(r1)])


# ----------------------------------------------------------------------------- driver
def evaluate(doc=None):
    doc = doc or load_cases()
    by_id = {c["id"]: c for c in doc["cases"]}
    rows = []
    for c in doc["cases"]:
        if c["id"] not in CHECKS:
            rows.append((c["id"], c["status"], "-", 0, 0, []))
            continue
        try:
            fails, missing, n = run_case(c, by_id)
        except Exception as exc:  # report, do not hide
            fails, missing, n = [f"exception: {exc!r}"], [], 0
        res = "FAIL" if fails else ("PARTIAL" if missing else "PASS")
        rows.append((c["id"], c["status"], res, n, len(missing), fails + [f"not recomputed: {m}" for m in missing]))
    return rows


def main(ids=None):
    rows = evaluate()
    print(f"{'case':<11} {'status':<13} {'result':<8} {'checked':>7} {'missing':>7}")
    print("-" * 52)
    for cid, st, res, n, nm, msgs in rows:
        if ids and cid not in ids:
            continue
        print(f"{cid:<11} {st:<13} {res:<8} {n:>7} {nm:>7}")
        for m in msgs:
            print("      ", m)
    cnt = {k: sum(1 for r in rows if r[2] == k) for k in ("PASS", "PARTIAL", "FAIL", "-")}
    bad = [r[0] for r in rows if r[1] == "verified" and r[2] != "PASS"]
    print(f"\n{len(rows)} cases: {cnt['PASS']} pass, {cnt['PARTIAL']} partial, {cnt['FAIL']} fail, {cnt['-']} not computable")
    print("verified but not PASS:", bad or "none")
    return 1 if bad or any(r[2] == "FAIL" and r[1] != "unverified" for r in rows) else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
