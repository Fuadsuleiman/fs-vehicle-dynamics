"""Extra independent re-computations for part-1 verification cases.

Covers cases not handled in cases_core.py / cases_dixon.py, and replaces two
functions whose earlier versions used ad-hoc formulas (Haug singularity test,
Dixon rigid-arm table fit range).  Every function returns a dict whose keys
match the `expected` block of the same case id in testcases/part1.yaml.
"""
import numpy as np
from scipy.optimize import brentq

import cases_dixon as dx


def tilde(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


def A_ep(p):
    """Rotation matrix from Euler parameters (Haug/Nikravesh), normalised first."""
    p = np.asarray(p, float) / np.linalg.norm(p)
    e0, e = p[0], p[1:]
    return (2 * e0**2 - 1) * np.eye(3) + 2 * (np.outer(e, e) + e0 * tilde(e))


def ep_from_e(e):
    e = np.asarray(e, float)
    return np.r_[np.sqrt(max(0.0, 1 - e @ e)), e]


# ----------------------------------------------------------------- Haug
def TC_HAU_06():
    """Haug Ex 3.1.2 slider-crank (crank 1, coupler l) with driver: det of the 6x6 Jacobian.
    Prob 3.7.4: l = 1, det changes sign between phi1 = 85 deg and 95 deg (bifurcation).
    Ex 3.7.3 / 5.2.5: lock-up of crank 2 / rod 1.9 at t = 0.0745 s, slider speed grows without bound."""
    def det(phi1, l=1.0):
        phi2 = np.pi / 2 - phi1          # assembled branch: sin(phi1) = l cos(phi2)
        J = np.array([[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 0, 0, 1, 0],
                      [1, 0, -np.sin(phi1), -1, 0, l * np.cos(phi2)],
                      [0, 1, np.cos(phi1), 0, -1, l * np.sin(phi2)],
                      [0, 0, 1, 0, 0, 0]], float)
        return float(np.linalg.det(J))
    t_lock = (np.arcsin(0.95) - np.pi / 4) / (2 * np.pi)

    def xdot(t):
        p = np.pi / 4 + 2 * np.pi * t
        s = 2 * np.sin(p)
        return 2 * np.pi * (-2 * np.sin(p) - s * 2 * np.cos(p) / np.sqrt(1.9**2 - s**2))
    return dict(det_phi1_85deg=det(np.radians(85)), det_phi1_95deg=det(np.radians(95)),
                det_formula_minus_l_sin_phi2_85deg=-np.sin(np.pi / 2 - np.radians(85)),
                lockup_time_rod19_s=t_lock,
                xdot_ratio_0p999_to_0p9=abs(xdot(0.999 * t_lock)) / abs(xdot(0.9 * t_lock)))


def TC_HAU_10():
    """Haug Sec 5.3.5: four-bar with follower 1.9 (D raised to (4, 0.1)), crank 2, coupler 4:
    lock-up when |B - D| = 5.9 (coupler and follower in line)."""
    D = np.array([4.0, 0.1])
    f = lambda t: np.linalg.norm(2 * np.array([np.cos(np.pi / 2 + 2 * np.pi * t), np.sin(np.pi / 2 + 2 * np.pi * t)]) - D) - 5.9
    t = brentq(f, 0.01, 0.25)
    return dict(lockup_time_s=t)


def TC_HAU_11():
    """Haug Ch 10 / 12 published spatial assemblies: closure residuals of the printed tables."""
    out = {}
    # 10.2.7 spatial slider-crank
    r1, p1 = np.array([0.00002, 0.09982, 0.12005]), [0.72090, 0.69306, 0.00004, -0.00004]
    r2, p2 = np.array([0.09993, 0.05183, 0.09998]), [0.88723, -0.21202, 0.39833, -0.09569]
    r3, p3 = np.array([0.19959, 0.00057, -0.00008]), [1.0, 0.0, -0.00012, -0.00025]
    A1, A2, A3 = A_ep(p1), A_ep(p2), A_ep(p3)
    res = [np.linalg.norm(r1 - [0, 0.1, 0.12]),
           np.linalg.norm(r1 + A1 @ [0, 0.08, 0] - r2 - A2 @ [-0.15, 0, 0]),       # spherical B
           np.linalg.norm((r2 + A2 @ [0.15, 0, 0])[1:]),                            # C on slider axis (y = z = 0)
           abs(np.linalg.norm(r2 + A2 @ [0.15, 0, 0] - r3 - A3 @ [1.0, 0, 0]) - 1.0)]
    out["slider_crank_10_2_max_residual_m"] = float(max(res))
    out["slider_crank_lockup_rod_length_m"] = float(np.hypot(0.1, 0.12) + 0.08)
    # 10.3.6 spatial four-bar
    rA = np.array([0.00016, 0.00005, -0.00027]); pA = [1.0, 0.00001, -0.00004, 0.00005]
    rB = np.array([-3.75300, -4.25020, 4.25530]); pB = [0.87944, -0.29098, -0.27410, -0.25910]
    rC = np.array([-5.75300, -8.50010, 3.25530]); pC = [0.60687, -0.36245, 0.36247, -0.60684]
    a1, a2, a3 = A_ep(pA), A_ep(pB), A_ep(pC)
    res = [np.linalg.norm(rA),
           np.linalg.norm(rA + a1 @ [0, 0, 2.0] - rB - a2 @ [0, 6.1, 0]),
           np.linalg.norm(rB + a2 @ [0, -6.1, 0] - rC - a3 @ [0, -3.7, 0]),
           np.linalg.norm(rC + a3 @ [0, 3.7, 0] - np.array([-4, -8.5, 0]))]
    out["four_bar_10_3_max_residual_m"] = float(max(res))
    # 12.6 governor steady state
    out["governor_coupler_length_m"] = float(np.hypot(0.08 * np.cos(np.pi / 4), 0.2 - 0.08 * np.sin(np.pi / 4) - 0.05))
    out["governor_ball_x_m"] = 0.16 * np.cos(np.pi / 4)
    # 12.5.9 vehicle static equilibrium: tie-rod length and lower-arm radius (front right)
    rc, Ac = np.array([0.0, 0.0, 0.5385]), A_ep(ep_from_e([-0.0065, 0.0, -0.0005]))
    rw, Aw = np.array([0.6014, 1.1761, 0.3449]), A_ep(ep_from_e([-0.0022, -0.0065, -0.001]))
    rr, Ar = np.array([0.0012, 1.2625, 0.1471]), A_ep(ep_from_e([-0.0065, 0.0, -0.0005]))
    tie = np.linalg.norm(rw + Aw @ [0.07, 0.155, -0.186] - rr - Ar @ [0.305, 0, 0])
    out["vehicle_tie_rod_length_m"] = float(tie)
    # 10.4.5 swash-plate compressor disk: e0 printed 1.96597, normalisation needs 0.96597
    out["compressor_disk_ep_norm_corrected"] = float(np.hypot(0.96597, -0.25844))
    return out


def TC_HAU_02():
    """Haug Ex 4.3.1, Tables 4.3.1-4.3.3 (wrapper over cases_core with book-sized outputs)."""
    import cases_core as cc
    r = cc.TC_HAU_02()
    r["case3_q_first9"] = r["case3_q"][:9]
    return r


def TC_HAU_15():
    """Haug Ex 3.4.1 gear set: R1 = 1, R2 = 2, theta1 = pi/6, theta2 = 7 pi/6, phi1 = 0, line of centres at -pi/2."""
    R1, R2, th1, th2 = 1.0, 2.0, np.pi / 6, 7 * np.pi / 6
    phi2 = ((-np.pi / 2) * (R1 + R2) - R1 * (0 + th1) + R2 * np.pi) / R2 - th2
    return dict(phi2_rad=phi2)


def TC_HAU_12():
    """Haug Ch 7 integrator arithmetic on xdot = x, x(0) = 1 (Tables 7.4.3-7.4.5)."""
    eul = lambda h: (1 + h) ** round(1 / h)
    h = 0.1; f = lambda x: x
    x = [1.0, 1.1]
    x.append(x[1] + h / 2 * (3 * f(x[1]) - f(x[0])))
    x.append(x[2] + h / 12 * (23 * f(x[2]) - 16 * f(x[1]) + 5 * f(x[0])))
    x.append(x[3] + h / 24 * (55 * f(x[3]) - 59 * f(x[2]) + 37 * f(x[1]) - 9 * f(x[0])))
    x1c = 1 + h / 2 * (f(1.1) + f(1.0))
    return dict(euler_h0p1_x1=eul(0.1), euler_h0p01_x1=eul(0.01), ab_start_x1_to_x4=x[1:5], am_x1_corrected=x1c)


def TC_HAU_13():
    """Haug Ex 6.1.2 composite pendulum (rod + disk with hole), polar inertia about centroid."""
    mr, Jr = 2.8, 2.8 / 12.0
    md = 8000 * 0.01 * np.pi * 0.25**2; mh = 8000 * 0.01 * np.pi * 0.125**2
    m = mr + md - mh
    yb = (mr * 0.5 + (md - mh) * 1.25) / m
    J = Jr + mr * (yb - 0.5)**2 + 0.5 * md * 0.25**2 + md * (1.25 - yb)**2 - 0.5 * mh * 0.125**2 - mh * (1.25 - yb)**2
    return dict(disk_mass_kg=md, hole_mass_kg=mh, centroid_m=yb, J_centroid_kgm2=J)


# ----------------------------------------------------------------- Nikravesh dynamics
def R2(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def TC_NIK_16():
    """Nikravesh Ex 9.1 force vector; Ex 9.2 spring between two free bodies (accelerations)."""
    sP = R2(np.radians(30)) @ np.array([-0.2, 0.3]); f = np.array([1.2, 0.5])
    nf = sP[0] * f[1] - sP[1] * f[0]
    g91 = [f[0], f[1] - 2 * 9.81, nf - 0.6]
    # Ex 9.2
    s1, s2 = np.array([0.15, 0]), np.array([0, 0.1])
    q1, q2 = np.array([-0.1, 0.2, 0.785]), np.array([0.1, 0.1, 0.262])
    P1 = q1[:2] + R2(q1[2]) @ s1; P2 = q2[:2] + R2(q2[2]) @ s2
    l = P2 - P1; L = np.linalg.norm(l); u = l / L; fs = 50 * (L - 0.2)
    f1 = fs * u; f2 = -f1                         # tension positive pulls P1 toward P2
    m1, mu1, m2, mu2 = 0.2, 0.03, 0.15, 0.02
    S1 = P1 - q1[:2]; S2 = P2 - q2[:2]
    n1 = S1[0] * f1[1] - S1[1] * f1[0]; n2 = S2[0] * f2[1] - S2[1] * f2[0]
    g1 = np.array([f1[0], f1[1] - m1 * 9.81, n1]); g2 = np.array([f2[0], f2[1] - m2 * 9.81, n2])
    qdd = np.r_[g1 / [m1, m1, mu1], g2 / [m2, m2, mu2]]
    return dict(ex91_g=g91, ex92_f1=f1.tolist(), ex92_n=[n1, n2], ex92_g1=g1.tolist(), ex92_g2=g2.tolist(),
                ex92_qdd=qdd.tolist())


def TC_NIK_17():
    """Nikravesh Ex 9.5: Ex 9.2 bodies joined by a rigid link of length 0.175 (multiplier, accelerations)."""
    s1, s2 = np.array([0.15, 0]), np.array([0, 0.1])
    q1, q2 = np.array([-0.1, 0.2, 0.785]), np.array([0.1, 0.1, 0.262])
    qd = np.array([0, 1.22, 0, -0.71, -2.06, 0])
    P1 = q1[:2] + R2(q1[2]) @ s1; P2 = q2[:2] + R2(q2[2]) @ s2
    l = P2 - P1; L = np.linalg.norm(l); u = l / L; fs = 50 * (L - 0.2)
    f1 = fs * u; f2 = -f1
    S1 = P1 - q1[:2]; S2 = P2 - q2[:2]
    g = np.r_[f1[0], f1[1] - 0.2 * 9.81, S1[0] * f1[1] - S1[1] * f1[0],
              f2[0], f2[1] - 0.15 * 9.81, S2[0] * f2[1] - S2[1] * f2[0]]
    a1, a2 = np.array([-0.05, -0.05]), np.array([-0.03, 0.0])
    Q1 = q1[:2] + R2(q1[2]) @ a1; Q2 = q2[:2] + R2(q2[2]) @ a2
    d = Q1 - Q2
    B = lambda p: np.array([[-np.sin(p), -np.cos(p)], [np.cos(p), -np.sin(p)]])
    J = 2 * np.r_[d, d @ (B(q1[2]) @ a1), -d, -(d @ (B(q2[2]) @ a2))]
    dd = qd[0:2] + qd[2] * B(q1[2]) @ a1 - qd[3:5] - qd[5] * B(q2[2]) @ a2
    gam = -2 * dd @ dd + 2 * d @ (R2(q1[2]) @ a1 * qd[2]**2 - R2(q2[2]) @ a2 * qd[5]**2)
    M = np.diag([0.2, 0.2, 0.03, 0.15, 0.15, 0.02])
    K = np.block([[M, -J[:, None]], [J[None, :], np.zeros((1, 1))]])
    sol = np.linalg.solve(K, np.r_[g, gam])
    lam = sol[6]
    fc1 = lam * J[0:2]
    return dict(rQ1=Q1.tolist(), rQ2=Q2.tolist(), jacobian_row=J.tolist(), gamma=gam, lam=lam,
                qdd=sol[:6].tolist(), fc1=fc1.tolist(), link_length_check=float(np.linalg.norm(d)))


# ----------------------------------------------------------------- Dixon rigid arm, book fit
def TC_DIX_07():
    """Dixon Table 11.13.1: 3-point quadratic fit of steer and camber at wheel-centre rise
    -0.1, 0, +0.1 m (reconstructed fit; reproduces the book's numerical column to <= 0.003)."""
    out = {}
    for name, t, p, d0, g0 in dx.RIGID_ARM_CASES:
        th, ph = t * dx.D2R, p * dx.D2R
        u = np.array([-np.cos(ph) * np.cos(th), -np.cos(ph) * np.sin(th), np.sin(ph)])
        A = np.array([0.45, 0, 0.]) if t > 45 else np.array([0, -0.6, 0.])
        a0 = np.array([np.cos(g0 * dx.D2R) * np.sin(d0 * dx.D2R), -np.cos(g0 * dx.D2R) * np.cos(d0 * dx.D2R), np.sin(g0 * dx.D2R)])

        def st(ang):
            R = dx._rot(u, ang); W = A + R @ (-A); a = R @ a0
            return W[2], np.arctan2(a[0], -a[1]), np.arcsin(a[2])
        s = 1.0 if st(1e-4)[0] > 0 else -1.0
        zs = [-0.1, 0.0, 0.1]
        angs = [brentq(lambda a: st(s * a)[0] - z, -1.5, 1.5) for z in zs]
        Z, Dl, G = np.array([st(s * a) for a in angs]).T
        cd = np.polyfit(Z, Dl - d0 * dx.D2R, 2); cg = np.polyfit(Z, G - g0 * dx.D2R, 2)
        out[name] = [cd[1] * dx.RADM_TO_DEGDM, cd[0] * dx.RADM2_TO_DEGDM2, cg[1] * dx.RADM_TO_DEGDM, cg[0] * dx.RADM2_TO_DEGDM2]
    return out


def TC_DIX_13():
    """Dixon Ch 2-4 arithmetic, Table 4.2.1 tyre contact geometry (R_U = 300 mm)."""
    r = dx.TC_DIX_13()
    flat = {}
    for k, v in r.items():
        if isinstance(v, dict):
            for kk, vv in v.items():
                flat[f"{k}_{kk}"] = vv
        else:
            flat[k] = v
    return flat
