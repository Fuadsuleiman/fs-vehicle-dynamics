"""Independent re-computation of the Dixon (2009) part-1 verification cases."""
import numpy as np
from scipy.optimize import fsolve

D2R = np.pi / 180
RADM_TO_DEGDM = 180 / np.pi / 10      # rad/m  -> deg/dm
RADM2_TO_DEGDM2 = 180 / np.pi / 100   # rad/m^2 -> deg/dm^2

# ---------------------------------------------------------------- Ch 5 steering
def TC_DIX_01():
    """Dixon 5.2 kinematic turning: L=2.8 m, delta=35 deg."""
    L, d = 2.8, 35 * D2R
    Rf, Rr = L / np.sin(d), L / np.tan(d)
    return dict(R_r=Rr, R_f=Rf, R_OT=Rf - Rr, R_OT_approx=L**2 / (Rf + Rr),
                theta_StA_ideal_rad=0.8 * 0.5, f_A_slope=1 / 0.4)

def _rot(axis, ang):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K

def TC_DIX_02():
    """Dixon 5.11 steer camber: KPI 1 deg (caster 0) and caster 1 deg (KPI 0) at 30 deg steer, left wheel."""
    out = {}
    d = 30 * D2R
    def eq511(ki, kc, delta):
        return (np.arccos(np.sin(ki) * np.cos(delta)) + ki + np.arccos(np.sin(kc) * np.sin(delta)) - np.pi)
    # exact geometry: left wheel, inward spin axis (0,-1,0); kingpin top inboard (KPI) / top rearward (caster)
    for tag, axis in (("kpi", (0, -np.sin(D2R), np.cos(D2R))), ("caster", (-np.sin(D2R), 0, np.cos(D2R)))):
        def steer_err(psi):
            a = _rot(axis, psi) @ np.array([0, -1.0, 0])
            return np.arctan2(a[0], -a[1]) - d                      # Dixon delta = atan(-l/m), left steer +
        psi = fsolve(steer_err, d)[0]
        a = _rot(axis, psi) @ np.array([0, -1.0, 0])
        out[f"{tag}_camber_change_deg_exact"] = np.degrees(np.arcsin(a[2]))   # Dixon camber +: top out
        out[f"{tag}_camber_change_deg_rightsteer_exact"] = None
        psi2 = fsolve(lambda p: np.arctan2(*(lambda v: (v[0], -v[1]))(_rot(axis, p) @ np.array([0, -1.0, 0]))) + d, -d)[0]
        a2 = _rot(axis, psi2) @ np.array([0, -1.0, 0])
        out[f"{tag}_camber_change_deg_rightsteer_exact"] = np.degrees(np.arcsin(a2[2]))
    out["eq5111_kpi_deg"] = np.degrees(eq511(D2R, 0, d))
    out["eq5111_caster_deg"] = np.degrees(eq511(0, D2R, d))
    out["approx_kpi_deg"] = np.degrees(0.5 * D2R * d**2)
    out["approx_caster_deg"] = np.degrees(D2R * d)
    return out

# ---------------------------------------------------------------- Ch 6/7 coefficients
def TC_DIX_03():
    """Dixon 6.2 measured bump steer example; 7.4 roll camber example; 14.9 R_B/S; 14.14 wheel rate."""
    return dict(eps_BS1_deg_per_m=0.3 / 0.075, eps_BS2_deg_per_m2_magnitude=0.5 / 0.075**2,
                LTR_LAX_m2_for_eH_minus5mm=0.005 / (4 * D2R),
                eps_BC_for_ARI_0p5=2 / 1.43 * (0.5 - 1),
                R_BS=1 - 0.1 * 1.0,
                K_basic_kN_per_m=0.5**2 * 128.0, K_rising_kN_per_m=8.0 * 2.0, K_total_kN_per_m=0.5**2 * 128.0 + 8.0 * 2.0,
                F_S_kN=0.5 * 8.0)

# ---------------------------------------------------------------- Ch 8 roll centres
def _grc(T, zL, zR, eL, eR):
    """Intersect the two swing-arm lines in body coordinates (B positive left, H up).
    Left contact (T/2 + ? ) -- Dixon: left contact at B=+T/2, right at B=-T/2; each line rises inboard with slope eps."""
    # left line: H = zL + (T/2 - B) eL ; right line: H = zR + (T/2 + B) eR
    A = np.array([[eL, 1.0], [-eR, 1.0]]); b = np.array([zL + T / 2 * eL, zR + T / 2 * eR])
    B, H = np.linalg.solve(A, b)
    return B, H

def TC_DIX_04():
    """Dixon 8.6 symmetric double bump example: T=1.40, e1=-0.6, zA=50 mm."""
    T, e1, z = 1.40, -0.6, 0.050
    e0 = 0.1   # any value: the changes do not depend on e0
    B0, H0 = _grc(T, 0, 0, e0, e0); B1, H1 = _grc(T, z, z, e0 + e1 * z, e0 + e1 * z)
    return dict(dH_body_mm=(H1 - H0) * 1e3, dZ_ground_mm=(H1 - z - H0) * 1e3, eps_H1_DB=1 + T / 2 * e1)

def TC_DIX_05():
    """Dixon 8.9 example 1 and 8.10 example 2 (GRC migration coefficients), by direct line intersection."""
    out = {}
    for tag, T, e0, e1 in (("ex1", 1.4, 0.14, -0.70), ("ex2", 1.46, 0.06, -0.70)):
        def roll(phi):
            zR = T / 2 * phi; zL = -zR
            return _grc(T, zL, zR, e0 + e1 * zL, e0 + e1 * zR)
        h = 1e-4
        Bp, Hp = roll(h); Bm, Hm = roll(-h); B0, H0 = roll(0)
        eB1 = (Bp - Bm) / (2 * h); eH2 = (Hp - 2 * H0 + Hm) / (2 * h * h)
        closed_B1 = -T / 2 * (1 + T / 2 * e1) / e0
        closed_H2 = -T**2 / 4 * e1 / e0 * (1 + T / 2 * e1)
        out[tag] = dict(H0=H0, eps_B1_Roll=eB1, eps_H2_Roll=eH2, c_P=eH2 / eB1**2,
                        closed_eps_B1_Roll=closed_B1, closed_eps_H2_Roll=closed_H2)
        # single (left) bump
        sb = lambda zl: _grc(T, zl, 0, e0 + e1 * zl, e0)
        out[tag]["eps_B1_SB"] = (sb(h)[0] - sb(-h)[0]) / (2 * h)
        out[tag]["eps_H1_SB"] = (sb(h)[1] - sb(-h)[1]) / (2 * h)
        out[tag]["eps_B1_SB_book_formula"] = 1 / (2 * e0) + T / 2 * e1
        out[tag]["eps_B1_SB_corrected_formula"] = 1 / (2 * e0) + T * e1 / (4 * e0)
        db = lambda z: _grc(T, z, z, e0 + e1 * z, e0 + e1 * z)
        out[tag]["eps_Z1_DB"] = (db(h)[1] - h - (db(-h)[1] + h)) / (2 * h)
        out[tag]["eps_H1_DB"] = (db(h)[1] - db(-h)[1]) / (2 * h)
    return out

# ---------------------------------------------------------------- Ch 11 single arm
def TC_DIX_06():
    """Dixon 11.4 trailing-arm examples, 11.7 low-pivot example, 11.9 Ford swing-axle example."""
    return dict(tr_eps_BS1_radm=-0.05 / 0.45, tr_eps_BS1_degdm=-0.05 / 0.45 * RADM_TO_DEGDM,
                tr_eps_BS2_radm2=0.02 / (2 * 0.45**2), tr_eps_BS2_degdm2=0.02 / (2 * 0.45**2) * RADM2_TO_DEGDM2,
                lp_eps_BS2_radm2=-0.30 / (2 * 0.45**2), lp_eps_BS1_radm=(0.30 - 0.15) * -0.30 / (2 * 0.45**2),
                lp_eps_BS1_degdm=(0.30 - 0.15) * -0.30 / (2 * 0.45**2) * RADM_TO_DEGDM,
                ford_eps_BS1_bias_degdm=0.15 * 1.7 * RADM_TO_DEGDM, ford_eps_BS1_radial_degdm=0.05 * 1.7 * RADM_TO_DEGDM,
                ford_phiAx_bias_deg=np.degrees(-0.15 * 1.7 * 0.6), ford_phiAx_radial_deg=np.degrees(-0.05 * 1.7 * 0.6),
                ford_eps_BC1_degdm=-1.7 * RADM_TO_DEGDM)

def rigid_arm(theta_deg, phi_deg, d0_deg, g0_deg, h=1e-3):
    """Local bump coefficients of a rigid arm (Dixon 11.12 method), left wheel, wheel centre at origin.
    Pivot axis direction (Dixon 11.2): l=-cos(phi)cos(theta), m=-cos(phi)sin(theta), n=sin(phi).
    Trailing types (theta>45): axis through (0.45,0,0) (pitch arm length 0.45 m).
    Transverse types: axis through (0,-0.6,0) (arm radius 0.6 m).  Bump = wheel-centre rise."""
    th, ph = theta_deg * D2R, phi_deg * D2R
    u = np.array([-np.cos(ph) * np.cos(th), -np.cos(ph) * np.sin(th), np.sin(ph)])
    A = np.array([0.45, 0, 0.]) if theta_deg > 45 else np.array([0, -0.6, 0.])
    d0, g0 = d0_deg * D2R, g0_deg * D2R
    a0 = np.array([np.cos(g0) * np.sin(d0), -np.cos(g0) * np.cos(d0), np.sin(g0)])
    def state(ang):
        R = _rot(u, ang); W = A + R @ (-A); a = R @ a0
        return W[2], np.arctan2(a[0], -a[1]), np.arcsin(a[2])
    # pick rotation sign so that +ang = bump
    s = 1.0 if state(1e-4)[0] > 0 else -1.0
    angs = np.linspace(-h, h, 9) * s
    Z, Dl, Gm = np.array([state(a) for a in angs]).T
    cd = np.polyfit(Z, Dl - d0, 4); cg = np.polyfit(Z, Gm - g0, 4)
    return dict(eps_BS1=cd[3] * RADM_TO_DEGDM, eps_BS2=cd[2] * RADM2_TO_DEGDM2,
                eps_BC1=cg[3] * RADM_TO_DEGDM, eps_BC2=cg[2] * RADM2_TO_DEGDM2)

RIGID_ARM_CASES = [
    ("pure_trailing", 90, 0, 0, 0), ("trailing_sloped", 90, 5, 0, 0), ("pure_trailing_angles", 90, 0, 2, 2),
    ("semi_trailing", 72, 0, 0, 0), ("semi_trailing_sloped", 72, 5, 0, 0), ("semi_trailing_angles", 72, 0, 2, 2),
    ("pure_transverse", 0, 0, 0, 0), ("transverse_sloped", 0, 5, 0, 0), ("pure_transverse_angles", 0, 0, 2, 2),
    ("semi_transverse", 15, 0, 0, 0), ("semi_transverse_sloped", 15, 5, 0, 0), ("semi_transverse_angles", 15, 0, 2, 2)]

def TC_DIX_07():
    """Dixon Table 11.13.1 rigid-arm cases: exact local derivatives at static (reconstructed geometry)."""
    return {name: rigid_arm(t, p, d, g) for name, t, p, d, g in RIGID_ARM_CASES}

# ---------------------------------------------------------------- Ch 12 double arm
def TC_DIX_08():
    """Dixon Table 12.9.1 double-wishbone 2D design process."""
    HU, HL = 0.390, 0.210; HS, HD = HU + HL, HU - HL; HM = HS / 2; f = HS / HD
    e0, e1, c1, c2 = 0.100, -2.500, -0.700, -3.000
    tYD = -HD * c1; tYS = f * tYD - 2 * e0
    SYD = -2 * HD * c2; SYS = f * SYD - 2 * e1
    SYU, SYL = (SYS + SYD) / 2, (SYS - SYD) / 2
    return dict(H_BJS=HS, H_BJM=HM, H_BJD=HD, f_BJH=f, theta_YD_deg=np.degrees(tYD), theta_YS_deg=np.degrees(tYS),
                theta_YU_deg=np.degrees((tYS + tYD) / 2), theta_YL_deg=np.degrees((tYS - tYD) / 2),
                S_YS=SYS, S_YD=SYD, L_YU=1 / SYU, L_YL=1 / SYL)

def _dw2d(phi, E0):
    d = D2R
    U = np.array([0.61, 0.42]); L = np.array([0.63, 0.18])
    C = U - 0.2 * np.array([np.cos(8 * d), np.sin(8 * d)]); A = L - 0.3 * np.array([np.cos(d), np.sin(d)])
    B = A + 0.3 * np.array([np.cos(d + phi), np.sin(d + phi)])
    rBD = np.linalg.norm(U - L); dv = B - C; dd = np.linalg.norm(dv)
    a = (0.2**2 - rBD**2 + dd**2) / (2 * dd); hh = np.sqrt(0.2**2 - a**2)
    P = C + a * dv / dd; perp = np.array([-dv[1], dv[0]]) / dd
    Dp = min([P + hh * perp, P - hh * perp], key=lambda q: np.linalg.norm(q - U))   # branch: nearest design
    g = np.arctan2(*(Dp - B)[::-1]) - np.arctan2(*(U - L)[::-1])
    E = B + np.array([[np.cos(g), -np.sin(g)], [np.sin(g), np.cos(g)]]) @ (E0 - L)
    return E, g

def TC_DIX_09():
    """Dixon Table 12.10.2 2D double wishbone (right wheel front view), contact point E0=(0.700,0)."""
    E0 = np.array([0.7, 0.0]); out = {}
    for tag, rng, n in (("local", 0.005, 21), ("wide_0p03", 0.03, 21)):
        z, s, gm = [], [], []
        for p in np.linspace(-rng, rng, n):
            E, g = _dw2d(p, E0); z.append(E[1]); s.append(E[0] - E0[0]); gm.append(-g)
        pc = np.polyfit(z, gm, 2); ps = np.polyfit(z, s, 2)
        out[tag] = dict(eps_BScd0=ps[1], eps_BScd1=2 * ps[0], eps_BC1=pc[1], eps_BC2=pc[0])
    # analytic (Table 12.8.3) with the book's inputs
    HS, HD = 0.6, 0.24; f = HS / HD
    tU, tL = 8 * D2R, 1 * D2R; SU, SL = 1 / 0.2, 1 / 0.3
    out["analytic"] = dict(eps_BScd0=0.5 * (f * (tU - tL) - (tU + tL)), eps_BScd1=0.5 * (f * (SU - SL) - (SU + SL)),
                           eps_BC1=-(tU - tL) / HD, eps_BC2=-(SU - SL) / (2 * HD))
    return out

def _strut(phi):
    d = D2R; Dp = np.array([0.482, 0.710]); B0 = np.array([0.606, 0.196]); LAB = 0.28; th0 = -1.0 * d
    A = B0 - LAB * np.array([np.cos(th0), np.sin(th0)]); F0 = np.array([0.7, 0.0])
    u0 = np.array([-np.sin(16 * d), np.cos(16 * d)]); n0 = np.array([u0[1], -u0[0]]); e = (B0 - Dp) @ n0
    B = A + LAB * np.array([np.cos(th0 + phi), np.sin(th0 + phi)])
    r = B - Dp; L = np.linalg.norm(r); ang = np.arctan2(r[1], r[0]); b0 = np.arctan2(u0[1], u0[0])
    b = min([ang + np.arcsin(e / L), ang + np.pi - np.arcsin(e / L)], key=lambda c: abs(np.angle(np.exp(1j * (c - b0)))))
    g = b - b0
    F = B + np.array([[np.cos(g), -np.sin(g)], [np.sin(g), np.cos(g)]]) @ (F0 - B0)
    return F, g

def TC_DIX_10():
    """Dixon Table 12.15.3 2D strut: book numerical column = 3-point fit at lower-arm angle -0.3, 0, +0.3 rad."""
    out = {}
    for tag, pts in (("fit_3pt_0p3rad", np.array([-0.3, 0, 0.3])), ("local", np.linspace(-0.005, 0.005, 21))):
        z, s, gm = [], [], []
        for p in pts:
            F, g = _strut(p); z.append(F[1]); s.append(F[0] - 0.7); gm.append(-g)
        pc = np.polyfit(z, gm, 2); ps = np.polyfit(z, s, 2)
        out[tag] = dict(eps_BC1=pc[1], eps_BC2=pc[0], eps_BScd0=ps[1], eps_BScd1=2 * ps[0])
    return out

# ---------------------------------------------------------------- Ch 13 rigid axle
_B1 = np.array([[0.6, 0.3, 0.25], [0.3, 0.2, 0.4], [0.3, -0.2, 0.4], [0.6, -0.3, 0.25]])
_A1 = np.array([[0.1, 0.5, 0.2], [0.05, 0.07, 0.4], [0.05, -0.07, 0.4], [0.1, -0.5, 0.2]])
_B2 = np.array([[0.6, 0.5, 0.25], [0.3, 0, 0.5], [-0.1, -0.4, 0.35], [0.6, -0.5, 0.25]])
_A2 = np.array([[0.1, 0.35, 0.2], [0.05, 0, 0.5], [-0.1, 0.4, 0.32], [0.1, -0.35, 0.2]])
_c = np.array([0, 0, 0.3])
def _Rx(a): return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
def _Ry(a): return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
def _Rz(a): return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])

def _axle_pose(q, heave, roll):
    X, Y, d, p = q
    return _Rz(d) @ _Rx(roll) @ _Ry(p), np.array([X, Y, heave])

def _axle_solve(B, A, heave, roll, history=False):
    L0 = np.linalg.norm(A - B, axis=1)
    def E(q):
        R, t = _axle_pose(q, heave, roll)
        return np.linalg.norm((R @ (A - _c).T).T + _c + t - B, axis=1) - L0
    q = np.zeros(4); hist = [float(np.sum(abs(E(q))))]
    for it in range(8):
        J = np.zeros((4, 4))
        for k in range(4):
            dq = np.zeros(4); dq[k] = 1e-7; J[:, k] = (E(q + dq) - E(q - dq)) / 2e-7
        q = q - np.linalg.solve(J, E(q)); hist.append(float(np.sum(abs(E(q)))))
    return (q, hist) if history else q

def TC_DIX_11():
    """Dixon 13.9-13.11 rigid axles 1 and 2: pose at heave 0.05 m + roll 6 deg, coefficients, roll scrub."""
    out = {}
    for tag, B, A in (("axle1", _B1, _A1), ("axle2", _B2, _A2)):
        q, hist = _axle_solve(B, A, 0.05, 6 * D2R, history=True)
        out[tag] = dict(surge=q[0], sway=q[1], steer_deg=np.degrees(q[2]), pitch_about_axle_line_deg=np.degrees(q[3]),
                        initial_total_abs_error=hist[0], error_history=hist[:5])
        hs = np.linspace(-0.1, 0.1, 11)
        Qh = np.array([_axle_solve(B, A, h, 0.0) for h in hs]); Qr = np.array([_axle_solve(B, A, 0.0, r) for r in hs])
        fit = lambda x, y: np.polyfit(x, y, 2)[::-1][1:].tolist()   # [C1, C2]
        out[tag].update(heave_surge=fit(hs, Qh[:, 0]), heave_sway=fit(hs, Qh[:, 1]), heave_steer=fit(hs, Qh[:, 2]),
                        roll_surge=fit(hs, Qr[:, 0]), roll_sway=fit(hs, Qr[:, 1]), roll_steer=fit(hs, Qr[:, 2]))
        # roll lateral scrub of the wheel bottom points (wheel centres minus 0.3 m) relative to the body
        def bottom_y(r, side):
            q = _axle_solve(B, A, 0.0, r); R, t = _axle_pose(q, 0.0, r)
            Pw = np.array([0, 0.68 * side, 0.3]); Pb = R @ (Pw - _c) + _c + t + R @ np.array([0, 0, -0.3])
            return Pb[1] - 0.68 * side
        yl = [bottom_y(r, 1) for r in hs]; yr = [bottom_y(r, -1) for r in hs]
        out[tag]["roll_scrub_Y_left_C1"] = np.polyfit(hs, yl, 2)[1]
        out[tag]["roll_scrub_Y_right_C1"] = np.polyfit(hs, yr, 2)[1]
        Lu = (A - B) / np.linalg.norm(A - B, axis=1)[:, None]
        out[tag]["static_sensitivity_dL_dX_dY"] = Lu[:, :2].tolist()
    return out

# ---------------------------------------------------------------- Ch 17 iteration
def TC_DIX_12():
    """Dixon Table 17.12.1 polynomial and Table 17.13.1 fixed-point iteration; Wallis equation."""
    C = [-0.213431204422253, 1.06535142457698, -0.858178364024349, 5.51778621761935, -16.4240250458009, 20.5603137932280]
    f = lambda x: sum(c * x**k for k, c in enumerate(C))
    x = 0.1; it = []
    for k in range(40):
        x = x - f(x); it.append(x)
    root = x
    from scipy.optimize import brentq
    w = brentq(lambda x: x**3 - 2 * x - 5, 2, 3)
    xw = 2.0
    for k in range(30): xw = (2 * xw + 5) ** (1 / 3)
    return dict(fpi_iterates=it[:4], fpi_root=root, f_at_printed_root=f(0.20999750552608684),
                newton_root=brentq(f, 0.15, 0.25), wallis_root=w, wallis_fpi=xw)

# ---------------------------------------------------------------- Ch 2-4 arithmetic (road, tyre)
def TC_DIX_13():
    """Dixon Ch.2-4 worked arithmetic: dividing frequency, ramps, resonance, PSD, tyre contact table 4.2.1."""
    R = 0.300; out = {}
    for tag, hT in (("static", 0.014), ("double", 0.028), ("limit", 0.056)):
        RL = R - hT; th = 2 * np.arccos(RL / R)
        out[f"tyre_{tag}"] = dict(R_L_mm=RL * 1e3, theta_CP_deg=np.degrees(th), L_CP_mm=2 * R * np.sin(th / 2) * 1e3,
                                  L_CP_approx_mm=np.sqrt(8 * R * hT) * 1e3)
    out["tyre_limit_hT_for_80deg_mm"] = (R - R * np.cos(40 * D2R)) * 1e3
    out.update(omega_1p4Hz=2 * np.pi * 1.4, wavelength_20ms_1p4Hz=20 / 1.4, ramp_50mm_1m_deg=np.degrees(np.arctan(0.05)),
               V_res_10m_1p4Hz=10 * 1.4, wavelength_10Hz_20ms=20 / 10, psd_speed_factor=2**2.5, cos8=np.cos(8 * D2R),
               L_ackermann_kinematic_note=None)
    del out["L_ackermann_kinematic_note"]
    return out
