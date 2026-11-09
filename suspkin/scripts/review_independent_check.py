"""Reviewer's independent check of the ULM019 claims in reports/ulm019_crosscheck.md (docs/review_phase1.md).

Written for the phase-1 review without importing suspkin: reads Team/Hardpoints/FS_Car_Suspension_Input.xlsx,
converts Creo (+Z fwd, +Y up, +X left) to ISO 8855 (x = Z, y = X, z = Y - Y_tyre_bottom), and solves the corner
as a rigid upright (6 pose unknowns) with scipy least squares. Prints the numbers behind claims (a)-(f).

    python scripts/review_independent_check.py        # from suspkin/
"""
import math, sys
import numpy as np, openpyxl
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

import os
XL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'Team', 'Hardpoints',
                  'FS_Car_Suspension_Input.xlsx')
wb = openpyxl.load_workbook(XL, data_only=True)
raw = {}
for r in wb['Hardpoints'].iter_rows(values_only=True):
    if r[0] and len(str(r[0])) == 3 and str(r[0])[0] in 'FR' and r[5] is not None:
        raw[r[0]] = np.array(r[5:8], float)
# Creo: +Z fwd, +Y up, +X left -> ISO x=Z, y=X, z=Y
def iso(p, zg): return np.array([p[2], p[0], p[1] - zg])

def corner(ax):
    if ax == 'F':
        ids = dict(WC='F01', SP='F02', G='F03', LF='F04', LR='F05', LBJ='F06', UF='F07', UR='F08', UBJ='F09',
                   TRI='F10', TRO='F11', RC='F12', PO='F13', PI='F14', RA1='F15', RA2='F16', RD='F17', DC='F18')
    else:
        ids = dict(WC='R01', SP='R02', G='R03', LF='R04', LR='R05', LBJ='R06', UF='R07', UR='R08', UBJ='R09',
                   TRI='R10', TRO='R11', PO='R12', PI='R13', RA1='R14', RA2='R15', RD='R16', DC='R17')
    zg = raw[ids['G']][1]
    return {k: iso(raw[v], zg) for k, v in ids.items()}

def rodrigues(v, k, a):
    k = k / np.linalg.norm(k)
    return v * math.cos(a) + np.cross(k, v) * math.sin(a) + k * (k @ v) * (1 - math.cos(a))

class Corner:
    def __init__(self, P, sp_override=None):
        self.P = dict(P)
        if sp_override is not None: self.P['SP'] = sp_override
        P = self.P
        self.up = ['LBJ', 'UBJ', 'TRO', 'WC', 'SP', 'G']
        self.ref = P['WC'].copy()
        self.L = {k: np.linalg.norm(P[a] - P[b]) for k, (a, b) in dict(
            LF=('LBJ', 'LF'), LR=('LBJ', 'LR'), UF=('UBJ', 'UF'), UR=('UBJ', 'UR'), TR=('TRO', 'TRI'),
            PR=('PO', 'PI')).items()}
        self.rack_axis = np.array([0, 1.0, 0])
        if 'RC' in P:
            e = P['TRI'] - P['RC']; self.rack_axis = e / np.linalg.norm(e)
        self.d0 = np.linalg.norm(P['RD'] - P['DC'])
    def upright(self, x):
        R = Rot.from_rotvec(x[:3]).as_matrix()
        return {k: self.ref + x[3:] + R @ (self.P[k] - self.ref) for k in self.up}
    def res(self, x, dz, s):
        U = self.upright(x); P = self.P
        tri = P['TRI'] + s * self.rack_axis
        r = [np.linalg.norm(U['LBJ'] - P['LF']) - self.L['LF'], np.linalg.norm(U['LBJ'] - P['LR']) - self.L['LR'],
             np.linalg.norm(U['UBJ'] - P['UF']) - self.L['UF'], np.linalg.norm(U['UBJ'] - P['UR']) - self.L['UR'],
             np.linalg.norm(U['TRO'] - tri) - self.L['TR'], U['WC'][2] - P['WC'][2] - dz]
        return np.array(r)
    def solve(self, dz=0.0, s=0.0, x0=None):
        x0 = np.zeros(6) if x0 is None else x0
        sol = least_squares(self.res, x0, args=(dz, s), xtol=1e-15, ftol=1e-15, gtol=1e-15)
        return sol.x, np.abs(sol.fun).max()
    def outputs(self, x):
        U = self.upright(x)
        a = U['WC'] - U['SP']; a /= np.linalg.norm(a)
        cam = math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])))
        toe = math.degrees(math.atan2(a[0], a[1]))
        u = U['UBJ'] - U['LBJ']
        Gs = U['LBJ'] - U['LBJ'][2] / u[2] * u
        return dict(cam=cam, toe=toe, Gs=Gs, U=U)
    def damper_len(self, x):
        U = self.upright(x); P = self.P
        # upper arm angle: rotation of UBJ about UF-UR
        k = P['UR'] - P['UF']
        def ang(ph): return np.linalg.norm(P['UF'] + rodrigues(P['UBJ'] - P['UF'], k, ph) - U['UBJ'])
        ph = least_squares(lambda p: [ang(p[0])], [0.0], xtol=1e-15, ftol=1e-15).x[0]
        PO = P['UF'] + rodrigues(P['PO'] - P['UF'], k, ph)
        ra = P['RA2'] - P['RA1']
        f = lambda b: np.linalg.norm(P['RA1'] + rodrigues(P['PI'] - P['RA1'], ra, b) - PO) - self.L['PR']
        b = least_squares(lambda bb: [f(bb[0])], [0.0], xtol=1e-15, ftol=1e-15).x[0]
        RD = P['RA1'] + rodrigues(P['RD'] - P['RA1'], ra, b)
        return np.linalg.norm(RD - P['DC'])

if __name__ == '__main__':
    F, Rr = corner('F'), corner('R')
    for nm, P in (('front', F), ('rear', Rr)):
        a = P['WC'] - P['SP']; a /= np.linalg.norm(a)
        print(nm, 'CAD camber %.4f toe %.4f' % (math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1]))),
              math.degrees(math.atan2(a[0], a[1]))), 'all y>0 (rack centre excluded):', all(v[1] > 0 for k, v in P.items() if k != 'RC'),
              'WC', P['WC'])
    # Setup alignment SP rebuild
    def sp_setup(P, cam, toe):
        g, d = math.radians(cam), -math.radians(toe)
        a = np.array([-math.sin(d) * math.cos(g), math.cos(d) * math.cos(g), -math.sin(g)])
        return P['WC'] - np.linalg.norm(P['WC'] - P['SP']) * a
    cF = Corner(F, sp_setup(F, -1.87, -0.27))
    cFcad = Corner(F)
    # (a) rack fold
    def scan(c, direction):
        x = np.zeros(6); last_ok = 0.0; s = 0.0; h = 0.5
        while h > 1e-6:
            xs, r = c.solve(0.0, s + direction * h, x)
            if r < 1e-9 and np.linalg.norm(xs - x) < 0.2:
                x = xs; s += direction * h; last = c.outputs(x)
            else:
                h /= 2
        return s, x
    for dirn in (-1, 1):
        s, x = scan(cF, dirn)
        o = cF.outputs(x)
        print('rack fold dir %+d at s = %.4f mm, toe %.3f deg (delta_L = %.3f)' % (dirn, s, o['toe'], -o['toe']))
    # (b) Ackermann
    wbase = F['WC'][0] - Rr['WC'][0]
    print('wheelbase', wbase)
    x0, _ = cF.solve(0, 0); d0 = -cF.outputs(x0)['toe']
    for s in (5, 10, 20, 25):
        xl, rl = cF.solve(0, s); xr, rr = cF.solve(0, -s)
        ol, orr = cF.outputs(xl), cF.outputs(xr)
        dL = -ol['toe']; dR = orr['toe']    # right wheel: mirrored template at -s, delta_R = toe_T(-s)
        GL = ol['Gs']; GR = orr['Gs'] * np.array([1, -1, 1])
        T = np.linalg.norm((GL - GR)[:2])
        # physical inner: turn direction sign of mean delta
        dl, dr = dL - d0, dR + d0
        turn_left = (dl + dr) > 0
        di, do = (dl, dr) if turn_left else (-dr, -dl)   # magnitudes w.r.t. the turn direction
        di, do = (dl if turn_left else -dr), (dr if turn_left else -dl)
        di_r = math.radians(di)
        ideal = math.degrees(math.atan2(wbase * math.sin(di_r), wbase * math.cos(di_r) + T * math.sin(di_r)))
        print('rack %+d: dL %.3f dR %.3f  T %.2f  turn %s  inner %.3f outer %.3f ideal %.3f  Ack%% %.2f' %
              (s, dL, dR, T, 'L' if turn_left else 'R', di, do, ideal, 100 * (di - do) / (di - ideal)))
    # (c) damper travel
    for nm, c, lim in (('front', cF, None), ('rear', Corner(Rr, sp_setup(Rr, -1.6, 0.06)), None)):
        x, _ = c.solve(0, 0); L0 = c.damper_len(x)
        def dl(dz):
            xx, r = c.solve(dz, 0, x); return c.damper_len(xx) - L0
        from scipy.optimize import brentq
        zr = brentq(lambda z: dl(z) - 21.6, -60, 0)
        zb = brentq(lambda z: dl(z) + 35.4, 0, 60)
        print(nm, 'static damper %.3f; rebound limit wheel %.3f mm, bump limit %.3f mm, total %.2f; MR(+-10) %.4f'
              % (L0, zr, zb, zb - zr, -(dl(10) - dl(-10)) / 20))
    # (d) SAE 850219 caster / KPI estimator of sm_car_knc_calc_susp_metrics.m, toe +-1 deg, wheel centre held
    from scipy.optimize import brentq
    sd, cd, td = (lambda x: math.sin(math.radians(x))), (lambda x: math.cos(math.radians(x))), (lambda x: math.tan(math.radians(x)))
    def sp_setup(P, cam, toe):
        g, d = math.radians(cam), -math.radians(toe)
        a = np.array([-math.sin(d) * math.cos(g), math.cos(d) * math.cos(g), -math.sin(g)])
        return P['WC'] - np.linalg.norm(P['WC'] - P['SP']) * a
    for nm, ax, cam0, toe0, sims in (('front', 'F', -1.87, -0.27, (3.3455, 1.1925)), ('rear', 'R', -1.6, 0.06, (-3.8922, 1.9122))):
        P = corner(ax); c = Corner(P, sp_setup(P, cam0, toe0))
        x0, _ = c.solve(0, 0)
        o0 = c.outputs(x0)
        a0 = o0['U']['WC'] - o0['U']['SP']; a0 /= np.linalg.norm(a0)
        xh0 = np.cross(a0, [0, 0, 1.0]); xh0 /= np.linalg.norm(xh0)   # forward axis fixed in upright
        def at(s):
            x, r = c.solve(0, s, x0); o = c.outputs(x)
            from scipy.spatial.transform import Rotation as Rt
            R = Rt.from_rotvec(x[:3]).as_matrix(); xh = R @ xh0
            return o['toe'], o['cam'], xh
        def s_for(t):
            return brentq(lambda s: at(s)[0] - t, -15, 15)
        Tp, Cp, Xp = at(s_for(1.0)); Tn, Cn, Xn = at(s_for(-1.0)); T3, C3, X3 = at(s_for(3.0))
        caster = math.degrees(math.atan2(sd(Cn) - sd(Cp), sd(Tp) - sd(Tn)))
        # geometric
        u = o0['U']['UBJ'] - o0['U']['LBJ']
        geo_c, geo_k = math.degrees(math.atan2(-u[0], u[2])), math.degrees(math.atan2(-u[1], u[2]))
        def kpi(C1, C2, T1, T2):
            return -math.degrees(math.atan((-td(caster) + (sd(C1) - sd(C2)) / (sd(T2) - sd(T1))) * (sd(T2) - sd(T1)) / (cd(T2) - cd(T1))))
        kz = kpi(Cp, C3, Tp, T3)
        res = {}
        for sgn in (1, -1):
            cx = lambda X: sgn * math.degrees(math.asin(X[2]))
            tx = lambda X: math.degrees(math.atan2(-X[0], X[1]))
            res[sgn] = kpi(cx(Xp), cx(Xn), tx(Xp), tx(Xn))
        print(f'{nm}: geometric caster {geo_c:.4f} KPI {geo_k:.4f} | SAE850219 caster {caster:.4f} (Simscape {sims[0]}) '
              f'| KPI z-axis {kz:.4f}, x-axis variants {res[1]:.4f}/{res[-1]:.4f} (Simscape {sims[1]})')
    # (f) team ground: mean of (WC_z - loaded radius) over both axles, ulm019_build_vehicle.m line 59
    zg = 0.5 * ((217.9 - 225.5) + (218.1 - 223.4))
    print('(f) team ground above CAD tyre bottom: front %.2f mm, rear %.2f mm' % (zg + 17.3, zg + 17.05))
    # (d) split of the Simscape scrub / trail differences: circle-fit hub offset vs angle estimate (h = WC above
    # the team ground); Simscape values from Team/Results/ULM019/knc_*_template_metrics.csv
    for ax, zt, lat, lon, kp, cs in (('F', 10.85, 39.4687, 0.3529, 1.1925, 3.3455),
                                     ('R', 10.60, 41.9929, -10.6588, 1.9122, -3.8922)):
        P = corner(ax)
        L, U, C = P['LBJ'], P['UBJ'], P['WC']
        u = U - L
        H = L + (C[2] - L[2]) / u[2] * u
        h = C[2] - zt
        print('(d) %s scrub diff: hub circle fit %+.4f mm, KPI estimate %+.4f mm; trail diff: hub fit %+.4f mm, '
              'caster estimate %+.4f mm' % (ax, lat - (C[1] - H[1]), -(math.tan(math.radians(kp)) + u[1] / u[2]) * h,
                                            lon - (H[0] - C[0]), (math.tan(math.radians(cs)) + u[0] / u[2]) * h))
