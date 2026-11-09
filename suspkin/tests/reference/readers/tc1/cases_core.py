"""Independent re-computation of the part-1 verification cases (mechanism books).

Each function returns a dict of computed values whose keys match the
`expected` block of the matching case in /home/claude/theory/testcases/part1.yaml.
Run verify_part1.py to compare.  Units follow each book (SI unless noted);
the pytest adapter converts to the tool's mm/rad convention.
"""
import numpy as np

# ---------------------------------------------------------------- helpers
def jac_fd(F, q, h=1e-7):
    q = np.asarray(q, float)
    f0 = F(q)
    J = np.zeros((len(f0), len(q)))
    for k in range(len(q)):
        dq = np.zeros_like(q); dq[k] = h
        J[:, k] = (F(q + dq) - F(q - dq)) / (2 * h)
    return J

def newton(F, q0, tol=1e-12, maxit=50, J=None, history=False):
    q = np.array(q0, float); hist = []
    for it in range(maxit):
        f = F(q); Jq = J(q) if J else jac_fd(F, q)
        dq = np.linalg.solve(Jq, -f)
        hist.append((q.copy(), f.copy(), dq.copy()))
        q = q + dq
        if np.max(abs(dq)) < tol:
            break
    return (q, hist) if history else q

def vel_acc(Ft, q, t, h=1e-4):
    """Velocity and acceleration of a driven system Phi(q,t)=0 (time-dependent drivers)."""
    Jq = jac_fd(lambda x: Ft(x, t), q)
    Phit = (Ft(q, t + 1e-6) - Ft(q, t - 1e-6)) / 2e-6
    qd = np.linalg.solve(Jq, -Phit)
    g = lambda s: Ft(q + s * qd, t + s)
    gam = -(g(h) - 2 * g(0.0) + g(-h)) / h**2
    qdd = np.linalg.solve(Jq, gam)
    return qd, qdd, gam

def R2(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])

def tilde(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])

# ================================================================ HAUG
def TC_HAU_01():
    """Haug Ex 3.6.2 double pendulum, NR + velocity + acceleration at t=0."""
    def Ft(q, t):
        x1, y1, p1, x2, y2, p2 = q
        return np.array([x1 - np.cos(p1), y1 - np.sin(p1),
                         x2 - np.cos(p1) - np.cos(p2), y2 - np.sin(p1) - np.sin(p2),
                         y2 + 1.0, p1 - np.pi * t / 6 - 5 * np.pi / 3])
    q0 = [0.5, -0.8660, 5 * np.pi / 3, 1.5, -1.0, 6.14]
    q, hist = newton(lambda x: Ft(x, 0.0), q0, history=True)
    qd, qdd, gam = vel_acc(Ft, q, 0.0)
    return dict(q=q.tolist(), qdot=qd.tolist(), qddot=qdd.tolist(), gamma=gam.tolist(),
                dq1=hist[0][2].tolist(), n_iter_to_1em10=sum(1 for h in hist if np.max(abs(h[1])) > 1e-10))

def _scalar_nr(t, q, n):
    l = np.sqrt(2) / 2; out = []
    for _ in range(n):
        f = (q - np.cos(t))**2 + np.sin(t)**2 - l**2; fq = 2 * (q - np.cos(t))
        dq = -f / fq; out.append((q, f, fq, dq)); q = q + dq
    return out

def TC_HAU_02():
    """Haug Ex 4.3.1 / Tables 4.3.1-4.3.3 scalar NR behaviour."""
    c1 = _scalar_nr(0.0, 2.0, 4)
    c2 = _scalar_nr(np.pi / 4, 1.0, 21)
    c3 = _scalar_nr(3 * np.pi / 8, 1.0, 16)
    e2 = [abs(r[0] - np.sqrt(2) / 2) for r in c2]
    return dict(case1_q=[r[0] for r in c1], case1_Phi=[r[1] for r in c1], case1_Phiq=[r[2] for r in c1],
                case1_root=(2 + np.sqrt(2)) / 2,
                case2_error=e2[:6], case2_ratio=e2[5] / e2[4], case2_iters_to_1em6=int(np.argmax(np.array(e2) < 1e-6)),
                case3_q=[r[0] for r in c3], case3_min_abs_Phi=min(abs(r[1]) for r in c3))

def _fourbar_352(w):
    def Ft(q, t):
        p1, x2, y2, p2, p3 = q
        return np.array([x2 - 4 * np.cos(p1) - 3 * np.cos(p2), y2 - 4 * np.sin(p1) - 3 * np.sin(p2),
                         4 - 4 * np.cos(p1) - 6 * np.cos(p2) + 6 * np.cos(p3),
                         4 * np.sin(p1) + 6 * np.sin(p2) - 6 * np.sin(p3), p1 - w * t])
    return Ft

def TC_HAU_03():
    """Haug Prob 4.5.3 (four-bar of Ex 3.5.2) at t=1/3 s, omega=pi."""
    w = np.pi; Ft = _fourbar_352(w)
    q, hist = newton(lambda x: Ft(x, 1 / 3), [np.pi / 3, 5.0, 4.0, 0.2, 0.9], history=True)
    qd, qdd, _ = vel_acc(Ft, q, 1 / 3)
    p1, x2, y2, p2, p3 = q
    phi3dot_book = -2 * w * np.sin(p1 - p2) / np.sin(p2 - p3)
    return dict(q=q.tolist(), qdot=qd.tolist(), qddot=qdd.tolist(),
                residual_history=[float(np.max(abs(h[1]))) for h in hist[:4]],
                phi3dot_printed_formula=phi3dot_book, phi3dot_corrected_formula=phi3dot_book / 3)

def TC_HAU_04():
    """Haug 5.2 slider-crank (crank 2, rod 3.5), assembly at phi1=pi/4 on both branches."""
    p1 = np.pi / 4; B = 2 * np.array([np.cos(p1), np.sin(p1)])
    out = {}
    for name, sgn in (("right_branch", 1), ("wrong_branch", -1)):
        xc = B[0] + sgn * np.sqrt(3.5**2 - B[1]**2); C = np.array([xc, 0.0])
        mid = (B + C) / 2; d = C - B
        out[name] = dict(crank=[0.0, 0.0, p1], rod=[mid[0], mid[1], float(np.arctan2(d[1], d[0]))], slider_x=xc)
    # nearest point of the 1-DOF family to the poor estimate (Table 5.2.5 check): slider x from rod centre/angle
    out["table525_slider_x_consistent"] = 3.1702 + 1.75 * np.cos(-0.3728)
    return out

def TC_HAU_05():
    """Haug 5.3 four-bar (crank 2, coupler 4, follower 3, D=(4,-1)), driver phi1=pi/2+2*pi*t at t=0."""
    A = np.zeros(2); D = np.array([4.0, -1.0])
    def Ft(q, t):
        p1, p2, p3 = q
        B = A + 2 * np.array([np.cos(p1), np.sin(p1)])
        C = B + 4 * np.array([np.cos(p2), np.sin(p2)])
        C2 = D + 3 * np.array([np.cos(p3), np.sin(p3)])
        return np.r_[C - C2, p1 - np.pi / 2 - 2 * np.pi * t]
    q = newton(lambda x: Ft(x, 0), [1.5, 0.05, 1.5])
    qd, qdd, _ = vel_acc(Ft, q, 0)
    p1, p2, p3 = q
    B = 2 * np.array([np.cos(p1), np.sin(p1)]); C = B + 4 * np.array([np.cos(p2), np.sin(p2)])
    return dict(phi=q.tolist(), phidot=qd.tolist(), phiddot=qdd.tolist(),
                crank_centre=(B / 2).tolist(), coupler_centre=((B + C) / 2).tolist(),
                follower_centre=((C + D) / 2).tolist())

def TC_HAU_06():
    """Bifurcation / lock-up signatures (Haug 3.7, Prob 3.7.4, 5.2.5)."""
    det85 = 2 * (2 * np.cos(np.radians(85)) - np.cos(np.radians(85)))
    det95 = 2 * (2 * np.cos(np.radians(95)) - np.cos(np.radians(95)))
    t_lock = (np.arcsin(0.95) - np.pi / 4) / (2 * np.pi)
    # slider velocity growth as lock-up is approached (crank 2, rod 1.9, phi1=pi/4+2 pi t)
    def xdot(t):
        p = np.pi / 4 + 2 * np.pi * t; s = 2 * np.sin(p)
        x = 2 * np.cos(p) + np.sqrt(1.9**2 - s**2)
        return 2 * np.pi * (-2 * np.sin(p) - s * 2 * np.cos(p) / np.sqrt(1.9**2 - s**2))
    return dict(det_phi1_85deg=det85, det_phi1_95deg=det95, sign_change=bool(det85 * det95 < 0),
                lockup_time_rod19=t_lock, xdot_at_0p9_tlock=xdot(0.9 * t_lock), xdot_at_0p999_tlock=xdot(0.999 * t_lock))

def TC_HAU_07():
    """Redundant constraints: Haug Ex 3.7.7 (three parallel links) and Ex 4.6.1."""
    def J377(q):
        x, y, p = q
        return np.array([[2 * x, 2 * y, 0],
                         [2 * (x + np.cos(p) - 1), 2 * (y + np.sin(p)), 2 * (x + np.cos(p) - 1) * -np.sin(p) + 2 * (y + np.sin(p)) * np.cos(p)],
                         [2 * (x + 2 * np.cos(p) - 2), 2 * (y + 2 * np.sin(p)), 2 * (x + 2 * np.cos(p) - 2) * -2 * np.sin(p) + 2 * (y + 2 * np.sin(p)) * 2 * np.cos(p)]])
    a = 0.7; q = [np.cos(a), np.sin(a), 0.0]   # bar kept horizontal: phi = 0, links at angle a
    s = np.linalg.svd(J377(q), compute_uv=False)
    def F461(q):
        p1, x2, y2, p2, p3 = q
        return np.array([x2 - np.cos(p1) - np.cos(p2), y2 - np.sin(p1) - np.sin(p2), x2 - np.cos(p3) - 1,
                         y2 - np.sin(p3), (x2 + np.cos(p2) - 2)**2 + (y2 + np.sin(p2))**2 - 1])
    r60 = np.linalg.matrix_rank(jac_fd(F461, [np.pi / 3, 1 + np.cos(np.pi / 3), np.sin(np.pi / 3), 0, np.pi / 3]), tol=1e-7)
    r0 = np.linalg.matrix_rank(jac_fd(F461, [0.0, 2.0, 0.0, 0.0, 0.0]), tol=1e-6)
    r0p = np.linalg.matrix_rank(jac_fd(F461, [0.01, 1 + np.cos(0.01), np.sin(0.01), 0.0, 0.01]), tol=1e-6)
    return dict(ex377_rank=int(np.sum(s > 1e-9 * s[0])), ex377_sigma_min=float(s[-1]),
                ex461_rank_60deg=int(r60), ex461_rank_flat=int(r0), ex461_rank_flat_perturbed=int(r0p))

def TC_HAU_08():
    """Haug spatial slider-crank lock-up rod length (Sec 10.2) and U-joint (Ex 9.4.7), governor closure (12.6)."""
    lock = np.hypot(0.1, 0.12) + 0.08
    th1, ph = np.radians(30), np.radians(30)
    th2 = np.arctan2(np.tan(th1), np.cos(ph))
    # numeric check: input yoke cross arm h1 (rotates with th1 about x), output cross arm h2
    Rx = lambda a: np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Rz = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    h1 = Rx(th1) @ np.array([0, -1, 0.])
    h2 = Rz(ph) @ Rx(th2) @ np.array([0, 0, -1.])
    gov = np.hypot(0.08 * np.cos(np.pi / 4), 0.2 - 0.08 * np.sin(np.pi / 4) - 0.05)
    return dict(lockup_rod_length=lock, ujoint_theta2_deg=np.degrees(th2), ujoint_dot=float(h1 @ h2),
                governor_coupler_length=gov, governor_ball_x=0.16 * np.cos(np.pi / 4))

def TC_HAU_09():
    """Vector/matrix utilities: Haug Ex 9.1.4, 9.1.5; Ex 6.3.3 multiplier theorem; Ex 6.1.2 composite inertia."""
    a = np.array([1, 2, 3.]); b = np.array([-1, 1, -1.])
    th = np.arccos(a @ b / np.linalg.norm(a) / np.linalg.norm(b))
    lam = np.linalg.lstsq(np.array([[-1, 0, 1], [2, 3, 1.]]).T, -np.array([1, 3, 2.]), rcond=None)[0]
    return dict(dot=float(a @ b), angle_rad=th, cross=(tilde(a) @ b).tolist(), lagrange_lambda=lam.tolist())

# ================================================================ NIKRAVESH
def TC_NIK_01():
    """Nikravesh Ch.1 slider-crank a=0.1, b=0.2, phi=30 deg, phidot=-1."""
    a, b, p = 0.1, 0.2, np.radians(30)
    th = np.arcsin(a * np.sin(p) / b); d = a * np.cos(p) + b * np.cos(th)
    A = np.array([[-b * np.sin(th), -1], [-b * np.cos(th), 0]])
    rhs = np.array([a * np.sin(p) * -1.0, -a * np.cos(p) * -1.0])
    thd, dd = np.linalg.solve(A, rhs)
    return dict(theta_deg=np.degrees(th), d=d, thetadot=thd, ddot=dd)

def TC_NIK_02():
    """Nikravesh Ex 3.2/3.4 four-bar table."""
    from scipy.optimize import fsolve
    def solve(p1, g):
        f = lambda x: [0.2 * np.cos(p1) + 0.4 * np.cos(x[0]) - 0.3 * np.cos(x[1]) - 0.35,
                       0.2 * np.sin(p1) + 0.4 * np.sin(x[0]) - 0.3 * np.sin(x[1]) - 0.1]
        p2, p3 = fsolve(f, g, xtol=1e-14); d1 = 2 * np.pi
        A = np.array([[-0.4 * np.sin(p2), 0.3 * np.sin(p3)], [0.4 * np.cos(p2), -0.3 * np.cos(p3)]])
        d2, d3 = np.linalg.solve(A, [0.2 * np.sin(p1) * d1, -0.2 * np.cos(p1) * d1])
        rhs = [0.2 * np.cos(p1) * d1**2 + 0.4 * np.cos(p2) * d2**2 - 0.3 * np.cos(p3) * d3**2,
               0.2 * np.sin(p1) * d1**2 + 0.4 * np.sin(p2) * d2**2 - 0.3 * np.sin(p3) * d3**2]
        a2, a3 = np.linalg.solve(A, rhs)
        return [p1, p2, p3, d2, d3, a2, a3]
    rows = []; g = [0.57, 2.11]
    for k in range(41):
        r = solve(2.36 + 2 * np.pi * 0.025 * k, g); g = r[1:3]
        if k in (0, 1, 2, 3, 39, 40): rows.append(r)
    return dict(table=rows)

def TC_NIK_03():
    """Nikravesh Ex 3.3 Jacobian check at a sample point (book (2,1) entry typo)."""
    def F(q):
        p1, p2, p3, p4 = q
        return np.array([2 * np.cos(p1) + 3 * np.cos(p1 - p2) - 2 * np.cos(p3 + p4) - 4 * np.cos(p4) - 5,
                         2 * np.sin(p1) + 3 * np.sin(p1 - p2) - 2 * np.sin(p3 + p4) - 4 * np.sin(p4) - 1])
    q = np.array([0.3, -0.4, 0.9, 1.2]); J = jac_fd(F, q)
    p1, p2 = q[0], q[1]
    return dict(J21_fd=J[1, 0], J21_correct=2 * np.cos(p1) + 3 * np.cos(p1 - p2), J21_printed=2 * np.cos(p1) + np.cos(p1 - p2))

def TC_NIK_04():
    """Nikravesh Ex 3.1 redundant constraints: rank 4 of 6 rows, 5 coordinates."""
    from scipy.optimize import fsolve
    p1 = 1.0; l2 = 6 * np.cos(p1); l3 = 6 * np.sin(p1)
    l1, p2 = fsolve(lambda x: [x[0] * np.cos(p1) - 2 * np.cos(x[1]), x[0] * np.sin(p1) - 2 * np.sin(x[1]) - l3 + 3], [3, 1], xtol=1e-14)
    def F(q):
        l1, p1, l2, p2, l3 = q
        return np.array([6 * np.cos(p1) - l2, 6 * np.sin(p1) - l3, l1 * np.cos(p1) - 2 * np.cos(p2),
                         l1 * np.sin(p1) - 2 * np.sin(p2) - l3 + 3, 2 * np.cos(p2) + (6 - l1) * np.cos(p1) - l2,
                         2 * np.sin(p2) + (6 - l1) * np.sin(p1) - 3])
    q = [l1, p1, l2, p2, l3]
    return dict(residual_max=float(np.max(abs(F(q)))), rank=int(np.linalg.matrix_rank(jac_fd(F, q), tol=1e-8)), dof=5 - 4)

def TC_NIK_05():
    """Nikravesh Ex 3.13 NR iterations."""
    p1 = np.radians(30)
    F = lambda x: np.array([2 * np.cos(x[0]) - x[1] + 10 * np.cos(p1), 2 * np.sin(x[0]) - 4 + 10 * np.sin(p1)])
    q, hist = newton(F, [5.59, 10.0], history=True)
    return dict(iterates=[h[0].tolist() for h in hist[:3]], residuals=[h[1].tolist() for h in hist[:3]],
                solution=q.tolist(), exact=[11 * np.pi / 6, 6 * np.sqrt(3)])

def TC_NIK_06():
    """Nikravesh 4.4.1 slider-crank in 12 body coordinates (mm), t=0."""
    def Ft(q, t):
        x1, y1, p1, x2, y2, p2, x3, y3, p3, x4, y4, p4 = q; c, s = np.cos, np.sin
        return np.array([x1, y1, p1, x4 - x3 + 200 * c(p3), y4 - y3 + 200 * s(p3),
                         x3 + 300 * c(p3) - x2 + 100 * c(p2), y3 + 300 * s(p3) - y2 + 100 * s(p2),
                         x2 + 100 * c(p2) - x1, y2 + 100 * s(p2) - y1,
                         (-100 * c(p4)) * (y1 - 100 * s(p1) - y4) - (x1 - 100 * c(p1) - x4) * (-100 * s(p4)),
                         p4 - p1, p2 - 5.76 + 1.2 * t])
    q, hist = newton(lambda x: Ft(x, 0), [0, 0, 0, -86.6, 50, 5.76, -380.5, 40, 0.2, -663.1, 0, 0], history=True)
    qd, qdd, _ = vel_acc(Ft, q, 0, h=1e-3)
    return dict(q=q.tolist(), qdot=qd.tolist(), qddot=qdd.tolist(), iterations=len(hist))

def _kap(t_list):
    A = lambda p: R2(p)
    B = lambda p: np.array([[-np.sin(p), -np.cos(p)], [np.cos(p), -np.sin(p)]])
    rev = [(0, 1, (0, 0), (-1, 0)), (1, 2, (1, 0), (-2, 0)), (2, 3, (2, 0), (2, 0)), (3, 0, (-2, 0), (2.5, 0))]
    def Ft(q, t):
        out = []
        for i, j, si, sj in rev:
            out += list(q[3 * i:3 * i + 2] + A(q[3 * i + 2]) @ si - q[3 * j:3 * j + 2] - A(q[3 * j + 2]) @ sj)
        out += [q[0], q[1], q[2], q[5] - 1.0472 - 6.2832 * t]
        return np.array(out)
    q = np.array([0, 0, 0, 0.5, 0.8, 1.047, 2.6, 2.6, 0.5, 3.5, 1.8, 1.0]); res = {}
    for t in t_list:
        q = newton(lambda x: Ft(x, t), q)
        qd, qdd, _ = vel_acc(Ft, q, t)
        s = np.array([0.5, 1.5]); p3, w, al = q[8], qd[8], qdd[8]
        rP = q[6:8] + A(p3) @ s; vP = qd[6:8] + B(p3) @ s * w; aP = qdd[6:8] + B(p3) @ s * al - A(p3) @ s * w**2
        res[t] = dict(q=q.reshape(4, 3)[1:].tolist(), qd=qd.reshape(4, 3)[1:].tolist(), qdd=qdd.reshape(4, 3)[1:].tolist(),
                      P=rP.tolist() + vP.tolist() + aP.tolist())
    return res

def TC_NIK_07():
    """Nikravesh 5.2.1 KAP four-bar, t=0 and t=0.025."""
    r = _kap([0.0, 0.025])
    out = {}
    for tag, t in (("t0", 0.0), ("t0025", 0.025)):
        for b, name in enumerate(("body2", "body3", "body4")):
            out[f"{tag}_{name}"] = r[t]["q"][b] + r[t]["qd"][b] + r[t]["qdd"][b]
        out[f"{tag}_pointP"] = r[t]["P"]
    return out

def TC_NIK_08():
    """Nikravesh Ex 4.1 point transform, Ex 2.1 skew matrices."""
    s = R2(5.67) @ np.array([-1.8, 1.3])
    a = np.array([-2, 1, -3.]); b = np.array([1, -2, 4.])
    return dict(sB=s.tolist(), rB=(np.array([1.2, 2.5]) + s).tolist(), a_tilde_b=(tilde(a) @ b).tolist(),
                b_tilde_a=(tilde(b) @ a).tolist(), tilde_of_atb=tilde(tilde(a) @ b).tolist())

def _p_from_A(A):
    tr = np.trace(A); e0s = (tr + 1) / 4
    if e0s > 1e-8:
        e0 = np.sqrt(e0s)
        return np.array([e0, (A[2, 1] - A[1, 2]) / (4 * e0), (A[0, 2] - A[2, 0]) / (4 * e0), (A[1, 0] - A[0, 1]) / (4 * e0)])
    es = [(1 + 2 * A[k, k] - tr) / 4 for k in range(3)]; k = int(np.argmax(es)); e = np.zeros(3); e[k] = np.sqrt(es[k])
    for j in range(3):
        if j != k: e[j] = (A[j, k] + A[k, j]) / (4 * e[k])
    return np.r_[0, e]

def _A_from_p(p):
    e0, e = p[0], p[1:]
    return (2 * e0**2 - 1) * np.eye(3) + 2 * (np.outer(e, e) + e0 * tilde(e))

def TC_NIK_09():
    """Nikravesh Ex 6.1, 6.2, 6.3 Euler parameters."""
    A1 = np.array([[0.5449, -0.5549, 0.6285], [0.3111, 0.8299, 0.4629], [-0.7785, -0.0567, 0.6249]])
    A2 = np.array([[-0.28, -0.6, -0.749], [-0.6, -0.5, 0.625], [-0.749, 0.625, -0.22]])
    rA = np.array([0.977, 1.665, 2.916]); rB = np.array([-0.573, 2.539, -0.709]); r = np.array([-0.10, 0.30, 0.25])
    a = rA - r; b = rB - r; u1 = a / np.linalg.norm(a); u2 = b / np.linalg.norm(b); u3 = np.cross(u1, u2)
    p3 = _p_from_A(np.c_[u1, u2, u3])
    p1 = _p_from_A(A1)
    return dict(ex61_p=p1.tolist(), ex61_recon_err=float(np.max(abs(_A_from_p(p1) - A1))),
                ex62_p=_p_from_A(A2).tolist(), ex63_a_dot_b=float(a @ b), ex63_u_zeta=u3.tolist(),
                ex63_p=p3.tolist(), ex63_ptp=float(p3 @ p3))

def TC_NIK_10():
    """Nikravesh Ex 9.2, 9.3 point-to-point spring/damper geometry (length, unit vector, length rate)."""
    s1 = np.array([0.15, 0]); s2 = np.array([0, 0.1])
    P1 = np.array([-0.1, 0.2]) + R2(0.785) @ s1; P2 = np.array([0.1, 0.1]) + R2(0.262) @ s2
    l = P2 - P1; L = np.linalg.norm(l); f92 = 50 * (L - 0.2)
    sa = np.array([0.3, 0.2]); sb = np.array([-0.1, 0.1])
    q2 = np.array([0.4, 0.1, 1.3]); q4 = np.array([-0.35, 0.2, 5.6]); v2 = np.array([0.8, -0.6, -0.3]); v4 = np.array([-0.5, 0.45, -0.1])
    Bm = lambda p: np.array([[-np.sin(p), -np.cos(p)], [np.cos(p), -np.sin(p)]])
    Pa = q2[:2] + R2(q2[2]) @ sa; Pb = q4[:2] + R2(q4[2]) @ sb
    ld = (v4[:2] + v4[2] * Bm(q4[2]) @ sb) - (v2[:2] + v2[2] * Bm(q2[2]) @ sa)
    l3 = Pb - Pa; L3 = np.linalg.norm(l3); Ld = l3 @ ld / L3
    return dict(ex92_l=l.tolist(), ex92_len=L, ex92_u=(l / L).tolist(), ex92_fs=f92,
                ex93_l=l3.tolist(), ex93_ldot_vec=ld.tolist(), ex93_len=L3, ex93_lendot=Ld,
                ex93_fs=100 * (L3 - 0.9), ex93_fd=25 * Ld)

def TC_NIK_11():
    """Nikravesh Ex 13.1 automatic partitioning by Gaussian elimination with column search per row."""
    def part(rows):
        M = np.array(rows, float); n = M.shape[1]; used = []
        for r in range(M.shape[0]):
            cand = [c for c in range(n) if c not in used]
            c = max(cand, key=lambda c: abs(M[r, c]))
            used.append(c)
            for rr in range(r + 1, M.shape[0]):
                M[rr] -= M[rr, c] / M[r, c] * M[r]
        return [c + 1 for c in used], [c + 1 for c in range(n) if c not in used]
    G = [[1, 0, 0, 0, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0, 0, 0, 0], [0, 0, 1, 0, 0, 0, 0, 0, 0]]
    a = G + [[1, 0, 0, -1, 0, 0.25, 0, 0, 0], [0, 1, 0, 0, -1, 0.43, 0, 0, 0], [0, 0, 0, -0.5, -0.87, -0.3, 0.5, 0.87, 0], [0, 0, 0, 0, 0, 1, 0, 0, -1]]
    b = G + [[1, 0, 0, -1, 0, 0.45, 0, 0, 0], [0, 1, 0, 0, -1, -0.21, 0, 0, 0], [0, 0, 0, -0.91, 0.42, -0.5, 0.91, -0.42, 0], [0, 0, 0, 0, 0, 1, 0, 0, -1]]
    ua, va = part(a); ub, vb = part(b)
    return dict(a_dependent_cols=ua, a_independent_cols=va, b_dependent_cols=ub, b_independent_cols=vb)

def TC_NIK_12():
    """Nikravesh 10.3.1 DAP four-bar released from rest (t=0 accelerations and reactions)."""
    A = R2; Bm = lambda p: np.array([[-np.sin(p), -np.cos(p)], [np.cos(p), -np.sin(p)]])
    m = [1, 2.25, 2]; mu = [0.3, 2, 1.35]
    q = np.array([0.5, 0.866, 1.047, 2.824, 2.553, 0.423, 3.574, 1.687, 1.004])
    rev = [(-1, 0, (0, 0), (-1, 0)), (0, 1, (1, 0), (-2, 0)), (1, 2, (2, 0), (2, 0)), (2, -1, (-2, 0), (2.5, 0))]
    def F(q):
        out = []
        for i, j, si, sj in rev:
            ri = np.array(si, float) if i < 0 else q[3 * i:3 * i + 2] + A(q[3 * i + 2]) @ si
            rj = np.array(sj, float) if j < 0 else q[3 * j:3 * j + 2] + A(q[3 * j + 2]) @ sj
            out += list(ri - rj)
        return np.array(out)
    from scipy.optimize import least_squares
    # tighten the printed 3-decimal configuration onto the constraint manifold, crank angle fixed
    sol = least_squares(lambda x: np.r_[F(np.r_[x[:2], 1.047, x[2:]]) * 1e3], np.r_[q[:2], q[3:]], xtol=1e-15, ftol=1e-15)
    q = np.r_[sol.x[:2], 1.047, sol.x[2:]]
    J = jac_fd(F, q); Mm = np.diag([m[0], m[0], mu[0], m[1], m[1], mu[1], m[2], m[2], mu[2]])
    g = np.array([0, -9.81 * m[0], 0, 0, -9.81 * m[1], 0, 0, -9.81 * m[2], 0])
    K = np.block([[Mm, J.T], [J, np.zeros((8, 8))]])
    sol = np.linalg.solve(K, np.r_[g, np.zeros(8)])
    qdd, neglam = sol[:9], sol[9:]
    reac = -(J.T * neglam).T   # per-constraint force contributions ... reported per joint below
    lam = -neglam
    return dict(qdd_body2=qdd[0:3].tolist(), qdd_body3=qdd[3:6].tolist(), qdd_body4=qdd[6:9].tolist(),
                lambda_rev=lam.reshape(4, 2).tolist())

def TC_NIK_13():
    """Nikravesh linear-algebra examples 3.6-3.11 (utility for LU)."""
    out = {}
    data = {"ex36": ([[3, 1, -1], [-1, 2, 1], [2, -3, 1]], [2, 6, -1]),
            "ex37": ([[2, -1, 1], [1, 3, -2], [-1, 1, 2]], [-3, 3, 5]),
            "ex38": ([[4, -3, 5, 2], [-3, 1, 1, -6], [5, -5, 10, 0], [2, -3, 9, -7]], [-1.5, 9, 2.5, 13.5]),
            "ex39": ([[2, -1, 1], [-1, 0, 2], [1, 4, -2]], [0, 5, -5]),
            "ex310": ([[2, 1, 3, -2], [-1, 0, -2, -1], [0, 1, 2, 3], [4, 2, 0, -1]], [1, 3, 0, -1]),
            "ex311": ([[1, 2, -1, -3], [4, 1, -1, 1], [2, -3, 0, -1], [-1, 0, 5, 2]], [0, 4, 11, 1])}
    for k, (A, c) in data.items():
        out[k] = np.linalg.solve(np.array(A, float), np.array(c, float)).tolist()
    return out

def TC_NIK_14():
    """Nikravesh Ex 4.3 cubic spline evaluation at theta=0.26."""
    s1 = np.poly1d([-6.538, 3.230, -2.173, 4.108])
    from scipy.interpolate import CubicSpline
    cs = CubicSpline([0.2, 0.3, 0.4, 0.5], [3.75, 3.57, 3.35, 3.10], bc_type="natural")
    th = 0.26; s, ds = s1(th), s1.deriv()(th)
    g = [-s * np.sin(th) + ds * np.cos(th), s * np.cos(th) + ds * np.sin(th)]
    return dict(s=s, ds=ds, d2s=s1.deriv(2)(th), xi=s * np.cos(th), eta=s * np.sin(th), g=g,
                natural_spline_s=float(cs(th)), natural_spline_ds=float(cs(th, 1)))

def TC_NIK_15():
    """Nikravesh Ex 9.4 revolute reaction (dynamics, LATER)."""
    qi = np.array([1.58, 1.59, 0.6]); qj = np.array([3.4, 1.96, 0.2]); vi = np.array([1.1, 0.2, -0.02]); vj = np.array([1.14, 0.24, 0.03])
    si = np.array([0.9, 0.7]); sj = np.array([-1.3, 1.0])
    Bm = lambda p: np.array([[-np.sin(p), -np.cos(p)], [np.cos(p), -np.sin(p)]])
    J = np.zeros((2, 6)); J[:, 0:2] = np.eye(2); J[:, 2] = Bm(qi[2]) @ si; J[:, 3:5] = -np.eye(2); J[:, 5] = -Bm(qj[2]) @ sj
    gam = R2(qi[2]) @ si * vi[2]**2 - R2(qj[2]) @ sj * vj[2]**2
    M = np.diag([1.2, 1.2, 2.5, 2, 2, 4.])
    g = np.array([-10, -1.2 * 9.81, 0, 10, -2 * 9.81, 0.])
    # moments of the 10 N forces: applied at the joint point? book applies at body origins -> zero moment
    K = np.block([[M, J.T], [J, np.zeros((2, 2))]])
    sol = np.linalg.solve(K, np.r_[g, gam])
    return dict(Phiq=J.tolist(), gamma=gam.tolist(), qdd_i=sol[0:3].tolist(), qdd_j=sol[3:6].tolist(), lam=(-sol[6:]).tolist())

# ================================================================ GARCIA DE JALON
def _gdj_fourbar_point():
    xA, yA, xB, yB = 0.0, 0.0, 4.0, -1.0
    x1, y1 = 0.0, 2.0; x2, y2 = 4.0, 2.0      # Haug 5.3 rectangle configuration
    return xA, yA, xB, yB, x1, y1, x2, y2

def TC_GDJ_01():
    """GdJ Ex 3.10 / 3.11 null-space vectors (printed vs corrected) on a numeric four-bar."""
    xA, yA, xB, yB = 0.0, 0.0, 4.0, -1.0
    p1, p3 = 1.1, 1.9
    x1, y1 = 2 * np.cos(p1), 2 * np.sin(p1); x2, y2 = xB + 3 * np.cos(p3), yB + 3 * np.sin(p3)
    Pq = np.array([[x1 - xA, y1 - yA, 0, 0], [x1 - x2, y1 - y2, x2 - x1, y2 - y1], [0, 0, x2 - xB, y2 - yB]])
    a = (y2 - y1) * (x2 - xB) - (x2 - x1) * (y2 - yB); b = (y1 - y2) * (x1 - xA) - (x1 - x2) * (y1 - yA)
    r_pr = np.array([(y1 - yA) * a, -(x1 - xA) * a, (y2 - yB) * b, (x2 - xB) * b])
    r_co = np.array([(y1 - yA) * a, -(x1 - xA) * a, -(y2 - yB) * b, (x2 - xB) * b])
    D = (y1 - y2) * (x1 - xA) - (x1 - x2) * (y1 - yA)
    r1_pr = np.array([-(x2 - x1) * (x1 - xA) / D, (x2 - x1) * (y1 - yA) / D, 1, 0])
    r1_co = np.array([(x2 - x1) * (y1 - yA) / D, -(x2 - x1) * (x1 - xA) / D, 1, 0])
    r2 = np.array([(y2 - y1) * (y1 - yA) / D, -(y2 - y1) * (x1 - xA) / D, 0, 1])
    P2 = Pq[:2]
    nrm = lambda v: float(np.max(abs(v)))
    return dict(ex310_printed_residual=nrm(Pq @ r_pr) / nrm(r_pr), ex310_corrected_residual=nrm(Pq @ r_co) / nrm(r_co),
                ex311_r1_printed_residual=nrm(P2 @ r1_pr), ex311_r1_corrected_residual=nrm(P2 @ r1_co),
                ex311_r2_residual=nrm(P2 @ r2), inputs_x1y1x2y2=[x1, y1, x2, y2])

def TC_GDJ_02():
    """GdJ Ex 10.5 slider-crank augmented Lagrangian: non-singular (Table 10.1) and singular first solve."""
    M = np.array([[4, 0, 1], [0, 4, 0], [1, 0, 2.]]) / 6
    Q = np.array([0, -9.81, 0])
    def parts(q, qd):
        x1, y1, x2 = q; xd1, yd1, xd2 = qd
        Pq = np.array([[x1, y1, 0], [x1 - x2, y1, x2 - x1]])
        Pqd = np.array([[xd1, yd1, 0], [xd1 - xd2, yd1, xd2 - xd1]])
        return Pq, Pqd @ qd
    out = {}
    # (a) non-singular, crank at pi/4, x2dot = -2
    x1, y1 = np.cos(np.pi / 4), np.sin(np.pi / 4); x2 = 2 * x1
    Pq0 = np.array([[x1, y1, 0], [x1 - x2, y1, x2 - x1]])
    # velocities: [Pq; driver row] qd = [0;0;-2]
    qd = np.linalg.solve(np.vstack([Pq0, [0, 0, 1]]), [0, 0, -2.0])
    Pq, c = parts([x1, y1, x2], qd)
    K = np.block([[M, Pq.T], [Pq, np.zeros((2, 2))]])
    exact = np.linalg.solve(K, np.r_[Q, -c])[:3]
    for alpha in (1e4, 1e7):
        A = M + alpha * Pq.T @ Pq; lam = np.zeros(2); errs = []
        for it in range(4):
            qdd = np.linalg.solve(A, Q - alpha * Pq.T @ c - Pq.T @ lam)
            lam = lam + alpha * (Pq @ qdd + c); errs.append(float(np.linalg.norm(qdd - exact)))
        out[f"nonsingular_alpha_{int(alpha):d}_errors"] = errs
    out["nonsingular_exact_qdd"] = exact.tolist()
    # (b) singular, crank vertical
    q = [0, 1, 0]; qd = np.array([-1.0, 0, -2.0]); Pq, c = parts(q, qd); alpha = 1e4
    A = M + alpha * Pq.T @ Pq; lam = np.zeros(2); seq = []
    for it in range(4):
        qdd = np.linalg.solve(A, Q - alpha * Pq.T @ c - Pq.T @ lam); lam = lam + alpha * (Pq @ qdd + c); seq.append(qdd[1])
    out["singular_leading_matrix"] = A.tolist(); out["singular_rhs_y1"] = float((Q - alpha * Pq.T @ c)[1])
    out["singular_first_y1ddot"] = seq[0]; out["singular_y1ddot_after_3_updates"] = seq[3]
    out["singular_first_y1ddot_if_M22_is_1_3"] = -(2e4 + 9.81) / (2e4 + 1 / 3)
    return out

def TC_GDJ_03():
    """GdJ Ex 4.6 uniform bar mass matrix (natural coords), by quadrature."""
    s = np.linspace(0, 1, 20001); w = np.ones_like(s); w[0] = w[-1] = 0.5; w /= w.sum()
    N1, N2 = 1 - s, s
    return dict(M11=float(np.sum(w * N1 * N1)), M12=float(np.sum(w * N1 * N2)), M22=float(np.sum(w * N2 * N2)))
