"""Independent checks for docs/review_phase2.md (phase-2 review). Uses the solver and the output functions only to
evaluate; the stack-up, allocation, toggle search, Ackermann and Jacobian checks are written here, not taken from
suspkin.tolerance or suspkin.design (except the multiplier check, which re-runs the design to difference f*).

    python scripts/review_phase2_check.py            (about 2 minutes)
    python scripts/review_phase2_check.py --multiplier   (+ 1 minute: df*/dmu by re-solving study A0)
"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
R = str(ROOT) + "/"


# ---------------------------------------------------------------- toggle, margins, Ackermann (studies A, B)
import math, sys
import numpy as np
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.wheel import wheel_outputs

L_WB = 1549.8


def toggle(m, lim=-45.0):
    """walk rack from 0 to lim with 0.5 mm steps, Newton warm start, bisection to 1e-5 at failure / branch jump."""
    sig0 = m.system.branch_signature(m.q0)
    q, s = m.q0, 0.0
    h = -0.5
    while s > lim:
        t = max(s + h, lim)
        r = m.solve(q_start=q, rack_travel=t)
        sig = m.system.branch_signature(r.q) if r.ok else None
        good = r.ok and all(a == b for a, b in zip(sig, sig0) if a != 0)
        if good:
            q, s = r.q, t
        else:
            if abs(h) < 1e-5:
                return s, q
            h *= 0.5
    return math.nan, q


def mu_geom(m, q):
    X = m.system.state(q)
    L, U, T, I = X.pt("LBJ"), X.pt("UBJ"), X.pt("TRO"), X.pt("TRI")
    u = (U - L) / np.linalg.norm(U - L)
    r = T - L
    rp = r - (r @ u) * u
    t = np.cross(u, rp)
    d = T - I
    return math.degrees(math.asin(abs(d @ t) / np.linalg.norm(d) / np.linalg.norm(t)))


def mu_exact(m, pose):
    """angle of the tie rod out of the plane normal to TRO's actual steer velocity (WC z held)"""
    V = m.system.velocity_state(pose.qd["rack_travel"])
    X = m.system.state(pose.q)
    d = X.pt("TRO") - X.pt("TRI")
    v = V.pt("TRO")
    return math.degrees(math.asin(abs(d @ v) / np.linalg.norm(d) / np.linalg.norm(v)))


def delta_L(m, q):
    return -wheel_outputs(m, q).toe_deg


def ack(m, s):
    p0 = solve_pose(m)
    pp, pm = solve_pose(m, rack_travel=s), solve_pose(m, rack_travel=-s)
    t0 = wheel_outputs(m, p0.q).toe_deg
    wp, wm = wheel_outputs(m, pp.q), wheel_outputs(m, pm.q)
    dl = -(wp.toe_deg - t0)            # left wheel steer at +s (yaw sense)
    dr = wm.toe_deg - t0              # right wheel = mirror of template at -s
    G_L = wp.steer_axis_ground_point
    G_R = wm.steer_axis_ground_point * np.array([1, -1, 1])
    T = np.linalg.norm((G_L - G_R)[:2])
    turn = np.sign(dl + dr)
    di, do = (dl, dr) if turn > 0 else (dr, dl)
    di, do = abs(math.radians(di)), turn * math.radians(do)
    do_id = math.atan(1.0 / (1.0 / math.tan(di) + T / L_WB))
    return 100 * (di - do) / (di - do_id), dl, dr


def facts(hp, name):
    m = build_corner(hp)
    st, qt = toggle(m)
    out = {"name": name, "toggle": st}
    for r in (-25.0, -30.0):
        p = solve_pose(m, rack_travel=r)
        out[f"mu{r:g}"] = mu_geom(m, p.q) if p.ok else math.nan
        out[f"mux{r:g}"] = mu_exact(m, p) if p.ok else math.nan
        out[f"dL{r:g}"] = delta_L(m, p.q) if p.ok else math.nan
    out["mu_at_toggle"] = mu_geom(m, qt)
    out["dL_toggle"] = delta_L(m, qt)
    for s in (5.0, 10.0, 20.0):
        out[f"ack{s:g}"] = ack(m, s)[0]
    out["tierod"] = float(np.linalg.norm(hp.points["TRO"] - hp.points["TRI"]))
    return out


def study_ab(names):
    hp0 = load_hardpoints(R + "data/ulm019_front.yaml").corners["FL"]
    rows = [facts(hp0, "current")]
    for n in names:
        hp = load_hardpoints(R + f"reports/ulm019_design_studies/{n}.yaml").corners["FL"]
        rows.append(facts(hp, n))
    for o in rows:
        mg = o["toggle"]
        k = o["mu-30"] / math.sqrt(-mg - 30) if math.isfinite(mg) and mg < -30 else math.nan
        print(f"{o['name']:32s} toggle {mg:8.3f} margin {(-mg - 30):6.3f} mu25 {o['mu-25']:6.2f} mu30 {o['mu-30']:6.2f}"
              f" mux25 {o['mux-25']:6.2f} mux30 {o['mux-30']:6.2f} mu@tog {o['mu_at_toggle']:5.2f}"
              f" dL30 {o['dL-30']:7.3f} dLtog {o['dL_toggle']:7.3f} k {k:5.2f}"
              f" ack {o['ack5']:6.2f} {o['ack10']:6.2f} {o['ack20']:6.2f} tr {o['tierod']:.2f}")


# ---------------------------------------------------------------- study C
import math, sys
import numpy as np
import yaml
from scipy.optimize import minimize
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.sensitivity import OUTPUTS, with_coordinates


def check_c():

    H = 1e-2
    for axle, cid in (("front", "FL"), ("rear", "RL")):
        hp = load_hardpoints(R + f"data/ulm019_{axle}.yaml").corners[cid]
        tol = yaml.safe_load(open(R + f"studies/ulm019_C_tolerance_{axle}.yaml", encoding="utf-8"))
        pts = [k for k in hp.points if k not in ("SP", "CP")]
        t = {p: tol["classes"][tol["points"][p]] if p in tol["points"] else tol["default"] for p in pts}
        probes = [("toe_deg", -25.0), ("toe_deg", 25.0), ("bump_camber_deg_per_m", 0.0), ("bump_steer_deg_per_m", 0.0),
                  ("motion_ratio", 0.0)]

        def outs(h):
            m = build_corner(h)
            y = []
            for o, z in probes:
                p = solve_pose(m, wheel_centre_z=z)
                assert p.ok
                y.append(OUTPUTS[o](m, p.q, p.p))
            return np.array(y)

        coords = [(p, a) for p in pts for a in range(3)]
        tv = np.array([t[p] for p, _ in coords])
        S = np.zeros((len(probes), len(coords)))
        for j, c in enumerate(coords):
            S[:, j] = (outs(with_coordinates(hp, {c: H})) - outs(with_coordinates(hp, {c: -H}))) / (2 * H)
        W = np.abs(S) @ tv
        RSS = np.sqrt(((S * tv) ** 2).sum(1))
        print(axle, "W", dict(zip([f"{o}@{z:g}" for o, z in probes], np.round(W, 4))))
        print(axle, "RSS", np.round(RSS, 4))
        # shares of toe at the widest of +-25 and of camber gain
        for i in (int(np.argmax(W[:2])), 2):
            c = np.abs(S[i]) * tv
            by = {}
            for (p, a), v in zip(coords, c):
                by[p] = by.get(p, 0) + v
            top = sorted(by.items(), key=lambda kv: -kv[1])[:6]
            print("  shares", probes[i], [(p, round(100 * v / W[i], 1)) for p, v in top])
        # allocation: per point t_p, A t <= B for toe(-25), toe(+25) band .1, camber gain band 1
        A = np.zeros((3, len(pts)))
        for j, (p, a) in enumerate(coords):
            A[:, pts.index(p)] += np.abs(S[[0, 1, 2], j])
        B = np.array([0.1, 0.1, 1.0])
        given = np.array([t[p] for p in pts])
        print("  usage given", np.round(A @ given / B, 3), "scale", round(1 / (A @ given / B).max(), 4))
        # independent solve: trust-constr in t directly
        lo, hi = 0.05, 2.0
        r = minimize(lambda x: -np.sum(np.log(x)), np.full(len(pts), 0.06), jac=lambda x: -1 / x, method="trust-constr",
                     bounds=[(lo, hi)] * len(pts),
                     constraints=[{"type": "ineq", "fun": lambda x: B - A @ x, "jac": lambda x: -A}],
                     options={"gtol": 1e-12, "xtol": 1e-14, "maxiter": 5000})
        tb = r.x
        rec = np.maximum(np.floor(tb / 0.05 + 1e-9) * 0.05, 0.05)
        print("  balanced", {p: round(v, 3) for p, v in zip(pts, tb)})
        print("  rounded", {p: round(v, 2) for p, v in zip(pts, rec)})
        alone = {p: (B[A[:, k] > 0] / A[A[:, k] > 0, k]).min() if np.any(A[:, k] > 0) else math.inf for k, p in enumerate(pts)}
        print("  alone", {p: round(v, 2) for p, v in alone.items()})
        print("  check rounded: toe", np.round((A @ rec)[:2], 4), "camber gain", round((A @ rec)[2], 4))
        imr = 4
        print("  MR", "W", round(W[imr], 4))


# ---------------------------------------------------------------- design Jacobian
import math, sys
import numpy as np
import yaml
from suspkin.design import problem_from_dict, DesignEvaluator
from suspkin.model import build_corner
from suspkin.outputs.pose import solve_pose
from suspkin.sensitivity import OUTPUTS, with_coordinates
from suspkin.design.run import _fill_hold


def check_j():

    doc = yaml.safe_load(open(R + "studies/ulm019_A_toggle.yaml", encoding="utf-8"))
    doc["constraints"][0].update(rack=30, min_angle_deg=10)   # the A0 problem (its design is evaluated)
    doc["targets"].append({"output": "ackermann_pct", "rack": 10, "value": 50.0, "tolerance": 1.0,
                           "wheelbase_mm": 1549.8})
    doc["targets"].append({"output": "krc_height_mm", "value": 30.0})
    doc["targets"].append({"output": "bump_steer_deg_per_m", "value": 0.0})
    prob = problem_from_dict(doc, base_dir=R + "studies")
    ev = DesignEvaluator(prob, rho=0.0)
    _fill_hold(prob)
    ev = DesignEvaluator(prob, rho=0.0)
    a1 = yaml.safe_load(open(R + "reports/ulm019_design_studies/A0_toggle_mu10_at_30.yaml", encoding="utf-8"))
    moved = a1["corners"][0]["provenance"]["design"]["moved"]
    x1 = np.array([v.base + moved[v.label] for v in prob.variables])


    def quantity_by_resolve(hp, q):
        m = build_corner(hp, prob.drivers)
        ys = []
        for key, out in q.probes:
            t = dict(key)
            # walk in from design in 2 mm steps
            qq = m.q0
            mx = max([abs(v) for v in t.values()] + [0.0])
            n = max(1, int(math.ceil(mx / 2.0)))
            for i in range(1, n + 1):
                p = solve_pose(m, qq, **{k: v * i / n for k, v in t.items()})
                assert p.ok, (key, i)
                qq = p.q
            ys.append(OUTPUTS[out](m, p.q, p.p))
        ys = np.array(ys)
        return float(ys[0]) if q.combine is None else float(q.combine(ys))


    qs = [t.quantity for t in prob.targets] + [c.quantity for c in prob.output_constraints]
    for label, x in (("A0 solution", x1), ("interior", prob.variables and np.array([v.base for v in prob.variables]) + np.array([2, -3, 1.5, -2, 1, 2.5]))):
        z = ev.z_of(x)
        ev.tau = 1.0
        e = ev.evaluate(z, jac=True)
        if not e.ok:
            print(label, "not ok", e.message); continue
        J = e.dvalues  # per mm
        worst = 0.0
        for h in (1e-2, 1e-3):
            Jfd = np.zeros_like(J)
            for j, v in enumerate(prob.variables):
                hp_p = with_coordinates(prob.corner, {v.coord: x[j] - v.base + h, **{w.coord: x[i] - w.base for i, w in enumerate(prob.variables) if i != j}})
                hp_m = with_coordinates(prob.corner, {v.coord: x[j] - v.base - h, **{w.coord: x[i] - w.base for i, w in enumerate(prob.variables) if i != j}})
                for i, q in enumerate(qs):
                    Jfd[i, j] = (quantity_by_resolve(hp_p, q) - quantity_by_resolve(hp_m, q)) / (2 * h)
            sc = np.abs(Jfd).max(axis=1); keep = sc > 1e-7; rel = np.where(keep, np.max(np.abs(J - Jfd), axis=1) / np.maximum(sc, 1e-300), 0); print("  skipped rows (|dy/dx|<1e-7):", [qs[i].name for i in np.nonzero(~keep)[0]], "abs err there", np.abs(J-Jfd)[~keep].max(initial=0))
            print(label, "h", h, "max rel err per row max", rel.max(), "worst row", qs[int(rel.argmax())].name)


# ---------------------------------------------------------------- LF.x null direction
import sys, glob
import numpy as np
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.sensitivity import OUTPUTS, with_coordinates


def check_n():

    path = R + "data/reference/blundell_4_10_front_left.yaml"
    hp = load_hardpoints(path).corners["FL"]
    ax = hp.points["LR"] - hp.points["LF"]
    print("LF", hp.points["LF"], "LR", hp.points["LR"], "axis unit", ax / np.linalg.norm(ax))


    def curves(h):
        m = build_corner(h)
        out = []
        for z in np.linspace(-60, 60, 9):
            p = solve_pose(m, wheel_centre_z=z)
            out.append([OUTPUTS[o](m, p.q, p.p) for o in ("camber_deg", "toe_deg", "half_track_change_mm", "motion_ratio")])
        return np.array(out)


    c0 = curves(hp)
    u = ax / np.linalg.norm(ax)
    along = with_coordinates(hp, {("LF", 0): 15 * u[0], ("LF", 1): 15 * u[1], ("LF", 2): 15 * u[2]})
    print("max curve change, LF slid 15 mm along LF-LR:", np.abs(curves(along) - c0).max(axis=0))
    xonly = with_coordinates(hp, {("LF", 0): 15.0})
    print("max curve change, LF.x +15 mm:", np.abs(curves(xonly) - c0).max(axis=0))
    zonly = with_coordinates(hp, {("LF", 2): 1.0})
    print("for scale, LF.z +1 mm:", np.abs(curves(zonly) - c0).max(axis=0))


# ---------------------------------------------------------------- Monte Carlo
import sys, numpy as np, yaml
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.sensitivity import OUTPUTS, with_coordinates


def check_mc():
    hp = load_hardpoints(R + "data/ulm019_front.yaml").corners["FL"]
    tol = yaml.safe_load(open(R + "studies/ulm019_C_tolerance_front.yaml", encoding="utf-8"))
    pts = [k for k in hp.points if k not in ("SP", "CP")]
    coords = [(p, a) for p in pts for a in range(3)]
    t = np.array([tol["classes"][tol["points"][p]] for p, _ in coords])
    m0 = build_corner(hp); p0 = solve_pose(m0, wheel_centre_z=-25.0)
    rng = np.random.default_rng(99); ys = []
    for _ in range(2000):
        db = rng.uniform(-1, 1, len(t)) * t
        m = build_corner(with_coordinates(hp, dict(zip(coords, db))))
        p = solve_pose(m, p0.q, wheel_centre_z=-25.0)
        ys.append(OUTPUTS["toe_deg"](m, p.q, p.p))
    ys = np.array(ys); print("toe@-25 MC sigma", ys.std(ddof=1), "SE", ys.std()/np.sqrt(4000), "mean shift", ys.mean() - OUTPUTS["toe_deg"](m0, p0.q, p0.p), "range", ys.min()-OUTPUTS["toe_deg"](m0,p0.q,p0.p), ys.max()-OUTPUTS["toe_deg"](m0,p0.q,p0.p))


# ---------------------------------------------------------------- multiplier
import sys, copy
import numpy as np
import yaml
from suspkin.design import problem_from_dict, run_design


def check_m():
    doc = yaml.safe_load(open(R + "studies/ulm019_A_toggle.yaml", encoding="utf-8"))
    out = {}
    for mu in (9.5, 10.0, 10.5):
        d = copy.deepcopy(doc)
        d["constraints"][0]["rack"] = 30.0          # the A0 problem
        d["constraints"][0]["min_angle_deg"] = mu
        res = run_design(problem_from_dict(d, base_dir=R + "studies"))
        ev_f = res.best.f
        rt = np.array([(t.after - t.target) / t.tolerance for t in res.targets])
        ftar = 0.5 * float(rt @ rt)
        lam = [c.multiplier for c in res.constraints if "-30" in c.name][0]
        out[mu] = (ev_f, ftar, lam)
        print(mu, res.status.value, "f", ev_f, "target part", ftar, "reg part", ev_f - ftar, "lambda(-30)", lam,
              [ (c.name, round(c.value_after, 4), round(c.multiplier, 6)) for c in res.constraints])
    print("df*/dmu_min by re-solve", (out[10.5][0] - out[9.5][0]) / 1.0, "  reported lambda", out[10.0][2],
          "(relaxing min angle by delta lowers f by lambda*delta, so df*/dmu_min = +lambda)")
    print("target-part share of df*/dmu", (out[10.5][1] - out[9.5][1]))



if __name__ == "__main__":
    print("== studies A and B (toggle by own walk + bisection, mu, exact transmission angle, Ackermann by the cot law)")
    study_ab(["A0_toggle_mu10_at_30", "A1_toggle_margin_2mm", "A2_toggle_margin_5mm", "A3_toggle_margin_2mm_F11_only",
              "B0_ackermann_parallel_15mm_box", "B1_ackermann_keep_toggle", "B2_ackermann_parallel", "B3_ackermann_anti"])
    print("== study C (S by central differences of full re-solves)"); check_c()
    print("== design Jacobian vs re-solves"); check_j()
    print("== LF.x null direction"); check_n()
    print("== Monte Carlo, front toe at -25 mm, independent seed"); check_mc()
    if "--multiplier" in sys.argv:
        print("== multiplier"); check_m()
