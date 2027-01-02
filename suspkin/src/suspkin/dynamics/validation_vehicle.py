"""Verification of the vehicle-model extensions against analytical references (docs/dynamics_validation.md cases
22 to 27): compliance steer and camber against the engine's compliance study, the chassis-twist load transfer
against the two-springs-in-series closed form, the steering-wheel torque against a hand calculation from the scrub
radius and the mechanical trail, the 4-post rig against the 2-DOF quarter car, the random road's PSD against its
ISO 8608 class, and the constant aero map against the constant-coefficient aero. ``validation.all_cases`` runs them."""
from __future__ import annotations

import copy
import math
from typing import Any

import numpy as np

from suspkin.dynamics import analytic, tracks
from suspkin.dynamics.build import build_car
from suspkin.dynamics.model import G, Inputs, Model, static_equilibrium
from suspkin.dynamics.setup import load_setup


def _check(name: str, sim: float, ref: float, tol: float, unit: str, rel: bool = True, note: str = "") -> dict:
    err = (sim - ref) / ref if rel else sim - ref
    return {"name": name, "sim": sim, "analytic": ref, "error": err, "tolerance": tol, "relative": rel,
            "unit": unit, "pass": bool(abs(err) <= tol), "note": note}


def _baseline() -> Any:
    from suspkin.dynamics.validation import BASELINE
    return load_setup(BASELINE)


# ------------------------------------------------------------------------------------------- 11 compliance
def kc_compliance(car: Any, corner: int, load: str = "Fy", value: float = -1000.0) -> dict[str, float]:
    """Static K&C load on one corner in the vehicle model: the car level at its static heights, the load added to
    that corner's tyre force (template frame: Fy −1000 N = inboard on a left wheel), the compliance state updated
    from the loads exactly as a time step does, and the wheel's toe and camber change read from its spin axis.
    Returns Δtoe and Δcamber (deg) and the change of the rack force (N)."""
    m = car.model()
    p = car.params
    x = p.ext
    st = car.static.copy()
    st.R = np.eye(3)                                # the K&C rig's level body
    ev0 = m.evaluate(st, Inputs())
    ev0["ud"] = np.zeros(14)
    n0 = st.copy()
    x.update(p, st, ev0, Inputs(), n0, 1e-3)
    ev1 = copy.copy(ev0)
    key = {"Fx": "Fx", "Fy": "Fy"}[load]
    v = np.asarray(ev0[key], float).copy()
    v[corner] += value * (1.0 if load == "Fx" or corner % 2 == 0 else -1.0)     # template frame → body frame
    ev1[key] = v
    n1 = st.copy()
    x.update(p, st, ev1, Inputs(), n1, 1e-3)

    def ang(cl: Any) -> tuple[float, float]:
        s2 = st.copy()
        s2.cl = cl
        a = m.evaluate(s2, Inputs())["e"]["a"][corner]
        if corner % 2:
            a = np.array([-a[0], a[1], -a[2]])      # right corner: the template axis −M a
        return math.degrees(math.atan2(a[0], a[1])), math.degrees(-math.asin(a[2]))
    t0, c0 = ang(n0.cl)
    t1, c1 = ang(n1.cl)
    return {"toe_deg": t1 - t0, "camber_deg": c1 - c0, "rack_N": float(n1.cl[10] - n0.cl[10]),
            "loaded_radius_mm": float(p.tyre.R0 - ev0["pen"][corner]) * 1e3}


def engine_kc(car: Any, axle: str, loaded_radius_mm: float, with_rack: bool) -> dict[str, float]:
    """The engine's compliance study of the axle (``compliance.study.axle_compliance``, K&C convention) with the same
    elements, the rack support at the vehicle model's steering stiffness and the model's loaded radius."""
    from suspkin.compliance.study import axle_compliance
    from suspkin.dynamics.elasto import _corner_model, corner_spec
    from suspkin.outputs.pose import solve_pose
    s = car.setup
    spec = corner_spec(s.get(f"compliance.{axle}"), rack_rigid=not with_rack)
    if with_rack:
        spec.rack_N_per_mm = car.params.ext.elasto.k_steer * 1e-3
    path = s.front_file if axle == "front" else s.rear_file
    mod = _corner_model(path)
    mod.loaded_radius = loaded_radius_mm
    kw = {"wheel_centre_z": 0.0}
    if "rack_travel" in mod.drivers:
        kw["rack_travel"] = 0.0
    q = solve_pose(mod, **kw).q
    r = axle_compliance(mod, q, spec, float(s.get(f"springs.{axle}.rate_N_per_mm")), "wheel_centre_z", 0.1, axle)
    return r.coefficients


def compliance_case() -> list[dict]:
    car = build_car(_baseline().with_values({"compliance.enabled": True}))
    out = []
    for axle, corner in (("front", 0), ("front", 1), ("rear", 2)):
        dyn = kc_compliance(car, corner)
        eng = engine_kc(car, axle, dyn["loaded_radius_mm"], with_rack=(axle == "front"))
        nm = ("FL", "FR", "RL", "RR")[corner]
        rack = " (rack mounting and column in series)" if axle == "front" else ""
        out.append(_check(f"{nm} compliance steer, Fy 1 kN inboard{rack}", dyn["toe_deg"],
                          eng["steer_fy_inboard_deg_per_kN"], 0.01, "deg/kN",
                          note="engine compliance study, K&C convention"))
        out.append(_check(f"{nm} compliance camber, Fy 1 kN inboard", dyn["camber_deg"],
                          eng["camber_fy_inboard_deg_per_kN"], 0.01, "deg/kN"))
    return out


# ------------------------------------------------------------------------------------------- 12 chassis twist
def quasi_static_lltd(car: Any, ay_g: float = 0.5, iters: int = 60) -> float:
    """Front LLTD of the full model in quasi-static cornering (d'Alembert a_y, axle lateral forces from the yaw
    balance, equal left and right, no steer), the chassis twist iterated to its equilibrium."""
    p = car.params
    m = Model(p)
    x_f, x_r = p.x_axle
    L = float(x_f - x_r)
    x_cg = float(car.info["cg_total_m"][0])
    M = p.M_total
    ay = ay_g * G
    Fyf = M * ay * (x_cg - x_r) / L
    Fy = np.array([Fyf / 2, Fyf / 2, (M * ay - Fyf) / 2, (M * ay - Fyf) / 2])
    Fx = np.zeros(4)
    acc = np.array([0.0, ay, 0.0])
    st = car.static.copy()
    xs = None
    for frac in (0.25, 0.5, 0.75, 1.0):
        st, xs, _ = static_equilibrium(m, st, solve_preload=False, force_override=(Fx, Fy * frac),
                                       inertial=acc * frac, x_start=xs, return_x=True)
    for _ in range(iters):
        if p.ext is None or p.ext.elasto is None:
            break
        ev = m.evaluate(st, Inputs(), horizontal=False, force_override=(Fx, Fy), inertial=acc)
        ev["ud"] = np.zeros(14)
        n = st.copy()
        p.ext.update(p, st, ev, Inputs(), n, 1e-3)
        d = np.inf if st.cl is None else float(np.max(np.abs(n.cl[8:10] - st.cl[8:10])))
        st.cl = n.cl
        st, xs, _ = static_equilibrium(m, st, solve_preload=False, force_override=(Fx, Fy), inertial=acc,
                                       x_start=xs, return_x=True)
        if d < 1e-13:
            break
    Fz = m.evaluate(st, Inputs(), horizontal=False, force_override=(Fx, Fy), inertial=acc)["Fz"]
    dff, dfr = (Fz[1] - Fz[0]) / 2, (Fz[3] - Fz[2]) / 2
    return float(dff / (dff + dfr))


def twist_case() -> list[dict]:
    from suspkin.dynamics.validation import linear_car, steady_turn
    base = {"compliance.enabled": True, "compliance.corners": False, "compliance.steering_system": False}
    out = []
    for arb in (0.0, 300.0):
        rigid = None
        for kt in (None, 1000.0, 300.0):
            car = linear_car({**base, "compliance.chassis_torsion_Nm_per_deg": kt, "arb.front.at_bar_Nm_per_deg": arb})
            tw = car.params.ext.elasto.twist
            ref = analytic.roll_response(car, None if tw is None else (float(tw.K[0]), float(tw.K[1])))["lltd_front"]
            sim = quasi_static_lltd(car)
            tag = f"front ARB {arb:g} Nm/deg, chassis " + ("rigid" if kt is None else f"{kt:g} Nm/deg")
            out.append(_check(f"LLTD front, {tag} (quasi-static)", sim, ref, 0.002, "-", rel=False,
                              note="two springs in series per axle: K_phi K_seg/(K_phi + K_seg)"))
            if kt is None:
                rigid = (sim, ref)
            elif kt == 300.0 and rigid is not None:
                out.append(_check(f"LLTD shift from the chassis twist (300 Nm/deg), front ARB {arb:g} Nm/deg",
                                  sim - rigid[0], ref - rigid[1], 0.03, "-"))
    # the time-domain steady turn agrees with the closed form as well as the rigid car does (case 2)
    car = linear_car({**base, "compliance.chassis_torsion_Nm_per_deg": 300.0})
    tw = car.params.ext.elasto.twist
    s = steady_turn(car, -3.0)
    ref = analytic.roll_response(car, (float(tw.K[0]), float(tw.K[1])))
    out.append(_check("LLTD front, chassis 300 Nm/deg, time-domain steady turn", s["lltd_front"], ref["lltd_front"],
                      0.01, "-", rel=False, note="15 m/s, rack −3 mm, as case 2"))
    return out


# ------------------------------------------------------------------------------------------- 13 steering torque
def hand_steering(car: Any, Fx: Any, Fy: Any, ax: float, ay: float) -> dict[str, float]:
    """The model's rack force and steering-wheel torque against the hand calculation at a quasi-static state:
    M_kp = k_z (−t F_y − r_s F_x − F_z (r_s tan caster + t tan KPI)) from the trail t and the scrub radius r_s at the
    contact point, plus the unsprung weight's moment about the axis; rack force through the tie-rod statics."""
    from suspkin.dynamics.steering import kingpin_geometry
    p = car.params
    m = Model(p)
    stz = p.ext.steering
    Fx, Fy = np.asarray(Fx, float), np.asarray(Fy, float)
    acc = np.array([ax, ay, 0.0])
    st = car.static.copy()
    xs = None
    for frac in (0.25, 0.5, 0.75, 1.0):
        st, xs, _ = static_equilibrium(m, st, solve_preload=False, force_override=(Fx * frac, Fy * frac),
                                       inertial=acc * frac, x_start=xs, return_x=True)
    ev = m.evaluate(st, Inputs(), horizontal=False, force_override=(Fx, Fy), inertial=acc)
    hub = bool(p.powertrain.outboard)                       # hub motors on the upright, as the model's T_out
    T_out = np.where(Fx < 0, ev["dist"] * Fx if p.brakes.outboard else 0.0, ev["dist"] * Fx if hub else 0.0)
    Q, parts = stz.rack_force(p, st, ev, T_out, acc)
    R, e = st.R, ev["e"]
    F_b = (np.asarray(ev["Fx"])[:, None] * ev["x_w"] + np.asarray(ev["Fy"])[:, None] * ev["y_w"]
           + ev["Fz"][:, None] * ev["n"]) @ R
    Pb = ev["rhoP"] + p.r_cg
    g_b = R[2, :] * (-p.gravity)
    hand = 0.0
    rows = {}
    for c in (0, 1):
        Mm = np.diag([1.0, -1.0, 1.0]) if c == 1 else np.eye(3)
        g = kingpin_geometry(car.setup.front_file, float(st.s[c]) * 1e3, st.rack if c == 0 else -st.rack)
        L, U, TRO, TRI = (g[k] * 1e-3 for k in ("L", "U", "TRO", "TRI"))
        P, F, W = Mm @ Pb[c], Mm @ F_b[c], Mm @ e["W"][c]
        k = (U - L) / np.linalg.norm(U - L)
        Gp = L + (P[2] - L[2]) / k[2] * k                    # the axis' point at the contact point's height
        t, rs = float((Gp - P)[0]), -float((Gp - P)[1])
        tc, tk, kz = -k[0] / k[2], -k[1] / k[2], k[2]
        Mkp = kz * (-t * F[1] - rs * F[0] - F[2] * (rs * tc + t * tk))
        Mu = float(k @ np.cross(W - L, p.m_u[c] * (Mm @ (g_b - acc))))
        d = (TRO - TRI) / np.linalg.norm(TRO - TRI)
        f = -(Mkp + Mu) / float(k @ np.cross(TRO - L, d))
        r_t = -f * d[1]
        hand += r_t if c == 0 else -r_t
        rows[c] = {"trail_mm": t * 1e3, "scrub_mm": rs * 1e3, "M_kp_Nm": Mkp, "model_N": float(parts[c]),
                   "hand_N": float(r_t if c == 0 else -r_t)}
    return {"Q_model_N": Q, "Q_hand_N": hand, "T_model_Nm": stz.wheel_torque(Q, 0.0),
            "T_hand_Nm": stz.wheel_torque(hand, 0.0), "corners": rows}


def steering_case() -> list[dict]:
    from suspkin.dynamics.validation import linear_car
    car = linear_car()
    p = car.params
    M = p.M_total
    x_f, x_r = p.x_axle
    L = float(x_f - x_r)
    x_cg = float(car.info["cg_total_m"][0])
    ay = 0.5 * G
    Fyf = M * ay * (x_cg - x_r) / L
    out = []
    r = hand_steering(car, np.zeros(4), [Fyf / 2, Fyf / 2, (M * ay - Fyf) / 2, (M * ay - Fyf) / 2], 0.0, ay)
    c0 = r["corners"][0]
    out.append(_check("steering-wheel torque, 0.5 g cornering (lateral forces, no aligning moment)", r["T_model_Nm"],
                      r["T_hand_Nm"], 0.01, "N m", note=f"trail {c0['trail_mm']:.1f} mm, scrub {c0['scrub_mm']:.1f} mm"))
    out.append(_check("rack force, 0.5 g cornering", r["Q_model_N"], r["Q_hand_N"], 0.01, "N"))
    fx = np.array([-700.0, -300.0, -250.0, -250.0])
    r = hand_steering(car, fx, np.zeros(4), float(fx.sum()) / M, 0.0)
    out.append(_check("steering-wheel torque, braking 700 N left and 300 N right front (outboard brakes)",
                      r["T_model_Nm"], r["T_hand_Nm"], 0.01, "N m", note="scrub radius at the contact point"))
    return out


# ------------------------------------------------------------------------------------------- 14 rig, road PSD
def quarter_car_case() -> list[dict]:
    from suspkin.dynamics.rig import quarter_car_frf, sine_dwell
    s0 = _baseline()
    car0 = build_car(s0)
    p = car0.params
    x_f, x_r = (float(v) for v in p.x_axle)
    L = x_f - x_r
    xs = float(p.r_cg[0])
    a, b = x_f - xs, xs - x_r
    c = 1500.0
    lin = [[0.0, 0.0], [1.0, c]]
    s = s0.with_values({"mass.inertia": {"Iyy_kgm2": p.M_s * a * b}, "aero.ClA_m2": 0.0, "aero.CdA_m2": 0.0,
                        "dampers.front.bump": lin, "dampers.front.rebound": lin, "dampers.rear.bump": lin,
                        "dampers.rear.rebound": lin})
    car = build_car(s)
    p = car.params
    freqs = [1.0, 2.0, 3.0, 4.5, 6.0, 10.0, 14.0, 17.0]
    r = sine_dwell(car, freqs)
    ad = analytic.axle_data(car)["front"]
    Ls = float(car.maps.evaluate(np.zeros(4), 0.0)["L_s"][0])
    qc = quarter_car_frf(np.array(freqs), p.M_s * b / L / 2, float(p.m_u[0]), ad.wheel_rate, c * Ls * Ls,
                         float(p.tyre.Cz), float(p.tyre.Kz))
    out = []
    for i, f in enumerate(freqs):
        hs, ha = r["body_z_FL"][i], qc["body"][i]
        out.append(_check(f"body / post at {f:g} Hz (FL)", float(abs(hs)), float(abs(ha)), 0.025, "mm/mm",
                          note=f"phase {math.degrees(np.angle(hs)):.1f}° vs {math.degrees(np.angle(ha)):.1f}°"))
    for i, f in enumerate(freqs):
        if f in (4.5, 10.0, 17.0):
            fs, fa = r["dFz_FL"][i], qc["tyre_load"][i] * 1e-3
            out.append(_check(f"tyre-load variation / post at {f:g} Hz (FL)", float(abs(fs)), float(abs(fa)), 0.025,
                              "N/mm"))
    return out


def road_psd_case() -> list[dict]:
    from suspkin.dynamics.road import ISO_CLASSES, attach, fit_class, iso8608_profile, psd_welch
    out = []
    for cls, seed in (("A", 3), ("C", 1), ("D", 7)):
        x, H = iso8608_profile(cls, seed, 2000.0)
        n, Gd = psd_welch(x, H[0])
        fit = fit_class(n, Gd)
        out.append(_check(f"ISO 8608 class {cls}: G_d(n0) of the generated profile (waviness 2)", fit["Gd_n0_w2"],
                          ISO_CLASSES[cls], 0.10, "m³", note=f"fitted class {fit['class']}"))
        out.append(_check(f"ISO 8608 class {cls}: fitted waviness", fit["waviness"], 2.0, 0.05, "-"))
    # the same through the road surface on a track (what the wheels read)
    t = attach(tracks.straight(1200.0, width_m=6.0), [{"kind": "iso8608", "class": "C", "seed": 2, "from_m": 0.0,
                                                       "to_m": 1100.0}])
    ss = np.arange(0.0, 1100.0, 0.05)
    z, _, _ = t.surface.surface_sl(ss, np.full_like(ss, 0.62))
    n, Gd = psd_welch(ss, z)
    fit = fit_class(n, Gd)
    out.append(_check("class C on a track, the left wheel track as the wheel reads it", fit["Gd_n0_w2"],
                      ISO_CLASSES["C"], 0.10, "m³", note=f"fitted class {fit['class']}"))
    return out


# ------------------------------------------------------------------------------------------- 15 aero map
def aero_case() -> list[dict]:
    from suspkin.dynamics.aeromap import constant_map
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.simulate import simulate
    s = _baseline()
    ClA, CdA, sp = (float(s.get(k)) for k in ("aero.ClA_m2", "aero.CdA_m2", "aero.front_split"))
    runs = {}
    for tag, ch in (("constant", {}), ("map", {"aero.map": constant_map(ClA, CdA, sp)})):
        car = build_car(s.with_values(ch))
        tr = tracks.straight(400, width_m=400, speed=20.0)
        runs[tag] = simulate(car, tr, OpenLoop(car, rack=lambda t: -3.0 if t > 0.5 else 0.0, v_target=20.0),
                             t_max=3.0, stop_on=())
    a, b = runs["constant"].channels, runs["map"].channels
    worst = max(float(np.max(np.abs(a[k] - b[k]))) for k in a if k in b)
    out = [{"name": "constant aero map against the constant coefficients: largest channel difference (step steer, "
                    "20 m/s, 3 s, every channel)", "sim": worst, "analytic": 0.0, "error": worst, "tolerance": "0 (exact)",
            "relative": False, "unit": "-", "pass": worst == 0.0, "note": ""}]
    # a ride-height map read at the live ride heights: downforce = q ClA(rh_f, rh_r) at every logged sample
    mp = constant_map(ClA, CdA, sp)
    mp["ClA"] = [[ClA * (1.0 + 0.01 * (u - 30.0) - 0.004 * (w - 40.0)) for w in mp["rear_ride_height_mm"]]
                 for u in mp["front_ride_height_mm"]]
    car = build_car(s.with_values({"aero.map": mp}))
    r = simulate(car, tracks.sine_road(8.0, 6.0, speed=20.0), OpenLoop(car, v_target=20.0), t_max=4.0, stop_on=())
    c = r.channels
    cl = ClA * (1.0 + 0.01 * c["ride_height_front"] - 0.004 * c["ride_height_rear"])
    span = float(np.ptp(c["aero_ClA"]))
    err = float(np.max(np.abs(c["aero_ClA"] - cl) / cl))
    out.append({"name": f"ride-height map (linear in both heights) on an 8 mm sine road: the ClA applied against the "
                        f"table at the live ride heights, largest relative difference (ClA varies by {span:.3f} m²)",
                "sim": err, "analytic": 0.0, "error": err,
                "tolerance": "< 1e-9", "relative": False, "unit": "-", "pass": err < 1e-9, "note": ""})
    return out + aero_hand_case()


def aero_hand_case() -> list[dict]:
    """The model's aero loads from a non-constant map against a hand calculation: ClA = 3.0 + 0.02 (h_f − 30)
    − 0.008 (h_r − 40) + 0.0004 (h_f − 30)(h_r − 40) (bilinear: the map's cubic interpolation is exact for it),
    balance 0.40 + 0.002 (h_f − 30), CdA 1.2 + 0.003 (h_r − 40), design heights 30 and 40 mm; the body raised by
    Δz and pitched by θ (nose down +) at 20 m/s, the ride heights from the rigid-body geometry of the axle-line
    points, D = ½ρV² ClA(h_f, h_r) split by the balance at the axle lines, drag ½ρV² CdA. Catches a wrong ride-height
    sign, a wrong design offset, swapped table axes and an interpolation error."""
    s = _baseline()
    hf_n, hr_n = [10.0, 20.0, 30.0, 40.0, 50.0], [20.0, 30.0, 40.0, 50.0, 60.0]
    cla = lambda u, w: 3.0 + 0.02 * (u - 30.0) - 0.008 * (w - 40.0) + 0.0004 * (u - 30.0) * (w - 40.0)  # noqa: E731
    bal = lambda u, w: 0.40 + 0.002 * (u - 30.0)  # noqa: E731
    cda = lambda u, w: 1.2 + 0.003 * (w - 40.0)  # noqa: E731
    mp = {"design_ride_height_mm": [30.0, 40.0], "front_ride_height_mm": hf_n, "rear_ride_height_mm": hr_n,
          "ClA": [[cla(u, w) for w in hr_n] for u in hf_n], "CdA": [[cda(u, w) for w in hr_n] for u in hf_n],
          "balance_front": [[bal(u, w) for w in hr_n] for u in hf_n]}
    car = build_car(s.with_values({"aero.map": mp}))
    p = car.params
    m = Model(p)
    rho = float(s.get("aero.air_density_kg_m3"))
    worst = 0.0
    rows = []
    for dz_mm, th_deg in ((7.3, 0.0), (-6.1, 0.0), (2.5, 0.4), (-3.0, -0.5)):
        st = car.static.copy()
        th = math.radians(th_deg)
        c, sn = math.cos(th), math.sin(th)
        st.R = np.array([[c, 0.0, sn], [0.0, 1.0, 0.0], [-sn, 0.0, c]])      # rotation about +y: nose down for θ > 0
        st.X = np.array([0.0, 0.0, float(p.r_cg[2]) + dz_mm * 1e-3])
        st.V = np.array([20.0, 0.0, 0.0])
        ev = m.evaluate(st, Inputs())
        Df, Dr, Dd = ev["aero"]
        # axle-line point (x_a, 0, 0) of the body: height above its design height = Δz + z-row of R (x_a − r_cg) + r_cg z
        h = [dz_mm + 1e3 * (-sn * (float(x_a) - float(p.r_cg[0])) + c * (0.0 - float(p.r_cg[2])) + float(p.r_cg[2]))
             for x_a in p.x_axle]
        hf, hr = 30.0 + h[0], 40.0 + h[1]
        q = 0.5 * rho * 20.0 ** 2
        D = q * cla(hf, hr)
        want = (D * bal(hf, hr), D * (1.0 - bal(hf, hr)), q * cda(hf, hr))
        e = max(abs(a - b) for a, b in zip((Df, Dr, Dd), want)) / max(abs(x) for x in want)
        worst = max(worst, e)
        rows.append(f"h_f {hf:.2f} mm, h_r {hr:.2f} mm: D {Df + Dr:.1f} N")
    return [{"name": "non-constant (bilinear) aero map, body heaved and pitched at 20 m/s: front, rear downforce and "
             "drag against the hand calculation, largest relative difference", "sim": worst, "analytic": 0.0,
             "error": worst, "tolerance": "< 1e-9", "relative": False, "unit": "-", "pass": worst < 1e-9,
             "note": "; ".join(rows)}]


CASES = {"compliance": compliance_case, "chassis_twist": twist_case, "steering_torque": steering_case,
         "quarter_car": quarter_car_case, "road_psd": road_psd_case, "aero_map": aero_case}

__all__ = ["CASES", "aero_case", "aero_hand_case", "compliance_case", "engine_kc", "hand_steering", "kc_compliance", "quarter_car_case",
           "quasi_static_lltd", "road_psd_case", "steering_case", "twist_case"]
