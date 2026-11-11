"""The dynamics verification cases (docs/dynamics_validation.md): each function runs the time-domain model and the
matching analytical reference and returns both numbers with the tolerance the tests apply. ``run_all`` collects
them (``python -m suspkin dynamics validate`` writes the table).

The comparisons that need a linear reference run the generic FS car with the linear verification tyre
(``suspkin.tyre.linear``), no aero, no rolling resistance, an open rear differential (equal left/right torque, so
the drive adds no yaw moment) and a small wheel spin inertia (so the wheels' gyroscopic roll moment, which the
textbook models leave out, is negligible; it has its own check). Everything else is the full model.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Callable

import numpy as np

from suspkin.dynamics import analytic, tracks
from suspkin.dynamics.build import build_car
from suspkin.dynamics.driver import OpenLoop
from suspkin.dynamics.model import G, Inputs, Model, initial_state, static_equilibrium
from suspkin.dynamics.setup import load_setup
from suspkin.dynamics.simulate import simulate

ROOT = Path(__file__).resolve().parents[3]
BASELINE = ROOT / "data" / "examples" / "generic_fs_car" / "dynamics" / "baseline.yaml"
C_ALPHA = 20000.0           # N/rad per tyre, linear verification tyre
LINEAR_CASE = {"aero.ClA_m2": 0.0, "aero.CdA_m2": 0.0, "tyre.rolling_resistance": 0.0,
               "mass.wheel_inertia_kgm2": [0.01, 0.01], "powertrain.motor.rotor_inertia_kgm2": 0.0,
               "powertrain.layout": "rear_diff"}


def linear_car(changes: dict[str, Any] | None = None, C_alpha: float = C_ALPHA) -> Any:
    from suspkin.tyre.linear import LinearTyre
    s = load_setup(BASELINE).with_values({**LINEAR_CASE, **(changes or {})})
    return build_car(s, tyre=LinearTyre(C_alpha=C_alpha, C_kappa=40000.0, R0=0.24, Cz=105000.0))


def _check(name: str, sim: float, ref: float, tol: float, unit: str, rel: bool = True, note: str = "") -> dict:
    err = (sim - ref) / ref if rel else sim - ref
    return {"name": name, "sim": sim, "analytic": ref, "error": err, "tolerance": tol, "relative": rel,
            "unit": unit, "pass": abs(err) <= tol, "note": note}


def steady_turn(car: Any, rack: float, speed: float = 15.0, t: float = 5.0, dt: float = 1e-3) -> dict[str, float]:
    """Hold a rack travel at constant speed until steady; the last sample's channels."""
    tr = tracks.straight(400, width_m=400, speed=speed)
    r = simulate(car, tr, OpenLoop(car, rack=lambda tt: rack * min(tt / 0.5, 1.0), v_target=speed), t_max=t, dt=dt,
                 stop_on=())
    c = r.channels
    ay = float(c["ay"][-1])
    dff = (c["Fz_FR"][-1] - c["Fz_FL"][-1]) / 2
    dfr = (c["Fz_RR"][-1] - c["Fz_RL"][-1]) / 2
    return {"ay_g": ay, "K_deg_per_g": float(c["understeer_angle"][-1]) / ay, "roll_deg_per_g": float(c["roll"][-1]) / ay,
            "lltd_front": float(dff / (dff + dfr)), "wall_s": r.perf["wall_s"]}


def understeer_case() -> list[dict]:
    car = linear_car()
    ref = analytic.bicycle_understeer(car, (2 * C_ALPHA, 2 * C_ALPHA))
    out = []
    for rack in (-2.0, -4.0):
        s = steady_turn(car, rack)
        out.append(_check(f"understeer gradient, a_y = {s['ay_g']:.2f} g", s["K_deg_per_g"], ref["K_deg_per_g"], 0.03,
                          "deg/g", note="linear tyres; Gillespie K = W_f/C_f − W_r/C_r + roll steer"))
    # a stiffer rear gives understeer: the sign and size follow the bicycle model too
    from suspkin.tyre.linear import LinearTyre
    s0 = load_setup(BASELINE).with_values(LINEAR_CASE)

    class Split(LinearTyre):
        def forces4(self, Fz, kappa, alpha, gamma, Vx):  # noqa: ANN001, ANN201, N803
            fx, fy, mz, mx, my = super().forces4(Fz, kappa, alpha, gamma, Vx)
            return fx, fy * np.array([0.7, 0.7, 1.0, 1.0]), mz, mx, my
    car2 = build_car(s0, tyre=Split(C_alpha=C_ALPHA, C_kappa=40000.0, R0=0.24, Cz=105000.0))
    ref2 = analytic.bicycle_understeer(car2, (2 * 0.7 * C_ALPHA, 2 * C_ALPHA))
    s2 = steady_turn(car2, -3.0)
    out.append(_check("understeer gradient, front C_α × 0.7", s2["K_deg_per_g"], ref2["K_deg_per_g"], 0.03, "deg/g",
                      note="an understeering split"))
    return out


def roll_lltd_case() -> list[dict]:
    out = []
    lltd = {}
    for arb in (0.0, 300.0):
        car = linear_car({"arb.front.at_bar_Nm_per_deg": arb})
        ref = analytic.roll_response(car)
        s = steady_turn(car, -3.0)
        tag = f"front ARB {arb:g} N·m/deg at the bar ({ref['k_phi_arb_front_Nm_per_deg']:.0f} at the wheels)"
        out.append(_check(f"roll gradient, {tag}", s["roll_deg_per_g"], ref["roll_gradient_deg_per_g"], 0.04,
                          "deg/g", note=f"textbook (unsprung fully direct) {ref['roll_gradient_textbook_deg_per_g']:.3f}"))
        out.append(_check(f"LLTD front, {tag}", s["lltd_front"], ref["lltd_front"], 0.01, "-", rel=False))
        lltd[arb] = (s["lltd_front"], ref["lltd_front"])
    d_sim = lltd[300.0][0] - lltd[0.0][0]
    d_ref = lltd[300.0][1] - lltd[0.0][1]
    out.append(_check("LLTD shift from the 300 N·m/deg front ARB", d_sim, d_ref, 0.05, "-",
                      note="the ARB's wheel rate through the arb package's lever ratio"))
    return out


def frequency_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    car = load_car(BASELINE)
    ref = analytic.half_car_modes(car)
    modes = analytic.linear_modes(car)["modes"]
    out = []

    def pick(pred: Callable[[list[float]], bool]) -> float:
        return next(m["Hz"] for m in modes if pred(m["shape"]))
    heave = next(m["Hz"] for m in modes if m["dominant"] == "heave")
    pitch = next(m["Hz"] for m in modes if m["dominant"] == "pitch")
    hop_f = pick(lambda v: abs(v[3]) >= abs(v[5]) and v[3] * v[4] > 0 and abs(v[3]) > 0.9)
    hop_r = pick(lambda v: abs(v[5]) > abs(v[3]) and v[5] * v[6] > 0 and abs(v[5]) > 0.9)
    out.append(_check("heave frequency", heave, ref["heave_Hz"], 0.02, "Hz", note="4-DOF half car"))
    out.append(_check("pitch frequency", pitch, ref["pitch_Hz"], 0.02, "Hz", note="4-DOF half car"))
    out.append(_check("front wheel hop", hop_f, ref["hop_front_Hz"], 0.02, "Hz", note="4-DOF half car"))
    out.append(_check("rear wheel hop", hop_r, ref["hop_rear_Hz"], 0.02, "Hz", note="4-DOF half car"))
    # the time-domain free response has the linearised heave frequency
    f_td = free_heave_frequency(car)
    out.append(_check("heave frequency, time domain (undamped free response)", f_td, heave, 0.02, "Hz",
                      note="zero crossings of the integrated response vs the linearised mode"))
    return out


def free_heave_frequency(car: Any, dt: float = 1e-3) -> float:
    from suspkin.dynamics.elements import Aero
    p = car.params.with_(damping=False, tyre_damping=False, tyre_horizontal=False, aero=Aero(0, 0, 0.5, 1.2, 0.3))
    m = Model(p)
    st = static_equilibrium(m, initial_state(m, 0.0), solve_preload=False)
    z0 = float(st.X[2])
    st.V = st.V + np.array([0.0, 0.0, 0.05])
    zs, ts = [], []
    for k in range(int(3.0 / dt)):
        st, _ = m.step(st, Inputs(), dt)
        zs.append(float(st.X[2]) - z0)
        ts.append(st.t)
    z = np.asarray(zs) - np.mean(zs)
    t = np.asarray(ts)
    # dominant frequency by FFT with zero padding (the heave mode dominates a vertical push at the CG)
    n = 1 << 16
    sp = np.abs(np.fft.rfft(z * np.hanning(len(z)), n))
    f = np.fft.rfftfreq(n, dt)
    band = (f > 1.0) & (f < 10.0)
    return float(f[band][np.argmax(sp[band])])


def energy_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.elements import Aero
    car = load_car(BASELINE)
    p = car.params.with_(damping=False, tyre_damping=False, tyre_horizontal=False, aero=Aero(0, 0, 0.5, 1.2, 0.3))
    m = Model(p)
    st0 = static_equilibrium(m, initial_state(m, 10.0), solve_preload=False)
    st0.V = st0.V + np.array([0.0, 0.0, 0.15])
    st0.w = np.array([0.3, 0.2, 0.4])
    st0.sd = np.array([0.1, -0.2, 0.15, 0.05])
    E0 = m.energy(st0)
    e_osc = E0["total"] - m.energy(static_equilibrium(m, initial_state(m, 10.0), solve_preload=False))["total"]
    res = {}
    for dt in (1e-3, 2.5e-4):
        st = st0.copy()
        dE, dP = 0.0, 0.0
        P0 = _momentum(m, st0)
        for k in range(int(3.0 / dt)):
            st, _ = m.step(st, Inputs(), dt)
            if k % 25 == 0:
                dE = max(dE, abs(m.energy(st)["total"] - E0["total"]))
        dP = float(np.linalg.norm(_momentum(m, st)[:2] - P0[:2]) / np.linalg.norm(P0[:2]))
        res[dt] = (dE / e_osc, dP)
    return [_check("energy drift / oscillation energy over 3 s, h = 1 ms", res[1e-3][0], 0.0, 0.02, "-", rel=False,
                   note="no damping, no tyre slip; heave, roll, pitch, yaw and wheel-hop motion with spinning wheels"),
            {"name": "energy drift ratio h = 0.25 ms / h = 1 ms", "sim": res[2.5e-4][0] / res[1e-3][0],
             "analytic": None, "tolerance": "< 0.5", "unit": "-", "pass": res[2.5e-4][0] / res[1e-3][0] < 0.5,
             "note": "the drift is the integrator's: it falls with the step"},
            _check("horizontal momentum drift over 3 s, h = 1 ms", res[1e-3][1], 0.0, 1e-3, "-", rel=False)]


def _momentum(m: Model, st: Any) -> np.ndarray:
    p = m.p
    e = p.maps.evaluate(st.s, st.rack)
    rho = e["W"] - p.r_cg
    vu = st.V + np.cross(st.w, rho) + e["W_s"] * st.sd[:, None]
    return st.R @ (p.M_s * st.V + (p.m_u[:, None] * vu).sum(0))


def gyro_case() -> list[dict]:
    """The spinning wheels' (and hub-motor rotors') gyroscopic roll moment in a steady turn: the tyres' overturning
    moment exceeds M a_y h by Σ h_spin r (h_spin = (J_w + G J_r) Ω)."""
    car = linear_car({"mass.wheel_inertia_kgm2": [0.15, 0.15], "powertrain.motor.rotor_inertia_kgm2": 0.00027,
                      "powertrain.layout": "hub4"})
    car0 = linear_car()
    out = []
    mom = {}
    for nm, c in (("spin", car), ("no spin", car0)):
        tr = tracks.straight(400, width_m=400, speed=15.0)
        r = simulate(c, tr, OpenLoop(c, rack=lambda tt: -3.0 * min(tt / 0.5, 1.0), v_target=15.0), t_max=4.0,
                     stop_on=())
        ch = r.channels
        T = c.info["track_front_m"]
        M = sum((ch[f"Fz_{b}"][-1] - ch[f"Fz_{a}"][-1]) / 2 * T for a, b in (("FL", "FR"), ("RL", "RR")))
        mom[nm] = (M, float(ch["yaw_rate"][-1]), float(ch["vx"][-1]), float(ch["ay"][-1]))
    p = car.params
    r_ = math.radians(mom["spin"][1])
    om = mom["spin"][2] / p.tyre.R0
    h = float(np.sum((p.J_w + p.G_r * p.J_r) * om))
    # compare per unit a_y so the two runs' slightly different a_y cancel
    extra = mom["spin"][0] / mom["spin"][3] - mom["no spin"][0] / mom["no spin"][3]
    pred = h * r_ / mom["spin"][3]
    out.append(_check("gyroscopic overturning moment of the spinning wheels and rotors", extra, pred, 0.10,
                      "N·m/g", note="Σ (J_w + G J_r) Ω r; the analytical roll models leave it out"))
    return out


def step_steer_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    car = load_car(BASELINE)
    out = []
    res = {}
    for dt in (2e-3, 1e-3, 5e-4, 2.5e-4):
        tr = tracks.straight(400, width_m=400, speed=15.0)
        # inputs sampled every step here, so the step lands at the same instant for every h
        r = simulate(car, tr, OpenLoop(car, rack=lambda t: -4.0 if t > 0.3 + 1e-9 else 0.0, v_target=15.0), t_max=2.5,
                     dt=dt, log_hz=100.0, stop_on=(), driver_hz=1.0 / dt)
        res[dt] = r.channels
    ref = res[2.5e-4]
    tt = ref["time"]
    for dt in (2e-3, 1e-3, 5e-4):
        c = res[dt]
        yr = np.interp(tt, c["time"], c["yaw_rate"])
        res[dt]["err"] = float(np.max(np.abs(yr - ref["yaw_rate"])) / np.max(np.abs(ref["yaw_rate"])))
    out.append(_check("yaw-rate error vs h = 0.25 ms, h = 1 ms (max over the response / peak)", res[1e-3]["err"], 0.0,
                      0.03, "-", rel=False, note="the largest difference, during the 0.1 s transient"))
    e2, e1, e05 = res[2e-3]["err"], res[1e-3]["err"], res[5e-4]["err"]
    out.append({"name": "timestep convergence: yaw-rate error at h = 2, 1, 0.5 ms (vs 0.25 ms)", "sim": [e2, e1, e05],
                "analytic": None, "tolerance": "decreasing", "unit": "-", "pass": e2 > e1 > e05,
                "note": "the error falls at least linearly with the step"})
    c = res[1e-3]
    t, yr = c["time"], c["yaw_rate"]
    final = float(np.mean(yr[(t > 2.0)]))
    m = t > 0.3
    t10 = float(t[m][np.argmax(np.abs(yr[m]) >= 0.1 * abs(final))])
    t90 = float(t[m][np.argmax(np.abs(yr[m]) >= 0.9 * abs(final))])
    peak = float(np.max(np.abs(yr[m])))
    out.append({"name": "step steer: yaw-rate rise time 10–90 % (rack step, 15 m/s)", "sim": t90 - t10,
                "analytic": None, "tolerance": "0.03–0.30 s", "unit": "s", "pass": 0.03 <= t90 - t10 <= 0.30,
                "note": f"steady {final:.1f} deg/s, a_y {float(np.mean(c['ay'][t > 2.0])):.2f} g"})
    out.append({"name": "step steer: yaw-rate overshoot", "sim": peak / abs(final) - 1.0, "analytic": None,
                "tolerance": "< 0.25", "unit": "-", "pass": peak / abs(final) - 1.0 < 0.25, "note": ""})
    # the steady state of the step equals a slow ramp to the same rack
    tr = tracks.straight(500, width_m=400, speed=15.0)
    rr = simulate(car, tr, OpenLoop(car, rack=lambda t: -4.0 * min(t / 6.0, 1.0), v_target=15.0), t_max=8.0,
                  stop_on=())
    out.append(_check("step-steer steady yaw rate vs slow ramp to the same rack", final,
                      float(np.mean(rr.channels["yaw_rate"][rr.channels["time"] > 7.0])), 0.02, "deg/s"))
    return out


def event_times_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    car = load_car(BASELINE)
    a = simulate(car, tracks.acceleration())
    s = simulate(car, tracks.skidpad())
    return [{"name": "FS acceleration 75 m (synthetic tyre, generic car)", "sim": a.timing.get("time_s"),
             "analytic": None, "tolerance": "3.2–4.5 s", "unit": "s", "status": a.status,
             "pass": a.status == "completed" and 3.2 <= (a.timing.get("time_s") or 0) <= 4.5,
             "note": f"realtime × {a.perf['realtime_factor']:.2f}"},
            {"name": "FS skidpad (mean of the timed right and left laps)", "sim": s.timing.get("time_s"),
             "analytic": None, "tolerance": "4.5–5.8 s", "unit": "s", "status": s.status,
             "pass": s.status == "completed" and 4.5 <= (s.timing.get("time_s") or 0) <= 5.8,
             "note": f"laps {[round(x, 3) for x in s.timing.get('laps_s', [])]}, realtime × "
                     f"{s.perf['realtime_factor']:.2f}"}]


CASES = {"understeer": understeer_case, "roll_lltd": roll_lltd_case, "frequencies": frequency_case,
         "energy": energy_case, "gyro": gyro_case, "step_steer": step_steer_case, "events": event_times_case}


def run_all(only: list[str] | None = None) -> dict[str, list[dict]]:
    return {k: f() for k, f in CASES.items() if not only or k in only}
