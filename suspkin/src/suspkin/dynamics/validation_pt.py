"""Verification cases of the electric powertrain and the racing line (docs/dynamics_validation.md §16-21): each
returns the simulated and the reference number with its tolerance, like ``dynamics.validation`` (which lists them).

* ``ev_accel``: full-throttle straight-line acceleration with traction control off on a stiff linear tyre (no slip,
  no load sensitivity) against an independent integration of m_eff dv/dt = F(v) − drag, F the torque-limited and then
  battery-power-limited envelope.
* ``ev_energy``: the energy balance of an acceleration and a regenerative stop: the battery's chemical energy against
  the electrical and gear losses plus the model's mechanical energy change plus every dissipation in the model
  (tyre forces and moments, aero, dampers, tyre damping, friction brakes), each from the power of its own generalised
  force.
* ``ev_tv``: torque vectoring in a steady turn: the yaw moment has the sign that cancels the yaw-rate error, and the
  understeer gradient falls with the gain as the linear bicycle model with the controller predicts.
* ``line_circle``, ``line_corner``, ``line_lap``: the racing line on a ring and on a 90° corner, and the simulated lap
  on the optimised line against the QSS prediction.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from suspkin.dynamics import tracks
from suspkin.dynamics.build import build_car
from suspkin.dynamics.driver import OpenLoop
from suspkin.dynamics.model import G, Inputs, Model
from suspkin.dynamics.setup import load_setup
from suspkin.dynamics.simulate import simulate
from suspkin.dynamics.validation import BASELINE, C_ALPHA, LINEAR_CASE, _check


class FullThrottle:
    """A driver holding full throttle (straight, rack centred) through the powertrain's torque logic, and from
    ``brake_at`` (s) the brake pedal ``pedal`` instead."""

    def __init__(self, car: Any, brake_at: float | None = None, pedal: float = 0.4) -> None:
        self.p = car.params
        self.brake_at, self.pedal = brake_at, pedal
        self.last: dict[str, float] = {}
        self.last_pedals = (1.0, 0.0)

    def __call__(self, st: Any, ev: Any, dt: float) -> Inputs:
        pt = self.p.powertrain
        pt.observe(st, ev)
        fz = ev["Fz"] if ev is not None else np.full(4, self.p.M_total * G / 4)
        slip = ev["kappa"] if ev is not None else np.zeros(4)
        if self.brake_at is not None and st.t >= self.brake_at:
            self.last_pedals = (0.0, self.pedal)
            drive, brake = pt.regen(self.p.brakes.torques(self.pedal), st.Om, dt)
            return Inputs(0.0, drive, brake)
        self.last_pedals = (1.0, 0.0)
        return Inputs(0.0, pt.torques(1.0, st.Om, fz, slip, dt), np.zeros(4))


def stiff_car(changes: dict[str, Any] | None = None, C_kappa: float = 2.0e5, Cz: float = 1.0e6) -> Any:
    """The generic car on a linear tyre stiff vertically (radius ≈ R0) with a constant slip stiffness."""
    from suspkin.tyre.linear import LinearTyre
    ch = {"tyre.rolling_resistance": 0.0, "powertrain.traction_control.enabled": False, **(changes or {})}
    s = load_setup(BASELINE).with_values(ch)
    return build_car(s, tyre=LinearTyre(C_alpha=C_ALPHA, C_kappa=C_kappa, R0=0.24, Cz=Cz))


def envelope_accel(car: Any, x_end: float = 75.3, x_start: float = 0.3, dt: float = 1e-4) -> dict[str, float]:
    """Hand integration of the straight-line run (RK4 in time): m_eff dv/dt = F(v) − ½ρ CdA v², F the wheel force of the
    peak torque envelope until the battery's terminal power reaches its limit, then the force at that power (every
    motor at the same torque, efficiencies from the motor map at the operating point, the gear and inverter
    efficiencies), the wheels turning faster than v/R by the slip κ = F / (4 C_κ) of the linear tyre; the time from
    x_start to x_end of travel."""
    p = car.params
    pt = p.powertrain
    R = float(p.tyre.R0)
    J = float(np.sum(p.J_w + p.J_r * p.G_r ** 2 + (0.0 if p.J_body is None else p.J_body)))
    m = p.M_total + J / R ** 2
    a = p.aero
    nm, G_, eg, ei = pt.nm, pt.ratio, pt.eta_g, pt.eta_inv
    P_lim = pt.total_power * 0.996
    V_term = pt.battery.ocv() - pt.battery.current(P_lim) * pt.battery.R

    def dc(Tm: float, wm: float) -> float:
        eta = float(pt.map(np.array([Tm]), np.array([wm * 60 / (2 * math.pi)]))[0])
        return nm * Tm * wm / eta / ei

    Ck = float(p.tyre.C_kappa)

    def force(v: float) -> float:
        F = 0.0
        for _ in range(4):                               # the slip: the wheel speed from the force, a fixed point
            F = force_at(v * (1.0 + F / (4.0 * Ck)))
        return F

    def force_at(v: float) -> float:
        wm = G_ * v / R
        Tm = pt.T_motor
        if wm > 1e-6:
            Tm = min(Tm, pt.P_motor * min(V_term / pt.V_rated, 1.0) / wm)
        if dc(Tm, wm) > P_lim:
            lo, hi = 0.0, Tm
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if dc(mid, wm) < P_lim else (lo, mid)
            Tm = lo
        return nm * Tm * G_ * eg / R

    vg = np.linspace(0.0, 45.0, 4501)                  # the envelope on a 0.01 m/s grid, then interpolated
    Fg = np.array([force(v) for v in vg])

    def f(v: float) -> float:
        return (float(np.interp(v, vg, Fg)) - 0.5 * a.rho * a.CdA * v * v) / m

    t, x, v = 0.0, 0.0, 0.0
    t0 = None
    while x < x_end:
        k1 = f(v)
        k2 = f(v + 0.5 * dt * k1)
        k3 = f(v + 0.5 * dt * k2)
        k4 = f(v + dt * k3)
        dv = dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        x_new = x + dt * (v + 0.5 * dv)
        if t0 is None and x_new >= x_start:
            t0 = t + (x_start - x) / max(v + 0.5 * dv, 1e-9)
        if x_new >= x_end:
            t += (x_end - x) / (v + 0.5 * dv)
            v += dv * (x_end - x) / (x_new - x)
            break
        x, v, t = x_new, v + dv, t + dt
    return {"time_s": t - (t0 or 0.0), "v_end": v, "m_eff": m}


def ev_accel_case() -> list[dict]:
    car = stiff_car()
    ref = envelope_accel(car)
    r = simulate(car, tracks.acceleration(), FullThrottle(car), t_max=8.0, stop_on=())
    t = float(r.timing["time_s"])
    c = r.channels
    v_fin = float(np.interp(r.timing["crossings_s"][-1], c["time"], c["vx"]))
    P = float(np.max(c["battery_power"]))
    return [_check("75 m time, traction control off, stiff tyre", t, ref["time_s"], 0.005, "s",
                   note="vs RK4 of m_eff dv/dt = F_envelope(v) − drag"),
            _check("speed at 75 m", v_fin, ref["v_end"], 0.005, "m/s"),
            _check("largest power at the accumulator output", P, 80.0, 0.005, "kW",
                   note="the 80 kW rule limit (held 0.4 % below)")]


def _power(model: Model, st: Any, inp: Inputs, u_mid: np.ndarray, base_Q: np.ndarray) -> dict[str, float]:
    """Power (W) of each non-conservative force class: its generalised force (full minus the force switched off)
    times the step's midpoint generalised speeds."""
    from suspkin.dynamics.elements import Aero
    p = model.p
    out = {}
    variants = {
        "tyre": dict(horizontal=False),
        "drive": dict(inp=Inputs(inp.rack, np.zeros(4), inp.brake)),
        "brake": dict(inp=Inputs(inp.rack, inp.drive, np.zeros(4))),
    }
    for k, kw in variants.items():
        i2 = kw.pop("inp", inp)
        Q = model.evaluate(st, i2, **kw)["Q"]
        out[k] = float((base_Q - Q) @ u_mid)
    for k, change in (("damper", {"damping": False}), ("tyre_damping", {"tyre_damping": False}),
                      ("aero", {"aero": Aero(0.0, 0.0, 0.5, p.aero.rho, p.aero.drag_height)})):
        m2 = Model(p.with_(**change), model.road)
        out[k] = float((base_Q - m2.evaluate(st, inp)["Q"]) @ u_mid)
    return out


def energy_balance(car: Any, t_end: float = 4.5, brake_at: float = 3.0, pedal: float = 0.35,
                   dt: float = 1e-3) -> dict[str, Any]:
    """Accelerate and brake regeneratively on the straight; integrate every power and compare (see the module
    docstring). Driver sampled every step, so the inputs are those of the step."""
    import copy

    from suspkin.dynamics.simulate import place_car
    p = copy.copy(car.params)
    p.powertrain = copy.deepcopy(car.params.powertrain)
    model = Model(p)
    tr = tracks.straight(300.0, width_m=20.0, speed=0.0, kind="rig")
    st = place_car(model, tr, 0.0)
    drv = FullThrottle(car, brake_at=brake_at, pedal=pedal)
    drv.p = p
    pt = p.powertrain
    E0 = model.energy(st)["total"]
    W = {k: 0.0 for k in ("tyre", "drive", "brake", "damper", "tyre_damping", "aero")}
    ev = None
    for _ in range(int(round(t_end / dt))):
        inp = drv(st, ev, dt)
        new, ev = model.step(st, inp, dt)
        if "held" in ev and ev["held"]:
            raise RuntimeError("a wheel stuck under the brakes: shorten the stop")
        pt.accumulate(ev, new, inp.drive, dt)
        u_mid = 0.5 * (st.u + new.u)
        for k, v in _power(model, st, inp, u_mid, ev["Q"]).items():
            W[k] += v * dt
        st = new
    pt.flush()
    E1 = model.energy(st)["total"]
    E = pt.E
    losses = E["battery_loss"] + E["inverter_loss"] + E["motor_loss"] + E["gear_loss"]
    dissip = -(W["tyre"] + W["brake"] + W["damper"] + W["tyre_damping"] + W["aero"])
    rhs = losses + (E1 - E0) + dissip
    return {"battery_chemical_J": E["chemical"], "electrical_losses_J": losses, "mechanical_change_J": E1 - E0,
            "dissipated_J": dissip, "parts_J": W, "rhs_J": rhs, "wheel_work_ev_J": E["wheel"],
            "wheel_work_model_J": W["drive"], "regen_J": E["regen_terminal"], "v_end": float(st.V[0]),
            "error": (E["chemical"] - rhs) / E["chemical"]}


def ev_energy_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    car = load_car(BASELINE)
    b = energy_balance(car)
    return [_check("energy balance: battery (chemical) = losses + mechanical change + dissipation", b["rhs_J"] / 1e3,
                   b["battery_chemical_J"] / 1e3, 0.005, "kJ",
                   note=f"losses {b['electrical_losses_J'] / 1e3:.2f} kJ, mechanical change "
                        f"{b['mechanical_change_J'] / 1e3:.2f} kJ, dissipated {b['dissipated_J'] / 1e3:.2f} kJ, "
                        f"regen at the terminals {b['regen_J'] / 1e3:.2f} kJ"),
            _check("wheel work: the powertrain's account against the model's drive-torque power",
                   b["wheel_work_ev_J"] / 1e3, b["wheel_work_model_J"] / 1e3, 1e-3, "kJ")] + \
        ev_power_point_case(car)


def ev_power_point_case(car: Any) -> list[dict]:
    """The battery terminal power the energy chain books at fixed operating points against the hand formula: drive
    P = Σ T ω / (η_g η_m η_inv), regen P = Σ T ω η_g η_m η_inv, η_m read from the motor map at the motor torque
    (T / (G η_g) driving, T η_g / G braking) and speed G ω. The chain's own closure (chemical = losses + wheel work)
    holds whatever the efficiencies; this does not (η in place of 1/η fails it)."""
    import copy
    from types import SimpleNamespace

    from suspkin.dynamics.powertrain import FLUSH_DT, RPM
    out = []
    for T, w in ((60.0, 80.0), (-45.0, 120.0)):
        pt = copy.deepcopy(car.params.powertrain)
        pt.reset()
        Tw = np.full(4, T) * pt.driven
        om = np.full(4, w)
        pt.accumulate({"om_rel": om, "Om_par": np.zeros(4)}, SimpleNamespace(Om=om, sd=np.zeros(4)), Tw, FLUSH_DT)
        G, eg, ei = pt.ratio, pt.eta_g, pt.eta_inv
        want = 0.0
        for i in np.flatnonzero(pt.driven):
            Tm = T / (G * eg) if T > 0 else T * eg / G
            em = float(pt.map(np.array([Tm]), np.array([G * w * RPM]))[0])
            want += T * w / (eg * em * ei) if T > 0 else T * w * eg * em * ei
        ref = "T ω / (η_g η_m η_inv), drive" if T > 0 else "T ω η_g η_m η_inv, regen"
        out.append(_check(f"battery terminal power at {T:+.0f} N·m per wheel and {w:.0f} rad/s against {ref}",
                          pt.P_term / 1e3, want / 1e3, 1e-9, "kW"))
    return out


def tv_car(gain: float) -> Any:
    """The understeering linear verification car (front C_α × 0.7) with four hub motors and torque vectoring."""
    from suspkin.tyre.linear import LinearTyre

    class Split(LinearTyre):
        def forces4(self, Fz, kappa, alpha, gamma, Vx):  # noqa: ANN001, ANN201, N803
            fx, fy, mz, mx, my = super().forces4(Fz, kappa, alpha, gamma, Vx)
            return fx, fy * np.array([0.7, 0.7, 1.0, 1.0]), mz, mx, my
    s = load_setup(BASELINE).with_values({**LINEAR_CASE, "powertrain.layout": "hub4",
                                          "powertrain.torque_vectoring.enabled": gain > 0,
                                          "powertrain.torque_vectoring.gain_Nm_s_per_rad": gain,
                                          "powertrain.torque_vectoring.reference_understeer_deg_per_g": 0.0,
                                          "powertrain.traction_control.enabled": False})
    return build_car(s, tyre=Split(C_alpha=C_ALPHA, C_kappa=40000.0, R0=0.24, Cz=105000.0))


def tv_steady(gain: float, rack: float = -3.0, speed: float = 15.0) -> dict[str, float]:
    car = tv_car(gain)
    tr = tracks.straight(400, width_m=400, speed=speed)
    r = simulate(car, tr, OpenLoop(car, rack=lambda tt: rack * min(tt / 0.5, 1.0), v_target=speed), t_max=5.0,
                 stop_on=())
    c = r.channels
    ay = float(np.mean(c["ay"][-50:]))
    ua = float(np.mean(c["understeer_angle"][-50:]))
    # the yaw moment of the tyres' longitudinal forces (left/right difference), from the logged forces
    T = car.info["track_front_m"], car.info["track_rear_m"]
    Mx = float(np.mean(((c["Fx_FR"] - c["Fx_FL"]) * T[0] / 2 + (c["Fx_RR"] - c["Fx_RL"]) * T[1] / 2)[-50:]))
    return {"K": ua / ay, "ay": ay, "M_cmd": float(np.mean(c["tv_yaw_moment"][-50:])), "M_tyres": Mx,
            "r": float(np.mean(c["yaw_rate"][-50:])), "r_ref": float(np.mean(c["yaw_rate_ref"][-50:])),
            "car": car, "V": float(np.mean(c["vx"][-50:]))}


def tv_prediction(car: Any, K0: float, gain: float, V: float) -> float:
    """Understeer gradient (deg/g) of the bicycle model with the yaw moment M = K_tv (r_ref − r), r_ref = V δ / L
    (reference understeer 0): the understeer angle u obeys u = K0 a_y − M (C_f + C_r)/(L C_f C_r) and
    r_ref − r = V u / L, so K = K0 / (1 + K_tv V (C_f + C_r) / (L² C_f C_r))."""
    L = float(car.params.x_axle[0] - car.params.x_axle[1])
    Cf, Cr = 2 * 0.7 * C_ALPHA, 2 * C_ALPHA
    return K0 / (1.0 + gain * V * (Cf + Cr) / (L * L * Cf * Cr))


def ev_tv_case(gains: tuple[float, ...] = (0.0, 1000.0, 3000.0)) -> list[dict]:
    from suspkin.dynamics import analytic
    res = {g: tv_steady(g) for g in gains}
    car0 = res[gains[0]]["car"]
    K0 = analytic.bicycle_understeer(car0, (2 * 0.7 * C_ALPHA, 2 * C_ALPHA))["K_deg_per_g"]
    out = []
    for g in gains:
        r = res[g]
        ref = tv_prediction(car0, K0, g, r["V"])
        out.append(_check(f"understeer gradient, torque vectoring gain {g:g} N m s/rad", r["K"], ref, 0.02, "deg/g",
                          note=f"yaw moment {r['M_tyres']:.0f} N m from the tyres (commanded {r['M_cmd']:.0f}), "
                               f"r {r['r']:.2f} vs reference {r['r_ref']:.2f} deg/s"))
    for g in gains[1:]:
        r = res[g]
        ok = r["M_tyres"] * (r["r_ref"] - r["r"]) > 0 and r["K"] < res[gains[0]]["K"]
        out.append({"name": f"gain {g:g}: yaw moment toward the reference, less understeer", "sim": r["M_tyres"],
                    "analytic": None, "tolerance": "sign of r_ref − r", "unit": "N m", "pass": bool(ok),
                    "note": f"K {res[gains[0]]['K']:.3f} -> {r['K']:.3f} deg/g"})
        out.append(_check(f"gain {g:g}: tyre yaw moment against the commanded one", r["M_tyres"], r["M_cmd"], 0.02,
                          "N m"))
    return out


# ------------------------------------------------------------------------------------------------- racing line

def line_circle_case(R: float = 15.0, width: float = 4.0) -> list[dict]:
    """A closed ring: the line is a concentric circle on the outer limit and the QSS speed is sqrt(a_y,max R)."""
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.qss import ggv_for
    from suspkin.dynamics.racing_line import car_half_width, line_track, periodic_profile
    car = load_car(BASELINE)
    th = np.linspace(0.0, 2 * math.pi, 73)[:-1]
    ring = tracks.from_points(np.column_stack((R * np.sin(th), R - R * np.cos(th))), width, closed=True,
                              name="ring")
    hw = car_half_width(car)
    t = line_track(ring, hw, 0.3)
    rad = np.hypot(t.x, t.y - R)
    r_exp = R + width / 2 - hw - 0.3
    g = ggv_for(car)
    v = periodic_profile(t, g, 1.0)
    r_mean = float(np.mean(rad))
    ay = float(np.interp(float(np.mean(v)), g.speeds, g.ay_max))
    return [_check("ring: line radius (mean)", r_mean, r_exp, 0.002, "m",
                   note="the outer limit: R + w/2 − half car width − margin"),
            {"name": "ring: line radius spread (max − min)", "sim": float(rad.max() - rad.min()), "analytic": 0.0,
             "tolerance": "< 0.02 m", "unit": "m", "pass": float(rad.max() - rad.min()) < 0.02, "note": "a circle"},
            _check("ring: QSS speed against sqrt(a_y,max(v) R_line)", float(np.mean(v)), math.sqrt(ay * r_mean), 0.01,
                   "m/s", note=f"a_y,max {ay / G:.3f} g at that speed")]


def corner_track(width: float = 8.0, R: float = 10.0, straight: float = 40.0) -> Any:
    """A 90° left corner of centreline radius R between two straights, an open course."""
    a = np.linspace(0, math.pi / 2, 25)
    pts = [(x, 0.0) for x in np.arange(0.0, straight, 5.0)]
    pts += [(straight + R * math.sin(t), R - R * math.cos(t)) for t in a]
    pts += [(straight + R, R + y) for y in np.arange(5.0, straight + 0.1, 5.0)]
    return tracks.from_points(np.asarray(pts), width, closed=False, name="90 degree corner")


def line_corner_case() -> list[dict]:
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.qss import ggv_for, speed_profile
    from suspkin.dynamics.racing_line import car_half_width, line_track, qss_time
    car = load_car(BASELINE)
    c = corner_track()
    t = line_track(c, car_half_width(car), 0.3)
    g = ggv_for(car)
    tc = qss_time(c, speed_profile(c, g, 1.0))
    tl = qss_time(t, speed_profile(t, g, 1.0))
    rc = 1.0 / float(np.max(np.abs(c.kappa)))
    rl = 1.0 / float(np.max(np.abs(t.kappa)))
    return [{"name": "90° corner, 8 m wide: QSS time optimised line vs centreline", "sim": tl, "analytic": tc,
             "error": (tl - tc) / tc, "tolerance": "< 0 (faster)", "unit": "s", "pass": tl < tc,
             "note": f"tightest radius {rl:.1f} m on the line, {rc:.1f} m on the centreline"},
            {"name": "90° corner: tightest radius of the line vs the centreline", "sim": rl, "analytic": rc,
             "tolerance": "> centreline", "unit": "m", "pass": rl > rc, "note": ""}]


def line_lap(line: str = "optimised", pct: float = 0.85) -> dict[str, Any]:
    from suspkin.dynamics.sweep import run_one
    s = load_setup(BASELINE)
    out = run_one(s.raw, str(s.base_dir), {"kind": "endurance", "laps": 2, "line": line}, {"pct_of_limit": pct})
    return out


def line_lap_case() -> list[dict]:
    out = []
    times = {}
    for line in ("centreline", "optimised"):
        r = line_lap(line)
        sm = r["summary"]
        laps = r["timing"].get("laps_s") or []
        t_sim = laps[-1] if laps else float("nan")
        times[line] = (t_sim, sm.get("qss_time_s"))
        cones = sum(1 for e in r["events"] if e["kind"] == "track_limit")
        out.append(_check(f"endurance example, {line}: flying lap simulated vs QSS prediction (85 % of the limit)",
                          t_sim, float(sm["qss_time_s"]), 0.05, "s",
                          note=f"status {r['status']}, cones {cones}, QSS at the full limit "
                               f"{sm.get('qss_time_full_limit_s', float('nan')):.2f} s, laps {laps}"))
    out.append({"name": "endurance example: optimised line faster than the centreline (simulated flying lap)",
                "sim": times["optimised"][0], "analytic": times["centreline"][0], "tolerance": "< centreline",
                "unit": "s", "pass": times["optimised"][0] < times["centreline"][0],
                "note": f"QSS {times['optimised'][1]:.2f} vs {times['centreline'][1]:.2f} s"})
    return out


CASES = {"ev_accel": ev_accel_case, "ev_energy": ev_energy_case, "ev_tv": ev_tv_case, "line_circle": line_circle_case,
         "line_corner": line_corner_case, "line_lap": line_lap_case}
