"""Closed-loop driver: pure-pursuit path following with an integral on the lateral error, and a speed controller
(feed-forward from the target profile plus PI on the speed error) that turns an acceleration demand into throttle
or brake through the car's powertrain and brake limits. Open-loop inputs (rigs) use ``OpenLoop``."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.model import G, Inputs, State

Arr = NDArray[np.float64]


@dataclass
class DriverOptions:
    """Tuning of the closed-loop driver (all assumed defaults; editable)."""

    pct_of_limit: float = 0.85          # share of the GG-V envelope the speed target uses
    preview_start_s: float = 0.05       # the previewed curvature is averaged from here …
    preview_s: float = 0.35             # … to here ahead (s of travel)
    k_heading: float = 1.0              # rad of steer per rad of course error at the front axle
    k_lateral: float = 1.5              # Stanley gain (1/s): atan(k e / V)
    k_lat_i: float = 0.05               # rad of steer per (m s) of lateral error
    integral_bleed_s: float = 2.0       # the lateral integral decays with this time constant
    integral_limit: float = 1.0         # m s
    k_speed_p: float = 2.0              # 1/s: m/s² of demand per m/s of speed error
    k_speed_i: float = 0.5
    speed_preview_s: float = 0.25
    launch_throttle: float = 1.0
    throttle_ramp_s: float = 0.15       # shortest time from zero to full torque demand
    wide_line_m: float = 0.15           # lateral error toward the outside of the turn at which the driver lifts
    wide_line_gain: float = 0.25        # share of target speed taken off per m beyond it (recovers at 20 %/s)
    v_target: float | None = None       # constant target speed (rigs); None: the QSS profile


def understeer_estimate(car: Any) -> float:
    """Linear understeer gradient (rad per m/s²) of the car for the steer feed-forward: the bicycle model
    K = m_f/C_f − m_r/C_r with the axle masses from the static loads and the tyre's cornering stiffness at each
    static corner load (Gillespie eq. 6-15)."""
    from suspkin.dynamics.model import Model
    p = car.params
    try:
        ev = Model(p).evaluate(car.static, Inputs(), horizontal=False)
        Fz = ev["Fz"]
        ky = []
        for fz in Fz:
            y = p.tyre.fy0(np.array([fz]), np.array([0.0]), np.array([0.0]))
            if "Ky" in y:
                ky.append(abs(float(np.asarray(y["Ky"]).ravel()[0])))
            else:
                h = 1e-4
                ky.append(abs(float(np.asarray(p.tyre.fy0(np.array([fz]), np.array([h]), np.array([0.0]))["Fy0"]).ravel()[0])) / h)
        Cf, Cr = ky[0] + ky[1], ky[2] + ky[3]
        mf, mr = (Fz[0] + Fz[1]) / G, (Fz[2] + Fz[3]) / G
        return float(mf / Cf - mr / Cr)
    except Exception:  # noqa: BLE001 - the feedback alone still drives the car
        return 0.0


class SteerMap:
    """Rack travel ↔ mean front road-wheel steer at the design bump, from the corner maps (monotonic table)."""

    def __init__(self, maps: Any, max_rack: float) -> None:
        r = np.linspace(-max_rack, max_rack, 81)
        d = np.array([maps.mean_steer(float(x)) for x in r])
        if d[-1] < d[0]:
            r, d = r[::-1], d[::-1]
        self.r, self.d = r, d

    def rack_for(self, delta: float) -> float:
        return float(np.interp(delta, self.d, self.r))

    def delta_for(self, rack: float) -> float:
        order = np.argsort(self.r)
        return float(np.interp(rack, self.r[order], self.d[order]))


class PathDriver:
    """Follows ``track`` at the ``profile`` speeds (m/s per track sample, or a constant ``opts.v_target``)."""

    def __init__(self, car: Any, track: Any, profile: Arr | None, opts: DriverOptions | None = None) -> None:
        self.car, self.track, self.profile = car, track, profile
        self.o = opts or DriverOptions()
        p = car.params
        self.p = p
        self.steer = SteerMap(car.maps, p.max_rack)
        self.L = float(p.x_axle[0] - p.x_axle[1])
        self.R = float(p.tyre.R0)
        self.ie = 0.0
        self.iv = 0.0
        self.k_sign = 0
        self.K_us = understeer_estimate(car)
        st0 = float(track.start.get("s", 0.0)) if hasattr(track, "start") else 0.0
        self.idx: int | None = int(np.searchsorted(track.s, st0)) if hasattr(track, "s") else None
        self.last: dict[str, float] = {}

    def target_speed(self, s: float) -> float:
        if self.o.v_target is not None:
            return float(self.o.v_target)
        assert self.profile is not None
        tr = self.track
        if tr.closed:
            s = s % tr.length
        return float(np.interp(s, tr.s, self.profile))

    _dt = 1e-3

    def __call__(self, st: State, ev: dict[str, Any] | None, dt: float) -> Inputs:
        self._dt = dt
        p, tr, o = self.p, self.track, self.o
        R = st.R
        front_b = np.array([p.x_axle[0], 0.0, 0.0]) - p.r_cg
        front = st.X + R @ front_b
        V = float(st.V[0])
        s_f, lat, self.idx = tr.project(float(front[0]), float(front[1]), self.idx)
        _, _, psi_path, _ = tr.at(s_f)
        # course of the front axle (its velocity direction), so the body's slip angle is not read as an error
        vf = R @ (st.V + np.cross(st.w, front_b))
        chi = math.atan2(float(vf[1]), float(vf[0])) if abs(V) > 0.5 else math.atan2(R[1, 0], R[0, 0])
        e_psi = (chi - psi_path + math.pi) % (2 * math.pi) - math.pi
        # previewed curvature: the mean over the next o.preview_s seconds of path
        Vp = max(abs(V), 2.0)
        ss = s_f + Vp * np.linspace(o.preview_start_s, o.preview_s, 8)
        kap_p = float(np.mean([tr.at(x)[3] for x in ss]))
        # steady-state feed-forward: kinematic steer plus the car's understeer at the previewed lateral acceleration
        delta_ff = self.L * kap_p + self.K_us * V * V * kap_p
        # integral on the lateral error: reset when the previewed curvature changes sign, bled, clamped, and held
        # while the rack is at its stop (anti-windup)
        sgn = 0 if abs(kap_p) < 0.01 else (1 if kap_p > 0 else -1)
        if sgn != 0 and sgn != self.k_sign:
            self.ie = 0.0
            self.k_sign = sgn
        rack_sat = abs(st.rack) >= 0.98 * p.max_rack
        if not rack_sat:
            self.ie += lat * dt
        self.ie *= math.exp(-dt / o.integral_bleed_s)
        self.ie = min(max(self.ie, -o.integral_limit), o.integral_limit)
        delta = delta_ff - o.k_heading * e_psi - math.atan2(o.k_lateral * lat, Vp) - o.k_lat_i * self.ie
        rack = self.steer.rack_for(delta)
        # speed; running wide (understeer at the limit) lowers the target, as a driver lifts
        _, _, _, kap = tr.at(s_f)
        wide = -lat * math.copysign(1.0, kap) if abs(kap) > 1e-3 else 0.0
        slow = 1.0 - o.wide_line_gain * max(wide - o.wide_line_m, 0.0)
        self.wide_factor = min(max(slow, 0.6), self.__dict__.get("wide_factor", 1.0) + 0.2 * dt)
        f = self.wide_factor
        vt = f * self.target_speed(s_f + o.speed_preview_s * max(V, 0.0))
        vt_now = f * self.target_speed(s_f)
        vt_ahead = f * self.target_speed(s_f + max(V, 1.0) * 0.5)
        a_ff = (vt_ahead ** 2 - vt_now ** 2) / (2.0 * max(V, 1.0) * 0.5)
        err = vt - V
        self.iv += err * dt
        self.iv = min(max(self.iv, -3.0), 3.0)
        a_cmd = a_ff + o.k_speed_p * err + o.k_speed_i * self.iv
        inp = self.longitudinal(st, ev, a_cmd)
        inp.rack = rack
        self.last = {"s": s_f, "lat": lat, "v_target": vt, "a_cmd": a_cmd, "delta_cmd": delta}
        return inp

    def longitudinal(self, st: State, ev: dict[str, Any] | None, a_cmd: float) -> Inputs:
        p = self.p
        V = float(st.V[0])
        M = p.M_total
        Df, Dr, Dd = p.aero.forces(V)
        F_rr = 0.012 * M * G
        F = M * a_cmd + Dd + F_rr
        fz = ev["Fz"] if ev is not None else np.full(4, M * G / 4)
        om = st.Om
        slip = ev["kappa"] if ev is not None else np.zeros(4)
        pt = p.powertrain
        if hasattr(pt, "observe"):                        # electric powertrain: torque vectoring needs the state
            pt.observe(st, ev)
        if F > 0:
            lim = float(p.powertrain.wheel_limit(om).sum()) / self.R
            thr = 1.0 if lim <= 0 else min(F / lim, 1.0)
            if V < 1.0:
                thr = max(thr, self.o.launch_throttle if a_cmd > 0.5 else thr)
            # the torque demand rises at a limited rate (a full step excites pitch and the traction-control cycle)
            thr = min(thr, getattr(self, "thr_prev", 0.0) + self._dt / max(self.o.throttle_ramp_s, 1e-6))
            self.thr_prev = thr
            drive = p.powertrain.torques(thr, om, fz, slip, self._dt)
            self.last_pedals = (thr, 0.0)
            return Inputs(0.0, drive, np.zeros(4))
        pedal = min(-F * self.R / max(p.brakes.max_total, 1.0), 1.0)
        self.thr_prev = 0.0
        p.powertrain.torques(0.0, om, fz, slip, self._dt)
        self.last_pedals = (0.0, pedal)
        drive, brake = np.zeros(4), p.brakes.torques(pedal)
        if hasattr(pt, "regen"):                          # electric powertrain: the motors brake first
            drive, brake = pt.regen(brake, om, self._dt)
        return Inputs(0.0, drive, brake)


@dataclass
class OpenLoop:
    """Prescribed inputs: rack(t) (mm) and a speed hold (PI on speed through the powertrain) or a throttle(t)."""

    car: Any
    rack: Callable[[float], float] = lambda t: 0.0
    v_target: float | None = 15.0
    k_p: float = 2.0
    k_i: float = 0.5
    iv: float = 0.0
    last: dict[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self._pd = PathDriver.__new__(PathDriver)
        self._pd.p = self.car.params
        self._pd.R = float(self.car.params.tyre.R0)
        self._pd.o = DriverOptions()

    def __call__(self, st: State, ev: dict[str, Any] | None, dt: float) -> Inputs:
        self._pd._dt = dt
        r = float(self.rack(st.t))
        if self.v_target is None:
            inp = Inputs()
            self._pd.last_pedals = (0.0, 0.0)
        else:
            err = self.v_target - float(st.V[0])
            self.iv = min(max(self.iv + err * dt, -5.0), 5.0)
            inp = self._pd.longitudinal(st, ev, self.k_p * err + self.k_i * self.iv)
        inp.rack = r
        self.last = {"v_target": self.v_target or 0.0, "delta_cmd": 0.0}
        return inp

    @property
    def last_pedals(self) -> tuple[float, float]:
        return getattr(self._pd, "last_pedals", (0.0, 0.0))
