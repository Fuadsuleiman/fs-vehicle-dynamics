"""Force elements of the full-vehicle model: damper tables, bump and droop stops, aero, powertrain, brakes.

All SI (m, N, s, rad). Damper and stop forces act along the damper (compression +); the model turns them into a
generalised force on the corner's bump coordinate through the exact dL/ds of the corner map.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]


@dataclass
class DamperTable:
    """Piecewise-linear damper: force (N, compression +) against damper velocity (m/s, compression +), separate
    bump (v > 0) and rebound (v < 0) tables, both starting at (0, 0); the last segment's slope continues beyond."""

    bump_v: Arr
    bump_f: Arr
    reb_v: Arr
    reb_f: Arr

    def __post_init__(self) -> None:
        # one table over both directions: rebound mirrored to negative velocity, end slopes for extrapolation
        self._v = np.concatenate((-self.reb_v[:0:-1], self.bump_v))
        self._f = np.concatenate((-self.reb_f[:0:-1], self.bump_f))
        self._s_hi = float((self.bump_f[-1] - self.bump_f[-2]) / (self.bump_v[-1] - self.bump_v[-2]))
        self._s_lo = float((self.reb_f[-1] - self.reb_f[-2]) / (self.reb_v[-1] - self.reb_v[-2]))

    @classmethod
    def from_tables(cls, bump: list[list[float]], rebound: list[list[float]]) -> "DamperTable":
        b, r = np.asarray(bump, float), np.asarray(rebound, float)
        return cls(b[:, 0], b[:, 1], r[:, 0], r[:, 1])

    @staticmethod
    def _lookup(v: Arr, xs: Arr, fs: Arr) -> Arr:
        f = np.interp(v, xs, fs)
        slope = (fs[-1] - fs[-2]) / (xs[-1] - xs[-2])
        return np.where(v > xs[-1], fs[-1] + slope * (v - xs[-1]), f)

    def force(self, v: Arr) -> Arr:
        """Damper force (N, compression +) at damper velocity v (m/s, compression +)."""
        v = np.asarray(v, float)
        f = np.interp(v, self._v, self._f)
        vmax, vmin = self._v[-1], self._v[0]
        if (v > vmax).any() or (v < vmin).any():
            f = np.where(v > vmax, self._f[-1] + self._s_hi * (v - vmax), f)
            f = np.where(v < vmin, self._f[0] + self._s_lo * (v - vmin), f)
        return f

    def low_speed_rate(self) -> tuple[float, float]:
        """(bump, rebound) slope of the first segment (N s/m)."""
        return float(self.bump_f[1] / self.bump_v[1]), float(self.reb_f[1] / self.reb_v[1])


@dataclass
class Stops:
    """Bump stop (elastomer: k x (1 + (x/x_p)²) beyond the gap, compression +) and droop stop (linear, extension)
    on the damper; ``bump_gap``/``droop_gap`` are damper travels from the design length (m)."""

    bump_gap: Arr
    bump_k: Arr
    prog: Arr
    droop_gap: Arr
    droop_k: Arr

    def force(self, compression: Arr) -> tuple[Arr, Arr]:
        """(bump-stop force ≥ 0, droop-stop force ≤ 0) along the damper (N, compression +) at damper compression
        from the design length (m, + in bump)."""
        xb = np.maximum(compression - self.bump_gap, 0.0)
        fb = self.bump_k * xb * (1.0 + (xb / self.prog) ** 2)
        xd = np.maximum(-compression - self.droop_gap, 0.0)
        return fb, -self.droop_k * xd

    def energy(self, compression: Arr) -> Arr:
        xb = np.maximum(compression - self.bump_gap, 0.0)
        xd = np.maximum(-compression - self.droop_gap, 0.0)
        return self.bump_k * (0.5 * xb ** 2 + xb ** 4 / (4.0 * self.prog ** 2)) + 0.5 * self.droop_k * xd ** 2


@dataclass
class Aero:
    """Downforce ½ρ ClA V² split front/rear (applied at the axle lines), drag ½ρ CdA V² at ``drag_height``;
    optional ClA scaling against front / rear ride-height change (piecewise linear)."""

    ClA: float
    CdA: float
    front_split: float
    rho: float
    drag_height: float
    rh_front: Arr | None = None
    scale_front: Arr | None = None
    rh_rear: Arr | None = None
    scale_rear: Arr | None = None

    def forces(self, vx: float, dh_front: float = 0.0, dh_rear: float = 0.0) -> tuple[float, float, float]:
        """(front downforce, rear downforce, drag) in N at forward speed vx (m/s) and ride-height changes (m)."""
        q = 0.5 * self.rho * vx * abs(vx)
        sf = float(np.interp(dh_front, self.rh_front, self.scale_front)) if self.rh_front is not None else 1.0
        sr = float(np.interp(dh_rear, self.rh_rear, self.scale_rear)) if self.rh_rear is not None else 1.0
        down = q * self.ClA
        return down * self.front_split * sf, down * (1.0 - self.front_split) * sr, q * self.CdA


@dataclass
class Powertrain:
    """Per-wheel drive torque limits (N m at the wheel). ``layout``: hub4 (four hub motors), rear_hub2 (two rear hub
    motors), rear_diff / front_diff (one motor through a differential, open or locked). Motor: peak torque, reduction,
    max power and speed per motor, efficiency; ``total_power`` (W) at the battery (the FS 80 kW rule); traction
    control holds the driven wheels' slip ratio near ``slip_target``."""

    layout: str
    T_motor: float
    ratio: float
    P_motor: float
    n_max: float
    eta: float
    total_power: float
    diff: str = "open"
    tc_enabled: bool = True
    slip_target: float = 0.10
    tc_gain: Arr = field(default_factory=lambda: np.ones(4))
    #: traction control's feed-forward: (Fz table N, peak longitudinal force table N) of the tyre, and the radius;
    #: each driven wheel's torque is capped at tc_margin × peak Fx(Fz) × R before the slip feedback trims it
    fx_peak_table: tuple[Arr, Arr] | None = None
    wheel_radius: float = 0.23
    tc_margin: float = 0.95
    split: str = "axle_load"           # axle_load: axles by load, equal left/right; load: every wheel by its load
    #: the run's tyre thermal model (``suspkin.tyre.thermal``) or None: its current grip scale multiplies the
    #: feed-forward cap (set per run by ``simulate.run_params``)
    tyre_thermal: Any = None

    @property
    def driven(self) -> Arr:
        return {"hub4": np.array([1.0, 1, 1, 1]), "rear_hub2": np.array([0.0, 0, 1, 1]),
                "rear_diff": np.array([0.0, 0, 1, 1]), "front_diff": np.array([1.0, 1, 0, 0])}[self.layout]

    @property
    def outboard(self) -> bool:
        """The motors sit on the uprights (hub motors): their torque reacts on the upright, not the body."""
        return self.layout in ("hub4", "rear_hub2") and getattr(self, "location", "hub") == "hub"

    @property
    def n_motors(self) -> int:
        return {"hub4": 4, "rear_hub2": 2, "rear_diff": 1, "front_diff": 1}[self.layout]

    def wheel_limit(self, omega: Arr) -> Arr:
        """Max drive torque per wheel (N m) at wheel speeds omega (rad/s), each motor's torque and power limit."""
        w = np.abs(omega)
        wm = w * self.ratio
        wmax = self.n_max * 2 * math.pi / 60.0
        if self.layout in ("rear_diff", "front_diff"):
            # one motor: its limits shared by the two driven wheels (diff input speed = mean of the wheels)
            d = self.driven > 0
            wm_mean = float(np.mean(wm[d]))
            tm = min(self.T_motor, self.P_motor / max(wm_mean, 1e-6)) if wm_mean < wmax else 0.0
            return self.driven * 0.5 * tm * self.ratio * self.eta
        tm = np.minimum(self.T_motor, self.P_motor / np.maximum(wm, 1e-6))
        tm = np.where(wm < wmax, tm, 0.0)
        return self.driven * tm * self.ratio * self.eta

    def torques(self, throttle: float, omega: Arr, fz: Arr, slip: Arr, dt: float) -> Arr:
        """Drive torque per wheel (N m) for throttle 0…1: the driven wheels share the demand in proportion to their
        load, each capped by its limit, the battery power limit and traction control."""
        throttle = min(max(throttle, 0.0), 1.0)
        lim = self.wheel_limit(omega)
        if throttle <= 0.0:
            self.tc_gain[:] = np.minimum(self.tc_gain + dt / 0.05, 1.0)
            return np.zeros(4)
        d = self.driven
        fzc = np.maximum(fz, 0.0)
        if self.split == "load":
            share = d * fzc
        else:
            # front/rear in proportion to the axle loads, equal left and right (no drive yaw moment)
            ax = np.array([fzc[0] + fzc[1], fzc[0] + fzc[1], fzc[2] + fzc[3], fzc[2] + fzc[3]]) * 0.5
            share = d * ax
        tot = share.sum()
        share = share / tot if tot > 0 else d / d.sum()
        if self.layout in ("rear_diff", "front_diff"):
            share = d * 0.5
        # load-proportional split, the excess of a saturated wheel passed on to the others (water-filling)
        demand = throttle * float(lim.sum())
        T = np.zeros(4)
        free = d > 0
        for _ in range(4):
            rest = demand - float(T.sum())
            if rest <= 1e-9 or not free.any():
                break
            w = share * free
            w = w / w.sum() if w.sum() > 0 else free / free.sum()
            T = np.minimum(T + rest * w, lim)
            free = free & (T < lim - 1e-9)
        if self.tc_enabled and self.fx_peak_table is not None:
            cap = self.tc_margin * np.interp(np.maximum(fz, 0.0), *self.fx_peak_table) * self.wheel_radius
            if self.tyre_thermal is not None:
                cap = cap * self.tyre_thermal.scale
            T = np.minimum(T, cap)
        if self.tc_enabled:
            over = np.maximum(slip - self.slip_target, 0.0) / 0.04
            target = np.clip(1.0 - over, 0.0, 1.0)
            # fast cut, slower recovery
            k = np.where(target < self.tc_gain, min(dt / 0.015, 1.0), min(dt / 0.06, 1.0))
            self.tc_gain += k * (target - self.tc_gain)
            T = T * self.tc_gain
        if self.layout in ("rear_diff", "front_diff"):
            T = d * float(T.sum()) * 0.5
        p = float(np.sum(T * np.abs(omega))) / self.eta
        if p > self.total_power > 0:
            T = T * (self.total_power / p)
        return T

    def coupling(self, omega: Arr, J_w: Arr, dt: float) -> Arr:
        """Locked-diff coupling torque per wheel: a stiff viscous coupling between the two driven wheels (the spool
        modelled as c (Ω_R − Ω_L) with c chosen for a 5 ms equalisation, stable at the step)."""
        if self.layout not in ("rear_diff", "front_diff") or self.diff != "locked":
            return np.zeros(4)
        i, j = (2, 3) if self.layout == "rear_diff" else (0, 1)
        c = 0.5 * float(J_w[i]) / max(0.005, 2.5 * dt)
        t = c * (omega[j] - omega[i])
        out = np.zeros(4)
        out[i], out[j] = t, -t
        return out


@dataclass
class Brakes:
    """Brake torque per wheel (N m, magnitude) for pedal 0…1: total capacity split by the front bias; outboard brakes
    react on the upright, inboard on the body (the anti-dive path)."""

    max_total: float
    bias_front: float
    outboard: bool = True

    def torques(self, pedal: float) -> Arr:
        p = min(max(pedal, 0.0), 1.0) * self.max_total
        f = 0.5 * p * self.bias_front
        r = 0.5 * p * (1.0 - self.bias_front)
        return np.array([f, f, r, r])
