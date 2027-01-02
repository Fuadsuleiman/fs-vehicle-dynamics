"""Quasi-steady-state performance envelope (GG-V) from the full model, and the lap speed profile the driver targets.

For a forward speed V and a body-frame acceleration (a_x, a_y) the full model is solved in quasi-static equilibrium:
the body height, roll, pitch and the four bumps balance gravity, aero at V, the d'Alembert loads −m a on the sprung
and unsprung masses, the springs, ARBs and stops, the tyre vertical stiffness and the tyre horizontal forces applied
at the contact points with the wheel torques that sustain them reacted on the upright for outboard brakes and hub
motors (so the jacking and anti terms of the geometry act as in the time domain). The
horizontal forces are distributed as the car would: lateral per axle from the yaw-moment balance, each tyre's share
in proportion to its capacity; longitudinal by the drive layout (driving) or the brake bias (braking). Two passes
update the distribution with the new loads.

At that pose each tyre's capacity is the MF 5.2 pure-slip peak at its load and camber to ground (``MF52Tyre``),
combined as an ellipse; a state is feasible when every tyre is inside its ellipse and the drive torque is within the
powertrain limit. Bisection gives a_y,max(V) and a_x,max/min(V); between them the envelope is an ellipse.

The speed profile is the classic two-pass QSS: v_max(s) from a_y,max(v) = v² |κ(s)|, then forward integration with
the available a_x and backward with the available braking, each scaled by the driver's percentage of the limit.
"""
from __future__ import annotations

import math
from pathlib import Path
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.model import G, Model, initial_state, static_equilibrium

Arr = NDArray[np.float64]


@dataclass
class GGV:
    """Envelope per speed: ``speeds`` (m/s), ``ay_max``, ``ax_max`` (drive), ``ax_min`` (brake, negative), m/s²."""

    speeds: Arr
    ay_max: Arr
    ax_max: Arr
    ax_min: Arr
    info: dict[str, Any] = field(default_factory=dict)

    def at(self, v: float) -> tuple[float, float, float]:
        return (float(np.interp(v, self.speeds, self.ay_max)), float(np.interp(v, self.speeds, self.ax_max)),
                float(np.interp(v, self.speeds, self.ax_min)))

    def to_dict(self) -> dict[str, Any]:
        return {"speeds": self.speeds.tolist(), "ay_max": self.ay_max.tolist(), "ax_max": self.ax_max.tolist(),
                "ax_min": self.ax_min.tolist(), "info": self.info}


def thermal_grip_scale(params: Any) -> float | None:
    """The tyre thermal model's grip scaling at the start of a run (the tyres at ``initial_C``; the mean of the
    four), or None when the thermal model is off."""
    th = getattr(params, "thermal", None)
    if th is None:
        return None
    return float(np.mean(th.grip(np.full(4, float(th.initial_C)))))


def qss_params(params: Any) -> Any:
    """The parameters the quasi-static envelope uses: with the tyre thermal model on, the tyre's friction scaling
    LMUX, LMUY times the initial grip scale (``thermal_grip_scale``: the driver's target and the QSS report then
    describe the car on the tyres it starts with), and no thermal state; otherwise ``params`` itself."""
    s = thermal_grip_scale(params)
    if s is None:
        return params
    import copy
    p = copy.copy(params)
    p.thermal = None
    if s != 1.0 and hasattr(p.tyre, "with_scaling"):
        p.tyre = p.tyre.with_scaling(LMUX=float(p.tyre.LMUX) * s, LMUY=float(p.tyre.LMUY) * s)
    return p


class QuasiStatic:
    """Quasi-static solves of one car (warm-started)."""

    def __init__(self, car: Any) -> None:
        self.car = car
        self.p = qss_params(car.params)
        self.model = Model(self.p)
        self._x: dict[float, Arr] = {}
        self._cap_cache: dict[tuple, tuple[Arr, Arr]] = {}
        e0 = self.p.maps.evaluate(np.zeros(4), 0.0)
        self.R_wheel = float(self.p.tyre.R0)
        self.x_axle = self.p.x_axle
        M = self.p.M_total
        info = car.info
        self.x_cg = float(info["cg_total_m"][0])
        self.M = M
        self.W0 = e0["W"]

    def capacity(self, Fz: Arr, gamma: Arr, braking: bool = False) -> tuple[Arr, Arr]:
        """(Fx_max, Fy_max) per tyre (N): MF pure-slip peaks at the load and inclination. Fx_max is the peak on the
        side of the slip ratio the force has: κ >= 0 driving, κ <= 0 braking (``braking``). An MF tyre with a
        horizontal or vertical shift (SHx, SVx) has different peaks on the two sides; the braking side used to be
        taken from κ >= 0 (audit physics #6)."""
        t = self.p.tyre
        m = self.p.tyre_mirror
        a = np.linspace(0.0, 0.35, 36)
        k = np.linspace(0.0, 0.4, 41) * (-1.0 if braking else 1.0)
        fy, fx = np.zeros(4), np.zeros(4)
        for i in range(4):
            fz = max(float(Fz[i]), 0.0)
            if fz <= 0:
                continue
            g = float(m[i] * gamma[i])
            # the outer-wheel / inner-wheel sign of the lateral force does not matter for the peak: take both
            yy = t.fy0(np.full(72, fz), np.concatenate((a, -a)), np.full(72, g))["Fy0"]
            fy[i] = float(np.max(np.abs(yy)))
            xx = t.fx0(np.full(41, fz), k, np.full(41, g))[0]
            fx[i] = float(np.max(np.abs(xx)))
        return fx, fy

    def solve(self, V: float, ax: float, ay: float, passes: int = 2) -> dict[str, Any]:
        """Quasi-static pose at speed V and acceleration (ax, ay) (m/s²): loads, camber, demands and utilisation."""
        p = self.p
        st0 = initial_state(self.model, V)
        Df, Dr, Dd = p.aero.forces(V)
        rr = (p.c_rr if p.c_rr is not None else float(p.tyre.QSY1 or 0.0)) * self.M * G
        Fx_tot = self.M * ax + Dd + rr
        x_f, x_r = self.x_axle
        L = x_f - x_r
        Fy_f = self.M * ay * (self.x_cg - x_r) / L
        Fy_r = self.M * ay - Fy_f
        Fz = np.full(4, self.M * G / 4)
        cap_y = np.ones(4)
        gamma = np.zeros(4)
        x_start = self._x.get(round(V, 3))
        res: dict[str, Any] = {}
        # the car's acceleration in a steady corner or a stop is horizontal. The model takes the d'Alembert
        # acceleration in body axes, so it is turned into the rolled and pitched body with the attitude of the pass
        # before (level on the first pass). Left along the body's own axes it has a vertical part M a sin(angle)
        # that loads the tyres: 3 to 4 % too much total load at 1.9 g with 1.3 deg of roll.
        a_world = np.array([ax, ay, 0.0])
        a_body = a_world.copy()
        for _ in range(passes):
            fy = np.zeros(4)
            for (i, j), F in (((0, 1), Fy_f), ((2, 3), Fy_r)):
                w = cap_y[[i, j]] / max(cap_y[[i, j]].sum(), 1e-9)
                fy[i], fy[j] = F * w[0], F * w[1]
            fx = np.zeros(4)
            if Fx_tot >= 0:
                d = p.powertrain.driven
                if p.powertrain.layout in ("rear_diff", "front_diff"):
                    w = d / d.sum()
                else:
                    w = d * np.maximum(Fz, 0) / max(float((d * np.maximum(Fz, 0)).sum()), 1e-9)
                fx = Fx_tot * w
            else:
                b = p.brakes.bias_front
                fx = Fx_tot * np.array([b / 2, b / 2, (1 - b) / 2, (1 - b) / 2])
            # the forces are given in the ground plane along the wheel heading / lateral axes
            st = None
            for xs in ((x_start, None) if x_start is not None else (None,)):
                try:
                    st, x, ev = static_equilibrium(self.model, st0, solve_preload=False, force_override=(fx, fy),
                                                   inertial=a_body, x_start=xs, return_x=True)
                    break
                except RuntimeError:
                    continue
            if st is None:
                return {"ok": False}
            x_start = x
            ev2 = self.model.evaluate(st, self._inputs(), horizontal=False, force_override=(fx, fy), inertial=a_body)
            a_body = np.asarray(st.R, float).T @ a_world
            Fz, gamma = ev2["Fz"], ev2["gamma"]
            cap_x, cap_y = self.capacity(Fz, gamma, braking=Fx_tot < 0)
            res = {"ok": True, "Fz": Fz, "gamma": gamma, "fx": fx, "fy": fy, "cap_x": cap_x, "cap_y": cap_y,
                   "state": st, "ev": ev2}
        if res.get("ok"):
            self._x[round(V, 3)] = x_start
            u = np.sqrt((res["fx"] / np.maximum(res["cap_x"], 1e-9)) ** 2 + (res["fy"] / np.maximum(res["cap_y"], 1e-9)) ** 2)
            u = np.where(res["Fz"] > 1.0, u, np.where((np.abs(res["fx"]) + np.abs(res["fy"])) > 1.0, np.inf, 0.0))
            res["utilisation"] = u
            if Fx_tot > 0:
                # wheel speed from the effective rolling radius, force from the loaded radius (the lever the model
                # uses for the wheel torque, dist · Fx), both at the solved loads; not the unloaded R0 (audit #6)
                ev = res["ev"]
                Re = np.maximum(np.asarray(ev["Re"], float), 1e-3)
                Rl = np.maximum(np.asarray(ev["dist"], float), 1e-3)
                lim = p.powertrain.wheel_limit(V / Re) / Rl
                res["drive_limit_N"] = lim
                res["drive_ok"] = bool(np.all(res["fx"] <= lim + 1e-6)) and \
                    (Fx_tot * V / p.powertrain.eta <= p.powertrain.total_power or p.powertrain.total_power <= 0)
            else:
                res["drive_ok"] = True
        return res

    def _inputs(self) -> Any:
        from suspkin.dynamics.model import Inputs
        return Inputs()

    def feasible(self, V: float, ax: float, ay: float) -> bool:
        r = self.solve(V, ax, ay)
        return bool(r.get("ok")) and bool(np.max(r["utilisation"]) <= 1.0) and bool(r["drive_ok"])

    def _bisect(self, f: Callable[[float], bool], lo: float, hi: float, n: int = 9) -> float:
        """Largest a in [lo, hi] with f(a) true: march up in steps of 0.25 g, then bisect the bracket."""
        if not f(lo):
            return lo
        step = 0.25 * G
        a = lo
        while a + step <= hi and f(a + step):
            a += step
        lo, hi = a, min(a + step, hi)
        for _ in range(n):
            mid = 0.5 * (lo + hi)
            if f(mid):
                lo = mid
            else:
                hi = mid
        return lo

    def ggv(self, speeds: Any = (3.0, 8.0, 13.0, 18.0, 23.0, 28.0, 33.0), progress: Callable[[float, str], None] | None
            = None) -> GGV:
        sp = np.asarray(speeds, float)
        ay, axp, axn = np.zeros(len(sp)), np.zeros(len(sp)), np.zeros(len(sp))
        for i, V in enumerate(sp):
            if progress is not None:
                progress(i / len(sp), f"GG-V envelope at {V:.0f} m/s")
            ay[i] = self._bisect(lambda a: self.feasible(V, 0.0, a), 0.0, 4.0 * G)
            axp[i] = self._bisect(lambda a: self.feasible(V, a, 0.0), 0.0, 3.0 * G)
            axn[i] = -self._bisect(lambda a: self.feasible(V, -a, 0.0), 0.0, 4.0 * G)
        return GGV(sp, ay, axp, axn, {"method": "quasi-static full model, MF peak ellipse per tyre"})


GGV_VERSION = 3


def _ggv_key(car: Any) -> str | None:
    import hashlib
    import json
    s = car.setup
    try:
        h = hashlib.sha256()
        h.update(json.dumps([GGV_VERSION, s.values], sort_keys=True, default=str).encode())
        gs = thermal_grip_scale(car.params)
        if gs is not None:                                # the envelope on the initial tyre grip (qss_params)
            h.update(f"thermal grip scale {gs!r}".encode())
        for f in (s.front_file, s.rear_file, s.resolve_path(s.get("tyre.file"))):
            h.update(Path(f).read_bytes())
        for ax in ("front", "rear"):
            g = s.get(f"arb.{ax}.geometry")
            if g:
                h.update(Path(s.resolve_path(g)).read_bytes())
        return h.hexdigest()[:24]
    except (OSError, TypeError):
        return None


def ggv_for(car: Any, progress: Callable[[float, str], None] | None = None, use_cache: bool = True) -> GGV:
    """The car's GG-V envelope, memoised on the car object and cached on disk by the setup's content."""
    import pickle
    from suspkin.dynamics.maps import cache_dir
    g = getattr(car, "_ggv", None)
    if g is not None:
        return g
    key = _ggv_key(car) if use_cache and not getattr(car, "custom_tyre", False) else None
    f = cache_dir() / f"ggv_{key}.pkl" if key else None
    if f is not None and f.is_file():
        try:
            with f.open("rb") as fh:
                g = pickle.load(fh)
        except Exception:  # noqa: BLE001 - rebuild a broken cache entry
            g = None
    if g is None:
        g = QuasiStatic(car).ggv(progress=progress)
        if f is not None:
            with f.open("wb") as fh:
                pickle.dump(g, fh)
    car._ggv = g
    return g


def speed_profile(track: Any, ggv: GGV, pct: float = 0.9, v_start: float = 0.0, v_cap: float = 40.0,
                  exponent: float = 2.0) -> Arr:
    """Target speed (m/s) at every track sample: lateral limit, then forward (drive) and backward (brake) passes,
    with the envelope scaled by ``pct`` (0…1, the driver's share of the limit)."""
    s, kap = track.s, np.abs(track.kappa)
    n = len(s)
    v = np.full(n, v_cap)
    for _ in range(4):                                   # v² κ = a_y,max(v): fixed point from above
        ay = np.array([ggv.at(x)[0] for x in v]) * pct
        v = np.minimum(np.sqrt(ay / np.maximum(kap, 1e-6)), v_cap)

    def avail(vv: float, k: float, which: int) -> float:
        aym, axp, axn = ggv.at(vv)
        aym *= pct
        ay = vv * vv * k
        r = max(0.0, 1.0 - min(ay / max(aym, 1e-6), 1.0) ** exponent) ** (1.0 / exponent)
        return (axp if which > 0 else -axn) * pct * r

    f = v.copy()
    f[0] = min(f[0], v_start) if v_start >= 0 else f[0]
    for i in range(1, n):
        ds = s[i] - s[i - 1]
        f[i] = min(f[i], math.sqrt(f[i - 1] ** 2 + 2.0 * avail(f[i - 1], kap[i - 1], 1) * ds))
    b = f.copy()
    for i in range(n - 2, -1, -1):
        ds = s[i + 1] - s[i]
        b[i] = min(b[i], math.sqrt(b[i + 1] ** 2 + 2.0 * avail(b[i + 1], kap[i + 1], -1) * ds))
    return b
