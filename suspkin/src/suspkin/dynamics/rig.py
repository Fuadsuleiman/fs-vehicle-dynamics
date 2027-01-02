"""4-post rig: the car standing on four posts that move vertically (a sine sweep, a step, a single sine or an ISO 8608
road as it would pass under the wheels), with the outputs a ride engineer reads: the tyre-load variation, body heave,
pitch and roll, and their frequency responses against the input.

Spec (a track spec of kind ``rig4``, JSON-able, every key optional)::

    {kind: rig4, input: sine_sweep | step | sine | iso, pattern: heave | pitch | roll | warp | FL | FR | RL | RR,
     amplitude_mm: 3, f0_hz: 0.5, f1_hz: 25, duration_s: 30, settle_s: 1.0,      # sweep (logarithmic) and sine
     freq_hz: 2.0,                                                              # sine
     height_mm: 10, t0_s: 0.5,                                                  # step (5 ms ramp)
     iso_class: C, seed: 1, speed: 15,                                          # ISO road at a speed: the rear posts
                                                                                # see the front's road a wheelbase later
     pads: fixed | floating}                                                    # floating: no horizontal tyre force

The posts are flat (the contact normal stays vertical) and move the road under each wheel; the tyre's vertical
damping sees the relative velocity (``model.Road.rate``). The car stands still with the brakes held. Pattern signs
per corner (FL, FR, RL, RR): heave (+ + + +), pitch (+ + − −), roll (+ − + −), warp (+ − − +), or one corner alone.

Frequency responses: H1 = S_xu / S_uu (Welch, Hann, 4 s segments, 50 % overlap) of each output against the drive
signal u (mm, the pattern's unit amplitude), with the coherence; reported from f0 to f1 (sweep) or over 0.5 to 25 Hz
(ISO road). The analytical reference is the 2-DOF quarter car (``quarter_car_frf``; dynamics_validation.md case 25).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.model import G, Inputs, Model, Road, euler_from_R, initial_state, static_equilibrium

Arr = NDArray[np.float64]
NAMES = ("FL", "FR", "RL", "RR")
PATTERNS = {"heave": (1, 1, 1, 1), "pitch": (1, 1, -1, -1), "roll": (1, -1, 1, -1), "warp": (1, -1, -1, 1),
            "FL": (1, 0, 0, 0), "FR": (0, 1, 0, 0), "RL": (0, 0, 1, 0), "RR": (0, 0, 0, 1)}
INPUTS = ("sine_sweep", "step", "sine", "iso")
RIG_MAX_S = 600.0                                     # settle plus duration of one rig run (s)


class RigError(ValueError):
    """A bad rig spec (user-facing)."""


@dataclass
class RigInput:
    """Post displacements (m) and velocities (m/s) against time: ``z(t)``, ``v(t)`` each (4,)."""

    spec: dict[str, Any]
    wheelbase: float
    u_fn: Callable[[float], tuple[float, float]] | None = None
    sign: Arr = field(default_factory=lambda: np.ones(4))
    iso: tuple[Arr, Arr] | None = None

    def __post_init__(self) -> None:
        sp = self.spec
        kind = str(sp.get("input", "sine_sweep"))
        if kind not in INPUTS:
            raise RigError(f"rig input must be one of {', '.join(INPUTS)}")
        pat = str(sp.get("pattern", "heave"))
        if pat not in PATTERNS:
            raise RigError(f"rig pattern must be one of {', '.join(PATTERNS)}")
        self.kind = kind
        self.sign = np.asarray(PATTERNS[pat], float)
        self.settle = float(sp.get("settle_s", 1.0))
        A = float(sp.get("amplitude_mm", 3.0)) * 1e-3
        if kind == "sine_sweep":
            f0, f1 = float(sp.get("f0_hz", 0.5)), float(sp.get("f1_hz", 25.0))
            T = float(sp.get("duration_s", 30.0))
            if not (0 < f0 < f1) or T <= 0:
                raise RigError("rig sweep: need 0 < f0_hz < f1_hz and duration_s > 0")
            k = math.log(f1 / f0) / T
            ramp = min(1.0 / f0, 0.2 * T)

            def u(t: float) -> tuple[float, float]:
                if t <= 0.0 or t >= T:
                    return 0.0, 0.0
                ph = 2 * math.pi * f0 * (math.exp(k * t) - 1.0) / k
                w = 2 * math.pi * f0 * math.exp(k * t)
                g, dg = (t / ramp, 1.0 / ramp) if t < ramp else (1.0, 0.0)
                if t > T - ramp:
                    g, dg = (T - t) / ramp, -1.0 / ramp
                # a smooth taper (sin²) keeps the start and the end free of a velocity jump
                gs = math.sin(0.5 * math.pi * g) ** 2
                dgs = math.pi * math.sin(0.5 * math.pi * g) * math.cos(0.5 * math.pi * g) * dg
                return A * gs * math.sin(ph), A * (gs * w * math.cos(ph) + dgs * math.sin(ph))
            self.duration = T
            self.u_fn = u
        elif kind == "sine":
            f = float(sp.get("freq_hz", 2.0))
            T = float(sp.get("duration_s", 6.0))
            w = 2 * math.pi * f
            ramp = 1.0 / f

            def u(t: float) -> tuple[float, float]:
                if t <= 0.0:
                    return 0.0, 0.0
                g = min(t / ramp, 1.0)
                gs = math.sin(0.5 * math.pi * g) ** 2
                dgs = (math.pi * math.sin(0.5 * math.pi * g) * math.cos(0.5 * math.pi * g) / ramp) if t < ramp else 0.0
                return A * gs * math.sin(w * t), A * (gs * w * math.cos(w * t) + dgs * math.sin(w * t))
            self.duration = T
            self.u_fn = u
        elif kind == "step":
            h = float(sp.get("height_mm", 10.0)) * 1e-3
            t0 = float(sp.get("t0_s", 0.5))
            r = 0.005

            def u(t: float) -> tuple[float, float]:
                x = (t - t0) / r
                if x <= 0:
                    return 0.0, 0.0
                if x >= 1:
                    return h, 0.0
                return h * (3 * x * x - 2 * x ** 3), h * (6 * x - 6 * x * x) / r
            self.duration = float(sp.get("duration_s", 3.0))
            self.u_fn = u
        else:
            from suspkin.dynamics.road import ISO_MAX_LENGTH_M, iso8608_profile
            v = float(sp.get("speed", 15.0))
            if not (0 < v <= 100.0):
                raise RigError("rig ISO road: speed must be > 0 and at most 100 m/s")
            self.duration = float(sp.get("duration_s", 20.0))
            if not (0 < self.duration <= RIG_MAX_S):
                raise RigError(f"rig ISO road: duration_s must be > 0 and at most {RIG_MAX_S:g} s")
            if v * self.duration > ISO_MAX_LENGTH_M:
                raise RigError(f"rig ISO road: speed × duration_s must be at most {ISO_MAX_LENGTH_M / 1e3:g} km "
                               f"of road (got {v * self.duration / 1e3:g} km)")
            x, H = iso8608_profile(str(sp.get("iso_class", "C")), int(sp.get("seed", 1)),
                                   v * self.duration + self.wheelbase + 10.0)
            self.iso = (x, H)
            self.v = v

    def posts(self, t: float) -> tuple[Arr, Arr, float]:
        """(post heights (4,) m, post velocities (4,) m/s, drive signal u m) at rig time t (after the settle)."""
        tt = t - self.settle
        if self.kind == "iso":
            if tt <= 0:
                return np.zeros(4), np.zeros(4), 0.0
            x, H = self.iso
            ds = float(x[1] - x[0])
            xs = np.array([self.v * tt, self.v * tt, self.v * tt - self.wheelbase, self.v * tt - self.wheelbase])
            side = np.array([0, 1, 0, 1])
            z = np.array([np.interp(xs[i], x, H[side[i]]) if xs[i] > 0 else 0.0 for i in range(4)])
            dz = np.array([(np.interp(xs[i] + ds, x, H[side[i]]) - np.interp(xs[i] - ds, x, H[side[i]])) / (2 * ds)
                           * self.v if xs[i] > 0 else 0.0 for i in range(4)])
            # fade in over the first metre so the posts start at rest
            g = min(self.v * tt / 1.0, 1.0)
            dg = self.v / 1.0 if g < 1.0 else 0.0            # d(z g)/dt = ż g + z ġ during the fade-in
            return z * g, dz * g + z * dg, float(z[0] * g)
        assert self.u_fn is not None
        u, du = self.u_fn(tt)
        return self.sign * u, self.sign * du, u


class RigRoad(Road):
    """The posts as the model's road: each wheel stands on the post of its quadrant (the car stands at the origin,
    heading +x); flat posts (vertical normal) that move with ``set_time``."""

    def __init__(self, inp: RigInput, centre: tuple[float, float]) -> None:
        super().__init__(profile=self._profile, rate=self._rate)
        self.inp = inp
        self.cx, self.cy = centre
        self.z = np.zeros(4)
        self.v = np.zeros(4)
        self.u = 0.0

    def set_time(self, t: float) -> None:
        self.z, self.v, self.u = self.inp.posts(t)

    def _idx(self, x: Arr, y: Arr) -> Arr:
        return (np.asarray(x) < self.cx).astype(int) * 2 + (np.asarray(y) < self.cy).astype(int)

    def _profile(self, x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        z = self.z[self._idx(x, y)]
        zero = np.zeros_like(z)
        return z, zero, zero

    def _rate(self, x: Arr, y: Arr) -> Arr:
        return self.v[self._idx(x, y)]


def rig_track(spec: dict[str, Any]) -> Any:
    """A short pad of ground for the replay of a rig run (the posts are drawn from the run's frames)."""
    from suspkin.dynamics import tracks
    t = tracks.straight(6.0, width_m=4.0, name="4-post rig", speed=0.0, kind="rig")
    t.start = {"s": 10.0, "lateral": 0.0, "speed": 0.0}
    t.info = {"rig": "4post", "input": spec.get("input", "sine_sweep"), "pattern": spec.get("pattern", "heave")}
    return t


def frf(u: Arr, y: Arr, fs: float, seg_s: float = 4.0) -> tuple[Arr, Arr, Arr]:
    """(f, H1 complex, coherence) of output y against input u sampled at fs (Hz)."""
    from scipy.signal import coherence, csd, welch
    n = int(min(seg_s * fs, len(u)))
    f, Puu = welch(u, fs=fs, nperseg=n, noverlap=n // 2, window="hann", detrend="constant")
    _, Puy = csd(u, y, fs=fs, nperseg=n, noverlap=n // 2, window="hann", detrend="constant")
    _, C = coherence(u, y, fs=fs, nperseg=n, noverlap=n // 2, window="hann", detrend="constant")
    with np.errstate(divide="ignore", invalid="ignore"):
        H = Puy / Puu
    return f, H, C


def quarter_car_frf(f: Arr, m_s: float, m_u: float, k: float, c: float, k_t: float, c_t: float = 0.0
                    ) -> dict[str, Arr]:
    """2-DOF quarter car (sprung m_s on suspension k, c over the unsprung m_u on the tyre k_t, c_t; road input z_r):
    z_s/z_r, z_u/z_r and the tyre-load variation per road displacement ΔF_z/z_r (N/m), complex."""
    w = 2 * math.pi * np.asarray(f, float)
    ks = k + 1j * w * c
    kt = k_t + 1j * w * c_t
    A11 = -w ** 2 * m_s + ks
    A22 = -w ** 2 * m_u + ks + kt
    det = A11 * A22 - ks * ks
    zu = A11 * kt / det
    zs = ks * zu / A11
    dF = kt * (1.0 - zu)
    return {"body": zs, "wheel": zu, "tyre_load": dF}


def run_rig(car: Any, spec: dict[str, Any], progress: Callable[[float, str], None] | None = None,
            cancel: Callable[[], bool] | None = None, dt: float = 1e-3, log_hz: float = 200.0, name: str = "",
            samplers: Any = ()) -> Any:
    """Run the 4-post rig (module docstring); returns a ``simulate.Run`` (channels, frames with the post heights,
    the frequency responses in ``summary['frf']``). ``samplers``: callables ``f(state, ev, inputs)`` at every log
    sample, as ``simulate`` takes them (the link-load recorder)."""
    from suspkin.dynamics.maps import MapWatch
    from suspkin.dynamics.simulate import Event, Run, _quat, map_failure_events, run_params
    p = run_params(car.params)                     # own powertrain, tyre temperatures, logging state
    if str(spec.get("pads", "fixed")) == "floating":
        p = p.with_(tyre_horizontal=False)
    L = float(p.x_axle[0] - p.x_axle[1])
    inp_def = RigInput(dict(spec), L)
    t_end = inp_def.settle + inp_def.duration
    if not (0 < t_end <= RIG_MAX_S):
        raise RigError(f"rig run: settle plus duration must be within {RIG_MAX_S:g} s")
    m0 = Model(p)
    st = static_equilibrium(m0, initial_state(m0, 0.0), solve_preload=False)
    ev0 = m0.evaluate(st, Inputs(), horizontal=False)
    Fz0 = ev0["Fz"].copy()
    Pw = ev0["Pw"]
    road = RigRoad(inp_def, (float(Pw[:, 0].mean()), float(Pw[:, 1].mean())))
    model = Model(p, road)
    brake = Inputs(brake=np.full(4, max(p.brakes.max_total, 400.0)))
    z0 = float(st.X[2])
    R0 = st.R
    log_every = max(int(round(1.0 / (log_hz * dt))), 1)
    names = ["time", "u", "heave", "pitch", "roll"] + [f"{k}_{c}" for k in ("post", "Fz", "dFz", "wheel_travel",
                                                                            "damper_travel", "body_z", "wheel_z")
                                                       for c in NAMES]
    log: dict[str, list[float]] = {k: [] for k in names}
    frames: dict[str, list[Any]] = {"t": [], "X": [], "q": [], "s": [], "rack": [], "spin": [], "posts": []}
    events: list[Any] = map_failure_events(car)
    watch = MapWatch(car.maps)
    lift = [False] * 4
    status = "completed"
    n_steps = int(math.ceil(t_end / dt))
    t_wall = time.perf_counter()
    W0 = car.maps.evaluate(np.zeros(4), 0.0)["W"]
    for k in range(n_steps):
        if cancel is not None and k % 200 == 0 and cancel():
            status = "cancelled"
            break
        road.set_time(st.t)
        st_prev = st
        st, ev = model.step(st, brake, dt)
        if not np.all(np.isfinite(st.u)):
            events.append(Event(st.t, "numerical_failure", "the state became non-finite", "error"))
            status = "numerical_failure"
            break
        if k % log_every:
            continue
        for f_s in samplers:                              # e.g. the link-load recorder (dynamics.linkloads)
            f_s(st_prev, ev, brake)
        events += [Event(st.t, "map_extrapolation", m) for m in watch.check(st.s)]
        phi, th, _ = euler_from_R(st.R @ R0.T)
        e = ev["e"]
        Wb = e["W"]
        body = st.X[2] + ((W0 - car.params.r_cg) @ st.R.T)[:, 2] - (z0 + ((W0 - car.params.r_cg) @ R0.T)[:, 2])
        wz = (st.X + (Wb - car.params.r_cg) @ st.R.T)[:, 2] - (z0 + ((W0 - car.params.r_cg) @ R0.T)[:, 2])
        log["time"].append(st.t)
        log["u"].append(road.u * 1e3)
        log["heave"].append((float(st.X[2]) - z0) * 1e3)
        log["pitch"].append(math.degrees(th))
        log["roll"].append(math.degrees(phi))
        for i, c in enumerate(NAMES):
            log[f"post_{c}"].append(float(road.z[i]) * 1e3)
            log[f"Fz_{c}"].append(float(ev["Fz"][i]))
            log[f"dFz_{c}"].append(float(ev["Fz"][i] - Fz0[i]))
            log[f"wheel_travel_{c}"].append(float(st.s[i]) * 1e3)
            log[f"damper_travel_{c}"].append(float(ev["comp"][i]) * 1e3)
            log[f"body_z_{c}"].append(float(body[i]) * 1e3)
            log[f"wheel_z_{c}"].append(float(wz[i]) * 1e3)
            lf = ev["Fz"][i] <= 0.0
            if lf and not lift[i]:
                events.append(Event(st.t, "wheel_lift", f"{c} tyre left its post", "warning"))
            lift[i] = lf
        if k % (log_every * 2) == 0:
            frames["t"].append(st.t)
            frames["X"].append(st.X.copy())
            frames["q"].append(_quat(st.R))
            frames["s"].append(st.s * 1e3)
            frames["rack"].append(st.rack)
            frames["spin"].append(st.spin_angle.copy())
            frames["posts"].append(road.z * 1e3)
        if progress is not None and len(log["time"]) % 200 == 0:
            progress(min(st.t / t_end, 0.99), f"rig t = {st.t:.1f} of {t_end:.0f} s")
    wall = time.perf_counter() - t_wall
    ch = {k: np.asarray(v, float) for k, v in log.items()}
    units = {"time": "s", "u": "mm", "heave": "mm", "pitch": "deg", "roll": "deg"}
    for c in NAMES:
        units.update({f"post_{c}": "mm", f"Fz_{c}": "N", f"dFz_{c}": "N", f"wheel_travel_{c}": "mm",
                      f"damper_travel_{c}": "mm", f"body_z_{c}": "mm", f"wheel_z_{c}": "mm"})
    summ = rig_summary(ch, inp_def, log_hz, Fz0)
    summ["status"] = status
    sim_t = float(st.t)
    perf = {"wall_s": wall, "setup_s": 0.0, "sim_s": sim_t, "realtime_factor": sim_t / wall if wall > 0 else 0.0,
            "steps": int(round(sim_t / dt)), "dt_s": dt, "us_per_step": wall / max(sim_t / dt, 1) * 1e6}
    summ["realtime_factor"] = perf["realtime_factor"]
    fr = {k: np.asarray(v, float) for k, v in frames.items()}
    label = name or f"4-post rig, {spec.get('input', 'sine_sweep').replace('_', ' ')} ({spec.get('pattern', 'heave')})"
    return Run(label, status, ch, units, events, {"kind": "none"}, summ, frames=fr, perf=perf,
               meta={"setup": car.setup.name, "track": "4-post rig", "track_kind": "rig4", "dt_s": dt,
                     "log_hz": log_hz, "rig": dict(spec), "assumed": car.info.get("assumed", []),
                     "tyre": car.info.get("tyre", {}), "Fz_static_N": Fz0.tolist()})


def rig_summary(ch: dict[str, Arr], inp: RigInput, log_hz: float, Fz0: Arr) -> dict[str, Any]:
    """RMS and peak tyre-load variation per corner, RMS heave, pitch and roll over the excitation, and the
    frequency responses (sweep and ISO road) of heave, pitch, roll, the body at each corner and each tyre load."""
    t = ch["time"]
    on = t >= inp.settle
    out: dict[str, Any] = {"input": inp.kind}
    for c in NAMES:
        d = ch[f"dFz_{c}"][on]
        out[f"dFz_rms_{c}_N"] = float(np.sqrt(np.mean(d * d))) if len(d) else None
        out[f"dFz_max_{c}_N"] = float(np.max(np.abs(d))) if len(d) else None
        out[f"Fz_min_{c}_N"] = float(np.min(ch[f"Fz_{c}"][on])) if len(d) else None
        out[f"dFz_rel_rms_{c}"] = (out[f"dFz_rms_{c}_N"] / float(Fz0[NAMES.index(c)])) if len(d) else None
    for k in ("heave", "pitch", "roll"):
        x = ch[k][on] - (ch[k][on].mean() if len(ch[k][on]) else 0.0)
        out[f"{k}_rms"] = float(np.sqrt(np.mean(x * x))) if len(x) else None
    if inp.kind in ("sine_sweep", "iso") and on.sum() > 4 * log_hz:
        u = ch["u"][on]
        f0 = float(inp.spec.get("f0_hz", 0.5)) if inp.kind == "sine_sweep" else 0.5
        f1 = float(inp.spec.get("f1_hz", 25.0)) if inp.kind == "sine_sweep" else 25.0
        res: dict[str, Any] = {}
        f = None
        for k in (["heave", "pitch", "roll"] + [f"body_z_{c}" for c in NAMES] + [f"wheel_z_{c}" for c in NAMES]
                  + [f"dFz_{c}" for c in NAMES]):
            f, H, C = frf(u, ch[k][on], log_hz)
            m = (f >= f0) & (f <= f1)
            res[k] = {"mag": np.abs(H[m]).tolist(), "phase_deg": np.degrees(np.angle(H[m])).tolist(),
                      "coherence": C[m].tolist()}
        assert f is not None
        m = (f >= f0) & (f <= f1)
        res["f_hz"] = f[m].tolist()
        res["units"] = {"heave": "mm/mm", "pitch": "deg/mm", "roll": "deg/mm", "body_z": "mm/mm", "wheel_z": "mm/mm",
                        "dFz": "N/mm"}
        out["frf"] = res
        fh = np.asarray(res["f_hz"])
        hv = np.asarray(res["body_z_FL"]["mag"])
        if len(hv):
            lo = fh < 8.0
            out["body_resonance_FL_hz"] = float(fh[lo][np.argmax(hv[lo])]) if lo.any() else None
            wz = np.asarray(res["wheel_z_FL"]["mag"])
            hi = (fh > 8.0) & (fh < fh.max() - 0.5)
            out["wheel_hop_FL_hz"] = float(fh[hi][np.argmax(wz[hi])]) if hi.any() else None
    return out


__all__ = ["INPUTS", "PATTERNS", "RigError", "RigInput", "RigRoad", "frf", "quarter_car_frf", "rig_summary",
           "rig_track", "run_rig"]
_ = G


def sine_dwell(car: Any, freqs: Any, amplitude_mm: float = 1.0, pattern: str = "heave", pads: str = "floating",
               outputs: tuple[str, ...] = ("body_z_FL", "dFz_FL")) -> dict[str, Any]:
    """Stepped-sine frequency response on the rig: one sine run per frequency, the steady response's amplitude and
    phase against the drive signal by a least-squares fit over the last whole cycles (complex, per mm)."""
    res: dict[str, Any] = {"f_hz": [float(f) for f in freqs], **{k: [] for k in outputs}}
    for f in freqs:
        f = float(f)
        T = max(3.0, 6.0 / f) + 1.0
        run = run_rig(car, {"kind": "rig4", "input": "sine", "freq_hz": f, "amplitude_mm": amplitude_mm,
                            "duration_s": T, "settle_s": 0.5, "pattern": pattern, "pads": pads})
        c = run.channels
        t = c["time"]
        n_cyc = max(2, int(1.5 * f))
        t0 = t[-1] - n_cyc / f
        m = t >= t0
        w = 2 * math.pi * f
        A = np.column_stack((np.cos(w * t[m]), np.sin(w * t[m]), np.ones(m.sum())))
        cu = np.linalg.lstsq(A, c["u"][m], rcond=None)[0]
        U = cu[0] - 1j * cu[1]                     # y = a cos + b sin = Re(Y e^{iωt}), Y = a − i b
        for k in outputs:
            cy = np.linalg.lstsq(A, c[k][m], rcond=None)[0]
            res[k].append((cy[0] - 1j * cy[1]) / U)
    return res
