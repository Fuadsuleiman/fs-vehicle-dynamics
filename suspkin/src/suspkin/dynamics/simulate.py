"""Run the model on a track or rig: the time loop, timing (gates, laps, the skidpad rule), events (off track, cone
or track-limit contact, spin, wheel lift, numerical failure, a model that failed: accelerations or forces that are
not a car's, never reported as a spin; all reported, never hidden), and the logged channels.

``simulate(car, track, driver)`` returns a ``Run``: channels sampled at ``log_hz`` (``CHANNELS`` gives every name's
unit and description), the timing, the events, the run status, the summary KPIs and the wall-clock performance.
"""
from __future__ import annotations

import copy
import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.driver import DriverOptions, OpenLoop, PathDriver, SteerMap
from suspkin.dynamics.maps import MapWatch
from suspkin.dynamics.model import G, Inputs, Model, R_from_euler, Road, State, euler_from_R, initial_state, \
    static_equilibrium

Arr = NDArray[np.float64]
CORNER_NAMES = ("FL", "FR", "RL", "RR")

#: channel -> (unit, description). Per-corner channels are listed once with the corner as a suffix.
CHANNELS: dict[str, tuple[str, str]] = {
    "time": ("s", "time"), "x": ("m", "CG x (world)"), "y": ("m", "CG y (world)"), "z": ("m", "CG z (world)"),
    "yaw": ("deg", "heading ψ"), "speed": ("km/h", "speed"), "vx": ("m/s", "forward velocity (body)"),
    "vy": ("m/s", "lateral velocity (body)"), "ax": ("g", "longitudinal acceleration (body)"),
    "ay": ("g", "lateral acceleration (body, left +)"), "yaw_rate": ("deg/s", "yaw rate r"),
    "roll": ("deg", "roll φ (right side down +)"), "pitch": ("deg", "pitch θ (nose down +)"),
    "heave": ("mm", "CG height change from static"), "beta": ("deg", "body slip angle at the CG"),
    "rack": ("mm", "rack travel (+ toward +y)"), "steer": ("deg", "mean front road-wheel steer (left +)"),
    "throttle": ("-", "throttle 0…1"), "brake": ("-", "brake pedal 0…1"), "distance": ("m", "distance along the track"),
    "lateral_error": ("m", "front axle offset from the centreline (left +)"), "v_target": ("km/h", "driver target speed"),
    "understeer_angle": ("deg", "δ − L r/V (Gillespie understeer angle)"),
    "downforce": ("N", "total aero downforce"), "drag": ("N", "aero drag"),
    "lap": ("-", "timed segment index"), "path_curvature": ("1/m", "curvature of the track at the front axle"),
    "Fz": ("N", "tyre load"), "Fx": ("N", "tyre longitudinal force"), "Fy": ("N", "tyre lateral force"),
    "Mz": ("N m", "aligning moment"), "slip_angle": ("deg", "slip angle (ISO-W, relaxed)"),
    "slip_ratio": ("-", "slip ratio (relaxed)"), "camber_ground": ("deg", "camber to ground, top outboard +"),
    "damper_travel": ("mm", "damper compression from the design length"),
    "damper_velocity": ("mm/s", "damper velocity (compression +)"), "spring_force": ("N", "spring force"),
    "damper_force": ("N", "damper force"), "arb_force": ("N", "ARB force at the wheel (generalised, bump +)"),
    "bumpstop_force": ("N", "bump-stop force"), "bumpstop_contact": ("-", "1 while on the bump stop"),
    "wheel_travel": ("mm", "wheel-centre bump"), "wheel_speed": ("rad/s", "wheel spin"),
    "drive_torque": ("N m", "drive torque at the wheel"), "brake_torque": ("N m", "brake torque at the wheel"),
    "toe": ("deg", "toe (toe-in +, includes steer)"), "spin_angle": ("rad", "wheel spin angle"),
}
from suspkin.dynamics.ext import EXTRA_CHANNELS, log_hook as _ext_log, summary as _ext_summary  # noqa: E402

CHANNELS.update(EXTRA_CHANNELS)
PER_CORNER = ("Fz", "Fx", "Fy", "Mz", "slip_angle", "slip_ratio", "camber_ground", "damper_travel", "damper_velocity",
              "spring_force", "damper_force", "arb_force", "bumpstop_force", "bumpstop_contact", "wheel_travel",
              "wheel_speed", "drive_torque", "brake_torque", "toe", "spin_angle")


#: |roll| or |pitch| beyond this ends the run as a rollover (the wheel-disc contact cannot carry an upside-down car)
ROLLOVER_RAD = math.radians(60.0)
#: longest simulated time a run may ask for (s): logging costs about 5.6 kB per 100 Hz sample
T_MAX_LIMIT = 600.0
#: the status of a run stopped because the state is not a car's (``_blow_up``): the model failed, not the driver
MODEL_FAILED = "model_failed"


class Cancelled(Exception):
    """The run was cancelled."""


@dataclass
class Event:
    t: float
    kind: str
    message: str
    severity: str = "warning"

    def to_dict(self) -> dict[str, Any]:
        return {"t": round(self.t, 4), "kind": self.kind, "message": self.message, "severity": self.severity}


def map_failure_events(car: Any) -> list[Event]:
    """A warning event at t = 0 per axle whose corner map has grid points that did not solve (filled from their
    neighbours, ``car.info['map_failed_points']``): the run's kinematics there are interpolated, not solved."""
    from suspkin.dynamics.maps import failed_points_text
    out = []
    for am in (car.maps.front, car.maps.rear):
        txt = failed_points_text(am)
        if txt:
            out.append(Event(0.0, "map_failed_points", txt, "warning"))
    return out


@dataclass
class Run:
    """A finished run (see the module docstring). ``frames`` holds the replay: time, CG position, attitude
    quaternion (w, x, y, z), the four bumps (mm), rack (mm), the four spin angles."""

    name: str
    status: str
    channels: dict[str, Arr]
    units: dict[str, str]
    events: list[Event]
    timing: dict[str, Any]
    summary: dict[str, Any]
    meta: dict[str, Any] = field(default_factory=dict)
    frames: dict[str, Arr] = field(default_factory=dict)
    perf: dict[str, float] = field(default_factory=dict)


def _quat(R: Arr) -> Arr:
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s])
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s])


def _corner_forces(ev: dict[str, Any]) -> tuple[Arr, Arr]:
    """Per corner: the tyre force's magnitude and the suspension force (spring, damper, bump stop), N."""
    tyre = np.sqrt(np.asarray(ev["Fx"], float) ** 2 + np.asarray(ev["Fy"], float) ** 2
                   + np.asarray(ev["Fz"], float) ** 2)
    susp = np.abs(np.asarray(ev["F_sp"], float) + np.asarray(ev["F_dm"], float) + np.asarray(ev["F_bs"], float))
    return tyre, susp


#: a corner whose tyre or suspension force passes this multiple of its static tyre load has left a car's range: the
#: first one to do so is named when the model fails
HOT_FACTOR = 10.0
#: ... and it counts for this long (s): a corner that passed once and settled is not what failed later
HOT_WINDOW_S = 0.5


def _blow_up(st: State, acc: Arr, ev: dict[str, Any], hot: dict[str, Any], leaving: str = "") -> str:
    """'' or, when the state is not a car's any more (``dynamics.precheck`` limits: |a_x| or |a_y| over 5 g, a tyre or
    suspension force over 100 kN, body rates beyond a spinning car's), the words: what went, the corner that went
    first (``hot``: the first corner past ``HOT_FACTOR`` times its static load, within the last ``HOT_WINDOW_S``,
    else the largest force now) and the
    inputs to check. A numerical blow-up, almost always of an input (a typed hardpoint, a spring rate in the wrong
    unit), never a spin.

    ``leaving``: the words of a spin detected at this step (body slip, heading error). With a corner already hot the
    spin is the blown-up model's, not a car's, and is reported as the model failure it follows: which of the two
    limits a blowing-up model reaches first (5 g, or 25 deg of body slip) is a matter of the last digit, and the
    answer must not depend on it."""
    from suspkin.dynamics import precheck as PC
    tyre, susp = _corner_forces(ev)
    score = np.maximum(tyre, susp)
    if "fz0" not in hot:
        hot["fz0"] = np.maximum(np.asarray(ev["Fz"], float), 100.0)
    over = np.nonzero(score > HOT_FACTOR * hot["fz0"])[0]
    if "corner" in hot and float(st.t) - hot["last"] > HOT_WINDOW_S:
        for k in ("corner", "t", "part", "last"):          # it settled: not sticky for the whole run
            hot.pop(k, None)
    if len(over):
        if "corner" not in hot:
            i = int(over[np.argmax(score[over] / hot["fz0"][over])])
            hot.update(corner=CORNER_NAMES[i], t=float(st.t), part="suspension" if susp[i] >= tyre[i] else "tyre")
        hot["last"] = float(st.t)
    ax, ay = float(acc[0]) / G, float(acc[1]) / G
    r, p_ = math.degrees(float(st.w[2])), math.degrees(float(st.w[0]))
    what = ""
    if max(abs(ax), abs(ay)) > PC.ACCEL_MAX_G:
        what = f"|a_{'y' if abs(ay) >= abs(ax) else 'x'}| {max(abs(ax), abs(ay)):.1f} g (over {PC.ACCEL_MAX_G:g} g)"
    elif float(score.max()) > PC.UPRIGHT_MAX_N:
        what = f"a force of {float(score.max()) / 1e3:.0f} kN at a wheel (over {PC.UPRIGHT_MAX_N / 1e3:g} kN)"
    # body rates: a car tipping over or spinning reaches a few hundred deg/s with plausible forces (a rollover, a
    # spin, reported as such); with a corner's forces already past a car's, or beyond any car, the model failed
    elif abs(r) > PC.YAW_RATE_MAX_DEG_S and ("corner" in hot or abs(r) > PC.BODY_RATE_ABSURD_DEG_S):
        what = f"yaw rate {r:.0f} deg/s (over {PC.YAW_RATE_MAX_DEG_S:g} deg/s)"
    elif abs(p_) > PC.ROLL_RATE_MAX_DEG_S and ("corner" in hot or abs(p_) > PC.BODY_RATE_ABSURD_DEG_S):
        what = f"roll rate {p_:.0f} deg/s (over {PC.ROLL_RATE_MAX_DEG_S:g} deg/s)"
    if not what and leaving and "corner" in hot:
        what = leaving
    if not what:
        return ""
    if "corner" in hot:
        cn, part, t0 = hot["corner"], hot["part"], hot["t"]
        i = CORNER_NAMES.index(cn)
        first = f"{cn} went first: its {part} force passed {HOT_FACTOR:g} times its static load at {t0:.2f} s"
    else:
        i = int(np.argmax(score))
        cn, part = CORNER_NAMES[i], ("suspension" if susp[i] >= tyre[i] else "tyre")
        first = f"the largest force is at {cn}"
    words = "spring, damper and bump stop" if part == "suspension" else "tyre"
    return (f"the model failed at {st.t:.2f} s: {what}; {first} ({words} {score[i] / 1e3:.1f} kN now): "
            f"{PC.failure_hint(cn, 'spring' if part == 'suspension' else 'wheel')}. Not a spin: the inputs are not a "
            "car's")


def place_car(model: Model, track: Any, speed: float | None = None) -> State:
    """The car at the track's start (front axle at the start arc length, on the centreline heading), in vertical
    equilibrium at the start speed, wheels rolling freely."""
    p = model.p
    st0 = track.start
    x, y, psi, _ = track.at(float(st0.get("s", 0.0)))
    nx, ny = -math.sin(psi), math.cos(psi)
    lat = float(st0.get("lateral", 0.0))
    x, y = x + nx * lat, y + ny * lat
    v = float(st0.get("speed", 0.0) if speed is None else speed)
    st = initial_state(model, v, yaw=psi)
    # put the front axle centre at (x, y)
    off = st.R @ (np.array([p.x_axle[0], 0.0, 0.0]) - p.r_cg)
    st.X[0], st.X[1] = x - off[0], y - off[1]
    # on a road profile or elevation: start on the local road height and grade
    zr, nr = model.road.at(np.array([float(st.X[0])]), np.array([float(st.X[1])]))
    if abs(float(zr[0])) > 0 or abs(float(nr[0, 2]) - 1.0) > 0:
        g_along = -(nr[0, 0] * math.cos(psi) + nr[0, 1] * math.sin(psi)) / nr[0, 2]
        st.R = R_from_euler(0.0, -math.atan(g_along), psi)
        st.X[2] += float(zr[0])
        st.V = st.R.T @ (np.array([math.cos(psi), math.sin(psi), g_along]) * v / math.hypot(1.0, g_along))
    return static_equilibrium(model, st, solve_preload=False)


def _road_for(track: Any) -> Road:
    prof = track.road
    if track.z is None:
        return Road(prof)
    zs, ss = np.asarray(track.z, float), track.s
    dz = np.gradient(zs, ss)
    state = {"i": None}

    def f(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        # elevation at each wheel: the arc length of the car's centre plus the along-track offset of the wheel
        cx, cy = float(np.mean(x)), float(np.mean(y))
        s0, _, state["i"] = track.project(cx, cy, state["i"])
        _, _, psi, _ = track.at(s0)
        c, sn = math.cos(psi), math.sin(psi)
        si = s0 + (x - cx) * c + (y - cy) * sn
        z = np.interp(si, ss, zs)
        g = np.interp(si, ss, dz)
        gx, gy = g * c, g * sn
        if prof is not None:
            z2, gx2, gy2 = prof(x, y)
            return z + z2, gx + gx2, gy + gy2
        return z, gx, gy
    return Road(f)


class _Timer:
    """Gate crossings of the front axle's arc length (linear interpolation in time)."""

    def __init__(self, timing: dict[str, Any], length: float, closed: bool) -> None:
        self.t = timing
        self.kind = timing.get("kind", "none")
        self.gates = list(timing.get("gates_m", []))
        self.length, self.closed = length, closed
        self.cross: list[float] = []
        self.sector_cross: list[tuple[int, float]] = []
        self.prev: tuple[float, float] | None = None
        self.laps_done = 0
        self.unwrapped = 0.0

    def update(self, t: float, s: float) -> None:
        if self.prev is None:
            self.prev = (t, s)
            self.unwrapped = s
            return
        t0, s0 = self.prev
        ds = s - s0
        if self.closed:
            if ds < -0.5 * self.length:
                ds += self.length
            elif ds > 0.5 * self.length:
                ds -= self.length
        u0 = self.unwrapped
        u1 = u0 + ds
        self.unwrapped = u1
        if self.kind == "laps":
            L = self.length
            k0, k1 = math.floor(u0 / L), math.floor(u1 / L)
            if k1 > k0:
                frac = (k1 * L - u0) / (u1 - u0) if u1 != u0 else 0.0
                self.cross.append(t0 + frac * (t - t0))
            for j, sm in enumerate(self.t.get("sectors_m", [])):
                a, b = u0 - k0 * L, u1 - k0 * L
                if a < sm <= b:
                    frac = (sm - a) / (b - a) if b != a else 0.0
                    self.sector_cross.append((j, t0 + frac * (t - t0)))
        else:
            while len(self.cross) < len(self.gates) and u0 < self.gates[len(self.cross)] <= u1:
                g = self.gates[len(self.cross)]
                frac = (g - u0) / (u1 - u0) if u1 != u0 else 0.0
                self.cross.append(t0 + frac * (t - t0))
        self.prev = (t, s)

    def result(self) -> dict[str, Any]:
        out: dict[str, Any] = {"kind": self.kind, "crossings_s": [round(c, 4) for c in self.cross]}
        c = self.cross
        if self.kind == "gates" and len(c) >= 2:
            out["time_s"] = c[-1] - c[0]
            out["splits_s"] = [b - a for a, b in zip(c, c[1:])]
        elif self.kind == "skidpad":
            laps = [b - a for a, b in zip(c, c[1:])]
            out["laps_s"] = laps
            out["labels"] = self.t.get("labels", [])
            if len(laps) >= 4:
                out["right_s"], out["left_s"] = laps[1], laps[3]
                out["time_s"] = 0.5 * (laps[1] + laps[3])
        elif self.kind == "laps":
            laps = [b - a for a, b in zip(c, c[1:])]
            out["laps_s"] = laps
            if laps:
                out["time_s"] = min(laps)
            secs: list[list[float]] = []
            for i in range(len(c) - 1):
                inside = [tt for j, tt in self.sector_cross if c[i] < tt < c[i + 1]]
                pts = [c[i]] + inside + [c[i + 1]]
                secs.append([b - a for a, b in zip(pts, pts[1:])])
            out["sectors_s"] = secs
        return out

    def done(self) -> bool:
        if self.kind == "laps":
            return len(self.cross) >= int(self.t.get("laps", 1)) + 1
        if self.kind in ("gates", "skidpad"):
            return len(self.cross) >= len(self.gates)
        return False


def simulate(car: Any, track: Any, driver: Any = None, t_max: float = 120.0, dt: float = 1e-3, log_hz: float = 100.0,
             progress: Callable[[float, str], None] | None = None, cancel: Callable[[], bool] | None = None,
             stop_on: tuple[str, ...] = ("off_track", "spin", "numerical_failure"), name: str = "",
             driver_options: DriverOptions | None = None, after_finish_s: float = 1.5,
             driver_hz: float = 200.0, samplers: Any = ()) -> Run:
    """Run ``car`` on ``track`` (see the module docstring). ``driver`` None: the closed-loop path driver at the QSS
    speed profile (``driver_options.pct_of_limit`` of the GG-V envelope); else a callable ``driver(state, ev, dt) ->
    Inputs`` (``PathDriver``, ``OpenLoop``), sampled at ``driver_hz`` (inputs held between samples, as a controller
    would). ``samplers``: callables ``f(state, ev, inputs)`` called at every log sample with the state the
    evaluation ``ev`` belongs to (``dynamics.linkloads.LoadRecorder`` records the link-load inputs this way); a
    sampler with a ``channels()`` method adds its channels to the run."""
    from suspkin.dynamics.qss import ggv_for, speed_profile
    if not (0.0 < float(t_max) <= T_MAX_LIMIT):
        raise ValueError(f"t_max must be in (0, {T_MAX_LIMIT:g}] s, got {t_max}")
    p = run_params(car.params)
    samplers = list(samplers)
    if getattr(p, "thermal", None) is not None:          # tyre thermal model: logged
        from suspkin.tyre.thermal import ThermalLog
        samplers.append(ThermalLog(p.thermal))
    car_run = copy.copy(car)
    car_run.params = p
    for d_ in (driver, getattr(driver, "_pd", None)):
        if d_ is not None and getattr(d_, "p", None) is car.params:
            d_.p = p                                   # a given driver commands this run's powertrain copy
    pt_acc = getattr(p.powertrain, "accumulate", None)    # electric powertrain: energy flow, logging, KPIs
    pt_log = getattr(p.powertrain, "channels_now", None)
    pt_ch: dict[str, list[float]] = {}
    model = Model(p, _road_for(track))
    t_wall = time.perf_counter()
    profile = None
    g = None
    if driver is None:
        opts = driver_options or DriverOptions()
        if opts.v_target is None:
            if progress:
                progress(0.0, "GG-V envelope (quasi-static full model)")
            g = ggv_for(car, None)
            v0 = float(track.start.get("speed", 0.0))
            profile = speed_profile(track, g, opts.pct_of_limit, v_start=v0 if v0 > 0 else 0.0)
            if track.closed:                           # a circuit: the periodic profile (dynamics.racing_line)
                from suspkin.dynamics.racing_line import periodic_profile
                profile = periodic_profile(track, g, opts.pct_of_limit)
        driver = PathDriver(car_run, track, profile, opts)
    t_setup = time.perf_counter() - t_wall
    st = place_car(model, track)
    st.rack = 0.0
    steer = SteerMap(car.maps, p.max_rack)
    log_every = max(int(round(1.0 / (log_hz * dt))), 1)
    drv_every = max(int(round(1.0 / (driver_hz * dt))), 1)
    timer = _Timer(track.timing, track.length, track.closed)
    events: list[Event] = map_failure_events(car) + [Event(0.0, "track_warning", str(w))
                                                     for w in (getattr(track, "info", None) or {}).get("warnings", [])]
    watch = MapWatch(car.maps)
    logged: dict[str, list[Any]] = {k: [] for k in CHANNELS if k not in PER_CORNER}
    corner_log: dict[str, list[Arr]] = {k: [] for k in PER_CORNER}
    frames: dict[str, list[Any]] = {"t": [], "X": [], "q": [], "s": [], "rack": [], "spin": []}
    z_static = float(st.X[2])
    status = "time_limit"
    ev: dict[str, Any] | None = None
    t_finish: float | None = None
    flags = {"edge": False, "lift": [False] * 4, "stop": [False] * 4}
    hot: dict[str, Any] = {}                            # the first corner whose forces left a car's (_blow_up)
    idx_proj: int | None = None
    L = float(p.x_axle[0] - p.x_axle[1])
    n_steps = int(math.ceil(t_max / dt))
    t_loop = time.perf_counter()
    c_loop = time.process_time()
    for k in range(n_steps):
        if cancel is not None and k % 200 == 0 and cancel():
            status = "cancelled"
            break
        if k % drv_every == 0:
            inp = driver(st, ev, dt * drv_every)
        try:
            st_new, ev = model.step(st, inp, dt)
        except np.linalg.LinAlgError:
            events.append(Event(st.t, "numerical_failure", "singular mass matrix", "error"))
            status = "numerical_failure"
            break
        if not (np.all(np.isfinite(st_new.u)) and np.all(np.isfinite(st_new.X))) or abs(st_new.V[0]) > 200:
            events.append(Event(st.t, "numerical_failure", "the state became non-finite or unbounded: the step is too "
                                                         "large for this setup, or an input is unphysical", "error"))
            status = "numerical_failure"
            break
        if pt_acc is not None:
            pt_acc(ev, st_new, inp.drive, dt)
        st_prev, st = st, st_new
        if k % log_every:
            continue
        # ---- once per log sample: track position, timing, events, channels
        R = st.R
        front = st.X + R @ (np.array([p.x_axle[0], 0.0, 0.0]) - p.r_cg)
        s_f, lat, idx_proj = track.project(float(front[0]), float(front[1]), idx_proj)
        timer.update(st.t, s_f)
        phi, th, psi = euler_from_R(R)
        V = float(st.V[0])
        beta = math.degrees(math.atan2(float(st.V[1]), max(abs(V), 0.1)))
        ud = ev["ud"]
        acc = ud[0:3]                                   # V̇ + ω × V (see Model.accelerations)
        # events
        events += [Event(st.t, "map_extrapolation", m) for m in watch.check(st.s)]
        sp = float(np.hypot(st.V[0], st.V[1]))
        _, _, psi_t, kap_t = track.at(s_f)
        head_err = (psi - psi_t + math.pi) % (2 * math.pi) - math.pi
        follows_path = track.kind != "rig"
        spinning = sp > 3.0 and (abs(beta) > 25.0 or (follows_path and abs(math.degrees(head_err)) > 70.0))
        # before the spin: a blown-up model is not a spin, and a spin with a corner's forces already past a car's
        # is the blown-up model's
        bad = _blow_up(st, acc, ev, hot, f"body slip {beta:.0f}°, heading error {math.degrees(head_err):.0f}° with "
                                         "a corner's forces already past a car's" if spinning else "")
        if bad:
            events.append(Event(st.t, MODEL_FAILED, bad, "error"))
            status = MODEL_FAILED
            break
        if abs(phi) > ROLLOVER_RAD or abs(th) > ROLLOVER_RAD:
            events.append(Event(st.t, "rollover", f"the car rolled over: roll {math.degrees(phi):.0f}°, pitch "
                                                  f"{math.degrees(th):.0f}° at {s_f:.1f} m", "error"))
            status = "rollover"
            break
        if spinning:
            events.append(Event(st.t, "spin", f"the car spun: body slip {beta:.0f}°, heading error "
                                              f"{math.degrees(head_err):.0f}° at {s_f:.1f} m", "error"))
            if "spin" in stop_on:
                status = "spun"
                break
        hw_l = float(np.interp(s_f % track.length if track.closed else s_f, track.s, track.hw_left))
        hw_r = float(np.interp(s_f % track.length if track.closed else s_f, track.s, track.hw_right))
        Pw = ev["Pw"]
        offs = []
        for i in range(4):
            _, li, _ = track.project(float(Pw[i, 0]), float(Pw[i, 1]), idx_proj, window=20)
            offs.append(li)
        out = [(o > hw_l) or (o < -hw_r) for o in offs]
        if all(out) and follows_path:
            events.append(Event(st.t, "off_track", f"all four wheels left the track at {s_f:.1f} m "
                                                   f"(offset {lat:+.2f} m)", "error"))
            if "off_track" in stop_on:
                status = "off_track"
                break
        if any(out) and not flags["edge"] and follows_path:
            events.append(Event(st.t, "track_limit", f"wheel {', '.join(n for n, o in zip(CORNER_NAMES, out) if o)} "
                                                     f"over the track edge (cone) at {s_f:.1f} m"))
        flags["edge"] = any(out)
        for i in range(4):
            lift = ev["Fz"][i] <= 0.0
            if lift and not flags["lift"][i]:
                events.append(Event(st.t, "wheel_lift", f"{CORNER_NAMES[i]} wheel lifted", "info"))
            flags["lift"][i] = lift
            stop = ev["F_bs"][i] > 0.0
            if stop and not flags["stop"][i]:
                events.append(Event(st.t, "bump_stop", f"{CORNER_NAMES[i]} on the bump stop", "info"))
            flags["stop"][i] = stop
        steer_deg = math.degrees(steer.delta_for(st.rack))
        r = float(st.w[2])
        thr, brk = getattr(driver, "last_pedals", (0.0, 0.0))
        dl = getattr(driver, "last", {})
        logged["time"].append(st.t)
        logged["x"].append(float(st.X[0]))
        logged["y"].append(float(st.X[1]))
        logged["z"].append(float(st.X[2]))
        logged["yaw"].append(math.degrees(psi))
        logged["speed"].append(sp * 3.6)
        logged["vx"].append(V)
        logged["vy"].append(float(st.V[1]))
        logged["ax"].append(float(acc[0]) / G)
        logged["ay"].append(float(acc[1]) / G)
        logged["yaw_rate"].append(math.degrees(r))
        logged["roll"].append(math.degrees(phi))
        logged["pitch"].append(math.degrees(th))
        logged["heave"].append((float(st.X[2]) - z_static) * 1e3)
        logged["beta"].append(beta)
        logged["rack"].append(st.rack)
        logged["steer"].append(steer_deg)
        logged["throttle"].append(thr)
        logged["brake"].append(brk)
        logged["distance"].append(timer.unwrapped)
        logged["lateral_error"].append(lat)
        logged["v_target"].append(dl.get("v_target", 0.0) * 3.6)
        logged["understeer_angle"].append(steer_deg - math.degrees(L * r / V) if abs(V) > 1.0 else 0.0)
        Df, Dr, Dd = ev["aero"]
        logged["downforce"].append(Df + Dr)
        logged["drag"].append(Dd)
        logged["lap"].append(float(len(timer.cross)))
        logged["path_curvature"].append(kap_t)
        side = np.array([1.0, -1.0, 1.0, -1.0])
        e = ev["e"]
        cl = corner_log
        cl["Fz"].append(ev["Fz"].copy())
        cl["Fx"].append(np.asarray(ev["Fx"], float).copy())
        cl["Fy"].append(np.asarray(ev["Fy"], float).copy())
        cl["Mz"].append(np.asarray(ev["Mz"], float).copy())
        cl["slip_angle"].append(np.degrees(ev["alpha"]))
        cl["slip_ratio"].append(ev["kappa"].copy())
        cl["camber_ground"].append(np.degrees(-side * ev["gamma"]))
        cl["damper_travel"].append(ev["comp"] * 1e3)
        cl["damper_velocity"].append(-ev["Ls"] * st.sd * 1e3)
        cl["spring_force"].append(ev["F_sp"].copy())
        cl["damper_force"].append(ev["F_dm"].copy())
        cl["arb_force"].append(ev["Q_arb"].copy())
        cl["bumpstop_force"].append(ev["F_bs"].copy())
        cl["bumpstop_contact"].append((ev["F_bs"] > 0).astype(float))
        cl["wheel_travel"].append(st.s * 1e3)
        cl["wheel_speed"].append(st.Om.copy())
        cl["drive_torque"].append(np.asarray(inp.drive, float).copy())
        cl["brake_torque"].append(np.abs(np.asarray(ev.get("T_brake", inp.brake), float)))
        cl["toe"].append(np.degrees(e["toe"]))
        cl["spin_angle"].append(st.spin_angle.copy())
        _ext_log(logged, model, st_prev, ev, inp)         # steering torque, compliance, aero, road (dynamics.ext)
        frames["t"].append(st.t)
        frames["X"].append(st.X.copy())
        frames["q"].append(_quat(R))
        frames["s"].append(st.s * 1e3)
        frames["rack"].append(st.rack)
        frames["spin"].append(st.spin_angle.copy())
        for f_s in samplers:                             # link-load recorder, tyre temperatures
            f_s(st_prev, ev, inp)
        if pt_log is not None:
            for kk, vv in pt_log().items():
                pt_ch.setdefault(kk, []).append(vv)
        if progress is not None and len(logged["time"]) % 50 == 0:
            frac = min(st.t / t_max, 0.99)
            if timer.gates and track.timing.get("kind") in ("gates", "skidpad"):
                frac = max(frac, min(timer.unwrapped / max(timer.gates[-1], 1.0), 0.99))
            progress(frac, f"t = {st.t:.1f} s, {sp * 3.6:.0f} km/h, {s_f:.0f} m")
        if timer.done():
            if t_finish is None:
                t_finish = st.t
            if st.t - t_finish >= after_finish_s or track.kind == "accel" and st.t - t_finish >= 0.2:
                status = "completed"
                break
        if not track.closed and s_f > track.length - 1.0:
            status = "completed" if timer.done() or track.timing.get("kind") == "none" else "end_of_track"
            break
    else:
        status = "completed" if (timer.done() or track.timing.get("kind") == "none") else "time_limit"
    wall = time.perf_counter() - t_loop
    cpu = time.process_time() - c_loop
    ch = {k: np.asarray(v, float) for k, v in logged.items()}
    for k, v in corner_log.items():
        a = np.asarray(v, float).reshape(-1, 4)
        for i, nme in enumerate(CORNER_NAMES):
            ch[f"{k}_{nme}"] = a[:, i]
    units = {k: CHANNELS[k][0] for k in logged}
    for k in corner_log:
        for nme in CORNER_NAMES:
            units[f"{k}_{nme}"] = CHANNELS[k][0]
    for f_s in samplers:
        if hasattr(f_s, "channels"):
            for k, (u, v) in f_s.channels().items():
                ch[k], units[k] = np.asarray(v, float), u
    fr = {k: np.asarray(v, float) for k, v in frames.items()}
    if pt_log is not None:
        n_log = len(ch["time"])
        for kk, u in p.powertrain.channel_units().items():
            ch[kk] = np.asarray(pt_ch.get(kk, []), float)[:n_log]
            units[kk] = u
    timing = timer.result()
    sim_t = float(st.t)
    perf = {"wall_s": wall, "setup_s": t_setup, "sim_s": sim_t, "realtime_factor": sim_t / wall if wall > 0 else 0.0,
            "steps": int(round(sim_t / dt)), "dt_s": dt, "us_per_step": wall / max(sim_t / dt, 1) * 1e6,
            "cpu_s": cpu, "realtime_factor_cpu": sim_t / cpu if cpu > 0 else 0.0}
    run = Run(name or f"{car.setup.name} on {track.name}", status, ch, units, events, timing, {}, frames=fr,
              perf=perf, meta={"setup": car.setup.name, "track": track.name, "track_kind": track.kind,
                               "dt_s": dt, "log_hz": log_hz, "assumed": car.info.get("assumed", []),
                               "tyre": car.info.get("tyre", {}), "pct_of_limit": getattr(getattr(driver, "o", None),
                                                                                         "pct_of_limit", None)})
    run.summary = summarise(run, car)
    if hasattr(p.powertrain, "summarise"):
        run.summary.update(p.powertrain.summarise(run))
    if profile is not None:                            # the QSS prediction of the timed part (dynamics.racing_line)
        from suspkin.dynamics.racing_line import qss_report
        run.summary.update(qss_report(track, profile, run, g))
        from suspkin.dynamics.qss import thermal_grip_scale
        gs = thermal_grip_scale(car.params)
        if gs is not None and "qss_time_s" in run.summary:
            # the envelope the driver targets and the QSS times assume the tyres' grip at the start of the run
            run.summary["qss_tyre_grip_scale"] = gs
    return run


def run_params(params: Any) -> Any:
    """The parameters of one run: a shallow copy of the car's with its own state where a run keeps state (the
    powertrain, the tyre temperatures, the steering-rate memory of the vehicle extensions, the aero map's last
    operating point), so runs of the same car (sweeps, the rig) do not see each other."""
    p = copy.copy(params)
    p.powertrain = copy.deepcopy(params.powertrain)
    if getattr(p, "thermal", None) is not None:
        p.thermal = p.thermal.fresh()
        if hasattr(p.powertrain, "tyre_thermal"):     # traction control's feed-forward cap at the current grip
            p.powertrain.tyre_thermal = p.thermal
    if getattr(p, "ext", None) is not None:
        p.ext = copy.copy(p.ext)
        p.ext._last = (-1.0, 0.0)
    if hasattr(p.aero, "last"):
        p.aero = copy.copy(p.aero)
        p.aero.last = {}
    return p


def steady_mask(c: dict[str, Arr], log_hz: float = 100.0) -> Arr:
    """Quasi-steady cornering samples: speed above 3 m/s, |a_y| above 0.2 g, and over ±0.5 s the lateral
    acceleration, the yaw rate and the path curvature all nearly constant (|da_y/dt| < 0.5 g/s, |dr/dt| < 10 deg/s²,
    curvature within 0.005 1/m)."""
    n = len(c["time"])
    if n < 10:
        return np.zeros(n, bool)
    w = max(int(0.5 * log_hz), 1)

    def spread(x: Arr) -> Arr:
        from numpy.lib.stride_tricks import sliding_window_view
        xp = np.pad(x, (w, w), mode="edge")
        v = sliding_window_view(xp, 2 * w + 1)
        return v.max(1) - v.min(1)
    dt = 1.0 / log_hz
    day = np.abs(np.gradient(c["ay"], dt))
    dr = np.abs(np.gradient(c["yaw_rate"], dt))
    kap = c.get("path_curvature", np.zeros(n))
    m = (c["vx"] > 3.0) & (np.abs(c["ay"]) > 0.2) & (day < 0.5) & (dr < 10.0) & (spread(kap) < 0.005) & \
        (spread(c["ay"]) < 0.25)
    return m


def gradients(c: dict[str, Arr], log_hz: float = 100.0) -> dict[str, Any]:
    """Understeer gradient (deg/g), roll gradient (deg/g) and front LLTD from the quasi-steady samples only. With a
    spread of lateral acceleration (ramp steer, constant radius at rising speed) they are slopes against a_y; with one
    steady level (a skidpad lap) they are secants through the origin, the understeer angle being δ − L r/V (steer
    minus the Ackermann angle). None, with the reason, when the run has no quasi-steady cornering."""
    m = steady_mask(c, log_hz)
    if m.sum() < max(int(0.5 * log_hz), 20):
        return {"gradients_method": "not available: no quasi-steady cornering in this run (use a skidpad, constant "
                                    "radius or ramp-steer run)", "understeer_gradient_deg_per_g": None,
                "roll_gradient_deg_per_g": None, "lltd_front": None, "steady_samples": int(m.sum())}
    lin = m & (np.abs(c["ay"]) < 0.6)
    if lin.sum() > log_hz and float(np.abs(c["ay"][lin]).max() - np.abs(c["ay"][lin]).min()) > 0.25:
        m = lin                                      # a ramp through the linear range: use only that part
    ay = c["ay"][m]
    ua, roll = c["understeer_angle"][m], c["roll"][m]
    spread = float(np.abs(ay).max() - np.abs(ay).min())
    out: dict[str, Any] = {"steady_samples": int(m.sum())}
    if spread > 0.25:
        A = np.vstack((ay, np.ones(len(ay)))).T
        out["understeer_gradient_deg_per_g"] = float(np.linalg.lstsq(A, ua, rcond=None)[0][0])
        out["roll_gradient_deg_per_g"] = float(np.linalg.lstsq(A, roll, rcond=None)[0][0])
        out["gradients_method"] = (f"slope over quasi-steady samples, a_y {np.abs(ay).min():.2f} to "
                                   f"{np.abs(ay).max():.2f} g")
    else:
        out["understeer_gradient_deg_per_g"] = float(np.sum(ua * ay) / np.sum(ay * ay))
        out["roll_gradient_deg_per_g"] = float(np.sum(roll * ay) / np.sum(ay * ay))
        out["gradients_method"] = f"steady-state secant (δ − L r/V)/a_y at {np.mean(np.abs(ay)):.2f} g"
    fz = {n: c[f"Fz_{n}"][m] for n in CORNER_NAMES}
    dfz_f = (fz["FL"] - fz["FR"]) / 2
    dfz_r = (fz["RL"] - fz["RR"]) / 2
    tot = dfz_f + dfz_r
    out["lltd_front"] = float(np.sum(dfz_f * tot) / np.sum(tot ** 2)) if np.sum(tot ** 2) > 0 else None
    return out


def summarise(run: Run, car: Any) -> dict[str, Any]:
    """Run KPIs over the timed part of the run: time, max speed, peak accelerations, max roll and pitch, min tyre load;
    the understeer and roll gradients and the LLTD from quasi-steady cornering only (``gradients``)."""
    c = run.channels
    out: dict[str, Any] = {"status": run.status, "time_s": run.timing.get("time_s")}
    if len(c.get("time", [])) == 0:
        return out
    # peaks over the timed part when the event is timed (not the run-in and the run-out)
    tt = c["time"]
    cr = run.timing.get("crossings_s") or []
    w = (tt >= cr[0]) & (tt <= cr[-1]) if len(cr) >= 2 else np.ones(len(tt), bool)
    if w.sum() < 2:
        w = np.ones(len(tt), bool)
    ay, roll = c["ay"], c["roll"]
    out.update({"v_max_kmh": float(c["speed"][w].max()), "ay_peak_g": float(np.abs(ay[w]).max()),
                "ax_peak_g": float(c["ax"][w].max()), "ax_min_g": float(c["ax"][w].min()),
                "roll_max_deg": float(np.abs(roll[w]).max()), "pitch_max_deg": float(np.abs(c["pitch"][w]).max()),
                "Fz_min_N": float(min(c[f"Fz_{n}"][w].min() for n in CORNER_NAMES)),
                "bump_stop_time_s": float(sum((c[f"bumpstop_contact_{n}"][w] > 0).sum() for n in CORNER_NAMES)
                                          / run.meta.get("log_hz", 100.0) / 4.0),
                "kpi_window": "timed part" if len(cr) >= 2 else "whole run"})
    out.update(gradients(c, run.meta.get("log_hz", 100.0)))
    out.update(_ext_summary(c, w))                     # steering torque, compliance, aero (dynamics.ext)
    if run.timing.get("laps_s"):
        out["laps_s"] = run.timing["laps_s"]
    out["events"] = len(run.events)
    out["realtime_factor"] = run.perf.get("realtime_factor")
    return out
