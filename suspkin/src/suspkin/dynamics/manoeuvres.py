"""Handling manoeuvres with their numbers (docs/manoeuvres.md): what a test driver runs to describe a car, on the
simulation's own model.

==================  =====================================================================================
kind                what is driven, and what is measured
==================  =====================================================================================
``freq_steer``      Steering frequency response (after ISO 7401's frequency methods). Constant speed, the
                    rack swept as a sine from ``f0_Hz`` to ``f1_Hz``. The transfer functions from the mean
                    front road-wheel angle to yaw rate, lateral acceleration, body slip angle and roll:
                    gain and phase over frequency, the steady gain, the yaw bandwidth (gain down 3 dB),
                    the peak ratio and its frequency, the phase lags at 1 Hz.
``brake_in_turn``   Braking in a turn (after ISO 7975). The driver holds a circle of ``radius_m`` at
                    ``ay_g``; at ``t0`` the rack is held where it is and the brake pedal is set for
                    ``decel_g`` and held. Yaw rate and lateral acceleration against their reference (the
                    values the first circle would need at the falling speed), the peak body slip, how far
                    the car leaves the circle.
``lift_off``        Lifting off in a turn (after ISO 9816). The same, with the throttle released at ``t0``
                    and no brake: the car slows on drag and rolling resistance alone.
``lane_change``     Double lane change through the cone lanes of ISO 3888-2 (the obstacle avoidance
                    course), sized from the car's width, at a held speed. Peak lateral acceleration, yaw
                    rate, body slip and steer, the cones touched and the smallest room to a lane edge.
``slalom``          A line of cones ``spacing_m`` apart, passed left and right at a held speed. Peak
                    values, the steering frequency, how far the yaw rate lags the steering, the room to
                    each cone.
==================  =====================================================================================

What is standard and what is not. The courses, the inputs and the measured ratios follow the standards named; the
numbers they ask for at fixed test conditions (a 100 m circle at 5 m/s², a road car's speeds) are not Formula
Student's, so the radius, the speeds and the deceleration are fields with FS-sized defaults. The standards steer
with the steering wheel; the simulation's input is the rack, and gains are per degree of mean front road-wheel
angle. Lift-off is a released throttle with no drive torque: a coast regeneration map is not modelled. The lane
change holds its speed instead of coasting through the course as ISO 3888-2 has a road car do.

Each manoeuvre returns ``{kind, label, kpis: [{id, label, value, unit, digits, note?}], notes: [...]}`` and, for
the frequency response, ``frf`` (the curves); ``sweep.run_one`` stores it as ``run.summary['manoeuvre']``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from suspkin.dynamics.model import G, Inputs

Arr = Any

#: kind -> label
KINDS: dict[str, str] = {
    "freq_steer": "Steering frequency response",
    "brake_in_turn": "Brake in a turn",
    "lift_off": "Lift off in a turn",
    "lane_change": "Double lane change",
    "slalom": "Slalom",
}

#: kind -> [(key, label, unit, default, lower, upper)]: the fields of each manoeuvre
FIELDS: dict[str, list[tuple[str, str, str, float, float, float]]] = {
    "freq_steer": [("speed", "Speed", "m/s", 15.0, 3.0, 45.0), ("rack_mm", "Rack amplitude", "mm", 1.5, 0.1, 15.0),
                   ("f0_Hz", "From", "Hz", 0.25, 0.05, 2.0), ("f1_Hz", "To", "Hz", 6.0, 0.5, 10.0),
                   ("duration_s", "Sweep time", "s", 30.0, 8.0, 90.0)],
    "brake_in_turn": [("radius_m", "Radius", "m", 30.0, 5.0, 200.0), ("ay_g", "Lateral acceleration", "g", 1.0, 0.2, 2.5),
                      ("decel_g", "Deceleration", "g", 0.6, 0.1, 2.0), ("settle_s", "Circle before braking", "s", 4.0, 2.0, 20.0)],
    "lift_off": [("radius_m", "Radius", "m", 30.0, 5.0, 200.0), ("ay_g", "Lateral acceleration", "g", 1.0, 0.2, 2.5),
                 ("settle_s", "Circle before lifting", "s", 4.0, 2.0, 20.0)],
    "lane_change": [("speed", "Speed", "m/s", 15.0, 3.0, 40.0)],
    "slalom": [("speed", "Speed", "m/s", 11.0, 3.0, 40.0), ("spacing_m", "Cone spacing", "m", 9.0, 5.0, 30.0),
               ("cones", "Cones", "", 8.0, 3.0, 20.0), ("room_m", "Room to a cone", "m", 0.35, 0.05, 2.0)],
}
#: kind -> one sentence for the app's track panel
ABOUT: dict[str, str] = {
    "freq_steer": "Constant speed, the rack swept as a sine from the first frequency to the last. Gives the gain "
                  "and phase of yaw rate, lateral acceleration, body slip and roll against frequency.",
    "brake_in_turn": "The driver holds the circle; then the rack is held and the brake set for the deceleration. "
                     "Shows whether the car turns in or runs wide under braking.",
    "lift_off": "The driver holds the circle; then the rack is held and the throttle released. Shows how the car "
                "answers to lifting in a corner.",
    "lane_change": "The cone lanes of ISO 3888-2, sized from this car's width, at a held speed. Raise the speed "
                   "until a cone is touched.",
    "slalom": "A line of cones passed left and right at a held speed. Raise the speed or close the spacing until "
              "a cone is touched.",
}
#: seconds watched after the brake or the lift
WATCH_S = 3.0


class ManoeuvreError(ValueError):
    """A manoeuvre request that cannot be run (user-facing)."""


def value(spec: dict[str, Any], kind: str, key: str) -> float:
    """A field of a manoeuvre from the spec, its default when absent, checked against its range."""
    for k, label, unit, default, lo, hi in FIELDS[kind]:
        if k != key:
            continue
        v = spec.get(key, default)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise ManoeuvreError(f"{KINDS[kind]}: {label.lower()} must be a number")
        v = float(v)
        if not lo <= abs(v) <= hi:
            raise ManoeuvreError(f"{KINDS[kind]}: {label.lower()} must be between {lo:g} and {hi:g} {unit}".rstrip())
        return v
    raise KeyError(key)


def car_width(spec: dict[str, Any]) -> float:
    """Overall width of the car (m): the spec's ``car_width_m`` (``sweep.run_one`` puts the setup's there), else a
    typical FS car."""
    w = float(spec.get("car_width_m", 1.4))
    return min(max(w, 0.8), 2.5)


# ----------------------------------------------------------------------------------------------- courses

def lane_change_course(width_m: float) -> dict[str, Any]:
    """The ISO 3888-2 course for a car ``width_m`` wide: five sections along x (m), the entry lane, a free shift, the
    offset lane, a free shift back, the exit lane. Lane widths: entry 1.1 w + 0.25, offset w + 1.0, exit 1.3 w + 0.25
    (at least 3.0); the offset lane's near edge is 1.0 m beyond the entry lane's far edge. Returns the sections
    ``[{name, x0, x1, centre_m, width_m | None}]`` and the lane offset (centre to centre)."""
    w1, w3, w5 = 1.1 * width_m + 0.25, width_m + 1.0, max(1.3 * width_m + 0.25, 3.0)
    off = 0.5 * w1 + 1.0 + 0.5 * w3
    L = [12.0, 13.5, 11.0, 12.5, 12.0]
    x = np.concatenate(([0.0], np.cumsum(L)))
    # the exit lane is in line with the entry lane's far-from-offset edge: both start at the same right-hand edge
    c5 = -0.5 * w1 + 0.5 * w5
    return {"sections": [
        {"name": "entry lane", "x0": float(x[0]), "x1": float(x[1]), "centre_m": 0.0, "width_m": w1},
        {"name": "shift out", "x0": float(x[1]), "x1": float(x[2]), "centre_m": None, "width_m": None},
        {"name": "offset lane", "x0": float(x[2]), "x1": float(x[3]), "centre_m": off, "width_m": w3},
        {"name": "shift back", "x0": float(x[3]), "x1": float(x[4]), "centre_m": None, "width_m": None},
        {"name": "exit lane", "x0": float(x[4]), "x1": float(x[5]), "centre_m": c5, "width_m": w5}],
        "offset_m": off, "length_m": float(x[5]), "car_width_m": width_m}


#: room the laid line keeps between the car's side and a lane's cones (m): what a yawed car's corners need
LANE_MARGIN_M = 0.15


def _line(corridor: Any, half: float, margin: float, name: str, info: dict[str, Any]) -> Any:
    """The line a driver takes through a corridor of cones: the smoothest one (least curvature,
    ``racing_line.line_track``) that keeps the car's side ``margin`` clear of every edge. The track that comes back
    is that line, with the corridor's edges as its own (a wheel over one is a cone touched)."""
    from suspkin.dynamics.racing_line import line_track
    t = line_track(corridor, half, margin)
    warn = list(t.info.get("warnings", []))
    t.name = name
    t.info = {**info, "warnings": warn, "line": "the smoothest line that clears the cones",
              "line_margin_m": margin, "car_half_width_m": half}
    return t


def lane_change_track(spec: dict[str, Any]) -> Any:
    """The double lane change as a track. The corridor is the three cone lanes (the entry lane carried back over the
    approach, the exit lane on over the run-out) with the two shifts between them open; the driven line is the
    smoothest one through it that keeps the car's sides ``LANE_MARGIN_M`` clear of the cones."""
    from suspkin.dynamics.tracks import Track
    v = value(spec, "lane_change", "speed")
    w = car_width(spec)
    c = lane_change_course(w)
    sec = c["sections"]
    lead, run_out, ds = 20.0, 25.0, 0.25
    x = np.arange(-lead, c["length_m"] + run_out + ds / 2, ds)
    y = np.zeros_like(x)
    off = c["offset_m"]
    # edges in world y: open over the two shifts, the lanes' cones elsewhere
    left = np.full_like(x, off + 0.5 * sec[2]["width_m"] + 1.0)
    right = np.full_like(x, -0.5 * sec[0]["width_m"] - 1.0)
    # the line is laid on samples a metre apart, so each lane is held a metre past its end cones: the margin then
    # stands at the cones themselves, not only between them
    for s_, x0, x1 in ((sec[0], -lead - 1.0, sec[0]["x1"] + 1.0), (sec[2], sec[2]["x0"] - 1.0, sec[2]["x1"] + 1.0),
                       (sec[4], sec[4]["x0"] - 1.0, x[-1] + 1.0)):
        m = (x >= x0) & (x <= x1)
        left[m] = s_["centre_m"] + 0.5 * s_["width_m"]
        right[m] = s_["centre_m"] - 0.5 * s_["width_m"]
    corridor = Track("double lane change", "circuit", x, y, left, -right,
                     timing={"kind": "gates", "gates_m": [lead, lead + c["length_m"]], "sectors_m": [],
                             "lap_m": c["length_m"], "laps": 1, "reference": "front axle"},
                     start={"s": 2.0, "lateral": 0.0, "speed": v, "reference": "front axle"})
    return _line(corridor, 0.5 * w, LANE_MARGIN_M, f"double lane change at {v * 3.6:.0f} km/h",
                 {"manoeuvre": "lane_change", "course": c, "cones": _lane_cones(sec)})


def _lane_cones(sec: list[dict[str, Any]]) -> list[list[float]]:
    """Cone positions (x, y) of the three lanes: both edges, at the ends and every 3 m or so between."""
    out = []
    for s_ in (sec[0], sec[2], sec[4]):
        n = max(2, int(round((s_["x1"] - s_["x0"]) / 3.0)) + 1)
        for xx in np.linspace(s_["x0"], s_["x1"], n):
            for sg in (-0.5, 0.5):
                out.append([round(float(xx), 3), round(float(s_["centre_m"] + sg * s_["width_m"]), 3)])
    return out


def slalom_layout(spec: dict[str, Any]) -> dict[str, Any]:
    v = value(spec, "slalom", "speed")
    D = value(spec, "slalom", "spacing_m")
    n = int(round(value(spec, "slalom", "cones")))
    room = value(spec, "slalom", "room_m")
    half = 0.5 * car_width(spec)
    lead = max(20.0, 1.5 * v)
    return {"speed": v, "spacing_m": D, "cones": n, "room_m": room, "lead_m": lead, "half_width_m": half,
            "cone_x": [lead + k * D for k in range(n)], "side": ["left" if k % 2 == 0 else "right" for k in range(n)]}


def slalom_track(spec: dict[str, Any]) -> Any:
    """The slalom as a track: cones on the x axis, the first passed on its left, then alternating. The corridor is
    open except at each cone, where the car must be on its side of it; the driven line is the smoothest one that
    passes each cone ``room_m`` clear of the car's side."""
    from suspkin.dynamics.tracks import Track
    lay = slalom_layout(spec)
    D, n, lead, v = lay["spacing_m"], lay["cones"], lay["lead_m"], lay["speed"]
    ds = 0.25
    x_end = lead + (n - 1) * D
    x = np.arange(0.0, x_end + 30.0 + ds / 2, ds)
    y = np.zeros_like(x)
    open_ = lay["half_width_m"] + lay["room_m"] + 2.5
    left, right = np.full_like(x, open_), np.full_like(x, open_)
    for cx, side in zip(lay["cone_x"], lay["side"]):
        m = np.abs(x - cx) <= 0.6                            # wide enough to hold a sample of the laid line
        if side == "left":
            right[m] = 0.0                                   # the cone is the right-hand edge here
        else:
            left[m] = 0.0
    corridor = Track("slalom", "circuit", x, y, left, right,
                     timing={"kind": "gates", "gates_m": [lead - D, x_end + D], "sectors_m": [], "lap_m": (n + 1) * D,
                             "laps": 1, "reference": "front axle"},
                     start={"s": 2.0, "lateral": 0.0, "speed": v, "reference": "front axle"})
    return _line(corridor, lay["half_width_m"], lay["room_m"], f"slalom, {n} cones at {D:g} m, {v * 3.6:.0f} km/h",
                 {"manoeuvre": "slalom", "layout": lay, "cones": [[round(cx, 3), 0.0] for cx in lay["cone_x"]]})


def turn_speed(spec: dict[str, Any], kind: str) -> float:
    return math.sqrt(value(spec, kind, "ay_g") * G * value(spec, kind, "radius_m"))


def track(spec: dict[str, Any]) -> Any:
    """The track of a manoeuvre spec."""
    from suspkin.dynamics import tracks
    k = spec.get("kind")
    if k == "freq_steer":
        v = value(spec, k, "speed")
        T = value(spec, k, "duration_s")
        if value(spec, k, "f1_Hz") <= value(spec, k, "f0_Hz"):
            raise ManoeuvreError("Steering frequency response: the sweep must end at a higher frequency than it starts")
        t = tracks.straight(v * (T + 4.0) + 80.0, width_m=600.0, speed=v, name="steering frequency sweep")
        t.info["manoeuvre"] = k
        return t
    if k in ("brake_in_turn", "lift_off"):
        R = value(spec, k, "radius_m")
        v = turn_speed(spec, k)
        laps = max(2, int(math.ceil(v * (value(spec, k, "settle_s") + WATCH_S + 2.0) / (2 * math.pi * R))) + 1)
        t = tracks.circle(R, width_m=2.0 * R, laps=laps, speed=v)
        t.name = f"{KINDS[k].lower()}, R {R:g} m at {value(spec, k, 'ay_g'):g} g"
        t.info["manoeuvre"] = k
        return t
    if k == "lane_change":
        return lane_change_track(spec)
    if k == "slalom":
        return slalom_track(spec)
    raise ManoeuvreError(f"unknown manoeuvre '{k}'")


# ----------------------------------------------------------------------------------------------- drivers

@dataclass
class Chirp:
    """rack(t) of the frequency sweep: still for ``t0`` s, then a sine whose frequency rises from f0 to f1 over T by
    equal time per octave (so the low frequencies get their cycles too), faded in over its first second and out
    over its last half; still again after."""

    amp: float
    f0: float
    f1: float
    T: float
    t0: float = 1.5

    def frequency(self, t: float) -> float:
        tau = min(max(t - self.t0, 0.0), self.T)
        return self.f0 * (self.f1 / self.f0) ** (tau / self.T)

    def __call__(self, t: float) -> float:
        tau = t - self.t0
        if tau <= 0.0 or tau >= self.T:
            return 0.0
        k = self.f1 / self.f0
        ph = 2.0 * math.pi * self.f0 * self.T / math.log(k) * (k ** (tau / self.T) - 1.0)
        fade = min(tau / 1.0, 1.0, (self.T - tau) / 0.5)
        return self.amp * fade * math.sin(ph)


class TurnEvent:
    """Circle first, then the event. Until ``t0`` the closed-loop path driver holds the circle at its speed; from
    ``t0`` the rack stays at its mean of the last half second before, and the pedals are the event's: ``brake`` (a
    pedal value found once for the wanted deceleration and held) or ``lift`` (no drive torque, no brake)."""

    def __init__(self, car: Any, trk: Any, speed: float, t0: float, mode: str, decel: float = 0.0) -> None:
        from suspkin.dynamics.driver import DriverOptions, PathDriver
        self._pd = PathDriver(car, trk, None, DriverOptions(v_target=speed))
        self.p = car.params
        self.t0, self.mode, self.decel = float(t0), mode, float(decel)
        self.speed = speed
        self._racks: list[tuple[float, float]] = []
        self.rack_held: float | None = None
        self.pedal: float | None = None
        self.last: dict[str, float] = {}
        self._pedals = (0.0, 0.0)

    @property
    def last_pedals(self) -> tuple[float, float]:
        return self._pedals

    def __call__(self, st: Any, ev: dict[str, Any] | None, dt: float) -> Inputs:
        pd = self._pd
        if st.t < self.t0:
            inp = pd(st, ev, dt)
            self._racks.append((float(st.t), float(inp.rack)))
            self.last = dict(pd.last)
            self._pedals = getattr(pd, "last_pedals", (0.0, 0.0))
            return inp
        p = pd.p
        if self.rack_held is None:
            near = [r for t, r in self._racks if t >= self.t0 - 0.5] or [float(st.rack)]
            self.rack_held = float(np.mean(near))
            if self.mode == "brake":
                # the pedal for the wanted deceleration at this speed (drag and rolling resistance help), then held
                V = float(st.V[0])
                _, _, drag = p.aero.forces(V)
                F = p.M_total * self.decel * G - drag - 0.012 * p.M_total * G
                self.pedal = min(max(F * pd.R / max(p.brakes.max_total, 1.0), 0.0), 1.0)
        pd._dt = dt
        om = st.Om
        fz = ev["Fz"] if ev is not None else np.full(4, p.M_total * G / 4)
        slip = ev["kappa"] if ev is not None else np.zeros(4)
        pt = p.powertrain
        if hasattr(pt, "observe"):
            pt.observe(st, ev)
        pt.torques(0.0, om, fz, slip, dt)                       # throttle released
        drive, brake = np.zeros(4), np.zeros(4)
        pedal = 0.0
        if self.mode == "brake":
            pedal = float(self.pedal or 0.0)
            brake = p.brakes.torques(pedal)
            if hasattr(pt, "regen"):                           # electric powertrain: the motors brake first
                drive, brake = pt.regen(brake, om, dt)
        self._pedals = (0.0, pedal)
        self.last = {"v_target": 0.0, "delta_cmd": 0.0}
        return Inputs(self.rack_held, drive, brake)


@dataclass
class Plan:
    """How a manoeuvre is run: the driver (None: the path driver at ``v_target``), the time, what ends the run, and
    what ``finish`` needs to read the result."""

    kind: str
    spec: dict[str, Any]
    driver: Any = None
    v_target: float | None = None
    t_max: float = 10.0
    stop_on: tuple[str, ...] = ("spin", "numerical_failure")
    data: dict[str, Any] = field(default_factory=dict)
    #: path driver settings of this manoeuvre (the run's own driver settings, when given, come on top)
    options: dict[str, Any] = field(default_factory=dict)


#: the path driver through a cone course: it looks a shorter way ahead than on a lap and corrects harder, so it
#: holds the laid line to a few centimetres (a lap driver's 0.35 s of preview turns in early between cones 9 m
#: apart). The run's numbers are then the car's, not the driver's line.
CONE_DRIVER = {"preview_start_s": 0.0, "preview_s": 0.16, "k_lateral": 3.0, "k_heading": 1.5}


def plan(car: Any, spec: dict[str, Any], trk: Any) -> Plan:
    from suspkin.dynamics.driver import OpenLoop
    k = str(spec.get("kind"))
    if k == "freq_steer":
        v = value(spec, k, "speed")
        ch = Chirp(value(spec, k, "rack_mm"), value(spec, k, "f0_Hz"), value(spec, k, "f1_Hz"), value(spec, k, "duration_s"))
        if ch.amp > 0.95 * float(car.params.max_rack) * 1e3:
            raise ManoeuvreError(f"Steering frequency response: the rack amplitude is beyond the rack's travel "
                                 f"({float(car.params.max_rack) * 1e3:.1f} mm)")
        return Plan(k, spec, OpenLoop(car, rack=ch, v_target=v), None, ch.t0 + ch.T + 1.0, data={"chirp": ch})
    if k in ("brake_in_turn", "lift_off"):
        v = turn_speed(spec, k)
        t0 = value(spec, k, "settle_s")
        decel = value(spec, k, "decel_g") if k == "brake_in_turn" else 0.0
        drv = TurnEvent(car, trk, v, t0, "brake" if k == "brake_in_turn" else "lift", decel)
        return Plan(k, spec, drv, None, t0 + WATCH_S, data={"t0": t0, "speed": v, "driver": drv})
    if k == "lane_change":
        v = value(spec, k, "speed")
        # a car that leaves a lane goes on: the result counts the cones it touched
        return Plan(k, spec, None, v, (trk.length - 4.0) / v + 1.0, options=dict(CONE_DRIVER))
    if k == "slalom":
        v = value(spec, k, "speed")
        return Plan(k, spec, None, v, (trk.length - 4.0) / v + 1.0, options=dict(CONE_DRIVER))
    raise ManoeuvreError(f"unknown manoeuvre '{k}'")


# ----------------------------------------------------------------------------------------------- results

def _kpi(kid: str, label: str, val: Any, unit: str, digits: int, note: str = "") -> dict[str, Any]:
    v = None if val is None or not math.isfinite(float(val)) else float(val)
    return {"id": kid, "label": label, "value": v, "unit": unit, "digits": digits, **({"note": note} if note else {})}


def frequency_response(t: Arr, u: Arr, y: Arr, freqs: Arr, rel_band: float = 0.12) -> tuple[Arr, Arr, Arr]:
    """Transfer function y/u at ``freqs`` (Hz) from one record: the cross spectrum over the input's auto spectrum
    (the H1 estimate), each averaged over the bins within ``rel_band`` of the frequency. Returns (gain, phase in
    degrees with a lag negative, coherence)."""
    t, u, y = np.asarray(t, float), np.asarray(u, float), np.asarray(y, float)
    n = len(t)
    dt = float(np.median(np.diff(t)))
    # a sweep puts each frequency at its own time, so a bell-shaped window would throw the ends of the band away:
    # the record is only tapered over its first and last 3 % (the sweep itself starts and ends at rest)
    w = np.ones(n)
    m_ = max(int(0.03 * n), 2)
    ramp = 0.5 - 0.5 * np.cos(np.linspace(0.0, math.pi, m_))
    w[:m_], w[-m_:] = ramp, ramp[::-1]
    U = np.fft.rfft((u - u.mean()) * w)
    Y = np.fft.rfft((y - y.mean()) * w)
    f = np.fft.rfftfreq(n, dt)
    Suu, Syy, Suy = (U * np.conj(U)).real, (Y * np.conj(Y)).real, Y * np.conj(U)
    gain, phase, coh = [], [], []
    for fk in freqs:
        half = max(rel_band * fk, 2.5 * (f[1] - f[0]))
        m = (f >= fk - half) & (f <= fk + half)
        suu, syy, suy = Suu[m].sum(), Syy[m].sum(), Suy[m].sum()
        if suu <= 0.0:
            gain.append(np.nan), phase.append(np.nan), coh.append(0.0)
            continue
        H = suy / suu
        gain.append(abs(H))
        phase.append(math.degrees(math.atan2(H.imag, H.real)))
        coh.append(float(abs(suy) ** 2 / (suu * syy)) if syy > 0 else 0.0)
    return np.array(gain), np.unwrap(np.radians(phase)) * 180.0 / math.pi, np.array(coh)


def _interp_cross(f: Arr, g: Arr, level: float) -> float | None:
    """First frequency above the peak of ``g`` at which it falls through ``level`` (log-frequency interpolation)."""
    i0 = int(np.nanargmax(g))
    for i in range(i0, len(g) - 1):
        if g[i] >= level > g[i + 1]:
            a = (g[i] - level) / (g[i] - g[i + 1])
            return float(math.exp(math.log(f[i]) + a * (math.log(f[i + 1]) - math.log(f[i]))))
    return None


def _at(f: Arr, y: Arr, fq: float) -> float | None:
    if not (f[0] <= fq <= f[-1]):
        return None
    return float(np.interp(math.log(fq), np.log(f), y))


def _freq_result(run: Any, pl: Plan, car: Any) -> dict[str, Any]:
    ch = run.channels
    spec, c = pl.spec, pl.data["chirp"]
    t = np.asarray(ch["time"], float)
    m = (t >= c.t0) & (t <= c.t0 + c.T)
    if m.sum() < 200:
        return {"kind": pl.kind, "label": KINDS[pl.kind], "kpis": [], "notes": ["The run ended before the sweep did."]}
    tt = t[m]
    steer = np.asarray(ch["steer"], float)[m]
    f = np.exp(np.linspace(math.log(c.f0 * 1.2), math.log(c.f1 * 0.92), 30))
    outs = {"yaw_rate": ("Yaw rate", "deg/s per deg"), "ay": ("Lateral acceleration", "g per deg"),
            "beta": ("Body slip angle", "deg per deg"), "roll": ("Roll", "deg per deg")}
    frf: dict[str, Any] = {"f_Hz": f.tolist(), "input": "mean front road-wheel angle (deg)"}
    res = {}
    for k in outs:
        g, ph, co = frequency_response(tt, steer, np.asarray(ch[k], float)[m], f)
        res[k] = (g, ph, co)
        frf[k] = {"gain": g.tolist(), "phase_deg": ph.tolist(), "coherence": co.tolist(), "label": outs[k][0],
                  "unit": outs[k][1]}
    gy, py, cy = res["yaw_rate"]
    ga, pa, _ = res["ay"]
    g0 = float(np.nanmean(gy[:3]))                           # the steady gain: the mean of the lowest frequencies
    ipk = int(np.nanargmax(gy))
    bw = _interp_cross(f, gy, g0 / math.sqrt(2.0))
    lag1 = _at(f, py, 1.0)
    lag1a = _at(f, pa, 1.0)
    V = float(np.mean(np.asarray(ch["speed"], float)[m])) / 3.6
    ay_pk = float(np.max(np.abs(np.asarray(ch["ay"], float)[m])))
    kp = [
        _kpi("speed", "Speed", V * 3.6, "km/h", 1),
        _kpi("yaw_gain", "Yaw rate gain, steady", g0, "deg/s per deg", 2, "per degree of mean front road-wheel angle"),
        _kpi("ay_gain", "Lateral acceleration gain, steady", float(np.nanmean(ga[:3])), "g per deg", 3),
        _kpi("yaw_bandwidth", "Yaw rate bandwidth (gain down 3 dB)", bw, "Hz", 2,
             "" if bw is not None else f"not reached below {f[-1]:.1f} Hz: sweep higher"),
        _kpi("yaw_peak_ratio", "Yaw rate peak over steady gain", float(gy[ipk]) / g0 if g0 > 0 else None, "", 2,
             "1 = no resonance; well above 1 = a lightly damped yaw mode"),
        _kpi("yaw_peak_f", "Frequency of the yaw rate peak", float(f[ipk]), "Hz", 2),
        _kpi("yaw_lag_1Hz", "Yaw rate phase at 1 Hz", lag1, "deg", 1, "a lag is negative"),
        _kpi("ay_lag_1Hz", "Lateral acceleration phase at 1 Hz", lag1a, "deg", 1),
        _kpi("ay_delay", "Lateral acceleration delay at 1 Hz", None if lag1a is None else -lag1a / 360.0 * 1000.0, "ms", 0,
             "the phase at 1 Hz as a time"),
        _kpi("ay_peak", "Largest lateral acceleration in the sweep", ay_pk, "g", 2),
        _kpi("coherence", "Lowest coherence, yaw rate", float(np.nanmin(cy)), "", 2,
             "near 1: the response is the steering's; lower: the tyres left their linear range"),
    ]
    notes = ["Gains are per degree of mean front road-wheel angle, phases against it; a lag is negative."]
    if ay_pk > 0.5 * (float(car.info.get("tyre", {}).get("peak_mu_y") or 1.6)):
        notes.append(f"The sweep reached {ay_pk:.2f} g, beyond the tyres' linear range: the curves are this "
                     "amplitude's, not the small-signal response. A smaller rack amplitude gives the linear one.")
    return {"kind": pl.kind, "label": KINDS[pl.kind], "kpis": kp, "frf": frf, "notes": notes}


def _turn_result(run: Any, pl: Plan, car: Any) -> dict[str, Any]:
    ch = run.channels
    k, spec = pl.kind, pl.spec
    t = np.asarray(ch["time"], float)
    t0 = float(pl.data["t0"])
    R = value(spec, k, "radius_m")
    v = np.asarray(ch["speed"], float) / 3.6
    r = np.asarray(ch["yaw_rate"], float)
    ay = np.asarray(ch["ay"], float)
    beta = np.asarray(ch["beta"], float)
    ax = np.asarray(ch["ax"], float)
    lat = np.asarray(ch["lateral_error"], float)
    pre = (t >= t0 - 1.0) & (t < t0)
    notes: list[str] = []
    if pre.sum() < 20 or t[-1] < t0 + 0.2:
        return {"kind": k, "label": KINDS[k], "kpis": [], "notes": ["The run ended before the event: the car did "
                                                                     "not hold this circle at this speed."]}
    v0, r0, ay0, b0, lat0 = (float(np.mean(x[pre])) for x in (v, r, ay, beta, lat))
    steady = float(np.std(r[pre])) < 0.05 * abs(r0) + 0.5
    if not steady:
        notes.append("The circle was not steady before the event (the yaw rate still moved): a longer circle "
                     "before it, or a lower lateral acceleration, gives a cleaner reference.")

    def at(arr: Arr, dt_: float) -> float | None:
        tt = t0 + dt_
        return None if tt > t[-1] + 1e-6 else float(np.interp(tt, t, arr))
    post = t >= t0
    # reference: what the first circle needs at the falling speed
    r_ref = r0 * v / max(v0, 0.1)
    ay_ref = ay0 * (v / max(v0, 0.1)) ** 2
    ratio_r = r / np.where(np.abs(r_ref) > 1e-6, r_ref, np.nan)
    ratio_a = ay / np.where(np.abs(ay_ref) > 1e-6, ay_ref, np.nan)
    r1, r2 = at(ratio_r, 1.0), at(ratio_r, 2.0)
    a1 = at(ratio_a, 1.0)
    win = post & (t <= t0 + 2.0)
    pk = float(np.nanmax(ratio_r[win])) if win.any() else None
    mn = float(np.nanmin(ratio_r[win])) if win.any() else None
    db = beta[post] - b0
    dbeta = float(db[int(np.argmax(np.abs(db)))])
    dl1, dl2 = at(lat - lat0, 1.0), at(lat - lat0, 2.0)
    one = post & (t <= t0 + 1.0)
    dec = -float(np.mean(ax[one])) if one.any() else None
    drv = pl.data.get("driver")
    kp = [
        _kpi("speed0", "Speed on the circle", v0 * 3.6, "km/h", 1),
        _kpi("ay0", "Lateral acceleration on the circle", abs(ay0), "g", 2),
        _kpi("decel", "Mean deceleration in the first second", dec, "g", 2),
        _kpi("yaw_ratio_1s", "Yaw rate over its reference, after 1 s", r1, "", 2,
             "1 = the car stays on its circle; above 1 it turns in, below 1 it runs wide"),
        _kpi("yaw_ratio_2s", "Yaw rate over its reference, after 2 s", r2, "", 2),
        _kpi("yaw_ratio_max", "Largest yaw rate ratio in 2 s", pk, "", 2),
        _kpi("yaw_ratio_min", "Smallest yaw rate ratio in 2 s", mn, "", 2),
        _kpi("ay_ratio_1s", "Lateral acceleration over its reference, after 1 s", a1, "", 2),
        _kpi("beta_change", "Largest change of body slip angle", dbeta, "deg", 2),
        _kpi("path_1s", "Off the circle after 1 s", dl1, "m", 2, "+ towards the inside of the turn"),
        _kpi("path_2s", "Off the circle after 2 s", dl2, "m", 2),
    ]
    if k == "brake_in_turn" and drv is not None and drv.pedal is not None:
        kp.insert(3, _kpi("pedal", "Brake pedal held", drv.pedal, "", 2, "0 to 1"))
        if drv.pedal >= 0.999:
            notes.append("The brake pedal is at its stop: the brakes cannot give this deceleration.")
    if r1 is not None:
        verdict = ("turns in: the yaw rate rises above what the circle needs" if r1 > 1.05 else
                   "runs wide: the yaw rate falls below what the circle needs" if r1 < 0.95 else
                   "stays close to its circle")
        notes.append(f"One second after the {'brake' if k == 'brake_in_turn' else 'lift'} the car {verdict}.")
    if run.status == "spun":
        notes.append("The car spun.")
    notes.append("Reference: the yaw rate and lateral acceleration of the first circle at the speed the car has "
                 "at each moment (ISO 7975 and ISO 9816 read the response this way). The rack is held where it "
                 "was on the circle.")
    if k == "lift_off":
        notes.append("Lift-off is a released throttle with no drive torque: coast regeneration is not modelled.")
    return {"kind": k, "label": KINDS[k], "kpis": kp, "notes": notes, "t0": t0}


def _dominant_lag(t: Arr, u: Arr, y: Arr, f0: float) -> tuple[float | None, float | None]:
    """Phase (deg, lag negative) and time lag (s) of ``y`` behind ``u`` at the frequency ``f0``."""
    if len(t) < 50 or f0 <= 0:
        return None, None
    w = 2.0 * math.pi * f0
    e = np.exp(-1j * w * (t - t[0]))
    U, Y = np.sum((u - u.mean()) * e), np.sum((y - y.mean()) * e)
    if abs(U) < 1e-12:
        return None, None
    ph = math.degrees(math.atan2((Y / U).imag, (Y / U).real))
    return ph, -ph / 360.0 / f0


def _path_result(run: Any, pl: Plan, car: Any, trk: Any) -> dict[str, Any]:
    ch = run.channels
    k, spec = pl.kind, pl.spec
    t = np.asarray(ch["time"], float)
    dist = np.asarray(ch["distance"], float)
    g0, g1 = trk.timing["gates_m"][0], trk.timing["gates_m"][1]
    m = (dist >= g0) & (dist <= g1)
    notes: list[str] = []
    if m.sum() < 20:
        return {"kind": k, "label": KINDS[k], "kpis": [], "notes": ["The car did not reach the course."]}
    v = np.asarray(ch["speed"], float)[m]
    ay = np.asarray(ch["ay"], float)[m]
    r = np.asarray(ch["yaw_rate"], float)[m]
    beta = np.asarray(ch["beta"], float)[m]
    steer = np.asarray(ch["steer"], float)[m]
    rack = np.asarray(ch["rack"], float)[m]
    lat = np.asarray(ch["lateral_error"], float)[m]
    roll = np.asarray(ch["roll"], float)[m]
    tm = t[m]
    done = float(dist[-1]) >= g1 - 0.5
    kp = [
        _kpi("time", "Time through the course", float(tm[-1] - tm[0]) if done else None, "s", 3,
             "" if done else "the car did not finish the course"),
        _kpi("speed_in", "Speed in", float(v[0]), "km/h", 1),
        _kpi("speed_min", "Lowest speed", float(v.min()), "km/h", 1),
        _kpi("ay_peak", "Peak lateral acceleration", float(np.abs(ay).max()), "g", 2),
        _kpi("yaw_peak", "Peak yaw rate", float(np.abs(r).max()), "deg/s", 1),
        _kpi("beta_peak", "Peak body slip angle", float(np.abs(beta).max()), "deg", 2),
        _kpi("roll_peak", "Peak roll", float(np.abs(roll).max()), "deg", 2),
        _kpi("steer_peak", "Peak front road-wheel angle", float(np.abs(steer).max()), "deg", 2),
        _kpi("rack_peak", "Peak rack travel", float(np.abs(rack).max()), "mm", 1),
        _kpi("line_error", "Furthest off the driven line", float(np.abs(lat).max()), "m", 2),
    ]
    half = 0.5 * car_width(spec)
    x, y = np.asarray(ch["x"], float), np.asarray(ch["y"], float)
    # the car as a box about its CG: as wide as its tyres' outer faces, a wheelbase plus a tyre long. Its four
    # corners in the world at every sample (a yawed car's corners reach further than its sides)
    psi = np.radians(np.asarray(ch["yaw"], float))
    hl = 0.5 * (float(car.info.get("wheelbase_m") or 1.55) + 2.0 * float(car.params.tyre.R0))
    cx_ = np.concatenate([x + a * hl * np.cos(psi) - b * half * np.sin(psi) for a in (-1, 1) for b in (-1, 1)])
    cy_ = np.concatenate([y + a * hl * np.sin(psi) + b * half * np.cos(psi) for a in (-1, 1) for b in (-1, 1)])
    if k == "lane_change":
        course = trk.info["course"]
        hit, room = [], []
        for s_ in course["sections"]:
            if s_["width_m"] is None:
                continue
            # every corner of the car while it is inside the lane, against the lane's cones
            mm = (cx_ >= s_["x0"]) & (cx_ <= s_["x1"])
            if not mm.any():
                continue
            margin = 0.5 * s_["width_m"] - np.abs(cy_[mm] - s_["centre_m"])
            room.append((float(margin.min()), s_["name"]))
            if margin.min() < 0:
                hit.append(s_["name"])
        if room:
            worst = min(room)
            kp.append(_kpi("room", "Least room to a lane's cones", worst[0], "m", 2, f"in the {worst[1]}"))
        kp.append(_kpi("cones", "Lanes with a cone touched", float(len(hit)), "", 0, ", ".join(hit) if hit else "none"))
        kp.append(_kpi("offset", "Lane offset of this course", course["offset_m"], "m", 2,
                       f"for a car {course['car_width_m']:.2f} m wide"))
        notes.append(("Clean: the car stayed inside every lane." if not hit else
                      f"Cones touched in the {' and the '.join(hit)}: at this speed the car does not fit the course.")
                     if done else "The run ended inside the course.")
        notes.append("Course: ISO 3888-2 (obstacle avoidance), its lane widths and offset computed from this car's "
                     f"width; the line is the smoothest one that keeps the car's sides {LANE_MARGIN_M:.2f} m clear of "
                     "the cones. The speed is held through the course; the standard has a road car coast through it.")
    else:
        lay = trk.info["layout"]
        rooms = []
        for cx, side in zip(lay["cone_x"], lay["side"]):
            # the car's box against the cone at (cx, 0): the nearest of its corners while one is beside the cone,
            # on the side the cone is to be passed (a corner on the wrong side is a cone run over)
            near = np.abs(cx_ - cx) <= 0.15
            if not near.any():
                continue
            sg = 1.0 if side == "left" else -1.0
            rooms.append(float(np.min(sg * cy_[near])))
        hits = sum(1 for q in rooms if q < 0)
        f_st = float(np.mean(v)) / 3.6 / (2.0 * lay["spacing_m"])
        ph, lag = _dominant_lag(tm, steer, r, f_st)
        kp += [
            _kpi("steer_f", "Steering frequency", f_st, "Hz", 2, "speed over twice the cone spacing"),
            _kpi("yaw_lag", "Yaw rate behind the steering", None if lag is None else lag * 1000.0, "ms", 0,
                 "" if ph is None else f"{ph:.0f} deg at the steering frequency"),
            _kpi("room", "Least room to a cone", min(rooms) if rooms else None, "m", 2,
                 f"the line is laid {lay['room_m']:.2f} m clear"),
            _kpi("cones", "Cones touched", float(hits), "", 0),
        ]
        notes.append(("Clean: no cone touched." if hits == 0 else f"{hits} cone{'s' if hits > 1 else ''} touched: "
                      "the car does not hold this line at this speed.") if done else "The run ended inside the slalom.")
        notes.append(f"{lay['cones']} cones {lay['spacing_m']:g} m apart; the line is the smoothest one that passes "
                     f"each {lay['room_m']:.2f} m clear of the car's side. FS rules place slalom cones 7.62 to "
                     "12.19 m apart.")
    if run.status == "spun":
        notes.append("The car spun.")
    return {"kind": k, "label": KINDS[k], "kpis": kp, "notes": notes,
            "cones": (trk.info.get("cones") or [])}


def finish(run: Any, pl: Plan, car: Any, trk: Any) -> dict[str, Any]:
    """The manoeuvre's numbers from the finished run; also stored as ``run.summary['manoeuvre']``."""
    try:
        if pl.kind == "freq_steer":
            out = _freq_result(run, pl, car)
        elif pl.kind in ("brake_in_turn", "lift_off"):
            out = _turn_result(run, pl, car)
        else:
            out = _path_result(run, pl, car, trk)
    except Exception as exc:  # noqa: BLE001 - the run itself stands; its numbers could not be read
        out = {"kind": pl.kind, "label": KINDS.get(pl.kind, pl.kind), "kpis": [],
               "notes": [f"The manoeuvre's numbers could not be read from this run: {exc}"]}
    out["fields"] = {k: value(pl.spec, pl.kind, k) for k, *_ in FIELDS[pl.kind]}
    run.summary["manoeuvre"] = out
    return out


__all__ = ["ABOUT", "CONE_DRIVER", "Chirp", "FIELDS", "KINDS", "ManoeuvreError", "Plan", "TurnEvent", "car_width", "finish",
           "frequency_response", "lane_change_course", "lane_change_track", "plan", "slalom_layout", "slalom_track",
           "track", "turn_speed", "value"]
