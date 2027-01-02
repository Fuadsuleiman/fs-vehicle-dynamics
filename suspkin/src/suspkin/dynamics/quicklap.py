"""Quick lap: the lap time of every event in seconds of computing, from the full model's measured g-g-V envelope,
with the Formula Student points and the sensitivity of both to the car's parameters (docs/quicklap.md).

**Envelope.** ``qss.QuasiStatic`` gives the largest lateral, driving and braking acceleration of the full model at
a speed. The driver's speed target joins those three with an ellipse. Here the boundary is also *measured* between
them: at each speed the largest feasible acceleration is found by bisection along directions between pure cornering
and pure braking, and between pure cornering and pure drive (``angles``), on the same quasi-static solve (exact
corner kinematics, load transfer, aero, each MF tyre inside its own friction ellipse, the powertrain limit). The
real boundary is not an ellipse: under braking the load moves to the front tyres and the rear ones limit the
combined case, under power the drive torque limit or the driven tyres do. ``Envelope.ax(v, ay, drive)`` interpolates
the measured boundary (linear in speed and in the lateral share a_y / a_y,max).

**Lap.** The classic three-pass quasi-steady profile on the track's curvature: the cornering speed from
a_y,max(v) = v² |κ|, a forward pass with the drive acceleration left at the local lateral acceleration, a backward
pass with the braking left. A circuit is solved over three laps and the middle one kept (the flying lap). The time
is the track's own timing (gates, a lap, the skidpad's two timed circles). ``pct`` scales the whole envelope: 1.0 is
the car at its limit everywhere, which no driver holds; a good driver is at 0.90 to 0.97.

**Energy.** ∫ max(0, m a_x + drag + rolling resistance) ds at the wheels, divided by the powertrain efficiency for
the accumulator; no recuperation (stated with the number).

**Points.** FS Rules 2027 D 9.1.1 (the same in 2026): SCORE = (P_max − P_min) ((T_max − T_team)/(T_max − T_min))² +
P_min for T_team < T_max, else P_min, with T_max and P_min per discipline from the rules' table (``RULES``). T_min
is the fastest team's time: the user's entry, or assumed and said.

**Sensitivity.** One parameter stepped at a time (``STEPS``), the car rebuilt, its envelope measured again and every
event re-timed: seconds and points per step. It answers "what is 10 kg worth".

What this is not: a transient simulation. No yaw inertia, no damper or tyre lag, no driver. It is consistently
optimistic by a few percent against the time-domain run (``dynamics.simulate``), which reports both.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.model import G

Arr = NDArray[np.float64]

#: speeds (m/s) and directions (deg from pure cornering toward pure longitudinal) the envelope is measured at
SPEEDS = (4.0, 9.0, 14.0, 19.0, 24.0, 30.0)
ANGLES = (30.0, 60.0)

#: FS Rules 2027 v1.0 D 9.1.1 and its table (T_max as a multiple of T_min, P_min as a share of P_max); the points
#: are the rules' competition table for CV and EV. A competition may publish its own (FSUK, FS East do): editable.
RULES: dict[str, dict[str, float]] = {
    "acceleration": {"points": 50.0, "tmax": 1.7, "pmin": 0.05},
    "skidpad": {"points": 50.0, "tmax": 1.35, "pmin": 0.05},
    "autocross": {"points": 100.0, "tmax": 1.4, "pmin": 0.1},
    "endurance": {"points": 250.0, "tmax": 1.5, "pmin": 0.1},
}
RULES_SOURCE = "FS Rules 2027 v1.0, D 9.1.1"
#: endurance distance the lap time is scaled to (FS Rules D 7: about 22 km)
ENDURANCE_KM = 22.0
#: T_min assumed when the fastest team's time is not given: this share of the car's own baseline time
ASSUMED_TMIN_SHARE = 0.95

#: sensitivity steps: id -> (lab knob or setup key, label, step, unit)
STEPS: dict[str, tuple[str, str, float, str]] = {
    "mass": ("mass.total_kg", "Mass", 10.0, "kg"),
    "cg_height": ("mass.cg_height_mm", "CG height", 10.0, "mm"),
    "front_weight": ("mass.front_weight_fraction", "Front weight share", 0.01, "1 %"),
    "grip": ("lab.grip", "Tyre grip", 1.05, "+5 %"),
    "cla": ("aero.ClA_m2", "Downforce ClA", 0.25, "m2"),
    "cda": ("aero.CdA_m2", "Drag CdA", 0.1, "m2"),
    "power": ("powertrain.total_power_limit_kW", "Power limit", 5.0, "kW"),
    "arb_front": ("lab.arb_front_Nm_per_deg", "Front anti-roll bar", 100.0, "N m/deg"),
    "arb_rear": ("lab.arb_rear_Nm_per_deg", "Rear anti-roll bar", 100.0, "N m/deg"),
    "spring_front": ("springs.front.rate_N_per_mm", "Front spring rate", 10.0, "N/mm"),
    "spring_rear": ("springs.rear.rate_N_per_mm", "Rear spring rate", 10.0, "N/mm"),
    "brake_bias": ("brakes.bias_front", "Brake bias, front", 0.02, "2 %"),
    # with a tyre file that has inflation-pressure terms only (``lab.has_pressure_terms``); otherwise the row says so
    "pressure": ("tyre.pressure_kPa", "Tyre pressure", 10.0, "kPa"),
}
#: steps that change the geometry through the car's alignment adjusters (``lab.GEO_KNOBS``): id -> (label, step, unit).
#: The server builds each variant's setup (``sensitivity(geo_variant=...)``); a step costs a set of corner maps.
GEO_STEPS: dict[str, tuple[str, float, str]] = {
    "camber_front": ("Front static camber", -0.5, "deg"),
    "camber_rear": ("Rear static camber", -0.5, "deg"),
    "ride_front": ("Front ride height", -5.0, "mm"),
    "ride_rear": ("Rear ride height", -5.0, "mm"),
}


class QuickLapError(ValueError):
    """A quick-lap request that cannot be computed (user-facing)."""


# ----------------------------------------------------------------------------------------------- the envelope

@dataclass
class Envelope:
    """The measured g-g-V boundary. ``ay_max`` (m/s²) per speed; ``drive`` and ``brake`` (m/s², magnitudes) per
    speed and lateral share ``share`` (0 = straight line, 1 = the cornering limit)."""

    speeds: Arr
    ay_max: Arr
    share: Arr
    drive: Arr
    brake: Arr
    info: dict[str, Any] = field(default_factory=dict)

    def ay(self, v: float) -> float:
        return float(np.interp(v, self.speeds, self.ay_max))

    def ax(self, v: float, ay: float, drive: bool) -> float:
        """Largest longitudinal acceleration magnitude at speed v and lateral acceleration |ay| (0 beyond the
        cornering limit)."""
        sp = self.speeds
        n = len(sp)
        if v <= sp[0]:
            i, t = 0, 0.0
        elif v >= sp[-1]:
            i, t = n - 2, 1.0
        else:
            i = int(np.searchsorted(sp, v, side="right")) - 1
            t = (v - sp[i]) / (sp[i + 1] - sp[i])
        aym = self.ay_max[i] + (self.ay_max[i + 1] - self.ay_max[i]) * t
        f = min(abs(ay) / max(aym, 1e-9), 1.0)
        m = len(self.share) - 1
        x = f * m                                          # the share grid is uniform on 0..1
        j = min(int(x), m - 1)
        u = x - j
        tab = self.drive if drive else self.brake
        a0 = tab[i, j] + (tab[i, j + 1] - tab[i, j]) * u
        a1 = tab[i + 1, j] + (tab[i + 1, j + 1] - tab[i + 1, j]) * u
        return float(a0 + (a1 - a0) * t)

    def boundary(self, v: float, n: int = 25) -> dict[str, list[float]]:
        """The closed g-g curve at speed v (g): lateral left and right, drive up, braking down."""
        aym = self.ay(v)
        f = np.linspace(0.0, 1.0, n)
        up = [self.ax(v, x * aym, True) for x in f]
        dn = [self.ax(v, x * aym, False) for x in f]
        ay = np.concatenate((f * aym, (f * aym)[::-1], -(f * aym), -(f * aym)[::-1]))
        ax = np.concatenate((up, [-x for x in dn[::-1]], [-x for x in dn], up[::-1]))
        return {"ay_g": (ay / G).tolist(), "ax_g": (np.asarray(ax) / G).tolist()}

    def to_dict(self) -> dict[str, Any]:
        return {"speeds": self.speeds.tolist(), "ay_max": self.ay_max.tolist(), "share": self.share.tolist(),
                "drive": self.drive.tolist(), "brake": self.brake.tolist(), "info": self.info}


CRITERIA = ("axle", "tyre")


def feasible(q: Any, V: float, ax: float, ay: float, criterion: str = "axle") -> bool:
    """Whether the car can hold (a_x, a_y) at speed V. ``tyre``: every tyre inside its own friction ellipse (no
    wheel locks or spins: ``QuasiStatic.feasible``). ``axle``: each axle inside the ellipse of its two tyres'
    summed capacities, so one tyre of an axle may saturate (an inside wheel locking under trail braking) while the
    other still has grip. On the pure cornering, braking and driving limits the two agree, because the solve shares
    the lateral force of an axle in proportion to capacity and the longitudinal force equally; they differ only in
    the combined region."""
    r = q.solve(V, ax, ay)
    if not r.get("ok") or not r.get("drive_ok", True):
        return False
    if criterion == "tyre":
        return bool(np.max(r["utilisation"]) <= 1.0)
    for i, j in ((0, 1), (2, 3)):
        cx = float(r["cap_x"][i] + r["cap_x"][j])
        cy = float(r["cap_y"][i] + r["cap_y"][j])
        fx = abs(float(r["fx"][i])) + abs(float(r["fx"][j]))
        fy = abs(float(r["fy"][i])) + abs(float(r["fy"][j]))
        if cx <= 1e-9 or cy <= 1e-9:
            if fx + fy > 1.0:
                return False
            continue
        if math.hypot(fx / cx, fy / cy) > 1.0:
            return False
    return True


def _radius(q: Any, V: float, th: float, sign: float, guess: float, criterion: str = "axle") -> float:
    """Largest r with (a_x, a_y) = r (sign sin θ, cos θ) feasible: bracket from the guess, then bisect."""
    s, c = math.sin(th), math.cos(th)

    def ok(r: float) -> bool:
        return feasible(q, V, sign * r * s, r * c, criterion)
    r = max(guess, 0.05 * G)
    if ok(r):
        lo, hi = r, r * 1.15
        for _ in range(8):
            if not ok(hi):
                break
            lo, hi = hi, hi * 1.15
        else:
            return lo
    else:
        lo, hi = r * 0.85, r
        for _ in range(12):
            if ok(lo):
                break
            lo, hi = lo * 0.85, lo
        else:
            return 0.0
    for _ in range(5):
        mid = 0.5 * (lo + hi)
        if ok(mid):
            lo = mid
        else:
            hi = mid
    return lo


def measure_envelope(car: Any, speeds: Any = SPEEDS, angles: Any = ANGLES,
                     progress: Callable[[float, str], None] | None = None, criterion: str = "axle") -> Envelope:
    """Measure the car's envelope (module docstring), memoised on the car object. ``criterion``: ``feasible``."""
    from suspkin.dynamics.qss import QuasiStatic
    if criterion not in CRITERIA:
        raise QuickLapError(f"criterion must be one of {', '.join(CRITERIA)}")
    key = (tuple(float(x) for x in speeds), tuple(float(x) for x in angles), criterion)
    hit = getattr(car, "_envelope", None)
    if hit is not None and hit[0] == key:
        return hit[1]
    q = QuasiStatic(car)
    sp = np.asarray(speeds, float)
    th = np.radians(np.asarray(angles, float))
    share = np.linspace(0.0, 1.0, 11)
    aym = np.zeros(len(sp))
    drive = np.zeros((len(sp), len(share)))
    brake = np.zeros((len(sp), len(share)))
    for i, V in enumerate(sp):
        if progress is not None:
            progress(i / len(sp), f"Measuring the envelope at {V * 3.6:.0f} km/h")
        ay = q._bisect(lambda a: q.feasible(V, 0.0, a), 0.0, 4.0 * G, n=7)
        axp = q._bisect(lambda a: q.feasible(V, a, 0.0), 0.0, 3.0 * G, n=7)
        axn = q._bisect(lambda a: q.feasible(V, -a, 0.0), 0.0, 4.0 * G, n=7)
        aym[i] = ay
        for tab, lim, sign in ((drive, axp, 1.0), (brake, axn, -1.0)):
            pts = [(0.0, lim), (1.0, 0.0)]
            for t in th:
                # the ellipse through the two pure limits is the first guess of the radius
                guess = 1.0 / math.sqrt((math.cos(t) / max(ay, 1e-6)) ** 2 + (math.sin(t) / max(lim, 1e-6)) ** 2)
                r = _radius(q, float(V), float(t), sign, guess, criterion)
                if ay > 0:
                    pts.append((min(r * math.cos(t) / ay, 1.0), r * math.sin(t)))
            pts.sort()
            f = np.array([p[0] for p in pts])
            a = np.array([p[1] for p in pts])
            # between the measured points: a monotone curve through them, an ellipse arc inside each interval, so the
            # corner of the diagram stays round
            tab[i] = _round_interp(share, f, a)
    env = Envelope(sp, aym, share, drive, brake, {"method": "quasi-static full model, boundary measured along "
                                                   f"{len(angles)} directions between the pure limits",
                                                   "angles_deg": [float(x) for x in angles], "criterion": criterion})
    car._envelope = (key, env)
    return env


def _round_interp(x: Arr, f: Arr, a: Arr) -> Arr:
    """Values at shares ``x`` of a boundary through the points (f, a), a decreasing in f: within each interval a
    quarter-ellipse arc in the interval's own box, which is exact for an elliptic boundary and never overshoots the
    measured points."""
    out = np.zeros(len(x))
    for j, xv in enumerate(x):
        k = int(np.searchsorted(f, xv, side="right") - 1)
        k = min(max(k, 0), len(f) - 2)
        f0, f1, a0, a1 = f[k], f[k + 1], a[k], a[k + 1]
        if f1 - f0 < 1e-12:
            out[j] = a1
            continue
        u = min(max((xv - f0) / (f1 - f0), 0.0), 1.0)
        if a0 >= a1:
            out[j] = a1 + (a0 - a1) * math.sqrt(max(1.0 - u * u, 0.0)) if k == len(f) - 2 else a0 + (a1 - a0) * u
        else:
            out[j] = a0 + (a1 - a0) * u
    return out


# ----------------------------------------------------------------------------------------------- the lap

def speed_profile(track: Any, env: Envelope, pct: float = 1.0, v_start: float = 0.0, v_cap: float = 45.0) -> Arr:
    """Speed (m/s) at every track sample on the measured envelope scaled by ``pct`` (module docstring)."""
    s, kap = track.s, np.abs(track.kappa)
    n = len(s)
    v = np.full(n, v_cap)
    for _ in range(5):                                   # v² κ = pct a_y,max(v): fixed point from above
        ay = np.interp(v, env.speeds, env.ay_max) * pct
        v = np.minimum(np.sqrt(ay / np.maximum(kap, 1e-6)), v_cap)

    def avail(vv: float, k: float, drive: bool) -> float:
        return env.ax(vv, vv * vv * k / max(pct, 1e-6), drive) * pct
    f = v.copy()
    if v_start >= 0:
        f[0] = min(f[0], v_start)
    for i in range(1, n):
        ds = s[i] - s[i - 1]
        f[i] = min(f[i], math.sqrt(max(f[i - 1] ** 2 + 2.0 * avail(f[i - 1], kap[i - 1], True) * ds, 0.0)))
    b = f.copy()
    for i in range(n - 2, -1, -1):
        ds = s[i + 1] - s[i]
        b[i] = min(b[i], math.sqrt(max(b[i + 1] ** 2 + 2.0 * avail(b[i + 1], kap[i + 1], False) * ds, 0.0)))
    return b


def _profile(track: Any, env: Envelope, pct: float) -> Arr:
    if track.closed:
        s, k = track.s, track.kappa
        n = len(s)
        L = track.length
        s3 = np.concatenate((s[:-1], s[:-1] + L, s + 2 * L))
        k3 = np.concatenate((k[:-1], k[:-1], k))
        v3 = speed_profile(SimpleNamespace(s=s3, kappa=k3), env, pct, v_start=1e9)
        return v3[n - 1:2 * n - 1].copy()
    return speed_profile(track, env, pct, v_start=float(track.start.get("speed", 0.0)))


def autocross_example_path() -> Path:
    from suspkin.dynamics.sweep import endurance_track_path
    return endurance_track_path().with_name("autocross_example.csv")


def lap(car: Any, spec: Mapping[str, Any], pct: float = 1.0, env: Envelope | None = None, detail: bool = True,
        progress: Callable[[float, str], None] | None = None, criterion: str = "axle") -> dict[str, Any]:
    """Quick lap of one track spec (``sweep.track_from_spec``). Returns the time, the headline numbers and, with
    ``detail``, the traces against distance (at most 700 samples) and the track's xy for a map."""
    from suspkin.dynamics.racing_line import qss_time
    from suspkin.dynamics.sweep import track_from_spec
    if not 0.5 <= pct <= 1.0:
        raise QuickLapError("the share of the limit must be between 0.5 and 1.0")
    spec = dict(spec)
    if spec.get("kind") in ("step_steer", "ramp_steer", "circle", "bump", "kerb", "sine", "straight", "rig4",
                            "freq_steer", "brake_in_turn", "lift_off", "lane_change", "slalom"):
        raise QuickLapError("a quick lap needs an event or a track with a time: acceleration, skidpad, a drawn or CSV "
                            "track, or endurance")
    if spec.get("kind") == "endurance":
        spec["laps"] = 1
    try:
        track = track_from_spec(spec)
    except (ValueError, OSError, KeyError) as exc:
        raise QuickLapError(f"the track could not be built: {exc}") from None
    env = env or measure_envelope(car, progress=progress, criterion=criterion)
    v = _profile(track, env, pct)
    t = qss_time(track, v)
    if t is None:
        raise QuickLapError("this track has no timed part")
    s = np.asarray(track.s, float)
    kap = np.asarray(track.kappa, float)
    ay = v * v * kap
    ax = np.gradient(0.5 * v * v, s)
    p = car.params
    M = float(p.M_total)
    drag = np.array([p.aero.forces(float(x))[2] for x in v])
    rr = (p.c_rr if p.c_rr is not None else float(getattr(p.tyre, "QSY1", 0.0) or 0.0)) * M * G
    F = np.maximum(M * ax + drag + rr, 0.0)
    s0, s1 = _timed_span(track)
    w = (s >= s0 - 1e-9) & (s <= s1 + 1e-9)               # the numbers are of the timed part, not the run-out
    if w.sum() < 2:
        w = np.ones(len(s), bool)
    sw, Fw = s[w], F[w]
    e_wheel = float(np.sum(0.5 * (Fw[1:] + Fw[:-1]) * np.diff(sw)))              # J over the timed part
    timed = _timed_length(track)
    scale = timed / max(float(sw[-1] - sw[0]), 1e-9)     # the skidpad's time is the mean of two circles
    eta = float(getattr(p.powertrain, "eta", 1.0) or 1.0)
    vw = v[w]
    out: dict[str, Any] = {
        "track": track.name, "kind": spec.get("kind"), "time_s": float(t), "pct_of_limit": pct, "length_m": float(timed),
        "v_max_kph": float(vw.max() * 3.6), "v_min_kph": float(vw[vw > 0.05].min() * 3.6) if np.any(vw > 0.05) else 0.0,
        "v_end_kph": float(vw[-1] * 3.6),
        "v_mean_kph": float(timed / t * 3.6), "ay_max_g": float(np.abs(ay[w]).max() / G),
        "ax_max_g": float(ax[w].max() / G), "ax_min_g": float(ax[w].min() / G),
        "energy_wheel_kWh": e_wheel * scale / 3.6e6, "energy_battery_kWh": e_wheel * scale / 3.6e6 / max(eta, 1e-6),
        "timed_from_m": float(s0), "timed_to_m": float(s1),
        "line": "optimised" if track.info.get("racing_line") else "centreline",
        "warnings": list(track.info.get("warnings", [])),
    }
    if detail:
        step = max(1, len(s) // 700)
        sel = slice(None, None, step)
        out["trace"] = {"s_m": s[sel].tolist(), "v_kph": (v[sel] * 3.6).tolist(), "ax_g": (ax[sel] / G).tolist(),
                        "ay_g": (ay[sel] / G).tolist(), "x_m": np.asarray(track.x, float)[sel].tolist(),
                        "y_m": np.asarray(track.y, float)[sel].tolist()}
    return out


def _timed_span(track: Any) -> tuple[float, float]:
    """Distance along the track where the timed part starts and ends."""
    tm = track.timing
    g = tm.get("gates_m") or []
    if tm.get("kind") == "skidpad" and len(g) >= 5:
        return float(g[1]), float(g[4])
    if tm.get("kind") == "gates" and len(g) >= 2:
        return float(g[0]), float(g[-1])
    return float(track.s[0]), float(track.s[-1])


def _timed_length(track: Any) -> float:
    tm = track.timing
    g = tm.get("gates_m") or []
    if tm.get("kind") == "laps":
        return float(track.length)
    if tm.get("kind") == "skidpad" and len(g) >= 5:
        return float(0.5 * ((g[2] - g[1]) + (g[4] - g[3])))
    if tm.get("kind") == "gates" and len(g) >= 2:
        return float(g[-1] - g[0])
    return float(track.length)


# ----------------------------------------------------------------------------------------------- events and points

def score(discipline: str, t_team: float, t_min: float, rules: Mapping[str, Mapping[str, float]] | None = None) -> float:
    """Points of a time by FS Rules D 9.1.1 (module docstring). ``t_min`` the fastest team's time."""
    r = (rules or RULES)[discipline]
    pmax, pmin = float(r["points"]), float(r["pmin"]) * float(r["points"])
    t_min = min(t_min, t_team)                           # the fastest time is never slower than this car's
    tmax = float(r["tmax"]) * t_min
    if t_team >= tmax:
        return pmin
    return (pmax - pmin) * ((tmax - t_team) / (tmax - t_min)) ** 2 + pmin


def event_specs(autocross: Mapping[str, Any] | None = None, endurance: Mapping[str, Any] | None = None,
                line: str = "optimised") -> dict[str, dict[str, Any]]:
    """The four timed disciplines as track specs: the rules' acceleration and skidpad, the autocross and endurance
    tracks given (else the bundled invented examples)."""
    ax = dict(autocross) if autocross else {"kind": "csv", "path": str(autocross_example_path())}
    en = dict(endurance) if endurance else {"kind": "endurance"}
    for d in (ax, en):
        d.setdefault("line", line)
    return {"acceleration": {"kind": "accel"}, "skidpad": {"kind": "skidpad"}, "autocross": ax, "endurance": en}


def events(car: Any, specs: Mapping[str, Mapping[str, Any]] | None = None, pct: float = 1.0,
           t_min: Mapping[str, float] | None = None, rules: Mapping[str, Mapping[str, float]] | None = None,
           detail: bool = False, progress: Callable[[float, str], None] | None = None,
           criterion: str = "axle") -> dict[str, Any]:
    """Every discipline's time and points. ``t_min`` {discipline: the fastest team's time, s} (for endurance the
    total time over the distance); a discipline without one is scored against ``ASSUMED_TMIN_SHARE`` of this car's
    own time, and listed in ``assumed_t_min``."""
    specs = dict(specs or event_specs())
    env = measure_envelope(car, progress=(lambda f, m: progress(0.8 * f, m)) if progress else None, criterion=criterion)
    out: dict[str, Any] = {"events": {}, "assumed_t_min": [], "rules": RULES_SOURCE, "criterion": criterion}
    total = 0.0
    for i, (name, spec) in enumerate(specs.items()):
        if progress is not None:
            progress(0.8 + 0.2 * i / len(specs), f"Timing the {name}")
        r = lap(car, spec, pct, env, detail=detail)
        t = r["time_s"]
        if name == "endurance":
            laps = ENDURANCE_KM * 1e3 / max(r["length_m"], 1.0)
            r["laps"] = laps
            r["lap_time_s"] = t
            t = t * laps
            r["time_s"] = t
            r["energy_wheel_kWh"] *= laps
            r["energy_battery_kWh"] *= laps
        tm = (t_min or {}).get(name)
        if tm is None or not (isinstance(tm, (int, float)) and tm > 0):
            tm = ASSUMED_TMIN_SHARE * t
            out["assumed_t_min"].append(name)
        r["t_min_s"] = float(tm)
        r["points"] = score(name, t, float(tm), rules)
        r["points_max"] = float((rules or RULES)[name]["points"])
        total += r["points"]
        out["events"][name] = r
    out["points_total"] = total
    out["points_max"] = float(sum((rules or RULES)[n]["points"] for n in specs))
    out["pct_of_limit"] = pct
    return out


def sensitivity(setup: Any, changes: Mapping[str, Any] | None = None, steps: Any = None,
                specs: Mapping[str, Mapping[str, Any]] | None = None, pct: float = 1.0,
                t_min: Mapping[str, float] | None = None, rules: Mapping[str, Mapping[str, float]] | None = None,
                progress: Callable[[float, str], None] | None = None,
                cancel: Callable[[], bool] | None = None, criterion: str = "axle",
                geo_base: Mapping[str, float] | None = None,
                geo_variant: Callable[[dict[str, float]], tuple[Any, dict[str, Any]]] | None = None,
                step_sizes: Mapping[str, float] | None = None) -> dict[str, Any]:
    """Seconds and points per parameter step (module docstring). ``changes`` are lab knobs applied to every variant
    (the setup being studied); ``steps`` a list of ``STEPS`` and ``GEO_STEPS`` ids (None = every ``STEPS`` id the
    tyre file supports; the geometry steps are run when named, each costs a set of corner maps). The fastest team's
    times are held at the baseline's, so the points difference is the car's own gain.

    A geometry step (camber, ride height) is not a setup value: ``geo_variant({knob: value})`` returns the setup and
    the changes of that variant (the server solves the car's alignment adjusters for it), ``geo_base`` the current
    value of each geometry knob. ``step_sizes`` replaces the step of a parameter (the app's typed camber, ride
    height and pressure steps)."""
    from suspkin.dynamics.lab import KNOBS, has_pressure_terms, lab_car, resolve
    ids = list(steps) if steps else [i for i in STEPS if i != "pressure" or has_pressure_terms(setup)]
    bad = [i for i in ids if i not in STEPS and i not in GEO_STEPS]
    if bad:
        raise QuickLapError(f"unknown sensitivity parameter '{bad[0]}' (known: {', '.join([*STEPS, *GEO_STEPS])})")
    base_changes = dict(changes or {})
    car0, _ = lab_car(setup, base_changes)
    n = len(ids) + 1
    base = events(car0, specs, pct, t_min, rules, progress=(lambda f, m: progress(f / n, m)) if progress else None,
                  criterion=criterion)
    ref = {k: v["t_min_s"] for k, v in base["events"].items()}
    s0, _ = resolve(setup, base_changes)
    rows = []
    for j, pid in enumerate(ids):
        if cancel is not None and cancel():
            break
        if pid in GEO_STEPS:
            label, step, unit = GEO_STEPS[pid]
            key = ""
        else:
            key, label, step, unit = STEPS[pid]
        if step_sizes and pid in step_sizes:
            step = float(step_sizes[pid])
            if not math.isfinite(step) or step == 0.0:
                rows.append({"id": pid, "label": label, "step": step, "unit": unit, "error": "the step must not be 0"})
                continue
        if progress is not None:
            progress((j + 1) / n, f"{label}: one step")
        ch = dict(base_changes)
        try:
            if pid in GEO_STEPS:
                if geo_variant is None or geo_base is None or pid not in geo_base:
                    raise QuickLapError("camber and ride height can be stepped only for the car open in Kinematics")
                su, var = geo_variant({pid: float(geo_base[pid]) + step})
                car, _ = lab_car(su, var)
                ev = events(car, specs, pct, ref, rules, criterion=criterion)
                row = {"id": pid, "label": label, "step": step, "unit": unit, "dt": {}, "dpoints": {}}
                for name, b in base["events"].items():
                    row["dt"][name] = ev["events"][name]["time_s"] - b["time_s"]
                    row["dpoints"][name] = ev["events"][name]["points"] - b["points"]
                row["dpoints_total"] = float(sum(row["dpoints"].values()))
                rows.append(row)
                continue
            if key == "tyre.pressure_kPa":
                if not has_pressure_terms(setup):
                    raise QuickLapError("this tyre file has no inflation pressure terms")
                cur = float(base_changes.get("pressure", float(car0.params.tyre.p) / 1e3))
                var = {**{k: v for k, v in ch.items() if k != "pressure"}, key: cur + step}
            elif key == "lab.grip":
                ch["grip"] = float(base_changes.get("grip", 1.0)) * step
                var = ch
            elif key.startswith("lab.arb_"):
                kid = "arb_front" if "front" in key else "arb_rear"
                cur = float(base_changes.get(kid, float(car0.info["k_phi_arb_Nm_per_deg"][0 if kid == "arb_front" else 1])))
                var = {**{k: v for k, v in ch.items() if k != kid}, key: cur + step}
            else:
                kid = next((k for k, v in KNOBS.items() if v[0] == key), None)
                cur = float(s0.get(key))
                var = {**{k: v for k, v in ch.items() if k != kid}, key: cur + step}
            car, _ = lab_car(setup, var)
            ev = events(car, specs, pct, ref, rules, criterion=criterion)
        except Exception as exc:  # noqa: BLE001 - a variant that does not build is reported, the study goes on
            rows.append({"id": pid, "label": label, "step": step, "unit": unit, "error": str(exc)})
            continue
        row: dict[str, Any] = {"id": pid, "label": label, "step": step, "unit": unit, "dt": {}, "dpoints": {}}
        for name, b in base["events"].items():
            row["dt"][name] = ev["events"][name]["time_s"] - b["time_s"]
            row["dpoints"][name] = ev["events"][name]["points"] - b["points"]
        row["dpoints_total"] = float(sum(row["dpoints"].values()))
        rows.append(row)
    rows.sort(key=lambda r: -abs(r.get("dpoints_total", 0.0)))
    return {"base": base, "rows": rows, "pct_of_limit": pct, "rules": RULES_SOURCE,
            "note": "One parameter changed at a time by the step shown; the fastest team's times are held, so the "
                    "points are this car's own gain or loss. Quasi-steady: no transient effects."}


__all__ = ["ANGLES", "CRITERIA", "ENDURANCE_KM", "Envelope", "feasible", "GEO_STEPS", "QuickLapError", "RULES", "RULES_SOURCE", "SPEEDS",
           "STEPS",
           "event_specs", "events", "lap", "measure_envelope", "score", "sensitivity", "speed_profile"]
