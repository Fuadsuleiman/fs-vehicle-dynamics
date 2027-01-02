"""Tracks and test rigs for the simulator: a centreline (x, y, half widths, optional elevation), how it is timed,
where the car starts, and an optional road profile.

* ``acceleration()``: the FS acceleration event, 75 m from the start line, the car's front axle 0.30 m behind it.
* ``skidpad()``: the FS skidpad from the rules geometry: two pairs of concentric circles in a figure of eight,
  centres 18.25 m apart, inner circle diameter 15.25 m, outer 21.25 m, so a 3 m wide lane with centreline radius
  9.125 m. The car enters along the line tangent to both circles, drives two laps of the right circle (clockwise)
  and two of the left (counter-clockwise), then leaves; the timing line joins the two circle centres and the
  result is the mean of the second right lap and the second left lap.
* ``from_csv(path)`` / ``from_points(xy)``: an autocross or endurance centreline (x, y, optional width and elevation;
  the polyline the app draws), resampled to a smooth spline; closed when the ends meet.
* rigs on a straight road: ``single_wheel_bump``, ``kerb_strike``, ``sine_road``, and ``straight`` (step steer, ramp
  steer), ``circle`` (constant-radius steady state); ``roughness`` adds a random road profile (ISO 8608 class).
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]

SKIDPAD_INNER_D = 15.25
SKIDPAD_OUTER_D = 21.25
SKIDPAD_CENTRES = 18.25
ACCEL_LENGTH = 75.0


@dataclass
class Track:
    """A centreline sampled every ``ds`` m: x, y (m), arc length s, heading ψ (rad), curvature κ (1/m, left +),
    half widths to the left and right edges (m), elevation z (m). ``timing`` describes how it is timed (``kind``:
    'gates' with gate arc lengths, 'skidpad', 'laps'); ``start`` is (s, lateral offset, speed). ``road`` an optional
    profile z(x, y) on top of the elevation."""

    name: str
    kind: str
    x: Arr
    y: Arr
    hw_left: Arr
    hw_right: Arr
    z: Arr | None = None
    closed: bool = False
    timing: dict[str, Any] = field(default_factory=dict)
    start: dict[str, float] = field(default_factory=dict)
    road: Callable[[Arr, Arr], tuple[Arr, Arr, Arr]] | None = None
    info: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        dx, dy = np.diff(self.x), np.diff(self.y)
        seg = np.hypot(dx, dy)
        self.s = np.concatenate(([0.0], np.cumsum(seg)))
        self.length = float(self.s[-1])
        self.psi = np.unwrap(np.arctan2(np.gradient(self.y), np.gradient(self.x)))
        self.kappa = np.gradient(self.psi, self.s)

    # ------------------------------------------------------------------ geometry
    def at(self, s: float) -> tuple[float, float, float, float]:
        """(x, y, ψ, κ) at arc length s (wrapped when closed)."""
        if self.closed:
            s = s % self.length
        x = float(np.interp(s, self.s, self.x))
        y = float(np.interp(s, self.s, self.y))
        return x, y, float(np.interp(s, self.s, self.psi)), float(np.interp(s, self.s, self.kappa))

    def project(self, x: float, y: float, hint: int | None = None, window: int = 60) -> tuple[float, float, int]:
        """(arc length, lateral offset (left +), index) of the point nearest (x, y). The track holds no cursor: the
        caller passes the previous index as ``hint`` (a local search, O(1) per step and on the right branch of a
        self-crossing path); without a hint, or when the local search finds nothing within 5 m, the whole centreline
        is searched."""
        n = len(self.x)
        k = -1
        if hint is not None:
            idx = np.arange(hint - window // 4, hint + window) % n if self.closed else \
                np.arange(max(hint - window // 4, 0), min(hint + window, n))
            d2 = (self.x[idx] - x) ** 2 + (self.y[idx] - y) ** 2
            j0 = int(np.argmin(d2))
            if d2[j0] < 25.0:
                k = int(idx[j0])
        if k < 0:
            d2 = (self.x - x) ** 2 + (self.y - y) ** 2
            if hint is not None:
                # prefer the branch nearest the hint along the track among near-equal candidates (figure eight)
                d2 = d2 + 1e-6 * np.abs(np.arange(n) - hint)
            k = int(np.argmin(d2))
        j = min(k, n - 2)
        ex, ey = self.x[j + 1] - self.x[j], self.y[j + 1] - self.y[j]
        L2 = ex * ex + ey * ey
        t = ((x - self.x[j]) * ex + (y - self.y[j]) * ey) / L2 if L2 > 0 else 0.0
        t = min(max(t, -1.0), 2.0)
        s = float(self.s[j] + t * math.sqrt(L2))
        lat = float((-(x - self.x[j]) * ey + (y - self.y[j]) * ex) / math.sqrt(L2)) if L2 > 0 else 0.0
        return s, lat, k

    def edges(self) -> tuple[Arr, Arr]:
        """(left edge, right edge) polylines, (n, 2) each, for drawing."""
        nx, ny = -np.sin(self.psi), np.cos(self.psi)
        return (np.column_stack((self.x + nx * self.hw_left, self.y + ny * self.hw_left)),
                np.column_stack((self.x - nx * self.hw_right, self.y - ny * self.hw_right)))

    def to_dict(self, step: int = 1) -> dict[str, Any]:
        le, re = self.edges()
        sl = slice(None, None, step)
        return {"name": self.name, "kind": self.kind, "closed": self.closed, "length_m": self.length,
                "x": self.x[sl].tolist(), "y": self.y[sl].tolist(), "left": le[sl].tolist(), "right": re[sl].tolist(),
                "timing": self.timing, "start": self.start, "info": self.info,
                "z": None if self.z is None else self.z[sl].tolist()}


def _line(x0: float, x1: float, ds: float = 0.25) -> tuple[Arr, Arr]:
    n = max(int(round((x1 - x0) / ds)), 2)
    x = np.linspace(x0, x1, n + 1)
    return x, np.zeros_like(x)


def acceleration(width_m: float = 5.0, run_out_m: float = 40.0) -> Track:
    """FS acceleration: 75 m from the start line (x = 0) to the finish line; the car's front axle starts 0.30 m
    behind the start line, from rest. ``run_out_m`` of straight after the finish for braking."""
    x, y = _line(-5.0, ACCEL_LENGTH + run_out_m)
    hw = np.full_like(x, width_m / 2)
    return Track("FS acceleration", "accel", x, y, hw, hw.copy(),
                 timing={"kind": "gates", "gates_m": [5.0, 5.0 + ACCEL_LENGTH], "reference": "front axle",
                         "labels": ["start", "finish"]},
                 start={"s": 5.0 - 0.30, "lateral": 0.0, "speed": 0.0, "reference": "front axle"},
                 info={"rules": "FS acceleration: 75 m, standing start 0.30 m behind the start line",
                       "length_m": ACCEL_LENGTH})


def skidpad(entry_m: float = 15.0, exit_m: float = 25.0, ds: float = 0.2) -> Track:
    """FS skidpad (see the module docstring). The path: entry straight along +x to the timing line (x = 0), two
    clockwise laps of the right circle (centre (0, −R)), two counter-clockwise laps of the left (centre (0, +R)),
    exit along +x. Half widths: 1.5 m each side of the centreline (inner and outer circles)."""
    R = 0.25 * (SKIDPAD_INNER_D + SKIDPAD_OUTER_D)             # 9.125 m, centreline
    hw = 0.25 * (SKIDPAD_OUTER_D - SKIDPAD_INNER_D)             # 1.5 m
    xe = np.arange(-entry_m, 0.0, ds)
    pts_x, pts_y = [xe], [np.zeros_like(xe)]
    n = int(round(2 * math.pi * R / ds))
    th = np.linspace(0.0, 4 * math.pi, 2 * n, endpoint=False)
    pts_x.append(R * np.sin(th))
    pts_y.append(-R + R * np.cos(th))
    pts_x.append(R * np.sin(th))
    pts_y.append(R - R * np.cos(th))
    xo = np.arange(0.0, exit_m + ds, ds)
    pts_x.append(xo)
    pts_y.append(np.zeros_like(xo))
    x, y = np.concatenate(pts_x), np.concatenate(pts_y)
    h = np.full_like(x, hw)
    s_entry = entry_m
    lap = 2 * math.pi * R
    return Track("FS skidpad", "skidpad", x, y, h, h.copy(),
                 timing={"kind": "skidpad", "lap_m": lap, "entry_m": s_entry,
                         "gates_m": [s_entry + k * lap for k in range(5)],
                         "timed": [[1, 2], [3, 4]], "labels": ["right 1", "right 2", "left 1", "left 2"],
                         "reference": "front axle"},
                 start={"s": 0.5, "lateral": 0.0, "speed": 0.0, "reference": "front axle"},
                 info={"rules": "FS skidpad: centres 18.25 m apart, inner circles 15.25 m, outer 21.25 m diameter; "
                                "time = mean of the 2nd right and 2nd left laps", "radius_m": R,
                       "inner_d_m": SKIDPAD_INNER_D, "outer_d_m": SKIDPAD_OUTER_D,
                       "centres_m": [[0.0, -SKIDPAD_CENTRES / 2], [0.0, SKIDPAD_CENTRES / 2]]})


def _resample(x: Arr, y: Arr, closed: bool, ds: float, extra: list[Arr]) -> tuple[Arr, Arr, list[Arr]]:
    """Smooth (periodic or natural cubic spline in arc length) and resample every ~ds m."""
    from scipy.interpolate import CubicSpline
    if closed and (x[0] != x[-1] or y[0] != y[-1]):
        x, y = np.append(x, x[0]), np.append(y, y[0])
        extra = [np.append(e, e[0]) for e in extra]
    seg = np.hypot(np.diff(x), np.diff(y))
    keep = np.concatenate(([True], seg > 1e-6))
    x, y = x[keep], y[keep]
    extra = [e[keep] for e in extra]
    s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
    bc = "periodic" if closed else "natural"
    if closed:
        x[-1], y[-1] = x[0], y[0]
        extra = [np.concatenate((e[:-1], [e[0]])) for e in extra]
    # a long closed centreline (thousands of points): the periodic spline's solve multiplies numbers that fade to
    # nothing far from each point; a result that underflows to zero is the right one
    with np.errstate(under="ignore"):
        sx, sy = CubicSpline(s, x, bc_type=bc), CubicSpline(s, y, bc_type=bc)
    n = max(int(math.ceil(s[-1] / ds)), 4)
    ss = np.linspace(0.0, s[-1], n + 1)
    return sx(ss), sy(ss), [np.interp(ss, s, e) for e in extra]


def from_points(xy: Any, width_m: float | Any = 3.0, z: Any = None, name: str = "track", closed: bool | None = None,
                ds: float = 0.5, laps: int = 1) -> Track:
    """A track from a centreline polyline (m): ``width_m`` a number or one width per point, ``z`` optional elevation
    per point. Closed (a circuit timed by laps from the first point) when the ends are within 3 m."""
    a = np.asarray(xy, float)
    if a.ndim != 2 or a.shape[1] != 2 or len(a) < 3:
        raise ValueError("a centreline needs at least 3 points of (x, y) in m")
    x, y = a[:, 0], a[:, 1]
    w = np.broadcast_to(np.asarray(width_m, float), x.shape).astype(float)
    if np.any(w <= 0):
        raise ValueError("track widths must be > 0")
    zz = None if z is None else np.broadcast_to(np.asarray(z, float), x.shape).astype(float)
    if closed is None:
        gap = math.hypot(x[0] - x[-1], y[0] - y[-1])
        seg = float(np.median(np.hypot(np.diff(x), np.diff(y))))
        closed = gap < max(3.0, 1.5 * seg)
    extra = [w] + ([zz] if zz is not None else [])
    X, Y, ex = _resample(x, y, bool(closed), ds, extra)
    W = ex[0]
    Zr = ex[1] if zz is not None else None
    t = Track(name, "circuit", X, Y, W / 2, W / 2, Zr, bool(closed))
    L = t.length
    t.timing = {"kind": "laps" if closed else "gates", "laps": int(laps) if closed else 1,
                "gates_m": [0.0, L] if not closed else [0.0], "sectors_m": [L / 3, 2 * L / 3], "lap_m": L,
                "reference": "front axle"}
    t.start = {"s": 0.0 if not closed else L - 2.0, "lateral": 0.0, "speed": 0.0 if not closed else 10.0,
               "reference": "front axle"}
    if not closed:
        t.timing["gates_m"] = [2.0, L - 1.0]
        t.start["s"] = 1.0
    return t


#: column names read as the centreline, the width and the elevation (lower case, units and brackets stripped)
_X_NAMES, _Y_NAMES = ("x", "x_m", "east", "easting"), ("y", "y_m", "north", "northing")
_W_NAMES = ("width", "width_m", "w", "track_width")
_Z_NAMES = ("z", "z_m", "elevation", "elevation_m", "altitude")
_WR_NAMES, _WL_NAMES = ("w_tr_right_m", "w_right", "width_right", "right"), ("w_tr_left_m", "w_left", "width_left", "left")


def from_csv(path: str | Path, width_m: float = 3.0, name: str | None = None, laps: int = 1) -> Track:
    """A centreline CSV: a header naming x and y (m) and optionally the width and z or elevation (m).

    Also read: a file whose header gives the distance to each edge instead of one width (``x_m, y_m, w_tr_right_m,
    w_tr_left_m``, the layout of TUM's open racetrack database, whose header line starts with ``#``). Its reference
    line need not be in the middle of the track: the centreline is moved to the middle (by half the difference of
    the two distances, along the line's normal) and the width is their sum, so nothing of the track is lost.
    Lines starting with ``#`` are comments; the last comment line is taken as the header when no other line is."""
    p = Path(path)
    comment_head: list[str] | None = None
    rows = []
    with p.open(newline="", encoding="utf-8") as fh:
        for line in fh:
            if not line.strip():
                continue
            if line.lstrip().startswith("#"):
                cells = [c.strip().lower() for c in line.lstrip()[1:].split(",")]
                if len(cells) >= 2 and cells[0] in _X_NAMES and cells[1] in _Y_NAMES:
                    comment_head = cells                   # a header written as a comment
                continue
            rows.append(next(csv.reader([line])))
    if not rows:
        raise ValueError(f"{p}: empty file")
    head = [h.strip().lower() for h in rows[0]]
    try:
        float(head[0])
        has_head = False
        head = comment_head or ["x", "y", "width", "z"][:len(rows[0])]
    except ValueError:
        has_head = True
    body = rows[1:] if has_head else rows

    def col_of(names: tuple[str, ...]) -> int | None:
        return next((i for i, h in enumerate(head) if h in names), None)
    cx, cy = col_of(_X_NAMES), col_of(_Y_NAMES)
    if cx is None or cy is None:
        raise ValueError(f"{p}: the header must name x and y")
    try:
        data = np.array([[float(v) for v in r] for r in body])
    except ValueError as exc:
        raise ValueError(f"{p}: every row must be numbers ({exc})") from None
    xy = data[:, [cx, cy]]
    cr, cl = col_of(_WR_NAMES), col_of(_WL_NAMES)
    zc = col_of(_Z_NAMES)
    z = data[:, zc] if zc is not None else None
    if cr is not None and cl is not None:
        wr, wl = data[:, cr], data[:, cl]
        if np.any(wr < 0) or np.any(wl < 0) or np.any(wr + wl <= 0):
            raise ValueError(f"{p}: the distances to the track edges must be positive")
        # the normal to the left of the line as given, by central differences (closed when the ends meet)
        closed = math.hypot(*(xy[0] - xy[-1])) < max(3.0, 1.5 * float(np.median(np.hypot(*np.diff(xy, axis=0).T))))
        if closed:
            t = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
        else:
            t = np.gradient(xy, axis=0)
        t = t / np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-12)[:, None]
        n = np.column_stack((-t[:, 1], t[:, 0]))
        xy = xy + n * (0.5 * (wl - wr))[:, None]
        w: Any = wl + wr
        if closed and math.hypot(*(xy[0] - xy[-1])) > 1e-6:
            xy, w = np.vstack((xy, xy[:1])), np.append(w, w[0])
            z = None if z is None else np.append(z, z[0])
    else:
        cw = col_of(_W_NAMES)
        w = data[:, cw] if cw is not None else width_m
    return from_points(xy, w, z, name or p.stem, laps=laps)


def straight(length_m: float = 200.0, width_m: float = 10.0, name: str = "straight", speed: float = 15.0,
             road: Callable[[Arr, Arr], tuple[Arr, Arr, Arr]] | None = None, kind: str = "rig") -> Track:
    x, y = _line(-10.0, length_m, 0.5)
    hw = np.full_like(x, width_m / 2)
    return Track(name, kind, x, y, hw, hw.copy(), timing={"kind": "none"},
                 start={"s": 10.0, "lateral": 0.0, "speed": speed}, road=road)


def circle(radius_m: float = 20.0, width_m: float = 6.0, laps: int = 6, speed: float = 8.0) -> Track:
    """Constant-radius circle (left turn, counter-clockwise) for the steady-state rig."""
    n = int(round(2 * math.pi * radius_m / 0.25))
    th = np.linspace(0, 2 * math.pi * laps, n * laps + 1)
    x, y = radius_m * np.sin(th), radius_m - radius_m * np.cos(th)
    hw = np.full_like(x, width_m / 2)
    return Track(f"circle R{radius_m:g}", "rig", x, y, hw, hw.copy(), timing={"kind": "none"},
                 start={"s": 0.5, "lateral": 0.0, "speed": speed}, info={"radius_m": radius_m})


# --------------------------------------------------------------------------------- road profiles

def _bump_profile(x0: float, height: float, length: float, side: str) -> Callable[[Arr, Arr], tuple[Arr, Arr, Arr]]:
    def f(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        u = (x - x0) / length
        inside = (u >= 0) & (u <= 1)
        on = (y > 0) if side == "left" else ((y < 0) if side == "right" else np.ones_like(y, bool))
        z = np.where(inside & on, 0.5 * height * (1 - np.cos(2 * math.pi * u)), 0.0)
        gx = np.where(inside & on, 0.5 * height * 2 * math.pi / length * np.sin(2 * math.pi * u), 0.0)
        return z, gx, np.zeros_like(z)
    return f


def single_wheel_bump(height_mm: float = 30.0, length_m: float = 0.5, at_m: float = 30.0, side: str = "left",
                      speed: float = 15.0) -> Track:
    """A (1 − cos) bump of ``height_mm`` and ``length_m`` under one side's wheels at x = ``at_m``."""
    t = straight(at_m + 60.0, name=f"single-wheel bump {height_mm:g} mm", speed=speed,
                 road=_bump_profile(at_m, height_mm * 1e-3, length_m, side))
    t.info = {"rig": "single_wheel_bump", "height_mm": height_mm, "length_m": length_m, "at_m": at_m, "side": side}
    return t


def kerb_strike(height_mm: float = 40.0, at_m: float = 30.0, ramp_m: float = 0.05, side: str = "left",
                speed: float = 12.0, length_m: float = 1.0) -> Track:
    """A kerb: a step up of ``height_mm`` over ``ramp_m`` under one side, ``length_m`` long, then down."""
    h = height_mm * 1e-3

    def f(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        on = (y > 0) if side == "left" else (y < 0)
        up = np.clip((x - at_m) / ramp_m, 0, 1)
        dn = np.clip((x - at_m - length_m) / ramp_m, 0, 1)
        z = np.where(on, h * (up - dn), 0.0)
        g = np.where(on, h * (((x > at_m) & (x < at_m + ramp_m)) / ramp_m
                              - ((x > at_m + length_m) & (x < at_m + length_m + ramp_m)) / ramp_m), 0.0)
        return z, g, np.zeros_like(z)
    t = straight(at_m + 60.0, name=f"kerb strike {height_mm:g} mm", speed=speed, road=f)
    t.info = {"rig": "kerb_strike", "height_mm": height_mm, "at_m": at_m, "side": side}
    return t


def sine_road(amplitude_mm: float = 10.0, wavelength_m: float = 5.0, phase: str = "in", start_m: float = 20.0,
              speed: float = 15.0, length_m: float = 150.0) -> Track:
    """A sinusoidal road from x = ``start_m``: left and right in phase (heave/pitch) or anti-phase (roll)."""
    A, k = amplitude_mm * 1e-3, 2 * math.pi / wavelength_m

    def f(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        on = x > start_m
        sgn = np.where(y > 0, 1.0, -1.0 if phase == "anti" else 1.0)
        z = np.where(on, sgn * A * np.sin(k * (x - start_m)), 0.0)
        g = np.where(on, sgn * A * k * np.cos(k * (x - start_m)), 0.0)
        return z, g, np.zeros_like(z)
    t = straight(start_m + length_m, name=f"sine road {amplitude_mm:g} mm / {wavelength_m:g} m ({phase}-phase)",
                 speed=speed, road=f)
    t.info = {"rig": "sine_road", "amplitude_mm": amplitude_mm, "wavelength_m": wavelength_m, "phase": phase}
    return t


def roughness(track: Track, iso_class: str = "A", seed: int = 1, n_waves: int = 200) -> Track:
    """Add an ISO 8608 random road (classes A–D: G_d(n0) = 16, 64, 256, 1024 × 1e-6 m³, waviness 2) as a sum of
    sinusoids along x, independent left and right tracks; deterministic for a seed."""
    Gd = {"A": 16e-6, "B": 64e-6, "C": 256e-6, "D": 1024e-6}[iso_class.upper()]
    rng = np.random.default_rng(seed)
    n0 = 0.1
    nn = np.geomspace(0.011, 2.83, n_waves)            # spatial frequency (cycles/m)
    dn = np.gradient(nn)
    amp = np.sqrt(2 * Gd * (nn / n0) ** -2.0 * dn)
    ph = rng.uniform(0, 2 * math.pi, (2, n_waves))
    base = track.road

    def f(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        side = (y < 0).astype(int)
        arg = 2 * math.pi * np.outer(x, nn) + ph[side]
        z = (amp * np.sin(arg)).sum(1)
        g = (amp * 2 * math.pi * nn * np.cos(arg)).sum(1)
        if base is not None:
            z0, g0, h0 = base(x, y)
            return z + z0, g + g0, h0
        return z, g, np.zeros_like(z)
    track.road = f
    track.info = {**track.info, "roughness": f"ISO 8608 class {iso_class.upper()}, seed {seed}"}
    return track
