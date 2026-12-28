"""Steering lock: wheel angles over the rack travel, Ackermann at lock, the turning radius and how far the linkage
is from going over centre (s04).

Everything here is ``steer_state`` (the exact left template at +s and −s) evaluated over the rack travel, so the
definitions are the steering outputs' own: yaw-sense wheel angles measured from straight ahead (static toe removed),
the inner wheel is the one on the inside of the turn, %Ackermann by the s04 rule with the steer-axis ground track.

Turning radius. With more or less than 100 % Ackermann the two front wheels do not point at one turn centre, so a
radius depends on which wheel is asked. Reported, at a rack travel s with wheelbase L and front track T (contact
points):

* ``radius_outer_m`` = L / sin δ_o: the path of the outer front wheel, the usual "turning radius" and the largest
  circle the car sweeps with its wheels; ``circle_kerb_m`` = 2 (L / sin δ_o + w/2) is the kerb-to-kerb turning circle
  for a tyre of section width w;
* ``radius_inner_m`` = L / sin δ_i: the path of the inner front wheel;
* ``radius_rear_axle_outer_m`` = L / tan δ_o − T/2 and ``radius_rear_axle_inner_m`` = L / tan δ_i + T/2: the centre
  of the rear axle as each front wheel would have it (equal at 100 % Ackermann; their difference is the tyre scrub
  the geometry asks for).

Over centre. Past some rack travel a steering linkage reaches its toggle (the tie rod in line with the steering arm
in plan): the wheel then stops answering the rack and can snap through. ``over_centre_rack_mm`` is the last rack travel
that still solves, searched outward from the stated lock in ``step`` mm steps to ``search_factor`` times the lock, and
``over_centre_margin_mm`` what is left beyond the lock. None means the linkage solved over the whole search.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

from suspkin.model.corner import CornerModel
from suspkin.outputs.steering import SteerState, steer_state

#: rack travel each way taken when a car states none (the tool default the app's slider uses)
DEFAULT_RACK_MM = 30.0


@dataclass(frozen=True)
class LockRow:
    """One rack travel: angles in degrees (magnitudes, from straight ahead), radii in metres."""

    rack_mm: float
    ok: bool
    inner_deg: float = math.nan
    outer_deg: float = math.nan
    left_deg: float = math.nan            # yaw sense, left turn +, static toe removed
    right_deg: float = math.nan
    ackermann_pct: float = math.nan
    radius_outer_m: float = math.nan
    radius_inner_m: float = math.nan
    radius_rear_axle_outer_m: float = math.nan
    radius_rear_axle_inner_m: float = math.nan
    circle_kerb_m: float = math.nan
    status: str = "OK"


@dataclass
class LockAnalysis:
    """``lock_analysis`` result (units in the names)."""

    rack_travel_mm: float
    rack_source: str
    wheelbase_mm: float
    track_mm: float
    steer_axis_track_mm: float
    static_toe_deg: float
    on_centre_deg_per_mm: float           # mean road-wheel angle per mm of rack at straight ahead
    steering_ratio: float                 # steering wheel deg per road-wheel deg (NaN without a C-factor)
    lock_to_lock_turns: float             # steering wheel turns, lock to lock (NaN without a C-factor)
    full: LockRow                         # the last rack travel that solves, at most the stated lock
    rows: list[LockRow] = field(default_factory=list)
    over_centre_rack_mm: float | None = None
    over_centre_margin_mm: float | None = None
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _row(st: SteerState, d0: float, L: float, T: float, tyre_width: float | None) -> LockRow:
    """A lock row from a solved steer state at rack +s (``d0``: δ_L at zero rack, the static toe in yaw sense)."""
    if st.status.name != "OK":
        return LockRow(st.rack_mm, False, status=st.status.value)
    dl, dr = st.delta_left_deg - d0, st.delta_right_deg + d0
    turn = dl + dr
    if abs(turn) < 1e-9:
        return LockRow(st.rack_mm, True, 0.0, 0.0, dl, dr)
    sgn = math.copysign(1.0, turn)
    di, do = (sgn * dl, sgn * dr) if sgn > 0 else (sgn * dr, sgn * dl)
    ri = math.radians(di)
    ro = math.radians(do)

    def over_sin(a: float) -> float:
        return L / math.sin(a) / 1e3 if a > 1e-6 else math.inf

    def over_tan(a: float) -> float:
        return L / math.tan(a) if a > 1e-6 else math.inf

    r_out = over_sin(ro)
    kerb = 2.0 * (r_out + 0.5 * (tyre_width or 0.0) / 1e3) if math.isfinite(r_out) else math.inf
    return LockRow(st.rack_mm, True, di, do, dl, dr, st.ackermann_pct, r_out, over_sin(ri),
                   (over_tan(ro) - 0.5 * T) / 1e3, (over_tan(ri) + 0.5 * T) / 1e3, kerb)


def lock_analysis(model: CornerModel, wheelbase: float, track: float, rack_travel: float | None = None,
                  c_factor: float | None = None, tyre_width: float | None = None, heave: float = 0.0, n: int = 10,
                  step: float = 0.5, search_factor: float = 2.0) -> LockAnalysis:
    """Lock table of a rack-steered front corner (module docstring). ``rack_travel`` mm each way (None: the tool
    default, said in the notes), ``wheelbase`` and ``track`` (contact points) in mm, ``c_factor`` mm of rack per
    steering wheel turn, ``tyre_width`` mm for the kerb-to-kerb circle."""
    if "rack_travel" not in model.drivers:
        raise ValueError("the lock analysis needs a corner with a rack (rack_travel driver)")
    notes: list[str] = []
    src = "car"
    if rack_travel is None or not math.isfinite(float(rack_travel)) or float(rack_travel) <= 0:
        rack_travel, src = DEFAULT_RACK_MM, "assumed"
        notes.append(f"no rack travel is given for this car: {DEFAULT_RACK_MM:g} mm each way is assumed. Type the "
                     "real travel in Car data or on the workbook's Setup sheet (Front rack travel each way).")
    s_max = float(rack_travel)
    s0 = steer_state(model, 0.0, heave, wheelbase, c_factor)
    if s0.status.name != "OK":
        raise ValueError(f"the corner does not solve at zero rack ({s0.status.value})")
    d0 = s0.delta_left_deg
    rows: list[LockRow] = []
    last_ok = 0.0
    for i in range(1, n + 1):
        s = s_max * i / n
        r = _row(steer_state(model, s, heave, wheelbase, c_factor), d0, wheelbase, track, tyre_width)
        rows.append(r)
        if r.ok:
            last_ok = s
    full = next((r for r in reversed(rows) if r.ok), LockRow(0.0, False))
    over: float | None = None
    margin: float | None = None
    if last_ok < s_max - 1e-9:
        # the stated lock is past the toggle: refine the last rack travel that solves
        lo, hi = last_ok, min(last_ok + s_max / n, s_max)
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if steer_state(model, mid, heave, wheelbase, c_factor).status.name == "OK":
                lo = mid
            else:
                hi = mid
        over, margin = lo, lo - s_max
        full = _row(steer_state(model, lo, heave, wheelbase, c_factor), d0, wheelbase, track, tyre_width)
        notes.append(f"the linkage goes over centre at {lo:.1f} mm of rack, before the stated {s_max:g} mm: the lock "
                     f"values are at {lo:.1f} mm. Shorten the rack travel or move the outer tie-rod point.")
    else:
        s = s_max
        while s + step <= s_max * search_factor + 1e-9:
            s += step
            if steer_state(model, s, heave, wheelbase, c_factor).status.name != "OK":
                lo, hi = s - step, s
                for _ in range(8):
                    mid = 0.5 * (lo + hi)
                    if steer_state(model, mid, heave, wheelbase, c_factor).status.name == "OK":
                        lo = mid
                    else:
                        hi = mid
                over, margin = lo, lo - s_max
                break
        if margin is not None and margin < 0.15 * s_max:
            notes.append(f"only {margin:.1f} mm of rack is left before the linkage goes over centre "
                         f"({over:.1f} mm): the rack needs a hard stop at {s_max:g} mm.")
    rate = 0.5 * (s0.ddelta_left_per_mm + s0.ddelta_right_per_mm)
    ratio = s0.steering_ratio
    turns = math.nan
    if c_factor is not None and c_factor > 0:
        turns = 2.0 * (full.rack_mm if full.ok else s_max) / float(c_factor)
    return LockAnalysis(s_max, src, float(wheelbase), float(track), float(s0.steer_axis_track_mm),
                        float(s0.toe_left_deg), abs(float(rate)), abs(float(ratio)) if math.isfinite(ratio) else math.nan,
                        turns, full, rows, over, margin, notes)


__all__ = ["DEFAULT_RACK_MM", "LockAnalysis", "LockRow", "lock_analysis"]
