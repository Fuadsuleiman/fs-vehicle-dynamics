"""Steering outputs of a symmetric front axle (s04 "Rack travel to wheel angle, and steering ratio",
"Ackermann percentage: our definition"; s02 "Instant axis and screw axis" for the instant steer axis).

Rack travel s is positive toward +Y (s04). The left wheel is the template at rack +s; the right wheel is the
template at rack −s, mirrored, so δ_R(s) = −δ_T(−s) = toe_T(−s) (s01: δ_R = −δ(mirrored left)). Steer
angles are yaw sense, left turn positive, in degrees.

Ackermann % (s04 rule adopted): inner wheel = the one on the inside of the turn (sign of δ_L + δ_R, so an
anti-Ackermann axle reads negative); δ_o,ideal = atan2(L sin δ_i,
L cos δ_i + T sin δ_i) with T = distance between the two steer-axis ground points at the current steer and L
the wheelbase; %Ack = 100 (δ_i − δ_o)/(δ_i − δ_o,ideal) in magnitudes, reported only for |δ_i| ≥ 1°. The
angles are measured from the straight-ahead position (s04: δ minus its value at zero rack), so static toe
does not count as Ackermann; ``ackermann_pct_absolute`` keeps the static toe in (it biases small-lock values).

Steering ratio (s04, J670e 9.4.6): G = (360/c)/(dδ_m/ds) in deg/deg with c the rack travel per pinion
revolution (mm/rev) and dδ_m/ds from the exact rack column of the velocity solution, wheel-centre heights
held (rigid system, no roll). Per-wheel ratios use dδ_L/ds and dδ_R/ds.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from suspkin.model.corner import CornerModel
from suspkin.outputs.instant import ScrewAxis, screw_axis
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.outputs.side import M
from suspkin.status import Status

DEG = 180.0 / math.pi


def ideal_outer_angle(delta_inner: float, track: float, wheelbase: float) -> float:
    """Ideal (100 % Ackermann) outer angle for an inner angle (rad, magnitude): cot δ_o − cot δ_i = T/L,
    written as atan2(L sin δ_i, L cos δ_i + T sin δ_i) (s04)."""
    return math.atan2(wheelbase * math.sin(delta_inner), wheelbase * math.cos(delta_inner) + track
                      * math.sin(delta_inner))


def ackermann_percent(delta_left: float, delta_right: float, track: float, wheelbase: float) -> float:
    """s04 %Ackermann from the two yaw-sense steer angles (rad, left turn positive).

    The inner wheel is the one on the inside of the turn: the left wheel when the mean steer ½(δ_L + δ_R)
    is positive (left turn), the right wheel otherwise (s04 "the left wheel is inner" for a left turn). Both
    angles are then taken in the turn's sense, so 100 % = Ackermann, 0 = parallel steer and a negative value
    = anti-Ackermann (outer wheel steers more; Dixon f_A < 0). NaN below 1° inner angle (0/0 limit) or when
    the turn direction is undefined (δ_L + δ_R = 0)."""
    turn = math.copysign(1.0, delta_left + delta_right) if delta_left + delta_right != 0.0 else 0.0
    if turn == 0.0:
        return math.nan
    di, do = (delta_left, delta_right) if turn > 0 else (delta_right, delta_left)
    di, do = turn * di, turn * do
    if di < math.radians(1.0):
        return math.nan
    return 100.0 * (di - do) / (di - ideal_outer_angle(di, track, wheelbase))


@dataclass(frozen=True)
class SteerState:
    """Front-axle steer state at rack travel s (mm) and wheel-centre bump (mm, both wheels)."""

    rack_mm: float
    heave_mm: float
    delta_left_deg: float
    delta_right_deg: float
    delta_mean_deg: float
    toe_left_deg: float
    toe_right_deg: float
    ddelta_left_per_mm: float          # dδ_L/ds, deg per mm of rack
    ddelta_right_per_mm: float
    ackermann_pct: float               # from straight-ahead (static toe removed)
    ackermann_pct_absolute: float      # with the static toe included
    steer_axis_track_mm: float         # T of the cot law: distance between steer-axis ground points
    steering_ratio: float              # G = (360/c)/(dδ_m/ds), deg/deg (NaN without c)
    steering_ratio_left: float
    steering_ratio_right: float
    camber_left_deg: float
    camber_right_deg: float
    status: Status


def steer_state(model: CornerModel, rack: float, heave: float = 0.0, wheelbase: float | None = None,
                c_factor: float | None = None, poses: tuple[Pose, Pose] | None = None) -> SteerState:
    """Solve the left template at rack +``rack`` and the mirrored right at −``rack`` (both at ``heave``; a model
    without the wheel_centre_z driver holds its other driver at design) and
    return wheel angles, Ackermann % (needs ``wheelbase`` mm) and steering ratio (needs ``c_factor`` mm/rev).
    ``poses`` may pass already-solved (left, right-template) poses."""
    if "rack_travel" not in model.drivers:
        raise ValueError("steer outputs need a corner with a rack (rack_travel driver)")
    def travel(r: float) -> dict[str, float]:
        t = {"rack_travel": r}
        if "wheel_centre_z" in model.drivers:
            t["wheel_centre_z"] = heave
        elif heave:
            raise ValueError("heave needs the wheel_centre_z driver; the other driver is held at design")
        return t

    pl, pr = poses or (solve_pose(model, **travel(rack)), solve_pose(model, **travel(-rack)))
    if not (pl.ok and pr.ok):
        nan = math.nan
        return SteerState(rack, heave, *([nan] * 15), pl.status if not pl.ok else pr.status)
    wl, wr = pl.wheel("rack_travel"), pr.wheel("rack_travel")
    dl, dr = -wl.toe_deg, wr.toe_deg                       # yaw sense: δ_L = −toe_T(s), δ_R = toe_T(−s)
    ddl = -wl.rates["toe_per_mm"]
    ddr = -wr.rates["toe_per_mm"]                           # d/ds toe_T(−s) = −toe_T′(−s)
    G_L, G_R = wl.steer_axis_ground_point, M @ wr.steer_axis_ground_point
    T = float(np.linalg.norm((G_L - G_R)[:2]))
    ack = acka = math.nan
    if wheelbase is not None:
        p0 = solve_pose(model, pl.q, **travel(0.0))
        d0 = -p0.wheel().toe_deg if p0.ok else math.nan          # δ_L at zero rack; δ_R0 = −δ_L0 (mirror)
        ack = ackermann_percent(math.radians(dl - d0), math.radians(dr + d0), T, wheelbase)
        acka = ackermann_percent(math.radians(dl), math.radians(dr), T, wheelbase)
    k = math.nan if c_factor is None else 360.0 / c_factor
    dm = 0.5 * (ddl + ddr)
    return SteerState(rack, heave, dl, dr, 0.5 * (dl + dr), wl.toe_deg, wr.toe_deg, ddl, ddr, ack, acka, T,
                      k / dm, k / ddl, k / ddr, wl.camber_deg, wr.camber_deg, Status.OK)


def instant_steer_axis(pose: Pose) -> tuple[ScrewAxis, float, float]:
    """Instant steer axis (s02): the screw axis of the rack twist with the bump driver held, plus its caster
    and KPI (deg, s02 projected definitions, axis oriented upward). The held driver is the model's bump
    driver (wheel-centre or contact-point height), which the caller states."""
    S = pose.model.system
    from suspkin.outputs.rigid import upright_twist

    tw = upright_twist(S.state(pose.q), S.velocity_state(pose.qd["rack_travel"]))
    ax = screw_axis(tw)
    e = ax.direction if ax.direction[2] >= 0 else -ax.direction
    return ax, math.atan2(-e[0], e[2]) * DEG, math.atan2(-e[1], e[2]) * DEG
