"""Instant centres, swing-arm slopes, instant screw axis and anti-geometry (s02 "Instant centres in front
and side view", "Instant axis and screw axis"; s03 "Per-wheel front-view instant centre", "Pitch centre",
"Anti-dive, anti-rise, anti-lift, anti-squat").

All from the upright twist (ω, v) per unit wheel-centre bump z_W, left-wheel template, body frame. The
contact point is the disc point P; its velocity is that of the upright-fixed point at P (s01).

FVIC, plane x = X_P (Δx = 0), homogeneous (Y_E ω_x, Z_E ω_x, ω_x):
    (Y_P ω_x − v_z,  Z_P ω_x + v_y,  ω_x)
SVIC, plane y = Y_P (Δy = 0), homogeneous (X_E ω_y, Z_E ω_y, ω_y):
    (X_P ω_y + v_z,  Z_P ω_y − v_x,  ω_y)
A centre is reported "at infinity" when its distance from P, |v|/|ω|, exceeds ``INFINITY_MM`` (1e5 mm);
the slopes v_y/v_z (swing arm, ε_BScd,Y) and v_x/v_z (pitch arm) stay finite in that case (D14 in
docs/theory_deviations.md explains the threshold).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from suspkin.outputs.rigid import Twist

Arr = NDArray[np.float64]

#: instant-centre distance (mm) beyond which a centre is flagged at infinity (D14)
INFINITY_MM = 1.0e5


@dataclass(frozen=True)
class InstantCentre:
    """A planar instant centre in homogeneous form ``h = (u·w, z·w, w)``; ``point`` = (u, z) when finite.
    ``u`` is Y for the FVIC and X for the SVIC (mm). ``direction`` is the unit direction when at infinity."""

    h: Arr
    at_infinity: bool
    point: Arr | None
    direction: Arr | None
    distance_mm: float


def _centre(h: Arr, base: Arr) -> InstantCentre:
    w = float(h[2])
    pt = None if w == 0.0 else h[:2] / w
    dist = math.inf if pt is None else float(np.linalg.norm(pt - base))
    inf = dist > INFINITY_MM
    d = h[:2] - w * base
    nd = float(np.linalg.norm(d))
    return InstantCentre(h=h, at_infinity=inf, point=None if inf else pt,
                         direction=(d / nd if nd > 0 else None) if inf else None, distance_mm=dist)


def fvic(P: Arr, vP: Arr, omega: Arr) -> InstantCentre:
    """Front-view instant centre in the plane x = X_P (s02/s03): Y_E = Y_P − v_z/ω_x, Z_E = Z_P + v_y/ω_x."""
    h = np.array([P[1] * omega[0] - vP[2], P[2] * omega[0] + vP[1], omega[0]])
    return _centre(h, P[[1, 2]])


def svic(P: Arr, vP: Arr, omega: Arr) -> InstantCentre:
    """Side-view instant centre in the plane y = Y_P (s02/s03): X_E = X_P + v_z/ω_y, Z_E = Z_P − v_x/ω_y."""
    h = np.array([P[0] * omega[1] + vP[2], P[2] * omega[1] - vP[0], omega[1]])
    return _centre(h, P[[0, 2]])


@dataclass(frozen=True)
class ScrewAxis:
    """Instant screw axis (s02, Knapczyk eqs 7-8): direction ê = ω/|ω|, nearest point to the reference
    point, pitch p = ω·v/ω·ω (mm/rad). For |ω| ≈ 0 (pure translation) ``translation`` is True and
    ``direction`` = v/|v|."""

    direction: Arr
    point: Arr | None
    pitch_mm_per_rad: float
    translation: bool


def screw_axis(tw: Twist, ref: Arr | None = None) -> ScrewAxis:
    """Instant screw axis of the twist referred to ``ref`` (default: the twist's reference point, WC):
    r = C + ω × v_C/(ω·ω), p = ω·v_C/(ω·ω) (s02 "Instant axis and screw axis")."""
    C = tw.ref if ref is None else ref
    v = tw.velocity_at(C)
    w = tw.omega
    ww = float(w @ w)
    if ww * INFINITY_MM ** 2 < float(v @ v):
        return ScrewAxis(v / np.linalg.norm(v), None, math.inf, True)
    return ScrewAxis(w / math.sqrt(ww), C + np.cross(w, v) / ww, float(w @ v) / ww, False)


@dataclass(frozen=True)
class AntiConfig:
    """Inputs for the anti percentages (s03). Lengths mm; fractions are the front share of the brake force
    (``brake_front_fraction``, p) and of the tractive force (``drive_front_fraction``, t). None = unknown:
    the percentage is then NaN and only the per-axle "full share" value (fraction = 1) is reported.
    ``brakes`` and ``drive``: 'outboard' (torque reacted in the upright: calipers on the upright, hub
    motors), 'inboard' (torque to the body through a shaft) or 'solid_axle' (reacted in the axle housing);
    ``drive`` may also be 'none' for an undriven axle (s03 "Which point the force line starts from")."""

    cg_height_mm: float
    wheelbase_mm: float
    brake_front_fraction: float | None = None
    drive_front_fraction: float | None = None
    brakes: dict[str, str] = field(default_factory=lambda: {"front": "outboard", "rear": "outboard"})
    drive: dict[str, str] = field(default_factory=lambda: {"front": "none", "rear": "outboard"})


def _force_point(layout: str) -> str:
    """'contact' (θ_g) or 'centre' (θ_c) per the s03 layout table."""
    if layout in ("outboard", "solid_axle", "hub_motor"):
        return "contact"
    if layout == "inboard":
        return "centre"
    raise ValueError(f"unknown brake/drive layout '{layout}' (outboard | inboard | solid_axle | none)")


@dataclass(frozen=True)
class AntiOutputs:
    """Anti percentages of one axle (s03): 100 = links react all the load transfer. ``braking_pct`` is
    anti-dive (front) or anti-rise (rear); ``driving_pct`` is anti-lift (front) or anti-squat (rear).
    ``*_full_share_pct`` assume this axle takes the whole force (fraction = 1). tan θ_g (contact point) and
    tan θ_c (wheel centre) are s_a·v_x/v_z (s_a = +1 front, −1 rear)."""

    axle: str
    tan_theta_contact: float
    tan_theta_centre: float
    braking_point: str
    driving_point: str
    braking_full_share_pct: float
    driving_full_share_pct: float
    braking_pct: float
    driving_pct: float
    assumptions: tuple[str, ...]


def anti_outputs(axle: str, vP: Arr, vC: Arr, cfg: AntiConfig) -> AntiOutputs:
    """Anti-dive / anti-rise / anti-lift / anti-squat of one axle from the contact-point and wheel-centre
    velocities per unit bump (s03 table: % = 100 × share × tan θ × L/H, tan-ratio form, the reference's
    standard; Blundell's angle-ratio form is not used)."""
    sa = 1.0 if axle == "front" else -1.0
    tg = sa * float(vP[0]) / float(vP[2])
    tc = sa * float(vC[0]) / float(vC[2])
    k = 100.0 * cfg.wheelbase_mm / cfg.cg_height_mm
    bp = _force_point(cfg.brakes[axle])
    dlay = cfg.drive[axle]
    dp = "none" if dlay == "none" else _force_point(dlay)
    tb = tg if bp == "contact" else tc
    td = math.nan if dp == "none" else (tg if dp == "contact" else tc)
    p, t = cfg.brake_front_fraction, cfg.drive_front_fraction
    pshare = None if p is None else (p if axle == "front" else 1.0 - p)
    tshare = None if t is None else (t if axle == "front" else 1.0 - t)
    where = {"contact": "contact point", "centre": "wheel centre"}
    notes = (f"brakes {cfg.brakes[axle]} -> force line from the {where[bp]}",
             f"drive {dlay}" + ("" if dp == "none" else f" -> force line from the "
                                f"{'contact point' if dp == 'contact' else 'wheel centre'}"),
             f"H = {cfg.cg_height_mm:g} mm, L = {cfg.wheelbase_mm:g} mm, brake front share "
             f"{'unknown' if p is None else p}, drive front share {'unknown' if t is None else t}")
    return AntiOutputs(axle=axle, tan_theta_contact=tg, tan_theta_centre=tc, braking_point=bp, driving_point=dp,
                       braking_full_share_pct=k * tb, driving_full_share_pct=k * td,
                       braking_pct=math.nan if pshare is None else k * pshare * tb,
                       driving_pct=math.nan if (tshare is None or dp == "none") else k * tshare * td,
                       assumptions=notes)
