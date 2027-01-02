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
from typing import Any, Mapping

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
    #: the layout in words, for findings and outputs (``anti_config_from_vehicle`` fills it)
    layout: str = ""

    def layout_text(self) -> str:
        """The brake and drive layout in words (stated by every anti finding)."""
        if self.layout:
            return self.layout
        driven = [ax for ax in ("front", "rear") if self.drive.get(ax, "none") != "none"]
        return (f"brakes {self.brakes['front']} front, {self.brakes['rear']} rear; drive "
                + (", ".join(f"{ax} {self.drive[ax]}" for ax in driven) if driven else "none"))


#: torque-reaction layouts of the vehicle data, the load cases' vocabulary (``brake_reaction`` / ``drive_reaction``):
#: 'outboard' (reacted in the upright: calipers on the upright, hub motors) or 'inboard' (through a shaft to the body)
REACTIONS = ("outboard", "inboard")
#: driven axles of the vehicle data's ``drive`` key
DRIVE_AXLES = {"rear": ("rear",), "front": ("front",), "awd": ("front", "rear"), "4wd": ("front", "rear"),
               "none": ()}


def _unwrap(v: Any) -> Any:
    return v.get("value") if isinstance(v, Mapping) and "value" in v else v


def _reaction(v: Any, key: str) -> tuple[dict[str, str], bool]:
    """{front, rear} -> outboard | inboard from a mapping (or one word for both axles); (value, given)."""
    v = _unwrap(v)
    if v is None:
        return {"front": "outboard", "rear": "outboard"}, False
    if isinstance(v, str):
        v = {"front": v, "rear": v}
    if not isinstance(v, Mapping):
        raise ValueError(f"vehicle.{key} must be {{front: outboard|inboard, rear: outboard|inboard}}, got {v!r}")
    out = {"front": "outboard", "rear": "outboard"}
    for ax, x in v.items():
        if ax not in ("front", "rear") or str(x) not in REACTIONS:
            raise ValueError(f"vehicle.{key}.{ax}: '{x}' must be one of {REACTIONS} (axles front, rear)")
        out[str(ax)] = str(x)
    return out, True


def _fraction(v: Any, key: str) -> float | None:
    v = _unwrap(v)
    if v is None or (isinstance(v, str) and v == "ideal"):
        return None
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"vehicle.{key} must be a number between 0 and 1, got {v!r}") from exc
    if not (math.isfinite(x) and 0.0 <= x <= 1.0):
        raise ValueError(f"vehicle.{key} must be a number between 0 and 1, got {v!r}")
    return x


def anti_config_from_vehicle(vehicle: Mapping[str, Any] | None, cg_height_mm: float | None = None,
                             wheelbase_mm: float | None = None) -> "AntiConfig | None":
    """The ``AntiConfig`` a vehicle-data block describes (a hardpoint file's ``vehicle``, a project's ``vehicle`` or
    the two merged; bare values or ``{value: ...}``): CG height and wheelbase (the arguments win), the brake and drive
    layout in the load cases' vocabulary ``brake_reaction`` / ``drive_reaction`` ({front, rear}: outboard | inboard),
    the driven axles ``drive`` (rear | front | awd | 4wd | none, default rear), ``brake_front_fraction`` (None or
    'ideal' = unknown: only the full-share values) and ``drive_front_fraction`` (default from a stated ``drive``:
    rear 0, front 1, otherwise unknown). With none of the layout keys the layout is the phase 1b default (outboard brakes,
    rear hub motors), stated as such in ``layout``. None when the CG height or the wheelbase is unknown."""
    v = dict(vehicle or {})
    H = cg_height_mm if cg_height_mm is not None else _unwrap(v.get("cg_height_mm"))
    L = wheelbase_mm if wheelbase_mm is not None else _unwrap(v.get("wheelbase_mm"))
    try:
        H, L = float(H), float(L)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(H) and math.isfinite(L) and H > 0 and L > 0):
        return None
    brakes, bgiven = _reaction(v.get("brake_reaction"), "brake_reaction")
    react, rgiven = _reaction(v.get("drive_reaction"), "drive_reaction")
    dkey = _unwrap(v.get("drive"))
    if not (dkey is None or isinstance(dkey, str)):
        dkey = None                       # an axle file's drive description ({type: live_axle, ...}): no axle named
    agiven = dkey is not None
    dkey = "rear" if dkey is None else str(dkey).lower()
    if dkey not in DRIVE_AXLES:
        raise ValueError(f"vehicle.drive must be one of {sorted(DRIVE_AXLES)}, got {dkey!r}")
    driven = DRIVE_AXLES[dkey]
    drive = {ax: (react[ax] if ax in driven else "none") for ax in ("front", "rear")}
    p = _fraction(v.get("brake_front_fraction"), "brake_front_fraction")
    t = _fraction(v.get("drive_front_fraction"), "drive_front_fraction")
    if t is None and agiven:              # a stated two-wheel drive fixes the drive split
        t = {"rear": 0.0, "front": 1.0}.get(dkey)
    text = f"brakes {brakes['front']} front, {brakes['rear']} rear" + ("" if bgiven else " (not given: default)")
    text += "; drive " + (", ".join(f"{ax} {drive[ax]}" for ax in driven) if driven else "none")
    if not agiven:
        text += " (driven axle not given: rear, the default)"
    if driven and not rgiven:
        text += " (drive_reaction not given: outboard = hub motors, the default)"
    return AntiConfig(H, L, p, t, brakes, drive, layout=text)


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
