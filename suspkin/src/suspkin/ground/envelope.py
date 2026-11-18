"""The worst-case ground clearance from the travel limits (geometric envelope) and its checks (docs/clearance.md).

Each condition puts every corner at a wheel-centre travel taken from the car's travel limits (``suspkin.travel``: the
damper fully compressed or extended, the linkage's limit, or the design travel set in the project; the preset's when
the car's are not known, said), and the body is placed on the ground under the four tyres exactly
(``geometry.CarGeometry.support_pose``). Conditions (b = the axle's full bump, r = its full rebound, 0 static):

=================  ==================================================================  =====  =====  =====  =====
id                 condition                                                           FL     FR     RL     RR
=================  ==================================================================  =====  =====  =====  =====
static             static, with the driver                                             0      0      0      0
dive               full dive: both front wheels at full bump, the rear static          b      b      0      0
dive_rebound       full dive with the rear at full rebound                             b      b      r      r
squat              full squat: the rear at full bump, the front at full rebound        r      r      b      b
roll_right         full roll, right side down (a left turn)                            r      b      r      b
roll_left          full roll, left side down (a right turn)                            b      r      b      r
roll_dive_right    roll plus dive, right side down: dive with rear rebound plus roll   0      b      r      0
roll_dive_left     roll plus dive, left side down                                      b      0      0      r
heave_bump         full heave: all four wheels at full bump                            b      b      b      b
heave_rebound      full rebound: all four wheels at full rebound                       r      r      r      r
any                the lowest of the 16 combinations of each corner's two limits       -      -      -      -
=================  ==================================================================  =====  =====  =====  =====

Roll plus dive is the superposition of the two, each corner clipped to its limit: the outer front corner bumps in
both (full bump), the inner rear rebounds in both (full rebound), the other two cancel (static).

Checks (``checks``), with the FS Rules 2026 numbers (FSUK applies them with its supplementary rules: users check
their competition's current rules):

* a point at or below the ground in any condition: red (T2.2.2 for an aero device: it must not touch the track);
* a point above the ground but within the margin (default 5 mm): amber;
* a static clearance below 30 mm: red (T2.2.1, with the driver);
* an aero point above its T8.2.1 height limit at static or at full rebound: red; within the margin below it: amber.
  250 mm in front of the front axle and outboard of the front tyre's inboard point, else 500 mm forward of the head
  restraint and 1.1 m behind it (with the head restraint's station not given, a point behind the front axle is held
  to 1.1 m and that is said). T8.2.4: with or without the driver and in any suspension setup;
* each axle's wheel travel from the travel source: at least 50 mm, of it at least 25 mm jounce (T2.5.1, with the driver
  seated): red below; amber (and said) when the travel is the preset's, not the car's.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.constants import G_STANDARD
from suspkin.ground import spec as S
from suspkin.ground.cardata import ClearanceCarData
from suspkin.ground.geometry import AXLE, CORNERS, CarGeometry, SupportPose

#: (id, label, per-corner state: b bump, r rebound, 0 static)
CONDITIONS: list[tuple[str, str, str]] = [
    ("static", "Static, with the driver", "0000"),
    ("dive", "Full dive (front at full bump, rear static)", "bb00"),
    ("dive_rebound", "Full dive with the rear at full rebound", "bbrr"),
    ("squat", "Full squat (rear at full bump, front at full rebound)", "rrbb"),
    ("roll_right", "Full roll, right side down (left turn)", "rbrb"),
    ("roll_left", "Full roll, left side down (right turn)", "brbr"),
    ("roll_dive_right", "Roll plus dive, right side down", "0br0"),
    ("roll_dive_left", "Roll plus dive, left side down", "b00r"),
    ("heave_bump", "Full heave (all four at full bump)", "bbbb"),
    ("heave_rebound", "Full rebound (all four at full rebound)", "rrrr"),
]
COND_LABEL = {c[0]: c[1] for c in CONDITIONS} | {"any": "Any combination of the travel limits"}
STATE_WORD = {"b": "full bump", "r": "full rebound", "0": "static"}
#: the default tyre width (mm) for T8.2.1's "front tyre's inboard point" when the wheel spec gives none
TYRE_WIDTH_DEFAULT = 200.0


@dataclass
class Envelope:
    """The envelope: per point and condition the height above the ground (mm), each condition's pose, the per-point
    minimum and the condition that sets it, the checks, the travel used and the notes."""

    points: list[S.ClearancePoint]
    heights: dict[str, dict[str, float]]          # point id -> condition id -> mm
    poses: dict[str, SupportPose]
    any_combo: dict[str, str]                      # point id -> the 16-combination state that sets 'any'
    static: dict[str, float]
    travel: dict[str, dict[str, Any]]
    checks: list[dict[str, Any]] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    tyre: dict[str, Any] = field(default_factory=dict)
    margin_mm: float = S.MARGIN_MM

    def minimum(self, pid: str) -> tuple[float, str]:
        """(lowest height, the condition that sets it) of a point."""
        h = self.heights.get(pid) or {}
        if not h:
            return math.nan, ""
        k = min(h, key=lambda c: h[c] if math.isfinite(h[c]) else math.inf)
        return h[k], k

    def overall(self) -> dict[str, Any] | None:
        """The lowest point over every condition: {point, name, condition, label, mm}."""
        best = None
        for p in self.points:
            v, c = self.minimum(p.id)
            if math.isfinite(v) and (best is None or v < best["mm"]):
                best = {"point": p.id, "name": p.name, "condition": c, "label": COND_LABEL.get(c, c), "mm": v,
                        "combo": self.any_combo.get(p.id) if c == "any" else None}
        return best


def _travel_of(t: Mapping[str, Any]) -> tuple[float, float, str, str]:
    """(bump mm, rebound mm, bump source text, rebound source text) of an axle's travel dict."""
    lo, hi = t.get("design_range") or t.get("range") or (-25.0, 25.0)
    b = t.get("design_bump") or {}
    r = t.get("design_rebound") or {}
    return float(hi), float(-lo), str(b.get("text", "")), str(r.get("text", ""))


def corner_travel(state: str, limits: Mapping[str, tuple[float, float]]) -> dict[str, float]:
    """Per-corner wheel travel (mm, bump +) of a state string ('bbrr': FL FR RL RR)."""
    out = {}
    for k, ch in zip(CORNERS, state):
        b, r = limits[AXLE[k]]
        out[k] = b if ch == "b" else -r if ch == "r" else 0.0
    return out


def tyre_widths(vm: Any) -> dict[str, tuple[float, str]]:
    """Per axle the tyre's section width (mm) and its source: the wheel spec's tyre block, the rim preset's tyre, else
    the assumed 200 mm. (A tyre property file is not read here.)"""
    from suspkin.library import preset as _preset
    out: dict[str, tuple[float, str]] = {}
    for ax, nm in (("front", "FL"), ("rear", "RL")):
        hp = vm.corners[nm].model.hardpoints
        spec = dict(getattr(hp, "wheel_spec", None) or {})
        w, src = None, ""
        ty = spec.get("tyre") if isinstance(spec.get("tyre"), Mapping) else {}
        for k in ("section_width_mm", "width_mm"):
            if ty.get(k):
                w, src = float(ty[k]), "wheel spec tyre"
                break
        if w is None and spec.get("rim_preset"):
            try:
                t = dict(_preset("rims", str(spec["rim_preset"]))).get("tyre") or {}
                if t.get("width_mm"):
                    w, src = float(t["width_mm"]), f"rim preset {spec['rim_preset']}"
            except Exception:  # noqa: BLE001 - an unknown preset: the assumed width
                pass
        out[ax] = (w, src) if w is not None else (TYRE_WIDTH_DEFAULT, "assumed")
    return out


def wheel_kt(vm: Any) -> float | None:
    """The tyre vertical stiffness of the wheel spec's tyre block or rim preset (N/mm), else None."""
    from suspkin.library import preset as _preset
    hp = vm.corners["FL"].model.hardpoints
    spec = dict(getattr(hp, "wheel_spec", None) or {})
    ty = spec.get("tyre") if isinstance(spec.get("tyre"), Mapping) else {}
    if ty.get("vertical_stiffness_N_per_mm"):
        return float(ty["vertical_stiffness_N_per_mm"])
    if spec.get("rim_preset"):
        try:
            t = dict(_preset("rims", str(spec["rim_preset"]))).get("tyre") or {}
            if t.get("vertical_stiffness_N_per_mm"):
                return float(t["vertical_stiffness_N_per_mm"])
        except Exception:  # noqa: BLE001
            return None
    return None


def static_loads(geom: CarGeometry, cd: ClearanceCarData) -> dict[str, float]:
    """Static tyre loads per corner (N) from the mass and the weight split."""
    m, ff = cd["mass_kg"], cd["front_weight_fraction"]
    W = m * G_STANDARD
    return {"FL": W * ff / 2, "FR": W * ff / 2, "RL": W * (1 - ff) / 2, "RR": W * (1 - ff) / 2}


def envelope(geom: CarGeometry, gspec: S.GroundSpec, travel: Mapping[str, Mapping[str, Any]],
             cd: ClearanceCarData, tyre_deflection: bool = True, conditions: Sequence[str] | None = None
             ) -> Envelope:
    """Every set point's height in every condition (module docstring) and the checks."""
    pts = gspec.set_points()
    limits: dict[str, tuple[float, float]] = {}
    tr_out: dict[str, dict[str, Any]] = {}
    notes: list[str] = []
    for ax in ("front", "rear"):
        t = travel.get(ax) or {}
        b, r, bt, rt = _travel_of(t)
        limits[ax] = (b, r)
        tr_out[ax] = {"bump_mm": b, "rebound_mm": r, "bump_text": bt, "rebound_text": rt,
                      "known": bool(t.get("known", False)), "bump_stop_mm": t.get("bump_stop_mm"),
                      "error": t.get("error")}
        if t.get("error"):
            notes.append(f"{ax} travel could not be measured ({t['error']}): the fs preset's ±25 mm is used")
        elif not t.get("known"):
            notes.append(f"{ax} travel is the preset's ({b:g} mm bump, {r:g} mm rebound), not the car's: set the damper "
                         "stroke in Car data")
        if t.get("bump_stop_mm") is not None and float(t["bump_stop_mm"]) < b - 1e-6:
            notes.append(f"{ax}: the bump stop engages at {float(t['bump_stop_mm']):.1f} mm of bump, before full bump "
                         f"({b:.1f} mm): the full-bump conditions take the car onto its bump stops")
    static_N = static_loads(geom, cd)
    kt = cd["tyre_vertical_stiffness_N_per_mm"]
    tyre_info: dict[str, Any] = {"on": bool(tyre_deflection), "k_N_per_mm": kt,
                                 "source": cd.sources.get("tyre_vertical_stiffness_N_per_mm")}
    if tyre_deflection:
        notes.append("tyre deflection: each tyre carries the spring's extra wheel load at its travel (no bump stop, "
                     f"no anti-roll bar), {kt:g} N/mm"
                     + (" (assumed: give the tyre's vertical stiffness in Car data)"
                        if cd.sources.get("tyre_vertical_stiffness_N_per_mm") == "assumed" else ""))
    wanted = list(conditions) if conditions is not None else [c[0] for c in CONDITIONS] + ["any"]
    states = {cid: st for cid, _l, st in CONDITIONS}

    def pose(state: str) -> SupportPose:
        z = corner_travel(state, limits)
        radii, loads = None, {}
        if tyre_deflection:
            radii = {}
            for k in CORNERS:
                ax = AXLE[k]
                dF = geom.wheel_load_change(k, z[k], cd[f"spring_rate_{ax}"], static_N[k],
                                            cd[f"unsprung_mass_{ax}_kg"])
                dF = max(dF, -static_N[k])                  # a wheel never extends past its unloaded radius
                radii[k] = geom.radius(k) - dF / kt
                loads[k] = static_N[k] + dF
        return geom.support_pose(z, radii, loads)

    poses: dict[str, SupportPose] = {}
    heights: dict[str, dict[str, float]] = {p.id: {} for p in pts}
    for cid in wanted:
        if cid == "any":
            continue
        sp = pose(states[cid])
        poses[cid] = sp
        for p in pts:
            heights[p.id][cid] = sp.height(p.xyz) if sp.ok else math.nan
        if not sp.ok:
            notes.append(f"{COND_LABEL[cid]}: {sp.message}")
        elif sp.lifted and sp.lift_mm > 0.5:
            notes.append(f"{COND_LABEL[cid]}: the car stands on three wheels; {sp.lifted} hangs {sp.lift_mm:.1f} mm "
                         "above the ground (the axles reach their limits at different roll angles)")
    combo: dict[str, str] = {}
    if "any" in wanted:
        best: dict[str, tuple[float, str]] = {}
        for state in ("".join(s) for s in itertools.product("br", repeat=4)):
            sp = pose(state)
            if not sp.ok:
                continue
            poses.setdefault(f"combo:{state}", sp)
            for p in pts:
                h = sp.height(p.xyz)
                if p.id not in best or h < best[p.id][0]:
                    best[p.id] = (h, state)
        for p in pts:
            if p.id in best:
                heights[p.id]["any"] = best[p.id][0]
                combo[p.id] = best[p.id][1]
    static = {p.id: geom.static_height(p.xyz) for p in pts}
    env = Envelope(pts, heights, poses, combo, static, tr_out, [], notes, tyre_info, gspec.margin_mm)
    env.checks = checks(env, geom, gspec)
    return env


def combo_text(state: str) -> str:
    """'FL full bump, FR full bump, RL full rebound, RR full rebound'."""
    return ", ".join(f"{k} {STATE_WORD[c]}" for k, c in zip(CORNERS, state))


def t821_limit(p: S.ClearancePoint, geom: CarGeometry, widths: Mapping[str, tuple[float, str]],
               head_restraint_x: float | None) -> tuple[float, str]:
    """The T8.2.1 height limit of an aero point (mm) and why that one."""
    x, y = float(p.xyz[0]), abs(float(p.xyz[1]))
    wc_y = abs(float(geom.wheel_centre("FL")[1]))
    w, wsrc = widths["front"]
    inboard = wc_y - w / 2.0
    if x > geom.x_front and y > inboard:
        return S.T821_FRONT_MM, (f"in front of the front axle and outboard of the front tyre's inboard point (|y| > "
                                 f"{inboard:.0f} mm, tyre width {w:g} mm{' assumed' if wsrc == 'assumed' else ''})")
    if head_restraint_x is not None:
        if x > head_restraint_x:
            return S.T821_FORWARD_MM, "forward of the head restraint"
        return S.T821_REAR_MM, "behind the head restraint"
    if x > geom.x_front:
        return S.T821_FORWARD_MM, "in front of the front axle (forward of the head restraint)"
    return S.T821_REAR_MM, ("behind the front axle; the head restraint's station is not given, so the 1.1 m limit "
                            "behind it is applied (500 mm applies forward of it)")


def checks(env: Envelope, geom: CarGeometry, gspec: S.GroundSpec) -> list[dict[str, Any]]:
    """The checks of an envelope (module docstring): {id, severity (error | warning | ok | info), rule, point,
    condition, value_mm, limit_mm, text}."""
    out: list[dict[str, Any]] = []
    m = gspec.margin_mm
    widths = tyre_widths(geom.vm)
    for p in env.points:
        h = env.heights.get(p.id) or {}
        low, cond = env.minimum(p.id)
        rule = "T2.2.2" if p.aero else ""
        where = COND_LABEL.get(cond, cond).lower() + (f" ({combo_text(env.any_combo[p.id])})"
                                                      if cond == "any" and p.id in env.any_combo else "")
        if math.isfinite(low) and low <= 0.0:
            out.append({"id": "ground.contact", "severity": "error", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": 0.0,
                        "text": f"{p.name} touches the ground at {where}: {low:.1f} mm"
                                + (f" ({S.RULES} T2.2.2: an aero device must not touch the track)" if p.aero else "")})
        elif math.isfinite(low) and low < m:
            out.append({"id": "ground.margin", "severity": "warning", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": m,
                        "text": f"{p.name} is {low:.1f} mm above the ground at {where}, inside the {m:g} mm margin"})
        elif math.isfinite(low):
            out.append({"id": "ground.clear", "severity": "ok", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": m,
                        "text": f"{p.name}: lowest {low:.1f} mm, at {where}"})
        st = env.static.get(p.id, math.nan)
        if math.isfinite(st) and st < S.T221_MM:
            out.append({"id": "ground.static", "severity": "error", "rule": "T2.2.1", "point": p.id,
                        "condition": "static", "value_mm": st, "limit_mm": S.T221_MM,
                        "text": f"{p.name}: static clearance {st:.1f} mm with the driver is below the {S.T221_MM:g} mm "
                                f"minimum ({S.RULES} T2.2.1)"})
        if p.aero:
            lim, why = t821_limit(p, geom, widths, gspec.head_restraint_x_mm)
            for cid in ("static", "heave_rebound"):
                v = h.get(cid, math.nan)
                if not math.isfinite(v):
                    continue
                c_words = "at static" if cid == "static" else "at full rebound"
                if v > lim:
                    sev, txt = "error", f"is {v:.1f} mm high {c_words}, above the {lim:g} mm limit"
                elif v > lim - m:
                    sev, txt = "warning", f"is {v:.1f} mm high {c_words}, within {m:g} mm of the {lim:g} mm limit"
                else:
                    continue
                out.append({"id": "ground.t821", "severity": sev, "rule": "T8.2.1", "point": p.id, "condition": cid,
                            "value_mm": v, "limit_mm": lim,
                            "text": f"{p.name} {txt} ({S.RULES} T8.2.1: {why}; T8.2.4: with or without the driver, in "
                                    "any setup)"})
    for ax in ("front", "rear"):
        t = env.travel[ax]
        b, r = t["bump_mm"], t["rebound_mm"]
        tot = b + r
        src = f"bump {b:.1f} mm: {t['bump_text']}; rebound {r:.1f} mm: {t['rebound_text']}"
        if tot < S.T251_TRAVEL_MM or b < S.T251_JOUNCE_MM:
            why = []
            if tot < S.T251_TRAVEL_MM:
                why.append(f"{tot:.1f} mm of wheel travel, under {S.T251_TRAVEL_MM:g} mm")
            if b < S.T251_JOUNCE_MM:
                why.append(f"{b:.1f} mm of jounce, under {S.T251_JOUNCE_MM:g} mm")
            sev = "error" if t["known"] else "warning"
            out.append({"id": "ground.t251", "severity": sev, "rule": "T2.5.1", "point": None, "condition": ax,
                        "value_mm": tot, "limit_mm": S.T251_TRAVEL_MM,
                        "text": f"{ax.capitalize()} axle: {' and '.join(why)} ({S.RULES} T2.5.1, with the driver "
                                f"seated; {src})" + ("" if t["known"] else ": the preset's travel, not the car's")})
        elif not t["known"]:
            out.append({"id": "ground.t251", "severity": "warning", "rule": "T2.5.1", "point": None, "condition": ax,
                        "value_mm": tot, "limit_mm": S.T251_TRAVEL_MM,
                        "text": f"{ax.capitalize()} axle: the travel is the preset's ({tot:.1f} mm, {b:.1f} mm jounce), "
                                f"not the car's: set the damper stroke to check {S.RULES} T2.5.1"})
        else:
            out.append({"id": "ground.t251", "severity": "ok", "rule": "T2.5.1", "point": None, "condition": ax,
                        "value_mm": tot, "limit_mm": S.T251_TRAVEL_MM,
                        "text": f"{ax.capitalize()} axle: {tot:.1f} mm of wheel travel, {b:.1f} mm jounce ({S.RULES} "
                                f"T2.5.1: at least {S.T251_TRAVEL_MM:g} mm and {S.T251_JOUNCE_MM:g} mm; {src})"})
    return out


__all__ = ["COND_LABEL", "CONDITIONS", "Envelope", "STATE_WORD", "TYRE_WIDTH_DEFAULT", "checks", "combo_text",
           "corner_travel", "envelope", "static_loads", "t821_limit", "tyre_widths", "wheel_kt"]
