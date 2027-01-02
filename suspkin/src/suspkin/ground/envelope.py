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
    #: the same heights with rigid tyres (the spread the tyre deflection's data makes); {} when the tyres are rigid
    heights_rigid: dict[str, dict[str, float]] = field(default_factory=dict)
    #: the car data the heights rest on that was assumed (keys of ``cardata.ASSUMED``) and its words
    assumed: list[str] = field(default_factory=list)
    assumed_text: str = ""
    #: per axle: its full bump goes past the bump stop's gap and the stop's rate is not given (the load is short)
    stop_missing: dict[str, bool] = field(default_factory=dict)
    #: the car without its driver (``loaded.no_driver``): point id -> mm, and how it was found
    no_driver: dict[str, float] = field(default_factory=dict)
    no_driver_text: str = ""

    def minimum_rigid(self, pid: str) -> tuple[float, str]:
        h = self.heights_rigid.get(pid) or {}
        if not h:
            return math.nan, ""
        k = min(h, key=lambda c: h[c] if math.isfinite(h[c]) else math.inf)
        return h[k], k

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


#: the car data the tyre deflection's loads rest on
TYRE_KEYS = ("tyre_vertical_stiffness_N_per_mm", "spring_rate_front", "spring_rate_rear", "mass_kg",
             "front_weight_fraction", "unsprung_mass_front_kg", "unsprung_mass_rear_kg")


def envelope(geom: CarGeometry, gspec: S.GroundSpec, travel: Mapping[str, Mapping[str, Any]],
             cd: ClearanceCarData, tyre_deflection: bool = True, conditions: Sequence[str] | None = None,
             no_driver: Mapping[str, float] | None = None, no_driver_text: str = "") -> Envelope:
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
    assumed = [k for k in TYRE_KEYS if cd.sources.get(k) == "assumed"] if tyre_deflection else []
    stop_missing: dict[str, bool] = {}
    for ax in ("front", "rear"):
        gap, rate = cd.bump_stop.get(ax, (None, None))
        k = "FL" if ax == "front" else "RL"
        comp = geom.damper_compression(k, limits[ax][0]) if gap is not None else math.nan
        stop_missing[ax] = bool(tyre_deflection and gap is not None and rate is None and math.isfinite(comp)
                                and comp > gap + 1e-6)
    if tyre_deflection:
        stops = [ax for ax in ("front", "rear") if cd.bump_stop.get(ax, (None, None))[1] is not None]
        notes.append("tyre deflection: each tyre carries the spring's extra wheel load at its travel"
                     + (f" and the {' and '.join(stops)} bump stop beyond its gap" if stops else "")
                     + f" (no anti-roll bar), {kt:g} N/mm")
        if assumed:
            notes.append(f"the tyre deflection rests on assumed car data ({cd.assumed_text(assumed)[9:]}): give them in "
                         "Car data; the rigid-tyre heights are shown beside")
        for ax, miss in stop_missing.items():
            if miss:
                notes.append(f"approximate: {ax} full bump goes past the bump stop's gap and its rate is not given: the "
                             "bump stop load is not included (give the bump stop rate in Car data)")
    wanted = list(conditions) if conditions is not None else [c[0] for c in CONDITIONS] + ["any"]
    states = {cid: st for cid, _l, st in CONDITIONS}

    def pose(state: str, tyre: bool) -> SupportPose:
        z = corner_travel(state, limits)
        radii, loads = None, {}
        if tyre:
            radii = {}
            for k in CORNERS:
                ax = AXLE[k]
                gap, rate = cd.bump_stop.get(ax, (None, None))
                dF = geom.wheel_load_change(k, z[k], cd[f"spring_rate_{ax}"], static_N[k],
                                            cd[f"unsprung_mass_{ax}_kg"], gap, rate)
                dF = max(dF, -static_N[k])                  # a wheel never extends past its unloaded radius
                radii[k] = geom.radius(k) - dF / kt
                loads[k] = static_N[k] + dF
        return geom.support_pose(z, radii, loads)

    def run(tyre: bool, say: bool) -> tuple[dict[str, dict[str, float]], dict[str, SupportPose], dict[str, str]]:
        poses: dict[str, SupportPose] = {}
        heights: dict[str, dict[str, float]] = {p.id: {} for p in pts}
        for cid in wanted:
            if cid == "any":
                continue
            sp = pose(states[cid], tyre)
            poses[cid] = sp
            for p in pts:
                heights[p.id][cid] = sp.height(p.xyz) if sp.ok else math.nan
            if not say:
                continue
            if not sp.ok:
                notes.append(f"{COND_LABEL[cid]}: {sp.message}")
            elif sp.lifted and sp.lift_mm > 0.5:
                notes.append(f"{COND_LABEL[cid]}: the car stands on three wheels; {sp.lifted} hangs {sp.lift_mm:.1f} "
                             "mm above the ground (the axles reach their limits at different roll angles)")
        combo: dict[str, str] = {}
        if "any" in wanted:
            best: dict[str, tuple[float, str]] = {}
            for state in ("".join(s) for s in itertools.product("br", repeat=4)):
                sp = pose(state, tyre)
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
        return heights, poses, combo

    heights, poses, combo = run(bool(tyre_deflection), True)
    rigid = run(False, False)[0] if tyre_deflection else {}
    static = {p.id: geom.static_height(p.xyz) for p in pts}
    env = Envelope(pts, heights, poses, combo, static, tr_out, [], notes, tyre_info, gspec.margin_mm, rigid,
                   assumed, cd.assumed_text(assumed) if assumed else "", stop_missing, dict(no_driver or {}),
                   no_driver_text)
    env.checks = checks(env, geom, gspec)
    return env


def combo_text(state: str) -> str:
    """'FL full bump, FR full bump, RL full rebound, RR full rebound'."""
    return ", ".join(f"{k} {STATE_WORD[c]}" for k, c in zip(CORNERS, state))


def tyre_inboard_y(geom: CarGeometry, width: float) -> float:
    """|y| of the front tyre's most inboard point at the design pose (mm): the inboard sidewall's circle, centre
    C − a w/2 on the tilted spin axis a, radius the loaded radius, reaches R sqrt(1 − a_y²) further in under camber."""
    cs = geom.corner("FL", 0.0)
    C, a = np.asarray(cs.C, float), np.asarray(cs.a, float)
    R = geom.radius("FL")
    c_in = C - a * width / 2.0
    return abs(float(c_in[1])) - R * math.sqrt(max(0.0, 1.0 - float(a[1]) ** 2))


def t821_limit(p: S.ClearancePoint, geom: CarGeometry, widths: Mapping[str, tuple[float, str]],
               head_restraint_x: float | None) -> tuple[float, str, bool]:
    """The T8.2.1 height limit of an aero point (mm), why that one, and whether it rests on a head-restraint station
    that is not given (a point behind the front axle held to 1.1 m)."""
    x, y = float(p.xyz[0]), abs(float(p.xyz[1]))
    w, wsrc = widths["front"]
    inboard = tyre_inboard_y(geom, w)
    if x > geom.x_front and y > inboard:
        return S.T821_FRONT_MM, (f"in front of the front axle and outboard of the front tyre's inboard point (|y| > "
                                 f"{inboard:.0f} mm under the static camber, tyre width {w:g} mm"
                                 f"{' assumed' if wsrc == 'assumed' else ''})"), False
    if head_restraint_x is not None:
        if x > head_restraint_x:
            return S.T821_FORWARD_MM, "forward of the head restraint", False
        return S.T821_REAR_MM, "behind the head restraint", False
    if x > geom.x_front:
        return S.T821_FORWARD_MM, "in front of the front axle (forward of the head restraint)", False
    return S.T821_REAR_MM, ("behind the front axle; the head restraint's station is not given, so the 1.1 m limit "
                            "behind it is applied (500 mm applies forward of it)"), True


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
        # what the lowest value rests on: assumed car data in the tyre deflection, a bump stop left out
        caveat = []
        state = env.any_combo.get(p.id, "") if cond == "any" else dict((c[0], c[2]) for c in CONDITIONS).get(cond, "")
        if cond != "static" and env.assumed:
            rl, _rc = env.minimum_rigid(p.id)
            caveat.append(f"it rests on assumed car data ({env.assumed_text[9:]}): {rl:.1f} mm with rigid tyres")
        missing = [ax for ax, miss in env.stop_missing.items() if miss and
                   "b" in (state[:2] if ax == "front" else state[2:])]
        if missing:
            caveat.append(f"approximate: the {' and '.join(missing)} bump stop load is not included")
        cav = ("; " + "; ".join(caveat)) if caveat else ""
        if math.isfinite(low) and low <= 0.0:
            out.append({"id": "ground.contact", "severity": "error", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": 0.0,
                        "text": f"{p.name} touches the ground at {where}: {low:.1f} mm"
                                + (f" ({S.RULES} T2.2.2: an aero device must not touch the track)" if p.aero else "")
                                + cav})
        elif math.isfinite(low) and low < m:
            out.append({"id": "ground.margin", "severity": "warning", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": m,
                        "text": f"{p.name} is {low:.1f} mm above the ground at {where}, inside the {m:g} mm margin" + cav})
        elif math.isfinite(low) and caveat:
            # a minimum that rests on assumed data or leaves a load out is never shown as passed
            out.append({"id": "ground.assumed", "severity": "warning", "rule": rule, "point": p.id, "condition": cond,
                        "value_mm": low, "limit_mm": m,
                        "text": f"{p.name}: lowest {low:.1f} mm, at {where}{cav}"})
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
        elif math.isfinite(st) and st < S.T221_MM + m:
            out.append({"id": "ground.static", "severity": "warning", "rule": "T2.2.1", "point": p.id,
                        "condition": "static", "value_mm": st, "limit_mm": S.T221_MM,
                        "text": f"{p.name}: static clearance {st:.1f} mm with the driver is within {m:g} mm of the "
                                f"{S.T221_MM:g} mm minimum ({S.RULES} T2.2.1)"})
        if p.aero:
            lim, why, unknown_hr = t821_limit(p, geom, widths, gspec.head_restraint_x_mm)
            # the rule is static, as measured, with or without the driver (T8.2.4): red there; full rebound is the
            # highest the travel takes it, amber
            vals = [("static", h.get("static", math.nan), "at static with the driver", True),
                    ("no_driver", env.no_driver.get(p.id, math.nan),
                     f"at static without the driver ({env.no_driver_text})" if env.no_driver_text else
                     "at static without the driver", True),
                    ("heave_rebound", h.get("heave_rebound", math.nan), "at full rebound", False)]
            for cid, v, c_words, hard in vals:
                if not math.isfinite(v):
                    continue
                if v > lim:
                    sev = "error" if hard else "warning"
                    txt = f"is {v:.1f} mm high {c_words}, above the {lim:g} mm limit"
                elif v > lim - m:
                    sev, txt = "warning", f"is {v:.1f} mm high {c_words}, within {m:g} mm of the {lim:g} mm limit"
                else:
                    continue
                out.append({"id": "ground.t821", "severity": sev, "rule": "T8.2.1", "point": p.id, "condition": cid,
                            "value_mm": v, "limit_mm": lim,
                            "text": f"{p.name} {txt} ({S.RULES} T8.2.1: {why}; T8.2.4: with or without the driver, in "
                                    "any setup)" + ("" if hard else ": the rule is measured static; full rebound is "
                                                                    "the highest the travel takes it")})
            if unknown_hr:
                top = max((v for _c, v, _w, _h in vals if math.isfinite(v)), default=math.nan)
                if math.isfinite(top) and top > S.T821_FORWARD_MM - m:
                    out.append({"id": "ground.t821_station", "severity": "warning", "rule": "T8.2.1", "point": p.id,
                                "condition": "static", "value_mm": top, "limit_mm": S.T821_FORWARD_MM,
                                "text": f"{p.name} is {top:.1f} mm high, over {S.T821_FORWARD_MM - m:g} mm: give the "
                                        f"head restraint's station to check {S.RULES} T8.2.1 (500 mm forward of it, "
                                        "1.1 m behind it)"})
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


__all__ = ["TYRE_KEYS", "tyre_inboard_y", "COND_LABEL", "CONDITIONS", "Envelope", "STATE_WORD", "TYRE_WIDTH_DEFAULT", "checks", "combo_text",
           "corner_travel", "envelope", "static_loads", "t821_limit", "tyre_widths", "wheel_kt"]
