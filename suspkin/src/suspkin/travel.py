"""Wheel travel from the car (docs/alignment.md "Travel source"): the bump and rebound wheel travel of an axle as the
car itself allows it, and where each end comes from.

Per side (bump, rebound) the real travel is the smallest of

(a) the damper: the wheel travel at which the damper is fully compressed (bump) or fully extended (rebound). The
    damper's travel from the design position comes from ``damper_travel_mm: [bump, rebound]`` (damper mm from static),
    or from ``damper_stroke_mm`` with ``damper_compressed_at_design_mm`` (how far the damper is compressed at the
    design position, from full extension; mid-stroke is assumed, and said, when it is not given). The damper
    displacement is the exact damper length of the solved corner along the travel, which is the integral of the
    motion ratio dL/dz_W over the travel, never a constant ratio;
(b) the linkage: where the continuation along the wheel-centre travel stops (TRAVEL_LIMIT: a toggle, lock-up or
    over-centre; any other solver failure), searched to ``SEARCH_MM`` each side.

A side the damper does not end (no damper data, or no crossing within the search) takes the preset's design travel,
capped by the linkage limit, and says so. The bump stop (``bump_stop_gap_mm``, damper mm from the design position to
the stop's contact) does not end the travel: the travel is checked through to full damper compression or the linkage,
and where the stop engages is reported (``bump_stop_mm``, a note, a checker info).

Values may be given per axle (``{front: 57, rear: 50}``) or once for both; a hardpoint file's vehicle block is that
axle's own. The project's values go on top of the file's per key and axle (``axle_vehicle``); the damper data is one
group: a damper stroke in the project replaces the file's ``damper_travel_mm`` and the reverse, and the notes name the
source. ``design_travel_mm: {front: [bump, rebound], rear: [...]}`` overrides the design travel the checker judges over
(the real range is still reported).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.model.corner import CornerModel, build_corner, driver_param
from suspkin.model.hardpoints import CornerHardpoints
from suspkin.solver.continuation import ContinuationOptions, continuation
from suspkin.solver.paths import LinearPath
from suspkin.status import Status

#: how far each side the linkage limit is searched (mm of wheel-centre travel)
SEARCH_MM = 100.0
#: spacing of the solved stations along the travel (mm); the crossings are interpolated between them
STEP_MM = 5.0
#: the slider's margin beyond the real range, drawn as beyond-limit shading (mm)
MARGIN_MM = 5.0


def _val(v: Any) -> Any:
    return v.get("value") if isinstance(v, Mapping) and "value" in v else v


def axle_value(vehicle: Mapping[str, Any], key: str, axle: str | None) -> Any:
    """A vehicle value for one axle: ``{front: a, rear: b}`` gives that axle's entry, a bare value applies to both."""
    v = _val(vehicle.get(key))
    if isinstance(v, Mapping):
        return _val(v.get(axle)) if axle in ("front", "rear") else None
    return v


#: the damper data: one group (the project's replaces the file's as a whole)
DAMPER_GROUP = ("damper_travel_mm", "damper_stroke_mm", "damper_compressed_at_design_mm")
#: values that are per axle: given {front, rear} in a project, a hardpoint file's own for its axle
PER_AXLE = DAMPER_GROUP + ("bump_stop_gap_mm", "design_travel_mm")
#: a corner's own quantities: never taken from the other axle's file
OWN_ONLY = PER_AXLE + ("spring_rate_N_per_mm", "unsprung_mass_kg", "anti_roll_bar", "arb")
#: layout keys that are {front, rear} mappings by meaning (merged key by key, never flattened)
LAYOUT = ("brake_reaction", "drive_reaction")


def axle_vehicle(own: Mapping[str, Any] | None, project: Mapping[str, Any] | None = None, axle: str | None = None,
                 other: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """The vehicle data of one axle: the other axle's file for car-level values (CG, wheelbase, ...), this axle's
    file on top, then the project's block on top, key by key and per axle. A project per-axle value names one axle
    and never hides the other axle's file value. ``spring_rate_<axle>`` of the project is this axle's
    ``spring_rate_N_per_mm``. The damper data is one group: when the project gives any of it for this axle, the
    file's is dropped. ``_damper_source`` says which ('project car data' | 'hardpoint file')."""
    out: dict[str, Any] = {k: _val(v) for k, v in (other or {}).items() if k not in OWN_ONLY}
    out.update({k: _val(v) for k, v in (own or {}).items()})
    for k in PER_AXLE:                                  # a file written {front, rear}: this axle's entry
        if isinstance(out.get(k), Mapping):
            out[k] = _val(out[k].get(axle)) if axle in ("front", "rear") else None
            if out[k] is None:
                out.pop(k)
    file_damper = any(out.get(k) is not None for k in DAMPER_GROUP)
    proj = {k: _val(v) for k, v in (project or {}).items()}
    pdamp = {k: axle_value(proj, k, axle) for k in DAMPER_GROUP}
    if any(v is not None for v in pdamp.values()):
        for k in DAMPER_GROUP:
            out.pop(k, None)
        out.update({k: v for k, v in pdamp.items() if v is not None})
        out["_damper_source"] = "project car data"
    elif file_damper:
        out["_damper_source"] = "hardpoint file"
    for k, v in proj.items():
        if k in DAMPER_GROUP:
            continue
        if k in PER_AXLE:
            x = axle_value(proj, k, axle)
            if x is not None:
                out[k] = x
        elif k in LAYOUT and isinstance(v, Mapping) and isinstance(out.get(k), Mapping):
            out[k] = {**out[k], **v}
        else:
            out[k] = v
    if axle in ("front", "rear") and proj.get(f"spring_rate_{axle}") is not None:
        out["spring_rate_N_per_mm"] = proj[f"spring_rate_{axle}"]
    return out


def _num(x: Any) -> float | None:
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    f = float(x)
    return f if math.isfinite(f) else None


@dataclass
class SideLimit:
    """One end of the travel: wheel-centre travel (mm, positive both sides), what sets it and a sentence."""

    value_mm: float
    source: str                      # damper | linkage | preset | design | search
    text: str

    def to_dict(self) -> dict[str, Any]:
        return {"value_mm": round(self.value_mm, 4), "source": self.source, "text": self.text}


@dataclass
class AxleTravel:
    """The travel of one axle: the real range (``bump``, ``rebound``) and the design travel the checker judges over
    (the real range unless overridden). ``candidates`` holds every limit found per side, ``notes`` the assumptions."""

    axle: str | None
    bump: SideLimit
    rebound: SideLimit
    design_bump: SideLimit
    design_rebound: SideLimit
    known: bool
    candidates: dict[str, dict[str, SideLimit]] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)
    damper_mm: dict[str, float] = field(default_factory=dict)
    #: the sides the car's data ends (the damper or a project design travel); the others take the preset's
    known_sides: tuple[str, ...] = ()
    #: wheel travel (mm, bump) where the bump stop engages; None without a stop
    bump_stop_mm: float | None = None

    def range(self) -> tuple[float, float]:
        """The real (lo, hi) wheel travel, mm (lo negative = rebound)."""
        return -self.rebound.value_mm, self.bump.value_mm

    def design_range(self) -> tuple[float, float]:
        """The (lo, hi) design travel the checks, sweeps and reports use, mm."""
        return -self.design_rebound.value_mm, self.design_bump.value_mm

    def summary(self) -> str:
        """One line: 'bump 31.2 mm: damper fully compressed; rebound 28.0 mm: ...'."""
        return f"bump {self.design_bump.value_mm:.1f} mm: {self.design_bump.text}; rebound " \
               f"{self.design_rebound.value_mm:.1f} mm: {self.design_rebound.text}"

    def to_dict(self) -> dict[str, Any]:
        return {"axle": self.axle, "bump": self.bump.to_dict(), "rebound": self.rebound.to_dict(),
                "design_bump": self.design_bump.to_dict(), "design_rebound": self.design_rebound.to_dict(),
                "known": self.known, "range": list(self.range()), "design_range": list(self.design_range()),
                "margin_mm": MARGIN_MM, "summary": self.summary(), "notes": list(self.notes),
                "candidates": {side: {k: v.to_dict() for k, v in c.items()} for side, c in self.candidates.items()},
                "damper_mm": dict(self.damper_mm), "known_sides": list(self.known_sides),
                "bump_stop_mm": None if self.bump_stop_mm is None else round(self.bump_stop_mm, 4)}


def damper_available(vehicle: Mapping[str, Any], axle: str | None) -> tuple[float, float, list[str]] | None:
    """(bump, rebound) damper travel from the design position (mm at the damper) and notes, or None when unknown."""
    src = vehicle.get("_damper_source")
    notes: list[str] = [f"damper from the {src}"] if src else []
    dt = axle_value(vehicle, "damper_travel_mm", axle)
    if isinstance(dt, (list, tuple)) and len(dt) == 2 and all(_num(x) is not None for x in dt):
        if notes:
            notes[0] += f" (damper_travel_mm [{float(dt[0]):g}, {float(dt[1]):g}] mm from ride height)"
        return float(dt[0]), float(dt[1]), notes
    stroke = _num(axle_value(vehicle, "damper_stroke_mm", axle))
    if stroke is None or stroke <= 0:
        return None
    c = _num(axle_value(vehicle, "damper_compressed_at_design_mm", axle))
    if c is None:
        c = stroke / 2.0
        notes.append(f"damper design position not given: mid-stroke assumed ({c:g} of {stroke:g} mm compressed)")
    c = min(max(c, 0.0), stroke)
    if notes and src:
        notes[0] += f" (stroke {stroke:g} mm, {c:g} mm compressed at ride height)"
    return stroke - c, c, notes


def _travel_model(hp: CornerHardpoints | CornerModel) -> CornerModel:
    if isinstance(hp, CornerModel):
        return hp
    return build_corner(hp)


_LINES: dict[tuple, Any] = {}


def _line_key(model: CornerModel, search_mm: float, step_mm: float) -> tuple:
    hp = model.hardpoints
    pts = tuple(sorted((k, tuple(np.round(np.asarray(v, float), 9))) for k, v in hp.points.items()))
    top = hp.topology
    return (pts, repr(top), hp.loaded_radius, search_mm, step_mm, model.drivers)


def solved_line(model: CornerModel, search_mm: float = SEARCH_MM, step_mm: float = STEP_MM
                ) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[float, str, str]], list[Any]]:
    """The corner solved along the wheel-centre travel from design to ±``search_mm`` (rack centred): (z, damper
    length or NaN, {+1|-1: (last solved z, status, message)}, q per row). Rows are sorted by z. Cached on the
    geometry."""
    try:
        key = _line_key(model, search_mm, step_mm)
    except Exception:  # noqa: BLE001 - an unhashable topology: no cache
        key = None
    if key is not None and key in _LINES:
        return _LINES[key]
    out = _solved_line(model, search_mm, step_mm)
    if key is not None:
        if len(_LINES) > 64:
            _LINES.pop(next(iter(_LINES)))
        _LINES[key] = out
    return out


def _solved_line(model: CornerModel, search_mm: float, step_mm: float
                 ) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[float, str, str]], list[Any]]:
    if "wheel_centre_z" not in model.drivers:
        raise ValueError("the travel is measured along the wheel-centre height: build the corner with its default "
                         "drivers")
    start = {driver_param(d): model.design_driver_values[d] for d in model.drivers}
    path = LinearPath(start, {driver_param("wheel_centre_z"): 1.0})
    opts = ContinuationOptions(h0=1.0, h_max=5.0)
    has_d = "s_d" in model.system.scalars
    zs: list[float] = [0.0]
    ds: list[float] = [model.system.state(model.q0).sc("s_d") if has_d else math.nan]
    qs: list[Any] = [model.q0]
    ends: dict[int, tuple[float, str, str]] = {}
    n = int(round(search_mm / step_mm))
    for side in (+1, -1):
        targets = [side * step_mm * i for i in range(1, n + 1)]
        res = continuation(model.system, model.q0, path, side * search_mm, 0.0, targets, opts)
        last = 0.0
        for pt in res.points:
            if pt.is_stop or any(abs(pt.s - t) < 1e-9 for t in targets):
                zs.append(float(pt.s))
                ds.append(model.system.state(pt.q).sc("s_d") if has_d else math.nan)
                qs.append(pt.q)
                if side * pt.s > side * last:
                    last = float(pt.s)
        reached = float(res.s_reached) if math.isfinite(res.s_reached) else last
        if res.status is Status.OK:
            ends[side] = (side * search_mm, "RANGE_END", "")
        else:
            ends[side] = (reached if side * reached > side * last else last, res.status.value, res.message)
    order = np.argsort(zs)
    z = np.asarray(zs, float)[order]
    d = np.asarray(ds, float)[order]
    keep = np.concatenate(([True], np.diff(z) > 1e-9))
    q = [qs[i] for i, k in zip(order, keep) if k]
    return z[keep], d[keep], ends, q


def _refine(model: CornerModel, z: np.ndarray, qs: Sequence[Any], d0: float, level: float, sign: float,
            guess: float, side: int) -> float:
    """The exact |z| where sign·(d0 − s_d(z)) = level, by secant steps on exact solves from the nearest station."""
    i = int(np.argmin(np.abs(z - side * guess)))
    q = qs[i]

    def f(zz: float) -> float:
        nonlocal q
        r = model.solve(q, wheel_centre_z=zz)
        if r.status is not Status.OK:
            raise ArithmeticError
        q = r.q
        return sign * (d0 - model.system.state(r.q).sc("s_d")) - level
    try:
        a, b = side * guess, float(z[i]) if abs(float(z[i]) - side * guess) > 1e-6 else side * guess + side * 0.25
        fa, fb = f(a), f(b)
        for _ in range(8):
            if abs(fa) < 1e-10 or fb == fa:
                break
            a, b, fb = a - fa * (a - b) / (fa - fb), a, fa
            fa = f(a)
        return abs(a)
    except ArithmeticError:
        return guess


def _crossing(z: np.ndarray, f: np.ndarray, level: float, side: int) -> float | None:
    """The first |z| on ``side`` of 0 where f reaches ``level`` (f(0) = 0, f rising toward the level), linearly
    interpolated between stations; None when it never does."""
    idx = np.flatnonzero(z * side >= -1e-12)
    idx = idx[np.argsort(np.abs(z[idx]))]
    prev_z, prev_f = 0.0, 0.0
    for i in idx:
        zi, fi = float(z[i]), float(f[i])
        if not math.isfinite(fi):
            continue
        if fi >= level:
            if fi == prev_f:
                return abs(zi)
            t = (level - prev_f) / (fi - prev_f)
            return abs(prev_z + t * (zi - prev_z))
        prev_z, prev_f = zi, fi
    return None


_LINK_WHY = {"TRAVEL_LIMIT": "the linkage reaches a toggle (lock-up or over-centre)",
             "NO_SOLUTION": "the corner cannot be assembled beyond it", "BRANCH_JUMP": "the solver would change branch",
             "SINGULAR_JACOBIAN": "the linkage is singular", "NOT_CONVERGED": "the solver does not converge"}


def _candidates(model: CornerModel, vehicle: Mapping[str, Any], axle: str | None, line: Any, search_mm: float
                ) -> tuple[dict[str, dict[str, SideLimit]], list[str], dict[str, float]]:
    z, d, ends, qs = line
    notes: list[str] = []
    cand: dict[str, dict[str, SideLimit]] = {"bump": {}, "rebound": {}}
    for side, name in ((+1, "bump"), (-1, "rebound")):
        zend, st, msg = ends[side]
        if st == "RANGE_END":
            cand[name]["search"] = SideLimit(search_mm, "search", f"the linkage solves to the {search_mm:g} mm searched")
        else:
            cand[name]["linkage"] = SideLimit(abs(zend), "linkage", f"linkage limit: {_LINK_WHY.get(st, st)} ({st})")
    damper_mm: dict[str, float] = {}
    has_damper = bool(np.any(np.isfinite(d)))
    if has_damper:
        d0 = float(d[np.argmin(np.abs(z))])
        comp = d0 - d                                   # damper compression from design (mm), the integral of MR
        av = damper_available(vehicle, axle)
        if av is not None:
            b_av, r_av, n2 = av
            notes += n2
            damper_mm = {"bump_mm": b_av, "rebound_mm": r_av}
            for side, name in ((+1, "bump"), (-1, "rebound")):
                full = _crossing(z, comp * 1.0, b_av, side)       # fully compressed
                empty = _crossing(z, -comp, r_av, side)           # fully extended (a damper that extends in bump)
                full = None if full is None else _refine(model, z, qs, d0, b_av, 1.0, full, side)
                empty = None if empty is None else _refine(model, z, qs, d0, r_av, -1.0, empty, side)
                hits = [(full, "damper fully compressed"), (empty, "damper fully extended")]
                hits = [(v, t) for v, t in hits if v is not None]
                if hits:
                    v, t = min(hits)
                    cand[name]["damper"] = SideLimit(v, "damper", t)
        gap = _num(axle_value(vehicle, "bump_stop_gap_mm", axle))
        if gap is not None and gap >= 0:
            v = _crossing(z, comp, gap, +1)
            if v is not None:
                v = _refine(model, z, qs, d0, gap, 1.0, v, +1)
                cand["bump"]["bump_stop"] = SideLimit(v, "bump_stop", f"the bump stop engages ({gap:g} mm gap at the "
                                                                    "damper)")
    elif damper_available(vehicle, axle) is not None:
        notes.append("the corner has no damper in its hardpoints: the damper stroke cannot be converted to wheel travel")
    return cand, notes, damper_mm


#: the first search horizon (mm): far enough for the damper and bump-stop limits of a racing car; the full
#: ``SEARCH_MM`` is searched only when a limit it needs lies beyond
FIRST_MM = 45.0


def axle_travel(hp: CornerHardpoints | CornerModel, vehicle: Mapping[str, Any] | None = None, axle: str | None = None,
                preset_travel: Mapping[str, float] | None = None, search_mm: float = SEARCH_MM,
                step_mm: float = STEP_MM, line: Any = None) -> AxleTravel:
    """The travel of one axle's corner (left template) from the car's data (module docstring). ``preset_travel``
    is the checker preset's ``travel`` ({bump_mm, rebound_mm}), used only when nothing is known."""
    vehicle = dict(vehicle or {})
    preset = {"bump": float((preset_travel or {}).get("bump_mm", 25.0)),
              "rebound": float((preset_travel or {}).get("rebound_mm", 25.0))}
    model = _travel_model(hp)
    horizon = search_mm if line is not None else min(search_mm, FIRST_MM)
    ln = line if line is not None else solved_line(model, horizon, step_mm)
    cand, notes, damper_mm = _candidates(model, vehicle, axle, ln, horizon)
    gap = _num(axle_value(vehicle, "bump_stop_gap_mm", axle))
    if line is None and horizon < search_mm:
        need = False
        for name in ("bump", "rebound"):
            c = cand[name]
            if "search" not in c:
                continue                              # the linkage ends inside the horizon: nothing lies beyond
            if damper_mm and "damper" not in c:
                need = True                           # this side's damper limit lies beyond the horizon
            if not damper_mm and preset[name] > horizon - 1e-9:
                need = True                           # the preset's travel reaches past the horizon
            if name == "bump" and gap is not None and "bump_stop" not in c:
                need = True                           # the bump stop engages beyond the horizon
        if need:
            ln = solved_line(model, search_mm, step_mm)
            cand, notes, damper_mm = _candidates(model, vehicle, axle, ln, search_mm)
    real: dict[str, SideLimit] = {}
    known_sides: list[str] = []
    for name in ("bump", "rebound"):
        c = cand[name]
        link = c.get("linkage")
        if "damper" in c or (damper_mm and link):
            # the damper's data is known: it ends this side, or the linkage stops before it does
            real[name] = min(([c["damper"]] if "damper" in c else []) + ([link] if link else []),
                             key=lambda s_: s_.value_mm)
            known_sides.append(name)
            continue
        why = (f"the damper does not end the {name} travel within the {search_mm:g} mm searched" if damper_mm
               else "no damper stroke given")
        pre = SideLimit(preset[name], "preset", f"preset design travel ({why})")
        real[name] = min([pre] + ([link] if link else []), key=lambda s_: s_.value_mm)
        notes.append(f"{name}: {why}: the preset's {preset[name]:g} mm applies"
                     + (" (capped by the linkage limit)" if real[name].source == "linkage" else ""))
    known = len(known_sides) == 2
    stop = cand["bump"].get("bump_stop")
    if stop is not None:
        notes.append(f"the bump stop engages at {stop.value_mm:.1f} mm of bump ({gap:g} mm gap at the damper)"
                     + ("" if stop.value_mm < real["bump"].value_mm else ", at or beyond the end of the travel"))
    elif gap is not None:
        notes.append(f"the bump stop ({gap:g} mm gap at the damper) does not engage within the bump travel")
    design = dict(real)
    dt = axle_value(vehicle, "design_travel_mm", axle)
    if isinstance(dt, (list, tuple)) and len(dt) == 2 and all(_num(x) is not None and float(x) >= 0 for x in dt):
        design = {"bump": SideLimit(float(dt[0]), "design", "design travel set in the project"),
                  "rebound": SideLimit(float(dt[1]), "design", "design travel set in the project")}
        for name in ("bump", "rebound"):
            if design[name].value_mm > real[name].value_mm + 1e-9:
                notes.append(f"the design {name} travel {design[name].value_mm:g} mm is beyond the car's "
                             f"{real[name].value_mm:.1f} mm ({real[name].text})")
        known, known_sides = True, ["bump", "rebound"]
    return AxleTravel(axle, real["bump"], real["rebound"], design["bump"], design["rebound"], known, cand, notes,
                      damper_mm, tuple(known_sides), None if stop is None else stop.value_mm)


def vehicle_axle_travel(hf: Any, vehicle: Mapping[str, Any] | None, axle: str | None,
                        preset_travel: Mapping[str, float] | None = None) -> AxleTravel:
    """``axle_travel`` of a hardpoint file's left corner with its vehicle block under ``vehicle`` (the project's
    values on top, ``axle_vehicle``)."""
    ax = axle or getattr(hf, "axle", None)
    merged = axle_vehicle(getattr(hf, "vehicle", None) or {}, vehicle, ax)
    hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    return axle_travel(hp, merged, ax, preset_travel)


def design_travel(s: Any, ax: str, preset: str = "fs") -> tuple[float, float, float]:
    """(lo, hi, step) of the comparison's bump sweep of an axle: the open car's design travel (``suspkin.travel``,
    as the checker judges it), in 20 steps; the preset's when the session cannot give it."""
    try:
        t = s.travel(ax)[preset]
        lo, hi = (round(float(x), 6) for x in t["design_range"])
        if hi > lo:
            return lo, hi, round((hi - lo) / 20.0, 9)
    except Exception:  # noqa: BLE001 - the preset's travel
        pass
    return (-25.0, 25.0, 2.5)


def integrate_mr(z: Sequence[float], mr: Sequence[float]) -> np.ndarray:
    """Damper compression from design by trapezoidal integration of the motion ratio over the wheel travel (the
    hand check of ``axle_travel``; z sorted, containing 0)."""
    z = np.asarray(z, float)
    m = np.asarray(mr, float)
    i0 = int(np.argmin(np.abs(z)))
    out = np.zeros_like(z)
    for i in range(i0 + 1, len(z)):
        out[i] = out[i - 1] + 0.5 * (m[i] + m[i - 1]) * (z[i] - z[i - 1])
    for i in range(i0 - 1, -1, -1):
        out[i] = out[i + 1] - 0.5 * (m[i] + m[i + 1]) * (z[i + 1] - z[i])
    return out


__all__ = ["AxleTravel", "DAMPER_GROUP", "MARGIN_MM", "PER_AXLE", "SEARCH_MM", "SideLimit", "axle_travel",
           "axle_value", "axle_vehicle", "damper_available", "design_travel",
           "integrate_mr", "solved_line", "vehicle_axle_travel"]
