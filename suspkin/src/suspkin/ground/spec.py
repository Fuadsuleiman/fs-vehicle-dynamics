"""Clearance points: named points of the sprung mass whose height above the ground matters (docs/clearance.md).

A clearance point is a body point (it moves with the chassis, never with a wheel) given in the car's frame: the
reference frame of the front hardpoint file (ISO 8855, mm: x forward, y left, z up; origin on the static ground, mid
track, on the front axle line). The points are stored in the project file's ``ground_clearance`` block and are never
mixed into the hardpoints::

    ground_clearance:
      margin_mm: 5                      # amber below this clearance (default 5 mm)
      head_restraint_x_mm: -1400        # optional: where the head restraint is (T8.2.1's 500 mm / 1.1 m split)
      points:
        - {id: front_wing_left, name: "Front wing lowest point, left", kind: front_wing, xyz: [820, 380, 48]}
        - {id: floor_front, name: Floor at the front axle, kind: floor, xyz: [0, 0, 32], ride_height: front}
        - {id: diffuser, name: Diffuser trailing edge, kind: aero, xyz: [-1950, 0, 95], source: "CAD vertex ..."}

``kind`` is one of ``KINDS``: a front-wing point is checked against FS Rules 2026 T8.2.1 (250 mm in front of the front
axle and outboard of the front tyre's inboard point) and T2.2.2 (an aero device must not touch the ground); any aero
point against T2.2.2; every point against T2.2.1 (30 mm static clearance with the driver). ``ride_height`` (front or
rear) marks the floor point whose height is that axle's ride height (the Alignment tab's target solve).

The five defaults (``DEFAULTS``) are always offered by name; a default without coordinates is "not set". The user
adds any other point (a diffuser, a jacking point, endplate corners) with its own name.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

#: point kinds: id -> words
KINDS: dict[str, str] = {
    "front_wing": "front wing",
    "aero": "aero device (diffuser, undertray, endplate, sidepod wing)",
    "floor": "floor or undertray",
    "chassis": "chassis, skid or jacking point",
}
#: the kinds that are aerodynamic devices (FS Rules 2026 T2.2.2: they must not touch the track)
AERO_KINDS = ("front_wing", "aero")

#: (id, name, kind, ride_height, where to measure)
DEFAULTS: list[tuple[str, str, str, str | None, str]] = [
    ("front_wing_left", "Front wing lowest point, left", "front_wing", None,
     "The lowest point of the front wing on the left, usually the endplate's lower edge or the main plane's "
     "leading edge, in front of the front axle."),
    ("front_wing_right", "Front wing lowest point, right", "front_wing", None,
     "The same point on the right side of the front wing."),
    ("floor_front", "Floor at the front axle", "floor", "front",
     "The underside of the floor or monocoque on the centreline, at the front axle line: the front ride height."),
    ("floor_rear", "Floor at the rear axle", "floor", "rear",
     "The underside of the floor or undertray on the centreline, at the rear axle line: the rear ride height."),
    ("chassis_lowest", "Lowest point of the chassis or skid", "chassis", None,
     "The lowest point of the frame, a skid block or the jacking bar (often under the driver's seat)."),
]
DEFAULT_IDS = [d[0] for d in DEFAULTS]
#: the default amber margin (mm)
MARGIN_MM = 5.0
#: FS Rules 2026 T2.2.1: minimum static ground clearance with the driver (mm)
T221_MM = 30.0
#: FS Rules 2026 T8.2.1: aero height limits (mm): in front of the front axle and outboard of the front tyre's inboard
#: point; forward of the head restraint; behind it
T821_FRONT_MM, T821_FORWARD_MM, T821_REAR_MM = 250.0, 500.0, 1100.0
#: FS Rules 2026 T2.5.1: usable wheel travel and jounce with the driver seated (mm)
T251_TRAVEL_MM, T251_JOUNCE_MM = 50.0, 25.0
RULES = "FS Rules 2026"
CHECK_RULES = (f"Rule numbers are from the {RULES}; FSUK applies them with its own supplementary rules. Check your "
               "competition's current rules.")
ID_RE = re.compile(r"^[a-z0-9_]{1,40}$")
NAME_MAX = 80


class GroundSpecError(ValueError):
    """A ground_clearance block that does not validate; ``issues`` lists every problem."""

    def __init__(self, issues: Sequence[str]) -> None:
        self.issues = list(issues)
        super().__init__("; ".join(self.issues))


@dataclass
class ClearancePoint:
    """One clearance point. ``xyz`` is the reference frame (mm) or None (a default not set yet)."""

    id: str
    name: str
    kind: str = "chassis"
    xyz: np.ndarray | None = None
    ride_height: str | None = None
    source: str = ""
    default: bool = False
    where: str = ""

    @property
    def aero(self) -> bool:
        return self.kind in AERO_KINDS

    @property
    def set(self) -> bool:
        return self.xyz is not None

    def to_dict(self) -> dict[str, Any]:
        """The project file's entry (only what is set; a default floor point that gave up its axle says null)."""
        d: dict[str, Any] = {"id": self.id, "name": self.name, "kind": self.kind}
        if self.xyz is not None:
            d["xyz"] = [round(float(x), 4) for x in self.xyz]
        if self.ride_height:
            d["ride_height"] = self.ride_height
        elif self.default and any(x[0] == self.id and x[3] for x in DEFAULTS):
            d["ride_height"] = None
        if self.source:
            d["source"] = self.source
        return d

    def describe(self) -> dict[str, Any]:
        """The app's row: the entry with the default flag, the kind's words and where to measure."""
        return {**self.to_dict(), "xyz": None if self.xyz is None else [float(x) for x in self.xyz],
                "default": self.default, "kind_text": KINDS.get(self.kind, self.kind), "where": self.where,
                "aero": self.aero}


@dataclass
class GroundSpec:
    """The project's ground_clearance block, parsed: every point (defaults first, set or not), the margin and the
    optional head-restraint station."""

    points: list[ClearancePoint] = field(default_factory=list)
    margin_mm: float = MARGIN_MM
    head_restraint_x_mm: float | None = None

    def set_points(self) -> list[ClearancePoint]:
        """The points with coordinates."""
        return [p for p in self.points if p.set]

    def by_id(self, pid: str) -> ClearancePoint | None:
        return next((p for p in self.points if p.id == pid), None)

    def floor_point(self, axle: str) -> ClearancePoint | None:
        """The set point that gives ``axle``'s ride height (``ride_height: axle``), or None."""
        return next((p for p in self.points if p.set and p.ride_height == axle), None)

    def to_block(self) -> dict[str, Any]:
        """The project file's block: the margin when not the default, and only the points that are set or that the
        user added (a default never set is not written)."""
        out: dict[str, Any] = {}
        if abs(self.margin_mm - MARGIN_MM) > 1e-12:
            out["margin_mm"] = float(self.margin_mm)
        if self.head_restraint_x_mm is not None:
            out["head_restraint_x_mm"] = float(self.head_restraint_x_mm)
        pts = [p.to_dict() for p in self.points if p.set or not p.default or
               (p.ride_height is None and any(x[0] == p.id and x[3] for x in DEFAULTS))]
        if pts:
            out["points"] = pts
        return out


def _num(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x))


def slug(name: str) -> str:
    """An id from a point's name: 'Diffuser, left corner' -> 'diffuser_left_corner'."""
    s = re.sub(r"[^a-z0-9]+", "_", str(name).lower()).strip("_")
    return (s or "point")[:40]


def validate_block(block: Any) -> list[str]:
    """Every problem of a ``ground_clearance`` block (empty: valid). Messages name the point and the field."""
    if block is None:
        return []
    if not isinstance(block, Mapping):
        return ["ground_clearance must be a mapping {margin_mm?, head_restraint_x_mm?, points: [...]}"]
    out: list[str] = []
    for k in block:
        if k not in ("margin_mm", "head_restraint_x_mm", "points"):
            out.append(f"ground_clearance: unknown key '{k}' (margin_mm, head_restraint_x_mm, points)")
    m = block.get("margin_mm")
    if m is not None and not (_num(m) and 0 <= float(m) <= 100):
        out.append(f"ground_clearance.margin_mm must be 0 to 100 mm, got {m!r}")
    hr = block.get("head_restraint_x_mm")
    if hr is not None and not _num(hr):
        out.append(f"ground_clearance.head_restraint_x_mm must be a number (mm, x in the car's frame), got {hr!r}")
    pts = block.get("points", []) or []
    if not isinstance(pts, list):
        return out + ["ground_clearance.points must be a list"]
    seen: set[str] = set()
    for i, p in enumerate(pts):
        where = f"ground_clearance.points[{i}]"
        if not isinstance(p, Mapping):
            out.append(f"{where} must be a mapping {{id, name, kind, xyz}}")
            continue
        pid = p.get("id")
        if not isinstance(pid, str) or not ID_RE.match(pid):
            out.append(f"{where}.id must be 1 to 40 lower-case letters, digits or '_', got {pid!r}")
        elif pid in seen:
            out.append(f"{where}: the id '{pid}' is used twice")
        else:
            seen.add(pid)
            where = f"ground_clearance point '{pid}'"
        for k in p:
            if k not in ("id", "name", "kind", "xyz", "ride_height", "source"):
                out.append(f"{where}: unknown key '{k}' (id, name, kind, xyz, ride_height, source)")
        nm = p.get("name")
        if not isinstance(nm, str) or not nm.strip() or len(nm) > NAME_MAX:
            out.append(f"{where}: name must be text of 1 to {NAME_MAX} characters")
        kind = p.get("kind", "chassis")
        if kind not in KINDS:
            out.append(f"{where}: kind must be one of {', '.join(KINDS)}, got {kind!r}")
        xyz = p.get("xyz")
        if xyz is not None and not (isinstance(xyz, (list, tuple)) and len(xyz) == 3 and all(_num(x) for x in xyz)):
            out.append(f"{where}: xyz must be [x, y, z] in mm (the car's frame), got {xyz!r}")
        elif xyz is not None and max(abs(float(x)) for x in xyz) > 10000:
            out.append(f"{where}: xyz {list(xyz)} is more than 10 m from the origin: a value in another unit?")
        rh = p.get("ride_height")
        if rh is not None and rh not in ("front", "rear"):
            out.append(f"{where}: ride_height must be front or rear, got {rh!r}")
        src = p.get("source")
        if src is not None and not isinstance(src, str):
            out.append(f"{where}: source must be text")
    for ax in ("front", "rear"):
        n = sum(1 for p in pts if isinstance(p, Mapping) and p.get("ride_height") == ax)
        if n > 1:
            out.append(f"ground_clearance: {n} points give the {ax} ride height: mark one")
    return out


def parse_block(block: Any) -> GroundSpec:
    """The block parsed onto the defaults (``GroundSpecError`` with every issue when it does not validate): the five
    defaults first in their order (with the block's values where it sets them), then the user's points."""
    issues = validate_block(block)
    if issues:
        raise GroundSpecError(issues)
    b = dict(block or {})
    given = {str(p["id"]): p for p in (b.get("points") or [])}
    pts: list[ClearancePoint] = []
    for pid, name, kind, rh, where in DEFAULTS:
        g = given.pop(pid, None) or {}
        xyz = g.get("xyz")
        pts.append(ClearancePoint(pid, str(g.get("name") or name), str(g.get("kind") or kind),
                                  None if xyz is None else np.asarray(xyz, float),
                                  g["ride_height"] if "ride_height" in g else rh,   # null: the user cleared it
                                  str(g.get("source") or ""), True, where))
    for pid, g in given.items():
        xyz = g.get("xyz")
        pts.append(ClearancePoint(pid, str(g["name"]), str(g.get("kind", "chassis")),
                                  None if xyz is None else np.asarray(xyz, float), g.get("ride_height"),
                                  str(g.get("source") or ""), False, ""))
    # one ride-height point per axle: a user point that takes an axle takes it from the default
    for ax in ("front", "rear"):
        own = [p for p in pts if p.ride_height == ax]
        if len(own) > 1:
            for p in own:
                if p.default and any(not q.default for q in own):
                    p.ride_height = None
    hr = b.get("head_restraint_x_mm")
    return GroundSpec(pts, float(b.get("margin_mm", MARGIN_MM)), None if hr is None else float(hr))


def apply_changes(spec: GroundSpec, changes: Mapping[str, Any]) -> GroundSpec:
    """A new spec with the app's changes: ``points`` [{id?, name?, kind?, xyz? (null clears), ride_height?, source?,
    remove?}], ``margin_mm``, ``head_restraint_x_mm`` (null clears). A point without an id is added (its id from its
    name). ``GroundSpecError`` when the result does not validate."""
    block = spec.to_block()
    pts = {p["id"]: dict(p) for p in block.get("points", [])}
    order = [p["id"] for p in block.get("points", [])]
    for p in spec.points:                                  # the defaults keep their names and kinds as entries
        if p.default and p.id not in pts:
            pts[p.id] = {"id": p.id, "name": p.name, "kind": p.kind, **({"ride_height": p.ride_height}
                                                                         if p.ride_height else {})}
            order.append(p.id)
    issues: list[str] = []
    for ch in changes.get("points", []) or []:
        if not isinstance(ch, Mapping):
            issues.append("each point change must be a mapping")
            continue
        pid = ch.get("id")
        if not pid:
            nm = str(ch.get("name") or "").strip()
            if not nm:
                issues.append("a new clearance point needs a name")
                continue
            base, k = slug(nm), 2
            pid = base
            while pid in pts:
                pid, k = f"{base[:37]}_{k}", k + 1
            pts[pid] = {"id": pid, "name": nm, "kind": ch.get("kind", "aero")}
            order.append(pid)
        if pid not in pts:
            issues.append(f"no clearance point '{pid}'")
            continue
        if ch.get("remove"):
            if pid in DEFAULT_IDS:
                pts[pid].pop("xyz", None)                 # a default cannot go: it is cleared
                pts[pid].pop("source", None)
            else:
                pts.pop(pid)
                order.remove(pid)
            continue
        for k in ("name", "kind", "xyz", "ride_height", "source"):
            if k in ch:
                if k == "ride_height" and not ch[k]:
                    pts[pid][k] = None                  # kept as null: a default does not take its axle back
                elif ch[k] is None or ch[k] == "":
                    pts[pid].pop(k, None)
                else:
                    pts[pid][k] = list(ch[k]) if k == "xyz" else ch[k]
        if "xyz" in ch and "source" not in ch and ch.get("xyz") is not None:
            pts[pid]["source"] = "typed"
        if ch.get("ride_height") in ("front", "rear"):
            for oid, o in pts.items():                     # one point per axle
                if oid != pid and o.get("ride_height") == ch["ride_height"]:
                    o["ride_height"] = None
            for d in DEFAULTS:                              # a default not written yet that holds the axle
                if d[0] != pid and d[3] == ch["ride_height"] and d[0] not in pts:
                    pts[d[0]] = {"id": d[0], "name": d[1], "kind": d[2], "ride_height": None}
                    order.append(d[0])
    if issues:
        raise GroundSpecError(issues)
    new: dict[str, Any] = {"points": [pts[i] for i in order if i in pts]}
    m = changes.get("margin_mm", spec.margin_mm)
    if m is not None:
        new["margin_mm"] = m
    hr = changes["head_restraint_x_mm"] if "head_restraint_x_mm" in changes else spec.head_restraint_x_mm
    if hr is not None:
        new["head_restraint_x_mm"] = hr
    out = parse_block(new)
    # the block keeps the defaults as written by the user; to_block drops defaults never set
    return out


__all__ = ["AERO_KINDS", "CHECK_RULES", "ClearancePoint", "DEFAULTS", "DEFAULT_IDS", "GroundSpec", "GroundSpecError",
           "KINDS", "MARGIN_MM", "RULES", "T221_MM", "T251_JOUNCE_MM", "T251_TRAVEL_MM", "T821_FORWARD_MM",
           "T821_FRONT_MM", "T821_REAR_MM", "apply_changes", "parse_block", "slug", "validate_block"]
