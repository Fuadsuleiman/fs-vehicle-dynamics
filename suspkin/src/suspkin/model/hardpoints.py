"""Hardpoint file format (YAML) and validating loader. The format is documented in
``docs/hardpoint_format.md``; the checks follow s06 "Checks on the input hardpoints" and s12.

The loader is a user-facing boundary, so it raises ``HardpointError`` (with every problem listed and
the s12 status code of each) instead of returning a status. ``validate_corner_dict`` returns the same
issues without raising, for tools that want to report them.

All points are returned in the reference frame (ISO 8855, mm, s01), on the left-wheel template: a
right-side corner is mirrored with M = diag(1, −1, 1) and flagged ``mirrored=True`` (s01).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.geometry.primitives import column_normalised_cond, foot_on_axis
from suspkin.model.frames import (FRAMES, UNITS, direction_to_reference, mirror_right_to_left, rotation_from_axes,
                                  to_reference)
from suspkin.status import Status

Arr = NDArray[np.float64]

SCHEMA = "suspkin.hardpoints/1"

#: Meaning of every point key (s06 "The reference corner" symbols).
POINT_NAMES: dict[str, str] = {
    "LF": "lower wishbone front inboard pivot (chassis)",
    "LR": "lower wishbone rear inboard pivot (chassis)",
    "UF": "upper wishbone front inboard pivot (chassis)",
    "UR": "upper wishbone rear inboard pivot (chassis)",
    "LBJ": "lower ball joint (upright)",
    "UBJ": "upper ball joint (upright)",
    "TRO": "tie-rod (toe-link) outer ball joint (upright)",
    "TRI": "tie-rod (toe-link) inner ball joint: on the rack at rack travel 0, or fixed to the chassis",
    "WC": "wheel centre (upright)",
    "SP": "second point on the spin axis, inboard or outboard of WC (upright)",
    "CP": "optional locked contact point at design (upright); default: disc lowest point at design",
    "PO": "pushrod/pullrod outer end (on the arm or upright named by topology.rod.attach)",
    "PI": "pushrod/pullrod inner end (on the rocker)",
    "RA1": "rocker axis point 1 (chassis)",
    "RA2": "rocker axis point 2 (chassis)",
    "RD": "damper moving end (on the rocker, arm or upright named by topology.damper.attach)",
    "DC": "damper chassis end",
}

BODIES = ("lower_wishbone", "upper_wishbone", "upright")


class HardpointError(ValueError):
    """Raised by the loader when a hardpoint file fails validation. ``issues`` lists every problem."""

    def __init__(self, source: str, issues: list["Issue"]) -> None:
        self.issues = issues
        lines = "\n".join(f"  - [{i.status.value}] {i.message}" for i in issues)
        super().__init__(f"hardpoint file {source}: {len(issues)} problem(s):\n{lines}")


@dataclass(frozen=True)
class Issue:
    """One validation problem with its s12 status code."""

    status: Status
    message: str


@dataclass(frozen=True)
class RodSpec:
    """Push- or pullrod: ``kind`` is 'pushrod' or 'pullrod' (same equations, s06); ``attach`` is the
    body carrying PO: 'lower_wishbone', 'upper_wishbone' or 'upright'."""

    kind: str
    attach: str


@dataclass(frozen=True)
class Topology:
    """Corner topology. ``steering``: 'rack' (TRI slides along ``rack_axis``) or 'fixed_toe_link'
    (TRI fixed to the chassis). ``rod`` None means no rocker. ``damper_on``: 'rocker', a body name,
    or None (no damper)."""

    suspension: str
    steering: str
    rack_axis: Arr
    rod: RodSpec | None
    damper_on: str | None
    #: topology-specific options of the other corner topologies (suspkin.topology), e.g. the multilink element
    #: list; empty for the double wishbone
    options: dict[str, Any] = field(default_factory=dict)

    @property
    def has_rocker(self) -> bool:
        """True when a push/pullrod drives a rocker."""
        return self.rod is not None


@dataclass(frozen=True)
class CornerHardpoints:
    """One validated corner, reference frame, mm, left-wheel template."""

    corner_id: str
    side: str
    mirrored: bool
    points: dict[str, Arr]
    topology: Topology
    loaded_radius: float | None
    static_camber_deg: float | None
    static_toe_deg: float | None
    extra_points: dict[str, Arr] = field(default_factory=dict)
    warnings: tuple[str, ...] = ()
    name: str = ""
    #: user-typed link lengths (mm, key "I-J" of point keys); checked against the points (s06 input check 4)
    stated_lengths: dict[str, float] = field(default_factory=dict)
    #: free-form traceability metadata (e.g. spreadsheet IDs and Source column), not used by the solver
    provenance: dict[str, Any] = field(default_factory=dict)
    #: the corner's wheel spec beyond the loaded radius: ``rim_preset`` (options library rims.yaml) or ``rim``
    #: (rim parameters / profile, as in an envelope file), optional ``tyre``; used by the clearance check
    wheel_spec: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class HardpointFile:
    """A loaded file: metadata plus one corner or the two corners of an axle."""

    name: str
    source: str
    axle: str | None
    conventions: dict[str, Any]
    corners: dict[str, CornerHardpoints]
    path: str = ""
    #: optional vehicle-level data (wheelbase, CG height, c-factor, ...): {key: {value, unit, source}}
    vehicle: dict[str, Any] = field(default_factory=dict)
    #: optional file-level import metadata (importer, source hash, checks run)
    provenance: dict[str, Any] = field(default_factory=dict)

    def vehicle_value(self, key: str, default: float | None = None) -> float | None:
        """Numeric value of ``vehicle[key]`` (a bare number or a mapping with ``value``), else ``default``."""
        v = self.vehicle.get(key)
        if isinstance(v, Mapping):
            v = v.get("value")
        try:
            return default if v is None else float(v)
        except (TypeError, ValueError):
            return default


# ---------------------------------------------------------------------------- helpers

def _finite_vec(v: Any) -> Arr | None:
    try:
        a = np.asarray(v, dtype=float)
    except (TypeError, ValueError):
        return None
    if a.shape != (3,):
        return None
    return a


def _other(top: Topology):  # noqa: ANN202 - the topology definition of a non-double-wishbone corner, else None
    if top.suspension == "double_wishbone":
        return None
    from suspkin.topology import corner_topology   # local: the topology library imports this module
    return corner_topology(top.suspension)


def required_points(top: Topology) -> list[str]:
    """Point keys a topology needs (CP is optional)."""
    if _other(top) is not None:
        return _other(top).required_points(top)
    req = ["LF", "LR", "UF", "UR", "LBJ", "UBJ", "TRO", "TRI", "WC", "SP"]
    if top.rod is not None:
        req += ["PO", "PI", "RA1", "RA2"]
    if top.damper_on is not None:
        req += ["RD", "DC"]
    return req


def link_pairs(top: Topology) -> list[tuple[str, str, str]]:
    """(i, j, description) of every link and axis whose length must exceed 1 mm (s06 "Zero-length links")."""
    if _other(top) is not None:
        return _other(top).link_pairs(top)
    pairs = [("LF", "LR", "lower wishbone pivot axis"), ("UF", "UR", "upper wishbone pivot axis"),
             ("LF", "LBJ", "lower wishbone front leg"), ("LR", "LBJ", "lower wishbone rear leg"),
             ("UF", "UBJ", "upper wishbone front leg"), ("UR", "UBJ", "upper wishbone rear leg"),
             ("LBJ", "UBJ", "upright LBJ-UBJ"), ("LBJ", "TRO", "upright LBJ-TRO"),
             ("UBJ", "TRO", "upright UBJ-TRO"), ("TRO", "TRI", "tie rod / toe link"),
             ("WC", "SP", "spin axis WC-SP")]
    if top.rod is not None:
        pairs += [("PO", "PI", top.rod.kind), ("RA1", "RA2", "rocker axis")]
    if top.damper_on is not None:
        pairs.append(("RD", "DC", "damper"))
    return pairs


def _parse_topology(t: Any, issues: list[Issue], frame: str) -> Topology | None:
    if not isinstance(t, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology block missing or not a mapping"))
        return None
    susp = t.get("suspension", "double_wishbone")
    if susp != "double_wishbone":
        from suspkin.topology import CORNER_TOPOLOGIES, AXLE_TOPOLOGIES
        if susp in CORNER_TOPOLOGIES:
            return CORNER_TOPOLOGIES[susp].parse(t, issues, frame)
        hint = (f"; '{susp}' is an axle topology: describe it in a suspkin.axle/1 file (suspkin.topology.load_axle)"
                if susp in AXLE_TOPOLOGIES else "")
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.suspension '{susp}' not supported (corner "
                                                       f"topologies: {', '.join(sorted(CORNER_TOPOLOGIES))}){hint}"))
        return None
    st = t.get("steering")
    st_type = st.get("type") if isinstance(st, Mapping) else st
    axis = np.array([0.0, 1.0, 0.0])
    if st_type not in ("rack", "fixed_toe_link"):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE,
                            f"topology.steering must be 'rack' or 'fixed_toe_link', got {st_type!r}"))
    elif st_type == "rack" and isinstance(st, Mapping) and "axis" in st:
        a = _finite_vec(st["axis"])
        if a is None or not np.all(np.isfinite(a)) or np.linalg.norm(a) == 0.0:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.steering.axis must be a finite non-zero 3-vector"))
        else:
            axis = direction_to_reference(a / np.linalg.norm(a), frame)
    rod_t = t.get("rod")
    if isinstance(rod_t, Mapping) and rod_t.get("type") in (None, "none") and not rod_t.get("attach"):
        rod_t = None                    # {type: none}: no rod (as the STEP import's topology block writes it)
    rod: RodSpec | None = None
    if rod_t not in (None, "none", False):
        if not isinstance(rod_t, Mapping) or rod_t.get("type") not in ("pushrod", "pullrod") \
                or rod_t.get("attach") not in BODIES:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.rod must be {type: pushrod|pullrod, "
                                f"attach: {'|'.join(BODIES)}}} or none, got {rod_t!r}"))
        else:
            rod = RodSpec(str(rod_t["type"]), str(rod_t["attach"]))
    dmp = t.get("damper")
    on = dmp.get("attach") if isinstance(dmp, Mapping) else dmp
    if on in (None, "none", False):
        on = None
    elif on not in BODIES + ("rocker",):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.damper.attach must be rocker, "
                                                       f"{', '.join(BODIES)} or none, got {on!r}"))
        on = None
    elif on == "rocker" and rod is None:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.damper.attach = rocker needs a rod and rocker"))
    if st_type not in ("rack", "fixed_toe_link"):
        return None
    return Topology(str(susp), str(st_type), axis, rod, on)


def _frame_of(conv: Mapping[str, Any], issues: list[Issue]) -> str | Arr | None:
    """Frame name of ``FRAMES``, or the rotation of a ``CAD_AXES`` frame built from ``cad_axes``."""
    frame = str(conv["frame"]).upper()
    if frame == "CAD_AXES":
        ax = conv.get("cad_axes")
        if not isinstance(ax, Mapping) or "forward" not in ax or "up" not in ax:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "conventions.frame CAD_AXES needs cad_axes: "
                                                           "{forward: '+Z', up: '+Y'} (axis codes)"))
            return None
        try:
            return rotation_from_axes(ax["forward"], ax["up"])
        except ValueError as exc:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"conventions.cad_axes: {exc}"))
            return None
    if frame not in FRAMES:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"conventions.frame '{conv['frame']}' unknown; "
                                                       f"use one of {sorted(FRAMES) + ['CAD_AXES']}"))
        return None
    return frame


def _check_conventions(conv: Any, issues: list[Issue]) -> tuple[str | Arr, str, Arr] | None:
    if not isinstance(conv, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "conventions block (frame, units, origin) is missing"))
        return None
    bad = False
    for key in ("frame", "units", "origin"):
        if key not in conv or conv[key] in (None, ""):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"conventions.{key} is missing"))
            bad = True
    if bad:
        return None
    frame, units = _frame_of(conv, issues), str(conv["units"])
    if frame is None:
        bad = True
    if units not in UNITS:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"conventions.units '{units}' unknown; use {sorted(UNITS)}"))
        bad = True
    off = _finite_vec(conv.get("origin_offset", [0.0, 0.0, 0.0]))
    if off is None or not np.all(np.isfinite(off)):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "conventions.origin_offset must be a finite 3-vector"))
        bad = True
    return None if bad else (frame, units, off)  # type: ignore[return-value]


def _geometry_checks(P: dict[str, Arr], top: Topology, issues: list[Issue]) -> None:
    """Zero-length links, collinear bases (s06 input check 2)."""
    if _other(top) is not None:
        _other(top).geometry_checks(P, top, issues)
        return
    for i, j, what in link_pairs(top):
        L = float(np.linalg.norm(P[j] - P[i]))
        if L < 1.0:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE,
                                f"{what} {i}-{j} has length {L:.4g} mm (< 1 mm): zero-length link"))
    if any(i.status is Status.INPUT_OUT_OF_RANGE and "zero-length" in i.message for i in issues):
        return
    for bj, a, b, what in (("LBJ", "LF", "LR", "lower wishbone"), ("UBJ", "UF", "UR", "upper wishbone")):
        _, e, rad = foot_on_axis(P[bj], P[a], P[b])
        cn = column_normalised_cond(np.column_stack([e, P[bj] - P[a], np.cross(e, P[bj] - P[a])]))
        if rad < 1.0 or cn > 1e3:
            issues.append(Issue(Status.COLLINEAR_POINTS, f"{what} points {a}, {b}, {bj} are collinear "
                                                         f"(ball joint {rad:.3g} mm from the pivot axis)"))
    a, b = P["UBJ"] - P["LBJ"], P["TRO"] - P["LBJ"]
    cn = column_normalised_cond(np.column_stack([a, b, np.cross(a, b)]))
    if cn > 1e3:
        issues.append(Issue(Status.COLLINEAR_POINTS, f"upright points LBJ, UBJ, TRO are collinear "
                                                     f"(column-normalised cond {cn:.3g} > 1e3)"))
    if top.rod is not None:
        for pt in ["PI"] + (["RD"] if top.damper_on == "rocker" else []):
            _, e, rad = foot_on_axis(P[pt], P["RA1"], P["RA2"])
            if rad < 1.0:
                issues.append(Issue(Status.COLLINEAR_POINTS, f"rocker points RA1, RA2, {pt} are collinear "
                                                             f"({pt} {rad:.3g} mm from the rocker axis)"))


def _spin_axis(P: dict[str, Arr]) -> Arr:
    """Outward spin-axis unit vector a on the left template (s01: from C toward an outboard point)."""
    a = P["SP"] - P["WC"]
    a = a / np.linalg.norm(a)
    return a if a[1] >= 0 else -a


def disc_contact_point(C: Arr, a: Arr, radius: float, n: Arr | None = None) -> Arr:
    """Disc lowest point P = C + R_L û_P, û_P = (−n + (n·a)a)/‖…‖ (s02 "Contact point"). mm."""
    n = np.array([0.0, 0.0, 1.0]) if n is None else n
    u = -n + float(n @ a) * a
    return C + radius * u / np.linalg.norm(u)


def point_names(top: Topology | None) -> dict[str, str]:
    """Point keys a corner of topology ``top`` accepts, with their meaning (the double wishbone: ``POINT_NAMES``)."""
    if top is None or _other(top) is None:
        return POINT_NAMES
    return _other(top).point_names(top)


def _parse_points(raw: Mapping[str, Any], cid: str, issues: list[Issue],
                  names: Mapping[str, str] | None = None) -> dict[str, Arr]:
    names = POINT_NAMES if names is None else names
    pts: dict[str, Arr] = {}
    for k, v in raw.items():
        if k not in names:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: unknown point '{k}' "
                                                           f"(allowed: {', '.join(names)}; put others "
                                                           "under extra_points)"))
            continue
        a = _finite_vec(v)
        if a is None:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: point {k} must be a list of 3 numbers"))
        elif not np.all(np.isfinite(a)):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: point {k} has a non-finite value {v}"))
        else:
            pts[str(k)] = a
    return pts


def _parse_extra(raw: Mapping[str, Any], cid: str, issues: list[Issue]) -> dict[str, Arr]:
    extra: dict[str, Arr] = {}
    for k, v in raw.items():
        a = _finite_vec(v)
        if a is None or not np.all(np.isfinite(a)):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: extra point {k} is not a finite 3-vector"))
        else:
            extra[str(k)] = a
    return extra


def _parse_radius(wheel: Any, has_cp: bool, cid: str, issues: list[Issue]) -> float | None:
    R_L = wheel.get("loaded_radius") if isinstance(wheel, Mapping) else None
    if R_L is not None:
        try:
            R_L = float(R_L)
        except (TypeError, ValueError):
            R_L = float("nan")
        if not math.isfinite(R_L) or R_L <= 0.0:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: wheel.loaded_radius must be finite and > 0"))
    if R_L is None and not has_cp:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: give wheel.loaded_radius or point CP"))
    return R_L


def _parse_lengths(raw: Any, cid: str, issues: list[Issue], names: Mapping[str, str] | None = None) -> dict[str, float]:
    """Optional user-typed lengths ``{"TRO-TRI": 340.0}`` (file units); keys are two point keys."""
    out: dict[str, float] = {}
    if not raw:
        return out
    if not isinstance(raw, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: lengths must be a mapping 'I-J: value'"))
        return out
    for k, v in raw.items():
        ends = str(k).split("-")
        try:
            val = float(v)
        except (TypeError, ValueError):
            val = float("nan")
        if len(ends) != 2 or any(e not in (POINT_NAMES if names is None else names) for e in ends) \
                or not math.isfinite(val) or val <= 0:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: length '{k}: {v}' must be 'I-J: positive "
                                                           "number' with I, J point keys"))
        else:
            out[str(k)] = val
    return out


def validate_corner_dict(block: Mapping[str, Any], conventions: Mapping[str, Any]) -> tuple[
        list[Issue], CornerHardpoints | None]:
    """Validate one corner block of a hardpoint file. Returns (issues, corner or None)."""
    issues: list[Issue] = []
    conv = _check_conventions(conventions, issues)
    cid = str(block.get("id", "corner"))
    side = block.get("side")
    if side not in ("left", "right"):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: side must be 'left' or 'right', got {side!r}"))
    frame = conv[0] if conv else "ISO8855"
    top = _parse_topology(block.get("topology"), issues, frame)
    raw = block.get("points")
    if not isinstance(raw, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: points block missing"))
        return issues, None
    pts = _parse_points(raw, cid, issues, point_names(top))
    extra = _parse_extra(block.get("extra_points") or {}, cid, issues)
    if top is not None:
        missing = [k for k in required_points(top) if k not in raw]
        if missing:
            nm = point_names(top)
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: missing points {missing} for this topology "
                                                           f"({', '.join(nm.get(m, m) for m in missing)})"))
    R_L = _parse_radius(block.get("wheel") or {}, "CP" in raw, cid, issues)
    lengths = _parse_lengths(block.get("lengths"), cid, issues, point_names(top))
    align = block.get("alignment") or {}
    cam, toe = align.get("camber_deg"), align.get("toe_deg")
    for name, val in (("camber_deg", cam), ("toe_deg", toe)):
        if val is not None and not (isinstance(val, (int, float)) and math.isfinite(float(val))):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: alignment.{name} must be a finite number"))
    if issues or conv is None or top is None:
        return issues, None
    units_scale = UNITS[conv[1]]
    P = to_reference(pts, conv[0], conv[1], conv[2])
    X = to_reference(extra, conv[0], conv[1], conv[2]) if extra else {}
    if R_L is not None:
        R_L *= units_scale
    lengths = {k: v * units_scale for k, v in lengths.items()}
    mirrored = side == "right"
    if mirrored:
        P, X = mirror_right_to_left(P), mirror_right_to_left(X)
        if top.steering == "rack":
            top = Topology(top.suspension, top.steering, np.diag([1.0, -1.0, 1.0]) @ top.rack_axis, top.rod,
                           top.damper_on, top.options)
    _geometry_checks(P, top, issues)
    if issues:
        return issues, None
    warns = []
    if P["WC"][1] <= 0.0:
        warns.append("wheel centre is not at y > 0 on the left-wheel template; check side and frame")
    a = _spin_axis(P)
    if abs(a[2]) > 0.999:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"corner {cid}: spin axis nearly vertical (|a.n| > 0.999)"))
        return issues, None
    from suspkin.model.guards import corner_guards
    warns += [f"plausibility ({g.severity}): {g.text}" for g in corner_guards(P, top.suspension, top.rod is not None)]
    cam_geo = math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])))
    toe_geo = math.degrees(math.atan2(a[0], a[1]))
    for name, stated, geo in (("camber", cam, cam_geo), ("toe", toe, toe_geo)):
        if stated is not None and abs(float(stated) - geo) > 0.05:
            warns.append(f"stated static {name} {float(stated):+.3f} deg differs from the hardpoints "
                         f"({geo:+.3f} deg)")
    corner = CornerHardpoints(corner_id=cid, side=str(side), mirrored=mirrored, points=P, topology=top,
                              loaded_radius=R_L, static_camber_deg=None if cam is None else float(cam),
                              static_toe_deg=None if toe is None else float(toe), extra_points=X,
                              warnings=tuple(warns), name=str(block.get("name", "")), stated_lengths=lengths,
                              provenance=dict(block.get("provenance") or {}),
                              wheel_spec={k: v for k, v in (block.get("wheel") or {}).items()
                                          if k != "loaded_radius"} if isinstance(block.get("wheel"), Mapping) else {})
    return issues, corner


def load_hardpoints_dict(doc: Any, source: str = "<dict>") -> HardpointFile:
    """Validate a parsed hardpoint document. Raises ``HardpointError`` listing every problem."""
    issues: list[Issue] = []
    if not isinstance(doc, Mapping):
        raise HardpointError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "file is not a YAML mapping")])
    if doc.get("schema") == "suspkin.axle/1":       # review general #9: name the gap, not only the schema
        susp = (doc.get("topology") or {}).get("suspension") if isinstance(doc.get("topology"), Mapping) else None
        raise HardpointError(source, [Issue(Status.INPUT_OUT_OF_RANGE,
                                            f"an axle-topology file ({susp or 'suspkin.axle/1'}) where a corner "
                                            "hardpoint file is expected: this analysis takes one corner. An axle "
                                            "file works as a vehicle end (project corners: the vehicle run, loads, "
                                            "compliance, clearance, the checker) and with python -m suspkin axle | "
                                            "loads | clearance | design | check FILE")])
    if doc.get("schema") != SCHEMA:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"schema must be '{SCHEMA}', got {doc.get('schema')!r}"))
    conv = doc.get("conventions")
    blocks = doc.get("corners")
    if not isinstance(blocks, list) or not blocks or len(blocks) > 2:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "corners must be a list of one corner or the two corners "
                                                       "of an axle"))
        raise HardpointError(source, issues)
    corners: dict[str, CornerHardpoints] = {}
    for blk in blocks:
        if not isinstance(blk, Mapping):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "each corner must be a mapping"))
            continue
        iss, c = validate_corner_dict(blk, conv)
        issues += iss
        if c is None:
            continue
        found = [c]
        if blk.get("symmetric_partner"):
            # symmetric axle: the partner has the same left-template geometry (s01 mirroring), other side
            found.append(replace(c, corner_id=str(blk["symmetric_partner"]),
                                 side="right" if c.side == "left" else "left", mirrored=not c.mirrored))
        for cc in found:
            if cc.corner_id in corners:
                issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"duplicate corner id {cc.corner_id}"))
            corners[cc.corner_id] = cc
    if issues:
        raise HardpointError(source, issues)
    return HardpointFile(name=str(doc.get("name", "")), source=str(doc.get("source", "")), axle=doc.get("axle"),
                         conventions=dict(conv), corners=corners, path=source,
                         vehicle=dict(doc.get("vehicle") or {}), provenance=dict(doc.get("provenance") or {}))


def load_hardpoints(path: str | Path) -> HardpointFile:
    """Load and validate a hardpoint YAML file (format: docs/hardpoint_format.md).

    Returns a ``HardpointFile`` whose corners are in the reference frame (ISO 8855, mm, left template).
    Raises ``HardpointError`` with every problem (missing points, non-finite values, zero-length links,
    collinear wishbone/rocker/upright points, missing frame/units/origin metadata).
    """
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise HardpointError(str(path), [Issue(Status.INPUT_OUT_OF_RANGE, f"YAML syntax error: {exc}")]) from exc
    return load_hardpoints_dict(doc, str(path))
