"""Axle-level topologies: both wheels coupled in one constraint system (s06 constraint library; s03 roll centres of
rigid axles; Dixon §13 rigid axles, TC-DIX-11; Gillespie's solid-axle roll-centre constructions).

``solid_axle``: a rigid axle body (both wheel carriers) located by any mix of

* ``link`` / ``panhard``: a ball-ended rod chassis → axle, one distance row (four-link, three-link, Panhard rod);
* ``watts``: a Watt's linkage, a bell crank on an axle-fixed pivot axis (WB → WB + axis) with two rods to the chassis:
  the crank is rigid by five distances to its two axis points, each rod one distance (net: one constraint on the axle);
* ``leaf`` (Hotchkiss, leaf-spring equivalent): per side the SAE three-link front-half equivalent link, chassis eye →
  an axle-fixed equivalent point; the leaves' lateral stiffness as a point-on-plane row (the mid-seat point stays in
  the chassis centre plane, s06: "use a point-on-line or point-on-plane constraint instead" of a very long link); the
  leaf's wind-up stiffness as a held third driver (axle pitch), since wind-up is a compliant freedom.

**Steered solid axle** (``topology.steering`` on a solid axle; kinematics only): each wheel on a knuckle (stub axle)
turning about its kingpin KL_s → KU_s, two axle-fixed points (a revolute: WC_s by two distances to KL_s and KU_s, the
other knuckle points by Form B on (KL_s, KU_s, WC_s)); a track rod (tie rod) between the knuckle arms TA_L, TA_R (one
distance); the steer input is the drag link from a chassis point DL that slides along ``axis`` by the steer travel
``steer`` (mm, a mixed coordinate on a prismatic row, like the corner rack, s06) to a knuckle arm point. Grübler: two
knuckles (revolute), track rod and drag link (two spherical ends, one idle spin each), the slider (prismatic): one
more freedom, ``steer``. Steer angles are yaw sense (s04: left turn +, δ_L = −Δtoe_L, δ_R = +Δtoe_R); Ackermann %
by the s04 rule (ideal outer angle from the actual inner angle by the cot law) with T the distance between the
steer-axis ground intercepts and L the file's ``vehicle.wheelbase_mm``.

``twist_beam``: two trailing arms (left and right halves) on chassis bushes BL, BR, joined at the beam's shear centre
S, which they share (spherical); the beam twists about its own lateral axis, so the relative rotation of the halves
about x is blocked by one cross-product row (the second, about z, is redundant for a symmetric beam and is left out,
D48). In heave the halves turn together about BL–BR; in roll each turns about its bush–shear-centre line (the
classical semi-trailing-arm equivalence, tested).

Drivers (s06 driving coordinates, ``LinearDriver``): ``heave`` = mean wheel-centre height (mm from design, + up),
``roll`` = wheel-centre height difference z_L − z_R (mm); ``axle_sweep`` and ``solve_axle`` take the body roll φ in
degrees (s01: + right side down), z_L − z_R = −T_wc sin φ with T_wc the design wheel-centre track. Leaf axles add
``windup`` (axle pitch, held at design).

File format ``suspkin.axle/1`` (docs/TOPOLOGIES.md): conventions as for hardpoint files, free point names, a
``topology`` block listing the locators and springs, ``symmetric: true`` to mirror every ``*_L`` point to ``*_R``.
Units mm inside; outputs mm and degrees.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml
from numpy.typing import ArrayLike, NDArray

from suspkin.model.frames import MIRROR_Y, to_reference
from suspkin.model.hardpoints import Issue, _check_conventions, disc_contact_point
from suspkin.solver.constraints import Constraint, LinearDriver, MixedDistance, Parallel, PointOnPlane
from suspkin.solver.continuation import ContinuationOptions, continuation
from suspkin.solver.newton import solve_position
from suspkin.solver.paths import LinearPath
from suspkin.solver.system import ConstraintSystem
from suspkin.solver.velocity import factorise
from suspkin.status import Status
from suspkin.topology.base import GrublerCount, best_basis, distance, form_b, mobility_report

Arr = NDArray[np.float64]
SCHEMA = "suspkin.axle/1"
EZ = np.array([0.0, 0.0, 1.0])
DEG = 180.0 / math.pi
LOCATORS = ("link", "panhard", "watts", "leaf")


class AxleError(ValueError):
    """An axle file that fails validation; ``issues`` lists every problem."""

    def __init__(self, source: str, issues: list[Issue]) -> None:
        self.issues = issues
        super().__init__(f"axle file {source}: {len(issues)} problem(s):\n" +
                         "\n".join(f"  - [{i.status.value}] {i.message}" for i in issues))


@dataclass(frozen=True)
class AxleHardpoints:
    """A validated axle: points in the reference frame (mm), the topology block, the loaded radius."""

    name: str
    axle: str
    suspension: str
    topology: dict[str, Any]
    points: dict[str, Arr]
    loaded_radius: float
    warnings: tuple[str, ...] = ()
    source: str = ""
    vehicle: dict[str, Any] = field(default_factory=dict)
    conventions: dict[str, Any] = field(default_factory=dict)
    #: the anti-roll bar's left half (``suspkin.arb.ARBSpec``, reference frame) from the file's ``arb`` block, or None
    arb: Any = None
    #: the file's wheel block beyond the loaded radius (``rim_preset`` / ``rim``: the clearance rim, D53)
    wheel_spec: dict[str, Any] = field(default_factory=dict)


# ------------------------------------------------------------------------------------------------ loading

def _mirror_points(raw: Mapping[str, Any], conv: Any = None) -> dict[str, Any]:
    """Every *_L point without a *_R partner mirrored onto the right side. The mirror is the vehicle centre plane
    (s01: y = 0 of the reference frame, M = diag(1, −1, 1)), so in a file whose frame is not ISO the point is taken
    to the reference frame, mirrored and written back in the file's frame and units (audit-invariants #5: mirroring
    the file's own second coordinate is right only for an ISO-like frame with no lateral origin offset)."""
    from suspkin.model.frames import from_reference
    out = dict(raw)
    for k, v in raw.items():
        if k.endswith("_L") and f"{k[:-2]}_R" not in raw:
            if conv is None:
                out[f"{k[:-2]}_R"] = [v[0], -v[1], v[2]]
                continue
            try:
                r = to_reference({k: v}, conv[0], conv[1], conv[2])[k]
            except (TypeError, ValueError):
                out[f"{k[:-2]}_R"] = v            # not a 3-vector: reported by the point check below
                continue
            m = from_reference({k: r * np.array([1.0, -1.0, 1.0])}, conv[0], conv[1], conv[2])[k]
            out[f"{k[:-2]}_R"] = [float(x) for x in m]
    return out


def _need(top: Mapping[str, Any], pts: Mapping[str, Any], issues: list[Issue], bad: frozenset[str] = frozenset()
          ) -> None:
    """Every point a locator, spring or the twist beam names must exist."""
    names: list[tuple[str, str]] = [(k, "wheel") for k in ("WC_L", "SP_L", "WC_R", "SP_R")]
    for i, loc in enumerate(top.get("locators") or []):
        t = loc.get("type") if isinstance(loc, Mapping) else None
        if t in ("link", "panhard"):
            names += [(loc.get("chassis"), f"locator {i} chassis"), (loc.get("axle"), f"locator {i} axle")]
        elif t == "watts":
            names += [(loc.get("pivot"), f"watts {i} pivot")]
            names += [(n, f"watts {i} crank end") for n in loc.get("ends") or []]
            names += [(n, f"watts {i} chassis end") for n in loc.get("chassis") or []]
        elif t == "leaf":
            names += [(loc.get("eye"), f"leaf {i} eye"), (loc.get("seat"), f"leaf {i} seat")]
    for i, s in enumerate(top.get("springs") or []):
        if isinstance(s, Mapping):
            names += [(s.get("axle"), f"spring {i} axle end"), (s.get("chassis"), f"spring {i} chassis end")]
    st = top.get("steering")
    if isinstance(st, Mapping):
        kp = st.get("kingpins") or {"L": ["KL_L", "KU_L"], "R": ["KL_R", "KU_R"]}
        names += [(n, f"steering kingpin {s}") for s in ("L", "R") for n in (kp.get(s) or [])]
        names += [(n, "steering arm") for n in st.get("arms") or ("TA_L", "TA_R")]
        dl = st.get("drag_link") or {}
        names += [(dl.get("chassis"), "drag link chassis end"), (dl.get("arm"), "drag link arm end")]
    if top.get("suspension") == "twist_beam":
        names += [(top.get("bush_left", "B_L"), "left bush"), (top.get("bush_right", "B_R"), "right bush"),
                  (top.get("shear_centre", "S"), "shear centre")]
    for n, what in names:
        if n is None or n not in pts:
            if n is not None and n in bad:          # review parity F14: already reported as a non-numeric point
                continue
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"{what}: point {n!r} is not in points"))


def _parse_topology(top: Any, issues: list[Issue]) -> dict[str, Any] | None:
    if not isinstance(top, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology block missing or not a mapping"))
        return None
    susp = top.get("suspension")
    if susp not in ("solid_axle", "twist_beam"):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.suspension must be solid_axle or twist_beam, got "
                                                       f"{susp!r} (corner topologies go in suspkin.hardpoints/1 files)"))
        return None
    t = dict(top)
    if susp == "solid_axle":
        locs = t.get("locators")
        if not isinstance(locs, list) or not locs:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "a solid axle needs a list of locators (link, panhard, "
                                                           "watts, leaf)"))
            return None
        for i, loc in enumerate(locs):
            if not isinstance(loc, Mapping) or loc.get("type") not in LOCATORS:
                issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"locator {i}: type must be one of {list(LOCATORS)}"))
                return None
        n = _constraint_count(t)
        need = 3 if any(lc["type"] == "leaf" for lc in locs) else 4
        if n != need:
            what = "two leaf links + the lateral leaf stiffness leave heave, roll and wind-up" if need == 3 else \
                "an axle keeps two freedoms (heave and roll): 6 − 4 = 2"
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"solid axle: the locators remove {n} freedoms, {need} "
                                                           f"needed ({what}); {'add' if n < need else 'remove'} "
                                                           f"{abs(need - n)}"))
            return None
    if t.get("steering") is not None and _check_steering(t, issues) is None:
        return None
    for i, s in enumerate(t.get("springs") or []):
        if not isinstance(s, Mapping) or "axle" not in s or "chassis" not in s:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"spring {i} needs axle and chassis points"))
            return None
    return t


def _check_steering(t: dict[str, Any], issues: list[Issue]) -> dict[str, Any] | None:
    """Validate and normalise ``topology.steering`` of a steered solid axle (module docstring); None on an error."""
    st = t.get("steering")
    bad = None
    if t.get("suspension") != "solid_axle":
        bad = "steering: only a solid axle can be steered (a twist beam is not)"
    elif not isinstance(st, Mapping):
        bad = "steering must be a mapping {kingpins, arms, drag_link}"
    else:
        kp = st.get("kingpins") or {"L": ["KL_L", "KU_L"], "R": ["KL_R", "KU_R"]}
        arms = list(st.get("arms") or ("TA_L", "TA_R"))
        dl = st.get("drag_link")
        if not (isinstance(kp, Mapping) and all(isinstance(kp.get(s), (list, tuple)) and len(kp[s]) == 2
                                                for s in ("L", "R"))):
            bad = "steering.kingpins must be {L: [lower, upper], R: [lower, upper]} (axle-fixed kingpin points)"
        elif len(arms) != 2:
            bad = "steering.arms must name the two track-rod ends [left knuckle, right knuckle]"
        elif not (isinstance(dl, Mapping) and "chassis" in dl and "arm" in dl and "axis" in dl):
            bad = ("steering.drag_link must be {chassis, arm, axis}: the chassis end slides along axis by the steer "
                   "travel (the steer input)")
        elif not str(dl["arm"]).endswith(("_L", "_R")):
            bad = "steering.drag_link.arm must be a knuckle point named *_L or *_R (the side it steers)"
        else:
            try:
                ax = np.asarray(dl["axis"], float)
                if ax.shape != (3,) or not np.linalg.norm(ax) > 0:
                    raise ValueError
            except (TypeError, ValueError):
                bad = "steering.drag_link.axis must be a non-zero 3-vector"
    if bad:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, bad))
        return None
    t["steering"] = {"kingpins": {s: [str(x) for x in kp[s]] for s in ("L", "R")}, "arms": [str(a) for a in arms],
                     "drag_link": {"chassis": str(dl["chassis"]), "arm": str(dl["arm"]),
                                   "axis": [float(x) for x in dl["axis"]]}}
    return t["steering"]


def _constraint_count(t: Mapping[str, Any]) -> int:
    n = 0
    leaves = 0
    for loc in t.get("locators") or []:
        n += 1 if loc["type"] in ("link", "panhard", "watts") else 0
        leaves += loc["type"] == "leaf"
    return n + leaves + (1 if leaves else 0)


def axle_from_dict(doc: Any, source: str = "<dict>") -> AxleHardpoints:
    """Validate a parsed ``suspkin.axle/1`` document. Raises ``AxleError`` listing every problem."""
    issues: list[Issue] = []
    if not isinstance(doc, Mapping):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "file is not a YAML mapping")])
    if doc.get("schema") != SCHEMA:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"schema must be '{SCHEMA}', got {doc.get('schema')!r}"))
    conv = _check_conventions(doc.get("conventions"), issues)
    top = _parse_topology(doc.get("topology"), issues)
    raw = doc.get("points")
    if not isinstance(raw, Mapping):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "points block missing"))
        raise AxleError(source, issues)
    if doc.get("symmetric", False):
        raw = _mirror_points(raw, conv)
    pts: dict[str, Arr] = {}
    for k, v in raw.items():
        try:
            a = np.asarray(v, float)
            if a.shape != (3,) or not np.all(np.isfinite(a)):
                raise ValueError
            pts[str(k)] = a
        except (TypeError, ValueError):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"point {k} must be a finite 3-vector"))
    R_L = (doc.get("wheel") or {}).get("loaded_radius")
    try:
        R_L = float(R_L)
        if not math.isfinite(R_L) or R_L <= 0:
            raise ValueError
    except (TypeError, ValueError):
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "wheel.loaded_radius must be a positive number"))
        R_L = math.nan
    if top is not None:
        _need(top, pts, issues, frozenset(str(k) for k in raw) - set(pts))
    if issues or conv is None or top is None:
        raise AxleError(source, issues)
    from suspkin.model.frames import UNITS, direction_to_reference
    P = to_reference(pts, conv[0], conv[1], conv[2])
    # directions of the topology block are in the file's frame, as the corner's rack axis (audit-invariants #6)
    top = dict(top)
    if top.get("locators"):
        top["locators"] = [dict(lc, pivot_axis=[float(x) for x in direction_to_reference(
            np.asarray(lc["pivot_axis"], float), conv[0])]) if lc.get("type") == "watts" and "pivot_axis" in lc
            else lc for lc in top["locators"]]          # no pivot_axis: the default stays fore-aft (+x of ISO 8855)
    if top.get("steering") is not None:
        st = dict(top["steering"])
        st["drag_link"] = dict(st["drag_link"], axis=[float(x) for x in direction_to_reference(
            np.asarray(st["drag_link"]["axis"], float), conv[0])])
        top["steering"] = st
    R_L *= UNITS[conv[1]]
    warns = []
    if P["WC_L"][1] <= 0 or P["WC_R"][1] >= 0:
        warns.append("WC_L should be at y > 0 and WC_R at y < 0 (ISO: y left); check the frame and the L/R names")
    for a, b in (("WC_L", "SP_L"), ("WC_R", "SP_R")):
        if np.linalg.norm(P[a] - P[b]) < 1.0:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"spin axis {a}-{b} shorter than 1 mm"))
    for i, loc in enumerate(top.get("locators") or []):
        for c, ax in _locator_links(loc):
            if np.linalg.norm(P[c] - P[ax]) < 1.0:
                issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"locator {i} {c}-{ax} shorter than 1 mm: zero-length link"))
    if issues:
        raise AxleError(source, issues)
    from suspkin.topology.stiffness import StiffnessSpecError, leaf_rate, twist_beam_torsion
    try:                                             # stiffness specs checked at the boundary (parity phase)
        for i, loc in enumerate(top.get("locators") or []):
            if loc.get("type") == "leaf" and loc.get("rate") is not None:
                leaf_rate(loc["rate"])
        if top["suspension"] == "twist_beam":
            twist_beam_torsion(top.get("beam"), 1.0)
    except StiffnessSpecError as exc:
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, f"stiffness: {exc}")]) from None
    arb = _axle_arb(doc.get("arb"), top, P, conv, source) if doc.get("arb") is not None else None
    return AxleHardpoints(str(doc.get("name", "")), str(doc.get("axle", "rear")), top["suspension"], dict(top), P,
                          float(R_L), tuple(warns), source, dict(doc.get("vehicle") or {}),
                          dict(doc.get("conventions") or {}), arb,
                          {k: v for k, v in (doc.get("wheel") or {}).items() if k != "loaded_radius"})


def _axle_arb(block: Any, top: Mapping[str, Any], P: Mapping[str, Arr], conv: Any, source: str) -> Any:
    """The ``arb`` block of an axle file (review parity F4): a ``suspkin.arb/1`` mapping for the bar's LEFT half
    (``points: {rocker_end, lever_end, junction, bearing}`` in the file's frame and units, ``stiffness``,
    ``type``); ``attach`` defaults to ``axle`` on a solid axle; a twist beam needs ``points:A,B,C`` of its left half
    (mirrored onto the right half by ``arb.kinematics.mirrored_attach``). Raises ``AxleError``."""
    from suspkin.arb.model import POINT_KEYS, ARBError, arb_from_dict
    if not isinstance(block, Mapping):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "arb must be a mapping (suspkin.arb/1 form)")])
    d = dict(block)
    d.setdefault("attach", "axle" if top["suspension"] == "solid_axle" else "")
    d.setdefault("schema", "suspkin.arb/1")
    att = str(d["attach"])
    if top["suspension"] == "twist_beam" and not att.startswith("points:"):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "arb on a twist beam: attach must be "
                                       "'points:A,B,C' (three points of the left half, e.g. points:WC_L,SP_L,SS_L)")])
    if att.startswith("points:"):
        miss = [n for n in att[7:].split(",") if n not in P]
        if miss:
            raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, f"arb attach: points {miss} are not in points")])
    pts = d.get("points")
    if not isinstance(pts, Mapping) or set(POINT_KEYS) - set(pts):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, f"arb.points must give {list(POINT_KEYS)}")])
    try:
        ref = to_reference({k: pts[k] for k in POINT_KEYS}, conv[0], conv[1], conv[2])
    except (TypeError, ValueError):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "arb.points must be [x, y, z] each")]) from None
    d["points"] = {k: [float(x) for x in v] for k, v in ref.items()}
    if isinstance(d.get("stiffness"), Mapping) and "at_wheels_Nm_per_deg" in d["stiffness"]:
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "arb.stiffness on an axle file: give "
                                       "at_bar_Nm_per_deg or bar {od_mm, ...} (at_wheels sizing is corner-only)")])
    try:
        spec = arb_from_dict(d, f"{source}: arb")
    except ARBError as exc:
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, str(exc))]) from None
    if not math.isfinite(spec.stiffness.k_Nmm_per_rad):
        raise AxleError(source, [Issue(Status.INPUT_OUT_OF_RANGE, "arb.stiffness on an axle file: give "
                                       "at_bar_Nm_per_deg or bar {od_mm, ...} (at_wheels sizing is corner-only)")])
    return spec


def _locator_links(loc: Mapping[str, Any]) -> list[tuple[str, str]]:
    if loc["type"] in ("link", "panhard"):
        return [(loc["chassis"], loc["axle"])]
    if loc["type"] == "watts":
        return list(zip(loc["chassis"], loc["ends"]))
    if loc["type"] == "leaf":
        return [(loc["eye"], loc["seat"])]
    return []


def load_axle(path: str | Path) -> AxleHardpoints:
    """Load and validate a ``suspkin.axle/1`` YAML file."""
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise AxleError(str(path), [Issue(Status.INPUT_OUT_OF_RANGE, f"YAML syntax error: {exc}")]) from exc
    return axle_from_dict(doc, str(path))


# ------------------------------------------------------------------------------------------------ model

@dataclass
class AxleModel:
    """An axle ready to solve (cf. ``CornerModel``). ``bodies`` maps each rigid wheel-carrying body to its points
    (one ``axle`` body for a solid axle, ``left`` and ``right`` halves for a twist beam). ``track_wc`` is the design
    wheel-centre track (mm). ``springs`` maps a spring name to its mixed coordinate."""

    hardpoints: AxleHardpoints
    system: ConstraintSystem
    q0: Arr
    p0: dict[str, float]
    drivers: tuple[str, ...]
    design_driver_values: dict[str, float]
    loaded_radius: float
    track_wc: float
    bodies: dict[str, tuple[str, ...]]
    springs: dict[str, str]
    grubler: GrublerCount
    basis_cond: dict[str, float] = field(default_factory=dict)
    notes: dict[str, Any] = field(default_factory=dict)

    @property
    def topology_name(self) -> str:
        return self.hardpoints.suspension

    def travel(self, heave_mm: float = 0.0, roll_deg: float = 0.0, windup_mm: float = 0.0,
               steer_mm: float = 0.0) -> dict[str, float]:
        """Driver travel for a heave (mm, + up), body roll (deg, + right side down) and, on a steered axle, the
        drag-link chassis end's travel along its axis (mm)."""
        t = {"heave": float(heave_mm), "roll": -self.track_wc * math.sin(math.radians(roll_deg))}
        if "windup" in self.drivers:
            t["windup"] = float(windup_mm)
        if "steer" in self.drivers:
            t["steer"] = float(steer_mm)
        return t

    def params(self, **travel: float) -> dict[str, float]:
        """Parameters with each driver target = design value + travel (mm)."""
        p = dict(self.p0)
        for k, v in travel.items():
            if k not in self.drivers:
                raise KeyError(f"'{k}' is not a driver of this axle (drivers: {self.drivers})")
            p[f"drv:{k}"] = self.design_driver_values[k] + float(v)
        return p

    @property
    def mobility(self) -> int:
        return self.system.n - self.system.rank_kinematic(self.q0, self.p0)

    def mobility_report(self):  # noqa: ANN201
        """Grübler against the numerical rank, with redundant rows named (``topology.base.mobility_report``)."""
        return mobility_report(self.system, self.q0, self.p0, self.grubler)


def _wheel_points(P: dict[str, Arr], R_L: float) -> None:
    for s, sgn in (("L", 1.0), ("R", -1.0)):
        if f"CP_{s}" not in P:
            a = P[f"SP_{s}"] - P[f"WC_{s}"]
            a = a / np.linalg.norm(a)
            a = a if a[1] * sgn >= 0 else -a
            P[f"CP_{s}"] = disc_contact_point(P[f"WC_{s}"], a, R_L)


def _drivers(P: dict[str, Arr], params: dict[str, float], extra: Sequence[Constraint] = ()) -> tuple[list[Constraint], dict[str, float]]:
    cons: list[Constraint] = [
        LinearDriver((("WC_L", 0.5 * EZ), ("WC_R", 0.5 * EZ)), "drv:heave", label="driver heave (mean wheel-centre z)"),
        LinearDriver((("WC_L", EZ), ("WC_R", -EZ)), "drv:roll", label="driver roll (z_L - z_R)")]
    design = {"heave": 0.5 * float(P["WC_L"][2] + P["WC_R"][2]), "roll": float(P["WC_L"][2] - P["WC_R"][2])}
    cons += list(extra)
    for k, v in design.items():
        params[f"drv:{k}"] = v
    return cons, design


def _springs(top: Mapping[str, Any], P: dict[str, Arr], fixed: dict[str, Arr], moving: list[str],
             scalars: list[str]) -> tuple[list[Constraint], dict[str, str]]:
    cons: list[Constraint] = []
    out: dict[str, str] = {}
    for i, s in enumerate(top.get("springs") or []):
        name = str(s.get("name", f"spring{i + 1}"))
        sc = f"s_{name}"
        fixed.setdefault(s["chassis"], P[s["chassis"]])
        scalars.append(sc)
        out[name] = sc
        cons.append(MixedDistance(s["chassis"], s["axle"], sc, float(np.linalg.norm(P[s["axle"]] - P[s["chassis"]])),
                                  label=f"spring {name}"))
    return cons, out


def build_axle(ah: AxleHardpoints) -> AxleModel:
    """Build the natural-coordinate model of an axle (module docstring). Raises ``ValueError`` only for a programming
    error; geometric problems are reported by ``AxleModel.mobility_report`` and the diagnostics."""
    P = {k: v.copy() for k, v in ah.points.items()}
    try:
        _wheel_points(P, ah.loaded_radius)
        if ah.suspension == "solid_axle":
            return _build_solid(ah, P)
        return _build_twist_beam(ah, P)
    except (np.linalg.LinAlgError, ZeroDivisionError, FloatingPointError, ValueError) as exc:
        raise AxleError(ah.source or ah.name, [Issue(Status.COLLINEAR_POINTS, _degenerate_message(ah, exc))]) from None


def _degenerate_message(ah: AxleHardpoints, exc: Exception) -> str:
    """Input error for a geometric degeneracy while building an axle (review general #14): name the likely points
    (coincident or collinear points of one body, a zero-length or degenerate link) instead of a raw LinAlgError."""
    P = ah.points
    keys = list(P)
    close = [(a, b, float(np.linalg.norm(P[a] - P[b]))) for i, a in enumerate(keys) for b in keys[i + 1:]
             if np.linalg.norm(P[a] - P[b]) < 1.0]
    hints = [f"{a} and {b} are {d:.3g} mm apart" for a, b, d in close[:6]]
    top = ah.topology
    if ah.suspension == "twist_beam":
        S, BL, BR = top.get("shear_centre", "S"), top.get("bush_left", "B_L"), top.get("bush_right", "B_R")
        for side, bush in (("L", BL), ("R", BR)):
            a, b = P[S] - P[bush], P[f"WC_{side}"] - P[bush]
            if np.linalg.norm(np.cross(a, b)) < 1e-6 * max(1.0, np.linalg.norm(a) * np.linalg.norm(b)):
                hints.append(f"the {side} half's bush {bush}, shear centre {S} and wheel centre WC_{side} are "
                             "collinear (the half has no defined plane)")
    msg = (f"the {ah.suspension} geometry is degenerate ({type(exc).__name__}: {exc}); "
           + ("; ".join(hints) if hints else "check for coincident or collinear points on one body and for links "
              "whose ends coincide") + "; move the named points apart")
    return msg


def _build_solid(ah: AxleHardpoints, P: dict[str, Arr]) -> AxleModel:
    top = ah.topology
    params: dict[str, float] = {}
    basis: dict[str, float] = {}
    fixed: dict[str, Arr] = {}
    scalars: list[str] = []
    axle_pts = ["WC_L", "WC_R", "SP_L", "SP_R", "CP_L", "CP_R"]
    P["AC"] = 0.5 * (P["WC_L"] + P["WC_R"])
    axle_pts.append("AC")
    crank: list[str] = []
    cons: list[Constraint] = []
    bodies_j = {"revolute": 0, "spherical": 0}
    n_bodies, idle = 1, 0
    leaves: list[Mapping[str, Any]] = []
    for i, loc in enumerate(top["locators"]):
        t = loc["type"]
        if t in ("link", "panhard"):
            axle_pts.append(loc["axle"])
            fixed[loc["chassis"]] = P[loc["chassis"]]
            cons.append(distance(loc["chassis"], loc["axle"], P, params, f"{t} {loc.get('name', i)}"))
            n_bodies += 1
            bodies_j["spherical"] += 2
            idle += 1
        elif t == "watts":
            wb = loc["pivot"]
            ax = np.asarray(loc.get("pivot_axis", [1.0, 0.0, 0.0]), float)
            wa = f"{wb}_AX"
            P[wa] = P[wb] + 100.0 * ax / np.linalg.norm(ax)
            axle_pts += [wb, wa]
            e1, e2 = loc["ends"]
            c1, c2 = loc["chassis"]
            crank += [e1, e2]
            # crank on the axle-fixed axis WB → WA: end 1 on its circle (two distances to axis points), end 2 rigid
            # on the crank by Form B on (WB, WA, end 1) (the ends and WB are often collinear, so not three distances)
            cons += [distance(e1, wb, P, params, "watts crank"), distance(e1, wa, P, params, "watts crank")]
            row, c = form_b(e2, (wb, wa, e1), P, f"{e2} on watts crank (Form B)")
            cons.append(row)
            basis[f"watts:{e2}"] = c
            for c, e in ((c1, e1), (c2, e2)):
                fixed[c] = P[c]
                cons.append(distance(c, e, P, params, f"watts rod {c}"))
            n_bodies += 3
            bodies_j["revolute"] += 1
            bodies_j["spherical"] += 4
            idle += 2
        elif t == "leaf":
            axle_pts.append(loc["seat"])
            fixed[loc["eye"]] = P[loc["eye"]]
            cons.append(distance(loc["eye"], loc["seat"], P, params, f"leaf {loc.get('side', i)} equivalent link"))
            leaves.append(loc)
            n_bodies += 1
            bodies_j["spherical"] += 2
            idle += 1
    if leaves:
        P["LAT"] = np.mean([P[lc["seat"]] for lc in leaves], axis=0)
        P["LAT"][1] = 0.5 * (P[leaves[0]["seat"]][1] + P[leaves[-1]["seat"]][1])
        axle_pts.append("LAT")
        params["h:leaf_lateral"] = 0.0
        cons.append(PointOnPlane("LAT", P["LAT"].copy(), np.array([0.0, 1.0, 0.0]), "h:leaf_lateral",
                                 label="leaf lateral stiffness (mid-seat point in its plane)"))
        bodies_j["inplane"] = 1
        P["PN"] = P["AC"] + np.array([100.0, 0.0, 0.0])
        axle_pts.append("PN")
    leaf_springs = []
    for lc in leaves:                                # a leaf with a rate is also the spring (topology.stiffness)
        if lc.get("rate") is not None:
            side = str(lc.get("side", lc["seat"]))
            top_pt = f"LEAFTOP_{lc['seat']}"
            P[top_pt] = P[lc["seat"]] + np.array([0.0, 0.0, 1000.0])
            leaf_springs.append({"name": f"leaf_{side}", "axle": lc["seat"], "chassis": top_pt})
    if leaf_springs:
        top = dict(top, springs=list(top.get("springs") or []) + leaf_springs)
    for s in top.get("springs") or []:
        axle_pts.append(s["axle"])
    steer = top.get("steering")
    knuckles: dict[str, list[str]] = {}
    if steer:                                        # steered solid axle (module docstring)
        dl = steer["drag_link"]
        for s, ta in zip(("L", "R"), steer["arms"]):
            kl, ku = steer["kingpins"][s]
            knuckles[s] = [f"WC_{s}", kl, ku, f"SP_{s}", f"CP_{s}", ta]
            if dl["arm"].endswith(f"_{s}") and dl["arm"] not in knuckles[s]:
                knuckles[s].append(dl["arm"])
            axle_pts += [kl, ku]
        kn_only = {k for v in knuckles.values() for k in v} - {k for s in ("L", "R") for k in steer["kingpins"][s]}
        axle_pts = [k for k in axle_pts if k not in kn_only]
    axle_pts = list(dict.fromkeys(axle_pts))
    b3, cn = best_basis(P, axle_pts)
    basis["axle"] = cn
    body = [distance(b3[0], b3[1], P, params, "axle"), distance(b3[0], b3[2], P, params, "axle"),
            distance(b3[1], b3[2], P, params, "axle")]
    for k in axle_pts:
        if k not in b3:
            row, c = form_b(k, b3, P, f"{k} on axle (Form B)")
            body.append(row)
            basis[f"axle:{k}"] = c
    moving = axle_pts + crank
    if steer:
        from suspkin.solver.constraints import RackPrismatic, ScalarDriver
        for s, pts in knuckles.items():
            wc, kl, ku = pts[0], pts[1], pts[2]
            cons += [distance(wc, kl, P, params, f"knuckle {s} kingpin"), distance(wc, ku, P, params, f"knuckle {s} "
                                                                                                    "kingpin")]
            for k in pts[3:]:
                row, c = form_b(k, (kl, ku, wc), P, f"{k} on knuckle {s} (Form B)")
                cons.append(row)
                basis[f"knuckle_{s}:{k}"] = c
            moving += [wc] + list(pts[3:])
        ta_l, ta_r = steer["arms"]
        cons.append(distance(ta_l, ta_r, P, params, "track rod"))
        dl = steer["drag_link"]
        dc = dl["chassis"]
        moving.append(dc)
        scalars.append("steer")
        cons += [RackPrismatic(dc, P[dc].copy(), np.asarray(dl["axis"], float), "steer",
                               label="drag link chassis end (prismatic)"),
                 distance(dc, dl["arm"], P, params, "drag link"),
                 ScalarDriver("steer", "drv:steer", label="driver steer (drag-link travel)")]
        params["drv:steer"] = 0.0
        n_bodies += 5
        bodies_j["revolute"] += 2
        bodies_j["spherical"] += 4
        bodies_j["prismatic"] = 1
        idle += 2
    moving = list(dict.fromkeys(moving))
    spr, springs = _springs(top, P, fixed, moving, scalars)
    extra: list[Constraint] = []
    if leaves:
        extra.append(LinearDriver((("PN", EZ), ("AC", -EZ)), "drv:windup", label="driver wind-up (axle pitch held)"))
    drv, design = _drivers(P, params, extra)
    if leaves:
        design["windup"] = float(P["PN"][2] - P["AC"][2])
        params["drv:windup"] = design["windup"]
    if steer:
        design["steer"] = 0.0
    cons = body + cons + spr + drv
    sig = [(b3[0], b3[1], b3[2], "WC_L")]
    system = ConstraintSystem(moving, scalars, fixed, cons, params, sig, upright_keys=tuple(axle_pts))
    vals: dict[str, Any] = {k: P[k] for k in moving}
    if steer:
        vals["steer"] = 0.0
    for name, sc in springs.items():
        s = next(x for x in top["springs"] if str(x.get("name", "")) == name or f"s_{x.get('name')}" == sc) \
            if any("name" in x for x in top["springs"]) else top["springs"][list(springs).index(name)]
        vals[sc] = float(np.linalg.norm(P[s["axle"]] - P[s["chassis"]]))
    q0 = system.pack(vals)
    g = GrublerCount(n_bodies, {k: v for k, v in bodies_j.items() if v}, idle,
                     "axle body + locator links (one idle spin each); leaf wind-up held by a driver")
    drivers = ("heave", "roll") + (("windup",) if leaves else ()) + (("steer",) if steer else ())
    from suspkin.topology.stiffness import leaf_rate
    rates = {f"leaf_{lc.get('side', lc['seat'])}": leaf_rate(lc["rate"]) for lc in leaves if lc.get("rate") is not None}
    return AxleModel(ah, system, q0, dict(params), drivers, design, ah.loaded_radius,
                     float(np.linalg.norm(P["WC_L"] - P["WC_R"])),
                     {"axle": tuple(axle_pts), **{f"knuckle_{s}": tuple(v) for s, v in knuckles.items()}}, springs, g,
                     basis,
                     {"basis": b3, "locators": [lc["type"] for lc in top["locators"]], "spring_models": rates,
                      "steering": steer,
                      "spring_points": {str(x.get("name")): (x["axle"], x["chassis"]) for x in top.get("springs") or []}})


def _build_twist_beam(ah: AxleHardpoints, P: dict[str, Arr]) -> AxleModel:
    top = ah.topology
    BL, BR, S = top.get("bush_left", "B_L"), top.get("bush_right", "B_R"), top.get("shear_centre", "S")
    params: dict[str, float] = {}
    basis: dict[str, float] = {}
    fixed = {BL: P[BL], BR: P[BR]}
    scalars: list[str] = []
    P["AL"] = P[S] + np.array([0.0, 100.0, 0.0])
    P["AR"] = P[S] - np.array([0.0, 100.0, 0.0])
    cons: list[Constraint] = []
    bodies: dict[str, tuple[str, ...]] = {}
    moving = [S]
    spring_side = {s["axle"]: ("L" if s["axle"].endswith("_L") else "R") for s in top.get("springs") or []}
    for side, bush in (("L", BL), ("R", BR)):
        wc = f"WC_{side}"
        cons += [distance(S, bush, P, params, "beam"), distance(wc, bush, P, params, "beam"),
                 distance(wc, S, P, params, "beam")]
        pts = [f"SP_{side}", f"CP_{side}", f"A{side}"] + [k for k, sd in spring_side.items() if sd == side]
        for k in pts:
            row, c = form_b(k, (bush, S, wc), P, f"{k} on {side} half (Form B)")
            cons.append(row)
            basis[f"{side}:{k}"] = c
        moving += [wc] + pts
        bodies["left" if side == "L" else "right"] = (wc, S, *pts)
    cons.append(Parallel(("AL", S), ("AR", S), (0,), 100.0 * 100.0,
                         label="beam twist (relative rotation of the halves about x blocked)"))
    spr, springs = _springs(top, P, fixed, moving, scalars)
    drv, design = _drivers(P, params)
    cons += spr + drv
    # branch: the shear centre on its side of the bush axis (a fixed point above the left bush makes the tetrad); the
    # halves' own tetrads would flip legitimately in roll, when a wheel centre crosses the B_L, S, B_R plane
    fixed["B_UP"] = P[BL] + np.array([0.0, 0.0, 100.0])
    sig = [(BL, BR, S, "B_UP")]
    system = ConstraintSystem(moving, scalars, fixed, cons, params, sig, upright_keys=bodies["left"])
    vals: dict[str, Any] = {k: P[k] for k in moving}
    for s in top.get("springs") or []:
        vals[springs[str(s.get("name", f"spring{(top['springs']).index(s) + 1}"))]] = \
            float(np.linalg.norm(P[s["axle"]] - P[s["chassis"]]))
    q0 = system.pack(vals)
    g = GrublerCount(2, {"spherical": 3, "inplane": 1}, 0, "beam halves on two bushes, shared shear centre, one "
                                                          "bending constraint (D48)")
    from suspkin.topology.stiffness import twist_beam_torsion
    tors = twist_beam_torsion(top.get("beam"), float(np.linalg.norm(P[BL] - P[BR])))
    return AxleModel(ah, system, q0, dict(params), ("heave", "roll"), design, ah.loaded_radius,
                     float(np.linalg.norm(P["WC_L"] - P["WC_R"])), bodies, springs, g, basis,
                     {"bushes": (BL, BR), "shear_centre": S, "beam_torsion": tors,
                      "spring_points": {str(x.get("name")): (x["axle"], x["chassis"]) for x in top.get("springs") or []}})


# ------------------------------------------------------------------------------------------------ solve

@dataclass
class AxlePose:
    """A solved axle state: q, parameters, status and dq/d(driver) for every driver; q″ for heave."""

    model: AxleModel
    travel: dict[str, float]
    q: Arr
    p: dict[str, float]
    status: Status
    qd: dict[str, Arr] = field(default_factory=dict)
    qdd: Arr | None = None
    message: str = ""

    @property
    def ok(self) -> bool:
        return self.status is Status.OK and bool(self.qd)


def solve_axle(model: AxleModel, q_start: ArrayLike | None = None, heave_mm: float = 0.0, roll_deg: float = 0.0,
               windup_mm: float = 0.0, steer_mm: float = 0.0) -> AxlePose:
    """Solve the axle at a heave (mm), body roll (deg) and, on a steered axle, steer travel (mm): Newton from ``q_start`` (default design), Algorithm C from
    design on failure (s06); residual check (s12); exact derivatives per driver (s07). Never raises."""
    trav = model.travel(heave_mm, roll_deg, windup_mm, steer_mm)
    p = model.params(**trav)
    S = model.system
    q0 = model.q0 if q_start is None else np.asarray(q_start, float)
    res = solve_position(S, q0, p)
    q, st, msg = res.q, res.status, res.message
    if not res.ok:
        base = {f"drv:{d}": model.design_driver_values[d] for d in model.drivers}
        path = LinearPath(base, {f"drv:{d}": v for d, v in trav.items()})
        cr = continuation(S, model.q0, path, 1.0, 0.0, (), ContinuationOptions(h0=0.1, h_max=0.25))
        if cr.status is not Status.OK:
            return AxlePose(model, trav, np.asarray(q), p, cr.status, message=cr.message)
        q, st, msg = cr.points[-1].q, Status.OK, ""
    chk = S.checksum(q, p)
    if chk > 1e-6:
        return AxlePose(model, trav, q, p, Status.ACCURACY_LOST, message=f"checksum {chk:.3e} mm after solve")
    fac = factorise(S, q, p)
    if fac.status is not Status.OK:
        return AxlePose(model, trav, q, p, fac.status, message="singular Jacobian at the solved pose")
    qd = {d: fac.solve(S.nu(q, p, {f"drv:{d}": 1.0})) for d in model.drivers}
    qdd = fac.solve(S.gamma(q, qd["heave"], p, {"drv:heave": 1.0}))
    return AxlePose(model, trav, q, p, st, qd, qdd, msg)


# ------------------------------------------------------------------------------------------------ outputs

#: axle-sweep columns and units (registered in suspkin.app.channels)
AXLE_UNITS: dict[str, str] = {
    "heave_mm": "mm", "roll_deg": "deg",
    **{f"{k}_{s}": u for s in ("L", "R") for k, u in (
        ("camber_deg", "deg"), ("toe_deg", "deg"), ("wc_x_mm", "mm"), ("wc_y_mm", "mm"), ("wc_z_mm", "mm"),
        ("half_track_change_mm", "mm"), ("wheel_recession_mm", "mm"), ("bump_camber_deg_per_m", "deg/m"),
        ("bump_steer_deg_per_m", "deg/m"), ("svic_x_mm", "mm"), ("svic_z_mm", "mm"), ("anti_driving_pct", "%"),
        ("anti_braking_pct", "%"), ("spring_length_mm", "mm"), ("spring_mr_single_wheel", "-"),
        ("spring_mr_heave", "-"), ("steer_deg", "deg"))},
    "axle_roll_deg": "deg", "axle_steer_deg": "deg", "axle_pitch_deg": "deg", "axle_sway_mm": "mm",
    "axle_surge_mm": "mm", "roll_centre_y_mm": "mm", "roll_centre_z_mm": "mm", "roll_axis_inclination_deg": "deg",
    "roll_scrub_height_mm": "mm", "roll_steer_deg_per_deg": "deg/deg", "roll_camber_deg_per_deg": "deg/deg",
    "track_change_mm": "mm",
    "beam_twist_deg": "deg", "krc_y_mm": "mm", "krc_z_mm": "mm",
    "steer_travel_mm": "mm", "ackermann_pct": "%", "steer_axis_track_mm": "mm",
}


def wheel_body(model: AxleModel, side: str) -> tuple[str, ...]:
    """The rigid body that carries wheel ``side`` ('L' or 'R'): its knuckle on a steered axle, else the axle body
    (solid axle) or the twist-beam half."""
    b = model.bodies
    return b.get(f"knuckle_{side}", b.get("axle", b.get("left" if side == "L" else "right")))


def _rotation_from(model: AxleModel, q: Arr, body: Sequence[str]) -> Arr:
    """Rotation of a body from design (Kabsch on its points)."""
    X, X0 = model.system.state(q), model.system.state(model.q0)
    A = np.array([X0.pt(k) for k in body])
    B = np.array([X.pt(k) for k in body])
    A -= A.mean(axis=0)
    B -= B.mean(axis=0)
    U, _, Vt = np.linalg.svd(A.T @ B)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ np.diag([1.0, 1.0, d]) @ U.T


def _side_wheel(X, X0, V, side: str, R_L: float):  # noqa: ANN001, ANN202
    """Spin axis (outward), camber, toe (physical: the right wheel through the s01 mirror) and their rates."""
    from suspkin.outputs.wheel import camber as _camber, contact_point_disc
    sgn = 1.0 if side == "L" else -1.0
    M = np.eye(3) if side == "L" else MIRROR_Y

    def axis(Y):  # noqa: ANN001, ANN202
        a = Y.pt(f"SP_{side}") - Y.pt(f"WC_{side}")
        a = a / np.linalg.norm(a)
        return a if a[1] * sgn >= 0 else -a
    a, a0 = axis(X), axis(X0)
    am = M @ a
    cam = _camber(am)
    toe = math.atan2(float(am[0]), float(am[1]))
    C, C0 = X.pt(f"WC_{side}"), X0.pt(f"WC_{side}")
    P, _, _ = contact_point_disc(C, a, R_L)
    P0, _, _ = contact_point_disc(C0, a0, R_L)
    return a, cam, toe, C, C0, P, P0


def axle_outputs(pose: AxlePose, anti: Any = None) -> dict[str, float]:
    """Channels of a solved axle (``AXLE_UNITS``): per wheel camber, toe-in (physical sign on both sides, s01),
    wheel centre, half-track change at the disc contact point (outward +), recession (rearward +), single-wheel bump
    camber and bump steer, SVIC and anti % (``AntiConfig``, solid-axle drive reacted in the housing), spring length and
    motion ratios; axle roll / steer / pitch (Dixon's R = Rz(steer) Rx(roll) Ry(pitch), axle-relative to the body),
    surge, sway; roll centre = where the instant roll axis (heave held) pierces the transverse plane through the
    wheel centres, its side-view inclination (Gillespie: the axis through the link intersections), roll steer (axle
    yaw per degree of body roll, + = the axle steers left) and roll camber (body frame); for a twist beam the beam
    twist and the kinematic RC of the two swing-arm lines (s03). NaN on a failed pose."""
    from suspkin.outputs.axle import kinematic_roll_centre
    from suspkin.outputs.instant import anti_outputs, svic
    from suspkin.outputs.rigid import upright_twist

    m = pose.model
    keys = list(AXLE_UNITS)
    out = {k: math.nan for k in keys}
    out["heave_mm"] = pose.travel.get("heave", math.nan)
    out["roll_deg"] = -math.degrees(math.asin(max(-1.0, min(1.0, pose.travel.get("roll", 0.0) / m.track_wc))))
    if not pose.ok:
        return out
    S = m.system
    X, X0 = S.state(pose.q), S.state(m.q0)
    Vh, Vr = S.velocity_state(pose.qd["heave"]), S.velocity_state(pose.qd["roll"])
    T = m.track_wc
    bodies = m.bodies
    sides = {"L": wheel_body(m, "L"), "R": wheel_body(m, "R")}
    tw_r = {}
    for side, body in sides.items():
        a, cam, toe, C, C0, P, P0 = _side_wheel(X, X0, None, side, m.loaded_radius)
        sgn = 1.0 if side == "L" else -1.0
        out[f"camber_deg_{side}"], out[f"toe_deg_{side}"] = cam * DEG, toe * DEG
        out[f"wc_x_mm_{side}"], out[f"wc_y_mm_{side}"], out[f"wc_z_mm_{side}"] = map(float, C)
        out[f"half_track_change_mm_{side}"] = sgn * float(P[1] - P0[1])
        out[f"wheel_recession_mm_{side}"] = -float(C[0] - C0[0])
        th = upright_twist(X, Vh, None, body)
        tr = upright_twist(X, Vr, None, body)
        tw_r[side] = (th, tr, P)
        # single-wheel bump of this side: z_side up, the other held: d/dz_side = ½ d/dheave ± d/droll
        w1 = 0.5 * th.omega + sgn * tr.omega
        vC1 = 0.5 * th.velocity_at(C) + sgn * tr.velocity_at(C)
        k = float(vC1[2])
        Mm = np.eye(3) if side == "L" else MIRROR_Y
        am, wm = Mm @ a, (Mm @ w1) * (1.0 if side == "L" else -1.0)
        adot = np.cross(wm, am)
        out[f"bump_camber_deg_per_m_{side}"] = -float(adot[2]) / math.cos(cam) / k * DEG * 1000.0
        ax, ay = float(am[0]), float(am[1])
        out[f"bump_steer_deg_per_m_{side}"] = (ay * float(adot[0]) - ax * float(adot[1])) / (ax * ax + ay * ay) / k \
            * DEG * 1000.0
        sv = svic(P, th.velocity_at(P), th.omega)
        if sv.point is not None:
            out[f"svic_x_mm_{side}"], out[f"svic_z_mm_{side}"] = map(float, sv.point)
        if anti is not None:
            ao = anti_outputs(m.hardpoints.axle if m.hardpoints.axle in ("front", "rear") else "rear",
                              th.velocity_at(P), th.velocity_at(C), anti)
            out[f"anti_driving_pct_{side}"], out[f"anti_braking_pct_{side}"] = ao.driving_pct, ao.braking_pct
    for name, sc in m.springs.items():
        side = "L" if name.upper().endswith("L") else ("R" if name.upper().endswith("R") else None)
        if side is None:
            continue
        sgn = 1.0 if side == "L" else -1.0
        i = S.index(sc)
        out[f"spring_length_mm_{side}"] = float(pose.q[i])
        dh, dr = float(pose.qd["heave"][i]), float(pose.qd["roll"][i])
        z1 = 0.5 * float(Vh.pt(f"WC_{side}")[2]) + sgn * float(Vr.pt(f"WC_{side}")[2])
        out[f"spring_mr_single_wheel_{side}"] = -(0.5 * dh + sgn * dr) / z1
        out[f"spring_mr_heave_{side}"] = -dh / float(Vh.pt(f"WC_{side}")[2])
    out["track_change_mm"] = out["half_track_change_mm_L"] + out["half_track_change_mm_R"]
    if "steer" in m.drivers:
        _steer_outputs(m, X, X0, pose, out)
    if "axle" in bodies:
        R = _rotation_from(m, pose.q, bodies["axle"])
        out["axle_roll_deg"] = math.degrees(math.asin(max(-1.0, min(1.0, R[2, 1]))))
        out["axle_steer_deg"] = math.degrees(math.atan2(-R[0, 1], R[1, 1]))
        out["axle_pitch_deg"] = math.degrees(math.atan2(-R[2, 0], R[2, 2]))
        AC, AC0 = X.pt("AC"), X0.pt("AC")
        out["axle_surge_mm"], out["axle_sway_mm"] = float(AC[0] - AC0[0]), float(AC[1] - AC0[1])
        tr = tw_r["L"][1]
        w = tr.omega
        if abs(float(w[0])) > 1e-15:
            from suspkin.outputs.instant import screw_axis
            xp = float(AC[0])
            sa = screw_axis(tr, np.array([xp, 0.0, 0.0]))
            if sa.point is not None and abs(float(sa.direction[0])) > 1e-12:
                K = sa.point + (xp - float(sa.point[0])) / float(sa.direction[0]) * sa.direction
                out["roll_centre_y_mm"], out["roll_centre_z_mm"] = float(K[1]), float(K[2])
                d = sa.direction if sa.direction[0] > 0 else -sa.direction
                out["roll_axis_inclination_deg"] = math.degrees(math.atan2(float(d[2]), float(d[0])))
            # Dixon's roll-velocity height H: mean lateral contact-point velocity per unit axle roll (s03, §13.3)
            vy = [float(tw_r[sd][1].velocity_at(tw_r[sd][2])[1]) for sd in ("L", "R")]
            out["roll_scrub_height_mm"] = 0.5 * (vy[0] + vy[1]) / float(w[0])
            out["roll_steer_deg_per_deg"] = float(w[2]) / -float(w[0])   # body roll = −(axle roll relative to body)
    else:
        Rl = _rotation_from(m, pose.q, bodies["left"])
        Rr = _rotation_from(m, pose.q, bodies["right"])
        Rrel = Rl.T @ Rr
        out["beam_twist_deg"] = math.degrees(math.atan2(Rrel[0, 2] - Rrel[2, 0], Rrel[0, 0] + Rrel[2, 2]))
        sv = []
        for side in ("L", "R"):
            th, tr, P = tw_r[side]
            sgn = 1.0 if side == "L" else -1.0
            w1 = 0.5 * th.omega + sgn * tr.omega
            sv.append((P, 0.5 * th.velocity_at(P) + sgn * tr.velocity_at(P), w1))
        rc = kinematic_roll_centre(*sv[0], *sv[1])
        out["krc_y_mm"], out["krc_z_mm"] = rc.y, rc.z
        dphi = 1.0 / T
        out["roll_steer_deg_per_deg"] = -float(tw_r["L"][1].omega[2] + tw_r["R"][1].omega[2]) * 0.5 / dphi
    # roll camber (body frame) of the LEFT wheel, d camber_L / d φ: the inner wheel in a right-side-down roll (left turn)
    i_r = -1.0 / T                                   # dφ/d(roll driver), rad per mm
    a = _side_wheel(X, X0, None, "L", m.loaded_radius)[0]
    adot = np.cross(tw_r["L"][1].omega, a)
    out["roll_camber_deg_per_deg"] = -float(adot[2]) / math.cos(out["camber_deg_L"] / DEG) / i_r
    return out


def _steer_outputs(m: AxleModel, X: Any, X0: Any, pose: AxlePose, out: dict[str, float]) -> None:
    """Steered axle (s04): yaw-sense steer angles from design (δ_L = −Δtoe_L, δ_R = +Δtoe_R, left turn +), the
    distance T between the two kingpin-axis ground intercepts (ground: the design contact-point heights), and the s04
    %Ackermann with L = the file's ``vehicle.wheelbase_mm`` (NaN without it, or below 1° inner angle)."""
    from suspkin.outputs.steering import ackermann_percent
    toe0 = {s: _side_wheel(X0, X0, None, s, m.loaded_radius)[2] for s in ("L", "R")}
    d = {"L": -(math.radians(out["toe_deg_L"]) - toe0["L"]), "R": math.radians(out["toe_deg_R"]) - toe0["R"]}
    out["steer_deg_L"], out["steer_deg_R"] = d["L"] * DEG, d["R"] * DEG
    out["steer_travel_mm"] = float(pose.q[m.system.index("steer")])
    st = m.notes["steering"]
    gi = []
    for s in ("L", "R"):
        kl, ku = (np.asarray(X.pt(k), float) for k in st["kingpins"][s])
        zg = float(X0.pt(f"CP_{s}")[2])
        e = ku - kl
        gi.append(kl + (zg - kl[2]) / e[2] * e if abs(e[2]) > 1e-12 else np.full(3, np.nan))
    T = float(np.linalg.norm(gi[0][:2] - gi[1][:2]))
    out["steer_axis_track_mm"] = T
    try:
        Lw = float((m.hardpoints.vehicle or {}).get("wheelbase_mm", math.nan))
    except (TypeError, ValueError):
        Lw = math.nan
    out["ackermann_pct"] = ackermann_percent(d["L"], d["R"], T, Lw) if math.isfinite(Lw) else math.nan


def axle_sweep(model: AxleModel, heave: Sequence[float] | None = (-30.0, 30.0, 10.0),
               roll: Sequence[float] | None = None, anti: Any = None, progress: Any = None):  # noqa: ANN201
    """Sweep an axle over heave (mm, + up) × body roll (deg, + right side down) by Algorithm C continuation from
    design (heave at zero roll, then roll at each heave), returning a ``SweepTable`` of ``AXLE_UNITS`` columns. Failed
    points carry their status and NaN outputs (s12)."""
    from suspkin.sweeps import SweepTable, _grid

    hs, rs = _grid(heave), _grid(roll)
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    rows, status, plac = [], [], []
    S = model.system
    base = {f"drv:{d}": model.design_driver_values[d] for d in model.drivers}

    def follow(q0, start, rate, targets):
        res = {}
        for side in (+1, -1):
            tg = [t for t in targets if side * t > 0]
            if not tg:
                continue
            path = LinearPath(start, rate)
            r = continuation(S, q0, path, max(tg) if side > 0 else min(tg), 0.0, tg, o)
            for t in tg:
                pt = r.at(t)
                res[t] = (pt.q, Status.OK, "") if pt is not None else (None, r.status, r.message)
        return res
    hline = follow(model.q0, base, {"drv:heave": 1.0}, [h for h in hs if h != 0.0])
    hline[0.0] = (model.q0, Status.OK, "")
    n, i = len(hs) * len(rs), 0
    grid: dict[tuple[float, float], tuple] = {}
    for h in hs:
        qh, st, msg = hline[h]
        if qh is None:
            for r in rs:
                grid[(h, r)] = (None, st, msg)
            continue
        start = dict(base, **{"drv:heave": base["drv:heave"] + h})
        dz = {r: -model.track_wc * math.sin(math.radians(r)) for r in rs}
        rl = follow(qh, start, {"drv:roll": 1.0}, [v for v in dz.values() if v != 0.0])
        rl[0.0] = (qh, Status.OK, "")
        for r in rs:
            grid[(h, r)] = rl[dz[r]] if dz[r] in rl else rl[0.0]
    for r in rs:
        for h in hs:
            if progress is not None:
                progress(i, n, f"heave {h:g} roll {r:g}")
            i += 1
            q, st, msg = grid[(h, r)]
            if q is None:
                pose = AxlePose(model, model.travel(h, r), np.full(S.n, np.nan), {}, st, message=msg)
            else:
                pose = solve_axle(model, q, h, r)
            c = axle_outputs(pose, anti)
            c["heave_mm"], c["roll_deg"] = h, r
            rows.append(c)
            status.append(pose.status)
            plac.append("" if pose.ok else f"D {pose.status.value}: {pose.message}")
    cols = {k: np.array([rw[k] for rw in rows], float) for k in AXLE_UNITS}
    meta = {"axle": model.hardpoints.name, "topology": model.topology_name, "drivers": ",".join(model.drivers),
            "conventions": "ISO 8855, heave + up, roll + right side down (s01), toe-in + and camber top-out + on both "
                           "wheels (physical), roll steer + = axle steers left per deg of body roll"}
    return SweepTable(cols, status, plac, meta, dict(AXLE_UNITS))


def axle_link_loads(model: AxleModel, q: ArrayLike, force_left: ArrayLike, force_right: ArrayLike,
                    moment_left: ArrayLike = (0.0, 0.0, 0.0), moment_right: ArrayLike = (0.0, 0.0, 0.0)):  # noqa: ANN201
    """Locator, spring and crank loads of an axle at q for tyre forces at the two disc contact points (N, body frame,
    physical: the right wheel's force as it acts on the right wheel). Springs locked (s09); the wind-up driver of a
    leaf axle is kept as the wind-up lock. Returns a ``topology.forces.LinkLoads``."""
    from suspkin.outputs.wheel import contact_point_disc
    from suspkin.topology.forces import LinkLoads, generalised_force, locked_system, solve_loads

    S = model.system
    q = np.asarray(q, float)
    if not model.springs:
        return LinkLoads(Status.INPUT_OUT_OF_RANGE, "no springs in the axle file: the vertical load has no path")
    L, pl = locked_system(S, list(model.springs.values()), dict(model.p0), q)
    if "windup" in model.drivers:
        wd = next(c for c in S.constraints if getattr(c, "target_param", "") == "drv:windup")
        pl["drv:windup"] = wd.value(S.state(q))
        L = ConstraintSystem(L.points, L.scalars, L.fixed, L.constraints + [wd], pl, list(L.signature),
                             upright_keys=L.upright_keys)
    X = S.state(q)
    Q = np.zeros(S.n)
    scale = 0.0
    for side, f, mo in (("L", force_left, moment_left), ("R", force_right, moment_right)):
        a, *_ = _side_wheel(X, X, None, side, model.loaded_radius)
        P, _, _ = contact_point_disc(X.pt(f"WC_{side}"), a, model.loaded_radius)
        carrier = [k for k in wheel_body(model, side) if k in S.points]
        Q += generalised_force(L, q, f, P, carrier, mo)
        scale += float(np.linalg.norm(f))
    out = solve_loads(L, q, pl, Q, scale)
    for name, sc in model.springs.items():
        if sc in out.spring_force_compression_N:
            out.spring_force_compression_N[name] = out.spring_force_compression_N.pop(sc)
    return out


__all__ = ["AxleError", "AxleHardpoints", "AxleModel", "AxlePose", "AXLE_UNITS", "SCHEMA", "axle_from_dict",
           "load_axle", "build_axle", "solve_axle", "axle_outputs", "axle_sweep", "axle_link_loads", "wheel_body"]
