"""Automatic hardpoint recognition on a STEP assembly: proposals the user confirms (``docs/step_import.md``).

Every coordinate comes from OpenCascade's exact B-rep faces through ``snap`` (a sphere's centre, a bush's
mid-plane, a bore's end, a torus centre), never from the mesh. The result is a **proposal**: nothing is assigned to
a ``PickSession`` here. Each proposed hardpoint carries its exact snap, a confidence, the evidence and ranked
alternatives; what could not be found is reported with the reason.

How (geometry first; part names are hints only):

1. **Features** per part: spherical faces grouped by centre (ball joints, spherical bearings, rod ends); cylindrical
   faces with their exact axis, radius, axial extent and whether the face is a hole (a bore) or a boss, grouped into
   coaxial sets; tori.
2. **Wheels**: coaxial clusters of large cylinders and tori across parts (rim, tyre, disc, hub, bearings), split per
   wheel at the tyre and rim features; the four that form a car (two axles side by side, lateral parallel spin
   axes, similar radii) are the wheels. Spin axis: the hub bearing bore (the bore the wheel bearings fit into).
   Wheel centre: the mid-plane of the tyre (the widest round part on the axis, by its exact bounding), cross-checked
   with the rim's, projected onto the spin axis; without a round part the tyre torus, a filleted tyre's two shoulder
   tori or the rim barrel (never a thin disc). Spin point: midway between the wheel bearings in the hub bore.
3. **Joints**: sphere centres (clustered across parts: the ball and its race) and bush/bore pivots (holes on axes that
   carry no ball; a clevis or spacer pair with a free gap gives the gap's point). A ball within 5 mm of a bolt sits
   in that clevis (``_clevises``): the clevis point is on the bolt, midway between the lugs, and the offset is the
   CAD's mate error. A part *hosts* a joint when a sphere of it has that centre or a coaxial set of it has its axis
   through the joint (a clevis's parts host its ball). Two joints are *linked* by a tube, rod, damper body or spring
   whose axis runs through both, or by being one member: two to four balls in one sub-assembly of the STEP file's
   tree (``_member_links``).
4. **Members** per wheel, from the links and hosts: the upright (the part with the hub bearing bore that hosts ball
   joints), the two wishbones (two inboard pivots linked to one upright ball joint), the tie rod or toe link (an
   upright joint linked to an inboard joint), the rocker (a part with a pivot bore hosting two or more eyes), the push
   or pullrod (a rocker eye linked to an arm or the upright) and the coil-over (another rocker eye linked to a
   chassis joint).
5. **Frame**: lateral from the left and right wheel centres, forward from the axles, up from the extent of the
   non-wheel parts and the CAD axis convention; the front axle is the one whose tie rods meet a steering rack (or,
   with no rack in the CAD, the one with no toe link when the other has toe links). The
   frame is a proposal too (``FrameProposal``); ``label`` names the keys for any frame the user confirms: front/rear
   pivots by x, lower/upper by z, RA1 behind RA2, pushrod when the rocker is above its outer end.
6. **Confidence** from the evidence: a role guessed by elimination (a corner whose members were not all found) is
   low; a ball and its clevis that disagree make the point medium; every proposal is cross-checked against the
   mirrored corner and lowered when the two disagree. A wrong point or label must never be high: it is exact, or
   lower with the reason, or reported missing. ``label`` also turns uprights that are free to steer in the CAD (no
   tie rod) about their kingpins to the toe asked for, and suggests a member missing on one side only from the
   other side (snapped to its empty clevis, or mirrored and typed): never high.

``detect`` needs OpenCascade (it runs where the ``Assembly`` lives: the STEP worker process). ``label`` and the
result classes are plain data.
"""
from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.cad.pick.snap import SnapResult

#: a part whose own name, or its immediate sub-assembly's, says it is a concept or sketch geometry (not a design): its
#: faces are left out of the recognition (a project or folder named "concept" higher up does not count)
CONCEPT_NAME = r"concept|sketch|skizze"

#: true-millimetre thresholds (multiplied out of the CAD unit by ``scale``). Features of one part are exact relative to
#: each other (``TOL_PART_MM``); features of different parts are placed by the assembly's mates, which a real export
#: holds to a few micrometres only, so a joint centre on another part's axis or sphere is accepted within
#: ``TOL_LINE_MM`` (and a miss within ``NEAR_MISS_MM`` is reported, never used)
TOL_PART_MM = 0.02          # one part: coaxial faces, sphere faces with one centre
TOL_LINE_MM = 0.2           # across parts: a joint centre on a cylinder's axis, coaxial features
TOL_CENTRE_MM = 0.2         # across parts: spheres with one centre (a ball and its race)
NEAR_MISS_MM = 1.0
PAR_TOL = 2e-8              # 1 - |cos| of two axes taken as parallel across parts (0.011 deg)
MIRROR_TOL_MM = 3.0         # a point and its mirrored partner's mirror image agree within this
#: a rod end whose CAD ball is at most this far from the point of a bolted clevis is high: the clevis point is the
#: hardpoint by rule (tests/unit/test_step_express.py: every such point on the synthetic cars is exact)
CLEVIS_HIGH_MM = 1.0
ASYM_NOTE_MM = 0.5          # a left/right difference larger than this is reported in the notes
WC_AGREE_MM = 1.0           # two wheel-centre features agree within this
SNAP_DEG = 0.05             # a frame this close to the CAD axes is given as axis codes (0.05 deg: 1.3 mm over 1.5 m)
JOINT_RADIUS_MM = (3.0, 40.0)
BORE_RADIUS_MM = (2.5, 45.0)
BORE_LENGTH_MM = (4.0, 160.0)
WHEEL_RADIUS_MM = 60.0
HOST_MARGIN_MM = 12.0

CONF_ORDER = {"high": 0, "medium": 1, "low": 2}

#: the ends of two-force links (rods, toe links, the coil-over): a rod end's place along its link is set by its
#: thread, so where its ball and the mounting member's clevis disagree, the clevis is the hardpoint
LINK_ENDS = ("PO", "PI", "TRO", "TRI", "RD", "DC")

#: name hints (lower case tokens of the instance path); geometry decides, a matching name raises the confidence
NAME_HINTS = {
    "lower_wishbone": r"lower|unten|bottom|\blca\b|\blwb\b",
    "upper_wishbone": r"upper|oben|\btop\b|\buca\b|\buwb\b",
    "wishbone": r"wishbone|a[-_ ]?arm|control[-_ ]?arm|querlenker|\bwb\b",
    "upright": r"upright|knuckle|radtr[aä]ger|hub[-_ ]?carrier|achsschenkel",
    "tie_rod": r"tie[-_ ]?rod|track[-_ ]?rod|toe[-_ ]?link|spurstange",
    "rod": r"push[-_ ]?rod|pull[-_ ]?rod|schubstange|zugstange",
    "rocker": r"rocker|bell[-_ ]?crank|umlenk",
    "damper": r"damper|shock|coil[-_ ]?over|d[aä]mpfer|federbein|spring|feder",
    "wheel": r"\bhub\b|nabe|rim|felge|wheel|\brad\b|tyre|tire|reifen|brake|disc|disk|bremsscheibe|bearing",
}


# ================================================================================================= features

@dataclass
class Cyl:
    """One cylindrical face: global face id, part (instance index), axis (canonical point ``oc`` nearest the
    global origin and unit ``d``), radius, axial extent [t0, t1] along d from oc, and whether it is a hole."""

    face: int
    inst: int
    oc: np.ndarray
    d: np.ndarray
    r: float
    t0: float
    t1: float
    hole: bool
    flip: bool = False          # the face's own axis points against d (its 'start' end is at t1)


@dataclass
class CoaxSet:
    """The coaxial cylinders of one part (one axis line): union extent, radii, and the contiguous groups."""

    inst: int
    oc: np.ndarray
    d: np.ndarray
    faces: list[Cyl]
    t0: float
    t1: float
    groups: list["Group"] = field(default_factory=list)

    def at(self, t: float) -> np.ndarray:
        return self.oc + t * self.d


@dataclass
class Group:
    """A contiguous run of coaxial faces of one part (a bush, a bore, a lug, a boss): its extent, the face whose own
    extent is the group's (``face``, used for the exact mid-plane snap) and the smallest radius."""

    inst: int
    oc: np.ndarray
    d: np.ndarray
    faces: list[Cyl]
    t0: float
    t1: float
    face: Cyl
    r_min: float
    hole: bool

    @property
    def mid(self) -> np.ndarray:
        return self.oc + 0.5 * (self.face.t0 + self.face.t1) * self.d

    @property
    def length(self) -> float:
        return self.t1 - self.t0


@dataclass
class Sph:
    """Spherical faces of one part with one centre."""

    inst: int
    faces: list[int]
    centre: np.ndarray
    r: float
    area_frac: float


@dataclass
class Tor:
    inst: int
    face: int
    centre: np.ndarray
    d: np.ndarray
    R: float
    r: float


@dataclass
class Features:
    """Exact features of every part (CAD frame, mm) and per-part summaries."""

    cyls: list[Cyl]
    coax: list[CoaxSet]
    groups: list[Group]
    sph: list[Sph]
    tori: list[Tor]
    part_lo: np.ndarray            # (I, 3) face-centroid box per part
    part_hi: np.ndarray
    part_names: list[str]
    sleeve: np.ndarray             # (I,) bool: a hollow part whose cylinders are all one coaxial run
    pin: np.ndarray                # (I,) bool: a solid part whose cylinders are all on one axis
    n_cyl: np.ndarray              # (I,) cylinder faces per part
    scale: float
    clutter: list[int] = field(default_factory=list)   # concept or sketch parts, left out of the recognition


def _canon(o: np.ndarray, d: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Canonical axis: d with its largest component positive, oc the line point nearest the origin; returns (oc, d,
    shift) with t_new = t_old + shift."""
    k = int(np.argmax(np.abs(d)))
    if d[k] < 0:
        d = -d
    shift = float(o @ d)
    return o - shift * d, d, shift


def extract(asm: Any, scale: float = 1.0) -> Features:
    """Read the exact features of every part of a loaded ``Assembly`` (needs OpenCascade)."""
    from OCP.TopAbs import TopAbs_REVERSED

    from suspkin.cad.pick.snap import axial_extent

    tol = TOL_PART_MM / scale
    cyls: list[Cyl] = []
    sph_raw: dict[tuple[int, int], list[list]] = {}
    tori: list[Tor] = []
    I = len(asm.instances)
    lo = np.full((I, 3), np.inf)
    hi = np.full((I, 3), -np.inf)
    neg = [float(np.linalg.det(np.asarray(i.placement, float)[:3, :3])) < 0 for i in asm.instances]
    clutter = np.array([bool(re.search(CONCEPT_NAME, "/".join(str(i.path).split("/")[-2:]).lower()))
                        for i in asm.instances], bool)
    for f in asm.faces:
        if clutter[f.instance]:
            continue
        sig = f.signature
        c = np.asarray(sig.get("centroid", [np.nan] * 3), float)
        if np.all(np.isfinite(c)):
            lo[f.instance] = np.minimum(lo[f.instance], c)
            hi[f.instance] = np.maximum(hi[f.instance], c)
        pos, par = sig.get("position") or {}, sig.get("params") or {}
        if f.surface == "cylinder":
            o, d = np.asarray(pos["origin"], float), np.asarray(pos["axis"], float)
            d = d / np.linalg.norm(d)
            try:
                t0, t1, _ = axial_extent(f.face, o, d)
            except Exception:  # noqa: BLE001 - an odd face: no extent, not a feature
                continue
            oc, dc, sh = _canon(o, d)
            if dc @ d > 0:
                a, b = t0 + sh, t1 + sh
            else:                                      # d was flipped: t along dc is -(t along d) + shift
                a, b = sorted((-t1 + sh, -t0 + sh))
            hole = (f.face.Orientation() == TopAbs_REVERSED) != neg[f.instance]
            cyls.append(Cyl(f.id, f.instance, oc, dc, float(par["radius"]), float(a), float(b), bool(hole),
                            bool(dc @ d < 0)))
        elif f.surface == "sphere":
            cen, r = np.asarray(pos["centre"], float), float(par["radius"])
            row = (f.id, cen, r, float(sig.get("area") or 0.0))
            # one sphere = the faces of one part whose centres and radii agree (by distance, not by rounding: two
            # faces a hair apart never fall into two grid cells)
            for cl in sph_raw.setdefault((f.instance, 0), []):
                if np.linalg.norm(cl[0][1] - cen) < tol and abs(cl[0][2] - r) < tol:
                    cl.append(row)
                    break
            else:
                sph_raw[(f.instance, 0)].append([row])
        elif f.surface == "torus":
            tori.append(Tor(f.instance, f.id, np.asarray(pos["centre"], float), np.asarray(pos["axis"], float),
                            float(par["major_radius"]), float(par["minor_radius"])))
    sph = []
    for (inst, _), cls in sph_raw.items():
        for rows in cls:
            r = rows[0][2]
            area = sum(x[3] for x in rows)
            sph.append(Sph(inst, [x[0] for x in rows], rows[0][1], r, area / (4 * math.pi * r * r)))
    # coaxial sets per part, then contiguous groups
    by_inst: dict[int, list[Cyl]] = {}
    for cy in cyls:
        by_inst.setdefault(cy.inst, []).append(cy)
    coax: list[CoaxSet] = []
    groups: list[Group] = []
    sleeve = np.zeros(I, bool)
    pin = np.zeros(I, bool)
    n_cyl = np.zeros(I, int)
    for inst, cs in by_inst.items():
        n_cyl[inst] = len(cs)
        sets: list[list[Cyl]] = []
        for cy in cs:
            for s in sets:
                if abs(abs(float(cy.d @ s[0].d)) - 1.0) < 1e-9 and np.linalg.norm(cy.oc - s[0].oc) < tol:
                    s.append(cy)
                    break
            else:
                sets.append([cy])
        for s in sets:
            cset = CoaxSet(inst, s[0].oc, s[0].d, s, min(c.t0 for c in s), max(c.t1 for c in s))
            run: list[Cyl] = []
            for cy in sorted(s, key=lambda c: c.t0) + [None]:  # type: ignore[list-item]
                if cy is not None and (not run or cy.t0 <= max(c.t1 for c in run) + 0.5 / scale):
                    run.append(cy)
                    continue
                if run:
                    g0, g1 = min(c.t0 for c in run), max(c.t1 for c in run)
                    full = [c for c in run if abs(c.t0 - g0) < 1e-6 / scale and abs(c.t1 - g1) < 1e-6 / scale]
                    pick = min(full or run, key=lambda c: (not c.hole, c.r, -(c.t1 - c.t0)))
                    g = Group(inst, cset.oc, cset.d, run, g0, g1, pick, min(c.r for c in run),
                              any(c.hole for c in run))
                    cset.groups.append(g)
                    groups.append(g)
                run = [cy] if cy is not None else []
            coax.append(cset)
        if len(sets) == 1:
            if len(sets[0]) >= 2 and any(c.hole for c in sets[0]) and len(coax[-1].groups) == 1:
                sleeve[inst] = True
            elif not any(c.hole for c in sets[0]):
                pin[inst] = True
    names = [i.path for i in asm.instances]
    lo[~np.isfinite(lo)] = 0.0
    hi[~np.isfinite(hi)] = 0.0
    out = Features(cyls, coax, groups, sph, tori, lo, hi, names, sleeve, pin, n_cyl, float(scale))
    out.clutter = [i for i in range(I) if clutter[i]]
    return out


# ================================================================================================= joints

@dataclass
class Joint:
    """A joint candidate: kind 'sphere' (ball joint, bearing, rod end) or 'pivot' (a bush or bore on an axis that
    carries no ball), its exact point, the snap that gives it, the parts that carry or host it, and alternative
    snaps of the same joint (another face of it) with what they are."""

    id: int
    kind: str
    point: np.ndarray
    radius: float
    inst: int                                        # the part of the primary feature
    faces: list[int]
    parts: set[int] = field(default_factory=set)     # parts with a sphere here (sphere joints)
    hosts: set[int] = field(default_factory=set)     # parts whose coaxial set runs through it
    axis: np.ndarray | None = None
    group: Group | None = None                       # the pivot's representative group
    alts: list[tuple[str, Any]] = field(default_factory=list)  # (what, Group, Sph or Pair) other features of it
    what: str = ""
    pair: Any = None                                 # a pivot whose point is the mid-plane of its lugs' outer ends
    span: tuple[np.ndarray, np.ndarray] | None = None  # a pivot's axial extent (its two ends)
    conf: str = "high"                               # how certain the joint's own point is
    note: str = ""
    feature: Any = None                              # a pivot whose point is the gap of a clevis (Pair or Foot)
    clevis: dict[str, Any] | None = None             # a ball in another part's clevis: {feature, point, radial, ...}
    absorbed: bool = False                           # a pivot that is the clevis of a ball (part of that joint)
    member: tuple[str, ...] | None = None            # the sub-assembly the joint's own parts are in (a sphere joint)
    area: float = 0.0                                # the fraction of a full sphere the joint's faces cover
    off_axis: float | None = None                    # a ball's distance (mm) from the nearest bolt or bore axis
    empty: bool = False                              # a clevis with nothing in it (only for suggested points)

    def carriers(self) -> set[int]:
        return self.parts | self.hosts


def _line_dist(P: np.ndarray, oc: np.ndarray, d: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Distances of points P (n, 3) from the line (oc, d), and their parameters t along d."""
    v = P - oc
    t = v @ d
    return np.linalg.norm(v - np.outer(t, d), axis=1), t


@dataclass
class Wheel:
    """A wheel: its spin axis (oc, unit d), the coaxial features, wheel-centre and spin-point candidates."""

    id: int
    oc: np.ndarray
    d: np.ndarray
    r_max: float
    parts: set[int]
    wc: list[tuple[str, str, Any, str]]            # (confidence, what, feature, evidence) ranked
    sp: list[tuple[str, str, Any, str]]
    centre: np.ndarray                             # best wheel centre (CAD)
    tyre_radius: float | None = None
    rim_radius: float | None = None
    tyre_like: bool = False                        # a tyre or rim gives the centre (not a disc or a hub only)
    notes: list[str] = field(default_factory=list)
    housing: Any = None                            # the hub bearing bore (Group) the spin axis comes from
    round: list[int] = field(default_factory=list)  # the tyre and rim parts (the wide round parts on the axis)


@dataclass
class Pair:
    """Two features whose midpoint is the point (the two shoulder tori of a tyre; the outer ends of a pivot's
    lugs). ``ea``/``eb``: the snap end of each face ('start' or 'end'), None for a torus."""

    a: Any
    b: Any
    ea: str | None = None
    eb: str | None = None

    @property
    def inst(self) -> int:
        return self.a.inst


def _par(d1: np.ndarray, d2: np.ndarray, tol: float = PAR_TOL) -> bool:
    """Two unit axes parallel (either sense) within ``tol`` (1 - |cos|)."""
    return abs(abs(float(d1 @ d2)) - 1.0) < tol


def _same_line(o1: np.ndarray, d1: np.ndarray, o2: np.ndarray, d2: np.ndarray, tol: float) -> bool:
    """Two axis lines are one: parallel, and each line's point within ``tol`` of the other line."""
    if not _par(d1, d2):
        return False
    v = o2 - o1
    return float(np.linalg.norm(v - (v @ d1) * d1)) < tol


def _axial(x: Any, o0: np.ndarray, d0: np.ndarray) -> tuple[float, float]:
    """The axial extent of a wheel item (coaxial set or torus) along the line (o0, d0)."""
    f = x[4]
    if isinstance(f, Tor):
        t = float((f.centre - o0) @ d0)
        return t - f.r, t + f.r
    base = float((f.oc - o0) @ d0)
    sg = float(f.d @ d0)
    a, b = base + f.t0 * sg, base + f.t1 * sg
    return min(a, b), max(a, b)


@dataclass
class AxExt:
    """The axis of a face of revolution of one part at the face's axial start, end or mid-plane (``end`` None):
    snap mode ``axis_extent``."""

    inst: int
    face: int
    point: np.ndarray
    end: str | None = None


@dataclass
class Foot:
    """A point (``b``) projected onto the axis of ``a`` (a cylinder face or group): snap ``axis_point``."""

    a: Any
    b: Any

    @property
    def inst(self) -> int:
        return self.a.inst


@dataclass
class Turned:
    """A point (``p``) turned by ``angle_deg`` about the line from ``a`` to ``b`` (an upright point about its
    kingpin): snap ``turn``."""

    p: Any
    a: Any
    b: Any
    angle_deg: float

    @property
    def inst(self) -> int:
        return _inst_of(self.p)


def _inst_of(f: Any) -> int:
    if isinstance(f, Pair):
        return _inst_of(f.a)
    if isinstance(f, (Foot, Turned)):
        return f.inst
    return f.inst


def _face_axis(asm: Any, face: int) -> tuple[np.ndarray, np.ndarray] | None:
    """The axis (point, unit direction) of a face of revolution (cylinder, cone, torus, surface of revolution)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    fi = asm.faces[face]
    if fi.surface not in ("cylinder", "cone", "torus", "revolution"):
        return None
    try:
        sf = BRepAdaptor_Surface(fi.face)
        ax = {"cylinder": lambda: sf.Cylinder().Axis(), "cone": lambda: sf.Cone().Axis(),
              "torus": lambda: sf.Torus().Axis(), "revolution": lambda: sf.AxeOfRevolution()}[fi.surface]()
    except Exception:  # noqa: BLE001 - an odd face: no axis
        return None
    o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
    d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
    return o, d / np.linalg.norm(d)


def _part_box(asm: Any, inst: int, o: np.ndarray, d: np.ndarray) -> tuple[float, float, float]:
    """A part's extent in the frame of the axis (o, d), from OpenCascade's tight bounding box of its exact faces:
    (radius, t0, t1): its radial extent from the axis and its extent along it."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.gp import gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf
    from OCP.TopLoc import TopLoc_Location
    tr = gp_Trsf()
    tr.SetTransformation(gp_Ax3(gp_Pnt(*map(float, o)), gp_Dir(*map(float, d))))
    loc = TopLoc_Location(tr)
    b = Bnd_Box()
    I = asm.instances[inst]
    for fi in asm.faces[I.first_face:I.first_face + I.n_faces]:
        try:
            BRepBndLib.AddOptimal_s(fi.face.Moved(loc), b, False, False)
        except Exception:  # noqa: BLE001 - a face OpenCascade cannot bound: left out
            continue
    if b.IsVoid():
        return 0.0, 0.0, 0.0
    p0, p1 = b.CornerMin(), b.CornerMax()
    rad = 0.5 * max(p1.X() - p0.X(), p1.Y() - p0.Y())
    return float(rad), float(p0.Z()), float(p1.Z())


def _round_parts(F: Features, asm: Any, cl: list) -> list[tuple[int, float, float, float]]:
    """The wide round parts on a wheel's line (tyre, rim), largest first: (part, radius, t0, t1) along the line of
    ``cl[0]``. A part qualifies with a coaxial feature of 60 mm radius or more, an outside radius of 100 mm or more
    and a width of a quarter of its radius or more (never a brake disc or a hub flange)."""
    s = F.scale
    o0, d0 = cl[0][0], cl[0][1]
    feat: dict[int, float] = {}
    for x in cl:
        feat[x[3]] = max(feat.get(x[3], 0.0), x[2])
    out: list[tuple[int, float, float, float]] = []
    r_line = max(feat.values())
    if r_line * s < 100.0:
        return out
    for inst, r in feat.items():
        if r * s < WHEEL_RADIUS_MM or r < 0.5 * r_line:
            continue
        rad, t0, t1 = _part_box(asm, inst, o0, d0)
        if rad * s >= 100.0 and (t1 - t0) >= 0.25 * rad:
            out.append((inst, rad, t0, t1))
    out.sort(key=lambda r: -r[1])
    return out


def _extent_feature(F: Features, asm: Any, inst: int, o0: np.ndarray, d0: np.ndarray, t0: float,
                    t1: float) -> Any:
    """The exact feature whose point is the mid-plane of a round part's axial extent [t0, t1] along (o0, d0): one
    face of revolution spanning the whole extent (its axis at its mid-plane), or the two faces at the two ends (the
    midpoint of their axis ends). None when the extremes are not on faces of revolution of the part (planes)."""
    from suspkin.cad.pick.snap import axial_extent
    s = F.scale
    tol = 0.01 / s
    I = asm.instances[inst]
    rows = []
    for fi in asm.faces[I.first_face:I.first_face + I.n_faces]:
        ax = _face_axis(asm, fi.id)
        if ax is None:
            continue
        o, d = ax
        if not _par(d, d0, 1e-6):
            continue
        v = o - o0
        if float(np.linalg.norm(v - (v @ d0) * d0)) * s > 1.0:
            continue
        try:
            a, b, _ = axial_extent(fi.face, o, d)
        except Exception:  # noqa: BLE001
            continue
        sg = 1.0 if float(d @ d0) > 0 else -1.0
        base = float((o - o0) @ d0)
        lo, hi = sorted((base + sg * a, base + sg * b))
        rows.append((fi.id, o, d, a, b, lo, hi, sg))
    if not rows:
        return None
    for fid, o, d, a, b, lo, hi, sg in rows:
        if abs(lo - t0) < tol and abs(hi - t1) < tol:
            return AxExt(inst, fid, o + 0.5 * (a + b) * d, None)
    lo_r = min(rows, key=lambda r: r[5])
    hi_r = max(rows, key=lambda r: r[6])
    if abs(lo_r[5] - t0) >= tol or abs(hi_r[6] - t1) >= tol:
        return None

    def end(r: tuple, low: bool) -> AxExt:
        e = "start" if (r[7] > 0) == low else "end"
        return AxExt(inst, r[0], r[1] + (r[3] if e == "start" else r[4]) * r[2], e)
    return Pair(end(lo_r, True), end(hi_r, False))


def _wheel_centre(F: Features, asm: Any, cl: list, k: int) -> tuple[list, float | None, float | None, list[str]]:
    """The wheel-centre candidates of one wheel cluster, ranked, with a confidence from how many independent
    features agree: the tyre's torus centre (one torus) or the mid-plane between its two shoulder tori (a filleted
    tyre: equal tori off the centre plane), and the mid-plane of the rim barrel or tyre tread (a cylinder of 100 to
    320 mm radius whose length is a quarter of its radius or more: never a brake disc). Agreeing within
    ``WC_AGREE_MM``: high; one feature: medium (a single full tyre torus: high); disagreeing: every candidate low,
    with the reason."""
    s = F.scale
    notes: list[str] = []
    tor = [x[4] for x in cl if isinstance(x[4], Tor) and x[4].R * s >= 100.0]
    faces = [c for x in cl if isinstance(x[4], CoaxSet) for c in x[4].faces]
    d0, o0 = cl[0][1], cl[0][0]

    def tpos(p: np.ndarray) -> float:
        return float((p - o0) @ d0)

    cands: list[tuple[str, str, Any, str, float]] = []      # (kind, mode, feature, evidence, axial position)
    paired: set[int] = set()
    for i, a in enumerate(tor):
        for b in tor[i + 1:]:
            if id(a) in paired or id(b) in paired:
                continue
            if abs(a.R - b.R) * s < 0.5 and abs(a.r - b.r) * s < 0.5 and np.linalg.norm(a.centre - b.centre) * s > 1.0:
                paired |= {id(a), id(b)}
                cands.append(("pair", "midpoint", Pair(a, b), f"mid-plane between the tyre's two shoulder tori (major "
                              f"radius {a.R * s:.1f} mm, {np.linalg.norm(a.centre - b.centre) * s:.1f} mm apart) on "
                              f"part {_nm(asm, a.inst)}", 0.5 * (tpos(a.centre) + tpos(b.centre))))
    for t in sorted(tor, key=lambda t: -(t.R + t.r)):
        if id(t) in paired:
            continue
        # a torus tangent to a tread or sidewall cylinder of the same part is a shoulder fillet, off the centre plane
        shoulder = any(c.inst == t.inst and min(abs(c.r - (t.R + t.r)), abs(c.r - (t.R - t.r))) * s < 0.5
                       for c in faces)
        cands.append(("shoulder" if shoulder else "tyre", "torus_centre", t,
                      (f"a shoulder fillet torus of the tyre on part {_nm(asm, t.inst)} (its centre is off the wheel's "
                       "centre plane)" if shoulder else f"tyre torus centre on part {_nm(asm, t.inst)} (major radius "
                       f"{t.R * s:.1f} mm)"), tpos(t.centre)))
    groups = [g for x in cl if isinstance(x[4], CoaxSet) for g in x[4].groups]
    barrels = [g for g in groups if 100.0 <= max(c.r for c in g.faces) * s <= 320.0
               and g.length >= 0.25 * max(c.r for c in g.faces)]
    barrels.sort(key=lambda g: (-max(c.r for c in g.faces), -g.length))
    seen_b: list[float] = []
    for g in barrels:
        outer = max(g.faces, key=lambda c: (c.r, c.t1 - c.t0))
        if any(abs(outer.r - r) * s < 0.5 for r in seen_b):
            continue
        seen_b.append(outer.r)
        cands.append(("barrel", "cylinder_axis_mid", outer, f"mid-plane of the rim barrel or tyre tread (radius "
                      f"{outer.r * s:.1f} mm, {g.length * s:.0f} mm wide) on part {_nm(asm, g.inst)}",
                      tpos(_feature_point(outer))))
        if len(seen_b) == 2:
            break
    in_barrels = {id(b) for b in barrels}      # by identity: dataclass equality compares numpy arrays
    thin = [g for g in groups if 100.0 <= max(c.r for c in g.faces) * s <= 320.0 and id(g) not in in_barrels]
    if thin and not cands:
        notes.append(f"wheel {k + 1}: only thin discs on the spin axis (a brake disc is not the wheel's centre plane)")
    rank = {"tyre": 0, "pair": 1, "barrel": 2, "shoulder": 3}
    cands.sort(key=lambda c: rank[c[0]])
    tyre_r = max(((t.R + t.r) * s for t in tor), default=None)
    if tyre_r is None:
        tyre_r = max((c.r * s for c in faces if c.r * s >= 200.0 and not c.hole), default=None)
    rim_r = max((max(c.r for c in g.faces) * s for g in barrels if max(c.r for c in g.faces) * s <= 200.0),
                default=None)
    if not cands:
        return [], tyre_r, rim_r, notes
    good = [c for c in cands if c[0] != "shoulder"]
    out: list[tuple[str, str, Any, str]] = []
    if not good:
        for c in cands:
            out.append(("low", c[1], c[2], c[3] + "; no feature on the wheel's centre plane: check"))
        return out, tyre_r, rim_r, notes
    t0 = good[0][4]
    spread = max(abs(c[4] - t0) for c in good) * s
    agree = [c for c in good if abs(c[4] - t0) * s < WC_AGREE_MM]
    parts = {c[2].inst for c in agree}
    if spread >= WC_AGREE_MM:
        why = (f"; the wheel-centre features disagree by {spread:.1f} mm along the spin axis: check which is the "
               "centre plane")
        notes.append(f"wheel {k + 1}: the tyre and rim features give wheel centres {spread:.1f} mm apart")
        for c in good:
            out.append(("low", c[1], c[2], c[3] + why))
    else:
        if len(agree) >= 2 and (len(parts) >= 2 or good[0][0] == "tyre"):
            conf = "high"
            why = f"; {len(agree)} features agree on the centre plane"
        elif good[0][0] == "tyre":
            conf, why = "high", ""
        else:
            conf, why = "medium", "; only one feature gives the centre plane"
        for i, c in enumerate(good):
            out.append((conf if i == 0 else "low", c[1], c[2], c[3] + (why if i == 0 else "")))
    for c in cands:
        if c[0] == "shoulder":
            out.append(("low", c[1], c[2], c[3]))
    return out, tyre_r, rim_r, notes


def _wheels(F: Features, asm: Any) -> tuple[list[Wheel], list[str], list[tuple[int, int]] | None]:
    """The wheels: coaxial clusters of large features across parts, split per wheel at the tyre/rim features, then
    the four that form a car (two axles of two wheels: spin axes about lateral and parallel, centres apart along
    them, similar radii, the axle lines parallel and the two axles side by side). Returns (wheels, notes, axles: the
    wheel-id pairs of the two axles, or None)."""
    s = F.scale
    tol = TOL_LINE_MM / s
    notes: list[str] = []
    items: list[tuple[np.ndarray, np.ndarray, float, int, Any]] = []
    for cs in F.coax:
        items.append((cs.oc, cs.d, max(c.r for c in cs.faces), cs.inst, cs))
    for t in F.tori:
        oc, d, _ = _canon(t.centre, t.d / np.linalg.norm(t.d))
        items.append((oc, d, t.R + t.r, t.inst, t))
    big = [it for it in items if it[2] * s >= 15.0]
    clusters: list[list] = []
    for it in sorted(big, key=lambda x: -x[2]):
        for cl in clusters:
            if _same_line(cl[0][0], cl[0][1], it[0], it[1], 5 * tol):
                cl.append(it)
                break
        else:
            clusters.append([it])
    # a line can carry two wheels (left and right without camber) and what lies between them (driveshafts, a spool):
    # split it at the wheel features (the largest radii) and keep with each wheel what is near it
    split: list[list] = []
    for cl in clusters:
        d0, o0 = cl[0][1], cl[0][0]
        r_line = max(x[2] for x in cl)
        rows = [(*_axial(x, o0, d0), x) for x in cl]
        seeds = sorted([r for r in rows if r[2][2] >= max(WHEEL_RADIUS_MM / s, 0.8 * r_line)], key=lambda r: r[0])
        if r_line * s < WHEEL_RADIUS_MM or not seeds:
            cur: list = []
            hi = -math.inf
            for a, b, x in sorted(rows, key=lambda r: r[0]):
                if cur and a - hi > 250.0 / s:
                    split.append(cur)
                    cur = []
                    hi = -math.inf
                cur.append(x)
                hi = max(hi, b)
            if cur:
                split.append(cur)
            continue
        sg: list[list[float]] = []
        for a, b, _ in seeds:
            if sg and a - sg[-1][1] <= 100.0 / s:
                sg[-1][1] = max(sg[-1][1], b)
            else:
                sg.append([a, b])
        out: list[list] = [[] for _ in sg]
        for a, b, x in rows:
            c = 0.5 * (a + b)
            best = min(range(len(sg)), key=lambda i: (max(0.0, sg[i][0] - b, a - sg[i][1]),
                                                      abs(c - 0.5 * (sg[i][0] + sg[i][1]))))
            if max(0.0, sg[best][0] - b, a - sg[best][1]) <= 250.0 / s:
                out[best].append(x)
        split += [o for o in out if o]
    cands: list[Wheel] = []
    for cl in split:
        r_max = max(x[2] for x in cl)
        if r_max * s < WHEEL_RADIUS_MM or len(cl) < 2:
            continue
        cl.sort(key=lambda x: -x[2])
        k = len(cands)
        w = _wheel_of_line(F, asm, cl, k)
        if w is not None:
            cands.append(w)
    chosen, axles, why = _select_wheels(cands, s)
    notes += why
    for k, w in enumerate(chosen):            # the chosen wheels are numbered 0.. in their order (axles: 0-1, 2-3)
        notes += [n.replace(f"wheel {w.id + 1}:", f"wheel {k + 1}:") for n in w.notes]
        w.id = k
        if not w.wc:
            notes.append(f"wheel {k + 1}: no tyre torus or rim barrel on the spin axis; wheel centre not found")
    return chosen, notes, axles


def _wheel_of_line(F: Features, asm: Any, cl: list, k: int) -> "Wheel | None":
    """One wheel candidate from the coaxial features of one line (``cl``, largest radius first).

    Spin axis: the hub bearing bore (the bore of the part the wheel bearings fit into: the upright), not the tyre's
    own axis (a wheel assembly mated a little off the upright). Wheel centre: the mid-plane of the tyre's axial
    extent (the widest round part on the line, by its exact bounding along the axis), cross-checked with the rim's,
    projected onto the spin axis; an exact feature on that plane (the tyre torus, the shoulder tori, the rim barrel)
    gives the snap when there is one. Without a round part the tyre and rim features (``_wheel_centre``). Spin
    point: midway between the wheel bearings that fit the hub bore (one bearing: its mid-plane)."""
    s = F.scale
    r_line = max(x[2] for x in cl)
    oc, d = cl[0][0], cl[0][1]
    old_wc, tyre_r, rim_r, nn = _wheel_centre(F, asm, cl, k)
    groups = [g for x in cl if isinstance(x[4], CoaxSet) for g in x[4].groups]
    all_holes = [g for g in groups if g.hole]

    def outer(g: Group) -> float | None:
        return max((c.r for c in g.faces if not c.hole), default=None)

    def seats(h: Group, r: float) -> bool:        # a hole face of h of radius r (a bearing seat)
        return any(c.hole and abs(c.r - r) * s < 0.05 for c in h.faces)

    # ---- the hub bearing bore: a bore of a part (not a ring) that wheel bearings (rings on the line) fit into
    rings = [g for g in all_holes if F.sleeve[g.inst] and outer(g) is not None]
    housing = None
    best = None
    for h in all_holes:
        if F.sleeve[h.inst] or not 10.0 <= h.r_min * s <= 90.0 or h.length * s < 15.0:
            continue
        fit = [g for g in rings if g.inst != h.inst and seats(h, outer(g))]
        if not fit:
            continue
        key = (len({round(float(g.mid @ h.d) * s, 1) for g in fit}), h.length)
        if best is None or key > best[0]:
            best = (key, h, fit)
    if best is not None:
        _, housing, ring_fit = best
        oc, d, _ = _canon(housing.oc, housing.d)
    centre_old = _feature_point(old_wc[0][2]) if old_wc else None

    def on_axis(f: Any, what: str) -> tuple[Any, str]:
        """The feature projected onto the hub bore's axis (when it is not on it already)."""
        if housing is None:
            return f, ""
        p = _feature_point(f)
        v = p - housing.oc
        off = float(np.linalg.norm(v - (v @ housing.d) * housing.d)) * s
        if off < 1e-6:
            return f, ""
        return Foot(housing.face, f), (f"; projected onto the hub bearing bore's axis (part {_nm(asm, housing.inst)}): "
                                       f"{what} is {off:.2f} mm off it in the CAD")
    # ---- wheel centre: the tyre's (and rim's) mid-plane
    rp = _round_parts(F, asm, cl)
    notes = [] if rp else list(nn)
    wc: list[tuple[str, str, Any, str]] = []
    tyre_radius, rim_radius = tyre_r, rim_r
    r_wheel = r_line
    if rp:
        o0, d0 = cl[0][0], cl[0][1]
        tyre = rp[0]
        rim = next((r for r in rp[1:] if r[1] < 0.97 * tyre[1]), None)
        t_mid = 0.5 * (tyre[2] + tyre[3])
        tyre_radius = tyre[1] * s
        r_wheel = tyre[1]
        if rim is not None:
            rim_radius = rim[1] * s
        feat = _extent_feature(F, asm, tyre[0], o0, d0, tyre[2], tyre[3])
        # an exact feature of the old kind on the same plane gives the same point with a plain snap
        for c in old_wc:
            if c[0] != "low" or "shoulder" not in c[3]:
                q = _feature_point(c[2])
                if abs(float((q - o0) @ d0) - t_mid) * s < 0.005 and float(np.linalg.norm(
                        (q - o0) - ((q - o0) @ d0) * d0)) * s < 1.0:
                    feat = c[2]
                    break
        desc = (f"mid-plane of the tyre (the widest round part on the spin axis, part {_nm(asm, tyre[0])}: "
                f"{tyre[1] * s:.1f} mm radius, {(tyre[3] - tyre[2]) * s:.1f} mm wide)")
        if feat is None:
            notes.append(f"wheel {k + 1}: the tyre's sides are not faces of revolution: its mid-plane is not an exact "
                         "snap")
        if rim is not None:
            r_mid = 0.5 * (rim[2] + rim[3])
            gap = abs(r_mid - t_mid) * s
            rfeat = _extent_feature(F, asm, rim[0], o0, d0, rim[2], rim[3])
            rdesc = (f"mid-plane of the rim (part {_nm(asm, rim[0])}: {rim[1] * s:.1f} mm radius, "
                     f"{(rim[3] - rim[2]) * s:.1f} mm wide)")
            if feat is not None:
                f2, why = on_axis(feat, "the tyre's axis")
                if gap < WC_AGREE_MM:
                    wc.append(("high", "", f2, desc + f"; the rim's mid-plane agrees within {gap:.2f} mm" + why))
                else:
                    wc.append(("low", "", f2, desc + f"; the rim's mid-plane is {gap:.1f} mm away: check which is the "
                                              "centre plane" + why))
                    notes.append(f"wheel {k + 1}: the tyre and rim mid-planes are {gap:.1f} mm apart")
            if rfeat is not None:
                f2, why = on_axis(rfeat, "the rim's axis")
                wc.append(("medium" if feat is None and gap < WC_AGREE_MM else "low", "", f2,
                           rdesc + ("; the tyre's mid-plane is not an exact snap" if feat is None else "") + why))
        elif feat is not None:
            f2, why = on_axis(feat, "the tyre's axis")
            wc.append(("medium", "", f2, desc + "; only one round part gives the centre plane (no rim found)" + why))
        for c in old_wc:                             # the other features, as alternatives
            if all(c[2] is not x[2] and not (isinstance(x[2], Foot) and x[2].b is c[2]) for x in wc):
                wc.append(("low", c[1], c[2], c[3].split("; the wheel-centre features disagree")[0]))
    if not wc:
        wc = [(cf, md, *on_axis(f, "the feature's axis")[:1], ev + on_axis(f, "the feature's axis")[1])
              for cf, md, f, ev in old_wc]
    wc = [(cf, _mode_of(f, md), f, ev) for cf, md, f, ev in wc]
    centre = _feature_point(wc[0][2]) if wc else (housing.mid if housing is not None else
                                                  (centre_old if centre_old is not None else oc))
    # ---- spin axis point: the wheel bearings in the hub bore
    holes = [g for g in all_holes if 10.0 <= g.r_min * s <= 70.0 and g.length * s <= 120.0]
    sp: list[tuple[str, str, Any, str]] = []
    if housing is not None and ring_fit:
        pos: dict[float, Group] = {}
        for g in sorted(ring_fit, key=lambda g: float(g.mid @ housing.d)):
            t = round(float(g.mid @ housing.d) * s, 1)
            pos.setdefault(t, g)
        ts = sorted(pos)
        if len(ts) >= 2:
            a, b = pos[ts[0]], pos[ts[-1]]
            f, why = on_axis(Pair(a.face, b.face), "the bearings' axis")
            sp.append(("high", "midpoint", f, f"midway between the two wheel bearings (radius {a.r_min * s:.1f} mm, "
                                              f"{abs(ts[-1] - ts[0]):.1f} mm apart) in the hub bearing bore of part "
                                              f"{_nm(asm, housing.inst)}" + why))
        else:
            g = pos[ts[0]]
            sp.append(("high", "cylinder_axis_mid", g.face, f"mid-plane of the wheel bearing (radius "
                                                            f"{g.r_min * s:.1f} mm) on part {_nm(asm, g.inst)}"))
        sp.append(("low", "cylinder_axis_mid", housing.face, f"mid-plane of the hub bearing bore (radius "
                                                             f"{housing.r_min * s:.1f} mm) on part "
                                                             f"{_nm(asm, housing.inst)}"))
    else:
        def fits(g: Group) -> bool:
            o = outer(g)
            return o is not None and any(h.inst != g.inst and seats(h, o) for h in all_holes)

        def housing_of(g: Group) -> bool:          # a bore that a ring on the axis fits into
            return any(h.inst != g.inst and abs(max((c.r for c in h.faces if not c.hole), default=-1.0) - g.r_min)
                       * s < 0.05 for h in all_holes)

        for g in sorted(holes, key=lambda g: (not (F.sleeve[g.inst] and fits(g)), not housing_of(g),
                                              not F.sleeve[g.inst], abs(float((g.mid - centre) @ d)) < 5.0 / s,
                                              g.r_min)):
            if np.linalg.norm(g.mid - centre) * s < 5.0:
                continue
            ring = F.sleeve[g.inst]
            fit = fits(g) if ring else housing_of(g)
            sp.append(("high" if fit else "medium", "cylinder_axis_mid", g.face,
                       f"mid-plane of the {'wheel bearing' if ring else 'hub bearing bore'} "
                       f"(radius {g.r_min * s:.1f} mm) on part {_nm(asm, g.inst)}"
                       + ("" if fit else ("; it sits in no bore on the axis (a driveshaft joint or a spacer?)" if ring
                                          else "; no bearing ring sits in it"))))
        if sp and sp[0][0] == "high":
            p0 = _feature_point(sp[0][2])
            for row in sp[1:]:
                if row[0] == "high" and abs(float((_feature_point(row[2]) - p0) @ d)) * s > WC_AGREE_MM:
                    sp = [("medium" if i == 0 else r[0], r[1], r[2], r[3] + ("; the bearing and its bore give "
                           "different mid-planes" if i == 0 else "")) for i, r in enumerate(sp)]
                    break
    sp = [(cf, _mode_of(f, md), f, ev) for cf, md, f, ev in sp]
    w = Wheel(k, oc, d, r_wheel, {x[3] for x in cl}, wc, sp, centre, tyre_radius, rim_radius,
              bool(rp) or any(c[0] in ("high", "medium") for c in wc), notes)
    w.housing = housing
    w.round = [r[0] for r in (rp[:1] + ([rim] if rp and rim is not None else []))]
    return w


def _mode_of(f: Any, mode: str) -> str:
    """The snap mode of a wheel feature."""
    if isinstance(f, Foot):
        return "axis_point"
    if isinstance(f, Pair):
        return "midpoint"
    if isinstance(f, AxExt):
        return "axis_extent"
    if isinstance(f, Tor):
        return "torus_centre"
    return mode or "cylinder_axis_mid"


def _select_wheels(cands: list[Wheel], s: float) -> tuple[list[Wheel], list[tuple[int, int]] | None, list[str]]:
    """The four candidates that form a car, else the best axle, else the best single wheel (with notes)."""
    notes: list[str] = []
    # one wheel per place: a candidate coaxial with a better one and within its radius is the same wheel
    order = sorted(cands, key=lambda w: (not w.tyre_like, -w.r_max, -len(w.parts)))
    kept: list[Wheel] = []
    for w in order:
        if any(_par(w.d, v.d, 1e-4) and np.linalg.norm(w.centre - v.centre) < max(w.r_max, v.r_max) for v in kept):
            continue
        kept.append(w)
    pool = kept[:10]
    cos15 = math.cos(math.radians(15.0))

    def axle_ok(x: Wheel, y: Wheel) -> bool:
        v = x.centre - y.centre
        L = float(np.linalg.norm(v))
        if L * s < 400.0 or abs(float(x.d @ y.d)) < cos15:
            return False
        u = v / L
        if abs(float(u @ x.d)) < 0.9 or abs(float(u @ y.d)) < 0.9:
            return False
        return max(x.r_max, y.r_max) / min(x.r_max, y.r_max) <= 1.15

    def score(ws: Sequence[Wheel]) -> float:
        return sum(1000.0 * bool(w.tyre_like) + w.r_max * s for w in ws)

    best = None
    from itertools import combinations
    for four in combinations(range(len(pool)), 4):
        W = [pool[i] for i in four]
        for (a, b), (c, d) in (((0, 1), (2, 3)), ((0, 2), (1, 3)), ((0, 3), (1, 2))):
            if not (axle_ok(W[a], W[b]) and axle_ok(W[c], W[d])):
                continue
            la, lb = W[a].centre - W[b].centre, W[c].centre - W[d].centre
            ta, tb = float(np.linalg.norm(la)), float(np.linalg.norm(lb))
            if abs(float(la @ lb)) / (ta * tb) < cos15 or not 0.6 <= ta / tb <= 1.0 / 0.6:
                continue
            m = 0.5 * (W[a].centre + W[b].centre) - 0.5 * (W[c].centre + W[d].centre)
            wb = float(np.linalg.norm(m))
            if wb * s < 500.0 or abs(float(m @ la)) / (wb * ta) > 0.25:
                continue
            ra = max(W[a].r_max, W[b].r_max)
            rb = max(W[c].r_max, W[d].r_max)
            if max(ra, rb) / min(ra, rb) > 1.6:
                continue
            sc = score(W)
            if best is None or sc > best[0]:
                best = (sc, [W[a], W[b], W[c], W[d]])
    other = [w for w in kept if best is not None and w not in best[1] and w.r_max * s >= WHEEL_RADIUS_MM]
    by_r: dict[int, int] = {}
    for w in other:
        by_r[int(round(w.r_max * s))] = by_r.get(int(round(w.r_max * s)), 0) + 1
    for r, n in sorted(by_r.items(), key=lambda x: -x[0])[:3]:
        notes.append((f"a round part of {r} mm radius" if n == 1 else f"{n} round parts of {r} mm radius")
                     + " on their own axes (not one of the four wheels: a steering wheel, a spool, a sprocket, a "
                       "brake caliper?) ignored")
    if len(by_r) > 3:
        notes.append(f"{sum(n for r, n in sorted(by_r.items(), key=lambda x: -x[0])[3:])} more round parts on their "
                     "own axes ignored")
    if best is not None:
        return best[1], [(0, 1), (2, 3)], notes
    pair = None
    for x in range(len(pool)):
        for y in range(x + 1, len(pool)):
            if axle_ok(pool[x], pool[y]):
                sc = score([pool[x], pool[y]])
                if pair is None or sc > pair[0]:
                    pair = (sc, [pool[x], pool[y]])
    if pair is not None:
        notes.append(f"{len(cands)} wheel candidates do not form a car of four wheels; one axle found: set the frame "
                     "by hand")
        return pair[1], None, notes
    side = None
    for x in range(len(pool)):
        for y in range(x + 1, len(pool)):
            a, b = pool[x], pool[y]
            v = a.centre - b.centre
            L = float(np.linalg.norm(v))
            if L * s >= 500.0 and abs(float(a.d @ b.d)) >= cos15 and abs(float(v @ a.d)) / L < 0.25 and \
                    max(a.r_max, b.r_max) / min(a.r_max, b.r_max) <= 1.6 and a.tyre_like and \
                    b.tyre_like:
                sc = score([a, b])
                if side is None or sc > side[0]:
                    side = (sc, [a, b])
    if side is not None:
        notes.append("two wheels on one side of the car (a half car): set the frame by hand and give the centre plane")
        return side[1], None, notes
    tyres = [w for w in pool if w.tyre_like]
    if tyres:
        if len(cands) > 1:
            notes.append(f"{len(cands)} wheel candidates do not form a car: only the most wheel-like one is used")
        return tyres[:1], None, notes
    if cands:
        notes.append(f"{len(cands)} round part(s) of 60 mm radius or more, none with a tyre or rim: no wheel proposed")
    return [], None, notes


def _cyl_end(c: Cyl, end: str) -> np.ndarray:
    """The point of a cylinder face's axis at its own 'start' or 'end' (as ``snap``'s cylinder_axis_at)."""
    lo = (end == "start") != c.flip
    return c.oc + (c.t0 if lo else c.t1) * c.d


def _axis_of(f: Any) -> tuple[np.ndarray, np.ndarray]:
    """The axis (point, unit direction) of a cylinder face or group."""
    return f.oc, f.d


def _rot(p: np.ndarray, a: np.ndarray, b: np.ndarray, ang_deg: float) -> np.ndarray:
    """p turned by ang_deg about the line a to b (right hand), as ``snap.turn``."""
    u = _unit(b - a)
    v = p - a
    t = math.radians(ang_deg)
    return a + v * math.cos(t) + np.cross(u, v) * math.sin(t) + u * float(u @ v) * (1.0 - math.cos(t))


def _feature_point(f: Any) -> np.ndarray:
    if isinstance(f, Pair):
        if f.ea is not None:
            return 0.5 * (_cyl_end(f.a, f.ea) + _cyl_end(f.b, f.eb))
        return 0.5 * (_feature_point(f.a) + _feature_point(f.b))
    if isinstance(f, Foot):
        o, d = _axis_of(f.a)
        q = _feature_point(f.b)
        return o + float((q - o) @ d) * d
    if isinstance(f, Turned):
        return _rot(_feature_point(f.p), _feature_point(f.a), _feature_point(f.b), f.angle_deg)
    if isinstance(f, AxExt):
        return f.point
    if isinstance(f, Tor):
        return f.centre
    if isinstance(f, Cyl):
        return f.oc + 0.5 * (f.t0 + f.t1) * f.d
    if isinstance(f, Group):
        return f.mid
    if isinstance(f, Sph):
        return f.centre
    if isinstance(f, Joint):
        return f.point
    raise TypeError(type(f))


def _feature_faces(f: Any) -> list[int]:
    """The global face ids of a feature (to highlight them)."""
    if isinstance(f, Pair):
        return _feature_faces(f.a) + _feature_faces(f.b)
    if isinstance(f, Foot):
        return _feature_faces(f.b) + _feature_faces(f.a)
    if isinstance(f, Turned):
        return _feature_faces(f.p)
    if isinstance(f, (Tor, Cyl, AxExt)):
        return [f.face]
    if isinstance(f, Group):
        return [f.face.face]
    if isinstance(f, Sph):
        return list(f.faces)
    if isinstance(f, Joint):
        return list(f.faces)
    return []


def _nm(asm: Any, inst: int) -> str:
    return f"'{asm.instances[inst].display_name}'"


def _joints(F: Features, wheels: list[Wheel], tree: "_Tree | None" = None) -> list[Joint]:
    s = F.scale
    tol = TOL_LINE_MM / s
    out: list[Joint] = []
    # ---- spheres, clustered across parts by centre
    good = [x for x in F.sph if JOINT_RADIUS_MM[0] <= x.r * s <= JOINT_RADIUS_MM[1] and x.area_frac >= 0.2]
    for x in sorted(good, key=lambda x: (-x.area_frac, x.r)):
        for j in out:
            if np.linalg.norm(j.point - x.centre) < TOL_CENTRE_MM / s:
                j.parts.add(x.inst)
                j.alts.append(("another spherical face of the joint", x))
                break
        else:
            out.append(Joint(len(out), "sphere", x.centre, x.r, x.inst, list(x.faces), {x.inst}, what="sphere",
                             area=x.area_frac))
    C = np.array([j.point for j in out]) if out else np.zeros((0, 3))
    # ---- pivots: hole groups whose axis carries no ball and is not a wheel axis
    on_wheel = set()
    for g in F.groups:
        for w in wheels:
            if _same_line(w.oc, w.d, g.oc, g.d, 5 * tol):
                on_wheel.add(id(g))
    cand = []
    for g in F.groups:
        if not g.hole or id(g) in on_wheel:
            continue
        if not (BORE_RADIUS_MM[0] <= g.r_min * s <= BORE_RADIUS_MM[1] and BORE_LENGTH_MM[0] <= g.length * s
                <= BORE_LENGTH_MM[1]):
            continue
        if len(C):
            dist, _ = _line_dist(C, g.oc, g.d)
            if np.any(dist < ON_BALL_MM / s):
                continue
        cand.append(g)
    # one pivot = coaxial hole groups whose extents touch (within 12 mm): a bush, its bracket lugs, the bores of a
    # rocker and its pivot brackets (single linkage, independent of the file order)
    parent = list(range(len(cand)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def ext(h: Group, ref: Group) -> tuple[float, float]:
        """h's extent along ref's axis, from ref's axis point."""
        sg = float(h.d @ ref.d)
        base = float((h.oc - ref.oc) @ ref.d)
        a, b = base + h.t0 * sg, base + h.t1 * sg
        return min(a, b), max(a, b)

    for a in range(len(cand)):
        g = cand[a]
        for b in range(a + 1, len(cand)):
            h = cand[b]
            if _same_line(g.oc, g.d, h.oc, h.d, tol):
                h0, h1 = ext(h, g)
                if max(g.t0, h0) - min(g.t1, h1) <= 12.0 / s:
                    parent[find(a)] = find(b)
    groups_of: dict[int, list[Group]] = {}
    for a, g in enumerate(cand):
        groups_of.setdefault(find(a), []).append(g)
    for cl in groups_of.values():
        out.append(_pivot(F, cl, len(out), ext))
    # ---- a ball in another member's clevis (mates not exact): the clevis is part of the ball's joint
    _clevises(F, out)
    if tree is not None:
        for j in out:
            if j.kind == "sphere":
                j.member = tree.lca(j.parts)
        _dedupe_balls(out, tree)
        for j in out:
            if j.kind == "sphere":
                j.member = tree.lca(j.parts)
    out = [j for j in out if not j.absorbed]
    for k, j in enumerate(out):
        j.id = k
    out += _empty_clevises(F, out, len(out))
    # ---- hosts: parts whose coaxial set runs through the joint (within its extent and a margin); for a pivot, an
    # axis through the pivot's axis within its extent
    m = HOST_MARGIN_MM / s
    jl = _JointLines(out, s)
    for cs in F.coax:
        if not out:
            break
        dist, t = jl.on(cs)
        ok = (dist < tol) & (t >= cs.t0 - m) & (t <= cs.t1 + m)
        for k in np.flatnonzero(ok):
            out[k].hosts.add(cs.inst)
    for j in out:                     # the clevis's parts (lugs, spacers, bolt) host its ball
        if j.clevis is not None:
            j.hosts |= set(j.clevis["parts"])
    return out


class _Tree:
    """The assembly tree of the STEP file (instance paths): the sub-assembly (member) a set of parts shares, and how
    many parts a sub-assembly holds. The root and the sub-assemblies that hold most of the car are no members."""

    def __init__(self, names: Sequence[str]) -> None:
        self.paths = [tuple(str(n).split("/")) for n in names]
        self.count: dict[tuple[str, ...], int] = {}
        for p in self.paths:
            for k in range(1, len(p)):
                self.count[p[:k]] = self.count.get(p[:k], 0) + 1
        self.n = len(self.paths)

    def parent(self, inst: int) -> tuple[str, ...]:
        return self.paths[inst][:-1]

    def lca(self, insts: Any) -> tuple[str, ...] | None:
        """The deepest sub-assembly holding every part of ``insts`` (None: only the root, or a flat file)."""
        ps = [self.parent(i) for i in insts]
        if not ps:
            return None
        k = 0
        while all(len(p) > k for p in ps) and len({p[k] for p in ps}) == 1:
            k += 1
        node = ps[0][:k]
        if len(node) < 2 or self.count.get(node, 0) > 0.5 * self.n:
            return None
        return node

    def under(self, inst: int, node: tuple[str, ...] | None) -> bool:
        return node is not None and self.paths[inst][:len(node)] == node

    def name(self, node: tuple[str, ...] | None) -> str:
        return node[-1] if node else ""


#: a hole whose axis passes this close to a ball's centre is the ball's own clevis (the ball is on its bolt)
ON_BALL_MM = 0.1
#: a ball this far (radially) from a bolt or lug axis still sits in that clevis (a mate that is not exact)
CLEVIS_MM = 5.0


def _gap(F: Features, gs: Sequence[Group], oc: np.ndarray, d: np.ndarray, t_hint: float | None,
         exclude: set[int]) -> tuple[float, float, Any, Any] | None:
    """The free space of a clevis along the axis (oc, d): the coaxial hole groups ``gs`` (lugs, spacers, washers;
    the parts in ``exclude`` and any group around ``t_hint`` left out: the ball's own housing) merged into occupied
    runs; the gap is the space between two runs that holds ``t_hint`` (the ball's position), or the longest gap of
    2 mm or more. Returns (t_lo, t_hi, face at t_lo with its end, face at t_hi with its end) or None."""
    s = F.scale
    iv = []
    for g in gs:
        if g.inst in exclude:
            continue
        sg = float(g.d @ d)
        base = float((g.oc - oc) @ d)
        rows = []
        for c in g.faces:
            a, b = sorted((base + c.t0 * sg, base + c.t1 * sg))
            lo_is_start = (not c.flip) == (sg > 0)
            rows.append((a, b, (c, "start" if lo_is_start else "end"), (c, "end" if lo_is_start else "start")))
        if t_hint is not None and any(a < t_hint - 0.01 / s and b > t_hint + 0.01 / s for a, b, _, _ in rows):
            continue                                      # around the ball: its housing or race, not a lug
        iv += rows
    if not iv:
        return None
    iv.sort(key=lambda x: x[0])
    runs: list[list[Any]] = []
    for a, b, ea, eb in iv:
        if runs and a <= runs[-1][1] + 0.05 / s:
            if b > runs[-1][1]:
                runs[-1][1], runs[-1][3] = b, eb
        else:
            runs.append([a, b, ea, eb])
    gaps = [(runs[i][1], runs[i + 1][0], runs[i][3], runs[i + 1][2]) for i in range(len(runs) - 1)]
    gaps = [g for g in gaps if (g[1] - g[0]) * s >= 2.0]
    if t_hint is not None:
        gaps = [g for g in gaps if g[0] - 0.5 / s <= t_hint <= g[1] + 0.5 / s]
    if not gaps:
        return None
    return max(gaps, key=lambda g: g[1] - g[0])


def _group_arrays(F: Features) -> dict[str, np.ndarray]:
    """The groups' axes and extents as arrays (computed once per ``Features``)."""
    ga = getattr(F, "_garr", None)
    if ga is None or len(ga["hole"]) != len(F.groups):
        G = F.groups
        ga = {"oc": np.array([g.oc for g in G]).reshape(-1, 3), "d": np.array([g.d for g in G]).reshape(-1, 3),
              "t0": np.array([g.t0 for g in G], float), "t1": np.array([g.t1 for g in G], float),
              "hole": np.array([g.hole for g in G], bool)}
        F._garr = ga  # type: ignore[attr-defined]
    return ga


def _coaxial_groups(F: Features, oc: np.ndarray, d: np.ndarray, near: np.ndarray, reach: float, tol: float,
                    holes: bool = True) -> list[Group]:
    """The hole (or solid) groups on the axis (oc, d) within ``tol`` and parallel within 0.8 deg, whose extent comes
    within ``reach`` of the point ``near`` along it."""
    if not F.groups:
        return []
    ga = _group_arrays(F)
    cos = ga["d"] @ d
    v = ga["oc"] - oc
    base = v @ d
    dist = np.linalg.norm(v - base[:, None] * d, axis=1)
    ok = (ga["hole"] == holes) & (np.abs(np.abs(cos) - 1.0) <= 1e-4) & (dist <= tol)
    a = base + ga["t0"] * cos
    b = base + ga["t1"] * cos
    lo, hi = np.minimum(a, b), np.maximum(a, b)
    t_near = float((near - oc) @ d)
    ok &= (lo - reach <= t_near) & (t_near <= hi + reach)
    return [F.groups[i] for i in np.flatnonzero(ok)]


def _empty_clevises(F: Features, J: list[Joint], start: int) -> list[Joint]:
    """Clevises with nothing in them: a bolt through lugs (coaxial holes of other parts) with a free gap and no
    joint on its axis there. A member left out of the CAD on one side leaves them; they are only used to place that
    side's suggested points (``_mirror_fill``), never for a role."""
    s = F.scale
    balls = {i for j in J if j.kind == "sphere" for i in j.parts}
    P = np.array([j.point for j in J]).reshape(-1, 3)
    out: list[Joint] = []
    seen: list[np.ndarray] = []
    for g in F.groups:
        if g.hole or not 1.9 <= g.r_min * s <= 6.5 or not 10.0 <= g.length * s <= 80.0 or g.inst in balls:
            continue
        mid = g.oc + 0.5 * (g.t0 + g.t1) * g.d
        if len(P):
            dist, t = _line_dist(P, g.oc, g.d)
            if np.any((dist < CLEVIS_MM / s) & (t >= g.t0 - 3.0 / s) & (t <= g.t1 + 3.0 / s)):
                continue
        gs = [h for h in _coaxial_groups(F, g.oc, g.d, mid, 0.5 * (g.t1 - g.t0), 0.6 / s)
              if h.inst != g.inst and h.inst not in balls and h.length * s <= 40.0 and 1.5 <= h.r_min * s <= 15.0]
        if len({h.inst for h in gs}) < 1 or len(gs) < 2:
            continue
        gap = _gap(F, gs, g.oc, g.d, None, set())
        if gap is None:
            continue
        lo, hi, ea, eb = gap
        if not (g.t0 <= lo and hi <= g.t1):
            continue
        feat = Foot(g.face, Pair(ea[0], eb[0], ea[1], eb[1]))
        pt = _feature_point(feat)
        if any(float(np.linalg.norm(pt - q)) * s < 0.5 for q in seen):
            continue
        seen.append(pt)
        j = Joint(start + len(out), "pivot", pt, min(h.r_min for h in gs), ea[0].inst, [ea[0].face, eb[0].face],
                  set(), {g.inst} | {h.inst for h in gs}, axis=g.d, group=gs[0],
                  what="empty clevis (a bolt through lugs, nothing between them)")
        j.feature = feat
        j.span = (g.oc + lo * g.d, g.oc + hi * g.d)
        j.note = f"a {(hi - lo) * s:.1f} mm gap between the lugs, nothing in it"
        j.empty = True
        out.append(j)
    return out


def _clevises(F: Features, J: list[Joint]) -> None:
    """Every ball (sphere joint) that sits in a clevis of other parts: a bolt (a solid cylinder) or lug holes whose
    axis passes within ``CLEVIS_MM`` of the ball's centre. The clevis point is on the bolt's axis (else the lugs'),
    midway across the gap between the lugs that holds the ball (``_gap``); its offset from the ball centre is the
    CAD's mate error. Pivots on that axis around the ball become part of the ball's joint (``absorbed``)."""
    s = F.scale
    # a ball's or race's own cylinders (of any rod end: overlapping designs share a clevis) are never its clevis
    balls = {i for j in J if j.kind == "sphere" for i in j.parts}
    bolts = [g for g in F.groups if not g.hole and 1.9 <= g.r_min * s <= 6.5 and g.length * s >= 10.0
             and g.inst not in balls]
    holes = [g for g in F.groups if g.hole and 1.5 <= g.r_min * s <= 15.0 and g.length * s <= 40.0
             and g.inst not in balls]
    if not bolts and not holes:
        return
    BO = np.array([g.oc for g in bolts]) if bolts else np.zeros((0, 3))
    BD = np.array([g.d for g in bolts]) if bolts else np.zeros((0, 3))
    HO = np.array([g.oc for g in holes]) if holes else np.zeros((0, 3))
    HD = np.array([g.d for g in holes]) if holes else np.zeros((0, 3))
    piv = [j for j in J if j.kind == "pivot"]
    for j in J:
        if j.kind != "sphere":
            continue
        c = j.point
        best = None
        for arr_o, arr_d, gs in ((BO, BD, bolts), (HO, HD, holes)):
            if not len(gs):
                continue
            v = c - arr_o
            t = np.einsum("ij,ij->i", v, arr_d)
            dist = np.linalg.norm(v - t[:, None] * arr_d, axis=1)
            for k in np.flatnonzero(dist < CLEVIS_MM / s):
                g = gs[k]
                if g.inst in j.parts or not (g.t0 - 3.0 / s <= t[k] <= g.t1 + 3.0 / s):
                    continue
                if best is None or dist[k] < best[0] - 1e-9:
                    best = (float(dist[k]), g)
            if best is not None:
                break                                      # a bolt is the axis when there is one
        if best is None:
            continue
        radial, ref = best
        j.off_axis = radial * s
        oc, d = ref.oc, ref.d
        gs = _coaxial_groups(F, oc, d, c, 25.0 / s, 0.6 / s)
        t_b = float((c - oc) @ d)
        gap = _gap(F, gs, oc, d, t_b, balls)
        if gap is None:
            continue
        lo, hi, ea, eb = gap
        pair = Pair(ea[0], eb[0], ea[1], eb[1])
        bolt = ref if not ref.hole else None
        feat = Foot(bolt.face, pair) if bolt is not None else pair
        point = _feature_point(feat)
        parts = {g.inst for g in gs} | ({bolt.inst} if bolt is not None else set())
        # how far the bolt's axis is from the lug bores it sits in (a bolt mated off its bores moves the clevis point)
        bolt_lug = 0.0
        if bolt is not None:
            for f in (ea[0], eb[0]):
                v = np.asarray(f.oc, float) - oc
                bolt_lug = max(bolt_lug, float(np.linalg.norm(v - float(v @ d) * d)) * s)
        j.clevis = {"feature": feat, "point": point, "radial": radial * s, "bolt_lug": bolt_lug,
                    "offset": float(np.linalg.norm(point - c)) * s, "axial": abs(0.5 * (lo + hi) - t_b) * s,
                    "gap": (hi - lo) * s, "bolt": bolt.inst if bolt is not None else None, "parts": parts,
                    "lugs": sorted({ea[0].inst, eb[0].inst}), "axis": d}
        for p in piv:
            if p.absorbed or p.axis is None or abs(abs(float(p.axis @ d)) - 1.0) > 1e-4:
                continue
            v = p.point - oc
            if float(np.linalg.norm(v - (v @ d) * d)) < 0.6 / s and p.span is not None:
                a, b = sorted(float((e - oc) @ d) for e in p.span)
                if a - j.radius <= t_b <= b + j.radius:
                    p.absorbed = True
                    j.clevis.setdefault("pivots", []).append(p)


def _dedupe_balls(J: list[Joint], tree: "_Tree") -> None:
    """Balls of one member in one clevis (a rod end's ball and its race modelled apart, or left a few mm apart by a
    mate) are one joint: the most complete sphere stays, the others are absorbed. One member: their sub-assembly
    holds four ball joints or fewer (overlapping alternative designs of a rod are never merged)."""
    holders: dict[tuple[str, ...], set[int]] = {}
    for j in J:
        if j.kind == "sphere":
            for p in j.parts:
                path = tree.parent(p)
                for k in range(2, len(path) + 1):
                    holders.setdefault(path[:k], set()).add(j.id)
    by: dict[tuple[float, float, float], list[Joint]] = {}
    for j in J:
        if j.kind == "sphere" and j.clevis is not None:
            key = tuple(round(float(c) * 20.0) / 20.0 for c in j.clevis["point"])
            by.setdefault(key, []).append(j)
    for js in by.values():
        if len(js) < 2:
            continue
        js.sort(key=lambda j: (-j.area, j.radius))
        keep = js[0]
        for o in js[1:]:
            node = tree.lca(keep.parts | o.parts)
            if node is None or len(holders.get(node, ())) > 4:
                continue
            o.absorbed = True
            keep.parts |= o.parts
            keep.alts.append(("another ball or race of the joint (the CAD left it "
                              f"{float(np.linalg.norm(o.point - keep.point)):.1f} mm away)",
                              Sph(o.inst, list(o.faces), o.point, o.radius, o.area)))


class _JointLines:
    """Where a coaxial set's axis meets each joint: a sphere joint by its centre; a pivot by its axis (the closest
    approach of the two axes, within the pivot's axial extent and 20 mm), so a tube aimed at a pivot is found
    whichever lug or bore gives the pivot's point. ``on(cs)`` -> (distances, parameters along cs.d)."""

    def __init__(self, J: Sequence[Joint], s: float) -> None:
        n = len(J)
        self.P = np.array([j.point for j in J]) if n else np.zeros((0, 3))
        self.A = np.zeros((n, 3))
        self.lo = np.zeros(n)
        self.hi = np.zeros(n)
        self.piv = np.zeros(n, bool)
        for i, j in enumerate(J):
            if j.kind == "pivot" and j.axis is not None:
                self.piv[i] = True
                self.A[i] = j.axis
                if j.span is not None:
                    a, b = (float((e - j.point) @ j.axis) for e in j.span)
                    self.lo[i], self.hi[i] = min(a, b), max(a, b)
        self.margin = 20.0 / s

    def on(self, cs: Any) -> tuple[np.ndarray, np.ndarray]:
        w = self.P - cs.oc
        t = w @ cs.d
        dist = np.linalg.norm(w - np.outer(t, cs.d), axis=1)
        if self.piv.any():
            b = self.A @ cs.d
            den = 1.0 - b * b
            sel = self.piv & (den > 1e-6)
            if sel.any():
                dd = np.einsum("ij,ij->i", self.A[sel], w[sel])
                e = t[sel]
                u = (b[sel] * e - dd) / den[sel]
                tt = (e - b[sel] * dd) / den[sel]
                gap = np.linalg.norm(w[sel] + u[:, None] * self.A[sel] - tt[:, None] * cs.d, axis=1)
                inside = (u >= self.lo[sel] - self.margin) & (u <= self.hi[sel] + self.margin)
                idx = np.flatnonzero(sel)
                dist[idx[inside]] = gap[inside]
                t[idx[inside]] = tt[inside]
        return dist, t


def _pivot(F: Features, cl: list[Group], jid: int, ext: Any) -> Joint:
    """One pivot from its coaxial hole groups. The point, as the hardpoint loader's inboard-pivot rule, is the
    mid-plane of the joint: a bush's (a hollow part of one run), else the bore of the member that sits between the
    others' lugs (a welded wishbone's insert), else the mid-plane of the joint's whole axial extent (the outer ends
    of the two outermost lugs). Never a single lug. When the member's bore and the extent's mid-plane disagree the
    pivot is medium confidence, the other an alternative."""
    s = F.scale
    ref = cl[0]
    span = {id(g): ext(g, ref) for g in cl}
    lo = min(v[0] for v in span.values())
    hi = max(v[1] for v in span.values())
    mid_t = 0.5 * (lo + hi)
    g_lo = min(cl, key=lambda g: span[id(g)][0])
    g_hi = max(cl, key=lambda g: span[id(g)][1])
    f_lo = min(g_lo.faces, key=lambda c: ext(c, ref)[0])
    f_hi = max(g_hi.faces, key=lambda c: ext(c, ref)[1])

    def end_of(c: Cyl, want_lo: bool) -> str:
        # the face's own 'start' is at its canonical t0 unless flipped; canonical d of c against ref's
        lo_is_start = not c.flip
        if float(c.d @ ref.d) < 0:
            lo_is_start = not lo_is_start
        return "start" if lo_is_start == want_lo else "end"

    span_pair = Pair(f_lo, f_hi, end_of(f_lo, True), end_of(f_hi, False))
    span_pt = ref.oc + mid_t * ref.d
    sleeves = sorted([g for g in cl if F.sleeve[g.inst]], key=lambda g: abs(0.5 * sum(span[id(g)]) - mid_t))
    others_of = {g.inst for g in cl}
    inner = []
    for g in cl:
        a, b = span[id(g)]
        left = any(span[id(h)][1] <= a + 0.5 / s for h in cl if h.inst != g.inst)
        right = any(span[id(h)][0] >= b - 0.5 / s for h in cl if h.inst != g.inst)
        if left and right:
            inner.append(g)
    conf, what, note = "high", "", ""
    alts: list[tuple[str, Any]] = []
    pair = None
    # a clevis with nothing in it (a member left out of the CAD) or a pair of spacers around an eye: the joint is
    # in the gap between the lugs (on the bolt's axis when there is a bolt)
    gap = None
    if len({g.inst for g in cl}) >= 2:
        near = ref.oc + mid_t * ref.d
        gs = _coaxial_groups(F, ref.oc, ref.d, near, 0.5 * (hi - lo) + 2.0 / s, 0.6 / s)
        gs = [g for g in gs if g.length * s <= 40.0 and 1.5 <= g.r_min * s <= 15.0]
        gap = _gap(F, gs, ref.oc, ref.d, None, set()) if len({g.inst for g in gs}) >= 2 else None
        if gap is not None and not (lo - 0.5 / s <= gap[0] and gap[1] <= hi + 0.5 / s):
            gap = None
    if gap is not None:
        g_lo_, g_hi_, ea, eb = gap
        bolt = max(_coaxial_groups(F, ref.oc, ref.d, ref.oc + 0.5 * (g_lo_ + g_hi_) * ref.d, 0.0, 0.6 / s,
                                   holes=False), key=lambda g: g.length, default=None)
        if bolt is not None and not 1.9 <= bolt.r_min * s <= 6.5:
            bolt = None
        pr = Pair(ea[0], eb[0], ea[1], eb[1])
        feat = Foot(bolt.face, pr) if bolt is not None else pr
        point = _feature_point(feat)
        j = Joint(jid, "pivot", point, min(h.r_min for h in cl), ea[0].inst, [ea[0].face, eb[0].face], set(),
                  axis=ref.d, group=cl[0], what="gap between the lugs of a clevis" + (", on its bolt's axis" if bolt
                                                                                      is not None else ""))
        j.feature = feat
        j.span = (ref.oc + lo * ref.d, ref.oc + hi * ref.d)
        j.alts = [("bush" if F.sleeve[h.inst] else "bore", h) for h in cl]
        j.note = f"a {(g_hi_ - g_lo_) * s:.1f} mm gap between the lugs"
        return j
    if sleeves:
        g = sleeves[0]
        what = "bush"
        point = g.mid
    elif len({g.inst for g in inner}) == 1:
        g = max(inner, key=lambda g: g.length)
        what = "bore of the member between the lugs"
        point = g.mid
        if abs(float((point - span_pt) @ ref.d)) * s > 0.5:
            conf = "medium"
            note = (f"the member's bore and the joint's axial extent give mid-planes "
                    f"{abs(float((point - span_pt) @ ref.d)) * s:.1f} mm apart")
            alts.append(("mid-plane of the joint's axial extent (outermost lugs)", span_pair))
    elif len(cl) == 1:
        g = cl[0]
        what = "bore"
        point = g.mid
        if len(others_of) == 1 and g.length * s < 10.0:
            conf = "medium"
            note = "a single short bore: no bush or second lug on its axis"
    else:
        g = g_lo
        what = "mid-plane of the joint's axial extent (outermost lugs)"
        point = span_pt
        pair = span_pair
        if inner:
            conf = "medium"
            note = "more than one member between the lugs"
    j = Joint(jid, "pivot", point, g.r_min if pair is None else min(h.r_min for h in cl), g.inst,
              [g.face.face] if pair is None else [f_lo.face, f_hi.face], set(), axis=ref.d, group=g, what=what)
    j.pair = pair
    j.span = (ref.oc + lo * ref.d, ref.oc + hi * ref.d)
    j.conf = conf
    j.note = note
    j.alts = alts + [("bush" if F.sleeve[h.inst] else "bore", h) for h in cl if h is not g]
    return j


def _links(F: Features, J: list[Joint],
           notes: list[str] | None = None) -> dict[tuple[int, int], list[tuple[int, float]]]:
    """Tube evidence: {(i, j): [(part, covered fraction)]} for joints i < j whose segment has a cylinder of one part
    on it (axis through both, a pivot by its axis; extent inside the segment covering at least a quarter of it).
    A cylinder that misses both joints by more than the tolerance but less than ``NEAR_MISS_MM`` is counted in
    ``notes`` (never used as evidence)."""
    s = F.scale
    tol = TOL_LINE_MM / s
    if len(J) < 2:
        return {}
    jl = _JointLines(J, s)
    out: dict[tuple[int, int], list[tuple[int, float]]] = {}
    near = 0
    for cs in F.coax:
        dist, t = jl.on(cs)
        on = np.flatnonzero(dist < tol)
        if notes is not None:
            nm = np.flatnonzero((dist >= tol) & (dist < NEAR_MISS_MM / s))
            if len(nm) + len(on) >= 2 and len(nm):
                near += 1
        if len(on) < 2:
            continue
        for a in range(len(on)):
            for b in range(a + 1, len(on)):
                i, k = int(on[a]), int(on[b])
                ta, tb = sorted((t[i], t[k]))
                L = tb - ta
                if L * s < 30.0:
                    continue
                lo, hi = max(cs.t0, ta), min(cs.t1, tb)
                cover = max(0.0, hi - lo) / L
                if cover >= 0.25 and cs.t0 >= ta - 0.15 * L and cs.t1 <= tb + 0.15 * L:
                    out.setdefault((min(i, k), max(i, k)), []).append((cs.inst, round(cover, 3)))
    if notes is not None and near:
        notes.append(f"{near} cylinder(s) pass within {NEAR_MISS_MM:g} mm of joint centres but not within "
                     f"{TOL_LINE_MM:g} mm: not used as link evidence (assembly mates not exact?)")
    return out


# ================================================================================================= members

@dataclass
class Roles:
    """What one wheel's linkage is, from geometry alone (no frame yet): joints by role, with evidence."""

    wheel: Wheel
    upright_parts: set[int]
    upright_joints: list[int]
    arms: list[dict[str, Any]]                     # {bj, pivots (i, j), parts, evidence, score}
    steer: dict[str, Any] | None                   # {outer, inner, parts, rack: bool, evidence}
    rod: dict[str, Any] | None                     # {outer, inner, attach: 'arm0'|'arm1'|'upright', evidence}
    rocker: dict[str, Any] | None                  # {pivot, eyes, part, evidence}
    damper: dict[str, Any] | None                  # {moving, chassis, on: 'rocker'|'arm0'|'arm1'|'upright', ...}
    arb: dict[str, Any] | None = None
    notes: list[str] = field(default_factory=list)
    upright_by_bore: bool = True                   # the upright is the part with the hub bearing bore (not a guess)


def _evidence_parts(links: Mapping, i: int, j: int) -> list[int]:
    return [p for p, _ in links.get((min(i, j), max(i, j)), [])]


def _member_links(J: list[Joint], tree: "_Tree") -> dict[tuple[int, int], tuple[tuple[str, ...], set[int]]]:
    """Joints of one member (one sub-assembly of the STEP file: a wishbone with its three spherical bearings, a
    pushrod or toe link with its two rod ends): {(i, k): (sub-assembly, its parts)} for ball joints i < k whose balls
    share a sub-assembly that holds two to four ball joints and no more. Overlapping alternative designs of one
    member are separate sub-assemblies, so each pairs only its own balls."""
    holders: dict[tuple[str, ...], set[int]] = {}
    for j in J:
        if j.kind != "sphere":
            continue
        for p in j.parts:
            path = tree.parent(p)
            for k in range(2, len(path) + 1):
                node = path[:k]
                if tree.count.get(node, 0) <= 0.5 * tree.n:
                    holders.setdefault(node, set()).add(j.id)
    out: dict[Any, Any] = {"holders": holders}
    for node in sorted(holders, key=len, reverse=True):        # the deepest sub-assembly first
        js = sorted(holders[node])
        if not 2 <= len(js) <= 4:
            continue
        parts = {i for i in range(tree.n) if tree.under(i, node)}
        for a in range(len(js)):
            for b in range(a + 1, len(js)):
                out.setdefault((js[a], js[b]), []).append((node, parts))   # every sub-assembly holding both
    return out


#: tokens of a sub-assembly or part name that mark an old design or a concept sketch (design clutter)
OLD_NAME = r"(^|[^a-z])(old|alt|backup|obsolete|unused|superseded)([^a-z]|$)|concept"


def _variant_key(tree: "_Tree", node: tuple[str, ...] | None, ref: Sequence[str]) -> tuple[int, int]:
    """How current a variant of a member is (smaller is preferred): marked old or concept last; then the
    longest common prefix of its name with the names of the corner's other members (the current part-number
    family)."""
    nm = tree.name(node).lower()
    old = 1 if re.search(OLD_NAME, nm) else 0
    pre = max((len(os.path.commonprefix([nm, r.lower()])) for r in ref if r), default=0)
    return old, -pre


def _member_roles(F: Features, asm: Any, J: list[Joint], links: Mapping, w: Wheel, mine: list[int],
                  car_centre: np.ndarray, tree: "_Tree | None" = None,
                  mlinks: Mapping[tuple[int, int], Any] | None = None) -> Roles:
    s = F.scale
    mlinks = dict(mlinks or {})
    holders = mlinks.pop("holders", {})
    notes: list[str] = []
    P = {j.id: j.point for j in J}
    sph = [k for k in mine if J[k].kind == "sphere"]
    out_dir = w.d if float((w.centre - car_centre) @ w.d) >= 0 else -w.d

    def inboard(k: int) -> float:      # distance inboard of the wheel centre along the spin axis
        return float((w.centre - P[k]) @ out_dir)

    # ---- upright: the part with a hub bearing bore on this wheel's axis that hosts two or more ball joints
    tol = TOL_LINE_MM / s
    best_up: tuple[int, int] | None = None
    for cs in F.coax:
        if not _same_line(w.oc, w.d, cs.oc, cs.d, 5 * tol):
            continue
        if not any(g.hole and 10.0 <= g.r_min * s <= 90.0 for g in cs.groups):
            continue
        n = sum(1 for k in sph if cs.inst in J[k].hosts)
        if n >= 2 and (best_up is None or n > best_up[1]):
            best_up = (cs.inst, n)
    up_parts: set[int] = set()
    up_member: tuple[str, ...] | None = None
    if w.housing is not None and tree is not None:
        # the upright's sub-assembly (its lugs, bolts and spacers are parts of their own) when it is not the wheel's
        node = tree.parent(w.housing.inst)
        if len(node) >= 2 and tree.count.get(node, 0) <= 0.5 * tree.n and not any(tree.under(i, node) for i in
                                                                                      w.round):
            mem = {i for i in range(tree.n) if tree.under(i, node)}
            uj2 = [k for k in sph if J[k].hosts & mem]
            if len(uj2) >= 2 and (best_up is None or len(uj2) > best_up[1]):
                up_member = node
                best_up = (w.housing.inst, len(uj2))
                up_parts = mem
    if best_up is not None:
        if not up_parts:
            up_parts = {best_up[0]}
        uj = [k for k in sph if J[k].hosts & up_parts]
        notes.append(f"upright: part {_nm(asm, best_up[0])} carries the hub bearing bore and {len(uj)} ball joints"
                     + (f" (with the lugs and bolts of its sub-assembly '{tree.name(up_member)}')" if up_member else
                        ""))
    else:
        rim = (w.rim_radius or 160.0 * 1.0) / s
        uj = [k for k in sph if _radial(P[k], w) < 0.8 * rim and -40.0 / s <= inboard(k) <= 260.0 / s]
        notes.append("upright: no part carries both the hub bearing bore and ball joints; the joints inside the wheel "
                     "are taken as the upright's (check)")
    # ---- arms: two inboard joints linked to one upright joint
    adj: dict[int, set[int]] = {}
    for (i, k), ev in links.items():
        adj.setdefault(i, set()).add(k)
        adj.setdefault(k, set()).add(i)
    host_pairs: dict[int, set[int]] = {}        # joints sharing a host part (not the upright)
    for k in mine:
        for h in J[k].carriers() - up_parts:
            host_pairs.setdefault(h, set()).add(k)
    for h, ks in host_pairs.items():
        if len(ks) >= 2:
            for a in ks:
                for b in ks:
                    if a != b:
                        adj.setdefault(a, set()).add(b)
    mine_set = set(mine)
    for (a, b) in mlinks:
        if a in mine_set and b in mine_set:
            adj.setdefault(a, set()).add(b)
            adj.setdefault(b, set()).add(a)

    def mlink(a: int, b: int) -> Any:
        """The deepest sub-assembly holding both joints (with its parts), or None."""
        m = mlinks.get((min(a, b), max(a, b)))
        return m[0] if m else None

    def mlink_all(a: int, b: int) -> list[Any]:
        return list(mlinks.get((min(a, b), max(a, b))) or [])
    arms: list[dict[str, Any]] = []
    for b in uj:
        nb = [k for k in adj.get(b, ()) if k in mine and k not in uj and inboard(k) - inboard(b) > 50.0 / s]
        for x in range(len(nb)):
            for y in range(x + 1, len(nb)):
                i, k = nb[x], nb[y]
                if np.linalg.norm(P[i] - P[k]) * s < 60.0:
                    continue
                vi, vk = P[i] - P[b], P[k] - P[b]
                ang = math.degrees(math.acos(max(-1.0, min(1.0, float(vi @ vk) / np.linalg.norm(vi) /
                                                           np.linalg.norm(vk)))))
                if not 10.0 <= ang <= 150.0:
                    continue
                score = len(_evidence_parts(links, i, b)) + len(_evidence_parts(links, k, b))
                ev = []
                if J[i].kind == "pivot" and J[k].kind == "pivot":
                    ax = _unit(P[i] - P[k])
                    if abs(float(ax @ J[i].axis)) > 0.996 and abs(float(ax @ J[k].axis)) > 0.996:
                        score += 3
                        ev.append("its two inboard bushes share one pivot axis")
                if J[i].kind == "sphere" and J[k].kind == "sphere":
                    score += 1
                parts = set(_evidence_parts(links, i, b) + _evidence_parts(links, k, b))
                member = None
                if tree is not None and mlink(i, b) is not None and mlink(k, b) is not None:
                    node = tree.lca(J[b].parts | J[i].parts | J[k].parts)
                    if node is not None and len(holders.get(node, ())) <= 4:
                        score += 4
                        member = node
                        parts |= {x for x in range(tree.n) if tree.under(x, node)}
                        ev.append(f"its three ball joints are one sub-assembly ('{tree.name(member)}')")
                if score >= 2:
                    arms.append({"bj": b, "pivots": (i, k), "score": score, "evidence": ev, "member": member,
                                 "parts": sorted(parts)})
    arms.sort(key=lambda a: -a["score"])
    chosen: list[dict[str, Any]] = []
    for a in arms:
        used = {c["bj"] for c in chosen} | {p for c in chosen for p in c["pivots"]}
        if a["bj"] in used or set(a["pivots"]) & used:
            continue
        chosen.append(a)
        if len(chosen) == 2:
            break
    if len(chosen) < 2:
        notes.append(f"wishbones: {len(chosen)} found (each needs two inboard pivots linked to one upright ball "
                     "joint by tubes or one part)")
    arm_joints = {c["bj"] for c in chosen} | {p for c in chosen for p in c["pivots"]}
    # ---- rocker: a part with a pivot bore (no ball on its axis) hosting two or more eyes; an eye is a ball joint or
    # a bore with something in it (a bolt, a spacer), never a bare hole (a rocker drilled for other motion ratios)
    rocker = None
    piv = [k for k in mine if J[k].kind == "pivot" and k not in arm_joints]
    wheel_parts = set(w.parts) | up_parts
    best = None
    for k in piv:
        for part in J[k].carriers():
            if part in wheel_parts:
                continue
            eyes = [e for e in mine if e != k and e not in arm_joints and e not in uj and part in J[e].carriers()
                    and _line_dist(J[e].point[None, :], J[k].group.oc, J[k].group.d)[0][0] > TOL_LINE_MM / s
                    and (J[e].kind == "sphere" or len(J[e].carriers()) >= 2)]
            if len(eyes) < 2:
                continue
            linked = sum(1 for e in eyes if J[e].kind == "sphere" or adj.get(e))
            # a rocker drives a rod: one of its eyes is linked to a joint on a wishbone or the upright
            rods_ = [(e, o) for e in eyes for o in adj.get(e, ())
                     if o in mine_set and o not in eyes and o != k and (_evidence_parts(links, e, o) or
                                                                       mlink(e, o) is not None) and
                     _attach(P, o, chosen, uj, J, up_parts, s)[0] is not None]
            rod_eye = bool(rods_)
            # the rod acts across the rocker's lever arm (pivot to rod eye), never along it: the pivot is the joint
            # whose lever arm to the rod eye is the most nearly at right angles to the rod
            lever = min((abs(float(_unit(P[e] - P[k]) @ _unit(P[o] - P[e]))) for e, o in rods_), default=1.0)
            # the pivot: the bore the most other parts (bolt, brackets, bearings) sit on, then the longest bore of
            # the part; an eye bore whose ball is missing hosts nothing else
            own = [g.length for g in [J[k].group] + [h for _, h in J[k].alts]
                   if isinstance(g, Group) and g.inst == part]
            # the pivot itself carries something (a bolt, bearings): a bare hole of the part is never the pivot;
            # two equal bearings on it are the strongest sign
            sl = [g for g in [J[k].group] + [h for _, h in J[k].alts] if isinstance(g, Group) and F.sleeve[g.inst]]
            brg = len({(round(g.r_min * s, 2), round(g.length * s, 2)) for g in sl}) < len(sl)
            score = (rod_eye, len(J[k].carriers()) >= 2, lever < 0.7, brg, min(linked, 3), len(eyes),
                     len(J[k].carriers() - {part}), -round(lever, 2), max(own, default=0.0))
            if best is None or score > best[3]:
                best = (k, part, eyes, score)
    if best is not None:
        k, part, eyes, _ = best
        cl = [J[k].group] + [h for _, h in J[k].alts if isinstance(h, Group)]
        own = [g for g in cl if g.inst == part]
        rocker = {"pivot": k, "part": part, "eyes": eyes, "group": max(own, key=lambda g: g.length) if own else
                  J[k].group, "bearings": None, "member": tree.parent(part) if tree is not None else None,
                  "evidence": [f"part {_nm(asm, part)} has a pivot bore and {len(eyes)} eyes"]}
        # two equal bearings (sleeves) on the pivot: the rocker's axis points are their mid-planes
        by: dict[tuple[float, float], list[Group]] = {}
        for g in cl:
            if F.sleeve[g.inst] and g.length * s >= 3.0:
                by.setdefault((round(g.r_min * s, 2), round(g.length * s, 2)), []).append(g)
        pairs = []
        for key, gs in by.items():
            pos = sorted({round(float((g.mid - J[k].group.oc) @ J[k].group.d) * s, 2): g for g in gs}.items())
            if len(pos) >= 2:
                pairs.append((key[1], pos[0][1], pos[-1][1]))
        if pairs:
            _, g1, g2 = max(pairs, key=lambda x: x[0])
            rocker["bearings"] = (g1, g2)
            rocker["evidence"].append(f"its pivot runs in two bearings (bore radius {g1.r_min * s:.2f} mm, "
                                      f"{g1.length * s:.1f} mm long, on parts {_nm(asm, g1.inst)} and "
                                      f"{_nm(asm, g2.inst)})")
    # ---- links out of the upright, the rocker and the arms
    used = set(arm_joints) | ({rocker["pivot"]} if rocker else set())

    def link_parts(i: int, k: int) -> list[int]:
        out = _evidence_parts(links, i, k)
        m = mlink(i, k)
        return out if out or m is None else sorted(m[1])[:1]

    rod = damper = steer = arb = None
    eyes = list(rocker["eyes"]) if rocker else []
    # push/pullrod: a rocker eye linked to a joint on an arm or the upright; overlapping alternative designs of the
    # rod (each its own sub-assembly) are ranked by how current their names are, never averaged
    ref = ([tree.name(a.get("member")) for a in chosen] + ([tree.name(rocker["member"])] if rocker else [])
           if tree is not None else [])
    rods = []
    for e in eyes:
        for o in adj.get(e, ()):
            if o not in mine or o in eyes or (rocker and o == rocker["pivot"]) or not link_parts(e, o):
                continue
            att, d_att = _attach(P, o, chosen, uj, J, up_parts, s)
            if att is None:
                continue
            ms = mlink_all(e, o) or [None]
            for m in ms:             # every design (sub-assembly) holding this pair of rod ends
                vk = _variant_key(tree, m[0], ref) if (tree is not None and m is not None) else (0, 0)
                rods.append((vk, d_att, e, o, att, m[0] if m is not None else None))
    if rods:
        rods.sort(key=lambda r: (r[0], r[1]))
        _, _, e, o, att, mem = rods[0]
        variants = [(r[2], r[3], r[5]) for r in rods[1:] if r[5] != mem or (r[2], r[3]) != (e, o)]
        # the designs' rod ends where the proposals would put them (the clevis point when the ball sits in one)
        def eff(k: int) -> np.ndarray:
            return J[k].clevis["point"] if J[k].clevis is not None else J[k].point
        spread = max([float(np.linalg.norm(eff(v[1]) - eff(o))) * s for v in variants] +
                     [float(np.linalg.norm(eff(v[0]) - eff(e))) * s for v in variants] + [0.0])
        rod = {"inner": e, "outer": o, "attach": att, "parts": link_parts(e, o), "member": mem,
               "variants": variants, "spread": spread}
        if variants and tree is not None:
            names = sorted({tree.name(v[2]) for v in variants if v[2]} - {tree.name(mem)})
            names = [n for n in names if n]
            if names:
                notes.append(f"{len(names) + 1} overlapping designs of the rod at this corner "
                             f"({', '.join([tree.name(mem)] + names)}): '{tree.name(mem)}' is used (chosen by name: "
                             "one marked old or concept last, then the name nearest the corner's other members); "
                             + (f"their rod ends differ by up to {spread:.2f} mm, so PO and PI are at most medium: "
                                "check which design is current" if spread > 0.1 else
                                "their rod ends agree") + "; the others are listed as alternatives")
        used |= {e, o}
    # coil-over: another rocker eye linked to a joint that is on no moving member
    for e in eyes:
        if rod and e == rod["inner"]:
            continue
        for o in adj.get(e, ()):
            if o in mine and o not in used and o not in eyes and o not in uj and link_parts(e, o):
                if damper is None or len(link_parts(e, o)) > len(damper["parts"]):
                    damper = {"moving": e, "chassis": o, "on": "rocker", "parts": link_parts(e, o)}
    if damper is None and rocker is not None and tree is not None:
        # no coil-over in the CAD (a concept sketch, or left out): the chassis eye is a mount of its own (a small
        # sub-assembly holding one eye) with its axis parallel to the rocker's free eye, a damper's length away
        moving = [e for e in eyes if not (rod and e == rod["inner"])]
        busy = set(arm_joints) | set(uj) | used
        for e in moving:
            cands = []
            for o in mine:
                jo = J[o]
                if o in busy or o in eyes or jo.kind != "pivot" or len(jo.carriers()) < 2 or jo.axis is None:
                    continue
                if jo.carriers() & (wheel_parts | {rocker["part"]}) or any(
                        tree.under(i, rocker["member"]) for i in jo.carriers()):
                    continue
                if J[e].axis is not None and abs(float(jo.axis @ J[e].axis)) < 0.996:
                    continue
                L = float(np.linalg.norm(P[o] - P[e])) * s
                if not 100.0 <= L <= 400.0:
                    continue
                node = tree.parent(jo.inst)
                if len(node) < 2 or tree.count.get(node, 0) > 15:
                    continue
                if sum(1 for x in mine if J[x].kind == "pivot" and len(J[x].carriers()) >= 2 and
                       tree.under(J[x].inst, node)) != 1:
                    continue
                cands.append((L, o, node))
            if cands:
                cands.sort()
                L, o, node = cands[0]
                damper = {"moving": e, "chassis": o, "on": "rocker", "parts": [], "fallback": len(cands),
                          "evidence": f"no coil-over in the CAD links the rocker to the chassis: the chassis eye is "
                                      f"the mount '{tree.name(node)}' (one eye, its axis parallel to the rocker's free "
                                      "eye, "
                                      f"{L:.1f} mm away)" + ("" if len(cands) == 1 else
                                                             f"; {len(cands)} such mounts: check")}
                break
    if damper is not None:
        used |= {damper["moving"]} | ({damper["chassis"]} if damper["chassis"] is not None else set())
        left = [e for e in eyes if e not in used]
        if left:
            arb = {"rocker_end": left[0], "note": "a third rocker eye (anti-roll bar drop link?)"}
    # direct-acting coil-over: no rocker, a link from an arm or the upright to a chassis joint
    if rocker is None:
        for i in mine:
            if i in used:
                continue
            for o in adj.get(i, ()):
                if o in mine and o not in used and o not in uj and link_parts(i, o):
                    att, _ = _attach(P, i, chosen, uj, J, up_parts, s)
                    if att is not None and damper is None and _attach(P, o, chosen, uj, J, up_parts, s)[0] is None:
                        damper = {"moving": i, "chassis": o, "on": att, "parts": link_parts(i, o)}
        if damper is not None:
            used |= {damper["moving"], damper["chassis"]}
    # tie rod / toe link: an upright joint (not a ball joint of an arm) linked to an inboard joint: a two-force link
    # (a ball or rod end at both ends) whose inner end is not on a wishbone's pivot axis
    arm_axes = [(P[a["pivots"][0]], _unit(P[a["pivots"][1]] - P[a["pivots"][0]])) for a in chosen]
    rejected = []
    for t in uj:
        if t in used:
            continue
        for o in adj.get(t, ()):
            if o in mine and o not in used and o not in uj and link_parts(t, o) and inboard(o) - inboard(t) > 50 / s:
                if any(_line_dist(P[o][None, :], a0, ad)[0][0] < tol for a0, ad in arm_axes):
                    rejected.append(o)
                    continue
                cand = {"outer": t, "inner": o, "parts": link_parts(t, o), "rack": False,
                        "two_ball": J[t].kind == "sphere" and J[o].kind == "sphere"}
                if steer is None or (cand["two_ball"], len(cand["parts"])) > (steer["two_ball"], len(steer["parts"])):
                    steer = cand
    if rejected and steer is None:
        notes.append("tie rod: the upright's remaining joint is linked only to a wishbone pivot axis; not a tie rod")
    if steer is None:
        free = [t for t in uj if t not in used]
        if free:
            notes.append("tie rod: no link from the upright's remaining joint to an inboard joint")
    else:
        used |= {steer["outer"], steer["inner"]}
    r = Roles(w, up_parts, uj, chosen, steer, rod, rocker, damper, arb, notes)
    r.upright_by_bore = best_up is not None
    return r


def _radial(p: np.ndarray, w: Wheel) -> float:
    v = p - w.oc
    return float(np.linalg.norm(v - (v @ w.d) * w.d))


def _unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v)


def _seg_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    t = max(0.0, min(1.0, float((p - a) @ ab) / float(ab @ ab)))
    return float(np.linalg.norm(p - (a + t * ab)))


def _tri_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    n = np.cross(b - a, c - a)
    nn = np.linalg.norm(n)
    if nn > 0:
        n = n / nn
        q = p - float((p - a) @ n) * n
        # inside test by barycentric signs
        def same(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> bool:
            return float(np.cross(y - x, q - x) @ n) >= 0 and float(np.cross(z - y, q - y) @ n) >= 0 and \
                float(np.cross(x - z, q - z) @ n) >= 0
        if same(a, b, c) or same(a, c, b):
            return abs(float((p - a) @ n))
    return min(_seg_dist(p, a, b), _seg_dist(p, b, c), _seg_dist(p, c, a))


def _attach(P: Mapping[int, np.ndarray], o: int, arms: list[dict[str, Any]], uj: list[int], J: list[Joint],
            up_parts: set[int], s: float = 1.0) -> tuple[str | None, float]:
    """Which body carries joint o: 'upright' when the upright hosts it, else the arm whose triangle is nearest
    (an arm's own part hosting it decides first)."""
    if o in uj or J[o].carriers() & up_parts:
        return "upright", 0.0
    best: tuple[float, str] | None = None
    for k, a in enumerate(arms):
        if J[o].carriers() & set(a.get("parts", [])):
            return f"arm{k}", 0.0
        i, j = a["pivots"]
        d = _tri_dist(P[o], P[a["bj"]], P[i], P[j])
        if best is None or d < best[0]:
            best = (d, f"arm{k}")
    if best is not None and best[0] < 80.0 / s:
        return best[1], best[0]
    if uj:
        d = min(_seg_dist(P[o], P[x], P[y]) for x in uj for y in uj if x != y) if len(uj) > 1 else 1e9
        if d < 60.0 / s:
            return "upright", d
    return None, math.inf


# ================================================================================================= frame

@dataclass
class FrameProposal:
    """The proposed CAD-to-vehicle frame (CAD components, unit vectors): forward, left, up; axis codes when within
    ``SNAP_DEG`` of the CAD axes (the angle is kept in ``angle_to_codes_deg`` and shown); which wheels form the front
    axle; confidence and the evidence for each choice."""

    forward: np.ndarray
    left: np.ndarray
    up: np.ndarray
    forward_code: str | None
    up_code: str | None
    angle_to_codes_deg: float
    front: list[int]                               # wheel ids of the front axle
    rear: list[int]
    confidence: str
    evidence: list[str]

    @property
    def R(self) -> np.ndarray:
        return np.vstack([self.forward, self.left, self.up])

    def to_dict(self) -> dict[str, Any]:
        return {"forward": [float(c) for c in self.forward], "left": [float(c) for c in self.left],
                "up": [float(c) for c in self.up], "forward_code": self.forward_code, "up_code": self.up_code,
                "angle_to_codes_deg": self.angle_to_codes_deg, "front": list(self.front), "rear": list(self.rear),
                "confidence": self.confidence, "evidence": list(self.evidence)}


_CODES = {"+X": np.array([1.0, 0, 0]), "-X": np.array([-1.0, 0, 0]), "+Y": np.array([0, 1.0, 0]),
          "-Y": np.array([0, -1.0, 0]), "+Z": np.array([0, 0, 1.0]), "-Z": np.array([0, 0, -1.0])}


def nearest_code(v: np.ndarray) -> tuple[str, float]:
    best = max(_CODES, key=lambda k: float(_CODES[k] @ v))
    return best, math.degrees(math.acos(max(-1.0, min(1.0, float(_CODES[best] @ v)))))


def frame_from_vectors(forward: np.ndarray, up: np.ndarray, front: list[int], rear: list[int], confidence: str,
                       evidence: list[str]) -> FrameProposal:
    up = _unit(np.asarray(up, float))
    f = np.asarray(forward, float)
    f = _unit(f - (f @ up) * up)
    left = np.cross(up, f)
    fc, fa = nearest_code(f)
    uc, ua = nearest_code(up)
    ang = max(fa, ua)
    ok = ang <= SNAP_DEG and fc[1] != uc[1]
    return FrameProposal(f, left, up, fc if ok else None, uc if ok else None, ang, front, rear, confidence, evidence)


def _frame(F: Features, asm: Any, wheels: list[Wheel], roles: dict[int, Roles], J: list[Joint],
           axles: Sequence[tuple[int, int]] | None) -> FrameProposal | None:
    if len(wheels) < 4 or not axles:
        return None
    C = {w.id: w.centre for w in wheels}
    ids = [w.id for w in wheels]
    A, B = tuple(axles[0]), tuple(axles[1])
    lat = _unit((C[A[0]] - C[A[1]]) + (C[B[0]] - C[B[1]]) * (1 if float((C[A[0]] - C[A[1]]) @ (C[B[0]] - C[B[1]]))
                                                              > 0 else -1))
    fwd0 = 0.5 * (C[A[0]] + C[A[1]]) - 0.5 * (C[B[0]] + C[B[1]])
    fwd0 = _unit(fwd0 - (fwd0 @ lat) * lat)
    up0 = np.cross(fwd0, lat)
    ev: list[str] = []
    # ---- up: the non-wheel parts reach farther above the wheel centres than below; CAD models are mostly built
    # with a positive axis up
    wheel_parts = set().union(*(w.parts for w in wheels)) | set().union(*(r.upright_parts for r in roles.values()))
    h = float(np.mean([float(C[i] @ up0) for i in ids]))
    lo = F.part_lo @ up0
    hi = F.part_hi @ up0
    mask = np.array([i not in wheel_parts for i in range(len(lo))])
    above = float(np.max(hi[mask]) - h) if mask.any() else 0.0
    below = float(h - np.min(lo[mask])) if mask.any() else 0.0
    s_ext = (above - below) / max(above + below, 1e-9)
    code, ang = nearest_code(up0)
    code_m, ang_m = nearest_code(-up0)
    s_cad = 0.0
    if min(ang, ang_m) <= 0.5:
        s_cad = 1.0 if (code if ang <= 0.5 else code_m).startswith("+") == (ang <= 0.5) else -1.0
    vote = 2.0 * s_ext + 0.6 * s_cad
    up = up0 if vote >= 0 else -up0
    ev.append(f"up: the parts other than the wheels reach {max(above, below) * F.scale:.0f} mm "
              f"{'above' if (above >= below) == (vote >= 0) else 'below'} the wheel centres and "
              f"{min(above, below) * F.scale:.0f} mm on the other side"
              + (f"; the CAD axis {nearest_code(up)[0]} points up" if s_cad else ""))
    up_conf = "high" if abs(s_ext) > 0.15 and (s_cad == 0 or (s_cad > 0) == (vote >= 0) == (s_ext > 0)) else "medium"
    # ---- front: the axle whose tie rods end on a steering rack
    rack_axle = None
    for axle in (A, B):
        rs = [roles.get(i) for i in axle]
        tri = [r.steer["inner"] for r in rs if r is not None and r.steer is not None]
        if len(tri) == 2 and _rack_between(F, J[tri[0]].point, J[tri[1]].point):
            rack_axle = axle
            for r in rs:
                r.steer["rack"] = True
    toe_axle = [ax for ax in (A, B) if any(roles.get(i) is not None and roles[i].steer is not None for i in ax)]
    # a pair of inner tie-rod balls that are mirror images on one lateral line: the two ends of a rack (the rack
    # itself not in the CAD)
    pair_axle = []
    for axle in (A, B):
        rs = [roles.get(i) for i in axle]
        if not all(r is not None and r.steer is not None and r.steer.get("two_ball") for r in rs):
            continue
        p, q = J[rs[0].steer["inner"]].point, J[rs[1].steer["inner"]].point
        m = 0.5 * (C[axle[0]] + C[axle[1]])
        mp = p - 2.0 * float((p - m) @ lat) * lat
        if float(np.linalg.norm(mp - q)) * F.scale < MIRROR_TOL_MM and abs(float(_unit(p - q) @ lat)) > \
                math.cos(math.radians(2.0)):
            pair_axle.append(axle)
    # one side's tie rod only: its inner end on a lateral cylinder (the rack bar or housing)
    rack_one = []
    for axle in (A, B):
        tri = [roles[i].steer["inner"] for i in axle if roles.get(i) is not None and roles[i].steer is not None]
        if len(tri) == 1 and _on_lateral_bar(F, J[tri[0]].point, lat):
            rack_one.append(axle)
    if rack_axle is not None:
        front, rear = list(rack_axle), list(B if rack_axle == A else A)
        ev.append("front: the axle whose tie rods meet a steering rack (a cylinder on the line through both inner "
                  "tie-rod joints)")
        f_conf = "high"
    elif len(toe_axle) == 1 and pair_axle == toe_axle:
        # the only axle with links has a mirrored pair of inner balls: a rack's two ends (the front, rack left out)
        # or two toe links (the rear, the front's steering left out) look the same: a guess
        rear = list(toe_axle[0])
        front = list(B if toe_axle[0] == A else A)
        ev.append("front: only one axle has links from its uprights to inboard joints, a mirrored pair: either a "
                  "rack's two ends (that axle the front, its rack left out of the CAD) or two toe links (that axle "
                  "the rear, the front's steering left out); taken as toe links: a guess, check")
        f_conf = "low"
    elif len(rack_one) == 1:
        front, rear = list(rack_one[0]), list(B if rack_one[0] == A else A)
        ev.append("front: the axle with a tie rod whose inner end is on a lateral bar or housing (the rack; the other "
                  "side's tie rod is not in the CAD): check")
        f_conf = "medium"
    elif len(toe_axle) == 1:
        # one axle has toe links to the chassis (fixed toe: the rear), the other none: its tie rods and rack are
        # left out of the CAD. Never more than medium: a rear axle whose toe links are left out looks the same
        rear = list(toe_axle[0])
        front = list(B if toe_axle[0] == A else A)
        ev.append("front: the other axle has toe links from its uprights to the chassis (taken as the rear); this "
                  "one has no tie rod or rack in the CAD: check")
        f_conf = "medium"
    else:
        front, rear = list(A), list(B)
        ev.append("front: no steering rack found between either axle's tie rods; the front axle is a guess")
        f_conf = "low"
    fwd = 0.5 * (C[front[0]] + C[front[1]]) - 0.5 * (C[rear[0]] + C[rear[1]])
    conf = min((up_conf, f_conf), key=lambda c: -CONF_ORDER[c])
    return frame_from_vectors(fwd, up, front, rear, conf, ev)


def _toe_in_deg(d: np.ndarray, outward: np.ndarray, fwd: np.ndarray, up: np.ndarray) -> float:
    """The toe of a wheel (deg, toe-in positive) from its spin axis ``d``, for a wheel whose outboard side is
    ``outward`` (a lateral vector), in the frame forward / up: atan2(a.x, a.y) with ``a`` the outward spin axis, as
    ``outputs.wheel.toe_left`` and the hardpoint loader (the right wheel mirrored)."""
    n = d if float(d @ outward) > 0 else -d
    n = n - float(n @ up) * up
    lat = outward - float(outward @ up) * up - float(outward @ fwd) * fwd
    return math.degrees(math.atan2(float(n @ fwd), float(n @ _unit(lat))))


def _steer_deg(ws: Sequence[Wheel], C: Mapping[int, np.ndarray], lat: np.ndarray, fwd: np.ndarray,
               up: np.ndarray) -> float:
    """How far an axle's two wheels are steered: half the difference of their toe-in angles (two wheels turned the
    same way, as a free upright in the CAD sits), 0 for fewer than two wheels."""
    if len(ws) != 2:
        return 0.0
    mid = 0.5 * (C[ws[0].id] + C[ws[1].id])
    t = [_toe_in_deg(w.d, _unit(C[w.id] - mid), fwd, up) for w in ws]
    return 0.5 * abs(t[0] - t[1])


def _on_lateral_bar(F: Features, p: np.ndarray, lat: np.ndarray) -> bool:
    """A cylinder on a lateral axis through p, reaching to within 60 mm of it (a rack's bar or housing)."""
    tol = TOL_LINE_MM / F.scale
    for cs in F.coax:
        if abs(float(cs.d @ lat)) < math.cos(math.radians(1.0)):
            continue
        dist, t = _line_dist(p[None, :], cs.oc, cs.d)
        if dist[0] < tol and cs.t0 - 60.0 / F.scale <= t[0] <= cs.t1 + 60.0 / F.scale and \
                (cs.t1 - cs.t0) * F.scale >= 100.0:
            return True
    return False


def _rack_between(F: Features, a: np.ndarray, b: np.ndarray) -> bool:
    tol = TOL_LINE_MM / F.scale
    L = float(np.linalg.norm(b - a))
    for cs in F.coax:
        dist, t = _line_dist(np.array([a, b]), cs.oc, cs.d)
        if np.all(dist < tol):
            ta, tb = sorted(t)
            if min(cs.t1, tb) - max(cs.t0, ta) >= 0.25 * L:
                return True
    return False


# ================================================================================================= detection

@dataclass
class Proposal:
    """One proposed hardpoint: the exact snap, the confidence, the evidence, the faces to highlight, the part, and
    ranked alternatives (each a Proposal without alternatives)."""

    key: str
    corner: str
    snap: SnapResult
    confidence: str
    evidence: list[str]
    faces: list[int]
    instance: int | None
    alternatives: list["Proposal"] = field(default_factory=list)
    joint: int | None = None

    @property
    def point(self) -> np.ndarray:
        return np.asarray(self.snap.point, float)

    def to_dict(self, asm_names: Sequence[str] | None = None) -> dict[str, Any]:
        return {"key": self.key, "corner": self.corner, "point": [float(c) for c in self.point],
                "status": self.snap.status, "mode": self.snap.mode, "radius": self.snap.radius,
                "confidence": self.confidence, "evidence": list(self.evidence), "faces": list(self.faces),
                "instance": self.instance,
                "part": (asm_names[self.instance] if asm_names is not None and self.instance is not None else None),
                "alternatives": [a.to_dict(asm_names) for a in self.alternatives]}


@dataclass
class Detection:
    """The result of ``detect``: features (for the part-to-body proposals), wheels, joints, roles per wheel, the
    proposed frame, the unit check, notes, and the snaps of every joint (computed once; ``label`` uses them)."""

    scale: float
    wheels: list[Wheel]
    joints: list[Joint]
    roles: dict[int, Roles]
    frame: FrameProposal | None
    notes: list[str]
    unit_hint: dict[str, Any]
    snaps: dict[str, SnapResult]
    names: list[str]
    displays: list[str]
    features: Features | None = None
    axles: list[tuple[int, int]] | None = None     # the wheel ids of the two axles (the car's layout)
    tree: Any = None                               # the assembly tree (_Tree): sub-assembly names for the evidence


def _snap_joint(asm: Any, j: Joint) -> SnapResult:
    from suspkin.cad.pick.snap import snap
    if j.feature is not None:
        return _snap_feature(asm, j.feature, "")
    if j.kind == "sphere":
        return snap(asm, j.faces[0], "sphere_centre")
    if j.pair is not None:
        return _snap_feature(asm, j.pair, "midpoint")
    return snap(asm, j.group.face.face, "cylinder_axis_mid")


def _snap_feature(asm: Any, f: Any, mode: str, end: str | None = None, joint_snap: Any = None) -> SnapResult:
    """The exact snap of a feature: a face snap for a single feature, a combination (``midpoint``, ``axis_point``,
    ``turn``) for a derived one. ``mode`` and ``end`` apply to a single cylinder (``cylinder_axis_mid`` or
    ``cylinder_axis_at``); ``joint_snap`` gives the snap of a ``Joint`` leaf."""
    from suspkin.cad.pick.snap import axis_point, midpoint, snap, turn
    if isinstance(f, Pair):
        if f.ea is not None:
            return midpoint(snap(asm, f.a.face, "cylinder_axis_at", end=f.ea),
                            snap(asm, f.b.face, "cylinder_axis_at", end=f.eb))
        return midpoint(_snap_feature(asm, f.a, "", joint_snap=joint_snap),
                        _snap_feature(asm, f.b, "", joint_snap=joint_snap))
    if isinstance(f, Foot):
        return axis_point(_snap_feature(asm, f.a, "cylinder_axis_mid"), _snap_feature(asm, f.b, "",
                                                                                     joint_snap=joint_snap))
    if isinstance(f, Turned):
        return turn(_snap_feature(asm, f.p, "", joint_snap=joint_snap), _snap_feature(asm, f.a, "",
                    joint_snap=joint_snap), _snap_feature(asm, f.b, "", joint_snap=joint_snap), f.angle_deg)
    if isinstance(f, AxExt):
        return snap(asm, f.face, "axis_extent", end=f.end)
    if isinstance(f, Tor):
        return snap(asm, f.face, "torus_centre")
    if isinstance(f, Sph):
        return snap(asm, f.faces[0], "sphere_centre")
    if isinstance(f, Joint):
        if joint_snap is None:
            raise TypeError("a joint feature needs joint_snap")
        return joint_snap(f)
    face = f.face.face if isinstance(f, Group) else f.face
    md = mode if mode in ("cylinder_axis_mid", "cylinder_axis_at") else "cylinder_axis_mid"
    return snap(asm, face, md, end=end if md == "cylinder_axis_at" else None)


def unit_hint(asm: Any) -> dict[str, Any]:
    """A unit check from the model's size: a car is about 2.5 to 6 m long. Returns {ok, size_mm, suggest_scale,
    message}: a model 1000 times too small was probably drawn in metres in a file that says mm."""
    C = np.array([f.signature.get("centroid", [np.nan] * 3) for f in asm.faces], float).reshape(-1, 3)
    C = C[np.all(np.isfinite(C), axis=1)]
    size = float(np.linalg.norm(C.max(0) - C.min(0))) if len(C) else 0.0
    out = {"ok": True, "size_mm": size, "suggest_scale": 1.0, "message": ""}
    if size and not 500.0 <= size <= 12000.0:
        for sc, what in ((1000.0, "metres"), (25.4, "inches"), (10.0, "centimetres"), (0.001, "micrometres")):
            if 500.0 <= size * sc <= 12000.0:
                out.update(ok=False, suggest_scale=sc, message=f"the model is {size:.4g} mm across, not the size of "
                                                               f"a car: it was probably drawn in {what}")
                break
        else:
            out.update(ok=False, message=f"the model is {size:.4g} mm across, not the size of a car")
    return out


def _corner_of_joints(wheels: list[Wheel], axles: Sequence[tuple[int, int]] | None, J: list[Joint]) -> dict[int, int]:
    """The wheel (corner) each joint belongs to. With the car's layout (two axles of two wheels) by the side of the
    centre plane and by the axle (the forward coordinate against the midpoint between the axles), so a joint near
    the centreline or between the axles never flips side; without it the nearest wheel centre."""
    W = np.array([w.centre for w in wheels])
    if axles and len(axles) == 2:
        (a0, a1), (b0, b1) = axles
        lat = _unit((W[a0] - W[a1]) + (W[b0] - W[b1]) * (1.0 if float((W[a0] - W[a1]) @ (W[b0] - W[b1])) > 0 else
                                                          -1.0))
        mA, mB = 0.5 * (W[a0] + W[a1]), 0.5 * (W[b0] + W[b1])
        fwd = mA - mB
        fwd = _unit(fwd - (fwd @ lat) * lat)
        mid = 0.5 * (mA + mB)
        out = {}
        for j in J:
            axle = (a0, a1) if float((j.point - mid) @ fwd) >= 0 else (b0, b1)
            side = float((j.point - mid) @ lat)
            out[j.id] = axle[0] if (float((W[axle[0]] - mid) @ lat) >= 0) == (side >= 0) else axle[1]
        return out
    if len(wheels) == 2 and _par(wheels[0].d, wheels[1].d, 1e-3) and \
            abs(float(_unit(W[0] - W[1]) @ wheels[0].d)) > 0.9:          # one axle: by the side of its centre plane
        mid = 0.5 * (W[0] + W[1])
        lat = _unit(W[0] - W[1])
        return {j.id: 0 if float((j.point - mid) @ lat) >= 0 else 1 for j in J}
    return {j.id: int(np.argmin(np.linalg.norm(W - j.point, axis=1))) for j in J}


def detect(asm: Any, scale: float = 1.0, progress: Any = None) -> Detection:
    """Recognise the suspension of a loaded ``Assembly`` (see the module docstring). ``scale``: true mm per CAD mm
    (a unit override). Never assigns anything."""
    def prog(f: float, m: str) -> None:
        if progress:
            progress(f, m)

    prog(0.05, "reading the exact features of every part")
    F = extract(asm, scale)
    prog(0.35, "finding the wheels")
    wheels, notes, axles = _wheels(F, asm)
    if F.clutter:
        names = sorted({asm.instances[i].display_name for i in F.clutter})
        notes.append(f"{len(F.clutter)} concept or sketch part(s) left out of the recognition: " + ", ".join(names[:4])
                     + (" ..." if len(names) > 4 else ""))
    centre = np.mean([w.centre for w in wheels], axis=0) if wheels else np.zeros(3)
    prog(0.45, "finding the joints")
    tree = _Tree([i.path for i in asm.instances])
    J = _joints(F, wheels, tree)
    links = _links(F, J, notes)
    mlinks = _member_links(J, tree)
    prog(0.6, "recognising the members of each corner")
    roles: dict[int, Roles] = {}
    if wheels:
        near = _corner_of_joints(wheels, axles, J)
        for w in wheels:
            mine = [j.id for j in J if near[j.id] == w.id and not j.empty]
            roles[w.id] = _member_roles(F, asm, J, links, w, mine, centre, tree, mlinks)
    else:
        notes.append("no wheel found (a coaxial set of cylinders or a torus of 60 mm radius or more, such as a rim "
                     "or tyre, with a hub or bearing): set the frame and pick the hardpoints by hand")
    prog(0.8, "proposing the vehicle frame")
    fr = _frame(F, asm, wheels, roles, J, axles)
    if fr is None and wheels:
        notes.append(f"{len(wheels)} wheel(s) found, not 4: set the frame by hand")
    prog(0.85, "snapping every feature exactly")
    snaps: dict[str, SnapResult] = {}
    for j in J:
        snaps[f"j{j.id}"] = _snap_joint(asm, j)
        if j.clevis is not None:
            snaps[f"j{j.id}.clevis"] = _snap_feature(asm, j.clevis["feature"], "")
    for w in wheels:
        for k, (_, mode, f, _) in enumerate(w.wc):
            snaps[f"w{w.id}.wc{k}"] = _snap_feature(asm, f, mode)
        for k, (_, mode, f, _) in enumerate(w.sp):
            snaps[f"w{w.id}.sp{k}"] = _snap_feature(asm, f, mode)
    for r in roles.values():
        if r.rocker is not None and r.rocker.get("bearings"):
            for i, gb in enumerate(r.rocker["bearings"]):
                snaps[f"j{r.rocker['pivot']}.brg{i}"] = _snap_feature(asm, gb, "cylinder_axis_mid")
        if r.rocker is not None:
            g = r.rocker["group"]
            for end in ("start", "end"):
                snaps[f"j{r.rocker['pivot']}.{end}"] = _snap_feature(asm, g, "cylinder_axis_at", end)
            for k, (what, h) in enumerate(J[r.rocker["pivot"]].alts[:4]):
                for end in ("start", "end"):
                    snaps[f"j{r.rocker['pivot']}.a{k}.{end}"] = _snap_feature(asm, h, "cylinder_axis_at", end)
    for j in J:
        for k, (what, h) in enumerate(j.alts[:6]):
            snaps[f"j{j.id}.a{k}"] = _snap_feature(asm, h, "cylinder_axis_mid" if isinstance(h, Group) else
                                                   "midpoint" if isinstance(h, Pair) else "sphere_centre")
    prog(1.0, "done")
    return Detection(scale, wheels, J, roles, fr, notes, unit_hint(asm), snaps,
                     [i.path for i in asm.instances], [i.display_name for i in asm.instances], F,
                     [tuple(a) for a in axles] if axles else None, tree)


# ================================================================================================= labelling

CORNERS = ("FL", "FR", "RL", "RR")


def _hint(name: str, role: str) -> bool:
    return bool(re.search(NAME_HINTS[role], name.lower().replace("\\", "/")))


def label(det: Detection, frame: FrameProposal | None = None,
          toe: Mapping[str, float | None] | None = None, confirmed: bool = False) -> dict[str, Any]:
    """Name every proposal for a frame (default: the proposed one). Returns {corners: {FL: {proposals: {key:
    Proposal}, missing: {key: reason}, suggested: {key: Proposal}, topology: block, notes}}, wheel_of: {corner:
    wheel id}, notes, free_steer}. Plain data: no OpenCascade.

    ``toe``: per axle, the toe (deg, toe-in positive) to turn uprights that are free to steer in the CAD (no tie
    rod holds them) to, about their kingpin; None keeps the CAD position; an axle left out uses the default (the
    steer removed, the static toe kept: ``_free_steer``). ``suggested``: a member missing on one side only, from the
    other side's point mirrored (snapped to a clevis on this side when there is one): never high, and the key stays
    in ``missing``. ``confirmed``: the user confirmed the frame; until then a frame whose front or up is not certain
    caps every proposal (a wrong front or up names every point's corner wrong)."""
    fr = frame or det.frame
    out: dict[str, Any] = {"corners": {}, "wheel_of": {}, "notes": list(det.notes), "free_steer": {}}
    if fr is None:
        return out
    if fr.forward_code and fr.up_code:     # the frame used is the CAD axes (as the export uses them)
        fr = FrameProposal(_CODES[fr.forward_code], np.cross(_CODES[fr.up_code], _CODES[fr.forward_code]),
                           _CODES[fr.up_code], fr.forward_code, fr.up_code, fr.angle_to_codes_deg, fr.front, fr.rear,
                           fr.confidence, fr.evidence)
    C = {w.id: w.centre for w in det.wheels}
    mid = np.mean(list(C.values()), axis=0)
    for wid, r in det.roles.items():
        w = det.wheels[wid]
        front = wid in fr.front if fr.front else float((w.centre - mid) @ fr.forward) > 0
        left = float((w.centre - mid) @ fr.left) > 0
        corner = ("F" if front else "R") + ("L" if left else "R")
        out["wheel_of"][corner] = wid
        out["corners"][corner] = _label_corner(det, r, fr, corner, front)
    _free_steer(det, out, fr, toe)
    _mirror_check(det, out, fr)
    _mirror_fill(det, out, fr)
    if not confirmed and fr.confidence in CONF_ORDER and fr.confidence != "high":
        why = (f"the frame (which axle is the front, which way is up) is proposed at {fr.confidence} confidence: "
               "this point's corner is as sure as that, until you confirm the frame")
        for cc in out["corners"].values():
            for p in list(cc["proposals"].values()) + list(cc.get("suggested", {}).values()):
                _lower(p, fr.confidence, why)
        out["notes"].append(f"the frame is proposed at {fr.confidence} confidence: every point is at most "
                            f"{fr.confidence} until you confirm the frame in step 2")
    return out


def _yc(det: Detection, lab: Mapping[str, Any], fr: FrameProposal, L: str, R: str) -> float:
    """The lateral coordinate of the centre plane between the wheels of an axle (CAD units)."""
    C = {w.id: w.centre for w in det.wheels}
    return 0.5 * float((C[lab["wheel_of"][L]] + C[lab["wheel_of"][R]]) @ fr.left)


#: an axle's free uprights are taken as turned (steered) when half the difference of their toes exceeds this (deg)
STEER_MIN_DEG = 0.05
#: one free upright is taken as turned when its toe differs from its partner's by more than this (deg)
ONE_SIDE_MIN_DEG = 0.25
#: the points carried by the upright (turned with it about the kingpin)
UPRIGHT_KEYS = ("WC", "SP", "TRO", "PO")


def _free_steer(det: Detection, lab: dict[str, Any], fr: FrameProposal,
                toe: Mapping[str, float | None] | None) -> None:
    """Uprights free to steer in the CAD: a corner whose upright no tie rod or toe link holds (no TRO or TRI
    found). Its upright points (WC, SP, and TRO or PO when on the upright) are at most medium: where the upright sits
    is not CAD geometry. When it sits turned about its kingpin it is turned back (exactly, ``snap.turn`` about
    LBJ to UBJ; the CAD position stays the first alternative):

    * both uprights of an axle free and steered (half the difference of their toes above ``STEER_MIN_DEG``):
      each upright then turns on its own, so neither its toe nor the mean of the two is design intent: by default
      each is turned to 0 deg toe, ``toe`` (the user's static toe) overrides it; mirror-image free uprights (not
      steered) are left as in the CAD, their static toe kept;
    * one upright free (its partner held by a link) and turned (its toe more than ``ONE_SIDE_MIN_DEG`` off the
      partner's): turned to the partner's toe, or to ``toe``.

    ``toe``: per axle, the toe (deg, toe-in positive) to turn to; None keeps the CAD position. The corners' turn
    angles are kept in ``lab['turns']`` (``_mirror_fill`` turns a suggested point on that upright with it)."""
    from scipy.optimize import brentq

    from suspkin.cad.pick.snap import turn
    toe = dict(toe or {})
    cs = lab["corners"]
    lab.setdefault("turns", {})
    for axle, (L, R) in (("front", ("FL", "FR")), ("rear", ("RL", "RR"))):
        a, b = cs.get(L), cs.get(R)
        if a is None or b is None:
            continue
        free = [c for c, cc in ((L, a), (R, b)) if not any(k in cc["proposals"] for k in ("TRO", "TRI"))]
        if not free:
            continue
        yc = _yc(det, lab, fr, L, R)
        info: dict[str, Any] = {}
        for c, cc in ((L, a), (R, b)):
            P = cc["proposals"]
            if not all(k in P for k in ("WC", "SP", "LBJ", "UBJ")):
                continue
            wc, sp = P["WC"].point, P["SP"].point
            outward = fr.left if float(wc @ fr.left) > yc else -fr.left
            info[c] = {"cad_toe_deg": _toe_in_deg(_unit(wc - sp), outward, fr.forward, fr.up), "outward": outward}
        free = [c for c in free if c in info]
        if not free:
            continue
        steers = (a["topology"].get("steering") or {}).get("type") == "rack"
        link = "tie rod or toe link" if steers else "toe link (fixed, no steering)"
        turned_w = "steered" if steers else "turned"
        if len(free) == 2:
            steer = 0.5 * (info[L]["cad_toe_deg"] - info[R]["cad_toe_deg"])
            turned = abs(steer) > STEER_MIN_DEG
            # free uprights turn independently: their mean toe is not design intent either, so 0 unless typed
            default = 0.0 if turned else 0.5 * (info[L]["cad_toe_deg"] + info[R]["cad_toe_deg"])
            how = (f"both {axle} uprights: no {link} holds them in the CAD ("
                   + ", ".join(f"{c} {info[c]['cad_toe_deg']:+.2f} deg toe" for c in (L, R)) + ")")
            how += (f": they sit {turned_w} {abs(steer):.2f} deg the same way" if turned else
                    f": they are mirror images (not {turned_w})")
        else:
            c = free[0]
            o = R if c == L else L
            if o not in info:
                continue
            steer = info[c]["cad_toe_deg"] - info[o]["cad_toe_deg"]
            default = info[o]["cad_toe_deg"]
            turned = abs(steer) > ONE_SIDE_MIN_DEG
            how = (f"the {c} upright: no {link} holds it in the CAD "
                   f"({info[c]['cad_toe_deg']:+.2f} deg toe, the {o} one held at {info[o]['cad_toe_deg']:+.2f} deg)")
            how += (f": it sits turned {steer:+.2f} deg against the other side" if turned else
                    ": it sits as the other side's mirror image")
        explicit = axle in toe
        target = toe.get(axle, default) if explicit else (default if turned else None)
        rec = {"corners": {c: {"cad_toe_deg": v["cad_toe_deg"], "free": c in free} for c, v in info.items()},
               "free": free, "steer_deg": abs(steer), "turned": turned, "default_toe_deg": default,
               "target_toe_deg": target, "kept": explicit and toe.get(axle) is None}
        lab["free_steer"][axle] = rec
        cap = (f"nothing holds this upright in the CAD (no {link}): where it sits about its kingpin is not "
               "CAD geometry; check")
        if target is None:
            lab["notes"].append(how + (": kept as in the CAD (the points are at most medium)" if explicit else
                                       ": left as in the CAD (the points are at most medium)"))
        else:
            lab["notes"].append(how + f": WC and SP turned about the kingpin to {float(target):+.2f} deg toe "
                                      + ("(set in the frame step)" if explicit else
                                         ("(the static toe the CAD cannot show; set your toe in the frame step)" if len(free) == 2 else
                                          "(the other side's toe; set your toe in the frame step)"))
                                      + "; the CAD position is the first alternative")
        for c in free:
            cc = cs[c]
            P = cc["proposals"]
            lbj, ubj = P["LBJ"], P["UBJ"]
            ang = 0.0
            if target is not None:
                def toe_at(x: float) -> float:
                    w2 = _rot(P["WC"].point, lbj.point, ubj.point, x)
                    s2 = _rot(P["SP"].point, lbj.point, ubj.point, x)
                    return _toe_in_deg(_unit(w2 - s2), info[c]["outward"], fr.forward, fr.up) - float(target)
                if abs(toe_at(0.0)) > 1e-9:
                    try:
                        ang = float(brentq(toe_at, -45.0, 45.0, xtol=1e-12))
                    except ValueError:
                        cc["notes"].append("the upright could not be turned to the toe asked for about its kingpin")
                        ang = 0.0
            rec["corners"][c]["angle_deg"] = ang
            lab["turns"][c] = (ang, lbj.snap, ubj.snap, float(target) if target is not None else None)
            for key in UPRIGHT_KEYS:
                p = P.get(key)
                if p is None or (key == "PO" and (cc["topology"].get("rod") or {}).get("attach") != "upright"):
                    continue
                if ang == 0.0:
                    _lower(p, "medium", cap)
                    continue
                sn = turn(p.snap, lbj.snap, ubj.snap, ang)
                if not sn.ok:
                    _lower(p, "medium", cap)
                    continue
                cad = Proposal(key, c, p.snap, "low", [f"the CAD position (the upright as it sits in the CAD, "
                                                       f"{info[c]['cad_toe_deg']:+.2f} deg toe)"] + p.evidence,
                               list(p.faces), p.instance, joint=p.joint)
                q = Proposal(key, c, sn, min(p.confidence, "medium", key=lambda x: -CONF_ORDER[x]),
                             p.evidence + [f"turned {ang:+.2f} deg about the kingpin (LBJ to UBJ) from the CAD "
                                           f"position ({info[c]['cad_toe_deg']:+.2f} deg toe) to "
                                           f"{float(target):+.2f} deg toe: {cap}"],
                             list(p.faces), p.instance, [cad] + list(p.alternatives), joint=p.joint)
                P[key] = q


def _mirror_fill(det: Detection, lab: dict[str, Any], fr: FrameProposal) -> None:
    """A member found on one side and missing on the other (a toe link or a damper mount left out of one side of
    the CAD): its points are suggested from the other side's, mirrored about the centre plane. Where a clevis or
    mount with nothing in it sits within 5 mm of the mirror image on this side, its exact point is suggested
    (medium); otherwise the mirror image itself, typed (low). The key stays missing (the user decides)."""
    from suspkin.cad.pick.snap import turn, typed_point
    s = det.scale
    cs = lab["corners"]
    turns = lab.get("turns", {})
    used = {p.joint for c in cs.values() for p in c["proposals"].values() if p.joint is not None}
    free = [j for j in det.joints if j.id not in used and j.kind == "pivot" and len(j.carriers()) >= 2]
    for L, R in (("FL", "FR"), ("RL", "RR")):
        a, b = cs.get(L), cs.get(R)
        if a is None or b is None:
            continue
        yc = _yc(det, lab, fr, L, R)
        for me, other, on in ((a, b, R), (b, a, L)):
            me.setdefault("suggested", {})
            for key in list(me["missing"]):
                po = other["proposals"].get(key)
                if po is None:
                    continue
                q = po.point - 2.0 * (float(po.point @ fr.left) - yc) * fr.left
                mc = me_corner(lab, me)
                tn = turns.get(mc) if key in UPRIGHT_KEYS else None
                # a point on a free upright that was turned: its clevis is where the upright sits in the CAD
                q_cad = _rot(q, tn[1].point, tn[2].point, -tn[0]) if tn is not None and tn[0] else q
                best = None
                for j in free:
                    d = float(np.linalg.norm(j.point - q_cad)) * s
                    if d < 5.0 and (best is None or d < best[0]):
                        best = (d, j)
                why = me["missing"][key]
                if best is not None and det.snaps.get(f"j{best[1].id}") is not None and \
                        det.snaps[f"j{best[1].id}"].ok:
                    d, j = best
                    sn = det.snaps[f"j{j.id}"]
                    ev = [f"NOT IN THE CAD on this side ({why}): the {j.what} on part '{det.displays[j.inst]}', at "
                          f"the mirror image of {key} of the {on} corner ({d:.2f} mm from it), exact from the clevis "
                          "as it sits in the CAD", "medium: the member is missing on this side; its mount is found "
                          "where the other side's is"]
                    if tn is not None:
                        if tn[0]:
                            sn2 = turn(sn, tn[1], tn[2], tn[0])
                            if sn2.ok:
                                sn = sn2
                                ev.append(f"turned {tn[0]:+.2f} deg about the kingpin with its free upright")
                        else:
                            ev.append("on an upright nothing holds in the CAD: where it sits is not CAD geometry")
                    p = Proposal(key, mc, sn, "medium", ev, list(j.faces), j.inst, joint=j.id)
                    used.add(j.id)
                    free = [x for x in free if x.id != j.id]
                else:
                    p = Proposal(key, mc, typed_point(q, None, f"mirror of {on} {key}"), "low",
                                 [f"NOT IN THE CAD on this side ({why}): the mirror image of {key} of the {on} corner "
                                  "about the centre plane; nothing in the CAD to snap it to: check, pick or type it"],
                                 list(po.faces), po.instance)
                me["suggested"][key] = p
                me["missing"][key] = why + f"; suggested from the {on} corner (mirrored)"


def me_corner(lab: Mapping[str, Any], cc: Mapping[str, Any]) -> str:
    """The corner name of a labelled corner."""
    return next(k for k, v in lab["corners"].items() if v is cc)


def _lower(p: Proposal, conf: str, why: str) -> None:
    """Lower a proposal's confidence to at most ``conf`` (with the reason)."""
    if CONF_ORDER[p.confidence] < CONF_ORDER[conf]:
        p.confidence = conf
        p.evidence.append(why)


def _mirror_check(det: Detection, lab: dict[str, Any], fr: FrameProposal) -> None:
    """Every proposal against its mirrored partner (FL with FR, RL with RR): the mirror image about the centre plane
    between the two wheels must agree within ``MIRROR_TOL_MM``. A disagreement lowers both to low; a point whose
    partner was not found (or a corner without a partner) is at most medium."""
    s = det.scale
    cs = lab["corners"]
    C = {w.id: w.centre for w in det.wheels}
    for L, R in (("FL", "FR"), ("RL", "RR")):
        a, b = cs.get(L), cs.get(R)
        if a is None and b is None:
            continue
        if a is None or b is None:
            for c in (a, b):
                if c is not None:
                    for p in c["proposals"].values():
                        _lower(p, "medium", "not cross-checked: the mirrored corner was not found")
            continue
        wl, wr = lab["wheel_of"][L], lab["wheel_of"][R]
        yc = 0.5 * float((C[wl] + C[wr]) @ fr.left)
        asym: list[str] = []
        for key in sorted(set(a["proposals"]) | set(b["proposals"])):
            pl, pr = a["proposals"].get(key), b["proposals"].get(key)
            if pl is None or pr is None:
                one, other = (pl, R) if pl is not None else (pr, L)
                _lower(one, "medium", f"not cross-checked: {key} of the {other} corner was not found")
                continue
            q = pr.point - 2.0 * (float(pr.point @ fr.left) - yc) * fr.left
            gap = float(np.linalg.norm(pl.point - q)) * s
            if ASYM_NOTE_MM < gap <= MIRROR_TOL_MM:
                asym.append(f"{key} {gap:.2f} mm")
            if gap > MIRROR_TOL_MM:
                for p, o in ((pl, R), (pr, L)):
                    _lower(p, "low", f"the mirror image of {key} of the {o} corner is {gap:.1f} mm away: check "
                                     "both (an asymmetric car, or one of them is wrong)")
        if asym:
            lab["notes"].append(f"{L} and {R} are not mirror images by more than {ASYM_NOTE_MM:g} mm at "
                                + ", ".join(asym) + " (the confidence is not lowered below "
                                f"{MIRROR_TOL_MM:g} mm; check the CAD if it should be symmetric)")


def _alt_joint(det: Detection, key: str, corner: str, k: int, why: str, conf: str = "low") -> Proposal | None:
    sn = det.snaps.get(f"j{k}")
    if sn is None or not sn.ok:
        return None
    j = det.joints[k]
    return Proposal(key, corner, sn, conf, [why], list(j.faces), j.inst, joint=k)


def _own_alts(det: Detection, key: str, corner: str, k: int) -> list[Proposal]:
    out = []
    j = det.joints[k]
    for a, (what, h) in enumerate(j.alts[:6]):
        sn = det.snaps.get(f"j{k}.a{a}")
        if sn is None or not sn.ok:
            continue
        inst = h.inst
        if np.linalg.norm(sn.point - det.snaps[f"j{k}"].point) * det.scale < 1e-6:
            continue
        faces = [h.face.face] if isinstance(h, Group) else [h.a.face, h.b.face] if isinstance(h, Pair) else \
            list(h.faces)
        out.append(Proposal(key, corner, sn, "low", [f"mid-plane of another {what} of the same joint on part "
                                                    f"'{det.displays[inst]}'"], faces, inst, joint=k))
    return out


def _label_corner(det: Detection, r: Roles, fr: FrameProposal, corner: str, is_front: bool = False) -> dict[str, Any]:
    J, s = det.joints, det.scale
    up, fwd = fr.up, fr.forward
    props: dict[str, Proposal] = {}
    missing: dict[str, str] = {}
    notes = list(r.notes)
    names = det.displays
    paths = det.names

    # the evidence decides the confidence; a corner whose members were not all found only guesses the rest
    arms_ok = len(r.arms) == 2
    guess = None if arms_ok else ("low", "the corner's two wishbones were not both found: this role is a guess by "
                                         "elimination")
    if not r.upright_by_bore:
        notes.append("the upright was not identified by its hub bearing bore: every role is at most medium")

    def put(key: str, k: int, conf: str, ev: list[str], alts: Sequence[int] = (), cap: Any = None) -> None:
        j = J[k]
        ev = list(ev)
        if CONF_ORDER[j.conf] > CONF_ORDER[conf]:
            conf = j.conf
            ev.append(j.note)
        elif j.note:
            ev.append(j.note)
        if cap is not None and CONF_ORDER[cap[0]] > CONF_ORDER[conf]:
            conf = cap[0]
            ev.append(cap[1])
        if not r.upright_by_bore and conf == "high":
            conf = "medium"
            ev.append("the upright was not identified by its hub bearing bore")
        sn = det.snaps.get(f"j{k}")
        if sn is None or not sn.ok:
            missing[key] = f"the joint was found but its exact snap failed: {sn.message if sn else 'no snap'}"
            return
        what = {"sphere": f"sphere centre (radius {j.radius * s:.3f} mm)", "pivot": f"mid-plane of the {j.what} "
                f"(bore radius {j.radius * s:.3f} mm)"}[j.kind]
        e = [f"{what} on part '{names[j.inst]}', exact"] + ev
        faces, inst = list(j.faces), j.inst
        cl = j.clevis
        csn = det.snaps.get(f"j{k}.clevis") if cl is not None else None
        alt_clevis = None
        if cl is not None and csn is not None and csn.ok:
            cev = (f"on the axis of the {'bolt' if cl['bolt'] is not None else 'lugs'} through the clevis (part "
                   f"'{names[cl['lugs'][0]]}'), midway between its two lugs ({cl['gap']:.1f} mm gap), exact from the "
                   "clevis")
            if key in LINK_ENDS:
                # a rod end's place is the mounting member's clevis (on its bolt, midway between its lugs); where
                # the CAD ball is elsewhere (a mate that is not exact) the ball is an alternative
                if cl["offset"] > ON_BALL_MM:
                    alt_clevis = Proposal(key, corner, sn, "low", [e[0] + f" (the CAD ball, {cl['offset']:.2f} mm "
                                                                         "from the clevis point)"], faces, inst,
                                          joint=k)
                sn, faces = csn, _feature_faces(cl["feature"])
                inst = cl["lugs"][0]
                e = [cev + (f"; the CAD rod-end ball is {cl['radial']:.2f} mm off that "
                            f"{'bolt' if cl['bolt'] is not None else 'axis'} and {cl['offset']:.2f} mm from the clevis "
                            "point" if cl["offset"] > ON_BALL_MM else
                            f"; the rod-end ball agrees within {cl['offset']:.3f} mm")] + ev
                if cl["offset"] > ON_BALL_MM:
                    if cl["bolt"] is not None and cl["offset"] <= CLEVIS_HIGH_MM and \
                            cl.get("bolt_lug", 0.0) <= ON_BALL_MM and cl["axial"] <= ON_BALL_MM:
                        # a clean clevis: a bolt on its lugs' bores (within ON_BALL_MM), the ball off the bolt only
                        # radially (an assembly mate that is not exact): the rod end's hardpoint is the clevis point
                        # by rule, and the confidence is not lowered. A ball shifted along its bolt (uneven spacers)
                        # or a bolt mated off its bores moves the true joint, so those stay medium
                        e.append(f"the CAD ball is {cl['offset']:.2f} mm from it (an assembly mate that is not "
                                 "exact): the clevis point is the rod end's hardpoint")
                    elif CONF_ORDER[conf] < CONF_ORDER["medium"]:
                        conf = "medium"
                        e.append(f"medium: the ball and its clevis disagree by {cl['offset']:.2f} mm (an assembly "
                                 "mate that is not exact" + ("" if cl["bolt"] is not None else ", and no bolt in the "
                                                              "clevis") + "): check")
            elif cl["radial"] > ON_BALL_MM:
                alt_clevis = Proposal(key, corner, csn, "low", [cev], _feature_faces(cl["feature"]), cl["lugs"][0],
                                      joint=k)
                if CONF_ORDER[conf] < CONF_ORDER["medium"]:
                    conf = "medium"
                    e.append(f"medium: the ball is {cl['radial']:.2f} mm off the "
                             f"{'bolt' if cl['bolt'] is not None else 'axis'} of the clevis it sits in (an assembly "
                             "mate that is not exact): check")
            else:
                e.append(f"the ball is on the bolt of its clevis (within {cl['radial']:.2f} mm)")
        elif j.kind == "sphere" and j.off_axis is not None and j.off_axis > ON_BALL_MM and \
                CONF_ORDER[conf] < CONF_ORDER["medium"]:
            conf = "medium"
            e.append(f"medium: the ball is {j.off_axis:.2f} mm off the axis of the bolt or bore it sits on and no "
                     "clevis gap was found around it (an assembly mate that is not exact?): check")
        p = Proposal(key, corner, sn, conf, e, faces, inst, joint=k)
        p.alternatives = ([alt_clevis] if alt_clevis is not None else []) + _own_alts(det, key, corner, k)
        for a in alts:
            q = _alt_joint(det, key, corner, a, "another joint of the same kind nearby")
            if q is not None:
                p.alternatives.append(q)
        props[key] = p

    # ---- wheel centre and spin axis
    w = r.wheel
    for key, rows, tag in (("WC", w.wc, "wc"), ("SP", w.sp, "sp")):
        got = [(i, row) for i, row in enumerate(rows) if det.snaps.get(f"w{w.id}.{tag}{i}") is not None
               and det.snaps[f"w{w.id}.{tag}{i}"].ok]
        if not got:
            missing[key] = ("no tyre torus or rim barrel on the spin axis" if key == "WC" else
                            "no hub bearing bore on the spin axis away from the wheel centre")
            continue
        i0, row = got[0]
        f = row[2]
        ffaces = _feature_faces
        p = Proposal(key, corner, det.snaps[f"w{w.id}.{tag}{i0}"], row[0], [row[3] + ", exact"], ffaces(f),
                     _inst_of(f))
        for i, rr in got[1:4]:
            ff = rr[2]
            p.alternatives.append(Proposal(key, corner, det.snaps[f"w{w.id}.{tag}{i}"], "low", [rr[3] + ", exact"],
                                           ffaces(ff), _inst_of(ff)))
        props[key] = p
    # ---- arms: lower and upper by the height of their ball joints
    arms = sorted(r.arms, key=lambda a: float(J[a["bj"]].point @ up))
    labels = {}
    if len(arms) == 2:
        labels = {0: "lower", 1: "upper"}
    elif len(arms) == 1:
        labels = {0: "lower" if float(J[arms[0]["bj"]].point @ up) < float(w.centre @ up) else "upper"}
    arm_of = {}
    for k, a in enumerate(arms):
        which = labels[k]
        arm_of[f"arm{r.arms.index(a)}"] = which
        bj = "LBJ" if which == "lower" else "UBJ"
        i, j = a["pivots"]
        fr_, rr_ = (i, j) if float(J[i].point @ fwd) > float(J[j].point @ fwd) else (j, i)
        f_key, r_key = ("LF", "LR") if which == "lower" else ("UF", "UR")
        ev = [f"the {which} wishbone: {len(a['parts'])} tube(s) or part(s) run from it to its inboard pivots"] + \
            a["evidence"]
        conf = "high" if a["score"] >= 4 else "medium"
        hint = any(_hint(paths[p], "lower_wishbone" if which == "lower" else "upper_wishbone") for p in a["parts"])
        contra = any(_hint(paths[p], "upper_wishbone" if which == "lower" else "lower_wishbone") for p in a["parts"])
        if contra:
            ev.append(f"note: a part name says {'upper' if which == 'lower' else 'lower'}; the geometry says {which}")
        elif hint:
            ev.append("the part names agree")
        put(bj, a["bj"], conf, ev, [x for x in r.upright_joints if x != a["bj"]])
        for key, k2 in ((f_key, fr_), (r_key, rr_)):
            put(key, k2, conf, [f"inboard pivot of the {which} wishbone ({'front' if key.endswith('F') else 'rear'}"
                                " of the two along the vehicle x axis)"])
    for which in ("lower", "upper"):
        if which not in labels.values():
            for key in (("LF", "LR", "LBJ") if which == "lower" else ("UF", "UR", "UBJ")):
                missing[key] = f"no {which} wishbone found (two inboard pivots linked to one upright ball joint)"
    # ---- steering
    rack = False
    if r.steer is not None:
        rack = bool(r.steer.get("rack"))
        link = "tie rod" if rack else "toe link (fixed, no steering)"
        c_tr = "high" if r.steer.get("two_ball") else "medium"
        e_tr = [] if r.steer.get("two_ball") else [f"not a ball or rod end at both ends: check it is the {link}"]
        put("TRO", r.steer["outer"], c_tr, [f"outer end of the {link} (a link from the upright to an inboard "
                                            "joint)"] + e_tr, cap=guess)
        put("TRI", r.steer["inner"], c_tr, [f"inner end of the {link}" + (", on the steering rack" if rack else
                                                                          ", on a chassis bracket")] + e_tr, cap=guess)
    else:
        for key in ("TRO", "TRI"):
            missing[key] = "no tie rod or toe link found (a rod from an upright joint to an inboard joint)"
    # ---- rod, rocker, damper
    rod_kind = rod_attach = None
    if r.rod is not None:
        po, pi = r.rod["outer"], r.rod["inner"]
        rod_kind = "pushrod" if float(J[pi].point @ up) > float(J[po].point @ up) else "pullrod"
        rod_attach = {"upright": "upright"}.get(r.rod["attach"]) or f"{arm_of.get(r.rod['attach'], 'lower')}_wishbone"
        c_rod = "high" if r.rocker is not None else "medium"
        put("PO", po, c_rod, [f"outer end of the {rod_kind} (on the {rod_attach.replace('_', ' ')})"], cap=guess)
        put("PI", pi, c_rod, [f"inner end of the {rod_kind} (a rocker eye)"], cap=guess)
        if r.rod.get("spread", 0.0) > 0.1:
            for key in ("PO", "PI"):
                if key in props:
                    _lower(props[key], "medium", f"overlapping designs of the rod disagree by up to "
                                                 f"{r.rod['spread']:.2f} mm and the one used is chosen by its name: "
                                                 "check which design is current")
        # the other designs of the rod (overlapping alternatives in the CAD): their ends as alternatives
        mem = r.rod.get("member")
        for key, idx in (("PO", 1), ("PI", 0)):
            if key not in props:
                continue
            seen = [a.point for a in props[key].alternatives]
            for v in r.rod.get("variants", []):
                k2 = v[idx]
                sn2 = det.snaps.get(f"j{k2}")            # that design's own rod-end ball (as the CAD has it)
                if sn2 is None or not sn2.ok or any(np.linalg.norm(sn2.point - q) * s < 1e-6 for q in seen):
                    continue
                seen.append(sn2.point)
                nm = det.tree.name(v[2]) if det.tree is not None and v[2] else "another sub-assembly"
                used_nm = det.tree.name(mem) if det.tree is not None else ""
                props[key].alternatives.append(Proposal(key, corner, sn2, "low", [
                    f"{key} of another design of the {rod_kind} in the CAD ('{nm}'; '{used_nm}' is used)"],
                    list(J[k2].faces), J[k2].inst, joint=k2))
    if r.rocker is not None:
        k = r.rocker["pivot"]
        a, b = det.snaps.get(f"j{k}.start"), det.snaps.get(f"j{k}.end")
        brg = r.rocker.get("bearings")
        ba, bb = det.snaps.get(f"j{k}.brg0"), det.snaps.get(f"j{k}.brg1")
        if brg is not None and ba is not None and bb is not None and ba.ok and bb.ok:
            da, db = float(ba.point @ fwd), float(bb.point @ fwd)
            if abs(da - db) * s < 1.0:
                da, db = float(ba.point @ up), float(bb.point @ up)
            pairs = [(ba, brg[0]), (bb, brg[1])]
            if da > db:
                pairs.reverse()
            c_ra = "high" if (r.rod is not None or r.damper is not None) else "medium"
            if guess is not None:
                c_ra = guess[0]
            for (key, end), (sn, g) in zip((("RA1", "rear"), ("RA2", "front")), pairs):
                p = Proposal(key, corner, sn, c_ra, [f"mid-plane of the {end} one of the rocker's two pivot bearings "
                                                     f"(bore radius {g.r_min * s:.3f} mm, {g.length * s:.1f} mm long) "
                                                     f"on part '{names[g.inst]}', exact"] + r.rocker["evidence"],
                             [g.face.face], g.inst, joint=k)
                if a is not None and b is not None and a.ok and b.ok:
                    for e2, sn2 in (("start", a), ("end", b)):
                        gi = r.rocker["group"].inst
                        p.alternatives.append(Proposal(key, corner, sn2, "low", [f"{e2} of the rocker's pivot bore on "
                                                                                f"part '{names[gi]}'"],
                                                       [r.rocker["group"].face.face], r.rocker["group"].inst, joint=k))
                if not r.upright_by_bore:
                    _lower(p, "medium", "the upright was not identified by its hub bearing bore")
                props[key] = p
        elif a is not None and b is not None and a.ok and b.ok:
            da, db = float(a.point @ fwd), float(b.point @ fwd)
            if abs(da - db) * s < 1.0:
                da, db = float(a.point @ up), float(b.point @ up)
            first, second = (a, b) if da <= db else (b, a)
            g = r.rocker["group"]
            c_ra = "high" if (r.rod is not None or r.damper is not None) else "medium"
            if guess is not None:
                c_ra = guess[0]
            for key, sn, end in (("RA1", first, "rear"), ("RA2", second, "front")):
                p = Proposal(key, corner, sn, c_ra, [f"{end} end of the rocker's pivot bore (radius "
                                                       f"{J[k].radius * s:.3f} mm) on part '{names[g.inst]}', exact",
                                                       r.rocker["evidence"][0]], [g.face.face], g.inst, joint=k)
                for ai, (what, h) in enumerate(J[k].alts[:4]):
                    if h is g or not isinstance(h, Group):
                        continue
                    for e2 in ("start", "end"):
                        sn2 = det.snaps.get(f"j{k}.a{ai}.{e2}")
                        if sn2 is not None and sn2.ok:
                            p.alternatives.append(Proposal(key, corner, sn2, "low", [f"{e2} of another {what} on the "
                                                                                    f"pivot axis, part "
                                                                                    f"'{names[h.inst]}'"],
                                                           [h.face.face], h.inst, joint=k))
                if not r.upright_by_bore:
                    _lower(p, "medium", "the upright was not identified by its hub bearing bore")
                props[key] = p
    if r.damper is not None:
        on = r.damper["on"]
        c_d = "high" if on == "rocker" and r.rocker is not None or on != "rocker" and arms_ok else "medium"
        if r.damper.get("fallback") or r.damper.get("chassis") is None:
            c_d = "medium" if r.damper.get("fallback", 1) == 1 else "low"
        ev_d = [r.damper["evidence"]] if r.damper.get("evidence") else []
        put("RD", r.damper["moving"], c_d, ["damper end on the " + ("rocker" if on == "rocker" else
                                                                     arm_of.get(on, on) + " wishbone")] + ev_d +
            (["no coil-over in the CAD: the rocker's other eye"] if r.damper.get("chassis") is None else []),
            cap=guess)
        if r.damper.get("chassis") is not None:
            put("DC", r.damper["chassis"], c_d, ["damper chassis end" + (" (the coil-over's body and spring run from "
                                                                         "it to the rocker)" if not ev_d else "")]
                + ev_d, cap=guess)
        else:
            missing["DC"] = ("no coil-over and no damper chassis mount in the CAD (a chassis eye on its own, parallel "
                             "to the rocker's free eye)")
    # ---- topology block
    if r.steer is None and is_front:
        rack = True                        # the front axle steers: its tie rods and rack are left out of the CAD
        notes.append("the front axle's tie rods and steering rack are not in the CAD: give TRO and TRI (type them or "
                     "pick them on the upright's steering arm)")
    steering = {"type": "rack", "axis": [0, 1, 0]} if rack else {"type": "fixed_toe_link"}
    if not rack:                           # no steering on this axle: its links are toe links, never tie rods
        notes = [re.sub(r"^tie rod: (.*)not a tie rod$", r"toe link: \1not a toe link", n) for n in notes]
        notes = [re.sub(r"^tie rod: ", "toe link (fixed, no steering): ", n) for n in notes]
    block: dict[str, Any] = {"suspension": "double_wishbone", "steering": steering}
    if rod_kind is not None and r.rocker is not None:
        block["rod"] = {"type": rod_kind, "attach": rod_attach}
        block["damper"] = {"attach": "rocker"}
    elif r.damper is not None and r.damper["on"] != "rocker":
        on = r.damper["on"]
        block["rod"] = {"type": "none"}
        block["damper"] = {"attach": "upright" if on == "upright" else f"{arm_of.get(on, 'lower')}_wishbone"}
    else:
        block["rod"] = {"type": "none"}
        if r.rocker is not None or r.rod is not None:
            notes.append("a rocker or rod was found but not the whole spring path; set the topology by hand")
    for key in ("PO", "PI", "RA1", "RA2", "RD", "DC"):
        if key not in props and block.get("rod", {}).get("type") != "none":
            missing.setdefault(key, {"PO": "no rod from a rocker eye to an arm or the upright",
                                     "PI": "no rocker eye linked to a rod", "RA1": "no rocker pivot bore",
                                     "RA2": "no rocker pivot bore",
                                     "RD": "no rocker eye linked to a coil-over",
                                     "DC": "no coil-over chassis end"}[key])
    if r.arb is not None:
        notes.append(f"anti-roll bar: {r.arb['note']}: not proposed, pick it as an extra point if wanted")
    return {"proposals": props, "missing": missing, "topology": block, "notes": notes}


#: a picked face snaps to a joint feature of its own within this distance of the click (true mm), to one its part only
#: hosts (the axis of a tube or a bearing through the joint) within ``PICK_NEAR_MM``; farther, the click stays a point on
#: the surface
PICK_DIRECT_MM = 80.0
PICK_NEAR_MM = 40.0


def pick_features(det: Detection, face: int, inst: int | None, hit: Any = None) -> list[dict[str, Any]]:
    """The joint features a click on ``face`` (of part ``inst``, at ``hit`` on the viewing mesh) can mean, nearest
    first: a ball's or a rod end's sphere centre, the clevis point of a ball (on the bolt's axis, midway between the
    lugs), a pivot (a bush or bore mid-plane, a clevis gap), a rocker's pivot bearing (its mid-plane on its axis), a
    spherical bearing in a part's bore, the wheel centre and spin point. Each is the detection's own exact snap
    (``Detection.snaps``): {feature (the snap's key), label ('sphere centre', 'bolt axis, clevis mid-gap', ...),
    point, distance_mm (from the click), direct (the face is the feature's own), joint}. Features that give the same
    point are one. Plain data (no OpenCascade)."""
    s = det.scale
    h = None if hit is None else np.asarray(hit, float)
    out: list[dict[str, Any]] = []

    def reach(key: str, direct: bool) -> bool:
        sn = det.snaps.get(key)
        if sn is None or not sn.ok or (h is None and not direct):
            return False
        return h is None or float(np.linalg.norm(np.asarray(sn.point, float) - h)) * s <= (
            PICK_DIRECT_MM if direct else PICK_NEAR_MM)

    def add(key: str, label: str, direct: bool, joint: int | None = None, force: bool = False) -> None:
        sn = det.snaps.get(key)
        if sn is None or not sn.ok or not (force or reach(key, direct)):
            return
        p = np.asarray(sn.point, float)
        d = 0.0 if h is None else float(np.linalg.norm(p - h)) * s
        out.append({"feature": key, "label": label, "point": p, "distance_mm": d, "direct": direct, "joint": joint})

    def faces_of(x: Any) -> set[int]:
        if isinstance(x, Group):
            return {c.face for c in x.faces}
        return set(_feature_faces(x))

    # the joints the recognised members use: a part that only hosts a joint (a tube aimed at it) offers it only when
    # it is one of these (a tube's axis also runs through balls of other members, an old design, a drop link)
    role: set[int] = set()
    for r in det.roles.values():
        role |= set(r.upright_joints)
        for a in r.arms:
            role |= {a["bj"], *a["pivots"]}
        for m, ks in ((r.steer, ("outer", "inner")), (r.rod, ("outer", "inner")), (r.damper, ("moving", "chassis"))):
            if m is not None:
                role |= {m[k] for k in ks if m.get(k) is not None}
        if r.rocker is not None:
            role |= {r.rocker["pivot"], *r.rocker["eyes"]}

    for j in det.joints:
        own = set(j.faces)
        for _, a in j.alts:
            own |= faces_of(a)
        if j.feature is not None:
            own |= faces_of(j.feature)
        if j.group is not None:
            own |= faces_of(j.group)
        cl = j.clevis
        cl_faces = faces_of(cl["feature"]) if cl is not None else set()
        if cl is not None:
            for g in cl.get("pivots", []):
                cl_faces |= {c.face for _, a in g.alts if isinstance(a, Group) for c in a.faces}
                if g.group is not None:
                    cl_faces |= faces_of(g.group)
        cl_parts = set(cl["parts"]) if cl is not None else set()
        axis = "bolt" if (cl is not None and cl.get("bolt") is not None) else "lug"
        if j.kind == "sphere":
            on_ball = face in own or (inst is not None and inst in j.parts)
            on_clevis = face in cl_faces or (inst is not None and inst in cl_parts)
            host = inst is not None and inst in j.hosts and not on_ball and not on_clevis and j.id in role
            if on_ball:
                add(f"j{j.id}", "sphere centre", True, j.id)
            elif host:
                add(f"j{j.id}", "sphere centre, on this part's bore axis", False, j.id)
            if cl is not None and (on_clevis or on_ball):
                add(f"j{j.id}.clevis", f"{axis} axis, clevis mid-gap", on_clevis, j.id)
            elif cl is not None and host:
                add(f"j{j.id}.clevis", f"{axis} axis, clevis mid-gap", False, j.id)
            continue
        direct = face in own
        near = inst is not None and (inst == j.inst or inst in j.hosts or inst in j.parts)
        if not (direct or near):
            continue
        if j.feature is not None:
            bolt = "bolt" in (j.what or "")
            label = ("bolt" if bolt else "lug") + " axis, clevis mid-gap" + (" (an empty clevis)" if j.empty else "")
        elif j.what == "bush":
            label = "bush mid-plane, on its axis"
        elif j.what and j.what.startswith("bore"):
            label = "bore mid-plane, on its axis"
        else:
            label = "pivot mid-plane, on its axis"
        add(f"j{j.id}", label, direct, j.id)
    for r in det.roles.values():
        rk = r.rocker
        if rk is None:
            continue
        if rk.get("bearings"):
            # a rocker's pivot in two bearings: each bearing's mid-plane on the axis (the rocker's axis points)
            for i, g in enumerate(rk["bearings"]):
                fs = faces_of(g)
                if face in fs or (inst is not None and inst == g.inst):
                    add(f"j{rk['pivot']}.brg{i}", "bearing mid-plane, on its axis", face in fs, rk["pivot"])
            # a click on what carries both bearings (the pivot bolt, the rocker's bore): both, to choose from
            jp = det.joints[rk["pivot"]]
            if inst is not None and inst in jp.carriers() and not any(inst == g.inst for g in rk["bearings"]):
                keys = [f"j{rk['pivot']}.brg{i}" for i in range(len(rk["bearings"]))]
                both = any(reach(k, False) for k in keys)
                for k in keys:
                    add(k, "bearing mid-plane, on its axis", False, rk["pivot"], force=both)
            continue
        # a rocker's pivot bore: its two ends on the axis (the rocker's axis points), from the bore or what is on it
        jp = det.joints[rk["pivot"]]
        fs = faces_of(rk["group"])
        if face in fs or (inst is not None and (inst == rk["group"].inst or inst in jp.carriers())):
            ends = [f"j{rk['pivot']}.{e}" for e in ("start", "end")]
            both = any(reach(k, face in fs) for k in ends)          # the two ends make the axis: both or neither
            for k, end in zip(ends, ("start", "end")):
                add(k, f"rocker pivot axis at the bore's {end}", face in fs, rk["pivot"], force=both)
    for w in det.wheels:
        for tag, rows, what in (("wc", w.wc, "wheel centre"), ("sp", w.sp, "spin axis point")):
            for k, row in enumerate(rows):
                if face in faces_of(row[2]):
                    add(f"w{w.id}.{tag}{k}", f"{what} ({row[1]})", True)
    out.sort(key=lambda c: (not c["direct"], c["distance_mm"]))
    uniq: list[dict[str, Any]] = []
    for c in out:
        if not any(float(np.linalg.norm(c["point"] - u["point"])) * s < 1e-6 for u in uniq):
            uniq.append(c)
    return uniq


def proposals_for_axle(lab: Mapping[str, Any], axle: str) -> dict[str, Any]:
    """The left corner's proposals of an axle and its right partner's (for the symmetry check)."""
    c = lab["corners"]
    L, Rc = ("FL", "FR") if axle == "front" else ("RL", "RR")
    return {"left": c.get(L), "right": c.get(Rc), "left_id": L, "right_id": Rc}


# ================================================================================================= part bodies

#: bodies that are two-force links between two joints (their parts are the ones on the line between them)
TWO_FORCE = {"tie_rod", "toe_link", "pushrod", "pullrod", "damper", "damper_body", "damper_shaft"}


def propose_bodies(F: Features, names: Sequence[str], points: Mapping[str, Mapping[str, Sequence[float]]],
                   bodies: Mapping[str, Mapping[str, Sequence[str]]], fixed: Mapping[str, Sequence[str]],
                   spin: Mapping[str, tuple[Sequence[float], Sequence[float]]]) -> dict[int, dict[str, str]]:
    """The body of every CAD part that carries a feature of the confirmed hardpoints (CAD frame, mm).

    ``points`` {corner: {key: xyz}}, ``bodies`` {corner: {body: [keys]}} (``visuals.body_points``), ``fixed``
    {corner: [chassis keys]}, ``spin`` {corner: (WC, SP)}. Returns {instance: {body, reason}} for the parts it can
    place; a part on no hardpoint is left to the nearest-hardpoint proposal (``visuals.CadParts.propose``).

    Rules, in order: a part on a wheel's spin axis (hub, bearings, disc, rim, tyre) follows that upright; a part
    hosting two or more points of one body is that body (the upright's lugs and bearing bore, the rocker's bore and
    eyes, a one-piece wishbone); a tube, rod, shank, damper body or spring on the line between two points of one
    body is that body (a coil-over part nearer the chassis eye is the damper body, nearer the moving eye the shaft,
    one spanning both the spring); a pin or bracket on a pivot axis between two chassis points is the chassis, a
    bush there the moving member; then parts on one point: a bearing ball follows the housing whose bore fits it,
    a housing follows the member that is not the clevis, a bolt follows the lugs its radius fits, and a bracket at
    a chassis point is the chassis."""
    s = F.scale
    tol = TOL_LINE_MM / s
    m = HOST_MARGIN_MM / s
    I = len(names)
    coax_of: dict[int, list[CoaxSet]] = {}
    for cs in F.coax:
        coax_of.setdefault(cs.inst, []).append(cs)
    sph_of: dict[int, list[Sph]] = {}
    for x in F.sph:
        sph_of.setdefault(x.inst, []).append(x)
    pts = [(c, k, np.asarray(v, float)) for c, kv in points.items() for k, v in kv.items()]
    P = np.array([p for _, _, p in pts]) if pts else np.zeros((0, 3))
    body_of_key: dict[tuple[str, str], list[str]] = {}
    for c, bs in bodies.items():
        for b, ks in bs.items():
            for k in ks:
                body_of_key.setdefault((c, k), []).append(b)
    out: dict[int, dict[str, str]] = {}
    info: dict[int, dict[str, Any]] = {}
    for i in range(I):
        hosted: dict[tuple[str, str], float] = {}         # (corner, key) -> bore radius (0 for a sphere)
        lines: list[tuple[str, str, str, float, CoaxSet]] = []
        on_spin, near_spin = None, math.inf
        axes = [(cs.oc, cs.d, cs.at(0.5 * (cs.t0 + cs.t1)), (cs.at(cs.t0), cs.at(cs.t1))) for cs in coax_of.get(i, [])]
        axes += [(*_canon(t.centre, _unit(t.d))[:2], t.centre,
                  (t.centre - t.r * _unit(t.d), t.centre + t.r * _unit(t.d))) for t in F.tori if t.inst == i]
        spin_in = math.inf                       # how far inboard of the wheel centre the part reaches on the axis
        for oc, dd, at, ends in axes:
            for c, (wc, sp) in spin.items():
                wc, sp = np.asarray(wc, float), np.asarray(sp, float)
                d = _unit(wc - sp)
                if _par(dd, d, 1e-6) and _line_dist(wc[None, :], oc, dd)[0][0] < 5 * tol:
                    gap = float(np.linalg.norm(at - wc))
                    if gap < near_spin:          # left and right wheels may share one axis line: the nearer
                        on_spin, near_spin = c, gap
                        spin_in = min(float((e - wc) @ d) for e in ends)
        if on_spin is not None:
            # a driveshaft, a CV joint or a spool reaches more than 50 mm inboard of the upright: the drive line
            # (chassis side), not the upright
            wc = np.asarray(spin[on_spin][0], float)
            d = _unit(wc - np.asarray(spin[on_spin][1], float))
            ups = [np.asarray(points[on_spin][k], float) for k in bodies.get(on_spin, {}).get("upright", [])
                   if k in points.get(on_spin, {})]
            lim = min((float((p - wc) @ d) for p in ups), default=-math.inf) - 50.0 / s
            if spin_in < lim:
                on_spin = "drive:" + on_spin
        for cs in coax_of.get(i, []):
            if not len(P):
                continue
            dist, t = _line_dist(P, cs.oc, cs.d)
            on = np.flatnonzero(dist < tol)
            r_bore = min((c_.r for c_ in cs.faces if c_.hole), default=0.0)
            for a in on:
                if cs.t0 - m <= t[a] <= cs.t1 + m:
                    key = (pts[a][0], pts[a][1])
                    hosted[key] = max(hosted.get(key, 0.0), r_bore if r_bore else -1.0)
            for x in range(len(on)):
                for y in range(x + 1, len(on)):
                    a, b = int(on[x]), int(on[y])
                    if pts[a][0][0] != pts[b][0][0]:          # another axle
                        continue
                    ta, tb = sorted((t[a], t[b]))
                    L = tb - ta
                    if L * s < 20.0:
                        continue
                    ov = min(cs.t1, tb) - max(cs.t0, ta)
                    if ov >= min(0.25 * L, 20.0 / s) and cs.t0 >= ta - 0.15 * L and cs.t1 <= tb + 0.15 * L:
                        cover = ov / L
                        ca, cb = pts[a], pts[b]
                        lines.append((ca[0] + ":" + ca[1], cb[0] + ":" + cb[1], "", cover, cs))
        for x in sph_of.get(i, []):
            if len(P):
                dd = np.linalg.norm(P - x.centre, axis=1)
                for a in np.flatnonzero(dd < TOL_CENTRE_MM / s):
                    hosted[(pts[a][0], pts[a][1])] = 0.0
        info[i] = {"hosted": hosted, "lines": lines, "spin": on_spin, "ball": max((x.r for x in sph_of.get(i, [])),
                                                                                   default=0.0)}

    def bodies_at(c: str, k: str) -> list[str]:
        return list(body_of_key.get((c, k), [])) + (["chassis"] if k in fixed.get(c, ()) else [])

    def full(c: str, b: str) -> str:
        return "chassis" if b == "chassis" else f"{c}:{b}"

    # ---- 1. wheel axis, 2. several points of one body, 3. lines between two points of one body
    for i, inf in info.items():
        if inf["spin"] and inf["spin"].startswith("drive:"):
            out[i] = {"body": "chassis", "reason": f"on the spin axis of the {inf['spin'][6:]} wheel but reaching "
                                                   "inboard of the upright (a driveshaft or spool: the drive line, "
                                                   "chassis side)", "rule": "drive"}
            continue
        if inf["spin"]:
            out[i] = {"body": f"{inf['spin']}:upright", "reason": f"on the spin axis of the {inf['spin']} wheel (hub, "
                                                                  "bearing, disc, rim or tyre)", "rule": "spin"}
            continue
        H = inf["hosted"]
        by_c: dict[str, set[str]] = {}
        for (c, k) in H:
            by_c.setdefault(c, set()).add(k)
        best = None
        for c, ks in by_c.items():
            if len(ks) < 2:
                continue
            for b, bk in bodies.get(c, {}).items():
                if b in TWO_FORCE:
                    continue
                n = len(ks & set(bk))
                moving = ks & set(bk) - set(fixed.get(c, ()))
                if n >= 2 and moving and (best is None or (n, -len(bk)) > best[0]):
                    best = ((n, -len(bk)), c, b, sorted(ks & set(bk)))
        if best is not None:
            _, c, b, ks = best
            out[i] = {"body": f"{c}:{b}", "reason": f"carries {', '.join(ks)} of the {c} {b.replace('_', ' ')}",
                      "rule": "hosts"}
            continue
        for a, b2, _, cover, cs in sorted(inf["lines"], key=lambda r: -r[3]):
            ca, ka = a.split(":")
            cb, kb = b2.split(":")
            if ca != cb:                                     # across the car: the steering rack
                if {ka, kb} == {"TRI"}:
                    solid = not any(c_.hole for c_ in cs.faces)
                    c0 = "FL" if ca.startswith("F") else "RL"
                    out[i] = ({"body": f"{c0}:rack", "reason": "the rack bar between the inner tie-rod joints",
                               "rule": "rack"} if solid else
                              {"body": "chassis", "reason": "the steering rack housing", "rule": "rack"})
                    break
                continue
            c = ca
            common = [b for b in bodies.get(c, {}) if ka in bodies[c][b] and kb in bodies[c][b]]
            fx = set(fixed.get(c, ()))
            if ka in fx and kb in fx:
                mov = [b for b in common if b not in TWO_FORCE]
                hollow = any(c_.hole for c_ in cs.faces) and F.sleeve[i]
                if hollow and mov:
                    out[i] = {"body": f"{c}:{mov[0]}", "reason": f"a bush on the {ka}-{kb} pivot axis of the {c} "
                                                                 f"{mov[0].replace('_', ' ')}", "rule": "bush"}
                else:
                    out[i] = {"body": "chassis", "reason": f"a pin or bracket on the {ka}-{kb} pivot axis (fixed)",
                              "rule": "pivot"}
                break
            if {ka, kb} == {"RD", "DC"} and "damper" in common:
                o, d = cs.oc, cs.d
                pr, pd = np.asarray(points[c]["RD"], float), np.asarray(points[c]["DC"], float)
                tr_, td = float((pr - o) @ d), float((pd - o) @ d)
                mid = 0.5 * (cs.t0 + cs.t1)
                if abs(mid - 0.5 * (tr_ + td)) <= 0.12 * abs(tr_ - td) or cover >= 0.85:
                    b = "damper"
                    why = "spans both damper eyes (spring)"
                elif abs(mid - td) < abs(mid - tr_) and "damper_body" in common:
                    b, why = "damper_body", "on the damper line, nearer the chassis eye (body)"
                elif "damper_shaft" in common:
                    b, why = "damper_shaft", "on the damper line, nearer the moving eye (shaft)"
                else:
                    b, why = "damper", "on the damper line"
                out[i] = {"body": f"{c}:{b}", "reason": f"{why} of the {c} coil-over", "rule": "line"}
                break
            own = [b for b in common if b not in ("damper_body", "damper_shaft")]
            if own:
                # prefer a two-force link (a rod between its own two ends), else the larger body
                own.sort(key=lambda b: (b not in TWO_FORCE, -len(bodies[c][b])))
                out[i] = {"body": f"{c}:{own[0]}", "reason": f"a tube or rod on the line {ka}-{kb} of the {c} "
                                                             f"{own[0].replace('_', ' ')}", "rule": "line"}
                break
    # ---- 4. parts on one point: housings, then balls, then pins, then brackets
    def decided_hosts(c: str, k: str) -> list[tuple[int, float]]:
        return [(j, info[j]["hosted"][(c, k)]) for j in out if (c, k) in info[j]["hosted"]]

    single = {i: inf for i, inf in info.items() if i not in out and inf["hosted"]}

    def kind(i: int) -> str:
        if info[i]["ball"] > 0 and any(v == 0.0 for v in info[i]["hosted"].values()):
            return "ball"
        if F.pin[i]:
            return "pin"
        if F.sleeve[i]:
            return "sleeve"
        return "other"

    order = sorted(single, key=lambda i: {"sleeve": 0, "ball": 1, "pin": 2, "other": 3}[kind(i)])
    for i in order:
        H = info[i]["hosted"]
        (c, k), r_here = sorted(H.items(), key=lambda kv: kv[0])[0]
        cands = bodies_at(c, k)
        if not cands:
            continue
        kd = kind(i)
        ball_r = 0.0
        for j in single:
            if info[j]["ball"] and (c, k) in info[j]["hosted"] and info[j]["hosted"][(c, k)] == 0.0:
                ball_r = max(ball_r, info[j]["ball"])
        hosts = decided_hosts(c, k)
        non_link = [b for b in cands if b not in TWO_FORCE]
        pick, why = None, ""
        if kd == "sleeve" and k in fixed.get(c, ()):
            mov = [b for b in non_link if b != "chassis"]
            if mov:
                pick, why = mov[0], f"a bush at {k}, pressed into the moving member"
        elif kd == "sleeve" and ball_r and r_here >= ball_r - 1e-9:
            clevis = {out[j]["body"] for j, r in hosts if 0 < r < ball_r}
            rest = [b for b in non_link if full(c, b) not in clevis and b != "chassis"]
            if rest:
                pick, why = rest[0], f"the bearing housing at {k} (its bore fits the ball)"
        if pick is None and kd == "ball":
            fit = sorted((r, out[j]["body"]) for j, r in hosts if r >= info[i]["ball"] - 1e-9)
            if fit:
                out[i] = {"body": fit[0][1], "reason": f"the bearing ball at {k}, in the housing whose bore fits it",
                          "rule": "ball"}
                continue
            linkb = [b for b in cands if b in TWO_FORCE]
            if linkb:
                pick, why = linkb[0], f"the ball of the rod end at {k}"
        if pick is None and kd == "pin":
            rp = min((c_.r for cs in coax_of.get(i, []) for c_ in cs.faces), default=0.0)
            match = [out[j]["body"] for j, r in hosts if r > 0 and abs(r - rp) * s < 0.05 and info[j]["ball"] == 0.0]
            if match:
                out[i] = {"body": match[0], "reason": f"the bolt at {k}, in the lugs it fits", "rule": "pin"}
                continue
            if "chassis" in cands:
                pick, why = "chassis", f"the bolt at {k} (a chassis point)"
        if pick is None:
            if "chassis" in cands and not (k == "TRI" and any(b == "rack" for b in cands)):
                pick, why = "chassis", f"a bracket at {k} (a chassis point)"
            elif non_link:
                rest = [b for b in non_link if b != "chassis"]
                if rest:
                    pick, why = rest[0], f"a bracket or lug at {k} of the {rest[0].replace('_', ' ')}"
        if pick is not None:
            out[i] = {"body": full(c, pick), "reason": why, "rule": "single"}
    return out
