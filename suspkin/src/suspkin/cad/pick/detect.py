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
   axes, similar radii) are the wheels. Wheel centre: the tyre torus centre, or the mid-plane of a filleted tyre's
   two shoulder tori, cross-checked with the rim barrel's or tread's mid-plane (never a thin disc); spin axis point:
   the hub bearing's mid-plane (the ring that sits in the upright's bore).
3. **Joints**: sphere centres (clustered across parts: the ball and its race) and bush/bore pivots (holes on axes that
   carry no ball). A part *hosts* a joint when a sphere of it has that centre or a coaxial set of it has its axis
   through the joint. Two joints are *linked* by a tube, rod, damper body or spring whose axis runs through both.
4. **Members** per wheel, from the links and hosts: the upright (the part with the hub bearing bore that hosts ball
   joints), the two wishbones (two inboard pivots linked to one upright ball joint), the tie rod or toe link (an
   upright joint linked to an inboard joint), the rocker (a part with a pivot bore hosting two or more eyes), the push
   or pullrod (a rocker eye linked to an arm or the upright) and the coil-over (another rocker eye linked to a
   chassis joint).
5. **Frame**: lateral from the left and right wheel centres, forward from the axles, up from the extent of the
   non-wheel parts and the CAD axis convention; the front axle is the one whose tie rods meet a steering rack. The
   frame is a proposal too (``FrameProposal``); ``label`` names the keys for any frame the user confirms: front/rear
   pivots by x, lower/upper by z, RA1 behind RA2, pushrod when the rocker is above its outer end.
6. **Confidence** from the evidence: a role guessed by elimination (a corner whose members were not all found) is
   low; every proposal is cross-checked against the mirrored corner and lowered when the two disagree. A wrong
   point or label must never be high: it is exact, or lower with the reason, or reported missing.

``detect`` needs OpenCascade (it runs where the ``Assembly`` lives: the STEP worker process). ``label`` and the
result classes are plain data.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.cad.pick.snap import SnapResult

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
WC_AGREE_MM = 1.0           # two wheel-centre features agree within this
SNAP_DEG = 0.05             # a frame this close to the CAD axes is given as axis codes (0.05 deg: 1.3 mm over 1.5 m)
JOINT_RADIUS_MM = (3.0, 40.0)
BORE_RADIUS_MM = (2.5, 45.0)
BORE_LENGTH_MM = (4.0, 160.0)
WHEEL_RADIUS_MM = 60.0
HOST_MARGIN_MM = 12.0

CONF_ORDER = {"high": 0, "medium": 1, "low": 2}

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
    for f in asm.faces:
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
    return Features(cyls, coax, groups, sph, tori, lo, hi, names, sleeve, pin, n_cyl, float(scale))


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
    thin = [g for g in groups if 100.0 <= max(c.r for c in g.faces) * s <= 320.0 and g not in barrels]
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
        oc, d = cl[0][0], cl[0][1]
        k = len(cands)
        wc, tyre_r, rim_r, nn = _wheel_centre(F, asm, cl, k)
        holes = [g for x in cl if isinstance(x[4], CoaxSet) for g in x[4].groups
                 if g.hole and 10.0 <= g.r_min * s <= 70.0 and g.length * s <= 120.0]
        centre = _feature_point(wc[0][2]) if wc else (holes[0].mid if holes else oc)
        # the spin axis point: the wheel bearing (a ring whose outside fits a bore of another part on the axis, the
        # upright's hub bore), else that bore; a ring that fits nothing (a driveshaft's joint, a spacer) is medium
        all_holes = [g for x in cl if isinstance(x[4], CoaxSet) for g in x[4].groups if g.hole]

        def fits(g: Group) -> bool:
            outer = max((c.r for c in g.faces if not c.hole), default=None)
            return outer is not None and any(h.inst != g.inst and abs(h.r_min - outer) * s < 0.05 for h in all_holes)

        def housing(g: Group) -> bool:          # a bore that a ring on the axis fits into
            return any(h.inst != g.inst and abs(max((c.r for c in h.faces if not c.hole), default=-1.0) - g.r_min)
                       * s < 0.05 for h in all_holes)

        sp = []
        for g in sorted(holes, key=lambda g: (not (F.sleeve[g.inst] and fits(g)), not housing(g),
                                              not F.sleeve[g.inst], abs(float((g.mid - centre) @ d)) < 5.0 / s,
                                              g.r_min)):
            if np.linalg.norm(g.mid - centre) * s < 5.0:
                continue
            ring = F.sleeve[g.inst]
            fit = fits(g) if ring else housing(g)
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
        cands.append(Wheel(k, oc, d, r_max, {x[3] for x in cl}, wc, sp, centre, tyre_r, rim_r,
                           any(c[0] in ("high", "medium") for c in wc), nn))
    chosen, axles, why = _select_wheels(cands, s)
    notes += why
    for k, w in enumerate(chosen):            # the chosen wheels are numbered 0.. in their order (axles: 0-1, 2-3)
        notes += [n.replace(f"wheel {w.id + 1}:", f"wheel {k + 1}:") for n in w.notes]
        w.id = k
        if not w.wc:
            notes.append(f"wheel {k + 1}: no tyre torus or rim barrel on the spin axis; wheel centre not found")
    return chosen, notes, axles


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
    for w in kept:
        if best is not None and w not in best[1] and w.r_max * s >= WHEEL_RADIUS_MM:
            notes.append(f"a round part of {w.r_max * s:.0f} mm radius on its own axis (not one of the four wheels: a "
                         "steering wheel, a spool, a sprocket?) is ignored")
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


def _feature_point(f: Any) -> np.ndarray:
    if isinstance(f, Pair):
        if f.ea is not None:
            return 0.5 * (_cyl_end(f.a, f.ea) + _cyl_end(f.b, f.eb))
        return 0.5 * (_feature_point(f.a) + _feature_point(f.b))
    if isinstance(f, Tor):
        return f.centre
    if isinstance(f, Cyl):
        return f.oc + 0.5 * (f.t0 + f.t1) * f.d
    if isinstance(f, Group):
        return f.mid
    if isinstance(f, Sph):
        return f.centre
    raise TypeError(type(f))


def _nm(asm: Any, inst: int) -> str:
    return f"'{asm.instances[inst].display_name}'"


def _joints(F: Features, wheels: list[Wheel]) -> list[Joint]:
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
            out.append(Joint(len(out), "sphere", x.centre, x.r, x.inst, list(x.faces), {x.inst}, what="sphere"))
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
            if np.any(dist < tol):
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
    return out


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


def _member_roles(F: Features, asm: Any, J: list[Joint], links: Mapping, w: Wheel, mine: list[int],
                  car_centre: np.ndarray) -> Roles:
    s = F.scale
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
    if best_up is not None:
        up_parts = {best_up[0]}
        uj = [k for k in sph if best_up[0] in J[k].hosts]
        notes.append(f"upright: part {_nm(asm, best_up[0])} carries the hub bearing bore and {len(uj)} ball joints")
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
                if score >= 2:
                    arms.append({"bj": b, "pivots": (i, k), "score": score, "evidence": ev,
                                 "parts": sorted(set(_evidence_parts(links, i, b) + _evidence_parts(links, k, b)))})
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
    # ---- rocker: a part with a pivot bore (no ball on its axis) hosting two or more other joints
    rocker = None
    piv = [k for k in mine if J[k].kind == "pivot" and k not in arm_joints]
    best = None
    for k in piv:
        for part in J[k].carriers():
            if part in up_parts:
                continue
            eyes = [e for e in mine if e != k and e not in arm_joints and e not in uj and part in J[e].carriers()
                    and _line_dist(J[e].point[None, :], J[k].group.oc, J[k].group.d)[0][0] > TOL_LINE_MM / s]
            if len(eyes) < 2:
                continue
            # the pivot: the bore the most other parts (bolt, brackets, bearings) sit on, then the longest bore of
            # the part; an eye bore whose ball is missing hosts nothing else
            own = [g.length for g in [J[k].group] + [h for _, h in J[k].alts]
                   if isinstance(g, Group) and g.inst == part]
            score = (len(eyes), len(J[k].carriers() - {part}), max(own, default=0.0))
            if best is None or score > best[3]:
                best = (k, part, eyes, score)
    if best is not None:
        k, part, eyes, _ = best
        own = [g for g in [J[k].group] + [h for _, h in J[k].alts] if isinstance(g, Group) and g.inst == part]
        rocker = {"pivot": k, "part": part, "eyes": eyes, "group": max(own, key=lambda g: g.length) if own else
                  J[k].group,
                  "evidence": [f"part {_nm(asm, part)} has a pivot bore and {len(eyes)} eyes"]}
    # ---- links out of the upright, the rocker and the arms
    used = set(arm_joints) | ({rocker["pivot"]} if rocker else set())

    def link_parts(i: int, k: int) -> list[int]:
        return _evidence_parts(links, i, k)

    rod = damper = steer = arb = None
    eyes = list(rocker["eyes"]) if rocker else []
    # push/pullrod: a rocker eye linked to a joint on an arm or the upright
    best_rod = None
    for e in eyes:
        for o in adj.get(e, ()):
            if o not in mine or o in eyes or (rocker and o == rocker["pivot"]) or not link_parts(e, o):
                continue
            att, d_att = _attach(P, o, chosen, uj, J, up_parts, s)
            if att is None:
                continue
            cand = (d_att, e, o, att)
            if best_rod is None or cand < best_rod:
                best_rod = cand
    if best_rod is not None:
        _, e, o, att = best_rod
        rod = {"inner": e, "outer": o, "attach": att, "parts": link_parts(e, o)}
        used |= {e, o}
    # coil-over: another rocker eye linked to a joint that is on no moving member
    for e in eyes:
        if rod and e == rod["inner"]:
            continue
        for o in adj.get(e, ()):
            if o in mine and o not in used and o not in eyes and o not in uj and link_parts(e, o):
                if damper is None or len(link_parts(e, o)) > len(damper["parts"]):
                    damper = {"moving": e, "chassis": o, "on": "rocker", "parts": link_parts(e, o)}
    if damper is not None:
        used |= {damper["moving"], damper["chassis"]}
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
    if rack_axle is not None:
        front, rear = list(rack_axle), list(B if rack_axle == A else A)
        ev.append("front: the axle whose tie rods meet a steering rack (a cylinder on the line through both inner "
                  "tie-rod joints)")
        f_conf = "high"
    else:
        front, rear = list(A), list(B)
        ev.append("front: no steering rack found between either axle's tie rods; the front axle is a guess")
        f_conf = "low"
    fwd = 0.5 * (C[front[0]] + C[front[1]]) - 0.5 * (C[rear[0]] + C[rear[1]])
    conf = min((up_conf, f_conf), key=lambda c: -CONF_ORDER[c])
    return frame_from_vectors(fwd, up, front, rear, conf, ev)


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


def _snap_joint(asm: Any, j: Joint) -> SnapResult:
    from suspkin.cad.pick.snap import snap
    if j.kind == "sphere":
        return snap(asm, j.faces[0], "sphere_centre")
    if j.pair is not None:
        return _snap_feature(asm, j.pair, "midpoint")
    return snap(asm, j.group.face.face, "cylinder_axis_mid")


def _snap_feature(asm: Any, f: Any, mode: str, end: str | None = None) -> SnapResult:
    from suspkin.cad.pick.snap import midpoint, snap
    if isinstance(f, Pair):
        if f.ea is not None:
            return midpoint(snap(asm, f.a.face, "cylinder_axis_at", end=f.ea),
                            snap(asm, f.b.face, "cylinder_axis_at", end=f.eb))
        return midpoint(_snap_feature(asm, f.a, mode), _snap_feature(asm, f.b, mode))
    if isinstance(f, Tor):
        return snap(asm, f.face, "torus_centre")
    if isinstance(f, Sph):
        return snap(asm, f.faces[0], "sphere_centre")
    face = f.face.face if isinstance(f, Group) else f.face
    return snap(asm, face, mode, end=end)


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
    centre = np.mean([w.centre for w in wheels], axis=0) if wheels else np.zeros(3)
    prog(0.45, "finding the joints")
    J = _joints(F, wheels)
    links = _links(F, J, notes)
    prog(0.6, "recognising the members of each corner")
    roles: dict[int, Roles] = {}
    if wheels:
        near = _corner_of_joints(wheels, axles, J)
        for w in wheels:
            mine = [j.id for j in J if near[j.id] == w.id]
            roles[w.id] = _member_roles(F, asm, J, links, w, mine, centre)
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
    for w in wheels:
        for k, (_, mode, f, _) in enumerate(w.wc):
            snaps[f"w{w.id}.wc{k}"] = _snap_feature(asm, f, mode)
        for k, (_, mode, f, _) in enumerate(w.sp):
            snaps[f"w{w.id}.sp{k}"] = _snap_feature(asm, f, mode)
    for r in roles.values():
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
                     [tuple(a) for a in axles] if axles else None)


# ================================================================================================= labelling

CORNERS = ("FL", "FR", "RL", "RR")


def _hint(name: str, role: str) -> bool:
    return bool(re.search(NAME_HINTS[role], name.lower().replace("\\", "/")))


def label(det: Detection, frame: FrameProposal | None = None) -> dict[str, Any]:
    """Name every proposal for a frame (default: the proposed one). Returns {corners: {FL: {proposals: {key:
    Proposal}, missing: {key: reason}, topology: block, notes}}, wheel_of: {corner: wheel id}, notes}. Plain data:
    no OpenCascade."""
    fr = frame or det.frame
    out: dict[str, Any] = {"corners": {}, "wheel_of": {}, "notes": list(det.notes)}
    if fr is None:
        return out
    C = {w.id: w.centre for w in det.wheels}
    mid = np.mean(list(C.values()), axis=0)
    for wid, r in det.roles.items():
        w = det.wheels[wid]
        front = wid in fr.front if fr.front else float((w.centre - mid) @ fr.forward) > 0
        left = float((w.centre - mid) @ fr.left) > 0
        corner = ("F" if front else "R") + ("L" if left else "R")
        out["wheel_of"][corner] = wid
        out["corners"][corner] = _label_corner(det, r, fr, corner)
    _mirror_check(det, out, fr)
    return out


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
        for key in set(a["proposals"]) | set(b["proposals"]):
            pl, pr = a["proposals"].get(key), b["proposals"].get(key)
            if pl is None or pr is None:
                one, other = (pl, R) if pl is not None else (pr, L)
                _lower(one, "medium", f"not cross-checked: {key} of the {other} corner was not found")
                continue
            q = pr.point - 2.0 * (float(pr.point @ fr.left) - yc) * fr.left
            gap = float(np.linalg.norm(pl.point - q)) * s
            if gap > MIRROR_TOL_MM:
                for p, o in ((pl, R), (pr, L)):
                    _lower(p, "low", f"the mirror image of {key} of the {o} corner is {gap:.1f} mm away: check "
                                     "both (an asymmetric car, or one of them is wrong)")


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


def _label_corner(det: Detection, r: Roles, fr: FrameProposal, corner: str) -> dict[str, Any]:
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
        p = Proposal(key, corner, sn, conf, e, list(j.faces), j.inst, joint=k)
        p.alternatives = _own_alts(det, key, corner, k)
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
        inst = f.inst
        def ffaces(ff: Any) -> list[int]:
            if isinstance(ff, Pair):
                return ffaces(ff.a) + ffaces(ff.b)
            return [ff.face] if isinstance(ff, (Tor, Cyl)) else [ff.face.face]

        p = Proposal(key, corner, det.snaps[f"w{w.id}.{tag}{i0}"], row[0], [row[3] + ", exact"], ffaces(f), inst)
        for i, rr in got[1:4]:
            ff = rr[2]
            p.alternatives.append(Proposal(key, corner, det.snaps[f"w{w.id}.{tag}{i}"], "low", [rr[3] + ", exact"],
                                           ffaces(ff), ff.inst))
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
        c_tr = "high" if r.steer.get("two_ball") else "medium"
        e_tr = [] if r.steer.get("two_ball") else ["not a ball or rod end at both ends: check it is the tie rod"]
        put("TRO", r.steer["outer"], c_tr, ["outer end of the tie rod (a link from the upright to an inboard "
                                            "joint)"] + e_tr, cap=guess)
        put("TRI", r.steer["inner"], c_tr, ["inner end of the tie rod" + (", on the steering rack" if rack else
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
    if r.rocker is not None:
        k = r.rocker["pivot"]
        a, b = det.snaps.get(f"j{k}.start"), det.snaps.get(f"j{k}.end")
        if a is not None and b is not None and a.ok and b.ok:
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
        put("RD", r.damper["moving"], c_d, ["damper end on the " + ("rocker" if on == "rocker" else
                                                                     arm_of.get(on, on) + " wishbone")], cap=guess)
        put("DC", r.damper["chassis"], c_d, ["damper chassis end (the coil-over's body and spring run from it to "
                                             "the rocker)"], cap=guess)
    # ---- topology block
    steering = {"type": "rack", "axis": [0, 1, 0]} if rack else {"type": "fixed_toe_link"}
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
