"""Clearance envelope file and the scene of primitives attached to a solved pose.

Envelope file (``schema: suspkin.envelope/1``, ``docs/clearance_format.md``): link diameters per link type, rod-end
spheres, the rim inner envelope, an optional caliper box fixed to the upright, optional chassis boxes and meshes,
required clearances and the pair list. Every default below is a stated **assumption** (no ULM019 drawing of the
links, rim or caliper was available); the report echoes them.

Attachment (s02 "Symbols and reference frame"): every moving primitive is rebuilt from the solved points of its
body at each pose. Links are capsules between their two solved end points. The rim and the caliper belong to the
wheel/upright. The upright frame is built from upright points only, so it is a rigid body frame:

    origin C = WC,   ŷ_u = a = (SP − WC)/|SP − WC| · spin_sign (outboard, s01),
    ẑ_u = (u − (u·a) a)/|·|, u = (UBJ − LBJ)/|UBJ − LBJ| (steering axis, s02 L → U),   x̂_u = ŷ_u × ẑ_u.

At design with zero toe x̂_u ≈ forward, ŷ_u outboard and ẑ_u ≈ up. The rim is a solid of revolution about the spin
axis C + t a; the caliper box is given in upright-frame coordinates (mm from C along x̂_u, ŷ_u, ẑ_u).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.clearance.geometry import Box, Capsule, Mesh, Revolved, Sphere, read_stl
from suspkin.model.corner import CornerModel

from suspkin.library import default as _library_default, preset as _library_preset

Arr = NDArray[np.float64]

SCHEMA = "suspkin.envelope/1"

#: ASSUMPTIONS from the options library (suspkin/library/defaults.yaml ``clearance`` and rims.yaml): capsule
#: diameters per link type (mm), the rod-end sphere, and the generic rim envelope named by ``clearance.rim_preset``
#: (default: the generic 13 in FS envelope). Replace the rim with the drawing (``rim:`` in the envelope file).
_CL = _library_default("clearance")
DEFAULT_DIAMETERS: dict[str, float | None] = {k: (None if v is None else float(v))
                                              for k, v in _CL["diameters_mm"].items()}
DEFAULT_ROD_END = {"diameter": float(_CL["rod_end"]["diameter_mm"]), "points": list(_CL["rod_end"]["points"])}
DEFAULT_RIM_PRESET = str(_CL["rim_preset"])
DEFAULT_RIM = {k: float(v) for k, v in _library_preset("rims", DEFAULT_RIM_PRESET)["rim"].items()}

#: Body of each point: which rigid body carries it (for adjacency rules).
POINT_BODY = {"LF": "chassis", "LR": "chassis", "UF": "chassis", "UR": "chassis", "DC": "chassis", "RA1": "chassis",
              "RA2": "chassis", "LBJ": "upright", "UBJ": "upright", "TRO": "upright", "WC": "upright",
              "SP": "upright", "CP": "upright", "TRI": "rack", "PI": "rocker", "RD": "rocker"}


class EnvelopeError(ValueError):
    """The envelope file is invalid (user-facing boundary)."""


@dataclass
class ChassisItem:
    """A body-fixed chassis primitive: a box (reference frame) or a mesh."""

    name: str
    primitive: Box | Mesh


@dataclass
class Envelope:
    """Parsed envelope (all lengths mm). ``rim_profile`` is the (t, r) inner profile relative to the wheel centre
    along the outboard spin axis (t > 0 outboard)."""

    name: str = "default envelope"
    diameters: dict[str, float | None] = field(default_factory=lambda: dict(DEFAULT_DIAMETERS))
    rod_end_diameter: float | None = DEFAULT_ROD_END["diameter"]  # type: ignore[assignment]
    rod_end_points: list[str] = field(default_factory=lambda: list(DEFAULT_ROD_END["points"]))  # type: ignore
    rim_profile: Arr | None = None
    rim_params: dict[str, float] = field(default_factory=lambda: dict(DEFAULT_RIM))
    caliper: dict[str, Arr] | None = None
    chassis: list[ChassisItem] = field(default_factory=list)
    required: dict[str, float] = field(default_factory=lambda: {"default": 0.0})
    pairs: list[tuple[str, str]] | None = None
    ignore: list[tuple[str, str]] = field(default_factory=list)
    trim_mm: float = 30.0
    sweep: dict[str, list[float]] = field(default_factory=dict)
    assumptions: list[str] = field(default_factory=list)
    source: str = "<defaults>"
    #: where the rim comes from: 'default' (not given: resolved from the corner's wheel spec by ``resolve_rim``),
    #: 'envelope' (the envelope file's rim), 'none' (rim: null), 'wheel spec: ...', or 'missing' (no wheel spec)
    rim_source: str = "default"

    def required_for(self, pair: str, a: str, b: str) -> float:
        """Required clearance of a pair: exact pair name, then either member, then ``default`` (mm)."""
        for k in (pair, f"{b}~{a}", a, b):
            if k in self.required:
                return float(self.required[k])
        return float(self.required.get("default", 0.0))


def _rim_preset(rim: Mapping[str, Any]) -> dict[str, Any]:
    """Rim parameters of a library preset ``{preset: name, ...overrides}`` (rims.yaml); EnvelopeError if unknown."""
    try:
        base = dict(_library_preset("rims", str(rim["preset"]))["rim"])
    except Exception as exc:  # noqa: BLE001 - unknown preset name in a user file
        raise EnvelopeError(f"rim preset {rim['preset']!r} is not in the rims library ({exc})") from None
    base.update({k: v for k, v in rim.items() if k != "preset"})
    return base


def resolve_rim(env: Envelope, hp: Any) -> Envelope:
    """The envelope with its rim taken from the car (docs/clearance_format.md, parity phase; review general #1):

    * an envelope file that names a rim (``rim:`` parameters, profile or ``{preset: ...}``) or ``rim: null`` keeps it;
    * otherwise the corner's own wheel spec (``wheel.rim_preset``: a rims.yaml preset, or ``wheel.rim``: parameters,
      profile or preset) gives the rim;
    * otherwise there is **no rim** in the scene (never a silent generic rim): ``rim_source`` is 'missing' and the
      assumptions say that clearance to the rim cannot be checked. ``hp``: CornerHardpoints (or None)."""
    import copy as _copy
    if env.rim_source != "default":
        return env
    spec = dict(getattr(hp, "wheel_spec", None) or {})
    out = _copy.copy(env)
    out.assumptions = list(env.assumptions)
    rim = spec.get("rim")
    if rim is None and spec.get("rim_preset") is not None:
        rim = {"preset": spec["rim_preset"]}
    if rim is None:
        out.rim_profile = None
        out.rim_source = "missing"
        out.assumptions = [a for a in out.assumptions if not a.startswith("rim inner envelope")]
        out.assumptions.append("NO RIM: the corner has no wheel spec (wheel.rim_preset or wheel.rim in the hardpoint "
                               "file) and the envelope names no rim, so clearance to the rim is NOT checked")
        return out
    sub = envelope_from_dict({"schema": SCHEMA, "rim": rim}, ".", "wheel spec")
    out.rim_profile, out.rim_params = sub.rim_profile, sub.rim_params
    if isinstance(rim, Mapping) and "preset" in rim:
        label = f"preset {rim['preset']}: {_library_preset('rims', str(rim['preset'])).get('label', '')}"
    else:
        label = "rim parameters"
    out.rim_source = f"wheel spec: {label}"
    out.assumptions = [a for a in out.assumptions if not a.startswith("rim inner envelope")]
    rp = out.rim_params
    detail = (f": barrel r {rp['barrel_radius']:g}, bead seat/flange r {rp['flange_radius']:g}, width "
              f"{rp['width']:g} between bead seats, offset {rp.get('offset', 0.0):+g} mm" if "barrel_radius" in rp
              else ": explicit profile")
    out.assumptions.append(f"rim inner envelope from the corner's wheel spec ({label}){detail}")
    return out


def rim_profile(p: Mapping[str, float]) -> Arr:
    """Inner (t, r) profile of a rim from its parameters (see ``DEFAULT_RIM``), t from the wheel centre along the
    outboard spin axis."""
    w, fw, bs, tp = (float(p[k]) for k in ("width", "flange_width", "bead_seat_width", "taper"))
    rb, rf, off = float(p["barrel_radius"]), float(p["flange_radius"]), float(p.get("offset", 0.0))
    if not (rb > 0 and rf >= rb and w > 2 * (bs + tp) and fw >= 0):
        raise EnvelopeError("rim: need barrel_radius > 0, flange_radius >= barrel_radius and width > "
                            "2 (bead_seat_width + taper)")
    h = w / 2.0
    pts = [(-h - fw, rf), (-h + bs, rf), (-h + bs + tp, rb), (h - bs - tp, rb), (h - bs, rf), (h + fw, rf)]
    return np.array([(t + off, r) for t, r in pts])


def _num(v: Any, where: str, minimum: float | None = None) -> float:
    """A finite number (mm), optionally >= ``minimum``; EnvelopeError otherwise (review phase 3 #6)."""
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise EnvelopeError(f"{where}: must be a number, got {v!r}") from exc
    if not np.isfinite(x) or (minimum is not None and x < minimum):
        raise EnvelopeError(f"{where}: must be a finite number" + (f" >= {minimum:g}" if minimum is not None else "")
                            + f", got {v!r}")
    return x


def _vec(v: Any, n: int, where: str) -> Arr:
    try:
        a = np.asarray(v, float).reshape(-1)
    except (TypeError, ValueError) as exc:
        raise EnvelopeError(f"{where}: must be {n} numbers") from exc
    if a.size != n or not np.all(np.isfinite(a)):
        raise EnvelopeError(f"{where}: must be {n} finite numbers")
    return a


def _axes(v: Any, where: str) -> Arr:
    if v is None:
        return np.eye(3)
    R = _vec(v, 9, where).reshape(3, 3)
    if not np.allclose(R @ R.T, np.eye(3), atol=1e-6) or np.linalg.det(R) < 0:
        raise EnvelopeError(f"{where}: rows must be orthonormal and right-handed")
    return R


def envelope_from_dict(doc: Mapping[str, Any] | None, base_dir: str | Path = ".", source: str = "<dict>") -> Envelope:
    """Build an ``Envelope`` from a parsed YAML mapping; None gives the defaults. Raises ``EnvelopeError``."""
    env = Envelope(source=source)
    if doc is None:
        env.rim_profile = rim_profile(env.rim_params)
        env.assumptions = default_assumptions(env)
        return env
    if not isinstance(doc, Mapping) or doc.get("schema") != SCHEMA:
        raise EnvelopeError(f"{source}: schema must be '{SCHEMA}'")
    env.name = str(doc.get("name", Path(source).stem))
    for k, v in (doc.get("links") or {}).items():
        if k not in DEFAULT_DIAMETERS:
            raise EnvelopeError(f"links.{k}: unknown link type (known: {sorted(DEFAULT_DIAMETERS)})")
        if v is not None and not (_num(v, f"links.{k}") > 0):
            raise EnvelopeError(f"links.{k}: diameter must be > 0 (or null to skip the link)")
        env.diameters[k] = None if v is None else float(v)
    re_ = doc.get("rod_ends", {})
    if re_ is None:
        env.rod_end_diameter = None
    else:
        if "diameter" in re_:
            env.rod_end_diameter = None if re_["diameter"] is None else _num(re_["diameter"], "rod_ends.diameter")
            if env.rod_end_diameter is not None and env.rod_end_diameter <= 0:
                raise EnvelopeError("rod_ends.diameter must be > 0 (or null to skip the rod ends)")
        env.rod_end_points = list(re_.get("points", env.rod_end_points))
    rim = doc.get("rim", {})
    if "rim" not in doc:
        env.rim_profile = rim_profile(env.rim_params)   # replaced by the corner's wheel spec (resolve_rim)
    elif rim is None:
        env.rim_profile = None
        env.rim_source = "none"
    else:
        env.rim_source = "envelope"
        if isinstance(rim, Mapping) and "preset" in rim:
            rim = _rim_preset(rim)
        if "profile" in rim:
            try:
                prof = np.asarray(rim["profile"], float)
            except (TypeError, ValueError) as exc:
                raise EnvelopeError("rim.profile: list of [t, r] (mm) pairs") from exc
            if prof.ndim != 2 or not np.all(np.isfinite(prof)) or prof.shape[1] != 2 or len(prof) < 2 or np.any(np.diff(prof[:, 0]) < 0) \
                    or np.any(prof[:, 1] <= 0):
                raise EnvelopeError("rim.profile: list of [t, r] (mm) with t non-decreasing and r > 0")
            off = _num(rim.get("offset", 0.0), "rim.offset")
            env.rim_profile = prof + np.array([off, 0.0])
            env.rim_params = {"profile": "explicit", "offset": off}  # type: ignore
        else:
            unknown = set(rim) - set(DEFAULT_RIM)
            if unknown:
                raise EnvelopeError(f"rim: unknown keys {sorted(unknown)} (known: {sorted(DEFAULT_RIM)} or profile)")
            env.rim_params.update({k: _num(v, f"rim.{k}") for k, v in rim.items()})
            env.rim_profile = rim_profile(env.rim_params)
    cal = doc.get("caliper")
    if cal is not None:
        env.caliper = {"centre": _vec(cal.get("centre"), 3, "caliper.centre"),
                       "half": _vec(cal.get("half_size"), 3, "caliper.half_size"),
                       "axes": _axes(cal.get("axes"), "caliper.axes")}
        if np.any(env.caliper["half"] <= 0):
            raise EnvelopeError("caliper.half_size must be > 0")
    for n, item in enumerate(doc.get("chassis") or []):
        env.chassis.append(_chassis_item(item, Path(base_dir), f"chassis[{n}]"))
    req = doc.get("required", {})
    if isinstance(req, (int, float)):
        req = {"default": req}
    env.required = {"default": 0.0, **{str(k): _num(v, f"required.{k}") for k, v in req.items()}}
    if doc.get("pairs") not in (None, "auto"):
        env.pairs = [tuple(map(str, p)) for p in doc["pairs"]]  # type: ignore[misc]
    env.ignore = [tuple(map(str, p)) for p in doc.get("ignore") or []]  # type: ignore[misc]
    env.trim_mm = _num(doc.get("trim_mm", env.trim_mm), "trim_mm", 0.0)
    env.sweep = {k: [float(x) for x in v] for k, v in (doc.get("sweep") or {}).items()}
    env.assumptions = [str(a) for a in doc.get("assumptions") or []] or default_assumptions(env)
    return env


def _chassis_item(item: Any, base: Path, where: str) -> ChassisItem:
    if not isinstance(item, Mapping) or "name" not in item or item.get("type") not in ("box", "mesh"):
        raise EnvelopeError(f"{where}: give name and type: box | mesh")
    if item["type"] == "box":
        half = _vec(item.get("half_size"), 3, f"{where}.half_size")
        if np.any(half <= 0):
            raise EnvelopeError(f"{where}.half_size must be > 0")
        return ChassisItem(str(item["name"]), Box(_vec(item.get("centre"), 3, f"{where}.centre"),
                                                  _axes(item.get("axes"), f"{where}.axes"), half))
    from suspkin.model.frames import UNITS

    f = base / str(item.get("file", ""))
    if not f.is_file():
        raise EnvelopeError(f"{where}.file: no such file {f}")
    units = str(item.get("units", "mm"))
    if units not in UNITS:
        raise EnvelopeError(f"{where}.units must be one of {sorted(UNITS)}")
    if f.suffix.lower() == ".stl":
        tris = read_stl(str(f), UNITS[units])
    elif f.suffix.lower() in (".step", ".stp"):
        from suspkin.cad.step import mesh_step  # optional OCP

        tris = mesh_step(str(f))
    else:
        raise EnvelopeError(f"{where}.file must be .stl, .step or .stp")
    # optional frame conversion of the mesh into the reference frame
    if "frame" in item:
        from suspkin.model.frames import frame_rotation, rotation_from_axes

        fr = item["frame"]
        R = rotation_from_axes(fr["forward"], fr["up"]) if isinstance(fr, Mapping) else frame_rotation(str(fr))
        o = np.asarray(item.get("origin_offset", [0, 0, 0]), float) * UNITS[units]
        tris = (tris - o) @ R.T
    return ChassisItem(str(item["name"]), Mesh(tris, str(item["name"])))


def load_envelope(path: str | Path | None) -> Envelope:
    """Read an envelope YAML; None gives the defaults (all assumptions)."""
    if path is None:
        return envelope_from_dict(None)
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise EnvelopeError(f"{path}: cannot read the envelope file: {exc}") from exc
    return envelope_from_dict(doc, path.parent, str(path))


def default_assumptions(env: Envelope) -> list[str]:
    """Plain-language list of the geometry assumed (echoed in reports)."""
    d = env.diameters
    out = [f"link capsule diameters (mm): wishbone {d['wishbone']}, tie rod {d['tie_rod']}, toe link "
           f"{d['toe_link']}, push/pullrod {d['pushrod']}, damper {d['damper'] or 'not checked'}"]
    if env.rod_end_diameter:
        out.append(f"rod-end bodies: {env.rod_end_diameter} mm spheres at {', '.join(env.rod_end_points)}")
    if env.rim_profile is not None:
        rp = env.rim_params
        if "barrel_radius" in rp:
            out.append(f"rim inner envelope (13 in rim assumed): barrel r {rp['barrel_radius']:g}, bead seat/flange r "
                       f"{rp['flange_radius']:g}, width {rp['width']:g} between bead seats, flanges "
                       f"{rp['flange_width']:g}, offset {rp['offset']:+g} mm from the wheel centre plane")
        else:
            out.append("rim inner envelope: explicit profile")
    out.append("caliper: " + ("box in the upright frame" if env.caliper is not None else "not modelled"))
    out.append(f"chassis: {', '.join(c.name for c in env.chassis) or 'not modelled'}")
    out.append(f"a link end carried by another link's body or inside a chassis item is trimmed by {env.trim_mm:g} mm "
               "(not against the rim or caliper)")
    return out


# ---------------------------------------------------------------------------------------------- scene

@dataclass(frozen=True)
class Item:
    """One primitive of the scene: name, primitive, carrying body, end points (links) and link type."""

    name: str
    primitive: Capsule | Sphere | Box | Revolved | Mesh
    body: str
    ends: tuple[str, ...] = ()
    kind: str = ""


def upright_frame(X: Any, spin_sign: float) -> tuple[Arr, Arr]:
    """(origin C, R) of the upright frame (module docstring); rows of R are x̂_u, ŷ_u, ẑ_u."""
    C = X.pt("WC")
    a = spin_sign * (X.pt("SP") - C)
    a = a / np.linalg.norm(a)
    u = X.pt("UBJ") - X.pt("LBJ")
    z = u - (u @ a) * a
    z = z / np.linalg.norm(z)
    return C, np.vstack([np.cross(a, z), a, z])


def _generic_links(model: CornerModel) -> list[tuple[str, str, str, str, str]]:
    """Capsules of any other corner topology from its own constraints (parity phase): every ball-ended link (tie rod,
    toe link, multilink rod), the two legs of every arm on a chassis axis (an A-arm: 'wishbone'; a trailing arm, the
    wheel carrier itself: 'arm'), the spring/damper ('damper') and the MacPherson strut SL → ST ('strut')."""
    import re as _re
    from suspkin.solver.constraints import Distance, FormL, MixedDistance, PlaneSphere
    car = set(model.upright_keys)
    out: list[tuple[str, str, str, str, str]] = []
    formL = {c.point for c in model.system.constraints if isinstance(c, FormL)}
    for c in model.system.constraints:
        if isinstance(c, Distance) and c.label not in ("upright", "carrier", "knuckle"):
            kind = "tie_rod" if "tie rod" in c.label else ("toe_link" if "toe link" in c.label else "link")
            name = _re.sub(r"[^a-z0-9]+", "_", c.label.lower()).strip("_")
            i, j = (c.j, c.i) if c.i in car else (c.i, c.j)
            out.append((name, i, j, kind, kind if kind != "link" else name))
        elif isinstance(c, PlaneSphere):
            m = _re.search(r"(\S+) revolute \((\S+) about (\S+)-(\S+)\)", c.label)
            if not m:
                continue
            tag, M, A, B = m.groups()
            carrier_arm = M in car and any(k in car for k in formL)
            kind, body = ("arm", "upright") if carrier_arm else ("wishbone", tag)
            out += [(f"{tag}_front", A, M, kind, body), (f"{tag}_rear", B, M, kind, body)]
        elif isinstance(c, MixedDistance):
            if model.topology_name == "macpherson":
                out.append(("strut", c.j, c.i, "strut", "upright"))
            else:
                out.append(("damper", c.j, c.i, "damper", "damper"))
    return out


def carrier_frame(X: Any, spin_sign: float) -> tuple[Arr, Arr]:
    """Wheel-carrier frame of any topology: as ``upright_frame`` with ẑ_u from the wheel-plane radius WC − CP (both
    carrier points, never parallel to the spin axis) instead of the steering axis, which not every topology has."""
    C = X.pt("WC")
    a = spin_sign * (X.pt("SP") - C)
    a = a / np.linalg.norm(a)
    u = C - X.pt("CP")
    z = u - (u @ a) * a
    z = z / np.linalg.norm(z)
    return C, np.vstack([np.cross(a, z), a, z])


def links_of(model: CornerModel) -> list[tuple[str, str, str, str, str]]:
    """(name, end i, end j, link type, body) of every two-force link and wishbone leg of the corner (any topology;
    the double wishbone by its point names, the others from their constraints)."""
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone":
        return _generic_links(model)
    top = model.hardpoints.topology
    out = [("lower_front", "LF", "LBJ", "wishbone", "lower_wishbone"),
           ("lower_rear", "LR", "LBJ", "wishbone", "lower_wishbone"),
           ("upper_front", "UF", "UBJ", "wishbone", "upper_wishbone"),
           ("upper_rear", "UR", "UBJ", "wishbone", "upper_wishbone")]
    tr = "tie_rod" if top.steering == "rack" else "toe_link"
    out.append((tr, "TRI", "TRO", tr, tr))
    if top.rod is not None:
        out.append((top.rod.kind, "PO", "PI", top.rod.kind, top.rod.kind))
    if top.damper_on is not None:
        out.append(("damper", "RD", "DC", "damper", "damper"))
    return out


def point_body(model: CornerModel, key: str) -> str:
    """The rigid body that carries point ``key`` (PO and RD follow the topology)."""
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone":
        if key in model.upright_keys:
            return "upright"
        if key in model.system.fixed:
            return "chassis"
        if key == "TRI":
            return "rack"
        for name, i, j, kind, body in _generic_links(model):
            if key in (i, j) and kind == "wishbone":
                return body
        return "chassis"
    top = model.hardpoints.topology
    if key == "PO" and top.rod is not None:
        return top.rod.attach
    if key == "RD" and top.damper_on is not None:
        return top.damper_on
    if key == "TRI" and top.steering != "rack":
        return "chassis"
    return POINT_BODY.get(key, "chassis")


def build_scene(model: CornerModel, q: Arr, env: Envelope) -> list[Item]:
    """Every primitive of the envelope at coordinates ``q`` (solved pose), in the reference frame. The rim is the
    car's own (``resolve_rim``: the envelope's rim, else the corner's wheel spec, else no rim), never a silent generic
    rim (review parity F7)."""
    env = resolve_rim(env, getattr(model, "hardpoints", None))
    X = model.system.state(q)
    items: list[Item] = []
    for name, i, j, kind, body in links_of(model):
        dia = env.diameters.get(kind)
        if dia:
            items.append(Item(name, Capsule(X.pt(i).copy(), X.pt(j).copy(), 0.5 * dia), body, (i, j), kind))
    if env.rod_end_diameter:
        have = {k for it in items for k in it.ends}
        for k in env.rod_end_points:
            if k in have:
                items.append(Item(f"rod_end_{k}", Sphere(X.pt(k).copy(), 0.5 * env.rod_end_diameter),
                                  point_body(model, k), (k,), "rod_end"))
    if getattr(model, "topology_name", "double_wishbone") == "double_wishbone":
        C, R = upright_frame(X, model.spin_sign)
    else:
        C, R = carrier_frame(X, model.spin_sign)
    if env.rim_profile is not None:
        items.append(Item("rim", Revolved(C, R[1], np.asarray(env.rim_profile, float)), "upright", (), "rim"))
    if env.caliper is not None:
        cal = env.caliper
        items.append(Item("caliper", Box(C + R.T @ cal["centre"], cal["axes"] @ R, cal["half"]), "upright", (),
                          "caliper"))
    for c in env.chassis:
        items.append(Item(c.name, c.primitive, "chassis", (), "chassis"))
    return items


@dataclass(frozen=True)
class Pair:
    """A checked pair: names, and the trim (mm) applied to the core of each capsule at an attached end."""

    a: str
    b: str
    trim_a: tuple[tuple[str, float], ...] = ()
    trim_b: tuple[tuple[str, float], ...] = ()

    @property
    def name(self) -> str:
        return f"{self.a}~{self.b}"


def _end_trims(link: Item, other: Item, model: CornerModel, trim: float) -> tuple[tuple[str, float], ...]:
    """Ends of ``link`` carried by ``other``'s body (a pushrod end on its wishbone, a chassis pickup inside a
    chassis box): trimmed. Never against the rim or the caliper: those are not structural attachments of a link,
    so a link end inside the wheel is checked over its full length."""
    if link.kind in ("rod_end", "rim", "caliper", "chassis") or not link.ends or other.kind in ("rim", "caliper"):
        return ()
    return tuple((e, trim) for e in link.ends if point_body(model, e) == other.body)


def auto_pairs(model: CornerModel, items: Sequence[Item], env: Envelope) -> list[Pair]:
    """Default pair list (``docs/clearance_format.md``): every link and rod end against the rim, the caliper and
    the chassis items, and every two links that share no end point. A link end carried by the other primitive's
    body (pushrod end PO on its wishbone, a chassis pickup inside a chassis box) is trimmed by ``trim_mm``; a rod
    end on the other primitive's body, rim–caliper and chassis–chassis are skipped."""
    by = {it.name: it for it in items}
    ign = {frozenset(p) for p in env.ignore}
    out: list[Pair] = []
    if env.pairs is not None:
        cand = [(a, b) for a, b in env.pairs]
        for a, b in cand:
            if a not in by or b not in by:
                raise EnvelopeError(f"pairs: {a}~{b}: unknown primitive (known: {sorted(by)})")
    else:
        moving = [it for it in items if it.kind not in ("rim", "caliper", "chassis")]
        fixed = [it for it in items if it.kind in ("rim", "caliper", "chassis")]
        cand = []
        for n, a in enumerate(moving):
            for b in moving[n + 1:]:
                if a.kind == "rod_end" and b.kind == "rod_end":
                    continue
                if set(a.ends) & set(b.ends):
                    continue
                if a.kind == "rod_end" and point_body(model, a.ends[0]) == b.body:
                    continue
                if b.kind == "rod_end" and point_body(model, b.ends[0]) == a.body:
                    continue
                cand.append((a.name, b.name))
            for f in fixed:
                if a.kind == "rod_end" and f.body == point_body(model, a.ends[0]) and f.kind == "chassis":
                    continue
                cand.append((a.name, f.name))
    for a, b in cand:
        if frozenset((a, b)) in ign:
            continue
        ia, ib = by[a], by[b]
        out.append(Pair(a, b, _end_trims(ia, ib, model, env.trim_mm), _end_trims(ib, ia, model, env.trim_mm)))
    return out


def trimmed(item: Item, trims: Sequence[tuple[str, float]]) -> Capsule | Sphere | Box | Revolved | Mesh:
    """The capsule of a link with its core shortened by the trim at each listed end (never below zero length)."""
    p = item.primitive
    if not trims or not isinstance(p, Capsule):
        return p
    a, b = p.a.copy(), p.b.copy()
    L = float(np.linalg.norm(b - a))
    if L <= 0:
        return p
    e = (b - a) / L
    for end, t in trims:
        t = min(float(t), 0.45 * L)
        if end == item.ends[0]:
            a = a + t * e
        elif end == item.ends[1]:
            b = b - t * e
    return Capsule(a, b, p.radius)

