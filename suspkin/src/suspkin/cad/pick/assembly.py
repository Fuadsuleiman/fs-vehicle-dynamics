"""Loading a STEP assembly for picking: instances, stable face references, the viewing mesh, coordinate systems.

Every coordinate is in the global frame of the STEP file (the root assembly's frame), in millimetres:
OpenCascade converts the file's length unit on transfer (``suspkin.cad.step``), and the unit found in the file is
reported in ``Assembly.units``.

**Face reference** (``FaceRef``): the instance path (the chain of instance or part names from the root, joined by
``/``), the occurrence among instances with that same path (1 for a unique path; duplicates of an identical part
under the same names count 1, 2, … in file order), the face index within the part (1-based, the order of
OpenCascade's indexed face map of the part, which is fixed for a given part definition) and a geometric
signature (surface type, key parameters, area, centroid, all global). The signature is what ``relocate`` verifies
and searches with when a revised file renumbers or moves faces.
"""
from __future__ import annotations

import hashlib
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]

#: OpenCascade surface types (GeomAbs_SurfaceType) by the names used here; 'tessellated' is a face with a
#: triangulation and no surface (a STEP tessellated face)
ANALYTIC = ("plane", "cylinder", "cone", "sphere", "torus")


def _surface_names() -> dict:
    from OCP.GeomAbs import GeomAbs_SurfaceType as S

    return {S.GeomAbs_Plane: "plane", S.GeomAbs_Cylinder: "cylinder", S.GeomAbs_Cone: "cone",
            S.GeomAbs_Sphere: "sphere", S.GeomAbs_Torus: "torus", S.GeomAbs_BezierSurface: "bezier",
            S.GeomAbs_BSplineSurface: "bspline", S.GeomAbs_SurfaceOfRevolution: "revolution",
            S.GeomAbs_SurfaceOfExtrusion: "extrusion", S.GeomAbs_OffsetSurface: "offset",
            S.GeomAbs_OtherSurface: "other"}


def _xyz(p) -> Arr:  # noqa: ANN001
    return np.array([p.X(), p.Y(), p.Z()], dtype=float)


def _lst(v: Any) -> list[float]:
    return [float(x) for x in np.asarray(v, float).ravel()]


@dataclass(frozen=True)
class FaceRef:
    """A stable reference to one B-rep face: instance path, occurrence, face index in the part, signature (global)
    and the instance's global placement (4 x 4, mm), from which the part-local signature follows
    (``local_signature``)."""

    instance: str
    face: int
    occurrence: int = 1
    signature: Mapping[str, Any] = field(default_factory=dict, compare=False, hash=False)
    placement: Any = field(default=None, compare=False, hash=False)

    def to_dict(self) -> dict[str, Any]:
        d = {"instance": self.instance, "occurrence": int(self.occurrence), "face": int(self.face),
             "signature": dict(self.signature)}
        if self.placement is not None:
            d["placement"] = [[float(c) for c in row] for row in np.asarray(self.placement, float)]
        return d

    @staticmethod
    def from_dict(d: Mapping[str, Any]) -> "FaceRef":
        T = d.get("placement")
        return FaceRef(str(d["instance"]), int(d["face"]), int(d.get("occurrence", 1)), dict(d.get("signature") or {}),
                       None if T is None else np.asarray(T, float).reshape(4, 4))


@dataclass
class Instance:
    """One leaf instance (a part placed in the assembly): its path, occurrence, part name, global placement (4 x 4,
    mm) and the global IDs of its faces (``first_face`` … ``first_face + n_faces - 1``)."""

    index: int
    path: str
    occurrence: int
    names: tuple[str, ...]
    part: str
    placement: Arr
    first_face: int
    n_faces: int
    shape: object = field(repr=False, default=None)

    @property
    def display_name(self) -> str:
        """A readable name for the GUI and listings (``display_name(path)``); the ``path`` stays the reference."""
        return display_name(self.path)


#: Names CAD exporters give to unnamed bodies (Creo: "SOLID", "COMPOUND", "SHELL"; other systems:
#: "PRODUCT_ID_1_PRODUCT_DEFINITION", "Body1", "Part__Feature", "", "NONE" …). Matched case-insensitively.
_GENERIC_NAME = re.compile(
    r"^\s*$|^(solid|compound|compsolid|shell|open_shell|closed_shell|face|body|part|unnamed|noname|none|"
    r"brep|mesh|surface|part__feature|product)[ _-]*\d*$|^product_id_\d+_product_definition$", re.I)


def is_generic_name(name: str) -> bool:
    """True for an exporter's placeholder name (see ``_GENERIC_NAME``), which says nothing about the part."""
    return bool(_GENERIC_NAME.match(name or ""))


def display_name(path: str) -> str:
    """The name to show for an instance path: its last element, or, when that is an exporter placeholder
    (``SOLID``, ``COMPOUND``, ``PRODUCT_ID_1_PRODUCT_DEFINITION`` …), the nearest named parent followed by the
    placeholder, e.g. ``FS-26-024-WT-01869 › COMPOUND``. Display only: references keep the full ``path``."""
    parts = [p for p in path.split("/") if p != ""]
    if not parts:
        return "(unnamed)"
    if not is_generic_name(parts[-1]):
        return parts[-1]
    tail = [parts[-1] or "(unnamed)"]
    for p in reversed(parts[:-1]):
        if not is_generic_name(p):
            return " › ".join([p] + list(reversed(tail)))
        tail.append(p or "(unnamed)")
    return " › ".join(reversed(tail))


@dataclass
class FaceInfo:
    """One face of the assembly: global ``id`` (0-based, the value in ``Mesh.face_id``), its instance index, its
    1-based index within the part, surface type and signature; ``face`` is the located OpenCascade face."""

    id: int
    instance: int
    index: int
    surface: str
    signature: dict[str, Any]
    face: object = field(repr=False, default=None)
    ref: FaceRef | None = None


@dataclass
class Mesh:
    """The viewing mesh, global frame, mm. ``vertices`` (V, 3) float64; ``triangles`` (T, 3) int32 vertex indices,
    counter-clockwise seen from outside the solid (the face orientation is applied); ``face_id`` (T,) int32 global
    face ID of each triangle; ``face_instance`` (F,) int32 instance index of each face; ``face_surface`` (F,) the
    surface type of each face; ``instance_paths`` (I,) the instance paths; ``deflection`` the linear deflection
    used (mm). A face without a triangulation contributes no triangles."""

    vertices: Arr
    triangles: NDArray[np.int32]
    face_id: NDArray[np.int32]
    face_instance: NDArray[np.int32]
    face_surface: list[str]
    instance_paths: list[str]
    deflection: float
    angular_deflection: float
    #: (I,) readable names per instance (``display_name``); show these, keep ``instance_paths`` as references
    instance_display: list[str] = field(default_factory=list)

    def to_arrays(self) -> dict[str, Any]:
        """The arrays as a dict (for ``numpy.savez`` or a GUI's vertex buffers)."""
        return {"vertices": self.vertices, "triangles": self.triangles, "face_id": self.face_id,
                "face_instance": self.face_instance, "face_surface": np.array(self.face_surface, dtype=str),
                "instance_paths": np.array(self.instance_paths, dtype=str),
                "instance_display": np.array(self.instance_display, dtype=str),
                "deflection": np.float64(self.deflection)}


@dataclass
class CoordinateSystem:
    """A named coordinate system (STEP ``AXIS2_PLACEMENT_3D`` with a name, an item of a part's or an assembly's
    shape representation), placed at every instance of its product: ``origin`` (mm, global), ``axes`` rows x, y, z
    (unit vectors, global), the ``instance`` path and occurrence, the ``product`` name and the STEP entity number."""

    name: str
    instance: str
    occurrence: int
    product: str
    origin: Arr
    axes: Arr
    entity: int
    placement: Arr | None = None


@dataclass
class Assembly:
    """A STEP assembly loaded for picking (see the module docstring)."""

    path: Path
    sha256: str
    units: dict[str, Any]
    instances: list[Instance]
    faces: list[FaceInfo]
    mesh: Mesh | None
    csys: list[CoordinateSystem]
    csys_note: str
    warnings: list[str] = field(default_factory=list)
    #: instance paths (unique, file order) that came through with no faces: datum-only parts, or components that
    #: were excluded, suppressed or exported as an empty simplified representation. Nothing on them can be picked.
    empty_instances: list[str] = field(default_factory=list)

    def face(self, ref: "int | FaceRef | Mapping[str, Any] | FaceInfo") -> FaceInfo | None:
        """The face named by a global ID, a ``FaceRef`` (or its dict) or a ``FaceInfo``; None when there is no such
        face. A ``FaceRef`` resolves by instance path, occurrence and index only (``relocate`` checks signatures)."""
        if isinstance(ref, FaceInfo):
            return ref
        if isinstance(ref, (int, np.integer)) and not isinstance(ref, bool):
            return self.faces[int(ref)] if 0 <= int(ref) < len(self.faces) else None
        if isinstance(ref, Mapping):
            try:
                ref = FaceRef.from_dict(ref)
            except (KeyError, TypeError, ValueError):
                return None
        if not isinstance(ref, FaceRef):
            return None
        for inst in self.instances:
            if inst.path == ref.instance and inst.occurrence == ref.occurrence:
                if 1 <= ref.face <= inst.n_faces:
                    return self.faces[inst.first_face + ref.face - 1]
                return None
        return None

    def find_instances(self, path: str) -> list[Instance]:
        """Every instance with this path (several when identical parts share their names)."""
        return [i for i in self.instances if i.path == path]

    def faces_of(self, path: str, occurrence: int | None = None, surface: str | None = None) -> list[FaceInfo]:
        """Faces of the instances with this path (optionally one occurrence, optionally one surface type)."""
        out = []
        for inst in self.find_instances(path):
            if occurrence is not None and inst.occurrence != occurrence:
                continue
            for f in self.faces[inst.first_face: inst.first_face + inst.n_faces]:
                if surface is None or f.surface == surface:
                    out.append(f)
        return out

    def summary_rows(self) -> list[dict[str, Any]]:
        """One row per face: id, instance, occurrence, face index, surface, key parameters, area, centroid."""
        rows = []
        for f in self.faces:
            inst = self.instances[f.instance]
            rows.append({"id": f.id, "instance": inst.path, "display": inst.display_name,
                         "occurrence": inst.occurrence, "face": f.index,
                         "surface": f.surface, "params": f.signature.get("params", {}),
                         "area_mm2": f.signature.get("area"), "centroid": f.signature.get("centroid")})
        return rows


# ---------------------------------------------------------------------------------------------- signatures

def surface_type(face) -> str:  # noqa: ANN001
    """The surface type name of a face ('plane', 'cylinder', …, 'bspline', 'tessellated' for a face without a
    surface)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    if BRep_Tool.Surface_s(face) is None:
        return "tessellated"
    return _surface_names().get(BRepAdaptor_Surface(face).GetType(), "other")


def face_signature(face) -> dict[str, Any]:  # noqa: ANN001
    """Geometric signature of a located face (global, mm): surface type, intrinsic ``params`` (radii, cone angle,
    B-spline degrees), ``area`` (mm²), ``centroid`` and the surface's ``position`` (centre, axis or normal)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.TopLoc import TopLoc_Location

    kind = surface_type(face)
    props = GProp_GProps()
    try:
        BRepGProp.SurfaceProperties_s(face, props, False, kind == "tessellated")
        area, cen = float(props.Mass()), _xyz(props.CentreOfMass())
    except Exception:  # noqa: BLE001 - a degenerate face: no area, the signature still names its type
        area, cen = float("nan"), np.full(3, np.nan)
    sig: dict[str, Any] = {"surface": kind, "area": area, "centroid": _lst(cen), "params": {}, "position": {}}
    if kind == "tessellated":
        tri = BRep_Tool.Triangulation_s(face, TopLoc_Location())
        sig["params"] = {"triangles": int(tri.NbTriangles()) if tri is not None else 0}
        return sig
    s = BRepAdaptor_Surface(face)
    P, pos = sig["params"], sig["position"]
    if kind == "plane":
        pl = s.Plane()
        pos.update(origin=_lst(_xyz(pl.Location())), normal=_lst(_xyz(pl.Axis().Direction())))
    elif kind == "cylinder":
        c = s.Cylinder()
        P["radius"] = float(c.Radius())
        pos.update(origin=_lst(_xyz(c.Axis().Location())), axis=_lst(_xyz(c.Axis().Direction())))
    elif kind == "cone":
        c = s.Cone()
        P.update(semi_angle=float(c.SemiAngle()), ref_radius=float(c.RefRadius()))
        pos.update(apex=_lst(_xyz(c.Apex())), axis=_lst(_xyz(c.Axis().Direction())))
    elif kind == "sphere":
        c = s.Sphere()
        P["radius"] = float(c.Radius())
        pos["centre"] = _lst(_xyz(c.Location()))
    elif kind == "torus":
        c = s.Torus()
        P.update(major_radius=float(c.MajorRadius()), minor_radius=float(c.MinorRadius()))
        pos.update(centre=_lst(_xyz(c.Location())), axis=_lst(_xyz(c.Axis().Direction())))
    elif kind in ("bspline", "bezier"):
        P.update(u_degree=int(s.UDegree()), v_degree=int(s.VDegree()), u_poles=int(s.NbUPoles()),
                 v_poles=int(s.NbVPoles()))
    return sig


#: tolerances of a signature match: lengths (mm), angles (rad), area (relative), position (mm), directions
SIG_TOL = {"length_mm": 1e-6, "angle_rad": 1e-9, "area_rel": 1e-6, "position_mm": 1e-6, "direction": 1e-9}


def intrinsic_match(a: Mapping[str, Any], b: Mapping[str, Any], tol: Mapping[str, float] = SIG_TOL) -> bool:
    """Same surface type, same intrinsic parameters and the same area: the face is the same shape, wherever it is."""
    if a.get("surface") != b.get("surface"):
        return False
    pa, pb = a.get("params") or {}, b.get("params") or {}
    if set(pa) != set(pb):
        return False
    for k in pa:
        t = tol["angle_rad"] if "angle" in k else tol["length_mm"]
        if isinstance(pa[k], (int, np.integer)) and isinstance(pb[k], (int, np.integer)):
            if int(pa[k]) != int(pb[k]):
                return False
        elif not abs(float(pa[k]) - float(pb[k])) <= t:
            return False
    aa, ab = float(a.get("area", math.nan)), float(b.get("area", math.nan))
    if math.isnan(aa) or math.isnan(ab):
        return math.isnan(aa) and math.isnan(ab)
    return abs(aa - ab) <= tol["area_rel"] * max(abs(aa), abs(ab), 1.0)


def position_match(a: Mapping[str, Any], b: Mapping[str, Any], tol: Mapping[str, float] = SIG_TOL) -> bool:
    """Same place: centroids within ``position_mm`` and the surface axis or normal parallel (either sense)."""
    ca, cb = np.asarray(a.get("centroid", [np.nan] * 3), float), np.asarray(b.get("centroid", [np.nan] * 3), float)
    if not np.all(np.isfinite(ca)) or not np.all(np.isfinite(cb)) or np.linalg.norm(ca - cb) > tol["position_mm"]:
        return False
    for key in ("axis", "normal"):
        da, db = (a.get("position") or {}).get(key), (b.get("position") or {}).get(key)
        if da is not None and db is not None:
            if np.linalg.norm(np.cross(np.asarray(da, float), np.asarray(db, float))) > tol["direction"]:
                return False
    return True


def local_signature(sig: Mapping[str, Any], T: Any) -> dict[str, Any]:
    """The signature in part-local coordinates: points mapped by the inverse of the instance placement T, directions
    by its rotation (any orthogonal R, mirrors included). Intrinsic parameters and area are unchanged."""
    T = np.asarray(T, float)
    Ri = np.linalg.inv(T[:3, :3])
    pt = lambda v: _lst(Ri @ (np.asarray(v, float) - T[:3, 3]))  # noqa: E731
    out = dict(sig)
    out["centroid"] = pt(sig.get("centroid", [np.nan] * 3))
    pos = {}
    for k, v in (sig.get("position") or {}).items():
        if k in ("axis", "normal"):
            d = Ri @ np.asarray(v, float)
            pos[k] = _lst(d / np.linalg.norm(d))
        else:
            pos[k] = pt(v)
    out["position"] = pos
    return out


def local_match(a: Mapping[str, Any], Ta: Any, b: Mapping[str, Any], Tb: Any,
                tol: Mapping[str, float] = SIG_TOL) -> bool:
    """Same face of the same part: same shape (``intrinsic_match``) at the same part-local place."""
    return intrinsic_match(a, b, tol) and position_match(local_signature(a, Ta), local_signature(b, Tb), tol)


def placement_change(T_old: Any, T_new: Any) -> tuple[float, float]:
    """(rotation angle in degrees, translation in mm) between two instance placements."""
    A, B = np.asarray(T_old, float), np.asarray(T_new, float)
    Rd = B[:3, :3] @ np.linalg.inv(A[:3, :3])
    c = max(-1.0, min(1.0, (float(np.trace(Rd)) - 1.0) / 2.0))
    ang = math.degrees(math.acos(c)) if np.linalg.det(Rd) > 0 else 180.0
    if np.max(np.abs(Rd - np.eye(3))) <= 1e-12:
        ang = 0.0
    return ang, float(np.linalg.norm(B[:3, 3] - A[:3, 3]))


def signature_match(a: Mapping[str, Any], b: Mapping[str, Any], tol: Mapping[str, float] = SIG_TOL) -> bool:
    """The full signature: same shape (``intrinsic_match``) at the same place (``position_match``)."""
    return intrinsic_match(a, b, tol) and position_match(a, b, tol)


# ---------------------------------------------------------------------------------------------- loading

def _faces_of(shape) -> list:  # noqa: ANN001
    import OCP.OCP.collections as C
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS

    m = C.IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher()
    TopExp.MapShapes_s(shape, TopAbs_FACE, m)
    return [TopoDS.Face(m.FindKey(i)) for i in range(1, m.Size() + 1)]


def _mesh(instances: list[Instance], faces: list[FaceInfo], deflection: float, angular: float) -> Mesh:
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_Orientation
    from OCP.TopLoc import TopLoc_Location

    for inst in instances:
        if inst.n_faces:
            BRepMesh_IncrementalMesh(inst.shape, float(deflection), False, float(angular), True)
    V, T, FID = [], [], []
    nv = 0
    for f in faces:
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f.face, loc)
        if tri is None or tri.NbTriangles() == 0:
            continue
        tr = loc.Transformation()
        nodes = np.array([_xyz(tri.Node(i).Transformed(tr)) for i in range(1, tri.NbNodes() + 1)], float)
        tris = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], np.int64) - 1
        # outward winding: flip a reversed face, and flip again under a mirroring placement (det < 0)
        if (f.face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED) != bool(tr.IsNegative()):
            tris = tris[:, [0, 2, 1]]
        V.append(nodes)
        T.append(tris + nv)
        FID.append(np.full(len(tris), f.id, np.int32))
        nv += len(nodes)
    return Mesh(np.concatenate(V) if V else np.zeros((0, 3)),
                (np.concatenate(T) if T else np.zeros((0, 3), np.int64)).astype(np.int32),
                np.concatenate(FID) if FID else np.zeros(0, np.int32),
                np.array([f.instance for f in faces], np.int32), [f.surface for f in faces],
                [i.path for i in instances], float(deflection), float(angular),
                [i.display_name for i in instances])


def load_assembly(step: str | Path, deflection: float = 0.1, angular_deflection: float = 0.5,
                  mesh: bool = True) -> Assembly:
    """Load a STEP assembly for picking (global frame, mm).

    ``deflection`` (mm) and ``angular_deflection`` (rad) set the viewing mesh only; snapped coordinates never come
    from it. ``mesh=False`` skips the tessellation (e.g. for ``relocate``). Raises ``ImportError`` without
    OpenCascade and ``ValueError`` for a file OpenCascade cannot read."""
    from suspkin.cad.pick.csys import read_coordinate_systems
    from suspkin.cad.step import read_step, step_length_unit

    step = Path(step)
    nodes: list[dict] = []
    shapes = read_step(step, nodes)
    label, mm = step_length_unit(step)
    units = {"step_length_unit": label, "mm_per_unit": mm,
             "note": "coordinates are millimetres: OpenCascade converts the file's length unit on reading"}
    warnings = []
    if mm is None:
        warnings.append(f"STEP length unit '{label}' not recognised; OpenCascade's conversion to mm is trusted")
    instances: list[Instance] = []
    faces: list[FaceInfo] = []
    seen: dict[str, int] = {}
    for ns in shapes:
        if ns.subshape:
            continue
        path = "/".join(ns.path)
        seen[path] = seen.get(path, 0) + 1
        fl = _faces_of(ns.shape) if ns.n_faces else []
        inst = Instance(len(instances), path, seen[path], tuple(ns.names), ns.part,
                        np.asarray(ns.placement, float), len(faces), len(fl), ns.shape)
        instances.append(inst)
        for k, f in enumerate(fl, start=1):
            sig = face_signature(f)
            fi = FaceInfo(len(faces), inst.index, k, sig["surface"], sig, f)
            fi.ref = FaceRef(path, k, inst.occurrence, sig, inst.placement.copy())
            faces.append(fi)
    empty = list(dict.fromkeys(i.path for i in instances if i.n_faces == 0))
    if empty:
        counts: dict[str, int] = {}
        for p in empty:  # one entry per name, with a count when the same part repeats
            counts[display_name(p)] = counts.get(display_name(p), 0) + 1
        items = [f"{n} ×{c}" if c > 1 else n for n, c in counts.items()]
        shown = ", ".join(items[:15]) + (f" … (+{len(items) - 15} more names)" if len(items) > 15 else "")
        warnings.append(
            f"{len(empty)} part(s) or sub-assembly(ies) came through with no geometry, so nothing on them can be "
            f"picked: {shown}. Typical causes: datum-only parts (datum points/axes are not exported as geometry), "
            "or components excluded, suppressed or in an empty simplified representation when the STEP was written. "
            "If they should hold geometry, re-export them; otherwise ignore this. A part that holds the hardpoints as "
            "datum points gives named, exact points when they are exported as geometry (points or coordinate "
            "systems) in the STEP file.")
    if not faces:
        warnings.append("the file holds no faces at all: nothing can be picked")
    csys, note = read_coordinate_systems(step, nodes, mm)
    m = _mesh(instances, faces, deflection, angular_deflection) if mesh else None
    return Assembly(step, hashlib.sha256(step.read_bytes()).hexdigest(), units, instances, faces, m, csys, note,
                    warnings, empty)
