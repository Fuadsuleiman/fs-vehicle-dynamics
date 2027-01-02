"""STEP reading and writing through OpenCascade's XCAF layer (``cadquery-ocp``, module ``OCP``; optional extra
``pip install suspkin[cad]``). Nothing here is imported by the core package.

Reading: STEP → XCAF document → walk the assembly tree from the free shapes, multiplying the placement of every
component instance into the parent's (global placement = L_root · … · L_instance), so a point inside nested
sub-assemblies is returned in global coordinates. OpenCascade converts the file's length unit (the STEP
``LENGTH_UNIT``) to millimetres on transfer; the header unit is also parsed so that the caller can report it and
apply an override when a file is mislabelled.

Writing: an XCAF document with one assembly per group, one part per point (a compound holding one vertex, which
the STEP writer keeps as a named product with its own placement), each placement a 4 × 4 homogeneous matrix.
"""
from __future__ import annotations

import contextlib
import os
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, Sequence

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]


def have_ocp() -> bool:
    """True when OpenCascade (``OCP``) can be imported."""
    try:
        import OCP.STEPCAFControl  # noqa: F401
    except ImportError:
        return False
    return True


def _require() -> None:
    if not have_ocp():
        raise ImportError("the CAD link needs OpenCascade: pip install suspkin[cad] (cadquery-ocp)")


@contextlib.contextmanager
def _quiet() -> Iterator[None]:
    """Silence OpenCascade's transfer statistics, which are printed on the C++ stdout."""
    try:
        fd = os.dup(1)
    except OSError:
        yield
        return
    try:
        with open(os.devnull, "w", encoding="utf-8") as nul:
            os.dup2(nul.fileno(), 1)
            yield
    finally:
        os.dup2(fd, 1)
        os.close(fd)


# ---------------------------------------------------------------------------------------------- units

_SI_PREFIX = {"$": 1000.0, ".MILLI.": 1.0, ".CENTI.": 10.0, ".DECI.": 100.0, ".KILO.": 1.0e6, ".MICRO.": 1e-3}


def step_length_unit(path: str | Path) -> tuple[str, float | None]:
    """The STEP file's length unit as (label, mm per unit), read from its LENGTH_UNIT entity; ('unknown', None)
    when it cannot be found. Conversion-based inch and foot units are recognised by name."""
    txt = Path(path).read_text(errors="ignore", encoding="utf-8")
    flat = re.sub(r"\s+", " ", txt)
    m = re.search(r"CONVERSION_BASED_UNIT\s*\(\s*'([^']+)'[^;]*LENGTH_UNIT", flat)
    if m:
        name = m.group(1).strip().upper()
        if name in ("INCH", "IN"):
            return "in", 25.4
        if name in ("FOOT", "FT"):
            return "ft", 304.8
        return name.lower(), None
    m = re.search(r"LENGTH_UNIT\s*\(\s*\)\s*NAMED_UNIT\s*\(\s*\*\s*\)\s*SI_UNIT\s*\(\s*([^,]+?)\s*,\s*\.METRE\.\s*\)",
                  flat)
    if m:
        p = m.group(1).strip()
        scale = _SI_PREFIX.get(p)
        label = {"$": "m", ".MILLI.": "mm", ".CENTI.": "cm", ".DECI.": "dm", ".KILO.": "km", ".MICRO.": "um"}.get(p, p)
        return label, scale
    return "unknown", None


# ---------------------------------------------------------------------------------------------- reading

@dataclass
class NamedShape:
    """A named shape of the assembly tree, in global coordinates (mm). ``names`` holds the instance name and
    the part name (both are tried by the naming rule), ``path`` the chain of names from the root."""

    names: tuple[str, ...]
    path: tuple[str, ...]
    vertices: Arr
    n_edges: int
    n_faces: int
    shape: object = field(repr=False, default=None)
    #: the part (product) name, the global 4 x 4 placement of the instance (mm) and whether this entry is a named
    #: sub-shape of a part rather than the part itself (used by ``suspkin.cad.pick``)
    part: str = ""
    placement: Arr | None = field(repr=False, default=None)
    subshape: bool = False


def loc_matrix(loc) -> Arr:  # noqa: ANN001
    """4 x 4 homogeneous matrix (mm) of an OpenCascade ``TopLoc_Location``."""
    tr = loc.Transformation()
    T = np.eye(4)
    for r in range(3):
        for c in range(4):
            T[r, c] = tr.Value(r + 1, c + 1)
    return T


def _name(label) -> str:  # noqa: ANN001
    """The ``TDataStd_Name`` of an XCAF label, or "".

    Walks the label's attributes instead of calling ``label.FindAttribute(id, TDataStd_Name())``: with OCP 7.8/8.0
    that call segfaults on some sub-shape labels of real Creo AP214 exports (found on a 71 MB full-car assembly),
    which killed the whole Python process."""
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_AttributeIterator

    if label.IsNull():
        return ""
    it = TDF_AttributeIterator(label)
    while it.More():
        a = it.Value()
        # pybind returns the attribute as its most-derived class; GUID objects do not compare with ==
        if isinstance(a, TDataStd_Name):
            try:
                return a.Get().ToExtString()
            except Exception:  # noqa: BLE001 - an unreadable name is no name
                return ""
        it.Next()
    return ""


def _shape_stats(shape) -> tuple[Arr, int, int]:  # noqa: ANN001
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    pts = []
    e = TopExp_Explorer(shape, TopAbs_VERTEX)
    while e.More():
        p = BRep_Tool.Pnt_s(TopoDS.Vertex(e.Current()))
        pts.append((p.X(), p.Y(), p.Z()))
        e.Next()
    counts = []
    for kind in (TopAbs_EDGE, TopAbs_FACE):
        n, x = 0, TopExp_Explorer(shape, kind)
        while x.More():
            n += 1
            x.Next()
        counts.append(n)
    return np.asarray(pts, float).reshape(-1, 3), counts[0], counts[1]


def read_step(path: str | Path, nodes: list[dict] | None = None) -> list[NamedShape]:
    """Every named part, instance and named sub-shape of a STEP file, in global coordinates (mm).

    ``nodes``, when a list is given, receives one entry per node of the assembly tree (assemblies and parts):
    ``{"path", "part", "assembly", "placement"}`` with the global 4 x 4 placement (mm).

    Raises ``ImportError`` without OCP and ``ValueError`` when the file cannot be read."""
    _require()
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDF import TDF_Label
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
    import OCP.OCP.collections as C

    doc = _new_doc()
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    with _quiet():
        ok = r.ReadFile(str(path)) == IFSelect_RetDone and r.Transfer(doc)
    if not ok:
        raise ValueError(f"{path}: OpenCascade could not read this STEP file")
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = C.Sequence_TDF_Label()
    st.GetFreeShapes(roots)
    out: list[NamedShape] = []

    def walk(label, loc, path: tuple[str, ...]) -> None:  # noqa: ANN001
        ref = label
        inst = ""
        if XCAFDoc_ShapeTool.IsReference_s(label):
            ref = TDF_Label()
            XCAFDoc_ShapeTool.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
            inst = _name(label)
            if inst.startswith("=>"):        # OpenCascade's default instance id, not a user name
                inst = ""
        part = _name(ref)
        names = tuple(n for n in (inst, part) if n)
        here = path + ((inst or part),)
        is_asm = XCAFDoc_ShapeTool.IsAssembly_s(ref)
        if nodes is not None:
            nodes.append({"path": here, "part": part, "assembly": bool(is_asm), "placement": loc_matrix(loc)})
        if is_asm:
            comps = C.Sequence_TDF_Label()
            XCAFDoc_ShapeTool.GetComponents_s(ref, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc, here)
            return
        shape = XCAFDoc_ShapeTool.GetShape_s(ref).Moved(loc)
        v, ne, nf = _shape_stats(shape)
        out.append(NamedShape(names, here, v, ne, nf, shape, part, loc_matrix(loc)))
        subs = C.Sequence_TDF_Label()
        if XCAFDoc_ShapeTool.GetSubShapes_s(ref, subs):
            for i in range(1, subs.Length() + 1):
                sl = subs.Value(i)
                nm = _name(sl)
                if not nm:
                    continue
                ss = XCAFDoc_ShapeTool.GetShape_s(sl).Moved(loc)
                v, ne, nf = _shape_stats(ss)
                out.append(NamedShape((nm,), here + (nm,), v, ne, nf, ss, part, loc_matrix(loc), True))

    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), ())
    return out


def _new_doc():  # noqa: ANN202
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFApp import XCAFApp_Application

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)
    return doc


# ---------------------------------------------------------------------------------------------- writing

@dataclass
class Node:
    """A tree for ``write_step``: an assembly (``children``) or a part. A part holds either ``points``
    {name: xyz} (one named vertex part per point) or a ready OCP ``shape``. ``placement`` is the 4 × 4
    homogeneous matrix of this instance in its parent (mm)."""

    name: str
    placement: Arr = field(default_factory=lambda: np.eye(4))
    children: list["Node"] = field(default_factory=list)
    points: dict[str, Arr] = field(default_factory=dict)
    shape: object = None


def _trsf(T: Arr):  # noqa: ANN202
    from OCP.gp import gp_Trsf

    T = np.asarray(T, float)
    R, t = T[:3, :3], T[:3, 3]
    if not np.allclose(R @ R.T, np.eye(3), atol=1e-9) or np.linalg.det(R) < 0:
        raise ValueError("a placement must be a proper rigid motion (orthonormal R, det +1)")
    tr = gp_Trsf()
    tr.SetValues(*R[0], t[0], *R[1], t[1], *R[2], t[2])
    return tr


def write_step(path: str | Path, root: Node, unit: str = "mm") -> Path:
    """Write ``root`` as a STEP AP214 file with XCAF names and placements; ``unit`` 'mm' or 'm' is the file's
    length unit (the coordinates of ``root`` are always mm)."""
    _require()
    from OCP.BRep import BRep_Builder
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.gp import gp_Pnt
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS_Compound
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    units = {"mm": "MM", "m": "M", "in": "INCH"}
    if unit not in units:
        raise ValueError(f"unit must be one of {sorted(units)}")
    doc = _new_doc()
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def setname(lab, nm: str) -> None:  # noqa: ANN001
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(nm))

    def part(shape, nm: str):  # noqa: ANN001, ANN202
        lab = st.AddShape(shape, False)
        setname(lab, nm)
        return lab

    def vertex_part(nm: str, xyz: Sequence[float]):  # noqa: ANN202
        b = BRep_Builder()
        cp = TopoDS_Compound()
        b.MakeCompound(cp)
        b.Add(cp, BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, xyz))).Vertex())
        return part(cp, nm)

    def build(node: Node):  # noqa: ANN202
        if node.shape is not None and not node.children and not node.points:
            return part(node.shape, node.name)
        lab = st.NewShape()
        setname(lab, node.name)
        for k, xyz in node.points.items():
            comp = st.AddComponent(lab, vertex_part(k, xyz), TopLoc_Location())
            setname(comp, k)
        for ch in node.children:
            comp = st.AddComponent(lab, build(ch), TopLoc_Location(_trsf(ch.placement)))
            setname(comp, ch.name)
        return lab

    top = build(root)
    if not np.allclose(root.placement, np.eye(4)):
        wrapper = st.NewShape()
        setname(wrapper, root.name + "_ROOT")
        st.AddComponent(wrapper, top, TopLoc_Location(_trsf(root.placement)))
    st.UpdateAssemblies()
    from OCP.STEPControl import STEPControl_Controller

    STEPControl_Controller.Init_s()          # registers the write.step.* statics before they are set
    Interface_Static.SetCVal_s("write.step.unit", units[unit])
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    with _quiet():
        w.Transfer(doc, STEPControl_AsIs)
        ok = w.Write(str(path)) == IFSelect_RetDone
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    if not ok:
        raise ValueError(f"{path}: OpenCascade could not write the STEP file")
    return Path(path)


# ---------------------------------------------------------------------------------------------- fitting

@dataclass(frozen=True)
class Fit:
    """A geometric fit: the point (mm, global), the fitted size (sphere or cylinder radius), the RMS and maximum
    residual of the sampled surface points (mm), the number of samples and the faces used."""

    kind: str
    point: Arr
    radius: float
    rms_mm: float
    max_mm: float
    n_samples: int
    n_faces: int
    axis: Arr | None = None


def _face_samples(shape, kind: str, n: int = 12) -> tuple[Arr, list]:  # noqa: ANN001
    """Points sampled on every face of ``shape`` whose surface type is ``kind`` (sphere | cylinder), with the
    analytic surfaces."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepTools import BRepTools
    from OCP.GeomAbs import GeomAbs_SurfaceType
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    want = {"sphere": GeomAbs_SurfaceType.GeomAbs_Sphere, "cylinder": GeomAbs_SurfaceType.GeomAbs_Cylinder}[kind]
    pts, surfs = [], []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == want:
            u0, u1, v0, v1 = BRepTools.UVBounds_s(f)
            for u in np.linspace(u0, u1, n):
                for v in np.linspace(v0, v1, n):
                    p = s.Value(float(u), float(v))
                    pts.append((p.X(), p.Y(), p.Z()))
            surfs.append(s)
        e.Next()
    return np.asarray(pts, float).reshape(-1, 3), surfs


def fit_sphere(shape) -> Fit | None:  # noqa: ANN001
    """Sphere centre from the spherical faces of ``shape`` (a spherical bearing or ball): linear least squares
    |x|² = 2 c·x + (r² − |c|²) on surface samples; residuals are |x − c| − r. None when no spherical face."""
    P, surfs = _face_samples(shape, "sphere")
    if len(P) < 4:
        return None
    A = np.column_stack([2 * P, np.ones(len(P))])
    sol = np.linalg.lstsq(A, np.einsum("ij,ij->i", P, P), rcond=None)[0]
    c = sol[:3]
    r = float(np.sqrt(sol[3] + c @ c))
    res = np.linalg.norm(P - c, axis=1) - r
    return Fit("sphere", c, r, float(np.sqrt(np.mean(res ** 2))), float(np.max(np.abs(res))), len(P), len(surfs))


def fit_cylinder_midpoint(shape) -> Fit | None:  # noqa: ANN001
    """A bush or bearing centre: the axis of the cylindrical faces of ``shape`` intersected with the mid-plane of
    their axial extent. The axis is the analytic cylinder axis of the first face (all faces must share it to within
    the residual); residuals are the radial distances of the samples from that axis minus the radius."""
    P, surfs = _face_samples(shape, "cylinder")
    if not surfs:
        return None
    cyl = surfs[0].Cylinder()
    ax = cyl.Axis()
    o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
    d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
    t = (P - o) @ d
    radial = np.linalg.norm((P - o) - t[:, None] * d, axis=1)
    r = float(np.median(radial))
    res = radial - r
    mid = o + 0.5 * (t.min() + t.max()) * d
    return Fit("cylinder", mid, r, float(np.sqrt(np.mean(res ** 2))), float(np.max(np.abs(res))), len(P),
               len(surfs), d)


def mesh_step(path: str | Path, deflection: float = 0.5) -> Arr:
    """Triangles (n × 3 × 3, mm, global) of every face in a STEP file, for chassis clearance geometry."""
    _require()
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    tris = []
    for ns in read_step(path):
        if ns.n_faces == 0:
            continue
        BRepMesh_IncrementalMesh(ns.shape, deflection)
        e = TopExp_Explorer(ns.shape, TopAbs_FACE)
        while e.More():
            f = TopoDS.Face(e.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(f, loc)
            if tri is not None:
                tr = loc.Transformation()
                nodes = []
                for i in range(1, tri.NbNodes() + 1):
                    p = tri.Node(i).Transformed(tr)
                    nodes.append((p.X(), p.Y(), p.Z()))
                nodes = np.asarray(nodes)
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get()
                    tris.append(nodes[[a - 1, b - 1, c - 1]])
            e.Next()
    return np.asarray(tris, float).reshape(-1, 3, 3)


def placement(R: Arr | None = None, t: Sequence[float] = (0.0, 0.0, 0.0)) -> Arr:
    """4 × 4 homogeneous matrix from a rotation and a translation (mm)."""
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, float)
    T[:3, 3] = np.asarray(t, float)
    return T


def apply(T: Arr, x: Arr) -> Arr:
    """Apply a 4 × 4 placement to a point."""
    return np.asarray(T, float)[:3, :3] @ np.asarray(x, float) + np.asarray(T, float)[:3, 3]

