"""Synthetic STEP assemblies for the pick engine tests, built with OpenCascade inside the tests (no binaries).

The placements use rotations with exact short decimal entries (Pythagorean 3-4-5 angles and axis permutations) and
the geometry uses short decimals, so every number written to the STEP file (12 significant digits) is exact and a
1e-9 mm check measures the reader and the snap, not the file's rounding. ``placement_arbitrary`` gives general
rotations for the rounding-limited check."""
from __future__ import annotations

import numpy as np

from suspkin.cad.step import Node, placement, write_step


def rx(c, s):
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def ry(c, s):
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rz(c, s):
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


#: two nested placements with exact decimal entries
T_SUB = placement(rx(0.6, 0.8) @ rz(0.8, -0.6), [250.5, -1200.25, 430.75])
T_SUBSUB = placement(ry(0.8, 0.6), [-33.5, 18.25, 7.125])
T_ALL = T_SUB @ T_SUBSUB


def placement_arbitrary():
    from scipy.spatial.transform import Rotation

    a = placement(Rotation.from_euler("xyz", [12.0, -35.0, 70.0], degrees=True).as_matrix(), [250.123, -1200.9, 430.5])
    b = placement(Rotation.from_euler("xyz", [-90.0, 15.0, 5.0], degrees=True).as_matrix(), [-33.0, 18.5, 7.25])
    return a, b


def to_global(T, x):
    T = np.asarray(T, float)
    return T[:3, :3] @ np.asarray(x, float) + T[:3, 3]


def dir_global(T, d):
    return np.asarray(T, float)[:3, :3] @ np.asarray(d, float)


def to_local(T, x):
    T = np.asarray(T, float)
    return T[:3, :3].T @ (np.asarray(x, float) - T[:3, 3])


# ---------------------------------------------------------------------------------------------- shapes (local)

def _pnt(p):
    from OCP.gp import gp_Pnt

    return gp_Pnt(*map(float, p))


def _ax2(p, d):
    from OCP.gp import gp_Ax2, gp_Dir

    return gp_Ax2(_pnt(p), gp_Dir(*map(float, d)))


def sphere(c, r):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere

    return BRepPrimAPI_MakeSphere(_pnt(c), float(r)).Shape()


def sphere_band(c, r):
    """A spherical-bearing band: a sphere cut by a slab (a trimmed spherical face)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox

    c = np.asarray(c, float)
    slab = BRepPrimAPI_MakeBox(_pnt(c - [4 * r, 4 * r, 0.5 * r]), 8.0 * r, 8.0 * r, 1.0 * r).Shape()
    return BRepAlgoAPI_Common(sphere(c, r), slab).Shape()


def cylinder(start, d, r, h):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder

    return BRepPrimAPI_MakeCylinder(_ax2(start, d), float(r), float(h)).Shape()


def bush(centre, d, r, length):
    """A bush: a cylinder of ``length`` centred on ``centre`` along ``d`` (unit)."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    return cylinder(np.asarray(centre, float) - 0.5 * length * d, d, r, length)


def tube(centre, d, r_in, r_out, length):
    """A bush with a bore: outer cylinder minus inner cylinder (two coaxial cylindrical faces)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut

    return BRepAlgoAPI_Cut(bush(centre, d, r_out, length), bush(centre, d, r_in, length * 1.5)).Shape()


def torus(c, d, R, r):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeTorus

    return BRepPrimAPI_MakeTorus(_ax2(c, d), float(R), float(r)).Shape()


def cone(base, d, r1, r2, h):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone

    return BRepPrimAPI_MakeCone(_ax2(base, d), float(r1), float(r2), float(h)).Shape()


def box(corner, dx, dy, dz):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox

    return BRepPrimAPI_MakeBox(_pnt(corner), float(dx), float(dy), float(dz)).Shape()


def nurbs(shape):
    """The same shape with every face converted to a B-spline surface (not analytic)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_NurbsConvert

    return BRepBuilderAPI_NurbsConvert(shape, True).Shape()


def moved(shape, T):
    """``shape`` moved by the 4 x 4 placement T (used to build a revised part in place)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf

    T = np.asarray(T, float)
    tr = gp_Trsf()
    tr.SetValues(*T[0, :4], *T[1, :4], *T[2, :4])
    return BRepBuilderAPI_Transform(shape, tr, True).Shape()


def write(path, children, unit="mm", T_sub=None, T_subsub=None, top_extra=None):
    """CAR / SUSPENSION (T_sub) / CORNER (T_subsub) / <children>: ``children`` are Nodes with shapes in CORNER
    coordinates; ``top_extra`` Nodes go directly under CAR (global coordinates)."""
    Ts = T_SUB if T_sub is None else T_sub
    Tss = T_SUBSUB if T_subsub is None else T_subsub
    inner = Node("CORNER", Tss, children=list(children))
    sub = Node("SUSPENSION", Ts, children=[inner])
    write_step(path, Node("CAR", children=[sub] + list(top_extra or [])), unit)
    return path


def write_tessellated(path, shape_with_mesh, name="MESHED"):
    """An AP242 file whose part has triangulation-only faces (a STEP tessellated shape)."""
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.Interface import Interface_Static
    from OCP.STEPControl import STEPControl_Controller
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS, TopoDS_Face, TopoDS_Shell

    BRepMesh_IncrementalMesh(shape_with_mesh, 0.01)
    b = BRep_Builder()
    sh = TopoDS_Shell()
    b.MakeShell(sh)
    e = TopExp_Explorer(shape_with_mesh, TopAbs_FACE)
    while e.More():
        tri = BRep_Tool.Triangulation_s(TopoDS.Face(e.Current()), TopLoc_Location())
        f = TopoDS_Face()
        b.MakeFace(f, tri)
        b.Add(sh, f)
        e.Next()
    STEPControl_Controller.Init_s()
    old_schema = Interface_Static.CVal_s("write.step.schema")
    old_tess = Interface_Static.CVal_s("write.step.tessellated")
    try:
        Interface_Static.SetCVal_s("write.step.schema", "AP242DIS")
        Interface_Static.SetCVal_s("write.step.tessellated", "On")
        write_step(path, Node("ROOT", children=[Node(name, shape=sh)]))
    finally:
        Interface_Static.SetCVal_s("write.step.schema", old_schema)
        Interface_Static.SetCVal_s("write.step.tessellated", old_tess)
    return path


def add_csys(path, part_name, csys, unit_scale=1.0):
    """Insert named AXIS2_PLACEMENT_3D items into the shape representation of product ``part_name`` (as a CAD
    export writes a named coordinate system): ``csys`` {name: (origin, z, x)} in the part's local coordinates (mm;
    ``unit_scale`` converts to the file unit)."""
    import re

    txt = open(path, encoding="utf-8").read()
    pid = re.search(r"#(\d+) = PRODUCT\('" + re.escape(part_name) + r"'", txt).group(1)
    pdf = re.search(r"#(\d+) = PRODUCT_DEFINITION_FORMATION\('[^']*','[^']*',#" + pid + r"\)", txt).group(1)
    pd = re.search(r"#(\d+) = PRODUCT_DEFINITION\('[^']*','[^']*',#" + pdf + r",", txt).group(1)
    pds = re.search(r"#(\d+) = PRODUCT_DEFINITION_SHAPE\('[^']*','[^']*',#" + pd + r"\)", txt).group(1)
    rep = re.search(r"SHAPE_DEFINITION_REPRESENTATION\(#" + pds + r",#(\d+)\)", txt).group(1)
    nxt = max(int(n) for n in re.findall(r"^#(\d+) =", txt, re.M)) + 1
    new, ids = [], []
    for nm, (o, z, x) in csys.items():
        a, p, dz, dx = nxt, nxt + 1, nxt + 2, nxt + 3
        nxt += 4
        o = [unit_scale * v for v in o]
        new += [f"#{a} = AXIS2_PLACEMENT_3D('{nm}',#{p},#{dz},#{dx});",
                f"#{p} = CARTESIAN_POINT('',({o[0]!r},{o[1]!r},{o[2]!r}));",
                f"#{dz} = DIRECTION('',({float(z[0])!r},{float(z[1])!r},{float(z[2])!r}));",
                f"#{dx} = DIRECTION('',({float(x[0])!r},{float(x[1])!r},{float(x[2])!r}));"]
        ids.append(a)
    m = re.search(r"#" + rep + r" = ([A-Z_]*SHAPE_REPRESENTATION)\('([^']*)',\(([^)]*)\)", txt)
    items = m.group(3) + "," + ",".join(f"#{i}" for i in ids)
    txt = txt[:m.start(3)] + items + txt[m.end(3):]
    txt = txt.replace("ENDSEC;\nEND-ISO", "\n".join(new) + "\nENDSEC;\nEND-ISO", 1)
    open(path, "w", encoding="utf-8").write(txt)
    return path


# ---------------------------------------------------------------------------------------------- full corners

def frame_z(d):
    """A rotation whose z column is the unit vector d (a part placed with its local z along d)."""
    z = np.asarray(d, float) / np.linalg.norm(d)
    a = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = a - (a @ z) * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def _part(name, local_pt, shape, d=None):
    R = np.eye(3) if d is None else frame_z(d)
    return Node(name, placement(R, local_pt), shape=shape)


def cad_points(src_points, R, o_src):
    """Source points (ISO 8855, mm) -> CAD coordinates: r_src = Rᵀ r + o_src (s01)."""
    return {k: R.T @ np.asarray(v, float) + np.asarray(o_src, float) for k, v in src_points.items()}


def corner_parts(P, T=None):
    """Solid features for the hardpoints ``P`` (CAD frame, global mm), in CORNER coordinates of the nested
    assembly ``T`` (default T_ALL). Each feature is a part whose own origin is the hardpoint, so the numbers written
    are exact. Returns (nodes, plan): ``plan`` {key: (instance name, how)} says which feature carries each point."""
    T = T_ALL if T is None else T
    L = {k: to_local(T, v) for k, v in P.items()}
    D = lambda a, b: dir_local(T, P[b] - P[a])  # noqa: E731
    nodes, plan = [], {}

    def add(key, name, shape, d=None, how=None, at=None):
        nodes.append(_part(name, L[key] if at is None else at, shape, d))
        plan[key] = (name, how)

    # chassis-pivot bushes: a bush along the pivot axis, centred on the point
    for a, b in (("LF", "LR"), ("UF", "UR")):
        if a in P:
            add(a, f"{a}_BUSH", bush([0, 0, 0], [0, 0, 1], 9.0, 24.0), D(a, b), "cylinder_axis_mid")
            add(b, f"{b}_BUSH", tube([0, 0, 0], [0, 0, 1], 6.0, 11.0, 30.0), D(a, b), "bore")
    if "LBJ" in P:
        add("LBJ", "LBJ_BEARING", sphere_band([0, 0, 0], 11.0), None, "sphere_centre")
    if "UBJ" in P:      # a cone whose apex is the joint centre
        add("UBJ", "UBJ_TAPER", cone([0, 0, -12.0], [0, 0, 1], 6.0, 2.0, 8.0), D("UBJ", "LBJ"), "cone_apex")
    if "TRO" in P:
        add("TRO", "TRO_BOOT", torus([0, 0, 0], [0, 0, 1], 9.0, 3.0), D("TRO", "TRI"), "torus_centre")
    if "TRI" in P:
        add("TRI", "TRI_BALL", sphere([0, 0, 0], 8.0), None, "sphere_centre")
    if "WC" in P:
        add("WC", "BRAKE_DISC", bush([0, 0, 0], [0, 0, 1], 120.0, 8.0), D("WC", "SP"), "cylinder_axis_mid")
        Ls = float(np.linalg.norm(P["SP"] - P["WC"]))
        add("SP", "HUB", cylinder([0, 0, 0], [0, 0, 1], 25.0, Ls), D("WC", "SP"), "cylinder_end", at=L["WC"])
    if "CP" in P:
        add("CP", "CONTACT_MARK", box([0, 0, 0], 10.0, 10.0, 10.0), None, "vertex")
    if "PO" in P:       # two crossing pins whose axes meet at PO
        add("PO", "PO_PIN_A", bush([0, 0, 0], [1, 0, 0], 4.0, 20.0), None, "axis_axis")
        nodes.append(_part("PO_PIN_B", L["PO"], bush([0, 0, 0], [0, 1, 0], 3.0, 26.0)))
    if "PI" in P:       # a pin whose end cap's circular edge is centred on PI
        add("PI", "PI_PIN", cylinder([0, 0, -10.0], [0, 0, 1], 5.0, 10.0), D("PI", "PO"), "circle_centre")
    if "RA1" in P:
        La = float(np.linalg.norm(P["RA2"] - P["RA1"]))
        add("RA1", "ROCKER_PIVOT", cylinder([0, 0, 0], [0, 0, 1], 7.0, La), D("RA1", "RA2"), "cylinder_start")
        plan["RA2"] = ("ROCKER_PIVOT", "cylinder_end")
    if "RD" in P:       # two eyes symmetric about RD
        add("RD", "RD_EYE_A", sphere([5.0, 0, 0], 3.0), None, "midpoint", at=L["RD"])
        nodes.append(_part("RD_EYE_B", L["RD"], sphere([-5.0, 0, 0], 3.0)))
    if "DC" in P:       # a damper-eye axis through a bracket plate whose face contains DC
        add("DC", "DC_EYE", bush([0, 0, 0], [0, 0, 1], 4.0, 16.0), None, "axis_plane")
        nodes.append(_part("DC_PLATE", L["DC"], box([-15.0, -15.0, -3.0], 30.0, 30.0, 3.0)))
    if "ST" in P:
        add("ST", "TOP_MOUNT", torus([0, 0, 0], [0, 0, 1], 20.0, 6.0), D("SL", "ST"), "torus_centre")
        Lst = float(np.linalg.norm(P["ST"] - P["SL"]))
        add("SL", "STRUT_TUBE", cylinder([0, 0, 0], [0, 0, 1], 25.0, 0.6 * Lst), D("SL", "ST"), "cylinder_start")
    return nodes, plan


def dir_local(T, d):
    return np.asarray(T, float)[:3, :3].T @ np.asarray(d, float)


def plate(name, origin, normal, size=400.0, thick=5.0):
    """A square plate whose +normal face passes through ``origin`` (global, a part placed at origin)."""
    return Node(name, placement(frame_z(normal), origin), shape=box([-size / 2, -size / 2, -thick], size, size,
                                                                       thick))


def write_tree(path, tree, unit="MM"):
    """Write an XCAF tree directly (shared part labels, any placement including mirrors): ``tree`` is
    ('asm', name, [(T, child), ...]) or ('part', name, shape); a child tuple may carry a 4th item, the instance
    name. A part name used twice is one product placed twice. (After the reviewer's mk.py.)"""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Controller
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.gp import gp_Trsf

    def trsf(T):
        t = gp_Trsf()
        T = np.asarray(T, float)
        t.SetValues(*[float(v) for v in T[0, :4]], *[float(v) for v in T[1, :4]], *[float(v) for v in T[2, :4]])
        return t

    STEPControl_Controller.Init_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels = {}

    def build(node):
        kind, name = node[0], node[1]
        if name in labels:
            return labels[name]
        if kind == "part":
            lab = st.AddShape(node[2], False)
        else:
            lab = st.NewShape()
            for T, ch in node[2]:
                comp = st.AddComponent(lab, build(ch), TopLoc_Location(trsf(T)))
                if len(ch) > 3:
                    TDataStd_Name.Set_s(comp, TCollection_ExtendedString(ch[3]))
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(name))
        labels[name] = lab
        return lab

    build(tree)
    st.UpdateAssemblies()
    Interface_Static.SetCVal_s("write.step.unit", unit)
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    try:
        assert w.Transfer(doc, STEPControl_AsIs)
        assert w.Write(str(path)) == IFSelect_RetDone
    finally:
        Interface_Static.SetCVal_s("write.step.unit", "MM")
    return path
