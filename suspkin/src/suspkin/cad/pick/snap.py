"""Exact snaps from a pick, and the least-squares fits offered when a face is not analytic.

Every exact snap reads the face's analytic surface or edge through ``BRepAdaptor_Surface`` / ``BRepAdaptor_Curve``
on the located face, so the result is in the global frame of the STEP file (mm), to floating-point accuracy of the
numbers in the file. The mesh is used only by the GUI to find which face was clicked; a hit point is used only to
choose (which vertex, which circular edge, where along an axis, where on a plane), never as a coordinate source
for the analytic part of the result.

Modes (``MODES``): see ``docs/cad_pick.md`` for the accuracy each guarantees.

A mode that does not match the face's surface is refused with a clear message (status ``refused``, s12 status
INPUT_OUT_OF_RANGE): a non-analytic face (B-spline, Bézier, surface of revolution, tessellated, …) is "not an
exact sphere/cylinder/…" with the fit mode to use instead; a fit is labelled ``fit``, never ``exact``, and carries
its RMS and maximum residual. ``snap`` never raises: an unexpected OpenCascade failure is status ``error``.
"""
from __future__ import annotations

import copy

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.cad.pick.assembly import ANALYTIC, Assembly, FaceInfo, FaceRef
from suspkin.status import Status

Arr = NDArray[np.float64]

EXACT_MODES: dict[str, str] = {
    "sphere_centre": "centre of a spherical face",
    "cylinder_axis_mid": "cylinder axis at the mid-plane of the face's axial extent",
    "cylinder_axis_at": "cylinder axis point nearest the hit point, or at the face's start / end along the axis",
    "circle_centre": "centre of a circular edge of the face (the edge nearest the hit, or the chosen edge)",
    "vertex": "the B-rep vertex of the face nearest the hit point",
    "torus_centre": "centre of a toroidal face (on its axis)",
    "cone_apex": "apex of a conical face (with the cone axis)",
    "cone_axis_at": "cone axis point nearest the hit point",
    "plane_point": "the hit point projected onto the face's exact plane (with the plane)",
    "surface_point": "the hit point moved onto the face's exact surface (any surface): a point on a surface, not a "
                     "joint centre",
    "axis_extent": "axis of a face of revolution (cylinder, cone, torus, surface of revolution) at the mid-plane, "
                   "start or end of the face's axial extent",
}
FIT_MODES: dict[str, str] = {
    "sphere_fit": "least-squares sphere centre on points of the face's surface (labelled fit)",
    "cylinder_fit": "least-squares cylinder axis on points of the face, at the mid-plane of their extent (fit)",
    "circle_fit": "least-squares circle centre on points of the edge nearest the hit (fit)",
}
MODES: dict[str, str] = {**EXACT_MODES, **FIT_MODES, "csys_origin": "origin of a named coordinate system"}

#: the surface each exact mode needs, and the fit to offer on a non-analytic face
_NEEDS = {"sphere_centre": ("sphere", "sphere_fit"), "cylinder_axis_mid": ("cylinder", "cylinder_fit"),
          "cylinder_axis_at": ("cylinder", "cylinder_fit"), "torus_centre": ("torus", None),
          "cone_apex": ("cone", None), "cone_axis_at": ("cone", None), "plane_point": ("plane", None)}
_FOR_SURFACE = {"sphere": ["sphere_centre"], "cylinder": ["cylinder_axis_mid", "cylinder_axis_at"],
                "torus": ["torus_centre"], "cone": ["cone_apex", "cone_axis_at"], "plane": ["plane_point"]}
#: the surfaces that have an axis of revolution (``axis_extent``)
_REVOLVED = ("cylinder", "cone", "torus", "revolution")


@dataclass
class SnapResult:
    """Outcome of a snap.

    ``status``: 'exact' (from the analytic geometry), 'fit' (least squares, with residuals), 'refused' (the mode
    does not apply; ``message`` says why and ``suggestion`` what to use instead) or 'error'. ``point`` (mm, global
    STEP frame); ``axis`` (origin, unit direction) for axis modes; ``plane`` (origin, unit normal) for
    ``plane_point``; ``radius`` (mm) where one exists; ``residual_rms_mm`` / ``residual_max_mm`` for fits;
    ``gap_mm`` for ``axis_axis``; ``recipe`` how to recompute it (face reference, mode, hit, end, edge, or the
    inputs of a two-pick combination), used by ``save_picks`` and ``relocate``."""

    status: str
    mode: str
    message: str = ""
    point: Arr | None = None
    axis: tuple[Arr, Arr] | None = None
    plane: tuple[Arr, Arr] | None = None
    radius: float | None = None
    residual_rms_mm: float | None = None
    residual_max_mm: float | None = None
    gap_mm: float | None = None
    suggestion: str | None = None
    surface: str | None = None
    recipe: dict[str, Any] = field(default_factory=dict)
    details: dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        """True for an exact snap or a fit (a point is available)."""
        return self.status in ("exact", "fit", "typed") and self.point is not None

    @property
    def exact(self) -> bool:
        return self.status == "exact"

    @property
    def status_code(self) -> Status:
        """The s12 status: OK for exact and fit, INPUT_OUT_OF_RANGE when refused, SUBROUTINE_FAILED on error."""
        return {"exact": Status.OK, "fit": Status.OK, "refused": Status.INPUT_OUT_OF_RANGE}.get(
            self.status, Status.SUBROUTINE_FAILED)

    def to_dict(self) -> dict[str, Any]:
        """Plain data (lists and floats) for YAML / JSON."""
        def v(x: Any) -> Any:
            return None if x is None else [float(c) for c in np.asarray(x, float)]
        d: dict[str, Any] = {"status": self.status, "mode": self.mode, "exact": self.exact,
                             "point": v(self.point), "message": self.message}
        if self.axis is not None:
            d["axis"] = {"origin": v(self.axis[0]), "direction": v(self.axis[1])}
        if self.plane is not None:
            d["plane"] = {"origin": v(self.plane[0]), "normal": v(self.plane[1])}
        for k in ("radius", "residual_rms_mm", "residual_max_mm", "gap_mm", "suggestion", "surface"):
            if getattr(self, k) is not None:
                d[k] = getattr(self, k) if isinstance(getattr(self, k), str) else float(getattr(self, k))
        d["recipe"] = self.recipe
        return d


def _xyz(p) -> Arr:  # noqa: ANN001
    return np.array([p.X(), p.Y(), p.Z()], dtype=float)


def _unit(v: Arr) -> Arr:
    return np.asarray(v, float) / np.linalg.norm(v)


def _refused(mode: str, msg: str, suggestion: str | None = None, surface: str | None = None,
             recipe: dict | None = None) -> SnapResult:
    return SnapResult("refused", mode, msg, suggestion=suggestion, surface=surface, recipe=dict(recipe or {}))


def _hit(hit_point: Any) -> Arr | None:
    if hit_point is None:
        return None
    try:
        h = np.asarray(hit_point, float).reshape(3)
    except (TypeError, ValueError):
        return None
    return h if np.all(np.isfinite(h)) else None


# ---------------------------------------------------------------------------------------------- geometry helpers

def _edges(face) -> list:  # noqa: ANN001
    import OCP.OCP.collections as C
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS

    m = C.IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher()
    TopExp.MapShapes_s(face, TopAbs_EDGE, m)
    return [TopoDS.Edge(m.FindKey(i)) for i in range(1, m.Size() + 1)]


def _vertices(face) -> list[Arr]:  # noqa: ANN001
    import OCP.OCP.collections as C
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_VERTEX
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS

    m = C.IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher()
    TopExp.MapShapes_s(face, TopAbs_VERTEX, m)
    return [_xyz(BRep_Tool.Pnt_s(TopoDS.Vertex(m.FindKey(i)))) for i in range(1, m.Size() + 1)]


def _curve_type(c) -> str:  # noqa: ANN001
    from OCP.GeomAbs import GeomAbs_CurveType as K

    return {K.GeomAbs_Line: "line", K.GeomAbs_Circle: "circle", K.GeomAbs_Ellipse: "ellipse",
            K.GeomAbs_BSplineCurve: "bspline", K.GeomAbs_BezierCurve: "bezier"}.get(c.GetType(), "other")


def _extremes_on_curve(c, f) -> tuple[float, float]:  # noqa: ANN001
    """min and max of a scalar f(point) along an edge curve: samples, then a bounded refinement of each extreme."""
    from scipy.optimize import minimize_scalar

    a, b = c.FirstParameter(), c.LastParameter()
    us = np.linspace(a, b, 129)
    vals = np.array([f(_xyz(c.Value(float(u)))) for u in us])
    out = []
    for sgn in (1.0, -1.0):
        k = int(np.argmin(sgn * vals))
        lo, hi = us[max(k - 1, 0)], us[min(k + 1, len(us) - 1)]
        best = sgn * vals[k]
        if hi > lo:
            r = minimize_scalar(lambda u: sgn * f(_xyz(c.Value(float(u)))), bounds=(lo, hi), method="bounded",
                                options={"xatol": 1e-14 * max(1.0, abs(b - a))})
            best = min(best, float(r.fun))
        out.append(sgn * best)
    return out[0], out[1]


def axial_extent(face, o: Arr, d: Arr) -> tuple[float, float, str]:  # noqa: ANN001
    """(t_min, t_max) of the face along the axis o + t d, from its boundary edges: closed form for circles and lines
    (the usual bush or bore), a refined search on other edge curves. ``how`` is 'closed form' or 'search'."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRep import BRep_Tool

    lo, hi, how = math.inf, -math.inf, "closed form"
    for e in _edges(face):
        if BRep_Tool.Degenerated_s(e):
            continue
        c = BRepAdaptor_Curve(e)
        kind = _curve_type(c)
        if kind == "line":
            ts = [(_xyz(c.Value(c.FirstParameter())) - o) @ d, (_xyz(c.Value(c.LastParameter())) - o) @ d]
        elif kind == "circle":
            ci = c.Circle()
            C0 = _xyz(ci.Location())
            X, Y = _xyz(ci.XAxis().Direction()), _xyz(ci.YAxis().Direction())
            r = ci.Radius()
            ax, ay = r * (X @ d), r * (Y @ d)
            base = (C0 - o) @ d
            u0, u1 = c.FirstParameter(), c.LastParameter()
            cand = [u0, u1]
            if math.hypot(ax, ay) > 0.0:
                us = math.atan2(ay, ax)
                for k in range(-2, 4):
                    for u in (us + k * math.pi,):
                        if u0 <= u <= u1:
                            cand.append(u)
            ts = [base + ax * math.cos(u) + ay * math.sin(u) for u in cand]
        else:
            how = "search"
            ts = list(_extremes_on_curve(c, lambda p: float((p - o) @ d)))
        lo, hi = min(lo, *ts), max(hi, *ts)
    return float(lo), float(hi), how


def _face_samples(face, n: int = 25) -> tuple[Arr, Arr | None]:  # noqa: ANN001
    """Points of a face (global, mm), with surface normals where a surface exists: a UV grid kept inside the face
    (``BRepClass_FaceClassifier``), or the triangulation nodes of a face without a surface."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepLProp import BRepLProp_SLProps
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    from OCP.TopLoc import TopLoc_Location
    from OCP.gp import gp_Pnt2d

    if BRep_Tool.Surface_s(face) is None:
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            return np.zeros((0, 3)), None
        tr = loc.Transformation()
        P = np.array([_xyz(tri.Node(i).Transformed(tr)) for i in range(1, tri.NbNodes() + 1)], float)
        T = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], int) - 1
        N = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
        N = N[np.linalg.norm(N, axis=1) > 0]
        return P, N / np.linalg.norm(N, axis=1)[:, None]
    s = BRepAdaptor_Surface(face)
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face)
    pts, nrm = [], []
    for u in np.linspace(u0, u1, n):
        for v in np.linspace(v0, v1, n):
            st = BRepClass_FaceClassifier(face, gp_Pnt2d(float(u), float(v)), 1e-9).State()
            if st not in (TopAbs_IN, TopAbs_ON):
                continue
            pts.append(_xyz(s.Value(float(u), float(v))))
            pr = BRepLProp_SLProps(s, float(u), float(v), 1, 1e-9)
            nrm.append(_xyz(pr.Normal()) if pr.IsNormalDefined() else np.full(3, np.nan))
    P, N = np.asarray(pts, float).reshape(-1, 3), np.asarray(nrm, float).reshape(-1, 3)
    return P, N[np.all(np.isfinite(N), axis=1)]


def _fit_sphere(P: Arr) -> tuple[Arr, float, Arr]:
    from scipy.optimize import least_squares

    A = np.column_stack([2 * P, np.ones(len(P))])
    sol = np.linalg.lstsq(A, np.einsum("ij,ij->i", P, P), rcond=None)[0]
    c0 = sol[:3]
    r0 = float(np.sqrt(max(sol[3] + c0 @ c0, 0.0)))
    res = least_squares(lambda x: np.linalg.norm(P - x[:3], axis=1) - x[3], np.r_[c0, r0], xtol=1e-15, ftol=1e-15,
                        gtol=1e-15)
    c, r = res.x[:3], float(res.x[3])
    return c, r, np.linalg.norm(P - c, axis=1) - r


def _perp_basis(d: Arr) -> tuple[Arr, Arr]:
    a = np.array([1.0, 0.0, 0.0]) if abs(d[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = _unit(a - (a @ d) * d)
    return e1, np.cross(d, e1)


def _fit_circle_2d(Q: Arr) -> tuple[Arr, float]:
    A = np.column_stack([2 * Q, np.ones(len(Q))])
    sol = np.linalg.lstsq(A, np.einsum("ij,ij->i", Q, Q), rcond=None)[0]
    return sol[:2], float(np.sqrt(max(sol[2] + sol[:2] @ sol[:2], 0.0)))


def _fit_cylinder(P: Arr, N: Arr | None) -> tuple[Arr, Arr, float, Arr]:
    """Axis point, unit axis, radius and radial residuals of a least-squares cylinder. Start: the axis is the
    direction most perpendicular to the normals (smallest eigenvector of Σ n nᵀ), or the principal direction."""
    from scipy.optimize import least_squares

    if N is not None and len(N) >= 3:
        d0 = np.linalg.eigh(N.T @ N)[1][:, 0]
    else:
        d0 = np.linalg.eigh(np.cov((P - P.mean(0)).T))[1][:, -1]
    d0 = _unit(d0)
    e1, e2 = _perp_basis(d0)
    m = P.mean(0)
    Q = np.column_stack([(P - m) @ e1, (P - m) @ e2])
    c2, r0 = _fit_circle_2d(Q)

    def unpack(x: Arr) -> tuple[Arr, Arr]:
        d = _unit(d0 + x[0] * e1 + x[1] * e2)
        o = m + x[2] * e1 + x[3] * e2
        return o, d

    def resid(x: Arr) -> Arr:
        o, d = unpack(x)
        w = P - o
        return np.linalg.norm(w - np.outer(w @ d, d), axis=1) - x[4]

    sol = least_squares(resid, np.r_[0.0, 0.0, c2[0], c2[1], r0], xtol=1e-15, ftol=1e-15, gtol=1e-15)
    o, d = unpack(sol.x)
    return o, d, float(sol.x[4]), resid(sol.x)


def _fit_circle_3d(P: Arr) -> tuple[Arr, Arr, float, Arr]:
    m = P.mean(0)
    n = np.linalg.svd(P - m)[2][-1]
    e1, e2 = _perp_basis(_unit(n))
    Q = np.column_stack([(P - m) @ e1, (P - m) @ e2])
    c2, r = _fit_circle_2d(Q)
    c = m + c2[0] * e1 + c2[1] * e2
    w = P - c
    z = w @ n
    radial = np.linalg.norm(w - np.outer(z, n), axis=1)
    return c, _unit(n), r, np.sqrt((radial - r) ** 2 + z ** 2)


def _edge_points(e, n: int = 96) -> Arr:  # noqa: ANN001
    from OCP.BRepAdaptor import BRepAdaptor_Curve

    c = BRepAdaptor_Curve(e)
    return np.array([_xyz(c.Value(float(u))) for u in np.linspace(c.FirstParameter(), c.LastParameter(), n)])


def _closest_on_face(face, h: Arr) -> Arr:  # noqa: ANN001
    """The point of the exact face nearest ``h``."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.gp import gp_Pnt

    d = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, h))).Vertex(), face)
    if not d.IsDone() or d.NbSolution() < 1:
        raise RuntimeError("no closest point on the face")
    return _xyz(d.PointOnShape2(1))


def _dist_to_face(face, h: Arr) -> float:  # noqa: ANN001
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.gp import gp_Pnt

    d = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, h))).Vertex(), face)
    return float(d.Value()) if d.IsDone() else math.nan


# ---------------------------------------------------------------------------------------------- snap

def snap(assembly: Assembly, face_ref: "int | FaceRef | Mapping[str, Any] | FaceInfo", mode: str,
         hit_point: Sequence[float] | None = None, *, end: str | None = None, edge: int | None = None,
         hit_tol_mm: float = 1.0) -> SnapResult:
    """Snap a pick on face ``face_ref`` to exact geometry (global STEP frame, mm). Never raises.

    ``mode``: a key of ``MODES``. ``hit_point``: the clicked point on the mesh (global, mm), needed by
    ``cylinder_axis_at`` / ``cone_axis_at`` (unless ``end``), ``circle_centre`` (unless ``edge`` or a single
    circular edge), ``vertex`` and ``plane_point``; a hit farther than ``hit_tol_mm`` from the face is refused
    (wrong face). ``end``: 'start' or 'end' of the face along the cylinder axis direction for
    ``cylinder_axis_at``. ``edge``: 1-based index of the edge within the face for ``circle_centre`` /
    ``circle_fit``."""
    if edge is not None and (isinstance(edge, bool) or not isinstance(edge, (int, np.integer))):
        return _refused(str(mode), f"edge must be an integer edge index (1-based within the face), got {edge!r}")
    try:
        r = _snap(assembly, face_ref, mode, hit_point, end, None if edge is None else int(edge), hit_tol_mm)
    except Exception as exc:  # noqa: BLE001 - the GUI must get a status, never a traceback (s12 "Fail safely")
        return SnapResult("error", str(mode), f"snap failed: {type(exc).__name__}: {exc}")
    return _stamp(assembly, r)


def _stamp(assembly: Assembly, r: SnapResult) -> SnapResult:
    """Record in the recipe the STEP file the pick was made on (its sha256) and the snapped point, which
    ``relocate`` maps through the part's new placement to verify that the same feature was found."""
    if r.ok:
        r.recipe["step_sha256"] = getattr(assembly, "sha256", None)
        r.recipe["point"] = [float(c) for c in r.point]
    return r


def _snap(asm: Assembly, face_ref: Any, mode: str, hit_point: Any, end: str | None, edge: int | None,
          hit_tol: float) -> SnapResult:
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    fi = asm.face(face_ref)
    if mode not in MODES or mode == "csys_origin":
        known = ", ".join(m for m in MODES if m != "csys_origin")
        return _refused(str(mode), f"unknown snap mode '{mode}' (modes: {known}"
                                   "; a coordinate system: csys_point)")
    if fi is None:
        return _refused(mode, f"no such face: {face_ref!r}")
    h = _hit(hit_point)
    if hit_point is not None and h is None:
        return _refused(mode, "hit_point must be a finite 3-vector (mm, global)")
    recipe: dict[str, Any] = {"face": fi.ref.to_dict() if fi.ref else {}, "mode": mode}
    if h is not None:
        recipe["hit"] = [float(c) for c in h]
    if end is not None:
        recipe["end"] = end
    if edge is not None:
        recipe["edge"] = int(edge)
    kind = fi.surface
    base: dict[str, Any] = {"surface": kind, "recipe": recipe}

    def res(status: str, msg: str, **kw: Any) -> SnapResult:
        r = SnapResult(status, mode, msg, **base, **kw)
        return r

    # ---------------- exact modes on a surface type
    if mode in _NEEDS:
        want, fit = _NEEDS[mode]
        if kind != want:
            if kind in ANALYTIC:
                alt = ", ".join(_FOR_SURFACE.get(kind, []))
                return _refused(mode, f"not an exact {want}: face {fi.id} is a {kind}; exact snap refused"
                                      + (f" (modes for a {kind}: {alt})" if alt else ""), surface=kind, recipe=recipe)
            fb = (f". Fallback: mode '{fit}' (a least-squares fit, residual reported, labelled fit, not exact)"
                  if fit else "")
            return _refused(mode, f"not an exact {want}: face {fi.id} is a {kind} surface, not an analytic {want}; "
                                  f"exact snap refused{fb}", suggestion=fit, surface=kind, recipe=recipe)
    if h is not None:
        dh = _dist_to_face(fi.face, h)
        if not dh <= hit_tol:
            return _refused(mode, f"the hit point is {dh:.3g} mm from face {fi.id} (more than {hit_tol:g} mm): "
                                  "wrong face or wrong frame?", surface=kind, recipe=recipe)
        base["details"] = {"hit_to_face_mm": dh}
    # ---------------- fits (any face; labelled fit)
    if mode in FIT_MODES:
        return _fit(fi, mode, h, edge, res)
    s = BRepAdaptor_Surface(fi.face) if kind != "tessellated" else None
    if mode == "axis_extent":
        if kind not in _REVOLVED:
            return _refused(mode, f"not a face of revolution: face {fi.id} is a {kind}; exact snap refused",
                            surface=kind, recipe=recipe)
        if end not in (None, "start", "end"):
            return _refused(mode, "end must be 'start' or 'end' (or none: the mid-plane)", surface=kind, recipe=recipe)
        ax = {"cylinder": lambda: s.Cylinder().Axis(), "cone": lambda: s.Cone().Axis(),
              "torus": lambda: s.Torus().Axis(), "revolution": lambda: s.AxeOfRevolution()}[kind]()
        o, d = _xyz(ax.Location()), _unit(_xyz(ax.Direction()))
        t0, t1, how = axial_extent(fi.face, o, d)
        base["details"] = dict(base.get("details", {}), axial_extent=[t0, t1], length_mm=t1 - t0, extent_from=how)
        t = 0.5 * (t0 + t1) if end is None else (t0 if end == "start" else t1)
        p = o + t * d
        return res("exact", f"axis of the {kind} face at its axial {end or 'mid-plane'} ({how})", point=p, axis=(p, d))
    if mode == "sphere_centre":
        sp = s.Sphere()
        return res("exact", "sphere centre (analytic)", point=_xyz(sp.Location()), radius=float(sp.Radius()))
    if mode in ("cylinder_axis_mid", "cylinder_axis_at"):
        cy = s.Cylinder()
        o, d = _xyz(cy.Axis().Location()), _unit(_xyz(cy.Axis().Direction()))
        t0, t1, how = axial_extent(fi.face, o, d)
        det = dict(base.get("details", {}), axial_extent=[t0, t1], length_mm=t1 - t0, extent_from=how)
        base["details"] = det
        if mode == "cylinder_axis_mid":
            p = o + 0.5 * (t0 + t1) * d
            return res("exact", f"cylinder axis at the mid-plane of the face ({how})", point=p, axis=(p, d),
                       radius=float(cy.Radius()))
        if end is not None:
            if end not in ("start", "end"):
                return _refused(mode, "end must be 'start' or 'end'", surface=kind, recipe=recipe)
            p = o + (t0 if end == "start" else t1) * d
            return res("exact", f"cylinder axis at the face {end} ({how})", point=p, axis=(p, d),
                       radius=float(cy.Radius()))
        if h is None:
            return _refused(mode, "cylinder_axis_at needs hit_point or end='start' | 'end'", surface=kind,
                            recipe=recipe)
        t = float((h - o) @ d)
        p = o + t * d
        base["details"]["within_face"] = bool(t0 - 1e-9 <= t <= t1 + 1e-9)
        return res("exact", "cylinder axis point nearest the hit (exact axis; position along it from the hit)",
                   point=p, axis=(p, d), radius=float(cy.Radius()))
    if mode == "torus_centre":
        to = s.Torus()
        c = _xyz(to.Location())
        base["details"] = dict(base.get("details", {}), minor_radius=float(to.MinorRadius()))
        return res("exact", "torus centre (analytic)", point=c, axis=(c, _unit(_xyz(to.Axis().Direction()))),
                   radius=float(to.MajorRadius()))
    if mode in ("cone_apex", "cone_axis_at"):
        co = s.Cone()
        ap, d = _xyz(co.Apex()), _unit(_xyz(co.Axis().Direction()))
        det = dict(base.get("details", {}), semi_angle_deg=math.degrees(co.SemiAngle()))
        base["details"] = det
        if mode == "cone_apex":
            return res("exact", "cone apex (analytic), with the cone axis", point=ap, axis=(ap, d))
        if h is None:
            return _refused(mode, "cone_axis_at needs hit_point", surface=kind, recipe=recipe)
        p = ap + float((h - ap) @ d) * d
        return res("exact", "cone axis point nearest the hit", point=p, axis=(p, d))
    if mode == "plane_point":
        if h is None:
            return _refused(mode, "plane_point needs hit_point", surface=kind, recipe=recipe)
        pl = s.Plane()
        o, n = _xyz(pl.Location()), _unit(_xyz(pl.Axis().Direction()))
        p = h - float((h - o) @ n) * n
        return res("exact", "hit projected onto the exact plane (normal exact; in-plane position from the hit)",
                   point=p, plane=(p, n))
    if mode == "surface_point":
        if h is None:
            return _refused(mode, "surface_point needs hit_point", surface=kind, recipe=recipe)
        return res("exact", "the click on the exact face: a point on a surface, not a joint centre",
                   point=_closest_on_face(fi.face, h))
    if mode == "circle_centre":
        return _circle(fi, h, edge, res, recipe)
    if mode == "vertex":
        V = _vertices(fi.face)
        if not V:
            return _refused(mode, f"face {fi.id} has no vertex", surface=kind, recipe=recipe)
        if h is None and len(V) > 1:
            return _refused(mode, f"vertex needs hit_point (face {fi.id} has {len(V)} vertices)", surface=kind,
                            recipe=recipe)
        k = 0 if h is None else int(np.argmin([np.linalg.norm(v - h) for v in V]))
        return res("exact", "B-rep vertex nearest the hit", point=V[k])
    return _refused(mode, f"mode {mode} not handled")  # pragma: no cover


def _circle(fi: FaceInfo, h: Arr | None, edge: int | None, res: Any, recipe: dict) -> SnapResult:
    from OCP.BRepAdaptor import BRepAdaptor_Curve

    E = _edges(fi.face)
    circles = []
    others = 0
    for i, e in enumerate(E, start=1):
        c = BRepAdaptor_Curve(e)
        if _curve_type(c) == "circle":
            circles.append((i, c.Circle()))
        elif _curve_type(c) in ("bspline", "bezier", "ellipse", "other"):
            others += 1
    if edge is not None:
        hit = [c for c in circles if c[0] == edge]
        if not 1 <= edge <= len(E):
            return _refused("circle_centre", f"face {fi.id} has {len(E)} edges; edge {edge} does not exist",
                            surface=fi.surface, recipe=recipe)
        if not hit:
            return _refused("circle_centre", f"not an exact circle: edge {edge} of face {fi.id} is not a circular "
                                             "edge. Fallback: mode 'circle_fit' (least squares, labelled fit)",
                            suggestion="circle_fit", surface=fi.surface, recipe=recipe)
        i, ci = hit[0]
    else:
        if not circles:
            fb = ". Fallback: mode 'circle_fit' (least squares, labelled fit)" if others else ""
            return _refused("circle_centre", f"not an exact circle: face {fi.id} has no circular edge{fb}",
                            suggestion="circle_fit" if others else None, surface=fi.surface, recipe=recipe)
        if h is None and len(circles) > 1:
            return _refused("circle_centre", f"face {fi.id} has {len(circles)} circular edges: give hit_point or "
                                             "edge", surface=fi.surface, recipe=recipe)
        if h is None:
            i, ci = circles[0]
        else:
            def dist(ci: Any) -> float:
                C, n = _xyz(ci.Location()), _unit(_xyz(ci.Axis().Direction()))
                q = h - C
                z = q @ n
                return math.hypot(z, np.linalg.norm(q - z * n) - ci.Radius())
            i, ci = min(circles, key=lambda t: dist(t[1]))
    C = _xyz(ci.Location())
    r = res("exact", f"centre of circular edge {i} (analytic)", point=C, axis=(C, _unit(_xyz(ci.Axis().Direction()))),
            radius=float(ci.Radius()))
    r.details = dict(r.details, edge=i)
    return r


def _fit(fi: FaceInfo, mode: str, h: Arr | None, edge: int | None, res: Any) -> SnapResult:
    if mode == "circle_fit":
        E = _edges(fi.face)
        if not E:
            return _refused(mode, f"face {fi.id} has no edge", surface=fi.surface)
        if edge is not None:
            if not 1 <= edge <= len(E):
                return _refused(mode, f"face {fi.id} has {len(E)} edges; edge {edge} does not exist",
                                surface=fi.surface)
            k = edge
        elif h is None:
            if len(E) > 1:
                return _refused(mode, f"circle_fit needs hit_point or edge (face {fi.id} has {len(E)} edges)",
                                surface=fi.surface)
            k = 1
        else:
            k = 1 + int(np.argmin([np.min(np.linalg.norm(_edge_points(e) - h, axis=1)) for e in E]))
        P = _edge_points(E[k - 1])
        c, n, r, rr = _fit_circle_3d(P)
        size = _size(P)
        if not np.isfinite(r) or r > DEGENERATE_RATIO * size:
            return _refused(mode, f"degenerate fit: circle radius {r:.4g} mm against an edge {size:.4g} mm long "
                                  "(a nearly straight edge is not a circle); nothing fitted", surface=fi.surface)
        dense = _fit_circle_3d_resid(_edge_points(E[k - 1], DENSE_EDGE), c, n, r)
        out = res("fit", f"least-squares circle on edge {k} (fit, not exact)", point=c, axis=(c, n), radius=r,
                  residual_rms_mm=float(np.sqrt(np.mean(rr ** 2))),
                  residual_max_mm=float(max(np.max(np.abs(rr)), np.max(np.abs(dense)))))
        out.details = dict(out.details, edge=k, n_samples=len(P), max_from=f"{DENSE_EDGE} dense edge samples")
        return out
    P, N = _face_samples(fi.face)
    if len(P) < 8:
        return _refused(mode, f"face {fi.id}: too few surface points for a fit ({len(P)})", surface=fi.surface)
    size = _size(P)
    if mode == "sphere_fit":
        c, r, rr = _fit_sphere(P)
        if not np.isfinite(r) or r > DEGENERATE_RATIO * size:
            return _refused(mode, f"degenerate fit: sphere radius {r:.4g} mm against a face {size:.4g} mm across "
                                  "(a nearly flat face is not a sphere); nothing fitted", surface=fi.surface)
        fn = lambda Q: np.linalg.norm(Q - c, axis=1) - r  # noqa: E731
        out = res("fit", "least-squares sphere (fit, not exact)", point=c, radius=r,
                  residual_rms_mm=float(np.sqrt(np.mean(rr ** 2))))
    else:
        o, d, r, rr = _fit_cylinder(P, N)
        if not np.isfinite(r) or r > DEGENERATE_RATIO * size:
            return _refused(mode, f"degenerate fit: cylinder radius {r:.4g} mm against a face {size:.4g} mm across "
                                  "(a nearly flat face is not a cylinder); nothing fitted", surface=fi.surface)
        t = (P - o) @ d
        p = o + 0.5 * (t.min() + t.max()) * d

        def fn(Q: Arr) -> Arr:
            w = Q - o
            return np.linalg.norm(w - np.outer(w @ d, d), axis=1) - r
        out = res("fit", "least-squares cylinder axis at the mid-plane of the sampled extent (fit, not exact)",
                  point=p, axis=(p, d), radius=r, residual_rms_mm=float(np.sqrt(np.mean(rr ** 2))))
    mx, how = _dense_max(fi.face, fn)
    out.residual_max_mm = float(max(mx, np.max(np.abs(rr))))
    out.details = dict(out.details, n_samples=len(P), max_from=how,
                       rms_from=f"{len(P)} samples on a uniform UV grid (parameter-weighted)")
    return out


#: a fitted radius beyond this multiple of the sampled size means a nearly flat (degenerate) fit
DEGENERATE_RATIO = 10.0
DENSE_GRID = 81
DENSE_EDGE = 400


def _size(P: Arr) -> float:
    return float(np.linalg.norm(P.max(0) - P.min(0))) if len(P) else 0.0


def _fit_circle_3d_resid(P: Arr, c: Arr, n: Arr, r: float) -> Arr:
    w = P - c
    z = w @ n
    return np.sqrt((np.linalg.norm(w - np.outer(z, n), axis=1) - r) ** 2 + z ** 2)


def _dense_max(face, fn) -> tuple[float, str]:  # noqa: ANN001
    """The largest |residual| over the face: a dense UV grid (kept inside the face), dense samples of every boundary
    edge, then a bounded local refinement from the three worst grid points. A face without a surface uses all its
    triangulation nodes."""
    from scipy.optimize import minimize

    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    from OCP.gp import gp_Pnt2d

    if BRep_Tool.Surface_s(face) is None:
        P, _ = _face_samples(face)
        return float(np.max(np.abs(fn(P)))), "every triangulation node"
    s = BRepAdaptor_Surface(face)
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face)

    def inside(u: float, v: float) -> bool:
        return BRepClass_FaceClassifier(face, gp_Pnt2d(float(u), float(v)), 1e-9).State() in (TopAbs_IN, TopAbs_ON)

    uv, pts = [], []
    for u in np.linspace(u0, u1, DENSE_GRID):
        for v in np.linspace(v0, v1, DENSE_GRID):
            if inside(u, v):
                uv.append((u, v))
                pts.append(_xyz(s.Value(float(u), float(v))))
    best = 0.0
    if pts:
        res = np.abs(fn(np.asarray(pts)))
        best = float(res.max())
        for k in np.argsort(res)[-3:]:
            f = lambda x: -abs(float(fn(_xyz(s.Value(float(x[0]), float(x[1])))[None])[0])) \
                if inside(x[0], x[1]) else 0.0  # noqa: E731
            try:
                r = minimize(f, np.asarray(uv[k]), method="L-BFGS-B", bounds=[(u0, u1), (v0, v1)])
                best = max(best, -float(r.fun))
            except Exception:  # noqa: BLE001 - the refinement is an improvement only
                pass
    for e in _edges(face):
        try:
            best = max(best, float(np.max(np.abs(fn(_edge_points(e, DENSE_EDGE))))))
        except Exception:  # noqa: BLE001 - a degenerate edge
            pass
    return best, f"{DENSE_GRID}x{DENSE_GRID} UV grid + {DENSE_EDGE} samples per edge + local refinement"


# ---------------------------------------------------------------------------------------------- coordinate systems

def csys_point(assembly: Assembly, name: str, instance: str | None = None, occurrence: int | None = None
               ) -> SnapResult:
    """The origin of a named coordinate system as a pick (exact: the numbers of the STEP placement), with its z
    axis as ``axis``. Refused when the name is unknown or names several placements and ``instance`` /
    ``occurrence`` do not single one out. Never raises."""
    if not isinstance(name, str) or not isinstance(assembly, Assembly):
        return _refused("csys_origin", "csys_point needs an assembly and a coordinate-system name")
    cands = [c for c in assembly.csys if c.name == name and (instance is None or c.instance == instance)
             and (occurrence is None or c.occurrence == occurrence)]
    recipe = {"csys": name, "instance": instance, "occurrence": occurrence}
    if not cands:
        return _refused("csys_origin", f"no coordinate system named '{name}'"
                        + (f" in {instance}" if instance else "") + f" ({assembly.csys_note})", recipe=recipe)
    if len(cands) > 1:
        where = ", ".join(f"{c.instance}#{c.occurrence}" for c in cands)
        return _refused("csys_origin", f"coordinate system '{name}' is placed {len(cands)} times ({where}): give "
                                       "instance and occurrence", recipe=recipe)
    c = cands[0]
    recipe = {"csys": name, "instance": c.instance, "occurrence": c.occurrence,
              "placement": [[float(x) for x in row] for row in c.placement]} if c.placement is not None else \
        {"csys": name, "instance": c.instance, "occurrence": c.occurrence}
    return _stamp(assembly, SnapResult("exact", "csys_origin", f"origin of coordinate system '{name}' ({c.instance})",
                                       point=c.origin.copy(), axis=(c.origin.copy(), c.axes[2].copy()),
                                       surface="csys", recipe=recipe,
                                       details={"axes": c.axes.tolist(), "product": c.product}))


# ---------------------------------------------------------------------------------------------- two picks

def _combo_check(kind: str, rs: Sequence[Any]) -> SnapResult | None:
    """A refusal when an input is not a successful ``SnapResult`` or the inputs come from different STEP files."""
    if not all(isinstance(r, SnapResult) for r in rs):
        return _refused(kind, f"{kind} needs SnapResult inputs", recipe={"combine": kind})
    if not all(r.ok for r in rs):
        return _refused(kind, f"{kind} needs successful picks", recipe={"combine": kind})
    shas = {r.recipe.get("step_sha256") for r in rs} - {None}
    if len(shas) > 1:
        return _refused(kind, f"{kind}: the picks come from different STEP files", recipe={"combine": kind})
    return None


def _combo_status(*rs: SnapResult) -> str:
    return "exact" if all(r.exact for r in rs) else "fit"


def _combo_res(rs: Sequence[SnapResult], mode: str) -> dict[str, Any]:
    fits = [r for r in rs if r.status == "fit"]
    out: dict[str, Any] = {}
    if fits:
        out["residual_rms_mm"] = max(r.residual_rms_mm or 0.0 for r in fits)
        out["residual_max_mm"] = max(r.residual_max_mm or 0.0 for r in fits)
    out["recipe"] = {"combine": mode, "inputs": [r.recipe for r in rs]}
    sha = next((r.recipe.get("step_sha256") for r in rs if r.recipe.get("step_sha256")), None)
    if sha:
        out["recipe"]["step_sha256"] = sha
    return out


def midpoint(a: SnapResult, b: SnapResult) -> SnapResult:
    """Midpoint of two picks (exact when both are exact). Never raises."""
    bad = _combo_check("midpoint", (a, b))
    if bad is not None:
        return bad
    out = SnapResult(_combo_status(a, b), "midpoint", "midpoint of two picks", point=0.5 * (a.point + b.point),
                     details={"separation_mm": float(np.linalg.norm(a.point - b.point))},
                     **_combo_res([a, b], "midpoint"))
    out.recipe["point"] = [float(c) for c in out.point]
    return out


def axis_axis(a: SnapResult, b: SnapResult, at: str = "mid", parallel_tol: float = 1e-9) -> SnapResult:
    """Closest points of two axes (``at``: 'mid' their midpoint, 'a' or 'b' the closest point on that axis); the
    gap between the axes is ``gap_mm``. Refused for parallel axes (no unique closest point). Never raises."""
    bad = _combo_check("axis_axis", (a, b))
    if bad is not None:
        return bad
    if a.axis is None or b.axis is None:
        return _refused("axis_axis", "axis_axis needs two picks that carry an axis (cylinder, cone, torus, circle)",
                        recipe={"combine": "axis_axis"})
    if at not in ("mid", "a", "b"):
        return _refused("axis_axis", "at must be 'mid', 'a' or 'b'", recipe={"combine": "axis_axis"})
    p1, d1 = a.axis
    p2, d2 = b.axis
    n = np.cross(d1, d2)
    s2 = float(n @ n)
    if s2 <= parallel_tol ** 2:
        return _refused("axis_axis", "the two axes are parallel: no unique closest point (pick a plane or a "
                                     "second feature)", recipe={"combine": "axis_axis"})
    w = p2 - p1
    t1 = float(np.cross(w, d2) @ n) / s2
    t2 = float(np.cross(w, d1) @ n) / s2
    c1, c2 = p1 + t1 * d1, p2 + t2 * d2
    pt = {"mid": 0.5 * (c1 + c2), "a": c1, "b": c2}[at]
    out = SnapResult(_combo_status(a, b), "axis_axis", f"closest points of two axes ({at})", point=pt,
                     gap_mm=float(np.linalg.norm(c1 - c2)),
                     details={"closest_a": c1.tolist(), "closest_b": c2.tolist(), "at": at,
                              "angle_deg": math.degrees(math.asin(min(1.0, math.sqrt(s2))))},
                     **_combo_res([a, b], "axis_axis"))
    out.recipe["at"] = at
    out.recipe["point"] = [float(c) for c in out.point]
    return out


def axis_plane(a: SnapResult, p: SnapResult, parallel_tol: float = 1e-9) -> SnapResult:
    """Intersection of an axis pick with a plane pick (``plane_point``). Refused when the axis is parallel to the
    plane. Never raises."""
    bad = _combo_check("axis_plane", (a, p))
    if bad is not None:
        return bad
    if a.axis is None or p.plane is None:
        return _refused("axis_plane", "axis_plane needs an axis pick and a plane pick (plane_point)",
                        recipe={"combine": "axis_plane"})
    o, d = a.axis
    q, n = p.plane
    den = float(d @ n)
    if abs(den) <= parallel_tol:
        return _refused("axis_plane", "the axis is parallel to the plane: no intersection",
                        recipe={"combine": "axis_plane"})
    t = float((q - o) @ n) / den
    out = SnapResult(_combo_status(a, p), "axis_plane", "intersection of an axis and a plane", point=o + t * d,
                     details={"angle_to_plane_deg": math.degrees(math.asin(min(1.0, abs(den))))},
                     **_combo_res([a, p], "axis_plane"))
    out.recipe["point"] = [float(c) for c in out.point]
    return out


def axis_point(a: SnapResult, b: SnapResult) -> SnapResult:
    """The point of a's axis nearest b's point (b projected onto the axis): a wheel centre on the hub bearing's axis
    at the tyre's mid-plane, a joint on a bolt's axis midway between its lugs. Exact when both are. Never
    raises."""
    bad = _combo_check("axis_point", (a, b))
    if bad is not None:
        return bad
    if a.axis is None:
        return _refused("axis_point", "axis_point needs a first pick that carries an axis", recipe={"combine":
                                                                                                   "axis_point"})
    o, d = a.axis
    d = _unit(np.asarray(d, float))
    q = np.asarray(b.point, float)
    p = o + float((q - o) @ d) * d
    out = SnapResult(_combo_status(a, b), "axis_point", "a point projected onto an axis", point=p, axis=(p, d),
                     details={"offset_mm": float(np.linalg.norm(q - p))}, **_combo_res([a, b], "axis_point"))
    out.recipe["point"] = [float(c) for c in out.point]
    return out


def turn(p: SnapResult, a: SnapResult, b: SnapResult, angle_deg: float) -> SnapResult:
    """p turned by ``angle_deg`` about the line from a's point to b's point (right hand, a to b): an upright point
    turned about the kingpin (lower to upper ball joint) to another steer angle. Exact when the inputs are (the
    turn is an exact rotation of exact points; the angle is the user's choice). Never raises."""
    bad = _combo_check("turn", (p, a, b))
    if bad is not None:
        return bad
    try:
        ang = float(angle_deg)
    except (TypeError, ValueError):
        return _refused("turn", "angle_deg must be a number", recipe={"combine": "turn"})
    u = np.asarray(b.point, float) - np.asarray(a.point, float)
    if not math.isfinite(ang) or float(np.linalg.norm(u)) == 0.0:
        return _refused("turn", "a turn needs a finite angle and two different axis points", recipe={"combine": "turn"})
    u = _unit(u)
    v = np.asarray(p.point, float) - a.point
    t = math.radians(ang)
    q = a.point + v * math.cos(t) + np.cross(u, v) * math.sin(t) + u * float(u @ v) * (1.0 - math.cos(t))
    out = SnapResult(_combo_status(p, a, b), "turn", f"turned {ang:+.4f} deg about an axis", point=q,
                     details={"angle_deg": ang, "moved_mm": float(np.linalg.norm(q - p.point))},
                     **_combo_res([p, a, b], "turn"))
    out.recipe["angle_deg"] = ang
    out.recipe["point"] = [float(c) for c in out.point]
    return out


#: the two-pick (or three-pick) combinations and their number of inputs
COMBOS = {"midpoint": 2, "axis_axis": 2, "axis_plane": 2, "axis_point": 2, "turn": 3}


def recipe_status(recipe: Mapping[str, Any]) -> str | None:
    """The status a recipe must have: 'fit' for a fit mode (or a combination with a fit input), 'exact' for an exact
    mode, a coordinate system or a combination of exact picks; None for a recipe that names no known mode."""
    if not isinstance(recipe, Mapping):
        return None
    if "combine" in recipe:
        ins = recipe.get("inputs")
        if recipe.get("combine") not in COMBOS or not isinstance(ins, list) or len(ins) != COMBOS[recipe["combine"]]:
            return None
        sub = [recipe_status(r) for r in ins]
        return None if None in sub else ("fit" if "fit" in sub else "exact")
    if "csys" in recipe:
        return "exact"
    if recipe.get("mode") == "typed" and "face" not in recipe:
        return "typed"
    if "face" not in recipe:
        return None
    m = recipe.get("mode")
    return "fit" if m in FIT_MODES else "exact" if m in EXACT_MODES else None


#: the extra fields of a typed point's recipe kept through a resnap
TYPED_EXTRAS = ("vehicle", "mirror_of", "assumed")


def typed_point(xyz: Sequence[float], step_sha256: str | None, note: str = "") -> SnapResult:
    """Coordinates the user typed (mm, CAD frame of the STEP file): status 'typed', neither exact nor a fit. Its
    recipe holds the point itself, so it survives a revised STEP file unchanged (``relocate``)."""
    p = np.asarray(xyz, float).reshape(3)
    if not np.all(np.isfinite(p)):
        return _refused("typed", "typed coordinates must be three finite numbers (mm)")
    rec: dict[str, Any] = {"mode": "typed", "point": [float(c) for c in p], "step_sha256": step_sha256}
    if note:
        rec["note"] = str(note)
    return SnapResult("typed", "typed", "coordinates typed by the user (not from the CAD geometry)", point=p,
                      recipe=rec)


def resnap(assembly: Assembly, recipe: Mapping[str, Any], hit_shift: Arr | None = None) -> SnapResult:
    """Recompute a pick from its recipe (``SnapResult.recipe``) on an assembly. ``hit_shift`` is added to stored
    hit points. Never raises."""
    try:
        if "combine" in recipe:
            ins = [resnap(assembly, r, None) for r in recipe.get("inputs", [])]
            kind = recipe["combine"]
            if kind not in COMBOS or len(ins) != COMBOS[kind]:
                return _refused(str(kind), f"unknown combination '{kind}' or wrong number of inputs")
            if kind == "axis_point":
                return axis_point(*ins)
            if kind == "turn":
                return turn(*ins, recipe.get("angle_deg", 0.0))
            if kind == "midpoint":
                return midpoint(*ins)
            if kind == "axis_axis":
                return axis_axis(ins[0], ins[1], recipe.get("at", "mid"))
            if kind == "axis_plane":
                return axis_plane(*ins)
            return _refused(str(kind), f"unknown combination '{kind}'")
        if "csys" in recipe:
            return csys_point(assembly, recipe["csys"], recipe.get("instance"), recipe.get("occurrence"))
        if recipe.get("mode") == "typed" and "face" not in recipe:
            r = typed_point(recipe["point"], getattr(assembly, "sha256", None), recipe.get("note", ""))
            # what the STEP import keeps with a typed point: its vehicle-frame coordinates, a mirror source, or that
            # it is an assumed steering point (``server.step_import``)
            r.recipe.update({k: copy.deepcopy(recipe[k]) for k in TYPED_EXTRAS if k in recipe})
            return r
        hit = recipe.get("hit")
        if hit is not None and hit_shift is not None:
            hit = np.asarray(hit, float) + hit_shift
        return snap(assembly, recipe["face"], recipe["mode"], hit, end=recipe.get("end"), edge=recipe.get("edge"))
    except Exception as exc:  # noqa: BLE001
        return SnapResult("error", str(recipe.get("mode", "?")), f"resnap failed: {type(exc).__name__}: {exc}")
