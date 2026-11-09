"""Clearance primitives and their distance functions (mm, reference frame).

The theory reference has no clearance section; the method is the standard one of collision detection
(closest points of convex primitives, Ericson, *Real-Time Collision Detection*, §5.1). Every function returns a
``Distance``: the signed clearance (negative = the primitives overlap; for capsule–capsule, capsule–sphere and
capsule–box the negative value is minus the penetration depth of the core segment into the other primitive,
inflated by the radii) and the closest point on each primitive.

Primitives:

* ``Capsule(a, b, radius)``: a link of diameter 2·radius between two solved points (the swept sphere).
* ``Sphere(c, radius)``: a rod-end or ball-joint body.
* ``Box(centre, axes, half)``: an oriented box; ``axes`` rows are its unit axes (a caliper fixed to the upright,
  a chassis block).
* ``Revolved(origin, axis, profile)``: a solid of revolution about ``axis`` through ``origin``; ``profile`` is
  the inner surface (t, r) in mm, t along the axis. The solid is {t_0 ≤ t ≤ t_n, ρ ≥ r(t)}: a rim, with the
  suspension inside its barrel.
* ``Mesh(triangles)``: chassis geometry from STL/STEP (unsigned distance only).

How each distance is computed:

* capsule–capsule and capsule–sphere: closed-form closest points of two segments / a point and a segment
  (Ericson §5.1.9, §5.1.2), minus the radii. Exact.
* capsule–box: the box signed-distance function is convex, so along the core segment it has a single minimum,
  found by a bounded 1-D minimisation to 1e-11 of the segment length; exact to that tolerance.
* capsule–revolved: the closest point of a solid of revolution lies in the meridian half-plane of the query
  point, so the 3-D distance equals the 2-D signed distance from (t, ρ) to the profile polygon. Along the
  segment, ρ(s) is not linear and the solid is not convex, so the 1-D function is sampled (spacing ≤ 2 mm) and
  every local minimum refined by a bounded 1-D minimisation (Brent). Exact to the refinement tolerance unless a
  minimum narrower than the sampling exists (profile features are much wider).
* capsule–mesh: segment–triangle distance as the minimum of segment-endpoint–triangle and segment–edge
  distances, zero when the segment crosses a triangle. Exact; unsigned (an overlap reads 0 − radius).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.optimize import minimize_scalar

Arr = NDArray[np.float64]
_EPS = 1e-12


@dataclass(frozen=True)
class Distance:
    """Signed clearance (mm, negative = overlap) and the closest point on each primitive (reference frame)."""

    value: float
    point_a: Arr
    point_b: Arr


@dataclass(frozen=True)
class Capsule:
    """Segment a–b swept by a sphere of ``radius`` (mm)."""

    a: Arr
    b: Arr
    radius: float


@dataclass(frozen=True)
class Sphere:
    """Sphere of ``radius`` (mm) about ``centre``."""

    centre: Arr
    radius: float


@dataclass(frozen=True)
class Box:
    """Oriented box: ``centre``, unit ``axes`` (rows, right-handed), ``half`` extents along them (mm)."""

    centre: Arr
    axes: Arr
    half: Arr


@dataclass(frozen=True)
class Revolved:
    """Solid of revolution about the unit ``axis`` through ``origin``; ``profile`` (n × 2) is the inner surface
    (t, r), t increasing along the axis. The solid occupies t_0 ≤ t ≤ t_n, ρ ≥ r(t) (up to ``outer``)."""

    origin: Arr
    axis: Arr
    profile: Arr
    outer: float = 1.0e4

    def polygon(self) -> Arr:
        """Closed meridian polygon (t, ρ) of the solid."""
        p = np.asarray(self.profile, float)
        return np.vstack([p, [p[-1, 0], self.outer], [p[0, 0], self.outer]])


@dataclass(frozen=True)
class Mesh:
    """Triangle soup (n × 3 × 3, mm)."""

    triangles: Arr
    name: str = field(default="mesh")


# ---------------------------------------------------------------------------------------------- closed forms

def closest_point_segment(p: ArrayLike, a: ArrayLike, b: ArrayLike) -> tuple[float, Arr]:
    """Parameter s ∈ [0, 1] and point of segment a–b closest to p (Ericson §5.1.2)."""
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    ab = b - a
    den = float(ab @ ab)
    s = 0.0 if den < _EPS else min(1.0, max(0.0, float((p - a) @ ab) / den))
    return s, a + s * ab


def closest_points_segments(p1: ArrayLike, q1: ArrayLike, p2: ArrayLike, q2: ArrayLike
                            ) -> tuple[float, float, Arr, Arr]:
    """Closest points of segments p1–q1 and p2–q2: (s, t, c1, c2) with c1 = p1 + s(q1 − p1) (Ericson §5.1.9,
    including the degenerate and parallel cases)."""
    p1, q1, p2, q2 = (np.asarray(v, float) for v in (p1, q1, p2, q2))
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = float(d1 @ d1), float(d2 @ d2), float(d2 @ r)
    if a <= _EPS and e <= _EPS:
        return 0.0, 0.0, p1, p2
    if a <= _EPS:
        s, t = 0.0, min(1.0, max(0.0, f / e))
    else:
        c = float(d1 @ r)
        if e <= _EPS:
            t, s = 0.0, min(1.0, max(0.0, -c / a))
        else:
            b = float(d1 @ d2)
            den = a * e - b * b
            s = min(1.0, max(0.0, (b * f - c * e) / den)) if den > _EPS * a * e else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, min(1.0, max(0.0, -c / a))
            elif t > 1.0:
                t, s = 1.0, min(1.0, max(0.0, (b - c) / a))
    return s, t, p1 + s * d1, p2 + t * d2


def capsule_capsule(c1: Capsule, c2: Capsule) -> Distance:
    """Signed clearance between two capsules: |closest core points| − r1 − r2 (exact)."""
    _, _, x1, x2 = closest_points_segments(c1.a, c1.b, c2.a, c2.b)
    return _inflate(x1, x2, c1.radius, c2.radius)


def capsule_sphere(c: Capsule, s: Sphere) -> Distance:
    """Signed clearance between a capsule and a sphere (exact)."""
    _, x = closest_point_segment(s.centre, c.a, c.b)
    return _inflate(x, np.asarray(s.centre, float), c.radius, s.radius)


def sphere_sphere(s1: Sphere, s2: Sphere) -> Distance:
    """Signed clearance between two spheres (exact)."""
    return _inflate(np.asarray(s1.centre, float), np.asarray(s2.centre, float), s1.radius, s2.radius)


def _inflate(x1: Arr, x2: Arr, r1: float, r2: float) -> Distance:
    d = x2 - x1
    n = float(np.linalg.norm(d))
    u = d / n if n > _EPS else np.array([0.0, 0.0, 1.0])
    return Distance(n - r1 - r2, x1 + r1 * u, x2 - r2 * u)


# ---------------------------------------------------------------------------------------------- box

def box_sdf(box: Box, p: ArrayLike) -> tuple[float, Arr]:
    """Signed distance from p to the box surface (negative inside) and the closest surface point."""
    R = np.asarray(box.axes, float)
    h = np.asarray(box.half, float)
    local = R @ (np.asarray(p, float) - box.centre)
    q = np.abs(local) - h
    if np.all(q <= 0.0):                      # inside: nearest face
        i = int(np.argmax(q))
        cl = local.copy()
        cl[i] = math.copysign(h[i], local[i]) if local[i] != 0.0 else h[i]
        return float(q[i]), box.centre + R.T @ cl
    cl = np.clip(local, -h, h)
    return float(np.linalg.norm(local - cl)), box.centre + R.T @ cl


def _min_on_segment(fun, n: int = 1, xtol: float = 1e-11, many=None) -> tuple[float, float]:  # noqa: ANN001
    """Global minimum of fun(s) on [0, 1]: n + 1 samples (``many`` evaluates them at once), then a bounded Brent
    refinement around every local minimum of the samples. Returns (s*, f*)."""
    s = np.linspace(0.0, 1.0, n + 1)
    f = many(s) if many is not None else np.array([fun(x) for x in s])
    best_s, best_f = float(s[int(np.argmin(f))]), float(np.min(f))
    cand = [i for i in range(len(s)) if (i == 0 or f[i] <= f[i - 1]) and (i == len(s) - 1 or f[i] <= f[i + 1])]
    for i in cand:
        lo, hi = s[max(i - 1, 0)], s[min(i + 1, len(s) - 1)]
        if hi - lo <= 0.0:
            continue
        r = minimize_scalar(fun, bounds=(lo, hi), method="bounded", options={"xatol": xtol})
        for x, v in ((float(r.x), float(r.fun)), (lo, fun(lo)), (hi, fun(hi))):
            if v < best_f:
                best_s, best_f = x, v
    return best_s, best_f


def capsule_box(c: Capsule, box: Box) -> Distance:
    """Signed clearance between a capsule and a box: min over the core segment of the (convex) box SDF, minus
    the radius. Exact to the 1-D minimisation tolerance."""
    a, b = np.asarray(c.a, float), np.asarray(c.b, float)
    s, _ = _min_on_segment(lambda x: box_sdf(box, a + x * (b - a))[0], n=4)
    x = a + s * (b - a)
    d, cp = box_sdf(box, x)
    u = cp - x
    nu = float(np.linalg.norm(u))
    u = (u / nu if d >= 0 else -u / nu) if nu > _EPS else np.array([0.0, 0.0, 1.0])
    return Distance(d - c.radius, x + c.radius * u, cp)


def sphere_box(s: Sphere, box: Box) -> Distance:
    """Signed clearance between a sphere and a box (exact)."""
    c = Capsule(np.asarray(s.centre, float), np.asarray(s.centre, float), s.radius)
    return capsule_box(c, box)


# ---------------------------------------------------------------------------------------------- revolved

def polygon_sdf_many(poly: Arr, P: ArrayLike) -> tuple[Arr, Arr]:
    """2-D signed distances from points P (m × 2) to a closed simple polygon (negative inside) and the closest
    boundary points (m × 2). Even-odd crossing test for the sign."""
    P = np.atleast_2d(np.asarray(P, float))
    A = np.asarray(poly, float)
    B = np.roll(A, -1, axis=0)
    E = B - A
    L2 = np.einsum("ij,ij->i", E, E)
    W = P[:, None, :] - A[None, :, :]                                   # m × k × 2
    t = np.clip(np.einsum("mkj,kj->mk", W, E) / np.where(L2 > 0, L2, 1.0), 0.0, 1.0)
    C = A[None] + t[..., None] * E[None]
    D = P[:, None, :] - C
    d2 = np.einsum("mkj,mkj->mk", D, D)
    k = np.argmin(d2, axis=1)
    y1, y2 = A[:, 1][None], B[:, 1][None]
    straddle = (y1 > P[:, 1:2]) != (y2 > P[:, 1:2])
    dy = np.where(y2 - y1 != 0, y2 - y1, 1.0)
    xc = A[:, 0][None] + (P[:, 1:2] - y1) * (B[:, 0] - A[:, 0])[None] / dy
    inside = (np.count_nonzero(straddle & (P[:, 0:1] < xc), axis=1) % 2) == 1
    d = np.sqrt(d2[np.arange(len(P)), k])
    return np.where(inside, -d, d), C[np.arange(len(P)), k]


def polygon_sdf(poly: Arr, p: ArrayLike) -> tuple[float, Arr]:
    """2-D signed distance from p to a closed simple polygon (negative inside) and the closest boundary point."""
    d, c = polygon_sdf_many(poly, np.asarray(p, float)[None])
    return float(d[0]), c[0]


def _meridian(rev: Revolved, x: Arr) -> tuple[float, float, Arr]:
    """(t, ρ, ê_r) of a point: axial coordinate, radial distance, radial unit vector."""
    a = np.asarray(rev.axis, float)
    v = x - rev.origin
    t = float(v @ a)
    w = v - t * a
    rho = float(np.linalg.norm(w))
    if rho > _EPS:
        return t, rho, w / rho
    e = np.cross(a, [1.0, 0.0, 0.0])
    if np.linalg.norm(e) < 0.1:
        e = np.cross(a, [0.0, 1.0, 0.0])
    return t, 0.0, e / np.linalg.norm(e)


def point_revolved(rev: Revolved, x: ArrayLike) -> tuple[float, Arr]:
    """Signed distance from a point to the solid of revolution (negative inside) and the closest surface point."""
    x = np.asarray(x, float)
    t, rho, er = _meridian(rev, x)
    d, c2 = polygon_sdf(rev.polygon(), (t, rho))
    return d, rev.origin + c2[0] * np.asarray(rev.axis, float) + c2[1] * er


def capsule_revolved(c: Capsule, rev: Revolved, spacing_mm: float = 2.0) -> Distance:
    """Signed clearance between a capsule and a solid of revolution (see the module docstring)."""
    a, b = np.asarray(c.a, float), np.asarray(c.b, float)
    n = max(8, int(math.ceil(float(np.linalg.norm(b - a)) / spacing_mm)))
    poly = rev.polygon()
    ax = np.asarray(rev.axis, float)

    def many(s: Arr) -> Arr:
        V = a[None] + s[:, None] * (b - a)[None] - rev.origin
        t = V @ ax
        rho = np.linalg.norm(V - t[:, None] * ax[None], axis=1)
        return polygon_sdf_many(poly, np.column_stack([t, rho]))[0]

    s, _ = _min_on_segment(lambda x: float(many(np.array([x]))[0]), n=n, many=many)
    x = a + s * (b - a)
    d, cp = point_revolved(rev, x)
    u = cp - x
    nu = float(np.linalg.norm(u))
    u = (u / nu if d >= 0 else -u / nu) if nu > _EPS else np.asarray(rev.axis, float)
    return Distance(d - c.radius, x + c.radius * u, cp)


def sphere_revolved(s: Sphere, rev: Revolved) -> Distance:
    """Signed clearance between a sphere and a solid of revolution (exact)."""
    x = np.asarray(s.centre, float)
    d, cp = point_revolved(rev, x)
    u = cp - x
    nu = float(np.linalg.norm(u))
    u = (u / nu if d >= 0 else -u / nu) if nu > _EPS else np.asarray(rev.axis, float)
    return Distance(d - s.radius, x + s.radius * u, cp)


# ---------------------------------------------------------------------------------------------- mesh

def _point_triangles(p: Arr, T: Arr) -> tuple[Arr, Arr]:
    """Closest points on each triangle (n × 3 × 3) to p (Ericson §5.1.5, vectorised): (dist², points)."""
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    ab, ac, ap = B - A, C - A, p - A
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - B
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - C
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    den = va + vb + vc
    with np.errstate(divide="ignore", invalid="ignore"):
        v = np.where(den != 0, vb / den, 0.0)
        w = np.where(den != 0, vc / den, 0.0)
        out = A + v[:, None] * ab + w[:, None] * ac
        m = (d1 <= 0) & (d2 <= 0)
        out[m] = A[m]
        m2 = (d3 >= 0) & (d4 <= d3) & ~m
        out[m2] = B[m2]
        m3 = (d6 >= 0) & (d5 <= d6) & ~m & ~m2
        out[m3] = C[m3]
        done = m | m2 | m3
        m4 = (vc <= 0) & (d1 >= 0) & (d3 <= 0) & ~done
        t = np.where(m4, d1 / np.where(d1 - d3 != 0, d1 - d3, 1.0), 0.0)
        out[m4] = (A + t[:, None] * ab)[m4]
        done |= m4
        m5 = (vb <= 0) & (d2 >= 0) & (d6 <= 0) & ~done
        t = np.where(m5, d2 / np.where(d2 - d6 != 0, d2 - d6, 1.0), 0.0)
        out[m5] = (A + t[:, None] * ac)[m5]
        done |= m5
        m6 = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0) & ~done
        den6 = (d4 - d3) + (d5 - d6)
        t = np.where(m6, (d4 - d3) / np.where(den6 != 0, den6, 1.0), 0.0)
        out[m6] = (B + t[:, None] * (C - B))[m6]
    diff = out - p
    return np.einsum("ij,ij->i", diff, diff), out


def _segments_segments(p1: Arr, q1: Arr, P2: Arr, Q2: Arr) -> tuple[Arr, Arr, Arr]:
    """Vectorised segment p1–q1 against segments P2[i]–Q2[i]: (dist², points on 1, points on 2)."""
    d1 = q1 - p1
    D2 = Q2 - P2
    R = p1 - P2
    a = float(d1 @ d1)
    e = np.einsum("ij,ij->i", D2, D2)
    f = np.einsum("ij,ij->i", D2, R)
    c = R @ d1
    b = D2 @ d1
    den = a * e - b * b
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(den > _EPS * a * np.maximum(e, _EPS), np.clip((b * f - c * e) / den, 0, 1), 0.0)
        t = np.where(e > _EPS, (b * s + f) / e, 0.0)
        lo, hi = t < 0, t > 1
        t = np.clip(t, 0, 1)
        s = np.where(lo, np.clip(-c / a, 0, 1), np.where(hi, np.clip((b - c) / a, 0, 1), s)) if a > _EPS else 0 * s
    X1 = p1 + s[:, None] * d1
    X2 = P2 + t[:, None] * D2
    diff = X1 - X2
    return np.einsum("ij,ij->i", diff, diff), X1, X2


def capsule_mesh(c: Capsule, mesh: Mesh) -> Distance:
    """Unsigned segment–triangle-mesh distance minus the radius (exact; 0 − radius when the core crosses)."""
    T = np.asarray(mesh.triangles, float)
    a, b = np.asarray(c.a, float), np.asarray(c.b, float)
    best = (math.inf, a, a)
    for p in (a, b):
        d2, pts = _point_triangles(p, T)
        k = int(np.argmin(d2))
        if d2[k] < best[0]:
            best = (float(d2[k]), p, pts[k])
    for i, j in ((0, 1), (1, 2), (2, 0)):
        d2, X1, X2 = _segments_segments(a, b, T[:, i], T[:, j])
        k = int(np.argmin(d2))
        if d2[k] < best[0]:
            best = (float(d2[k]), X1[k], X2[k])
    # segment crossing a triangle interior
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    n = np.cross(B - A, C - A)
    da, db = np.einsum("ij,ij->i", n, a - A), np.einsum("ij,ij->i", n, b - A)
    cross = (da * db) < 0
    if np.any(cross):
        with np.errstate(divide="ignore", invalid="ignore"):
            tt = da / (da - db)
        X = a + tt[:, None] * (b - a)
        for k in np.flatnonzero(cross):
            nk = n[k]
            if all(float(np.cross(T[k, (i + 1) % 3] - T[k, i], X[k] - T[k, i]) @ nk) >= 0 for i in range(3)):
                return Distance(-c.radius, X[k], X[k])
    d = math.sqrt(best[0])
    return _inflate(np.asarray(best[1]), np.asarray(best[2]), c.radius, 0.0) if d > _EPS else \
        Distance(-c.radius, np.asarray(best[1]), np.asarray(best[2]))


def sphere_mesh(s: Sphere, mesh: Mesh) -> Distance:
    """Unsigned sphere–mesh clearance (exact)."""
    c = np.asarray(s.centre, float)
    return capsule_mesh(Capsule(c, c, s.radius), mesh)


# ---------------------------------------------------------------------------------------------- dispatch

def distance(p1: object, p2: object) -> Distance:
    """Signed clearance between two primitives (any order; ``point_a`` is on ``p1``)."""
    def as_capsule(p: object) -> object:
        if isinstance(p, Sphere):
            c = np.asarray(p.centre, float)
            return Capsule(c, c, p.radius)
        return p

    swap = not isinstance(p1, (Capsule, Sphere))
    a, b = (p2, p1) if swap else (p1, p2)
    if isinstance(a, Sphere) and isinstance(b, Sphere):
        res = sphere_sphere(a, b)
    else:
        ca = as_capsule(a)
        if isinstance(b, (Capsule, Sphere)):
            res = capsule_capsule(ca, as_capsule(b))  # type: ignore[arg-type]
        elif isinstance(b, Box):
            res = capsule_box(ca, b)  # type: ignore[arg-type]
        elif isinstance(b, Revolved):
            res = capsule_revolved(ca, b)  # type: ignore[arg-type]
        elif isinstance(b, Mesh):
            res = capsule_mesh(ca, b)  # type: ignore[arg-type]
        else:
            raise TypeError(f"no distance function for {type(p1).__name__} and {type(p2).__name__}")
    return Distance(res.value, res.point_b, res.point_a) if swap else res


def read_stl(path: str, scale: float = 1.0) -> Arr:
    """Triangles (n × 3 × 3) of an ASCII or binary STL file, times ``scale`` (to mm)."""
    raw = open(path, "rb").read()
    if raw[:5].lower() == b"solid" and b"facet" in raw[:1000]:
        v = [list(map(float, ln.split()[1:4])) for ln in raw.decode(errors="ignore").splitlines()
             if ln.strip().startswith("vertex")]
        return scale * np.asarray(v, float).reshape(-1, 3, 3)
    n = int(np.frombuffer(raw[80:84], "<u4")[0])
    rec = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)),
                                                             ("a", "<u2")]))
    return scale * rec["v"].astype(float)
