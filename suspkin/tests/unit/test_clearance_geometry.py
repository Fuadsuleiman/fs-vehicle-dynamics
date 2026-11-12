"""Analytic clearance distance functions against closed-form cases, brute-force sampling and (optionally)
python-fcl / trimesh as an extra cross-check only."""
import math

import numpy as np
import pytest

from suspkin.clearance.geometry import (Box, Capsule, Mesh, Revolved, Sphere, box_sdf, capsule_box, capsule_capsule,
                                        capsule_mesh, capsule_revolved, capsule_sphere, distance, point_revolved,
                                        polygon_sdf, read_stl)
from suspkin.clearance.scene import DEFAULT_RIM, rim_profile

RNG = np.random.default_rng(7)


def _seg(a, b, n):
    s = np.linspace(0.0, 1.0, n)[:, None]
    return a[None] + s * (b - a)[None]


def _min_dist(P, Q):
    """Brute force: nearest sampled pair (k-d tree over Q)."""
    from scipy.spatial import cKDTree

    return float(cKDTree(Q).query(P, k=1)[0].min())


def _rot(rng):
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    return q * np.sign(np.linalg.det(q))


def test_capsule_capsule_closed_form_crossing_and_parallel():
    # two perpendicular segments crossing at a known offset d: distance d - r1 - r2
    c1 = Capsule(np.array([-100.0, 0, 0]), np.array([100.0, 0, 0]), 8.0)
    c2 = Capsule(np.array([0.0, -50, 30]), np.array([0.0, 50, 30]), 9.5)
    d = capsule_capsule(c1, c2)
    assert d.value == pytest.approx(30 - 17.5, abs=1e-12)
    assert np.allclose(d.point_a, [0, 0, 8]) and np.allclose(d.point_b, [0, 0, 30 - 9.5])
    # parallel overlapping segments
    c3 = Capsule(np.array([50.0, 20, 0]), np.array([300.0, 20, 0]), 8.0)
    assert capsule_capsule(c1, c3).value == pytest.approx(20 - 16, abs=1e-12)
    # end to end, collinear
    c4 = Capsule(np.array([110.0, 0, 0]), np.array([200.0, 0, 0]), 1.0)
    assert capsule_capsule(c1, c4).value == pytest.approx(10 - 9, abs=1e-12)
    # intersecting cores: overlap reads minus the radii
    c5 = Capsule(np.array([0.0, -50, 0]), np.array([0.0, 50, 0]), 2.0)
    assert capsule_capsule(c1, c5).value == pytest.approx(-10.0, abs=1e-12)


def test_capsule_capsule_and_sphere_against_sampling():
    for _ in range(40):
        a1, b1, a2, b2 = (RNG.uniform(-200, 200, 3) for _ in range(4))
        r1, r2 = RNG.uniform(1, 15, 2)
        d = capsule_capsule(Capsule(a1, b1, r1), Capsule(a2, b2, r2))
        brute = _min_dist(_seg(a1, b1, 3001), _seg(a2, b2, 3001)) - r1 - r2
        L = max(np.linalg.norm(b1 - a1), np.linalg.norm(b2 - a2))
        assert d.value <= brute + 1e-9
        assert brute - d.value < 2 * (L / 3000) ** 2 / 2 + 1e-6 or brute - d.value < 0.05
        # the reported points lie on the capsule surfaces and are d apart
        if d.value > 0:
            assert np.linalg.norm(d.point_b - d.point_a) == pytest.approx(d.value, abs=1e-9)
        c = RNG.uniform(-200, 200, 3)
        ds = capsule_sphere(Capsule(a1, b1, r1), Sphere(c, r2))
        assert ds.value == pytest.approx(_min_dist(_seg(a1, b1, 20001), c[None]) - r1 - r2, abs=1e-3)


def test_box_sdf_and_capsule_box():
    box = Box(np.array([10.0, 20, 30]), np.eye(3), np.array([40.0, 25, 10]))
    # a segment parallel to the top face, 15 mm above it
    c = Capsule(np.array([-100.0, 20, 55]), np.array([100.0, 20, 55]), 8.0)
    assert capsule_box(c, box).value == pytest.approx(15 - 8, abs=1e-9)
    # a segment through the box centre: penetration = distance from the centre to the nearest face (10 mm)
    c = Capsule(np.array([-100.0, 20, 30]), np.array([100.0, 20, 30]), 8.0)
    assert capsule_box(c, box).value == pytest.approx(-10 - 8, abs=1e-9)
    # edge region: closest feature is an edge
    c = Capsule(np.array([60.0, 55, -100]), np.array([60.0, 55, 100]), 3.0)
    assert capsule_box(c, box).value == pytest.approx(math.hypot(10, 10) - 3, abs=1e-9)
    for _ in range(30):
        R = _rot(RNG)
        b = Box(RNG.uniform(-50, 50, 3), R, RNG.uniform(5, 40, 3))
        a1, b1 = RNG.uniform(-150, 150, 3), RNG.uniform(-150, 150, 3)
        r = RNG.uniform(1, 10)
        d = capsule_box(Capsule(a1, b1, r), b)
        pts = _seg(a1, b1, 20001)
        brute = min(box_sdf(b, p)[0] for p in pts[::5]) - r
        assert d.value <= brute + 1e-7
        assert d.value == pytest.approx(brute, abs=0.05)
        if d.value > 1.0:   # independent surface sampling for separated cases
            g = np.linspace(-1, 1, 41)
            surf = []
            for ax in range(3):
                for sgn in (-1, 1):
                    u, v = np.meshgrid(g, g)
                    loc = np.zeros((u.size, 3))
                    o = [i for i in range(3) if i != ax]
                    loc[:, ax] = sgn
                    loc[:, o[0]], loc[:, o[1]] = u.ravel(), v.ravel()
                    surf.append(b.centre + (loc * b.half) @ R)
            surf = np.vstack(surf)
            bs = _min_dist(pts[::10], surf) - r
            assert d.value <= bs + 1e-7 and bs - d.value < 2.5


def test_polygon_sdf_sign_and_point_revolved_cylinder():
    sq = np.array([[0.0, 0], [10, 0], [10, 10], [0, 10]])
    assert polygon_sdf(sq, (5, 5))[0] == pytest.approx(-5)
    assert polygon_sdf(sq, (15, 5))[0] == pytest.approx(5)
    assert polygon_sdf(sq, (13, 14))[0] == pytest.approx(5)
    # cylinder barrel r 150 between t = -100 and +100 about the x axis through the origin
    rev = Revolved(np.zeros(3), np.array([1.0, 0, 0]), np.array([[-100.0, 150], [100, 150]]))
    assert point_revolved(rev, [0, 0, 120])[0] == pytest.approx(30)
    assert point_revolved(rev, [0, 0, 160])[0] == pytest.approx(-10)
    assert point_revolved(rev, [-130, 0, 150])[0] == pytest.approx(30)       # beyond the inboard end face
    assert point_revolved(rev, [-130, 0, 190])[0] == pytest.approx(30)       # face, not the lip corner
    assert point_revolved(rev, [-130, 0, 110])[0] == pytest.approx(50)       # lip corner


def test_capsule_in_cylinder_analytic():
    """Analytic case: inside a cylinder the radial distance is convex along a segment, so the clearance is
    R − max(ρ at the two ends of the part inside the axial range) − r."""
    rev = Revolved(np.array([5.0, -3, 2]), np.array([0.0, 1, 0]), np.array([[-90.0, 150], [90, 150]]))
    for _ in range(40):
        a = rev.origin + np.array([RNG.uniform(-120, 120), RNG.uniform(-80, 80), RNG.uniform(-120, 120)])
        b = rev.origin + np.array([RNG.uniform(-120, 120), RNG.uniform(-80, 80), RNG.uniform(-120, 120)])
        r = RNG.uniform(5, 12)
        rho = [math.hypot(*(p - rev.origin)[[0, 2]]) for p in (a, b)]
        if max(rho) + r >= 150 or max(rho) < 1:
            continue
        d = capsule_revolved(Capsule(a, b, r), rev)
        # the whole segment lies in the axial range |t| <= 80 < 90, where the nearest part of the solid
        # {|t| <= 90, rho >= 150} is the barrel at the same t
        exact = 150 - max(rho) - r
        assert d.value == pytest.approx(exact, abs=1e-6)


def test_capsule_revolved_rim_against_surface_sampling():
    prof = rim_profile(DEFAULT_RIM)
    for _ in range(12):
        R = _rot(RNG)
        o = RNG.uniform(-20, 20, 3)
        rev = Revolved(o, R[1], prof)
        # segments from inside the barrel to well inboard / outboard
        e1, e2 = R[0], R[2]
        a = o + RNG.uniform(-60, 60) * R[1] + RNG.uniform(60, 120) * (math.cos(t := RNG.uniform(0, 6.3)) * e1
                                                                     + math.sin(t) * e2)
        b = o + RNG.uniform(-300, -150) * R[1] + RNG.uniform(50, 250) * e1 + RNG.uniform(-50, 50) * e2
        r = RNG.uniform(6, 11)
        d = capsule_revolved(Capsule(a, b, r), rev)
        # brute force: the rim inner surface and end faces sampled in 3-D
        th = np.linspace(0, 2 * math.pi, 721)[:-1]
        tt = np.linspace(prof[0, 0], prof[-1, 0], 400)
        rr = np.interp(tt, prof[:, 0], prof[:, 1])
        S = [o + t_ * R[1] + r_ * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2) for t_, r_ in zip(tt, rr)]
        for t_, r0 in ((prof[0, 0], prof[0, 1]), (prof[-1, 0], prof[-1, 1])):
            for r_ in np.linspace(r0, r0 + 200, 80):
                S.append(o + t_ * R[1] + r_ * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2))
        S = np.vstack(S)
        brute = _min_dist(_seg(a, b, 1500), S) - r
        if brute < 0:
            continue
        assert d.value <= brute + 1e-6
        assert brute - d.value < 1.5     # sampling spacing ~1.3 mm on the barrel


def test_capsule_mesh_against_box_and_sampling():
    # a box as 12 triangles: unsigned capsule-mesh distance equals capsule-box outside
    h = np.array([40.0, 25, 10])
    c = np.array([10.0, 20, 30])
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = np.array([[corners[f[0]], corners[f[i]], corners[f[i + 1]]] for f in faces for i in (1, 2)])
    mesh = Mesh(tris)
    box = Box(c, np.eye(3), h)
    for _ in range(40):
        a, b = RNG.uniform(-150, 150, 3), RNG.uniform(-150, 150, 3)
        cap = Capsule(a, b, 5.0)
        dm, db = capsule_mesh(cap, mesh).value, capsule_box(cap, box).value
        if db > 0:
            assert dm == pytest.approx(db, abs=1e-7)
        elif box_sdf(box, a)[0] > 0 or box_sdf(box, b)[0] > 0:
            assert dm == pytest.approx(-5.0, abs=1e-9)        # the core crosses the surface


def test_dispatch_order_and_types():
    c = Capsule(np.zeros(3), np.array([100.0, 0, 0]), 5.0)
    s = Sphere(np.array([50.0, 30, 0]), 5.0)
    d1, d2 = distance(c, s), distance(s, c)
    assert d1.value == pytest.approx(20) and d2.value == pytest.approx(20)
    assert np.allclose(d1.point_a, d2.point_b)
    box = Box(np.array([50.0, 0, 50]), np.eye(3), np.array([10.0, 10, 10]))
    assert distance(box, c).value == pytest.approx(35)
    with pytest.raises(TypeError):
        distance(c, object())


def test_read_stl_ascii_and_binary(tmp_path):
    tri = np.array([[[0.0, 0, 0], [1, 0, 0], [0, 1, 0]]])
    (tmp_path / "a.stl").write_text("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\n"
                                    "vertex 0 1 0\nendloop\nendfacet\nendsolid t\n", encoding="utf-8")
    assert np.allclose(read_stl(str(tmp_path / "a.stl"), 1000.0), 1000 * tri)
    rec = np.zeros(1, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["v"] = tri
    (tmp_path / "b.stl").write_bytes(b"\0" * 80 + np.uint32(1).tobytes() + rec.tobytes())
    assert np.allclose(read_stl(str(tmp_path / "b.stl")), tri)


def test_fcl_cross_check_optional():
    """Extra cross-check only (python-fcl is never a dependency)."""
    fcl = pytest.importorskip("fcl")

    def tf(R, t):
        return fcl.Transform(R, t)

    for _ in range(20):
        a1, b1, a2, b2 = (RNG.uniform(-200, 200, 3) for _ in range(4))
        r1, r2 = RNG.uniform(1, 15, 2)
        ours = capsule_capsule(Capsule(a1, b1, r1), Capsule(a2, b2, r2)).value
        if ours <= 0.5:
            continue
        objs = []
        for a, b, r in ((a1, b1, r1), (a2, b2, r2)):
            L = float(np.linalg.norm(b - a))
            z = (b - a) / L
            x = np.cross(z, [1.0, 0, 0])
            x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.cross(z, [0, 1.0, 0]) / np.linalg.norm(
                np.cross(z, [0, 1.0, 0]))
            R = np.column_stack([x, np.cross(z, x), z])
            objs.append(fcl.CollisionObject(fcl.Capsule(r, L), tf(R, 0.5 * (a + b))))
        req, res = fcl.DistanceRequest(), fcl.DistanceResult()
        theirs = fcl.distance(objs[0], objs[1], req, res)
        assert ours == pytest.approx(theirs, abs=1e-3)
        R = _rot(RNG)
        box = Box(RNG.uniform(-50, 50, 3), R, RNG.uniform(5, 40, 3))
        ob = fcl.CollisionObject(fcl.Box(*(2 * box.half)), tf(R.T, box.centre))
        ours_b = capsule_box(Capsule(a1, b1, r1), box).value
        if ours_b > 0.5:
            res = fcl.DistanceResult()
            assert ours_b == pytest.approx(fcl.distance(objs[0], ob, fcl.DistanceRequest(), res), abs=1e-3)
