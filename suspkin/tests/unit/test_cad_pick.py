"""CAD pick engine (``suspkin.cad.pick``): exact snaps on synthetic STEP assemblies built with OpenCascade inside the
tests (spheres, cylinders, tori, cones, planes, circular edges, B-spline and tessellated faces, nested rotated and
translated sub-assemblies, mm and m), full double-wishbone and MacPherson corners picked through the API and
compared with their source hardpoint files (points to 1e-9 mm, identical solver outputs), relocation in revised
files, statuses without exceptions, the frame suggestion and the CLI. Skipped cleanly without OCP."""
import copy
import os

import numpy as np
import pytest
import yaml

from conftest import ROOT

pytest.importorskip("OCP")

import cad_pick_fixtures as F  # noqa: E402
from suspkin.cad.pick import (FRAME_PRESETS, FaceRef, PickSession, axis_axis, axis_plane, csys_point,  # noqa: E402
                              load_assembly, load_picks, midpoint, relocate, save_picks, snap, suggest_frame)
from suspkin.cad.step import Node  # noqa: E402
from suspkin.model.frames import rotation_from_axes  # noqa: E402

DW_YAML = os.path.join(ROOT, "data", "reference", "illustrative_pushrod_corner.yaml")
MP_YAML = os.path.join(ROOT, "data", "examples", "macpherson_blundell_2_3_2.yaml")
TOL = 1e-9
D = np.array([0.6, 0.0, 0.8])          # an exact unit direction


def _err(a, b):
    return float(np.max(np.abs(np.asarray(a, float) - np.asarray(b, float))))


def _par(a, b):
    """Distance of two unit directions, either sense."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return min(_err(a, b), _err(a, -b))


def _faces(asm, name, surface=None, root="CAR/SUSPENSION/CORNER/"):
    return asm.faces_of(root + name, surface=surface)


def _near(faces, p):
    return min(faces, key=lambda f: np.linalg.norm(np.asarray(f.signature["centroid"]) - p))


def _cen(f):
    return np.asarray(f.signature["centroid"], float)


# ---------------------------------------------------------------------------------------------- primitives kit

KIT = {
    "BALL": ("sphere", [10.0, 20.0, 30.0], 11.0),
    "BAND": ("band", [40.0, -20.0, 5.0], 8.0),
    "BUSH": ("bush", [100.0, 50.0, -25.0], 9.0, 24.0),
    "BORE": ("tube", [-80.0, 30.0, 60.0], 6.0, 11.0, 30.0),
    "TOR": ("torus", [-60.0, 10.0, 20.0], 30.0, 5.0),
    "CONE": ("cone", [5.0, 5.0, 5.0], 10.0, 4.0, 12.0),
    "PIN": ("pin", [150.0, -40.0, 10.0], 5.0, 20.0),
    "BLOCK": ("box", [200.0, 0.0, 0.0], 10.0, 20.0, 30.0),
}


def _kit_nodes():
    out = []
    for name, spec in KIT.items():
        kind = spec[0]
        if kind == "sphere":
            shp = F.sphere(spec[1], spec[2])
        elif kind == "band":
            shp = F.sphere_band(spec[1], spec[2])
        elif kind == "bush":
            shp = F.bush(spec[1], D, spec[2], spec[3])
        elif kind == "tube":
            shp = F.tube(spec[1], [0, 1, 0], spec[2], spec[3], spec[4])
        elif kind == "torus":
            shp = F.torus(spec[1], [0, 0.8, 0.6], spec[2], spec[3])
        elif kind == "cone":
            shp = F.cone(spec[1], [0, 1, 0], spec[2], spec[3], spec[4])
        elif kind == "pin":
            shp = F.cylinder(spec[1], [0, 0, 1], spec[2], spec[3])
        else:
            shp = F.box(spec[1], *spec[2:])
        out.append(Node(name, shape=shp))
    out.append(Node("NBALL", shape=F.nurbs(F.sphere([1.0, 2.0, 3.0], 7.0))))
    out.append(Node("NBUSH", shape=F.nurbs(F.bush([-20.0, -30.0, 40.0], D, 5.0, 18.0))))
    return out


@pytest.fixture(scope="module", params=["mm", "m"])
def kit(request, tmp_path_factory):
    p = tmp_path_factory.mktemp("kit") / f"kit_{request.param}.step"
    F.write(p, _kit_nodes(), unit=request.param)
    return load_assembly(p), request.param


def test_units_detected(kit):
    asm, unit = kit
    assert asm.units["step_length_unit"] == unit and asm.units["mm_per_unit"] == {"mm": 1.0, "m": 1000.0}[unit]
    assert {i.path for i in asm.instances} >= {"CAR/SUSPENSION/CORNER/" + k for k in KIT}


def test_exact_snaps_nested_global_frame(kit):
    """Every exact mode reproduces the known centre / axis in the global frame to <= 1e-9 mm through two nested,
    rotated and translated sub-assemblies, in mm and m files."""
    asm, _ = kit
    T = F.T_ALL
    g = lambda x: F.to_global(T, x)  # noqa: E731
    gd = lambda d: F.dir_global(T, d)  # noqa: E731
    errs = {}
    # sphere (full and a trimmed band)
    for name in ("BALL", "BAND"):
        r = snap(asm, _faces(asm, name, "sphere")[0].ref, "sphere_centre")
        assert r.status == "exact" and r.exact and r.radius == pytest.approx(KIT[name][2], abs=1e-12)
        errs[name] = _err(r.point, g(KIT[name][1]))
    # bush: axis mid, both ends, nearest the hit
    c = np.asarray(KIT["BUSH"][1])
    f = _faces(asm, "BUSH", "cylinder")[0]
    r = snap(asm, f.ref, "cylinder_axis_mid")
    errs["bush mid"] = _err(r.point, g(c))
    errs["bush axis"] = _par(r.axis[1], gd(D))
    assert r.details["length_mm"] == pytest.approx(24.0, abs=1e-9) and r.details["extent_from"] == "closed form"
    ends = {snap(asm, f.ref, "cylinder_axis_at", end=e).details["axial_extent"][0] for e in ("start", "end")}
    assert len(ends) == 1
    for e, sgn in (("start", -1), ("end", 1)):
        r = snap(asm, f.ref, "cylinder_axis_at", end=e)
        pts = [g(c - 12 * D), g(c + 12 * D)]
        errs[f"bush {e}"] = min(_err(r.point, p) for p in pts)
    hit_local = c + 5.0 * D + 9.0 * np.array([0.0, 1.0, 0.0])          # on the surface, 5 mm along the axis
    r = snap(asm, f.ref, "cylinder_axis_at", g(hit_local))
    errs["bush at hit"] = _err(r.point, g(c + 5.0 * D))
    assert r.details["within_face"] and r.details["hit_to_face_mm"] < 1e-9
    # the bore of a tube: the smaller of two coaxial cylinders
    bore = min(_faces(asm, "BORE", "cylinder"), key=lambda f: f.signature["params"]["radius"])
    r = snap(asm, bore.ref, "cylinder_axis_mid")
    assert r.radius == pytest.approx(6.0, abs=1e-12)
    errs["bore mid"] = _err(r.point, g(KIT["BORE"][1]))
    # torus
    r = snap(asm, _faces(asm, "TOR", "torus")[0].ref, "torus_centre")
    errs["torus"] = _err(r.point, g(KIT["TOR"][1]))
    errs["torus axis"] = _par(r.axis[1], gd([0, 0.8, 0.6]))
    assert r.radius == pytest.approx(30.0) and r.details["minor_radius"] == pytest.approx(5.0)
    # cone: apex = base + h r1 / (r1 - r2) along the axis; axis point nearest a hit
    base, r1, r2, h = np.asarray(KIT["CONE"][1]), *KIT["CONE"][2:]
    apex = base + np.array([0, 1.0, 0]) * h * r1 / (r1 - r2)
    cf = _faces(asm, "CONE", "cone")[0]
    r = snap(asm, cf.ref, "cone_apex")
    errs["cone apex"] = _err(r.point, g(apex))
    errs["cone axis"] = _par(r.axis[1], gd([0, 1, 0]))
    hit = base + np.array([0, 6.0, 0]) + np.array([7.0, 0, 0])      # radius at y=6: 10 - 6*0.5 = 7
    r = snap(asm, cf.ref, "cone_axis_at", g(hit))
    errs["cone axis at"] = _err(r.point, g(base + [0, 6.0, 0]))
    # circular edges of the pin: centre of the top cap circle, by hit and by edge index
    top = _near(_faces(asm, "PIN", "plane"), g(np.asarray(KIT["PIN"][1]) + [0, 0, 20.0]))
    r = snap(asm, top.ref, "circle_centre", _cen(top))
    errs["circle"] = _err(r.point, g(np.asarray(KIT["PIN"][1]) + [0, 0, 20.0]))
    assert r.radius == pytest.approx(5.0)
    r2 = snap(asm, top.ref, "circle_centre", edge=r.details["edge"])
    assert _err(r2.point, r.point) == 0.0
    side = _faces(asm, "PIN", "cylinder")[0]                       # two circles: the hit chooses the bottom one
    r = snap(asm, side.ref, "circle_centre", g(np.asarray(KIT["PIN"][1]) + [5.0, 0, 1.0]))
    errs["circle nearest hit"] = _err(r.point, g(KIT["PIN"][1]))
    # vertex and plane of the block
    corner = np.asarray(KIT["BLOCK"][1]) + [10.0, 20.0, 30.0]
    fb = _near(_faces(asm, "BLOCK", "plane"), g(corner))
    r = snap(asm, fb.ref, "vertex", g(corner) + 0.3 * gd([-1, -1, 0]) / np.sqrt(2))
    errs["vertex"] = _err(r.point, g(corner))
    topf = _near(_faces(asm, "BLOCK", "plane"), g(np.asarray(KIT["BLOCK"][1]) + [5.0, 10.0, 30.0]))
    hit = np.asarray(KIT["BLOCK"][1]) + [3.0, 4.0, 30.0]
    r = snap(asm, topf.ref, "plane_point", g(hit) + 0.04 * gd([0, 0, 1]))   # a mesh hit slightly off the plane
    errs["plane point"] = _err(r.point, g(hit))
    errs["plane normal"] = _par(r.plane[1], gd([0, 0, 1]))
    worst = max(errs.values())
    assert worst <= TOL, {k: v for k, v in errs.items() if v > TOL}


def test_two_pick_combinations(kit):
    asm, _ = kit
    T = F.T_ALL
    g = lambda x: F.to_global(T, x)  # noqa: E731
    a = snap(asm, _faces(asm, "BALL", "sphere")[0].ref, "sphere_centre")
    b = snap(asm, _faces(asm, "BAND", "sphere")[0].ref, "sphere_centre")
    m = midpoint(a, b)
    assert m.exact and _err(m.point, g((np.asarray(KIT["BALL"][1]) + KIT["BAND"][1]) / 2)) <= TOL
    assert m.recipe["combine"] == "midpoint" and len(m.recipe["inputs"]) == 2
    # two skew axes: the bush (dir D through c) and the pin axis (z through p): closest points and gap
    bush = snap(asm, _faces(asm, "BUSH", "cylinder")[0].ref, "cylinder_axis_mid")
    pin = snap(asm, _faces(asm, "PIN", "cylinder")[0].ref, "cylinder_axis_mid")
    c, p = np.asarray(KIT["BUSH"][1]), np.asarray(KIT["PIN"][1])
    d2 = np.array([0, 0, 1.0])
    n = np.cross(D, d2)
    w = p - c
    t1, t2 = np.cross(w, d2) @ n / (n @ n), np.cross(w, D) @ n / (n @ n)
    c1, c2 = c + t1 * D, p + t2 * d2
    r = axis_axis(bush, pin)
    assert r.exact and _err(r.point, g((c1 + c2) / 2)) <= TOL
    assert r.gap_mm == pytest.approx(np.linalg.norm(c1 - c2), abs=TOL) and r.gap_mm > 1.0
    assert _err(axis_axis(bush, pin, at="a").point, g(c1)) <= TOL
    # axis through the block's top plane
    topf = _near(_faces(asm, "BLOCK", "plane"), g(np.asarray(KIT["BLOCK"][1]) + [5.0, 10.0, 30.0]))
    pl = snap(asm, topf.ref, "plane_point", _cen(topf))
    r = axis_plane(pin, pl)
    assert r.exact and _err(r.point, g([p[0], p[1], 30.0])) <= TOL
    # refusals: parallel axes, parallel axis and plane, a plane where an axis is needed
    assert axis_axis(pin, pin).status == "refused" and "parallel" in axis_axis(pin, pin).message
    side = _near(_faces(asm, "BLOCK", "plane"), g(np.asarray(KIT["BLOCK"][1]) + [10.0, 10.0, 15.0]))
    assert axis_plane(pin, snap(asm, side.ref, "plane_point", _cen(side))).status == "refused"
    assert axis_axis(pl, pin).status == "refused" and axis_plane(pin, pin).status == "refused"


def test_arbitrary_rotations_within_file_precision(tmp_path):
    """General rotations (12-digit direction cosines in the file): still <= 1e-9 mm."""
    A, B = F.placement_arbitrary()
    for unit in ("mm", "m"):
        F.write(tmp_path / "a.step", [Node("BALL", shape=F.sphere([123.4, -456.7, 789.1], 11.0)),
                                      Node("BUSH", shape=F.bush([100.0, 50.0, -25.0], D, 9.0, 24.0))], unit, A, B)
        asm = load_assembly(tmp_path / "a.step", mesh=False)
        assert _err(snap(asm, 0, "sphere_centre").point, F.to_global(A @ B, [123.4, -456.7, 789.1])) <= TOL
        f = _faces(asm, "BUSH", "cylinder")[0]
        assert _err(snap(asm, f.id, "cylinder_axis_mid").point, F.to_global(A @ B, [100.0, 50.0, -25.0])) <= TOL


def test_non_analytic_faces_refused_with_fit_fallback(kit):
    asm, _ = kit
    T = F.T_ALL
    nb = _faces(asm, "NBALL")
    assert nb and all(f.surface == "bspline" for f in nb)
    r = snap(asm, nb[0].ref, "sphere_centre")
    assert r.status == "refused" and not r.ok and r.point is None and r.suggestion == "sphere_fit"
    assert "not an exact sphere" in r.message and "fit" in r.message and r.status_code.value == "INPUT_OUT_OF_RANGE"
    fit = snap(asm, nb[0].ref, "sphere_fit")
    assert fit.status == "fit" and not fit.exact and fit.residual_rms_mm is not None and fit.residual_max_mm < 1e-6
    assert _err(fit.point, F.to_global(T, [1.0, 2.0, 3.0])) < 1e-6 and fit.radius == pytest.approx(7.0, abs=1e-6)
    side = max(_faces(asm, "NBUSH"), key=lambda f: f.signature["area"])
    r = snap(asm, side.ref, "cylinder_axis_mid")
    assert r.status == "refused" and "not an exact cylinder" in r.message and r.suggestion == "cylinder_fit"
    assert snap(asm, side.ref, "cylinder_axis_at", end="start").suggestion == "cylinder_fit"
    fit = snap(asm, side.ref, "cylinder_fit")
    assert fit.status == "fit" and fit.residual_max_mm < 1e-6 and fit.radius == pytest.approx(5.0, abs=1e-6)
    assert _err(fit.point, F.to_global(T, [-20.0, -30.0, 40.0])) < 1e-6 and _par(fit.axis[1], F.dir_global(T, D)) < 1e-6
    # the exact cylinder fitted gives the same answer (a fit on an analytic face is still labelled fit)
    f = snap(asm, _faces(asm, "BUSH", "cylinder")[0].ref, "cylinder_fit")
    assert f.status == "fit" and _err(f.point, F.to_global(T, KIT["BUSH"][1])) < 1e-6


def test_mode_mismatch_and_bad_input_give_statuses(kit):
    """No exception for any wrong use: each is a clear refused status."""
    asm, _ = kit
    plane = _faces(asm, "BLOCK", "plane")[0]
    sph = _faces(asm, "BALL", "sphere")[0]
    cases = {
        "sphere on plane": (snap(asm, plane.ref, "sphere_centre"), "not an exact sphere"),
        "cylinder on sphere": (snap(asm, sph.ref, "cylinder_axis_mid"), "not an exact cylinder"),
        "torus on plane": (snap(asm, plane.ref, "torus_centre"), "not an exact torus"),
        "cone on sphere": (snap(asm, sph.ref, "cone_apex"), "not an exact cone"),
        "plane on sphere": (snap(asm, sph.ref, "plane_point", _cen(sph)), "not an exact plane"),
        "unknown mode": (snap(asm, sph.ref, "centre_of_mass"), "unknown snap mode"),
        "no face": (snap(asm, 10 ** 6, "sphere_centre"), "no such face"),
        "garbage ref": (snap(asm, "LBJ", "sphere_centre"), "no such face"),
        "bad hit": (snap(asm, plane.ref, "plane_point", [1.0, "x", 3.0]), "finite 3-vector"),
        "nan hit": (snap(asm, plane.ref, "plane_point", [np.nan, 0, 0]), "finite 3-vector"),
        "hit far": (snap(asm, plane.ref, "plane_point", _cen(plane) + 50.0), "wrong face"),
        "plane no hit": (snap(asm, plane.ref, "plane_point"), "needs hit_point"),
        "vertex no hit": (snap(asm, plane.ref, "vertex"), "needs hit_point"),
        "axis_at no hit": (snap(asm, _faces(asm, "BUSH", "cylinder")[0].ref, "cylinder_axis_at"), "needs hit_point"),
        "bad end": (snap(asm, _faces(asm, "BUSH", "cylinder")[0].ref, "cylinder_axis_at", end="middle"), "end must"),
        "no circle": (snap(asm, plane.ref, "circle_centre", _cen(plane)), "no circular edge"),
        "two circles": (snap(asm, _faces(asm, "PIN", "cylinder")[0].ref, "circle_centre"), "give hit_point or edge"),
        "edge not circle": (snap(asm, plane.ref, "circle_centre", edge=1), "not a circular edge"),
        "edge missing": (snap(asm, plane.ref, "circle_centre", edge=99), "does not exist"),
        "csys missing": (csys_point(asm, "NOPE"), "no coordinate system named"),
    }
    for what, (r, text) in cases.items():
        assert r.status == "refused" and not r.ok, what
        assert text in r.message, (what, r.message)
    assert "modes for a plane: plane_point" in cases["sphere on plane"][0].message
    assert cases["sphere on plane"][0].suggestion is None      # an analytic face of another type: no fit offered


def test_tessellated_face_refused_and_fitted(tmp_path):
    F.write_tessellated(tmp_path / "t.step", F.sphere([5.0, 6.0, 7.0], 4.0))
    asm = load_assembly(tmp_path / "t.step")
    assert [f.surface for f in asm.faces] == ["tessellated"]
    r = snap(asm, 0, "sphere_centre")
    assert r.status == "refused" and "not an exact sphere" in r.message and "tessellated" in r.message
    fit = snap(asm, 0, "sphere_fit")
    assert fit.status == "fit" and _err(fit.point, [5.0, 6.0, 7.0]) < 1e-6 and fit.residual_rms_mm < 1e-6
    assert asm.mesh.triangles.shape[0] > 100 and set(asm.mesh.face_id) == {0}


def test_mesh_and_face_reference_format(kit):
    asm, _ = kit
    m = asm.mesh
    assert m.vertices.dtype == np.float64 and m.vertices.shape[1] == 3
    assert m.triangles.dtype == np.int32 and m.triangles.shape[1] == 3 and m.face_id.dtype == np.int32
    assert len(m.face_id) == len(m.triangles) and m.triangles.max() < len(m.vertices) and m.triangles.min() >= 0
    assert len(m.face_instance) == len(asm.faces) == len(m.face_surface)
    assert set(np.unique(m.face_id)) == set(range(len(asm.faces)))       # every face drawn
    assert m.instance_paths[m.face_instance[0]] == asm.instances[asm.faces[0].instance].path
    # triangles of the ball lie within the deflection of the exact sphere and face outward
    f = _faces(asm, "BALL", "sphere")[0]
    c = F.to_global(F.T_ALL, KIT["BALL"][1])
    tri = m.triangles[m.face_id == f.id]
    V = m.vertices[tri]
    assert np.max(np.abs(np.linalg.norm(V - c, axis=2) - 11.0)) <= m.deflection + 1e-9
    nrm = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
    keep = np.linalg.norm(nrm, axis=1) > 1e-9                      # pole triangles of zero area have no normal
    assert keep.sum() > 0.9 * len(nrm) and np.all(np.einsum("ij,ij->i", nrm[keep], V.mean(1)[keep] - c) > 0)
    arr = m.to_arrays()
    assert set(arr) >= {"vertices", "triangles", "face_id", "face_instance", "face_surface", "instance_paths"}
    # stable face references: dict round trip, resolution, signature content
    ref = f.ref
    assert FaceRef.from_dict(ref.to_dict()) == ref and asm.face(ref.to_dict()).id == f.id and asm.face(ref).id == f.id
    sig = ref.signature
    assert sig["surface"] == "sphere" and sig["params"] == {"radius": 11.0}
    assert sig["area"] == pytest.approx(4 * np.pi * 121.0, rel=1e-9) and _err(sig["centroid"], c) < 1e-6
    assert _err(sig["position"]["centre"], c) <= TOL
    assert asm.face(FaceRef(ref.instance, 99)) is None and asm.face(FaceRef("NOPE", 1)) is None


def test_coordinate_systems(tmp_path):
    """Named AXIS2_PLACEMENT_3D items in a part's and an assembly's shape representation are read from the STEP
    entity model and placed through the assembly tree."""
    p = tmp_path / "c.step"
    F.write(p, [Node("BALL", shape=F.sphere([10.0, 20.0, 30.0], 5.0))])
    asm0 = load_assembly(p, mesh=False)
    assert asm0.csys == [] and "no named coordinate system" in asm0.csys_note
    F.add_csys(p, "BALL", {"CSYS_LBJ": ([10.0, 20.0, 30.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])})
    F.add_csys(p, "SUSPENSION", {"ASM_CS": ([1.5, -2.25, 3.0], [0.0, 0.6, 0.8], [1.0, 0.0, 0.0])})
    asm = load_assembly(p, mesh=False)
    by = {c.name: c for c in asm.csys}
    assert set(by) == {"CSYS_LBJ", "ASM_CS"} and "2 named coordinate system" in asm.csys_note
    assert by["CSYS_LBJ"].instance == "CAR/SUSPENSION/CORNER/BALL" and by["ASM_CS"].instance == "CAR/SUSPENSION"
    assert _err(by["CSYS_LBJ"].origin, F.to_global(F.T_ALL, [10.0, 20.0, 30.0])) <= TOL
    assert _err(by["ASM_CS"].origin, F.to_global(F.T_SUB, [1.5, -2.25, 3.0])) <= TOL
    assert _err(by["ASM_CS"].axes[2], F.dir_global(F.T_SUB, [0.0, 0.6, 0.8])) <= TOL
    r = csys_point(asm, "CSYS_LBJ")
    assert r.exact and _err(r.point, snap(asm, 0, "sphere_centre").point) <= TOL
    # metres: local numbers scaled by the file unit
    pm = tmp_path / "cm.step"
    F.write(pm, [Node("BALL", shape=F.sphere([10.0, 20.0, 30.0], 5.0))], unit="m")
    F.add_csys(pm, "BALL", {"CSYS_LBJ": ([10.0, 20.0, 30.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])}, unit_scale=1e-3)
    assert _err(csys_point(load_assembly(pm, mesh=False), "CSYS_LBJ").point, r.point) <= TOL
    # two distinct products that share a name: neither gets the csys (review LOW-6)
    pd = tmp_path / "dup.step"
    F.write(pd, [Node("BALL", F.placement(None, [0, 0, 0]), shape=F.sphere([0.0, 0.0, 0.0], 5.0)),
                 Node("BALL", F.placement(None, [100.0, 0, 0]), shape=F.sphere([0.0, 0.0, 0.0], 5.0))])
    F.add_csys(pd, "BALL", {"CS_B": ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])})
    asm = load_assembly(pd, mesh=False)
    assert asm.csys == [] and "shared by 2 products" in asm.csys_note
    # one product placed twice: two placements, refused until the instance is given, never guessed
    pt = tmp_path / "twice.step"
    ball = F.sphere([0.0, 0.0, 0.0], 5.0)
    F.write_tree(pt, ("asm", "ROOT", [(F.placement(None, [0, 0, 0]), ("part", "BALL", ball, "B1")),
                                      (F.placement(None, [100.0, 0, 0]), ("part", "BALL", ball, "B2"))]))
    F.add_csys(pt, "BALL", {"CS_B": ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])})
    asm = load_assembly(pt, mesh=False)
    assert len(asm.csys) == 2
    r = csys_point(asm, "CS_B")
    assert r.status == "refused" and "placed 2 times" in r.message
    r1 = csys_point(asm, "CS_B", "ROOT/B2")
    assert r1.exact and _err(r1.point, [100.0, 0, 0]) <= TOL


def test_csys_mixed_units_not_placed(tmp_path):
    """A file whose contexts assign different length units: the csys reader refuses to scale (review LOW-7)."""
    p = tmp_path / "mix.step"
    F.write(p, [Node("BALL", shape=F.sphere([10.0, 20.0, 30.0], 5.0))])
    F.add_csys(p, "BALL", {"CS": ([10.0, 20.0, 30.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])})
    txt = p.read_text(encoding="utf-8")
    k = txt.rfind("SI_UNIT(.MILLI.,.METRE.)")
    p.write_text(txt[:k] + "SI_UNIT($,.METRE.)" + txt[k + len("SI_UNIT(.MILLI.,.METRE.)"):], encoding="utf-8")
    asm = load_assembly(p, mesh=False)
    assert asm.csys == [] and "mixes length units" in asm.csys_note


# ---------------------------------------------------------------------------------------------- full corners

def _source(path):
    doc = yaml.safe_load(open(path, encoding="utf-8"))
    return doc, doc["corners"][0]


def _build_corner(path, P, o, R, unit="mm", T_sub=None, T_subsub=None, extra_centre=300.0, drop=(), dup=None,
                  shuffle=False):
    T = (F.T_SUB if T_sub is None else T_sub) @ (F.T_SUBSUB if T_subsub is None else T_subsub)
    nodes, plan = F.corner_parts(P, T)
    nodes = [n for n in nodes if n.name not in drop]
    if dup:
        nodes += dup(T)
    if shuffle:
        nodes = nodes[::-1]
    up, left = R.T @ [0, 0, 1.0], R.T @ [0, 1.0, 0]
    extra = [F.plate("GROUND_PLATE", o, up), F.plate("CENTRE_PLATE", o + extra_centre * R.T @ [1.0, 0, 0], left, 200)]
    F.write(path, nodes, unit, T_sub, T_subsub, extra)
    return plan


def _pick_all(asm, s, plan, P):
    """Pick every point as a user would: click the feature, choose the mode."""
    def fs(name, surf=None):
        return _faces(asm, name, surf)
    out = {}
    for key, (name, how) in plan.items():
        if how == "cylinder_axis_mid":
            r = snap(asm, fs(name, "cylinder")[0].ref, how)
        elif how == "bore":
            r = snap(asm, min(fs(name, "cylinder"), key=lambda f: f.signature["params"]["radius"]).ref,
                     "cylinder_axis_mid")
        elif how in ("sphere_centre", "cone_apex", "torus_centre"):
            r = snap(asm, fs(name, how.split("_")[0])[0].ref, how)
        elif how in ("cylinder_end", "cylinder_start"):
            r = snap(asm, fs(name, "cylinder")[0].ref, "cylinder_axis_at", end=how.split("_")[1])
        elif how == "vertex":
            r = snap(asm, _near(fs(name, "plane"), P[key]).ref, "vertex", P[key] + 0.2)
        elif how == "axis_axis":
            r = axis_axis(snap(asm, fs("PO_PIN_A", "cylinder")[0].ref, "cylinder_axis_mid"),
                          snap(asm, fs("PO_PIN_B", "cylinder")[0].ref, "cylinder_axis_mid"))
            assert r.gap_mm < 1e-9
        elif how == "circle_centre":
            f = _near(fs(name, "plane"), P[key])
            r = snap(asm, f.ref, "circle_centre", _cen(f))
        elif how == "midpoint":
            r = midpoint(snap(asm, fs("RD_EYE_A", "sphere")[0].ref, "sphere_centre"),
                         snap(asm, fs("RD_EYE_B", "sphere")[0].ref, "sphere_centre"))
        elif how == "axis_plane":
            pf = _near(fs("DC_PLATE", "plane"), P[key])
            r = axis_plane(snap(asm, fs("DC_EYE", "cylinder")[0].ref, "cylinder_axis_mid"),
                           snap(asm, pf.ref, "plane_point", _cen(pf)))
        else:  # pragma: no cover
            raise AssertionError(how)
        assert r.exact, (key, r.message)
        out[key] = r
        assert s.assign(key, r)["ok"]
    return out


def _plane_pick(asm, name, near):
    f = _near(asm.faces_of(f"CAR/{name}", surface="plane"), near)
    return snap(asm, f.ref, "plane_point", _cen(f))


def _compare_with_source(src_yaml, out_yaml, steer):
    from suspkin.model import load_hardpoints
    from suspkin.sweeps import sweep

    A = next(c for c in load_hardpoints(src_yaml).corners.values() if not c.mirrored)
    B = next(c for c in load_hardpoints(out_yaml).corners.values() if not c.mirrored)
    assert set(A.points) == set(B.points)
    err = max(float(np.linalg.norm(A.points[k] - B.points[k])) for k in A.points)
    assert err <= TOL, err
    assert A.topology.suspension == B.topology.suspension and A.topology.steering == B.topology.steering
    assert _err(A.topology.rack_axis, B.topology.rack_axis) <= 1e-15
    assert (A.loaded_radius or 0) == pytest.approx(B.loaded_radius or 0, abs=1e-12)
    t0 = sweep(src_yaml, bump=(-30, 30, 5), steer=steer, anti=False)
    t1 = sweep(out_yaml, bump=(-30, 30, 5), steer=steer, anti=False)
    assert list(t0.status) == list(t1.status) and list(t0.columns) == list(t1.columns)
    worst = 0.0                     # largest relative difference of any output
    for col in t0.columns:
        a, b = np.asarray(t0[col]), np.asarray(t1[col])
        if a.dtype.kind in "fc":
            assert np.array_equal(np.isnan(a), np.isnan(b)), col
            assert np.allclose(a, b, rtol=1e-9, atol=1e-9, equal_nan=True), col
            fin = np.isfinite(a) & np.isfinite(b)
            worst = max(worst, float(np.max(np.abs(a[fin] - b[fin]) / np.maximum(1.0, np.abs(a[fin])), initial=0.0)))
        else:
            assert list(a) == list(b), col
    return err, worst


@pytest.fixture(scope="module")
def dw(tmp_path_factory):
    """The s06 illustrative pushrod corner (pushrod, rocker, damper, rack) as solids in a Creo-frame car, nested
    two sub-assemblies deep; every hardpoint picked through the API."""
    tmp = tmp_path_factory.mktemp("dw")
    doc, c = _source(DW_YAML)
    R = rotation_from_axes("+Z", "+Y")
    o = np.array([12.5, -217.5, 350.25])
    P = F.cad_points(c["points"], R, o)
    plan = _build_corner(tmp / "dw.step", P, o, R)
    asm = load_assembly(tmp / "dw.step")
    s = PickSession(c["topology"], step=asm, symmetric_partner="FR")
    s.set_wheel(c["wheel"]["loaded_radius"])          # typed by the user, as in the source file
    picks = _pick_all(asm, s, plan, P)
    g = _plane_pick(asm, "GROUND_PLATE", o)
    cl = _plane_pick(asm, "CENTRE_PLATE", o + 300.0 * R.T @ [1.0, 0, 0])
    before = {"status": s.status(), "export": s.export(tmp / "x.yaml"), "written": (tmp / "x.yaml").exists()}
    frame = s.set_frame(preset="creo", ground=g, centreline=cl, axle_line="WC")
    return {"tmp": tmp, "asm": asm, "s": s, "P": P, "o": o, "R": R, "plan": plan, "picks": picks, "ground": g,
            "centre": cl, "before": before, "frame": frame}


def test_double_wishbone_corner_picked_matches_source(dw):
    s = dw["s"]
    assert set(s.required) == set(dw["P"]) - {"CP"} and s.optional == ["CP"] and s.unused == []
    st = dw["before"]["status"]
    assert st["missing"] == [] and st["frame"] == "frame not set" and not st["complete"]
    assert dw["before"]["export"]["ok"] is False and "frame not set" in dw["before"]["export"]["errors"]
    assert not dw["before"]["written"]
    assert dw["frame"]["ok"]
    o, how = s.origin_offset()
    assert _err(o, dw["o"]) <= TOL and "ground" in how
    assert s.status()["complete"]
    e = s.export(dw["tmp"] / "dw.yaml")
    assert e["ok"], e["errors"]
    v = e["validation"]
    assert v["errors"] == [] and v["checks"]["front_track_mm"] == pytest.approx(1200.0, abs=1e-6)
    assert "setup_checker_worst" in v["checks"] and v["findings"]
    assert "wheelbase" in v["not_run"] and "symmetry" in v["not_run"]
    err, worst = _compare_with_source(DW_YAML, e["path"], steer=(-20, 20, 10))
    assert err <= TOL and worst < 1e-9
    out = yaml.safe_load(open(e["path"], encoding="utf-8"))
    assert out["conventions"]["frame"] == "CAD_AXES" and out["conventions"]["cad_axes"] == {"forward": "+Z", "up": "+Y"}
    prov = out["corners"][0]["provenance"]["cad_pick"]
    assert set(prov) == set(dw["P"])
    for k, p in prov.items():
        assert p["file"] == "dw.step" and p["exact"] is True and p["status"] == "exact" and p["mode"]
        assert "residual_rms_mm" in p
        faces = [p["recipe"]["face"]] if "face" in p["recipe"] else [i["face"] for i in p["recipe"]["inputs"]]
        for f in faces:
            assert f["instance"].startswith("CAR/") and f["face"] >= 1 and f["signature"]["surface"]
    assert prov["PO"]["mode"] == "axis_axis" and prov["DC"]["mode"] == "axis_plane" and prov["RD"]["mode"] == "midpoint"


def test_macpherson_corner_picked_matches_source(tmp_path):
    """MacPherson (Blundell & Harty §2.3.2) in a CATIA-frame car written in metres, with general nested rotations;
    the origin from the picked CP (ground), a centre plate and the axle line through WC."""
    doc, c = _source(MP_YAML)
    R = rotation_from_axes("-X", "+Z")
    o = np.array([-1250.5, 40.25, -95.75])
    P = F.cad_points(c["points"], R, o)
    plan = _build_corner(tmp_path / "mp.step", P, o, R, unit="m")
    asm = load_assembly(tmp_path / "mp.step")
    assert asm.units["step_length_unit"] == "m"
    s = PickSession(c["topology"], step=asm, vehicle=doc["vehicle"])      # wheelbase for Ackermann, as typed
    s.set_wheel(c["wheel"]["loaded_radius"])
    assert set(s.required) == {"LF", "LR", "LBJ", "ST", "SL", "WC", "SP", "TRO", "TRI"} and s.optional == ["CP"]
    assert s.unused == []
    _pick_all(asm, s, plan, P)
    cl = _plane_pick(asm, "CENTRE_PLATE", o + 300.0 * R.T @ [1.0, 0, 0])
    assert s.set_frame(preset="catia", ground="CP", centreline=cl, axle_line="WC")["ok"]
    assert _err(s.origin_offset()[0], o) <= TOL
    e = s.export(tmp_path / "mp.yaml")
    assert e["ok"], e["errors"]
    err, worst = _compare_with_source(MP_YAML, e["path"], steer=(-20, 20, 10))
    assert err <= TOL


def test_partial_session_and_missing_frame_statuses(dw):
    """A partial session, a missing frame and bad frame input: clear statuses, nothing raised, nothing written."""
    doc, c = _source(DW_YAML)
    s = PickSession(c["topology"], step=dw["asm"])
    st = s.status()
    assert st["frame"] == "frame not set" and set(st["missing"]) == set(s.required) and not st["complete"]
    assert all(v["state"] == "missing" for v in st["required"].values())
    for k in ("LF", "LR", "LBJ"):
        assert s.assign(k, dw["picks"][k])["ok"]
    st = s.status()
    assert st["required"]["LF"]["state"] == "assigned" and "LF" not in st["missing"] and len(st["missing"]) == 13
    v = s.validate()
    assert v["ok"] and set(v["checks"]["link_lengths_mm"]) == {"LF-LR", "LF-LBJ", "LR-LBJ"}
    assert "frame not set" in v["not_run"]["s06_input_checks"] and "missing" in v["not_run"]["s06_input_checks"]
    assert "needs WC" in v["not_run"]["track"]
    doc_, why = s.to_document()
    assert doc_ is None and any("required hardpoints missing" in w for w in why) and "frame not set" in why
    e = s.export(dw["tmp"] / "partial.yaml")
    assert not e["ok"] and not (dw["tmp"] / "partial.yaml").exists()
    # assignment refusals
    bad = snap(dw["asm"], _faces(dw["asm"], "LF_BUSH", "plane")[0].ref, "sphere_centre")
    r = s.assign("UBJ", bad)
    assert not r["ok"] and "nothing assigned" in r["message"] and "UBJ" not in s.assignments
    assert not s.assign("XYZ", dw["picks"]["LF"])["ok"] and not s.assign("UBJ", "not a result")["ok"]
    assert s.unassign("LBJ")["ok"] and not s.unassign("LBJ")["ok"]
    # frame input errors keep the frame unset; references not yet picked make it incomplete
    assert not s.set_frame()["ok"] and not s.set_frame(preset="creo", forward="+Z", up="+Y")["ok"]
    assert not s.set_frame(preset="nx")["ok"] and not s.set_frame(forward="+Z", up="+Z")["ok"]
    assert not s.set_frame(forward="+Q", up="+Y")["ok"] and not s.set_frame(rotation=np.diag([1.0, 1.0, -1.0]))["ok"]
    assert not s.set_frame(preset="creo", origin=[0, 0, 0], ground=[0, 0, 0])["ok"]
    assert s.frame is None and s.frame_status() == "frame not set"
    assert s.set_frame(preset="creo", ground="CP", centreline=[0, 0, 0], axle_line="WC")["ok"]
    assert s.frame_status().startswith("frame incomplete") and "CP" in s.frame_status()
    assert s.set_frame(preset="creo", ground=[0, 0, 0])["ok"] and "centreline" in s.frame_status()
    # a too-long link (a misassigned point) is an error on partial data
    far = copy.copy(dw["picks"]["LBJ"])
    far.point = far.point + 5000.0
    s.assign("LBJ", far)
    assert any("link lengths outside" in m for m in s.validate()["errors"])
    # the double wishbone without a rod: the rod points become 'unused', not silently accepted
    s2 = PickSession({"suspension": "double_wishbone", "steering": {"type": "fixed_toe_link"}, "rod": "none",
                      "damper": "none"})
    assert {"PO", "PI", "RA1", "RA2", "RD", "DC"} <= set(s2.unused) and "RD" not in s2.required
    assert not s2.assign("PO", dw["picks"]["PO"])["ok"]
    with pytest.raises(ValueError):
        PickSession("no_such_topology")
    t = PickSession("macpherson")
    assert "template" in t.topology_note and "ST" in t.required


def test_validation_symmetry_and_wheelbase(dw, tmp_path):
    """Right-side picks (KEY_R) feed the existing left/right check; a partner axle file the wheelbase check."""
    s = PickSession.from_picks(dw["s"].to_picks())
    R, o = dw["R"], dw["o"]
    mir = lambda p: R.T @ (np.diag([1.0, -1.0, 1.0]) @ (R @ (p - o))) + o  # noqa: E731
    # synthetic right-side picks: exact mirror of LBJ, TRO offset 2 mm
    lbj = copy.copy(dw["picks"]["LBJ"])
    lbj.point = mir(dw["P"]["LBJ"])
    tro = copy.copy(dw["picks"]["TRO"])
    tro.point = mir(dw["P"]["TRO"]) + 2.0 * R.T @ [1.0, 0, 0]
    assert s.assign("LBJ_R", lbj)["ok"] and s.assign("TRO_R", tro)["ok"]
    assert set(s.status()["right_side"]) == {"LBJ_R", "TRO_R"}
    v = s.validate()
    assert v["checks"]["left_right_max_mm"] == pytest.approx(2.0, abs=1e-9)
    assert any("asymmetry" in w and "TRO 2.00 mm" in w for w in v["warnings"])
    # partner: the same corner 1550 mm behind, as a rear axle file
    doc, _ = s.to_document()
    rear = copy.deepcopy(doc)
    rear["axle"] = "rear"
    rear["corners"][0]["points"] = {k: (np.asarray(p) - 1550.0 * R.T @ [1.0, 0, 0]).tolist()
                                    for k, p in rear["corners"][0]["points"].items()}
    (tmp_path / "rear.yaml").write_text(yaml.safe_dump(rear, sort_keys=False), encoding="utf-8")
    v = s.validate(partner=tmp_path / "rear.yaml")
    assert v["checks"]["wheelbase_mm"] == pytest.approx(1550.0, abs=1e-9) and v["errors"] == []
    rear["corners"][0]["points"] = {k: (np.asarray(p) + 1200.0 * R.T @ [1.0, 0, 0]).tolist()
                                    for k, p in rear["corners"][0]["points"].items()}
    (tmp_path / "short.yaml").write_text(yaml.safe_dump(rear, sort_keys=False), encoding="utf-8")
    v = s.validate(partner=tmp_path / "short.yaml")
    assert any("wheelbase" in m for m in v["errors"])
    assert not s.export(tmp_path / "bad.yaml", partner=tmp_path / "short.yaml")["ok"]


def test_frame_suggestion_rotated_assembly_never_applied(tmp_path):
    """Four wheel discs and a ground plate: the suggestion finds forward and up on an assembly modelled in a
    permuted frame and on one yawed 7 deg off the CAD axes, and the session's frame stays unset."""
    # vehicle points (ISO) of the four wheel centres and the ground
    wc = {"FL": [0.0, 600.0, 230.0], "FR": [0.0, -600.0, 230.0], "RL": [-1550.0, 590.0, 235.0],
          "RR": [-1550.0, -590.0, 235.0]}
    for case in ("permuted", "yawed"):
        if case == "permuted":
            R = rotation_from_axes("-Y", "+X")         # car nose along CAD -Y, up along CAD +X
        else:
            th = np.radians(7.0)
            R = rotation_from_axes("+Z", "+Y")
            Rz = np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1.0]])
            R = Rz @ R                                  # vehicle axes yawed 7 deg in the CAD frame
        o = np.array([10.0, 20.0, 30.0])
        nodes = [Node(f"WHEEL_{k}", F.placement(F.frame_z(R.T @ [0, 1.0, 0]), R.T @ np.asarray(v) + o),
                      shape=F.bush([0, 0, 0], [0, 0, 1], 250.0, 200.0)) for k, v in wc.items()]
        nodes.append(F.plate("GROUND", o, R.T @ [0, 0, 1.0], 3000.0))
        from suspkin.cad.step import write_step
        write_step(tmp_path / f"{case}.step", Node("CAR", children=nodes))
        asm = load_assembly(tmp_path / f"{case}.step", mesh=False)
        W = {k: snap(asm, asm.faces_of(f"CAR/WHEEL_{k}", surface="cylinder")[0].ref, "cylinder_axis_mid").point
             for k in wc}
        g = _plane_pick(asm, "GROUND", o)
        s = PickSession("double_wishbone", step=asm)
        sug = s.suggest_frame(W, ground=g)
        assert sug is not None and sug.applied is False and s.frame is None and s.frame_status() == "frame not set"
        assert _err(sug.forward, R.T @ [1.0, 0, 0]) <= TOL and _err(sug.up, R.T @ [0, 0, 1.0]) <= TOL
        assert _err(sug.rotation, R) <= TOL
        assert any("cross-check" in n for n in sug.notes)
        if case == "permuted":
            assert (sug.forward_code, sug.up_code) == ("-Y", "+X") and sug.angle_to_codes_deg <= 1e-9
            assert sug.matching_presets == []
        else:
            assert sug.forward_code is None and sug.up_code is None
            assert sug.angle_to_codes_deg == pytest.approx(7.0, abs=1e-9)
            assert any("not aligned" in n for n in sug.notes)
    # ground from tyre-bottom points, forward from a left/right pair only
    R = rotation_from_axes("+Z", "+Y")
    W = {k: R.T @ np.asarray(v) for k, v in wc.items() if k in ("FL", "FR")}
    G = {k: R.T @ (np.asarray(v) - [0, 0, v[2]]) for k, v in wc.items() if k in ("FL", "FR")}
    sug = suggest_frame(W, ground_points=G)
    assert (sug.forward_code, sug.up_code) == ("+Z", "+Y") and set(sug.matching_presets) == {"creo", "solidworks",
                                                                                            "fusion"}
    assert suggest_frame(W) is None and suggest_frame({"FL": W["FL"]}, ground_points=G) is None
    assert {"creo", "solidworks", "catia", "fusion", "iso8855"} <= set(FRAME_PRESETS)


def test_custom_rotation_frame_exports_iso(dw, tmp_path):
    """A custom rotation (no axis codes): points written in ISO 8855; same corner to 1e-9 mm."""
    s = PickSession.from_picks(dw["s"].to_picks())
    s.set_frame(rotation=dw["R"], origin=dw["o"])
    e = s.export(tmp_path / "iso.yaml")
    assert e["ok"], e["errors"]
    out = yaml.safe_load(open(e["path"], encoding="utf-8"))
    assert out["conventions"]["frame"] == "ISO8855" and "rotation" in out["provenance"]["frame"]
    _compare_with_source(DW_YAML, e["path"], steer=None)


# ---------------------------------------------------------------------------------------------- save / relocate

def test_picks_file_round_trip(dw, tmp_path):
    save_picks(dw["s"], tmp_path / "p.yaml")
    doc = yaml.safe_load(open(tmp_path / "p.yaml", encoding="utf-8"))
    assert doc["schema"] == "suspkin.picks/1" and set(doc["points"]) == set(dw["P"])
    assert doc["frame"]["preset"] == "creo" and doc["frame"]["axle_line"] == "WC"
    assert doc["frame"]["ground"]["recipe"]["mode"] == "plane_point"
    s = load_picks(tmp_path / "p.yaml")
    assert s.status()["complete"] and _err(s.origin_offset()[0], dw["o"]) <= TOL
    for k, r in dw["s"].assignments.items():
        assert _err(s.assignments[k].point, r.point) == 0.0 and s.assignments[k].recipe == r.recipe
    a, b = s.to_document()[0], dw["s"].to_document()[0]
    assert a["corners"][0]["points"] == b["corners"][0]["points"] and a["conventions"] == b["conventions"]
    with pytest.raises(ValueError):
        PickSession.from_picks({"schema": "nope"})


@pytest.fixture(scope="module")
def dw_picks(dw):
    p = dw["tmp"] / "picks.yaml"
    save_picks(dw["s"], p)
    return p


def _revised(dw, name, **kw):
    path = dw["tmp"] / name
    _build_corner(path, kw.pop("P", dw["P"]), dw["o"], dw["R"], **kw)
    return path


def test_relocate_unchanged_file(dw, dw_picks):
    rep = relocate(dw_picks, dw["tmp"] / "dw.step")
    assert rep["summary"] == {"unchanged": len(dw["P"]) + 2}          # 17 points + ground and centre references
    assert all(r["method"].startswith("instance path + face index") for r in rep["points"].values())


def test_relocate_one_bush_moved_2mm(dw, dw_picks):
    P = dict(dw["P"])
    ax = (P["LR"] - P["LF"]) / np.linalg.norm(P["LR"] - P["LF"])
    P["LF"] = P["LF"] + 2.0 * ax                         # the bush slides 2 mm along its own axis
    rep = relocate(dw_picks, _revised(dw, "moved.step", P=P))
    moved = {k: r for k, r in rep["points"].items() if r["status"] != "unchanged"}
    assert set(moved) == {"LF"} and moved["LF"]["status"] == "moved"
    assert moved["LF"]["message"] == "moved 2.000 mm" and moved["LF"]["distance_mm"] == pytest.approx(2.0, abs=1e-9)
    assert _err(moved["LF"]["new"], P["LF"]) <= TOL
    assert all(r["distance_mm"] <= 1e-6 for k, r in rep["points"].items() if k != "LF")
    assert rep["summary"] == {"unchanged": len(dw["P"]) - 1 + 2, "moved": 1}
    s = rep["session"]
    assert set(s.assignments) == set(dw["P"]) and s.frame is not None and s.status()["complete"]


def test_relocate_reordered_tree(dw, dw_picks):
    rep = relocate(dw_picks, _revised(dw, "reordered.step", shuffle=True))
    assert rep["summary"] == {"unchanged": len(dw["P"]) + 2}


def test_relocate_part_deleted(dw, dw_picks):
    rep = relocate(dw_picks, _revised(dw, "deleted.step", drop=("TRI_BALL",)))
    tri = rep["points"]["TRI"]
    assert tri["status"] == "not found" and "not in the revised file" in tri["message"]
    assert rep["summary"] == {"unchanged": len(dw["P"]) - 1 + 2, "not found": 1}
    assert "TRI" not in rep["session"].assignments and "TRI" in rep["session"].status()["missing"]


def test_relocate_duplicate_identical_parts_ambiguous(dw, dw_picks):
    """The LF bush replaced by two identical instances of the same name, neither at the old place: ambiguous, the
    candidates listed, nothing chosen."""
    P = dw["P"]
    ax = (P["LR"] - P["LF"]) / np.linalg.norm(P["LR"] - P["LF"])

    def dup(T):
        out = []
        for sh in (-5.0, 5.0):
            out.append(Node("LF_BUSH", F.placement(F.frame_z(F.dir_local(T, ax)), F.to_local(T, P["LF"] + sh * ax)),
                            shape=F.bush([0, 0, 0], [0, 0, 1], 9.0, 24.0)))
        return out
    rep = relocate(dw_picks, _revised(dw, "dup.step", drop=("LF_BUSH",), dup=dup))
    r = rep["points"]["LF"]
    assert r["status"] == "ambiguous" and len(r["candidates"]) == 2 and "not guessed" in r["message"]
    assert "LF" not in rep["session"].assignments
    assert rep["summary"] == {"unchanged": len(dw["P"]) - 1 + 2, "ambiguous": 1}


def test_relocate_renumbered_face_found_by_signature(dw, dw_picks):
    """A stale face index (the part re-modelled with its faces in another order) is caught by the signature check
    and the face is found by the signature search in the same instance."""
    doc = yaml.safe_load(open(dw_picks, encoding="utf-8"))
    rec = doc["points"]["LBJ"]["recipe"]["face"]
    rec["face"] = 2                                 # now names a planar face of the band
    rep = relocate(doc, dw["tmp"] / "dw.step")
    assert rep["points"]["LBJ"]["status"] == "unchanged"
    assert rep["points"]["LBJ"]["method"].startswith("part-local signature search")


def test_relocate_sphere_remodelled_as_bspline_refused(dw, dw_picks):
    doc = yaml.safe_load(open(dw_picks, encoding="utf-8"))
    path = dw["tmp"] / "nurbs.step"

    def dup(T):
        return [Node("TRI_BALL", F.placement(None, F.to_local(T, dw["P"]["TRI"])), shape=F.nurbs(F.sphere([0, 0, 0],
                                                                                                         8.0)))]
    _build_corner(path, dw["P"], dw["o"], dw["R"], drop=("TRI_BALL",), dup=dup)
    rep = relocate(doc, path)
    assert rep["points"]["TRI"]["status"] == "changed"          # a B-spline face is not the same shape
    assert "re-pick needed" in rep["points"]["TRI"]["message"] and "TRI" not in rep["session"].assignments


# ---------------------------------------------------------------------------------------------- CLI

def test_cli(dw, dw_picks, tmp_path, capsys):
    from suspkin.__main__ import main

    step = str(dw["tmp"] / "dw.step")
    assert main(["cad-pick", "list-faces", step, "--surface", "sphere", "--json", str(tmp_path / "f.json"),
                 "--mesh", str(tmp_path / "m.npz")]) == 0
    out = capsys.readouterr().out
    assert "LBJ_BEARING" in out and "coordinate systems" in out
    m = np.load(tmp_path / "m.npz")
    assert m["triangles"].shape[1] == 3 and len(m["face_id"]) == len(m["triangles"])
    lbj = _faces(dw["asm"], "LBJ_BEARING", "sphere")[0]
    assert main(["cad-pick", "snap", step, "--face", str(lbj.id), "--mode", "sphere_centre", "--picks",
                 str(tmp_path / "p.yaml"), "--key", "LBJ", "--topology", "double_wishbone"]) == 0
    assert "exact" in capsys.readouterr().out and (tmp_path / "p.yaml").exists()
    assert main(["cad-pick", "snap", step, "--face", str(lbj.id), "--mode", "cylinder_axis_mid"]) == 1
    assert "not an exact cylinder" in capsys.readouterr().out
    # apply: frame not set -> exit 1, nothing written; with the frame flags -> the YAML
    picks = load_picks(dw_picks)
    picks.clear_frame()
    save_picks(picks, tmp_path / "noframe.yaml")
    assert main(["cad-pick", "apply", str(tmp_path / "noframe.yaml"), "--out", str(tmp_path / "c.yaml")]) == 1
    out = capsys.readouterr().out
    assert "frame not set" in out and "nothing written" in out and not (tmp_path / "c.yaml").exists()
    o = [str(v) for v in dw["o"]]
    assert main(["cad-pick", "apply", str(tmp_path / "noframe.yaml"), "--out", str(tmp_path / "c.yaml"), "--preset",
                 "creo", "--origin", *o]) == 0
    _compare_with_source(DW_YAML, tmp_path / "c.yaml", steer=None)
    assert main(["cad-pick", "relocate", str(dw_picks), step, "--out", str(tmp_path / "r.yaml"), "--report",
                 str(tmp_path / "r.md")]) == 0
    assert "| LF | unchanged |" in (tmp_path / "r.md").read_text(encoding="utf-8")
    deleted = _revised(dw, "cli_deleted.step", drop=("TRI_BALL",))
    assert main(["cad-pick", "relocate", str(dw_picks), str(deleted)]) == 2
    assert "TRI: not found" in capsys.readouterr().out


def test_snaps_independent_of_the_mesh(kit, tmp_path):
    """Coordinates come from the B-rep, never the mesh: a 50x coarser mesh, or none, gives bit-identical snaps."""
    asm, unit = kit
    coarse = load_assembly(asm.path, deflection=5.0, angular_deflection=1.0)
    none = load_assembly(asm.path, mesh=False)
    assert none.mesh is None and len(coarse.mesh.triangles) < len(asm.mesh.triangles)
    for f in asm.faces:
        for mode in ("sphere_centre", "cylinder_axis_mid", "torus_centre", "cone_apex"):
            r0 = snap(asm, f.ref, mode)
            if r0.ok:
                for other in (coarse, none):
                    r1 = snap(other, f.ref, mode)
                    assert r1.ok and np.array_equal(r0.point, r1.point)


def test_axis_points_close_together_are_not_a_short_link():
    """Two points on an axis are not a link: a rocker's two bearings 9 mm apart (RA1-RA2) pass the link-length
    check that guards against wrong units; a real link under 10 mm still fails it."""
    import yaml

    from suspkin.cad.link import CadImportReport, CadMap, _sanity
    doc = yaml.safe_load(open("data/ulm019_front.yaml"))
    c = doc["corners"][0]
    ra1, ra2 = np.array(c["points"]["RA1"], float), np.array(c["points"]["RA2"], float)
    mid, u = 0.5 * (ra1 + ra2), (ra2 - ra1) / np.linalg.norm(ra2 - ra1)
    c["points"]["RA1"], c["points"]["RA2"] = (mid - 4.5 * u).tolist(), (mid + 4.5 * u).tolist()
    rep = CadImportReport(documents={"front": doc})
    _sanity(rep, CadMap())
    assert not any("link lengths outside" in i.message for i in rep.issues), [i.message for i in rep.issues]
    c["points"]["PI"] = (np.array(c["points"]["PO"], float) + [0, 0, 5.0]).tolist()   # a 5 mm pushrod: wrong
    rep = CadImportReport(documents={"front": doc})
    _sanity(rep, CadMap())
    assert any("link lengths outside" in i.message and "PO-PI" in i.message for i in rep.issues)
