"""Regression tests for the independent review of ``suspkin.cad.pick`` (theory/notes/review_pick/review_pick.md): one
test per finding, built from the reviewer's reproductions (t_reloc.py, t_hit.py, t_mirror.py, t_err.py, t_fitres.py,
t_export.py). Each failed on the code before the fix (1c26bf3). The rule they guard: no relocation may report a
wrong "unchanged" or silently re-target a pick to another feature."""
import copy
import math
import os

import numpy as np
import pytest
import yaml

from conftest import ROOT

pytest.importorskip("OCP")

import cad_pick_fixtures as F  # noqa: E402
from suspkin.cad.pick import (PickSession, axis_axis, axis_plane, load_assembly, load_picks, midpoint,  # noqa: E402
                              relocate, save_picks, snap)
from suspkin.cad.step import Node  # noqa: E402

TOL = 1e-9
DW_YAML = os.path.join(ROOT, "data", "reference", "illustrative_pushrod_corner.yaml")


# ---------------------------------------------------------------------------------------------- reviewer's parts

def _box(x, y, z, dx, dy, dz):
    return F.box([x, y, z], dx, dy, dz)


def clevis(l1=8.0):
    """A base plate with two lugs and one bore through both: two identical bore faces, one per lug."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse

    b = _box(0, 0, 0, 40, 20, 5)
    b = BRepAlgoAPI_Fuse(b, _box(0, 0, 5, l1, 20, 20)).Shape()
    b = BRepAlgoAPI_Fuse(b, _box(32, 0, 5, 8, 20, 20)).Shape()
    return BRepAlgoAPI_Cut(b, F.cylinder([-5, 10, 15], [1, 0, 0], 5.0, 60.0)).Shape()


def bracket(fillet=False):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    b = BRepAlgoAPI_Fuse(_box(0, 0, 0, 40, 40, 10), F.cylinder([30, 30, 10], [0, 0, 1], 3.0, 15.0)).Shape()
    if fillet:
        mf = BRepFilletAPI_MakeFillet(b)
        mf.Add(1.0, TopoDS.Edge(TopExp_Explorer(b, TopAbs_EDGE).Current()))
        b = mf.Shape()
    return b


BALL = F.sphere([0, 0, 0], 12.5)
T0 = {"c": F.placement(None, [100, 0, 0]), "b": F.placement(None, [0, 100, 0]), "ball": F.placement(None, [0, 0, 300])}


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def about(R, c, T):
    """Rotate a part about its local point c, then place it with T."""
    return T @ F.placement(R, np.asarray(c, float) - R @ np.asarray(c, float))


def tree(cl=None, br=None, Tc=None, Tb=None, Tball=None, bname="BRACKET"):
    cl = clevis() if cl is None else cl
    return ("asm", "ROOT", [(T0["c"] if Tc is None else Tc, ("part", "CLEVIS", cl, "CLEVIS")),
                            (T0["b"] if Tb is None else Tb, ("part", bname, bracket() if br is None else br, bname)),
                            (T0["ball"] if Tball is None else Tball, ("part", "BALL", BALL, "BALL"))])


def _fs(asm, path, surf):
    return [f for f in asm.faces_of(path) if f.surface == surf]


@pytest.fixture(scope="module")
def picks(tmp_path_factory):
    """The reviewer's session: LF on lug 1's bore, UBJ a corner vertex of the bracket's top face, LBJ the ball,
    UF the bracket pin's end."""
    tmp = tmp_path_factory.mktemp("rev")
    F.write_tree(tmp / "r0.step", tree())
    a0 = load_assembly(tmp / "r0.step", mesh=False)
    s = PickSession("double_wishbone", step=a0)
    lf = [b for b in _fs(a0, "ROOT/CLEVIS", "cylinder") if b.signature["centroid"][0] < 110][0]
    assert s.assign("LF", snap(a0, lf.id, "cylinder_axis_mid"))["ok"]
    top = [f for f in _fs(a0, "ROOT/BRACKET", "plane") if abs(f.signature["centroid"][2] - 10) < 1e-9
           and abs(f.signature["position"]["normal"][2]) > 0.99][0]
    assert s.assign("UBJ", snap(a0, top.id, "vertex", [1.0, 101.0, 10.0]))["ok"]
    assert s.assign("LBJ", snap(a0, _fs(a0, "ROOT/BALL", "sphere")[0].id, "sphere_centre"))["ok"]
    assert s.assign("UF", snap(a0, _fs(a0, "ROOT/BRACKET", "cylinder")[0].id, "cylinder_axis_at", end="end"))["ok"]
    return {"tmp": tmp, "s": s, "a0": a0}


def _reloc(picks, name, t):
    p = picks["tmp"] / name
    F.write_tree(p, t)
    return relocate(picks["s"], load_assembly(p, mesh=False))


def _never_wrong(rep, truth):
    """No pick is 'unchanged' or 'moved' to a point other than where its own feature really went."""
    for k, r in rep["points"].items():
        if r["status"] in ("unchanged", "moved"):
            assert k in truth, (k, r)
            assert np.linalg.norm(np.asarray(r["new"]) - truth[k]) <= 1e-6, (k, r)


# ---------------------------------------------------------------------------------------------- HIGH-1

def test_high1_sibling_bore_never_retargeted(picks):
    """Lug 1 thickened (its bore changes area): LF must not jump to lug 2's identical bore (was 'moved 32 mm')."""
    old = picks["s"].assignments
    for name, t in (("r_lug.step", tree(cl=clevis(10.0))),
                    ("r_lugmv.step", tree(cl=clevis(10.0), Tc=F.placement(None, [103, 1, 2])))):
        rep = _reloc(picks, name, t)
        lf = rep["points"]["LF"]
        assert lf["status"] == "changed" and "re-pick needed" in lf["message"], lf
        assert "LF" not in rep["session"].assignments
        truth = {k: old[k].point for k in ("UBJ", "LBJ", "UF")}
        _never_wrong(rep, truth)
        assert {rep["points"][k]["status"] for k in ("UBJ", "LBJ", "UF")} == {"unchanged"}


def test_high1_general_rotation_found_uniquely(picks):
    """The clevis and the ball moved and rotated generally: each pick is found on its own face and 'moved' by the
    exact rigid motion (the old global signature made LF ambiguous)."""
    from scipy.spatial.transform import Rotation

    Rg = Rotation.from_euler("xyz", [17, -23, 41], degrees=True).as_matrix()
    Tc, Tball = F.placement(Rg, [90, 5, -3]), F.placement(Rg, [1, 2, 303])
    rep = _reloc(picks, "r_gen.step", tree(Tc=Tc, Tball=Tball))
    old = picks["s"].assignments
    M = Tc @ np.linalg.inv(T0["c"])
    want_lf = M[:3, :3] @ old["LF"].point + M[:3, 3]
    assert rep["points"]["LF"]["status"] == "moved" and np.linalg.norm(rep["points"]["LF"]["new"] - want_lf) <= 1e-9
    assert rep["points"]["LBJ"]["distance_mm"] == pytest.approx(math.sqrt(14.0), abs=1e-9)
    assert rep["points"]["LBJ"]["status"] == "moved" and rep["points"]["LBJ"]["rotation_deg"] > 10.0
    assert rep["points"]["UBJ"]["status"] == "unchanged"


# ---------------------------------------------------------------------------------------------- HIGH-2

@pytest.mark.parametrize("ang", [90.0, 180.0])
def test_high2_rotated_part_never_unchanged(picks, ang):
    """Bracket rotated about its top-face normal: UBJ (a vertex chosen by the hit) must follow its own corner and
    report 'moved' (was 'unchanged 0.0')."""
    Tb = about(rotz(math.radians(ang)), [20, 20, 0.0], T0["b"])
    rep = _reloc(picks, f"r_rot{int(ang)}.step", tree(Tb=Tb))
    old = picks["s"].assignments
    M = Tb @ np.linalg.inv(T0["b"])
    truth = {k: M[:3, :3] @ old[k].point + M[:3, 3] for k in ("UBJ", "UF")}
    truth.update(LF=old["LF"].point, LBJ=old["LBJ"].point)
    _never_wrong(rep, truth)
    for k in ("UBJ", "UF"):
        r = rep["points"][k]
        assert r["status"] == "moved" and r["rotation_deg"] == pytest.approx(ang, abs=1e-6), (k, r)
        assert r["distance_mm"] == pytest.approx(np.linalg.norm(truth[k] - old[k].point), abs=1e-9)
        assert "rotated" in r["message"]


def test_high2_part_rotated_about_the_point_is_moved(picks):
    """The ball spun about its own centre: the point did not move, but its part did, so the report says moved."""
    rep = _reloc(picks, "r_spin.step", tree(Tball=T0["ball"] @ F.placement(rotz(0.7), [0, 0, 0])))
    r = rep["points"]["LBJ"]
    assert r["status"] == "moved" and r["distance_mm"] <= 1e-9 and "rotated" in r["message"], r


def test_fillet_edit_and_rename(picks):
    """A fillet on the bracket (its faces renumbered, the top face changed) and a renamed bracket."""
    rep = _reloc(picks, "r_fillet.step", tree(br=bracket(True)))
    old = picks["s"].assignments
    _never_wrong(rep, {k: old[k].point for k in old})
    assert rep["points"]["UF"]["status"] == "unchanged"
    assert rep["points"]["UBJ"]["status"] == "changed"                # its face lost an edge to the fillet
    rep = _reloc(picks, "r_rename.step", tree(bname="BRACKET_B"))
    for k in ("UBJ", "UF"):
        r = rep["points"][k]
        assert r["status"] == "renamed, verify" and "BRACKET_B" in r["message"] and k not in rep["session"].assignments
        assert np.linalg.norm(np.asarray(r["new"]) - old[k].point) <= 1e-9
    # renamed AND moved: not offered (placement differs), not found
    rep = _reloc(picks, "r_rename_mv.step", tree(bname="BRACKET_B", Tb=F.placement(None, [0, 105, 0])))
    assert rep["points"]["UF"]["status"] == "not found"


# ---------------------------------------------------------------------------------------------- HIGH-3

def test_high3_rear_corner_origin_on_front_axle(tmp_path):
    """A rear corner may not take its own WC as the axle line, and a rear export whose WC sits on x = 0 fails."""
    from suspkin.__main__ import main

    doc = yaml.safe_load(open(DW_YAML, encoding="utf-8"))
    c = doc["corners"][0]
    pts = {k: np.asarray(v, float) - [1550.0, 0, 0] for k, v in c["points"].items()}  # ISO, a rear corner
    nodes = [Node(f"P_{k}", F.placement(None, v), shape=F.sphere([0, 0, 0], 4.0)) for k, v in pts.items()]
    from suspkin.cad.step import write_step
    write_step(tmp_path / "rear.step", Node("CAR", children=nodes))
    asm = load_assembly(tmp_path / "rear.step", mesh=False)
    s = PickSession(c["topology"], axle="rear", corner_id="RL", step=asm)
    for k in pts:
        assert s.assign(k, snap(asm, asm.faces_of(f"CAR/P_{k}")[0].id, "sphere_centre"))["ok"]
    r = s.set_frame(preset="iso8855", ground="CP", centreline=[0, 0, 0], axle_line="WC")
    assert not r["ok"] and "FRONT axle line" in r["message"] and s.frame is None
    # the origin put on the rear axle by hand: export refused, never a mislabelled file
    assert s.set_frame(preset="iso8855", origin=[-1550.0, 0, 0])["ok"]
    e = s.export(tmp_path / "bad.yaml")
    assert not e["ok"] and any("front axle line" in m for m in e["errors"]) and not (tmp_path / "bad.yaml").exists()
    # with a front-axle reference: exported, x_WC = -1550
    assert s.set_frame(preset="iso8855", ground="CP", centreline=[0, 0, 0], axle_line=[0.0, 600.0, 230.0])["ok"]
    e = s.export(tmp_path / "rear.yaml")
    assert e["ok"], e["errors"]
    assert e["validation"]["checks"]["rear_wc_x_mm"] == pytest.approx(-1550.0)
    # CLI: --axle-line WC on a rear picks file is refused
    s.clear_frame()
    save_picks(s, tmp_path / "rp.yaml")
    assert main(["cad-pick", "apply", str(tmp_path / "rp.yaml"), "--out", str(tmp_path / "x.yaml"), "--preset",
                 "iso8855", "--ground", "0", "0", "0", "--centreline", "0", "0", "0", "--axle-line", "WC"]) == 1
    assert not (tmp_path / "x.yaml").exists()


# ---------------------------------------------------------------------------------------------- MEDIUM

def test_medium1_ground_and_centre_plane_checked(picks):
    """A ground pick on a side face, a centre pick on the top face, a non-ground key, a typo key: all refused."""
    a0, s = picks["a0"], PickSession.from_picks(picks["s"].to_picks())
    planes = _fs(a0, "ROOT/BRACKET", "plane")
    top = [f for f in planes if abs(f.signature["position"]["normal"][2]) > 0.99][0]
    side = [f for f in planes if abs(f.signature["position"]["normal"][1]) > 0.99][0]
    g_top = snap(a0, top.id, "plane_point", top.signature["centroid"])
    g_side = snap(a0, side.id, "plane_point", side.signature["centroid"])
    r = s.set_frame(preset="iso8855", ground=g_side, centreline=[0, 0, 0], axle_line="WC")
    assert not r["ok"] and "up axis" in r["message"]
    r = s.set_frame(preset="iso8855", ground=g_top, centreline=g_top, axle_line="WC")
    assert not r["ok"] and "lateral" in r["message"]
    assert s.set_frame(preset="iso8855", ground=g_top, centreline=g_side, axle_line="WC")["ok"]
    assert not s.set_frame(preset="iso8855", ground="UBJ", centreline=[0, 0, 0], axle_line="WC")["ok"]
    assert not s.set_frame(preset="iso8855", origin="zz")["ok"]
    assert not s.set_frame(preset="iso8855", ground="CP", centreline="LBJ", axle_line="WC")["ok"]


def test_medium2_picks_loader_refuses_bad_status_and_keys(picks):
    from suspkin.cad.pick.session import validate_picks_doc

    base = picks["s"].to_picks()
    assert validate_picks_doc(base) == [] and PickSession.from_picks(base).assignments.keys() == \
        picks["s"].assignments.keys()

    def bad(edit, text):
        d = copy.deepcopy(base)
        edit(d)
        with pytest.raises(ValueError, match=text):
            PickSession.from_picks(d)
    bad(lambda d: d["points"]["LBJ"].pop("status"), "status must be")
    bad(lambda d: d["points"]["LBJ"].update(status="fit"), "does not match")
    bad(lambda d: d["points"]["LBJ"]["recipe"].update(mode="sphere_fit") or d["points"]["LBJ"].update(
        mode="sphere_fit"), "a fit can never be exact")
    bad(lambda d: d["points"].update(BOGUS=copy.deepcopy(d["points"]["LBJ"])), "not a hardpoint")
    bad(lambda d: d["points"]["LBJ"].update(extra_field=1), "unknown key")
    bad(lambda d: d.update(junk=1), "unknown top-level key")
    bad(lambda d: d["step"].pop("sha256"), "binds to one STEP")
    bad(lambda d: d["points"]["LBJ"].update(mode="vertex"), "differs from the recipe")
    bad(lambda d: d["points"]["LBJ"]["recipe"].update(step_sha256="0" * 64), "another STEP file")
    rep = relocate({"schema": "suspkin.picks/1"}, picks["a0"])
    assert "error" in rep and rep["points"] == {} and rep["session"] is None


def test_medium3_one_picks_file_one_step(picks, tmp_path):
    """A pick from another STEP file is refused by assign, by combinations and by the CLI; apply refuses a changed
    STEP until the picks are relocated."""
    from suspkin.__main__ import main

    F.write_tree(tmp_path / "other.step", tree(Tball=F.placement(None, [0, 0, 310])))
    other = load_assembly(tmp_path / "other.step", mesh=False)
    s = PickSession.from_picks(picks["s"].to_picks())
    rb = snap(other, _fs(other, "ROOT/BALL", "sphere")[0].id, "sphere_centre")
    r = s.assign("TRI", rb)
    assert not r["ok"] and "another STEP file" in r["message"]
    m = midpoint(s.assignments["LBJ"], rb)
    assert m.status == "refused" and "different STEP files" in m.message
    # CLI snap --picks against the other file
    save_picks(picks["s"], tmp_path / "p.yaml")
    assert main(["cad-pick", "snap", str(tmp_path / "other.step"), "--face", str(rb.recipe["face"]["face"] - 1),
                 "--mode", "sphere_centre", "--picks", str(tmp_path / "p.yaml"), "--key", "TRI"]) == 1
    assert "TRI" not in load_picks(tmp_path / "p.yaml").assignments
    # apply on a changed STEP: refused unless relocated (the picks file points at r0.step)
    d = picks["s"].to_picks()
    d["step"]["file"] = str(tmp_path / "r0_copy.step")
    (tmp_path / "r0_copy.step").write_bytes(open(tmp_path / "other.step", "rb").read())     # content changed
    (tmp_path / "q.yaml").write_text(yaml.safe_dump(d, sort_keys=False), encoding="utf-8")
    assert main(["cad-pick", "apply", str(tmp_path / "q.yaml"), "--out", str(tmp_path / "o.yaml"), "--preset",
                 "iso8855", "--origin", "0", "0", "0"]) == 1
    assert not (tmp_path / "o.yaml").exists()


def test_medium4_degenerate_fits_and_true_max_residual(tmp_path):
    """A flat face fitted as a sphere or cylinder is refused (was a 138 m sphere with RMS 9e-5 mm); the reported
    max residual is the dense maximum, not the sample maximum (torus face fitted as a cylinder: 2.91 against 3.17)."""
    F.write(tmp_path / "f.step", [Node("FLAT", shape=F.nurbs(F.box([0, 0, 0], 40, 30, 5))),
                                  Node("TOR", shape=F.torus([0, 0, 0], [0, 0, 1], 20.0, 3.0))])
    asm = load_assembly(tmp_path / "f.step", mesh=False)
    flat = max(asm.faces_of("CAR/SUSPENSION/CORNER/FLAT"), key=lambda f: f.signature["area"])
    for mode in ("sphere_fit", "cylinder_fit"):
        r = snap(asm, flat.id, mode)
        assert r.status == "refused" and "degenerate fit" in r.message, (mode, r.message)
    tor = asm.faces_of("CAR/SUSPENSION/CORNER/TOR", surface="torus")[0]
    r = snap(asm, tor.id, "cylinder_fit")
    assert r.status == "fit"
    # truth: the torus surface densely, in global coordinates
    T = F.T_ALL
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 600), np.linspace(0, 2 * np.pi, 600))
    P = np.stack([(20 + 3 * np.cos(v)) * np.cos(u), (20 + 3 * np.cos(v)) * np.sin(u), 3 * np.sin(v)], -1).reshape(-1, 3)
    P = P @ T[:3, :3].T + T[:3, 3]
    o, d = r.axis
    w = P - o
    true_max = float(np.max(np.abs(np.linalg.norm(w - np.outer(w @ d, d), axis=1) - r.radius)))
    assert r.residual_max_mm >= true_max * (1 - 1e-6) and r.residual_max_mm <= true_max * (1 + 1e-3)
    assert "dense" in r.details["max_from"] or "grid" in r.details["max_from"]


# ---------------------------------------------------------------------------------------------- LOW

def test_low1_mirrored_placement_outward_winding(tmp_path):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse

    part = BRepAlgoAPI_Fuse(F.sphere([10, 20, 30], 5.0), F.cylinder([0, 0, 0], [0, 0, 1], 4.0, 20.0)).Shape()
    Tm = F.placement(None, [5.0, 0, 0])
    Tm[:3, :3] = np.diag([1.0, -1.0, 1.0])
    F.write_tree(tmp_path / "m.step", ("asm", "ROOT", [(np.eye(4), ("part", "P", part, "P_L")),
                                                       (Tm, ("part", "P", part, "P_R"))]))
    asm = load_assembly(tmp_path / "m.step")
    assert np.linalg.det(asm.instances[1].placement[:3, :3]) < 0
    m = asm.mesh
    for f in asm.faces:
        if f.surface != "sphere":
            continue
        r = snap(asm, f.id, "sphere_centre")
        T = asm.instances[f.instance].placement
        assert np.linalg.norm(r.point - (T[:3, :3] @ [10, 20, 30] + T[:3, 3])) <= TOL
        tri = m.triangles[m.face_id == f.id]
        V = m.vertices
        n = np.cross(V[tri[:, 1]] - V[tri[:, 0]], V[tri[:, 2]] - V[tri[:, 0]])
        keep = np.linalg.norm(n, axis=1) > 1e-9
        out = np.einsum("ij,ij->i", n[keep], V[tri].mean(1)[keep] - r.point) > 0
        assert out.mean() == 1.0, (asm.instances[f.instance].path, out.mean())


def test_low3_cylinder_axis_flipped_on_reexport(tmp_path):
    """The hub re-exported with its cylinder axis reversed: an 'end' pick stays on the same physical end."""
    shape = lambda flip: F.cylinder([0, 0, 40.0] if flip else [0, 0, 0], [0, 0, -1] if flip else [0, 0, 1],  # noqa
                                    25.0, 40.0)
    Tp = F.placement(rotz(0.3), [10, 20, 30])
    for nm, flip in (("h0.step", False), ("h1.step", True)):
        F.write_tree(tmp_path / nm, ("asm", "ROOT", [(Tp, ("part", "HUB", shape(flip), "HUB"))]))
    a0 = load_assembly(tmp_path / "h0.step", mesh=False)
    s = PickSession("double_wishbone", step=a0)
    cyl = a0.faces_of("ROOT/HUB", surface="cylinder")[0]
    assert s.assign("SP", snap(a0, cyl.id, "cylinder_axis_at", end="end"))["ok"]
    rep = relocate(s, tmp_path / "h1.step")
    assert rep["points"]["SP"]["status"] == "unchanged", rep["points"]["SP"]


def test_low4_combinations_and_edge_never_raise(picks):
    for fn, args in ((axis_axis, (None, None)), (midpoint, (None, None)), (axis_plane, (1, 2)),
                     (midpoint, (picks["s"].assignments["LBJ"], "x"))):
        r = fn(*args)
        assert r.status == "refused"
    a0 = picks["a0"]
    cyl = _fs(a0, "ROOT/BRACKET", "cylinder")[0]
    for e in ("1", 2.5, True):
        r = snap(a0, cyl.id, "circle_centre", edge=e)
        assert r.status == "refused" and "edge must be an integer" in r.message


def test_low8_axle_topologies_named():
    with pytest.raises(ValueError, match="axle topology"):
        PickSession("solid_axle")


def test_low9_alignment_lengths_extra_points_exported(tmp_path):
    """Stated alignment, typed lengths and extra points survive the export and the picks file."""
    F.write(tmp_path / "e.step", [Node("BALL", shape=F.sphere([10.0, 20.0, 30.0], 5.0)),
                                  Node("ARB", shape=F.sphere([50.0, 20.0, 30.0], 3.0))])
    asm = load_assembly(tmp_path / "e.step", mesh=False)
    s = PickSession("double_wishbone", step=asm)
    arb = snap(asm, asm.faces_of("CAR/SUSPENSION/CORNER/ARB")[0].id, "sphere_centre")
    assert s.assign_extra("ARB_DROPLINK", arb)["ok"]
    assert not s.assign_extra("LBJ", arb)["ok"]
    assert s.set_alignment(camber_deg=-1.5, toe_deg=0.1)["ok"] and s.set_lengths({"TRO-TRI": 340.0})["ok"]
    assert not s.set_lengths({"TRO-XX": 1.0})["ok"]
    d = s.to_picks()
    s2 = PickSession.from_picks(d)
    assert s2.alignment == {"camber_deg": -1.5, "toe_deg": 0.1} and s2.lengths == {"TRO-TRI": 340.0}
    assert np.array_equal(s2.extra["ARB_DROPLINK"].point, arb.point)
    # in the exported document (the corner itself is incomplete here, so the document builder is checked directly)
    s2.set_frame(preset="iso8855", origin=[0, 0, 0])
    s2.required = []                                                   # only the extra block is under test
    s2.set_wheel(230.0)
    doc, why = s2.to_document()
    blk = doc["corners"][0]
    assert blk["extra_points"]["ARB_DROPLINK"] == [float(c) for c in arb.point]
    assert blk["alignment"] == {"camber_deg": -1.5, "toe_deg": 0.1} and blk["lengths"] == {"TRO-TRI": 340.0}
