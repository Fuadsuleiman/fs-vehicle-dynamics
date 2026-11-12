"""Regression tests from the phase-3 review (docs/review_phase3.md). Each test failed before its fix."""
import numpy as np
import pytest

from suspkin.cad.link import MAP_SCHEMA, cadmap_from_dict, resolve_name


def test_alias_with_spaces_resolves():
    """Review #1: docs/cad_link.md gives `"Tie rod outer FL": F11`; the CAD name is normalised (spaces -> _) but the
    alias key was not, so the documented alias never matched."""
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"aliases": {"Tie rod outer FL": "F11",
                                                                       "LOWER_BALL_JOINT_FL": "F06"}}})
    assert resolve_name("Tie rod outer FL", m) == ("F11", "left")
    assert resolve_name("tie  rod outer fl", m) == ("F11", "left")
    assert resolve_name("Lower Ball Joint FL", m) == ("F06", "left")


def test_alias_is_tried_before_the_pattern():
    """Review #2: the docstring order is aliases, then pattern; with a pattern set, an alias name returned None."""
    m = cadmap_from_dict({"schema": MAP_SCHEMA, "naming": {"pattern": r"PT-(?P<id>[FR]\d\d)(?P<side>-R)?",
                                                           "aliases": {"LBJ centre": "F06"}}})
    assert resolve_name("LBJ centre", m) == ("F06", "left")
    assert resolve_name("PT-F06-R", m) == ("F06", "right")
    assert resolve_name("HP_F06", m) is None            # a pattern still restricts the other names


# ---------------------------------------------------------------------------------------------- hand-written STEP

def _hand_step(path, tree, unit_m=True):
    """Write an AP214 assembly as plain text (no OpenCascade on the writing side, so the round-trip gate's shared
    writer/reader path is bypassed). ``tree`` = (name, 4x4 placement in the parent (mm), children, {point name:
    local xyz mm}, {child or point name: instance name}). Points are GEOMETRIC_CURVE_SET cartesian points."""
    k = 1e-3 if unit_m else 1.0
    lines = []

    def add(txt):
        lines.append(f"#{len(lines) + 1} = {txt};")
        return len(lines)

    def f(x):
        return f"{x:.15E}"

    app = add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
    add(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})")
    u = add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(" + ("$" if unit_m else ".MILLI.") + ",.METRE.) )")
    ua = add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )")
    us = add("( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )")
    unc = add(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-09),#{u},'distance_accuracy_value','c')")
    ctx = add(f"( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) "
              f"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u},#{ua},#{us})) REPRESENTATION_CONTEXT('C','3D') )")

    def ax2(T):
        o = add(f"CARTESIAN_POINT('',({f(k * T[0, 3])},{f(k * T[1, 3])},{f(k * T[2, 3])}))")
        z = add(f"DIRECTION('',({f(T[0, 2])},{f(T[1, 2])},{f(T[2, 2])}))")
        x = add(f"DIRECTION('',({f(T[0, 0])},{f(T[1, 0])},{f(T[2, 0])}))")
        return add(f"AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})")

    ident = ax2(np.eye(4))

    def product(name):
        pc = add(f"PRODUCT_CONTEXT('',#{app},'mechanical')")
        p = add(f"PRODUCT('{name}','{name}','',(#{pc}))")
        pf = add(f"PRODUCT_DEFINITION_FORMATION('','',#{p})")
        dc = add(f"PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')")
        pd = add(f"PRODUCT_DEFINITION('design','',#{pf},#{dc})")
        return pd, add(f"PRODUCT_DEFINITION_SHAPE('','',#{pd})")

    nauo = [0]

    def build(node):
        name, _, children, points, inst = node
        pd, pds = product(name)
        subs = [(build(ch), ch[1], inst.get(ch[0], ch[0])) for ch in children]
        for pn, xyz in points.items():
            cpd, cpds = product(pn)
            cp = add(f"CARTESIAN_POINT('',({f(k * xyz[0])},{f(k * xyz[1])},{f(k * xyz[2])}))")
            gs = add(f"GEOMETRIC_CURVE_SET('',(#{cp}))")
            rep = add(f"GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION('',(#{ident},#{gs}),#{ctx})")
            add(f"SHAPE_DEFINITION_REPRESENTATION(#{cpds},#{rep})")
            subs.append(((cpd, rep), np.eye(4), inst.get(pn, pn)))
        rep = add(f"SHAPE_REPRESENTATION('',(@ITEMS@),#{ctx})")
        pls = []
        for (cpd, crep), Tc, iname in subs:
            pl = ax2(Tc)
            pls.append(pl)
            idt = add(f"ITEM_DEFINED_TRANSFORMATION('','',#{ident},#{pl})")
            rr = add(f"( REPRESENTATION_RELATIONSHIP('','',#{crep},#{rep}) "
                     f"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) SHAPE_REPRESENTATION_RELATIONSHIP() )")
            nauo[0] += 1
            na = add(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{nauo[0]}','{iname}','',#{pd},#{cpd},$)")
            ps = add(f"PRODUCT_DEFINITION_SHAPE('Placement','Placement of an item',#{na})")
            add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{ps})")
        lines[rep - 1] = lines[rep - 1].replace("@ITEMS@", ",".join(f"#{i}" for i in [ident] + pls))
        add(f"SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep})")
        return pd, rep

    build(tree)
    head = ["ISO-10303-21;", "HEADER;", "FILE_DESCRIPTION(('suspkin review fixture'),'2;1');",
            "FILE_NAME('fixture.step','2026-01-01T00:00:00',(''),(''),'review','review','');",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));", "ENDSEC;", "DATA;"]
    path.write_text("\n".join(head + lines + ["ENDSEC;", "END-ISO-10303-21;"]) + "\n", encoding="utf-8")


def _T(zyx_deg, t):
    from scipy.spatial.transform import Rotation

    M = np.eye(4)
    M[:3, :3] = Rotation.from_euler("zyx", zyx_deg, degrees=True).as_matrix()
    M[:3, 3] = t
    return M


T1, T2, T3 = _T([30, -20, 75], [1200, -300, 450]), _T([-110, 45, 10], [-35, 80, 12.5]), _T([5, 170, -60], [7, -9, 300])


def _blundell_fixture(tmp_path, tag, drop=(), inst=None):
    """The Blundell §4.10 corner as named points three assembly levels deep (rotations about all axes, metres)."""
    import yaml

    from conftest import BLUNDELL_YAML

    blk = yaml.safe_load(open(BLUNDELL_YAML, encoding="utf-8"))["corners"][0]
    pts = {k: np.asarray(v, float) for k, v in {**blk["points"], **(blk.get("extra_points") or {})}.items()}
    Gi = np.linalg.inv(T1 @ T2 @ T3)
    local = {f"HP_{k}": Gi[:3, :3] @ v + Gi[:3, 3] for k, v in pts.items() if k not in drop}
    deep = ("CORNER_POINTS", T3, [], local, inst or {})
    root = ("CAR", np.eye(4), [("LEVEL1", T1, [("LEVEL2", T2, [deep], {}, {})], {}, {}),
                               ("SIDE", _T([0, 90, 0], [0, 0, 1000]), [], {"OTHER": [1.0, 2.0, 3.0]}, {})], {}, {})
    p = tmp_path / f"{tag}.step"
    _hand_step(p, root)
    return p, pts, BLUNDELL_YAML


def test_hand_written_step_three_levels_metres_global(tmp_path):
    """Independent fixture (review #4): read_step on a STEP file written as text, nested three levels deep with
    rotations, in metres, returns the numpy-composed global coordinates; a reversed composition order would not."""
    pytest.importorskip("OCP")
    from suspkin.cad.step import read_step, step_length_unit

    p, pts, _ = _blundell_fixture(tmp_path, "g")
    assert step_length_unit(p) == ("m", 1000.0)
    got = {ns.names[-1]: ns.vertices[0] for ns in read_step(p) if len(ns.vertices) == 1}
    for k, v in pts.items():
        assert np.linalg.norm(got[f"HP_{k}"] - v) < 1e-9
    Gi = np.linalg.inv(T1 @ T2 @ T3)
    wrong = T3 @ T2 @ T1 @ np.append(Gi[:3, :3] @ pts["LBJ"] + Gi[:3, 3], 1.0)
    assert np.linalg.norm(wrong[:3] - pts["LBJ"]) > 100.0      # the fixture can tell the composition order apart
    assert np.allclose(got["OTHER"], [3.0, 2.0, 999.0], atol=1e-9)


def test_hand_written_step_imports_blundell_template(tmp_path):
    """The import through the template on the independent fixture reproduces the template's points."""
    pytest.importorskip("OCP")
    import yaml

    from suspkin.cad.link import cad_import

    p, pts, tpl = _blundell_fixture(tmp_path, "t")
    rep = cad_import(p, cadmap_from_dict({"schema": MAP_SCHEMA, "template": tpl}), tmp_path / "t.yaml")
    assert rep.ok, rep.issues
    blk = yaml.safe_load(open(tmp_path / "t.yaml", encoding="utf-8"))["corners"][0]
    got = {**blk["points"], **(blk.get("extra_points") or {})}
    assert max(float(np.linalg.norm(np.subtract(got[k], v))) for k, v in pts.items()) < 1e-9
    # missing point: rejected, nothing written
    p, _, _ = _blundell_fixture(tmp_path, "m", drop=("LBJ",))
    rep = cad_import(p, cadmap_from_dict({"schema": MAP_SCHEMA, "template": tpl}), tmp_path / "m.yaml")
    assert not rep.ok and any("LBJ" in i.message for i in rep.issues) and not (tmp_path / "m.yaml").exists()


def test_generic_instance_name_does_not_hide_the_part_name(tmp_path):
    """Review #3: an instance named by the CAD system (INST_7) shadowed its part's hardpoint name (HP_LBJ), because
    any upper-case word 'resolves'; the import then reported the points as missing."""
    pytest.importorskip("OCP")
    from suspkin.cad.link import cad_import

    names = ["HP_" + k for k in ("LBJ", "UBJ", "WC", "TRO", "UF", "UR")]
    p, pts, tpl = _blundell_fixture(tmp_path, "i", inst={n: f"INST_{i}" for i, n in enumerate(names)})
    rep = cad_import(p, cadmap_from_dict({"schema": MAP_SCHEMA, "template": tpl}), tmp_path / "i.yaml")
    assert rep.ok, rep.issues
    assert rep.points["LBJ"]["xyz"] == pytest.approx(list(pts["LBJ"]), abs=1e-9)


# ---------------------------------------------------------------------------------------------- exports

def _csv(path):
    rows = [ln for ln in open(path, encoding="utf-8").read().splitlines() if not ln.startswith("#")]
    names = rows[0].split(",")
    data = np.array([[float("nan") if v == "NA" else float(v) for v in r.split(",")] for r in rows[1:]])
    return {n: data[:, i] for i, n in enumerate(names)}


def test_damper_travel_is_from_static_when_the_grid_excludes_zero(tmp_path):
    """Review #5: with a bump range that does not contain 0, np.interp clamped the static damper length to the
    first row, so 'compression from static' was measured from +5 mm bump instead."""
    import os

    from conftest import ROOT
    from suspkin.export import export_tables

    front = os.path.join(ROOT, "data", "ulm019_front.yaml")
    full = _csv(export_tables(front, tmp_path / "a", bump=(-20, 20, 5)).files["damper"])
    part = _csv(export_tables(front, tmp_path / "b", bump=(5, 20, 5)).files["damper"])
    i = int(np.flatnonzero(full["wheel_travel_mm"] == 5.0)[0])
    assert part["wheel_travel_mm"][0] == 5.0
    assert part["damper_travel_mm"][0] == pytest.approx(full["damper_travel_mm"][i], abs=1e-6)
    assert part["damper_travel_mm"][0] > 5.0          # MR ≈ 1.07: about 5.37 mm of compression at +5 mm


# ---------------------------------------------------------------------------------------------- input robustness

@pytest.mark.parametrize("doc", [
    {"links": {"wishbone": "abc"}},
    {"rim": {"offset": float("nan")}},
    {"rim": {"barrel_radius": float("inf")}},
    {"rim": {"width": "wide"}},
    {"rim": {"profile": [[0, 1], [1]]}},
    {"rim": {"profile": [[0, 150], [10, float("nan")]]}},
    {"rod_ends": {"diameter": -3}},
    {"rod_ends": {"diameter": "x"}},
    {"required": {"rim": "abc"}},
    {"required": {"rim": float("nan")}},
    {"trim_mm": -1},
    {"chassis": [{"name": "t", "type": "mesh", "file": "missing.stl"}]},
])
def test_bad_envelope_values_are_envelope_errors(doc, tmp_path):
    """Review #6: these raised a bare ValueError / FileNotFoundError (a traceback from the CLI) or were accepted
    (a NaN rim offset gave NaN clearances reported as 'below required')."""
    from suspkin.clearance.scene import EnvelopeError, envelope_from_dict

    with pytest.raises(EnvelopeError):
        envelope_from_dict({"schema": "suspkin.envelope/1", **doc}, tmp_path)


def _cli_args(tmp_path):
    import os

    from conftest import ROOT

    front = os.path.join(ROOT, "data", "ulm019_front.yaml")
    (tmp_path / "bad.step").write_text("not a step file\n", encoding="utf-8")
    (tmp_path / "map.yaml").write_text("schema: suspkin.cadmap/1\nworkbook: missing.xlsx\n", encoding="utf-8")
    out = str(tmp_path / "o")
    return [
        ["clearance", front, "--bump", "5", "-5"],
        ["clearance", front, "--bump", "0", "0", "--step", "0"],
        ["clearance", str(tmp_path / "missing.yaml")],
        ["export-tables", front, "--out", out, "--bump", "10", "-10"],
        ["export-tables", front, "--out", out, "--bump", "-5", "5", "--deg", "-1"],
        ["export-tables", front, "--out", out, "--bump", "-2", "2", "--deg", "40"],
        ["export-tables", str(tmp_path / "missing.yaml"), "--out", out],
        ["cad-export", str(tmp_path / "missing.yaml"), "--out", str(tmp_path / "x.step")],
        ["cad-import", str(tmp_path / "bad.step"), "--out", str(tmp_path / "x.yaml"), "--previous", front],
        ["cad-import", str(tmp_path / "missing.step"), "--out", str(tmp_path / "x.yaml"), "--previous", front],
        ["cad-import", str(tmp_path / "bad.step"), "--map", str(tmp_path / "map.yaml"), "--out",
         str(tmp_path / "x.yaml")],
    ]


@pytest.mark.parametrize("i", range(11))
def test_cli_bad_input_is_an_input_error_not_a_traceback(i, tmp_path, capsys):
    """Review #7: each of these raised ValueError / FileNotFoundError out of main() (a traceback). The CLI must
    print an input error and return 1. (--deg 40 on 5 rows used to write a meaningless fit and return 0.)"""
    from suspkin.__main__ import main

    args = _cli_args(tmp_path)[i]
    if args[0].startswith("cad"):
        pytest.importorskip("OCP")
    assert main(args) == 1
    assert "error" in capsys.readouterr().out


# ---------------------------------------------------------------------------------------------- distances

def _C(a, b, r):
    from suspkin.clearance.geometry import Capsule

    return Capsule(np.array(a, float), np.array(b, float), r)


@pytest.mark.parametrize("a,b,expected", [
    (([0, 0, 0], [10, 0, 0], 1), ([2, 0, 3], [5, 0, 3], 0.5), 1.5),                 # parallel, overlapping span
    (([0, 0, 0], [10, 0, 0], 1), ([12, 0, 3], [15, 0, 3], 0.5), np.hypot(2, 3) - 1.5),   # parallel, disjoint
    (([0, 0, 0], [10, 0, 0], 1), ([5, 0, 0], [15, 0, 0], 1), -2.0),                 # collinear overlapping
    (([0, 0, 0], [10, 0, 0], 1), ([14, 0, 0], [20, 0, 0], 1), 2.0),                 # collinear with a gap
    (([0, 0, 0], [10, 0, 0], 1), ([10, 0, 2], [0, 0, 2], 1), 0.0),                  # anti-parallel, touching
    (([0, 0, 0], [0, 0, 0], 1), ([3, 4, 0], [3, 4, 0], 1), 3.0),                    # both zero length
    (([5, 2, 0], [5, 2, 0], 1), ([0, 0, 0], [10, 0, 0], 0.5), 0.5),                 # first zero length
    (([0, 0, 0], [10, 0, 0], 1), ([5, 2, -5], [5, 2, 5], 1), 0.0),                  # crossing, touching
    (([0, 0, 0], [10, 0, 0], 1), ([5, 0, -5], [5, 0, 5], 1), -2.0),                 # cores cross: -(r1 + r2)
])
def test_capsule_capsule_degenerate_cases(a, b, expected):
    """Independent closed forms for the degenerate cases (review #8); either argument order; touching = 0."""
    from suspkin.clearance.geometry import distance

    for p, q in ((a, b), (b, a)):
        d = distance(_C(*p), _C(*q))
        assert d.value == pytest.approx(expected, abs=1e-12)
        if d.value > 0:
            assert np.linalg.norm(d.point_b - d.point_a) == pytest.approx(d.value, abs=1e-12)


def _rim_ref(P, prof):
    """Dense independent signed distance of points to a rim about +y through the origin (meridian polygon)."""
    t, rho = P[:, 1], np.hypot(P[:, 0], P[:, 2])
    poly = np.vstack([prof, [prof[-1, 0], 1e4], [prof[0, 0], 1e4]])
    Q = np.column_stack([t, rho])
    best = np.full(len(Q), np.inf)
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        e = b - a
        s = np.clip(((Q - a) @ e) / (e @ e), 0, 1)
        best = np.minimum(best, np.linalg.norm(Q - (a + s[:, None] * e), axis=1))
    inside = (t >= prof[0, 0]) & (t <= prof[-1, 0]) & (rho >= np.interp(t, prof[:, 0], prof[:, 1]))
    return np.where(inside, -best, best)


def test_capsule_rim_against_a_dense_independent_reference():
    """Review #8: the build's rim tests accept up to 1.5 mm of sampling error; against an exact meridian reference
    sampled at 20 001 points per segment the checker agrees to 0.01 mm and is never above it (it does not miss a
    closer point), including segments through the rim axis, through the inboard lip and fully inside the wall."""
    from suspkin.clearance.geometry import Revolved, distance
    from suspkin.clearance.scene import rim_profile, DEFAULT_RIM

    prof = rim_profile(DEFAULT_RIM)
    rev = Revolved(np.zeros(3), np.array([0.0, 1.0, 0.0]), prof)
    rng = np.random.default_rng(3)
    segs = [([-50, 0, 0], [50, 0, 0]), ([0, -120, -300], [0, -120, 300]), ([0, 0, 155], [0, 0, 155]),
            ([0, -95, 0], [0, -95, 200]), ([0, -100.9, 0], [0, -100.9, 161.0])]
    segs += [(a, a + rng.normal(size=3) * 150) for a in rng.normal(size=(150, 3)) * 120]
    for a, b in segs:
        a, b = np.asarray(a, float), np.asarray(b, float)
        v = distance(_C(a, b, 4.0), rev).value
        s = np.linspace(0, 1, 20001)[:, None]
        ref = float(_rim_ref(a + s * (b - a), prof).min()) - 4.0
        assert v <= ref + 1e-9 and ref - v < 0.01      # reference sampling spacing <= 0.03 mm, kinks at a switch
