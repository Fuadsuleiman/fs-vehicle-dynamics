"""Measured accuracy of the CAD pick engine (every number in docs/cad_pick.md "Accuracy" comes from here or the tests).

    python scripts/cad_pick_accuracy.py        (about 30 s; needs cadquery-ocp)

Per snap mode: the largest coordinate error (mm) against the known global value, on the synthetic assemblies of
tests/unit/test_cad_pick.py: two nested sub-assemblies with exact-decimal rotations in a mm file and a m file, and
general rotations (12-digit direction cosines in the file). Then the full double-wishbone and MacPherson corners
picked through the API: the largest hardpoint error against the source file and the largest relative difference
of any solver output of a bump x steer sweep. Fits on B-spline and tessellated faces: the error and the residual.
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tests"), str(ROOT / "tests" / "unit")]

import cad_pick_fixtures as F  # noqa: E402
from suspkin.cad.pick import axis_axis, axis_plane, load_assembly, midpoint, snap  # noqa: E402
from suspkin.cad.step import Node  # noqa: E402

D = np.array([0.6, 0.0, 0.8])


def _f(asm, name, surf=None):
    return asm.faces_of("CAR/SUSPENSION/CORNER/" + name, surface=surf)


def _near(fs, p):
    return min(fs, key=lambda f: np.linalg.norm(np.asarray(f.signature["centroid"]) - p))


def mode_errors(path: Path, unit: str, Ts=None, Tss=None) -> dict[str, float]:
    nodes = [Node("BALL", shape=F.sphere([10.0, 20.0, 30.0], 11.0)),
             Node("BAND", shape=F.sphere_band([40.0, -20.0, 5.0], 8.0)),
             Node("BUSH", shape=F.bush([100.0, 50.0, -25.0], D, 9.0, 24.0)),
             Node("TOR", shape=F.torus([-60.0, 10.0, 20.0], [0, 0.8, 0.6], 30.0, 5.0)),
             Node("CONE", shape=F.cone([5.0, 5.0, 5.0], [0, 1, 0], 10.0, 4.0, 12.0)),
             Node("PIN", shape=F.cylinder([150.0, -40.0, 10.0], [0, 0, 1], 5.0, 20.0)),
             Node("BLOCK", shape=F.box([200.0, 0.0, 0.0], 10.0, 20.0, 30.0)),
             Node("NBALL", shape=F.nurbs(F.sphere([1.0, 2.0, 3.0], 7.0)))]
    F.write(path, nodes, unit, Ts, Tss)
    T = (F.T_SUB if Ts is None else Ts) @ (F.T_SUBSUB if Tss is None else Tss)
    g = lambda x: F.to_global(T, x)  # noqa: E731
    a = load_assembly(path, mesh=False)
    e: dict[str, float] = {}
    err = lambda r, x: float(np.max(np.abs(r.point - g(x))))  # noqa: E731
    e["sphere_centre"] = max(err(snap(a, _f(a, n, "sphere")[0].ref, "sphere_centre"), x)
                             for n, x in (("BALL", [10, 20, 30]), ("BAND", [40, -20, 5])))
    cyl = _f(a, "BUSH", "cylinder")[0]
    c = np.array([100.0, 50.0, -25.0])
    e["cylinder_axis_mid"] = err(snap(a, cyl.ref, "cylinder_axis_mid"), c)
    e["cylinder_axis_at (end)"] = max(err(snap(a, cyl.ref, "cylinder_axis_at", end="start"), c - 12 * D),
                                      err(snap(a, cyl.ref, "cylinder_axis_at", end="end"), c + 12 * D))
    e["cylinder_axis_at (hit)"] = err(snap(a, cyl.ref, "cylinder_axis_at", g(c + 5 * D + [0, 9.0, 0])), c + 5 * D)
    e["torus_centre"] = err(snap(a, _f(a, "TOR", "torus")[0].ref, "torus_centre"), [-60, 10, 20])
    cf = _f(a, "CONE", "cone")[0]
    e["cone_apex"] = err(snap(a, cf.ref, "cone_apex"), [5.0, 25.0, 5.0])
    e["cone_axis_at"] = err(snap(a, cf.ref, "cone_axis_at", g([12.0, 11.0, 5.0])), [5.0, 11.0, 5.0])
    top = _near(_f(a, "PIN", "plane"), g([150.0, -40.0, 30.0]))
    e["circle_centre"] = err(snap(a, top.ref, "circle_centre", np.asarray(top.signature["centroid"])), [150, -40, 30])
    blk = _near(_f(a, "BLOCK", "plane"), g([210.0, 20.0, 30.0]))
    e["vertex"] = err(snap(a, blk.ref, "vertex", g([209.8, 19.8, 30.0])), [210.0, 20.0, 30.0])
    tp = _near(_f(a, "BLOCK", "plane"), g([205.0, 10.0, 30.0]))
    e["plane_point"] = err(snap(a, tp.ref, "plane_point", g([203.0, 4.0, 30.04])), [203.0, 4.0, 30.0])
    pin = snap(a, _f(a, "PIN", "cylinder")[0].ref, "cylinder_axis_mid")
    e["axis_plane"] = err(axis_plane(pin, snap(a, tp.ref, "plane_point", g([203.0, 4.0, 30.0]))), [150.0, -40.0, 30.0])
    bush = snap(a, cyl.ref, "cylinder_axis_mid")
    n = np.cross(D, [0, 0, 1.0])
    w = np.array([150.0, -40.0, 10.0]) - c
    t1, t2 = np.cross(w, [0, 0, 1.0]) @ n / (n @ n), np.cross(w, D) @ n / (n @ n)
    p = np.array([150.0, -40.0, 10.0])
    e["axis_axis"] = err(axis_axis(bush, pin), (c + t1 * D + p + t2 * np.array([0, 0, 1.0])) / 2)
    e["midpoint"] = err(midpoint(snap(a, _f(a, "BALL", "sphere")[0].ref, "sphere_centre"),
                                 snap(a, _f(a, "BAND", "sphere")[0].ref, "sphere_centre")), [25.0, 0.0, 17.5])
    fit = snap(a, _f(a, "NBALL")[0].ref, "sphere_fit")
    e["sphere_fit on B-spline (error)"] = err(fit, [1.0, 2.0, 3.0])
    e["sphere_fit on B-spline (RMS residual)"] = float(fit.residual_rms_mm)
    return e


def main() -> None:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        A, B = F.placement_arbitrary()
        cols = {"mm": mode_errors(tmp / "mm.step", "mm"), "m": mode_errors(tmp / "m.step", "m"),
                "general rotations": mode_errors(tmp / "g.step", "mm", A, B)}
        print("| mode | mm file | m file | general rotations |")
        print("|---|---|---|---|")
        for k in cols["mm"]:
            print(f"| {k} | " + " | ".join(f"{cols[c][k]:.1e}" for c in cols) + " |")
        import test_cad_pick as T
        from suspkin.cad.pick import PickSession
        from suspkin.model.frames import rotation_from_axes

        for label, src, axes, o, unit, preset in (
                ("double wishbone (s06 pushrod corner)", T.DW_YAML, ("+Z", "+Y"), [12.5, -217.5, 350.25], "mm", "creo"),
                ("MacPherson (Blundell & Harty 2.3.2)", T.MP_YAML, ("-X", "+Z"), [-1250.5, 40.25, -95.75], "m",
                 "catia")):
            doc, c = T._source(src)
            R = rotation_from_axes(*axes)
            o = np.asarray(o, float)
            P = F.cad_points(c["points"], R, o)
            plan = T._build_corner(tmp / "c.step", P, o, R, unit=unit)
            asm = load_assembly(tmp / "c.step", mesh=False)
            s = PickSession(c["topology"], step=asm, vehicle=doc.get("vehicle"),
                            symmetric_partner=c.get("symmetric_partner"))
            s.set_wheel(c["wheel"]["loaded_radius"])
            T._pick_all(asm, s, plan, P)
            cl = T._plane_pick(asm, "CENTRE_PLATE", o + 300.0 * R.T @ [1.0, 0, 0])
            g = T._plane_pick(asm, "GROUND_PLATE", o)
            s.set_frame(preset=preset, ground=g, centreline=cl, axle_line="WC")
            e = s.export(tmp / "c.yaml")
            err, worst = T._compare_with_source(src, e["path"], steer=(-20, 20, 10))
            print(f"{label}: {len(s.assignments)} points picked, max point error {err:.1e} mm, max relative output "
                  f"difference {worst:.1e}")


if __name__ == "__main__":
    main()
