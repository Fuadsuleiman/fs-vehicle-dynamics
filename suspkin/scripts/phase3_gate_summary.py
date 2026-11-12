"""Phase-3 exit-gate values (every number in docs/build_notes_phase3.md §4 comes from here or from the tests).

    python scripts/phase3_gate_summary.py         (about 1 minute; the CAD part needs cadquery-ocp)

(a) clearance "finds a seeded clash": pushrod through the upper wishbone (s06 illustrative corner, PI moved 56 mm
forward) against the analytic line distance; tie rod in a long cylinder against R − max ρ − r; tie rod moved into
the rim (F11 60 mm down) against a dense independent evaluation; the clean ULM019 front.
(b) CAD round trip YAML → STEP → YAML (ULM019 front + rear through the workbook, nested placements) and the solver
outputs on the round-tripped files.
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.clearance import clearance_sweep, envelope_from_dict, upright_frame  # noqa: E402
from suspkin.clearance.geometry import polygon_sdf_many  # noqa: E402
from suspkin.clearance.scene import build_scene  # noqa: E402
from suspkin.model import build_corner, load_hardpoints, load_hardpoints_dict  # noqa: E402
from suspkin.sensitivity.hardpoints import with_coordinates  # noqa: E402
from suspkin.solver.continuation import ContinuationOptions  # noqa: E402
from suspkin.sweeps import _follow, sweep  # noqa: E402

S = "suspkin.envelope/1"
FRONT, REAR = ROOT / "data" / "ulm019_front.yaml", ROOT / "data" / "ulm019_rear.yaml"


def states(model, bumps, racks):  # noqa: ANN001, ANN201
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    out = {}
    for z in bumps:
        col = _follow(model, line[z][0], "rack_travel", racks, {"wheel_centre_z": z}, o)
        out.update({(z, r): col[r][0] for r in racks})
    return out


def gate_clearance() -> None:
    d = yaml.safe_load((ROOT / "data" / "reference" / "illustrative_pushrod_corner.yaml").read_text(encoding="utf-8"))
    d["corners"][0]["points"]["PI"][0] += 56.0
    m = build_corner(load_hardpoints_dict(d).corners["FL"])
    env = envelope_from_dict({"schema": S, "rim": None, "rod_ends": None, "pairs": [["upper_front", "pushrod"]]})
    res = clearance_sweep(m, env, bump=(-30, 30, 10), steer=(-20, 20, 10))
    ana = {}
    for k, q in states(m, res.bumps, res.racks).items():
        X = m.system.state(q)
        PO, PI, UF, UBJ = (X.pt(p) for p in ("PO", "PI", "UF", "UBJ"))
        n = np.cross(PI - PO, UBJ - UF)
        ana[k] = abs(float((PO - UF) @ (n / np.linalg.norm(n)))) - 17.5
    T = res.table["upper_front~pushrod"]
    err = max(abs(T[res.racks.index(r), res.bumps.index(z)] - v) for (z, r), v in ana.items())
    r0 = res.results[0]
    print(f"(a1) pushrod through upper wishbone: checker min {r0.min_mm:.4f} mm at bump {r0.bump_mm:+g}, rack "
          f"{r0.rack_mm:+g}; analytic min {min(ana.values()):.4f} mm at {min(ana, key=ana.get)}; max |error| over the "
          f"grid {err:.2e} mm; clear at ride height: {bool(np.all(T[:, res.bumps.index(0.0)] > 0))}")
    hp = load_hardpoints(FRONT).corners["FL"]
    m = build_corner(hp)
    bumps, racks = [-30.0, -15, 0, 15, 30], [-25.0, -15, -5, 0, 5, 15, 25]
    rho = {}
    for k, q in states(m, bumps, racks).items():
        X = m.system.state(q)
        C, R = upright_frame(X, m.spin_sign)
        rho[k] = max(np.linalg.norm((X.pt(p) - C) - ((X.pt(p) - C) @ R[1]) * R[1]) for p in ("TRI", "TRO"))
    Rc = max(rho.values()) + 5.0
    env = envelope_from_dict({"schema": S, "rod_ends": None, "rim": {"profile": [[-2000, Rc], [2000, Rc]]},
                              "pairs": [["tie_rod", "rim"]]})
    res = clearance_sweep(m, env, bump=(-30, 30, 15), steer=(-25, 25, 5))
    T = res.table["tie_rod~rim"]
    err = max(abs(T[res.racks.index(r), res.bumps.index(z)] - (Rc - v - 8.0)) for (z, r), v in rho.items())
    r0 = res.results[0]
    print(f"(a2) tie rod in a cylinder (analytic R - max rho - r): checker min {r0.min_mm:.4f} mm at bump "
          f"{r0.bump_mm:+g}, rack {r0.rack_mm:+g}; analytic worst pose {max(rho, key=rho.get)}; max |error| {err:.2e} mm")
    ms = build_corner(with_coordinates(hp, {("TRO", 2): -60.0}))
    env = envelope_from_dict({"schema": S, "rod_ends": None, "rim": {"preset": "fs_13in"}, "pairs": [["tie_rod", "rim"]]})
    res = clearance_sweep(ms, env, bump=(-30, 30, 15), steer=(-25, 25, 5))
    dense = {}
    for k, q in states(ms, res.bumps, res.racks).items():
        it = {i.name: i for i in build_scene(ms, q, env)}
        cap, rev = it["tie_rod"].primitive, it["rim"].primitive
        s = np.linspace(0, 1, 20001)[:, None]
        V = cap.a + s * (cap.b - cap.a) - rev.origin
        t = V @ rev.axis
        rr = np.linalg.norm(V - t[:, None] * rev.axis, axis=1)
        dense[k] = float(polygon_sdf_many(rev.polygon(), np.column_stack([t, rr]))[0].min()) - cap.radius
    err = max(abs(res.table["tie_rod~rim"][res.racks.index(r), res.bumps.index(z)] - v) for (z, r), v in dense.items())
    r0 = res.results[0]
    print(f"(a3) tie rod moved into the rim (F11 -60 mm z): checker min {r0.min_mm:.4f} mm at bump {r0.bump_mm:+g}, "
          f"rack {r0.rack_mm:+g}; dense min {min(dense.values()):.4f} at {min(dense, key=dense.get)}; max |error| "
          f"{err:.2e} mm")
    res = clearance_sweep(m, envelope_from_dict({"schema": S, "rim": {"preset": "fs_13in"}}), bump=(-30, 30, 10),
                          steer=(-15, 15, 5))      # assumed generic 13 in rim (the team file has no wheel spec)
    print(f"(a4) clean ULM019 front, default envelope, bump +-30, rack +-15: {len(res.clashes)} clashes, smallest "
          f"clearance {min(r.min_mm for r in res.results):.2f} mm")


def gate_cad() -> None:
    try:
        from suspkin.cad.link import MAP_SCHEMA, cad_import, cadmap_from_dict, export_points
        from suspkin.cad.step import Node, placement, write_step
    except ImportError:
        print("(b) skipped: OpenCascade (cadquery-ocp) not installed")
        return
    from scipy.spatial.transform import Rotation

    xlsx = ROOT.parent / "Team" / "Hardpoints" / "FS_Car_Suspension_Input.xlsx"
    T1 = placement(Rotation.from_euler("xyz", [12, -35, 70], degrees=True).as_matrix(), [250, -1200, 430])
    T2 = placement(Rotation.from_euler("xyz", [-90, 15, 5], degrees=True).as_matrix(), [-33, 18.5, 7.25])
    Ti = np.linalg.inv(T1 @ T2)
    rows = export_points(FRONT) + export_points(REAR)
    local = {"HP_" + r["name"]: Ti[:3, :3] @ np.asarray(r["xyz"]) + Ti[:3, 3] for r in rows}
    with tempfile.TemporaryDirectory() as tmp:
        step = Path(tmp) / "car.step"
        write_step(step, Node("CAR", children=[Node("SUSP", T1, children=[Node("CORNER", T2, points=local)])]))
        rep = cad_import(step, cadmap_from_dict({"schema": MAP_SCHEMA, "workbook": str(xlsx)}), Path(tmp) / "u.yaml")
        print(f"(b) CAD import status: {'OK' if rep.ok else rep.issues}; wheelbase {rep.checks.get('wheelbase_mm')} mm")
        for ax, ref in (("front", FRONT), ("rear", REAR)):
            a = next(c for c in load_hardpoints(ref).corners.values() if not c.mirrored)
            b = next(c for c in load_hardpoints(rep.written[ax]).corners.values() if not c.mirrored)
            pa, pb = {**a.points, **a.extra_points}, {**b.points, **b.extra_points}
            err = max(float(np.linalg.norm(pa[k] - pb[k])) for k in pa)
            st = (-20, 20, 10) if ax == "front" else None
            t0, t1 = sweep(str(ref), bump=(-30, 30, 5), steer=st), sweep(rep.written[ax], bump=(-30, 30, 5), steer=st)
            rel = max(float(np.nanmax(np.abs(t0[c] - t1[c]) / np.maximum(1.0, np.abs(t0[c])))) for c in t0.columns
                      if np.any(np.isfinite(t0[c])))
            print(f"(b) {ax}: {len(pa)} points, max point error {err:.2e} mm (gate 0.01 mm); {len(t0)} sweep rows x "
                  f"{len(t0.columns)} outputs, max |difference| / max(1, |value|) = {rel:.2e}; statuses equal: "
                  f"{t0.status == t1.status}")


if __name__ == "__main__":
    gate_clearance()
    gate_cad()
