"""``python -m suspkin cad-pick``: a thin command line over the pick engine, for testing without the GUI.

    python -m suspkin cad-pick list-faces car.step [--surface cylinder] [--instance TEXT] [--json faces.json]
                                                   [--mesh mesh.npz] [--deflection 0.1]
    python -m suspkin cad-pick snap car.step --face ID --mode MODE [--hit X Y Z] [--end start|end] [--edge K]
                                             [--picks picks.yaml --key KEY [--topology NAME]]
    python -m suspkin cad-pick apply picks.yaml --out car.yaml [--preset creo | --forward +Z --up +Y]
                                 [--origin X Y Z | --ground X Y Z --centreline X Y Z --axle-line X Y Z|KEY]
                                 [--loaded-radius R] [--partner rear.yaml]
    python -m suspkin cad-pick relocate picks.yaml new.step [--out new_picks.yaml] [--report r.md]

Exit codes: 0 success; 1 refused or rejected (the reason is printed); 2 ``relocate`` ran but a pick was not found,
ambiguous or refused.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


def add_parser(sub: Any) -> None:
    """Register ``cad-pick`` on the main parser's subparsers."""
    cp = sub.add_parser("cad-pick", help="pick hardpoints on exact STEP geometry (headless engine of the GUI; needs "
                                         "suspkin[cad])")
    ps = cp.add_subparsers(dest="pick_cmd", required=True)
    lf = ps.add_parser("list-faces", help="list the faces (id, instance, surface, parameters) and coordinate systems")
    lf.add_argument("step")
    lf.add_argument("--surface", help="only faces of this surface type (sphere, cylinder, plane, ...)")
    lf.add_argument("--instance", help="only instances whose path contains this text")
    lf.add_argument("--json", help="write the face table (and coordinate systems) as JSON")
    lf.add_argument("--mesh", help="write the viewing mesh as .npz (vertices, triangles, face_id, ...)")
    lf.add_argument("--deflection", type=float, default=0.1, help="mesh linear deflection, mm (viewing only)")
    sn = ps.add_parser("snap", help="snap one pick on a face to exact geometry")
    sn.add_argument("step")
    g = sn.add_mutually_exclusive_group(required=True)
    g.add_argument("--face", type=int, help="global face id (from list-faces)")
    g.add_argument("--csys", help="name of a coordinate system (its origin is the pick)")
    sn.add_argument("--mode", help="snap mode (python -m suspkin cad-pick snap --help lists them)")
    sn.add_argument("--hit", type=float, nargs=3, metavar=("X", "Y", "Z"), help="clicked point, mm, STEP frame")
    sn.add_argument("--end", choices=["start", "end"])
    sn.add_argument("--edge", type=int)
    sn.add_argument("--picks", help="picks file to add the result to (created when missing, with --topology)")
    sn.add_argument("--key", help="hardpoint key to assign in --picks")
    sn.add_argument("--topology", help="corner topology of a new picks file")
    ap = ps.add_parser("apply", help="export a picks file to the hardpoint YAML (validated)")
    ap.add_argument("picks")
    ap.add_argument("--out", required=True)
    ap.add_argument("--preset")
    ap.add_argument("--forward")
    ap.add_argument("--up")
    for k in ("origin", "ground", "centreline"):
        ap.add_argument(f"--{k}", type=float, nargs=3, metavar=("X", "Y", "Z"))
    ap.add_argument("--axle-line", nargs="+", help="X Y Z, or the key of a picked point (WC)")
    ap.add_argument("--loaded-radius", type=float)
    ap.add_argument("--partner", help="the other axle's hardpoint YAML, for the wheelbase check")
    ap.add_argument("--force", action="store_true", help="export although the STEP file changed or is missing")
    rl = ps.add_parser("relocate", help="find the picks of a picks file in a revised STEP file")
    rl.add_argument("picks")
    rl.add_argument("step")
    rl.add_argument("--out", help="write the relocated picks (found points only)")
    rl.add_argument("--report", help="write the relocation table as markdown")


def _fmt(v: Any) -> str:
    return "[" + ", ".join(f"{float(c):.6f}" for c in v) + "]"


def run(a: argparse.Namespace) -> int:
    """Handler of ``cad-pick``."""
    try:
        from suspkin.cad.step import have_ocp
    except ImportError:  # pragma: no cover
        have_ocp = lambda: False  # noqa: E731
    if not have_ocp():
        print("error: the CAD pick engine needs OpenCascade: pip install suspkin[cad] (cadquery-ocp)")
        return 1
    return {"list-faces": _list, "snap": _snap, "apply": _apply, "relocate": _relocate}[a.pick_cmd](a)


def _list(a: argparse.Namespace) -> int:
    from suspkin.cad.pick import load_assembly

    asm = load_assembly(a.step, deflection=a.deflection, mesh=bool(a.mesh))
    print(f"{Path(a.step).name}: {len(asm.instances)} instance(s), {len(asm.faces)} face(s); length unit "
          f"{asm.units['step_length_unit']} (coordinates in mm)")
    for w in asm.warnings:
        print(f"warning: {w}")
    rows = [r for r in asm.summary_rows() if (a.surface is None or r["surface"] == a.surface)
            and (a.instance is None or a.instance in r["instance"])]
    print("id | part | occ | face | surface | parameters | centroid (mm)")
    for r in rows:
        par = ", ".join(f"{k}={v:.6g}" if isinstance(v, float) else f"{k}={v}" for k, v in r["params"].items())
        print(f"{r['id']} | {r['display']} | {r['occurrence']} | {r['face']} | {r['surface']} | {par} | "
              f"{_fmt(r['centroid'])}")
    print(f"coordinate systems: {asm.csys_note}")
    for c in asm.csys:
        print(f"  {c.name} | {c.instance} | {_fmt(c.origin)}")
    if a.json:
        Path(a.json).write_text(json.dumps({"faces": rows, "csys": [
            {"name": c.name, "instance": c.instance, "occurrence": c.occurrence, "origin": c.origin.tolist(),
             "axes": c.axes.tolist()} for c in asm.csys], "units": asm.units}, indent=1, default=float), encoding="utf-8")
        print(f"faces -> {a.json}")
    if a.mesh:
        import numpy as np

        np.savez(a.mesh, **asm.mesh.to_arrays())
        print(f"mesh -> {a.mesh} ({len(asm.mesh.triangles)} triangles)")
    return 0


def _snap(a: argparse.Namespace) -> int:
    from suspkin.cad.pick import MODES, PickSession, csys_point, load_assembly, load_picks, save_picks, snap

    asm = load_assembly(a.step, mesh=False)
    if a.csys:
        r = csys_point(asm, a.csys)
    else:
        if not a.mode:
            print("error: --mode is needed (modes: " + ", ".join(m for m in MODES if m != "csys_origin") + ")")
            return 1
        r = snap(asm, a.face, a.mode, a.hit, end=a.end, edge=a.edge)
    print(f"{r.status}: {r.message}")
    if r.ok:
        print(f"point (mm, STEP frame): {_fmt(r.point)}")
        if r.axis is not None:
            print(f"axis direction: {_fmt(r.axis[1])}")
        if r.radius is not None:
            print(f"radius: {r.radius:.6f} mm")
        if r.status == "fit":
            print(f"FIT, not exact: RMS residual {r.residual_rms_mm:.3g} mm, max {r.residual_max_mm:.3g} mm")
    elif r.suggestion:
        print(f"suggestion: --mode {r.suggestion}")
    if a.picks:
        if not a.key:
            print("error: --picks needs --key")
            return 1
        p = Path(a.picks)
        if p.exists():
            s = load_picks(p)
            if s.step_sha256 and s.step_sha256 != asm.sha256:
                print(f"error: {p} belongs to another STEP file (sha256 {s.step_sha256[:12]}); relocate it first")
                return 1
        elif a.topology:
            s = PickSession(a.topology, step=asm)
        else:
            print("error: a new picks file needs --topology")
            return 1
        if s.step_sha256 is None:
            s.set_step(asm)
        res = s.assign(a.key, r)
        print(res["message"])
        if not res["ok"]:
            return 1
        save_picks(s, p)
        print(f"picks -> {p} (missing: {', '.join(s.status()['missing']) or 'none'})")
    return 0 if r.ok else 1


def _apply(a: argparse.Namespace) -> int:
    from suspkin.cad.pick import load_picks

    s = load_picks(a.picks)
    import hashlib

    sf = Path(s.step_file) if s.step_file else None
    if sf is None or not sf.exists():
        msg = f"the STEP file of the picks ({s.step_file}) is not available to verify"
    elif hashlib.sha256(sf.read_bytes()).hexdigest() != s.step_sha256:
        msg = f"{sf} changed since the picks were made: run cad-pick relocate first"
    else:
        msg = None
    if msg:
        if not a.force:
            print(f"error: {msg} (--force exports the stored points anyway)")
            return 1
        print(f"warning: {msg}; exported because of --force")
    if a.preset or a.forward or a.up:
        ax = a.axle_line
        if ax is not None and len(ax) == 1:
            ax = ax[0]
        elif ax is not None:
            ax = [float(v) for v in ax]
        res = s.set_frame(preset=a.preset, forward=a.forward, up=a.up, origin=a.origin, ground=a.ground,
                          centreline=a.centreline, axle_line=ax)
        if not res["ok"]:
            print(f"error: {res['message']}")
            return 1
    if a.loaded_radius is not None:
        s.set_wheel(a.loaded_radius)
    st = s.status()
    print(f"frame: {st['frame']}; wheel: {st['wheel']}; missing: {', '.join(st['missing']) or 'none'}")
    for k in st["fits"]:
        print(f"warning: {k} is a FIT, not exact")
    e = s.export(a.out, partner=a.partner)
    for w in e["warnings"]:
        print(f"warning: {w}")
    if not e["ok"]:
        for m in e["errors"]:
            print(f"error: {m}")
        print("nothing written")
        return 1
    v = e["validation"]
    for k, why in v["not_run"].items():
        print(f"not run: {k}: {why}")
    print(f"hardpoints -> {e['path']}")
    return 0


def _relocate(a: argparse.Namespace) -> int:
    from suspkin.cad.pick import relocate, save_picks
    from suspkin.cad.pick.relocate import relocation_markdown

    rep = relocate(a.picks, a.step)
    if "error" in rep:
        print(f"error: {rep['error']}")
        return 1
    for k, r in list(rep["points"].items()) + [(f"frame.{k}", v) for k, v in rep["frame"].items()]:
        print(f"{k}: {r['message'] if r['status'] in ('unchanged', 'moved') else r['status'] + ': ' + r['message']}")
    print(", ".join(f"{v} {k}" for k, v in sorted(rep["summary"].items())))
    if a.report:
        Path(a.report).write_text(relocation_markdown(rep), encoding="utf-8")
        print(f"report -> {a.report}")
    if a.out:
        save_picks(rep["session"], a.out)
        print(f"relocated picks -> {a.out}")
    bad = sum(v for k, v in rep["summary"].items() if k not in ("unchanged", "moved"))
    return 2 if bad else 0
