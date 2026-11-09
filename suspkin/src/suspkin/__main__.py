"""Command line: ``python -m suspkin <command>``.

    python -m suspkin sweep suspkin/data/ulm019_front.yaml --bump -30 30 --step 1 --out results.csv
    python -m suspkin sweep suspkin/data/ulm019_front.yaml --bump -20 20 --step 5 --steer -20 20 --steer-step 5
    python -m suspkin import-xlsx Team/Hardpoints/FS_Car_Suspension_Input.xlsx --out-dir suspkin/data
    python -m suspkin design problem.yaml --out result.yaml [--report result.md] [--plot [PNG]]
    python -m suspkin tolerance suspkin/data/ulm019_front.yaml --tol tol.yaml [--mc N] [--out report.md]
    python -m suspkin clearance corner.yaml --env envelope.yaml [--out map.csv] [--report r.md] [--plot [PNG]]
    python -m suspkin cad-import file.step --map names.yaml --out corner.yaml [--previous old.yaml]
    python -m suspkin cad-export corner.yaml --out points.step [--csv points.csv]
    python -m suspkin export-tables corner.yaml --out dir/
    python -m suspkin loads corner.yaml --cases cases.yaml --out loads.csv [--envelope-rows] [--json run.json]

Exit codes: 0 success; 1 the input was rejected (hardpoint, import, problem or tolerance file; the problems are
printed); 2 the sweep ran but at least one point did not solve (the CSV marks those rows with their status), or
the design run did not converge to a feasible design meeting every target (the status is printed and the best
design found is still written), or a tolerance travel point did not solve, or the clearance check found a clash,
a pair below its required clearance or an unsolved grid point, or a load case did not solve at some pose.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from suspkin.model.hardpoints import HardpointError


def _parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m suspkin", description="suspkin suspension kinematics")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sw = sub.add_parser("sweep", help="sweep a corner in bump (and rack travel) and write a CSV")
    sw.add_argument("file", help="hardpoint YAML file")
    sw.add_argument("--corner", help="corner id (default: first left corner)")
    sw.add_argument("--bump", nargs=2, type=float, default=(-30.0, 30.0), metavar=("MIN", "MAX"),
                    help="wheel-centre travel range, mm (default -30 30)")
    sw.add_argument("--step", type=float, default=1.0, help="bump step, mm (default 1)")
    sw.add_argument("--steer", nargs=2, type=float, metavar=("MIN", "MAX"), help="rack travel range, mm")
    sw.add_argument("--steer-step", type=float, default=5.0, help="rack step, mm (default 5)")
    sw.add_argument("--out", default="results.csv", help="output CSV (default results.csv)")
    sw.add_argument("--plot", nargs="?", const="", metavar="PNG",
                    help="also plot camber, toe, MR and RC height against bump (matplotlib); default name "
                         "<out>.png")
    sw.add_argument("--brake-front-fraction", type=float, help="front share of braking force, for anti-dive")
    sw.add_argument("--drive-front-fraction", type=float, help="front share of tractive force, for anti-lift")
    im = sub.add_parser("import-xlsx", help="convert the team's suspension input workbook to YAML")
    im.add_argument("path", help="FS_Car_Suspension_Input.xlsx")
    im.add_argument("--out-dir", default=str(Path(__file__).resolve().parents[2] / "data"),
                    help="output folder (default suspkin/data)")
    im.add_argument("--stem", default="ulm019", help="file stem: <stem>_front.yaml, <stem>_rear.yaml")
    im.add_argument("--alignment", choices=("setup", "cad"), default="setup",
                    help="static camber/toe from the Setup sheet (default) or from the CAD spin-axis points")
    de = sub.add_parser("design", help="design hardpoints from target curves (s08)")
    de.add_argument("problem", help="design problem YAML (schema suspkin.design/1)")
    de.add_argument("--out", default="design_result.yaml", help="optimised hardpoint YAML (default "
                    "design_result.yaml)")
    de.add_argument("--report", help="markdown report (default <out>.md)")
    de.add_argument("--multistart", type=int, help="extra Latin-hypercube starts (default from the problem file)")
    de.add_argument("--plot", nargs="?", const="", metavar="PNG", help="plot the curve targets (default <out>.png)")
    to = sub.add_parser("tolerance", help="tolerance stack-up of a corner (s07, intervals per s11)")
    to.add_argument("file", help="hardpoint YAML file")
    to.add_argument("--tol", required=True, help="tolerance YAML (schema suspkin.tolerance/1)")
    to.add_argument("--corner", help="corner id (default: first left corner)")
    to.add_argument("--mc", type=int, help="Monte Carlo samples (default from the file; 0 skips)")
    to.add_argument("--out", help="markdown report (default: print)")
    to.add_argument("--csv", help="long CSV of sensitivities and contributions")
    cl = sub.add_parser("clearance", help="clearance of links, rod ends, rim, caliper and chassis over bump x steer")
    cl.add_argument("file", help="hardpoint YAML file")
    cl.add_argument("--env", help="envelope YAML (schema suspkin.envelope/1); default: built-in assumed envelope")
    cl.add_argument("--corner", help="corner id (default: first left corner)")
    cl.add_argument("--bump", nargs=2, type=float, metavar=("MIN", "MAX"), help="bump range, mm (default -30 30)")
    cl.add_argument("--step", type=float, default=5.0, help="bump step, mm (default 5)")
    cl.add_argument("--steer", nargs=2, type=float, metavar=("MIN", "MAX"), help="rack range, mm (default -30 30)")
    cl.add_argument("--steer-step", type=float, default=5.0, help="rack step, mm (default 5)")
    cl.add_argument("--out", help="clearance map CSV")
    cl.add_argument("--report", help="markdown report (default: print)")
    cl.add_argument("--plot", nargs="?", const="", metavar="PNG", help="heat map of the minimum clearance")
    ci = sub.add_parser("cad-import", help="named hardpoints from a STEP file to hardpoint YAML (needs suspkin[cad])")
    ci.add_argument("step", help="STEP file")
    ci.add_argument("--map", help="map file (schema suspkin.cadmap/1)")
    ci.add_argument("--out", required=True, help="hardpoint YAML to write (both axles: <stem>_front/_rear)")
    ci.add_argument("--previous", help="previous hardpoint file to diff against (default: --out if it exists)")
    ci.add_argument("--report", help="markdown import report")
    ce = sub.add_parser("cad-export", help="hardpoints as a STEP file of named points (+ CSV for a CAD macro)")
    ce.add_argument("file", help="hardpoint YAML file")
    ce.add_argument("--out", required=True, help="STEP file to write")
    ce.add_argument("--csv", help="also write a CSV (name, x, y, z in the file's frame and units)")
    ce.add_argument("--names", choices=("auto", "sheet", "key"), default="auto", help="point names (default auto)")
    ce.add_argument("--prefix", default="HP_", help="name prefix (default HP_)")
    ce.add_argument("--unit", choices=("mm", "m", "in"), default="mm", help="STEP length unit (default mm)")
    ce.add_argument("--both-sides", action="store_true", help="also write the mirrored right corner (suffix _R)")
    ex = sub.add_parser("export-tables", help="lap-sim lookup tables and data-logger channel tables (CSV)")
    ex.add_argument("file", help="hardpoint YAML file")
    ex.add_argument("--out", required=True, help="output folder")
    ex.add_argument("--corner", help="corner id (default: first left corner)")
    ex.add_argument("--bump", nargs=2, type=float, default=(-30.0, 30.0), metavar=("MIN", "MAX"))
    ex.add_argument("--step", type=float, default=1.0, help="bump step, mm (default 1)")
    ex.add_argument("--deg", type=int, default=3, help="polynomial degree of the logger fits (default 3)")
    lo = sub.add_parser("loads", help="quasi-static link and pickup loads per load case (s09), FEA CSV")
    lo.add_argument("file", help="hardpoint YAML file (one axle)")
    lo.add_argument("--cases", required=True, help="load-case YAML (schema suspkin.loadcases/1)")
    lo.add_argument("--out", default="loads.csv", help="output CSV (default loads.csv)")
    lo.add_argument("--idealisation", choices=("truss", "spherical_inline", "equal"), default="truss",
                    help="wishbone / rocker mount split written for the pickups (s09; default truss)")
    lo.add_argument("--envelope-rows", action="store_true", help="also write every envelope pose")
    lo.add_argument("--json", help="also write the full run as JSON")
    return ap


def _clearance(a: argparse.Namespace) -> int:
    from suspkin.clearance import clearance_sweep, load_envelope, plot_clearance

    env = load_envelope(a.env)
    bump = None if a.bump is None else (a.bump[0], a.bump[1], a.step)
    steer = None if a.steer is None else (a.steer[0], a.steer[1], a.steer_step)
    res = clearance_sweep(a.file, env, bump=bump, steer=steer, corner_id=a.corner)
    md = res.to_markdown(Path(a.file).name)
    if a.report:
        Path(a.report).write_text(md)
        print(f"report -> {a.report}")
    else:
        print(md)
    if a.out:
        res.to_csv(a.out)
        print(f"map -> {a.out}")
    if a.plot is not None:
        png = plot_clearance(res, a.plot or str(Path(a.out or "clearance.csv").with_suffix(".png")))
        print(f"plot -> {png}" if png else "no plot (matplotlib missing)")
    print(f"{len(res.clashes)} clash(es), {len(res.violations)} pair(s) below the required clearance")
    return 0 if (res.solved and not res.violations) else 2


def _cad_import(a: argparse.Namespace) -> int:
    from suspkin.cad.link import cad_import

    try:
        rep = cad_import(a.step, a.map, a.out, a.previous)
    except ImportError as exc:
        print(f"error: {exc}")
        return 1
    if a.report:
        Path(a.report).write_text(rep.to_markdown())
        print(f"report -> {a.report}")
    for w in rep.warnings:
        print(f"warning: {w}")
    if not rep.ok:
        for i in rep.issues:
            print(f"error [{i.status.value}]: {i.message}")
        print("nothing written")
        return 1
    for ax, f in rep.written.items():
        print(f"{ax}: {f}")
    return 0


def _cad_export(a: argparse.Namespace) -> int:
    from suspkin.cad.link import cad_export

    try:
        rows = cad_export(a.file, a.out, a.csv, a.names, a.prefix, a.unit, a.both_sides)
    except ImportError as exc:
        print(f"error: {exc}")
        return 1
    print(f"{len(rows)} points -> {a.out}" + (f", {a.csv}" if a.csv else ""))
    return 0


def _export_tables(a: argparse.Namespace) -> int:
    from suspkin.export import CIRCULARITY_WARNING, export_tables

    res = export_tables(a.file, a.out, (a.bump[0], a.bump[1], a.step), a.deg, a.corner)
    for k, f in res.files.items():
        print(f"{k}: {f}")
    for k, fit in res.fits.items():
        print(f"{k} fit: residual max {fit.max_abs:.2e} mm over {fit.x_range[0]:.2f}..{fit.x_range[1]:.2f}")
    print(CIRCULARITY_WARNING)
    return 2 if res.n_failed else 0


def _loads(a: argparse.Namespace) -> int:
    import json

    from suspkin.forces.cases import loads_csv, run_loads_file

    run, meta = run_loads_file(a.file, a.cases, a.idealisation)
    Path(a.out).write_text(loads_csv(run, a.envelope_rows, meta))
    if a.json:
        Path(a.json).write_text(json.dumps(run.to_dict(), allow_nan=False))
    print(f"{len(run.results)} solved, {len(run.failed)} failed -> {a.out}")
    for r in run.failed:
        print(f"failed: {r.case} {r.corner} bump {r.bump_mm:g} rack {r.rack_mm:g}: {r.loads.status.value} "
              f"{r.loads.message}")
    for kind in ("tension", "compression"):
        for e in sorted(run.envelope[kind].values(), key=lambda e: -e.value)[:3]:
            if e.value > 0:
                print(f"max {kind}: {e.item} {e.value:.0f} N ({e.case}, {e.corner}, bump {e.bump_mm:g}, "
                      f"rack {e.rack_mm:g})")
    return 2 if run.failed else 0


def _design(a: argparse.Namespace) -> int:
    from suspkin.design import load_problem, plot_result, run_design

    res = run_design(load_problem(a.problem), multistart=a.multistart)
    out = res.write_hardpoints(a.out)
    rep = Path(a.report) if a.report else out.with_suffix(".md")
    rep.write_text(res.to_markdown())
    print(f"{res.status.value}: {res.message}")
    print(f"hardpoints -> {out}\nreport -> {rep}")
    for w in res.warnings:
        print(f"warning: {w}")
    if a.plot is not None:
        png = plot_result(res, a.plot or str(out.with_suffix(".png")))
        print(f"plot -> {png}" if png else "no plot (matplotlib missing or no curve targets)")
    return 0 if res.status.ok else 2


def _tolerance(a: argparse.Namespace) -> int:
    import csv

    from suspkin.tolerance import report_markdown, run_tolerance, stack_csv_rows

    st, mc, al = run_tolerance(a.file, a.tol, a.corner, a.mc)
    md = report_markdown(st, mc, al, title=Path(a.file).name)
    if a.out:
        Path(a.out).write_text(md)
        print(f"report -> {a.out}")
    else:
        print(md)
    if a.csv:
        rows = stack_csv_rows(st)
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"csv -> {a.csv}")
    return 0 if all(s.ok for s in st.status) else 2


def _sweep(a: argparse.Namespace) -> int:
    import dataclasses

    from suspkin.model import load_hardpoints
    from suspkin.sweeps import _anti_config, sweep

    hf = load_hardpoints(a.file)
    anti = _anti_config(hf, None)
    if anti is not None:
        anti = dataclasses.replace(anti, brake_front_fraction=a.brake_front_fraction,
                                   drive_front_fraction=a.drive_front_fraction)
    steer = None if a.steer is None else (a.steer[0], a.steer[1], a.steer_step)
    t = sweep(a.file, bump=(a.bump[0], a.bump[1], a.step), steer=steer, corner_id=a.corner, anti=anti)
    t.to_csv(a.out)
    bad = [i for i, s in enumerate(t.status) if not s.ok]
    print(f"{len(t)} points, {len(t) - len(bad)} solved -> {a.out}")
    for i in bad[:10]:
        print(f"  bump {t['bump_mm'][i]:+g} rack {t['rack_mm'][i]:+g}: {t.status[i].value} {t.placards[i]}")
    if a.plot is not None:
        _plot(t, a.plot or str(Path(a.out).with_suffix(".png")))
    return 2 if bad else 0


def _plot(t, png: str) -> None:  # noqa: ANN001
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed: no plot (pip install suspkin[plot])")
        return
    z0 = t.select(rack_mm=0.0)
    fig, ax = plt.subplots(2, 2, figsize=(10, 7), sharex=True)
    for a_, (col, lab) in zip(ax.flat, (("camber_deg", "camber (deg, - top in)"), ("toe_deg", "toe (deg, + in)"),
                                        ("motion_ratio", "MR (damper compression / bump)"),
                                        ("krc_z_mm", "kinematic RC height (mm)"))):
        a_.plot(z0["bump_mm"], z0[col], "-o", ms=2)
        a_.set_ylabel(lab)
        a_.grid(True)
    for a_ in ax[1]:
        a_.set_xlabel("wheel-centre bump z_W (mm, + up)")
    fig.suptitle(f"{t.meta.get('input', '')} {t.meta.get('corner', '')}")
    fig.tight_layout()
    fig.savefig(png, dpi=120)
    print(f"plot -> {png}")


def _import(a: argparse.Namespace) -> int:
    from suspkin.io.xlsx_import import import_xlsx

    rep = import_xlsx(a.path, a.out_dir, stem=a.stem, alignment=a.alignment)
    for w in rep.warnings:
        print(f"warning: {w}")
    if not rep.ok:
        for i in rep.issues:
            print(f"error [{i.status.value}]: {i.message}")
        print("nothing written")
        return 1
    for ax, f in rep.written.items():
        c = rep.checks[ax]
        print(f"{ax}: {f}  (wheel centre z {c['wheel_centre_mm'][2]:.3f} mm, max link-length change "
              f"{c['max_length_error_mm']:.1e} mm, input checks {', '.join(c['model_input_checks'])})")
    return 0


def main(argv: list[str] | None = None) -> int:
    """Entry point; returns the exit code."""
    from suspkin.cad.link import CadMapError
    from suspkin.clearance.scene import EnvelopeError
    from suspkin.design.problem import DesignInputError
    from suspkin.forces.cases import LoadCaseError

    a = _parser().parse_args(argv)
    cmds = {"sweep": _sweep, "import-xlsx": _import, "design": _design, "tolerance": _tolerance,
            "clearance": _clearance, "cad-import": _cad_import, "cad-export": _cad_export,
            "export-tables": _export_tables, "loads": _loads}
    try:
        return cmds[a.cmd](a)
    except (HardpointError, DesignInputError, EnvelopeError, CadMapError, LoadCaseError) as exc:
        print(f"input error: {exc}")
        return 1
    except (ValueError, OSError) as exc:
        # a bad range, a missing or unreadable file, an unreadable STEP file: an input error, never a traceback
        # (review phase 3 #7); solver failures are statuses, not exceptions
        print(f"input error: {type(exc).__name__}: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
