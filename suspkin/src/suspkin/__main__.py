"""Command line: ``python -m suspkin <command>``.

    python -m suspkin sweep suspkin/data/ulm019_front.yaml --bump -30 30 --step 1 --out results.csv
    python -m suspkin sweep suspkin/data/ulm019_front.yaml --bump -20 20 --step 5 --steer -20 20 --steer-step 5
    python -m suspkin import-xlsx Team/Hardpoints/FS_Car_Suspension_Input.xlsx --out-dir suspkin/data
    python -m suspkin design problem.yaml --out result.yaml [--report result.md] [--plot [PNG]]
    python -m suspkin tolerance suspkin/data/ulm019_front.yaml --tol tol.yaml [--mc N] [--out report.md]

Exit codes: 0 success; 1 the input was rejected (hardpoint, import, problem or tolerance file; the problems are
printed); 2 the sweep ran but at least one point did not solve (the CSV marks those rows with their status), or
the design run did not converge to a feasible design meeting every target (the status is printed and the best
design found is still written), or a tolerance travel point did not solve.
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
    return ap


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
    from suspkin.design.problem import DesignInputError

    a = _parser().parse_args(argv)
    cmds = {"sweep": _sweep, "import-xlsx": _import, "design": _design, "tolerance": _tolerance}
    try:
        return cmds[a.cmd](a)
    except (HardpointError, DesignInputError) as exc:
        print(f"input error: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
