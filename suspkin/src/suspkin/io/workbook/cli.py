"""Command line of the hardpoint workbook:

    python -m suspkin workbook-template [--topology NAME] [--front-layout pushrod:lower_wishbone]
        [--rear-steering fixed_toe_link] [--units mm --forward +X --up +Z --origin X Y Z] [--asymmetric]
        [--fill-from project.yaml] [--out hardpoint_workbook.xlsx]
    python -m suspkin import-workbook FILE.xlsx --out-dir DIR [--stem NAME] [--skip-steering AXLE]
        [--skip-damper AXLE] [--mirror-right AXLE]

``import-workbook`` tells a suspkin workbook from the team's old suspension input sheet, which it imports exactly as
``import-xlsx`` does. Exit codes: 0 written, 1 the workbook has errors (each named with its sheet and cell; nothing is
written) or is not a workbook.
"""
from __future__ import annotations

import argparse
from typing import Any

from suspkin.io.workbook import spec as S


def add_parsers(sub: Any) -> None:
    """Register ``workbook-template`` and ``import-workbook``."""
    wt = sub.add_parser("workbook-template", help="write the hardpoint input workbook (Excel) for a car's topology")
    wt.add_argument("--out", default="hardpoint_workbook.xlsx", help="the .xlsx to write")
    wt.add_argument("--topology", default="double_wishbone", choices=S.CORNER_TYPES + S.AXLE_TYPES,
                    help="both axles' topology (pictures for the double wishbone only)")
    for ax in S.AXLES:
        wt.add_argument(f"--{ax}-topology", choices=S.CORNER_TYPES + S.AXLE_TYPES, help=f"the {ax} axle's topology")
        wt.add_argument(f"--{ax}-layout", choices=tuple(S.LAYOUTS), default="pushrod:lower_wishbone",
                        help="double wishbone spring path: rod:body (none:body = a direct-acting damper on the body)")
        wt.add_argument(f"--{ax}-steering", choices=("rack", "fixed_toe_link"),
                        default="rack" if ax == "front" else "fixed_toe_link")
        wt.add_argument(f"--{ax}-variant", choices=S.MULTILINK_LAYOUTS, help="multilink layout")
        wt.add_argument(f"--{ax}-damper", choices=("upright", "arm", "none"),
                        help="the damper of a multilink (upright) or trailing arm (arm); none: no damper")
    wt.add_argument("--units", choices=S.UNIT_CHOICES, default="mm")
    wt.add_argument("--forward", default="+X", help="CAD axis pointing forward (+X, ...; a minus code as --forward=-Z)")
    wt.add_argument("--up", default="+Z", help="CAD axis pointing up")
    wt.add_argument("--origin", nargs=3, type=float, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "Z"),
                    help="suspkin's origin (ground, centreline, front axle line) in CAD coordinates")
    wt.add_argument("--asymmetric", action="store_true", help="the right corners are typed too (no mirroring)")
    wt.add_argument("--fill-from", help="a project (suspkin.project/1): fill the workbook with that car")
    iw = sub.add_parser("import-workbook", help="import a filled hardpoint workbook (or the team's old sheet) into "
                                                "hardpoint files and a project")
    iw.add_argument("path", help="the filled .xlsx")
    iw.add_argument("--out-dir", required=True, help="folder for <stem>.yaml, <stem>_front.yaml, <stem>_rear.yaml")
    iw.add_argument("--stem", help="file name stem (default: the car name)")
    iw.add_argument("--skip-steering", action="append", choices=S.AXLES, default=[],
                    help="steering not designed yet: assume the axle's tie rods or toe links (zero bump steer)")
    iw.add_argument("--skip-damper", action="append", choices=S.AXLES, default=[],
                    help="damper not designed yet: leave the axle's damper out")
    iw.add_argument("--mirror-right", action="append", choices=S.AXLES, default=[],
                    help="take the axle's right corner as the mirror of the left (its points: symmetry check only)")
    iw.add_argument("--alignment", choices=("setup", "cad"), default="setup",
                    help="the team's old sheet only: static alignment from the Setup sheet or the CAD spin axis")


def _opts(a: argparse.Namespace, ax: str) -> S.AxleOptions:
    topo = getattr(a, f"{ax}_topology") or a.topology
    return S.options_from_layout(getattr(a, f"{ax}_layout"), getattr(a, f"{ax}_steering"), topo,
                                 getattr(a, f"{ax}_variant"), getattr(a, f"{ax}_damper"))


def workbook_template(a: argparse.Namespace) -> int:
    """``python -m suspkin workbook-template``."""
    from suspkin.io.workbook.template import write_workbook
    if a.fill_from:
        from suspkin.io.workbook.fill import template_from_project
        p = template_from_project(a.out, a.fill_from, a.units, a.forward, a.up, a.origin, not a.asymmetric)
        print(f"wrote {p}: filled with {a.fill_from} ({a.units}, forward {a.forward}, up {a.up})")
        return 0
    f, r = _opts(a, "front"), _opts(a, "rear")
    p = write_workbook(a.out, f, r, a.units, a.forward, a.up, not a.asymmetric, a.origin)
    print(f"wrote {p}")
    print(f"  front: {f.describe()}")
    print(f"  rear: {r.describe()}")
    print(f"  {a.units}, CAD forward {a.forward}, up {a.up}; right side "
          f"{'typed' if a.asymmetric else 'mirrors the left'}. Fill the yellow cells, then: python -m suspkin "
          f"import-workbook {p.name} --out-dir FOLDER")
    return 0


def import_workbook_cmd(a: argparse.Namespace) -> int:
    """``python -m suspkin import-workbook``."""
    from suspkin.io.workbook.reader import FORMAT_TEAM, WorkbookError, detect_format, import_workbook
    try:
        kind = detect_format(a.path)
    except WorkbookError as exc:
        print(f"input error: {exc}")
        return 1
    if kind == FORMAT_TEAM:
        from suspkin.__main__ import _import
        print(f"{a.path}: the team's suspension input sheet (imported as python -m suspkin import-xlsx does)")
        return _import(argparse.Namespace(path=a.path, out_dir=a.out_dir, alignment=a.alignment, stem=a.stem))
    skip = {"steering": set(a.skip_steering), "damper": set(a.skip_damper), "right": set(a.mirror_right)}
    rep = import_workbook(a.path, a.out_dir, a.stem, skip)
    for p in rep.warnings:
        print(f"warning: {p.line()}")
    for t in rep.assumed:
        print(f"assumed: {t}")
    if not rep.ok:
        for p in rep.errors:
            print(f"error: {p.line()}")
        print(f"{len(rep.errors)} error(s): nothing written")
        return 1
    for k, f in rep.written.items():
        print(f"{k}: {f}")
    return 0


HANDLERS = {"workbook-template": workbook_template, "import-workbook": import_workbook_cmd}

__all__ = ["add_parsers", "HANDLERS"]
