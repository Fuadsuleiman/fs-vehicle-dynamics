"""CLI commands of the general-purpose layer (``python -m suspkin <command>``):

    python -m suspkin check PROJECT-OR-FILE [--preset fs|club_race|road] [--thresholds T.yaml] [--only ID ...]
                                            [--markdown report.md] [--json report.json]
    python -m suspkin topologies
    python -m suspkin template TOPOLOGY --out corner.yaml|.csv|.xlsx [--axle front|rear] [--units mm]
                                        [--forward +X --up +Z] [--origin X Y Z]
    python -m suspkin template import filled.csv|.xlsx --out corner.yaml
    python -m suspkin convert points.csv --out iso.csv [--forward +Z --up +Y] [--units mm] [--origin X Y Z]
                                         [--mirror] [--inverse]
    python -m suspkin library list | show NAME [KEY]
    python -m suspkin axle AXLE.yaml [--heave A B STEP] [--roll A B STEP] --out axle.csv
    python -m suspkin project new DIR --wizard [--defaults]
    python -m suspkin workbook-template [--topology NAME] [--out F.xlsx] | import-workbook F.xlsx --out-dir DIR
    (the hardpoint input workbook: suspkin/io/workbook/cli.py)

``check`` exits 0 when no critical finding, 2 with a critical finding, 1 when the input could not be loaded.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Callable

import yaml


def add_parsers(sub: Any) -> None:
    """Register the commands on the main parser's subparsers."""
    ck = sub.add_parser("check", help="setup checker: findings for a project, hardpoint file or axle file")
    ck.add_argument("path")
    ck.add_argument("--preset", choices=("fs", "club_race", "road"), help="threshold preset (default: the vehicle's "
                                                                          "category, else fs)")
    ck.add_argument("--thresholds", help="YAML of threshold overrides (keys of suspkin/library/thresholds.yaml)")
    ck.add_argument("--only", action="append", help="run only this check id (repeatable)")
    ck.add_argument("--markdown", help="write the full report (explanations, remedies) as markdown")
    ck.add_argument("--json", help="write the findings as JSON")
    sub.add_parser("topologies", help="list the suspension topologies")
    tp = sub.add_parser("template", help="write a hardpoint template for a topology (or import a filled CSV/XLSX)")
    tp.add_argument("topology", help="a topology name, or 'import'")
    tp.add_argument("source", nargs="?", help="with 'import': the filled .csv or .xlsx")
    tp.add_argument("--out", required=True)
    tp.add_argument("--axle", choices=("front", "rear"), default="front")
    tp.add_argument("--side", choices=("left", "right"), default="left")
    tp.add_argument("--units", default="mm")
    tp.add_argument("--forward", default="+X", help="CAD axis pointing forward (+X, -Z, …)")
    tp.add_argument("--up", default="+Z", help="CAD axis pointing up")
    tp.add_argument("--origin", nargs=3, type=float, default=(0.0, 0.0, 0.0),
                    help="the reference origin (ground, centreline, front axle) in CAD coordinates")
    tp.add_argument("--category", choices=("fs", "club_race", "road"),
                    help="vehicle category (threshold and load-case preset); default: not set (null), you choose")
    cv = sub.add_parser("convert", help="convert a point table between any CAD convention and ISO 8855 mm")
    cv.add_argument("source")
    cv.add_argument("--out", required=True)
    cv.add_argument("--forward", default="+X")
    cv.add_argument("--up", default="+Z")
    cv.add_argument("--units", default="mm")
    cv.add_argument("--origin", nargs=3, type=float, default=(0.0, 0.0, 0.0))
    cv.add_argument("--mirror", action="store_true", help="left-handed CAD export: mirror the lateral axis")
    cv.add_argument("--inverse", action="store_true", help="ISO 8855 mm -> the CAD convention")
    lb = sub.add_parser("library", help="list or show the options libraries (presets)")
    lb.add_argument("action", choices=("list", "show"))
    lb.add_argument("name", nargs="?")
    lb.add_argument("key", nargs="?")
    ax = sub.add_parser("axle", help="sweep an axle topology (solid axle, twist beam) over heave x roll")
    ax.add_argument("path")
    ax.add_argument("--heave", nargs=3, type=float, default=(-30.0, 30.0, 10.0), metavar=("A", "B", "STEP"))
    ax.add_argument("--roll", nargs=3, type=float, default=None, metavar=("A", "B", "STEP"), help="body roll, deg")
    ax.add_argument("--out", required=True)
    nb = sub.add_parser("numbers", help="car numbers: dimensions, rates, roll stiffness, steering lock, turning radius")
    nb.add_argument("path", help="a project file")
    nb.add_argument("--csv", help="write the table as CSV")
    nb.add_argument("--json", help="write the table as JSON")
    ak = sub.add_parser("ackermann", help="where the outer tie-rod point must be for a target Ackermann at full lock")
    ak.add_argument("path", help="a project file")
    ak.add_argument("--target", type=float, required=True, help="Ackermann at full lock, %% (100 = geometric ideal)")
    ak.add_argument("--rack", type=float, help="rack travel each way, mm (default: the car's)")
    ak.add_argument("--keep", choices=("ratio", "inner", "arm", "lateral"), default="ratio",
                    help="what stays as it is: the steering rate on centre (default), the inner wheel angle at lock "
                         "(--inner), the steering-arm length, or a sideways move only")
    ak.add_argument("--inner", type=float, help="inner wheel angle at full lock, deg (with --keep inner)")
    ak.add_argument("--free-bump-steer", action="store_true", help="do not trim the point's height to keep the bump steer")
    ak.add_argument("--json", help="write the result as JSON")
    from suspkin.io.workbook.cli import add_parsers as add_workbook
    add_workbook(sub)


def _check(a: argparse.Namespace) -> int:
    from suspkin.diagnostics import diagnose_path
    rep = diagnose_path(a.path, a.preset, a.thresholds, a.only)
    print(rep.table())
    if a.markdown:
        Path(a.markdown).write_text(rep.to_markdown(), encoding="utf-8")
    if a.json:
        Path(a.json).write_text(json.dumps(rep.to_dict(), indent=1, allow_nan=False, default=str), encoding="utf-8")
    if any(f.id == "input.load" for f in rep.findings):
        return 1
    return 2 if rep.by_severity("critical") else 0


def _topologies(a: argparse.Namespace) -> int:
    from suspkin.topology import list_topologies
    for t in list_topologies():
        print(f"{t['name']:<20} {t['level']:<7} {t['title']}")
        print(f"{'':<28}{t['description']}")
    return 0


def _template(a: argparse.Namespace) -> int:
    from suspkin.io.templates import read_template, write_template
    from suspkin.model.hardpoints import load_hardpoints_dict
    if a.topology == "import":
        if not a.source:
            raise ValueError("template import needs the filled .csv or .xlsx")
        doc = read_template(a.source)
        load_hardpoints_dict(doc, a.source)              # validate (HardpointError -> exit 1)
        Path(a.out).write_text(yaml.safe_dump(doc, sort_keys=False, default_flow_style=None), encoding="utf-8")
        print(f"wrote {a.out}")
        return 0
    write_template(a.out, a.topology, a.axle, a.side, a.units, a.forward, a.up, a.origin, category=a.category)
    print(f"wrote {a.out} ({a.topology}, {a.units}, forward {a.forward}, up {a.up}, category "
          f"{a.category or 'not set: choose fs | club_race | road in vehicle.category'})")
    return 0


def _convert(a: argparse.Namespace) -> int:
    from suspkin.io.convert import convert_file
    r = convert_file(a.source, a.out, a.forward, a.up, a.units, a.origin, a.mirror, a.inverse)
    print(f"wrote {a.out}: {r['points']} points, rotation rows {r['rotation']}, scale {r['scale']:g}")
    return 0


def _library(a: argparse.Namespace) -> int:
    from suspkin import library
    if a.action == "list" or not a.name:
        for n in library.NAMES:
            print(f"{n:<12} {library.library_path(n)}  presets: {', '.join(library.presets(n)) or '-'}")
        return 0
    doc = library.preset(a.name, a.key) if a.key else library.load_library(a.name)
    print(yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, width=120))
    return 0


def _axle(a: argparse.Namespace) -> int:
    from suspkin.topology.axle import axle_sweep, build_axle, load_axle
    m = build_axle(load_axle(a.path))
    t = axle_sweep(m, heave=tuple(a.heave), roll=None if a.roll is None else tuple(a.roll))
    t.to_csv(a.out)
    print(f"wrote {a.out}: {len(t)} rows, {sum(s.value == 'OK' for s in t.status)} solved")
    return 0 if t.ok else 2


def _ask(prompt: str, default: str, choices: list[str] | None = None, use_defaults: bool = False) -> str:
    if use_defaults:
        return default
    hint = f" [{'/'.join(choices)}]" if choices else ""
    while True:
        v = input(f"{prompt}{hint} (default {default}): ").strip() or default
        if choices is None or v in choices:
            return v
        print(f"  choose one of {choices}")


def wizard(folder: str | Path, use_defaults: bool = False, name: str = "") -> Path:
    """The 'new vehicle' wizard: asks the topologies, units, CAD frame and axis directions, then writes front and
    rear templates (and spreadsheets if asked) and a project file. Returns the project path."""
    from suspkin.app.project import SCHEMA, SCHEMA_VERSION
    from suspkin.io.templates import write_template
    from suspkin.topology import CORNER_TOPOLOGIES
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    corner = sorted(CORNER_TOPOLOGIES)
    name = name or _ask("vehicle name", "new car", None, use_defaults)
    cat = _ask("vehicle category (threshold preset)", "fs", ["fs", "club_race", "road"], use_defaults)
    units = _ask("units of your CAD / measurements", "mm", ["mm", "m", "in", "ft"], use_defaults)
    fwd = _ask("which CAD axis points FORWARD", "+X", ["+X", "-X", "+Y", "-Y", "+Z", "-Z"], use_defaults)
    up = _ask("which CAD axis points UP", "+Z", ["+X", "-X", "+Y", "-Y", "+Z", "-Z"], use_defaults)
    org = _ask("reference origin (ground, centreline, front axle) in CAD coordinates, 'x y z'", "0 0 0", None,
               use_defaults)
    origin = tuple(float(x) for x in org.split())
    ft = _ask("front topology", "double_wishbone", corner, use_defaults)
    rt = _ask("rear topology", "double_wishbone", corner, use_defaults)
    wb = float(_ask("wheelbase in mm (to place the rear example corner)", "1550", None, use_defaults))
    fmt = _ask("template format", "yaml", ["yaml", "csv", "xlsx"], use_defaults)
    files = {}
    for axle, topo, dx in (("front", ft, 0.0), ("rear", rt, -wb)):
        p = folder / f"{axle}.yaml"
        write_template(p, topo, axle, "left", units, fwd, up, origin, dx, category=cat)
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
        doc["vehicle"]["category"] = cat
        doc["vehicle"]["wheelbase_mm"] = wb
        note = ("# vehicle.category " + cat + " is the wizard's DEFAULT answer (--defaults), not a choice: check it.\n"
                if use_defaults else "")
        if axle == "rear":
            top = doc["corners"][0]["topology"]
            if top.get("suspension") in ("double_wishbone", "macpherson", "multilink"):
                top["steering"] = {"type": "fixed_toe_link"}
        text = p.read_text(encoding="utf-8").split("schema:")[0] + note + yaml.safe_dump(doc, sort_keys=False,
                                                                          default_flow_style=None, width=120)
        p.write_text(text, encoding="utf-8")
        files[axle] = p.name
        if fmt != "yaml":
            write_template(folder / f"{axle}.{fmt}", topo, axle, "left", units, fwd, up, origin, dx)
    proj = {"schema": SCHEMA, "schema_version": SCHEMA_VERSION, "name": name, "corners": files,
            "vehicle": {"category": cat, "wheelbase_mm": wb}, "results_dir": "runs"}
    pp = folder / "project.yaml"
    pp.write_text("# written by python -m suspkin project new --wizard; edit front/rear with your hardpoints, then\n"
                  "#   python -m suspkin check project.yaml\n" + yaml.safe_dump(proj, sort_keys=False), encoding="utf-8")
    (folder / "runs").mkdir(exist_ok=True)
    return pp


def _open_session(path: str) -> Any:
    from suspkin.server.session import Session
    s = Session()
    s.open(path=path)
    return s


def _numbers(a: argparse.Namespace) -> int:
    from suspkin.server.numbers import car_numbers, numbers_csv, numbers_text
    data = car_numbers(_open_session(a.path))
    print(numbers_text(data))
    if a.csv:
        Path(a.csv).write_text(numbers_csv(data), encoding="utf-8")
        print(f"\ncsv -> {a.csv}")
    if a.json:
        Path(a.json).write_text(json.dumps(data, indent=1, allow_nan=False, default=str), encoding="utf-8")
        print(f"json -> {a.json}")
    return 0


def _ackermann(a: argparse.Namespace) -> int:
    from suspkin.server.steering import design
    s = _open_session(a.path)
    body: dict[str, Any] = {"target_pct": a.target, "keep": a.keep, "keep_bump_steer": not a.free_bump_steer}
    if a.rack is not None:
        body["rack_travel_mm"] = a.rack
    if a.inner is not None:
        body["inner_deg"] = a.inner
    r = design(s, body)
    print(r["message"])
    f3 = lambda v: ", ".join(f"{x:.2f}" for x in v)  # noqa: E731
    print(f"Outer tie-rod point (TRO), {r['cad_axes']}:")
    print(f"  now          {f3(r['tro_before_cad'])}")
    print(f"  new, left    {f3(r['tro_after_cad'])}")
    print(f"  new, right   {f3(r['tro_after_cad_right'])}")
    print(f"  move {r['move_length_mm']:.1f} mm (car frame: forward {r['move_mm'][0]:+.1f}, left {r['move_mm'][1]:+.1f}, "
          f"up {r['move_mm'][2]:+.1f})")
    for tag in ("before", "after"):
        t = r[tag]
        if not t:
            continue
        oc = t.get("over_centre_margin_mm")
        print(f"{tag:<6} at {t['rack_mm']:.1f} mm: inner {t['inner_deg']:.2f} deg, outer {t['outer_deg']:.2f} deg, "
              f"Ackermann {t['ackermann_pct']:.1f} %, turning radius {t['radius_outer_m']:.2f} m, margin to over "
              f"centre {'more than the search' if oc is None else f'{oc:.1f} mm'}")
    print(f"bump steer {r['bump_steer_before_deg_per_m']:.2f} -> {r['bump_steer_after_deg_per_m']:.2f} deg/m; steering "
          f"arm {r['arm_length_before_mm']:.1f} -> {r['arm_length_after_mm']:.1f} mm")
    for n in r["notes"]:
        print(f"note: {n}")
    if a.json:
        Path(a.json).write_text(json.dumps(r, indent=1, allow_nan=False, default=str), encoding="utf-8")
    return 0 if r["ok"] else 2


HANDLERS: dict[str, Callable[[argparse.Namespace], int]] = {
    "check": _check, "topologies": _topologies, "template": _template, "convert": _convert, "library": _library,
    "axle": _axle, "numbers": _numbers, "ackermann": _ackermann}
from suspkin.io.workbook.cli import HANDLERS as _WORKBOOK  # noqa: E402 - the workbook commands live with the workbook

HANDLERS.update(_WORKBOOK)

__all__ = ["add_parsers", "HANDLERS", "wizard"]
