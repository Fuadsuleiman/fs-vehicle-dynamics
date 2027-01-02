"""Generic hardpoint templates per topology, in YAML (commented, one line per point) or as a spreadsheet (CSV, XLSX)
for users who keep their hardpoints in a table, in any CAD axis convention and units (``suspkin.io.convert``).

``write_template(path, topology, ...)`` writes the template; the point values are the topology's example geometry
(a working corner, so the file loads and sweeps before the user edits it) converted into the chosen frame and units.
``read_template(path)`` reads a filled-in CSV or XLSX back into a hardpoint document (``load_hardpoints_dict``).
"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml

from suspkin.io.convert import ConvertError, from_iso

SCHEMA = "suspkin.hardpoints/1"


def _corner_template(topology: str) -> tuple[dict[str, Any], dict[str, str]]:
    """The topology's example corner (ISO 8855, mm) and the meaning of each of its points."""
    from suspkin.model.hardpoints import _parse_topology
    from suspkin.topology import corner_topology
    tpl = corner_topology(topology).template()
    issues: list = []
    top = _parse_topology(tpl["topology"], issues, "ISO8855")
    if top is None:                                    # pragma: no cover - the templates are tested
        raise ConvertError(f"template of {topology}: {[i.message for i in issues]}")
    from suspkin.model.hardpoints import point_names
    return tpl, dict(point_names(top))


#: the vehicle categories (threshold presets, load-case presets)
CATEGORIES = ("fs", "club_race", "road")


def template_document(topology: str, axle: str = "front", side: str = "left", units: str = "mm",
                      forward: str = "+X", up: str = "+Z", origin: Sequence[float] = (0.0, 0.0, 0.0),
                      x_offset_mm: float = 0.0, category: str | None = None) -> tuple[dict[str, Any], dict[str, str]]:
    """(hardpoint document, point descriptions) for a corner topology in the given CAD convention. ``x_offset_mm``
    moves the example corner along x (e.g. −wheelbase for a rear axle) before the conversion."""
    tpl, names = _corner_template(topology)
    iso = {k: np.asarray(v, float) + np.array([x_offset_mm, 0.0, 0.0]) for k, v in tpl["points"].items()}
    if side == "right":
        iso = {k: v * np.array([1.0, -1.0, 1.0]) for k, v in iso.items()}
    pts = from_iso(iso, forward, up, units, origin)
    from suspkin.model.frames import UNITS
    blk = {"id": ("F" if axle == "front" else "R") + ("L" if side == "left" else "R"), "side": side,
           "symmetric_partner": ("F" if axle == "front" else "R") + ("R" if side == "left" else "L"),
           "topology": dict(tpl["topology"]),
           "points": {k: [round(float(x), 4) for x in v] for k, v in pts.items()},
           "wheel": {"loaded_radius": round(float(tpl["wheel"]["loaded_radius"]) / UNITS[units], 6)}}
    if "axis" in (blk["topology"].get("steering") or {}):
        from suspkin.model.frames import rotation_from_axes
        R = rotation_from_axes(forward, up)
        ax = R.T @ np.asarray(blk["topology"]["steering"]["axis"], float)
        blk["topology"]["steering"] = {**blk["topology"]["steering"], "axis": [round(float(x), 6) for x in ax]}
    conv = {"frame": "CAD_AXES", "cad_axes": {"forward": forward, "up": up}, "units": units,
            "origin": "ground plane, car centreline, front axle line (edit origin_offset to put it there)",
            "origin_offset": [float(x) for x in origin]}
    doc = {"schema": SCHEMA, "name": f"new car {axle}", "axle": axle, "conventions": conv, "corners": [blk],
           "vehicle": {"category": category, "wheelbase_mm": None, "cg_height_mm": None, "max_rack_travel_mm": None,
                       "damper_travel_mm": None, "spring_rate_N_per_mm": None, "ackermann_intent": None}}
    return doc, names


def _yaml_with_comments(doc: Mapping[str, Any], names: Mapping[str, str]) -> str:
    text = yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, width=120)
    out = ["# suspkin hardpoint template (docs/hardpoint_format.md, docs/TOPOLOGIES.md). The points are a WORKING",
           "# EXAMPLE corner: replace every value with your car's, in the frame and units of `conventions`.",
           "# vehicle: fill what you know (null = unknown); the setup checker uses it (python -m suspkin check).",
           "# vehicle.category: CHOOSE fs | club_race | road (the checker's threshold preset and the load cases' mu);",
           "# null = not chosen (review parity F13: the template never sets it for you; the checker then uses fs and",
           "# says so, and load cases need vehicle.mu or a category).", ""]
    for line in text.splitlines():
        s = line.strip()
        key = s.split(":")[0]
        if key in names and s.startswith(f"{key}: ["):
            line = f"{line}    # {names[key]}"
        out.append(line)
    return "\n".join(out) + "\n"


def write_template(path: str | Path, topology: str, axle: str = "front", side: str = "left", units: str = "mm",
                   forward: str = "+X", up: str = "+Z", origin: Sequence[float] = (0.0, 0.0, 0.0),
                   x_offset_mm: float = 0.0, category: str | None = None) -> Path:
    """Write a template (YAML, CSV or XLSX by extension). Axle topologies (solid_axle, twist_beam) are YAML only.
    ``category`` (fs | club_race | road) is written only when given (null otherwise: the user chooses)."""
    if category is not None and category not in CATEGORIES:
        raise ValueError(f"category must be one of {CATEGORIES}, got {category!r}")
    p = Path(path)
    if topology in ("solid_axle", "twist_beam"):
        return _axle_template(p, topology)
    doc, names = template_document(topology, axle, side, units, forward, up, origin, x_offset_mm, category)
    ext = p.suffix.lower()
    if ext in (".yaml", ".yml"):
        p.write_text(_yaml_with_comments(doc, names), encoding="utf-8")
        return p
    blk = doc["corners"][0]
    setup = {"topology": yaml.safe_dump(blk["topology"], default_flow_style=True, width=1000).strip(),
             "axle": axle, "side": side, "units": units, "forward": forward, "up": up,
             "origin_offset": " ".join(f"{x:g}" for x in origin), "loaded_radius": blk["wheel"]["loaded_radius"],
             "name": doc["name"],
             # the vehicle block (category: fs | club_race | road; null = not chosen) survives the table round trip
             "vehicle": yaml.safe_dump(doc["vehicle"], default_flow_style=True, width=1000).strip()}
    rows = [(k, names.get(k, ""), *v) for k, v in blk["points"].items()]
    if ext == ".csv":
        with p.open("w", newline="", encoding="utf-8") as fh:
            for k, v in setup.items():
                fh.write(f"# {k}: {v}\n")
            w = csv.writer(fh)
            w.writerow(["name", "description", "x", "y", "z"])
            for r in rows:
                w.writerow(r)
        return p
    if ext == ".xlsx":
        from openpyxl import Workbook
        wb = Workbook()
        ws = wb.active
        ws.title = "Hardpoints"
        ws.append(["name", "description", "x", "y", "z"])
        for r in rows:
            ws.append(list(r))
        st = wb.create_sheet("Setup")
        st.append(["key", "value"])
        for k, v in setup.items():
            st.append([k, v])
        rd = wb.create_sheet("README")
        rd.append(["suspkin hardpoint template: fill x, y, z in the frame and units of the Setup sheet, then "
                   "python -m suspkin template import THIS.xlsx --out corner.yaml"])
        wb.save(p)
        return p
    raise ConvertError(f"{p}: template format must be .yaml, .csv or .xlsx")


def _axle_template(p: Path, topology: str) -> Path:
    here = Path(__file__).resolve().parents[3] / "data" / "examples"
    src = here / ("solid_axle_dixon_four_link.yaml" if topology == "solid_axle" else "twist_beam.yaml")
    if p.suffix.lower() not in (".yaml", ".yml"):
        raise ConvertError("axle templates are YAML (suspkin.axle/1)")
    doc = yaml.safe_load(src.read_text(encoding="utf-8"))
    doc["name"] = f"new {topology.replace('_', ' ')}"
    p.write_text("# suspkin axle template (suspkin.axle/1, docs/TOPOLOGIES.md): a working example axle; replace the "
                 "points.\n" + yaml.safe_dump(doc, sort_keys=False, default_flow_style=None, width=120), encoding="utf-8")
    return p


def read_template(path: str | Path) -> dict[str, Any]:
    """A filled-in CSV or XLSX template → hardpoint document (validate with ``load_hardpoints_dict``)."""
    p = Path(path)
    setup: dict[str, str] = {}
    rows: list[tuple[str, list[float]]] = []
    if p.suffix.lower() == ".csv":
        lines = p.read_text(encoding="utf-8").splitlines()
        body = []
        for ln in lines:
            if ln.startswith("#"):
                k, _, v = ln[1:].strip().partition(":")
                setup[k.strip()] = v.strip()
            else:
                body.append(ln)
        rd = csv.DictReader(body)
        for i, r in enumerate(rd, 2):
            if r.get("name"):
                rows.append((r["name"].strip(), _xyz(p, i, r["name"].strip(), (r.get("x"), r.get("y"), r.get("z")))))
    elif p.suffix.lower() == ".xlsx":
        from openpyxl import load_workbook
        wb = load_workbook(p, data_only=True)
        for r in list(wb["Setup"].iter_rows(values_only=True))[1:]:
            if r[0]:
                setup[str(r[0])] = "" if r[1] is None else str(r[1])
        for i, r in enumerate(list(wb["Hardpoints"].iter_rows(values_only=True))[1:], 2):
            r = tuple(r) + (None,) * 5
            if r[0] and any(v not in (None, "") for v in r[2:5]):
                rows.append((str(r[0]), _xyz(p, i, str(r[0]), r[2:5])))
    else:
        raise ConvertError(f"{p}: read_template takes .csv or .xlsx")
    try:
        top = yaml.safe_load(setup["topology"])
        side, axle = setup.get("side", "left"), setup.get("axle", "front")
        conv = {"frame": "CAD_AXES", "cad_axes": {"forward": setup["forward"], "up": setup["up"]},
                "units": setup["units"], "origin": "template origin",
                "origin_offset": [float(x) for x in setup.get("origin_offset", "0 0 0").split()]}
        R_L = float(setup["loaded_radius"])
        veh = yaml.safe_load(setup["vehicle"]) if setup.get("vehicle") else None
        if veh is not None and not isinstance(veh, dict):
            raise ValueError("vehicle must be a mapping")
    except (KeyError, ValueError, yaml.YAMLError) as exc:
        raise ConvertError(f"{p}: Setup entry missing or bad ({exc}): need topology, side, axle, units, forward, up, "
                           "origin_offset, loaded_radius") from exc
    blk = {"id": ("F" if axle == "front" else "R") + ("L" if side == "left" else "R"), "side": side,
           "symmetric_partner": ("F" if axle == "front" else "R") + ("R" if side == "left" else "L"),
           "topology": top, "points": {k: v for k, v in rows}, "wheel": {"loaded_radius": R_L}}
    out = {"schema": SCHEMA, "name": setup.get("name", p.stem), "axle": axle, "conventions": conv, "corners": [blk]}
    if veh is not None:
        out["vehicle"] = veh
    return out


def _xyz(p: Path, row: int, name: str, vals: Sequence[Any]) -> list[float]:
    """x, y, z of a template row: three numbers, or a ConvertError naming the row (a partly filled row included)."""
    out = []
    for axis, v in zip("xyz", vals):
        try:
            if v is None or (isinstance(v, str) and not v.strip()) or isinstance(v, bool):
                raise ValueError("blank")
            out.append(float(v))
        except (TypeError, ValueError):
            raise ConvertError(f"{p} row {row} ({name}): {axis} is {'blank' if v in (None, '') else repr(v)}; "
                               "fill x, y and z with numbers (or remove the row)") from None
    return out


__all__ = ["template_document", "write_template", "read_template"]
