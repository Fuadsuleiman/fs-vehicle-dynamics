"""Fill a hardpoint workbook from data: ``fill_workbook`` types values into a template as a user would (Setup values by
their key, points by their symbol), and ``template_from_project`` writes a workbook already filled with a car's
hardpoint files, in any CAD frame and units (the inverse of the importer: the round trip gives the car back).
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.io.workbook import spec as S


def fill_workbook(template: str | Path, out: str | Path, points: Mapping[str, Mapping[str, Any]] | None = None,
                  setup: Mapping[str, Any] | None = None, ground: Sequence[Mapping[str, Any]] | None = None) -> Path:
    """Write ``out``: the workbook ``template`` with ``setup`` ({Setup key: value}) and ``points`` ({sheet: {key: [x,
    y, z] | (xyz, note) | None}}; None clears the row, a list may hold text or blanks to make a wrong row) typed in.
    Raises ``KeyError`` for a Setup key or point the workbook does not have."""
    import openpyxl
    wb = openpyxl.load_workbook(template)
    if setup:
        ws = wb["Setup"]
        rows = {str(ws.cell(r, 5).value): r for r in range(1, ws.max_row + 1) if ws.cell(r, 5).value}
        for k, v in setup.items():
            if k not in rows:
                raise KeyError(f"Setup has no row '{k}'")
            ws.cell(rows[k], 2).value = v
    if ground:
        # the ground clearance rows of Setup: a default point by its id, the user's own into the free rows
        ws = wb["Setup"]
        from copy import copy as _copy
        rows = {str(ws.cell(r, 5).value)[7:]: r for r in range(1, ws.max_row + 1)
                if str(ws.cell(r, 5).value or "").startswith("ground:")}
        free = [k for k in rows if k.startswith("extra")]
        n_extra = len(free)
        for g in ground:
            gid = str(g["id"])
            if gid not in rows:
                if not free:
                    # more points of the user's own than free rows: one more row after the last, styled as it
                    last = max(rows.values())
                    n_extra += 1
                    new = f"extra{n_extra}"
                    for col in range(1, 12):
                        src, dst = ws.cell(last, col), ws.cell(last + 1, col)
                        if src.has_style:
                            dst._style = _copy(src._style)
                    ws.cell(last + 1, 3).value = ws.cell(last, 3).value
                    ws.cell(last + 1, 4).value = ws.cell(last, 4).value
                    ws.cell(last + 1, 5).value = f"ground:{new}"
                    ws.row_dimensions[last + 1].height = ws.row_dimensions[last].height
                    for dv in ws.data_validations.dataValidation:
                        for col in ("B", "F", "G", "H", "K"):
                            if f"{col}{last}" in dv.sqref:
                                dv.add(f"{col}{last + 1}")
                    rows[new] = last + 1
                    free.append(new)
                gid = free.pop(0)
                ws.cell(rows[gid], 1).value = g.get("name")
                ws.cell(rows[gid], 2).value = g.get("kind", "aero")
            for i, x in enumerate(g.get("xyz") or [None, None, None]):
                ws.cell(rows[gid], 6 + i).value = x
            if g.get("note"):
                ws.cell(rows[gid], 9).value = g["note"]
            if "ride_height" in g:
                ws.cell(rows[gid], 11).value = g["ride_height"] or None
    for sheet, pts in (points or {}).items():
        ws = wb[sheet]
        rows = {str(ws.cell(r, 2).value): r for r in range(1, ws.max_row + 1) if ws.cell(r, 2).value}
        for k, v in pts.items():
            if k not in rows:
                raise KeyError(f"{sheet} has no row '{k}'")
            r = rows[k]
            note = None
            if isinstance(v, tuple) and len(v) == 2 and not isinstance(v[0], (int, float)):
                v, note = v
            vals = [None, None, None] if v is None else list(v)
            for i, x in enumerate(vals):
                ws.cell(r, 5 + i).value = float(x) if isinstance(x, (np.floating, np.integer)) else x
            if note is not None:
                ws.cell(r, 8).value = note
    p = Path(out)
    wb.save(p)
    return p


def options_from_block(block: Mapping[str, Any]) -> S.AxleOptions:
    """The workbook options of a hardpoint file's topology block (a double wishbone, or another corner topology)."""
    t = str(block.get("suspension", "double_wishbone"))
    st = block.get("steering")
    st = (st.get("type") if isinstance(st, Mapping) else st) or "fixed_toe_link"
    if st == "none":
        st = "fixed_toe_link"
    d = block.get("damper")
    dmp = (d.get("attach") if isinstance(d, Mapping) else d) or "none"
    if t == "double_wishbone":
        rod = block.get("rod")
        rt = rod.get("type") if isinstance(rod, Mapping) else None
        if rt in (None, "none"):
            return S.AxleOptions(t, "none", None, str(dmp), str(st))
        return S.AxleOptions(t, str(rt), str(rod.get("attach")), str(dmp), str(st))
    return S.AxleOptions(t, "none", None, str(dmp), str(st), block.get("layout"))


def car_points(files: Mapping[str, str | Path]) -> tuple[dict[str, S.AxleOptions], dict[str, dict[str, np.ndarray]],
                                                         dict[str, float]]:
    """(options per axle, points per corner in the reference frame (ISO 8855 mm, each corner on its own side), loaded
    radius per axle) of a car's front and rear hardpoint files."""
    import yaml

    from suspkin.model.hardpoints import load_hardpoints
    opts, pts, radius = {}, {}, {}
    for ax, f in files.items():
        hf = load_hardpoints(f)
        doc = yaml.safe_load(Path(f).read_text(encoding="utf-8"))
        opts[ax] = options_from_block(doc["corners"][0]["topology"])
        for side, cid in (("left", S.LEFT_OF[ax]), ("right", S.RIGHT_OF[ax])):
            c = next((c for c in hf.corners.values() if c.side == side), None)
            if c is None:
                continue
            M = np.array([1.0, -1.0, 1.0]) if c.mirrored else np.ones(3)
            pts[cid] = {k: np.asarray(v, float) * M for k, v in c.points.items()}
            if c.loaded_radius is not None:
                radius[ax] = float(c.loaded_radius)
    return opts, pts, radius


def template_from_project(out: str | Path, project: str | Path, units: str = "mm", forward: str = "+X",
                          up: str = "+Z", origin: Sequence[float] = (0.0, 0.0, 0.0), mirror: bool = True,
                          note: str = "") -> Path:
    """A workbook filled with a car (a project file, or its front file with the rear beside it): its layouts, its
    points (the left corners, and the right ones when ``mirror`` is False) in the frame ``forward``/``up``, ``units``
    and ``origin`` (suspkin's origin in that CAD frame), its loaded radii and car data."""
    import yaml

    from suspkin.io.convert import from_iso
    from suspkin.io.workbook.template import write_workbook
    from suspkin.model.frames import UNITS
    p = Path(project)
    doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    if not isinstance(doc, Mapping) or doc.get("schema") != "suspkin.project/1":
        raise ValueError(f"{p.name} is not a suspkin project (suspkin.project/1)")
    files = {ax: p.parent / doc["corners"][ax] for ax in S.AXLES}
    opts, pts, radius = car_points(files)
    out = Path(out)
    write_workbook(out, opts["front"], opts["rear"], units, forward, up, mirror, origin)
    sheets: dict[str, dict[str, Any]] = {}
    for cid, P in pts.items():
        if mirror and S.CORNER_SIDE[cid] == "right":
            continue
        conv = from_iso(P, forward, up, units, origin)
        sheets[cid] = {k: ([float(x) for x in v], note or "from " + Path(files[S.CORNER_AXLE[cid]]).name)
                       for k, v in conv.items()}
    setup: dict[str, Any] = {"car_name": str(doc.get("name") or p.stem)}
    for ax, r in radius.items():
        setup[f"{ax}.loaded_radius"] = r / UNITS[units]
    veh = doc.get("vehicle") or {}
    from suspkin.server.cardata import FILE_KEY
    file_veh = {ax: yaml.safe_load(files[ax].read_text(encoding="utf-8")).get("vehicle") or {} for ax in S.AXLES}

    def val(v: Any) -> Any:
        return v.get("value") if isinstance(v, Mapping) and "value" in v else v
    for ax in S.AXLES:
        cat = val(file_veh[ax].get("category"))
        if cat in S.CATEGORY_CHOICES:
            setup["category"] = cat
    rt = val(file_veh["front"].get("max_rack_travel_mm"))
    if isinstance(rt, (int, float)) and opts["front"].steering == "rack":
        setup["front.max_rack_travel_mm"] = rt
    for it in S.car_data_items():
        fid = it.extra["field"]
        key, axle = (fid.split(".") + [None])[:2]
        v = val(veh.get(key))
        if isinstance(v, Mapping) and axle is not None:
            v = val(v.get(axle))
        if v is None:                       # the hardpoint file's value (the Car data form's fallback)
            fk = FILE_KEY.get(key, key)
            for fax in ((axle,) if axle else ("front", "rear")):
                fv = val(file_veh[fax].get(fk))
                if key in ("spring_rate_front", "spring_rate_rear"):
                    fv = val(file_veh[key.split("_")[-1]].get(fk))
                if isinstance(fv, Mapping) and axle:
                    fv = val(fv.get(axle))
                if fv is not None:
                    v = fv
                    break
        if it.extra.get("pair") and isinstance(v, (list, tuple)) and len(v) == 2:
            v = v[0 if it.extra["pair"] == "bump" else 1]
        if v is not None and not isinstance(v, Mapping):
            setup[it.key] = v
    from suspkin.ground.spec import parse_block
    gc = []
    for g in parse_block(doc.get("ground_clearance") or {}).points:
        if g.xyz is None:
            if g.default:                        # an unset default: its ride-height cell as the project has it
                gc.append({"id": g.id, "ride_height": g.ride_height})
            continue
        xyz = from_iso({"p": g.xyz}, forward, up, units, origin)["p"]
        gc.append({"id": g.id, "name": g.name, "kind": g.kind, "xyz": [float(x) for x in xyz],
                   "note": g.source or "", "ride_height": g.ride_height})
    return fill_workbook(out, out, sheets, setup, gc)


__all__ = ["fill_workbook", "options_from_block", "car_points", "template_from_project"]
