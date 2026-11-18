"""Import of a filled suspkin hardpoint workbook (``suspkin.workbook/1``, ``io.workbook.template``) into hardpoint
files (``suspkin.hardpoints/1``, or ``suspkin.axle/1`` for an axle topology) and a project (``suspkin.project/1``)
with the car data.

The numbers are kept exactly as typed, in the workbook's CAD frame and units (``frame: CAD_AXES``, the Setup sheet's
axis codes, units and origin): the loader converts them. Each point carries its source note and its cells in the
file's ``provenance``. Every problem names its sheet and cell (``FL!F9``) and says how to fix it; the checks are the
Checks sheet's, with the same thresholds (``io.workbook.spec``), so a sheet that shows no red imports.

``skip`` follows the STEP import's "Skip: not designed yet": ``{"steering": {"front"}}`` assumes the axle's tie rods
(or toe links) for zero bump steer (``cad.pick.assume``), ``{"damper": {"rear"}}`` leaves the damper out,
``{"right": {"front"}}`` takes the right corner as the mirror of the left (its points feed the symmetry check only).

``detect_format(path)`` tells this workbook from the team's old sheet (``io.xlsx_import``), which still imports as
before.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.io.workbook import spec as S

FORMAT_SUSPKIN = "suspkin"
FORMAT_TEAM = "team"


class WorkbookError(ValueError):
    """A file that is not a hardpoint workbook (the message says what it is)."""


@dataclass(frozen=True)
class Problem:
    """One problem: ``severity`` error (the import stops) or warning, the words, the sheet and cell, the corner and
    point it is about, and the fix."""

    severity: str
    text: str
    sheet: str = ""
    cell: str = ""
    corner: str | None = None
    key: str | None = None
    fix: str = ""

    @property
    def where(self) -> str:
        """``FL!F9`` (or the sheet alone)."""
        return f"{self.sheet}!{self.cell}" if self.sheet and self.cell else self.sheet

    def line(self) -> str:
        """One line for the command line."""
        at = f"{self.where}: " if self.where else ""
        return f"{at}{self.text}" + (f". {self.fix}" if self.fix else "")


@dataclass
class PointCells:
    """One point row as typed: the raw X, Y, Z values, their cells, the source note."""

    key: str
    row: int
    raw: tuple[Any, Any, Any]
    note: str
    formula: tuple[bool, bool, bool] = (False, False, False)

    def cell(self, i: int, sheet: str) -> str:
        return f"{'EFG'[i]}{self.row}"

    def span(self, sheet: str) -> str:
        return f"{sheet}!E{self.row}:G{self.row}"


@dataclass
class WorkbookData:
    """The workbook as typed: its Setup values (key -> (value, cell)), its point sheets and the generation record."""

    path: str
    sha256: str
    setup: dict[str, tuple[Any, str]]
    sheets: dict[str, dict[str, PointCells]]
    generated: dict[str, S.AxleOptions]
    version: str = ""
    #: a symbol on more than one row: (sheet, key) -> the rows (the first row is read; the import refuses)
    duplicates: dict[tuple[str, str], list[int]] = field(default_factory=dict)
    #: a Setup key on more than one row: key -> its value cells (the import refuses)
    setup_duplicates: dict[str, list[str]] = field(default_factory=dict)
    #: Setup keys whose value cell is a formula (a blank value then means: no saved value)
    setup_formulas: set[str] = field(default_factory=set)
    #: the ground clearance rows of Setup: {id, name, kind, xyz (as typed), note, row}
    ground: list[dict[str, Any]] = field(default_factory=list)


@dataclass
class WorkbookReport:
    """The outcome: ``problems`` (errors and warnings), the documents per axle, the project, the corners' points in
    the reference frame (mm, for the app), what was assumed or skipped and, after ``import_workbook``, the files."""

    problems: list[Problem] = field(default_factory=list)
    documents: dict[str, dict[str, Any]] = field(default_factory=dict)
    project: dict[str, Any] | None = None
    options: dict[str, S.AxleOptions] = field(default_factory=dict)
    points_mm: dict[str, dict[str, np.ndarray]] = field(default_factory=dict)
    assumed: list[str] = field(default_factory=list)
    written: dict[str, str] = field(default_factory=dict)
    data: WorkbookData | None = None
    frame: dict[str, Any] = field(default_factory=dict)

    @property
    def errors(self) -> list[Problem]:
        return [p for p in self.problems if p.severity == "error"]

    @property
    def warnings(self) -> list[Problem]:
        return [p for p in self.problems if p.severity == "warning"]

    @property
    def ok(self) -> bool:
        """True when nothing stops the import."""
        return not self.errors


# ------------------------------------------------------------------------------------------------ reading
def detect_format(path: str | Path) -> str:
    """'suspkin' (this workbook), 'team' (the team's old suspension input sheet, ``io.xlsx_import``); raises
    ``WorkbookError`` for anything else."""
    import openpyxl
    p = Path(path)
    if not p.is_file():
        raise WorkbookError(f"no such file: {p}")
    try:
        wb = openpyxl.load_workbook(p, read_only=True, data_only=True)
    except Exception as exc:  # noqa: BLE001 - zip, xml or format errors from openpyxl: one message
        raise WorkbookError(f"{p.name} is not an Excel workbook (.xlsx): {exc}") from None
    try:
        names = wb.sheetnames
        if S.LISTS_SHEET in names and str(wb[S.LISTS_SHEET]["B1"].value or "") == S.SCHEMA:
            return FORMAT_SUSPKIN
        if "Hardpoints" in names and "Setup" in names:
            return FORMAT_TEAM
    finally:
        wb.close()
    raise WorkbookError(f"{p.name} is neither a suspkin hardpoint workbook ({S.SCHEMA}: a hidden '{S.LISTS_SHEET}' "
                        "sheet) nor the team's suspension input sheet (Hardpoints and Setup sheets)")


def read_workbook(path: str | Path) -> WorkbookData:
    """Read the Setup values and every point row (values as typed; a formula's saved value). Raises
    ``WorkbookError`` for a file that is not this workbook."""
    import openpyxl
    p = Path(path)
    if detect_format(p) != FORMAT_SUSPKIN:
        raise WorkbookError(f"{p.name} is the team's old suspension input sheet, not a suspkin hardpoint workbook: "
                            "import it with python -m suspkin import-xlsx (or import-workbook, which tells them apart)")
    raw = p.read_bytes()
    vals = openpyxl.load_workbook(p, read_only=True, data_only=True)
    forms = openpyxl.load_workbook(p, read_only=True, data_only=False)
    try:
        lists = vals[S.LISTS_SHEET]
        gen = {}
        for r, ax in ((3, "front"), (4, "rear")):
            try:
                gen[ax] = S.options_from_meta(json.loads(str(lists[f"B{r}"].value)))
            except (ValueError, TypeError) as exc:
                raise WorkbookError(f"{p.name}: the hidden {S.LISTS_SHEET} sheet's record of the {ax} axle is damaged "
                                    f"({exc}): make a new workbook and copy the values into it") from None
        version = str(lists["B2"].value or "")
        setup: dict[str, tuple[Any, str]] = {}
        setup_dups: dict[str, list[str]] = {}
        setup_f: set[str] = set()
        if "Setup" not in vals.sheetnames:
            raise WorkbookError(f"{p.name}: the Setup sheet is missing")
        sform = list(forms["Setup"].iter_rows(min_col=1, max_col=5, values_only=True))
        ground: list[dict[str, Any]] = []
        for r, row in enumerate(vals["Setup"].iter_rows(min_col=1, max_col=11, values_only=True), 1):
            row = tuple(row) + (None,) * 11
            key = row[4] if len(row) > 4 else None
            if isinstance(key, str) and key.strip().startswith("ground:"):
                ground.append({"id": key.strip()[7:], "name": row[0], "kind": row[1], "xyz": (row[5], row[6], row[7]),
                               "note": row[8], "ride_height": row[10], "row": r})
                continue
            if isinstance(key, str) and key.strip() and not key.startswith("key ("):
                key = key.strip()
                setup_dups.setdefault(key, []).append(f"B{r}")
                if key in setup:
                    continue                    # the first row is read; a second one is refused below
                setup[key] = (row[1], f"B{r}")
                fv = sform[r - 1][1] if r - 1 < len(sform) and len(sform[r - 1]) > 1 else None
                if isinstance(fv, str) and fv.startswith("="):
                    setup_f.add(key)
        sheets: dict[str, dict[str, PointCells]] = {}
        dups: dict[tuple[str, str], list[int]] = {}
        names = [n for n in vals.sheetnames if n in S.CORNERS or n in ("Front axle", "Rear axle")]
        for n in names:
            rows = list(vals[n].iter_rows(min_col=1, max_col=9, values_only=True))
            frows = list(forms[n].iter_rows(min_col=1, max_col=9, values_only=True))
            head = next((i for i, row in enumerate(rows) if len(row) > 1 and row[1] == "Symbol"), None)
            if head is None:
                raise WorkbookError(f"{p.name}: sheet {n} has no 'Symbol' header in column B: the sheet layout "
                                    "changed (make a new workbook)")
            pts: dict[str, PointCells] = {}
            for i in range(head + 1, len(rows)):
                row = tuple(rows[i]) + (None,) * 9
                key = row[1]
                if not isinstance(key, str) or not key.strip():
                    continue
                key = key.strip()
                fr = tuple(frows[i]) + (None,) * 9 if i < len(frows) else (None,) * 9
                isf = tuple(isinstance(fr[c], str) and fr[c].startswith("=") for c in (4, 5, 6))
                if key in pts:                  # the first row is read; the import refuses a symbol on two rows
                    dups.setdefault((n, key), [pts[key].row]).append(i + 1)
                    continue
                pts[key] = PointCells(key, i + 1, (row[4], row[5], row[6]),
                                      "" if row[7] is None else str(row[7]).strip(), isf)  # type: ignore
            sheets[n] = pts
    finally:
        vals.close()
        forms.close()
    return WorkbookData(str(p), hashlib.sha256(raw).hexdigest(), setup, sheets, gen, version, dups,
                        {k: v for k, v in setup_dups.items() if len(v) > 1}, setup_f, ground)


# ------------------------------------------------------------------------------------------------ helpers
def _num(v: Any) -> float | None:
    if isinstance(v, bool) or v is None:
        return None
    if isinstance(v, (int, float)):
        return float(v) if math.isfinite(float(v)) else None
    return None


def _blank(v: Any) -> bool:
    return v is None or (isinstance(v, str) and not v.strip())


class _Collect:
    def __init__(self, rep: WorkbookReport) -> None:
        self.rep = rep

    def error(self, text: str, sheet: str = "", cell: str = "", fix: str = "", corner: str | None = None,
              key: str | None = None) -> None:
        self.rep.problems.append(Problem("error", text, sheet, cell, corner, key, fix))

    def warn(self, text: str, sheet: str = "", cell: str = "", fix: str = "", corner: str | None = None,
             key: str | None = None) -> None:
        self.rep.problems.append(Problem("warning", text, sheet, cell, corner, key, fix))


def _setup(data: WorkbookData, key: str) -> tuple[Any, str]:
    return data.setup.get(key, (None, ""))


def _choice(data: WorkbookData, c: _Collect, key: str, choices: Sequence[tuple[str, str]], label: str) -> str | None:
    v, cell = _setup(data, key)
    out = S.value_of(choices, v)
    if out is None:
        c.error(f"{label} is {'blank' if _blank(v) else repr(v)}", "Setup", cell,
                f"Choose one of: {', '.join(lab for lab, _ in choices)}")
    return out


def _options(data: WorkbookData, c: _Collect) -> dict[str, S.AxleOptions]:
    """Each axle's options as Setup says now (the topology type and variant are the generation's)."""
    out = {}
    for ax in S.AXLES:
        g = data.generated[ax]
        A = ax.capitalize()
        if g.is_axle:
            out[ax] = g
            continue
        steering = g.steering
        if g.topology in ("double_wishbone", "macpherson", "multilink"):
            steering = _choice(data, c, f"{ax}.steering", S.STEERING_CHOICES, f"{A} steering") or g.steering
        if g.topology == "double_wishbone":
            rod = _choice(data, c, f"{ax}.rod", S.ROD_CHOICES, f"{A} push or pull rod") or g.rod
            att = _choice(data, c, f"{ax}.rod_attach", S.ROD_ATTACH_CHOICES, f"{A} rod attaches to") or g.rod_attach
            dmp = _choice(data, c, f"{ax}.damper", S.DAMPER_CHOICES, f"{A} damper attaches to") or g.damper
            if dmp == "rocker" and rod == "none":
                c.error(f"{A} damper attaches to the rocker, but there is no push or pull rod (so no rocker)", "Setup",
                        _setup(data, f"{ax}.damper")[1], "Choose a rod, or the body the damper acts on")
                dmp = "none"                    # reported: the rows are read as without a damper meanwhile
            out[ax] = S.AxleOptions("double_wishbone", rod, att if rod != "none" else None, dmp, steering)
        else:
            dmp = g.damper
            if g.topology in S.OTHER_DAMPER_CHOICES:
                dmp = _choice(data, c, f"{ax}.damper", S.OTHER_DAMPER_CHOICES[g.topology], f"{A} damper") or g.damper
            out[ax] = S.AxleOptions(g.topology, "none", None, dmp, steering, g.variant)
    return out


# ------------------------------------------------------------------------------------------------ conversion
def _frame(data: WorkbookData, c: _Collect) -> dict[str, Any] | None:
    from suspkin.model.frames import UNITS, rotation_from_axes
    units, ucell = _setup(data, "units")
    units = S.value_of(tuple((u, u) for u in S.UNIT_CHOICES), units) or units
    fwd, fcell = _setup(data, "forward")
    up, _ = _setup(data, "up")
    ok = True
    if units not in S.UNIT_CHOICES:
        c.error(f"the unit is {'blank' if _blank(units) else repr(units)}", "Setup", ucell,
                f"Choose {', '.join(S.UNIT_CHOICES)}")
        ok = False
    try:
        R = rotation_from_axes(str(fwd), str(up))
    except ValueError as exc:
        c.error(f"the CAD axes: {exc}", "Setup", fcell, "Choose the CAD axis pointing forward and the one pointing "
                                                         "up: two different axes")
        R, ok = None, False
    o = []
    for k in ("origin_x", "origin_y", "origin_z"):
        v, cell = _setup(data, k)
        n = _num(v)
        if n is None:
            c.error(f"suspkin's origin {k[-1].upper()} is {'blank' if _blank(v) else repr(v)}", "Setup", cell,
                    "Type a number (0 when your CAD origin is suspkin's)")
            ok = False
        o.append(n if n is not None else 0.0)
    text, tcell = _setup(data, "origin_text")
    if _blank(text):
        c.error("where your CAD origin is (in words) is blank", "Setup", tcell, "Describe it, for example 'ground, "
                                                                                "car centreline, front axle line'")
        ok = False
    mirror, mcell = _setup(data, "mirror")
    m = S.value_of(tuple((v, v) for v in S.YES_NO), mirror)
    if m is None:
        c.error(f"'Right side: mirror the left' is {'blank' if _blank(mirror) else repr(mirror)}", "Setup", mcell,
                "Choose Yes or No")
        ok = False
    if not ok:
        return None
    return {"R": R, "units": str(units), "scale": UNITS[str(units)], "forward": str(fwd).strip().upper(),
            "up": str(up).strip().upper(), "origin": np.array(o, float), "origin_text": str(text).strip(),
            "mirror": m == "Yes"}


def _to_mm(fr: Mapping[str, Any], p: np.ndarray) -> np.ndarray:
    return fr["scale"] * (fr["R"] @ (np.asarray(p, float) - fr["origin"]))


def _from_mm(fr: Mapping[str, Any], q: np.ndarray) -> np.ndarray:
    return fr["R"].T @ (np.asarray(q, float) / fr["scale"]) + fr["origin"]


def _need(key: str, o: S.AxleOptions, skip_damper: bool) -> str:
    if skip_damper and key in ("RD", "DC"):
        return "no"
    return S.needed(key, o)


def _corner_points(data: WorkbookData, sheet: str, o: S.AxleOptions, c: _Collect, right_mirrored: bool,
                   skip_damper: bool) -> tuple[dict[str, np.ndarray], dict[str, PointCells], list[str]]:
    """The points typed on a sheet (file frame), the rows, and the needed keys that are blank. Reports partial rows,
    text in number cells, formulas without a saved value, and given points this layout does not use."""
    rows = data.sheets.get(sheet)
    if rows is None:
        c.error(f"the sheet {sheet} is missing", sheet, "",
                "Make a new workbook: the importer needs every corner sheet")
        return {}, {}, []
    pts: dict[str, np.ndarray] = {}
    missing: list[str] = []
    keys = S.corner_keys(o) if not o.is_axle else [r.key for r in S.axle_rows(o)]
    for k in keys:
        pc = rows.get(k)
        need = "no" if right_mirrored else _need(k, o, skip_damper)
        if pc is None:
            if need == "yes":
                c.error(f"the row of {k} is missing", sheet, "B", "Make a new workbook: a row was deleted", sheet, k)
            continue
        nums = [_num(v) for v in pc.raw]
        filled = [not _blank(v) for v in pc.raw]
        name = S.plain_name(k, o) if not o.is_axle else k
        if not any(filled):
            if any(pc.formula):
                c.error(f"{k} ({name}) holds a formula with no saved value", sheet, pc.cell(0, sheet),
                        "Open the workbook in Excel and save it, or type the numbers", sheet, k)
            elif need == "yes":
                missing.append(k)
            continue
        unsaved = [i for i in range(3) if not filled[i] and pc.formula[i]]
        if unsaved:
            c.error(f"{k} ({name}), {', '.join('XYZ'[i] for i in unsaved)}: a formula with no saved value", sheet,
                    pc.cell(unsaved[0], sheet), "Open the workbook in Excel and save it, or type the numbers", sheet, k)
            continue
        bad = [i for i in range(3) if filled[i] and nums[i] is None]
        for i in bad:
            c.error(f"{k} ({name}), {'XYZ'[i]}: {pc.raw[i]!r} is not a number", sheet, pc.cell(i, sheet),
                    "Type a number (a dot for the decimals, no unit)", sheet, k)
        if not all(filled):
            blank = [i for i in range(3) if not filled[i]]
            c.error(f"{k} ({name}): partial row, {', '.join('XYZ'[i] for i in blank)} "
                    f"{'is' if len(blank) == 1 else 'are'} blank", sheet, pc.cell(blank[0], sheet),
                    "Fill X, Y and Z, or clear the row", sheet, k)
            continue
        if bad:
            continue
        if need == "no" and not right_mirrored:
            c.warn(f"{k} ({name}) is given but this layout does not use it: ignored", sheet, pc.cell(0, sheet),
                   "Clear it, or check the layout on Setup", sheet, k)
            continue
        pts[k] = np.array(nums, float)
    return pts, rows, missing


def _assume_steering(P_mm: Mapping[str, np.ndarray]) -> dict[str, Any]:
    """The assumed steering of a corner from its typed points: a typed TRO or TRI is kept and the missing one placed for
    it (``zero_bump_steer``). 0.3.2 fix: a typed TRI used to be dropped, TRO placed on the arm and only TRO written
    back, so the corner kept its typed TRI with a TRO not synthesised for it (about -130 deg/m of bump steer)."""
    from suspkin.cad.pick.assume import zero_bump_steer
    return zero_bump_steer(dict(P_mm))


def workbook_to_documents(data: WorkbookData, skip: Mapping[str, Any] | None = None) -> WorkbookReport:
    """Convert and check (module docstring). Never raises for the workbook's content: it is ``report.problems``."""
    rep = WorkbookReport(data=data)
    c = _Collect(rep)
    skip = {k: set(v) for k, v in (skip or {}).items()}
    for (sheet, key), rws in sorted(data.duplicates.items()):
        c.error(f"{key} is on {len(rws)} rows: " + " and ".join(f"{sheet}!B{r}" for r in rws), sheet, f"B{rws[1]}",
                "Keep one row per symbol (delete or rename the copy): the importer cannot tell which is meant",
                sheet if sheet in S.CORNERS else None, key)
    for key, cells in sorted(data.setup_duplicates.items()):
        c.error(f"the Setup item '{key}' is on {len(cells)} rows: " + " and ".join(f"Setup!{x}" for x in cells),
                "Setup", cells[1], "Keep one row per item (delete the copy)")
    for key in sorted(data.setup_formulas):
        v, cell = _setup(data, key)
        if v is None and not key.startswith("axes_"):       # the axes readouts are the sheet's own formulas
            c.error(f"the Setup item '{key}' is a formula with no saved value", "Setup", cell,
                    "Open the workbook in Excel and save it, or type the value")
    opts = _options(data, c)
    rep.options = opts
    for ax in S.AXLES:
        o, g = opts[ax], data.generated[ax]
        if o.topology == "double_wishbone" and (o.rod, o.rod_attach if o.rod != "none" else None, o.damper,
                                                o.steering) != (g.rod, g.rod_attach if g.rod != "none" else None,
                                                                g.damper, g.steering):
            c.warn(f"the {ax} layout on Setup ({o.describe()}) is not the one the pictures were drawn for "
                   f"({g.describe()})", "Setup", _setup(data, f"{ax}.rod")[1],
                   "The rows needed follow Setup; make a new workbook for matching pictures")
    fr = _frame(data, c)
    name, ncell = _setup(data, "car_name")
    car = " ".join(str(name).split()) if not _blank(name) else Path(data.path).stem
    if _blank(name):
        c.warn("the car has no name: the file's name is used", "Setup", ncell, "Give the car a name on Setup")
    vehicle_file = _file_vehicle(data, c, opts)
    car_data = _car_data(data, c)
    if fr is None:
        return rep
    rep.frame = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in fr.items()}
    corners: dict[str, dict[str, Any]] = {}
    damper_skipped: set[str] = set()
    for ax in S.AXLES:
        o = opts[ax]
        if o.is_axle:
            corners[ax] = _axle_corner(data, c, o, ax, fr)
            continue
        if ax in skip.get("damper", set()) and o.damper != "none" and o.topology != "macpherson":
            o = S.AxleOptions(o.topology, o.rod, o.rod_attach, "none", o.steering, o.variant)
            damper_skipped.add(ax)
            opts[ax] = o
            rep.assumed.append(f"the {ax} damper is left out (not designed yet): the corners move without it; no "
                               "wheel rate")
        L, Rc = S.LEFT_OF[ax], S.RIGHT_OF[ax]
        mirrored = fr["mirror"] or ax in skip.get("right", set())
        pl, rows_l, miss_l = _corner_points(data, L, o, c, False, False)
        pr, rows_r, miss_r = _corner_points(data, Rc, o, c, fr["mirror"], False)
        if not fr["mirror"] and ax in skip.get("right", set()):
            rep.assumed.append(f"{Rc} skipped: the right side is the mirror image of {L} (its points: the symmetry "
                               "check only)")
            miss_r = []
        corners[ax] = {"L": (pl, rows_l, miss_l), "R": (pr, rows_r, miss_r), "mirrored": mirrored}
    # the missing points (after the skips), the checks, the documents
    for ax in S.AXLES:
        o = opts[ax]
        if o.is_axle:
            continue
        cc = corners[ax]
        steer_skip = ax in skip.get("steering", set())
        for side in ("L", "R") if not cc["mirrored"] else ("L",):
            sheet = S.LEFT_OF[ax] if side == "L" else S.RIGHT_OF[ax]
            pts, rows, miss = cc[side]
            if steer_skip and o.topology == "double_wishbone":
                miss = [k for k in miss if k not in ("TRO", "TRI")]
            for k in miss:
                pc = rows.get(k)
                fix = ("Type X, Y and Z" + (f", or skip the {'steering' if o.steering == 'rack' else 'toe links'} "
                                            f"(not designed yet: assumed; the app's Skip, or --skip-steering {ax})"
                                            if k in ("TRO", "TRI") and o.topology == "double_wishbone" else
                                            f", or leave the damper out (not designed yet: the app's Skip, or "
                                            f"--skip-damper {ax})" if k in ("RD", "DC") and o.rod != "none" else ""))
                c.error(f"{k} ({S.plain_name(k, o)}) is missing", sheet, pc.cell(0, sheet) if pc else "",
                        fix, sheet, k)
            cc[side] = (pts, rows, miss)
        lr, lcell = _setup(data, f"{ax}.loaded_radius")
        n = _num(lr)
        if _blank(lr):
            if "CP" not in cc["L"][0]:
                c.error(f"the {ax} loaded tyre radius is blank and {S.LEFT_OF[ax]} has no contact patch (CP)", "Setup",
                        lcell, "Type the wheel centre's height above the ground at ride height (in the workbook's "
                               "unit), or the contact patch CP")
        elif n is None or n <= 0:
            c.error(f"the {ax} loaded tyre radius is {lr!r}", "Setup", lcell, "A number above 0, in the workbook's "
                                                                              "unit")
    _sheet_checks(data, c, opts, corners, fr)
    _guards(data, c, opts, corners, fr)
    for ax in S.AXLES:                  # the points given, in suspkin's frame, even with errors elsewhere (STEP fill)
        if not opts[ax].is_axle:
            for side, cid in (("L", S.LEFT_OF[ax]), ("R", S.RIGHT_OF[ax])):
                rep.points_mm[cid] = {k: _to_mm(fr, v) for k, v in corners[ax][side][0].items()}
    if any(p.severity == "error" for p in rep.problems):
        return rep
    stem = re.sub(r"[^\w.-]+", "_", car).strip("_") or "car"
    for ax in S.AXLES:
        o = opts[ax]
        if o.is_axle:
            doc = corners[ax]
            doc["name"] = f"{car} {ax} axle"
            rep.documents[ax] = doc
            continue
        doc = _corner_document(data, c, rep, o, ax, corners[ax], fr, car, ax in skip.get("steering", set()),
                               ax in damper_skipped)
        if doc is not None:
            rep.documents[ax] = doc
    if len(rep.documents) == 2:
        _derived(rep, fr)
        for ax, doc in rep.documents.items():
            v = dict(vehicle_file.get(ax) or {})
            doc.setdefault("vehicle", {}).update(v)
    rep.project = {"schema": "suspkin.project/1", "schema_version": 1, "name": car,
                   "corners": {"front": f"{stem}_front.yaml", "rear": f"{stem}_rear.yaml"},
                   "vehicle": car_data, "notes": f"Imported from {Path(data.path).name} ({S.SCHEMA})"}
    gc = _ground(data, c, fr)
    if gc:
        rep.project["ground_clearance"] = gc
    _validate(rep, c, data)
    return rep


def _ground(data: WorkbookData, c: _Collect, fr: Mapping[str, Any]) -> dict[str, Any]:
    """The project's ground_clearance block from the Setup rows (``template.write_ground``): every row with X, Y and Z
    in the car's frame (mm), its source the cells. A row with only some of them, or text, is an error naming the
    cells; a row with nothing typed is skipped."""
    from suspkin.ground.spec import DEFAULT_IDS, DEFAULTS, KINDS, slug
    names = {d[0]: d[1] for d in DEFAULTS}
    pts: list[dict[str, Any]] = []
    used: set[str] = set()
    for g in data.ground:
        r = g["row"]
        xs = [None if _blank(v) else v for v in g["xyz"]]
        if all(v is None for v in xs):
            continue
        cells = f"F{r}:H{r}"
        nums = [_num(v) for v in xs]
        if any(n is None for n in nums):
            c.error(f"ground clearance point on row {r}: X, Y and Z must all be numbers, got "
                    f"{', '.join('blank' if v is None else repr(v) for v in xs)}", "Setup", cells,
                    "Type the three coordinates, or clear the row")
            continue
        pid = g["id"]
        name = names.get(pid) or ("" if _blank(g["name"]) else " ".join(str(g["name"]).split()))
        if not name:
            c.error(f"ground clearance point on row {r} has coordinates but no name", "Setup", f"A{r}",
                    "Type its name (for example 'Diffuser trailing edge')")
            continue
        kind = str(g["kind"] or "").strip() or "aero"
        if kind not in KINDS:
            c.error(f"ground clearance point '{name}': kind '{kind}' is not one of {', '.join(KINDS)}", "Setup", f"B{r}",
                    "Choose the kind from the list")
            continue
        if pid not in DEFAULT_IDS:
            base, k = slug(name), 2
            pid = base
            while pid in used or pid in DEFAULT_IDS:
                pid, k = f"{base[:37]}_{k}", k + 1
        used.add(pid)
        mm = _to_mm(fr, np.array(nums, float))
        note = "" if _blank(g["note"]) else str(g["note"]).strip()
        src = f"workbook Setup!{cells}" + (f": {note}" if note else "")
        e: dict[str, Any] = {"id": pid, "name": name, "kind": kind, "xyz": [round(float(x), 6) for x in mm],
                             "source": src}
        rh = "" if _blank(g.get("ride_height")) else str(g["ride_height"]).strip().lower()
        if rh in ("front", "rear"):
            e["ride_height"] = rh
        elif rh:
            c.error(f"ground clearance point '{name}': 'gives the ride height' is '{g['ride_height']}'", "Setup",
                    f"K{r}", "Choose front, rear or leave it blank")
            continue
        elif pid in DEFAULT_IDS and any(d[0] == pid and d[3] for d in DEFAULTS):
            e["ride_height"] = None                  # a default floor point the user took the axle from
        pts.append(e)
    for ax in ("front", "rear"):
        own = [e for e in pts if e.get("ride_height") == ax]
        if len(own) > 1:
            c.error(f"{len(own)} ground clearance points give the {ax} ride height: "
                    + ", ".join(e["name"] for e in own), "Setup", "", "Keep 'front' or 'rear' on one row each")
    return {"points": pts} if pts else {}


def _corner_document(data: WorkbookData, c: _Collect, rep: WorkbookReport, o: S.AxleOptions, ax: str,
                     cc: Mapping[str, Any], fr: Mapping[str, Any], car: str, steer_skip: bool,
                     damper_skip: bool = False) -> dict[str, Any] | None:
    L, Rc = S.LEFT_OF[ax], S.RIGHT_OF[ax]
    block = o.block()
    if block.get("steering", {}).get("type") == "rack":
        block["steering"] = {"type": "rack", "axis": [float(v) + 0.0 for v in fr["R"].T @ np.array([0.0, 1.0, 0.0])]}
    sides = [("L", L, "left")] + ([] if cc["mirrored"] else [("R", Rc, "right")])
    lr, lcell = _setup(data, f"{ax}.loaded_radius")
    out_corners = []
    assumed_keys: dict[str, list[str]] = {}
    for side, cid, sname in sides:
        pts, rows, _ = cc[side]
        pts = dict(pts)
        prov: dict[str, Any] = {"points": {k: {"source": rows[k].note or "Unknown", "sheet_id": rows[k].span(cid)}
                                           for k in pts}}
        need_steer = [k for k in ("TRO", "TRI") if k not in pts]
        if steer_skip and o.topology == "double_wishbone" and need_steer:
            from suspkin.cad.pick.assume import label_for, signature
            M = np.array([1.0, -1.0, 1.0]) if sname == "right" else np.ones(3)
            mm = {k: _to_mm(fr, v) * M for k, v in pts.items()}
            try:
                res = _assume_steering(mm)
            except ValueError as exc:
                c.error(f"the {ax} steering cannot be assumed: {exc}", cid, "", "Give the tie rod (or toe link) "
                                                                                 "points", cid, "TRI")
                return None
            for k in need_steer:
                pts[k] = _from_mm(fr, np.asarray(res[k], float) * M)
            LABEL, NOTE = label_for(o.steering == "rack")
            for k in need_steer:
                prov["points"][k] = {"source": LABEL, "note": NOTE}
            mm_all = {k: _to_mm(fr, v) * M for k, v in pts.items()}
            prov["assumed"] = {"steering": sorted(need_steer), "note": NOTE,
                               "values": {k: [float(x) + 0.0 for x in pts[k]] for k in need_steer},
                               "signature": signature(mm_all, need_steer)}
            assumed_keys[cid] = need_steer
        if damper_skip:
            prov["skipped"] = {"damper": "damper not designed yet: left out of the model (no wheel rate); skipped in "
                                         "the workbook import"}
        blk: dict[str, Any] = {"id": cid, "side": sname, "name": f"{S.CORNER_TITLE[cid]} corner"}
        if cc["mirrored"]:
            blk["symmetric_partner"] = Rc
        blk["topology"] = copy.deepcopy(block)
        order = S.corner_keys(o)
        blk["points"] = {k: [float(v) + 0.0 for v in pts[k]] for k in order if k in pts}
        rmm = _num(lr)
        if rmm is not None:
            blk["wheel"] = {"loaded_radius": float(rmm)}
        blk["provenance"] = prov
        out_corners.append(blk)
        rep.points_mm[cid] = {k: _to_mm(fr, v) for k, v in pts.items()}
    if assumed_keys:
        which = "; ".join(f"{cid} {', '.join(v)}" for cid, v in assumed_keys.items())
        rep.assumed.append(f"{ax} steering not designed: tie rods assumed for zero bump steer at design (by "
                           f"construction, not measured): {which}" if o.steering == "rack" else
                           f"{ax} toe links (fixed, no steering) not designed: assumed for no toe change over bump at "
                           f"design (by construction, not measured): {which}")
    from suspkin.model.hardpoints import SCHEMA as HP_SCHEMA
    return {"schema": HP_SCHEMA, "name": f"{car} {ax} axle",
            "source": f"{Path(data.path).name} (sha256 {data.sha256[:16]}), suspkin hardpoint workbook, imported by "
                      "suspkin.io.workbook",
            "axle": ax,
            "conventions": {"frame": "CAD_AXES", "cad_axes": {"forward": fr["forward"], "up": fr["up"]},
                            "units": fr["units"], "origin": fr["origin_text"],
                            "origin_offset": [float(v) + 0.0 for v in fr["origin"]]},
            "corners": out_corners,
            "provenance": {"importer": "suspkin.io.workbook", "workbook": Path(data.path).name,
                           "sha256": data.sha256, "schema": S.SCHEMA, "made_by": data.version}}


def _axle_corner(data: WorkbookData, c: _Collect, o: S.AxleOptions, ax: str, fr: Mapping[str, Any]) -> dict[str, Any]:
    """The ``suspkin.axle/1`` document of an axle-topology axle (the example's locators and springs, the typed
    points)."""
    sheet = f"{ax.capitalize()} axle"
    pts, rows, miss = _corner_points(data, sheet, o, c, False, False)
    for k in miss:
        pc = rows.get(k)
        c.error(f"{k} is missing", sheet, pc.cell(0, sheet) if pc else "", "Type X, Y and Z", sheet, k)
    ex = S.axle_example(o.topology)
    lr, lcell = _setup(data, f"{ax}.loaded_radius")
    if _num(lr) is None or _num(lr) <= 0:
        c.error(f"the {ax} loaded tyre radius is {'blank' if _blank(lr) else repr(lr)}", "Setup", lcell,
                "Type the wheel centre's height above the ground at ride height, in the workbook's unit")
    doc = {"schema": "suspkin.axle/1", "name": "", "source": f"{Path(data.path).name} (sha256 {data.sha256[:16]}), "
                                                          "suspkin hardpoint workbook",
           "axle": ax,
           "conventions": {"frame": "CAD_AXES", "cad_axes": {"forward": fr["forward"], "up": fr["up"]},
                           "units": fr["units"], "origin": fr["origin_text"],
                           "origin_offset": [float(v) + 0.0 for v in fr["origin"]]},
           "symmetric": bool(ex.get("symmetric", False)), "topology": copy.deepcopy(ex["topology"]),
           "points": {k: [float(v) + 0.0 for v in pts[k]] for k in ex["points"] if k in pts},
           "wheel": {"loaded_radius": float(_num(lr) or 0.0)},
           "provenance": {"points": {k: {"source": rows[k].note or "Unknown", "sheet_id": rows[k].span(sheet)}
                                     for k in pts}, "importer": "suspkin.io.workbook", "sha256": data.sha256}}
    return doc


def _derived(rep: WorkbookReport, fr: Mapping[str, Any]) -> None:
    """The wheelbase from the two left wheel centres (x_F - x_R, reference frame), in both files."""
    f, r = rep.points_mm.get("FL", {}).get("WC"), rep.points_mm.get("RL", {}).get("WC")
    if f is None or r is None:
        return
    for doc in rep.documents.values():
        doc.setdefault("vehicle", {})["wheelbase_mm"] = {
            "value": round(float(f[0] - r[0]), 6), "unit": "mm", "source": "derived",
            "note": "x of the front wheel centre minus x of the rear wheel centre (FL, RL)"}


def _file_vehicle(data: WorkbookData, c: _Collect, opts: Mapping[str, S.AxleOptions]) -> dict[str, dict[str, Any]]:
    """The hardpoint files' vehicle blocks: the category (both) and the front rack travel."""
    out: dict[str, dict[str, Any]] = {"front": {}, "rear": {}}
    cat, ccell = _setup(data, "category")
    if not _blank(cat):
        v = S.value_of(tuple((x, x) for x in S.CATEGORY_CHOICES), cat)
        if v is None:
            c.error(f"the vehicle category is {cat!r}", "Setup", ccell, f"Choose {', '.join(S.CATEGORY_CHOICES)} or "
                                                                        "leave it blank")
        else:
            out["front"]["category"] = out["rear"]["category"] = v
    rt, rcell = _setup(data, "front.max_rack_travel_mm")
    if not _blank(rt):
        n = _num(rt)
        if n is None or n <= 0:
            c.error(f"the front rack travel is {rt!r}", "Setup", rcell, "A number of mm above 0, or blank")
        else:
            out["front"]["max_rack_travel_mm"] = n
    return out


def _car_data(data: WorkbookData, c: _Collect) -> dict[str, Any]:
    """The project's vehicle block from the Car data rows, as the Car data form writes it (``server.cardata``)."""
    veh: dict[str, Any] = {}
    pairs: dict[str, dict[str, Any]] = {}
    for it in S.car_data_items():
        v, cell = _setup(data, it.key)
        if _blank(v):
            continue
        fid = it.extra["field"]
        key, axle = (fid.split(".") + [None])[:2]
        if it.kind == "choice":
            val = S.value_of(tuple((x, x) for x in it.choices), v)
            if val is None:
                c.error(f"{it.label} is {v!r}", "Setup", cell, f"Choose {', '.join(it.choices)} or leave it blank")
                continue
        else:
            val = _num(v)
            if val is None:
                c.error(f"{it.label} is {v!r}, not a number", "Setup", cell, f"Type a number in {it.unit or 'the unit'}"
                                                                              " shown, or leave it blank")
                continue
            if key == "design_travel_mm" and val < 0:
                c.error(f"{it.label} is {val:g}", "Setup", cell, "Must be 0 or more")
                continue
        if it.extra.get("pair"):
            pairs.setdefault(fid, {})[it.extra["pair"]] = (val, cell)
            continue
        if axle is None or key in ("spring_rate_front", "spring_rate_rear"):
            veh[key] = val
        else:
            veh.setdefault(key, {})[axle] = val
    for fid, ends in pairs.items():
        key, axle = fid.split(".")
        if set(ends) != {"bump", "rebound"}:
            have = next(iter(ends.values()))[1]
            c.error(f"the {axle} design travel has only its {next(iter(ends))}", "Setup", have,
                    "Give both bump and rebound, or neither")
            continue
        veh.setdefault(key, {})[axle] = [ends["bump"][0], ends["rebound"][0]]
    # the FS ranges (model.guards: the Checks sheet and the Car data form say the same)
    from suspkin.model.guards import car_data_guards
    for sev, fid, text in car_data_guards(veh):
        cell = _setup(data, f"car.{fid}")[1]
        (c.error if sev == "error" else c.warn)(text, "Setup", cell, "Check the value and its unit (Setup's Unit "
                                                                     "column)")
    return veh


# ------------------------------------------------------------------------------------------------ the checks
def _sheet_checks(data: WorkbookData, c: _Collect, opts: Mapping[str, S.AxleOptions],
                  corners: Mapping[str, Any], fr: Mapping[str, Any]) -> None:
    """The Checks sheet's checks, with its thresholds: units, the corner's side, link lengths, the rocker axis,
    left and right, the track and the wheelbase."""
    from suspkin.cad.link import DEFAULT_CHECKS
    lo_u, hi_u = S.UNIT_SLIP_MM
    sc = fr["scale"]
    for name, rows in data.sheets.items():
        vals = [abs(_num(v)) for pc in rows.values() for v in pc.raw if _num(v) is not None]  # type: ignore[arg-type]
        if vals:
            mx = max(vals) * sc
            if mx < lo_u or mx > hi_u:
                c.error(f"every coordinate on {name} is under {lo_u:g} mm" if mx < lo_u else
                        f"a coordinate on {name} is over {hi_u / 1000:g} m", "Setup", _setup(data, "units")[1],
                        f"Are the numbers in another unit than {fr['units']}? Choose the unit they are in")
    for ax in S.AXLES:
        o = opts[ax]
        if o.is_axle:
            continue
        cc = corners[ax]
        lm = {}
        for side, cid in (("L", S.LEFT_OF[ax]), ("R", S.RIGHT_OF[ax])):
            pts, rows, _ = cc[side]
            sg = 1.0 if side == "L" else -1.0
            mm = {k: _to_mm(fr, v) for k, v in pts.items()}
            lm[side] = mm
            _wrong_side(c, cid, o, mm, rows, sg, fr, exported=side == "L" or not cc["mirrored"])
            for i, j, what, lo, hi in S.link_rows(o):
                if i in pts and j in pts:
                    d = float(np.linalg.norm(pts[i] - pts[j])) * sc
                    if not lo <= d <= hi:
                        c.warn(f"{what.lower()} {i} to {j} is {d / sc:.4g} {fr['units']}, outside the usual "
                               f"{lo / sc:.4g} to {hi / sc:.4g}", cid, rows[j].cell(0, cid),
                               "A point on the wrong part, or another unit?", cid, j)
        tol = S.symmetry_tol_mm()
        far = []
        for k in lm["L"]:
            if k in lm["R"]:
                d = lm["L"][k] - lm["R"][k] * np.array([1.0, -1.0, 1.0])
                if float(np.linalg.norm(d)) > tol:
                    far.append((k, float(np.linalg.norm(d))))
        if far:
            rows = cc["R"][1]
            k0 = far[0][0]
            c.warn(f"left and right differ by more than {tol:g} mm: " + ", ".join(f"{k} {d:.2f} mm" for k, d in far),
                   S.RIGHT_OF[ax], rows[k0].cell(0, S.RIGHT_OF[ax]),
                   "The right side is not the mirror image of the left there: check the points", S.RIGHT_OF[ax], k0)
        wc = lm["L"].get("WC")
        if wc is not None:
            tlo, thi = (float(v) for v in DEFAULT_CHECKS["track_mm"])
            if not tlo <= 2 * wc[1] <= thi:
                rows = cc["L"][1]
                c.warn(f"the {ax} track (2 x wheel centre y) is {2 * wc[1]:.0f} mm, outside the usual {tlo:g} to "
                       f"{thi:g} mm", S.LEFT_OF[ax], rows["WC"].cell(1, S.LEFT_OF[ax]),
                       "Check the wheel centre, or the CAD axes and origin on Setup", S.LEFT_OF[ax], "WC")
    _unit_slip(data, c, opts, corners, fr)
    if not any(opts[a].is_axle for a in S.AXLES):
        f = corners["front"]["L"][0].get("WC")
        r = corners["rear"]["L"][0].get("WC")
        if f is not None and r is not None:
            wb = float(_to_mm(fr, f)[0] - _to_mm(fr, r)[0])
            wlo, whi = (float(v) for v in DEFAULT_CHECKS["wheelbase_mm"])
            if not wlo <= wb <= whi:
                c.warn(f"the wheelbase (front minus rear wheel centre x) is {wb:.0f} mm, outside the usual {wlo:g} to "
                       f"{whi:g} mm", "RL", corners["rear"]["L"][1]["WC"].cell(0, "RL"),
                       "Check the wheel centres, or the CAD axes and origin on Setup", "RL", "WC")


def _guards(data: WorkbookData, c: _Collect, opts: Mapping[str, S.AxleOptions], corners: Mapping[str, Any],
            fr: Mapping[str, Any]) -> None:
    """The plausibility guards (``model.guards``, the Checks sheet's "Static alignment and geometry"): the static
    alignment, the wheel axis, the order of the points, the ground under each corner and left against right."""
    from suspkin.model.guards import axle_guards, corner_guards, ground_guards, left_template
    ground: dict[str, float] = {}
    for ax in S.AXLES:
        o = opts[ax]
        if o.is_axle:
            continue
        cc = corners[ax]
        lr = _num(_setup(data, f"{ax}.loaded_radius")[0])
        tpl = {}
        for side, cid in (("L", S.LEFT_OF[ax]), ("R", S.RIGHT_OF[ax])):
            pts, rows, _ = cc[side]
            if not pts:
                continue
            P = left_template({k: _to_mm(fr, v) for k, v in pts.items()}, side == "R")
            tpl[side] = P
            exported = side == "L" or not cc["mirrored"]
            gs = corner_guards(P, o.topology, o.rod != "none", o.steering,
                               o.rod_attach if o.rod != "none" else None) if exported else []
            for g in gs:
                k = next((x for x in g.keys if x in rows), None)
                (c.error if g.severity == "error" else c.warn)(
                    g.text, cid, rows[k].cell(0, cid) if k else "", "Measure the joint centre the row's 'Where to "
                    "measure' names, never a face or edge", cid, k)
            if lr is not None and "WC" in P:
                ground[cid] = float(P["WC"][2] - lr * fr["scale"])
        if "L" in tpl and "R" in tpl:
            rows = cc["R"][1]
            for g in axle_guards(tpl["L"], tpl["R"]):
                k = g.keys[0]
                R = S.RIGHT_OF[ax]
                (c.error if g.severity == "error" else c.warn)(
                    g.text, R, rows[k].cell(0, R) if k in rows else "", f"Measure the joint centre on both sides "
                    f"({S.LEFT_OF[ax]} and {R}), unless the car is asymmetric by design", R, k)
    for g in ground_guards(ground):
        cid = "FR" if "FL and FR" in g.text else "RR" if "RL and RR" in g.text else "RL"
        rows = data.sheets.get(cid, {})
        (c.error if g.severity == "error" else c.warn)(
            g.text, cid, rows["WC"].cell(2, cid) if "WC" in rows else "", "Check the wheel centre's height (Z in "
            "suspkin's frame) and the loaded radius on Setup", cid, "WC")


def _wrong_side(c: _Collect, cid: str, o: S.AxleOptions, mm: Mapping[str, np.ndarray], rows: Mapping[str, Any],
                sg: float, fr: Mapping[str, Any], exported: bool) -> None:
    """Points on the other side of the centreline. An error on an exported corner when its wheel centre or most of
    its points are there (a corner typed with the other side's sign), an outboard point far over or a chassis point
    across the centreline (a sign slip); a check otherwise (a point on the centreline, or a mirrored corner)."""
    wrong = [k for k, q in mm.items() if q[1] * sg <= 0]
    if not wrong:
        return
    sc, u = fr["scale"], fr["units"]
    inb = S.inboard_keys(o)
    whole = "WC" in wrong or len(wrong) * 2 > len(mm)
    if exported and whole:
        k0 = "WC" if "WC" in wrong else wrong[0]
        c.error(f"{cid} is on the other side of the centreline: {', '.join(wrong)} (y {mm[k0][1] / sc:.1f} {u} for "
                f"{k0})", cid, rows[k0].cell(1, cid), f"Type {cid}'s own coordinates (the "
                f"{'left' if sg > 0 else 'right'} side has y {'above' if sg > 0 else 'below'} 0 in suspkin's frame), or "
                "check the CAD axes and origin on Setup", cid, k0)
        return
    n_inb = sum(1 for k in mm if k in inb)
    across = [k for k in wrong if k in inb and mm[k][1] * sg < 0]
    for k in wrong:
        # an error: an outboard point far over (a sign slip), or a chassis point across the centreline (not on it)
        # while most chassis points are on the corner's side (most of them across: a geometry or frame like that on
        # purpose, a check)
        far = abs(mm[k][1]) > S.WRONG_SIDE_MM if k not in inb else (mm[k][1] * sg < 0 and 2 * len(across) < n_inb)
        msg = f"{k} is on the other side of the centreline (y {mm[k][1] / sc:.1f} {u})"
        if exported and far:
            c.error(msg, cid, rows[k].cell(1, cid), "A sign slip? " + ("Chassis points belong" if k in inb else
                                                                        "An outboard point belongs") +
                    " on the corner's own side", cid, k)
        else:
            c.warn(msg, cid, rows[k].cell(0, cid), "Check the point, or the CAD axes and origin on Setup", cid, k)


def _unit_slip(data: WorkbookData, c: _Collect, opts: Mapping[str, S.AxleOptions], corners: Mapping[str, Any],
               fr: Mapping[str, Any]) -> None:
    """Numbers in another unit than Setup's (inches typed as mm): the track and the wheelbase, or most link lengths,
    are outside the FS ranges and inside them in that other unit."""
    if any(opts[a].is_axle for a in S.AXLES):
        return
    wc = {ax: corners[ax]["L"][0].get("WC") for ax in S.AXLES}
    wcm = {ax: None if v is None else _to_mm(fr, v) for ax, v in wc.items()}
    track = 2 * wcm["front"][1] if wcm["front"] is not None else (2 * wcm["rear"][1] if wcm["rear"] is not None
                                                                   else None)
    wb = float(wcm["front"][0] - wcm["rear"][0]) if all(v is not None for v in wcm.values()) else None
    links = []
    for ax in S.AXLES:
        pts = corners[ax]["L"][0]
        for i, j, _w, lo, hi in S.link_rows(opts[ax]):
            if i in pts and j in pts:
                links.append((float(np.linalg.norm(pts[i] - pts[j])) * fr["scale"], lo, hi))
    u = S.unit_guess(fr["units"], track, wb, links)
    if u is not None:
        c.error(f"the numbers look like {S.UNIT_WORDS[u]}, not {S.UNIT_WORDS[fr['units']]}: the track"
                + (f" ({track:.0f} mm) and the wheelbase ({wb:.0f} mm)" if wb is not None else
                   f" ({track:.0f} mm)" if track is not None else " and most link lengths")
                + " are outside the usual FS ranges and fit them in " + S.UNIT_WORDS[u], "Setup",
                _setup(data, "units")[1], f"Choose {u} on Setup if that is the unit of the numbers")


def _validate(rep: WorkbookReport, c: _Collect, data: WorkbookData) -> None:
    """The documents load, the corners pass the s06 input checks and the project is valid."""
    from suspkin.app.project import validate_project
    from suspkin.model.hardpoints import HardpointError, load_hardpoints_dict
    for ax, doc in rep.documents.items():
        if doc.get("schema") == "suspkin.axle/1":
            from suspkin.topology.axle import axle_from_dict
            try:
                axle_from_dict(copy.deepcopy(doc), doc["name"])
            except ValueError as exc:
                c.error(f"the {ax} axle does not load: {exc}", f"{ax.capitalize()} axle")
            continue
        try:
            hf = load_hardpoints_dict(copy.deepcopy(doc), doc["name"])
        except HardpointError as exc:
            for i in exc.issues:
                sheet, cell, key = _where(i.message, doc, ax, data)
                c.error(i.message, sheet, cell, "Check this point and the ones it names", sheet or None, key)
            continue
        from suspkin.model.corner import build_corner
        for cid, hp in hf.corners.items():
            if hp.mirrored and any(b.get("symmetric_partner") == cid for b in doc["corners"]):
                continue
            for w in hp.warnings:
                if not w.startswith("plausibility ("):         # _guards said it, with its cell
                    c.warn(f"{cid}: {w}", cid)
            from suspkin.model.guards import bump_steer_guard, design_bump_steer
            bs = bump_steer_guard(design_bump_steer(hf, cid))
            if bs is not None:
                rows = data.sheets.get(cid, {})
                k = next((x for x in bs.keys if x in rows), None)
                (c.error if bs.severity == "error" else c.warn)(
                    f"{cid}: {bs.text}", cid, rows[k].cell(0, cid) if k else "", "Measure the tie rod or toe link's "
                    "joint centres (TRO on the upright, TRI on the chassis or rack)", cid, k)
            try:
                iss = build_corner(hp).input_checks()
            except Exception as exc:  # noqa: BLE001 - the corner does not build: one error naming it
                c.error(f"{cid}: the corner does not build: {exc}", cid, "", "Check its points", cid)
                continue
            for i in iss:
                sheet, cell, key = _where(i.message, doc, ax, data, cid)
                c.error(f"{cid}: {i.message}", sheet or cid, cell, "Check the points it names", cid, key)
    if rep.project is not None:
        for m in validate_project(rep.project, Path(data.path).parent, check_files=False):
            c.error(f"car data: {m}", "Setup")


def _where(msg: str, doc: Mapping[str, Any], ax: str, data: WorkbookData, cid: str | None = None) -> tuple[str, str,
                                                                                                         str | None]:
    """The sheet and cell of the first point a loader message names."""
    corner = cid
    m = re.search(r"corner (FL|FR|RL|RR)", msg)
    if m:
        corner = m.group(1)
    corner = corner or S.LEFT_OF[ax]
    rows = data.sheets.get(corner, {})
    for k in sorted(rows, key=len, reverse=True):
        if re.search(rf"(?<![A-Za-z0-9_]){re.escape(k)}(?![A-Za-z0-9_])", msg):
            return corner, rows[k].cell(0, corner), k
    return corner, "", None


# ------------------------------------------------------------------------------------------------ writing
def dump_yaml(doc: Mapping[str, Any], what: str, source: str) -> str:
    """YAML text with a do-not-edit header."""
    import yaml

    from suspkin.io.xlsx_import import _FlowDumper
    head = (f"# {what}: generated by suspkin.io.workbook from {source} - do not edit by hand.\n"
            "# Regenerate: python -m suspkin import-workbook <workbook.xlsx> --out-dir <folder>\n"
            "# Points are as typed on the workbook (its CAD frame and units, conventions); "
            "docs/hardpoint_workbook.md.\n")
    return head + yaml.dump(dict(doc), Dumper=_FlowDumper, sort_keys=False, allow_unicode=True, width=120)


def write_files(rep: WorkbookReport, out_dir: str | Path, stem: str | None = None,
                overwrite: bool = True) -> dict[str, str]:
    """Write the front and rear files and the project into ``out_dir`` (``<stem>.yaml``, ``<stem>_front.yaml``,
    ``<stem>_rear.yaml``). Only for a report without errors."""
    if not rep.ok or rep.project is None or len(rep.documents) != 2:
        raise WorkbookError("not written: the workbook has errors: " + "; ".join(p.line() for p in rep.errors[:5]))
    from suspkin.app.saving import header
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if stem is None:
        stem = re.sub(r"[^\w.-]+", "_", str(rep.project["name"])).strip("_") or "car"
    files = {"front": out / f"{stem}_front.yaml", "rear": out / f"{stem}_rear.yaml", "project": out / f"{stem}.yaml"}
    if not overwrite:
        exist = [str(f) for f in files.values() if f.exists()]
        if exist:
            raise WorkbookError("already exist: " + ", ".join(exist))
    src = Path(rep.data.path).name if rep.data else "a workbook"
    proj = dict(rep.project)
    proj["corners"] = {"front": files["front"].name, "rear": files["rear"].name}
    import yaml
    for ax in S.AXLES:
        files[ax].write_text(dump_yaml(rep.documents[ax], f"{ax} hardpoints", src), encoding="utf-8")
        rep.written[ax] = str(files[ax])
    files["project"].write_text(header("suspkin project", f"hardpoint workbook {src}")
                                + yaml.safe_dump(proj, sort_keys=False, width=120), encoding="utf-8")
    rep.written["project"] = str(files["project"])
    return dict(rep.written)


def import_workbook(path: str | Path, out_dir: str | Path | None = None, stem: str | None = None,
                    skip: Mapping[str, Any] | None = None) -> WorkbookReport:
    """Read, convert and check a filled workbook; with ``out_dir`` write the files when nothing stops it."""
    rep = workbook_to_documents(read_workbook(path), skip)
    if out_dir is not None and rep.ok:
        write_files(rep, out_dir, stem)
    return rep


__all__ = ["Problem", "WorkbookData", "WorkbookReport", "WorkbookError", "detect_format", "read_workbook",
           "workbook_to_documents", "import_workbook", "write_files", "dump_yaml", "FORMAT_SUSPKIN", "FORMAT_TEAM"]
