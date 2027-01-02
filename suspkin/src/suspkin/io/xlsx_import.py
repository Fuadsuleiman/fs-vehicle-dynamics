"""Import of the team's suspension input spreadsheet (``FS_Car_Suspension_Input.xlsx``) into the suspkin
hardpoint YAML format (``docs/hardpoint_format.md``).

The sheet layout is the one of ULM019 (sheets README, Setup, Hardpoints; front-left IDs F01–F22, rear-left
IDs R01–R21). A future car uses the same sheet with new numbers; the importer checks every row label it
relies on, so a changed layout is reported instead of being read silently (s12 "Fail safely").

Frame conversion (s01 "Transforms into our frame"): the CAD axes named on the Setup sheet ("CAD axis
pointing FORWARD", "... UP") give R = [e_F; e_L; e_U] with e_L = e_U × e_F, the same construction as the
team's ``ulm019_build_vehicle.m``. Our origin, written in CAD coordinates, is

    o_src = e_U (e_U · G)          G = tyre-bottom point F03 (front file) or R03 (rear file),

i.e. x = 0 at the CAD forward-axis zero (the sheet states that Z = 0 is the front axle line), y = 0 on the
CAD centreline (X = 0) and z = 0 on the undeflected tyre bottom of that axle. The YAML keeps the numbers as
typed, with ``frame: CAD_AXES`` and that ``origin_offset``; the loader applies r = R (r_src − o_src).

Static alignment: with ``alignment="setup"`` (default) the spin-axis point SP is rebuilt from the Setup
sheet's static camber and toe, a_L = R_z(δ) R_x(−γ) e_y with δ = −toe (s01 "Euler angle order"), at the
CAD distance |F02 − F01| inboard of WC. That is what the team's Simscape model does (``Upright.aCamber`` and
``aToe`` from the Setup sheet). The CAD spin-axis point is kept as ``extra_points.SP_CAD``. With
``alignment="cad"`` the CAD point F02/R02 is used as SP.

Loaded radius: the ground passes through the CAD tyre-bottom point, so the importer uses R_L = |G − WC|
(the undeflected CAD tyre). The Setup sheet's loaded-radius estimate is recorded as vehicle data only.
"""
from __future__ import annotations

import hashlib
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.model.frames import UNITS, from_reference, rotation_from_axes, to_reference
from suspkin.model.hardpoints import SCHEMA, Issue, link_pairs, load_hardpoints_dict
from suspkin.status import Status

Arr = NDArray[np.float64]

#: Sheet row ID number of each suspkin point key, per axle (Hardpoints sheet, column A).
POINT_ROWS: dict[str, dict[str, int]] = {
    "front": {"WC": 1, "SP": 2, "GROUND": 3, "LF": 4, "LR": 5, "LBJ": 6, "UF": 7, "UR": 8, "UBJ": 9,
              "TRI": 10, "TRO": 11, "RACK_C": 12, "PO": 13, "PI": 14, "RA1": 15, "RA2": 16, "RD": 17, "DC": 18,
              "ARB1": 19, "ARB2": 20, "ARB3": 21, "ARB4": 22},
    "rear": {"WC": 1, "SP": 2, "GROUND": 3, "LF": 4, "LR": 5, "LBJ": 6, "UF": 7, "UR": 8, "UBJ": 9,
             "TRI": 10, "TRO": 11, "PO": 12, "PI": 13, "RA1": 14, "RA2": 15, "RD": 16, "DC": 17,
             "ARB1": 18, "ARB2": 19, "ARB3": 20, "ARB4": 21},
}

#: (Group column, text the Point column must contain), case-insensitive: the layout check.
EXPECTED_LABELS: dict[str, tuple[str, str]] = {
    "WC": ("reference", "wheel centre"), "SP": ("reference", "spin axis"), "GROUND": ("reference", "contact patch"),
    "LF": ("lower wishbone", "front inboard"), "LR": ("lower wishbone", "rear inboard"),
    "LBJ": ("lower wishbone", "outboard"), "UF": ("upper wishbone", "front inboard"),
    "UR": ("upper wishbone", "rear inboard"), "UBJ": ("upper wishbone", "outboard"),
    "TRI": ("", "inboard"), "TRO": ("", "outboard"), "RACK_C": ("steering", "rack centre"),
    "PO": ("push/pullrod", "wishbone end"), "PI": ("push/pullrod", "rocker end"),
    "RA1": ("rocker", "pivot centre"), "RA2": ("rocker", "pivot axis"),
    "RD": ("damper", "rocker end"), "DC": ("damper", "chassis end"),
    "ARB1": ("anti-roll bar", ""), "ARB2": ("anti-roll bar", ""), "ARB3": ("anti-roll bar", ""),
    "ARB4": ("anti-roll bar", ""),
}

ATTACH = {"upper wishbone": "upper_wishbone", "lower wishbone": "lower_wishbone", "upright": "upright"}

#: Setup items copied into the YAML ``vehicle`` block: key -> (Setup item prefix, unit, index or None).
VEHICLE_ITEMS: dict[str, tuple[str, str]] = {
    "c_factor_mm_per_rev": ("Rack travel per steering-wheel revolution", "mm/rev"),
    "max_rack_travel_mm": ("Max rack travel", "mm"),
    "total_mass_kg": ("Total mass with driver", "kg"),
    "corner_weights_kg": ("Corner weights", "kg"),
    "cg_height_mm": ("CG height above ground", "mm"),
    "unsprung_mass_kg": ("Unsprung mass per corner", "kg"),
    "loaded_radius_stated_mm": ("Loaded tyre radius", "mm"),
    "tyre_vertical_stiffness_N_per_mm": ("Tyre vertical stiffness", "N/mm"),
}
AXLE_ITEMS: dict[str, tuple[str, str]] = {
    "spring_rate_N_per_mm": ("{A} spring rate", "N/mm"),
    "spring_preload_mm": ("{A} spring preload", "mm"),
    "damper_travel_mm": ("{A} damper travel from static", "mm"),
    "anti_roll_bar": ("{A} anti-roll bar type", ""),
}


# ---------------------------------------------------------------------------------------------- data classes

@dataclass(frozen=True)
class SheetPoint:
    """One Hardpoints-sheet row: ``xyz`` is None when any of X, Y, Z is blank or not a number."""

    id: str
    corner: str
    group: str
    point: str
    xyz: tuple[float, float, float] | None
    source: str
    notes: str


@dataclass(frozen=True)
class SetupItem:
    """One Setup-sheet row (value as typed: number or text)."""

    section: str
    item: str
    value: Any
    unit: str
    source: str
    notes: str


@dataclass
class SuspensionSheet:
    """The parsed workbook. ``sha256`` identifies the exact input file (s12 "Version stamp")."""

    path: str
    sha256: str
    points: dict[str, SheetPoint]
    setup: list[SetupItem]
    #: IDs given on more than one row (the first row is kept; the import refuses the sheet)
    duplicates: dict[str, list[int]] = field(default_factory=dict)
    #: rows with some of X, Y, Z filled: ID -> the blank or non-numeric columns
    incomplete: dict[str, list[str]] = field(default_factory=dict)

    def item(self, prefix: str) -> SetupItem | None:
        """First Setup row whose Item text starts with ``prefix`` (case-insensitive), as the team MATLAB does."""
        pre = prefix.lower()
        for it in self.setup:
            if it.item.lower().startswith(pre):
                return it
        return None


@dataclass
class ImportReport:
    """Outcome of an import: error-level ``issues`` (with s12 status), ``warnings``, the check values, the
    generated documents and, after ``import_xlsx``, the paths written."""

    issues: list[Issue] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    checks: dict[str, Any] = field(default_factory=dict)
    documents: dict[str, dict[str, Any]] = field(default_factory=dict)
    written: dict[str, str] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        """True when no error-level issue was found."""
        return not self.issues


# ---------------------------------------------------------------------------------------------- reading

def _text(c: Any) -> str:
    return "" if c is None else str(c).strip()


def _num(c: Any) -> float | None:
    if isinstance(c, bool) or c is None:
        return None
    if isinstance(c, (int, float)):
        return float(c) if math.isfinite(float(c)) else None
    try:
        v = float(str(c).strip())
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def read_suspension_sheet(path: str | Path) -> SuspensionSheet:
    """Read the Hardpoints and Setup sheets of the team's input workbook (cell values, not formulas).

    Hardpoints columns: ID, Corner, Group, Point, How-to, X, Y, Z, Source, Notes. Setup columns: Section,
    Item, Value, Unit, Source, Notes. Rows whose ID is not F## / R## (titles, the EX example) are skipped.
    Raises ``FileNotFoundError`` or ``KeyError`` (missing sheet) at this user-facing boundary.
    """

    import openpyxl

    path = Path(path)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    wb = openpyxl.load_workbook(path, data_only=True, read_only=True)
    pts: dict[str, SheetPoint] = {}
    rows_of: dict[str, list[int]] = {}
    incomplete: dict[str, list[str]] = {}
    for n_row, row in enumerate(wb["Hardpoints"].iter_rows(values_only=True), 1):
        row = tuple(row) + (None,) * 11
        pid = _text(row[0])
        if not re.fullmatch(r"[FR]\d\d", pid):
            continue
        rows_of.setdefault(pid, []).append(n_row)
        if pid in pts:
            continue                                     # a duplicate ID: the first row is kept, the import refuses
        xyz = tuple(_num(c) for c in row[5:8])
        blank = [a for a, v in zip("XYZ", xyz) if v is None]
        if blank and len(blank) < 3:
            incomplete[pid] = blank
        pts[pid] = SheetPoint(pid, _text(row[1]), _text(row[2]), _text(row[3]),
                              None if blank else xyz,  # type: ignore[arg-type]
                              _text(row[8]), _text(row[9]))
    setup: list[SetupItem] = []
    section = ""
    for row in wb["Setup"].iter_rows(values_only=True):
        row = tuple(row) + (None,) * 7
        if _text(row[0]) and not _text(row[1]):
            section = _text(row[0])
            continue
        if _text(row[1]) and _text(row[1]) != "Item":
            setup.append(SetupItem(section, _text(row[1]), row[2], _text(row[3]), _text(row[4]), _text(row[5])))
    wb.close()
    return SuspensionSheet(str(path), digest, pts, setup, {k: v for k, v in rows_of.items() if len(v) > 1},
                           incomplete)


# ---------------------------------------------------------------------------------------------- helpers

def _numbers(v: Any) -> list[float] | None:
    """'230 / 230' -> [230, 230]; 61.29 -> [61.29] (the team MATLAB ``nums``)."""
    n = _num(v)
    if n is not None:
        return [n]
    if v is None:
        return None
    parts = [_num(p) for p in str(v).split("/")]
    return None if not parts or any(p is None for p in parts) else parts  # type: ignore[return-value]


#: Setup-sheet units the importer converts to the unit it writes: (sheet unit, written unit) -> factor
UNIT_FACTORS: dict[tuple[str, str], float] = {
    ("m", "mm"): 1000.0, ("cm", "mm"): 10.0, ("in", "mm"): 25.4, ("g", "kg"): 1e-3, ("t", "kg"): 1000.0,
    ("n/m", "n/mm"): 1e-3, ("kn/m", "n/mm"): 1.0, ("kn/mm", "n/mm"): 1000.0, ("m/rev", "mm/rev"): 1000.0,
    ("cm/rev", "mm/rev"): 10.0}


def _unit_key(u: str) -> str:
    return re.sub(r"\s+", "", str(u or "")).lower().replace("°", "deg").replace("per", "/")


def _setup_entry(it: SetupItem | None, unit: str, axle_index: int | None = None,
                 c: "_Collector | None" = None) -> dict[str, Any] | None:
    """A Setup row as a vehicle-block entry in ``unit``. The row's Unit column is honoured: the same unit (or none)
    as written, a known other unit converted (mm from m, cm or in; kg from g; N/mm from N/m ...), any other unit an
    import error (a value is never written in a unit it was not typed in)."""
    if it is None:
        return None
    nums = _numbers(it.value)
    # 'mm / mm' for a 'bump / rebound' pair is one unit per number: the same unit for all
    parts = {_unit_key(p) for p in re.split(r"\s+/\s+", str(it.unit or "")) if p.strip()}
    su = parts.pop() if len(parts) == 1 else _unit_key(it.unit)
    factor = 1.0
    if unit and su and su != _unit_key(unit) and nums is not None:
        f = UNIT_FACTORS.get((su, _unit_key(unit)))
        if f is None:
            if c is not None:
                c.error(f"Setup '{it.item}' is given in '{it.unit}', but the importer needs {unit}: type the value "
                        f"in {unit} or in a unit it converts (s01 units)")
            return None
        factor = f
        if c is not None:
            c.warn(f"Setup '{it.item}': converted from {it.unit} to {unit}")
    if nums is not None:
        nums = [v * factor for v in nums]
    if nums is None:
        value: Any = _text(it.value)
    elif axle_index is not None and len(nums) == 2:
        value = nums[axle_index]
    else:
        value = nums[0] if len(nums) == 1 else nums
    return {"value": value, "unit": unit or it.unit, "source": it.source or "Unknown", "item": it.item,
            "note": it.notes}


def spin_axis_from_alignment(camber_deg: float, toe_deg: float) -> Arr:
    """Outward left-wheel spin axis a_L = R_z(δ) R_x(−γ) e_y, δ = −toe (s01 "Euler angle order"), ISO 8855."""
    g, d = math.radians(camber_deg), -math.radians(toe_deg)
    return np.array([-math.sin(d) * math.cos(g), math.cos(d) * math.cos(g), -math.sin(g)])


def _alignment_of(a: Arr) -> tuple[float, float]:
    """(camber, toe) in deg of an outward left-wheel spin axis (s02 formulas, n = e_z)."""
    return (math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1]))), math.degrees(math.atan2(a[0], a[1])))


class _Collector:
    def __init__(self, report: ImportReport) -> None:
        self.r = report

    def error(self, msg: str, status: Status = Status.INPUT_OUT_OF_RANGE) -> None:
        self.r.issues.append(Issue(status, msg))

    def warn(self, msg: str) -> None:
        self.r.warnings.append(msg)


# ---------------------------------------------------------------------------------------------- conversion

def _frame(sheet: SuspensionSheet, c: _Collector) -> tuple[Arr | None, str, dict[str, str]]:
    units = _text(sheet.item("Units of the coordinates").value if sheet.item("Units of the coordinates") else "")
    if units not in UNITS:
        c.error(f"Setup 'Units of the coordinates' is {units!r}; use one of {sorted(UNITS)} (s06 input check 1)")
    fwd, up = sheet.item("CAD axis pointing FORWARD"), sheet.item("CAD axis pointing UP")
    axes = {"forward": _text(fwd.value) if fwd else "", "up": _text(up.value) if up else ""}
    try:
        R = rotation_from_axes(axes["forward"], axes["up"])
    except ValueError as exc:
        c.error(f"Setup CAD axes: {exc}")
        R = None
    side = sheet.item("Side you measured")
    if side is None or _text(side.value).lower() != "left":
        c.error(f"Setup 'Side you measured' must be Left, got {side.value if side else None!r}")
    return R, units, axes


def _corner_points(sheet: SuspensionSheet, axle: str, c: _Collector) -> tuple[dict[str, Arr], dict[str, Any]]:
    prefix = "F" if axle == "front" else "R"
    pts: dict[str, Arr] = {}
    prov: dict[str, Any] = {}
    for key, num in POINT_ROWS[axle].items():
        sid = f"{prefix}{num:02d}"
        sp = sheet.points.get(sid)
        if sp is None:
            c.error(f"Hardpoints row {sid} ({key}) is missing: the sheet layout changed")
            continue
        if sid in sheet.incomplete:
            c.error(f"Hardpoints row {sid} ({key}) is incomplete: {', '.join(sheet.incomplete[sid])} "
                    f"{'is' if len(sheet.incomplete[sid]) == 1 else 'are'} blank or not a number; fill X, Y and Z "
                    "or leave all three blank")
        grp, txt = EXPECTED_LABELS[key]
        if (grp and grp not in sp.group.lower()) or txt not in sp.point.lower():
            c.error(f"Hardpoints row {sid} is '{sp.group} / {sp.point}', expected '{grp} / ...{txt}...' for {key}: "
                    "the sheet layout changed")
            continue
        prov[key] = {"sheet_id": sid, "group": sp.group, "point": sp.point, "source": sp.source or "Unknown",
                     "note": sp.notes}
        if sp.xyz is not None and sp.source.lower() not in ("estimate", "unknown") and "estimate" in sp.notes.lower():
            c.warn(f"{axle}: {sid} ({key}) has Source '{sp.source}' but its note says it is an estimate: "
                   "check the Source column (s12 input pedigree)")
        if sp.xyz is not None:
            pts[key] = np.array(sp.xyz, dtype=float)
    return pts, prov


def _topology(sheet: SuspensionSheet, axle: str, pts: dict[str, Arr], R: Arr, c: _Collector) -> dict[str, Any]:
    A = axle.capitalize()
    lay = sheet.item(f"{A} layout")
    att = sheet.item(f"{A} push/pullrod attaches to")
    layout = _text(lay.value).lower() if lay else ""
    if layout not in ("pushrod", "pullrod"):
        c.error(f"Setup '{A} layout' is {layout!r}: only Pushrod / Pullrod with a rocker is supported")
    attach = ATTACH.get(_text(att.value).lower() if att else "")
    if attach is None:
        c.error(f"Setup '{A} push/pullrod attaches to' is {att.value if att else None!r}; "
                f"use one of {sorted(ATTACH)}")
    top: dict[str, Any] = {"suspension": "double_wishbone",
                           "rod": {"type": layout or "pushrod", "attach": attach or "upper_wishbone"},
                           "damper": {"attach": "rocker"}}
    if axle == "front":
        if "RACK_C" in pts and "TRI" in pts and np.linalg.norm(pts["TRI"] - pts["RACK_C"]) > 1.0:
            e = pts["TRI"] - pts["RACK_C"]
            e = e / np.linalg.norm(e)
            top["steering"] = {"type": "rack", "axis": [float(v) for v in e]}
        else:
            c.warn("front rack centre (F12) missing or on TRI: rack axis taken along the car's lateral axis")
            top["steering"] = {"type": "rack", "axis": [float(v) for v in R.T @ np.array([0.0, 1.0, 0.0])]}
    else:
        top["steering"] = {"type": "fixed_toe_link"}
    return top


def _arb(sheet: SuspensionSheet, axle: str, pts: dict[str, Arr], c: _Collector) -> dict[str, Arr]:
    """Blank anti-roll-bar rows mean no ARB (sheet rule); a full set is kept as extra points (not modelled)."""
    keys = ["ARB1", "ARB2", "ARB3", "ARB4"]
    have = [k for k in keys if k in pts]
    A = axle.capitalize()
    t = sheet.item(f"{A} anti-roll bar type")
    stated = _text(t.value).lower() if t else ""
    if not have:
        if stated not in ("", "none"):
            c.warn(f"{A} anti-roll bar type is '{t.value}' but its points are blank: imported without an ARB")
        return {}
    if len(have) < 4:
        c.error(f"{A} anti-roll bar: only {have} of {keys} filled; fill all four or leave all blank (no ARB)")
        return {}
    c.warn(f"{A} anti-roll bar points kept as extra_points; the ARB is not modelled by this version")
    names = {"ARB1": "ARB_DROPLINK_ROCKER", "ARB2": "ARB_DROPLINK_LEVER", "ARB3": "ARB_LEVER_BAR",
             "ARB4": "ARB_MOUNT"}
    return {names[k]: pts[k] for k in keys}


def _origin(sheet: SuspensionSheet, axle: str, pts: dict[str, Arr], R: Arr, scale: float,
            c: _Collector) -> tuple[Arr, float | None]:
    """o_src = e_U (e_U·G); returns (o_src, R_L in file units or None)."""
    eU = R[2]
    if "GROUND" in pts and "WC" in pts:
        return eU * float(eU @ pts["GROUND"]), float(np.linalg.norm(pts["GROUND"] - pts["WC"]))
    lr = _numbers(sheet.item("Loaded tyre radius").value) if sheet.item("Loaded tyre radius") else None
    if lr is None or "WC" not in pts:
        c.error(f"{axle}: no tyre-bottom point and no loaded radius on the Setup sheet: ground plane unknown")
        return np.zeros(3), None
    r = lr[0 if axle == "front" or len(lr) == 1 else 1] / scale
    c.warn(f"{axle}: tyre-bottom point blank; ground placed {r:g} below the wheel centre (Setup loaded radius)")
    return eU * (float(eU @ pts["WC"]) - r), r


def _flow(v: Arr) -> list[float]:
    return [float(round(x, 10)) + 0.0 for x in v]


def _corner_doc(sheet: SuspensionSheet, axle: str, R: Arr, units: str, axes: dict[str, str], alignment: str,
                c: _Collector) -> dict[str, Any] | None:
    raw, prov = _corner_points(sheet, axle, c)
    A = axle.capitalize()
    top = _topology(sheet, axle, raw, R, c)
    extra = _arb(sheet, axle, raw, c)
    needed = ["LF", "LR", "UF", "UR", "LBJ", "UBJ", "TRO", "TRI", "WC", "SP", "PO", "PI", "RA1", "RA2", "RD", "DC"]
    # a partly filled row is reported as incomplete (above), not as missing
    missing = [k for k in needed if k not in raw and prov.get(k, {}).get("sheet_id") not in sheet.incomplete]
    if any(k not in raw for k in needed) and not missing:
        return None
    if missing:
        c.error(f"{axle}: points missing on the sheet: "
                f"{[prov.get(k, {}).get('sheet_id', k) + ' (' + k + ')' for k in missing]}")
        return None
    scale = UNITS[units]
    o_src, R_L = _origin(sheet, axle, raw, R, scale, c)
    if R_L is None:
        return None
    ref = to_reference(raw, R, units, o_src)
    a_cad = ref["WC"] - ref["SP"]
    a_cad = a_cad / np.linalg.norm(a_cad) * (1.0 if a_cad[1] >= 0 else -1.0)
    cam_cad, toe_cad = _alignment_of(a_cad)
    cam_it, toe_it = sheet.item(f"{A} static camber"), sheet.item(f"{A} static toe")
    cam_set, toe_set = (_num(cam_it.value) if cam_it else None), (_num(toe_it.value) if toe_it else None)
    points = {k: raw[k] for k in needed}
    if alignment == "setup":
        if cam_set is None or toe_set is None:
            c.error(f"{axle}: alignment='setup' needs the Setup sheet static camber and toe")
            return None
        d = float(np.linalg.norm(ref["SP"] - ref["WC"]))
        sp_ref = ref["WC"] - d * spin_axis_from_alignment(cam_set, toe_set)
        points["SP"] = from_reference({"SP": sp_ref}, R, units, o_src)["SP"]
        extra["SP_CAD"] = raw["SP"]
    for name, cad, stated in (("camber", cam_cad, cam_set), ("toe", toe_cad, toe_set)):
        if stated is not None and abs(cad - stated) > 0.05:
            c.warn(f"{axle}: CAD spin axis ({prov['SP']['sheet_id']}) gives static {name} {cad:+.3f} deg, the Setup "
                   f"sheet states {stated:+.3f} deg; using the {'Setup value' if alignment == 'setup' else 'CAD axis'}")
    if axle == "front" and "RACK_C" in raw:
        extra["RACK_C"] = raw["RACK_C"]
    if "GROUND" in raw:
        extra["CP_CAD"] = raw["GROUND"]
    sym = sheet.item("Is the car left/right symmetric")
    symmetric = sym is not None and _text(sym.value).lower() == "yes"
    if not symmetric:
        c.warn("Setup sheet does not state a symmetric car: only the left corner is imported")
    cid = "FL" if axle == "front" else "RL"
    block: dict[str, Any] = {"id": cid, "side": "left", "name": f"{A}-left corner"}
    if symmetric:
        block["symmetric_partner"] = "FR" if axle == "front" else "RR"
    block["topology"] = top
    block["points"] = {k: _flow(v) for k, v in points.items()}
    if extra:
        block["extra_points"] = {k: _flow(v) for k, v in extra.items()}
    block["wheel"] = {"loaded_radius": float(round(R_L, 10))}
    block["alignment"] = {"camber_deg": cam_set if alignment == "setup" else round(cam_cad, 6),
                          "toe_deg": toe_set if alignment == "setup" else round(toe_cad, 6)}
    block["provenance"] = {"points": prov, "alignment_mode": alignment,
                           "cad_spin_axis": {"camber_deg": round(cam_cad, 6), "toe_deg": round(toe_cad, 6)},
                           "setup_alignment": {"camber_deg": cam_set, "toe_deg": toe_set,
                                               "source": cam_it.source if cam_it else None}}
    doc: dict[str, Any] = {
        "schema": SCHEMA, "name": f"{_vehicle_name(sheet)} {axle} axle",
        "source": f"{Path(sheet.path).name} (sha256 {sheet.sha256[:16]}), imported by suspkin.io.xlsx_import",
        "axle": axle,
        "conventions": {"frame": "CAD_AXES", "cad_axes": axes, "units": units,
                        "origin": f"ground through the {axle} CAD tyre-bottom point "
                                  f"{prov.get('GROUND', {}).get('sheet_id', '?')}, CAD centreline, CAD forward-axis "
                                  "zero (the sheet's front axle line)",
                        "origin_offset": _flow(o_src)},
        "vehicle": _vehicle_block(sheet, axle, c),
        "provenance": {"importer": "suspkin.io.xlsx_import", "workbook": Path(sheet.path).name,
                       "sha256": sheet.sha256, "cad_origin_note": _text(sheet.item("Where is the CAD origin").value)
                       if sheet.item("Where is the CAD origin") else ""},
        "corners": [block],
    }
    return doc


def _vehicle_name(sheet: SuspensionSheet) -> str:
    stem = Path(sheet.path).stem
    return "ULM019" if stem == "FS_Car_Suspension_Input" else stem


def _vehicle_block(sheet: SuspensionSheet, axle: str, c: "_Collector | None" = None) -> dict[str, Any]:
    out: dict[str, Any] = {}
    idx = 0 if axle == "front" else 1
    for key, (prefix, unit) in VEHICLE_ITEMS.items():
        # the vehicle rows are the same for both axles: their unit problems are reported once (front)
        e = _setup_entry(sheet.item(prefix), unit, idx if key in ("unsprung_mass_kg", "loaded_radius_stated_mm")
                         else None, c if axle == "front" else None)
        if e is not None:
            out[key] = e
    for key, (prefix, unit) in AXLE_ITEMS.items():
        e = _setup_entry(sheet.item(prefix.format(A=axle.capitalize())), unit, None, c)
        if e is not None:
            out[key] = e
    return out


def _add_derived(docs: dict[str, dict[str, Any]], R: Arr, units: str) -> None:
    """Wheelbase from the two wheel centres (x_F − x_R, reference frame), written into both files."""
    if not {"front", "rear"} <= set(docs):
        return
    wc = {}
    for ax, d in docs.items():
        conv = d["conventions"]
        wc[ax] = to_reference({"WC": d["corners"][0]["points"]["WC"]}, R, units, conv["origin_offset"])["WC"]
    wb = float(wc["front"][0] - wc["rear"][0])
    for d in docs.values():
        d["vehicle"]["wheelbase_mm"] = {"value": round(wb, 6), "unit": "mm", "source": "derived",
                                        "note": "x of front wheel centre minus x of rear wheel centre (F01, R01)"}


# ---------------------------------------------------------------------------------------------- checks

def _import_checks(doc: dict[str, Any], R: Arr, units: str, c: _Collector) -> dict[str, Any]:
    """s06/s12 import checks on one generated document: it loads; every link length is preserved by the
    frame transform (|L_ref − s·L_src| ≤ 1e-9 mm); the model's s06 input checks pass."""
    from suspkin.model.corner import build_corner

    out: dict[str, Any] = {}
    try:
        hf = load_hardpoints_dict(doc, doc["name"])
    except ValueError as exc:  # HardpointError
        c.error(f"{doc['axle']}: generated document does not load: {exc}")
        return out
    corner = next(iter(hf.corners.values()))
    src = {k: np.asarray(v, float) for k, v in doc["corners"][0]["points"].items()}
    s = UNITS[units]
    errs = {}
    for i, j, what in link_pairs(corner.topology):
        L_src = s * float(np.linalg.norm(src[j] - src[i]))
        L_ref = float(np.linalg.norm(corner.points[j] - corner.points[i]))
        errs[f"{i}-{j}"] = abs(L_ref - L_src)
    out["max_length_error_mm"] = max(errs.values())
    if out["max_length_error_mm"] > 1e-9:
        c.error(f"{doc['axle']}: frame transform changed a link length by {out['max_length_error_mm']:.3e} mm")
    out["wheel_centre_mm"] = [float(v) for v in corner.points["WC"]]
    out["left_positive_y"] = bool(all(v[1] > 0 for v in corner.points.values()))
    if not out["left_positive_y"]:
        c.warn(f"{doc['axle']}: some left-corner points have y <= 0: check the CAD axes on the Setup sheet")
    model = build_corner(corner)
    iss = model.input_checks()
    out["model_input_checks"] = [f"[{i.status.value}] {i.message}" for i in iss] or ["OK"]
    for i in iss:
        c.error(f"{doc['axle']}: {i.message}", i.status)
    out["loader_warnings"] = list(corner.warnings)
    return out


# ---------------------------------------------------------------------------------------------- public API

def sheet_to_documents(sheet: SuspensionSheet, alignment: str = "setup") -> ImportReport:
    """Convert a parsed sheet to hardpoint documents ``{"front": doc, "rear": doc}`` (in ``report.documents``)
    and run the import checks. Never raises for content problems: they are ``report.issues``."""
    if alignment not in ("setup", "cad"):
        raise ValueError("alignment must be 'setup' or 'cad'")
    rep = ImportReport()
    c = _Collector(rep)
    for sid, rows in sorted((getattr(sheet, "duplicates", None) or {}).items()):
        c.error(f"Hardpoints ID {sid} is on {len(rows)} rows ({', '.join(str(r) for r in rows)}): every point needs "
                "its own ID, so the sheet is not imported")
    R, units, axes = _frame(sheet, c)
    if R is None or units not in UNITS:
        return rep
    for axle in ("front", "rear"):
        doc = _corner_doc(sheet, axle, R, units, axes, alignment, c)
        if doc is not None:
            rep.documents[axle] = doc
    _add_derived(rep.documents, R, units)
    if rep.issues:
        return rep
    for axle, doc in rep.documents.items():
        rep.checks[axle] = _import_checks(doc, R, units, c)
        doc["provenance"]["checks"] = rep.checks[axle]
        doc["provenance"]["warnings"] = [w for w in rep.warnings if w.startswith(axle) or "symmetric" in w]
    return rep


class _FlowDumper(yaml.SafeDumper):
    pass


def _repr_list(dumper: yaml.SafeDumper, data: list) -> yaml.Node:
    flow = all(isinstance(v, (int, float)) for v in data) and len(data) <= 4
    return dumper.represent_sequence("tag:yaml.org,2002:seq", data, flow_style=flow)


_FlowDumper.add_representer(list, _repr_list)


def dump_document(doc: Mapping[str, Any]) -> str:
    """YAML text of a generated document, with a do-not-edit header."""
    head = ("# Generated by suspkin.io.xlsx_import - do not edit by hand.\n"
            f"# Source: {doc['provenance']['workbook']} sha256 {doc['provenance']['sha256']}\n"
            "# Regenerate: python -m suspkin import-xlsx <workbook> --out-dir suspkin/data\n"
            "# Points are as typed on the sheet (CAD frame and units); SP is rebuilt from the Setup alignment\n"
            "# when provenance.alignment_mode is 'setup'. See docs/hardpoint_format.md.\n")
    return head + yaml.dump(dict(doc), Dumper=_FlowDumper, sort_keys=False, allow_unicode=True, width=120)


def import_xlsx(path: str | Path, out_dir: str | Path | None = None, stem: str = "ulm019",
                alignment: str = "setup") -> ImportReport:
    """Read the workbook, convert, check, and write ``<out_dir>/<stem>_front.yaml`` and ``_rear.yaml``.

    Files are written only when every check passes (``report.ok``); otherwise the report lists the issues
    and nothing is written. ``out_dir`` None converts and checks without writing.
    """
    rep = sheet_to_documents(read_suspension_sheet(path), alignment)
    if not rep.ok or out_dir is None:
        return rep
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for axle, doc in rep.documents.items():
        f = out / f"{stem}_{axle}.yaml"
        f.write_text(dump_document(doc), encoding="utf-8")
        rep.written[axle] = str(f)
    return rep
