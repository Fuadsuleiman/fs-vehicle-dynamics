"""The suspkin hardpoint workbook template (``suspkin.workbook/1``): ``write_workbook(path, front, rear, ...)``.

Sheets: README (how to fill it in, the colour legend), Setup (the car, units, CAD frame and origin, the right-side
switch, each axle's options and the car data of the Car data form), one sheet per corner (FL, FR, RL, RR; an axle
topology has one sheet per axle) with a picture of every point, Checks (live formulas: every needed point filled,
link lengths, left/right symmetry, wrong side, the rocker axis, a likely unit slip, the Setup values), Example (the
generic FS car filled in) and a hidden Lists sheet (the dropdown lists, the CAD frame table, the generation record).

Everything is generated from ``io.workbook.spec`` (the definitions the importer reads with), never kept by hand.
Formulas use Excel 2007 functions only. Input cells are light yellow; the importer reads the Setup values by the
hidden key column E and the corner points by the symbol column B, so inserted rows do not break it.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Sequence

from suspkin.io.workbook import spec as S
from suspkin.model import guards as G

FONT = "Arial"
C_TITLE = "1C2126"
C_TEXT = "33393F"
C_MUTED = "5A646E"
C_ACCENT = "1F5FAF"
F_INPUT = "FFF8C5"          # light yellow: type here
F_HEAD = "EEF0F2"
F_SECTION = "F3F5F7"
BORDER = "C9CED4"
#: status colours (fill, text): ok, check, error, not needed
SEV = {0: ("E3F1E4", "2E7D32"), 1: ("FFE7C2", "8A5A00"), 2: ("FBE0E0", "B71C1C"), 3: ("F3F5F7", "5A646E")}
FIRST = 7                   # first point row of a corner sheet
CHECK_FIRST = 6             # first check row


class _Styles:
    def __init__(self) -> None:
        from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
        thin = Side(style="thin", color=BORDER)
        self.border = Border(left=thin, right=thin, top=thin, bottom=thin)
        self.font = Font(name=FONT, size=10, color=C_TEXT)
        self.bold = Font(name=FONT, size=10, bold=True, color=C_TITLE)
        self.title = Font(name=FONT, size=15, bold=True, color=C_TITLE)
        self.sub = Font(name=FONT, size=10, color=C_MUTED)
        self.accent = Font(name=FONT, size=10, bold=True, color=C_ACCENT)
        self.code = Font(name=FONT, size=10, bold=True, color=C_TITLE)
        self.input = PatternFill("solid", start_color=F_INPUT, end_color=F_INPUT)
        self.head = PatternFill("solid", start_color=F_HEAD, end_color=F_HEAD)
        self.section = PatternFill("solid", start_color=F_SECTION, end_color=F_SECTION)
        self.wrap = Alignment(wrap_text=True, vertical="top")
        self.top = Alignment(vertical="top")
        self.centre = Alignment(horizontal="center", vertical="top")
        self.Font, self.PatternFill, self.Alignment = Font, PatternFill, Alignment


def _name(key: str) -> str:
    """The defined name of a Setup row (``sk_front_rod``)."""
    return "sk_" + key.replace(".", "_")


def _lname(key: str) -> str:
    """The defined name of a dropdown's list (``sk_list_front_rod``)."""
    return "sk_list_" + key.replace(".", "_")


def _vname(key: str) -> str:
    """The defined name of a choice row's value (``sk_v_front_rod``)."""
    return "sk_v_" + key.replace(".", "_")


class _Book:
    """The workbook being written."""

    def __init__(self, front: S.AxleOptions, rear: S.AxleOptions, units: str, forward: str, up: str, mirror: bool,
                 origin: Sequence[float]) -> None:
        from openpyxl import Workbook
        self.wb = Workbook()
        self.st = _Styles()
        self.opts = {"front": front, "rear": rear}
        self.units, self.forward, self.up, self.mirror = units, forward, up, mirror
        self.origin = [float(v) for v in origin]
        self.items = S.setup_items(front, rear, units, forward, up, mirror)
        self.setup_row: dict[str, int] = {}
        self.lists: dict[str, str] = {}          # list key -> 'Lists'!$A$2:$A$4
        self.sheets: dict[str, dict[str, Any]] = {}   # corner or axle sheet -> {rows: {key: row}, last, axle, side}
        self.check_sev: list[str] = []

    # ------------------------------------------------------------------------------------------- helpers
    def define(self, name: str, ref: str) -> None:
        from openpyxl.workbook.defined_name import DefinedName
        self.wb.defined_names[name] = DefinedName(name, attr_text=ref)

    def cell(self, ws: Any, ref: str, value: Any = None, font: Any = None, fill: Any = None, align: Any = None,
             border: bool = False, fmt: str | None = None) -> Any:
        c = ws[ref]
        if value is not None:
            c.value = value
        c.font = font or self.st.font
        if fill is not None:
            c.fill = fill
        if align is not None:
            c.alignment = align
        if border:
            c.border = self.st.border
        if fmt:
            c.number_format = fmt
        return c

    def status_format(self, ws: Any, rng: str, sev_col: str, first: int) -> None:
        """Green, amber, red, grey on ``rng`` from the severity column (0 ok, 1 check, 2 error, 3 not needed)."""
        from openpyxl.formatting.rule import FormulaRule
        for code, (fill, text) in SEV.items():
            ws.conditional_formatting.add(rng, FormulaRule(
                formula=[f'AND(${sev_col}{first}<>"",${sev_col}{first}={code})'], stopIfTrue=True,
                fill=self.st.PatternFill("solid", start_color=fill, end_color=fill),
                font=self.st.Font(name=FONT, size=10, bold=code in (1, 2), color=text)))

    # ------------------------------------------------------------------------------------------- Lists
    def write_lists(self) -> None:
        from suspkin import __version__
        ws = self.wb.create_sheet(S.LISTS_SHEET)
        ws.sheet_state = "hidden"
        ws["A1"], ws["B1"] = "schema", S.SCHEMA
        ws["A2"], ws["B2"] = "suspkin", __version__
        ws["A3"], ws["B3"] = "front", json.dumps(S.options_meta(self.opts["front"]))
        ws["A4"], ws["B4"] = "rear", json.dumps(S.options_meta(self.opts["rear"]))
        ws["A5"], ws["B5"] = "note", "Generated by suspkin (python -m suspkin workbook-template); read by " \
                                     "python -m suspkin import-workbook. Do not edit this sheet."
        col = 4
        # one list (labels, values) per choice row, the units with their scale
        from openpyxl.utils import get_column_letter as L
        from suspkin.model.frames import UNITS
        lists: dict[str, tuple[tuple[str, str], ...]] = {"units": tuple((u, str(UNITS[u])) for u in S.UNIT_CHOICES)}
        for it in self.items:
            if it.kind == "choice" and it.key != "units":
                lists[it.key] = S.choices_for(it)
        from suspkin.ground.spec import KINDS
        lists["ground_kind"] = tuple((k, k) for k in KINDS)     # the ground clearance points' kinds (Setup)
        lists["ground_ride_height"] = (("front", "front"), ("rear", "rear"))
        for key, pairs in lists.items():
            a, b = L(col), L(col + 1)
            ws[f"{a}8"], ws[f"{b}8"] = key, "value"
            for i, (lab, val) in enumerate(pairs):
                ws[f"{a}{9 + i}"] = lab
                ws[f"{b}{9 + i}"] = float(val) if key == "units" else val
            end = 9 + len(pairs) - 1
            self.lists[key] = f"'{S.LISTS_SHEET}'!${a}$9:${a}${end}"
            self.define(_lname(key), self.lists[key])          # the dropdowns use the name (Excel 2007)
            self.lists[key + ".values"] = f"'{S.LISTS_SHEET}'!${b}$9:${b}${end}"
            col += 2
        # the CAD frame table: key, R (9), the words of X, Y, Z
        c0 = col + 1
        heads = ["frame", "R11", "R12", "R13", "R21", "R22", "R23", "R31", "R32", "R33", "X", "Y", "Z"]
        for j, h in enumerate(heads):
            ws.cell(8, c0 + j, h)
        rows = S.frame_table()
        for i, (f, u, R, words) in enumerate(rows):
            ws.cell(9 + i, c0, f"{f}|{u}")
            for j, v in enumerate(R):
                ws.cell(9 + i, c0 + 1 + j, v)
            for j, ax in enumerate("XYZ"):
                ws.cell(9 + i, c0 + 10 + j, words[ax])
        end = 9 + len(rows) - 1

        def colref(j: int) -> str:
            return f"'{S.LISTS_SHEET}'!${L(c0 + j)}$9:${L(c0 + j)}${end}"
        self.frame_cols = {h: colref(j) for j, h in enumerate(heads)}
        # the derived values the formulas use
        h0 = c0 + len(heads) + 1
        hl, hv = L(h0), L(h0 + 1)
        derived: list[tuple[str, str]] = [
            ("sk_scale", f"=IFERROR(INDEX({self.lists['units.values']},MATCH(sk_units,{self.lists['units']},0)),1)"),
            ("sk_frame_i", f"=IFERROR(MATCH(sk_forward&\"|\"&sk_up,{self.frame_cols['frame']},0),0)")]
        for h in heads[1:10]:
            derived.append((f"sk_{h}", f"=IF(sk_frame_i>0,INDEX({self.frame_cols[h]},sk_frame_i),0)"))
        for it in self.items:
            if it.kind == "choice" and it.key != "units":
                # the label, or the value itself typed (the importer takes both)
                vals, labs = self.lists[it.key + '.values'], self.lists[it.key]
                derived.append((_vname(it.key), f"=IFERROR(INDEX({vals},MATCH({_name(it.key)},{labs},0)),"
                                                 f"IFERROR(INDEX({vals},MATCH({_name(it.key)},{vals},0)),\"?\"))"))
        for ax in S.AXLES:
            o = self.opts[ax]
            derived.append((f"sk_gen_{ax}", json.dumps(S.options_meta(o))))
        for i, (nm, f) in enumerate(derived):
            ws[f"{hl}{9 + i}"] = nm
            ws[f"{hv}{9 + i}"] = f
            self.define(nm, f"'{S.LISTS_SHEET}'!${hv}${9 + i}")
        for row in ws.iter_rows():
            for c in row:
                c.font = self.st.font

    # ------------------------------------------------------------------------------------------- README
    def write_readme(self) -> None:
        from suspkin import __version__
        ws = self.wb.active
        ws.title = "README"
        st = self.st
        ws.column_dimensions["A"].width = 4
        ws.column_dimensions["B"].width = 26
        ws.column_dimensions["C"].width = 92
        ws.sheet_view.showGridLines = False
        self.cell(ws, "B1", "suspkin hardpoint workbook", st.title)
        f, r = self.opts["front"], self.opts["rear"]
        self.cell(ws, "B2", f"Front: {f.describe()}. Rear: {r.describe()}. Made by suspkin {__version__} for "
                            f"{S.SCHEMA}.", st.sub)
        lines: list[tuple[str, str, Any]] = [
            ("How to fill it in", "", "head"),
            ("1", "Setup: give the car a name, the units your CAD uses, which CAD axis points forward and which up, "
                  "and where suspkin's origin is in your CAD. Check each axle's layout (rod, damper, steering).", None),
            ("2", "FL and RL: type X, Y, Z of every point in yellow, in your CAD's own frame and units, exactly as "
                  "the CAD gives them. The picture beside each symbol shows the point in red, in a front and a side "
                  "view; 'Where to measure' says which centre to take.", None),
            ("Centres", G.MEASURE_CENTRES + ". The Checks sheet's 'Static alignment and geometry' catches most "
                        "slips (a wheel centre typed off tilts the wheel tens of degrees).", "centres"),
            ("3", "FR and RR: leave them empty when Setup says the right side mirrors the left. Otherwise fill them "
                  "too, in the same frame (the right side has the other sign of the lateral coordinate).", None),
            ("4", "Source note: where each number came from (for example 'CAD 2026-10 sphere centre', 'measured on "
                  "the car'). It is kept with every point in the hardpoint files.", None),
            ("5", "Checks: every row should be green before importing. Amber is worth a look; red stops the import.",
             None),
            ("6", "Import: in suspkin, File, Import hardpoint workbook…, or python -m suspkin import-workbook "
                  "THIS.xlsx --out-dir FOLDER. It writes the front and rear hardpoint files and a project with the "
                  "car data.", None),
            ("Colours", "", "head"),
            ("Type here", "Light yellow cells are the only cells to edit.", "input"),
            ("ok", "Green: given and plausible.", 0),
            ("check", "Amber: imported, but look at it (outside the usual range, wrong side, not symmetric).", 1),
            ("error", "Red: missing, a partial row, text in a number cell, a likely unit slip. The import stops "
                      "until it is fixed (a tie rod or toe link not designed yet can be skipped and assumed: in the app, or "
                      "with --skip-steering).", 2),
            ("not needed", "Grey: not needed by this layout, mirrored from the left, or optional and blank.", 3),
            ("Good to know", "", "head"),
            ("Frame", "suspkin works in ISO 8855: x forward, y left, z up, in mm, origin on the ground, on the "
                      "car's centreline, on the front axle line. You never convert anything: the importer does it "
                      "from Setup.", None),
            ("Pictures", "The pictures are generic drawings of a double wishbone corner, not of your car. They are "
                         "drawn for the layout chosen when the workbook was made; Checks says when Setup now names "
                         "another layout (make a new workbook for matching pictures). Where a part's place varies "
                         "between cars (the tie rod or toe link, where the rod attaches, the rocker and the damper) "
                         "the drawn place is only indicative: measure the joint 'Where to measure' names, wherever "
                         "your car has it. Other topologies (MacPherson, "
                         "multilink, trailing arms, axles) have names and 'where to measure' but no pictures.", None),
            ("Points", "The symbols (LF, UBJ, TRO …) are the ones suspkin uses everywhere: docs/hardpoint_format.md "
                       "and docs/TOPOLOGIES.md.", None),
            ("Example", "The Example sheet is the generic FS car of suspkin's examples, filled in, to show the "
                        "expected format. It is not read by the importer.", None),
            ("Do not", "Do not rename the sheets or the symbols, and do not edit the grey or white cells: their "
                       "formulas are the checks. Rows may be inserted for your own notes.", None),
        ]
        row = 4
        for a, b, kind in lines:
            if kind == "head":
                row += 1
                self.cell(ws, f"B{row}", a, st.accent)
            elif kind == "centres":
                fill, text = SEV[2]
                self.cell(ws, f"B{row}", a, st.Font(name=FONT, size=10, bold=True, color=text), align=st.top)
                self.cell(ws, f"C{row}", b, st.Font(name=FONT, size=10, bold=True, color=text), align=st.wrap)
                ws.row_dimensions[row].height = 28
            elif kind == "input":
                self.cell(ws, f"B{row}", a, st.bold, st.input, border=True)
                self.cell(ws, f"C{row}", b, st.font, align=st.wrap)
            elif isinstance(kind, int):
                fill, text = SEV[kind]
                self.cell(ws, f"B{row}", a, st.Font(name=FONT, size=10, bold=True, color=text),
                          st.PatternFill("solid", start_color=fill, end_color=fill), border=True)
                self.cell(ws, f"C{row}", b, st.font, align=st.wrap)
            else:
                self.cell(ws, f"B{row}", a, st.bold, align=st.top)
                self.cell(ws, f"C{row}", b, st.font, align=st.wrap)
                ws.row_dimensions[row].height = 14 * max(1, len(b) // 95 + 1)
            row += 1

    # ------------------------------------------------------------------------------------------- Setup
    def write_setup(self) -> None:
        from openpyxl.worksheet.datavalidation import DataValidation
        st = self.st
        ws = self.wb.create_sheet("Setup")
        ws.sheet_view.showGridLines = False
        for c, w in (("A", 38), ("B", 34), ("C", 8), ("D", 78), ("E", 30)):
            ws.column_dimensions[c].width = w
        ws.column_dimensions["E"].hidden = True
        self.cell(ws, "A1", "Setup", st.title)
        self.cell(ws, "A2", "The car, your CAD's units and frame, each axle's layout and the car data. Yellow: type "
                            "or choose. Every value has its unit; the importer reads them from here.", st.sub)
        for j, h in enumerate(("Item", "Value", "Unit", "Why it matters")):
            self.cell(ws, f"{'ABCD'[j]}4", h, st.bold, st.head, border=True)
        self.cell(ws, "E4", "key (read by the importer)", st.sub)
        row, sec = 5, None
        dv_cache: dict[str, Any] = {}
        num_dv = DataValidation(type="decimal", operator="between", formula1="-1E+12", formula2="1E+12",
                                allow_blank=True, errorStyle="warning", error="Type a number.",
                                errorTitle="A number")
        ws.add_data_validation(num_dv)
        for it in self.items:
            if it.section != sec:
                sec = it.section
                row += 1 if row > 5 else 0
                for c in "ABCD":
                    self.cell(ws, f"{c}{row}", sec if c == "A" else "", st.accent, st.section)
                row += 1
            self.setup_row[it.key] = row
            self.cell(ws, f"A{row}", it.label, st.font, align=st.top)
            v = ws[f"B{row}"]
            if it.kind == "display":
                if it.key.startswith("axes_"):
                    ax = it.key[-1].upper()
                    v.value = (f"=IF(sk_frame_i>0,INDEX({self.frame_cols[ax]},sk_frame_i),"
                               "\"choose two different axes\")")
                else:
                    v.value = it.default
                self.cell(ws, f"B{row}", None, st.bold, align=st.top)
            else:
                if it.default is not None:
                    v.value = it.default
                self.cell(ws, f"B{row}", None, st.code if it.kind == "choice" else st.font, st.input, st.top, True)
                if it.kind == "choice":
                    if it.key not in dv_cache:
                        dv = DataValidation(type="list", formula1="=" + _lname(it.key), allow_blank=True,
                                            error="Choose one of the list.", errorTitle="Choose from the list")
                        ws.add_data_validation(dv)
                        dv_cache[it.key] = dv
                    dv_cache[it.key].add(f"B{row}")
                elif it.kind == "number":
                    num_dv.add(f"B{row}")
                    v.number_format = "General"
            unit = "=sk_units" if it.unit == "@units" else it.unit
            self.cell(ws, f"C{row}", unit or None, st.sub, align=st.top)
            self.cell(ws, f"D{row}", it.why or None, st.sub, align=st.wrap)
            self.cell(ws, f"E{row}", it.key, st.sub)
            if it.why and len(it.why) > 92:
                ws.row_dimensions[row].height = 13.5 * (len(it.why) // 92 + 1)
            self.define(_name(it.key), f"Setup!$B${row}")
            row += 1
        # the picture of suspkin's frame beside the units and frame section
        from openpyxl.drawing.image import Image
        from suspkin.io.workbook.pictures import axes_path
        img = Image(str(axes_path()))
        img.width, img.height = 420, 165
        ws.add_image(img, f"F{self.setup_row['units']}")
        ws.freeze_panes = "A5"
        self.write_ground(ws, ws.max_row + 2)

    def write_ground(self, ws: Any, row: int) -> None:
        """The ground clearance points on Setup (docs/clearance.md): the five defaults with a picture of where each
        is, and three rows for the user's own points. X, Y, Z in the CAD's units and axes, as the corner sheets;
        the importer writes them into the project's ground_clearance block (never into the hardpoints)."""
        from openpyxl.drawing.image import Image
        from openpyxl.worksheet.datavalidation import DataValidation
        from suspkin.ground.spec import DEFAULTS, KINDS
        from suspkin.io.workbook.pictures import ground_picture_path
        st = self.st
        for c, w in (("F", 11), ("G", 11), ("H", 11), ("I", 26), ("J", 44), ("K", 16)):
            ws.column_dimensions[c].width = w
        for c in "ABCDEFGHIJK":
            self.cell(ws, f"{c}{row}", "Ground clearance points (optional)" if c == "A" else "", st.accent, st.section)
        self.ground_first = row
        self.cell(ws, f"A{row + 1}", "Body points whose height above the ground matters: the app checks them against "
                                     "FS Rules 2026 T2.2.1 (30 mm static clearance with the driver), T2.2.2 (aero devices "
                                     "must not touch the track) and T8.2.1 (aero height limits), at static and over the "
                                     "travel limits. X, Y, Z in your CAD's units and axes, like the corner sheets. Leave a "
                                     "row empty when not known. Check your competition's current rules.", st.sub,
                  align=st.wrap)
        ws.merge_cells(f"A{row + 1}:K{row + 1}")
        ws.row_dimensions[row + 1].height = 30
        for j, h in enumerate(("Point", "Kind", "Unit", "Where to measure", "", "X", "Y", "Z", "Source (optional)",
                               "Where it is", "Gives the ride height")):
            if h:
                self.cell(ws, f"{'ABCDEFGHIJK'[j]}{row + 2}", h, st.bold, st.head, border=True)
        num_dv = DataValidation(type="decimal", operator="between", formula1="-1E+12", formula2="1E+12",
                                allow_blank=True, errorStyle="warning", error="Type a number.", errorTitle="A number")
        kind_dv = DataValidation(type="list", formula1="=" + _lname("ground_kind"), allow_blank=True,
                                 error="Choose one of the list.", errorTitle="Choose from the list")
        rh_dv = DataValidation(type="list", formula1="=" + _lname("ground_ride_height"), allow_blank=True,
                               error="Choose front, rear or leave it blank.", errorTitle="Choose from the list")
        ws.add_data_validation(num_dv)
        ws.add_data_validation(kind_dv)
        ws.add_data_validation(rh_dv)
        r = row + 3
        rows = [(pid, name, kind, where, True, rh) for pid, name, kind, rh, where in DEFAULTS]
        rows += [(f"extra{i}", "", "aero", "Your own point: type its name (a diffuser edge, a jacking point, an endplate "
                                           "corner) and choose its kind.", False, None) for i in (1, 2, 3)]
        for pid, name, kind, where, default, rh in rows:
            self.cell(ws, f"K{r}", rh, st.code, st.input, st.top, True)
            rh_dv.add(f"K{r}")
            self.cell(ws, f"A{r}", name or None, st.font if default else st.font, None if default else st.input, st.top,
                      True)
            self.cell(ws, f"B{r}", kind, st.code, None if default else st.input, st.top, True)
            if not default:
                kind_dv.add(f"B{r}")
            self.cell(ws, f"C{r}", "=sk_units", st.sub, align=st.top)
            self.cell(ws, f"D{r}", where, st.sub, align=st.wrap)
            self.cell(ws, f"E{r}", f"ground:{pid}", st.sub)
            for c in "FGH":
                self.cell(ws, f"{c}{r}", None, st.font, st.input, st.top, True)
                num_dv.add(f"{c}{r}")
                ws[f"{c}{r}"].number_format = "General"
            self.cell(ws, f"I{r}", None, st.sub, st.input, st.wrap, True)
            if default:
                img = Image(str(ground_picture_path(pid)))
                img.width, img.height = 300, 107
                ws.add_image(img, f"J{r}")
                ws.row_dimensions[r].height = 81
            else:
                ws.row_dimensions[r].height = 30
            self.setup_row[f"ground:{pid}"] = r
            r += 1

    # ------------------------------------------------------------------------------------------- corner sheets
    def needed_formula(self, key: str, axle: str, right: bool) -> str:
        o = self.opts[axle]
        ax = axle
        if o.is_axle:
            inner = '"yes"'
        elif key == "CP":
            inner = '"optional"'
        elif o.topology == "double_wishbone" and key in ("PO", "PI", "RA1", "RA2"):
            inner = f'IF({_vname(ax + ".rod")}="none","no","yes")'
        elif key in ("RD", "DC") and o.topology != "macpherson":
            inner = f'IF({_vname(ax + ".damper")}="none","no","yes")'
        else:
            inner = '"yes"' if S.needed(key, o) != "no" else '"no"'
        return f'=IF(sk_mirror="Yes","mirrored",{inner})' if right else f"={inner}"

    def write_point_sheet(self, name: str, axle: str, side: str | None, rows: list[S.PointRow], title: str,
                          note: str) -> None:
        from openpyxl.drawing.image import Image
        from openpyxl.worksheet.datavalidation import DataValidation
        st = self.st
        o = self.opts[axle]
        pictures = o.topology == "double_wishbone"
        ws = self.wb.create_sheet(name)
        ws.sheet_view.showGridLines = False
        widths = {"A": 55 if pictures else 16, "B": 8, "C": 24, "D": 40, "E": 11, "F": 11, "G": 11, "H": 26,
                  "I": 30}
        for c, w in widths.items():
            ws.column_dimensions[c].width = w
        for c in "JKLMNOPQ":
            ws.column_dimensions[c].hidden = True
        self.cell(ws, "A1", title, st.title)
        self.cell(ws, "A2", note, st.sub)
        self.cell(ws, "A3", '="X, Y, Z in "&sk_units&", in your CAD frame: forward is CAD "&sk_forward&", up is '
                            'CAD "&sk_up&" (Setup)."', st.bold)
        self.cell(ws, "A4", "Yellow: type here. Status: green ok, amber check, red to fix, grey not needed.", st.sub)
        self.cell(ws, "A5", G.MEASURE_CENTRES + ".", st.Font(name=FONT, size=10, bold=True, color=SEV[2][1]))
        heads = ["Picture", "Symbol", "Name", "Where to measure", "X", "Y", "Z", "Source note", "Status",
                 "needed", "x mm", "y mm", "z mm", "given", "severity", "text", "side ok"]
        for j, h in enumerate(heads):
            self.cell(ws, f"{chr(65 + j)}{FIRST - 1}", h, st.bold, st.head, border=True)
        sg = 1 if side != "right" else -1
        num_dv = DataValidation(type="decimal", operator="between", formula1="-1E+12", formula2="1E+12",
                                allow_blank=True, errorStyle="warning", error="Type a number.", errorTitle="A number")
        ws.add_data_validation(num_dv)
        keyrows = {}
        inboard = S.inboard_keys(o)
        # a chassis point across the centreline while most of the others are on the corner's side: a sign slip
        # (most of them across: a geometry or frame like that on purpose, a check)
        inb_r = [FIRST + i for i, pr in enumerate(rows) if pr.key in inboard]
        n_inb = "+".join(f"IF($N${q}=3,1,0)" for q in inb_r) or "0"
        n_across = "+".join(f"IF($N${q}=3,IF($L${q}*{sg}<0,1,0),0)" for q in inb_r) or "0"     # (no AND: eager)
        for i, pr in enumerate(rows):
            r = FIRST + i
            keyrows[pr.key] = r
            if pictures:
                from suspkin.io.workbook.pictures import picture_path
                lay = o.picture_layout()
                p = picture_path(o.steering, lay, pr.key)
                if p.exists():
                    img = Image(str(p))
                    img.width, img.height = 380, 166
                    ws.add_image(img, f"A{r}")
                else:
                    self.cell(ws, f"A{r}", "Not used by this layout (no picture).", st.sub, align=st.wrap)
                ws.row_dimensions[r].height = 127
            else:
                self.cell(ws, f"A{r}", "No picture for this topology.", st.sub, align=st.wrap)
                ws.row_dimensions[r].height = 42
            self.cell(ws, f"B{r}", pr.key, st.code, align=st.top, border=True)
            self.cell(ws, f"C{r}", pr.name, st.bold, align=st.wrap, border=True)
            self.cell(ws, f"D{r}", pr.where, st.font, align=st.wrap, border=True)
            for c in "EFG":
                self.cell(ws, f"{c}{r}", None, st.font, st.input, st.top, True, "General")
                num_dv.add(f"{c}{r}")
            self.cell(ws, f"H{r}", None, st.font, st.input, st.wrap, True)
            right = side == "right"
            ws[f"J{r}"] = self.needed_formula(pr.key, axle, right)
            ws[f"N{r}"] = f"=COUNT($E{r}:$G{r})"
            ws[f"P{r}"] = f"=COUNTA($E{r}:$G{r})-COUNT($E{r}:$G{r})"
            for c, k in (("K", 1), ("L", 2), ("M", 3)):
                ws[f"{c}{r}"] = (f"=IF($N{r}=3,sk_scale*(sk_R{k}1*($E{r}-sk_origin_x)+sk_R{k}2*($F{r}-sk_origin_y)"
                                 f"+sk_R{k}3*($G{r}-sk_origin_z)),\"\")")
            if side is None:
                ws[f"Q{r}"] = f'=IF($N{r}<3,"",1)'
            else:
                ws[f"Q{r}"] = f'=IF($N{r}<3,"",IF($L{r}*{sg}>0,1,0))'
            # on the other side: an error on an exported corner for an outboard point far over or a chassis point
            # across the centreline (a sign slip); a check for a chassis point on it
            far = (f'AND($J{r}<>"mirrored",$L{r}*{sg}<0,2*({n_across})<({n_inb}))' if pr.key in inboard else
                   f'AND($J{r}<>"mirrored",ABS($L{r})>{S.WRONG_SIDE_MM:g})')
            ws[f"O{r}"] = (f'=IF($P{r}>0,2,IF(AND($N{r}>0,$N{r}<3),2,IF($N{r}=0,IF($J{r}="yes",2,3),'
                           f'IF($J{r}="no",3,IF($Q{r}=0,IF({far},2,1),0)))))')
            ws[f"I{r}"] = (f'=IF($P{r}>0,"error: not a number",IF(AND($N{r}>0,$N{r}<3),"error: fill X, Y and Z",'
                           f'IF($N{r}=0,IF($J{r}="yes","missing",IF($J{r}="optional","optional",'
                           f'IF($J{r}="mirrored","mirrored from the left","not needed"))),'
                           f'IF($J{r}="no","not needed (ignored)",IF($Q{r}=0,IF({far},"error: ","check: ")&"wrong side (y "&'
                           f'ROUND($L{r}/sk_scale,1)&" "&sk_units&")",IF($J{r}="mirrored","ok (symmetry check)",'
                           f'"ok"))))))')
            self.cell(ws, f"I{r}", None, st.font, align=st.wrap, border=True)
            for c in "JKLMNOPQ":
                ws[f"{c}{r}"].font = st.sub
        last = FIRST + len(rows) - 1
        self.status_format(ws, f"I{FIRST}:I{last}", "O", FIRST)
        ws.freeze_panes = f"B{FIRST}"
        ws.page_setup.orientation = "landscape"
        ws.page_setup.fitToWidth = 1
        self.sheets[name] = {"rows": keyrows, "first": FIRST, "last": last, "axle": axle, "side": side}

    def write_points(self) -> None:
        for axle in S.AXLES:
            o = self.opts[axle]
            if o.is_axle:
                nm = f"{axle.capitalize()} axle"
                self.write_point_sheet(nm, axle, None, S.axle_rows(o), f"{axle.capitalize()} axle ({nm})",
                                       f"{o.describe()}: the points of the whole axle, both sides, in your CAD frame.")
                continue
            rows = S.corner_rows(o)
            for c in (S.LEFT_OF[axle], S.RIGHT_OF[axle]):
                side = S.CORNER_SIDE[c]
                pic = (f"Pictures: {S.LAYOUT_LABEL[o.picture_layout()].lower()}, "
                       f"{S.STEERING_LABEL[o.steering][0].lower()}{S.STEERING_LABEL[o.steering][1:]}"
                       if o.topology == "double_wishbone" else "No pictures for this topology")
                if side == "right":
                    note = (f"{o.describe()}. Leave empty when Setup says 'Right side: mirror the left' (Yes). "
                            f"{pic}, drawn as the left corner: the right one is its mirror image.")
                else:
                    note = f"{o.describe()}. {pic}."
                self.write_point_sheet(c, axle, side, rows, f"{S.CORNER_TITLE[c]} corner ({c})", note)

    # ------------------------------------------------------------------------------------------- Checks
    def write_checks(self) -> None:
        from suspkin.cad.link import DEFAULT_CHECKS
        st = self.st
        ws = self.wb.create_sheet("Checks")
        ws.sheet_view.showGridLines = False
        for c, w in (("A", 44), ("B", 10), ("C", 16), ("D", 8), ("E", 34), ("F", 60), ("G", 8), ("H", 8),
                     ("I", 10), ("J", 10)):
            ws.column_dimensions[c].width = w
        for c in "GHIJKLM":
            ws.column_dimensions[c].hidden = True
        self.cell(ws, "A1", "Checks", st.title)
        self.cell(ws, "A2", "Live: they change as you type. The importer runs the same checks and names the sheet "
                            "and cell of each problem.", st.sub)
        self.row = CHECK_FIRST
        self.ws_checks = ws

        def head(text: str) -> None:
            self.row += 1
            for c in "ABCDEF":
                self.cell(ws, f"{c}{self.row}", text if c == "A" else "", st.accent, st.section)
            self.row += 1

        def add(check: str, where: str, value: str | None, unit: str | None, expected: str | None, status: str,
                sev: str) -> None:
            r = self.row
            self.cell(ws, f"A{r}", check, st.font, align=st.top)
            self.cell(ws, f"B{r}", where, st.bold, align=st.top)
            for c, v in (("C", value), ("D", unit), ("E", expected)):
                self.cell(ws, f"{c}{r}", v.replace("§", str(r)) if isinstance(v, str) else v, st.font, align=st.top)
            ws[f"F{r}"] = status.replace("§", str(r))
            ws[f"G{r}"] = sev.replace("§", str(r))
            self.cell(ws, f"F{r}", None, st.font, align=st.wrap, border=True)
            ws[f"G{r}"].font = st.sub
            self.check_sev.append(f"G{r}")
            self.row += 1

        for c in "ABCDEF":
            self.cell(ws, f"{c}5", ("Check", "Where", "Value", "Unit", "Expected", "Status")["ABCDEF".index(c)],
                      st.bold, st.head, border=True)
        # --- Setup
        head("Setup")
        setup_checks: list[tuple[str, str, str]] = [
            ("Car name", 'IF(LEN(TRIM(sk_car_name))>0,"ok","check: give the car a name")',
             'IF(LEN(TRIM(sk_car_name))>0,0,1)'),
            ("Units", f'IF(COUNTIF({self.lists["units"]},sk_units)=1,"ok","error: choose mm, m or in")',
             f'IF(COUNTIF({self.lists["units"]},sk_units)=1,0,2)'),
            ("CAD axes forward and up", 'IF(sk_frame_i>0,"ok","error: choose two different axes (+X ... -Z)")',
             'IF(sk_frame_i>0,0,2)'),
            ("Where your CAD origin is (words)", 'IF(LEN(TRIM(sk_origin_text))>0,"ok","error: describe the origin")',
             'IF(LEN(TRIM(sk_origin_text))>0,0,2)'),
            ("suspkin's origin in your CAD (X, Y, Z)",
             'IF(AND(ISNUMBER(sk_origin_x),ISNUMBER(sk_origin_y),ISNUMBER(sk_origin_z)),"ok",'
             '"error: three numbers (0 when your CAD origin is suspkin\'s)")',
             'IF(AND(ISNUMBER(sk_origin_x),ISNUMBER(sk_origin_y),ISNUMBER(sk_origin_z)),0,2)'),
            ("Right side: mirror the left", 'IF(OR(sk_mirror="Yes",sk_mirror="No"),"ok","error: Yes or No")',
             'IF(OR(sk_mirror="Yes",sk_mirror="No"),0,2)'),
        ]
        for label, f, sev in setup_checks:
            add(label, "Setup", None, None, None, "=" + f, "=" + sev)
        for axle in S.AXLES:
            o = self.opts[axle]
            A = axle.capitalize()
            choice_keys = [it.key for it in self.items if it.axle == axle and it.kind == "choice"
                           and not it.key.startswith("car.")]
            for k in choice_keys:
                lab = next(it.label for it in self.items if it.key == k)
                add(lab, "Setup", None, None, None, f'=IF({_vname(k)}<>"?","ok","error: choose from the list")',
                    f'=IF({_vname(k)}<>"?",0,2)')
            if o.topology == "double_wishbone":
                add(f"{A} damper on the rocker needs a rod", "Setup", None, None, None,
                    f'=IF(AND({_vname(axle + ".damper")}="rocker",{_vname(axle + ".rod")}="none"),'
                    f'"error: choose a rod, or the body the damper acts on","ok")',
                    f'=IF(AND({_vname(axle + ".damper")}="rocker",{_vname(axle + ".rod")}="none"),2,0)')
                gen = (f'AND({_vname(axle + ".rod")}="{o.rod}",OR({_vname(axle + ".rod")}="none",'
                       f'{_vname(axle + ".rod_attach")}="{o.rod_attach or "lower_wishbone"}"),'
                       f'{_vname(axle + ".damper")}="{o.damper}",{_vname(axle + ".steering")}="{o.steering}")')
                add(f"{A} pictures match the layout", "Setup", None, None,
                    S.LAYOUT_LABEL[o.picture_layout()] if o.layout else None,
                    f'=IF({gen},"ok","check: the pictures were drawn for another layout (make a new workbook for '
                    f'matching ones; the rows needed follow Setup)")', f"=IF({gen},0,1)")
            if not o.is_axle:
                L = S.LEFT_OF[axle]
                cp = self._at(L, "CP", "N")
                add(f"{A} loaded tyre radius", "Setup", f"={_name(axle + '.loaded_radius')}", "=sk_units", None,
                    f'=IF(ISNUMBER({_name(axle + ".loaded_radius")}),IF({_name(axle + ".loaded_radius")}>0,"ok",'
                    f'"error: must be above 0"),IF(LEN({_name(axle + ".loaded_radius")}&"")>0,"error: not a number",'
                    f'IF(IFERROR({cp},0)=3,"not needed: CP is given","error: give it (or the contact patch CP on '
                    f'{L})")))',
                    f'=IF(ISNUMBER({_name(axle + ".loaded_radius")}),IF({_name(axle + ".loaded_radius")}>0,0,2),'
                    f'IF(LEN({_name(axle + ".loaded_radius")}&"")>0,2,IF(IFERROR({cp},0)=3,3,2)))')
        # the car data: shares, positive values, the damper position
        for it in self.items:
            if not it.key.startswith("car."):
                continue
            n = _name(it.key)
            fid = it.extra.get("field", "")
            if it.kind == "choice":
                add(it.label, "Setup", None, None, None,
                    f'=IF(LEN({n}&"")=0,"not set",IF({_vname(it.key)}<>"?","ok","error: choose from the list"))',
                    f'=IF(LEN({n}&"")=0,3,IF({_vname(it.key)}<>"?",0,2))')
                continue
            # the FS ranges of model.guards (the importer and the Car data form refuse the same values)
            key = fid.split(".")[0]
            status, sev = '"ok"', "0"
            tests: list[tuple[str, int, str]] = []
            if key in ("spring_rate_front", "spring_rate_rear"):
                e_lo, w_lo, w_hi, e_hi = G.SPRING_N_PER_MM
                hint = (f'IF(AND({n}/1000>={w_lo:g},{n}/1000<={w_hi:g}),": did you mean "&ROUND({n}/1000,3)&" N/mm '
                        f'(the value looks like N/m)?",IF(AND({n}*{G.LBF_IN!r}>={w_lo:g},{n}*{G.LBF_IN!r}<={w_hi:g}),'
                        f'": did you mean "&ROUND({n}*{G.LBF_IN!r},1)&" N/mm (the value looks like lbf/in)?",""))')
                tests = [(f"OR({n}<{e_lo:g},{n}>{e_hi:g})", 2, f'"error: not an FS spring ({w_lo:g} to {w_hi:g} '
                                                               f'N/mm)"&{hint}'),
                         (f"OR({n}<{w_lo:g},{n}>{w_hi:g})", 1, f'"check: unusual for an FS car ({w_lo:g} to {w_hi:g} '
                                                               f'N/mm)"&{hint}')]
            elif key in G.CAR_RANGES:
                lo, hi, unit = G.CAR_RANGES[key]
                u = f" {unit}" if unit else ""
                tip = (' (65 % is 0.65)' if unit == "" else ' (a value in metres?)' if unit == "mm" else "")
                h_lo, h_hi = G.CAR_HARD[key]
                tests = [(f"OR({n}<{h_lo:g},{n}>{h_hi:g})", 2, f'"error: not a car\'s value (FS range {lo:g} to '
                                                            f'{hi:g}{u}){tip}"'),
                         (f"OR({n}<{lo:g},{n}>{hi:g})", 1, f'"check: outside the FS range {lo:g} to {hi:g}{u}"')]
            if key == "damper_compressed_at_design_mm":
                stroke = _name(f"car.damper_stroke_mm.{fid.split('.')[1]}")
                tests.append((f"OR({n}<0,AND(ISNUMBER({stroke}),{n}>{stroke}))", 2,
                              '"error: from 0 to the damper stroke"'))
            elif key == "design_travel_mm":
                tests.append((f"{n}<0", 2, '"error: must be 0 or more"'))
            for test, code, msg in reversed(tests):
                status, sev = f"IF({test},{msg},{status})", f"IF({test},{code},{sev})"
            add(it.label, "Setup", f'=IF(ISNUMBER({n}),{n},"")', it.unit or None,
                f"{G.SPRING_N_PER_MM[1]:g} to {G.SPRING_N_PER_MM[2]:g}" if key.startswith("spring_rate") else
                f"{G.CAR_RANGES[key][0]:g} to {G.CAR_RANGES[key][1]:g}" if key in G.CAR_RANGES else None,
                f'=IF(LEN({n}&"")=0,"not set",IF(NOT(ISNUMBER({n})),"error: not a number",{status}))',
                f'=IF(LEN({n}&"")=0,3,IF(NOT(ISNUMBER({n})),2,{sev}))')
        # --- points
        head("Points filled")
        for name, info in self.sheets.items():
            rng = lambda c: f"'{name}'!${c}${info['first']}:${c}${info['last']}"  # noqa: E731
            needed = f'COUNTIF({rng("J")},"yes")'
            given = f'COUNTIFS({rng("J")},"yes",{rng("N")},3)'
            partial = f'(COUNTIF({rng("N")},1)+COUNTIF({rng("N")},2))'
            text = f'COUNTIF({rng("P")},">0")'
            mirrored = f'COUNTIF({rng("J")},"mirrored")'
            blank = f'COUNTIFS({rng("J")},"yes",{rng("N")},0)'
            add("Every needed point given (X, Y and Z)", name,
                f'=IF({mirrored}>0,"mirrored",{given}&" of "&{needed})', None, None,
                f'=IF({text}>0,"error: "&{text}&" row(s) with text in a number cell",IF(OR({partial}>0,{blank}>0),'
                f'"error: "&IF({partial}>0,{partial}&" partial row(s)","")&IF(AND({partial}>0,{blank}>0),", ","")&'
                f'IF({blank}>0,{blank}&" missing","")&": see the red rows of {name}",'
                f'IF({mirrored}>0,"not needed: mirrored from the left","ok")))',
                f'=IF({text}>0,2,IF(OR({partial}>0,{blank}>0),2,IF({mirrored}>0,3,0)))')
        for name, info in self.sheets.items():
            b = f"'{name}'!$B${info['first']}:$B${info['first'] + 300}"
            n = f'SUMPRODUCT((COUNTIF({b},{b})>1)*({b}<>""))'
            add("Every symbol on one row only", name, f"={n}", None, "0",
                f'=IF({n}=0,"ok","error: "&{n}&" rows share a symbol: keep one row per symbol on {name}")',
                f"=IF({n}=0,0,2)")
        e = "Setup!$E$5:$E$400"
        n = f'SUMPRODUCT((COUNTIF({e},{e})>1)*({e}<>""))'
        add("Every Setup item on one row only", "Setup", f"={n}", None, "0",
            f'=IF({n}=0,"ok","error: "&{n}&" Setup rows share an item: delete the copy")', f"=IF({n}=0,0,2)")
        # --- units and placement
        head("Units and placement")
        lo_u, hi_u = S.UNIT_SLIP_MM
        for name, info in self.sheets.items():
            box = f"'{name}'!$E${info['first']}:$G${info['last']}"
            mx = f"MAX(MAX({box}),-MIN({box}))"
            add("Coordinates in the unit chosen on Setup", name, f'=IF(COUNT({box})=0,"",{mx})', "=sk_units", None,
                f'=IF(COUNT({box})=0,"not given",IF({mx}*sk_scale<{lo_u:g},"error: every coordinate is under '
                f'{lo_u:g} mm: are they in another unit? (Units on Setup)",IF({mx}*sk_scale>{hi_u:g},"error: a '
                f'coordinate is over {hi_u / 1000:g} m: are they in another unit? (Units on Setup)","ok")))',
                f'=IF(COUNT({box})=0,3,IF({mx}*sk_scale<{lo_u:g},2,IF({mx}*sk_scale>{hi_u:g},2,0)))')
        for name, info in self.sheets.items():
            if info["side"] is None:
                continue
            q = f"'{name}'!$Q${info['first']}:$Q${info['last']}"
            o_ = f"'{name}'!$O${info['first']}:$O${info['last']}"
            exported = "TRUE" if info["side"] == "left" else 'sk_mirror<>"Yes"'
            wc = f'IFERROR({self._at(name, "WC", "Q")}=0,FALSE)' if "WC" in info["rows"] else "FALSE"
            bad = f"AND({exported},OR({wc},COUNTIF({q},0)*2>COUNT({q}),COUNTIFS({q},0,{o_},2)>0))"
            add("Points on the corner's own side", name, f"=COUNTIF({q},0)", None, "0",
                f'=IF(COUNTIF({q},0)=0,"ok",IF({bad},"error: "&COUNTIF({q},0)&" point(s) on the other side of the '
                f'centreline (the wheel centre, most points, an outboard point far over or a chassis point across): '
                f'{name} typed with the '
                f'other side\'s sign, or the CAD axes on Setup","check: "&COUNTIF({q},0)&" point(s) on the other side '
                f'of the centreline: see the amber rows of {name}, or the CAD axes on Setup"))',
                f"=IF(COUNTIF({q},0)=0,0,IF({bad},2,1))")
        tlo, thi = (float(v) for v in DEFAULT_CHECKS["track_mm"])
        wlo, whi = (float(v) for v in DEFAULT_CHECKS["wheelbase_mm"])
        for axle in S.AXLES:
            o = self.opts[axle]
            if o.is_axle:
                continue
            L = S.LEFT_OF[axle]
            y = self._at(L, "WC", "L")
            given = f"IFERROR({self._at(L, 'WC', 'N')},0)=3"
            add(f"{axle.capitalize()} track (2 x wheel centre y)", L, f'=IF({given},2*{y}/sk_scale,"")', "=sk_units",
                f"={tlo:g}/sk_scale&\" to \"&{thi:g}/sk_scale",
                f'=IF({given},IF(AND(2*{y}>={tlo:g},2*{y}<={thi:g}),"ok","check: outside the usual FS track: the '
                f'wheel centre, the CAD axes or the origin on Setup?"),"not given")',
                f'=IF({given},IF(AND(2*{y}>={tlo:g},2*{y}<={thi:g}),0,1),3)')
        if not (self.opts["front"].is_axle or self.opts["rear"].is_axle):
            xf, xr = self._at("FL", "WC", "K"), self._at("RL", "WC", "K")
            both = f"AND(IFERROR({self._at('FL', 'WC', 'N')},0)=3,IFERROR({self._at('RL', 'WC', 'N')},0)=3)"
            from suspkin.model.frames import UNITS
            yt = self._at("FL", "WC", "L")
            tt, wt = f"(2*{yt}/sk_scale)", f"(({xf}-{xr})/sk_scale)"

            def fits(sc: str) -> str:
                return (f"AND({tt}*{sc}>={tlo:g},{tt}*{sc}<={thi:g},{wt}*{sc}>={wlo:g},{wt}*{sc}<={whi:g})")
            guess = '"ok"'
            for u in reversed(S.UNIT_CHOICES):
                guess = (f'IF(AND(sk_units<>"{u}",{fits(repr(UNITS[u]))}),"error: the track and the wheelbase fit '
                         f'the FS ranges in {S.UNIT_WORDS[u]}: these look like {S.UNIT_WORDS[u]} (Units on Setup)",'
                         f"{guess})")
            add("The numbers are in the unit chosen (track and wheelbase)", "FL, RL", None, "=sk_units", None,
                f'=IF({both},IF({fits("sk_scale")},"ok",{guess}),"not given")',
                f'=IF({both},IF({fits("sk_scale")},0,IF(LEFT({guess},5)="error",2,0)),3)')
            add("Wheelbase (front minus rear wheel centre x)", "FL, RL", f'=IF({both},({xf}-{xr})/sk_scale,"")',
                "=sk_units", f"={wlo:g}/sk_scale&\" to \"&{whi:g}/sk_scale",
                f'=IF({both},IF(AND({xf}-{xr}>={wlo:g},{xf}-{xr}<={whi:g}),"ok","check: outside the usual FS '
                f'wheelbase: the CAD axes, the origin or the wheel centres?"),"not given")',
                f'=IF({both},IF(AND({xf}-{xr}>={wlo:g},{xf}-{xr}<={whi:g}),0,1),3)')
        # --- link lengths
        head("Link lengths")
        for name, info in self.sheets.items():
            if info["side"] is None:
                continue
            o = self.opts[info["axle"]]
            for i, j, what, lo, hi in S.link_rows(o):
                if i not in info["rows"] or j not in info["rows"]:
                    continue
                d = "+".join(f"({self._at(name, i, c)}-{self._at(name, j, c)})^2" for c in "EFG")
                both = f"AND({self._at(name, i, 'N')}=3,{self._at(name, j, 'N')}=3)"
                unused = f'OR({self._at(name, i, "J")}="no",{self._at(name, j, "J")}="no")'
                r = self.row
                ws[f"H{r}"] = f"=IFERROR({unused},FALSE)"
                ws[f"I{r}"], ws[f"J{r}"] = lo, hi
                add(f"{what} ({i} to {j})", name, f'=IFERROR(IF({both},SQRT({d}),""),"")', "=sk_units",
                    "=ROUND($I§/sk_scale,4)&\" to \"&ROUND($J§/sk_scale,4)",
                    '=IF($C§="",IF($H§,"not used",IF(' + self._at(name, i, "J") + '="mirrored","mirrored",'
                    '"not given")),IF(AND($C§*sk_scale>=$I§,$C§*sk_scale<=$J§),"ok","check: outside the usual '
                    'range: a point on the wrong part, or another unit?"))',
                    '=IF($C§="",3,IF(AND($C§*sk_scale>=$I§,$C§*sk_scale<=$J§),0,1))')
                ws[f"C{r}"].number_format = "0.0###"
                for c in "HIJ":
                    ws[f"{c}{r}"].font = st.sub
        # --- plausibility (model.guards: the same thresholds as the importer)
        self._write_guards(head, add)
        # --- symmetry
        tol = S.symmetry_tol_mm()
        head(f"Left and right (when both are given; more than {tol:g} mm apart is flagged)")
        for axle in S.AXLES:
            if self.opts[axle].is_axle:
                continue
            L, R = S.LEFT_OF[axle], S.RIGHT_OF[axle]
            for key in self.sheets[L]["rows"]:
                both = f"AND({self._at(L, key, 'N')}=3,{self._at(R, key, 'N')}=3)"
                d = (f"SQRT(({self._at(L, key, 'K')}-{self._at(R, key, 'K')})^2+({self._at(L, key, 'L')}+"
                     f"{self._at(R, key, 'L')})^2+({self._at(L, key, 'M')}-{self._at(R, key, 'M')})^2)")
                add(f"{key} left and right", f"{L}, {R}", f'=IFERROR(IF({both},{d}/sk_scale,""),"")', "=sk_units",
                    f"=\"up to \"&ROUND({tol:g}/sk_scale,4)",
                    f'=IF($C§="","not compared",IF($C§*sk_scale<={tol:g},"ok",IF($C§*sk_scale>{G.ASYMMETRY_MM:g},'
                    f'"check: left and right differ by "&ROUND($C§*sk_scale,0)&" mm: one of them was probably '
                    f'measured on a face, not the joint centre (or the car is asymmetric by design)","check: the right '
                    f'side is not the mirror image of the left here")))',
                    f'=IF($C§="",3,IF($C§*sk_scale<={tol:g},0,1))')
                ws[f"C{self.row - 1}"].number_format = "0.0###"
        last = self.row - 1
        self.status_format(ws, f"F{CHECK_FIRST}:F{last}", "G", CHECK_FIRST)
        sev = f"$G${CHECK_FIRST}:$G${last}"
        ws["A3"] = (f'=IF(COUNTIF({sev},2)>0,"Not ready: "&COUNTIF({sev},2)&'
                    f'" check(s) in red to fix before importing, "'
                    f'&COUNTIF({sev},1)&" in amber to look at",IF(COUNTIF({sev},1)>0,"Ready to import, with "&'
                    f'COUNTIF({sev},1)&" check(s) in amber to look at","All checks pass: ready to import"))')
        ws["G3"] = f"=IF(COUNTIF({sev},2)>0,2,IF(COUNTIF({sev},1)>0,1,0))"
        self.cell(ws, "A3", None, st.Font(name=FONT, size=12, bold=True, color=C_TITLE), border=True)
        ws["G3"].font = st.sub
        self.status_format(ws, "A3", "G", 3)
        ws.freeze_panes = "A6"

    def _write_guards(self, head: Any, add: Any) -> None:
        """The Checks sheet's plausibility rows (``model.guards``): static alignment, the wheel axis, the order of the
        points, the rocker axis and the ground. Hidden helpers in columns H to M of each row."""
        ws = self.ws_checks
        head("Static alignment and geometry (from the points: a typing or measuring slip shows here)")

        def V(sheet: str, key: str, ax: str) -> str:
            """A point's coordinate in suspkin's frame, mm, on the left template (a right corner mirrored)."""
            col = {"x": "K", "y": "L", "z": "M"}[ax]
            v = self._at(sheet, key, col)
            return f"(-{v})" if ax == "y" and self.sheets[sheet]["side"] == "right" else v

        def given(sheet: str, *keys: str) -> str:
            return "AND(" + ",".join(f"IFERROR({self._at(sheet, k, 'N')},0)=3" for k in keys) + ")"

        def row(label: str, sheet: str, keys: tuple[str, ...], helpers: dict[str, str], value: str, unit: str | None,
                expected: str | None, tests: list[tuple[str, int, str]], exported: str) -> None:
            r = self.row
            for c, f in helpers.items():
                ws[f"{c}{r}"] = f'=IFERROR({f},"")'
                ws[f"{c}{r}"].font = self.st.sub
            g = given(sheet, *keys)
            status, sev = '"ok"', "0"
            for test, code, msg in reversed(tests):
                status = f"IF({test},{msg},{status})"
                sev = f"IF({test},{code},{sev})"
            add(label, sheet, f'=IFERROR(IF({g},{value},""),"")', unit, expected,
                f'=IF(NOT({exported}),"not checked: mirrored from the left",IF($C§="","not given",{status}))',
                f'=IF(NOT({exported}),3,IF($C§="",3,{sev}))')
            if value.startswith("DEGREES") or "sk_scale" in value:
                ws[f"C{r}"].number_format = "0.0#"

        def deg(x: str) -> str:
            return f'TEXT(${x}§,"0.0")&" deg"'
        for name, info in self.sheets.items():
            if info["side"] is None:
                continue
            o = self.opts[info["axle"]]
            dw = o.topology == "double_wishbone"
            exported = "TRUE" if info["side"] == "left" else 'sk_mirror<>"Yes"'
            have = set(info["rows"])
            # the spin axis a = SP - WC, its sign with a_y >= 0 (outputs.wheel): K the raw a_y, H, I, J the axis
            d = {ax: f"({V(name, 'SP', ax)}-{V(name, 'WC', ax)})" for ax in "xyz"}
            ce, cw = G.CAMBER_DEG
            te, tw = G.TOE_DEG
            for label, value, (hi, warn), what in (
                    ("Static camber (from WC and SP)", "DEGREES(ATAN2(SQRT($H§^2+$I§^2),-$J§))", (ce, cw), "camber"),
                    ("Static toe, in positive (from WC and SP)", "DEGREES(ATAN2($I§,$H§))", (te, tw), "toe")):
                helpers = {c: f for c, f in (("K", d["y"]), ("H", f"IF($K{self.row}<0,-1,1)*{d['x']}"),
                                             ("I", f"ABS($K{self.row})"), ("J", f"IF($K{self.row}<0,-1,1)*{d['z']}"))}
                row(label, name, ("WC", "SP"), helpers, value.replace("§", str(self.row)), "deg",
                    f"within +-{warn:g} (+-{hi:g} at most)",
                    [(f"ABS($C§)>{hi:g}", 2, f'"error: {what} "&{deg("C")}&" from WC and SP: check WC and SP"'),
                     (f"ABS($C§)>{warn:g}", 1, f'"check: {what} "&{deg("C")}&" from WC and SP, unusual for an FS '
                                              f'car: check WC and SP"')], exported)
            helpers = {"K": d["y"], "H": f"IF($K{self.row}<0,-1,1)*{d['x']}", "I": f"ABS($K{self.row})",
                       "J": f"IF($K{self.row}<0,-1,1)*{d['z']}"}
            row("Spin axis from lateral (WC to SP)", name, ("WC", "SP"), helpers,
                f"DEGREES(ATAN2($I{self.row},SQRT($H{self.row}^2+$J{self.row}^2)))", "deg",
                f"under {G.SPIN_LATERAL_DEG:g}",
                [(f"$C§>{G.SPIN_LATERAL_DEG:g}", 2, f'"error: the spin axis is "&{deg("C")}&" from lateral: check '
                                                    f'WC and SP"')], exported)
            le, lw, hw = G.SPIN_MM
            row("Wheel centre to spin axis point (WC to SP)", name, ("WC", "SP"), {},
                f"SQRT({d['x']}^2+{d['y']}^2+{d['z']}^2)/sk_scale", "=sk_units",
                f"={lw:g}/sk_scale&\" to \"&{hw:g}/sk_scale",
                [(f"$C§*sk_scale<{le:g}", 2, '"error: WC and SP are "&ROUND($C§*sk_scale,1)&" mm apart: the spin '
                                            'axis is undefined; check WC and SP"'),
                 (f"$C§*sk_scale<{lw:g}", 1, '"check: WC and SP are only "&ROUND($C§*sk_scale,1)&" mm apart: take '
                                            'SP 30 to 100 mm inboard"'),
                 (f"$C§*sk_scale>{hw:g}", 1, '"check: SP is far from WC: check SP"')], exported)
            row("Spin axis point inboard of the wheel centre", name, ("WC", "SP"), {},
                f"({V(name, 'WC', 'y')}-{V(name, 'SP', 'y')})/sk_scale", "=sk_units", "above 0",
                [("$C§<=0", 2, '"error: SP is not inboard of WC: check WC and SP"')], exported)
            mac = o.topology == "macpherson"
            upr = [k for k in (("LBJ", "UBJ", "TRO") if dw else ("LBJ", "TRO") if mac else ()) if k in have]
            if upr:
                ys = ",".join(f"IF({given(name, k)},{V(name, k, 'y')},-1E+9)" for k in upr)
                row(f"Wheel centre outboard of {', '.join(upr)}", name, ("WC",), {},
                    f"({V(name, 'WC', 'y')}-MAX({ys}))/sk_scale", "=sk_units", "above 0",
                    [("$C§<=0", 2, f'"error: WC is not outboard of {", ".join(upr)}: check WC, {", ".join(upr)}"')],
                    exported)
                # the upright's envelope: a point far from WC is a unit or sign slip
                env = upr + (["PO"] if dw and o.rod != "none" and o.rod_attach and "PO" in have else [])
                for k in env:
                    row(f"{k} within {G.UPRIGHT_ENVELOPE_MM:g} mm of the wheel centre", name, (k, "WC"), {},
                        "SQRT(" + "+".join(f"({V(name, k, ax)}-{V(name, 'WC', ax)})^2" for ax in "xyz")
                        + ")/sk_scale", "=sk_units", f"=\"up to \"&ROUND({G.UPRIGHT_ENVELOPE_MM:g}/sk_scale,4)",
                        [(f"$C§*sk_scale>{G.UPRIGHT_ENVELOPE_MM:g}", 2,
                          f'"error: {k} is "&ROUND($C§*sk_scale,0)&" mm from WC, outside any upright: a unit or sign '
                          f'slip? Check {k}"')], exported)
            if (dw or mac) and {"TRO", "TRI"} <= have:
                row("Tie rod or toe link: TRO outboard of TRI", name, ("TRO", "TRI"), {},
                    f"({V(name, 'TRO', 'y')}-{V(name, 'TRI', 'y')})/sk_scale", "=sk_units", "above 0",
                    [("$C§<=0", 2, '"error: TRO is not outboard of TRI: swapped, or a slip? Check TRO and TRI"')],
                    exported)
            if not dw:
                continue
            u = {ax: f"({V(name, 'UBJ', ax)}-{V(name, 'LBJ', ax)})" for ax in "xyz"}
            fixed = o.steering == "fixed_toe_link"           # an unsteered axle: out of the range is a check only
            ab = G.ALIGN_ABSURD_DEG
            for label, value, (lo, hi), what in (
                    ("Caster (from LBJ and UBJ)", f"DEGREES(ATAN2({u['z']},-{u['x']}))", G.CASTER_DEG, "caster"),
                    ("KPI (from LBJ and UBJ)", f"DEGREES(ATAN2({u['z']},-{u['y']}))", G.KPI_DEG, "KPI")):
                tests = ([(f"ABS($C§)>{ab:g}", 2, f'"error: {what} "&{deg("C")}&" from LBJ and UBJ: check LBJ and '
                                                  f'UBJ"'),
                          (f"OR($C§<{lo:g},$C§>{hi:g})", 1, f'"check: {what} "&{deg("C")}&" from LBJ and UBJ, '
                                                            f'outside {lo:g} to {hi:g} (an unsteered axle)"')]
                         if fixed else
                         [(f"OR($C§<{lo:g},$C§>{hi:g})", 2, f'"error: {what} "&{deg("C")}&" from LBJ and UBJ: check '
                                                            f'LBJ and UBJ"')])
                row(label, name, ("LBJ", "UBJ"), {}, value, "deg", f"{lo:g} to {hi:g}", tests, exported)
            for f, r_, arm in (("LF", "LR", "lower"), ("UF", "UR", "upper")):
                row(f"{arm.capitalize()} wishbone: front pivot {f} ahead of rear pivot {r_}", name, (f, r_), {},
                    f"({V(name, f, 'x')}-{V(name, r_, 'x')})/sk_scale", "=sk_units",
                    f"=\"over \"&ROUND({G.PIVOT_ORDER_MM:g}/sk_scale,4)",
                    [(f"$C§*sk_scale<{G.PIVOT_ORDER_MM:g}", 2, f'"error: {f} is not ahead of {r_} by '
                                                              f'{G.PIVOT_ORDER_MM:g} mm: swapped or on the wrong part? '
                                                              f'Check {f} and {r_}"')], exported)
            row("Upper ball joint above the lower (UBJ over LBJ)", name, ("LBJ", "UBJ"), {},
                f"({V(name, 'UBJ', 'z')}-{V(name, 'LBJ', 'z')})/sk_scale", "=sk_units", "above 0",
                [("$C§<=0", 2, '"error: UBJ is not above LBJ: check UBJ and LBJ"')], exported)
            for bj, (a_, b_) in (("LBJ", ("LF", "LR")), ("UBJ", ("UF", "UR"))):
                row(f"{bj} outboard of its pivots {a_}, {b_}", name, (bj, a_, b_), {},
                    f"({V(name, bj, 'y')}-MAX({V(name, a_, 'y')},{V(name, b_, 'y')}))/sk_scale", "=sk_units",
                    "above 0", [("$C§<=0", 2, f'"error: {bj} is not outboard of {a_} and {b_}: check them"')],
                    exported)
            ph = G.PIVOT_HEIGHT_MM
            row("Upper wishbone pivots above the lower", name, ("LF", "LR", "UF", "UR"), {},
                f"(({V(name, 'UF', 'z')}+{V(name, 'UR', 'z')})-({V(name, 'LF', 'z')}+{V(name, 'LR', 'z')}))/2/"
                "sk_scale", "=sk_units", f"=\"over \"&ROUND({ph:g}/sk_scale,4)",
                [(f"$C§*sk_scale<-{ph:g}", 2, '"error: UF, UR are below LF, LR: given to the wrong wishbone? Check '
                                             'them"'),
                 (f"$C§*sk_scale<{ph:g}", 1, f'"check: UF, UR are within {ph:g} mm of the height of LF, LR: unusual; '
                                            'check them"')], exported)
            if "RA1" in have:
                re_, rw = G.ROCKER_AXIS_MM
                unused = f'{self._at(name, "RA1", "J")}="no"'
                row("Rocker axis points apart (RA1 to RA2)", name, ("RA1", "RA2"), {},
                    "SQRT(" + "+".join(f"({V(name, 'RA1', ax)}-{V(name, 'RA2', ax)})^2" for ax in "xyz")
                    + ")/sk_scale", "=sk_units", f"=\"over \"&ROUND({rw:g}/sk_scale,4)",
                    [(unused, 3, '"not used"'),
                     (f"$C§*sk_scale<{re_:g}", 2, '"error: RA1 and RA2 are "&ROUND($C§*sk_scale,1)&" mm apart: use '
                                                 'the two bearing mid-planes, as far apart as the rocker allows"'),
                     (f"$C§*sk_scale<{rw:g}", 1, '"check: RA1 and RA2 are only "&ROUND($C§*sk_scale,1)&" mm apart: '
                                                'use the two bearing mid-planes, as far apart as the rocker allows"')],
                    exported)
        # the ground under each corner: WC height minus the loaded radius
        corner_axes = [a for a in S.AXLES if not self.opts[a].is_axle]
        if corner_axes:
            head("Ground under each corner (wheel centre height minus the loaded radius)")

            def ground(cid: str, ax: str) -> str:
                return f"({V(cid, 'WC', 'z')}-{_name(ax + '.loaded_radius')}*sk_scale)"
            lo, hi = G.GROUND_LR_MM
            for ax in corner_axes:
                L, R = S.LEFT_OF[ax], S.RIGHT_OF[ax]
                ok = f"AND(ISNUMBER({_name(ax + '.loaded_radius')}),{given(L, 'WC')},{given(R, 'WC')})"
                add(f"{ax.capitalize()} ground, left against right", f"{L}, {R}",
                    f'=IFERROR(IF({ok},ABS({ground(L, ax)}-{ground(R, ax)})/sk_scale,""),"")', "=sk_units",
                    f"=\"up to \"&ROUND({lo:g}/sk_scale,4)",
                    f'=IF($C§="","not compared",IF($C§*sk_scale>{hi:g},"error: the ground under {L} and {R} differs '
                    f'by "&ROUND($C§*sk_scale,1)&" mm: check the wheel centres\' heights and the loaded radius",'
                    f'IF($C§*sk_scale>{lo:g},"check: the ground under {L} and {R} differs by "&ROUND($C§*sk_scale,1)'
                    f'&" mm","ok")))', f'=IF($C§="",3,IF($C§*sk_scale>{hi:g},2,IF($C§*sk_scale>{lo:g},1,0)))')
            if len(corner_axes) == 2:
                ok = ("AND(ISNUMBER(sk_front_loaded_radius),ISNUMBER(sk_rear_loaded_radius),"
                      f"{given('FL', 'WC')},{given('RL', 'WC')})")
                add("Rake: ground front against rear", "FL, RL",
                    f'=IFERROR(IF({ok},ABS({ground("FL", "front")}-{ground("RL", "rear")})/sk_scale,""),"")',
                    "=sk_units", f"=\"up to \"&ROUND({G.RAKE_MM:g}/sk_scale,4)",
                    f'=IF($C§="","not compared",IF($C§*sk_scale>{G.RAKE_MM:g},"check: the ground under the front and '
                    f'the rear differs by "&ROUND($C§*sk_scale,0)&" mm: check the wheel centres\' heights and the '
                    f'loaded radii","ok"))', f'=IF($C§="",3,IF($C§*sk_scale>{G.RAKE_MM:g},1,0))')

    def _at(self, sheet: str, key: str, col: str) -> str:
        """The value of ``col`` in the row of ``key`` on a point sheet (found by its symbol)."""
        info = self.sheets[sheet]
        f, la = info["first"], info["last"]
        return f"INDEX('{sheet}'!${col}${f}:${col}${la},MATCH(\"{key}\",'{sheet}'!$B${f}:$B${la},0))"

    # ------------------------------------------------------------------------------------------- Example
    def write_example(self) -> None:
        st = self.st
        ws = self.wb.create_sheet("Example")
        ws.sheet_view.showGridLines = False
        for c, w in (("A", 12), ("B", 8), ("C", 30), ("D", 14), ("E", 11), ("F", 11), ("G", 11), ("H", 30),
                     ("I", 14)):
            ws.column_dimensions[c].width = w
        self.cell(ws, "A1", "Example: a filled-in car", st.title)
        ex = example_car(self.opts)
        self.cell(ws, "A2", ex["note"], st.sub)
        self.cell(ws, "A3", "Setup of the example: units mm, CAD forward +X, CAD up +Z, suspkin's origin at 0, 0, 0 of "
                            "the CAD, right side mirrors the left. Not read by the importer.", st.sub)
        r = 5
        for title, rows in ex["corners"]:
            self.cell(ws, f"A{r}", title, st.accent)
            r += 1
            for j, h in enumerate(("Corner", "Symbol", "Name", "", "X", "Y", "Z", "Source note", "Status")):
                self.cell(ws, f"{'ABCDEFGHI'[j]}{r}", h, st.bold, st.head, border=True)
            r += 1
            ok_fill, ok_text = SEV[0]
            for cid, key, name, xyz, src in rows:
                self.cell(ws, f"A{r}", cid, st.font, border=True)
                self.cell(ws, f"B{r}", key, st.code, border=True)
                self.cell(ws, f"C{r}", name, st.font, border=True)
                for c, v in zip("EFG", xyz):
                    self.cell(ws, f"{c}{r}", v, st.font, st.input, border=True, fmt="0.0##")
                self.cell(ws, f"H{r}", src, st.font, st.input, border=True)
                self.cell(ws, f"I{r}", "ok", st.Font(name=FONT, size=10, color=ok_text),
                          st.PatternFill("solid", start_color=ok_fill, end_color=ok_fill), border=True)
                r += 1
            r += 1
        self.cell(ws, f"A{r}", "Car data of the example (Setup)", st.accent)
        r += 1
        for label, value, unit in ex["car"]:
            self.cell(ws, f"A{r}", label, st.font)
            self.cell(ws, f"E{r}", value, st.font, st.input, border=True)
            self.cell(ws, f"F{r}", unit, st.sub)
            r += 1

    def save(self, path: Path) -> Path:
        order = ["README", "Setup"] + list(self.sheets) + ["Checks", "Example", S.LISTS_SHEET]
        self.wb._sheets = [self.wb[n] for n in order]
        self.wb.active = 0
        for ws in self.wb.worksheets:
            ws.sheet_properties.tabColor = {"Setup": C_ACCENT, "Checks": "2E7D32"}.get(ws.title)
            # printed landscape, one page wide
            ws.page_setup.orientation = "landscape"
            ws.sheet_properties.pageSetUpPr.fitToPage = True
            ws.page_setup.fitToWidth, ws.page_setup.fitToHeight = 1, 0
        path.parent.mkdir(parents=True, exist_ok=True)
        self.wb.save(path)
        return path


#: example source notes, by point (generic wording: never a real car's records)
_SOURCES = {"LF": "CAD: bolt axis, mid-lugs", "LR": "CAD: bolt axis, mid-lugs", "UF": "CAD: bolt axis, mid-lugs",
            "UR": "CAD: bolt axis, mid-lugs", "LBJ": "CAD: sphere centre", "UBJ": "CAD: sphere centre",
            "TRO": "CAD: rod-end ball centre", "TRI": "CAD: rack end, rack centred", "WC": "CAD: hub, rim centre "
            "plane", "SP": "CAD: inner bearing centre", "PO": "CAD: rod-end ball centre",
            "PI": "CAD: rod-end ball centre", "RA1": "CAD: bearing mid-plane", "RA2": "CAD: bearing mid-plane",
            "RD": "CAD: eye bolt, mid-eye", "DC": "CAD: eye bolt, mid-eye"}


def example_car(opts: dict[str, S.AxleOptions]) -> dict[str, Any]:
    """The Example sheet's car: the generic FS car (``data/examples/generic_fs_car``) for a double wishbone, the
    topology's own template corner otherwise. Values in mm, ISO 8855 (= CAD +X forward, +Z up)."""
    import yaml

    from suspkin.app.saving import bundled_root
    corners = []
    car: list[tuple[str, Any, str]] = []
    gen = bundled_root() / "examples" / "generic_fs_car"
    for axle in S.AXLES:
        o = opts[axle]
        if o.is_axle:
            doc = S.axle_example(o.topology)
            rows = [(f"{axle} axle", k, nm.name, [float(v) for v in doc["points"][k]], "example geometry")
                    for k, nm in zip(doc["points"], S.axle_rows(o))]
            corners.append((f"{axle.capitalize()} axle: {o.describe()}", rows))
            continue
        cid = S.LEFT_OF[axle]
        if o.topology == "double_wishbone":
            doc = yaml.safe_load((gen / f"{axle}.yaml").read_text(encoding="utf-8"))
            blk = doc["corners"][0]
            ex_opts = S.AxleOptions("double_wishbone", "pushrod", "lower_wishbone", "rocker",
                                    blk["topology"]["steering"]["type"])
            pts = blk["points"]
            veh = doc.get("vehicle") or {}
            if axle == "front":
                car += [("Front loaded tyre radius", float(blk["wheel"]["loaded_radius"]), "mm"),
                        ("Total mass with driver", veh.get("total_mass_kg"), "kg"),
                        ("CG height", veh.get("cg_height_mm"), "mm"),
                        ("Front weight fraction", veh.get("front_weight_fraction"), "-"),
                        ("Front spring rate", veh.get("spring_rate_N_per_mm"), "N/mm"),
                        ("Driven axles", veh.get("drive"), "")]
        else:
            from suspkin.topology import corner_topology
            tpl = corner_topology(o.topology).template()
            ex_opts, pts = o, tpl["points"]
            if o.topology == "multilink" and (o.variant or "five_link") != "five_link":
                from suspkin.app.saving import bundled_root as _b
                d = yaml.safe_load((_b() / "examples" / "multilink_four_link.yaml").read_text(encoding="utf-8"))
                pts = d["corners"][0]["points"]
        rows = [(cid, k, S.plain_name(k, ex_opts), [float(v) for v in pts[k]], _SOURCES.get(k, "CAD"))
                for k in pts]
        corners.append((f"{S.CORNER_TITLE[cid]} ({cid}): {ex_opts.describe()}", rows))
    note = ("The generic FS car of suspkin's examples (made-up geometry, not any team's car), filled in as a user "
            "would: mm, the CAD frame equal to suspkin's.")
    return {"corners": corners, "car": car, "note": note}


def write_workbook(path: str | Path, front: S.AxleOptions | None = None, rear: S.AxleOptions | None = None,
                   units: str = "mm", forward: str = "+X", up: str = "+Z", mirror: bool = True,
                   origin: Sequence[float] = (0.0, 0.0, 0.0)) -> Path:
    """Write the hardpoint workbook template (module docstring). ``front``/``rear`` default to the usual FS axles
    (``spec.default_options``); ``units``, ``forward``, ``up``, ``mirror`` and ``origin`` preset the Setup sheet.
    Raises ``ValueError`` for an option the importer would not accept."""
    p = Path(path)
    if p.suffix.lower() != ".xlsx":
        raise ValueError(f"{p}: the workbook is an .xlsx file")
    front = front or S.default_options("front")
    rear = rear or S.default_options("rear")
    for o in (front, rear):
        if not o.is_axle:
            S.parsed(o)                      # the loader accepts these options
    if units not in S.UNIT_CHOICES:
        raise ValueError(f"units '{units}' unknown; use one of {', '.join(S.UNIT_CHOICES)}")
    if S.axes_words(forward, up) is None:
        raise ValueError(f"CAD axes forward {forward!r}, up {up!r}: use two different codes of "
                         f"{', '.join(S.AXIS_CODES)}")
    b = _Book(front, rear, units, forward, up, mirror, origin)
    b.write_readme()
    b.write_lists()
    b.write_setup()
    ws = b.wb["Setup"]
    for k, v in zip(("origin_x", "origin_y", "origin_z"), b.origin):
        ws[f"B{b.setup_row[k]}"] = v
    b.write_points()
    b.write_checks()
    b.write_example()
    return b.save(p)


__all__ = ["write_workbook", "example_car"]
