"""Garage setup sheet of a named alignment setup: a PDF and a workbook a mechanic reads at the car (docs/alignment.md
"Setup sheet").

Per corner: camber, toe, caster, ride height (change from the CAD), the shim stack, the tie-rod or toe-link turns, the
push or pullrod turns, the caster spacers when the axle has them, and the axle's spring and anti-roll bar. Every value
is computed by the engine for that setup (``suspkin.alignment``) from the car's CAD geometry with the session's point
edits. Drawn with the design report's machinery (``app.report``: fonts, the A4 layout, the workbook writer).
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Mapping, Sequence

from suspkin.alignment.adjust import AlignmentError, adjust_corner, corner_readouts, garage_text, per_turn
from suspkin.alignment.apply import active_setup, asymmetry, left_corner, settings_text, unlinked_right
from suspkin.alignment.schema import CORNER_AXLE, axle_adjusters, corner_settings, linked
from suspkin.app.report import ReportError, _fonts, _need, _t, report_paths

CORNERS = ("FL", "FR", "RL", "RR")
CORNER_LABEL = {"FL": "Front left", "FR": "Front right", "RL": "Rear left", "RR": "Rear right"}


def _n(v: Any, nd: int = 2, sign: bool = False) -> str:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return "-"
    s = f"{f:+.{nd}f}" if sign else f"{f:.{nd}f}"
    if float(s) == 0:
        s = s.replace("-", "").replace("+", "")
    return s.replace("-", "−")


def _arb(sim: Any, s: Any, axle: str) -> tuple[str, str]:
    """(anti-roll bar setting, where it comes from): the Simulation setup's bar rate when that setup is for this car,
    else the hardpoint file's bar."""
    try:
        if sim is not None and sim.raw is not None:
            st = sim.setup()
            same = sim._key(*st.car_key_files) == sim._key(s.project.corners["front"], s.project.corners["rear"])
            if same:
                v = st.get(f"arb.{axle}.at_bar_Nm_per_deg")
                if v is not None:
                    return f"{float(v):.1f} Nm/deg at the bar", "Simulation setup"
                return "none", "Simulation setup"
    except Exception:  # noqa: BLE001 - the sheet says the bar is not known
        pass
    from suspkin.arb.model import arb_from_file
    try:
        spec = arb_from_file(s.files[axle])
    except Exception:  # noqa: BLE001
        spec = None
    return ("as in the hardpoint file", "hardpoint file") if spec is not None else ("not set", "")


def sheet_data(s: Any, setup: str | None = None, sim: Any = None) -> dict[str, Any]:
    """Everything the sheet shows, as plain data."""
    from suspkin import __version__
    if s.project is None:
        raise ReportError("no car is open")
    name, st = active_setup(s.alignment, setup)
    if name not in (s.alignment.get("setups") or {}) and name != "baseline":
        raise ReportError(f"no alignment setup named '{name}'")
    corners: dict[str, Any] = {}
    axles: dict[str, Any] = {}
    for ax in ("front", "rear"):
        adj = axle_adjusters(s.alignment, ax)
        hp = left_corner(s.cad_file(ax))
        try:
            base = corner_readouts(hp, base=hp)
        except AlignmentError as exc:
            raise ReportError(f"{ax} axle: {exc}") from None
        k = s.spring_rate(ax)
        arb, arb_src = _arb(sim, s, ax)
        axles[ax] = {"spring": "not set" if k is None else f"{k:g} N/mm", "arb": arb, "arb_source": arb_src,
                     "shim_mm": adj["camber_shim"]["shim_mm"], "stack_mm": adj["camber_shim"].get("stack_mm"),
                     "toe_pitch_mm": per_turn(adj["toe_link"]), "rod_pitch_mm": per_turn(adj["rod"]),
                     "toe_thread": adj["toe_link"].get("thread", "single"), "rod_thread": adj["rod"].get("thread", "single"),
                     "caster": adj["caster"], "toe_link": "tie rod" if hp.topology.steering == "rack" else "toe link",
                     "rod": getattr(hp.topology.rod, "kind", None)}
        for c in [c for c in CORNERS if CORNER_AXLE[c] == ax]:
            sett = corner_settings(st, c)
            try:
                ro = adjust_corner(hp, adj, sett).readouts if any(abs(v) > 1e-12 for v in sett.values()) else base
            except AlignmentError as exc:
                raise ReportError(f"{c}: {exc}") from None
            corners[c] = {"settings": sett, "linked": linked(st, c), "readouts": ro, "baseline": base,
                          "garage": {key: garage_text(key, v, adj) for key, v in sett.items()
                                     if key != "caster_mm" or adj["caster"]}}
    return {"name": s.project.name, "setup": name, "note": str(st.get("note") or ""), "label": settings_text(st),
            "created": time.strftime("%Y-%m-%d %H:%M"), "version": __version__, "corners": corners, "axles": axles,
            "unlinked_right": unlinked_right(st), "edited": any(s.edits.values()),
            "asymmetry": asymmetry(st)["text"],
            "frame": "angles relative to the body; toe in positive; camber top outboard positive; ride height: the "
                     "body's change from the CAD at that corner, up positive"}


ROWS: list[tuple[str, str, str, int]] = [
    ("Camber", "camber_deg", "deg", 2), ("Toe (in positive)", "toe_deg", "deg", 2), ("Caster", "caster_deg", "deg", 2),
    ("Ride height change", "ride_height_mm", "mm", 1)]


def _rows(data: Mapping[str, Any]) -> tuple[list[list[str]], list[list[str]]]:
    """(values per corner, settings per corner) as text rows (label, FL, FR, RL, RR)."""
    c = data["corners"]
    vals = [[lab] + [_n(c[k]["readouts"].get(key), nd, sign=key == "ride_height_mm") + f" {u}" for k in CORNERS]
            for lab, key, u, nd in ROWS]
    sett = [["Camber shims"] + [c[k]["garage"]["camber_shim_mm"] for k in CORNERS],
            ["Tie rod / toe link"] + [c[k]["garage"]["toe_turns"] for k in CORNERS]]
    if any(data["axles"][ax]["rod"] for ax in ("front", "rear")):
        sett.append(["Push or pullrod"] + [c[k]["garage"]["rod_turns"] if data["axles"][CORNER_AXLE[k]]["rod"]
                                           else "no rod" for k in CORNERS])
    if any(data["axles"][ax]["caster"] for ax in ("front", "rear")):
        sett.append(["Caster spacers"] + [c[k]["garage"].get("caster_mm", "none") for k in CORNERS])
    sett.append(["Spring"] + [data["axles"][CORNER_AXLE[k]]["spring"] for k in CORNERS])
    sett.append(["Anti-roll bar"] + [data["axles"][CORNER_AXLE[k]]["arb"] for k in CORNERS])
    return vals, sett


def write_xlsx(data: Mapping[str, Any], path: str | Path) -> Path:
    """The sheet as a workbook: one sheet with the corners as columns, numbers as numbers."""
    openpyxl = _need("openpyxl", "openpyxl")
    from openpyxl.styles import Font, PatternFill
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "Setup sheet"
    bold, fill = Font(bold=True), PatternFill("solid", fgColor="E4E8EC")
    ws.append([f"{data['name']}: setup '{data['setup']}'"])
    ws["A1"].font = Font(bold=True, size=14)
    ws.append([data["note"] or data["label"]])
    ws.append([f"suspkin {data['version']}, {data['created']}. {data['frame']}."])
    ws.append([])
    head = ["Corner"] + [CORNER_LABEL[c] for c in CORNERS]
    ws.append(head)
    for cell in ws[ws.max_row]:
        cell.font, cell.fill = bold, fill
    c = data["corners"]
    for lab, key, u, nd in ROWS:
        ws.append([f"{lab} ({u})"] + [round(float(c[k]["readouts"][key]), 4) for k in CORNERS])
    ws.append(["Camber at CAD (deg)"] + [round(float(c[k]["baseline"]["camber_deg"]), 4) for k in CORNERS])
    ws.append(["Toe at CAD (deg)"] + [round(float(c[k]["baseline"]["toe_deg"]), 4) for k in CORNERS])
    ws.append([])
    ws.append(["Adjuster"] + [CORNER_LABEL[k] for k in CORNERS])
    for cell in ws[ws.max_row]:
        cell.font, cell.fill = bold, fill
    ws.append(["Camber shims, change (mm)"] + [c[k]["settings"]["camber_shim_mm"] for k in CORNERS])
    ws.append(["Tie rod / toe link (turns)"] + [c[k]["settings"]["toe_turns"] for k in CORNERS])
    ws.append(["Push or pullrod (turns)"] + [c[k]["settings"]["rod_turns"] for k in CORNERS])
    if any(data["axles"][ax]["caster"] for ax in ("front", "rear")):
        ws.append(["Caster spacers (mm)"] + [c[k]["settings"]["caster_mm"] for k in CORNERS])
    _vals, sett = _rows(data)
    ws.append([])
    ws.append(["In the garage"] + [CORNER_LABEL[k] for k in CORNERS])
    for cell in ws[ws.max_row]:
        cell.font, cell.fill = bold, fill
    for r in sett:
        ws.append(r)
    ws.append([])
    if data["unlinked_right"]:
        ws.append([data["asymmetry"]])
    for ax in ("front", "rear"):
        a = data["axles"][ax]
        ws.append([f"{ax.capitalize()} adjusters", f"shims {a['shim_mm']:g} mm" + (
            f", CAD stack {a['stack_mm']:g} mm" if a["stack_mm"] is not None else ""),
            f"{a['toe_link']} {a['toe_pitch_mm']:g} mm per turn ({a['toe_thread']})",
            f"rod {a['rod_pitch_mm']:g} mm per turn ({a['rod_thread']})",
            f"anti-roll bar from the {a['arb_source']}" if a["arb_source"] else ""])
    for col, w in zip("ABCDE", (30, 34, 34, 34, 34)):
        ws.column_dimensions[col].width = w
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    wb.save(str(p))
    return p


def write_pdf(data: Mapping[str, Any], path: str | Path) -> Path:
    """The sheet as one A4 landscape page: values and garage settings per corner, large and plain."""
    _need("reportlab", "reportlab")
    from reportlab.lib import colors
    from reportlab.lib.pagesizes import A4, landscape
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import mm
    from reportlab.platypus import Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle
    from suspkin.app.report import _INK, _MUTED, _RULE
    reg, semi = _fonts()
    ink, muted, rule = colors.HexColor(_INK), colors.HexColor(_MUTED), colors.HexColor(_RULE)
    st = {"title": ParagraphStyle("t", fontName=semi, fontSize=20, leading=24, textColor=ink),
          "sub": ParagraphStyle("s", fontName=reg, fontSize=10, leading=13, textColor=muted, spaceAfter=6),
          "h": ParagraphStyle("h", fontName=semi, fontSize=12.5, leading=16, textColor=ink, spaceBefore=8, spaceAfter=4),
          "cell": ParagraphStyle("c", fontName=reg, fontSize=10.5, leading=13, textColor=ink),
          "cellb": ParagraphStyle("cb", fontName=semi, fontSize=10.5, leading=13, textColor=ink),
          "small": ParagraphStyle("sm", fontName=reg, fontSize=8, leading=10, textColor=muted)}

    def P(text: Any, s_: str = "cell") -> Any:
        return Paragraph(_t(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"), st[s_])

    W = landscape(A4)[0] - 30 * mm

    def table(rows: Sequence[Sequence[str]]) -> Any:
        head = [P("", "cellb")] + [P(CORNER_LABEL[c], "cellb") for c in CORNERS]
        body = [head] + [[P(r[0], "cellb")] + [P(x) for x in r[1:]] for r in rows]
        t = Table(body, colWidths=[W * 0.16] + [W * 0.21] * 4, hAlign="LEFT")
        t.setStyle(TableStyle([("LINEBELOW", (0, 0), (-1, 0), 0.8, ink), ("LINEBELOW", (0, 1), (-1, -1), 0.3, rule),
                               ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 3),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]))
        return t
    vals, sett = _rows(data)
    story: list[Any] = [P(f"{data['name']}: setup '{data['setup']}'", "title"),
                        P(f"{data['note'] or data['label']}. Setup sheet, {data['created']}, suspkin {data['version']}.",
                          "sub"),
                        P("Alignment", "h"), table(vals), Spacer(1, 4),
                        P("Camber at CAD: " + ", ".join(f"{k} {_n(data['corners'][k]['baseline']['camber_deg'], 2)} deg"
                                                       for k in CORNERS) + "; toe at CAD: "
                          + ", ".join(f"{k} {_n(data['corners'][k]['baseline']['toe_deg'], 2)} deg" for k in CORNERS)
                          + ".", "small"),
                        P("In the garage", "h"), table(sett), Spacer(1, 6)]
    notes = [data["frame"].capitalize() + "."]
    for ax in ("front", "rear"):
        a = data["axles"][ax]
        notes.append(f"{ax.capitalize()}: shims of {a['shim_mm']:g} mm at the upper ball joint"
                     + (f" (CAD stack {a['stack_mm']:g} mm)" if a["stack_mm"] is not None else "")
                     + f"; {a['toe_link']} {a['toe_pitch_mm']:g} mm per turn ({a['toe_thread']} thread)"
                     + (f"; {a['rod']} {a['rod_pitch_mm']:g} mm per turn ({a['rod_thread']} thread)" if a["rod"] else "")
                     + (f"; anti-roll bar from the {a['arb_source']}" if a["arb_source"] else "") + ".")
    if data["unlinked_right"]:
        notes.append(data["asymmetry"] + ". The values of each corner above are its own.")
    if data["edited"]:
        notes.append("The car has unsaved point edits: the values are for the edited geometry.")
    for n in notes:
        story.append(P(n, "small"))
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    doc = SimpleDocTemplate(str(p), pagesize=landscape(A4), leftMargin=15 * mm, rightMargin=15 * mm,
                            topMargin=14 * mm, bottomMargin=14 * mm, title=f"{data['name']} setup {data['setup']}",
                            author="suspkin")
    doc.build(story)
    return p


def build_setup_sheet(s: Any, out: str | Path, setup: str | None = None, sim: Any = None,
                      overwrite: bool = True) -> dict[str, Any]:
    """Write ``<out>.pdf`` and ``<out>.xlsx`` for a named setup (default: the active one)."""
    _need("reportlab", "reportlab")
    _need("openpyxl", "openpyxl")
    from suspkin.app.saving import is_bundled
    pdf_p, xlsx_p = report_paths(out)
    if is_bundled(pdf_p):
        raise ReportError("the setup sheet cannot be written into the bundled examples folder: pick another folder")
    exist = [p.name for p in (pdf_p, xlsx_p) if p.exists()]
    if exist and not overwrite:
        raise ReportError(f"already exist: {', '.join(exist)}. Replace them?")
    data = sheet_data(s, setup, sim)
    return {"pdf": str(write_pdf(data, pdf_p)), "xlsx": str(write_xlsx(data, xlsx_p)), "data": data}


__all__ = ["build_setup_sheet", "sheet_data", "write_pdf", "write_xlsx"]
