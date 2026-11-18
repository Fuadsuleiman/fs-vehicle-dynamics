"""Design report: one call writes a PDF and an Excel workbook of the open design for an FS design event or a design
review. Every number comes from the engine, the same calls the app makes (the corner tables, the roll sweep, the
checker, the comparison and the simulation store), so the report and the app agree.

Contents: the car and its topology, the hardpoints, static values, curves over bump, roll and steer, the checker
findings with their reasons and remedies, optionally the comparison with another design and the simulation (setup,
KPIs, channel plots, run deltas), the assumed values, and the engine version with a hash of the inputs.

The PDF uses reportlab (BSD) with Source Sans 3 (SIL OFL 1.1, bundled in ``library/fonts``) and draws its charts as
vector graphics; the workbook uses openpyxl (MIT): one sheet per section, real numbers with their units. Install
with ``pip install suspkin[report]``.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
from pathlib import Path
from typing import Any, Mapping, Sequence

FONTS = Path(__file__).resolve().parents[1] / "library" / "fonts"


class ReportError(RuntimeError):
    """The report cannot be written (a missing optional package, no open car); the message says what to do."""


def _need(mod: str, pip: str) -> Any:
    import importlib
    try:
        return importlib.import_module(mod)
    except ImportError as exc:
        raise ReportError(f"the design report needs {pip} (pip install 'suspkin[report]'): {exc}") from None


def _f(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


POINT_LABELS = {
    "LF": "Lower wishbone, front pivot", "LR": "Lower wishbone, rear pivot", "UF": "Upper wishbone, front pivot",
    "UR": "Upper wishbone, rear pivot", "LBJ": "Lower ball joint", "UBJ": "Upper ball joint", "TRO": "Tie rod, outer",
    "TRI": "Tie rod, inner", "WC": "Wheel centre", "SP": "Spin axis point", "CP": "Contact patch",
    "PO": "Pushrod / pullrod, outer", "PI": "Pushrod / pullrod, inner", "RA1": "Rocker axis, point 1",
    "RA2": "Rocker axis, point 2", "RD": "Rocker, damper end", "DC": "Damper, chassis end",
}

#: static values (bump table column, label, unit, decimals)
STATIC = (("camber_deg", "Camber", "deg", 3), ("toe_deg", "Toe (positive in)", "deg", 3), ("caster_deg", "Caster", "deg", 2),
          ("kpi_deg", "Kingpin inclination", "deg", 2), ("scrub_radius_mm", "Scrub radius", "mm", 1),
          ("trail_mm", "Mechanical trail", "mm", 1), ("krc_z_mm", "Roll-centre height", "mm", 1),
          ("krc_y_mm", "Roll-centre lateral position", "mm", 1), ("motion_ratio", "Motion ratio (damper / wheel)", "-", 4),
          ("wheel_rate_N_per_mm", "Wheel rate", "N/mm", 2), ("bump_camber_deg_per_m", "Camber gain in bump", "deg/m", 2),
          ("bump_steer_deg_per_m", "Bump steer", "deg/m", 2), ("half_track_change_mm", "Half-track change", "mm", 2),
          ("fvic_y_mm", "Front-view IC, y", "mm", 0), ("fvic_z_mm", "Front-view IC, z", "mm", 0),
          ("svic_x_mm", "Side-view IC, x", "mm", 0), ("svic_z_mm", "Side-view IC, z", "mm", 0),
          ("anti_braking_full_share_pct", "Anti-dive / anti-lift in braking (full share)", "%", 1),
          ("anti_driving_full_share_pct", "Anti-squat / anti-lift in driving (full share)", "%", 1),
          ("wc_y_mm", "Half track (wheel centre y)", "mm", 1))
#: curves drawn and tabulated (column, label, unit)
BUMP_CURVES = (("camber_deg", "Camber", "deg"), ("toe_deg", "Toe", "deg"), ("krc_z_mm", "Roll-centre height", "mm"),
               ("motion_ratio", "Motion ratio", "-"), ("caster_deg", "Caster", "deg"),
               ("half_track_change_mm", "Half-track change", "mm"))
ROLL_CURVES = (("camber_deg", "Camber (body frame)", "deg"), ("toe_deg", "Toe", "deg"))
STEER_CURVES = (("toe_deg", "Toe, left wheel", "deg"), ("caster_deg", "Caster", "deg"), ("camber_deg", "Camber", "deg"),
                ("scrub_radius_mm", "Scrub radius", "mm"))
TRAVEL = (-25.0, 25.0, 1.0)


# ------------------------------------------------------------------ data from the engine
def _inputs_hash(s: Any, sim_raw: Any) -> str:
    """sha256 of what the numbers depend on: both hardpoint files with the session's edits, the project's identity,
    the checker preset and the simulation setup."""
    h = hashlib.sha256()
    for ax in ("front", "rear"):
        h.update(Path(s.project.corners[ax]).read_bytes())
        h.update(json.dumps(s.edits[ax], sort_keys=True).encode())
    h.update(json.dumps(s.project.fingerprint(), sort_keys=True, default=str).encode())
    h.update(json.dumps(sim_raw, sort_keys=True, default=str).encode())
    return h.hexdigest()


#: the static values that depend on the steering geometry (marked when the steering is assumed)
STEER_DEPENDENT = ("bump_steer_deg_per_m", "toe_deg")


def report_data(s: Any, preset: str = "fs", sim: Any = None, runs: Sequence[str] = (), compare_with: Any = None,
                progress: Any = None) -> dict[str, Any]:
    """Everything the report shows, as plain data (the PDF and the workbook are drawn from this)."""
    from suspkin import __version__
    from suspkin.server.session import POINT_NAMES  # noqa: F401  (the app's point names)
    if s.project is None:
        raise ReportError("no car is open")

    def prog(f: float, m: str) -> None:
        if progress is not None:
            progress(f, m)
    d = s.describe()
    out: dict[str, Any] = {"name": d["name"], "path": d.get("path", ""), "version": __version__, "preset": preset,
                           "created": time.strftime("%Y-%m-%d %H:%M"), "edited": any(s.edits.values()),
                           "alignment": (d.get("alignment") or {}).get("active", "baseline") + ": "
                           + (d.get("alignment") or {}).get("label", "every adjuster as CAD"),
                           "frame": "ISO 8855 (x forward, y left, z up), mm, origin on the ground at the front axle line"}
    axles: dict[str, Any] = {}
    for i, ax in enumerate(("front", "rear")):
        prog(0.05 + 0.3 * i, f"{ax} axle tables")
        a = d["axles"][ax]
        topo = a.get("topology") or {}
        # over the car's design travel (suspkin.travel: the same source as the checks, the app's slider and compare)
        from suspkin.app.compare import design_travel
        lo_t, hi_t, _ = design_travel(s, ax, preset) if hasattr(s, "travel") else (TRAVEL[0], TRAVEL[1], 1.0)
        bt = s.table("bump", ax, 0.0, lo_t, hi_t, (hi_t - lo_t) / 50.0)
        x = [_f(v) for v in bt["x"]]
        cols = {k: [_f(v) for v in vals] for k, vals in bt["columns"].items()}
        i0 = min(range(len(x)), key=lambda j: abs(x[j]) if x[j] is not None else 1e9)
        # a steering assumed by the STEP import (not designed yet): every value that depends on it says so; once its
        # points were moved (stale) it is measured, and says that it no longer is zero by construction
        asm = a.get("assumed")
        steer_note = None if not asm else (
            "steering assumed (not designed yet): bump steer zero by construction, not measured"
            if asm.get("state") == "assumed" else f"assumed steering moved: {asm.get('note')}")
        akeys = set(asm.get("steering") or []) if asm else set()
        tag = "" if not asm else " (assumed)" if asm.get("state") == "assumed" else " (assumed steering, moved: measured)"
        static = [{"key": k, "label": lab + (tag if k in STEER_DEPENDENT else ""), "unit": u,
                   "decimals": nd, "value": cols.get(k, [None] * len(x))[i0],
                   "assumed": bool(steer_note and k in STEER_DEPENDENT)}
                  for k, lab, u, nd in STATIC if k in cols]
        pts = []
        for k, p in a["points"].items():
            xyz = [float(v) for v in p["xyz"]]
            pts.append({"key": k, "label": POINT_LABELS.get(k, p.get("label", k)) + (" (assumed)" if k in akeys else ""),
                        "kind": p.get("kind", ""),
                        "x": xyz[0] + a["offset"][0], "y": xyz[1] + a["offset"][1], "z": xyz[2] + a["offset"][2]})
        steer = None
        if a.get("has_rack"):
            R = float(a.get("max_rack_travel_mm") or 25.0)
            try:
                st = s.table("rack", ax, 0.0, -R, R, 1.0)
                steer = {"x": [_f(v) for v in st["x"]], "cols": {k: [_f(v) for v in st["columns"][k]]
                                                              for k, *_ in STEER_CURVES if k in st["columns"]},
                         "limits": st.get("limits"), "note": steer_note}
            except Exception as exc:  # noqa: BLE001 - reported in the report
                steer = {"error": str(exc)}
        axles[ax] = {"label": "Front" if ax == "front" else "Rear", "file": a.get("file", ""),
                     "topology": {"suspension": topo.get("suspension", ""), "steering": topo.get("steering", ""),
                                  "rod": topo.get("rod", ""), "damper": _damper(topo.get("damper_on"),
                                                                                (a.get("skipped") or {}).get("damper"))},
                     "offset": a["offset"], "points": pts, "static": static, "assumed_steering": steer_note,
                     "bump": {"x": x, "cols": {k: cols[k] for k, *_ in BUMP_CURVES if k in cols}, "limits": bt.get("limits")},
                     "steer": steer, "anti": a.get("anti"), "spring_rate": a.get("spring_rate_N_per_mm"),
                     "max_rack": a.get("max_rack_travel_mm"), "damper_travel": a.get("damper_travel_mm"),
                     "wheel": {"radius_mm": (a.get("wheel") or {}).get("radius_mm"),
                               "default": bool((a.get("wheel") or {}).get("default")),
                               "source": (a.get("wheel") or {}).get("source", "")}}
    out["axles"] = axles
    out["wheelbase_mm"] = d.get("wheelbase_mm")
    prog(0.65, "roll sweep")
    try:
        rt = s.roll_table(0.0, -2.0, 2.0, 0.25)
        roll = {"x": [_f(v) for v in rt["x"]], "corners": {}, "axles": {}}
        for c in ("FL", "FR", "RL", "RR"):
            roll["corners"][c] = {k: [_f((p["corners"][c].get("readouts") or {}).get(k)) for p in rt["poses"]]
                                  for k, *_ in ROLL_CURVES}
        for ax in ("front", "rear"):
            roll["axles"][ax] = {k: [_f((p["axles"].get(ax) or {}).get(k)) for p in rt["poses"]]
                                 for k in ("krc_y_mm", "krc_z_mm")}
        out["roll"] = roll
    except Exception as exc:  # noqa: BLE001
        out["roll"] = {"error": str(exc)}
    prog(0.75, "checker")
    rep = s.check(preset)
    out["checks"] = {"counts": rep.get("counts"), "passed": rep.get("passed"), "preset": preset,
                     "findings": [{"id": f.get("id"), "severity": f.get("severity"), "title": f.get("title"),
                                   "corner": (f.get("where") or {}).get("corner", ""),
                                   "pose": (f.get("where") or {}).get("pose", ""),
                                   "measured": f.get("measured_text") or f.get("measured"), "threshold": f.get("threshold"),
                                   "why": f.get("why"), "remedies": list(f.get("remedies") or []),
                                   "reference": f.get("reference")} for f in rep.get("findings", [])]}
    if compare_with is not None:
        prog(0.82, "comparison")
        from suspkin.app.compare import compare
        out["compare"] = compare(s, compare_with, preset, True)
    assumed: list[dict[str, str]] = []
    for ax in ("front", "rear"):
        a = d["axles"][ax]
        if axles[ax]["assumed_steering"]:
            asm = a["assumed"]
            assumed.append({"what": f"{axles[ax]['label']} steering ({', '.join(asm['steering'])})",
                            "value": "assumed for zero bump steer" if asm["state"] == "assumed" else "assumed, then moved",
                            "why": asm["note"]})
        if (a.get("skipped") or {}).get("damper"):
            assumed.append({"what": f"{axles[ax]['label']} damper", "value": "left out (not designed yet)",
                            "why": str(a["skipped"]["damper"])})
        an = axles[ax]["anti"]
        if an:
            assumed.append({"what": f"{axles[ax]['label']} anti percentages", "value": "full share",
                            "why": an.get("note", "")})
        w = axles[ax]["wheel"]
        if w.get("default"):
            assumed.append({"what": f"{axles[ax]['label']} wheel drawing size (clearance to the rim)",
                            "value": f"{_n(w.get('radius_mm'), 1)} mm radius", "why": str(w.get("source"))})
    al = d.get("alignment") or {}
    if al.get("unlinked_right"):
        assumed.append({"what": f"Alignment setup {al.get('active')}", "value": "symmetric approximation",
                        "why": next((n for n in al.get("notes", []) if "Symmetric approximation" in n), "")})
    sim_raw = None
    if sim is not None:
        prog(0.88, "simulation")
        out["simulation"], sim_raw = _sim_section(sim, runs, [s.project.corners["front"], s.project.corners["rear"]])
        for a in out["simulation"].get("assumed", []):
            assumed.append({"what": a, "value": "", "why": "simulation setup: generic default or marked assumed"})
    out["assumed"] = assumed
    out["inputs_sha256"] = _inputs_hash(s, sim_raw)
    prog(0.95, "writing")
    return out


#: KPIs of a lap or a manoeuvre on a track: a 4-post rig run has none of them
LAP_KPIS = {"time_s", "v_max_kmh", "ay_peak_g", "ax_peak_g", "ax_min_g", "roll_gradient_deg_per_g",
            "understeer_gradient_deg_per_g", "lltd_front", "qss_time_s", "sim_vs_qss_pct", "energy_kWh", "soc_end_pct"}


def _run_car(run: Any, doc: Mapping[str, Any]) -> list[str]:
    """The (front, rear) hardpoint files of the car a stored run simulated: the files the Kinematics edits were
    snapshotted from, else the files its setup named."""
    g = (run.meta or {}).get("geometry") or {}
    files = g.get("car_files") or [(doc.get("setup") or {}).get(k) for k in ("front_file", "rear_file")]
    return [str(Path(str(f)).resolve()) if f else "" for f in files]


def _sim_section(sim: Any, runs: Sequence[str], car: Sequence[Any] | None = None) -> tuple[dict[str, Any], Any]:
    """The simulation part of the report: the setup, and the given runs of the report's car (``car``: its front and
    rear hardpoint files; a run of another car is left out and named in ``left_out``)."""
    from suspkin.dynamics.runs import KPIS, compare as compare_runs, load_run
    from suspkin.server.sim import store_dir
    desc = sim.describe()
    # the tyre is named by its file name only, never its folder: a private tyre's location stays private, and its
    # coefficients never go into a report
    tpath = str((desc.get("tyre") or {}).get("file") or "")
    tname = Path(tpath).name if tpath else ""

    def private(v: Any) -> Any:
        return v.replace(tpath, tname) if tpath and isinstance(v, str) else v
    fields = [{"group": f["group"], "label": f["label"], "unit": f["unit"],
               "value": Path(str(f["value"])).name if f["key"] == "tyre.file" and f["value"] else f["value"],
               "source": f["source"]} for f in desc["fields"] if f["kind"] not in ("table",)]
    out: dict[str, Any] = {"setup": desc["name"], "car": desc["car"].get("name", ""), "fields": fields,
                           "assumed": [private(a) for a in (desc.get("assumed_labels") or desc.get("assumed", []))],
                           "tyre": {k: desc["tyre"].get(k) for k in ("model", "synthetic", "peak_mu_y", "peak_mu_x", "file")
                                    if k in (desc.get("tyre") or {})}, "runs": []}
    # the tyre is named by its file only: its coefficients never go into a report
    if out["tyre"].get("file"):
        out["tyre"]["file"] = Path(str(out["tyre"]["file"])).name
    want = [str(Path(str(f)).resolve()) for f in car] if car else None
    out["left_out"] = []
    kept: list[str] = []
    for rid in runs:
        run, doc = load_run(store_dir(), rid)
        if want is not None and _run_car(run, doc) != want:
            out["left_out"].append(run.name)
            continue
        kept.append(rid)
        ch = run.channels
        n = len(ch.get("time", []))
        step = max(1, n // 400)
        rig = (run.meta or {}).get("track_kind") == "rig4"
        kp = [{"key": k, "label": lab, "unit": u,
               "value": _f(run.timing.get("time_s") if k == "time_s" else run.summary.get(k))}
              for k, u, lab in KPIS if not (rig and k in LAP_KPIS)]
        out["runs"].append({"id": rid, "name": run.name, "status": run.status, "timing": run.timing,
                            "geometry": ((run.meta or {}).get("geometry") or {}).get("label", ""),
                            "kpis": [k for k in kp if k["value"] is not None],
                            "channels": {k: [_f(v) for v in ch[k][::step]] for k in ("time", "distance", "speed", "ay", "ax",
                                                                                    "roll", "steer") if k in ch},
                            "events": [e.to_dict() for e in run.events][:20]})
    if len(kept) >= 2:
        c = compare_runs(store_dir(), kept)
        setup_rows = []
        for row in c["setup_deltas"]:
            if row.get("key") == "tyre.file":
                row = {**row, "values": [Path(str(v)).name if v else v for v in row["values"]],
                       "texts": [Path(str(v)).name if v else str(v) for v in row["values"]]}
            setup_rows.append(row)
        kpis = [k for k in c["kpis"] if any(v is not None and v != [] for v in k["values"])]
        out["deltas"] = {"names": c["names"], "kpis": kpis, "setup": setup_rows}
    return out, sim.raw


# ------------------------------------------------------------------ text helpers
_SUBS = {"≤": "<=", "≥": ">=", "→": "to", "←": "from", "✓": "yes", "✗": "no"}


def _t(x: Any) -> str:
    s = "" if x is None else str(x)
    for a, b in _SUBS.items():
        s = s.replace(a, b)
    return s


def _n(v: Any, nd: int = 2) -> str:
    f = _f(v)
    if f is None:
        return "-"
    s = f"{f:.{nd}f}"
    return "0" + s[2:] if s.startswith("-0") and float(s) == 0 else s.replace("-", "−")


# ------------------------------------------------------------------ workbook
def write_xlsx(data: Mapping[str, Any], path: str | Path) -> Path:
    """The report as a workbook: one sheet per section, numbers as numbers, units in the headers."""
    openpyxl = _need("openpyxl", "openpyxl")
    from openpyxl.styles import Alignment, Font, PatternFill
    from openpyxl.utils import get_column_letter
    wb = openpyxl.Workbook()
    bold = Font(bold=True)
    head_fill = PatternFill("solid", fgColor="E4E8EC")

    def sheet(title: str, header: Sequence[str], rows: Sequence[Sequence[Any]], note: str = "") -> None:
        ws = wb.create_sheet(title[:31])
        r0 = 1
        if note:
            ws.cell(1, 1, note).font = Font(italic=True)
            r0 = 3
        for j, h in enumerate(header, 1):
            c = ws.cell(r0, j, h)
            c.font, c.fill = bold, head_fill
        for i, row in enumerate(rows, r0 + 1):
            for j, v in enumerate(row, 1):
                ws.cell(i, j, _f(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else v)
        for j in range(1, len(header) + 1):
            w = max([len(str(header[j - 1]))] + [len(str(r[j - 1])) for r in rows if j - 1 < len(r) and r[j - 1] is not None])
            ws.column_dimensions[get_column_letter(j)].width = min(max(10, w + 2), 70)
        ws.freeze_panes = ws.cell(r0 + 1, 1)

    ws = wb.active
    ws.title = "Summary"
    rows = [("Car", data["name"]), ("Project", data.get("path", "")), ("Created", data["created"]),
            ("Engine", f"suspkin {data['version']}"), ("Inputs sha256", data["inputs_sha256"]),
            ("Unsaved edits included", "yes" if data.get("edited") else "no"),
            ("Alignment setup", data.get("alignment") or "-"), ("Frame", data["frame"]),
            ("Checker limits", data["preset"]), ("Wheelbase (mm)", _f(data.get("wheelbase_mm")))]
    for ax in ("front", "rear"):
        a = data["axles"][ax]
        t = a["topology"]
        rows += [(f"{a['label']} suspension", t.get("suspension")), (f"{a['label']} steering", t.get("steering") or "none"),
                 (f"{a['label']} rod", _rod(t.get("rod")) or "none"), (f"{a['label']} damper", t.get("damper") or "none"),
                 (f"{a['label']} hardpoint file", a["file"])]
    for i, (k, v) in enumerate(rows, 1):
        ws.cell(i, 1, k).font = bold
        ws.cell(i, 2, v)
    ws.column_dimensions["A"].width = 28
    ws.column_dimensions["B"].width = 90
    for c in ws["B"]:
        c.alignment = Alignment(wrap_text=False)

    sheet("Hardpoints", ["Axle", "Point", "Name", "Kind", "x (mm)", "y (mm)", "z (mm)"],
          [(data["axles"][ax]["label"], p["key"], p["label"], p["kind"], p["x"], p["y"], p["z"])
           for ax in ("front", "rear") for p in data["axles"][ax]["points"]],
          "Left-wheel template, reference frame (ISO 8855, mm); the right corners are mirror images (y → −y).".replace("→", "to"))
    sheet("Static", ["Axle", "Quantity", "Value", "Unit"],
          [(data["axles"][ax]["label"], r["label"], r["value"], r["unit"]) for ax in ("front", "rear")
           for r in data["axles"][ax]["static"]], "At the design pose (bump 0, rack 0), left corner of each axle.")
    for ax in ("front", "rear"):
        b = data["axles"][ax]["bump"]
        keys = list(b["cols"])
        sheet(f"Bump {ax}", ["Bump (mm)"] + [f"{k}" for k in keys],
              [[b["x"][i]] + [b["cols"][k][i] for k in keys] for i in range(len(b["x"]))],
              f"{data['axles'][ax]['label']} left corner over wheel-centre bump, rack 0 (the app's corner table)."
              + (f" Toe and bump steer: {data['axles'][ax]['assumed_steering']}." if data["axles"][ax].get("assumed_steering")
                 else ""))
    roll = data.get("roll") or {}
    if "x" in roll:
        hdr = ["Roll (deg)"] + [f"{c} {k}" for c in ("FL", "FR", "RL", "RR") for k, *_ in ROLL_CURVES] + \
            [f"{ax} {k}" for ax in ("front", "rear") for k in ("krc_y_mm", "krc_z_mm")]
        rows = []
        for i, r in enumerate(roll["x"]):
            rows.append([r] + [roll["corners"][c][k][i] for c in ("FL", "FR", "RL", "RR") for k, *_ in ROLL_CURVES]
                        + [roll["axles"][ax][k][i] for ax in ("front", "rear") for k in ("krc_y_mm", "krc_z_mm")])
        sheet("Roll", hdr, rows, "Full car in body roll (right side down +), rack 0; angles in deg, positions in mm.")
    st = data["axles"]["front"].get("steer")
    if st and "x" in st:
        keys = list(st["cols"])
        sheet("Steer", ["Rack (mm)"] + keys, [[st["x"][i]] + [st["cols"][k][i] for k in keys] for i in range(len(st["x"]))],
              "Front left corner over rack travel (toward +y positive) at bump 0."
              + (f" {st['note'][0].upper()}{st['note'][1:]}: these curves come from the assumed steering." if st.get("note")
                 else ""))
    ch = data["checks"]
    sheet("Checks", ["Severity", "Check", "Corner", "Pose", "Finding", "Measured", "Limit", "Why", "Remedies", "Reference"],
          [(f["severity"], f["id"], f["corner"], f["pose"], f["title"], f["measured"], f["threshold"], f["why"],
            "; ".join(f["remedies"]), f["reference"]) for f in ch["findings"]],
          f"Checker, {ch['preset']} limits: {ch['counts']}")
    cmp = data.get("compare")
    if cmp:
        sheet("Compare points", ["Axle", "Point", "dx (mm)", "dy (mm)", "dz (mm)", "Distance (mm)"],
              [(r["axle"], r["key"], *(r["d"] or [None] * 3), r["dist"]) for r in cmp["hardpoints"] if r["changed"]],
              f"A = {cmp['a']['name']}, B = {cmp['b']['name']}; A − B, left corner in the body frame (axle origin "
              "offsets added, as the app draws it; see Compare layout)".replace("−", "-"))
        sheet("Compare layout", ["Axle", "Quantity", "A (mm)", "B (mm)", "A - B (mm)"],
              [(r["axle"], r["label"], _vec(r["a"]), _vec(r["b"]), _vec(r["d"])) for r in cmp.get("layout") or []],
              "Wheelbase and where each axle's hardpoint frame sits in the body frame (x, y, z).")
        sheet("Compare results", ["Axle", "Quantity", "Unit", "A at design", "B at design", "A − B at design".replace("−", "-"),
                                  "Change over travel, A", "Change over travel, B", "Largest A - B over travel"],
              [(dsg["axle"], dsg["label"], dsg["unit"], dsg["a"], dsg["b"], dsg["d"], tr["a_change"], tr["b_change"],
                tr["d_max"]) for dsg, tr in zip(cmp["results"]["design"], cmp["results"]["travel"])])
        sheet("Compare checks", ["Status", "Check", "Corner", "Finding"],
              [(st_, x["id"], x["corner"], (x.get("a") or x.get("b") or {}).get("title"))
               for st_ in ("fixed", "new", "unchanged") for x in cmp["checks"][st_]])
    sim = data.get("simulation")
    if sim:
        sheet("Sim setup", ["Group", "Value", "Number", "Unit", "Source"],
              [(f["group"], f["label"], f["value"] if not isinstance(f["value"], (list, dict)) else json.dumps(f["value"]),
                f["unit"], f["source"]) for f in sim["fields"]],
              f"Setup '{sim['setup']}' of {sim['car']}; tyre {sim['tyre'].get('file', '')} ({'synthetic' if sim['tyre'].get('synthetic') else 'your file'})")
        if sim["runs"]:
            sheet("Sim KPIs", ["Run", "KPI", "Value", "Unit"],
                  [(r["name"], k["label"], k["value"], k["unit"]) for r in sim["runs"] for k in r["kpis"]])
            sheet("Sim runs", ["Run", "Status", "Geometry simulated"],
                  [(r["name"], r["status"], r.get("geometry") or "not recorded (a run of an earlier version)")
                   for r in sim["runs"]])
        if sim.get("left_out"):
            sheet("Sim runs left out", ["Run"], [(n,) for n in sim["left_out"]],
                  "Runs of another car: not part of this car's report.")
            for j, r in enumerate(sim["runs"][:4], 1):
                keys = list(r["channels"])
                n = len(r["channels"].get("time", []))
                sheet(f"Run {j} channels", keys, [[r["channels"][k][i] for k in keys] for i in range(n)], r["name"])
        if sim.get("deltas"):
            dl = sim["deltas"]
            sheet("Run deltas", ["KPI", "Unit"] + [f"{n}" for n in dl["names"]] + [f"Δ {n}" for n in dl["names"][1:]],
                  [[k["label"], k["unit"]] + list(k["values"]) + list((k["deltas"] or [])[1:]) for k in dl["kpis"]
                   if not isinstance(k["values"][0], list)])
    sheet("Assumed", ["Value", "Assumed as", "Why"], [(a["what"], a["value"], a["why"]) for a in data["assumed"]],
          "Values the numbers rest on that are not measured on the car.")
    import io
    from suspkin.app.saving import write_atomic
    buf = io.BytesIO()
    wb.save(buf)
    return write_atomic(path, buf.getvalue())


# ------------------------------------------------------------------ PDF
_INK, _MUTED, _RULE, _ACCENT, _B = "#1F2328", "#5B636B", "#C9CED4", "#1F5FAF", "#B0158F"
_SERIES = ("#1F5FAF", "#B26A00", "#1F8A70", "#7A3FB0")


def _fonts() -> tuple[str, str]:
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    try:
        pdfmetrics.getFont("SourceSans3")
    except KeyError:
        pdfmetrics.registerFont(TTFont("SourceSans3", str(FONTS / "SourceSans3-Regular.ttf")))
        pdfmetrics.registerFont(TTFont("SourceSans3-Semibold", str(FONTS / "SourceSans3-Semibold.ttf")))
        pdfmetrics.registerFont(TTFont("SourceSans3-Bold", str(FONTS / "SourceSans3-Bold.ttf")))
        from reportlab.lib.fonts import addMapping
        addMapping("SourceSans3", 0, 0, "SourceSans3")
        addMapping("SourceSans3", 1, 0, "SourceSans3-Bold")
        addMapping("SourceSans3", 0, 1, "SourceSans3")
        addMapping("SourceSans3", 1, 1, "SourceSans3-Bold")
    return "SourceSans3", "SourceSans3-Semibold"


def _chart(series: Sequence[tuple[str, Sequence[Any], Sequence[Any], str, bool]], xlabel: str, ylabel: str,
           width: float, height: float, font: str) -> Any:
    """A vector line chart: series (name, x, y, colour, dashed)."""
    from reportlab.graphics.shapes import Drawing, Line, PolyLine, String
    from reportlab.lib import colors
    d = Drawing(width, height)
    pts = [(float(x), float(y)) for _, xs, ys, _, _ in series for x, y in zip(xs, ys) if _f(x) is not None and _f(y) is not None]
    if not pts:
        d.add(String(4, height / 2, "no data", fontName=font, fontSize=8, fillColor=colors.HexColor(_MUTED)))
        return d
    x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
    if y1 - y0 < 1e-9:
        y0, y1 = y0 - 1, y1 + 1
    yt = _ticks(y0, y1)
    y0, y1 = min(y0, yt[0]), max(y1, yt[-1])
    xt = _ticks(x0, x1)
    L, R, T, Bm = 38, 6, 14, 22
    W, H = width - L - R, height - T - Bm
    X = lambda v: L + (v - x0) / ((x1 - x0) or 1) * W  # noqa: E731
    Y = lambda v: Bm + (v - y0) / (y1 - y0) * H  # noqa: E731
    rule = colors.HexColor(_RULE)
    for yy in yt:
        d.add(Line(L, Y(yy), L + W, Y(yy), strokeColor=rule, strokeWidth=0.4))
        d.add(String(L - 3, Y(yy) - 2.5, _nice(yy, yt), fontName=font, fontSize=6.5, fillColor=colors.HexColor(_MUTED),
                     textAnchor="end"))
    for xx in xt:
        if xx < x0 - 1e-9 or xx > x1 + 1e-9:
            continue
        d.add(Line(X(xx), Bm, X(xx), Bm + H, strokeColor=rule, strokeWidth=0.4))
        d.add(String(X(xx), Bm - 9, _nice(xx, xt), fontName=font, fontSize=6.5, fillColor=colors.HexColor(_MUTED),
                     textAnchor="middle"))
    if x0 < 0 < x1:
        d.add(Line(X(0), Bm, X(0), Bm + H, strokeColor=colors.HexColor(_MUTED), strokeWidth=0.5))
    d.add(String(L + W / 2, 2, _t(xlabel), fontName=font, fontSize=7, fillColor=colors.HexColor(_MUTED), textAnchor="middle"))
    d.add(String(L, Bm + H + 4, _t(ylabel), fontName=font, fontSize=7, fillColor=colors.HexColor(_INK)))
    lx = L + W
    for name, xs, ys, col, dashed in list(series)[::-1]:
        seg: list[float] = []
        segs = []
        for x, y in zip(xs, ys):
            if _f(x) is None or _f(y) is None:
                if len(seg) >= 4:
                    segs.append(seg)
                seg = []
                continue
            seg += [X(float(x)), Y(float(y))]
        if len(seg) >= 4:
            segs.append(seg)
        for sg in segs:
            d.add(PolyLine(sg, strokeColor=colors.HexColor(col), strokeWidth=1.1,
                           strokeDashArray=[3, 2] if dashed else None))
        if name and len(series) > 1:
            w = len(name) * 3.4 + 16
            lx -= w
            d.add(Line(lx, Bm + H + 6.5, lx + 10, Bm + H + 6.5, strokeColor=colors.HexColor(col), strokeWidth=1.1,
                       strokeDashArray=[3, 2] if dashed else None))
            d.add(String(lx + 12, Bm + H + 4, _t(name), fontName=font, fontSize=6.5, fillColor=colors.HexColor(_INK)))
    return d


def _ticks(a: float, b: float, n: int = 4) -> list[float]:
    """Round tick values covering [a, b]: a step of 1, 2, 2.5 or 5 × 10^k."""
    span = (b - a) or 1.0
    raw = span / n
    k = 10 ** math.floor(math.log10(raw))
    step = next(m * k for m in (1, 2, 2.5, 5, 10) if m * k >= raw * 0.999)
    lo, hi = math.floor(a / step + 1e-9) * step, math.ceil(b / step - 1e-9) * step
    return [lo + i * step for i in range(int(round((hi - lo) / step)) + 1)]


def _nice(v: float, ticks: Sequence[float] = ()) -> str:
    step = abs(ticks[1] - ticks[0]) if len(ticks) > 1 else abs(v) or 1.0
    nd = max(0, -math.floor(math.log10(step) + 1e-9)) + (1 if abs(step / 10 ** math.floor(math.log10(step)) - 2.5) < 1e-9 else 0)
    s = f"{v:.{nd}f}"
    if float(s) == 0:
        s = s.lstrip("-")
    return s.replace("-", "−")


def write_pdf(data: Mapping[str, Any], path: str | Path) -> Path:
    """The report as a PDF (A4, Source Sans 3, vector charts, page numbers)."""
    _need("reportlab", "reportlab")
    from reportlab.lib import colors
    from reportlab.lib.enums import TA_LEFT
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import mm
    from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table,
                                    TableStyle)
    from reportlab.pdfgen import canvas as rl_canvas
    reg, semi = _fonts()
    ink, muted, rule = colors.HexColor(_INK), colors.HexColor(_MUTED), colors.HexColor(_RULE)
    st = {
        "title": ParagraphStyle("title", fontName=semi, fontSize=20, leading=24, textColor=ink, spaceAfter=2),
        "sub": ParagraphStyle("sub", fontName=reg, fontSize=10, leading=13, textColor=muted, spaceAfter=10),
        "h1": ParagraphStyle("h1", fontName=semi, fontSize=13.5, leading=17, textColor=ink, spaceBefore=12, spaceAfter=5),
        "h2": ParagraphStyle("h2", fontName=semi, fontSize=10.5, leading=13, textColor=ink, spaceBefore=8, spaceAfter=3),
        "body": ParagraphStyle("body", fontName=reg, fontSize=9, leading=12, textColor=ink, alignment=TA_LEFT),
        "small": ParagraphStyle("small", fontName=reg, fontSize=7.8, leading=10, textColor=muted),
        "cell": ParagraphStyle("cell", fontName=reg, fontSize=7.8, leading=9.6, textColor=ink),
        "cellb": ParagraphStyle("cellb", fontName=semi, fontSize=7.8, leading=9.6, textColor=ink),
        "num": ParagraphStyle("num", fontName=reg, fontSize=7.8, leading=9.6, textColor=ink, alignment=2),
        "numb": ParagraphStyle("numb", fontName=semi, fontSize=7.8, leading=9.6, textColor=ink, alignment=2),
    }

    def P(text: Any, s: str = "body") -> Any:
        t = _t(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        return Paragraph(t, st[s])

    def table(header: Sequence[str], rows: Sequence[Sequence[Any]], widths: Sequence[float], num_cols: Sequence[int] = ()) -> Any:
        body = [[P(h, "numb" if j in num_cols else "cellb") for j, h in enumerate(header)]] + \
            [[P(c, "num" if j in num_cols else "cell") for j, c in enumerate(r)] for r in rows]
        t = Table(body, colWidths=[w * mm for w in widths], repeatRows=1, hAlign="LEFT")
        style = [("LINEBELOW", (0, 0), (-1, 0), 0.6, ink), ("LINEBELOW", (0, 1), (-1, -1), 0.25, rule),
                 ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 1.6),
                 ("BOTTOMPADDING", (0, 0), (-1, -1), 1.6), ("LEFTPADDING", (0, 0), (-1, -1), 3),
                 ("RIGHTPADDING", (0, 0), (-1, -1), 3)]
        for c in num_cols:
            style.append(("ALIGN", (c, 1), (c, -1), "RIGHT"))
        t.setStyle(TableStyle(style))
        return t

    class Numbered(rl_canvas.Canvas):
        def __init__(self, *a: Any, **k: Any) -> None:
            super().__init__(*a, **k)
            self._pages: list[dict[str, Any]] = []

        def showPage(self) -> None:
            self._pages.append(dict(self.__dict__))
            self._startPage()

        def save(self) -> None:
            n = len(self._pages)
            for pg in self._pages:
                self.__dict__.update(pg)
                self.setFont(reg, 7.5)
                self.setFillColor(muted)
                self.drawString(18 * mm, 10 * mm, _t(f"{data['name']}, design report, suspkin {data['version']}"))
                self.drawRightString(A4[0] - 18 * mm, 10 * mm, f"Page {self._pageNumber} of {n}")
                self.setStrokeColor(rule)
                self.setLineWidth(0.4)
                self.line(18 * mm, 13 * mm, A4[0] - 18 * mm, 13 * mm)
                super().showPage()
            super().save()

    W = A4[0] - 36 * mm
    story: list[Any] = []
    story += [P(f"{data['name']}", "title"),
              P(f"Suspension design report, {data['created']}. Every number below is computed by the suspkin engine "
                f"{data['version']} from the files listed; the inputs hash identifies them exactly.", "sub")]
    rows = [("Project", data.get("path") or "-"), ("Reference frame", data["frame"]),
            ("Wheelbase", f"{_n(data.get('wheelbase_mm'), 1)} mm"),
            ("Checker limits", PRESET_NAMES.get(data["preset"], data["preset"])),
            ("Unsaved edits included", "yes" if data.get("edited") else "no"),
            ("Alignment setup", data.get("alignment") or "-"),
            ("Engine", f"suspkin {data['version']}"), ("Inputs sha256", data["inputs_sha256"])]
    for ax in ("front", "rear"):
        a = data["axles"][ax]
        t = a["topology"]
        desc = ", ".join(x for x in (str(t.get("suspension") or "").replace("_", " "),
                                     f"{str(t.get('steering')).replace('_', ' ')} steering" if t.get("steering") else "",
                                     _rod(t.get("rod")), f"damper {t['damper']}" if t.get("damper") else "") if x)
        rows.append((f"{a['label']} axle", f"{desc}; {Path(str(a['file'])).name}"))
    story.append(table(["Item", "Value"], rows, [42, W / mm - 42]))

    story.append(P("Static values", "h1"))
    story.append(P("At the design pose (bump 0, rack 0), left corner of each axle; the right corners are mirror images.", "small"))
    fr = {r["key"]: r for r in data["axles"]["front"]["static"]}
    rr = {r["key"]: r for r in data["axles"]["rear"]["static"]}
    rows = []
    for k, lab, u, nd in STATIC:
        if k in fr or k in rr:
            which = [ax for ax, d_ in (("front", fr), ("rear", rr)) if (d_.get(k) or {}).get("assumed")]
            rows.append((lab + (f" ({' and '.join(which)} assumed)" if which else ""), _n((fr.get(k) or {}).get("value"), nd),
                         _n((rr.get(k) or {}).get("value"), nd), "" if u == "-" else u))
    story.append(table(["Quantity", "Front", "Rear", "Unit"], rows, [78, 28, 28, 20], (1, 2)))
    for ax in ("front", "rear"):
        if data["axles"][ax].get("assumed_steering"):
            story.append(P(f"{data['axles'][ax]['label']}: {data['axles'][ax]['assumed_steering']}.", "small"))

    story.append(P("Curves", "h1"))
    story.append(P("Left corner of each axle over wheel-centre bump at rack 0 (the app's corner tables); front solid, "
                   "rear dashed." + "".join(f" {data['axles'][ax]['label']} toe: {data['axles'][ax]['assumed_steering']}."
                                            for ax in ("front", "rear") if data["axles"][ax].get("assumed_steering")),
                   "small"))
    cw, ch = W / 2 - 3 * mm, 52 * mm
    grid = []
    for k, lab, u in BUMP_CURVES:
        ser = []
        for ax, col, dash in (("front", _SERIES[0], False), ("rear", _SERIES[1], True)):
            b = data["axles"][ax]["bump"]
            if k in b["cols"]:
                ser.append((data["axles"][ax]["label"], b["x"], b["cols"][k], col, dash))
        grid.append(_chart(ser, "bump (mm)", f"{lab} ({u})" if u != "-" else lab, cw, ch, reg))
    story.append(_pairs(grid, Table, cw))
    roll = data.get("roll") or {}
    if "x" in roll:
        roll_head = [P("Roll", "h2"), P("Full car in body roll (right side down positive), rack 0.", "small")]
        g2 = []
        for k, lab, u in ROLL_CURVES:
            ser = [(c, roll["x"], roll["corners"][c][k], _SERIES[i], i % 2 == 1) for i, c in enumerate(("FL", "FR", "RL", "RR"))]
            g2.append(_chart(ser, "roll (deg)", f"{lab} ({u})", cw, ch, reg))
        g2.append(_chart([(data["axles"][ax]["label"], roll["x"], roll["axles"][ax]["krc_z_mm"], _SERIES[i], i == 1)
                          for i, ax in enumerate(("front", "rear"))], "roll (deg)", "Roll-centre height (mm)", cw, ch, reg))
        g2.append(_chart([(data["axles"][ax]["label"], roll["x"], roll["axles"][ax]["krc_y_mm"], _SERIES[i], i == 1)
                          for i, ax in enumerate(("front", "rear"))], "roll (deg)", "Roll-centre lateral position (mm)",
                         cw, ch, reg))
        story.append(KeepTogether(roll_head + [_pairs(g2[:2], Table, cw)]))
        story.append(_pairs(g2[2:], Table, cw))
    stc = data["axles"]["front"].get("steer")
    if stc and "x" in stc:
        g3 = [_chart([("", stc["x"], stc["cols"][k], _SERIES[0], False)], "rack (mm)", f"{lab} ({u})", cw, ch, reg)
              for k, lab, u in STEER_CURVES if k in stc["cols"]]
        story.append(KeepTogether([P("Steer", "h2"), P("Front left corner over rack travel at bump 0." + (
            f" Assumed steering: {stc['note']}." if stc.get("note") else ""), "small"),
                                   _pairs(g3, Table, cw)]))

    story.append(PageBreak())
    story.append(P("Hardpoints", "h1"))
    story.append(P("Left-wheel template, reference frame, mm. Inboard points are on the chassis; outboard points move "
                   "with the wheel.", "small"))
    for ax in ("front", "rear"):
        a = data["axles"][ax]
        story.append(P(f"{a['label']} axle", "h2"))
        story.append(table(["Point", "Name", "x", "y", "z"],
                           [(p["key"], p["label"], _n(p["x"], 2), _n(p["y"], 2), _n(p["z"], 2)) for p in a["points"]],
                           [16, 64, 26, 26, 26], (2, 3, 4)))

    story.append(P("Checker findings", "h1"))
    c = data["checks"]
    cnt = c.get("counts") or {}
    story.append(P(f"{PRESET_NAMES.get(c['preset'], c['preset'])} limits: {cnt.get('critical', 0)} errors, {cnt.get('warning', 0)} warnings"
                   + (f", {c['passed']} checks passed" if c.get("passed") is not None else "") + ".", "body"))
    if not c["findings"]:
        story.append(P("No findings.", "body"))
    for f in c["findings"]:
        block = [P(f"{'Error' if f['severity'] == 'critical' else 'Warning' if f['severity'] == 'warning' else 'Note'}: "
                   f"{f['title']} ({f['corner']}, {f['pose']})", "h2"),
                 P(f"Measured {f['measured']}; limit {f['threshold']}. Check {f['id']}.", "small"),
                 P(f"Why it matters: {f['why']}", "body")]
        if f["remedies"]:
            block.append(P("Remedies: " + "; ".join(f["remedies"]) + ".", "body"))
        story.append(KeepTogether(block))

    cmp = data.get("compare")
    if cmp:
        story.append(PageBreak())
        story.append(P("Comparison with another design", "h1"))
        story.append(P(f"A is {cmp['a']['name']}{' (with unsaved edits)' if cmp['a']['edited'] else ''}; B is "
                       f"{cmp['b']['name']} ({Path(cmp['b']['path']).name}). Differences are A − B.", "body"))
        ch_ = [r for r in cmp["hardpoints"] if r["changed"]]
        story.append(P(f"Hardpoints that differ ({len(ch_)} of {len(cmp['hardpoints'])})", "h2"))
        if ch_:
            story.append(table(["Axle", "Point", "dx", "dy", "dz", "Distance"],
                               [(r["axle"], r["key"], *[_n(v, 2) for v in (r["d"] or [None] * 3)], _n(r["dist"], 2))
                                for r in ch_], [20, 20, 24, 24, 24, 24], (2, 3, 4, 5)))
        story.append(P("Points in the body frame, each axle's origin offset added (as the app draws them).", "small"))
        lay = cmp.get("layout") or []
        if lay:
            story.append(P("Axle layout", "h2"))
            story.append(table(["Axle", "Quantity", "A (mm)", "B (mm)", "A − B (mm)"],
                               [(r["axle"], r["label"], _vec(r["a"]) if isinstance(r["a"], list) else _n(r["a"], 1),
                                 _vec(r["b"]) if isinstance(r["b"], list) else _n(r["b"], 1),
                                 _vec(r["d"]) if isinstance(r["d"], list) else _n(r["d"], 1)) for r in lay],
                               [20, 46, 36, 36, 36], (2, 3, 4)))
        story.append(P("Results at design and over the travel", "h2"))
        story.append(table(["Axle", "Result", "A", "B", "A − B", "Largest A − B on the travel"],
                           [(dsg["axle"], dsg["label"], _n(dsg["a"], dsg["decimals"]), _n(dsg["b"], dsg["decimals"]),
                             _n(dsg["d"], dsg["decimals"]), _n(tr["d_max"], tr["decimals"]))
                            for dsg, tr in zip(cmp["results"]["design"], cmp["results"]["travel"])],
                           [14, 66, 20, 20, 20, 34], (2, 3, 4, 5)))
        cc = cmp["checks"]
        story.append(P(f"Checker: {len(cc['fixed'])} fixed, {len(cc['new'])} new, {len(cc['unchanged'])} unchanged", "h2"))
        story.append(table(["Status", "Finding", "Corner"],
                           [(k, (x.get("a") or x.get("b") or {}).get("title"), x["corner"]) for k in ("fixed", "new", "unchanged")
                            for x in cc[k]], [24, 120, 20]))
        g4 = []
        for k, lab, u in BUMP_CURVES[:4]:
            ax = "front"
            A, B = cmp["curves"]["a"][ax], cmp["curves"]["b"][ax]
            if k in A:
                g4.append(_chart([("A", A["bump_mm"], A[k], _ACCENT, False), ("B", B["bump_mm"], B.get(k, []), _B, True)],
                                 "bump (mm)", f"Front {lab.lower()} ({u})" if u != "-" else f"Front {lab.lower()}", cw, ch, reg))
        story.append(_pairs(g4, Table, cw))

    sim = data.get("simulation")
    if sim:
        story.append(PageBreak())
        story.append(P("Full-vehicle simulation", "h1"))
        ty = sim["tyre"]
        story.append(P(f"Setup '{sim['setup']}' of {sim['car']}. Tyre: {ty.get('model', '')}, file {ty.get('file', '')}"
                       + (" (the synthetic generic tyre, not a real tyre)" if ty.get("synthetic") else "") + ".", "body"))
        story.append(table(["Group", "Value", "Number", "Unit", "Source"],
                           [(f["group"], f["label"], _short(f["value"]), f["unit"], f["source"]) for f in sim["fields"]],
                           [30, 62, 34, 18, 20]))
        if sim.get("left_out"):
            story.append(P("Left out, because they are runs of another car: " + "; ".join(sim["left_out"]) + ".",
                           "small"))
        for r in sim["runs"]:
            story.append(P(f"{r['name']} ({r['status'].replace('_', ' ')})", "h2"))
            story.append(P("Geometry simulated: " + (r.get("geometry") or "not recorded (a run of an earlier version)")
                           + ".", "small"))
            story.append(table(["KPI", "Value", "Unit"], [(k["label"], _n(k["value"], 3), k["unit"]) for k in r["kpis"]
                                                          if k["value"] is not None], [60, 30, 20], (1,)))
            chn = r["channels"]
            g5 = [_chart([("", chn["time"], chn[k], _SERIES[i], False)], "time (s)", lab, cw, ch, reg)
                  for i, (k, lab) in enumerate((("speed", "Speed (km/h)"), ("ay", "Lateral acceleration (g)"),
                                                ("roll", "Roll (deg)"), ("steer", "Road-wheel steer (deg)"))) if k in chn]
            story.append(_pairs(g5, Table, cw))
        if sim.get("deltas"):
            dl = sim["deltas"]
            story.append(P("Run comparison", "h2"))
            if dl["setup"]:
                story.append(table(["Setup value"] + dl["names"], [[x["label"]] + list(x["texts"]) for x in dl["setup"]],
                                   [50] + [(W / mm - 50) / len(dl["names"])] * len(dl["names"])))
            story.append(table(["KPI"] + dl["names"], [[k["label"] + (f" ({k['unit']})" if k["unit"] != "-" else "")] +
                                                       [_n(v, 3) if not isinstance(v, list) else "-" for v in k["values"]]
                                                       for k in dl["kpis"]],
                               [50] + [(W / mm - 50) / len(dl["names"])] * len(dl["names"])))

    story.append(P("Assumed values", "h1"))
    story.append(P("Values the numbers rest on that are not measured on this car.", "small"))
    if data["assumed"]:
        story.append(table(["Value", "Assumed as", "Why"], [(a["what"], a["value"], a["why"]) for a in data["assumed"]],
                           [52, 28, W / mm - 80]))
    else:
        story.append(P("None.", "body"))
    story.append(Spacer(1, 6 * mm))
    story.append(P(f"Engine suspkin {data['version']}. Inputs sha256 {data['inputs_sha256']}.", "small"))
    import io
    from suspkin.app.saving import write_atomic
    buf = io.BytesIO()
    doc = SimpleDocTemplate(buf, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm,
                            bottomMargin=18 * mm, title=_t(f"{data['name']} design report"), author="suspkin",
                            subject="Suspension design report", creator=f"suspkin {data['version']}")
    doc.build(story, canvasmaker=Numbered)
    return write_atomic(path, buf.getvalue())


PRESET_NAMES = {"fs": "Formula Student", "club_race": "Club race", "road": "Road"}


def _vec(v: Any) -> Any:
    """A number as it is, a vector as 'x, y, z' text (a workbook cell holds one value)."""
    if isinstance(v, (list, tuple)):
        return ", ".join(_n(x, 2).replace("−", "-") for x in v)
    return v


def _rod(r: Any) -> str:
    """The push / pullrod as words ('pushrod on the lower wishbone'); '' for none."""
    if isinstance(r, Mapping):
        kind = str(r.get("kind") or r.get("type") or "rod").replace("_", " ")
        at = str(r.get("attach") or "").replace("_", " ")
        return f"{kind} on the {at}" if at else kind
    return str(r or "").replace("_", " ")


def _damper(on: Any, skipped: Any = None) -> str:
    """Where the damper acts, as words ('on the rocker'); why it is left out; or 'none'."""
    if on:
        return f"on the {str(on).replace('_', ' ')}"
    return "left out (not designed yet)" if skipped else "none"


def _short(v: Any) -> str:
    if isinstance(v, list):
        if v and all(isinstance(x, list) for x in v):
            return f"{len(v)} points"
        return ", ".join(_n(x, 3) if isinstance(x, (int, float)) else str(x) for x in v)
    if isinstance(v, bool):
        return "on" if v else "off"
    if isinstance(v, float):
        return _n(v, 3).rstrip("0").rstrip(".") if "." in _n(v, 3) else _n(v, 3)
    return "-" if v is None else str(v)


def _pairs(items: Sequence[Any], Table: Any, cw: float) -> Any:
    rows = [list(items[i:i + 2]) + ([""] if i + 1 >= len(items) else []) for i in range(0, len(items), 2)]
    t = Table(rows, colWidths=[cw + 6, cw + 6], hAlign="LEFT")
    t.setStyle([("LEFTPADDING", (0, 0), (-1, -1), 0), ("RIGHTPADDING", (0, 0), (-1, -1), 0),
                ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 4)])
    return t


def report_paths(out: str | Path) -> tuple[Path, Path]:
    """The PDF and the workbook for ``out``: a .pdf or .xlsx suffix is dropped, any other dot stays part of the
    name ('car_v1.5' gives 'car_v1.5.pdf', never 'car_v1.pdf')."""
    base = Path(out).expanduser().resolve()
    if base.suffix.lower() in (".pdf", ".xlsx"):
        base = base.with_suffix("")
    return base.with_name(base.name + ".pdf"), base.with_name(base.name + ".xlsx")


def build_report(s: Any, out: str | Path, preset: str = "fs", sim: Any = None, runs: Sequence[str] = (),
                 compare_with: Any = None, progress: Any = None, overwrite: bool = True) -> dict[str, Any]:
    """Write ``<out>.pdf`` and ``<out>.xlsx`` (``out`` without a .pdf / .xlsx suffix); returns their paths and the
    data. ``overwrite`` False: existing files there are an error that asks whether to replace them."""
    _need("reportlab", "reportlab")
    _need("openpyxl", "openpyxl")
    from suspkin.app.saving import is_bundled
    pdf_p, xlsx_p = report_paths(out)
    if is_bundled(pdf_p):
        raise ReportError("the report cannot be written into the bundled examples folder: pick another folder")
    exist = [p.name for p in (pdf_p, xlsx_p) if p.exists()]
    if exist and not overwrite:
        raise ReportError(f"already exist: {', '.join(exist)}. Replace them?")
    data = report_data(s, preset, sim, runs, compare_with, progress)
    pdf = write_pdf(data, pdf_p)
    xlsx = write_xlsx(data, xlsx_p)
    return {"pdf": str(pdf), "xlsx": str(xlsx), "data": data}
