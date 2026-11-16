"""CAD link: STEP → hardpoint YAML import with checks and a diff, and hardpoint YAML → STEP / CSV export.

The hardpoint YAML is the single source of truth; the solver never reads CAD. This module only converts.

**Naming rule** (map file ``schema: suspkin.cadmap/1``, ``docs/cad_link.md``). Every hardpoint is a named point in
CAD (a part or instance holding one vertex, or a named vertex sub-shape). A name is normalised (upper case, the
``prefix`` such as ``HP_`` stripped, a ``right_suffix`` such as ``_R`` marking the right side), then resolved by,
in order: the ``aliases`` table (descriptive name → sheet ID or point key), a user ``pattern`` (regex with a group
``id``), a ULM019 spreadsheet ID (F01–F22, R01–R21), or a suspkin point key (``LBJ``, ``SP_CAD`` …).

**Two modes.**

* ``workbook`` (ULM019): the CAD points replace the X, Y, Z of the team workbook's Hardpoints rows and the Setup
  sheet supplies the frame (CAD axes), static alignment and topology. The conversion is exactly the one of
  ``suspkin.io.xlsx_import`` (its frame, origin, alignment and import checks are reused, not duplicated): Creo
  +Z forward, +Y up, +X left, origin on the centreline at the front axle line, ground through F03 / R03.
* ``template``: an existing hardpoint YAML supplies conventions, topology, wheel and alignment; the CAD points
  replace its points (CAD numbers are in the template's frame).

**Import checks** (s06 input checks and s12 "Fail safely"): every expected point present (or fitted), no
conflicting duplicates, link lengths within a sane range and every s06 model input check passing, track and (with
both axles) wheelbase within range, left/right agreement when right-side points are present (asymmetry flagged),
and the change since the previous hardpoint file (which points moved and by how much). A YAML is written only when
there is no error.
"""
from __future__ import annotations

import copy
import csv
import dataclasses
import hashlib
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.model.frames import UNITS, from_reference, mirror_right_to_left, to_reference
from suspkin.model.hardpoints import SCHEMA as HP_SCHEMA
from suspkin.model.hardpoints import HardpointFile, Issue, _check_conventions, link_pairs, load_hardpoints_dict
from suspkin.status import Status

Arr = NDArray[np.float64]

MAP_SCHEMA = "suspkin.cadmap/1"
SHEET_ID = re.compile(r"^[FR]\d\d$")
#: Extra points that stand for a sheet row in CAD (xlsx import with alignment 'setup' keeps the CAD SP and F03).
CAD_ALIASES = {"SP": "SP_CAD", "GROUND": "CP_CAD"}

#: Default sanity ranges (mm). ASSUMPTION: Formula Student car (FS rules: wheelbase >= 1525 mm).
DEFAULT_CHECKS = {"link_length_mm": [10.0, 1000.0], "track_mm": [900.0, 1600.0], "wheelbase_mm": [1525.0, 2000.0],
                  "symmetry_tol_mm": 0.5, "change_tol_mm": 0.01, "fit_rms_max_mm": 0.05, "duplicate_tol_mm": 1e-6}


class CadMapError(ValueError):
    """The map file is invalid (user-facing boundary)."""


@dataclass
class CadMap:
    """Parsed map file (see the module docstring)."""

    mode: str = "template"
    workbook: Path | None = None
    template: Path | None = None
    prefix: str = "HP_"
    right_suffix: str = "_R"
    aliases: dict[str, str] = field(default_factory=dict)
    pattern: re.Pattern | None = None
    units: str = "auto"
    alignment: str = "setup"
    axles: list[str] | None = None
    fits: dict[str, dict[str, str]] = field(default_factory=dict)
    checks: dict[str, Any] = field(default_factory=lambda: copy.deepcopy(DEFAULT_CHECKS))
    source: str = "<defaults>"


def cadmap_from_dict(doc: Mapping[str, Any] | None, base_dir: str | Path = ".", source: str = "<dict>") -> CadMap:
    """Build a ``CadMap``; raises ``CadMapError`` naming the bad entry."""
    m = CadMap(source=source)
    if doc is None:
        return m
    if not isinstance(doc, Mapping) or doc.get("schema") != MAP_SCHEMA:
        raise CadMapError(f"{source}: schema must be '{MAP_SCHEMA}'")
    base = Path(base_dir)
    if doc.get("workbook"):
        m.mode, m.workbook = "workbook", base / str(doc["workbook"])
    if doc.get("template"):
        if m.workbook is not None:
            raise CadMapError(f"{source}: give workbook or template, not both")
        m.template = base / str(doc["template"])
    nm = doc.get("naming") or {}
    m.prefix = str(nm.get("prefix", m.prefix)).upper()
    m.right_suffix = str(nm.get("right_suffix", m.right_suffix)).upper()
    m.aliases = {_norm(k): _norm(v) for k, v in (nm.get("aliases") or {}).items()}
    if nm.get("pattern"):
        try:
            m.pattern = re.compile(str(nm["pattern"]), re.IGNORECASE)
        except re.error as exc:
            raise CadMapError(f"{source}: naming.pattern: {exc}") from exc
        if "id" not in m.pattern.groupindex:
            raise CadMapError(f"{source}: naming.pattern needs a named group (?P<id>...)")
    m.units = str(doc.get("units", "auto"))
    if m.units != "auto" and m.units not in UNITS:
        raise CadMapError(f"{source}: units must be auto or one of {sorted(UNITS)}")
    m.alignment = str(doc.get("alignment", "setup"))
    if m.alignment not in ("setup", "cad"):
        raise CadMapError(f"{source}: alignment must be setup or cad")
    if doc.get("axles") is not None:
        m.axles = [str(a) for a in doc["axles"]]
        if not set(m.axles) <= {"front", "rear"}:
            raise CadMapError(f"{source}: axles must be front and/or rear")
    for k, v in (doc.get("fits") or {}).items():
        if not isinstance(v, Mapping) or v.get("type") not in ("sphere", "cylinder") or not v.get("shape"):
            raise CadMapError(f"{source}: fits.{k}: give shape: <name> and type: sphere | cylinder")
        m.fits[str(k).upper()] = {"shape": str(v["shape"]), "type": str(v["type"])}
    for k, v in (doc.get("checks") or {}).items():
        if k not in DEFAULT_CHECKS:
            raise CadMapError(f"{source}: checks.{k} unknown (known: {sorted(DEFAULT_CHECKS)})")
        m.checks[k] = v
    return m


def load_cadmap(path: str | Path | None) -> CadMap:
    """Read a map file; None gives the defaults (template mode, ``HP_`` prefix, ``_R`` right suffix)."""
    if path is None:
        return CadMap()
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise CadMapError(f"{path}: cannot read the map file: {exc}") from exc
    return cadmap_from_dict(doc, path.parent, str(path))


# ---------------------------------------------------------------------------------------------- names

def _norm(name: Any) -> str:
    """A CAD name or alias key as compared: upper case, runs of white space as one underscore."""
    return re.sub(r"\s+", "_", str(name).strip().upper())


def resolve_name(name: str, cmap: CadMap) -> tuple[str, str] | None:
    """(id, side) of a CAD name, or None when it is not a hardpoint name. ``id`` is a sheet ID (F06) or a point
    key (LBJ, SP_CAD, FL.LBJ); side is 'left' or 'right'. Order: aliases, then the pattern, then the prefix and
    right suffix (review phase 3 #1, #2: alias keys are normalised like the names, and an alias wins over the
    pattern)."""
    n = _norm(name)
    side = "left"
    if n in cmap.aliases:
        n = cmap.aliases[n]
    elif cmap.pattern is not None:
        mt = cmap.pattern.fullmatch(n)
        if mt is None:
            return None
        n = mt.group("id").upper()
        if "side" in mt.groupdict() and mt.group("side"):
            side = "right" if mt.group("side").upper().strip("_-") in ("R", "RIGHT") else "left"
    if n in cmap.aliases:
        n = cmap.aliases[n]
    if cmap.prefix and n.startswith(cmap.prefix):
        n = n[len(cmap.prefix):]
    if cmap.right_suffix and n.endswith(cmap.right_suffix) and len(n) > len(cmap.right_suffix):
        n, side = n[: -len(cmap.right_suffix)], "right"
    if n in cmap.aliases:
        n = cmap.aliases[n]
    return (n, side) if re.fullmatch(r"[A-Z0-9_.]+", n) else None


def _marked(name: str, rid: tuple[str, str], cmap: CadMap) -> bool:
    """True when a CAD name is explicitly a hardpoint name: an alias, a pattern match, the prefix, or a sheet ID."""
    n = _norm(name)
    return (n in cmap.aliases or cmap.pattern is not None or bool(cmap.prefix and n.startswith(cmap.prefix))
            or bool(SHEET_ID.match(rid[0])))


# ---------------------------------------------------------------------------------------------- report

@dataclass
class CadImportReport:
    """Outcome of a CAD import: error ``issues`` (with s12 status), ``warnings``, the per-point table
    (``points``: id -> {xyz, how, shape, side}), ``fits``, unit information, ``diff`` against the previous file,
    the generated ``documents`` and, after writing, ``written``."""

    issues: list[Issue] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    points: dict[str, dict[str, Any]] = field(default_factory=dict)
    fits: dict[str, dict[str, Any]] = field(default_factory=dict)
    units: dict[str, Any] = field(default_factory=dict)
    checks: dict[str, Any] = field(default_factory=dict)
    diff: list[dict[str, Any]] = field(default_factory=list)
    documents: dict[str, dict[str, Any]] = field(default_factory=dict)
    written: dict[str, str] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return not self.issues

    def error(self, msg: str, status: Status = Status.INPUT_OUT_OF_RANGE) -> None:
        self.issues.append(Issue(status, msg))

    def to_markdown(self) -> str:
        """Human-readable import report."""
        L = ["# CAD import report", ""]
        L += [f"- {k}: {v}" for k, v in self.units.items()]
        L += ["", f"**{'OK' if self.ok else 'REJECTED'}**: {len(self.issues)} error(s), {len(self.warnings)} "
              "warning(s).", ""]
        L += [f"- error [{i.status.value}]: {i.message}" for i in self.issues]
        L += [f"- warning: {w}" for w in self.warnings]
        if self.fits:
            L += ["", "| fitted point | shape | type | radius (mm) | RMS residual (mm) | max residual (mm) | "
                  "samples |", "|---|---|---|---|---|---|---|"]
            for k, f in self.fits.items():
                L.append(f"| {k} | {f['shape']} | {f['type']} | {f['radius_mm']:.3f} | {f['rms_mm']:.2e} | "
                         f"{f['max_mm']:.2e} | {f['n_samples']} |")
        for k, v in self.checks.items():
            L.append(f"- check {k}: {v}")
        if self.diff:
            moved = [d for d in self.diff if not d["moved_mm"] <= 1e-6]
            L += ["", f"Change since the previous file (reference frame, mm): {len(moved)} of {len(self.diff)} "
                  "points moved by more than 1e-6 mm.", ""]
            if moved:
                L += ["| point | dx | dy | dz | moved |", "|---|---|---|---|---|"]
            for d in moved:
                L.append(f"| {d['point']} | {d['d'][0]:+.3f} | {d['d'][1]:+.3f} | {d['d'][2]:+.3f} | "
                         f"{d['moved_mm']:.3f} |")
        return "\n".join(L) + "\n"


# ---------------------------------------------------------------------------------------------- collecting points

def _collect(shapes: list, cmap: CadMap, scale: float, rep: CadImportReport) -> dict[tuple[str, str], Arr]:
    """Named points (id, side) -> xyz (mm, CAD frame) from the STEP shapes; duplicates and unknown names
    reported."""
    found: dict[tuple[str, str], list[tuple[Arr, str]]] = {}
    for ns in shapes:
        if len(ns.vertices) != 1 or ns.n_edges or ns.n_faces:
            continue
        # instance name first, then the part name; a name that carries the hardpoint mark (alias, pattern,
        # prefix or sheet ID) wins over one that merely looks like a key, so a CAD-generated instance name such
        # as INST_7 does not hide the part name HP_LBJ (review phase 3 #3)
        cands = [(nm, r) for nm in ns.names if (r := resolve_name(nm, cmap)) is not None]
        if not cands:
            continue
        rid = next((r for nm, r in cands if _marked(nm, r, cmap)), cands[0][1])
        found.setdefault(rid, []).append((scale * ns.vertices[0], "/".join(ns.path)))
    out = {}
    tol = float(cmap.checks["duplicate_tol_mm"])
    for rid, lst in found.items():
        if len(lst) > 1:
            spread = max(float(np.linalg.norm(p - lst[0][0])) for p, _ in lst)
            where = ", ".join(w for _, w in lst)
            if spread > tol:
                rep.error(f"duplicate name {rid[0]} ({rid[1]}) at {len(lst)} places {spread:.3f} mm apart: {where}",
                          Status.INCONSISTENT_INPUT)
                continue
            rep.warnings.append(f"name {rid[0]} ({rid[1]}) appears {len(lst)} times at the same position: {where}")
        out[rid] = lst[0][0]
        rep.points[f"{rid[0]}{'' if rid[1] == 'left' else ' (right)'}"] = {"xyz": [float(v) for v in lst[0][0]],
                                                                          "how": "named point", "shape": lst[0][1]}
    return out


def _fits(shapes: list, cmap: CadMap, scale: float, pts: dict[tuple[str, str], Arr], rep: CadImportReport) -> None:
    """Fallback fitting (sphere centre or cylinder axis ∩ mid-plane) for points listed under ``fits``."""
    from suspkin.cad.step import fit_cylinder_midpoint, fit_sphere

    for pid, spec in cmap.fits.items():
        cand = [ns for ns in shapes if ns.n_faces and (spec["shape"] in ns.names or spec["shape"] in ns.path)]
        if not cand:
            if (pid, "left") not in pts:
                rep.error(f"fit {pid}: no shape named '{spec['shape']}' with faces in the STEP file")
            continue
        fn = fit_sphere if spec["type"] == "sphere" else fit_cylinder_midpoint
        f = fn(cand[0].shape)
        if f is None:
            rep.error(f"fit {pid}: shape '{spec['shape']}' has no {spec['type']} face")
            continue
        P = scale * f.point
        info = {"shape": spec["shape"], "type": f.kind, "radius_mm": scale * f.radius, "rms_mm": scale * f.rms_mm,
                "max_mm": scale * f.max_mm, "n_samples": f.n_samples, "point": [float(v) for v in P]}
        rep.fits[pid] = info
        if info["rms_mm"] > float(cmap.checks["fit_rms_max_mm"]):
            rep.error(f"fit {pid}: RMS residual {info['rms_mm']:.3g} mm exceeds {cmap.checks['fit_rms_max_mm']} mm "
                      f"(shape '{spec['shape']}' is not a clean {spec['type']})")
            continue
        if (pid, "left") in pts:
            dd = float(np.linalg.norm(pts[(pid, "left")] - P))
            info["named_point_distance_mm"] = dd
            rep.warnings.append(f"{pid}: named point and {spec['type']} fit both present, {dd:.3f} mm apart; "
                                "the named point is used")
        else:
            pts[(pid, "left")] = P
            rep.points[pid] = {"xyz": info["point"], "how": f"{spec['type']} fit", "shape": spec["shape"]}


def _units(path: Path, cmap: CadMap, rep: CadImportReport) -> float:
    """Scale applied to OpenCascade's millimetres: 1 unless ``units`` overrides a mislabelled file."""
    from suspkin.cad.step import step_length_unit

    label, mm = step_length_unit(path)
    rep.units = {"step_file": path.name, "step_length_unit": label,
                 "note": "OpenCascade converts the file unit to mm on reading"}
    if cmap.units == "auto":
        if mm is None:
            rep.warnings.append(f"STEP length unit '{label}' not recognised; OpenCascade's conversion is trusted")
        rep.units["used"] = f"{label} (from the file)"
        return 1.0
    if mm is None:
        rep.error(f"units override '{cmap.units}' needs a recognised STEP length unit, found '{label}'")
        return 1.0
    s = UNITS[cmap.units] / mm
    rep.units["used"] = f"{cmap.units} (override of the file's '{label}', scale {s:g})"
    if s != 1.0:
        rep.warnings.append(f"units override: the file says '{label}' but its numbers are read as {cmap.units}")
    return s


def _unit_hint(pts: dict[tuple[str, str], Arr], rep: CadImportReport) -> None:
    """Hardpoints of one corner span roughly 50–1000 mm: a median spacing far outside that is a unit error."""
    P = np.array([p for (_, s), p in pts.items() if s == "left"])
    if len(P) < 3:
        return
    d = np.linalg.norm(P[:, None] - P[None], axis=2)[np.triu_indices(len(P), 1)]
    med = float(np.median(d))
    rep.checks["median_point_spacing_mm"] = round(med, 3)
    if not 10.0 <= med <= 5000.0:
        rep.error(f"the points look like the wrong length unit: median spacing {med:.4g} mm (expected 10-5000 mm); "
                  "set units: in the map file if the STEP header is wrong")


# ---------------------------------------------------------------------------------------------- documents

def _workbook_documents(pts: dict[tuple[str, str], Arr], cmap: CadMap, rep: CadImportReport,
                        step_name: str, step_sha: str) -> None:
    """The xlsx importer's conversion on the workbook with its point coordinates replaced by the CAD points."""
    from suspkin.io import xlsx_import as xi

    sheet = xi.read_suspension_sheet(cmap.workbook)  # type: ignore[arg-type]
    newpts = {}
    for sid, sp in sheet.points.items():
        xyz = pts.get((sid, "left"))
        newpts[sid] = dataclasses.replace(sp, xyz=None if xyz is None else tuple(float(v) for v in xyz),
                                          source="CAD (STEP)" if xyz is not None else sp.source)
    for (pid, side), _ in pts.items():
        if side == "left" and SHEET_ID.match(pid) and pid not in sheet.points:
            rep.warnings.append(f"{pid} is not a row of the workbook: ignored")
    setup = [dataclasses.replace(it, value="mm") if it.item.lower().startswith("units of the coordinates") else it
             for it in sheet.setup]
    sheet = dataclasses.replace(sheet, points=newpts, setup=setup)
    c = xi._Collector(_Shim(rep))
    R, units, axes = xi._frame(sheet, c)
    if R is None:
        return
    axles = cmap.axles or [a for a, pre in (("front", "F"), ("rear", "R"))
                           if any(p.startswith(pre) and s == "left" for p, s in pts)]
    if not axles:
        rep.error("no ULM019 sheet ID (F01-F22, R01-R21) found among the STEP names")
        return
    for axle in axles:
        doc = xi._corner_doc(sheet, axle, R, units, axes, cmap.alignment, c)
        if doc is not None:
            rep.documents[axle] = doc
    xi._add_derived(rep.documents, R, units)
    if not rep.ok:
        return
    for axle, doc in rep.documents.items():
        rep.checks[axle] = xi._import_checks(doc, R, units, c)
        doc["source"] = f"{step_name} (sha256 {step_sha[:16]}) with the Setup sheet of {Path(sheet.path).name}, " \
                        "imported by suspkin.cad"
        doc["provenance"].update({"importer": "suspkin.cad (frame and checks of suspkin.io.xlsx_import)",
                                  "step_file": step_name, "step_sha256": step_sha, "checks": rep.checks[axle],
                                  "fits": rep.fits, "units": rep.units})


class _Shim:
    """Lets the xlsx importer's collector write into a CAD report."""

    def __init__(self, rep: CadImportReport) -> None:
        self.issues, self.warnings = rep.issues, rep.warnings


def _template_documents(pts: dict[tuple[str, str], Arr], cmap: CadMap, rep: CadImportReport, step_name: str,
                        step_sha: str) -> None:
    """The template YAML with its typed points replaced by the CAD points (template frame and units)."""
    doc = yaml.safe_load(Path(cmap.template).read_text(encoding="utf-8"))  # type: ignore[arg-type]
    conv = _check_conventions(doc.get("conventions"), rep.issues)
    if conv is None:
        return
    s_unit = UNITS[conv[1]]
    blocks = [b for b in doc.get("corners", []) if isinstance(b, Mapping)]
    multi = len(blocks) > 1
    used = set()
    for b in blocks:
        cid = str(b.get("id"))
        sids = {k: str(v.get("sheet_id", "")).upper() for k, v in ((b.get("provenance") or {}).get("points")
                                                                     or {}).items() if isinstance(v, Mapping)}
        for sec, required in (("points", True), ("extra_points", False)):
            for key in list((b.get(sec) or {})):
                names = [f"{cid}.{key}".upper()] if multi else [key.upper()]
                sid = sids.get(CAD_KEY_OF.get(key, key)) if not multi else None
                # a sheet row stands for SP / GROUND only when the file has no separate CAD point for it
                if sid and not (sec == "points" and CAD_ALIASES.get(key) in (b.get("extra_points") or {})):
                    names.append(sid)
                hit = next((n for n in names if (n, "left") in pts), None)
                if hit is None:
                    if required:
                        rep.error(f"{cid}: point {key} ({' or '.join(names)}) is not in the STEP file")
                    else:
                        rep.warnings.append(f"{cid}: extra point {key} not in the STEP file; kept from the template")
                    continue
                used.add(hit)
                b[sec][key] = [float(round(v / s_unit, 10)) + 0.0 for v in pts[(hit, "left")]]
    for (pid, side) in pts:
        if side == "left" and pid not in used:
            rep.warnings.append(f"STEP point {pid} is not a point of the template: ignored")
    doc["source"] = f"{step_name} (sha256 {step_sha[:16]}) on the template {Path(cmap.template).name}, imported by " \
                    "suspkin.cad"
    doc.setdefault("provenance", {})
    doc["provenance"] = dict(doc["provenance"], importer="suspkin.cad", step_file=step_name, step_sha256=step_sha,
                             template=str(Path(cmap.template).name), fits=rep.fits, units=rep.units)
    rep.documents[str(doc.get("axle") or "corner")] = doc


#: Extra points that stand for a sheet row (inverse of CAD_ALIASES).
CAD_KEY_OF = {v: k for k, v in CAD_ALIASES.items()}


# ---------------------------------------------------------------------------------------------- checks

def _sanity(rep: CadImportReport, cmap: CadMap) -> dict[str, HardpointFile]:
    """Load every document; link lengths, track, wheelbase, s06 model input checks."""
    from suspkin.model.corner import build_corner

    files: dict[str, HardpointFile] = {}
    lo, hi = (float(v) for v in cmap.checks["link_length_mm"])
    for ax, doc in rep.documents.items():
        try:
            hf = load_hardpoints_dict(doc, f"CAD import ({ax})")
        except ValueError as exc:
            rep.error(f"{ax}: imported points do not form a valid corner: {exc}")
            continue
        files[ax] = hf
        for cid, c in hf.corners.items():
            if c.mirrored:
                continue
            # links only: two points on an axis (pivot, rocker, spin axis) may be close (a rocker's two bearings);
            # the loader already rejects any pair under 1 mm
            bad = [f"{i}-{j} {np.linalg.norm(c.points[j] - c.points[i]):.1f}" for i, j, what in link_pairs(c.topology)
                   if "axis" not in what and not lo <= float(np.linalg.norm(c.points[j] - c.points[i])) <= hi]
            if bad:
                rep.error(f"{ax} {cid}: link lengths outside [{lo:g}, {hi:g}] mm (wrong units or a misnamed point?): "
                          f"{', '.join(bad)}")
            for iss in build_corner(c).input_checks():
                if not any(iss.message in i.message for i in rep.issues):
                    rep.error(f"{ax} {cid}: {iss.message}", iss.status)
            track = 2.0 * float(c.points["WC"][1])
            tlo, thi = (float(v) for v in cmap.checks["track_mm"])
            rep.checks[f"{ax}_track_mm"] = round(track, 3)
            if not tlo <= track <= thi:
                rep.error(f"{ax} {cid}: track 2·y_WC = {track:.1f} mm outside [{tlo:g}, {thi:g}] mm")
    if {"front", "rear"} <= set(files):
        wf = next(c for c in files["front"].corners.values() if not c.mirrored).points["WC"]
        wr = next(c for c in files["rear"].corners.values() if not c.mirrored).points["WC"]
        wb = float(wf[0] - wr[0])
        rep.checks["wheelbase_mm"] = round(wb, 3)
        wlo, whi = (float(v) for v in cmap.checks["wheelbase_mm"])
        if not wlo <= wb <= whi:
            rep.error(f"wheelbase {wb:.1f} mm outside [{wlo:g}, {whi:g}] mm")
    return files


def _symmetry(pts: dict[tuple[str, str], Arr], rep: CadImportReport, cmap: CadMap) -> None:
    """Right-side points mirrored onto the left (s01 M = diag(1, −1, 1) in the reference frame) against the left."""
    right = {pid: p for (pid, s), p in pts.items() if s == "right"}
    if not right:
        return
    convs = {ax: d["conventions"] for ax, d in rep.documents.items()}
    tol = float(cmap.checks["symmetry_tol_mm"])
    worst = []
    for pid, pr in right.items():
        pl = pts.get((pid, "left"))
        if pl is None:
            rep.warnings.append(f"right-side point {pid} has no left partner")
            continue
        ax = "rear" if pid.startswith("R") and SHEET_ID.match(pid) else ("front" if SHEET_ID.match(pid) else None)
        conv = convs.get(ax) if ax else next(iter(convs.values()), None)
        if conv is None:
            continue
        iss: list[Issue] = []
        fr, un, off = _check_conventions(conv, iss)  # type: ignore[misc]
        s = UNITS[un]
        ref = to_reference({"L": pl / s, "R": pr / s}, fr, un, off)
        d = float(np.linalg.norm(mirror_right_to_left({"R": ref["R"]})["R"] - ref["L"]))
        worst.append((d, pid))
    worst.sort(reverse=True)
    rep.checks["left_right_max_mm"] = round(worst[0][0], 4) if worst else None
    flagged = [f"{p} {d:.2f} mm" for d, p in worst if d > tol]
    if flagged:
        rep.warnings.append(f"left/right asymmetry above {tol:g} mm (mirrored right vs left): {', '.join(flagged)}")


def diff_documents(new: Mapping[str, Any], old_path: str | Path) -> list[dict[str, Any]]:
    """Which points moved between a previous hardpoint file and a new document, and by how much (reference
    frame, mm). Points only in one of them are listed with NaN."""
    old = load_hardpoints_dict(yaml.safe_load(Path(old_path).read_text(encoding="utf-8")), str(old_path))
    newf = load_hardpoints_dict(new, "<new>")
    out = []
    for cid, cn in newf.corners.items():
        co = old.corners.get(cid)
        if co is None or cn.mirrored:
            continue
        for sec in ("points", "extra_points"):
            pn, po = getattr(cn, sec), getattr(co, sec)
            for k in sorted(set(pn) | set(po)):
                if k in pn and k in po:
                    d = pn[k] - po[k]
                    out.append({"corner": cid, "point": k, "d": [float(v) for v in d],
                                "moved_mm": float(np.linalg.norm(d))})
                else:
                    out.append({"corner": cid, "point": k, "d": [math.nan] * 3, "moved_mm": math.nan,
                                "note": "only in the new file" if k in pn else "only in the previous file"})
    return out


# ---------------------------------------------------------------------------------------------- public API

def cad_import(step: str | Path, cmap: CadMap | str | Path | None = None, out: str | Path | None = None,
               previous: str | Path | None = None) -> CadImportReport:
    """Import named hardpoints from a STEP file (see the module docstring).

    ``out``: the YAML to write (a file for one axle; for both axles ``<stem>_front.yaml`` and ``_rear.yaml`` next
    to it). ``previous``: the hardpoint file to diff against (default: ``out`` when it exists). Files are written
    only when there is no error. Raises ``ImportError`` without OpenCascade."""
    from suspkin.cad.step import read_step

    cm = cmap if isinstance(cmap, CadMap) else load_cadmap(cmap)
    rep = CadImportReport()
    step = Path(step)
    if cm.mode == "template" and cm.template is None:
        if previous is None and (out is None or not Path(out).exists()):
            raise CadMapError("template mode needs a template hardpoint file (map 'template:', or --previous)")
        cm = dataclasses.replace(cm, template=Path(previous) if previous is not None else Path(out))  # type: ignore
    sha = hashlib.sha256(step.read_bytes()).hexdigest()
    scale = _units(step, cm, rep)
    shapes = read_step(step)
    pts = _collect(shapes, cm, scale, rep)
    _fits(shapes, cm, scale, pts, rep)
    rep.units["named_points"] = sum(1 for v in rep.points.values() if v["how"] == "named point")
    _unit_hint(pts, rep)
    if cm.mode == "workbook":
        _workbook_documents(pts, cm, rep, step.name, sha)
    else:
        _template_documents(pts, cm, rep, step.name, sha)
    if rep.ok:
        _sanity(rep, cm)
        _symmetry(pts, rep, cm)
    prev = Path(previous) if previous is not None else (Path(out) if out is not None and Path(out).exists() else None)
    if rep.ok and prev is not None and len(rep.documents) == 1:
        rep.diff = diff_documents(next(iter(rep.documents.values())), prev)
        tol = float(cm.checks["change_tol_mm"])
        moved = [d for d in rep.diff if not (d["moved_mm"] <= tol)]
        rep.checks["changed_points"] = len(moved)
        if moved:
            rep.warnings.append("changed since the previous file: " + ", ".join(
                f"{d['point']} {d['moved_mm']:.3f} mm" if math.isfinite(d["moved_mm"]) else f"{d['point']} "
                f"({d['note']})" for d in moved))
    if rep.ok and out is not None:
        _write(rep, Path(out))
    return rep


def _write(rep: CadImportReport, out: Path) -> None:
    from suspkin.io.xlsx_import import dump_document

    out.parent.mkdir(parents=True, exist_ok=True)
    for ax, doc in rep.documents.items():
        f = out if len(rep.documents) == 1 else out.with_name(f"{out.stem}_{ax}{out.suffix or '.yaml'}")
        if "workbook" in doc.get("provenance", {}):
            txt = dump_document(doc).replace("Generated by suspkin.io.xlsx_import", "Generated by suspkin.cad")
        else:
            txt = "# Generated by suspkin.cad from a STEP file - do not edit by hand.\n" + yaml.safe_dump(
                dict(doc), sort_keys=False, width=120)
        f.write_text(txt, encoding="utf-8")
        rep.written[ax] = str(f)


# ---------------------------------------------------------------------------------------------- export

def export_points(yaml_path: str | Path, names: str = "auto", both_sides: bool = False
                  ) -> list[dict[str, Any]]:
    """The hardpoints of a YAML as rows {name, key, sheet_id, corner, side, xyz} in the file's own frame and units
    (the CAD frame for the ULM019 files), as the CAD export writes them.

    ``names``: 'sheet' (spreadsheet IDs from the provenance, F06), 'key' (LBJ, or FL.LBJ with several corners) or
    'auto' (sheet IDs when every point has one). With a sheet ID the CAD point of a row is exported (SP_CAD for F02
    and CP_CAD for F03 when present), so a re-import reproduces the file. ``both_sides`` adds the mirrored right
    corner of a symmetric file (suffix _R)."""
    doc = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    hf = load_hardpoints_dict(doc, str(yaml_path))
    iss: list[Issue] = []
    fr, un, off = _check_conventions(doc["conventions"], iss)  # type: ignore[misc]
    rows: list[dict[str, Any]] = []
    blocks = [b for b in doc["corners"] if isinstance(b, Mapping)]
    for b in blocks:
        cid = str(b["id"])
        prov = {k: v for k, v in ((b.get("provenance") or {}).get("points") or {}).items() if isinstance(v, Mapping)}
        sheet = names == "sheet" or (names == "auto" and len(blocks) == 1 and prov
                                     and all(k in prov or k in CAD_KEY_OF or k == "RACK_C"
                                             for k in b.get("points", {})))
        P, X = b.get("points", {}), b.get("extra_points") or {}
        if sheet:
            for key, meta in prov.items():
                sid = str(meta.get("sheet_id", ""))
                src = X.get(CAD_ALIASES.get(key, "")) or P.get(key) or X.get(key)
                if src is not None and sid:
                    rows.append({"name": sid, "key": key, "sheet_id": sid, "corner": cid, "side": b.get("side"),
                                 "xyz": [float(v) for v in src]})
        else:
            pre = f"{cid}." if len(blocks) > 1 else ""
            for sec in (P, X):
                for key, v in sec.items():
                    rows.append({"name": f"{pre}{key}", "key": key, "sheet_id": "", "corner": cid,
                                 "side": b.get("side"), "xyz": [float(x) for x in v]})
    if both_sides:
        mir = []
        for r in rows:
            c = hf.corners[r["corner"]]
            if c.side != "left" or c.mirrored:
                continue
            ref = to_reference({"p": np.asarray(r["xyz"])}, fr, un, off)["p"]
            src = from_reference({"p": mirror_right_to_left({"p": ref})["p"]}, fr, un, off)["p"]
            mir.append(dict(r, name=r["name"] + "_R", side="right", xyz=[float(v) for v in src]))
        rows += mir
    return rows


def cad_export(yaml_path: str | Path, out_step: str | Path, csv_path: str | Path | None = None,
               names: str = "auto", prefix: str = "HP_", unit: str = "mm", both_sides: bool = False) -> list[dict]:
    """Write the hardpoints of a YAML as a STEP file of named points (one part per point, holding one vertex,
    named ``<prefix><name>``, in an assembly per corner) and optionally a CSV for a CAD macro (name, x, y, z in
    the file's frame and units). Returns the rows written. Raises ``ImportError`` without OpenCascade for STEP."""
    from suspkin.cad.step import Node, write_step

    doc = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    s_unit = UNITS[str(doc["conventions"]["units"])]
    rows = export_points(yaml_path, names, both_sides)
    groups: dict[str, Node] = {}
    for r in rows:
        g = groups.setdefault(f"{r['corner']}{'_R' if r['side'] == 'right' and r['name'].endswith('_R') else ''}",
                              Node(f"SUSPKIN_{r['corner']}"))
        g.points[prefix + r["name"]] = s_unit * np.asarray(r["xyz"], float)      # STEP coordinates in mm
    root = Node(f"SUSPKIN_HARDPOINTS_{Path(yaml_path).stem}", children=list(groups.values()))
    write_step(out_step, root, unit)
    if csv_path is not None:
        write_csv(csv_path, rows, doc, prefix)
    return rows


def write_csv(path: str | Path, rows: list[dict[str, Any]], doc: Mapping[str, Any], prefix: str = "HP_") -> Path:
    """CSV for a CAD macro: one row per point, name and coordinates in the hardpoint file's frame and units."""
    conv = doc["conventions"]
    with open(path, "w", newline="", encoding="utf-8") as fh:
        fh.write(f"# suspkin hardpoints from {doc.get('name', '')}\n")
        fh.write(f"# frame: {conv.get('frame')} {conv.get('cad_axes', '')}; units: {conv.get('units')}; "
                 f"origin_offset (our origin in these coordinates): {conv.get('origin_offset', [0, 0, 0])}\n")
        fh.write("# columns: name (CAD point name), sheet_id, key (suspkin symbol), corner, side, x, y, z\n")
        w = csv.writer(fh)
        w.writerow(["name", "sheet_id", "key", "corner", "side", "x", "y", "z"])
        for r in rows:
            w.writerow([prefix + r["name"], r["sheet_id"], r["key"], r["corner"], r["side"],
                        *(f"{v:.6f}" for v in r["xyz"])])
    return Path(path)


def schema_check(doc: Mapping[str, Any]) -> bool:
    """True when ``doc`` is a hardpoint document (used by the CLI)."""
    return isinstance(doc, Mapping) and doc.get("schema") == HP_SCHEMA
