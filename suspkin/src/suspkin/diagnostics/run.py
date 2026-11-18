"""Entry points of the setup checker: any corner, axle, vehicle or project, any topology."""
from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Iterable, Mapping

import yaml

from suspkin.diagnostics.checks import CHECKS, NotApplicable
from suspkin.diagnostics.context import CornerContext, VehicleContext
from suspkin.diagnostics.findings import Finding, Report
from suspkin.diagnostics.thresholds import Thresholds, load_thresholds
from suspkin.model.hardpoints import CornerHardpoints, HardpointError, HardpointFile, load_hardpoints, load_hardpoints_dict


def _thresholds(preset: str | None, thresholds: Any, category: Any = None) -> Thresholds:
    """The thresholds object: ``preset`` (else the vehicle's ``category``, else fs) with ``thresholds`` overrides."""
    if isinstance(thresholds, Thresholds):
        return thresholds
    if preset is None and isinstance(category, dict):
        category = category.get("value")
    return load_thresholds(preset or (category if isinstance(category, str) else None), thresholds)


def _preset_source(preset: str | None, thresholds: Any, category: Any) -> str:
    """Where the threshold preset came from (review parity F13: a default preset is said, never silent)."""
    if isinstance(thresholds, Thresholds):
        return getattr(thresholds, "preset_source", "given")
    if isinstance(category, dict):
        category = category.get("value")
    if preset:
        return "--preset"
    if isinstance(category, str):
        return "vehicle.category"
    return "default fs: the vehicle names no category (set vehicle.category or --preset)"


def _with_source(th: Thresholds, src: str) -> Thresholds:
    if not hasattr(th, "preset_source"):
        try:
            object.__setattr__(th, "preset_source", src)
        except (AttributeError, TypeError):
            pass
    return th


def _run(ctx: Any, scope: str, report: Report, only: Iterable[str] | None, skip: Iterable[str] = ()) -> None:
    want = set(only) if only is not None else None
    for cid, chk in CHECKS.items():
        if chk.scope != scope or cid in skip or (want is not None and cid not in want):
            continue
        key = cid if scope == "vehicle" else f"{cid} [{ctx.label}]"
        try:
            found = chk.fn(ctx)
        except NotApplicable as exc:
            report.skipped[key] = str(exc)
            continue
        except Exception as exc:  # noqa: BLE001 - a check must never crash the report (s12): it becomes a finding
            found = [Finding(cid, "warning", f"check could not run: {type(exc).__name__}", None, "", "",
                             {"corner": getattr(ctx, "label", "vehicle")}, str(exc), ["report this input to the tool "
                                                                                       "maintainers"], chk.reference)]
        report.evaluated.append(key)
        report.findings += found


def diagnose_corner(corner: CornerHardpoints, hf: HardpointFile | None = None, preset: str | None = None,
                    thresholds: Any = None, vehicle: Mapping[str, Any] | None = None, only: Iterable[str] | None = None,
                    axle: str | None = None, other_vehicle: Mapping[str, Any] | None = None) -> Report:
    """Every corner check on one corner (any corner topology). ``preset`` fs | club_race | road; ``thresholds`` a
    YAML path or mapping of overrides; ``vehicle`` extra vehicle-block values (wheelbase_mm, cg_height_mm,
    ackermann_intent, damper_travel_mm, …); ``only`` a subset of check ids."""
    cat = (vehicle or {}).get("category") or (hf.vehicle.get("category") if hf else None)
    th = _with_source(_thresholds(preset, thresholds, cat), _preset_source(preset, thresholds, cat))
    ctx = CornerContext(corner, th, hf, axle, dict(vehicle or {}), other_vehicle=dict(other_vehicle or {}))
    rep = Report(f"{(hf.name + ' ') if hf and hf.name else ''}{corner.corner_id}".strip(),
                 meta={"preset": th.preset, "travel": th.travel(), "topology": corner.topology.suspension,
                       "preset_source": getattr(th, "preset_source", "")})
    t0 = time.perf_counter()
    _run(ctx, "corner", rep, only)
    rep.meta["time_s"] = time.perf_counter() - t0
    return rep


def diagnose_file(hf: HardpointFile, preset: str | None = None, thresholds: Any = None,
                  vehicle: Mapping[str, Any] | None = None, only: Iterable[str] | None = None,
                  other_vehicle: Mapping[str, Any] | None = None) -> Report:
    """Corner checks on the left corner of a hardpoint file (both corners when they are typed separately)."""
    cat = (vehicle or {}).get("category") or hf.vehicle.get("category")
    th = _with_source(_thresholds(preset, thresholds, cat), _preset_source(preset, thresholds, cat))
    rep = Report(hf.name or hf.path, meta={"preset": th.preset, "travel": th.travel(),
                                           "preset_source": getattr(th, "preset_source", "")})
    t0 = time.perf_counter()
    seen = []
    for c in hf.corners.values():
        if any(c.points is s.points for s in seen):
            continue                                   # a symmetric partner: same geometry, checked once
        seen.append(c)
        rep.merge(diagnose_corner(c, hf, thresholds=th, vehicle=vehicle, only=only, other_vehicle=other_vehicle))
    rep.meta["time_s"] = time.perf_counter() - t0
    return rep


def diagnose_vehicle(front: HardpointFile | str | Path, rear: HardpointFile | str | Path, preset: str | None = None,
                     thresholds: Any = None, vehicle: Mapping[str, Any] | None = None,
                     only: Iterable[str] | None = None, corners: bool = True) -> Report:
    """Vehicle checks (symmetry, roll stiffness split, roll gradient) plus, with ``corners``, every corner check on
    the front and rear corners."""
    f = front if isinstance(front, HardpointFile) else load_hardpoints(front)
    r = rear if isinstance(rear, HardpointFile) else load_hardpoints(rear)
    cat = (vehicle or {}).get("category") or f.vehicle.get("category")
    th = _with_source(_thresholds(preset, thresholds, cat), _preset_source(preset, thresholds, cat))
    rep = Report(f"vehicle ({f.name or 'front'} / {r.name or 'rear'})", meta={
        "preset": th.preset, "travel": th.travel(), "preset_source": getattr(th, "preset_source", "")})
    ctx = VehicleContext(f, r, th, dict(vehicle or {}))
    if corners:
        # each corner: its own file's block, the project's values per axle on top, the other file's car-level
        # values (CG, wheelbase) as a fallback; never the other axle's springs, dampers or stops
        for hf, other in ((f, r), (r, f)):
            rep.merge(diagnose_file(hf, thresholds=th, vehicle=dict(vehicle or {}), only=only,
                                    other_vehicle=dict(other.vehicle or {})))
    _run(ctx, "vehicle", rep, only)
    return rep


def diagnose_axle(path_or_hp: Any, preset: str | None = None, thresholds: Any = None,
                  only: Iterable[str] | None = None) -> Report:
    """Checks of an axle topology (solid axle, twist beam): mobility, assembly over heave × roll, roll centre,
    roll steer, motion ratio (``suspkin.diagnostics.axle_checks``)."""
    from suspkin.diagnostics.axle_checks import diagnose_axle as _d
    return _d(path_or_hp, _thresholds(preset, thresholds), only)


def validate_check_ids(only: Iterable[str] | str | None) -> list[str] | None:
    """``only`` as a list, or ValueError naming the unknown check ids (review general #4: a typo must not run
    nothing and read as a clean car)."""
    if only is None:
        return None
    from suspkin.diagnostics.axle_checks import REF as _AXLE_IDS
    only = [only] if isinstance(only, str) else list(only)
    known = set(CHECKS) | set(_AXLE_IDS)
    bad = [c for c in only if c not in known]
    if bad:
        raise ValueError(f"unknown check id(s) {bad}; known: {sorted(known)}")
    return only


def diagnose_path(path: str | Path, preset: str | None = None, thresholds: Any = None,
                  only: Iterable[str] | None = None) -> Report:
    """Check whatever ``path`` is: a project (suspkin.project/1: the whole vehicle), a hardpoint file (its corners)
    or an axle file (suspkin.axle/1). Input errors become a critical ``input.load`` finding, never an exception."""
    p = Path(path)
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        return _load_error(str(p), f"cannot read {p}: {exc}")
    schema = doc.get("schema") if isinstance(doc, dict) else None
    try:
        only = validate_check_ids(only)
    except ValueError as exc:
        return _load_error(str(p), str(exc))
    try:
        if schema == "suspkin.axle/1":
            veh = doc.get("vehicle") if isinstance(doc.get("vehicle"), dict) else {}
            th = _thresholds(preset, thresholds, veh.get("category"))      # review general #5: as for corners
            return diagnose_axle(p, None, th, only)
        if schema == "suspkin.project/1" or (isinstance(doc, dict) and "corners" in doc and isinstance(doc["corners"], dict)):
            from suspkin.app.project import load_project
            proj = load_project(p)
            veh = {k: v for k, v in (proj.vehicle or {}).items()}
            ct = doc.get("check_thresholds")
            if thresholds is None and ct:
                thresholds = proj.base_dir / ct
            from suspkin.vehicle.model import is_axle_file
            ends = {ax: f for ax, f in proj.corners.items() if is_axle_file(f)}
            if ends:                                   # a solid axle / twist beam as a vehicle end (parity 2)
                return _diagnose_mixed(proj, ends, preset, thresholds, veh, only)
            from suspkin.alignment.apply import project_aligned, project_files
            refused = alignment_refusal(proj.alignment, str(p))
            if refused is not None:
                return refused
            if project_aligned(proj):                  # the active alignment setup is the car that is checked
                f = project_files(proj)
                rep = diagnose_vehicle(f["front"], f["rear"], preset, thresholds, veh, only)
            else:
                rep = diagnose_vehicle(proj.corners["front"], proj.corners["rear"], preset, thresholds, veh, only)
            return note_alignment(rep, proj.alignment)
        hf = load_hardpoints_dict(doc, str(p))
        return diagnose_file(hf, preset, thresholds, None, only)
    except HardpointError as exc:
        rep = _load_error(str(p), "the hardpoint file does not validate")
        hint = units_hint(doc)
        if hint:
            rep.findings.append(Finding("input.plausibility", "critical", hint, None, "", "a corner spans hundreds of mm",
                                        {"corner": "file", "pose": "input"}, "Every link came out shorter than 1 mm: the "
                                        "coordinates are almost certainly in metres (or inches) while conventions.units "
                                        "says mm.", ["set conventions.units to the units the points were typed in"],
                                        "s01 units, s06 input check 1"))
        for i in exc.issues:
            rep.findings.append(Finding("input.load", "critical", i.message, i.status.value, "", "valid input",
                                        {"corner": "file", "pose": "input"}, "The file was rejected before any check "
                                        "could run; the message names the key.", ["fix the named key and rerun"],
                                        "docs/hardpoint_format.md"))
        return rep
    except Exception as exc:  # noqa: BLE001 - every other input problem is reported, never raised
        return _load_error(str(p), f"{type(exc).__name__}: {exc}")


def alignment_refusal(block: Any, subject: str) -> Report | None:
    """A report that refuses the checks (one critical finding) when the active alignment setup sets a right corner
    apart from its left one and the user has not accepted the symmetric approximation; None otherwise."""
    from suspkin.alignment.apply import active_setup, asymmetry
    name, st = active_setup(block or {})
    asym = asymmetry(st)
    if not asym["corners"] or asym["accepted"]:
        return None
    rep = Report(subject, meta={"alignment": f"setup '{name}'"})
    rep.findings.append(Finding("alignment.asymmetric", "critical", f"setup '{name}': {', '.join(asym['corners'])} "
                                "set apart from the left corner: not checked", None, "", "linked corners",
                                {"corner": ", ".join(asym["corners"]), "pose": "design"}, asym["text"] + ".",
                                ["link the corner in the Alignment panel",
                                 "or choose 'use the left setting for both sides (symmetric approximation)'"],
                                "docs/alignment.md, Symmetry"))
    return rep


def note_alignment(rep: Report, block: Any) -> Report:
    """The active alignment setup in the report's meta (the CLI and the app print it), and an info finding when the
    symmetric approximation was accepted for an unlinked right corner."""
    from suspkin.alignment.apply import active_setup, asymmetry, settings_text
    name, st = active_setup(block or {})
    rep.meta["alignment"] = f"setup '{name}' ({settings_text(st)})"
    asym = asymmetry(st)
    if asym["accepted"]:
        rep.findings.append(Finding("alignment.symmetric_approximation", "info", "symmetric approximation: "
                                    f"{', '.join(asym['corners'])} checked with the left corner's setting", None, "",
                                    "", {"corner": ", ".join(asym["corners"]), "pose": "design"}, asym["text"] + ".",
                                    ["link the corner to check the car as it is set"], "docs/alignment.md, Symmetry"))
    return rep


def _diagnose_mixed(proj: Any, ends: Mapping[str, Any], preset: str | None, thresholds: Any,
                    veh: Mapping[str, Any], only: Iterable[str] | None) -> Report:
    """A project whose front or rear is an axle file: the corner end's corner checks and the axle end's axle checks;
    the vehicle checks (symmetry, roll split, gradient) are built for two corner ends and are reported as not
    applicable, naming ``vehicle.axle_end.mixed_roll_split`` and the vehicle run's roll stiffness (parity 2)."""
    cat = veh.get("category")
    th = _with_source(_thresholds(preset, thresholds, cat), _preset_source(preset, thresholds, cat))
    rep = Report(f"vehicle {proj.name}", meta={"preset": th.preset, "travel": th.travel(),
                                               "preset_source": getattr(th, "preset_source", "")})
    for ax, f in proj.corners.items():
        if ax in ends:
            rep.merge(diagnose_axle(f, None, th, only))
        else:
            rep.merge(diagnose_file(load_hardpoints(f), thresholds=th, vehicle=dict(veh), only=only))
    for cid, chk in CHECKS.items():
        if chk.scope == "vehicle" and (only is None or cid in set(only)):
            rep.skipped[cid] = ("the vehicle checks need two corner ends; this car has an axle-level end (the roll "
                                "split and gradient of a mixed car: project run vehicle_motion with roll_stiffness, "
                                "or vehicle.axle_end.mixed_roll_split)")
    return rep


def units_hint(doc: Any) -> str:
    """A units diagnosis for a rejected file: the points of a corner spanning less than 5 units in a file labelled mm
    (a car typed in metres), or more than 20 000 (micrometres)."""
    import numpy as np
    try:
        units = str(doc["conventions"]["units"])
        spans = []
        for c in doc["corners"]:
            pts = np.array([np.asarray(v, float) for v in c["points"].values()])
            spans.append(float(np.max(np.ptp(pts, axis=0))))
    except (KeyError, TypeError, ValueError, IndexError):
        return ""
    if not spans:
        return ""
    s = max(spans)
    if units == "mm" and s < 5.0:
        return f"the corner spans only {s:.3g} mm: the points look like metres (conventions.units says mm)"
    if units == "m" and s > 20.0:
        return f"the corner spans {s:.3g} m: the points look like mm (conventions.units says m)"
    return ""


def _load_error(subject: str, msg: str) -> Report:
    rep = Report(subject)
    rep.findings.append(Finding("input.load", "critical", msg, None, "", "", {"corner": "file", "pose": "input"},
                                "The input could not be loaded, so nothing was checked.", ["fix the file and rerun"],
                                "docs/hardpoint_format.md"))
    rep.evaluated.append("input.load")
    return rep


__all__ = ["validate_check_ids", "diagnose_corner", "diagnose_file", "diagnose_vehicle", "diagnose_axle", "diagnose_path"]
