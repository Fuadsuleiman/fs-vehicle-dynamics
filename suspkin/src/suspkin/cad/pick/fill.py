"""Points from another file for the STEP import: read a hardpoint source and bring its points into the STEP file's axes.

A STEP file rarely holds every hardpoint (a tie rod or a rack left out of the CAD). The team usually has the missing
numbers in another file: a hardpoint YAML (``suspkin.hardpoints/1``, any frame, units and origin), a project
(``suspkin.project/1``, its front and rear files), the suspkin hardpoint workbook (``suspkin.io.workbook``) or the
team workbook (``python -m suspkin import-xlsx``, read with ``suspkin.io.xlsx_import``). ``read_source`` loads any
of them into vehicle axes (ISO 8855, mm, each corner on its own side); the STEP import maps them into the STEP file's
axes with its confirmed frame and origin, and ``rigid_fit``
then aligns them by the points both hold (a least-squares rotation and translation, never a scale: the two origins
and the frame details may differ), with its RMS and the worst points.
"""
from __future__ import annotations

import re
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml

#: an RMS of the alignment above this (mm) says the file is not this car (or not this version of it)
FIT_RMS_MAX_MM = 2.0
MIRROR = np.array([1.0, -1.0, 1.0])


class FillError(ValueError):
    """A hardpoint source that cannot be used (a user-facing message)."""


_AXLE_WORDS = {"front": "front", "rear": "rear", "fl": "front", "fr": "front", "rl": "rear", "rr": "rear"}


def _axle_of(hf: Any, cid: str, given: str | None) -> str | None:
    """The axle of a corner: given, the file's ``axle``, else a whole word of the corner id (front, rear, FL, FR, RL,
    RR; 'FL', 'front_left' and 'RR-corner' are recognised, 'Rocker' or 'F1' are not)."""
    if given in ("front", "rear"):
        return given
    if hf.axle in ("front", "rear"):
        return str(hf.axle)
    hits = {_AXLE_WORDS[w] for w in re.split(r"[^a-z0-9]+", cid.lower()) if w in _AXLE_WORDS}
    return hits.pop() if len(hits) == 1 else None


def _corners(hf: Any, axle: str | None = None) -> list[dict[str, Any]]:
    """The corners of a loaded hardpoint file, each on its own side (the loader keeps a left template)."""
    out = []
    for cid, c in hf.corners.items():
        ax = _axle_of(hf, cid, axle)
        if ax is None:
            raise FillError(f"corner {cid}: the file does not say which axle it is (axle: front or rear)")
        side = "right" if c.side == "right" else "left"
        pts = {k: (np.asarray(v, float) * MIRROR if side == "right" else np.asarray(v, float))
               for k, v in c.points.items()}
        out.append({"axle": ax, "side": side, "id": cid, "points": pts,
                    "warnings": [f"{cid}: {w}" for w in getattr(c, "warnings", ())]})
    return out


def _is_suspkin_workbook(p: Path) -> bool:
    """A suspkin hardpoint workbook (``io.workbook``), not the team's old sheet."""
    from suspkin.io.workbook.reader import FORMAT_SUSPKIN, WorkbookError, detect_format
    try:
        return detect_format(p) == FORMAT_SUSPKIN
    except WorkbookError:
        return False


def read_source(path: str | Path) -> dict[str, Any]:
    """The points of a hardpoint source: {name, kind, corners: [{axle, side, id, points {key: ISO 8855 mm, the
    corner's own side}}], notes}. Raises ``FillError`` with a plain message for a file that is not one."""
    from suspkin.model.hardpoints import HardpointError, load_hardpoints, load_hardpoints_dict

    p = Path(str(path)).expanduser()
    if not p.is_file():
        raise FillError(f"no such file: {p}")
    notes: list[str] = []
    corners: list[dict[str, Any]] = []
    suf = p.suffix.lower()
    if suf in (".xlsx", ".xlsm") and _is_suspkin_workbook(p):
        from suspkin.io.workbook.reader import WorkbookError, read_workbook, workbook_to_documents
        try:
            wrep = workbook_to_documents(read_workbook(p))
        except (WorkbookError, KeyError, OSError) as exc:
            raise FillError(f"{p.name}: {exc}") from None
        # the points the workbook gives, in suspkin's frame, even when other rows have errors: only those rows are
        # left out; its problems become the fill's notes
        for cid, pts in wrep.points_mm.items():
            if pts:
                side = "left" if cid in ("FL", "RL") else "right"
                corners.append({"axle": "front" if cid.startswith("F") else "rear", "side": side, "id": cid,
                                "points": {k: np.asarray(v, float) for k, v in pts.items()}, "warnings": []})
        notes += [f"{p.name}: {x.line()}" for x in wrep.problems]
        if not corners:
            raise FillError(f"{p.name}: no hardpoints read: " + "; ".join(x.line() for x in wrep.errors[:3]))
        kind = "workbook"
    elif suf in (".xlsx", ".xlsm"):
        from suspkin.io.xlsx_import import read_suspension_sheet, sheet_to_documents
        try:
            rep = sheet_to_documents(read_suspension_sheet(p))
        except (KeyError, ValueError, OSError) as exc:
            raise FillError(f"{p.name} is not the team workbook (Hardpoints and Setup sheets): {exc}") from None
        if not rep.documents:
            raise FillError(f"{p.name}: no hardpoints read: " + "; ".join(i.message for i in rep.issues[:3]))
        for ax, doc in rep.documents.items():
            try:
                corners += _corners(load_hardpoints_dict(doc, f"{p.name} ({ax})"), ax)
            except HardpointError as exc:
                notes.append(f"{ax} axle of the workbook not used: {exc}")
        kind = "workbook"
    else:
        try:
            doc = yaml.safe_load(p.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
            raise FillError(f"{p.name} cannot be read: {exc}") from None
        schema = doc.get("schema") if isinstance(doc, Mapping) else None
        if schema == "suspkin.project/1":
            from suspkin.app.project import ProjectError, load_project
            try:
                proj = load_project(p)
            except ProjectError as exc:
                raise FillError(f"{p.name}: the project does not load: {exc}") from None
            for ax, f in proj.corners.items():
                try:
                    corners += _corners(load_hardpoints(f), ax)
                except (HardpointError, OSError) as exc:
                    notes.append(f"{ax} axle of the project not used ({Path(f).name}): {exc}")
            kind = "project"
        elif schema == "suspkin.hardpoints/1":
            try:
                corners += _corners(load_hardpoints(p))
            except HardpointError as exc:
                raise FillError(f"{p.name} does not load as a hardpoint file: {exc}") from None
            kind = "hardpoints"
        else:
            raise FillError(f"{p.name} is not a suspkin hardpoint file (suspkin.hardpoints/1), a project "
                            "(suspkin.project/1) or the team workbook (.xlsx)")
    if not corners:
        raise FillError(f"{p.name}: no corner could be read" + (": " + "; ".join(notes) if notes else ""))
    for c in corners:                       # the loader's own doubts (a wheel centre at y < 0 on the left ...)
        notes += [w for w in c.pop("warnings", []) if w not in notes]
    return {"name": p.name, "path": str(p), "kind": kind, "corners": corners, "notes": notes}


#: the shared points must hold a rigid motion in all three directions: their RMS spread across the plane they come
#: closest to (mm). Coplanar points (three of them, or the four wheel centres) cannot tell a mirror image apart
MIN_SPREAD_MM = 5.0
#: both point sets are already in the STEP file's axes (the confirmed frame): the file may only be turned this much
MAX_TURN_DEG = 3.0
#: an origin farther than this from ours (mm) is a different origin: filled only when the user says so
MAX_SHIFT_MM = 50.0
#: the largest single residual of the alignment (mm) before the file is taken as another car or version
FIT_MAX_MM = 3.0
#: the error the alignment may put on a filled point (mm), from the residual and how far the point is from the
#: shared ones (a turn fixed by points 100 mm apart moves a point 500 mm away five times as much)
FILL_ERR_MAX_MM = 3.0


def rigid_fit(src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]],
              fill: Sequence[Sequence[float]] | None = None) -> dict[str, Any]:
    """The rotation R and translation t that put ``src`` on ``dst`` (R src + t, least squares, Kabsch), in mm, for
    two point sets that are already in the same axes (the STEP file's, with the confirmed frame): only a small turn
    and a shift of the origin are expected.

    Refused (``ok`` False, ``why`` in words, ``code``) when the points cannot tell a wrong file apart: fewer than
    three, all on one line or in one plane (``MIN_SPREAD_MM``: a mirror image fits a coplanar set exactly with a
    half turn), a mirror image (the best orthogonal map is a reflection), or a turn above ``MAX_TURN_DEG`` (a file
    mirrored, left and right swapped, or in other axes). ``fill``: the points to be placed (mm), for
    ``fill_err_mm``, the error the alignment can put on the farthest of them. Also returned: rms, max and every
    residual, the turn (deg) and the shift of the centroid (mm). The caller gates rms, max and the shift."""
    A, B = np.asarray(src, float).reshape(-1, 3), np.asarray(dst, float).reshape(-1, 3)
    n = len(A)
    if n < 3:
        return {"ok": False, "code": "few", "why": f"only {n} point(s) in both the STEP file and the file (3 needed)"}
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    spread = np.linalg.svd(A - ca, compute_uv=False) / np.sqrt(n)        # RMS spread along the principal axes
    if spread[1] < MIN_SPREAD_MM:
        return {"ok": False, "code": "line", "why": "the points in both files are (nearly) on one line: they do not "
                                                   "fix the alignment"}
    if spread[2] < MIN_SPREAD_MM:
        return {"ok": False, "code": "plane", "why": "the points in both files are (nearly) in one plane: a mirrored "
                                                    "file would fit them as well"}
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    if float(np.linalg.det(Vt.T @ U.T)) < 0:
        return {"ok": False, "code": "mirror", "why": "the file is a mirror image of the STEP file (left and right "
                                                     "swapped, or a sign flipped)"}
    R = Vt.T @ U.T
    t = cb - R @ ca
    res = np.linalg.norm(A @ R.T + t - B, axis=1)
    ang = float(np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))))
    rms = float(np.sqrt(np.mean(res ** 2)))
    out = {"ok": True, "R": R, "t": t, "rms_mm": rms, "max_mm": float(res.max()), "residuals": res, "n": n,
           "angle_deg": ang, "shift_mm": float(np.linalg.norm(cb - ca)), "spread_mm": [float(x) for x in spread]}
    if fill is not None and len(fill):
        lever = float(np.max(np.linalg.norm(np.asarray(fill, float).reshape(-1, 3) - ca, axis=1)))
        # a residual e at the shared points leaves a turn of about e / spread: at the lever arm it is e * lever / spread
        out["fill_err_mm"] = rms * (1.0 + lever / float(spread[2]))
        out["lever_mm"] = lever
    if ang > MAX_TURN_DEG:
        out.update(ok=False, code="turn", why=f"the file has to be turned {ang:.1f} deg to match (more than "
                                              f"{MAX_TURN_DEG:g} deg): it is mirrored, left and right are swapped, or "
                                              "it is in other axes")
    return out
