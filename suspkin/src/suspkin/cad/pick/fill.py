"""Points from another file for the STEP import: read a hardpoint source and bring its points into the STEP file's axes.

A STEP file rarely holds every hardpoint (a tie rod or a rack left out of the CAD). The team usually has the missing
numbers in another file: a hardpoint YAML (``suspkin.hardpoints/1``, any frame, units and origin), a project
(``suspkin.project/1``, its front and rear files) or the team workbook (``python -m suspkin import-xlsx``, read with
``suspkin.io.xlsx_import``). ``read_source`` loads any of them into vehicle axes (ISO 8855, mm, each corner on its
own side); the STEP import maps them into the STEP file's axes with its confirmed frame and origin, and ``rigid_fit``
then aligns them by the points both hold (a least-squares rotation and translation, never a scale: the two origins
and the frame details may differ), with its RMS and the worst points.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml

#: an RMS of the alignment above this (mm) says the file is not this car (or not this version of it)
FIT_RMS_MAX_MM = 2.0
MIRROR = np.array([1.0, -1.0, 1.0])


class FillError(ValueError):
    """A hardpoint source that cannot be used (a user-facing message)."""


def _axle_of(hf: Any, cid: str, given: str | None) -> str | None:
    if given in ("front", "rear"):
        return given
    if hf.axle in ("front", "rear"):
        return str(hf.axle)
    c = cid.upper()
    if c.startswith("F"):
        return "front"
    if c.startswith("R"):
        return "rear"
    return None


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
        out.append({"axle": ax, "side": side, "id": cid, "points": pts})
    return out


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
    if suf in (".xlsx", ".xlsm"):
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
    return {"name": p.name, "path": str(p), "kind": kind, "corners": corners, "notes": notes}


def rigid_fit(src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]]) -> dict[str, Any]:
    """The rotation R and translation t that put ``src`` on ``dst`` (R src + t, least squares, Kabsch; no
    reflection, no scale), with the RMS and every residual (mm). ``ok`` is False with ``why`` when the points do not
    fix a rigid motion (fewer than three, or all on one line)."""
    A, B = np.asarray(src, float).reshape(-1, 3), np.asarray(dst, float).reshape(-1, 3)
    n = len(A)
    if n < 3:
        return {"ok": False, "why": f"only {n} point(s) in both the STEP file and the file (3 needed)"}
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    sv = np.linalg.svd(A - ca, compute_uv=False)
    if sv[1] < 1.0:
        return {"ok": False, "why": "the points in both files are on one line: they do not fix the alignment"}
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, float(np.sign(np.linalg.det(Vt.T @ U.T))) or 1.0])
    R = Vt.T @ D @ U.T
    t = cb - R @ ca
    res = np.linalg.norm(A @ R.T + t - B, axis=1)
    ang = float(np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0)))))
    return {"ok": True, "R": R, "t": t, "rms_mm": float(np.sqrt(np.mean(res ** 2))), "max_mm": float(res.max()),
            "residuals": res, "n": n, "angle_deg": ang, "shift_mm": float(np.linalg.norm(t + R @ ca - ca))}
