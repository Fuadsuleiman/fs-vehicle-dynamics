"""A project's hardpoint files with a named alignment setup applied (the geometry the checks, runs, reports and the
simulation use; docs/alignment.md "Where the alignment goes").

The CAD hardpoint files are never rewritten: the setup lives in the project, and this module applies it on top of
the files (and of any unsaved point edits) each time. The kinematic model of an axle is its left corner with the
right one mirrored, so an axle takes its left corner's settings; per-corner (unlinked) settings of a right corner
are reported per corner (readouts, setup sheet) and named where they are not simulated.
"""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from suspkin.alignment.adjust import AlignmentError, CornerAlignment, adjust_corner
from suspkin.alignment.schema import SETTING_KEYS, axle_adjusters, corner_settings
from suspkin.model.hardpoints import CornerHardpoints, HardpointFile

LEFT = {"front": "FL", "rear": "RL"}
RIGHT = {"front": "FR", "rear": "RR"}


def left_corner(hf: HardpointFile) -> CornerHardpoints:
    cs = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    return cs[0]


def with_points(hf: HardpointFile, edits: Mapping[str, Any]) -> HardpointFile:
    """The file with its left corner's points replaced (reference frame, mm); the right corner is then mirrored."""
    if not edits:
        return hf
    hp = left_corner(hf)
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    for k, v in edits.items():
        pts[k] = np.asarray(v, float)
    return replace(hf, corners={hp.corner_id: replace(hp, points=pts)})


def active_setup(block: Mapping[str, Any] | None, name: str | None = None) -> tuple[str, dict[str, Any]]:
    """(name, settings document) of the named setup (default: the active one; 'baseline' when there is none)."""
    block = block or {}
    nm = name or block.get("active") or "baseline"
    return str(nm), dict((block.get("setups") or {}).get(nm) or {})


def is_baseline(setup: Mapping[str, Any]) -> bool:
    """True when every corner of the setup is at its CAD setting."""
    for c in ("FL", "FR", "RL", "RR"):
        if any(abs(v) > 1e-12 for v in corner_settings(setup, c).values()):
            return False
    return True


def align_axle(hf: HardpointFile, block: Mapping[str, Any] | None, axle: str, setup: Mapping[str, Any],
               edits: Mapping[str, Any] | None = None) -> tuple[dict[str, list[float]], CornerAlignment | None]:
    """The left-template point changes the setup makes on one axle (on top of ``edits``), and the adjusted corner
    (None when the axle is at its CAD settings). Raises AlignmentError."""
    base = left_corner(with_points(hf, edits or {}))
    s = corner_settings(setup, LEFT[axle])
    if not any(abs(v) > 1e-12 for v in s.values()):
        return {}, None
    res = adjust_corner(base, axle_adjusters(block, axle), s)
    return res.moved(base.points), res


def aligned_files(files: Mapping[str, HardpointFile], block: Mapping[str, Any] | None, name: str | None = None,
                  edits: Mapping[str, Mapping[str, Any]] | None = None) -> dict[str, HardpointFile]:
    """{front, rear} hardpoint files with the setup ``name`` (default: active) applied on top of ``edits``."""
    _, st = active_setup(block, name)
    out = {}
    for ax, hf in files.items():
        e = dict((edits or {}).get(ax) or {})
        if isinstance(hf, HardpointFile):
            moved, _ = align_axle(hf, block, ax, st, e)
            e.update(moved)
            out[ax] = with_points(hf, e)
        else:
            out[ax] = hf
    return out


def project_files(project: Any, name: str | None = None) -> dict[str, Any]:
    """A project's {front, rear} hardpoint files (``HardpointFile``) with its active (or the named) alignment setup
    applied; axle files (solid axle, twist beam) as their paths."""
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.vehicle.model import is_axle_file
    files: dict[str, Any] = {}
    for ax in ("front", "rear"):
        p = project.corners[ax]
        files[ax] = p if is_axle_file(p) else load_hardpoints(p)
    return aligned_files(files, getattr(project, "alignment", None) or {}, name)


def snapshot_files(project: Any, name: str | None = None) -> tuple[Path, Path]:
    """The project's hardpoint files with its active (or named) setup applied, written as files (the dynamics builds
    its corner maps from files): ``SUSPKIN_CACHE`` (or ``~/.cache/suspkin``) / ``alignment/<hash>/{front,rear}.yaml``,
    keyed on the source files' bytes and the setup, written once. The CAD files are never touched."""
    import hashlib
    import json
    import os

    from suspkin.app.saving import hardpoints_with_edits, rebase_hardpoint_text, write_atomic
    from suspkin.model.hardpoints import load_hardpoints
    block = getattr(project, "alignment", None) or {}
    _, st = active_setup(block, name)
    src = {ax: Path(project.corners[ax]) for ax in ("front", "rear")}
    h = hashlib.sha256(json.dumps({"adjusters": block.get("adjusters") or {}, "setup": st}, sort_keys=True,
                                  default=str).encode())
    for ax in ("front", "rear"):
        h.update(str(src[ax].resolve()).encode() + b"\0" + src[ax].read_bytes() + b"\0")
    d = Path(os.environ.get("SUSPKIN_CACHE", Path.home() / ".cache" / "suspkin")) / "alignment" / h.hexdigest()[:16]
    out = {ax: d / f"{ax}.yaml" for ax in ("front", "rear")}
    if not all(p.is_file() for p in out.values()):
        for ax in ("front", "rear"):
            moved, _ = align_axle(load_hardpoints(src[ax]), block, ax, st)
            text = hardpoints_with_edits(src[ax], moved)[0]
            write_atomic(out[ax], rebase_hardpoint_text(text, src[ax].parent, d))
    return out["front"], out["rear"]


def project_aligned(project: Any, name: str | None = None) -> bool:
    """True when the project's active (or named) setup changes the CAD geometry."""
    _, st = active_setup(getattr(project, "alignment", None) or {}, name)
    return not is_baseline(st)


def settings_text(setup: Mapping[str, Any]) -> str:
    """A short description of the non-zero settings: 'front camber shims +1.00 mm, toe +0.50 turns'."""
    parts = []
    lab = {"camber_shim_mm": ("camber shims", "mm"), "toe_turns": ("toe", "turns"), "rod_turns": ("rod", "turns"),
           "caster_mm": ("caster spacers", "mm")}
    for ax, c in (("front", "FL"), ("rear", "RL")):
        s = corner_settings(setup, c)
        bits = [f"{lab[k][0]} {v:+.2f} {lab[k][1]}" for k, v in s.items() if abs(v) > 1e-12]
        if bits:
            parts.append(f"{ax} " + ", ".join(bits))
    for c in ("FR", "RR"):
        if c in (setup.get("corners") or {}):
            parts.append(f"{c} unlinked")
    return "; ".join(parts) or "every adjuster as CAD"


def asymmetry(setup: Mapping[str, Any]) -> dict[str, Any]:
    """Right corners set apart from their left corner, whether the user accepted the symmetric approximation
    (``symmetric: true``) and the sentence that says so: {corners, accepted, text}."""
    right = unlinked_right(setup)
    acc = bool(setup.get("symmetric")) and bool(right)
    if not right:
        return {"corners": [], "accepted": False, "text": ""}
    who = ", ".join(right)
    if acc:
        text = (f"Symmetric approximation: {who} set on its own, but the 3D view, the curves, the checks and the "
                "simulation use the left corner's setting for both sides (the user's choice)")
    else:
        text = (f"{who} is set on its own and differs from the left corner: the kinematic model and the simulation "
                "are symmetric, so the checks and the simulation of this setup are refused until the corner is "
                "linked or 'use the left setting for both sides (symmetric approximation)' is chosen")
    return {"corners": right, "accepted": acc, "text": text}


def unlinked_right(setup: Mapping[str, Any]) -> list[str]:
    """Right corners whose settings differ from their axle's left corner (not in the symmetric kinematic model)."""
    out = []
    for ax in ("front", "rear"):
        a, b = corner_settings(setup, LEFT[ax]), corner_settings(setup, RIGHT[ax])
        if any(abs(a[k] - b[k]) > 1e-12 for k in SETTING_KEYS):
            out.append(RIGHT[ax])
    return out


__all__ = ["AlignmentError", "active_setup", "align_axle", "aligned_files", "is_baseline", "left_corner",
           "project_aligned", "project_files", "settings_text", "snapshot_files", "unlinked_right", "with_points",
           "asymmetry"]
