"""Find saved picks again in a revised STEP file, without ever re-targeting a pick to another feature.

Every face reference stores the face's signature and the global placement of its part instance, so the face's
**part-local** signature (centroid, axis, normal, centre in the part's own coordinates) is known. For each face:

1. the instance(s) with the same path: the faces whose part-local signature matches (same surface type,
   parameters and area at the same place in the part). The stored face index is not trusted, only verified; with
   several placed copies of the part, the copy at the old placement wins, else the pick is **ambiguous**;
2. no matching face in an instance that still exists: **changed** ("re-pick needed"): the feature was edited
   (resized, moved within the part, remodelled). A different face of the part is never taken in its place;
3. no instance with that path: a face with the same part-local signature in a part at **the same placement** is a
   **renamed, verify** candidate (reported, never assigned); else **not found**.

The found face is re-snapped with the pick's own mode. The stored hit point is mapped through the part's new
placement M = T_new · T_old⁻¹ (exact for any rigid motion, rotation included), a cylinder end is resolved by
position, and the re-snapped point must equal M applied to the old point (to 1e-6 mm), else the pick is
**changed**. A point is **unchanged** only when it did not move *and* its part did not move; any rotation or
translation of the owning part reports **moved** (with the distance and the rotation angle).
"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from suspkin.cad.pick.assembly import (SIG_TOL, Assembly, FaceInfo, FaceRef, load_assembly, local_match,
                                       placement_change)
from suspkin.cad.pick.snap import resnap

#: the re-snapped point must equal the mapped old point to this (mm)
VERIFY_MM = 1e-6
#: two placements are the same when every entry agrees to this
SAME_PLACEMENT = 1e-6


def _apply(M: np.ndarray, x: Any) -> list[float]:
    return [float(c) for c in M[:3, :3] @ np.asarray(x, float) + M[:3, 3]]


def _faces(asm: Assembly, inst: Any) -> list[FaceInfo]:
    return asm.faces[inst.first_face: inst.first_face + inst.n_faces]


def _name(asm: Assembly, f: FaceInfo) -> str:
    i = asm.instances[f.instance]
    return f"{i.path}#{i.occurrence} face {f.index}"


def find_face(asm: Assembly, ref: FaceRef, tol: Mapping[str, float] = SIG_TOL) -> dict[str, Any]:
    """Locate a face of an old assembly in ``asm`` (see the module docstring). Returns {status: 'found' | 'renamed' |
    'changed' | 'not found' | 'ambiguous', face, method, candidates, message}."""
    if not ref.signature or ref.placement is None:
        return {"status": "not found", "message": "the stored face reference has no signature or part placement "
                                                  "(an older picks file): pick again"}
    T_old = np.asarray(ref.placement, float)
    insts = asm.find_instances(ref.instance)
    if not insts:
        cands = [f for inst in asm.instances if np.max(np.abs(inst.placement - T_old)) <= SAME_PLACEMENT
                 for f in _faces(asm, inst) if local_match(f.signature, inst.placement, ref.signature, T_old, tol)]
        if not cands:
            return {"status": "not found", "message": f"instance path '{ref.instance}' is not in the revised file "
                                                      "(and no part has the same face at the same place)"}
        if len(cands) > 1:
            return {"status": "ambiguous", "candidates": [_name(asm, f) for f in cands],
                    "message": f"'{ref.instance}' is gone and {len(cands)} faces of other parts match at the same "
                               "place: not guessed, pick again"}
        return {"status": "renamed", "face": cands[0], "method": "same face at the same placement under another name",
                "message": f"'{ref.instance}' is gone; the same face at the same place is in "
                           f"'{asm.instances[cands[0].instance].path}': renamed, verify and pick again to accept"}
    cands = [f for inst in insts for f in _faces(asm, inst)
             if local_match(f.signature, inst.placement, ref.signature, T_old, tol)]
    if not cands:
        return {"status": "changed", "message": f"changed: re-pick needed (no face of '{ref.instance}' has the old "
                                                "face's shape at its old place in the part: the feature was edited)"}
    if len(cands) > 1:
        same = [f for f in cands if np.max(np.abs(asm.instances[f.instance].placement - T_old)) <= SAME_PLACEMENT]
        if len(same) != 1:
            return {"status": "ambiguous", "candidates": [_name(asm, f) for f in cands],
                    "message": f"{len(cands)} placed copies of '{ref.instance}' carry this face, none (or several) at "
                               "the old placement: not guessed, pick again"}
        cands = same
    f = cands[0]
    inst = asm.instances[f.instance]
    how = ("instance path + face index, part-local signature verified" if f.index == ref.face
           and inst.occurrence == ref.occurrence else "part-local signature search in the instance (face renumbered "
                                                       "or copies reordered)")
    return {"status": "found", "face": f, "method": how}


def _relocate_recipe(asm: Assembly, recipe: Mapping[str, Any], tol: Mapping[str, float]) -> dict[str, Any]:
    """{status, result (re-snapped), methods, motions [(angle deg, translation mm)], message, candidates}."""
    if not isinstance(recipe, Mapping):
        return {"status": "not found", "message": "malformed recipe"}
    if "combine" in recipe:
        new = dict(recipe, inputs=[])
        methods, motions, renamed = [], [], []
        for r in recipe.get("inputs", []):
            sub = _relocate_recipe(asm, r, tol)
            if sub["status"] not in ("found", "renamed"):
                return sub
            if sub["status"] == "renamed":
                renamed.append(sub["message"])
            new["inputs"].append(sub["result"].recipe)
            methods += sub["methods"]
            motions += sub["motions"]
        if recipe.get("combine") == "turn" and any(m[0] > 1e-9 or m[1] > float(tol.get("placement_mm", 1e-6))
                                                   for m in motions):
            # an upright point turned about its kingpin to a toe: the stored angle belongs to the old upright, and
            # turning a moved upright by it gives another toe; never re-applied: confirm it again
            return {"status": "changed", "message": "changed: an upright point turned about the kingpin to a toe; its "
                                                    "parts moved, so the stored turn no longer gives that toe: "
                                                    "confirm it again from the fresh proposal"}
        res = resnap(asm, new)
        if not res.ok:
            return {"status": "refused", "message": f"inputs found but the combination failed: {res.message}"}
        if renamed:
            return {"status": "renamed", "result": res, "methods": methods, "motions": motions,
                    "message": "; ".join(renamed)}
        return {"status": "found", "result": res, "methods": methods, "motions": motions}
    if recipe.get("mode") == "typed" and "face" not in recipe:
        res = resnap(asm, recipe)
        if not res.ok:
            return {"status": "refused", "message": res.message}
        return {"status": "found", "result": res, "methods": ["typed by the user (not from the CAD geometry)"],
                "motions": []}
    if "csys" in recipe:
        c = [x for x in asm.csys if x.name == recipe["csys"] and (recipe.get("instance") is None
                                                                  or x.instance == recipe["instance"])]
        if len(c) > 1 and recipe.get("occurrence") is not None:
            c = [x for x in c if x.occurrence == recipe["occurrence"]] or c
        if not c:
            return {"status": "not found", "message": f"coordinate system '{recipe['csys']}' not in the revised file"}
        if len(c) > 1:
            return {"status": "ambiguous", "message": f"coordinate system '{recipe['csys']}' placed {len(c)} times",
                    "candidates": [f"{x.instance}#{x.occurrence}" for x in c]}
        res = resnap(asm, {"csys": c[0].name, "instance": c[0].instance, "occurrence": c[0].occurrence})
        mot = []
        if recipe.get("placement") is not None and c[0].placement is not None:
            mot.append(placement_change(recipe["placement"], c[0].placement))
        return {"status": "found", "result": res, "methods": ["coordinate system name"], "motions": mot}
    try:
        ref = FaceRef.from_dict(recipe["face"])
    except (KeyError, TypeError, ValueError):
        return {"status": "not found", "message": "malformed face reference"}
    hit = find_face(asm, ref, tol)
    if hit["status"] not in ("found", "renamed"):
        return hit
    f: FaceInfo = hit["face"]
    T_old = np.asarray(ref.placement, float)
    T_new = asm.instances[f.instance].placement
    M = T_new @ np.linalg.inv(T_old)
    new = copy.deepcopy(dict(recipe))
    new["face"] = f.ref.to_dict()
    if recipe.get("hit") is not None:
        new["hit"] = _apply(M, recipe["hit"])                 # the click, carried rigidly with its part
    if recipe.get("point") is None:
        return {"status": "changed", "message": "the stored pick has no point to verify against: pick again"}
    expected = np.asarray(_apply(M, recipe["point"]))
    res = resnap(asm, new)
    if new.get("end") in ("start", "end") and (not res.ok or np.linalg.norm(res.point - expected) > VERIFY_MM):
        other = dict(new, end="end" if new["end"] == "start" else "start")    # the axis sense flipped on re-export
        r2 = resnap(asm, other)
        if r2.ok and np.linalg.norm(r2.point - expected) <= VERIFY_MM:
            res = r2
    if not res.ok:
        return {"status": "refused", "message": f"face found ({hit['method']}) but the snap failed: {res.message}"}
    off = float(np.linalg.norm(res.point - expected))
    if off > VERIFY_MM:
        return {"status": "changed", "message": f"changed: re-pick needed (the re-snapped point is {off:.3f} mm from "
                                                "the old pick carried with its part)"}
    out = {"status": hit["status"], "result": res, "methods": [hit["method"]],
           "motions": [placement_change(T_old, T_new)]}
    if hit["status"] == "renamed":
        out["message"] = hit["message"]
    return out


def relocate(picks: Any, new_step: str | Path | Assembly, tol_mm: float = 1e-6,
             sig_tol: Mapping[str, float] = SIG_TOL) -> dict[str, Any]:
    """Re-locate every pick of a session (``PickSession``, a ``suspkin.picks/1`` dict or file) in a revised STEP.

    Returns {file, sha256, points: {key: {status, distance_mm, rotation_deg, old, new, method, message,
    candidates}}, frame: {...}, summary: {status: count}, session: a new ``PickSession`` holding the unchanged and
    moved points only}. Statuses: 'unchanged', 'moved', 'changed' (re-pick needed), 'renamed, verify', 'not found',
    'ambiguous', 'refused'. Never chooses between candidates and never re-targets a pick. A picks document that
    cannot be read gives {error: message} with an empty report instead of raising."""
    from suspkin.cad.pick.session import PickSession, load_picks

    try:
        if isinstance(picks, PickSession):
            old = picks
        elif isinstance(picks, Mapping):
            old = PickSession.from_picks(picks)
        else:
            old = load_picks(picks)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        return {"error": f"picks not readable: {exc}", "file": str(new_step), "points": {}, "frame": {},
                "summary": {"error": 1}, "session": None}
    asm = new_step if isinstance(new_step, Assembly) else load_assembly(new_step, mesh=False)
    new = PickSession(old.block, corner_id=old.corner_id, side=old.side, axle=old.axle, step=asm, name=old.name,
                      symmetric_partner=old.symmetric_partner, vehicle=old.vehicle)
    new.loaded_radius = old.loaded_radius
    new.length_scale = old.length_scale
    new.alignment, new.lengths = dict(old.alignment), dict(old.lengths)

    def one(prev_point: np.ndarray, recipe: Mapping[str, Any]) -> tuple[dict[str, Any], Any]:
        rr = _relocate_recipe(asm, recipe, sig_tol)
        row: dict[str, Any] = {"old": [float(c) for c in prev_point]}
        st = rr["status"]
        if st not in ("found", "renamed"):
            row.update(status=st, message=rr.get("message", ""), candidates=rr.get("candidates", []))
            return row, None
        res = rr["result"]
        d = float(np.linalg.norm(res.point - prev_point))
        ang = max((m[0] for m in rr["motions"]), default=0.0)
        moved_part = any(m[0] > 1e-9 or m[1] > tol_mm for m in rr["motions"])
        row.update(distance_mm=d, rotation_deg=ang, new=[float(c) for c in res.point],
                   method="; ".join(rr["methods"]))
        if st == "renamed":
            row.update(status="renamed, verify", message=rr["message"])
            return row, None
        if d <= tol_mm and not moved_part:
            row.update(status="unchanged", message="unchanged")
        else:
            msg = f"moved {d:.3f} mm"
            if ang > 1e-9:
                msg += f" (its part rotated {ang:.3f} deg)"
            elif d <= tol_mm:
                msg += " (its part moved; this point stayed)"
            row.update(status="moved", message=msg)
        return row, res

    rows: dict[str, Any] = {}
    for k, r in list(old.assignments.items()) + [(f"extra.{k}", v) for k, v in old.extra.items()]:
        if not r.recipe:
            rows[k] = {"status": "not found", "message": "the stored pick has no recipe",
                       "old": [float(c) for c in r.point]}
            continue
        row, res = one(r.point, r.recipe)
        rows[k] = row
        if res is not None:
            if k.startswith("extra."):
                new.extra[k[6:]] = res
            else:
                new.assignments[k] = res
    frows: dict[str, Any] = {}
    if old.frame is not None:
        f = old.frame
        kw = {}
        for nm in ("origin", "ground", "centreline", "axle_line"):
            v = getattr(f, nm)
            if v is not None and hasattr(v, "recipe") and v.recipe:
                row, res = one(v.point, v.recipe)
                frows[nm] = row
                kw[nm] = res
            else:
                kw[nm] = v
        if all(r["status"] in ("unchanged", "moved") for r in frows.values()):   # else the user sets it again
            args = ({"rotation": f.R} if f.forward is None else {"forward": f.forward, "up": f.up})
            new.set_frame(**args, **{k: v for k, v in kw.items() if v is not None})
            if new.frame is not None:
                new.frame.preset = f.preset
    summary: dict[str, int] = {}
    for r in list(rows.values()) + list(frows.values()):
        summary[r["status"]] = summary.get(r["status"], 0) + 1
    return {"file": str(asm.path), "sha256": asm.sha256, "points": rows, "frame": frows, "summary": summary,
            "session": new}


def relocation_markdown(rep: Mapping[str, Any]) -> str:
    """A table of a relocation report."""
    L = [f"# Relocation in {Path(rep['file']).name}", "",
         ", ".join(f"{v} {k}" for k, v in sorted(rep["summary"].items())), "",
         "| point | status | distance (mm) | method / message |", "|---|---|---|---|"]
    for k, r in list(rep["points"].items()) + [(f"frame.{k}", v) for k, v in rep["frame"].items()]:
        dist = f"{r['distance_mm']:.3f}" if "distance_mm" in r else ""
        L.append(f"| {k} | {r['status']} | {dist} | {r.get('method') or r.get('message', '')} |")
    return "\n".join(L) + "\n"
