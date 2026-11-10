"""Find saved picks again in a revised STEP file.

For every face a pick was made on (``FaceRef``), in this order:

1. the same instance path, occurrence and face index, verified by the full signature (same shape, same place);
2. else a search of the faces of the instance(s) with that path: a unique full-signature match (the part was
   renumbered or reordered), else a unique intrinsic match (same surface type, parameters and area: the same face,
   moved);
3. else "not found". Two or more equally good candidates are "ambiguous" and are never chosen.

A coordinate system is found by name and instance path. The pick is then recomputed with its own mode on the found
face, a stored hit point shifted with the face's centroid (exact for a translated part), and reported as
``unchanged`` (moved less than ``tol_mm``), ``moved`` (with the distance), ``not found``, ``ambiguous`` or
``refused`` (the mode no longer applies, e.g. a sphere remodelled as a B-spline).
"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from suspkin.cad.pick.assembly import (SIG_TOL, Assembly, FaceInfo, FaceRef, intrinsic_match, load_assembly,
                                       position_match)
from suspkin.cad.pick.snap import resnap


def find_face(asm: Assembly, ref: FaceRef, tol: Mapping[str, float] = SIG_TOL) -> dict[str, Any]:
    """Locate a face of an old assembly in ``asm`` (see the module docstring). Returns {status: 'found' |
    'not found' | 'ambiguous', face (FaceInfo), method, candidates, message}."""
    insts = asm.find_instances(ref.instance)
    if not insts:
        return {"status": "not found", "message": f"instance path '{ref.instance}' is not in the revised file"}
    sig = ref.signature
    if not sig:
        return {"status": "not found", "message": "the stored face reference has no signature to verify"}
    primary = asm.face(ref)
    if primary is not None and intrinsic_match(primary.signature, sig, tol) and \
            position_match(primary.signature, sig, tol):
        return {"status": "found", "face": primary, "method": "instance path + face index, signature verified"}
    full: list[FaceInfo] = []
    intr: list[FaceInfo] = []
    for inst in insts:
        for f in asm.faces[inst.first_face: inst.first_face + inst.n_faces]:
            if intrinsic_match(f.signature, sig, tol):
                intr.append(f)
                if position_match(f.signature, sig, tol):
                    full.append(f)

    def names(fs: list[FaceInfo]) -> list[str]:
        return [f"{asm.instances[f.instance].path}#{asm.instances[f.instance].occurrence} face {f.index}" for f in fs]
    if len(full) == 1:
        return {"status": "found", "face": full[0], "method": "signature search in the instance (same place)"}
    if len(full) > 1:
        return {"status": "ambiguous", "candidates": names(full),
                "message": f"{len(full)} faces match the signature at the same place: {', '.join(names(full))}"}
    if len(intr) == 1:
        how = ("instance path + face index, same shape (moved)" if primary is not None and intr[0].id == primary.id
               else "signature search in the instance (same shape, moved)")
        return {"status": "found", "face": intr[0], "method": how}
    if len(intr) > 1:
        return {"status": "ambiguous", "candidates": names(intr),
                "message": f"{len(intr)} faces of the same shape, none at the old place: {', '.join(names(intr))}; "
                           "not guessed, pick again"}
    return {"status": "not found",
            "message": f"no face of the same shape ({sig.get('surface')}, {sig.get('params')}) in '{ref.instance}'"}


def _relocate_recipe(asm: Assembly, recipe: Mapping[str, Any], tol: Mapping[str, float]) -> dict[str, Any]:
    """{status, recipe (new), methods, message, candidates} for one recipe (recursive for combinations)."""
    if "combine" in recipe:
        new = dict(recipe, inputs=[])
        methods = []
        for r in recipe.get("inputs", []):
            sub = _relocate_recipe(asm, r, tol)
            if sub["status"] != "found":
                return sub
            new["inputs"].append(sub["recipe"])
            methods += sub["methods"]
        return {"status": "found", "recipe": new, "methods": methods}
    if "csys" in recipe:
        c = [x for x in asm.csys if x.name == recipe["csys"] and (recipe.get("instance") is None
                                                                  or x.instance == recipe["instance"])]
        if not c:
            return {"status": "not found", "message": f"coordinate system '{recipe['csys']}' not in the revised file"}
        if len(c) > 1 and recipe.get("occurrence") is not None:
            c = [x for x in c if x.occurrence == recipe["occurrence"]] or c
        if len(c) > 1:
            return {"status": "ambiguous", "message": f"coordinate system '{recipe['csys']}' placed {len(c)} times",
                    "candidates": [f"{x.instance}#{x.occurrence}" for x in c]}
        return {"status": "found", "recipe": {"csys": c[0].name, "instance": c[0].instance,
                                              "occurrence": c[0].occurrence}, "methods": ["coordinate system name"]}
    ref = FaceRef.from_dict(recipe["face"])
    hit = find_face(asm, ref, tol)
    if hit["status"] != "found":
        return hit
    f: FaceInfo = hit["face"]
    new = copy.deepcopy(dict(recipe))
    new["face"] = f.ref.to_dict()
    if recipe.get("hit") is not None:
        shift = np.asarray(f.signature["centroid"], float) - np.asarray(ref.signature["centroid"], float)
        new["hit"] = [float(c) for c in np.asarray(recipe["hit"], float) + shift]
    return {"status": "found", "recipe": new, "methods": [hit["method"]]}


def relocate(picks: Any, new_step: str | Path | Assembly, tol_mm: float = 1e-6,
             sig_tol: Mapping[str, float] = SIG_TOL) -> dict[str, Any]:
    """Re-locate every pick of a session (``PickSession``, a ``suspkin.picks/1`` dict or file) in a revised STEP.

    Returns {file, points: {key: {status, distance_mm, old, new, method, message, candidates}}, frame: {...},
    summary: {status: count}, session: a new ``PickSession`` holding the found points (the others are left
    unassigned for the user to pick again)}. Statuses: 'unchanged', 'moved', 'not found', 'ambiguous', 'refused'.
    Never chooses between ambiguous candidates."""
    from suspkin.cad.pick.session import PickSession, load_picks

    if isinstance(picks, PickSession):
        old = picks
    elif isinstance(picks, Mapping):
        old = PickSession.from_picks(picks)
    else:
        old = load_picks(picks)
    asm = new_step if isinstance(new_step, Assembly) else load_assembly(new_step, mesh=False)
    new = PickSession(old.block, corner_id=old.corner_id, side=old.side, axle=old.axle, step=asm, name=old.name,
                      symmetric_partner=old.symmetric_partner, vehicle=old.vehicle)
    new.loaded_radius = old.loaded_radius

    def one(prev_point: np.ndarray, recipe: Mapping[str, Any]) -> tuple[dict[str, Any], Any]:
        rr = _relocate_recipe(asm, recipe, sig_tol)
        row: dict[str, Any] = {"old": [float(c) for c in prev_point]}
        if rr["status"] != "found":
            row.update(status=rr["status"], message=rr.get("message", ""), candidates=rr.get("candidates", []))
            return row, None
        res = resnap(asm, rr["recipe"])
        if not res.ok:
            row.update(status="refused", message=f"face found ({'; '.join(rr['methods'])}) but the snap failed: "
                                                 f"{res.message}")
            return row, None
        d = float(np.linalg.norm(res.point - prev_point))
        st = "unchanged" if d <= tol_mm else "moved"
        row.update(status=st, distance_mm=d, new=[float(c) for c in res.point], method="; ".join(rr["methods"]),
                   message="unchanged" if st == "unchanged" else f"moved {d:.3f} mm")
        return row, res

    rows: dict[str, Any] = {}
    for k, r in old.assignments.items():
        if not r.recipe:
            rows[k] = {"status": "not found", "message": "the stored pick has no recipe",
                       "old": [float(c) for c in r.point]}
            continue
        row, res = one(r.point, r.recipe)
        rows[k] = row
        if res is not None:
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
