"""The ride height and ground clearance in the app (Kinematics tab: the Ground clearance panel and the Alignment
panel's ride heights; docs/clearance.md).

``GET /api/ground`` gives ``state``: the clearance points (the five defaults first, set or not, then the user's),
their static heights, the front and rear ride height from the floor points, the geometric envelope (point x condition,
the minimum and the condition that sets it), the checks (FS Rules 2026 T2.2.1, T2.2.2, T8.2.1, T2.5.1) and the
car data used. ``POST /api/ground`` takes ``{action, ...}``:

=========  ==========================================================================================================
points     ``{points: [{id?, name?, kind?, xyz?, ride_height?, source?, remove?}], margin_mm?, head_restraint_x_mm?}``:
           the points changed (``suspkin.ground.spec.apply_changes``), saved in the project with File, Save
analyse    ``{loads: bool, tyre: bool}``: the state with the load cases (braking and cornering, a background task)
pose       ``{condition}`` (an envelope condition, ``any:<id>`` for a point's worst combination) or ``{case}`` (a
           load case): the pose for the 3D view (the corners, the body over the ground, every point's height)
pick       ``{part, xyz, lowest}``: a CAD vertex of a part (the nearest vertex to ``xyz``, or the part's lowest one)
           in the car's frame, with the part's name and body; a part that is not on the chassis is said
target     ``{axle, mm}``: the ride height at the axle's floor point typed as a target: the push or pullrod turns
           that give it (the Alignment panel's ride-height solve, iterated on the exact static height)
=========  ==========================================================================================================
"""
from __future__ import annotations

import copy
import json
import math
from typing import Any, Mapping

import numpy as np

from suspkin.ground import spec as S


def _spec(s: Any) -> S.GroundSpec:
    from suspkin.server.session import SessionError
    try:
        return S.parse_block((s.project.ground_clearance if s.project else {}) or {})
    except S.GroundSpecError as exc:
        raise SessionError(str(exc)) from None


def _travel(s: Any) -> dict[str, dict[str, Any]]:
    out = {}
    for ax in ("front", "rear"):
        t = s.travel(ax)
        out[ax] = t.get("fs") if isinstance(t, Mapping) and "fs" in t else {"error": (t or {}).get("error", "unknown")}
    return out


def analysis(s: Any, loads: bool = False, tyre: bool = True) -> Any:
    """The car's ``GroundAnalysis`` (cached on the geometry, the points, the car data and the options)."""
    from suspkin.ground import analyse
    s._need()
    spec = _spec(s)
    key = (s.generation, json.dumps(spec.to_block(), sort_keys=True), json.dumps(s.project.vehicle or {},
                                                                                sort_keys=True, default=str),
           bool(loads), bool(tyre))
    cache = s.__dict__.setdefault("_ground_cache", {})
    if key in cache:
        return cache[key]
    if not loads:                               # a full analysis of the same inputs has the envelope too
        full = cache.get(key[:3] + (True, bool(tyre)))
        if full is not None:
            return full
    with s._lock:
        vm = s._vm
        travel = _travel(s)
        veh = s.vehicle_data()
        springs = {ax: s.spring_rate(ax) for ax in ("front", "rear")}
    a = analyse(vm, spec, travel, veh, springs, tyre_deflection=tyre, loads=loads)
    if len(cache) > 16:
        cache.pop(next(iter(cache)))
    cache[key] = a
    return a


def state(s: Any, loads: bool = False, tyre: bool = True) -> dict[str, Any]:
    """Everything the Ground clearance panel shows (module docstring)."""
    a = analysis(s, loads, tyre)
    out = a.to_dict()
    out["generation"] = s.generation
    out["tyre"] = bool(tyre)
    out["has_loads"] = bool(loads)
    out["summary"] = a.summary_line()
    out["defaults"] = [{"id": d[0], "name": d[1], "kind": d[2], "where": d[4]} for d in S.DEFAULTS]
    out["kinds"] = dict(S.KINDS)
    out["cad"] = s.cad is not None
    return out


def summary(s: Any) -> dict[str, Any]:
    """The line of ``describe()``: the static ride heights and the lowest point of the envelope (no load cases)."""
    try:
        a = analysis(s, False, True)
    except Exception as exc:  # noqa: BLE001 - describe never fails on the clearance
        return {"error": str(exc)}
    rh = a.ride_heights()
    ov = a.env.overall() if a.env is not None else None
    bad = [c for c in (a.env.checks if a.env is not None else []) if c["severity"] == "error"]
    return {"ride_height": {ax: (None if v["mm"] is None else round(v["mm"], 3)) for ax, v in rh.items()},
            "points": len(a.spec.set_points()), "lowest": None if not ov else {
                "name": ov["name"], "mm": round(ov["mm"], 3), "label": ov["label"]}, "errors": len(bad)}


def set_points(s: Any, body: Mapping[str, Any]) -> dict[str, Any]:
    from suspkin.server.session import SessionError
    s._need()
    with s._lock:
        try:
            new = S.apply_changes(_spec(s), body)
        except S.GroundSpecError as exc:
            raise SessionError(str(exc)) from None
        before = copy.deepcopy(s.project.ground_clearance or {})
        s.project.ground_clearance = new.to_block()
        s.project_dirty = True
    out = state(s, bool(body.get("loads", False)), bool(body.get("tyre", True)))
    out["before"] = before
    out["block"] = copy.deepcopy(s.project.ground_clearance)
    return out


def restore(s: Any, block: Any) -> dict[str, Any]:
    """The whole ground_clearance block (undo and redo)."""
    from suspkin.server.session import SessionError
    issues = S.validate_block(block or {})
    if issues:
        raise SessionError("; ".join(issues))
    with s._lock:
        s.project.ground_clearance = copy.deepcopy(dict(block or {}))
        s.project_dirty = True
    return state(s)


def pose(s: Any, body: Mapping[str, Any]) -> dict[str, Any]:
    from suspkin.server.session import SessionError
    tyre = bool(body.get("tyre", True))
    if body.get("case"):
        a = analysis(s, True, tyre)
        lp = next((x for x in a.loads if x.case == body["case"]), None)
        if lp is None or not lp.ok:
            raise SessionError(f"the load case '{body['case']}' has no pose" + (f": {lp.message}" if lp else ""))
        out = a.pose_json(lp)
        out["label"] = lp.label
        return out
    a = analysis(s, False, tyre)
    if a.env is None:
        raise SessionError("no clearance point is set: enter one first")
    cond = str(body.get("condition", "static"))
    if cond.startswith("any:"):
        pid = cond[4:]
        st = a.env.any_combo.get(pid)
        if st is None:
            raise SessionError(f"no worst combination for '{pid}'")
        sp = a.env.poses.get(f"combo:{st}")
        from suspkin.ground.envelope import combo_text
        label = f"Worst combination for {a.spec.by_id(pid).name}: {combo_text(st)}"
    else:
        sp = a.env.poses.get(cond)
        from suspkin.ground.envelope import COND_LABEL
        label = COND_LABEL.get(cond, cond)
    if sp is None or not sp.ok:
        raise SessionError(f"the condition '{cond}' has no pose" + (f": {sp.message}" if sp is not None else ""))
    out = a.pose_json(sp)
    out["label"] = label
    out["motion"] = {"heave_mm": sp.heave_mm, "roll_deg": sp.roll_deg, "pitch_deg": sp.pitch_deg,
                     "lifted": sp.lifted, "lift_mm": sp.lift_mm}
    return out


def pick(s: Any, body: Mapping[str, Any]) -> dict[str, Any]:
    """A CAD vertex in the car's frame (module docstring)."""
    from suspkin.server.session import SessionError
    if s.cad is None:
        raise SessionError("no CAD parts are loaded: a clearance point is picked from the car's STEP parts")
    try:
        i = int(body.get("part"))
    except (TypeError, ValueError):
        raise SessionError("part must be a CAD part number") from None
    if not 0 <= i < len(s.cad.parts):
        raise SessionError(f"no CAD part {i}")
    return pick_vertex(s.cad, i, body.get("xyz"), bool(body.get("lowest", False)), s._vm)


def pick_vertex(cad: Any, i: int, xyz: Any, lowest: bool, vm: Any = None) -> dict[str, Any]:
    """The vertex of CAD part ``i`` nearest ``xyz`` (body frame, mm), or with ``lowest`` the part's vertex nearest
    the ground (the design ground of ``vm``, else the lowest z): {xyz, part, name, body, on_chassis, text}."""
    V = np.asarray(cad.part_vertices(i), float)
    if not len(V):
        raise ValueError(f"CAD part {i} has no vertices")
    if lowest:
        if vm is not None:
            n0, d0 = np.asarray(vm.n0, float), float(vm.d0)
            h = V @ n0 - d0
        else:
            h = V[:, 2]
        j = int(np.argmin(h))
    else:
        if not (isinstance(xyz, (list, tuple)) and len(xyz) == 3):
            raise ValueError("xyz must be the clicked point [x, y, z] in mm (the car's frame)")
        j = int(np.argmin(np.linalg.norm(V - np.asarray(xyz, float), axis=1)))
    p = cad.parts[i]
    body = cad.assignment.get(i, "chassis")
    name = str(p.get("display") or p.get("path") or f"part {i}")
    out = {"xyz": [float(x) for x in V[j]], "part": i, "name": name, "body": body, "on_chassis": body == "chassis",
           "lowest": bool(lowest),
           "source": f"CAD vertex of {name}" + (" (its lowest)" if lowest else "")}
    if body != "chassis":
        out["warning"] = (f"{name} is on the {body.replace(':', ' ').replace('_', ' ')}, not the chassis: a clearance "
                          "point moves with the body. Pick a part of the chassis, wing or floor")
    return out


def ride_target(s: Any, body: Mapping[str, Any]) -> dict[str, Any]:
    """Typing a ride height at an axle's floor point solves the push or pullrod turns (module docstring)."""
    from suspkin.server.alignment import act, state as align_state
    from suspkin.server.session import SessionError
    s._need()
    ax = str(body.get("axle", ""))
    if ax not in ("front", "rear"):
        raise SessionError("axle must be front or rear")
    try:
        target = float(body.get("mm"))
    except (TypeError, ValueError):
        raise SessionError("mm must be the ride height wanted (mm above the ground at the floor point)") from None
    if not math.isfinite(target):
        raise SessionError("mm must be a finite number")
    spec = _spec(s)
    p = spec.floor_point(ax)
    if p is None:
        raise SessionError(f"no floor point gives the {ax} ride height: set 'Floor at the {ax} axle' first")
    left, right = ("FL", "FR") if ax == "front" else ("RL", "RR")
    st0 = align_state(s)
    if not st0["adjusters"][ax].get("has_rod"):
        raise SessionError(f"the {ax} axle has no push or pullrod to adjust")
    before = copy.deepcopy(s.alignment)
    created = ""
    res: dict[str, Any] = {}
    h = math.nan
    from suspkin.ground.analysis import car_geometry
    from suspkin.ground.cardata import clearance_car_data
    for it in range(8):
        geom = car_geometry(s._vm, clearance_car_data(s.vehicle_data(), {}))
        h = geom.static_height(p.xyz)
        err = target - h
        if abs(err) < 0.005:
            break
        x = float(p.xyz[0])
        w = (x - geom.x_rear) / (geom.x_front - geom.x_rear)
        w = w if ax == "front" else 1.0 - w
        if w < 0.2:
            raise SessionError(f"{p.name} is too far from the {ax} axle for its rod to set the height there")
        ast = align_state(s)
        # an unlinked right corner has its own rod: both corners take the axle's change (the floor point is on the
        # centreline); a linked one follows the left
        corners = [left] + ([right] if not ast["corners"][right]["linked"] else [])
        try:
            for c in corners:
                cur = (ast["corners"][c].get("readouts") or {}).get("ride_height_mm") or 0.0
                res = act(s, {"action": "solve", "corner": c, "targets": {"ride_height_mm": float(cur) + err / w}})
        except SessionError as exc:
            if it:
                act(s, {"action": "restore", "block": before})
            raise SessionError(f"{ax} ride height {target:g} mm at {p.name}: {exc}") from None
        created = created or res.get("created", "")
    out = {k: res.get(k) for k in ("alignment", "model", "solved")} if res else {
        "alignment": align_state(s), "model": s.describe(), "solved": {}}
    both = not align_state(s)["corners"][right]["linked"]
    out.update(before=before, block=copy.deepcopy(s.alignment), created=created,
               ground=state(s), achieved_mm=h, target_mm=target, point=p.id,
               corners=[left, right] if both else [left],
               note=(f"{left} and {right} are set on their own: both rods were solved for the axle's ride height" if both
                     else f"{right} follows {left} (linked)"))
    return out


def route(s: Any, body: Mapping[str, Any], task: Any) -> Any:
    """``POST /api/ground`` (module docstring); ``task(title, fn)`` runs long work as an app task."""
    from suspkin.server.session import SessionError
    a = str(body.get("action", "analyse"))
    if a == "points":
        return set_points(s, body)
    if a == "restore":
        return restore(s, body.get("block"))
    if a == "analyse":
        loads, tyre = bool(body.get("loads", False)), bool(body.get("tyre", True))
        if loads:
            return task("Ground clearance under braking and cornering", lambda p: state(s, True, tyre))
        return state(s, False, tyre)
    if a == "pose":
        if body.get("case"):
            return task("Ground clearance under braking and cornering", lambda p: pose(s, body))
        return pose(s, body)
    if a == "pick":
        try:
            return pick(s, body)
        except ValueError as exc:
            raise SessionError(str(exc)) from None
    if a == "target":
        return task("Solving the rod for the ride height", lambda p: ride_target(s, body))
    raise SessionError(f"unknown action '{a}' (points, restore, analyse, pose, pick, target)")


__all__ = ["analysis", "pick", "pick_vertex", "pose", "ride_target", "route", "set_points", "state", "summary"]
