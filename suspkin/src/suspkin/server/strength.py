"""Server side of the link safety factors and the anti-roll bar sizing (``suspkin.strength``, docs/strength.md)."""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from suspkin.server.session import SessionError, finite

#: the tube a link is checked with until the user types the car's own: shown as an example, never as the car's
EXAMPLE_TUBE = {"od_mm": 16.0, "wall_mm": 1.5, "material": "steel_4130_n"}
SIDES = {"FL": ("front", "left"), "FR": ("front", "right"), "RL": ("rear", "left"), "RR": ("rear", "right")}


def _clean(d: Any) -> Any:
    if isinstance(d, dict):
        return {k: _clean(v) for k, v in d.items()}
    if isinstance(d, (list, tuple)):
        return [_clean(v) for v in d]
    if isinstance(d, (float, np.floating)):
        return finite(float(d))
    return d


def info() -> dict[str, Any]:
    from suspkin.strength import materials_list
    return {"materials": materials_list(), "example_tube": dict(EXAMPLE_TUBE)}


def links(s: Any, body: dict[str, Any]) -> dict[str, Any]:
    """Safety factors of every two-force link over the load cases.

    ``{cases?: [{name, ax_g?, ay_g?, vertical_g?}], tubes?: {axle: {member: {od_mm, wall_mm, material, yield_MPa?,
    E_MPa?}}}, end_factor?, vehicle?}``. Each case is solved on the four corners at the design pose
    (``visuals.forces``); a member's worst tension and worst compression over cases and sides are checked against
    its tube. A member without a tube of its own is checked with ``EXAMPLE_TUBE`` and marked ``example``."""
    from suspkin.server import visuals
    from suspkin.server.session import _left
    from suspkin.strength import StrengthError, link_check, material
    s._need()
    cases = body.get("cases") or [{k: c[k] for k in ("name", "ax_g", "ay_g", "vertical_g")}
                                  for c in visuals.force_cases()]
    if not isinstance(cases, list) or not cases or len(cases) > 12:
        raise SessionError("cases must be a list of 1 to 12 load cases")
    tubes = body.get("tubes") or {}
    if not isinstance(tubes, dict):
        raise SessionError("tubes must map an axle to its members' tubes")
    k_end = body.get("end_factor", 1.0)
    if isinstance(k_end, bool) or not isinstance(k_end, (int, float)) or not math.isfinite(float(k_end)):
        raise SessionError("end_factor must be a number")
    worst: dict[tuple[str, str], dict[str, Any]] = {}
    ran = []
    for case in cases:
        if not isinstance(case, dict) or "name" not in case:
            raise SessionError("each case needs a name")
        r = visuals.forces(s, case, body.get("vehicle"))
        if not r.get("ok"):
            return {"ok": False, "message": r.get("message", "the link forces could not be computed"),
                    "missing": r.get("missing", []), "generation": s.generation}
        ran.append(r["case"])
        for cid, c in r["corners"].items():
            axle, side = SIDES[cid]
            if not c.get("ok"):
                continue
            for m in c["members"]:
                if m["kind"] != "two_force" or m["name"] == "spring_damper" or m["axial_N"] is None:
                    continue
                w = worst.setdefault((axle, m["name"]), {"label": m["label"], "i": m["i"], "j": m["j"],
                                                         "tension_N": 0.0, "compression_N": 0.0,
                                                         "tension_case": "", "compression_case": ""})
                F = float(m["axial_N"])
                where = f"{r['case']['name']}, {cid}"
                if F > w["tension_N"]:
                    w["tension_N"], w["tension_case"] = F, where
                if -F > w["compression_N"]:
                    w["compression_N"], w["compression_case"] = -F, where
    rows = []
    for (axle, name), w in worst.items():
        pts = _left(s.edited(axle)).points
        L = float(np.linalg.norm(np.asarray(pts[w["i"]], float) - np.asarray(pts[w["j"]], float)))
        t = (tubes.get(axle) or {}).get(name)
        example = not isinstance(t, dict)
        t = dict(EXAMPLE_TUBE) if example else {**EXAMPLE_TUBE, **t}
        try:
            mat = material(str(t.get("material")), {k: t.get(k) for k in ("E_MPa", "yield_MPa")})
            chk = link_check(L, w["tension_N"], w["compression_N"], t.get("od_mm"), t.get("wall_mm"), mat,
                             float(k_end))
        except StrengthError as exc:
            raise SessionError(f"{axle} {w['label']}: {exc}") from None
        rows.append({"axle": axle, "member": name, **w, "tube": {"od_mm": chk["od_mm"], "wall_mm": chk["wall_mm"],
                                                                "material": mat["id"], "material_label": mat["label"],
                                                                "yield_MPa": mat["yield_MPa"], "E_MPa": mat["E_MPa"]},
                     "example": example, **{k: chk[k] for k in (
                         "length_mm", "slenderness", "buckling_method", "yield_load_N", "buckling_load_N",
                         "sf_yield_tension", "sf_yield_compression", "sf_buckling", "sf_min", "governs", "mass_g")}})
    rows.sort(key=lambda r: (r["axle"] != "front", r["sf_min"] if r["sf_min"] is not None else math.inf))
    notes = ["Each link is a straight pin-ended tube in pure tension or compression. Rod ends, inserts, welds and "
             "brackets are not checked and usually fail before the tube.",
             "A pushrod or pullrod mounted on a wishbone is carried by bracket members to the arm's three points, so "
             "the legs' forces are a truss's: bending of a leg between its ends is not included."]
    if any(r["example"] for r in rows):
        notes.insert(0, f"Rows marked example use a {EXAMPLE_TUBE['od_mm']:g} x {EXAMPLE_TUBE['wall_mm']:g} mm "
                        "tube that is not your car's: type each link's tube.")
    return _clean({"ok": True, "rows": rows, "cases": ran, "end_factor": float(k_end), "notes": notes,
                   "generation": s.generation})


def bar(body: dict[str, Any]) -> dict[str, Any]:
    """``{rate_Nm_per_deg, length_mm, material, twist_deg?, yield_MPa?, G_MPa?}`` -> the solid and hollow sections."""
    from suspkin.strength import StrengthError, bar_options, material
    try:
        mat = material(str(body.get("material", "steel_42crmo4_qt")), {k: body.get(k) for k in ("G_MPa", "yield_MPa")})
        tw = body.get("twist_deg")
        if tw is not None and (isinstance(tw, bool) or not isinstance(tw, (int, float)) or not math.isfinite(float(tw))):
            raise StrengthError("the twist must be a number of degrees")
        return _clean(bar_options(body.get("rate_Nm_per_deg"), body.get("length_mm"), mat,
                                  None if tw is None else float(tw)))
    except StrengthError as exc:
        raise SessionError(str(exc)) from None


__all__ = ["EXAMPLE_TUBE", "bar", "info", "links"]
