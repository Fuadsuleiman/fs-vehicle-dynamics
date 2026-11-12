"""Compare two designs: A (the car open in the app, with its unsaved edits) and B (a second car, or a saved
version of the same one). Everything comes from the engine: the hardpoint differences on each axle's left
template, the kinematic results at design and over the wheel travel (bump sweeps of both axles, a steer sweep of
the front), and the checker findings of both, matched as fixed (in B, not in A), new (in A, not in B) and
unchanged. B is the reference: every delta is A − B."""
from __future__ import annotations

import math
from typing import Any

import numpy as np

#: (sweep column, label, unit, decimals): the results compared at design and over the travel
QUANTITIES: tuple[tuple[str, str, str, int], ...] = (
    ("camber_deg", "Camber", "deg", 3), ("toe_deg", "Toe (positive in)", "deg", 3),
    ("caster_deg", "Caster", "deg", 2), ("kpi_deg", "Kingpin inclination", "deg", 2),
    ("scrub_radius_mm", "Scrub radius", "mm", 1), ("trail_mm", "Mechanical trail", "mm", 1),
    ("spindle_offset_mm", "Spindle offset", "mm", 1), ("krc_z_mm", "Roll-centre height", "mm", 1),
    ("motion_ratio", "Motion ratio (damper / wheel)", "-", 4), ("bump_steer_deg_per_m", "Bump steer", "deg/m", 2),
    ("bump_camber_deg_per_m", "Camber gain in bump", "deg/m", 2),
    ("half_track_change_mm", "Half-track change", "mm", 2),
    ("wheel_recession_mm", "Wheel recession", "mm", 2),
    ("anti_braking_full_share_pct", "Anti-dive / anti-lift in braking (full share)", "%", 1),
    ("anti_driving_full_share_pct", "Anti-squat / anti-lift in driving (full share)", "%", 1),
)
#: the bump sweep of the comparison (mm): the app's default travel
BUMP = (-25.0, 25.0, 2.5)


def _f(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _left(hf: Any) -> Any:
    return next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))


def hardpoint_diff(a: Any, b: Any) -> list[dict[str, Any]]:
    """Per axle and point of the left template (reference frame, mm): A, B, A − B and its length."""
    rows = []
    for ax in ("front", "rear"):
        pa, pb = _left(a.edited(ax)).points, _left(b.edited(ax)).points
        for k in list(pa) + [k for k in pb if k not in pa]:
            va = None if k not in pa else [float(x) for x in pa[k]]
            vb = None if k not in pb else [float(x) for x in pb[k]]
            d = None if va is None or vb is None else [va[i] - vb[i] for i in range(3)]
            dist = None if d is None else float(np.linalg.norm(d))
            rows.append({"axle": ax, "key": k, "a": va, "b": vb, "d": d, "dist": dist,
                         "changed": d is None or dist > 1e-6,
                         "only": None if d is not None else ("a" if vb is None else "b")})
    return rows


def _sweeps(s: Any, ax: str) -> Any:
    from suspkin.sweeps import sweep
    hf = s.edited(ax)
    return sweep(hf, bump=BUMP, corner_id=_left(hf).corner_id)


def curves(s: Any) -> dict[str, dict[str, list[float | None]]]:
    """Bump-sweep columns of both axles (the comparison's curves): {axle: {bump_mm: [...], column: [...]}}."""
    out: dict[str, dict[str, list[float | None]]] = {}
    for ax in ("front", "rear"):
        t = _sweeps(s, ax)
        out[ax] = {"bump_mm": [_f(x) for x in t["bump_mm"]]}
        for q, *_ in QUANTITIES:
            if q in t.columns:
                out[ax][q] = [_f(x) for x in t[q]]
    return out


def _at(xs: list[float | None], ys: list[float | None], x: float) -> float | None:
    for xi, yi in zip(xs, ys):
        if xi is not None and abs(xi - x) < 1e-9:
            return yi
    return None


def results_diff(ca: dict[str, Any], cb: dict[str, Any]) -> dict[str, list[dict[str, Any]]]:
    """Results at design (bump 0) and over the travel (both ends, the change across it, and the largest A − B
    anywhere on it), from the curves of A and B."""
    design, travel = [], []
    lo, hi = BUMP[0], BUMP[1]
    for ax in ("front", "rear"):
        A, B = ca[ax], cb[ax]
        for q, label, unit, nd in QUANTITIES:
            if q not in A and q not in B:
                continue
            ya, yb = A.get(q, []), B.get(q, [])
            a0, b0 = _at(A["bump_mm"], ya, 0.0), _at(B["bump_mm"], yb, 0.0)
            design.append({"axle": ax, "key": q, "label": label, "unit": unit, "decimals": nd, "a": a0, "b": b0,
                           "d": None if a0 is None or b0 is None else a0 - b0})
            ends = {}
            for nm, Y, X in (("a", ya, A["bump_mm"]), ("b", yb, B["bump_mm"])):
                ends[nm] = (_at(X, Y, lo), _at(X, Y, hi))
            ch = {k: (None if None in v else v[1] - v[0]) for k, v in ends.items()}
            diffs = [ya[i] - yb[i] for i in range(min(len(ya), len(yb)))
                     if ya[i] is not None and yb[i] is not None and A["bump_mm"][i] == B["bump_mm"][i]]
            dmax = max(diffs, key=abs) if diffs else None
            travel.append({"axle": ax, "key": q, "label": label, "unit": unit, "decimals": nd,
                           "a_rebound": ends["a"][0], "a_bump": ends["a"][1], "b_rebound": ends["b"][0],
                           "b_bump": ends["b"][1], "a_change": ch["a"], "b_change": ch["b"],
                           "d_change": None if ch["a"] is None or ch["b"] is None else ch["a"] - ch["b"],
                           "d_max": dmax})
    return {"design": design, "travel": travel, "travel_mm": [lo, hi]}


def checker_diff(fa: list[dict[str, Any]], fb: list[dict[str, Any]]) -> dict[str, list[dict[str, Any]]]:
    """Findings matched on (check id, corner): fixed (B only), new (A only), unchanged (both; with both
    severities and measured values)."""
    def key(f: dict[str, Any]) -> tuple[str, str]:
        return (str(f.get("id")), str((f.get("where") or {}).get("corner", "")))
    ka = {key(f): f for f in fa}
    kb = {key(f): f for f in fb}
    out: dict[str, list[dict[str, Any]]] = {"fixed": [], "new": [], "unchanged": []}
    for k, f in kb.items():
        if k not in ka:
            out["fixed"].append({"id": k[0], "corner": k[1], "b": f})
    for k, f in ka.items():
        if k not in kb:
            out["new"].append({"id": k[0], "corner": k[1], "a": f})
        else:
            out["unchanged"].append({"id": k[0], "corner": k[1], "a": f, "b": kb[k]})
    return out


def compare(a: Any, b: Any, preset: str = "fs", with_checks: bool = True) -> dict[str, Any]:
    """The whole comparison of sessions ``a`` (open car) and ``b`` (the compared one)."""
    ca, cb = curves(a), curves(b)
    out: dict[str, Any] = {"a": {"name": a.project.name, "edited": any(a.edits.values())},
                           "b": {"name": b.project.name, "path": str(b.project.path or b.project.corners["front"])},
                           "hardpoints": hardpoint_diff(a, b), "results": results_diff(ca, cb),
                           "curves": {"a": ca, "b": cb}, "quantities": [list(q) for q in QUANTITIES]}
    if with_checks:
        ra, rb = a.check(preset), b.check(preset)
        out["checks"] = {**checker_diff(ra.get("findings", []), rb.get("findings", [])),
                         "counts": {"a": ra.get("counts"), "b": rb.get("counts")}, "preset": preset}
    return out
