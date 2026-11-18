"""Compare two designs: A (the car open in the app, with its unsaved edits) and B (a second car, or a saved
version of the same one). Everything comes from the engine: the hardpoint differences of each axle's left corner in
the body frame (axle offsets added) and the axle layout (wheelbase, offsets), the kinematic results at design and over the wheel travel (bump sweeps of both axles, a steer sweep of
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
#: the bump sweep of the comparison (mm) when the car's travel is not known (the fs preset's design travel)
BUMP = (-25.0, 25.0, 2.5)


from suspkin.travel import design_travel  # noqa: E402  (the shared travel source, re-exported here)


def _f(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _left(hf: Any) -> Any:
    return next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))


def _offset(s: Any, ax: str) -> list[float]:
    vm = getattr(s, "_vm", None)
    return [float(x) for x in vm.offsets[ax]] if vm is not None else [0.0, 0.0, 0.0]


def hardpoint_diff(a: Any, b: Any) -> list[dict[str, Any]]:
    """Per axle and point of the left corner, in the body frame (each axle's origin offset added, as the 3D ghost
    and the report draw them; mm): A, B, A − B and its length. Two files that place the same point in different
    reference frames (another ``origin_offset``, compensated by the axle offset) give no difference."""
    rows = []
    for ax in ("front", "rear"):
        pa, pb = _left(a.edited(ax)).points, _left(b.edited(ax)).points
        oa, ob = _offset(a, ax), _offset(b, ax)
        for k in list(pa) + [k for k in pb if k not in pa]:
            va = None if k not in pa else [float(pa[k][i]) + oa[i] for i in range(3)]
            vb = None if k not in pb else [float(pb[k][i]) + ob[i] for i in range(3)]
            d = None if va is None or vb is None else [va[i] - vb[i] for i in range(3)]
            dist = None if d is None else float(np.linalg.norm(d))
            rows.append({"axle": ax, "key": k, "a": va, "b": vb, "d": d, "dist": dist,
                         "changed": d is None or dist > 1e-6,
                         "only": None if d is not None else ("a" if vb is None else "b")})
    return rows


def layout_diff(a: Any, b: Any) -> list[dict[str, Any]]:
    """The axle layout of A and B: the wheelbase (mm) and each axle's origin offset (body frame, mm), with A − B.
    The offsets are where each axle's hardpoint frame sits in the body frame; the points above already include them."""
    rows: list[dict[str, Any]] = []
    wa, wb = (_f(getattr(getattr(s, "_vm", None), "wheelbase_mm", None)) for s in (a, b))
    rows.append({"axle": "vehicle", "key": "wheelbase", "label": "Wheelbase", "a": wa, "b": wb,
                 "d": None if wa is None or wb is None else wa - wb,
                 "changed": wa is None or wb is None or abs(wa - wb) > 1e-6})
    for ax in ("front", "rear"):
        oa, ob = _offset(a, ax), _offset(b, ax)
        d = [oa[i] - ob[i] for i in range(3)]
        rows.append({"axle": ax, "key": "offset", "label": f"{ax.capitalize()} axle origin offset", "a": oa, "b": ob,
                     "d": d, "changed": float(np.linalg.norm(d)) > 1e-6})
    return rows


def _sweeps(s: Any, ax: str, bump: tuple[float, float, float] = BUMP) -> Any:
    from suspkin.sweeps import sweep
    hf = s.edited(ax)
    return sweep(hf, bump=bump, corner_id=_left(hf).corner_id, anti=s.anti_config(ax) or False)


def curves(s: Any, travel: dict[str, tuple[float, float, float]] | None = None) -> dict[str, dict[str, list[float | None]]]:
    """Bump-sweep columns of both axles (the comparison's curves): {axle: {bump_mm: [...], column: [...]}}, over
    ``travel`` per axle (default: the preset's)."""
    out: dict[str, dict[str, list[float | None]]] = {}
    for ax in ("front", "rear"):
        t = _sweeps(s, ax, (travel or {}).get(ax, BUMP))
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


def results_diff(ca: dict[str, Any], cb: dict[str, Any],
                 travel_by_axle: dict[str, tuple[float, float, float]] | None = None) -> dict[str, Any]:
    """Results at design (bump 0) and over the travel (both ends, the change across it, and the largest A − B
    anywhere on it), from the curves of A and B."""
    design, travel = [], []
    tb = {ax: (travel_by_axle or {}).get(ax, BUMP) for ax in ("front", "rear")}
    for ax in ("front", "rear"):
        lo, hi = tb[ax][0], tb[ax][1]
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
    return {"design": design, "travel": travel, "travel_mm": [tb["front"][0], tb["front"][1]],
            "travel_by_axle": {ax: [v[0], v[1]] for ax, v in tb.items()}}


def checker_diff(fa: list[dict[str, Any]], fb: list[dict[str, Any]]) -> dict[str, list[dict[str, Any]]]:
    """Findings matched within each (check id, corner) group, so a check that reports several findings for one
    corner (the bump and the rebound end of ``damper.stroke``, a vehicle check reported twice) keeps them apart:
    first the same title, then the same limit, then the same pose, then in order. Unmatched findings of A are new,
    of B fixed; every finding of A is new or unchanged and every finding of B fixed or unchanged."""
    def key(f: dict[str, Any]) -> tuple[str, str]:
        return (str(f.get("id")), str((f.get("where") or {}).get("corner", "")))
    groups: dict[tuple[str, str], tuple[list[dict[str, Any]], list[dict[str, Any]]]] = {}
    for f in fa:
        groups.setdefault(key(f), ([], []))[0].append(f)
    for f in fb:
        groups.setdefault(key(f), ([], []))[1].append(f)
    out: dict[str, list[dict[str, Any]]] = {"fixed": [], "new": [], "unchanged": []}
    for (cid, corner), (la, lb) in groups.items():
        la, lb = list(la), list(lb)
        pairs = []
        for attr in (lambda f: f.get("title"), lambda f: f.get("threshold"),
                     lambda f: (f.get("where") or {}).get("pose")):
            for a in list(la):
                m = next((b for b in lb if attr(b) == attr(a)), None)
                if m is not None:
                    pairs.append((a, m))
                    la.remove(a)
                    lb.remove(m)
        while la and lb:                                  # the rest in order
            pairs.append((la.pop(0), lb.pop(0)))
        out["unchanged"] += [{"id": cid, "corner": corner, "a": a, "b": b} for a, b in pairs]
        out["new"] += [{"id": cid, "corner": corner, "a": a} for a in la]
        out["fixed"] += [{"id": cid, "corner": corner, "b": b} for b in lb]
    return out


def _assumptions(sess: Any) -> dict[str, list[str]]:
    """Per axle, what the car's hardpoint file says was assumed (``assume.corner_assumptions``)."""
    from suspkin.cad.pick.assume import corner_assumptions
    out = {}
    for ax in ("front", "rear"):
        try:
            hf = sess.edited(ax)
            hp = next(c for c in hf.corners.values() if not c.mirrored)
            out[ax] = corner_assumptions(hp, ax)
        except Exception:  # noqa: BLE001 - only a label
            out[ax] = []
    return out


def compare(a: Any, b: Any, preset: str = "fs", with_checks: bool = True) -> dict[str, Any]:
    """The whole comparison of sessions ``a`` (open car) and ``b`` (the compared one)."""
    # both cars over the open car's design travel (the same source as its checks, sweeps and reports)
    tr = {ax: design_travel(a, ax, preset) for ax in ("front", "rear")}
    ca, cb = curves(a, tr), curves(b, tr)
    out: dict[str, Any] = {"a": {"name": a.project.name, "edited": any(a.edits.values())},
                           "b": {"name": getattr(b, "compare_label", "") or b.project.name,
                                 "path": str(b.project.path or b.project.corners["front"])},
                           "hardpoints": hardpoint_diff(a, b), "layout": layout_diff(a, b),
                           "results": results_diff(ca, cb, tr),
                           "curves": {"a": ca, "b": cb}, "quantities": [list(q) for q in QUANTITIES]}
    # a steering assumed by the STEP import (or a damper left out): the steering results of that car are not
    # measured, and the comparison says so per car and per row
    asm = {nm: _assumptions(sess) for nm, sess in (("a", a), ("b", b))}
    out["assumed"] = asm
    for part in ("design", "travel"):
        for r in out["results"][part]:
            if r["key"] in ("toe_deg", "bump_steer_deg_per_m"):
                r["assumed"] = [nm for nm in ("a", "b") if any("steering" in t for t in asm[nm].get(r["axle"], []))]
    # an alignment setup with an unlinked right corner: its symmetric approximation (or its refusal) is said
    from suspkin.alignment.apply import active_setup, asymmetry
    out["asymmetry"] = {nm: asymmetry(active_setup(getattr(x, "alignment", None) or {})[1])["text"]
                        for nm, x in (("a", a), ("b", b))}
    if with_checks:
        from suspkin.server.session import SessionError
        try:
            ra, rb = a.check(preset), b.check(preset)
        except SessionError as exc:            # an unaccepted asymmetric setup: the checks are not compared
            out["checks_refused"] = str(exc)
            return out
        out["checks"] = {**checker_diff(ra.get("findings", []), rb.get("findings", [])),
                         "counts": {"a": ra.get("counts"), "b": rb.get("counts")}, "preset": preset}
    return out


class _CallableModule(__import__("types").ModuleType):
    """``suspkin.app.compare`` is also the name of the results-store function ``suspkin.app.compare`` (exported by
    the package from ``app.store``). Importing this module rebinds the package attribute to the module, so the module
    itself answers a call as that function: ``from suspkin.app import compare; compare(a, b)`` works whichever was
    imported first."""

    def __call__(self, *args: Any, **kwargs: Any) -> Any:
        from suspkin.app.store import compare as store_compare
        return store_compare(*args, **kwargs)


__import__("sys").modules[__name__].__class__ = _CallableModule
