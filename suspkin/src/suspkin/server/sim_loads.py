"""The Simulation tab's link-load routes (``suspkin.dynamics.linkloads``), dispatched from ``server.sim``:

==================================  ==================================================================================
POST /api/sim/loads                 ``{id}`` -> peak table, FEA instants, checks, the channel list, member ends
                                    (``available`` false, with the reason, for a run without link loads)
POST /api/sim/loads/channels        ``{id, channels?, step?}`` -> ``{t, channels, units}`` (member axial N, tension +;
                                    pickup and rocker-pivot magnitudes N)
POST /api/sim/loads/export          ``{id, kind: fea | rainflow}`` -> ``{filename, text}`` (the loads CSV of the
                                    top-N peak instants, or the rainflow histograms)
==================================  ==================================================================================
"""
from __future__ import annotations

from typing import Any

from suspkin.server.session import SessionError


def route_loads(sim: Any, method: str, path: str, body: dict[str, Any]) -> Any:
    from suspkin.dynamics import linkloads as LL
    from suspkin.dynamics.runs import RunIdError
    from suspkin.server.sim import _clean, store_dir
    rid = str(body.get("id", ""))
    try:
        if path == "/api/sim/loads":
            if not LL.has_loads(store_dir(), rid):
                return {"id": rid, "available": False,
                        "message": "This run has no link loads: it was stored before they were computed, or its "
                                   "corners are not double wishbones. Run it again to compute them."}
            doc, _ = LL.load_loads(store_dir(), rid)
            series = [{"channel": c, "corner": cn, "item": it, "kind": kd,
                       "label": LL.LABELS.get(it, it.replace("_", " ").capitalize())} for c, cn, it, kd in doc["series"]]
            return _clean({"id": rid, "available": True, "peaks": doc["peaks"], "instants": doc["instants"],
                           "checks": doc["checks"], "member_ends": doc["member_ends"], "series": series,
                           "arb": doc.get("arb", {}),
                           "rainflow": {k: {"total_cycles": v["total_cycles"], "max_range_N": v["max_range_N"]}
                                        for k, v in doc["rainflow"].items()}})
        if path == "/api/sim/loads/channels":
            doc, arr = LL.load_loads(store_dir(), rid)
            from suspkin.server.sim import _names, _step
            names = _names(body.get("channels"), "channels") or [k for k in arr if k != "t"]
            bad = [k for k in names if k not in arr]
            if bad:
                raise SessionError(f"unknown link-load channels {bad}")
            st = _step(body.get("step", 1))
            return _clean({"id": rid, "t": arr["t"][::st], "channels": {k: arr[k][::st] for k in names},
                           "units": {k: "N" for k in names}}, 2)
        if path == "/api/sim/loads/export":
            kind = str(body.get("kind", "fea"))
            text = LL.export_text(store_dir(), rid, kind)
            return {"id": rid, "kind": kind, "text": text,
                    "filename": f"{rid}_{'fea_load_cases' if kind == 'fea' else 'rainflow'}.csv"}
    except (KeyError, RunIdError, ValueError) as exc:
        raise SessionError(str(exc).strip("'\"")) from exc
    from suspkin.server.session import NoRoute
    raise NoRoute(path)
