"""Server side of the Lap time workspace (``dynamics.quicklap``): the events' quick laps and points, one lap with
its traces and the g-g diagram, and the sensitivity study, on the Simulation tab's setup (with optional Setup lab
changes on top)."""
from __future__ import annotations

import math
from typing import Any

from suspkin.server.session import NoRoute, SessionError


def _pct(body: dict[str, Any]) -> float:
    v = body.get("pct", 1.0)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise SessionError("the share of the limit must be a number")
    v = float(v)
    return v / 100.0 if v > 1.0 else v


def _track(spec: Any, what: str) -> dict[str, Any] | None:
    if spec in (None, "", {}):
        return None
    if not isinstance(spec, dict):
        raise SessionError(f"the {what} track must be a track spec")
    out = dict(spec)
    if out.get("kind") in ("csv", "endurance") and out.get("path"):
        from suspkin.server.http import _full_path
        out["path"] = _full_path(out["path"], f"the {what} track's CSV file")
    return out


def _tmin(body: dict[str, Any]) -> dict[str, float]:
    t = body.get("t_min") or {}
    if not isinstance(t, dict):
        raise SessionError("t_min must be {discipline: seconds}")
    out = {}
    for k, v in t.items():
        if v in (None, ""):
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) <= 0:
            raise SessionError(f"the fastest time of the {k} must be a positive number of seconds")
        out[str(k)] = float(v)
    return out


def route(app: Any, method: str, path: str, body: dict[str, Any]) -> Any:
    from suspkin.dynamics import quicklap as ql
    from suspkin.dynamics.lab import LabError, lab_car
    from suspkin.dynamics.setup import SetupError
    from suspkin.server.lab import _base, _changes
    from suspkin.server.sim import _clean
    if method != "POST":
        if method == "GET" and path == "/api/quick/info":
            return {"rules": ql.RULES, "rules_source": ql.RULES_SOURCE, "endurance_km": ql.ENDURANCE_KM,
                    "steps": [{"id": k, "label": v[1], "step": v[2], "unit": v[3]} for k, v in ql.STEPS.items()],
                    "criteria": list(ql.CRITERIA), "assumed_t_min_share": ql.ASSUMED_TMIN_SHARE,
                    "autocross_example": str(ql.autocross_example_path())}
        raise NoRoute(path)
    crit = str(body.get("criterion", "axle"))
    line = str(body.get("line", "optimised"))
    try:
        specs = ql.event_specs(_track(body.get("autocross"), "autocross"), _track(body.get("endurance"), "endurance"),
                               line if line in ("optimised", "centreline") else "optimised")
        if path == "/api/quick/events":
            setup, _geo = _base(app)

            def work(p: Any) -> Any:
                car, _ = lab_car(setup, _changes(body))
                out = ql.events(car, specs, _pct(body), _tmin(body), detail=True, progress=p, criterion=crit)
                env = ql.measure_envelope(car, criterion=crit)
                out["gg"] = [{"speed_kph": v * 3.6, **env.boundary(v)} for v in (8.0, 14.0, 22.0)]
                out["envelope"] = env.to_dict()
                out["geometry"] = _geo.get("label", "")
                out["car"] = app.sim._car_name(setup)
                return _clean(out, 4)
            return app._task("Timing the events", work)
        if path == "/api/quick/sensitivity":
            setup, _geo = _base(app)
            steps = body.get("steps")
            if steps is not None and not (isinstance(steps, list) and all(isinstance(x, str) for x in steps)):
                raise SessionError("steps must be a list of parameter ids")

            def work2(p: Any) -> Any:
                return _clean(ql.sensitivity(setup, _changes(body), steps, specs, _pct(body), _tmin(body), progress=p,
                                             criterion=crit), 4)
            return app._task("Sensitivity study", work2)
    except (ql.QuickLapError, LabError, SetupError) as exc:
        raise SessionError(str(exc)) from None
    raise NoRoute(path)


__all__ = ["route"]
