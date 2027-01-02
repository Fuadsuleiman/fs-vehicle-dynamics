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
    from suspkin.server.lab import _base, _changes, alignment_notes, geometry_knobs, prepare, split
    from suspkin.server.sim import _clean
    if method != "POST":
        if method == "GET" and path == "/api/quick/info":
            return {"rules": ql.RULES, "rules_source": ql.RULES_SOURCE, "endurance_km": ql.ENDURANCE_KM,
                    "steps": [{"id": k, "label": v[1], "step": v[2], "unit": v[3]} for k, v in ql.STEPS.items()]
                    + [{"id": k, "label": v[0], "step": v[1], "unit": v[2], "typed": True}
                       for k, v in ql.GEO_STEPS.items()],
                    "criteria": list(ql.CRITERIA), "assumed_t_min_share": ql.ASSUMED_TMIN_SHARE,
                    "autocross_example": str(ql.autocross_example_path()),
                    "courses": __import__("suspkin.server.sim", fromlist=["bundled_courses"]).bundled_courses()}
        raise NoRoute(path)
    crit = str(body.get("criterion", "axle"))
    line = str(body.get("line", "optimised"))
    try:
        specs = ql.event_specs(_track(body.get("autocross"), "autocross"), _track(body.get("endurance"), "endurance"),
                               line if line in ("optimised", "centreline") else "optimised")
        if path == "/api/quick/events":
            def work(p: Any) -> Any:
                if split(_changes(body))[1]:
                    p(0.0, "Solving the corner maps of this alignment")
                setup, ch, _geo = prepare(app, body)
                car, _ = lab_car(setup, ch)
                out = ql.events(car, specs, _pct(body), _tmin(body), detail=True, progress=p, criterion=crit)
                env = ql.measure_envelope(car, criterion=crit)
                out["gg"] = [{"speed_kph": v * 3.6, **env.boundary(v)} for v in (8.0, 14.0, 22.0)]
                out["envelope"] = env.to_dict()
                out["geometry"] = _geo.get("label", "")
                out["car"] = app.sim._car_name(setup)
                if split(_changes(body))[1]:
                    out["notes"] = list(out.get("notes", [])) + alignment_notes(_geo)
                return _clean(out, 4)
            return app._task("Timing the events", work)
        if path == "/api/quick/sensitivity":
            steps = body.get("steps")
            if steps is not None and not (isinstance(steps, list) and all(isinstance(x, str) for x in steps)):
                raise SessionError("steps must be a list of parameter ids")
            sizes = body.get("step_sizes") or {}
            if not isinstance(sizes, dict) or any(k not in ql.GEO_STEPS and k != "pressure" for k in sizes) or any(
                    isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v))
                    for v in sizes.values()):
                raise SessionError("step_sizes gives a step for camber_front, camber_rear, ride_front, ride_rear or "
                                   "pressure, each a number")
            all_ch = _changes(body)
            lab_ch, geo_ch = split(all_ch)
            base_geo = {k["id"]: float(k["value"]) for k in geometry_knobs(app)}

            def variant(step_geo: dict[str, float]) -> tuple[Any, dict[str, Any]]:
                # the setup and the lab changes of one camber or ride height step, on top of the studied setup's own
                su, ch, _g = prepare(app, {"changes": {**all_ch, **step_geo}})
                return su, ch

            extra = body.get("extra_steps") or []
            if not (isinstance(extra, list) and all(isinstance(x, str) for x in extra)):
                raise SessionError("extra_steps must be a list of parameter ids")

            def work2(p: Any) -> Any:
                from suspkin.dynamics.lab import has_pressure_terms
                setup, ch, _geo = prepare(app, body)
                ids = steps
                if extra:
                    # the usual steps, then the typed ones (camber, ride height, pressure), each once
                    ids = list(steps) if steps else [i for i in ql.STEPS if i != "pressure" or has_pressure_terms(setup)]
                    ids += [x for x in extra if x not in ids]
                return _clean(ql.sensitivity(setup, ch, ids, specs, _pct(body), _tmin(body), progress=p,
                                             criterion=crit, geo_base={**base_geo, **geo_ch},
                                             geo_variant=variant if base_geo else None, step_sizes=sizes), 4)
            return app._task("Sensitivity study", work2)
    except (ql.QuickLapError, LabError, SetupError) as exc:
        raise SessionError(str(exc)) from None
    raise NoRoute(path)


__all__ = ["route"]
