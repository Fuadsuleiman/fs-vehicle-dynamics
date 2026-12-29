"""Server side of the Setup lab (``dynamics.lab``): the open car's simulation setup as the baseline, two sets of
changes solved side by side by the app, the bars for a target balance, and a setup sent on to the Simulation tab."""
from __future__ import annotations

import copy
import math
from typing import Any

from suspkin.server.session import NoRoute, SessionError


def _base(app: Any) -> tuple[Any, dict[str, Any]]:
    """The setup the lab starts from: the Simulation tab's setup on the geometry a run would simulate (the
    Kinematics car with its unsaved edits)."""
    from suspkin.dynamics.setup import setup_from_dict
    sim = app.sim
    sim._ensure()
    raw, geo = sim._geometry_raw(copy.deepcopy(sim.raw))
    return setup_from_dict(raw, sim.base_dir, sim.source), geo


def _num(body: dict[str, Any], key: str, default: float | None = None) -> float | None:
    v = body.get(key, default)
    if v is None:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise SessionError(f"'{key}' must be a finite number")
    return float(v)


def _changes(body: dict[str, Any]) -> dict[str, Any]:
    ch = body.get("changes") or {}
    if not isinstance(ch, dict):
        raise SessionError("changes must be {knob: value}")
    from suspkin.dynamics.lab import KNOBS
    bad = [k for k in ch if k not in KNOBS]
    if bad:
        raise SessionError(f"unknown setup knob '{bad[0]}' (known: {', '.join(KNOBS)})")
    return ch


def route(app: Any, method: str, path: str, body: dict[str, Any]) -> Any:
    from suspkin.dynamics.lab import LabError, arb_for_targets, knob_values, resolve, solve_setup
    from suspkin.dynamics.setup import SetupError
    from suspkin.server.sim import _clean
    try:
        if method == "GET" and path == "/api/lab/state":
            setup, geo = _base(app)
            sim = app.sim
            out = knob_values(setup)
            out.update({"car": sim._car_name(setup), "geometry": geo.get("label", ""), "tyre": sim.tyre_info(setup),
                        "assumed_count": len(setup.assumed), "setup_name": setup.name})
            return _clean(out)
        if method != "POST":
            raise NoRoute(path)
        if path == "/api/lab/solve":
            setup, _geo = _base(app)
            out = solve_setup(setup, _changes(body), speed_kph=_num(body, "speed_kph", 50.0) or 50.0,
                              ax_g=_num(body, "ax_g", 0.0) or 0.0, n=int(_num(body, "n", 13) or 13),
                              longitudinal=bool(body.get("longitudinal", False)))
            return _clean(out, 4)
        if path == "/api/lab/arb_targets":
            setup, _geo = _base(app)
            return _clean(arb_for_targets(setup, _changes(body), _num(body, "roll_gradient"), _num(body, "lltd_pct"),
                                          speed_kph=_num(body, "speed_kph", 50.0) or 50.0))
        if path == "/api/lab/apply":
            # write a lab setup into the Simulation tab's setup, so a run simulates it
            setup, _geo = _base(app)
            ch = _changes(body)
            s2, _info = resolve(setup, ch)
            keys = ["springs.front.rate_N_per_mm", "springs.rear.rate_N_per_mm", "mass.total_kg", "mass.cg_height_mm",
                    "mass.front_weight_fraction", "tyre.LMUX", "tyre.LMUY", "aero.ClA_m2", "aero.front_split",
                    "brakes.bias_front", "arb.front.at_bar_Nm_per_deg", "arb.rear.at_bar_Nm_per_deg",
                    "arb.front.rate_deg_per_mm", "arb.rear.rate_deg_per_mm",
                    "springs.front.heave_rate_N_per_mm", "springs.rear.heave_rate_N_per_mm"]

            def val(st: Any, k: str) -> Any:
                try:
                    return st.get(k)
                except KeyError:                           # a key this setup does not have yet (the heave springs)
                    return None
            changed = {}
            for k in keys:
                new, old = val(s2, k), val(setup, k)
                if new != old and new not in (None, "") and not (old is None and new == 0):
                    changed[k] = new
            if changed:
                app.sim.change(changed)
            return {"changed": sorted(changed), "dirty": app.dirty()}
    except (LabError, SetupError) as exc:
        raise SessionError(str(exc)) from None
    raise NoRoute(path)


__all__ = ["route"]
