"""Server side of the Setup lab (``dynamics.lab``): the open car's simulation setup as the baseline, two sets of
changes solved side by side by the app, the bars for a target balance, and a setup sent on to the Simulation tab."""
from __future__ import annotations

import copy
import math
from typing import Any

from suspkin.server.session import NoRoute, SessionError


def _base(app: Any, geo: dict[str, float] | None = None) -> tuple[Any, dict[str, Any]]:
    """The setup the lab starts from: the Simulation tab's setup on the geometry a run would simulate (the
    Kinematics car with its unsaved edits). With ``geo`` (camber and ride height knobs, ``{knob: value}``) the car's
    alignment adjusters are solved for those values first and the setup stands on that geometry, as a step of the
    Simulation's alignment sweep does."""
    from suspkin.dynamics.lab import GEO_KNOBS
    from suspkin.dynamics.setup import setup_from_dict
    sim = app.sim
    sim._ensure()
    kv = None
    if geo:
        if not geometry_knobs(app):
            raise SessionError("Camber and ride height can be changed here only for the car open in Kinematics: the "
                               "Simulation tab's setup is for another car.")
        for k, v in geo.items():
            _ax, _key, label, unit, lo, hi, _step = GEO_KNOBS[k]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                raise SessionError(f"{label} must be a finite number")
            if not lo - 1e-9 <= float(v) <= hi + 1e-9:
                raise SessionError(f"{label} must be between {lo:g} and {hi:g} {unit}")
        kv = app._kin_alignment_many({f"{GEO_KNOBS[k][0]}.{GEO_KNOBS[k][1]}": float(v) for k, v in geo.items()})
    raw, g = sim._geometry_raw(copy.deepcopy(sim.raw), kv)
    return setup_from_dict(raw, sim.base_dir, sim.source), g


def geometry_knobs(app: Any) -> list[dict[str, Any]]:
    """The camber and ride height knobs with the open car's own values (its alignment readouts, left corners); an
    empty list when the Simulation's setup is for another car than the one open in Kinematics, or the car has no
    alignment readouts."""
    from suspkin.dynamics.lab import GEO_KNOBS
    sim = app.sim
    try:
        cur = {f["key"]: f["value"] for f in sim._alignment_fields(sim.setup())}
    except Exception:  # noqa: BLE001 - no Kinematics car: no geometry knobs
        return []
    out = []
    for kid, (ax, key, label, unit, lo, hi, step) in GEO_KNOBS.items():
        v = cur.get(f"alignment.{ax}.{key}")
        if v is None:
            continue
        v = float(v) + 0.0                                   # -0.0 reads as 0
        out.append({"id": kid, "label": label, "unit": unit, "min": min(lo, v), "max": max(hi, v), "step": step,
                    "value": round(v, 3), "typed": True, "group": "alignment"})
    return out


def split(changes: dict[str, Any]) -> tuple[dict[str, Any], dict[str, float]]:
    """Lab changes as (the setup knobs, the geometry knobs)."""
    from suspkin.dynamics.lab import GEO_KNOBS
    return ({k: v for k, v in changes.items() if k not in GEO_KNOBS},
            {k: v for k, v in changes.items() if k in GEO_KNOBS})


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
    from suspkin.dynamics.lab import GEO_KNOBS, KNOBS
    bad = [k for k in ch if k not in KNOBS and k not in GEO_KNOBS]
    if bad:
        raise SessionError(f"unknown setup knob '{bad[0]}' (known: {', '.join([*KNOBS, *GEO_KNOBS])})")
    return ch


def prepare(app: Any, body: dict[str, Any]) -> tuple[Any, dict[str, Any], dict[str, Any]]:
    """A request's lab changes made ready: (the setup on the geometry the camber and ride height knobs give, the
    setup knobs to apply on it, the geometry statement). A CG height typed in the lab is the height before the ride
    height change, so the body's move is added to it, as it is to the setup's own."""
    ch, geo_ch = split(_changes(body))
    setup, geo = _base(app, geo_ch)
    shift = float(geo.get("cg_shift_mm") or 0.0)
    if shift and "cg_height" in ch:
        ch = {**ch, "cg_height": float(ch["cg_height"]) + shift}
    return setup, ch, geo


def alignment_notes(geo: dict[str, Any]) -> list[str]:
    """What the camber and ride height knobs did, for the result's notes."""
    al = geo.get("alignment") or {}
    out = [f"Alignment for this setup: {al.get('label', '')}. The handling diagram takes both wheels of an axle at "
           "one slip angle, so static toe and Ackermann are not in it; the camber is."]
    if geo.get("cg_shift_mm"):
        d = float(geo["cg_shift_mm"])
        out.append(f"The body moves with the ride height and the sprung mass with it: the CG is {abs(d):.1f} mm "
                   f"{'lower' if d < 0 else 'higher'} than the setup's value.")
    return out


def route(app: Any, method: str, path: str, body: dict[str, Any]) -> Any:
    from suspkin.dynamics.lab import LabError, arb_for_targets, knob_values, resolve, solve_setup
    from suspkin.dynamics.setup import SetupError
    from suspkin.server.sim import _clean
    try:
        if method == "GET" and path == "/api/lab/state":
            setup, geo = _base(app)
            sim = app.sim
            out = knob_values(setup)
            gk = geometry_knobs(app)
            out["knobs"] = out["knobs"] + gk
            out.update({"car": sim._car_name(setup), "geometry": geo.get("label", ""), "tyre": sim.tyre_info(setup),
                        "assumed_count": len(setup.assumed), "setup_name": setup.name,
                        # why a typed knob is missing, in words (the app shows it under the knobs)
                        "typed_notes": ([] if gk else ["Camber and ride height are knobs only for the car open in "
                                                       "Kinematics; this setup simulates another car."])
                        + ([] if any(k["id"] == "pressure" for k in out["knobs"]) else
                           ["Tyre pressure is a knob only with a tyre file that has inflation pressure terms (MF 6.1 "
                            "with pressure coefficients); this one has none."])})
            return _clean(out)
        if method != "POST":
            raise NoRoute(path)
        if path == "/api/lab/solve":
            setup, ch, geo = prepare(app, body)
            out = solve_setup(setup, ch, speed_kph=_num(body, "speed_kph", 50.0) or 50.0,
                              ax_g=_num(body, "ax_g", 0.0) or 0.0, n=int(_num(body, "n", 13) or 13),
                              longitudinal=bool(body.get("longitudinal", False)))
            if (geo.get("alignment") or {}).get("label") and split(_changes(body))[1]:
                out["alignment"] = geo["alignment"]["label"]
                out["notes"] = list(out.get("notes", [])) + alignment_notes(geo)
            return _clean(out, 4)
        if path == "/api/lab/arb_targets":
            setup, ch, _geo = prepare(app, body)
            return _clean(arb_for_targets(setup, ch, _num(body, "roll_gradient"), _num(body, "lltd_pct"),
                                          speed_kph=_num(body, "speed_kph", 50.0) or 50.0))
        if path == "/api/lab/apply":
            # write a lab setup into the Simulation tab's setup, so a run simulates it
            # the setup knobs go into the Simulation's setup; camber and ride height are the car's alignment, which
            # the app sets through the Alignment route (so they are undoable there) before or after this call
            setup, _geo = _base(app)
            ch, _geo_ch = split(_changes(body))
            s2, _info = resolve(setup, ch)
            keys = ["springs.front.rate_N_per_mm", "springs.rear.rate_N_per_mm", "mass.total_kg", "mass.cg_height_mm",
                    "mass.front_weight_fraction", "tyre.LMUX", "tyre.LMUY", "aero.ClA_m2", "aero.front_split",
                    "brakes.bias_front", "arb.front.at_bar_Nm_per_deg", "arb.rear.at_bar_Nm_per_deg",
                    "arb.front.rate_deg_per_mm", "arb.rear.rate_deg_per_mm",
                    "springs.front.heave_rate_N_per_mm", "springs.rear.heave_rate_N_per_mm", "tyre.pressure_kPa"]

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
            undo = app.sim.change(changed).get("undo") if changed else None
            return {"changed": sorted(changed), "dirty": app.dirty(), "undo": undo}
    except (LabError, SetupError) as exc:
        raise SessionError(str(exc)) from None
    raise NoRoute(path)


__all__ = ["alignment_notes", "geometry_knobs", "prepare", "route", "split"]
