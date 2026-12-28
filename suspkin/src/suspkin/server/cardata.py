"""The Car data form (Kinematics tab, and the STEP import wizard at save time): the data a car needs beyond its
hardpoints, every field optional, with its unit and why it matters (docs/alignment.md "Car data").

``GET /api/car_data`` gives ``car_data_state``: the fields with their value and where it comes from (the project or a
hardpoint file), and ``missing``: one line per missing value that something needs ("spring rate not set: wheel rate,
roll stiffness and the simulation need it"). ``POST /api/car_data {values: {key: value | null}}`` writes the values
into the project's ``vehicle`` block (null removes one), validated as the project file is; the car is rebuilt and the
project marked changed (saved with File, Save).
"""
from __future__ import annotations

import copy
import math
from typing import Any, Mapping

#: (key, axle or None, label, unit, kind, why). Per-axle keys are written {front, rear}; spring rates keep the
#: project's spring_rate_front / spring_rate_rear keys
FIELDS: list[tuple[str, str | None, str, str, str, str]] = [
    ("spring_rate_front", "front", "Front spring rate", "N/mm", "number",
     "Wheel rate (k times MR squared), roll stiffness and the simulation's ride need it."),
    ("spring_rate_rear", "rear", "Rear spring rate", "N/mm", "number",
     "Wheel rate, roll stiffness and the simulation's ride need it."),
    ("damper_stroke_mm", "front", "Front damper stroke", "mm", "number",
     "With the design position it sets the wheel travel: the bump slider, the checks and the clearance sweep."),
    ("damper_stroke_mm", "rear", "Rear damper stroke", "mm", "number",
     "With the design position it sets the rear wheel travel."),
    ("damper_compressed_at_design_mm", "front", "Front damper compressed at ride height", "mm", "number",
     "How far the damper is in at static ride height, from fully extended; without it mid-stroke is assumed."),
    ("damper_compressed_at_design_mm", "rear", "Rear damper compressed at ride height", "mm", "number",
     "How far the rear damper is in at static ride height; without it mid-stroke is assumed."),
    ("bump_stop_gap_mm", "front", "Front bump stop gap", "mm", "number",
     "Damper travel from ride height to the bump stop: where the stop engages ends the usable bump travel."),
    ("bump_stop_gap_mm", "rear", "Rear bump stop gap", "mm", "number",
     "Damper travel from ride height to the rear bump stop."),
    ("design_travel_mm", "front", "Front design travel (bump, rebound)", "mm", "pair",
     "Overrides the travel taken from the damper: the checker judges the front over it."),
    ("design_travel_mm", "rear", "Rear design travel (bump, rebound)", "mm", "pair",
     "Overrides the travel taken from the damper for the rear."),
    ("mass_kg", None, "Total mass with driver", "kg", "number",
     "Load transfer, the roll gradient and the simulation need it."),
    ("cg_height_mm", None, "CG height", "mm", "number",
     "Load transfer and the anti-dive and anti-squat percentages need it."),
    ("front_weight_fraction", None, "Front weight fraction", "-", "number",
     "The static axle loads: the roll stiffness split and the simulation."),
    ("brake_front_fraction", None, "Brake bias, front share", "-", "number",
     "The actual anti-dive and anti-lift percentages the checker judges, and the simulation's brake split."),
    ("brake_reaction", "front", "Front brakes", "", "choice:outboard,inboard",
     "Calipers on the upright (outboard) or on the body (inboard): it sets the anti-dive geometry."),
    ("brake_reaction", "rear", "Rear brakes", "", "choice:outboard,inboard",
     "Outboard or inboard rear brakes: it sets the anti-lift geometry."),
    ("drive", None, "Driven axles", "", "choice:rear,front,awd,none",
     "Which axles drive: the anti-squat percentage and the simulation."),
    ("drive_reaction", "rear", "Rear drive", "", "choice:outboard,inboard",
     "Hub motors (outboard) or a diff and shafts on the body (inboard): it sets the anti-squat geometry."),
    ("drive_reaction", "front", "Front drive", "", "choice:outboard,inboard",
     "Front hub motors (outboard) or front shafts (inboard), for a car that drives the front."),
    ("max_rack_travel_mm", None, "Front rack travel each way", "mm", "number",
     "Centre to the end stop: the steer slider, the lock angles, the turning radius and the simulation's steering; "
     "without it 30 mm is assumed."),
    ("c_factor_mm_per_rev", None, "Rack travel per steering wheel turn", "mm/rev", "number",
     "The steering ratio and the steering wheel turns lock to lock (the rack's C-factor)."),
    ("bump_stop_rate_N_per_mm", "front", "Front bump stop rate", "N/mm", "number",
     "At the damper, beyond the gap: the tyre's load at full bump in the ground clearance; without it the full-bump "
     "clearance is marked approximate."),
    ("bump_stop_rate_N_per_mm", "rear", "Rear bump stop rate", "N/mm", "number",
     "At the damper, beyond the gap: the rear tyre's load at full bump in the ground clearance."),
    ("driver_mass_kg", None, "Driver mass", "kg", "number",
     "The car without its driver for the aero height limits (FS Rules 2026 T8.2.4); without it 75 kg is assumed."),
    ("tyre_vertical_stiffness_N_per_mm", None, "Tyre vertical stiffness", "N/mm", "number",
     "The tyre's deflection in the ground clearance and the roll gradient with tyres; without it 95 N/mm is assumed."),
    ("max_braking_g", None, "Maximum braking deceleration", "g", "number",
     "The ground clearance under braking (the nose dive); without it 1.6 g is assumed."),
    ("max_lateral_g", None, "Maximum lateral acceleration", "g", "number",
     "The ground clearance in a corner (the roll); without it 1.6 g is assumed."),
]
#: hardpoint-file keys of the same quantity (a file's vehicle block is its own axle's)
FILE_KEY = {"spring_rate_front": "spring_rate_N_per_mm", "spring_rate_rear": "spring_rate_N_per_mm",
            "mass_kg": "total_mass_kg"}


def _val(v: Any) -> Any:
    return v.get("value") if isinstance(v, Mapping) and "value" in v else v


def _project_value(s: Any, key: str, axle: str | None) -> Any:
    v = _val(((s.project.vehicle if s.project else {}) or {}).get(key))
    if axle is not None and isinstance(v, Mapping) and key not in ("spring_rate_front", "spring_rate_rear"):
        return _val(v.get(axle))
    if key in ("brake_reaction", "drive_reaction") and isinstance(v, str):
        return v
    return v


def _file_value(s: Any, key: str, axle: str | None) -> Any:
    fk = FILE_KEY.get(key, key)
    for ax in ((axle,) if axle else ("front", "rear")):
        v = _val((s.files[ax].vehicle or {}).get(fk))
        if isinstance(v, Mapping) and axle:
            v = _val(v.get(axle))
        if v is not None:
            return v
    return None


def field_id(key: str, axle: str | None) -> str:
    """The form's id of a field: the key, with '.front' / '.rear' for a per-axle key."""
    if axle is None or key in ("spring_rate_front", "spring_rate_rear"):
        return key
    return f"{key}.{axle}"


def car_data_state(s: Any) -> dict[str, Any]:
    """The form's fields (value, source) and the missing-data lines."""
    if s.project is None:
        return {"fields": [], "missing": []}
    fields = []
    for key, axle, label, unit, kind, why in FIELDS:
        pv = _project_value(s, key, axle)
        fv = _file_value(s, key, axle)
        v, src = (pv, "project") if pv is not None else (fv, "car file") if fv is not None else (None, "")
        fields.append({"id": field_id(key, axle), "key": key, "axle": axle, "label": label, "unit": unit,
                       "kind": kind.split(":")[0], "options": kind.split(":")[1].split(",") if ":" in kind else [],
                       "value": v, "source": src, "why": why})
    return {"fields": fields, "missing": missing(s), "can_save": s.project.path is not None}


def missing(s: Any) -> list[dict[str, Any]]:
    """One clear line per missing value that something needs."""
    out: list[dict[str, Any]] = []
    veh = s.vehicle_data()
    for ax in ("front", "rear"):
        if s.spring_rate(ax) is None:
            out.append({"id": f"spring_rate_{ax}", "axle": ax,
                        "text": f"{ax.capitalize()} spring rate not set: wheel rate, roll stiffness and the "
                                "simulation need it"})
    for ax in ("front", "rear"):
        tr = (s.travel(ax) or {}).get("fs") or {}
        if tr and not tr.get("known"):
            out.append({"id": f"damper_stroke_mm.{ax}", "axle": ax,
                        "text": f"{ax.capitalize()} damper stroke not set: the travel is the preset's "
                                f"{tr['design_bump']['value_mm']:g} mm, not the car's"})
    if _val(veh.get("cg_height_mm")) is None:
        out.append({"id": "cg_height_mm", "axle": None,
                    "text": "CG height not set: the anti-dive and anti-squat percentages and load transfer need it"})
    if _val(veh.get("mass_kg")) is None and _val(veh.get("total_mass_kg")) is None:
        out.append({"id": "mass_kg", "axle": None, "text": "Mass not set: load transfer, the roll gradient and the "
                                                           "simulation use a generic car's"})
    return out


def _clean(kind: str, v: Any, what: str) -> Any:
    if v is None or v == "":
        return None
    if kind == "number":
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise ValueError(f"{what} must be a number")
        return float(v)
    if kind == "pair":
        if not (isinstance(v, (list, tuple)) and len(v) == 2):
            raise ValueError(f"{what} must be [bump, rebound] in mm")
        return [_clean("number", x, what) for x in v]
    return str(v)


def set_car_data(s: Any, values: Mapping[str, Any]) -> dict[str, Any]:
    """Write form values into the project's vehicle block (module docstring); returns the new state."""
    from suspkin.app.project import validate_project
    from suspkin.server.session import SessionError
    s._need()
    if not isinstance(values, Mapping) or not values:
        raise SessionError("values must map a field to a value (null removes it)")
    by_id = {field_id(k, a): (k, a, kind.split(":")[0]) for k, a, _l, _u, kind, _w in FIELDS}
    with s._lock:
        veh = copy.deepcopy(dict(s.project.vehicle or {}))
        for fid, v in values.items():
            if fid not in by_id:
                raise SessionError(f"unknown car data field '{fid}' (known: {', '.join(by_id)})")
            key, axle, kind = by_id[fid]
            try:
                v = _clean(kind, v, fid)
            except ValueError as exc:
                raise SessionError(str(exc)) from None
            per_axle = axle is not None and key not in ("spring_rate_front", "spring_rate_rear")
            if per_axle:
                cur = veh.get(key)
                cur = dict(cur) if isinstance(cur, Mapping) else ({"front": cur, "rear": cur} if cur is not None
                                                                  else {})
                if v is None:
                    cur.pop(axle, None)
                else:
                    cur[axle] = v
                if cur:
                    veh[key] = cur
                else:
                    veh.pop(key, None)
            elif v is None:
                veh.pop(key, None)
            else:
                veh[key] = v
        doc = {"schema": "suspkin.project/1", "schema_version": 1, "name": s.project.name,
               "corners": {"front": "f", "rear": "r"}, "vehicle": veh}
        issues = [i for i in validate_project(doc, s.project.base_dir, check_files=False) if i.startswith("vehicle")]
        if issues:
            raise SessionError("; ".join(issues))
        # the FS ranges (model.guards): a value that reads as an FS value in another unit (a spring rate in N/m or
        # lbf/in) is refused with that reading; any other value outside its range is kept with a warning (the form's
        # rule: a CG in metres is warned), as the workbook's Checks sheet marks it
        from suspkin.model.guards import car_data_guards
        bad = [t for sev, fid, t in car_data_guards(veh) if sev == "error" and fid in values and "did you mean" in t
               and fid.startswith("spring_rate")]
        if bad:
            raise SessionError("; ".join(t[0].upper() + t[1:] for t in bad))
        before, dirty = s.project.vehicle, s.project_dirty
        s.project.vehicle = veh
        try:
            # everything the app reads must build with the new values: the car, its description, the form, the
            # travel and the anti geometry; any failure leaves the car exactly as it was
            s._rebuild()
            s.project_dirty = True
            out = {"car_data": car_data_state(s), "model": s.describe(), "warnings": _warnings(veh)}
            for ax in ("front", "rear"):
                s.anti_config(ax)
        except Exception as exc:  # noqa: BLE001 - keep the car as it was
            s.project.vehicle, s.project_dirty = before, dirty
            s._rebuild()
            raise SessionError(f"The car data was refused: {exc}") from None
        return out


def _warnings(veh: Mapping[str, Any]) -> list[str]:
    """Plausible but suspicious values: one line each (the value is kept)."""
    from suspkin.model.guards import car_data_guards
    out, said = [], set()
    cg = veh.get("cg_height_mm")
    if isinstance(cg, (int, float)) and not isinstance(cg, bool) and 0 < cg < 50:
        said.add("cg_height_mm")
    m = veh.get("mass_kg")
    if isinstance(m, (int, float)) and not isinstance(m, bool) and 0 < m < 100:
        said.add("mass_kg")
    # one line per field: the FS-range line, unless the lines below say it in their own words
    out += [t[0].upper() + t[1:] for _sev, f, t in car_data_guards(veh) if f not in said]
    for k, what in (("max_braking_g", "braking deceleration"), ("max_lateral_g", "lateral acceleration")):
        g = veh.get(k)
        if isinstance(g, (int, float)) and not isinstance(g, bool) and (g > 3.0 or 0 < g < 0.5):
            out.append(f"maximum {what} {g:g} g is outside what an FS car reaches (about 1.2 to 2.5 g with downforce)")
    if "cg_height_mm" in said:
        out.append(f"CG height {cg:g} mm is very low: a value in metres? (0.28 m is 280 mm)")
    if "mass_kg" in said:
        out.append(f"total mass {m:g} kg is light for a car with its driver")
    return out


__all__ = ["FIELDS", "car_data_state", "field_id", "missing", "set_car_data"]
