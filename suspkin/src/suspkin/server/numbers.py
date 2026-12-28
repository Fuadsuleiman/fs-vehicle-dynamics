"""Car numbers: every headline value of the open car in one table (the app's Car numbers tab, ``python -m suspkin
numbers``).

The values are the engine's own outputs at the design pose, gathered so nobody has to work one out by hand:
dimensions, mass, static alignment, rates and ride frequencies, roll (stiffness from springs and bars, with and
without tyres, the split, the gradients, the lateral load transfer split), the anti percentages, the wheel travel and
the steering lock (``outputs.lock``: inner and outer angle, Ackermann, the turning radius, the over-centre margin).

Each row is ``{id, label, value, unit, digits, note, source}``. A value that cannot be computed is None with the
reason, and what to enter, in ``note``: never a silent blank, never a guess. ``source`` says where an input came from
when it is not the geometry (Car data, the hardpoint file, assumed).
"""
from __future__ import annotations

import math
from typing import Any, Mapping

from suspkin.vehicle.static import NM_PER_DEG

G = 9.80665


def _f(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _row(id_: str, label: str, value: Any, unit: str = "", digits: int = 2, note: str = "", source: str = "") -> dict[str, Any]:
    v = value if isinstance(value, str) else _f(value)
    if isinstance(v, float) and v == 0.0:
        v = 0.0                                              # never "-0.000"
    return {"id": id_, "label": label, "value": v, "unit": unit, "digits": digits, "note": note, "source": source}


def _car_value(s: Any, key: str, file_key: str | None = None) -> tuple[float | None, str]:
    """A car-level value and where it came from: the project's Car data, else a hardpoint file's vehicle block."""
    proj = (s.project.vehicle if s.project else {}) or {}
    v = _f(proj.get(key))
    if v is not None:
        return v, "Car data"
    for ax in ("front", "rear"):
        v = _f(s.files[ax].vehicle_value(file_key or key))
        if v is not None:
            return v, "hardpoint file"
    return None, ""


def _lock(s: Any) -> Any:
    """The front axle's lock analysis (None without a rack), with the car's rack travel, C-factor and tyre width."""
    from suspkin.outputs.lock import lock_analysis
    model = s.models["front"]
    if "rack_travel" not in model.drivers:
        return None
    vm = s._vm
    hf = s.edited("front")
    rack = _f(hf.vehicle_value("max_rack_travel_mm"))
    proj = (s.project.vehicle if s.project else {}) or {}
    c = _f(proj.get("c_factor_mm_per_rev"))
    width = None
    try:
        from suspkin.server.session import _left
        width = _f(s._wheel(_left(hf), model, s.project.corners["front"]).get("width_mm"))
    except Exception:  # noqa: BLE001 - no wheel spec: the kerb circle is the wheel-centre circle
        width = None
    return lock_analysis(model, float(vm.wheelbase_mm), float(vm.track_mm("front")), rack, c, width)


def lock_state(s: Any) -> dict[str, Any]:
    """The steering lock table for the Steering tab ({available, reason} without a rack)."""
    s._need()
    with s._lock:
        gen = s.generation
        key = (gen, "lock")
        hit = s._tables.get(key)
    if hit is not None:
        return hit
    try:
        la = _lock(s)
    except Exception as exc:  # noqa: BLE001 - a linkage that does not solve at design: say why
        out = {"available": False, "reason": str(exc), "generation": gen}
    else:
        if la is None:
            out = {"available": False, "reason": "the front axle has no rack steering", "generation": gen}
        else:
            from suspkin.server.session import finite

            def clean(d: Any) -> Any:
                if isinstance(d, dict):
                    return {k: clean(v) for k, v in d.items()}
                if isinstance(d, list):
                    return [clean(v) for v in d]
                if isinstance(d, float):
                    return finite(d)
                return d
            out = {"available": True, "generation": gen, **clean(la.to_dict())}
            hf = s.edited("front")
            out["ackermann_intent"] = hf.vehicle_value("ackermann_intent")
    with s._lock:
        if s.generation == gen:
            s._tables[key] = out
    return out


def car_numbers(s: Any) -> dict[str, Any]:
    """All groups of rows for the open car (module docstring). Cached per geometry generation."""
    s._need()
    with s._lock:
        gen = s.generation
        key = (gen, "numbers")
        hit = s._tables.get(key)
    if hit is not None:
        return hit
    groups: list[dict[str, Any]] = []
    notes: list[str] = []
    vm = s._vm
    L = float(vm.wheelbase_mm)
    fl = s.solve("FL", 0.0, 0.0)["readouts"]
    rl = s.solve("RL", 0.0, 0.0)["readouts"]
    ro = {"front": fl, "rear": rl}
    track_cp = {ax: float(vm.track_mm(ax)) for ax in ("front", "rear")}
    track_wc = {ax: (2.0 * abs(ro[ax]["wc_y_mm"]) if ro[ax].get("wc_y_mm") is not None else None) for ax in ("front", "rear")}

    # ---------------------------------------------------------------- dimensions
    rows = [_row("wheelbase", "Wheelbase", L, "mm", 1),
            _row("track_front_wc", "Front track, wheel centres", track_wc["front"], "mm", 1),
            _row("track_front_cp", "Front track, contact patches", track_cp["front"], "mm", 1,
                 "wider or narrower than the wheel-centre track by the static camber"),
            _row("track_rear_wc", "Rear track, wheel centres", track_wc["rear"], "mm", 1),
            _row("track_rear_cp", "Rear track, contact patches", track_cp["rear"], "mm", 1)]
    for ax in ("front", "rear"):
        r = ro[ax]
        lr = None if r.get("wc_z_mm") is None or r.get("cp_z_mm") is None else r["wc_z_mm"] - r["cp_z_mm"]
        rows.append(_row(f"loaded_radius_{ax}", f"{ax.capitalize()} loaded tyre radius", lr, "mm", 1))
    try:
        from suspkin.server.ground import state as ground_state
        rh = ground_state(s).get("ride_height", {})
        for ax in ("front", "rear"):
            mm = (rh.get(ax) or {}).get("mm")
            rows.append(_row(f"ride_height_{ax}", f"{ax.capitalize()} ride height", mm, "mm", 1,
                             "" if mm is not None else "enter the floor point at this axle in the Ground clearance tab",
                             (rh.get(ax) or {}).get("name") or ""))
    except Exception:  # noqa: BLE001 - the ride height is an extra here
        pass
    groups.append({"id": "dimensions", "title": "Dimensions", "rows": rows})

    # ---------------------------------------------------------------- roll, rates and mass (one roll_stiffness call)
    rs = None
    rs_error = ""
    try:
        from suspkin.vehicle.static import roll_stiffness
        proj = (s.project.vehicle if s.project else {}) or {}
        cases = {k: v for k, v in proj.items() if k in ("mass_kg", "cg_height_mm", "front_weight_fraction",
                                                         "unsprung_mass_front_kg", "unsprung_mass_rear_kg")}
        rates = {ax: s.spring_rate(ax) for ax in ("front", "rear") if s.spring_rate(ax) is not None}
        tyre = _f(proj.get("tyre_vertical_stiffness_N_per_mm"))
        rs = roll_stiffness(vm, cases, rates or None, tyre_rate=tyre)
    except Exception as exc:  # noqa: BLE001 - missing car data: every dependent row says what to enter
        rs_error = str(exc)
    need = ("needs the spring rates, mass, CG height and weight split: open Car data"
            + (f" ({rs_error})" if rs_error else ""))

    mass, mass_src = _car_value(s, "mass_kg", "total_mass_kg")
    cg, cg_src = _car_value(s, "cg_height_mm")
    fwf, fwf_src = _car_value(s, "front_weight_fraction")
    rows = [_row("mass", "Mass with driver", mass, "kg", 1, "" if mass is not None else "enter it in Car data", mass_src),
            _row("front_weight", "Front weight share", None if fwf is None else 100.0 * fwf, "%", 1,
                 "" if fwf is not None else "enter it in Car data", fwf_src),
            _row("cg_height", "CG height", cg, "mm", 1, "" if cg is not None else "enter it in Car data", cg_src)]
    if mass is not None and fwf is not None:
        rows.append(_row("corner_load_front", "Front static wheel load", mass * fwf / 2.0 * G, "N", 0))
        rows.append(_row("corner_load_rear", "Rear static wheel load", mass * (1.0 - fwf) / 2.0 * G, "N", 0))
    if rs is not None:
        rows.append(_row("sprung_mass", "Sprung mass", rs.sprung_mass_kg, "kg", 1, "", rs.sources.get("unsprung_mass_front_kg", "")))
        rows.append(_row("sprung_cg_height", "Sprung CG height", rs.sprung_cg_height_mm, "mm", 1))
    groups.append({"id": "mass", "title": "Mass", "rows": rows})

    # ---------------------------------------------------------------- static alignment
    rows = []
    for ax in ("front", "rear"):
        r, a = ro[ax], ax.capitalize()
        rows += [_row(f"camber_{ax}", f"{a} camber", r.get("camber_deg"), "deg", 3),
                 _row(f"toe_{ax}", f"{a} toe (+ in)", r.get("toe_deg"), "deg", 3),
                 _row(f"caster_{ax}", f"{a} caster", r.get("caster_deg"), "deg", 2),
                 _row(f"kpi_{ax}", f"{a} kingpin inclination", r.get("kpi_deg"), "deg", 2),
                 _row(f"scrub_{ax}", f"{a} scrub radius", r.get("scrub_radius_mm"), "mm", 1),
                 _row(f"trail_{ax}", f"{a} mechanical trail", r.get("trail_mm"), "mm", 1),
                 _row(f"bump_steer_{ax}", f"{a} bump steer", r.get("bump_steer_deg_per_m"), "deg/m", 2,
                      "toe change per metre of bump at ride height"),
                 _row(f"bump_camber_{ax}", f"{a} camber gain", r.get("bump_camber_deg_per_m"), "deg/m", 1,
                      "camber change per metre of bump at ride height")]
    groups.append({"id": "alignment", "title": "Static alignment and gains", "rows": rows})

    # ---------------------------------------------------------------- rates
    rows = []
    kt, kt_src = _car_value(s, "tyre_vertical_stiffness_N_per_mm")
    for ax in ("front", "rear"):
        a = ax.capitalize()
        k = s.spring_rate(ax)
        mr = _f(ro[ax].get("motion_ratio"))
        kw = _f(ro[ax].get("wheel_rate_N_per_mm"))
        rows += [_row(f"spring_{ax}", f"{a} spring rate", k, "N/mm", 1, "" if k is not None else "enter it in Car data"),
                 _row(f"mr_{ax}", f"{a} motion ratio", mr, "", 4, "damper travel per wheel travel at ride height"),
                 _row(f"wheel_rate_{ax}", f"{a} wheel rate", kw, "N/mm", 2,
                      "spring rate times motion ratio squared" if kw is not None else "needs the spring rate")]
        ride = None if kw is None or kt is None else kw * kt / (kw + kt)
        rows.append(_row(f"ride_rate_{ax}", f"{a} ride rate", ride, "N/mm", 2,
                         "wheel rate in series with the tyre" if ride is not None else
                         "needs the wheel rate and the tyre vertical stiffness (Car data)", kt_src))
        freq = None
        if ride is not None and rs is not None and mass is not None and fwf is not None:
            ms_axle = rs.sprung_mass_kg * (rs.sprung_front_fraction if ax == "front" else 1.0 - rs.sprung_front_fraction)
            if ms_axle > 0:
                freq = math.sqrt(ride * 1e3 / (ms_axle / 2.0)) / (2.0 * math.pi)
        rows.append(_row(f"ride_freq_{ax}", f"{a} ride frequency", freq, "Hz", 2,
                         "sprung corner mass on the ride rate" if freq is not None else
                         "needs the ride rate and the masses (Car data)"))
    if kt is not None:
        rows.append(_row("tyre_rate", "Tyre vertical stiffness", kt, "N/mm", 1, "", kt_src))
    groups.append({"id": "rates", "title": "Springs and rates", "rows": rows})

    # ---------------------------------------------------------------- roll
    rows = []
    for ax in ("front", "rear"):
        rows.append(_row(f"rc_height_{ax}", f"{ax.capitalize()} roll centre height", ro[ax].get("krc_z_mm"), "mm", 1))
    if rs is None:
        rows.append(_row("roll_stiffness", "Roll stiffness, gradient and load transfer split", None, "", 0, need))
    else:
        def nm(x: float) -> float:
            return x * NM_PER_DEG
        rows += [
            _row("roll_axis_cg", "Roll axis height at the CG", rs.roll_axis_height_at_cg_mm, "mm", 1),
            _row("k_phi_springs_front", "Front roll stiffness from the springs", nm(rs.k_phi_springs_front_Nmm_per_rad), "N m/deg", 1,
                 "half the wheel rate times the track squared"),
            _row("k_phi_arb_front", "Front roll stiffness from the anti-roll bar", nm(rs.k_phi_arb_front_Nmm_per_rad), "N m/deg", 1,
                 "" if rs.k_phi_arb_front_Nmm_per_rad else "no front bar in the hardpoint file"),
            _row("k_phi_front", "Front roll stiffness, suspension", nm(rs.k_phi_front_Nmm_per_rad), "N m/deg", 1,
                 "springs plus bar, tyres rigid"),
            _row("k_phi_springs_rear", "Rear roll stiffness from the springs", nm(rs.k_phi_springs_rear_Nmm_per_rad), "N m/deg", 1),
            _row("k_phi_arb_rear", "Rear roll stiffness from the anti-roll bar", nm(rs.k_phi_arb_rear_Nmm_per_rad), "N m/deg", 1,
                 "" if rs.k_phi_arb_rear_Nmm_per_rad else "no rear bar in the hardpoint file"),
            _row("k_phi_rear", "Rear roll stiffness, suspension", nm(rs.k_phi_rear_Nmm_per_rad), "N m/deg", 1,
                 "springs plus bar, tyres rigid"),
            _row("k_phi_total", "Total roll stiffness, suspension", nm(rs.k_phi_front_Nmm_per_rad + rs.k_phi_rear_Nmm_per_rad), "N m/deg", 1),
            _row("k_phi_share", "Front share of roll stiffness", rs.front_share_pct, "%", 1),
            _row("k_phi_front_tyres", "Front roll stiffness with tyres", nm(rs.k_phi_total_front_Nmm_per_rad), "N m/deg", 1,
                 "suspension in series with the tyres: what the body feels" if math.isfinite(rs.k_phi_total_front_Nmm_per_rad)
                 else "needs the tyre vertical stiffness (Car data)"),
            _row("k_phi_rear_tyres", "Rear roll stiffness with tyres", nm(rs.k_phi_total_rear_Nmm_per_rad), "N m/deg", 1,
                 "" if math.isfinite(rs.k_phi_total_rear_Nmm_per_rad) else "needs the tyre vertical stiffness (Car data)"),
            _row("roll_gradient_susp", "Roll gradient, suspension", rs.roll_gradient_suspension_deg_per_g, "deg/g", 3,
                 "body against the wheels, tyres rigid"),
            _row("roll_gradient_body", "Roll gradient, body to ground", rs.roll_gradient_body_ground_deg_per_g, "deg/g", 3,
                 "with the tyres' deflection" if math.isfinite(rs.roll_gradient_body_ground_deg_per_g)
                 else "needs the tyre vertical stiffness (Car data)"),
            _row("lltd", "Lateral load transfer, front share", rs.lltd_front_pct, "%", 1, "tyres rigid"),
            _row("lltd_tyres", "Lateral load transfer, front share, with tyres", rs.lltd_front_tyres_pct, "%", 1,
                 "" if math.isfinite(rs.lltd_front_tyres_pct) else "needs the tyre vertical stiffness (Car data)"),
        ]
        notes += [f"Roll: {w}" for w in rs.warnings]
    groups.append({"id": "roll", "title": "Roll", "rows": rows})

    # ---------------------------------------------------------------- anti geometry and travel
    rows = []
    fa = (s._anti("front") or {}).get("note", "")
    b, d = _f(fl.get("anti_braking_pct")), _f(rl.get("anti_driving_pct"))
    rows.append(_row("anti_dive", "Anti-dive", b if b is not None else fl.get("anti_braking_full_share_pct"), "%", 1,
                     "" if b is not None else "front brakes taking the whole braking force: enter the brake bias in Car data for the actual value"))
    rb = _f(rl.get("anti_braking_pct"))
    rows.append(_row("anti_lift", "Anti-lift, rear under braking", rb if rb is not None else rl.get("anti_braking_full_share_pct"), "%", 1,
                     "" if rb is not None else "rear brakes taking the whole braking force: enter the brake bias in Car data for the actual value"))
    rows.append(_row("anti_squat", "Anti-squat", d if d is not None else rl.get("anti_driving_full_share_pct"), "%", 1,
                     "" if d is not None else "rear axle taking the whole drive force"))
    fd = _f(fl.get("anti_driving_pct"))
    if fd is not None:
        rows.append(_row("anti_lift_front", "Anti-lift, front under drive", fd, "%", 1))
    if fa:
        notes.append(f"Anti geometry: {fa}")
    groups.append({"id": "anti", "title": "Anti geometry", "rows": rows})

    rows = []
    for ax in ("front", "rear"):
        tr = s.travel(ax).get("fs") or {}
        a = ax.capitalize()
        if "error" in s.travel(ax):
            rows.append(_row(f"travel_{ax}", f"{a} wheel travel", None, "mm", 1, s.travel(ax)["error"]))
            continue
        bump = (tr.get("bump") or {}).get("value_mm")
        reb = (tr.get("rebound") or {}).get("value_mm")
        rows += [_row(f"travel_bump_{ax}", f"{a} bump travel", bump, "mm", 1, (tr.get("bump") or {}).get("text", "")),
                 _row(f"travel_rebound_{ax}", f"{a} rebound travel", reb, "mm", 1, (tr.get("rebound") or {}).get("text", "")),
                 _row(f"travel_total_{ax}", f"{a} total travel", None if bump is None or reb is None else bump + reb, "mm", 1)]
    groups.append({"id": "travel", "title": "Wheel travel", "rows": rows})

    # ---------------------------------------------------------------- steering
    rows = []
    ls = lock_state(s)
    if not ls.get("available"):
        rows.append(_row("steering", "Steering", None, "", 0, ls.get("reason", "")))
    else:
        full = ls["full"]
        in_proj = ((s.project.vehicle if s.project else {}) or {}).get("max_rack_travel_mm") is not None
        src = "assumed" if ls["rack_source"] == "assumed" else ("Car data" if in_proj else "hardpoint file")
        at = f"at {full['rack_mm']:.1f} mm of rack"
        rows += [
            _row("rack_travel", "Rack travel each way", ls["rack_travel_mm"], "mm", 1, "", src),
            _row("steer_rate", "Steering rate on centre", ls["on_centre_deg_per_mm"], "deg/mm", 3,
                 "road wheel angle per mm of rack at straight ahead"),
            _row("steering_ratio", "Steering ratio", ls["steering_ratio"], ": 1", 2,
                 "steering wheel angle per road wheel angle" if ls["steering_ratio"] is not None
                 else "needs the rack travel per steering wheel turn (C-factor)"),
            _row("lock_turns", "Steering wheel turns, lock to lock", ls["lock_to_lock_turns"], "turns", 2,
                 "" if ls["lock_to_lock_turns"] is not None else "needs the C-factor"),
            _row("lock_inner", "Inner wheel angle at full lock", full["inner_deg"], "deg", 2, at),
            _row("lock_outer", "Outer wheel angle at full lock", full["outer_deg"], "deg", 2, at),
            _row("ackermann_lock", "Ackermann at full lock", full["ackermann_pct"], "%", 1,
                 "100 % is the geometric ideal, 0 % parallel steer"),
            _row("turn_radius", "Turning radius, outer front wheel", full["radius_outer_m"], "m", 2,
                 "wheelbase over the sine of the outer wheel angle"),
            _row("turn_circle", "Turning circle, kerb to kerb", full["circle_kerb_m"], "m", 2,
                 "diameter swept by the outer front tyre's outer edge"),
            _row("turn_radius_inner", "Turning radius, inner front wheel", full["radius_inner_m"], "m", 2),
            _row("turn_radius_rear_outer", "Rear axle centre radius, from the outer wheel", full["radius_rear_axle_outer_m"], "m", 2),
            _row("turn_radius_rear_inner", "Rear axle centre radius, from the inner wheel", full["radius_rear_axle_inner_m"], "m", 2,
                 "equal to the value above at 100 % Ackermann"),
            _row("steer_axis_track", "Kingpin track at the ground", ls["steer_axis_track_mm"], "mm", 1,
                 "between the two steering axes at the ground: the track the Ackermann formula uses"),
            _row("over_centre", "Rack travel where the linkage goes over centre", ls["over_centre_rack_mm"], "mm", 1,
                 "" if ls["over_centre_rack_mm"] is not None else "not within twice the rack travel"),
            _row("over_centre_margin", "Margin to over centre", ls["over_centre_margin_mm"], "mm", 1,
                 "" if ls["over_centre_margin_mm"] is not None else "not within twice the rack travel"),
        ]
        notes += [f"Steering: {n}" for n in ls.get("notes", [])]
    groups.append({"id": "steering", "title": "Steering", "rows": rows})

    out = {"name": s.project.name if s.project else "", "groups": groups, "notes": notes, "generation": gen}
    with s._lock:
        if s.generation == gen:
            s._tables[key] = out
    return out


def numbers_csv(data: Mapping[str, Any]) -> str:
    """The table as CSV text (group, value name, value, unit, note, source)."""
    import csv
    import io
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["group", "name", "value", "unit", "note", "source"])
    for g in data["groups"]:
        for r in g["rows"]:
            v = r["value"]
            w.writerow([g["title"], r["label"], "" if v is None else (v if isinstance(v, str) else f"{v:.{r['digits']}f}"),
                        r["unit"], r["note"], r["source"]])
    return buf.getvalue()


def numbers_text(data: Mapping[str, Any]) -> str:
    """The table as plain text for the terminal."""
    lines = [f"Car numbers: {data['name']}"]
    for g in data["groups"]:
        lines.append("")
        lines.append(g["title"])
        for r in g["rows"]:
            v = r["value"]
            val = "not available" if v is None else (v if isinstance(v, str) else f"{v:.{r['digits']}f}")
            unit = f" {r['unit']}" if r["unit"] and v is not None else ""
            tail = f"   ({r['note']})" if r["note"] and v is None else ""
            lines.append(f"  {r['label']:<52}{val:>12}{unit}{tail}")
    for n in data["notes"]:
        lines.append("")
        lines.append(f"Note: {n}")
    return "\n".join(lines)


__all__ = ["car_numbers", "lock_state", "numbers_csv", "numbers_text"]
