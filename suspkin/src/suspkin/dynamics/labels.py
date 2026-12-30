"""Human names for setup keys, values and runs ("Front ARB 300 Nm/deg", "Rear spring 35 N/mm"), so no raw dotted key
reaches the app (desktop/DESIGN.md: sentence case, no middle-dot separators)."""
from __future__ import annotations

from typing import Any, Mapping

#: dotted key -> (short name, unit)
LABELS: dict[str, tuple[str, str]] = {
    "mass.total_kg": ("Mass", "kg"), "mass.cg_height_mm": ("CG height", "mm"),
    "mass.front_weight_fraction": ("Front weight fraction", ""), "mass.cg_y_mm": ("CG lateral offset", "mm"),
    "mass.unsprung_kg": ("Unsprung mass (front, rear)", "kg"),
    "mass.gyration_roll_of_track": ("Roll gyration radius / track", ""),
    "mass.gyration_pitch_of_wheelbase": ("Pitch gyration radius / wheelbase", ""),
    "mass.gyration_yaw_of_wheelbase": ("Yaw gyration radius / wheelbase", ""),
    "mass.inertia": ("Sprung inertias", "kg m²"),
    "mass.wheel_inertia_kgm2": ("Wheel spin inertia (front, rear)", "kg m²"),
    "springs.front.rate_N_per_mm": ("Front spring", "N/mm"), "springs.rear.rate_N_per_mm": ("Rear spring", "N/mm"),
    "springs.front.preload_N": ("Front spring preload", "N"), "springs.rear.preload_N": ("Rear spring preload", "N"),
    "dampers.front.bump": ("Front damper, bump", ""), "dampers.front.rebound": ("Front damper, rebound", ""),
    "dampers.rear.bump": ("Rear damper, bump", ""), "dampers.rear.rebound": ("Rear damper, rebound", ""),
    "arb.front.at_bar_Nm_per_deg": ("Front ARB", "Nm/deg"), "arb.rear.at_bar_Nm_per_deg": ("Rear ARB", "Nm/deg"),
    "arb.front.geometry": ("Front ARB geometry", ""), "arb.rear.geometry": ("Rear ARB geometry", ""),
    "arb.front.rate_deg_per_mm": ("Front ARB motion ratio", "deg/mm"),
    "arb.rear.rate_deg_per_mm": ("Rear ARB motion ratio", "deg/mm"),
    "stops.front.bump_gap_mm": ("Front bump-stop gap", "mm"), "stops.rear.bump_gap_mm": ("Rear bump-stop gap", "mm"),
    "stops.front.bump_rate_N_per_mm": ("Front bump-stop rate", "N/mm"),
    "stops.rear.bump_rate_N_per_mm": ("Rear bump-stop rate", "N/mm"),
    "stops.front.progression_mm": ("Front bump-stop progression", "mm"),
    "stops.rear.progression_mm": ("Rear bump-stop progression", "mm"),
    "stops.front.droop_gap_mm": ("Front droop-stop gap", "mm"), "stops.rear.droop_gap_mm": ("Rear droop-stop gap", "mm"),
    "stops.front.droop_rate_N_per_mm": ("Front droop-stop rate", "N/mm"),
    "stops.rear.droop_rate_N_per_mm": ("Rear droop-stop rate", "N/mm"),
    "aero.ClA_m2": ("ClA", "m²"), "aero.CdA_m2": ("CdA", "m²"), "aero.front_split": ("Aero front split", ""),
    "aero.air_density_kg_m3": ("Air density", "kg/m³"), "aero.drag_height_mm": ("Drag height", "mm"),
    "aero.ride_height_map": ("Aero ride-height map", ""),
    "powertrain.layout": ("Powertrain", ""), "powertrain.motor.peak_torque_Nm": ("Motor torque", "Nm"),
    "powertrain.motor.reduction": ("Reduction", ""), "powertrain.motor.max_power_kW": ("Motor power", "kW"),
    "powertrain.motor.max_speed_rpm": ("Motor max speed", "rpm"), "powertrain.motor.efficiency": ("Efficiency", ""),
    "powertrain.motor.rotor_inertia_kgm2": ("Rotor inertia", "kg m²"),
    "powertrain.total_power_limit_kW": ("Power limit", "kW"), "powertrain.diff": ("Differential", ""),
    "powertrain.torque_split": ("Torque split", ""), "powertrain.traction_control.enabled": ("Traction control", ""),
    "powertrain.traction_control.slip_target": ("Traction-control slip target", ""),
    "brakes.max_total_torque_Nm": ("Brake torque", "Nm"), "brakes.bias_front": ("Brake bias front", ""),
    "brakes.location": ("Brakes", ""), "steering.max_rack_mm": ("Rack travel limit", "mm"),
    "steering.rack_rate_mm_per_s": ("Rack rate", "mm/s"), "tyre.file": ("Tyre file", ""),
    "tyre.LMUX": ("Grip scaling LMUX", ""), "tyre.LMUY": ("Grip scaling LMUY", ""),
    "tyre.vertical_stiffness_N_per_mm": ("Tyre vertical stiffness", "N/mm"),
    "tyre.rolling_resistance": ("Rolling resistance", ""),
    "tyre.low_speed_damping_s": ("Low-speed slip damping", "s"),
    "tyre.pressure_kPa": ("Tyre pressure", "kPa"), "tyre.thermal.enabled": ("Tyre thermal model", ""),
    "tyre.thermal.heat_capacity_J_per_K": ("Tyre heat capacity", "J/K"),
    "tyre.thermal.heating_share": ("Share of slip power heating the tyre", ""),
    "tyre.thermal.cooling_W_per_K": ("Tyre cooling at rest", "W/K"),
    "tyre.thermal.cooling_W_per_K_per_mps": ("Tyre cooling per m/s", "W/K per m/s"),
    "tyre.thermal.ambient_C": ("Ambient temperature", "°C"), "tyre.thermal.initial_C": ("Tyre start temperature", "°C"),
    "tyre.thermal.grip_curve": ("Grip against tyre temperature", ""),
}

def _ev_labels() -> None:
    from suspkin.dynamics.powertrain import LABELS as EV
    LABELS.update(EV)


_ev_labels()

TRACK_NAMES = {"accel": "Acceleration", "skidpad": "Skidpad", "points": "Drawn track", "csv": "Track file",
               "step_steer": "Step steer", "ramp_steer": "Ramp steer", "circle": "Constant radius",
               "bump": "Single-wheel bump", "kerb": "Kerb strike", "sine": "Sine road", "straight": "Straight",
               "endurance": "Endurance", "freq_steer": "Steering frequency response",
               "brake_in_turn": "Brake in a turn", "lift_off": "Lift off in a turn",
               "lane_change": "Double lane change", "slalom": "Slalom"}


def label(key: str) -> str:
    """Human name of a dotted setup key (a fallback that reads the key's words when it is not in the table)."""
    base = key.rsplit(".", 1)[0] if key.split(".")[-1].isdigit() else key
    if base in LABELS:
        name = LABELS[base][0]
        if base != key:
            name = name.replace(" (front, rear)", "") + (", front" if key.endswith(".0") else ", rear")
        return name
    words = [w for w in key.replace("_", " ").split(".") if w]
    return " ".join(words).capitalize()


def unit(key: str) -> str:
    base = key.rsplit(".", 1)[0] if key.split(".")[-1].isdigit() else key
    return LABELS.get(base, ("", ""))[1]


def value_text(key: str, v: Any) -> str:
    """A value with its unit ("300 Nm/deg", "0.65", "hub4"), lists of numbers as "14, 15 kg"."""
    u = unit(key)
    if isinstance(v, bool):
        return "on" if v else "off"
    if isinstance(v, (int, float)):
        return f"{v:g}" + (f" {u}" if u else "")
    if isinstance(v, list) and v and all(isinstance(x, (int, float)) for x in v):
        return ", ".join(f"{x:g}" for x in v) + (f" {u}" if u else "")
    if isinstance(v, list):
        return f"{len(v)} points"
    if v is None:
        return "not set"
    return str(v)


def change_text(key: str, v: Any) -> str:
    """"Front ARB 300 Nm/deg"."""
    return f"{label(key)} {value_text(key, v)}"


def run_label(raw: Mapping[str, Any], raw0: Mapping[str, Any], spec: Mapping[str, Any]) -> str:
    """A run's name: the event, then the setup changes against the loaded file ("Skidpad, front ARB 300 Nm/deg")."""
    from suspkin.dynamics.runs import _flat
    a, b = _flat(dict(raw0)), _flat(dict(raw))
    skip = ("name", "assumed", "not_assumed")
    ch = [change_text(k, b[k]) for k in sorted(b) if k.split(".")[0] not in skip and a.get(k) != b[k]]
    ch = [c[0].lower() + c[1:] if c[:2] not in ("Cl", "Cd") else c for c in ch]
    head = TRACK_NAMES.get(str(spec.get("kind")), str(spec.get("kind", "run")).capitalize())
    if spec.get("line") == "optimised":
        head += ", optimised line"
    return head + (", " + ", ".join(ch[:3]) + (", …" if len(ch) > 3 else "") if ch else ", baseline")


# vehicle-model extensions (compliance, steering system, aero map, rig)
from suspkin.dynamics.labels_ext import EXT_LABELS, EXT_TRACK_NAMES  # noqa: E402

LABELS.update(EXT_LABELS)
TRACK_NAMES.update(EXT_TRACK_NAMES)
