"""The Simulation workspace's powertrain and racing-line pieces (``server.sim`` uses them): the setup fields of the
electric powertrain, the powertrain summary the setup panel draws (wheel-force envelope, pack), and the track view
with the optimised line beside the centreline."""
from __future__ import annotations

from typing import Any

#: editor fields: (group, dotted key, label, unit, kind, options)
FIELDS: list[tuple[str, str, str, str, str, Any]] = [
    ("Powertrain", "powertrain.layout", "Motors", "", "select", ["hub4", "rear_hub2", "rear_diff", "front_diff"]),
    ("Powertrain", "powertrain.motor_location", "Motor location", "", "select", ["hub", "inboard"]),
    ("Powertrain", "powertrain.motor.peak_torque_Nm", "Motor peak torque", "Nm", "number", None),
    ("Powertrain", "powertrain.motor.continuous_torque_Nm", "Motor continuous torque", "Nm", "number", None),
    ("Powertrain", "powertrain.motor.max_power_kW", "Motor peak power", "kW", "number", None),
    ("Powertrain", "powertrain.motor.continuous_power_kW", "Motor continuous power", "kW", "number", None),
    ("Powertrain", "powertrain.motor.max_speed_rpm", "Motor max speed", "rpm", "number", None),
    ("Powertrain", "powertrain.motor.reduction", "Reduction", "-", "number", None),
    ("Powertrain", "powertrain.motor.gear_efficiency", "Gear efficiency", "-", "number", None),
    ("Powertrain", "powertrain.inverter.efficiency", "Inverter efficiency", "-", "number", None),
    ("Powertrain", "powertrain.total_power_limit_kW", "Power limit (accumulator)", "kW", "number", None),
    ("Powertrain", "powertrain.diff", "Differential", "", "select", ["open", "locked"]),
    ("Battery", "powertrain.battery.series_cells", "Cells in series", "", "number", None),
    ("Battery", "powertrain.battery.capacity_Ah", "Capacity", "Ah", "number", None),
    ("Battery", "powertrain.battery.internal_resistance_ohm", "Pack resistance", "Ω", "number", None),
    ("Battery", "powertrain.battery.soc_start", "Start SOC", "-", "number", None),
    ("Battery", "powertrain.battery.max_discharge_A", "Discharge current limit", "A", "number", None),
    ("Battery", "powertrain.battery.max_charge_A", "Charge current limit", "A", "number", None),
    ("Battery", "powertrain.thermal.coolant_C", "Coolant temperature", "°C", "number", None),
    ("Battery", "powertrain.thermal.motor.derate_start_C", "Motor derating from", "°C", "number", None),
    ("Battery", "powertrain.thermal.inverter.derate_start_C", "Inverter derating from", "°C", "number", None),
    ("Control", "powertrain.regen.enabled", "Regenerative braking", "", "bool", None),
    ("Control", "powertrain.regen.front_share", "Regen front share", "-", "number", None),
    ("Control", "powertrain.traction_control.enabled", "Traction control", "", "bool", None),
    ("Control", "powertrain.traction_control.slip_target", "Slip target", "-", "number", None),
    ("Control", "powertrain.traction_control.kp_Nm", "Traction control P gain", "Nm", "number", None),
    ("Control", "powertrain.traction_control.ki_Nm_per_s", "Traction control I gain", "Nm/s", "number", None),
    ("Control", "powertrain.torque_vectoring.enabled", "Torque vectoring", "", "bool", None),
    ("Control", "powertrain.torque_vectoring.gain_Nm_s_per_rad", "Torque vectoring gain", "Nm s/rad", "number", None),
    ("Control", "powertrain.torque_vectoring.reference_understeer_deg_per_g", "Reference understeer", "deg/g",
     "number", None),
]

LAYOUT_TEXT = {"hub4": "four motors", "rear_hub2": "two rear motors", "rear_diff": "one motor, rear differential",
               "front_diff": "one motor, front differential"}


def powertrain_view(s: Any) -> dict[str, Any]:
    """The setup's powertrain at a glance: total wheel force against speed (peak, continuous, the power limit), the
    pack's open-circuit voltage and energy (``dynamics.powertrain.envelope``)."""
    from suspkin.dynamics.powertrain import envelope
    try:
        e = envelope(s)
    except Exception as exc:  # noqa: BLE001 - the panel shows the reason instead of the plot
        return {"error": str(exc)}
    e["layout_text"] = LAYOUT_TEXT.get(str(s.get("powertrain.layout")), str(s.get("powertrain.layout")))
    return e


def track_view(sim: Any, spec: dict[str, Any]) -> dict[str, Any]:
    """The track geometry for drawing; with ``line: optimised`` the minimum-curvature line for the current setup's car
    width, the centreline beside it and the line's numbers."""
    from suspkin.dynamics.sweep import track_from_spec
    from suspkin.server.session import SessionError
    from suspkin.server.sim import _clean
    spec = dict(spec)
    if spec.get("line") == "optimised" and "car_half_width_m" not in spec:
        from suspkin.dynamics.racing_line import setup_half_width
        try:
            spec["car_half_width_m"] = setup_half_width(sim.setup())
        except Exception:  # noqa: BLE001 - a typical half width
            pass
    from suspkin.dynamics.manoeuvres import KINDS as _MAN
    if spec.get("kind") in _MAN and "car_width_m" not in spec:
        # the cone lanes of a manoeuvre are sized from the car's width, as the run sizes them
        from suspkin.dynamics.racing_line import setup_half_width
        try:
            spec["car_width_m"] = 2.0 * setup_half_width(sim.setup())
        except Exception:  # noqa: BLE001 - a typical width
            pass
    try:
        t = track_from_spec(spec)
    except (KeyError, ValueError, OSError) as exc:
        raise SessionError(f"track: {exc}" if spec.get("kind") not in _MAN else str(exc)) from exc
    step = max(1, len(t.x) // 1500)
    d = t.to_dict(step)
    info = dict(d.get("info") or {})
    cl = info.pop("centreline_xy", None)
    d["info"] = info
    if cl is not None:
        d["racing_line"] = True
        d["centreline"] = cl[::max(1, len(cl) // 1500)]
    if getattr(t, "surface", None) is not None:          # road features (dynamics.road), drawn in the replay
        d["surface"] = t.surface.grid()
    return _clean(d, 4)
