"""The car data the ground clearance needs beyond the geometry, each value with where it came from: the car data (the
project's vehicle block or a hardpoint file), or assumed (a generic FS value, said in every output that uses it).

Assumed values (``ASSUMED``) are the simulator's generic FS car (suspkin/library/dynamics_defaults.yaml) where it has
one, the rims library's generic 13 in tyre for the vertical stiffness, and 1.6 g for the braking and lateral
accelerations of the load cases (a well-sorted FS car on its tyres, without downforce).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping

from suspkin.ground.geometry import TYRE_KT_DEFAULT

#: key -> (assumed value, words)
ASSUMED: dict[str, tuple[Any, str]] = {
    "mass_kg": (280.0, "total mass with driver"),
    "cg_height_mm": (280.0, "CG height"),
    "front_weight_fraction": (0.47, "front weight fraction"),
    "unsprung_mass_front_kg": (14.0, "front unsprung mass per corner"),
    "unsprung_mass_rear_kg": (14.0, "rear unsprung mass per corner"),
    "brake_front_fraction": (0.65, "brake bias (front share)"),
    "tyre_vertical_stiffness_N_per_mm": (TYRE_KT_DEFAULT, "tyre vertical stiffness"),
    "max_braking_g": (1.6, "maximum braking deceleration"),
    "max_lateral_g": (1.6, "maximum lateral acceleration"),
    "spring_rate_front": (45.0, "front spring rate"),
    "spring_rate_rear": (45.0, "rear spring rate"),
    "driver_mass_kg": (75.0, "driver mass"),
}
UNITS = {"mass_kg": "kg", "cg_height_mm": "mm", "front_weight_fraction": "", "unsprung_mass_front_kg": "kg",
         "unsprung_mass_rear_kg": "kg", "brake_front_fraction": "", "tyre_vertical_stiffness_N_per_mm": "N/mm",
         "max_braking_g": "g", "max_lateral_g": "g", "spring_rate_front": "N/mm", "spring_rate_rear": "N/mm",
         "driver_mass_kg": "kg"}
#: other names of the same quantity in a hardpoint file's vehicle block
ALIASES = {"mass_kg": ("total_mass_kg",)}


def _v(x: Any) -> Any:
    return x.get("value") if isinstance(x, Mapping) and "value" in x else x


def _num(x: Any) -> float | None:
    x = _v(x)
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    f = float(x)
    return f if math.isfinite(f) else None


@dataclass
class ClearanceCarData:
    """The values (``values``), their sources (``sources``: 'car data' | 'assumed' | 'hardpoint file ...') and the
    brake layout per axle."""

    values: dict[str, float] = field(default_factory=dict)
    sources: dict[str, str] = field(default_factory=dict)
    brake_reaction: dict[str, str] = field(default_factory=lambda: {"front": "outboard", "rear": "outboard"})
    arb: dict[str, Any] = field(default_factory=dict)
    #: per axle the bump stop: gap at the damper from ride height (mm) and its rate at the damper (N/mm), None when
    #: not given (``bump_stop_gap_mm``, ``bump_stop_rate_N_per_mm``)
    bump_stop: dict[str, tuple[float | None, float | None]] = field(default_factory=dict)

    def __getitem__(self, k: str) -> float:
        return self.values[k]

    @property
    def assumed(self) -> list[str]:
        return [k for k, s in self.sources.items() if s == "assumed"]

    def assumed_text(self, keys: Any = None) -> str:
        """'assumed: mass 280 kg, CG height 280 mm' for the assumed ones of ``keys`` (all by default), '' when none."""
        ks = [k for k in (keys or self.values) if self.sources.get(k) == "assumed"]
        if not ks:
            return ""
        return "assumed: " + ", ".join(f"{ASSUMED[k][1]} {self.values[k]:g}{(' ' + UNITS[k]) if UNITS[k] else ''}"
                                       for k in ks)

    def to_dict(self) -> dict[str, Any]:
        return {"values": dict(self.values), "sources": dict(self.sources), "assumed": self.assumed,
                "brake_reaction": dict(self.brake_reaction),
                "bump_stop": {ax: {"gap_mm": g, "rate_N_per_mm": r} for ax, (g, r) in self.bump_stop.items()}}


def clearance_car_data(vehicle: Mapping[str, Any] | None, spring_rates: Mapping[str, float | None] | None = None,
                       wheel_kt: float | None = None) -> ClearanceCarData:
    """The values from the car-level vehicle data (``Session.vehicle_data()``), the spring rates per axle (the
    project's, else the files'), and a tyre stiffness from the wheel spec (``wheel_kt``) before the assumed one."""
    veh = dict(vehicle or {})
    out = ClearanceCarData()
    for k, (default, _w) in ASSUMED.items():
        v = None
        if k.startswith("spring_rate_"):
            v = (spring_rates or {}).get(k.rsplit("_", 1)[1])
            v = _num(v)
        else:
            v = _num(veh.get(k))
            if v is None:
                for a in ALIASES.get(k, ()):
                    v = _num(veh.get(a))
                    if v is not None:
                        break
        if v is None and k == "brake_front_fraction" and _v(veh.get(k)) == "ideal":
            v = None
        if v is None and k == "tyre_vertical_stiffness_N_per_mm" and wheel_kt is not None:
            out.values[k], out.sources[k] = float(wheel_kt), "wheel spec (rims library)"
            continue
        if v is None or (k != "front_weight_fraction" and k != "brake_front_fraction" and v <= 0):
            out.values[k], out.sources[k] = float(default), "assumed"
        else:
            out.values[k], out.sources[k] = float(v), "car data"
    from suspkin.travel import axle_value
    for ax in ("front", "rear"):
        gap = _num(axle_value(veh, "bump_stop_gap_mm", ax))
        rate = _num(axle_value(veh, "bump_stop_rate_N_per_mm", ax))
        out.bump_stop[ax] = (gap if gap is not None and gap >= 0 else None, rate if rate is not None and rate > 0
                             else None)
    br = _v(veh.get("brake_reaction"))
    if isinstance(br, str) and br in ("outboard", "inboard"):
        out.brake_reaction = {"front": br, "rear": br}
    elif isinstance(br, Mapping):
        out.brake_reaction.update({k: str(_v(x)) for k, x in br.items() if k in ("front", "rear")
                                   and _v(x) in ("outboard", "inboard")})
    return out


__all__ = ["ASSUMED", "ClearanceCarData", "UNITS", "clearance_car_data"]
