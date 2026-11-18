"""What the checks look at: one corner (any corner topology) or one vehicle, computed lazily and once.

The corner context builds the model, sweeps it over the car's design travel (``suspkin.travel``: the damper stroke,
bump stop and linkage limit, or the project's design travel; the preset's wheel travel only when none is known) (and the rack travel when there is a
rack: ``max_rack_travel_mm`` from the vehicle block, else ±30 mm), solves the design pose and, on demand, the
symmetric roll states, the hardpoint sensitivities and the compliance. Every solve goes through the library's
statuses: a failure becomes a finding, never an exception.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from suspkin.diagnostics.thresholds import Thresholds
from suspkin.model.hardpoints import CornerHardpoints, HardpointFile


def _value(v: Any) -> Any:
    """A vehicle-block entry's value: ``{value: ...}`` unwrapped; a mapping without ``value`` (a layout such as
    ``brake_reaction: {front: outboard, rear: inboard}``) is the value itself."""
    return v.get("value") if isinstance(v, dict) and "value" in v else v


@dataclass
class CornerContext:
    """Lazy per-corner data for the checks. ``axle`` 'front' / 'rear' / None; ``vehicle`` the merged vehicle block
    (file, then project overrides)."""

    hp: CornerHardpoints
    th: Thresholds
    hf: HardpointFile | None = None
    axle: str | None = None
    vehicle: dict[str, Any] = field(default_factory=dict)
    label: str = ""
    #: the other axle's file block: its car-level values (CG, wheelbase) when this file lacks them, never its
    #: per-corner ones (springs, dampers, stops)
    other_vehicle: dict[str, Any] = field(default_factory=dict)
    _cache: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        from suspkin.travel import axle_vehicle
        if not self.label:
            self.label = self.hp.corner_id
        if self.axle is None and self.hf is not None and self.hf.axle in ("front", "rear"):
            self.axle = self.hf.axle
        # this corner's own file, then the project's values per key and axle (suspkin.travel.axle_vehicle)
        self.vehicle = axle_vehicle((self.hf.vehicle if self.hf else {}) or {}, self.vehicle, self.axle,
                                    self.other_vehicle)

    def cached(self, key: str, fn: Callable[[], Any]) -> Any:
        if key not in self._cache:
            self._cache[key] = fn()
        return self._cache[key]

    def v(self, key: str, default: Any = None) -> Any:
        """A vehicle-block value (bare number or {value: ...})."""
        x = self.vehicle.get(key, default)
        return default if x is None else x

    def vnum(self, key: str) -> float:
        x = self.v(key)
        try:
            return float(x)
        except (TypeError, ValueError):
            return math.nan

    # ------------------------------------------------------------------ model and solves
    @property
    def model(self):  # noqa: ANN201 - CornerModel or None
        def build():
            from suspkin.model.corner import build_corner
            try:
                return build_corner(self.hp)
            except (ValueError, np.linalg.LinAlgError, FloatingPointError, KeyError) as exc:
                self._cache["model_error"] = str(exc)
                return None
        return self.cached("model", build)

    @property
    def has_rack(self) -> bool:
        return self.hp.topology.steering == "rack"

    @property
    def rack_max(self) -> float:
        r = self.vnum("max_rack_travel_mm")
        return (r if math.isfinite(r) and r > 0 else 30.0) * float(self.th.travel().get("rack_fraction", 1.0))

    def travel(self):  # noqa: ANN201 - suspkin.travel.AxleTravel or None
        """The car's travel (``suspkin.travel``: damper stroke, bump stop, linkage limit, or a project design
        travel); None when it cannot be measured (no wheel-centre driver, a model that does not build)."""
        def run():
            from suspkin.travel import axle_travel
            m = self.model
            if m is None or "wheel_centre_z" not in m.drivers:
                return None
            try:
                return axle_travel(m, self.vehicle, self.axle, self.th.travel())   # already per axle
            except (ValueError, KeyError, ArithmeticError, np.linalg.LinAlgError) as exc:
                self._cache["travel_error"] = str(exc)
                return None
        return self.cached("travel", run)

    def travel_range(self) -> tuple[float, float]:
        """(lo, hi) wheel travel the checks judge over: the car's design travel (``travel``), else the preset's."""
        tr = self.travel()
        if tr is not None:
            lo, hi = tr.design_range()
            return lo, hi
        t = self.th.travel()
        return -float(t.get("rebound_mm", 25.0)), float(t.get("bump_mm", 25.0))

    def table(self):  # noqa: ANN201 - SweepTable or None
        """Bump × rack sweep over the checked range (5 bump stations each side; rack ±max and ±half)."""
        def run():
            from suspkin.outputs.instant import anti_config_from_vehicle
            from suspkin.sweeps import sweep
            m = self.model
            if m is None:
                return None
            lo, hi = self.travel_range()
            step = max((hi - lo) / 10.0, 1e-3)
            steer = None
            if self.has_rack and "rack_travel" in m.drivers:
                r = self.rack_max
                steer = (-r, r, r / 2.0)
            try:
                # the merged vehicle block (file, then project): CG, wheelbase, brake/drive layout and shares
                anti = self.anti_config() or False
                if self.hf is not None and self.hp.corner_id in self.hf.corners:
                    # through the file, so the sweep knows the axle (anti %), wheelbase (Ackermann), damper travel
                    return sweep(self.hf, bump=(lo, hi, step), steer=steer, anti=anti, corner_id=self.hp.corner_id)
                return sweep(m, bump=(lo, hi, step), steer=steer, anti=anti)
            except (ValueError, KeyError) as exc:
                self._cache["table_error"] = str(exc)
                return None
        return self.cached("table", run)

    def anti_config(self):  # noqa: ANN201 - AntiConfig or None
        """The anti-geometry configuration of the merged vehicle block (``anti_config_from_vehicle``); raises
        ValueError for a bad layout value."""
        from suspkin.outputs.instant import anti_config_from_vehicle
        return anti_config_from_vehicle(self.vehicle)

    def design(self):  # noqa: ANN201 - the design Pose
        def run():
            from suspkin.outputs.pose import solve_pose
            m = self.model
            return None if m is None else solve_pose(m, **{d: 0.0 for d in m.drivers})
        return self.cached("design", run)

    def zero_rack(self):  # noqa: ANN201
        t = self.table()
        if t is None:
            return None
        return t.select(rack_mm=0.0) if "rack_mm" in t.columns else t

    def roll(self, phi: float):  # noqa: ANN201 - RollState
        def run():
            from suspkin.outputs.axle import roll_state
            return roll_state(self.model, phi)
        return self.cached(f"roll{phi:+.4f}", run)

    @property
    def half_track(self) -> float:
        p = self.design()
        if p is None or not p.ok:
            return math.nan
        return abs(float(p.wheel().contact_point[1]))


@dataclass
class VehicleContext:
    """Front and rear hardpoint files (and their vehicle blocks merged with the project's overrides)."""

    front: HardpointFile
    rear: HardpointFile
    th: Thresholds
    vehicle: dict[str, Any] = field(default_factory=dict)
    _cache: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        merged: dict[str, Any] = {}
        for hf in (self.rear, self.front):
            merged.update({k: _value(v) for k, v in (hf.vehicle or {}).items()})
        merged.update({k: _value(v) for k, v in self.vehicle.items()})
        self.vehicle = merged

    def cached(self, key: str, fn: Callable[[], Any]) -> Any:
        if key not in self._cache:
            self._cache[key] = fn()
        return self._cache[key]

    def vnum(self, key: str) -> float:
        x = self.vehicle.get(key)
        try:
            return float(x)
        except (TypeError, ValueError):
            return math.nan

    def vm(self):  # noqa: ANN201
        def run():
            from suspkin.vehicle import build_vehicle
            try:
                return build_vehicle(self.front, self.rear)
            except Exception as exc:  # noqa: BLE001 - reported as a finding (build errors are input problems)
                self._cache["vm_error"] = f"{type(exc).__name__}: {exc}"
                return None
        return self.cached("vm", run)


__all__ = ["CornerContext", "VehicleContext"]
