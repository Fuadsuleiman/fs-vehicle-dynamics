"""A simple tyre thermal model: one lumped surface/carcass temperature per tyre, heated by the slip power and cooled
by convection that grows with speed, and a grip scaling against temperature. Generic and ASSUMED (no measured
data): switch it on in the setup (``tyre.thermal.enabled``) to see the trend of a cold or overheated tyre, not to
predict a real tyre's temperature.

Per tyre i:

    C dT/dt = η P_i − h(V) (T − T_amb),   P_i = |F_x κ V_cx| + |F_y tan α V_cx|,   h(V) = h0 + h1 |V_cx|

P is the friction power of the tyre forces on the sliding speeds at the relaxed slips (κ V_cx, V_cx tan α), η the
share that heats the tyre (the rest goes to the road), C the lumped heat capacity, T_amb the air and track
temperature. Over a step with P and V held, the update is exact:

    T(t + h) = T_ss + (T(t) − T_ss) e^(−h(V) h / C),   T_ss = T_amb + η P / h(V)

so for a constant slip power the temperature approaches T_ss analytically (``tests/unit/test_tyre_thermal.py``).
The grip scaling s(T) is a piecewise-linear curve (temperature °C, factor) that multiplies the MF friction scaling
LMUX and LMUY of that tyre (so the peak force changes and the slip stiffness does not).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]

#: generic defaults (assumed, not measured; dynamics_defaults.yaml tyre.thermal holds the same values)
DEFAULTS: dict[str, Any] = {
    "enabled": False,
    "heat_capacity_J_per_K": 3000.0,
    "heating_share": 0.6,
    "cooling_W_per_K": 4.0,
    "cooling_W_per_K_per_mps": 1.2,
    "ambient_C": 25.0,
    "initial_C": 25.0,
    "grip_curve": [[0.0, 0.80], [30.0, 0.90], [60.0, 0.97], [80.0, 1.0], [100.0, 0.97], [130.0, 0.88],
                   [160.0, 0.75]],
}


@dataclass
class TyreThermal:
    """The per-tyre temperature state and its parameters (see the module docstring)."""

    heat_capacity_J_per_K: float = 3000.0
    heating_share: float = 0.6
    cooling_W_per_K: float = 4.0
    cooling_W_per_K_per_mps: float = 1.2
    ambient_C: float = 25.0
    initial_C: float = 25.0
    grip_curve: Sequence[Sequence[float]] = field(default_factory=lambda: [list(r) for r in DEFAULTS["grip_curve"]])
    n: int = 4

    def __post_init__(self) -> None:
        if not (self.heat_capacity_J_per_K > 0 and math.isfinite(self.heat_capacity_J_per_K)):
            raise ValueError("tyre.thermal.heat_capacity_J_per_K must be > 0")
        if not 0.0 <= self.heating_share <= 1.0:
            raise ValueError("tyre.thermal.heating_share must be between 0 and 1")
        if self.cooling_W_per_K <= 0 or self.cooling_W_per_K_per_mps < 0:
            raise ValueError("tyre.thermal cooling coefficients must be > 0 (and >= 0 per m/s)")
        cv = np.asarray(self.grip_curve, float)
        if cv.ndim != 2 or cv.shape[1] != 2 or len(cv) < 2 or np.any(np.diff(cv[:, 0]) <= 0) or np.any(cv[:, 1] <= 0):
            raise ValueError("tyre.thermal.grip_curve must be [[temperature °C, factor > 0], ...] with rising "
                             "temperatures")
        self._Tc, self._sc = cv[:, 0].copy(), cv[:, 1].copy()
        self.T = np.full(self.n, float(self.initial_C))
        self.scale = self.grip(self.T)
        self.power = np.zeros(self.n)

    @classmethod
    def from_setup(cls, d: Mapping[str, Any] | None) -> "TyreThermal | None":
        """The model from the setup's ``tyre.thermal`` block, or None when it is off."""
        d = {**DEFAULTS, **(d or {})}
        if not d.get("enabled"):
            return None
        return cls(float(d["heat_capacity_J_per_K"]), float(d["heating_share"]), float(d["cooling_W_per_K"]),
                   float(d["cooling_W_per_K_per_mps"]), float(d["ambient_C"]), float(d["initial_C"]),
                   [list(map(float, r)) for r in d["grip_curve"]])

    def fresh(self) -> "TyreThermal":
        """The same parameters at the initial temperature (one per run)."""
        return TyreThermal(self.heat_capacity_J_per_K, self.heating_share, self.cooling_W_per_K,
                           self.cooling_W_per_K_per_mps, self.ambient_C, self.initial_C,
                           [list(r) for r in self.grip_curve], self.n)

    def grip(self, T: Arr) -> Arr:
        """Grip scaling s(T) (flat beyond the curve's ends)."""
        return np.interp(np.asarray(T, float), self._Tc, self._sc)

    def h(self, V: Arr) -> Arr:
        return self.cooling_W_per_K + self.cooling_W_per_K_per_mps * np.abs(np.asarray(V, float))

    def steady_temperature(self, P: Arr, V: Arr) -> Arr:
        """T_ss = T_amb + η P / h(V) (°C)."""
        return self.ambient_C + self.heating_share * np.asarray(P, float) / self.h(V)

    @staticmethod
    def slip_power(Fx: Arr, Fy: Arr, kappa: Arr, alpha: Arr, Vcx: Arr) -> Arr:
        """Friction power of the tyre forces on the sliding speeds (W): |Fx κ Vcx| + |Fy tan α Vcx|."""
        v = np.abs(np.asarray(Vcx, float))
        return np.abs(np.asarray(Fx, float) * np.asarray(kappa, float)) * v + \
            np.abs(np.asarray(Fy, float) * np.tan(np.asarray(alpha, float))) * v

    def advance(self, P: Arr, V: Arr, dt: float) -> None:
        """Exact update over a step with the slip power P (W) and speed V (m/s) held."""
        hv = self.h(V)
        Tss = self.ambient_C + self.heating_share * np.asarray(P, float) / hv
        self.T = Tss + (self.T - Tss) * np.exp(-hv * dt / self.heat_capacity_J_per_K)
        self.power = np.asarray(P, float).copy()
        self.scale = self.grip(self.T)

    def step(self, ev: Mapping[str, Any], dt: float) -> None:
        """Advance with a model evaluation's tyre forces and slips (``dynamics.model.Model.step``)."""
        P = self.slip_power(ev["Fx"], ev["Fy"], ev["kappa"], ev["alpha"], ev["Vcx"])
        self.advance(P, ev["Vcx"], dt)




class ThermalLog:
    """A ``dynamics.simulate`` sampler that logs the tyre temperatures (°C), grip scaling and slip power (W) per
    corner FL, FR, RL, RR."""

    NAMES = ("FL", "FR", "RL", "RR")

    def __init__(self, model: TyreThermal) -> None:
        self.m = model
        self.T: list[Arr] = []
        self.s: list[Arr] = []
        self.P: list[Arr] = []

    def __call__(self, st: Any, ev: Any, inp: Any) -> None:
        self.T.append(self.m.T.copy())
        self.s.append(self.m.scale.copy())
        self.P.append(self.m.power.copy())

    def channels(self) -> dict[str, tuple[str, Arr]]:
        out: dict[str, tuple[str, Arr]] = {}
        for key, unit, rows in (("tyre_temp", "°C", self.T), ("tyre_grip_scale", "-", self.s),
                                ("tyre_slip_power", "W", self.P)):
            a = np.asarray(rows, float).reshape(-1, 4)
            for i, n in enumerate(self.NAMES):
                out[f"{key}_{n}"] = (unit, a[:, i])
        return out


__all__ = ["DEFAULTS", "ThermalLog", "TyreThermal"]
