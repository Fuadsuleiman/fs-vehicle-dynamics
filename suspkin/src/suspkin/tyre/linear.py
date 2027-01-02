"""A linear tyre with the MF tyre's interface, for verification against the analytical bicycle and roll models:
Fy = −C_α α and Fx = C_κ κ with constant stiffnesses (no load sensitivity, no saturation, no camber thrust, no
aligning moment), the vertical stiffness and radius of a real tyre. Never used for performance predictions."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]


@dataclass
class LinearTyre:
    """``C_alpha`` (N/rad) and ``C_kappa`` (N per unit slip) per tyre, or one value for all; R0 (m), Cz (N/m)."""

    C_alpha: float = 20000.0
    C_kappa: float = 40000.0
    R0: float = 0.24
    Cz: float = 105000.0
    Kz: float = 0.0
    Fz0: float = 1000.0
    relax_m: float = 0.15
    VXLOW: float = 1.0
    QSY1: float = 0.0
    side: str = "LEFT"
    LMUX: float = 1.0
    LMUY: float = 1.0
    width: float = 0.2

    def effective_radius(self, Fz: Arr) -> Arr:
        return self.R0 - np.maximum(np.asarray(Fz, float), 0.0) / self.Cz

    def relaxation_lengths(self, Fz: Arr, gamma: Arr = 0.0) -> tuple[Arr, Arr]:
        n = np.ones_like(np.asarray(Fz, float))
        return n * self.relax_m, n * self.relax_m

    def forces4(self, Fz: Arr, kappa: Arr, alpha: Arr, gamma: Arr, Vx: Arr,
                mu_scale: Arr | None = None) -> tuple[Arr, Arr, Arr, Arr, Arr]:
        on = (np.asarray(Fz) > 0).astype(float)
        z = np.zeros(len(Fz))
        return self.C_kappa * np.asarray(kappa) * on, -self.C_alpha * np.asarray(alpha) * on, z, z.copy(), z.copy()

    def fy0(self, Fz: Arr, alpha: Arr, gamma: Arr) -> dict[str, Arr]:
        return {"Fy0": -self.C_alpha * np.asarray(alpha, float) * (np.asarray(Fz) > 0)}

    def fx0(self, Fz: Arr, kappa: Arr, gamma: Arr) -> tuple[Arr, ...]:
        f = self.C_kappa * np.asarray(kappa, float) * (np.asarray(Fz) > 0)
        return f, f, f, f, f

    def summary(self) -> dict[str, object]:
        return {"model": "linear (verification only)", "C_alpha_N_per_rad": self.C_alpha,
                "C_kappa_N": self.C_kappa, "unloaded_radius_m": self.R0, "vertical_stiffness_N_per_m": self.Cz}
