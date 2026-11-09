"""Velocity and acceleration solves with the factorised Jacobian (s07 "The velocity equation",
"The acceleration equation"; s06 Algorithm C predictor).

Φ_q q′ = ν = −Φ_p p′ and Φ_q q″ = γ. The Jacobian is re-evaluated at the converged q (Haug §4.2) and
LU-factorised once for every right-hand side (s06 "Linear algebra"). The prime means d/ds along a
parameter path; with p′ = 1 on one driver target and 0 elsewhere, q′ is the exact derivative of every
coordinate with respect to that driver (e.g. d/dz_W in mm/mm).
"""
from __future__ import annotations

import warnings
from dataclasses import dataclass
from typing import Mapping

import numpy as np
import scipy.linalg as sla
from numpy.typing import ArrayLike, NDArray

from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status

Arr = NDArray[np.float64]


@dataclass
class Factorised:
    """LU factors of Φ_q at a converged q (square system). ``status`` is SINGULAR_JACOBIAN on a zero pivot."""

    lu: tuple[Arr, Arr] | None
    status: Status

    def solve(self, rhs: ArrayLike) -> Arr:
        """Solve Φ_q x = rhs; returns NaNs when the factorisation failed (never raises)."""
        rhs = np.asarray(rhs, dtype=float)
        if self.lu is None:
            return np.full(rhs.shape, np.nan)
        return sla.lu_solve(self.lu, rhs, check_finite=False)


def factorise(system: ConstraintSystem, q: ArrayLike, p: Mapping[str, float]) -> Factorised:
    """LU-factorise the square Φ_q(q; p) (s06 "Linear algebra": LU with partial pivoting)."""
    J = system.jacobian(q, p)
    if J.shape[0] != J.shape[1] or not np.all(np.isfinite(J)):
        return Factorised(None, Status.SINGULAR_JACOBIAN)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        lu, piv = sla.lu_factor(J, check_finite=False)
    if np.any(np.diag(lu) == 0.0):
        return Factorised(None, Status.SINGULAR_JACOBIAN)
    return Factorised((lu, piv), Status.OK)


def velocity(system: ConstraintSystem, q: ArrayLike, p: Mapping[str, float], dp: Mapping[str, float],
             fac: Factorised | None = None) -> Arr:
    """q′ = dq/ds for parameter rates dp (s07: Φ_q q′ = −Φ_p p′). mm per unit of s."""
    fac = fac or factorise(system, q, p)
    return fac.solve(system.nu(q, p, dp))


def acceleration(system: ConstraintSystem, q: ArrayLike, qd: ArrayLike, p: Mapping[str, float],
                 dp: Mapping[str, float] | None = None, ddp: Mapping[str, float] | None = None,
                 fac: Factorised | None = None) -> Arr:
    """q″ = d²q/ds² (s07: Φ_q q″ = γ, γ from the constraint library plus parameter terms)."""
    fac = fac or factorise(system, q, p)
    return fac.solve(system.gamma(q, qd, p, dp, ddp))


def driver_derivatives(system: ConstraintSystem, q: ArrayLike, p: Mapping[str, float],
                       fac: Factorised | None = None) -> dict[str, Arr]:
    """dq/d(target) for each driver target parameter: the exact derivative of every coordinate with
    respect to each driver (e.g. ``{"drv_wheel_centre_z": dq/dz_W, "drv_rack_travel": dq/ds_rack}``)."""
    fac = fac or factorise(system, q, p)
    return {name: velocity(system, q, p, {name: 1.0}, fac) for name in system.driver_params()}
