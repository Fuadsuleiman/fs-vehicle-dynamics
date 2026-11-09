"""Rigid-body velocity and acceleration of the upright from the solved point derivatives (s02 "Symbols",
s07 "The acceleration equation").

For upright points i with offsets d_i = r_i − r_C from the reference point C:

    first order   w_i = q′_i − q′_C = ω × d_i            (s02 normal equation for ω)
    second order  q″_i − q″_C = α × d_i + ω × (ω × d_i)  (rigid-body acceleration field)

Both are solved by least squares over all upright points with the same positive-definite matrix
A = Σ (|d_i|² I − d_i d_iᵀ), which is exact for a rigid body (s02, this reference's derivation). A prime is
d/ds for the sweep parameter s of the solve (d/dz_W when the driver is the wheel-centre height).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from suspkin.status import Status

Arr = NDArray[np.float64]

#: Upright points used for the twist; WC is the reference point C.
UPRIGHT_KEYS: tuple[str, ...] = ("WC", "LBJ", "UBJ", "TRO", "SP", "CP")


@dataclass(frozen=True)
class Twist:
    """Upright twist per unit s: angular velocity ``omega`` (rad per unit s) and the velocity ``v_ref`` of
    the reference point ``ref`` (mm per unit s). ``alpha`` and ``a_ref`` are the second derivatives when
    q″ was given (else None). ``status`` is OK, or the failure of the pose it came from (all NaN then)."""

    ref: Arr
    omega: Arr
    v_ref: Arr
    alpha: Arr | None = None
    a_ref: Arr | None = None
    status: Status = Status.OK

    def velocity_at(self, r: Arr) -> Arr:
        """Velocity of the upright-fixed point that is at r now: v = v_ref + ω × (r − ref)."""
        return self.v_ref + np.cross(self.omega, r - self.ref)

    def acceleration_at(self, r: Arr) -> Arr:
        """Acceleration of the upright-fixed point at r: a_ref + α × d + ω × (ω × d). Needs q″."""
        if self.alpha is None or self.a_ref is None:
            raise ValueError("twist was built without q'': no acceleration available")
        d = r - self.ref
        return self.a_ref + np.cross(self.alpha, d) + np.cross(self.omega, np.cross(self.omega, d))


def _normal_matrix(X, keys: tuple[str, ...]) -> tuple[Arr, Arr, list[Arr]]:  # noqa: ANN001
    C = X.pt(keys[0])
    A = np.zeros((3, 3))
    ds = []
    for k in keys[1:]:
        d = X.pt(k) - C
        A += (d @ d) * np.eye(3) - np.outer(d, d)
        ds.append(d)
    return C, A, ds


def upright_twist(X, V, A2=None, keys: tuple[str, ...] | None = None) -> Twist:  # noqa: ANN001
    """Twist of the upright from position accessor X, velocity accessor V (q′) and optionally the
    acceleration accessor A2 (q″), by the s02 least-squares normal equations (exact for a rigid body).
    ``keys`` default: the wheel-carrier points of the model's topology (``X.upright_keys``), else the
    double-wishbone ``UPRIGHT_KEYS``."""
    if keys is None:
        keys = getattr(X, "upright_keys", ()) or UPRIGHT_KEYS
    C, A, ds = _normal_matrix(X, keys)
    vC = V.pt(keys[0])
    b = np.zeros(3)
    for k, d in zip(keys[1:], ds):
        b += np.cross(d, V.pt(k) - vC)
    w = np.linalg.solve(A, b)
    if A2 is None:
        return Twist(C.copy(), w, vC.copy())
    aC = A2.pt(keys[0])
    b2 = np.zeros(3)
    for k, d in zip(keys[1:], ds):
        rel = A2.pt(k) - aC - np.cross(w, np.cross(w, d))
        b2 += np.cross(d, rel)
    return Twist(C.copy(), w, vC.copy(), np.linalg.solve(A, b2), aC.copy())
