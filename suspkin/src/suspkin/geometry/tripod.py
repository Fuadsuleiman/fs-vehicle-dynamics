"""Closed-form sphere-intersection routines used by the independent oracle (s06 "Closed-form geometric
solvers as an independent oracle"; Dixon §15.24–15.25, p.316–319).

Both routines return *both* roots and never choose between them (s06 Points3S rule 6). A negative
discriminant is reported as ``Status.NO_SOLUTION`` (rule 5), never as an exception.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.status import Status


@dataclass(frozen=True)
class TripodResult:
    """Roots of a sphere-intersection problem (mm). ``roots`` is empty unless ``status`` is OK."""

    status: Status
    roots: list[NDArray[np.float64]] = field(default_factory=list)
    discriminant: float = float("nan")


def _solve_quadratic_inverted(a: float, b: float, c: float) -> tuple[Status, list[float], float]:
    """Roots of a t² + b t + c = 0 with the cancellation-free inverted form (Dixon §17.9; s06 rule 4)."""
    disc = b * b - 4.0 * a * c
    if not np.isfinite(disc):
        return Status.DIVIDE_BY_ZERO, [], disc
    if disc < 0.0:
        return Status.NO_SOLUTION, [], disc
    qq = -0.5 * (b + np.copysign(np.sqrt(disc), b))
    if qq == 0.0:  # b = 0 and disc = 0: double root at t = 0
        return Status.OK, [0.0, 0.0], disc
    if a == 0.0:
        return Status.DIVIDE_BY_ZERO, [], disc
    return Status.OK, [qq / a, c / qq], disc


def points3s(p1: ArrayLike, p2: ArrayLike, p3: ArrayLike, r1: float, r2: float, r3: float) -> TripodResult:
    """Dixon's tripod: the points at distances r1, r2, r3 (mm) from p1, p2, p3.

    Method (s06 rules 1–4): local coordinates at p1; subtract sphere 1 from spheres 2 and 3 only; the
    line of the two radical planes is x0 + t n with n = u2 × u3; intersect it with sphere 1 by the
    inverted quadratic formula. Base points must not be collinear (n ≠ 0), else ``COLLINEAR_POINTS``.
    """
    p1, p2, p3 = (np.asarray(p, dtype=float) for p in (p1, p2, p3))
    u2, u3 = p2 - p1, p3 - p1
    n = np.cross(u2, u3)
    nn = float(n @ n)
    scale = float(max(u2 @ u2, u3 @ u3, 1e-300))
    if nn <= 1e-24 * scale * scale:
        return TripodResult(Status.COLLINEAR_POINTS)
    c1 = r1 * r1
    c4 = 0.5 * (c1 - (r2 * r2 - u2 @ u2))
    c5 = 0.5 * (c1 - (r3 * r3 - u3 @ u3))
    gram = np.array([[u2 @ u2, u2 @ u3], [u3 @ u2, u3 @ u3]])
    ab = np.linalg.solve(gram, np.array([c4, c5]))
    x0 = ab[0] * u2 + ab[1] * u3
    st, ts, disc = _solve_quadratic_inverted(nn, 2.0 * float(x0 @ n), float(x0 @ x0) - c1)
    if st is not Status.OK:
        return TripodResult(st, [], disc)
    return TripodResult(Status.OK, [p1 + x0 + t * n for t in ts], disc)


def points2shp(p1: ArrayLike, p2: ArrayLike, r1: float, r2: float, z_plane: float) -> TripodResult:
    """Dixon's Points2SHP: points at distances r1, r2 from p1, p2 lying on the plane z = z_plane (mm).

    The two spheres cut the plane in two circles; their radical line is intersected with circle 1.
    Divisions use the larger coefficient (s12 rule 5, Dixon §16.6).
    """
    p1, p2 = np.asarray(p1, dtype=float), np.asarray(p2, dtype=float)
    w = z_plane - p1[2]
    c1 = r1 * r1 - w * w
    du, dv, dw = p2 - p1
    # circle 2 in local (u, v): (u - du)^2 + (v - dv)^2 = r2^2 - (w - dw)^2
    c2 = r2 * r2 - (w - dw) ** 2
    if c1 < 0.0 or c2 < 0.0:
        return TripodResult(Status.NO_SOLUTION)
    k = 0.5 * (c1 - c2 + du * du + dv * dv)  # radical line: du u + dv v = k
    if du == 0.0 and dv == 0.0:
        return TripodResult(Status.COLLINEAR_POINTS)
    swap = abs(du) > abs(dv)
    big, small = (du, dv) if swap else (dv, du)
    # big * x + small * y = k  ->  x = (k - small y)/big ; x^2 + y^2 = c1
    A_, B_ = -small / big, k / big
    st, ys, disc = _solve_quadratic_inverted(1.0 + A_ * A_, 2.0 * A_ * B_, B_ * B_ - c1)
    if st is not Status.OK:
        return TripodResult(st, [], disc)
    roots = []
    for y in ys:
        x = A_ * y + B_
        u, v = (x, y) if swap else (y, x)
        roots.append(p1 + np.array([u, v, w]))
    return TripodResult(Status.OK, roots, disc)
