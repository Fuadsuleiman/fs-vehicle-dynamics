"""Small vector primitives (mm, ISO 8855 frame). Pure functions on numpy arrays."""
from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike, NDArray

Vec = NDArray[np.float64]


def skew(a: ArrayLike) -> Vec:
    """Skew matrix ã with ã b = a × b (s06 notation)."""
    a = np.asarray(a, dtype=float)
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def triple_product(a: ArrayLike, b: ArrayLike, c: ArrayLike) -> float:
    """a · (b × c). Used for the branch signature (s06 input check 8)."""
    return float(np.dot(np.asarray(a, float), np.cross(np.asarray(b, float), np.asarray(c, float))))


def foot_on_axis(p: ArrayLike, a: ArrayLike, b: ArrayLike) -> tuple[Vec, Vec, float]:
    """Foot of the perpendicular from p onto the line through a and b.

    Returns (foot, unit axis e = (b − a)/|b − a|, radius |p − foot|) in mm.
    Used for the plane-plus-sphere revolute about a chassis axis (s06 constraint library, "Revolute").
    The caller must have checked |b − a| > 0 (hardpoint validation).
    """
    p, a, b = (np.asarray(x, dtype=float) for x in (p, a, b))
    e = (b - a) / np.linalg.norm(b - a)
    foot = a + float((p - a) @ e) * e
    return foot, e, float(np.linalg.norm(p - foot))


def column_normalised_cond(X: ArrayLike) -> float:
    """2-norm condition number of X after scaling each column to unit length (s06 Form B placard).

    Returns ``inf`` when a column is zero (degenerate basis).
    """
    X = np.asarray(X, dtype=float)
    norms = np.linalg.norm(X, axis=0)
    if np.any(norms == 0.0) or not np.all(np.isfinite(X)):
        return float("inf")
    from suspkin.solver.rank import singular_values    # SVD with fallbacks (Windows OpenBLAS, degenerate bases)
    s = singular_values(X / norms)
    return float(s[0] / s[-1]) if s[-1] > 0 else float("inf")
