"""Frame and unit transforms into the reference frame (s01 "Transforms into our frame").

r = s R (r_src − o_src): R a proper rotation, o_src our origin written in source coordinates, s the
length scale to mm. Directions transform with R only. The right-to-left mirror M = diag(1, −1, 1) is
applied to points only (s01: "M is not a rotation").
"""
from __future__ import annotations

import numpy as np
from numpy.typing import ArrayLike, NDArray

Arr = NDArray[np.float64]

#: Rotation R from each supported source frame to ISO 8855 (x forward, y left, z up).
FRAMES: dict[str, Arr] = {
    # ISO 8855, Dixon, Knapczyk, Blundell §4.10 (s01 table): identity
    "ISO8855": np.eye(3),
    # Blundell book frame, App. A (X rearward, Y right, Z up): 180° about Z
    "BLUNDELL_BOOK": np.diag([-1.0, -1.0, 1.0]),
    # SAE J670e / Gillespie / Milliken (X forward, Y right, Z down): 180° about X
    "SAE": np.diag([1.0, -1.0, -1.0]),
    # Creo CAD frame of the team car (BUILD.md): +Z forward, +Y up, +X car left -> x = Z, y = X, z = Y
    "CREO_ULM019": np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
}

#: Length scale to mm (s01: 1000 for m, 25.4 for in, 304.8 for ft).
UNITS: dict[str, float] = {"mm": 1.0, "m": 1000.0, "in": 25.4, "ft": 304.8}

MIRROR_Y: Arr = np.diag([1.0, -1.0, 1.0])


def to_reference(points: dict[str, ArrayLike], frame: str, units: str,
                 origin_offset: ArrayLike = (0.0, 0.0, 0.0)) -> dict[str, Arr]:
    """Map source points to the reference frame in mm: r = s R (r_src − o_src).

    ``origin_offset`` is our origin (ground, mid-track, front-axle line) in source coordinates and units.
    """
    R = FRAMES[frame]
    s = UNITS[units]
    o = np.asarray(origin_offset, dtype=float)
    return {k: s * (R @ (np.asarray(v, dtype=float) - o)) for k, v in points.items()}


def direction_to_reference(v: ArrayLike, frame: str) -> Arr:
    """Map a direction (no offset, no scale) to the reference frame."""
    return FRAMES[frame] @ np.asarray(v, dtype=float)


def mirror_right_to_left(points: dict[str, Arr]) -> dict[str, Arr]:
    """Apply M = diag(1, −1, 1) to every point (s01: right-wheel data onto the left-wheel template)."""
    return {k: MIRROR_Y @ v for k, v in points.items()}
