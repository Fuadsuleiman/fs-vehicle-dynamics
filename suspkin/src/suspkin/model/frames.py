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
    # a CAD frame with +Z forward, +Y up, +X to the car's left -> x = Z, y = X, z = Y (any other CAD convention:
    # frame CAD_AXES with cad_axes {forward, up}, or suspkin.io.convert)
    "Z_FORWARD_Y_UP": np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
}
#: legacy name of the Z_FORWARD_Y_UP frame, kept so existing files load (the ULM019 example adapter writes it)
FRAMES["CREO_ULM019"] = FRAMES["Z_FORWARD_Y_UP"]

#: Length scale to mm (s01: 1000 for m, 25.4 for in, 304.8 for ft).
UNITS: dict[str, float] = {"mm": 1.0, "m": 1000.0, "in": 25.4, "ft": 304.8}

MIRROR_Y: Arr = np.diag([1.0, -1.0, 1.0])

_AXIS_CODES = {"+X": (0, 1.0), "-X": (0, -1.0), "+Y": (1, 1.0), "-Y": (1, -1.0), "+Z": (2, 1.0), "-Z": (2, -1.0)}


def rotation_from_axes(forward: str, up: str) -> Arr:
    """Rotation R (source -> ISO 8855) from the CAD axis codes pointing forward and up, e.g. ('+Z', '+Y').

    Rows of R are our x (forward), y (left) and z (up) written in source components; left = up × forward,
    which keeps R a proper rotation (det +1) for any right-handed CAD frame (s01 "Transforms into our
    frame"). This is the same construction as the team's ``ulm019_build_vehicle.m`` (Rot = [eF; eL; eU]).
    Raises ``ValueError`` for an unknown code or parallel axes (a user-facing input error).
    """
    codes = []
    for name, c in (("forward", forward), ("up", up)):
        key = str(c).strip().upper()
        if key not in _AXIS_CODES:
            raise ValueError(f"CAD {name} axis '{c}' must be one of {sorted(_AXIS_CODES)}")
        codes.append(_AXIS_CODES[key])
    if codes[0][0] == codes[1][0]:
        raise ValueError(f"CAD forward axis '{forward}' and up axis '{up}' are parallel")
    eF, eU = np.zeros(3), np.zeros(3)
    eF[codes[0][0]], eU[codes[1][0]] = codes[0][1], codes[1][1]
    eL = np.cross(eU, eF)
    return np.vstack([eF, eL, eU])


def frame_rotation(frame: str | ArrayLike) -> Arr:
    """R for a named frame of ``FRAMES`` or an explicit 3x3 rotation (returned as an array)."""
    if isinstance(frame, str):
        return FRAMES[frame]
    R = np.asarray(frame, dtype=float)
    # an explicit matrix must be a proper rotation (review general #3): a left-handed one would mirror the car
    if R.shape != (3, 3) or not np.all(np.isfinite(R)) or np.max(np.abs(R @ R.T - np.eye(3))) > 1e-9:
        raise ValueError("frame matrix must be a 3x3 rotation (orthonormal rows)")
    if np.linalg.det(R) < 0.0:
        raise ValueError("frame matrix is left-handed (det = -1): it would mirror the car left to right; give the "
                         "right-handed rotation and mirror the lateral axis explicitly (suspkin.io.convert "
                         "mirror_lateral / python -m suspkin convert --mirror)")
    return R


def to_reference(points: dict[str, ArrayLike], frame: str | ArrayLike, units: str,
                 origin_offset: ArrayLike = (0.0, 0.0, 0.0)) -> dict[str, Arr]:
    """Map source points to the reference frame in mm: r = s R (r_src − o_src).

    ``origin_offset`` is our origin (ground, mid-track, front-axle line) in source coordinates and units.
    ``frame`` is a name of ``FRAMES`` or an explicit rotation (e.g. from ``rotation_from_axes``).
    """
    R = frame_rotation(frame)
    s = UNITS[units]
    o = np.asarray(origin_offset, dtype=float)
    return {k: s * (R @ (np.asarray(v, dtype=float) - o)) for k, v in points.items()}


def direction_to_reference(v: ArrayLike, frame: str | ArrayLike) -> Arr:
    """Map a direction (no offset, no scale) to the reference frame."""
    return frame_rotation(frame) @ np.asarray(v, dtype=float)


def from_reference(points: dict[str, ArrayLike], frame: str | ArrayLike, units: str,
                   origin_offset: ArrayLike = (0.0, 0.0, 0.0)) -> dict[str, Arr]:
    """Inverse of ``to_reference``: r_src = Rᵀ r / s + o_src (used by importers that write source frames)."""
    R = frame_rotation(frame)
    s = UNITS[units]
    o = np.asarray(origin_offset, dtype=float)
    return {k: R.T @ (np.asarray(v, dtype=float) / s) + o for k, v in points.items()}


def mirror_right_to_left(points: dict[str, Arr]) -> dict[str, Arr]:
    """Apply M = diag(1, −1, 1) to every point (s01: right-wheel data onto the left-wheel template)."""
    return {k: MIRROR_Y @ v for k, v in points.items()}
