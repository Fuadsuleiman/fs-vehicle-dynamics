"""Right-wheel sign wrapper (s01 "A right-wheel point is mapped onto the left-wheel template by M").

A right corner is solved on the left-wheel template (points mirrored with M = diag(1, −1, 1)). Every angle
that carries a physical meaning keeps its sign on the right wheel (camber, toe-in, caster, KPI, scrub,
trail, spindle offset, half-track change outboard-positive, recession, MR), while yaw-sense quantities
change sign (steer δ_R = −δ(mirrored left), its rate) and vehicle-frame vectors are mirrored back. The
angular velocity is an axial vector, so it maps as ω_R = det(M) M ω = (−ω_x, ω_y, −ω_z).
"""
from __future__ import annotations

import dataclasses

import numpy as np

from suspkin.outputs.wheel import WheelOutputs

M = np.diag([1.0, -1.0, 1.0])

#: rates that change sign under the mirror (lateral-vehicle-frame quantities). wheel_outputs has no steer
#: rate (toe_per_mm keeps its sign); steer_deg itself is negated below.
_ODD_RATES = ("contact_point_velocity_y",)


def for_side(w: WheelOutputs, side: str) -> WheelOutputs:
    """Return ``w`` (computed on the left template) as vehicle-frame values for ``side`` 'left' or 'right'.

    'left' returns ``w`` unchanged. 'right' mirrors points and vectors (y → −y), keeps every
    physically-signed output, and sets steer_deg = −steer of the template (s01: δ_R = −δ(mirrored left)).
    The spin axis stays outward (it points to −y on the right wheel). Raises ValueError for another side.
    """
    if side == "left":
        return w
    if side != "right":
        raise ValueError("side must be 'left' or 'right'")

    def mv(v):  # noqa: ANN001, ANN202
        return None if v is None else M @ np.asarray(v, dtype=float)

    rates = dict(w.rates)
    for k in _ODD_RATES:
        if k in rates:
            rates[k] = -rates[k]
    omega = None if w.omega is None else -(M @ w.omega)
    return dataclasses.replace(
        w, wheel_centre=mv(w.wheel_centre), spin_axis=mv(w.spin_axis), contact_point=mv(w.contact_point),
        contact_point_locked=mv(w.contact_point_locked), steer_deg=-w.steer_deg,
        steer_axis_ground_point=mv(w.steer_axis_ground_point), rates=rates, omega=omega)
