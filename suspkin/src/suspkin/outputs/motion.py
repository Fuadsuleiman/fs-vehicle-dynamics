"""Motion ratio, rocker and rod outputs (s05 "Exact motion ratio from the velocity solution", "The
rising-rate factor"; s01 "Motion ratio MR").

Convention (s01/s05, fixed): MR = dx_s/dz_W = −dℓ/dz_W, the damper (or spring) **compression** per unit
wheel-centre bump, so MR > 0 when the damper shortens in bump. This is the team's "damper/wheel, + = damper
shortens in bump" and Dixon's R_K direction. MR and MR² are always reported together; wheel rate for a
constant ratio is k·MR² (s05). The rising-rate output is dMR/dz_W (1/mm inside, 1/m for display), from the
acceleration solution: with ℓ the mixed coordinate s_d of the damper row (s06), ℓ′ and ℓ″ are entries of
q′ and q″ directly, and for a sweep parameter s with z_W(s):

    MR = −ℓ′/z′,    dMR/dz_W = −(ℓ″ z′ − ℓ′ z″)/z′³        (chain rule; z′ = 1, z″ = 0 for the WC driver)

Rocker angle θ_R: rotation of the rod end PI about the rocker axis RA1 → RA2 (right-hand rule) from the
design position, atan2 of the perpendicular components; its rate dθ_R/dz_W = ê·(r × r′)/|r|². The pushrod
length |PO − PI| is constant in rigid kinematics and is reported as a check.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike

from suspkin.model.corner import CornerModel

DEG = 180.0 / math.pi


@dataclass(frozen=True)
class MotionOutputs:
    """Damper and rocker outputs at one pose. NaN where the corner has no damper / rocker or no q′/q″."""

    damper_length_mm: float
    damper_length_rate: float           # dℓ/dz_W, mm/mm (+ = lengthens in bump)
    motion_ratio: float                 # MR = −dℓ/dz_W (+ = damper shortens in bump)
    motion_ratio_sq: float              # MR²
    dmr_dz_per_mm: float                # dMR/dz_W, 1/mm (× 1000 for 1/m)
    rocker_angle_deg: float             # θ_R from design, right-hand about RA1 -> RA2
    rocker_rate_deg_per_mm: float       # dθ_R/dz_W
    pushrod_length_mm: float            # |PO − PI|
    rising_rate_factor: float           # Dixon f_R-like, wheel-referenced: (dMR/dz_W)/MR, 1/mm


def _rocker(model: CornerModel, X, X0, V):  # noqa: ANN001, ANN202
    hp = model.hardpoints
    if hp.topology.rod is None:
        return math.nan, math.nan, math.nan
    A, B = hp.points["RA1"], hp.points["RA2"]
    e = (B - A) / np.linalg.norm(B - A)

    def perp(r):  # noqa: ANN001, ANN202
        d = r - A
        return d - (d @ e) * e

    r0, r = perp(X0.pt("PI")), perp(X.pt("PI"))
    ang = math.atan2(float(e @ np.cross(r0, r)), float(r0 @ r))
    rate = math.nan
    if V is not None:
        rd = V.pt("PI")
        rate = float(e @ np.cross(r, rd)) / float(r @ r)
    return ang, rate, float(np.linalg.norm(X.pt("PO") - X.pt("PI")))


def motion_outputs(model: CornerModel, q: ArrayLike, qd: ArrayLike | None = None,
                   qdd: ArrayLike | None = None) -> MotionOutputs:
    """Damper MR, MR², dMR/dz_W, damper length, rocker angle and rate, pushrod length (s05; see module doc).

    ``qd``/``qdd`` are q′ and q″ for the sweep parameter s; the chain rule through z_W(s) makes the outputs
    per unit wheel-centre travel for any driver.
    """
    S = model.system
    X, X0 = S.state(q), S.state(model.q0)
    V = None if qd is None else S.velocity_state(qd)
    A2 = None if qdd is None else S.velocity_state(qdd)
    has_d = "s_d" in S.scalars
    ell = X.sc("s_d") if has_d else math.nan
    ang, rrate, lrod = _rocker(model, X, X0, V)
    l1 = mr = dmr = math.nan
    if V is not None:
        z1 = float(V.pt("WC")[2])
        rrate = rrate / z1 if math.isfinite(rrate) else rrate
        if has_d:
            l1 = V.sc("s_d") / z1
            mr = -l1
            if A2 is not None:
                l2, z2 = A2.sc("s_d"), float(A2.pt("WC")[2])
                dmr = -(l2 * z1 - V.sc("s_d") * z2) / z1 ** 3
    return MotionOutputs(damper_length_mm=ell, damper_length_rate=l1, motion_ratio=mr, motion_ratio_sq=mr * mr,
                         dmr_dz_per_mm=dmr, rocker_angle_deg=ang * DEG,
                         rocker_rate_deg_per_mm=rrate * DEG if math.isfinite(rrate) else math.nan,
                         pushrod_length_mm=lrod, rising_rate_factor=dmr / mr if mr else math.nan)


def wheel_rate(spring_rate: float, motion_ratio: float, dmr_dz: float = 0.0, spring_force: float = 0.0) -> float:
    """Wheel rate K_w = MR² k_s + F_s dMR/dz_W (s05 "Wheel rate", Dixon eq 14.14.2), N/mm with k_s in N/mm,
    F_s in N (compression +) and dMR/dz_W in 1/mm. Test: Dixon Table 14.14.1 gives 32 + 16 = 48 N/mm."""
    return motion_ratio ** 2 * spring_rate + spring_force * dmr_dz
