"""Closed-form roll-centre relations used as test oracles (s03 "Combining left and right: the kinematic RC",
"Roll-centre migration", "Gerrard's IRC, RCM and combined roll centre"). Never used to compute an output:
the tool's homogeneous intersection is the reference (s03: "The closed forms are only test oracles").

Dixon (2009) §8.7–8.11, his variables already ISO with B (lateral) positive left; H is the height relative to
the body; ε_i = tan θ_SA,i = ε0_i + ε1_i z_i at each wheel's own bump z_i; contact points at Y = ±T/2.
Coefficients are in the units of the inputs (m and 1/m in Dixon's tables; mm and 1/mm also work).
Gerrard (1999) eqs 6–9 converted to ISO (left patch at +T/2, roll right side down +).
"""
from __future__ import annotations

import math


def dixon_double_bump(T: float, zL: float, zR: float, eL: float, eR: float) -> tuple[float, float]:
    """Dixon eqs 8.8.2–8.8.3: B = ((z_L − z_R) + ½T(ε_L − ε_R))/(ε_R + ε_L),
    H = (z_R ε_L + z_L ε_R + T ε_R ε_L)/(ε_R + ε_L). Returns (B, H)."""
    s = eL + eR
    return ((zL - zR) + 0.5 * T * (eL - eR)) / s, (zR * eL + zL * eR + T * eR * eL) / s


def dixon_roll_coefficients(T: float, e0: float, e1: float) -> dict[str, float]:
    """Symmetric axle in roll (Dixon §8.9, s03): ε_B1,Roll = −½T(1 + ½Tε1)/ε0 (length per rad),
    ε_H1,Roll = 0, ε_H2,Roll = −¼T² (ε1/ε0)(1 + ½Tε1) (length per rad², the corrected example value), the
    static H0 = ½Tε0 and the parabola coefficient c_P = −ε0 ε1/(1 + ½Tε1) of H = H0 + c_P B²."""
    k = 1.0 + 0.5 * T * e1
    return {"H0": 0.5 * T * e0, "eps_B1_Roll": -0.5 * T * k / e0, "eps_H1_Roll": 0.0,
            "eps_H2_Roll": -0.25 * T * T * (e1 / e0) * k, "c_P": -e0 * e1 / k}


def dixon_rolled_rc(T: float, e0: float, e1: float, phi: float) -> tuple[float, float]:
    """KRC of the symmetric constant-track axle at roll φ (rad): z_R = +½Tφ, z_L = −½Tφ (Dixon eq 8.9.1) in
    the double-bump form. Returns (B, H) relative to the body."""
    zR, zL = 0.5 * T * phi, -0.5 * T * phi
    return dixon_double_bump(T, zL, zR, e0 + e1 * zL, e0 + e1 * zR)


def dixon_single_bump_lateral(T: float, e0L: float, e0R: float, e1L: float) -> float:
    """Corrected Dixon eq 8.7.12 (s03 "Corrections to Dixon" 1): (dB/dz_L)_0 =
    (ε0_R+L + T ε0_R ε1_L)/ε0_R+L²."""
    s = e0L + e0R
    return (s + T * e0R * e1L) / (s * s)


def dixon_asymmetric_roll_lateral(T: float, e0L: float, e0R: float, e1L: float, e1R: float) -> float:
    """Corrected Dixon eq 8.11.6 (s03 correction 2), per unit z_R; ε_B1,Roll = ½T × this (eq 8.11.7)."""
    s0, d0, s1, d1 = e0R + e0L, e0R - e0L, e1R + e1L, e1R - e1L
    return -(2 * s0 + 0.5 * T * (s0 * s1 - d0 * d1)) / (s0 * s0)


def gerrard_crc_rcm(T: float, RCH: float, RCM: float, bL: float, bR: float) -> tuple[float, float]:
    """Gerrard eqs 6–7 (RCM method, ISO, s03): Y = RCM (b_L − b_R) T/(4 RCH + 2(RCM − 1)(b_L + b_R)),
    Z = RCH + RCM b_L − (2/T)(RCH + (RCM − 1) b_L) Y (body frame, above the static ground)."""
    Y = RCM * (bL - bR) * T / (4 * RCH + 2 * (RCM - 1) * (bL + bR))
    Z = RCH + RCM * bL - (2.0 / T) * (RCH + (RCM - 1) * bL) * Y
    return Y, Z


def gerrard_crc_pure_roll(T: float, RCH: float, RCM: float, phi: float) -> tuple[float, float]:
    """Gerrard eqs 8–9 in ISO (s03): Y = −RCM φ T²/(4 RCH), Z = RCH − RCM(RCM − 1) φ² T²/(4 RCH)."""
    return -RCM * phi * T * T / (4 * RCH), RCH - RCM * (RCM - 1) * phi * phi * T * T / (4 * RCH)


def gerrard_crc_mbs(irch_l: float, irch_r: float, b_l: float, b_r: float, y_l: float, y_r: float
                    ) -> tuple[float, float]:
    """Gerrard eqs 10–11 (MBS method, ISO; s03): s_i = (b_i − IRCH_i)/Y_i, Y = (IRCH_R − IRCH_L)/(s_L − s_R),
    Z = IRCH_L + s_L Y (body frame; subtract ½(b_L + b_R) for eq 11's mean displaced ground)."""
    sl, sr = (b_l - irch_l) / y_l, (b_r - irch_r) / y_r
    if sl == sr:
        return math.nan, math.nan
    y = (irch_r - irch_l) / (sl - sr)
    return y, irch_l + sl * y
