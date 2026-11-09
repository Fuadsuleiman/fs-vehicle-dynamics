"""Twists, wrenches, screws and Cartesian stiffness/compliance (s09 "Compliance and elastokinematics"; Knapczyk &
Maniowski 2006, eqs 6–19, 21, 35).

Ordering (s09, Knapczyk eq 6): a twist t = [qᵀ eᵀ]ᵀ is the translation q of the reference point then the rotation
vector e; a wrench w = [fᵀ mᵀ]ᵀ at the same point; power tᵀw. Units are the caller's (SI for Knapczyk's data, mm/N/rad
for the corner models), consistently.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.geometry.primitives import skew

Arr = NDArray[np.float64]


@dataclass(frozen=True)
class Screw:
    """Screw of a twist (Knapczyk eqs 7–8): unit axis ê, the foot r of the perpendicular from the reference point on
    the axis (absolute, i.e. r_ref + e × q/|e|²), pitch p = e·q/|e|² (length/rad), intensity h = |e| (rad)."""

    e_hat: Arr
    r: Arr
    pitch: float
    h: float

    @property
    def h_deg(self) -> float:
        return math.degrees(self.h)


def screw_from_twist(t: ArrayLike, r_ref: ArrayLike) -> Screw:
    """Knapczyk eq 8: h = |e|, ê = e/h, p = eᵀq/eᵀe, r = r_ref + e × q/eᵀe. A pure translation (e = 0) has its axis at
    infinity: r = NaN, pitch = inf, ê = q/|q|."""
    t = np.asarray(t, float)
    q, e = t[:3], t[3:]
    ee = float(e @ e)
    if ee == 0.0:
        nq = float(np.linalg.norm(q))
        return Screw(q / nq if nq else np.full(3, np.nan), np.full(3, np.nan), math.inf, 0.0)
    return Screw(e / math.sqrt(ee), np.asarray(r_ref, float) + np.cross(e, q) / ee, float(e @ q) / ee, math.sqrt(ee))


def twist_from_screw(s: Screw, r_ref: ArrayLike) -> Arr:
    """Inverse of ``screw_from_twist``: t = h [(r − r_ref) × ê + p ê; ê] (Knapczyk eq 7, about r_ref)."""
    r = s.r - np.asarray(r_ref, float)
    return s.h * np.r_[np.cross(r, s.e_hat) + s.pitch * s.e_hat, s.e_hat]


def rod_row(a: ArrayLike, b: ArrayLike, ref: ArrayLike) -> Arr:
    """Jacobian row of a rod from chassis point a to body point b about the reference point (Knapczyk eq 9):
    [l̂ᵀ, ((b − ref) × l̂)ᵀ], l̂ = (b − a)/|b − a|; the linearised distance constraint l̂ᵀ(q + e × (b − ref)) = 0."""
    a, b, ref = (np.asarray(x, float) for x in (a, b, ref))
    lh = (b - a) / np.linalg.norm(b - a)
    return np.r_[lh, np.cross(b - ref, lh)]


def null_twist(J: ArrayLike, sign_index: int = 4) -> Arr:
    """Twist of freedom of a 5 × 6 (rank-5) Jacobian (Knapczyk eq 10): the SVD null vector normalised to |e| = 1 with
    component ``sign_index`` positive (Knapczyk: e_y > 0)."""
    _, _, Vt = np.linalg.svd(np.asarray(J, float))
    n = Vt[-1]
    n = n / np.linalg.norm(n[3:])
    return n * (1.0 if n[sign_index] >= 0 else -1.0)


def jacobian_condition(J: ArrayLike, length: float) -> float:
    """Jacobian condition number with the moment columns divided by a characteristic length (Knapczyk p.1038)."""
    Js = np.array(J, float)
    Js[:, 3:] /= length
    s = np.linalg.svd(Js, compute_uv=False)
    return float(s[0] / s[-1])


def cartesian_stiffness(J: ArrayLike, k: ArrayLike) -> Arr:
    """K = Jᵀ diag(k) J (Knapczyk eqs 13, 19): rows of J are unit line coordinates of axial springs k."""
    J = np.asarray(J, float)
    return J.T @ np.diag(np.asarray(k, float)) @ J


def constrained_compliance(S: ArrayLike, K: ArrayLike) -> Arr:
    """Compliance of a body whose rigid constraints leave the twists S (6 × f, columns): C = S (SᵀKS)⁻¹ Sᵀ (s09; rank
    one for f = 1: Knapczyk eq 17, C = s sᵀ/(sᵀKs))."""
    S = np.asarray(S, float)
    if S.ndim == 1:
        S = S[:, None]
    return S @ np.linalg.solve(S.T @ np.asarray(K, float) @ S, S.T)


def point_shift(b: ArrayLike, r_ref: ArrayLike) -> Arr:
    """Γ with [q_b; e] = Γ [q; e]: q_b = q − (b − r_ref)~ e (s09 bushing section)."""
    G = np.eye(6)
    G[:3, 3:] = -skew(np.asarray(b, float) - np.asarray(r_ref, float))
    return G


def bushing_stiffness(R: ArrayLike, k_trans: ArrayLike, k_rot: ArrayLike, b: ArrayLike, r_ref: ArrayLike) -> Arr:
    """6 × 6 stiffness at r_ref of a bush at b with axes R (columns = bush axes in global components), translational
    rates k_trans and torsional rates k_rot in the bush frame: Γᵀ blockdiag(R diag(k) Rᵀ, R diag(k_θ) Rᵀ) Γ (s09; the
    translational block is Knapczyk eq 21)."""
    R = np.asarray(R, float)
    Kb = np.zeros((6, 6))
    Kb[:3, :3] = R @ np.diag(np.asarray(k_trans, float)) @ R.T
    Kb[3:, 3:] = R @ np.diag(np.asarray(k_rot, float)) @ R.T
    G = point_shift(b, r_ref)
    return G.T @ Kb @ G


def subframe_stiffness(points: ArrayLike, k_diag: ArrayLike) -> Arr:
    """Knapczyk eq 35: K^a = [[Σ K_i, −Σ K_i ã_i], [Σ ã_i K_i, −Σ ã_i K_i ã_i]] for translational bushings K_i at
    points a_i about the origin (the A6 caption cites eq 33; the PDF prints eq 35)."""
    K = np.zeros((6, 6))
    for a, kd in zip(np.asarray(points, float), np.asarray(k_diag, float)):
        Ki, at = np.diag(kd), skew(a)
        K += np.block([[Ki, -Ki @ at], [at @ Ki, -at @ Ki @ at]])
    return K


__all__ = ["Screw", "bushing_stiffness", "cartesian_stiffness", "constrained_compliance", "jacobian_condition",
           "null_twist", "point_shift", "rod_row", "screw_from_twist", "subframe_stiffness", "twist_from_screw"]
