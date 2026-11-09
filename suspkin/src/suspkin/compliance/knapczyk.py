"""Knapczyk & Maniowski (2006) five-link elastokinematic models M1, M2, M3 rebuilt from the published data (s09
"Cartesian stiffness, compliance and the model levels"; tests/reference/knapczyk_2006.yaml). SI units.

* Jacobian J₁₅ from Table 1 with the A1 orientation (knuckle origin o_b = o_k − R b₆), rows ``screw.rod_row`` (eq 9);
* twist of freedom = SVD null vector (eq 10), screw by eq 8, JCN with L = 0.30 m;
* M1 (1 DOF): C = s sᵀ/(sᵀ K s) (eq 17). sᵀK₆₇s = sᵀK₁₇s because J₁₅ s = 0, so the published K₁₇ gives K₆₇'s
  generalised stiffness (the spring seat D₁¹ that would rebuild l̂₆ is not published);
* M2 (6 DOF): K₁₇ = J₁₅ᵀ diag(k_l1..k_l5) J₁₅ + K₆₇ (eq 19) with k_l1 = 7.00 kN/mm (A3 prints 0.70, a source error)
  and K₆₇ ≈ (k_l7 + k*_l6) e_z e_zᵀ at B₆ (tyre and equivalent spring, vertical); t = K₁₇⁻¹ w;
* M3 (approximate): both knuckles and the subframe as rigid bodies; rods 1–5 as axial springs between knuckle and
  subframe (rod 1's U-joint and its bush at A1 are replaced by its M2 axial spring: k^A1 is not published), the
  spring/tyre term K₁₇ − J₁₅ᵀ diag(k) J₁₅ to ground on each knuckle, the published subframe stiffness A6 about the
  car origin; symmetric braking w on both knuckles (mirror y). 18 linear equations.

Braking wrench (eq 37): w = [f_x, 0, 0, 0, −f_x r_kd, 0] at B₆, f_x = −1 kN, r_kd = 0.28 m.
"""
from __future__ import annotations

from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.compliance.screw import cartesian_stiffness, constrained_compliance, null_twist, rod_row

Arr = NDArray[np.float64]
MIR = np.diag([1.0, -1.0, 1.0])
MIR6 = np.block([[MIR, np.zeros((3, 3))], [np.zeros((3, 3)), -MIR]])     # twist / wrench mirror (axial rotation)


def geometry(d: Mapping[str, Any]) -> dict[str, Any]:
    """Knuckle and subframe points (m, car frame) at the datum pose from Table 1 and A1."""
    R = np.asarray(d["A1"]["R_kc"], float)
    ow = np.asarray(d["A1"]["o_kc_mm"], float) / 1e3
    b = d["table1_mm"]["b"]
    a = d["table1_mm"]["a"]
    bb = [np.asarray(b[f"b{i}"], float) / 1e3 for i in range(1, 7)]
    aa = [np.asarray(a[f"a{i}"], float) / 1e3 for i in range(1, 8)]
    ob = ow - R @ bb[5]
    return {"R": R, "B6": ow, "B": [ob + R @ bb[i] for i in range(5)], "A": aa[:5], "A6": aa[5], "A7": aa[6]}


def jacobian(d: Mapping[str, Any]) -> Arr:
    """J₁₅ rebuilt from Table 1 + A1 (eq 9)."""
    g = geometry(d)
    return np.array([rod_row(g["A"][i], g["B"][i], g["B6"]) for i in range(5)])


def rod_rates(d: Mapping[str, Any]) -> Arr:
    k = d["A3_kN_per_mm"]
    return 1e6 * np.array([k["k_l1"], k["k_l2"], k["k_l3"], k["k_l4"], k["k_l5"]])


def braking_wrench(d: Mapping[str, Any]) -> Arr:
    fx, r = float(d["braking"]["fx_N"]), float(d["braking"]["r_kd_m"])
    return np.array([fx, 0.0, 0.0, 0.0, -fx * r, 0.0])


def m1(d: Mapping[str, Any]) -> tuple[Arr, Arr]:
    """(C, twist under the braking wrench) of M1 from the published J₁₅ and K₁₇."""
    J = np.asarray(d["A2"]["J15"], float)
    K17 = 1e7 * np.asarray(d["A5_K17_e7"], float)
    s = null_twist(J)
    C = constrained_compliance(s, K17)
    return C, C @ braking_wrench(d)


def m2_stiffness(d: Mapping[str, Any]) -> Arr:
    """K₁₇ rebuilt: rods with k_l1 = 7.00 plus (k_l7 + k*_l6) vertically at B₆."""
    J = np.asarray(d["A2"]["J15"], float)
    k = d["A3_kN_per_mm"]
    ez = np.array([0, 0, 1, 0, 0, 0.0])
    return cartesian_stiffness(J, rod_rates(d)) + 1e6 * (k["k_l7"] + k["k_l6_star"]) * np.outer(ez, ez)


def m2(d: Mapping[str, Any]) -> Arr:
    """M2 twist t = K₁₇⁻¹ w with the published K₁₇ (eq 18)."""
    return np.linalg.solve(1e7 * np.asarray(d["A5_K17_e7"], float), braking_wrench(d))


def m3(d: Mapping[str, Any]) -> tuple[Arr, Arr]:
    """Approximate M3 (module docstring): (left knuckle twist about B₆, subframe twist about the origin)."""
    g = geometry(d)
    J = np.asarray(d["A2"]["J15"], float)
    K17 = 1e7 * np.asarray(d["A5_K17_e7"], float)
    k = rod_rates(d)
    K67 = K17 - cartesian_stiffness(J, k)
    Ka = 1e6 * np.asarray(d["A6_Ka_e6"], float)
    K = np.zeros((18, 18))
    for side in (0, 1):
        sl, sa = slice(6 * side, 6 * side + 6), slice(12, 18)
        for i in range(5):
            Bi, Ai, wc = g["B"][i], g["A"][i], g["B6"]
            if side == 1:
                Bi, Ai, wc = MIR @ Bi, MIR @ Ai, MIR @ wc
            lh = (Bi - Ai) / np.linalg.norm(Bi - Ai)
            v = np.zeros(18)
            v[sl] = np.r_[lh, np.cross(Bi - wc, lh)]
            v[sa] = -np.r_[lh, np.cross(Ai, lh)]
            K += k[i] * np.outer(v, v)
        K[sl, sl] += K67 if side == 0 else MIR6 @ K67 @ MIR6
    K[12:, 12:] += Ka
    w = braking_wrench(d)
    x = np.linalg.solve(K, np.r_[w, MIR6 @ w, np.zeros(6)])
    return x[:6], x[12:]


__all__ = ["braking_wrench", "geometry", "jacobian", "m1", "m2", "m2_stiffness", "m3", "rod_rates"]
