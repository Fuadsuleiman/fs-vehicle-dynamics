"""An assumed steering link for a corner whose steering is not designed yet: zero bump steer by construction.

A car in design often has no steering rack (or rear toe link) in the CAD yet. The STEP import can still save a car
that moves, if the user says so ("Skip: not designed yet"): the missing tie rod (or toe link) is assumed, labelled
as assumed everywhere, at low confidence, and built so that it causes no bump steer at design:

* the outer point TRO, when it is missing too, goes on a steering arm of ``ARM_MM`` on the upright at the wheel
  centre's height, perpendicular to the kingpin (LBJ to UBJ), behind it (a rear-steer arm) unless the push or
  pullrod's outer end is there, then in front;
* the inner point TRI is found by three-position synthesis: with the toe held, the upright is moved by the wishbones
  to -``DELTA_MM``, 0 and +``DELTA_MM`` of wheel travel; the three positions of TRO lie on one circle, and every
  point of that circle's axis is at the same distance from all three. TRI on that axis keeps the tie rod's length
  through the three poses, so the toe does not change: zero bump steer at design (to second order in the travel).
  Of the axis, the point at TRO's fore-aft position is taken (a rack straight across the car).

This is the analytic form of the classic graphical rule that the tie rod must point at the instant centre of the
upright's motion and have the length that matches the arms (Milliken and Milliken, Race Car Vehicle Dynamics, 1995,
chapter 17 "Suspension Geometry", bump steer; Reimpell, Stoll and Betzler, The Automotive Chassis, 2001, chapter 3
on the steering's kinematics): the circle's axis passes through the instant axis, and the three positions fix the
length. Bump steer is zero by construction: it is not a measured property of the car.
"""
from __future__ import annotations

import math
from typing import Any, Mapping

import numpy as np

#: the assumed steering arm (mm): from the kingpin to the outer tie-rod point; FS uprights use 60 to 80 mm
ARM_MM = 70.0
#: the wheel travel of the outer two of the three positions (mm)
DELTA_MM = 10.0
#: the label every assumed point carries
LABEL = "assumed: steering not designed"
NOTE = ("assumed: steering not designed. Placed for zero bump steer at design by construction (three-position "
        "synthesis on the wishbones' motion): the bump steer, Ackermann and steering ratio of this car are not measured")


def _unit(v: np.ndarray) -> np.ndarray:
    return v / float(np.linalg.norm(v))


def _rot(p: np.ndarray, a: np.ndarray, e: np.ndarray, ang: float) -> np.ndarray:
    v = p - a
    c, s = math.cos(ang), math.sin(ang)
    return a + v * c + np.cross(e, v) * s + e * float(e @ v) * (1.0 - c)


def _align(u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """The smallest rotation (3 x 3) taking the unit u to the unit v."""
    c = float(u @ v)
    w = np.cross(u, v)
    s = float(np.linalg.norm(w))
    if s < 1e-14:
        return np.eye(3)
    k = w / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def _toe(a: np.ndarray) -> float:
    """The toe angle of an outward spin axis on the left template (toe-in positive, deg)."""
    return math.degrees(math.atan2(a[0], a[1]))


def steering_arm(P: Mapping[str, np.ndarray], arm_mm: float = ARM_MM) -> np.ndarray:
    """The outer tie-rod point TRO on an assumed steering arm (left template, ISO 8855, mm)."""
    lbj, ubj, wc = P["LBJ"], P["UBJ"], P["WC"]
    k = _unit(ubj - lbj)
    s = (float(wc[2] - lbj[2]) / k[2]) if abs(k[2]) > 1e-9 else 0.0
    base = lbj + s * k
    sign = -1.0
    po = P.get("PO")
    if po is not None and float(po[0] - base[0]) < -10.0:
        sign = 1.0                          # the rod's outer end is behind the kingpin: the arm goes in front
    e = np.array([sign, 0.0, 0.0])
    e = _unit(e - float(e @ k) * k)
    return base + arm_mm * e


def zero_bump_steer(P: Mapping[str, Any], arm_mm: float = ARM_MM, delta_mm: float = DELTA_MM) -> dict[str, Any]:
    """The assumed steering of a double wishbone corner (left template, ISO 8855, mm): {TRO, TRI, tro_given, lengths,
    check_mm (the tie-rod length spread over the three poses, ~0)}. ``P`` needs LF, LR, UF, UR, LBJ, UBJ, WC, SP; a
    TRO in ``P`` is kept (only TRI is placed). Raises ``ValueError`` when the wishbones do not move the upright."""
    from scipy.optimize import brentq

    Q = {k: np.asarray(v, float).reshape(3) for k, v in P.items() if v is not None}
    for k in ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "WC", "SP"):
        if k not in Q:
            raise ValueError(f"{k} is needed to place the assumed steering")
    given = "TRO" in Q
    tro0 = Q["TRO"] if given else steering_arm(Q, arm_mm)
    lbj0, ubj0, wc0, sp0 = Q["LBJ"], Q["UBJ"], Q["WC"], Q["SP"]
    e_l = _unit(Q["LR"] - Q["LF"])
    e_u = _unit(Q["UR"] - Q["UF"])
    cu = Q["UF"] + e_u * float((ubj0 - Q["UF"]) @ e_u)
    r_u = float(np.linalg.norm(ubj0 - cu))
    d_lu = float(np.linalg.norm(ubj0 - lbj0))
    a0 = _unit(wc0 - sp0)
    a0 = a0 if a0[1] >= 0 else -a0
    toe0 = _toe(a0)
    k0 = _unit(ubj0 - lbj0)

    def pose(th: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The upright (rotation, LBJ, UBJ) with the lower wishbone turned by ``th`` and the toe held."""
        lbj = _rot(lbj0, Q["LF"], e_l, th)
        # UBJ on the upper circle at the upright's length from LBJ, nearest its design position
        u = _unit(ubj0 - cu)
        v = np.cross(e_u, u)

        def f(ph: float) -> float:
            return float(np.linalg.norm(cu + r_u * (math.cos(ph) * u + math.sin(ph) * v) - lbj)) - d_lu
        ph = brentq(f, -0.6, 0.6) if f(-0.6) * f(0.6) < 0 else 0.0
        ubj = cu + r_u * (math.cos(ph) * u + math.sin(ph) * v)
        R1 = _align(k0, _unit(ubj - lbj))
        k = _unit(ubj - lbj)

        def toe_err(psi: float) -> float:
            Rk = _rot(np.eye(3)[0], np.zeros(3), k, psi), _rot(np.eye(3)[1], np.zeros(3), k, psi), \
                _rot(np.eye(3)[2], np.zeros(3), k, psi)
            M = np.column_stack(Rk) @ R1
            a = M @ a0
            return _toe(a) - toe0
        psi = brentq(toe_err, -0.5, 0.5) if toe_err(-0.5) * toe_err(0.5) < 0 else 0.0
        Mk = np.column_stack([_rot(np.eye(3)[i], np.zeros(3), k, psi) for i in range(3)])
        return Mk @ R1, lbj, ubj

    def place(p: np.ndarray, th: float) -> np.ndarray:
        M, lbj, _ = pose(th)
        return lbj + M @ (p - lbj0)

    def travel(th: float) -> float:
        return float(place(wc0, th)[2] - wc0[2])
    # the lower wishbone angles for -delta and +delta of wheel travel
    r_l = float(np.linalg.norm(lbj0 - (Q["LF"] + e_l * float((lbj0 - Q["LF"]) @ e_l))))
    if r_l < 1.0:
        raise ValueError("the lower wishbone's ball joint is on its pivot axis")
    span = 3.0 * delta_mm / r_l
    ths = []
    for d in (-delta_mm, delta_mm):
        g = (lambda th, d=d: travel(th) - d)
        lo, hi = (-span, 0.0) if g(-span) * g(0.0) < 0 else (0.0, span)
        if g(lo) * g(hi) >= 0:
            raise ValueError("the wishbones do not move the wheel centre by the travel needed")
        ths.append(brentq(g, lo, hi, xtol=1e-12))
    T = [place(tro0, ths[0]), tro0, place(tro0, ths[1])]
    a, b = T[0] - T[1], T[2] - T[1]
    n = np.cross(a, b)
    if float(np.linalg.norm(n)) < 1e-9:
        raise ValueError("the outer tie-rod point moves on a straight line: any inner point on that line works")
    n = _unit(n)
    # circumcentre of the three positions
    aa, bb = float(a @ a), float(b @ b)
    c = T[1] + (np.cross(n, a) * bb - np.cross(n, b) * aa) / (2.0 * float(np.cross(a, b) @ n))
    t = (float(tro0[0] - c[0]) / n[0]) if abs(n[0]) > 0.2 else 0.0
    tri = c + t * n
    L = [float(np.linalg.norm(x - tri)) for x in T]
    return {"TRO": tro0, "TRI": tri, "tro_given": given, "length_mm": L[1], "check_mm": max(L) - min(L),
            "arm_mm": None if given else arm_mm}
