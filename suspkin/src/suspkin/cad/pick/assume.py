"""An assumed steering link for a corner whose steering is not designed yet: zero bump steer by construction.

A car in design often has no steering rack (or rear toe link) in the CAD yet. The STEP import can still save a car
that moves, if the user says so ("Skip: not designed yet"): the missing tie rod (or toe link) is assumed, labelled
as assumed everywhere, at low confidence, and built so that it causes no bump steer at design:

* the outer point TRO, when it is missing too, goes on a steering arm of ``ARM_MM`` on the upright at the wheel
  centre's height, perpendicular to the kingpin (LBJ to UBJ), behind it (a rear-steer arm) unless the push or
  pullrod's outer end is there, then in front;
* when only TRO is assumed and the inner point TRI is kept (from the CAD, or mirrored from the other side), TRO is
  placed for that TRI: on the steering arm's fore-aft station, at the point of the upright whose distance to TRI is
  the same in the three positions (two equations, solved for TRO's height and lateral place). Placing TRO on the arm
  and keeping a TRI that was not synthesised with it gave that corner a large bump steer (about -130 deg/m on the
  generic car: 0.3.2 fix);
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
#: a tie rod (or toe link) outside this length (mm) is not a sensible assumption: the steering is asked for instead
TIE_ROD_MM = (100.0, 700.0)
#: the label every assumed point carries
LABEL = "assumed: steering not designed"
NOTE = ("assumed: steering not designed. Placed for zero bump steer at design by construction (three-position "
        "synthesis on the wishbones' motion): the bump steer, Ackermann and steering ratio of this car are not measured. "
        "The steering arm is placed without the brake disc and rim: check that it clears them")
#: the same for an axle with fixed toe links (no steering: the rear of most cars)
LABEL_TOE = "assumed: toe link (fixed, no steering) not designed"
NOTE_TOE = ("assumed: toe link (fixed, no steering) not designed. Placed so that the toe does not change over bump at "
            "design, by construction (three-position synthesis on the wishbones' motion): the toe change of this car "
            "over bump is not measured. The toe link's arm on the upright is placed without the brake disc and rim: "
            "check that it clears them")


def label_for(rack: bool) -> tuple[str, str]:
    """(LABEL, NOTE) for an axle with a steering rack, or with fixed toe links."""
    return (LABEL, NOTE) if rack else (LABEL_TOE, NOTE_TOE)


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
    TRO in ``P`` is kept (only TRI is placed); a TRI in ``P`` without a TRO is kept and TRO is placed for it (module
    docstring). Raises ``ValueError`` when the wishbones do not move the upright."""
    from scipy.optimize import brentq

    Q = {k: np.asarray(v, float).reshape(3) for k, v in P.items() if v is not None}
    for k in ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "WC", "SP"):
        if k not in Q:
            raise ValueError(f"{k} is needed to place the assumed steering")
    given = "TRO" in Q
    tri_given = "TRI" in Q and not given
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
        if f(-0.6) * f(0.6) >= 0:
            raise ValueError("the upper ball joint cannot follow the lower wishbone here (the wishbones lock)")
        ph = brentq(f, -0.6, 0.6)
        ubj = cu + r_u * (math.cos(ph) * u + math.sin(ph) * v)
        R1 = _align(k0, _unit(ubj - lbj))
        k = _unit(ubj - lbj)

        def toe_err(psi: float) -> float:
            Rk = _rot(np.eye(3)[0], np.zeros(3), k, psi), _rot(np.eye(3)[1], np.zeros(3), k, psi), \
                _rot(np.eye(3)[2], np.zeros(3), k, psi)
            M = np.column_stack(Rk) @ R1
            a = M @ a0
            return _toe(a) - toe0
        if toe_err(-0.5) * toe_err(0.5) >= 0:
            raise ValueError("the toe cannot be held about the kingpin over the travel (a kingpin nearly along the "
                             "spin axis?)")
        psi = brentq(toe_err, -0.5, 0.5)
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
    if tri_given:
        tro0 = _tro_for_tri(Q["TRI"], tro0, Q, place, ths)
        L = [float(np.linalg.norm(place(tro0, th) - Q["TRI"])) for th in (ths[0], 0.0, ths[1])]
        if not TIE_ROD_MM[0] <= L[1] <= TIE_ROD_MM[1]:
            raise ValueError(f"the tie rod to the kept inner point would be {L[1]:.0f} mm long (outside "
                             f"{TIE_ROD_MM[0]:.0f} to {TIE_ROD_MM[1]:.0f} mm): this geometry needs a steering designed "
                             "by hand")
        return {"TRO": tro0, "TRI": Q["TRI"], "tro_given": False, "tri_given": True, "length_mm": L[1],
                "check_mm": max(L) - min(L), "arm_mm": arm_mm}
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
    if not TIE_ROD_MM[0] <= L[1] <= TIE_ROD_MM[1]:
        raise ValueError(f"the tie rod for zero bump steer would be {L[1]:.0f} mm long (outside {TIE_ROD_MM[0]:.0f} to "
                         f"{TIE_ROD_MM[1]:.0f} mm): this geometry needs a steering designed by hand")
    if float(np.linalg.norm(tri - c)) > 5000.0:
        raise ValueError("the outer tie-rod point moves on a nearly straight line: no inner point gives zero bump steer")
    return {"TRO": tro0, "TRI": tri, "tro_given": given, "length_mm": L[1], "check_mm": max(L) - min(L),
            "arm_mm": None if given else arm_mm}


def _tro_for_tri(tri: np.ndarray, arm: np.ndarray, Q: Mapping[str, np.ndarray], place: Any, ths: list[float]
                 ) -> np.ndarray:
    """The outer point on the upright, at the steering arm's fore-aft station, whose distance to the kept ``tri`` is
    the same at -delta, 0 and +delta of travel (zero bump steer at design with that TRI). Starts at the arm point
    moved to TRI's height; raises ``ValueError`` when no such point lies within reach of the upright."""
    from scipy.optimize import fsolve
    k = _unit(Q["UBJ"] - Q["LBJ"])
    e = _unit(arm - (Q["LBJ"] + k * float((arm - Q["LBJ"]) @ k)))          # the arm's direction from the kingpin
    w = _unit(np.cross(k, e))

    def at(uv: np.ndarray) -> np.ndarray:
        return arm + uv[0] * k + uv[1] * w

    def f(uv: np.ndarray) -> np.ndarray:
        p = at(uv)
        d0 = float(np.linalg.norm(p - tri))
        return np.array([float(np.linalg.norm(place(p, ths[0]) - tri)) - d0,
                         float(np.linalg.norm(place(p, ths[1]) - tri)) - d0])
    best = None
    for dz in (float(tri[2] - arm[2]), 0.0):
        u0 = dz / k[2] if abs(k[2]) > 1e-6 else 0.0
        uv, info, ier, _msg = fsolve(f, np.array([u0, 0.0]), full_output=True, xtol=1e-12)
        if ier == 1 and float(np.abs(f(uv)).max()) < 1e-7 and float(np.linalg.norm(at(uv) - Q["WC"])) < 350.0:
            if best is None or float(np.linalg.norm(uv)) < float(np.linalg.norm(best)):
                best = uv
    if best is None:
        raise ValueError("no point of the upright keeps the tie rod to the kept inner point at one length over the "
                         "travel: skip the inner point too, or design the steering")
    return at(best)


# ------------------------------------------------------------------------------------------------ does it still hold?

#: the points the assumed steering was placed from (the wishbones, the kingpin, the spin axis)
INPUT_KEYS = ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "WC", "SP")
#: a distance that changed by more than this (mm) means the point was moved
SIG_TOL_MM = 0.01
STALE = "the assumed steering no longer gives zero bump steer (points it was placed from were moved): place it again " \
        "or design it"


def signature(points: Mapping[str, Any], assumed: Any) -> dict[str, float]:
    """Distances between the input points, and from each assumed point to the inputs and to the other assumed ones
    (mm): unchanged by a move or turn of the whole corner (any frame, either side), changed by moving any point."""
    P = {k: np.asarray(v, float).reshape(3) for k, v in points.items() if k in INPUT_KEYS or k in assumed}
    keys = [k for k in INPUT_KEYS if k in P] + [k for k in sorted(assumed) if k in P]
    out = {}
    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            out[f"{a}-{b}"] = round(float(np.linalg.norm(P[a] - P[b])), 6)
    return out


def assumed_status(points: Mapping[str, Any], rec: Any) -> dict[str, Any] | None:
    """Whether a corner's assumed steering (its ``provenance.assumed``) still holds for its current points:
    {state: 'assumed' (as placed: zero bump steer by construction), 'stale' (a point it was placed from, or one of
    the assumed pair, moved: measure it), keys (still the assumed ones), changed (the assumed ones moved), note}, or
    None when there is no assumed steering or every assumed point was moved (designed: measured as any car)."""
    if not isinstance(rec, Mapping) or not rec.get("steering"):
        return None
    keys = [str(k) for k in rec["steering"]]
    sig = rec.get("signature")
    note = str(rec.get("note") or NOTE)
    if not isinstance(sig, Mapping):
        return {"state": "assumed", "keys": keys, "changed": [], "note": note}
    now = signature(points, keys)

    def moved(pair: str) -> bool:
        return pair in sig and (pair not in now or abs(float(now[pair]) - float(sig[pair])) > SIG_TOL_MM)
    inputs = [p for p in sig if all(x in INPUT_KEYS for x in p.split("-"))]
    if any(moved(p) for p in inputs):
        # a point the steering was placed from moved: whatever else moved, it no longer holds
        return {"state": "stale", "keys": keys, "changed": [], "note": STALE}
    changed = [k for k in keys if any(moved(p) for p in sig if k in p.split("-") and
                                        all(x in INPUT_KEYS or x == k for x in p.split("-")))]
    left = [k for k in keys if k not in changed]
    if not left:
        return None                 # every assumed point was placed by the user: a designed steering
    if changed:
        return {"state": "stale", "keys": left, "changed": changed, "note": STALE}
    return {"state": "assumed", "keys": keys, "changed": [], "note": note}


def corner_assumptions(hp: Any, axle: str = "") -> list[str]:
    """What a corner of a hardpoint file says was assumed or skipped by the STEP import, in words (empty: nothing):
    an assumed steering as it stands for the current points, a damper left out."""
    prov = hp.provenance if isinstance(getattr(hp, "provenance", None), dict) else {}
    out = []
    st = assumed_status(hp.points, prov.get("assumed"))
    who = f"{axle} " if axle else ""
    rack = getattr(getattr(hp, "topology", None), "steering", "rack") == "rack"
    if st is not None and rack:
        out.append(f"{who}steering assumed (not designed yet; {', '.join(st['keys'])}): bump steer zero by construction, "
                   "not measured" if st["state"] == "assumed" else f"{who}assumed steering moved: {st['note']}")
    elif st is not None:             # fixed toe links: no steering on this axle
        out.append(f"{who}toe links (fixed, no steering) assumed (not designed yet; {', '.join(st['keys'])}): no toe "
                   "change over bump by construction, not measured" if st["state"] == "assumed" else
                   f"{who}assumed toe links (fixed, no steering) moved: {st['note']}")
    sk = prov.get("skipped")
    if isinstance(sk, Mapping) and sk.get("damper"):
        out.append(f"{who}damper not designed yet: left out of the model")
    return out


def file_assumptions(*paths: Any) -> list[str]:
    """``corner_assumptions`` of the first left corner of each hardpoint file (unreadable files: nothing)."""
    from suspkin.model.hardpoints import load_hardpoints
    out = []
    for p in paths:
        try:
            hf = load_hardpoints(p)
        except Exception:  # noqa: BLE001 - only a label: the run reports the file's own problems
            continue
        hp = next((c for c in hf.corners.values() if not c.mirrored), None)
        if hp is not None:
            out += corner_assumptions(hp, str(hf.axle or ""))
    return out
