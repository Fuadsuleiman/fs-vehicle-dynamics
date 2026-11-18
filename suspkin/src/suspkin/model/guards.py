"""Plausibility guards on typed hardpoints: the human errors a hand-typed or picked corner can carry that the
loader cannot reject on its own (a wheel centre typed 45 mm off, so the spin axis tilts 30 deg; a pivot measured on a
face instead of the joint centre; a point given to the wrong wishbone).

Shared by the workbook's importer (``io.workbook.reader``), its Checks sheet (``io.workbook.template``: the same
thresholds, as formulas), the STEP import's step 4 (``server.step_import``) and the hardpoint loader's warnings. All
on the left-wheel template (ISO 8855, mm; a right corner mirrored with y -> -y), with the conventions of
``outputs.wheel``: a the outward spin axis (SP - WC, its sign chosen with a_y >= 0), u the steering axis LBJ -> UBJ,
camber = atan2(-a_z, |a_xy|), toe = atan2(a_x, a_y) (toe-in positive), caster = atan2(-u_x, u_z), KPI =
atan2(-u_y, u_z).

``corner_guards(P, topology)`` returns ``Guard``s: severity 'error' (physically implausible: the import stops) or
'warning' (unusual for an FS car), a code, the words, the points that set the value (the first is the one to look at
first) and the value.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

import numpy as np

#: static alignment: (error above, warning above) of |value| in deg; caster and KPI: the allowed range (error outside)
CAMBER_DEG = (10.0, 4.0)
TOE_DEG = (5.0, 1.5)
CASTER_DEG = (-5.0, 15.0)
KPI_DEG = (-5.0, 20.0)
#: |WC - SP| (mm): error below, warning below, warning above
SPIN_MM = (5.0, 20.0, 150.0)
#: the spin axis's angle from the lateral axis (deg): error above
SPIN_LATERAL_DEG = 15.0
#: a wishbone's front pivot ahead of its rear pivot by at least this (mm)
PIVOT_ORDER_MM = 20.0
#: the rocker axis points (mm): error below, warning below
ROCKER_AXIS_MM = (5.0, 15.0)
#: the ground under each corner (WC height - loaded radius, mm): left and right (warning, error above); front and
#: rear (warning above)
GROUND_LR_MM = (5.0, 20.0)
RAKE_MM = 50.0
#: left and right of a point (mm): above this an error (measured on a face, not the joint centre)
ASYMMETRY_MM = 10.0
MEASURE_CENTRES = ("Measure the joint centre (ball centre, bolt axis at mid-gap, bearing mid-plane), never a face or "
                   "edge: a face is typically 5 to 15 mm off")


@dataclass(frozen=True)
class Guard:
    """One guard result: 'error' or 'warning', a code, the words, the points it is about and the value."""

    severity: str
    code: str
    text: str
    keys: tuple[str, ...]
    value: float | None = None


def _deg(x: float) -> float:
    return math.degrees(x)


def alignment(P: Mapping[str, Sequence[float]]) -> dict[str, float]:
    """Static camber, toe (from WC, SP) and caster, KPI (from LBJ, UBJ) in deg on the left template; a value whose
    points are missing or coincide is left out."""
    Q = {k: np.asarray(v, float) for k, v in P.items()}
    out: dict[str, float] = {}
    if "WC" in Q and "SP" in Q:
        a = Q["SP"] - Q["WC"]
        if np.linalg.norm(a) > 1e-9:
            a = a / np.linalg.norm(a)
            if a[1] < 0:
                a = -a
            out["camber_deg"] = _deg(math.atan2(-a[2], math.hypot(a[0], a[1])))
            out["toe_deg"] = _deg(math.atan2(a[0], a[1]))
            out["spin_lateral_deg"] = _deg(math.atan2(math.hypot(a[0], a[2]), a[1]))
    if "LBJ" in Q and "UBJ" in Q:
        u = Q["UBJ"] - Q["LBJ"]
        if np.linalg.norm(u) > 1e-9:
            u = u / np.linalg.norm(u)
            out["caster_deg"] = _deg(math.atan2(-u[0], u[2]))
            out["kpi_deg"] = _deg(math.atan2(-u[1], u[2]))
    return out


def corner_guards(P: Mapping[str, Sequence[float]], topology: str = "double_wishbone",
                  rocker: bool = True) -> list[Guard]:
    """The guards of one corner (left template, ISO 8855 mm). ``rocker``: the corner has a rocker (RA1, RA2)."""
    Q = {k: np.asarray(v, float) for k, v in P.items()}
    out: list[Guard] = []
    al = alignment(Q)
    E, W = "error", "warning"
    if "camber_deg" in al:
        c, t = al["camber_deg"], al["toe_deg"]
        for name, v, (hi, warn) in (("camber", c, CAMBER_DEG), ("toe", t, TOE_DEG)):
            if abs(v) > hi:
                out.append(Guard(E, name, f"{name} {v:.1f} deg from WC and SP: check WC and SP (more than {hi:g} deg "
                                          "is not a car's static alignment)", ("WC", "SP"), v))
            elif abs(v) > warn:
                out.append(Guard(W, name, f"{name} {v:.1f} deg from WC and SP: unusual for an FS car (more than "
                                          f"{warn:g} deg): check WC and SP", ("WC", "SP"), v))
    steer = ("LBJ", "UBJ") if topology == "double_wishbone" else None
    if steer and "caster_deg" in al:
        for name, v, (lo, hi) in (("caster", al["caster_deg"], CASTER_DEG), ("KPI", al["kpi_deg"], KPI_DEG)):
            if not lo <= v <= hi:
                out.append(Guard(E, name.lower(), f"{name} {v:.1f} deg from LBJ and UBJ (expected {lo:g} to {hi:g} "
                                                  "deg): check LBJ and UBJ", steer, v))
    if "WC" in Q and "SP" in Q:
        d = float(np.linalg.norm(Q["WC"] - Q["SP"]))
        lo_e, lo_w, hi_w = SPIN_MM
        if d < lo_e:
            out.append(Guard(E, "spin_length", f"WC and SP are {d:.1f} mm apart (under {lo_e:g} mm): the spin axis "
                                               "is undefined; check WC and SP", ("WC", "SP"), d))
        elif d < lo_w:
            out.append(Guard(W, "spin_length", f"WC and SP are {d:.1f} mm apart (under {lo_w:g} mm): a small "
                                               "error tilts the wheel; take SP 30 to 100 mm inboard", ("SP", "WC"), d))
        elif d > hi_w:
            out.append(Guard(W, "spin_length", f"WC and SP are {d:.0f} mm apart (over {hi_w:g} mm): SP is usually "
                                               "within the hub; check SP", ("SP", "WC"), d))
        if Q["SP"][1] >= Q["WC"][1]:
            out.append(Guard(E, "sp_inboard", f"SP is not inboard of WC (SP y {Q['SP'][1]:.1f} mm, WC y "
                                              f"{Q['WC'][1]:.1f} mm): check WC and SP", ("WC", "SP")))
        if "spin_lateral_deg" in al and al["spin_lateral_deg"] > SPIN_LATERAL_DEG:
            out.append(Guard(E, "spin_lateral", f"the spin axis is {al['spin_lateral_deg']:.1f} deg from lateral "
                                                f"(over {SPIN_LATERAL_DEG:g} deg): check WC and SP", ("WC", "SP"),
                             al["spin_lateral_deg"]))
        outb = [k for k in ("LBJ", "UBJ", "TRO") if k in Q and Q[k][1] >= Q["WC"][1]]
        if outb and topology in ("double_wishbone", "macpherson"):
            out.append(Guard(E, "wc_outboard", f"WC is not outboard of {', '.join(outb)} (WC y {Q['WC'][1]:.1f} mm): "
                                               f"check WC and {', '.join(outb)}", ("WC",) + tuple(outb)))
    if topology == "double_wishbone":
        for f, r, arm in (("LF", "LR", "lower"), ("UF", "UR", "upper")):
            if f in Q and r in Q and Q[f][0] - Q[r][0] < PIVOT_ORDER_MM:
                out.append(Guard(E, "pivot_order", f"the {arm} wishbone's front pivot {f} is not ahead of its rear "
                                                   f"pivot {r} by {PIVOT_ORDER_MM:g} mm (x {Q[f][0]:.1f} and "
                                                   f"{Q[r][0]:.1f} mm): swapped or on the wrong part? Check {f} and "
                                                   f"{r}", (f, r)))
        if "LBJ" in Q and "UBJ" in Q and Q["UBJ"][2] <= Q["LBJ"][2]:
            out.append(Guard(E, "bj_order", f"the upper ball joint UBJ is not above the lower LBJ (z {Q['UBJ'][2]:.1f} "
                                            f"and {Q['LBJ'][2]:.1f} mm): check UBJ and LBJ", ("UBJ", "LBJ")))
        for bj, piv in (("LBJ", ("LF", "LR")), ("UBJ", ("UF", "UR"))):
            if bj in Q and all(p in Q for p in piv) and Q[bj][1] <= max(Q[p][1] for p in piv):
                out.append(Guard(E, "bj_outboard", f"{bj} is not outboard of its pivots {piv[0]}, {piv[1]}: check "
                                                   f"{bj}, {piv[0]} and {piv[1]}", (bj,) + piv))
        if all(k in Q for k in ("LF", "LR", "UF", "UR")) and \
                (Q["UF"][2] + Q["UR"][2]) / 2 <= (Q["LF"][2] + Q["LR"][2]) / 2:
            out.append(Guard(E, "pivot_height", "the upper wishbone's pivots UF, UR are not above the lower ones LF, "
                                                "LR: check them (given to the wrong wishbone?)", ("UF", "UR", "LF", "LR")))
        if rocker and "RA1" in Q and "RA2" in Q:
            d = float(np.linalg.norm(Q["RA1"] - Q["RA2"]))
            lo_e, lo_w = ROCKER_AXIS_MM
            if d < lo_w:
                out.append(Guard(E if d < lo_e else W, "rocker_axis",
                                 f"RA1 and RA2 are {d:.1f} mm apart (under {lo_e if d < lo_e else lo_w:g} mm): use "
                                 "the two bearing mid-planes, as far apart as the rocker allows", ("RA2", "RA1"), d))
    return out


def axle_guards(left: Mapping[str, Sequence[float]], right: Mapping[str, Sequence[float]]) -> list[Guard]:
    """Left and right of one axle (both on the left template): a point more than ``ASYMMETRY_MM`` apart."""
    out = []
    for k in left:
        if k in right:
            d = float(np.linalg.norm(np.asarray(left[k], float) - np.asarray(right[k], float)))
            if d > ASYMMETRY_MM:
                out.append(Guard("error", "asymmetry", f"{k}: left and right differ by {d:.0f} mm: one of them was "
                                                       "probably measured on a face, not the joint centre", (k,), d))
    return out


def ground_guards(ground: Mapping[str, float]) -> list[Guard]:
    """The ground under each corner (WC height minus the loaded radius, mm; corner id -> value): left and right of
    an axle, and the rake between the left corners of the two axles."""
    out = []
    for L, R in (("FL", "FR"), ("RL", "RR")):
        if L in ground and R in ground:
            d = abs(ground[L] - ground[R])
            lo, hi = GROUND_LR_MM
            if d > lo:
                out.append(Guard("error" if d > hi else "warning", "ground_lr",
                                 f"the ground under {L} and {R} differs by {d:.1f} mm (WC height minus the loaded "
                                 f"radius): check the wheel centres' heights and the loaded radius", ("WC",), d))
    if "FL" in ground and "RL" in ground:
        d = abs(ground["FL"] - ground["RL"])
        if d > RAKE_MM:
            out.append(Guard("warning", "rake", f"the ground under the front and the rear differs by {d:.0f} mm (over "
                                                f"{RAKE_MM:g} mm): check the wheel centres' heights and the loaded "
                                                "radii", ("WC",), d))
    return out


def left_template(P: Mapping[str, Any], right: bool) -> dict[str, np.ndarray]:
    """A corner's points (vehicle frame, its own side) on the left template."""
    M = np.array([1.0, -1.0, 1.0]) if right else np.ones(3)
    return {k: np.asarray(v, float) * M for k, v in P.items()}


__all__ = ["Guard", "alignment", "corner_guards", "axle_guards", "ground_guards", "left_template", "MEASURE_CENTRES"]
