"""Why a corner does not move, in words: the link that locks and the point that is probably wrong.

The kinematic check of the STEP import (``server.step_import._kinematic_check``) says *that* a corner does not solve
at some bump or rack travel; this module says *why*. For a double wishbone corner it follows the linkage the way the
solver does, but one link at a time, so the first link that cannot reach is named:

* the wishbones: the lower wishbone turns about LF-LR; the upper ball joint UBJ stays on its circle about UF-UR at
  the upright's LBJ-UBJ length. When no such UBJ exists, the wishbones lock;
* the tie rod (or toe link): the outer end TRO turns with the upright about the kingpin (LBJ to UBJ) on a circle;
  the rod of fixed length from TRI (fixed, or moved along the rack) must reach that circle. When the circle is out
  of reach (nearer than the rod's length, or farther), the tie rod locks;
* the pushrod or pullrod: PO moves with its body (a wishbone, or the upright); the rocker end PI stays on its circle
  about RA1-RA2; the rod must reach that circle.

The wheel travel of each pose is the wheel centre's height change (the upright placed by LBJ, UBJ and TRO, exactly
as the solver's Form B), so "locks at -10 mm bump" means what the bump sweep means. The damper is a force element
(its length free) and never locks.

``explain`` turns a scan into a sentence: the locking link, its length, where it locks, and which of its two end
points is probably wrong, ranked by where each point came from (typed by hand, filled from a file, mirrored,
suggested or low confidence first; an exact CAD point last), with the other side's length of the same link and the
usual range for a Formula Student car as hints. Plain numpy: no OpenCascade, no solver.
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import numpy as np

#: usual lengths of the links of a Formula Student double wishbone corner (mm): hints in a message, never a check
USUAL_MM: dict[str, tuple[float, float]] = {"tie rod": (150.0, 450.0), "toe link": (150.0, 500.0),
                                             "pushrod": (150.0, 650.0), "pullrod": (150.0, 650.0),
                                             "upright": (120.0, 350.0)}
#: how much each origin of a point makes it the suspect (higher: more likely wrong)
SUSPICION = {"typed": 4, "filled": 3, "mirrored": 3, "suggested": 2, "low": 2, "medium": 1, "fit": 1, "cad": 0}

# ------------------------------------------------------------------------------------------------ geometry


def _unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else v


def _rot(p: np.ndarray, a: np.ndarray, e: np.ndarray, ang: float) -> np.ndarray:
    """p turned by ``ang`` (rad) about the line through a along the unit e (right hand)."""
    v = p - a
    c, s = math.cos(ang), math.sin(ang)
    return a + v * c + np.cross(e, v) * s + e * float(e @ v) * (1.0 - c)


def _foot(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    e = _unit(b - a)
    f = a + e * float((p - a) @ e)
    return f, e, float(np.linalg.norm(p - f))


def _reach(q: np.ndarray, c: np.ndarray, e: np.ndarray, r: float) -> tuple[float, float]:
    """The nearest and farthest distance from q to the circle (centre c, unit axis e, radius r)."""
    w = q - c
    h = float(w @ e)
    rho = float(np.linalg.norm(w - h * e))
    return math.hypot(h, rho - r), math.hypot(h, rho + r)


def _on_circle(q: np.ndarray, L: float, c: np.ndarray, e: np.ndarray, r: float, near: np.ndarray) -> np.ndarray | None:
    """The point of the circle (c, e, r) at distance L from q nearest to ``near``, or None when out of reach."""
    w = q - c
    h = float(w @ e)
    wp = w - h * e
    rho = float(np.linalg.norm(wp))
    a = near - c
    a = a - float(a @ e) * e
    if float(np.linalg.norm(a)) < 1e-12 or r <= 0:
        return None
    a = _unit(a)
    b = np.cross(e, a)
    if rho < 1e-12:
        return c + r * a if abs(math.hypot(h, r) - L) < 1e-9 else None
    k = (r * r + rho * rho + h * h - L * L) / (2.0 * r * rho)
    if abs(k) > 1.0:
        return None
    alpha = math.atan2(float(wp @ b), float(wp @ a))
    d = math.acos(max(-1.0, min(1.0, k)))
    best = None
    for psi in (alpha + d, alpha - d):
        x = c + r * (math.cos(psi) * a + math.sin(psi) * b)
        if best is None or np.linalg.norm(x - near) < np.linalg.norm(best - near):
            best = x
    return best


def _form_b(P: Mapping[str, np.ndarray], key: str) -> np.ndarray:
    """Coefficients of ``key`` on the upright basis LBJ, UBJ - LBJ, TRO - LBJ and their cross product."""
    a, b = P["UBJ"] - P["LBJ"], P["TRO"] - P["LBJ"]
    X = np.column_stack([a, b, np.cross(a, b)])
    return np.linalg.solve(X, P[key] - P["LBJ"])


def _from_b(lbj: np.ndarray, ubj: np.ndarray, tro: np.ndarray, al: np.ndarray) -> np.ndarray:
    a, b = ubj - lbj, tro - lbj
    return lbj + al[0] * a + al[1] * b + al[2] * np.cross(a, b)


# ------------------------------------------------------------------------------------------------ the scan

def _rod_of(top: Any) -> tuple[str | None, str | None]:
    rod = getattr(top, "rod", None)
    if rod is None:
        return None, None
    return str(getattr(rod, "kind", None) or getattr(rod, "type", "pushrod")), str(rod.attach)


def scan(points: Mapping[str, Sequence[float]], top: Any, travel_mm: float = 30.0,
         rack_mm: float = 20.0) -> dict[str, Any] | None:
    """Follow a double wishbone corner (left template, ISO 8855, mm) up and down from design until the wheel centre
    has moved ``travel_mm`` or a link locks, and the rack both ways until ``rack_mm``. Returns {bump: {up, down},
    rack: {left, right} (each {lock: link name or None, at_mm: the travel reached}), lengths: {link: mm},
    margin_mm: {link: how far from locking at design}}, or None for another topology or degenerate points."""
    if getattr(top, "suspension", "double_wishbone") != "double_wishbone":
        return None
    need = ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "TRO", "TRI", "WC")
    try:
        P = {k: np.asarray(v, float).reshape(3) for k, v in points.items()}
    except (TypeError, ValueError):
        return None
    if not all(k in P for k in need):
        return None
    rod_kind, rod_on = _rod_of(top)
    has_rod = rod_kind is not None and all(k in P for k in ("PO", "PI", "RA1", "RA2"))
    tie = "tie rod" if getattr(top, "steering", "rack") == "rack" else "toe link"
    try:
        al_wc = _form_b(P, "WC")
        al_po = _form_b(P, "PO") if has_rod and rod_on == "upright" else None
    except np.linalg.LinAlgError:
        return None
    lf, e_l = P["LF"], _unit(P["LR"] - P["LF"])
    cu, e_u, r_u = _foot(P["UBJ"], P["UF"], P["UR"])
    d_lu = float(np.linalg.norm(P["UBJ"] - P["LBJ"]))
    k0 = _unit(P["UBJ"] - P["LBJ"])
    s_t = float((P["TRO"] - P["LBJ"]) @ k0)
    r_t = float(np.linalg.norm(P["TRO"] - P["LBJ"] - s_t * k0))
    L_t = float(np.linalg.norm(P["TRO"] - P["TRI"]))
    lengths = {tie: L_t, "upright": d_lu}
    if has_rod:
        cp, e_p, r_p = _foot(P["PI"], P["RA1"], P["RA2"])
        L_p = float(np.linalg.norm(P["PO"] - P["PI"]))
        lengths[rod_kind] = L_p
    _, _, r_l = _foot(P["LBJ"], P["LF"], P["LR"])
    if r_l < 1.0 or r_u < 1.0 or r_t < 1e-6:
        return None
    rack = np.asarray(getattr(top, "rack_axis", [0.0, 1.0, 0.0]), float)
    rack = _unit(rack) if float(np.linalg.norm(rack)) > 0 else np.array([0.0, 1.0, 0.0])

    def tie_margin(lbj: np.ndarray, ubj: np.ndarray, tri: np.ndarray) -> float:
        k = _unit(ubj - lbj)
        lo, hi = _reach(tri, lbj + s_t * k, k, r_t)
        return min(L_t - lo, hi - L_t)

    def rod_margin(po: np.ndarray) -> float:
        lo, hi = _reach(po, cp, e_p, r_p)
        return min(L_p - lo, hi - L_p)

    margin = {tie: tie_margin(P["LBJ"], P["UBJ"], P["TRI"])}
    if has_rod:
        margin[rod_kind] = rod_margin(P["PO"])

    def follow(sign: float) -> dict[str, Any]:
        """Turn the lower wishbone step by step (sign: the way the wheel goes up or down)."""
        dth = 0.2 / r_l
        lbj, ubj, tro = P["LBJ"], P["UBJ"], P["TRO"]
        wc0 = float(P["WC"][2])
        travel = 0.0
        th = 0.0
        # which way of the lower wishbone lifts the wheel: try a small step
        probe = _rot(P["LBJ"], lf, e_l, dth)
        direction = 1.0 if float(probe[2] - P["LBJ"][2]) * sign > 0 else -1.0
        for _ in range(20000):
            th += direction * dth
            nl = _rot(P["LBJ"], lf, e_l, th)
            # UBJ: on the upper circle at the upright's length from LBJ, nearest the last one
            nu = _on_circle(nl, d_lu, cu, e_u, r_u, ubj)
            if nu is None:
                return {"lock": "wishbones", "at_mm": round(travel, 1)}
            k = _unit(nu - nl)
            nt = _on_circle(P["TRI"], L_t, nl + s_t * k, k, r_t, tro)
            if nt is None:
                return {"lock": tie, "at_mm": round(travel, 1)}
            if has_rod:
                if rod_on == "lower_wishbone":
                    po = _rot(P["PO"], lf, e_l, th)
                elif rod_on == "upper_wishbone":
                    a0, a1 = P["UBJ"] - cu, nu - cu
                    phi = math.atan2(float(np.cross(a0, a1) @ e_u), float(a0 @ a1))
                    po = _rot(P["PO"], cu, e_u, phi)
                else:
                    po = _from_b(nl, nu, nt, al_po)
                lo, hi = _reach(po, cp, e_p, r_p)
                if not lo <= L_p <= hi:
                    return {"lock": rod_kind, "at_mm": round(travel, 1)}
            lbj, ubj, tro = nl, nu, nt
            travel = float(_from_b(nl, nu, nt, al_wc)[2]) - wc0
            if abs(travel) >= travel_mm:
                return {"lock": None, "at_mm": round(travel, 1)}
            if abs(th) > math.pi / 2:
                break
        return {"lock": None, "at_mm": round(travel, 1)}

    def steer(sign: float) -> dict[str, Any]:
        s = 0.0
        while abs(s) < rack_mm:
            s2 = s + sign * 0.1
            if tie_margin(P["LBJ"], P["UBJ"], P["TRI"] + s2 * rack) < 0:
                return {"lock": tie, "at_mm": round(s, 1)}
            s = s2
        return {"lock": None, "at_mm": round(s, 1)}

    out: dict[str, Any] = {"bump": {"up": follow(1.0), "down": follow(-1.0)}, "lengths": lengths,
                           "margin_mm": margin, "tie": tie, "rod": rod_kind, "rod_on": rod_on}
    if getattr(top, "steering", "rack") == "rack":
        out["rack"] = {"left": steer(1.0), "right": steer(-1.0)}
    return out


# ------------------------------------------------------------------------------------------------ the words

#: the points that decide whether each link the scan can name reaches: its two ends and what they turn about (the
#: tie rod's outer end turns about the kingpin LBJ-UBJ; the rocker end PI about RA1-RA2)
LINK_KEYS = {"tie rod": ("TRO", "TRI", "LBJ", "UBJ"), "toe link": ("TRO", "TRI", "LBJ", "UBJ"),
             "pushrod": ("PO", "PI", "RA1", "RA2"), "pullrod": ("PO", "PI", "RA1", "RA2"),
             "wishbones": ("UBJ", "LBJ", "UF", "UR", "LF", "LR")}
#: the points of the body that carries the rod's outer end PO (they move it)
CARRIER_KEYS = {"lower_wishbone": ("LF", "LR", "LBJ"), "upper_wishbone": ("UF", "UR", "UBJ"),
                "upright": ("LBJ", "UBJ", "TRO")}


def link_keys(link: str, sc: Mapping[str, Any] | None = None) -> tuple[str, ...]:
    """Every point that decides whether ``link`` reaches (its ends first)."""
    keys = LINK_KEYS[link]
    if link in ("pushrod", "pullrod") and sc is not None and sc.get("rod_on") in CARRIER_KEYS:
        keys = keys + tuple(k for k in CARRIER_KEYS[sc["rod_on"]] if k not in keys)
    return keys
LINK_NAME = {"tie rod": "the tie rod (TRO to TRI)", "toe link": "the toe link (TRO to TRI)",
             "pushrod": "the pushrod (PO to PI)", "pullrod": "the pullrod (PO to PI)",
             "wishbones": "the wishbones (they cannot both reach the upright)"}


def rank(keys: Sequence[str], sources: Mapping[str, Mapping[str, Any]]) -> list[str]:
    """``keys`` most suspect first (stable among equals)."""
    return sorted(keys, key=lambda k: -int((sources.get(k) or {}).get("score", 0)))


def _who(keys: Sequence[str], sources: Mapping[str, Mapping[str, Any]]) -> tuple[list[str], str]:
    """The suspects among ``keys`` (the most suspect ones, at most two) and why, in words; none when every one of
    them is exact CAD geometry (a CAD point is never named as probably wrong)."""
    r = rank(keys, sources)
    top = int((sources.get(r[0]) or {}).get("score", 0))
    if top <= 0:
        return [], ""
    sus = [k for k in r if int((sources.get(k) or {}).get("score", 0)) == top][:2]
    why = []
    for k in sus:
        lab = (sources.get(k) or {}).get("label")
        if lab:
            why.append(f"{k} {lab}")
    return sus, ", ".join(why)


def explain(corner: str, sc: Mapping[str, Any] | None, failing: Mapping[str, Any],
            sources: Mapping[str, Mapping[str, Any]], other: Mapping[str, float] | None = None,
            other_corner: str | None = None) -> dict[str, Any]:
    """The problem of a corner that does not solve, in words, with its suspects.

    ``sc``: ``scan``'s result (or None); ``failing``: {bump: [mm that do not solve], rack: [mm], design: bool, message:
    the solver's own words}; ``sources``: {key: {score, label}} (``SUSPICION``; label such as 'typed by hand');
    ``other``: the other side's link lengths ({link: mm}). Returns {text, culprits (keys, most suspect first), key,
    fix, link}."""
    bump = sorted(float(b) for b in failing.get("bump") or [])
    racks = sorted(float(b) for b in failing.get("rack") or [])
    lock = None
    if sc is not None:
        cand = []
        for part, sides in (("bump", sc.get("bump") or {}), ("rack", sc.get("rack") or {})):
            for side, r in sides.items():
                if r.get("lock"):
                    cand.append((abs(float(r["at_mm"])), part, side, r))
        # the lock nearest to design that the solver also saw (bump first: the sweep is in bump)
        want_bump = bool(bump) or failing.get("design")
        cand.sort(key=lambda x: (0 if (x[1] == "bump") == bool(want_bump) else 1, x[0]))
        if cand:
            lock = cand[0]
    if lock is not None:
        _, part, side, r = lock
        link = r["lock"]
        keys = link_keys(link, sc)
        sus, why = _who(keys, sources)
        at = float(r["at_mm"])
        if part == "bump":
            # the solver's own failing pose nearest to design on that side (the sweep's grid), else the scan's
            seen = [b for b in bump if b != 0.0 and (b < 0) == (at < 0)]
            v = (max(seen) if at < 0 else min(seen)) if seen else at
            where = f"{v:+.0f} mm bump"
        else:
            seen = [b for b in racks if b != 0.0 and (b < 0) == (at < 0)]
            v = (max(seen) if at < 0 else min(seen)) if seen else at
            where = f"{v:+.0f} mm of rack travel"
        L = (sc.get("lengths") or {}).get(link)
        head = LINK_NAME[link]
        if L is not None:
            head += f" is {L:.0f} mm long and"
        if sus:
            text = f"{head} locks at {where}: {' or '.join(sus)} is probably wrong"
            if why:
                text += f" ({why})"
        else:
            text = (f"{head} locks at {where}; every point that decides it ({', '.join(keys)}) is from the CAD "
                    "geometry, so no typed or uncertain point is suspected: check the spring path and steering in "
                    "step 2, and the CAD itself")
        hints = []
        if L is not None and other and link in other and abs(other[link] - L) > 2.0:
            hints.append(f"the {other_corner or 'other'} side's is {other[link]:.0f} mm")
        if L is not None and link in USUAL_MM:
            lo, hi = USUAL_MM[link]
            if not lo <= L <= hi:
                hints.append(f"a usual {link} is {lo:.0f} to {hi:.0f} mm")
        if hints:
            text += "; " + "; ".join(hints)
        culprits = [k for k in rank(list(dict.fromkeys(list(sus) + list(keys))), sources)
                     if int((sources.get(k) or {}).get("score", 0)) > 0]
        if not sus:
            return {"corner": corner, "text": text, "culprits": [], "key": None, "link": link,
                    "fix": "Check the spring path and steering in step 2; if they are right, the CAD itself does not "
                           "move."}
        return {"corner": corner, "text": text, "culprits": culprits, "key": sus[0], "link": link,
                "fix": f"Check {' and '.join(sus)}: pick {'it' if len(sus) == 1 else 'them'} on a face, enter "
                       f"{'it' if len(sus) == 1 else 'them'} again, mirror from the other side, or fill from a "
                       "hardpoint file."}
    # no link locks in the scan: the points that are not from the CAD geometry first
    sus = [k for k in rank(list(sources), sources) if int((sources.get(k) or {}).get("score", 0)) > 0][:3]
    if failing.get("design"):
        what = "the corner does not assemble at design" + (f" ({failing['message']})" if failing.get("message")
                                                            else "")
    elif bump:
        what = f"the corner does not solve at bump {', '.join(f'{b:+.0f}' for b in bump)} mm"
    elif racks:
        what = "the corner does not solve over the whole rack travel"
    else:
        what = str(failing.get("message") or "the corner does not move as it should")
    if sus:
        labs = ", ".join(f"{k} {(sources.get(k) or {}).get('label', '')}".strip() for k in sus)
        text = f"{what}: check first the points that are not from the CAD geometry: {labs}"
        fix = f"Check {', '.join(sus)}: pick on a face, enter again, or fill from a hardpoint file."
    else:
        text = f"{what}; every point is from the CAD geometry: check the topology (step 2) and the points of " \
               "this corner"
        fix = "Check the spring path and steering in step 2, then the points of this corner."
    return {"corner": corner, "text": text, "culprits": sus, "key": sus[0] if sus else None, "link": None,
            "fix": fix}
