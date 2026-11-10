"""Multilink independent corner: any set of ball-ended links and A-arms that leaves the wheel carrier one degree of
freedom (Knapczyk & Maniowski 2006 five-rod; s06 "Distance" and "Revolute").

Elements (point names):

* link n (n = 1 … 9): chassis end ``L<n>I``, carrier end ``L<n>O``: one distance row (s06 "Distance"), no idle spin
  in point coordinates (s06 "The spurious spin of a ball–ball link");
* arm n (n = 1 … 3): chassis pivots ``A<n>F``, ``A<n>R``, carrier ball joint ``A<n>O``: plane + sphere (s06
  "Revolute"), two constraints on the carrier;
* the steer / toe link TRO–TRI, on a rack or fixed (always present: it is what sets toe).

A wheel carrier has 6 freedoms, so Σ(links) + 2 Σ(arms) + 1 (steer link) must be 5 for one wheel-travel freedom
(Grübler). Presets: ``five_link`` = 4 links + steer link (Knapczyk's five-rod); ``four_link`` = 1 A-arm + 2 links +
steer link; ``custom`` = whatever the ``links`` / ``arms`` lists say (a double wishbone is 2 arms + steer link).

The carrier is rigid: the three best-conditioned distinct carrier points form the basis (three distances) and every
other carrier point is a Form B point. Carrier ends of different links may coincide (a virtual ball joint).

Steering axis (s02 L, U): a multilink has no physical kingpin. The tool uses the **virtual kingpin at design**: the
instant screw axis of the carrier when the steer input moves with the spring/damper locked (s02 "instant steer axis": strut locked;
the wheel-centre height is held when there is no spring), from the rack column or a unit change of the toe-link length
when there is no rack, carried by the carrier as two Form B points KL, KU (D47). For a layout with real ball joints it
passes through them (tested on a double wishbone written as a multilink).
"""
from __future__ import annotations

import math
import re
from dataclasses import replace
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.model.hardpoints import CornerHardpoints, Issue, Topology
from suspkin.status import Status
from suspkin.topology.base import (DAMPER_POINTS, STEER_POINTS, WHEEL_POINTS, CornerTopology, GrublerCount,
                                   best_basis, check_axis_offset, check_lengths, damper_rows, distance,
                                   finish_corner, form_b, form_l, parse_steering, revolute, steering_rows, wheel_setup)

LAYOUTS: dict[str, dict[str, list[str]]] = {
    "five_link": {"links": ["L1", "L2", "L3", "L4"], "arms": []},
    "four_link": {"links": ["L1", "L2"], "arms": ["A1"]},
}
_LINK = re.compile(r"^L[1-9]$")
_ARM = re.compile(r"^A[1-3]$")


def _names(top: Topology) -> dict[str, str]:
    out: dict[str, str] = {}
    for ln in top.options.get("links", []):
        out[f"{ln}I"] = f"link {ln} chassis end (ball / bush centre)"
        out[f"{ln}O"] = f"link {ln} wheel-carrier end"
    for a in top.options.get("arms", []):
        out[f"{a}F"] = f"A-arm {a} front chassis pivot"
        out[f"{a}R"] = f"A-arm {a} rear chassis pivot"
        out[f"{a}O"] = f"A-arm {a} ball joint on the wheel carrier"
    out.update(STEER_POINTS)
    out.update(WHEEL_POINTS)
    out.update(DAMPER_POINTS)
    return out


class Multilink(CornerTopology):
    """Generic multilink (4-link, 5-link, custom) with a steer or toe link."""

    def __init__(self) -> None:
        super().__init__(name="multilink", title="Multilink (4-link, 5-link Knapczyk five-rod, custom)",
                         description="Wheel carrier located by ball-ended links and/or A-arms plus a steer or toe link; "
                                     "the element count must leave one freedom (Grübler).",
                         references=("Knapczyk & Maniowski 2006 (TC-KNA-01)", "s06 Distance / Revolute"))

    def point_names(self, top: Topology) -> dict[str, str]:
        return _names(top)

    def required_points(self, top: Topology) -> list[str]:
        req = [k for k in _names(top) if k not in ("CP", "RD", "DC")]
        if top.damper_on is not None:
            req += ["RD", "DC"]
        return req

    def chassis_points(self, top: Topology) -> list[str]:
        out = [f"{ln}I" for ln in top.options.get("links", [])]
        for a in top.options.get("arms", []):
            out += [f"{a}F", f"{a}R"]
        return out + (["TRI"] if top.steering == "fixed_toe_link" else []) + (["DC"] if top.damper_on else [])

    def carrier_points(self, top: Topology) -> list[str]:
        """Points of the wheel carrier, in basis-preference order."""
        out = [f"{ln}O" for ln in top.options.get("links", [])] + [f"{a}O" for a in top.options.get("arms", [])]
        return out + ["TRO", "WC", "SP"]

    def link_pairs(self, top: Topology) -> list[tuple[str, str, str]]:
        pairs = [(f"{ln}I", f"{ln}O", f"link {ln}") for ln in top.options.get("links", [])]
        for a in top.options.get("arms", []):
            pairs += [(f"{a}F", f"{a}R", f"arm {a} pivot axis"), (f"{a}F", f"{a}O", f"arm {a} front leg"),
                      (f"{a}R", f"{a}O", f"arm {a} rear leg")]
        pairs += [("TRO", "TRI", "steer / toe link"), ("WC", "SP", "spin axis WC-SP")]
        if top.damper_on is not None:
            pairs.append(("RD", "DC", "damper"))
        return pairs

    def parse(self, t: Mapping[str, Any], issues: list[Issue], frame: Any) -> Topology | None:
        st, axis = parse_steering(t, issues, frame, ("rack", "fixed_toe_link"))
        layout = str(t.get("layout", "custom"))
        if layout not in (*LAYOUTS, "custom"):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.layout must be one of {[*LAYOUTS, 'custom']}"))
            return None
        base = LAYOUTS.get(layout, {"links": [], "arms": []})
        links = list(t.get("links", base["links"]) or [])
        arms = list(t.get("arms", base["arms"]) or [])
        bad = [x for x in links if not _LINK.match(str(x))] + [x for x in arms if not _ARM.match(str(x))]
        if bad:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"multilink element names {bad}: links are L1 … L9, arms "
                                                           "A1 … A3"))
            return None
        if len(set(links)) != len(links) or len(set(arms)) != len(arms):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "multilink: an element is listed twice"))
            return None
        if layout in LAYOUTS and (sorted(links) != sorted(base["links"]) or sorted(arms) != sorted(base["arms"])):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"layout {layout} is {base}; use layout: custom for "
                                                           f"links {links}, arms {arms}"))
            return None
        n = len(links) + 2 * len(arms) + 1
        if n != 5:
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE,
                                f"multilink: {len(links)} link(s) + 2 × {len(arms)} arm(s) + the steer/toe link remove "
                                f"{n} freedoms of the wheel carrier; one wheel-travel freedom needs exactly 5 (Grübler: "
                                f"6 − 5 = 1). {'Add' if n < 5 else 'Remove'} {abs(5 - n)} constraint(s)"))
            return None
        d = t.get("damper")
        on = d.get("attach") if isinstance(d, Mapping) else d
        if on in (None, "none", False):
            on = None
        elif on not in ("upright", *arms):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"multilink damper.attach must be 'upright' or an arm "
                                                           f"({arms}); a ball-ended link has no defined spin, so a "
                                                           f"damper cannot be mounted on it rigidly, got {on!r}"))
            on = None
        if st == "invalid":
            return None
        return Topology("multilink", st, axis, None, on, {"layout": layout, "links": links, "arms": arms})

    def geometry_checks(self, P: dict, top: Topology, issues: list[Issue]) -> None:
        if not check_lengths(P, self.link_pairs(top), issues):
            return
        for a in top.options.get("arms", []):
            check_axis_offset(P, f"{a}O", f"{a}F", f"{a}R", f"arm {a}", issues)
        try:
            _, cn = best_basis(P, self.carrier_points(top))
        except ValueError as exc:
            issues.append(Issue(Status.COLLINEAR_POINTS, f"multilink wheel carrier: {exc}"))
            return
        if cn > 1e3:
            issues.append(Issue(Status.COLLINEAR_POINTS, f"multilink wheel-carrier points are collinear (best basis cond "
                                                         f"{cn:.3g} > 1e3)"))

    def grubler(self, top: Topology) -> GrublerCount:
        links, arms = top.options.get("links", []), top.options.get("arms", [])
        bodies = 1 + len(links) + len(arms) + 1 + (1 if top.steering == "rack" else 0)
        joints = {"spherical": 2 * len(links) + len(arms) + 2, "revolute": len(arms)}
        if top.steering == "rack":
            joints["prismatic"] = 1
        return GrublerCount(bodies, joints, len(links) + 1, "one idle spin per ball-ended link (incl. the steer link)")

    def _build(self, hp: CornerHardpoints, drivers: Sequence[str] | None, kingpin: tuple[Any, Any] | None):  # noqa: ANN202
        top, P = hp.topology, {k: np.asarray(v, float) for k, v in hp.points.items()}
        spin_sign, R_L = wheel_setup(hp, P)
        links, arms = top.options["links"], top.options["arms"]
        carrier = self.carrier_points(top)
        b3, cn = best_basis(P, carrier)
        params: dict[str, float] = {}
        basis = {"carrier": cn}
        moving = list(dict.fromkeys(carrier + ["CP"]))
        scalars: list[str] = []
        fixed: dict[str, np.ndarray] = {}
        cons = [distance(b3[0], b3[1], P, params, "carrier"), distance(b3[0], b3[2], P, params, "carrier"),
                distance(b3[1], b3[2], P, params, "carrier")]
        others = [k for k in moving if k not in b3]
        if kingpin is not None:
            P["KL"], P["KU"] = kingpin
            others += ["KL", "KU"]
            moving += ["KL", "KU"]
        for pt in others:
            row, c = form_b(pt, b3, P, f"{pt} on wheel carrier (Form B)")
            cons.append(row)
            basis[f"carrier:{pt}"] = c
        for ln in links:
            fixed[f"{ln}I"] = P[f"{ln}I"]
            cons.append(distance(f"{ln}I", f"{ln}O", P, params, f"link {ln}"))
        for a in arms:
            fixed[f"{a}F"], fixed[f"{a}R"] = P[f"{a}F"], P[f"{a}R"]
            cons.append(revolute(f"{a}O", P, f"{a}F", f"{a}R", f"arm_{a}", params))
        cons += steering_rows(top, P, params, moving, scalars, fixed)
        s_d0 = 0.0
        if top.damper_on is not None:
            if top.damper_on == "upright":
                row, c = form_b("RD", b3, P, "RD on wheel carrier (Form B)")
            else:
                a = top.damper_on
                row, c = form_l("RD", f"{a}F", f"{a}R", f"{a}O", P, f"RD on arm {a} (Form L)")
            basis["damper_body"] = c
            rows, s_d0 = damper_rows(P, fixed, moving, scalars, row)
            cons += rows
        sig = [(b3[0], b3[1], b3[2], "WC")]
        if "TRI" in moving:
            sig.append((b3[0], "TRO", b3[1], "TRI"))
        notes = {"basis": b3, "layout": top.options["layout"], "links": links, "arms": arms}
        keys = tuple(["WC"] + [k for k in moving if k not in ("WC", "TRI", "RD")])
        model = finish_corner(hp, P, moving, scalars, fixed, cons, params, basis, drivers, sig, keys,
                              ("KL", "KU") if kingpin is not None else None, s_d0, spin_sign, R_L, notes)
        return model

    def build(self, hp: CornerHardpoints, drivers: Sequence[str] | None = None):  # noqa: ANN201
        pre = self._build(hp, None, None)
        kp, msg = virtual_kingpin(pre)
        m = self._build(hp, drivers, kp)
        m.notes["virtual_kingpin"] = msg
        if kp is None:
            m.notes["virtual_kingpin_missing"] = True
        return m

    def template(self) -> dict[str, Any]:
        return {"topology": {"suspension": "multilink", "layout": "five_link",
                             "steering": {"type": "fixed_toe_link"}, "damper": {"attach": "upright"}},
                "points": {"L1I": [100, 300, 120], "L1O": [60, 640, 140], "L2I": [-250, 350, 130],
                           "L2O": [-40, 630, 130], "L3I": [80, 330, 330], "L3O": [30, 610, 340],
                           "L4I": [-200, 340, 330], "L4O": [-50, 600, 335], "TRO": [-120, 620, 200],
                           "TRI": [-140, 280, 190], "WC": [0, 700, 260], "SP": [0, 650, 259],
                           "RD": [-20, 600, 180], "DC": [-30, 450, 560]},
                "wheel": {"loaded_radius": 260.0}}


def virtual_kingpin(model, half_length: float = 150.0, q: Any = None) -> tuple[tuple[Any, Any] | None, str]:  # noqa: ANN001
    """Two carrier points on the instant screw axis of the steer input at design (D47): the rack column, or a unit
    change of the steer/toe-link length, with the spring locked (or the wheel-centre height held without one). Points at ± ``half_length`` mm about the axis point
    nearest the wheel centre, ordered lower → upper. None when the axis is within 45° of horizontal."""
    from suspkin.model.corner import driver_param
    from suspkin.outputs.instant import screw_axis
    from suspkin.outputs.rigid import upright_twist
    from suspkin.solver.velocity import velocity

    from suspkin.solver.constraints import ScalarDriver
    from suspkin.solver.system import ConstraintSystem
    from suspkin.topology.forces import locked_system

    S, p = model.system, dict(model.p0)
    if q is None:
        q = model.q0
    else:
        q = np.asarray(q, float)
        for d in model.drivers:                      # the driver targets at q (a pose away from design)
            if d != "ground_contact":
                p[driver_param(d)] = model.driver_value(q, d)
    held = "spring locked"
    if "s_d" in S.scalars:                          # s02: the steer axis with the strut locked
        L, p = locked_system(S, ["s_d"], p, q)
        if "rack" in S.scalars:
            p["steer:rack"] = 0.0
            L = ConstraintSystem(L.points, L.scalars, L.fixed, L.constraints + [ScalarDriver("rack", "steer:rack")],
                                 p, list(L.signature), upright_keys=L.upright_keys)
        S = L
    else:
        held = "wheel-centre height held (no spring)"
    if "rack" in S.scalars:
        dp = {"steer:rack" if "steer:rack" in p else driver_param("rack_travel"): 1.0}
        src = "rack column"
    else:
        dp = {"L:TRO-TRI": 1.0}
        src = "toe-link length change"
    src = f"{src}, {held}"
    try:
        qd = velocity(S, q, p, dp)
    except Exception as exc:  # noqa: BLE001 - a singular design pose is reported by the input checks
        return None, f"virtual kingpin not available ({exc})"
    tw = upright_twist(S.state(q), S.velocity_state(qd))
    ax = screw_axis(tw)
    if ax.translation or ax.point is None:
        return None, "virtual kingpin not available: the steer input translates the carrier"
    e = ax.direction if ax.direction[2] >= 0 else -ax.direction
    if e[2] < math.cos(math.radians(45.0)):
        return None, f"virtual kingpin not available: the {src} screw axis is {math.degrees(math.acos(e[2])):.0f}° " \
                     "from vertical"
    C = S.state(q).pt("WC")
    r = ax.point + e * float((C - ax.point) @ e)
    return (r - half_length * e, r + half_length * e), \
        f"design virtual kingpin from the {src} (screw pitch {ax.pitch_mm_per_rad:.3g} mm/rad), fixed in the carrier"


def instant_kingpin(model, q: Any) -> dict[str, float]:  # noqa: ANN001
    """Steering-axis outputs of a multilink from the **instant** virtual kingpin at the pose ``q`` (parity phase, D47
    extension): the screw axis of the steer input (rack column, or a toe-link length change) at q with the spring
    locked, instead of the design axis carried by the carrier. Same s02 formulas as ``outputs.wheel``: caster,
    KPI (deg), scrub radius and trail at the disc contact point (mm). NaN when the axis is unavailable."""
    from suspkin.outputs.wheel import contact_point_disc, spin_axis
    out = {"instant_caster_deg": math.nan, "instant_kpi_deg": math.nan, "instant_scrub_radius_mm": math.nan,
           "instant_trail_mm": math.nan}
    pts, _ = virtual_kingpin(model, q=q)
    if pts is None:
        return out
    Lp, Up = (np.asarray(v, float) for v in pts)
    X = model.system.state(q)
    n, xh, yh = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])
    u = (Up - Lp) / np.linalg.norm(Up - Lp)
    un = float(u @ n)
    P, _, _ = contact_point_disc(X.pt("WC"), spin_axis(model, X), model.loaded_radius)
    G = Lp + u * float(((P - Lp) @ n) / un)
    d = G - P
    out.update({"instant_caster_deg": math.degrees(math.atan2(-float(u @ xh), un)),
                "instant_kpi_deg": math.degrees(math.atan2(-float(u @ yh), un)),
                "instant_scrub_radius_mm": -float(d @ yh), "instant_trail_mm": float(d @ xh)})
    return out


__all__ = ["Multilink", "LAYOUTS", "virtual_kingpin", "instant_kingpin"]
_ = replace
