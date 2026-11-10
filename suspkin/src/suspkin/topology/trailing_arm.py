"""Trailing arm and semi-trailing arm (Dixon §11.4, §11.12–11.13; s03: the pure trailing arm's FVIC is at infinity,
the semi-trailing arm's where the pivot axis pierces the wheel's transverse plane).

The wheel carrier is the arm itself, turning about the fixed chassis axis P1 → P2 (the two bush centres). Model
(s06): the wheel centre WC by plane + sphere about the axis ("Revolute"), the spin-axis point SP, the locked contact
point CP and an optional damper end RD rigid on the arm by Form L (fixed axis, moving point WC). n = 9 (+ 3 + 1),
m = 8 (+ 3 + 1), f = 1. Grübler: one body on one revolute, 6 − 5 = 1.

``variant`` only names the geometry: ``trailing`` expects the pivot axis along y (sweep < 2° in plan view),
``semi_trailing`` a swept axis. The tool reports the axis sweep and slope (Dixon's θ and φ of TC-DIX-07) and warns
when the declared variant does not match. A trailing arm has no steering axis: caster, KPI, scrub and trail are NaN.
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.model.hardpoints import CornerHardpoints, Issue, Topology
from suspkin.status import Status
from suspkin.topology.base import (DAMPER_POINTS, WHEEL_POINTS, CornerTopology, GrublerCount, check_axis_offset,
                                   check_lengths, damper_rows, finish_corner, form_l, parse_damper, revolute,
                                   wheel_setup)

POINTS = {"P1": "arm pivot axis point 1: inboard (or front) bush centre (chassis)",
          "P2": "arm pivot axis point 2: outboard (or rear) bush centre (chassis)",
          **WHEEL_POINTS, **DAMPER_POINTS}


def axis_angles(P1: np.ndarray, P2: np.ndarray) -> tuple[float, float]:
    """(sweep, slope) of the pivot axis in degrees: sweep = plan-view angle of the axis from the y axis, + when the
    axis runs rearward going outboard (0 = pure
    trailing arm; Dixon's θ = 90° − sweep), slope = angle above the horizontal (Dixon's φ). Direction-free."""
    e = (P2 - P1) / np.linalg.norm(P2 - P1)
    if e[1] < 0:
        e = -e
    sweep = math.degrees(math.atan2(-e[0], e[1]))
    slope = math.degrees(math.asin(max(-1.0, min(1.0, e[2]))))
    return sweep, slope


class TrailingArm(CornerTopology):
    """Trailing or semi-trailing arm on two chassis bushes; spring/damper on the arm."""

    def __init__(self, name: str = "trailing_arm", variant: str = "trailing") -> None:
        title = "Trailing arm" if variant == "trailing" else "Semi-trailing arm"
        super().__init__(name=name, title=title,
                         description="The wheel carrier is a rigid arm turning about a chassis pivot axis through two "
                                     "bushes: lateral for a trailing arm, swept for a semi-trailing arm. No steering.",
                         steering_options=("none",), references=("Dixon §11.4, §11.12-11.13 (TC-DIX-06, TC-DIX-07)",))
        self.variant = variant

    def point_names(self, top: Topology) -> dict[str, str]:
        return dict(POINTS)

    def required_points(self, top: Topology) -> list[str]:
        return ["P1", "P2", "WC", "SP"] + (["RD", "DC"] if top.damper_on else [])

    def chassis_points(self, top: Topology) -> list[str]:
        return ["P1", "P2"] + (["DC"] if top.damper_on else [])

    def link_pairs(self, top: Topology) -> list[tuple[str, str, str]]:
        pairs = [("P1", "P2", "arm pivot axis"), ("WC", "SP", "spin axis WC-SP")]
        if top.damper_on:
            pairs.append(("RD", "DC", "damper"))
        return pairs

    def parse(self, t: Mapping[str, Any], issues: list[Issue], frame: Any) -> Topology | None:
        st = t.get("steering", "none")
        st = st.get("type") if isinstance(st, Mapping) else st
        if st not in (None, "none"):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"a {self.title.lower()} has no steer link (steering: none); "
                                                           "for a trailing arm with a toe link use multilink"))
            return None
        on = parse_damper(t, issues, ("arm",))
        variant = str(t.get("variant", self.variant))
        if variant not in ("trailing", "semi_trailing"):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.variant must be trailing or semi_trailing"))
            return None
        return Topology(self.name, "none", np.array([0.0, 1.0, 0.0]), None, on, {"variant": variant})

    def geometry_checks(self, P: dict, top: Topology, issues: list[Issue]) -> None:
        if not check_lengths(P, self.link_pairs(top), issues):
            return
        check_axis_offset(P, "WC", "P1", "P2", "trailing arm", issues)
        sweep, slope = axis_angles(P["P1"], P["P2"])
        v = top.options.get("variant", "trailing")
        # a mismatch is a warning-level fact for diagnostics, recorded in the options (validation stays strict on
        # geometry only)
        top.options["axis_sweep_deg"], top.options["axis_slope_deg"] = sweep, slope
        if v == "trailing" and abs(sweep) > 2.0:
            top.options["variant_mismatch"] = f"declared trailing, but the pivot axis is swept {sweep:.1f}° in plan view"
        elif v == "semi_trailing" and abs(sweep) <= 2.0:
            top.options["variant_mismatch"] = f"declared semi_trailing, but the pivot axis is only {sweep:.1f}° swept"

    def grubler(self, top: Topology) -> GrublerCount:
        return GrublerCount(1, {"revolute": 1}, 0, "the arm is the wheel carrier")

    def build(self, hp: CornerHardpoints, drivers: Sequence[str] | None = None):  # noqa: ANN201
        top, P = hp.topology, {k: np.asarray(v, float) for k, v in hp.points.items()}
        spin_sign, R_L = wheel_setup(hp, P)
        params: dict[str, float] = {}
        basis: dict[str, float] = {}
        moving = ["WC", "SP", "CP"]
        scalars: list[str] = []
        fixed = {"P1": P["P1"], "P2": P["P2"]}
        cons = [revolute("WC", P, "P1", "P2", "arm", params)]
        for pt in ("SP", "CP"):
            row, cn = form_l(pt, "P1", "P2", "WC", P, f"{pt} on arm (Form L)")
            cons.append(row)
            basis["arm"] = cn
        s_d0 = 0.0
        if top.damper_on is not None:
            row, cn = form_l("RD", "P1", "P2", "WC", P, "RD on arm (Form L)")
            basis["damper_body"] = cn
            rows, s_d0 = damper_rows(P, fixed, moving, scalars, row)
            cons += rows
        sweep, slope = axis_angles(P["P1"], P["P2"])
        return finish_corner(hp, P, moving, scalars, fixed, cons, params, basis, drivers, [], ("WC", "SP", "CP"),
                             None, s_d0, spin_sign, R_L, {"axis_sweep_deg": sweep, "axis_slope_deg": slope,
                                                          "variant": top.options.get("variant")})

    def template(self) -> dict[str, Any]:
        sw = 0.0 if self.variant == "trailing" else 20.0
        dx = 300 * math.sin(math.radians(sw))
        return {"topology": {"suspension": self.name, "variant": self.variant, "damper": {"attach": "arm"}},
                "points": {"P1": [400 - dx, 350, 280], "P2": [400 + dx, 650, 280], "WC": [0, 700, 280],
                           "SP": [0, 650, 280], "RD": [-50, 600, 250], "DC": [-60, 560, 600]},
                "wheel": {"loaded_radius": 280.0}}
