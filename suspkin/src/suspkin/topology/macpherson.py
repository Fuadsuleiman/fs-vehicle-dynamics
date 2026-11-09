"""MacPherson strut corner (s02 "Symbols": steering axis = lower ball joint → strut top mount; s03 "2-D hand
constructions": strut).

Natural-coordinate model (s06 constraint library):

* lower control arm about LF–LR: plane + sphere for LBJ (s06 "Revolute");
* wheel carrier (knuckle + strut tube) with basis LBJ, TRO, SL (three distances) and the points SU, WC, SP, CP by
  Form B. SL is a point of the strut axis on the knuckle (the strut-to-knuckle clamp or the lower spring seat); SU is
  the knuckle-fixed point that coincides with the top mount ST at design, so SL → SU is the strut sliding axis;
* the strut rod turns on the top-mount spherical joint ST (chassis) and slides in the tube: the **cylindrical** joint
  of s06 (García de Jalón eq 2.51), written as parallel-2 ``(ST − SL) × (SU − SL) = 0`` with two of the three rows kept
  by s06's rule (drop the row of the largest axis component). The rod's spin about its own axis is idle (point
  coordinates do not carry it), so a prismatic strut (rod keyed to the tube) has the same kinematics;
* tie rod TRO–TRI on a rack, or a fixed toe link (rear "Chapman" strut);
* the strut itself is the spring/damper: |ST − SL|² − s_d² = 0 (mixed coordinate, s06), so the motion ratio is the
  strut's own compression per unit wheel travel (s05).

Counts: n = 21 (+ TRI and the rack: 25) (+ s_d), m = 20 (+ 3) (+ 1): f = 1 (+ 1). Grübler: lower arm, knuckle/tube,
strut rod, tie rod (+ rack): 6·5 − (5 + 3 + 4 + 3 + 3 + 3 + 5) = 4, minus 2 idle spins (tie rod, strut rod) = 2.
"""
from __future__ import annotations

from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.model.hardpoints import CornerHardpoints, Issue, Topology
from suspkin.solver.constraints import Parallel, cross_rows
from suspkin.status import Status
from suspkin.topology.base import (DAMPER_POINTS, STEER_POINTS, WHEEL_POINTS, CornerTopology, GrublerCount,
                                   check_axis_offset, check_lengths, damper_rows, distance, finish_corner, form_b,
                                   parse_damper, parse_steering, revolute, steering_rows, wheel_setup)
from suspkin.geometry.primitives import column_normalised_cond

POINTS = {
    "LF": "lower control arm front inboard pivot (chassis)",
    "LR": "lower control arm rear inboard pivot (chassis)",
    "LBJ": "lower ball joint (knuckle)",
    "ST": "strut top mount: centre of the top-mount spherical joint, on the strut axis (chassis)",
    "SL": "a second point of the strut sliding axis, on the knuckle/tube (e.g. the strut-to-knuckle clamp)",
    **STEER_POINTS, **WHEEL_POINTS,
}


class MacPherson(CornerTopology):
    """MacPherson strut with a lower A-arm, a tie rod on a rack or a fixed toe link, and the strut as the damper."""

    def __init__(self) -> None:
        super().__init__(name="macpherson", title="MacPherson strut",
                         description="Lower A-arm, knuckle rigid with the strut tube, strut rod sliding through it and "
                                     "pivoting in a spherical top mount; tie rod on a rack or a fixed toe link. The strut "
                                     "is the spring/damper.",
                         references=("Dixon §12.15 (TC-DIX-10)", "Blundell & Harty §2.3.2", "s02 L, U", "s03 strut RC"))

    # -- schema
    def point_names(self, top: Topology) -> dict[str, str]:
        return dict(POINTS)

    def required_points(self, top: Topology) -> list[str]:
        req = ["LF", "LR", "LBJ", "ST", "SL", "WC", "SP"]
        if top.steering != "none":
            req += ["TRO", "TRI"]
        return req

    def chassis_points(self, top: Topology) -> list[str]:
        return ["LF", "LR", "ST"] + (["TRI"] if top.steering == "fixed_toe_link" else [])

    def link_pairs(self, top: Topology) -> list[tuple[str, str, str]]:
        pairs = [("LF", "LR", "lower arm pivot axis"), ("LF", "LBJ", "lower arm front leg"),
                 ("LR", "LBJ", "lower arm rear leg"), ("ST", "SL", "strut ST-SL"), ("LBJ", "SL", "knuckle LBJ-SL"),
                 ("WC", "SP", "spin axis WC-SP")]
        if top.steering != "none":
            pairs += [("TRO", "TRI", "tie rod / toe link"), ("LBJ", "TRO", "knuckle LBJ-TRO"),
                      ("TRO", "SL", "knuckle TRO-SL")]
        return pairs

    def parse(self, t: Mapping[str, Any], issues: list[Issue], frame: Any) -> Topology | None:
        st, axis = parse_steering(t, issues, frame, ("rack", "fixed_toe_link"))
        d = t.get("damper", "strut")
        on = d.get("attach") if isinstance(d, Mapping) else d
        if on in (None, "none", False):
            on = None
        elif on != "strut":
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.damper for a MacPherson corner is 'strut' (the "
                                                           f"strut is the spring/damper) or none, got {on!r}"))
            on = None
        joint = str(t.get("strut_joint", "cylindrical"))
        if joint not in ("cylindrical", "prismatic"):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.strut_joint must be cylindrical or prismatic"))
        if st == "invalid":
            return None
        return Topology("macpherson", st, axis, None, on, {"strut_joint": joint})

    def geometry_checks(self, P: dict, top: Topology, issues: list[Issue]) -> None:
        if not check_lengths(P, self.link_pairs(top), issues):
            return
        check_axis_offset(P, "LBJ", "LF", "LR", "lower arm", issues)
        a, b = P["TRO"] - P["LBJ"], P["SL"] - P["LBJ"]
        cn = column_normalised_cond(np.column_stack([a, b, np.cross(a, b)]))
        if cn > 1e3:
            issues.append(Issue(Status.COLLINEAR_POINTS, f"knuckle points LBJ, TRO, SL are collinear (column-normalised "
                                                         f"cond {cn:.3g} > 1e3)"))
        u = P["ST"] - P["SL"]
        if abs(u[2]) < 0.2 * np.linalg.norm(u):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "strut axis SL → ST is within 12° of horizontal: check ST "
                                                           "(top mount) and SL (a lower point on the strut axis)"))

    def grubler(self, top: Topology) -> GrublerCount:
        bodies = 3 + (1 if top.steering != "none" else 0) + (1 if top.steering == "rack" else 0)
        joints = {"revolute": 1, "spherical": 2, "cylindrical": 1}
        idle = 1
        if top.steering != "none":
            joints["spherical"] += 2
            idle += 1
        if top.steering == "rack":
            joints["prismatic"] = 1
        return GrublerCount(bodies, joints, idle, "strut rod spin idle (cylindrical + spherical top mount)")

    def build(self, hp: CornerHardpoints, drivers: Sequence[str] | None = None):  # noqa: ANN201
        top, P = hp.topology, {k: np.asarray(v, float) for k, v in hp.points.items()}
        spin_sign, R_L = wheel_setup(hp, P)
        P["SU"] = P["ST"].copy()                      # knuckle-fixed point on the strut axis at the top mount
        params: dict[str, float] = {}
        basis: dict[str, float] = {}
        moving = ["LBJ", "TRO", "SL", "SU", "WC", "CP", "SP"]
        scalars: list[str] = []
        fixed = {k: P[k] for k in ("LF", "LR", "ST")}
        b3 = ("LBJ", "TRO", "SL")
        cons = [revolute("LBJ", P, "LF", "LR", "lower_arm", params),
                distance("LBJ", "TRO", P, params, "knuckle"), distance("LBJ", "SL", P, params, "knuckle"),
                distance("TRO", "SL", P, params, "knuckle")]
        for pt in ("SU", "WC", "CP", "SP"):
            row, cn = form_b(pt, b3, P, f"{pt} on knuckle (Form B)")
            cons.append(row)
            basis["knuckle"] = cn
        ax = P["SU"] - P["SL"]
        cons.append(Parallel(("ST", "SL"), ("SU", "SL"), cross_rows(ax), float(np.linalg.norm(ax)),
                             label=f"strut {top.options.get('strut_joint', 'cylindrical')} (ST on axis SL-SU)"))
        cons += steering_rows(top, P, params, moving, scalars, fixed)
        s_d0 = 0.0
        if top.damper_on == "strut":
            rows, s_d0 = damper_rows(P, fixed, moving, scalars, None, from_key="ST", to_key="SL")
            cons += rows
        sig = [("LF", "LBJ", "LR", "TRO"), ("LBJ", "TRO", "SL", "TRI")]
        return finish_corner(hp, P, moving, scalars, fixed, cons, params, basis, drivers, sig,
                             ("WC", "LBJ", "TRO", "SL", "SU", "SP", "CP"), ("LBJ", "ST"), s_d0, spin_sign, R_L,
                             {"strut_axis": "SL -> ST (cylindrical: ST on the knuckle-fixed line SL-SU)",
                              "steering_axis": "LBJ -> ST (s02)"})

    def template(self) -> dict[str, Any]:
        return {"topology": {"suspension": "macpherson", "steering": {"type": "rack", "axis": [0, 1, 0]},
                             "damper": "strut"},
                "points": {"LF": [200, 350, 160], "LR": [-150, 360, 165], "LBJ": [10, 690, 150],
                           "ST": [-30, 560, 760], "SL": [-10, 600, 400], "TRO": [-140, 650, 300],
                           "TRI": [-150, 300, 310], "WC": [0, 740, 310], "SP": [0, 690, 309]},
                "wheel": {"loaded_radius": 310.0}}
