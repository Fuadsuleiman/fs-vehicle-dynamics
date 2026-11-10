"""Double wishbone (s06 "The reference corner"): the original suspkin corner, unchanged and bit-for-bit.

Variants are options of the same topology: push- or pullrod on either arm or the upright driving a rocker, or a
**direct-acting** spring/damper on an arm or the upright (``rod: none``, ``damper: {attach: lower_wishbone}``); rack
steering or a fixed toe link. The parsing, checks and model building are the phase-1 code in
``suspkin.model.hardpoints`` and ``suspkin.model.corner``; this module only registers it with the topology library
and adds its Grübler count.
"""
from __future__ import annotations

from typing import Any, Mapping, Sequence

from suspkin.model.hardpoints import POINT_NAMES, CornerHardpoints, Issue, Topology
from suspkin.topology.base import CornerTopology, GrublerCount


class DoubleWishbone(CornerTopology):
    """Double wishbone, pushrod / pullrod / direct-acting, rack or fixed toe link."""

    def __init__(self) -> None:
        super().__init__(name="double_wishbone", title="Double wishbone (pushrod, pullrod or direct-acting)",
                         description="Two A-arms on chassis revolutes, upright on two ball joints, tie rod on a rack or a "
                                     "fixed toe link; spring/damper on a rocker driven by a push- or pullrod, or acting "
                                     "directly on an arm or the upright.",
                         references=("s06 reference corner", "Blundell §4.10", "Dixon §12"))

    def point_names(self, top: Topology) -> dict[str, str]:
        return dict(POINT_NAMES)

    def required_points(self, top: Topology) -> list[str]:
        from suspkin.model.hardpoints import required_points
        return required_points(top)

    def link_pairs(self, top: Topology) -> list[tuple[str, str, str]]:
        from suspkin.model.hardpoints import link_pairs
        return link_pairs(top)

    def chassis_points(self, top: Topology) -> list[str]:
        out = ["LF", "LR", "UF", "UR"] + (["TRI"] if top.steering != "rack" else [])
        if top.rod is not None:
            out += ["RA1", "RA2"]
        if top.damper_on is not None:
            out.append("DC")
        return out

    def parse(self, t: Mapping[str, Any], issues: list[Issue], frame: Any) -> Topology | None:  # pragma: no cover
        from suspkin.model.hardpoints import _parse_topology
        return _parse_topology(t, issues, frame)

    def geometry_checks(self, P: dict, top: Topology, issues: list[Issue]) -> None:  # pragma: no cover - phase-1 path
        from suspkin.model.hardpoints import _geometry_checks
        _geometry_checks(P, top, issues)

    def grubler(self, top: Topology) -> GrublerCount:
        """Bodies: two arms, upright, tie rod (+ rack) (+ rod and rocker). Joints: arm revolutes, ball joints, the
        tie-rod balls (+ rack prismatic) (+ rod balls and rocker revolute). Idle: the spin of each ball-ended link.
        s06: the full reference corner gives 6·7 − 38 = 4 − 2 idle = 2; Blundell's corner 1."""
        bodies, joints, idle = 4, {"revolute": 2, "spherical": 4}, 1
        if top.steering == "rack":
            bodies += 1
            joints["prismatic"] = 1
        if top.rod is not None:
            bodies += 2
            joints["revolute"] += 1
            joints["spherical"] += 2
            idle += 1
        return GrublerCount(bodies, joints, idle, "damper is a force element (its length a mixed coordinate)")

    def build(self, hp: CornerHardpoints, drivers: Sequence[str] | None = None):  # noqa: ANN201
        from suspkin.model.corner import build_corner
        return build_corner(hp, drivers)

    def template(self) -> dict[str, Any]:
        return {"topology": {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]},
                             "rod": {"type": "pushrod", "attach": "lower_wishbone"}, "damper": {"attach": "rocker"}},
                "points": {"LF": [150, 250, 120], "LR": [-150, 250, 110], "UF": [130, 300, 290], "UR": [-130, 300, 285],
                           "LBJ": [0, 560, 125], "UBJ": [-10, 540, 320], "TRO": [70, 550, 160], "TRI": [80, 230, 150],
                           "WC": [0, 600, 230], "SP": [0, 550, 229], "PO": [-5, 500, 140], "PI": [-20, 260, 480],
                           "RA1": [-20, 220, 440], "RA2": [20, 220, 440], "RD": [-20, 180, 500], "DC": [-20, 40, 470]},
                "wheel": {"loaded_radius": 230.0}}
