"""Suspension topology library: pluggable corner and axle topologies built from the s06 constraint library.

Corner topologies (one wheel, a ``CornerModel``; every s02–s05 output, sweep, vehicle run and driver works on them):

* ``double_wishbone`` – pushrod or pullrod to a rocker, or direct-acting; rack or fixed toe link (the original corner);
* ``macpherson`` – lower A-arm, strut on a cylindrical joint through a spherical top mount;
* ``multilink`` – any set of links and A-arms leaving one freedom: ``five_link`` (Knapczyk five-rod), ``four_link``,
  ``custom``;
* ``trailing_arm`` / ``semi_trailing_arm`` – an arm on a chassis pivot axis.

Axle topologies (both wheels coupled, an ``AxleModel``; ``suspkin.topology.axle``):

* ``solid_axle`` – rigid axle located by links (four-link, three-link), a Panhard rod, a Watt's linkage or
  leaf-spring equivalents (Hotchkiss);
* ``twist_beam`` – two trailing arms joined by a cross beam that twists about its shear centre.

``corner_topology(name)`` returns the definition; ``list_topologies()`` the catalogue (for the CLI wizard and docs).
"""
from __future__ import annotations

from typing import Any

from suspkin.topology.base import CornerTopology, GrublerCount, MobilityReport, mobility_report
from suspkin.topology.double_wishbone import DoubleWishbone
from suspkin.topology.macpherson import MacPherson
from suspkin.topology.multilink import Multilink, virtual_kingpin
from suspkin.topology.trailing_arm import TrailingArm, axis_angles

CORNER_TOPOLOGIES: dict[str, CornerTopology] = {
    "double_wishbone": DoubleWishbone(),
    "macpherson": MacPherson(),
    "multilink": Multilink(),
    "trailing_arm": TrailingArm("trailing_arm", "trailing"),
    "semi_trailing_arm": TrailingArm("semi_trailing_arm", "semi_trailing"),
}

#: axle-level topologies (described in suspkin.axle/1 files, ``suspkin.topology.axle``)
AXLE_TOPOLOGIES: dict[str, str] = {
    "solid_axle": "rigid axle: four-link, three-link + Panhard, Watt's linkage, leaf-spring (Hotchkiss) equivalent",
    "twist_beam": "twist-beam (compound crank) axle: trailing arms joined by a beam twisting about its shear centre",
}


def corner_topology(name: str) -> CornerTopology:
    """The registered corner topology ``name``; KeyError naming the known ones."""
    if name not in CORNER_TOPOLOGIES:
        raise KeyError(f"unknown corner topology '{name}' (known: {sorted(CORNER_TOPOLOGIES)}; axle topologies: "
                       f"{sorted(AXLE_TOPOLOGIES)})")
    return CORNER_TOPOLOGIES[name]


def list_topologies() -> list[dict[str, Any]]:
    """Catalogue rows: name, level (corner / axle), title, description, references."""
    rows = [{"name": t.name, "level": "corner", "title": t.title, "description": t.description,
             "steering": list(t.steering_options), "references": list(t.references)}
            for t in CORNER_TOPOLOGIES.values()]
    rows += [{"name": k, "level": "axle", "title": k.replace("_", " "), "description": v, "steering": ["none"],
              "references": []} for k, v in AXLE_TOPOLOGIES.items()]
    return rows


def grubler_of(model: Any) -> GrublerCount:
    """Grübler count of a built corner model's topology."""
    return corner_topology(model.topology_name).grubler(model.hardpoints.topology)


def corner_mobility(model: Any) -> MobilityReport:
    """Grübler against the numerical mobility of a built corner (s06 check 5), with redundant rows named."""
    return mobility_report(model.system, model.q0, model.p0, grubler_of(model))


__all__ = ["CORNER_TOPOLOGIES", "AXLE_TOPOLOGIES", "CornerTopology", "GrublerCount", "MobilityReport",
           "corner_topology", "list_topologies", "grubler_of", "corner_mobility", "mobility_report", "virtual_kingpin",
           "axis_angles", "DoubleWishbone", "MacPherson", "Multilink", "TrailingArm"]
