"""Definitions of the suspkin hardpoint workbook (``suspkin.workbook/1``), shared by the template writer
(``io.workbook.template``), the importer (``io.workbook.reader``), the app (``server.workbook_import``) and the
pictures (``io.workbook.pictures``), so that anything the template accepts is what the importer reads.

Everything a sheet asks for comes from the definitions the loader itself uses: the point keys, meanings and needed
points of each topology option (``model.hardpoints.required_points``, ``topology.corner_topology``), the units and
CAD axis codes (``model.frames``), the car data of the Car data form (``server.cardata.FIELDS``) and the link-length
range of the CAD import checks (``cad.link.DEFAULT_CHECKS``). The plain names are the app's (``desktop/ui/src/
stepimport.ts`` NAMES; a test keeps the two equal).
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
from typing import Any, Mapping

SCHEMA = "suspkin.workbook/1"
#: the hidden sheet with the dropdown lists, the frame table and the generation record
LISTS_SHEET = "Lists"
CORNERS = ("FL", "FR", "RL", "RR")
AXLES = ("front", "rear")
CORNER_AXLE = {"FL": "front", "FR": "front", "RL": "rear", "RR": "rear"}
CORNER_SIDE = {"FL": "left", "FR": "right", "RL": "left", "RR": "right"}
CORNER_TITLE = {"FL": "Front left", "FR": "Front right", "RL": "Rear left", "RR": "Rear right"}
LEFT_OF = {"front": "FL", "rear": "RL"}
RIGHT_OF = {"front": "FR", "rear": "RR"}
#: the defined-name prefix of each axle ("sk_F_rod")
AX = {"front": "F", "rear": "R"}

#: the length units the workbook offers (a subset of ``model.frames.UNITS``)
UNIT_CHOICES = ("mm", "m", "in")
AXIS_CODES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
YES_NO = ("Yes", "No")
CATEGORY_CHOICES = ("fs", "club_race", "road")

#: (label on the sheet, value in the topology block)
ROD_CHOICES = (("Pushrod", "pushrod"), ("Pullrod", "pullrod"), ("None (direct-acting damper)", "none"))
ROD_ATTACH_CHOICES = (("Lower wishbone", "lower_wishbone"), ("Upper wishbone", "upper_wishbone"),
                      ("Upright", "upright"))
DAMPER_CHOICES = (("Rocker", "rocker"), ("Lower wishbone", "lower_wishbone"), ("Upper wishbone", "upper_wishbone"),
                  ("Upright", "upright"), ("None (no damper)", "none"))
STEERING_CHOICES = (("Steering rack", "rack"), ("Toe link (fixed, no steering)", "fixed_toe_link"))
#: the damper of the other corner topologies
OTHER_DAMPER_CHOICES = {"macpherson": (("Strut", "strut"),),
                        "multilink": (("Upright", "upright"), ("None (no damper)", "none")),
                        "trailing_arm": (("Arm", "arm"), ("None (no damper)", "none")),
                        "semi_trailing_arm": (("Arm", "arm"), ("None (no damper)", "none"))}

#: the standard spring paths of a double wishbone (the STEP import's list): key -> (rod, rod attach, damper attach).
#: The pictures are drawn for these; the Setup dropdowns also take any other combination the topology accepts
LAYOUTS: dict[str, tuple[str, str | None, str]] = {
    "pushrod:lower_wishbone": ("pushrod", "lower_wishbone", "rocker"),
    "pushrod:upper_wishbone": ("pushrod", "upper_wishbone", "rocker"),
    "pushrod:upright": ("pushrod", "upright", "rocker"),
    "pullrod:upper_wishbone": ("pullrod", "upper_wishbone", "rocker"),
    "pullrod:lower_wishbone": ("pullrod", "lower_wishbone", "rocker"),
    "pullrod:upright": ("pullrod", "upright", "rocker"),
    "none:lower_wishbone": ("none", None, "lower_wishbone"),
    "none:upper_wishbone": ("none", None, "upper_wishbone"),
    "none:upright": ("none", None, "upright"),
}
LAYOUT_LABEL = {
    "pushrod:lower_wishbone": "Pushrod on the lower wishbone",
    "pushrod:upper_wishbone": "Pushrod on the upper wishbone",
    "pushrod:upright": "Pushrod on the upright", "pullrod:upper_wishbone": "Pullrod on the upper wishbone",
    "pullrod:lower_wishbone": "Pullrod on the lower wishbone", "pullrod:upright": "Pullrod on the upright",
    "none:lower_wishbone": "Direct-acting damper on the lower wishbone",
    "none:upper_wishbone": "Direct-acting damper on the upper wishbone",
    "none:upright": "Direct-acting damper on the upright",
}
STEERING_LABEL = {v: k for k, v in STEERING_CHOICES}

#: corner topologies the workbook writes (the double wishbone with pictures, the others without)
CORNER_TYPES = ("double_wishbone", "macpherson", "multilink", "trailing_arm", "semi_trailing_arm")
#: axle topologies (one sheet per axle; points of the example file's locators)
AXLE_TYPES = ("solid_axle", "twist_beam")
TOPOLOGY_TITLE = {"double_wishbone": "Double wishbone", "macpherson": "MacPherson strut",
                  "multilink": "Multilink", "trailing_arm": "Trailing arm", "semi_trailing_arm": "Semi-trailing arm",
                  "solid_axle": "Solid axle", "twist_beam": "Twist beam"}
MULTILINK_LAYOUTS = ("five_link", "four_link")
#: the example axle file of each axle topology (its locators and springs are the sheet's points)
AXLE_EXAMPLE = {"solid_axle": "solid_axle_dixon_four_link.yaml", "twist_beam": "twist_beam.yaml"}

#: plausible FS link lengths (mm) checked on the Checks sheet and by the importer (warnings): wishbone legs, the
#: upright, the tie rod or toe link (the STEP import's assumed-steering range), the push or pullrod and the damper eye
#: to eye
LINK_RANGES_MM: dict[str, tuple[float, float]] = {"wishbone": (150.0, 750.0), "upright": (120.0, 400.0),
                                                  "steer": (100.0, 700.0), "rod": (150.0, 700.0),
                                                  "damper": (120.0, 450.0), "spin": (10.0, 300.0)}
#: all coordinates of a corner below this (mm) or above the other: a likely unit slip
UNIT_SLIP_MM = (20.0, 20000.0)
#: the rocker axis points closer than this (mm): coincident (the loader's zero-length rule)
COINCIDENT_MM = 1.0
#: an outboard point on the wrong side of the centreline by more than this (mm) is an error (a sign slip), not a check
WRONG_SIDE_MM = 100.0
#: the names of the units, for "these look like inches"
UNIT_WORDS = {"mm": "millimetres", "m": "metres", "in": "inches"}


def inboard_keys(opts: "AxleOptions") -> set[str]:
    """The chassis points of an axle's corner (one across the centreline is an error, one on it a check)."""
    if opts.is_axle:
        return set()
    if opts.topology == "double_wishbone":
        return set(INBOARD)
    from suspkin.topology import corner_topology
    return set(corner_topology(opts.topology).chassis_points(parsed(opts)))


def unit_guess(units: str, track_mm: float | None, wheelbase_mm: float | None,
               links: "list[tuple[float, float, float]] | None" = None) -> str | None:
    """Another unit the numbers look like: the track and wheelbase (or, without them, most link lengths: (mm, low,
    high)) are outside the usual FS ranges in ``units`` and inside them read in that unit. None otherwise."""
    from suspkin.cad.link import DEFAULT_CHECKS
    from suspkin.model.frames import UNITS
    tlo, thi = (float(v) for v in DEFAULT_CHECKS["track_mm"])
    wlo, whi = (float(v) for v in DEFAULT_CHECKS["wheelbase_mm"])

    def fits(f: float) -> bool | None:
        tests = []
        if track_mm is not None:
            tests.append(tlo <= track_mm * f <= thi)
        if wheelbase_mm is not None:
            tests.append(wlo <= wheelbase_mm * f <= whi)
        if tests:
            return all(tests)
        if links:
            return sum(lo <= d * f <= hi for d, lo, hi in links) * 2 > len(links)
        return None
    if fits(1.0) is not False:
        return None
    for u in UNIT_CHOICES:
        if u != units and fits(UNITS[u] / UNITS[units]):
            return u
    return None


def symmetry_tol_mm() -> float:
    """The left/right difference above which a point is flagged (the CAD import's symmetry tolerance)."""
    from suspkin.cad.link import DEFAULT_CHECKS
    return float(DEFAULT_CHECKS["symmetry_tol_mm"])


def default_link_range_mm() -> tuple[float, float]:
    """Link-length range of a topology without its own table (the CAD import's)."""
    from suspkin.cad.link import DEFAULT_CHECKS
    lo, hi = DEFAULT_CHECKS["link_length_mm"]
    return float(lo), float(hi)


# ------------------------------------------------------------------------------------------------ axle options
@dataclass(frozen=True)
class AxleOptions:
    """What one axle is: its topology and options. ``layout`` (double wishbone) is a ``LAYOUTS`` key or an explicit
    (rod, attach, damper) triple; ``steering`` rack or fixed_toe_link; ``variant`` the multilink layout; ``damper``
    the damper of the other corner topologies."""

    topology: str = "double_wishbone"
    rod: str = "pushrod"
    rod_attach: str | None = "lower_wishbone"
    damper: str = "rocker"
    steering: str = "rack"
    variant: str | None = None

    @property
    def is_axle(self) -> bool:
        """An axle topology (``suspkin.axle/1``)."""
        return self.topology in AXLE_TYPES

    @property
    def layout(self) -> str | None:
        """The ``LAYOUTS`` key of a double wishbone's spring path, None for another combination."""
        for k, v in LAYOUTS.items():
            if v == (self.rod, self.rod_attach if self.rod != "none" else None, self.damper):
                return k
        return None

    def picture_layout(self) -> str:
        """The standard spring path the pictures are drawn for (the nearest one for another combination)."""
        if self.layout:
            return self.layout
        if self.rod != "none":
            return f"{self.rod}:{self.rod_attach or 'lower_wishbone'}"
        body = self.damper if self.damper in ("lower_wishbone", "upper_wishbone", "upright") else "lower_wishbone"
        return f"none:{body}"

    def block(self) -> dict[str, Any]:
        """The ``topology:`` block of a hardpoint file (vectors in vehicle axes), or the axle file's for an axle."""
        t = self.topology
        if t == "double_wishbone":
            blk: dict[str, Any] = {"suspension": t, "steering": {"type": self.steering}}
            blk["rod"] = ({"type": "none"} if self.rod == "none" else {"type": self.rod, "attach": self.rod_attach})
            blk["damper"] = {"attach": self.damper}
            return blk
        if t == "macpherson":
            return {"suspension": t, "steering": {"type": self.steering}, "damper": "strut"}
        if t == "multilink":
            return {"suspension": t, "layout": self.variant or "five_link", "steering": {"type": self.steering},
                    "damper": {"attach": self.damper}}
        if t in ("trailing_arm", "semi_trailing_arm"):
            return {"suspension": t, "variant": "trailing" if t == "trailing_arm" else "semi_trailing",
                    "damper": {"attach": self.damper}}
        return copy.deepcopy(axle_example(t)["topology"])

    def describe(self) -> str:
        """In words, for the sheets and the messages."""
        t = TOPOLOGY_TITLE.get(self.topology, self.topology)
        if self.topology == "double_wishbone":
            path = LAYOUT_LABEL.get(self.layout or "", None) or (
                f"{self.rod} on the {(self.rod_attach or '').replace('_', ' ')}, damper on the "
                f"{self.damper.replace('_', ' ')}")
            return f"{t}, {path[0].lower() + path[1:]}, {STEERING_LABEL[self.steering][0].lower()}" \
                   f"{STEERING_LABEL[self.steering][1:]}"
        if self.topology == "multilink":
            t += f" ({(self.variant or 'five_link').replace('_', ' ')})"
        if self.topology in ("macpherson", "multilink"):
            t += f", {STEERING_LABEL[self.steering][0].lower()}{STEERING_LABEL[self.steering][1:]}"
        return t


def options_from_layout(layout: str, steering: str, topology: str = "double_wishbone",
                        variant: str | None = None, damper: str | None = None) -> AxleOptions:
    """``AxleOptions`` from a spring-path key (``LAYOUTS``) and a steering; for another topology its variant and
    damper. Raises ``ValueError`` with the choices."""
    if topology not in CORNER_TYPES + AXLE_TYPES:
        raise ValueError(f"topology '{topology}' unknown; use one of {', '.join(CORNER_TYPES + AXLE_TYPES)}")
    if steering not in dict((v, k) for k, v in STEERING_CHOICES):
        raise ValueError(f"steering '{steering}' unknown; use rack or fixed_toe_link")
    if topology == "double_wishbone":
        if layout not in LAYOUTS:
            raise ValueError(f"layout '{layout}' unknown; use one of {', '.join(LAYOUTS)}")
        rod, att, dmp = LAYOUTS[layout]
        return AxleOptions("double_wishbone", rod, att, dmp, steering)
    if topology == "multilink":
        v = variant or "five_link"
        if v not in MULTILINK_LAYOUTS:
            raise ValueError(f"multilink layout '{v}' unknown; use one of {', '.join(MULTILINK_LAYOUTS)}")
        return AxleOptions(topology, "none", None, damper or "upright", steering, v)
    if topology == "macpherson":
        return AxleOptions(topology, "none", None, "strut", steering)
    if topology in ("trailing_arm", "semi_trailing_arm"):
        return AxleOptions(topology, "none", None, damper or "arm", "fixed_toe_link")
    return AxleOptions(topology, "none", None, "none", "fixed_toe_link")


def default_options(axle: str, topology: str = "double_wishbone") -> AxleOptions:
    """The usual FS axle: a pushrod on the lower wishbone to a rocker, a steering rack at the front, fixed toe links
    at the rear."""
    st = "rack" if axle == "front" else "fixed_toe_link"
    return options_from_layout("pushrod:lower_wishbone", st, topology)


def parsed(opts: AxleOptions) -> Any:
    """The loader's ``Topology`` of a corner option (None for an axle topology)."""
    if opts.is_axle:
        return None
    from suspkin.model.hardpoints import _parse_topology
    issues: list = []
    top = _parse_topology(opts.block(), issues, "ISO8855")
    if top is None or issues:
        raise ValueError("; ".join(i.message for i in issues) or "topology not valid")
    return top


def axle_example(topology: str) -> dict[str, Any]:
    """The example ``suspkin.axle/1`` document of an axle topology (bundled data)."""
    import yaml

    from suspkin.app.saving import bundled_root
    p = bundled_root() / "examples" / AXLE_EXAMPLE[topology]
    return yaml.safe_load(p.read_text(encoding="utf-8"))


# ------------------------------------------------------------------------------------------------ point rows
#: the app's plain names (``stepimport.ts`` NAMES): key -> (name, what it is)
PLAIN_NAMES: dict[str, tuple[str, str]] = {
    "LF": ("Lower wishbone, front pivot", "the front chassis pivot of the lower wishbone"),
    "LR": ("Lower wishbone, rear pivot", "the rear chassis pivot of the lower wishbone"),
    "UF": ("Upper wishbone, front pivot", "the front chassis pivot of the upper wishbone"),
    "UR": ("Upper wishbone, rear pivot", "the rear chassis pivot of the upper wishbone"),
    "LBJ": ("Lower ball joint", "the ball joint between the lower wishbone and the upright"),
    "UBJ": ("Upper ball joint", "the ball joint between the upper wishbone and the upright"),
    "TRO": ("Tie rod outer", "ball joint on the upright's steering arm"),
    "TRI": ("Tie rod inner", "ball joint at the end of the steering rack"),
    "WC": ("Wheel centre", "the centre of the wheel on its spin axis"),
    "SP": ("Spin axis point", "a second point on the wheel's spin axis, inboard of the wheel centre"),
    "CP": ("Contact patch", "where the tyre touches the ground"),
    "PO": ("Pushrod outer", "the pushrod end on the wishbone or upright"),
    "PI": ("Pushrod inner", "the pushrod end on the rocker"),
    "RA1": ("Rocker pivot, rear", "the rear end of the rocker's pivot axis on the chassis"),
    "RA2": ("Rocker pivot, front", "the front end of the rocker's pivot axis on the chassis"),
    "RD": ("Damper on the rocker", "the damper eye on the rocker"),
    "DC": ("Damper on the chassis", "the damper eye on the chassis"),
}
#: the double wishbone's rows, in the loader's order (``model.hardpoints.POINT_NAMES``)
DW_KEYS = ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "TRO", "TRI", "WC", "SP", "CP", "PO", "PI", "RA1", "RA2", "RD", "DC")
#: inboard (chassis) points: drawn as squares
INBOARD = {"LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC"}


def plain_name(key: str, opts: AxleOptions) -> str:
    """The plain name of a point, in the words of its axle's options (as the app's ``plainName``)."""
    if opts.topology != "double_wishbone" and key not in ("WC", "SP", "CP", "TRO", "TRI", "RD", "DC"):
        return _other_name(key, opts)
    n = PLAIN_NAMES.get(key, (key, ""))[0]
    if key in ("TRO", "TRI") and opts.steering == "fixed_toe_link":
        n = n.replace("Tie rod", "Toe link") + " (fixed, no steering)"
    if key in ("PO", "PI") and opts.rod == "pullrod":
        n = n.replace("Pushrod", "Pull rod")
    if key == "RD" and (opts.rod == "none" or opts.damper not in ("rocker", "none")):
        n = "Damper on the " + {"strut": "strut", "arm": "arm"}.get(opts.damper, opts.damper.replace("_", " "))
    return n


def _other_name(key: str, opts: AxleOptions) -> str:
    t = opts.topology
    fixed = {"ST": "Strut top mount", "SL": "Strut lower point", "LF": "Lower arm, front pivot",
             "LR": "Lower arm, rear pivot", "LBJ": "Lower ball joint", "P1": "Arm pivot 1 (front or inboard bush)",
             "P2": "Arm pivot 2 (rear or outboard bush)"}
    if key in fixed and t != "double_wishbone":
        return fixed[key]
    if t == "multilink" and len(key) == 3 and key[0] in "LA" and key[1].isdigit():
        n = key[:2]
        return {"I": f"Link {n[1]}, chassis end", "O": f"Link {n[1]}, wheel-carrier end",
                "F": f"A-arm {n[1]}, front pivot", "R": f"A-arm {n[1]}, rear pivot"}.get(key[2], key) if key[0] == "L" \
            else {"F": f"A-arm {n[1]}, front pivot", "R": f"A-arm {n[1]}, rear pivot",
                  "O": f"A-arm {n[1]}, ball joint"}.get(key[2], key)
    return key


#: where to measure each double wishbone point (the joint centre the model needs)
_WHERE_DW: dict[str, str] = {
    "LF": "Bolt axis of the front inboard pivot, midway between the two chassis lugs (the bush or rod-end centre).",
    "LR": "Bolt axis of the rear inboard pivot, midway between the two chassis lugs (the bush or rod-end centre).",
    "UF": "Bolt axis of the front inboard pivot, midway between the two chassis lugs (the bush or rod-end centre).",
    "UR": "Bolt axis of the rear inboard pivot, midway between the two chassis lugs (the bush or rod-end centre).",
    "LBJ": "Centre of the ball of the lower spherical bearing in the upright (on its bolt axis).",
    "UBJ": "Centre of the ball of the upper spherical bearing in the upright (on its bolt axis).",
    "TRO": "The tie rod's outer joint: the centre of its rod-end ball (or spherical bearing) where it bolts to the "
           "upright, wherever the arm puts it.",
    "TRI": "The tie rod's inner joint: the centre of its ball joint at the end of the rack, with the rack centred "
           "(wheels straight ahead).",
    "WC": "On the spin axis, in the wheel's centre plane (midway across the rim).",
    "SP": "Any second point on the spin axis, 30 to 100 mm inboard of the wheel centre (for example the inner bearing "
          "centre of the hub).",
    "CP": "Optional: where the tyre touches the ground at ride height. Leave blank to use the loaded radius on Setup.",
    "PO": "The rod's outer joint: the centre of its rod-end ball, on the bolt axis at the mid-gap of its bracket's "
          "lugs.",
    "PI": "The rod's inner joint: the centre of its rod-end ball, on the bolt axis at the mid-gap of the rocker's "
          "lugs.",
    "RA1": "On the rocker's pivot axis: the mid-plane of one bearing (the rear one in the picture).",
    "RA2": "On the rocker's pivot axis: the mid-plane of the other bearing, at least 20 mm from the first.",
    "RD": "Centre of the damper's eye on the rocker: on the eye bolt's axis, midway across the eye.",
    "DC": "Centre of the damper's chassis eye: on the eye bolt's axis, midway across the eye.",
}


def where_to_measure(key: str, opts: AxleOptions) -> str:
    """Where on the part the point is (one or two sentences)."""
    t = opts.topology
    if key == "TRI" and opts.steering == "fixed_toe_link":
        return ("The toe link's inner joint: on the bolt axis of its chassis bracket, at the mid-gap between the lugs "
                "(the rod-end ball centre), wherever the car has it (often near a wishbone's rear pivot).")
    if key == "TRO" and opts.steering == "fixed_toe_link":
        return ("The toe link's outer joint: the centre of its rod-end ball (or spherical bearing) where it bolts to "
                "the upright, wherever the arm puts it.")
    if key == "RD" and (opts.rod == "none" or opts.damper not in ("rocker", "none")):
        body = {"strut": "strut", "arm": "arm"}.get(opts.damper, opts.damper.replace("_", " "))
        return f"Centre of the damper's moving eye on the {body}: on the eye bolt's axis, midway across the eye."
    rod = "pull rod" if opts.rod == "pullrod" else "pushrod"
    if key == "PO" and opts.rod != "none":
        return (f"The {rod}'s outer joint: the centre of its rod-end ball, "
                "on the bolt axis at the mid-gap of its bracket's lugs (on the body chosen on Setup), wherever the "
                "bracket sits.")
    if key == "PI" and opts.rod != "none":
        return (f"The {rod}'s inner joint: the centre of its rod-end ball, "
                "on the bolt axis at the mid-gap of the rocker's lugs.")
    if (t == "double_wishbone" or key in ("WC", "SP", "CP", "TRO", "TRI", "DC")) and key in _WHERE_DW:
        return _WHERE_DW[key]
    other = {
        "LF": "Bolt axis of the lower arm's front chassis pivot, midway between the lugs (bush centre).",
        "LR": "Bolt axis of the lower arm's rear chassis pivot, midway between the lugs (bush centre).",
        "LBJ": "Centre of the ball of the lower ball joint in the knuckle.",
        "ST": "Centre of the strut top mount's spherical bearing, on the strut axis.",
        "SL": "A second point on the strut's sliding axis, on the tube: the strut-to-knuckle clamp centre.",
        "P1": "Centre of the arm's first chassis bush (front or inboard), on the pivot axis.",
        "P2": "Centre of the arm's second chassis bush (rear or outboard), on the pivot axis.",
    }
    if key in other:
        return other[key]
    if t == "multilink" and len(key) == 3:
        if key[0] == "L":
            return ("Centre of the link's rod-end ball (or bush) on the chassis." if key[2] == "I" else
                    "Centre of the link's rod-end ball (or bush) on the wheel carrier.")
        return {"F": "Bolt axis of the A-arm's front chassis pivot, midway between the lugs.",
                "R": "Bolt axis of the A-arm's rear chassis pivot, midway between the lugs.",
                "O": "Centre of the A-arm's ball joint on the wheel carrier."}.get(key[2], "")
    return ""


@dataclass(frozen=True)
class PointRow:
    """One row of a corner sheet: the key, its plain name, where to measure it and its family (pictures)."""

    key: str
    name: str
    where: str
    meaning: str = ""
    family: str = ""


def corner_keys(opts: AxleOptions) -> list[str]:
    """The rows of a corner sheet: every point of the topology (the double wishbone: all 17, whatever the options, so
    a changed Setup choice finds its rows)."""
    if opts.topology == "double_wishbone":
        return list(DW_KEYS)
    from suspkin.model.hardpoints import point_names
    return list(point_names(parsed(opts)))


def corner_rows(opts: AxleOptions) -> list[PointRow]:
    """The rows of one corner sheet."""
    from suspkin.model.hardpoints import point_names
    meaning = dict(point_names(parsed(opts)))
    fam = {"LF": "lower", "LR": "lower", "LBJ": "lower", "UF": "upper", "UR": "upper", "UBJ": "upper",
           "TRO": "tierod", "TRI": "tierod", "WC": "wheel", "SP": "wheel", "CP": "wheel"}
    return [PointRow(k, plain_name(k, opts), where_to_measure(k, opts), meaning.get(k, ""), fam.get(k, "rod"))
            for k in corner_keys(opts)]


def needed(key: str, opts: AxleOptions) -> str:
    """'yes', 'optional' or 'no': whether the loader needs the point for these options."""
    if opts.is_axle:
        return "yes" if key in axle_example(opts.topology)["points"] else "no"
    from suspkin.model.hardpoints import required_points
    if key == "CP":
        return "optional"
    return "yes" if key in required_points(parsed(opts)) else "no"


def axle_rows(opts: AxleOptions) -> list[PointRow]:
    """The rows of an axle sheet (an axle topology): the example's points, named from its locators and springs."""
    ex = axle_example(opts.topology)
    top = ex["topology"]
    names: dict[str, tuple[str, str]] = {}
    for loc in top.get("locators") or []:
        nm = str(loc.get("name") or loc.get("type")).replace("_", " ")
        typ = loc.get("type")
        if typ in ("link", "panhard"):
            label = nm if typ == "link" else "Panhard rod"
            names[str(loc["chassis"])] = (f"{label[0].upper() + label[1:]} link, chassis end",
                                          "Centre of the link's rod end or bush on the chassis.")
            names[str(loc["axle"])] = (f"{label[0].upper() + label[1:]} link, axle end",
                                       "Centre of the link's rod end or bush on the axle.")
    for s in top.get("springs") or []:
        side = {"L": "Left", "R": "Right"}.get(str(s.get("name")), str(s.get("name")))
        names[str(s["axle"])] = (f"{side} spring, axle seat", "Centre of the spring's (damper's) eye on the axle.")
        names[str(s["chassis"])] = (f"{side} spring, chassis seat", "Centre of the spring's (damper's) eye on the "
                                                                    "chassis.")
    for k, nm in (("bush_left", "Left trailing-arm bush"), ("bush_right", "Right trailing-arm bush")):
        if top.get(k):
            names[str(top[k])] = (nm, "Centre of the arm's chassis bush, on its axis.")
    if top.get("shear_centre"):
        names[str(top["shear_centre"])] = ("Beam shear centre", "The cross beam's shear centre in the plane of the "
                                                                "bushes (for a symmetric section: on the centreline).")
    for side, word in (("L", "Left"), ("R", "Right")):
        names[f"WC_{side}"] = (f"{word} wheel centre", _WHERE_DW["WC"])
        names[f"SP_{side}"] = (f"{word} spin axis point", _WHERE_DW["SP"])
    return [PointRow(k, names.get(k, (k, ""))[0], names.get(k, (k, ""))[1]) for k in ex["points"]]


def link_rows(opts: AxleOptions) -> list[tuple[str, str, str, float, float]]:
    """(i, j, name, low mm, high mm) of every link whose length the Checks sheet shows (the double wishbone's with a
    rod and a damper, so that a changed Setup choice finds its rows)."""
    if opts.is_axle:
        return []
    from suspkin.model.hardpoints import link_pairs
    if opts.topology == "double_wishbone":
        steer = "toe link" if opts.steering == "fixed_toe_link" else "tie rod"
        rod = "pull rod" if opts.rod == "pullrod" else "pushrod" if opts.rod == "pushrod" else "push or pull rod"
        R = LINK_RANGES_MM
        return [("LF", "LBJ", "Lower wishbone, front leg", *R["wishbone"]),
                ("LR", "LBJ", "Lower wishbone, rear leg", *R["wishbone"]),
                ("UF", "UBJ", "Upper wishbone, front leg", *R["wishbone"]),
                ("UR", "UBJ", "Upper wishbone, rear leg", *R["wishbone"]),
                ("LBJ", "UBJ", "Upright, ball joint to ball joint", *R["upright"]),
                ("TRO", "TRI", steer[0].upper() + steer[1:], *R["steer"]),
                ("PO", "PI", rod[0].upper() + rod[1:], *R["rod"]),
                ("RD", "DC", "Damper, eye to eye", *R["damper"]),
                ("WC", "SP", "Spin axis, wheel centre to spin axis point", *R["spin"])]
    lo, hi = default_link_range_mm()
    out = []
    for i, j, what in link_pairs(parsed(opts)):
        if "axis" in what and "spin" not in what:
            continue
        rng = LINK_RANGES_MM["spin"] if (i, j) == ("WC", "SP") else (lo, hi)
        out.append((i, j, what[0].upper() + what[1:], *rng))
    if opts.damper in ("none",) and not any(i == "RD" for i, *_ in out):
        out.append(("RD", "DC", "Damper, eye to eye", *LINK_RANGES_MM["damper"]))
    return out


# ------------------------------------------------------------------------------------------------ Setup items
@dataclass(frozen=True)
class SetupItem:
    """One Setup row: ``key`` (the importer reads it by this, column E), the label, its kind ('text', 'number',
    'choice', 'code', 'display'), the unit ('@units' for the chosen length unit), the reason, the default, the
    choices (labels) and whether it is required."""

    key: str
    label: str
    kind: str
    unit: str = ""
    why: str = ""
    default: Any = None
    choices: tuple[str, ...] = ()
    required: bool = False
    section: str = ""
    axle: str | None = None
    extra: dict[str, Any] = field(default_factory=dict)


def car_data_items() -> list[SetupItem]:
    """The Car data form's fields (``server.cardata.FIELDS``), one row each (a bump and rebound pair: two rows)."""
    from suspkin.server.cardata import FIELDS, field_id
    out = []
    for key, axle, label, unit, kind, why in FIELDS:
        fid = field_id(key, axle)
        if kind == "pair":
            for end in ("bump", "rebound"):
                out.append(SetupItem(f"car.{fid}.{end}", f"{label.split(' (')[0]}, {end}", "number", unit, why,
                                     section="Car data", axle=axle, extra={"field": fid, "pair": end}))
        elif kind.startswith("choice:"):
            out.append(SetupItem(f"car.{fid}", label, "choice", unit, why, choices=tuple(kind.split(":")[1].split(",")),
                                 section="Car data", axle=axle, extra={"field": fid}))
        else:
            out.append(SetupItem(f"car.{fid}", label, "number", unit, why, section="Car data", axle=axle,
                                 extra={"field": fid}))
    return out


def setup_items(front: AxleOptions, rear: AxleOptions, units: str = "mm", forward: str = "+X", up: str = "+Z",
                mirror: bool = True) -> list[SetupItem]:
    """Every Setup row, in order, with its section."""
    items = [
        SetupItem("car_name", "Car name", "text", "", "Names the project and the hardpoint files.", "", required=True,
                  section="Car"),
        SetupItem("category", "Vehicle category", "choice", "",
                  "The checker's thresholds and the load cases' grip. Blank: the checker uses fs and says so.",
                  None, CATEGORY_CHOICES, section="Car"),
        SetupItem("units", "Units of every coordinate", "choice", "",
                  "X, Y, Z, the origin and the loaded radius are all in this unit.", units, UNIT_CHOICES, True,
                  "Units and frame"),
        SetupItem("forward", "CAD axis pointing forward", "choice", "",
                  "The axis of your CAD model that points to the front of the car.", forward, AXIS_CODES, True,
                  "Units and frame"),
        SetupItem("up", "CAD axis pointing up", "choice", "", "The axis of your CAD model that points up.", up,
                  AXIS_CODES, True, "Units and frame"),
        SetupItem("axes_x", "Your CAD X axis points", "display", "", "From the two axes above.",
                  section="Units and frame"),
        SetupItem("axes_y", "Your CAD Y axis points", "display", "", "", section="Units and frame"),
        SetupItem("axes_z", "Your CAD Z axis points", "display", "", "", section="Units and frame"),
        SetupItem("origin_text", "Where your CAD origin is", "text", "",
                  "In words, kept in the hardpoint files (for example: front axle line, centreline, ground).",
                  "ground, car centreline, front axle line", required=True, section="Units and frame"),
        SetupItem("origin_x", "suspkin's origin in your CAD: X", "number", "@units",
                  "suspkin's origin is on the ground, on the car's centreline, on the front axle line. Type where "
                  "that is in your CAD coordinates; 0, 0, 0 when your CAD origin is already there.", 0.0, required=True,
                  section="Units and frame"),
        SetupItem("origin_y", "suspkin's origin in your CAD: Y", "number", "@units", "", 0.0, required=True,
                  section="Units and frame"),
        SetupItem("origin_z", "suspkin's origin in your CAD: Z", "number", "@units", "", 0.0, required=True,
                  section="Units and frame"),
        SetupItem("mirror", "Right side: mirror the left", "choice", "",
                  "Yes: the right corners are the mirror image of the left ones and their sheets are not needed. "
                  "No: fill FR and RR too (an asymmetric car).", "Yes" if mirror else "No", YES_NO, True, "Sides"),
    ]
    for axle, o in (("front", front), ("rear", rear)):
        A = axle.capitalize()
        sec = f"{A} axle"
        items.append(SetupItem(f"{axle}.topology", f"{A} suspension", "display", "",
                               "Fixed when the workbook is made (make a new workbook for another type).",
                               TOPOLOGY_TITLE[o.topology], section=sec, axle=axle))
        if o.topology == "double_wishbone":
            items += [
                SetupItem(f"{axle}.rod", f"{A} push or pull rod", "choice", "",
                          "A rod drives a rocker that works the damper; none: the damper acts directly.",
                          _label(ROD_CHOICES, o.rod), tuple(lab for lab, _ in ROD_CHOICES), True, sec, axle),
                SetupItem(f"{axle}.rod_attach", f"{A} rod attaches to", "choice", "",
                          "The body that carries the rod's outer end (ignored without a rod).",
                          _label(ROD_ATTACH_CHOICES, o.rod_attach or "lower_wishbone"),
                          tuple(lab for lab, _ in ROD_ATTACH_CHOICES), True, sec, axle),
                SetupItem(f"{axle}.damper", f"{A} damper attaches to", "choice", "",
                          "The body that carries the damper's moving end (the rocker needs a rod).",
                          _label(DAMPER_CHOICES, o.damper), tuple(lab for lab, _ in DAMPER_CHOICES), True, sec, axle),
            ]
        elif o.topology in OTHER_DAMPER_CHOICES:
            ch = OTHER_DAMPER_CHOICES[o.topology]
            items.append(SetupItem(f"{axle}.damper", f"{A} damper", "choice", "", "Where the spring and damper act.",
                                   _label(ch, o.damper), tuple(lab for lab, _ in ch), True, sec, axle))
        if o.topology in ("double_wishbone", "macpherson", "multilink"):
            items.append(SetupItem(f"{axle}.steering", f"{A} steering", "choice", "",
                                   "A rack steers the wheels; a toe link is fixed to the chassis (no steering).",
                                   STEERING_LABEL[o.steering], tuple(lab for lab, _ in STEERING_CHOICES), True, sec,
                                   axle))
        items.append(SetupItem(f"{axle}.loaded_radius", f"{A} loaded tyre radius", "number", "@units",
                               "Wheel centre to the ground at ride height: places the ground under the wheel. Not "
                               "needed when the contact patch (CP) is given.", None, section=sec, axle=axle))
        if axle == "front" and o.steering == "rack" and not o.is_axle:
            items.append(SetupItem("front.max_rack_travel_mm", "Front rack travel each way", "number", "mm",
                                   "Sets the steering range of the steer sweeps and the checker.", None, section=sec,
                                   axle=axle))
    items += car_data_items()
    return items


def _label(choices: tuple[tuple[str, str], ...], value: str) -> str:
    return next((lab for lab, v in choices if v == value), choices[0][0])


def value_of(choices: tuple[tuple[str, str], ...], label: Any) -> str | None:
    """The topology value of a dropdown label (case and spaces forgiven), None when it is not one of them."""
    s = " ".join(str(label or "").split()).lower()
    for lab, v in choices:
        if s in (lab.lower(), v.lower()):
            return v
    return None


def choices_for(item: SetupItem) -> tuple[tuple[str, str], ...]:
    """The (label, value) pairs of a choice row."""
    k = item.key.split(".")[-1]
    if k == "rod":
        return ROD_CHOICES
    if k == "rod_attach":
        return ROD_ATTACH_CHOICES
    if k == "steering":
        return STEERING_CHOICES
    if k == "damper":
        return tuple((lab, value_of(DAMPER_CHOICES + sum(OTHER_DAMPER_CHOICES.values(), ()), lab) or lab)
                     for lab in item.choices)
    return tuple((c, c) for c in item.choices)


def axes_words(forward: str, up: str) -> dict[str, str] | None:
    """What each CAD axis is on the car ({'X': 'to the car's left', ...}), None for codes that do not make a frame."""
    import numpy as np

    from suspkin.model.frames import rotation_from_axes
    try:
        R = rotation_from_axes(forward, up)
    except ValueError:
        return None
    words = {(0, 1): "forward", (0, -1): "rearward", (1, 1): "to the car's left", (1, -1): "to the car's right",
             (2, 1): "up", (2, -1): "down"}
    out = {}
    for i, ax in enumerate("XYZ"):
        col = R[:, i]
        j = int(np.argmax(np.abs(col)))
        out[ax] = words[(j, 1 if col[j] > 0 else -1)]
    return out


def frame_table() -> list[tuple[str, str, list[float], dict[str, str]]]:
    """Every valid (forward, up) pair of axis codes with its rotation R (rows: x, y, z of ISO 8855 in CAD components)
    and the words of each CAD axis: the Lists sheet's frame table."""
    from suspkin.model.frames import rotation_from_axes
    out = []
    for f in AXIS_CODES:
        for u in AXIS_CODES:
            if f[1] == u[1]:
                continue
            R = rotation_from_axes(f, u)
            out.append((f, u, [float(v) + 0.0 for v in R.reshape(-1)], axes_words(f, u) or {}))
    return out


def options_meta(o: AxleOptions) -> dict[str, Any]:
    """The generation record of an axle (Lists sheet): what the pictures and rows were made for."""
    return {"topology": o.topology, "rod": o.rod, "rod_attach": o.rod_attach, "damper": o.damper,
            "steering": o.steering, "variant": o.variant}


def options_from_meta(m: Mapping[str, Any]) -> AxleOptions:
    """``options_meta`` read back."""
    return AxleOptions(str(m.get("topology") or "double_wishbone"), str(m.get("rod") or "none"),
                       m.get("rod_attach") or None, str(m.get("damper") or "none"),
                       str(m.get("steering") or "fixed_toe_link"), m.get("variant") or None)


__all__ = ["SCHEMA", "LISTS_SHEET", "CORNERS", "AXLES", "AxleOptions", "PointRow", "SetupItem", "LAYOUTS",
           "LAYOUT_LABEL", "PLAIN_NAMES", "DW_KEYS", "corner_rows", "axle_rows", "needed", "link_rows", "setup_items",
           "plain_name", "where_to_measure", "options_from_layout", "default_options", "axes_words", "frame_table"]
