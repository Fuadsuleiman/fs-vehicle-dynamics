"""Project Chrono::Vehicle suspension templates -> suspkin (cross-tool verification adapter).

Source: https://github.com/projectchrono/chrono, ``data/vehicle/generic/suspension/*.json`` and
``data/vehicle/generic/vehicle/Vehicle_*.json`` (BSD-3-Clause; copies with the licence in ``validation/chrono/data``).

Frames and units
----------------
Chrono's vehicle frame is ISO-like: x forward, y left, z up, SI (m). Template points are given for the **left**
side in the suspension subsystem frame; the vehicle JSON places that frame at "Suspension Location" (no rotation
for these templates). suspkin's internal frame is ISO 8855 in mm on the left-wheel template (s01), so the mapping is

    p_suspkin[mm] = 1000 * (p_chrono_template[m] + suspension_location[m])

with no axis change and no mirroring. The right side is Chrono's y -> -y mirror, which is suspkin's own s01 side
rule, so only the left template is converted.

Wheel and spindle
-----------------
WC = "Spindle"/"COM" (Chrono's SPINDLE point). Chrono's spindle spin axis is the spindle frame's y axis rotated by
the template's "Camber Angle (deg)" and "Toe Angle (deg)". Every template used here has both angles 0, so the spin
axis is +y; SP = WC - 100 mm along y (any second spin-axis point serves, s01). Non-zero angles are rejected rather
than converted with a sign this module cannot verify without a Chrono build. Chrono's wheel radius lives in the
tyre file, not the suspension file, so the loaded radius is an input here (default 300 mm, assumed): it only
moves the contact point, which none of the compared channels (camber, toe, spindle position, track change at the
wheel centre) uses.

Point maps (Chrono name -> suspkin name)
---------------------------------------
- DoubleWishbone -> ``double_wishbone``, rack, ``rod: none``, damper on the lower wishbone:
  LCA front/back/upright -> LF/LR/LBJ, UCA front/back/upright -> UF/UR/UBJ, Tierod chassis/upright -> TRI/TRO,
  Shock chassis/arm -> DC/RD.
- MacPhersonStrut -> ``macpherson``, rack, strut: Control Arm -> LF/LR/LBJ, Shock chassis -> ST (strut top),
  Shock upright -> SL (second strut-axis point), Tierod -> TRI/TRO. Chrono's strut is a universal joint at the top
  plus a cylindrical joint along SHOCK_C - SHOCK_U, which is suspkin's strut model (TOPOLOGIES.md).
- MultiLink -> ``multilink`` (layout custom, rack): Upper Arm (A-arm, revolute) -> A1F/A1R/A1O, Lateral ->
  L1I/L1O, Trailing Link -> L2I/L2O, Tierod -> TRI/TRO. Chrono connects the lateral and trailing links by a
  universal joint at the chassis and a spherical joint at the upright: kinematically one distance constraint each
  (the universal only stops the idle spin). Chrono's spring sits on the trailing link, which suspkin cannot carry
  (a damper sits on the carrier or an A-arm), so no damper is mapped; the compared channels do not need it.
- SemiTrailingArm -> ``semi_trailing_arm``: Chassis Outer/Inner -> P1/P2 (the revolute axis), Spindle COM -> WC.
- SolidAxle -> ``suspkin.axle/1`` solid axle: Lower Link and Upper Link (axle/chassis, left; right mirrored) and
  the Trackbar (one rod, given as is, not mirrored). Chrono connects each link by a universal joint (chassis) and a
  spherical joint (axle): one distance constraint each, so four links + track bar = 5 constraints on the rigid axle
  and a Grübler mobility of 1. suspkin's solid axle needs exactly 4 (heave and roll) and rejects the full set; see
  ``solid_axle_doc(include_trackbar=...)`` and the tests. The steered knuckles (kingpin, tie rod, drag link, bell
  crank) are held locked to the axle (rack at centre), as in a heave test.

Nothing here executes or imports downloaded content: ``read_json`` parses text only.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np

DATA = Path(__file__).resolve().parent / "chrono" / "data"
SP_OFFSET_MM = 100.0
DEFAULT_LOADED_RADIUS_MM = 300.0


# ------------------------------------------------------------------------------------------------ reading

def strip_json_comments(text: str) -> str:
    """Remove ``//`` line comments and trailing commas outside string literals (Chrono's JSON dialect)."""
    out: list[str] = []
    i, n, in_str = 0, len(text), False
    while i < n:
        ch = text[i]
        if in_str:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(text[i + 1])
                i += 2
                continue
            if ch == '"':
                in_str = False
            i += 1
            continue
        if ch == '"':
            in_str = True
            out.append(ch)
        elif ch == "/" and i + 1 < n and text[i + 1] == "/":
            while i < n and text[i] != "\n":
                i += 1
            continue
        elif ch == ",":
            j = i + 1
            while j < n and text[j] in " \t\r\n":
                j += 1
            if j < n and text[j] in "}]":
                i += 1
                continue
            out.append(ch)
        else:
            out.append(ch)
        i += 1
    return "".join(out)


def read_json(path: str | Path) -> dict[str, Any]:
    """Parse a Chrono JSON file (comments and trailing commas allowed). Text parsing only."""
    return json.loads(strip_json_comments(Path(path).read_text()))


def suspension_location(vehicle: Mapping[str, Any], suspension_file: str, axle: int | None = None) -> np.ndarray:
    """"Suspension Location" (m) of the axle whose "Suspension Input File" ends with ``suspension_file``; the first
    match unless ``axle`` (index into "Axles") is given."""
    axles = vehicle["Axles"]
    idx = [i for i, a in enumerate(axles) if str(a.get("Suspension Input File", "")).endswith(suspension_file)]
    if not idx:
        raise KeyError(f"{suspension_file} is not used by this vehicle")
    i = idx[0] if axle is None else axle
    if i not in idx:
        raise KeyError(f"axle {axle} does not use {suspension_file}")
    return np.asarray(axles[i]["Suspension Location"], float)


# ------------------------------------------------------------------------------------------------ helpers

def _mm(p: Any, loc: np.ndarray) -> list[float]:
    """Chrono template point (m) + location (m) -> suspkin ISO 8855 mm, rounded to 1e-9 mm."""
    return [round(1000.0 * (float(a) + float(b)), 9) for a, b in zip(p, loc)]


def _check_angles(doc: Mapping[str, Any]) -> None:
    for key in ("Camber Angle (deg)", "Toe Angle (deg)"):
        if float(doc.get(key, 0.0)) != 0.0:
            raise ValueError(f"{doc.get('Name')}: {key} = {doc[key]} is not supported (spin-axis sign not verified "
                             "without a Chrono build); only zero static angles are converted")


def _wheel(doc: Mapping[str, Any], loc: np.ndarray, R: float) -> dict[str, list[float]]:
    wc = _mm(doc["Spindle"]["COM"], loc)
    sp = [wc[0], wc[1] - SP_OFFSET_MM, wc[2]]
    return {"WC": wc, "SP": sp, "CP": [wc[0], wc[1], round(wc[2] - R, 9)]}


def _corner_doc(doc: Mapping[str, Any], topology: dict[str, Any], points: dict[str, list[float]], R: float,
                axle: str, source: str) -> dict[str, Any]:
    return {
        "schema": "suspkin.hardpoints/1",
        "name": f"Project Chrono {doc.get('Name', doc.get('Template'))} (left template)",
        "source": source,
        "axle": axle,
        "conventions": {"frame": "ISO8855", "units": "mm",
                        "origin": "Chrono vehicle frame (template + Suspension Location); not the ground plane"},
        "corners": [{"id": "FL" if axle == "front" else "RL", "side": "left", "topology": topology,
                     "points": points, "wheel": {"loaded_radius": R},
                     "provenance": {"note": "converted by validation/chrono.py; loaded radius assumed"}}],
    }


SOURCE = ("Project Chrono::Vehicle data/vehicle/generic (BSD-3-Clause), commit "
          "91f13f9321443eea9b127557126b0ab4863027e8")


# ------------------------------------------------------------------------------------------------ templates

def double_wishbone_doc(doc: Mapping[str, Any], location: Any = (0, 0, 0), loaded_radius_mm: float =
                        DEFAULT_LOADED_RADIUS_MM, axle: str = "front") -> dict[str, Any]:
    """Chrono ``DoubleWishbone`` -> suspkin ``double_wishbone`` document (module docstring for the map)."""
    _check_angles(doc)
    loc = np.asarray(location, float)
    u, lo, t, sh = doc["Upper Control Arm"], doc["Lower Control Arm"], doc["Tierod"], doc["Shock"]
    pts = {"LF": _mm(lo["Location Chassis Front"], loc), "LR": _mm(lo["Location Chassis Back"], loc),
           "LBJ": _mm(lo["Location Upright"], loc), "UF": _mm(u["Location Chassis Front"], loc),
           "UR": _mm(u["Location Chassis Back"], loc), "UBJ": _mm(u["Location Upright"], loc),
           "TRO": _mm(t["Location Upright"], loc), "TRI": _mm(t["Location Chassis"], loc),
           "RD": _mm(sh["Location Arm"], loc), "DC": _mm(sh["Location Chassis"], loc),
           **_wheel(doc, loc, loaded_radius_mm)}
    top = {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]}, "rod": "none",
           "damper": {"attach": "lower_wishbone"}}
    return _corner_doc(doc, top, pts, loaded_radius_mm, axle, SOURCE + ", DoubleWishbone.json")


def macpherson_doc(doc: Mapping[str, Any], location: Any = (0, 0, 0), loaded_radius_mm: float =
                   DEFAULT_LOADED_RADIUS_MM, axle: str = "front") -> dict[str, Any]:
    """Chrono ``MacPhersonStrut`` -> suspkin ``macpherson`` document."""
    _check_angles(doc)
    loc = np.asarray(location, float)
    ca, t, sh = doc["Control Arm"], doc["Tierod"], doc["Shock"]
    pts = {"LF": _mm(ca["Location Chassis Front"], loc), "LR": _mm(ca["Location Chassis Back"], loc),
           "LBJ": _mm(ca["Location Upright"], loc), "ST": _mm(sh["Location Chassis"], loc),
           "SL": _mm(sh["Location Upright"], loc), "TRO": _mm(t["Location Upright"], loc),
           "TRI": _mm(t["Location Chassis"], loc), **_wheel(doc, loc, loaded_radius_mm)}
    top = {"suspension": "macpherson", "steering": {"type": "rack", "axis": [0, 1, 0]}, "damper": "strut"}
    return _corner_doc(doc, top, pts, loaded_radius_mm, axle, SOURCE + ", MacPhersonStrut.json")


def multilink_doc(doc: Mapping[str, Any], location: Any = (0, 0, 0), loaded_radius_mm: float =
                  DEFAULT_LOADED_RADIUS_MM, axle: str = "rear") -> dict[str, Any]:
    """Chrono ``MultiLink`` (upper A-arm + lateral link + trailing link + tie rod) -> suspkin ``multilink``."""
    _check_angles(doc)
    loc = np.asarray(location, float)
    ua, la, tl, t = doc["Upper Arm"], doc["Lateral"], doc["Trailing Link"], doc["Tierod"]
    pts = {"A1F": _mm(ua["Location Chassis Front"], loc), "A1R": _mm(ua["Location Chassis Back"], loc),
           "A1O": _mm(ua["Location Upright"], loc), "L1I": _mm(la["Location Chassis"], loc),
           "L1O": _mm(la["Location Upright"], loc), "L2I": _mm(tl["Location Chassis"], loc),
           "L2O": _mm(tl["Location Upright"], loc), "TRO": _mm(t["Location Upright"], loc),
           "TRI": _mm(t["Location Chassis"], loc), **_wheel(doc, loc, loaded_radius_mm)}
    top = {"suspension": "multilink", "layout": "custom", "links": ["L1", "L2"], "arms": ["A1"],
           "steering": {"type": "rack", "axis": [0, 1, 0]}, "damper": "none"}
    return _corner_doc(doc, top, pts, loaded_radius_mm, axle, SOURCE + ", MultiLink.json")


def semi_trailing_arm_doc(doc: Mapping[str, Any], location: Any = (0, 0, 0), loaded_radius_mm: float =
                          DEFAULT_LOADED_RADIUS_MM, axle: str = "rear") -> dict[str, Any]:
    """Chrono ``SemiTrailingArm`` -> suspkin ``semi_trailing_arm``."""
    _check_angles(doc)
    loc = np.asarray(location, float)
    ta = doc["Trailing Arm"]
    pts = {"P1": _mm(ta["Location Chassis Outer"], loc), "P2": _mm(ta["Location Chassis Inner"], loc),
           **_wheel(doc, loc, loaded_radius_mm)}
    top = {"suspension": "semi_trailing_arm", "variant": "semi_trailing", "damper": "none"}
    return _corner_doc(doc, top, pts, loaded_radius_mm, axle, SOURCE + ", SemiTrailingArm.json")


def solid_axle_doc(doc: Mapping[str, Any], location: Any = (0, 0, 0), loaded_radius_mm: float =
                   DEFAULT_LOADED_RADIUS_MM, include_trackbar: bool = True, axle: str = "front") -> dict[str, Any]:
    """Chrono ``SolidAxle`` -> ``suspkin.axle/1``. With ``include_trackbar`` (Chrono's full locator set: four links
    + track bar) suspkin rejects the document (5 constraints, 4 needed); without it the four links alone are a
    valid two-freedom axle."""
    _check_angles(doc)
    loc = np.asarray(location, float)
    lo, up, tb, sp = doc["Lower Link"], doc["Upper Link"], doc["Trackbar"], doc["Spring"]
    w = _wheel(doc, loc, loaded_radius_mm)
    pts = {"LLA_L": _mm(lo["Location Axle"], loc), "LLC_L": _mm(lo["Location Chassis"], loc),
           "ULA_L": _mm(up["Location Axle"], loc), "ULC_L": _mm(up["Location Chassis"], loc),
           "SS_L": _mm(sp["Location Axle"], loc), "SC_L": _mm(sp["Location Chassis"], loc),
           "WC_L": w["WC"], "SP_L": w["SP"]}
    locs = [{"type": "link", "name": "lower_left", "chassis": "LLC_L", "axle": "LLA_L"},
            {"type": "link", "name": "lower_right", "chassis": "LLC_R", "axle": "LLA_R"},
            {"type": "link", "name": "upper_left", "chassis": "ULC_L", "axle": "ULA_L"},
            {"type": "link", "name": "upper_right", "chassis": "ULC_R", "axle": "ULA_R"}]
    if include_trackbar:
        pts["TBA"], pts["TBC"] = _mm(tb["Location Axle"], loc), _mm(tb["Location Chassis"], loc)
        locs.append({"type": "panhard", "name": "trackbar", "chassis": "TBC", "axle": "TBA"})
    return {"schema": "suspkin.axle/1", "name": f"Project Chrono {doc.get('Name')}", "axle": axle,
            "source": SOURCE + ", SolidAxle.json",
            "conventions": {"frame": "ISO8855", "units": "mm", "origin": "Chrono vehicle frame"},
            "symmetric": True,
            "topology": {"suspension": "solid_axle", "locators": locs,
                         "springs": [{"name": "L", "axle": "SS_L", "chassis": "SC_L"},
                                     {"name": "R", "axle": "SS_R", "chassis": "SC_R"}]},
            "points": pts, "wheel": {"loaded_radius": loaded_radius_mm}}


CONVERTERS = {"DoubleWishbone": double_wishbone_doc, "MacPhersonStrut": macpherson_doc, "MultiLink": multilink_doc,
              "SemiTrailingArm": semi_trailing_arm_doc, "SolidAxle": solid_axle_doc}

#: template -> (suspension JSON, vehicle JSON, axle index in the vehicle, suspkin axle name)
CASES = {
    "DoubleWishbone": ("DoubleWishbone.json", "Vehicle_DoubleWishbones.json", 1, "rear"),
    "MacPhersonStrut": ("MacPhersonStrut.json", "Vehicle_MacPhersonStruts.json", 0, "front"),
    "MultiLink": ("MultiLink.json", "Vehicle_MultiLinks.json", 0, "front"),
    "SemiTrailingArm": ("SemiTrailingArm.json", "Vehicle_SemiTrailingArm.json", 1, "rear"),
    "SolidAxle": ("SolidAxle.json", "Vehicle_SolidAxles.json", 0, "front"),
}


def load_case(template: str, data_dir: str | Path = DATA, **kw: Any) -> dict[str, Any]:
    """The suspkin document of one Chrono generic template placed by its vehicle JSON."""
    susp, veh, ax, name = CASES[template]
    d = Path(data_dir)
    doc = read_json(d / "suspension" / susp)
    if doc.get("Template") != template:
        raise ValueError(f"{susp}: template {doc.get('Template')!r}, expected {template!r}")
    loc = suspension_location(read_json(d / "vehicle" / veh), susp, ax)
    return CONVERTERS[template](doc, loc, axle=name if template != "SolidAxle" else "front", **kw)


# ------------------------------------------------------------------------------------------------ independent data

def chrono_link_lengths(doc: Mapping[str, Any]) -> dict[str, float]:
    """Rigid link lengths (mm) straight from the Chrono JSON, without suspkin: the distances every faithful
    conversion must keep. Keys are suspkin point pairs."""
    def d(a: Any, b: Any) -> float:
        return 1000.0 * float(np.linalg.norm(np.asarray(a, float) - np.asarray(b, float)))
    t = doc["Template"]
    sp = doc["Spindle"]["COM"]
    if t == "DoubleWishbone":
        u, lo, tr = doc["Upper Control Arm"], doc["Lower Control Arm"], doc["Tierod"]
        return {"LF-LBJ": d(lo["Location Chassis Front"], lo["Location Upright"]),
                "LR-LBJ": d(lo["Location Chassis Back"], lo["Location Upright"]),
                "UF-UBJ": d(u["Location Chassis Front"], u["Location Upright"]),
                "UR-UBJ": d(u["Location Chassis Back"], u["Location Upright"]),
                "TRI-TRO": d(tr["Location Chassis"], tr["Location Upright"]),
                "LBJ-UBJ": d(lo["Location Upright"], u["Location Upright"]),
                "LBJ-TRO": d(lo["Location Upright"], tr["Location Upright"]),
                "UBJ-TRO": d(u["Location Upright"], tr["Location Upright"]),
                "LBJ-WC": d(lo["Location Upright"], sp), "UBJ-WC": d(u["Location Upright"], sp)}
    if t == "MacPhersonStrut":
        ca, tr, sh = doc["Control Arm"], doc["Tierod"], doc["Shock"]
        return {"LF-LBJ": d(ca["Location Chassis Front"], ca["Location Upright"]),
                "LR-LBJ": d(ca["Location Chassis Back"], ca["Location Upright"]),
                "TRI-TRO": d(tr["Location Chassis"], tr["Location Upright"]),
                "LBJ-SL": d(ca["Location Upright"], sh["Location Upright"]),
                "LBJ-TRO": d(ca["Location Upright"], tr["Location Upright"]),
                "SL-TRO": d(sh["Location Upright"], tr["Location Upright"]),
                "LBJ-WC": d(ca["Location Upright"], sp)}
    if t == "MultiLink":
        ua, la, tl, tr = doc["Upper Arm"], doc["Lateral"], doc["Trailing Link"], doc["Tierod"]
        return {"A1F-A1O": d(ua["Location Chassis Front"], ua["Location Upright"]),
                "A1R-A1O": d(ua["Location Chassis Back"], ua["Location Upright"]),
                "L1I-L1O": d(la["Location Chassis"], la["Location Upright"]),
                "L2I-L2O": d(tl["Location Chassis"], tl["Location Upright"]),
                "TRI-TRO": d(tr["Location Chassis"], tr["Location Upright"]),
                "A1O-L1O": d(ua["Location Upright"], la["Location Upright"]),
                "A1O-L2O": d(ua["Location Upright"], tl["Location Upright"]),
                "L1O-TRO": d(la["Location Upright"], tr["Location Upright"]),
                "A1O-WC": d(ua["Location Upright"], sp)}
    if t == "SemiTrailingArm":
        ta = doc["Trailing Arm"]
        return {"P1-WC": d(ta["Location Chassis Outer"], sp), "P2-WC": d(ta["Location Chassis Inner"], sp),
                "P1-P2": d(ta["Location Chassis Outer"], ta["Location Chassis Inner"])}
    if t == "SolidAxle":
        lo, up = doc["Lower Link"], doc["Upper Link"]
        tb = doc["Trackbar"]
        return {"LLC_L-LLA_L": d(lo["Location Chassis"], lo["Location Axle"]),
                "ULC_L-ULA_L": d(up["Location Chassis"], up["Location Axle"]),
                "TBC-TBA": d(tb["Location Chassis"], tb["Location Axle"])}
    raise KeyError(t)


def rigid_axle_locator_rank(doc: Mapping[str, Any]) -> tuple[int, np.ndarray]:
    """Rank of the 5 x 6 screw Jacobian of Chrono's solid-axle locators (four links + track bar, each one distance
    constraint) acting on the rigid axle's twist at design, computed from the JSON alone (no suspkin code). Row i
    is [l_i, a_i x l_i] with l_i the unit link direction and a_i its axle end; mobility = 6 - rank. Returns (rank,
    singular values)."""
    lo, up, tb = doc["Lower Link"], doc["Upper Link"], doc["Trackbar"]
    rows = []
    def row(a: Any, c: Any) -> list[float]:
        a, c = np.asarray(a, float), np.asarray(c, float)
        l = (a - c) / np.linalg.norm(a - c)
        return list(l) + list(np.cross(a, l))
    m = np.array([1.0, -1.0, 1.0])
    for link in (lo, up):
        rows.append(row(link["Location Axle"], link["Location Chassis"]))
        rows.append(row(m * np.asarray(link["Location Axle"]), m * np.asarray(link["Location Chassis"])))
    rows.append(row(tb["Location Axle"], tb["Location Chassis"]))
    J = np.array(rows)
    s = np.linalg.svd(J, compute_uv=False)
    return int(np.sum(s > 1e-9 * s[0])), s


# ------------------------------------------------------------------------------------------------ post-processing

def spindle_angles(spin_axis: Any) -> tuple[float, float]:
    """(camber_deg, toe_deg) of a left wheel from its outward unit spin axis, with suspkin's s02 definitions
    (camber negative = top inboard; toe-in positive). Used on both sides of a comparison: on Chrono's spindle y axis
    (from its rotation) and on suspkin's SP - WC, so both tools are post-processed identically (s11 precondition)."""
    a = np.asarray(spin_axis, float)
    a = a / np.linalg.norm(a)
    camber = math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])))
    toe = math.degrees(math.atan2(a[0], a[1]))
    return camber, toe


def quaternion_y_axis(e0: float, e1: float, e2: float, e3: float) -> np.ndarray:
    """Second column of the rotation matrix of a unit quaternion (Chrono's order e0 = w): the spindle's y axis."""
    return np.array([2 * (e1 * e2 - e0 * e3), e0 * e0 - e1 * e1 + e2 * e2 - e3 * e3, 2 * (e2 * e3 + e0 * e1)])


#: channels in the stored Chrono reference CSVs and in the suspkin comparison
CURVE_COLUMNS = ("travel_mm", "rack_mm", "wc_x_mm", "wc_y_mm", "wc_z_mm", "camber_deg", "toe_deg")


def suspkin_curve(hardpoints_doc: Mapping[str, Any], travel_mm: Any, rack_mm: float = 0.0) -> dict[str, np.ndarray]:
    """suspkin's spindle position, camber and toe over wheel-centre travel (mm from design) at a rack travel, in the
    columns of the Chrono reference CSVs. Each pose is solved from the previous one (continuation by travel)."""
    from suspkin.model import build_corner, load_hardpoints_dict
    from suspkin.outputs.pose import solve_pose

    hf = load_hardpoints_dict(copy.deepcopy(dict(hardpoints_doc)))
    m = build_corner(next(iter(hf.corners.values())))
    out = {k: [] for k in CURVE_COLUMNS}
    q = None
    kw = {"rack_travel": rack_mm} if "rack_travel" in m.drivers else {}
    for z in np.asarray(travel_mm, float):
        p = solve_pose(m, q, wheel_centre_z=float(z), **kw) if q is not None else \
            solve_pose(m, wheel_centre_z=float(z), **kw)
        if not p.ok:
            for k in CURVE_COLUMNS:
                out[k].append(math.nan)
            continue
        q = p.q
        X = m.system.state(p.q)
        wc = X.pt("WC")
        cam, toe = spindle_angles(m.spin_sign * (X.pt("SP") - wc))
        for k, v in zip(CURVE_COLUMNS, (z, rack_mm, *wc, cam, toe)):
            out[k].append(float(v))
    return {k: np.asarray(v) for k, v in out.items()}
