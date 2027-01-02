"""A placeholder CAD assembly built from a car's hardpoints (optional ``OCP``), for demonstrations and tests of the
desktop app's CAD parts: tubes for the wishbones, tie rods and pushrods, a block upright, a rocker plate, a rim
with spokes, a damper body and a tube chassis through the inboard pickups. Every part is a solid in the ISO 8855
body frame (mm) with an identity placement; right corners are the mirror of the left template.

``python -m suspkin.cad.demo front.yaml rear.yaml out.step`` writes one; with ``--realistic`` (``realistic_car``) every
member is built from parts as a team's assembly is, for the STEP import tests."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.cad.step import Node, write_step


def _pnt(p: Sequence[float]) -> Any:
    from OCP.gp import gp_Pnt
    return gp_Pnt(*map(float, p))


def _dir(d: Sequence[float]) -> Any:
    from OCP.gp import gp_Dir
    return gp_Dir(*map(float, d))


def tube(a: Sequence[float], b: Sequence[float], r: float) -> Any:
    """A solid cylinder of radius r from a to b."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2
    a, b = np.asarray(a, float), np.asarray(b, float)
    L = float(np.linalg.norm(b - a))
    return BRepPrimAPI_MakeCylinder(gp_Ax2(_pnt(a), _dir((b - a) / L)), float(r), L).Shape()


def fuse(shapes: list[Any]) -> Any:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    s = shapes[0]
    for t in shapes[1:]:
        s = BRepAlgoAPI_Fuse(s, t).Shape()
    return s


def plate(pts: Sequence[Sequence[float]], thickness: float) -> Any:
    """A flat plate through three or more coplanar points, ``thickness`` thick, centred on their plane."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Vec
    P = np.asarray(pts, float)
    n = np.cross(P[1] - P[0], P[2] - P[0])
    n = n / np.linalg.norm(n)
    poly = BRepBuilderAPI_MakePolygon()
    for p in P - 0.5 * thickness * n:
        poly.Add(_pnt(p))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(*(thickness * n))).Shape()


def rim(c: Sequence[float], axis: Sequence[float], r_out: float, width: float, spokes: int = 5) -> Any:
    """A rim: a barrel (outer radius r_out, 5 mm wall, ``width`` wide), a hub and ``spokes`` spokes, about the
    spin axis through the wheel centre c."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2
    c, a = np.asarray(c, float), np.asarray(axis, float) / np.linalg.norm(axis)
    base = c - 0.5 * width * a
    outer = BRepPrimAPI_MakeCylinder(gp_Ax2(_pnt(base), _dir(a)), r_out, width).Shape()
    inner = BRepPrimAPI_MakeCylinder(gp_Ax2(_pnt(base - a), _dir(a)), r_out - 5.0, width + 2.0).Shape()
    parts = [BRepAlgoAPI_Cut(outer, inner).Shape()]
    hub_c = c + 0.25 * width * a
    parts.append(tube(hub_c - 15 * a, hub_c + 15 * a, 45.0))
    e = np.eye(3)[int(np.argmin(np.abs(a)))]
    u = np.cross(a, e)
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    for k in range(spokes):
        t = 2 * math.pi * k / spokes
        d = math.cos(t) * u + math.sin(t) * v
        parts.append(tube(hub_c + 40 * d, hub_c + (r_out - 4.0) * d, 9.0))
    return fuse(parts)


def corner_parts(P: dict[str, np.ndarray], spin_sign: float, rim_radius: float, rim_width: float,
                 tag: str) -> list[Node]:
    """Parts of one corner from its points (body frame)."""
    out = [Node(f"lower_wishbone_{tag}", shape=fuse([tube(P["LF"], P["LBJ"], 9), tube(P["LR"], P["LBJ"], 9)])),
           Node(f"upper_wishbone_{tag}", shape=fuse([tube(P["UF"], P["UBJ"], 8), tube(P["UR"], P["UBJ"], 8)]))]
    up = [tube(P["LBJ"], P["UBJ"], 22), tube(P["TRO"], 0.5 * (P["LBJ"] + P["UBJ"]), 12),
          tube(P["WC"], P["SP"], 25)]
    out.append(Node(f"upright_{tag}", shape=fuse(up)))
    out.append(Node(f"tie_rod_{tag}", shape=tube(P["TRI"], P["TRO"], 7)))
    if "PO" in P and "PI" in P:
        out.append(Node(f"pushrod_{tag}", shape=tube(P["PO"], P["PI"], 8)))
    if all(k in P for k in ("RA1", "RA2", "PI", "RD")):
        pivot = 0.5 * (P["RA1"] + P["RA2"])
        out.append(Node(f"rocker_{tag}", shape=fuse([plate([pivot, P["PI"], P["RD"]], 8.0),
                                                      tube(P["RA1"], P["RA2"], 14)])))
    if "RD" in P and "DC" in P:
        out.append(Node(f"damper_{tag}", shape=tube(P["RD"], P["DC"], 16)))
    a = spin_sign * (P["SP"] - P["WC"])
    out.append(Node(f"rim_{tag}", shape=rim(P["WC"], a, rim_radius, rim_width)))
    return out


def synthetic_car(front: str | Path, rear: str | Path, out: str | Path) -> Path:
    """Write a placeholder STEP assembly of a car (``front`` and ``rear`` hardpoint files) to ``out``."""
    from suspkin.model.corner import build_corner
    from suspkin.model.hardpoints import load_hardpoints

    parts: list[Node] = []
    inboard: list[np.ndarray] = []
    for name, path in (("front", front), ("rear", rear)):
        hf = load_hardpoints(path)
        hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
        m = build_corner(hp)
        P = {k: np.asarray(v, float) for k, v in m.system.all_points(m.q0).items()}
        rim_r = 0.62 * float(m.loaded_radius)
        for side, sgn in (("l", 1.0), ("r", -1.0)):
            Q = {k: v * np.array([1.0, sgn, 1.0]) for k, v in P.items()}
            parts += corner_parts(Q, m.spin_sign, rim_r, 170.0, f"{name[0]}{side}")
            inboard += [Q[k] for k in ("LF", "LR", "UF", "UR", "RA1", "RA2", "DC") if k in Q]
    # chassis: a tube along each side through the pickups' mean height, cross tubes at both axles, pickup bosses
    X = np.array(inboard)
    xs, zs = X[:, 0], X[:, 2]
    y_in = float(np.min(np.abs(X[:, 1]))) - 30.0
    z_lo, z_hi = float(np.percentile(zs, 20)), float(np.percentile(zs, 80))
    ch = []
    for sgn in (1.0, -1.0):
        for z in (z_lo, z_hi):
            ch.append(tube([xs.min() - 150, sgn * y_in, z], [xs.max() + 150, sgn * y_in, z], 12))
    for x in (xs.max() + 100, xs.min() - 100):
        ch.append(tube([x, -y_in, z_lo], [x, y_in, z_lo], 12))
    parts.append(Node("chassis_frame", shape=fuse(ch)))
    root = Node("synthetic_car", children=parts)
    return write_step(out, root)




# ================================================================================================= realistic car
# A synthetic car built the way a team's CAD assembly is: every member is a set of parts (tubes, bushes, spherical
# bearings, rod ends, a machined rocker with a pivot bore and eyes, a coil-over with eye bearings, an upright with
# clevis lugs and a hub bearing bore, hub, disc, rim and tyre, chassis brackets and bolts), each hardpoint carried
# by an exact analytic feature (a bearing ball's centre, a bush's mid-plane, the rocker bore's ends, the rim's
# barrel and the tyre's torus centre). Used by the STEP import tests (suspkin.cad.pick.detect); never a real car.

#: CAD layouts the realistic car can be written in: forward and up axis codes of the STEP file
CAD_LAYOUTS = {"iso8855": ("+X", "+Z"), "creo": ("+Z", "+Y"), "solidworks": ("-Z", "+Y"), "catia": ("-X", "+Z")}


def _u(v: Sequence[float]) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _cyl(c: Sequence[float], d: Sequence[float], r: float, L: float) -> Any:
    """A solid cylinder of radius r and length L centred on c along d."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2
    d = _u(d)
    return BRepPrimAPI_MakeCylinder(gp_Ax2(_pnt(np.asarray(c, float) - 0.5 * L * d), _dir(d)), float(r),
                                    float(L)).Shape()


def _cut(a: Any, *bs: Any) -> Any:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    for b in bs:
        a = BRepAlgoAPI_Cut(a, b).Shape()
    return a


def _sleeve(c: Sequence[float], d: Sequence[float], r_in: float, r_out: float, L: float) -> Any:
    """A bush, bearing ring or housing: a tube of length L centred on c along d (bore and outer face coaxial)."""
    return _cut(_cyl(c, d, r_out, L), _cyl(c, d, r_in, L + 2.0))


def _ball(c: Sequence[float], d: Sequence[float], r: float, r_bore: float) -> Any:
    """A spherical bearing's ball: a sphere band 1.2 r wide along d (its bolt axis) with a bore."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
    s = BRepPrimAPI_MakeSphere(_pnt(c), float(r)).Shape()
    band = BRepAlgoAPI_Common(s, _cyl(c, d, 2.0 * r, 1.2 * r)).Shape()
    return _cut(band, _cyl(c, d, r_bore, 3.0 * r))


def _lugs(c: Sequence[float], d: Sequence[float], gap: float, r_bore: float, r_out: float, t: float) -> Any:
    """A clevis: two lugs with coaxial bores along d, ``gap`` apart, around c."""
    c, d = np.asarray(c, float), _u(d)
    off = 0.5 * gap + 0.5 * t
    return fuse([_sleeve(c + off * d, d, r_bore, r_out, t), _sleeve(c - off * d, d, r_bore, r_out, t)])


def _tube_between(a: Sequence[float], b: Sequence[float], r_out: float, r_in: float, trim_a: float,
                  trim_b: float) -> Any:
    """A tube on the line a-b (its axis passes exactly through both points), trimmed short of each end."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = _u(b - a)
    p, q = a + trim_a * u, b - trim_b * u
    return _sleeve(0.5 * (p + q), u, r_in, r_out, float(np.linalg.norm(q - p)))


def _rod_between(a: Sequence[float], b: Sequence[float], r: float, trim_a: float, trim_b: float) -> Any:
    """A solid rod on the line a-b, trimmed short of each end."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = _u(b - a)
    p, q = a + trim_a * u, b - trim_b * u
    return _cyl(0.5 * (p + q), u, r, float(np.linalg.norm(q - p)))


def _rod_end(c: Sequence[float], toward: Sequence[float], bolt: Sequence[float], r: float) -> Any:
    """A rod end: ball (centre c, bolt axis ``bolt``), its housing ring and a shank along c -> ``toward``."""
    c = np.asarray(c, float)
    u = _u(np.asarray(toward, float) - c)
    body = fuse([_sleeve(c, bolt, r + 0.5, r + 4.0, 0.9 * r),
                 _cyl(c + (r + 14.0) * u, u, 0.55 * r, 22.0)])
    return fuse([_ball(c, bolt, r, 0.45 * r), body])


def _bolt_dir(u: np.ndarray) -> np.ndarray:
    """A bolt axis perpendicular to a link direction u."""
    for e in (np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0])):
        v = np.cross(u, e)
        if np.linalg.norm(v) > 0.3:
            return _u(v)
    return _u(np.cross(u, [0.0, 1.0, 0.0]))  # pragma: no cover


def _torus(c: Sequence[float], d: Sequence[float], R: float, r: float) -> Any:
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeTorus
    from OCP.gp import gp_Ax2
    return BRepPrimAPI_MakeTorus(gp_Ax2(_pnt(c), _dir(_u(d))), float(R), float(r)).Shape()


def _plate3(a: Sequence[float], b: Sequence[float], c: Sequence[float], t: float, grow: float = 14.0) -> Any:
    """A plate through three points, grown outward by ``grow`` mm from their centroid."""
    P = np.asarray([a, b, c], float)
    m = P.mean(0)
    Q = [p + grow * _u(p - m) for p in P]
    return plate(Q, t)


def _filleted_tyre(c: Sequence[float], s: Sequence[float], r_in: float = 165.0, r_out: float = 257.0,
                   width: float = 180.0, fillet: Any = 25.0) -> Any:
    """A simplified tyre: a tread cylinder with filleted shoulders (two equal tori off the centre plane; two radii
    ``(a, b)``: unequal shoulders, the outboard one ``a``)."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    from OCP.GeomAbs import GeomAbs_Circle
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    sh = _sleeve(c, s, r_in, r_out, width)
    mk = BRepFilletAPI_MakeFillet(sh)
    ex = TopExp_Explorer(sh, TopAbs_EDGE)
    fa, fb = (fillet, fillet) if not isinstance(fillet, (tuple, list)) else fillet
    sv = _u(s)
    while ex.More():
        e = TopoDS.Edge_s(ex.Current()) if hasattr(TopoDS, "Edge_s") else TopoDS.Edge(ex.Current())
        cv = BRepAdaptor_Curve(e)
        if cv.GetType() == GeomAbs_Circle and abs(cv.Circle().Radius() - r_out) < 1e-6:
            loc = cv.Circle().Location()
            side = float((np.array([loc.X(), loc.Y(), loc.Z()]) - np.asarray(c, float)) @ sv)
            mk.Add(float(fa if side > 0 else fb), e)
        ex.Next()
    return mk.Shape()


#: the realistic car's construction options (``realistic_car(..., options=...)``), for the STEP import's robustness
#: tests: how a team's CAD differs from the clean synthetic car
OPTIONS = {
    "wishbone": "parts",         # parts (bushes, tubes, housing apart) | insert (each bush welded into its tube) |
                                 # welded (bushes, tubes and housing one part)
    "lug_mm": 3.0,               # chassis bracket lug thickness
    "tyre": "torus",             # torus | fillet (tread cylinder with two shoulder tori) | none (a B-spline tyre)
    "rim": True,                 # False: the rim is not analytic (left out)
    "steering_wheel": False,     # a steering wheel and its quick release in the cockpit
    "driveshafts": False,        # rear driveshafts on the spin axis, CV joints and a spool on the centreline
    "noise_mm": 0.0,             # every part placed with a random offset of this standard deviation (mates not exact)
    "noise_seed": 3,
    # how a team's real CAD differs (the STEP import's real-CAD regressions; the truth stays the exact hardpoints)
    "camber_deg": 0.0,           # every wheel's spin axis cambered (top inward for negative) ...
    "toe_deg": 0.0,              # ... and toed (toe-in positive): no wheel pair is coaxial
    "wheel_offset_mm": 0.0,      # the tyre and rim mated this far off the upright's spin axis (perpendicular to it)
    "inboard": "bush",           # bush | bearing (spherical bearings at the wishbones' inboard ends, chassis clevises)
    "rod_end_offset_mm": 0.0,    # the rod's outer rod end this far off the bolt of its clevis on the arm
    "toe_link_offset_mm": 0.0,   # the rear toe link (tube and both rod ends) this far off both its bolts
    "upright_turn_deg": None,    # {corner: deg}: the upright and wheel turned about the kingpin (LBJ to UBJ, right
                                 # hand), as a free upright with no tie rod sits in CAD
    "rod_variants": (),          # corners with overlapping alternative designs of the rod: a '_OLD' one (0.8 mm off)
                                 # and one under another name, each its own sub-assembly
    "rod_variant_name": "rod_OLD",  # the member name of the old design among them (its sub-assembly is <name>_<corner>)
    "rod_variant_offset_mm": 0.8,   # how far that design's outer rod end is from the current one's
    "concept": False,            # a 'concept' sketch part overlapping the front-left rocker
    "datum_part": False,         # an empty part holding the front-left hardpoints as datum points (no faces)
}


def corner_members(P: dict[str, np.ndarray], top: Any, tag: str, side: str, rack: bool,
                   options: Mapping[str, Any] | None = None) -> dict[str, list]:
    """The parts of one corner (ISO 8855 body frame, mm) grouped by member: {member: [(name, shape, body)]}.
    ``body`` is the CAD part's body in the desktop app (``FL:lower_wishbone``, ``chassis`` ...). ``options``: see
    ``OPTIONS``."""
    opt = {**OPTIONS, **(options or {})}
    C = tag
    X = np.array([1.0, 0, 0])
    Z = np.array([0, 0, 1.0])
    rod = top.rod
    m: dict[str, list] = {}

    def add(member: str, name: str, shape: Any, body: str) -> None:
        m.setdefault(member, []).append((name, shape, body))

    # ---------------------------------------------------------------- wishbones (bushes, tubes, housing, bearing)
    for arm, (f, r, bj, rbj) in {"lower_wishbone": ("LF", "LR", "LBJ", 11.0),
                                 "upper_wishbone": ("UF", "UR", "UBJ", 10.0)}.items():
        a = _u(P[f] - P[r])
        body = f"{C}:{arm}"
        brg = opt["inboard"] == "bearing"
        if brg:                # a spherical bearing in a housing at each inboard end, the chassis clevis around it
            for e, k in (("front", f), ("rear", r)):
                add(arm, f"bearing_{e}", _ball(P[k], a, 7.5, 4.0), body)
                add(arm, f"housing_{e}", _sleeve(P[k], a, 8.5, 12.0, 7.0), body)
        else:
            add(arm, "bush_front", _sleeve(P[f], a, 5.0, 9.0, 30.0), body)
            add(arm, "bush_rear", _sleeve(P[r], a, 5.0, 9.0, 30.0), body)
        add(arm, "tube_front", _tube_between(P[f], P[bj], 8.0, 6.5, 11.0, 19.0), body)
        add(arm, "tube_rear", _tube_between(P[r], P[bj], 8.0, 6.5, 11.0, 19.0), body)
        add(arm, "outboard_housing", _sleeve(P[bj], X, rbj + 1.0, rbj + 4.5, 0.9 * rbj), body)
        add(arm, "ball_joint_bearing", _ball(P[bj], X, rbj, 4.5), body)
        for k in (f, r):
            add(f"{arm}_mounts", f"bracket_{k}", _lugs(P[k], a, 12.0 if brg else 31.0, 4.0, 11.0,
                                                       float(opt["lug_mm"])), "chassis")
            add(f"{arm}_mounts", f"bolt_{k}", _cyl(P[k], a, 4.0, 52.0), "chassis")
        if rod is not None and rod.attach == arm and "PO" in P:
            b = _bolt_dir(_u(P["PI"] - P["PO"]))
            add(arm, "rod_bracket", _lugs(P["PO"], b, 9.4, 3.5, 8.0, 3.0), body)
            if float(opt["rod_end_offset_mm"]):
                add(arm, "rod_bolt", _cyl(P["PO"], b, 3.5, 24.0), body)
        if opt["wishbone"] in ("insert", "welded"):
            parts = {n: (n, sh, b) for n, sh, b in m[arm]}
            if opt["wishbone"] == "insert":
                new = [(f"tube_{e}", fuse([parts.pop(f"bush_{e}")[1], parts.pop(f"tube_{e}")[1]]), body)
                       for e in ("front", "rear")]
            else:
                weld = [parts.pop(n)[1] for n in ("bush_front", "bush_rear", "tube_front", "tube_rear",
                                                  "outboard_housing")]
                new = [("wishbone", fuse(weld), body)]
            m[arm] = new + list(parts.values())
    # ---------------------------------------------------------------- upright, hub, bearing, disc, rim, tyre
    up = f"{C}:upright"
    s = _u(P["WC"] - P["SP"])                       # spin axis, outboard
    post_u = _u(P["UBJ"] - P["LBJ"])
    L_post = float(np.linalg.norm(P["UBJ"] - P["LBJ"]))
    mid = 0.5 * (P["LBJ"] + P["UBJ"])
    upr = [_cyl(mid, post_u, 13.0, L_post - 32.0),
           _lugs(P["LBJ"], X, 14.2, 4.5, 10.0, 4.0), _lugs(P["UBJ"], X, 13.0, 4.5, 10.0, 4.0),
           _lugs(P["TRO"], Z, 9.4, 3.5, 9.0, 3.5), _rod_between(P["TRO"], mid, 8.0, 13.0, 0.0),
           _sleeve(P["SP"], s, 30.0, 42.0, 40.0)]
    arm_end = mid + 0.0
    sp_out = P["SP"] + 42.0 * _u(arm_end - P["SP"] - ((arm_end - P["SP"]) @ s) * s)
    upr.append(_rod_between(sp_out, arm_end, 10.0, 0.0, 0.0))
    add("upright", "upright", fuse(upr), up)
    add("upright", "ball_joint_bolt_lower", _cyl(P["LBJ"], X, 4.5, 34.0), up)
    add("upright", "ball_joint_bolt_upper", _cyl(P["UBJ"], X, 4.5, 32.0), up)
    add("upright", "steering_arm_bolt", _cyl(P["TRO"], Z, 3.5, 24.0), up)
    add("wheel", "wheel_bearing", _sleeve(P["SP"], s, 25.0, 30.0, 36.0), up)
    add("wheel", "hub", fuse([_cyl(P["SP"] + 0.5 * (float((P["WC"] - P["SP"]) @ s) - 35.0) * s - 12.5 * s, s, 25.0,
                                   float((P["WC"] - P["SP"]) @ s) + 20.0),
                              _cyl(P["WC"] - 30.0 * s, s, 60.0, 8.0)]), up)
    add("wheel", "brake_disc", _sleeve(P["WC"] - 55.0 * s, s, 70.0, 110.0, 5.0), up)
    # the tyre and rim, mated a little off the upright's axis when asked (perpendicular to it)
    off = float(opt["wheel_offset_mm"]) * _u(np.cross(s, X if abs(s @ X) < 0.9 else Z))
    if opt["rim"]:
        add("wheel", "rim", fuse([_sleeve(P["WC"] + off, s, 160.0, 165.0, 180.0),
                                  _cyl(P["WC"] + off - 20.0 * s, s, 160.5, 6.0)]), up)
    if opt["tyre"] == "torus":
        add("wheel", "tyre", _torus(P["WC"] + off, s, 212.0, 46.0), up)
    elif opt["tyre"] == "fillet":
        add("wheel", "tyre", _filleted_tyre(P["WC"] + off, s), up)
    elif opt["tyre"] == "real":
        # the inside a cylinder across the whole width (the bead seat), shoulders filleted unequally: the tori
        # are no pair about the centre plane
        add("wheel", "tyre", _filleted_tyre(P["WC"] + off, s, 165.0, 232.0, 200.0, (24.0, 38.0)), up)
    if opt["steering_wheel"] and tag == "FL":
        c = np.array([-700.0, 0.0, 600.0])
        dd = _u([1.0, 0.0, 0.35])
        add("steering_wheel", "steering_wheel", fuse([_torus(c, dd, 115.0, 14.0), _sleeve(c, dd, 10.0, 30.0, 40.0),
                                                      _cyl(c + 30 * dd, dd, 22.0, 30.0)]), "chassis")
        add("steering_wheel", "quick_release", _sleeve(c + 60 * dd, dd, 9.0, 25.0, 20.0), "chassis")
    if opt["driveshafts"] and tag.startswith("R"):
        inner = P["SP"] - (P["SP"][1] / s[1]) * s * 0.93          # near the centre plane
        cv_out = P["SP"] - 60.0 * s
        add("drive", "cv_outer", _sleeve(cv_out, s, 20.0, 45.0, 50.0), "chassis")
        add("drive", "driveshaft", _rod_between(cv_out, inner, 16.0, 25.0, 25.0), "chassis")
        add("drive", "cv_inner", _sleeve(inner, s, 20.0, 45.0, 50.0), "chassis")
        if tag == "RL":
            add("drive", "spool", _sleeve(np.array([P["SP"][0], 0.0, P["SP"][2]]), s, 25.0, 85.0, 90.0), "chassis")
    # ---------------------------------------------------------------- tie rod / toe link
    tr = f"{C}:{'tie_rod' if top.steering == 'rack' else 'toe_link'}"
    # a toe link the CAD left off its bolts: moved across them (perpendicular to the bolts and the link)
    tl = (float(opt["toe_link_offset_mm"]) * _u(np.cross(Z, P["TRO"] - P["TRI"]))
          if top.steering != "rack" else np.zeros(3))
    add("tie_rod", "tube", _tube_between(P["TRI"] + tl, P["TRO"] + tl, 7.0, 5.5, 30.0, 30.0), tr)
    add("tie_rod", "rod_end_outer", _rod_end(P["TRO"] + tl, P["TRI"] + tl, Z, 7.0), tr)
    add("tie_rod", "rod_end_inner", _rod_end(P["TRI"] + tl, P["TRO"] + tl, Z, 7.0), tr)
    if rack:
        add("steering", "rack_end", _lugs(P["TRI"], Z, 9.4, 3.5, 9.0, 3.5), f"{C}:rack")
        add("steering", "rack_end_bolt", _cyl(P["TRI"], Z, 3.5, 24.0), f"{C}:rack")
    else:
        add("tie_rod_mounts", "toe_link_bracket", _lugs(P["TRI"], Z, 9.4, 3.5, 9.0, 3.5), "chassis")
        add("tie_rod_mounts", "toe_link_bolt", _cyl(P["TRI"], Z, 3.5, 24.0), "chassis")
    # ---------------------------------------------------------------- push / pullrod, rocker, coil-over
    if rod is not None and all(k in P for k in ("PO", "PI", "RA1", "RA2", "RD", "DC")):
        rb = f"{C}:{rod.kind}"
        ra = _u(P["RA2"] - P["RA1"])
        pc = 0.5 * (P["RA1"] + P["RA2"])
        n = np.cross(P["PI"] - pc, P["RD"] - pc)
        n = _u(n if n @ ra > 0 else -n)
        bo = _bolt_dir(_u(P["PI"] - P["PO"]))
        po_off = float(opt["rod_end_offset_mm"]) * _u(np.cross(bo, P["PI"] - P["PO"]))   # off its bolt, across it
        add("rod", "tube", _tube_between(P["PO"], P["PI"], 8.0, 6.5, 30.0, 30.0), rb)
        add("rod", "rod_end_outer", _rod_end(P["PO"] + po_off, P["PI"], bo, 7.0), rb)
        add("rod", "rod_end_inner", _rod_end(P["PI"], P["PO"], n, 7.0), rb)
        if tag in tuple(opt["rod_variants"] or ()):
            # overlapping alternative designs of the rod in the same place, each its own sub-assembly: an old one
            # (marked _OLD by default, its outer end ``rod_variant_offset_mm`` off) and another design (thinner tube,
            # the same ends)
            d8 = float(opt["rod_variant_offset_mm"]) * _u(np.cross(bo, P["PI"] - P["PO"]))
            vn = str(opt["rod_variant_name"])
            add(vn, "tube", _tube_between(P["PO"] + d8, P["PI"], 7.5, 6.0, 30.0, 30.0), rb)
            add(vn, "rod_end_outer", _rod_end(P["PO"] + d8, P["PI"], bo, 6.5), rb)
            add(vn, "rod_end_inner", _rod_end(P["PI"], P["PO"] + d8, n, 6.5), rb)
            add("spacer_design_rod", "tube", _tube_between(P["PO"], P["PI"], 7.0, 5.5, 30.0, 30.0), rb)
            add("spacer_design_rod", "rod_end_outer", _rod_end(P["PO"], P["PI"], bo, 6.0), rb)
            add("spacer_design_rod", "rod_end_inner", _rod_end(P["PI"], P["PO"], n, 6.0), rb)
        L_ra = float(np.linalg.norm(P["RA2"] - P["RA1"]))
        rk = fuse([_plate3(pc, P["PI"], P["RD"], 8.0), _cyl(pc, ra, 12.0, L_ra), _cyl(P["PI"], n, 12.0, 12.0),
                   _cyl(P["RD"], n, 12.0, 12.0)])
        rk = _cut(rk, _cyl(pc, ra, 6.0, L_ra + 40.0), _cyl(P["PI"], n, 4.0, 40.0), _cyl(P["RD"], n, 4.0, 40.0))
        add("rocker", "rocker", rk, f"{C}:rocker")
        if opt["concept"] and tag == "FL":
            # a concept sketch of the rocker overlapping the real one (another pivot, other eyes): clutter
            add("rocker_concept", "ROCKER_CONCEPT", _cut(fuse([_plate3(pc + 9.0 * n, P["PI"] + 7.0 * n, P["RD"], 6.0),
                                                                _cyl(pc + 20.0 * n, ra, 15.0, 20.0)]),
                                                          _cyl(pc + 20.0 * n, ra, 7.0, 60.0),
                                                          _cyl(P["PI"] + 7.0 * n, n, 4.0, 40.0)), "chassis")
        add("rocker", "eye_bolt_damper", _cyl(P["RD"], n, 3.5, 30.0), f"{C}:rocker")
        add("rocker_mounts", "pivot_bolt", _cyl(pc, ra, 5.5, L_ra + 30.0), "chassis")
        add("rocker_mounts", "pivot_bracket", fuse([_sleeve(P["RA1"] - 4.0 * ra, ra, 6.0, 14.0, 6.0),
                                                    _sleeve(P["RA2"] + 4.0 * ra, ra, 6.0, 14.0, 6.0)]), "chassis")
        u = _u(P["RD"] - P["DC"])
        L = float(np.linalg.norm(P["RD"] - P["DC"]))
        add("damper", "body", fuse([_sleeve(P["DC"], n, 8.0, 12.0, 12.0),
                                    _cyl(P["DC"] + (14.0 + 0.5 * (0.55 * L - 14.0)) * u, u, 18.0, 0.55 * L - 14.0)]),
            f"{C}:damper_body")
        add("damper", "eye_bearing_chassis", _ball(P["DC"], n, 7.5, 3.5), f"{C}:damper_body")
        add("damper", "shaft", fuse([_sleeve(P["RD"], n, 8.0, 12.0, 12.0),
                                     _cyl(P["RD"] - (14.0 + 0.5 * (0.6 * L - 14.0)) * u, u, 6.0, 0.6 * L - 14.0)]),
            f"{C}:damper_shaft")
        add("damper", "eye_bearing_rocker", _ball(P["RD"], n, 7.5, 3.5), f"{C}:damper_shaft")
        add("damper", "spring", _sleeve(0.5 * (P["RD"] + P["DC"]), u, 27.0, 30.0, 0.5 * L), f"{C}:damper")
        add("damper_mounts", "bracket", _lugs(P["DC"], n, 15.0, 3.5, 10.0, 3.0), "chassis")
        add("damper_mounts", "bolt", _cyl(P["DC"], n, 3.5, 36.0), "chassis")
    return m


#: members a test may leave out (``omit``): a part set named ``<corner>:<member>``
MEMBERS = ("lower_wishbone", "upper_wishbone", "upright", "wheel", "tie_rod", "steering", "rod", "rocker", "damper")


def realistic_car(front: str | Path, rear: str | Path, out: str | Path, *, layout: str = "iso8855",
                  unit: str = "mm", naming: str = "named", origin: Sequence[float] = (0.0, 0.0, 0.0),
                  rotation: Any = None, omit: Sequence[str] = (), move: Mapping[str, Sequence[float]] | None = None,
                  seed: int = 7, sides: Sequence[str] = ("left", "right"),
                  options: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """Write a realistic synthetic car (front and rear hardpoint files) as a STEP assembly at ``out``.

    ``layout``: a key of ``CAD_LAYOUTS`` (the STEP's forward and up axes), or ``rotation`` a 3 x 3 (rows: vehicle
    x, y, z in CAD components). ``origin``: where the vehicle origin sits in the CAD frame (mm). ``unit``: the
    file's length unit (mm, m, in). ``naming``: 'named' (car / corner / member / part, readable names), 'unnamed'
    (a flat list of generic names PRT0001 ... in shuffled order) or 'odd' (misleading member names: the upper arm
    called lower, German and random part names). ``omit``: members left out (``FL:tie_rod``); ``move``: members
    moved rigidly by a vector (mm, vehicle frame; a revised STEP); ``FL:tie_rod`` leaves out the member and its
    chassis mounts, ``RL:tie_rod:link`` the member only (its clevises stay, empty). ``options``: how the parts are
    made (``OPTIONS``: welded wishbones, thick lugs, a filleted or missing tyre, a steering wheel, driveshafts,
    placement noise, and a team's real CAD habits: camber and toe, mates that are not exact, free uprights,
    overlapping designs, concept and datum-only parts; the
    truth stays the exact hardpoints). Returns the truth: {path, R, origin, points
    {corner: {key: CAD xyz}}, iso {corner: {key: xyz}}, bodies {instance path: body}, topology {axle: ...}}."""
    import random
    from suspkin.model.frames import rotation_from_axes
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.cad.step import placement

    opt = {**OPTIONS, **(options or {})}
    R = np.asarray(rotation, float) if rotation is not None else rotation_from_axes(*CAD_LAYOUTS[layout])
    o = np.asarray(origin, float)
    T = placement(R.T, o)                  # vehicle (ISO 8855) -> CAD: r_cad = R^T r + o
    truth: dict[str, Any] = {"R": R, "origin": o, "points": {}, "iso": {}, "bodies": {}, "topology": {},
                             "loaded_radius": {}}
    groups: list[tuple[str, str, list]] = []          # (corner, member, parts)
    move = {k: np.asarray(v, float) for k, v in (move or {}).items()}
    for axle, path in (("front", front), ("rear", rear)):
        hf = load_hardpoints(path)
        hp = next(c for c in hf.corners.values() if c.side == "left")
        top = hp.topology
        truth["topology"][axle] = top
        truth["loaded_radius"][axle] = float(hp.loaded_radius) if getattr(hp, "loaded_radius", None) else None
        for side in sides:
            tag = ("F" if axle == "front" else "R") + ("L" if side == "left" else "R")
            sg = np.array([1.0, 1.0 if side == "left" else -1.0, 1.0])
            P = {k: np.asarray(v, float) * sg for k, v in hp.points.items() if k != "CP"}
            cam, toe = math.radians(float(opt["camber_deg"])), math.radians(float(opt["toe_deg"]))
            if cam or toe:              # the spin axis cambered and toed about the wheel centre (SP moves)
                L = float(np.linalg.norm(P["WC"] - P["SP"]))
                # a: the outward spin axis; toe-in positive is atan2(a.x, |a.y|) (outputs.wheel.toe_left)
                a = np.array([math.sin(toe) * math.cos(cam), sg[1] * math.cos(toe) * math.cos(cam), -math.sin(cam)])
                P["SP"] = P["WC"] - L * a
            truth["iso"][tag] = {k: v.copy() for k, v in P.items()}
            truth["points"][tag] = {k: R.T @ v + o for k, v in P.items()}
            for member, parts in corner_members(P, top, tag, side, top.steering == "rack", options).items():
                if f"{tag}:{member.split('_mounts')[0]}" in omit or f"{tag}:{member}" in omit or \
                        f"{tag}:{member}:link" in omit:      # ':link': the member only, its mounts stay
                    continue
                groups.append((tag, member, parts))
        if top.steering == "rack":
            pl = truth["iso"].get(axle[0].upper() + "L", {}).get("TRI")
            if pl is not None and f"{axle[0].upper()}L:steering" not in omit:
                yl = abs(float(pl[1]))
                c = np.array([pl[0], 0.0, pl[2]])
                groups.append(("chassis", f"{axle}_steering_rack",
                               [("rack_housing", _sleeve(c, [0, 1, 0], 12.0, 17.0, 2 * yl - 90.0), "chassis"),
                                ("rack_bar", _cyl(c, [0, 1, 0], 7.0, 2 * yl - 20.0), f"{axle[0].upper()}L:rack")]))
    # chassis frame: side tubes and cross tubes away from the pickups
    X = np.array([p for c in truth["iso"].values() for k, p in c.items() if k in ("LF", "LR", "UF", "UR", "DC")])
    xs, zs = X[:, 0], X[:, 2]
    y_in = max(40.0, float(np.min(np.abs(X[:, 1]))) - 25.0)
    ch = [tube([xs.min() - 150, sg * y_in, z], [xs.max() + 150, sg * y_in, z], 12)
          for sg in (1.0, -1.0) for z in (float(np.percentile(zs, 10)) - 40.0, float(np.percentile(zs, 90)) + 40.0)]
    ch += [tube([x, -y_in, float(zs.min()) - 40.0], [x, y_in, float(zs.min()) - 40.0], 12)
           for x in (xs.max() + 120, xs.min() - 120)]
    groups.append(("chassis", "frame", [("frame_tubes", fuse(ch), "chassis")]))

    noise = np.random.default_rng(int(opt["noise_seed"])) if float(opt["noise_mm"]) > 0 else None
    turns = dict(opt["upright_turn_deg"] or {})
    rng = random.Random(seed)
    odd_member = {"lower_wishbone": "upper A-arm", "upper_wishbone": "Querlenker unten", "upright": "Teil_A",
                  "wheel": "Rad", "tie_rod": "pushrod?", "rod": "Stange", "rocker": "Bracket_3", "damper": "Feder"}
    flat: list[Node] = []
    tree: dict[str, list[Node]] = {}
    for corner, member, parts in groups:
        M = np.eye(4)
        key = f"{corner}:{member.split('_mounts')[0]}"
        if key in move:
            M = placement(np.eye(3), move[key])
        if corner in turns and member in ("upright", "wheel"):
            # the upright and its wheel turned about the kingpin (a free upright: no tie rod holds it)
            a0, a1 = truth["iso"][corner]["LBJ"], truth["iso"][corner]["UBJ"]
            Rk = _axis_angle(_u(a1 - a0), math.radians(float(turns[corner])))
            M = M @ placement(Rk, a0 - Rk @ a0)
        for name, shape, body in parts:
            if naming == "odd":
                nm = rng.choice(["Bauteil", "Part", "x", "Teil", "Baugruppe"]) + f"_{rng.randint(100, 999)}"
            else:
                nm = name
            Tp = T @ M
            if noise is not None:
                Tp = Tp.copy()
                Tp[:3, 3] += noise.normal(0.0, float(opt["noise_mm"]), 3)
            flat.append(Node(nm, Tp, shape=shape))
            flat[-1].body = body                  # type: ignore[attr-defined]
            flat[-1].group = (corner, member)     # type: ignore[attr-defined]
            tree.setdefault(f"{corner}|{member}", []).append(flat[-1])
    datum = None
    if opt["datum_part"] and "FL" in truth["iso"]:
        # a part holding the hardpoints as datum points only: no faces (a warning, never a proposal)
        datum = Node("suspension_points", T, points={k: v for k, v in truth["iso"]["FL"].items()})
    if naming == "unnamed":
        rng.shuffle(flat)
        for i, nd in enumerate(flat, start=1):
            nd.name = f"PRT{i:04d}"
        root = Node("ASM0001", children=flat + ([datum] if datum is not None else []))
        for nd in flat:
            truth["bodies"][f"ASM0001/{nd.name}"] = nd.body  # type: ignore[attr-defined]
    else:
        corners: dict[str, list[Node]] = {}
        for k, nodes in tree.items():
            corner, member = k.split("|")
            mname = odd_member.get(member, member) if naming == "odd" else member
            seen: dict[str, int] = {}
            for nd in nodes:                   # unique part names within a member
                seen[nd.name] = seen.get(nd.name, 0) + 1
                if seen[nd.name] > 1:
                    nd.name = f"{nd.name}_{seen[nd.name]}"
            corners.setdefault(corner, []).append(Node(f"{mname}_{corner}" if naming != "odd" else
                                                       f"{mname} {rng.randint(10, 99)}", children=nodes))
        kids = []
        for corner, members in corners.items():
            cname = {"chassis": "chassis"}.get(corner, f"corner_{corner}" if naming != "odd" else f"Ecke {corner}")
            kids.append(Node(cname, children=members))
        root = Node("synthetic_car", children=kids + ([datum] if datum is not None else []))
        for c in kids:
            for mb in c.children:
                for nd in mb.children:
                    truth["bodies"][f"synthetic_car/{c.name}/{mb.name}/{nd.name}"] = nd.body  # type: ignore
    write_step(out, root, unit)
    truth["path"] = Path(out)
    truth["layout"] = layout
    truth["unit"] = unit
    return truth


def _axis_angle(u: np.ndarray, a: float) -> np.ndarray:
    """The rotation matrix by angle a (rad) about the unit axis u (right hand)."""
    K = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    return np.eye(3) + math.sin(a) * K + (1.0 - math.cos(a)) * (K @ K)


def truth_json(truth: Mapping[str, Any]) -> dict[str, Any]:
    """The truth of ``realistic_car`` as plain data (JSON)."""
    return {"path": str(truth["path"]), "layout": truth["layout"], "unit": truth["unit"],
            "R": np.asarray(truth["R"]).tolist(), "origin": np.asarray(truth["origin"]).tolist(),
            "points": {c: {k: [float(x) for x in v] for k, v in kv.items()} for c, kv in truth["points"].items()},
            "iso": {c: {k: [float(x) for x in v] for k, v in kv.items()} for c, kv in truth["iso"].items()},
            "bodies": dict(truth["bodies"]), "loaded_radius": dict(truth["loaded_radius"])}


def main(argv: Sequence[str] | None = None) -> int:  # pragma: no cover - thin CLI
    import argparse
    import json
    ap = argparse.ArgumentParser(prog="python -m suspkin.cad.demo")
    ap.add_argument("front")
    ap.add_argument("rear")
    ap.add_argument("out")
    ap.add_argument("--realistic", action="store_true", help="members as parts (bearings, bushes, rod ends, ...)")
    ap.add_argument("--layout", default="iso8855", choices=sorted(CAD_LAYOUTS))
    ap.add_argument("--unit", default="mm", choices=["mm", "m", "in"])
    ap.add_argument("--naming", default="named", choices=["named", "unnamed", "odd"])
    ap.add_argument("--origin", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    ap.add_argument("--truth", default=None, help="write the known hardpoints and part bodies here (JSON)")
    ap.add_argument("--omit", nargs="*", default=(), help="members left out, e.g. FL:tie_rod RL:tie_rod:link")
    ap.add_argument("--options", default=None, help="construction options as JSON (see OPTIONS)")
    a = ap.parse_args(argv)
    if not a.realistic:
        print(synthetic_car(a.front, a.rear, a.out))
        return 0
    tr = realistic_car(a.front, a.rear, a.out, layout=a.layout, unit=a.unit, naming=a.naming, origin=a.origin,
                       omit=tuple(a.omit), options=json.loads(a.options) if a.options else None)
    if a.truth:
        Path(a.truth).write_text(json.dumps(truth_json(tr), indent=1), encoding="utf-8")
    print(a.out)
    return 0


if __name__ == "__main__":  # pragma: no cover - thin CLI
    raise SystemExit(main())
