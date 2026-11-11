"""A placeholder CAD assembly built from a car's hardpoints (optional ``OCP``), for demonstrations and tests of the
desktop app's CAD parts: tubes for the wishbones, tie rods and pushrods, a block upright, a rocker plate, a rim
with spokes, a damper body and a tube chassis through the inboard pickups. Every part is a solid in the ISO 8855
body frame (mm) with an identity placement; right corners are the mirror of the left template.

``python -m suspkin.cad.demo front.yaml rear.yaml out.step`` writes one."""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Sequence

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


if __name__ == "__main__":  # pragma: no cover - thin CLI
    print(synthetic_car(sys.argv[1], sys.argv[2], sys.argv[3]))
