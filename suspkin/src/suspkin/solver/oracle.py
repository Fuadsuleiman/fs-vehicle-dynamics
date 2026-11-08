"""Closed-form oracle for the corner (s06 "The oracle sequence for the reference corner").

Independent of the Newton formulation: Dixon's Points2SHP and Points3S plus rigid-body perches, driven
by the lower-ball-joint height and the rack travel:

1. LBJ from Points2SHP(LF, LR; z_LBJ), outboard root (larger y, left wheel);
2. UBJ from Points3S(UF, UR, LBJ), larger z;
3. TRO from Points3S(LBJ, UBJ, TRI), x discriminator (the root on the design side, chosen once);
4. WC, CP, SP by perch on (LBJ, UBJ, TRO);
5. PO by perch on its body;
6. PI from Points3S(RA1, RA2, PO), discriminator on z chosen at design;
7. RD by perch on the rocker or its body; s_d = |RD − DC|.

Discriminators follow Dixon's rules (s06 "Branch tracking"); for steps 3 and 6 the rule (larger or
smaller x / z) is read off the design configuration once, then applied unchanged.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from suspkin.geometry.primitives import foot_on_axis
from suspkin.geometry.tripod import points2shp, points3s
from suspkin.model.corner import CornerModel
from suspkin.status import Status

Arr = NDArray[np.float64]


@dataclass
class OracleResult:
    """Oracle configuration in the model's q layout, with status (``NO_SOLUTION`` if a sphere set has no
    real intersection)."""

    status: Status
    q: Arr | None
    points: dict[str, Arr]


def _perch(P0: dict[str, Arr], P: dict[str, Arr], point: str, i: str, j: str, k: str) -> Arr:
    """Rigid transfer of ``point`` with the three-point body (i, j, k): same α as Form B."""
    def basis(Q: dict[str, Arr]) -> Arr:
        a, b = Q[j] - Q[i], Q[k] - Q[i]
        return np.column_stack([a, b, np.cross(a, b)])
    alpha = np.linalg.solve(basis(P0), P0[point] - P0[i])
    return P[i] + basis(P) @ alpha


def _perch_axis(P0: dict[str, Arr], P: dict[str, Arr], point: str, a: str, b: str, m: str) -> Arr:
    """Rigid transfer of ``point`` on a body turning about the fixed axis a–b with moving point m."""
    foot, e, _ = foot_on_axis(P0[m], P0[a], P0[b])

    def basis(Q: dict[str, Arr]) -> Arr:
        v = Q[m] - foot
        return np.column_stack([e, v, np.cross(e, v)])
    alpha = np.linalg.solve(basis(P0), P0[point] - foot)
    return foot + basis(P) @ alpha


def _pick(roots: list[Arr], comp: int, larger: bool) -> Arr:
    return max(roots, key=lambda r: r[comp]) if larger else min(roots, key=lambda r: r[comp])


def _design_rule(roots: list[Arr], design: Arr, comp: int) -> bool:
    """True if the design root is the larger-coordinate root along ``comp``."""
    near = min(roots, key=lambda r: float(np.linalg.norm(r - design)))
    far = max(roots, key=lambda r: float(np.linalg.norm(r - design)))
    return bool(near[comp] >= far[comp])


def corner_oracle(model: CornerModel, z_lbj: float, rack_travel: float = 0.0) -> OracleResult:
    """Closed-form solve of the corner at absolute LBJ height ``z_lbj`` (mm) and rack travel (mm).

    Returns the configuration in the model's coordinate layout so it can be compared with Newton
    driven by ``lower_ball_joint_z``. Never raises on a geometric failure.
    """
    S = model.system
    top = model.hardpoints.topology
    P0 = S.all_points(model.q0)
    L = {k: float(np.linalg.norm(P0[a] - P0[b])) for k, (a, b) in {
        "LF": ("LBJ", "LF"), "LR": ("LBJ", "LR"), "UF": ("UBJ", "UF"), "UR": ("UBJ", "UR"),
        "LU": ("LBJ", "UBJ"), "LT": ("LBJ", "TRO"), "UT": ("UBJ", "TRO"), "TT": ("TRO", "TRI")}.items()}
    P: dict[str, Arr] = {k: P0[k].copy() for k in ("LF", "LR", "UF", "UR")}
    r = points2shp(P0["LF"], P0["LR"], L["LF"], L["LR"], z_lbj)
    if r.status is not Status.OK:
        return OracleResult(r.status, None, P)
    P["LBJ"] = _pick(r.roots, 1, True)
    r = points3s(P0["UF"], P0["UR"], P["LBJ"], L["UF"], L["UR"], L["LU"])
    if r.status is not Status.OK:
        return OracleResult(r.status, None, P)
    P["UBJ"] = _pick(r.roots, 2, True)
    if top.steering == "rack":
        P["TRI"] = P0["TRI"] + rack_travel * top.rack_axis
    else:
        P["TRI"] = P0["TRI"].copy()
    r0 = points3s(P0["LBJ"], P0["UBJ"], P0["TRI"], L["LT"], L["UT"], L["TT"])
    r = points3s(P["LBJ"], P["UBJ"], P["TRI"], L["LT"], L["UT"], L["TT"])
    if r.status is not Status.OK or r0.status is not Status.OK:
        return OracleResult(r.status, None, P)
    P["TRO"] = _pick(r.roots, 0, _design_rule(r0.roots, P0["TRO"], 0))
    for pt in ("WC", "CP", "SP"):
        P[pt] = _perch(P0, P, pt, "LBJ", "UBJ", "TRO")
    body_axis = {"lower_wishbone": ("LF", "LR", "LBJ"), "upper_wishbone": ("UF", "UR", "UBJ")}
    if top.rod is not None:
        if top.rod.attach == "upright":
            P["PO"] = _perch(P0, P, "PO", "LBJ", "UBJ", "TRO")
        else:
            P["PO"] = _perch_axis(P0, P, "PO", *body_axis[top.rod.attach])
        Lr1 = float(np.linalg.norm(P0["PI"] - P0["RA1"]))
        Lr2 = float(np.linalg.norm(P0["PI"] - P0["RA2"]))
        Lrod = float(np.linalg.norm(P0["PI"] - P0["PO"]))
        r0 = points3s(P0["RA1"], P0["RA2"], P0["PO"], Lr1, Lr2, Lrod)
        r = points3s(P0["RA1"], P0["RA2"], P["PO"], Lr1, Lr2, Lrod)
        if r.status is not Status.OK or r0.status is not Status.OK:
            return OracleResult(r.status, None, P)
        P["PI"] = _pick(r.roots, 2, _design_rule(r0.roots, P0["PI"], 2))
        P["RA1"], P["RA2"] = P0["RA1"], P0["RA2"]
    vals: dict[str, object] = {k: P[k] for k in S.points if k in P}
    if top.damper_on is not None:
        if top.damper_on == "rocker":
            P["RD"] = _perch_axis(P0, P, "RD", "RA1", "RA2", "PI")
        elif top.damper_on == "upright":
            P["RD"] = _perch(P0, P, "RD", "LBJ", "UBJ", "TRO")
        else:
            P["RD"] = _perch_axis(P0, P, "RD", *body_axis[top.damper_on])
        vals["RD"] = P["RD"]
        vals["s_d"] = float(np.linalg.norm(P["RD"] - P0["DC"]))
    if "rack" in S.scalars:
        vals["rack"] = rack_travel
    return OracleResult(Status.OK, S.pack(vals), P)  # type: ignore[arg-type]
