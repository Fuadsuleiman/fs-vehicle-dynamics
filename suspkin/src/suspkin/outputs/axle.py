"""Symmetric-axle outputs from one left-template corner and its mirror image (s01 mirroring, s02 "Roll
camber and roll steer", s03 "Combining left and right: the kinematic RC", "Roll-centre migration").

The right corner of a symmetric axle is the left template solved at its own travel and mirrored with
M = diag(1, −1, 1); its vehicle-frame values come from ``outputs.side.for_side`` (δ_R = −δ(mirrored left)).

Kinematic roll centre (KRC, Dixon's GRC): each side's swing-arm line runs from its disc contact point P
through its FVIC in the transverse plane; the KRC is the homogeneous intersection K = l_L × l_R
(s03 steps 1–5), finite when |K_3| > 1e-9 mm⁻¹·|(K_1, K_2)| ("1e-6 per 1000 mm"); coincident lines give the
common line's crossing of the centre plane Y = 0 ((0, 0) when the line lies on the ground). Heights are body frame, z = 0 the static ground. For symmetric heave the cross-check is
Dixon's velocity form h = Z_P + Y_P·v_y/v_z (s03, s07 "Kinematic RC, velocity form"), which equals the IC
construction exactly because v_P is perpendicular to the line P–FVIC.

Roll (suspension roll φ_S, right side down positive, s02): equal and opposite wheel-centre bumps, z_L = −z,
z_R = +z, so φ_S = atan2(2z, y_C(−z) + y_C(z)) exactly (body-fixed rig, the s02 definition). Gradients use the
exact velocity solution: dφ_S/dz = (2D − 2z D′)/(4z² + D²) with D = y_C(−z) + y_C(z).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from suspkin.model.corner import CornerModel
from suspkin.outputs.instant import InstantCentre, fvic
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.outputs.side import M
from suspkin.outputs.wheel import camber, contact_point_disc, spin_axis
from suspkin.status import Status

Arr = NDArray[np.float64]
DEG = 180.0 / math.pi
EZ = np.array([0.0, 0.0, 1.0])

#: Placard for ground-referenced roll outputs (s11 placard B/C style; s01 roll table)
ROLL_GROUND_PLACARD = (
    "ASSUMPTION Roll is suspension roll in a body-fixed rig (wheel centres driven equal and opposite). Ground "
    "camber and roll-centre heights relative to the ground take the ground plane parallel to the wheel-centre "
    "line (vehicle roll = suspension roll: rigid tyres, no tyre roll phi_A, Dixon p.90) and the disc contact "
    "point P as the tyre contact; tyre deflection and contact-patch migration are not modelled (s11 PIRT T1-T2).")


@dataclass(frozen=True)
class RollCentre:
    """Kinematic RC of an axle (body frame, mm). ``y``/``z`` NaN when ``at_infinity``; ``direction`` then
    gives the (Y, Z) direction of the common point at infinity. ``sin_angle`` = sine of the angle between
    the swing-arm lines (conditioning, s03 step 3). ``irc_left_z``/``irc_right_z``: each line's crossing of
    the centre plane Y = 0 (Gerrard IRC). ``coincident`` flags K = 0 (lines coincide)."""

    y: float
    z: float
    at_infinity: bool
    coincident: bool
    direction: Arr | None
    sin_angle: float
    irc_left_z: float
    irc_right_z: float
    fvic_left: InstantCentre
    fvic_right: InstantCentre


def _line(P: Arr, ic: InstantCentre) -> Arr:
    return np.cross(np.array([P[1], P[2], 1.0]), ic.h)


def kinematic_roll_centre(P_L: Arr, vP_L: Arr, w_L: Arr, P_R: Arr, vP_R: Arr, w_R: Arr) -> RollCentre:
    """Homogeneous KRC from each side's disc contact point P, its velocity v_P (upright-fixed point) and the
    upright ω, all in the vehicle frame (right side not mirrored). s03 "Combining left and right"."""
    eL, eR = fvic(P_L, vP_L, w_L), fvic(P_R, vP_R, w_R)
    lL, lR = _line(P_L, eL), _line(P_R, eR)
    K = np.cross(lL, lR)
    nL, nR = lL[:2] / np.linalg.norm(lL[:2]), lR[:2] / np.linalg.norm(lR[:2])
    sin_a = abs(float(nL[0] * nR[1] - nL[1] * nR[0]))
    irc = [(-l[2] / l[1]) if l[1] != 0.0 else math.nan for l in (lL, lR)]
    scale = np.linalg.norm(lL) * np.linalg.norm(lR)
    if np.linalg.norm(K) <= 1e-12 * scale:
        # coincident lines: every point of the common line is an intersection; report its crossing of the centre
        # plane Y = 0 (the IRC), which is the ground point (0, 0) only when the line lies on the static ground
        # (audit-invariants #1: a heaved trailing arm's horizontal lines through the displaced contact points)
        if abs(lL[1]) > 1e-12 * float(np.linalg.norm(lL[:2])):
            return RollCentre(0.0, float(-lL[2] / lL[1]), False, True, None, sin_a, irc[0], irc[1], eL, eR)
        return RollCentre(float(-lL[2] / lL[0]), 0.0, False, True, None, sin_a, irc[0], irc[1], eL, eR)
    if abs(K[2]) > 1e-9 * float(np.linalg.norm(K[:2])):
        return RollCentre(float(K[0] / K[2]), float(K[1] / K[2]), False, False, None, sin_a, irc[0], irc[1], eL, eR)
    return RollCentre(math.nan, math.nan, True, False, K[:2] / np.linalg.norm(K[:2]), sin_a, irc[0], irc[1], eL, eR)


def _side_kinematics(pose: Pose, right: bool) -> tuple[Arr, Arr, Arr]:
    """(P, v_P, ω) per unit bump, vehicle frame; the right side is the mirrored template."""
    tw = pose.twist()
    w = pose.wheel()
    P, vP, om = w.contact_point, tw.velocity_at(w.contact_point), tw.omega
    if right:
        return M @ P, M @ vP, -(M @ om)
    return P, vP, om


@dataclass(frozen=True)
class HeaveRollCentre:
    """KRC of a symmetric axle at heave z_W (both wheels), with the velocity-form cross-check and the exact
    migration dZ_K/dz_W (from q″). ``z_above_ground_line`` = Z_K − Z_P (Dixon "relative to ground")."""

    heave_mm: float
    krc: RollCentre
    z_velocity_form_mm: float
    z_above_ground_line_mm: float
    migration_dz_per_mm: float
    track_contact_mm: float
    status: Status


def heave_roll_centre(model: CornerModel, heave: float = 0.0, pose: Pose | None = None) -> HeaveRollCentre:
    """Kinematic RC of a symmetric axle in pure heave (both wheel centres at z_W = ``heave`` mm, rack 0).

    Returns Z_K (homogeneous IC construction), Dixon's velocity form h = Z_P + Y_P·v_y/v_z (must agree to
    round-off), the height above the displaced contact-point line, and the exact migration dZ_K/dz_W:
    d/dz [Z_P + Y_P ρ], ρ = v_y/v_z, with dP/dz = v_C + R_L dû_P/dz (absolute derivative of û_P(a)) and
    dv_P/dz = a_C + α×d + ω×(dP/dz − v_C) (d = P − C); see D15 for the s02 rate formula.
    """
    pose = pose or solve_pose(model, wheel_centre_z=heave)
    if not pose.ok:
        nan = math.nan
        return HeaveRollCentre(heave, None, nan, nan, nan, nan, pose.status)  # type: ignore[arg-type]
    PL, vL, wL = _side_kinematics(pose, False)
    PR, vR, wR = _side_kinematics(pose, True)
    rc = kinematic_roll_centre(PL, vL, wL, PR, vR, wR)
    rho = vL[1] / vL[2]
    zv = PL[2] + PL[1] * rho
    mig = _migration(pose, rho)
    st = Status.OK if not rc.at_infinity else Status.DIVIDE_BY_ZERO
    return HeaveRollCentre(heave, rc, zv, rc.z - PL[2], mig, 2.0 * PL[1], st)


def _migration(pose: Pose, rho: float) -> float:
    """Exact dZ_K/dz_W for symmetric heave (see ``heave_roll_centre``)."""
    tw = pose.twist()
    model = pose.model
    X = model.system.state(pose.q)
    a = spin_axis(model, X)
    C = X.pt("WC")
    P, uP, _ = contact_point_disc(C, a, model.loaded_radius)
    adot = np.cross(tw.omega, a)
    g = -EZ + float(EZ @ a) * a
    gd = float(EZ @ adot) * a + float(EZ @ a) * adot
    ng = np.linalg.norm(g)
    udot = (gd - uP * float(uP @ gd)) / ng
    d = P - C
    vP = tw.velocity_at(P)
    Pdot = tw.v_ref + model.loaded_radius * udot          # P = C + R_L û_P(a): no ω × (P − C) term (D15)
    vdot = tw.a_ref + np.cross(tw.alpha, d) + np.cross(tw.omega, Pdot - tw.v_ref)
    rhod = (vdot[1] * vP[2] - vP[1] * vdot[2]) / vP[2] ** 2
    return float(Pdot[2] + Pdot[1] * rho + P[1] * rhod)


# --------------------------------------------------------------------------------------------- roll

@dataclass
class RollState:
    """Symmetric-axle roll state at suspension roll φ_S (deg, right side down +). Left and right values are
    vehicle-frame physical signs (toe-in +, camber − top in); steer δ is yaw sense (left turn +).
    Gradients are per degree of φ_S (deg/deg), exact from the velocity solution."""

    phi_deg: float
    z_mm: float
    camber_left_deg: float
    camber_right_deg: float
    ground_camber_left_deg: float
    ground_camber_right_deg: float
    toe_left_deg: float
    toe_right_deg: float
    steer_mean_deg: float
    roll_camber_left: float            # dγ_L/dφ_S (body)
    roll_camber_right: float           # dγ_R/dφ_S (body)
    roll_camber_ground_left: float     # dγ_g,L/dφ_S
    roll_camber_ground_right: float    # dγ_g,R/dφ_S
    roll_toe_left: float               # d toe_L/dφ_S
    roll_toe_right: float              # d toe_R/dφ_S
    roll_steer: float                  # ε_RS = dδ_m/dφ_S (yaw sense; + = roll oversteer at the front)
    krc: RollCentre | None
    status: Status
    placards: list[str] = field(default_factory=lambda: [ROLL_GROUND_PLACARD])


def _phi_of(pl: Pose, pr: Pose, z: float) -> tuple[float, float]:
    """φ_S(z) and dφ_S/dz for z_L = −z (pose ``pl``) and z_R = +z (pose ``pr``), both on the template."""
    S = pl.model.system
    yl, yr = S.state(pl.q).pt("WC")[1], S.state(pr.q).pt("WC")[1]
    vyl, vyr = S.velocity_state(pl.bump()).pt("WC")[1], S.velocity_state(pr.bump()).pt("WC")[1]
    D, Dd = yl + yr, -vyl + vyr
    N = 2.0 * z
    return math.atan2(N, D), (2.0 * D - N * Dd) / (N * N + D * D)


def roll_state(model: CornerModel, phi_deg: float, tol: float = 1e-12, max_iter: int = 30) -> RollState:
    """Solve the symmetric axle at suspension roll φ_S = ``phi_deg`` and return roll camber and steer
    (s02 "Roll camber and roll steer"). The bump z is found by Newton on φ_S(z) with the exact dφ_S/dz."""
    target = math.radians(phi_deg)
    W = abs(model.system.state(model.q0).pt("WC")[1])
    z = target * W
    pl = pr = None
    for _ in range(max_iter):
        pl = solve_pose(model, None if pl is None else pl.q, wheel_centre_z=-z)
        pr = solve_pose(model, None if pr is None else pr.q, wheel_centre_z=z)
        if not (pl.ok and pr.ok):
            st = pl.status if not pl.ok else pr.status
            return _failed_roll(phi_deg, z, st)
        phi, dphi = _phi_of(pl, pr, z)
        dz = (target - phi) / dphi
        z += dz
        if abs(dz) < tol * max(1.0, abs(z)):
            break
    pl = solve_pose(model, pl.q, wheel_centre_z=-z)
    pr = solve_pose(model, pr.q, wheel_centre_z=z)
    if not (pl.ok and pr.ok):
        return _failed_roll(phi_deg, z, pl.status if not pl.ok else pr.status)
    return _roll_outputs(model, pl, pr, z)


def _failed_roll(phi_deg: float, z: float, st: Status) -> RollState:
    nan = math.nan       # the 14 float fields between z_mm and krc (audit-invariants #3: 15 shifted krc into status)
    return RollState(phi_deg, z, *([nan] * 14), krc=None, status=st)


def _ground_camber_rate(a: Arr, adot: Arr, phi: float, dphi_dz: float) -> tuple[float, float]:
    """Ground camber γ_g = −asin(a·n_g), n_g = R_x(φ)ᵀ e_z = (0, sin φ, cos φ), and dγ_g/dz."""
    n = np.array([0.0, math.sin(phi), math.cos(phi)])
    nd = np.array([0.0, math.cos(phi), -math.sin(phi)]) * dphi_dz
    g = camber(a, n)
    return g, -(float(adot @ n) + float(a @ nd)) / math.cos(g)


def _roll_outputs(model: CornerModel, pl: Pose, pr: Pose, z: float) -> RollState:
    phi, dphi = _phi_of(pl, pr, z)
    wl, wr = pl.wheel(), pr.wheel()               # template values; the right one is mirrored below
    rl, rr = wl.rates, wr.rates
    # left: z_L = −z  => d/dz = −(template rate);  right: z_R = +z
    dgl, dgr = -rl["camber_per_mm"] / DEG, rr["camber_per_mm"] / DEG
    dtl, dtr = -rl["toe_per_mm"] / DEG, rr["toe_per_mm"] / DEG
    al = wl.spin_axis
    ar = M @ wr.spin_axis                          # right wheel outward axis, vehicle frame
    adl = np.cross(pl.twist().omega, al)
    adr = M @ np.cross(pr.twist().omega, wr.spin_axis)
    gl, dggl = _ground_camber_rate(al, -adl, phi, dphi)
    gr, dggr = _ground_camber_rate(ar, adr, phi, dphi)
    # yaw-sense steer: δ_L = −toe_L, δ_R = +toe_R
    dsteer = 0.5 * (-dtl + dtr)
    PL, vL, oL = _side_kinematics(pl, False)
    PR, vR, oR = _side_kinematics(pr, True)
    krc = kinematic_roll_centre(PL, vL, oL, PR, vR, oR)
    return RollState(
        phi_deg=phi * DEG, z_mm=z, camber_left_deg=wl.camber_deg, camber_right_deg=wr.camber_deg,
        ground_camber_left_deg=gl * DEG, ground_camber_right_deg=gr * DEG,
        toe_left_deg=wl.toe_deg, toe_right_deg=wr.toe_deg, steer_mean_deg=0.5 * (-wl.toe_deg + wr.toe_deg),
        roll_camber_left=dgl / dphi, roll_camber_right=dgr / dphi,
        roll_camber_ground_left=dggl / dphi, roll_camber_ground_right=dggr / dphi,
        roll_toe_left=dtl / dphi, roll_toe_right=dtr / dphi, roll_steer=dsteer / dphi,
        krc=krc, status=Status.OK)
