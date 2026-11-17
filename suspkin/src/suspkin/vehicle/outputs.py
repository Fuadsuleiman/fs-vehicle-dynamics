"""Per-corner, per-axle and per-vehicle outputs of a solved vehicle pose (s02, s03, s04, s05).

Frames (s01): **body** values use n = e_z of the body frame; **ground** values ("ground camber" etc.) use the
ground normal seen from the body, n_g = n_B (s01 "Body-referenced and ground-referenced angles"). Right-wheel
values keep their physical sign (toe-in +, camber − top in) and steer δ is yaw sense, left turn + (s01).

Derivatives with respect to the motion variables (heave mm, roll deg, pitch deg, rack mm) are taken along the
exact velocity solution q′_v (``CornerSolution.qd_motion``): an output g(q, n_g(m)) is evaluated at
(q ± ε q′_v, m ± ε e_v) and central-differenced (ε = 1e-4 of the variable's unit). The configurations are on
the tangent, not re-solved, so this is the exact total derivative up to O(ε²) truncation (about 1e-9 relative;
the body-frame camber and toe gradients are checked against the closed-form rates of ``wheel_outputs`` in the
tests). Roll-centre migration needs the derivative of velocities and is taken by central differences of
re-solved poses (``roll_centre_migration``).

Axle constructions (s03): the kinematic RC of the **rolled** car is the homogeneous intersection of the two
swing-arm lines, each from the disc contact point P (lowest point along n_g) through the FVIC of the corner's
rack-fixed bump motion, in the body transverse plane (parallel lines are flagged at infinity, never divided).
Gerrard's eqs 10–11 (MBS method) re-express the same intersection from each side's IRCH, contact height b_i
and contact y. The pitch centre is the same construction in side view: per side, the front and rear lines
from each contact point through its SVIC.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.outputs.axle import kinematic_roll_centre
from suspkin.outputs.instant import AntiConfig, anti_outputs, svic
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.rigid import upright_twist
from suspkin.outputs.side import for_side
from suspkin.outputs.steering import ackermann_percent
from suspkin.outputs.wheel import WheelOutputs, contact_point_disc, spin_axis, wheel_outputs
from suspkin.status import Status
from suspkin.vehicle.model import CORNERS, MOTION_VARS, M, VehicleModel, VehicleMotion
from suspkin.vehicle.solve import CornerSolution, VehiclePose, solve_motion

Arr = NDArray[np.float64]
DEG = 180.0 / math.pi
EPS = 1e-4

#: per-corner wheel channels (body frame; a "ground_" prefix gives the ground-frame variant)
WHEEL_KEYS = ("camber_deg", "toe_deg", "steer_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm",
              "spindle_offset_mm", "hub_offset_x_mm")
GRADIENT_KEYS = ("camber_deg", "ground_camber_deg", "toe_deg", "steer_deg", "ground_steer_deg")
GRADIENT_VARS = {"heave": "per_heave", "roll": "per_roll", "pitch": "per_pitch", "rack": "per_rack"}


# ------------------------------------------------------------------------------------------------ corner

def _n_template(sol: CornerSolution) -> Arr:
    p = sol.p
    return np.array([p["gnd:nx"], p["gnd:ny"], p["gnd:nz"]])


def corner_wheels(vm: VehicleModel, sol: CornerSolution, q: Arr | None = None,
                  n_t: Arr | None = None) -> tuple[WheelOutputs, WheelOutputs]:
    """(body, ground) ``WheelOutputs`` of a corner in vehicle-frame signs (right corners via ``for_side``)."""
    c = vm.corners[sol.name]
    q = sol.q if q is None else q
    n_t = _n_template(sol) if n_t is None else n_t
    side = c.side
    return (for_side(wheel_outputs(c.model, q), side), for_side(wheel_outputs(c.model, q, n=n_t), side))


def _scalar_outputs(vm: VehicleModel, sol: CornerSolution, q: Arr, n_t: Arr) -> dict[str, float]:
    wb, wg = corner_wheels(vm, sol, q, n_t)
    out = {k: float(getattr(wb, k)) for k in WHEEL_KEYS}
    out.update({f"ground_{k}": float(getattr(wg, k)) for k in WHEEL_KEYS})
    return out


def _n_of(vm: VehicleModel, name: str, m: Arr) -> Arr:
    n, _ = vm.ground_plane(tuple(m))
    n = np.real(n)
    return M @ n if vm.corners[name].mirrored else n


def corner_gradients(vm: VehicleModel, sol: CornerSolution, motion: VehicleMotion) -> dict[str, float]:
    """d(output)/d(motion variable) along the exact velocity solution (module docstring): keys
    ``<output>_per_<var>`` for GRADIENT_KEYS × (heave, roll, pitch, rack); deg per mm or deg per deg."""
    out: dict[str, float] = {}
    m0 = motion.vector()
    for i, v in enumerate(MOTION_VARS):
        qd = sol.qd_motion[v]
        e = np.zeros(4)
        e[i] = EPS
        gp = _scalar_outputs(vm, sol, sol.q + EPS * qd, _n_of(vm, sol.name, m0 + e))
        gm = _scalar_outputs(vm, sol, sol.q - EPS * qd, _n_of(vm, sol.name, m0 - e))
        for k in GRADIENT_KEYS:
            out[f"{k}_{GRADIENT_VARS[v]}"] = (gp[k] - gm[k]) / (2 * EPS)
    return out


def _contact_kin(vm: VehicleModel, sol: CornerSolution) -> tuple[Arr, Arr, Arr, Arr]:
    """(P, v_P, ω, v_C) of the rack-fixed bump motion, vehicle frame; P = disc lowest point along n_g.
    The scale (per unit contact height) does not matter for instant centres and slopes."""
    c = vm.corners[sol.name]
    S = c.model.system
    X = S.state(sol.q)
    tw = upright_twist(X, S.velocity_state(sol.pose.qd["ground_contact"]))
    a = spin_axis(c.model, X)
    P, _, _ = contact_point_disc(X.pt("WC"), a, float(sol.p["gnd:R"]), _n_template(sol))
    vP, om, vC = tw.velocity_at(P), tw.omega, tw.v_ref
    if c.mirrored:
        return M @ P, M @ vP, -(M @ om), M @ vC
    return P, vP, om, vC


def corner_outputs(vp: VehiclePose, name: str, gradients: bool = True) -> dict[str, float]:
    """Every per-corner channel at a vehicle pose (body and ground frame), NaN on a failed corner."""
    vm, sol = vp.vehicle, vp.corners[name]
    if not sol.ok:
        return {}
    c = vm.corners[name]
    n_t = _n_template(sol)
    wb, wg = corner_wheels(vm, sol)
    out = _scalar_outputs(vm, sol, sol.q, n_t)
    X = c.model.system.state(sol.q)
    X0 = c.model.system.state(c.model.q0)
    C, C0 = c.to_vehicle(X.pt("WC")), c.to_vehicle(X0.pt("WC"))
    P = wg.contact_point
    out.update({"wc_x_mm": C[0], "wc_y_mm": C[1], "wc_z_mm": C[2], "cp_x_mm": P[0], "cp_y_mm": P[1],
                "cp_z_mm": P[2], "bump_wc_mm": C[2] - C0[2], "bump_contact_mm": float(wb.bump_contact_mm),
                "half_track_change_mm": float(wb.half_track_change_mm),
                "wheel_recession_mm": float(wb.wheel_recession_mm)})
    n, d = vm.ground_plane(vp.motion)
    out["rolling_radius_mm"] = float(sol.p["gnd:R"])
    out["tyre_deflection_mm"] = c.model.loaded_radius - out["rolling_radius_mm"]     # radial, in the wheel plane
    mo = motion_outputs(c.model, sol.q, _bump_column(sol))
    out.update({"damper_length_mm": mo.damper_length_mm, "motion_ratio": mo.motion_ratio,
                "motion_ratio_sq": mo.motion_ratio_sq})
    out.update(sol.pose.transmission().channels())
    if c.axle in vm.arbs:                                      # anti-roll bar lever (suspkin.arb)
        from suspkin.arb.kinematics import corner_arb_outputs
        out.update(corner_arb_outputs(vm.arbs[c.axle], c.model, sol.pose))
    if gradients:
        out.update(corner_gradients(vm, sol, vp.motion))
    out["status_ok"] = 1.0
    return {k: float(v) for k, v in out.items()}


def _bump_column(sol: CornerSolution) -> Arr:
    """dq/dz_W at fixed rack: the ground-contact column rescaled to unit wheel-centre travel (1-DOF)."""
    S = sol.pose.model.system
    col = sol.pose.qd["ground_contact"]
    return col / float(S.velocity_state(col).pt("WC")[2])


# ------------------------------------------------------------------------------------------------ axle

@dataclass(frozen=True)
class CombinedRollCentre:
    """Gerrard (1999) eqs 10–11, ISO form (s03): per side IRCH_i, contact height b_i (above the body-frame static
    ground z = 0) and contact y Y_i; Y_CRC, Z_CRC (body) and Z_CRC − ½(b_L + b_R) (mean displaced ground)."""

    y: float
    z: float
    z_mean_ground: float
    irch_left: float
    irch_right: float
    b_left: float
    b_right: float


def gerrard_mbs_crc(irch_l: float, irch_r: float, b_l: float, b_r: float, y_l: float, y_r: float
                    ) -> CombinedRollCentre:
    """Gerrard eqs 10–11 in ISO (s03): s_i = (b_i − IRCH_i)/Y_i, Y = (IRCH_R − IRCH_L)/(s_L − s_R),
    Z = IRCH_L + s_L Y, and eq 11's height above the mean displaced ground Z − ½(b_L + b_R)."""
    sl, sr = (b_l - irch_l) / y_l, (b_r - irch_r) / y_r
    if sl == sr:
        nan = math.nan
        return CombinedRollCentre(nan, nan, nan, irch_l, irch_r, b_l, b_r)
    y = (irch_r - irch_l) / (sl - sr)
    z = irch_l + sl * y
    return CombinedRollCentre(y, z, z - 0.5 * (b_l + b_r), irch_l, irch_r, b_l, b_r)


def _to_ground(vm: VehicleModel, motion: VehicleMotion, r: Arr) -> Arr:
    """Body point -> ground frame: R (r − c) + c + z e_z (s01 r_ground = R_body r_body + t)."""
    phi, th = math.radians(motion.roll_deg), math.radians(motion.pitch_deg)
    cp, sp, ct, st = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th)
    R = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]]) @ np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    c = vm.ref_point
    return R @ (r - c) + c + np.array([0.0, 0.0, motion.heave_mm])


def axle_outputs(vp: VehiclePose, axle: str, anti: AntiConfig | None = None,
                 straight: VehiclePose | None = None) -> dict[str, float]:
    """Per-axle channels: KRC of the rolled car (body and ground frame), IRCs, Gerrard CRC, track, suspension
    roll, roll steer and roll camber gradients, anti %, and for a rack axle the steer angles, Ackermann %,
    steering-wheel angle and steering ratio. ``straight`` = the same motion at zero rack (for Ackermann from
    straight ahead; solved here when None and the rack is not zero)."""
    vm = vp.vehicle
    L, R = vm.axle_corners(axle)
    sl, sr = vp.corners[L], vp.corners[R]
    if not (sl.ok and sr.ok):
        return {}
    out: dict[str, float] = {}
    PL, vL, oL, cL = _contact_kin(vm, sl)
    PR, vR, oR, cR = _contact_kin(vm, sr)
    rc = kinematic_roll_centre(PL, vL, oL, PR, vR, oR)
    out.update(krc_y_mm=rc.y, krc_z_mm=rc.z, krc_at_infinity=float(rc.at_infinity), krc_sin_angle=rc.sin_angle,
               irc_left_z_mm=rc.irc_left_z, irc_right_z_mm=rc.irc_right_z)
    n, d = vm.ground_plane(vp.motion)
    n, d = np.real(n), float(np.real(d))
    x_mid = 0.5 * (PL[0] + PR[0])
    if not rc.at_infinity:
        K = np.array([x_mid, rc.y, rc.z])
        Kg = _to_ground(vm, vp.motion, K)
        out["krc_ground_y_mm"] = float(Kg[1])
        out["krc_ground_z_mm"] = float(n @ K - d)
        Pm = 0.5 * (PL + PR)
        out["krc_above_contact_line_mm"] = float(n @ (K - Pm))
    else:
        out["krc_ground_y_mm"] = out["krc_ground_z_mm"] = out["krc_above_contact_line_mm"] = math.nan
    crc = gerrard_mbs_crc(rc.irc_left_z, rc.irc_right_z, PL[2], PR[2], PL[1], PR[1])
    out.update(crc_y_mm=crc.y, crc_z_mm=crc.z, crc_z_mean_ground_mm=crc.z_mean_ground)
    out["track_contact_mm"] = float(PL[1] - PR[1])
    out["track_change_mm"] = out["track_contact_mm"] - vm.track_mm(axle)
    out["track_contact_ground_mm"] = float(np.linalg.norm((PL - PR) - ((PL - PR) @ n) * n))
    cl = corner_outputs(vp, L)
    cr = corner_outputs(vp, R)
    yl, zl, yr, zr = cl["wc_y_mm"], cl["wc_z_mm"], cr["wc_y_mm"], cr["wc_z_mm"]
    out["track_wc_mm"] = yl - yr
    yl0, yr0 = vm.design_wheel_centre(L), vm.design_wheel_centre(R)
    phi_s0 = math.atan2(yr0[2] - yl0[2], yl0[1] - yr0[1])
    out["suspension_roll_deg"] = math.degrees(math.atan2(zr - zl, yl - yr) - phi_s0)
    out["steer_mean_deg"] = 0.5 * (cl["steer_deg"] + cr["steer_deg"])
    out["ground_steer_mean_deg"] = 0.5 * (cl["ground_steer_deg"] + cr["ground_steer_deg"])
    for v, suf in (("roll", "per_roll"), ("heave", "per_heave"), ("pitch", "per_pitch"), ("rack", "per_rack")):
        out[f"steer_mean_{suf}"] = 0.5 * (cl[f"steer_deg_{suf}"] + cr[f"steer_deg_{suf}"])
        out[f"ground_steer_mean_{suf}"] = 0.5 * (cl[f"ground_steer_deg_{suf}"] + cr[f"ground_steer_deg_{suf}"])
    out["roll_steer_deg_per_deg"] = out["steer_mean_per_roll"]
    out["roll_camber_left_deg_per_deg"] = cl["camber_deg_per_roll"]
    out["roll_camber_right_deg_per_deg"] = cr["camber_deg_per_roll"]
    out["roll_camber_ground_left_deg_per_deg"] = cl["ground_camber_deg_per_roll"]
    out["roll_camber_ground_right_deg_per_deg"] = cr["ground_camber_deg_per_roll"]
    dphis = _dphis_droll(vm, vp, L, R)
    out["suspension_roll_per_roll"] = dphis
    out["roll_steer_suspension_deg_per_deg"] = out["steer_mean_per_roll"] / dphis
    out["roll_camber_suspension_left_deg_per_deg"] = cl["camber_deg_per_roll"] / dphis
    out["roll_camber_suspension_right_deg_per_deg"] = cr["camber_deg_per_roll"] / dphis
    if anti is not None:
        al = anti_outputs(axle, vL, cL, anti)
        ar = anti_outputs(axle, vR, cR, anti)
        out["anti_braking_pct"] = 0.5 * (al.braking_pct + ar.braking_pct)
        out["anti_driving_pct"] = 0.5 * (al.driving_pct + ar.driving_pct)
        out["anti_braking_full_share_pct"] = 0.5 * (al.braking_full_share_pct + ar.braking_full_share_pct)
        out["anti_driving_full_share_pct"] = 0.5 * (al.driving_full_share_pct + ar.driving_full_share_pct)
    for side, sol, (P, vP, om) in (("left", sl, (PL, vL, oL)), ("right", sr, (PR, vR, oR))):
        ic = svic(P, vP, om)
        out[f"svic_{side}_x_mm"], out[f"svic_{side}_z_mm"] = ((math.nan, math.nan) if ic.point is None
                                                             else (float(ic.point[0]), float(ic.point[1])))
        out[f"svic_{side}_at_infinity"] = float(ic.at_infinity)
        out[f"pitch_arm_slope_{side}"] = float(vP[0] / vP[2])
    if vm.corners[L].has_rack:
        out.update(_steer_outputs(vp, axle, cl, cr, straight))
    return out


def _dphis_droll(vm: VehicleModel, vp: VehiclePose, L: str, R: str) -> float:
    """dφ_S/dφ: suspension roll (s02, wheel-centre line) per degree of vehicle roll, along the tangent."""
    def phis(sign: float) -> float:
        cs = []
        for nm in (L, R):
            s = vp.corners[nm]
            c = vm.corners[nm]
            X = c.model.system.state(s.q + sign * EPS * s.qd_motion["roll"])
            cs.append(c.to_vehicle(X.pt("WC")))
        return math.atan2(cs[1][2] - cs[0][2], cs[0][1] - cs[1][1])
    return math.degrees(phis(1.0) - phis(-1.0)) / (2 * EPS)


def _steer_outputs(vp: VehiclePose, axle: str, cl: Mapping[str, float], cr: Mapping[str, float],
                   straight: VehiclePose | None) -> dict[str, float]:
    """Ackermann (s04 rule) from straight ahead at the same body motion, steering-wheel angle and ratio."""
    vm = vp.vehicle
    L, R = vm.axle_corners(axle)
    out: dict[str, float] = {}
    rack = vp.motion.rack_mm
    dl, dr = cl["ground_steer_deg"], cr["ground_steer_deg"]
    if rack == 0.0:
        d0l, d0r = dl, dr
    else:
        st = straight or solve_motion(vm, VehicleMotion(vp.motion.heave_mm, vp.motion.roll_deg, vp.motion.pitch_deg,
                                                        0.0), vp, only=(L, R))
        if st.corners[L].ok and st.corners[R].ok:
            d0l = corner_wheels(vm, st.corners[L])[1].steer_deg
            d0r = corner_wheels(vm, st.corners[R])[1].steer_deg
        else:
            d0l = d0r = math.nan
    _, gl = corner_wheels(vm, vp.corners[L])
    _, gr = corner_wheels(vm, vp.corners[R])
    T = float(np.linalg.norm((gl.steer_axis_ground_point - gr.steer_axis_ground_point)[:2]))
    Lw = vm.wheelbase_mm
    out["delta_left_deg"], out["delta_right_deg"] = dl - d0l, dr - d0r
    out["ackermann_pct"] = ackermann_percent(math.radians(dl - d0l), math.radians(dr - d0r), T, Lw)
    out["ackermann_pct_absolute"] = ackermann_percent(math.radians(dl), math.radians(dr), T, Lw)
    out["steer_axis_track_mm"] = T
    if vm.c_factor:
        k = 360.0 / vm.c_factor
        out["steering_wheel_angle_deg"] = k * rack
        dm = 0.5 * (cl["ground_steer_deg_per_rack"] + cr["ground_steer_deg_per_rack"])
        out["steering_ratio"] = k / dm if dm != 0 else math.nan
    return out


# ------------------------------------------------------------------------------------------------ vehicle

def _line_x_z(P: Arr, ic_point: Arr | None, vP: Arr) -> Arr:
    """Homogeneous side-view line (X, Z) through the contact point along the swing direction ⟂ v_P."""
    a = np.array([P[0], P[2], 1.0])
    # direction of the line contact -> SVIC is perpendicular to v_P in the x-z plane
    d = np.array([-vP[2], vP[0]])
    b = np.array([P[0] + d[0], P[2] + d[1], 1.0])
    return np.cross(a, b)


def vehicle_outputs(vp: VehiclePose, cg_x_mm: float | None = None) -> dict[str, float]:
    """Vehicle channels: wheelbase (left, right) and its change, roll axis (inclination, height at the CG x),
    pitch centre per side (homogeneous intersection of the front and rear side-view lines)."""
    vm = vp.vehicle
    out: dict[str, float] = {}
    if not vp.ok:
        return out
    kin = {k: _contact_kin(vm, vp.corners[k]) for k in CORNERS}
    for side, (f, r) in (("left", ("FL", "RL")), ("right", ("FR", "RR"))):
        wb = float(kin[f][0][0] - kin[r][0][0])
        out[f"wheelbase_{side}_mm"] = wb
        lf = _line_x_z(kin[f][0], None, kin[f][1])
        lr = _line_x_z(kin[r][0], None, kin[r][1])
        K = np.cross(lf, lr)
        if abs(K[2]) > 1e-9 * float(np.linalg.norm(K[:2])):
            out[f"pitch_centre_{side}_x_mm"], out[f"pitch_centre_{side}_z_mm"] = float(K[0] / K[2]), float(K[1] / K[2])
            out[f"pitch_centre_{side}_at_infinity"] = 0.0
        else:
            out[f"pitch_centre_{side}_x_mm"] = out[f"pitch_centre_{side}_z_mm"] = math.nan
            out[f"pitch_centre_{side}_at_infinity"] = 1.0
    out["wheelbase_change_mm"] = 0.5 * (out["wheelbase_left_mm"] + out["wheelbase_right_mm"]) - vm.wheelbase_mm
    fa, ra = axle_outputs(vp, "front"), axle_outputs(vp, "rear")
    if fa and ra and math.isfinite(fa["krc_z_mm"]) and math.isfinite(ra["krc_z_mm"]):
        xf = 0.5 * (kin["FL"][0][0] + kin["FR"][0][0])
        xr = 0.5 * (kin["RL"][0][0] + kin["RR"][0][0])
        out["roll_axis_angle_deg"] = math.degrees(math.atan2(fa["krc_z_mm"] - ra["krc_z_mm"], xf - xr))
        xc = vm.ref_point[0] if cg_x_mm is None else cg_x_mm
        t = (xc - xr) / (xf - xr)
        out["roll_axis_height_at_cg_mm"] = ra["krc_z_mm"] + t * (fa["krc_z_mm"] - ra["krc_z_mm"])
        out["roll_axis_y_at_cg_mm"] = ra["krc_y_mm"] + t * (fa["krc_y_mm"] - ra["krc_y_mm"])
    return out


def roll_centre_migration(vm: VehicleModel, motion: VehicleMotion, axle: str, dphi_deg: float = 0.05,
                          start: VehiclePose | None = None) -> dict[str, float]:
    """dY_K/dφ and dZ_K/dφ (mm/deg, body frame) of an axle's KRC at ``motion``, by central differences of
    re-solved poses at roll ± ``dphi_deg`` (s03 "Roll-centre migration")."""
    vals = []
    for s in (+1.0, -1.0):
        m = VehicleMotion(motion.heave_mm, motion.roll_deg + s * dphi_deg, motion.pitch_deg, motion.rack_mm)
        vp = solve_motion(vm, m, start)
        a = axle_outputs(vp, axle)
        if not a:
            return {"krc_y_per_roll": math.nan, "krc_z_per_roll": math.nan}
        vals.append((a["krc_y_mm"], a["krc_z_mm"], a["krc_ground_y_mm"], a["krc_ground_z_mm"]))
    (yp, zp, gyp, gzp), (ym, zm, gym, gzm) = vals
    h = 2 * dphi_deg
    return {"krc_y_per_roll": (yp - ym) / h, "krc_z_per_roll": (zp - zm) / h,
            "krc_ground_y_per_roll": (gyp - gym) / h, "krc_ground_z_per_roll": (gzp - gzm) / h}


def pose_channels(vp: VehiclePose, anti: AntiConfig | None = None, cg_x_mm: float | None = None,
                  gradients: bool = True) -> dict[str, float]:
    """All channels of a pose as one flat dict: '<corner>.<ch>', '<axle>.<ch>' and vehicle '<ch>'."""
    out: dict[str, float] = {}
    if vp.vehicle.axle_ends:                                  # solid axles / twist beams as ends (parity 2)
        return _mixed_pose_channels(vp, anti, cg_x_mm, gradients)
    for k in CORNERS:
        for ch, v in corner_outputs(vp, k, gradients).items():
            out[f"{k}.{ch}"] = v
    for ax in ("front", "rear"):
        for ch, v in axle_outputs(vp, ax, anti).items():
            out[f"{ax}.{ch}"] = v
        if ax in vp.vehicle.arbs:                               # bar twist, torque, linkage ratio (suspkin.arb)
            from suspkin.arb.kinematics import axle_arb_outputs
            for ch, v in axle_arb_outputs(vp.vehicle.arbs[ax], vp, ax).items():
                out[f"{ax}.{ch}"] = v
    out.update(vehicle_outputs(vp, cg_x_mm))
    return out


def _mixed_pose_channels(vp: VehiclePose, anti: AntiConfig | None, cg_x_mm: float | None,
                         gradients: bool) -> dict[str, float]:
    """``pose_channels`` of a car with an axle-level end (parity 2): the corner wheels and corner axle as before;
    the axle end's wheels and axle channels from ``axle_end.axle_end_channels``; vehicle channels: wheelbase per side
    from the contact points and its change, and the roll axis from the two axles' roll centres (a corner axle's
    kinematic RC, an axle end's own roll centre); the pitch centre per side (s03), the intersection of the front and rear
    side-view lines, each from a contact point perpendicular to its velocity: a corner wheel's rack-fixed bump motion,
    an axle wheel's heave motion (the line through the axle's SVIC, ``<axle>.axle.svic_*``; D62)."""
    from suspkin.vehicle.axle_end import axle_end_channels
    vm = vp.vehicle
    out: dict[str, float] = {}
    for k in CORNERS:
        if k in vp.corners:
            for ch, v in corner_outputs(vp, k, gradients).items():
                out[f"{k}.{ch}"] = v
    for ax in ("front", "rear"):
        if ax in vm.axle_ends:
            sol = vp.axle_ends.get(ax)
            if sol is not None:
                out.update(axle_end_channels(vm, sol, vp.motion, gradients))
            continue
        if not all(vp.corners[k].ok for k in vm.axle_corners(ax)):
            continue
        for ch, v in axle_outputs(vp, ax, anti).items():
            out[f"{ax}.{ch}"] = v
        if ax in vm.arbs:
            from suspkin.arb.kinematics import axle_arb_outputs
            for ch, v in axle_arb_outputs(vm.arbs[ax], vp, ax).items():
                out[f"{ax}.{ch}"] = v
    if not vp.ok:
        return out
    for side, (f, r) in (("left", ("FL", "RL")), ("right", ("FR", "RR"))):
        if f"{f}.cp_x_mm" in out and f"{r}.cp_x_mm" in out:
            out[f"wheelbase_{side}_mm"] = out[f"{f}.cp_x_mm"] - out[f"{r}.cp_x_mm"]
    from suspkin.vehicle.axle_end import axle_wheel_contact_kin

    def kin(w: str) -> tuple[Arr, Arr]:
        for ax, end in vm.axle_ends.items():
            if w in end.wheels:
                return axle_wheel_contact_kin(vm, vp.axle_ends[ax], w, vp.motion)
        P, vP, _, _ = _contact_kin(vm, vp.corners[w])
        return P, vP
    for side, (f, r) in (("left", ("FL", "RL")), ("right", ("FR", "RR"))):
        try:
            (Pf, vf), (Pr, vr) = kin(f), kin(r)
        except (KeyError, AttributeError):
            continue
        K = np.cross(_line_x_z(Pf, None, vf), _line_x_z(Pr, None, vr))
        if abs(K[2]) > 1e-9 * float(np.linalg.norm(K[:2])):
            out[f"pitch_centre_{side}_x_mm"], out[f"pitch_centre_{side}_z_mm"] = float(K[0] / K[2]), float(K[1] / K[2])
            out[f"pitch_centre_{side}_at_infinity"] = 0.0
        else:
            out[f"pitch_centre_{side}_x_mm"] = out[f"pitch_centre_{side}_z_mm"] = math.nan
            out[f"pitch_centre_{side}_at_infinity"] = 1.0
    if "wheelbase_left_mm" in out and "wheelbase_right_mm" in out:
        out["wheelbase_change_mm"] = 0.5 * (out["wheelbase_left_mm"] + out["wheelbase_right_mm"]) - vm.wheelbase_mm
    zf, zr = out.get("front.krc_z_mm", math.nan), out.get("rear.krc_z_mm", math.nan)
    if math.isfinite(zf) and math.isfinite(zr):
        xf = 0.5 * (out["FL.cp_x_mm"] + out["FR.cp_x_mm"])
        xr = 0.5 * (out["RL.cp_x_mm"] + out["RR.cp_x_mm"])
        out["roll_axis_angle_deg"] = math.degrees(math.atan2(zf - zr, xf - xr))
        xc = vm.ref_point[0] if cg_x_mm is None else cg_x_mm
        t = (xc - xr) / (xf - xr)
        out["roll_axis_height_at_cg_mm"] = zr + t * (zf - zr)
        out["roll_axis_y_at_cg_mm"] = out["rear.krc_y_mm"] + t * (out["front.krc_y_mm"] - out["rear.krc_y_mm"])
    return out


def anti_config_for(vm: VehicleModel, data: Mapping[str, Any] | None = None) -> AntiConfig | None:
    """AntiConfig from the vehicle data (CG height, ``brake_reaction`` / ``drive_reaction`` / ``drive`` and the brake
    and drive shares, ``outputs.instant.anti_config_from_vehicle``) and the geometric wheelbase; without layout keys
    outboard brakes and rear hub motors (phase 1b assumptions, stated in ``layout``). None when the CG height is
    unknown."""
    from suspkin.outputs.instant import anti_config_from_vehicle
    d = dict(vm.vehicle_data)
    d.update(data or {})
    return anti_config_from_vehicle(d, wheelbase_mm=vm.wheelbase_mm)


__all__ = ["corner_outputs", "axle_outputs", "vehicle_outputs", "pose_channels", "roll_centre_migration",
           "gerrard_mbs_crc", "CombinedRollCentre", "corner_wheels", "corner_gradients", "anti_config_for",
           "Status"]
