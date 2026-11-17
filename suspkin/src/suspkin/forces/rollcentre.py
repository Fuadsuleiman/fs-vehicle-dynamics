"""Force-based roll centre, jacking and the Morse & Starkey half-vehicle (s03 "Force-based roll centre (SAE
J670e)", "Morse & Starkey force-based roll centre model", "Jacking", "When the definitions agree"; s09
"Force-based roll centre", "Jacking forces").

Frames: body frame of reference (Gerrard's BFOR, s03), ISO axes, z = 0 the static ground, left wheel at +y. The
right wheel is the left template mirrored (s01). Lateral tyre forces F_y,i are ISO (+y = left), from the ground on
the tyre. A left turn has a_y > 0, rolls the body right side down (φ > 0) and makes the right wheel the outer one.

Three FBRC routes, cross-checked in the tests:

* **3-D link loads** (s09): the lateral scrub rate s_i = dy_P/dz_P of each wheel from a locked-spring link-load solve
  with a lateral load at P, s_i = MR_i F_s,c,i / F_y,i; then h = T(k_L F_yR s_R − k_R F_yL s_L)/((k_L + k_R) F_Y)
  with F_Y = −(F_yL + F_yR) the lateral force on the sprung mass;
* **2-D moment form** (s03 steps 2–4): link force on the body along each swing-arm line, f_i = F_y,i (1, −s_i)
  (the line is normal to the contact-point path; s_i from the velocity solution), M_x about (Y_ref, 0) and
  H = −M_x/R_y;
* **Dixon's closed form** (s03, Dixon eqs 8.4.4–8.4.5): H = H_GRC − B F_LJ/F_Y with the KRC (B, H_GRC).

Jacking per wheel (s09): F_J = F_vert − MR·F_s,c/(dz_P/dz_W) from the link loads (F_vert the vertical load into the
upright), checked by the virtual-power form −(F_x v_x + F_y v_y)/v_z; positive up on the body, body axes,
unsprung weight excluded. Gerrard's closed forms use his corrected constants (2mg in eq 5, s03 step 5).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

from suspkin.constants import G_STANDARD
from suspkin.forces.structure import M_MIRROR, CornerLoads, PatchLoad, TorqueReaction, _jsonable, corner_loads
from suspkin.model.corner import CornerModel
from suspkin.outputs.axle import kinematic_roll_centre
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.status import Status

Arr = NDArray[np.float64]
G = G_STANDARD                 # standard gravity (suspkin.constants), was 9.81 (audit physics #6)


# ----------------------------------------------------------------------------------------------------- per wheel

@dataclass(frozen=True)
class WheelForceState:
    """One wheel at a pose, vehicle frame of its side (mm, N): contact point P, its velocity v_P per unit
    wheel-centre bump (upright-fixed point), upright ω per unit bump, MR (per wheel-centre bump), the scrub rate
    s = v_y/v_z (kinematic) and s from the link loads (locked spring, lateral load at P)."""

    side: str
    bump_mm: float
    P: Arr
    v_P: Arr
    omega: Arr
    motion_ratio: float
    scrub_rate_kinematic: float
    scrub_rate_link_loads: float
    status: Status


def wheel_force_state(model: CornerModel, pose: Pose, side: str, bracket: str = "truss") -> WheelForceState:
    """Kinematic and link-load scrub rates of one wheel (s09: the two must agree)."""
    if not pose.ok:
        nan3 = np.full(3, np.nan)
        return WheelForceState(side, math.nan, nan3, nan3, nan3, math.nan, math.nan, math.nan, pose.status)
    w, tw = pose.wheel(), pose.twist()
    P, vP, om = w.contact_point, tw.velocity_at(w.contact_point), tw.omega
    mo = motion_outputs(model, pose.q, pose.bump())
    unit = PatchLoad(force=(0.0, 1000.0, 0.0))
    r = corner_loads(model, pose.q, unit, kappa_design=math.inf, bracket=bracket)
    s_ll = mo.motion_ratio * r.spring_force_compression_N / 1000.0 / float(vP[2])
    s_k = float(vP[1] / vP[2])
    if side == "right":
        P, vP, om = M_MIRROR @ P, M_MIRROR @ vP, -(M_MIRROR @ om)
        s_k, s_ll = -s_k, -s_ll
    z = float(model.system.state(pose.q).pt("WC")[2]) - model.design_driver_values.get("wheel_centre_z", 0.0)
    return WheelForceState(side, z, P, vP, om, mo.motion_ratio, s_k, s_ll, r.status)


# ----------------------------------------------------------------------------------------------------- FBRC

@dataclass
class ForceRollCentre:
    """Force-based roll centre of an axle for given lateral tyre forces (body frame, mm, N).

    ``h_link_loads`` is the s09 3-D route, ``h_moment`` the s03 2-D moment form on the vertical Y = ``y_ref``,
    ``h_dixon`` Dixon's closed form; ``krc_y``/``krc_z`` the kinematic RC at the same poses (NaN at infinity).
    ``jacking_*`` are F_J per wheel and per axle, positive up on the body (N). ``fy`` are the lateral tyre forces
    used (the split is always reported, s03)."""

    fy_left: float
    fy_right: float
    y_ref: float
    h_link_loads: float
    h_moment: float
    h_dixon: float
    krc_y: float
    krc_z: float
    jacking_left: float
    jacking_right: float
    jacking_axle: float
    net_link_vertical: float
    s_left: float
    s_right: float
    status: Status
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary."""
        return _jsonable(asdict(self))


def force_roll_centre(left: WheelForceState, right: WheelForceState, fy_left: float, fy_right: float,
                      k_left: float = 1.0, k_right: float = 1.0, y_ref: float = 0.0) -> ForceRollCentre:
    """FBRC by the three routes of the module docstring for lateral tyre forces ``fy_left``, ``fy_right`` (N, ISO).

    ``k_left``/``k_right`` are the wheel rates for the s09 equal-deflection condition (only their ratio matters).
    Returns DIVIDE_BY_ZERO when the net lateral force is zero (FBRC undefined, s03 step 4)."""
    st = Status.OK if left.status.ok and right.status.ok else Status.SUBROUTINE_FAILED
    sL, sR = left.scrub_rate_link_loads, right.scrub_rate_link_loads
    T = float(left.P[1] - right.P[1])
    FY = -(fy_left + fy_right)                       # force on the sprung mass (s09)
    Ry = fy_left + fy_right
    nan = math.nan
    jl, jr = -fy_left * sL, -fy_right * sR
    if abs(Ry) < 1e-12 or st is not Status.OK:
        return ForceRollCentre(fy_left, fy_right, y_ref, nan, nan, nan, nan, nan, jl, jr, jl + jr, nan, sL, sR,
                               Status.DIVIDE_BY_ZERO if st.ok else st, ["no net lateral force: FBRC undefined"])
    # s09 gives the height above the contact-point line; add the mean patch height (body frame, static ground z = 0)
    h3 = T * (k_left * fy_right * sR - k_right * fy_left * sL) / ((k_left + k_right) * FY) + 0.5 * float(
        left.P[2] + right.P[2])
    # 2-D moment form with the kinematic scrub rates (line normal to the contact path)
    fz = {"L": -fy_left * left.scrub_rate_kinematic, "R": -fy_right * right.scrub_rate_kinematic}
    Mx = ((left.P[1] - y_ref) * fz["L"] - left.P[2] * fy_left) + \
        ((right.P[1] - y_ref) * fz["R"] - right.P[2] * fy_right)
    hm = -float(Mx) / Ry
    rc = kinematic_roll_centre(left.P, left.v_P, left.omega, right.P, right.v_P, right.omega)
    FLJ = fz["L"] + fz["R"]
    hd = (rc.z + (y_ref - rc.y) * FLJ / Ry) if not rc.at_infinity else nan
    notes = [f"lateral split F_yL : F_yR = {fy_left:.6g} : {fy_right:.6g} N (stated, s03)"]
    if rc.at_infinity:
        notes.append("KRC at infinity (parallel swing-arm lines): Dixon's closed form undefined, moment form used")
    return ForceRollCentre(fy_left, fy_right, y_ref, float(h3), hm, float(hd), rc.y, rc.z, jl, jr, jl + jr,
                           float(FLJ), sL, sR, Status.OK, notes)


# ----------------------------------------------------------------------------------------------------- Gerrard

def gerrard_force_ratio(a_g: float, H: float, T: float) -> float:
    """n = F_outer/F_inner = (T + 2aH)/(T − 2aH) (Gerrard Fig 8; s03 jacking step 1). Lengths in one unit."""
    return (T + 2 * a_g * H) / (T - 2 * a_g * H)


def gerrard_jacking_eq13(F_o: float, F_i: float, RCH: float, RCM: float, b_o: float, b_i: float, T: float) -> float:
    """F_J = (2/T)[(F_o − F_i)RCH + (RCM − 1)(F_o b_o − F_i b_i)] (Gerrard eqs 13–14, s03 step 2)."""
    return 2.0 / T * ((F_o - F_i) * RCH + (RCM - 1.0) * (F_o * b_o - F_i * b_i))


def gerrard_jacking_eq15(m: float, a_g: float, H: float, RCH: float, T: float, G_rad_per_g: float, RCM: float,
                         g: float = G) -> float:
    """F_J = m g a² [4H·RCH/T² + G(RCM − 1)] (Gerrard eq 15, s03 step 3). SI: kg, m, rad/g -> N."""
    return m * g * a_g ** 2 * (4 * H * RCH / T ** 2 + G_rad_per_g * (RCM - 1.0))


def gerrard_roll_gain_eq5(m: float, H: float, RCH: float, T: float, K_WR: float, g: float = G) -> float:
    """G = 2 m g (H − RCH)/(T² K_WR), rad/g, with m the axle sprung mass and K_WR per wheel (Gerrard eq 5 with the
    corrected 2mg; the paper prints 4mg, s03 step 5 / s13 errata). SI units."""
    return 2.0 * m * g * (H - RCH) / (T ** 2 * K_WR)


def gerrard_zero_jacking_rcm(H: float, RCH: float, T: float, G_rad_per_g: float) -> float:
    """RCM for zero jacking, −4H·RCH/(G T²) (Gerrard eq 20, s03 step 6)."""
    return -4.0 * H * RCH / (G_rad_per_g * T ** 2)


def gerrard_cog_rise(F_J: float, K_WR: float) -> float:
    """Δz_CoG = F_J/(2 K_WR) (Gerrard eq 17, s03 step 4), in the length unit of K_WR."""
    return F_J / (2.0 * K_WR)


# ----------------------------------------------------------------------------------------------------- Morse & Starkey

@dataclass
class HalfVehicleState:
    """Converged Morse & Starkey half-vehicle state (s03 "Morse & Starkey"; body frame, mm, N, deg).

    ``z_left``/``z_right`` wheel-centre bumps relative to the body; ``roll_deg`` body roll (right side down +);
    ``cg_rise_mm`` CG height change above the ground; tyre loads in the ground frame; ``spring_force_*`` spring
    compression forces; ``fbrc`` at the converged state; ``iterations`` and the final relative change."""

    a_y_g: float
    z_left: float
    z_right: float
    roll_deg: float
    cg_rise_mm: float
    fz_left: float
    fz_right: float
    fy_left: float
    fy_right: float
    spring_force_left: float
    spring_force_right: float
    fbrc: ForceRollCentre | None
    iterations: int
    change: float
    status: Status
    message: str = ""
    loads_left: CornerLoads | None = None
    loads_right: CornerLoads | None = None

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary (corner loads included)."""
        d = {k: v for k, v in self.__dict__.items() if k not in ("fbrc", "loads_left", "loads_right")}
        d["fbrc"] = self.fbrc.to_dict() if self.fbrc else None
        d["loads_left"] = self.loads_left.to_dict() if self.loads_left else None
        d["loads_right"] = self.loads_right.to_dict() if self.loads_right else None
        return _jsonable(d)


@dataclass(frozen=True)
class HalfVehicle:
    """Inputs of the Morse & Starkey half-vehicle (one symmetric axle). ``sprung_mass_kg`` is the sprung mass
    carried by this axle, ``cg_height_mm`` its height above the static ground, ``unsprung_mass_kg`` per wheel (its
    centre at the wheel centre), ``spring_rate`` N/mm (linear, the static force supports the static load at the
    design pose), ``split`` the lateral tyre-force split: 'proportional' (to vertical load, Gerrard), 'equal', or a
    float = right-wheel share. ``update_cg``: move the CG with the body (lateral shift, the pendulum term); False
    keeps it at its static body position (Morse & Starkey eq 8 / Gerrard eq 5 assumption)."""

    sprung_mass_kg: float
    cg_height_mm: float
    spring_rate: float
    unsprung_mass_kg: float = 0.0
    split: str | float = "proportional"
    update_cg: bool = True
    g: float = G
    bracket: str = "truss"


def _rot(phi: float) -> Arr:
    c, s = math.cos(phi), math.sin(phi)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def morse_starkey(model: CornerModel, hv: HalfVehicle, a_y_g: float, tol: float = 1e-6, max_iter: int = 200,
                  reaction: TorqueReaction | None = None) -> HalfVehicleState:
    """Steady-state cornering of a symmetric axle by the Morse & Starkey procedure (s03, steps 1–7).

    1. static: equal vertical loads; the static spring force F_s0 is the locked-spring load at design;
    2. apply the lateral force W a_y at the CG; vertical tyre loads from moment balance about the left patch in the
       ground frame (Morse & Starkey eqs 11–13; unsprung masses at their wheel centres);
    3. lateral tyre forces by the split (no tyre data: 'proportional' is Gerrard's assumption);
    4. resolve into spring and link loads by the 3-D link-load solve of each corner (replaces θ_l, θ_r);
    5. displace: each wheel bump z_i until the spring force F_s0 + k (ℓ0 − ℓ(z_i)) equals the required load;
    6. update contact points, roll, CG and force directions at the new poses;
    7. iterate until every spring and link force changes by < ``tol`` relative and roll by < ``tol`` rad (s03).

    Rigid tyres. Returns NOT_CONVERGED after ``max_iter`` or the failing pose status; never raises."""
    reaction = reaction or TorqueReaction()
    W_s = hv.sprung_mass_kg * hv.g
    W_u = hv.unsprung_mass_kg * hv.g
    k = hv.spring_rate
    # static spring force at design
    p0 = solve_pose(model)
    if not p0.ok:
        return _hv_failed(a_y_g, p0.status, "design pose did not solve")
    s_d0 = model.system.state(p0.q).sc("s_d")
    stat = corner_loads(model, p0.q, PatchLoad(force=(0.0, 0.0, 0.5 * W_s + W_u), body_force=(0.0, 0.0, -W_u)),
                        reaction=reaction, kappa_design=math.inf, bracket=hv.bracket)
    F_s0 = stat.spring_force_compression_N
    z = {"left": 0.0, "right": 0.0}
    poses: dict[str, Pose] = {}
    prev: Arr | None = None
    phi_prev = 0.0
    change = math.inf
    out = None
    for it in range(1, max_iter + 1):
        for sd in ("left", "right"):
            pz = solve_pose(model, poses[sd].q if sd in poses else None, wheel_centre_z=z[sd])
            if not pz.ok:
                return _hv_failed(a_y_g, pz.status, f"{sd} wheel pose at bump {z[sd]:.3f} mm did not solve")
            poses[sd] = pz
        ws = {sd: wheel_force_state(model, poses[sd], sd, hv.bracket) for sd in ("left", "right")}
        PL, PR = ws["left"].P, ws["right"].P
        phi = math.atan2(PR[2] - PL[2], PL[1] - PR[1])
        Rg = _rot(phi)
        G_g = Rg @ (np.array([0.0, 0.0, hv.cg_height_mm]) - PL)
        if not hv.update_cg:                        # CG kept at its static position relative to the patches
            G_g = np.array([0.0, -0.5 * (PL[1] - PR[1]), hv.cg_height_mm - 0.5 * (PL[2] + PR[2])])
        yR = float((Rg @ (PR - PL))[1])
        Cl = Rg @ (model.system.state(poses["left"].q).pt("WC") - PL)
        Cr = Rg @ (M_MIRROR @ model.system.state(poses["right"].q).pt("WC") - PL)
        Mx = sum(-W * c[1] + W * a_y_g * c[2] for W, c in ((W_s, G_g), (W_u, Cl), (W_u, Cr)))
        NR = -Mx / yR
        NL = W_s + 2 * W_u - NR
        Ytot = (W_s + 2 * W_u) * a_y_g
        if hv.split == "proportional":
            SR = Ytot * NR / (NL + NR)
        elif hv.split == "equal":
            SR = 0.5 * Ytot
        else:
            SR = float(hv.split) * Ytot
        SL = Ytot - SR
        fu_g = np.array([0.0, -W_u * a_y_g, -W_u])  # unsprung gravity + inertia, ground frame
        req, loads = {}, {}
        for sd, N, S_ in (("left", NL, SL), ("right", NR, SR)):
            Fb = Rg.T @ np.array([0.0, S_, N])
            fub = Rg.T @ fu_g
            r = corner_loads(model, poses[sd].q, PatchLoad(force=tuple(Fb), body_force=tuple(fub)), side=sd,
                             reaction=reaction, kappa_design=math.inf, bracket=hv.bracket)
            if not r.ok:
                return _hv_failed(a_y_g, r.status, f"{sd} corner loads: {r.message}")
            req[sd], loads[sd] = r.spring_force_compression_N, r
        vec = np.array([req["left"], req["right"]] + [m.axial_N for sd in ("left", "right")
                                                       for m in loads[sd].members if m.kind == "two_force"])
        if prev is not None:
            change = float(np.max(np.abs(vec - prev) / np.maximum(np.abs(vec), 1.0)))
            if change < tol and abs(phi - phi_prev) < tol:
                fb = force_roll_centre(ws["left"], ws["right"], float((Rg.T @ [0, SL, NL])[1]),
                                       float((Rg.T @ [0, SR, NR])[1]), k, k)
                cg_now = Rg @ (np.array([0.0, 0.0, hv.cg_height_mm]) - PL)
                out = HalfVehicleState(a_y_g, z["left"], z["right"], math.degrees(phi),
                                       float(cg_now[2] - hv.cg_height_mm), NL, NR, SL, SR, req["left"],
                                       req["right"], fb, it, change, Status.OK, "", loads["left"], loads["right"])
                return out
        prev, phi_prev = vec, phi
        for sd in ("left", "right"):
            ell = model.system.state(poses[sd].q).sc("s_d")
            F_have = F_s0 + k * (s_d0 - ell)
            MR = ws[sd].motion_ratio
            z[sd] += (req[sd] - F_have) / (k * MR)   # dF_spring/dz_W = k MR
    return _hv_failed(a_y_g, Status.NOT_CONVERGED, f"no convergence in {max_iter} iterations (change {change:.2e})")


def _hv_failed(a: float, st: Status, msg: str) -> HalfVehicleState:
    nan = math.nan
    return HalfVehicleState(a, nan, nan, nan, nan, nan, nan, nan, nan, nan, nan, None, 0, nan, st, msg)
