"""Full-vehicle equations of motion (Kane's method on a reduced multibody model) and the fixed-step integrator.

Bodies and generalised speeds u (14):

* the sprung mass, 6 DOF: velocity of its CG V and angular velocity ω, both in body components (x forward, y left,
  z up, s01); attitude R (body → world) and CG position X in the world (z up, flat ground or a road profile);
* four unsprung masses, one DOF each: the wheel-centre bump s_i (m, + up relative to the body) along the corner's
  kinematic path W_i(s, rack) from the engine's maps (``dynamics.maps``); each is a point mass at the wheel centre;
* four wheel spins Ω_i (rad/s, about the left-pointing spin axis a_i, relative to the body): the wheel (spin inertia
  J_w) and, for hub motors, the motor rotor (J_r, coaxial, spinning at G Ω through the reduction G), so the spin
  equation sees J_w + G² J_r while the gyroscopic angular momentum is (J_w + J_r)(a·ω) + (J_w + G J_r) Ω; a motor
  on the body (inboard motors, a diff) adds its reflected inertia J_body = G² J_rotor to the spin equation only
  (its rotor is not on the upright, so it carries no gyroscopic momentum there);
* steering is kinematic: the rack travel (mm) is an input (driver or rig), the corner maps carry its effect.

The absolute velocity of unsprung mass i is v_i = V + ω × ρ_i + W_s,i ṡ_i (ρ_i = W_i − r_cg); its acceleration adds
the bias b_i = ω × V + ω × (ω × ρ_i) + 2 ω × W_s,i ṡ_i + W_ss,i ṡ_i². The wheel's angular velocity is
ω + Ω⊥,i ṡ_i + Ω_i a_i, with Ω⊥ the upright rotation per bump without its spin component. Kane's equations
M(q) u̇ = Q − C(q, u) are assembled exactly for this model (the 14 × 14 mass matrix of the sprung body, the four
point masses and the four spin inertias, and every velocity-product term), so with no damping and no tyre slip the
total energy is conserved (``energy``; tested).

Generalised forces Q:

* tyre forces at the contact point P (the lowest point of the wheel disc on the road, R0 − penetration from the
  wheel centre along the wheel plane): Fz = Cz ρ + Kz ρ̇ (≥ 0) along the road normal, Fx, Fy from the MF 5.2 tyre at
  the relaxed slips, Mx, Mz, My; the partial velocity of the tyre material point gives the jacking (force-based
  roll-centre and anti) terms on s_i: Q_s = (W_s + Ω⊥ × (P − W))·F + Ω⊥·M;
* springs, dampers and stops along the damper: Q_s = F (dL/ds) (F compression +), the ARB through the exact lever
  angle: Q_s,L = −K (θ_L − θ_R) θ_s,L, Q_s,R = +K (θ_L − θ_R) θ_s,R;
* gravity, aero (downforce at the axle lines, drag at its height), drive and brake torques on Ω_i with the reaction
  on the upright (outboard: Q_s −= T (Ω·a)) or the body (inboard).

Tyre transients: first-order relaxation of the slips (Pacejka 2006 §7.2 "straight tangent" model, the MF5.2
σκ, σα): du/dt + |V_cx| u/σκ = −V_sx, κ′ = u/σκ; dv/dt + |V_cx| v/σα = V_cy, tan α′ = v/σα; integrated exactly over
the step. Below VXLOW a damping term is added to the slips (MF-Tyre's low-speed treatment).

Integrator: semi-implicit (symplectic) Euler at a fixed step (default 1 ms): u ← u + h M⁻¹(Q − C), then the
positions from the new velocities, the attitude by the exponential map of ω h.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.elements import Aero, Brakes, DamperTable, Powertrain, Stops
from suspkin.constants import G_STANDARD
from suspkin.dynamics.maps import CarMaps
from suspkin.tyre import MF52Tyre

Arr = NDArray[np.float64]
G = G_STANDARD
NAMES = ("FL", "FR", "RL", "RR")


def _cross(a: Arr, b: Arr) -> Arr:
    """Row-wise cross product of (n, 3) arrays (a 3-vector broadcasts against the rows)."""
    out = np.empty(b.shape if a.ndim == 1 else a.shape)
    if a.ndim == 1:
        a0, a1, a2 = float(a[0]), float(a[1]), float(a[2])
    else:
        a0, a1, a2 = a[:, 0], a[:, 1], a[:, 2]
    if b.ndim == 1:
        b0, b1, b2 = float(b[0]), float(b[1]), float(b[2])
    else:
        b0, b1, b2 = b[:, 0], b[:, 1], b[:, 2]
    out[:, 0] = a1 * b2 - a2 * b1
    out[:, 1] = a2 * b0 - a0 * b2
    out[:, 2] = a0 * b1 - a1 * b0
    return out


def _c3(a: Arr, b: Arr) -> Arr:
    """Cross product of two 3-vectors."""
    a0, a1, a2 = float(a[0]), float(a[1]), float(a[2])
    b0, b1, b2 = float(b[0]), float(b[1]), float(b[2])
    return np.array((a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0))


def _dot(a: Arr, b: Arr) -> Arr:
    return (a * b).sum(1)


def _norm_rows(a: Arr) -> Arr:
    return a / np.sqrt(_dot(a, a))[:, None]


def rot_exp(w: Arr) -> Arr:
    """Rotation matrix exp([w]×) (Rodrigues)."""
    x, y, z = float(w[0]), float(w[1]), float(w[2])
    th = math.sqrt(x * x + y * y + z * z)
    if th < 1e-12:
        return np.array(((1.0, -z, y), (z, 1.0, -x), (-y, x, 1.0)))
    x, y, z = x / th, y / th, z / th
    s, c = math.sin(th), 1.0 - math.cos(th)
    return np.array(((1 - c * (y * y + z * z), -s * z + c * x * y, s * y + c * x * z),
                     (s * z + c * x * y, 1 - c * (x * x + z * z), -s * x + c * y * z),
                     (-s * y + c * x * z, s * x + c * y * z, 1 - c * (x * x + y * y))))


def _skew(v: Arr) -> Arr:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def euler_from_R(R: Arr) -> tuple[float, float, float]:
    """(roll φ, pitch θ, yaw ψ) in rad of R = Rz(ψ) Ry(θ) Rx(φ) (ISO 8855: roll right side down +, pitch nose down
    +, yaw left +)."""
    th = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    phi = math.atan2(R[2, 1], R[2, 2])
    psi = math.atan2(R[1, 0], R[0, 0])
    return phi, th, psi


def R_from_euler(phi: float, th: float, psi: float) -> Arr:
    cf, sf, ct, st, cp, sp = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
    Rx = np.array([[1, 0, 0], [0, cf, -sf], [0, sf, cf]])
    Ry = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
    Rz = np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


@dataclass
class Road:
    """Road height z(x, y) (m) and its gradient; flat by default. ``profile`` maps (x, y) arrays to (z, dz/dx,
    dz/dy)."""

    profile: Callable[[Arr, Arr], tuple[Arr, Arr, Arr]] | None = None
    #: vertical velocity of a moving surface (m/s) at (x, y), e.g. a 4-post rig's posts (``dynamics.rig``)
    rate: Callable[[Arr, Arr], Arr] | None = None

    def at(self, x: Arr, y: Arr) -> tuple[Arr, Arr]:
        """(height (4,), unit normal (4, 3))."""
        if self.profile is None:
            return np.zeros(len(x)), _N_FLAT
        z, gx, gy = self.profile(x, y)
        n = np.stack((-gx, -gy, np.ones_like(gx)), axis=-1)
        return z, _norm_rows(n)


@dataclass
class Params:
    """Compiled model parameters (SI). Vectors of 4 are per corner FL, FR, RL, RR."""

    maps: CarMaps
    tyre: MF52Tyre
    tyre_mirror: Arr
    m_u: Arr
    M_s: float
    I_s: Arr
    r_cg: Arr
    J_w: Arr
    J_r: Arr                       # motor rotor inertia on the upright (hub motors), at the rotor
    G_r: Arr                       # rotor speed / wheel speed
    k_spring: Arr
    F_preload: Arr
    L0: Arr
    dampers: tuple[DamperTable, DamperTable]
    K_arb: Arr                     # (front, rear) N m/rad at the bar
    stops: Stops
    aero: Aero
    x_axle: Arr                    # (front, rear) axle-line x in the body frame (m)
    powertrain: Powertrain
    brakes: Brakes
    c_rr: float | None
    tau_low: Arr
    max_rack: float
    rack_rate: float
    ride_height_mode: Arr          # per corner: preload solved so the design pose is static
    info: dict[str, Any] = field(default_factory=dict)
    # switches for the verification tests
    tyre_horizontal: bool = True
    damping: bool = True
    gravity: float = G
    tyre_damping: bool = True
    thermal: Any = None            # suspkin.tyre.thermal.TyreThermal (per-tyre grip scaling), or None
    #: vehicle-model extensions: compliance, steering system (``dynamics.ext.VehicleExt``; None = rigid, as before)
    ext: Any = None
    #: reflected inertia of motors on the body (inboard motors, a diff), per wheel at the wheel (kg m²): spin
    #: equation only, no gyroscopic momentum on the upright (None = none)
    J_body: Any = None
    #: third (heave) spring per axle: the rate it adds to each wheel in pure heave (N/m, front and rear), acting on
    #: the mean travel of the axle's two wheels from ``heave_s0`` (m, per corner) and not at all in roll (None = none)
    k_heave: Any = None
    heave_s0: Any = None

    @property
    def M_total(self) -> float:
        return self.M_s + float(self.m_u.sum())

    def with_(self, **kw: Any) -> "Params":
        return replace(self, **kw)


@dataclass
class State:
    """Model state (see the module docstring). ``ux``/``vy`` are the tyre slip deflection states (m)."""

    t: float
    X: Arr
    R: Arr
    V: Arr
    w: Arr
    s: Arr
    sd: Arr
    Om: Arr
    ux: Arr
    vy: Arr
    rack: float = 0.0
    spin_angle: Arr = field(default_factory=lambda: np.zeros(4))
    #: compliance state of the previous step (``dynamics.ext``; None = none yet)
    cl: Arr | None = None

    def copy(self) -> "State":
        return State(self.t, self.X.copy(), self.R.copy(), self.V.copy(), self.w.copy(), self.s.copy(),
                     self.sd.copy(), self.Om.copy(), self.ux.copy(), self.vy.copy(), self.rack, self.spin_angle.copy(),
                     None if self.cl is None else self.cl.copy())

    @property
    def u(self) -> Arr:
        return np.concatenate((self.V, self.w, self.sd, self.Om))


@dataclass
class Inputs:
    """Inputs over one step: rack travel (mm, + toward +y), drive torque per wheel (N m) and brake torque magnitude
    per wheel (N m)."""

    rack: float = 0.0
    drive: Arr = field(default_factory=lambda: np.zeros(4))
    brake: Arr = field(default_factory=lambda: np.zeros(4))


Z = np.array([0.0, 0.0, 1.0])
_IU = np.triu_indices(14, 1)
_IL = (_IU[1], _IU[0])
_N_FLAT = np.tile(Z, (4, 1))
_D6 = np.arange(6, 10)
#: wheel speed relative to the upright (rad/s) below which a braked wheel may stick (static friction)
STICK_SPEED = 0.5
_D10 = np.arange(10, 14)


class Model:
    """The vehicle model: ``evaluate`` (mass matrix, forces, every intermediate for logging), ``step`` and
    ``energy``."""

    def __init__(self, p: Params, road: Road | None = None) -> None:
        self.p = p
        self.road = road or Road()
        self._M = np.zeros((14, 14))

    # ------------------------------------------------------------------ kinematics and forces
    def evaluate(self, st: State, inp: Inputs, dt: float = 1e-3, horizontal: bool | None = None,
                 force_override: tuple[Arr, Arr] | None = None, inertial: Arr | None = None) -> dict[str, Any]:
        """Mass matrix, generalised forces and every intermediate at a state. ``horizontal`` False drops the tyre's
        horizontal forces (static solves); ``force_override`` = (Fx, Fy) prescribes them (the quasi-static GG-V);
        ``inertial`` = a body-frame acceleration (m/s²) of the whole car applied as d'Alembert loads."""
        p = self.p
        hz = p.tyre_horizontal if horizontal is None else horizontal
        R = st.R
        x_ext = p.ext
        e = p.maps.evaluate(st.s, st.rack if x_ext is None else x_ext.rack(st))
        if x_ext is not None:
            x_ext.apply(e, st)                     # compliance steer and camber, chassis twist (dynamics.ext)
        Wb, Ws, Wss, a_b, Omb = e["W"], e["W_s"], e["W_ss"], e["a"], e["Om"]
        rhoW = Wb - p.r_cg
        Ww = st.X + rhoW @ R.T
        a_w = a_b @ R.T
        zr, n = self.road.at(Ww[:, 0], Ww[:, 1])
        # wheel disc on the road: downward unit vector in the wheel plane, distance to the road along it
        d_w = _norm_rows(-n + _dot(n, a_w)[:, None] * a_w)
        cosg = -_dot(d_w, n)
        h = Ww[:, 2] - zr
        dist = h / cosg
        pen = p.tyre.R0 - dist
        Pw = Ww + dist[:, None] * d_w
        Pb = (Pw - st.X) @ R + p.r_cg
        rhoP = Pb - p.r_cg
        rPW = Pb - Wb
        Om_par = _dot(Omb, a_b)
        Om_perp = Omb - Om_par[:, None] * a_b
        P_lock_s = Ws + _cross(Omb, rPW)
        P_mat_s = Ws + _cross(Om_perp, rPW)
        Vc_b = st.V + _cross(st.w, rhoP) + P_lock_s * st.sd[:, None]
        Vc_w = Vc_b @ R.T
        x_w = _norm_rows(_cross(a_w, n))
        y_w = _cross(n, x_w)
        Vcx, Vcy, Vn = _dot(Vc_w, x_w), _dot(Vc_w, y_w), _dot(Vc_w, n)
        if self.road.rate is not None:
            Vn = Vn - self.road.rate(Ww[:, 0], Ww[:, 1]) * n[:, 2]          # a moving surface (4-post rig)
        contact = pen > 0.0
        Fz = p.tyre.Cz * pen + (p.tyre.Kz * (-Vn) if p.tyre_damping else 0.0)
        Fz = np.where(contact, np.maximum(Fz, 0.0), 0.0)
        gamma = np.arcsin(np.minimum(np.maximum(_dot(a_w, n), -1.0), 1.0))           # ISO-W inclination
        om_rel = st.Om - Om_par * st.sd                                  # spin relative to the upright
        Re = p.tyre.effective_radius(Fz)
        Vsx = Vcx - Re * om_rel
        sk, sa = p.tyre.relaxation_lengths(Fz, gamma)
        kappa = st.ux / sk
        alpha = np.arctan(st.vy / sa)
        wlow = np.maximum(1.0 - np.abs(Vcx) / p.tyre.VXLOW, 0.0)
        kappa_e = kappa - wlow * p.tau_low[0] * Vsx / sk
        alpha_e = alpha + wlow * p.tau_low[1] * Vcy / sa
        m = p.tyre_mirror
        if force_override is not None:
            Fx, Fy = (np.asarray(v, float) for v in force_override)
            Mz = Mx = My = np.zeros(4)
        elif hz:
            if p.thermal is None:
                Fx, Fy, Mz, Mx, My = p.tyre.forces4(Fz, kappa_e, m * alpha_e, m * gamma, Vcx)
            else:                                        # tyre thermal model: grip scaling per tyre
                Fx, Fy, Mz, Mx, My = p.tyre.forces4(Fz, kappa_e, m * alpha_e, m * gamma, Vcx, p.thermal.scale)
            Fy, Mz, Mx = m * Fy, m * Mz, m * Mx
            if p.c_rr is not None:
                My = -p.c_rr * Fz * dist * np.tanh(om_rel / 0.5)
        else:
            Fx = Fy = Mz = Mx = My = np.zeros(4)
        if p.c_rr is None and hz and force_override is None:
            My = My * np.tanh(np.abs(om_rel) / 0.5)
        F_w = Fx[:, None] * x_w + Fy[:, None] * y_w + Fz[:, None] * n
        Mt_w = Mz[:, None] * n + Mx[:, None] * x_w + My[:, None] * a_w
        F_b = F_w @ R
        Mt_b = Mt_w @ R
        # suspension elements along the damper (compression +)
        L, Ls = e["L"], e["L_s"]
        comp = p.L0 - L
        vd = -Ls * st.sd
        F_sp = np.maximum(p.F_preload + p.k_spring * comp, 0.0)
        if p.damping:
            F_dm = np.concatenate((p.dampers[0].force(vd[:2]), p.dampers[1].force(vd[2:])))
        else:
            F_dm = np.zeros(4)
        F_bs, F_ds = p.stops.force(comp)
        F_susp = F_sp + F_dm + F_bs + F_ds
        th, ths = e["th"], e["th_s"]
        tw = np.array([th[0] - th[1], th[2] - th[3]])
        T_arb = p.K_arb * tw
        Q_arb = np.array([-T_arb[0] * ths[0], T_arb[0] * ths[1], -T_arb[1] * ths[2], T_arb[1] * ths[3]])
        if p.k_heave is not None:
            # heave spring: U = k z², z = the axle's mean wheel travel from its static value; dU/ds = k z per wheel
            ds_h = st.s - p.heave_s0
            z_h = np.array([0.5 * (ds_h[0] + ds_h[1]), 0.5 * (ds_h[2] + ds_h[3])])
            Q_arb = Q_arb - np.repeat(p.k_heave * z_h, 2)
        # wheel torques
        T_drive = inp.drive
        # brakes: Coulomb friction while the wheel turns relative to the upright; below STICK_SPEED the wheel is a
        # stick candidate and ``step`` solves the holding torque that stops it (stick-slip, capacity-limited)
        brake = np.asarray(inp.brake, float)
        stick = (np.abs(om_rel) < STICK_SPEED) & (brake > 0.0)
        T_brake = np.where(stick, 0.0, -brake * np.sign(om_rel))
        Jsum, Jg, Jg2 = p.J_w + p.J_r, p.J_w + p.J_r * p.G_r, p.J_w + p.J_r * p.G_r ** 2
        if p.J_body is not None:
            Jg2 = Jg2 + p.J_body
        T_cpl = p.powertrain.coupling(om_rel, Jg2, dt)
        T_wheel = T_drive + T_brake + T_cpl
        T_out = (T_drive if p.powertrain.outboard else 0.0) + \
            (T_brake if p.brakes.outboard else 0.0)
        # gravity and aero
        g_b = R[2, :] * (-p.gravity)                      # R^T (0, 0, -g)
        vx_b = float(st.V[0])
        x_f, x_r = p.x_axle
        pf = np.array([x_f, 0.0, 0.0])
        pr = np.array([x_r, 0.0, 0.0])
        dh_f = float((st.X + R @ (pf - p.r_cg))[2] - pf[2])
        dh_r = float((st.X + R @ (pr - p.r_cg))[2] - pr[2])
        if self.road.profile is not None and (p.aero.rh_front is not None or getattr(p.aero, "table", None) is not None):
            # ride heights above the road under the axle lines (aero maps; rough roads, kerbs, rigs)
            pa = st.X + np.stack((pf, pr)) @ R.T - R @ p.r_cg
            za, _ = self.road.at(pa[:, 0], pa[:, 1])
            dh_f, dh_r = dh_f - float(za[0]), dh_r - float(za[1])
        Df, Dr, Dd = p.aero.forces(vx_b, dh_f, dh_r)
        F_af = np.array([0.0, 0.0, -Df])
        F_ar = np.array([0.0, 0.0, -Dr])
        sp_air = math.sqrt(float(st.V @ st.V)) + 1e-9
        F_dr = -Dd * st.V / sp_air
        pdr = np.array([p.r_cg[0], 0.0, p.aero.drag_height])
        # ---------------- generalised forces
        m_u = p.m_u
        Q = np.zeros(14)
        Q[0:3] = F_b.sum(0) + p.M_total * g_b + F_af + F_ar + F_dr
        Q[3:6] = (_cross(rhoP, F_b).sum(0) + Mt_b.sum(0) + _c3(mr_g := (m_u[:, None] * rhoW).sum(0), g_b)
                  + _c3(pf - p.r_cg, F_af) + _c3(pr - p.r_cg, F_ar) + _c3(pdr - p.r_cg, F_dr))
        if force_override is not None:
            # prescribed tyre forces (quasi-static): the wheel torque that sustains each Fx is dist·Fx, reacted on
            # the upright when it comes from an outboard brake or a hub motor (the outboard anti path)
            T_eq = dist * Fx
            hub = p.powertrain.outboard
            T_out = np.where(Fx < 0, T_eq if p.brakes.outboard else 0.0, T_eq if hub else 0.0)
        Q[6:10] = (_dot(P_mat_s, F_b) + _dot(Om_perp, Mt_b) + m_u * (Ws @ g_b) + F_susp * Ls + Q_arb
                   - T_out * Om_par)
        Q[10:14] = -dist * Fx + _dot(a_b, Mt_b) + T_wheel
        if inertial is not None:
            ain = np.asarray(inertial, float)
            Q[0:3] -= p.M_total * ain
            Q[3:6] -= _c3(mr_g, ain)
            Q[6:10] -= m_u * (Ws @ ain)
        # ---------------- mass matrix and velocity terms
        w = st.w
        M = self._M
        M.fill(0.0)
        Mt = p.M_total
        M[0, 0] = M[1, 1] = M[2, 2] = Mt
        mr = mr_g
        M[0:3, 3:6] = -_skew(mr)
        rr = _dot(rhoW, rhoW)
        Irot = p.I_s + np.eye(3) * float((m_u * rr).sum()) - np.einsum("i,ij,ik->jk", m_u, rhoW, rhoW) + \
            np.einsum("i,ij,ik->jk", Jsum, a_b, a_b)
        M[3:6, 3:6] = Irot
        M[0:3, 6:10] = (m_u[:, None] * Ws).T
        M[3:6, 6:10] = (m_u[:, None] * _cross(rhoW, Ws)).T
        M[_D6, _D6] = m_u * _dot(Ws, Ws)
        M[3:6, 10:14] = (Jg[:, None] * a_b).T
        M[_D10, _D10] = Jg2
        M[_IL] = M[_IU]
        # velocity terms without the transport term ω × V of the body-frame velocity: M⁻¹ of its generalised force
        # is exactly (ω × V, 0, …), so ``step`` applies it as a rotation of V (energy-exact), not as a force
        b = _cross(w, _cross(w, rhoW)) + 2.0 * _cross(w, Ws) * st.sd[:, None] + Wss * (st.sd ** 2)[:, None]
        mb = m_u[:, None] * b
        C = np.zeros(14)
        C[0:3] = mb.sum(0)
        h_tot = Jsum * (a_b @ w) + Jg * st.Om
        Hw = h_tot[:, None] * a_b
        a_s = e["a_s"]
        C[3:6] = (_c3(w, p.I_s @ w) + _cross(rhoW, mb).sum(0)
                  + ((Jsum * (a_s @ w) * st.sd)[:, None] * a_b).sum(0)
                  + ((h_tot * st.sd)[:, None] * a_s).sum(0) + _c3(w, Hw.sum(0)))
        C[6:10] = _dot(Ws, mb) + h_tot * _dot(Om_perp, _cross(w, a_b))
        C[10:14] = Jg * (a_s @ w) * st.sd
        return {"M": M, "Q": Q, "C": C, "e": e, "Fz": Fz, "Fx": Fx, "Fy": Fy, "Mz": Mz, "Mx": Mx, "My": My,
                "kappa": kappa_e, "alpha": alpha_e, "gamma": gamma, "Vcx": Vcx, "Vcy": Vcy, "Vsx": Vsx, "sk": sk,
                "sa": sa, "Re": Re, "dist": dist, "pen": pen, "Pw": Pw, "Ww": Ww, "rhoP": rhoP, "P_lock_s": P_lock_s,
                "x_w": x_w, "y_w": y_w, "n": n, "om_rel": om_rel, "comp": comp, "vd": vd, "F_sp": F_sp,
                "F_dm": F_dm, "F_bs": F_bs, "F_ds": F_ds, "T_arb": T_arb, "tw": tw, "Q_arb": Q_arb, "Ls": Ls,
                "aero": (Df, Dr, Dd), "dh": (dh_f, dh_r), "contact": contact, "T_wheel": T_wheel,
                "stick": stick, "brake_cap": brake, "Om_par": Om_par, "T_brake": T_brake}

    # ------------------------------------------------------------------ stepping
    def accelerations(self, st: State, inp: Inputs, dt: float = 1e-3) -> tuple[Arr, dict[str, Any]]:
        """(u̇′, evaluation): u̇′ is u̇ with the transport term, so u̇′[0:3] is the CG's acceleration in body axes
        (V̇ + ω × V) and the rest are the true rates."""
        ev = self.evaluate(st, inp, dt)
        ud = np.linalg.solve(ev["M"], ev["Q"] - ev["C"])
        return ud, ev

    def step(self, st: State, inp: Inputs, dt: float) -> tuple[State, dict[str, Any]]:
        """One semi-implicit Euler step of length dt (s). Returns the new state and the evaluation at the old one."""
        p = self.p
        ud, ev = self.accelerations(st, inp, dt)
        if ev["stick"].any():
            ud = self._hold(st, ev, ud, dt)
        n = st.copy()
        n.w = st.w + dt * ud[3:6]
        # body-frame velocity: the applied acceleration, then the frame's rotation over the step (V̇ = a − ω × V)
        n.V = rot_exp(-n.w * dt) @ (st.V + dt * ud[0:3])
        n.sd = st.sd + dt * ud[6:10]
        n.Om = st.Om + dt * ud[10:14]
        n.X = st.X + dt * (st.R @ n.V)
        n.R = st.R @ rot_exp(n.w * dt)
        n.s = st.s + dt * n.sd
        # rack: rate-limited toward the input
        lim = p.rack_rate * dt
        dr = min(max(float(inp.rack) - st.rack, -lim), lim)
        n.rack = min(max(st.rack + dr, -p.max_rack), p.max_rack)
        # tyre slip states with the new velocities (exact exponential update over the step)
        e = ev["e"]
        R = st.R
        Vc_b = n.V + _cross(n.w, ev["rhoP"]) + ev["P_lock_s"] * n.sd[:, None]
        Vc_w = Vc_b @ R.T
        Vcx, Vcy = _dot(Vc_w, ev["x_w"]), _dot(Vc_w, ev["y_w"])
        Om_par = _dot(e["Om"], e["a"])
        Vsx = Vcx - ev["Re"] * (n.Om - Om_par * n.sd)
        for name, sig, forcing in (("ux", ev["sk"], -Vsx), ("vy", ev["sa"], Vcy)):
            lam = np.abs(Vcx) / sig
            x = lam * dt
            f = np.where(x > 1e-8, -np.expm1(-x) / np.where(x > 1e-8, x, 1.0), 1.0 - 0.5 * x)
            old = getattr(st, name)
            setattr(n, name, old * np.exp(-x) + forcing * dt * f)
        n.t = st.t + dt
        n.spin_angle = st.spin_angle + dt * n.Om
        ev["ud"] = ud
        if p.thermal is not None and p.tyre_horizontal:
            p.thermal.step(ev, dt)                       # tyre temperatures over the step (suspkin.tyre.thermal)
        if p.ext is not None:
            p.ext.update(p, st, ev, inp, n, dt)    # the compliance state for the next step (dynamics.ext)
        return n, ev

    def _hold(self, st: State, ev: dict[str, Any], ud: Arr, dt: float) -> Arr:
        """Static brake friction: for the stick candidates find the brake torques that bring the wheel's spin
        relative to the upright to zero at the end of the step; a wheel whose holding torque exceeds its capacity
        slips with the capacity (opposing the torque it would need), the rest stay locked."""
        p = self.p
        idx = [i for i in range(4) if ev["stick"][i]]
        cap = ev["brake_cap"]
        G_ = np.zeros((14, len(idx)))
        for c, i in enumerate(idx):
            G_[10 + i, c] = 1.0
            if p.brakes.outboard:
                G_[6 + i, c] = -float(ev["Om_par"][i])
        B = np.linalg.solve(ev["M"], G_)
        rows = [10 + i for i in idx]
        om_par = ev["Om_par"]
        target = np.array([-(st.Om[i] - om_par[i] * st.sd[i]) / dt for i in idx])  # wanted d(om_rel)/dt
        locked = list(range(len(idx)))
        T = np.zeros(len(idx))
        for _ in range(len(idx) + 1):
            if not locked:
                break
            free = [c for c in range(len(idx)) if c not in locked]
            base = ud[rows] + (B[np.ix_(rows, free)] @ T[free] if free else 0.0)
            A = B[np.ix_([rows[c] for c in locked], locked)]
            rhs = target[locked] - base[locked]
            try:
                Tl = np.linalg.solve(A, rhs)
            except np.linalg.LinAlgError:
                break
            over = [c for c, t in zip(locked, Tl) if abs(t) > cap[idx[c]]]
            for c, t in zip(locked, Tl):
                T[c] = t
            if not over:
                break
            for c in over:
                T[c] = math.copysign(cap[idx[c]], T[c])
                locked.remove(c)
        ev["T_brake"] = ev["T_brake"].copy()
        for c, i in enumerate(idx):
            ev["T_brake"][i] = T[c]
        ev["held"] = [idx[c] for c in locked]
        return ud + B @ T

    # ------------------------------------------------------------------ energy (verification)
    def energy(self, st: State, ev: dict[str, Any] | None = None) -> dict[str, float]:
        """Kinetic energy ½ uᵀMu and the potential energies (gravity, springs, stops, ARB, tyre vertical), J."""
        ev = ev or self.evaluate(st, Inputs())
        p = self.p
        u = st.u
        T = 0.5 * float(u @ ev["M"] @ u)
        e = ev["e"]
        Ww = ev["Ww"]
        Vg = p.gravity * (p.M_s * float(st.X[2]) + float((p.m_u * Ww[:, 2]).sum()))
        comp = ev["comp"]
        Fpre, k = p.F_preload, p.k_spring
        c_unseat = -Fpre / k                          # the coil spring leaves its seat below this compression
        cc = np.maximum(comp, c_unseat)
        Vs = float(np.sum(Fpre * cc + 0.5 * k * cc ** 2))
        Vst = float(np.sum(p.stops.energy(comp)))
        Varb = float(0.5 * np.sum(p.K_arb * ev["tw"] ** 2))
        if p.k_heave is not None:                     # the heave springs' energy is kept with the bars'
            ds_h = st.s - p.heave_s0
            Varb += float(p.k_heave[0] * (0.5 * (ds_h[0] + ds_h[1])) ** 2 + p.k_heave[1] * (0.5 * (ds_h[2] + ds_h[3])) ** 2)
        pen = np.maximum(ev["pen"], 0.0)
        Vt = float(0.5 * p.tyre.Cz * np.sum(pen ** 2))
        return {"kinetic": T, "gravity": Vg, "springs": Vs, "stops": Vst, "arb": Varb, "tyre": Vt,
                "total": T + Vg + Vs + Vst + Varb + Vt, "e": e}


# ------------------------------------------------------------------------------------------- static equilibrium

def initial_state(model: Model, speed: float = 0.0, rack: float = 0.0, yaw: float = 0.0,
                  xy: tuple[float, float] = (0.0, 0.0)) -> State:
    """A state at rest relative to the body (u = forward speed only), at the design pose, the body placed so the
    tyres just carry the static load (refined by ``static_equilibrium``)."""
    p = model.p
    Rn = R_from_euler(0.0, 0.0, yaw)
    e = p.maps.evaluate(np.zeros(4), rack)
    # place the body so that the mean tyre penetration equals the static deflection
    Wz = e["W"][:, 2]
    defl = p.M_total * p.gravity / 4.0 / max(p.tyre.Cz, 1.0)
    z_origin = p.tyre.R0 - defl - float(Wz.mean())
    X = np.array([xy[0], xy[1], 0.0]) + Rn @ p.r_cg
    X[2] = z_origin + p.r_cg[2]
    Re = p.tyre.R0 - defl
    return State(0.0, X, Rn, np.array([speed, 0.0, 0.0]), np.zeros(3), np.zeros(4), np.zeros(4),
                 np.full(4, speed / Re), np.zeros(4), np.zeros(4), rack)


def static_equilibrium(model: Model, st: State, solve_preload: bool | None = None, tol: float = 1e-9,
                       force_override: tuple[Arr, Arr] | None = None, inertial: Arr | None = None,
                       x_start: Arr | None = None, return_x: bool = False) -> Any:
    """Vertical static equilibrium at the state's speed (aero included, no horizontal tyre forces): body height, roll,
    pitch and the four bumps (or, in ride-height mode, the four spring preloads with the bumps held at the design
    s = 0). Updates ``model.p.F_preload`` in ride-height mode."""
    from scipy.optimize import root

    p = model.p
    rh = np.asarray(p.ride_height_mode, bool) if solve_preload is None else np.full(4, bool(solve_preload))
    phi0, th0, psi = euler_from_R(st.R)
    base = st.copy()
    Fp0 = p.F_preload.copy()

    def unpack(x: Arr) -> tuple[State, Arr]:
        s = base.copy()
        s.X = base.X.copy()
        s.X[2] = x[0]
        s.R = R_from_euler(x[1], x[2], psi)
        s.w = np.zeros(3)
        s.sd = np.zeros(4)
        s.V = s.R.T @ (base.R @ base.V)
        F = Fp0.copy()
        sv = np.zeros(4)
        for i in range(4):
            if rh[i]:
                F[i] = x[3 + i] * 1e3
            else:
                sv[i] = x[3 + i]
        s.s = sv
        return s, F

    def resid(x: Arr) -> Arr:
        s, F = unpack(x)
        p.F_preload = F
        ev = model.evaluate(s, Inputs(rack=s.rack), horizontal=False, force_override=force_override,
                            inertial=inertial)
        r = ev["Q"] - ev["C"]
        return np.concatenate(([r[2] / scale], r[3:5] / scale, r[6:10] / scale))

    scale = p.M_total * G
    x0 = np.concatenate(([base.X[2], phi0, th0], [Fp0[i] * 1e-3 if rh[i] else base.s[i] for i in range(4)]))
    if np.any(rh) and np.all(Fp0[rh] == 0):
        x0[3:][rh] = p.M_total * p.gravity / 4e3
    if x_start is not None:
        x0 = np.asarray(x_start, float).copy()
    sol = root(resid, x0, method="hybr", tol=tol)
    s, F = unpack(sol.x)
    p.F_preload = F
    if not sol.success or np.max(np.abs(resid(sol.x))) > 1e-6:
        raise RuntimeError(f"static equilibrium not found: {sol.message}")
    # wheel spin to roll freely, tyre states relaxed
    ev = model.evaluate(s, Inputs(rack=s.rack), horizontal=False)
    Re = ev["Re"]
    s.Om = ev["Vcx"] / np.maximum(Re, 1e-3)
    s.ux = np.zeros(4)
    s.vy = np.zeros(4)
    if return_x:
        return s, sol.x, ev
    return s
