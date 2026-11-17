"""Analytical references for the verification of the dynamics (docs/dynamics_validation.md): the linear bicycle
model's understeer gradient (Gillespie §6, Milliken RCVD ch. 5) with roll steer, the roll gradient and the lateral
load-transfer distribution from the roll stiffnesses and roll-centre heights (Milliken ch. 18, Gillespie §8), and
the ride and wheel-hop frequencies (Gillespie §5), all from the same car data the time-domain model uses (the
engine's corner maps, the springs, ARB lever ratios and the tyre's vertical stiffness). Units SI unless named."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from suspkin.dynamics.maps import CH
from suspkin.dynamics.model import G

NMDEG = 180.0 / math.pi


@dataclass
class AxleData:
    track: float            # wheel-centre track (m)
    contact_track: float    # contact-point track (m)
    wheel_rate: float       # N/m per wheel at the design pose (springs, incl. the spring-force × dMR/dz term)
    k_phi_springs: float    # N m/rad
    k_phi_arb: float        # N m/rad
    k_phi_tyres: float      # N m/rad
    rc_height: float        # kinematic roll-centre height (m, the engine's heave roll centre)
    steer_per_roll: float   # mean road-wheel steer per suspension roll of this axle (rad/rad, left steer +, roll
    #                         right side down +): the wheels move ∓(T/2)φ_s relative to the body
    static_load: float      # N, the axle's static load (both tyres)
    unsprung: float         # kg, both corners
    wheel_centre_h: float   # m

    @property
    def k_phi_susp(self) -> float:
        return self.k_phi_springs + self.k_phi_arb

    @property
    def k_phi_series(self) -> float:
        a, b = self.k_phi_susp, self.k_phi_tyres
        return a * b / (a + b)


def _rc_height(hf_path: Any) -> float:
    from suspkin.sweeps import sweep
    t = sweep(str(hf_path), bump=(0.0, 0.0, 1.0))
    return float(t["krc_z_mm"][0]) * 1e-3


def axle_data(car: Any) -> dict[str, AxleData]:
    """Per-axle linear data at the static design pose (see ``AxleData``)."""
    from suspkin.dynamics.model import Inputs, Model
    p, maps = car.params, car.maps
    e = maps.evaluate(np.zeros(4), 0.0)
    m = Model(p)
    ev = m.evaluate(car.static, Inputs(), horizontal=False)
    Fz = ev["Fz"]
    i_Ls = CH["L_s"][0]
    out = {}
    for ax, (i, j) in (("front", (0, 1)), ("rear", (2, 3))):
        T = float(e["W"][i, 1] - e["W"][j, 1])
        Tc = float(ev["Pw"][i, 1] - ev["Pw"][j, 1])
        # wheel rate: d/ds of the generalised spring force −F L_s at the static pose = k L_s² − F L_ss
        Ls = float(e["L_s"][i])
        Lss = float(maps.D[i, maps.nr // 2 if i < 2 else 0, np.argmin(np.abs(maps.s)), i_Ls])
        kw = float(p.k_spring[i]) * Ls * Ls - float(p.F_preload[i]) * Lss
        kps = 0.5 * kw * T * T
        ths = float(abs(e["th_s"][i]))
        kpa = float(p.K_arb[0 if ax == "front" else 1]) * (ths * T) ** 2
        kpt = 0.5 * float(p.tyre.Cz) * Tc * Tc
        rc = _rc_height(car.setup.front_file if ax == "front" else car.setup.rear_file)
        # roll steer: s_L = −(T/2) φ, s_R = +(T/2) φ (right side down +); steer δ = atan2(−a_x, a_y), left-pointing a
        h = 1e-3
        sv = np.zeros(4)
        sv[i], sv[j] = -T / 2 * h, T / 2 * h
        ep, em = maps.evaluate(sv, 0.0), maps.evaluate(-sv, 0.0)

        def steer(ee: dict[str, np.ndarray]) -> float:
            a = ee["a"][[i, j]]
            return float(np.mean(np.arctan2(-a[:, 0], a[:, 1])))
        spr = (steer(ep) - steer(em)) / (2 * h)
        out[ax] = AxleData(T, Tc, kw, kps, kpa, kpt, rc, spr, float(Fz[i] + Fz[j]), float(p.m_u[i] + p.m_u[j]),
                           float(e["W"][i, 2]))
    return out


def roll_response(car: Any, k_segments: tuple[float, float] | None = None) -> dict[str, float]:
    """Steady-state roll and lateral load transfer per g from the roll stiffnesses (Milliken RCVD ch. 18) with the
    tyres in series, solved as one linear system (a rigid body on two axles):

    * per axle a: ΔF_a T_a = K_φa φ_sa + N_a a_y, with K_φa the suspension roll stiffness (springs and ARB at the
      wheels), φ_sa the suspension roll and N_a the non-elastic (linkage) moment per a_y: the axle's lateral force
      (sprung and unsprung share from the yaw balance) at the kinematic roll-centre height h_rc, plus the unsprung
      masses' own inertia through their wheel-centre path (2 m_u h_w, h_w = (T/2) |dy_W/dz|, the height at which the
      wheel-centre swing line crosses the centreline). The textbook form puts 2 m_u at the unsprung CG height instead
      (fully direct); for an independent linkage the wheel-centre path is what the unsprung inertia acts through,
      and both values are reported;
    * tyres: ΔF_a T_a = K_ta φ_ta, K_ta = ½ k_t T_c²; the body is rigid: φ = φ_sa + φ_ta for both axles;
    * the whole car: Σ ΔF_a T_a = M a_y h + M_s g (h' φ_s + h_s φ_t) (the gravity moment of the rolled sprung mass).

    Wheel spin and motor-rotor gyroscopics are not in this model (run the comparison with a small spin inertia).

    ``k_segments`` (N m/rad, front and rear): a torsionally compliant chassis (``dynamics.elasto.ChassisTwist``), each
    axle's suspension roll stiffness in series with its chassis segment, K_φ K_seg / (K_φ + K_seg).
    """
    p = car.params
    ad = axle_data(car)
    x_f, x_r = p.x_axle
    L = x_f - x_r
    xs, hs = float(p.r_cg[0]), float(p.r_cg[2])
    Ms, M = p.M_s, p.M_total
    e = car.maps.evaluate(np.zeros(4), 0.0)
    x_cg = float(car.info["cg_total_m"][0])
    h_tot = float(car.info["cg_total_m"][2])
    share = {"front": (x_cg - x_r) / L, "rear": (x_f - x_cg) / L}
    names = ("front", "rear")
    h_ra = ad["rear"].rc_height + (ad["front"].rc_height - ad["rear"].rc_height) * (xs - x_r) / L
    hp = hs - h_ra
    out: dict[str, float] = {"h_roll_axis_m": h_ra, "h_prime_m": hp}
    for variant, direct in (("", False), ("_textbook", True)):
        N = {}
        for k, (a, i) in enumerate(((ad["front"], 0), (ad["rear"], 2))):
            nm = names[k]
            hw = 0.5 * a.track * abs(float(e["W_s"][i, 1]))
            if direct:
                ms_a = Ms * ((xs - x_r) / L if nm == "front" else (x_f - xs) / L)
                N[nm] = ms_a * a.rc_height + a.unsprung * a.wheel_centre_h
            else:
                N[nm] = M * share[nm] * a.rc_height + a.unsprung * hw
        # unknowns [φ, φ_sf, φ_sr, ΔF_f T_f, ΔF_r T_r] per unit a_y (m/s²)
        f, r = ad["front"], ad["rear"]
        kf, kr = f.k_phi_susp, r.k_phi_susp
        if k_segments is not None:
            kf, kr = kf * k_segments[0] / (kf + k_segments[0]), kr * k_segments[1] / (kr + k_segments[1])
        A = np.zeros((5, 5))
        b = np.zeros(5)
        A[0, :] = [0, kf, 0, -1, 0]
        b[0] = -N["front"]
        A[1, :] = [0, 0, kr, 0, -1]
        b[1] = -N["rear"]
        A[2, :] = [1, -1, 0, -1 / f.k_phi_tyres, 0]
        A[3, :] = [1, 0, -1, 0, -1 / r.k_phi_tyres]
        # Σ ΔF T = M h + M_s g (h' φ_s,mean + h_s φ_t,mean), φ_t,mean = φ − φ_s,mean
        A[4, :] = [-Ms * G * hs, -Ms * G * (hp - hs) / 2, -Ms * G * (hp - hs) / 2, 1, 1]
        b[4] = M * h_tot
        x = np.linalg.solve(A, b)
        out[f"roll_gradient{variant}_deg_per_g"] = math.degrees(x[0] * G)
        out[f"roll_gradient_susp_front{variant}_deg_per_g"] = math.degrees(x[1] * G)
        out[f"roll_gradient_susp_rear{variant}_deg_per_g"] = math.degrees(x[2] * G)
        dff, dfr = x[3] / f.contact_track * G, x[4] / r.contact_track * G
        out[f"dFz_front_per_g_N{variant}"] = dff
        out[f"dFz_rear_per_g_N{variant}"] = dfr
        out[f"lltd_front{variant}"] = dff / (dff + dfr)
    for nm in names:
        a = ad[nm]
        out[f"rc_{nm}_m"] = a.rc_height
        out[f"k_phi_{nm}_Nm_per_deg"] = a.k_phi_susp / NMDEG
        out[f"k_phi_arb_{nm}_Nm_per_deg"] = a.k_phi_arb / NMDEG
        out[f"k_phi_tyres_{nm}_Nm_per_deg"] = a.k_phi_tyres / NMDEG
    return out


def bicycle_understeer(car: Any, C_axle: tuple[float, float]) -> dict[str, float]:
    """Understeer gradient of the linear bicycle model (Gillespie eq. 6-15) K = W_f/C_f − W_r/C_r with axle loads W
    (N) and axle cornering stiffnesses C (N/rad), plus the roll-steer term ε_r dφ_s,r/da_y − ε_f dφ_s,f/da_y
    (Gillespie eq. 6-19, with each axle's suspension roll φ_s from ``roll_response``): rad per m/s² and deg/g."""
    ad = axle_data(car)
    f, r = ad["front"], ad["rear"]
    K_tyre = (f.static_load / C_axle[0] - r.static_load / C_axle[1]) / G
    rr = roll_response(car)
    # roll steer acts through each axle's own suspension roll φ_s (the wheels' travel relative to the body), not the
    # body roll φ = φ_s + φ_t, which also counts the tyre deflection (audit-invariants #7)
    dphi_f = math.radians(rr["roll_gradient_susp_front_deg_per_g"]) / G
    dphi_r = math.radians(rr["roll_gradient_susp_rear_deg_per_g"]) / G
    K_rs = r.steer_per_roll * dphi_r - f.steer_per_roll * dphi_f
    K = K_tyre + K_rs
    return {"K_tyre_deg_per_g": math.degrees(K_tyre * G), "K_roll_steer_deg_per_g": math.degrees(K_rs * G),
            "K_deg_per_g": math.degrees(K * G), "eps_front": f.steer_per_roll, "eps_rear": r.steer_per_roll,
            "Wf_N": f.static_load, "Wr_N": r.static_load}


def ride_frequencies(car: Any) -> dict[str, float]:
    """Wheel hop √((k_w + k_t)/m_u), and bounce and pitch from the coupled two-DOF sprung-mass model on the ride rates
    k_r = k_w k_t/(k_w + k_t) (Gillespie §5), roll on the series roll stiffness about the roll axis; Hz."""
    p = car.params
    ad = axle_data(car)
    f, r = ad["front"], ad["rear"]
    kt = float(p.tyre.Cz)
    kr = [a.wheel_rate * kt / (a.wheel_rate + kt) for a in (f, r)]
    out = {"wheel_hop_front_Hz": math.sqrt((f.wheel_rate + kt) / p.m_u[0]) / (2 * math.pi),
           "wheel_hop_rear_Hz": math.sqrt((r.wheel_rate + kt) / p.m_u[2]) / (2 * math.pi)}
    a = float(p.x_axle[0] - p.r_cg[0])
    b = float(p.r_cg[0] - p.x_axle[1])
    Kf, Kr = 2 * kr[0], 2 * kr[1]
    Iyy = float(p.I_s[1, 1])
    Km = np.array([[Kf + Kr, -Kf * a + Kr * b], [-Kf * a + Kr * b, Kf * a * a + Kr * b * b]])
    Mm = np.diag([p.M_s, Iyy])
    w2 = np.sort(np.linalg.eigvals(np.linalg.solve(Mm, Km)).real)
    out["mode_1_Hz"], out["mode_2_Hz"] = (math.sqrt(x) / (2 * math.pi) for x in w2)
    out["heave_uncoupled_Hz"] = math.sqrt((Kf + Kr) / p.M_s) / (2 * math.pi)
    out["pitch_uncoupled_Hz"] = math.sqrt((Kf * a * a + Kr * b * b) / Iyy) / (2 * math.pi)
    rr = roll_response(car)
    hp = rr["h_prime_m"]
    Kphi = f.k_phi_series + r.k_phi_series
    Ixx = float(p.I_s[0, 0]) + p.M_s * hp * hp
    out["roll_Hz"] = math.sqrt(max(Kphi - p.M_s * G * hp, 0.0) / Ixx) / (2 * math.pi)
    return out


def linear_modes(car: Any, eps: float = 1e-6) -> dict[str, Any]:
    """Undamped modes of the full model's vertical DOF (heave, roll, pitch, four bumps) linearised at the static pose
    by central differences of the generalised forces: frequencies (Hz) and the dominant coordinate of each mode."""
    from suspkin.dynamics.model import Inputs, Model, R_from_euler, euler_from_R
    p = car.params.with_(damping=False, tyre_damping=False)
    m = Model(p)
    st0 = car.static
    phi0, th0, psi0 = euler_from_R(st0.R)
    rows = [2, 3, 4, 6, 7, 8, 9]

    def Qv(x: np.ndarray) -> np.ndarray:
        s = st0.copy()
        s.X = st0.X.copy()
        s.X[2] = st0.X[2] + x[0]
        s.R = R_from_euler(phi0 + x[1], th0 + x[2], psi0)
        s.s = st0.s + x[3:7]
        s.V = np.zeros(3)
        s.w = np.zeros(3)
        s.sd = np.zeros(4)
        s.Om = np.zeros(4)
        ev = m.evaluate(s, Inputs(), horizontal=False)
        return (ev["Q"] - ev["C"])[rows], ev["M"]

    K = np.zeros((7, 7))
    for j in range(7):
        d = np.zeros(7)
        d[j] = eps
        K[:, j] = -(Qv(d)[0] - Qv(-d)[0]) / (2 * eps)
    M = Qv(np.zeros(7))[1][np.ix_(rows, rows)]
    w2, V = np.linalg.eig(np.linalg.solve(M, K))
    order = np.argsort(w2.real)
    names = ["heave", "roll", "pitch", "s_FL", "s_FR", "s_RL", "s_RR"]
    modes = []
    for k in order:
        v = np.abs(V[:, k].real)
        modes.append({"Hz": math.sqrt(max(w2[k].real, 0.0)) / (2 * math.pi), "dominant": names[int(np.argmax(v))],
                      "shape": (V[:, k].real / np.max(np.abs(V[:, k].real))).round(3).tolist()})
    return {"modes": modes}


def half_car_modes(car: Any) -> dict[str, float]:
    """Undamped modes of the classic four-DOF pitch-plane half car (Gillespie §5, Wong ch. 7): sprung heave and pitch
    (mass M_s, inertia I_yy about the sprung CG), front and rear unsprung pairs (2 m_u) on the suspension rates
    2 k_w and the tyre rates 2 k_t; frequencies in Hz named by their dominant coordinate."""
    p = car.params
    ad = axle_data(car)
    kt = float(p.tyre.Cz)
    a = float(p.x_axle[0] - p.r_cg[0])
    b = float(p.r_cg[0] - p.x_axle[1])
    kf, kr = 2 * ad["front"].wheel_rate, 2 * ad["rear"].wheel_rate
    K = np.array([[kf + kr, -kf * a + kr * b, -kf, -kr],
                  [-kf * a + kr * b, kf * a * a + kr * b * b, kf * a, -kr * b],
                  [-kf, kf * a, kf + 2 * kt, 0.0],
                  [-kr, -kr * b, 0.0, kr + 2 * kt]])
    M = np.diag([p.M_s, float(p.I_s[1, 1]), 2 * float(p.m_u[0]), 2 * float(p.m_u[2])])
    w2, V = np.linalg.eig(np.linalg.solve(M, K))
    names = ("heave", "pitch", "hop_front", "hop_rear")
    out: dict[str, float] = {}
    # name each mode by its largest kinetic-energy share
    for k in np.argsort(w2.real):
        v = V[:, k].real
        ke = np.diag(M) * v * v
        out[f"{names[int(np.argmax(ke))]}_Hz"] = math.sqrt(w2[k].real) / (2 * math.pi)
    return out
