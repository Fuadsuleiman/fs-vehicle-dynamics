"""Steering system of the full-vehicle model: the rack force from the tyre forces and aligning moments through the
exact corner kinematics, the steering-wheel torque through the C-factor, rack friction and an optional power assist.

Rack force. The rack travel r is a coordinate of the corner maps (``dynamics.maps``: every quantity against bump s
and rack r). The force the front linkages put on the rack is the generalised force of everything acting on the two
uprights along r with the bumps held:

    Q_R = Σ_front [ F·(W_r + Ω⊥_r × (P − W)) + Ω⊥_r·M − T_out (Ω_r·a) + F_susp L_r + m_u W_r·(g − a) ] − K_arb τ θ_r

with F, M the tyre force and moment at the contact point P (from the ground), W_r = ∂W/∂r, Ω_r the upright's angular
velocity per unit rack (from the engine's solved hardpoints of the map, Kabsch rotations between rack lines), Ω⊥ its
part normal to the spin axis a, T_out the spin torque reacted on the upright (outboard brake, hub motor), F_susp the
spring, damper and stop force along the damper and L_r = ∂L/∂r at fixed bump. In static equilibrium (the bump
equations balanced) this equals the textbook kingpin form, because with the spring length held the upright of a
double wishbone turns exactly about LBJ–UBJ: the moment of the tyre loads about the kingpin axis
M_kp = k̂·((P − G) × F) + k̂·M (G the axis' ground point, so P − G holds the mechanical trail and the scrub radius,
k̂ the axis with its caster and KPI), divided by the steering arm k̂·((TRO − L) × d̂)/(d̂·ê_rack) of the tie rod d̂
(``hand_rack_force``; dynamics_validation.md case 24).

Steering-wheel torque (+ turns the wheel to the left)::

    T_sw = (1 − assist) σ (−Q_R + F_f tanh(ṙ / 1 mm/s)) C / 2π

with C the rack travel per steering-wheel revolution (the C-factor), F_f the rack friction, σ = sign(dδ/dr) (+1 when
positive rack travel steers left). The steering-wheel angle is σ r 2π / C.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.maps import CH, CarMaps
from suspkin.dynamics.model import _cross

Arr = NDArray[np.float64]
M_MIR = np.diag([1.0, -1.0, 1.0])


def _kabsch(A: Arr, B: Arr) -> Arr:
    """Rotation R minimising |R (A − Ā) − (B − B̄)| (points as rows)."""
    a = A - A.mean(0)
    b = B - B.mean(0)
    H = a.T @ b
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    return Vt.T @ D @ U.T


def _rotvec(R: Arr) -> Arr:
    c = min(max((np.trace(R) - 1.0) / 2.0, -1.0), 1.0)
    th = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return 0.5 * v if th < 1e-9 else th / (2.0 * math.sin(th)) * v


def upright_points(names: list[str], pts: Arr, tol: float = 2e-5) -> list[int]:
    """Indices of the map points rigid with the wheel centre (constant distances to WC and to each other over the
    grid): the upright's points, used for its orientation."""
    if "WC" not in names:
        raise ValueError("the corner map has no wheel centre point")
    iw = names.index("WC")
    flat = pts.reshape(-1, pts.shape[-2], 3)
    d = np.linalg.norm(flat - flat[:, iw:iw + 1, :], axis=2)            # (grid, n_pts)
    rigid = [k for k in range(len(names)) if k != iw and np.ptp(d[:, k]) < tol and d[0, k] > 1e-3]
    keep = [iw]
    for k in rigid:
        cand = keep + [k]
        if len(cand) <= 2:
            keep = cand
            continue
        P = flat[0, cand] - flat[0, cand].mean(0)
        if np.linalg.matrix_rank(P, tol=1e-4) >= 2:
            keep = cand
    # every pair must stay rigid too
    keep = [k for k in keep if all(np.ptp(np.linalg.norm(flat[:, k] - flat[:, j], axis=1)) < tol for j in keep)]
    if len(keep) < 3:
        raise ValueError("the corner map does not hold three upright points (needed for the steering rates)")
    return keep


class RackTable:
    """Per front corner (FL, FR) the rack derivatives on the map grid (car rack ascending): W_r (3), Ω_r (3), L_r,
    θ_r (per m of rack), in the body frame; ``evaluate(s, rack)`` interpolates bilinearly."""

    def __init__(self, maps: CarMaps) -> None:
        fm = maps.front
        if not fm.has_rack or len(fm.rack) < 3:
            raise ValueError("the front map has no rack lines")
        rk = maps.rack * 1e-3                                        # m
        self.s0, self.ds, self.ns = maps.s0, maps.ds, maps.ns
        self.r0, self.dr, self.nr = maps.r0, maps.dr, maps.nr
        nr, ns = maps.nr, maps.ns
        T = np.zeros((2, nr, ns, 8))
        iu = upright_points(fm.point_names, fm.points)
        tpl = fm.points[:, :, iu, :]                                 # (nr, ns, k, 3), template rack ascending
        for c in (0, 1):
            V = maps.V[c]
            iW = CH["W"][0]
            T[c, :, :, 0:3] = np.gradient(V[:, :, iW:iW + 3], rk, axis=0)
            T[c, :, :, 6] = np.gradient(V[:, :, CH["L"][0]], rk, axis=0)
            T[c, :, :, 7] = np.gradient(V[:, :, CH["th"][0]], rk, axis=0)
            P = tpl if c == 0 else (tpl[::-1] @ M_MIR)               # FR: the mirrored template at −rack
            for i in range(ns):
                om = np.zeros((nr, 3))
                rel = [_rotvec(_kabsch(P[j, i], P[j + 1, i])) / (rk[j + 1] - rk[j]) for j in range(nr - 1)]
                for j in range(nr):
                    if j == 0:
                        om[j] = rel[0]
                    elif j == nr - 1:
                        om[j] = rel[-1]
                    else:
                        om[j] = 0.5 * (rel[j - 1] + rel[j])
                T[c, :, i, 3:6] = om
        self.T = T
        self.TL = T.tolist()

    def evaluate_list(self, s: Arr, rack_mm: float) -> list[list[float]]:
        """``evaluate`` as plain lists (the time loop)."""
        y = (rack_mm - self.r0) / self.dr
        j = min(max(int(math.floor(y)), 0), self.nr - 2)
        u = min(max(y - j, 0.0), 1.0)
        TL = self.TL
        out = []
        for c in (0, 1):
            x = (float(s[c]) - self.s0) / self.ds
            i = min(max(int(math.floor(x)), 0), self.ns - 2)
            t = min(max(x - i, 0.0), 1.0)
            a, b, cc, d = TL[c][j][i], TL[c][j][i + 1], TL[c][j + 1][i], TL[c][j + 1][i + 1]
            w00, w01, w10, w11 = (1 - u) * (1 - t), (1 - u) * t, u * (1 - t), u * t
            out.append([w00 * a[k] + w01 * b[k] + w10 * cc[k] + w11 * d[k] for k in range(8)])
        return out

    def evaluate(self, s: Arr, rack_mm: float) -> Arr:
        """(2, 8) at the front bumps s[:2] (m) and the rack (mm)."""
        y = (rack_mm - self.r0) / self.dr
        j = min(max(int(math.floor(y)), 0), self.nr - 2)
        u = min(max(y - j, 0.0), 1.0)
        out = np.empty((2, 8))
        T = self.T
        for c in (0, 1):
            x = (float(s[c]) - self.s0) / self.ds
            i = min(max(int(math.floor(x)), 0), self.ns - 2)
            t = min(max(x - i, 0.0), 1.0)
            out[c] = ((1 - u) * ((1 - t) * T[c, j, i] + t * T[c, j, i + 1])
                      + u * ((1 - t) * T[c, j + 1, i] + t * T[c, j + 1, i + 1]))
        return out


@dataclass
class SteeringSystem:
    """C-factor (m of rack per steering-wheel revolution), rack friction (N), assist share (0…1), the sense σ, the rack
    table and the front ARB stiffness at the bar (N m/rad)."""

    c_factor: float
    friction: float
    assist: float
    sigma: float
    table: RackTable
    K_arb_front: float

    def rack_force(self, p: Any, st: Any, ev: dict[str, Any], T_out: Arr, a_body: Arr | None = None,
                   rack_eff: float | None = None, F_b4: Arr | None = None, M_b4: Arr | None = None
                   ) -> tuple[float, Arr]:
        """(Q_R, per-corner parts (2,)) in N (module docstring); ``a_body`` the body-frame acceleration of the
        uprights' carrier (the CG acceleration; None: zero)."""
        e = ev["e"]
        R = st.R
        tab = self.table.evaluate_list(st.s, st.rack if rack_eff is None else rack_eff)
        if F_b4 is None or M_b4 is None:
            x_w, y_w, n = ev["x_w"][:2], ev["y_w"][:2], ev["n"][:2]
            Fx, Fy, Fz = np.asarray(ev["Fx"], float)[:2], np.asarray(ev["Fy"], float)[:2], ev["Fz"][:2]
            Mx, Mz = np.asarray(ev["Mx"], float)[:2], np.asarray(ev["Mz"], float)[:2]
            F_b = (Fx[:, None] * x_w + Fy[:, None] * y_w + Fz[:, None] * n) @ R
            M_b = (Mz[:, None] * n + Mx[:, None] * x_w) @ R        # the spin moment My goes to the wheel, not here
        else:
            F_b, M_b = F_b4[:2], M_b4[:2]
        # two corners, plain floats (small arrays cost more in numpy calls than in arithmetic)
        Fb, Mb, A = F_b.tolist(), M_b.tolist(), e["a"][:2].tolist()
        rP = (ev["rhoP"][:2] + p.r_cg - e["W"][:2]).tolist()
        gx, gy, gz = (R[2, :] * (-p.gravity)).tolist()
        if a_body is not None:
            ab = a_body.tolist() if hasattr(a_body, "tolist") else list(a_body)
            gx, gy, gz = gx - ab[0], gy - ab[1], gz - ab[2]
        Fs = (ev["F_sp"][:2] + ev["F_dm"][:2] + ev["F_bs"][:2] + ev["F_ds"][:2]).tolist()
        To = T_out[:2].tolist() if hasattr(T_out, "tolist") else list(T_out[:2])
        mu = p.m_u[:2].tolist()
        parts = [0.0, 0.0]
        for c in (0, 1):
            wx, wy, wz, ox, oy, oz, lr, _ = tab[c]
            ax, ay, az = A[c]
            par = ox * ax + oy * ay + oz * az
            px, py, pz = ox - par * ax, oy - par * ay, oz - par * az
            rx, ry, rz = rP[c]
            vx, vy, vz = wx + py * rz - pz * ry, wy + pz * rx - px * rz, wz + px * ry - py * rx
            f, mm = Fb[c], Mb[c]
            parts[c] = (f[0] * vx + f[1] * vy + f[2] * vz + px * mm[0] + py * mm[1] + pz * mm[2] - To[c] * par
                        + Fs[c] * lr + mu[c] * (wx * gx + wy * gy + wz * gz))
        th = e["th"]
        q_arb = -self.K_arb_front * float(th[0] - th[1]) * (tab[0][7] - tab[1][7])
        return parts[0] + parts[1] + q_arb, np.array(parts)

    def wheel_torque(self, Q_R: float, rack_rate_mm_s: float) -> float:
        """Steering-wheel torque (N m, + to the left) for the rack load Q_R (N) and the rack speed (mm/s)."""
        Ff = self.friction * math.tanh(rack_rate_mm_s / 1.0)
        return (1.0 - self.assist) * self.sigma * (-Q_R + Ff) * self.c_factor / (2.0 * math.pi)

    def wheel_angle_deg(self, rack_mm: float) -> float:
        return math.degrees(self.sigma * rack_mm * 1e-3 * 2.0 * math.pi / self.c_factor)


def build_steering(setup: Any, maps: CarMaps, K_arb_front: float) -> SteeringSystem:
    c = float(setup.get("steering.c_factor_mm_per_rev"))
    if not c > 0:
        raise ValueError("steering.c_factor_mm_per_rev must be > 0")
    f = float(setup.get("steering.rack_friction_N") or 0.0)
    a = float(setup.get("steering.power_assist") or 0.0)
    if not (0.0 <= a < 1.0):
        raise ValueError("steering.power_assist must be in [0, 1)")
    d = maps.mean_steer(1.0) - maps.mean_steer(-1.0)
    return SteeringSystem(c * 1e-3, max(f, 0.0), a, 1.0 if d > 0 else -1.0, RackTable(maps), K_arb_front)


# ------------------------------------------------------------------------------------- kingpin geometry (by hand)

def kingpin_geometry(hf_path: Any, bump_mm: float = 0.0, rack_mm: float = 0.0) -> dict[str, Any]:
    """The left template's steering geometry at a pose from the engine: kingpin axis (L, U), contact point, ground
    point, caster, KPI, scrub radius, mechanical trail, TRO, TRI, the rack axis (all mm, body frame of the corner)."""
    from suspkin.model.corner import build_corner
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.outputs.pose import solve_pose
    hf = load_hardpoints(hf_path)
    hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    m = build_corner(hp)
    kw = {"wheel_centre_z": float(bump_mm)}
    if "rack_travel" in m.drivers:
        kw["rack_travel"] = float(rack_mm)
    pose = solve_pose(m, **kw)
    w = pose.wheel()
    X = m.system.state(pose.q)
    keys = m.steer_axis_keys
    L, U = X.pt(keys[0]), X.pt(keys[1])
    return {"L": L, "U": U, "TRO": X.pt("TRO"), "TRI": X.pt("TRI"), "P": np.asarray(w.contact_point, float)
            if getattr(w, "contact_point", None) is not None else None, "G": np.asarray(w.steer_axis_ground_point),
            "caster_deg": float(w.caster_deg), "kpi_deg": float(w.kpi_deg), "scrub_radius_mm": float(w.scrub_radius_mm),
            "trail_mm": float(w.trail_mm), "rack_axis": np.array([0.0, 1.0, 0.0])}


def hand_rack_force(geo: dict[str, Any], F: Arr, M_z: float = 0.0) -> dict[str, float]:
    """Rack force (N, + toward +y on the rack) of a contact-patch force F (N, left template frame, from the ground)
    and an aligning moment M_z (N m) by hand: M_kp from the scrub radius and the mechanical trail, the steering arm
    from the tie-rod statics (module docstring). Locked wheel (an outboard brake): the force acts at P."""
    k = (geo["U"] - geo["L"]) / np.linalg.norm(geo["U"] - geo["L"])
    tc, tk = math.tan(math.radians(geo["caster_deg"])), math.tan(math.radians(geo["kpi_deg"]))
    kz = 1.0 / math.sqrt(1.0 + tc * tc + tk * tk)
    t = geo["trail_mm"] * 1e-3
    rs = geo["scrub_radius_mm"] * 1e-3
    Fx, Fy, Fz = (float(v) for v in F)
    # k̂·((P − G) × F) + k̂·M with P − G = (−t, r_s, 0) on the left template and k̂ = k_z (−tan caster, −tan KPI, 1)
    M_kp = kz * (-t * Fy - rs * Fx - Fz * (rs * tc + t * tk) + M_z)
    d = (geo["TRO"] - geo["TRI"]) / np.linalg.norm(geo["TRO"] - geo["TRI"])
    arm = float(k @ np.cross((geo["TRO"] - geo["L"]) * 1e-3, d)) / float(d @ geo["rack_axis"])
    # tie-rod force T d̂ on the upright at TRO balances M_kp: T k·((TRO − L) × d̂) + M_kp = 0; the rack gets −T d̂
    T = -M_kp / float(k @ np.cross((geo["TRO"] - geo["L"]) * 1e-3, d))
    return {"M_kp_Nm": M_kp, "arm_m": arm, "rack_N": float(-T * (d @ geo["rack_axis"]))}


__all__ = ["RackTable", "SteeringSystem", "build_steering", "hand_rack_force", "kingpin_geometry", "upright_points"]
