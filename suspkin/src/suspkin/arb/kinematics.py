"""ARB kinematics on a solved corner: lever angle, its exact rate, the drop-link transmission angle, the ARB motion
ratio (one-sided and in roll), wheel rate and roll stiffness (s05 "Damper ratio and ARB motion ratio", s09
"Rotational springs and ARBs", s07 velocities; D36 transmission angle).

At a solved pose q of the corner (left template):

1. The drop-link end D is rigid on its body. With three body points (rocker: RA1, RA2, PI; arm: front pickup,
   rear pickup, ball joint; upright: LBJ, UBJ, TRO) D = r_i + α₁a + α₂b + α₃ a × b (s06 Form B, α from the design),
   and v_D = v_i + α₁ȧ + α₂ḃ + α₃(ȧ × b + a × ḃ) from the corner's velocity column q′.
2. The lever end L turns with the bar about the axis ê = (B − J)/|B − J|: L(θ) = c + ρ₀ cos θ + (ê × ρ₀) sin θ with
   c the foot of L on the axis and ρ₀ the design lever radius. The drop link |L − D| = ℓ gives A cos θ + B sin θ = C,
   A = 2 w·ρ₀, B = 2 w·(ê × ρ₀), C = ℓ² − |w|² − |ρ₀|², w = c − D: θ = atan2(B, A) ± acos(C/√(A² + B²)). The root
   nearest the previous one (the design root θ = 0 by default) is kept (branch continuity, s06); no real root =
   the drop link cannot reach (TRAVEL_LIMIT).
3. Velocity: differentiating |L − D|² = ℓ² with v_L = θ′ ê × ρ gives θ′ = (L − D)·v_D / ((L − D)·(ê × ρ)).
4. Transmission angle (D36): μ = asin|û·v̂_L| with û the drop-link direction and v_L the lever-end velocity (90°
   ideal, 0° toggle), from ``outputs.transmission.angle_between_link_and_motion``.

Sign rule (s05): angles are measured on each corner's left template, so equal bump on both sides gives equal angles
and no twist; the bar twist is θ_tw = θ_L − θ_R (template angles) and the bar torque on the left lever is −K θ_tw
about ê (on the right lever +K θ_tw about its template ê). ARB motion ratio R_A = dθ/dz_W (rad/mm); in roll
dθ_tw/dφ from the vehicle roll columns. K_φ,ARB = K_bar (dθ_tw/dφ)² (velocity form) and K_bar R_A² T² (closed
form); wheel rate in pure roll 2 K_bar R_A², one-sided bump K_bar R_A², heave 0 (s05, s09).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Mapping

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.arb.model import NMDEG_TO_NMMRAD, ARBError, ARBSpec, BarStiffness, series, solid_diameter_for
from suspkin.model.corner import CornerModel
from suspkin.outputs.transmission import (CRITICAL, DEFAULT_CRITICAL_DEG, DEFAULT_WARNING_DEG, WARNING,
                                          TransmissionConfig, angle_between_link_and_motion)
from suspkin.solver.constraints import FormB
from suspkin.status import Status

Arr = NDArray[np.float64]
DEG = 180.0 / math.pi

#: the three body points that carry the drop-link end, per body
BODY_POINTS = {"rocker": ("RA1", "RA2", "PI"), "upright": ("LBJ", "UBJ", "TRO"),
               "lower_wishbone": ("LF", "LR", "LBJ"), "upper_wishbone": ("UF", "UR", "UBJ")}


@dataclass(frozen=True)
class LeverState:
    """ARB lever at one pose (left template): lever angle θ from design (rad, right-hand about ê), its rate per unit
    of the velocity column (rad per unit s; NaN without a column), drop-link end D, lever end L, lever radius ρ,
    drop-link unit vector û (D → L), transmission angle μ (deg), status."""

    theta: float
    rate: float
    D: Arr
    L: Arr
    rho: Arr
    u: Arr
    transmission_deg: float
    status: Status
    message: str = ""
    v_D: Arr | None = None

    @property
    def ok(self) -> bool:
        return self.status is Status.OK


#: carrier-like attachments (the wheel carrier, a MacPherson strut tube or knuckle, a trailing arm)
CARRIER_BODIES = ("upright", "carrier", "knuckle", "strut", "arm")
#: the topologies on which a carrier alias names the wheel carrier (None = every corner topology). 'knuckle' and
#: 'strut' are the MacPherson knuckle / strut tube (rigid together); 'arm' is the trailing or semi-trailing arm,
#: which is the carrier itself. Elsewhere the alias is refused by name (review parity F2: 'arm' on a double
#: wishbone or a MacPherson used to put the bar on the knuckle silently).
CARRIER_ALIASES: dict[str, tuple[str, ...] | None] = {
    "upright": None, "carrier": None, "knuckle": ("macpherson",), "strut": ("macpherson",),
    "arm": ("trailing_arm", "semi_trailing_arm")}


def corner_attachments(model: Any) -> list[str]:
    """The ARB drop-link bodies this corner has, by name (besides 'points:A,B,C')."""
    from suspkin.forces.generic import arm_bodies
    name = getattr(model, "topology_name", "double_wishbone")
    X0 = model.system.all_points(model.q0)
    out = {a for a, tops in CARRIER_ALIASES.items() if tops is None or name in tops}
    out |= set(arm_bodies(model))
    if name == "double_wishbone":
        out |= {b for b, pts in BODY_POINTS.items() if all(k in X0 for k in pts)}
    return sorted(out)


def _rigid_bodies(model: Any) -> dict[str, set[str]]:
    """The rigid moving bodies of a corner or axle model as point-name sets (for 'points:A,B,C'): an axle's bodies;
    a corner's carrier (``upright_keys``), every arm on a chassis axis (its moving point and two pivots) and the
    double-wishbone bodies of ``BODY_POINTS`` that the corner has."""
    if hasattr(model, "bodies"):
        return {k: set(v) for k, v in model.bodies.items()}
    from suspkin.forces.generic import arm_bodies
    X0 = model.system.all_points(model.q0)
    out = {"carrier": {k for k in model.upright_keys if k in X0}}
    out.update({k: set(v) for k, v in arm_bodies(model).items()})
    if getattr(model, "topology_name", "double_wishbone") == "double_wishbone":
        out.update({k: set(v) for k, v in BODY_POINTS.items() if all(p in X0 for p in v)})
    return out


def attachment_points(spec_attach: str, model: Any) -> tuple[str, str, str]:
    """The three points of the body a drop link attaches to, for any topology (parity phase): the double-wishbone
    bodies by name (``BODY_POINTS``); 'points:A,B,C' (generic); the wheel carrier ('upright' / 'carrier' on any
    corner, 'knuckle' / 'strut' on a MacPherson only, 'arm' on a trailing / semi-trailing arm only: ``CARRIER_ALIASES``,
    review parity F2), as its best-conditioned basis (s06 Form B); an arm on a chassis axis
    ('lower_arm', 'arm_A1', ...: its two pivots and its ball joint); 'axle' of a solid axle. TopologyNotSupported
    names the bodies the corner has when the attachment does not exist on it."""
    from suspkin.model.corner import TopologyNotSupported
    from suspkin.topology.base import best_basis
    name = getattr(model, "topology_name", "double_wishbone")
    X0 = model.system.all_points(model.q0)
    if spec_attach.startswith("points:"):
        names = tuple(spec_attach[7:].split(","))
        missing = [n for n in names if n not in X0]
        if missing:
            raise TopologyNotSupported(f"ARB attachment points {missing} are not points of this {name} corner")
        if len(set(names)) != 3:
            raise TopologyNotSupported(f"ARB attachment {spec_attach}: three distinct points are needed")
        bodies = _rigid_bodies(model)
        if not any(set(names) <= b for b in bodies.values()):
            raise TopologyNotSupported(f"ARB attachment {spec_attach}: the three points are not on one rigid body of "
                                       f"this {name} {'axle' if hasattr(model, 'bodies') else 'corner'} (bodies: "
                                       f"{ {k: sorted(v) for k, v in bodies.items()} })")
        return names  # type: ignore[return-value]
    if name == "double_wishbone" and spec_attach in BODY_POINTS and not hasattr(model, "bodies"):
        return BODY_POINTS[spec_attach]
    if hasattr(model, "bodies"):                       # an axle model
        if spec_attach == "axle" and "axle" in model.bodies:
            return best_basis(X0, [k for k in model.bodies["axle"] if k in X0])[0]
        raise TopologyNotSupported(f"an ARB on the {spec_attach} of a {name} axle is not supported (use attach: axle "
                                   "on a solid axle, or 'points:A,B,C')")
    if spec_attach in CARRIER_ALIASES:
        tops = CARRIER_ALIASES[spec_attach]
        if tops is None or name in tops:
            return best_basis(X0, [k for k in model.upright_keys if k in X0])[0]
        what = {"arm": "a trailing / semi-trailing arm", "knuckle": "the MacPherson knuckle",
                "strut": "the MacPherson strut tube"}[spec_attach]
        raise TopologyNotSupported(
            f"ARB attach: {spec_attach!r} means {what}, which a {name} corner does not have: this corner's bodies are "
            f"{corner_attachments(model)} or 'points:A,B,C' (use 'upright' / 'carrier' for the wheel carrier)")
    from suspkin.forces.generic import arm_bodies
    arms = arm_bodies(model)
    if spec_attach in arms:
        M, A, B = arms[spec_attach]
        return (A, B, M)
    raise TopologyNotSupported(f"an ARB drop link on the {spec_attach} is not supported for topology {name}: its bodies "
                               f"are {corner_attachments(model)} or 'points:A,B,C'")


def _body_alpha(spec: ARBSpec, model: CornerModel) -> tuple[tuple[str, str, str], Arr]:
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone" or spec.attach not in BODY_POINTS:
        names = attachment_points(spec.attach, model)
        X0 = model.system.all_points(model.q0)
        al, _ = FormB.coefficients(spec.rocker_end, X0[names[0]], X0[names[1]], X0[names[2]])
        return names, al
    names = BODY_POINTS[spec.attach]
    hp = model.hardpoints
    X0p = model.system.all_points(model.q0)
    if any(n not in X0p for n in names):
        from suspkin.model.corner import TopologyNotSupported
        raise TopologyNotSupported(f"an ARB drop link on the {spec.attach} is not supported for topology "
                                   f"{model.topology_name}: the {spec.attach} body is defined by the double-wishbone "
                                   f"points {names}, missing from this corner")
    if spec.attach == "rocker" and hp.topology.rod is None:
        raise ValueError("ARB drop link on the rocker, but the corner has no rocker")
    X0 = model.system.all_points(model.q0)
    al, _ = FormB.coefficients(spec.rocker_end, X0[names[0]], X0[names[1]], X0[names[2]])
    return names, al


def _point_and_velocity(names: tuple[str, str, str], al: Arr, P: Mapping[str, Arr],
                        V: Mapping[str, Arr] | None) -> tuple[Arr, Arr | None]:
    ri, rj, rk = (np.asarray(P[n], float) for n in names)
    a, b = rj - ri, rk - ri
    D = ri + al[0] * a + al[1] * b + al[2] * np.cross(a, b)
    if V is None:
        return D, None
    vi, vj, vk = (np.asarray(V.get(n, np.zeros(3)), float) for n in names)
    ad, bd = vj - vi, vk - vi
    vD = vi + al[0] * ad + al[1] * bd + al[2] * (np.cross(ad, b) + np.cross(a, bd))
    return D, vD


def _velocities(model: CornerModel, qd: ArrayLike) -> dict[str, Arr]:
    S = model.system
    Vs = S.velocity_state(np.asarray(qd, float))
    out = {k: np.zeros(3) for k in S.fixed}
    for k in S.points:
        out[k] = np.asarray(Vs.pt(k), float)
    return out


def lever_state(spec: ARBSpec, model: CornerModel, q: ArrayLike, qd: ArrayLike | None = None,
                theta_prev: float = 0.0) -> LeverState:
    """The ARB lever at the corner pose ``q`` (module docstring). ``qd`` = dq/ds for the rate; ``theta_prev`` picks
    the branch (default the design root 0). Never raises on a pose the drop link cannot reach: TRAVEL_LIMIT."""
    names, al = _body_alpha(spec, model)
    P = model.system.all_points(np.asarray(q, float))
    V = _velocities(model, qd) if qd is not None else None
    D, vD = _point_and_velocity(names, al, P, V)
    e = spec.axis
    c = spec.junction + float((spec.lever_end - spec.junction) @ e) * e
    rho0 = spec.lever_end - c
    erho0 = np.cross(e, rho0)
    ell = spec.drop_link_length_mm
    w = c - D
    A, B = 2.0 * float(w @ rho0), 2.0 * float(w @ erho0)
    C = ell * ell - float(w @ w) - float(rho0 @ rho0)
    R = math.hypot(A, B)
    nan3 = np.full(3, np.nan)
    if R == 0.0 or abs(C) > R * (1.0 + 1e-12):
        return LeverState(math.nan, math.nan, D, nan3, nan3, nan3, math.nan, Status.TRAVEL_LIMIT,
                          "the drop link cannot reach the lever circle at this pose", vD)
    base, half = math.atan2(B, A), math.acos(max(-1.0, min(1.0, C / R)))
    roots = [base + half, base - half]

    def wrap(t: float) -> float:
        return (t - theta_prev + math.pi) % (2 * math.pi) - math.pi + theta_prev

    roots = [wrap(t) for t in roots]
    th = min(roots, key=lambda t: abs(t - theta_prev))
    rho = rho0 * math.cos(th) + erho0 * math.sin(th)
    L = c + rho
    d = L - D
    u = d / np.linalg.norm(d)
    tang = np.cross(e, rho)
    rate = math.nan
    mu = math.nan
    if vD is not None:
        den = float(d @ tang)
        rate = float(d @ vD) / den if den != 0.0 else math.inf
        mu = angle_between_link_and_motion(u, tang)
    else:
        mu = angle_between_link_and_motion(u, tang)
    return LeverState(th, rate, D, L, rho, u, mu, Status.OK, "", vD)


def transmission_placard(mu_deg: float, cfg: TransmissionConfig | None = None) -> tuple[list[str], list[str]]:
    """The D36 transmission-angle placard for the drop link against the ARB lever: (codes, messages)."""
    cfg = cfg or TransmissionConfig()
    if not math.isfinite(mu_deg):
        return [], []
    if mu_deg < cfg.critical_deg:
        return [CRITICAL], [f"{CRITICAL}: ARB drop link / lever transmission angle {mu_deg:.2f}° < "
                            f"{cfg.critical_deg:g}° (toggle at 0°)"]
    if mu_deg < cfg.warning_deg:
        return [WARNING], [f"{WARNING}: ARB drop link / lever transmission angle {mu_deg:.2f}° < "
                           f"{cfg.warning_deg:g}°"]
    return [], []


# ----------------------------------------------------------------------------------------------- corner outputs

def bump_column(model: CornerModel, pose: Any) -> tuple[Arr, float]:
    """(dq/ds, dz_W/ds) of the bump-type column of a solved pose: ``wheel_centre_z`` or ``ground_contact``."""
    col = "wheel_centre_z" if "wheel_centre_z" in pose.qd else "ground_contact"
    qd = pose.qd[col]
    z1 = float(model.system.velocity_state(qd).pt("WC")[2])
    return qd, z1


def corner_arb_outputs(spec: ARBSpec, model: CornerModel, pose: Any, theta_prev: float = 0.0,
                       cfg: TransmissionConfig | None = None) -> dict[str, float]:
    """Per-corner ARB channels at a solved ``pose`` (an ``outputs.pose.Pose`` or a vehicle corner pose): lever angle
    (deg), one-sided ARB motion ratio R_A = dθ/dz_W (deg/mm), drop-link transmission angle (deg), drop-link end
    displacement rate along the link per wheel travel (mm/mm), and the lever's lever arm (mm)."""
    qd, z1 = bump_column(model, pose)
    st = lever_state(spec, model, pose.q, qd, theta_prev)
    if not st.ok:
        return {"arb_status_ok": 0.0}
    ra = st.rate / z1
    return {"arb_lever_angle_deg": st.theta * DEG, "arb_rate_deg_per_mm": ra * DEG,
            "arb_transmission_deg": st.transmission_deg,
            "arb_droplink_rate": float(st.u @ st.v_D) / z1 if st.v_D is not None else math.nan,
            "arb_lever_arm_mm": float(np.linalg.norm(st.rho)), "arb_status_ok": 1.0}


@dataclass
class ARBSummary:
    """ARB at the design pose of a symmetric axle (closed forms, s05): R_A (deg/mm one-sided), bar stiffness, roll
    stiffness K_bar R_A² T² (N·mm/rad and N·m/deg), wheel rates (pure roll 2K R_A², one-sided K R_A², heave 0),
    twist per roll R_A T (deg/deg), drop-link transmission angle, lever arm, drop-link length."""

    kind: str
    attach: str
    rate_deg_per_mm: float
    twist_per_roll: float
    track_mm: float
    k_bar_Nmm_per_rad: float
    k_bar_Nm_per_deg: float
    k_phi_Nmm_per_rad: float
    k_phi_Nm_per_deg: float
    wheel_rate_roll_N_per_mm: float
    wheel_rate_one_sided_N_per_mm: float
    wheel_rate_heave_N_per_mm: float
    transmission_deg: float
    lever_arm_mm: float
    drop_link_length_mm: float
    placards: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def arb_summary(spec: ARBSpec, model: CornerModel, track_mm: float, cfg: TransmissionConfig | None = None
                ) -> ARBSummary:
    """Closed-form ARB numbers at the design pose (``model`` driven by ``wheel_centre_z`` or ``ground_contact``)."""
    from suspkin.outputs.pose import solve_pose
    pose = solve_pose(model)
    out = corner_arb_outputs(spec, model, pose, cfg=cfg)
    ra = out["arb_rate_deg_per_mm"] / DEG
    K = spec.stiffness.k_Nmm_per_rad
    kphi = K * ra * ra * track_mm * track_mm
    codes, msgs = transmission_placard(out["arb_transmission_deg"], cfg)
    return ARBSummary(spec.kind, spec.attach, ra * DEG, ra * track_mm, track_mm, K, K / NMDEG_TO_NMMRAD, kphi,
                      kphi / NMDEG_TO_NMMRAD, 2 * K * ra * ra, K * ra * ra, 0.0, out["arb_transmission_deg"],
                      out["arb_lever_arm_mm"], spec.drop_link_length_mm, msgs)


def bar_rate_for_roll_stiffness(k_phi_Nm_per_deg: float, rate_deg_per_mm: float, track_mm: float) -> float:
    """Bar twist stiffness (N·mm/rad) that gives the axle roll stiffness ``k_phi_Nm_per_deg`` ("at the wheels",
    the team's convention) with one-sided ARB motion ratio R_A (deg/mm) and track T: K = K_φ/(R_A T)²."""
    ra = rate_deg_per_mm / DEG
    return k_phi_Nm_per_deg * NMDEG_TO_NMMRAD / (ra * track_mm) ** 2


def size_bar_for_target(spec: ARBSpec, model: CornerModel, track_mm: float, k_phi_Nm_per_deg: float,
                        active_length_mm: float | None = None, shear_modulus_MPa: float = 79_300.0,
                        id_over_od: float = 0.0) -> ARBSpec:
    """The spec with the bar stiffness that gives ``k_phi_Nm_per_deg`` at the wheels on this geometry (closed form at
    design), and the solid (or ID/OD = ``id_over_od``) steel bar diameter for it over ``active_length_mm`` (default:
    the type's active length). With blades, the torsion part is sized so torsion + blades in series give the target."""
    from suspkin.arb.model import default_active_length
    s = arb_summary(spec.with_stiffness(BarStiffness(1.0, "unit")), model, track_mm)
    K = bar_rate_for_roll_stiffness(k_phi_Nm_per_deg, s.rate_deg_per_mm, track_mm)
    L = active_length_mm if active_length_mm is not None else default_active_length(spec.kind, spec.junction,
                                                                                    spec.bearing)
    kt = K
    kb = spec.blade.rotational_rate_Nmm_per_rad() if spec.blade is not None else math.inf
    if spec.blade is not None:
        c = 1.0 / K - 2.0 / kb
        if not c > 0:
            # the two blades in series cap the bar at kb/2 even with a rigid torsion part: no bar reaches the target
            reach = kb / 2.0 * (s.rate_deg_per_mm / DEG * track_mm) ** 2 / NMDEG_TO_NMMRAD
            raise ARBError(f"{k_phi_Nm_per_deg:g} N·m/deg at the wheels is beyond what these blades allow: with a rigid "
                           f"torsion bar the two blades in series give at most {reach:.4g} N·m/deg (stiffer or "
                           f"shorter blades, or a larger blade angle, are needed)")
        kt = 1.0 / c
    od = solid_diameter_for(kt, L, shear_modulus_MPa, id_over_od) if math.isfinite(kt) else math.nan
    return spec.with_stiffness(BarStiffness(series(kt, kb / 2.0) if spec.blade else kt,
                                            f"sized for {k_phi_Nm_per_deg:g} N·m/deg at the wheels", kt, kb, od,
                                            od * id_over_od, L, shear_modulus_MPa, k_phi_Nm_per_deg))


# ----------------------------------------------------------------------------------------------- vehicle axle

def axle_arb_outputs(spec: ARBSpec, vp: Any, axle: str, cfg: TransmissionConfig | None = None) -> dict[str, float]:
    """Axle ARB channels at a vehicle pose ``vp`` (``suspkin.vehicle.VehiclePose``): bar twist θ_tw (deg), bar torque
    (N·m), dθ_tw/d(heave) (deg/mm), dθ_tw/d(roll) (deg/deg, Milliken's ARB linkage ratio), the velocity-form roll
    stiffness K_bar (dθ_tw/dφ)² (N·m/deg) and the drop-link axial forces (N, tension +) of both sides."""
    vm = vp.vehicle
    Ln, Rn = vm.axle_corners(axle)
    sl, sr = vp.corners[Ln], vp.corners[Rn]
    if not (sl.ok and sr.ok):
        return {"arb_status_ok": 0.0}
    ml, mr = vm.corners[Ln].model, vm.corners[Rn].model
    out: dict[str, float] = {}
    states = {}
    for nm, sol, m in ((Ln, sl, ml), (Rn, sr, mr)):
        states[nm] = {v: lever_state(spec, m, sol.q, sol.qd_motion[v]) for v in ("heave", "roll")}
    if not all(s.ok for d in states.values() for s in d.values()):
        return {"arb_status_ok": 0.0}
    th = states[Ln]["roll"].theta - states[Rn]["roll"].theta
    K = spec.stiffness.k_Nmm_per_rad
    out["arb_twist_deg"] = th * DEG
    out["arb_torque_Nm"] = K * th * 1e-3
    out["arb_twist_per_heave_deg_per_mm"] = (states[Ln]["heave"].rate - states[Rn]["heave"].rate) * DEG
    tw_roll = (states[Ln]["roll"].rate - states[Rn]["roll"].rate) * DEG        # per degree of roll -> deg/deg
    out["arb_twist_per_roll"] = tw_roll
    out["arb_k_phi_velocity_Nm_per_deg"] = K * tw_roll ** 2 / NMDEG_TO_NMMRAD    # dθ_tw/dφ is deg/deg = rad/rad
    nl, nr = drop_link_forces(spec, states[Ln]["roll"], states[Rn]["roll"])
    out["arb_droplink_left_N"], out["arb_droplink_right_N"] = nl, nr
    out["arb_transmission_min_deg"] = min(states[Ln]["roll"].transmission_deg, states[Rn]["roll"].transmission_deg)
    out["arb_status_ok"] = 1.0
    return out


def drop_link_forces(spec: ARBSpec, left: LeverState, right: LeverState) -> tuple[float, float]:
    """Drop-link axial forces (N, tension +) from the bar twist θ_tw = θ_L − θ_R: lever equilibrium about ê,
    N ê·(ρ × û_LD) + T = 0 with T_L = −K θ_tw, T_R = +K θ_tw and û_LD = (D − L)/ℓ."""
    K = spec.stiffness.k_Nmm_per_rad
    th = left.theta - right.theta
    e = spec.axis
    out = []
    for st, T in ((left, -K * th), (right, K * th)):
        den = float(e @ np.cross(st.rho, -st.u))
        out.append(-T / den if den != 0.0 else math.copysign(math.inf, -T))
    return out[0], out[1]


__all__ = ["ARBSummary", "BODY_POINTS", "LeverState", "arb_summary", "axle_arb_outputs", "bar_rate_for_roll_stiffness",
           "bump_column", "corner_arb_outputs", "drop_link_forces", "lever_state", "size_bar_for_target",
           "transmission_placard", "DEFAULT_CRITICAL_DEG", "DEFAULT_WARNING_DEG"]


def _mirror_name(n: str, pool: set[str]) -> str | None:
    """The mirror partner of a point name: ``*_L`` <-> ``*_R`` (and the model's internal ``AL`` <-> ``AR``); a name with
    no side suffix is its own partner (a centreline point such as the shear centre S)."""
    for a, b in (("_L", "_R"), ("_R", "_L")):
        if n.endswith(a):
            m = n[: -len(a)] + b
            return m if m in pool else None
    if n in ("AL", "AR"):
        return {"AL": "AR", "AR": "AL"}[n]
    return n if n in pool else None


def mirrored_attach(attach: str, model: Any) -> str:
    """The attachment of the bar's right-hand half on an axle model. ``axle`` stays ``axle`` (one rigid body).
    'points:A,B,C' maps each name to its mirror partner (``_L`` <-> ``_R``), and the mapped points must lie on the
    mirror body: a twist-beam left half's points map onto the right half (review parity F3: the right drop link used
    to stay rigid to the left half). Raises ``TopologyNotSupported`` when the points span two bodies or have no
    mirror partner."""
    from suspkin.model.corner import TopologyNotSupported
    if not attach.startswith("points:"):
        return attach
    names = attach[7:].split(",")
    bodies = getattr(model, "bodies", {})
    pool = set(model.system.all_points(model.q0))
    on = [b for b, pts in bodies.items() if all(n in pts for n in names)]
    if not on:
        raise TopologyNotSupported(f"ARB attachment {attach}: the points are not all on one body of the axle (bodies "
                                   f"{ {b: sorted(v) for b, v in bodies.items()} })")
    mapped = [_mirror_name(n, pool) for n in names]
    if any(m is None for m in mapped):
        raise TopologyNotSupported(f"ARB attachment {attach}: no mirror partner for "
                                   f"{[n for n, m in zip(names, mapped) if m is None]} (name the left-half points "
                                   "*_L with *_R partners, or give the right half explicitly)")
    mirror_body = {"left": "right", "right": "left"}
    want = [mirror_body.get(b, b) for b in on]
    if not any(all(m in bodies[b] for m in mapped) for b in want):
        raise TopologyNotSupported(f"ARB attachment {attach}: the mirrored points {mapped} are not on the mirror body "
                                   f"{want}")
    return "points:" + ",".join(m for m in mapped if m is not None)


def mirrored_spec(spec: ARBSpec, model: Any = None) -> ARBSpec:
    """The bar's right-hand half: every point mirrored in y (s01), same stiffness; the attachment mirrored onto the
    mirror body (``mirrored_attach``) when ``model`` is given."""
    from dataclasses import replace
    M = np.diag([1.0, -1.0, 1.0])
    attach = spec.attach if model is None else mirrored_attach(spec.attach, model)
    return replace(spec, rocker_end=M @ spec.rocker_end, lever_end=M @ spec.lever_end, junction=M @ spec.junction,
                   bearing=M @ spec.bearing, attach=attach)


def axle_level_arb(spec: ARBSpec, model: Any, pose: Any) -> dict[str, float]:
    """An anti-roll bar on an axle-level topology (parity phase): ``spec`` is the left half (drop link from the bar
    lever to the axle body, ``attach: axle``, or 'points:A,B,C' of either twist-beam half); the right half is its
    mirror image on the same axle, attached to the mirror body (``mirrored_attach``: the twist beam's other half). Lever angles θ_L and θ_R (θ_R measured about the mirrored axis is −θ on the left
    template, so θ_tw = θ_L + θ_R,phys: a reflection reverses the sense of rotation), their rates along the solved
    heave and roll columns, and the bar's roll stiffness K (∂θ_tw/∂φ)² (s05, the velocity form), N·mm/rad."""
    rspec = mirrored_spec(spec, model)
    left = lever_state(spec, model, pose.q, pose.qd["roll"])
    right = lever_state(rspec, model, pose.q, pose.qd["roll"])
    lh = lever_state(spec, model, pose.q, pose.qd["heave"])
    rh = lever_state(rspec, model, pose.q, pose.qd["heave"])
    dphi = -1.0 / model.track_wc
    tw = left.theta + right.theta
    dtw_dphi = (left.rate + right.rate) / dphi
    return {"theta_L_rad": left.theta, "theta_R_rad": right.theta, "twist_rad": tw,
            "twist_per_heave_rad_per_mm": lh.rate + rh.rate, "twist_per_roll": dtw_dphi,
            "k_phi_Nmm_per_rad": spec.stiffness.k_Nmm_per_rad * dtw_dphi ** 2,
            "ok": float(left.ok and right.ok)}
