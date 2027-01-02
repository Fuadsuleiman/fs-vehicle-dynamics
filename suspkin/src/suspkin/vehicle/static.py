"""Static roll-stiffness split and roll gradient of the vehicle (s05 "Roll stiffness", "Roll gradient and its
singularity").

Springs plus anti-roll bars (suspkin.arb; ULM019 has none in CAD): per axle the closed form K_φ = ½ K_w T² with K_w = k MR² per wheel (s05,
Gillespie eq 6-26) and T the contact-point track, and the general solver form K_φ = Σ k (∂x_i/∂φ)² + Σ F_i
∂²x_i/∂φ² with ∂x_i/∂φ the spring compression per radian of body roll from the vehicle's roll velocity
solution (contact points on the ground, s05). The second term needs the static spring force F_i, here
F_i = (corner load − unsprung weight)/MR (virtual work, s05 "Wheel rate"), and ∂²x/∂φ² by central differences
of the exact first derivative at φ = ±δ; it is reported separately.

Roll gradient (s05): dφ/dA_y = W_s h₂ / (K_φf + K_φr − W_s h₂) rad/g, with W_s the sprung weight and h₂ the
sprung CG height above the kinematic roll axis (line through the front and rear KRC at design, s03); the
stiffness margin K_φ/(W_s h₂) is reported with it, no gradient for a margin ≤ 1, a warning below 2. Roll
positive = right side down in a left turn (A_y > 0), so the gradient is positive (s05).

Two roll gradients, labelled (s05 "ARB and tyres", rule adopted: report the suspension value and, separately,
the value including tyres):

* ``roll_gradient_deg_per_g`` / ``roll_gradient_suspension_deg_per_g``: the **suspension** roll gradient, body
  relative to the wheel centres with rigid tyres (the quantity of Blundell's virtual roll rig);
* ``roll_gradient_series_deg_per_g``: body relative to the ground with the tyres in series, s05's printed form
  1/K_φ = 1/K_φ,T + 1/(K_φ,s + K_φ,ARB), K_φ,T = ½ k_t T² (Milliken P10.3);
* ``roll_gradient_body_ground_deg_per_g``: body relative to the ground for a rigid chassis on compliant tyres
  with **all** of each axle's load transfer (elastic + roll-centre + unsprung) deflecting its tyres
  (``roll_response``; deviation D42: s05's series form puts only the elastic moment through the tyres).

The front share of the lateral load transfer (LLTD) is reported for both (rigid tyres: the s05 per-axle split;
compliant tyres: ``roll_response``); it is a different metric from the roll-stiffness split, because the
roll-centre (geometric) and unsprung transfers do not follow the stiffness split.

Vehicle mass, CG height, weight distribution and unsprung masses come from the load-case vehicle parameters
of the forces branch (``forces.cases.vehicle_from``: cases-file block over the Setup sheet over derived values);
every value is labelled with its source. The tyre vertical rate is the hardpoint files' vehicle block
``tyre_vertical_stiffness_N_per_mm`` (Setup sheet) unless given.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Mapping

import numpy as np

from suspkin.forces.cases import G, Vehicle, axle_from_file, vehicle_from
from suspkin.vehicle.model import VehicleModel, VehicleMotion
from suspkin.vehicle.outputs import axle_outputs
from suspkin.vehicle.solve import solve_motion

NM_PER_DEG = 1e-3 * math.pi / 180.0     # N·mm/rad -> N·m/deg


@dataclass
class RollStiffness:
    """Suspension roll stiffness and roll gradient (springs only; units in the field names)."""

    spring_rate_front_N_per_mm: float
    spring_rate_rear_N_per_mm: float
    motion_ratio_front: float
    motion_ratio_rear: float
    wheel_rate_front_N_per_mm: float
    wheel_rate_rear_N_per_mm: float
    track_front_mm: float
    track_rear_mm: float
    k_phi_front_Nmm_per_rad: float           # closed form ½ k MR² T²
    k_phi_rear_Nmm_per_rad: float
    k_phi_front_velocity_Nmm_per_rad: float  # Σ k (∂x/∂φ)², vehicle roll solve
    k_phi_rear_velocity_Nmm_per_rad: float
    k_phi_front_force_term_Nmm_per_rad: float   # Σ F ∂²x/∂φ²
    k_phi_rear_force_term_Nmm_per_rad: float
    front_share_pct: float
    sprung_mass_kg: float
    sprung_cg_height_mm: float
    sprung_front_fraction: float
    roll_axis_height_at_cg_mm: float
    h2_mm: float
    roll_gradient_deg_per_g: float          # suspension (rigid tyres), = roll_gradient_suspension_deg_per_g
    stiffness_margin: float
    # --- tyres (s05 "ARB and tyres"), labelled; NaN when no tyre rate is known
    tyre_rate_N_per_mm: float = math.nan
    k_phi_tyre_front_Nmm_per_rad: float = math.nan      # ½ k_t T²
    k_phi_tyre_rear_Nmm_per_rad: float = math.nan
    k_phi_total_front_Nmm_per_rad: float = math.nan     # suspension in series with the tyres
    k_phi_total_rear_Nmm_per_rad: float = math.nan
    front_share_total_pct: float = math.nan
    roll_gradient_suspension_deg_per_g: float = math.nan
    roll_gradient_series_deg_per_g: float = math.nan    # s05 series form
    roll_gradient_body_ground_deg_per_g: float = math.nan   # rigid chassis, all transfer through the tyres
    suspension_roll_front_deg_per_g: float = math.nan   # φ_s per axle in the body-ground solution
    suspension_roll_rear_deg_per_g: float = math.nan
    lltd_front_pct: float = math.nan                    # front share of lateral load transfer, rigid tyres (s05)
    lltd_front_tyres_pct: float = math.nan              # the same on compliant tyres (roll_response)
    # --- anti-roll bars (suspkin.arb); 0 without a bar. k_phi_front/rear_Nmm_per_rad include them (suspension)
    k_phi_springs_front_Nmm_per_rad: float = math.nan   # ½ k MR² T²
    k_phi_springs_rear_Nmm_per_rad: float = math.nan
    k_phi_arb_front_Nmm_per_rad: float = 0.0            # K_bar R_A² T² (closed form at design)
    k_phi_arb_rear_Nmm_per_rad: float = 0.0
    k_phi_arb_front_velocity_Nmm_per_rad: float = 0.0   # K_bar (dθ_tw/dφ)² from the vehicle roll solve
    k_phi_arb_rear_velocity_Nmm_per_rad: float = 0.0
    arb_twist_per_roll_front: float = 0.0               # dθ_tw/dφ (deg/deg), Milliken's ARB linkage ratio
    arb_twist_per_roll_rear: float = 0.0
    arb_rate_front_deg_per_mm: float = 0.0              # one-sided R_A = dθ/dz_W
    arb_rate_rear_deg_per_mm: float = 0.0
    arb_bar_front_Nm_per_deg: float = 0.0               # bar twist stiffness at the bar
    arb_bar_rear_Nm_per_deg: float = 0.0
    arb_wheel_rate_roll_front_N_per_mm: float = 0.0     # 2 K_bar R_A² (pure roll)
    arb_wheel_rate_roll_rear_N_per_mm: float = 0.0
    warnings: list[str] = field(default_factory=list)
    sources: dict[str, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        """Plain dict (floats, strings)."""
        return asdict(self)

    @property
    def k_phi_front_Nm_per_deg(self) -> float:
        return self.k_phi_front_Nmm_per_rad * NM_PER_DEG

    @property
    def k_phi_rear_Nm_per_deg(self) -> float:
        return self.k_phi_rear_Nmm_per_rad * NM_PER_DEG


@dataclass(frozen=True)
class RollResponse:
    """Steady roll per g of a rigid chassis on two axles (``roll_response``): body roll φ (relative to the ground),
    each axle's suspension roll φ_s, elastic moment, load transfer per wheel, LLTD (units in the names)."""

    roll_deg_per_g: float
    suspension_roll_front_deg_per_g: float
    suspension_roll_rear_deg_per_g: float
    elastic_moment_front_Nmm: float
    elastic_moment_rear_Nmm: float
    load_transfer_front_N: float           # per wheel, outer gains / inner loses
    load_transfer_rear_N: float
    lltd_front_pct: float


def roll_response(Ws: float, h2: float, K_s: tuple[float, float], track: tuple[float, float],
                  geometric: tuple[float, float], K_t: tuple[float, float] = (math.inf, math.inf),
                  pendulum: bool = True) -> RollResponse:
    """Rigid chassis on compliant tyres at A_y = 1 g (s05 moment balance, generalised; deviation D42).

    Unknowns: the elastic roll moments M_f, M_r reacted by the suspensions (springs + ARB, K_s,i in N·mm/rad) and
    the body roll φ relative to the ground (rad per g). Equations:

        M_f + M_r = W_s h₂ (1 + p φ)                       (sprung roll moment about the roll axis; p = 1 with the
                                                            pendulum term of s05, 0 for the simple form)
        φ = M_i / K_s,i + (M_i + G_i) / K_t,i,  i = f, r   (the same body roll at both axles: suspension roll plus
                                                            the tyre roll of that axle's whole load transfer)

    with G_i = W_s (share_i) z_RC,i + W_u,i z_u,i the roll-centre and unsprung moments (N·mm per g, ``geometric``)
    and K_t,i = ½ k_t T_i² the tyre roll stiffness (∞ = rigid tyres, which recovers s05's W_s h₂/(K − W_s h₂)).
    Load transfer per wheel ΔF_i = (M_i + G_i)/T_i; LLTD = ΔF_f/(ΔF_f + ΔF_r) in % (s05 per-axle form for rigid
    tyres). W_s in N, h₂ and tracks in mm. With p = 0 this is the team's ``ulm019_roll_model`` (version 2)."""
    Ksf, Ksr = K_s
    Ktf, Ktr = K_t
    Gf, Gr = geometric
    cf = 1.0 / Ktf if math.isfinite(Ktf) else 0.0
    cr = 1.0 / Ktr if math.isfinite(Ktr) else 0.0
    p = 1.0 if pendulum else 0.0
    # unknowns x = (M_f, M_r, φ)
    A = np.array([[1.0, 1.0, -p * Ws * h2],
                  [1.0 / Ksf + cf, 0.0, -1.0],
                  [0.0, 1.0 / Ksr + cr, -1.0]])
    b = np.array([Ws * h2, -Gf * cf, -Gr * cr])
    Mf, Mr, phi = np.linalg.solve(A, b)
    dFf = (Mf + Gf) / track[0]
    dFr = (Mr + Gr) / track[1]
    return RollResponse(math.degrees(phi), math.degrees(Mf / Ksf), math.degrees(Mr / Ksr), float(Mf), float(Mr),
                        float(dFf), float(dFr), 100.0 * dFf / (dFf + dFr))


def _arb_terms(vm: VehicleModel, vp0: Any, ax: str, T: float) -> dict[str, float]:
    """ARB contribution of one axle at design: closed form K_bar R_A² T² and the velocity form K_bar (dθ_tw/dφ)²
    (s05 "Damper ratio and ARB motion ratio"); zeros without a bar."""
    z = {"arb_closed": 0.0, "arb_vel": 0.0, "arb_twist_per_roll": 0.0, "arb_rate": 0.0, "arb_k": 0.0,
         "arb_wr_roll": 0.0}
    spec = vm.arbs.get(ax)
    if spec is None:
        return z
    from suspkin.arb.kinematics import axle_arb_outputs, corner_arb_outputs
    from suspkin.arb.model import NMDEG_TO_NMMRAD
    L, _ = vm.axle_corners(ax)
    c = corner_arb_outputs(spec, vm.corners[L].model, vp0.corners[L].pose)
    a = axle_arb_outputs(spec, vp0, ax)
    K = spec.stiffness.k_Nmm_per_rad
    ra = c["arb_rate_deg_per_mm"] / (180.0 / math.pi)
    return {"arb_closed": K * ra * ra * T * T, "arb_vel": a["arb_k_phi_velocity_Nm_per_deg"] * NMDEG_TO_NMMRAD,
            "arb_twist_per_roll": a["arb_twist_per_roll"], "arb_rate": c["arb_rate_deg_per_mm"],
            "arb_k": K / NMDEG_TO_NMMRAD, "arb_wr_roll": 2.0 * K * ra * ra}


def _dx_dphi(vm: VehicleModel, vp, name: str) -> float:  # noqa: ANN001
    """Spring (damper) compression per radian of body roll: −dℓ/dφ from the roll velocity column."""
    sol = vp.corners[name]
    S = vm.corners[name].model.system
    return -float(S.velocity_state(sol.qd_motion["roll"]).sc("s_d")) * 180.0 / math.pi


def roll_stiffness(vm: VehicleModel, cases_vehicle: Mapping[str, Any] | None = None,
                   spring_rates: Mapping[str, float] | None = None, delta_deg: float = 0.25,
                   tyre_rate: float | None = None) -> RollStiffness:
    """Static roll-stiffness split and roll gradient at the design pose (module docstring). ``cases_vehicle`` is
    a load-case file's ``vehicle`` block (overrides the Setup sheet); ``spring_rates`` {'front', 'rear'} N/mm
    overrides the files' ``spring_rate_N_per_mm``; ``tyre_rate`` (N/mm per tyre) overrides the files'
    ``tyre_vertical_stiffness_N_per_mm`` for the with-tyres values (NaN fields when neither is known)."""
    from suspkin.forces.axle_loads import axle_from_axle_file
    axles = {k: (axle_from_axle_file(vm.axle_ends[k].model.hardpoints, (spring_rates or {}).get(k), name=k)
                 if k in vm.axle_ends else axle_from_file(vm.hardpoint_files[k], (spring_rates or {}).get(k)))
             for k in ("front", "rear")}
    cv = dict(cases_vehicle or {})
    if vm.axle_ends:                       # an axle file has no Setup sheet: the geometric wheelbase (parity 2)
        cv.setdefault("wheelbase_mm", vm.wheelbase_mm)
    veh: Vehicle = vehicle_from(cv, axles, require_mu=False)   # no friction check here
    vp0 = solve_motion(vm, VehicleMotion())
    warn: list[str] = []
    res: dict[str, dict[str, float]] = {}
    wsum = {"front": 0.0, "rear": 0.0}
    corner_w = vm.vehicle_data.get("corner_weights_kg")
    cw = corner_w.get("value") if isinstance(corner_w, Mapping) else corner_w
    for ax in ("front", "rear"):
        a = axles[ax]
        T = vm.track_mm(ax)
        if ax in vm.axle_ends:             # an axle-level end (parity 2): the s05 general form of its own model
            ka = float(getattr(a, "arb_roll_stiffness_Nmm_per_rad", 0.0))
            kgen = float(a.roll_stiffness_Nmm_per_rad) - ka
            res[ax] = {"T": T, "kw": a.wheel_rate, "closed": kgen, "vel": kgen, "force": math.nan,
                       "k": a.spring_rate, "mr": a.motion_ratio, "arb_closed": ka, "arb_vel": ka,
                       "arb_twist_per_roll": math.nan, "arb_rate": math.nan, "arb_k": math.nan, "arb_wr_roll": math.nan}
            wsum[ax] = kgen + ka
            warn.append(f"{ax}: axle-level end ({vm.axle_ends[ax].model.topology_name}): K_phi by the s05 general "
                        "form sum k (dx/dphi)^2 (+ beam, ARB) of the axle model; no second-order force term")
            continue
        kw = a.spring_rate * a.motion_ratio ** 2
        L, R = vm.axle_corners(ax)
        dx = [_dx_dphi(vm, vp0, n) for n in (L, R)]
        kv = sum(a.spring_rate * d * d for d in dx)
        # second-order (force) term: F ∂²x/∂φ² by central differences of the exact ∂x/∂φ
        ft = math.nan
        if cw is not None:
            dd = []
            for s in (1.0, -1.0):
                vp = solve_motion(vm, VehicleMotion(roll_deg=s * delta_deg), vp0)
                dd.append([_dx_dphi(vm, vp, n) for n in (L, R)])
            h = 2 * math.radians(delta_deg)
            mu = veh.unsprung_mass_front_kg if ax == "front" else veh.unsprung_mass_rear_kg
            idx = (0, 1) if ax == "front" else (2, 3)
            F = [(float(cw[i]) - mu) * G / a.motion_ratio for i in idx]
            ft = sum(F[j] * (dd[0][j] - dd[1][j]) / h for j in range(2))
        res[ax] = {"T": T, "kw": kw, "closed": 0.5 * kw * T * T, "vel": kv, "force": ft, "k": a.spring_rate,
                   "mr": a.motion_ratio}
        arb = _arb_terms(vm, vp0, ax, T)
        res[ax].update(arb)
        wsum[ax] = res[ax]["closed"] + arb["arb_closed"]
    kf, kr = wsum["front"], wsum["rear"]
    ms, hs, ff = veh.sprung_mass_kg, veh.sprung_cg_height_mm, veh.sprung_front_fraction
    def _ax_out(ax: str) -> dict[str, float]:
        if ax in vm.axle_ends:
            return {"krc_z_mm": float(axles[ax].krc_height_mm)}
        return axle_outputs(vp0, ax)
    fa, ra = _ax_out("front"), _ax_out("rear")
    xf = 0.5 * (vm.design_contact("FL")[0] + vm.design_contact("FR")[0])
    xr = 0.5 * (vm.design_contact("RL")[0] + vm.design_contact("RR")[0])
    x_cg = xf - (1.0 - ff) * (xf - xr)
    t = (x_cg - xr) / (xf - xr)
    h_ra = ra["krc_z_mm"] + t * (fa["krc_z_mm"] - ra["krc_z_mm"])
    h2 = hs - h_ra
    Ws = ms * G
    # s05 "Singularity" rule, as mixed_roll_split (review parity F10): h₂ <= 0 has no overturning moment (margin ∞);
    # a margin <= 1 or a non-finite one (NaN springs or masses) has no gradient: the body has no restoring moment
    margin = (kf + kr) / (Ws * h2) if Ws * h2 > 0 else (math.inf if Ws * h2 <= 0 else math.nan)
    if not margin > 1.0 + 1e-9:            # (a margin of 1 to rounding: the roll equations are singular)
        grad = math.nan
        warn.append(f"stiffness margin {margin:.3g} <= 1: the body has no restoring moment (s05); no gradient"
                    if math.isfinite(margin) else
                    f"stiffness margin not finite ({margin}): K_phi {kf + kr:.4g} N mm/rad, W_s h2 {Ws * h2:.4g} N mm; "
                    "no gradient")
    else:
        grad = math.degrees(Ws * h2 / (kf + kr - Ws * h2))
        if margin < 2.0:
            warn.append(f"stiffness margin {margin:.3g} < 2 (s05 warning)")
    src = dict(veh.sources)
    src["spring_rate"] = "hardpoint file vehicle block (Setup sheet)" if not spring_rates else "argument"
    out = RollStiffness(
        res["front"]["k"], res["rear"]["k"], res["front"]["mr"], res["rear"]["mr"], res["front"]["kw"],
        res["rear"]["kw"], res["front"]["T"], res["rear"]["T"], kf, kr, res["front"]["vel"], res["rear"]["vel"],
        res["front"]["force"], res["rear"]["force"], 100.0 * kf / (kf + kr), ms, hs, ff, h_ra, h2, grad, margin,
        warnings=warn, sources=src)
    out.roll_gradient_suspension_deg_per_g = grad
    for ax in ("front", "rear"):
        setattr(out, f"k_phi_arb_{ax}_Nmm_per_rad", res[ax]["arb_closed"])
        setattr(out, f"k_phi_arb_{ax}_velocity_Nmm_per_rad", res[ax]["arb_vel"])
        setattr(out, f"arb_twist_per_roll_{ax}", res[ax]["arb_twist_per_roll"])
        setattr(out, f"arb_rate_{ax}_deg_per_mm", res[ax]["arb_rate"])
        setattr(out, f"arb_bar_{ax}_Nm_per_deg", res[ax]["arb_k"])
        setattr(out, f"arb_wheel_rate_roll_{ax}_N_per_mm", res[ax]["arb_wr_roll"])
        setattr(out, f"k_phi_springs_{ax}_Nmm_per_rad", res[ax]["closed"])
    # lateral load transfer split, rigid tyres (s05 per-axle form): geometric + unsprung moments per g
    Tf, Tr = res["front"]["T"], res["rear"]["T"]
    Gf = Ws * ff * fa["krc_z_mm"] + 2 * veh.unsprung_mass_front_kg * G * veh.unsprung_cg_front_mm
    Gr = Ws * (1.0 - ff) * ra["krc_z_mm"] + 2 * veh.unsprung_mass_rear_kg * G * veh.unsprung_cg_rear_mm
    if margin > 1.0 + 1e-9:
        rigid = roll_response(Ws, h2, (kf, kr), (Tf, Tr), (Gf, Gr))
        out.lltd_front_pct = rigid.lltd_front_pct
    kt = tyre_rate
    if kt is None:
        kt = next((hf.vehicle_value("tyre_vertical_stiffness_N_per_mm") for hf in vm.hardpoint_files.values()
                   if hasattr(hf, "vehicle_value") and hf.vehicle_value("tyre_vertical_stiffness_N_per_mm") is not None),
                  None)
        src["tyre_rate"] = "hardpoint file vehicle block (Setup sheet)" if kt is not None else "none"
    else:
        src["tyre_rate"] = "argument"
    if kt is not None and math.isfinite(float(kt)) and float(kt) > 0 and margin > 1.0 + 1e-9:
        kt = float(kt)
        Ktf, Ktr = 0.5 * kt * Tf * Tf, 0.5 * kt * Tr * Tr
        ktotf, ktotr = 1.0 / (1.0 / kf + 1.0 / Ktf), 1.0 / (1.0 / kr + 1.0 / Ktr)
        out.tyre_rate_N_per_mm = kt
        out.k_phi_tyre_front_Nmm_per_rad, out.k_phi_tyre_rear_Nmm_per_rad = Ktf, Ktr
        out.k_phi_total_front_Nmm_per_rad, out.k_phi_total_rear_Nmm_per_rad = ktotf, ktotr
        out.front_share_total_pct = 100.0 * ktotf / (ktotf + ktotr)
        if ktotf + ktotr > Ws * h2:
            out.roll_gradient_series_deg_per_g = math.degrees(Ws * h2 / (ktotf + ktotr - Ws * h2))
        rr = roll_response(Ws, h2, (kf, kr), (Tf, Tr), (Gf, Gr), (Ktf, Ktr))
        out.roll_gradient_body_ground_deg_per_g = rr.roll_deg_per_g
        out.suspension_roll_front_deg_per_g = rr.suspension_roll_front_deg_per_g
        out.suspension_roll_rear_deg_per_g = rr.suspension_roll_rear_deg_per_g
        out.lltd_front_tyres_pct = rr.lltd_front_pct
    return out


__all__ = ["RollResponse", "RollStiffness", "roll_response", "roll_stiffness"]
