"""Static roll-stiffness split and roll gradient of the vehicle (s05 "Roll stiffness", "Roll gradient and its
singularity").

Springs only (ULM019 has no ARB): per axle the closed form K_φ = ½ K_w T² with K_w = k MR² per wheel (s05,
Gillespie eq 6-26) and T the contact-point track, and the general solver form K_φ = Σ k (∂x_i/∂φ)² + Σ F_i
∂²x_i/∂φ² with ∂x_i/∂φ the spring compression per radian of body roll from the vehicle's roll velocity
solution (contact points on the ground, s05). The second term needs the static spring force F_i, here
F_i = (corner load − unsprung weight)/MR (virtual work, s05 "Wheel rate"), and ∂²x/∂φ² by central differences
of the exact first derivative at φ = ±δ; it is reported separately.

Roll gradient (s05): dφ/dA_y = W_s h₂ / (K_φf + K_φr − W_s h₂) rad/g, with W_s the sprung weight and h₂ the
sprung CG height above the kinematic roll axis (line through the front and rear KRC at design, s03); the
stiffness margin K_φ/(W_s h₂) is reported with it, no gradient for a margin ≤ 1, a warning below 2. Roll
positive = right side down in a left turn (A_y > 0), so the gradient is positive (s05).

Vehicle mass, CG height, weight distribution and unsprung masses come from the load-case vehicle parameters
of the forces branch (``forces.cases.vehicle_from``: cases-file block over the Setup sheet over derived values);
every value is labelled with its source.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Mapping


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
    roll_gradient_deg_per_g: float
    stiffness_margin: float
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


def _dx_dphi(vm: VehicleModel, vp, name: str) -> float:  # noqa: ANN001
    """Spring (damper) compression per radian of body roll: −dℓ/dφ from the roll velocity column."""
    sol = vp.corners[name]
    S = vm.corners[name].model.system
    return -float(S.velocity_state(sol.qd_motion["roll"]).sc("s_d")) * 180.0 / math.pi


def roll_stiffness(vm: VehicleModel, cases_vehicle: Mapping[str, Any] | None = None,
                   spring_rates: Mapping[str, float] | None = None, delta_deg: float = 0.25) -> RollStiffness:
    """Static roll-stiffness split and roll gradient at the design pose (module docstring). ``cases_vehicle`` is
    a load-case file's ``vehicle`` block (overrides the Setup sheet); ``spring_rates`` {'front', 'rear'} N/mm
    overrides the files' ``spring_rate_N_per_mm``."""
    axles = {k: axle_from_file(vm.hardpoint_files[k], (spring_rates or {}).get(k)) for k in ("front", "rear")}
    veh: Vehicle = vehicle_from(dict(cases_vehicle or {}), axles)
    vp0 = solve_motion(vm, VehicleMotion())
    warn: list[str] = []
    res: dict[str, dict[str, float]] = {}
    wsum = {"front": 0.0, "rear": 0.0}
    corner_w = vm.vehicle_data.get("corner_weights_kg")
    cw = corner_w.get("value") if isinstance(corner_w, Mapping) else corner_w
    for ax in ("front", "rear"):
        a = axles[ax]
        T = vm.track_mm(ax)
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
        wsum[ax] = res[ax]["closed"]
    kf, kr = wsum["front"], wsum["rear"]
    ms, hs, ff = veh.sprung_mass_kg, veh.sprung_cg_height_mm, veh.sprung_front_fraction
    fa, ra = axle_outputs(vp0, "front"), axle_outputs(vp0, "rear")
    xf = 0.5 * (vm.design_contact("FL")[0] + vm.design_contact("FR")[0])
    xr = 0.5 * (vm.design_contact("RL")[0] + vm.design_contact("RR")[0])
    x_cg = xf - (1.0 - ff) * (xf - xr)
    t = (x_cg - xr) / (xf - xr)
    h_ra = ra["krc_z_mm"] + t * (fa["krc_z_mm"] - ra["krc_z_mm"])
    h2 = hs - h_ra
    Ws = ms * G
    margin = (kf + kr) / (Ws * h2)
    if margin <= 1.0:
        grad = math.nan
        warn.append(f"stiffness margin {margin:.3g} <= 1: the body has no restoring moment (s05); no gradient")
    else:
        grad = math.degrees(Ws * h2 / (kf + kr - Ws * h2))
        if margin < 2.0:
            warn.append(f"stiffness margin {margin:.3g} < 2 (s05 warning)")
    src = dict(veh.sources)
    src["spring_rate"] = "hardpoint file vehicle block (Setup sheet)" if not spring_rates else "argument"
    return RollStiffness(
        res["front"]["k"], res["rear"]["k"], res["front"]["mr"], res["rear"]["mr"], res["front"]["kw"],
        res["rear"]["kw"], res["front"]["T"], res["rear"]["T"], kf, kr, res["front"]["vel"], res["rear"]["vel"],
        res["front"]["force"], res["rear"]["force"], 100.0 * kf / (kf + kr), ms, hs, ff, h_ra, h2, grad, margin,
        warn, src)


__all__ = ["RollStiffness", "roll_stiffness"]
