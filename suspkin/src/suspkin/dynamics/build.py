"""Build the dynamics model of a setup: corner maps from the engine, the tyre, mass properties and force elements
(``Car``), and the static equilibrium that fixes the spring preloads in ride-height mode."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np
import yaml

from suspkin.dynamics.elements import Aero, Brakes, DamperTable, Powertrain, Stops
from suspkin.dynamics.maps import CH, CarMaps, cached_axle_map
from suspkin.dynamics.model import G, Model, Params, Road, initial_state, static_equilibrium
from suspkin.dynamics.setup import Setup, SetupError, inertia_estimate
from suspkin.tyre import MF52Tyre, load_tir, tyre_from_tir

S_RANGE_MM = (-45.0, 45.0, 2.5)
RACK_STEP_MM = 2.5
NMDEG_TO_NMRAD = 180.0 / math.pi


@dataclass
class Car:
    """A compiled setup: ``params`` (with the static spring preloads solved), the corner ``maps``, the ``setup``,
    ``static`` (the static state at rest) and ``info`` (derived values for reports: masses, CG, inertias, wheel rates,
    roll stiffness, ARB ratios, the assumed list)."""

    setup: Setup
    params: Params
    maps: CarMaps
    static: Any
    info: dict[str, Any] = field(default_factory=dict)

    def model(self, road: Road | None = None) -> Model:
        return Model(self.params, road)


def _arb_spec(s: Setup, axle: str) -> tuple[Any, Any]:
    """(ARBSpec or None, geometry document for the cache key) of an axle."""
    from suspkin.arb.model import arb_from_dict
    g = s.get(f"arb.{axle}.geometry")
    if not g:
        return None, None
    path = s.resolve_path(g)
    assert path is not None
    doc = yaml.safe_load(path.read_text())
    geo = {k: v for k, v in doc.items() if k != "stiffness"}
    spec = arb_from_dict({**geo, "stiffness": {"at_bar_Nm_per_deg": 1.0}}, str(path))
    return spec, geo


def build_car(s: Setup, progress: Callable[[float, str], None] | None = None, use_cache: bool = True,
              tyre: MF52Tyre | None = None) -> Car:
    """Compile a setup into a model (corner maps cached on disk)."""
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.vehicle.model import axle_offset

    hf_f, hf_r = load_hardpoints(s.front_file), load_hardpoints(s.rear_file)
    off_r = axle_offset(hf_f, hf_r)
    max_rack = float(s.get("steering.max_rack_mm"))
    rr = math.ceil((max_rack + 1e-9) / RACK_STEP_MM) * RACK_STEP_MM
    specs = {ax: _arb_spec(s, ax) for ax in ("front", "rear")}

    def prog(a: float, b: float) -> Callable[[float, str], None] | None:
        if progress is None:
            return None
        return lambda f, m: progress(a + (b - a) * f, m)

    fmap = cached_axle_map(s.front_file, "front", np.zeros(3), S_RANGE_MM, (-rr, rr, RACK_STEP_MM), specs["front"][0],
                           specs["front"][1], prog(0.0, 0.8), use_cache)
    rmap = cached_axle_map(s.rear_file, "rear", off_r, S_RANGE_MM, None, specs["rear"][0], specs["rear"][1],
                           prog(0.8, 0.9), use_cache)
    if not fmap.has_rack:
        raise SetupError("the front axle has no rack: the simulator steers the front axle")
    rack_note = ""
    if float(fmap.rack.max()) < max_rack - 1e-9:
        # the linkage locks before the stated rack travel: steer only as far as the corner solves
        rack_note = (f"the front linkage does not solve beyond ±{float(fmap.rack.max()):g} mm of rack, so the rack limit "
                     f"is {float(fmap.rack.max()):g} mm instead of {max_rack:g} mm")
        max_rack = float(fmap.rack.max())
    for ax, m in (("front", fmap), ("rear", rmap)):
        rate = s.get(f"arb.{ax}.rate_deg_per_mm")
        if not m.has_arb_geometry and rate not in (None, ""):
            # no ARB geometry: a linear lever angle θ = R_A z_W with the given (assumed) ARB motion ratio R_A
            i0 = CH["th"][0]
            ra = math.radians(float(rate)) * 1e3            # rad/m
            m.V = m.V.copy()
            m.D = m.D.copy()
            m.V[:, :, i0] = ra * m.s[None, :]
            m.V[:, :, i0 + 1] = ra
            m.D[:, :, i0] = ra
            m.D[:, :, i0 + 1] = 0.0
    maps = CarMaps(fmap, rmap)
    custom_tyre = tyre is not None
    if tyre is None:
        tpath = s.resolve_path(s.get("tyre.file"))
        assert tpath is not None
        kz = s.get("tyre.vertical_stiffness_N_per_mm")
        pk = s.values.get("tyre", {}).get("pressure_kPa")
        # MF 5.2 or MF 6.1 by the file's FITTYP (the pressure is used by MF 6.1 only)
        tyre = tyre_from_tir(load_tir(tpath, accept_mf61=True), {"LMUX": float(s.get("tyre.LMUX")),
                                                                 "LMUY": float(s.get("tyre.LMUY"))},
                             None if kz in (None, "") else float(kz) * 1e3,
                             None if pk in (None, "") else float(pk) * 1e3)
    if tyre.Cz <= 0:
        raise SetupError("the tyre has no vertical stiffness: give tyre.vertical_stiffness_N_per_mm")
    side = tyre.side if tyre.side in ("LEFT", "RIGHT") else "LEFT"
    mirror = np.array([1.0, -1.0, 1.0, -1.0]) * (1.0 if side == "LEFT" else -1.0)
    # ------------------------------------------------ mass properties
    e0 = maps.evaluate(np.zeros(4), 0.0)
    W0 = e0["W"]
    x_f, x_r = float(W0[:2, 0].mean()), float(W0[2:, 0].mean())
    L = x_f - x_r
    M = float(s.get("mass.total_kg"))
    fw = float(s.get("mass.front_weight_fraction"))
    h = float(s.get("mass.cg_height_mm")) * 1e-3
    uf, ur = (float(x) for x in s.get("mass.unsprung_kg"))
    m_u = np.array([uf, uf, ur, ur])
    Ms = M - m_u.sum()
    if Ms <= 0:
        raise SetupError("mass.total_kg must exceed the four unsprung masses")
    r_tot = np.array([x_f - (1.0 - fw) * L, float(s.get("mass.cg_y_mm")) * 1e-3, h])
    r_cg = (M * r_tot - (m_u[:, None] * W0).sum(0)) / Ms
    track = float(np.mean([W0[0, 1] - W0[1, 1], W0[2, 1] - W0[3, 1]]))
    inert = inertia_estimate(s, Ms, L, track)
    I_s = np.diag([inert["Ixx"], inert["Iyy"], inert["Izz"]])
    jf, jr = (float(x) for x in s.get("mass.wheel_inertia_kgm2"))
    J_w = np.array([jf, jf, jr, jr])
    jrot = float(s.get("powertrain.motor.rotor_inertia_kgm2") or 0.0)
    layout = str(s.get("powertrain.layout"))
    G_ratio = float(s.get("powertrain.motor.reduction"))
    hub = {"hub4": [1, 1, 1, 1], "rear_hub2": [0, 0, 1, 1]}.get(layout, [0, 0, 0, 0])
    J_r = jrot * np.array(hub, float)
    if layout in ("rear_diff", "front_diff"):
        # one motor on the body through the diff: its reflected inertia adds to the driven wheels' spin (no rotor
        # on the upright, so no rotor gyroscopics there)
        d = [1, 1, 0, 0] if layout == "front_diff" else [0, 0, 1, 1]
        J_w = J_w + 0.5 * jrot * G_ratio ** 2 * np.array(d, float)
    G_r = np.full(4, G_ratio)
    # ------------------------------------------------ elements
    k = np.array([float(s.get(f"springs.{a}.rate_N_per_mm")) * 1e3 for a in ("front", "front", "rear", "rear")])
    pre = [s.get(f"springs.{a}.preload_N") for a in ("front", "front", "rear", "rear")]
    rh_mode = np.array([v in (None, "") for v in pre])
    F_pre = np.array([0.0 if v in (None, "") else float(v) for v in pre])
    dampers = tuple(DamperTable.from_tables(s.get(f"dampers.{a}.bump"), s.get(f"dampers.{a}.rebound"))
                    for a in ("front", "rear"))
    K_arb = np.array([float(s.get(f"arb.{a}.at_bar_Nm_per_deg")) * NMDEG_TO_NMRAD for a in ("front", "rear")])
    for a, i in (("front", 0), ("rear", 2)):
        if K_arb[i // 2] > 0 and not np.any(maps.V[i, :, :, CH["th_s"][0]]):
            raise SetupError(f"arb.{a}: a bar stiffness needs the ARB geometry (arb.{a}.geometry, a suspkin.arb/1 "
                             f"file) or an ARB motion ratio (arb.{a}.rate_deg_per_mm)")

    def per_corner(key: str, scale: float) -> np.ndarray:
        return np.array([float(s.get(f"stops.{a}.{key}")) * scale for a in ("front", "front", "rear", "rear")])

    stops = Stops(per_corner("bump_gap_mm", 1e-3), per_corner("bump_rate_N_per_mm", 1e3),
                  per_corner("progression_mm", 1e-3), per_corner("droop_gap_mm", 1e-3),
                  per_corner("droop_rate_N_per_mm", 1e3))
    rhm = s.get("aero.ride_height_map") or {}
    aero = Aero(float(s.get("aero.ClA_m2")), float(s.get("aero.CdA_m2")), float(s.get("aero.front_split")),
                float(s.get("aero.air_density_kg_m3")), float(s.get("aero.drag_height_mm")) * 1e-3,
                *(None if not rhm.get(k_) else np.asarray(rhm[k_], float) * (1e-3 if k_.endswith("_mm") else 1.0)
                  for k_ in ("front_mm", "ClA_scale_front", "rear_mm", "ClA_scale_rear")))
    mot = s.get("powertrain.motor")
    pt = Powertrain(str(s.get("powertrain.layout")), float(mot["peak_torque_Nm"]), float(mot["reduction"]),
                    float(mot["max_power_kW"]) * 1e3, float(mot["max_speed_rpm"]), float(mot["efficiency"]),
                    float(s.get("powertrain.total_power_limit_kW") or 0.0) * 1e3, str(s.get("powertrain.diff")),
                    bool(s.get("powertrain.traction_control.enabled")),
                    float(s.get("powertrain.traction_control.slip_target")),
                    split=str(s.get("powertrain.torque_split")))
    if hasattr(tyre, "fx0"):
        fzg = np.linspace(0.0, 4.0 * float(getattr(tyre, "Fz0", 1000.0)), 41)
        kk = np.linspace(0.0, 0.5, 101)
        pk = [float(np.max(np.abs(tyre.fx0(np.full(101, f), kk, np.zeros(101))[0]))) if f > 0 else 0.0 for f in fzg]
        pt.fx_peak_table = (fzg, np.asarray(pk))
        pt.wheel_radius = float(tyre.R0)
    br = Brakes(float(s.get("brakes.max_total_torque_Nm")), float(s.get("brakes.bias_front")),
                s.get("brakes.location") == "outboard")
    crr = s.get("tyre.rolling_resistance")
    if crr in (None, ""):
        crr = None if tyre.QSY1 != 0.0 else 0.015
    else:
        crr = float(crr)
    tau = np.asarray(s.get("tyre.low_speed_damping_s"), float)
    params = Params(maps, tyre, mirror, m_u, Ms, I_s, r_cg, J_w, J_r, G_r, k, F_pre, e0["L"].copy(), dampers, K_arb, stops, aero,
                    np.array([x_f, x_r]), pt, br, crr, tau, max_rack, float(s.get("steering.rack_rate_mm_per_s")),
                    rh_mode)
    from suspkin.tyre.thermal import TyreThermal          # lumped tyre temperature (off unless enabled)
    params.thermal = TyreThermal.from_setup(s.values.get("tyre", {}).get("thermal"))
    model = Model(params)
    st = static_equilibrium(model, initial_state(model, 0.0))
    params.ride_height_mode = np.zeros(4, bool)
    info = car_info(s, params, maps, st, inert, track, L, r_tot)
    if rack_note:
        info["notes"] = list(info.get("notes", [])) + [rack_note]
    car = Car(s, params, maps, st, info)
    car.custom_tyre = custom_tyre
    return car


def car_info(s: Setup, p: Params, maps: CarMaps, st: Any, inert: dict[str, float], track: float, L: float,
             r_tot: np.ndarray) -> dict[str, Any]:
    """Derived values at the static design pose (SI and the usual display units)."""
    e = maps.evaluate(np.zeros(4), 0.0)
    mr = -e["L_s"]
    wheel_rate = p.k_spring * mr ** 2                      # N/m, s05 K_w = MR² k (no static spring-force term)
    tf = float(e["W"][0, 1] - e["W"][1, 1])
    tr = float(e["W"][2, 1] - e["W"][3, 1])
    th_s = e["th_s"]
    k_phi_spring = [0.5 * (wheel_rate[0] + wheel_rate[1]) / 2 * tf ** 2, 0.5 * (wheel_rate[2] + wheel_rate[3]) / 2 * tr ** 2]
    # ARB at the wheels: K_bar (dθ_tw/dφ)², dθ_tw/dφ = θ_s (T/2) on each side (velocity form, s05)
    twist_per_roll = [0.5 * tf * (abs(th_s[0]) + abs(th_s[1])), 0.5 * tr * (abs(th_s[2]) + abs(th_s[3]))]
    k_phi_arb = [float(p.K_arb[i]) * twist_per_roll[i] ** 2 for i in range(2)]
    assumed = list(s.assumed)
    if not (s.values.get("mass", {}).get("inertia")):
        assumed.append("mass.inertia (scaled estimate)")
    return {"mass_total_kg": p.M_total, "mass_sprung_kg": p.M_s, "unsprung_kg": p.m_u.tolist(),
            "cg_total_m": r_tot.tolist(), "cg_sprung_m": p.r_cg.tolist(), "inertia_kgm2": inert,
            "wheelbase_m": L, "track_front_m": tf, "track_rear_m": tr, "motion_ratio": mr.tolist(),
            "wheel_rate_N_per_mm": (wheel_rate * 1e-3).tolist(), "spring_preload_N": p.F_preload.tolist(),
            "k_phi_springs_Nm_per_deg": [k / NMDEG_TO_NMRAD for k in k_phi_spring],
            "k_phi_arb_Nm_per_deg": [k / NMDEG_TO_NMRAD for k in k_phi_arb],
            "arb_twist_per_roll": twist_per_roll, "arb_bar_Nm_per_deg": (p.K_arb / NMDEG_TO_NMRAD).tolist(),
            "static_Fz_N": None, "tyre": p.tyre.summary(), "assumed": assumed,
            "sources": s.sources, "static_s_mm": (st.s * 1e3).tolist(),
            "map_failed_points": {"front": maps.front.failed, "rear": maps.rear.failed}}


def load_car(path: str | Path, progress: Callable[[float, str], None] | None = None) -> Car:
    """Read a setup file and compile it."""
    from suspkin.dynamics.setup import load_setup
    return build_car(load_setup(path), progress)


__all__ = ["Car", "build_car", "load_car", "G"]
