"""Strength of the suspension's tubes and anti-roll bars from the loads suspkin already computes (docs/strength.md).

Two closed-form checks, the ones a design review asks for:

* **A link as a pin-ended tube** (``link_check``): the axial force a wishbone leg, tie rod, push or pull rod carries
  against the load at which it yields (σ_y A) and, in compression, the load at which it buckles. Buckling is Euler's
  π² E I / (K L)² for a slender tube and Johnson's parabola σ_y A (1 − σ_y λ² / (4 π² E)) below the transition
  slenderness λ_c = sqrt(2 π² E / σ_y), where Euler would promise more than the material's yield (Shigley, Mechanical
  Engineering Design, columns). K is the effective length factor, 1.0 for rod ends at both ends.
* **An anti-roll bar's torsion section** (``bar_options``): the solid diameter and the hollow sections that give a
  wanted torsional rate over an active length (K = G J / L, J = π (D⁴ − d⁴) / 32), with the mass of each and the shear
  stress at a twist angle (τ = G θ D / (2 L)) against the shear yield σ_y / sqrt(3) (von Mises).

What these do not cover, and the results say so: bending (a wishbone leg with the pushrod mounted along it, a bent
tube, a lever arm of an anti-roll bar), the rod ends, inserts, welds and brackets (which usually fail before the
tube), fatigue, and the stiffness lost in the bar's arms and bearings. Material values are typical handbook figures:
use the certificate of the material you buy.
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

#: name -> (label, E MPa, G MPa, yield MPa, density kg/m³). Typical minimum or handbook values.
MATERIALS: dict[str, tuple[str, float, float, float, float]] = {
    "steel_4130_n": ("Steel 25CrMo4 / 4130, normalised", 205000.0, 80000.0, 435.0, 7850.0),
    "steel_42crmo4_qt": ("Steel 42CrMo4 / 4140, quenched and tempered", 210000.0, 81000.0, 900.0, 7850.0),
    "steel_s355": ("Steel S355", 210000.0, 81000.0, 355.0, 7850.0),
    "steel_e235": ("Steel E235 (mild)", 210000.0, 81000.0, 235.0, 7850.0),
    "aluminium_6061_t6": ("Aluminium 6061-T6", 68900.0, 26000.0, 276.0, 2700.0),
    "aluminium_7075_t6": ("Aluminium 7075-T6", 71700.0, 26900.0, 503.0, 2810.0),
    "titanium_gr5": ("Titanium Ti-6Al-4V", 113800.0, 44000.0, 880.0, 4430.0),
}


class StrengthError(ValueError):
    """An input that is not a tube, a material or a load."""


def material(name: str, custom: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """The material's values; ``custom`` overrides any of ``E_MPa``, ``G_MPa``, ``yield_MPa``, ``density_kg_m3``."""
    if name not in MATERIALS:
        raise StrengthError(f"unknown material '{name}': one of {', '.join(MATERIALS)}")
    label, E, G, sy, rho = MATERIALS[name]
    m = {"id": name, "label": label, "E_MPa": E, "G_MPa": G, "yield_MPa": sy, "density_kg_m3": rho}
    for k, v in (custom or {}).items():
        if k in m and k not in ("id", "label") and v not in (None, ""):
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) <= 0:
                raise StrengthError(f"{k} must be a positive number")
            m[k] = float(v)
            m["label"] = label + " (values changed)"
    return m


def tube(od_mm: float, wall_mm: float) -> dict[str, float]:
    """Section of a round tube: area (mm²), second moment of area I and polar J (mm⁴), radius of gyration (mm). A
    wall of half the diameter is a solid bar."""
    for name, v in (("outer diameter", od_mm), ("wall thickness", wall_mm)):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) <= 0:
            raise StrengthError(f"the {name} must be a positive number of mm")
    D, t = float(od_mm), float(wall_mm)
    if t > D / 2 + 1e-9:
        raise StrengthError(f"a wall of {t:g} mm does not fit in a {D:g} mm tube")
    d = max(D - 2 * t, 0.0)
    A = math.pi / 4 * (D * D - d * d)
    I = math.pi / 64 * (D ** 4 - d ** 4)
    return {"od_mm": D, "wall_mm": t, "id_mm": d, "area_mm2": A, "I_mm4": I, "J_mm4": 2 * I,
            "r_gyration_mm": math.sqrt(I / A)}


def link_check(length_mm: float, tension_N: float, compression_N: float, od_mm: float, wall_mm: float,
               mat: Mapping[str, Any], end_factor: float = 1.0) -> dict[str, Any]:
    """Safety factors of a pin-ended tube of ``length_mm`` carrying at most ``tension_N`` (>= 0) in tension and
    ``compression_N`` (>= 0, a magnitude) in compression. A factor is None when there is no such load."""
    if not (math.isfinite(length_mm) and length_mm > 0):
        raise StrengthError("the link length must be a positive number of mm")
    if not 0.5 <= float(end_factor) <= 2.1:
        raise StrengthError("the effective length factor must be between 0.5 and 2.1")
    sec = tube(od_mm, wall_mm)
    E, sy = float(mat["E_MPa"]), float(mat["yield_MPa"])
    A, r = sec["area_mm2"], sec["r_gyration_mm"]
    lam = float(end_factor) * float(length_mm) / r
    lam_c = math.sqrt(2 * math.pi ** 2 * E / sy)
    if lam >= lam_c:
        p_cr, method = math.pi ** 2 * E * A / lam ** 2, "Euler"
    else:
        p_cr, method = sy * A * (1.0 - sy * lam ** 2 / (4 * math.pi ** 2 * E)), "Johnson"
    p_y = sy * A
    T, C = max(float(tension_N), 0.0), max(float(compression_N), 0.0)
    sf_t = p_y / T if T > 1e-9 else None
    sf_cy = p_y / C if C > 1e-9 else None
    sf_b = p_cr / C if C > 1e-9 else None
    factors = [(v, k) for v, k in ((sf_t, "yield in tension"), (sf_cy, "yield in compression"), (sf_b, "buckling"))
               if v is not None]
    worst = min(factors) if factors else (None, "")
    return {**sec, "length_mm": float(length_mm), "slenderness": lam, "slenderness_transition": lam_c,
            "buckling_method": method, "yield_load_N": p_y, "buckling_load_N": p_cr,
            "sf_yield_tension": sf_t, "sf_yield_compression": sf_cy, "sf_buckling": sf_b,
            "sf_min": worst[0], "governs": worst[1],
            "mass_g": A * float(length_mm) * float(mat["density_kg_m3"]) * 1e-6}


def bar_rate(od_mm: float, wall_mm: float, length_mm: float, mat: Mapping[str, Any]) -> float:
    """Torsional rate of a tube's active length, N m per degree of twist."""
    sec = tube(od_mm, wall_mm)
    return float(mat["G_MPa"]) * sec["J_mm4"] / float(length_mm) * 1e-3 * math.pi / 180.0


def bar_options(rate_Nm_per_deg: float, length_mm: float, mat: Mapping[str, Any], twist_deg: float | None = None,
                ods_mm: Sequence[float] | None = None, min_wall_mm: float = 1.0) -> dict[str, Any]:
    """The solid bar and the hollow sections that give ``rate_Nm_per_deg`` (N m per degree of twist of the bar) over
    an active length ``length_mm``. ``twist_deg``: the largest twist in service, for the shear stress and its safety
    factor. ``ods_mm``: outer diameters to try (default: whole millimetres from the solid diameter up)."""
    for name, v in (("bar rate", rate_Nm_per_deg), ("active length", length_mm)):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) <= 0:
            raise StrengthError(f"the {name} must be a positive number")
    G, sy, rho = float(mat["G_MPa"]), float(mat["yield_MPa"]), float(mat["density_kg_m3"])
    L = float(length_mm)
    K = float(rate_Nm_per_deg) * 1e3 * 180.0 / math.pi            # N mm / rad
    J = K * L / G                                                 # mm⁴ needed
    d_solid = (32.0 * J / math.pi) ** 0.25
    tau_y = sy / math.sqrt(3.0)
    th = None if twist_deg is None else abs(math.radians(float(twist_deg)))

    def row(D: float, d: float) -> dict[str, Any]:
        A = math.pi / 4 * (D * D - d * d)
        tau = None if th is None else G * th * D / (2.0 * L)
        return {"od_mm": D, "id_mm": d, "wall_mm": (D - d) / 2.0, "solid": d <= 1e-9,
                "mass_g": A * L * rho * 1e-6, "shear_stress_MPa": tau,
                "sf_shear": None if tau is None or tau <= 1e-12 else tau_y / tau,
                "max_twist_deg": math.degrees(tau_y * 2.0 * L / (G * D)),
                "thin": 1e-9 < (D - d) / 2.0 < min_wall_mm}
    solid = row(d_solid, 0.0)
    if ods_mm is None:
        first = math.ceil(d_solid + 1e-9)
        ods_mm = [first + k for k in (0, 1, 2, 3, 4, 6, 8, 10)]
    hollow = []
    for D in ods_mm:
        D = float(D)
        if D ** 4 <= 32.0 * J / math.pi:
            continue                                               # smaller than the solid bar: cannot be this stiff
        d = (D ** 4 - 32.0 * J / math.pi) ** 0.25
        r = row(D, d)
        r["mass_saving_pct"] = 100.0 * (1.0 - r["mass_g"] / solid["mass_g"])
        hollow.append(r)
    notes = ["The torsion section only: the arms' bending and the bearings' play lower the rate the car sees, so "
             "the built bar is softer than this by a few percent to a few tens of percent.",
             "The stress is the nominal torsion stress on the outer surface: splines, flats, bends and welds raise "
             "it locally."]
    if th is None:
        notes.append("No twist angle given: the largest twist each section survives is listed instead of a safety "
                     "factor.")
    return {"rate_Nm_per_deg": float(rate_Nm_per_deg), "length_mm": L, "material": dict(mat), "twist_deg": twist_deg,
            "J_mm4": J, "shear_yield_MPa": tau_y, "solid": solid, "hollow": hollow, "notes": notes}


def materials_list() -> list[dict[str, Any]]:
    return [{"id": k, "label": v[0], "E_MPa": v[1], "G_MPa": v[2], "yield_MPa": v[3], "density_kg_m3": v[4]}
            for k, v in MATERIALS.items()]


__all__ = ["MATERIALS", "StrengthError", "bar_options", "bar_rate", "link_check", "material", "materials_list",
           "tube"]
