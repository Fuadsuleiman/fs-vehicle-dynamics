"""Simple, stated stiffness models for the axle topologies (docs/build_notes_parity.md §8; deviations D51, D52).

The theory reference has no twist-beam or leaf-spring section (D48, D49 list the gaps), so both models are the
standard strength-of-materials ones, stated here and in the outputs:

**Twist-beam torsion** (Saint-Venant torsion of a prismatic beam; Timoshenko & Goodier, Theory of Elasticity §§ 104,
109; Roark's Formulas for Stress and Strain, table 10.1): K_t = G J / L_t (N·mm/rad), L_t the twisting length between
the trailing-arm junctions, with

* ``tube``: a closed circular tube, J = π (D⁴ − d⁴) / 32;
* ``open``: a thin-walled open section (the usual V / U / C twist-beam profile) of straight segments of length b_i and
  wall t_i, J = Σ b_i t_i³ / 3 (warping restraint at the arm junctions ignored: a lower bound);
* ``J_mm4`` (any section) or ``k_Nmm_per_rad`` directly (measured or from FEA, preferred).

The beam's roll stiffness follows by virtual work exactly as an anti-roll bar's (s05 "Anti-roll bar":
K_φ = K_bar (dθ_tw/dφ)²) with θ_tw the relative rotation of the two halves about the beam axis from the velocity
solution; it is zero in heave (the halves turn together). In the load solve the beam torque K_t θ is a known pair of
moments on the two halves (as the ARB's drop-link force, D43), and the locked springs carry the rest.

**Leaf-spring rate** (multi-leaf semi-elliptic spring as two cantilevers of half span l = L/2 carrying half the seat
load each; Shigley's Mechanical Engineering Design §10-15 / Bhandari, Design of Machine Elements §10.17; SAE HS-788):
graduated leaves form a uniform-strength (triangular plate) cantilever, δ_g = 6 P l³ / (E n_g b t³), full-length
leaves a prismatic one, δ_f = 4 P l³ / (E n_f b t³); in parallel the vertical rate at the seat is

    k = 4 E b t³ (3 n_f + 2 n_g) / (3 L³)      (N/mm; L eye-to-eye span, b leaf width, t leaf thickness)

with no inter-leaf friction, camber or shackle-angle effect (stated). In the axle model a leaf with a ``rate`` acts
as a vertical spring at its seat (an equivalent spring element from the seat to a point 1000 mm above it), so the
s05 spring-track rule (roll lever = seat spacing) comes out of the general form Σ k (∂x/∂φ)².
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

#: steel shear and Young's moduli (MPa = N/mm²) used when a spec names none (stated defaults)
G_STEEL_MPA = 79_300.0
E_STEEL_MPA = 206_000.0


class StiffnessSpecError(ValueError):
    """A torsion or leaf-rate spec that cannot be evaluated; the message names the key."""


@dataclass(frozen=True)
class Stiffness:
    """A stiffness value with the model that produced it (for reports)."""

    value: float
    unit: str
    model: str


def _num(d: Mapping[str, Any], key: str, default: float | None = None, positive: bool = True) -> float:
    v = d.get(key, default)
    try:
        x = float(v)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        raise StiffnessSpecError(f"{key} must be a number, got {v!r}") from None
    if not math.isfinite(x) or (positive and x <= 0):
        raise StiffnessSpecError(f"{key} must be a positive finite number, got {v!r}")
    return x


def torsion_constant(spec: Mapping[str, Any]) -> tuple[float, str]:
    """Saint-Venant torsion constant J (mm⁴) of a beam section spec (module docstring) and the formula used."""
    if "J_mm4" in spec:
        return _num(spec, "J_mm4"), "J given"
    sec = spec.get("section")
    if sec == "tube":
        D, d = _num(spec, "D_mm"), _num(spec, "d_mm", 0.0, positive=False)
        if not 0.0 <= d < D:
            raise StiffnessSpecError("tube: need 0 <= d_mm < D_mm")
        return math.pi * (D ** 4 - d ** 4) / 32.0, "closed tube J = pi (D^4 - d^4) / 32"
    if sec == "open":
        segs = spec.get("segments")
        if not isinstance(segs, (list, tuple)) or not segs:
            raise StiffnessSpecError("open section: segments must be a list of [length_mm, wall_mm]")
        J = 0.0
        for s in segs:
            try:
                b, t = float(s[0]), float(s[1])
            except (TypeError, ValueError, IndexError):
                raise StiffnessSpecError(f"open section segment {s!r} must be [length_mm, wall_mm]") from None
            if b <= 0 or t <= 0:
                raise StiffnessSpecError(f"open section segment {s!r}: lengths must be positive")
            J += b * t ** 3 / 3.0
        return J, "thin-walled open section J = sum b t^3 / 3"
    raise StiffnessSpecError("beam torsion: give k_Nmm_per_rad, J_mm4, section: tube (D_mm, d_mm) or section: open "
                             "(segments)")


def twist_beam_torsion(spec: Mapping[str, Any] | None, default_length_mm: float) -> Stiffness | None:
    """K_t = G J / L_t (N·mm/rad) of a twist-beam ``topology.beam`` block; None when no block is given (the rigid
    kinematic idealisation, D48: no beam roll stiffness)."""
    if not spec:
        return None
    if not isinstance(spec, Mapping):
        raise StiffnessSpecError("topology.beam must be a mapping")
    if "k_Nmm_per_rad" in spec:
        return Stiffness(_num(spec, "k_Nmm_per_rad"), "N*mm/rad", "beam torsional stiffness given")
    J, how = torsion_constant(spec)
    G = _num(spec, "G_MPa", G_STEEL_MPA)
    L = _num(spec, "length_mm", default_length_mm)
    return Stiffness(G * J / L, "N*mm/rad", f"Saint-Venant K = G J / L ({how}; G {G:g} MPa, L {L:g} mm)")


def leaf_rate(spec: Mapping[str, Any]) -> Stiffness:
    """Vertical rate at the seat (N/mm) of a multi-leaf semi-elliptic spring (module docstring):
    k = 4 E b t³ (3 n_f + 2 n_g) / (3 L³). ``spec``: span_mm, width_mm, thickness_mm, full_leaves (n_f, ≥ 0),
    graduated_leaves (n_g, ≥ 0, at least one leaf in all), E_MPa (default steel); or k_N_per_mm directly."""
    if not isinstance(spec, Mapping):
        raise StiffnessSpecError("leaf rate must be a mapping")
    if "k_N_per_mm" in spec:
        return Stiffness(_num(spec, "k_N_per_mm"), "N/mm", "leaf rate given")
    L, b, t = _num(spec, "span_mm"), _num(spec, "width_mm"), _num(spec, "thickness_mm")
    nf = _num(spec, "full_leaves", 1.0, positive=False)
    ng = _num(spec, "graduated_leaves", 0.0, positive=False)
    if nf + ng < 1:
        raise StiffnessSpecError("a leaf spring needs at least one leaf (full_leaves + graduated_leaves >= 1)")
    E = _num(spec, "E_MPa", E_STEEL_MPA)
    k = 4.0 * E * b * t ** 3 * (3.0 * nf + 2.0 * ng) / (3.0 * L ** 3)
    return Stiffness(k, "N/mm", f"multi-leaf semi-elliptic k = 4 E b t^3 (3 n_f + 2 n_g) / (3 L^3) (E {E:g} MPa, "
                                f"L {L:g}, b {b:g}, t {t:g} mm, n_f {nf:g}, n_g {ng:g})")


__all__ = ["Stiffness", "StiffnessSpecError", "torsion_constant", "twist_beam_torsion", "leaf_rate", "G_STEEL_MPA",
           "E_STEEL_MPA"]
