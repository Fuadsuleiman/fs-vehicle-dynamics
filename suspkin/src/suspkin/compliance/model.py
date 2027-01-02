"""Compliant elements of a corner and their stated default stiffnesses (s09 "Compliance and elastokinematics",
"Bushing models"; Knapczyk & Maniowski 2006 M2: links as axial springs).

Every value here is an ASSUMPTION unless the user gives one (``suspkin.compliance/1`` YAML ``elements``
block). Units: N/mm, mm, MPa.

Element types (``CompliantSpec``):

* ``links``: axial link stiffness EA/L of each two-force member (wishbone legs, tie rod / toe link, push/pullrod),
  from a tube (OD, wall, E) per member name or the default;
* ``rod_ends``: rod-end radial / axial rates (the ends of the tie rod or toe link and of the push/pullrod: a
  two-force member loads its rod end radially along the link, so only ûᵀ C û enters, in series with the link);
* ``inboard_bearings``: the wishbone legs' chassis-side spherical bearings, radial / axial with the bore along the
  arm's mount axis (front → rear pickup), in series with the leg along its direction;
* ``ball_joints``: the upright's spherical bearings at LBJ and UBJ as a 3 × 3 spring R diag(k_r, k_r, k_a) Rᵀ between
  the arm's node and the upright's node (bore along LBJ → UBJ); in the generic assembly of the other topologies
  (``compliance.generic``) ball joints are rigid unless ``ball_joints`` is given (``generic_ball_joint``);
* ``brackets``: chassis pickup (tab / bracket) 3 × 3 stiffness, isotropic default, per-pickup override (diagonal in
  the vehicle axes, or a full 3 × 3);
* ``bushings``: optional 3 × 3 bushes R diag(k) Rᵀ at a pickup, in series with its bracket (torsional rates do not
  enter: each leg is pin-ended, so no moment reaches a single pickup in the truss idealisation, s09);
* ``rack``: steering rack and column support along the rack axis (rack-steered axles); ``spring``: the main spring
  (rate from the hardpoint file unless given);
* extension points ``upright``, ``rocker``, ``arm_brackets``: axial stiffness of those bodies' internal virtual bars
  (default rigid, ``inf``).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.library import default as _lib_default, preset as _lib_preset

Arr = NDArray[np.float64]
INF = math.inf
SCHEMA = "suspkin.compliance/1"


class ComplianceError(ValueError):
    """A bad compliance description (user-facing boundary)."""


@dataclass(frozen=True)
class Tube:
    """Round tube for EA/L: outer diameter and wall (mm), Young's modulus (MPa); wall ≥ OD/2 = solid."""

    od_mm: float
    wall_mm: float
    E_MPa: float = float(_lib_default("compliance.link_tube.E_MPa"))

    @property
    def area_mm2(self) -> float:
        di = max(0.0, self.od_mm - 2.0 * self.wall_mm)
        return math.pi / 4.0 * (self.od_mm ** 2 - di ** 2)

    def rate(self, length_mm: float) -> float:
        """Axial rate EA/L (N/mm)."""
        return self.E_MPa * self.area_mm2 / length_mm


@dataclass(frozen=True)
class Bearing:
    """Spherical bearing or rod end: radial and axial rates (N/mm)."""

    radial_N_per_mm: float
    axial_N_per_mm: float

    def compliance(self, bore_axis: Arr) -> Arr:
        """3 × 3 compliance R diag(1/k_r, 1/k_r, 1/k_a) Rᵀ with the bore along ``bore_axis`` (mm/N)."""
        a = np.asarray(bore_axis, float)
        a = a / np.linalg.norm(a)
        P = np.outer(a, a)
        cr = 1.0 / self.radial_N_per_mm if math.isfinite(self.radial_N_per_mm) else 0.0
        ca = 1.0 / self.axial_N_per_mm if math.isfinite(self.axial_N_per_mm) else 0.0
        return cr * (np.eye(3) - P) + ca * P


def _default_tube() -> "Tube":
    t = _lib_default("compliance.link_tube")
    return Tube(float(t["od_mm"]), float(t["wall_mm"]), float(t["E_MPa"]))


def _default_bearing(kind: str) -> "Bearing":
    """A bearing class of the options library named by defaults.yaml ``compliance.<kind>`` (bearings.yaml)."""
    b = _lib_preset("bearings", _lib_default(f"compliance.{kind}"))
    return Bearing(float(b["radial_N_per_mm"]), float(b["axial_N_per_mm"]))


@dataclass
class CompliantSpec:
    """The compliant elements of one corner (module docstring). ``brackets`` maps a chassis point key (LF, LR, UF,
    UR, TRI, RA1, RA2, DC) to a 3 × 3 stiffness (N/mm); ``bushings`` a point key to a 3 × 3 stiffness in series."""

    link_default: Tube | None = field(default_factory=lambda: _default_tube())
    links: dict[str, Tube | float] = field(default_factory=dict)     # member name -> tube or rate (N/mm; inf rigid)
    rod_end: Bearing | None = field(default_factory=lambda: _default_bearing("rod_end"))
    inboard_bearing: Bearing | None = field(default_factory=lambda: _default_bearing("inboard_bearing"))
    ball_joint: Bearing | None = field(default_factory=lambda: _default_bearing("ball_joint"))
    bracket_default: float = field(default_factory=lambda: float(_lib_preset(
        "brackets", _lib_default("compliance.bracket"))["k_N_per_mm"]))
    brackets: dict[str, Arr] = field(default_factory=dict)
    bushings: dict[str, Arr] = field(default_factory=dict)
    rack_N_per_mm: float = field(default_factory=lambda: float(_lib_default("compliance.rack_N_per_mm")))
    spring_N_per_mm: float | None = None
    upright_N_per_mm: float = INF
    rocker_N_per_mm: float = INF
    arm_brackets_N_per_mm: float = INF
    assumptions: list[str] = field(default_factory=list)
    #: ball joints of the generic assembly (``compliance.generic``, every topology but the double wishbone): None =
    #: rigid (the default); set from the file's ``ball_joints`` when given
    generic_ball_joint: Bearing | None = None
    #: per-link overrides of the rod ends and of the inboard bearings (bushes), by member name (e.g. tie_rod,
    #: pushrod, lower_wishbone_front_leg); a link not named uses ``rod_end`` / ``inboard_bearing``
    rod_ends_by_link: dict[str, Bearing] = field(default_factory=dict)
    inboard_bearings_by_link: dict[str, Bearing] = field(default_factory=dict)

    def rod_end_of(self, link: str) -> Bearing | None:
        """The rod end of a link (its override, else the default)."""
        return self.rod_ends_by_link.get(link, self.rod_end)

    def inboard_bearing_of(self, link: str) -> Bearing | None:
        """The inboard bearing (or bush) of a wishbone leg (its override, else the default)."""
        return self.inboard_bearings_by_link.get(link, self.inboard_bearing)

    def scaled(self, factor: float) -> "CompliantSpec":
        """Every finite stiffness multiplied by ``factor`` (the rigid limit as factor → ∞; the spring is kept)."""
        def t(x: Tube | float) -> Tube | float:
            if isinstance(x, Tube):
                return Tube(x.od_mm, x.wall_mm, x.E_MPa * factor)
            return x * factor
        def b(x: Bearing | None) -> Bearing | None:  # noqa: E306
            return None if x is None else Bearing(x.radial_N_per_mm * factor, x.axial_N_per_mm * factor)
        return CompliantSpec(t(self.link_default) if self.link_default else None, {k: t(v) for k, v in self.links.items()},
                             b(self.rod_end), b(self.inboard_bearing), b(self.ball_joint), self.bracket_default * factor,
                             {k: v * factor for k, v in self.brackets.items()},
                             {k: v * factor for k, v in self.bushings.items()}, self.rack_N_per_mm * factor,
                             self.spring_N_per_mm, self.upright_N_per_mm * factor, self.rocker_N_per_mm * factor,
                             self.arm_brackets_N_per_mm * factor, list(self.assumptions), b(self.generic_ball_joint),
                             {k: b(v) for k, v in self.rod_ends_by_link.items()},
                             {k: b(v) for k, v in self.inboard_bearings_by_link.items()})

    def bracket(self, key: str) -> Arr:
        """3 × 3 stiffness at chassis point ``key`` (bracket in series with any bush), N/mm; inf → rigid (None-like)."""
        Kb = self.brackets.get(key)
        Kb = np.diag([self.bracket_default] * 3) if Kb is None else np.asarray(Kb, float)
        if key in self.bushings:
            Ku = np.asarray(self.bushings[key], float)
            Kb = np.linalg.inv(np.linalg.inv(Kb) + np.linalg.inv(Ku)) if np.all(np.isfinite(Kb)) else Ku
        return Kb

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        return {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in d.items()}


def _num(v: Any, name: str, allow_inf: bool = True) -> float:
    if isinstance(v, str) and v.strip().lower() in ("inf", "rigid"):
        return INF
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise ComplianceError(f"{name} must be a number (N/mm, mm or MPa), got {v!r}") from exc
    if not (x > 0) or (not allow_inf and not math.isfinite(x)) or math.isnan(x):
        raise ComplianceError(f"{name} must be > 0" + ("" if allow_inf else " and finite"))
    return x


def _tube(d: Any, name: str) -> Tube | float:
    if isinstance(d, Mapping):
        return Tube(_num(d.get("od_mm"), f"{name}.od_mm", False), _num(d.get("wall_mm"), f"{name}.wall_mm", False),
                    _num(d.get("E_MPa", _lib_default("compliance.link_tube.E_MPa")), f"{name}.E_MPa", False))
    return _num(d, name)


def _bearing(d: Any, name: str) -> Bearing | None:
    if d is None or (isinstance(d, str) and d.lower() == "rigid"):
        return None
    if not isinstance(d, Mapping):
        raise ComplianceError(f"{name} must be {{radial_N_per_mm, axial_N_per_mm}} or 'rigid'")
    return Bearing(_num(d.get("radial_N_per_mm"), f"{name}.radial_N_per_mm"),
                   _num(d.get("axial_N_per_mm"), f"{name}.axial_N_per_mm"))


def _k3(v: Any, name: str) -> Arr:
    a = np.asarray(v, dtype=object)
    if a.shape == ():
        return np.diag([_num(v, name)] * 3)
    if a.shape == (3,):
        return np.diag([_num(x, name) for x in v])
    if a.shape == (3, 3):
        K = np.array([[float(x) for x in r] for r in v])
        if not np.allclose(K, K.T) or np.linalg.eigvalsh(K).min() <= 0:
            raise ComplianceError(f"{name} must be symmetric positive definite")
        return K
    raise ComplianceError(f"{name} must be a number, [kx, ky, kz] or a 3 × 3 matrix (N/mm)")


def spec_from_dict(d: Mapping[str, Any] | None, source: str = "elements") -> CompliantSpec:
    """Parse an ``elements`` block (``docs/arb_compliance_format.md``); missing items keep the stated defaults."""
    d = dict(d or {})
    known = {"links", "rod_ends", "inboard_bearings", "ball_joints", "brackets", "bushings", "rack", "spring",
             "upright", "rocker", "arm_brackets", "assumptions"}
    bad = set(d) - known
    if bad:
        raise ComplianceError(f"{source}: unknown element keys {sorted(bad)} (known: {sorted(known)})")
    sp = CompliantSpec()
    lk = d.get("links") or {}
    if not isinstance(lk, Mapping):
        raise ComplianceError(f"{source}.links must be a mapping")
    if "default" in lk:
        t = _tube(lk["default"], f"{source}.links.default")
        sp.link_default = t if isinstance(t, Tube) else None
        if not isinstance(t, Tube):
            sp.links["*"] = t
    for k, v in lk.items():
        if k != "default":
            sp.links[k] = _tube(v, f"{source}.links.{k}")
    for key, attr, per in (("rod_ends", "rod_end", "rod_ends_by_link"),
                           ("inboard_bearings", "inboard_bearing", "inboard_bearings_by_link")):
        if key not in d:
            continue
        v = d[key]
        if isinstance(v, Mapping) and set(v) - {"radial_N_per_mm", "axial_N_per_mm"}:
            # per link: {default: {...}, tie_rod: {...}, ...}
            if "default" in v:
                setattr(sp, attr, _bearing(v["default"], f"{source}.{key}.default"))
            for link, bv in v.items():
                if link != "default":
                    b = _bearing(bv, f"{source}.{key}.{link}")
                    if b is not None:
                        getattr(sp, per)[str(link)] = b
        else:
            setattr(sp, attr, _bearing(v, f"{source}.{key}"))
    if "ball_joints" in d:
        sp.ball_joint = _bearing(d["ball_joints"], f"{source}.ball_joints")
        sp.generic_ball_joint = sp.ball_joint          # given: also the generic assembly's ball joints
    br = d.get("brackets")
    if br is not None:
        if isinstance(br, Mapping):
            if "default" in br:
                sp.bracket_default = _num(br["default"], f"{source}.brackets.default")
            for k, v in br.items():
                if k != "default":
                    sp.brackets[k] = _k3(v, f"{source}.brackets.{k}")
        else:
            sp.bracket_default = _num(br, f"{source}.brackets")
    for k, v in (d.get("bushings") or {}).items():
        if not isinstance(v, Mapping) or "k" not in v:
            raise ComplianceError(f"{source}.bushings.{k} must be {{k: [kx, ky, kz], R: 3x3 axes (columns)}}")
        R = np.asarray(v.get("R", np.eye(3)), float)
        if R.shape != (3, 3) or not np.allclose(R.T @ R, np.eye(3), atol=1e-6):
            raise ComplianceError(f"{source}.bushings.{k}.R must be an orthonormal 3 × 3 (columns = bush axes)")
        kk = [_num(x, f"{source}.bushings.{k}.k", False) for x in v["k"]]
        sp.bushings[k] = R @ np.diag(kk) @ R.T
    if "rack" in d:
        sp.rack_N_per_mm = _num(d["rack"], f"{source}.rack")
    if "spring" in d and d["spring"] is not None:
        sp.spring_N_per_mm = _num(d["spring"], f"{source}.spring")
    for key in ("upright", "rocker", "arm_brackets"):
        if key in d:
            setattr(sp, f"{key}_N_per_mm", _num(d[key], f"{source}.{key}"))
    sp.assumptions = [str(a) for a in d.get("assumptions", []) or []]
    return sp


__all__ = ["Bearing", "ComplianceError", "CompliantSpec", "INF", "SCHEMA", "Tube", "spec_from_dict"]
