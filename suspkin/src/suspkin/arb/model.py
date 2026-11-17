"""Anti-roll bar (ARB) description: geometry, bar type and torsional stiffness (s05 "Damper ratio and ARB motion
ratio", s09 "Rotational springs and ARBs").

Geometry (the spreadsheet's ARB rows, front F19–F22, rear R18–R21; the Simscape template's 4-point lever ARB
``AntiRollBar_Droplink_Rod_Lever4Points`` has the same four points, ``sSuspension``, ``sOutboard``, ``sInboard``,
``sMount``, and one revolute "ARB Flex" with the bar stiffness ``k`` between the two halves):

=================  ============================  ================================  ==================
key                spreadsheet                   Simscape template                 role
=================  ============================  ================================  ==================
``rocker_end``     F19 / R18 drop link, rocker   ``sSuspension`` (= Bellcrank       D, on the rocker (or
                   end                           ``sAntiRollBar``)                  another body)
``lever_end``      F20 / R19 drop link, lever    ``sOutboard``                      L, on the lever
``junction``       F21 / R20 lever-to-bar        ``sInboard``                       J, on the bar axis
``bearing``        F22 / R21 bar bearing         ``sMount``                         B, on the bar axis
=================  ============================  ================================  ==================

Constraints (each side): the drop link D–L is a distance; the lever (rigid with the bar end) rotates about the
bar axis J → B; D is rigid on its body. The bar couples the two sides only through its stiffness, so the corner
kinematics are unchanged (the ARB adds no DOF and no rigid constraint) and the lever angle is a closed-form
function of the corner pose (``suspkin.arb.kinematics``).

Bar types (all use the same kinematics; the type selects the stiffness model and the defaults):

* ``u_bar``: a transverse torsion bar between the two junctions, levers at its ends; active length default |J_L − J_R|
  (the two junctions mirrored about y = 0).
* ``t_bar``: a bar with a central mount on the centreline (the Simscape template: one flex joint at the mount
  centre); the two half bars twist relative to each other; active length default 2|J − B| with B the central
  bearing.
* ``blade``: a U-bar whose levers are blades (adjustable by turning the blade); each blade's bending compliance at the
  drop link is in series with the bar torsion: 1/K = 1/K_torsion + 2/(k_blade a²) (a = lever arm). The blade tip rate
  is unsymmetric bending with the tip free sideways (a drop link with rod ends) unless ``tip: guided`` (``Blade``).

Stiffness K_bar (N·mm/rad) is the end-to-end twist stiffness: the torque that twists one lever by 1 rad relative to
the other. From geometry: K = G J / L_active with J = π (OD⁴ − ID⁴)/32 (Blundell eq 6.3; the Simscape template
comment ``pi*(D^4-d^4)*G/32``); or given directly in N·m/deg at the bar. A target "at the wheels" (the team's
MATLAB convention: the axle roll stiffness the bar adds, N·m/deg) is converted with the geometry's twist per roll
(``suspkin.arb.kinematics.bar_rate_for_roll_stiffness``).

Units: mm, N, rad inside; N·m/deg only at the boundary (input and display).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml
from numpy.typing import ArrayLike, NDArray

from suspkin.library import default as _library_default, preset as _library_preset

Arr = NDArray[np.float64]

SCHEMA = "suspkin.arb/1"
BAR_TYPES = ("u_bar", "t_bar", "blade")
BODIES = ("rocker", "upright", "lower_wishbone", "upper_wishbone",
          # parity phase: any topology's moving body (suspkin.arb.kinematics.attachment_points)
          "carrier", "knuckle", "strut", "lower_arm", "arm", "axle")
#: generic attachments also accepted: 'arm_<name>' (a multilink A-arm) and 'points:A,B,C' (three named points of one
#: rigid body: the generic drop-link attachment)
POINT_KEYS = ("rocker_end", "lever_end", "junction", "bearing")
#: hardpoint-file extra_points written by the xlsx importer for the four ARB rows
EXTRA_POINT_NAMES = {"rocker_end": "ARB_DROPLINK_ROCKER", "lever_end": "ARB_DROPLINK_LEVER",
                     "junction": "ARB_LEVER_BAR", "bearing": "ARB_MOUNT"}
#: N·m/deg -> N·mm/rad
NMDEG_TO_NMMRAD = 1e3 * 180.0 / math.pi
_STEEL = _library_preset("arb", _library_default("arb.material"))     # suspkin/library/arb.yaml
STEEL_G_MPA = float(_STEEL["G_MPa"])     # shear modulus of the default bar material (assumption unless given)
STEEL_E_MPA = float(_STEEL["E_MPa"])


class ARBError(ValueError):
    """A bad ARB description (user-facing boundary)."""


#: blade tip conditions: 'free' (the drop link has rod ends, a two-force member: the tip is free to move across the
#: load, the default) or 'guided' (the tip is held on the load line, e.g. a slider or a link stiff sideways)
BLADE_TIPS = ("free", "guided")


@dataclass(frozen=True)
class Blade:
    """Blade lever: rectangular section ``width`` × ``thickness`` (mm), cantilever ``length`` (mm, bar axis to the
    drop link), turned by ``angle_deg`` about its own length (0 = flat: the drop link bends it about its thin
    direction, the soft setting; 90 = edge-on, the stiff setting); Young's modulus E (MPa); ``tip`` the tip
    condition (``BLADE_TIPS``): 'free' (default, a drop link with rod ends) or 'guided' (tip held on the load line).

    The section's principal second moments are I₁ = b t³/12 (soft) and I₂ = t b³/12 (stiff); the drop-link force F
    is at θ = ``angle_deg`` to the soft principal axis. With the tip free sideways (unsymmetric bending: each
    principal component bends on its own, F cosθ L³/(3 E I₁) and F sinθ L³/(3 E I₂), and the deflection along F is
    their projection) the compliance along the load is L³/(3E) · (cos²θ/I₁ + sin²θ/I₂). Only a tip guided along the
    load (no sideways deflection) gives the stiffness form 3E/L³ · (I₁ cos²θ + I₂ sin²θ), the second moment about
    the rotated axis; it is stiffer at every angle between 0 and 90° (up to ~18× at 45° for a 25 × 3 mm blade).
    Both agree at 0 and 90° (D44)."""

    width_mm: float
    thickness_mm: float
    length_mm: float
    angle_deg: float = 0.0
    youngs_MPa: float = STEEL_E_MPA
    tip: str = "free"

    def __post_init__(self) -> None:
        if self.tip not in BLADE_TIPS:
            raise ARBError(f"blade tip must be one of {BLADE_TIPS}, got {self.tip!r}")
        for k in ("width_mm", "thickness_mm", "length_mm", "youngs_MPa"):
            v = getattr(self, k)
            if not (math.isfinite(v) and v > 0):
                raise ARBError(f"blade {k} must be a finite number > 0, got {v!r}")
        if not math.isfinite(self.angle_deg):
            raise ARBError("blade angle_deg must be finite")

    def principal_moments_mm4(self) -> tuple[float, float]:
        """(I₁, I₂) = (b t³/12, t b³/12): about the soft and the stiff principal axis (mm⁴)."""
        b, t = self.width_mm, self.thickness_mm
        return b * t ** 3 / 12.0, t * b ** 3 / 12.0

    def tip_rate_N_per_mm(self) -> float:
        """Cantilever tip rate along the drop-link force (N/mm). Tip free (default):
        k = 3E / (L³ (cos²θ/I₁ + sin²θ/I₂)); tip guided: k = 3E (I₁ cos²θ + I₂ sin²θ)/L³ (class docstring)."""
        L, E = self.length_mm, self.youngs_MPa
        I1, I2 = self.principal_moments_mm4()
        c, s = math.cos(math.radians(self.angle_deg)), math.sin(math.radians(self.angle_deg))
        if self.tip == "guided":
            return 3.0 * E * (I1 * c * c + I2 * s * s) / L ** 3
        return 3.0 * E / (L ** 3 * (c * c / I1 + s * s / I2))

    def rotational_rate_Nmm_per_rad(self) -> float:
        """Rate of the lever rotation at the bar seen through the blade: k_tip a² (N·mm/rad), a = length."""
        return self.tip_rate_N_per_mm() * self.length_mm ** 2


@dataclass(frozen=True)
class BarStiffness:
    """End-to-end bar twist stiffness ``k_Nmm_per_rad`` (and N·m/deg), with its parts and how it was found."""

    k_Nmm_per_rad: float
    source: str
    torsion_Nmm_per_rad: float = math.nan
    blade_Nmm_per_rad: float = math.nan       # one blade's rotational rate (two in series with the torsion)
    od_mm: float = math.nan
    id_mm: float = math.nan
    active_length_mm: float = math.nan
    shear_modulus_MPa: float = math.nan
    target_at_wheels_Nm_per_deg: float = math.nan   # set when the bar was sized from a wheel-roll target

    @property
    def k_Nm_per_deg(self) -> float:
        return self.k_Nmm_per_rad / NMDEG_TO_NMMRAD

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def torsion_rate(od_mm: float, id_mm: float, active_length_mm: float, shear_modulus_MPa: float = STEEL_G_MPA) -> float:
    """K = G J / L, J = π (OD⁴ − ID⁴)/32 (N·mm/rad; mm, MPa). Raises ARBError for impossible sizes."""
    if not (od_mm > 0 and 0 <= id_mm < od_mm and active_length_mm > 0 and shear_modulus_MPa > 0):
        raise ARBError(f"bar size must satisfy OD > ID >= 0, L > 0, G > 0 (got OD {od_mm}, ID {id_mm}, "
                       f"L {active_length_mm}, G {shear_modulus_MPa})")
    J = math.pi * (od_mm ** 4 - id_mm ** 4) / 32.0
    return shear_modulus_MPa * J / active_length_mm


def series(*rates: float) -> float:
    """Springs in series: 1/Σ(1/k) (inf entries ignored)."""
    c = sum(1.0 / k for k in rates if math.isfinite(k))
    return 1.0 / c if c > 0 else math.inf


def solid_diameter_for(k_Nmm_per_rad: float, active_length_mm: float, shear_modulus_MPa: float = STEEL_G_MPA,
                       id_over_od: float = 0.0) -> float:
    """Outer diameter (mm) of a bar with ID/OD = ``id_over_od`` that has twist stiffness k over the active length."""
    J = k_Nmm_per_rad * active_length_mm / shear_modulus_MPa
    return (32.0 * J / (math.pi * (1.0 - id_over_od ** 4))) ** 0.25


@dataclass(frozen=True)
class ARBSpec:
    """One axle's anti-roll bar: left-template points (reference frame of the axle file, mm), type, the body the drop
    link's lower end is on, the stiffness, a name and the stated assumptions."""

    kind: str
    rocker_end: Arr
    lever_end: Arr
    junction: Arr
    bearing: Arr
    stiffness: BarStiffness
    attach: str = "rocker"
    blade: Blade | None = None
    name: str = ""
    assumptions: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.kind not in BAR_TYPES:
            raise ARBError(f"ARB type must be one of {BAR_TYPES}, got {self.kind!r}")
        if not (self.attach in BODIES or self.attach.startswith("arm_") or
                (self.attach.startswith("points:") and len(self.attach[7:].split(",")) == 3)):
            raise ARBError(f"ARB drop link must attach to one of {BODIES}, 'arm_<name>' or 'points:A,B,C' (three "
                           f"points of one body), got {self.attach!r}")
        for k in POINT_KEYS:
            v = np.asarray(getattr(self, k), float)
            if v.shape != (3,) or not np.all(np.isfinite(v)):
                raise ARBError(f"ARB point {k} must be three finite numbers (mm)")
            object.__setattr__(self, k, v)
        e = self.bearing - self.junction
        if np.linalg.norm(e) < 1e-6:
            raise ARBError("ARB junction and bearing coincide: the bar axis is undefined")
        if np.linalg.norm(self.lever_end - self.rocker_end) < 1e-6:
            raise ARBError("ARB drop link has zero length")
        if self.lever_arm_mm < 1e-6:
            raise ARBError("ARB lever end lies on the bar axis: zero lever arm")
        if not (self.stiffness.k_Nmm_per_rad >= 0 and math.isfinite(self.stiffness.k_Nmm_per_rad)):
            raise ARBError("ARB stiffness must be finite and >= 0")

    # ---------------------------------------------------------------- geometry
    @property
    def axis(self) -> Arr:
        """Unit bar axis J → B (template)."""
        e = self.bearing - self.junction
        return e / np.linalg.norm(e)

    @property
    def lever_arm_mm(self) -> float:
        """Perpendicular distance of the lever end from the bar axis (mm)."""
        e = self.bearing - self.junction
        e = e / np.linalg.norm(e)
        d = self.lever_end - self.junction
        return float(np.linalg.norm(d - (d @ e) * e))

    @property
    def drop_link_length_mm(self) -> float:
        return float(np.linalg.norm(self.lever_end - self.rocker_end))

    def shifted(self, dv: ArrayLike) -> "ARBSpec":
        """The same bar translated by ``dv`` (mm), as the vehicle does with the rear axle file."""
        d = np.asarray(dv, float)
        return replace(self, rocker_end=self.rocker_end + d, lever_end=self.lever_end + d, junction=self.junction + d,
                       bearing=self.bearing + d)

    def with_stiffness(self, k: BarStiffness) -> "ARBSpec":
        return replace(self, stiffness=k)

    def points(self) -> dict[str, Arr]:
        return {k: getattr(self, k) for k in POINT_KEYS}

    def to_dict(self) -> dict[str, Any]:
        d = {"schema": SCHEMA, "type": self.kind, "attach": self.attach, "name": self.name,
             "points": {k: [float(x) for x in getattr(self, k)] for k in POINT_KEYS},
             "stiffness": self.stiffness.to_dict(), "assumptions": list(self.assumptions)}
        if self.blade is not None:
            d["blade"] = asdict(self.blade)
        return d


def default_active_length(kind: str, junction: Arr, bearing: Arr) -> float:
    """U-bar / blade: |J_L − J_R| with J_R the mirror of J (y → −y); T-bar: 2|J − B| (central mount)."""
    if kind == "t_bar":
        return 2.0 * float(np.linalg.norm(np.asarray(junction, float) - np.asarray(bearing, float)))
    return 2.0 * abs(float(np.asarray(junction, float)[1]))


def stiffness_from_dict(d: Mapping[str, Any], kind: str, junction: Arr, bearing: Arr,
                        blade: Blade | None = None) -> BarStiffness:
    """``{at_bar_Nm_per_deg: k}`` or ``{bar: {od_mm, id_mm, active_length_mm, shear_modulus_MPa}}`` (geometry), plus
    a blade in series when ``blade`` is given. ``{at_wheels_Nm_per_deg: K}`` returns a placeholder (NaN rate, the
    target kept) that ``kinematics.size_bar_for_target`` resolves with the corner geometry."""
    if not isinstance(d, Mapping):
        raise ARBError("ARB stiffness must be a mapping")
    keys = {"at_bar_Nm_per_deg", "bar", "at_wheels_Nm_per_deg"} & set(d)
    if len(keys) != 1:
        raise ARBError("ARB stiffness: give exactly one of at_bar_Nm_per_deg, bar, at_wheels_Nm_per_deg")
    kb = blade.rotational_rate_Nmm_per_rad() if blade is not None else math.inf
    if "at_bar_Nm_per_deg" in d:
        k = _num(d["at_bar_Nm_per_deg"], "at_bar_Nm_per_deg")
        if k < 0:
            raise ARBError("at_bar_Nm_per_deg must be >= 0")
        kt = k * NMDEG_TO_NMMRAD
        return BarStiffness(series(kt, kb / 2.0) if blade else kt, "given at the bar", kt, kb)
    if "bar" in d:
        b = d["bar"]
        if not isinstance(b, Mapping):
            raise ARBError("ARB stiffness.bar must be a mapping {od_mm, id_mm, active_length_mm, shear_modulus_MPa}")
        od = _num(b.get("od_mm"), "od_mm")
        idd = _num(b.get("id_mm", 0.0), "id_mm")
        L = b.get("active_length_mm")
        L = default_active_length(kind, junction, bearing) if L is None else _num(L, "active_length_mm")
        G = _num(b.get("shear_modulus_MPa", STEEL_G_MPA), "shear_modulus_MPa")
        kt = torsion_rate(od, idd, L, G)
        return BarStiffness(series(kt, kb / 2.0) if blade else kt, "geometry G J / L" + (" + blades" if blade else ""),
                            kt, kb, od, idd, L, G)
    K = _num(d["at_wheels_Nm_per_deg"], "at_wheels_Nm_per_deg")
    return BarStiffness(math.nan, "target at the wheels (sized from the geometry)", target_at_wheels_Nm_per_deg=K)


def _num(v: Any, name: str) -> float:
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise ARBError(f"ARB {name} must be a number, got {v!r}") from exc
    if not math.isfinite(x):
        raise ARBError(f"ARB {name} must be finite")
    return x


def _pt(v: Any, name: str) -> Arr:
    try:
        a = np.asarray(v, float)
    except (TypeError, ValueError) as exc:
        raise ARBError(f"ARB point {name} must be [x, y, z] in mm") from exc
    if a.shape != (3,) or not np.all(np.isfinite(a)):
        raise ARBError(f"ARB point {name} must be [x, y, z] in mm (finite)")
    return a


def arb_from_dict(doc: Mapping[str, Any], source: str = "<dict>") -> ARBSpec:
    """Build an ``ARBSpec`` from a ``suspkin.arb/1`` mapping (see ``docs/arb_compliance_format.md``)."""
    if not isinstance(doc, Mapping):
        raise ARBError(f"{source}: an ARB description must be a mapping")
    if doc.get("schema", SCHEMA) != SCHEMA:
        raise ARBError(f"{source}: schema must be {SCHEMA!r}")
    kind = str(doc.get("type", "u_bar"))
    pts = doc.get("points")
    if not isinstance(pts, Mapping) or set(POINT_KEYS) - set(pts):
        raise ARBError(f"{source}: points must give {list(POINT_KEYS)} (mm, the axle file's reference frame, left side)")
    P = {k: _pt(pts[k], k) for k in POINT_KEYS}
    blade = None
    if doc.get("blade") is not None:
        b = doc["blade"]
        if not isinstance(b, Mapping):
            raise ARBError(f"{source}: blade must be a mapping")
        try:
            blade = Blade(**{k: (str(v) if k == "tip" else float(v)) for k, v in b.items()})
        except (TypeError, ValueError) as exc:
            raise ARBError(f"{source}: blade keys are width_mm, thickness_mm, length_mm, angle_deg, youngs_MPa (numbers) "
                           f"and tip ({' | '.join(BLADE_TIPS)}); {exc}") from exc
    if kind == "blade" and blade is None:
        raise ARBError(f"{source}: a blade ARB needs a blade block")
    k = stiffness_from_dict(doc.get("stiffness", {}), kind, P["junction"], P["bearing"], blade)
    return ARBSpec(kind, P["rocker_end"], P["lever_end"], P["junction"], P["bearing"], k,
                   str(doc.get("attach", "rocker")), blade, str(doc.get("name", "")),
                   tuple(str(a) for a in doc.get("assumptions", []) or []))


def load_arb(path: str | Path) -> ARBSpec:
    """Load a ``suspkin.arb/1`` YAML file. Raises ARBError."""
    p = Path(path)
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ARBError(f"{p}: {exc}") from exc
    return arb_from_dict(doc, str(p))


def arb_from_file(hf: Any) -> ARBSpec | None:
    """The ARB of a hardpoint file: the four ``extra_points`` written by the xlsx importer (``EXTRA_POINT_NAMES``)
    on the left corner plus the vehicle-block items ``arb_type`` and either ``arb_stiffness_at_bar_Nm_per_deg`` or
    ``arb_bar_od_mm`` / ``arb_bar_id_mm`` / ``arb_bar_active_length_mm`` / ``arb_shear_modulus_MPa``. None when the
    points are absent (blank ARB rows = no ARB)."""
    left = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    ex = left[0].extra_points
    if not all(n in ex for n in EXTRA_POINT_NAMES.values()):
        return None
    v = hf.vehicle.get("arb_type", "u_bar")
    kind = str((v.get("value") if isinstance(v, Mapping) else v) or "u_bar")
    kind = {"u-bar": "u_bar", "t-bar": "t_bar", "none": "u_bar"}.get(kind.lower(), kind.lower())
    P = {k: np.asarray(ex[n], float) for k, n in EXTRA_POINT_NAMES.items()}
    kbar = hf.vehicle_value("arb_stiffness_at_bar_Nm_per_deg")
    if kbar:
        st: dict[str, Any] = {"at_bar_Nm_per_deg": kbar}
    elif hf.vehicle_value("arb_bar_od_mm"):
        st = {"bar": {"od_mm": hf.vehicle_value("arb_bar_od_mm"), "id_mm": hf.vehicle_value("arb_bar_id_mm", 0.0),
                      "active_length_mm": hf.vehicle_value("arb_bar_active_length_mm"),
                      "shear_modulus_MPa": hf.vehicle_value("arb_shear_modulus_MPa", STEEL_G_MPA)}}
        if st["bar"]["active_length_mm"] is None:
            del st["bar"]["active_length_mm"]
    else:
        st = {"at_bar_Nm_per_deg": 0.0}
    return ARBSpec(kind if kind in BAR_TYPES else "u_bar", P["rocker_end"], P["lever_end"], P["junction"],
                   P["bearing"], stiffness_from_dict(st, kind, P["junction"], P["bearing"]),
                   name=f"{hf.name} ARB", assumptions=("from the hardpoint file's ARB rows",))


__all__ = ["ARBError", "ARBSpec", "BAR_TYPES", "BLADE_TIPS", "BODIES", "BarStiffness", "Blade", "EXTRA_POINT_NAMES",
           "NMDEG_TO_NMMRAD", "POINT_KEYS", "SCHEMA", "STEEL_E_MPA", "STEEL_G_MPA", "arb_from_dict", "arb_from_file",
           "default_active_length", "load_arb", "series", "solid_diameter_for", "stiffness_from_dict",
           "torsion_rate"]
