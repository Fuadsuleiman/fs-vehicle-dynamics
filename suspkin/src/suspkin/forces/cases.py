"""Load cases for structural design: vehicle parameters, quasi-static weight transfer, standard cases, the load
envelope and the FEA export (s05 "Lateral load transfer split", "Roll stiffness"; s09; Blundell §4.8 Table 4.8).

File format ``suspkin.loadcases/1`` (YAML), documented in ``docs/loads_format.md``::

    schema: suspkin.loadcases/1
    axles: {front: ../data/ulm019_front.yaml, rear: ../data/ulm019_rear.yaml}   # optional (weight transfer)
    vehicle: {mass_kg: 380, cg_height_mm: 250, front_weight_fraction: 0.453, mu: 1.7, ...}
    defaults: {pose: ride, pneumatic_trail_mm: 0}
    cases:
      - {name: bump_3g, vertical_g: 3}
      - {name: cornering, ay_g: 1.5}
      - {name: pothole, corners: [FL], factors: {fx: -4.27, fz: 3.32}, fx_source: brake}
    envelope: {bump_mm: [-20, 0, 30], rack_mm: [-20, 0, 20]}

Every vehicle value not given in the file comes from the hardpoint files' ``vehicle`` block (the team's Setup sheet)
and is labelled with its source; the Setup values are team **estimates**. Missing values that cannot be derived are
input errors (``LoadCaseError``), never silent defaults, except the stated tool defaults in ``TOOL_DEFAULTS``.

Quasi-static weight transfer (rigid-body statics of the whole car, then s05 for the lateral split):

* static: W_f = m g · f_front (minus aero), per wheel half; longitudinal ΔF_z,f = −m g a_x h/L per axle;
* lateral, per s05 (moment balance, gravity term split by roll stiffness):
  ΔF_zf/A_y = (W_s/T_f)[h₂ K_φf/(K_φf + K_φr − W_s h₂) + (b/L) z_RCf] + z_uf W_uf/T_f, likewise rear, with the
  kinematic roll-centre heights and K_φ = ½ k MR² T² per axle (springs only; no ARB on ULM019);
* tyre forces: lateral m g a_y split between the axles by the static weight split and between the wheels in
  proportion to vertical load (default) or equally; longitudinal forces likewise between the wheels of an axle;
  braking by ``brake_front_fraction`` (default: in proportion to
  the dynamic axle loads, "ideal" braking); drive by ``drive_front_fraction`` (ULM019: rear hub motors, 0);
* aligning torque Mz = −t_p F_y (pneumatic trail t_p, a stated assumption); unsprung gravity and inertia act on the
  upright at the wheel centre.
"""
from __future__ import annotations

import csv
import io
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml

from suspkin.forces.structure import (CadFrame, CornerLoads, PatchLoad, TorqueReaction, _jsonable, corner_loads,
                                      design_condition)
from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import HardpointFile, load_hardpoints
from suspkin.outputs.axle import heave_roll_centre
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import Pose, solve_pose
from suspkin.outputs.transmission import TransmissionConfig, transmission_config
from suspkin.status import Status

from suspkin.library import default as _library_default

SCHEMA = "suspkin.loadcases/1"
G = 9.81

#: Tool defaults used when neither the cases file nor the Setup sheet gives a value (all stated in outputs).
#: Read from the options library (suspkin/library/defaults.yaml ``load_cases``): nothing car-specific in the code.
TOOL_DEFAULTS: dict[str, Any] = dict(_library_default("load_cases"))


class LoadCaseError(ValueError):
    """Raised at the user-facing boundary for a bad load-case file or missing vehicle data."""


# ----------------------------------------------------------------------------------------------------- vehicle

@dataclass
class Axle:
    """One axle: its left-template model, CAD frame, corner ids by side, and derived suspension data."""

    name: str
    model: CornerModel
    cad: CadFrame
    corners: dict[str, str]                 # corner id -> 'left' | 'right'
    track_mm: float
    krc_height_mm: float
    motion_ratio: float
    spring_rate: float
    wheel_rate: float
    roll_stiffness_Nmm_per_rad: float
    wheel_centre_height_mm: float
    kappa_design: float
    hardpoint_file: HardpointFile | None = None
    arb: Any = None                         # suspkin.arb.ARBSpec (axle file frame) or None
    arb_roll_stiffness_Nmm_per_rad: float = 0.0


_FROM_FILE = object()


def axle_from_file(hf: HardpointFile, spring_rate: float | None = None, arb: Any = _FROM_FILE) -> Axle:
    """Axle data from a hardpoint file (both corners of a symmetric axle, or a single left corner). ``arb``: an
    ``suspkin.arb.ARBSpec`` in the file's frame, None for no bar, default the file's own ARB rows; its roll
    stiffness K_bar R_A² T² (s05) is added to ``roll_stiffness_Nmm_per_rad`` (springs + ARB)."""
    left = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    model = build_corner(left[0])
    k = spring_rate if spring_rate is not None else hf.vehicle_value("spring_rate_N_per_mm")
    pose = solve_pose(model)
    if not pose.ok:
        raise LoadCaseError(f"{hf.name}: design pose does not solve ({pose.status.value})")
    mo = motion_outputs(model, pose.q, pose.bump())
    hr = heave_roll_centre(model, pose=pose)
    T = float(hr.track_contact_mm)
    kw = (k or math.nan) * mo.motion_ratio ** 2
    if arb is _FROM_FILE:
        from suspkin.arb.model import arb_from_file
        arb = arb_from_file(hf)
    k_arb = 0.0
    if arb is not None:
        from suspkin.arb.kinematics import corner_arb_outputs
        ra = corner_arb_outputs(arb, model, pose)["arb_rate_deg_per_mm"] * math.pi / 180.0
        k_arb = arb.stiffness.k_Nmm_per_rad * ra * ra * T * T
    return Axle(hf.axle or "front", model, CadFrame.from_file(hf), {cid: c.side for cid, c in hf.corners.items()},
                T, float(hr.krc.z) if hr.krc is not None else math.nan, mo.motion_ratio, float(k or math.nan), kw,
                0.5 * kw * T * T + k_arb, float(model.system.state(pose.q).pt("WC")[2]),
                design_condition(model), hf, arb, k_arb)


@dataclass
class Vehicle:
    """Vehicle parameters for weight transfer (N, mm, kg, g units). ``sources`` names where each value came from
    ('cases file', 'Setup sheet (team estimate)', 'derived', 'tool default'); every value is an assumption to state."""

    mass_kg: float
    cg_height_mm: float
    front_weight_fraction: float
    wheelbase_mm: float
    track_front_mm: float
    track_rear_mm: float
    unsprung_mass_front_kg: float
    unsprung_mass_rear_kg: float
    unsprung_cg_front_mm: float
    unsprung_cg_rear_mm: float
    roll_stiffness_front: float             # N·mm/rad, springs (+ ARB)
    roll_stiffness_rear: float
    rc_height_front_mm: float
    rc_height_rear_mm: float
    mu: float
    cla_m2: float
    aero_balance_front: float
    air_density_kg_m3: float
    lateral_split: str
    longitudinal_split: str
    brake_front_fraction: float | str
    drive_front_fraction: float
    pneumatic_trail_mm: float
    brake_reaction: dict[str, str]
    drive_reaction: dict[str, str]
    sources: dict[str, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary."""
        return _jsonable(asdict(self))

    # derived
    @property
    def sprung_mass_kg(self) -> float:
        """m − 2(m_u,f + m_u,r)."""
        return self.mass_kg - 2 * (self.unsprung_mass_front_kg + self.unsprung_mass_rear_kg)

    @property
    def sprung_cg_height_mm(self) -> float:
        """Height of the sprung-mass centre: (m h − Σ m_u z_u)/m_s."""
        mu = 2 * (self.unsprung_mass_front_kg * self.unsprung_cg_front_mm +
                  self.unsprung_mass_rear_kg * self.unsprung_cg_rear_mm)
        return (self.mass_kg * self.cg_height_mm - mu) / self.sprung_mass_kg

    @property
    def sprung_front_fraction(self) -> float:
        """Sprung weight share on the front axle = b_s/L."""
        mf = self.mass_kg * self.front_weight_fraction - 2 * self.unsprung_mass_front_kg
        return mf / self.sprung_mass_kg


def _vehicle_value(hfs: Sequence[HardpointFile], key: str) -> tuple[Any, str] | None:
    for hf in hfs:
        v = hf.vehicle.get(key)
        if v is None:
            continue
        val = v.get("value") if isinstance(v, Mapping) else v
        src = v.get("source", "") if isinstance(v, Mapping) else ""
        if val is not None:
            return val, f"Setup sheet ({src or 'unknown'}; team estimate)" if src != "derived" else "derived"
    return None


def _mu_from(given: Mapping[str, Any], hfs: Sequence[HardpointFile], src: dict[str, str],
             required: bool = True) -> float:
    """Tyre–road friction μ when the cases file gives none (review general #13: no tool-wide value): the tyre spec
    (``vehicle.tyre.mu`` or ``vehicle.tyre_mu`` of the cases file or a hardpoint file), else the category preset
    (``vehicle.category`` of the cases file or a hardpoint file: fs, club_race, road; library load_cases.yaml)."""
    from suspkin.library import preset as _preset
    blocks = [("cases file", given)] + [(f"hardpoint file {hf.name}", hf.vehicle) for hf in hfs]
    for where, b in blocks:
        t = b.get("tyre")
        mu = t.get("mu") if isinstance(t, Mapping) else b.get("tyre_mu")
        if isinstance(mu, Mapping):
            mu = mu.get("value")
        if mu is not None:
            src["mu"] = f"tyre spec ({where})"
            return float(mu)
    for where, b in blocks:
        cat = b.get("category")
        if isinstance(cat, Mapping):
            cat = cat.get("value")
        if cat is not None:
            try:
                mu = float(_preset("load_cases", str(cat))["mu"])
            except Exception as exc:  # noqa: BLE001 - an unknown category in a user file
                raise LoadCaseError(f"vehicle category {cat!r} ({where}) has no load-case preset: {exc}") from None
            src["mu"] = f"category preset {cat} (load_cases.yaml, {where})"
            return mu
    if not required:
        src["mu"] = "not given (no friction check)"
        return float("inf")                          # pick() treats NaN as missing; inf: no friction limit checked
    raise LoadCaseError("no tyre friction mu: give vehicle.mu, a tyre spec (vehicle.tyre.mu) or a vehicle category "
                        "(fs, club_race, road) whose preset sets it (review general #13: there is no tool-wide mu)")


def vehicle_from(doc: Mapping[str, Any], axles: Mapping[str, Axle], require_mu: bool = True) -> Vehicle:
    """Vehicle parameters: the cases file's ``vehicle`` block over the Setup sheet over derived values over
    ``TOOL_DEFAULTS``. Raises LoadCaseError when a value has no source. μ comes from the file, the tyre spec or the
    category preset (``_mu_from``); ``require_mu=False`` (a roll-stiffness run, no friction check) sets it to +inf
    (no friction limit is checked) with the source 'not given (no friction check)' instead of raising (review parity
    F13: the docstring said NaN)."""
    given = dict(doc or {})
    hfs = [a.hardpoint_file for a in axles.values() if a.hardpoint_file is not None]
    src: dict[str, str] = {}

    def pick(key: str, setup_key: str | None = None, derive: Callable[[], Any] | None = None) -> Any:
        if key in given:
            src[key] = "cases file"
            return given[key]
        if setup_key:
            r = _vehicle_value(hfs, setup_key)
            if r is not None:
                src[key] = r[1]
                return r[0]
        if derive is not None:
            try:
                v = derive()
            except (KeyError, ZeroDivisionError, TypeError):
                v = None
            if v is not None and not (isinstance(v, float) and math.isnan(v)):
                src.setdefault(key, "derived")
                return v
        if key in TOOL_DEFAULTS:
            src[key] = "tool default"
            return TOOL_DEFAULTS[key]
        raise LoadCaseError(f"vehicle value '{key}' is not in the cases file, the Setup sheet or derivable")

    def corner_w() -> float:
        r = _vehicle_value(hfs, "corner_weights_kg")
        cw = [float(x) for x in r[0]]  # type: ignore[index]
        return (cw[0] + cw[1]) / sum(cw)

    def ax(name: str, attr: str) -> float:
        return float(getattr(axles[name], attr))

    def layout(key: str) -> dict[str, str] | None:
        """brake_reaction / drive_reaction of a hardpoint file's vehicle block (the anti outputs read the same key)."""
        for hf in hfs:
            v = hf.vehicle.get(key)
            if isinstance(v, Mapping) and "value" in v:
                v = v["value"]
            if v is not None:
                src[key] = "hardpoint file vehicle block"
                return {"front": v, "rear": v} if isinstance(v, str) else {**TOOL_DEFAULTS[key], **dict(v)}
        return None

    def unsprung(i: int) -> float:
        r = _vehicle_value(hfs, "unsprung_mass_kg")
        v = r[0] if r else None  # type: ignore[index]
        if r is not None:
            src[f"unsprung_mass_{'front' if i == 0 else 'rear'}_kg"] = r[1]
        if isinstance(v, (list, tuple)):
            return float(v[i])
        return float(v)  # type: ignore[arg-type]

    v = Vehicle(
        mass_kg=float(pick("mass_kg", "total_mass_kg")),
        cg_height_mm=float(pick("cg_height_mm", "cg_height_mm")),
        front_weight_fraction=float(pick("front_weight_fraction", "front_weight_fraction", corner_w)),  # audit #2
        wheelbase_mm=float(pick("wheelbase_mm", "wheelbase_mm")),
        track_front_mm=float(pick("track_front_mm", None, lambda: ax("front", "track_mm"))),
        track_rear_mm=float(pick("track_rear_mm", None, lambda: ax("rear", "track_mm"))),
        unsprung_mass_front_kg=float(pick("unsprung_mass_front_kg", None, lambda: unsprung(0))),
        unsprung_mass_rear_kg=float(pick("unsprung_mass_rear_kg", None, lambda: unsprung(1))),
        unsprung_cg_front_mm=float(pick("unsprung_cg_front_mm", None, lambda: ax("front", "wheel_centre_height_mm"))),
        unsprung_cg_rear_mm=float(pick("unsprung_cg_rear_mm", None, lambda: ax("rear", "wheel_centre_height_mm"))),
        roll_stiffness_front=float(pick("roll_stiffness_front", None,
                                        lambda: ax("front", "roll_stiffness_Nmm_per_rad"))),
        roll_stiffness_rear=float(pick("roll_stiffness_rear", None, lambda: ax("rear", "roll_stiffness_Nmm_per_rad"))),
        rc_height_front_mm=float(pick("rc_height_front_mm", None, lambda: ax("front", "krc_height_mm"))),
        rc_height_rear_mm=float(pick("rc_height_rear_mm", None, lambda: ax("rear", "krc_height_mm"))),
        mu=float(pick("mu", None, lambda: _mu_from(given, hfs, src, require_mu))),
        cla_m2=float(pick("cla_m2", "cla_m2")),
        aero_balance_front=float(pick("aero_balance_front")),
        air_density_kg_m3=float(pick("air_density_kg_m3")),
        lateral_split=str(pick("lateral_split")),
        longitudinal_split=str(pick("longitudinal_split")),
        brake_front_fraction=pick("brake_front_fraction"),
        drive_front_fraction=float(pick("drive_front_fraction")),
        pneumatic_trail_mm=float(pick("pneumatic_trail_mm")),
        brake_reaction=dict(pick("brake_reaction", None, lambda: layout("brake_reaction"))),
        drive_reaction=dict(pick("drive_reaction", None, lambda: layout("drive_reaction"))),
        sources=src)
    _check_vehicle(v)
    return v


def _check_vehicle(v: Vehicle) -> None:
    nums = {k: x for k, x in asdict(v).items() if isinstance(x, (int, float)) and not isinstance(x, bool)}
    for k, x in nums.items():
        if not math.isfinite(float(x)) and not (k == "mu" and v.sources.get("mu", "").startswith("not given")):
            raise LoadCaseError(f"vehicle value '{k}' is not a finite number ({x})")
    if v.mass_kg <= 0 or v.wheelbase_mm <= 0 or v.track_front_mm <= 0 or v.track_rear_mm <= 0:
        raise LoadCaseError("mass, wheelbase and tracks must be positive")
    if not 0.0 < v.front_weight_fraction < 1.0:
        raise LoadCaseError("front_weight_fraction must be between 0 and 1")
    if v.sprung_mass_kg <= 0:
        raise LoadCaseError("unsprung masses exceed the total mass")
    for k in ("lateral_split", "longitudinal_split"):
        if getattr(v, k) not in ("proportional", "equal"):
            raise LoadCaseError(f"{k} must be 'proportional' or 'equal'")
    for d in (v.brake_reaction, v.drive_reaction):
        for k, x in d.items():
            if x not in ("outboard", "inboard"):
                raise LoadCaseError(f"torque reaction {k}: '{x}' must be 'outboard' or 'inboard'")


# ----------------------------------------------------------------------------------------------------- cases

@dataclass(frozen=True)
class LoadCase:
    """One load case. Accelerations in g (ISO: a_x + forward, a_y + left turn); ``vertical_g`` the vertical load
    factor (1 = static); ``speed_kph`` for aero. ``factors`` makes a single-wheel case: Fx, Fy, Fz as multiples of
    the corner's static load (Blundell Table 4.8 style; Fy sign: + = outboard), applied to each corner in turn, or
    only to ``corners``. ``fx_source`` tags single-wheel Fx as 'brake', 'drive' or 'free'. ``pose`` is
    'ride' (design, default) or 'deflected' (spring deflection under the load, iterated); ``bump_mm``/``rack_mm`` set
    an explicit pose."""

    name: str
    description: str = ""
    ax_g: float = 0.0
    ay_g: float = 0.0
    vertical_g: float = 1.0
    speed_kph: float = 0.0
    corners: tuple[str, ...] = ()
    factors: dict[str, float] = field(default_factory=dict)
    fx_source: str = "brake"
    pose: str = "ride"
    bump_mm: float | None = None
    rack_mm: float = 0.0
    pneumatic_trail_mm: float | None = None


def _finite(name: str, key: str, v: Any) -> float:
    """float(v), or LoadCaseError naming the case and key when v is not a finite number."""
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise LoadCaseError(f"case {name}: {key} must be a number") from exc
    if not math.isfinite(x):
        raise LoadCaseError(f"case {name}: {key} must be finite")
    return x


def _case(d: Mapping[str, Any], defaults: Mapping[str, Any]) -> LoadCase:
    if not isinstance(d, Mapping):
        raise LoadCaseError(f"every case must be a mapping of keys, not {type(d).__name__}")
    known = set(LoadCase.__dataclass_fields__)
    dd = {**{k: v for k, v in defaults.items() if k in known}, **dict(d)}
    bad = set(dd) - known
    if bad:
        raise LoadCaseError(f"case {d.get('name', '?')}: unknown keys {sorted(bad)}")
    if "name" not in dd:
        raise LoadCaseError("every case needs a name")
    corners = dd.get("corners") or ()
    if isinstance(corners, (str, bytes)) or not isinstance(corners, (list, tuple)):
        raise LoadCaseError(f"case {dd['name']}: corners must be a list of corner ids, e.g. [FL]")
    dd["corners"] = tuple(str(c) for c in corners)
    factors = dd.get("factors") or {}
    if not isinstance(factors, Mapping):
        raise LoadCaseError(f"case {dd['name']}: factors must be a mapping {{fx, fy, fz}}")
    dd["factors"] = {str(k): _finite(dd["name"], f"factors.{k}", v) for k, v in factors.items()}
    for k in ("bump_mm", "pneumatic_trail_mm"):
        if dd.get(k) is not None:
            dd[k] = _finite(dd["name"], k, dd[k])
    for k in ("ax_g", "ay_g", "vertical_g", "speed_kph", "rack_mm"):
        if k in dd:
            try:
                dd[k] = float(dd[k])
            except (TypeError, ValueError) as exc:
                raise LoadCaseError(f"case {dd['name']}: {k} must be a number") from exc
            if not math.isfinite(dd[k]):
                raise LoadCaseError(f"case {dd['name']}: {k} must be finite")
    if dd.get("pose", "ride") not in ("ride", "deflected"):
        raise LoadCaseError(f"case {dd['name']}: pose must be 'ride' or 'deflected'")
    if dd.get("fx_source", "brake") not in ("brake", "drive", "free"):
        raise LoadCaseError(f"case {dd['name']}: fx_source must be brake, drive or free")
    if set(dd["factors"]) - {"fx", "fy", "fz"}:
        raise LoadCaseError(f"case {dd['name']}: factors may only be fx, fy, fz")
    return LoadCase(**dd)


#: Standard cases (editable magnitudes; every value is an assumption stated in the report).
STANDARD_CASES: tuple[LoadCase, ...] = (
    LoadCase("static_1g", "static, 1 g vertical"),
    LoadCase("bump_3g", "3 g vertical bump, all wheels (the Setup sheet's Abaqus 3g case)", vertical_g=3.0),
    LoadCase("cornering", "steady cornering, 1.5 g lateral (left turn; the right wheels are outer)", ay_g=1.5),
    LoadCase("braking", "straight-line braking, 1.5 g", ax_g=-1.5),
    LoadCase("acceleration", "straight-line acceleration, 1.0 g (rear hub motors)", ax_g=1.0),
    LoadCase("brake_corner", "combined braking 1.0 g + cornering 1.2 g (left turn)", ax_g=-1.0, ay_g=1.2),
    LoadCase("pothole", "pothole strike while braking, one wheel: Fx = -4.27, Fz = 3.32 x static (Blundell Table 4.8 "
             "ratios)", factors={"fx": -4.27, "fz": 3.32}, fx_source="brake"),
    LoadCase("kerb_strike", "kerb strike, one wheel: Fy = 2.49 x static inboard, Fz = 1.11 x static (Blundell "
             "Table 4.8 ratios)", factors={"fy": -2.49, "fz": 1.11}, fx_source="free"),
)


@dataclass
class CaseFile:
    """A parsed cases file: vehicle overrides, cases, envelope grid, axle files."""

    vehicle: dict[str, Any]
    cases: list[LoadCase]
    envelope: dict[str, list[float]]
    axles: dict[str, str]
    source: str = ""
    placards: dict[str, Any] = field(default_factory=dict)   # placard thresholds (transmission angle)


def load_cases(path: str | Path) -> CaseFile:
    """Read a ``suspkin.loadcases/1`` file. Raises LoadCaseError for a bad file."""
    p = Path(path)
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise LoadCaseError(f"{path}: cannot read ({exc})") from exc
    return cases_from_dict(doc, p.parent, str(path))


def cases_from_dict(doc: Any, base_dir: Path | None = None, source: str = "<dict>") -> CaseFile:
    """Parse a cases document (see the module docstring)."""
    if not isinstance(doc, Mapping) or doc.get("schema") != SCHEMA:
        raise LoadCaseError(f"{source}: schema must be '{SCHEMA}'")
    for key in ("vehicle", "defaults", "envelope", "axles", "placards"):
        if doc.get(key) is not None and not isinstance(doc[key], Mapping):
            raise LoadCaseError(f"{source}: '{key}' must be a mapping")
    defaults = dict(doc.get("defaults") or {})
    raw = doc.get("cases")
    if raw == "standard" or raw is None:
        cases = [LoadCase(**{**asdict(c), **{k: v for k, v in defaults.items() if k in LoadCase.__dataclass_fields__},
                             "corners": c.corners, "factors": c.factors}) for c in STANDARD_CASES]
    elif isinstance(raw, list) and raw:
        cases = [_case(c, defaults) for c in raw]
    else:
        raise LoadCaseError(f"{source}: cases must be a non-empty list or 'standard'")
    names = [c.name for c in cases]
    if len(set(names)) != len(names):
        raise LoadCaseError(f"{source}: duplicate case names")
    env = dict(doc.get("envelope") or {})
    grid: dict[str, list[float]] = {}
    for k in ("bump_mm", "rack_mm"):
        vals = env.get(k, [0.0])
        if not isinstance(vals, (list, tuple)) or not vals:
            raise LoadCaseError(f"{source}: envelope.{k} must be a non-empty list of numbers (mm)")
        grid[k] = [_finite("envelope", k, x) for x in vals]
    base = base_dir or Path(".")
    axles = {str(k): str((base / v).resolve()) for k, v in (doc.get("axles") or {}).items()}
    plac = dict(doc.get("placards") or {})
    try:
        transmission_config(plac)
    except ValueError as exc:
        raise LoadCaseError(f"{source}: placards: {exc}") from exc
    return CaseFile(dict(doc.get("vehicle") or {}), cases, grid, axles, source, plac)


# ----------------------------------------------------------------------------------------------------- weight transfer

@dataclass
class CornerTyreLoad:
    """Tyre forces of one corner for one case (vehicle frame of the corner's side) and how they were found."""

    corner: str
    axle: str
    side: str
    load: PatchLoad
    static_fz_N: float
    placards: list[str] = field(default_factory=list)
    static_load: PatchLoad | None = None      # the static 1 g load of this corner (for the deflected pose)


def tyre_loads(v: Vehicle, case: LoadCase, corners: Mapping[str, tuple[str, str]]) -> dict[str, CornerTyreLoad]:
    """Contact-patch loads of every corner for one case. ``corners``: id -> (axle, side).

    Quasi-static weight transfer per the module docstring (s05). Single-wheel cases (``case.corners``) apply
    ``factors`` × the static corner load to the named corners only."""
    g = G
    m, h, L = v.mass_kg, v.cg_height_mm, v.wheelbase_mm
    Wf, Wr = m * g * v.front_weight_fraction, m * g * (1 - v.front_weight_fraction)
    q = 0.5 * v.air_density_kg_m3 * (case.speed_kph / 3.6) ** 2 * v.cla_m2
    stat = {"front": 0.5 * Wf, "rear": 0.5 * Wr}
    nz = case.vertical_g
    axle_fz = {"front": nz * Wf + q * v.aero_balance_front, "rear": nz * Wr + q * (1 - v.aero_balance_front)}
    dlong = m * g * case.ax_g * h / L                # load moved to the rear axle (a_x > 0)
    axle_fz["front"] -= dlong
    axle_fz["rear"] += dlong
    # lateral (s05): load gained by the outer (right, for a_y > 0) wheel
    Ws = v.sprung_mass_kg * g
    hs = v.sprung_cg_height_mm
    bL = v.sprung_front_fraction                     # b/L (front share of sprung weight)
    zf, zr = v.rc_height_front_mm, v.rc_height_rear_mm
    h2 = hs - zf - (1 - bL) * (zr - zf)              # a/L = 1 − b/L
    Kf, Kr = v.roll_stiffness_front, v.roll_stiffness_rear
    den = Kf + Kr - Ws * h2
    if den <= 0:
        raise LoadCaseError("roll stiffness is below the pendulum stiffness W_s h2: no roll equilibrium (s05)")
    Wuf, Wur = 2 * v.unsprung_mass_front_kg * g, 2 * v.unsprung_mass_rear_kg * g
    dF = {"front": case.ay_g * ((Ws / v.track_front_mm) * (h2 * Kf / den + bL * zf) +
                                v.unsprung_cg_front_mm * Wuf / v.track_front_mm),
          "rear": case.ay_g * ((Ws / v.track_rear_mm) * (h2 * Kr / den + (1 - bL) * zr) +
                               v.unsprung_cg_rear_mm * Wur / v.track_rear_mm)}
    out: dict[str, CornerTyreLoad] = {}
    # axle lateral and longitudinal totals
    Fy_axle = {"front": m * g * case.ay_g * v.front_weight_fraction,
               "rear": m * g * case.ay_g * (1 - v.front_weight_fraction)}
    Fx_tot = m * g * case.ax_g
    if case.ax_g < 0:
        bf = v.brake_front_fraction
        if bf == "ideal":
            bf = axle_fz["front"] / (axle_fz["front"] + axle_fz["rear"])
        Fx_axle = {"front": Fx_tot * float(bf), "rear": Fx_tot * (1 - float(bf))}
        src = "brake"
    else:
        Fx_axle = {"front": Fx_tot * v.drive_front_fraction, "rear": Fx_tot * (1 - v.drive_front_fraction)}
        src = "drive"
    trail = v.pneumatic_trail_mm if case.pneumatic_trail_mm is None else case.pneumatic_trail_mm
    for cid, (axle, side) in corners.items():
        mu_ = v.unsprung_mass_front_kg if axle == "front" else v.unsprung_mass_rear_kg
        body = (-mu_ * g * case.ax_g, -mu_ * g * case.ay_g, -mu_ * g * nz)   # unsprung gravity + inertia
        if case.factors:
            if case.corners and cid not in case.corners:
                continue
            fz0 = stat[axle]
            f = case.factors
            sgn = 1.0 if side == "left" else -1.0        # Fy factor + = outboard
            F = (f.get("fx", 0.0) * fz0, sgn * f.get("fy", 0.0) * fz0, f.get("fz", 1.0) * fz0)
            fxb = F[0] if case.fx_source == "brake" else 0.0
            fxd = F[0] if case.fx_source == "drive" else 0.0
            mz = -trail * F[1]
            body1 = (0.0, 0.0, -mu_ * g)                 # static unsprung weight (impact inertia not modelled)
            ld = PatchLoad(F, (0.0, 0.0, mz), fxb, fxd, body1)
            out[cid] = CornerTyreLoad(cid, axle, side, ld, fz0, [],     # an impact is not friction-limited
                                      PatchLoad((0.0, 0.0, fz0), body_force=(0.0, 0.0, -mu_ * g)))
            continue
        s = 1.0 if side == "right" else -1.0             # a_y > 0: the right wheel gains load
        fz = 0.5 * axle_fz[axle] + s * dF[axle]
        placards = [f"WHEEL_LIFT: {cid} vertical load {fz:.0f} N < 0 in {case.name}"] if fz < 0 else []
        fzl, fzr = (0.5 * axle_fz[axle] - dF[axle]), (0.5 * axle_fz[axle] + dF[axle])
        share = (fz / (fzl + fzr)) if v.lateral_split == "proportional" else 0.5
        fy = Fy_axle[axle] * share
        fx = Fx_axle[axle] * (share if v.longitudinal_split == "proportional" else 0.5)
        F = (fx, fy, fz)
        ld = PatchLoad(F, (0.0, 0.0, -trail * fy), fx if src == "brake" else 0.0, fx if src == "drive" else 0.0, body)
        out[cid] = CornerTyreLoad(cid, axle, side, ld, stat[axle], _friction(F, v.mu) + placards,
                                  PatchLoad((0.0, 0.0, stat[axle]), body_force=(0.0, 0.0, -mu_ * g)))
    return out


def _friction(F: Sequence[float], mu: float) -> list[str]:
    fh = math.hypot(F[0], F[1])
    if F[2] > 0 and fh > mu * F[2] * (1 + 1e-9):
        return [f"FRICTION_LIMIT: horizontal tyre force {fh:.0f} N > mu Fz = {mu * F[2]:.0f} N (mu = {mu:g})"]
    return []


# ----------------------------------------------------------------------------------------------------- running

@dataclass
class CaseResult:
    """Loads of one corner, one case, one pose."""

    case: str
    corner: str
    axle: str
    side: str
    bump_mm: float
    rack_mm: float
    pose_source: str                     # 'ride', 'deflected', 'explicit', 'envelope'
    tyre: CornerTyreLoad
    loads: CornerLoads
    deflection_iterations: int = 0

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary."""
        return _jsonable({"case": self.case, "corner": self.corner, "axle": self.axle, "side": self.side,
                          "bump_mm": self.bump_mm, "rack_mm": self.rack_mm, "pose_source": self.pose_source,
                          "tyre": {"force_N": list(self.tyre.load.force), "moment_Nmm": list(self.tyre.load.moment),
                                   "fx_brake_N": self.tyre.load.fx_brake, "fx_drive_N": self.tyre.load.fx_drive,
                                   "body_force_N": list(self.tyre.load.body_force), "placards": self.tyre.placards},
                          "loads": self.loads.to_dict(), "deflection_iterations": self.deflection_iterations})


@dataclass
class EnvelopeEntry:
    """Extreme value of one quantity over every case and pose, with the governing case and pose."""

    item: str
    kind: str
    axle: str
    value: float
    case: str
    corner: str
    bump_mm: float
    rack_mm: float
    near_toggle: bool = False            # the governing solve has a critical transmission angle
    transmission_min_deg: float = math.nan


@dataclass
class LoadsRun:
    """All results of a run, the envelope and the stated assumptions."""

    vehicle: Vehicle
    cases: list[LoadCase]
    results: list[CaseResult]
    envelope: dict[str, dict[str, EnvelopeEntry]]       # 'tension'|'compression'|'pickup' -> item -> entry
    failed: list[CaseResult]
    status: Status

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary (all results)."""
        return _jsonable({"vehicle": self.vehicle.to_dict(), "cases": [asdict(c) for c in self.cases],
                          "results": [r.to_dict() for r in self.results],
                          "envelope": {k: {i: asdict(e) for i, e in d.items()} for k, d in self.envelope.items()},
                          "failed": [r.to_dict() for r in self.failed], "status": self.status})


def _pose_at(model: CornerModel, bump: float, rack: float, start: Pose | None) -> Pose:
    trav = {"wheel_centre_z": bump}
    if "rack_travel" in model.drivers:
        trav["rack_travel"] = rack
    return solve_pose(model, start.q if start is not None else None, **trav)


def deflected_pose(axle: Axle, load: PatchLoad, side: str, static: PatchLoad, rack: float = 0.0,
                   tol: float = 1e-6, max_iter: int = 50, reaction: TorqueReaction | None = None
                   ) -> tuple[Pose | None, int, Status]:
    """Pose under ``load`` with the spring deflected (s09 route 2, one DOF per corner): the static spring force
    holds the corner's ``static`` load at design (the design pose is the static ride height, an assumption); find
    z_W where F_s0 + k(ℓ0 − ℓ) equals the locked-spring load. Fixed-point on z with the slope k·MR.
    Returns (pose, iterations, status)."""
    m, k = axle.model, axle.spring_rate
    if not math.isfinite(k) or k <= 0:
        return None, 0, Status.INPUT_OUT_OF_RANGE
    p0 = _pose_at(m, 0.0, 0.0, None)
    if not p0.ok:
        return None, 0, p0.status
    ell0 = m.system.state(p0.q).sc("s_d")
    stat = corner_loads(m, p0.q, static, kappa_design=math.inf)
    F0 = stat.spring_force_compression_N
    z, pose = 0.0, None
    for it in range(1, max_iter + 1):
        pose = _pose_at(m, z, rack, pose)
        if not pose.ok:
            return pose, it, pose.status
        r = corner_loads(m, pose.q, load, side=side, reaction=reaction, kappa_design=math.inf)
        if not r.ok:
            return pose, it, r.status
        mo = motion_outputs(m, pose.q, pose.bump())
        F_have = F0 + k * (ell0 - m.system.state(pose.q).sc("s_d"))
        dz = (r.spring_force_compression_N - F_have) / (k * mo.motion_ratio)
        z += dz
        if abs(dz) < tol * max(1.0, abs(z)):
            pose = _pose_at(m, z, rack, pose)
            return pose, it, pose.status
    return pose, max_iter, Status.NOT_CONVERGED


def run_cases(axles: Mapping[str, Axle], vehicle: Vehicle, cases: Sequence[LoadCase],
              envelope: Mapping[str, Sequence[float]] | None = None, only_axles: Sequence[str] | None = None,
              idealisation: str = "truss", progress: Callable[[int, int, str], None] | None = None,
              transmission: TransmissionConfig | Mapping[str, TransmissionConfig] | None = None) -> LoadsRun:
    """Run every case on every corner of ``axles`` (or ``only_axles``), at the case pose and at every pose of the
    ``envelope`` grid (bump × rack, mm; rack only on rack-steered axles). ``progress(i, n, label)`` is called
    before each solve when given. ``transmission`` sets the transmission-angle placard thresholds, one for all axles
    or {axle: config}; None takes each axle file's vehicle block, else the DEFAULT. A load at a pose with a critical
    transmission angle carries TRANSMISSION_CRITICAL and ``near_toggle``. Never raises on a solver failure: failed
    solves are collected in ``failed``.
    Raises LoadCaseError when a case names a corner that is on none of ``axles``."""
    env = {"bump_mm": list((envelope or {}).get("bump_mm", [0.0])),
           "rack_mm": list((envelope or {}).get("rack_mm", [0.0]))}
    use = [a for a in axles if only_axles is None or a in only_axles]
    corners = {cid: (an, sd) for an in use for cid, sd in axles[an].corners.items()}
    known = {cid for a in axles.values() for cid in a.corners}
    for case in cases:
        unknown = sorted(set(case.corners) - known)
        if unknown:
            raise LoadCaseError(f"case {case.name}: unknown corner(s) {unknown} (known: {sorted(known)})")
    results: list[CaseResult] = []
    failed: list[CaseResult] = []
    jobs: list[tuple[LoadCase, CornerTyreLoad, str, float, float]] = []
    from suspkin.forces.axle_loads import is_axle_level, run_axle_case
    level = {an for an in use if is_axle_level(axles[an])}   # solid axles, twist beams: both wheels together
    for case in cases:
        tl = tyre_loads(vehicle, case, corners)
        for an in sorted(level):
            ids = set(axles[an].corners)
            if case.corners and not ids & set(case.corners):
                continue
            for cr in run_axle_case(axles[an], case, {c: t for c, t in tl.items() if c in ids}, env):
                (results if cr.loads.ok else failed).append(cr)
        for cid, t in tl.items():
            if t.axle in level:
                continue
            a = axles[t.axle]
            racks = env["rack_mm"] if "rack_travel" in a.model.drivers else [0.0]
            jobs.append((case, t, "case", case.bump_mm if case.bump_mm is not None else 0.0, case.rack_mm))
            for b in env["bump_mm"]:
                for rk in racks:
                    if (b, rk) != (0.0, 0.0) or case.pose == "deflected" or case.bump_mm is not None:
                        jobs.append((case, t, "envelope", b, rk))
    poses: dict[tuple[str, float, float], Pose] = {}
    arb_case = _arb_case_poses(axles, tl_all := {case.name: tyre_loads(vehicle, case, corners) for case in cases},
                               cases, vehicle)

    def tcfg(axle: str) -> TransmissionConfig:
        if isinstance(transmission, TransmissionConfig):
            return transmission
        if isinstance(transmission, Mapping) and axle in transmission:
            return transmission[axle]
        hf = axles[axle].hardpoint_file
        return transmission_config(hf.vehicle if hf is not None else None, source="vehicle block")

    for n, (case, t, kind, b, rk) in enumerate(jobs):
        if progress is not None:
            progress(n, len(jobs), f"{case.name} {t.corner} {kind} bump {b:g} rack {rk:g}")
        a = axles[t.axle]
        rack = rk if "rack_travel" in a.model.drivers else 0.0
        reaction = TorqueReaction(vehicle.brake_reaction.get(t.axle, "outboard"),
                                  vehicle.drive_reaction.get(t.axle, "outboard"))
        it = 0
        src = "envelope" if kind == "envelope" else ("explicit" if case.bump_mm is not None else case.pose)
        ac = arb_case.get((case.name, t.axle))
        if kind == "case" and case.pose == "deflected" and case.bump_mm is None and ac is not None:
            pose, it, st = ac["poses"][t.side]
            b = (float(a.model.system.state(pose.q).pt("WC")[2]) - a.model.design_driver_values["wheel_centre_z"]
                 if pose is not None and pose.ok else math.nan)
        elif kind == "case" and case.pose == "deflected" and case.bump_mm is None:
            pose, it, st = deflected_pose(a, t.load, t.side, t.static_load or PatchLoad((0.0, 0.0, t.static_fz_N)),
                                          rack, reaction=reaction)
            b = (float(a.model.system.state(pose.q).pt("WC")[2]) - a.model.design_driver_values["wheel_centre_z"]
                 if pose is not None and pose.ok else math.nan)
        else:
            key = (t.axle, b, rack)
            pose = poses.get(key) or _pose_at(a.model, b, rack, None)
            poses[key] = pose
            st = pose.status
        if pose is None or not pose.ok:
            cl = corner_loads(a.model, np.full(a.model.system.n, np.nan), t.load, side=t.side)
            cl.status, cl.message = st, f"pose did not solve ({st.value})"
            if pose is None and case.pose == "deflected" and not (math.isfinite(a.spring_rate) and a.spring_rate > 0):
                cl.message = (f"deflected pose needs the spring rate: {a.name} axle has none (set "  # review parity F9
                              "vehicle.spring_rate_N_per_mm in the hardpoint file, or use pose: ride / bump_mm)")
            failed.append(CaseResult(case.name, t.corner, t.axle, t.side, b, rack, src, t, cl, it))
            continue
        pls = []
        if a.arb is not None:                            # drop-link force from the bar twist (suspkin.arb.loads)
            from suspkin.arb.loads import drop_link_point_load
            other = "right" if t.side == "left" else "left"
            th_o = ac["theta"][other] if ac is not None else 0.0
            pl, _ = drop_link_point_load(a.arb, a.model, pose.q, th_o, t.side)
            if pl is None:
                cl = corner_loads(a.model, np.full(a.model.system.n, np.nan), t.load, side=t.side)
                cl.status, cl.message = Status.TRAVEL_LIMIT, "the ARB drop link cannot assemble at this pose"
                failed.append(CaseResult(case.name, t.corner, t.axle, t.side, b, rack, src, t, cl, it))
                continue
            pls.append(pl)
        cl = corner_loads(a.model, pose.q, t.load, side=t.side, reaction=reaction, cad=a.cad,
                          travel={"bump_mm": b, "rack_mm": rack}, kappa_design=a.kappa_design,
                          idealisation=idealisation, transmission=tcfg(t.axle), point_loads=pls)
        cl.placards += [p.split(":")[0] for p in t.placards]
        cl.warnings += t.placards
        cr = CaseResult(case.name, t.corner, t.axle, t.side, b, rack, src, t, cl, it)
        (results if cl.ok else failed).append(cr)
    envd = load_envelope(results)
    st = Status.OK if not failed else Status.SUBROUTINE_FAILED
    return LoadsRun(vehicle, list(cases), results, envd, failed, st)


def _arb_case_poses(axles: Mapping[str, Axle], tl_all: Mapping[str, Mapping[str, CornerTyreLoad]],
                    cases: Sequence[LoadCase], vehicle: Vehicle) -> dict[tuple[str, str], dict[str, Any]]:
    """For every case and every axle with an anti-roll bar: both corners' case poses solved together
    (``arb.loads.deflected_axle_poses``) for a deflected case, else the ride/explicit pose, and each side's lever
    angle there (rad, template). A corner the case does not load keeps its static load."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.arb.loads import deflected_axle_poses
    out: dict[tuple[str, str], dict[str, Any]] = {}
    for case in cases:
        tl = tl_all[case.name]
        for an, a in axles.items():
            if a.arb is None or hasattr(a.model, "bodies"):
                continue
            by_side = {sd: cid for cid, sd in a.corners.items()}
            if set(by_side) != {"left", "right"}:
                continue
            loads: dict[str, tuple[PatchLoad, PatchLoad]] = {}
            for sd, cid in by_side.items():
                t = tl.get(cid)
                mu_ = vehicle.unsprung_mass_front_kg if an == "front" else vehicle.unsprung_mass_rear_kg
                stat_fz = 0.5 * vehicle.mass_kg * G * (vehicle.front_weight_fraction if an == "front"
                                                       else 1 - vehicle.front_weight_fraction)
                static = PatchLoad((0.0, 0.0, stat_fz), body_force=(0.0, 0.0, -mu_ * G))
                loads[sd] = (t.load, t.static_load or static) if t is not None else (static, static)
            rack = case.rack_mm if "rack_travel" in a.model.drivers else 0.0
            reaction = TorqueReaction(vehicle.brake_reaction.get(an, "outboard"),
                                      vehicle.drive_reaction.get(an, "outboard"))
            if case.pose == "deflected" and case.bump_mm is None:
                poses = deflected_axle_poses(a, loads, rack, reaction)
            else:
                b = case.bump_mm if case.bump_mm is not None else 0.0
                p = _pose_at(a.model, b, rack, None)
                poses = {"left": (p, 0, p.status), "right": (p, 0, p.status)}
            theta = {}
            for sd, (p, _, st) in poses.items():
                theta[sd] = lever_state(a.arb, a.model, p.q).theta if p is not None and p.ok else 0.0
            out[(case.name, an)] = {"poses": poses, "theta": theta}
    return out


def load_envelope(results: Sequence[CaseResult]) -> dict[str, dict[str, EnvelopeEntry]]:
    """Maximum tension and compression of every two-force member, and the largest pickup force magnitude (under
    each result's idealisation), with the governing case, corner and pose (per axle). An entry whose governing solve
    has a critical transmission angle carries ``near_toggle``."""
    out: dict[str, dict[str, EnvelopeEntry]] = {"tension": {}, "compression": {}, "pickup": {}, "joint": {}}
    for r in results:
        L = r.loads
        flag = (L.near_toggle, L.transmission_min_deg)
        for mf in L.members:
            if mf.kind not in ("two_force", "bracket"):
                continue
            key = f"{r.axle}:{mf.name}"
            for which, val in (("tension", mf.axial_N), ("compression", -mf.axial_N)):
                e = out[which].get(key)
                if e is None or val > e.value:
                    out[which][key] = EnvelopeEntry(mf.name, mf.kind, r.axle, val, r.case, r.corner, r.bump_mm,
                                                    r.rack_mm, *flag)
        for pk in L.pickups[L.idealisation]:
            key = f"{r.axle}:{pk.point}"
            val = float(np.linalg.norm(pk.force_N))
            e = out["pickup"].get(key)
            if e is None or val > e.value:
                out["pickup"][key] = EnvelopeEntry(pk.point, pk.idealisation, r.axle, val, r.case, r.corner,
                                                   r.bump_mm, r.rack_mm, *flag)
        for jf in L.joints:
            key = f"{r.axle}:{jf.name}"
            val = float(np.linalg.norm(jf.force_N))
            e = out["joint"].get(key)
            if e is None or val > e.value:
                out["joint"][key] = EnvelopeEntry(jf.name, "joint", r.axle, val, r.case, r.corner, r.bump_mm,
                                                  r.rack_mm, *flag)
    return out


# ----------------------------------------------------------------------------------------------------- export

CSV_COLUMNS = ["case", "corner", "axle", "side", "pose_source", "bump_mm", "rack_mm", "status", "placards",
               "record", "item", "point", "idealisation", "axial_N",
               "x_mm", "y_mm", "z_mm", "Fx_N", "Fy_N", "Fz_N",
               "X_cad", "Y_cad", "Z_cad", "FX_cad_N", "FY_cad_N", "FZ_cad_N", "on_body", "from_body",
               "transmission_min_deg", "near_toggle"]


def loads_csv(run: LoadsRun, envelope_rows: bool = False, meta: Mapping[str, Any] | None = None) -> str:
    """Tidy CSV for FEA load steps: one row per member (axial force), joint and chassis pickup (3-D vector in
    the vehicle frame and the CAD frame) per case, corner and pose. Header comment lines give units, frames, sign
    rules and the assumptions. Only the case poses are written unless ``envelope_rows``."""
    buf = io.StringIO()
    head = [
        "# suspkin loads export (s09 quasi-static link loads)",
        "# units: lengths mm; forces N; positions in the vehicle frame (ISO 8855: x forward, y left, z up, origin "
        "ground / centreline / front axle line) and in the CAD frame (columns *_cad, CAD axes and units of the "
        "hardpoint file)",
        "# signs: axial_N tension positive; pickup F = force ON THE CHASSIS at that point (apply as-is to a frame "
        "model; negate for the suspension-side bracket); joint F = force ON on_body FROM from_body (columns "
        "on_body, from_body; negate for the force on from_body)",
        "# record: member | joint | pickup; idealisation: mount split of the wishbone/rocker pair (s09)",
        "# transmission_min_deg: smallest transmission angle of the tie rod / toe link and pushrod at the pose (deg, "
        "90 ideal, 0 toggle); near_toggle = yes: the pose has a critical transmission angle (placard "
        "TRANSMISSION_CRITICAL), so every load of that solve is near a toggle and unreliable for sizing",
        "# loads are team-estimate based (Setup sheet) and quasi-static; see the run report for every assumption",
    ]
    if any(r.loads.extras for r in run.results + run.failed):
        head.append("# record quantity: a named topology value in axial_N, unit in the name (MacPherson: the strut side "
                    "load strut_side_load_N and the strut bending moment at the point SL "
                    "strut_bending_moment_SL_Nmm)")
    for k, v in (meta or {}).items():
        head.append(f"# {k}: {v}")
    buf.write("\n".join(head) + "\n")
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(CSV_COLUMNS)
    for r in run.results + run.failed:
        if r.pose_source == "envelope" and not envelope_rows:
            continue
        L = r.loads
        base = [r.case, r.corner, r.axle, r.side, r.pose_source, f"{r.bump_mm:.3f}", f"{r.rack_mm:.3f}",
                L.status.value, ";".join(L.placards)]
        mu = L.transmission_min_deg
        tail = ["" if not math.isfinite(mu) else f"{mu:.3f}", "yes" if L.near_toggle else "no"]
        if not L.ok:
            w.writerow(base + ["status", "", "", "", ""] + [""] * 14 + tail)
            continue
        for mf in L.members:
            if mf.kind == "body":
                continue
            w.writerow(base + ["member", mf.name, f"{mf.i}-{mf.j}", "", f"{mf.axial_N:.3f}"] + [""] * 12 +
                       [mf.body, ""] + tail)
        for jf in L.joints:
            w.writerow(base + ["joint", jf.name, jf.point, "", ""] + _vec(jf.position_mm) + _vec(jf.force_N) +
                       _vec(jf.position_cad) + _vec(jf.force_cad_N) + [jf.on_body, jf.from_body] + tail)
        for pk in L.pickups[L.idealisation]:
            w.writerow(base + ["pickup", pk.label, pk.point, pk.idealisation, ""] + _vec(pk.position_mm) +
                       _vec(pk.force_N) + _vec(pk.position_cad) + _vec(pk.force_cad_N) + ["chassis", "suspension"]
                       + tail)
        for name, val in L.extras.items():           # topology quantities (MacPherson strut side load, bending)
            w.writerow(base + ["quantity", name, "", "", f"{val:.3f}"] + [""] * 14 + tail)
    return buf.getvalue()


def _vec(v: Any) -> list[str]:
    return [f"{float(x):.3f}" for x in v]


def assumptions_table(run: LoadsRun) -> list[tuple[str, str, str]]:
    """(item, value, source) rows for every vehicle parameter and case magnitude used."""
    v = run.vehicle
    rows = []
    for k, val in asdict(v).items():
        if k == "sources":
            continue
        rows.append((k, str(val), v.sources.get(k, "")))
    for c in run.cases:
        mag = (f"ax {c.ax_g:g} g, ay {c.ay_g:g} g, vertical {c.vertical_g:g} g" if not c.corners else
               f"corners {','.join(c.corners)}, factors {c.factors}, Fx {c.fx_source}")
        rows.append((f"case {c.name}", f"{mag}; pose {c.pose}", c.description))
    return rows


def axles_from_files(paths: Mapping[str, str | Path]) -> dict[str, Axle]:
    """Load the axle files named in a cases file ({axle: path})."""
    out = {}
    for name, p in paths.items():
        out[name] = load_axle_any(p, name)
    return out


def load_axle_any(path: str | Path, name: str | None = None) -> Axle:
    """An ``Axle`` from a corner hardpoint file (``suspkin.hardpoints/1``) or an axle-level file (``suspkin.axle/1``:
    solid axle, twist beam), by its schema."""
    try:
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        doc = None
    if isinstance(doc, dict) and doc.get("schema") == "suspkin.axle/1":
        from suspkin.forces.axle_loads import axle_from_axle_file
        return axle_from_axle_file(path, name=name)
    return axle_from_file(load_hardpoints(path))


def run_loads_file(corner_file: str | Path, cases_file: str | Path, idealisation: str = "truss",
                   progress: Callable[[int, int, str], None] | None = None) -> tuple[LoadsRun, dict[str, Any]]:
    """CLI / GUI back end: run the cases of ``cases_file`` on the corners of ``corner_file``.

    The other axle (for the weight-transfer split) comes from the cases file's ``axles`` block, or its values
    (track, roll stiffness, RC height, unsprung CG) from the ``vehicle`` block; ``corner_file`` is added under its
    own ``axle`` name. Returns (run, meta) where meta holds the inputs' names for the CSV header.
    Raises LoadCaseError / HardpointError for bad input files (user-facing boundary)."""
    cf = load_cases(cases_file)
    own = load_axle_any(corner_file)
    paths = dict(cf.axles)
    name = own.name if own.hardpoint_file is None else (own.hardpoint_file.axle or "front")
    own.name = name
    paths[name] = str(Path(corner_file).resolve())
    axles: dict[str, Axle] = {}
    for an, p in paths.items():
        axles[an] = own if an == name else load_axle_any(p, an)
    v = vehicle_from(cf.vehicle, axles)
    tc = {an: transmission_config(cf.placards, a.hardpoint_file.vehicle if a.hardpoint_file else None,
                                  source="cases file placards" if cf.placards else "vehicle block")
          for an, a in axles.items()}
    run = run_cases(axles, v, cf.cases, cf.envelope, only_axles=[name], idealisation=idealisation,
                    progress=progress, transmission=tc)
    meta = {"corner file": str(corner_file), "cases file": str(cases_file), "axle": name,
            "pickup idealisation": idealisation, "transmission-angle placard": tc[name].label,
            "status": run.status.value}
    return run, meta
