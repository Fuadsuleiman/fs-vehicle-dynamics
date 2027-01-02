"""Vehicle setup for the full-vehicle simulator (``suspkin.dynsetup/1``): which car (hardpoint files), the tyre, mass
and CG, springs, dampers, ARBs, stops, aero, powertrain, brakes and steering.

Every value is resolved from, in order: the setup file, the car's hardpoint-file vehicle block ("car file"), and the
generic defaults of ``suspkin/library/dynamics_defaults.yaml`` ("assumed"). ``Setup.sources`` records where each
value came from, and ``Setup.assumed`` lists the dotted keys that were assumed, so the app can mark them.

```yaml
schema: suspkin.dynsetup/1
name: baseline
car: {project: ../project.yaml}          # or {front: front.yaml, rear: rear.yaml}
tyre: {file: ../../../tyres/synthetic_generic_fs.tir, LMUX: 1.0, LMUY: 1.0}
mass: {total_kg: 280, cg_height_mm: 280, front_weight_fraction: 0.47}
springs: {front: {rate_N_per_mm: 45}, rear: {rate_N_per_mm: 45}}
arb: {front: {at_bar_Nm_per_deg: 300, geometry: arb_front.yaml}}
```

Units in the file are the ones in the key names (mm, N/mm, N·m/deg, kg, kW); ``compile_params`` converts to SI.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml

SCHEMA = "suspkin.dynsetup/1"
DEFAULTS_PATH = Path(__file__).resolve().parents[1] / "library" / "dynamics_defaults.yaml"
SECTIONS = ("mass", "springs", "dampers", "arb", "stops", "aero", "powertrain", "brakes", "steering", "tyre")
#: sections added by the vehicle-model extensions (dynamics.ext: compliance)
SECTIONS = SECTIONS + ("compliance",)
AXLES = ("front", "rear")
LAYOUTS = ("hub4", "rear_diff", "front_diff", "rear_hub2")


#: keys whose empty value means "derive it" (not an assumption): the spring preload in ride-height mode, the tyre's
#: vertical stiffness and rolling resistance from the .tir
DERIVED_WHEN_EMPTY = ("springs.front.preload_N", "springs.rear.preload_N", "tyre.vertical_stiffness_N_per_mm",
                      "tyre.rolling_resistance", "tyre.pressure_kPa")


class SetupError(ValueError):
    """A setup that does not validate (user-facing)."""


def load_defaults() -> dict[str, Any]:
    doc = yaml.safe_load(DEFAULTS_PATH.read_text(encoding="utf-8"))
    doc.pop("schema", None)
    return doc


@dataclass
class Setup:
    """A resolved setup: ``values`` (the merged nested dict), ``sources`` (dotted key -> 'setup' | 'car file' |
    'assumed'), the hardpoint files and the base folder of relative paths."""

    name: str
    values: dict[str, Any]
    sources: dict[str, str]
    front_file: Path
    rear_file: Path
    base_dir: Path
    source: str = "<dict>"
    raw: dict[str, Any] = field(default_factory=dict)
    #: the car's own hardpoint files (a project's ``corners``) when ``front_file`` / ``rear_file`` are a snapshot of
    #: its active alignment setup; the identity of the car (the app compares these)
    cad_files: tuple[Path, Path] | None = None

    @property
    def car_key_files(self) -> tuple[Path, Path]:
        """The car's own files: ``cad_files``, else ``front_file`` and ``rear_file``."""
        return self.cad_files or (self.front_file, self.rear_file)

    @property
    def assumed(self) -> list[str]:
        return sorted(k for k, v in self.sources.items() if v == "assumed")

    def get(self, dotted: str) -> Any:
        return get_value(self.values, dotted)

    def with_values(self, changes: Mapping[str, Any], name: str | None = None) -> "Setup":
        """A copy with dotted-key changes applied (e.g. ``{"arb.front.at_bar_Nm_per_deg": 300}``); the changed keys
        become 'setup' values."""
        raw = copy.deepcopy(self.raw)
        for k, v in changes.items():
            set_value(raw, k, v)
        if name is not None:
            raw["name"] = name
        return setup_from_dict(raw, self.base_dir, self.source)

    def resolve_path(self, p: str | None) -> Path | None:
        if p in (None, ""):
            return None
        q = Path(str(p)).expanduser()
        return q if q.is_absolute() else (self.base_dir / q).resolve()

    def to_dict(self) -> dict[str, Any]:
        return {"name": self.name, "values": self.values, "sources": self.sources, "assumed": self.assumed,
                "front_file": str(self.front_file), "rear_file": str(self.rear_file), "raw": self.raw}


# --------------------------------------------------------------------------------- dotted keys

def get_value(d: Mapping[str, Any], dotted: str) -> Any:
    cur: Any = d
    for part in dotted.split("."):
        if isinstance(cur, Mapping) and part in cur:
            cur = cur[part]
        elif isinstance(cur, list) and part.isdigit() and int(part) < len(cur):
            cur = cur[int(part)]
        else:
            raise KeyError(dotted)
    return cur


def set_value(d: dict[str, Any], dotted: str, value: Any) -> None:
    parts = dotted.split(".")
    cur: Any = d
    for p in parts[:-1]:
        if isinstance(cur, list):
            cur = cur[int(p)]
            continue
        if p not in cur or not isinstance(cur[p], (dict, list)):
            cur[p] = {}
        cur = cur[p]
    if isinstance(cur, list):
        cur[int(parts[-1])] = value
    else:
        cur[parts[-1]] = value


def _leaves(d: Mapping[str, Any], prefix: str = "") -> list[str]:
    out = []
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, Mapping) and v and not _is_table(k):
            out += _leaves(v, key + ".")
        else:
            out.append(key)
    return out


def _is_table(key: str) -> bool:
    return key in ("ride_height_map",)


def _merge(base: dict[str, Any], over: Mapping[str, Any]) -> dict[str, Any]:
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, Mapping) and isinstance(out.get(k), dict) and not _is_table(k):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


# --------------------------------------------------------------------------------- loading

def load_setup(path: str | Path) -> Setup:
    """Read a ``suspkin.dynsetup/1`` YAML file (relative paths are relative to it)."""
    p = Path(path).resolve()
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except OSError as exc:
        raise SetupError(f"{p}: {exc}") from exc
    if not isinstance(doc, dict):
        raise SetupError(f"{p}: a setup file must be a mapping")
    return setup_from_dict(doc, p.parent, str(p))


def _car_files(doc: Mapping[str, Any], base: Path, source: str) -> tuple[Path, Path, dict[str, Any]]:
    car = doc.get("car") or {}
    if not isinstance(car, Mapping):
        raise SetupError(f"{source}: car must be {{project: …}} or {{front: …, rear: …}}")
    if car.get("project"):
        from suspkin.app.project import load_project
        pp = Path(str(car["project"]))
        pp = pp if pp.is_absolute() else (base / pp).resolve()
        proj = load_project(pp)
        from suspkin.alignment.apply import project_aligned, snapshot_files
        if project_aligned(proj):          # the project's active alignment setup: its geometry, as a file snapshot
            f, r = snapshot_files(proj)
            pv = dict(proj.vehicle)
            pv["_cad_files"] = (Path(proj.corners["front"]), Path(proj.corners["rear"]))
            return f, r, pv
        return Path(proj.corners["front"]), Path(proj.corners["rear"]), dict(proj.vehicle)
    if car.get("front") and car.get("rear"):
        f, r = (Path(str(car[k])) for k in ("front", "rear"))
        return (f if f.is_absolute() else (base / f).resolve()), (r if r.is_absolute() else (base / r).resolve()), {}
    raise SetupError(f"{source}: car must name a project file or a front and rear hardpoint file")


def _car_values(front: Path, rear: Path, project_vehicle: Mapping[str, Any]) -> dict[str, Any]:
    """Values the car's hardpoint-file vehicle blocks (and the project's vehicle block) already give."""
    from suspkin.model.hardpoints import load_hardpoints
    hf, hr = load_hardpoints(front), load_hardpoints(rear)
    out: dict[str, Any] = {}

    def put(key: str, v: Any) -> None:
        if v is not None:
            set_value(out, key, v)

    put("mass.total_kg", project_vehicle.get("mass_kg", hf.vehicle_value("total_mass_kg")))
    put("mass.cg_height_mm", project_vehicle.get("cg_height_mm", hf.vehicle_value("cg_height_mm")))
    put("mass.front_weight_fraction", project_vehicle.get("front_weight_fraction",
                                                          hf.vehicle_value("front_weight_fraction")))
    if project_vehicle.get("front_weight_fraction") is None and hf.vehicle_value("front_weight_fraction") is None:
        cw = hf.vehicle.get("corner_weights_kg")
        cw = cw.get("value") if isinstance(cw, Mapping) else cw
        if isinstance(cw, list) and len(cw) == 4 and all(isinstance(x, (int, float)) for x in cw) and sum(cw) > 0:
            put("mass.front_weight_fraction", round(float(cw[0] + cw[1]) / float(sum(cw)), 4))
    um = hf.vehicle.get("unsprung_mass_kg")
    um = um.get("value") if isinstance(um, Mapping) else um
    if isinstance(um, list) and len(um) == 2:
        put("mass.unsprung_kg", [float(um[0]), float(um[1])])
    elif isinstance(um, (int, float)) and um > 0:
        ur = hr.vehicle.get("unsprung_mass_kg")
        ur = ur.get("value") if isinstance(ur, Mapping) else ur
        put("mass.unsprung_kg", [float(um), float(ur) if isinstance(ur, (int, float)) and ur > 0 else float(um)])
    for ax, h in (("front", hf), ("rear", hr)):
        k = project_vehicle.get(f"spring_rate_{ax}", h.vehicle_value("spring_rate_N_per_mm"))
        put(f"springs.{ax}.rate_N_per_mm", None if k is None else float(k))
        # the stops from the same source as the kinematic travel (suspkin.travel): the damper's travel from ride
        # height (the file's damper_travel_mm, or the project's stroke and position) and the bump stop gap
        from suspkin.travel import axle_value, axle_vehicle, damper_available
        av_veh = axle_vehicle(h.vehicle or {}, project_vehicle, ax)
        av = damper_available(av_veh, ax)
        gap = axle_value(av_veh, "bump_stop_gap_mm", ax)
        if isinstance(gap, (int, float)) and not isinstance(gap, bool):
            put(f"stops.{ax}.bump_gap_mm", float(gap))
        elif av is not None:
            put(f"stops.{ax}.bump_gap_mm", float(av[0]) * 0.7)
        if av is not None:
            put(f"stops.{ax}.droop_gap_mm", float(av[1]))
    rack = project_vehicle.get("max_rack_travel_mm")
    put("steering.max_rack_mm", float(rack) if isinstance(rack, (int, float)) and not isinstance(rack, bool)
        else hf.vehicle_value("max_rack_travel_mm"))
    if isinstance(project_vehicle.get("c_factor_mm_per_rev"), (int, float)):
        put("steering.c_factor_mm_per_rev", float(project_vehicle["c_factor_mm_per_rev"]))
    if project_vehicle.get("cla_m2") is not None:
        put("aero.ClA_m2", float(project_vehicle["cla_m2"]))
    if project_vehicle.get("aero_balance_front") is not None:
        put("aero.front_split", float(project_vehicle["aero_balance_front"]))
    if project_vehicle.get("brake_front_fraction") is not None:
        put("brakes.bias_front", float(project_vehicle["brake_front_fraction"]))
    return out


SYNTHETIC_NAME = "synthetic_generic_fs.tir"


def synthetic_tyre_candidates() -> list[Path]:
    """Where the synthetic tyre is looked for, in order: the data folder named by ``SUSPKIN_DATA`` (the desktop
    sidecar sets it to its bundled data), then the source checkout's ``data`` folder."""
    import os
    out = []
    if os.environ.get("SUSPKIN_DATA"):
        out.append(Path(os.environ["SUSPKIN_DATA"]) / "tyres" / SYNTHETIC_NAME)
    out.append(Path(__file__).resolve().parents[3] / "data" / "tyres" / SYNTHETIC_NAME)
    return out


def _synthetic_tyre() -> Path:
    for p in synthetic_tyre_candidates():
        if p.is_file():
            return p.resolve()
    raise SetupError("the synthetic tyre file is missing from this installation (looked in "
                     + ", ".join(str(p.parent) for p in synthetic_tyre_candidates()) + ")")


def car_unsupported(front: str | Path, rear: str | Path) -> str:
    """Why the simulator cannot build a car from these hardpoint files ('' when it can): each axle needs an
    independent corner moved by its wheel-centre height, and the front corner a rack."""
    from suspkin.model.corner import build_corner
    from suspkin.model.hardpoints import load_hardpoints
    for ax, f in (("front", front), ("rear", rear)):
        try:
            hf = load_hardpoints(Path(f))
            hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
            model = build_corner(hp)
        except Exception as exc:  # noqa: BLE001 - reported to the user as the reason
            import re
            m = re.search(r"axle-topology file \(([^)]*)\)", str(exc))
            if m:
                return (f"the {ax} axle is a {m.group(1).replace('_', ' ')}: one axle body, not the independent "
                        "corners the simulator drives")
            msg = re.sub(r"\[[A-Z_]+\]\s*", "", str(exc).split("\n")[-1]).strip(" -")
            return f"the {ax} hardpoint file does not build a corner ({msg})"
        t = getattr(hp, "topology", None)
        topo = str(getattr(t, "suspension", "") or "").replace("_", " ")
        if "wheel_centre_z" not in model.drivers:
            return (f"the {ax} suspension ({topo or 'this topology'}) has no independent wheel travel the simulator "
                    "can drive")
        if ax == "front" and "rack_travel" not in model.drivers:
            return f"the front suspension ({topo or 'this topology'}) has no steering rack"
    return ""


def setup_for_car(front: str | Path, rear: str | Path, name: str, project: str | Path | None = None) -> dict[str, Any]:
    """A setup document for an opened car that has no dynamics setup of its own: the car's hardpoints (and so its
    kinematic maps, motion ratios and rack) and whatever its hardpoint and project files give (mass, CG, weight split,
    unsprung masses, spring rates, damper travel, rack travel); everything else is the generic defaults, marked
    assumed, and the tyre is the synthetic one."""
    car: dict[str, Any] = {"project": str(Path(project).resolve())} if project else \
        {"front": str(Path(front).resolve()), "rear": str(Path(rear).resolve())}
    return {"schema": SCHEMA, "name": f"{name}, built from the car files", "car": car,
            "tyre": {"file": str(_synthetic_tyre()), "LMUX": 1.0, "LMUY": 1.0},
            "assumed": ["tyre.file"]}


def setup_from_dict(doc: Mapping[str, Any], base_dir: str | Path = ".", source: str = "<dict>") -> Setup:
    """Resolve a setup mapping (see the module docstring)."""
    if doc.get("schema", SCHEMA) != SCHEMA:
        raise SetupError(f"{source}: schema must be {SCHEMA!r}")
    unknown = set(doc) - set(SECTIONS) - {"schema", "name", "car", "notes", "assumed", "not_assumed"}
    if unknown:
        raise SetupError(f"{source}: unknown sections {sorted(unknown)} (known: {', '.join(SECTIONS)}, car, name)")
    base = Path(base_dir).resolve()
    front, rear, pv = _car_files(doc, base, source)
    cad_files = pv.pop("_cad_files", None)
    defaults = load_defaults()
    car = _car_values(front, rear, pv)
    user = {k: v for k, v in doc.items() if k in SECTIONS}
    values = _merge(_merge(defaults, car), user)
    sources: dict[str, str] = {}
    for k in _leaves(values):
        try:
            get_value(user, k)
            sources[k] = "setup"
            continue
        except KeyError:
            pass
        try:
            get_value(car, k)
            sources[k] = "car file"
        except KeyError:
            sources[k] = "assumed"
    # values left empty on purpose are derived, not assumed: ride-height preload, the tyre file's own data
    for k in DERIVED_WHEN_EMPTY:
        if k in sources and get_value(values, k) in (None, ""):
            sources[k] = "derived"
    for k in ("arb.front.rate_deg_per_mm", "arb.rear.rate_deg_per_mm"):
        if k in sources and get_value(values, k) in (None, ""):
            sources[k] = "unused"
    for k_ in ("aero.ride_height_map", "aero.map"):
        if sources.get(k_) == "assumed" and not get_value(values, k_):
            sources[k_] = "unused"
    # --- tyre thermal model (suspkin.tyre.thermal): its values are unused while it is off
    if not _get_or(values, "tyre.thermal.enabled", False):
        for k in [k for k in sources if k.startswith("tyre.thermal.")]:
            if sources[k] == "assumed":
                sources[k] = "unused"
    # values the setup's author declares assumed (a list of dotted keys or prefixes)
    declared = doc.get("assumed") or []
    if not isinstance(declared, list):
        raise SetupError(f"{source}: assumed must be a list of setup keys or sections")
    for k in sources:
        if any(k == d or k.startswith(str(d) + ".") for d in declared) and sources[k] == "setup" and \
                k not in (doc.get("not_assumed") or []):
            sources[k] = "assumed"
    s = Setup(str(doc.get("name", Path(source).stem if source != "<dict>" else "setup")), values, sources, front,
              rear, base, source, copy.deepcopy(dict(doc)), cad_files)
    validate(s)
    return s


def _get_or(d: Mapping[str, Any], key: str, default: Any) -> Any:
    try:
        return get_value(d, key)
    except KeyError:
        return default


def _pos(s: Setup, key: str, allow_zero: bool = False) -> float:
    v = s.get(key)
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise SetupError(f"{s.source}: {key} must be a number, got {v!r}") from exc
    if not math.isfinite(x) or (x < 0 if allow_zero else x <= 0):
        raise SetupError(f"{s.source}: {key} must be {'>= 0' if allow_zero else '> 0'}, got {x}")
    return x


def _finite_value(s: Setup, key: str) -> float:
    v = s.get(key)
    try:
        x = float(v)
    except (TypeError, ValueError) as exc:
        raise SetupError(f"{s.source}: {key} must be a number, got {v!r}") from exc
    if not math.isfinite(x):
        raise SetupError(f"{s.source}: {key} must be finite, got {x}")
    return x


def validate(s: Setup) -> None:
    """Range checks with messages that name the key."""
    for k in ("mass.total_kg", "mass.cg_height_mm", "aero.air_density_kg_m3", "steering.max_rack_mm",
              "steering.rack_rate_mm_per_s", "powertrain.motor.peak_torque_Nm", "powertrain.motor.reduction",
              "powertrain.motor.max_power_kW", "powertrain.motor.max_speed_rpm", "powertrain.motor.efficiency"):
        _pos(s, k)
    for k in ("aero.ClA_m2", "aero.CdA_m2", "brakes.max_total_torque_Nm", "tyre.LMUX", "tyre.LMUY"):
        _pos(s, k, allow_zero=True)
    f = float(s.get("mass.front_weight_fraction"))
    if not 0.05 < f < 0.95:
        raise SetupError(f"{s.source}: mass.front_weight_fraction must be between 0.05 and 0.95, got {f}")
    for k in ("aero.front_split", "brakes.bias_front"):
        if not 0.0 <= float(s.get(k)) <= 1.0:
            raise SetupError(f"{s.source}: {k} must be between 0 and 1")
    # audit-invariants #8: masses, inertias, the CG offset, the damper forces and the stops were not range-checked,
    # so a NaN or negative value reached the run (a numerical_failure, a RuntimeError from the static solve, or a
    # silently wrong run with a stop pushing the wrong way)
    for k in ("mass.unsprung_kg", "mass.wheel_inertia_kgm2"):
        v = s.get(k)
        try:
            ok = len(v) == 2 and all(math.isfinite(float(x)) and float(x) > 0 for x in v)
        except (TypeError, ValueError):
            ok = False
        if not ok:
            raise SetupError(f"{s.source}: {k} must be [front, rear], two numbers > 0, got {v!r}")
    for k in ("mass.gyration_roll_of_track", "mass.gyration_pitch_of_wheelbase", "mass.gyration_yaw_of_wheelbase"):
        _pos(s, k)
    _finite_value(s, "mass.cg_y_mm")
    for k, v in (_get_or(s.values, "mass.inertia", None) or {}).items():
        if v not in (None, ""):
            _pos(s, f"mass.inertia.{k}")
    for ax in AXLES:
        _pos(s, f"springs.{ax}.rate_N_per_mm")
        if (s.values.get("springs", {}).get(ax, {}) or {}).get("heave_rate_N_per_mm") not in (None, ""):
            _pos(s, f"springs.{ax}.heave_rate_N_per_mm", allow_zero=True)      # the third spring, at the wheel
        _pos(s, f"arb.{ax}.at_bar_Nm_per_deg", allow_zero=True)
        for side in ("bump", "rebound"):
            tab = s.get(f"dampers.{ax}.{side}")
            if not (isinstance(tab, list) and len(tab) >= 2 and all(isinstance(r, list) and len(r) == 2 for r in tab)):
                raise SetupError(f"{s.source}: dampers.{ax}.{side} must be a list of [velocity m/s, force N] pairs")
            v = [float(r[0]) for r in tab]
            if any(b <= a for a, b in zip(v, v[1:])) or v[0] != 0.0:
                raise SetupError(f"{s.source}: dampers.{ax}.{side} velocities must start at 0 and increase")
            if not all(math.isfinite(float(r[0])) and math.isfinite(float(r[1])) and float(r[1]) >= 0 for r in tab):
                raise SetupError(f"{s.source}: dampers.{ax}.{side} forces must be finite and >= 0 (N, a magnitude)")
        for k in ("bump_gap_mm", "droop_gap_mm", "bump_rate_N_per_mm", "droop_rate_N_per_mm"):
            _pos(s, f"stops.{ax}.{k}", allow_zero=True)
        _pos(s, f"stops.{ax}.progression_mm")
    if s.get("powertrain.layout") not in LAYOUTS:
        raise SetupError(f"{s.source}: powertrain.layout must be one of {LAYOUTS}")
    if s.get("powertrain.torque_split") not in ("axle_load", "load"):
        raise SetupError(f"{s.source}: powertrain.torque_split must be axle_load or load")
    if s.get("powertrain.diff") not in ("open", "locked"):
        raise SetupError(f"{s.source}: powertrain.diff must be open or locked")
    if s.get("brakes.location") not in ("outboard", "inboard"):
        raise SetupError(f"{s.source}: brakes.location must be outboard or inboard")
    if not s.get("tyre.file"):
        raise SetupError(f"{s.source}: tyre.file must name a .tir file (MF 5.2 or MF 6.1)")
    if _get_or(s.values, "tyre.pressure_kPa", None) not in (None, ""):
        _pos(s, "tyre.pressure_kPa")
    if _get_or(s.values, "tyre.thermal.enabled", False):
        from suspkin.tyre.thermal import TyreThermal
        try:
            TyreThermal.from_setup(s.get("tyre.thermal"))
        except (TypeError, ValueError, KeyError) as exc:
            raise SetupError(f"{s.source}: {exc}") from exc
    from suspkin.dynamics import powertrain as _ev        # electric powertrain keys (dynamics.powertrain)
    _ev.validate(s)
    validate_ext(s)


def validate_ext(s: Setup) -> None:
    """Range checks of the extension keys (compliance, steering system, aero map)."""
    _pos(s, "steering.c_factor_mm_per_rev")
    _pos(s, "steering.rack_friction_N", allow_zero=True)
    a = float(s.get("steering.power_assist"))
    if not 0.0 <= a < 1.0:
        raise SetupError(f"{s.source}: steering.power_assist must be in [0, 1)")
    for k in ("compliance.enabled", "compliance.corners", "compliance.steering_system"):
        if not isinstance(s.get(k), bool):
            raise SetupError(f"{s.source}: {k} must be true or false")
    if s.get("compliance.chassis_torsion_Nm_per_deg") not in (None, ""):
        _pos(s, "compliance.chassis_torsion_Nm_per_deg")
    for k in ("compliance.steering.column_Nm_per_deg", "compliance.steering.rack_mount_N_per_mm"):
        _pos(s, k)
    for ax in AXLES:
        for k in ("rod_end_radial_N_per_mm", "inboard_bearing_radial_N_per_mm", "ball_joint_radial_N_per_mm",
                  "bracket_N_per_mm"):
            _pos(s, f"compliance.{ax}.{k}")
        links = s.get(f"compliance.{ax}.links") or {}
        if not isinstance(links, Mapping):
            raise SetupError(f"{s.source}: compliance.{ax}.links must map link names to stiffnesses")
        for ln, lv in links.items():
            if not isinstance(lv, Mapping):
                raise SetupError(f"{s.source}: compliance.{ax}.links.{ln} must be a mapping of stiffnesses (N/mm)")
            for kk, vv in lv.items():
                if vv not in (None, ""):
                    _pos(s, f"compliance.{ax}.links.{ln}.{kk}")


def inertia_estimate(s: Setup, sprung_kg: float, wheelbase_m: float, track_m: float) -> dict[str, float]:
    """Sprung-mass inertias (kg m²): the given values, else the scaled estimate I = m_s k² with radii of gyration as
    fractions of the mean track (roll) and the wheelbase (pitch, yaw) from the defaults."""
    given = s.values.get("mass", {}).get("inertia", {}) or {}
    est = {"Ixx": sprung_kg * (float(s.get("mass.gyration_roll_of_track")) * track_m) ** 2,
           "Iyy": sprung_kg * (float(s.get("mass.gyration_pitch_of_wheelbase")) * wheelbase_m) ** 2,
           "Izz": sprung_kg * (float(s.get("mass.gyration_yaw_of_wheelbase")) * wheelbase_m) ** 2}
    out = {}
    for k in est:
        v = given.get(f"{k}_kgm2")
        out[k] = float(v) if v not in (None, "") else est[k]
    return out
