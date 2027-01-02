"""Project file (``suspkin.project/1``): one YAML (or JSON) document that ties a car's inputs together for the
GUI: the corner hardpoint files, the vehicle setup, named load cases, design problems, tolerance specs and
clearance envelopes, and where run records are kept. Paths are relative to the project file.

```yaml
schema: suspkin.project/1
schema_version: 1
name: ULM019
corners: {front: ../data/ulm019_front.yaml, rear: ../data/ulm019_rear.yaml}
vehicle:                       # optional setup overrides (forces-branch load-case vehicle block keys)
  mass_kg: 380.0
  cg_height_mm: 250.0
  c_factor_mm_per_rev: 82.0    # rack travel per pinion revolution
load_cases: {ulm019: ../studies/ulm019_loads.yaml}
design_problems: {A1: ../reports/ulm019_design_studies/A1_problem.yaml}
tolerance_specs: {front: {file: ../studies/ulm019_C_tolerance_front.yaml, axle: front}}
clearance_envelopes: {default: ../studies/ulm019_envelope.yaml}
arb_studies: {ulm019: ../studies/ulm019_arb.yaml}                  # suspkin.arbstudy/1 (optional)
compliance_studies: {ulm019: ../studies/ulm019_compliance.yaml}    # suspkin.compliance/1 (optional)
results_dir: runs
cad: {step: car.step, frame: Z_FORWARD_Y_UP, origin_offset_mm: [0, 0, 0]}   # optional CAD parts for the desktop app
alignment:                     # optional: adjusters and named setups (suspkin.alignment.schema, docs/alignment.md)
  active: wet
  setups: {baseline: {}, wet: {front: {camber_shim_mm: 1.0, toe_turns: -0.5}}}
ground_clearance:              # optional: clearance points of the sprung mass (suspkin.ground.spec, docs/clearance.md)
  margin_mm: 5
  points: [{id: front_wing_left, name: "Front wing lowest point, left", kind: front_wing, xyz: [820, 380, 48]}]
```

Car data in ``vehicle`` (all optional; the desktop app's Car data form): ``spring_rate_front`` / ``spring_rate_rear``
(N/mm at the spring), ``damper_stroke_mm`` and ``damper_compressed_at_design_mm`` (or ``damper_travel_mm: [bump,
rebound]``), ``bump_stop_gap_mm`` (damper mm from the design position to the stop), ``design_travel_mm`` ({front:
[bump, rebound], rear: ...} wheel mm: overrides the travel taken from the car, ``suspkin.travel``), the mass, CG
height, weight split, brake bias and the brake / drive layout. A per-axle value is ``{front: a, rear: b}`` or one
number for both axles.

Schema versions: ``SCHEMA_VERSION`` is the current one; ``MIGRATIONS[v]`` upgrades a version-v document to
v + 1, and ``load_project`` applies them in order and records them in ``Project.migrations``. Version 0 (the
pre-release draft) named the corner files ``hardpoints`` and had no ``schema_version``.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping

import yaml

SCHEMA = "suspkin.project/1"
SCHEMA_VERSION = 1
SECTIONS = ("load_cases", "design_problems", "tolerance_specs", "clearance_envelopes", "arb_studies",
            "compliance_studies", "axles")
VEHICLE_KEYS = {"mass_kg", "cg_height_mm", "front_weight_fraction", "wheelbase_mm", "unsprung_mass_front_kg",
                "unsprung_mass_rear_kg", "unsprung_cg_front_mm", "unsprung_cg_rear_mm", "mu", "cla_m2",
                "aero_balance_front", "air_density_kg_m3", "c_factor_mm_per_rev", "ref_point_mm", "spring_rate_front",
                "spring_rate_rear", "brake_front_fraction", "drive_front_fraction", "tyre_vertical_stiffness_N_per_mm",
                # setup-checker keys (suspkin.diagnostics): numbers, a [bump, rebound] pair or text
                "max_rack_travel_mm", "damper_travel_mm", "damper_stroke_mm", "ackermann_intent", "drive", "category",
                # brake / drive torque-reaction layout (the load cases' vocabulary): {front, rear} outboard | inboard
                "brake_reaction", "drive_reaction",
                # the travel source (suspkin.travel): damper position, bump stop, a design travel per axle
                "damper_compressed_at_design_mm", "bump_stop_gap_mm", "design_travel_mm",
                # the ground clearance's load cases (suspkin.ground.loaded)
                "max_braking_g", "max_lateral_g", "bump_stop_rate_N_per_mm", "driver_mass_kg"}


def _num_ok(x: Any) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool) and x == x and abs(x) != float("inf")


def _pair_ok(v: Any) -> bool:
    return isinstance(v, list) and len(v) == 2 and all(_num_ok(x) and x >= 0 for x in v)


def _per_axle(check: Callable[[Any], bool]) -> Callable[[Any], bool]:
    """A value for both axles, or {front?, rear?} with one per axle."""
    def ok(v: Any) -> bool:
        if isinstance(v, Mapping):
            return bool(v) and all(k in ("front", "rear") and check(x) for k, x in v.items())
        return check(v)
    return ok
#: vehicle keys that are not plain numbers: allowed values (a callable check) for the checker keys
_SPECIAL = {"damper_travel_mm": _per_axle(lambda v: isinstance(v, list) and len(v) == 2 and all(
                isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)),
            "damper_stroke_mm": _per_axle(lambda v: _num_ok(v) and v > 0),
            "damper_compressed_at_design_mm": _per_axle(lambda v: _num_ok(v) and v >= 0),
            "bump_stop_gap_mm": _per_axle(lambda v: _num_ok(v) and v >= 0),
            "bump_stop_rate_N_per_mm": _per_axle(lambda v: _num_ok(v) and v > 0),
            "design_travel_mm": _per_axle(_pair_ok),
            "ackermann_intent": lambda v: v in ("pro", "parallel", "anti") or (
                isinstance(v, (int, float)) and not isinstance(v, bool)),
            "drive": lambda v: v in ("front", "rear", "awd", "4wd", "none"),
            "category": lambda v: v in ("fs", "club_race", "road"),
            "brake_reaction": lambda v: _reaction_ok(v), "drive_reaction": lambda v: _reaction_ok(v)}


def _reaction_ok(v: Any) -> bool:
    """{front, rear} -> outboard | inboard (or one word for both axles)."""
    if isinstance(v, str):
        return v in ("outboard", "inboard")
    return isinstance(v, Mapping) and bool(v) and all(k in ("front", "rear") and x in ("outboard", "inboard")
                                                       for k, x in v.items())


#: car data that is a share of something: 0 to 1
FRACTIONS = ("front_weight_fraction", "brake_front_fraction", "drive_front_fraction", "aero_balance_front")
#: car data that must be positive
POSITIVE = ("mass_kg", "cg_height_mm", "wheelbase_mm", "spring_rate_front", "spring_rate_rear",
            "unsprung_mass_front_kg", "unsprung_mass_rear_kg", "tyre_vertical_stiffness_N_per_mm",
            "air_density_kg_m3", "c_factor_mm_per_rev", "max_braking_g", "max_lateral_g",
            "driver_mass_kg", "max_rack_travel_mm")


def _range_issue(k: str, v: float) -> str:
    """The plausibility problem of one numeric vehicle value ('' when fine)."""
    if k in FRACTIONS and not 0.0 <= v <= 1.0:
        hint = f" (did you mean {v / 100:g}?)" if 1.0 < v <= 100.0 else ""
        return f"vehicle.{k} is a share from 0 to 1, got {v:g}{hint}"
    if k in POSITIVE and not v > 0:
        return f"vehicle.{k} must be positive, got {v:g}"
    return ""


def _damper_position_issues(veh: Mapping[str, Any]) -> list[str]:
    """The damper compressed at ride height cannot exceed its stroke (per axle)."""
    out = []
    for ax in ("front", "rear"):
        def get(key: str) -> Any:
            v = veh.get(key)
            return v.get(ax) if isinstance(v, Mapping) else v
        st, c = get("damper_stroke_mm"), get("damper_compressed_at_design_mm")
        if _num_ok(st) and _num_ok(c) and c > st:
            out.append(f"vehicle.damper_compressed_at_design_mm ({ax}) is {c:g} mm, more than the {st:g} mm stroke")
    return out


class ProjectError(ValueError):
    """A project file that does not validate; ``issues`` lists every problem found."""

    def __init__(self, source: str, issues: list[str]) -> None:
        self.source, self.issues = source, list(issues)
        super().__init__(f"{source}: " + "; ".join(issues))


def _v0_to_v1(doc: dict[str, Any]) -> dict[str, Any]:
    """v0 → v1: ``hardpoints`` renamed ``corners``; ``schema_version`` added."""
    d = dict(doc)
    if "hardpoints" in d and "corners" not in d:
        d["corners"] = d.pop("hardpoints")
    d["schema_version"] = 1
    return d


#: migration hooks: version -> function(doc) returning the doc at version + 1
MIGRATIONS: dict[int, Callable[[dict[str, Any]], dict[str, Any]]] = {0: _v0_to_v1}


def migrate(doc: dict[str, Any]) -> tuple[dict[str, Any], list[str]]:
    """Upgrade a project document to ``SCHEMA_VERSION``; returns (doc, ["0->1", …])."""
    raw = doc.get("schema_version", 0)
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise ProjectError("<project>", [f"schema_version must be a whole number, got {raw!r}"])
    v = raw
    done = []
    while v < SCHEMA_VERSION:
        if v not in MIGRATIONS:
            raise ProjectError("<project>", [f"no migration from schema_version {v}"])
        doc = MIGRATIONS[v](doc)
        done.append(f"{v}->{v + 1}")
        v += 1
    return doc, done


@dataclass
class Project:
    """A validated project. Paths are absolute; ``raw`` is the (migrated) document as written."""

    name: str
    path: Path | None
    corners: dict[str, Path]
    vehicle: dict[str, Any] = field(default_factory=dict)
    load_cases: dict[str, Path] = field(default_factory=dict)
    design_problems: dict[str, Path] = field(default_factory=dict)
    tolerance_specs: dict[str, dict[str, Any]] = field(default_factory=dict)
    clearance_envelopes: dict[str, Path] = field(default_factory=dict)
    arb_studies: dict[str, Path] = field(default_factory=dict)
    compliance_studies: dict[str, Path] = field(default_factory=dict)
    #: axle-topology files (suspkin.axle/1: solid axle, twist beam) by name, for run_axle and the checker
    axles: dict[str, Path] = field(default_factory=dict)
    #: adjusters and named alignment setups (suspkin.alignment.schema); empty: the defaults, only 'baseline'
    alignment: dict[str, Any] = field(default_factory=dict)
    #: clearance points of the sprung mass and the margin (suspkin.ground.spec); empty: only the defaults, not set
    ground_clearance: dict[str, Any] = field(default_factory=dict)
    results_dir: Path = Path("runs")
    schema_version: int = SCHEMA_VERSION
    migrations: list[str] = field(default_factory=list)
    raw: dict[str, Any] = field(default_factory=dict)

    @property
    def base_dir(self) -> Path:
        return self.path.parent if self.path is not None else Path.cwd()

    def fingerprint(self) -> dict[str, Any]:
        """Project identity for the inputs hash: name, schema version, vehicle overrides (paths are hashed by
        content where a run uses them, so moving the folder does not change a hash)."""
        return {"name": self.name, "schema_version": self.schema_version, "vehicle": self.vehicle,
                **({"alignment": self.alignment} if self.alignment else {}),
                **({"ground_clearance": self.ground_clearance} if self.ground_clearance else {})}

    def to_document(self) -> dict[str, Any]:
        """The document with paths relative to the project file."""
        def rel(p: Path) -> str:
            return _portable_rel(p, self.base_dir)
        return {"schema": SCHEMA, "schema_version": self.schema_version, "name": self.name,
                "corners": {k: rel(v) for k, v in self.corners.items()}, "vehicle": dict(self.vehicle),
                "load_cases": {k: rel(v) for k, v in self.load_cases.items()},
                "design_problems": {k: rel(v) for k, v in self.design_problems.items()},
                "tolerance_specs": {k: {**v, "file": rel(v["file"])} for k, v in self.tolerance_specs.items()},
                "clearance_envelopes": {k: rel(v) for k, v in self.clearance_envelopes.items()},
                **({"arb_studies": {k: rel(v) for k, v in self.arb_studies.items()}} if self.arb_studies else {}),
                **({"compliance_studies": {k: rel(v) for k, v in self.compliance_studies.items()}}
                   if self.compliance_studies else {}),
                **({"axles": {k: rel(v) for k, v in self.axles.items()}} if self.axles else {}),
                **({"alignment": self.alignment} if self.alignment else {}),
                **({"ground_clearance": self.ground_clearance} if self.ground_clearance else {}),
                "results_dir": rel(self.results_dir)}

    def save(self, path: str | Path | None = None) -> Path:
        """Write the project file (YAML, or JSON for a .json path)."""
        p = Path(path) if path is not None else self.path
        if p is None:
            raise ProjectError("<project>", ["no path to save to"])
        self.path = p.resolve()
        doc = self.to_document()
        text = json.dumps(doc, indent=2) if p.suffix == ".json" else yaml.safe_dump(doc, sort_keys=False)
        p.write_text(text, encoding="utf-8")
        return p


def validate_project(doc: Any, base_dir: Path, source: str = "<project>", check_files: bool = True) -> list[str]:
    """Every problem with a (migrated) project document, as messages (empty = valid)."""
    issues: list[str] = []
    if not isinstance(doc, Mapping):
        return ["the project file is not a mapping"]
    if doc.get("schema") != SCHEMA:
        issues.append(f"schema must be '{SCHEMA}', got {doc.get('schema')!r}")
    if doc.get("schema_version") != SCHEMA_VERSION:
        issues.append(f"schema_version must be {SCHEMA_VERSION} after migration, got {doc.get('schema_version')!r}")
    if not isinstance(doc.get("name"), str) or not doc.get("name"):
        issues.append("name (text) is missing")
    known = {"schema", "schema_version", "name", "corners", "vehicle", "results_dir", "notes",
             "check_thresholds", "cad", "alignment", "ground_clearance"} | set(SECTIONS)
    for k in doc:
        if k not in known:
            issues.append(f"unknown key '{k}'")
    corners = doc.get("corners")
    if not isinstance(corners, Mapping) or set(corners) != {"front", "rear"}:
        issues.append("corners must map exactly 'front' and 'rear' to hardpoint files")
        corners = {}

    def file_ok(where: str, p: Any) -> None:
        if not isinstance(p, str) or not p:
            issues.append(f"{where}: a file path (text) is required")
        elif check_files and not (base_dir / p).is_file():
            issues.append(f"{where}: file '{p}' not found (relative to {base_dir})")

    for k, v in corners.items():
        file_ok(f"corners.{k}", v)
    veh = doc.get("vehicle", {}) or {}
    if not isinstance(veh, Mapping):
        issues.append("vehicle must be a mapping")
    else:
        for k, v in veh.items():
            if k not in VEHICLE_KEYS:
                issues.append(f"vehicle.{k}: unknown key (known: {sorted(VEHICLE_KEYS)})")
            elif k == "ref_point_mm":
                if not (isinstance(v, list) and len(v) == 3 and all(isinstance(x, (int, float)) for x in v)):
                    issues.append("vehicle.ref_point_mm must be [x, y, z] in mm")
            elif k == "brake_front_fraction" and v == "ideal":
                pass
            elif k in _SPECIAL:
                if not _SPECIAL[k](v):
                    issues.append(f"vehicle.{k} has an invalid value {v!r} (damper_travel_mm: [bump, rebound] mm; "
                                  "damper_stroke_mm, damper_compressed_at_design_mm, bump_stop_gap_mm: mm, one number "
                                  "or {front, rear}; design_travel_mm: [bump, rebound] mm or {front, rear} of them; "
                                  "ackermann_intent: pro | parallel | anti | a percentage; drive: front | rear | awd | "
                                  "none; category: fs | club_race | road; brake_reaction, drive_reaction: {front, "
                                  "rear}: outboard | inboard)")
            elif not isinstance(v, (int, float)) or isinstance(v, bool) or v != v:
                issues.append(f"vehicle.{k} must be a finite number")
            else:
                msg = _range_issue(k, float(v))
                if msg:
                    issues.append(msg)
    if isinstance(veh, Mapping):
        issues += _damper_position_issues(veh)
    for sec in SECTIONS:
        block = doc.get(sec, {}) or {}
        if not isinstance(block, Mapping):
            issues.append(f"{sec} must be a mapping name -> file")
            continue
        for name, v in block.items():
            if sec == "tolerance_specs":
                if not isinstance(v, Mapping) or "file" not in v:
                    issues.append(f"tolerance_specs.{name} must be {{file: path, axle: front|rear}}")
                    continue
                if v.get("axle", "front") not in ("front", "rear"):
                    issues.append(f"tolerance_specs.{name}.axle must be front or rear")
                file_ok(f"tolerance_specs.{name}.file", v["file"])
            else:
                file_ok(f"{sec}.{name}", v)
    if doc.get("check_thresholds") is not None:
        file_ok("check_thresholds", doc["check_thresholds"])
    cad = doc.get("cad")
    if cad is not None:
        if not isinstance(cad, Mapping) or "step" not in cad:
            issues.append("cad must be {step: file.step, frame?, origin_offset_mm?, deflection_mm?, assign?}")
        else:
            file_ok("cad.step", cad["step"])
            unknown = set(cad) - {"step", "frame", "origin_offset_mm", "deflection_mm", "assign", "length_scale",
                                  "assumed"}
            if cad.get("assumed") is not None and not isinstance(cad.get("assumed"), Mapping):
                issues.append("cad.assumed must map an axle to what the STEP import assumed for it")
            ls = cad.get("length_scale")
            if ls is not None and (isinstance(ls, bool) or not isinstance(ls, (int, float)) or not ls > 0):
                issues.append("cad.length_scale must be a positive number (true mm per STEP mm)")
            if unknown:
                issues.append(f"cad: unknown keys {sorted(unknown)}")
            off = cad.get("origin_offset_mm")
            if off is not None and not (isinstance(off, list) and len(off) == 3 and all(
                    isinstance(x, (int, float)) and not isinstance(x, bool) for x in off)):
                issues.append("cad.origin_offset_mm must be [x, y, z] in the STEP file's mm")
            d = cad.get("deflection_mm")
            if d is not None and not (isinstance(d, (int, float)) and not isinstance(d, bool) and d > 0):
                issues.append("cad.deflection_mm must be a positive number")
            if cad.get("assign") is not None and not isinstance(cad.get("assign"), Mapping):
                issues.append("cad.assign must map a part name pattern to a body (FL:upright, chassis ...)")
    if doc.get("alignment") is not None:
        from suspkin.alignment.schema import validate_alignment
        issues += validate_alignment(doc.get("alignment"))
    if doc.get("ground_clearance") is not None:
        from suspkin.ground.spec import validate_block
        issues += validate_block(doc.get("ground_clearance"))
    rd = doc.get("results_dir", "runs")
    if not isinstance(rd, str) or not rd:
        issues.append("results_dir must be a folder name")
    elif Path(rd).is_absolute() or not _inside(base_dir, rd):
        issues.append(f"results_dir '{rd}' must be a folder inside the project folder (a relative path "
                      "without '..' leaving it): run records are never written outside the project")
    return issues


def _inside(base_dir: Path, rel: str) -> bool:
    """True when ``base_dir / rel`` resolves inside ``base_dir`` (results-store path rule)."""
    b = Path(base_dir).resolve()
    try:
        (b / rel).resolve().relative_to(b)
    except ValueError:
        return False
    return True


def project_from_dict(doc: Any, base_dir: str | Path = ".", source: str = "<project>", path: Path | None = None,
                      check_files: bool = True) -> Project:
    """Migrate, validate and build a ``Project``; raises ``ProjectError`` with every issue."""
    if not isinstance(doc, Mapping):
        raise ProjectError(source, ["the project file is not a mapping"])
    base = Path(base_dir)
    doc, done = migrate(dict(doc))
    issues = validate_project(doc, base, source, check_files)
    if issues:
        raise ProjectError(source, issues)
    def ab(p: str) -> Path:
        return (base / p).resolve()
    return Project(
        name=doc["name"], path=path, corners={k: ab(v) for k, v in doc["corners"].items()},
        vehicle=dict(doc.get("vehicle") or {}),
        load_cases={k: ab(v) for k, v in (doc.get("load_cases") or {}).items()},
        design_problems={k: ab(v) for k, v in (doc.get("design_problems") or {}).items()},
        tolerance_specs={k: {"file": ab(v["file"]), "axle": v.get("axle", "front"),
                             **{kk: vv for kk, vv in v.items() if kk not in ("file", "axle")}}
                         for k, v in (doc.get("tolerance_specs") or {}).items()},
        clearance_envelopes={k: ab(v) for k, v in (doc.get("clearance_envelopes") or {}).items()},
        arb_studies={k: ab(v) for k, v in (doc.get("arb_studies") or {}).items()},
        compliance_studies={k: ab(v) for k, v in (doc.get("compliance_studies") or {}).items()},
        axles={k: ab(v) for k, v in (doc.get("axles") or {}).items()},
        alignment=dict(doc.get("alignment") or {}),
        ground_clearance=dict(doc.get("ground_clearance") or {}),
        results_dir=ab(doc.get("results_dir", "runs")), schema_version=int(doc["schema_version"]), migrations=done,
        raw=dict(doc))


def load_project(path: str | Path) -> Project:
    """Read a project file (YAML or JSON), migrate and validate it. Raises ``ProjectError``."""
    p = Path(path).resolve()
    try:
        text = p.read_text(encoding="utf-8")
        doc = json.loads(text) if p.suffix == ".json" else yaml.safe_load(text)
    except (OSError, yaml.YAMLError, json.JSONDecodeError) as exc:
        raise ProjectError(str(p), [f"cannot read the project file: {exc}"]) from exc
    return project_from_dict(doc, p.parent, str(p), p)


def new_project(folder: str | Path, name: str, front: str | Path, rear: str | Path,
                sections: Mapping[str, Mapping[str, Any]] | None = None, vehicle: Mapping[str, Any] | None = None,
                filename: str = "project.yaml") -> Project:
    """Create a project folder with ``project.yaml`` and an empty ``runs/`` folder; returns the Project."""
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "runs").mkdir(exist_ok=True)
    import os
    def rel(p: Any) -> Any:
        if isinstance(p, Mapping):
            return {**p, "file": rel(p["file"])}
        return _portable_rel(p, folder)
    doc: dict[str, Any] = {"schema": SCHEMA, "schema_version": SCHEMA_VERSION, "name": name,
                           "corners": {"front": rel(front), "rear": rel(rear)}, "vehicle": dict(vehicle or {}),
                           "results_dir": "runs"}
    for sec, block in (sections or {}).items():
        doc[sec] = {k: rel(v) for k, v in block.items()}
    proj = project_from_dict(doc, folder, str(folder / filename), folder / filename)
    proj.save(folder / filename)
    return proj


def _portable_rel(p: Any, base: Any) -> str:
    """``p`` relative to ``base`` with forward slashes (a project file must open on Windows, macOS and Linux);
    absolute when no relative path exists (another drive on Windows)."""
    import os
    t, b = Path(p).resolve(), Path(base).resolve()
    try:
        return Path(os.path.relpath(t, b)).as_posix()
    except ValueError:
        return str(t)
