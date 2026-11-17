"""Design-from-targets problem specification (s08 "Posing the problem"), read from YAML.

Schema ``suspkin.design/1`` (see ``docs/design_format.md``)::

    schema: suspkin.design/1
    name: ...
    hardpoints: ../data/ulm019_front.yaml      # relative to this file
    corner: FL                                 # default: the first left corner
    vehicle: {wheelbase_mm: 1549.8, cg_height_mm: 250}   # optional, for Ackermann and anti %
    variables:                                 # free coordinates, reference frame (ISO 8855, mm)
      TRI: {y: [-15, 15], z: [-15, 15]}        # box relative to the baseline (packaging box)
      TRO: {x: {bounds: [-60, -40]}}           # or absolute bounds
    fixed: [LF, LR]                            # optional check: listed points must not be free
    targets:
      - {output: toe_deg, travel: {wheel_centre_z: {range: [-25, 25], n: 11}}, values: hold, tolerance: 0.01}
      - {output: camber_deg, value: -1.5, tolerance: 0.05}               # scalar at design
      - {output: ackermann_pct, rack: 10, value: 0.0, tolerance: 2.0}    # composite (s04)
    constraints:
      - {type: link_length, points: [TRO, TRI], min: 300, max: 420}
      - {type: min_distance, points: [PI, DC], min: 20}
      - {type: toggle, rack: 30, min_angle_deg: 10}                     # tie rod clear of toggle at ±30 mm
        # measure: kingpin (default, D24 geometric angle) or transmission (the velocity-based angle of the s12
        # transmission-angle placard, outputs.transmission); min_angle_deg defaults to the critical placard
        # threshold (10° DEFAULT)
      - {type: output, output: motion_ratio, travel: {...}, min: 0.9, max: 1.2}
      - {type: assembly, travel: {wheel_centre_z: {range: [-30, 30], step: 5}}}
      - {type: min_clearance, envelope: env.yaml, pairs: [tie_rod~rim], min: 5, travel: {rack_travel: [-25, 25]}}
    options: {multistart: 4, seed: 1, method: auto, regularisation: auto, max_iter: 200}

Residuals are r = w (y − y*)/tolerance, so "1" means one tolerance off (s08). Inequalities follow Nocedal's
sign (c ≥ 0 feasible) and are divided by ``scale`` (s08 rule 3). Travel values are mm from design.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml

from suspkin.model.hardpoints import CornerHardpoints, HardpointFile, load_hardpoints
from suspkin.outputs.transmission import transmission_config
from suspkin.sensitivity.hardpoints import OUTPUT_UNITS, OUTPUTS, Coord, OutputFn, coord_label

#: Toggle-constraint measures: the D24 kingpin-axis angle (default, as the committed design studies) or the
#: velocity-based transmission angle of the s12 placard (D36). Both are 0 at toggle; on ULM019 they agree to 0.1°
#: from straight ahead to the left-lock toggle (tests) and to about 1° on the other lock, with equally accurate
#: hardpoint gradients. The default stays 'kingpin' because the optimiser path changes with the measure (one
#: rank-deficient test problem stops short of the KKT test with 'transmission').
TOGGLE_MEASURES = {"transmission": "transmission_steer_link_deg", "kingpin": "tie_rod_toggle_angle_deg"}
#: vehicle keys of a design problem that are not numbers: the brake / drive layout of the anti outputs
LAYOUT_KEYS = ("brake_reaction", "drive_reaction", "drive")

SCHEMA = "suspkin.design/1"

#: Travel point: sorted ((driver, mm from design), ...).
TravelKey = tuple[tuple[str, float], ...]

#: Default target tolerance per output unit when the file gives none (one "tolerance" = residual 1).
DEFAULT_TOLERANCE = {"deg": 0.01, "mm": 0.1, "-": 0.001, "deg/m": 0.1, "1/m": 0.1, "mm/mm": 0.001, "%": 1.0,
                     "mm/deg": 0.01}
#: Default constraint scale (s08 rule 3: divide each c_i by a typical size).
DEFAULT_SCALE = {"deg": 1.0, "mm": 1.0, "-": 0.01, "deg/m": 1.0, "1/m": 1.0, "mm/mm": 0.01, "%": 1.0,
                 "mm/deg": 0.1}


class DesignInputError(ValueError):
    """The problem file is invalid (user-facing boundary: the CLI prints it and exits 1)."""


def travel_key(travel: Mapping[str, float]) -> TravelKey:
    """Canonical, hashable travel point (values rounded to 1e-9 mm)."""
    return tuple(sorted((str(k), round(float(v), 9)) for k, v in travel.items()))


def travel_label(key: TravelKey) -> str:
    """'wheel_centre_z=+10, rack_travel=-5' (or 'design')."""
    items = [f"{k}={v:+g}" for k, v in key if v != 0.0]
    return ", ".join(items) if items else "design"


@dataclass
class Variable:
    """A free hardpoint coordinate with its packaging box [lo, hi] (absolute, mm, reference frame)."""

    coord: Coord
    base: float
    lo: float
    hi: float
    sheet_id: str = ""

    @property
    def label(self) -> str:
        return coord_label(self.coord)

    @property
    def scale(self) -> float:
        """D of s08 rule 1: half-width of the box (z = (x − base)/D)."""
        return max(0.5 * (self.hi - self.lo), 1e-9)


@dataclass
class Quantity:
    """A scalar computed from one or more probe outputs: value = combine(y_1 … y_k), y_i = output at travel.
    ``combine`` None means the single output itself."""

    name: str
    probes: list[tuple[TravelKey, str]]
    combine: Callable[[np.ndarray], float] | None = None
    unit: str = ""
    ramp: bool = False                 # constraint-only probes that may be ramped in from design (s08)


@dataclass
class Target:
    """y* for one quantity with tolerance and weight; ``group`` is the target entry it came from."""

    quantity: Quantity
    value: float
    tolerance: float
    weight: float
    group: str
    travel_value: float = math.nan     # sweep abscissa for plots


@dataclass
class OutputConstraint:
    """lo ≤ quantity ≤ hi, scaled by ``scale``."""

    quantity: Quantity
    lo: float | None
    hi: float | None
    scale: float
    name: str


@dataclass
class GeometricConstraint:
    """lo ≤ |P_a − P_b| ≤ hi at design (link length or clearance between points), scaled by ``scale``."""

    points: tuple[str, str]
    lo: float | None
    hi: float | None
    scale: float
    name: str


@dataclass
class DesignProblem:
    """A parsed design problem (s08). ``corner`` is the baseline geometry; every point that is not a variable
    is fixed."""

    name: str
    path: str
    hardpoint_file: HardpointFile
    corner: CornerHardpoints
    drivers: tuple[str, ...] | None
    variables: list[Variable]
    targets: list[Target]
    output_constraints: list[OutputConstraint]
    geometric_constraints: list[GeometricConstraint]
    assembly: list[TravelKey]
    outputs: dict[str, OutputFn]
    options: dict[str, Any]
    vehicle: dict[str, float] = field(default_factory=dict)
    doc: dict[str, Any] = field(default_factory=dict)
    target_specs: list[dict[str, Any]] = field(default_factory=list)

    @property
    def coords(self) -> list[Coord]:
        return [v.coord for v in self.variables]


# ----------------------------------------------------------------------------------------------- parsing helpers
def _values(spec: Any, where: str) -> list[float]:
    """A travel axis: number, list, {range: [a, b], n: N} or {range: [a, b], step: h}."""
    if isinstance(spec, (int, float)):
        return [float(spec)]
    if isinstance(spec, list):
        try:
            return [float(v) for v in spec]
        except (TypeError, ValueError) as exc:
            raise DesignInputError(f"{where}: travel list must be numbers") from exc
    if isinstance(spec, Mapping) and "range" in spec:
        a, b = (float(v) for v in spec["range"])
        if "n" in spec:
            n = int(spec["n"])
            if n < 1:
                raise DesignInputError(f"{where}: n must be >= 1")
            return [float(v) for v in np.linspace(a, b, n)]
        h = float(spec.get("step", 5.0))
        if h <= 0:
            raise DesignInputError(f"{where}: step must be > 0")
        n = int(round((b - a) / h)) + 1
        return [float(v) for v in np.linspace(a, b, max(n, 1))]
    raise DesignInputError(f"{where}: travel must be a number, a list or {{range: [a, b], n|step}}")


def _travel_grid(spec: Any, drivers: Sequence[str], where: str) -> list[TravelKey]:
    """Cartesian product of the travel axes (mm from design). None or {} means the design position."""
    if spec in (None, {}):
        return [()]
    if not isinstance(spec, Mapping):
        raise DesignInputError(f"{where}: travel must be a mapping driver -> values")
    axes = []
    for k, v in spec.items():
        if k not in drivers:
            raise DesignInputError(f"{where}: '{k}' is not a driver of this corner (drivers: {list(drivers)})")
        axes.append([(k, x) for x in _values(v, f"{where}.{k}")])
    return [travel_key(dict(c)) for c in itertools.product(*axes)]


def _point_key(hp: CornerHardpoints, ref: str) -> str:
    """A point key from a symbol (TRI) or a sheet id (F10) via the corner's provenance."""
    if ref in hp.points:
        return ref
    for k, meta in (hp.provenance.get("points") or {}).items():
        if isinstance(meta, Mapping) and str(meta.get("sheet_id", "")).upper() == str(ref).upper() and k in hp.points:
            return k
    raise DesignInputError(f"point '{ref}' is not in corner {hp.corner_id} (points: {sorted(hp.points)})")


def sheet_id(hp: CornerHardpoints, key: str) -> str:
    """The workbook id (e.g. F10) of a point, or '' when the file has no provenance."""
    meta = (hp.provenance.get("points") or {}).get(key)
    return str(meta.get("sheet_id", "")) if isinstance(meta, Mapping) else ""


def _variables(hp: CornerHardpoints, spec: Any) -> list[Variable]:
    if not isinstance(spec, Mapping) or not spec:
        raise DesignInputError("variables: give at least one free coordinate, e.g. {TRI: {z: [-10, 10]}}")
    out: list[Variable] = []
    for ref, axes in spec.items():
        key = _point_key(hp, str(ref))
        if key in ("SP", "CP"):
            raise DesignInputError(f"variables: {key} is a construction point; move WC (which carries SP and CP)")
        if not isinstance(axes, Mapping):
            raise DesignInputError(f"variables.{ref}: give axes, e.g. {{y: [-10, 10]}}")
        for ax, box in axes.items():
            if ax not in ("x", "y", "z"):
                raise DesignInputError(f"variables.{ref}: axis '{ax}' must be x, y or z (reference frame)")
            i = "xyz".index(ax)
            base = float(hp.points[key][i])
            if isinstance(box, Mapping) and "bounds" in box:
                lo, hi = (float(v) for v in box["bounds"])
            elif isinstance(box, (list, tuple)) and len(box) == 2:
                lo, hi = base + float(box[0]), base + float(box[1])
            else:
                raise DesignInputError(f"variables.{ref}.{ax}: give [dlo, dhi] (mm from baseline) or "
                                       "{bounds: [lo, hi]}")
            if not (math.isfinite(lo) and math.isfinite(hi)) or hi <= lo:
                raise DesignInputError(f"variables.{ref}.{ax}: the box must be finite with lo < hi")
            if (key, i) in [v.coord for v in out]:
                raise DesignInputError(f"variables: {ref}.{ax} is listed twice")
            out.append(Variable((key, i), base, lo, hi, sheet_id(hp, key)))
    return out


# ----------------------------------------------------------------------------------------------- composite outputs
def _ackermann_quantity(e: Mapping[str, Any], vehicle: Mapping[str, float], drivers: Sequence[str],
                        where: str) -> Quantity:
    """s04 Ackermann % at rack +s from straight ahead: left template at +s, mirrored right at −s, T between the
    steer-axis ground points, L the wheelbase (same algebra as ``outputs.steering.steer_state``)."""
    from suspkin.outputs.steering import ackermann_percent

    if "rack_travel" not in drivers:
        raise DesignInputError(f"{where}: ackermann_pct needs a corner with a rack")
    s = float(e.get("rack", 10.0))
    L = float(e.get("wheelbase_mm", vehicle.get("wheelbase_mm", math.nan)))
    if not math.isfinite(L) or s == 0.0:
        raise DesignInputError(f"{where}: ackermann_pct needs rack != 0 and wheelbase_mm (here or in vehicle:)")
    z = float(e.get("heave", 0.0))
    base = {"wheel_centre_z": z} if "wheel_centre_z" in drivers else {}

    def k(r: float) -> TravelKey:
        return travel_key({**base, "rack_travel": r})

    probes = [(k(s), "toe_deg"), (k(-s), "toe_deg"), (k(0.0), "toe_deg"),
              (k(s), "steer_axis_ground_x_mm"), (k(s), "steer_axis_ground_y_mm"),
              (k(-s), "steer_axis_ground_x_mm"), (k(-s), "steer_axis_ground_y_mm")]

    def combine(v: np.ndarray) -> float:
        tp, tm, t0, gxp, gyp, gxm, gym = v
        dl, dr, d0 = -tp, tm, -t0
        T = math.hypot(gxp - gxm, gyp + gym)
        return ackermann_percent(math.radians(dl - d0), math.radians(dr + d0), T, L)

    return Quantity(f"ackermann_pct @ rack={s:+g}" + (f", heave={z:+g}" if z else ""), probes, combine, "%")


def _anti_output(kind: str, axle: str, vehicle: Mapping[str, Any], where: str) -> OutputFn:
    """Anti % for the axle taking the whole braking / driving force (s03 tan-ratio form, full share), with the force
    line of the vehicle data's brake / drive layout (``brake_reaction``, ``drive_reaction``, ``drive``; default
    outboard brakes and rear hub motors: from the contact point; inboard: from the wheel centre), from the
    contact-point and wheel-centre velocities per unit bump."""
    from suspkin.outputs.instant import anti_config_from_vehicle, anti_outputs
    from suspkin.outputs.wheel import wheel_outputs
    from suspkin.sensitivity.hardpoints import _rates

    H, L = vehicle.get("cg_height_mm"), vehicle.get("wheelbase_mm")
    if H is None or L is None:
        raise DesignInputError(f"{where}: anti % needs vehicle: {{cg_height_mm, wheelbase_mm}}")
    try:
        cfg = anti_config_from_vehicle(vehicle, float(H), float(L))
    except ValueError as exc:
        raise DesignInputError(f"{where}: {exc}") from exc
    if cfg is None:
        raise DesignInputError(f"{where}: anti % needs a positive cg_height_mm and wheelbase_mm")

    def fn(m, q, p):  # noqa: ANN001, ANN202
        qd = _rates(m, q, p)
        r = wheel_outputs(m, q, qd).rates
        vP = np.array([r["contact_point_velocity_x"], r["contact_point_velocity_y"], r["contact_point_velocity_z"]])
        vC = np.asarray(m.system.velocity_state(qd).pt("WC"), float)
        ao = anti_outputs(axle, vP, vC, cfg)
        return ao.braking_full_share_pct if kind == "braking" else ao.driving_full_share_pct

    return fn


def _quantities(e: Mapping[str, Any], prob_outputs: dict[str, OutputFn], vehicle: Mapping[str, float],
                drivers: Sequence[str], axle: str | None, where: str) -> list[tuple[Quantity, float]]:
    """Quantities of one target / constraint entry, with the sweep abscissa of each."""
    out = e.get("output")
    if not isinstance(out, str):
        raise DesignInputError(f"{where}: 'output' is missing")
    if out == "ackermann_pct":
        q = _ackermann_quantity(e, vehicle, drivers, where)
        return [(q, float(e.get("rack", 10.0)))]
    if out in ("anti_braking_pct", "anti_driving_pct"):
        if axle not in ("front", "rear"):
            raise DesignInputError(f"{where}: anti % needs the hardpoint file's axle: front | rear")
        prob_outputs[out] = _anti_output(out.split("_")[1], axle, vehicle, where)
    elif out not in OUTPUTS:
        raise DesignInputError(f"{where}: unknown output '{out}' (known: {sorted(OUTPUTS) + ['ackermann_pct']})")
    if "travel" in e and "at" in e:
        raise DesignInputError(f"{where}: give 'travel' (a sweep) or 'at' (one point), not both")
    grid = _travel_grid(e.get("travel", e.get("at")), drivers, where)
    unit = OUTPUT_UNITS.get(out, "%" if out.startswith("anti") else "")
    res = []
    for key in grid:
        x = key[0][1] if len(key) == 1 else (dict(key).get("wheel_centre_z", math.nan) if key else 0.0)
        res.append((Quantity(f"{out} @ {travel_label(key)}", [(key, out)], None, unit), float(x)))
    return res


# ----------------------------------------------------------------------------------------------- entry points
def load_problem(path: str | Path) -> DesignProblem:
    """Read and validate a design problem file. Raises ``DesignInputError`` (or ``HardpointError``) with a
    message naming the bad entry; never starts a solve."""
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise DesignInputError(f"{path}: cannot read the problem file: {exc}") from exc
    return problem_from_dict(doc, base_dir=path.parent, source=str(path))


def problem_from_dict(doc: Any, base_dir: str | Path = ".", source: str = "<dict>",
                      hardpoint_file: HardpointFile | None = None) -> DesignProblem:
    """Build a ``DesignProblem`` from a parsed YAML mapping (paths relative to ``base_dir``)."""
    if not isinstance(doc, Mapping):
        raise DesignInputError(f"{source}: the problem file is not a YAML mapping")
    if doc.get("schema") != SCHEMA:
        raise DesignInputError(f"{source}: schema must be '{SCHEMA}', got {doc.get('schema')!r}")
    base_dir = Path(base_dir)
    if hardpoint_file is None:
        if "hardpoints" not in doc:
            raise DesignInputError(f"{source}: 'hardpoints' (path to the hardpoint YAML) is missing")
        hardpoint_file = load_hardpoints(base_dir / str(doc["hardpoints"]))
    hf = hardpoint_file
    cid = doc.get("corner") or next((c for c, h in hf.corners.items() if h.side == "left"), next(iter(hf.corners)))
    if cid not in hf.corners:
        raise DesignInputError(f"{source}: corner '{cid}' not in {sorted(hf.corners)}")
    hp = hf.corners[cid]
    if hp.mirrored:
        raise DesignInputError(f"{source}: corner {cid} is the mirrored partner; design the typed (left) corner")
    rack = hp.topology.steering == "rack"
    drivers = tuple(doc["drivers"]) if doc.get("drivers") else (
        ("wheel_centre_z", "rack_travel") if rack else ("wheel_centre_z",))
    if "wheel_centre_z" not in drivers:
        raise DesignInputError(f"{source}: design problems need the wheel_centre_z driver")
    vehicle = {k: (v if k in LAYOUT_KEYS else float(v)) for k, v in (doc.get("vehicle") or {}).items()}
    for key in LAYOUT_KEYS:               # the brake / drive layout of the anti outputs: the problem, else the file
        if key not in vehicle and hf.vehicle.get(key) is not None:
            v = hf.vehicle[key]
            vehicle[key] = v.get("value") if isinstance(v, Mapping) and "value" in v else v
    for key, vk in (("wheelbase_mm", "wheelbase_mm"), ("cg_height_mm", "cg_height_mm")):
        if key not in vehicle:
            val = hf.vehicle_value(vk)
            if val is not None:
                vehicle[key] = float(val)
    variables = _variables(hp, doc.get("variables"))
    for ref in doc.get("fixed") or []:
        key = _point_key(hp, str(ref))
        if any(v.coord[0] == key for v in variables):
            raise DesignInputError(f"fixed: {ref} is also a design variable")
    outputs: dict[str, OutputFn] = dict(OUTPUTS)
    targets, specs = _targets(doc, hf, hp, drivers, vehicle, outputs, base_dir)
    ocons, gcons, assembly = _constraints(doc, hp, drivers, vehicle, outputs, rack, base_dir, hf.vehicle)
    opts = {"multistart": 0, "seed": 1, "method": "auto", "regularisation": "auto", "max_iter": 200}
    opts.update(doc.get("options") or {})
    return DesignProblem(name=str(doc.get("name", Path(source).stem)), path=source, hardpoint_file=hf, corner=hp,
                         drivers=drivers, variables=variables, targets=targets, output_constraints=ocons,
                         geometric_constraints=gcons, assembly=assembly, outputs=outputs, options=opts,
                         vehicle=vehicle, doc=dict(doc), target_specs=specs)


def _targets(doc: Mapping[str, Any], hf: HardpointFile, hp: CornerHardpoints, drivers: Sequence[str],
             vehicle: Mapping[str, float], outputs: dict[str, OutputFn], base_dir: Path
             ) -> tuple[list[Target], list[dict[str, Any]]]:
    entries = doc.get("targets") or []
    if not isinstance(entries, list) or not entries:
        raise DesignInputError("targets: give at least one target")
    out: list[Target] = []
    specs = []
    for n, e in enumerate(entries):
        where = f"targets[{n}]"
        if not isinstance(e, Mapping):
            raise DesignInputError(f"{where}: must be a mapping")
        qs = _quantities(e, outputs, vehicle, drivers, hf.axle, where)
        unit = qs[0][0].unit
        tol = float(e.get("tolerance", DEFAULT_TOLERANCE.get(unit, 1.0)))
        w = float(e.get("weight", 1.0))
        if not (tol > 0 and math.isfinite(tol)) or not (w >= 0 and math.isfinite(w)):
            raise DesignInputError(f"{where}: tolerance must be > 0 and weight >= 0")
        dup = sum(1 for ee in entries if isinstance(ee, Mapping) and ee.get("output") == e["output"]) > 1
        group = str(e.get("name") or (f"{e['output']} #{n}" if dup else e["output"]))
        vals = _target_values(e, qs, where, base_dir, hf, hp)
        specs.append({"group": group, "spec": dict(e), "values": vals})
        for (q, x), y in zip(qs, vals):
            out.append(Target(q, float(y), tol, w, group, x))
    return out, specs


def _target_values(e: Mapping[str, Any], qs: list[tuple[Quantity, float]], where: str, base_dir: Path,
                   hf: HardpointFile, hp: CornerHardpoints) -> list[float]:
    """Explicit 'value'/'values', 'hold' (the baseline's own values) or {reference: file} (another car's)."""
    def finite(xs: list[Any]) -> list[float]:
        # NaN marks a 'hold' value internally (filled from the baseline), so an explicit NaN or inf must be
        # rejected here, or it would silently become a 'hold' target
        try:
            out = [float(x) for x in xs]
        except (TypeError, ValueError) as exc:
            raise DesignInputError(f"{where}: target values must be numbers") from exc
        if not all(math.isfinite(x) for x in out):
            raise DesignInputError(f"{where}: target values must be finite numbers (use values: hold for the "
                                   "baseline's own values)")
        return out

    if "value" in e:
        return finite([e["value"]]) * len(qs)
    v = e.get("values", "hold")
    if isinstance(v, list):
        if len(v) != len(qs):
            raise DesignInputError(f"{where}: {len(v)} values for {len(qs)} travel points")
        return finite(v)
    if v == "hold":
        return [math.nan] * len(qs)         # filled from the baseline by the evaluator (DesignRun)
    if isinstance(v, Mapping) and "reference" in v:
        ref = load_hardpoints(base_dir / str(v["reference"]))
        cid = v.get("corner") or hp.corner_id
        if cid not in ref.corners:
            raise DesignInputError(f"{where}: reference corner '{cid}' not in {sorted(ref.corners)}")
        return _reference_values(ref.corners[cid], qs, where)
    raise DesignInputError(f"{where}: values must be a list, 'hold' or {{reference: file.yaml}}")


def _reference_values(ref: CornerHardpoints, qs: list[tuple[Quantity, float]], where: str) -> list[float]:
    from suspkin.design.evaluate import quantity_values

    vals, status = quantity_values(ref, [q for q, _ in qs])
    if not status.ok:
        raise DesignInputError(f"{where}: the reference car does not assemble at every target point ({status})")
    return [float(v) for v in vals]


def _clearance_constraints(e: Mapping[str, Any], hp: CornerHardpoints, drivers: Sequence[str],
                           outputs: dict[str, OutputFn], base_dir: Path, where: str) -> list[OutputConstraint]:
    """``min_clearance``: the signed clearance of each named pair (``suspkin.clearance``, mm) ≥ min at every travel
    point. The pair list and primitives come from an envelope file (``envelope:``, relative to the problem file;
    default: the built-in assumed envelope); ``min`` defaults to the envelope's required clearance of the pair."""
    from suspkin.clearance.check import clearance_output
    from suspkin.clearance.check import rim_error
    from suspkin.clearance.scene import EnvelopeError, auto_pairs, build_scene, load_envelope, resolve_rim
    from suspkin.model.corner import build_corner

    try:
        env = load_envelope(base_dir / str(e["envelope"]) if e.get("envelope") else None)
    except EnvelopeError as exc:
        raise DesignInputError(f"{where}: {exc}") from exc
    raw = e.get("pairs", [e["pair"]] if "pair" in e else None)
    if not isinstance(raw, list) or not raw:
        raise DesignInputError(f"{where}: min_clearance needs pair: 'a~b' or pairs: [...] (names as in the "
                               "clearance report)")
    names = ["~".join(map(str, p)) if isinstance(p, (list, tuple)) else str(p) for p in raw]
    m0 = build_corner(hp, tuple(drivers))
    env = resolve_rim(env, hp)                      # the car's own rim, or none (review parity F7)
    known = {p.name: p for p in auto_pairs(m0, build_scene(m0, m0.q0, env), env)}
    grid = _travel_grid(e.get("travel", e.get("at")), drivers, where)
    out = []
    for nm in names:
        if nm not in known and "rim" in nm.split("~") and env.rim_profile is None:
            raise DesignInputError(f"{where}: {rim_error(nm)}")
        if nm not in known:
            raise DesignInputError(f"{where}: pair '{nm}' is not checked by this envelope (known: {sorted(known)})")
        p = known[nm]
        lo = float(e["min"]) if e.get("min") is not None else env.required_for(nm, p.a, p.b)
        key = f"clearance:{nm}"
        outputs[key] = clearance_output(env, nm)
        for tk in grid:
            q = Quantity(f"clearance {nm} @ {travel_label(tk)}", [(tk, key)], None, "mm",
                         ramp=bool(e.get("ramp", False)))
            out.append(OutputConstraint(q, lo, None, float(e.get("scale", 1.0)), str(e.get("name", q.name))))
    return out


def _constraints(doc: Mapping[str, Any], hp: CornerHardpoints, drivers: Sequence[str],
                 vehicle: Mapping[str, float], outputs: dict[str, OutputFn], rack: bool, base_dir: Path = Path("."),
                 hp_vehicle: Mapping[str, Any] | None = None
                 ) -> tuple[list[OutputConstraint], list[GeometricConstraint], list[TravelKey]]:
    ocons: list[OutputConstraint] = []
    gcons: list[GeometricConstraint] = []
    assembly: list[TravelKey] = []
    for n, e in enumerate(doc.get("constraints") or []):
        where = f"constraints[{n}]"
        if not isinstance(e, Mapping) or "type" not in e:
            raise DesignInputError(f"{where}: must be a mapping with a 'type'")
        t = e["type"]
        lo = None if e.get("min") is None else float(e["min"])
        hi = None if e.get("max") is None else float(e["max"])
        if t in ("link_length", "min_distance", "distance"):
            pts = e.get("points")
            if not isinstance(pts, list) or len(pts) != 2:
                raise DesignInputError(f"{where}: points: [A, B]")
            a, b = (_point_key(hp, str(p)) for p in pts)
            if t == "min_distance" and lo is None:
                raise DesignInputError(f"{where}: min_distance needs min")
            if lo is None and hi is None:
                raise DesignInputError(f"{where}: give min and/or max (mm)")
            gcons.append(GeometricConstraint((a, b), lo, hi, float(e.get("scale", 1.0)),
                                             str(e.get("name", f"{t} {a}-{b}"))))
        elif t == "toggle":
            if not rack:
                raise DesignInputError(f"{where}: toggle needs a corner with a rack")
            s = float(e.get("rack", 30.0))
            measure = str(e.get("measure", "kingpin"))
            if measure not in TOGGLE_MEASURES:
                raise DesignInputError(f"{where}: measure must be one of {sorted(TOGGLE_MEASURES)}")
            out_name = TOGGLE_MEASURES[measure]
            try:
                crit = transmission_config(doc.get("options") if isinstance(doc.get("options"), Mapping) else None,
                                           hp_vehicle).critical_deg
            except ValueError as exc:
                raise DesignInputError(f"{where}: {exc}") from exc
            lim = float(e.get("min_angle_deg", crit))
            base = {} if e.get("heave") is None else {"wheel_centre_z": float(e["heave"])}
            for r in (s, -s):
                key = travel_key({**base, "rack_travel": r})
                q = Quantity(f"{out_name} @ {travel_label(key)}", [(key, out_name)],
                             None, "deg", ramp=bool(e.get("ramp", True)))
                ocons.append(OutputConstraint(q, lim, None, float(e.get("scale", 1.0)),
                                              str(e.get("name", f"toggle margin @ rack {r:+g}"))))
        elif t in ("output", "motion_ratio"):
            ee = dict(e)
            if t == "motion_ratio":
                ee["output"] = "motion_ratio"
            if lo is None and hi is None:
                raise DesignInputError(f"{where}: give min and/or max")
            for q, _ in _quantities(ee, outputs, vehicle, drivers, None, where):
                q.ramp = bool(e.get("ramp", False))
                sc = float(e.get("scale", DEFAULT_SCALE.get(q.unit, 1.0)))
                ocons.append(OutputConstraint(q, lo, hi, sc, str(e.get("name", q.name))))
        elif t == "assembly":
            assembly += _travel_grid(e.get("travel"), drivers, where)
        elif t == "min_clearance":
            ocons += _clearance_constraints(e, hp, drivers, outputs, base_dir, where)
        else:
            raise DesignInputError(f"{where}: unknown constraint type '{t}' (link_length, min_distance, distance, "
                                   "toggle, output, motion_ratio, assembly, min_clearance)")
    return ocons, gcons, assembly
