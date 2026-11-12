"""Design from targets for the axle topologies (parity 2, TOPOLOGIES gap 4; s08 on the axle's own outputs): move axle
points within boxes so that axle outputs (``topology.axle.AXLE_UNITS``: roll centre, roll steer, bump steer, camber,
anti %, spring motion ratio, ...) meet targets over heave × roll poses, with optional minimum clearances
(``clearance.axle``).

Problem file: the corner design schema ``suspkin.design/1`` with ``hardpoints`` an axle file (``suspkin.axle/1``)::

    schema: suspkin.design/1
    hardpoints: solid_axle.yaml
    variables: {P3: {z: [-60, 60]}, P7: {z: [-60, 60]}}      # mm from the baseline, the file's reference frame
    targets:
      - {output: roll_centre_z_mm, travel: {heave: [0.0], roll: [0.0]}, value: 380.0, tolerance: 1.0}
      - {output: roll_steer_deg_per_deg, travel: {heave: [-20, 0, 20]}, values: hold, tolerance: 0.01}
    constraints:
      - {type: min_clearance, pair: axle_tube~panhard_panhard, min: 20.0, travel: {heave: [-30, 30]}}
    options: {max_iter: 100}

``values: hold`` keeps the baseline values; ``value`` one value for every pose; ``values`` one per pose. A pose is a
(heave mm, roll deg) pair: the product of the ``heave`` and ``roll`` lists (default [0]). In a ``symmetric: true`` axle
file a variable on a ``*_L`` point moves its ``*_R`` partner mirrored (the file stays symmetric); give ``symmetric:
false`` in the problem to move one side only. Residuals (output − target)/tolerance are minimised by the s08 local
solver (``design.engine.local_solve``, least squares in the box with the clearance inequalities); the Jacobian is a
central difference of re-built, re-solved axles (h = 1e-3 mm). A pose that does not assemble makes the point
infeasible (the engine backs off).
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml

from suspkin.design.engine import DesignStatus, FunctionProblem, local_solve
from suspkin.design.problem import DesignInputError

H_FD = 1e-3


@dataclass
class AxleVariable:
    point: str
    axis: int
    base: float
    lo: float
    hi: float
    partner: str | None = None

    @property
    def label(self) -> str:
        return f"{self.point}.{'xyz'[self.axis]}"


@dataclass
class AxleTarget:
    output: str
    poses: list[tuple[float, float]]
    values: list[float]
    tolerance: float


@dataclass
class AxleClearance:
    pair: str
    minimum: float
    poses: list[tuple[float, float]]


@dataclass
class AxleDesignProblem:
    """A parsed axle design problem (module docstring)."""

    name: str
    axle: Any                                  # topology.axle.AxleHardpoints (reference frame)
    variables: list[AxleVariable]
    targets: list[AxleTarget]
    clearances: list[AxleClearance] = field(default_factory=list)
    envelope: Any = None
    options: dict[str, Any] = field(default_factory=dict)
    source: str = ""


@dataclass
class AxleDesignResult:
    """The design: status, message, variable moves (mm), target values before and after, the final axle."""

    status: DesignStatus
    message: str
    moves: dict[str, tuple[float, float]]
    before: dict[str, list[float]]
    after: dict[str, list[float]]
    clearance: dict[str, tuple[float, float]]
    axle: Any
    warnings: list[str] = field(default_factory=list)

    def write_hardpoints(self, path: str | Path) -> Path:
        """The designed axle as a ``suspkin.axle/1`` file (ISO 8855 reference frame, mm, both sides explicit)."""
        p = Path(path)
        a = self.axle
        doc = {"schema": "suspkin.axle/1", "name": f"{a.name} (designed)", "axle": a.axle,
               "conventions": {"frame": "ISO8855", "units": "mm", "origin": "the input file's reference frame"},
               "symmetric": False, "topology": a.topology,
               "points": {k: [round(float(x), 9) for x in v] for k, v in a.points.items()},
               "wheel": {"loaded_radius": a.loaded_radius, **dict(getattr(a, "wheel_spec", {}) or {})},
               "vehicle": dict(a.vehicle)}
        p.write_text(yaml.safe_dump(doc, sort_keys=False, default_flow_style=None), encoding="utf-8")
        return p

    def to_markdown(self) -> str:
        L = [f"# Axle design: {self.axle.name}", "", f"{self.status.value}: {self.message}", "",
             "| variable | baseline (mm) | designed (mm) | move (mm) |", "|---|---|---|---|"]
        for k, (b, d) in self.moves.items():
            L.append(f"| {k} | {b:.3f} | {d:.3f} | {d - b:+.3f} |")
        L += ["", "| target output | before | after |", "|---|---|---|"]
        for k in self.before:
            L.append(f"| {k} | {', '.join(f'{v:.4g}' for v in self.before[k])} | "
                     f"{', '.join(f'{v:.4g}' for v in self.after[k])} |")
        if self.clearance:
            L += ["", "| clearance pair | min before (mm) | min after (mm) |", "|---|---|---|"]
            for k, (b, a) in self.clearance.items():
                L.append(f"| {k} | {b:.2f} | {a:.2f} |")
        L += [""] + [f"- warning: {w}" for w in self.warnings]
        return "\n".join(L) + "\n"


def _poses(spec: Any, where: str) -> list[tuple[float, float]]:
    spec = dict(spec or {})
    bad = set(spec) - {"heave", "roll"}
    if bad:
        raise DesignInputError(f"{where}: travel keys must be heave (mm) and roll (deg), got {sorted(bad)}")

    def vals(v: Any) -> list[float]:
        v = [0.0] if v is None else (v if isinstance(v, (list, tuple)) else [v])
        try:
            return [float(x) for x in v]
        except (TypeError, ValueError):
            raise DesignInputError(f"{where}: travel values must be numbers") from None
    return list(itertools.product(vals(spec.get("heave")), vals(spec.get("roll"))))


def axle_problem_from_dict(doc: Mapping[str, Any], base_dir: str | Path = ".", source: str = "<dict>"
                           ) -> AxleDesignProblem:
    """Parse an axle design problem (module docstring). Raises ``DesignInputError`` naming the key."""
    from suspkin.topology.axle import AXLE_UNITS, AxleError, load_axle
    base = Path(base_dir)
    path = base / str(doc.get("hardpoints", ""))
    try:
        ah = load_axle(path)
    except AxleError as exc:
        raise DesignInputError(f"{source}: hardpoints: {exc}") from None
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    sym = bool(doc.get("symmetric", raw.get("symmetric", False)))
    spec = doc.get("variables")
    if not isinstance(spec, Mapping) or not spec:
        raise DesignInputError(f"{source}: variables: give at least one free coordinate, e.g. {{P3: {{z: [-10, 10]}}}}")
    variables: list[AxleVariable] = []
    for ref, axes in spec.items():
        ref = str(ref)
        if ref not in ah.points:
            raise DesignInputError(f"{source}: variables: {ref} is not a point of the axle (points: "
                                   f"{sorted(raw.get('points', {}))})")
        if not isinstance(axes, Mapping):
            raise DesignInputError(f"{source}: variables.{ref}: give axes, e.g. {{z: [-10, 10]}}")
        partner = None
        if sym and ref.endswith(("_L", "_R")):
            partner = ref[:-2] + ("_R" if ref.endswith("_L") else "_L")
        for ax, box in axes.items():
            if ax not in ("x", "y", "z"):
                raise DesignInputError(f"{source}: variables.{ref}: axis '{ax}' must be x, y or z")
            if not (isinstance(box, (list, tuple)) and len(box) == 2):
                raise DesignInputError(f"{source}: variables.{ref}.{ax}: give [dlo, dhi] (mm from the baseline)")
            i = "xyz".index(ax)
            b = float(ah.points[ref][i])
            lo, hi = b + float(box[0]), b + float(box[1])
            if not hi > lo:
                raise DesignInputError(f"{source}: variables.{ref}.{ax}: lo < hi needed")
            variables.append(AxleVariable(ref, i, b, lo, hi, partner))
    targets: list[AxleTarget] = []
    for n, e in enumerate(doc.get("targets") or []):
        where = f"{source}: targets[{n}]"
        out = str(e.get("output", ""))
        if out not in AXLE_UNITS:
            raise DesignInputError(f"{where}: output '{out}' is not an axle output (known: {sorted(AXLE_UNITS)})")
        poses = _poses(e.get("travel"), where)
        tol = float(e.get("tolerance", 1.0))
        if not tol > 0:
            raise DesignInputError(f"{where}: tolerance must be > 0")
        if e.get("values") == "hold":
            vals = [math.nan] * len(poses)                 # filled from the baseline
        elif "value" in e:
            vals = [float(e["value"])] * len(poses)
        elif isinstance(e.get("values"), (list, tuple)) and len(e["values"]) == len(poses):
            vals = [float(v) for v in e["values"]]
        else:
            raise DesignInputError(f"{where}: give value, values (one per pose: {len(poses)}) or values: hold")
        targets.append(AxleTarget(out, poses, vals, tol))
    if not targets:
        raise DesignInputError(f"{source}: targets: give at least one axle output target")
    clear: list[AxleClearance] = []
    env = None
    for n, c in enumerate(doc.get("constraints") or []):
        where = f"{source}: constraints[{n}]"
        if c.get("type") != "min_clearance":
            raise DesignInputError(f"{where}: axle design constraints: type min_clearance only")
        from suspkin.clearance.scene import load_envelope
        env = load_envelope(base / str(c["envelope"]) if c.get("envelope") else None)
        clear.append(AxleClearance(str(c.get("pair", "")), float(c.get("min", 0.0)), _poses(c.get("travel"), where)))
    prob = AxleDesignProblem(str(doc.get("name", Path(source).stem)), ah, variables, targets, clear, env,
                             dict(doc.get("options") or {}), source)
    if clear:                                           # the pairs exist in this axle's scene (or a named error)
        from suspkin.clearance.axle import axle_pair_distances, axle_pairs, axle_scene
        from suspkin.clearance.scene import resolve_rim
        from suspkin.topology.axle import build_axle
        m = build_axle(ah)
        e = resolve_rim(env, ah)
        known = {p.name for p in axle_pairs(m, axle_scene(m, m.q0, e), e)}
        for c in clear:
            if c.pair not in known:
                if "rim" in c.pair:
                    from suspkin.clearance.check import rim_error
                    raise DesignInputError(f"{source}: {rim_error(c.pair)}")
                raise DesignInputError(f"{source}: pair '{c.pair}' is not in the axle's scene (known: {sorted(known)})")
        _ = axle_pair_distances
    return prob


def load_axle_problem(path: str | Path) -> AxleDesignProblem:
    p = Path(path)
    return axle_problem_from_dict(yaml.safe_load(p.read_text(encoding="utf-8")), p.parent, str(p))


def is_axle_problem(doc: Mapping[str, Any], base_dir: str | Path) -> bool:
    """True when a design problem's ``hardpoints`` is an axle file."""
    from suspkin.vehicle.model import is_axle_file
    return "hardpoints" in doc and is_axle_file(Path(base_dir) / str(doc["hardpoints"]))


def _axle_at(prob: AxleDesignProblem, x: np.ndarray) -> Any:
    pts = {k: v.copy() for k, v in prob.axle.points.items()}
    for v, xv in zip(prob.variables, x):
        pts[v.point][v.axis] = xv
        if v.partner is not None and v.partner in pts:
            pts[v.partner][v.axis] = -xv if v.axis == 1 else xv
    return replace(prob.axle, points=pts)


def _evaluate(prob: AxleDesignProblem, x: np.ndarray) -> tuple[dict[str, list[float]], dict[str, float]] | None:
    """Target outputs per target (one per pose) and minimum clearance per constraint; None if a pose fails."""
    from suspkin.topology.axle import AxleError, axle_outputs, build_axle, solve_axle
    try:
        m = build_axle(_axle_at(prob, x))
    except (AxleError, ValueError, np.linalg.LinAlgError):
        return None
    cache: dict[tuple[float, float], Any] = {}

    def pose(h: float, r: float) -> Any:
        if (h, r) not in cache:
            p = solve_axle(m, None, h, r)
            cache[(h, r)] = p if p.ok else None
        return cache[(h, r)]
    outs: dict[str, list[float]] = {}
    for k, t in enumerate(prob.targets):
        vals = []
        for h, r in t.poses:
            p = pose(h, r)
            if p is None:
                return None
            vals.append(float(axle_outputs(p)[t.output]))
        outs[f"{k}:{t.output}"] = vals
    cl: dict[str, float] = {}
    if prob.clearances:
        from suspkin.clearance.axle import axle_pair_distances
        from suspkin.clearance.scene import resolve_rim
        env = resolve_rim(prob.envelope, prob.axle)
        for k, c in enumerate(prob.clearances):
            dmin = math.inf
            for h, r in c.poses:
                p = pose(h, r)
                if p is None:
                    return None
                dmin = min(dmin, axle_pair_distances(m, p.q, env)[c.pair][0])
            cl[f"{k}:{c.pair}"] = dmin
    return outs, cl


def run_axle_design(prob: AxleDesignProblem | str | Path) -> AxleDesignResult:
    """Solve the axle design problem (module docstring). Never raises on an assembly failure."""
    if not isinstance(prob, AxleDesignProblem):
        prob = load_axle_problem(prob)
    x0 = np.array([v.base for v in prob.variables])
    lo = np.array([v.lo for v in prob.variables])
    hi = np.array([v.hi for v in prob.variables])
    scale = np.maximum(hi - lo, 1e-9)
    ev0 = _evaluate(prob, x0)
    if ev0 is None:
        return AxleDesignResult(DesignStatus.START_NOT_ASSEMBLED, "the baseline axle does not assemble at the target "
                                "poses", {}, {}, {}, {}, prob.axle)
    for k, t in enumerate(prob.targets):                 # values: hold -> the baseline
        base = ev0[0][f"{k}:{t.output}"]
        t.values = [b if math.isnan(v) else v for v, b in zip(t.values, base)]
    cache: dict[bytes, Any] = {}

    def ev(z: np.ndarray) -> Any:
        key = np.round(z, 14).tobytes()
        if key not in cache:
            cache[key] = _evaluate(prob, lo + z * scale)
        return cache[key]

    def res(z: np.ndarray) -> np.ndarray:
        e = ev(z)
        if e is None:
            return np.full(sum(len(t.poses) for t in prob.targets), 1e6)
        return np.concatenate([(np.array(e[0][f"{k}:{t.output}"]) - np.array(t.values)) / t.tolerance
                               for k, t in enumerate(prob.targets)])

    def ineq(z: np.ndarray) -> np.ndarray:
        e = ev(z)
        if e is None:
            return np.full(len(prob.clearances), -1e3)
        return np.array([e[1][f"{k}:{c.pair}"] - c.minimum for k, c in enumerate(prob.clearances)])

    def fd(f: Any) -> Any:
        def J(z: np.ndarray) -> np.ndarray:
            cols = []
            for i in range(len(z)):
                h = H_FD / scale[i]
                zp, zm = z.copy(), z.copy()
                zp[i] += h
                zm[i] -= h
                cols.append((f(zp) - f(zm)) / (2 * h))
            return np.column_stack(cols) if cols else np.zeros((len(f(z)), 0))
        return J
    kw: dict[str, Any] = {"residuals": res, "jacobian": fd(res), "lb": np.zeros(len(x0)), "ub": np.ones(len(x0)),
                          "var_names": [v.label for v in prob.variables]}
    if prob.clearances:
        kw.update(ineq=ineq, ineq_jac=fd(ineq))
    P = FunctionProblem(len(x0), **kw)
    P.ok = lambda z: ev(z) is not None                    # type: ignore[method-assign]
    z0 = (x0 - lo) / scale
    r = local_solve(P, z0, max_iter=int(prob.options.get("max_iter", 100)), second_order=False)
    x = lo + r.z * scale
    e1 = ev(r.z)
    before = {k: list(v) for k, v in ev0[0].items()}
    after = {k: list(v) for k, v in (e1[0].items() if e1 else {})}
    met = e1 is not None and all(abs(a - tv) <= t.tolerance * (1 + 1e-6) for k, t in enumerate(prob.targets)
                                 for a, tv in zip(e1[0][f"{k}:{t.output}"], t.values))
    warn = [] if met else ["not every target is met within its tolerance (see after vs the target values)"]
    clear = {k: (ev0[1][k], e1[1][k]) for k in ev0[1]} if e1 else {}
    return AxleDesignResult(r.status, r.message, {v.label: (v.base, float(xv)) for v, xv in zip(prob.variables, x)},
                            before, after, clear, _axle_at(prob, x), warn)


__all__ = ["AxleDesignProblem", "AxleDesignResult", "axle_problem_from_dict", "is_axle_problem", "load_axle_problem",
           "run_axle_design"]
