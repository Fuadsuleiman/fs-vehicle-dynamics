"""Tolerance stack-up of hardpoint coordinates (s07 "First-order tolerance stack-up", "Which dimensions need
accurate measurement"; s11 "Results Uncertainty": drawing tolerances are epistemic intervals).

Each hardpoint coordinate b_k has a tolerance ±t_k (a default, process classes, per-point and per-axis
overrides). Following s11 (Oberkampf & Roy p.99, p.136–137), a ± drawing tolerance is an **interval with no
likelihood attached**, so the primary result is the first-order worst-case interval

    δy_i ∈ [−W_i, +W_i],   W_i = Σ_k |S_ik| t_k,     S = dy/db exact (s07 implicit differentiation),

at every output and travel point. The RSS value √(Σ (S_ik t_k)²) is reported beside it, labelled: it is the
±3σ band only if each error were independent with σ = t/3 (s07), which needs measured scatter (s11). Shares of
the worst-case band, |S_ik| t_k / W_i, rank the points (s07 "Which dimensions need accurate measurement").

Parameter set: the s07 **design** set — a coordinate error moves the point at design ride height and the links
take the lengths that the moved point implies. Static toe and camber are therefore unchanged (WC carries SP), the
alignment adjusters' job (s07 "Adjusters" default); what the tolerances change is the motion over travel.

Monte Carlo check (s07 steps 1–3): parameter sets sampled inside the box (uniform sampling is used only as a way
to explore the interval, not as a probability claim), each solved exactly, warm-started from nominal. The check
compares the sample spread with the linear prediction under the same sampling, the observed range with the
linear interval, and evaluates the exact model at the two linear worst-case vertices b⁰ ± sign(S_i)·t. An output
is flagged ``second_order`` when the exact vertex values or any sample depart from the linear prediction by more
than ``NONLINEAR_FLAG`` of the half-width W_i.

Inverse use: for allowed output bands B_i (half-widths), per-point tolerances t_p (one value for x, y, z of a
point) with Σ_p A_ip t_p ≤ B_i, A_ip = Σ_c |S_i,(p,c)|, by (1) one common scale of the given tolerances and (2) a
balanced allocation that maximises Σ log t_p within [t_min, t_max] (cost of a tolerance ∝ −log t).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml
from numpy.typing import NDArray
from scipy.optimize import minimize

from suspkin.design.evaluate import solve_probes
from suspkin.design.problem import DesignInputError, TravelKey, _point_key, _travel_grid, sheet_id, travel_label
from suspkin.model.corner import build_corner
from suspkin.model.hardpoints import CornerHardpoints, load_hardpoints
from suspkin.sensitivity.hardpoints import (CARRY, OUTPUT_UNITS, OUTPUTS, Coord, coord_label,
                                            sensitivities_at_poses, with_coordinates)
from suspkin.status import Status

Arr = NDArray[np.float64]
SCHEMA = "suspkin.tolerance/1"
#: Deviation from the linear prediction, as a fraction of the worst-case half-width, that flags an output.
NONLINEAR_FLAG = 0.05
#: Points never toleranced by default: construction points (SP follows WC, CP is computed).
DEFAULT_EXCLUDE = ("SP", "CP")
DEFAULT_OUTPUTS = ("toe_deg", "camber_deg", "half_track_change_mm", "bump_steer_deg_per_m",
                   "bump_camber_deg_per_m", "krc_height_mm", "motion_ratio")


@dataclass
class AllowedBand:
    """Allowed half-width ``band`` of ``output`` at the travel points (inverse use)."""

    output: str
    travel: list[TravelKey]
    band: float


@dataclass
class ToleranceSpec:
    """Tolerances (mm, ±, reference-frame axes), outputs and travel points of a stack-up."""

    coords: list[Coord]
    t: Arr
    outputs: list[str]
    travel: list[TravelKey]
    point_class: dict[str, str] = field(default_factory=dict)
    allowed: list[AllowedBand] = field(default_factory=list)
    mc_n: int = 2000
    mc_seed: int = 1
    t_min: float = 0.05
    t_max: float = 2.0
    assumptions: list[str] = field(default_factory=list)
    default: float = 1.0
    classes: dict[str, float] = field(default_factory=dict)

    @property
    def labels(self) -> list[str]:
        return [coord_label(c) for c in self.coords]

    @property
    def points(self) -> list[str]:
        out: list[str] = []
        for k, _ in self.coords:
            if k not in out:
                out.append(k)
        return out


def _tol_value(v: Any, classes: Mapping[str, float], where: str) -> float:
    if isinstance(v, str):
        if v not in classes:
            raise DesignInputError(f"{where}: class '{v}' is not in classes {sorted(classes)}")
        return float(classes[v])
    x = float(v)
    if not (x > 0 and math.isfinite(x)):
        raise DesignInputError(f"{where}: a tolerance must be a positive number (mm)")
    return x


def tolerance_spec(doc: Mapping[str, Any], hp: CornerHardpoints, drivers: Sequence[str]) -> ToleranceSpec:
    """Build a ``ToleranceSpec`` from a parsed ``suspkin.tolerance/1`` mapping (see module doc)."""
    return _spec_from(doc, list(hp.points), lambda ref: _point_key(hp, ref), OUTPUTS, DEFAULT_OUTPUTS,
                      DEFAULT_EXCLUDE, drivers, {"wheel_centre_z": [-25.0, 0.0, 25.0]})


def _spec_from(doc: Mapping[str, Any], points: Sequence[str], key_of: Any, known: Mapping[str, Any],
               default_outputs: Sequence[str], default_exclude: Sequence[str], drivers: Sequence[str],
               default_travel: Any) -> ToleranceSpec:
    """The ``suspkin.tolerance/1`` parser shared by corner and axle files (``points`` the toleranced point names,
    ``key_of`` a reference → point name, ``known`` the output names)."""
    if not isinstance(doc, Mapping) or doc.get("schema") != SCHEMA:
        raise DesignInputError(f"tolerance file: schema must be '{SCHEMA}'")
    classes = {str(k): _tol_value(v, {}, f"classes.{k}") for k, v in (doc.get("classes") or {}).items()}
    default = _tol_value(doc.get("default", 1.0), classes, "default")
    exclude = {key_of(str(p)) for p in doc.get("exclude", [])} | set(default_exclude)
    per: dict[str, Any] = {}
    pclass: dict[str, str] = {}
    for ref, v in (doc.get("points") or {}).items():
        key = key_of(str(ref))
        per[key] = v
        if isinstance(v, str):
            pclass[key] = v
    coords: list[Coord] = []
    t: list[float] = []
    for key in points:
        if key in exclude:
            continue
        v = per.get(key, default)
        for i, ax in enumerate("xyz"):
            if isinstance(v, Mapping):
                ti = _tol_value(v.get(ax, v.get("all", default)), classes, f"points.{key}.{ax}")
            else:
                ti = _tol_value(v, classes, f"points.{key}")
            coords.append((key, i))
            t.append(ti)
    outs = list(doc.get("outputs") or default_outputs)
    for o in outs:
        if o not in known:
            raise DesignInputError(f"outputs: unknown output '{o}' (known: {sorted(known)})")
    travel = _travel_grid(doc.get("travel", default_travel), drivers, "travel")
    allowed = []
    for n, e in enumerate(doc.get("allowed") or []):
        if e.get("output") not in known:
            raise DesignInputError(f"allowed[{n}]: unknown output {e.get('output')!r}")
        band = float(e["band"])
        if not band > 0:
            raise DesignInputError(f"allowed[{n}]: band must be > 0")
        allowed.append(AllowedBand(str(e["output"]), _travel_grid(e.get("travel"), drivers, f"allowed[{n}]"), band))
    mc = doc.get("monte_carlo") or {}
    al = doc.get("allocation") or {}
    t_lo, t_hi = float(al.get("min", 0.05)), float(al.get("max", 2.0))
    if not (0.0 < t_lo <= t_hi and math.isfinite(t_hi)):
        raise DesignInputError("allocation: need 0 < min <= max (mm, finite)")
    if int(mc.get("n", 2000)) < 0:
        raise DesignInputError("monte_carlo: n must be >= 0 (0 skips the check)")
    return ToleranceSpec(coords, np.array(t), outs, travel, pclass, allowed, int(mc.get("n", 2000)),
                         int(mc.get("seed", 1)), t_lo, t_hi,
                         [str(a) for a in doc.get("assumptions") or []], default, classes)


def load_tolerances(path: str | Path, hp: CornerHardpoints, drivers: Sequence[str]) -> ToleranceSpec:
    """Read a tolerance YAML file for a corner."""
    try:
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise DesignInputError(f"{path}: cannot read the tolerance file: {exc}") from exc
    return tolerance_spec(doc, hp, drivers)


@dataclass
class StackUp:
    """First-order stack-up. Arrays are indexed [output, travel point(, coordinate)]; units of each output
    (``OUTPUT_UNITS``) per mm for S. ``status[j]`` is the solve status at travel point j."""

    hp: CornerHardpoints
    spec: ToleranceSpec
    drivers: tuple[str, ...]
    nominal: Arr
    S: Arr
    status: list[Status]
    cond: list[float]

    @property
    def worst_case(self) -> Arr:
        """W = Σ_k |S_ik| t_k: half-width of the first-order interval (s07/s11)."""
        return np.abs(self.S) @ self.spec.t

    @property
    def rss(self) -> Arr:
        """√Σ (S_ik t_k)²: ±3σ band if errors were independent with σ = t/3 (needs measured scatter, s11)."""
        return np.sqrt(((self.S * self.spec.t) ** 2).sum(axis=-1))

    def point_matrix(self) -> tuple[list[str], Arr]:
        """(points, A) with A[i, j, p] = Σ_c |S_ij,(p,c)| (output per mm of a per-point tolerance)."""
        pts = self.spec.points
        A = np.zeros(self.S.shape[:2] + (len(pts),))
        for k, (key, _) in enumerate(self.spec.coords):
            A[:, :, pts.index(key)] += np.abs(self.S[:, :, k])
        return pts, A

    def shares(self, output: str, j: int) -> list[tuple[str, float, float, str]]:
        """Points ranked by share of the worst-case band of ``output`` at travel j: (point, share, contribution in
        output units, dominant axis)."""
        i = self.spec.outputs.index(output)
        c = np.abs(self.S[i, j]) * self.spec.t
        W = c.sum()
        by: dict[str, list[float]] = {}
        for k, (key, ax) in enumerate(self.spec.coords):
            by.setdefault(key, [0.0, 0.0, 0.0])[ax] = c[k]
        rows = [(p, sum(v) / W if W > 0 else 0.0, sum(v), "xyz"[int(np.argmax(v))]) for p, v in by.items()]
        return sorted(rows, key=lambda r: -r[1])

    def widest(self, output: str) -> int:
        """Travel index where the worst-case band of ``output`` is widest."""
        i = self.spec.outputs.index(output)
        w = np.where(np.isfinite(self.worst_case[i]), self.worst_case[i], -1.0)
        return int(np.argmax(w))


def stack_up(hp: CornerHardpoints, spec: ToleranceSpec, drivers: Sequence[str] | None = None) -> StackUp:
    """Nominal outputs and exact sensitivities at every travel point (never raises on a solve failure: the
    failed travel points carry their status and NaN)."""
    model = build_corner(hp, drivers)
    keys = spec.travel
    with np.errstate(all="ignore"):
        poses, st, _ = solve_probes(model, keys)
    fns = [OUTPUTS[o] for o in spec.outputs]
    status = [poses[k].status if k in poses else st for k in keys]
    ok = [k for k in keys if k in poses and poses[k].ok]
    mats = sensitivities_at_poses(model, [poses[k] for k in ok], [fns] * len(ok), spec.coords)
    no, nt, nc = len(fns), len(keys), len(spec.coords)
    nominal, S = np.full((no, nt), np.nan), np.full((no, nt, nc), np.nan)
    for k, m in zip(ok, mats):
        j = keys.index(k)
        ps = poses[k]
        nominal[:, j] = [f(model, ps.q, ps.p) for f in fns]
        S[:, j, :] = m
    cond = [poses[k].cond_scaled if k in poses else math.nan for k in keys]
    return StackUp(hp, spec, tuple(model.drivers), nominal, S, status, cond)


@dataclass
class MonteCarlo:
    """Monte Carlo check of the linearisation inside the tolerance box."""

    n: int
    n_failed: int
    values: Arr                 # (n, outputs, travel) exact outputs, NaN for failed samples
    linear: Arr                 # (n, outputs, travel) nominal + S δb
    vertex_hi: Arr              # exact output at b⁰ + sign(S)t      (outputs, travel)
    vertex_lo: Arr              # exact output at b⁰ − sign(S)t
    stack: StackUp

    def _d(self) -> Arr:
        return self.values - self.stack.nominal[None]

    @property
    def sample_std(self) -> Arr:
        return np.nanstd(self.values, axis=0, ddof=1)

    @property
    def linear_std(self) -> Arr:
        """σ of the linear model under the same (uniform) sampling: √Σ S² t²/3."""
        return np.sqrt(((self.stack.S * self.stack.spec.t) ** 2).sum(axis=-1) / 3.0)

    @property
    def mean_shift(self) -> Arr:
        return np.nanmean(self._d(), axis=0)

    @property
    def observed_range(self) -> tuple[Arr, Arr]:
        d = self._d()
        return np.nanmin(d, axis=0), np.nanmax(d, axis=0)

    @property
    def max_nonlinear(self) -> Arr:
        """max over samples and the two vertices of |exact − linear| (output units)."""
        s = np.nanmax(np.abs(self.values - self.linear), axis=0)
        W = self.stack.worst_case
        v = np.maximum(np.abs(self.vertex_hi - (self.stack.nominal + W)),
                       np.abs(self.vertex_lo - (self.stack.nominal - W)))
        return np.fmax(s, v)

    @property
    def nonlinearity_ratio(self) -> Arr:
        """max |exact − linear| / W; 0 where the band is zero by construction (W below 1e-8 of the output's
        size, e.g. static toe and camber, which the design set holds fixed)."""
        W = self.stack.worst_case
        zero = W <= 1e-8 * np.maximum(1.0, np.abs(self.stack.nominal))
        with np.errstate(divide="ignore", invalid="ignore"):
            return np.where(zero, 0.0, self.max_nonlinear / np.where(zero, 1.0, W))

    @property
    def mean_standard_error(self) -> Arr:
        """Standard error of the sample mean, σ/√N."""
        return self.sample_std / math.sqrt(max(self.n - self.n_failed, 1))

    @property
    def second_order(self) -> Arr:
        """True where the second-order effect matters: the exact model departs from the linear one by more than
        NONLINEAR_FLAG of W (samples or vertices), or the sample mean shifts from nominal by more than 0.1 σ_lin
        and more than 3 standard errors (s07 step 3: "a mean shift comparable with σ")."""
        shift = (np.abs(self.mean_shift) > 0.1 * self.linear_std) & \
            (np.abs(self.mean_shift) > 3.0 * self.mean_standard_error)
        return (self.nonlinearity_ratio > NONLINEAR_FLAG) | shift

    @property
    def std_standard_error(self) -> Arr:
        """Standard error of a sample σ, about σ/√(2N) (s07 step 3)."""
        return self.sample_std / math.sqrt(2.0 * max(self.n - self.n_failed, 1))


def _solve_outputs(hp: CornerHardpoints, drivers: Sequence[str], keys: list[TravelKey], fns, warm):  # noqa: ANN001
    model = build_corner(hp, drivers)
    with np.errstate(all="ignore"):
        poses, st, _ = solve_probes(model, keys, warm)
    if not st.ok:
        return None
    return np.array([[f(model, poses[k].q, poses[k].p) for k in keys] for f in fns])


def monte_carlo(stack: StackUp, n: int | None = None, seed: int | None = None, progress: Any = None) -> MonteCarlo:
    """s07 Monte Carlo check: ``n`` box samples solved exactly (warm-started from nominal), plus the two
    worst-case vertices per output and travel point. Failed assemblies are counted, never raised.
    ``progress(i, n, label)`` (optional) is called once per sample; an exception it raises propagates."""
    spec = stack.spec
    n = spec.mc_n if n is None else int(n)
    rng = np.random.default_rng(spec.mc_seed if seed is None else seed)
    hp, keys = stack.hp, spec.travel
    fns = [OUTPUTS[o] for o in spec.outputs]
    model = build_corner(hp, stack.drivers)
    with np.errstate(all="ignore"):
        poses, _, _ = solve_probes(model, keys)
    warm = {k: p.q for k, p in poses.items()}
    vals = np.full((n,) + stack.nominal.shape, np.nan)
    lin = np.full_like(vals, np.nan)
    failed = 0
    for s in range(n):
        if progress is not None:
            progress(s, n, f"sample {s}")
        db = rng.uniform(-1.0, 1.0, len(spec.t)) * spec.t
        y = _solve_outputs(with_coordinates(hp, dict(zip(spec.coords, db)), CARRY), stack.drivers, keys, fns, warm)
        lin[s] = stack.nominal + stack.S @ db
        if y is None:
            failed += 1
            continue
        vals[s] = y
    vhi, vlo = np.full_like(stack.nominal, np.nan), np.full_like(stack.nominal, np.nan)
    for i in range(len(fns)):
        for j, k in enumerate(keys):
            if not np.all(np.isfinite(stack.S[i, j])):
                continue
            sg = np.sign(stack.S[i, j]) * spec.t
            for out, sgn in ((vhi, 1.0), (vlo, -1.0)):
                y = _solve_outputs(with_coordinates(hp, dict(zip(spec.coords, sgn * sg)), CARRY), stack.drivers,
                                   [k], [fns[i]], {k: warm[k]} if k in warm else None)
                out[i, j] = math.nan if y is None else y[0, 0]
    return MonteCarlo(n, failed, vals, lin, vhi, vlo, stack)


@dataclass
class Allocation:
    """Per-point tolerances that keep every allowed band (first-order worst case)."""

    points: list[str]
    given: Arr                       # per point: largest given coordinate tolerance
    scale: float                     # common factor λ: t = λ·given meets every band
    balanced: Arr | None             # balanced allocation (max Σ log t), None when infeasible
    balanced_status: str
    alone: Arr                       # band-limited tolerance if only that point varied
    rows: list[tuple[str, str, float]]   # (output, travel label, band) constraints used
    usage_given: Arr                 # W/B per constraint at the given tolerances
    usage_balanced: Arr | None


def allocate(stack: StackUp) -> Allocation:
    """Inverse use of the stack-up: tolerances needed for the ``allowed`` bands (module doc)."""
    spec = stack.spec
    pts, A3 = stack.point_matrix()
    rows, A, B = [], [], []
    for ab in spec.allowed:
        i = spec.outputs.index(ab.output) if ab.output in spec.outputs else None
        if i is None:
            raise DesignInputError(f"allowed: output {ab.output} must also be in outputs")
        for key in ab.travel:
            if key not in spec.travel:
                raise DesignInputError(f"allowed: travel {travel_label(key)} must also be in travel")
            j = spec.travel.index(key)
            rows.append((ab.output, travel_label(key), ab.band))
            A.append(A3[i, j])
            B.append(ab.band)
    A, B = np.array(A), np.array(B)
    given = np.array([max(t for (k, _), t in zip(spec.coords, spec.t) if k == p) for p in pts])
    use = (A @ given) / B
    scale = float(1.0 / use.max()) if use.size and use.max() > 0 else math.inf
    alone = np.full(len(pts), np.inf)
    for p in range(len(pts)):
        a = A[:, p] if A.size else np.zeros(0)
        m = a > 0
        if np.any(m):
            alone[p] = float((B[m] / a[m]).min())
    bal, bal_st, use_bal = None, "no allowed bands", None
    if A.size:
        bal, bal_st = _balanced(A, B, spec.t_min, spec.t_max)
        use_bal = None if bal is None else (A @ bal) / B
    return Allocation(pts, given, scale, bal, bal_st, alone, rows, use, use_bal)


def _balanced(A: Arr, B: Arr, t_min: float, t_max: float) -> tuple[Arr | None, str]:
    """max Σ_p log t_p  s.t.  A t ≤ B,  t_min ≤ t ≤ t_max (convex in u = log t: the cost of a tolerance taken
    as −log t). At the optimum t_p = 1/(Aᵀμ)_p: each point gets a tolerance inversely proportional to its
    priced sensitivity, and points the bands do not see get t_max."""
    if np.any(A @ np.full(A.shape[1], t_min) > B):
        return None, f"infeasible: even ±{t_min:g} mm on every point exceeds a band"
    lo, hi = math.log(t_min), math.log(t_max)
    u0 = np.full(A.shape[1], lo)
    cons = {"type": "ineq", "fun": lambda u: (B - A @ np.exp(u)) / B,
            "jac": lambda u: -(A * np.exp(u)[None, :]) / B[:, None]}
    r = minimize(lambda u: -float(u.sum()), u0, jac=lambda u: -np.ones_like(u), method="SLSQP",
                 bounds=[(lo, hi)] * A.shape[1], constraints=[cons], options={"maxiter": 500, "ftol": 1e-12})
    t = np.exp(r.x)
    if not r.success or np.any(A @ t > B * (1 + 1e-6)):
        return None, f"not converged: {r.message}"
    return t, "optimal"


# ------------------------------------------------------------------------------------------------ reports
def _g(v: float, d: int = 4) -> str:
    return "NA" if not math.isfinite(v) else f"{v:.{d}g}"


def report_markdown(stack: StackUp, mc: MonteCarlo | None = None, alloc: Allocation | None = None,
                    top: int = 5, title: str = "") -> str:
    """Markdown report: assumptions, interval stack-up per output and travel, Monte Carlo check, ranked
    contributors, and the tolerance allocation."""
    spec, hp = stack.spec, stack.hp
    corner = hasattr(hp, "corner_id")
    units = OUTPUT_UNITS if corner else getattr(stack, "units", {})
    sid = {p: sheet_id(hp, p) if corner else "" for p in spec.points}
    what = f"Corner {hp.corner_id}" if corner else f"{getattr(hp, 'axle', '')} axle ({hp.suspension})"
    L = [f"# Tolerance stack-up{': ' + title if title else ''}", "",
         f"{what}; {len(spec.coords)} toleranced coordinates on {len(spec.points)} points; "
         f"design parameter set (s07); tolerances treated as intervals (s11).", ""]
    if spec.assumptions:
        L += ["Assumptions (replace with the team's values):", ""] + [f"- {a}" for a in spec.assumptions] + [""]
    cl = ", ".join(f"{k} ±{v:g} mm" for k, v in spec.classes.items())
    L += [f"Default ±{spec.default:g} mm" + (f"; classes {cl}" if cl else "") + ".", "",
          "| point | sheet id | class | ±t x / y / z (mm) |", "|---|---|---|---|"]
    for p in spec.points:
        ts = [t for (k, _), t in zip(spec.coords, spec.t) if k == p]
        L.append(f"| {p} | {sid[p]} | {spec.point_class.get(p, '')} | {' / '.join(f'{t:g}' for t in ts)} |")
    L += ["", "## First-order interval at each travel point", "",
          "W = Σ|S|t is the worst-case half-width; RSS = √Σ(St)² (valid only for measured independent scatter)."]
    if mc is not None:
        L.append(f"Monte Carlo: {mc.n} samples inside the box, {mc.n_failed} failed to assemble; "
                 f"'nonlin' = max |exact − linear| / W over the samples and the two worst-case vertices; "
                 f"flag at {NONLINEAR_FLAG:g}.")
    hdr = "| output | travel | nominal | W (±) | RSS (±) |"
    if mc is not None:
        hdr += " MC range | σ MC / σ lin | mean shift | nonlin | flag |"
    L += ["", hdr, "|" + "---|" * (hdr.count("|") - 1)]
    lo, hi = mc.observed_range if mc is not None else (None, None)
    for i, o in enumerate(spec.outputs):
        for j, k in enumerate(spec.travel):
            row = (f"| {o} ({units.get(o, '')}) | {travel_label(k)} | {_g(stack.nominal[i, j], 6)} | "
                   f"{_g(stack.worst_case[i, j])} | {_g(stack.rss[i, j])} |")
            if mc is not None:
                row += (f" [{_g(lo[i, j])}, {_g(hi[i, j])}] | {_g(mc.sample_std[i, j])} / {_g(mc.linear_std[i, j])}"
                        f" | {_g(mc.mean_shift[i, j], 3)} | {_g(mc.nonlinearity_ratio[i, j], 3)} | "
                        f"{'2nd order' if mc.second_order[i, j] else ''} |")
            L.append(row)
    L += ["", "## Ranked contributors (share of the worst-case band, at the travel point where it is widest)", ""]
    for o in spec.outputs:
        j = stack.widest(o)
        sh = stack.shares(o, j)[:top]
        w = stack.worst_case[spec.outputs.index(o), j]
        L.append(f"- **{o}** at {travel_label(spec.travel[j])} (W = ±{_g(w)}): "
                 + "; ".join(f"{p}{' (' + sid[p] + ')' if sid[p] else ''} {100 * s:.1f} % ({ax})"
                             for p, s, _, ax in sh))
    if alloc is not None and alloc.rows:
        L += ["", "## Tolerance allocation for the allowed bands", "",
              "Bands: " + "; ".join(f"{o} at {t} within ±{b:g}" for o, t, b in alloc.rows), "",
              f"Band usage at the given tolerances: max W/B = {alloc.usage_given.max():.3g}. A common scale "
              f"λ = {alloc.scale:.3g} on every given tolerance meets every band.", "",
              f"Balanced allocation ({alloc.balanced_status}): maximise Σ log t_p with t in "
              f"[{spec.t_min:g}, {spec.t_max:g}] mm, so each point's tolerance is inversely proportional to its "
              "priced sensitivity.", "",
              "| point | sheet id | given ± (mm) | λ·given | balanced ± (mm) | alone ± (mm) |",
              "|---|---|---|---|---|---|"]
        for n, p in enumerate(alloc.points):
            lpv = "NA" if alloc.balanced is None else f"{alloc.balanced[n]:.3g}"
            al = "inf" if not math.isfinite(alloc.alone[n]) else f"{alloc.alone[n]:.3g}"
            L.append(f"| {p} | {sid[p]} | {alloc.given[n]:g} | {alloc.scale * alloc.given[n]:.3g} | {lpv} | {al} |")
        L += ["", "'alone' = the tolerance at which that point alone would use the whole tightest band."]
    return "\n".join(L) + "\n"


def stack_csv_rows(stack: StackUp) -> list[dict[str, Any]]:
    """Long table: one row per output, travel point and coordinate (sensitivity, tolerance, contribution)."""
    spec = stack.spec
    units = getattr(stack, "units", None) or OUTPUT_UNITS
    rows = []
    for i, o in enumerate(spec.outputs):
        for j, k in enumerate(spec.travel):
            for c, (lab, t) in enumerate(zip(spec.labels, spec.t)):
                rows.append({"output": o, "unit": units.get(o, ""), "travel": travel_label(k),
                             "coordinate": lab, "tolerance_mm": t, "sensitivity_per_mm": stack.S[i, j, c],
                             "contribution": abs(stack.S[i, j, c]) * t, "nominal": stack.nominal[i, j],
                             "worst_case": stack.worst_case[i, j], "rss": stack.rss[i, j]})
    return rows


def run_tolerance(corner_file: str | Path, tol_file: str | Path, corner: str | None = None,
                  mc: int | None = None) -> tuple[StackUp, MonteCarlo | None, Allocation | None]:
    """Load, stack up, Monte Carlo (``mc`` samples; 0 to skip; default from the file) and allocate. An axle file
    (``suspkin.axle/1``) runs ``run_axle_tolerance``."""
    if _is_axle_file(corner_file):
        return run_axle_tolerance(corner_file, tol_file, mc)
    hf = load_hardpoints(corner_file)
    cid = corner or next((c for c, h in hf.corners.items() if h.side == "left" and not h.mirrored),
                         next(iter(hf.corners)))
    hp = hf.corners[cid]
    model = build_corner(hp)
    spec = load_tolerances(tol_file, hp, model.drivers)
    st = stack_up(hp, spec, model.drivers)
    n = spec.mc_n if mc is None else mc
    m = monte_carlo(st, n) if n > 0 else None
    a = allocate(st) if spec.allowed else None
    return st, m, a


# ------------------------------------------------------------------------------------------------ axle files
#: Points of an axle file never toleranced by default (SP and CP follow WC on each side).
AXLE_DEFAULT_EXCLUDE = ("SP_L", "SP_R", "CP_L", "CP_R")
AXLE_CARRY: dict[str, tuple[str, ...]] = {"WC_L": ("SP_L", "CP_L"), "WC_R": ("SP_R", "CP_R")}
#: Finite-difference step (mm) of the axle sensitivities.
AXLE_FD_STEP = 1e-2


def _is_axle_file(path: str | Path) -> bool:
    try:
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return False
    return isinstance(doc, Mapping) and doc.get("schema") == "suspkin.axle/1"


def _axle_default_outputs(ah: Any) -> list[str]:
    rc = "roll_centre_z_mm" if ah.suspension == "solid_axle" else "krc_z_mm"
    outs = ["toe_deg_L", "camber_deg_L", "bump_steer_deg_per_m_L", "half_track_change_mm_L", rc,
            "roll_steer_deg_per_deg"]
    if (ah.topology or {}).get("steering"):
        outs.append("steer_deg_R")
    return outs


def axle_tolerance_spec(doc: Mapping[str, Any], ah: Any, drivers: Sequence[str]) -> ToleranceSpec:
    """A ``ToleranceSpec`` for an axle file (``topology.axle.AxleHardpoints``) from a ``suspkin.tolerance/1`` mapping:
    the same keys as for a corner (``default``, ``classes``, ``points``, ``exclude``, ``outputs``, ``travel``,
    ``allowed``, ``monte_carlo``, ``allocation``); points by the axle file's names (reference frame, mm); outputs any
    ``AXLE_UNITS`` channel; travel axes the axle's drivers: ``heave`` (mm), ``roll`` (deg, s01 + right side down),
    ``steer`` (mm, a steered axle), ``windup`` (mm, leaf axles). Default travel heave −25, 0, 25 mm at zero roll."""
    from suspkin.topology.axle import AXLE_UNITS

    def key_of(ref: str) -> str:
        if ref not in ah.points:
            raise DesignInputError(f"point '{ref}' is not in the axle file (points: {sorted(ah.points)})")
        return ref
    return _spec_from(doc, list(ah.points), key_of, AXLE_UNITS, _axle_default_outputs(ah), AXLE_DEFAULT_EXCLUDE,
                      drivers, {"heave": [-25.0, 0.0, 25.0]})


def load_axle_tolerances(path: str | Path, ah: Any, drivers: Sequence[str]) -> ToleranceSpec:
    """Read a tolerance YAML file for an axle."""
    try:
        doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise DesignInputError(f"{path}: cannot read the tolerance file: {exc}") from exc
    return axle_tolerance_spec(doc, ah, drivers)


def _axle_with(ah: Any, deltas: Mapping[Coord, float]) -> Any:
    """A copy of the axle with each coordinate moved (mm, reference frame); SP and CP move with their WC."""
    from dataclasses import replace
    pts = {k: np.array(v, dtype=float) for k, v in ah.points.items()}
    for (key, axis), dv in deltas.items():
        for k in (key,) + AXLE_CARRY.get(key, ()):
            if k in pts:
                pts[k][axis] += dv
    return replace(ah, points=pts)


def _axle_kw(key: TravelKey) -> dict[str, float]:
    d = dict(key)
    return {"heave_mm": float(d.get("heave", 0.0)), "roll_deg": float(d.get("roll", 0.0)),
            **({"windup_mm": float(d["windup"])} if "windup" in d else {}),
            **({"steer_mm": float(d["steer"])} if "steer" in d else {})}


def _axle_outputs_at(ah: Any, keys: Sequence[TravelKey], outputs: Sequence[str], warm: Mapping[TravelKey, Arr] | None
                     = None) -> tuple[Arr | None, list[Status], dict[TravelKey, Arr]]:
    """Outputs (outputs × travel) of an axle at its travel points; None if the axle does not build or any point fails
    (the statuses say which)."""
    from suspkin.topology.axle import AxleError, axle_outputs, build_axle, solve_axle
    try:
        model = build_axle(ah)
    except AxleError:
        return None, [Status.COLLINEAR_POINTS] * len(keys), {}
    Y = np.full((len(outputs), len(keys)), np.nan)
    st, qs = [], {}
    with np.errstate(all="ignore"):
        for j, k in enumerate(keys):
            q0 = None if warm is None or k not in warm else warm[k]
            pose = solve_axle(model, q0, **_axle_kw(k))
            st.append(pose.status)
            if pose.ok:
                o = axle_outputs(pose)
                Y[:, j] = [o[n] for n in outputs]
                qs[k] = pose.q
    return (Y if all(s is Status.OK for s in st) else None), st, qs


@dataclass
class AxleStackUp(StackUp):
    """``StackUp`` of an axle file (``hp`` is the ``AxleHardpoints``); ``units`` the outputs' units (``AXLE_UNITS``).
    S = dy/db by central differences of the re-built, re-solved axle (step ``AXLE_FD_STEP`` mm): the s07 design set
    (a moved point at design; the locators take the lengths it implies)."""

    units: dict[str, str] = field(default_factory=dict)
    warm: dict[TravelKey, Arr] = field(default_factory=dict)


def axle_stack_up(ah: Any, spec: ToleranceSpec, h: float = AXLE_FD_STEP) -> AxleStackUp:
    """Nominal outputs and sensitivities of an axle at every travel point (never raises on a solve failure: the
    failed travel points carry their status and NaN; a coordinate whose perturbed axle fails gives NaN in S)."""
    from suspkin.topology.axle import AXLE_UNITS, build_axle
    model = build_axle(ah)
    keys, outs = spec.travel, spec.outputs
    nominal = np.full((len(outs), len(keys)), np.nan)
    status: list[Status] = []
    warm: dict[TravelKey, Arr] = {}
    for j, k in enumerate(keys):
        Y, st, qs = _axle_outputs_at(ah, [k], outs)
        status += st
        if Y is not None:
            nominal[:, j] = Y[:, 0]
            warm.update(qs)
    S = np.full((len(outs), len(keys), len(spec.coords)), np.nan)
    ok = [j for j, k in enumerate(keys) if k in warm]
    ko = [keys[j] for j in ok]
    for c, co in enumerate(spec.coords):
        yp, _, _ = _axle_outputs_at(_axle_with(ah, {co: h}), ko, outs, warm)
        ym, _, _ = _axle_outputs_at(_axle_with(ah, {co: -h}), ko, outs, warm)
        if yp is not None and ym is not None:
            S[:, ok, c] = (yp - ym) / (2.0 * h)
    return AxleStackUp(ah, spec, tuple(model.drivers), nominal, S, status, [math.nan] * len(keys),
                       units=dict(AXLE_UNITS), warm=warm)


def axle_monte_carlo(stack: AxleStackUp, n: int | None = None, seed: int | None = None) -> MonteCarlo:
    """s07 Monte Carlo check of an axle stack-up (as ``monte_carlo``): ``n`` box samples solved exactly (warm-started
    from nominal), and the two worst-case vertices per output and travel point. Failed assemblies are counted."""
    spec = stack.spec
    n = spec.mc_n if n is None else int(n)
    rng = np.random.default_rng(spec.mc_seed if seed is None else seed)
    keys, outs = spec.travel, spec.outputs
    vals = np.full((n,) + stack.nominal.shape, np.nan)
    lin = np.full_like(vals, np.nan)
    failed = 0
    for s in range(n):
        db = rng.uniform(-1.0, 1.0, len(spec.t)) * spec.t
        Y, _, _ = _axle_outputs_at(_axle_with(stack.hp, dict(zip(spec.coords, db))), keys, outs, stack.warm)
        lin[s] = stack.nominal + stack.S @ db
        if Y is None:
            failed += 1
            continue
        vals[s] = Y
    vhi, vlo = np.full_like(stack.nominal, np.nan), np.full_like(stack.nominal, np.nan)
    for i in range(len(outs)):
        for j, k in enumerate(keys):
            if not np.all(np.isfinite(stack.S[i, j])):
                continue
            sg = np.sign(stack.S[i, j]) * spec.t
            for out, sgn in ((vhi, 1.0), (vlo, -1.0)):
                Y, _, _ = _axle_outputs_at(_axle_with(stack.hp, dict(zip(spec.coords, sgn * sg))), [k], [outs[i]],
                                           stack.warm)
                out[i, j] = math.nan if Y is None else Y[0, 0]
    return MonteCarlo(n, failed, vals, lin, vhi, vlo, stack)


def run_axle_tolerance(axle_file: str | Path, tol_file: str | Path, mc: int | None = None
                       ) -> tuple[AxleStackUp, MonteCarlo | None, Allocation | None]:
    """Tolerance stack-up of an axle file: load, stack up, Monte Carlo (``mc`` samples; 0 skips; default from the
    file) and allocate (the corner machinery: worst case W = Σ|S|t, RSS, shares, ``allocate``)."""
    from suspkin.topology.axle import build_axle, load_axle
    ah = load_axle(axle_file)
    spec = load_axle_tolerances(tol_file, ah, build_axle(ah).drivers)
    st = axle_stack_up(ah, spec)
    n = spec.mc_n if mc is None else mc
    m = axle_monte_carlo(st, n) if n > 0 else None
    a = allocate(st) if spec.allowed else None
    return st, m, a
