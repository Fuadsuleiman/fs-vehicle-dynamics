"""Design from targets, end to end (s08): baseline, rank check, multi-start local solves with the continuation
ramp for constraint probes, KKT / multiplier / rank report, comparison tables, hardpoint YAML and plots.

``run_design(problem)`` never raises on a solver failure; ``DesignResult.status`` says what happened.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.design.engine import (DesignStatus, LocalResult, RankReport, distinct_minima, kkt_check,
                                   latin_hypercube, local_solve, rank_report, reduced_hessian)
from suspkin.design.evaluate import DesignEvaluator, Evaluation, quantity_values
from suspkin.design.problem import DesignProblem, Quantity, load_problem, travel_key, travel_label
from suspkin.model.frames import from_reference
from suspkin.model.hardpoints import CornerHardpoints, Issue, _frame_of
from suspkin.sensitivity.hardpoints import CARRY, OUTPUT_UNITS
from suspkin.status import Status

Arr = NDArray[np.float64]
#: s08 rule 3 default ρ when the SVD shows a null direction (scaled units).
RHO_AUTO = 1e-4
#: Ramp ladder for constraint probes that do not assemble at the start (s08 continuation in the targets).
RAMP_START = (0.95, 0.9, 0.85, 0.8, 0.75, 0.7, 0.65, 0.6, 0.55, 0.5)
RAMP_STEP = 0.05
#: Times the ramped lower bounds may be raised for the intermediate stages when the ramp stalls.
RAMP_BOOSTS = 5
#: First raise of the ramped lower bounds, in units of the constraint's scale (then doubled each time).
RAMP_BOOST = 5.0


@dataclass
class TargetRow:
    group: str
    name: str
    unit: str
    target: float
    tolerance: float
    before: float
    after: float

    @property
    def residual_before(self) -> float:
        return (self.before - self.target) / self.tolerance

    @property
    def residual_after(self) -> float:
        return (self.after - self.target) / self.tolerance

    @property
    def met(self) -> bool:
        return abs(self.after - self.target) <= self.tolerance


@dataclass
class ConstraintRow:
    name: str
    value_before: float
    value_after: float
    lo: float | None
    hi: float | None
    active: bool
    multiplier: float          # per unit of the constraint (output units: mm, deg, …)
    df_ddelta: float           # rate of change of the optimal objective per unit relaxation


@dataclass
class MoveRow:
    label: str
    sheet_id: str
    before: float
    after: float
    lo: float
    hi: float
    at_bound: str              # '', 'lower', 'upper'
    multiplier: float = 0.0


@dataclass
class DesignResult:
    """Everything a design run produced. ``x`` are the optimised coordinates (mm, reference frame)."""

    status: DesignStatus
    message: str
    problem: DesignProblem
    x: Arr
    best: LocalResult | None
    runs: list[LocalResult]
    minima: list[LocalResult]
    before: Evaluation | None
    after: Evaluation | None
    rho: float
    rank_start: RankReport | None
    rank_final: RankReport | None
    targets: list[TargetRow] = field(default_factory=list)
    constraints: list[ConstraintRow] = field(default_factory=list)
    moves: list[MoveRow] = field(default_factory=list)
    outputs: list[tuple[str, str, float, float]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    n_evaluations: int = 0
    n_jacobians: int = 0

    @property
    def hardpoints(self) -> CornerHardpoints | None:
        return None if self.after is None else self.after.hardpoints

    def to_markdown(self) -> str:
        """The run report (status, KKT, rank, moves, targets, constraints, outputs), markdown."""
        return render_markdown(self)

    def write_hardpoints(self, path: str | Path) -> Path:
        """Write the optimised hardpoint YAML (source frame of the input file)."""
        return write_hardpoints(self, path)


# ------------------------------------------------------------------------------------------------ the run
def _fill_hold(problem: DesignProblem) -> tuple[Status, str]:
    """Targets with values 'hold' take the baseline car's own values (y* = y(x_base))."""
    idx = [i for i, t in enumerate(problem.targets) if not math.isfinite(t.value)]
    if not idx:
        return Status.OK, ""
    vals, st = quantity_values(problem.corner, [problem.targets[i].quantity for i in idx], problem.drivers,
                               problem.outputs)
    if not st.ok:
        return st, f"the baseline does not assemble at every 'hold' target point ({st.value})"
    for i, v in zip(idx, vals):
        problem.targets[i].value = float(v)
    return Status.OK, ""


def _solve_with_ramp(ev: DesignEvaluator, z0: Arr, method: str, max_iter: int) -> LocalResult:
    """Local solve from z0. If a ramped constraint probe (e.g. the toggle check at full rack) does not assemble
    at z0, start with its travel scaled by τ < 1 and raise τ to 1 in steps, warm-starting each solve and halving
    the step when the next τ does not assemble (s08 "Uses continuation in the targets").

    A stage whose bound is not active (a small ``min_angle_deg``) leaves the design where it was, so the next
    stage still does not assemble and the ramp would stall at the toggle. The lower bounds of the ramped
    constraints are then raised for the intermediate stages only (by scale·5, 10, 20 … up to ``RAMP_BOOSTS``
    times, whenever the next stage does not assemble or the step had to be halved), which pushes the toggle
    out ahead of the ramp; the final stage τ = 1 always uses the problem's own bounds."""
    ev.tau = 1.0
    if ev.ok(z0) or not any(c.quantity.ramp for c in ev.ocons):
        return local_solve(ev, z0, method, max_iter, second_order=False)
    tau = next((t for t in RAMP_START if _ok_at(ev, z0, t)), None)
    if tau is None:
        ev.tau = 1.0
        return local_solve(ev, z0, method, max_iter, second_order=False)
    ramped = [c for c in ev.ocons if c.quantity.ramp and c.lo is not None]
    lo0 = [c.lo for c in ramped]
    z, dt, stages, boost = np.asarray(z0, float), RAMP_STEP, [], 0
    try:
        while True:
            ev.tau = tau
            if tau >= 1.0:
                for c, lo in zip(ramped, lo0):
                    c.lo = lo
            r = local_solve(ev, z, method, max_iter, second_order=False)
            stages.append(f"tau {tau:.3f}: {r.status.value}, f = {r.f:.4g}, {r.nfev} evaluations"
                          + (f" (stage bounds raised by {boost} step{'s' if boost > 1 else ''})"
                             if boost and tau < 1.0 else ""))
            if r.status in (DesignStatus.START_NOT_ASSEMBLED, DesignStatus.ASSEMBLY_FAILED):
                break
            z = r.z
            if tau >= 1.0:
                break
            nxt = min(1.0, tau + dt)
            while not _ok_at(ev, z, nxt) and dt > 0.004:
                dt *= 0.5
                nxt = min(1.0, tau + dt)
            if (not _ok_at(ev, z, nxt) or dt < 0.5 * RAMP_STEP) and ramped and boost < RAMP_BOOSTS:
                boost += 1
                for c, lo in zip(ramped, lo0):
                    c.lo = lo + c.scale * RAMP_BOOST * 2.0 ** (boost - 1)
                dt = RAMP_STEP
                continue                          # re-solve this stage with the raised bounds
            if not _ok_at(ev, z, nxt):
                r = LocalResult(z0, z, r.f, DesignStatus.ASSEMBLY_FAILED,
                                f"ramp stalled at tau = {tau:.3f}: the constraint probes do not assemble beyond it",
                                r.method, r.nfev, r.njev)
                break
            tau = nxt
            dt = min(RAMP_STEP, 2.0 * dt)          # grow the step again after a successful stage
    finally:
        for c, lo in zip(ramped, lo0):
            c.lo = lo
        ev.tau = 1.0
    r.stages = stages
    r.z0 = np.asarray(z0, float)
    return r


def _ok_at(ev: DesignEvaluator, z: Arr, tau: float) -> bool:
    old, ev.tau = ev.tau, tau
    try:
        return ev.ok(z)
    finally:
        ev.tau = old


def run_design(problem: DesignProblem | str | Path, multistart: int | None = None, seed: int | None = None,
               method: str | None = None) -> DesignResult:
    """Solve a design problem (s08). Options default to the problem file's ``options``."""
    if not isinstance(problem, DesignProblem):
        problem = load_problem(problem)
    opt = problem.options
    n_ms = int(opt.get("multistart", 0) if multistart is None else multistart)
    seed = int(opt.get("seed", 1) if seed is None else seed)
    method = str(opt.get("method", "auto") if method is None else method)
    max_iter = int(opt.get("max_iter", 200))
    warn: list[str] = []
    st, msg = _fill_hold(problem)
    x0 = np.array([v.base for v in problem.variables])
    if not st.ok:
        return DesignResult(DesignStatus.START_NOT_ASSEMBLED, msg, problem, x0, None, [], [], None, None, 0.0,
                            None, None, warnings=warn)
    ev = DesignEvaluator(problem)
    base = ev.evaluate(np.zeros(ev.n))
    rank0 = None
    # the targets are never ramped, so when only a ramped constraint probe (the toggle check) fails at the start,
    # the start residuals and the rank check are taken at the first ramp stage that assembles
    tau0 = 1.0 if base.ok or not any(c.quantity.ramp for c in ev.ocons) else next(
        (t for t in RAMP_START if _ok_at(ev, np.zeros(ev.n), t)), None)
    if tau0 is not None:
        ev.tau = tau0
        if ev.ok(np.zeros(ev.n)):
            r0 = ev.residuals(np.zeros(ev.n))
            ev.penalty = max(ev.penalty, 10.0 * float(np.abs(r0[:len(ev.targets)]).max(initial=0.0)))
            rank0 = rank_report(ev.target_jacobian(np.zeros(ev.n)), ev.var_names)
        ev.tau = 1.0
    reg = opt.get("regularisation", "auto")
    rho = 0.0
    if isinstance(reg, (int, float)) and not isinstance(reg, bool):
        rho = float(reg)
    elif reg == "auto" and rank0 is not None and rank0.deficient:
        rho = RHO_AUTO
    if rank0 is not None and rank0.deficient:
        for d in rank0.null_directions:
            warn.append("rank deficiency at the start: the targets do not see the direction "
                        + ", ".join(f"{k} {v:+.2f}" for k, v in d.items())
                        + (f"; regularised towards the baseline with rho = {rho:g}" if rho else ""))
    ev.rho = rho
    ev._cache.clear()
    z_seed = np.zeros(ev.n)
    if "start" in opt and isinstance(opt["start"], dict):
        xs = x0.copy()
        for i, v in enumerate(problem.variables):
            xs[i] = float(opt["start"].get(v.label, xs[i]))
        z_seed = ev.z_of(xs)
    clip_note = _start_clipping(problem, ev.x_of(z_seed), "start" in opt and isinstance(opt["start"], dict), warn)
    starts = [z_seed] + list(latin_hypercube(ev.lb, ev.ub, n_ms, seed))
    runs = [_solve_with_ramp(ev, z, method, max_iter) for z in starts]
    from suspkin.design.engine import _rank_key

    runs.sort(key=_rank_key)
    best = runs[0]
    res = DesignResult(best.status, best.message, problem, ev.x_of(best.z), best, runs, distinct_minima(runs),
                       base if base.ok else None, None, rho, rank0, None, warnings=warn)
    if best.status in (DesignStatus.START_NOT_ASSEMBLED, DesignStatus.ASSEMBLY_FAILED):
        res.message = best.message + ("" if len(runs) == 1 else f" (all {len(runs)} starts)") + clip_note
        res.n_evaluations, res.n_jacobians = ev.n_evaluations, ev.n_jacobians
        _tables(res, ev, None)
        return res
    after = ev.evaluate(best.z, jac=True)
    res.after = after
    _, _, mults, M, _ = kkt_check(ev, best.z)
    if best.status is not DesignStatus.INFEASIBLE:
        best.reduced_hessian_eigs, best.reduced_hessian_note = reduced_hessian(ev, best.z, mults, M)
    res.rank_final = rank_report(ev.target_jacobian(best.z), ev.var_names)
    if res.rank_final.deficient and not rho:
        warn.append("rank deficiency at the solution (null directions in the targets); fix a variable or set "
                    "options.regularisation")
    if best.reduced_hessian_eigs is not None and best.reduced_hessian_eigs.size and \
            best.reduced_hessian_eigs.min() < -1e-8 * max(1.0, abs(best.reduced_hessian_eigs).max()):
        warn.append("second-order check: the reduced Hessian has a negative eigenvalue (saddle point?)")
    _tables(res, ev, mults)
    if res.status is DesignStatus.CONVERGED and not all(t.met for t in res.targets):
        res.status = DesignStatus.TARGETS_NOT_MET
        res.message = (f"{best.message}; {sum(not t.met for t in res.targets)} of {len(res.targets)} target "
                       "values are more than one tolerance off (achievable optimum within the bounds)")
    res.message += clip_note
    res.n_evaluations, res.n_jacobians = ev.n_evaluations, ev.n_jacobians
    return res


def _start_clipping(problem: DesignProblem, x_start: Arr, explicit: bool, warn: list[str]) -> str:
    """Review phase 2 #7: the engine clips the seed onto the box (s08 bounds), so a start outside the bounds is
    moved silently. Record each clipped variable (start value, bound, change in mm) as a warning and return the
    status-note suffix ``"; start clipped onto the bounds: TRI.z +3.000 mm, ..."`` ('' when nothing is clipped).
    'hold' targets still come from the baseline, which then lies outside the box."""
    items = []
    for v, xs in zip(problem.variables, x_start):
        xc = min(max(float(xs), v.lo), v.hi)
        if xc != float(xs):
            items.append((v.label, float(xs), xc))
    if not items:
        return ""
    what = "explicit start (options.start)" if explicit else "baseline"
    warn.append(f"the {what} lies outside the bounds and was clipped onto the box: "
                + "; ".join(f"{lab} {xs:.3f} -> {xc:.3f} ({xc - xs:+.3f} mm)" for lab, xs, xc in items)
                + ". 'hold' targets use the baseline values, outside the box, so they may be unreachable")
    return "; start clipped onto the bounds: " + ", ".join(f"{lab} {xc - xs:+.3f} mm" for lab, xs, xc in items)


# ------------------------------------------------------------------------------------------------ tables
def standard_quantities(problem: DesignProblem) -> list[Quantity]:
    """Outputs every comparison table shows: the s02 static set and gradients at design, curve ends at ±25 mm,
    and for a rack corner Ackermann at 10 mm rack and the toggle margin at the rack limit."""
    from suspkin.design.problem import _ackermann_quantity

    outs = ["camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "bump_camber_deg_per_m",
            "bump_steer_deg_per_m", "krc_height_mm", "krc_migration", "motion_ratio", "dmr_dz_per_m",
            "swing_arm_slope"]
    hp = problem.corner
    if hp.topology.damper_on is None:
        outs = [o for o in outs if o not in ("motion_ratio", "dmr_dz_per_m")]
    qs = [Quantity(f"{o} @ design", [((), o)], None, OUTPUT_UNITS[o]) for o in outs]
    for z in (-25.0, 25.0):
        for o in ("camber_deg", "toe_deg", "half_track_change_mm"):
            k = travel_key({"wheel_centre_z": z})
            qs.append(Quantity(f"{o} @ {travel_label(k)}", [(k, o)], None, OUTPUT_UNITS[o]))
    if "rack_travel" in (problem.drivers or ()):
        if "wheelbase_mm" in problem.vehicle:
            qs.append(_ackermann_quantity({"rack": 10.0}, problem.vehicle, problem.drivers, "outputs"))
        lim = float(problem.hardpoint_file.vehicle_value("max_rack_travel_mm") or 30.0)
        for r in (-lim, lim):
            k = travel_key({"rack_travel": r})
            qs.append(Quantity(f"transmission_steer_link_deg @ {travel_label(k)}", [(k, "transmission_steer_link_deg")],
                               None, "deg"))
    else:
        qs.append(Quantity("transmission_steer_link_deg @ design", [((), "transmission_steer_link_deg")], None, "deg"))
    if hp.topology.rod is not None:
        for o in ("transmission_rod_rocker_deg", "transmission_rod_arm_deg"):
            for z in (-25.0, 25.0):
                k = travel_key({"wheel_centre_z": z})
                qs.append(Quantity(f"{o} @ {travel_label(k)}", [(k, o)], None, "deg"))
    return qs


def _transmission_warnings(problem: DesignProblem, outputs: list[tuple[str, str, float, float]]) -> list[str]:
    """s12 transmission-angle placards on the design after optimisation (outputs.transmission thresholds from the
    design ``options``, else the hardpoint file's vehicle block, else the DEFAULT 20° / 10°)."""
    from suspkin.outputs.transmission import CRITICAL, WARNING, transmission_config

    cfg = transmission_config(problem.options, problem.hardpoint_file.vehicle, source="configured")
    out = []
    for name, _, _, after in outputs:
        if not name.startswith("transmission_"):
            continue
        lev = cfg.level(after)
        if lev in ("critical", "warning"):
            code = CRITICAL if lev == "critical" else WARNING
            out.append(f"{code}: {name} = {after:.2f}° after the design ({cfg.label}; 0° = toggle)")
    return out


def _std_values(problem: DesignProblem, hp: CornerHardpoints, qs: list[Quantity]) -> list[float]:
    out = []
    for q in qs:                                     # one at a time: a failure (toggle) leaves the rest
        v, st = quantity_values(hp, [q], problem.drivers, problem.outputs)
        out.append(float(v[0]) if st.ok else math.nan)
    return out


def _tables(res: DesignResult, ev: DesignEvaluator, mults) -> None:  # noqa: ANN001
    p = res.problem
    after = res.after
    b = res.before
    qall = [t.quantity for t in p.targets] + [c.quantity for c in p.output_constraints]
    # baseline values one quantity at a time when the baseline evaluation failed (e.g. a toggle at full rack)
    vbase = b.values if b is not None else np.array(_std_values(p, p.corner, qall))
    for i, t in enumerate(p.targets):
        res.targets.append(TargetRow(t.group, t.quantity.name, t.quantity.unit, t.value, t.tolerance,
                                     float(vbase[i]), float(after.values[i]) if after is not None else math.nan))
    mdict = {(m.kind, m.name): m.multiplier for m in (mults or [])}
    nt = len(p.targets)
    names = iter(ev.ineq_names)
    ca = ev.ineq(ev.z_of(res.x)) if after is not None else None
    k = 0
    for i, c in enumerate(p.output_constraints + p.geometric_constraints):
        isout = i < len(p.output_constraints)
        for bound in ("lo", "hi"):
            lim = getattr(c, bound)
            if lim is None:
                continue
            nm = next(names)
            vb = float(vbase[nt + i]) if isout else _dist(p.corner, c.points)
            va = math.nan if after is None else (float(after.values[nt + i]) if isout
                                                 else _dist(after.hardpoints, c.points))
            lam = mdict.get(("ineq", nm), 0.0)
            active = ca is not None and ca[k] <= 1e-6
            # λ is per unit of the scaled constraint c/scale; per unit of the output: λ/scale
            res.constraints.append(ConstraintRow(nm, vb, va, c.lo if bound == "lo" else None,
                                                 c.hi if bound == "hi" else None, bool(active), lam / c.scale,
                                                 -lam / c.scale))
            k += 1
    for i, v in enumerate(p.variables):
        xa = float(res.x[i])
        at = "lower" if abs(xa - v.lo) <= 1e-6 * v.scale else ("upper" if abs(xa - v.hi) <= 1e-6 * v.scale else "")
        lam = mdict.get((at, v.label), 0.0) / v.scale if at else 0.0
        res.moves.append(MoveRow(v.label, v.sheet_id, v.base, xa, v.lo, v.hi, at, lam))
    qs = standard_quantities(p)
    vb = _std_values(p, p.corner, qs)
    va = _std_values(p, after.hardpoints, qs) if after is not None else [math.nan] * len(qs)
    res.outputs = [(q.name, q.unit, x, y) for q, x, y in zip(qs, vb, va)]
    res.warnings += _transmission_warnings(p, res.outputs)


def _dist(hp: CornerHardpoints, pts: tuple[str, str]) -> float:
    return float(np.linalg.norm(hp.points[pts[0]] - hp.points[pts[1]]))


# ------------------------------------------------------------------------------------------------ outputs
def _short(path: str) -> str:
    """A path relative to the working directory when it lies below it (reports stay machine-independent)."""
    try:
        return str(Path(path).resolve().relative_to(Path.cwd().resolve()))
    except (ValueError, OSError):
        return Path(path).name if Path(path).is_absolute() else str(path)


def _f(v: float, d: int = 4) -> str:
    return "NA" if v is None or not math.isfinite(v) else f"{v:.{d}f}"


def render_markdown(res: DesignResult) -> str:
    """Markdown report of a design run."""
    p, b = res.problem, res.best
    L = [f"# Design run: {p.name}", "",
         f"- Status: **{res.status.value}** — {res.message}",
         f"- Hardpoints: {_short(p.hardpoint_file.path)} corner {p.corner.corner_id}; {len(p.variables)} free "
         "coordinates, "
         f"{len(p.targets)} target values, {len(p.output_constraints) + len(p.geometric_constraints)} constraints",
         f"- Starts: {len(res.runs)} ({sum(r.status is DesignStatus.CONVERGED for r in res.runs)} converged), "
         f"distinct minima: {len(res.minima)}; evaluations {res.n_evaluations}, Jacobians {res.n_jacobians}"]
    if b is not None:
        L += [f"- Method: {b.method}; optimiser message: {b.message}",
              f"- Objective f = ½‖r‖² = {b.f:.6g} (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = {b.kkt_residual:.3g} "
              f"(test {b.kkt_tol:.3g}); max violation {b.max_violation:.3g}",
              f"- Regularisation rho = {res.rho:g}"]
        if b.reduced_hessian_eigs is not None:
            e = b.reduced_hessian_eigs
            L.append(f"- Second-order check ({b.reduced_hessian_note}): reduced Hessian eigenvalues "
                     f"{_f(float(e.min()), 6) if e.size else 'none'} … {_f(float(e.max()), 6) if e.size else ''}")
        for s in b.stages:
            L.append(f"- Ramp: {s}")
    for rk, lab in ((res.rank_start, "start"), (res.rank_final, "solution")):
        if rk is not None and rk.singular_values.size:
            sv = rk.singular_values
            L.append(f"- Singular values of the scaled target Jacobian at the {lab}: "
                     + ", ".join(f"{s:.3g}" for s in sv) + f" (ratio {sv.min() / sv.max():.2e})")
            for d in rk.weak_directions:
                L.append("  - weakly determined direction: " + ", ".join(f"{k} {v:+.2f}" for k, v in d.items()))
    for w in res.warnings:
        L.append(f"- WARNING: {w}")
    L += ["", "## Hardpoint moves (reference frame, mm)", "", "| coordinate | sheet id | before | after | change | box "
          "| at bound | multiplier (f per mm) |", "|---|---|---|---|---|---|---|---|"]
    for m in res.moves:
        L.append(f"| {m.label} | {m.sheet_id} | {m.before:.3f} | {m.after:.3f} | {m.after - m.before:+.3f} | "
                 f"[{m.lo:.2f}, {m.hi:.2f}] | {m.at_bound} | {_f(m.multiplier, 4) if m.at_bound else ''} |")
    L += ["", "## Targets (before → after)", "", "| target | point | unit | target | tolerance | before | after | "
          "residual before | residual after | met |", "|---|---|---|---|---|---|---|---|---|---|"]
    for t in res.targets:
        L.append(f"| {t.group} | {t.name.split(' @ ')[-1]} | {t.unit} | {_f(t.target)} | {t.tolerance:g} | "
                 f"{_f(t.before)} | {_f(t.after)} | {_f(t.residual_before, 2)} | {_f(t.residual_after, 2)} | "
                 f"{'yes' if t.met else 'no'} |")
    if res.constraints:
        L += ["", "## Constraints", "", "| constraint | before | after | active | multiplier λ | df*/dδ |",
              "|---|---|---|---|---|---|"]
        for c in res.constraints:
            L.append(f"| {c.name} | {_f(c.value_before)} | {_f(c.value_after)} | {'yes' if c.active else ''} | "
                     f"{_f(c.multiplier, 4)} | {_f(c.df_ddelta, 4)} |")
        L += ["", "λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal "
              "objective per unit relaxation of that limit (s08)."]
    L += ["", "## Outputs (before → after)", "", "| output | unit | before | after | change |", "|---|---|---|---|---|"]
    for name, unit, x, y in res.outputs:
        L.append(f"| {name} | {unit} | {_f(x)} | {_f(y)} | {_f(y - x)} |")
    if len(res.minima) > 1:
        L += ["", "## Distinct local minima", "", "| # | f | status | " + " | ".join(m.label for m in res.moves) + " |",
              "|---|---|---|" + "---|" * len(res.moves)]
        ev = DesignEvaluator(p)
        for i, r in enumerate(res.minima):
            L.append(f"| {i + 1} | {r.f:.4g} | {r.status.value} | " + " | ".join(f"{x:.2f}" for x in ev.x_of(r.z))
                     + " |")
    return "\n".join(L) + "\n"


def write_hardpoints(res: DesignResult, path: str | Path) -> Path:
    """Write the optimised corner as a hardpoint YAML in the input file's own frame and units.

    The input document is copied; the moved points (and the points they carry, SP/CP with WC) are replaced,
    the rack-centre extra point follows TRI in x and z, and a ``design`` provenance note is added."""
    p = res.problem
    hf = p.hardpoint_file
    doc = copy.deepcopy(yaml.safe_load(Path(hf.path).read_text(encoding="utf-8")))
    conv = doc["conventions"]
    issues: list[Issue] = []
    frame = _frame_of(conv, issues)
    units = str(conv["units"])
    off = conv.get("origin_offset", [0.0, 0.0, 0.0])
    blk = next(c for c in doc["corners"] if c["id"] == p.corner.corner_id)
    new = res.hardpoints.points if res.hardpoints is not None else p.corner.points
    moved = {v.coord[0] for v in p.variables}
    moved |= {c for k in list(moved) for c in CARRY.get(k, ()) if c in blk["points"]}
    src = from_reference({k: new[k] for k in moved}, frame, units, off)
    for k in sorted(moved):
        blk["points"][k] = [round(float(c), 6) for c in src[k]]
    if "TRI" in moved and "RACK_C" in (blk.get("extra_points") or {}):
        rc = p.corner.extra_points["RACK_C"].copy()
        rc[0], rc[2] = new["TRI"][0], new["TRI"][2]
        blk["extra_points"]["RACK_C"] = [round(float(c), 6) for c in from_reference({"r": rc}, frame, units, off)["r"]]
    prov = blk.setdefault("provenance", {})
    prov["design"] = {"problem": _short(p.path), "status": res.status.value,
                      "moved": {m.label: round(m.after - m.before, 6) for m in res.moves},
                      "note": "points moved by suspkin design (reference-frame deltas in mm); SP/CP follow WC"}
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    head = (f"# Generated by suspkin design from {_short(p.path)} - status {res.status.value}.\n"
            f"# Base hardpoints: {_short(hf.path)}. Points are in the input file's frame and units.\n")
    path.write_text(head + yaml.safe_dump(doc, sort_keys=False, width=120), encoding="utf-8")
    return path


def plot_result(res: DesignResult, png: str | Path) -> str | None:
    """Curve targets before / after / target against travel (matplotlib, optional dependency)."""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    groups: dict[str, list[tuple[float, TargetRow]]] = {}
    for t, row in zip(res.problem.targets, res.targets):
        groups.setdefault(t.group, []).append((t.travel_value, row))
    curves = {g: v for g, v in groups.items() if len(v) > 1}
    if not curves:
        return None
    n = len(curves)
    fig, axs = plt.subplots((n + 1) // 2, 2 if n > 1 else 1, figsize=(10, 3.2 * ((n + 1) // 2)), squeeze=False)
    for ax, (g, rows) in zip(axs.flat, curves.items()):
        xs = [x for x, _ in rows]
        ax.plot(xs, [r.target for _, r in rows], "k-", label="target")
        ax.plot(xs, [r.before for _, r in rows], "o--", ms=3, label="before")
        ax.plot(xs, [r.after for _, r in rows], "s-", ms=3, label="after")
        ax.set_title(g)
        ax.set_xlabel("travel (mm)")
        ax.set_ylabel(rows[0][1].unit)
        ax.grid(True)
        ax.legend(fontsize=7)
    for ax in list(axs.flat)[n:]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(png, dpi=120)
    return str(png)


def design(path: str | Path, **kw: Any) -> DesignResult:
    """Load a problem file and run it (convenience wrapper)."""
    return run_design(load_problem(path), **kw)
