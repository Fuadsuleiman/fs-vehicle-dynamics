"""Run API for the GUI: one function per run kind, each taking the ``Project`` and a request dataclass and
returning a ``RunResult`` subclass (``suspkin.app.results``). The functions never print and never raise on a
solver failure or a bad input file: the result's ``overall_status`` says OK / PARTIAL / FAILED / CANCELLED /
INPUT_ERROR and ``message`` explains. Programming errors (a wrong argument type) still raise.

``progress(fraction, message)`` is optional and is called with 0 … 1; ``cancel`` is a ``CancelToken``
checked at every progress report (per grid point, load solve, Monte Carlo sample or clearance bump line; the
design run is checked before and after its optimisation only).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np

from suspkin.app.project import Project
from suspkin.app.results import (ARBRunResult, AxleRunResult, ComplianceRunResult, DiagnosticsRunResult, RUN_CANCELLED, RUN_FAILED, RUN_INPUT_ERROR, RUN_OK, RUN_PARTIAL,
                                 ClearanceRunResult, DesignRunResult, LoadsResult, Reporter, RunCancelled, RunResult,
                                 SweepRunResult, Timer, ToleranceResult, VehicleMotionResult, file_sha256,
                                 inputs_hash)
from suspkin.status import Status

#: input-error exception types turned into an INPUT_ERROR result (the user-facing boundary)
def _input_errors() -> tuple[type[BaseException], ...]:
    from suspkin.app.project import ProjectError
    from suspkin.clearance.scene import EnvelopeError
    from suspkin.design.problem import DesignInputError
    from suspkin.forces.cases import LoadCaseError
    from suspkin.model.hardpoints import HardpointError
    from suspkin.vehicle.model import VehicleError
    from suspkin.arb.model import ARBError
    from suspkin.compliance.model import ComplianceError
    return (ARBError, ComplianceError, ProjectError, EnvelopeError, DesignInputError, LoadCaseError, HardpointError, VehicleError, KeyError,
            ValueError, OSError)


# ------------------------------------------------------------------------------------------------ requests

@dataclass(frozen=True)
class SweepRequest:
    """Single-corner sweep (``suspkin.sweep``): ``axle`` front | rear (its left corner), ``bump`` and ``steer``
    (start, stop, step) mm; ``steer`` None = no rack sweep."""

    axle: str = "front"
    bump: tuple[float, float, float] = (-30.0, 30.0, 5.0)
    steer: tuple[float, float, float] | None = None
    label: str = ""


@dataclass(frozen=True)
class VehicleMotionRequest:
    """Full-vehicle motion grid (``suspkin.vehicle.motion_sweep``): ``axes`` {heave | roll | pitch | rack: values}
    (heave mm body up +, roll deg right down +, pitch deg nose down +, rack mm +y); ``base`` the other motion
    values; ``gradients`` adds d/d(motion) channels; ``roll_stiffness`` adds the static roll-stiffness split and
    roll gradient (forces-branch vehicle parameters, project ``vehicle`` overrides, optional ``load_cases`` name
    whose vehicle block is used); ``channels`` keeps only those channel names (None = all)."""

    axes: Mapping[str, Sequence[float]] = field(default_factory=lambda: {"roll": [0.0]})
    base: Mapping[str, float] = field(default_factory=dict)
    gradients: bool = True
    roll_stiffness: bool = False
    load_cases: str | None = None
    channels: Sequence[str] | None = None
    label: str = ""


@dataclass(frozen=True)
class LoadsRequest:
    """Quasi-static loads (``suspkin.forces``) of a named load-case file on the project's axles."""

    cases: str = ""
    axles: Sequence[str] | None = None
    idealisation: str = "truss"
    envelope: bool = False
    label: str = ""


@dataclass(frozen=True)
class DesignRequest:
    """Design from targets (``suspkin.design.run_design``) of a named problem file."""

    problem: str = ""
    multistart: int | None = None
    seed: int | None = None
    method: str | None = None
    label: str = ""


@dataclass(frozen=True)
class ToleranceRequest:
    """Tolerance stack-up (``suspkin.tolerance``) of a named spec on its axle; ``mc`` samples (None = the file's,
    0 = none)."""

    spec: str = ""
    mc: int | None = None
    label: str = ""


@dataclass(frozen=True)
class ClearanceRequest:
    """Clearance sweep (``suspkin.clearance``) of an axle's left corner with a named envelope (None = defaults)."""

    axle: str = "front"
    envelope: str | None = None
    bump: tuple[float, float, float] | None = None
    steer: tuple[float, float, float] | None = None
    label: str = ""


@dataclass(frozen=True)
class ARBRequest:
    """Anti-roll bar study (``suspkin.arb.study``) of a named ``arb_studies`` file: ``options`` (None = all) by name;
    ``loads`` adds the drop-link forces of the study's load cases."""

    study: str = ""
    options: Sequence[str] | None = None
    loads: bool = True
    label: str = ""


@dataclass(frozen=True)
class ComplianceRequest:
    """Compliance study (``suspkin.compliance``) of a named ``compliance_studies`` file: ``axles`` (None = the
    file's), ``curves`` adds the kinematic + compliant curves of the load cases."""

    study: str = ""
    axles: Sequence[str] | None = None
    curves: bool = True
    label: str = ""


# ------------------------------------------------------------------------------------------------ common

def _files(project: Project, extra: Mapping[str, Path]) -> dict[str, dict[str, str]]:
    out = {}
    for role, p in {**{f"corners.{k}": v for k, v in project.corners.items()}, **extra}.items():
        p = Path(p)
        out[role] = {"path": str(p), "sha256": file_sha256(p) if p.is_file() else "missing"}
    return out


def _inputs(kind: str, project: Project, request: Any, extra_files: Mapping[str, Path]) -> tuple[dict, str]:
    req = asdict(request)
    label = req.pop("label", "")
    files = _files(project, extra_files)
    hashed = {"kind": kind, "request": req, "project": project.fingerprint(),
              "files": {k: v["sha256"] for k, v in files.items()}}
    inputs = {"kind": kind, "request": req, "label": label, "project": project.fingerprint(), "files": files}
    return inputs, inputs_hash(hashed)


def _run(cls: type[RunResult], project: Project, request: Any, extra_files: Mapping[str, Path],
         body: Callable[[RunResult, Reporter, Timer], None], progress: Any, cancel: Any) -> RunResult:
    try:
        inputs, h = _inputs(cls.kind, project, request, extra_files)
    except OSError as exc:
        return cls(inputs={"request": asdict(request)}, overall_status=RUN_INPUT_ERROR, message=str(exc))
    res = cls(inputs=inputs, inputs_hash=h, label=getattr(request, "label", ""))
    tm = Timer()
    rep = Reporter(progress, cancel)
    try:
        rep.report(0.0, f"{cls.kind}: start")
        body(res, rep, tm)
        rep.report(1.0, f"{cls.kind}: done")
    except RunCancelled:
        res.overall_status, res.message = RUN_CANCELLED, "cancelled by the caller"
        res.outputs, res.status, res.placards = {}, [], []
    except _input_errors() as exc:
        res.overall_status, res.message = RUN_INPUT_ERROR, f"{type(exc).__name__}: {exc}"
        res.outputs, res.status, res.placards = {}, [], []
    res.timings = tm.done()
    return res


def _overall(status: Sequence[str]) -> str:
    if not status:
        return RUN_FAILED
    ok = sum(s == Status.OK.value for s in status)
    return RUN_OK if ok == len(status) else (RUN_PARTIAL if ok else RUN_FAILED)


def _named(project: Project, section: str, name: str | None) -> Path:
    block = getattr(project, section)
    if name is None or name == "":
        if len(block) == 1:
            name = next(iter(block))
        else:
            raise KeyError(f"{section}: name one of {sorted(block)}")
    if name not in block:
        raise KeyError(f"{section}: '{name}' is not in the project (known: {sorted(block)})")
    v = block[name]
    return Path(v["file"]) if isinstance(v, Mapping) else Path(v)


# ------------------------------------------------------------------------------------------------ sweep

def run_sweep(project: Project, request: SweepRequest, progress: Any = None, cancel: Any = None) -> SweepRunResult:
    """Single-corner bump (× rack) sweep of an axle's left corner; outputs are the sweep table's columns, one
    entry per row (dims ['row']), rows ordered by rack then bump."""
    from suspkin.sweeps import sweep

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        if request.axle not in project.corners:
            raise KeyError(f"axle must be one of {sorted(project.corners)}")
        from suspkin.model.hardpoints import load_hardpoints
        from suspkin.outputs.instant import anti_config_from_vehicle
        from suspkin.alignment.apply import project_aligned, project_files
        hf = load_hardpoints(project.corners[request.axle])
        anti = anti_config_from_vehicle({**(hf.vehicle or {}), **(project.vehicle or {})})   # project on top
        src = project_files(project)[request.axle] if project_aligned(project) else project.corners[request.axle]
        t = sweep(src, bump=request.bump, steer=request.steer,
                  progress=rep.sub(0.0, 0.95).hook, anti=anti or False)
        tm.lap("solve_s")
        res.outputs = {k: np.asarray(v, float) for k, v in t.columns.items()}
        res.dims = {k: ["row"] for k in res.outputs}
        res.axes = {"row": list(range(len(t)))}
        res.status = [s.value for s in t.status]
        res.placards = list(t.placards)
        res.meta = {"table_meta": dict(t.meta), "units": {k: t.units.get(k, "") for k in t.columns}}
        res.overall_status = _overall(res.status)
    return _run(SweepRunResult, project, request, {}, body, progress, cancel)  # type: ignore[return-value]


# ------------------------------------------------------------------------------------------------ vehicle

def project_vehicle(project: Project):  # noqa: ANN201
    """The project's ``VehicleModel`` (c-factor and reference point from the project vehicle block), with its active
    alignment setup applied (``suspkin.alignment.apply``)."""
    from suspkin.alignment.apply import project_aligned, project_files
    from suspkin.vehicle import build_vehicle
    v = project.vehicle
    f, r = project.corners["front"], project.corners["rear"]
    if project_aligned(project):
        a = project_files(project)
        f, r = a["front"], a["rear"]
    return build_vehicle(f, r, c_factor=v.get("c_factor_mm_per_rev"), ref_point=v.get("ref_point_mm"),
                         name=project.name)


def run_vehicle_motion(project: Project, request: VehicleMotionRequest, progress: Any = None,
                       cancel: Any = None) -> VehicleMotionResult:
    """Full-vehicle grid of body motions; every channel as an array over the grid (dims = the axis names in
    request order), statuses and placards per grid point (C order), plus the roll-stiffness scalars."""
    from suspkin.vehicle import MOTION_VARS, VehicleMotion, anti_config_for, motion_sweep, pose_channels

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        vm = project_vehicle(project)
        tm.lap("build_s")
        b = dict(request.base)
        unknown = set(b) - set(MOTION_VARS)
        if unknown:
            raise KeyError(f"base: unknown motion variables {sorted(unknown)}")
        base = VehicleMotion(b.get("heave", 0.0), b.get("roll", 0.0), b.get("pitch", 0.0), b.get("rack", 0.0))
        grid = motion_sweep(vm, request.axes, base, progress=rep.sub(0.0, 0.7).hook)
        tm.lap("solve_s")
        anti = anti_config_for(vm, {k: v for k, v in project.vehicle.items() if k == "cg_height_mm"})
        idxs = grid.indices()
        rows: dict[tuple[int, ...], dict[str, float]] = {}
        sub = rep.sub(0.7, 0.95)
        for n, i in enumerate(idxs):
            sub.hook(n, len(idxs), f"outputs {i}")
            rows[i] = pose_channels(grid.poses[i], anti, gradients=request.gradients)
        tm.lap("outputs_s")
        names = sorted({k for r in rows.values() for k in r})
        if request.channels is not None:
            names = [k for k in names if k in set(request.channels)]
        shape = grid.shape
        dims = list(grid.axes)
        res.outputs = {}
        for k in names:
            a = np.full(shape, np.nan)
            for i, r in rows.items():
                a[i] = r.get(k, np.nan)
            res.outputs[k] = a
        for v, vals in grid.axes.items():
            res.outputs[f"{v}_{'mm' if v in ('heave', 'rack') else 'deg'}"] = np.array(vals, float)
        res.dims = {k: dims for k in names}
        res.dims.update({f"{v}_{'mm' if v in ('heave', 'rack') else 'deg'}": [v] for v in grid.axes})
        res.axes = {k: list(v) for k, v in grid.axes.items()}
        res.status = [grid.poses[i].status.value for i in idxs]
        res.placards = ["; ".join(grid.poses[i].placards) for i in idxs]
        res.meta = {"vehicle": vm.summary(), "base_motion": base.to_dict(),
                    "anti": None if anti is None else list(asdict(anti).items()),
                    "conventions": "ISO 8855 body frame; heave + body up; roll + right side down; pitch + nose down; "
                                   "rack + toward +y; rigid tyres; corner channels FL./FR./RL./RR., axle front./rear."}
        if request.roll_stiffness:
            from suspkin.vehicle.static import roll_stiffness
            cases_vehicle: dict[str, Any] = {}
            if request.load_cases:
                from suspkin.forces.cases import load_cases
                cases_vehicle.update(load_cases(_named(project, "load_cases", request.load_cases)).vehicle)
            cases_vehicle.update({k: v for k, v in project.vehicle.items() if k in (
                "mass_kg", "cg_height_mm", "front_weight_fraction", "unsprung_mass_front_kg", "unsprung_mass_rear_kg")})
            rates = {ax: project.vehicle[f"spring_rate_{ax}"] for ax in ("front", "rear")
                     if f"spring_rate_{ax}" in project.vehicle}
            tyre = project.vehicle.get("tyre_vertical_stiffness_N_per_mm")       # project override (review #6)
            rs = roll_stiffness(vm, cases_vehicle, rates or None, tyre_rate=None if tyre is None else float(tyre))
            for k, v in rs.to_dict().items():
                if isinstance(v, float):
                    res.outputs[k] = np.array(v)
                    res.dims[k] = []
            res.meta["roll_stiffness"] = {"warnings": rs.warnings, "sources": rs.sources}
            tm.lap("roll_stiffness_s")
        res.overall_status = _overall(res.status)
    extra = {}
    if request.load_cases:
        try:
            extra["load_cases"] = _named(project, "load_cases", request.load_cases)
        except KeyError:
            pass
    return _run(VehicleMotionResult, project, request, extra, body, progress, cancel)  # type: ignore[return-value]


# ------------------------------------------------------------------------------------------------ loads

def run_loads(project: Project, request: LoadsRequest, progress: Any = None, cancel: Any = None) -> LoadsResult:
    """Load cases on the project's axles: one output row per case × corner × pose (labels case, corner,
    pose_source); member axial forces and pickup forces as ``member.<name>.axial_N`` / ``pickup.<label>.F*_N``."""
    from suspkin.forces.cases import axle_from_file, load_cases, run_cases, vehicle_from
    from suspkin.model.hardpoints import load_hardpoints
    from suspkin.outputs.transmission import transmission_config

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        path = _named(project, "load_cases", request.cases)
        cf = load_cases(path)
        from suspkin.forces.axle_loads import axle_from_axle_file
        from suspkin.vehicle.model import is_axle_file
        from suspkin.alignment.apply import project_files
        files = project_files(project)            # the active alignment setup; the project's spring rates per axle
        axles = {ax: (axle_from_axle_file(p, name=ax) if is_axle_file(p) else
                      axle_from_file(files[ax], project.vehicle.get(f"spring_rate_{ax}")))
                 for ax, p in project.corners.items()}         # an axle file is an axle-level end (parity 2)
        over = {k: v for k, v in project.vehicle.items() if k not in ("c_factor_mm_per_rev", "ref_point_mm",
                                                                      "spring_rate_front", "spring_rate_rear",
                                                                      "tyre_vertical_stiffness_N_per_mm")}
        veh = vehicle_from({**cf.vehicle, **over}, axles)
        tc = {an: transmission_config(cf.placards, a.hardpoint_file.vehicle if a.hardpoint_file else None,
                                      source="cases file placards" if cf.placards else "vehicle block")
              for an, a in axles.items()}
        tm.lap("build_s")
        run = run_cases(axles, veh, cf.cases, cf.envelope if request.envelope else None,
                        only_axles=list(request.axles) if request.axles else None,
                        idealisation=request.idealisation, progress=rep.sub(0.0, 0.95).hook, transmission=tc)
        tm.lap("solve_s")
        rows = run.results + run.failed
        cols: dict[str, list[float]] = {}
        n = len(rows)

        def put(k: str, i: int, v: float) -> None:
            cols.setdefault(k, [math.nan] * n)[i] = float(v)
        for i, r in enumerate(rows):
            L = r.loads
            put("loads.bump_mm", i, r.bump_mm)
            put("loads.rack_mm", i, r.rack_mm)
            f = r.tyre.load.force
            put("loads.tyre_Fx_N", i, f[0])
            put("loads.tyre_Fy_N", i, f[1])
            put("loads.tyre_Fz_N", i, f[2])
            put("loads.solved", i, 1.0 if L.ok else 0.0)
            put("loads.transmission_min_deg", i, L.transmission_min_deg)
            if not L.ok:
                continue
            put("loads.spring_force_compression_N", i, L.spring_force_compression_N)
            put("loads.rack_force_N", i, L.rack_force_N if L.rack_force_N is not None else math.nan)
            for mf in L.members:
                if mf.kind != "body":
                    put(f"member.{mf.name}.axial_N", i, mf.axial_N)
            for pk in L.pickups[L.idealisation]:
                for c, ax in zip(pk.force_N, "xyz"):
                    put(f"pickup.{pk.label}.F{ax}_N", i, c)
            if L.ok:
                for name, val in L.extras.items():   # topology quantities (MacPherson strut side load, axle springs)
                    put(f"quantity.{name}", i, val)
        for k in cols:
            if len(cols[k]) < n:
                cols[k] += [math.nan] * (n - len(cols[k]))
        res.outputs = {k: np.array(v, float) for k, v in cols.items()}
        res.dims = {k: ["row"] for k in res.outputs}
        res.axes = {"row": list(range(n))}
        res.labels = {"case": [r.case for r in rows], "corner": [r.corner for r in rows],
                      "pose_source": [r.pose_source for r in rows]}
        res.status = [r.loads.status.value for r in rows]
        res.placards = [";".join(r.loads.placards) for r in rows]
        res.meta = {"vehicle": run.vehicle.to_dict(), "idealisation": request.idealisation,
                    "envelope": {k: {i: asdict(e) for i, e in d.items()} for k, d in run.envelope.items()}}
        res.overall_status = _overall(res.status)
    extra = {}
    try:
        extra["load_cases"] = _named(project, "load_cases", request.cases)
    except KeyError:
        pass
    return _run(LoadsResult, project, request, extra, body, progress, cancel)  # type: ignore[return-value]


# ------------------------------------------------------------------------------------------------ design

def run_design(project: Project, request: DesignRequest, progress: Any = None, cancel: Any = None
               ) -> DesignRunResult:
    """Design from targets of a named problem; variables, targets, constraints and reported outputs as arrays
    with labels; ``meta`` holds the moves, warnings and the design status."""
    from suspkin.design import run_design as _rd

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        path = _named(project, "design_problems", request.problem)
        rep.report(0.05, "design: solving (cancellation is checked after the optimisation)")
        d = _rd(path, request.multistart, request.seed, request.method)
        tm.lap("solve_s")
        rep.report(0.95, "design: collecting")
        res.outputs = {
            "design.variable_before_mm": np.array([m.before for m in d.moves], float),
            "design.variable_after_mm": np.array([m.after for m in d.moves], float),
            "design.variable_lower_mm": np.array([m.lo for m in d.moves], float),
            "design.variable_upper_mm": np.array([m.hi for m in d.moves], float),
            "design.target_value": np.array([t.target for t in d.targets], float),
            "design.target_tolerance": np.array([t.tolerance for t in d.targets], float),
            "design.target_before": np.array([t.before for t in d.targets], float),
            "design.target_after": np.array([t.after for t in d.targets], float),
            "design.constraint_before": np.array([c.value_before for c in d.constraints], float),
            "design.constraint_after": np.array([c.value_after for c in d.constraints], float),
            "design.constraint_multiplier": np.array([c.multiplier for c in d.constraints], float),
            "design.output_before": np.array([o[2] for o in d.outputs], float),
            "design.output_after": np.array([o[3] for o in d.outputs], float),
            "design.objective": np.array(d.best.f if d.best is not None else math.nan),
            "design.kkt_residual": np.array(d.best.kkt_residual if d.best is not None else math.nan),
            "design.n_evaluations": np.array(float(d.n_evaluations)),
        }
        res.dims = {k: (["variable"] if "variable" in k else ["target"] if "target" in k else
                        ["constraint"] if "constraint" in k else ["output"] if "output_" in k else [])
                    for k in res.outputs}
        res.labels = {"variable": [m.label for m in d.moves], "target": [f"{t.group}:{t.name}" for t in d.targets],
                      "constraint": [c.name for c in d.constraints], "output": [o[0] for o in d.outputs],
                      "output_unit": [o[1] for o in d.outputs]}
        res.status = [d.status.value]
        res.placards = list(d.warnings)
        res.message = d.message
        res.meta = {"design_status": d.status.value, "moves": [asdict(m) for m in d.moves], "rho": d.rho,
                    "report_markdown": d.to_markdown()}
        res.overall_status = {"CONVERGED": RUN_OK, "TARGETS_NOT_MET": RUN_PARTIAL}.get(d.status.value, RUN_FAILED)
    extra = {}
    try:
        extra["design_problem"] = _named(project, "design_problems", request.problem)
    except KeyError:
        pass
    return _run(DesignRunResult, project, request, extra, body, progress, cancel)  # type: ignore[return-value]


# ------------------------------------------------------------------------------------------------ tolerance

def run_tolerance(project: Project, request: ToleranceRequest, progress: Any = None, cancel: Any = None
                  ) -> ToleranceResult:
    """Tolerance stack-up, Monte Carlo check and allocation; arrays indexed [output, travel(, coordinate)]
    with labels output / travel / coordinate / point."""
    from suspkin.model import build_corner, load_hardpoints
    from suspkin.tolerance import allocate, load_tolerances, monte_carlo, stack_up

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        if request.spec not in project.tolerance_specs:
            raise KeyError(f"tolerance_specs: '{request.spec}' is not in the project "
                           f"(known: {sorted(project.tolerance_specs)})")
        spec_e = project.tolerance_specs[request.spec]
        from suspkin.alignment.apply import project_files
        hf = project_files(project)[spec_e["axle"]]               # the active alignment setup
        hp = next((c for c in hf.corners.values() if c.side == "left" and not c.mirrored),
                  next(iter(hf.corners.values())))
        model = build_corner(hp)
        spec = load_tolerances(spec_e["file"], hp, model.drivers)
        st = stack_up(hp, spec, model.drivers)
        tm.lap("stack_up_s")
        rep.report(0.2, "tolerance: stack-up done")
        n = spec.mc_n if request.mc is None else int(request.mc)
        mc = monte_carlo(st, n, progress=rep.sub(0.2, 0.9).hook) if n > 0 else None
        tm.lap("monte_carlo_s")
        al = allocate(st) if spec.allowed else None
        tm.lap("allocation_s")
        res.outputs = {"tolerance.nominal": st.nominal, "tolerance.worst_case": st.worst_case,
                       "tolerance.rss": st.rss, "tolerance.sensitivity": st.S,
                       "tolerance.tolerance_mm": np.asarray(spec.t, float)}
        res.dims = {"tolerance.nominal": ["output", "travel"], "tolerance.worst_case": ["output", "travel"],
                    "tolerance.rss": ["output", "travel"], "tolerance.sensitivity": ["output", "travel", "coordinate"],
                    "tolerance.tolerance_mm": ["coordinate"]}
        if mc is not None:
            res.outputs.update({"tolerance.mc_sample_std": mc.sample_std, "tolerance.mc_linear_std": mc.linear_std,
                                "tolerance.mc_nonlinearity": mc.nonlinearity_ratio})
            res.dims.update({k: ["output", "travel"] for k in ("tolerance.mc_sample_std", "tolerance.mc_linear_std",
                                                               "tolerance.mc_nonlinearity")})
        res.labels = {"output": list(spec.outputs), "travel": [str(k) for k in spec.travel],
                      "coordinate": list(spec.labels)}
        if al is not None:
            res.outputs.update({"tolerance.allocation_given_mm": al.given, "tolerance.allocation_alone_mm": al.alone,
                                "tolerance.allocation_scale": np.array(al.scale)})
            res.dims.update({"tolerance.allocation_given_mm": ["point"], "tolerance.allocation_alone_mm": ["point"],
                             "tolerance.allocation_scale": []})
            if al.balanced is not None:
                res.outputs["tolerance.allocation_balanced_mm"] = al.balanced
                res.dims["tolerance.allocation_balanced_mm"] = ["point"]
            res.labels["point"] = list(al.points)
        res.status = [s.value for s in st.status]
        res.placards = ["" for _ in st.status]
        res.meta = {"assumptions": list(spec.assumptions), "mc_samples": n,
                    "mc_failed": None if mc is None else mc.n_failed}
        res.overall_status = _overall(res.status)
    extra = {}
    if request.spec in project.tolerance_specs:
        extra["tolerance_spec"] = project.tolerance_specs[request.spec]["file"]
    return _run(ToleranceResult, project, request, extra, body, progress, cancel)  # type: ignore[return-value]


# ------------------------------------------------------------------------------------------------ clearance

def run_clearance(project: Project, request: ClearanceRequest, progress: Any = None, cancel: Any = None
                  ) -> ClearanceRunResult:
    """Clearance sweep: ``clearance.<pair>`` and ``clearance.min_mm`` over (rack, bump), pair minima with labels."""
    from suspkin.clearance import clearance_sweep

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        if request.axle not in project.corners:
            raise KeyError(f"axle must be one of {sorted(project.corners)}")
        env = None if request.envelope is None else _named(project, "clearance_envelopes", request.envelope)
        from suspkin.vehicle.model import is_axle_file
        level = is_axle_file(project.corners[request.axle])
        if level:                      # an axle-level end: heave x roll (parity 2); bump = heave, steer = roll
            from suspkin.clearance.axle import axle_clearance_sweep
            r = axle_clearance_sweep(project.corners[request.axle], env, request.bump, request.steer)
        else:
            from suspkin.alignment.apply import project_files
            r = clearance_sweep(project_files(project)[request.axle], env, request.bump, request.steer,
                                progress=rep.sub(0.0, 0.95).hook)          # the active alignment setup
        tm.lap("solve_s")
        res.outputs = {f"clearance.{p.name}": r.table[p.name] for p in r.pairs}
        res.outputs["clearance.min_mm"] = r.min_map()
        ax = ["roll_deg", "heave_mm"] if level else ["rack_mm", "bump_mm"]
        res.dims = {k: ax for k in res.outputs}
        res.outputs["clearance.pair_min_mm"] = np.array([x.min_mm for x in r.results], float)
        res.outputs["clearance.pair_required_mm"] = np.array([x.required_mm for x in r.results], float)
        res.dims["clearance.pair_min_mm"] = res.dims["clearance.pair_required_mm"] = ["pair"]
        res.axes = ({"roll_deg": list(r.racks), "heave_mm": list(r.bumps)} if level else
                    {"rack_mm": list(r.racks), "bump_mm": list(r.bumps)})
        res.labels = {"pair": [x.pair for x in r.results]}
        res.status = [s.value for row in r.status for s in row]
        res.placards = [""] * len(res.status)
        res.meta = {"clashes": [x.pair for x in r.clashes], "violations": [x.pair for x in r.violations],
                    "assumptions": list(r.envelope.assumptions), "table_meta": dict(r.meta)}
        res.overall_status = _overall(res.status)
    extra = {}
    if request.envelope is not None:
        try:
            extra["envelope"] = _named(project, "clearance_envelopes", request.envelope)
        except KeyError:
            pass
    return _run(ClearanceRunResult, project, request, extra, body, progress, cancel)  # type: ignore[return-value]


def run_arb(project: Project, request: ARBRequest, progress: Any = None, cancel: Any = None) -> ARBRunResult:
    """ARB study: one entry per option (dims ['option'], labels option names); per axle ``arb.<axle>_<quantity>``
    and the vehicle roll numbers ``arb.<quantity>`` (registry, docs/CHANNELS.md). Placards per option."""
    from suspkin.arb.study import load_arb_study, run_arb_study

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        st = load_arb_study(_named(project, "arb_studies", request.study))
        tm.lap("build_s")
        rows = run_arb_study(st, list(request.options) if request.options is not None else None, loads=request.loads,
                             progress=rep.sub(0.0, 0.95).hook)
        tm.lap("solve_s")
        n = len(rows)
        cols: dict[str, list[float]] = {}

        def put(k: str, i: int, v: Any) -> None:
            cols.setdefault(k, [math.nan] * n)[i] = float(v)
        for i, r in enumerate(rows):
            for k in ("target_front_Nm_per_deg", "target_rear_Nm_per_deg", "spring_front_N_per_mm",
                      "spring_rear_N_per_mm"):
                put(f"arb.{k}", i, getattr(r, k))
            for ax, d in r.axle.items():
                for k, v in d.items():
                    put(f"arb.{ax}_{k}", i, v)
                put(f"arb.{ax}_drop_link_max_abs_N", i, r.drop_link.get(f"{ax}_max_abs_N", math.nan))
            for k, v in r.roll.items():
                put(f"arb.{k}", i, v)
        res.outputs = {k: np.array(v, float) for k, v in cols.items()}
        res.dims = {k: ["option"] for k in res.outputs}
        res.axes = {"option": list(range(n))}
        res.labels = {"option": [r.name for r in rows]}
        res.status = [Status.OK.value if not r.drop_link.get("failed_solves") else Status.SUBROUTINE_FAILED.value
                      for r in rows]
        res.placards = ["; ".join(r.placards) for r in rows]
        res.meta = {"study": str(st.path), "sources": [r.source for r in rows],
                    "drop_link_cases": [{k: v for k, v in r.drop_link.items() if k.endswith("_case")} for r in rows],
                    "assumptions": {ax: list(b.assumptions) for ax, b in st.bars.items()},
                    "conventions": "bar options at the wheels (axle roll stiffness the bar adds, N·m/deg); bar "
                                   "stiffness at the bar end to end; R_A one-sided deg/mm (left template)"}
        res.overall_status = _overall(res.status)
    try:
        extra = {"arb_study": _named(project, "arb_studies", request.study)}
    except KeyError:
        extra = {}
    return _run(ARBRunResult, project, request, extra, body, progress, cancel)  # type: ignore


def run_compliance(project: Project, request: ComplianceRequest, progress: Any = None,
                   cancel: Any = None) -> ComplianceRunResult:
    """Compliance study (``suspkin.compliance.study``): per axle the compliance coefficients, the per-element
    ranking and the required stiffness (dims ['axle'] or ['axle', 'element']), and the kinematic + compliant curves
    of each load case (dims ['axle', 'case', 'bump'])."""
    from suspkin.compliance.study import compliance_run_arrays, load_compliance_study, run_compliance_study

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        st = load_compliance_study(_named(project, "compliance_studies", request.study))
        tm.lap("build_s")
        out = run_compliance_study(st, list(request.axles) if request.axles is not None else None,
                                   curves=request.curves, progress=rep.sub(0.0, 0.95).hook)
        tm.lap("solve_s")
        arr = compliance_run_arrays(out)
        res.outputs, res.dims, res.axes, res.labels = arr["outputs"], arr["dims"], arr["axes"], arr["labels"]
        res.status, res.placards = arr["status"], arr["placards"]
        res.meta = arr["meta"]
        res.overall_status = _overall(res.status)
    try:
        extra = {"compliance_study": _named(project, "compliance_studies", request.study)}
    except KeyError:
        extra = {}
    return _run(ComplianceRunResult, project, request, extra, body, progress, cancel)  # type: ignore


@dataclass(frozen=True)
class DiagnosticsRequest:
    """Setup checker on the project's car (``suspkin.diagnostics``): ``preset`` fs | club_race | road (None: the
    vehicle category, else fs); ``thresholds`` a YAML of overrides (relative to the project; None: the project's
    ``check_thresholds``); ``only`` a subset of check ids; ``corners`` False for the vehicle checks only;
    ``axles`` also check the project's axle-topology files."""

    preset: str | None = None
    thresholds: str | None = None
    only: tuple[str, ...] | None = None
    corners: bool = True
    axles: bool = True
    label: str = ""


@dataclass(frozen=True)
class AxleRequest:
    """Heave × roll sweep of an axle-topology file of the project (``axles`` section): ``axle`` its name,
    ``heave`` (start, stop, step) mm, ``roll`` (start, stop, step) deg of body roll or None."""

    axle: str = ""
    heave: tuple[float, float, float] = (-30.0, 30.0, 10.0)
    roll: tuple[float, float, float] | None = None
    label: str = ""


SEVERITY_LEVEL = {"info": 0.0, "warning": 1.0, "critical": 2.0}


def run_diagnostics(project: Project, request: DiagnosticsRequest, progress: Any = None,
                    cancel: Any = None) -> DiagnosticsRunResult:
    """Setup checker: one entry per finding (dims ['finding'], labels '<check id> <corner> <pose>'): the measured
    value (``diagnostics.measured``, NaN when not numeric) and the severity level (``diagnostics.severity``: 0 info,
    1 warning, 2 critical); scalars ``diagnostics.n_critical`` / ``n_warning`` / ``n_info`` / ``n_checks``. The full
    findings (why, remedies, threshold, theory reference) are in ``meta['findings']``."""
    from suspkin.diagnostics import diagnose_axle, diagnose_vehicle
    from suspkin.diagnostics.run import validate_check_ids

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        validate_check_ids(request.only)              # an unknown id is an input error (review general #4)
        th = request.thresholds
        if th is None and project.raw.get("check_thresholds"):
            th = project.raw["check_thresholds"]
        thp = None if th is None else (project.base_dir / th)
        from suspkin.alignment.apply import project_aligned, project_files
        cf = project_files(project) if project_aligned(project) else project.corners
        r = diagnose_vehicle(cf["front"], cf["rear"], request.preset, thp,
                             dict(project.vehicle), request.only, request.corners)
        rep.report(0.8, "vehicle and corners checked")
        if request.axles:
            for name, path in project.axles.items():
                r.merge(diagnose_axle(path, request.preset or r.meta.get("preset"), thp, request.only))
        tm.lap("check_s")
        fs = r.sorted()
        n = len(fs)
        res.outputs = {"diagnostics.measured": np.array([f.measured if isinstance(f.measured, (int, float)) and not
                                                         isinstance(f.measured, bool) else math.nan for f in fs], float),
                       "diagnostics.severity": np.array([SEVERITY_LEVEL[f.severity] for f in fs], float),
                       "diagnostics.n_critical": np.array(float(len(r.by_severity("critical")))),
                       "diagnostics.n_warning": np.array(float(len(r.by_severity("warning")))),
                       "diagnostics.n_info": np.array(float(len(r.by_severity("info")))),
                       "diagnostics.n_checks": np.array(float(len(r.evaluated)))}
        res.dims = {k: (["finding"] if k in ("diagnostics.measured", "diagnostics.severity") else [])
                    for k in res.outputs}
        res.axes = {"finding": list(range(n))}
        res.labels = {"finding": [f"{f.id} {f.where.get('corner', '')} {f.where.get('pose', '')}".strip() for f in fs]}
        res.status = [Status.OK.value] * n
        res.placards = [f"{f.severity}: {f.title}" for f in fs]
        res.meta = {"findings": [f.to_dict() for f in fs], "skipped": dict(r.skipped), "evaluated": list(r.evaluated),
                    "preset": r.meta.get("preset"), "worst": r.worst}
        res.overall_status = RUN_OK
    extra = {}
    if request.thresholds:
        extra["thresholds"] = project.base_dir / request.thresholds
    for k, v in project.axles.items():
        extra[f"axles.{k}"] = v
    return _run(DiagnosticsRunResult, project, request, extra, body, progress, cancel)  # type: ignore


def run_axle(project: Project, request: AxleRequest, progress: Any = None, cancel: Any = None) -> AxleRunResult:
    """Axle-topology sweep (``suspkin.topology.axle.axle_sweep``): the ``AXLE_UNITS`` columns as ``axle.<column>``,
    one entry per row (dims ['row'], rows ordered by roll then heave)."""
    from suspkin.topology.axle import axle_sweep, build_axle, load_axle

    def body(res: RunResult, rep: Reporter, tm: Timer) -> None:
        path = _named(project, "axles", request.axle or None)
        m = build_axle(load_axle(path))
        tm.lap("build_s")
        t = axle_sweep(m, heave=request.heave, roll=request.roll, progress=rep.sub(0.0, 0.95).hook)
        tm.lap("solve_s")
        res.outputs = {f"axle.{k}": np.asarray(v, float) for k, v in t.columns.items()}
        res.dims = {k: ["row"] for k in res.outputs}
        res.axes = {"row": list(range(len(t)))}
        res.status = [s.value for s in t.status]
        res.placards = list(t.placards)
        res.meta = {"table_meta": dict(t.meta), "units": dict(t.units), "topology": m.topology_name}
        res.overall_status = _overall(res.status)
    try:
        extra = {"axle": _named(project, "axles", request.axle or None)}
    except KeyError:
        extra = {}
    return _run(AxleRunResult, project, request, extra, body, progress, cancel)  # type: ignore


RUNNERS: dict[str, tuple[Callable[..., RunResult], type]] = {
    "sweep": (run_sweep, SweepRequest), "vehicle_motion": (run_vehicle_motion, VehicleMotionRequest),
    "loads": (run_loads, LoadsRequest), "design": (run_design, DesignRequest),
    "tolerance": (run_tolerance, ToleranceRequest), "clearance": (run_clearance, ClearanceRequest),
    "arb": (run_arb, ARBRequest), "compliance": (run_compliance, ComplianceRequest),
    "diagnostics": (run_diagnostics, DiagnosticsRequest), "axle": (run_axle, AxleRequest)}
__all__ = ["SweepRequest", "VehicleMotionRequest", "LoadsRequest", "DesignRequest", "ToleranceRequest",
           "ClearanceRequest", "run_sweep", "run_vehicle_motion", "run_loads", "run_design", "run_tolerance",
           "run_clearance", "project_vehicle", "RUNNERS", "RUN_OK", "ARBRequest", "ComplianceRequest", "run_arb",
           "DiagnosticsRequest", "AxleRequest", "run_diagnostics", "run_axle",
           "run_compliance"]
