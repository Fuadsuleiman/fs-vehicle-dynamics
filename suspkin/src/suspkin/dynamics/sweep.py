"""Setup sweeps: run one parameter over a list of values (e.g. front ARB 0, 150, 300 N·m/deg, or spring 30 and 35
N/mm) on a track, in parallel worker processes, and store every run so the app can compare them."""
from __future__ import annotations

import os
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any, Callable, Sequence

from suspkin.dynamics.setup import Setup, setup_from_dict


def track_from_spec(spec: dict[str, Any]) -> Any:
    """A track from a JSON-able spec: {"kind": "accel" | "skidpad" | "csv" | "points" | "endurance" | "bump" | "kerb" |
    "sine" | "straight" | "circle" | "rig4", …parameters}. ``line: "optimised"`` replaces the centreline of a csv,
    points or endurance track by the minimum-curvature line (``dynamics.racing_line``) for a car of half width
    ``car_half_width_m`` (default 0.75 m) plus ``margin_m`` (default 0.3 m). ``road`` puts a list of road features
    on the track (``dynamics.road``); kind ``rig4`` is the 4-post rig (``dynamics.rig``)."""
    if spec.get("kind") == "rig4":
        from suspkin.dynamics.rig import rig_track
        return rig_track(spec)
    t = _base_track(spec)
    if spec.get("line", "centreline") == "optimised":
        if spec.get("kind") not in ("csv", "points", "endurance"):
            raise ValueError("an optimised line is for a drawn, CSV or endurance track")
        from suspkin.dynamics.racing_line import line_track
        t = line_track(t, float(spec.get("car_half_width_m", 0.75)), float(spec.get("margin_m", 0.3)))
    elif spec.get("line", "centreline") != "centreline":
        raise ValueError("line must be centreline or optimised")
    if spec.get("road"):
        from suspkin.dynamics.road import attach
        attach(t, spec["road"])
    return t


def endurance_track_path() -> Path:
    """The bundled example circuit (an invented closed course) for endurance runs."""
    for d in ([Path(os.environ["SUSPKIN_DATA"])] if os.environ.get("SUSPKIN_DATA") else []) + \
            [Path(__file__).resolve().parents[3] / "data"]:
        p = d / "examples" / "tracks" / "endurance_example.csv"
        if p.is_file():
            return p
    raise ValueError("the example endurance track is missing from this installation")


def _base_track(spec: dict[str, Any]) -> Any:
    from suspkin.dynamics import manoeuvres, tracks
    k = spec.get("kind", "skidpad")
    if k in manoeuvres.KINDS:                             # handling manoeuvres (dynamics.manoeuvres)
        return manoeuvres.track(spec)
    if k == "endurance":
        t = tracks.from_csv(spec.get("path") or endurance_track_path(), float(spec.get("width_m", 4.0)),
                            laps=int(spec.get("laps", 3)))
        if not t.closed:
            raise ValueError("endurance needs a closed course (the ends of the centreline must meet)")
        n = int(spec.get("laps", 3))
        t.name = f"Endurance, {n} lap{'s' if n != 1 else ''} of {t.name}"
        return t
    if k == "accel":
        return tracks.acceleration()
    if k == "skidpad":
        return tracks.skidpad()
    if k == "csv":
        return tracks.from_csv(spec["path"], float(spec.get("width_m", 3.0)), laps=int(spec.get("laps", 1)))
    if k == "points":
        return tracks.from_points(spec["xy"], spec.get("width_m", 3.0), spec.get("z"), spec.get("name", "drawn track"),
                                  laps=int(spec.get("laps", 1)))
    if k == "bump":
        return tracks.single_wheel_bump(float(spec.get("height_mm", 30)), float(spec.get("length_m", 0.5)),
                                        speed=float(spec.get("speed", 15)), side=spec.get("side", "left"))
    if k == "kerb":
        return tracks.kerb_strike(float(spec.get("height_mm", 40)), speed=float(spec.get("speed", 12)),
                                  side=spec.get("side", "left"))
    if k == "sine":
        return tracks.sine_road(float(spec.get("amplitude_mm", 10)), float(spec.get("wavelength_m", 5)),
                                spec.get("phase", "in"), speed=float(spec.get("speed", 15)))
    if k in ("straight", "step_steer", "ramp_steer"):
        return tracks.straight(400.0, width_m=400.0, speed=float(spec.get("speed", 15)), name=k)
    if k == "circle":
        return tracks.circle(float(spec.get("radius_m", 20)), laps=int(spec.get("laps", 6)),
                             speed=float(spec.get("speed", 8)))
    raise ValueError(f"unknown track kind '{k}'")


def driver_for(car: Any, spec: dict[str, Any]) -> Any:
    """Open-loop drivers for the rigs (step / ramp steer at constant speed); None = the closed-loop path driver."""
    from suspkin.dynamics.driver import OpenLoop
    k = spec.get("kind")
    v = float(spec.get("speed", 15.0))
    if k == "step_steer":
        r, t0 = float(spec.get("rack_mm", -4.0)), float(spec.get("t0_s", 0.5))
        return OpenLoop(car, rack=lambda t: r if t >= t0 else 0.0, v_target=v)
    if k == "ramp_steer":
        r, T = float(spec.get("rack_mm", -10.0)), float(spec.get("ramp_s", 10.0))
        return OpenLoop(car, rack=lambda t: r * min(t / T, 1.0), v_target=v)
    if k in ("bump", "kerb", "sine", "straight"):
        return OpenLoop(car, rack=lambda t: 0.0, v_target=v)
    return None


def _ground_sampler(meta: dict[str, Any] | None, raw: dict[str, Any], base_dir: str, car: Any, track: Any) -> Any:
    """The ground clearance sampler of a run (``suspkin.ground.simrun``): the points the app sent with the run (the
    open car's, saved or not), else those of the project the setup names; None without points. Never fails a run."""
    from pathlib import Path as _P
    try:
        from suspkin.dynamics.simulate import _road_for
        from suspkin.ground.simrun import GroundSampler, spec_for_project
        spec = (meta or {}).get("ground_clearance")
        if spec is None:
            pj = (raw.get("car") or {}).get("project") if isinstance(raw.get("car"), dict) else None
            if pj:
                pp = _P(str(pj))
                spec = spec_for_project(pp if pp.is_absolute() else _P(base_dir) / pp)
        if not spec or not spec.get("points"):
            return None
        return GroundSampler(spec, car.params.r_cg, _road_for(track))
    except Exception:  # noqa: BLE001 - the clearance channels are an extra: the run goes on without them
        return None


def run_one(raw: dict[str, Any], base_dir: str, track_spec: dict[str, Any], driver: dict[str, Any] | None = None,
            t_max: float = 120.0, store: str | None = None, name: str = "", progress: Callable | None = None,
            cancel: Callable | None = None, loads: bool = True, meta: dict[str, Any] | None = None,
            force: bool = False) -> dict[str, Any]:
    """Build the setup, run it on the track and (optionally) store it: {id, name, status, summary, timing}. With a
    store and ``loads``, the link loads over the run are computed after it and stored with it
    (``dynamics.linkloads``; ``loads`` in the result is their status). ``meta`` is stored with the run (the app's
    statement of which geometry was simulated).

    Before the run the car's geometry is checked (``dynamics.precheck``: static alignment, wheel axis, bump steer,
    corner-map failures): ``GeometryRefused`` unless ``force``, when the issues are recorded as the run's first
    events. A run whose link loads show a link over 100 kN ends as ``model_failed`` naming the corner and the link
    that went first (a blown-up model, not a car that spun)."""
    from suspkin.dynamics import precheck
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.driver import DriverOptions
    from suspkin.dynamics.runs import save_run
    from suspkin.dynamics.simulate import Event, simulate
    s = setup_from_dict(raw, base_dir, raw.get("name", "setup"))
    if not force:
        precheck.check(setup=s)                               # the hardpoints and springs: before the maps
    try:
        car = build_car(s)
    except (RuntimeError, ValueError) as exc:
        hp = precheck.check(setup=s, force=True) if force else []
        if not hp:
            raise
        # run anyway on a car the check refused: the model cannot even stand still on it
        why = " ".join(str(exc).split())
        raise RuntimeError(f"the model failed before the run ({why}): the geometry check's issues are the likely "
                           f"cause: {'; '.join(i['text'] for i in hp[:3])}") from exc
    issues = precheck.check(car, force=force)
    forced = [Event(0.0, "geometry_check", f"run anyway: {i['text']}", "warning") for i in issues]
    if track_spec.get("line") == "optimised" and "car_half_width_m" not in track_spec:
        # the same width the app's track preview uses, so the run drives the line the app drew
        from suspkin.dynamics.racing_line import setup_half_width
        track_spec = {**track_spec, "car_half_width_m": setup_half_width(s)}
    if track_spec.get("kind") == "rig4":                  # the 4-post rig has its own loop (dynamics.rig)
        from suspkin.dynamics.linkloads import LoadRecorder, run_and_store_loads
        from suspkin.dynamics.rig import run_rig
        rec = LoadRecorder(car) if (store and loads) else None
        run = run_rig(car, track_spec, progress, cancel, name=name, samplers=[rec] if rec is not None else [])
        run.events[:0] = forced
        run.meta["track_spec"] = dict(track_spec)
        run.meta.update(meta or {})
        rid = save_run(run, store, s) if store else None
        ld = run_and_store_loads(car, run, rec, store, rid, progress) if (rec is not None and rid) else None
        _link_failure(run, ld, store, rid, s)
        return {"id": rid, "name": run.name, "status": run.status, "summary": run.summary, "timing": run.timing,
                "perf": run.perf, "events": [e.to_dict() for e in run.events], "loads": ld}
    from suspkin.dynamics import manoeuvres
    man = None
    if track_spec.get("kind") in manoeuvres.KINDS and "car_width_m" not in track_spec:
        # the cone lanes are sized from the car's width (the same width the app's preview of the course uses)
        from suspkin.dynamics.racing_line import setup_half_width
        track_spec = {**track_spec, "car_width_m": 2.0 * setup_half_width(s)}
    tr = track_from_spec(track_spec)
    if track_spec.get("kind") == "endurance":
        t_max = max(t_max, min(600.0, tr.timing.get("laps", 1) * tr.length / 7.0 + 20.0))
    drv = driver_for(car, track_spec)
    opts = DriverOptions(**(driver or {}))
    t = float(track_spec.get("t_max", t_max)) if drv is not None else t_max
    if track_spec.get("kind") in manoeuvres.KINDS:
        man = manoeuvres.plan(car, track_spec, tr)
        drv, t = man.driver, man.t_max
        opts = DriverOptions(**{**man.options, **(driver or {})})
        if man.v_target is not None:
            opts.v_target = man.v_target
    if drv is not None and track_spec.get("kind") in ("step_steer", "ramp_steer", "bump", "kerb", "sine", "straight"):
        t = float(track_spec.get("duration_s", 4.0 if track_spec.get("kind") != "ramp_steer" else 12.0))
    from suspkin.dynamics.linkloads import LoadRecorder, run_and_store_loads
    rec = LoadRecorder(car) if (store and loads) else None
    gs = _ground_sampler(meta, raw, base_dir, car, tr)
    samp = ([rec] if rec is not None else []) + ([gs] if gs is not None else [])
    run = simulate(car, tr, drv, t_max=t, driver_options=opts, name=name or f"{tr.name}, {s.name}", progress=progress,
                   cancel=cancel, samplers=samp, **({"stop_on": man.stop_on} if man is not None else {}))
    if man is not None:
        manoeuvres.finish(run, man, car, tr)                  # its numbers: run.summary['manoeuvre']
    if gs is not None:
        from suspkin.ground.simrun import finish as _ground_finish
        _ground_finish(run, gs)
    run.events[:0] = forced
    if tr.info.get("racing_line"):
        step = max(1, len(tr.x) // 1500)                # the line, for the replay
        run.meta["line_xy"] = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(tr.x[::step], tr.y[::step])]
        run.meta["line"] = "optimised"
    run.meta["track_spec"] = dict(track_spec)
    run.meta.update(meta or {})
    rid = save_run(run, store, s) if store else None
    ld = run_and_store_loads(car, run, rec, store, rid, progress) if (rec is not None and rid) else None
    _link_failure(run, ld, store, rid, s)
    return {"id": rid, "name": run.name, "status": run.status, "summary": run.summary, "timing": run.timing,
            "perf": run.perf, "events": [e.to_dict() for e in run.events], "loads": ld}


def _link_failure(run: Any, ld: dict[str, Any] | None, store: str | None, rid: str | None, s: Any) -> None:
    """A link over ``precheck.LINK_MAX_N`` in the run's link loads: the run ends as ``model_failed`` (also a run
    stopped as spun or off track: those forces are not a car's), naming the link that went first; the stored run
    is rewritten."""
    from suspkin.dynamics import precheck
    from suspkin.dynamics.runs import save_run
    from suspkin.dynamics.simulate import Event
    first = (ld or {}).get("link_over")
    if not first or run.status == "cancelled":
        return
    cn, link, t, f = first["corner"], first["link"], first["t"], first["force_N"]
    words = link.replace("_", " ")
    msg = (f"{cn} {words} force {f / 1e3:.0f} kN at {t:.2f} s (over {precheck.LINK_MAX_N / 1e3:g} kN): "
           f"{precheck.failure_hint(cn, link)}. The model failed")
    if run.status == precheck.MODEL_FAILED:
        msg += " (the link went first)"
    else:
        msg += f": the run ended '{run.status.replace('_', ' ')}' with forces that are not a car's"
    run.events.append(Event(t, "model_failed_link", msg, "error"))
    run.status = precheck.MODEL_FAILED
    run.summary["status"] = run.status
    run.summary["model_failed"] = msg
    if store and rid:
        save_run(run, store, s, run_id=rid)


def sweep(setup: Setup, key: str, values: Sequence[Any], track_spec: dict[str, Any], store: str | Path,
          driver: dict[str, Any] | None = None, workers: int | None = None,
          progress: Callable[[float, str], None] | None = None, force: bool = False) -> list[dict[str, Any]]:
    """Run ``setup`` with the dotted ``key`` set to each value, in parallel, storing every run; results in the order
    of ``values``. The geometry check (``dynamics.precheck``) refuses the sweep unless ``force``."""
    import copy

    from suspkin.dynamics.setup import set_value
    jobs = []
    for v in values:
        raw = copy.deepcopy(setup.raw)
        set_value(raw, key, v)
        raw["name"] = f"{setup.name} {key}={v}"
        jobs.append(raw)
    if not force:                                      # every value's hardpoints and springs before any run
        from suspkin.dynamics import precheck
        for raw in jobs:
            precheck.check(setup=setup_from_dict(raw, str(setup.base_dir), raw["name"]))
    n = workers or max(1, min(len(jobs), (os.cpu_count() or 2)))
    out: list[dict[str, Any] | None] = [None] * len(jobs)
    if n == 1:
        for i, raw in enumerate(jobs):
            out[i] = run_one(raw, str(setup.base_dir), track_spec, driver, store=str(store), force=force)
            if progress:
                progress((i + 1) / len(jobs), f"{i + 1} of {len(jobs)} runs")
        return [o for o in out if o is not None]
    with ProcessPoolExecutor(max_workers=n) as ex:
        futs = {ex.submit(run_one, raw, str(setup.base_dir), track_spec, driver, 120.0, str(store), force=force): i
                for i, raw in enumerate(jobs)}
        done = 0
        for f in as_completed(futs):
            out[futs[f]] = f.result()
            done += 1
            if progress:
                progress(done / len(jobs), f"{done} of {len(jobs)} runs")
    return [o for o in out if o is not None]
