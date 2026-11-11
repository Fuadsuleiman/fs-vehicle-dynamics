"""The Simulation workspace's engine side: a setup being edited, background runs with progress and cancel, the run
store, channels, replay frames with the corner poses, comparisons and sweeps (``suspkin.dynamics``).

Routes (wired in ``server.http``; POST bodies and answers are JSON):

==========================  ==========================================================================================
GET  /api/sim/setup          the setup: fields by group with value, unit, source ('setup' | 'car file' | 'assumed'),
                             the tyre summary (model, peak μ; never coefficients), example setups
POST /api/sim/setup          ``{example}`` | ``{path}`` | ``{changes: {dotted key: value}}`` | ``{reset: true}``
POST /api/sim/tyre           ``{path, LMUX?, LMUY?}``: load the user's .tir from their disk (summary only)
POST /api/sim/track          ``{track: spec}`` -> the track geometry for drawing (centreline, edges, timing)
POST /api/sim/run            ``{track: spec, driver?, name?, t_max?}`` -> ``{job}``; progress and ``done`` events
POST /api/sim/cancel         ``{job}``
GET  /api/sim/jobs           running and finished jobs
GET  /api/sim/runs           stored runs
POST /api/sim/channels       ``{id, channels?, step?}`` -> channel arrays, units, summary, timing, events
POST /api/sim/replay         ``{id, fps?}`` -> frames (CG, attitude, bumps, rack, spin) and the corner point tables
POST /api/sim/compare        ``{ids, channels?, x?}`` -> overlays, KPI and setup deltas
POST /api/sim/sweep          ``{key, values, track}`` -> ``{job}`` (parallel runs, each stored)
POST /api/sim/delete         ``{id}``
==========================  ==========================================================================================
"""
from __future__ import annotations

import copy
import os
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable

import numpy as np

from suspkin.server.session import FAMILY, LINKS, SessionError, data_dir, finite

#: editor fields: (group, dotted key, label, unit, kind, options)
FIELDS: list[tuple[str, str, str, str, str, Any]] = [
    ("Mass and CG", "mass.total_kg", "Total mass (with driver)", "kg", "number", None),
    ("Mass and CG", "mass.cg_height_mm", "CG height", "mm", "number", None),
    ("Mass and CG", "mass.front_weight_fraction", "Front weight fraction", "-", "number", None),
    ("Mass and CG", "mass.unsprung_kg.0", "Unsprung mass, front corner", "kg", "number", None),
    ("Mass and CG", "mass.unsprung_kg.1", "Unsprung mass, rear corner", "kg", "number", None),
    ("Mass and CG", "mass.wheel_inertia_kgm2.0", "Wheel spin inertia, front", "kg m²", "number", None),
    ("Mass and CG", "mass.wheel_inertia_kgm2.1", "Wheel spin inertia, rear", "kg m²", "number", None),
    ("Springs", "springs.front.rate_N_per_mm", "Front spring rate", "N/mm", "number", None),
    ("Springs", "springs.rear.rate_N_per_mm", "Rear spring rate", "N/mm", "number", None),
    ("Springs", "springs.front.preload_N", "Front preload (blank: ride height)", "N", "number", None),
    ("Springs", "springs.rear.preload_N", "Rear preload (blank: ride height)", "N", "number", None),
    ("Dampers", "dampers.front.bump", "Front bump (v m/s, F N)", "", "table", None),
    ("Dampers", "dampers.front.rebound", "Front rebound", "", "table", None),
    ("Dampers", "dampers.rear.bump", "Rear bump", "", "table", None),
    ("Dampers", "dampers.rear.rebound", "Rear rebound", "", "table", None),
    ("Anti-roll bars", "arb.front.at_bar_Nm_per_deg", "Front ARB at the bar", "N·m/deg", "number", None),
    ("Anti-roll bars", "arb.rear.at_bar_Nm_per_deg", "Rear ARB at the bar", "N·m/deg", "number", None),
    ("Stops", "stops.front.bump_gap_mm", "Front bump-stop gap (damper)", "mm", "number", None),
    ("Stops", "stops.rear.bump_gap_mm", "Rear bump-stop gap (damper)", "mm", "number", None),
    ("Stops", "stops.front.bump_rate_N_per_mm", "Front bump-stop rate", "N/mm", "number", None),
    ("Stops", "stops.rear.bump_rate_N_per_mm", "Rear bump-stop rate", "N/mm", "number", None),
    ("Aero", "aero.ClA_m2", "ClA", "m²", "number", None),
    ("Aero", "aero.CdA_m2", "CdA", "m²", "number", None),
    ("Aero", "aero.front_split", "Downforce on the front axle", "-", "number", None),
    ("Tyre", "tyre.file", "Tyre file (.tir, MF 5.2)", "", "file", None),
    ("Tyre", "tyre.LMUX", "Track grip scaling LMUX", "-", "number", None),
    ("Tyre", "tyre.LMUY", "Track grip scaling LMUY", "-", "number", None),
    ("Powertrain", "powertrain.layout", "Layout", "", "select", ["hub4", "rear_hub2", "rear_diff", "front_diff"]),
    ("Powertrain", "powertrain.motor.peak_torque_Nm", "Motor peak torque", "N·m", "number", None),
    ("Powertrain", "powertrain.motor.reduction", "Reduction", "-", "number", None),
    ("Powertrain", "powertrain.motor.max_power_kW", "Motor power", "kW", "number", None),
    ("Powertrain", "powertrain.total_power_limit_kW", "Power limit", "kW", "number", None),
    ("Powertrain", "powertrain.diff", "Differential", "", "select", ["open", "locked"]),
    ("Powertrain", "powertrain.traction_control.enabled", "Traction control", "", "bool", None),
    ("Brakes", "brakes.max_total_torque_Nm", "Brake torque, all wheels", "N·m", "number", None),
    ("Brakes", "brakes.bias_front", "Brake bias front", "-", "number", None),
]

TRACKS = [{"kind": "accel", "label": "FS acceleration (75 m)"}, {"kind": "skidpad", "label": "FS skidpad"},
          {"kind": "points", "label": "Autocross (drawn or CSV)"}, {"kind": "csv", "label": "Centreline CSV file"},
          {"kind": "step_steer", "label": "Step steer"}, {"kind": "ramp_steer", "label": "Ramp steer"},
          {"kind": "circle", "label": "Constant radius"}, {"kind": "bump", "label": "Single-wheel bump"},
          {"kind": "kerb", "label": "Kerb strike"}, {"kind": "sine", "label": "Sine road"}]


def example_setups() -> dict[str, str]:
    out = {}
    for p in sorted((data_dir() / "examples").glob("*/dynamics/*.yaml")):
        try:
            import yaml
            doc = yaml.safe_load(p.read_text()) or {}
        except Exception:  # noqa: BLE001
            continue
        if isinstance(doc, dict) and doc.get("schema") == "suspkin.dynsetup/1":
            out[f"{p.parent.parent.name}/{p.stem}"] = str(p)
    return out


def store_dir() -> Path:
    d = os.environ.get("SUSPKIN_SIM_STORE")
    p = Path(d) if d else Path.home() / ".suspkin" / "sim_runs"
    p.mkdir(parents=True, exist_ok=True)
    return p


def _clean(x: Any, nd: int = 5) -> Any:
    if isinstance(x, dict):
        return {str(k): _clean(v, nd) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v, nd) for v in x]
    if isinstance(x, np.ndarray):
        return _clean(x.tolist(), nd)
    if isinstance(x, (float, np.floating)):
        return finite(float(x), nd)
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    if isinstance(x, Path):
        return str(x)
    return x


class Job:
    def __init__(self, kind: str, name: str) -> None:
        self.id = uuid.uuid4().hex[:10]
        self.kind, self.name = kind, name
        self.state = "running"
        self.fraction = 0.0
        self.message = ""
        self.result: Any = None
        self.error = ""
        self.cancel = threading.Event()
        self.started = time.time()

    def to_dict(self) -> dict[str, Any]:
        return {"job": self.id, "kind": self.kind, "name": self.name, "state": self.state, "fraction": self.fraction,
                "message": self.message, "error": self.error, "result": _clean(self.result)}


class SimSession:
    """The Simulation workspace state (thread-safe)."""

    def __init__(self, publish: Callable[[dict[str, Any]], None] | None = None) -> None:
        self._lock = threading.RLock()
        self.publish = publish or (lambda ev: None)
        self.raw: dict[str, Any] | None = None
        self.raw0: dict[str, Any] | None = None
        self.base_dir: Path | None = None
        self.source = ""
        self.jobs: dict[str, Job] = {}
        self._car_cache: dict[str, Any] = {}
        self._tyre_info: dict[str, Any] | None = None

    # ------------------------------------------------------------------ setup
    def _ensure(self) -> None:
        if self.raw is None:
            ex = example_setups()
            if not ex:
                raise SessionError("no example dynamics setup is bundled")
            self.load_setup(path=next(iter(ex.values())))

    def load_setup(self, path: str | None = None, example: str | None = None) -> dict[str, Any]:
        import yaml

        from suspkin.dynamics.setup import load_setup
        if example:
            ex = example_setups()
            if example not in ex:
                raise SessionError(f"unknown example setup '{example}' (known: {sorted(ex)})")
            path = ex[example]
        if not path:
            raise SessionError("give a setup file or an example")
        p = Path(path).expanduser().resolve()
        s = load_setup(p)                                   # validates
        with self._lock:
            self.raw = yaml.safe_load(p.read_text())
            self.raw0 = copy.deepcopy(self.raw)
            self.base_dir = p.parent
            self.source = str(p)
            self._tyre_info = None
        return self.describe(s)

    def setup(self) -> Any:
        from suspkin.dynamics.setup import setup_from_dict
        self._ensure()
        assert self.raw is not None and self.base_dir is not None
        return setup_from_dict(self.raw, self.base_dir, self.source)

    def change(self, changes: dict[str, Any]) -> dict[str, Any]:
        from suspkin.dynamics.setup import set_value, setup_from_dict
        self._ensure()
        assert self.raw is not None
        raw = copy.deepcopy(self.raw)
        for k, v in changes.items():
            if not isinstance(k, str) or not k:
                raise SessionError("setup changes are {dotted key: value}")
            if k.startswith("mass.unsprung_kg.") or k.startswith("mass.wheel_inertia_kgm2."):
                base, idx = k.rsplit(".", 1)
                cur = list(self.setup().get(base))
                cur[int(idx)] = v
                set_value(raw, base, cur)
                continue
            set_value(raw, k, v)
        s = setup_from_dict(raw, self.base_dir, self.source)      # validates before keeping
        with self._lock:
            self.raw = raw
            if any(k.startswith("tyre.") for k in changes):
                self._tyre_info = None
        return self.describe(s)

    def describe(self, s: Any = None) -> dict[str, Any]:
        s = s or self.setup()
        fields = []
        for group, key, label, unit, kind, opts in FIELDS:
            base = key.rsplit(".", 1)[0] if key.split(".")[-1].isdigit() else key
            try:
                v = s.get(key)
            except KeyError:
                v = None
            src = s.sources.get(base, "setup")
            if key == "springs.front.preload_N" or key == "springs.rear.preload_N":
                src = "setup" if base in (s.raw.get("springs") or {}).get(key.split(".")[1], {}) else "default"
            fields.append({"group": group, "key": key, "label": label, "unit": unit, "kind": kind, "options": opts,
                           "value": v, "source": src})
        return _clean({"name": s.name, "source": self.source, "fields": fields, "assumed": s.assumed,
                       "car": {"front": str(s.front_file), "rear": str(s.rear_file)}, "tyre": self.tyre_info(s),
                       "examples": example_setups(), "tracks": TRACKS,
                       "grip_note": "Rig (belt) grip is usually higher than a track surface's: LMUX and LMUY scale "
                                    "the tyre's peak friction to the track (1.0 = as measured)."})

    def tyre_info(self, s: Any = None) -> dict[str, Any]:
        from suspkin.tyre import TyreFileError, load_tyre
        if self._tyre_info is not None:
            return self._tyre_info
        s = s or self.setup()
        path = s.resolve_path(s.get("tyre.file"))
        try:
            t = load_tyre(path, {"LMUX": float(s.get("tyre.LMUX")), "LMUY": float(s.get("tyre.LMUY"))})
            info = t.summary()
            info["file"] = str(path)
            info["synthetic"] = "synthetic" in Path(str(path)).name.lower()
        except (TyreFileError, OSError) as exc:
            info = {"error": str(exc), "file": str(path)}
        self._tyre_info = _clean(info)
        return self._tyre_info

    def load_tyre(self, path: str, lmux: float | None = None, lmuy: float | None = None) -> dict[str, Any]:
        from suspkin.tyre import load_tir
        p = Path(path).expanduser().resolve()
        load_tir(p)                                         # raises a clear error for a bad or unsupported file
        ch: dict[str, Any] = {"tyre.file": str(p)}
        if lmux is not None:
            ch["tyre.LMUX"] = float(lmux)
        if lmuy is not None:
            ch["tyre.LMUY"] = float(lmuy)
        return self.change(ch)

    # ------------------------------------------------------------------ tracks
    def track(self, spec: dict[str, Any]) -> dict[str, Any]:
        from suspkin.dynamics.sweep import track_from_spec
        try:
            t = track_from_spec(spec)
        except (KeyError, ValueError, OSError) as exc:
            raise SessionError(f"track: {exc}") from exc
        step = max(1, len(t.x) // 1500)
        return _clean(t.to_dict(step), 4)

    # ------------------------------------------------------------------ runs
    def start_run(self, spec: dict[str, Any], driver: dict[str, Any] | None = None, name: str = "",
                  t_max: float = 120.0) -> dict[str, Any]:
        from suspkin.dynamics.sweep import run_one, track_from_spec
        self._ensure()
        track_from_spec(spec)                              # fail fast on a bad track
        s = self.setup()
        raw, base = copy.deepcopy(self.raw), str(self.base_dir)
        job = Job("run", name or f"{s.name}{self._changed_label()} · {spec.get('kind')}")
        self.jobs[job.id] = job

        def prog(f: float, m: str) -> None:
            job.fraction, job.message = float(f), m
            self.publish({"type": "progress", "task": f"Simulation: {job.name}", "job": job.id,
                          "fraction": round(float(f), 4), "message": m})

        def work() -> None:
            try:
                prog(0.0, "building the corner maps and the model")
                job.result = run_one(raw, base, spec, driver, t_max, str(store_dir()), job.name, prog,
                                     job.cancel.is_set)
                job.state = "cancelled" if job.result.get("status") == "cancelled" else "done"
            except Exception as exc:  # noqa: BLE001 - report every failure to the app
                job.state, job.error = "failed", f"{type(exc).__name__}: {exc}"
            self.publish({"type": "done", "task": f"Simulation: {job.name}", "job": job.id, "ok": job.state == "done",
                          "state": job.state, "message": job.error, "run": (job.result or {}).get("id")})
        threading.Thread(target=work, daemon=True, name=f"sim-{job.id}").start()
        return {"job": job.id, "name": job.name}

    def start_sweep(self, key: str, values: list[Any], spec: dict[str, Any], driver: dict[str, Any] | None = None
                    ) -> dict[str, Any]:
        from suspkin.dynamics.sweep import sweep, track_from_spec
        if not key or not isinstance(values, list) or len(values) < 1:
            raise SessionError("a sweep needs a dotted key and a list of values")
        track_from_spec(spec)
        s = self.setup()
        job = Job("sweep", f"{s.name}: {key} over {values}")
        self.jobs[job.id] = job

        def prog(f: float, m: str) -> None:
            job.fraction, job.message = float(f), m
            self.publish({"type": "progress", "task": f"Sweep: {key}", "job": job.id, "fraction": round(f, 4),
                          "message": m})

        def work() -> None:
            try:
                job.result = {"runs": sweep(s, key, values, spec, store_dir(), driver, progress=prog)}
                job.state = "done"
            except Exception as exc:  # noqa: BLE001
                job.state, job.error = "failed", f"{type(exc).__name__}: {exc}"
            self.publish({"type": "done", "task": f"Sweep: {key}", "job": job.id, "ok": job.state == "done",
                          "state": job.state, "message": job.error})
        threading.Thread(target=work, daemon=True).start()
        return {"job": job.id, "name": job.name}

    def _changed_label(self) -> str:
        """The setup keys changed since the file was loaded, for run names ("front ARB 300 vs 0" at a glance)."""
        from suspkin.dynamics.runs import _flat
        a, b = _flat(self.raw0 or {}), _flat(self.raw or {})
        ch = [f"{k.split('.', 1)[-1] if k.count('.') > 1 else k}={b[k]}" for k in sorted(b)
              if k != "name" and a.get(k) != b[k] and not isinstance(b[k], list)]
        return (" (" + ", ".join(ch[:3]) + (" …" if len(ch) > 3 else "") + ")") if ch else ""

    def cancel(self, job_id: str) -> dict[str, Any]:
        j = self.jobs.get(job_id)
        if j is None:
            raise SessionError(f"no job '{job_id}'")
        j.cancel.set()
        return j.to_dict()

    def job_list(self) -> list[dict[str, Any]]:
        return [j.to_dict() for j in sorted(self.jobs.values(), key=lambda j: -j.started)]

    def wait(self, job_id: str, timeout: float = 600.0) -> dict[str, Any]:
        j = self.jobs[job_id]
        t0 = time.time()
        while j.state == "running" and time.time() - t0 < timeout:
            time.sleep(0.05)
        return j.to_dict()

    # ------------------------------------------------------------------ results
    def runs(self) -> list[dict[str, Any]]:
        from suspkin.dynamics.runs import list_runs
        return _clean(list_runs(store_dir()))

    def channels(self, run_id: str, names: list[str] | None = None, step: int = 1) -> dict[str, Any]:
        from suspkin.dynamics.runs import load_run
        try:
            run, doc = load_run(store_dir(), run_id)
        except KeyError as exc:
            raise SessionError(str(exc)) from exc
        keys = names or list(run.channels)
        bad = [k for k in keys if k not in run.channels]
        if bad:
            raise SessionError(f"unknown channels {bad}")
        st = max(int(step), 1)
        return _clean({"id": run_id, "name": run.name, "status": run.status, "units": {k: run.units.get(k, "")
                                                                                      for k in keys},
                       "channels": {k: run.channels[k][::st] for k in keys}, "summary": run.summary,
                       "timing": run.timing, "events": doc.get("events", []), "perf": run.perf, "meta": run.meta,
                       "setup": {"name": (doc.get("setup") or {}).get("name"),
                                 "assumed": (doc.get("setup") or {}).get("assumed", [])},
                       "all_channels": sorted(run.channels)})

    def replay(self, run_id: str, fps: float = 50.0) -> dict[str, Any]:
        """Frames for the animation and the corner point tables (template points on the bump × rack grid, m, body
        frame); the client interpolates a corner's points at its bump and rack and mirrors the right corners."""
        from suspkin.dynamics.build import build_car
        from suspkin.dynamics.runs import load_run
        from suspkin.dynamics.setup import setup_from_dict
        try:
            run, doc = load_run(store_dir(), run_id)
        except KeyError as exc:
            raise SessionError(str(exc)) from exc
        fr = run.frames
        t = fr.get("t", np.zeros(0))
        if len(t) > 1:
            dt = float(np.median(np.diff(t)))
            step = max(1, int(round(1.0 / (fps * dt))))
        else:
            step = 1
        sl = slice(None, None, step)
        sd = doc.get("setup") or {}
        car = None
        raw = sd.get("raw")
        if raw is not None:
            key = str(hash(str(raw)))
            car = self._car_cache.get(key)
            if car is None:
                try:
                    base = Path(sd.get("base_dir") or self.base_dir or ".")
                    car = build_car(setup_from_dict(raw, base, "replay"))
                    self._car_cache = {key: car}
                except Exception:  # noqa: BLE001 - a replay without the corner tables still animates the body
                    car = None
        tables = {}
        if car is not None:
            for ax, m in (("front", car.maps.front), ("rear", car.maps.rear)):
                sel = slice(None, None, 2)
                tables[ax] = {"s_mm": (m.s[sel] * 1e3).tolist(), "rack_mm": m.rack.tolist(),
                              "names": m.point_names, "points_mm": np.round(m.points[:, sel] * 1e3, 1).tolist(),
                              "loaded_radius_mm": m.loaded_radius * 1e3}
        links = [{"a": a, "b": b, "family": f} for a, b, f in LINKS]
        geo = {}
        if car is not None:
            p = car.params
            geo = {"r_cg_m": p.r_cg.tolist(), "x_axle_m": p.x_axle.tolist(), "tyre_R0_m": float(p.tyre.R0),
                   "tyre_width_m": float(getattr(p.tyre, "width", 0.2) or 0.2),
                   "track_front_m": car.info["track_front_m"], "track_rear_m": car.info["track_rear_m"]}
        return _clean({"id": run_id, "name": run.name, "t": t[sl], "X": fr["X"][sl], "q": fr["q"][sl],
                       "s_mm": fr["s"][sl], "rack_mm": fr["rack"][sl], "spin": fr["spin"][sl], "tables": tables,
                       "links": links, "families": FAMILY, "geometry": geo, "meta": run.meta}, 5)

    def compare(self, ids: list[str], channels: list[str] | None = None, x: str = "distance") -> dict[str, Any]:
        from suspkin.dynamics.runs import compare
        if not isinstance(ids, list) or len(ids) < 2:
            raise SessionError("compare needs two or more run ids")
        try:
            return _clean(compare(store_dir(), ids, channels or ["speed", "ay", "roll", "steer"], x))
        except KeyError as exc:
            raise SessionError(str(exc)) from exc

    def delete(self, run_id: str) -> dict[str, Any]:
        from suspkin.dynamics.runs import delete_run
        delete_run(store_dir(), run_id)
        return {"ok": True}


class _NoRoute(LookupError):
    pass


def route(sim: SimSession, method: str, path: str, body: dict[str, Any]) -> Any:
    """Dispatch a /api/sim/* request (LookupError for an unknown route; a missing key is a 400, not a 404)."""
    try:
        return _route(sim, method, path, body)
    except _NoRoute:
        raise
    except KeyError as exc:
        raise SessionError(f"missing or unknown key: {exc}") from exc


def _route(sim: SimSession, method: str, path: str, body: dict[str, Any]) -> Any:
    if method == "GET":
        if path == "/api/sim/setup":
            return sim.describe()
        if path == "/api/sim/runs":
            return {"runs": sim.runs(), "store": str(store_dir())}
        if path == "/api/sim/jobs":
            return {"jobs": sim.job_list()}
        raise _NoRoute(path)
    if path == "/api/sim/setup":
        if body.get("example") or body.get("path"):
            return sim.load_setup(body.get("path"), body.get("example"))
        if body.get("reset"):
            sim.raw = None
            return sim.describe()
        ch = body.get("changes")
        if not isinstance(ch, dict):
            raise SessionError("give {example}, {path} or {changes: {dotted key: value}}")
        return sim.change(ch)
    if path == "/api/sim/tyre":
        return sim.load_tyre(str(body.get("path", "")), body.get("LMUX"), body.get("LMUY"))
    if path == "/api/sim/track":
        return sim.track(_spec(body))
    if path == "/api/sim/run":
        return sim.start_run(_spec(body), body.get("driver"), str(body.get("name", "")), float(body.get("t_max", 120.0)))
    if path == "/api/sim/sweep":
        return sim.start_sweep(str(body.get("key", "")), body.get("values"), _spec(body), body.get("driver"))
    if path == "/api/sim/cancel":
        return sim.cancel(str(body.get("job", "")))
    if path == "/api/sim/channels":
        return sim.channels(str(body.get("id", "")), body.get("channels"), int(body.get("step", 1)))
    if path == "/api/sim/replay":
        return sim.replay(str(body.get("id", "")), float(body.get("fps", 50.0)))
    if path == "/api/sim/compare":
        return sim.compare(body.get("ids"), body.get("channels"), str(body.get("x", "distance")))
    if path == "/api/sim/delete":
        return sim.delete(str(body.get("id", "")))
    raise _NoRoute(path)


def _spec(body: dict[str, Any]) -> dict[str, Any]:
    t = body.get("track")
    if not isinstance(t, dict) or "kind" not in t:
        raise SessionError("track must be {kind: accel | skidpad | points | csv | step_steer | …}")
    if t["kind"] == "points":
        xy = t.get("xy")
        if not (isinstance(xy, list) and len(xy) >= 3):
            raise SessionError("a drawn track needs at least 3 points")
    return t

