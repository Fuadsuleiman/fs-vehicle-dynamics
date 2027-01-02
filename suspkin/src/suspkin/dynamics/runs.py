"""Run store and comparison: save a run (channels, replay frames, timing, events, the full resolved setup), list
and load runs, and compare two or more runs as setup deltas (which values differ) and KPI deltas, with their
channels resampled on a common distance or time axis for overlays.

Layout of a store folder: ``<id>/run.json`` (everything but the arrays) and ``<id>/data.npz`` (channels and frames).
"""
from __future__ import annotations

import json
import math
import re
import time
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from suspkin.dynamics.simulate import Event, Run

KPIS = (("time_s", "s", "time"), ("v_max_kmh", "km/h", "max speed"), ("ay_peak_g", "g", "peak |a_y|"),
        ("ax_peak_g", "g", "peak a_x"), ("ax_min_g", "g", "min a_x"), ("roll_max_deg", "deg", "max |roll|"),
        ("pitch_max_deg", "deg", "max |pitch|"), ("roll_gradient_deg_per_g", "deg/g", "roll gradient"),
        ("understeer_gradient_deg_per_g", "deg/g", "understeer gradient"), ("lltd_front", "-", "LLTD front"),
        ("Fz_min_N", "N", "min tyre load"), ("bump_stop_time_s", "s", "time on bump stops"),
        # electric powertrain and the QSS prediction (dynamics.powertrain, dynamics.racing_line)
        ("energy_kWh", "kWh", "energy used"), ("soc_end_pct", "%", "SOC at the end"),
        ("motor_temp_max_C", "°C", "max motor temperature"), ("tv_active_share", "-", "torque vectoring active"),
        ("qss_time_s", "s", "QSS predicted time"), ("sim_vs_qss_pct", "%", "simulated vs QSS"))
from suspkin.dynamics.ext import EXT_KPIS  # noqa: E402  (steering torque, compliance, aero, rig)

KPIS = KPIS + EXT_KPIS


def _flat(d: Any, prefix: str = "") -> dict[str, Any]:
    out: dict[str, Any] = {}
    if isinstance(d, dict):
        for k, v in d.items():
            out.update(_flat(v, f"{prefix}{k}."))
    else:
        out[prefix[:-1]] = d
    return out


def _jsonable(x: Any) -> Any:
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return _jsonable(x.tolist())
    if isinstance(x, (np.floating, float)):
        return float(x) if math.isfinite(float(x)) else None
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, Path):
        return str(x)
    return x


def _car_assumed(setup: Any) -> list[str]:
    from suspkin.cad.pick.assume import file_assumptions
    try:
        return file_assumptions(setup.front_file, setup.rear_file)
    except Exception:  # noqa: BLE001 - only a label
        return []


def save_run(run: Run, store: str | Path, setup: Any = None, run_id: str | None = None) -> str:
    """Write ``run`` into the store folder; returns its id."""
    root = Path(store)
    root.mkdir(parents=True, exist_ok=True)
    if run_id is None:
        slug = re.sub(r"[^a-zA-Z0-9]+", "-", run.name).strip("-")[:40].lower() or "run"
        run_id = time.strftime("%Y%m%d-%H%M%S") + f"-{int(time.time() * 1000) % 1000:03d}-{slug}"
    d = run_dir(root, run_id)
    d.mkdir(parents=True, exist_ok=True)
    doc = {"id": run_id, "name": run.name, "status": run.status, "units": run.units, "timing": run.timing,
           "summary": run.summary, "meta": run.meta, "perf": run.perf, "events": [e.to_dict() for e in run.events],
           "saved": time.strftime("%Y-%m-%d %H:%M:%S")}
    if setup is not None:
        doc["setup"] = {"name": setup.name, "values": setup.values, "sources": setup.sources,
                        "assumed": setup.assumed, "front_file": str(setup.front_file), "rear_file": str(setup.rear_file),
                        # the car's own assumptions (the STEP import's assumed steering, a damper left out): every
                        # result of this run depends on them
                        "car_assumed": _car_assumed(setup),
                        "raw": setup.raw, "base_dir": str(setup.base_dir)}
    (d / "run.json").write_text(json.dumps(_jsonable(doc), indent=1), encoding="utf-8")
    arrays = {f"ch__{k}": v for k, v in run.channels.items()}
    arrays.update({f"fr__{k}": v for k, v in run.frames.items()})
    np.savez_compressed(d / "data.npz", **arrays)
    return run_id


RUN_ID = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


class RunIdError(KeyError):
    """A run id that is not a plain store entry name."""


def run_dir(store: str | Path, run_id: Any) -> Path:
    """The folder of a run, checked: the id is a plain name ([A-Za-z0-9_-], at most 64 characters) and the resolved
    folder (symlinks followed) lies directly inside the resolved store. Raises ``RunIdError`` otherwise."""
    if not isinstance(run_id, str) or not RUN_ID.match(run_id):
        raise RunIdError(f"not a run id: {str(run_id)[:80]!r}")
    root = Path(store).resolve()
    d = (root / run_id).resolve()
    if d.parent != root:
        raise RunIdError(f"run '{run_id}' is not inside the run store")
    return d


def load_run(store: str | Path, run_id: str) -> tuple[Run, dict[str, Any]]:
    """(Run, its json document) of a stored run."""
    d = run_dir(store, run_id)
    if not (d / "run.json").is_file():
        raise KeyError(f"no run '{run_id}' in {store}")
    doc = json.loads((d / "run.json").read_text(encoding="utf-8"))
    with np.load(d / "data.npz") as z:
        ch = {k[4:]: z[k] for k in z.files if k.startswith("ch__")}
        fr = {k[4:]: z[k] for k in z.files if k.startswith("fr__")}
    ev = [Event(e["t"], e["kind"], e["message"], e.get("severity", "warning")) for e in doc.get("events", [])]
    run = Run(doc["name"], doc["status"], ch, doc.get("units", {}), ev, doc.get("timing", {}), doc.get("summary", {}),
              doc.get("meta", {}), fr, doc.get("perf", {}))
    return run, doc


def list_runs(store: str | Path) -> list[dict[str, Any]]:
    """Stored runs, newest first: id, name, status, time, setup name, track, saved."""
    root = Path(store)
    out = []
    if not root.is_dir():
        return out
    for f in sorted(root.glob("*/run.json"), reverse=True):
        try:
            run_dir(root, f.parent.name)
        except RunIdError:
            continue
        try:
            doc = json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        out.append({"id": doc.get("id", f.parent.name), "name": doc.get("name"), "status": doc.get("status"),
                    "time_s": (doc.get("timing") or {}).get("time_s"), "setup": (doc.get("setup") or {}).get("name"),
                    "track": (doc.get("meta") or {}).get("track"), "saved": doc.get("saved")})
    return out


def delete_run(store: str | Path, run_id: str) -> None:
    import shutil
    d = run_dir(store, run_id)
    if (d / "run.json").is_file() and not (Path(store) / run_id).is_symlink():
        shutil.rmtree(d)


def setup_deltas(docs: Sequence[dict[str, Any]]) -> list[dict[str, Any]]:
    """Dotted setup keys whose values differ between the runs (the first run is the reference)."""
    flats = [_flat((d.get("setup") or {}).get("values", {})) for d in docs]
    keys = sorted(set().union(*[set(f) for f in flats])) if flats else []
    out = []
    for k in keys:
        vals = [f.get(k) for f in flats]
        if any(json.dumps(v, sort_keys=True, default=str) != json.dumps(vals[0], sort_keys=True, default=str)
               for v in vals[1:]):
            from suspkin.dynamics.labels import label, value_text
            out.append({"key": k, "label": label(k), "values": vals, "texts": [value_text(k, v) for v in vals]})
    return out


def compare(store: str | Path, ids: Sequence[str], channels: Sequence[str] = ("speed", "ay", "roll"),
            x: str = "distance", n: int = 1000) -> dict[str, Any]:
    """Overlay data and delta tables of two or more stored runs: ``setup_deltas``, ``kpis`` (value per run and the
    difference from the first), and each channel resampled on a common x axis (distance or time)."""
    if len(ids) < 2:
        raise ValueError("compare needs two or more runs")
    loaded = [load_run(store, i) for i in ids]
    runs = [r for r, _ in loaded]
    docs = [d for _, d in loaded]
    if any(not len(r.channels.get(x, [])) for r in runs):
        # a run without this x channel (a 4-post rig run has no distance): compare against time instead
        if all(len(r.channels.get("time", [])) for r in runs):
            x = "time"
        else:
            raise ValueError(f"every run needs the channel '{x}' to be compared")
    xmax = min(float(np.nanmax(r.channels[x])) for r in runs if len(r.channels.get(x, [])))
    xmin = max(float(np.nanmin(r.channels[x])) for r in runs if len(r.channels.get(x, [])))
    grid = np.linspace(xmin, xmax, n)
    over: dict[str, Any] = {}
    for c in channels:
        rows = []
        for r in runs:
            xs, ys = r.channels[x], r.channels.get(c)
            if ys is None:
                rows.append(None)
                continue
            order = np.argsort(xs, kind="stable")
            rows.append(np.interp(grid, xs[order], ys[order]).tolist())
        over[c] = rows
    kpis = []
    for key, unit, label in KPIS:
        vals = [r.summary.get(key) if key != "time_s" else r.timing.get("time_s") for r in runs]
        ref = vals[0]
        kpis.append({"key": key, "label": label, "unit": unit, "values": vals,
                     "deltas": [None if (v is None or ref is None) else v - ref for v in vals]})
    # a manoeuvre's own numbers (dynamics.manoeuvres), when the runs are of one
    man = [(r.summary.get("manoeuvre") or {}) for r in runs]
    first = next((m for m in man if m.get("kpis")), None)
    if first is not None:
        for k0 in first["kpis"]:
            vals = [next((k.get("value") for k in (m.get("kpis") or []) if k.get("id") == k0["id"]), None) for m in man]
            ref = vals[0]
            kpis.append({"key": f"manoeuvre.{k0['id']}", "label": k0["label"], "unit": k0.get("unit", ""), "values": vals,
                         "deltas": [None if (v is None or ref is None) else v - ref for v in vals]})
    if any("laps_s" in r.timing for r in runs):
        kpis.append({"key": "laps_s", "label": "laps", "unit": "s", "values": [r.timing.get("laps_s") for r in runs],
                     "deltas": None})
    return {"ids": list(ids), "names": [r.name for r in runs], "x": x, "grid": grid.tolist(), "channels": over,
            "kpis": kpis, "setup_deltas": setup_deltas(docs), "status": [r.status for r in runs],
            "units": {c: runs[0].units.get(c, "") for c in channels}}
