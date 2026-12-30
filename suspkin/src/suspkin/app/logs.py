"""The engine's log file and the "report a problem" bundle.

The log (``~/.suspkin/logs/engine.log``, or the folder ``SUSPKIN_LOGS`` names; 1 MB, three older files kept) holds
what is needed to see why something failed on a machine nobody else can look at: the start (versions, platform), the
car opened, saves and runs, every refused request with its reason, every unexpected error with its traceback, slow
requests, and the errors the page reports. No request bodies, no coordinates, no tyre coefficients.

The bundle is one zip the user sends by hand: the log files, the versions, a summary of the open car and, only when
asked for, the car's own YAML files. Tyre files, CAD files and workbooks are never put in it.
"""
from __future__ import annotations

import io
import json
import logging
import os
import platform
import sys
import threading
import time
import zipfile
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Any

LOG = logging.getLogger("suspkin")
LOG.addHandler(logging.NullHandler())            # without a log file nothing is printed in its place
LOG.propagate = False
#: never in a bundle, whatever the car's files name: tyre data, CAD, spreadsheets
NEVER = (".tir", ".tdx", ".stp", ".step", ".igs", ".iges", ".xlsx", ".xls", ".xlsm", ".sldprt", ".sldasm")
#: requests made many times a second while a slider moves: logged only when they fail or are slow
CHATTY = ("/api/solve", "/api/table", "/api/roll_table", "/api/edit", "/api/lab/", "/api/status", "/api/vehicle",
          "/api/forces", "/api/clearance", "/api/ground", "/api/log", "/api/sim/channels", "/api/sim/replay",
          "/api/steering/", "/api/moves/", "/api/strength/", "/api/numbers", "/api/alignment", "/api/quick/")
SLOW_S = 3.0
_state: dict[str, Any] = {"file": None, "ui": 0}


def log_dir() -> Path:
    env = os.environ.get("SUSPKIN_LOGS")
    return Path(env) if env else Path.home() / ".suspkin" / "logs"


def versions() -> dict[str, Any]:
    from suspkin import __version__
    out: dict[str, Any] = {"engine": __version__, "python": platform.python_version(),
                           "platform": platform.platform(), "machine": platform.machine(),
                           "frozen": bool(getattr(sys, "frozen", False)), "cpus": os.cpu_count()}
    for mod in ("numpy", "scipy", "yaml"):
        try:
            out[mod] = __import__(mod).__version__
        except Exception:  # noqa: BLE001
            out[mod] = None
    return out


def setup() -> Path | None:
    """Start the log file (once). Returns its path, or None when the folder cannot be written."""
    if _state["file"] is not None:
        return _state["file"]
    try:
        d = log_dir()
        d.mkdir(parents=True, exist_ok=True)
        h = RotatingFileHandler(d / "engine.log", maxBytes=1_000_000, backupCount=3, encoding="utf-8")
    except OSError:
        return None
    h.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(message)s", "%Y-%m-%d %H:%M:%S"))
    LOG.addHandler(h)
    LOG.setLevel(logging.INFO)
    LOG.propagate = False
    _state["file"] = d / "engine.log"
    v = versions()
    LOG.info("engine %s started: python %s, %s, %s%s", v["engine"], v["python"], v["platform"], v["machine"],
             ", packaged app" if v["frozen"] else "")

    def thread_hook(args: Any) -> None:
        LOG.error("uncaught error in thread %s", getattr(args.thread, "name", "?"),
                  exc_info=(args.exc_type, args.exc_value, args.exc_traceback))
    threading.excepthook = thread_hook
    prev = sys.excepthook

    def hook(et: Any, ev: Any, tb: Any) -> None:
        LOG.critical("uncaught error: the engine stops", exc_info=(et, ev, tb))
        prev(et, ev, tb)
    sys.excepthook = hook
    return _state["file"]


def request(method: str, path: str, status: int, seconds: float, error: str = "") -> None:
    """One line for a request worth keeping: a failure, a slow one, or one that is not made many times a second."""
    if status >= 500:
        return                                        # logged with its traceback where it is caught
    chatty = path.startswith(CHATTY)
    if status >= 400:
        LOG.warning("%s %s refused (%d): %s", method, path, status, error[:500])
    elif seconds >= SLOW_S:
        LOG.info("%s %s took %.1f s", method, path, seconds)
    elif method == "POST" and not chatty:
        LOG.info("%s %s %.0f ms", method, path, 1000.0 * seconds)


def from_page(body: Any) -> dict[str, Any]:
    """An error the page caught (``POST /api/log``): kept in the engine's log, a few hundred at most per run."""
    _state["ui"] += 1
    if _state["ui"] <= 300:
        msg = str((body or {}).get("message", ""))[:1000]
        where = str((body or {}).get("where", ""))[:300]
        stack = str((body or {}).get("stack", ""))[:3000]
        LOG.error("page: %s%s%s", msg, f" ({where})" if where else "", f"\n{stack}" if stack else "")
    return {"logged": _state["ui"] <= 300}


def _car_summary(app: Any) -> dict[str, Any]:
    s = app.session
    out: dict[str, Any] = {"open": s.project is not None}
    if s.project is None:
        return out
    try:
        m = s.describe()
        out.update(name=m.get("name"), edited=m.get("edited"), aligned=m.get("aligned"),
                   topology={ax: m["axles"][ax].get("topology") for ax in ("front", "rear")},
                   cad_loaded=m.get("cad_loaded"), wheelbase_mm=m.get("wheelbase_mm"))
    except Exception as exc:  # noqa: BLE001 - the summary of a car that does not describe says so
        out["error"] = f"{type(exc).__name__}: {exc}"
    try:
        out["unsaved"] = app.dirty()
    except Exception:  # noqa: BLE001
        pass
    sim = app.sim
    if sim.raw is not None:
        tyre = (sim.raw.get("tyre") or {}) if isinstance(sim.raw, dict) else {}
        out["simulation"] = {"source": str(sim.source or ""), "car_status": sim.car_status.get("mode"),
                             # the tyre file's name only: its content never leaves the machine
                             "tyre_file": Path(str(tyre.get("file"))).name if tyre.get("file") else None}
    return out


def _car_files(app: Any) -> list[Path]:
    """The open car's own text files: project, hardpoints, the setup saved beside it. Nothing in NEVER."""
    p = app.session.project
    if p is None:
        return []
    files = [Path(p.corners["front"]), Path(p.corners["rear"])]
    if getattr(p, "path", None):
        pp = Path(p.path)
        files += [pp, pp.with_name(f"{pp.stem}.dynsetup.yaml")]
    seen: list[Path] = []
    for f in files:
        try:
            f = f.resolve()
            if f.is_file() and f.suffix.lower() in (".yaml", ".yml", ".json") and f.suffix.lower() not in NEVER \
                    and f.stat().st_size < 2_000_000 and f not in seen:
                seen.append(f)
        except OSError:
            continue
    return seen


def write_report(app: Any, path: str | Path, note: str = "", include_car: bool = False,
                 page: dict[str, Any] | None = None) -> dict[str, Any]:
    """Write the problem report zip to ``path``; returns what went into it."""
    out = Path(path).expanduser()
    if out.suffix.lower() != ".zip":
        out = out.with_name(out.name + ".zip")
    out.parent.mkdir(parents=True, exist_ok=True)
    names: list[str] = []
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        info = {"written": time.strftime("%Y-%m-%d %H:%M:%S"), "versions": versions(),
                "page": {k: str(v)[:300] for k, v in (page or {}).items()}}
        z.writestr("system.json", json.dumps(info, indent=1, default=str))
        names.append("system.json")
        z.writestr("car.json", json.dumps(_car_summary(app), indent=1, default=str))
        names.append("car.json")
        if note.strip():
            z.writestr("what_happened.txt", note.strip()[:20000])
            names.append("what_happened.txt")
        d = log_dir()
        try:
            logs = sorted(d.glob("engine.log*"))
        except OSError:
            logs = []
        for f in logs[:6]:
            try:
                z.writestr(f"logs/{f.name}", f.read_bytes())
                names.append(f"logs/{f.name}")
            except OSError:
                continue
        if include_car:
            for f in _car_files(app):
                try:
                    z.writestr(f"car/{f.name}", f.read_bytes())
                    names.append(f"car/{f.name}")
                except OSError:
                    continue
        z.writestr("README.txt",
                   "suspkin problem report\n\nThis file was made on your computer and has not been sent anywhere. "
                   "Send it to whoever looks after suspkin for your team, with a line on what you were doing.\n\n"
                   "Inside: the engine's log files, the program versions, a summary of the open car"
                   + (", and the car's own YAML files (project, hardpoints, simulation setup)" if include_car else "")
                   + ".\nNever inside: tyre files, CAD files, spreadsheets.\n")
        names.append("README.txt")
    from suspkin.app.saving import write_atomic
    write_atomic(out, buf.getvalue())
    LOG.info("problem report written: %s (%d files%s)", out, len(names), ", with the car's files" if include_car else "")
    return {"path": str(out), "files": names, "bytes": len(buf.getvalue())}


def open_folder(which: str) -> dict[str, Any]:
    """Show one of the app's own folders in the file manager (fixed choices: nothing the page names is opened)."""
    from suspkin.app.recovery import recovery_dir
    target = {"logs": log_dir(), "recovery": recovery_dir()}.get(which)
    if target is None:
        raise ValueError("unknown folder")
    target.mkdir(parents=True, exist_ok=True)
    try:
        if os.name == "nt":
            os.startfile(str(target))  # type: ignore[attr-defined]  # noqa: S606
        elif sys.platform == "darwin":
            import subprocess
            subprocess.Popen(["open", str(target)])  # noqa: S603, S607
        else:
            import subprocess
            subprocess.Popen(["xdg-open", str(target)])  # noqa: S603, S607
        return {"opened": True, "path": str(target)}
    except Exception:  # noqa: BLE001 - no file manager here: the page shows the path instead
        return {"opened": False, "path": str(target)}
