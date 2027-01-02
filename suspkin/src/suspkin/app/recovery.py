"""Autosave and crash recovery: a recovery copy of the unsaved work, offered back after a crash or a restart.

Whatever the app counts as unsaved is copied to one small JSON file per car (``~/.suspkin/recovery/<key>.json``, or the
folder ``SUSPKIN_RECOVERY`` names) a moment after each change (``SUSPKIN_AUTOSAVE_DELAY_S``, 1 s; ``SUSPKIN_AUTOSAVE=0``
turns it off):

* the hardpoint moves (per axle, left template, reference frame, mm, as the session holds them);
* the project-level edits: the car data, the alignment adjusters and setups, the ground clearance points;
* the simulation setup, when it differs from the one loaded.

The car's own files are never touched: the copy says what was changed on top of them, so it can be put back onto the
files as they are now. It is removed when the work is saved or when the user chooses to lose it (close, open another
car), and kept through everything else: a crash of the engine or the app, a power cut, a forced restart.

Left out: the CAD part-to-body assignment (it needs the CAD parts loaded again; the copy records that one was
pending) and runs in progress.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import threading
import time
from pathlib import Path
from typing import Any, Mapping

SCHEMA = "suspkin.recovery/1"


class RecoveryError(ValueError):
    """A recovery copy that cannot be read or put back (user-facing message)."""


def recovery_dir() -> Path:
    env = os.environ.get("SUSPKIN_RECOVERY")
    return Path(env) if env else Path.home() / ".suspkin" / "recovery"


def _car_of(s: Any) -> dict[str, Any] | None:
    p = s.project
    if p is None:
        return None
    return {"name": p.name, "path": str(Path(p.path).resolve()) if getattr(p, "path", None) else None,
            "front": str(Path(p.corners["front"]).resolve()), "rear": str(Path(p.corners["rear"]).resolve())}


def car_key(car: Mapping[str, Any]) -> str:
    """One recovery file per car: the project file's path, or the two hardpoint files of a car opened without one."""
    ident = car.get("path") or f"{car.get('front')}|{car.get('rear')}"
    return hashlib.sha1(str(ident).encode("utf-8")).hexdigest()[:20]


def _stamp(p: str | None) -> list[float] | None:
    try:
        st = Path(str(p)).stat()
        return [st.st_mtime, st.st_size]
    except (OSError, TypeError):
        return None


def take(app: Any) -> dict[str, Any] | None:
    """The unsaved work of the open car as a recovery copy; None when nothing is unsaved (or no car is open)."""
    s, sim = app.session, app.sim
    with s._lock:
        car = _car_of(s)
        if car is None:
            return None
        edits = {ax: {k: [float(x) for x in v] for k, v in s.edits[ax].items()} for ax in ("front", "rear")}
        snap: dict[str, Any] = {
            "schema": SCHEMA, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"), "saved_at_s": time.time(),
            "car": car, "stamps": {k: _stamp(car.get(k)) for k in ("path", "front", "rear")},
            "edits": edits if any(edits.values()) else None,
            "project": None, "simulation": None, "cad_assignment_pending": bool(getattr(s, "cad_dirty", False)),
        }
        if getattr(s, "project_dirty", False):
            snap["project"] = {"vehicle": copy.deepcopy(dict(s.project.vehicle or {})),
                               "alignment": copy.deepcopy(s.alignment),
                               "ground_clearance": copy.deepcopy(dict(s.project.ground_clearance or {}))}
    # the simulation setup, when it is this car's (the setup follows the opened car on its next use: one still
    # naming the car opened before is not this car's work) and differs from the one loaded. Read as it stands:
    # judging it must not build a setup as a side effect
    raw, raw0 = sim.raw, sim.raw0
    if raw is not None and raw != raw0 and sim.car_key == sim._key(car["front"], car["rear"]):
        snap["simulation"] = {"raw": copy.deepcopy(raw), "source": str(sim.source or ""),
                              "base_dir": str(sim.base_dir) if sim.base_dir else ""}
    if not (snap["edits"] or snap["project"] or snap["simulation"]):
        return None                                   # only a CAD assignment is pending: nothing this copy can hold
    from suspkin import __version__
    snap["engine"] = __version__
    return snap


def what(snap: Mapping[str, Any]) -> list[str]:
    """What a recovery copy holds, in words for the user."""
    out: list[str] = []
    n = sum(len(v) for v in (snap.get("edits") or {}).values())
    if n:
        out.append(f"{n} hardpoint move{'s' if n != 1 else ''}")
    if snap.get("project"):
        out.append("car data, alignment and ground clearance points")
    if snap.get("simulation"):
        out.append("the simulation setup")
    return out


def summary(snap: Mapping[str, Any], key: str) -> dict[str, Any]:
    car = snap.get("car") or {}
    files = [car.get(k) for k in ("path", "front", "rear") if car.get(k)]
    present = all(Path(str(f)).is_file() for f in files)
    changed = present and any(_stamp(car.get(k)) != (snap.get("stamps") or {}).get(k)
                              for k in ("path", "front", "rear") if car.get(k))
    return {"id": key, "name": str(car.get("name") or "car"), "path": car.get("path") or car.get("front"),
            "saved_at": snap.get("saved_at", ""), "what": what(snap), "files_present": bool(present),
            "files_changed": bool(changed), "cad_assignment_pending": bool(snap.get("cad_assignment_pending"))}


def _read(p: Path) -> dict[str, Any] | None:
    try:
        d = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return d if isinstance(d, dict) and d.get("schema") == SCHEMA and isinstance(d.get("car"), dict) else None


def pending() -> list[dict[str, Any]]:
    """The recovery copies on disk, newest first."""
    rows = []
    try:
        files = sorted(recovery_dir().glob("*.json"))
    except OSError:
        return []
    for p in files:
        snap = _read(p)
        if snap is not None:
            rows.append((float(snap.get("saved_at_s") or 0.0), summary(snap, p.stem)))
    return [r for _, r in sorted(rows, key=lambda x: -x[0])]


def for_car(s: Any) -> dict[str, Any] | None:
    """The recovery copy waiting for the open car, if any."""
    car = _car_of(s)
    if car is None:
        return None
    key = car_key(car)
    snap = _read(recovery_dir() / f"{key}.json")
    return summary(snap, key) if snap is not None else None


def discard(key: str) -> bool:
    if not key or any(c not in "0123456789abcdef" for c in key):
        raise RecoveryError("unknown recovery copy")
    try:
        (recovery_dir() / f"{key}.json").unlink()
        return True
    except FileNotFoundError:
        return False


def apply(app: Any, key: str) -> dict[str, Any]:
    """Open the car of a recovery copy and put its unsaved work back on top of the car's files as they are now.
    Returns the opened model, what was restored and what could not be. The car is then unsaved, as it was."""
    from suspkin.server.session import SessionError
    if not key or any(c not in "0123456789abcdef" for c in key):
        raise RecoveryError("unknown recovery copy")
    snap = _read(recovery_dir() / f"{key}.json")
    if snap is None:
        raise RecoveryError("this recovery copy is gone or cannot be read")
    car = snap["car"]
    s, sim = app.session, app.sim
    try:
        if car.get("path"):
            s.open(path=str(car["path"]))
        else:
            s.open(front=str(car["front"]), rear=str(car["rear"]))
    except Exception as exc:  # noqa: BLE001 - the car's files moved or no longer load
        raise RecoveryError(f"the car of this recovery copy cannot be opened: {exc}") from None
    restored: list[str] = []
    skipped: list[str] = []
    with s._lock:
        proj = snap.get("project")
        if proj:
            keep = (copy.deepcopy(s.project.vehicle), copy.deepcopy(s.alignment),
                    copy.deepcopy(s.project.ground_clearance))
            try:
                s.project.vehicle = copy.deepcopy(dict(proj.get("vehicle") or {}))
                s.alignment = copy.deepcopy(dict(proj.get("alignment") or s.alignment))
                s.project.alignment = copy.deepcopy(s.alignment)
                s.project.ground_clearance = copy.deepcopy(dict(proj.get("ground_clearance") or {}))
                s.project_dirty = True
                s._rebuild()
                restored.append("car data, alignment and ground clearance points")
            except Exception as exc:  # noqa: BLE001 - put the files' own values back
                s.project.vehicle, s.alignment, s.project.ground_clearance = keep
                s.project.alignment = copy.deepcopy(keep[1])
                s.project_dirty = False
                s._rebuild()
                skipped.append(f"car data, alignment and ground clearance points ({exc})")
        edits = snap.get("edits") or {}
        moved = 0
        for ax in ("front", "rear"):
            for k, v in (edits.get(ax) or {}).items():
                try:
                    s.edit(ax, str(k), [float(x) for x in v])       # checked and refused as a hand edit would be
                    moved += 1
                except Exception as exc:  # noqa: BLE001 - a point the car no longer has, a move it no longer takes
                    skipped.append(f"{ax} {k} ({exc})")
        if moved:                                        # listed first, as the copy's summary lists it
            restored.insert(0, f"{moved} hardpoint move{'s' if moved != 1 else ''}")
    simsnap = snap.get("simulation")
    if simsnap and isinstance(simsnap.get("raw"), dict):
        try:
            sim._sync_car(force=True)
            src = str(simsnap.get("source") or "")
            if src and src != str(sim.source or "") and Path(src).is_file():
                sim.load_setup(path=src, _keep_status=True)
            keep_raw = sim.raw
            sim.raw = copy.deepcopy(simsnap["raw"])
            try:
                sim.setup()                                     # validates
            except Exception:
                sim.raw = keep_raw
                raise
            sim._tyre_info = None
            restored.append("the simulation setup")
        except Exception as exc:  # noqa: BLE001
            skipped.append(f"the simulation setup ({exc})")
    if snap.get("cad_assignment_pending"):
        skipped.append("the CAD part assignment (load the CAD parts and assign them again)")
    if not restored:
        raise SessionError("nothing of this recovery copy could be put back: " + "; ".join(skipped))
    return {"model": s.describe(), "restored": restored, "skipped": skipped, "saved_at": snap.get("saved_at", ""),
            "id": key}


class Autosave:
    """Writes the open car's recovery copy a moment after a change (one writer, the last state wins)."""

    def __init__(self, app: Any, delay_s: float | None = None) -> None:
        self.app = app
        env = os.environ.get("SUSPKIN_AUTOSAVE_DELAY_S")
        self.delay = float(env) if env not in (None, "") else (1.0 if delay_s is None else delay_s)
        # SUSPKIN_AUTOSAVE=0 turns the copies off (a test server shared by many tests must not leave work behind
        # for the next one to be asked about)
        self.enabled = os.environ.get("SUSPKIN_AUTOSAVE", "1").strip().lower() not in ("0", "off", "false", "no")
        self._lock = threading.Lock()
        self._timer: threading.Timer | None = None
        self._last: tuple[str, str] | None = None            # (key, content hash) of the copy on disk

    def mark(self) -> None:
        """Something may have changed: write the copy soon (at once with a zero delay)."""
        if not self.enabled:
            return
        if self.delay <= 0:
            self.flush()
            return
        with self._lock:
            if self._timer is None:
                self._timer = threading.Timer(self.delay, self._fire)
                self._timer.daemon = True
                self._timer.start()

    def _fire(self) -> None:
        with self._lock:
            self._timer = None
        try:
            self.flush()
        except Exception:  # noqa: BLE001 - an autosave that fails must never take the engine down
            pass

    def flush(self) -> str | None:
        """Write the copy now if there is unsaved work; returns its id. A car with nothing unsaved writes nothing
        (and removes nothing: a copy waiting from an earlier session stays until it is recovered or discarded)."""
        snap = take(self.app) if self.enabled else None
        if snap is None:
            return None
        key = car_key(snap["car"])
        body = json.dumps(snap, indent=1, sort_keys=True, default=str)
        digest = hashlib.sha1(json.dumps({k: v for k, v in snap.items() if k not in ("saved_at", "saved_at_s")},
                                         sort_keys=True, default=str).encode("utf-8")).hexdigest()
        with self._lock:
            if self._last == (key, digest) and (recovery_dir() / f"{key}.json").is_file():
                return key
            from suspkin.app.saving import write_atomic
            try:
                write_atomic(recovery_dir() / f"{key}.json", body)
                self._last = (key, digest)
            except OSError:
                return None
        return key

    def saved(self) -> None:
        """The work was saved: the open car's copy has done its job (kept while something is still unsaved)."""
        car = _car_of(self.app.session)
        if car is None:
            return
        try:
            still = self.app.dirty().get("any")
        except Exception:  # noqa: BLE001
            still = True
        if still:
            self.flush()
            return
        with self._lock:
            self._last = None
        try:
            discard(car_key(car))
        except (RecoveryError, OSError):
            pass

    def discard_open(self) -> bool:
        """The user chose to lose the open car's unsaved work."""
        car = _car_of(self.app.session)
        with self._lock:
            self._last = None
            if self._timer is not None:
                self._timer.cancel()
                self._timer = None
        if car is None:
            return False
        try:
            return discard(car_key(car))
        except (RecoveryError, OSError):
            return False
