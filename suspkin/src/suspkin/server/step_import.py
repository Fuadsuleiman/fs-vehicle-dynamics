"""The desktop app's STEP import: load a STEP assembly, recognise its hardpoints (``suspkin.cad.pick.detect``), let the
user confirm or correct each one, validate, and write the hardpoint files and a project with the CAD parts assigned
to their bodies (``docs/step_import.md``).

* OpenCascade runs in one **persistent worker process** (``StepWorker``): it holds the loaded ``Assembly`` (exact
  faces for every later snap), so the HTTP server keeps answering while a large file loads, and a hung file can be
  stopped. Progress comes back over the pipe and goes out on the event stream.
* Nothing is accepted silently: detection gives **proposals**; a hardpoint is assigned to the pick session only when
  the user confirms it (one row, or every high-confidence row at once), chooses an alternative, picks a face (exact
  snap, a fit only when the user accepts it as a fit) or types coordinates (recorded as typed).
* The frame (forward, up, which axle is the front) is proposed and confirmed in step 2, with the loaded radius that
  puts the ground plane (s01 origin: ground, centre plane, front axle line).

Routes (``route``; POST bodies and answers are JSON, errors 400 with a message):

=========================  =========================================================================================
POST /api/step/load        ``{path, scale?, wait?}`` -> the import state (reads the file in the worker, then detects;
                           outside the import's lock: ``state`` answers meanwhile with ``loading`` and the progress;
                           ``wait: false`` answers at once)
POST /api/step/cancel      stops a file being read at once (the worker is killed; the next load starts a new one)
GET  /api/step/state       the import state: frame, topology, checklist per corner, summary
GET  /api/step/mesh        binary viewing mesh with a face id per triangle ('SKF1', see ``mesh_bytes``)
POST /api/step/frame       ``{forward?, up?, rotation?, front?: 'a'|'b', swap_front?, flip_up?, loaded_radius?,
                           centre?, toe?: {front, rear}, confirm?}`` (``toe``: deg, toe-in positive, the toe uprights
                           free to steer in the CAD are turned to about their kingpin; null keeps them as in the CAD,
                           'auto' the default: the steer removed, the static toe kept)
POST /api/step/topology    ``{axle, rod?, attach?, steering?, damper?}``
POST /api/step/confirm     ``{corner?, keys? | all_high?}``
POST /api/step/unconfirm   ``{corner, key}``
POST /api/step/choose      ``{corner, key, index}`` (an alternative; -1 the detected proposal)
POST /api/step/snap        ``{face, hit?, mode?, end?}`` -> exact snap previews of a clicked face (nothing assigned): the
                           joint features near the click first (``joint``), else the click on the surface
POST /api/step/assign      ``{corner, key, face, mode, hit?, end?, accept_fit?, feature?}`` (``feature`` with ``joint``)
POST /api/step/coords      ``{corner, key, xyz, frame?}`` (typed, mm; ``frame`` 'cad' (default) or 'vehicle')
POST /api/step/mirror      ``{corner, key}``: the other side's point mirrored about the centre plane (typed)
POST /api/step/fill        ``{path, accept_poor?, accept_shift?}``: the missing points from a hardpoint file, project or team
                           workbook, aligned on the points both hold (rigid fit, RMS); see ``fill``
POST /api/step/skip        ``{corner, key, undo?}``: "Skip: not designed yet" (``skip``)
POST /api/step/express     ``{loaded_radius?, frame_ok?, skip_steering?}``: confirm the proposed frame, accept every proposal, check (``express``)
POST /api/step/alias       ``{corner, key, alias}``
POST /api/step/validate    the checks: pick-session validation, assembly solve and travel, link lengths,
                           symmetry, mobility (Grübler)
POST /api/step/parts       ``{changes?: {instance: body}, pattern?, body?}`` -> parts with proposed bodies
POST /api/step/export      ``{path, overwrite?, open?}`` -> hardpoint files, project, picks file; opens the car
POST /api/step/picks/save  ``{path, overwrite?}``; ``/api/step/picks/load`` ``{path}`` (relocates when the STEP
                           changed)
POST /api/step/close       cancels a load, stops the worker
=========================  =========================================================================================
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import re
import shutil
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Callable, Mapping

import numpy as np
import yaml

from suspkin.server.session import NoRoute

BUNDLE_SCHEMA = "suspkin.stepimport/1"
STEP_TIMEOUT_S = 1800.0
CORNER_AXLE = {"FL": "front", "FR": "front", "RL": "rear", "RR": "rear"}
LEFT_OF = {"front": "FL", "rear": "RL"}
RIGHT_OF = {"front": "FR", "rear": "RR"}
SURFACE_CODES = ["plane", "cylinder", "cone", "sphere", "torus", "bspline", "bezier", "revolution", "extrusion",
                 "offset", "other", "tessellated"]


class StepImportError(ValueError):
    """A user-facing problem with the STEP import (a 400 answer)."""


# ================================================================================================= worker process

def _worker_main(conn: Any) -> None:  # pragma: no cover - runs in the child process (tested through StepWorker)
    """The worker loop: (cmd, args) in; ('progress', f, msg) and finally ('ok', result) or ('error', msg) out."""
    state: dict[str, Any] = {}
    while True:
        try:
            cmd, args = conn.recv()
        except (EOFError, OSError):
            return
        if cmd == "stop":
            return

        def prog(f: float, m: str) -> None:
            try:
                conn.send(("progress", float(f), str(m)))
            except (OSError, ValueError):
                pass
        try:
            out = _worker_do(state, cmd, args, prog)
            conn.send(("ok", out))
        except BaseException as exc:  # noqa: BLE001 - every failure goes back as a message
            try:
                conn.send(("error", f"{type(exc).__name__}: {exc}"))
            except (OSError, ValueError):
                return


def _worker_do(state: dict[str, Any], cmd: str, args: Mapping[str, Any], prog: Callable[[float, str], None]) -> Any:
    from suspkin.cad.pick import load_assembly, snap
    from suspkin.cad.pick.detect import detect, propose_bodies

    if cmd == "load":
        if args.get("hang") or os.environ.get("SUSPKIN_TEST_STEP_HANG"):    # tests: a load that never finishes
            while True:
                time.sleep(1)
        path = Path(args["path"])
        prog(0.02, f"reading {path.name} (OpenCascade)")
        asm = load_assembly(path, mesh=False)
        prog(0.3, f"tessellating {len(asm.faces)} faces for the view")
        from suspkin.cad.pick.assembly import _mesh
        from suspkin.server.visuals import _read_cache, auto_deflection, cache_file, write_tessellation
        defl = auto_deflection(asm)
        asm.mesh = _mesh(asm.instances, asm.faces, defl, 0.5)
        try:                       # the CAD parts layer of the imported car then opens from the cache
            cf = cache_file(asm.sha256)
            if _read_cache(cf) is None:
                write_tessellation(asm, asm.mesh, defl, cf)
        except Exception:  # noqa: BLE001 - only a cache
            pass
        state["asm"] = asm
        state["mesh_deflection"] = defl
        prog(0.55, "recognising the hardpoints")
        det = detect(asm, float(args.get("scale") or 1.0), lambda f, m: prog(0.55 + 0.4 * f, m))
        state["det"] = det
        m = asm.mesh
        return {"path": str(path), "sha256": asm.sha256, "units": dict(asm.units), "warnings": list(asm.warnings),
                "empty": list(asm.empty_instances), "n_faces": len(asm.faces), "deflection": defl,
                "instances": [{"index": i.index, "path": i.path, "display": i.display_name, "occurrence": i.occurrence,
                               "n_faces": i.n_faces, "first_face": i.first_face} for i in asm.instances],
                "csys": [c.name for c in asm.csys],
                "mesh": {"vertices": m.vertices.astype(np.float32), "triangles": m.triangles.astype(np.uint32),
                         "face_id": m.face_id.astype(np.uint32), "face_instance": m.face_instance.astype(np.uint32),
                         "face_surface": np.array([SURFACE_CODES.index(x) if x in SURFACE_CODES else 10
                                                   for x in m.face_surface], np.uint8)},
                "detection": _light(det)}
    asm = state.get("asm")
    if asm is None:
        raise StepImportError("no STEP file is loaded")
    if cmd == "detect":
        det = detect(asm, float(args.get("scale") or 1.0), prog)
        state["det"] = det
        return _light(det)
    if cmd == "snap":
        face = int(args["face"])
        fi = asm.face(face)
        if fi is None:
            raise StepImportError(f"no face {face}")
        hit = args.get("hit")
        modes = [args["mode"]] if args.get("mode") else _modes_for(fi.surface, hit is not None)
        # the click is a point of the viewing mesh: off the exact face by up to the tessellation's chord error
        tol = max(1.0, 4.0 * float(state.get("mesh_deflection", 0.25)))
        out = []
        for md in modes:
            end = args.get("end")
            if md == "cylinder_axis_at" and end is None and hit is None:
                continue
            r = snap(asm, face, md, hit if md in NEEDS_HIT else None, end=end, hit_tol_mm=tol)
            out.append(r)
        return {"face": face, "surface": fi.surface, "instance": fi.instance,
                "part": asm.instances[fi.instance].display_name, "path": asm.instances[fi.instance].path,
                "results": out}
    if cmd == "bodies":
        det = state["det"]
        return propose_bodies(det.features, det.names, args["points"], args["bodies"], args["fixed"], args["spin"])
    if cmd == "relocate":
        from suspkin.cad.pick import relocate
        rep = relocate(args["picks"], asm)
        sess = rep.pop("session", None)
        rep["assignments"] = dict(sess.assignments) if sess is not None else {}
        rep["frame_ok"] = sess is not None and sess.frame is not None
        return rep
    raise StepImportError(f"unknown worker command {cmd!r}")


#: snap modes that use the click (to choose a vertex, an edge or a place along an axis); the others ignore it
NEEDS_HIT = {"cylinder_axis_at", "cone_axis_at", "circle_centre", "vertex", "plane_point", "circle_fit", "surface_point"}
#: the start of the detection's note that a front axle's tie rods and rack are not in the CAD (``detect``)
TIE_RODS_NOTE = "the front axle's tie rods and steering rack are not in the CAD"
#: how a row's point came, when the user gave it (kept in the picks file): typed by hand, filled from a file, mirrored,
#: assumed (a steering not designed yet), picked on a joint feature, picked on a surface
HOWS = ("hand", "file", "mirror", "assumed", "joint", "surface")
#: what a picked point is when no joint feature is near the click
SURFACE_LABEL = "on a surface, not a joint centre: check it"


def _modes_for(surface: str, hit: bool) -> list[str]:
    """The snaps offered for a clicked face, exact first; a fit only on a face that is not analytic."""
    m = {"sphere": ["sphere_centre"], "cylinder": ["cylinder_axis_mid"] + (["cylinder_axis_at"] if hit else []),
         "torus": ["torus_centre", "axis_extent"],
         "revolution": ["axis_extent", "sphere_fit", "cylinder_fit"] + (["circle_fit", "vertex"] if hit else []),
         "cone": ["cone_apex"] + (["cone_axis_at"] if hit else []),
         "plane": (["vertex", "circle_centre", "plane_point"] if hit else [])}.get(surface)
    if m is not None:
        return m + (["circle_centre"] if hit and surface in ("cylinder", "cone") else [])
    return ["sphere_fit", "cylinder_fit"] + (["circle_fit", "vertex"] if hit else [])


def _light(det: Any) -> Any:
    """The detection without its per-face features (they stay in the worker)."""
    d = copy.copy(det)
    d.features = None
    return d


class StepWorker:
    """One persistent OpenCascade worker process; ``call`` sends a command and waits, relaying progress."""

    def __init__(self) -> None:
        self.proc: Any = None
        self.conn: Any = None
        self.lock = threading.Lock()
        self.cancelled = threading.Event()        # set by ``cancel`` from another thread: the running call stops

    def _start(self) -> None:
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        a, b = ctx.Pipe()
        self.proc = ctx.Process(target=_worker_main, args=(b,), daemon=True, name="suspkin-step")
        self.proc.start()
        b.close()
        self.conn = a

    def alive(self) -> bool:
        return self.proc is not None and self.proc.is_alive()

    def call(self, cmd: str, args: Mapping[str, Any] | None = None, progress: Callable[[float, str], None] | None
             = None, timeout_s: float | None = None, stale: Callable[[], bool] | None = None) -> Any:
        """``stale`` (optional) says the caller no longer wants the answer: a cancel that came before this call
        cleared ``cancelled`` still stops it."""
        limit = float(timeout_s if timeout_s is not None else os.environ.get("SUSPKIN_CAD_TIMEOUT_S", STEP_TIMEOUT_S))
        with self.lock:
            if cmd == "load":
                self.cancelled.clear()
            if not self.alive():
                if cmd != "load":
                    raise StepImportError("the STEP worker is not running: load the STEP file again")
                self._start()
            self.conn.send((cmd, dict(args or {})))
            t0 = time.monotonic()
            while True:
                if self.cancelled.is_set() or (stale is not None and stale()):
                    self._kill()
                    raise StepImportError("cancelled: the STEP file was not read")
                if self.conn.poll(0.1):
                    try:
                        msg = self.conn.recv()
                    except (EOFError, OSError):
                        self._kill()
                        if self.cancelled.is_set():
                            raise StepImportError("cancelled: the STEP file was not read") from None
                        raise StepImportError("the STEP worker stopped (the file may be too large or damaged)") \
                            from None
                    if msg[0] == "progress":
                        if progress:
                            progress(msg[1], msg[2])
                        continue
                    if msg[0] == "ok":
                        return msg[1]
                    raise StepImportError(msg[1])
                if not self.proc.is_alive():
                    self._kill()
                    if self.cancelled.is_set():
                        raise StepImportError("cancelled: the STEP file was not read")
                    raise StepImportError("the STEP worker stopped (the file may be too large or damaged)")
                if time.monotonic() - t0 > limit:
                    self._kill()
                    raise StepImportError(f"reading the STEP file did not finish within {limit:g} s; the worker was "
                                          "stopped")

    def _kill(self) -> None:
        try:
            if self.proc is not None and self.proc.is_alive():
                self.proc.kill()
                self.proc.join(5)
        finally:
            self.proc, self.conn = None, None

    def cancel(self) -> None:
        """Stop the running call now, from any thread: the worker process is killed without waiting for the call's
        lock (a hung file never blocks a cancel); the call answers 'cancelled' and the next load starts a new
        worker."""
        self.cancelled.set()
        p = self.proc
        try:
            if p is not None and p.is_alive():
                p.kill()
        except (OSError, ValueError, AttributeError):
            pass

    def stop(self) -> None:
        if not self.lock.acquire(timeout=0.5):        # a call is running: kill it, then wait for it to let go
            self.cancel()
            if not self.lock.acquire(timeout=10.0):
                return
        try:
            if self.alive():
                try:
                    self.conn.send(("stop", {}))
                    self.proc.join(3)
                except (OSError, ValueError):
                    pass
            self._kill()
        finally:
            self.lock.release()


# ================================================================================================= import state

def _f(v: Any) -> list[float] | None:
    if v is None:
        return None
    return [float(c) for c in np.asarray(v, float)]


def _snap_dict(r: Any) -> dict[str, Any]:
    d = {"status": r.status, "mode": r.mode, "message": r.message, "point": _f(r.point), "exact": r.exact,
         "radius": None if r.radius is None else float(r.radius), "residual_rms_mm": r.residual_rms_mm,
         "residual_max_mm": r.residual_max_mm, "suggestion": r.suggestion}
    if r.axis is not None:
        d["axis"] = {"origin": _f(r.axis[0]), "direction": _f(r.axis[1])}
    if r.recipe.get("end"):
        d["end"] = r.recipe["end"]
    return d


class StepImport:
    """The state of one STEP import (one per server): the loaded file, the detection, the confirmed frame, the
    checklist rows of every corner, the user's part-to-body changes."""

    def __init__(self) -> None:
        self.worker = StepWorker()
        self.lock = threading.RLock()
        self.loading: dict[str, Any] | None = None     # a file being read: {path, fraction, message}
        self.load_error = ""
        self.generation = 0                            # a load answers only if no cancel or new load came since
        self.live_gen = 0                              # a live check answers only if its corner did not change since
        self._live_busy = False                        # a live-check worker thread is running
        self.reset()

    def reset(self) -> None:
        self.info: dict[str, Any] | None = None
        self.mesh: bytes | None = None
        self.det: Any = None
        self.frame: Any = None                         # detect.FrameProposal (current)
        self.frame_confirmed = False
        self.frame_source = ""
        self.loaded_radius: dict[str, float | None] = {"front": None, "rear": None}
        self.centre_cad: float | None = None           # lateral coordinate of the centre plane when not from wheels
        self.lab: dict[str, Any] = {"corners": {}}
        self.topology: dict[str, dict[str, Any]] = {}
        self.topology_proposed: dict[str, dict[str, Any]] = {}
        self.rows: dict[str, dict[str, dict[str, Any]]] = {}
        self.aliases: dict[str, dict[str, str]] = {}
        self.part_changes: dict[int, str] = {}
        self.part_props: dict[int, dict[str, str]] | None = None
        self.scale = 1.0
        self.use_right = True
        self.relocation: dict[str, Any] | None = None
        self.frame_change: dict[str, Any] | None = None
        #: the toe (deg, toe-in positive) uprights that are free to steer in the CAD are turned to, per axle; None
        #: keeps the CAD position; an axle left out uses the default (the steer removed, the static toe kept)
        self.toe: dict[str, float | None] = {}
        #: what the user skipped as not designed yet, per axle: {steering: {rack text}, damper: True}
        self.skipped: dict[str, dict[str, Any]] = {}
        #: the live kinematic check of each corner (``_live_start``): {state: running|ok|fail|incomplete|error, ...}
        self.live: dict[str, dict[str, Any]] = {}
        self._live_queue: dict[str, dict[str, Any]] = {}

    # ------------------------------------------------------------------ loading
    def cancel(self) -> dict[str, Any]:
        """Stop a file being read (at once: the worker is killed); the import is empty afterwards."""
        with self.lock:
            was = self.loading is not None
            self.generation += 1
            self.loading = None
            self.load_error = "cancelled" if was else self.load_error
        if was:
            self.worker.cancel()
        with self.lock:
            st = self.state()
            st["message"] = "reading the STEP file was cancelled" if was else ""
            return st

    def load(self, path: Any, scale: Any = None, progress: Callable | None = None,
             background: bool = False) -> dict[str, Any]:
        """Read a STEP file in the worker and detect. Runs outside ``self.lock`` (the other routes and ``state``
        answer meanwhile); a ``cancel`` or another load makes it answer 'cancelled' and changes nothing."""
        if not isinstance(path, str) or not path.strip():
            raise StepImportError("give the STEP file's path")
        p = Path(path.strip()).expanduser()
        if not p.is_absolute():
            raise StepImportError("give the STEP file's full path")
        if not p.is_file():
            raise StepImportError(f"no such file: {p}")
        if p.suffix.lower() not in (".step", ".stp"):
            raise StepImportError(f"{p.name} is not a STEP file (.step or .stp)")
        sc = 1.0 if scale is None else _pos(scale, "scale")
        from suspkin.cad.step import have_ocp
        if not have_ocp():
            raise StepImportError("STEP import needs OpenCascade (the suspkin[cad] extra), which this engine does "
                                  "not have")
        with self.lock:
            self.reset()
            self.generation += 1
            gen = self.generation
            self.loading = {"path": str(p), "fraction": 0.0, "message": "starting"}
            self.load_error = ""

        def prog(f: float, m: str) -> None:
            ld = self.loading
            if ld is not None and gen == self.generation:
                ld.update(fraction=float(f), message=str(m))
            if progress:
                progress(f, m)

        if background:
            def job() -> None:
                try:
                    self._read(p, sc, gen, prog)
                except Exception:  # noqa: BLE001 - the error is in the state (load_error)
                    pass
            threading.Thread(target=job, daemon=True, name="suspkin-step-load").start()
            with self.lock:
                return self.state()
        return self._read(p, sc, gen, prog)

    def _read(self, p: Path, sc: float, gen: int, prog: Callable[[float, str], None]) -> dict[str, Any]:
        try:
            out = self.worker.call("load", {"path": str(p), "scale": sc,
                                            "hang": bool(os.environ.get("SUSPKIN_TEST_STEP_HANG"))}, prog,
                                    stale=lambda: gen != self.generation)
        except StepImportError as exc:
            with self.lock:
                if gen == self.generation:
                    self.loading = None
                    self.load_error = str(exc)
            raise
        with self.lock:
            if gen != self.generation:
                raise StepImportError("cancelled: the STEP file was not read")
            self.loading = None
            self.scale = sc
            mesh = out.pop("mesh")
            self.info = out
            self.mesh = mesh_bytes(mesh)
            self._detected(out.pop("detection"))
            return self.state()

    def set_scale(self, scale: Any, progress: Callable | None = None) -> dict[str, Any]:
        """Recognise the hardpoints again with another unit. The scale changes only with the new detection: a
        detection that fails leaves the import as it was (its scale and its points)."""
        self._need()
        sc = _pos(scale, "scale")
        det = self.worker.call("detect", {"scale": sc}, progress)
        self.scale = sc
        self._detected(det)
        return self.state()

    def _detected(self, det: Any) -> None:
        self.det = det
        self.frame = det.frame
        self.frame_confirmed = False
        self.frame_source = "proposed" if det.frame is not None else ""
        self.lab = self._label() if self.frame is not None else {"corners": {}, "wheel_of": {}}
        tyre = {}
        for ax in ("front", "rear"):
            c = self.lab["corners"].get(LEFT_OF[ax]) or self.lab["corners"].get(RIGHT_OF[ax])
            if c is not None:
                self.topology[ax] = copy.deepcopy(c["topology"])
                self.topology_proposed[ax] = copy.deepcopy(c["topology"])
            w = self._wheel(LEFT_OF[ax]) or self._wheel(RIGHT_OF[ax])
            tyre[ax] = w.tyre_radius if w is not None else None
        self.tyre_radius = tyre
        self.part_props = None
        self._rebuild_rows()

    def _label(self, frame: Any = None) -> dict[str, Any]:
        """The labelled proposals for the current (or the given) frame, the toe asked for and whether the frame is
        confirmed (until it is, an uncertain front or up caps every point)."""
        from suspkin.cad.pick.detect import label
        return label(self.det, frame if frame is not None else self.frame, self.toe, confirmed=self.frame_confirmed)

    def _relabel(self) -> None:
        """Label again (a new toe, the frame confirmed, a picks file): picked and typed points are kept, and a
        confirmed proposal only when its point did not move."""
        old = self.rows
        self.lab = self._label()
        keep: dict[str, dict[str, Any]] = {}
        for c, rows in old.items():
            lab = self.lab["corners"].get(c) or {}
            for k, r in rows.items():
                if r["status"] == "skipped":
                    keep.setdefault(c, {})[k] = r            # a right-corner point left out of the symmetry check
                    continue
                if r["pick"] is None:
                    continue
                if r["source"] in ("picked", "typed"):
                    keep.setdefault(c, {})[k] = r
                    continue
                new = (lab.get("proposals") or {}).get(k) or (lab.get("suggested") or {}).get(k)
                if new is not None and r["choice"] >= 0:
                    new = new.alternatives[r["choice"]] if r["choice"] < len(new.alternatives) else None
                if new is not None and float(np.linalg.norm(new.point - np.asarray(r["pick"].point, float))) < 1e-9:
                    keep.setdefault(c, {})[k] = r
        self._rebuild_rows(keep)
        self.part_props = None
        self._reassume()

    def _wheel(self, corner: str) -> Any:
        wid = self.lab.get("wheel_of", {}).get(corner)
        return None if wid is None or self.det is None else self.det.wheels[wid]

    def _need(self) -> None:
        if self.info is None or self.det is None:
            raise StepImportError("no STEP file is loaded: load one first")

    # ------------------------------------------------------------------ checklist rows
    def _keys(self, axle: str) -> tuple[list[str], list[str], dict[str, str], list[tuple[str, str, str]]]:
        from suspkin.cad.pick.session import _parse_block
        from suspkin.model.hardpoints import POINT_NAMES, link_pairs, required_points
        block = self.topology.get(axle)
        if block is None:
            return [], [], {}, []
        top, errs = _parse_block(block)
        if top is None or errs:
            raise StepImportError("topology not valid: " + "; ".join(errs))
        req = list(required_points(top))
        return req, [], dict(POINT_NAMES), link_pairs(top)

    def _rebuild_rows(self, keep: Mapping[str, Mapping[str, Any]] | None = None) -> None:
        keep = keep or {}
        self.rows = {}
        for corner in ("FL", "FR", "RL", "RR"):
            axle = CORNER_AXLE[corner]
            if axle not in self.topology:
                continue
            req, _, names, _ = self._keys(axle)
            lab = self.lab["corners"].get(corner)
            rows: dict[str, dict[str, Any]] = {}
            for k in req:
                prop = lab["proposals"].get(k) if lab else None
                sug = None if prop is not None or not lab else (lab.get("suggested") or {}).get(k)
                old = (keep.get(corner) or {}).get(k)
                row = {"key": k, "description": names.get(k, k), "proposal": prop or sug, "choice": -1, "pick": None,
                       "status": "proposed" if (prop or sug) is not None else "missing",
                       "source": "detected" if prop else "suggested" if sug else "",
                       "suggested": sug is not None,
                       "reason": (lab["missing"].get(k) if lab else None) or
                       ("this corner was not found in the STEP file" if lab is None else
                        "not found: pick it in the view or type it"), "relocated": None,
                       "conf": None, "note": "", "how": None}
                if old is not None and old.get("status") == "skipped":
                    row.update(status="skipped", source="", pick=None)
                elif old is not None and old.get("pick") is not None:
                    row.update(pick=old["pick"], status=old["status"], source=old["source"], choice=old["choice"],
                               relocated=old.get("relocated"), conf=old.get("conf"), note=old.get("note", ""),
                               how=old.get("how"))
                rows[k] = row
            self.rows[corner] = rows

    def _row(self, corner: Any, key: Any) -> dict[str, Any]:
        self._need()
        if corner not in self.rows:
            raise StepImportError(f"unknown corner {corner!r} (corners: {', '.join(self.rows) or 'none'})")
        if key not in self.rows[corner]:
            raise StepImportError(f"{key!r} is not a hardpoint of the {corner} corner's topology")
        return self.rows[corner][key]

    def confirm(self, corner: Any = None, keys: Any = None, all_high: bool = False) -> dict[str, Any]:
        self._need()
        n = 0
        targets = [corner] if corner else list(self.rows)
        for c in targets:
            if c not in self.rows:
                raise StepImportError(f"unknown corner {c!r}")
            ks = list(keys) if keys else list(self.rows[c])
            for k in ks:
                row = self._row(c, k)
                if row["status"] != "proposed":
                    continue
                prop = row["proposal"] if row["choice"] < 0 else row["proposal"].alternatives[row["choice"]]
                if all_high and (prop.confidence != "high" or row["choice"] >= 0):
                    continue
                row.update(pick=self._own(prop.snap), status="confirmed", source=(
                    "suggested" if row.get("suggested") else "detected") if row["choice"] < 0 else "alternative",
                    conf=None, note="", how=None)
                n += 1
        out = self.state()
        out["message"] = f"{n} hardpoint(s) confirmed"
        return out

    def _own(self, snap: Any) -> Any:
        """A pick bound to this STEP file: a suggested mirror image is a typed point that records no file yet (the
        pick session refuses a pick that does not say which STEP file it belongs to)."""
        from suspkin.cad.pick.snap import typed_point
        if snap is not None and snap.status == "typed" and not snap.recipe.get("step_sha256"):
            return typed_point(snap.point, self.info["sha256"], str(snap.recipe.get("note") or ""))
        return snap

    def unconfirm(self, corner: Any, key: Any) -> dict[str, Any]:
        row = self._row(corner, key)
        row.update(pick=None, status="proposed" if row["proposal"] is not None else "missing", source=(
            "suggested" if row.get("suggested") else "detected") if row["proposal"] is not None else "", choice=-1,
            conf=None, note="", how=None)
        self._changed([CORNER_AXLE[corner]])             # an undone alternative or typed point moves the corner
        return self.state()

    def choose(self, corner: Any, key: Any, index: Any) -> dict[str, Any]:
        row = self._row(corner, key)
        if row["proposal"] is None:
            raise StepImportError(f"{corner} {key}: there is no proposal to choose from")
        try:
            i = int(index)
        except (TypeError, ValueError):
            raise StepImportError("index must be a whole number") from None
        alts = row["proposal"].alternatives
        if not -1 <= i < len(alts):
            raise StepImportError(f"{corner} {key}: no alternative {i} (there are {len(alts)})")
        prop = row["proposal"] if i < 0 else alts[i]
        row.update(choice=i, pick=self._own(prop.snap), status="confirmed", source=(
            "suggested" if row.get("suggested") else "detected") if i < 0 else "alternative", conf=None, note="",
            how=None)
        self._changed([CORNER_AXLE[corner]])
        return self.state()

    def snap(self, face: Any, hit: Any = None, mode: Any = None, end: Any = None) -> dict[str, Any]:
        """The snaps a clicked face offers, nothing assigned. First the joint features of the click
        (``detect.pick_features``: a ball's sphere centre, a clevis's point on its bolt midway between the lugs, a
        bush, bore or bearing mid-plane on its axis, each the detection's own exact snap, mode ``joint``); with none
        within reach of the click, the click on the exact face (``surface_point``: a point on a surface, not a joint
        centre). Then the face's own snaps (sphere centre, cylinder axis, ...). ``snapped``: what the first one is;
        ``choices``: how many joint features are near (more than one: the user chooses, nothing is preferred)."""
        self._need()
        args = {"face": _int(face, "face"), "hit": _vec_or_none(hit, "hit"), "mode": mode, "end": end}
        if mode is not None and not isinstance(mode, str):
            raise StepImportError("mode must be a snap mode name")
        if end is not None and end not in ("start", "end"):
            raise StepImportError("end must be 'start' or 'end'")
        out = self.worker.call("snap", args)
        out["results"] = [_snap_dict(r) for r in out["results"]]
        if mode is not None:
            return out
        cands = self._pick_features(args["face"], out["instance"], args["hit"])
        first: list[dict[str, Any]] = [self._feature_dict(c) for c in cands]
        if not first and args["hit"] is not None:
            sp = self.worker.call("snap", {**args, "mode": "surface_point"})["results"]
            if sp and sp[0].ok:
                d = _snap_dict(sp[0])
                d.update(label=SURFACE_LABEL, surface=True)
                first.append(d)
        out["results"] = first + out["results"]
        out["choices"] = len(cands)
        out["snapped"] = (first[0]["label"] if first else None) if len(cands) <= 1 else None
        return out

    def _pick_features(self, face: int, inst: Any, hit: Any) -> list[dict[str, Any]]:
        from suspkin.cad.pick.detect import pick_features
        if self.det is None:
            return []
        return pick_features(self.det, face, None if inst is None else int(inst), hit)

    def _feature_dict(self, c: Mapping[str, Any]) -> dict[str, Any]:
        sn = self.det.snaps[c["feature"]]
        d = _snap_dict(sn)
        d.update(mode="joint", feature=c["feature"], label="snapped: " + c["label"], distance_mm=c["distance_mm"],
                 direct=bool(c["direct"]), point=_f(c["point"]))
        return d

    def assign(self, corner: Any, key: Any, face: Any, mode: Any, hit: Any = None, end: Any = None,
               accept_fit: bool = False, feature: Any = None) -> dict[str, Any]:
        """Assign a snap of a clicked face to a row: ``mode`` ``joint`` with ``feature`` (one of the click's joint
        features, ``snap``: the detection's exact snap, labelled 'snapped: ...'), ``surface_point`` (a point on a
        surface, not a joint centre: low confidence, listed in step 4) or a face snap mode."""
        row = self._row(corner, key)
        if not isinstance(mode, str):
            raise StepImportError("give the snap mode (from the face's snap preview)")
        fid = _int(face, "face")
        hv = _vec_or_none(hit, "hit")
        if mode == "joint":
            if not isinstance(feature, str):
                raise StepImportError("give the joint feature (from the face's snap preview)")
            inst = self._face_instance(fid)
            cands = {c["feature"]: c for c in self._pick_features(fid, inst, hv)}
            if feature not in cands:
                raise StepImportError(f"{corner} {key}: {feature!r} is not a joint feature of face {fid} near the click")
            r = copy.deepcopy(self.det.snaps[feature])
            lab = "snapped: " + cands[feature]["label"]
            row.update(pick=r, status="confirmed", source="picked", choice=-1, conf="high", note=lab, how="joint")
            part = self.info["instances"][inst]["display"] if inst is not None else "?"
        else:
            out = self.worker.call("snap", {"face": fid, "hit": hv, "mode": mode, "end": end})
            r = out["results"][0] if out["results"] else None
            if r is None or not r.ok:
                raise StepImportError(f"{corner} {key}: nothing assigned: {r.message if r else 'no snap'}")
            if r.status == "fit" and not accept_fit:
                raise StepImportError(f"{corner} {key}: this is a least-squares fit (RMS residual "
                                      f"{r.residual_rms_mm:.3g} mm), not an exact point: accept it as a fit explicitly")
            part = out["part"]
            if mode == "surface_point":
                lab = SURFACE_LABEL
                row.update(pick=r, status="confirmed", source="picked", choice=-1, conf="low", note=lab, how="surface")
            else:
                lab = f"{r.status}, {r.mode}"
                row.update(pick=r, status="confirmed", source="picked", choice=-1, conf=None, note="", how=None)
        self._changed([CORNER_AXLE[corner]])
        st = self.state()
        st["message"] = f"{corner} {key} assigned ({lab}) on part {part}"
        return st

    def _face_instance(self, face: int) -> int | None:
        """The part a global face id belongs to."""
        import bisect
        inst = [x for x in self.info["instances"] if x["n_faces"]]
        firsts = [x["first_face"] for x in inst]
        i = bisect.bisect_right(firsts, face) - 1
        if i < 0 or face >= inst[i]["first_face"] + inst[i]["n_faces"]:
            return None
        return int(inst[i]["index"])

    def coords(self, corner: Any, key: Any, xyz: Any, frame: Any = None) -> dict[str, Any]:
        """Typed coordinates (mm): in the STEP file's axes (``frame`` 'cad', the default) or in the vehicle frame
        (``frame`` 'vehicle': x forward, y left, z up from the origin on the ground, the centre plane and the front
        axle line, as the checklist shows them). Checked at once (``live``)."""
        from suspkin.cad.pick.snap import typed_point
        row = self._row(corner, key)
        v = _vec_or_none(xyz, "xyz")
        if v is None:
            raise StepImportError("xyz must be three numbers (mm, the STEP file's frame)")
        if frame not in (None, "cad", "vehicle"):
            raise StepImportError("frame must be 'cad' (the STEP file's axes) or 'vehicle'")
        veh = None
        if frame == "vehicle":
            if not self.frame_confirmed:
                raise StepImportError("confirm the frame first (step 2): the vehicle frame is not settled until then; "
                                      "or enter the point in the STEP file's axes")
            p = self.from_vehicle(v)
            if p is None:
                raise StepImportError("the vehicle frame is not known yet (frame or front loaded radius not set): "
                                      "enter the point in the STEP file's axes")
            veh, v = [float(c) for c in v], [float(c) for c in p]
        pick = typed_point(v, self.info["sha256"], "typed by hand" + (" in the vehicle frame" if veh else ""))
        if veh is not None:
            pick.recipe["vehicle"] = veh      # kept in vehicle terms: moves with the origin (``_rederive``)
        row.update(pick=pick, status="confirmed", source="typed",
                   choice=-1, conf=None, note="typed by hand", how="hand")
        self._changed([CORNER_AXLE[corner]])
        return self.state()

    def alias(self, corner: Any, key: Any, alias: Any) -> dict[str, Any]:
        self._row(corner, key)
        if alias is not None and (not isinstance(alias, str) or len(alias) > 80):
            raise StepImportError("alias must be a short text")
        a = (alias or "").strip()
        if a:
            self.aliases.setdefault(corner, {})[key] = a
        else:
            self.aliases.get(corner, {}).pop(key, None)
        return self.state()

    # ------------------------------------------------------------------ express path, mirror, fill
    def express(self, loaded_radius: Any = None, progress: Callable | None = None,
                frame_ok: bool = False, skip_steering: Any = ()) -> dict[str, Any]:
        """'Accept and check'. With the loaded radius given (else the one set, else the tyre's radius in the CAD):

        * a frame proposed below high confidence and not confirmed yet stops here: ``express.next`` 2, with the
          reason in one line (which axle is the front, or which way is up, is a guess); ``frame_ok`` (the user
          looked at it: "Confirm the frame and continue") goes on;
        * the frame is confirmed and every proposal at high or medium confidence is accepted (suggested ones too);
          a low-confidence proposal is never accepted: it is listed to look at, with the missing points;
        * nothing missing and nothing low: the checks run (``validation``, ``next`` 4); else ``next`` 3.

        ``express.accepted`` lists, frame first, what was taken at less than high confidence: the frame, each axle's
        free uprights with the toe they are turned to and where it came from, and the points. ``steering_only``: the
        axles whose only missing points are their tie rods (or toe links), which ``skip_steering`` (the user's
        explicit "skip: not designed yet") assumes for zero bump steer (``skip``). On an error nothing is changed (the
        frame, the rows and the loaded radius are put back)."""
        self._need()
        if self.frame is None:
            raise StepImportError("no frame was proposed (fewer than four wheels found): set forward and up in step 2")
        snap = self._snapshot()
        try:
            return self._express(loaded_radius, progress, frame_ok, skip_steering)
        except Exception:
            self._restore(snap)
            raise

    def _snapshot(self) -> dict[str, Any]:
        return {"frame": self.frame, "frame_confirmed": self.frame_confirmed, "frame_source": self.frame_source,
                "loaded_radius": dict(self.loaded_radius), "lab": self.lab, "topology": copy.deepcopy(self.topology),
                "topology_proposed": copy.deepcopy(self.topology_proposed), "toe": dict(self.toe),
                "frame_change": self.frame_change, "part_props": self.part_props,
                "skipped": copy.deepcopy(self.skipped),
                "rows": {c: {k: dict(r) for k, r in rows.items()} for c, rows in self.rows.items()}}

    def _restore(self, snap: Mapping[str, Any]) -> None:
        for k, v in snap.items():
            setattr(self, k, v)
        self._live_refresh()

    def _steering_only(self) -> list[str]:
        """The axles whose missing points are all tie-rod or toe-link points (a steering not designed yet)."""
        out = []
        for ax in ("front", "rear"):
            miss = [k for c in (LEFT_OF[ax], RIGHT_OF[ax]) for k, r in (self.rows.get(c) or {}).items()
                    if r["status"] == "missing"]
            if miss and all(k in ("TRO", "TRI") for k in miss):
                out.append(ax)
        return out

    def _express(self, loaded_radius: Any, progress: Callable | None, frame_ok: bool,
                 skip_steering: Any = ()) -> dict[str, Any]:
        if skip_steering and (not isinstance(skip_steering, (list, tuple)) or
                              any(a not in ("front", "rear") for a in skip_steering)):
            raise StepImportError("skip_steering must be a list of axles (front, rear)")
        lr: dict[str, float] = {}
        notes: list[str] = []
        given = loaded_radius if isinstance(loaded_radius, Mapping) else {}
        if loaded_radius is not None and not isinstance(loaded_radius, Mapping):
            raise StepImportError("loaded_radius must be {front, rear} in mm")
        tyre = getattr(self, "tyre_radius", {}) or {}
        for ax in ("front", "rear"):
            if given.get(ax) is not None:
                lr[ax] = _pos(given[ax], f"loaded_radius.{ax}")
            elif self.loaded_radius.get(ax):
                lr[ax] = float(self.loaded_radius[ax])
            elif tyre.get(ax):
                lr[ax] = float(tyre[ax])
            if ax in lr and tyre.get(ax) and abs(lr[ax] - float(tyre[ax])) < 0.05:
                notes.append(f"the {ax} loaded radius is the radius of the tyre drawn in the CAD ({lr[ax]:.1f} mm). A "
                             "CAD tyre is usually drawn unloaded: the ground, and with it every height in the vehicle "
                             "frame, is off by the tyre's deflection under load (5 to 15 mm is usual). Type the "
                             "loaded radius in step 2 if you know it: the points follow")
        missing_lr = [ax for ax in ("front", "rear") if ax in self.topology and ax not in lr]
        if missing_lr:
            raise StepImportError("give the loaded radius of the " + " and ".join(missing_lr) + " wheels (mm): no tyre "
                                  "was found in the CAD to start from")
        fconf = self.frame.confidence
        below = not self.frame_confirmed and fconf != "high" and self.frame_source != "user"
        why = self._frame_doubt()
        if below and not frame_ok:
            self.set_frame({"loaded_radius": lr})
            st = self.state()
            msg = (f"The frame is proposed at {fconf} confidence: {why}. Check it in the view, then Confirm the "
                   "frame and continue")
            st["express"] = {"accepted": [], "n_accepted": 0, "missing": [], "notes": notes, "next": 2,
                             "loaded_radius": lr, "frame": {"confidence": fconf, "why": why},
                             "steering_only": self._steering_only()}
            st["message"] = msg
            return st
        self.set_frame({"loaded_radius": lr, "confirm": True})
        accepted: list[dict[str, Any]] = []
        if below:
            accepted.append({"corner": None, "key": None, "step": 2, "confidence": fconf, "kind": "frame",
                             "what": f"the frame, proposed at {fconf} confidence ({why}), confirmed by you"})
        for ax, rec in (self.lab.get("free_steer") or {}).items():
            free = list(rec.get("free") or [])
            if not free:
                continue
            tgt = rec.get("target_toe_deg")
            if tgt is None:
                one = len(free) == 1
                how = ("kept as it sits in the CAD" if one else "kept as they sit in the CAD") + (
                    " (as you chose in step 2)" if ax in self.toe else
                    " (the other side's mirror image: not turned)" if one else " (mirror images: not steered)")
            else:
                src = ("typed by you in step 2" if ax in self.toe else
                       "the default: the steer removed, the static toe kept" if len(free) == 2 else
                       "the default: the other side's toe")
                how = f"turned about the kingpin to {float(tgt):+.2f} deg toe ({src})"
            accepted.append({"corner": None, "key": None, "step": 2, "confidence": "medium", "kind": "toe",
                             "axle": ax, "what": f"the {ax} upright{'s' if len(free) > 1 else ''} "
                                                 f"{' and '.join(free)}: nothing holds "
                                                 f"{'them' if len(free) > 1 else 'it'} in the CAD (no tie rod or toe "
                                                 f"link), so the toe is not CAD geometry: {how}"})
        n = 0
        low: list[dict[str, Any]] = []
        for c, rows in self.rows.items():
            for k, row in rows.items():
                if row["status"] != "proposed":
                    continue
                prop = row["proposal"] if row["choice"] < 0 else row["proposal"].alternatives[row["choice"]]
                why_p = prop.evidence[-1] if prop.evidence else ""
                if prop.confidence == "low":
                    low.append({"corner": c, "key": k, "low": True, "what": why_p, "step": 3,
                                "exported": c in LEFT_OF.values(),
                                "mirror": self._mirror_source(c, k) is not None})
                    continue
                if prop.confidence != "high" or row.get("suggested"):
                    accepted.append({"corner": c, "key": k, "step": 3, "confidence": prop.confidence,
                                     "suggested": bool(row.get("suggested")), "what": why_p})
                row.update(pick=self._own(prop.snap), status="confirmed", source=(
                    "suggested" if row.get("suggested") else "detected") if row["choice"] < 0 else "alternative",
                    conf=None, note="", how=None)
                n += 1
        for ax in skip_steering or ():
            if ax in self._steering_only():
                self._assume_steering(ax)
        missing = [{"corner": c, "key": k, "mirror": self._mirror_source(c, k) is not None,
                    "skip": self.skip_kind(c, k)}
                   for c, rows in self.rows.items() for k, r in rows.items() if r["status"] == "missing"]
        out: dict[str, Any] = {}
        blocking = missing + [x for x in low if x["exported"]]   # a right corner is for the symmetry check only
        if not blocking:
            if progress:
                progress(0.2, "checking the car")
            out["validation"] = self.validate()
        else:
            self._live_start(list(self.topology))       # the complete axles are checked meanwhile
        st = self.state()
        st.update(out)
        st["express"] = {"accepted": accepted, "n_accepted": n, "missing": missing + low, "low": low,
                         "steering_only": self._steering_only(), "assumed": copy.deepcopy(self.skipped),
                         "notes": notes, "next": 3 if blocking else 4, "loaded_radius": lr}
        parts = [f"{n} hardpoints accepted"]
        if missing:
            parts.append(f"{len(missing)} not in the CAD")
        if low:
            parts.append(f"{len(low)} at low confidence left for you to look at")
        st["message"] = "; ".join(parts) + (": give them in step 3" if blocking else "; checked")
        return st

    def _frame_doubt(self) -> str:
        """Why the proposed frame is not certain, in one line (the evidence that says to check)."""
        ev = list(getattr(self.frame, "evidence", None) or [])
        doubt = [e for e in ev if "check" in e or "guess" in e]
        line = (doubt or ev or ["front: the wheels alone do not settle it"])[0]
        # one line: what is uncertain, and the reason in a few words (the whole evidence is listed in step 2)
        if line.startswith("front"):
            head = "which axle is the front is not certain"
        elif line.startswith("up"):
            head = "which way is up is not certain"
        else:
            return re.sub(r"[:;,]?\s*(a guess,?\s*)?check\.?$", "", line).rstrip(": ;,")
        why = ("only one axle has steering links in the CAD" if "only one axle has links" in line else
               "one axle has no tie rod or rack in the CAD" if "no tie rod or rack" in line else
               "the wheels alone do not settle it")
        return f"{head}: {why}"

    # ------------------------------------------------------------------ skip: not designed yet
    def skip_kind(self, corner: str, key: str) -> str | None:
        """What "Skip: not designed yet" does for this row: 'steering' (an assumed zero-bump-steer tie rod or toe
        link, on both corners of the axle), 'damper' (the axle's damper left out: the model runs without it), 'symmetry'
        (a right-corner point: that side only feeds the symmetry check) or None (the car cannot run without it)."""
        if key in ("TRO", "TRI"):
            return "steering"
        if corner in RIGHT_OF.values():
            return "symmetry"
        if key in ("RD", "DC") and (self.topology.get(CORNER_AXLE[corner]) or {}).get("rod", {}).get("type") not in \
                (None, "none"):
            return "damper"
        return None

    def skip(self, corner: Any, key: Any, undo: bool = False) -> dict[str, Any]:
        """'Skip: not designed yet' (``skip_kind``), or put it back (``undo``). Never silent: the state's ``skipped``
        and step 4's ``assumed`` line say what was skipped or assumed."""
        ax = CORNER_AXLE.get(corner) if isinstance(corner, str) else None
        if undo and key in ("RD", "DC") and ax and "damper" in self.skipped.get(ax, {}):
            row, kind = None, "damper"                 # the rows are gone with the damper: put it back
        else:
            row = self._row(corner, key)
            kind = self.skip_kind(corner, key)
        if kind is None:
            raise StepImportError(f"{corner} {key} cannot be skipped: the corner does not move without it. Pick it, "
                                  "enter it, mirror it or fill it from a hardpoint file")
        if kind == "steering":
            if undo:
                for c in (LEFT_OF[ax], RIGHT_OF[ax]):
                    for k in ("TRO", "TRI"):
                        r = (self.rows.get(c) or {}).get(k)
                        if r is not None and r.get("how") == "assumed":
                            self.unconfirm(c, k)
                self.skipped.get(ax, {}).pop("steering", None)
            else:
                self._assume_steering(ax, extra=[(corner, key)])
        elif kind == "damper":
            blk = self.topology[ax]
            has_rod = (blk.get("rod") or {}).get("type") not in (None, "none")
            if undo:
                was = (self.skipped.get(ax, {}).get("damper") or {}).get("was")
                blk["damper"] = {"attach": was if was in ("rocker", "lower_wishbone", "upper_wishbone", "upright")
                                 and (was != "rocker" or has_rod) else "rocker" if has_rod else "lower_wishbone"}
                self.skipped.get(ax, {}).pop("damper", None)
            else:
                was = (blk.get("damper") or {}).get("attach")
                blk["damper"] = {"attach": "none"}
                self.skipped.setdefault(ax, {})["damper"] = {"text": f"the {ax} damper is left out (not designed yet): "
                                                                     "the corners move without it; no wheel rate",
                                                             "was": was if was not in (None, "none") else None}
            self._rebuild_rows({c: rows for c, rows in self.rows.items()})
            self.part_props = None
        else:
            if undo:
                row.update(status="proposed" if row["proposal"] is not None else "missing", pick=None, choice=-1,
                           source=("suggested" if row.get("suggested") else "detected") if row["proposal"] is not None
                           else "")
            else:
                row.update(status="skipped", pick=None, source="", choice=-1, conf=None, note="", how=None)
        for a in list(self.skipped):
            if not self.skipped[a]:
                del self.skipped[a]
        self._live_refresh([ax])
        st = self.state()
        st["message"] = ((f"{corner} {key} put back" if undo else f"{corner} {key} skipped") if kind == "symmetry" else
                         (self.skipped.get(ax, {}).get(kind, {}).get("text") or
                          (f"the {ax} {self._link_words(ax)} put back" if kind == "steering" else f"the {ax} {kind} put back")))
        return st

    def _assume_steering(self, ax: str, extra: Any = (), only_assumed: bool = False) -> None:
        """The axle's tie rods (or toe links) assumed for zero bump steer (``cad.pick.assume``): typed, low confidence,
        labelled 'assumed: steering not designed'. What is assumed: the rows that are missing, those already assumed,
        and ``extra`` (the (corner, key) rows the user skipped explicitly); a tie rod the CAD holds is never replaced.
        ``only_assumed``: place again only the rows already assumed (after a point changed). The record
        ``skipped[ax].steering`` always lists exactly the corners and points that are assumed."""
        from suspkin.cad.pick.assume import label_for, zero_bump_steer
        from suspkin.cad.pick.snap import typed_point
        LABEL, _ = label_for(self._rack(ax))
        what = self._link_words(ax)
        if not self.frame_confirmed:
            raise StepImportError(f"confirm the frame first (step 2): the assumed {what} are placed in the vehicle frame")
        M = np.array([1.0, -1.0, 1.0])
        extra = {tuple(x) for x in extra}
        plan: dict[str, tuple[list[str], dict[str, Any]]] = {}
        for c in (LEFT_OF[ax], RIGHT_OF[ax]):
            rows = self.rows.get(c)
            if not rows:
                continue
            need = [k for k in ("TRO", "TRI") if k in rows and (rows[k].get("how") == "assumed" or (not only_assumed and (
                rows[k]["status"] == "missing" or (c, k) in extra)))]
            if not need:
                continue
            sg = M if c in RIGHT_OF.values() else np.ones(3)
            P = {}
            for k in rows:
                if k in need:
                    continue
                p = self._point(c, k)
                if p is not None:
                    P[k] = np.asarray(self.to_vehicle(p), float) * sg
            try:
                res = zero_bump_steer(P)
            except ValueError as exc:
                raise StepImportError(f"{c}: the {what} cannot be assumed: {exc}") from None
            plan[c] = (need, {**res, "sg": sg})
        if not plan:
            if only_assumed:
                self.skipped.get(ax, {}).pop("steering", None)
                return
            raise StepImportError(f"the {ax} {what} are all in the CAD: nothing to assume")
        for c, (need, res) in plan.items():           # every corner computed before any row changes
            for k in need:
                v = [float(x) for x in np.asarray(res[k], float) * res["sg"]]
                pick = typed_point(self.from_vehicle(v), self.info["sha256"], LABEL)
                pick.recipe.update(vehicle=v, assumed="steering")
                self.rows[c][k].update(pick=pick, status="confirmed", source="typed", choice=-1, conf="low",
                                       note=LABEL, how="assumed")
        self._steering_record(ax, {c: res for c, (_, res) in plan.items()})

    def _steering_record(self, ax: str, res: Mapping[str, Any] | None = None) -> None:
        """``skipped[ax].steering`` from the rows that are assumed now (exactly which corners and points), with the
        rack hint from the left corner's (or the only) placement."""
        from suspkin.cad.pick.assume import label_for
        _, NOTE = label_for(self._rack(ax))
        corners = {c: [k for k in ("TRO", "TRI") if (self.rows.get(c) or {}).get(k, {}).get("how") == "assumed"]
                   for c in (LEFT_OF[ax], RIGHT_OF[ax])}
        corners = {c: v for c, v in corners.items() if v}
        if not corners:
            self.skipped.get(ax, {}).pop("steering", None)
            if ax in self.skipped and not self.skipped[ax]:
                del self.skipped[ax]
            return
        old = (self.skipped.get(ax) or {}).get("steering") or {}
        L = (res or {}).get(LEFT_OF[ax]) or next(iter((res or {}).values()), None)
        rack = (self.topology.get(ax) or {}).get("steering", {}).get("type") == "rack"
        if L is not None:
            tri = [float(x) for x in np.asarray(L["TRI"]) * L["sg"]]
            where = f"x {tri[0]:.0f} mm, z {tri[2]:.0f} mm, y +-{abs(tri[1]):.0f} mm (vehicle frame)"
            hint = (f"for zero bump steer the inner tie-rod points go at {where}: a rack about {2 * abs(tri[1]):.0f} mm "
                    "between the inner ball joints" if rack else
                    f"for no toe change over bump the toe links' chassis ends go at {where}")
            length, arm = L["length_mm"], L["arm_mm"]
        else:
            hint, length, arm = old.get("hint", ""), old.get("tie_rod_mm"), old.get("arm_mm")
        which = "; ".join(f"{c} {', '.join(v)}" for c, v in corners.items())
        text = (f"{ax} steering not designed: tie rods assumed for zero bump steer at design (by construction, not "
                f"measured): {which}" if rack else
                f"{ax} toe links (fixed, no steering) not designed: assumed for no toe change over bump at design (by "
                f"construction, not measured): {which}")
        self.skipped.setdefault(ax, {})["steering"] = {"text": text, "hint": hint, "note": NOTE, "corners": corners,
                                                       "tie_rod_mm": length, "arm_mm": arm}

    def _rack(self, ax: str) -> bool:
        """The axle steers with a rack (its links are tie rods); else fixed toe links (no steering)."""
        return ((self.topology.get(ax) or {}).get("steering") or {}).get("type", "rack") == "rack"

    def _link_words(self, ax: str) -> str:
        """The axle's steering links in words: 'tie rods', or 'toe links (fixed, no steering)'."""
        return "tie rods" if self._rack(ax) else "toe links (fixed, no steering)"

    def _reassume(self, axles: Any = None) -> None:
        """Place the assumed steering again where a point it depends on changed (a pick, typed or filled point, an
        undo, a relabel, a picks file): only the rows already assumed, never one the user put back. When it cannot be
        placed any more, the assumed rows go back to missing (said in the record's absence)."""
        for ax in (axles if axles is not None else list(self.topology)):
            if not any(r.get("how") == "assumed" for c in (LEFT_OF[ax], RIGHT_OF[ax])
                       for r in (self.rows.get(c) or {}).values()):
                self._steering_record(ax)
                continue
            try:
                self._assume_steering(ax, only_assumed=True)
            except StepImportError:
                for c in (LEFT_OF[ax], RIGHT_OF[ax]):
                    for k, r in (self.rows.get(c) or {}).items():
                        if r.get("how") == "assumed":
                            r.update(pick=None, status="missing", source="", choice=-1, conf=None, note="", how=None)
                self._steering_record(ax)

    def _mirror_source(self, corner: str, key: str) -> tuple[str, np.ndarray, Mapping[str, Any]] | None:
        """The other side's point of ``key`` (picked, confirmed or proposed) to mirror, or None."""
        other = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}[corner]
        p = self._point(other, key)
        row = (self.rows.get(other) or {}).get(key)
        return None if p is None or row is None else (other, p, row)

    def mirror(self, corner: Any, key: Any) -> dict[str, Any]:
        """'Mirror from the other side': the other side's point of the same key mirrored about the centre plane of
        the vehicle frame (typed: medium when the other side's point is from the CAD geometry, else low). Checked at
        once (``live``)."""
        from suspkin.cad.pick.snap import typed_point
        row = self._row(corner, key)
        src = self._mirror_source(corner, key)
        if src is None:
            raise StepImportError(f"{corner} {key}: the other side has no {key} to mirror")
        other, p, orow = src
        v = self.to_vehicle(p)
        if v is None:
            raise StepImportError("the vehicle frame is not known yet (frame or front loaded radius not set)")
        q = self.from_vehicle(np.asarray(v, float) * np.array([1.0, -1.0, 1.0]))
        cad = orow["source"] not in ("typed", "suggested") and (orow["pick"] is None or orow["pick"].status != "typed")
        note = f"mirrored from {other} {key}"
        pick = typed_point(q, self.info["sha256"], note)
        pick.recipe["mirror_of"] = [other, str(key)]      # moves with the centre plane (``_rederive``)
        row.update(pick=pick, status="confirmed", source="typed", choice=-1,
                   conf="medium" if cad else "low", note=note, how="mirror")
        self._changed([CORNER_AXLE[corner]])
        st = self.state()
        st["message"] = f"{corner} {key}: {note}"
        return st

    def fill(self, path: Any, accept_poor: bool = False, progress: Callable | None = None,
             accept_shift: bool = False) -> dict[str, Any]:
        """'Fill missing from a hardpoint file': every point the file has is brought into the STEP file's axes (the
        confirmed frame and origin), aligned by the points both hold (a least-squares rigid fit on the points found
        in the CAD, ``fill.rigid_fit``, in mm), and only the missing rows are filled: typed, medium confidence,
        citing the file.

        Nothing is filled (``fill.ok`` False, the reason in words, the worst points always listed) when the shared
        points cannot tell a wrong file apart (fewer than six unless they are on two corners, on a line or in a
        plane, a mirror image, a turn above 3 deg), when the alignment is poor (RMS above ``FIT_RMS_MAX_MM`` or one
        residual above ``FIT_MAX_MM``, or the error it puts on the farthest filled point above ``FILL_ERR_MAX_MM``):
        ``accept_poor`` fills anyway, at low confidence, the RMS in the note; or when the file's origin is more than
        ``MAX_SHIFT_MM`` from ours: ``accept_shift`` fills (an origin of its own is no error in itself)."""
        from suspkin.cad.pick.fill import (FILL_ERR_MAX_MM, FIT_MAX_MM, FIT_RMS_MAX_MM, MAX_SHIFT_MM, FillError,
                                           read_source, rigid_fit)
        from suspkin.cad.pick.snap import typed_point
        self._need()
        if not isinstance(path, str) or not path.strip():
            raise StepImportError("give the hardpoint file's path")
        if not self.frame_confirmed:
            raise StepImportError("confirm the frame first (step 2): the file's points are brought into the STEP "
                                  "file's axes with it")
        o, why = self.origin()
        if o is None:
            raise StepImportError(f"the origin is not known yet: {why}")
        try:
            src = read_source(path.strip())
        except FillError as exc:
            raise StepImportError(str(exc)) from None
        sc = float(self.scale)
        by = {(c["axle"], c["side"]): c for c in src["corners"]}
        pairs: list[tuple[str, str, np.ndarray, np.ndarray]] = []        # (corner, key, file mm, STEP mm)
        todo: list[tuple[str, str, np.ndarray]] = []
        absent: list[str] = []
        for c, rows in self.rows.items():
            fc = by.get((CORNER_AXLE[c], "left" if c.endswith("L") else "right"))
            for k, row in rows.items():
                fp = None if fc is None else fc["points"].get(k)
                cad = self._cad_point(row)
                if fp is not None:
                    fp_mm = self.from_vehicle(fp) * sc
                    if cad is not None:
                        pairs.append((c, k, fp_mm, cad * sc))
                    if row["status"] == "missing":
                        todo.append((c, k, fp_mm))
                elif row["status"] == "missing":
                    absent.append(f"{c} {k}")
        rep: dict[str, Any] = {"file": src["name"], "kind": src["kind"], "notes": list(src["notes"]),
                               "absent": absent, "filled": [], "ok": False, "poor": False, "shifted": False}

        def answer(msg: str) -> dict[str, Any]:
            if rep["notes"]:
                msg += ". The file's own warnings: " + "; ".join(rep["notes"][:3])
            rep["message"] = msg
            st = self.state()
            st["fill"] = rep
            st["message"] = msg
            return st
        if not todo:
            return answer(f"{src['name']} has none of the missing points ({', '.join(absent)})" if absent else
                          "nothing is missing: nothing to fill")
        corners_shared = sorted({c for c, *_ in pairs})
        if len(pairs) < 6 and len(corners_shared) < 2:
            return answer(f"{src['name']} shares only {len(pairs)} point(s) of the CAD with the STEP file "
                          f"({', '.join(f'{c} {k}' for c, k, _, _ in pairs) or 'none'}): too few to place its points "
                          "safely (six, or points on two corners): nothing was filled")
        fit = rigid_fit([p[2] for p in pairs], [p[3] for p in pairs], [p[2] for p in todo])
        if "residuals" in fit:
            worst = sorted(zip(fit["residuals"], [f"{c} {k}" for c, k, _, _ in pairs]), reverse=True)[:3]
            rep.update(rms_mm=fit["rms_mm"], max_mm=fit["max_mm"], n_shared=fit["n"],
                       worst=[{"point": nm, "mm": float(d)} for d, nm in worst], angle_deg=fit["angle_deg"],
                       shift_mm=fit["shift_mm"], fill_err_mm=fit.get("fill_err_mm"))
        worst_txt = ("; worst: " + ", ".join(f"{w['point']} {w['mm']:.2f} mm" for w in rep["worst"])
                     if rep.get("worst") else "")
        if not fit["ok"]:
            rep["refused"] = fit.get("code")
            return answer(f"{src['name']} cannot be aligned with the STEP file safely: {fit['why']}{worst_txt}: "
                          "nothing was filled")
        poor = []
        if fit["rms_mm"] > FIT_RMS_MAX_MM:
            poor.append(f"the {fit['n']} shared points are {fit['rms_mm']:.1f} mm apart (RMS) after the best "
                        f"alignment, more than {FIT_RMS_MAX_MM:g} mm")
        if fit["max_mm"] > FIT_MAX_MM:
            poor.append(f"one is {fit['max_mm']:.1f} mm off, more than {FIT_MAX_MM:g} mm")
        if (fit.get("fill_err_mm") or 0.0) > FILL_ERR_MAX_MM:
            poor.append(f"the filled points, up to {fit['lever_mm']:.0f} mm from the shared ones, may be "
                        f"{fit['fill_err_mm']:.1f} mm off")
        rep["poor"] = bool(poor)
        rep["shifted"] = fit["shift_mm"] > MAX_SHIFT_MM
        if poor and not accept_poor:
            return answer(f"{src['name']} does not match the STEP file well enough: " + "; ".join(poor) +
                          f"{worst_txt}. It may be another car or another version: nothing was filled")
        if rep["shifted"] and not accept_shift:
            return answer(f"{src['name']} has its origin {fit['shift_mm']:.0f} mm from the STEP import's (more than "
                          f"{MAX_SHIFT_MM:g} mm; it fits with RMS {fit['rms_mm']:.2f} mm{worst_txt}): check it is "
                          "this car, then fill it with its own origin: nothing was filled yet")
        conf = "low" if poor else "medium"
        note = (f"from {src['name']}" + (f", a poor alignment (RMS {fit['rms_mm']:.1f} mm, max {fit['max_mm']:.1f} mm)"
                                          if poor else ""))
        for c, k, fp_mm in todo:
            q = (fit["R"] @ fp_mm + fit["t"]) / sc
            self.rows[c][k].update(pick=typed_point(q, self.info["sha256"], f"{note}, aligned on {fit['n']} points, "
                                                                            f"RMS {fit['rms_mm']:.2f} mm"),
                                   status="confirmed", source="typed", choice=-1, conf=conf, note=note, how="file")
            rep["filled"].append(f"{c} {k}")
        rep["ok"] = True
        rep["confidence"] = conf
        self._changed(sorted({CORNER_AXLE[c] for c, _, _ in todo}))
        return answer(f"{len(todo)} point(s) filled from {src['name']}: " + ", ".join(rep["filled"]) +
                      f" (aligned on {fit['n']} points of the CAD on {len(corners_shared)} corner(s), RMS "
                      f"{fit['rms_mm']:.2f} mm, max {fit['max_mm']:.2f} mm" +
                      (f", origin {fit['shift_mm']:.0f} mm away" if rep["shifted"] else "") + ")" +
                      (f", at low confidence: {'; '.join(poor)}" if poor else "") +
                      (f"; not in the file: {', '.join(absent)}" if absent else ""))

    def _cad_point(self, row: Mapping[str, Any]) -> np.ndarray | None:
        """The row's point when it is CAD geometry as it sits (exact or a fit; not typed, suggested or turned)."""
        if row["status"] == "confirmed" and row["pick"] is not None:
            if row["source"] in ("typed", "suggested") or row["pick"].status == "typed" or row["pick"].mode == "turn" \
                    or row.get("how") == "surface":
                return None
            return np.asarray(row["pick"].point, float)
        if row["status"] == "proposed" and row["proposal"] is not None and not row.get("suggested"):
            p = row["proposal"] if row["choice"] < 0 else row["proposal"].alternatives[row["choice"]]
            if p.snap.status == "typed" or p.snap.mode == "turn":
                return None
            return np.asarray(p.point, float)
        return None

    # ------------------------------------------------------------------ live checks, culprits
    def source_of(self, corner: str, key: str) -> dict[str, Any]:
        """Where a point came from, for ranking the suspects of a corner that does not move (``culprit.SUSPICION``):
        {score, label}."""
        from suspkin.cad.pick.culprit import SUSPICION
        row = (self.rows.get(corner) or {}).get(key)
        if row is None or (row["pick"] is None and row["proposal"] is None):
            return {"score": 0, "label": ""}
        if row["status"] == "confirmed" and row["source"] == "typed":
            how = row.get("how")
            if how == "file":
                return {"score": SUSPICION["filled"], "label": f"typed, {row.get('note') or 'from a file'}"}
            if how == "mirror":
                return {"score": SUSPICION["mirrored"], "label": row.get("note") or "mirrored"}
            if how == "assumed":
                return {"score": SUSPICION["suggested"], "label": "assumed (steering not designed)" if
                        self._rack(CORNER_AXLE[corner]) else "assumed (toe link, fixed, not designed)"}
            return {"score": SUSPICION["typed"], "label": "typed by hand"}
        if row.get("suggested") and row["source"] == "suggested":
            return {"score": SUSPICION["suggested"], "label": "suggested from the other side"}
        cur = row["pick"]
        if cur is not None and cur.status == "fit":
            return {"score": SUSPICION["fit"], "label": "a least-squares fit"}
        if row["source"] == "picked":
            if row.get("how") == "surface":
                return {"score": SUSPICION["low"], "label": "picked on a surface, not a joint centre"}
            return {"score": SUSPICION["cad"], "label": "picked on a face"}
        prop = row["proposal"]
        conf = None if prop is None else (prop if row["choice"] < 0 else prop.alternatives[row["choice"]]).confidence
        if conf == "low":
            return {"score": SUSPICION["low"], "label": "low confidence"}
        if conf == "medium":
            return {"score": SUSPICION["medium"], "label": "medium confidence"}
        return {"score": SUSPICION["cad"], "label": "from the CAD"}

    def _corner_doc(self, corner: str) -> tuple[dict[str, Any] | None, str]:
        """A one-corner hardpoint document (vehicle frame, the corner's own side) of the current points: confirmed
        ones, else the proposals; None and why when a point, the origin or the loaded radius is missing."""
        ax = CORNER_AXLE[corner]
        if ax not in self.topology or corner not in self.rows:
            return None, "no topology for this axle"
        o, why = self.origin()
        if o is None:
            return None, why
        lr = self.loaded_radius.get(ax)
        if not lr:
            return None, f"the {ax} loaded radius is not set (step 2)"
        req, _, _, _ = self._keys(ax)
        pts, miss = {}, []
        for k in req:
            p = self._point(corner, k)
            if p is None:
                miss.append(k)
            else:
                pts[k] = self.to_vehicle(p)
        if miss:
            return None, "not given yet: " + ", ".join(miss)
        side = "left" if corner.endswith("L") else "right"
        return {"schema": "suspkin.hardpoints/1", "name": f"{corner} (Import STEP live check)", "axle": ax,
                "conventions": {"frame": "ISO8855", "units": "mm", "origin": "the STEP import's origin"},
                "corners": [{"id": corner, "side": side, "topology": copy.deepcopy(self.topology[ax]), "points": pts,
                             "wheel": {"loaded_radius": float(lr)}}]}, ""

    def _link_lengths(self, corner: str) -> dict[str, float]:
        """The tie rod (or toe link), rod and upright lengths of a corner's current points (mm)."""
        ax = CORNER_AXLE[corner]
        blk = self.topology.get(ax) or {}
        tie = "tie rod" if (blk.get("steering") or {}).get("type", "rack") == "rack" else "toe link"
        rod = (blk.get("rod") or {}).get("type")
        out = {}
        for name, (a, b) in ((tie, ("TRO", "TRI")), (rod, ("PO", "PI")), ("upright", ("LBJ", "UBJ"))):
            if name in (None, "none"):
                continue
            pa, pb = self._point(corner, a), self._point(corner, b)
            if pa is not None and pb is not None:
                out[name] = float(np.linalg.norm(pa - pb)) * self.scale
        return out

    def _live_start(self, axles: Any) -> None:
        """Check the corners of these axles in the background (the same kinematic check as step 4, on the current
        points: confirmed, else proposed), with the likely culprit when one does not solve. Results go to
        ``live`` (in the state); a corner whose points did not change since its last check is not checked again."""
        if self.info is None or self.frame is None:
            return
        jobs = []
        for ax in axles:
            for c in (LEFT_OF[ax], RIGHT_OF[ax]):
                if c not in self.rows:
                    continue
                doc, why = self._corner_doc(c)
                if doc is None:
                    self.live[c] = {"state": "incomplete", "corner": c, "text": why}
                    continue
                sources = {k: self.source_of(c, k) for k in self.rows[c]}
                h = hashlib.sha256(json.dumps([doc, sources], sort_keys=True, default=float).encode()).hexdigest()
                cur = self.live.get(c) or {}
                if cur.get("hash") == h and cur.get("state") in ("running", "ok", "fail"):
                    continue
                self.live_gen += 1
                partner = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}[c]
                pend = [k for k, r in self.rows[c].items() if r["status"] == "proposed"]
                job = {"corner": c, "doc": doc, "gen": self.live_gen, "hash": h, "partner": partner,
                       "sources": sources,
                       "other": self._link_lengths(partner) if partner in self.rows else {},
                       "exported": c in LEFT_OF.values(), "proposed": pend}
                self.live[c] = {"state": "running", "corner": c, "hash": h, "gen": self.live_gen,
                                "text": "checking"}
                jobs.append(job)
        if not jobs:
            return
        # one worker at a time, the latest job per corner: a job superseded before it starts is dropped, and a
        # result whose corner changed meanwhile is thrown away (its generation is no longer the corner's)
        for j in jobs:
            self._live_queue[j["corner"]] = j
        if os.environ.get("SUSPKIN_STEP_LIVE_SYNC"):
            self._live_work()
        elif not self._live_busy:
            self._live_busy = True
            threading.Thread(target=self._live_work, daemon=True, name="suspkin-step-live").start()

    def _live_work(self) -> None:
        while True:
            with self.lock:
                if not self._live_queue:
                    self._live_busy = False
                    return
                c = next(iter(self._live_queue))
                j = self._live_queue.pop(c)
                if (self.live.get(c) or {}).get("gen") != j["gen"]:
                    continue                                # superseded or cleared before it started
            try:
                res = _live_check(j)
            except Exception as exc:  # noqa: BLE001 - shown on the corner, never a crash
                res = {"state": "error", "corner": c, "text": f"the check did not run: {exc}"}
            res.update(hash=j["hash"], gen=j["gen"])
            with self.lock:
                if (self.live.get(c) or {}).get("gen") == j["gen"]:
                    self.live[c] = res

    def _changed(self, axles: Any) -> None:
        """A point of these axles changed: the assumed steering is placed again from the new points, then checked."""
        self._reassume([a for a in axles if a in self.topology])
        self._live_start(axles)

    def _live_refresh(self, axles: Any = ()) -> None:
        """The points' meaning changed (frame, origin, topology, toe, a picks file, an undo): every live result is
        dropped, and the corners that had one (and those of ``axles``) are checked again."""
        again = {CORNER_AXLE[c] for c in self.live} | set(axles)
        self.live = {}
        self._live_queue.clear()
        self._live_start(sorted(a for a in again if a in self.topology))

    def live_wait(self, timeout_s: float = 120.0) -> dict[str, Any]:
        """Wait until no live check is running (tests and scripts), then the state."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            with self.lock:
                if not any((v or {}).get("state") == "running" for v in self.live.values()):
                    return self.state()
            time.sleep(0.05)
        with self.lock:
            return self.state()

    def _culprit(self, corner: str, hp: Any, kin: Mapping[str, Any]) -> dict[str, Any]:
        """``culprit.explain`` for a corner of this import whose kinematic check failed."""
        from suspkin.cad.pick.culprit import explain, scan
        partner = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}[corner]
        sources = {k: self.source_of(corner, k) for k in (self.rows.get(corner) or {})}
        try:
            sc = scan(hp.points, hp.topology)
        except Exception:  # noqa: BLE001 - the words without the scan
            sc = None
        return explain(corner, sc, kin.get("failing") or {}, sources, self._link_lengths(partner), partner)

    # ------------------------------------------------------------------ frame and topology
    def set_frame(self, body: Mapping[str, Any]) -> dict[str, Any]:
        from suspkin.cad.pick.detect import frame_from_vectors
        from suspkin.model.frames import frame_rotation, rotation_from_axes
        self._need()
        fr = self.frame
        o_old = self.origin()[0]
        lr_old = dict(self.loaded_radius)
        if body.get("rotation") is not None or body.get("forward") is not None or body.get("up") is not None:
            try:
                if body.get("rotation") is not None:
                    R = frame_rotation(np.asarray(body["rotation"], float))
                else:
                    if body.get("forward") is None or body.get("up") is None:
                        raise StepImportError("give both forward and up axis codes")
                    R = rotation_from_axes(str(body["forward"]), str(body["up"]))
            except (TypeError, ValueError) as exc:
                raise StepImportError(f"frame not set: {exc}") from None
            front, rear = self._axles_for(R[0])
            fr = frame_from_vectors(R[0], R[2], front, rear, "user", ["set by the user"])
            self.frame_source = "user"
        if fr is None:
            raise StepImportError("no frame proposed (fewer than four wheels found): give forward and up")
        if body.get("swap_front"):
            fr = frame_from_vectors(-fr.forward, fr.up, list(fr.rear), list(fr.front), "user",
                                    fr.evidence + ["front and rear swapped by the user"])
            self.frame_source = "user"
        if body.get("flip_up"):
            fr = frame_from_vectors(fr.forward, -fr.up, list(fr.front), list(fr.rear), "user",
                                    fr.evidence + ["up flipped by the user"])
            self.frame_source = "user"
        lr = body.get("loaded_radius")
        if lr is not None:
            if not isinstance(lr, Mapping):
                raise StepImportError("loaded_radius must be {front, rear} in mm")
            for ax in ("front", "rear"):
                if lr.get(ax) is not None:
                    self.loaded_radius[ax] = _pos(lr[ax], f"loaded_radius.{ax}")
        if body.get("centre") is not None:
            self.centre_cad = _num(body["centre"], "centre")
        toe_changed = False
        if "toe" in body:
            t = body["toe"]
            if not isinstance(t, Mapping):
                raise StepImportError("toe must be {front, rear}: a toe in deg (toe-in positive), null to keep the "
                                      "uprights as they sit in the CAD, or 'auto' for the default")
            new_toe = dict(self.toe)                # every value checked before any is used
            for ax in ("front", "rear"):
                if ax in t:
                    if t[ax] == "auto":
                        new_toe.pop(ax, None)
                        continue
                    v = None if t[ax] is None else _num(t[ax], f"toe.{ax}")
                    if v is not None and abs(v) > 10.0:
                        raise StepImportError(f"toe.{ax} must be within 10 deg")
                    new_toe[ax] = v
            toe_changed = new_toe != self.toe
            self.toe = new_toe
        changed = fr is not self.frame
        if toe_changed and not changed:
            # the uprights turned to another toe: the moved points go back to proposed; the rest is kept
            self._relabel()
        dropped: list[str] = []
        if changed:
            kept = [(c, k, r) for c, rows in self.rows.items() for k, r in rows.items()
                    if r["source"] in ("picked", "typed") and r["pick"] is not None]
            # points typed in the vehicle frame, or mirrored about its centre plane, were given in the old frame's
            # terms: with other axes they mean nothing, so they are reset (and listed)
            dropped = [f"{c} {k}" for c, k, r in kept if _vehicle_based(r["pick"])]
            self.skipped = {}                          # other axes: what was skipped is asked again
            kept = [(c, k, r) for c, k, r in kept if not _vehicle_based(r["pick"])]
            old_lab = self.lab
            self.frame = fr
            self.frame_confirmed = False             # a changed frame is confirmed again
            self.lab = self._label(fr)
            for ax in ("front", "rear"):
                c = self.lab["corners"].get(LEFT_OF[ax]) or self.lab["corners"].get(RIGHT_OF[ax])
                if c is not None:
                    self.topology[ax] = copy.deepcopy(c["topology"])
                    self.topology_proposed[ax] = copy.deepcopy(c["topology"])
            self._rebuild_rows()
            self._remap_picks(kept, old_lab)
            if dropped:
                fc = self.frame_change or {"moved": [], "reset": []}
                fc["reset"] = list(fc["reset"]) + [f"{x} (typed in the vehicle frame or mirrored)" for x in dropped]
                self.frame_change = fc
            self.part_props = None
        if body.get("confirm"):
            missing = [ax for ax in ("front", "rear") if not self.loaded_radius.get(ax)]
            if missing:
                raise StepImportError("give the loaded radius of the " + " and ".join(missing) + " wheels (mm): it "
                                      "puts the ground plane, the origin's height")
            if not self.frame_confirmed:
                self.frame_confirmed = True
                self._relabel()                      # the frame's own uncertainty no longer caps the points
        msg = ""
        o_new = self.origin()[0]
        moved_mm = (float(np.linalg.norm(o_new - o_old)) * self.scale if o_old is not None and o_new is not None
                    else 0.0)
        if not changed and moved_mm > 1e-9:
            n = self._rederive()
            msg = f"the origin moved {moved_mm:.1f} mm"
            if n:
                msg += f"; {n} point(s) typed in the vehicle frame or mirrored moved with it"
        if changed or toe_changed or moved_mm > 1e-9 or lr_old != self.loaded_radius or body.get("confirm"):
            self._live_refresh()
        st = self.state()
        if msg:
            st["message"] = msg[0].upper() + msg[1:]
        return st

    def _rederive(self) -> int:
        """Points typed in the vehicle frame or mirrored about its centre plane, placed again in the STEP file's axes
        after the origin moved (a corrected loaded radius, centre plane or toe): they keep their vehicle-frame
        meaning. Returns how many moved."""
        from suspkin.cad.pick.snap import typed_point
        n = 0
        assumed = set()
        for c, rows in self.rows.items():
            for k, row in rows.items():
                p = row["pick"]
                if row["status"] != "confirmed" or p is None or not _vehicle_based(p):
                    continue
                rec = p.recipe
                if rec.get("assumed"):
                    assumed.add(CORNER_AXLE[c])        # placed again from the moved points (below)
                    continue
                if rec.get("vehicle") is not None:
                    q = self.from_vehicle(rec["vehicle"])
                else:
                    oc, ok = rec["mirror_of"]
                    src = self._point(oc, ok)
                    v = None if src is None else self.to_vehicle(src)
                    q = None if v is None else self.from_vehicle(np.asarray(v, float) * np.array([1.0, -1.0, 1.0]))
                if q is None:
                    continue
                if float(np.linalg.norm(q - p.point)) > 1e-12:
                    n += 1
                np_ = typed_point(q, self.info["sha256"], str(rec.get("note") or ""))
                np_.recipe.update({x: rec[x] for x in ("vehicle", "mirror_of") if x in rec})
                row["pick"] = np_
        for ax in sorted(assumed):
            self._reassume([ax])                       # the rows already assumed only (never one put back)
            n += sum(len(v) for v in ((self.skipped.get(ax) or {}).get("steering") or {}).get("corners", {}).values())
        return n

    def _remap_picks(self, kept: list[tuple[str, str, dict[str, Any]]], old_lab: Mapping[str, Any]) -> None:
        """After a frame change (swap front and rear, flip up, new axes) the corner and key names of the physical
        points change: every picked or typed point goes to the row that now names the same physical feature (the
        row whose new proposal is at the old row's proposal, or at the point itself); a point that matches no row
        is reset. Recorded in ``frame_change`` for the UI."""
        tol = 1e-6 / max(self.scale, 1e-12)
        where: list[tuple[str, str, np.ndarray]] = []
        for c, rows in self.rows.items():
            for k, row in rows.items():
                if row["proposal"] is not None:
                    where.append((c, k, row["proposal"].point))
        old_wheel = old_lab.get("wheel_of", {})
        new_corner = {v: k for k, v in self.lab.get("wheel_of", {}).items()}
        moved, reset = [], []
        for c, k, row in kept:
            refs = [row["proposal"].point] if row["proposal"] is not None else []
            refs.append(np.asarray(row["pick"].point, float))
            dest = None
            for q in refs:
                hit = [(c2, k2) for c2, k2, p in where if float(np.linalg.norm(p - q)) <= tol]
                if hit:
                    dest = hit[0]
                    break
            if dest is None and k in ("WC", "SP", "CP") and old_wheel.get(c) is not None and \
                    new_corner.get(old_wheel[c]) in self.rows:
                dest = (new_corner[old_wheel[c]], k)     # a wheel point follows its wheel
            if dest is None or dest[1] not in self.rows.get(dest[0], {}) or \
                    self.rows[dest[0]][dest[1]]["source"] in ("picked", "typed"):
                reset.append(f"{c} {k}")
                continue
            self.rows[dest[0]][dest[1]].update(pick=row["pick"], status="confirmed", source=row["source"],
                                               choice=-1, relocated=None if dest == (c, k) else
                                               f"frame changed: was {c} {k}", conf=row.get("conf"),
                                               note=row.get("note", ""), how=row.get("how"))
            if dest != (c, k):
                moved.append(f"{c} {k} -> {dest[0]} {dest[1]}")
        self.frame_change = {"moved": moved, "reset": reset} if (moved or reset) else None

    def _axles_for(self, fwd: np.ndarray) -> tuple[list[int], list[int]]:
        ws = self.det.wheels
        if len(ws) < 2:
            return [], []
        x = {w.id: float(w.centre @ fwd) for w in ws}
        mid = 0.5 * (max(x.values()) + min(x.values()))
        return [i for i, v in x.items() if v > mid], [i for i, v in x.items() if v <= mid]

    def set_topology(self, body: Mapping[str, Any]) -> dict[str, Any]:
        from suspkin.cad.pick.session import _parse_block
        self._need()
        ax = body.get("axle")
        if ax not in ("front", "rear"):
            raise StepImportError("axle must be front or rear")
        blk = copy.deepcopy(self.topology.get(ax) or {"suspension": "double_wishbone", "steering": {"type": "rack",
                                                                                                    "axis": [0, 1, 0]}})
        if body.get("steering") is not None:
            if body["steering"] not in ("rack", "fixed_toe_link"):
                raise StepImportError("steering must be rack or fixed_toe_link")
            blk["steering"] = {"type": "rack", "axis": [0, 1, 0]} if body["steering"] == "rack" else \
                {"type": "fixed_toe_link"}
        rod = body.get("rod")
        if rod is not None:
            if rod not in ("pushrod", "pullrod", "none"):
                raise StepImportError("rod must be pushrod, pullrod or none")
            if rod == "none":
                blk["rod"] = {"type": "none"}
                blk["damper"] = {"attach": body.get("damper") or "lower_wishbone"}
            else:
                blk["rod"] = {"type": rod, "attach": body.get("attach") or (blk.get("rod") or {}).get("attach")
                              or ("lower_wishbone" if rod == "pushrod" else "upper_wishbone")}
                blk["damper"] = {"attach": "rocker"}
        elif body.get("attach") is not None and (blk.get("rod") or {}).get("type") not in (None, "none"):
            blk["rod"]["attach"] = body["attach"]
        if body.get("damper") is not None and (blk.get("rod") or {}).get("type") == "none":
            blk["damper"] = {"attach": body["damper"]}
        top, errs = _parse_block(blk)
        if top is None or errs:
            raise StepImportError("topology not valid: " + "; ".join(errs))
        self.topology[ax] = blk
        if (blk.get("damper") or {}).get("attach") not in (None, "none"):
            self.skipped.get(ax, {}).pop("damper", None)      # a damper again: no longer skipped
            if ax in self.skipped and not self.skipped[ax]:
                del self.skipped[ax]
        keep = {c: rows for c, rows in self.rows.items()}
        self._rebuild_rows(keep)
        self.part_props = None
        self._reassume([ax])
        self._live_refresh([ax])
        return self.state()

    # ------------------------------------------------------------------ geometry helpers
    def origin(self) -> tuple[np.ndarray | None, str]:
        """The vehicle origin in CAD coordinates: x on the front axle line, y on the centre plane, z on the ground
        (front wheel centres minus the front loaded radius)."""
        fr = self.frame
        if fr is None:
            return None, "frame not set"
        R = fr.R
        # the front wheel centres: confirmed, picked or typed points first (an axle with no wheel found in the STEP
        # file is defined by its typed or picked WC), else the detected wheels
        pts = [self._point("FL", "WC"), self._point("FR", "WC")]
        both = all(p is not None for p in pts)
        pts = [p for p in pts if p is not None]
        if not pts:
            pts = [w.centre for w in (self._wheel(c) for c in ("FL", "FR")) if w is not None]
            both = len(pts) == 2
        if not pts:
            return None, "no front wheel centre: pick or type the FL wheel centre (WC)"
        x = float(np.mean([R[0] @ p for p in pts]))
        if both:
            y = float(np.mean([R[1] @ p for p in pts]))
            how = "centre plane between the front wheel centres"
        elif self.centre_cad is not None:
            y = float(self.centre_cad)
            how = "centre plane at the given lateral coordinate (one front wheel centre only)"
        else:
            return None, "only one front wheel centre: give the centre plane's lateral coordinate"
        lr = self.loaded_radius.get("front")
        if not lr:
            return None, "front loaded radius not set"
        z = float(np.mean([R[2] @ p for p in pts])) - lr / self.scale
        return R.T @ np.array([x, y, z]), how

    def _point(self, corner: str, key: str) -> np.ndarray | None:
        row = (self.rows.get(corner) or {}).get(key)
        if row is None:
            return None
        if row["pick"] is not None:
            return np.asarray(row["pick"].point, float)
        if row["proposal"] is not None:
            p = row["proposal"] if row["choice"] < 0 else row["proposal"].alternatives[row["choice"]]
            return p.point
        return None

    def to_vehicle(self, p: Any) -> list[float] | None:
        o, _ = self.origin()
        if o is None or p is None:
            return None
        return [float(c) for c in self.scale * (self.frame.R @ (np.asarray(p, float) - o))]

    def from_vehicle(self, v: Any) -> np.ndarray | None:
        """A vehicle-frame point (ISO 8855, true mm) in the STEP file's axes and units (``to_vehicle`` inverted)."""
        o, _ = self.origin()
        if o is None or v is None:
            return None
        return o + self.frame.R.T @ (np.asarray(v, float) / self.scale)

    def axes_words(self) -> dict[str, Any]:
        """What each axis of the STEP file is on the car (from the frame): {X: 'left', Y: 'up', Z: 'forward'}, and
        ``aligned`` False when the car is not along the CAD axes."""
        if self.frame is None:
            return {"aligned": False, "axes": {}}
        names = {(0, 1): "forward", (0, -1): "rearward", (1, 1): "left", (1, -1): "right", (2, 1): "up",
                 (2, -1): "down"}
        out, ok = {}, True
        for i, ax in enumerate("XYZ"):
            col = self.frame.R[:, i]
            j = int(np.argmax(np.abs(col)))
            if abs(float(col[j])) < 1.0 - 1e-6:
                ok = False
            out[ax] = names[(j, 1 if col[j] > 0 else -1)]
        return {"aligned": ok, "axes": out}

    # ------------------------------------------------------------------ sessions, validation, export
    def sessions(self, require_complete: bool = False) -> dict[str, Any]:
        """One ``PickSession`` per axle (the left corner, its right partner's confirmed points as ``KEY_R``)."""
        from suspkin.cad.pick import PickSession
        self._need()
        if self.frame is None:
            raise StepImportError("set the frame first (step 2)")
        o, why = self.origin()
        out = {}
        for ax in ("front", "rear"):
            if ax not in self.topology:
                continue
            L, Rc = LEFT_OF[ax], RIGHT_OF[ax]
            s = PickSession(self.topology[ax], corner_id=L, side="left", axle=ax, symmetric_partner=Rc,
                            name=f"{Path(self.info['path']).stem} {ax}")
            s.step_file, s.step_sha256, s.units = self.info["path"], self.info["sha256"], dict(self.info["units"])
            s.length_scale = float(self.scale)
            msgs = []
            for k, row in (self.rows.get(L) or {}).items():
                if row["status"] == "confirmed":
                    r = s.assign(k, row["pick"])
                    if not r["ok"]:
                        msgs.append(r["message"])
            if self.use_right:
                for k, row in (self.rows.get(Rc) or {}).items():
                    if row["status"] == "confirmed" and k in s.required:
                        s.assign(f"{k}_R", row["pick"])
            fr = self.frame
            if o is not None:
                if fr.forward_code and fr.up_code:
                    res = s.set_frame(forward=fr.forward_code, up=fr.up_code, origin=o)
                else:
                    res = s.set_frame(rotation=fr.R, origin=o)
                if not res["ok"]:
                    msgs.append(res["message"])
            lr = self.loaded_radius.get(ax)
            if lr:
                s.set_wheel(float(lr))
            s.damper_skipped = "damper" in self.skipped.get(ax, {})
            out[ax] = s
            if msgs and require_complete:
                raise StepImportError("; ".join(msgs))
        return out

    def validate(self) -> dict[str, Any]:
        """Every check the data allow, per axle: the pick session's (link lengths, units, track, wheelbase with the
        other axle, symmetry with the right side, the s06 input checks, the setup checker), then the kinematic
        assembly solve at design and over bump and steer, and the mobility count.

        ``issues``: every error and warning in plain words, each with a ``fix`` and a ``goto`` (the step, and the
        corner and point it is about), a corner that does not solve with its likely culprit (``culprit.explain``).
        ``errors`` and ``warnings`` are the same texts, prefixed by the axle."""
        from suspkin.cad.link import CadImportReport, CadMap, _sanity
        ss = self.sessions()
        out: dict[str, Any] = {"axles": {}, "errors": [], "warnings": [], "issues": [], "ok": False}

        def add(sev: str, ax: str | None, text: str, fix: str, step: int = 3, corner: str | None = None,
                key: str | None = None) -> None:
            out["errors" if sev == "error" else "warnings"].append(f"{ax}: {text}" if ax else text)
            out["issues"].append({"severity": sev, "axle": ax, "text": text, "fix": fix,
                                  "goto": {"step": step, "corner": corner, "key": key}})
        if not self.frame_confirmed:
            add("error", None, "the frame is not confirmed yet", "Confirm the frame in step 2.", 2)
        for ax, s in ss.items():
            L, Rc = LEFT_OF[ax], RIGHT_OF[ax]
            other = ss.get("rear" if ax == "front" else "front")
            v = s.validate(partner=other if other is not None and other.status()["complete"] else None)
            st = s.status()
            a = {"validation": _jsonable(v), "missing": st["missing"], "complete": st["complete"],
                 "frame": st["frame"], "wheel": st["wheel"], "fits": st["fits"],
                 "typed": [k for k, r in s.assignments.items() if r.status == "typed"]}
            for e in v["errors"]:
                self._classified(add, "error", ax, e)
            if st["missing"]:
                add("error", ax, f"hardpoints not given: {', '.join(st['missing'])}",
                    "Give them in step 3: confirm a proposal, pick a face, enter the coordinates, mirror from the "
                    "other side or fill them from a hardpoint file.", 3, L, st["missing"][0])
            for w in v["warnings"]:
                if "plausibility (" not in w:              # the guards below say it once, with their Go to
                    self._classified(add, "warning", ax, w)
            if st["fits"]:
                add("warning", ax, f"{', '.join(st['fits'])} from a least-squares fit (labelled fit in the files)",
                    "Fine when the face is not exact; pick an exact face if there is one.", 3, L, st["fits"][0])
            doc, why = s.to_document()
            if doc is not None:
                rep = CadImportReport(documents={ax: doc})
                try:
                    files = _sanity(rep, CadMap())
                except Exception as exc:  # noqa: BLE001
                    files = {}
                    add("error", ax, f"the hardpoint file does not load: {exc}", "Check the points of this axle.",
                        3, L, None)
                if ax in files:
                    hp = next(c for c in files[ax].corners.values() if not c.mirrored)
                    kin = _kinematic_check(files[ax], hp)
                    a["kinematics"] = kin
                    f = kin["failing"]
                    if f["bump"] or f["rack"] or f["design"]:
                        prob = self._culprit(L, hp, kin)
                        a["culprit"] = prob
                        add("error" if f["design"] or any(e.startswith("the corner does not") for e in kin["errors"])
                            else "warning", ax, f"{L}: {prob['text']}", prob["fix"], 3, L, prob.get("key"))
                    for e in kin["errors"]:
                        if not e.startswith("the corner does not"):
                            self._classified(add, "error", ax, e)
                    for w in kin["warnings"]:
                        if not w.startswith("the corner does not"):
                            self._classified(add, "warning", ax, w)
                    # plausibility (model.guards, as the workbook's checks): a picked or typed point that is a face or
                    # edge instead of the joint centre, or a typing slip, tilts the wheel or crosses the arms
                    # (each corner picked on its own: the right one too when it is not mirrored)
                    for sev, cid, text, key in guard_findings(files[ax]):
                        add(sev, ax, text, "Pick or enter the joint centre (ball centre, bolt axis at mid-gap, "
                            "bearing mid-plane), never a face or edge, in step 3.", 3, cid, key)
            # points that are not CAD geometry stay a warning even when the corner solves: solving says the points
            # are consistent, not that they are right. One message per corner (each its own Go to)
            for c in (L, Rc):
                surf = [k for k, r in (self.rows.get(c) or {}).items() if r["status"] == "confirmed" and
                        r.get("how") == "surface"]
                if surf:
                    add("warning", ax, f"{c} {', '.join(surf)} picked on a surface, not a joint centre (low "
                                       "confidence)",
                        "Check them in step 3: pick the joint's own face (its ball, bolt, bush or bearing) or enter "
                        "the point" + (". This side is used for the symmetry check only" if c == Rc else ""), 3, c,
                        surf[0])
                groups: dict[str, list[str]] = {}
                for k, r in (self.rows.get(c) or {}).items():
                    if r["status"] == "confirmed" and r["source"] == "typed" and r.get("how") != "assumed":
                        how = r.get("how") or "hand"
                        lab = {"hand": "typed by hand", "mirror": "mirrored from the other side"}.get(
                            how, f"filled {r.get('note') or 'from a file'}")
                        if r.get("conf"):
                            lab += f", {r['conf']} confidence"
                        groups.setdefault(lab, []).append(k)
                lv = (self.live.get(c) or {}).get("state")
                for lab, keys in groups.items():
                    add("warning", ax, f"{c} {', '.join(keys)} {lab} (not from the CAD geometry)",
                        "Check them in step 3 (pick their faces if the CAD has them): that the corner solves "
                        "with them does not make them right" +
                        (". This side is used for the symmetry check only" if c == Rc else "") +
                        (". Its live check does not solve" if lv == "fail" else ""), 3, c, keys[0])
            out["axles"][ax] = a
        # what the user skipped or what was assumed for them: one line in step 4, never an error
        out["assumed"] = [v["text"] for ax in ("front", "rear") for v in (self.skipped.get(ax) or {}).values()]
        # points picked on a surface (no joint feature near the click): listed in step 4
        out["surface"] = [f"{c} {k}" for c, rows in self.rows.items() for k, r in rows.items()
                          if r["status"] == "confirmed" and r.get("how") == "surface"]
        sk = [f"{c} {k}" for c, rows in self.rows.items() for k, r in rows.items() if r["status"] == "skipped"]
        if sk:
            out["assumed"].append(f"{', '.join(sk)} skipped (right side: the symmetry check only)")
        for ax in ("front", "rear"):
            if ax not in ss:
                add("error", None, f"{ax} axle: not found in the STEP file (a project needs both axles)",
                    f"Add the {ax} axle in step 2 and give its points in step 3.", 2)
        out["ok"] = not out["errors"]
        return out

    def _classified(self, add: Callable[..., None], sev: str, ax: str, msg: str) -> None:
        """A check's message with its plain fix and the point it is about (the most suspect point it names)."""
        L, Rc = LEFT_OF[ax], RIGHT_OF[ax]
        req = list((self.rows.get(L) or {}).keys())
        keys = _mentioned(msg, req)
        corner = Rc if "asymmetry" in msg else L
        if keys:
            keys = sorted(keys, key=lambda k: -int(self.source_of(corner, k).get("score", 0)))
        key = keys[0] if keys else None
        m = msg.lower()
        if "wrong length unit" in m:
            add(sev, ax, msg, "Choose the unit the file's numbers are really in (step 1).", 1)
        elif "link lengths outside" in m:
            add(sev, ax, msg, f"One end of the link is probably the wrong point: check {key or 'its two ends'}, or "
                              "the unit in step 1.", 3, L, key)
        elif "minus a wheelbase" in m or "front axle line" in m:
            add(sev, ax, msg, "The front and rear axles look swapped: use Swap front and rear in step 2.", 2)
        elif "wheelbase" in m:
            add(sev, ax, msg, "Check which axle is the front (step 2) and the wheel centres WC.", 2)
        elif "track" in m:
            add(sev, ax, msg, "The wheel centre is not where a wheel should be: check WC, or the frame and the centre "
                              "plane in step 2.", 3, L, "WC")
        elif "asymmetry" in m:
            add(sev, ax, msg, "Only a warning: the right side is used for this check only. Check the CAD if the car "
                              "is meant to be symmetric.", 3, Rc, key)
        elif "collinear" in m or "zero-length" in m:
            add(sev, ax, msg, f"These points must not lie on one line (or on each other): {key or 'one of them'} is "
                              "probably wrong.", 3, L, key)
        elif "mobility" in m or "redundant" in m or "no assembly" in m or "residual" in m:
            sus = [k for k in sorted(req, key=lambda k: -int(self.source_of(L, k).get("score", 0)))
                   if int(self.source_of(L, k).get("score", 0)) > 0]
            add(sev, ax, msg, "The corner locks up at design: a point is probably misplaced" +
                (f"; check first {', '.join(sus[:3])} (not from the CAD geometry)." if sus else
                 "; check the spring path and steering in step 2."), 3, L, key or (sus[0] if sus else None))
        else:
            add(sev, ax, msg, f"Check {key}." if key else "Check the points of this corner.", 3, L, key)

    def part_bodies(self, progress: Callable | None = None) -> dict[str, Any]:
        """Every CAD part with its proposed body (from the confirmed hardpoints' features) and the user's changes."""
        from suspkin.model.corner import build_corner
        from suspkin.server.visuals import body_points, chassis_points
        self._need()
        if self.part_props is None:
            ss = self.sessions()
            pts: dict[str, dict[str, list[float]]] = {}
            bodies: dict[str, Any] = {}
            fixed: dict[str, Any] = {}
            spin: dict[str, Any] = {}
            for ax, s in ss.items():
                doc, _ = s.to_document()
                model = None
                if doc is not None:
                    try:
                        from suspkin.cad.link import CadImportReport, CadMap, _sanity
                        files = _sanity(CadImportReport(documents={ax: doc}), CadMap())
                        hp = next(c for c in files[ax].corners.values() if not c.mirrored)
                        model = build_corner(hp)
                    except Exception:  # noqa: BLE001 - an incomplete axle: no body list yet
                        model = None
                for c in (LEFT_OF[ax], RIGHT_OF[ax]):
                    P = {k: self._point(c, k) for k in (self.rows.get(c) or {})}
                    P = {k: v for k, v in P.items() if v is not None}
                    if not P:
                        continue
                    pts[c] = {k: [float(x) for x in v] for k, v in P.items()}
                    if model is not None:
                        bodies[c] = body_points(model)
                        fixed[c] = chassis_points(model)
                    else:
                        bodies[c] = _default_bodies(self.topology[ax])
                        fixed[c] = ["LF", "LR", "UF", "UR", "RA1", "RA2", "DC"] + \
                            (["TRI"] if self.topology[ax]["steering"]["type"] != "rack" else [])
                    if "WC" in P and "SP" in P:
                        spin[c] = (pts[c]["WC"], pts[c]["SP"])
            res = self.worker.call("bodies", {"points": pts, "bodies": bodies, "fixed": fixed, "spin": spin},
                                   progress)
            self.part_props = {int(k): v for k, v in res.items()}
        rows = []
        for inst in self.info["instances"]:
            i = inst["index"]
            if not inst["n_faces"]:
                continue
            prop = self.part_props.get(i)
            body = self.part_changes.get(i) or (prop or {}).get("body")
            rows.append({"index": i, "path": inst["path"], "display": inst["display"],
                         "occurrence": inst["occurrence"], "proposal": prop, "body": body,
                         "changed": i in self.part_changes})
        return {"parts": rows, "bodies": self.body_names()}

    def body_names(self) -> list[str]:
        out = {"chassis"}
        for ax, blk in self.topology.items():
            for c in (LEFT_OF[ax], RIGHT_OF[ax]):
                out |= {f"{c}:{b}" for b in _default_bodies(blk)}
        return sorted(out)

    def change_parts(self, changes: Any = None, pattern: Any = None, body: Any = None) -> dict[str, Any]:
        import fnmatch
        self._need()
        valid = set(self.body_names())
        if changes is not None:
            if not isinstance(changes, Mapping):
                raise StepImportError("changes must map a part index to a body")
            for k, b in changes.items():
                i = _int(k, "part")
                if not any(x["index"] == i for x in self.info["instances"]):
                    raise StepImportError(f"no CAD part {i}")
                if b is None:
                    self.part_changes.pop(i, None)
                    continue
                if b not in valid:
                    raise StepImportError(f"unknown body {b!r} (known: {', '.join(sorted(valid))})")
                self.part_changes[i] = b
        if pattern is not None:
            if not isinstance(pattern, str) or not pattern.strip():
                raise StepImportError("pattern must be a part name pattern (* and ? wildcards)")
            if body not in valid:
                raise StepImportError(f"unknown body {body!r}")
            pat = pattern.strip()
            hit = [x["index"] for x in self.info["instances"] if x["n_faces"] and (
                fnmatch.fnmatch(x["path"].lower(), pat.lower()) or fnmatch.fnmatch(x["display"].lower(), pat.lower()))]
            if not hit:
                raise StepImportError(f"no part name matches {pat!r}")
            for i in hit:
                self.part_changes[i] = body
        return self.part_bodies()

    def export(self, app: Any, path: Any, overwrite: bool = False, open_: bool = True,
               progress: Callable | None = None) -> dict[str, Any]:
        """Write ``<stem>_front.yaml``, ``<stem>_rear.yaml``, the project ``path`` (with the CAD block: STEP, frame,
        origin, the part-to-body assignment) and ``<stem>.picks.yaml``; open the car with its CAD parts loaded."""
        from suspkin.app.saving import add_recent
        self._need()
        if not isinstance(path, str) or not path.strip():
            raise StepImportError("give the project file's path")
        pp = Path(path.strip()).expanduser()
        if not pp.is_absolute():
            raise StepImportError("give the project file's full path")
        pp = _yaml_path(pp)
        v = self.validate()
        if not v["ok"]:
            raise StepImportError("not exported: " + "; ".join(v["errors"][:6]) +
                                  (f" (+{len(v['errors']) - 6} more)" if len(v["errors"]) > 6 else ""))
        files = {"front": pp.with_name(f"{pp.stem}_front.yaml"), "rear": pp.with_name(f"{pp.stem}_rear.yaml"),
                 "picks": pp.with_name(f"{pp.stem}.picks.yaml"), "project": pp}
        from suspkin.app.saving import SaveError, _refuse_bundled
        try:
            _refuse_bundled(list(files.values()))           # the bundled examples are never written into
        except SaveError as exc:
            raise StepImportError(str(exc)) from None
        exist = [str(f) for f in files.values() if f.exists()]
        if exist and not overwrite:
            raise StepImportError("already exist: " + ", ".join(exist) + ". Replace them?")
        pp.parent.mkdir(parents=True, exist_ok=True)
        ss = self.sessions(require_complete=True)
        parts = self.part_bodies(progress)
        rules = _rules(parts["parts"])
        fr = self.frame
        o, _ = self.origin()
        cad: dict[str, Any] = {"step": _rel(Path(self.info["path"]), pp.parent),
                               "frame": ({"forward": fr.forward_code, "up": fr.up_code} if fr.forward_code else
                                         [[float(c) for c in row] for row in fr.R]),
                               "origin_offset_mm": [float(c) for c in o], "assign": rules}
        if self.scale != 1.0:
            cad["length_scale"] = float(self.scale)
        if self.skipped:
            cad["assumed"] = {ax: {k: {kk: vv for kk, vv in v.items() if kk in ("text", "hint", "note", "corners")}
                                   for k, v in d.items()} for ax, d in self.skipped.items()}
        proj = {"schema": "suspkin.project/1", "schema_version": 1, "name": pp.stem,
                "corners": {"front": files["front"].name, "rear": files["rear"].name}, "vehicle": {}, "cad": cad}
        from suspkin.app.saving import header, write_atomic
        # every file is written into a staging folder beside the project first, then each is moved into place: a
        # failure while writing leaves none of them (the answer says exactly what was written)
        stage = Path(tempfile.mkdtemp(prefix=".suspkin-import-", dir=str(pp.parent)))
        written: list[str] = []
        try:
            for ax in ("front", "rear"):
                other = ss["rear" if ax == "front" else "front"]
                r = ss[ax].export(stage / files[ax].name, partner=other)
                if not r["ok"]:
                    raise StepImportError(f"{ax}: not exported: " + "; ".join(r["errors"]))
            (stage / pp.name).write_text(header("suspkin project", f"STEP import of {Path(self.info['path']).name}")
                                         + yaml.safe_dump(proj, sort_keys=False, width=120), encoding="utf-8")
            (stage / files["picks"].name).write_text(self._picks_text(), encoding="utf-8")
            for key in ("front", "rear", "picks", "project"):
                try:
                    os.replace(stage / files[key].name, files[key])
                except OSError as exc:
                    raise StepImportError(f"writing {files[key].name} failed ({exc}); written: "
                                          + (", ".join(written) or "nothing")) from None
                written.append(str(files[key]))
        finally:
            shutil.rmtree(stage, ignore_errors=True)
        out: dict[str, Any] = {"written": written, "path": str(pp), "validation": v}
        if open_:
            if progress:
                progress(0.6, "opening the imported car")
            s = app.session
            out["model"] = s.open(str(pp))
            add_recent(str(pp), "project", out["model"].get("name", ""))
            from suspkin.server import visuals
            reasons = {}
            rk = _rule_keys(parts["parts"])
            for p in parts["parts"]:
                if p["body"] and (p["proposal"] or p["changed"]):
                    reasons[rk[int(p["index"])]] = ("changed by the user" if p["changed"] else p["proposal"]["reason"])
            out["cad"] = visuals.cad_load(s, None, None, None, None, None, progress, reasons=reasons)
            # every part's body in the project, those placed by the nearest hardpoint too
            from suspkin.app.saving import _cad_rules
            cad["assign"] = _cad_rules(s.cad)
            write_atomic(files["project"], header("suspkin project", f"STEP import of {Path(self.info['path']).name}")
                         + yaml.safe_dump(proj, sort_keys=False, width=120))
            out["model"] = s.describe()
        return out

    # ------------------------------------------------------------------ picks bundle
    def bundle(self) -> dict[str, Any]:
        from suspkin.cad.pick.session import pick_to_dict
        self._need()
        fr = self.frame
        keys = _rule_keys(self.info["instances"])
        rows = {}
        for c, rr in self.rows.items():
            rows[c] = {k: {"pick": pick_to_dict(r["pick"]), "source": r["source"],
                           **({"how": r["how"], "note": r.get("note") or "", "conf": r.get("conf")} if r.get("how")
                              else {})}
                       for k, r in rr.items() if r["status"] == "confirmed" and r["pick"] is not None}
        return {"schema": BUNDLE_SCHEMA, "step": {"file": self.info["path"], "sha256": self.info["sha256"]},
                "scale": float(self.scale),
                "frame": None if fr is None else {"forward": [float(c) for c in fr.forward],
                                                  "up": [float(c) for c in fr.up], "confirmed": self.frame_confirmed},
                "loaded_radius": dict(self.loaded_radius), "centre": self.centre_cad, "toe": dict(self.toe),
                "topology": copy.deepcopy(self.topology), "points": rows,
                "aliases": copy.deepcopy(self.aliases), "skipped": copy.deepcopy(self.skipped),
                "skipped_rows": {c: [k for k, r in rr.items() if r["status"] == "skipped"] for c, rr in self.rows.items()
                                 if any(r["status"] == "skipped" for r in rr.values())},
                "parts": {keys[i]: b for i, b in self.part_changes.items() if i in keys}}

    def _picks_text(self) -> str:
        return ("# suspkin.stepimport/1: the STEP import's confirmed hardpoints, frame and names\n"
                + yaml.safe_dump(self.bundle(), sort_keys=False, width=120))

    def save_picks(self, path: Any, overwrite: Any = False) -> dict[str, Any]:
        """Write the picks file (a .yaml name: '.yaml' is added to another suffix; an existing file is replaced
        only with ``overwrite``, as every save route; written atomically)."""
        from suspkin.app.saving import write_atomic
        self._need()
        if not isinstance(path, str) or not path.strip():
            raise StepImportError("give the picks file's path")
        if not isinstance(overwrite, bool):
            raise StepImportError("overwrite must be true or false")
        p = Path(path.strip()).expanduser()
        if not p.is_absolute():
            raise StepImportError("give the picks file's full path")
        p = _yaml_path(p)
        from suspkin.app.saving import SaveError, _refuse_bundled
        try:
            _refuse_bundled([p])
        except SaveError as exc:
            raise StepImportError(str(exc)) from None
        if p.exists() and not overwrite:
            raise StepImportError(f"already exist: {p.name}. Replace them?")
        write_atomic(p, self._picks_text())
        return {"path": str(p)}

    def load_picks(self, path: Any, progress: Callable | None = None) -> dict[str, Any]:
        """Read a picks file of this import. The same STEP file: every confirmed pick is restored. A revised STEP
        file: every pick is found again with ``relocate`` (unchanged and moved points are confirmed; changed, not
        found or renamed points go back to the proposal, with the reason)."""
        from suspkin.cad.pick.detect import frame_from_vectors
        from suspkin.cad.pick.session import _check_pick, _parse_block, pick_from_dict
        self._need()
        if not isinstance(path, str) or not path.strip():
            raise StepImportError("give the picks file's path")
        p = Path(path.strip()).expanduser()
        if not p.is_file():
            raise StepImportError(f"no such file: {p}")
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
        if not isinstance(doc, Mapping) or doc.get("schema") != BUNDLE_SCHEMA:
            raise StepImportError(f"{p.name} is not a STEP import picks file ({BUNDLE_SCHEMA})")
        errs = []
        for c, rr in (doc.get("points") or {}).items():
            for k, r in (rr or {}).items():
                errs += _check_pick((r or {}).get("pick"), f"{c}.{k}")
        if errs:
            raise StepImportError("picks file not valid: " + "; ".join(errs[:5]))
        # every part of the file is checked before anything is changed: a bad file changes nothing
        topo = {}
        for ax, blk in (doc.get("topology") or {}).items():
            if ax not in ("front", "rear"):
                continue
            top, terrs = _parse_block(blk) if isinstance(blk, Mapping) else (None, ["not a mapping"])
            if top is None or terrs:
                errs.append(f"topology.{ax}: " + "; ".join(terrs))
            topo[ax] = copy.deepcopy(blk)
        f = doc.get("frame")
        fwd = upv = None
        if f:
            try:
                fwd, upv = np.asarray(f["forward"], float).reshape(3), np.asarray(f["up"], float).reshape(3)
                if not (np.all(np.isfinite(fwd)) and np.all(np.isfinite(upv))) or \
                        np.linalg.norm(np.cross(fwd, upv)) < 1e-6:
                    raise ValueError("forward and up must be two finite, different directions")
            except (KeyError, TypeError, ValueError) as exc:
                errs.append(f"frame: {exc}")
        radii = {}
        for ax, v in (doc.get("loaded_radius") or {}).items():
            if ax in ("front", "rear") and v is not None:
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not float(v) > 0:
                    errs.append(f"loaded_radius.{ax} must be a positive number")
                else:
                    radii[ax] = float(v)
        centre = doc.get("centre")
        if centre is not None and (isinstance(centre, bool) or not isinstance(centre, (int, float))):
            errs.append("centre must be a number")
        toe: dict[str, float | None] = {}
        for ax, v in (doc.get("toe") or {}).items():
            if ax in ("front", "rear"):
                if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or abs(float(v)) > 10.0):
                    errs.append(f"toe.{ax} must be a number of degrees (within 10) or null")
                else:
                    toe[ax] = None if v is None else float(v)
        try:
            sc = float(doc.get("scale") or 1.0)
            if not sc > 0:
                raise ValueError
        except (TypeError, ValueError):
            errs.append("scale must be a positive number")
            sc = 1.0
        parts = doc.get("parts") or {}
        if not isinstance(parts, Mapping) or not all(isinstance(b, str) for b in parts.values()):
            errs.append("parts must map a part to a body name")
        if errs:
            raise StepImportError("picks file not valid: " + "; ".join(errs[:5]))
        same = (doc.get("step") or {}).get("sha256") == self.info["sha256"]
        self.toe = toe                               # before a new scale labels again
        if sc != self.scale:
            self.set_scale(sc)
        self.topology.update(topo)
        if fwd is not None:
            front, rear = self._axles_for(fwd)
            self.frame = frame_from_vectors(fwd, upv, front, rear, "user", ["from the picks file"])
            self.frame_confirmed = bool(f.get("confirmed"))
        if self.frame is not None:
            self.lab = self._label()
        self.loaded_radius.update(radii)
        self.centre_cad = None if centre is None else float(centre)
        self._rebuild_rows()
        self.aliases = {c: dict(v) for c, v in (doc.get("aliases") or {}).items()}
        report = {"same_file": same, "points": {}}
        if same:
            for c, rr in (doc.get("points") or {}).items():
                for k, r in (rr or {}).items():
                    if c in self.rows and k in self.rows[c]:
                        how = r.get("how") if r.get("how") in HOWS else None
                        self.rows[c][k].update(pick=pick_from_dict(r["pick"]), status="confirmed",
                                               source=r.get("source", "picked"), choice=-1, how=how,
                                               note=str(r.get("note") or "")[:200] if how else "",
                                               conf=r.get("conf") if r.get("conf") in ("high", "medium", "low") else None)
                        report["points"][f"{c}.{k}"] = {"status": "unchanged"}
        else:
            for c, rr in (doc.get("points") or {}).items():
                if c not in self.rows:
                    continue
                pdoc = {"schema": "suspkin.picks/1", "step": dict(doc["step"]),
                        "corner": {"id": c, "side": "left", "axle": CORNER_AXLE[c]},
                        "topology": self.topology[CORNER_AXLE[c]],
                        "points": {k: r["pick"] for k, r in rr.items() if k in self.rows[c]}}
                rep = self.worker.call("relocate", {"picks": pdoc}, progress)
                if rep.get("error"):
                    raise StepImportError(rep["error"])
                for k, row in rep["points"].items():
                    report["points"][f"{c}.{k}"] = {kk: row.get(kk) for kk in ("status", "message", "distance_mm")}
                    if k in rep["assignments"] and row["status"] in ("unchanged", "moved"):
                        how = rr[k].get("how") if rr[k].get("how") in HOWS else None
                        self.rows[c][k].update(pick=rep["assignments"][k], status="confirmed",
                                               source=rr[k].get("source", "picked"), choice=-1, relocated=row["status"],
                                               how=how, note=str(rr[k].get("note") or "")[:200] if how else "",
                                               conf=rr[k].get("conf") if rr[k].get("conf") in ("high", "medium",
                                                                                                "low") else None)
                    elif k in self.rows[c]:
                        self.rows[c][k]["relocated"] = row["status"]
                        self.rows[c][k]["reason"] = f"relocation: {row['status']}: {row.get('message', '')}"
        for c, ks in (doc.get("skipped_rows") or {}).items():
            for k in ks if isinstance(ks, list) else []:
                if c in self.rows and k in self.rows[c] and c in RIGHT_OF.values():
                    self.rows[c][k].update(status="skipped", pick=None, source="")
        sk = doc.get("skipped")
        self.skipped = {a: {kk: dict(vv) for kk, vv in v.items() if isinstance(vv, Mapping)}
                        for a, v in (sk.items() if isinstance(sk, Mapping) else []) if a in ("front", "rear")
                        and isinstance(v, Mapping)}
        by_key = {v: i for i, v in _rule_keys(self.info["instances"]).items()}
        for key, b in parts.items():
            if key in by_key:
                self.part_changes[by_key[key]] = b
        self.part_props = None
        self.relocation = report
        self._reassume()                               # assumed steering placed again on this file's points
        self._live_refresh()
        st = self.state()
        st["relocation"] = report
        return st

    def _faces_of_pick(self, r: Any) -> list[int]:
        """Global face ids of a pick's face reference(s), to highlight them."""
        out: list[int] = []
        if r is None:
            return out
        recs = [r.recipe] + list(r.recipe.get("inputs") or [])
        for rec in recs:
            f = rec.get("face") if isinstance(rec, Mapping) else None
            if not isinstance(f, Mapping):
                continue
            for x in self.info["instances"]:
                if x["path"] == f.get("instance") and x["occurrence"] == f.get("occurrence", 1):
                    out.append(int(x["first_face"]) + int(f.get("face", 1)) - 1)
        return out

    @staticmethod
    def _auto(row: Mapping[str, Any]) -> bool:
        """The row is the engine's own point, unchanged: a detected proposal (not a suggestion from the other side,
        not an alternative, not picked, typed or assumed), accepted as it is."""
        prop, pick = row["proposal"], row["pick"]
        return (row["status"] == "confirmed" and row["source"] == "detected" and row["choice"] < 0 and not row.get("how")
                and prop is not None and not row.get("suggested") and pick is not None and pick.status != "typed"
                and float(np.linalg.norm(np.asarray(pick.point, float) - prop.point)) < 1e-9)

    def _notes(self, corner: str, lab: Mapping[str, Any] | None) -> list[str]:
        """A corner's notes as they stand now: the note that asks for the tie rods the CAD does not hold says what is
        still missing of them, and goes once they are given, skipped or assumed."""
        if not lab:
            return []
        out = []
        rows = self.rows.get(corner) or {}
        for n in lab["notes"]:
            if n.startswith(TIE_RODS_NOTE):
                left = [k for k in ("TRO", "TRI") if (rows.get(k) or {}).get("status") == "missing"]
                if not left:
                    continue
                n = TIE_RODS_NOTE + f": give {' and '.join(left)} (type {'them' if len(left) > 1 else 'it'} or pick " \
                                    f"{'them' if len(left) > 1 else 'it'} on the upright's steering arm)"
            out.append(n)
        return out

    # ------------------------------------------------------------------ state for the UI
    def state(self) -> dict[str, Any]:
        if self.info is None:
            ld = self.loading
            return {"loaded": False, "worker": self.worker.alive(), "loading": ld is not None,
                    "progress": dict(ld) if ld is not None else None, "load_error": self.load_error}
        det = self.det
        fr = self.frame
        o, omsg = self.origin()
        corners: dict[str, Any] = {}
        summary = {"confirmed": 0, "proposed": 0, "missing": 0, "high": 0, "skipped": 0, "found_auto": 0,
                   "found_auto_conf": {"high": 0, "medium": 0, "low": 0}}
        for c, rows in self.rows.items():
            out_rows = []
            lab = self.lab["corners"].get(c)
            for k, row in rows.items():
                prop = row["proposal"]
                cur = row["pick"] if row["pick"] is not None else (
                    None if prop is None else (prop if row["choice"] < 0 else prop.alternatives[row["choice"]]).snap)
                shown = prop if prop is None or row["choice"] < 0 else prop.alternatives[row["choice"]]
                r = {"key": k, "description": row["description"], "alias": self.aliases.get(c, {}).get(k, ""),
                     "status": row["status"], "source": row["source"], "reason": row["reason"] if prop is None or
                     row.get("suggested") or row["relocated"] not in (None, "unchanged", "moved") else "",
                     "suggested": bool(row.get("suggested")),
                     "relocated": row["relocated"],
                     "confidence": (row.get("conf") if row["status"] == "confirmed" and (
                         row["source"] == "typed" or (row["source"] == "picked" and row.get("conf")))
                                    else None if prop is None else prop.confidence),
                     "note": row.get("note") or "", "how": row.get("how"), "skip": self.skip_kind(c, k),
                     "typed_frame": (("vehicle" if row["pick"].recipe.get("vehicle") is not None else "cad")
                                     if row["source"] == "typed" and row.get("how") == "hand" and
                                     row["pick"] is not None else None),
                     "mirror": None if row["status"] != "missing" and row["source"] != "typed" else
                     (lambda m: None if m is None else m[0])(self._mirror_source(c, k)),
                     "point": _f(cur.point) if cur is not None else None,
                     "vehicle": self.to_vehicle(cur.point) if cur is not None else None,
                     "mode": cur.mode if cur is not None else None,
                     "exact": bool(cur is not None and cur.exact),
                     "pick_status": cur.status if cur is not None else None,
                     "evidence": list(shown.evidence) if shown is not None else [],
                     "faces": list(shown.faces) if shown is not None and row["source"] in ("detected", "alternative",
                                                                                           "suggested")
                     else self._faces_of_pick(row["pick"]),
                     "instance": shown.instance if shown is not None else None,
                     "part": (self.info["instances"][shown.instance]["display"] if shown is not None and
                              shown.instance is not None else None),
                     "choice": row["choice"],
                     "alternatives": [{"point": _f(a.point), "vehicle": self.to_vehicle(a.point),
                                       "confidence": a.confidence, "evidence": list(a.evidence), "faces": a.faces,
                                       "mode": a.snap.mode, "part": (self.info["instances"][a.instance]["display"]
                                                                     if a.instance is not None else None)}
                                      for a in (prop.alternatives if prop is not None else [])]}
                r["auto"] = self._auto(row)
                summary[row["status"]] += 1
                if row["status"] == "proposed" and prop is not None and prop.confidence == "high" and \
                        row["choice"] < 0:
                    summary["high"] += 1
                if r["auto"]:
                    summary["found_auto"] += 1
                    summary["found_auto_conf"][prop.confidence] = summary["found_auto_conf"].get(prop.confidence, 0) + 1
                out_rows.append(r)
            ax = CORNER_AXLE[c]
            _, _, _, links = self._keys(ax)
            corners[c] = {"axle": ax, "side": "left" if c.endswith("L") else "right", "exported": c in LEFT_OF.values(),
                          "found": lab is not None, "rows": out_rows, "notes": self._notes(c, lab),
                          "links": [[i, j, what] for i, j, what in links]}
        wheels = []
        inv = {v: k for k, v in self.lab.get("wheel_of", {}).items()}
        for w in det.wheels:
            wheels.append({"id": w.id, "centre": _f(w.centre), "axis": _f(w.d), "corner": inv.get(w.id),
                           "tyre_radius_mm": w.tyre_radius, "rim_radius_mm": w.rim_radius})
        return {"loaded": True, "worker": self.worker.alive(), "path": self.info["path"], "sha256": self.info["sha256"],
                "units": self.info["units"], "scale": self.scale, "unit_hint": det.unit_hint,
                "n_parts": sum(1 for i in self.info["instances"] if i["n_faces"]), "n_faces": self.info["n_faces"],
                "warnings": self.info["warnings"], "notes": list(self.lab.get("notes") or det.notes),
                "csys": self.info.get("csys", []),
                "frame": None if fr is None else {**fr.to_dict(), "source": self.frame_source,
                                                  "confirmed": self.frame_confirmed,
                                                  "proposed": None if det.frame is None else det.frame.to_dict()},
                "origin": _f(o), "origin_note": omsg, "loaded_radius": dict(self.loaded_radius),
                "tyre_radius": getattr(self, "tyre_radius", {}), "wheels": wheels,
                "topology": copy.deepcopy(self.topology), "topology_proposed": copy.deepcopy(self.topology_proposed),
                "corners": corners, "summary": summary, "use_right": self.use_right,
                "relocation": self.relocation, "frame_change": self.frame_change, "centre": self.centre_cad,
                "centre_from_wheels": omsg.startswith("centre plane between"), "loading": False,
                "free_steer": copy.deepcopy(self.lab.get("free_steer") or {}), "toe": dict(self.toe),
                "live": {c: {k: v for k, v in d.items() if k not in ("hash", "gen")} for c, d in self.live.items()},
                "axes": self.axes_words(), "skipped": copy.deepcopy(self.skipped)}




def _default_bodies(block: Mapping[str, Any]) -> dict[str, list[str]]:
    """The bodies of a double wishbone topology block and their points (as ``visuals.body_points``), without
    building the model."""
    out = {"upright": ["LBJ", "UBJ", "TRO", "WC", "SP"], "lower_wishbone": ["LF", "LR", "LBJ"],
           "upper_wishbone": ["UF", "UR", "UBJ"]}
    steer = (block.get("steering") or {}).get("type", "rack")
    out["tie_rod" if steer == "rack" else "toe_link"] = ["TRI", "TRO"]
    rod = block.get("rod") or {}
    if rod.get("type") not in (None, "none"):
        out[rod["type"]] = ["PO", "PI"]
        if rod.get("attach") in out:
            out[rod["attach"]] = out[rod["attach"]] + ["PO"]
        out["rocker"] = ["RA1", "RA2", "PI", "RD"]
    out["damper"] = ["RD", "DC"]
    out["damper_body"] = ["DC", "RD"]
    out["damper_shaft"] = ["RD", "DC"]
    if steer == "rack":
        out["rack"] = ["TRI"]
    return out


#: the kinematic check's travel (mm): FS rules ask for 25 mm of jounce and of rebound; a rack of an FS car moves more
#: than 15 mm each way
CHECK_BUMP_MM = 25.0
CHECK_RACK_MM = 15.0


def guard_findings(hf: Any) -> list[tuple[str, str, str, str]]:
    """The plausibility guards (``model.guards``) of an axle's hardpoint file, every corner given (a right corner
    picked on its own too; a mirrored one once, as its left) and its bump steer at design: (severity, corner, words,
    the point to go to)."""
    from suspkin.model.guards import bump_steer_guard, corner_guards, design_bump_steer, distinct_corners, topology_args
    out = []
    for cid, cc in distinct_corners(hf.corners):
        gs = corner_guards(cc.points, **topology_args(cc.topology))
        bs = bump_steer_guard(design_bump_steer(hf, cid))
        out += [(g.severity, cid, f"{cid}: {g.text}", g.keys[0]) for g in gs + ([bs] if bs is not None else [])]
    return out


def _kinematic_check(hf: Any, hp: Any = None) -> dict[str, Any]:
    """Assemble the corner at design and sweep bump (and rack): the imported car must solve. Also the mobility.
    ``hp``: the corner of ``hf`` (default: its first corner that is not mirrored). ``failing`` lists the poses that
    do not solve (for ``culprit.explain``)."""
    from suspkin.model.corner import build_corner
    from suspkin.status import Status
    from suspkin.sweeps import sweep
    from suspkin.topology import corner_mobility
    out: dict[str, Any] = {"errors": [], "warnings": [], "failing": {"bump": [], "rack": [], "design": False}}
    if hp is None:
        hp = next(c for c in hf.corners.values() if not c.mirrored)
    try:
        model = build_corner(hp)
    except Exception as exc:  # noqa: BLE001
        out["errors"].append(f"the corner does not assemble: {exc}")
        out["failing"].update(design=True, message=str(exc))
        return out
    B, Rk = CHECK_BUMP_MM, CHECK_RACK_MM
    t = sweep(hf, bump=(-B, B, 5.0), corner_id=hp.corner_id)
    ok = sum(1 for s in t.status if s is Status.OK)
    out["bump_ok"] = f"{ok} of {len(t.status)} poses from -{B:g} to +{B:g} mm solve"
    if ok < len(t.status):
        bad = [float(t["bump_mm"][i]) for i, s in enumerate(t.status) if s is not Status.OK]
        out["failing"]["bump"] = bad
        out["failing"]["design"] = 0.0 in bad
        (out["errors"] if 0.0 in bad else out["warnings"]).append(
            f"the corner does not solve at bump {', '.join(f'{b:+.0f}' for b in bad)} mm")
    good = [i for i, s in enumerate(t.status) if s is Status.OK]
    if "toe_deg" in t.columns and len(good) > 1:
        toe = np.asarray(t["toe_deg"], float)[good]
        toe = toe[np.isfinite(toe)]
        if len(toe) > 1:
            out["toe_range_deg"] = float(toe.max() - toe.min())
    if "rack_travel" in model.drivers:
        t2 = sweep(hf, bump=(0.0, 0.0, 1.0), steer=(-Rk, Rk, 5.0), corner_id=hp.corner_id)
        ok2 = sum(1 for s in t2.status if s is Status.OK)
        out["rack_ok"] = f"{ok2} of {len(t2.status)} rack positions from -{Rk:g} to +{Rk:g} mm solve"
        if ok2 < len(t2.status):
            out["failing"]["rack"] = [float(t2["rack_mm"][i]) for i, s in enumerate(t2.status) if s is not Status.OK]
            out["warnings"].append(f"the corner does not solve over the whole rack travel of +-{Rk:g} mm")
    try:
        mob = corner_mobility(model)
        out["mobility"] = {"grubler": mob.grubler.to_dict(), "numerical": int(mob.numerical_mobility),
                           "ok": bool(mob.ok), "issues": [str(getattr(i, "message", i)) for i in mob.issues]}
        if not mob.ok:
            out["errors"].append("mobility: " + "; ".join(out["mobility"]["issues"]))
    except Exception as exc:  # noqa: BLE001
        out["warnings"].append(f"mobility not counted: {exc}")
    i0 = next((i for i in range(len(t.status)) if abs(float(t["bump_mm"][i])) < 1e-9), None)
    if i0 is not None and t.status[i0] is Status.OK:
        out["design"] = {k: _jsonable(t[k][i0]) for k in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg",
                                                           "motion_ratio", "krc_z_mm") if k in t.columns}
    return out


def _vehicle_based(pick: Any) -> bool:
    """A typed point given in the vehicle frame or mirrored about its centre plane (it moves with the origin)."""
    rec = getattr(pick, "recipe", None) or {}
    return pick is not None and pick.status == "typed" and (rec.get("vehicle") is not None or bool(rec.get("mirror_of")))


def _mentioned(text: str, keys: Any) -> list[str]:
    """The hardpoint keys a message names, in the order the message names them."""
    at = {}
    for k in keys:
        m = re.search(rf"(?<![A-Za-z0-9_]){re.escape(k)}(?![A-Za-z0-9_])", text)
        if m:
            at[k] = m.start()
    return sorted(at, key=lambda k: at[k])


def _live_check(job: Mapping[str, Any]) -> dict[str, Any]:
    """One corner's live check (in the background, on plain data): loads its one-corner document, runs the step 4
    kinematic check and, when it does not solve, names the culprit (``culprit.explain``)."""
    from suspkin.cad.pick.culprit import LINK_NAME, explain, rank, scan
    from suspkin.model.hardpoints import HardpointError, load_hardpoints_dict
    c = job["corner"]
    src = job["sources"]
    base: dict[str, Any] = {"corner": c, "exported": job["exported"], "proposed": list(job["proposed"]),
                            "problems": [], "notes": []}
    try:
        hf = load_hardpoints_dict(copy.deepcopy(job["doc"]), f"{c} (live check)")
    except HardpointError as exc:
        msgs = [i.message for i in exc.issues]
        keys = rank(list(dict.fromkeys(k for m in msgs for k in _mentioned(m, src))), src)
        sus = [k for k in keys if int(src.get(k, {}).get("score", 0)) > 0] or keys
        text = "the points do not form a corner: " + "; ".join(msgs)
        if sus:
            text += f": {' or '.join(sus[:2])} is probably wrong (" + ", ".join(
                f"{k} {src[k]['label']}" for k in sus[:2] if src.get(k, {}).get("label")) + ")"
        base.update(state="fail", text=text, problems=[{"corner": c, "text": text, "culprits": sus, "key":
                                                        sus[0] if sus else None, "link": None,
                                                        "fix": "Check " + (", ".join(sus[:2]) or "the points") +
                                                        ": pick on a face, enter again, or fill from a file."}])
        return base
    hp = next(iter(hf.corners.values()))
    kin = _kinematic_check(hf, hp)
    f = kin["failing"]
    if kin["errors"] or f["bump"] or f["rack"]:
        if f["bump"] or f["rack"] or f["design"]:
            sc = None
            try:
                sc = scan(hp.points, hp.topology)
            except Exception:  # noqa: BLE001
                sc = None
            base["problems"].append(explain(c, sc, f, src, job["other"], job["partner"]))
        for e in kin["errors"]:
            if e.startswith("mobility"):
                keys = [k for k in rank(list(src), src) if int(src[k].get("score", 0)) > 0]
                base["problems"].append({"corner": c, "text": e, "culprits": keys, "key": keys[0] if keys else None,
                                         "link": None, "fix": "Check the spring path and steering in step 2."})
    tie = "tie rod" if hp.topology.steering == "rack" else "toe link"
    tr = kin.get("toe_range_deg")
    sus_tie = [k for k in ("TRO", "TRI") if int(src.get(k, {}).get("score", 0)) > 0]
    if tr is not None and tr > 1.0 and sus_tie:
        base["notes"].append(f"the toe changes {tr:.1f} deg over the bump travel (bump steer; usually well under 1 "
                             f"deg): check {' and '.join(sus_tie)} ({', '.join(src[k]['label'] for k in sus_tie)})")
    P = hp.points
    own = {tie: float(np.linalg.norm(P["TRO"] - P["TRI"]))} if "TRO" in P and "TRI" in P else {}
    for name, val in own.items():
        o = (job["other"] or {}).get(name)
        if o is not None and abs(o - val) > 3.0 and sus_tie:
            base["notes"].append(f"{LINK_NAME[name]} is {val:.0f} mm here and {o:.0f} mm on the {job['partner']} side")
    if base["problems"]:
        base.update(state="fail", text=base["problems"][0]["text"])
    else:
        words = f"solves from -{CHECK_BUMP_MM:g} to +{CHECK_BUMP_MM:g} mm bump"
        if kin.get("rack_ok"):
            words += f" and over +-{CHECK_RACK_MM:g} mm of rack"
        mob = kin.get("mobility")
        if mob:
            words += f"; mobility {mob['numerical']}"
        base.update(state="ok", text=words)
    base["kinematics"] = _jsonable({k: v for k, v in kin.items() if k != "failing"})
    return base


def _jsonable(x: Any) -> Any:
    if isinstance(x, Mapping):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, set)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return [_jsonable(v) for v in x.tolist()]
    if isinstance(x, (np.floating, float)):
        v = float(x)
        return v if math.isfinite(v) else None
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (str, int, bool)) or x is None:
        return x
    if hasattr(x, "value") and isinstance(getattr(x, "value"), str):
        return x.value
    return str(x)


def _rule_key(p: Mapping[str, Any], parts: Any) -> str:
    """The project's assignment rule for one part: its exact path (wildcards escaped), with ``#occurrence`` when
    the path is not unique."""
    import re
    path = str(p["path"])
    esc = re.sub(r"([\[\]*?#])", r"[\1]", path)
    n = sum(1 for x in parts if x["path"] == path)
    return f"{esc}#{int(p['occurrence'])}" if n > 1 else esc


def _rule_keys(parts: list[Mapping[str, Any]]) -> dict[int, str]:
    """``_rule_key`` of every part at once ({index: key}; linear in the number of parts)."""
    import re
    n: dict[str, int] = {}
    for x in parts:
        n[str(x["path"])] = n.get(str(x["path"]), 0) + 1
    out = {}
    for x in parts:
        path = str(x["path"])
        esc = re.sub(r"([\[\]*?#])", r"[\1]", path)
        out[int(x["index"])] = f"{esc}#{int(x['occurrence'])}" if n[path] > 1 else esc
    return out


def _rules(parts: list[dict[str, Any]]) -> dict[str, str]:
    keys = _rule_keys(parts)
    return {keys[int(p["index"])]: p["body"] for p in parts if p["body"]}


def _yaml_path(p: Path) -> Path:
    """A .yaml or .yml name as it is; '.yaml' added to any other (car.v2 -> car.v2.yaml, never car.yaml)."""
    return p if p.suffix.lower() in (".yaml", ".yml") else p.with_name(p.name + ".yaml")


def _rel(p: Path, base: Path) -> str:
    try:
        return Path(os.path.relpath(p.resolve(), base.resolve())).as_posix()
    except ValueError:                       # another drive (Windows): keep it absolute
        return str(p.resolve())


def mesh_bytes(m: Mapping[str, np.ndarray]) -> bytes:
    """'SKF1', vertex, triangle, face and instance counts (uint32 each); float32 xyz; uint32 triangle indices;
    uint32 face id per triangle; uint32 instance per face; uint8 surface code per face (``SURFACE_CODES``)."""
    V = np.ascontiguousarray(m["vertices"], np.float32)
    T = np.ascontiguousarray(m["triangles"], np.uint32)
    FID = np.ascontiguousarray(m["face_id"], np.uint32)
    FI = np.ascontiguousarray(m["face_instance"], np.uint32)
    FS = np.ascontiguousarray(m["face_surface"], np.uint8)
    n_inst = int(FI.max()) + 1 if len(FI) else 0
    head = np.array([len(V), len(T), len(FI), n_inst], np.uint32).tobytes()
    pad = b"\0" * ((-len(FS)) % 4)
    return b"SKF1" + head + V.tobytes() + T.tobytes() + FID.tobytes() + FI.tobytes() + FS.tobytes() + pad


def _pos(v: Any, name: str) -> float:
    x = _num(v, name)
    if not x > 0:
        raise StepImportError(f"{name} must be positive")
    return x


def _num(v: Any, name: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise StepImportError(f"{name} must be a finite number")
    return float(v)


def _int(v: Any, name: str) -> int:
    if isinstance(v, bool):
        raise StepImportError(f"{name} must be a whole number")
    try:
        i = int(v)
    except (TypeError, ValueError):
        raise StepImportError(f"{name} must be a whole number") from None
    if isinstance(v, float) and v != i:
        raise StepImportError(f"{name} must be a whole number")
    return i


def _vec_or_none(v: Any, name: str) -> list[float] | None:
    if v is None:
        return None
    if not isinstance(v, (list, tuple)) or len(v) != 3:
        raise StepImportError(f"{name} must be [x, y, z]")
    return [_num(x, name) for x in v]


# ================================================================================================= routes

def route(app: Any, method: str, path: str, body: Mapping[str, Any]) -> Any:
    """The /api/step/* routes (see the module docstring); one request at a time changes the import."""
    si: StepImport = app.step
    if method == "GET" and path == "/api/step/mesh":
        si._need()
        return si.mesh
    if method == "POST" and path == "/api/step/load":
        # outside the import's lock: state, cancel and close answer while the worker reads the file
        if body.get("wait", True) is False:
            return si.load(body.get("path"), body.get("scale"), app.events.progress("Reading the STEP file"),
                           background=True)
        return app._task("Reading the STEP file", lambda p: si.load(body.get("path"), body.get("scale"), p))
    if method == "POST" and path in ("/api/step/cancel", "/api/step/close"):
        st = si.cancel()
        if path == "/api/step/cancel":
            return st
        si.worker.stop()
        with si.lock:
            si.reset()
            return si.state()
    with si.lock:
        if si.loading is not None and not (method == "GET" and path == "/api/step/state"):
            raise StepImportError("the STEP file is still being read: wait, or cancel it")
        return _route(app, si, method, path, body)


def _route(app: Any, si: "StepImport", method: str, path: str, body: Mapping[str, Any]) -> Any:
    if method == "GET":
        if path == "/api/step/state":
            return si.state()
        if path == "/api/step/mesh":
            si._need()
            return si.mesh
        raise NoRoute(path)
    if path == "/api/step/scale":
        return app._task("Recognising the hardpoints again", lambda p: si.set_scale(body.get("scale"), p))
    if path == "/api/step/frame":
        return si.set_frame(body)
    if path == "/api/step/topology":
        return si.set_topology(body)
    if path == "/api/step/confirm":
        keys = body.get("keys")
        if keys is not None and not (isinstance(keys, list) and all(isinstance(k, str) for k in keys)):
            raise StepImportError("keys must be a list of hardpoint keys")
        return si.confirm(body.get("corner"), keys, bool(body.get("all_high", False)))
    if path == "/api/step/unconfirm":
        return si.unconfirm(body.get("corner"), body.get("key"))
    if path == "/api/step/choose":
        return si.choose(body.get("corner"), body.get("key"), body.get("index"))
    if path == "/api/step/snap":
        return si.snap(body.get("face"), body.get("hit"), body.get("mode"), body.get("end"))
    if path == "/api/step/assign":
        return si.assign(body.get("corner"), body.get("key"), body.get("face"), body.get("mode"), body.get("hit"),
                         body.get("end"), bool(body.get("accept_fit", False)), body.get("feature"))
    if path == "/api/step/coords":
        return si.coords(body.get("corner"), body.get("key"), body.get("xyz"), body.get("frame"))
    if path == "/api/step/mirror":
        return si.mirror(body.get("corner"), body.get("key"))
    if path == "/api/step/fill":
        return app._task("Filling the missing points from the file", lambda p: si.fill(
            body.get("path"), bool(body.get("accept_poor", False)), p, bool(body.get("accept_shift", False))))
    if path == "/api/step/express":
        return app._task("Accepting the proposals and checking the car", lambda p: si.express(
            body.get("loaded_radius"), p, bool(body.get("frame_ok", False)), body.get("skip_steering") or ()))
    if path == "/api/step/skip":
        return si.skip(body.get("corner"), body.get("key"), bool(body.get("undo", False)))
    if path == "/api/step/alias":
        return si.alias(body.get("corner"), body.get("key"), body.get("alias"))
    if path == "/api/step/right":
        si._need()
        si.use_right = bool(body.get("use", True))
        return si.state()
    if path == "/api/step/validate":
        return app._task("Checking the imported hardpoints", lambda p: si.validate())
    if path == "/api/step/parts":
        if body.get("changes") is not None or body.get("pattern") is not None:
            return si.change_parts(body.get("changes"), body.get("pattern"), body.get("body"))
        return app._task("Proposing the body of every CAD part", lambda p: si.part_bodies(p))
    if path == "/api/step/export":
        return app._task("Writing the hardpoint files and opening the car", lambda p: si.export(
            app, body.get("path"), bool(body.get("overwrite", False)), bool(body.get("open", True)), p))
    if path == "/api/step/picks/save":
        return si.save_picks(body.get("path"), body.get("overwrite", False))
    if path == "/api/step/picks/load":
        return app._task("Reading the picks file", lambda p: si.load_picks(body.get("path"), p))
    raise NoRoute(path)
