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
POST /api/step/snap        ``{face, hit?, mode?, end?}`` -> exact snap previews of a clicked face (nothing assigned)
POST /api/step/assign      ``{corner, key, face, mode, hit?, end?, accept_fit?}``
POST /api/step/coords      ``{corner, key, xyz}`` (typed, CAD frame mm)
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
import math
import os
import shutil
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Callable, Mapping

import numpy as np
import yaml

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
NEEDS_HIT = {"cylinder_axis_at", "cone_axis_at", "circle_centre", "vertex", "plane_point", "circle_fit"}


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
        self._need()
        self.scale = _pos(scale, "scale")
        self._detected(self.worker.call("detect", {"scale": self.scale}, progress))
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
                        "not found: pick it in the view or type it"), "relocated": None}
                if old is not None and old.get("pick") is not None:
                    row.update(pick=old["pick"], status=old["status"], source=old["source"], choice=old["choice"],
                               relocated=old.get("relocated"))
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
                row.update(pick=prop.snap, status="confirmed", source=("suggested" if row.get("suggested") else
                                                                        "detected") if row["choice"] < 0 else
                           "alternative")
                n += 1
        out = self.state()
        out["message"] = f"{n} hardpoint(s) confirmed"
        return out

    def unconfirm(self, corner: Any, key: Any) -> dict[str, Any]:
        row = self._row(corner, key)
        row.update(pick=None, status="proposed" if row["proposal"] is not None else "missing", source=(
            "suggested" if row.get("suggested") else "detected") if row["proposal"] is not None else "", choice=-1)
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
        row.update(choice=i, pick=prop.snap, status="confirmed", source=("suggested" if row.get("suggested") else
                                                                          "detected") if i < 0 else "alternative")
        return self.state()

    def snap(self, face: Any, hit: Any = None, mode: Any = None, end: Any = None) -> dict[str, Any]:
        self._need()
        args = {"face": _int(face, "face"), "hit": _vec_or_none(hit, "hit"), "mode": mode, "end": end}
        if mode is not None and not isinstance(mode, str):
            raise StepImportError("mode must be a snap mode name")
        if end is not None and end not in ("start", "end"):
            raise StepImportError("end must be 'start' or 'end'")
        out = self.worker.call("snap", args)
        out["results"] = [_snap_dict(r) for r in out["results"]]
        return out

    def assign(self, corner: Any, key: Any, face: Any, mode: Any, hit: Any = None, end: Any = None,
               accept_fit: bool = False) -> dict[str, Any]:
        row = self._row(corner, key)
        if not isinstance(mode, str):
            raise StepImportError("give the snap mode (from the face's snap preview)")
        out = self.worker.call("snap", {"face": _int(face, "face"), "hit": _vec_or_none(hit, "hit"), "mode": mode,
                                        "end": end})
        r = out["results"][0] if out["results"] else None
        if r is None or not r.ok:
            raise StepImportError(f"{corner} {key}: nothing assigned: {r.message if r else 'no snap'}")
        if r.status == "fit" and not accept_fit:
            raise StepImportError(f"{corner} {key}: this is a least-squares fit (RMS residual "
                                  f"{r.residual_rms_mm:.3g} mm), not an exact point: accept it as a fit explicitly")
        row.update(pick=r, status="confirmed", source="picked", choice=-1)
        st = self.state()
        st["message"] = f"{corner} {key} assigned ({r.status}, {r.mode}) on part {out['part']}"
        return st

    def coords(self, corner: Any, key: Any, xyz: Any) -> dict[str, Any]:
        from suspkin.cad.pick.snap import typed_point
        row = self._row(corner, key)
        v = _vec_or_none(xyz, "xyz")
        if v is None:
            raise StepImportError("xyz must be three numbers (mm, the STEP file's frame)")
        row.update(pick=typed_point(v, self.info["sha256"]), status="confirmed", source="typed", choice=-1)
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

    # ------------------------------------------------------------------ frame and topology
    def set_frame(self, body: Mapping[str, Any]) -> dict[str, Any]:
        from suspkin.cad.pick.detect import frame_from_vectors
        from suspkin.model.frames import frame_rotation, rotation_from_axes
        self._need()
        fr = self.frame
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
        if changed:
            kept = [(c, k, r) for c, rows in self.rows.items() for k, r in rows.items()
                    if r["source"] in ("picked", "typed") and r["pick"] is not None]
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
            self.part_props = None
        if body.get("confirm"):
            missing = [ax for ax in ("front", "rear") if not self.loaded_radius.get(ax)]
            if missing:
                raise StepImportError("give the loaded radius of the " + " and ".join(missing) + " wheels (mm): it "
                                      "puts the ground plane, the origin's height")
            if not self.frame_confirmed:
                self.frame_confirmed = True
                self._relabel()                      # the frame's own uncertainty no longer caps the points
        return self.state()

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
                                               f"frame changed: was {c} {k}")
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
        keep = {c: rows for c, rows in self.rows.items()}
        self._rebuild_rows(keep)
        self.part_props = None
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
            out[ax] = s
            if msgs and require_complete:
                raise StepImportError("; ".join(msgs))
        return out

    def validate(self) -> dict[str, Any]:
        """Every check the data allow, per axle: the pick session's (link lengths, units, track, wheelbase with the
        other axle, symmetry with the right side, the s06 input checks, the setup checker), then the kinematic
        assembly solve at design and over bump and steer, and the mobility count."""
        from suspkin.cad.link import CadImportReport, CadMap, _sanity
        ss = self.sessions()
        out: dict[str, Any] = {"axles": {}, "errors": [], "warnings": [], "ok": False}
        if not self.frame_confirmed:
            out["errors"].append("the frame is not confirmed yet (step 2)")
        for ax, s in ss.items():
            other = ss.get("rear" if ax == "front" else "front")
            v = s.validate(partner=other if other is not None and other.status()["complete"] else None)
            st = s.status()
            a = {"validation": _jsonable(v), "missing": st["missing"], "complete": st["complete"],
                 "frame": st["frame"], "wheel": st["wheel"], "fits": st["fits"],
                 "typed": [k for k, r in s.assignments.items() if r.status == "typed"]}
            out["errors"] += [f"{ax}: {e}" for e in v["errors"]]
            if st["missing"]:
                out["errors"].append(f"{ax}: hardpoints not confirmed: {', '.join(st['missing'])}")
            out["warnings"] += [f"{ax}: {w}" for w in v["warnings"]]
            if st["fits"]:
                out["warnings"].append(f"{ax}: {', '.join(st['fits'])} from a least-squares fit (labelled fit)")
            if a["typed"]:
                out["warnings"].append(f"{ax}: {', '.join(a['typed'])} typed by hand (not from the CAD geometry)")
            doc, why = s.to_document()
            if doc is not None:
                rep = CadImportReport(documents={ax: doc})
                try:
                    files = _sanity(rep, CadMap())
                except Exception as exc:  # noqa: BLE001
                    files = {}
                    out["errors"].append(f"{ax}: the hardpoint file does not load: {exc}")
                if ax in files:
                    a["kinematics"] = _kinematic_check(files[ax])
                    out["errors"] += [f"{ax}: {e}" for e in a["kinematics"]["errors"]]
                    out["warnings"] += [f"{ax}: {w}" for w in a["kinematics"]["warnings"]]
            out["axles"][ax] = a
        for ax in ("front", "rear"):
            if ax not in ss:
                out["errors"].append(f"{ax} axle: not found in the STEP file (a project needs both axles)")
        out["ok"] = not out["errors"]
        return out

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
            rows[c] = {k: {"pick": pick_to_dict(r["pick"]), "source": r["source"]} for k, r in rr.items()
                       if r["status"] == "confirmed" and r["pick"] is not None}
        return {"schema": BUNDLE_SCHEMA, "step": {"file": self.info["path"], "sha256": self.info["sha256"]},
                "scale": float(self.scale),
                "frame": None if fr is None else {"forward": [float(c) for c in fr.forward],
                                                  "up": [float(c) for c in fr.up], "confirmed": self.frame_confirmed},
                "loaded_radius": dict(self.loaded_radius), "centre": self.centre_cad, "toe": dict(self.toe),
                "topology": copy.deepcopy(self.topology), "points": rows,
                "aliases": copy.deepcopy(self.aliases),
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
                        self.rows[c][k].update(pick=pick_from_dict(r["pick"]), status="confirmed",
                                               source=r.get("source", "picked"), choice=-1)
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
                        self.rows[c][k].update(pick=rep["assignments"][k], status="confirmed",
                                               source=rr[k].get("source", "picked"), choice=-1, relocated=row["status"])
                    elif k in self.rows[c]:
                        self.rows[c][k]["relocated"] = row["status"]
                        self.rows[c][k]["reason"] = f"relocation: {row['status']}: {row.get('message', '')}"
        by_key = {v: i for i, v in _rule_keys(self.info["instances"]).items()}
        for key, b in parts.items():
            if key in by_key:
                self.part_changes[by_key[key]] = b
        self.part_props = None
        self.relocation = report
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
        summary = {"confirmed": 0, "proposed": 0, "missing": 0, "high": 0}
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
                     "confidence": None if prop is None else prop.confidence,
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
                summary[row["status"]] += 1
                if row["status"] == "proposed" and prop is not None and prop.confidence == "high" and \
                        row["choice"] < 0:
                    summary["high"] += 1
                out_rows.append(r)
            ax = CORNER_AXLE[c]
            _, _, _, links = self._keys(ax)
            corners[c] = {"axle": ax, "side": "left" if c.endswith("L") else "right", "exported": c in LEFT_OF.values(),
                          "found": lab is not None, "rows": out_rows, "notes": list(lab["notes"]) if lab else [],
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
                "free_steer": copy.deepcopy(self.lab.get("free_steer") or {}), "toe": dict(self.toe)}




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


def _kinematic_check(hf: Any) -> dict[str, Any]:
    """Assemble the corner at design and sweep bump (and rack): the imported car must solve. Also the mobility."""
    from suspkin.model.corner import build_corner
    from suspkin.status import Status
    from suspkin.sweeps import sweep
    from suspkin.topology import corner_mobility
    out: dict[str, Any] = {"errors": [], "warnings": []}
    hp = next(c for c in hf.corners.values() if not c.mirrored)
    try:
        model = build_corner(hp)
    except Exception as exc:  # noqa: BLE001
        out["errors"].append(f"the corner does not assemble: {exc}")
        return out
    t = sweep(hf, bump=(-25.0, 25.0, 5.0), corner_id=hp.corner_id)
    ok = sum(1 for s in t.status if s is Status.OK)
    out["bump_ok"] = f"{ok} of {len(t.status)} poses from -25 to +25 mm solve"
    if ok < len(t.status):
        bad = [float(t["bump_mm"][i]) for i, s in enumerate(t.status) if s is not Status.OK]
        (out["errors"] if 0.0 in bad else out["warnings"]).append(
            f"the corner does not solve at bump {', '.join(f'{b:+.0f}' for b in bad)} mm")
    if "rack_travel" in model.drivers:
        t2 = sweep(hf, bump=(0.0, 0.0, 1.0), steer=(-15.0, 15.0, 5.0), corner_id=hp.corner_id)
        ok2 = sum(1 for s in t2.status if s is Status.OK)
        out["rack_ok"] = f"{ok2} of {len(t2.status)} rack positions from -15 to +15 mm solve"
        if ok2 < len(t2.status):
            out["warnings"].append("the corner does not solve over the whole rack travel of +-15 mm")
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
        raise LookupError(path)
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
                         body.get("end"), bool(body.get("accept_fit", False)))
    if path == "/api/step/coords":
        return si.coords(body.get("corner"), body.get("key"), body.get("xyz"))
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
    raise LookupError(path)
