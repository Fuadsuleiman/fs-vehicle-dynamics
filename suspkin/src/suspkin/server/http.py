"""``python -m suspkin serve``: JSON over HTTP on 127.0.0.1 for the desktop app (stdlib only).

* Binds 127.0.0.1 on a random free port (``--port 0``) and requires a random token on every ``/api`` request,
  as the ``X-Suspkin-Token`` header or a ``token`` query parameter (the event stream, which EventSource opens
  without headers). On start it prints one JSON line, ``{"event": "listening", "port": …, "token": …}``, which the
  Tauri shell reads from the sidecar's stdout.
* ``GET /api/events`` is a Server-Sent Events stream of progress (``{"type": "progress", "task", "fraction",
  "message"}``) and task completion.
* ``--ui DIR`` also serves the built front end (``npm run build``) from ``/`` so the app runs in a normal browser.
  The page never contains the token: the printed launch URL carries it in the fragment (``/#token=…``), which the
  browser does not send to any server; the Tauri shell passes it to the window itself.
* Every request must name this server in its ``Host`` header (``127.0.0.1:<port>``, ``localhost:<port>`` or
  ``[::1]:<port>``), so a page on another name that resolves to 127.0.0.1 (DNS rebinding) gets nothing; request
  bodies are limited to ``MAX_BODY`` bytes (413) and a missing, negative or non-numeric ``Content-Length`` is a 400.

Routes (POST bodies and answers are JSON; errors are ``{"error": message}`` with status 400 / 401 / 404 / 500; 404
only for a route that does not exist, a bad request (a missing key included) is a 400). Every file path a route
writes to (Save as, the report, the STEP export) must be a full path:

====================  ==========================================================================================
GET  /api/health      ``{"ok": true, "version", "cad", "home", "bundled"}`` (``cad``: STEP files can be read)
POST /api/save        ``{path?, overwrite?}``: Save (no path) or Save as a project file
POST /api/report      ``{path, preset?, compare?, simulation?, runs?, overwrite?}`` -> the PDF and the workbook
POST /api/new_from_template  ``{path, template?, overwrite?}`` -> a copy of a bundled car at ``path``
                      (``server.welcome``; the start screen's "New car from hardpoints")
POST /api/exists      ``{paths}`` -> ``{exists: [bool]}`` (the start screen's recent projects)
GET  /api/examples    bundled example cars
POST /api/open        ``{path}`` | ``{front, rear}`` | ``{example}`` -> the model description
GET  /api/model       the model description of the open car
POST /api/solve       ``{corner, bump, rack}`` -> exact corner pose (readouts, points, status, residual, cond)
POST /api/table       ``{kind: bump|rack, axle, at, lo, hi, step}`` -> precomputed table (fast drag path, at most
                      2001 rows)
POST /api/roll_table  ``{rack, lo, hi, step}`` -> precomputed roll table
POST /api/vehicle     ``{roll, rack}`` -> exact vehicle pose
POST /api/edit        ``{axle, key, xyz | null}`` -> the model description after the edit
POST /api/check       ``{preset}`` -> checker report (findings with pose and area)
GET  /api/status      residual and condition number of the last exact solve
/api/sim/*            the Simulation workspace (``server.sim``: setup, tyre, track, run with progress and cancel,
                      runs, channels, replay, compare, sweep)
/api/step/*           the STEP import wizard (``server.step_import``: load, detect, frame, checklist, snap,
                      validate, part bodies, export and open, picks file)
/api/workbook/*       the hardpoint workbook (``server.workbook_import``: the template, read a filled one or the
                      team sheet, skip, check, save and open)
POST /api/cad/load    ``{step?, frame?, origin_offset_mm?, deflection_mm?}`` -> CAD parts with body proposals
GET  /api/cad/parts   the loaded CAD parts (no vertex data)
GET  /api/cad/mesh    binary mesh of every part (``visuals.CadParts.mesh_bytes``)
GET  /api/cad/mesh_coarse  the coarse level of detail drawn while the view moves (vertex clustering)
POST /api/cad/assign  ``{changes: {part id: body}, confirm}`` -> the parts after the change
POST /api/clearance/items  ``{corner}`` -> clearance primitives and the default nominated pairs
POST /api/clearance   ``{corner, bump, rack, pairs?, sweep?}`` -> clearance now and over a sweep
GET  /api/forces/cases     the load cases of the force colouring
POST /api/forces      ``{case, vehicle?, poses?}`` -> axial member forces of the four corners
====================  ==========================================================================================
"""
from __future__ import annotations

import json
import math
import mimetypes
import queue
import secrets
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Mapping
from urllib.parse import parse_qs, urlparse

from suspkin import __version__
from suspkin.server import visuals
from suspkin.server.session import NoRoute, Session, SessionError, Superseded, examples

#: origins of the desktop shell and the Vite dev server (the token still guards every call)
#: largest accepted request body (bytes)
MAX_BODY = 16 * 1024 * 1024

ALLOWED_ORIGINS = {"tauri://localhost", "http://tauri.localhost", "https://tauri.localhost",
                   "http://localhost:5173", "http://127.0.0.1:5173"}


class Events:
    """Fan-out of progress events to every open event stream."""

    def __init__(self) -> None:
        self._subs: list[queue.Queue[dict[str, Any]]] = []
        self._lock = threading.Lock()

    def subscribe(self) -> queue.Queue[dict[str, Any]]:
        q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1000)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: queue.Queue[dict[str, Any]]) -> None:
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)

    def publish(self, ev: dict[str, Any]) -> None:
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait(ev)
            except queue.Full:
                pass

    def progress(self, task: str) -> Callable[[float, str], None]:
        def cb(fraction: float, message: str) -> None:
            self.publish({"type": "progress", "task": task, "fraction": round(float(fraction), 4), "message": message})
        return cb


class App:
    """The server state: one ``Session``, the token, the event hub and the optional static UI folder."""

    def __init__(self, token: str, ui_dir: Path | None = None) -> None:
        from suspkin.server.sim import SimSession
        self.session = Session()
        self.token = token
        self.events = Events()
        self.sim = SimSession(self.events.publish, self._opened_car, self._kin_geometry, self._kin_alignment)
        self.compare: Session | None = None        # the design compared with the open one (File, Compare with…)
        self.compare_setup: str | None = None     # set when B is another alignment setup of the open car
        from suspkin.server.step_import import StepImport
        self.step = StepImport()                   # the STEP import wizard (server.step_import)
        from suspkin.server.workbook_import import WorkbookImport
        self.workbook = WorkbookImport()           # the hardpoint workbook (server.workbook_import)
        from suspkin.server.guided import GuidedEntry
        self.guided = GuidedEntry()                # the workbook asked one value at a time (server.guided)
        self.ui_dir = ui_dir
        from suspkin.app.recovery import Autosave
        self.autosave = Autosave(self)             # the recovery copy of the unsaved work (app.recovery)

    def dirty(self) -> dict[str, Any]:
        """Unsaved changes: hardpoint edits or a changed CAD assignment (kinematics), a changed setup (simulation)."""
        s = self.session
        try:
            self.sim._sync_car()                   # the setup follows the opened car before it is compared
        except Exception:  # noqa: BLE001 - a setup that does not build is reported by the Simulation tab
            pass
        kin = s.project is not None and (any(s.edits.values()) or bool(getattr(s, "cad_dirty", False))
                                         or bool(getattr(s, "project_dirty", False)))
        sim = self.sim.raw is not None and self.sim.raw != self.sim.raw0
        return {"kinematics": bool(kin), "simulation": bool(sim), "any": bool(kin or sim),
                "name": s.project.name if s.project is not None else ""}

    def _setup_is_for_open_car(self) -> bool:
        """The simulation setup names the open car's own hardpoint files (not the generic car it fell back to)."""
        s = self.session
        if s.project is None or self.sim.raw is None:
            return False
        try:
            st = self.sim.setup()
        except Exception:  # noqa: BLE001
            return False
        return self.sim._key(*st.car_key_files) == self.sim._key(s.project.corners["front"],
                                                                         s.project.corners["rear"])

    def save(self, path: str | None = None, overwrite: bool = False) -> dict[str, Any]:
        """Save (``path`` None) or Save as (a project file path) the whole design: the hardpoint edits and the CAD
        assignment (kinematics) and the simulation setup. Save as writes the project, its two hardpoint files and
        ``<stem>.dynsetup.yaml`` beside it."""
        from suspkin.app.saving import SaveError, add_recent, save_kinematics, save_setup
        s = self.session
        out: dict[str, Any] = {"saved": [], "notes": []}
        try:
            if path is None:
                d = self.dirty()
                if d["kinematics"]:
                    r = save_kinematics(s)
                    out["saved"] += r["saved"]
                    out["notes"] += r["notes"]
                if d["simulation"]:
                    try:
                        r = save_setup(self.sim)
                    except SaveError:
                        # a setup without its own file goes beside the car's project file
                        if s.project is None or s.project.path is None:
                            raise
                        pp = Path(s.project.path)
                        r = save_setup(self.sim, pp.with_name(f"{pp.stem}.dynsetup.yaml"))
                    out["saved"] += r["saved"]
                out["path"] = str(s.project.path) if s.project is not None and s.project.path else ""
            elif s.project is not None:
                self.sim._sync_car()
                for_car = self._setup_is_for_open_car()
                r = save_kinematics(s, path, overwrite)
                out["saved"] += r["saved"]
                out["notes"] += r["notes"]
                out["path"] = r["path"]
                pp = Path(r["path"])
                if self.sim.raw is not None:
                    # the saved copy is now the opened car: keep the session's setup (do not rebuild it). A setup of
                    # the car itself is pointed at the saved copy; the generic car's setup (a fallback or the user's
                    # choice) keeps naming the generic car, so its values are never given to this car
                    self.sim.car_key = self.sim._key(s.project.corners["front"], s.project.corners["rear"])
                    r2 = save_setup(self.sim, pp.with_name(f"{pp.stem}.dynsetup.yaml"), project=pp if for_car else None)
                    out["saved"] += r2["saved"]
            else:
                r = save_setup(self.sim, path)
                out["saved"] += r["saved"]
                out["path"] = r["path"]
        except SaveError as exc:
            raise SessionError(str(exc)) from None
        if out.get("path"):
            add_recent(out["path"], "project" if s.project is not None else "setup",
                       s.project.name if s.project is not None else "")
        out["dirty"] = self.dirty()
        return out

    def _kin_geometry(self) -> dict[str, Any] | None:
        """The Kinematics car's hardpoint files and its unsaved edits (left template, reference frame, mm), for the
        Simulation: a run of this car simulates the edited geometry."""
        s = self.session
        with s._lock:
            if s.project is None:
                return None
            from suspkin.alignment.apply import active_setup, asymmetry, settings_text, unlinked_right
            name, st = active_setup(s.alignment)
            asym = asymmetry(st)
            return {"files": (str(s.project.corners["front"]), str(s.project.corners["rear"])),
                    "edits": {ax: {k: [float(x) for x in v] for k, v in s.geometry_edits(ax).items()}
                              for ax in ("front", "rear")},
                    "point_edits": {ax: sorted(s.edits[ax]) for ax in ("front", "rear")},
                    "project_vehicle": dict(s.project.vehicle or {}),
                    "unsaved_car_data": bool(s.project_dirty),
                    "alignment": {"setup": name, "aligned": s.aligned, "label": settings_text(st),
                                  "unlinked_right": unlinked_right(st), "block": s.alignment,
                                  "symmetric": asym["accepted"], "asymmetry": asym["text"],
                                  "current": self._align_current(st)},
                    "ground_clearance": self._ground_run_spec()}

    def _ground_run_spec(self) -> dict[str, Any] | None:
        """The open car's clearance points for a run (``ground.simrun.run_spec``), saved or not; None without any."""
        try:
            from suspkin.ground.simrun import run_spec
            from suspkin.server.ground import analysis
            a = analysis(self.session, False, True)
            return run_spec(a.spec, a.geom) if a.spec.set_points() else None
        except Exception:  # noqa: BLE001 - a run without the clearance channels
            return None

    def _align_current(self, st: Any) -> dict[str, Any]:
        """The left corners' alignment settings and static readouts (the sweep editor's current values)."""
        from suspkin.alignment.apply import LEFT, left_corner
        from suspkin.alignment.schema import axle_adjusters, corner_settings
        from suspkin.server.alignment import _readouts
        s = self.session
        out: dict[str, Any] = {}
        for ax in ("front", "rear"):
            sett = corner_settings(st, LEFT[ax])
            cur: dict[str, Any] = dict(sett)
            try:
                adj = axle_adjusters(s.alignment, ax)
                cur.update(_readouts(s, ax, left_corner(s.cad_file(ax)), adj, sett))
                if not adj.get("caster"):
                    cur.pop("caster_mm", None)
            except Exception:  # noqa: BLE001 - no readouts: the sweep editor shows the settings only
                pass
            out[ax] = cur
        return out

    def _kin_alignment(self, axle: str, key: str, value: float) -> dict[str, Any]:
        """The Kinematics geometry with one alignment value changed on an axle (a step of an alignment sweep): a
        setting, or a readout target solved to its adjuster. Both corners of the axle take it."""
        return self._kin_alignment_many({f"{axle}.{key}": value})

    def _kin_alignment_many(self, values: Mapping[str, float]) -> dict[str, Any]:
        """The Kinematics geometry with several alignment values changed (``{"<axle>.<key>": value}``): settings as
        given, readout targets solved to their adjusters, the targets of one axle together (camber and ride height
        move each other, so they are solved as one system). Both corners of an axle take its values. Used by the
        alignment sweep (one value) and by the Setup lab and the lap time study (camber and ride height knobs)."""
        import copy as _copy

        from suspkin.alignment.adjust import AlignmentError, solve_targets
        from suspkin.alignment.apply import LEFT, active_setup, align_axle, left_corner, settings_text, unlinked_right
        from suspkin.alignment.schema import CORNER_AXLE, TARGETS, axle_adjusters, corner_settings
        per: dict[str, dict[str, float]] = {"front": {}, "rear": {}}
        for k, v in values.items():
            axle, _, key = str(k).partition(".")
            if axle not in per or not key:
                raise SessionError(f"an alignment value is <front|rear>.<key>, not '{k}'")
            per[axle][key] = float(v)
        what = ", ".join(f"{ax} {k} {v:g}" for ax in ("front", "rear") for k, v in per[ax].items())
        s = self.session
        with s._lock:
            if s.project is None:
                raise SessionError("no car is open in the Kinematics tab")
            block = _copy.deepcopy(s.alignment)
            name, st = active_setup(block)
            st = _copy.deepcopy(st)
            ride: dict[str, float] = {}
            try:
                from suspkin.server.alignment import _readouts
                for axle, kv in per.items():
                    if not kv:
                        continue
                    targets = {k: v for k, v in kv.items() if k in TARGETS}
                    vals = {k: v for k, v in kv.items() if k not in TARGETS}
                    hp, adj = left_corner(s.cad_file(axle)), axle_adjusters(block, axle)
                    before = corner_settings(st, LEFT[axle])
                    if targets:
                        res = solve_targets(hp, adj, {**before, **vals}, targets)
                        vals.update({TARGETS[k]: res["settings"][TARGETS[k]] for k in targets})
                    # how far the body moves at this axle (the readout after minus before): the CG follows it
                    try:
                        ride[axle] = (float(_readouts(s, axle, hp, adj, {**before, **vals})["ride_height_mm"])
                                      - float(_readouts(s, axle, hp, adj, before)["ride_height_mm"]))
                    except (KeyError, TypeError, ValueError):
                        pass
                    st[axle] = {**(st.get(axle) or {}), **vals}
                    for c, cs in (st.get("corners") or {}).items():
                        if CORNER_AXLE[c] == axle:
                            cs.update(vals)
                block.setdefault("setups", {})[name] = st
                edits = {}
                for ax in ("front", "rear"):
                    moved, _ = align_axle(s.files[ax], block, ax, st, s.edits[ax])
                    edits[ax] = {k: [float(x) for x in v] for k, v in {**s.edits[ax], **moved}.items()}
            except AlignmentError as exc:
                raise SessionError(f"{what}: {exc}") from None
            from suspkin.alignment.apply import asymmetry
            asym = asymmetry(st)
            return {"files": (str(s.project.corners["front"]), str(s.project.corners["rear"])), "edits": edits,
                    "point_edits": {ax: sorted(s.edits[ax]) for ax in ("front", "rear")},
                    "project_vehicle": dict(s.project.vehicle or {}), "unsaved_car_data": bool(s.project_dirty),
                    "ride_delta_mm": {ax: round(v, 4) for ax, v in ride.items() if abs(v) > 1e-6},
                    "alignment": {"setup": f"{name}, {what}", "aligned": True,
                                  "label": settings_text(st), "unlinked_right": unlinked_right(st),
                                  "symmetric": asym["accepted"], "asymmetry": asym["text"]}}

    def _opened_car(self) -> dict[str, Any] | None:
        """The car open in the kinematics workspace, for the Simulation setup."""
        p = self.session.project
        if p is None:
            return None
        return {"name": p.name, "front": str(p.corners["front"]), "rear": str(p.corners["rear"]),
                "project": str(p.path) if getattr(p, "path", None) else None}

    # every handler takes the JSON body and returns a JSON-able answer
    def route(self, method: str, path: str, body: dict[str, Any]) -> Any:
        s = self.session
        if method == "POST" and path == "/api/sim/save":   # the setup alone (before the /api/sim/* routes)
            from suspkin.app.saving import SaveError, add_recent, save_setup
            sp = body.get("path")
            try:
                out = save_setup(self.sim, None if sp is None else _full_path(sp, "the setup file's path"))
            except SaveError as exc:
                raise SessionError(str(exc)) from None
            add_recent(out["path"], "setup")
            self.autosave.saved()
            return {**out, "dirty": self.dirty()}
        if path.startswith("/api/sim/"):
            from suspkin.server.sim import route as sim_route
            return sim_route(self.sim, method, path, body)
        if path.startswith("/api/quick/"):
            from suspkin.server.quicklap import route as quick_route
            return quick_route(self, method, path, body)
        if path.startswith("/api/lab/"):
            from suspkin.server.lab import route as lab_route
            return lab_route(self, method, path, body)
        if path.startswith("/api/step/"):
            from suspkin.server.step_import import route as step_route
            return step_route(self, method, path, body)
        if path.startswith("/api/workbook/"):
            from suspkin.server.workbook_import import route as workbook_route
            return workbook_route(self, method, path, body)
        if path.startswith("/api/guided/"):
            from suspkin.server.guided import route as guided_route
            return guided_route(self, method, path, body)
        if method == "GET" and path == "/api/health":
            from suspkin.app.saving import bundled_root
            from suspkin.server.welcome import cad_available
            return {"ok": True, "version": __version__, "cad": cad_available(), "home": str(Path.home()),
                    "bundled": str(bundled_root())}
        if method == "GET" and path == "/api/examples":
            return {"examples": examples()}
        if method == "GET" and path == "/api/model":
            return s.describe()
        if method == "GET" and path == "/api/status":
            return {"last_solve": s.last_solve, "generation": s.generation}
        if method == "GET" and path == "/api/cad/parts":
            if s.cad is None:
                raise SessionError("no CAD parts are loaded")
            return {**s.cad.describe(), "bodies": sorted(visuals.valid_bodies(s))}
        if method == "GET" and path == "/api/cad/mesh":
            if s.cad is None:
                raise SessionError("no CAD parts are loaded")
            return s.cad.mesh_bytes()
        if method == "GET" and path == "/api/cad/mesh_coarse":
            if s.cad is None:
                raise SessionError("no CAD parts are loaded")
            return s.cad.mesh_bytes(1)
        if method == "GET" and path == "/api/compare":
            return {"model": self.compare.describe() if self.compare is not None else None}
        if method == "GET" and path == "/api/dirty":
            return self.dirty()
        if method == "GET" and path == "/api/recent":
            from suspkin.app.saving import recent
            return {"recent": recent()}
        if method == "GET" and path == "/api/about":
            from suspkin.app import logs
            from suspkin.app.recovery import recovery_dir
            return {"versions": logs.versions(), "log_dir": str(logs.log_dir()), "recovery_dir": str(recovery_dir()),
                    "logging": logs._state["file"] is not None}
        if method == "GET" and path == "/api/recovery":
            from suspkin.app import recovery
            return {"pending": recovery.pending(), "open": recovery.for_car(s)}
        if method == "GET" and path == "/api/alignment":
            from suspkin.server.alignment import state as align_state
            return align_state(s)
        if method == "GET" and path == "/api/car_data":
            from suspkin.server.cardata import car_data_state
            s._need()
            return car_data_state(s)
        if method == "GET" and path == "/api/ground":
            from suspkin.server.ground import state as ground_state
            s._need()
            return ground_state(s)
        if method == "GET" and path == "/api/forces/cases":
            return {"cases": visuals.force_cases()}
        if method == "GET" and path == "/api/numbers":
            from suspkin.server.numbers import car_numbers
            return car_numbers(s)
        if method == "GET" and path == "/api/steering/lock":
            from suspkin.server.numbers import lock_state
            return lock_state(s)
        if method == "GET" and path == "/api/strength/info":
            from suspkin.server.strength import info as strength_info
            return strength_info()
        if method == "GET" and path == "/api/moves/info":
            from suspkin.server.moves import info as moves_info
            return moves_info(s)
        if method != "POST":
            raise NoRoute(path)
        if path == "/api/strength/links":
            from suspkin.server.strength import links as strength_links
            return strength_links(s, body)
        if path == "/api/strength/bar":
            from suspkin.server.strength import bar as strength_bar
            return strength_bar(body)
        if path == "/api/moves/find":
            from suspkin.server.moves import find as moves_find
            return moves_find(s, body)
        if path == "/api/new_from_template":
            from suspkin.server import welcome
            return self._task("Copying the template car", lambda p: welcome.new_from_template(
                body.get("path"), body.get("template"), body.get("overwrite", False)))
        if path == "/api/exists":
            from suspkin.server import welcome
            return welcome.existing(body.get("paths"))
        if path == "/api/open":
            def _open(p: Any) -> Any:
                out = s.open(body.get("path"), body.get("front"), body.get("rear"), body.get("example"))
                if body.get("path") and not body.get("example"):
                    from suspkin.app.saving import add_recent
                    add_recent(str(body["path"]), "project", out.get("name", ""))
                from suspkin.app import recovery
                out["recovery"] = recovery.for_car(s)      # unsaved work of an earlier session waiting for this car
                return out
            return self._task("Opening the car", _open)
        if path == "/api/compare/open":
            def _cmp(p: Any) -> Any:
                if body.get("setup") is not None:            # the open car with another named alignment setup
                    self.compare_setup = str(body["setup"])
                    b = s.with_setup(self.compare_setup)
                    self.compare = b
                    return b.describe()
                self.compare_setup = None
                b = Session()
                out = b.open(body.get("path"), body.get("front"), body.get("rear"), body.get("example"))
                self.compare = b
                return out
            return self._task("Opening the design to compare with", _cmp)
        if path == "/api/compare/close":
            self.compare, self.compare_setup = None, None
            return {"model": None}
        if path in ("/api/compare/table", "/api/compare/diff") and self.compare is not None and \
                getattr(self, "compare_setup", None):
            # another setup of the open car: rebuilt from the car as it is now (its edits, car data and setups)
            import json as _json
            key = (s.generation, self.compare_setup, _json.dumps(s.alignment, sort_keys=True, default=str))
            try:
                if getattr(self, "_compare_key", None) != key:
                    self.compare = s.with_setup(self.compare_setup)
                    self._compare_key = key
            except SessionError:
                self.compare, self.compare_setup = None, None
                raise SessionError("the compared setup no longer exists") from None
        if path == "/api/compare/table":
            if self.compare is None:
                raise SessionError("no design to compare with is open")
            b = self.compare
            kind, axle = str(body.get("kind", "bump")), str(body.get("axle", "front"))
            return self._task(f"Precomputing the {kind} sweep of the compared design, {axle} axle", lambda p: b.table(
                kind, axle, _num(body, "at", 0.0), _num(body, "lo", -30.0), _num(body, "hi", 30.0),
                _num(body, "step", 0.25), p))
        if path == "/api/compare/diff":
            if self.compare is None:
                raise SessionError("no design to compare with is open")
            from suspkin.app.compare import compare
            s._need()
            b = self.compare
            preset = str(body.get("preset", "fs"))
            return self._task("Comparing the designs", lambda p: compare(s, b, preset, bool(body.get("checks", True))))
        if path == "/api/report":
            from suspkin.app.report import ReportError, build_report
            out_path = _full_path(body.get("path"), "the report's file path (the .pdf and .xlsx are written there)")
            overwrite = body.get("overwrite", False)
            if not isinstance(overwrite, bool):
                raise SessionError("overwrite must be true or false")
            runs = body.get("runs") or []
            if not isinstance(runs, list) or not all(isinstance(r, str) for r in runs):
                raise SessionError("runs must be a list of run ids")
            sim = self.sim if body.get("simulation") else None
            cmp_ = self.compare if body.get("compare") else None

            def _rep(p: Any) -> Any:
                try:
                    r = build_report(s, out_path, str(body.get("preset", "fs")), sim, runs, cmp_, p, overwrite)
                except ReportError as exc:
                    raise SessionError(str(exc)) from None
                return {"pdf": r["pdf"], "xlsx": r["xlsx"], "inputs_sha256": r["data"]["inputs_sha256"]}
            return self._task("Writing the design report", _rep)
        if path == "/api/save":
            sp = body.get("path")
            out = self.save(None if sp is None else _full_path(sp, "the project file's path"),
                            bool(body.get("overwrite", False)))
            self.autosave.saved()
            return out
        if path == "/api/log":
            from suspkin.app import logs
            return logs.from_page(body)
        if path == "/api/update":
            from suspkin.app import update
            return update.check(str(body.get("current") or ""), bool(body.get("force", False)))
        if path == "/api/problem_report":
            from suspkin.app import logs
            return logs.write_report(self, _full_path(body.get("path"), "where to write the report (.zip)"),
                                     str(body.get("note") or ""), bool(body.get("include_car", False)),
                                     body.get("page") if isinstance(body.get("page"), dict) else None)
        if path == "/api/show_folder":
            from suspkin.app import logs
            return logs.open_folder(str(body.get("which") or ""))
        if path == "/api/recovery/apply":
            from suspkin.app import recovery

            def _rec(p: Any) -> Any:
                try:
                    out = recovery.apply(self, str(body.get("id") or ""))
                except recovery.RecoveryError as exc:
                    raise SessionError(str(exc)) from None
                out["dirty"] = self.dirty()
                return out
            return self._task("Recovering the unsaved changes", _rec)
        if path == "/api/recovery/discard":
            from suspkin.app import recovery
            try:
                if body.get("id"):
                    return {"discarded": recovery.discard(str(body["id"])), "pending": recovery.pending()}
                return {"discarded": self.autosave.discard_open(), "pending": recovery.pending()}
            except recovery.RecoveryError as exc:
                raise SessionError(str(exc)) from None
        if path == "/api/numbers/save":
            from suspkin.server.numbers import car_numbers, numbers_csv
            out_path = Path(_full_path(body.get("path"), "the CSV file's path"))
            if out_path.exists() and not body.get("overwrite", False):
                raise SessionError(f"{out_path} exists already")
            if not out_path.parent.is_dir():
                raise SessionError(f"the folder {out_path.parent} does not exist")
            out_path.write_text(numbers_csv(car_numbers(s)), encoding="utf-8")
            return {"path": str(out_path)}
        if path == "/api/steering/design":
            from suspkin.server.steering import design as steering_design
            return self._task("Solving the tie-rod point", lambda p: steering_design(s, body, p))
        if path == "/api/solve":
            return s.solve(str(body.get("corner", "")), _num(body, "bump", 0.0), _num(body, "rack", 0.0))
        if path == "/api/table":
            kind, axle = str(body.get("kind", "bump")), str(body.get("axle", "front"))
            at = _num(body, "at", 0.0)
            task = f"Precomputing the {kind} sweep, {axle} axle" + (f" at {at:g} mm" if at else "")
            return self._task(task, lambda p: s.table(kind, axle, at, _num(body, "lo", -30.0),
                                                      _num(body, "hi", 30.0), _num(body, "step", 0.25), p))
        if path == "/api/roll_table":
            rack = _num(body, "rack", 0.0)
            return self._task("Precomputing the roll sweep" + (f" at rack {rack:g} mm" if rack else ""), lambda p: s.roll_table(
                rack, _num(body, "lo", -3.0), _num(body, "hi", 3.0), _num(body, "step", 0.1), p))
        if path == "/api/vehicle":
            return s.vehicle_pose(_num(body, "roll", 0.0), _num(body, "rack", 0.0))
        if path == "/api/edit":
            xyz = body.get("xyz")
            return s.edit(str(body.get("axle", "")), str(body.get("key", "")), xyz)
        if path == "/api/cad/load":
            defl = None if body.get("deflection_mm") is None else _num(body, "deflection_mm", 0.0)
            if defl is not None and not visuals.DEFLECTION_RANGE[0] <= defl <= visuals.DEFLECTION_RANGE[1]:
                raise SessionError("deflection_mm must be between {:g} and {:g} mm".format(*visuals.DEFLECTION_RANGE))
            step = body.get("step")
            if step is not None and not isinstance(step, str):
                raise SessionError("step must be a file path")
            rules = body.get("rules")
            if rules is not None and not isinstance(rules, dict):
                raise SessionError("rules must map a part name pattern to a body")
            return self._task("Loading the CAD parts", lambda p: visuals.cad_load(
                s, step, body.get("frame"), body.get("origin_offset_mm"), defl, rules, p))
        if path == "/api/cad/assign":
            ch = body.get("changes") or {}
            if not isinstance(ch, dict):
                raise SessionError("changes must map a part id to a body")
            return visuals.cad_assign(s, ch, bool(body.get("confirm", False)))
        if path == "/api/clearance/items":
            return visuals.clearance_items(s, str(body.get("corner", "FL")))
        if path == "/api/clearance":
            pairs = body.get("pairs")
            if pairs is not None and not (isinstance(pairs, list) and all(
                    isinstance(x, list) and len(x) == 2 for x in pairs)):
                raise SessionError("pairs must be a list of [a, b] item names")
            sw = body.get("sweep")
            task = "Clearance over the sweep" if sw else None
            fn = lambda p: visuals.clearance(s, str(body.get("corner", "FL")), _num(body, "bump", 0.0),  # noqa: E731
                                             _num(body, "rack", 0.0), pairs, sw)
            return self._task(task, fn) if task else fn(None)
        if path == "/api/forces":
            case = body.get("case") or {}
            if not isinstance(case, dict):
                raise SessionError("case must be {name, ax_g, ay_g, vertical_g}")
            return visuals.forces(s, case, body.get("vehicle") or {}, body.get("poses") or {})
        if path == "/api/alignment":
            from suspkin.server.alignment import act
            return act(s, body)
        if path == "/api/ground":
            from suspkin.server.ground import route as ground_route
            return ground_route(s, body, self._task)
        if path == "/api/car_data":
            from suspkin.server.cardata import set_car_data
            return set_car_data(s, body.get("values") or {})
        if path == "/api/setup_sheet":
            from suspkin.app.report import ReportError
            from suspkin.app.setup_sheet import build_setup_sheet
            out_path = _full_path(body.get("path"), "the setup sheet's file path (the .pdf and .xlsx are written there)")
            overwrite = body.get("overwrite", False)
            if not isinstance(overwrite, bool):
                raise SessionError("overwrite must be true or false")

            def _sheet(p: Any) -> Any:
                try:
                    r = build_setup_sheet(s, out_path, body.get("setup"), self.sim, overwrite)
                except ReportError as exc:
                    raise SessionError(str(exc)) from None
                return {"pdf": r["pdf"], "xlsx": r["xlsx"], "setup": r["data"]["setup"]}
            return self._task("Writing the setup sheet", _sheet)
        if path == "/api/check":
            preset = str(body.get("preset", "fs"))
            return self._task(f"Running the setup checks ({preset})", lambda p: s.check(preset))
        raise NoRoute(path)

    def _task(self, name: str, fn: Callable[[Callable[[float, str], None]], Any]) -> Any:
        """Run ``fn`` on this request's thread, publishing start / progress / done events."""
        prog = self.events.progress(name)
        t0 = time.perf_counter()
        prog(0.0, "started")
        try:
            out = fn(prog)
        except Exception as exc:
            self.events.publish({"type": "done", "task": name, "ok": False, "message": str(exc)})
            raise
        self.events.publish({"type": "done", "task": name, "ok": True, "seconds": round(time.perf_counter() - t0, 3)})
        return out


def _full_path(p: Any, what: str) -> str:
    """A file path from a request: text naming a full path (``~`` is the home folder). A relative path would land
    wherever the engine happens to run, so it is refused (as the STEP routes do)."""
    if not isinstance(p, str) or not p.strip():
        raise SessionError(f"give {what}")
    q = Path(p.strip()).expanduser()
    if not q.is_absolute():
        raise SessionError(f"give the full path of the file, not '{p.strip()}' (a relative path would be written "
                           "wherever the engine runs)")
    return str(q)


def _num(body: dict[str, Any], key: str, default: float) -> float:
    v = body.get(key, default)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise SessionError(f"'{key}' must be a finite number")
    return float(v)


def _no_constant(name: str) -> Any:
    """json.loads hook: NaN, Infinity and -Infinity are not JSON numbers here (every numeric input must be finite)."""
    raise ValueError(f"{name} is not allowed: every number must be finite")


def make_handler(app: App) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = f"suspkin/{__version__}"

        def log_message(self, fmt: str, *args: Any) -> None:  # quiet: the app reads stdout
            pass

        def _cors(self) -> None:
            origin = self.headers.get("Origin", "")
            if origin in ALLOWED_ORIGINS:
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header("Vary", "Origin")
                self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Suspkin-Token")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")

        def _send(self, code: int, obj: Any) -> None:
            binary = isinstance(obj, (bytes, bytearray))
            data = bytes(obj) if binary else json.dumps(obj, allow_nan=False, separators=(",", ":")).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/octet-stream" if binary else "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self._cors()
            self.end_headers()
            self.wfile.write(data)

        def _authorised(self, query: dict[str, list[str]]) -> bool:
            tok = self.headers.get("X-Suspkin-Token") or (query.get("token") or [""])[0]
            # bytes: compare_digest refuses a str with non-ASCII characters (a TypeError, so a 500 before this)
            return secrets.compare_digest(tok.encode("utf-8", "surrogateescape"), app.token.encode("utf-8"))

        def do_OPTIONS(self) -> None:  # noqa: N802 - CORS preflight
            if not self._host_ok():
                return self._send(421, {"error": "wrong Host header"})
            self.send_response(204)
            self._cors()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _host_ok(self) -> bool:
            """The Host header names this server (127.0.0.1, localhost or [::1] with its port)."""
            port = self.server.server_address[1]
            host = (self.headers.get("Host") or "").strip().lower()
            return host in {f"127.0.0.1:{port}", f"localhost:{port}", f"[::1]:{port}"}

        def do_GET(self) -> None:  # noqa: N802
            if not self._host_ok():
                return self._send(421, {"error": "wrong Host header: use 127.0.0.1 or localhost with this port"})
            u = urlparse(self.path)
            if not u.path.startswith("/api/"):
                return self._static(u.path)
            q = parse_qs(u.query)
            if not self._authorised(q):
                return self._send(401, {"error": "missing or wrong token"})
            if u.path == "/api/events":
                return self._events()
            self._dispatch("GET", u.path, {})

        def do_POST(self) -> None:  # noqa: N802
            if not self._host_ok():
                self.close_connection = True
                return self._send(421, {"error": "wrong Host header: use 127.0.0.1 or localhost with this port"})
            u = urlparse(self.path)
            if not self._authorised(parse_qs(u.query)):
                self.close_connection = True
                return self._send(401, {"error": "missing or wrong token"})
            raw = (self.headers.get("Content-Length") or "0").strip()
            if not raw.isdigit():
                self.close_connection = True
                return self._send(400, {"error": "Content-Length must be a non-negative whole number"})
            n = int(raw)
            if n > MAX_BODY:
                self.close_connection = True
                return self._send(413, {"error": f"request body larger than {MAX_BODY} bytes"})
            try:
                body = json.loads(self.rfile.read(n) or b"{}", parse_constant=_no_constant) if n else {}
                if not isinstance(body, dict):
                    raise ValueError("the request body must be a JSON object")
            except ValueError as exc:
                return self._send(400, {"error": f"bad JSON: {exc}"})
            self._dispatch("POST", u.path, body)

        def _dispatch(self, method: str, path: str, body: dict[str, Any]) -> None:
            from suspkin.app.project import ProjectError
            from suspkin.model.hardpoints import HardpointError
            from suspkin.app import logs
            t0 = time.perf_counter()
            try:
                out = app.route(method, path, body)
                if method == "POST" and not path.startswith(("/api/recovery/", "/api/save", "/api/sim/save", "/api/log", "/api/guided/",
                                                             "/api/update", "/api/problem_report", "/api/show_folder")):
                    app.autosave.mark()            # a change may have been made: the recovery copy follows it
            except NoRoute:
                return self._send(404, {"error": f"no route {method} {path}"})
            except LookupError as exc:              # a KeyError or IndexError in a handler: the request is at fault
                msg = str(exc.args[0]) if exc.args else type(exc).__name__
                logs.request(method, path, 400, time.perf_counter() - t0, f"missing or unknown value: {msg}")
                return self._send(400, {"error": f"missing or unknown value: {msg}", "kind": type(exc).__name__})
            except Superseded as exc:               # stopped on purpose: nobody waits for this answer any more
                return self._send(409, {"error": str(exc), "kind": "Superseded"})
            except (SessionError, ProjectError, HardpointError, ValueError, OSError, ImportError) as exc:
                logs.request(method, path, 400, time.perf_counter() - t0, str(exc))
                return self._send(400, {"error": str(exc), "kind": type(exc).__name__})
            except Exception as exc:  # noqa: BLE001 - never crash the server on one request
                # an error nobody planned for: the app shows its one line, the engine's log keeps where it came from
                import traceback
                sys.stderr.write(f"suspkin: unexpected error on {method} {path}\n{traceback.format_exc()}\n")
                sys.stderr.flush()
                logs.LOG.exception("unexpected error on %s %s", method, path)
                return self._send(500, {"error": f"{type(exc).__name__}: {exc}"})
            logs.request(method, path, 200, time.perf_counter() - t0)
            self._send(200, out)

        def _events(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self._cors()
            self.end_headers()
            q = app.events.subscribe()
            try:
                self.wfile.write(b": connected\n\n")
                self.wfile.flush()
                while True:
                    try:
                        ev = q.get(timeout=15)
                        self.wfile.write(f"data: {json.dumps(ev)}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                app.events.unsubscribe(q)
                self.close_connection = True

        def _static(self, path: str) -> None:
            root = app.ui_dir
            if root is None:
                return self._send(404, {"error": "no UI folder (start with --ui DIR)"})
            rel = path.lstrip("/") or "index.html"
            f = (root / rel).resolve()
            try:
                f.relative_to(root.resolve())
            except ValueError:
                return self._send(404, {"error": "not found"})
            if not f.is_file():
                f = root / "index.html"
            data = f.read_bytes()
            ctype = mimetypes.guess_type(f.name)[0] or "application/octet-stream"
            if f.name == "index.html":
                ctype = "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store" if f.name == "index.html" else "max-age=3600")
            self.end_headers()
            self.wfile.write(data)

    return Handler


class Server(ThreadingHTTPServer):
    """Threaded server that does not print a traceback when a client goes away (a closed event stream or page)."""

    daemon_threads = True

    def handle_error(self, request: Any, client_address: Any) -> None:
        exc = sys.exc_info()[1]
        if isinstance(exc, (BrokenPipeError, ConnectionResetError, ConnectionAbortedError)):
            return
        super().handle_error(request, client_address)


def exit_on_stdin_eof() -> None:
    """Stop the process when stdin reaches end of file: the desktop shell holds the pipe, so the engine ends with the
    shell even when the shell is killed and cannot stop it (a PyInstaller one-file child included)."""
    import os

    def watch() -> None:
        try:
            while sys.stdin.buffer.read(4096):
                pass
        except (OSError, ValueError):
            pass
        os._exit(0)

    def watch_windows() -> None:
        # Windows: a thread blocked in a synchronous ReadFile on the stdin pipe stalls other operations on the same
        # handle, and starting a child process (simulation runs, the STEP worker) hung at 0 %. So the pipe is polled
        # with PeekNamedPipe, which never blocks, and a broken pipe (the shell is gone) ends the engine.
        import ctypes
        import msvcrt
        import time
        from ctypes import wintypes
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        peek = k32.PeekNamedPipe
        peek.argtypes = [wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD, wintypes.LPDWORD, wintypes.LPDWORD,
                         wintypes.LPDWORD]
        peek.restype = wintypes.BOOL
        try:
            h = msvcrt.get_osfhandle(sys.stdin.fileno())
        except (OSError, ValueError, AttributeError):
            return                                          # no stdin: nothing to watch
        if k32.GetFileType(wintypes.HANDLE(h)) != 3:        # FILE_TYPE_PIPE; a console or file: blocking reads
            watch()
            return
        avail = wintypes.DWORD()
        while True:
            if not peek(h, None, 0, None, ctypes.byref(avail), None):
                os._exit(0)                                 # ERROR_BROKEN_PIPE: the shell closed or died
            if avail.value:                                 # the shell never writes; drain whatever arrives
                try:
                    os.read(sys.stdin.fileno(), avail.value)
                except OSError:
                    os._exit(0)
            time.sleep(0.5)

    target = watch_windows if os.name == "nt" else watch
    threading.Thread(target=target, daemon=True, name="stdin-eof").start()


def serve(host: str = "127.0.0.1", port: int = 0, token: str | None = None, ui_dir: str | Path | None = None,
          open_path: str | None = None, ready: Callable[[ThreadingHTTPServer, App], None] | None = None,
          exit_with_stdin: bool = False) -> int:
    """Run the server until interrupted (or, with ``exit_with_stdin``, until the parent closes stdin)."""
    if exit_with_stdin:
        exit_on_stdin_eof()
    from suspkin.app import logs
    logs.setup()                                   # the log file (app.logs): what failed, on a machine nobody sees
    app = App(token or secrets.token_urlsafe(24), Path(ui_dir) if ui_dir else None)
    if open_path:
        app.session.open(path=open_path)
    httpd = Server((host, port), make_handler(app))
    httpd.daemon_threads = True
    real_port = httpd.server_address[1]
    print(json.dumps({"event": "listening", "host": host, "port": real_port, "token": app.token,
                      "url": f"http://{host}:{real_port}/#token={app.token}"}), flush=True)
    if ready is not None:
        ready(httpd, app)
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
    return 0


def start_in_thread(token: str = "test", ui_dir: str | Path | None = None) -> tuple[ThreadingHTTPServer, App, int]:
    """Start a server on a free port in a daemon thread (tests). Returns (server, app, port)."""
    app = App(token, Path(ui_dir) if ui_dir else None)
    httpd = Server(("127.0.0.1", 0), make_handler(app))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True).start()
    return httpd, app, httpd.server_address[1]


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - thin CLI
    import argparse
    ap = argparse.ArgumentParser(prog="python -m suspkin serve")
    add_arguments(ap)
    a = ap.parse_args(argv)
    return run(a)


def add_arguments(ap: Any) -> None:
    ap.add_argument("--host", default="127.0.0.1", help="interface (default 127.0.0.1; keep it local)")
    ap.add_argument("--port", type=int, default=0, help="port (default 0: a random free port)")
    ap.add_argument("--token", default=None, help="access token (default: random; printed on start)")
    ap.add_argument("--ui", default=None, help="also serve the built front end from this folder")
    ap.add_argument("--open", dest="open_path", default=None, help="open this project file on start")
    ap.add_argument("--exit-with-stdin", action="store_true",
                    help="exit when stdin closes (the desktop shell's sidecar mode)")


def run(a: Any) -> int:
    if a.host not in ("127.0.0.1", "localhost", "::1"):
        print("refusing to bind a non-local interface", file=sys.stderr)
        return 1
    return serve(a.host, a.port, a.token, a.ui, a.open_path, exit_with_stdin=a.exit_with_stdin)
