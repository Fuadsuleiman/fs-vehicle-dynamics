"""The Simulation workspace's engine side: a setup being edited, background runs with progress and cancel, the run
store, channels, replay frames with the corner poses, comparisons and sweeps (``suspkin.dynamics``).

Routes (wired in ``server.http``; POST bodies and answers are JSON):

==========================  ==========================================================================================
GET  /api/sim/setup          the setup: fields by group with value, unit, source ('setup' | 'car file' | 'assumed'),
                             the tyre summary (model, peak μ; never coefficients), example setups
POST /api/sim/setup          ``{example}`` | ``{path}`` | ``{changes: {dotted key: value}}`` | ``{reset: true}`` |
                             ``{restore: id}`` (undo: back to the state a change replaced; a change answers its id)
POST /api/sim/tyre           ``{path, LMUX?, LMUY?}``: load the user's .tir from their disk (summary only)
POST /api/sim/track          ``{track: spec}`` -> the track geometry for drawing (centreline, edges, timing)
POST /api/sim/run            ``{track: spec, driver?, name?, t_max?}`` -> ``{job}``; progress and ``done`` events
POST /api/sim/cancel         ``{job}``
GET  /api/sim/jobs           running and finished jobs
GET  /api/sim/runs           stored runs
POST /api/sim/channels       ``{id, channels?, optional?, step?}`` -> channel arrays (``optional``: when present), units,
                             summary, timing, events
POST /api/sim/replay         ``{id, fps?}`` -> frames (CG, attitude, bumps, rack, spin) and the corner point tables
POST /api/sim/compare        ``{ids, channels?, x?}`` -> overlays, KPI and setup deltas
POST /api/sim/sweep          ``{key, values, track}`` -> ``{job}`` (parallel runs, each stored)
POST /api/sim/delete         ``{id}``
POST /api/sim/loads*         link loads over a run (``server.sim_loads``)
==========================  ==========================================================================================
"""
from __future__ import annotations

import copy
import os
import re
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Mapping, Callable

import numpy as np

from suspkin.dynamics.labels import label as field_label, run_label, value_text
from suspkin.server import sim_powertrain as _pt
from suspkin.server.session import FAMILY, LINKS, NoRoute, SessionError, data_dir, finite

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
    ("Anti-roll bars", "arb.front.at_bar_Nm_per_deg", "Front ARB at the bar", "Nm/deg", "number", None),
    ("Anti-roll bars", "arb.rear.at_bar_Nm_per_deg", "Rear ARB at the bar", "Nm/deg", "number", None),
    ("Stops", "stops.front.bump_gap_mm", "Front bump-stop gap (damper)", "mm", "number", None),
    ("Stops", "stops.rear.bump_gap_mm", "Rear bump-stop gap (damper)", "mm", "number", None),
    ("Stops", "stops.front.bump_rate_N_per_mm", "Front bump-stop rate", "N/mm", "number", None),
    ("Stops", "stops.rear.bump_rate_N_per_mm", "Rear bump-stop rate", "N/mm", "number", None),
    ("Aero", "aero.ClA_m2", "ClA", "m²", "number", None),
    ("Aero", "aero.CdA_m2", "CdA", "m²", "number", None),
    ("Aero", "aero.front_split", "Downforce on the front axle", "-", "number", None),
    ("Tyre", "tyre.file", "Tyre file (.tir, MF 5.2 or MF 6.1)", "", "file", None),
    ("Tyre", "tyre.LMUX", "Track grip scaling LMUX", "-", "number", None),
    ("Tyre", "tyre.LMUY", "Track grip scaling LMUY", "-", "number", None),
    # MF 6.1 tyres only (describe() leaves it out for an MF 5.2 tyre)
    ("Tyre", "tyre.pressure_kPa", "Inflation pressure (blank: the file's)", "kPa", "number", None),
    # the tyre thermal model: the switch always, its values while it is on
    ("Tyre", "tyre.thermal.enabled", "Tyre thermal model", "", "bool", None),
    ("Tyre", "tyre.thermal.heat_capacity_J_per_K", "Heat capacity", "J/K", "number", None),
    ("Tyre", "tyre.thermal.heating_share", "Share of slip power heating the tyre", "-", "number", None),
    ("Tyre", "tyre.thermal.cooling_W_per_K", "Cooling at rest", "W/K", "number", None),
    ("Tyre", "tyre.thermal.cooling_W_per_K_per_mps", "Cooling per m/s", "W/K", "number", None),
    ("Tyre", "tyre.thermal.ambient_C", "Ambient temperature", "°C", "number", None),
    ("Tyre", "tyre.thermal.initial_C", "Tyre start temperature", "°C", "number", None),
    *_pt.FIELDS,                                   # motors, battery, regen, traction control, torque vectoring
    ("Brakes", "brakes.max_total_torque_Nm", "Brake torque, all wheels", "Nm", "number", None),
    ("Brakes", "brakes.bias_front", "Brake bias front", "-", "number", None),
]
# vehicle-model extensions (dynamics.ext): compliance, steering system, aero map
FIELDS += [
    ("Compliance", "compliance.enabled", "Compliance (off: rigid kinematics)", "", "bool", None),
    ("Compliance", "compliance.corners", "Corner compliance (links, rod ends, bearings)", "", "bool", None),
    ("Compliance", "compliance.steering_system", "Steering column and rack mounting", "", "bool", None),
    ("Compliance", "compliance.chassis_torsion_Nm_per_deg", "Chassis torsion (blank: rigid)", "Nm/deg", "number", None),
    ("Compliance", "compliance.steering.column_Nm_per_deg", "Steering column", "Nm/deg", "number", None),
    ("Compliance", "compliance.steering.rack_mount_N_per_mm", "Rack mounting", "N/mm", "number", None),
    ("Compliance", "compliance.front.rod_end_radial_N_per_mm", "Front rod ends, radial", "N/mm", "number", None),
    ("Compliance", "compliance.front.inboard_bearing_radial_N_per_mm", "Front inboard bearings", "N/mm", "number", None),
    ("Compliance", "compliance.front.ball_joint_radial_N_per_mm", "Front ball joints", "N/mm", "number", None),
    ("Compliance", "compliance.front.bracket_N_per_mm", "Front chassis brackets", "N/mm", "number", None),
    ("Compliance", "compliance.rear.rod_end_radial_N_per_mm", "Rear rod ends, radial", "N/mm", "number", None),
    ("Compliance", "compliance.rear.inboard_bearing_radial_N_per_mm", "Rear inboard bearings", "N/mm", "number", None),
    ("Compliance", "compliance.rear.ball_joint_radial_N_per_mm", "Rear ball joints", "N/mm", "number", None),
    ("Compliance", "compliance.rear.bracket_N_per_mm", "Rear chassis brackets", "N/mm", "number", None),
    ("Steering", "steering.c_factor_mm_per_rev", "C-factor (rack per wheel turn)", "mm/rev", "number", None),
    ("Steering", "steering.rack_friction_N", "Rack friction", "N", "number", None),
    ("Steering", "steering.power_assist", "Power assist share", "-", "number", None),
    ("Aero", "aero.map", "Aero map file (blank: constant)", "", "text", None),
]

TRACKS = [{"kind": "accel", "label": "FS acceleration (75 m)"}, {"kind": "skidpad", "label": "FS skidpad"},
          {"kind": "points", "label": "Autocross (drawn or CSV)"}, {"kind": "csv", "label": "Centreline CSV file"},
          {"kind": "endurance", "label": "Endurance (closed course, laps)"},
          {"kind": "step_steer", "label": "Step steer"}, {"kind": "ramp_steer", "label": "Ramp steer"},
          {"kind": "circle", "label": "Constant radius"}, {"kind": "bump", "label": "Single-wheel bump"},
          {"kind": "kerb", "label": "Kerb strike"}, {"kind": "sine", "label": "Sine road"},
          {"kind": "straight", "label": "Straight (road features)"}, {"kind": "rig4", "label": "4-post rig"}]


def _manoeuvre_tracks() -> list[dict[str, Any]]:
    """The handling manoeuvres (dynamics.manoeuvres) for the track list, each with its fields."""
    from suspkin.dynamics.manoeuvres import ABOUT, FIELDS, KINDS
    return [{"kind": k, "label": label, "group": "Handling manoeuvres", "about": ABOUT[k],
             "fields": [{"key": key, "label": lab, "unit": unit, "def": d, "min": lo, "max": hi}
                        for key, lab, unit, d, lo, hi in FIELDS[k]]} for k, label in KINDS.items()]


TRACKS += _manoeuvre_tracks()


#: alignment values a sweep can step: readout targets (each solved to its adjuster) and adjuster settings
ALIGN_SWEEP = {"camber_deg": ("camber", "deg"), "toe_deg": ("toe", "deg"), "ride_height_mm": ("ride height", "mm"),
               "caster_deg": ("caster", "deg"), "camber_shim_mm": ("camber shims", "mm"),
               "toe_turns": ("toe link", "turns"), "rod_turns": ("rod length", "turns"),
               "caster_mm": ("caster spacers", "mm")}


#: the courses in data/examples/tracks: file stem -> (label, real, default width in m when the file has none, what
#: to know about it in one line)
COURSES = {
    "autocross_example": ("Example autocross (invented)", False, None, "A made-up course, not any event's."),
    "endurance_example": ("Example closed course (invented)", False, None, "A made-up course, not any event's."),
    "fsg_trackdrive_fssim": ("FS Germany driverless trackdrive, 308 m lap (real cone layout)", True, None,
                             "A real Formula Student course: the cone layout of FS Germany's driverless trackdrive, "
                             "from AMZ Racing's simulator. A short course for driverless cars, not an endurance track."),
    "fsi_trackdrive_fssim": ("FS Italy driverless trackdrive, 217 m lap (real cone layout)", True, None,
                             "A real Formula Student course: the cone layout of Formula SAE Italy's driverless "
                             "trackdrive, from AMZ Racing's simulator. A short course for driverless cars, not an "
                             "endurance track."),
    "silverstone_gp_outline": ("Silverstone Grand Prix circuit, 5.9 km (real outline, no width in the source)", True, 12.0,
                               "The real Grand Prix circuit, not the Formula Student course, which is laid out with "
                               "cones on part of the venue. The source has no width: 12 m is assumed, type your own."),
}


_COURSE_HEADS: dict[tuple[str, int], list[str]] = {}


def _course_head(p: Path) -> list[str]:
    """The comment lines at the top of a course file (read once per version of the file: the list of courses is
    part of every description of the setup)."""
    key = (str(p), p.stat().st_mtime_ns)
    if key not in _COURSE_HEADS:
        head: list[str] = []
        with p.open(encoding="utf-8", errors="replace") as fh:
            for i, ln in enumerate(fh):
                if i >= 12:
                    break
                if ln.startswith("#"):
                    head.append(ln[1:].strip())
        _COURSE_HEADS[key] = head
    return _COURSE_HEADS[key]


def bundled_courses() -> list[dict[str, Any]]:
    out = []
    for p in sorted((data_dir() / "examples" / "tracks").glob("*.csv")):
        label, real, width, note = COURSES.get(p.stem, (p.stem.replace("_", " "), False, None, ""))
        try:
            head = _course_head(p)
        except OSError:
            continue
        out.append({"name": p.stem, "label": label, "path": str(p), "real": real, "width_m": width, "note": note,
                    "about": " ".join(head)})
    return out


def save_traced_track(body: Mapping[str, Any]) -> dict[str, Any]:
    """``POST /api/sim/track_save {path, xy, width_m, name, closed, overwrite}``: a centreline traced in the app (from
    a picture of a course map) written as a centreline CSV the Simulation and Lap time tabs read. ``closed`` repeats
    the first point at the end, which is how a centreline file says it is a circuit."""
    from suspkin.app.saving import SaveError, _refuse_bundled, write_atomic
    from suspkin.dynamics import tracks
    from suspkin.server.http import _full_path
    p = Path(_full_path(body.get("path"), "the track file's path (.csv)"))
    if p.suffix.lower() != ".csv":
        p = p.with_suffix(".csv")
    try:
        _refuse_bundled([p])
    except SaveError as exc:
        raise SessionError(str(exc)) from None
    if p.exists() and not body.get("overwrite"):
        raise SessionError(f"already exist: {p}. Replace it?")
    xy = body.get("xy")
    try:
        pts = [[float(a), float(b)] for a, b in xy]
        w = float(body.get("width_m", 3.0))
    except (TypeError, ValueError):
        raise SessionError("xy must be a list of [x, y] in metres and width_m a number") from None
    if len(pts) < 3 or not all(np.isfinite(pts).ravel()):
        raise SessionError("A track needs at least three points.")
    if not (0.5 <= w <= 60.0):
        raise SessionError("The track width must be between 0.5 and 60 m.")
    if body.get("closed") and (pts[0] != pts[-1]):
        pts.append(list(pts[0]))
    name = " ".join(str(body.get("name") or p.stem).split())[:80]
    try:
        t = tracks.from_points(pts, w, name=name)                  # it must load as a track before it is written
    except ValueError as exc:
        raise SessionError(f"This is not a track yet: {exc}") from None
    lines = [f"# {name}: a centreline traced from a picture in suspkin.",
             "# x, y in metres from the first point (x to the right of the picture, y up); width in metres, the same",
             "# everywhere (typed, not measured). As accurate as the picture, its scale and the clicks.",
             "x,y,width"] + [f"{a:.3f},{b:.3f},{w:.3f}" for a, b in pts]
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        write_atomic(p, "\n".join(lines) + "\n")
    except OSError as exc:
        raise SessionError(f"The track could not be written: {exc}") from None
    return {"path": str(p), "length_m": round(float(t.length), 2), "closed": bool(t.closed), "points": len(pts)}


def _has_pressure(s: Any) -> bool:
    from suspkin.dynamics.lab import has_pressure_terms
    return has_pressure_terms(s)


def thermal_fit(params: Mapping[str, Any]) -> dict[str, Any] | None:
    """Grip against tread temperature from a tyre file that carries the temperature extension of Harsh and Shyrokau
    (Applied Sciences 9(24), 5328, 2019): friction x (1 + T3 dT + T4 dT^2), dT = (T - TREF) / TREF, the mean of the
    lateral (TY3, TY4) and longitudinal (TX3, TX4) pair. Returned as the thermal model's ``grip_curve`` ([[deg C,
    factor], ...]) from 20 to 80 deg C (or the curve's own peak when that is lower): the paper's measurements end
    near 80 deg C and a quadratic says nothing beyond them, so the thermal model holds the curve's end values
    outside. None without TY3, TY4 and TREF."""
    try:
        tref = float(params["TREF"])
        t3 = [float(params[k]) for k in ("TY3", "TX3") if k in params]
        t4 = [float(params[k]) for k in ("TY4", "TX4") if k in params]
    except (KeyError, TypeError, ValueError):
        return None
    if not t3 or not t4 or tref <= 0 or "TY3" not in params or "TY4" not in params:
        return None
    a, b = float(np.mean(t3)), float(np.mean(t4))
    top = 80.0
    if b < 0:
        top = min(top, tref * (1.0 - a / (2.0 * b)))           # the quadratic's peak
    temps = [float(x) for x in np.arange(20.0, top + 1e-9, 10.0)]
    if temps[-1] < top - 1e-6:
        temps.append(round(top, 1))
    curve = []
    for T in temps:
        d = (T - tref) / tref
        curve.append([round(T, 1), round(max(1.0 + a * d + b * d * d, 0.05), 4)])
    return {"TREF_C": tref, "linear": a, "quadratic": b, "curve": curve,
            "note": f"Grip is 1 at {tref:g} °C and follows 1 + {a:g} dT {'+' if b >= 0 else '-'} {abs(b):g} dT², "
                    f"dT = (T - {tref:g}) / {tref:g}, from {curve[0][0]:g} to {curve[-1][0]:g} °C; outside that "
                    "range the curve is held at its end values (the fit was not measured there)."}


def example_setups() -> dict[str, str]:
    out = {}
    for p in sorted((data_dir() / "examples").glob("*/dynamics/*.yaml")):
        try:
            import yaml
            doc = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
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


def _ctx() -> Any:
    """Process start method for the simulation children: spawn (safe beside the server's threads, same on every
    platform)."""
    import multiprocessing as mp
    return mp.get_context("spawn")


def _child_run(raw: dict[str, Any], base: str, spec: dict[str, Any], driver: Any, t_max: float, store: str,
               name: str, q: Any, cancel: Any, meta: dict[str, Any] | None = None, force: bool = False) -> None:
    """Child-process body of one simulation: progress and the result go back through ``q``."""
    import time as _t
    last = [0.0]
    dbg = os.environ.get("SUSPKIN_DEBUG_DIR")          # diagnostics: where a child spends its time (CI, support)
    if dbg:
        import faulthandler
        fh = open(Path(dbg) / f"sim-child-{os.getpid()}.log", "a", encoding="utf-8")  # noqa: SIM115 - lives with the process
        fh.write(f"child started: {name}\n")
        fh.flush()
        # only fatal errors (access violation, abort): periodic dumps of all threads read other threads' frames
        # while they run and crashed the child on Windows (0xC0000005)
        faulthandler.enable(file=fh, all_threads=False)

    def prog(f: float, m: str) -> None:
        now = _t.monotonic()
        if now - last[0] > 0.15 or f >= 1.0:
            last[0] = now
            q.put(("p", f, m))
    from suspkin.dynamics.precheck import GeometryRefused
    try:
        from suspkin.dynamics.sweep import run_one
        res = run_one(raw, base, spec, driver, t_max, store, name, prog, cancel.is_set, meta=meta, force=force)
        q.put(("done", res))
    except GeometryRefused as exc:                     # the words are the message (the app offers "Run anyway")
        q.put(("error", str(exc)))
    except Exception as exc:  # noqa: BLE001 - every failure goes back to the app as a message
        q.put(("error", f"{type(exc).__name__}: {exc}"))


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
        self.mp_cancel: Any = _ctx().Event()
        self.procs: list[Any] = []
        self.started = time.time()

    def to_dict(self) -> dict[str, Any]:
        return {"job": self.id, "kind": self.kind, "name": self.name, "state": self.state, "fraction": self.fraction,
                "message": self.message, "error": self.error, "result": _clean(self.result)}


class SimSession:
    """The Simulation workspace state (thread-safe)."""

    def __init__(self, publish: Callable[[dict[str, Any]], None] | None = None,
                 opened_car: Callable[[], dict[str, Any] | None] | None = None,
                 kin_geometry: Callable[[], dict[str, Any] | None] | None = None,
                 kin_alignment: Callable[[str, str, float], dict[str, Any]] | None = None) -> None:
        self._lock = threading.RLock()
        # (axle, setting or target, value) -> the Kinematics geometry with that alignment value (alignment sweeps)
        self.kin_alignment = kin_alignment
        # the Kinematics car's files and unsaved edits ({files: (front, rear), edits: {axle: {key: xyz}}} or None):
        # a run of that car simulates the edited geometry
        self.kin_geometry = kin_geometry or (lambda: None)
        # the car open in the kinematics workspace ({name, front, rear, project} or None): the setup follows it
        self.opened_car = opened_car or (lambda: None)
        self.car_key: tuple[str, str] | None = None
        self.car_status: dict[str, Any] = {"mode": "example", "message": ""}
        self.publish = publish or (lambda ev: None)
        # every description of the setup carries (session, rev): rev counts the states the setup has had. Answers
        # can reach the page in another order than they were made; the page shows the one with the highest rev,
        # so a read asked before a change never puts the old value back over the new one.
        self._rev = 0
        self.session_id = os.urandom(4).hex()
        self.raw: dict[str, Any] | None = None
        self.raw0: dict[str, Any] | None = None
        # setups kept for undo: id -> the whole setup as it was before a change (the last 60). A change answers with
        # the id of the state it replaced; ``restore`` goes back to one exactly, so the unsaved mark is exact too.
        self._snaps: dict[int, dict[str, Any]] = {}
        self._snap_n = 0
        self.base_dir: Path | None = None
        self.source = ""
        self.jobs: dict[str, Job] = {}
        self._car_cache: dict[str, Any] = {}
        self._tyre_info: dict[str, Any] | None = None
        self._ctx = _ctx()

    # ------------------------------------------------------------------ setup
    def _ensure(self) -> None:
        self._sync_car()
        if self.raw is None:
            ex = example_setups()
            if not ex:
                raise SessionError("no example dynamics setup is bundled")
            self.load_setup(path=next(iter(ex.values())), _keep_status=True)

    @staticmethod
    def _key(front: Any, rear: Any) -> tuple[str, str]:
        return (str(Path(str(front)).resolve()), str(Path(str(rear)).resolve()))

    def _sync_car(self, force: bool = False) -> None:
        """Follow the car opened in the kinematics workspace: its bundled dynamics setup when one names the same
        hardpoint files, otherwise a setup built from its own files (everything they do not give is assumed); a
        topology the simulator cannot drive falls back to the generic example car, and the status says so."""
        try:
            oc = self.opened_car()
        except Exception:  # noqa: BLE001 - no kinematics session: keep the current setup
            oc = None
        if not oc or not oc.get("front") or not oc.get("rear"):
            return
        key = self._key(oc["front"], oc["rear"])
        # the check and the rebuild under one lock: a concurrent request (the dirty state, the setup) waits for the
        # new setup instead of reading the old one
        with self._lock:
            if key == self.car_key and not force:
                return
            before = self.car_key
            try:
                self._build_for_car(oc, key)
            except BaseException:
                self.car_key = before                      # try again on the next request
                raise

    def _build_for_car(self, oc: dict[str, Any], key: tuple[str, str]) -> None:
        from suspkin.dynamics.setup import car_unsupported, load_setup, setup_for_car, setup_from_dict
        name = str(oc.get("name") or Path(str(oc["front"])).stem)
        with self._lock:
            self.car_key = key
            # a setup saved with the car (<project stem>.dynsetup.yaml beside its project file), then the bundled ones
            own: list[str] = []
            if oc.get("project"):
                pp = Path(str(oc["project"]))
                own = [str(x) for x in [pp.with_name(f"{pp.stem}.dynsetup.yaml")] if x.is_file()]
            why = car_unsupported(oc["front"], oc["rear"])
            for o in own:
                # the setup saved with this project is used whatever car it names: the car itself, or the generic
                # car it fell back to (a topology the simulator cannot drive, or the user's choice)
                try:
                    s = load_setup(o)
                except Exception:  # noqa: BLE001 - a broken saved setup: fall through to the usual choice
                    continue
                self.load_setup(path=o, _keep_status=True)
                if self._key(*s.car_key_files) == key:
                    self.car_status = {"mode": "car", "name": name, "opened": name, "bundled": False,
                                       "message": f"{name}: its dynamics setup '{s.name}' ({Path(o).name})"}
                else:
                    self.car_status = {"mode": "generic", "name": self._car_name(s), "opened": name,
                                       **({"unsupported": why} if why else {}),
                                       "message": f"{name}: the setup saved with it ({Path(o).name}) simulates "
                                                  f"{self._car_name(s)}" + (f", because {name} cannot be simulated: "
                                                                             f"{why}" if why else "") + "."}
                return
            for ex_path in list(example_setups().values()):
                try:
                    s = load_setup(ex_path)
                except Exception:  # noqa: BLE001
                    continue
                if self._key(*s.car_key_files) == key:
                    self.load_setup(path=ex_path, _keep_status=True)
                    self.car_status = {"mode": "car", "name": name, "opened": name, "bundled": True,
                                       "message": f"{name}: its dynamics setup '{s.name}'"}
                    return
            if why:
                self._load_generic()
                self.car_status = {"mode": "generic", "name": "generic FS car", "opened": name, "unsupported": why,
                                   "message": f"{name} cannot be simulated: {why}. Using the generic example car."}
                return
            raw = setup_for_car(oc["front"], oc["rear"], name, oc.get("project"))
            base = Path(str(oc.get("project") or oc["front"])).resolve().parent
            setup_from_dict(raw, base, name)                    # validates
            self.raw, self.raw0 = raw, copy.deepcopy(raw)
            self.base_dir, self.source = base, f"{name} (built from the car files)"
            self._tyre_info = None
            self.car_status = {"mode": "car", "name": name, "opened": name,
                               "message": f"{name}: built from its hardpoint files; values they do not give are assumed"}

    def _load_generic(self) -> None:
        ex = example_setups()
        if not ex:
            raise SessionError("no example dynamics setup is bundled")
        self.load_setup(path=ex.get("generic_fs_car/baseline") or next(iter(ex.values())), _keep_status=True)

    def use_car(self, which: str) -> dict[str, Any]:
        """``generic``: simulate the generic example car instead of the opened one; ``opened``: back to the opened car."""
        oc = None
        try:
            oc = self.opened_car()
        except Exception:  # noqa: BLE001
            pass
        name = str((oc or {}).get("name") or "the opened car")
        if which == "generic":
            self._load_generic()
            if oc and oc.get("front") and oc.get("rear"):
                self.car_key = self._key(oc["front"], oc["rear"])
            self.car_status = {"mode": "generic", "name": "generic FS car", "opened": name,
                               "message": f"Using the generic example car, not {name}."}
        elif which == "opened":
            self._sync_car(force=True)
        else:
            raise SessionError("car must be 'generic' or 'opened'")
        return self.describe()

    def load_setup(self, path: str | None = None, example: str | None = None, _keep_status: bool = False) -> dict[str, Any]:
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
            self._snaps.clear()                               # another setup: its changes are not this one's to undo
            self.raw = yaml.safe_load(p.read_text(encoding="utf-8"))
            self.raw0 = copy.deepcopy(self.raw)
            self.base_dir = p.parent
            self.source = str(p)
            self._tyre_info = None
            if not _keep_status:
                # the user's own choice: the opened car no longer replaces it
                self.car_status = {"mode": "file", "name": s.name, "message": ""}
                try:
                    oc = self.opened_car()
                    if oc and oc.get("front") and oc.get("rear"):
                        self.car_key = self._key(oc["front"], oc["rear"])
                except Exception:  # noqa: BLE001
                    pass
        return self.describe(s) if not _keep_status else {}

    def setup(self) -> Any:
        from suspkin.dynamics.setup import setup_from_dict
        self._ensure()
        assert self.raw is not None
        assert self.raw is not None and self.base_dir is not None
        return setup_from_dict(self.raw, self.base_dir, self.source)

    def _snap(self) -> int | None:
        """Keep the setup as it is now, for undo; its id (None with no setup yet)."""
        with self._lock:
            if self.raw is None:
                return None
            self._snap_n += 1
            self._snaps[self._snap_n] = {"raw": copy.deepcopy(self.raw), "car_key": self.car_key, "source": self.source}
            while len(self._snaps) > 60:
                self._snaps.pop(next(iter(self._snaps)))
            return self._snap_n

    def restore(self, snap_id: Any) -> dict[str, Any]:
        """Go back to a kept setup (undo and redo of setup changes). Answers like a change: the setup's description
        with ``undo``, the id of the state this replaced. Refused once the setup was replaced as a whole (another
        car, another setup file), because the kept state belongs to that other setup."""
        from suspkin.dynamics.setup import setup_from_dict
        self._ensure()
        try:
            snap = self._snaps.get(int(snap_id))
        except (TypeError, ValueError):
            snap = None
        if snap is None or snap["car_key"] != self.car_key or snap["source"] != self.source:
            raise SessionError("This step can no longer be undone: the setup was replaced since.")
        s = setup_from_dict(copy.deepcopy(snap["raw"]), self.base_dir, self.source)
        back = self._snap()
        with self._lock:
            self.raw = copy.deepcopy(snap["raw"])
            self._tyre_info = None
        out = self.describe(s)
        out["undo"] = back
        return out

    @property
    def raw(self) -> dict[str, Any] | None:
        return self._raw

    @raw.setter
    def raw(self, value: dict[str, Any] | None) -> None:
        self._raw = value
        self._rev += 1                                        # a new state of the setup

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
        # an edited value is the user's own: it no longer carries the file's "assumed" mark
        na = raw.setdefault("not_assumed", [])
        for k in changes:
            base = k.rsplit(".", 1)[0] if k.split(".")[-1].isdigit() else k
            if base not in na:
                na.append(base)
        s = setup_from_dict(raw, self.base_dir, self.source)      # validates before keeping
        with self._lock:
            back = self._snap()
            self.raw = raw
            rev = self._rev
            if any(k.startswith("tyre.") for k in changes):
                self._tyre_info = None
        out = self.describe(s, rev)
        out["undo"] = back                                    # the state this change replaced (``restore``)
        return out

    def describe(self, s: Any = None, rev: int | None = None) -> dict[str, Any]:
        if s is None:
            self._ensure()
            rev = self._rev                                   # the state read next is this one or a newer one
            s = self.setup()
        elif rev is None:
            rev = self._rev
        fields = []
        tyre = self.tyre_info(s)
        thermal_on = bool((s.values.get("tyre", {}).get("thermal") or {}).get("enabled"))
        for group, key, label, unit, kind, opts in FIELDS:
            if key == "tyre.pressure_kPa" and not _has_pressure(s):
                continue                                   # only a file with pressure terms answers to it
            if key.startswith("tyre.thermal.") and key != "tyre.thermal.enabled" and not thermal_on:
                continue
            base = key.rsplit(".", 1)[0] if key.split(".")[-1].isdigit() else key
            try:
                v = s.get(key)
            except KeyError:
                v = None
            src = s.sources.get(base, "setup")
            fields.append({"group": group, "key": key, "label": label, "unit": unit, "kind": kind, "options": opts,
                           "value": v, "source": src})
        for f in fields:
            if f["key"] == "aero.map" and isinstance(f["value"], dict):
                f["value"] = "(inline map in the setup file)"
        from suspkin.cad.pick.assume import file_assumptions
        car_assumed = file_assumptions(s.front_file, s.rear_file)
        return _clean({"name": s.name, "source": self.source, "session": self.session_id, "rev": rev,
                       "fields": fields, "assumed": s.assumed,
                       "links": self._links(s), "aero": self._aero_info(s), "car_assumed": car_assumed,
                       "assumed_labels": [f"{field_label(k)} ({value_text(k, s.get(k))})" for k in s.assumed]
                       + [f"car: {a}" for a in car_assumed],
                       "car": {"front": str(s.front_file), "rear": str(s.rear_file), "name": self._car_name(s),
                               **self.car_status}, "tyre": tyre,
                       "examples": example_setups(), "tracks": TRACKS, "tyres": self.bundled_tyres(), "courses": bundled_courses(), "powertrain": self._powertrain(s),
                       "geometry": self.geometry(s), "sweep_fields": self._alignment_fields(s),
                       "grip_note": "Rig (belt) grip is usually higher than a track surface's: LMUX and LMUY scale "
                                    "the tyre's peak friction to the track (1.0 = as measured)."})

    def _alignment_fields(self, s: Any) -> list[dict[str, Any]]:
        """Alignment values a sweep can step (``alignment.<axle>.<key>``), when this setup is for the Kinematics car:
        the readout targets (each step solved to its adjuster) and the adjuster settings themselves."""
        kg = self._kin()
        if not kg or self.kin_alignment is None:
            return []
        files = [str(Path(str(f)).resolve()) for f in s.car_key_files]
        if list(self._key(*kg["files"])) != files:
            return []
        cur = ((kg.get("alignment") or {}).get("current") or {})
        out = []
        for ax in ("front", "rear"):
            for key, (label, unit) in ALIGN_SWEEP.items():
                if key.startswith("caster") and "caster_mm" not in (cur.get(ax) or {}):
                    continue                               # caster spacers only when the axle declares them
                out.append({"group": "Alignment", "key": f"alignment.{ax}.{key}", "label": f"{ax.capitalize()} {label}",
                            "unit": unit, "kind": "number", "options": None,
                            "value": (cur.get(ax) or {}).get(key), "source": "alignment"})
        return out

    def _powertrain(self, s: Any) -> dict[str, Any]:
        """The powertrain at a glance (envelope, pack) for the setup panel (sim_powertrain)."""
        from suspkin.server.sim_powertrain import powertrain_view
        return powertrain_view(s)

    def _links(self, s: Any) -> dict[str, Any]:
        """Per axle, the corner's two-force links and what their ends are (rod ends or inboard bearings), with the
        per-link stiffness overrides of the setup (``compliance.<axle>.links``), for the per-link editor."""
        key = (str(s.front_file), str(s.rear_file))
        cache = getattr(self, "_links_cache", None)
        if cache is None or cache[0] != key:
            from suspkin.dynamics.elasto import _corner_model
            out: dict[str, Any] = {}
            for ax, path in (("front", s.front_file), ("rear", s.rear_file)):
                try:
                    m = _corner_model(Path(path))
                    from suspkin.compliance.generic import compliant_corner
                    from suspkin.outputs.pose import solve_pose
                    cc = compliant_corner(m, solve_pose(m).q, __import__("suspkin.compliance.model", fromlist=["x"])
                                          .CompliantSpec(), hold="wheel_centre_z", spring_rate=1.0)
                    rows = []
                    for e in cc.elements:
                        if e.kind != "member" or e.name in ("spring_damper",):
                            continue
                        kinds = [nm for nm, _ in e.parts]
                        end = "inboard bearing" if any("inboard bearing" in k for k in kinds) else (
                            "rod ends" if any("rod end" in k for k in kinds) else "link")
                        rows.append({"name": e.name, "label": e.name.replace("_", " ").capitalize(), "end": end})
                    out[ax] = rows
                except Exception:  # noqa: BLE001 - a topology the editor cannot list: no per-link rows
                    out[ax] = []
            cache = (key, out)
            self._links_cache = cache
        res = {}
        for ax, rows in cache[1].items():
            try:
                ov = s.get(f"compliance.{ax}.links") or {}
            except KeyError:
                ov = {}
            res[ax] = [{**r, "values": dict(ov.get(r["name"], {}) or {})} for r in rows]
        return res

    def _aero_info(self, s: Any) -> dict[str, Any]:
        from suspkin.dynamics.aeromap import AeroMapError, load_map_doc, parse_map
        try:
            doc, src = load_map_doc(s.get("aero.map"), Path(s.base_dir))
            if doc is None:
                return {"kind": "constant"}
            m = parse_map(doc, 1.53)
            return {"kind": "map", "source": src, "points": [len(m["u"]), len(m["w"])],
                    "front_mm": [float(m["u"][0]), float(m["u"][-1])], "rear_mm": [float(m["w"][0]), float(m["w"][-1])],
                    "ClA": m["z"][:, :, 0].tolist(), "front_axis": m["u"].tolist(), "rear_axis": m["w"].tolist()}
        except (AeroMapError, KeyError) as exc:
            return {"kind": "error", "error": str(exc)}

    def _car_name(self, s: Any) -> str:
        """The name of the car the setup simulates (its project's name, or its hardpoint files')."""
        car = (s.raw or {}).get("car") or {}
        if car.get("project"):
            try:
                from suspkin.app.project import load_project
                pp = Path(str(car["project"]))
                return str(load_project(pp if pp.is_absolute() else Path(s.base_dir) / pp).name)
            except Exception:  # noqa: BLE001
                pass
        f, r = Path(str(s.front_file)), Path(str(s.rear_file))
        return f"{f.parent.name}/{f.name}, {r.name}"

    def tyre_info(self, s: Any = None) -> dict[str, Any]:
        from suspkin.tyre import TyreFileError, load_tyre
        if self._tyre_info is not None:
            return self._tyre_info
        s = s or self.setup()
        path = s.resolve_path(s.get("tyre.file"))
        try:
            pk = s.values.get("tyre", {}).get("pressure_kPa")
            t = load_tyre(path, {"LMUX": float(s.get("tyre.LMUX")), "LMUY": float(s.get("tyre.LMUY"))},
                          pressure_Pa=None if pk in (None, "") else float(pk) * 1e3)
            info = t.summary()
            info["file"] = str(path)
            info["synthetic"] = "synthetic" in Path(str(path)).name.lower()
            head = " ".join(t.tir.header_comments)
            if "PUBLISHED TYRE" in head:
                # a tyre from the open literature (data/tyres/README.md): say whose, in the app
                cite = head.split("PUBLISHED TYRE:", 1)[1].split("What was changed", 1)[0]
                info["published"] = " ".join(cite.replace("!:COMMENT:", " ").replace(":COMMENT:", " ").split())
            info["warnings"] = list(info.get("warnings") or []) + self._radius_warning(s, float(t.R0), float(t.Cz))
            fit = thermal_fit(t.tir.params)
            if fit is not None:
                info["thermal_fit"] = fit
        except (TyreFileError, OSError, ValueError) as exc:
            info = {"error": str(exc), "file": str(path)}
        self._tyre_info = _clean(info)
        return self._tyre_info

    def _radius_warning(self, s: Any, r0: float, cz: float) -> list[str]:
        """A tyre whose radius is not the wheel the car was drawn for: the model stands the car on the tyre, so the
        body sits lower or higher than the hardpoints say, and the ground clearance and the CG height go with it."""
        try:
            from suspkin.model.hardpoints import load_hardpoints
            # the drawn height is read from the hardpoint files once per version of them: this runs with every
            # description of the setup, and reading two YAML files each time was most of its cost
            key = tuple((str(f), Path(f).stat().st_mtime_ns) for f in (s.front_file, s.rear_file))
            cache = getattr(self, "_drawn_wc", None)
            if cache is None or cache[0] != key:
                hs = []
                for f in (s.front_file, s.rear_file):
                    for c in load_hardpoints(f).corners.values():
                        wc = float(np.asarray(c.points["WC"]).ravel()[2])
                        cp = c.points.get("CP") if hasattr(c.points, "get") else None
                        hs.append(wc - (float(np.asarray(cp).ravel()[2]) if cp is not None else 0.0))
                cache = self._drawn_wc = (key, float(np.mean(hs)))
            drawn = cache[1]                                    # wheel centre above the ground, as drawn (mm)
            loaded = (r0 - float(s.get("mass.total_kg")) * 9.81 / 4.0 / max(cz, 1.0)) * 1e3
        except Exception:  # noqa: BLE001 - no warning without the hardpoints
            return []
        d = loaded - drawn
        if abs(d) < 15.0:
            return []
        return [f"This tyre's loaded radius is about {loaded:.0f} mm, but the car is drawn with its wheel centres "
                f"{drawn:.0f} mm above the ground: on this tyre the car sits {abs(d):.0f} mm "
                f"{'lower' if d < 0 else 'higher'} than drawn, and the ground clearance and CG height move with it. "
                "Use a tyre of the car's own wheel size, or a car drawn for this tyre."]

    def bundled_courses(self) -> list[dict[str, Any]]:
        """The courses that come with suspkin (data/examples/tracks): name, label, path, whether it is a real one,
        and the first lines of its own header (where it is from)."""
        return bundled_courses()

    def bundled_tyres(self) -> list[dict[str, Any]]:
        """The tyre files that come with suspkin (data/tyres): name, label, whether it is synthetic or published."""
        out = []
        for p in sorted((data_dir() / "tyres").glob("*.tir")):
            try:
                head = " ".join(ln[10:].strip() for ln in p.read_text(encoding="utf-8", errors="replace").splitlines()[:12]
                                if ln.startswith("!:COMMENT:"))
            except OSError:
                continue
            synthetic = "synthetic" in p.name.lower()
            label = (head.split("PUBLISHED TYRE:", 1)[1].split(".", 1)[0].strip() if "PUBLISHED TYRE:" in head else
                     ("Synthetic generic FS tyre, MF 6.1 (invented, with pressure terms)" if "mf61" in p.name.lower()
                      else "Synthetic generic FS tyre, MF 5.2 (invented)") if synthetic else p.stem)
            out.append({"name": p.stem, "label": label[0].upper() + label[1:], "synthetic": synthetic,
                        "published": "PUBLISHED TYRE:" in head})
        return out

    def load_bundled_tyre(self, name: str) -> dict[str, Any]:
        p = data_dir() / "tyres" / f"{name}.tir"
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", str(name)) or not p.is_file():
            raise SessionError(f"no bundled tyre '{name}' (known: {', '.join(t['name'] for t in self.bundled_tyres())})")
        return self.load_tyre(str(p))

    def use_thermal_fit(self) -> dict[str, Any]:
        """Switch the tyre thermal model on with the tyre file's own grip against temperature (``thermal_fit``)."""
        fit = self.tyre_info().get("thermal_fit")
        if not fit:
            raise SessionError("This tyre file has no temperature fit (TY3, TY4, TREF).")
        return self.change({"tyre.thermal.enabled": True, "tyre.thermal.grip_curve": fit["curve"]})

    def load_tyre(self, path: str, lmux: float | None = None, lmuy: float | None = None) -> dict[str, Any]:
        from suspkin.tyre import load_tir
        p = Path(path).expanduser().resolve()
        load_tir(p, accept_mf61=True)                       # raises a clear error for a bad or unsupported file
        ch: dict[str, Any] = {"tyre.file": str(p)}
        if lmux is not None:
            ch["tyre.LMUX"] = float(lmux)
        if lmuy is not None:
            ch["tyre.LMUY"] = float(lmuy)
        return self.change(ch)

    # ------------------------------------------------------------------ tracks
    def track(self, spec: dict[str, Any]) -> dict[str, Any]:
        from suspkin.server.sim_powertrain import track_view
        return track_view(self, spec)

    # ------------------------------------------------------------------ the geometry a run simulates
    def _kin(self) -> dict[str, Any] | None:
        try:
            return self.kin_geometry()
        except Exception:  # noqa: BLE001 - no kinematics session: the setup's files as saved
            return None

    def geometry(self, s: Any = None, kg: dict[str, Any] | None = None) -> dict[str, Any]:
        """Which geometry a run of the current setup simulates: {edited, car_files, edits, label}. With unsaved
        Kinematics edits on the setup's own car, the edited geometry (``_geometry_raw`` snapshots it); otherwise the
        hardpoint files the setup names, as saved."""
        s = s or self.setup()
        kg = self._kin() if kg is None else kg
        files = [str(Path(str(f)).resolve()) for f in s.car_key_files]
        names = f"{Path(files[0]).name}, {Path(files[1]).name}"
        edits = {ax: dict(e) for ax, e in ((kg or {}).get("edits") or {}).items() if e}
        same = bool(kg) and list(self._key(*kg["files"])) == files
        al = (kg or {}).get("alignment") or {}
        pe = {ax: list(v) for ax, v in ((kg or {}).get("point_edits") or {}).items() if v} if kg and \
            "point_edits" in kg else {ax: sorted(e) for ax, e in edits.items()}
        unsaved = bool((kg or {}).get("unsaved_car_data"))
        if same and (edits or unsaved):
            if not edits:
                lab = f"the saved hardpoint files ({names}) with the Kinematics car's unsaved project data"
                if al.get("unlinked_right"):
                    lab += (f"; symmetric approximation: {', '.join(al['unlinked_right'])} set on its own, the "
                            "simulation uses each axle's left corner setting for both sides")
                return {"edited": True, "car_files": files, "edits": {}, "alignment": None, "label": lab}
            parts = []
            if al.get("aligned"):
                parts.append(f"the alignment setup '{al.get('setup')}' ({al.get('label')})")
            if pe:
                moved = "; ".join(f"{ax} {', '.join(sorted(e))}" for ax, e in pe.items())
                parts.append(f"the unsaved edits ({moved})")
            if not al.get("aligned"):
                label = f"the Kinematics geometry with its unsaved edits ({moved}), not the saved files {names}"
            else:
                label = "the Kinematics geometry with " + " and ".join(parts) + f", not the CAD files {names}"
            if al.get("unlinked_right"):
                label += (f"; symmetric approximation: {', '.join(al['unlinked_right'])} set on its own, the "
                          "simulation uses each axle's left corner setting for both sides")
            return {"edited": True, "car_files": files, "edits": edits, "label": label,
                    "alignment": {k: al.get(k) for k in ("setup", "label", "unlinked_right")} if al.get("aligned")
                    else None}
        label = f"the saved hardpoint files ({names})"
        if al.get("setup") and same:
            label += f", alignment setup '{al['setup']}' (every adjuster as CAD)"
        if edits and not same:
            label += "; the unsaved Kinematics edits and the alignment setup are not simulated, because this setup is " \
                     "for another car"
        return {"edited": False, "car_files": files, "edits": {}, "label": label}

    def _geometry_raw(self, raw: dict[str, Any], kg: dict[str, Any] | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
        """The run's setup document and its geometry statement. With unsaved Kinematics edits on the setup's car, the
        car is pointed at a snapshot of the edited hardpoint files (and of the project file the setup names), kept in
        the run store so a replay or the link loads rebuild the same car; the corner-map cache is keyed on the
        files' bytes, so on the edited geometry."""
        import hashlib

        from suspkin.app.project import load_project
        from suspkin.app.saving import (check_hardpoint_text, hardpoints_with_edits, header, project_document,
                                        project_text, rebase_hardpoint_text, write_atomic)
        from suspkin.dynamics.setup import setup_from_dict
        assert self.base_dir is not None
        st = setup_from_dict(raw, self.base_dir, self.source)
        kg = self._kin() if kg is None else kg
        g = self.geometry(st, kg)
        al = (kg or {}).get("alignment") or {}
        same = bool(kg) and list(self._key(*kg["files"])) == list(g["car_files"])
        if same and al.get("unlinked_right") and not al.get("symmetric"):
            raise SessionError(al.get("asymmetry") or "an unlinked right corner differs from the left one")
        if not g["edited"] or kg is None:
            return raw, g
        src = {"front": Path(g["car_files"][0]), "rear": Path(g["car_files"][1])}
        texts = {}
        for ax in ("front", "rear"):
            e = (kg.get("edits") or {}).get(ax) or {}
            texts[ax] = hardpoints_with_edits(src[ax], e)[0]
            if e:
                check_hardpoint_text(texts[ax], e, f"{ax} snapshot")
        car = dict(raw.get("car") or {})
        proj = None
        if car.get("project"):
            pp = Path(str(car["project"]))
            pp = pp if pp.is_absolute() else Path(self.base_dir) / pp
            proj = load_project(pp.resolve())
        h = hashlib.sha256()
        for ax in ("front", "rear"):
            h.update(str(src[ax]).encode() + b"\0" + texts[ax].encode() + b"\0")
        if proj is not None and proj.path is not None:
            h.update(str(proj.path).encode() + b"\0" + Path(proj.path).read_bytes())
        import json as _json
        h.update(_json.dumps(kg.get("project_vehicle") or {}, sort_keys=True, default=str).encode())
        d = store_dir() / "geometry" / h.hexdigest()[:16]
        out = {ax: d / f"{ax}.yaml" for ax in ("front", "rear")}
        for ax in ("front", "rear"):
            write_atomic(out[ax], rebase_hardpoint_text(texts[ax], src[ax].parent, d))
        raw = copy.deepcopy(raw)
        if proj is not None:
            pp = d / "project.yaml"
            pdoc = project_document(proj, pp, out)
            pdoc.pop("alignment", None)        # the snapshot files carry the alignment already: never applied twice
            if (kg or {}).get("project_vehicle") is not None:
                pdoc["vehicle"] = dict(kg["project_vehicle"])      # the Kinematics car's car data, saved or not
            write_atomic(pp, project_text(pdoc, pp, header("Project snapshot for a simulation run",
                                                            str(proj.path or ""))))
            raw["car"] = {"project": str(pp)}
        else:
            raw["car"] = {"front": str(out["front"]), "rear": str(out["rear"])}
        # a ride height changed through the rods moves the body, and the sprung mass with it. ``mass.cg_height_mm``
        # is above the ground, so it follows by the sprung share of the move at the CG's place along the wheelbase:
        # dh = [d_front (f M - m_uf) + d_rear ((1 - f) M - m_ur)] / M, f the front weight share, m_u the unsprung
        # mass of each axle (which stays where it is).
        rd = (kg or {}).get("ride_delta_mm") or {}
        df, dr = float(rd.get("front") or 0.0), float(rd.get("rear") or 0.0)
        if abs(df) > 1e-6 or abs(dr) > 1e-6:
            M = float(st.get("mass.total_kg"))
            fw = float(st.get("mass.front_weight_fraction"))
            uf, ur = (float(x) for x in st.get("mass.unsprung_kg"))
            h0 = float(st.get("mass.cg_height_mm"))
            dh = (df * (fw * M - 2.0 * uf) + dr * ((1.0 - fw) * M - 2.0 * ur)) / M
            raw.setdefault("mass", {})["cg_height_mm"] = h0 + dh
            g = {**g, "cg_shift_mm": round(dh, 3),
                 "label": g["label"] + f"; the CG follows the body with the ride height: {h0:.1f} to {h0 + dh:.1f} mm"}
        setup_from_dict(raw, self.base_dir, self.source)            # validates
        return raw, {**g, "snapshot": str(d)}

    # ------------------------------------------------------------------ runs (each in its own process)
    def _spawn(self, job: Job, raw: dict[str, Any], base: str, spec: dict[str, Any], driver: Any, t_max: float,
               name: str, on_progress: Callable[[float, str], None],
               meta: dict[str, Any] | None = None, force: bool = False) -> dict[str, Any] | None:
        """Run one simulation in a child process (so runs and sweeps use every core, not one GIL), forwarding its
        progress; the job's cancel flag stops it within about 0.2 simulated seconds. Returns run_one's result, or None
        when cancelled before it started."""
        import multiprocessing as mp
        import queue as _queue
        if job.cancel.is_set():
            return None
        q = self._ctx.Queue()
        p = self._ctx.Process(target=_child_run, args=(raw, base, spec, driver, t_max, str(store_dir()), name, q,
                                                       job.mp_cancel, meta, force), daemon=True)
        p.start()
        job.procs.append(p)
        result: dict[str, Any] | None = None
        err = ""
        while True:
            if job.cancel.is_set() and not job.mp_cancel.is_set():
                job.mp_cancel.set()
            try:
                kind, *rest = q.get(timeout=0.1)
            except _queue.Empty:
                if p.is_alive():
                    continue
                # The process has ended. It may have sent its result and ended between the wait above and this
                # check (this thread waits for the interpreter while tables are computed): what is still in the
                # queue is read before the run is called lost. Without this a finished run was now and then
                # reported as "ended unexpectedly (exit code 0)".
                try:
                    kind, *rest = q.get(timeout=2.0)
                except _queue.Empty:
                    err = err or f"the simulation process ended unexpectedly (exit code {p.exitcode})"
                    break
            if kind == "p":
                on_progress(float(rest[0]), str(rest[1]))
            elif kind == "done":
                result = rest[0]
                break
            elif kind == "error":
                err = str(rest[0])
                break
        p.join(timeout=5)
        if p.is_alive():
            p.terminate()
        del mp
        if err:
            raise RuntimeError(err)
        return result

    def start_run(self, spec: dict[str, Any], driver: dict[str, Any] | None = None, name: str = "",
                  t_max: float = 120.0, force: bool = False) -> dict[str, Any]:
        """Start a run (a job). The car's hardpoints are checked first (``dynamics.precheck``): a static alignment or
        wheel axis that is not a car's refuses the run here, the bump steer and the corner map in the run's
        process; ``force`` (the app's "Run anyway") runs it, the issues recorded as its first events."""
        from suspkin.dynamics.simulate import T_MAX_LIMIT
        from suspkin.dynamics.sweep import track_from_spec
        self._ensure()
        if not (0.0 < float(t_max) <= T_MAX_LIMIT):
            raise SessionError(f"t_max must be in (0, {T_MAX_LIMIT:g}] s")
        track_from_spec(spec)                              # fail fast on a bad track
        self.setup()                                       # validates the setup before a process starts
        raw, base = copy.deepcopy(self.raw), str(self.base_dir)
        label = run_label(raw, self.raw0 or {}, spec)
        raw, geo = self._geometry_raw(raw)                 # the Kinematics edits of this car are simulated
        if not force:
            from suspkin.dynamics.precheck import GeometryRefused as _GR, check as _check
            from suspkin.dynamics.setup import setup_from_dict
            st = setup_from_dict(raw, base, self.source)
            try:
                _check(setup=st)
            except _GR as exc:
                raise SessionError(str(exc)) from None
        job = Job("run", name or label)
        self.jobs[job.id] = job

        def prog(f: float, m: str) -> None:
            job.fraction, job.message = float(f), m
            self.publish({"type": "progress", "task": f"Simulation: {job.name}", "job": job.id,
                          "fraction": round(float(f), 4), "message": m})

        def work() -> None:
            try:
                prog(0.0, "building the corner maps and the model")
                job.result = self._spawn(job, raw, base, spec, driver, t_max, job.name, prog,
                                         {"geometry": geo, **self._ground_meta(geo)},
                                         **({"force": True} if force else {}))
                job.state = "cancelled" if (job.result is None or job.result.get("status") == "cancelled") else "done"
            except Exception as exc:  # noqa: BLE001 - report every failure to the app
                job.state, job.error = "failed", f"{type(exc).__name__}: {exc}" if not isinstance(exc, RuntimeError) \
                    else str(exc)
            self.publish({"type": "done", "task": f"Simulation: {job.name}", "job": job.id, "ok": job.state == "done",
                          "state": job.state, "message": job.error, "run": (job.result or {}).get("id")})
        threading.Thread(target=work, daemon=True, name=f"sim-{job.id}").start()
        return {"job": job.id, "name": job.name}

    def _ground_meta(self, geo: Mapping[str, Any] | None) -> dict[str, Any]:
        """The open car's clearance points for a run of that car (``ground.simrun``): {ground_clearance} or {}."""
        try:
            kg = self._kin()
            if not kg or not kg.get("ground_clearance"):
                return {}
            files = [str(Path(str(f)).resolve()) for f in (geo or {}).get("car_files") or []]
            if files and list(self._key(*kg["files"])) != files:
                return {}
            return {"ground_clearance": kg["ground_clearance"]}
        except Exception:  # noqa: BLE001 - a run without the clearance channels
            return {}

    def start_sweep(self, key: str, values: list[Any], spec: dict[str, Any], driver: dict[str, Any] | None = None,
                    workers: int | None = None, force: bool = False) -> dict[str, Any]:
        from concurrent.futures import ThreadPoolExecutor

        from suspkin.dynamics.setup import set_value, setup_from_dict
        from suspkin.dynamics.sweep import track_from_spec
        if not key or not isinstance(values, list) or len(values) < 1:
            raise SessionError("a sweep needs a dotted key and a list of values")
        track_from_spec(spec)
        self._ensure()
        assert self.raw is not None
        raws, labels, geos = [], [], []
        kg = self._kin()
        align = key.startswith("alignment.")
        if align:
            parts = key.split(".")
            if len(parts) != 3 or parts[1] not in ("front", "rear") or parts[2] not in ALIGN_SWEEP:
                raise SessionError(f"an alignment sweep key is alignment.<front|rear>.<{'|'.join(ALIGN_SWEEP)}>")
            if self.kin_alignment is None or not kg:
                raise SessionError("an alignment sweep needs the car open in the Kinematics tab")
            alabel, aunit = ALIGN_SWEEP[parts[2]]
        for v in values:
            r = copy.deepcopy(self.raw)
            if align:
                if isinstance(v, bool) or not isinstance(v, (int, float)):
                    raise SessionError("alignment sweep values are numbers")
                kv = self.kin_alignment(parts[1], parts[2], float(v))
                setup_from_dict(r, self.base_dir, self.source)
                labels.append(f"{run_label(r, self.raw0 or {}, spec)}, {parts[1]} {alabel} {float(v):g} {aunit}".strip())
                r, g = self._geometry_raw(r, kv)
                if not g.get("edited"):
                    raise SessionError("an alignment sweep needs this setup to be for the car open in Kinematics")
            else:
                set_value(r, key, v)
                setup_from_dict(r, self.base_dir, self.source)        # validate every value before starting
                labels.append(run_label(r, self.raw0 or {}, spec))
                r, g = self._geometry_raw(r, kg)
            raws.append(r)
            geos.append(g)
        if not force:                                     # the hardpoints of every run, as start_run
            from suspkin.dynamics.precheck import GeometryRefused as _GR, check as _check
            for r in raws:
                st = setup_from_dict(r, self.base_dir, self.source)
                try:
                    _check(setup=st)
                except _GR as exc:
                    raise SessionError(str(exc)) from None
        base = str(self.base_dir)
        if align:
            name = f"{parts[1].capitalize()} {alabel}: " + ", ".join(f"{float(v):g}" for v in values) + f" {aunit}"
        else:
            name = f"{field_label(key)}: " + ", ".join(value_text(key, v) for v in values)
        job = Job("sweep", name)
        self.jobs[job.id] = job
        n = max(1, min(len(values), workers or (os.cpu_count() or 2)))
        done = [0]
        lock = threading.Lock()

        def one(i: int) -> dict[str, Any] | None:
            res = self._spawn(job, raws[i], base, spec, driver, 120.0, labels[i], lambda f, m: None,
                              {"geometry": geos[i]}, **({"force": True} if force else {}))
            with lock:
                done[0] += 1
                job.fraction, job.message = done[0] / len(values), f"{done[0]} of {len(values)} runs"
            self.publish({"type": "progress", "task": f"Sweep: {job.name}", "job": job.id,
                          "fraction": round(job.fraction, 4), "message": job.message})
            return res

        def work() -> None:
            try:
                with ThreadPoolExecutor(max_workers=n) as ex:
                    res = list(ex.map(one, range(len(values))))
                job.result = {"runs": [r for r in res if r is not None],
                              "sweep": {"key": key, "label": (f"{parts[1].capitalize()} {alabel}" if align
                                                              else field_label(key)),
                                        "unit": aunit if align else "",
                                        "values": [v if r is not None else None for v, r in zip(values, res)]}}
                job.state = "cancelled" if job.cancel.is_set() else "done"
                if job.state == "cancelled":
                    full = [r for r in res if r is not None and r.get("status") != "cancelled"]
                    job.message = f"Sweep cancelled after {len(full)} of {len(values)} runs."
            except Exception as exc:  # noqa: BLE001
                job.state, job.error = "failed", str(exc)
            self.publish({"type": "done", "task": f"Sweep: {job.name}", "job": job.id, "ok": job.state == "done",
                          "state": job.state, "message": job.error or (job.message if job.state == "cancelled" else "")})
        threading.Thread(target=work, daemon=True).start()
        return {"job": job.id, "name": job.name}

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

    def channels(self, run_id: str, names: list[str] | None = None, step: int = 1,
                 optional: list[str] | None = None) -> dict[str, Any]:
        from suspkin.dynamics.runs import load_run
        try:
            run, doc = load_run(store_dir(), run_id)
        except KeyError as exc:
            raise SessionError(str(exc)) from exc
        names, optional = _names(names, "channels"), _names(optional, "optional")
        keys = names or list(run.channels)
        keys = list(keys) + [k for k in (optional or []) if k in run.channels and k not in keys]
        bad = [k for k in keys if k not in run.channels]
        if bad:
            raise SessionError(f"unknown channels {bad}")
        st = max(int(step), 1)
        return _clean({"id": run_id, "name": run.name, "status": run.status, "units": {k: run.units.get(k, "")
                                                                                      for k in keys},
                       "channels": {k: run.channels[k][::st] for k in keys}, "summary": run.summary,
                       "timing": run.timing, "events": doc.get("events", []), "perf": run.perf, "meta": run.meta,
                       "setup": {"name": (doc.get("setup") or {}).get("name"),
                                 "assumed": (doc.get("setup") or {}).get("assumed", []),
                                 "car_assumed": (doc.get("setup") or {}).get("car_assumed", [])},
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
        extra: dict[str, Any] = {}
        if "posts" in fr:
            extra["posts_mm"] = fr["posts"][sl]                       # the 4-post rig's post heights
        spec = (run.meta or {}).get("track_spec")
        if isinstance(spec, dict) and spec.get("road"):
            try:
                from suspkin.dynamics.sweep import track_from_spec
                tt = track_from_spec(spec)
                extra["surface"] = tt.surface.grid()
            except Exception:  # noqa: BLE001 - the replay works without the drawn road
                pass
        forces = self._replay_forces(run, car, np.asarray(t[sl], float))
        if forces:
            extra["forces"] = forces
        return _clean({"id": run_id, "name": run.name, "t": t[sl], "X": fr["X"][sl], "q": fr["q"][sl],
                       "s_mm": fr["s"][sl], "rack_mm": fr["rack"][sl], "spin": fr["spin"][sl], "tables": tables,
                       "links": links, "families": FAMILY, "geometry": geo, "meta": run.meta, **extra}, 5)

    @staticmethod
    def _replay_forces(run: Any, car: Any, tf: Any) -> dict[str, Any]:
        """Each tyre's force at each replay frame, for the arrows drawn on the moving car: ``Fx`` along the wheel's
        heading, ``Fy`` to its left, ``Fz`` up (N, FL FR RL RR per frame, the run's channels at the frame times), and
        the tyre's grip at that load, ``cap_x`` and ``cap_y`` (N): the pure-slip peaks of its tyre model, driving or
        braking by the sign of ``Fx``. The app draws ``cap_x`` and ``cap_y`` as the grip ellipse the force arrow
        lives in. A run that kept the loads only (the 4-post rig) gets the loads with no horizontal force and no
        ellipse. Empty when the run kept no tyre loads."""
        ch = getattr(run, "channels", None) or {}
        tc = ch.get("t", ch.get("time"))
        names = ("FL", "FR", "RL", "RR")

        def has(key: str) -> bool:
            return all(f"{key}_{n}" in ch for n in names)
        if tc is None or len(tc) < 2 or len(tf) == 0 or not has("Fz"):
            return {}
        tc = np.asarray(tc, float)

        def at(key: str) -> Any:
            return np.column_stack([np.interp(tf, tc, np.asarray(ch[f"{key}_{n}"], float)) for n in names])
        Fz = np.maximum(at("Fz"), 0.0)
        horizontal = has("Fx") and has("Fy")
        Fx, Fy = (at("Fx"), at("Fy")) if horizontal else (np.zeros_like(Fz), np.zeros_like(Fz))
        out = {"Fx": np.round(Fx, 1), "Fy": np.round(Fy, 1), "Fz": np.round(Fz, 1)}
        if car is not None and horizontal:
            try:
                from suspkin.dynamics.qss import QuasiStatic
                q = QuasiStatic(car)
                grid = np.linspace(0.0, max(float(Fz.max()), 500.0) * 1.05, 16)
                drive, brake, lat = np.zeros(16), np.zeros(16), np.zeros(16)
                for i, f in enumerate(grid[1:], start=1):
                    cx, cy = q.capacity(np.full(4, f), np.zeros(4))
                    cb, _ = q.capacity(np.full(4, f), np.zeros(4), braking=True)
                    drive[i], brake[i], lat[i] = float(cx[0]), float(cb[0]), float(cy[0])
                out["cap_y"] = np.round(np.interp(Fz, grid, lat), 1)
                out["cap_x"] = np.round(np.where(Fx >= 0, np.interp(Fz, grid, drive), np.interp(Fz, grid, brake)), 1)
            except Exception:  # noqa: BLE001 - the arrows are drawn without the grip ellipse
                pass
        return out

    def compare(self, ids: list[str], channels: list[str] | None = None, x: str = "distance") -> dict[str, Any]:
        from suspkin.dynamics.runs import compare
        if not isinstance(ids, list) or len(ids) < 2 or not all(isinstance(i, str) for i in ids):
            raise SessionError("compare needs two or more run ids")
        channels = _names(channels, "channels")
        try:
            return _clean(compare(store_dir(), ids, channels or ["speed", "ay", "roll", "steer"], x))
        except KeyError as exc:
            raise SessionError(str(exc)) from exc

    def delete(self, run_id: str) -> dict[str, Any]:
        from suspkin.dynamics.runs import delete_run
        delete_run(store_dir(), run_id)
        return {"ok": True}


class _NoRoute(NoRoute):
    pass


def _names(v: Any, what: str) -> list[str] | None:
    """A list of channel names from a request (None stays None); anything else is a SessionError (a 400)."""
    if v is None:
        return None
    if not isinstance(v, list) or not all(isinstance(k, str) for k in v):
        raise SessionError(f"{what} must be a list of channel names")
    return v


def _step(v: Any) -> int:
    try:
        return max(int(v), 1)
    except (TypeError, ValueError) as exc:
        raise SessionError("step must be a whole number") from exc


def route(sim: SimSession, method: str, path: str, body: dict[str, Any]) -> Any:
    """Dispatch a /api/sim/* request (LookupError for an unknown route; a missing key is a 400, not a 404)."""
    try:
        return _route(sim, method, path, body)
    except _NoRoute:
        raise
    except KeyError as exc:
        raise SessionError(f"missing or unknown key: {exc}") from exc


def _route(sim: SimSession, method: str, path: str, body: dict[str, Any]) -> Any:
    if method == "POST" and path.startswith("/api/sim/loads"):     # link loads over a run (server.sim_loads)
        from suspkin.server.sim_loads import route_loads
        try:
            return route_loads(sim, method, path, body)
        except NoRoute as exc:
            raise _NoRoute(path) from exc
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
            sim.car_key = None
            sim._snaps.clear()
            return sim.describe()
        if body.get("restore") is not None:
            return sim.restore(body.get("restore"))
        ch = body.get("changes")
        if not isinstance(ch, dict):
            raise SessionError("give {example}, {path} or {changes: {dotted key: value}}")
        return sim.change(ch)
    if path == "/api/sim/car":
        return sim.use_car(str(body.get("use", "")))
    if path == "/api/sim/tyre":
        if body.get("bundled"):
            return sim.load_bundled_tyre(str(body["bundled"]))
        if body.get("thermal_fit"):
            return sim.use_thermal_fit()
        return sim.load_tyre(str(body.get("path", "")), body.get("LMUX"), body.get("LMUY"))
    if path == "/api/sim/track":
        return sim.track(_spec(body))
    if path == "/api/sim/track_save":
        return save_traced_track(body)
    if path == "/api/sim/run":
        return sim.start_run(_spec(body), body.get("driver"), str(body.get("name", "")), float(body.get("t_max", 120.0)),
                             body.get("run_anyway") is True)
    if path == "/api/sim/sweep":
        return sim.start_sweep(str(body.get("key", "")), body.get("values"), _spec(body), body.get("driver"),
                               force=body.get("run_anyway") is True)
    if path == "/api/sim/cancel":
        return sim.cancel(str(body.get("job", "")))
    if path == "/api/sim/channels":
        return sim.channels(str(body.get("id", "")), body.get("channels"), _step(body.get("step", 1)),
                            body.get("optional"))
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

