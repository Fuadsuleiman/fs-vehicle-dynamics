"""One open car for the desktop app: the engine calls behind ``python -m suspkin serve``.

Everything here wraps the existing engine; there is no physics in this module beyond bookkeeping:

* corner poses come from ``suspkin.sweeps.sweep`` (Algorithm C continuation from the design, then the s02-s05
  outputs of ``outputs.pose``), so an exact solve and a row of a precomputed table are the same computation;
* body roll comes from ``suspkin.vehicle.solve_motion`` / ``motion_sweep`` and ``vehicle.outputs``;
* the checker is ``suspkin.diagnostics`` (``diagnose_path`` for an unedited project, so the app shows exactly what
  ``python -m suspkin check`` prints).

Frames and units (s01): ISO 8855 body frame, x forward, y left, z up, mm and degrees. Corner tables are computed on
each axle's left template (reference frame of its hardpoint file) and shifted by the vehicle's axle offset; the
right corner at rack travel r is the mirror (y -> -y) of the left template at -r (the car is symmetric).
"""
from __future__ import annotations

import math
import re
import threading
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable, Mapping

import numpy as np

from suspkin.app.project import Project, load_project, project_from_dict
from suspkin.model.corner import build_corner
from suspkin.model.hardpoints import CornerHardpoints, HardpointFile, load_hardpoints
from suspkin.outputs.motion import wheel_rate
from suspkin.status import Status

ProgressFn = Callable[[float, str], None]

#: corner name -> (axle, side)
CORNERS = {"FL": ("front", "left"), "FR": ("front", "right"), "RL": ("rear", "left"), "RR": ("rear", "right")}

#: readout columns carried by every corner table and exact solve (sweep column names, s12 1d units)
READOUTS = ("bump_mm", "rack_mm", "camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm",
            "motion_ratio", "damper_length_mm", "krc_y_mm", "krc_z_mm", "bump_camber_deg_per_m",
            "bump_steer_deg_per_m", "half_track_change_mm", "residual_inf_mm", "cond_scaled", "iterations",
            # front / side view geometry for the 2D views (template frame; the client adds the axle offset)
            "wc_x_mm", "wc_y_mm", "wc_z_mm", "cp_x_mm", "cp_y_mm", "cp_z_mm", "fvic_y_mm", "fvic_z_mm",
            "fvic_at_infinity", "svic_x_mm", "svic_z_mm", "svic_at_infinity", "swing_arm_slope", "pitch_arm_slope",
            "anti_braking_pct", "anti_driving_pct", "anti_braking_full_share_pct", "anti_driving_full_share_pct")

#: chassis-side (inboard) points: drawn as squares; everything else moves with the wheel or rocker (circles)
INBOARD = {"LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC", "RACK_C"}

#: link family of each point and each link (drawing colours: lower blue, upper green, tie rod ochre, rod/rocker/damper
#: dark grey, upright and wheel neutral)
FAMILY = {"LF": "lower", "LR": "lower", "LBJ": "lower", "UF": "upper", "UR": "upper", "UBJ": "upper",
          "TRI": "tierod", "TRO": "tierod", "RACK_C": "tierod", "PO": "rod", "PI": "rod", "RA1": "rod", "RA2": "rod",
          "RD": "rod", "DC": "rod", "WC": "upright", "SP": "upright", "CP": "upright"}

LINKS = (("LF", "LBJ", "lower"), ("LR", "LBJ", "lower"), ("UF", "UBJ", "upper"), ("UR", "UBJ", "upper"),
         ("TRI", "TRO", "tierod"), ("PO", "PI", "rod"), ("RA1", "RA2", "rocker_axis"), ("PI", "RD", "rocker"),
         ("RD", "DC", "damper"), ("LBJ", "UBJ", "upright"), ("WC", "SP", "spindle"))

#: names of the standard double-wishbone points (when the file carries no provenance labels)
POINT_NAMES = {"LF": "lower front pivot", "LR": "lower rear pivot", "LBJ": "lower ball joint",
               "UF": "upper front pivot", "UR": "upper rear pivot", "UBJ": "upper ball joint",
               "TRI": "tie rod, inboard", "TRO": "tie rod, outboard", "WC": "wheel centre",
               "SP": "spin axis point", "CP": "contact patch", "PO": "rod, wishbone end", "PI": "rod, rocker end",
               "RA1": "rocker pivot", "RA2": "rocker axis point", "RD": "damper, rocker end",
               "DC": "damper, chassis end", "RACK_C": "rack centre"}

#: generic visual tyre when a corner has no wheel spec (drawn and labelled as a default, never used in a result)
DEFAULT_TYRE_WIDTH_MM = 200.0

#: s06 input-check statuses that refuse an edit (the corner would not be a valid model)
REFUSE = {Status.COLLINEAR_POINTS, Status.INPUT_OUT_OF_RANGE, Status.REDUNDANT_CONSTRAINTS}

PRESETS = {"fs": "Formula Student", "club_race": "Club race", "road": "Road"}

#: most rows a corner or roll table may have (as ``visuals.SWEEP_MAX_POSES`` for the clearance sweep): a request
#: for more is refused before any solve, so one call cannot tie up the engine
TABLE_MAX_ROWS = 2001


def _check_rows(what: str, lo: float, hi: float, step: float, unit: str) -> None:
    n = math.floor((hi - lo) / step + 1e-9) + 1
    if n > TABLE_MAX_ROWS:
        raise SessionError(f"a {what} table has at most {TABLE_MAX_ROWS} rows; {lo:g} to {hi:g} {unit} in steps of "
                           f"{step:g} {unit} is {n} rows: use a larger step or a shorter range")


def data_dir() -> Path:
    """The bundled ``data`` folder (examples): next to ``src`` in a checkout, or ``SUSPKIN_DATA``."""
    import os
    env = os.environ.get("SUSPKIN_DATA")
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[3] / "data"


def examples() -> dict[str, dict[str, str]]:
    """Bundled example cars: every ``data/examples/<id>/project.yaml``, id -> {name, path}."""
    import yaml
    out: dict[str, dict[str, str]] = {}
    for p in sorted((data_dir() / "examples").glob("*/project.yaml")):
        try:
            name = str((yaml.safe_load(p.read_text(encoding="utf-8")) or {}).get("name") or p.parent.name)
        except (OSError, yaml.YAMLError):
            continue
        out[p.parent.name] = {"name": name, "path": str(p)}
    return out


def finite(x: Any, nd: int = 9) -> float | None:
    """A JSON-safe float (None for NaN / inf)."""
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


def _arr(a: Any, nd: int = 6) -> list[float | None]:
    return [finite(x, nd) for x in np.asarray(a, float).ravel()]




def _assumed_of(hp: Any) -> dict[str, Any] | None:
    """The corner's assumed steering as it stands for its current points (an edit makes it stale, or drops it when
    the user placed every assumed point): {steering, state, note}, or None."""
    from suspkin.cad.pick.assume import assumed_status
    prov = hp.provenance if isinstance(hp.provenance, dict) else {}
    st = assumed_status(hp.points, prov.get("assumed"))
    return None if st is None else {"steering": st["keys"], "state": st["state"], "note": st["note"],
                                    "changed": st["changed"]}

class SessionError(ValueError):
    """A request the session cannot serve (no car open, unknown corner, bad value); the message is for the user."""


class Superseded(SessionError):
    """Work stopped because what it was for has been replaced (a table of an earlier geometry). Not a fault: the
    server answers 409 and writes no warning."""


class NoRoute(LookupError):
    """No handler for this method and path (the server answers 404). Any other ``LookupError`` (a ``KeyError`` or an
    ``IndexError`` from a handler) is a bad request (400) with its message, never a missing route."""


def _xyz(xyz: Any) -> list[float]:
    """Exactly three finite numbers (a list, tuple or array; never a string, a bool or a scalar), as floats."""
    if isinstance(xyz, np.ndarray):
        xyz = xyz.tolist()
    ok = isinstance(xyz, (list, tuple)) and len(xyz) == 3 and all(
        isinstance(x, (int, float, np.integer, np.floating)) and not isinstance(x, (bool, np.bool_)) for x in xyz)
    if not ok or not all(math.isfinite(float(x)) for x in xyz):
        raise SessionError(f"a point needs exactly three finite numbers [x, y, z] in mm, got {xyz!r}"[:200])
    return [float(x) for x in xyz]


def _left(hf: HardpointFile) -> CornerHardpoints:
    cs = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    return cs[0]


def _with_edits(hf: HardpointFile, edits: Mapping[str, list[float]]) -> HardpointFile:
    """The file with its left corner's points replaced (reference frame, mm); the right corner is then mirrored."""
    if not edits:
        return hf
    hp = _left(hf)
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    for k, v in edits.items():
        pts[k] = np.asarray(v, float)
    return replace(hf, corners={hp.corner_id: replace(hp, points=pts)})


def parse_pose(where: Mapping[str, str], threshold: str = "", title: str = "") -> dict[str, float]:
    """The pose a checker finding names (``where.pose``) as {bump, rack, roll} (mm, mm, deg).

    'bump -25 mm, rack -30 mm' gives those values; a range 'bump -25 … 25 mm' gives its rebound end when the
    finding is about rebound, its bump end when about bump, else the end with the larger magnitude; 'roll ±1°' gives
    +1; 'design' and 'all poses' give the design pose."""
    pose = str(where.get("pose", ""))
    out = {"bump": 0.0, "rack": 0.0, "roll": 0.0}
    num = r"([-+−]?\d+(?:\.\d+)?)"
    text = (threshold + " " + title).lower()
    m = re.search(r"bump\s+" + num + r"\s*(?:…|\.\.\.)\s*" + num, pose)
    if m:
        a, b = (float(x.replace("−", "-")) for x in m.groups())
        if "rebound" in text:
            out["bump"] = min(a, b)
        elif "(bump)" in text or "bump travel" in text:
            out["bump"] = max(a, b)
        else:
            out["bump"] = a if abs(a) > abs(b) else b
    else:
        m = re.search(r"bump\s+" + num, pose)
        if m:
            out["bump"] = float(m.group(1).replace("−", "-"))
    m = re.search(r"rack\s+(±)?" + num, pose)
    if m:
        out["rack"] = float(m.group(2).replace("−", "-"))
    m = re.search(r"roll\s+(±)?" + num, pose)
    if m:
        out["roll"] = float(m.group(2).replace("−", "-"))
    return out


def area_of(check_id: str) -> str:
    """Checker area (the Areas list of the checker panel) of a check id."""
    head = check_id.split(".")[0]
    return {"damper": "Damper and motion ratio", "motion_ratio": "Damper and motion ratio", "steering": "Steering", "assembly": "Assembly and travel",
            "roll_centre": "Roll centre", "geometry": "Camber and geometry", "clearance": "Clearance",
            "anti": "Anti-dive and anti-squat", "loads": "Loads and linkage angles", "input": "Input plausibility",
            "vehicle": "Vehicle roll"}.get(head, head.replace("_", " ").capitalize())


class Session:
    """The open car. Thread-safe: requests run on the HTTP server's threads; ``_lock`` guards the model state and
    every table is computed against a ``generation`` (an edit bumps it, and a table of an older one is dropped)."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.project: Project | None = None
        self.files: dict[str, HardpointFile] = {}
        self.edits: dict[str, dict[str, list[float]]] = {"front": {}, "rear": {}}
        self.generation = 0
        self._tables: dict[tuple, dict[str, Any]] = {}
        self._table_locks: dict[tuple, threading.Lock] = {}
        self._vm: Any = None
        self.last_solve: dict[str, Any] = {}
        self.cad: Any = None                     # visuals.CadParts of the open car (None until loaded)
        self.cad_dirty = False                   # the CAD part-to-body assignment changed since it was loaded or saved
        self._forces_axles: dict[tuple, Any] = {}
        # alignment (server.alignment): the project's adjusters and named setups, the left-template point changes the
        # active setup makes per axle (applied on top of the point edits, never written into the hardpoint files)
        from suspkin.alignment.schema import default_alignment
        self.alignment: dict[str, Any] = default_alignment()
        self.align_points: dict[str, dict[str, list[float]]] = {"front": {}, "rear": {}}
        self.align_error: dict[str, str] = {}
        self.project_dirty = False               # the alignment or the car data changed since it was loaded or saved

    # ------------------------------------------------------------------ open
    def open(self, path: str | None = None, front: str | None = None, rear: str | None = None,
             example: str | None = None, setup: str | None = None) -> dict[str, Any]:
        """Open a project file, a front / rear hardpoint YAML pair or a bundled example; returns ``describe()``.
        ``setup``: the named alignment setup to make active (Compare opens the same car with another setup)."""
        if example:
            ex = examples()
            if example not in ex:
                raise SessionError(f"unknown example '{example}' (known: {sorted(ex)})")
            path = ex[example]["path"]
        if path:
            proj = load_project(path)
        elif front and rear:
            fp, rp = Path(front).resolve(), Path(rear).resolve()
            name = f"{fp.stem} + {rp.stem}"
            proj = project_from_dict({"schema": "suspkin.project/1", "schema_version": 1, "name": name,
                                      "corners": {"front": str(fp), "rear": str(rp)}}, base_dir=fp.parent,
                                     source=name)
        else:
            raise SessionError("give a project file, a front and rear hardpoint file, or an example id")
        files = {ax: load_hardpoints(proj.corners[ax]) for ax in ("front", "rear")}
        import copy
        from suspkin.alignment.schema import default_alignment
        block = copy.deepcopy(proj.alignment) if proj.alignment else default_alignment()
        block.setdefault("setups", {}).setdefault("baseline", {})
        block.setdefault("active", "baseline")
        if setup is not None:
            if setup not in block["setups"]:
                raise SessionError(f"unknown alignment setup '{setup}' (known: {', '.join(block['setups'])})")
            block["active"] = setup
        with self._lock:
            self.project, self.files = proj, files
            self.edits = {"front": {}, "rear": {}}
            self.alignment = block
            self.project_dirty = False
            self.cad = None
            self.cad_dirty = False
            self._rebuild()
        return self.describe()

    def _rebuild(self) -> None:
        from suspkin.app.runs import project_vehicle
        from suspkin.vehicle import build_vehicle
        assert self.project is not None
        self._align()
        from suspkin.alignment.apply import project_aligned
        # the session's geometry whenever it is not the project file's as saved: point edits, a setup that moves
        # points, or a project block that does (0.3.2 fix: an undo back to the baseline built the vehicle from the
        # project's block, which still held the setup undone)
        if any(self.edits.values()) or any(self.align_points.values()) or project_aligned(self.project):
            v = self.project.vehicle
            self._vm = build_vehicle(self.edited("front"), self.edited("rear"), c_factor=v.get("c_factor_mm_per_rev"),
                                     ref_point=v.get("ref_point_mm"), name=self.project.name)
        else:
            self._vm = project_vehicle(self.project)
        self.models = {ax: build_corner(_left(self.edited(ax))) for ax in ("front", "rear")}
        from suspkin.server.visuals import body_points
        self.bodies = {ax: body_points(self.models[ax]) for ax in ("front", "rear")}
        self._design = {ax: self._points_raw(ax, self.models[ax].q0) for ax in ("front", "rear")}
        self.generation += 1
        self._tables.clear()
        self.last_solve = {}

    def with_setup(self, name: str) -> "Session":
        """A copy of this car (its unsaved point edits and alignment block too) with the named setup active: what
        Compare shows beside the open setup."""
        import copy
        self._need()
        with self._lock:
            if name not in (self.alignment.get("setups") or {}):
                raise SessionError(f"unknown alignment setup '{name}' (known: {', '.join(self.alignment['setups'])})")
            b = Session()
            b.project = copy.copy(self.project)
            b.project.vehicle = copy.deepcopy(self.project.vehicle)
            b.files = dict(self.files)
            b.edits = copy.deepcopy(self.edits)
            b.alignment = {**copy.deepcopy(self.alignment), "active": name}
            b.project.alignment = copy.deepcopy(b.alignment)
            b.project_dirty = self.project_dirty
            b.compare_label = f"{self.project.name}, setup '{name}'"
            b._rebuild()
        return b

    def _need(self) -> None:
        if self.project is None:
            raise SessionError("no car is open")

    def _align(self) -> None:
        """The left-template point changes of the active alignment setup, per axle, on top of the point edits. A
        setup an axle cannot take (a pose that does not assemble) leaves that axle at its CAD settings and says why."""
        from suspkin.alignment.apply import active_setup, align_axle
        from suspkin.alignment.adjust import AlignmentError
        _, st = active_setup(self.alignment)
        self.align_points, self.align_error = {"front": {}, "rear": {}}, {}
        for ax in ("front", "rear"):
            try:
                self.align_points[ax] = align_axle(self.files[ax], self.alignment, ax, st, self.edits[ax])[0]
            except (AlignmentError, ValueError, KeyError, np.linalg.LinAlgError) as exc:
                self.align_error[ax] = str(exc)

    def geometry_edits(self, axle: str) -> dict[str, list[float]]:
        """The point changes the session makes on an axle's left template: the point edits, then the alignment."""
        return {**self.edits[axle], **self.align_points[axle]}

    @property
    def aligned(self) -> bool:
        """True when the active alignment setup moves a point."""
        return any(self.align_points.values())

    def edited(self, axle: str) -> HardpointFile:
        """The axle's hardpoint file with the session's edits and the active alignment setup applied, its vehicle
        block with the project's car data on top for this axle (``suspkin.travel.axle_vehicle``), so every sweep,
        placard and check of the session reads one source."""
        hf = _with_edits(self.files[axle], self.geometry_edits(axle))
        return replace(hf, vehicle=self.axle_data(axle))

    def axle_data(self, axle: str) -> dict[str, Any]:
        """This axle's file block with the project's values on top per key and axle (spring_rate_<axle> is its
        spring_rate_N_per_mm; the damper data as one group)."""
        from suspkin.travel import axle_vehicle
        return axle_vehicle(self.files[axle].vehicle or {}, (self.project.vehicle if self.project else {}) or {}, axle)

    def cad_file(self, axle: str) -> HardpointFile:
        """The axle's hardpoint file with the point edits only (the CAD geometry the alignment starts from)."""
        return _with_edits(self.files[axle], self.edits[axle])

    # ------------------------------------------------------------------ description
    def describe(self) -> dict[str, Any]:
        """Model tree data: axles, the left template points with kind and family, links, wheel spec, offsets."""
        self._need()
        assert self.project is not None
        axles: dict[str, Any] = {}
        for ax in ("front", "rear"):
            hf = self.edited(ax)
            hp = _left(hf)
            model = self.models[ax]
            P = model.system.all_points(model.q0)
            prov = dict((hp.provenance or {}).get("points", {}) if isinstance(hp.provenance, dict) else {})
            asm = _assumed_of(hp)
            for k in [k for k, v in prov.items() if isinstance(v, dict) and str(v.get("source", "")).startswith("assumed")]:
                if asm is None or k not in asm["steering"]:
                    prov.pop(k)                    # moved by the user: no longer the assumed point
                elif asm["state"] == "stale":
                    prov[k] = dict(prov[k], note=asm["note"])
            points = {}
            order = list(POINT_NAMES) + [k for k in P if k not in POINT_NAMES]
            for k, v in sorted(P.items(), key=lambda kv: order.index(kv[0])):
                pv = prov.get(k, {}) if isinstance(prov.get(k, {}), dict) else {}
                label = POINT_NAMES.get(k, k)
                sheet = f"{pv['group']}, {str(pv['point'])[0].lower()}{str(pv['point'])[1:]}" \
                    if pv.get("group") and pv.get("point") else ""
                points[k] = {"xyz": _arr(v), "kind": "inboard" if k in INBOARD else "outboard",
                             "family": FAMILY.get(k, "upright"), "label": label, "sheet_label": sheet,
                             "sheet_id": pv.get("sheet_id", ""), "source": pv.get("source", ""),
                             "note": pv.get("note", ""), "editable": k in hp.points}
                if k in self.align_points[ax]:
                    # moved by the alignment setup: a typed position is a CAD position, under the setup
                    points[k]["cad_xyz"] = _arr(_left(self.cad_file(ax)).points[k])
            links = [{"a": a, "b": b, "family": f} for a, b, f in LINKS if a in P and b in P]
            top = hp.topology
            axles[ax] = {
                "corner_id": hp.corner_id, "name": hf.name, "file": str(self.project.corners[ax]),
                "topology": {"suspension": top.suspension, "steering": top.steering,
                             "rod": None if top.rod is None else {"kind": top.rod.kind, "attach": top.rod.attach},
                             "damper_on": top.damper_on},
                "has_rack": "rack_travel" in model.drivers, "points": points, "links": links,
                "offset": _arr(self._vm.offsets[ax]), "wheel": self._wheel(hp, model, self.project.corners[ax]),
                "bodies": self.bodies[ax], "anti": self._anti(ax),
                "spring_rate_N_per_mm": finite(self.spring_rate(ax)),
                "max_rack_travel_mm": finite(hf.vehicle_value("max_rack_travel_mm")),
                "damper_travel_mm": self._damper_travel(hf), "edits": dict(self.edits[ax]),
                "upright_keys": [k for k in ("LBJ", "UBJ", "TRO") if k in P],
                # the STEP import's assumed steering ("skip: not designed yet"): the steering outputs are not measured
                "assumed": _assumed_of(hp), "skipped": (hp.provenance or {}).get("skipped")
                if isinstance(hp.provenance, dict) else None}
        from suspkin.diagnostics.thresholds import load_thresholds
        presets = {k: {"label": v, "travel": load_thresholds(k).travel()} for k, v in PRESETS.items()}
        from suspkin.server.cardata import car_data_state
        from suspkin.server.alignment import model_summary
        for ax in ("front", "rear"):
            axles[ax]["travel"] = self.travel(ax)
            axles[ax]["align_error"] = self.align_error.get(ax, "")
        return {"name": getattr(self, "compare_label", "") or self.project.name, "path": str(self.project.path or ""),
                "axles": axles, "presets": presets,
                "alignment": model_summary(self), "car_data": car_data_state(self),
                "cad": self.cad_spec(), "cad_loaded": self.cad is not None,
                "generation": self.generation, "frame": "ISO 8855 body frame: x forward, y left, z up (mm)",
                "default_dir": self._default_dir(),
                "wheelbase_mm": finite(self._vm.wheelbase_mm), "edited": any(self.edits.values()),
                "aligned": self.aligned}

    def _default_dir(self) -> str:
        """Where a save dialog starts: the car's own folder, or the home folder for a bundled example (never
        written into)."""
        from suspkin.app.saving import is_bundled
        assert self.project is not None
        f = Path(self.project.path) if self.project.path else Path(self.project.corners["front"])
        return str(Path.home() if is_bundled(f) else f.resolve().parent)

    @staticmethod
    def _damper_travel(hf: HardpointFile) -> list[float] | None:
        v = hf.vehicle.get("damper_travel_mm")
        v = v.get("value") if isinstance(v, dict) else v
        return [float(v[0]), float(v[1])] if isinstance(v, (list, tuple)) and len(v) == 2 else None

    @staticmethod
    def _wheel(hp: CornerHardpoints, model: Any, file: Any = None) -> dict[str, Any]:
        """Tyre and rim sizes for drawing (``visuals.wheel_geometry``): the wheel spec's tyre file, tyre block or
        rims preset, or a labelled default."""
        from suspkin.server.visuals import wheel_geometry
        return wheel_geometry(hp, model, Path(file).parent if file else None)

    def _anti(self, axle: str) -> dict[str, Any] | None:
        """CG height, wheelbase and the brake / drive layout the anti percentages of an axle use (the sweep's
        ``AntiConfig``, ``anti_config``), or None when the vehicle data has no CG height or wheelbase."""
        cfg = self.anti_config(axle)
        if cfg is None:
            return None
        p, t = cfg.brake_front_fraction, cfg.drive_front_fraction
        shares = ("brake front share " + ("unknown" if p is None else f"{p:g}") + ", drive front share "
                  + ("unknown" if t is None else f"{t:g}"))
        full = " (an unknown share: that percentage is for this axle taking the whole force, full share)" \
            if p is None or t is None else ""
        return {"cg_height_mm": finite(cfg.cg_height_mm), "wheelbase_mm": finite(cfg.wheelbase_mm),
                "brakes": cfg.brakes[axle], "drive": cfg.drive[axle],
                "brake_front_fraction": finite(p) if p is not None else None,
                "drive_front_fraction": finite(t) if t is not None else None,
                "note": f"{cfg.layout_text()}; {shares}{full}"}

    def thresholds_path(self) -> Path | None:
        """The project's ``check_thresholds`` file (overrides of the checker limits), resolved against the project's
        folder; None when the project names none."""
        if self.project is None:
            return None
        ct = (self.project.raw or {}).get("check_thresholds") if isinstance(self.project.raw, dict) else None
        if not ct:
            return None
        p = Path(str(ct))
        return p if p.is_absolute() else self.project.base_dir / p

    def cad_spec(self) -> dict[str, Any] | None:
        """The project's ``cad`` block (STEP file, frame, origin offset, tessellation, assignment rules), paths
        resolved; None when the project names no STEP file."""
        if self.project is None:
            return None
        c = (self.project.raw or {}).get("cad") if isinstance(getattr(self.project, "raw", None), dict) else None
        if not isinstance(c, Mapping) or not c.get("step"):
            return None
        base = Path(self.project.path).parent if self.project.path else Path(".")
        return {"step": str((base / str(c["step"])).resolve()), "frame": c.get("frame"),
                "origin_offset_mm": c.get("origin_offset_mm"), "deflection_mm": c.get("deflection_mm"),
                "rules": dict(c.get("assign") or {}), "length_scale": c.get("length_scale")}

    # ------------------------------------------------------------------ corner poses
    def _sweep(self, axle: str, bump: tuple[float, float, float], steer: tuple[float, float, float] | None,
               progress: Callable[[int, int, str], None] | None = None) -> Any:
        from suspkin.sweeps import sweep
        hf = self.edited(axle)
        return sweep(hf, bump=bump, steer=steer, corner_id=_left(hf).corner_id, progress=progress,
                     anti=self.anti_config(axle) or False)

    def anti_config(self, axle: str) -> Any:
        """The anti configuration of an axle: the file's vehicle block with the project's vehicle block on top (CG,
        wheelbase, brake and drive layout and shares, ``outputs.instant.anti_config_from_vehicle``); None without
        a CG height or wheelbase."""
        from suspkin.outputs.instant import anti_config_from_vehicle
        hf = self.edited(axle)
        v = dict(hf.vehicle or {})
        v.update((self.project.vehicle or {}) if self.project is not None else {})
        return anti_config_from_vehicle(v)

    def _points_raw(self, axle: str, q: Any) -> dict[str, Any]:
        """Body-frame points of the left template at coordinates q (axle offset added), as arrays."""
        model = self.models[axle]
        off = np.asarray(self._vm.offsets[axle], float)
        return {k: np.asarray(v, float) + off for k, v in model.system.all_points(q).items()}

    def _points(self, axle: str, q: Any) -> dict[str, list[float | None]]:
        return {k: _arr(v) for k, v in self._points_raw(axle, q).items()}

    def transforms(self, axle: str, q: Any) -> dict[str, list[float] | None]:
        """Rigid transform (row-major 4 x 4) of every body of the left template from the design pose to q
        (``visuals.body_transforms``); the client mirrors it for a right corner."""
        from suspkin.server.visuals import body_transforms
        return body_transforms(self.bodies[axle], self._design[axle], self._points_raw(axle, q))

    def vehicle_data(self, axle: str | None = None) -> dict[str, Any]:
        """The vehicle data the checks see. For an axle: its own file's block, the other file's car-level values as a
        fallback and the project's values per axle on top (``suspkin.travel.axle_vehicle``, as the checker); without
        an axle the car-level view (both files, front on top, then the project)."""
        from suspkin.diagnostics.context import _value
        from suspkin.travel import axle_vehicle
        proj = (self.project.vehicle if self.project else {}) or {}
        if axle is not None:
            other = "rear" if axle == "front" else "front"
            return axle_vehicle(self.files[axle].vehicle or {}, proj, axle, self.files[other].vehicle or {})
        out: dict[str, Any] = {}
        for ax in ("rear", "front"):
            out.update({k: _value(v) for k, v in (self.files[ax].vehicle or {}).items()})
        out.update({k: _value(v) for k, v in proj.items()})
        return out

    def spring_rate(self, axle: str) -> float | None:
        """The spring rate of an axle (N/mm at the spring): the project's ``spring_rate_<axle>`` (Car data), else
        the axle file's ``spring_rate_N_per_mm``; None when neither is set."""
        v = ((self.project.vehicle if self.project else {}) or {}).get(f"spring_rate_{axle}")
        if v is None:
            v = self.files[axle].vehicle_value("spring_rate_N_per_mm")
        try:
            f = float(v)
        except (TypeError, ValueError):
            return None
        return f if math.isfinite(f) and f > 0 else None

    def travel(self, axle: str) -> dict[str, Any]:
        """The axle's wheel travel from the car (``suspkin.travel``) per checker preset: {preset: AxleTravel dict};
        an axle whose travel cannot be measured gives {error}."""
        from suspkin.diagnostics.thresholds import load_thresholds
        from suspkin.travel import axle_travel
        out: dict[str, Any] = {}
        try:
            model = self.models[axle]
            if "wheel_centre_z" not in model.drivers:
                raise ValueError("the corner is not moved by its wheel-centre height")
            veh = self.vehicle_data(axle)
            for k in PRESETS:
                out[k] = axle_travel(model, veh, axle, load_thresholds(k).travel()).to_dict()
        except Exception as exc:  # noqa: BLE001 - the slider falls back to the preset; the reason is shown
            return {"error": str(exc)}
        return out

    def _wheel_rate(self, axle: str, mr: float) -> float | None:
        k = self.spring_rate(axle)
        if k is None or not math.isfinite(mr):
            return None
        return finite(wheel_rate(float(k), float(mr)))       # s05: K_w = MR² k_s (no static spring force term)

    def solve(self, corner: str, bump: float, rack: float = 0.0) -> dict[str, Any]:
        """Exact solve of one corner at wheel-centre travel ``bump`` (mm) and rack travel ``rack`` (mm, toward +y,
        the car's rack: the right corner takes -rack on its mirrored template). Returns readouts, points (body
        frame, left template; the client mirrors a right corner), status, residual and condition number."""
        self._need()
        if corner not in CORNERS:
            raise SessionError(f"unknown corner '{corner}' (FL, FR, RL, RR)")
        axle, side = CORNERS[corner]
        b, r = float(bump), float(rack)
        if not (math.isfinite(b) and math.isfinite(r)):
            raise SessionError("bump and rack must be finite numbers")
        with self._lock:
            gen = self.generation
            has_rack = "rack_travel" in self.models[axle].drivers
            rt = (r if side == "left" else -r) if has_rack else 0.0
            t = self._sweep(axle, (b, b, 1.0), (rt, rt, 1.0) if has_rack else None)
        i = next((j for j in range(len(t)) if abs(t["bump_mm"][j] - b) < 1e-9 and abs(t["rack_mm"][j] - rt) < 1e-9), 0)
        st = t.status[i]
        q = t.q[i] if t.q else None
        out: dict[str, Any] = {"corner": corner, "axle": axle, "bump": b, "rack": r, "template_rack": rt,
                               "status": st.value, "ok": st is Status.OK and q is not None,
                               "placards": t.placards[i], "generation": gen,
                               "readouts": {k: finite(t[k][i]) for k in READOUTS if k in t.columns}}
        out["readouts"]["wheel_rate_N_per_mm"] = self._wheel_rate(axle, t["motion_ratio"][i]) \
            if "motion_ratio" in t.columns else None
        if st is not Status.OK:
            var, at = "bump", b
            if has_rack and rt != 0.0:
                # the sweep reaches (bump, rack) along bump first, then rack: name the rack when the bump alone solves
                t0 = self._sweep(axle, (b, b, 1.0), (0.0, 0.0, 1.0))
                if all(x is Status.OK for x in t0.status):
                    var, at = "rack", r
            out["limit_axis"] = var
            out["message"] = self.limit_message(st.value, t.placards[i], at, var, reached=False)
        else:
            out["message"] = ""
        if q is not None:
            out["points"] = self._points(axle, q)
            out["transforms"] = self.transforms(axle, q)
            self.last_solve = {"residual_inf_mm": out["readouts"].get("residual_inf_mm"),
                               "cond_scaled": out["readouts"].get("cond_scaled"),
                               "iterations": out["readouts"].get("iterations"), "corner": corner}
        return out

    @staticmethod
    def limit_message(status: str, placard: str, at: float, var: str = "bump", unit: str = "mm",
                      reached: bool = True) -> str:
        """User-facing sentence naming the axis (bump, rack or roll) and why a pose is not reachable (s12 status
        codes). ``reached`` False: the requested pose itself did not solve (no table range was known)."""
        why = {"TRAVEL_LIMIT": "the linkage reaches a fold (toggle) and cannot be assembled further",
               "NO_SOLUTION": "the corner cannot be assembled at this pose",
               "BRANCH_JUMP": "the solver would jump to another assembly branch",
               "NOT_CONVERGED": "the solver did not converge",
               "SINGULAR_JACOBIAN": "the linkage is singular here"}.get(status, "the solve failed")
        if not reached:
            return f"Cannot reach {var} {at:+.2f} {unit}: {status}, {why}."
        return f"Stopped at {var} {at:+.2f} {unit}: {status}, {why}."

    def _still_wanted(self, gen: int) -> None:
        """Stop a table that is being computed for a geometry the car no longer has (another car was opened, a
        point was moved). Nobody will read it: the page drops a table of an older generation, and finishing it only
        takes the processor from the table of the geometry that is on screen."""
        if gen != self.generation:
            raise Superseded("this table was for an earlier geometry of the car and is no longer needed")

    def table(self, kind: str, axle: str, at: float = 0.0, lo: float = -30.0, hi: float = 30.0, step: float = 0.25,
              progress: ProgressFn | None = None) -> dict[str, Any]:
        """Precomputed fine table for the drag fast path.

        ``kind`` 'bump': wheel-centre travel lo … hi (mm) at template rack ``at``; 'rack': rack travel lo … hi at
        bump ``at``. Columns are the READOUTS (+ wheel rate), ``points`` the body-frame left-template points per
        row (None where the row did not solve), ``status`` per row and ``limits`` the reachable range around the
        design with the reason at each end."""
        self._need()
        if axle not in ("front", "rear"):
            raise SessionError("axle must be front or rear")
        if kind not in ("bump", "rack"):
            raise SessionError("kind must be bump or rack")
        vals = [float(x) for x in (at, lo, hi, step)]
        if not all(math.isfinite(x) for x in vals) or step <= 0 or hi <= lo:
            raise SessionError("a table needs finite lo < hi and step > 0")
        _check_rows(kind, lo, hi, step, "mm")
        with self._lock:
            gen = self.generation
            if kind == "rack" and "rack_travel" not in self.models[axle].drivers:
                raise SessionError(f"the {axle} axle has no rack")
            key = (gen, kind, axle, round(at, 6), round(lo, 6), round(hi, 6), round(step, 6))
            lk = self._table_locks.setdefault(key, threading.Lock())
        with lk:
            if key in self._tables:
                return self._tables[key]
            import time
            t0 = time.perf_counter()
            def hook(i: int, n: int, label: str) -> None:
                self._still_wanted(gen)
                if progress is not None and i % 8 == 0:
                    progress(0.1 + 0.9 * i / max(n, 1), label)
            if kind == "bump":
                has_rack = "rack_travel" in self.models[axle].drivers
                t = self._sweep(axle, (lo, hi, step), (at, at, 1.0) if has_rack else None, hook)
                x = t["bump_mm"]
                if has_rack:
                    keep = np.flatnonzero(np.abs(t["rack_mm"] - at) < 1e-9)
                    t = t.select(rack_mm=at) if len(keep) != len(t) else t
                    x = t["bump_mm"]
            else:
                t = self._sweep(axle, (at, at, 1.0), (lo, hi, step), hook)
                t = t.select(bump_mm=at)
                x = t["rack_mm"]
            secs = time.perf_counter() - t0
            res = self._table_json(axle, kind, at, t, x, secs, gen)
            with self._lock:
                if gen == self.generation:
                    self._tables[key] = res
            return res

    def _table_json(self, axle: str, kind: str, at: float, t: Any, x: Any, secs: float, gen: int) -> dict[str, Any]:
        n = len(t)
        order = np.argsort(x, kind="stable")
        cols = {k: _arr(np.asarray(t[k])[order]) for k in READOUTS if k in t.columns}
        mr = np.asarray(t["motion_ratio"])[order] if "motion_ratio" in t.columns else np.full(n, np.nan)
        cols["wheel_rate_N_per_mm"] = [self._wheel_rate(axle, m) for m in mr]
        status = [t.status[i].value for i in order]
        plac = [t.placards[i] for i in order]
        pts: dict[str, list[list[float | None] | None]] = {}
        names = list(self.models[axle].system.all_points(self.models[axle].q0))
        for k in names:
            pts[k] = []
        trs: dict[str, list[list[float] | None]] = {b: [] for b in self.bodies[axle]}
        for i in order:
            q = t.q[i] if t.q else None
            P = self._points(axle, q) if q is not None else None
            for k in names:
                pts[k].append(P[k] if P is not None else None)
            T = self.transforms(axle, q) if q is not None else {}
            for b in trs:
                trs[b].append(T.get(b))
        xs = [float(v) for v in np.asarray(x)[order]]
        limits = self._limits(xs, status, plac, kind)
        return {"kind": kind, "axle": axle, "at": at, "x": xs, "columns": cols, "status": status, "placards": plac,
                "points": pts, "transforms": trs, "limits": limits, "compute_s": round(secs, 4), "rows": n,
                "generation": gen}

    def _limits(self, xs: list[float], status: list[str], plac: list[str], kind: str, unit: str = "mm") -> dict[str, Any]:
        """Reachable range around 0 and why it ends at each side (status code or the end of the swept range)."""
        i0 = int(np.argmin(np.abs(np.asarray(xs))))
        out: dict[str, Any] = {}
        for side, rng in (("lo", range(i0, -1, -1)), ("hi", range(i0, len(xs)))):
            last = None
            stop = None
            for i in rng:
                if status[i] != "OK":
                    stop = i
                    break
                last = i
            if last is None:
                out[side] = {"value": xs[i0], "status": status[i0],
                             "message": self.limit_message(status[i0], plac[i0], xs[i0], kind, unit),
                             "detail": plac[i0]}
            elif stop is None:
                out[side] = {"value": xs[last], "status": "RANGE_END",
                             "message": f"Stopped at {kind} {xs[last]:+.2f} {unit}: end of the swept range "
                                        f"({xs[0]:g} to {xs[-1]:g} {unit})."}
            else:
                out[side] = {"value": xs[last], "status": status[stop],
                             "message": self.limit_message(status[stop], plac[stop], xs[last], kind, unit),
                             "detail": plac[stop]}
        return out

    # ------------------------------------------------------------------ roll
    def vehicle_pose(self, roll: float = 0.0, rack: float = 0.0) -> dict[str, Any]:
        """Exact full-vehicle pose at body roll (deg, right side down +) and rack travel (mm)."""
        from suspkin.vehicle import VehicleMotion, solve_motion
        self._need()
        with self._lock:
            vm, gen = self._vm, self.generation
        vp = solve_motion(vm, VehicleMotion(roll_deg=float(roll), rack_mm=float(rack)))
        out = self._vehicle_json(vp)
        out["generation"] = gen
        out["message"] = "" if vp.ok else self.limit_message(
            vp.status.value, "; ".join(vp.placards), float(roll), "roll", "deg", reached=False)
        return out

    def roll_table(self, rack: float = 0.0, lo: float = -3.0, hi: float = 3.0, step: float = 0.1,
                   progress: ProgressFn | None = None) -> dict[str, Any]:
        """Precomputed roll sweep (deg) at rack ``rack`` for the roll slider's fast path (``motion_sweep``)."""
        from suspkin.vehicle import Cancelled, VehicleMotion, motion_sweep  # noqa: F401
        import time
        self._need()
        if not all(math.isfinite(float(x)) for x in (rack, lo, hi, step)) or not (step > 0 and hi > lo):
            raise SessionError("a roll table needs finite lo < hi and step > 0")
        _check_rows("roll", lo, hi, step, "deg")
        with self._lock:
            vm, gen = self._vm, self.generation
            key = (gen, "roll", round(rack, 6), round(lo, 6), round(hi, 6), round(step, 6))
            lk = self._table_locks.setdefault(key, threading.Lock())
        with lk:
            if key in self._tables:
                return self._tables[key]
            t0 = time.perf_counter()
            n = int(round((hi - lo) / step))
            rolls = [round(lo + i * step, 9) for i in range(n + 1)]

            def hook(i: int, n: int, label: str) -> None:
                self._still_wanted(gen)
                if progress is not None and i % 4 == 0:
                    progress(i / max(n, 1), f"roll {label}")
            grid = motion_sweep(vm, {"roll": rolls}, base=VehicleMotion(rack_mm=float(rack)), progress=hook)
            poses = [self._vehicle_json(grid.poses[(i,)]) for i in range(len(rolls))]
            res = {"kind": "roll", "rack": rack, "x": rolls, "poses": poses, "compute_s": round(time.perf_counter() - t0, 4),
                   "generation": gen}
            st = [p["status"] for p in poses]
            res["limits"] = self._limits(rolls, st, ["; ".join(p["placards"]) for p in poses], "roll", "deg")
            with self._lock:
                if gen == self.generation:
                    self._tables[key] = res
            return res

    def _vehicle_json(self, vp: Any) -> dict[str, Any]:
        from suspkin.vehicle.outputs import axle_outputs, corner_outputs
        vm = vp.vehicle
        n, d = vm.ground_plane(vp.motion)
        n = np.real(np.asarray(n, complex)).astype(float)
        d = float(np.real(d))
        # body -> world: rotate the ground normal onto +z and put the ground at z = 0 (display transform only)
        ez = np.array([0.0, 0.0, 1.0])
        v = np.cross(n, ez)
        s, c = float(np.linalg.norm(v)), float(n @ ez)
        if s < 1e-15:
            R = np.eye(3)
        else:
            K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R = np.eye(3) + K + K @ K * ((1 - c) / s ** 2)
        T = np.eye(4)
        T[:3, :3] = R
        T[2, 3] = -d
        corners: dict[str, Any] = {}
        for name, sol in vp.corners.items():
            vc = vm.corners[name]
            entry: dict[str, Any] = {"status": sol.status.value, "ok": bool(sol.ok)}
            if sol.ok:
                P = vc.model.system.all_points(sol.q)
                entry["points"] = {k: _arr(vc.to_vehicle(p)) for k, p in P.items()}   # mirrored for a right corner
                from suspkin.server.visuals import body_transforms, body_points
                P0 = vc.model.system.all_points(vc.model.q0)
                entry["transforms"] = body_transforms(body_points(vc.model),
                                                      {k: vc.to_vehicle(p) for k, p in P0.items()},
                                                      {k: vc.to_vehicle(p) for k, p in P.items()})
                o = corner_outputs(vp, name, gradients=False)
                mr = o.get("motion_ratio", math.nan)
                entry["readouts"] = {"bump_mm": finite(o.get("bump_wc_mm")), "camber_deg": finite(o.get("camber_deg")),
                                     "toe_deg": finite(o.get("toe_deg")), "motion_ratio": finite(mr),
                                     "damper_length_mm": finite(o.get("damper_length_mm")),
                                     "caster_deg": finite(o.get("caster_deg")), "kpi_deg": finite(o.get("kpi_deg")),
                                     "scrub_radius_mm": finite(o.get("scrub_radius_mm")),
                                     "trail_mm": finite(o.get("trail_mm")),
                                     "wheel_rate_N_per_mm": self._wheel_rate(vc.axle, mr),
                                     "residual_inf_mm": finite(sol.pose.residual_inf),
                                     "cond_scaled": finite(sol.cond_scaled)}
                entry["readouts"].update(self._roll_geometry(vp, name, o))
            corners[name] = entry
        axles = {}
        for ax in ("front", "rear"):
            try:
                a = axle_outputs(vp, ax)
                axles[ax] = {"krc_y_mm": finite(a.get("krc_y_mm")), "krc_z_mm": finite(a.get("krc_z_mm")),
                             "krc_ground_z_mm": finite(a.get("krc_ground_z_mm")),
                             "krc_at_infinity": finite(a.get("krc_at_infinity"))}
            except Exception:  # noqa: BLE001 - a failed corner leaves no axle outputs
                axles[ax] = {"krc_y_mm": None, "krc_z_mm": None, "krc_ground_z_mm": None, "krc_at_infinity": None}
        for name, entry in corners.items():          # the rolled car's roll centre beside each corner's readouts
            ro = entry.get("readouts")
            if ro is not None:
                ax = vm.corners[name].axle
                ro.update({"krc_y_mm": axles[ax]["krc_y_mm"], "krc_z_mm": axles[ax]["krc_z_mm"],
                           "krc_ground_z_mm": axles[ax]["krc_ground_z_mm"]})
        return {"roll": vp.motion.roll_deg, "rack": vp.motion.rack_mm, "status": vp.status.value,
                "ok": bool(vp.ok), "placards": list(vp.placards), "corners": corners, "axles": axles,
                "transform": [finite(x) for x in T.ravel()]}

    def _roll_geometry(self, vp: Any, name: str, o: Mapping[str, float]) -> dict[str, Any]:
        """Front / side view outputs of a corner of the rolled car, in the body (vehicle) frame: the instant centres
        and anti percentages of ``outputs.instant`` from the corner's contact-point twist at the vehicle pose
        (``vehicle.outputs._contact_kin``), and its wheel centre and contact point. ``ic_frame_vehicle`` 1 tells the
        client that no axle offset or mirror applies (corner solves are on the left template)."""
        from suspkin.outputs.instant import anti_outputs, fvic, svic
        from suspkin.vehicle.outputs import _contact_kin
        vm = vp.vehicle
        sol = vp.corners[name]
        out: dict[str, Any] = {"ic_frame_vehicle": 1.0}
        for k in ("wc_x_mm", "wc_y_mm", "wc_z_mm", "cp_x_mm", "cp_y_mm", "cp_z_mm"):
            out[k] = finite(o.get(k))
        try:
            P, vP, om, vC = _contact_kin(vm, sol)
        except Exception:  # noqa: BLE001 - no twist: the 2D views show '-'
            return out
        f, sv = fvic(P, vP, om), svic(P, vP, om)
        out.update({"fvic_y_mm": finite(f.point[0]) if f.point is not None else None,
                    "fvic_z_mm": finite(f.point[1]) if f.point is not None else None,
                    "fvic_at_infinity": float(f.at_infinity),
                    "svic_x_mm": finite(sv.point[0]) if sv.point is not None else None,
                    "svic_z_mm": finite(sv.point[1]) if sv.point is not None else None,
                    "svic_at_infinity": float(sv.at_infinity),
                    "swing_arm_slope": finite(vP[1] / vP[2]) if vP[2] else None,
                    "pitch_arm_slope": finite(vP[0] / vP[2]) if vP[2] else None})
        axle = vm.corners[name].axle
        cfg = self.anti_config(axle)
        if cfg is not None:
            ao = anti_outputs(axle, vP, vC, cfg)
            out.update({"anti_braking_full_share_pct": finite(ao.braking_full_share_pct),
                        "anti_driving_full_share_pct": finite(ao.driving_full_share_pct),
                        "anti_braking_pct": finite(ao.braking_pct), "anti_driving_pct": finite(ao.driving_pct)})
        return out

    # ------------------------------------------------------------------ edits
    def edit(self, axle: str, key: str, xyz: list[float] | None) -> dict[str, Any]:
        """Move a left-template hardpoint of an axle (reference frame, mm; the right corner follows by symmetry);
        ``xyz`` None removes the edit. The car is rebuilt (and re-solved by the caller); an edit that does not
        build is refused and the car is left as it was."""
        self._need()
        if axle not in ("front", "rear"):
            raise SessionError("axle must be front or rear")
        with self._lock:
            hp = _left(self.files[axle])
            if key not in hp.points:
                raise SessionError(f"'{key}' is not an editable point of the {axle} corner")
            before = dict(self.edits[axle])
            if xyz is None:
                self.edits[axle].pop(key, None)
            else:
                v = _xyz(xyz)
                orig = np.asarray(hp.points[key], float)
                if np.allclose(orig, v, atol=1e-12, rtol=0):
                    self.edits[axle].pop(key, None)
                else:
                    self.edits[axle][key] = v
            try:
                self._rebuild()
                bad = [i for i in self.models[axle].input_checks(perturbation=False) if i.status in REFUSE]
                if bad:
                    raise SessionError("; ".join(f"{i.status.value}: {i.message}" for i in bad))
            except SessionError as exc:
                self.edits[axle] = before
                self._rebuild()
                raise SessionError(f"The edit was refused: {exc}") from None
            except Exception:  # noqa: BLE001 - refuse the edit, keep the car as it was
                self.edits[axle] = before
                self._rebuild()
                raise SessionError(f"The edit was refused: moving {key} there leaves the {axle} corner without a valid "
                                   "geometry (points coincide or are in line, so a link or a body has no length or no "
                                   "plane). Move it somewhere else.") from None
        return self.describe()

    # ------------------------------------------------------------------ checker
    def check(self, preset: str = "fs") -> dict[str, Any]:
        """Run the setup checker (``suspkin.diagnostics``) with a preset (fs / club_race / road). An unedited project
        is checked by ``diagnose_path`` (what ``python -m suspkin check`` runs); an edited car by
        ``diagnose_vehicle`` on the edited files."""
        from suspkin.diagnostics.run import diagnose_path, diagnose_vehicle
        self._need()
        if preset not in PRESETS:
            raise SessionError(f"preset must be one of {sorted(PRESETS)}")
        assert self.project is not None
        from suspkin.diagnostics.run import alignment_refusal, note_alignment
        with self._lock:
            edited = any(self.edits.values()) or self.aligned or self.project_dirty
            files = {ax: self.edited(ax) for ax in ("front", "rear")}
            proj = self.project
            block = dict(self.alignment)
        refused = alignment_refusal(block, proj.name)
        if refused is not None:                    # an unlinked right corner, the approximation not accepted
            raise SessionError(refused.findings[0].why)
        if not edited and proj.path is not None:
            rep = diagnose_path(proj.path, preset)
        else:
            # the project's own limits apply to the edited car too (as ``diagnose_path`` applies them unedited)
            rep = note_alignment(diagnose_vehicle(files["front"], files["rear"], preset, self.thresholds_path(),
                                                  dict(proj.vehicle or {})), block)
        d = rep.to_dict()
        for f, fd in zip(rep.sorted(), d["findings"]):
            fd["pose"] = parse_pose(f.where, f.threshold, f.title)
            fd["area"] = area_of(f.id)
            fd["measured_text"] = f.measured_text()
        c = rep.counts()
        d["passed"] = len(rep.evaluated) - c["critical"] - c["warning"]   # every finding is one evaluated check
        d["preset"] = preset
        d["preset_label"] = PRESETS[preset]
        d["areas_passed"] = sorted({area_of(e) for e in rep.evaluated} - {fd["area"] for fd in d["findings"]})
        return d
