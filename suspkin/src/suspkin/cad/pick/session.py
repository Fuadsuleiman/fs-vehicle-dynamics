"""Pick session: the hardpoint checklist of a topology, assignments, the CAD-to-vehicle frame, validation, export.

* The checklist comes from the topology library (``suspkin.topology``): ``required_points`` of the parsed topology
  block, and as optional the other point keys whose description says "optional" (CP); every other key the
  topology accepts but these options do not use is listed as ``unused``. Nothing is hard-coded here.
* Automation is off: a point is assigned only by ``assign`` with a snap result the user chose.
* The frame (s01 "Transforms into our frame", r = s R (r_src − o_src)) is never defaulted: until ``set_frame`` is
  called the status is "frame not set" and nothing exports. The axes are a preset (``FRAME_PRESETS``, typical
  layouts that the user must confirm), CAD axis codes, or a custom rotation; the origin is a CAD point, or three
  references: a point on the ground plane, a point on the car's centre plane and a point on the front axle line
  (s01 origin: ground, mid-track, front-axle line). ``suggest_frame`` infers forward and up from picked wheel
  centres and the ground, and only suggests.
* Validation reuses the CAD import checks of ``suspkin.cad.link`` (link lengths, median point spacing as a unit
  check, track, wheelbase with a partner axle, left/right symmetry, every s06 model input check) and the setup
  checker (``suspkin.diagnostics``) once the corner is complete; on partial data the checks that can run do, and
  the others are listed as not run with the reason.
* Export writes the normal hardpoint YAML (``suspkin.hardpoints/1``) through the CAD link's writer, with the
  provenance of every point (file, face reference, mode, exact or fit, residual).
"""
from __future__ import annotations

import copy
import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.cad.pick.snap import SnapResult
from suspkin.model.frames import rotation_from_axes

Arr = NDArray[np.float64]

PICKS_SCHEMA = "suspkin.picks/1"

#: Typical CAD layouts of a car model. A CAD system has no fixed car orientation: these are the layouts most often
#: met, offered as presets that the user confirms (``suggest_frame`` checks them against the picked wheels).
FRAME_PRESETS: dict[str, dict[str, str]] = {
    "creo": {"forward": "+Z", "up": "+Y", "note": "Creo, Y up, car nose along +Z, +X to the car's left (a common FS "
                                                  "team layout)"},
    "solidworks": {"forward": "+Z", "up": "+Y", "note": "SolidWorks, Y up (Front plane XY), car nose toward the "
                                                        "Front view (+Z)"},
    "catia": {"forward": "-X", "up": "+Z", "note": "CATIA automotive body frame: X rearward, Y right, Z up"},
    "fusion": {"forward": "+Z", "up": "+Y", "note": "Fusion, default Y up, car nose along +Z"},
    "iso8855": {"forward": "+X", "up": "+Z", "note": "model already in vehicle axes: X forward, Y left, Z up"},
}
_CODES = {"+X": np.array([1.0, 0, 0]), "-X": np.array([-1.0, 0, 0]), "+Y": np.array([0, 1.0, 0]),
          "-Y": np.array([0, -1.0, 0]), "+Z": np.array([0, 0, 1.0]), "-Z": np.array([0, 0, -1.0])}

#: an origin reference: a CAD point (mm, global), a snap result, or the key of an assigned hardpoint ('WC', 'CP')
Ref = "Sequence[float] | SnapResult | str"
#: a ground or centre-plane pick's normal must be within this angle of the frame's up or lateral axis (deg)
PLANE_TOL_DEG = 0.5


def _vec3(v: Any) -> Arr | None:
    try:
        a = np.asarray(v, float).reshape(3)
    except (TypeError, ValueError):
        return None
    return a if np.all(np.isfinite(a)) else None


@dataclass
class FrameSpec:
    """The CAD-to-vehicle frame chosen by the user: ``R`` (rows: vehicle x forward, y left, z up in CAD
    components), the axis codes when R is an axis permutation, the preset name, and the origin: an explicit CAD
    point or the ground / centre-plane / front-axle-line references."""

    R: Arr
    forward: str | None
    up: str | None
    preset: str | None
    origin: Any = None
    ground: Any = None
    centreline: Any = None
    axle_line: Any = None

    def to_dict(self) -> dict[str, Any]:
        def ref(r: Any) -> Any:
            if r is None or isinstance(r, str):
                return r
            if isinstance(r, SnapResult):
                return pick_to_dict(r)
            return {"point": [float(c) for c in np.asarray(r, float)]}
        d: dict[str, Any] = {"preset": self.preset, "forward": self.forward, "up": self.up}
        if self.forward is None:
            d["rotation"] = [[float(c) for c in row] for row in self.R]
        for k in ("origin", "ground", "centreline", "axle_line"):
            if getattr(self, k) is not None:
                d[k] = ref(getattr(self, k))
        return d


@dataclass
class FrameSuggestion:
    """A suggested frame (never applied): unit ``forward`` and ``up`` in CAD components, the nearest axis codes
    when both are within ``tol_deg`` of a CAD axis (else None: give ``rotation`` as a custom frame), the angle to
    those codes, the rotation R and notes on what was used."""

    forward: Arr
    up: Arr
    forward_code: str | None
    up_code: str | None
    angle_to_codes_deg: float
    rotation: Arr
    notes: list[str] = field(default_factory=list)
    applied: bool = False
    matching_presets: list[str] = field(default_factory=list)


def _nearest_code(v: Arr) -> tuple[str, float]:
    best = max(_CODES, key=lambda k: float(_CODES[k] @ v))
    return best, math.degrees(math.acos(max(-1.0, min(1.0, float(_CODES[best] @ v)))))


def suggest_frame(wheel_centres: Mapping[str, Sequence[float]], ground: Any = None, ground_points: Mapping[str, Any]
                  | None = None, tol_deg: float = 0.5) -> FrameSuggestion | None:
    """Suggest the vehicle axes from picked wheel centres (keys FL, FR, RL, RR; CAD mm) and the ground.

    Up: the normal of a ``ground`` plane pick (``plane_point``), signed toward the wheel centres; else the mean of
    wheel centre minus tyre-bottom point over ``ground_points`` (same keys). Forward: the mean front minus the mean
    rear wheel centre, made perpendicular to up; else left × up from a left/right pair (left = FL − FR). With both,
    the left/right pair is a cross-check. Returns None when the picks do not fix both axes. The suggestion is only
    returned: it is never applied to a session (``applied`` is always False)."""
    W = {k.upper(): _vec3(v) for k, v in wheel_centres.items() if _vec3(v) is not None}
    notes: list[str] = []
    up = None
    if isinstance(ground, SnapResult) and ground.plane is not None:
        n = np.asarray(ground.plane[1], float)
        if W:
            m = np.mean(list(W.values()), axis=0)
            n = n if float((m - ground.plane[0]) @ n) > 0 else -n
        up = n / np.linalg.norm(n)
        notes.append("up: normal of the ground plane pick, toward the wheel centres")
    elif ground_points:
        d = [W[k.upper()] - _vec3(g) for k, g in ground_points.items() if k.upper() in W and _vec3(g) is not None]
        if d:
            up = np.mean(d, axis=0)
            up = up / np.linalg.norm(up)
            notes.append(f"up: mean wheel centre minus tyre-bottom point over {len(d)} wheel(s)")
    if up is None:
        return None
    front = [W[k] for k in ("FL", "FR") if k in W]
    rear = [W[k] for k in ("RL", "RR") if k in W]
    lr = [W[a] - W[b] for a, b in (("FL", "FR"), ("RL", "RR")) if a in W and b in W]
    fwd = None
    if front and rear:
        f = np.mean(front, axis=0) - np.mean(rear, axis=0)
        f = f - (f @ up) * up
        if np.linalg.norm(f) > 0:
            fwd = f / np.linalg.norm(f)
            notes.append("forward: front minus rear wheel centres, perpendicular to up")
    if lr:
        left = np.mean(lr, axis=0)
        left = left - (left @ up) * up
        left = left / np.linalg.norm(left)
        f2 = np.cross(left, up)
        if fwd is None:
            fwd = f2
            notes.append("forward: left (FL - FR) x up")
        else:
            ang = math.degrees(math.acos(max(-1.0, min(1.0, float(f2 @ fwd)))))
            notes.append(f"cross-check: left/right pair agrees with front/rear to {ang:.3f} deg")
            if ang > 1.0:
                notes.append("WARNING: the left/right pair disagrees with front/rear by more than 1 deg: check "
                             "which wheel is which")
    if fwd is None:
        return None
    left = np.cross(up, fwd)
    R = np.vstack([fwd, left, up])
    fc, fa = _nearest_code(fwd)
    uc, ua = _nearest_code(up)
    ang = max(fa, ua)
    codes = ang <= tol_deg and fc[1] != uc[1]
    presets = [k for k, v in FRAME_PRESETS.items() if codes and v["forward"] == fc and v["up"] == uc]
    if not codes:
        notes.append(f"the car is not aligned with the CAD axes (off by {ang:.3f} deg): use a custom rotation")
    return FrameSuggestion(fwd, up, fc if codes else None, uc if codes else None, ang, R, notes, False, presets)


# ---------------------------------------------------------------------------------------------- session

def _parse_block(block: Mapping[str, Any]) -> tuple[Any, list[str]]:
    from suspkin.model.hardpoints import Issue, _parse_topology

    iss: list[Issue] = []
    top = _parse_topology(block, iss, "ISO8855")
    return top, [i.message for i in iss]


class PickSession:
    """The hardpoint checklist of one corner and the user's assignments (see the module docstring).

    ``topology``: a corner topology name (its template's topology block is used, and said so in ``status``) or a
    topology block as in a hardpoint file, with vectors (``steering.axis``) in vehicle axes (ISO 8855).
    ``corner_id``, ``side``, ``axle``, ``symmetric_partner`` (the mirrored partner corner's id, e.g. 'FR') and
    ``vehicle`` (an optional vehicle block typed by the user: wheelbase_mm, cg_height_mm, …, as in a hardpoint file)
    go into the exported file. ``step``: the ``Assembly`` (or STEP path)
    the picks come from, for provenance. Raises ``ValueError`` only for a topology that cannot be parsed."""

    def __init__(self, topology: str | Mapping[str, Any], *, corner_id: str = "FL", side: str = "left",
                 axle: str = "front", step: Any = None, name: str = "", symmetric_partner: str | None = None,
                 vehicle: Mapping[str, Any] | None = None) -> None:
        from suspkin.topology import corner_topology

        if isinstance(topology, str):
            try:
                block = copy.deepcopy(corner_topology(topology).template()["topology"])
            except KeyError as exc:
                from suspkin.topology import AXLE_TOPOLOGIES
                if topology in AXLE_TOPOLOGIES:
                    raise ValueError(f"'{topology}' is an axle topology (suspkin.axle/1 file); the pick session "
                                     "covers corner topologies only") from exc
                raise ValueError(str(exc)) from exc
            self.topology_note = f"topology block from the {topology} template (pass a block to choose the options)"
        else:
            block = copy.deepcopy(dict(topology))
            self.topology_note = "topology block given"
        top, errs = _parse_block(block)
        if top is None or errs:
            raise ValueError("topology block not valid (corner topologies only; axle topologies are not picked "
                             "here): " + "; ".join(errs or ["unknown"]))
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        self.block = block
        self.topology = top
        self.corner_id, self.side, self.axle, self.name = corner_id, side, axle, name
        self.symmetric_partner = symmetric_partner
        self.vehicle: dict[str, Any] = copy.deepcopy(dict(vehicle or {}))
        defn = corner_topology(top.suspension)
        names = defn.point_names(top)
        self.descriptions: dict[str, str] = dict(names)
        self.required: list[str] = list(defn.required_points(top))
        rest = [k for k in names if k not in self.required]
        self.optional: list[str] = [k for k in rest if names[k].lower().startswith("optional")]
        self.unused: list[str] = [k for k in rest if k not in self.optional]
        self.link_pairs = defn.link_pairs(top)
        self.assignments: dict[str, SnapResult] = {}
        self.frame: FrameSpec | None = None
        self.loaded_radius: float | None = None
        #: stated static alignment (deg), user-typed link lengths (mm) and extra points, written to the export
        self.alignment: dict[str, float] = {}
        self.lengths: dict[str, float] = {}
        self.extra: dict[str, SnapResult] = {}
        self.step_file: str | None = None
        self.step_sha256: str | None = None
        self.units: dict[str, Any] = {}
        #: true mm per CAD mm: a unit override for a file whose declared length unit is wrong (1.0: none). With a
        #: scale the export is written in ISO 8855 (the points converted and scaled)
        self.length_scale: float = 1.0
        #: the STEP import's "skip: not designed yet" of this axle's damper (written to the provenance)
        self.damper_skipped = False
        if step is not None:
            self.set_step(step)

    # ------------------------------------------------------------------ provenance
    def set_step(self, step: Any) -> None:
        """Record the STEP file the picks come from (an ``Assembly`` or a path)."""
        from suspkin.cad.pick.assembly import Assembly

        if isinstance(step, Assembly):
            self.step_file, self.step_sha256, self.units = str(step.path), step.sha256, dict(step.units)
        else:
            p = Path(step)
            self.step_file = str(p)
            self.step_sha256 = hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else None

    # ------------------------------------------------------------------ assignments
    def _key_ok(self, key: str) -> str | None:
        base = key[:-2] if key.endswith("_R") else key
        if base in self.required or base in self.optional:
            return None
        if base in self.unused:
            return f"{base} is a point of this topology but these options do not use it"
        return f"{key} is not a hardpoint of this topology (required: {', '.join(self.required)}; optional: " \
               f"{', '.join(self.optional) or 'none'}; '<KEY>_R' for a right-side point of the symmetry check)"

    def assign(self, key: str, result: SnapResult) -> dict[str, Any]:
        """Assign a pick to a hardpoint key (``KEY_R``: the right-side partner, for the symmetry check only).
        Returns {ok, message}; a refused or failed snap is not assigned. Never raises."""
        bad = self._key_ok(str(key))
        if bad:
            return {"ok": False, "message": bad}
        if not isinstance(result, SnapResult) or not result.ok:
            why = result.message if isinstance(result, SnapResult) else "not a snap result"
            return {"ok": False, "message": f"{key}: nothing assigned: {why}"}
        bad = self._provenance_ok(key, result)
        if bad:
            return {"ok": False, "message": bad}
        prev = self.assignments.get(key)
        self.assignments[key] = result
        msg = f"{key} assigned ({result.status}, {result.mode})"
        if prev is not None:
            msg += f"; replaces the previous pick {np.linalg.norm(prev.point - result.point):.3f} mm away"
        if result.status == "fit":
            msg += f"; FIT, not exact: RMS residual {result.residual_rms_mm:.3g} mm"
        return {"ok": True, "message": msg}

    def _provenance_ok(self, key: str, result: SnapResult) -> str | None:
        """None when the pick belongs to this session's STEP file (same sha256), else the reason."""
        from suspkin.cad.pick.snap import recipe_status

        want = recipe_status(result.recipe)
        if want is None:
            return f"{key}: nothing assigned: the pick has no valid recipe (mode / face reference)"
        if want != result.status:
            return f"{key}: nothing assigned: status '{result.status}' does not match its mode ({want})"
        sha = result.recipe.get("step_sha256")
        if sha is None:
            return f"{key}: nothing assigned: the pick does not record its STEP file"
        if self.step_sha256 is None:
            self.step_sha256 = sha
        elif sha != self.step_sha256:
            return (f"{key}: nothing assigned: the pick was made on another STEP file (sha256 {sha[:12]}) than this "
                    f"session's ({self.step_sha256[:12]}); relocate the picks to the new file first")
        return None

    def assign_typed(self, key: str, xyz: Sequence[float], note: str = "") -> dict[str, Any]:
        """Assign coordinates the user typed (CAD frame of the STEP file, mm): status 'typed', recorded as such in
        the export's provenance (neither exact nor a fit). Never raises."""
        from suspkin.cad.pick.snap import typed_point

        r = typed_point(xyz, self.step_sha256, note)
        if not r.ok:
            return {"ok": False, "message": f"{key}: nothing assigned: {r.message}"}
        return self.assign(key, r)

    def assign_extra(self, key: str, result: SnapResult) -> dict[str, Any]:
        """Assign an extra point (anti-roll bar pickups, sensors: written under ``extra_points``). The key must not
        be a point of the topology. Never raises."""
        k = str(key)
        if not k or not all(c.isalnum() or c == "_" for c in k):
            return {"ok": False, "message": f"extra point key '{k}' must be letters, digits and underscores"}
        if k in self.descriptions or k.endswith("_R"):
            return {"ok": False, "message": f"{k} is a point of the topology: use assign"}
        if not isinstance(result, SnapResult) or not result.ok:
            why = result.message if isinstance(result, SnapResult) else "not a snap result"
            return {"ok": False, "message": f"{k}: nothing assigned: {why}"}
        bad = self._provenance_ok(k, result)
        if bad:
            return {"ok": False, "message": bad}
        self.extra[k] = result
        return {"ok": True, "message": f"extra point {k} assigned ({result.status}, {result.mode})"}

    def set_alignment(self, camber_deg: float | None = None, toe_deg: float | None = None) -> dict[str, Any]:
        """Stated static camber and toe (deg), written to the corner's ``alignment`` block and checked by the loader
        against the points. Never raises."""
        out = {}
        for k, v in (("camber_deg", camber_deg), ("toe_deg", toe_deg)):
            if v is None:
                continue
            try:
                f = float(v)
            except (TypeError, ValueError):
                return {"ok": False, "message": f"{k} must be a number"}
            if not math.isfinite(f):
                return {"ok": False, "message": f"{k} must be finite"}
            out[k] = f
        self.alignment = out
        return {"ok": True, "message": f"alignment {out or 'cleared'}"}

    def set_lengths(self, lengths: Mapping[str, float] | None) -> dict[str, Any]:
        """User-typed link lengths {"I-J": mm} (s06 input check 4), written to the corner's ``lengths``. Never
        raises."""
        out = {}
        for k, v in (lengths or {}).items():
            parts = str(k).split("-")
            if len(parts) != 2 or not all(p in self.descriptions for p in parts):
                return {"ok": False, "message": f"length key '{k}' must be 'I-J' of two point keys of this topology"}
            try:
                f = float(v)
            except (TypeError, ValueError):
                return {"ok": False, "message": f"length {k} must be a number (mm)"}
            if not (math.isfinite(f) and f > 0):
                return {"ok": False, "message": f"length {k} must be positive (mm)"}
            out[str(k)] = f
        self.lengths = out
        return {"ok": True, "message": f"{len(out)} stated length(s)"}

    def unassign(self, key: str) -> dict[str, Any]:
        """Remove an assignment. Never raises."""
        if key in self.assignments:
            del self.assignments[key]
            return {"ok": True, "message": f"{key} unassigned"}
        if key in self.extra:
            del self.extra[key]
            return {"ok": True, "message": f"extra point {key} unassigned"}
        return {"ok": False, "message": f"{key} was not assigned"}

    def points(self) -> dict[str, Arr]:
        """Assigned points (CAD frame, mm), left-side keys only."""
        return {k: r.point for k, r in self.assignments.items() if not k.endswith("_R")}

    # ------------------------------------------------------------------ frame
    def set_frame(self, preset: str | None = None, forward: str | None = None, up: str | None = None,
                  rotation: Any = None, origin: Any = None, ground: Any = None, centreline: Any = None,
                  axle_line: Any = None) -> dict[str, Any]:
        """Choose the CAD-to-vehicle frame. Axes: exactly one of ``preset`` (a key of ``FRAME_PRESETS``),
        ``forward`` + ``up`` (CAD axis codes such as '+Z', '+Y') or ``rotation`` (3 x 3, rows vehicle x, y, z in
        CAD components). Origin: ``origin`` (our origin as a CAD point) or ``ground`` + ``centreline`` +
        ``axle_line`` (each a CAD point, a snap result or an assigned key such as 'WC' or 'CP'). Returns {ok,
        message}; on an error the previous frame is kept. Never raises."""
        given = [preset is not None, forward is not None or up is not None, rotation is not None]
        if sum(given) != 1:
            return {"ok": False, "message": "give exactly one of preset, forward + up, or rotation"}
        try:
            if preset is not None:
                if preset not in FRAME_PRESETS:
                    return {"ok": False, "message": f"unknown preset '{preset}' (presets: {', '.join(FRAME_PRESETS)})"}
                forward, up = FRAME_PRESETS[preset]["forward"], FRAME_PRESETS[preset]["up"]
            if rotation is not None:
                from suspkin.model.frames import frame_rotation
                R = frame_rotation(np.asarray(rotation, float))
                fwd_c = up_c = None
            else:
                if forward is None or up is None:
                    return {"ok": False, "message": "give both forward and up axis codes"}
                R = rotation_from_axes(forward, up)
                fwd_c, up_c = str(forward).upper(), str(up).upper()
        except (ValueError, TypeError) as exc:
            return {"ok": False, "message": f"frame not set: {exc}"}
        if origin is not None and any(x is not None for x in (ground, centreline, axle_line)):
            return {"ok": False, "message": "give origin, or ground + centreline + axle_line, not both"}
        keys_ok = {"origin": (), "ground": ("CP",), "centreline": (), "axle_line": ("WC",) if self.axle == "front"
                   else ()}
        for nm, r in (("origin", origin), ("ground", ground), ("centreline", centreline), ("axle_line", axle_line)):
            if r is None:
                continue
            if isinstance(r, str):
                if r not in keys_ok[nm]:
                    if nm == "axle_line" and self.axle != "front":
                        return {"ok": False, "message": f"axle_line '{r}': this is a {self.axle} corner, and s01 puts "
                                                        "x = 0 on the FRONT axle line for the whole car: give a point "
                                                        "on the front axle line (e.g. the front wheel centre) or the "
                                                        "origin itself, not a point of this corner"}
                    allowed = ", ".join(keys_ok[nm]) or "none"
                    return {"ok": False, "message": f"{nm} '{r}' is not an allowed hardpoint key (allowed: {allowed});"
                                                    " give a CAD point or a snap result"}
                continue
            if isinstance(r, SnapResult):
                if not r.ok:
                    return {"ok": False, "message": f"{nm}: the snap was not successful: {r.message}"}
                sha = r.recipe.get("step_sha256")
                if sha and self.step_sha256 and sha != self.step_sha256:
                    return {"ok": False, "message": f"{nm}: the pick was made on another STEP file"}
                for want, row, what in (("ground", 2, "up"), ("centreline", 1, "lateral (left)")):
                    if nm == want and r.plane is not None:
                        c = abs(float(np.asarray(r.plane[1], float) @ R[row]))
                        if c < math.cos(math.radians(PLANE_TOL_DEG)):
                            ang = math.degrees(math.acos(min(1.0, c)))
                            return {"ok": False, "message": f"{nm}: the picked plane's normal is {ang:.2f} deg from "
                                                            f"the frame's {what} axis (more than {PLANE_TOL_DEG} deg):"
                                                            " wrong face or wrong frame"}
                continue
            if _vec3(r) is None:
                return {"ok": False, "message": f"{nm} must be a CAD point (3 finite numbers), a successful snap or "
                                                "an allowed hardpoint key"}
        self.frame = FrameSpec(R, fwd_c, up_c, preset, origin, ground, centreline, axle_line)
        return {"ok": True, "message": f"frame set ({preset or (f'{fwd_c} forward, {up_c} up' if fwd_c else 'custom')})"
                                       + ("" if self.origin_offset()[0] is not None else
                                          f"; {self.origin_offset()[1]}")}

    def clear_frame(self) -> None:
        self.frame = None

    def _ref_point(self, r: Any) -> Arr | None:
        if r is None:
            return None
        if isinstance(r, str):
            a = self.assignments.get(r)
            return None if a is None else a.point
        if isinstance(r, SnapResult):
            return r.point if r.ok else None
        return _vec3(r)

    def origin_offset(self) -> tuple[Arr | None, str]:
        """Our origin in CAD coordinates (mm) and a status text."""
        f = self.frame
        if f is None:
            return None, "frame not set"
        if f.origin is not None:
            o = self._ref_point(f.origin)
            return (o, "origin given") if o is not None else (None, f"origin reference {f.origin!r} not assigned")
        missing = [k for k in ("ground", "centreline", "axle_line") if getattr(f, k) is None]
        if missing:
            return None, "origin not set: give origin, or " + ", ".join(missing)
        pts = {k: self._ref_point(getattr(f, k)) for k in ("ground", "centreline", "axle_line")}
        unres = [f"{k} ({getattr(f, k)!r})" for k, p in pts.items() if p is None]
        if unres:
            return None, "origin references not assigned yet: " + ", ".join(unres)
        R = f.R
        o_iso = np.array([(R @ pts["axle_line"])[0], (R @ pts["centreline"])[1], (R @ pts["ground"])[2]])
        return R.T @ o_iso, "origin from ground, centre plane and front axle line"

    def frame_status(self) -> str:
        """'frame not set', 'frame incomplete: …' or 'frame set'."""
        if self.frame is None:
            return "frame not set"
        o, msg = self.origin_offset()
        return "frame set" if o is not None else f"frame incomplete: {msg}"

    def suggest_frame(self, wheel_centres: Mapping[str, Any] | None = None, ground: Any = None,
                      ground_points: Mapping[str, Any] | None = None) -> FrameSuggestion | None:
        """``suggest_frame`` with this corner's WC (as its corner id) and CP (as its tyre-bottom point) added to
        what is given. Only suggests: the session's frame is not touched."""
        W = dict(wheel_centres or {})
        G = dict(ground_points or {})
        if "WC" in self.assignments:
            W.setdefault(self.corner_id, self.assignments["WC"].point)
        if "CP" in self.assignments:
            G.setdefault(self.corner_id, self.assignments["CP"].point)
        return suggest_frame(W, ground, G or None)

    def set_wheel(self, loaded_radius: float | None) -> dict[str, Any]:
        """The static loaded radius (mm), needed unless CP is picked. Never raises."""
        if loaded_radius is None:
            self.loaded_radius = None
            return {"ok": True, "message": "loaded radius cleared"}
        try:
            r = float(loaded_radius)
        except (TypeError, ValueError):
            return {"ok": False, "message": "loaded_radius must be a number (mm)"}
        if not (math.isfinite(r) and r > 0):
            return {"ok": False, "message": "loaded_radius must be positive (mm)"}
        self.loaded_radius = r
        return {"ok": True, "message": f"loaded radius {r:g} mm"}

    # ------------------------------------------------------------------ status
    def status(self) -> dict[str, Any]:
        """The checklist: every required and optional key with 'assigned' or 'missing' (and the pick's status and
        mode), the missing required keys, the frame status, the wheel status and ``complete``. Never raises."""
        def row(k: str) -> dict[str, Any]:
            r = self.assignments.get(k)
            if r is None:
                return {"state": "missing", "description": self.descriptions.get(k, "")}
            return {"state": "assigned", "status": r.status, "mode": r.mode, "point": [float(c) for c in r.point],
                    "residual_rms_mm": r.residual_rms_mm, "description": self.descriptions.get(k, "")}
        missing = [k for k in self.required if k not in self.assignments]
        wheel = ("CP picked" if "CP" in self.assignments else f"loaded radius {self.loaded_radius:g} mm"
                 if self.loaded_radius else "missing: pick CP or set the loaded radius")
        fr = self.frame_status()
        right = {k: row(k) for k in self.assignments if k.endswith("_R")}
        return {"topology": self.topology.suspension, "topology_note": self.topology_note,
                "required": {k: row(k) for k in self.required}, "optional": {k: row(k) for k in self.optional},
                "right_side": right, "unused": list(self.unused), "missing": missing,
                "assigned": [k for k in self.assignments], "frame": fr, "wheel": wheel,
                "fits": [k for k, r in self.assignments.items() if r.status == "fit"],
                "complete": not missing and fr == "frame set" and not wheel.startswith("missing")}

    # ------------------------------------------------------------------ document
    def to_document(self) -> tuple[dict[str, Any] | None, list[str]]:
        """The hardpoint document (``suspkin.hardpoints/1``), or None and the reasons. Points in the CAD frame (mm)
        with ``frame: CAD_AXES`` for an axis-code frame; for a custom rotation the points are converted to ISO 8855
        (frame ISO8855) and the rotation is recorded in the provenance. Never raises."""
        st = self.status()
        why = []
        if st["missing"]:
            why.append("required hardpoints missing: " + ", ".join(st["missing"]))
        if st["frame"] != "frame set":
            why.append(st["frame"])
        if st["wheel"].startswith("missing"):
            why.append("wheel " + st["wheel"])
        if why:
            return None, why
        f = self.frame
        o, omsg = self.origin_offset()
        R = f.R
        block = copy.deepcopy(self.block)
        pts = self.points()
        sc = float(self.length_scale)
        if f.forward is not None and sc == 1.0:
            conv = {"frame": "CAD_AXES", "cad_axes": {"forward": f.forward, "up": f.up}, "units": "mm",
                    "origin": "ground plane, mid-track, front-axle line (s01), from the pick session's frame",
                    "origin_offset": [float(c) + 0.0 for c in o]}
            out_pts = {k: [float(c) + 0.0 for c in v] for k, v in pts.items()}
            st_blk = block.get("steering")
            if isinstance(st_blk, Mapping) and "axis" in st_blk:      # block vectors are vehicle axes: to CAD
                block["steering"] = dict(st_blk, axis=[float(c) + 0.0 for c in R.T @ np.asarray(st_blk["axis"],
                                                                                                 float)])
        else:
            conv = {"frame": "ISO8855", "units": "mm",
                    "origin": "ground plane, mid-track, front-axle line (s01); points converted from the CAD "
                              "frame with the session's " + ("custom rotation" if f.forward is None else
                                                             "frame") + " (provenance.frame)"
                              + (f" and scaled by {sc:g} (unit override)" if sc != 1.0 else "")}
            out_pts = {k: [float(c) + 0.0 for c in sc * (R @ (v - o))] for k, v in pts.items()}
        ordered = {k: out_pts[k] for k in self.required + self.optional if k in out_pts}
        corner: dict[str, Any] = {"id": self.corner_id, "side": self.side}
        if self.symmetric_partner:
            corner["symmetric_partner"] = self.symmetric_partner
        corner.update(topology=block, points=ordered)
        if self.extra:
            corner["extra_points"] = {k: ([float(c) + 0.0 for c in r.point] if f.forward is not None and sc == 1.0
                                          else [float(c) + 0.0 for c in sc * (R @ (r.point - o))])
                                      for k, r in self.extra.items()}
        if self.loaded_radius is not None:
            corner["wheel"] = {"loaded_radius": float(self.loaded_radius)}
        if self.alignment:
            corner["alignment"] = dict(self.alignment)
        if self.lengths:
            corner["lengths"] = dict(self.lengths)
        corner["provenance"] = {"cad_pick": self.provenance()}
        assumed = sorted(k for k, r in self.assignments.items() if not k.endswith("_R") and r.recipe.get("assumed"))
        if assumed:
            from suspkin.cad.pick.assume import label_for, signature
            LABEL, NOTE = label_for((block.get("steering") or {}).get("type", "rack") == "rack")
            # read by the app (point properties), the setup checker (an info item; the steering checks not run while
            # the points are as placed: ``assume.assumed_status`` compares the signature with the current points)
            corner["provenance"]["points"] = {k: {"source": LABEL, "note": NOTE} for k in assumed}
            mm = {k: float(self.length_scale) * v for k, v in pts.items()}
            corner["provenance"]["assumed"] = {"steering": assumed, "note": NOTE,
                                               "values": {k: list(ordered[k]) for k in assumed if k in ordered},
                                               "signature": signature(mm, assumed)}
        if self.damper_skipped:
            corner["provenance"]["skipped"] = {"damper": "damper not designed yet: left out of the model (no wheel "
                                                         "rate); skipped in the STEP import"}
        sfile = Path(self.step_file).name if self.step_file else None
        doc = {"schema": "suspkin.hardpoints/1", "name": self.name or f"{self.corner_id} picked from {sfile or 'CAD'}",
               "source": f"{sfile or 'STEP file'} (sha256 {(self.step_sha256 or '')[:16]}), hardpoints picked by "
                         "the user on exact B-rep geometry (suspkin.cad.pick)",
               "axle": self.axle, "conventions": conv, "corners": [corner],
               **({"vehicle": copy.deepcopy(self.vehicle)} if self.vehicle else {}),
               "provenance": {"importer": "suspkin.cad.pick", "step_file": sfile, "step_sha256": self.step_sha256,
                              "units": dict(self.units), "frame": f.to_dict(), "origin_note": omsg,
                              **({"length_scale": sc} if sc != 1.0 else {})}}
        return doc, []

    def provenance(self) -> dict[str, Any]:
        """Per point: file, face reference(s), mode, exact or fit, residual."""
        sfile = Path(self.step_file).name if self.step_file else None
        out = {}
        for k, r in self.assignments.items():
            out[k] = {"file": sfile, "mode": r.mode, "exact": r.exact, "status": r.status,
                      "residual_rms_mm": r.residual_rms_mm, "residual_max_mm": r.residual_max_mm,
                      "recipe": copy.deepcopy(r.recipe)}
        return out

    def export(self, out: str | Path, partner: Any = None, require_valid: bool = True) -> dict[str, Any]:
        """Validate and write the hardpoint YAML (the CAD link's writer). Nothing is written when the session is
        incomplete or, with ``require_valid``, a check fails. Returns {ok, path, errors, warnings, validation}.
        Never raises for session problems."""
        doc, why = self.to_document()
        if doc is None:
            return {"ok": False, "path": None, "errors": why, "warnings": [], "validation": None}
        val = self.validate(partner)
        if require_valid and val["errors"]:
            return {"ok": False, "path": None, "errors": val["errors"], "warnings": val["warnings"],
                    "validation": val}
        from suspkin.cad.link import CadImportReport, _write

        rep = CadImportReport(documents={self.axle: doc})
        _write(rep, Path(out))
        return {"ok": True, "path": rep.written[self.axle], "errors": [], "warnings": val["warnings"],
                "validation": val}

    # ------------------------------------------------------------------ validation
    def validate(self, partner: Any = None, checker: bool = True) -> dict[str, Any]:
        """The CAD import checks that the data allow (see the module docstring). ``partner``: the other axle (a
        ``PickSession`` or a hardpoint YAML path) for the wheelbase check. Returns {ok, errors, warnings, checks,
        not_run, findings}. Never raises."""
        try:
            return self._validate(partner, checker)
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "errors": [f"validation failed: {type(exc).__name__}: {exc}"], "warnings": [],
                    "checks": {}, "not_run": {}, "findings": []}

    def _validate(self, partner: Any, checker: bool) -> dict[str, Any]:
        from suspkin.cad.link import DEFAULT_CHECKS, CadImportReport, CadMap, _sanity, _symmetry, _unit_hint

        out: dict[str, Any] = {"errors": [], "warnings": [], "checks": {}, "not_run": {}, "findings": []}
        cm = CadMap()
        P = {k: float(self.length_scale) * v for k, v in self.points().items()}
        rep = CadImportReport()
        _unit_hint({(k, "left"): v for k, v in P.items()}, rep)
        out["errors"] += [i.message for i in rep.issues]
        out["checks"].update(rep.checks)
        doc, why = self.to_document()
        if doc is None:
            lo, hi = (float(v) for v in DEFAULT_CHECKS["link_length_mm"])
            lens, bad = {}, []
            for i, j, what in self.link_pairs:
                if i in P and j in P:
                    L = float(np.linalg.norm(P[j] - P[i]))
                    lens[f"{i}-{j}"] = round(L, 6)
                    if "axis" not in what and not lo <= L <= hi:     # links only: axis points may be close
                        bad.append(f"{i}-{j} {L:.1f}")
            out["checks"]["link_lengths_mm"] = lens
            if bad:
                out["errors"].append(f"link lengths outside [{lo:g}, {hi:g}] mm (wrong units or a misassigned point?):"
                                     f" {', '.join(bad)}")
            n_pairs = sum(1 for i, j, _ in self.link_pairs if not (i in P and j in P))
            if n_pairs:
                out["not_run"]["link_lengths"] = f"{n_pairs} link(s) not checked: an end point is missing"
            o, _ = self.origin_offset()
            if o is not None and "WC" in P:
                track = 2.0 * float((self.frame.R @ (P["WC"] - float(self.length_scale) * o))[1])
                out["checks"]["track_mm"] = round(track, 3)
                tlo, thi = (float(v) for v in DEFAULT_CHECKS["track_mm"])
                if not tlo <= track <= thi:
                    out["errors"].append(f"track 2·y_WC = {track:.1f} mm outside [{tlo:g}, {thi:g}] mm")
            else:
                out["not_run"]["track"] = "needs WC and a complete frame"
            for k in ("s06_input_checks", "setup_checker", "wheelbase", "symmetry"):
                out["not_run"][k] = "corner incomplete: " + "; ".join(why)
            out["ok"] = not out["errors"]
            return out
        rep = CadImportReport(documents={self.axle: doc})
        if partner is not None:
            pdoc = None
            if isinstance(partner, PickSession):
                pdoc, pwhy = partner.to_document()
                if pdoc is None:
                    out["not_run"]["wheelbase"] = "partner incomplete: " + "; ".join(pwhy)
            else:
                pdoc = yaml.safe_load(Path(partner).read_text(encoding="utf-8"))
            if pdoc is not None:
                pax = str(pdoc.get("axle") or ("rear" if self.axle == "front" else "front"))
                if pax == self.axle:
                    out["not_run"]["wheelbase"] = f"partner is also a {pax} axle"
                else:
                    rep.documents[pax] = pdoc
        else:
            out["not_run"]["wheelbase"] = "no partner axle given"
        files = _sanity(rep, cm)
        out["errors"] += [i.message for i in rep.issues]
        if self.axle != "front" and self.axle in files:
            # s01: x = 0 on the FRONT axle line for the whole car, so a rear wheel centre sits a wheelbase behind
            c = next(c for c in files[self.axle].corners.values() if not c.mirrored)
            x = float(c.points["WC"][0])
            wlo, whi = (float(v) for v in DEFAULT_CHECKS["wheelbase_mm"])
            out["checks"]["rear_wc_x_mm"] = round(x, 3)
            if not wlo <= -x <= whi:
                out["errors"].append(f"{self.axle} corner: WC at x = {x:.1f} mm, but the origin must be on the front "
                                     f"axle line (s01), so x_WC should be minus a wheelbase in [{wlo:g}, {whi:g}] mm:"
                                     " the axle_line / origin reference is not on the front axle")
        out["checks"].update(rep.checks)
        right = {(k[:-2], "right"): v.point for k, v in self.assignments.items() if k.endswith("_R")}
        if right and rep.ok:
            pts = {(k, "left"): np.asarray(v, float) for k, v in P.items()}
            pts.update(right)
            if self.frame.forward is not None and self.length_scale == 1.0:
                srep = CadImportReport(documents={self.axle: doc})
                _symmetry(pts, srep, cm)
                out["warnings"] += srep.warnings
                out["checks"].update(srep.checks)
            else:
                out["not_run"]["symmetry"] = "custom-rotation frame or unit override: points exported in ISO 8855"
        elif not right:
            out["not_run"]["symmetry"] = "no right-side point picked (KEY_R)"
        if checker and self.axle in files:
            from suspkin.diagnostics.run import diagnose_corner

            hf = files[self.axle]
            c = next(c for c in hf.corners.values() if not c.mirrored)
            r = diagnose_corner(c, hf)
            out["findings"] = [{"id": f.id, "severity": f.severity, "title": f.title} for f in r.findings]
            out["checks"]["setup_checker_worst"] = r.worst
        elif checker:
            out["not_run"]["setup_checker"] = "the corner did not load"
        out["ok"] = not out["errors"]
        return out

    # ------------------------------------------------------------------ save / load
    def to_picks(self) -> dict[str, Any]:
        """The ``suspkin.picks/1`` document."""
        pts = {k: pick_to_dict(r) for k, r in self.assignments.items()}
        return {"schema": PICKS_SCHEMA,
                "step": {"file": self.step_file, "sha256": self.step_sha256, "units": dict(self.units)},
                "corner": {"id": self.corner_id, "side": self.side, "axle": self.axle, "name": self.name,
                           "symmetric_partner": self.symmetric_partner},
                "topology": copy.deepcopy(self.block),
                "frame": self.frame.to_dict() if self.frame is not None else None,
                "wheel": {"loaded_radius": self.loaded_radius}, "vehicle": copy.deepcopy(self.vehicle) or None,
                "alignment": dict(self.alignment) or None, "lengths": dict(self.lengths) or None,
                "points": pts, "extra_points": {k: pick_to_dict(r) for k, r in self.extra.items()} or None,
                **({"length_scale": float(self.length_scale)} if self.length_scale != 1.0 else {})}

    @staticmethod
    def from_picks(doc: Mapping[str, Any]) -> "PickSession":
        """Rebuild a session from a ``suspkin.picks/1`` document. The document is validated first
        (``validate_picks_doc``) and every point goes through ``assign``, so an unknown key, a missing status, a
        status that does not match the mode (a fit can never load as exact) or a pick from another STEP file is
        refused. Raises ``ValueError`` naming every problem."""
        errs = validate_picks_doc(doc)
        if errs:
            raise ValueError("picks file not valid:\n  - " + "\n  - ".join(errs))
        c = doc.get("corner") or {}
        s = PickSession(doc["topology"], corner_id=c.get("id", "FL"), side=c.get("side", "left"),
                        axle=c.get("axle", "front"), name=c.get("name") or "",
                        symmetric_partner=c.get("symmetric_partner"), vehicle=doc.get("vehicle"))
        st = doc.get("step") or {}
        s.step_file, s.step_sha256, s.units = st.get("file"), st.get("sha256"), dict(st.get("units") or {})
        s.length_scale = float(doc.get("length_scale") or 1.0)
        bad = []
        for k, p in (doc.get("points") or {}).items():
            r = s.assign(k, pick_from_dict(p))
            if not r["ok"]:
                bad.append(r["message"])
        for k, p in (doc.get("extra_points") or {}).items():
            r = s.assign_extra(k, pick_from_dict(p))
            if not r["ok"]:
                bad.append(r["message"])
        for fn, arg in ((s.set_wheel, (doc.get("wheel") or {}).get("loaded_radius")),
                        (lambda a: s.set_alignment(**a), doc.get("alignment") or {}),
                        (s.set_lengths, doc.get("lengths") or {})):
            r = fn(arg)
            if not r["ok"]:
                bad.append(r["message"])
        f = doc.get("frame")
        if f:
            def ref(r: Any) -> Any:
                if r is None or isinstance(r, str):
                    return r
                if "recipe" in r:
                    return pick_from_dict(r)
                return np.asarray(r["point"], float)
            kw = {k: ref(f.get(k)) for k in ("origin", "ground", "centreline", "axle_line")}
            if f.get("rotation") is not None:
                res = s.set_frame(rotation=f["rotation"], **kw)
            else:
                res = s.set_frame(forward=f["forward"], up=f["up"], **kw)
            if not res["ok"]:
                bad.append(f"frame: {res['message']}")
            elif s.frame is not None:
                s.frame.preset = f.get("preset")
        if bad:
            raise ValueError("picks file not valid:\n  - " + "\n  - ".join(bad))
        return s


_PICK_KEYS = {"point", "status", "mode", "residual_rms_mm", "residual_max_mm", "recipe", "axis", "plane", "radius"}
_TOP_KEYS = {"schema", "step", "corner", "topology", "frame", "wheel", "vehicle", "alignment", "lengths", "points",
             "extra_points", "length_scale"}


def pick_to_dict(r: SnapResult) -> dict[str, Any]:
    """One pick as stored in a picks file."""
    d: dict[str, Any] = {"point": [float(c) for c in r.point], "status": r.status, "mode": r.mode,
                         "residual_rms_mm": r.residual_rms_mm, "residual_max_mm": r.residual_max_mm,
                         "recipe": copy.deepcopy(r.recipe)}
    if r.radius is not None:
        d["radius"] = float(r.radius)
    if r.axis is not None:
        d["axis"] = {"origin": [float(c) for c in r.axis[0]], "direction": [float(c) for c in r.axis[1]]}
    if r.plane is not None:
        d["plane"] = {"origin": [float(c) for c in r.plane[0]], "normal": [float(c) for c in r.plane[1]]}
    return d


def _check_pick(p: Any, where: str) -> list[str]:
    from suspkin.cad.pick.snap import recipe_status

    if not isinstance(p, Mapping):
        return [f"{where}: must be a mapping"]
    errs = [f"{where}: unknown key '{k}'" for k in p if k not in _PICK_KEYS]
    if _vec3(p.get("point")) is None:
        errs.append(f"{where}: point must be 3 finite numbers")
    st = p.get("status")
    if st not in ("exact", "fit", "typed"):
        errs.append(f"{where}: status must be 'exact', 'fit' or 'typed', got {st!r}")
    if not isinstance(p.get("recipe"), Mapping):
        errs.append(f"{where}: recipe missing")
        return errs
    want = recipe_status(p["recipe"])
    if want is None:
        errs.append(f"{where}: the recipe names no known mode")
    elif st in ("exact", "fit", "typed") and st != want:
        errs.append(f"{where}: status '{st}' does not match its recipe ({want}): a fit can never be exact")
    m = p.get("mode")
    rm = p["recipe"].get("combine") or p["recipe"].get("mode") or ("csys_origin" if "csys" in p["recipe"] else None)
    if st == "typed" and _vec3(p["recipe"].get("point")) is None:
        errs.append(f"{where}: a typed point must carry its coordinates in the recipe")
    if m != rm:
        errs.append(f"{where}: mode {m!r} differs from the recipe's {rm!r}")
    if st == "fit" and p.get("residual_rms_mm") is None:
        errs.append(f"{where}: a fit must carry its residual")
    for k in ("axis", "plane"):
        v = p.get(k)
        if v is not None:
            names = ("origin", "direction") if k == "axis" else ("origin", "normal")
            if not isinstance(v, Mapping) or any(_vec3(v.get(n)) is None for n in names):
                errs.append(f"{where}: {k} must have {names[0]} and {names[1]} as 3-vectors")
    return errs


def validate_picks_doc(doc: Any) -> list[str]:
    """Schema check of a ``suspkin.picks/1`` document: every problem, or [] when it is valid."""
    if not isinstance(doc, Mapping) or doc.get("schema") != PICKS_SCHEMA:
        return [f"not a picks file (schema must be '{PICKS_SCHEMA}')"]
    errs = [f"unknown top-level key '{k}'" for k in doc if k not in _TOP_KEYS]
    if not isinstance(doc.get("topology"), Mapping):
        errs.append("topology block missing")
    st = doc.get("step")
    if not isinstance(st, Mapping) or not isinstance(st.get("sha256"), str) or len(st.get("sha256", "")) != 64:
        errs.append("step.sha256 missing: a picks file binds to one STEP file")
    c = doc.get("corner")
    if c is not None and (not isinstance(c, Mapping) or c.get("side", "left") not in ("left", "right")
                          or c.get("axle", "front") not in ("front", "rear")):
        errs.append("corner must be {id, side: left|right, axle: front|rear, ...}")
    for sec in ("points", "extra_points"):
        pts = doc.get(sec)
        if pts is None:
            continue
        if not isinstance(pts, Mapping):
            errs.append(f"{sec} must be a mapping")
            continue
        for k, p in pts.items():
            errs += _check_pick(p, f"{sec}.{k}")
    f = doc.get("frame")
    if f is not None:
        if not isinstance(f, Mapping):
            errs.append("frame must be a mapping")
        else:
            unknown = set(f) - {"preset", "forward", "up", "rotation", "origin", "ground", "centreline", "axle_line"}
            errs += [f"frame: unknown key '{k}'" for k in sorted(unknown)]
            for k in ("origin", "ground", "centreline", "axle_line"):
                r = f.get(k)
                if isinstance(r, Mapping):
                    errs += _check_pick(r, f"frame.{k}") if "recipe" in r else (
                        [] if _vec3(r.get("point")) is not None else [f"frame.{k}: point must be a 3-vector"])
    return errs


def pick_from_dict(p: Mapping[str, Any]) -> SnapResult:
    """A stored pick as a ``SnapResult`` (validate the document first: ``validate_picks_doc``)."""
    ax = p.get("axis")
    pl = p.get("plane")
    return SnapResult(str(p["status"]), str(p["mode"]), "stored pick", point=np.asarray(p["point"], float),
                      axis=None if not ax else (np.asarray(ax["origin"], float), np.asarray(ax["direction"], float)),
                      plane=None if not pl else (np.asarray(pl["origin"], float), np.asarray(pl["normal"], float)),
                      radius=p.get("radius"), residual_rms_mm=p.get("residual_rms_mm"),
                      residual_max_mm=p.get("residual_max_mm"), recipe=copy.deepcopy(dict(p["recipe"])))


def save_picks(session: PickSession, path: str | Path) -> Path:
    """Write the session as a ``suspkin.picks/1`` YAML file."""
    path = Path(path)
    path.write_text("# suspkin.picks/1: hardpoints picked on a STEP assembly (suspkin.cad.pick)\n"
                    + yaml.safe_dump(session.to_picks(), sort_keys=False, width=120), encoding="utf-8")
    return path


def load_picks(path: str | Path) -> PickSession:
    """Read a ``suspkin.picks/1`` file into a session. Raises ``ValueError`` for a file that is not one."""
    return PickSession.from_picks(yaml.safe_load(Path(path).read_text(encoding="utf-8")))
