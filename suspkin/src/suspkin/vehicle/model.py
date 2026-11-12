"""Full-vehicle kinematic model: four corners on one body moving over a flat ground plane (s01 "Euler angle
order", "Body-referenced and ground-referenced angles"; s06 "Driving coordinates", geometric contact point).

Frames and signs (s01, fixed):

* **Body frame** = the reference frame of the front hardpoint file: ISO 8855 (x forward, y left, z up), origin
  on the static ground, mid-track, on the front axle line. The rear file is brought into it by its own CAD
  frame and origin offset (the ULM019 rear file's z = 0 is the rear tyre bottom R03, 0.25 mm above F03: the
  rear points move up 0.25 mm), or by an explicit ``offsets`` entry.
* **Corners** FL, FR, RL, RR (s01 wheel numbering). Every corner is solved on the left-wheel template; a right
  corner's points are mirrored with M = diag(1, −1, 1) (s01). The left corner of each axle is measured and the
  right one mirrored (``symmetric_partner``), or both are given explicitly for an asymmetric car.
* **Body motion** relative to the ground (OptimumKinematics style): heave z (mm, body up +, so +z rebounds the
  wheels), roll φ (right-hand about +x: right side down +), pitch θ (right-hand about +y: nose down +) and rack
  travel s (mm toward +y, shared by both front corners: the right template takes −s). The body pose is
  r_ground = R (r_body − c) + c + z e_z with R = R_y(θ) R_x(φ) (s01 intrinsic Z-Y′-X″ with yaw 0) about the
  reference point c (default: on the design ground, centreline, mid-wheelbase).
* **Ground**: one flat plane. At design it is the plane fitted through the four static disc contact points
  (n0, d0); for a symmetric car it contains all four exactly (ULM019: 0.25 mm lower at the front axle than at
  the rear, i.e. the CAD car sits 0.0092° nose-down on it). Seen from the body the plane is n_B·r = d_B with
  n_B = Rᵀ n0 and d_B = d0 − n0·c − z n0_z + n_B·c; any residual of the fit (an asymmetric car) is kept as a
  per-corner ground level so that zero motion is the static design exactly.
* **Wheel travel** follows from each tyre contact staying on the ground: the corner's travel driver is the
  ``ground_contact`` row (s06 geometric contact point, any ground attitude): the lowest point of the rigid disc
  of radius R lies on the plane. R = R_L (rigid tyre, default) or R_L − δ with a linear vertical tyre
  (``LinearTyre``: δ = ΔF_z/k_t for a stated per-corner load change; the load-equilibrium coupling is the
  extension point, not solved here).

The corners share no constraint (no ARB on ULM019), so a vehicle pose is four corner solves driven by shared
parameters; each is kept on its assembly branch by Algorithm C continuation (s06) along the straight motion
line from a solved start.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.forces.structure import CadFrame
from suspkin.model.corner import GROUND_PARAMS, GROUND_RADIUS, CornerModel, build_corner, driver_param
from suspkin.model.hardpoints import CornerHardpoints, HardpointFile, load_hardpoints, load_hardpoints_dict
from suspkin.solver.constraints import GroundContact
from suspkin.status import Status

Arr = NDArray[np.float64]
M = np.diag([1.0, -1.0, 1.0])
EZ = np.array([0.0, 0.0, 1.0])
MOTION_VARS = ("heave", "roll", "pitch", "rack")
#: units of the motion variables (heave mm, roll and pitch deg, rack mm)
MOTION_UNITS = {"heave": "mm", "roll": "deg", "pitch": "deg", "rack": "mm"}
CORNERS = ("FL", "FR", "RL", "RR")


class VehicleError(ValueError):
    """Raised at the user-facing boundary for inconsistent vehicle input (files, offsets, corners)."""


@dataclass(frozen=True)
class VehicleMotion:
    """Body motion relative to the ground: heave (mm, body up +), roll (deg, right side down +), pitch (deg,
    nose down +), rack travel (mm toward +y). All zero = the static design."""

    heave_mm: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    rack_mm: float = 0.0

    def vector(self) -> Arr:
        """(heave, roll, pitch, rack) in the units of ``MOTION_UNITS``."""
        return np.array([self.heave_mm, self.roll_deg, self.pitch_deg, self.rack_mm], dtype=float)

    @staticmethod
    def from_vector(v: Sequence[float]) -> "VehicleMotion":
        """Inverse of ``vector``."""
        return VehicleMotion(*(float(x) for x in v))

    def to_dict(self) -> dict[str, float]:
        """Plain dict."""
        return {"heave_mm": self.heave_mm, "roll_deg": self.roll_deg, "pitch_deg": self.pitch_deg,
                "rack_mm": self.rack_mm}


# ------------------------------------------------------------------------------------------------ tyres

@dataclass(frozen=True)
class RigidTyre:
    """Rigid tyre: the rolling radius is the static loaded radius R_L at every pose (default, s01 contact)."""

    def radius(self, corner: "VehicleCorner", motion: VehicleMotion) -> float:
        """Effective radius (mm)."""
        return corner.model.loaded_radius


@dataclass(frozen=True)
class LinearTyre:
    """Linear vertical tyre (extension point): R = R_L − ΔF_z/k_t with ``k_t`` (N/mm) and ``load_change``
    {corner: ΔF_z (N), + = more load than static} or a callable (corner name, motion) -> ΔF_z. The vertical
    load is an input here: the tool does not yet solve vertical equilibrium with the springs."""

    k_t: float
    load_change: Mapping[str, float] | Callable[[str, VehicleMotion], float] = field(default_factory=dict)

    def radius(self, corner: "VehicleCorner", motion: VehicleMotion) -> float:
        """Effective radius (mm)."""
        lc = self.load_change
        dF = lc(corner.name, motion) if callable(lc) else float(lc.get(corner.name, 0.0))
        return corner.model.loaded_radius - dF / self.k_t


# ------------------------------------------------------------------------------------------------ model

@dataclass
class VehicleCorner:
    """One corner: its left-template model (drivers ``ground_contact`` [+ ``rack_travel``]) in the body frame,
    the side it represents and whether its points are mirrored (right corners)."""

    name: str
    axle: str
    side: str
    model: CornerModel
    mirrored: bool
    source: str = ""

    @property
    def has_rack(self) -> bool:
        return "rack_travel" in self.model.drivers

    def to_vehicle(self, r: Arr) -> Arr:
        """Template point or vector -> body (vehicle) frame."""
        return M @ np.asarray(r, float) if self.mirrored else np.asarray(r, float)


@dataclass
class VehicleModel:
    """Four corners on one body (see the module docstring). ``n0``/``d0`` is the design ground plane in the
    body frame, ``levels[c]`` each corner's design contact height n0·P (= d0 for a symmetric car),
    ``ref_point`` the rotation centre c, ``c_factor`` the rack travel per pinion revolution (mm/rev, Setup)."""

    corners: dict[str, VehicleCorner]
    n0: Arr
    d0: float
    levels: dict[str, float]
    ref_point: Arr
    c_factor: float | None = None
    tyre: Any = field(default_factory=RigidTyre)
    vehicle_data: dict[str, Any] = field(default_factory=dict)
    sources: dict[str, str] = field(default_factory=dict)
    hardpoint_files: dict[str, HardpointFile] = field(default_factory=dict)
    offsets: dict[str, Arr] = field(default_factory=dict)
    name: str = ""
    #: anti-roll bars by axle ('front' | 'rear'), left-template points in this vehicle's body frame (suspkin.arb)
    arbs: dict[str, Any] = field(default_factory=dict)
    #: axle-level ends ('front' | 'rear' -> ``vehicle.axle_end.AxleEnd``: a solid axle or twist beam in the body
    #: frame); their wheels are not in ``corners`` (parity 2)
    axle_ends: dict[str, Any] = field(default_factory=dict)

    def wheel_names(self) -> tuple[str, ...]:
        """The four wheel names (FL, FR, RL, RR): corner wheels and axle-end wheels."""
        return CORNERS

    def axle_end_of(self, wheel: str) -> Any:
        """The axle end carrying ``wheel``, or None for a corner wheel."""
        for e in self.axle_ends.values():
            if wheel in e.wheels:
                return e
        return None

    def with_arb(self, axle: str, spec: Any, shift: bool = True) -> "VehicleModel":
        """A copy of the vehicle with ``spec`` (``suspkin.arb.ARBSpec`` in the axle file's reference frame, or None to
        remove) on ``axle``; the spec is translated by the axle's offset into the body frame when ``shift``. The ARB adds
        no constraint: the corners and their solutions are shared with this vehicle."""
        from dataclasses import replace as _replace
        if axle not in ("front", "rear"):
            raise VehicleError(f"unknown axle '{axle}' (front | rear)")
        arbs = dict(self.arbs)
        if spec is None:
            arbs.pop(axle, None)
        else:
            arbs[axle] = spec.shifted(self.offsets.get(axle, np.zeros(3))) if shift else spec
        return _replace(self, arbs=arbs)

    # --------------------------------------------------------------- geometry
    def axle_corners(self, axle: str) -> tuple[str, str]:
        """(left, right) corner names of an axle."""
        return ("FL", "FR") if axle == "front" else ("RL", "RR")

    def design_contact(self, name: str) -> Arr:
        """Static disc contact point of a corner in the body frame (mm, along the design ground normal)."""
        e = self.axle_end_of(name) if self.axle_ends else None
        if e is not None:
            return e.design_contact(name, self.n0)
        c = self.corners[name]
        X = c.model.system.state(c.model.q0)
        C, S = X.pt("WC"), X.pt("SP")
        a = (S - C) / np.linalg.norm(S - C)
        n = c.to_vehicle(self.n0) if c.mirrored else self.n0
        u = -n + float(n @ a) * a
        P = C + con_radius(c.model) * u / np.linalg.norm(u)
        return c.to_vehicle(P)

    def design_wheel_centre(self, name: str) -> Arr:
        e = self.axle_end_of(name) if self.axle_ends else None
        if e is not None:
            return e.design_wheel_centre(name)
        c = self.corners[name]
        return c.to_vehicle(c.model.system.state(c.model.q0).pt("WC"))

    @property
    def wheelbase_mm(self) -> float:
        """Design wheelbase from the geometry: mean of the left and right contact-point x distances."""
        f = 0.5 * (self.design_contact("FL") + self.design_contact("FR"))
        r = 0.5 * (self.design_contact("RL") + self.design_contact("RR"))
        return float(f[0] - r[0])

    def track_mm(self, axle: str, at: str = "contact") -> float:
        """Design track (mm) between the contact points (default) or the wheel centres of an axle."""
        L, R = self.axle_corners(axle)
        if at == "contact":
            return float(self.design_contact(L)[1] - self.design_contact(R)[1])
        return float(self.design_wheel_centre(L)[1] - self.design_wheel_centre(R)[1])

    # --------------------------------------------------------------- ground and parameters
    def ground_plane(self, motion: VehicleMotion | Sequence[complex]) -> tuple[Arr, Any]:
        """Ground plane seen from the body, (n_B, d_B): n_B·r = d_B. Accepts complex motion components (the
        complex step of the path derivatives)."""
        z, phi, th, _ = _motion_tuple(motion)
        phi, th = phi * math.pi / 180.0, th * math.pi / 180.0
        cp, sp, ct, st = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th)
        Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]], dtype=complex)
        Ry = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]], dtype=complex)
        R = Ry @ Rx
        n = R.T @ self.n0
        c = self.ref_point
        d = self.d0 - float(self.n0 @ c) - z * self.n0[2] + n @ c
        return n, d

    def corner_params(self, name: str, motion: VehicleMotion | Sequence[complex],
                      radius: float | None = None) -> dict[str, Any]:
        """Parameter overrides of corner ``name`` for a body motion: template ground normal, plane offset (with
        the corner's ground level), rolling radius and rack travel (right template: −s)."""
        c = self.corners[name]
        n, d = self.ground_plane(motion)
        nt = M @ n if c.mirrored else n
        out: dict[str, Any] = {GROUND_PARAMS[i]: nt[i] for i in range(3)}
        out[driver_param("ground_contact")] = d + (self.levels[name] - self.d0)
        out[GROUND_RADIUS] = c.model.loaded_radius if radius is None else radius
        if c.has_rack:
            rack = _motion_tuple(motion)[3]
            out[driver_param("rack_travel")] = -rack if c.mirrored else rack
        return out

    def radius(self, name: str, motion: VehicleMotion) -> float:
        """Rolling radius of a corner at a motion from the tyre model (mm)."""
        return float(self.tyre.radius(self.corners[name], motion))

    def summary(self) -> dict[str, Any]:
        """Design geometry for reports and the run API (mm, deg)."""
        n = self.n0
        return {"wheelbase_mm": self.wheelbase_mm, "track_front_mm": self.track_mm("front"),
                "track_rear_mm": self.track_mm("rear"), "track_front_wc_mm": self.track_mm("front", "wc"),
                "track_rear_wc_mm": self.track_mm("rear", "wc"),
                "design_ground_pitch_deg": math.degrees(math.atan2(-n[0], n[2])),
                "design_ground_roll_deg": math.degrees(math.atan2(n[1], n[2])),
                "ground_level_residual_mm": {k: v - self.d0 for k, v in self.levels.items()},
                "ref_point_mm": self.ref_point.tolist(), "c_factor_mm_per_rev": self.c_factor,
                "offsets_mm": {k: v.tolist() for k, v in self.offsets.items()},
                **({"axle_ends": {k: {"topology": e.model.topology_name, "wheels": list(e.wheels), "source": e.source}
                                  for k, e in self.axle_ends.items()}} if self.axle_ends else {})}


def con_radius(model: CornerModel) -> float:
    """Design rolling radius parameter of a ground-contact corner."""
    return float(model.p0[GROUND_RADIUS])


def _contact_row(model: CornerModel) -> GroundContact:
    return next(c for c in model.system.constraints if isinstance(c, GroundContact))


def _motion_tuple(m: VehicleMotion | Sequence[complex]) -> tuple[Any, Any, Any, Any]:
    if isinstance(m, VehicleMotion):
        return m.heave_mm, m.roll_deg, m.pitch_deg, m.rack_mm
    a, b, c, d = m
    return a, b, c, d


# ------------------------------------------------------------------------------------------------ building

def _as_file(f: HardpointFile | str | Path | Mapping[str, Any]) -> Any:
    """A ``HardpointFile``, or for an axle file (``suspkin.axle/1``) its ``AxleHardpoints`` (parity 2)."""
    from suspkin.topology.axle import SCHEMA as AXLE_SCHEMA, AxleHardpoints, axle_from_dict, load_axle
    if isinstance(f, (HardpointFile, AxleHardpoints)):
        return f
    if isinstance(f, Mapping):
        if f.get("schema") == AXLE_SCHEMA:
            return axle_from_dict(dict(f))
        return load_hardpoints_dict(dict(f))
    if is_axle_file(f):
        return load_axle(f)
    return load_hardpoints(f)


def is_axle_file(path: str | Path) -> bool:
    """True when ``path`` is a ``suspkin.axle/1`` YAML file (read only its schema line)."""
    import yaml as _yaml
    from suspkin.topology.axle import SCHEMA as AXLE_SCHEMA
    p = Path(path)
    if p.suffix.lower() not in (".yaml", ".yml") or not p.exists():
        return False
    try:
        doc = _yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, _yaml.YAMLError):
        return False
    return isinstance(doc, Mapping) and doc.get("schema") == AXLE_SCHEMA


def _shifted(hp: CornerHardpoints, dv: Arr) -> CornerHardpoints:
    """Corner translated by dv (template frame; dv has no y component, so mirroring is unaffected)."""
    return replace(hp, points={k: v + dv for k, v in hp.points.items()},
                   extra_points={k: v + dv for k, v in hp.extra_points.items()})


def _cad_of(f: Any) -> CadFrame:
    if isinstance(f, HardpointFile):
        return CadFrame.from_file(f)
    from suspkin.forces.axle_loads import cad_frame
    return cad_frame(f)


def axle_offset(front: Any, other: Any) -> Arr:
    """Translation that brings ``other``'s reference frame into ``front``'s (both ISO 8855): through each file's
    CAD frame and origin offset (s01 r = s R (r_src − o_src)). Either may be an axle file. Raises VehicleError when
    the two frames are not the same axes (a rotation between them is not a valid vehicle input)."""
    fa, fb = _cad_of(front), _cad_of(other)

    def to_front(r: Arr) -> Arr:
        cad = fb.point(r)
        from suspkin.model.frames import UNITS
        return UNITS[fa.units] * (fa.R @ (cad - fa.origin_offset))

    o = to_front(np.zeros(3))
    lin = np.column_stack([to_front(e) - o for e in np.eye(3)])
    if np.abs(lin - np.eye(3)).max() > 1e-9:
        raise VehicleError(f"{other.name}: its frame is not the same ISO axes as {front.name} (rotation "
                           f"{lin.round(6).tolist()})")
    return o


def _pick(hf: HardpointFile, side: str) -> CornerHardpoints:
    cs = [c for c in hf.corners.values() if c.side == side]
    if cs:
        return cs[0]
    left = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    base = left[0]
    return replace(base, corner_id=("R" if side == "right" else "L"), side=side, mirrored=(side == "right"))


def build_vehicle(front: HardpointFile | str | Path | Mapping[str, Any],
                  rear: HardpointFile | str | Path | Mapping[str, Any],
                  offsets: Mapping[str, Sequence[float]] | None = None, c_factor: float | None = None,
                  ref_point: Sequence[float] | None = None, tyre: Any = None, name: str = "",
                  ground_fit: bool = True, arbs: Mapping[str, Any] | None = None) -> VehicleModel:
    """Build the four-corner vehicle from a front and a rear axle hardpoint file (path, dict or HardpointFile).

    Each file holds the left corner (its right partner is mirrored) or both corners. ``offsets`` {'front' |
    'rear': (dx, 0, dz)} overrides the translation of an axle into the body frame (default: from the files' CAD
    frames, ``axle_offset``); it must have no y component. ``c_factor`` (mm/rev) defaults to the front file's
    ``vehicle.c_factor_mm_per_rev``. ``ref_point`` (mm, body frame) is the roll/pitch centre of the motion
    (default: design ground, y = 0, mid-wheelbase). ``tyre`` is ``RigidTyre()`` (default) or ``LinearTyre``.
    ``ground_fit`` False keeps the design ground normal at the body e_z and puts each corner's static contact
    height in its ground level (no design pitch; for exact comparisons with the body-fixed corner outputs).
    ``arbs`` {'front' | 'rear': ``suspkin.arb.ARBSpec`` in that axle file's reference frame}; by default each file's
    own ARB rows (``suspkin.arb.arb_from_file``; blank rows = no ARB).
    Raises VehicleError / HardpointError for bad input (user-facing boundary).
    """
    fh, rh = _as_file(front), _as_file(rear)
    offs = {"front": np.zeros(3), "rear": axle_offset(fh, rh)}
    for k, v in (offsets or {}).items():
        if k not in offs:
            raise VehicleError(f"offsets: unknown axle '{k}' (front | rear)")
        offs[k] = np.asarray(v, float)
    for k, v in offs.items():
        if v.shape != (3,) or not np.all(np.isfinite(v)) or abs(v[1]) > 1e-12:
            raise VehicleError(f"offset of the {k} axle must be a finite (dx, 0, dz) vector, got {v.tolist()}")
    corners: dict[str, VehicleCorner] = {}
    ends: dict[str, Any] = {}
    for axle, hf, names in (("front", fh, ("FL", "FR")), ("rear", rh, ("RL", "RR"))):
        if not isinstance(hf, HardpointFile):            # an axle file: solid axle or twist beam (parity 2)
            from suspkin.vehicle.axle_end import axle_end_from_file
            ends[axle] = axle_end_from_file(hf, axle, offs[axle])
            continue
        for nm, side in zip(names, ("left", "right")):
            hp = _shifted(_pick(hf, side), offs[axle])
            drivers = ("ground_contact", "rack_travel") if hp.topology.steering == "rack" else ("ground_contact",)
            corners[nm] = VehicleCorner(nm, axle, side, build_corner(hp, drivers), side == "right",
                                        source=hf.path or hf.name)
    vm = VehicleModel(corners, EZ.copy(), 0.0, {k: 0.0 for k in CORNERS}, np.zeros(3), name=name or
                      f"{fh.name} + {rh.name}", hardpoint_files={"front": fh, "rear": rh}, offsets=offs)
    vm.axle_ends = ends
    vm.tyre = tyre or RigidTyre()
    vm.vehicle_data = {**dict(rh.vehicle), **dict(fh.vehicle)}
    vm.c_factor = c_factor if c_factor is not None else (fh.vehicle_value("c_factor_mm_per_rev")
                                                          if isinstance(fh, HardpointFile) else None)
    from suspkin.arb.model import arb_from_file
    given = dict(arbs or {})
    for axle, hf in (("front", fh), ("rear", rh)):
        if axle in ends:
            if given.get(axle) is not None:
                raise VehicleError(f"arbs: a bar on the {axle} axle file goes in its own arb block (topology.axle)")
            continue                                   # an axle file's bar is its own arb block (axle_end)
        spec = given[axle] if axle in given else arb_from_file(hf)
        if spec is not None:
            vm.arbs[axle] = spec.shifted(offs[axle])
    _fit_ground(vm, ref_point, ground_fit)
    return vm


def _fit_ground(vm: VehicleModel, ref_point: Sequence[float] | None, fit: bool = True) -> None:
    """Design ground plane through the four static contact points (least squares z = z0 + αx + βy), then each
    corner's level n0·P so that the design pose satisfies every ground-contact row exactly."""
    P = np.array([vm.design_contact(k) for k in CORNERS])        # along e_z first (n0 = e_z)
    A = np.column_stack([np.ones(4), P[:, 0], P[:, 1]])
    z0, al, be = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
    if not fit:
        z0, al, be = 0.0, 0.0, 0.0
    n = np.array([-al, -be, 1.0])
    s = float(np.linalg.norm(n))
    vm.n0, vm.d0 = n / s, float(z0 / s)
    for k in CORNERS:            # re-evaluate with the fitted normal: the disc lowest point along n0
        e = vm.axle_end_of(k) if vm.axle_ends else None
        if e is not None:
            vm.levels[k] = float(vm.n0 @ e.design_contact(k, vm.n0))
            continue
        c = vm.corners[k]
        nt = M @ vm.n0 if c.mirrored else vm.n0
        X = c.model.system.state(c.model.q0)
        p = dict(c.model.p0)
        p.update({GROUND_PARAMS[i]: float(nt[i]) for i in range(3)})
        vm.levels[k] = _contact_row(c.model).contact_height(X, p)
    if ref_point is None:
        xs = P[:, 0]
        x_mid = 0.5 * (xs[:2].mean() + xs[2:].mean())
        zc = (vm.d0 - vm.n0[0] * x_mid) / vm.n0[2]
        vm.ref_point = np.array([x_mid, 0.0, zc])
    else:
        vm.ref_point = np.asarray(ref_point, float)


def vehicle_from_xlsx(path: str | Path, alignment: str = "setup", **kw: Any) -> VehicleModel:
    """Vehicle straight from the team workbook through ``suspkin.io.import_xlsx`` (no files written). Raises
    VehicleError with the importer's issues when the sheet does not convert."""
    from suspkin.io import import_xlsx

    rep = import_xlsx(path, None, alignment=alignment)
    if not rep.ok:
        raise VehicleError("; ".join(i.message for i in rep.issues))
    docs = rep.documents
    return build_vehicle(docs["front"], docs["rear"], **kw)


def corner_status_worst(statuses: Sequence[Status]) -> Status:
    """The first non-OK status of a set (OK when all are OK)."""
    return next((s for s in statuses if s is not Status.OK), Status.OK)
