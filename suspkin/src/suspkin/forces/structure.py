"""Quasi-static corner loads from Lagrange multipliers (s09 "Quasi-static link loads from Lagrange multipliers").

At a kinematically solved pose the corner is turned into a 0-DOF point-coordinate structure (s09 "Temporary
(artificial) constraint"): the spring/damper unit becomes a distance constraint at its current length and the
rack is locked by a driver row at its current travel. The multipliers then solve

    Φ_qᵀ λ = Q                                                    (s09, Haug eq 7.5.2)

with the single sign rule of s09: every link is the squared-distance row (r_i − r_j)ᵀ(r_i − r_j) − L² and its
axial force N = 2λL is **tension positive**. The rows are scaled as in the kinematic solver (distance rows by
1/(2L), s06 "Row scaling"), so the scaled multiplier λ̃ = λ/D of a distance row is N itself and of a linear row
a force in N. The solve is ``numpy.linalg.lstsq`` (minimum norm, s09 "Redundant constraints").

Structural idealisation (s09 "Over-constrained wishbones and the mount load split"):

* every wishbone leg is a pin-ended member from its chassis pickup to the ball joint (the "truss" idealisation,
  the s09 default). A pushrod or damper end on an arm is a node braced to the arm's two pickups and its ball joint
  by three bracket members (as Blundell's strut mount C, s09 test case);
* the rocker is a tetrahedral truss on its two axis points RA1, RA2 (PI and RD each braced to both, plus PI–RD);
* the upright is the rigid triangle LBJ–UBJ–TRO (internal "virtual bars", not joint reactions, García de Jalón
  §6.2.2.3); every load on the upright (tyre wrench, unsprung inertia) is mapped onto those three nodes by the
  Form B rigid-body relation (s06 Form B; s09 Q = C_Pᵀ f_P), and a point on the upright (PO or RD) is a Form B row;
* tie rod (toe link), push/pullrod and spring/damper are true two-force members: their multipliers are their loads;
* ``arm_model="rigid"`` instead models each wishbone as a rigid body on two spherical mounts (Blundell Fig 4.74 (b)):
  redundant by one per arm; the minimum-norm λ is returned with a ``NonUniqueLoadsWarning`` naming the mounts.

Mount loads under other idealisations (spherical + inline as ADAMS, equal split) differ only by a self-equilibrated
pair ±t ê along the mount axis (s09) and are produced by ``PickupForce`` conversion. Every mount load is reported
with its idealisation.

All vectors are in the vehicle frame of the corner's own side (ISO 8855, x forward, y left, z up, mm, N), and
optionally in the source CAD frame (``CadFrame``). Right corners are solved on the left template and mirrored back
(s01: M = diag(1, −1, 1); moments are axial vectors, M_R = −M·M_L).

Library code never prints and never raises on a solver failure (s12): results carry a ``Status`` and placards.
"""
from __future__ import annotations

import math
import warnings
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.model.corner import CornerModel
from suspkin.model.frames import UNITS, frame_rotation
from suspkin.outputs.transmission import TransmissionConfig, transmission_angles
from suspkin.outputs.wheel import contact_point_disc, spin_axis
from suspkin.solver.constraints import Constraint, Distance, FormB, PointTarget, RackPrismatic, ScalarDriver
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status

Arr = NDArray[np.float64]
M_MIRROR = np.diag([1.0, -1.0, 1.0])
EX, EY, EZ = np.eye(3)

#: Large-load placard: largest two-force member load above this multiple of the applied load (tyre force + body
#: force, or moment / loaded radius when larger) (s12 placards).
LARGE_LOAD_FACTOR = 20.0
#: Bracket placard: a bracket member carries more than this multiple of the load in the rod it supports.
BRACKET_FACTOR = 3.0
#: Equilibrium self-check tolerance, relative to the applied load (force N, moment N·mm / reference length).
EQUILIBRIUM_TOL = 1e-6
#: s12 condition-number placards: soft above 100 × the design-pose value, hard above 1e8.
SOFT_KAPPA_FACTOR = 100.0
HARD_KAPPA = 1e8

ARM_POINTS = {"lower_wishbone": ("LF", "LR", "LBJ"), "upper_wishbone": ("UF", "UR", "UBJ")}
IDEALISATIONS = ("truss", "spherical_inline", "equal")   # 'truss' is 'min_norm' for arm_model='rigid'


class NonUniqueLoadsWarning(UserWarning):
    """The corner structure is redundant: the minimum-norm multipliers were used and some mount loads are not
    unique (s09 "Redundant constraints")."""


# ----------------------------------------------------------------------------------------------------- inputs

@dataclass(frozen=True)
class TorqueReaction:
    """Where the brake and drive torques about the spin axis are reacted (s09 force elements; Blundell §4.10).

    'outboard': on the upright (outboard caliper, hub motor); 'inboard': on the chassis through a driveshaft
    (the upright then sees the tyre force at the hub but not the torque). Fx that is neither brake nor drive is
    free rolling: its spin torque is carried by wheel inertia, not by the upright. The small spin-axis moment of
    Fy and Fz (toe and camber tilt the axis) and the given moment (e.g. rolling resistance My) stay on the upright."""

    brake: str = "outboard"
    drive: str = "outboard"

    def __post_init__(self) -> None:
        for k in (self.brake, self.drive):
            if k not in ("outboard", "inboard"):
                raise ValueError(f"torque reaction '{k}' must be 'outboard' or 'inboard'")


@dataclass(frozen=True)
class PatchLoad:
    """Tyre loads on one corner (vehicle frame of that corner's side, N and N·mm).

    ``force`` (Fx, Fy, Fz) and ``moment`` (Mx, My, Mz, e.g. aligning torque Mz and rolling-resistance My) act on
    the tyre at the contact patch, from the ground. ``fx_brake`` and ``fx_drive`` are the parts of Fx produced by
    braking and driving (the rest is free rolling). ``body_force`` is an extra force on the upright at the wheel
    centre (unsprung gravity and inertia, N). ``patch`` chooses the application point: 'disc' (the disc contact
    point at the pose, s02) or 'locked' (the upright-fixed point CP, Blundell §4.10)."""

    force: tuple[float, float, float] = (0.0, 0.0, 0.0)
    moment: tuple[float, float, float] = (0.0, 0.0, 0.0)
    fx_brake: float = 0.0
    fx_drive: float = 0.0
    body_force: tuple[float, float, float] = (0.0, 0.0, 0.0)
    patch: str = "disc"

    def scaled(self, k: float) -> "PatchLoad":
        """The same load multiplied by k."""
        return PatchLoad(tuple(k * np.asarray(self.force)), tuple(k * np.asarray(self.moment)), k * self.fx_brake,
                         k * self.fx_drive, tuple(k * np.asarray(self.body_force)), self.patch)

    def mirrored(self) -> "PatchLoad":
        """Mirror y (right side onto the left template): forces M f, moments −M m (axial vectors, s01)."""
        return PatchLoad(tuple(M_MIRROR @ np.asarray(self.force, float)),
                         tuple(-(M_MIRROR @ np.asarray(self.moment, float))), self.fx_brake, self.fx_drive,
                         tuple(M_MIRROR @ np.asarray(self.body_force, float)), self.patch)


@dataclass(frozen=True)
class PointLoad:
    """A known force on a body at a point that is not a structure node yet (an anti-roll-bar drop link on the
    rocker: ``suspkin.arb``). ``position`` and ``force`` are in the vehicle frame of the corner's side (mm, N);
    ``body`` is 'rocker' (braced to RA1, RA2 and PI by three rocker members, like RD) or 'upright' (Form B).
    ``member`` names the two-force element that applies it (reported with ``axial_N``, tension +) and ``reaction``
    optionally the chassis point that carries the element's other end (``reaction_position``, ``reaction_force``:
    the force on the chassis there, reported as a pickup with ``reaction_label``)."""

    name: str
    body: str
    position: Any
    force: Any
    member: str = ""
    axial_N: float = math.nan
    other_end: Any = None
    reaction: str = ""
    reaction_position: Any = None
    reaction_force: Any = None
    reaction_label: str = ""

    def template(self, side: str) -> "PointLoad":
        """The same load on the left template (mirrored for a right corner, s01)."""
        if side != "right":
            return self
        def m(v: Any) -> Any:  # noqa: E306
            return None if v is None else M_MIRROR @ np.asarray(v, float)
        return PointLoad(self.name, self.body, m(self.position), m(self.force), self.member, self.axial_N,
                         m(self.other_end), self.reaction, m(self.reaction_position), m(self.reaction_force),
                         self.reaction_label)


@dataclass(frozen=True)
class CadFrame:
    """The source CAD frame of a hardpoint file: r_ref = s R (r_cad − o). Points map back as Rᵀ r/s + o, forces
    as Rᵀ f (s01 "Transforms into our frame"). ``units`` is the CAD length unit."""

    R: Arr
    units: str = "mm"
    origin_offset: Arr = field(default_factory=lambda: np.zeros(3))
    name: str = "ISO8855"

    def point(self, r: ArrayLike) -> Arr:
        """Vehicle-frame point (mm) in CAD coordinates and units."""
        return self.R.T @ (np.asarray(r, float) / UNITS[self.units]) + np.asarray(self.origin_offset, float)

    def vector(self, f: ArrayLike) -> Arr:
        """Vehicle-frame force (or moment) in CAD axes (same magnitude)."""
        return self.R.T @ np.asarray(f, float)

    @staticmethod
    def from_file(hf: Any) -> "CadFrame":
        """CadFrame of a loaded ``HardpointFile`` (its ``conventions`` block)."""
        from suspkin.model.hardpoints import _check_conventions

        res = _check_conventions(hf.conventions, [])
        if res is None:
            return CadFrame(np.eye(3))
        frame, units, off = res
        name = frame if isinstance(frame, str) else "CAD_AXES"
        return CadFrame(frame_rotation(frame), units, np.asarray(off, float), name)


# ----------------------------------------------------------------------------------------------------- structure

@dataclass(frozen=True)
class Member:
    """One distance row of the structure. ``kind``: 'two_force' (a real link: wishbone leg, tie rod, toe link,
    push/pullrod, spring/damper), 'bracket' (idealised bracing of a rod or damper end on an arm), 'rocker'
    (rocker truss), 'body' (internal virtual bar of a rigid body). ``body`` is the body the member belongs to."""

    name: str
    i: str
    j: str
    kind: str
    body: str
    label: str


@dataclass
class Structure:
    """The 0-DOF structural model at one pose (point coordinates, left template)."""

    model: CornerModel
    system: ConstraintSystem
    q: Arr
    p: dict[str, float]
    members: list[Member]
    rows: dict[str, tuple[int, int]]        # constraint name -> row range
    arm_model: str
    q_kin: Arr                              # the kinematic model's coordinates at this pose
    bracket: str = "truss"
    plates: dict[str, tuple[str, str, Any]] = field(default_factory=dict)   # Form B row -> (point, arm, row)
    point_loads: list[PointLoad] = field(default_factory=list)              # on the template

    def plate_forces(self, lam: Arr) -> dict[str, dict[str, Arr]]:
        """For each plate row: the force it puts on each of its points (bracket point, ball joint, pickups),
        −Φ_rᵀλ̃ (linear rows, so λ̃ = λ)."""
        out: dict[str, dict[str, Arr]] = {}
        st = self.system.state(self.q)
        for name, (_, _, c) in self.plates.items():
            r0, r1 = self.rows[name]
            out[name] = {key: -(B.T @ lam[r0:r1]) for key, B in c.jacobian(st, self.p)}
        return out

    @property
    def has_brackets(self) -> bool:
        """True when a rod or damper end is braced to an arm by truss bracket members."""
        return any(m.kind == "bracket" for m in self.members)

    def points(self) -> dict[str, Arr]:
        """All structure points (fixed and moving), mm."""
        return self.system.all_points(self.q)


def _dist(i: str, j: str, P: Mapping[str, Arr], params: dict[str, float]) -> Distance:
    name = f"L:{i}-{j}"
    params[name] = float(np.linalg.norm(P[j] - P[i]))
    return Distance(i, j, name, label=f"{i}-{j}")


def build_structure(model: CornerModel, q: ArrayLike, arm_model: str = "truss", bracket: str = "truss",
                    point_loads: Sequence[PointLoad] = ()) -> Structure:
    """Build the s09 structure of ``model`` at the solved coordinates ``q`` (see module docstring).

    ``arm_model``: 'truss' (default, determinate) or 'rigid' (two spherical mounts per arm, redundant).
    ``bracket``: how a rod or damper end on an arm is attached: 'truss' (three bracket members to the two pickups
    and the ball joint, s09 / Blundell's strut mount; singular when the end lies in the arm's plane) or 'plate'
    (rigidly on the arm triangle by a Form B row, the arm acting as a plate: always regular, its share goes to the
    pickups directly and the legs carry the ball-joint path only). Raises ValueError for unknown names."""
    from suspkin.model.corner import require_topology
    require_topology(model, "the double-wishbone s09 structure (truss arms, brackets, rocker truss)",
                     alternative="corner_loads solves any other topology on its own constraint system "
                     "(suspkin.forces.generic)")
    if arm_model not in ("truss", "rigid"):
        raise ValueError("arm_model must be 'truss' or 'rigid'")
    if bracket not in ("truss", "plate"):
        raise ValueError("bracket must be 'truss' or 'plate'")
    top = model.hardpoints.topology
    P = {k: np.asarray(v, float) for k, v in model.system.all_points(q).items()}
    moving: list[str] = ["LBJ", "UBJ", "TRO"]
    scalars: list[str] = []
    fixed: dict[str, Arr] = {}
    cons: list[tuple[str, Constraint]] = []
    members: list[Member] = []
    params: dict[str, float] = {}
    plates: dict[str, tuple[str, str, Any]] = {}

    def add_member(i: str, j: str, kind: str, body: str, name: str, label: str) -> None:
        c = _dist(i, j, P, params)
        cons.append((name, c))
        members.append(Member(name, i, j, kind, body, label))

    # wishbones
    for arm, (fr, rr, bj) in ARM_POINTS.items():
        short = "lower" if arm.startswith("lower") else "upper"
        if arm_model == "truss":
            fixed[fr], fixed[rr] = P[fr], P[rr]
            add_member(bj, fr, "two_force", arm, f"{short}_wishbone_front_leg", f"{short} wishbone front leg {bj}-{fr}")
            add_member(bj, rr, "two_force", arm, f"{short}_wishbone_rear_leg", f"{short} wishbone rear leg {bj}-{rr}")
        else:
            for m in (fr, rr):
                moving.append(m)
                names = tuple(f"fix:{m}:{a}" for a in "xyz")
                for a, n in zip(range(3), names):
                    params[n] = float(P[m][a])
                cons.append((f"mount_{m}", PointTarget(m, names, label=f"spherical mount {m}")))
            add_member(bj, fr, "two_force", arm, f"{short}_wishbone_front_leg", f"{short} wishbone front leg {bj}-{fr}")
            add_member(bj, rr, "two_force", arm, f"{short}_wishbone_rear_leg", f"{short} wishbone rear leg {bj}-{rr}")
            add_member(fr, rr, "body", arm, f"{short}_wishbone_mount_bar", f"{short} wishbone rigid bar {fr}-{rr}")
    # upright triangle
    add_member("LBJ", "UBJ", "body", "upright", "upright_LBJ_UBJ", "upright LBJ-UBJ")
    add_member("LBJ", "TRO", "body", "upright", "upright_LBJ_TRO", "upright LBJ-TRO")
    add_member("UBJ", "TRO", "body", "upright", "upright_UBJ_TRO", "upright UBJ-TRO")
    # steering
    rack = top.steering == "rack"
    if rack:
        moving.append("TRI")
        scalars.append("rack")
        X = model.system.state(q)
        params["drv:rack_lock"] = X.sc("rack")
        origin = P["TRI"] - X.sc("rack") * top.rack_axis / np.linalg.norm(top.rack_axis)
        cons.append(("rack_guide", RackPrismatic("TRI", origin, top.rack_axis, "rack", label="rack guide")))
        cons.append(("rack_lock", ScalarDriver("rack", "drv:rack_lock", label="rack locked (temporary)")))
        add_member("TRO", "TRI", "two_force", "tie_rod", "tie_rod", "tie rod TRO-TRI")
    else:
        fixed["TRI"] = P["TRI"]
        add_member("TRO", "TRI", "two_force", "toe_link", "toe_link", "toe link TRO-TRI")

    def on_body(pt: str, body: str, what: str) -> None:
        if body == "upright":
            al, _ = FormB.coefficients(P[pt], P["LBJ"], P["UBJ"], P["TRO"])
            cons.append((f"{pt}_on_upright", FormB(pt, "LBJ", "UBJ", "TRO", al, label=f"{pt} on upright")))
            return
        fr, rr, bj = ARM_POINTS[body]
        short = body.split("_")[0]
        if bracket == "plate":
            al, _ = FormB.coefficients(P[pt], P[bj], P[fr], P[rr])
            fb = FormB(pt, bj, fr, rr, al, label=f"{pt} on {body} (plate)")
            cons.append((f"{pt}_on_{body}", fb))
            plates[f"{pt}_on_{body}"] = (pt, body, fb)
            return
        for o in (fr, rr, bj):
            add_member(pt, o, "bracket", body, f"{what}_bracket_{o}", f"{short} wishbone {what} bracket {pt}-{o}")

    if top.rod is not None:
        moving += ["PO", "PI"]
        fixed["RA1"], fixed["RA2"] = P["RA1"], P["RA2"]
        on_body("PO", top.rod.attach, top.rod.kind)
        add_member("PO", "PI", "two_force", top.rod.kind, top.rod.kind, f"{top.rod.kind} PO-PI")
        add_member("PI", "RA1", "rocker", "rocker", "rocker_PI_RA1", "rocker PI-RA1")
        add_member("PI", "RA2", "rocker", "rocker", "rocker_PI_RA2", "rocker PI-RA2")
    if top.damper_on is not None:
        moving.append("RD")
        fixed["DC"] = P["DC"]
        if top.damper_on == "rocker":
            add_member("RD", "RA1", "rocker", "rocker", "rocker_RD_RA1", "rocker RD-RA1")
            add_member("RD", "RA2", "rocker", "rocker", "rocker_RD_RA2", "rocker RD-RA2")
            add_member("RD", "PI", "rocker", "rocker", "rocker_RD_PI", "rocker RD-PI")
        else:
            on_body("RD", top.damper_on, "damper")
        add_member("RD", "DC", "two_force", "damper", "spring_damper", "spring/damper RD-DC (locked, temporary)")
    for pl in point_loads:                       # extra loaded nodes (anti-roll-bar drop link, suspkin.arb)
        nd = pl.name
        P[nd] = np.asarray(pl.position, float)
        moving.append(nd)
        if pl.body == "rocker":
            if top.rod is None:
                raise ValueError(f"point load {nd} on the rocker, but the corner has no rocker")
            for o in ("RA1", "RA2", "PI"):
                add_member(nd, o, "rocker", "rocker", f"rocker_{nd}_{o}", f"rocker {nd}-{o}")
        elif pl.body == "upright":
            on_body(nd, "upright", nd)
        else:
            raise ValueError(f"point load {nd}: body must be 'rocker' or 'upright', got {pl.body!r}")
    for k in ("LF", "LR", "UF", "UR"):
        if k not in moving:
            fixed.setdefault(k, P[k])
    system = ConstraintSystem(moving, scalars, fixed, [c for _, c in cons], params)
    # row ranges in the system's (kinematic-first) order: no driver rows except rack_lock, placed last by the system
    rows: dict[str, tuple[int, int]] = {}
    order = list(system.constraints)
    by_id = {id(c): n for n, c in cons}
    r = 0
    for c in order:
        rows[by_id[id(c)]] = (r, r + c.m)
        r += c.m
    vals: dict[str, Any] = {k: P[k] for k in moving}
    if rack:
        vals["rack"] = model.system.state(q).sc("rack")
    qs = system.pack(vals)
    return Structure(model, system, qs, dict(params), members, rows, arm_model, np.asarray(q, float).copy(),
                     bracket, plates, list(point_loads))


# ----------------------------------------------------------------------------------------------------- loads

def _upright_transfer(S: Structure, X: Arr) -> dict[str, Arr]:
    """∂r_X/∂r_n for a point X rigidly on the upright, n in (LBJ, UBJ, TRO) (Form B, s06): r_X = f(r_i, r_j, r_k)."""
    P = S.points()
    al, _ = FormB.coefficients(X, P["LBJ"], P["UBJ"], P["TRO"])
    fb = FormB("X", "LBJ", "UBJ", "TRO", al)
    st = S.system.state(S.q)
    blocks = dict(fb.jacobian(st, S.p))
    return {n: -blocks[n] for n in ("LBJ", "UBJ", "TRO")}


@dataclass(frozen=True)
class UprightWrench:
    """The applied loads as they reach the upright (left template): force and moment about ``point`` (mm, N,
    N·mm), the patch point P, the wheel centre C, the spin axis a, and the spin torques removed from the upright
    (free rolling, inboard brake, inboard drive; N·mm about +a)."""

    point: Arr
    force: Arr
    moment: Arr
    wheel_centre: Arr
    spin_axis: Arr
    body_force: Arr
    torque_free: float
    torque_inboard: float
    torque_total: float


def upright_wrench(S: Structure, load: PatchLoad, reaction: TorqueReaction) -> UprightWrench:
    """Tyre wrench at the patch → wrench on the upright, per the brake/drive reaction location (see
    ``TorqueReaction``). ``load`` is on the left template (mirror right-corner loads first)."""
    m = S.model
    X = m.system.state(S.q_kin)
    a = spin_axis(m, X)
    C = X.pt("WC")
    if load.patch == "locked":
        Pp = X.pt("CP")
    else:
        Pp, _, _ = contact_point_disc(C, a, m.loaded_radius)
    F = np.asarray(load.force, float)
    Mo = np.asarray(load.moment, float)
    d = Pp - C
    tau_total = float(a @ (Mo + np.cross(d, F)))
    tau_b = float(a @ np.cross(d, load.fx_brake * EX))
    tau_d = float(a @ np.cross(d, load.fx_drive * EX))
    tau_free = float(a @ np.cross(d, (F[0] - load.fx_brake - load.fx_drive) * EX))
    tau_in = (tau_b if reaction.brake == "inboard" else 0.0) + (tau_d if reaction.drive == "inboard" else 0.0)
    Mu = Mo - (tau_free + tau_in) * a
    return UprightWrench(Pp, F, Mu, C, a, np.asarray(load.body_force, float), tau_free, tau_in, tau_total)


def generalised_force(S: Structure, w: UprightWrench, h: float = 100.0) -> Arr:
    """Q on the structure coordinates for the upright wrench ``w`` (s09 Q = C_Pᵀ f_P): forces mapped onto LBJ,
    UBJ, TRO by the Form B relation; a moment as three exact couples of ±f at C ± h u (h in mm)."""
    Q = np.zeros(S.system.n)

    def add_force(X: Arr, f: Arr) -> None:
        T = _upright_transfer(S, X)
        for n, B in T.items():
            Q[S.system.index(n)] += B.T @ f

    add_force(w.point, w.force)
    if np.any(w.body_force):
        add_force(w.wheel_centre, w.body_force)
    for k in range(3):
        mk = float(w.moment[k])
        if mk == 0.0:
            continue
        e = np.eye(3)[k]
        u = np.eye(3)[(k + 1) % 3]
        f = mk / (2.0 * h) * np.cross(e, u)
        add_force(w.wheel_centre + h * u, f)
        add_force(w.wheel_centre - h * u, -f)
    for pl in S.point_loads:                     # known forces on extra nodes (template frame)
        Q[S.system.index(pl.name)] += np.asarray(pl.force, float)
    return Q


# ----------------------------------------------------------------------------------------------------- results

@dataclass
class MemberForce:
    """Axial force of one member, N, tension positive (s09 rule). ``unit`` points from end i to end j."""

    name: str
    kind: str
    body: str
    i: str
    j: str
    axial_N: float
    length_mm: float
    label: str


@dataclass
class PickupForce:
    """Force on the chassis at one pickup (vehicle frame of the corner's side and CAD frame), N.

    ``idealisation`` says how a mount pair's axial thrust is split (s09): 'truss', 'spherical_inline', 'equal' or
    'min_norm' (rigid two-spherical arms, minimum-norm multipliers: not unique);
    'unique' for a pickup whose load does not depend on it (damper top, toe link, rack)."""

    point: str
    label: str
    position_mm: Arr
    force_N: Arr
    position_cad: Arr
    force_cad_N: Arr
    idealisation: str


@dataclass
class JointForce:
    """Force on ``on_body`` from ``from_body`` at the joint ``point`` (vehicle and CAD frames), N; the joint position
    at the pose in both frames (mm, CAD units)."""

    name: str
    point: str
    on_body: str
    from_body: str
    position_mm: Arr
    force_N: Arr
    force_cad_N: Arr
    position_cad: Arr = field(default_factory=lambda: np.full(3, np.nan))


def _num(x: Any) -> float | None:
    """A finite float, or None for NaN / inf (strict JSON has no NaN; a GUI's JSON.parse rejects it)."""
    f = float(x)
    return f if math.isfinite(f) else None


def _jsonable(v: Any) -> Any:
    """Plain-JSON value: arrays as lists, numpy scalars as Python numbers, Status as its string, NaN/inf as None."""
    if isinstance(v, np.ndarray):
        return [_jsonable(x) for x in v.tolist()]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (np.integer,)):
        return int(v)
    if isinstance(v, (np.floating, float)):
        return _num(v)
    if isinstance(v, Status):
        return v.value
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    return v


@dataclass
class CornerLoads:
    """Result of one corner load solve. Every vector is in the vehicle frame of ``side`` (and CAD frame where
    named ``*_cad``); forces N, moments N·mm, positions mm. ``status`` is OK or why the loads cannot be trusted;
    ``placards`` list s12-style warnings (LARGE_LOAD, SOFT_PLACARD, HARD_PLACARD, BRACKET_TRUSS,
    REDUNDANT_CONSTRAINTS, FRICTION_LIMIT, TRANSMISSION_WARNING, TRANSMISSION_CRITICAL); ``transmission_deg`` holds
    the transmission angles μ of the pose (deg, ``outputs.transmission``) and ``near_toggle`` is True when any is
    below the critical threshold: every load of such a result is flagged (it grows like 1/sin μ and is
    sensitive to the pose and the data). ``to_dict()`` is JSON-serialisable."""

    status: Status
    message: str
    corner_id: str
    side: str
    travel: dict[str, float]
    arm_model: str
    idealisation: str
    applied: dict[str, Any]
    members: list[MemberForce]
    joints: list[JointForce]
    pickups: dict[str, list[PickupForce]]          # idealisation -> pickups
    spring_force_compression_N: float
    rack_force_N: float                             # axial load the rack must carry (force on rack along +axis)
    rocker_pivot_N: Arr
    rocker_pivot_cad_N: Arr
    equilibrium: dict[str, tuple[float, float]]     # body -> (force residual, moment residual), relative
    cond: float
    rank: int
    n_rows: int
    placards: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    redundant_rows: list[str] = field(default_factory=list)
    transmission_deg: dict[str, float] = field(default_factory=dict)
    near_toggle: bool = False
    extras: dict[str, float] = field(default_factory=dict)  # topology quantities (MacPherson strut side load, N)

    @property
    def transmission_min_deg(self) -> float:
        """Smallest transmission angle at the pose (deg; NaN when none is known)."""
        v = [x for x in self.transmission_deg.values() if math.isfinite(x)]
        return min(v) if v else math.nan

    @property
    def ok(self) -> bool:
        """True when the loads solved and passed the equilibrium self-check."""
        return self.status is Status.OK

    def member(self, name: str) -> MemberForce:
        """Member by name (KeyError if absent)."""
        for m in self.members:
            if m.name == name:
                return m
        raise KeyError(name)

    def joint(self, name: str) -> JointForce:
        """Joint force by name (KeyError if absent)."""
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(name)

    def pickup(self, point: str, idealisation: str | None = None) -> PickupForce:
        """Pickup force at chassis point ``point`` under ``idealisation`` (default: the result's own)."""
        for pk in self.pickups[idealisation or self.idealisation]:
            if pk.point == point:
                return pk
        raise KeyError(point)

    def to_dict(self) -> dict[str, Any]:
        """Plain-JSON dictionary of the result (arrays as lists, status as its string, NaN/inf as None)."""
        d = asdict(self)
        return _jsonable(d)


def _failed(S: Structure | None, model: CornerModel, side: str, travel: Mapping[str, float], st: Status, msg: str,
            arm_model: str, idealisation: str) -> CornerLoads:
    nan3 = np.full(3, np.nan)
    return CornerLoads(st, msg, model.hardpoints.corner_id, side, dict(travel), arm_model, idealisation, {}, [], [],
                       {k: [] for k in IDEALISATIONS}, math.nan, math.nan, nan3, nan3.copy(), {}, math.nan, 0, 0,
                       placards=[], warnings=[msg])


# ----------------------------------------------------------------------------------------------------- the solve

@dataclass
class MultiplierSolve:
    """Scaled multipliers λ̃ (N for distance rows, N for linear rows), rank, condition number, residual."""

    lam: Arr
    rank: int
    cond: float
    residual_rel: float
    null_rows: list[int]


def solve_multipliers(S: Structure, Q: Arr, rcond: float = 1e-12) -> MultiplierSolve:
    """Minimum-norm solution of the scaled Φ̃_qᵀ λ̃ = Q by SVD (s09 "Redundant constraints": lstsq, never
    Φ_qᵀΦ_q). ``null_rows`` lists rows that take part in a self-equilibrated (null-space) set."""
    J = S.system.jacobian(S.q, S.p)
    D = S.system.row_scale(S.p)
    Jt = (D[:, None] * J).T                          # n × m
    lam, _, rank, sv = np.linalg.lstsq(Jt, Q, rcond=rcond)
    cond = float(sv[0] / sv[-1]) if sv.size and sv[-1] > 0 else math.inf
    if sv.size < min(Jt.shape):
        cond = math.inf
    res = Jt @ lam - Q
    qn = float(np.linalg.norm(Q))
    rel = float(np.linalg.norm(res) / qn) if qn > 0 else float(np.linalg.norm(res))
    null_rows: list[int] = []
    m = Jt.shape[1]
    if rank < m:
        _, s, Vt = np.linalg.svd(Jt, full_matrices=True)
        N = Vt[rank:]                                # rows spanning null(Jt) in R^m
        w = np.abs(N).max(axis=0)
        null_rows = [int(i) for i in np.flatnonzero(w > 1e-6)]
    return MultiplierSolve(lam, int(rank), cond, rel, null_rows)


def corner_loads(model: CornerModel, q: ArrayLike, load: PatchLoad, *, side: str = "left",
                 reaction: TorqueReaction | None = None, arm_model: str = "truss", idealisation: str = "truss",
                 cad: CadFrame | None = None, travel: Mapping[str, float] | None = None,
                 kappa_design: float | None = None, bracket: str = "truss",
                 transmission: TransmissionConfig | None = None,
                 point_loads: Sequence[PointLoad] = ()) -> CornerLoads:
    """Quasi-static loads of one corner at the solved coordinates ``q`` of ``model`` (s09).

    ``load`` is in the vehicle frame of ``side`` ('left' or 'right'); a right corner is solved on the left template
    and its vectors are mirrored back. ``reaction`` says where brake and drive torques are reacted. ``idealisation``
    picks the mount split reported in ``pickups[idealisation]`` (all three are always computed). ``kappa_design`` is
    the condition number at design for the soft placard (computed when omitted). ``transmission`` sets the
    transmission-angle placard thresholds (DEFAULT 20° / 10° when None): the angles come from the kinematic velocity
    solution at ``q`` (``outputs.transmission``), and a critical one sets ``near_toggle``. ``point_loads`` are known
    forces on extra nodes (vehicle frame of ``side``; the anti-roll-bar drop link on the rocker, ``suspkin.arb``):
    the locked spring then carries the rest, and the load's member and chassis reaction are reported. Never raises on
    a singular pose:
    the result carries SINGULAR_JACOBIAN (loads not in equilibrium with any finite member forces) or ACCURACY_LOST
    (equilibrium self-check failed)."""
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")
    if idealisation not in IDEALISATIONS + ("min_norm",):
        raise ValueError(f"idealisation must be one of {IDEALISATIONS}")
    if arm_model == "rigid" and idealisation == "truss":
        idealisation = "min_norm"
    reaction = reaction or TorqueReaction()
    travel = dict(travel or {})
    q = np.asarray(q, float)
    if not np.all(np.isfinite(q)):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite pose coordinates",
                       arm_model, idealisation)
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone":
        if arm_model != "truss" and arm_model != "rigid":
            raise ValueError("arm_model must be 'truss' or 'rigid'")
        from suspkin.forces.generic import generic_corner_loads   # any other topology: its own constraint system
        return generic_corner_loads(model, q, load, side=side, reaction=reaction,
                                    idealisation=idealisation if idealisation != "min_norm" else "truss", cad=cad,
                                    travel=travel, kappa_design=kappa_design, transmission=transmission,
                                    point_loads=point_loads)
    vals = [load.force, load.moment, load.body_force, (load.fx_brake, load.fx_drive)]
    if not all(np.all(np.isfinite(np.asarray(v, float))) for v in vals):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite load", arm_model,
                       idealisation)
    pls = [pl.template(side) for pl in point_loads]
    if not all(np.all(np.isfinite(np.asarray(pl.force, float))) and np.all(np.isfinite(np.asarray(pl.position, float)))
               for pl in pls):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite point load", arm_model,
                       idealisation)
    S = build_structure(model, q, arm_model, bracket, pls)
    tl = load.mirrored() if side == "right" else load
    w = upright_wrench(S, tl, reaction)
    Q = generalised_force(S, w)
    sol = solve_multipliers(S, Q)
    scale_F = max(float(np.linalg.norm(w.force) + np.linalg.norm(w.body_force))
                  + sum(float(np.linalg.norm(np.asarray(pl.force, float))) for pl in pls),
                  float(np.linalg.norm(w.moment)) / max(model.loaded_radius, 1.0), 1e-300)
    n, m = S.system.n, S.system.m
    if sol.rank < n and sol.residual_rel > 1e-8:
        return _failed(S, model, side, travel, Status.SINGULAR_JACOBIAN,
                       f"structure is a mechanism at this pose (rank {sol.rank} < {n}): the applied load is not "
                       f"carried (relative residual {sol.residual_rel:.2e}); loads are unbounded"
                       + ("; a rod/damper end in the plane of its arm makes the truss bracket singular (use "
                          "bracket='plate')" if bracket == "truss" and S.has_brackets else ""), arm_model, idealisation)
    res = _recover(S, sol, w, tl, side, reaction, cad or CadFrame(np.eye(3)), travel, idealisation, scale_F)
    res.cond, res.rank, res.n_rows = sol.cond, sol.rank, m
    # placards (s12)
    if sol.rank < m:
        names = _row_names(S, sol.null_rows)
        res.redundant_rows = names
        mounts = sorted({p for nm in names for p in _mount_of(nm)})
        msg = (f"REDUNDANT_CONSTRAINTS: the structure has {m - sol.rank} redundant constraint(s); the minimum-norm "
               f"multipliers are used and the loads in {', '.join(names)} are NOT unique (mounts affected: "
               f"{', '.join(mounts) or 'none'}); ball-joint, tie-rod and spring loads are unique (s09)")
        res.placards.append("REDUNDANT_CONSTRAINTS")
        res.warnings.append(msg)
        warnings.warn(NonUniqueLoadsWarning(msg), stacklevel=2)
    if not math.isfinite(sol.cond) or sol.cond > HARD_KAPPA:
        res.placards.append("HARD_PLACARD")
        res.warnings.append(f"HARD_PLACARD: scaled condition number {sol.cond:.3g} > {HARD_KAPPA:.0e}: loads are "
                            "dominated by round-off and by the data sensitivity (s12)")
    else:
        k0 = kappa_design if kappa_design is not None else design_condition(model, arm_model)
        if math.isfinite(k0) and sol.cond > SOFT_KAPPA_FACTOR * k0:
            res.placards.append("SOFT_PLACARD")
            res.warnings.append(f"SOFT_PLACARD: scaled condition number {sol.cond:.3g} > 100 x design value "
                                f"{k0:.3g} (s12): near a singular pose (e.g. tie-rod toggle), loads grow without bound")
    two = [abs(mf.axial_N) for mf in res.members if mf.kind == "two_force"]
    applied = scale_F                                # |tyre force| + |body force|, or |moment| / loaded radius
    if two and max(two) > LARGE_LOAD_FACTOR * applied:
        res.placards.append("LARGE_LOAD")
        res.warnings.append(f"LARGE_LOAD: largest link load {max(two):.4g} N exceeds {LARGE_LOAD_FACTOR:g} x the "
                            f"applied load {applied:.4g} N (tyre + body force, or moment / loaded radius)")
    _bracket_placard(res)
    _transmission_placard(res, model, q, transmission)
    worst = max((max(v) for v in res.equilibrium.values()), default=math.inf)
    if not (worst <= EQUILIBRIUM_TOL):
        res.status = Status.ACCURACY_LOST
        res.message = (f"equilibrium self-check failed: largest relative body residual {worst:.2e} > "
                       f"{EQUILIBRIUM_TOL:.0e} (s12 residual check)")
        res.warnings.append(res.message)
    return res


def _row_names(S: Structure, rows: Sequence[int]) -> list[str]:
    out = []
    for name, (r0, r1) in S.rows.items():
        if any(r0 <= r < r1 for r in rows):
            out.append(name)
    return out


def _mount_of(name: str) -> list[str]:
    if name.startswith("mount_"):
        return [name[6:]]
    if name.startswith(("lower_wishbone", "upper_wishbone")):
        return ["LF", "LR"] if name.startswith("lower") else ["UF", "UR"]
    return []


def _transmission_placard(res: CornerLoads, model: CornerModel, q: Arr, cfg: TransmissionConfig | None) -> None:
    """Transmission-angle placard (outputs.transmission; review_forces #4): raised from the kinematics of the pose,
    so it fires before the condition-number and large-load placards as a link approaches toggle."""
    rep = transmission_angles(model, q, config=cfg)
    res.transmission_deg = rep.channels()
    res.near_toggle = rep.critical
    res.placards += rep.placards
    res.warnings += rep.messages
    if rep.critical:
        res.warnings.append(f"NEAR_TOGGLE: every load of this result is computed at a pose with a critical "
                            f"transmission angle (min {rep.min_deg:.2f}°, {rep.config.label}); treat it as unreliable "
                            "for sizing (it grows like 1/sin μ and is very sensitive to the pose)")


def _bracket_placard(res: CornerLoads) -> None:
    rods = {m.body: abs(m.axial_N) for m in res.members if m.kind == "two_force"}
    rod = max([v for k, v in rods.items() if k in ("pushrod", "pullrod", "damper")], default=0.0)
    br = [abs(m.axial_N) for m in res.members if m.kind == "bracket"]
    if rod > 0 and br and max(br) > BRACKET_FACTOR * rod:
        res.placards.append("BRACKET_TRUSS")
        res.warnings.append(
            f"BRACKET_TRUSS: a bracket member carries {max(br) / rod:.1f} x the rod/damper load: the rod end is "
            "close to the plane of its arm, so the arm carries this load in bending, not as a truss; the wishbone "
            "leg axial loads are idealisation-dependent here. The ball-joint, rod and mount resultant loads are not")


def design_condition(model: CornerModel, arm_model: str = "truss") -> float:
    """Scaled condition number of the structure at the design pose (for the s12 soft placard)."""
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone":
        from suspkin.forces.generic import design_condition_generic
        return design_condition_generic(model)
    S = build_structure(model, model.q0, arm_model)
    J = S.system.jacobian(S.q, S.p) * S.system.row_scale(S.p)[:, None]
    sv = np.linalg.svd(J, compute_uv=False)
    return float(sv[0] / sv[-1]) if sv[-1] > 0 else math.inf


# ----------------------------------------------------------------------------------------------------- recovery

def _member_forces(S: Structure, lam: Arr) -> list[MemberForce]:
    P = S.points()
    out = []
    for mb in S.members:
        r0, _ = S.rows[mb.name]
        out.append(MemberForce(mb.name, mb.kind, mb.body, mb.i, mb.j, float(lam[r0]),
                               float(np.linalg.norm(P[mb.j] - P[mb.i])), mb.label))
    return out


def _force_on(node: str, mf: MemberForce, P: Mapping[str, Arr]) -> Arr:
    """Force member ``mf`` puts on its end ``node`` (tension pulls it toward the other end)."""
    other = mf.j if node == mf.i else mf.i
    d = P[other] - P[node]
    return mf.axial_N * d / np.linalg.norm(d)


def _recover(S: Structure, sol: MultiplierSolve, w: UprightWrench, tl: PatchLoad, side: str,
             reaction: TorqueReaction, cad: CadFrame, travel: Mapping[str, float], idealisation: str,
             scale_F: float) -> CornerLoads:
    """Member, joint and pickup forces from λ̃, mirrored to ``side``, plus the per-body equilibrium check."""
    model, top = S.model, S.model.hardpoints.topology
    P = S.points()
    mfs = _member_forces(S, sol.lam)
    by = {m.name: m for m in mfs}
    mirror = side == "right"

    def V(v: Arr) -> Arr:                            # template vector -> vehicle frame of the side
        return M_MIRROR @ v if mirror else np.asarray(v, float)

    def at(node: str, pred: Callable[[MemberForce], bool]) -> Arr:
        f = np.zeros(3)
        for mf in mfs:
            if node in (mf.i, mf.j) and pred(mf):
                f += _force_on(node, mf, P)
        return f

    joints: list[JointForce] = []

    def joint(name: str, point: str, on: str, frm: str, f_tpl: Arr) -> None:
        fv = V(f_tpl)
        pv = V(P[point])
        joints.append(JointForce(name, point, on, frm, pv, fv, cad.vector(fv), cad.point(pv)))

    # ball joints: force on the upright from the arm = force of the arm's members on the pin
    plate = S.plate_forces(sol.lam)
    f_lbj = at("LBJ", lambda m: m.body == "lower_wishbone") + _plate_at(S, plate, "LBJ", "lower_wishbone")
    f_ubj = at("UBJ", lambda m: m.body == "upper_wishbone") + _plate_at(S, plate, "UBJ", "upper_wishbone")
    joint("lower_ball_joint", "LBJ", "upright", "lower_wishbone", f_lbj)
    joint("upper_ball_joint", "UBJ", "upright", "upper_wishbone", f_ubj)
    steer = "tie_rod" if "tie_rod" in by else "toe_link"
    f_tro = _force_on("TRO", by[steer], P)
    joint(f"{steer}_outer", "TRO", "upright", steer, f_tro)
    rod = top.rod.kind if top.rod is not None else None
    if rod:
        f_po = _force_on("PO", by[rod], P)           # force of the rod on its outer end's body
        joint(f"{rod}_outer", "PO", top.rod.attach, rod, f_po)
        joint(f"{rod}_inner", "PI", "rocker", rod, _force_on("PI", by[rod], P))
    if top.damper_on is not None:
        joint("spring_damper_lower", "RD", top.damper_on, "damper", _force_on("RD", by["spring_damper"], P))
    # chassis pickups (force on the chassis)
    pk_truss: dict[str, Arr] = {}
    fixed = S.system.fixed
    for c in fixed:                                  # members' (and plate rows') force on a chassis point
        pk_truss[c] = at(c, lambda m: True) + sum((pf.get(c, np.zeros(3)) for pf in plate.values()), np.zeros(3))
    if S.arm_model == "rigid":
        for arm, (fr, rr, _) in ARM_POINTS.items():
            for mnt in (fr, rr):
                r0, r1 = S.rows[f"mount_{mnt}"]
                pk_truss[mnt] = sol.lam[r0:r1].copy()   # support force on the node is −λ̃: chassis gets +λ̃
    rack_force = math.nan
    if "tie_rod" in by:
        f_tri = _force_on("TRI", by["tie_rod"], P)   # tie rod on the rack
        e = top.rack_axis / np.linalg.norm(top.rack_axis)
        rack_force = float(e @ f_tri)
        pk_truss["TRI"] = f_tri                      # rack housing + steering together (force on the chassis side)
    labels = {"LF": "lower wishbone front pickup", "LR": "lower wishbone rear pickup",
              "UF": "upper wishbone front pickup", "UR": "upper wishbone rear pickup",
              "TRI": "tie-rod inner (rack: housing + steering)" if "tie_rod" in by else "toe-link inner pickup",
              "RA1": "rocker pivot bearing 1", "RA2": "rocker pivot bearing 2", "DC": "spring/damper top mount"}
    pickups: dict[str, list[PickupForce]] = {}
    pairs = [("LF", "LR"), ("UF", "UR")] + ([("RA1", "RA2")] if "RA1" in pk_truss else [])
    base = "truss" if S.arm_model == "truss" else "min_norm"
    for ide in (base,) + IDEALISATIONS[1:]:
        f = {k: v.copy() for k, v in pk_truss.items()}
        if ide != base:
            for a_, b_ in pairs:
                e = P[a_] - P[b_]
                e = e / np.linalg.norm(e)
                ta, tb = float(e @ f[a_]), float(e @ f[b_])
                if ide == "spherical_inline":        # all axial thrust at the first (front) mount (ADAMS, s09 step 6)
                    f[a_] += tb * e
                    f[b_] -= tb * e
                else:                                # equal split of the axial thrust
                    t = 0.5 * (ta + tb)
                    f[a_] += (t - ta) * e
                    f[b_] += (t - tb) * e
        lst = []
        for k in sorted(f, key=_pickup_order):
            pv, fv = V(P[k]), V(f[k])
            idl = ide if any(k in pr for pr in pairs) else "unique"
            lst.append(PickupForce(k, labels.get(k, k), pv, fv, cad.point(pv), cad.vector(fv), idl))
        pickups[ide] = lst
    piv = pk_truss.get("RA1", np.zeros(3)) + pk_truss.get("RA2", np.zeros(3))
    spring = -by["spring_damper"].axial_N if "spring_damper" in by else math.nan
    eq = _equilibrium(S, mfs, pk_truss, w, scale_F, plate)
    for pl in S.point_loads:                         # known two-force elements on extra nodes (after the check)
        f_tpl = np.asarray(pl.force, float)
        joint(f"{pl.member or pl.name}_on_{pl.body}", pl.name, pl.body, pl.member or pl.name, f_tpl)
        if pl.member:
            ln = (float(np.linalg.norm(np.asarray(pl.other_end, float) - P[pl.name])) if pl.other_end is not None
                  else math.nan)
            mfs.append(MemberForce(pl.member, "two_force", pl.member, pl.name, pl.reaction or "-", float(pl.axial_N),
                                   ln, f"{pl.member} (known force from its element)"))
        if pl.reaction and pl.reaction_force is not None:
            pv, fv = V(np.asarray(pl.reaction_position, float)), V(np.asarray(pl.reaction_force, float))
            for ide in pickups:
                pickups[ide].append(PickupForce(pl.reaction, pl.reaction_label or pl.reaction, pv, fv, cad.point(pv),
                                                cad.vector(fv), "unique"))
    applied = {
        "patch_point_mm": V(w.point), "patch_force_N": V(w.force) if not mirror else M_MIRROR @ w.force,
        "patch_moment_Nmm": (-(M_MIRROR @ np.asarray(tl.moment, float)) if mirror else np.asarray(tl.moment, float)),
        "upright_moment_Nmm": (-(M_MIRROR @ w.moment)) if mirror else w.moment,
        "body_force_N": V(w.body_force), "wheel_centre_mm": V(w.wheel_centre),
        "spin_torque_total_Nmm": w.torque_total, "spin_torque_free_rolling_Nmm": w.torque_free,
        "spin_torque_inboard_Nmm": w.torque_inboard, "brake_reaction": reaction.brake,
        "drive_reaction": reaction.drive, "patch": tl.patch,
    }
    rv = V(piv)
    return CornerLoads(Status.OK, "", model.hardpoints.corner_id, side, dict(travel), S.arm_model, idealisation,
                       applied, mfs, joints, pickups, spring, rack_force, rv, cad.vector(rv), eq, math.nan, 0, 0)


def _pickup_order(k: str) -> int:
    order = ["LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC"]
    return order.index(k) if k in order else 99


def _plate_at(S: Structure, plate: Mapping[str, Mapping[str, Arr]], node: str, arm: str) -> Arr:
    """Force of the plate rows of ``arm`` on ``node``."""
    return sum((pf[node] for name, pf in plate.items() if S.plates[name][1] == arm and node in pf), np.zeros(3))


def _equilibrium(S: Structure, mfs: list[MemberForce], pk: Mapping[str, Arr], w: UprightWrench, scale_F: float,
                 plate: Mapping[str, Mapping[str, Arr]]) -> dict[str, tuple[float, float]]:
    """Force and moment residual of every body from the recovered forces (not from the λ equations), relative to
    the applied load: |ΣF|/F_ref and |ΣM|/(F_ref·R_L) (s12 "check the residual after every solve")."""
    P = S.points()
    model, top = S.model, S.model.hardpoints.topology
    L = max(model.loaded_radius, 1.0)
    out: dict[str, tuple[float, float]] = {}

    def resid(forces: list[tuple[Arr, Arr]], moments: Sequence[Arr] = ()) -> tuple[float, float]:
        F = sum((f for _, f in forces), np.zeros(3))
        Mo = sum((np.cross(r, f) for r, f in forces), np.zeros(3)) + sum(moments, np.zeros(3))
        return float(np.linalg.norm(F) / scale_F), float(np.linalg.norm(Mo) / (scale_F * L))

    def ends(body_pred: Callable[[MemberForce], bool], nodes: Sequence[str]) -> list[tuple[Arr, Arr]]:
        """Forces from members NOT in the body on the body's nodes."""
        fl = []
        for mf in mfs:
            if body_pred(mf):
                continue
            for nd in (mf.i, mf.j):
                if nd in nodes:
                    fl.append((P[nd], _force_on(nd, mf, P)))
        return fl

    # upright: applied wrench + forces of all non-upright members at LBJ, UBJ, TRO (+ PO/RD on the upright)
    up_nodes = ["LBJ", "UBJ", "TRO"] + [x for x in ("PO", "RD") if f"{x}_on_upright" in S.rows]
    applied = [(w.point, w.force)] + ([(w.wheel_centre, w.body_force)] if np.any(w.body_force) else [])
    plate_up = [(P[n], pf[n]) for pf in plate.values() for n in ("LBJ", "UBJ") if n in pf]
    out["upright"] = resid(applied + ends(lambda m: m.body == "upright", up_nodes) + plate_up, [w.moment])
    # arms: chassis reactions + forces of non-arm members on the arm's moving nodes
    for arm, (fr, rr, bj) in ARM_POINTS.items():
        nodes = [n for n in ("PO", "RD") if any(m.body == arm and m.kind == "bracket" and n in (m.i, m.j)
                                                for m in mfs)] + [pt for pt, a, _ in S.plates.values() if a == arm]
        fl = ends(lambda m, a=arm: m.body == a, nodes)   # rod / damper on the arm's bracket node
        f_bj = sum((_force_on(bj, m, P) for m in mfs if m.body == arm and bj in (m.i, m.j)), np.zeros(3))
        f_bj = f_bj + _plate_at(S, plate, bj, arm)
        fl.append((P[bj], -f_bj))                    # the upright on the arm at the ball joint
        fl += [(P[fr], -pk[fr]), (P[rr], -pk[rr])]   # force on the arm from the chassis
        out[arm] = resid(fl)
    on_rocker = [(P[pl.name], np.asarray(pl.force, float)) for pl in S.point_loads if pl.body == "rocker"]
    on_upright = [(P[pl.name], np.asarray(pl.force, float)) for pl in S.point_loads if pl.body == "upright"]
    if on_upright:
        up = resid(applied + on_upright + ends(lambda m: m.body == "upright", up_nodes) + plate_up, [w.moment])
        out["upright"] = up
    if top.rod is not None:
        fl = ends(lambda m: m.body == "rocker", ["PI"] + (["RD"] if top.damper_on == "rocker" else []))
        fl += [(P["RA1"], -pk["RA1"]), (P["RA2"], -pk["RA2"])] + on_rocker
        out["rocker"] = resid(fl)
    # whole corner: applied + every chassis reaction (+ the rack's axial support)
    fl = list(applied) + on_rocker + on_upright + [(P[k], -v) for k, v in pk.items()]
    out["corner"] = resid(fl, [w.moment])
    return out
