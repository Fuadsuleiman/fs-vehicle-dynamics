"""Point-coordinate corner model built from validated hardpoints (s06 "The reference corner").

Unknowns (s06 table): LBJ, UBJ, TRO, WC, CP (locked contact point), SP, and as the topology needs them
TRI and the rack travel s (rack steering), PO and PI (push/pullrod), RD and the damper length s_d.
Constraints: plane + sphere for each wishbone ball joint about its chassis axis, three upright
distances, Form B for WC, CP and SP, Form L / Form B for PO and RD on their body, the rod distance,
plane + sphere for PI on the rocker, the tie-rod distance, the rack prismatic, and the damper mixed
distance |RD − DC|² − s_d² = 0. Drivers are appended rows (s06 "Driving coordinates").

For the full reference corner n = 32, m = 30 and f = 2 (heave and rack travel), as in s06.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.geometry.primitives import column_normalised_cond, foot_on_axis
from suspkin.model.hardpoints import CornerHardpoints, Issue, disc_contact_point
from suspkin.solver.constraints import (Constraint, Distance, FormB, FormL, GroundContact, MixedDistance,
                                        PlaneSphere, PointDriver, RackPrismatic, ScalarDriver)
from suspkin.solver.continuation import ContinuationOptions, SweepPoint, SweepResult, continuation, sweep
from suspkin.solver.newton import NewtonOptions, NewtonResult, solve_position
from suspkin.solver.paths import LinearPath, ParameterPath
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status

Arr = NDArray[np.float64]
EZ = np.array([0.0, 0.0, 1.0])

#: Driver names accepted by ``build_corner`` and the coordinate each one drives (s06 driver table).
DRIVERS: dict[str, str] = {
    "wheel_centre_z": "z of WC (default bump driver, mm)",
    "contact_point_z": "z of the locked contact point CP (mm)",
    "lower_ball_joint_z": "z of LBJ (oracle driver, mm)",
    "rack_travel": "rack travel s along the rack axis (mm)",
    "damper_length": "damper length s_d (mm); Blundell drives the strut this way",
    "ground_contact": "height n·P of the disc contact point on the ground plane n·r = d (mm; s06 geometric "
                      "contact-point driver, any ground attitude; parameters gnd:nx, gnd:ny, gnd:nz, gnd:R)",
}

#: parameters of the ground-contact driver: ground normal seen from the body and the rolling radius
GROUND_PARAMS = ("gnd:nx", "gnd:ny", "gnd:nz")
GROUND_RADIUS = "gnd:R"

UPRIGHT = ("LBJ", "UBJ", "TRO")


def driver_param(name: str) -> str:
    """Parameter name holding the target of driver ``name``."""
    return f"drv:{name}"


class TopologyNotSupported(ValueError):
    """An analysis that does not (yet) support the corner's suspension topology (review general #1): raised before
    it would read a point the topology lacks, so the user gets the reason instead of a KeyError or a wrong result."""


def require_topology(model_or_hp: object, analysis: str, supported: tuple[str, ...] = ("double_wishbone",),
                     alternative: str = "") -> None:
    """Raise ``TopologyNotSupported`` when the corner (a ``CornerModel`` or ``CornerHardpoints``) is not one of
    ``supported`` topologies; the message names the analysis, the topology and ``alternative`` (what to use)."""
    name = getattr(model_or_hp, "topology_name", None)
    if name is None:
        hp = getattr(model_or_hp, "hardpoints", model_or_hp)
        name = getattr(getattr(hp, "topology", None), "suspension", "double_wishbone")
    if name in supported:
        return
    msg = f"{analysis} is not supported for topology {name} (supported: {', '.join(supported)})"
    raise TopologyNotSupported(msg + (f"; {alternative}" if alternative else ""))


@dataclass
class CornerModel:
    """A corner ready to solve: the constraint system, design coordinates and design parameters.

    ``q0``/``p0`` are the design configuration (Φ(q0; p0) = 0 by construction, s06 "Assembly").
    ``design_driver_values`` holds each driver's design value (mm), so travel is the change from design.
    """

    hardpoints: CornerHardpoints
    system: ConstraintSystem
    q0: Arr
    p0: dict[str, float]
    drivers: tuple[str, ...]
    design_driver_values: dict[str, float]
    loaded_radius: float
    spin_sign: float
    basis_cond: dict[str, float] = field(default_factory=dict)
    #: steering-axis points (L, U) of s02 "Symbols": the ball joints (double wishbone), the lower ball joint and
    #: the strut top mount (MacPherson), the design virtual kingpin carried by the upright (multilink); None for a
    #: wheel carrier with no steering axis (trailing arms): caster, KPI, scrub and trail are then NaN
    steer_axis_keys: tuple[str, str] | None = ("LBJ", "UBJ")
    #: wheel-carrier points used for the rigid-body twist (first = WC); see ``ConstraintSystem.upright_keys``
    upright_keys: tuple[str, ...] = ("WC", "LBJ", "UBJ", "TRO", "SP", "CP")
    #: name of the corner topology (suspkin.topology) the model was built from
    topology_name: str = "double_wishbone"
    #: topology-specific build notes (virtual kingpin, basis choice, element list) for reports and diagnostics
    notes: dict[str, object] = field(default_factory=dict)

    # ------------------------------------------------------------------ parameters and paths
    def params(self, overrides: Mapping[str, float] | None = None, **travel: float) -> dict[str, float]:
        """Full parameter dict with driver targets = design value + travel (mm), e.g.
        ``params(wheel_centre_z=20.0, rack_travel=-5.0)``; ``overrides`` sets raw parameters."""
        p = dict(self.p0)
        for name, dv in travel.items():
            if name not in self.drivers:
                raise KeyError(f"'{name}' is not a driver of this model (drivers: {self.drivers})")
            p[driver_param(name)] = self.design_driver_values[name] + float(dv)
        if overrides:
            p.update(overrides)
        return p

    def path(self, **rates: float) -> LinearPath:
        """Straight path from the design position: driver d moves by rates[d] · s (mm per unit s).
        ``path(wheel_centre_z=1.0)`` makes s the wheel-centre travel z_W in mm."""
        base = {driver_param(d): self.design_driver_values[d] for d in self.drivers}
        for d in rates:
            if d not in self.drivers:
                raise KeyError(f"'{d}' is not a driver of this model (drivers: {self.drivers})")
        return LinearPath(base, {driver_param(d): float(v) for d, v in rates.items()})

    def driver_value(self, q: ArrayLike, name: str) -> float:
        """Current value of a driver coordinate (absolute, mm)."""
        X = self.system.state(q)
        if name == "wheel_centre_z":
            return float(X.pt("WC")[2])
        if name == "contact_point_z":
            return float(X.pt("CP")[2])
        if name == "lower_ball_joint_z":
            return float(X.pt("LBJ")[2])
        if name == "rack_travel":
            return X.sc("rack")
        if name == "damper_length":
            return X.sc("s_d")
        if name == "ground_contact":
            con = next(c for c in self.system.constraints if isinstance(c, GroundContact))
            return con.contact_height(X, self.p0)
        raise KeyError(name)

    # ------------------------------------------------------------------ solves
    def solve(self, q_start: ArrayLike | None = None, options: NewtonOptions | None = None,
              overrides: Mapping[str, float] | None = None, **travel: float) -> NewtonResult:
        """One Algorithm N solve at the given driver travel from ``q_start`` (default: design q0).
        For large travel prefer ``solve_by_continuation``, which keeps the branch."""
        q = self.q0 if q_start is None else np.asarray(q_start, float)
        return solve_position(self.system, q, self.params(overrides, **travel), options)

    def solve_by_continuation(self, options: ContinuationOptions | None = None, **travel: float) -> SweepPoint | \
            SweepResult:
        """Reach the given travel by Algorithm C along the straight line from design. Returns the final
        ``SweepPoint`` on success, else the ``SweepResult`` carrying the failure status."""
        res = continuation(self.system, self.q0, self.path(**travel), 1.0, 0.0, (), options or
                           ContinuationOptions(h0=0.25, h_max=0.5))
        if res.status is Status.OK:
            return res.points[-1]
        return res

    def sweep(self, s_min: float, s_max: float, stops: Sequence[float] = (), path: ParameterPath | None = None,
              options: ContinuationOptions | None = None, **rates: float) -> SweepResult:
        """Two-sided Algorithm C sweep from design along ``path`` (or ``self.path(**rates)``)."""
        return sweep(self.system, self.q0, path or self.path(**rates), s_min, s_max, stops, options)

    # ------------------------------------------------------------------ checks
    def input_checks(self, perturbation: bool = True) -> list[Issue]:
        """s06 "Checks on the input hardpoints" on the built model (statuses, not exceptions).

        Item 2 (basis cond, COLLINEAR_POINTS), 3 (a rack-centre point ``extra_points["RACK_C"]`` lies on the
        rack line through TRI, to 1e-6 mm), 4 (design residual, and user-typed ``stated_lengths`` against the
        points, INCONSISTENT_INPUT above 1e-6 mm), 5 (rank: REDUNDANT_CONSTRAINTS; mobility equal to the
        number of drivers) and, with ``perturbation``, 7 (each chassis point moved 0.1 mm along each axis
        with the link lengths kept: the corner must still assemble).
        """
        out: list[Issue] = []
        S, p = self.system, self.p0
        r = np.abs(S.row_scale(p) * S.residual(self.q0, p)).max()
        if r > 1e-6:
            out.append(Issue(Status.INCONSISTENT_INPUT, f"design residual {r:.3e} mm > 1e-6 mm"))
        out += self._stated_length_checks()
        out += self._axis_checks()
        rank = S.rank_kinematic(self.q0, p)
        if rank < S.m_kinematic:
            out.append(Issue(Status.REDUNDANT_CONSTRAINTS, f"rank {rank} < {S.m_kinematic} kinematic rows"))
        dof = S.n - rank
        if dof != len(self.drivers):
            out.append(Issue(Status.INPUT_OUT_OF_RANGE, f"mobility {dof} != number of drivers {len(self.drivers)}"))
        for name, cn in self.basis_cond.items():
            if cn > 1e3:
                out.append(Issue(Status.COLLINEAR_POINTS, f"basis {name}: column-normalised cond {cn:.3g} > 1e3"))
        if perturbation and not out:
            out += self.perturbation_check()
        return out

    def _stated_length_checks(self) -> list[Issue]:
        """s06 input check 4 for user-typed lengths: |stated − derived| ≤ 1e-6 mm, else INCONSISTENT_INPUT."""
        out: list[Issue] = []
        P = self.hardpoints.points
        for key, val in self.hardpoints.stated_lengths.items():
            i, j = key.split("-")
            if i not in P or j not in P:
                out.append(Issue(Status.INPUT_OUT_OF_RANGE, f"stated length {key}: point not in this corner"))
                continue
            derived = float(np.linalg.norm(P[j] - P[i]))
            if abs(derived - val) > 1e-6:
                out.append(Issue(Status.INCONSISTENT_INPUT, f"stated length {key} = {val:.6f} mm but the points give "
                                                            f"{derived:.6f} mm (difference {val - derived:+.3e} mm); "
                                                            "assemble by continuation on the length (s06 method 1)"))
        return out

    def _axis_checks(self) -> list[Issue]:
        """s06 input check 3: points that must lie on an axis do (rack centre on the rack line), to 1e-6 mm."""
        hp = self.hardpoints
        if hp.topology.steering != "rack" or "RACK_C" not in hp.extra_points:
            return []
        e = hp.topology.rack_axis / np.linalg.norm(hp.topology.rack_axis)
        d = hp.extra_points["RACK_C"] - hp.points["TRI"]
        off = float(np.linalg.norm(d - (d @ e) * e))
        if off > 1e-6:
            return [Issue(Status.INCONSISTENT_INPUT, f"rack centre RACK_C is {off:.3e} mm off the rack line through "
                                                     "TRI along the rack axis (> 1e-6 mm)")]
        return []

    def perturbation_check(self, delta: float = 0.1) -> list[Issue]:
        """s06 input check 7: move each chassis point by ±``delta`` mm along x, y, z, keep every link length,
        revolute radius and plane offset at its nominal value, and solve at design driver values from the
        nominal q0. A failure means redundant constraints (Haug §5.1); reported as REDUNDANT_CONSTRAINTS."""
        from dataclasses import replace  # local: only this check rebuilds models

        out: list[Issue] = []
        keep = {k: v for k, v in self.p0.items() if k.startswith(("L:", "R:", "h:"))}
        for key in self.system.fixed:
            for axis in range(3):
                for sgn in (1.0, -1.0):
                    pts = dict(self.hardpoints.points)
                    pts[key] = pts[key] + sgn * delta * np.eye(3)[axis]
                    try:
                        m = build_corner(replace(self.hardpoints, points=pts), self.drivers)
                    except (ValueError, np.linalg.LinAlgError, FloatingPointError):
                        out.append(Issue(Status.REDUNDANT_CONSTRAINTS, f"{key} moved {sgn * delta:+.1f} mm in "
                                                                       f"{'xyz'[axis]}: model could not be built"))
                        continue
                    res = solve_position(m.system, self.q0, {**m.p0, **keep})
                    if not res.status.ok:
                        msg = f"{key} moved {sgn * delta:+.1f} mm in {'xyz'[axis]}: no assembly ({res.status.value})"
                        out.append(Issue(Status.REDUNDANT_CONSTRAINTS, msg))
        return out

    @property
    def mobility(self) -> int:
        """f = n − rank(Φ_q) of the kinematic rows at design (s06 "Natural coordinates")."""
        return self.system.n - self.system.rank_kinematic(self.q0, self.p0)


def _plane_sphere(point: str, P: dict[str, Arr], a: str, b: str, tag: str, params: dict[str, float]) -> PlaneSphere:
    foot, e, rad = foot_on_axis(P[point], P[a], P[b])
    params[f"h:{tag}"] = 0.0
    params[f"R:{tag}"] = rad
    return PlaneSphere(point, foot, e, f"h:{tag}", f"R:{tag}", label=f"{tag} revolute ({point} about {a}-{b})")


def _distance(i: str, j: str, P: dict[str, Arr], params: dict[str, float], label: str = "") -> Distance:
    name = f"L:{i}-{j}"
    params[name] = float(np.linalg.norm(P[j] - P[i]))
    return Distance(i, j, name, label=label)


def _on_body(point: str, body: str, P: dict[str, Arr], basis_cond: dict[str, float]) -> Constraint:
    """Rigid attachment of ``point`` to a body: Form L about the arm axis, Form B on the upright."""
    if body == "upright":
        al, X = FormB.coefficients(P[point], P["LBJ"], P["UBJ"], P["TRO"])
        basis_cond["upright"] = column_normalised_cond(X)
        return FormB(point, "LBJ", "UBJ", "TRO", al, label=f"{point} on upright (Form B)")
    a, b, bj = {"lower_wishbone": ("LF", "LR", "LBJ"), "upper_wishbone": ("UF", "UR", "UBJ")}[body]
    foot, e, _ = foot_on_axis(P[bj], P[a], P[b])
    al, X = FormL.coefficients(P[point], foot, e, P[bj])
    basis_cond[body] = column_normalised_cond(X)
    return FormL(point, foot, e, bj, al, label=f"{point} on {body} (Form L)")


_POINT_DRIVERS = {"wheel_centre_z": "WC", "contact_point_z": "CP", "lower_ball_joint_z": "LBJ"}


def _driver(name: str, P: dict[str, Arr], s_d0: float, R_L: float = 0.0,
            params: dict[str, float] | None = None) -> tuple[Constraint, float]:
    """Driver row and its design value (s06 driver table): point heights, rack travel, damper length, and the
    geometric contact point on a ground plane (default n = e_z, R = R_L: s06's Dixon bump driver)."""
    pn = driver_param(name)
    if name == "ground_contact":
        assert params is not None
        params.update({GROUND_PARAMS[0]: 0.0, GROUND_PARAMS[1]: 0.0, GROUND_PARAMS[2]: 1.0, GROUND_RADIUS: R_L})
        con = GroundContact("WC", "SP", GROUND_PARAMS, pn, GROUND_RADIUS, label="driver ground contact")
        a = (P["SP"] - P["WC"]) / np.linalg.norm(P["SP"] - P["WC"])
        return con, float(P["WC"][2] - R_L * np.sqrt(max(0.0, 1.0 - a[2] ** 2)))
    if name in _POINT_DRIVERS:
        pt = _POINT_DRIVERS[name]
        return PointDriver(pt, EZ, pn, label=f"driver z_{pt}"), float(P[pt][2])
    if name == "rack_travel":
        return ScalarDriver("rack", pn, label="driver rack travel"), 0.0
    return ScalarDriver("s_d", pn, label="driver damper length"), s_d0


def _check_drivers(drivers: tuple[str, ...], rack: bool, has_damper: bool) -> None:
    need = 2 if rack else 1                     # the corner's mobility: bump, plus the rack when it steers
    if len(drivers) != need or len(set(drivers)) != len(drivers):
        raise ValueError(f"the corner has {need} degree(s) of freedom ({'bump and rack' if rack else 'bump'}): it "
                         f"needs {need} different driver(s), got {list(drivers)}")
    for d in drivers:
        if d not in DRIVERS:
            raise ValueError(f"unknown driver '{d}'; choose from {sorted(DRIVERS)}")
        if d == "rack_travel" and not rack:
            raise ValueError("rack_travel driver needs topology.steering = rack")
        if d == "damper_length" and not has_damper:
            raise ValueError("damper_length driver needs a damper")


def build_corner(hp: CornerHardpoints, drivers: Sequence[str] | None = None) -> CornerModel:
    """Build the s06 point-coordinate corner for validated hardpoints.

    Parameters
    ----------
    hp : corner from ``load_hardpoints`` (reference frame, mm, left template).
    drivers : driver names from ``DRIVERS``; their number must equal the mobility (2 with a rack,
        1 with a fixed toe link). Default: ("wheel_centre_z", "rack_travel") or ("wheel_centre_z",).

    Returns a ``CornerModel``. Raises ``ValueError`` for an unknown driver name or a driver that the
    topology lacks (a programming error, not a solver failure).
    """
    if hp.topology.suspension != "double_wishbone":
        from suspkin.topology import corner_topology   # local: the topology library imports this module
        return corner_topology(hp.topology.suspension).build(hp, drivers)
    top, P = hp.topology, {k: np.asarray(v, float) for k, v in hp.points.items()}
    rack = top.steering == "rack"
    if drivers is None:
        drivers = ("wheel_centre_z", "rack_travel") if rack else ("wheel_centre_z",)
    drivers = tuple(drivers)
    _check_drivers(drivers, rack, top.damper_on is not None)
    # spin axis, contact point, loaded radius (s02 symbols)
    a = P["SP"] - P["WC"]
    a = a / np.linalg.norm(a)
    spin_sign = 1.0 if a[1] >= 0 else -1.0
    if "CP" in P:
        R_L = hp.loaded_radius if hp.loaded_radius is not None else float(np.linalg.norm(P["CP"] - P["WC"]))
    else:
        R_L = float(hp.loaded_radius)  # validated: present when CP is absent
        P["CP"] = disc_contact_point(P["WC"], spin_sign * a, R_L)
    params: dict[str, float] = {}
    basis: dict[str, float] = {}
    moving = ["LBJ", "UBJ", "TRO", "WC", "CP", "SP"]
    scalars: list[str] = []
    fixed = {k: P[k] for k in ("LF", "LR", "UF", "UR")}
    cons: list[Constraint] = [
        _plane_sphere("LBJ", P, "LF", "LR", "lower_wishbone", params),
        _plane_sphere("UBJ", P, "UF", "UR", "upper_wishbone", params),
        _distance("LBJ", "UBJ", P, params, "upright"),
        _distance("LBJ", "TRO", P, params, "upright"),
        _distance("UBJ", "TRO", P, params, "upright"),
    ]
    for pt in ("WC", "CP", "SP"):
        cons.append(_on_body(pt, "upright", P, basis))
    if rack:
        moving.append("TRI")
        scalars.append("rack")
        cons.append(RackPrismatic("TRI", P["TRI"].copy(), top.rack_axis, "rack", label="rack prismatic"))
    else:
        fixed["TRI"] = P["TRI"]
    cons.append(_distance("TRO", "TRI", P, params, "tie rod"))
    if top.rod is not None:
        moving += ["PO", "PI"]
        fixed["RA1"], fixed["RA2"] = P["RA1"], P["RA2"]
        cons.append(_on_body("PO", top.rod.attach, P, basis))
        cons.append(_distance("PO", "PI", P, params, top.rod.kind))
        cons.append(_plane_sphere("PI", P, "RA1", "RA2", "rocker", params))
    s_d0 = 0.0
    if top.damper_on is not None:
        moving.append("RD")
        scalars.append("s_d")
        fixed["DC"] = P["DC"]
        if top.damper_on == "rocker":
            foot, e, _ = foot_on_axis(P["PI"], P["RA1"], P["RA2"])
            al, X = FormL.coefficients(P["RD"], foot, e, P["PI"])
            basis["rocker"] = column_normalised_cond(X)
            cons.append(FormL("RD", foot, e, "PI", al, label="RD on rocker (Form L)"))
        else:
            cons.append(_on_body("RD", top.damper_on, P, basis))
        s_d0 = float(np.linalg.norm(P["RD"] - P["DC"]))
        cons.append(MixedDistance("DC", "RD", "s_d", s_d0, label="damper length"))
    design: dict[str, float] = {}
    for d in drivers:
        con, design[d] = _driver(d, P, s_d0, float(R_L), params)
        cons.append(con)
        params[driver_param(d)] = design[d]
    signature = [("UF", "UBJ", "UR", "LBJ"), ("LF", "LBJ", "LR", "UBJ"), ("LBJ", "TRO", "UBJ", "TRI")]
    if top.rod is not None:
        signature.append(("RA1", "PI", "RA2", "PO"))
    system = ConstraintSystem(moving, scalars, fixed, cons, params, signature)
    vals: dict[str, ArrayLike | float] = {k: P[k] for k in moving}
    if rack:
        vals["rack"] = 0.0
    if top.damper_on is not None:
        vals["s_d"] = s_d0
    q0 = system.pack(vals)
    return CornerModel(hardpoints=hp, system=system, q0=q0, p0=dict(params), drivers=drivers,
                       design_driver_values=design, loaded_radius=float(R_L), spin_sign=spin_sign,
                       basis_cond=basis)
