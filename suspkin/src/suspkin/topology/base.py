"""Common machinery of the topology library: point schemas, Grübler counts, redundancy reports and the shared
wheel-carrier pieces (spin axis, contact point, drivers, damper) every corner topology builds from the s06
constraint library.

A corner topology is a ``CornerTopology`` object registered in ``suspkin.topology.CORNER_TOPOLOGIES``. It parses
its ``topology:`` block, names and checks its points, counts its mobility by Grübler (s06 "Cross-check with
Grübler"; TC-BLU-05 joint table) and builds a ``CornerModel`` whose unknowns always include the wheel centre WC,
the spin-axis point SP and the locked contact point CP, so every s02–s05 output and every driver of s06 works on
it unchanged. Units mm, rad; left-wheel template (s01).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.geometry.primitives import column_normalised_cond, foot_on_axis
from suspkin.model.hardpoints import CornerHardpoints, Issue, Topology, disc_contact_point
from suspkin.solver.constraints import (Constraint, Distance, FormB, FormL, MixedDistance, PlaneSphere,
                                        RackPrismatic)
from suspkin.solver.rank import numerical_rank, redundant_rows
from suspkin.status import Status

Arr = NDArray[np.float64]

#: constraints removed per joint type (Grübler; Blundell & Harty Table 4.1 as in TC-BLU-05)
REMOVED: dict[str, int] = {"spherical": 3, "revolute": 5, "universal": 4, "cylindrical": 4, "prismatic": 5,
                           "fixed": 6, "inplane": 1, "planar": 3, "distance": 1}

#: points every wheel carrier has (s02 symbols): wheel centre, spin-axis point, optional locked contact point
WHEEL_POINTS: dict[str, str] = {
    "WC": "wheel centre (wheel carrier)",
    "SP": "second point on the spin axis, inboard or outboard of WC (wheel carrier)",
    "CP": "optional locked contact point at design (wheel carrier); default: disc lowest point at design",
}
DAMPER_POINTS: dict[str, str] = {
    "RD": "spring/damper moving end (on the body named by topology.damper.attach)",
    "DC": "spring/damper chassis end",
}
STEER_POINTS: dict[str, str] = {
    "TRO": "tie-rod (toe-link) outer ball joint (wheel carrier)",
    "TRI": "tie-rod (toe-link) inner ball joint: on the rack at rack travel 0, or fixed to the chassis",
}


@dataclass(frozen=True)
class GrublerCount:
    """Grübler–Kutzbach count for a spatial mechanism (s06 "Cross-check with Grübler"):
    f = 6 n_moving − Σ removed(joint), minus the idle freedoms (spins of ball-ended links, which point coordinates
    do not carry). ``expected`` is the mobility the drivers must match."""

    moving_bodies: int
    joints: dict[str, int]
    idle: int
    note: str = ""

    @property
    def removed(self) -> int:
        """Σ constraints removed by the joints."""
        return sum(REMOVED[k] * n for k, n in self.joints.items())

    @property
    def gross(self) -> int:
        """6 n − Σ removed (idle freedoms included)."""
        return 6 * self.moving_bodies - self.removed

    @property
    def mobility(self) -> int:
        """Gross count minus the idle freedoms: the mobility the point-coordinate model must have."""
        return self.gross - self.idle

    def to_dict(self) -> dict[str, Any]:
        """Plain dict for reports."""
        return {"moving_bodies": self.moving_bodies, "joints": dict(self.joints), "idle": self.idle,
                "gross": self.gross, "mobility": self.mobility, "note": self.note}


@dataclass(frozen=True)
class MobilityReport:
    """Grübler against the numerical rank (s06 check 5; Haug §10.1: Grübler is necessary, not sufficient)."""

    grubler: GrublerCount
    n_coordinates: int
    n_kinematic_rows: int
    rank: int
    numerical_mobility: int
    redundant: tuple[str, ...]
    issues: tuple[Issue, ...] = ()

    @property
    def ok(self) -> bool:
        """True when the numerical mobility equals Grübler's and no row is redundant."""
        return not self.issues


def mobility_report(system: Any, q: Arr, p: Mapping[str, float], grubler: GrublerCount) -> MobilityReport:
    """Compare Grübler's count with f = n − rank(Φ_q) of the scaled kinematic rows and name redundant rows by pivoted
    QR of Jᵀ (s06 "Redundant constraints"). Issues: REDUNDANT_CONSTRAINTS for a rank-deficient row set (named),
    INPUT_OUT_OF_RANGE when the numerical mobility differs from Grübler (special geometry or a modelling error)."""
    J = (system.row_scale(p)[:, None] * system.jacobian(q, p))[: system.m_kinematic]
    rank = numerical_rank(J)
    f = system.n - rank
    labels: list[str] = []
    for c in system.constraints[: len([c for c in system.constraints])]:
        labels += [c.label] * c.m
    red = tuple(labels[i] for i in redundant_rows(J)) if rank < J.shape[0] else ()
    issues: list[Issue] = []
    if red:
        issues.append(Issue(Status.REDUNDANT_CONSTRAINTS, f"{len(red)} redundant constraint row(s): "
                                                          f"{', '.join(dict.fromkeys(red))} (rank {rank} < "
                                                          f"{J.shape[0]} rows)"))
    if f != grubler.mobility:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"numerical mobility {f} differs from Grübler's {grubler.mobility} "
                                                       f"({grubler.gross} gross − {grubler.idle} idle spins): "
                                                       "special geometry (parallel or coincident lines) or a missing / "
                                                       "extra element"))
    return MobilityReport(grubler, system.n, J.shape[0], rank, f, red, tuple(issues))


# ------------------------------------------------------------------------------------------------ helpers

def vec(v: Any) -> Arr:
    """Finite 3-vector or ValueError."""
    a = np.asarray(v, dtype=float)
    if a.shape != (3,) or not np.all(np.isfinite(a)):
        raise ValueError("not a finite 3-vector")
    return a


def wheel_setup(hp: CornerHardpoints, P: dict[str, Arr]) -> tuple[float, float]:
    """Spin-axis sign σ and loaded radius R_L; adds the design disc contact point CP when it is not given
    (s02 "Contact point"; same rule as the double wishbone)."""
    a = P["SP"] - P["WC"]
    a = a / np.linalg.norm(a)
    spin_sign = 1.0 if a[1] >= 0 else -1.0
    if "CP" in P:
        R_L = hp.loaded_radius if hp.loaded_radius is not None else float(np.linalg.norm(P["CP"] - P["WC"]))
    else:
        R_L = float(hp.loaded_radius)
        P["CP"] = disc_contact_point(P["WC"], spin_sign * a, R_L)
    return spin_sign, float(R_L)


def best_basis(P: Mapping[str, Arr], candidates: Sequence[str], min_sep: float = 1.0) -> tuple[tuple[str, str, str], float]:
    """Three candidate points of one rigid body whose Form B basis X̄ = [a, b, a × b] has the smallest
    column-normalised condition number (s06 "Form B": X̄ must be well conditioned). Points closer than
    ``min_sep`` mm to an earlier candidate are skipped (coincident virtual joints)."""
    keys: list[str] = []
    for k in candidates:
        if all(np.linalg.norm(P[k] - P[j]) >= min_sep for j in keys):
            keys.append(k)
    best, cn_best = None, math.inf
    n = len(keys)
    for i in range(n):
        for j in range(i + 1, n):
            for k in range(j + 1, n):
                a, b = P[keys[j]] - P[keys[i]], P[keys[k]] - P[keys[i]]
                cn = column_normalised_cond(np.column_stack([a, b, np.cross(a, b)]))
                if cn < cn_best:
                    best, cn_best = (keys[i], keys[j], keys[k]), cn
    if best is None:
        raise ValueError("fewer than three distinct points on the wheel carrier")
    return best, cn_best


def distance(i: str, j: str, P: Mapping[str, Arr], params: dict[str, float], label: str = "") -> Distance:
    """Distance row with its design length L:<i>-<j> (s06 "Distance")."""
    name = f"L:{i}-{j}"
    params[name] = float(np.linalg.norm(P[j] - P[i]))
    return Distance(i, j, name, label=label)


def revolute(point: str, P: Mapping[str, Arr], a: str, b: str, tag: str, params: dict[str, float]) -> PlaneSphere:
    """Plane + sphere of ``point`` about the fixed chassis axis a → b (s06 "Revolute": adopted for every chassis axis)."""
    foot, e, rad = foot_on_axis(P[point], P[a], P[b])
    params[f"h:{tag}"] = 0.0
    params[f"R:{tag}"] = rad
    return PlaneSphere(point, foot, e, f"h:{tag}", f"R:{tag}", label=f"{tag} revolute ({point} about {a}-{b})")


def form_b(point: str, basis: tuple[str, str, str], P: Mapping[str, Arr], label: str) -> tuple[FormB, float]:
    """``point`` rigid on the body with basis points (i, j, k) (s06 "Form B"); returns (row, cond)."""
    al, X = FormB.coefficients(P[point], P[basis[0]], P[basis[1]], P[basis[2]])
    return FormB(point, *basis, al, label=label), column_normalised_cond(X)


def form_l(point: str, a: str, b: str, M: str, P: Mapping[str, Arr], label: str) -> tuple[FormL, float]:
    """``point`` rigid on a body turning about the fixed axis a → b with moving point M (s06 "Form L")."""
    foot, e, _ = foot_on_axis(P[M], P[a], P[b])
    al, X = FormL.coefficients(P[point], foot, e, P[M])
    return FormL(point, foot, e, M, al, label=label), column_normalised_cond(X)


def steering_rows(top: Topology, P: Mapping[str, Arr], params: dict[str, float], moving: list[str],
                  scalars: list[str], fixed: dict[str, Arr]) -> list[Constraint]:
    """Rack prismatic + tie rod, or a fixed toe link (s06 reference corner). Nothing for ``steering: none``."""
    if top.steering == "none":
        return []
    out: list[Constraint] = []
    if top.steering == "rack":
        moving.append("TRI")
        scalars.append("rack")
        out.append(RackPrismatic("TRI", P["TRI"].copy(), top.rack_axis, "rack", label="rack prismatic"))
    else:
        fixed["TRI"] = P["TRI"]
    out.append(distance("TRO", "TRI", P, params, "tie rod" if top.steering == "rack" else "toe link"))
    return out


def damper_rows(P: Mapping[str, Arr], fixed: dict[str, Arr], moving: list[str], scalars: list[str],
                attach_row: Constraint | None, from_key: str = "DC", to_key: str = "RD") -> tuple[list[Constraint], float]:
    """Mixed-distance damper |to − from|² − s_d² = 0 (s06 "Spring and damper lengths"); ``attach_row`` fixes the
    moving end on its body (None when the moving end is already a coordinate)."""
    out: list[Constraint] = []
    if attach_row is not None:
        moving.append(to_key)
        out.append(attach_row)
    if from_key not in moving:
        fixed.setdefault(from_key, P[from_key])
    scalars.append("s_d")
    s_d0 = float(np.linalg.norm(P[to_key] - P[from_key]))
    out.append(MixedDistance(from_key, to_key, "s_d", s_d0, label="damper length"))
    return out, s_d0


def check_lengths(P: Mapping[str, Arr], pairs: Sequence[tuple[str, str, str]], issues: list[Issue]) -> bool:
    """Zero-length links (s06: < 1 mm is INPUT_OUT_OF_RANGE). Returns False when one is found."""
    ok = True
    for i, j, what in pairs:
        if i in P and j in P:
            L = float(np.linalg.norm(P[j] - P[i]))
            if L < 1.0:
                issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"{what} {i}-{j} has length {L:.4g} mm (< 1 mm): "
                                                               "zero-length link"))
                ok = False
    return ok


def check_axis_offset(P: Mapping[str, Arr], point: str, a: str, b: str, what: str, issues: list[Issue]) -> None:
    """A point turning about the axis a → b must lie off it (s06 check 2: COLLINEAR_POINTS)."""
    _, e, rad = foot_on_axis(P[point], P[a], P[b])
    if rad < 1.0:
        issues.append(Issue(Status.COLLINEAR_POINTS, f"{what}: {point} is {rad:.3g} mm from the {a}-{b} axis "
                                                     "(collinear points)"))


def parse_steering(t: Mapping[str, Any], issues: list[Issue], frame: Any, allowed: Sequence[str]) -> tuple[str, Arr]:
    """``steering`` of a topology block: 'rack' (with an optional axis), 'fixed_toe_link' or 'none'."""
    from suspkin.model.frames import direction_to_reference
    st = t.get("steering", "none" if "none" in allowed else None)
    st_type = st.get("type") if isinstance(st, Mapping) else st
    axis = np.array([0.0, 1.0, 0.0])
    if st_type not in allowed:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.steering must be one of {list(allowed)}, "
                                                       f"got {st_type!r}"))
        return "invalid", axis
    if st_type == "rack" and isinstance(st, Mapping) and "axis" in st:
        try:
            a = vec(st["axis"])
            if np.linalg.norm(a) == 0.0:
                raise ValueError
            axis = direction_to_reference(a / np.linalg.norm(a), frame)
        except (ValueError, TypeError):
            issues.append(Issue(Status.INPUT_OUT_OF_RANGE, "topology.steering.axis must be a finite non-zero 3-vector"))
    return str(st_type), axis


def parse_damper(t: Mapping[str, Any], issues: list[Issue], allowed: Sequence[str]) -> str | None:
    """``damper`` of a topology block: {attach: <body>} or none."""
    d = t.get("damper")
    on = d.get("attach") if isinstance(d, Mapping) else d
    if on in (None, "none", False):
        return None
    if on not in allowed:
        issues.append(Issue(Status.INPUT_OUT_OF_RANGE, f"topology.damper.attach must be one of {list(allowed)} or "
                                                       f"none, got {on!r}"))
        return None
    return str(on)


@dataclass
class CornerTopology:
    """Base of a corner topology definition (subclasses override the hooks). ``name`` is the key used in
    ``topology.suspension``; ``title`` and ``description`` are for the CLI wizard, the docs and the diagnostics."""

    name: str = ""
    title: str = ""
    description: str = ""
    steering_options: tuple[str, ...] = ("rack", "fixed_toe_link")
    references: tuple[str, ...] = ()
    defaults: dict[str, Any] = field(default_factory=dict)

    # -- schema
    def point_names(self, top: Topology) -> dict[str, str]:  # pragma: no cover - overridden
        raise NotImplementedError

    def required_points(self, top: Topology) -> list[str]:  # pragma: no cover - overridden
        raise NotImplementedError

    def link_pairs(self, top: Topology) -> list[tuple[str, str, str]]:  # pragma: no cover - overridden
        raise NotImplementedError

    def chassis_points(self, top: Topology) -> list[str]:  # pragma: no cover - overridden
        raise NotImplementedError

    def parse(self, t: Mapping[str, Any], issues: list[Issue], frame: Any) -> Topology | None:  # pragma: no cover
        raise NotImplementedError

    def geometry_checks(self, P: dict[str, Arr], top: Topology, issues: list[Issue]) -> None:  # pragma: no cover
        raise NotImplementedError

    def grubler(self, top: Topology) -> GrublerCount:  # pragma: no cover - overridden
        raise NotImplementedError

    def build(self, hp: CornerHardpoints, drivers: Sequence[str] | None = None):  # noqa: ANN201  # pragma: no cover
        raise NotImplementedError

    def template(self) -> dict[str, Any]:  # pragma: no cover - overridden
        """A generic corner block (points of a plausible example) for ``project new --wizard``."""
        raise NotImplementedError


def finish_corner(hp: CornerHardpoints, P: dict[str, Arr], moving: list[str], scalars: list[str],
                  fixed: dict[str, Arr], cons: list[Constraint], params: dict[str, float], basis: dict[str, float],
                  drivers: Sequence[str] | None, signature: list[tuple[str, str, str, str]], upright_keys: tuple[str, ...],
                  steer_axis_keys: tuple[str, str] | None, s_d0: float, spin_sign: float, R_L: float,
                  notes: dict[str, Any] | None = None):  # noqa: ANN201 - CornerModel (import cycle)
    """Append the drivers (s06 driver table, shared with the double wishbone) and build the ``CornerModel``."""
    from suspkin.model.corner import CornerModel, _check_drivers, _driver, driver_param
    from suspkin.solver.system import ConstraintSystem

    top = hp.topology
    rack = top.steering == "rack"
    if drivers is None:
        drivers = ("wheel_centre_z", "rack_travel") if rack else ("wheel_centre_z",)
    drivers = tuple(drivers)
    _check_drivers(drivers, rack, "s_d" in scalars)
    design: dict[str, float] = {}
    for d in drivers:
        con, design[d] = _driver(d, P, s_d0, float(R_L), params)
        cons.append(con)
        params[driver_param(d)] = design[d]
    system = ConstraintSystem(moving, scalars, fixed, cons, params, signature, upright_keys=tuple(upright_keys))
    vals: dict[str, Any] = {k: P[k] for k in moving}
    if rack:
        vals["rack"] = 0.0
    if "s_d" in scalars:
        vals["s_d"] = s_d0
    q0 = system.pack(vals)
    return CornerModel(hardpoints=hp, system=system, q0=q0, p0=dict(params), drivers=drivers,
                       design_driver_values=design, loaded_radius=float(R_L), spin_sign=spin_sign, basis_cond=basis,
                       steer_axis_keys=steer_axis_keys, upright_keys=tuple(upright_keys), topology_name=top.suspension,
                       notes=dict(notes or {}))
