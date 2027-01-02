"""Quasi-static link loads for any topology from the Lagrange multipliers of its own constraint system (s09
"Quasi-static link loads": Φ_qᵀ λ = Q, with the spring and the rack locked).

At a solved pose the driver rows are replaced by locks on the spring/damper length s_d and the rack travel (s09: the
spring length and the rack are temporary constraints), which leaves the system square and 0-DOF. A known wrench on the
wheel carrier maps to the generalised force Q = C_Pᵀ f (+ Gᵀ m for a moment) through the carrier's Form B basis
(s09 "load at a point not a coordinate", D31). ``numpy.linalg.lstsq`` gives the minimum-norm multipliers (s09); the
residual ‖Φ_qᵀλ − Q‖ is the equilibrium self-check (s12: above 1e-6 of the load the status is ACCURACY_LOST, a load the
structure cannot carry is SINGULAR_JACOBIAN, a redundant structure REDUNDANT_CONSTRAINTS with min-norm loads).

Recovered quantities (sign conventions of the forces module):

* every distance row (a ball-ended link, the tie/toe link, a Panhard rod, a leaf-equivalent link): axial force
  N = 2λL, tension positive;
* every plane + sphere row pair (an A-arm or the trailing arm on its chassis axis): the force on the moving point from
  its body, −Φ_rᵀλ (N, body frame);
* the spring/damper: compression force F_s = −λ_lock (N, compression positive), checked against virtual work
  F_s = f·v_P / MR in the tests;
* the rack: the axial force the steering must hold, N along the rack axis;
* the MacPherson cylindrical rows: the transverse force of the top mount on the strut (the strut side load), N.

Units N, mm, N·mm. Left-wheel template, body frame. Never raises on a solver failure.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.geometry.primitives import skew
from suspkin.solver.constraints import (Distance, FormB, LinearDriver, MixedDistance, Parallel, PlaneSphere,
                                        PointDriver, ScalarDriver, _vec)
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status
from suspkin.topology.base import best_basis

Arr = NDArray[np.float64]
#: labels of distance rows that only make a body rigid (internal forces, not reported as members)
INTERNAL = ("upright", "carrier", "knuckle", "axle", "beam")


@dataclass
class LinkLoads:
    """Result of ``link_loads``. ``members`` {label: axial N, tension +}; ``joints`` {label: force vector on the moving
    point from its body, N}; ``spring_force_compression_N`` per spring (keyed by scalar name); ``rack_force_N``;
    ``strut_side_load_N``; ``equilibrium_residual`` relative to the load; ``cond`` of the locked Jacobian."""

    status: Status
    message: str = ""
    members: dict[str, float] = field(default_factory=dict)
    joints: dict[str, Arr] = field(default_factory=dict)
    spring_force_compression_N: dict[str, float] = field(default_factory=dict)
    rack_force_N: float = math.nan
    strut_side_load_N: float = math.nan
    equilibrium_residual: float = math.nan
    cond: float = math.nan
    rank: int = 0
    n_rows: int = 0

    def to_dict(self) -> dict[str, Any]:
        """Plain dict (lists for vectors) for JSON."""
        return {"status": self.status.value, "message": self.message, "members": dict(self.members),
                "joints": {k: [float(x) for x in v] for k, v in self.joints.items()},
                "spring_force_compression_N": dict(self.spring_force_compression_N),
                "rack_force_N": self.rack_force_N, "strut_side_load_N": self.strut_side_load_N,
                "equilibrium_residual": self.equilibrium_residual, "cond": self.cond}


def locked_system(system: ConstraintSystem, lock_scalars: Sequence[str], p: Mapping[str, float],
                  q: ArrayLike) -> tuple[ConstraintSystem, dict[str, float]]:
    """The kinematic rows of ``system`` plus a lock row s − s* = 0 on each scalar of ``lock_scalars`` (s09)."""
    X = system.state(q)
    kin = [c for c in system.constraints if not isinstance(c, (PointDriver, ScalarDriver, LinearDriver))
           and not hasattr(c, "gamma_full")]
    params = dict(p)
    locks = []
    for s in lock_scalars:
        name = f"lock:{s}"
        params[name] = X.sc(s)
        locks.append(ScalarDriver(s, name, label=f"lock {s}"))
    return ConstraintSystem(system.points, system.scalars, system.fixed, kin + locks, params, list(system.signature),
                            upright_keys=system.upright_keys), params


def point_map(system: ConstraintSystem, q: ArrayLike, P: Arr, carrier: Sequence[str]) -> Arr:
    """C_P = ∂P/∂q (3 × n) of a point P rigid with the carrier (Form B on the best basis of ``carrier``)."""
    X = system.state(q)
    pts = {k: X.pt(k) for k in carrier}
    b3, _ = best_basis(pts, list(carrier))
    al, _ = FormB.coefficients(P, pts[b3[0]], pts[b3[1]], pts[b3[2]])
    fb = FormB("__P", *b3, al)
    C = np.zeros((3, system.n))
    for key, block in fb.jacobian(X, {}):
        if key == "__P":
            continue
        idx = system.index(key) if key in system.points else None
        if isinstance(idx, slice):
            C[:, idx] -= block
    return C


def rotation_map(system: ConstraintSystem, q: ArrayLike, carrier: Sequence[str]) -> Arr:
    """G = ∂θ/∂q (3 × n): the small rotation of the carrier from its point displacements by the s02 least-squares
    normal equation (exact for a rigid motion; ``outputs.rigid``)."""
    X = system.state(q)
    C = X.pt(carrier[0])
    A = np.zeros((3, 3))
    for k in carrier[1:]:
        d = X.pt(k) - C
        A += (d @ d) * np.eye(3) - np.outer(d, d)
    Ainv = np.linalg.inv(A)
    G = np.zeros((3, system.n))

    def add(key: str, M: Arr) -> None:
        if key in system.points:
            G[:, system.index(key)] += M
    from suspkin.geometry.primitives import skew
    for k in carrier[1:]:
        d = X.pt(k) - C
        S = Ainv @ skew(d)
        add(k, S)
        add(carrier[0], -S)
    return G


def generalised_force(system: ConstraintSystem, q: ArrayLike, force: ArrayLike, at: ArrayLike,
                      carrier: Sequence[str], moment: ArrayLike = (0.0, 0.0, 0.0)) -> Arr:
    """Q = C_Pᵀ f + Gᵀ m for a force f (N) at the carrier point ``at`` (mm) and a moment m (N·mm)."""
    Q = point_map(system, q, np.asarray(at, float), carrier).T @ np.asarray(force, float)
    m = np.asarray(moment, float)
    if np.any(m):
        Q = Q + rotation_map(system, q, carrier).T @ m
    return Q


def solve_loads(system: ConstraintSystem, q: ArrayLike, p: Mapping[str, float], Q: Arr, load_scale: float,
                rack_axis: Arr | None = None) -> LinkLoads:
    """Minimum-norm multipliers of Φ_qᵀλ = Q and the recovered member, joint, spring and rack forces."""
    q = np.asarray(q, float)
    J = system.jacobian(q, p)
    if not (np.all(np.isfinite(J)) and np.all(np.isfinite(Q))):
        return LinkLoads(Status.INPUT_OUT_OF_RANGE, "non-finite Jacobian or load")
    lam, *_ = np.linalg.lstsq(J.T, Q, rcond=None)
    from suspkin.solver.rank import singular_values
    sv = singular_values(J)
    rank = int(np.sum(sv > 1e-10 * sv[0]))
    res = float(np.linalg.norm(J.T @ lam - Q)) / max(load_scale, 1e-30)
    out = LinkLoads(Status.OK, rank=rank, n_rows=J.shape[0], equilibrium_residual=res,
                    cond=float(sv[0] / sv[-1]) if sv[-1] > 0 else math.inf)
    X = system.state(q)
    r = 0
    for c in system.constraints:
        lc = lam[r:r + c.m]
        if isinstance(c, Distance) and c.label in INTERNAL:
            pass                                    # rigidity rows of the carrier: internal forces, not members
        elif isinstance(c, Distance):
            out.members[c.label if c.label not in out.members else f"{c.label} {c.i}-{c.j}"] = \
                float(2.0 * lc[0] * np.linalg.norm(X.pt(c.j) - X.pt(c.i)))
        elif isinstance(c, PlaneSphere):
            Jr = np.vstack([c.e, 2.0 * (X.pt(c.point) - c.A)])
            out.joints[c.label] = -(Jr.T @ lc)
        elif isinstance(c, ScalarDriver) and c.scalar == "rack":
            out.rack_force_N = float(lc[0])
        elif isinstance(c, ScalarDriver):
            out.spring_force_compression_N[c.scalar] = float(-lc[0])
        elif isinstance(c, Parallel) and c.label.startswith("strut"):
            # force of the top mount on the strut (and so on the knuckle) from the cylindrical rows: the ST block of
            # Φ_q (fixed point, dropped by the assembler); Φ is translation invariant, so it is minus the sum of the
            # moving blocks. Perpendicular to the strut axis by construction.
            b = _vec(X, c.b)
            f_top = (-skew(b)[list(c.rows), :]).T @ lc
            out.joints["strut top mount (transverse)"] = f_top
            out.strut_side_load_N = float(np.linalg.norm(f_top))
        elif isinstance(c, MixedDistance):
            pass
        r += c.m
    if res > 1e-6:
        if rank < J.shape[1]:
            out.status, out.message = Status.SINGULAR_JACOBIAN, (f"the structure cannot carry this load (rank {rank} "
                                                                 f"< {J.shape[1]}, residual {res:.2e})")
        else:
            out.status, out.message = Status.ACCURACY_LOST, f"equilibrium residual {res:.2e} of the load"
    elif rank < J.shape[0]:
        out.status, out.message = Status.REDUNDANT_CONSTRAINTS, ("redundant structure: minimum-norm loads (the split "
                                                                 "between redundant members is not unique)")
    return out


def link_loads(model: Any, q: ArrayLike, force: ArrayLike, moment: ArrayLike = (0.0, 0.0, 0.0),
               at: str | ArrayLike = "disc") -> LinkLoads:
    """Loads in every element of a corner model (any topology) at the solved coordinates ``q`` for a tyre force
    ``force`` (N, body frame, left template) and moment ``moment`` (N·mm) at ``at``: 'disc' (the disc contact point at
    the pose, s02), 'locked' (the carrier point CP) or an explicit point (mm). The spring/damper (s_d) and the rack are
    locked; without a spring/damper the vertical load has no path and the status is SINGULAR_JACOBIAN (unless the
    load is purely lateral and the links carry it)."""
    from suspkin.outputs.wheel import contact_point_disc, spin_axis

    S = model.system
    q = np.asarray(q, float)
    if not np.all(np.isfinite(q)):
        return LinkLoads(Status.INPUT_OUT_OF_RANGE, "non-finite pose coordinates")
    p = dict(model.p0)
    for d in model.drivers:                         # the driver targets at q (not needed by the locked rows)
        p[f"drv:{d}"] = model.driver_value(q, d) if d != "ground_contact" else p[f"drv:{d}"]
    locks = [s for s in ("s_d", "rack") if s in S.scalars]
    L, pl = locked_system(S, locks, p, q)
    X = S.state(q)
    if isinstance(at, str):
        if at == "locked":
            Pt = X.pt("CP")
        else:
            Pt, _, _ = contact_point_disc(X.pt("WC"), spin_axis(model, X), model.loaded_radius)
    else:
        Pt = np.asarray(at, float)
    carrier = [k for k in model.upright_keys if k in S.points]
    Q = generalised_force(L, q, force, Pt, carrier, moment)
    scale = float(np.linalg.norm(force)) + float(np.linalg.norm(moment)) / max(model.loaded_radius, 1.0)
    return solve_loads(L, q, pl, Q, scale)


__all__ = ["LinkLoads", "link_loads", "locked_system", "generalised_force", "solve_loads", "point_map", "rotation_map"]
