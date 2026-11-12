"""Compliance of any topology: the generic compliant-element assembly (parity 2, TOPOLOGIES gap 1; s09 "Compliance and
elastokinematics", route 1; Knapczyk & Maniowski 2006).

The double wishbone keeps its s09 structure (``compliance.corner.CompliantCorner``, unchanged). Every other corner
topology (MacPherson, multilink, trailing and semi-trailing arm) and the axle topologies (solid axle, twist beam) are
made elastic from their **own constraint system** (the same s06 library the kinematics solve), element by element:

* **two-force links** (a ``Distance`` row between two bodies or a body and the chassis: tie rod, toe link, multilink
  links, axle locators, Panhard / Watt's rods, leaf-equivalent links) become axial springs, 1/k = 1/(EA/L) (the
  spec's ``links`` by member name, else ``link_default``) + the two rod ends' radial compliance; a link with no
  compliance stays a rigid row. A ``Distance`` inside one rigid body (the MacPherson knuckle triangle) stays rigid;
* every **chassis point** with a finite bracket (in series with its bush, ``CompliantSpec.bracket``) becomes a node on
  a 3 × 3 spring to its design position; the pivots of an arm on a chassis axis (``PlaneSphere`` + ``Form L``: an
  A-arm, a trailing arm, a twist-beam half) also take the inboard-bearing compliance with its bore along the axis.
  When a pivot is a node the arm is re-expressed on moving points: the plane + sphere rows become the two rigid legs
  M–A, M–B and every Form L point of the arm a Form B point on (A, B, M) with the rigid bar A–B, so the arm stays a
  rigid body on its compliant pivots (s06 Form B);
* the **spring** (the damper's mixed coordinate s_d, or each axle spring) is a spring on that scalar with its rate;
  without a rate (None / inf) it is locked; a rate of 0 leaves the coordinate free (no spring);
* the **rack** is a spring along its travel (``rack_N_per_mm``), else locked;
* **ball joints** (``CompliantSpec.generic_ball_joint``; the compliance file's ``ball_joints``): rigid by default (their
  compliance is then the links' rod ends). When given, every arm ball joint (a plane + sphere arm whose only point on
  the wheel carrier is its ball joint M: the MacPherson LBJ, a multilink A-arm's AnO; not a trailing arm, whose arm is
  the carrier) is split into the arm's point M@arm and the carrier's point M, joined by a 3 × 3 spring
  R diag(k_r, k_r, k_a) Rᵀ with the bore along the body +z axis (D61); the arm turns on its pivots by the two
  distances M@arm–A, M@arm–B (the plane + sphere), its Form L points follow M@arm;
* every other row (Form B rigid bodies, the MacPherson strut's cylindrical rows, the rack guide, Watt's crank) stays a
  rigid constraint;
* the K&C-rig hold replaces the travel drivers: the wheel-centre height (``hold='wheel_centre_z'``, each wheel of an
  axle), or nothing (``hold=None``: the spring carries the vertical load).

Equilibrium as ``CompliantCorner``: stationary Π = Σ ½ (ℓ − ℓ₀)²/c + Σ ½ Δᵀ K Δ + Σ ½ k (s − s₀)² − Σ fᵀ r(x) subject to
the rigid rows, linearised at the unloaded pose and solved in the null space of the rigid rows (robust in the rigid
limit). The tyre wrench is the forces module's (``structure.upright_wrench``: patch force at the disc point, free-rolling
spin torque removed, brake / drive reaction by ``TorqueReaction``) on the carrier's material points by Form B; the
outputs (twist of the carrier about the wheel centre, its screw, Δtoe and Δcamber from the rotated spin axis with the
s02 definitions, element forces, the Maxwell-Mohr shares) are those of ``CompliantCorner``, so the compliance study
runs unchanged.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.compliance.corner import Deflection, Element, _couples, _kabsch, _rotvec, _skew
from suspkin.compliance.model import CompliantSpec
from suspkin.compliance.screw import screw_from_twist
from suspkin.forces.structure import EX, EZ, PatchLoad, TorqueReaction, upright_wrench
from suspkin.outputs.wheel import camber, contact_point_disc, toe_left
from suspkin.solver.constraints import (Distance, FormB, FormL, GroundContact, LinearDriver, PlaneSphere, PointDriver,
                                        ScalarDriver)
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status

Arr = NDArray[np.float64]
DRIVER_TYPES = (PointDriver, ScalarDriver, GroundContact)
#: Distance rows that are a rigid body's own (the axle body triangle, a twist-beam half on its bush, a Watt's crank)
RIGID_BODY_LABELS = ("axle", "beam", "knuckle")


def _snake(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


@dataclass
class _Lock:
    """Rigid scalar lock Φ = s − s₀ (a spring without a rate, a rigid rack)."""

    scalar: str
    value: float
    label: str = ""
    m: int = 1
    params: tuple[str, ...] = ()

    def residual(self, X: Any, p: Mapping[str, float]) -> Arr:
        return np.array([X.sc(self.scalar) - self.value])

    def jacobian(self, X: Any, p: Mapping[str, float]) -> list[tuple[str, Arr]]:
        return [(self.scalar, np.ones((1, 1)))]

    def scale(self, p: Mapping[str, float]) -> Arr:
        return np.ones(1)


@dataclass
class _Hold:
    """K&C hold Φ = e_z · r_P − z₀ (the wheel-centre height)."""

    point: str
    value: float
    label: str = ""
    m: int = 1
    params: tuple[str, ...] = ()

    def residual(self, X: Any, p: Mapping[str, float]) -> Arr:
        return np.array([float(X.pt(self.point)[2]) - self.value])

    def jacobian(self, X: Any, p: Mapping[str, float]) -> list[tuple[str, Arr]]:
        return [(self.point, EZ[None, :].copy())]

    def scale(self, p: Mapping[str, float]) -> Arr:
        return np.ones(1)


@dataclass
class Wheel:
    """One loaded wheel of the elastic structure: its carrier's Form B base (three moving points), wheel-centre and
    spin-axis point names, the design wheel centre, spin axis and disc contact point, the loaded radius."""

    name: str
    base: tuple[str, str, str]
    wc: str
    sp: str
    carrier: tuple[str, ...]
    wc0: Arr
    a0: Arr
    patch0: Arr
    radius: float
    sign: float = 1.0


def _arm_axes(S: ConstraintSystem) -> dict[str, tuple[str, str]]:
    """{moving point M: (pivot A, pivot B)} of every plane + sphere arm, from its label '(M about A-B)'."""
    out = {}
    for c in S.constraints:
        if isinstance(c, PlaneSphere):
            m = re.search(r"\((\S+) about (\S+)-(\S+)\)", c.label)
            if m:
                out[m.group(1)] = (m.group(2), m.group(3))
    return out


class ElasticStructure:
    """The generic compliant-element assembly (module docstring) of a constraint system ``S`` at coordinates ``q``.

    ``bodies`` {name: point names} are the rigid bodies (a Distance inside one is rigid); ``springs`` {scalar: rate
    N/mm} the spring coordinates; ``wheels`` the loaded wheels; ``hold`` the wheel-centre points held (K&C rig)."""

    def __init__(self, S: ConstraintSystem, q: ArrayLike, p: Mapping[str, float], spec: CompliantSpec,
                 bodies: Mapping[str, Sequence[str]], springs: Mapping[str, float], wheels: Sequence[Wheel],
                 hold: Sequence[str] = ()) -> None:
        self.spec, self.wheels = spec, list(wheels)
        q = np.asarray(q, float)
        X = S.state(q)
        P = {k: np.asarray(v, float) for k, v in S.all_points(q).items()}
        self.P0 = P
        arms = _arm_axes(S)
        formL_arm: dict[str, str] = {}                # Form L point -> the arm's moving point M
        for c in S.constraints:
            if isinstance(c, FormL):
                formL_arm[c.point] = c.M
        # ---- chassis points that become nodes
        refs: set[str] = set()
        for c in S.constraints:
            for k, _ in c.jacobian(X, p):
                if k in S.fixed:
                    refs.add(k)
            if isinstance(c, PlaneSphere) and c.point in arms:
                refs |= set(arms[c.point])
        self.K_node: dict[str, Arr] = {}
        for key in sorted(refs):
            C = np.zeros((3, 3))
            Kb = spec.bracket(key)
            finite = bool(np.all(np.isfinite(Kb)))
            if finite:
                C = C + np.linalg.inv(Kb)
            bearing = next(((M, ab) for M, ab in arms.items() if key in ab), None)
            if bearing is not None and spec.inboard_bearing is not None:
                A, B = bearing[1]
                C = C + spec.inboard_bearing.compliance(P[B] - P[A])
                finite = True
            if finite and np.linalg.norm(C) > 0:
                self.K_node[key] = np.linalg.inv(C)
        promoted = set(self.K_node)
        # ---- ball joints split into arm side M@arm and carrier side M (module docstring)
        carrier_pts = {k for v in bodies.values() for k in v}
        bj: dict[str, str] = {}
        bj_K: dict[str, Arr] = {}
        if spec.generic_ball_joint is not None:
            C = spec.generic_ball_joint.compliance(EZ)
            if np.linalg.norm(C) > 0:
                if np.linalg.matrix_rank(C) < 3:
                    raise ValueError("ball_joints: give finite radial and axial rates (or none: rigid)")
                for M in arms:
                    arm_pts = {k for k, m in formL_arm.items() if m == M}
                    if M in carrier_pts and not (arm_pts & carrier_pts):
                        bj[M] = f"{M}@arm"
                        bj_K[M] = np.linalg.inv(C)
                        P[bj[M]] = P[M].copy()
        # ---- rigid rows and elastic elements
        rows: list[Any] = []
        els: list[Element] = []
        body_sets = [set(v) for v in bodies.values()]
        for M, (A, B) in arms.items():
            body_sets.append({M, A, B} | {k for k, m in formL_arm.items() if m == M})
        self.rigid_links: list[str] = []
        for c in S.constraints:
            if isinstance(c, DRIVER_TYPES) or (isinstance(c, LinearDriver) and getattr(c, "target_param", "") !=
                                               "drv:windup"):
                continue
            if isinstance(c, PlaneSphere) and c.point in bj:
                A, B = arms[c.point]
                M = bj[c.point]
                rows += [Distance(M, A, f"__leg:{M}{A}", label=f"arm leg {M}-{A}"),
                         Distance(M, B, f"__leg:{M}{B}", label=f"arm leg {M}-{B}")]
                if set(arms[c.point]) & promoted and any(m == c.point for m in formL_arm.values()):
                    rows.append(Distance(A, B, f"__leg:{A}{B}", label=f"arm bar {A}-{B}"))
                continue
            if isinstance(c, FormL) and c.M in bj:
                if set(arms[c.M]) & promoted:
                    A, B = arms[c.M]
                    al, _ = FormB.coefficients(P[c.point], P[A], P[B], P[bj[c.M]])
                    rows.append(FormB(c.point, A, B, bj[c.M], al, label=f"arm point {c.point} (form B on {A},{B},"
                                                                       f"{bj[c.M]})"))
                else:
                    rows.append(FormL(c.point, c.O, c.e, bj[c.M], c.alpha, label=c.label))
                continue
            if isinstance(c, PlaneSphere) and c.point in arms and set(arms[c.point]) & promoted:
                A, B = arms[c.point]
                M = c.point
                rows += [Distance(M, A, f"__leg:{M}{A}", label=f"arm leg {M}-{A}"),
                         Distance(M, B, f"__leg:{M}{B}", label=f"arm leg {M}-{B}")]
                if any(m == M for m in formL_arm.values()):
                    rows.append(Distance(A, B, f"__leg:{A}{B}", label=f"arm bar {A}-{B}"))
                continue
            if isinstance(c, FormL) and c.point in formL_arm and set(arms.get(c.M, ())) & promoted:
                A, B = arms[c.M]
                al, _ = FormB.coefficients(P[c.point], P[A], P[B], P[c.M])
                rows.append(FormB(c.point, A, B, c.M, al, label=f"arm point {c.point} (form B on {A},{B},{c.M})"))
                continue
            if (isinstance(c, Distance) and not any({c.i, c.j} <= b for b in body_sets)
                    and c.label.split(" ")[0] not in RIGID_BODY_LABELS and c.label != "watts crank"):
                L0 = float(np.linalg.norm(P[c.j] - P[c.i]))
                name = _snake(c.label)
                while any(e.name == name for e in els):
                    name += "_2"
                parts: list[tuple[str, float]] = []
                lk = spec.links.get(name, spec.links.get("*", spec.link_default))
                if lk is not None:
                    r = lk.rate(L0) if hasattr(lk, "rate") else float(lk)
                    if math.isfinite(r):
                        parts.append((f"{name} link axial", 1.0 / r))
                if spec.rod_end_of(name) is not None:
                    cr = 1.0 / spec.rod_end_of(name).radial_N_per_mm
                    parts += [(f"{name} rod end {c.i}", cr), (f"{name} rod end {c.j}", cr)]
                cc = sum(v for _, v in parts)
                if cc > 0:
                    els.append(Element(name, "member", c.i, c.j, cc, L0, parts=parts))
                    continue
                self.rigid_links.append(name)
            rows.append(c)
        params = dict(p)
        for c in rows:
            if isinstance(c, Distance) and c.length_param.startswith("__leg:"):
                params[c.length_param] = float(np.linalg.norm(P[c.j] - P[c.i]))
        self.scalars = list(S.scalars)
        for s in self.scalars:
            k = springs.get(s)
            if s in springs and k == 0.0:
                continue                              # rate 0: no spring (a free coordinate)
            if s in springs and k is not None and math.isfinite(k) and k > 0:
                els.append(Element(f"spring {s}", "scalar", s, c=1.0 / k, L0=float(X.sc(s))))
            elif s in springs:
                rows.append(_Lock(s, float(X.sc(s)), f"spring {s} locked (no rate)"))
            elif s in ("rack", "steer"):                # a steered axle's drag-link slider as the rack
                if math.isfinite(spec.rack_N_per_mm):
                    els.append(Element("rack support", "scalar", s, c=1.0 / spec.rack_N_per_mm, L0=float(X.sc(s))))
                else:
                    rows.append(_Lock(s, float(X.sc(s)), "rack locked"))
        for key, K in self.K_node.items():
            els.append(Element(f"bracket {key}", "node", key, "", K=K, anchor=P[key].copy()))
        for M, Ma in bj.items():                      # a node spring between two moving points (anchor None)
            els.append(Element(f"ball joint {M}", "node", Ma, M, K=bj_K[M]))
        for w in hold:
            rows.append(_Hold(w, float(P[w][2]), f"hold {w} z"))
        self.elements = els
        points = list(S.points) + sorted(promoted) + list(bj.values())
        fixed = {k: v for k, v in S.fixed.items() if k not in promoted}
        self.R = ConstraintSystem(points, self.scalars, fixed, rows, params, [], upright_keys=S.upright_keys)
        self.p = params
        self.n = self.R.n
        self.x0 = self.R.pack({**{k: P[k] for k in points}, **{s: float(X.sc(s)) for s in self.scalars}})
        self.idx = {k: self.R.index(k).start for k in points}
        self.sidx = {s: self.R.index(s) for s in self.scalars}
        for w in self.wheels:
            if any(b not in self.idx for b in w.base):
                raise ValueError(f"wheel {w.name}: Form B base {w.base} must be moving points")

    # ------------------------------------------------------------------ geometry helpers
    def pos(self, x: Arr, nd: str) -> Arr:
        if nd in self.idx:
            return x[self.idx[nd]:self.idx[nd] + 3]
        return self.P0[nd]

    def _point(self, x: Arr, w: Wheel, alpha: Arr) -> Arr:
        ri, rj, rk = (self.pos(x, n) for n in w.base)
        a, b = rj - ri, rk - ri
        return ri + alpha[0] * a + alpha[1] * b + alpha[2] * np.cross(a, b)

    def _grad(self, x: Arr, w: Wheel, alpha: Arr) -> dict[str, Arr]:
        ri, rj, rk = (self.pos(x, n) for n in w.base)
        a, b = rj - ri, rk - ri
        Jj = alpha[0] * np.eye(3) - alpha[2] * _skew(b)
        Jk = alpha[1] * np.eye(3) + alpha[2] * _skew(a)
        return {w.base[0]: np.eye(3) - Jj - Jk, w.base[1]: Jj, w.base[2]: Jk}

    def _alpha(self, w: Wheel, X: Arr) -> Arr:
        return FormB.coefficients(X, *(self.P0[n] for n in w.base))[0]

    # ------------------------------------------------------------------ loads
    def load_vector(self, forces: Sequence[tuple[Wheel, Arr, Arr]]) -> Arr:
        """Generalised force of fixed-direction forces [(wheel, point, f)] on carrier material points."""
        F = np.zeros(self.n)
        for w, X, f in forces:
            al = self._alpha(w, np.asarray(X, float))
            for nd, B in self._grad(self.x0, w, al).items():
                F[self.idx[nd]:self.idx[nd] + 3] += B.T @ np.asarray(f, float)
        return F

    def wrench_forces(self, w: Wheel, model: Any, q: Arr, load: PatchLoad, reaction: TorqueReaction,
                      h: float = 100.0) -> list[tuple[Wheel, Arr, Arr]]:
        """The tyre wrench of wheel ``w`` as forces on its carrier (``structure.upright_wrench`` semantics)."""
        from suspkin.forces.generic import _Shim
        if model is not None:
            uw = upright_wrench(_Shim(model, q), load, reaction)     # type: ignore[arg-type]
            Pp, F, Mu, C, Fb = uw.point, uw.force, uw.moment, uw.wheel_centre, uw.body_force
        else:
            C, a, Pp = w.wc0, w.a0, w.patch0
            F = np.asarray(load.force, float)
            Mo = np.asarray(load.moment, float)
            d = Pp - C
            tau_free = float(a @ np.cross(d, (F[0] - load.fx_brake - load.fx_drive) * EX))
            tau_in = ((float(a @ np.cross(d, load.fx_brake * EX)) if reaction.brake == "inboard" else 0.0) +
                      (float(a @ np.cross(d, load.fx_drive * EX)) if reaction.drive == "inboard" else 0.0))
            Mu = Mo - (tau_free + tau_in) * a
            Fb = np.asarray(load.body_force, float)
        out = [(w, Pp, F)]
        if np.any(Fb):
            out.append((w, C, Fb))
        for u, _, f in _couples(np.asarray(Mu, float), h):
            out.append((w, C + h * u, f))
        return out

    # ------------------------------------------------------------------ energy
    def _member(self, x: Arr, e: Element) -> tuple[float, Arr]:
        d = self.pos(x, e.j) - self.pos(x, e.i)
        ell = float(np.linalg.norm(d))
        return ell, d / ell

    def hessian0(self) -> Arr:
        H = np.zeros((self.n, self.n))
        for e in self.elements:
            if e.kind == "member":
                _, u = self._member(self.x0, e)
                a = np.zeros(self.n)
                if e.j in self.idx:
                    a[self.idx[e.j]:self.idx[e.j] + 3] = u
                if e.i in self.idx:
                    a[self.idx[e.i]:self.idx[e.i] + 3] = -u
                H += np.outer(a, a) / e.c
            elif e.kind == "node":
                ii = self.idx[e.i]
                H[ii:ii + 3, ii:ii + 3] += e.K
                if e.anchor is None:                  # between two moving points: Δ = r_i − r_j
                    jj = self.idx[e.j]
                    H[jj:jj + 3, jj:jj + 3] += e.K
                    H[ii:ii + 3, jj:jj + 3] -= e.K
                    H[jj:jj + 3, ii:ii + 3] -= e.K
            else:
                r = self.sidx[e.i]
                H[r, r] += 1.0 / e.c
        return H

    def constraint_jacobian(self) -> Arr:
        D = self.R.row_scale(self.p)
        return D[:, None] * self.R.jacobian(self.x0, self.p)

    def solve_F(self, F: Arr) -> tuple[Arr, Status, float]:
        """Null-space solve of the linear KKT system about the unloaded pose (as ``CompliantCorner``)."""
        H = self.hessian0()
        G = self.constraint_jacobian()
        if G.shape[0]:
            _, s, Vt = np.linalg.svd(G)
            rank = int(np.sum(s > 1e-10 * s[0]))
            N = Vt[rank:].T
        else:
            rank, N = 0, np.eye(self.n)
        Kr = N.T @ H @ N
        try:
            y = np.linalg.solve(Kr, N.T @ F)
        except np.linalg.LinAlgError:
            return np.zeros(self.n), Status.SINGULAR_JACOBIAN, math.inf
        dx = N @ y
        res = float(np.linalg.norm(N.T @ (H @ dx - F)) / max(1.0, float(np.linalg.norm(N.T @ F))))
        cond = np.linalg.cond(Kr) if Kr.size else 1.0
        if not math.isfinite(cond) or cond > 1e15:
            return dx, Status.SINGULAR_JACOBIAN, res
        st = Status.OK if res < 1e-8 and rank == G.shape[0] else (Status.ACCURACY_LOST if res >= 1e-8 else
                                                                    Status.REDUNDANT_CONSTRAINTS)
        return dx, st, res

    def element_forces(self, dx: Arr) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for e in self.elements:
            if e.kind == "member":
                _, u = self._member(self.x0, e)
                dj = dx[self.idx[e.j]:self.idx[e.j] + 3] if e.j in self.idx else np.zeros(3)
                di = dx[self.idx[e.i]:self.idx[e.i] + 3] if e.i in self.idx else np.zeros(3)
                out[e.name] = float(u @ (dj - di)) / e.c
            elif e.kind == "node":
                d = dx[self.idx[e.i]:self.idx[e.i] + 3]
                if e.anchor is None:
                    d = d - dx[self.idx[e.j]:self.idx[e.j] + 3]
                out[e.name] = e.K @ d
            else:
                out[e.name] = float(dx[self.sidx[e.i]]) / e.c
        return out

    def wheel_deflection(self, w: Wheel, dx: Arr, st: Status, res: float, forces: dict[str, Any]) -> Deflection:
        """Twist of wheel ``w``'s carrier about its wheel centre (least squares on its moving points), Δtoe, Δcamber
        (left template, or the physical right-wheel sign through the s01 mirror)."""
        pts = [k for k in w.carrier if k in self.idx]
        A = np.zeros((3 * len(pts), 6))
        b = np.zeros(3 * len(pts))
        for k, n in enumerate(pts):
            A[3 * k:3 * k + 3, :3] = np.eye(3)
            A[3 * k:3 * k + 3, 3:] = -_skew(self.P0[n] - w.wc0)
            b[3 * k:3 * k + 3] = dx[self.idx[n]:self.idx[n] + 3]
        t, *_ = np.linalg.lstsq(A, b, rcond=None)
        a1 = w.a0 + np.cross(t[3:], w.a0)
        a1 = a1 / np.linalg.norm(a1)
        Mm = np.diag([1.0, w.sign, 1.0])                 # the right wheel through the s01 mirror
        dtoe = math.degrees(toe_left(Mm @ a1) - toe_left(Mm @ w.a0))
        dcam = math.degrees(camber(Mm @ a1) - camber(Mm @ w.a0))
        dP = t[:3] + np.cross(t[3:], w.patch0 - w.wc0)
        return Deflection(st, "linear", t, screw_from_twist(t, w.wc0), dtoe, dcam, t[:3], dP, forces, 1, res,
                          self.x0 + dx)


def _corner_wheel(model: Any, q: Arr) -> Wheel:
    from suspkin.outputs.wheel import spin_axis
    from suspkin.topology.base import best_basis
    S = model.system
    X = S.state(q)
    P = S.all_points(q)
    carrier = tuple(k for k in model.upright_keys if k in S.points)
    base, _ = best_basis(P, list(carrier))
    a = spin_axis(model, X)
    wc = np.asarray(X.pt("WC"), float)
    Pp, _, _ = contact_point_disc(wc, a, model.loaded_radius)
    return Wheel("corner", base, "WC", "SP", carrier, wc, a, Pp, model.loaded_radius)


class GenericCompliantCorner:
    """A compliant corner of any non-double-wishbone corner topology at one solved pose (module docstring), with the
    interface of ``CompliantCorner`` (``solve_linear``, ``contributions``, ``elements``, ``unit_moment_load``,
    ``toe_conjugate_moment``), so ``compliance.study`` and ``cartesian_compliance`` run unchanged."""

    def __init__(self, model: Any, q: ArrayLike, spec: CompliantSpec, hold: str | None = "wheel_centre_z",
                 spring_rate: float | None = None) -> None:
        self.model, self.spec, self.hold = model, spec, hold
        self.q_kin = np.asarray(q, float)
        k = spring_rate if spring_rate is not None else spec.spring_N_per_mm
        self.k_spring = float(k) if k is not None else math.inf
        S = model.system
        self.wheel = _corner_wheel(model, self.q_kin)
        bodies = {"carrier": self.wheel.carrier}
        springs = {"s_d": self.k_spring} if "s_d" in S.scalars else {}
        p = dict(model.p0)
        self.E = ElasticStructure(S, self.q_kin, p, spec, bodies, springs, [self.wheel],
                                  ["WC"] if hold == "wheel_centre_z" else [])
        self.elements = self.E.elements
        self.wc0, self.a0, self.patch0 = self.wheel.wc0, self.wheel.a0, self.wheel.patch0

    def solve_linear(self, load: PatchLoad, reaction: TorqueReaction | None = None,
                     point_forces: Sequence[tuple[str, ArrayLike]] = ()) -> Deflection:
        """Linearised equilibrium under the tyre wrench (left template), as ``CompliantCorner.solve_linear``."""
        fs = self.E.wrench_forces(self.wheel, self.model, self.q_kin, load, reaction or TorqueReaction())
        F = self.E.load_vector(fs)
        for nd, f in point_forces:
            if nd in self.E.idx:
                F[self.E.idx[nd]:self.E.idx[nd] + 3] += np.asarray(f, float)
        return self._solve_F(F)

    def _solve_F(self, F: Arr) -> Deflection:
        dx, st, res = self.E.solve_F(F)
        return self.E.wheel_deflection(self.wheel, dx, st, res, self.E.element_forces(dx))

    def unit_moment_load(self, m: ArrayLike) -> PatchLoad:
        return PatchLoad((0.0, 0.0, 0.0), tuple(np.asarray(m, float)), 0.0, 0.0, (0.0, 0.0, 0.0))

    def toe_conjugate_moment(self, which: str = "toe") -> Arr:
        a = self.a0
        f = toe_left if which == "toe" else camber
        grad = np.zeros(3)
        for k in range(3):
            h = 1e-7
            ap, am = a + h * np.eye(3)[k], a - h * np.eye(3)[k]
            grad[k] = (f(ap / np.linalg.norm(ap)) - f(am / np.linalg.norm(am))) / (2 * h)
        return np.cross(a, grad)

    def contributions(self, load: PatchLoad, which: str = "toe", reaction: TorqueReaction | None = None
                      ) -> dict[str, float]:
        """Maxwell-Mohr shares of every element (and member part) in Δtoe or Δcamber (deg), summing to the linear
        response (as ``CompliantCorner.contributions``)."""
        dq = self.solve_linear(load, reaction)
        m = self.toe_conjugate_moment(which)
        F = self.E.load_vector([(self.wheel, self.wc0 + 100.0 * u, f) for u, _, f in _couples(m)])
        dg = self._solve_F(F)
        out: dict[str, float] = {}
        for e in self.elements:
            fq, fg = dq.forces[e.name], dg.forces[e.name]
            if e.kind == "member":
                for nm, c in e.parts:
                    out[nm] = math.degrees(fq * fg * c)
            elif e.kind == "node":
                out[e.name] = math.degrees(float(np.asarray(fq) @ np.linalg.solve(e.K, np.asarray(fg))))
            else:
                out[e.name] = math.degrees(fq * fg * e.c)
        return out


class AxleCompliance:
    """A compliant solid axle or twist beam at one solved pose (``topology.axle.AxleModel``, the same assembly):
    both wheels on their carrier body (the axle, or the two halves), the axle springs with their rates (NaN: locked),
    the wheel-centre heights held (K&C rig) unless ``hold`` is None. ``solve_linear({'left': PatchLoad, 'right':
    PatchLoad})`` gives a ``Deflection`` per wheel (the right wheel's toe and camber in their physical sign)."""

    def __init__(self, model: Any, q: ArrayLike, spec: CompliantSpec, rates: Mapping[str, float] | None = None,
                 hold: str | None = "wheel_centre_z", hold_points: Sequence[str] | None = None) -> None:
        from suspkin.topology.base import best_basis
        self.model, self.spec = model, spec
        self.q_kin = np.asarray(q, float)
        S = model.system
        X = S.state(self.q_kin)
        P = S.all_points(self.q_kin)
        rates = dict(rates or {})
        self.wheels: dict[str, Wheel] = {}
        from suspkin.topology.axle import wheel_body
        for side, s, sg in (("left", "L", 1.0), ("right", "R", -1.0)):
            body = wheel_body(model, s)
            carrier = tuple(k for k in body if k in S.points)
            base, _ = best_basis(P, list(carrier))
            C = np.asarray(X.pt(f"WC_{s}"), float)
            a = X.pt(f"SP_{s}") - C
            a = a / np.linalg.norm(a)
            a = a if a[1] * sg >= 0 else -a
            Pp, _, _ = contact_point_disc(C, a, model.loaded_radius)
            self.wheels[side] = Wheel(side, base, f"WC_{s}", f"SP_{s}", carrier, C, a, Pp, model.loaded_radius, sg)
        springs = {sc: float(rates.get(name, math.nan)) for name, sc in model.springs.items()}
        hold_pts = list(hold_points) if hold_points is not None else (["WC_L", "WC_R"] if hold == "wheel_centre_z"
                                                                         else [])
        self.E = ElasticStructure(S, self.q_kin, dict(model.p0), spec, model.bodies, springs,
                                  list(self.wheels.values()), hold_pts)
        self.elements = self.E.elements

    def solve_linear(self, loads: Mapping[str, PatchLoad], reaction: TorqueReaction | None = None
                     ) -> dict[str, Deflection]:
        fs = []
        for side, ld in loads.items():
            fs += self.E.wrench_forces(self.wheels[side], None, self.q_kin, ld, reaction or TorqueReaction())
        return self._solve_F(self.E.load_vector(fs))

    def _solve_F(self, F: Arr) -> dict[str, Deflection]:
        dx, st, res = self.E.solve_F(F)
        forces = self.E.element_forces(dx)
        return {side: self.E.wheel_deflection(w, dx, st, res, forces) for side, w in self.wheels.items()}

    def toe_conjugate_moment(self, side: str, which: str = "toe") -> Arr:
        """The moment on wheel ``side``'s carrier work-conjugate to its Δtoe (or Δcamber) in rad (physical sign)."""
        w = self.wheels[side]
        Mm = np.diag([1.0, w.sign, 1.0])
        f = toe_left if which == "toe" else camber
        grad = np.zeros(3)
        for k in range(3):
            h = 1e-7
            ap, am = w.a0 + h * np.eye(3)[k], w.a0 - h * np.eye(3)[k]
            grad[k] = (f(Mm @ (ap / np.linalg.norm(ap))) - f(Mm @ (am / np.linalg.norm(am)))) / (2 * h)
        return np.cross(w.a0, grad)

    def contributions(self, loads: Mapping[str, PatchLoad], side: str = "left", which: str = "toe",
                      reaction: TorqueReaction | None = None) -> dict[str, float]:
        """Maxwell-Mohr shares of every element in wheel ``side``'s Δtoe (or Δcamber), deg; they add up to it."""
        dq = self.solve_linear(loads, reaction)[side]
        w = self.wheels[side]
        F = self.E.load_vector([(w, w.wc0 + 100.0 * u, f) for u, _, f in _couples(self.toe_conjugate_moment(side,
                                                                                                           which))])
        dg = self._solve_F(F)[side]
        out: dict[str, float] = {}
        for e in self.elements:
            fq, fg = dq.forces[e.name], dg.forces[e.name]
            if e.kind == "member":
                for nm, c in e.parts:
                    out[nm] = math.degrees(fq * fg * c)
            elif e.kind == "node":
                out[e.name] = math.degrees(float(np.asarray(fq) @ np.linalg.solve(e.K, np.asarray(fg))))
            else:
                out[e.name] = math.degrees(fq * fg * e.c)
        return out

    def cartesian_compliance(self, side: str = "left") -> Arr:
        """6 × 6 compliance of wheel ``side`` at its wheel centre (unit forces, then unit moments, on that wheel)."""
        C = np.zeros((6, 6))
        for k in range(6):
            ld = (PatchLoad((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0, tuple(np.eye(3)[k])) if k < 3 else
                  PatchLoad((0.0, 0.0, 0.0), tuple(np.eye(3)[k - 3]), 0.0, 0.0, (0.0, 0.0, 0.0)))
            C[:, k] = self.solve_linear({side: ld})[side].twist
        return C


def compliant_corner(model: Any, q: ArrayLike, spec: CompliantSpec, hold: str | None = "wheel_centre_z",
                     spring_rate: float | None = None) -> Any:
    """The compliant corner of any topology: the double wishbone's s09 structure (``CompliantCorner``, unchanged),
    the generic assembly (``GenericCompliantCorner``) for every other corner topology."""
    if getattr(model, "topology_name", "double_wishbone") == "double_wishbone":
        from suspkin.compliance.corner import CompliantCorner
        return CompliantCorner(model, q, spec, hold=hold, spring_rate=spring_rate)
    return GenericCompliantCorner(model, q, spec, hold=hold, spring_rate=spring_rate)


__all__ = ["AxleCompliance", "ElasticStructure", "GenericCompliantCorner", "Wheel", "compliant_corner"]
