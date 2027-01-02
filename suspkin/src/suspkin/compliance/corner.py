"""Quasi-static equilibrium of a compliant corner under a contact-patch wrench: linearised (Cartesian compliance,
Knapczyk's twist and screw of the deflection) and nonlinear (Newton on the equilibrium of the springs and the rigid
constraints) (s09 "Compliance and elastokinematics", "Statics and equilibrium" route 1; Knapczyk & Maniowski 2006).

Model. The forces module's 0-DOF structure at a solved pose (``forces.build_structure``: truss wishbones, rigid upright
triangle, rocker truss, tie rod / toe link, push/pullrod, spring, rack lock) is made elastic:

* every two-force member is an axial spring, 1/k = 1/(EA/L) + its end compliances along the link (rod ends, the legs'
  inboard spherical bearings with their bore along the mount axis); the main spring with its rate;
* each chassis pickup with a finite bracket (and bush) stiffness becomes a node on a 3 × 3 spring to the chassis;
* the ball joints LBJ, UBJ (if compliant) split into an arm node and an upright node joined by a 3 × 3 spring;
* the rack lock becomes a spring along the rack (rack-steered axles); the upright, rocker and arm-bracket bars stay
  rigid unless given a stiffness (extension point).

The remaining rigid rows (the upright's Form B rows, the rack guide, rigid bars) are constraints. A K&C-rig hold row
keeps the wheel-centre height (``hold='wheel_centre_z'``, default) so the compliance is the elastic one at a fixed
bump; ``hold=None`` leaves the spring to carry the vertical load along the kinematic path.

Equilibrium: stationary total potential Π(x) = Σ ½ k (ℓ − ℓ₀)² + Σ ½ Δᵀ K Δ − Σ fᵀ r_P(x) subject to Φ(x) = 0, with
fixed-direction forces f at upright material points (patch, wheel centre, couples for the moment; the forces
module's load path and sign rules: ``forces.structure.upright_wrench``, free-rolling and brake / drive reactions).
Linear: [H Gᵀ; G 0][δx; μ] = [F; 0] at the unloaded pose (no preload, so H = Σ k a aᵀ + K). Nonlinear: Newton on the
KKT residual with a forward-difference Jacobian and load stepping; the residual is checked after every solve (s12).
Outputs are on the left template (s09 sign rules: Δcamber = −e_x, Δtoe = −e_z for small rotations; computed exactly
from the rotated spin axis with the s02 definitions).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.compliance.model import CompliantSpec
from suspkin.compliance.screw import Screw, screw_from_twist
from suspkin.forces.structure import (ARM_POINTS, EX, EY, EZ, PatchLoad, Structure, TorqueReaction, build_structure,
                                      upright_wrench)
from suspkin.model.corner import CornerModel
from suspkin.outputs.wheel import camber, contact_point_disc, spin_axis, toe_left
from suspkin.solver.constraints import FormB
from suspkin.status import Status

Arr = NDArray[np.float64]
UPRIGHT = ("LBJ", "UBJ", "TRO")


@dataclass
class Element:
    """One elastic element: a member ('member', ends i, j), a node spring ('node', nodes i and j or a chassis point)
    or the rack ('rack'). ``parts`` [(name, compliance)] split a member's series compliance (mm/N); ``K`` for a node
    spring (N/mm)."""

    name: str
    kind: str
    i: str = ""
    j: str = ""
    c: float = 0.0
    L0: float = 0.0
    K: Arr | None = None
    parts: list[tuple[str, float]] = field(default_factory=list)
    anchor: Arr | None = None          # fixed chassis position for a chassis node spring


class CompliantCorner:
    """The elastic corner at one solved kinematic pose (module docstring). ``hold`` is 'wheel_centre_z' or None."""

    def __init__(self, model: CornerModel, q: ArrayLike, spec: CompliantSpec, hold: str | None = "wheel_centre_z",
                 spring_rate: float | None = None) -> None:
        self.model, self.spec, self.hold = model, spec, hold
        self.q_kin = np.asarray(q, float)
        S = build_structure(model, self.q_kin)
        self.S: Structure = S
        sysS = S.system
        P = {k: np.asarray(v, float) for k, v in sysS.all_points(S.q).items()}
        self.P0 = P
        top = model.hardpoints.topology
        # ---- nodes
        nodes: list[str] = list(sysS.points)
        self.split_bj = spec.ball_joint is not None
        if self.split_bj:
            nodes += ["LBJ@arm", "UBJ@arm"]
        chassis = []
        for key in sysS.fixed:
            K = spec.bracket(key)
            if np.all(np.isfinite(K)):
                chassis.append(key)
                nodes.append(f"c:{key}")
        self.nodes, self.chassis = nodes, chassis
        self.scalars = list(sysS.scalars)
        self.n = 3 * len(nodes) + len(self.scalars)
        self.idx = {nd: 3 * k for k, nd in enumerate(nodes)}
        self.sidx = {s: 3 * len(nodes) + k for k, s in enumerate(self.scalars)}
        x0 = np.zeros(self.n)
        st = sysS.state(S.q)
        for nd in nodes:
            base = nd.split("@")[0].replace("c:", "")
            x0[self.idx[nd]:self.idx[nd] + 3] = P[base]
        for s in self.scalars:
            x0[self.sidx[s]] = st.sc(s)
        self.x0 = x0
        # ---- elements
        els: list[Element] = []
        rigid_members: list[tuple[str, str, float]] = []
        k_spring = spring_rate if spring_rate is not None else spec.spring_N_per_mm
        self.k_spring = float(k_spring) if k_spring is not None else math.inf     # rigid when no rate is known
        for mb in S.members:
            i, j = self._end(mb.i, mb.body), self._end(mb.j, mb.body)
            L0 = float(np.linalg.norm(P[mb.j] - P[mb.i]))
            u = (P[mb.j] - P[mb.i]) / L0
            parts: list[tuple[str, float]] = []
            if mb.kind == "two_force" and mb.name == "spring_damper":
                parts = [("spring", 1.0 / self.k_spring if math.isfinite(self.k_spring) else 0.0)]
            elif mb.kind == "two_force":
                lk = spec.links.get(mb.name, spec.links.get("*", spec.link_default))
                if lk is not None:
                    r = lk.rate(L0) if hasattr(lk, "rate") else float(lk)
                    parts.append((f"{mb.name} link axial", 1.0 / r if math.isfinite(r) else 0.0))
                if mb.body in ARM_POINTS:                        # wishbone leg: inboard bearing, bore along the axis
                    ib = spec.inboard_bearing_of(mb.name)
                    if ib is not None:
                        fr, rr, _ = ARM_POINTS[mb.body]
                        bore = P[rr] - P[fr]
                        parts.append((f"{mb.name} inboard bearing", float(u @ ib.compliance(bore) @ u)))
                elif spec.rod_end_of(mb.name) is not None:       # rod ends at both ends, loaded radially
                    cr = 1.0 / spec.rod_end_of(mb.name).radial_N_per_mm
                    parts += [(f"{mb.name} rod end {mb.i}", cr), (f"{mb.name} rod end {mb.j}", cr)]
            elif mb.kind == "rocker":
                parts = [(f"{mb.name} rocker bar", 1.0 / spec.rocker_N_per_mm if math.isfinite(spec.rocker_N_per_mm)
                          else 0.0)]
            elif mb.kind == "bracket":
                parts = [(f"{mb.name} arm bracket bar", 1.0 / spec.arm_brackets_N_per_mm
                          if math.isfinite(spec.arm_brackets_N_per_mm) else 0.0)]
            elif mb.kind == "body":
                parts = [(f"{mb.name} upright bar", 1.0 / spec.upright_N_per_mm if math.isfinite(spec.upright_N_per_mm)
                          else 0.0)]
            c = sum(p[1] for p in parts)
            if c > 0:
                els.append(Element(mb.name, "member", i, j, c, L0, parts=[p for p in parts if p[1] > 0]))
            else:
                rigid_members.append((i, j, L0))
        if self.split_bj:
            bore = P["UBJ"] - P["LBJ"]
            Kbj = np.linalg.inv(spec.ball_joint.compliance(bore))
            for bj in ("LBJ", "UBJ"):
                els.append(Element(f"ball joint {bj}", "node", f"{bj}@arm", bj, K=Kbj))
        for key in chassis:
            els.append(Element(f"bracket {key}", "node", f"c:{key}", "", K=spec.bracket(key), anchor=P[key].copy()))
        self.rack_compliant = "rack" in self.scalars and math.isfinite(spec.rack_N_per_mm)
        if self.rack_compliant:
            els.append(Element("rack support", "rack", c=1.0 / spec.rack_N_per_mm, L0=float(x0[self.sidx["rack"]])))
        self.elements, self.rigid_members = els, rigid_members
        # ---- rigid structure rows (not members; the rack lock only when rigid)
        member_names = {mb.name for mb in S.members}
        rows: list[int] = []
        for nm, (r0, r1) in S.rows.items():
            if nm in member_names or (nm == "rack_lock" and self.rack_compliant):
                continue
            rows += list(range(r0, r1))
        self.struct_rows = rows
        # upright material points
        X = model.system.state(self.q_kin)
        self.wc0 = X.pt("WC").copy()
        self.a0 = spin_axis(model, X)
        Pp, _, _ = contact_point_disc(self.wc0, self.a0, model.loaded_radius)
        self.patch0 = Pp
        self.alpha_wc = FormB.coefficients(self.wc0, P["LBJ"], P["UBJ"], P["TRO"])[0]
        self.top = top

    # ------------------------------------------------------------------ helpers
    def _end(self, p: str, body: str) -> str:
        """The node a member end attaches to: the arm side of a split ball joint, a compliant chassis node, or the
        structure point itself."""
        if self.split_bj and p in ("LBJ", "UBJ") and body in ARM_POINTS:
            return f"{p}@arm"
        if f"c:{p}" in self.idx:
            return f"c:{p}"
        return p

    def pos(self, x: Arr, nd: str) -> Arr:
        """Position of node ``nd`` (or a fixed chassis point) in the state ``x``."""
        if nd in self.idx:
            return x[self.idx[nd]:self.idx[nd] + 3]
        return self.P0[nd]

    def _struct_q(self, x: Arr) -> Arr:
        sysS = self.S.system
        vals: dict[str, Any] = {nd: self.pos(x, nd) for nd in sysS.points}
        for s in self.scalars:
            vals[s] = x[self.sidx[s]]
        return sysS.pack(vals)

    def _scatter(self, Jq: Arr) -> Arr:
        """Columns of a structure-q Jacobian placed into the x layout."""
        sysS = self.S.system
        out = np.zeros((Jq.shape[0], self.n))
        for nd in sysS.points:
            out[:, self.idx[nd]:self.idx[nd] + 3] = Jq[:, sysS.index(nd)]
        for s in self.scalars:
            out[:, self.sidx[s]] = Jq[:, sysS.index(s)]
        return out

    def _point_on_upright(self, x: Arr, alpha: Arr) -> Arr:
        ri, rj, rk = (self.pos(x, n) for n in UPRIGHT)
        a, b = rj - ri, rk - ri
        return ri + alpha[0] * a + alpha[1] * b + alpha[2] * np.cross(a, b)

    def _upright_grad(self, x: Arr, alpha: Arr) -> dict[str, Arr]:
        """∂r_X/∂r_n (3 × 3) for the upright material point with Form B coefficients α."""
        ri, rj, rk = (self.pos(x, n) for n in UPRIGHT)
        a, b = rj - ri, rk - ri
        Jj = alpha[0] * np.eye(3) - alpha[2] * _skew(b)
        Jk = alpha[1] * np.eye(3) + alpha[2] * _skew(a)
        return {"LBJ": np.eye(3) - Jj - Jk, "UBJ": Jj, "TRO": Jk}

    # ------------------------------------------------------------------ loads
    def load_points(self, load: PatchLoad, reaction: TorqueReaction | None = None,
                    h: float = 100.0) -> list[tuple[Arr, Arr]]:
        """The tyre wrench as fixed-direction forces at upright material points [(α, f)] (left template): the patch
        force at the disc point, the body force at the wheel centre, each moment component as a couple ±f at
        C ± h u (the forces module's ``generalised_force``)."""
        w = upright_wrench(self.S, load, reaction or TorqueReaction())
        P0 = self.P0
        out = []

        def add(X: Arr, f: Arr) -> None:
            al = FormB.coefficients(X, P0["LBJ"], P0["UBJ"], P0["TRO"])[0]
            out.append((al, np.asarray(f, float)))
        add(w.point, w.force)
        if np.any(w.body_force):
            add(w.wheel_centre, w.body_force)
        for k in range(3):
            mk = float(w.moment[k])
            if mk == 0.0:
                continue
            e, u = np.eye(3)[k], np.eye(3)[(k + 1) % 3]
            f = mk / (2.0 * h) * np.cross(e, u)
            add(w.wheel_centre + h * u, f)
            add(w.wheel_centre - h * u, -f)
        return out

    def _load_vector(self, x: Arr, pts: Sequence[tuple[Arr, Arr]]) -> Arr:
        F = np.zeros(self.n)
        for al, f in pts:
            for nd, B in self._upright_grad(x, al).items():
                F[self.idx[nd]:self.idx[nd] + 3] += B.T @ f
        return F

    # ------------------------------------------------------------------ energy, constraints
    def _member_geom(self, x: Arr, e: Element) -> tuple[float, Arr]:
        d = self.pos(x, e.j) - self.pos(x, e.i)
        ell = float(np.linalg.norm(d))
        return ell, d / ell

    def gradient(self, x: Arr) -> Arr:
        """∇ of the elastic energy (N; N·mm per unit of a scalar)."""
        g = np.zeros(self.n)
        for e in self.elements:
            if e.kind == "member":
                ell, u = self._member_geom(x, e)
                N = (ell - e.L0) / e.c
                if e.j in self.idx:
                    g[self.idx[e.j]:self.idx[e.j] + 3] += N * u
                if e.i in self.idx:
                    g[self.idx[e.i]:self.idx[e.i] + 3] -= N * u
            elif e.kind == "node":
                if e.anchor is not None:
                    D = self.pos(x, e.i) - e.anchor
                    g[self.idx[e.i]:self.idx[e.i] + 3] += e.K @ D
                else:
                    D = (self.pos(x, e.i) - self.pos(x, e.j)) - (self.pos(self.x0, e.i) - self.pos(self.x0, e.j))
                    f = e.K @ D
                    g[self.idx[e.i]:self.idx[e.i] + 3] += f
                    g[self.idx[e.j]:self.idx[e.j] + 3] -= f
            else:
                g[self.sidx["rack"]] += (x[self.sidx["rack"]] - e.L0) / e.c
        return g

    def hessian0(self) -> Arr:
        """Elastic Hessian at the unloaded pose (no preload): Σ (1/c) a aᵀ + node springs + rack."""
        H = np.zeros((self.n, self.n))
        x = self.x0
        for e in self.elements:
            if e.kind == "member":
                _, u = self._member_geom(x, e)
                a = np.zeros(self.n)
                if e.j in self.idx:
                    a[self.idx[e.j]:self.idx[e.j] + 3] = u
                if e.i in self.idx:
                    a[self.idx[e.i]:self.idx[e.i] + 3] = -u
                H += np.outer(a, a) / e.c
            elif e.kind == "node":
                ii = self.idx[e.i]
                H[ii:ii + 3, ii:ii + 3] += e.K
                if e.anchor is None:
                    jj = self.idx[e.j]
                    H[jj:jj + 3, jj:jj + 3] += e.K
                    H[ii:ii + 3, jj:jj + 3] -= e.K
                    H[jj:jj + 3, ii:ii + 3] -= e.K
            else:
                r = self.sidx["rack"]
                H[r, r] += 1.0 / e.c
        return H

    def constraints(self, x: Arr) -> tuple[Arr, Arr]:
        """Rigid rows Φ(x) and their Jacobian G (structure rows, rigid members, the hold row)."""
        sysS, S = self.S.system, self.S
        qs = self._struct_q(x)
        D = sysS.row_scale(S.p)
        r_all = D * sysS.residual(qs, S.p)
        J_all = D[:, None] * sysS.jacobian(qs, S.p)
        phi = [r_all[self.struct_rows]]
        G = [self._scatter(J_all[self.struct_rows])]
        for i, j, L0 in self.rigid_members:
            d = self.pos(x, j) - self.pos(x, i)
            ell = float(np.linalg.norm(d))
            row = np.zeros(self.n)
            if j in self.idx:
                row[self.idx[j]:self.idx[j] + 3] = d / ell
            if i in self.idx:
                row[self.idx[i]:self.idx[i] + 3] = -d / ell
            phi.append(np.array([ell - L0]))
            G.append(row[None, :])
        if self.hold == "wheel_centre_z":
            wc = self._point_on_upright(x, self.alpha_wc)
            row = np.zeros(self.n)
            for nd, B in self._upright_grad(x, self.alpha_wc).items():
                row[self.idx[nd]:self.idx[nd] + 3] = EZ @ B
            phi.append(np.array([wc[2] - self.wc0[2]]))
            G.append(row[None, :])
        return np.concatenate(phi), np.vstack(G)

    # ------------------------------------------------------------------ solves
    def node_forces(self, point_forces: Sequence[tuple[str, ArrayLike]]) -> Arr:
        """Generalised force of fixed-direction forces on nodes [(node, f)] (e.g. a spring preload pair on RD and the
        chassis node c:DC); a node that is a rigid chassis point takes nothing."""
        F = np.zeros(self.n)
        for nd, f in point_forces:
            if nd in self.idx:
                F[self.idx[nd]:self.idx[nd] + 3] += np.asarray(f, float)
        return F

    def solve_linear(self, load: PatchLoad, reaction: TorqueReaction | None = None,
                     point_forces: Sequence[tuple[str, ArrayLike]] = ()) -> "Deflection":
        """Linearised equilibrium about the unloaded pose (Knapczyk's Cartesian-stiffness level, s09);
        ``point_forces`` add fixed-direction node forces."""
        pts = self.load_points(load, reaction)
        F = self._load_vector(self.x0, pts) + self.node_forces(point_forces)
        return self._solve_linear_F(F, "linear")

    def _solve_linear_F(self, F: Arr, method: str) -> "Deflection":
        """Null-space solve of the linear KKT system: δx = N y with G N = 0 and (Nᵀ H N) y = Nᵀ F (robust when
        some stiffnesses are very large, the rigid limit)."""
        H = self.hessian0()
        _, G = self.constraints(self.x0)
        _, s, Vt = np.linalg.svd(G)
        rank = int(np.sum(s > 1e-10 * s[0]))
        N = Vt[rank:].T
        Kr = N.T @ H @ N
        y = np.linalg.solve(Kr, N.T @ F)
        dx = N @ y
        r = H @ dx - F
        res = float(np.linalg.norm(N.T @ r) / max(1.0, float(np.linalg.norm(N.T @ F))))
        st = Status.OK if res < 1e-8 and rank == G.shape[0] else (Status.ACCURACY_LOST if res >= 1e-8 else
                                                                    Status.REDUNDANT_CONSTRAINTS)
        return self._deflection(self.x0 + dx, dx, st, method, 1, res)

    def solve_nonlinear(self, load: PatchLoad, reaction: TorqueReaction | None = None, steps: int = 4,
                        tol: float = 1e-9, max_iter: int = 30,
                        point_forces: Sequence[tuple[str, ArrayLike]] = ()) -> "Deflection":
        """Newton on the KKT residual [∇V − F(x) + Gᵀμ; Φ] with a forward-difference Jacobian, load stepped in
        ``steps`` increments; status per s12 (NOT_CONVERGED, residual check)."""
        pts = self.load_points(load, reaction)
        _, G0 = self.constraints(self.x0)
        m = G0.shape[0]
        z = np.r_[self.x0, np.zeros(m)]
        Fn = self.node_forces(point_forces)
        scale = max(1.0, max(float(np.linalg.norm(f)) for _, f in pts) if pts else 1.0,
                    max((float(np.linalg.norm(f)) for _, f in point_forces), default=0.0))
        it_total = 0

        def R(zz: Arr, lam: float) -> Arr:
            x, mu = zz[:self.n], zz[self.n:]
            phi, G = self.constraints(x)
            return np.r_[self.gradient(x) - lam * (self._load_vector(x, pts) + Fn) + G.T @ mu, phi]

        for k in range(1, steps + 1):
            lam = k / steps
            for it in range(max_iter):
                it_total += 1
                r = R(z, lam)
                if np.max(np.abs(r[:self.n])) <= tol * scale and np.max(np.abs(r[self.n:])) <= tol * 1e3 * 1e-3:
                    break
                Jm = np.empty((z.size, z.size))
                for c in range(z.size):
                    h = 1e-7 * max(1.0, abs(z[c]))
                    zc = z.copy()
                    zc[c] += h
                    Jm[:, c] = (R(zc, lam) - r) / h
                dz, *_ = np.linalg.lstsq(Jm, -r, rcond=1e-14)
                z = z + dz
                if np.max(np.abs(dz[:self.n])) < 1e-11 * max(1.0, float(np.max(np.abs(z[:self.n])))):
                    break                                # step at round-off (very stiff elements)
                if not np.all(np.isfinite(z)):
                    return self._deflection(self.x0, np.zeros(self.n), Status.NO_SOLUTION, "nonlinear", it_total,
                                            math.inf)
            else:
                r = R(z, lam)
                return self._deflection(z[:self.n], z[:self.n] - self.x0, Status.NOT_CONVERGED, "nonlinear", it_total,
                                        float(np.max(np.abs(r))))
        r = R(z, 1.0)
        res = float(np.max(np.abs(r[:self.n])) / scale)
        kmax = max([1.0 / e.c for e in self.elements if e.kind != "node" and e.c > 0] +
                   [float(np.abs(e.K).max()) for e in self.elements if e.kind == "node"] + [1.0])
        tol_f = max(1e-6, 1e-12 * kmax * float(np.max(np.abs(z[:self.n]))))   # force round-off of the stiffest element
        st = Status.OK if res < tol_f and np.max(np.abs(r[self.n:])) < 1e-6 else Status.ACCURACY_LOST
        return self._deflection(z[:self.n], z[:self.n] - self.x0, st, "nonlinear", it_total, res)

    # ------------------------------------------------------------------ results
    def _deflection(self, x: Arr, dx: Arr, st: Status, method: str, its: int, res: float) -> "Deflection":
        P0 = {n: self.pos(self.x0, n) for n in UPRIGHT}
        P1 = {n: self.pos(x, n) for n in UPRIGHT}
        if method == "linear":
            A = np.zeros((9, 6))
            b = np.zeros(9)
            for k, n in enumerate(UPRIGHT):
                r = P0[n] - self.wc0
                A[3 * k:3 * k + 3, :3] = np.eye(3)
                A[3 * k:3 * k + 3, 3:] = -_skew(r)
                b[3 * k:3 * k + 3] = dx[self.idx[n]:self.idx[n] + 3]
            t, *_ = np.linalg.lstsq(A, b, rcond=None)
            Rm = np.eye(3) + _skew(t[3:])
            a1 = self.a0 + np.cross(t[3:], self.a0)
            wc1 = self.wc0 + t[:3]
        else:
            Rm = _kabsch([P0[n] - P0["LBJ"] for n in UPRIGHT], [P1[n] - P1["LBJ"] for n in UPRIGHT])
            wc1 = self._point_on_upright(x, self.alpha_wc)
            a1 = Rm @ self.a0
            rv = _rotvec(Rm)
            t = np.r_[wc1 - self.wc0, rv]
        dtoe = math.degrees(toe_left(a1 / np.linalg.norm(a1)) - toe_left(self.a0))
        dcam = math.degrees(camber(a1 / np.linalg.norm(a1)) - camber(self.a0))
        dP = (t[:3] + np.cross(t[3:], self.patch0 - self.wc0)) if method == "linear" else \
            (wc1 + Rm @ (self.patch0 - self.wc0) - self.patch0)
        forces = self.element_forces(x, dx if method == "linear" else None)
        return Deflection(st, method, t, screw_from_twist(t, self.wc0), dtoe, dcam, wc1 - self.wc0, dP, forces, its,
                          res, x)

    def element_forces(self, x: Arr, dx: Arr | None = None) -> dict[str, Any]:
        """Element forces at the state x: members N (tension +, N), node springs K Δ (N, on the first node), rack (N).
        With ``dx`` (a linear solution) the member elongations are the linear a·δx, so the forces are exactly linear."""
        out: dict[str, Any] = {}
        for e in self.elements:
            if e.kind == "member":
                if dx is not None:
                    _, u = self._member_geom(self.x0, e)
                    dj = dx[self.idx[e.j]:self.idx[e.j] + 3] if e.j in self.idx else np.zeros(3)
                    di = dx[self.idx[e.i]:self.idx[e.i] + 3] if e.i in self.idx else np.zeros(3)
                    out[e.name] = float(u @ (dj - di)) / e.c
                else:
                    ell, _ = self._member_geom(x, e)
                    out[e.name] = (ell - e.L0) / e.c
            elif e.kind == "node":
                if e.anchor is not None:
                    out[e.name] = e.K @ (self.pos(x, e.i) - e.anchor)
                else:
                    D = (self.pos(x, e.i) - self.pos(x, e.j)) - (self.pos(self.x0, e.i) - self.pos(self.x0, e.j))
                    out[e.name] = e.K @ D
            else:
                out[e.name] = (x[self.sidx["rack"]] - e.L0) / e.c
        return out

    def unit_moment_load(self, m: ArrayLike) -> PatchLoad:
        """A pure moment ``m`` (N·mm) on the upright as a PatchLoad (no force, not removed as spin torque)."""
        return PatchLoad((0.0, 0.0, 0.0), tuple(np.asarray(m, float)), 0.0, 0.0, (0.0, 0.0, 0.0))

    def toe_conjugate_moment(self, which: str = "toe") -> Arr:
        """The moment vector m whose work-conjugate is Δtoe (or Δcamber) in rad: m = a × ∇_a toe (left template)."""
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
        """Share of each elastic element (and each part of a member's series compliance) in Δtoe (or Δcamber), deg,
        by the unit-load (Maxwell–Mohr) theorem: Δ = Σ_e f_e(Q)ᵀ C_e f_e(G), with G the load conjugate to the
        response. The shares add up to the linear response exactly (test)."""
        dq = self.solve_linear(load, reaction)
        m = self.toe_conjugate_moment(which)
        F = self._load_vector(self.x0, [(FormB.coefficients(self.wc0 + 100 * u, self.P0["LBJ"], self.P0["UBJ"],
                                                            self.P0["TRO"])[0], s * f)
                                        for u, s, f in _couples(m)])
        dg = self._solve_linear_F(F, "linear")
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


def _couples(m: Arr, h: float = 100.0) -> list[tuple[Arr, float, Arr]]:
    out = []
    for k in range(3):
        mk = float(m[k])
        if mk == 0.0:
            continue
        e, u = np.eye(3)[k], np.eye(3)[(k + 1) % 3]
        f = mk / (2.0 * h) * np.cross(e, u)
        out.append((u, 1.0, f))
        out.append((-u, 1.0, -f))
    return out


def _skew(a: Arr) -> Arr:
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def _kabsch(A: Sequence[Arr], B: Sequence[Arr]) -> Arr:
    """Rotation R minimising Σ|R a − b|² (rigid fit of the upright's three points)."""
    Am, Bm = np.array(A), np.array(B)
    Am, Bm = Am - Am.mean(0), Bm - Bm.mean(0)
    U, _, Vt = np.linalg.svd(Bm.T @ Am)
    d = np.sign(np.linalg.det(U @ Vt))
    return U @ np.diag([1.0, 1.0, d]) @ Vt


def _rotvec(R: Arr) -> Arr:
    c = max(-1.0, min(1.0, 0.5 * (np.trace(R) - 1.0)))
    th = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-12:
        return 0.5 * v
    return th / (2.0 * math.sin(th)) * v


@dataclass
class Deflection:
    """Compliant response: status, method, upright twist t = [q at the wheel centre; e] (mm, rad), its screw
    (Knapczyk eq 8 about the wheel centre), Δtoe and Δcamber (deg, toe-in + / camber top-out +, left template),
    wheel-centre and patch-point displacement (mm), element forces, iterations, relative residual, final state."""

    status: Status
    method: str
    twist: Arr
    screw: Screw
    toe_deg: float
    camber_deg: float
    wc_mm: Arr
    patch_mm: Arr
    forces: dict[str, Any]
    iterations: int
    residual: float
    x: Arr

    @property
    def ok(self) -> bool:
        return self.status is Status.OK


def cartesian_compliance(cc: CompliantCorner) -> Arr:
    """6 × 6 Cartesian compliance at the wheel centre (columns: the twist under unit force e_k at the wheel centre,
    then unit moments; mm/N, rad/N, mm/(N·mm), rad/(N·mm)). Symmetric positive semi-definite by Maxwell reciprocity
    (test); singular along any held direction."""
    C = np.zeros((6, 6))
    for k in range(6):
        if k < 3:
            ld = PatchLoad((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0, tuple(np.eye(3)[k]))   # body force at WC
        else:
            ld = cc.unit_moment_load(np.eye(3)[k - 3])
        C[:, k] = cc.solve_linear(ld).twist
    return C


__all__ = ["CompliantCorner", "Deflection", "Element", "cartesian_compliance"]
