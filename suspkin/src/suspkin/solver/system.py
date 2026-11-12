"""Assembly of a constraint set into Φ(q; p), Φ_q, Φ_p, γ and the row scaling D (s06).

Coordinates q are the moving points (3 per point, mm) followed by scalar mixed coordinates (rack travel,
damper length, mm). Fixed (chassis) points are constants, not unknowns (s06 modelling rule 5).
Parameters p are named scalars (link lengths, plane offsets, driver targets) that the sweep may vary.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.solver.constraints import Constraint, PointDriver, ScalarDriver, is_driver

Arr = NDArray[np.float64]


class _State:
    """Accessor over q (and fixed points) implementing ``StateAccess``."""

    __slots__ = ("_q", "_fixed", "_pidx", "_sidx", "_zero", "upright_keys")

    def __init__(self, q: Arr, fixed: Mapping[str, Arr], pidx: Mapping[str, int], sidx: Mapping[str, int],
                 fixed_is_zero: bool = False, upright_keys: tuple[str, ...] = ()) -> None:
        self._q = q
        self._fixed = fixed
        self._pidx = pidx
        self._sidx = sidx
        self._zero = fixed_is_zero
        #: points of the wheel carrier used for its twist (empty: the double-wishbone default, outputs.rigid)
        self.upright_keys = upright_keys

    def pt(self, key: str) -> Arr:
        i = self._pidx.get(key)
        if i is not None:
            return self._q[i:i + 3]
        if self._zero:
            return np.zeros(3)
        return self._fixed[key]

    def sc(self, key: str) -> float:
        return float(self._q[self._sidx[key]])


@dataclass
class ConstraintSystem:
    """A square or rectangular natural-coordinate system Φ(q; p) = 0.

    Attributes
    ----------
    points, scalars : names of moving points and mixed coordinates, in q order.
    fixed : chassis points (mm), constants.
    constraints : kinematic constraints first, then drivers (driver rows are recognised by type).
    params : default parameter values (link lengths in mm, driver targets in mm).
    signature : branch-signature tetrads (a, b, c, d): sign of (r_b − r_a)·((r_c − r_a) × (r_d − r_a))
        (s06 input check 8).
    """

    points: Sequence[str]
    scalars: Sequence[str]
    fixed: dict[str, Arr]
    constraints: list[Constraint]
    params: dict[str, float]
    signature: list[tuple[str, str, str, str]] = field(default_factory=list)
    #: points of the wheel carrier (first = reference point) for the rigid-body twist; empty = the double-wishbone
    #: upright ``outputs.rigid.UPRIGHT_KEYS``. Set by the topology builders (suspkin.topology)
    upright_keys: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        self.points = tuple(self.points)
        self.scalars = tuple(self.scalars)
        self.fixed = {k: np.asarray(v, dtype=float) for k, v in self.fixed.items()}
        self._pidx = {k: 3 * i for i, k in enumerate(self.points)}
        n_pt = 3 * len(self.points)
        self._sidx = {k: n_pt + i for i, k in enumerate(self.scalars)}
        self.n = n_pt + len(self.scalars)
        kin = [c for c in self.constraints if not is_driver(c)]
        drv = [c for c in self.constraints if is_driver(c)]
        self.constraints = kin + drv
        self.m = sum(c.m for c in self.constraints)
        self.m_kinematic = sum(c.m for c in kin)
        self.param_names = tuple(sorted({n for c in self.constraints for n in c.params} | set(self.params)))
        missing = [n for c in self.constraints for n in c.params if n not in self.params]
        if missing:
            raise ValueError(f"parameters without a default value: {missing}")
        self._rows = []
        r = 0
        for c in self.constraints:
            self._rows.append((r, r + c.m))
            r += c.m

    # ------------------------------------------------------------------ helpers
    def p(self, overrides: Mapping[str, float] | None = None) -> dict[str, float]:
        """Full parameter dict: defaults updated with ``overrides``."""
        out = dict(self.params)
        if overrides:
            unknown = set(overrides) - set(self.params)
            if unknown:
                raise KeyError(f"unknown parameters {sorted(unknown)}")
            out.update(overrides)
        return out

    def state(self, q: ArrayLike) -> _State:
        """State accessor for coordinates q (fixed points included)."""
        return _State(np.asarray(q, dtype=float), self.fixed, self._pidx, self._sidx, upright_keys=self.upright_keys)

    def velocity_state(self, qd: ArrayLike) -> _State:
        """Accessor over a velocity (or any derivative) vector q′; fixed points have zero velocity."""
        return _State(np.asarray(qd, dtype=float), self.fixed, self._pidx, self._sidx, fixed_is_zero=True,
                      upright_keys=self.upright_keys)

    def index(self, key: str) -> slice | int:
        """Slice of q for a moving point, or the integer index of a scalar coordinate."""
        if key in self._pidx:
            i = self._pidx[key]
            return slice(i, i + 3)
        return self._sidx[key]

    def unpack(self, q: ArrayLike) -> dict[str, Arr | float]:
        """Dict of moving points (3-vectors) and scalars (floats) from q. Returns copies."""
        q = np.asarray(q, dtype=float)
        out: dict[str, Arr | float] = {k: q[i:i + 3].copy() for k, i in self._pidx.items()}
        out.update({k: float(q[i]) for k, i in self._sidx.items()})
        return out

    def all_points(self, q: ArrayLike) -> dict[str, Arr]:
        """Fixed and moving point positions (mm) for coordinates q."""
        q = np.asarray(q, dtype=float)
        out = {k: v.copy() for k, v in self.fixed.items()}
        out.update({k: q[i:i + 3].copy() for k, i in self._pidx.items()})
        return out

    def pack(self, values: Mapping[str, ArrayLike | float]) -> Arr:
        """Build q from a dict of moving points and scalars."""
        q = np.zeros(self.n)
        for k, i in self._pidx.items():
            q[i:i + 3] = np.asarray(values[k], dtype=float)
        for k, i in self._sidx.items():
            q[i] = float(values[k])  # type: ignore[arg-type]
        return q

    # ------------------------------------------------------------------ assembly
    def residual(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """Φ(q; p), unscaled (mm² for distance rows, mm for linear rows)."""
        X = self.state(q)
        return np.concatenate([c.residual(X, p) for c in self.constraints]) if self.constraints else np.zeros(0)

    def jacobian(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """Analytic Φ_q (m × n), from the library blocks."""
        X = self.state(q)
        J = np.zeros((self.m, self.n))
        for c, (r0, r1) in zip(self.constraints, self._rows):
            for key, block in c.jacobian(X, p):
                if key in self._pidx:
                    i = self._pidx[key]
                    J[r0:r1, i:i + 3] += block
                elif key in self._sidx:
                    J[r0:r1, self._sidx[key]] += block[:, 0]
        return J

    def row_scale(self, p: Mapping[str, float]) -> Arr:
        """Row scaling D (s06 "Row scaling"): D Φ is approximately a length error in mm."""
        return np.concatenate([c.scale(p) for c in self.constraints])

    def dphi_dp(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """Φ_p (m × n_p) over ``param_names``."""
        X = self.state(q)
        cols = {n: k for k, n in enumerate(self.param_names)}
        out = np.zeros((self.m, len(self.param_names)))
        for c, (r0, r1) in zip(self.constraints, self._rows):
            for name, col in c.dphi_dp(X, p).items():
                out[r0:r1, cols[name]] += col
        return out

    def d2phi_dp2(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """Diagonal second parameter derivatives Φ_pp (m × n_p); no constraint has p–p cross terms."""
        X = self.state(q)
        cols = {n: k for k, n in enumerate(self.param_names)}
        out = np.zeros((self.m, len(self.param_names)))
        for c, (r0, r1) in zip(self.constraints, self._rows):
            for name, col in c.d2phi_dp2(X, p).items():
                out[r0:r1, cols[name]] += col
        return out

    def pvec(self, d: Mapping[str, float] | None) -> Arr:
        """Vector over ``param_names`` from a dict (missing names = 0). Used for p′ and p″."""
        d = d or {}
        return np.array([float(d.get(n, 0.0)) for n in self.param_names])

    def nu(self, q: ArrayLike, p: Mapping[str, float], dp: Mapping[str, float]) -> Arr:
        """ν = −Φ_p p′ (s07 eq Φ_q q′ = ν)."""
        return -self.dphi_dp(q, p) @ self.pvec(dp)

    def gamma(self, q: ArrayLike, qd: ArrayLike, p: Mapping[str, float],
              dp: Mapping[str, float] | None = None, ddp: Mapping[str, float] | None = None) -> Arr:
        """γ with Φ_q q″ = γ: −q̇ᵀH q̇ per row (library) − Φ_pp p′² − Φ_p p″ (Φ_qp = 0 here; s07)."""
        X = self.state(q)
        V = self.velocity_state(qd)
        full = [hasattr(c, "gamma_full") for c in self.constraints]
        g = np.concatenate([np.zeros(c.m) if f else c.gamma_q(X, V) for c, f in zip(self.constraints, full)])
        pd = self.pvec(dp)
        pdd = self.pvec(ddp)
        if np.any(pd):
            g = g - self.d2phi_dp2(q, p) @ (pd * pd)
        if np.any(pdd):
            g = g - self.dphi_dp(q, p) @ pdd
        if any(full):
            dpd, ddpd = dict(dp or {}), dict(ddp or {})
            for c, f, (r0, r1) in zip(self.constraints, full, self._rows):
                if f:   # rows with Φ_qp ≠ 0 (GroundContact): the constraint returns its complete γ
                    g[r0:r1] = c.gamma_full(X, V, p, dpd, ddpd)
        return g

    def length_errors(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """|‖r_j − r_i‖ − L| per constraint group (0 for non-distance groups), mm (s06 N step 12)."""
        X = self.state(q)
        return np.array([c.length_error(X, p) for c in self.constraints])

    def checksum(self, q: ArrayLike, p: Mapping[str, float]) -> float:
        """Largest link-length error (mm) and largest scaled residual, whichever is larger."""
        le = self.length_errors(q, p)
        r = self.row_scale(p) * self.residual(q, p)
        return float(max(le.max(initial=0.0), np.abs(r).max(initial=0.0)))

    def branch_signature(self, q: ArrayLike) -> tuple[int, ...]:
        """Signs of the triple products in ``signature`` (s06 input check 8)."""
        X = self.state(q)
        out = []
        for a, b, c, d in self.signature:
            ra = X.pt(a)
            out.append(int(np.sign((X.pt(b) - ra) @ np.cross(X.pt(c) - ra, X.pt(d) - ra))))
        return tuple(out)

    def impose_drivers(self, q: ArrayLike, p: Mapping[str, float]) -> Arr:
        """Set driven coordinates to their exact driver values (s06 Algorithm C predictor note,
        García de Jalón p.85): scalar drivers, and point drivers along one coordinate axis."""
        q = np.array(q, dtype=float)
        for c in self.constraints:
            if isinstance(c, ScalarDriver):
                q[self._sidx[c.scalar]] = p[c.target_param]
            elif isinstance(c, PointDriver) and c.point in self._pidx:
                nz = np.flatnonzero(c.c)
                if nz.size == 1 and c.c[nz[0]] == 1.0:
                    q[self._pidx[c.point] + nz[0]] = p[c.target_param]
        return q

    def driver_params(self) -> tuple[str, ...]:
        """Target-parameter names of the driver rows, in row order."""
        return tuple(n for c in self.constraints if is_driver(c) for n in c.params)

    def rank_kinematic(self, q: ArrayLike, p: Mapping[str, float], rtol: float = 1e-9) -> int:
        """Numerical rank of the scaled kinematic rows of Φ_q by SVD with a relative tolerance (s06 check 5)."""
        J = (self.row_scale(p)[:, None] * self.jacobian(q, p))[: self.m_kinematic]
        if J.size == 0:
            return 0
        from suspkin.solver.rank import singular_values
        s = singular_values(J)
        return int(np.sum(s > rtol * s[0]))
