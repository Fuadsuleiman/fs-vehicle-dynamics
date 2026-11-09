"""Natural-coordinate constraint library (s06 "Constraint library").

Every constraint supplies, for its m rows:

* ``residual(X, p)``: Φ, using point positions and scalar coordinates from the state accessor ``X``
  and parameter values from the dict ``p``;
* ``jacobian(X, p)``: a list of ``(coordinate key, block)`` pairs, block shape (m, 3) for a point and
  (m, 1) for a scalar (mixed) coordinate. Keys of fixed points are dropped by the assembler;
* ``gamma_q(X, V)``: the constant-Hessian part of the acceleration right-hand side, −q̇ᵀ H_k q̇
  (s06: "For a quadratic constraint … γ_k = −q̇ᵀH_k q̇"), with ``V`` the velocity accessor;
* ``dphi_dp(X, p)`` and ``d2phi_dp2(X, p)``: partial derivatives with respect to the constraint's own
  parameters (link lengths, plane offsets, radii, driver targets). These give ν = −Φ_p p′ and the
  parameter terms of γ (s07 "The velocity equation"; Haug Table 3.5.1). No constraint here has a
  mixed q–p second derivative, so Φ_qp = 0;
* ``scale(p)``: the row scaling D of s06 "Row scaling" (distance rows 1/(2L), linear rows 1);
* ``length_error(X, p)``: |‖r_j − r_i‖ − L| for distance-type rows (s06 Algorithm N step 12), else 0.

Lengths are mm. Parameters are *values that may vary with travel*, which is the hook the
manufactured-solution test needs (s06 "Manufactured solutions": "the constraint library must accept
link lengths that vary with travel").
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Protocol, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.geometry.primitives import skew

Arr = NDArray[np.float64]
_I3 = np.eye(3)


class StateAccess(Protocol):
    """Read access to a configuration: point positions and scalar coordinates."""

    def pt(self, key: str) -> Arr: ...

    def sc(self, key: str) -> float: ...


class Constraint(Protocol):
    """Interface every constraint row-group implements (see module docstring)."""

    m: int
    params: tuple[str, ...]
    label: str

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr: ...

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]: ...

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr: ...

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]: ...

    def d2phi_dp2(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]: ...

    def scale(self, p: dict[str, float]) -> Arr: ...

    def length_error(self, X: StateAccess, p: dict[str, float]) -> float: ...


class _Base:
    """Defaults for constraints without parameters / without distance rows."""

    m: int = 0
    params: tuple[str, ...] = ()
    label: str = ""

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {}

    def d2phi_dp2(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {}

    def scale(self, p: dict[str, float]) -> Arr:
        return np.ones(self.m)

    def length_error(self, X: StateAccess, p: dict[str, float]) -> float:
        return 0.0


@dataclass
class Distance(_Base):
    """Spherical–spherical link: Φ = (r_j − r_i)ᵀ(r_j − r_i) − L² (s06 "Distance"; García de Jalón eq 2.18).

    L is the parameter ``length_param`` (mm), so it may vary with travel. Either end may be a fixed point.
    Jacobian: Φ_ri = −2dᵀ, Φ_rj = 2dᵀ; γ = −2ḋᵀḋ; ∂Φ/∂L = −2L; ∂²Φ/∂L² = −2. Row scale 1/(2L).
    """

    i: str
    j: str
    length_param: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 1
        self.params = (self.length_param,)
        self.label = self.label or f"distance {self.i}-{self.j}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        d = X.pt(self.j) - X.pt(self.i)
        L = p[self.length_param]
        return np.array([d @ d - L * L])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        d = X.pt(self.j) - X.pt(self.i)
        return [(self.i, -2.0 * d[None, :]), (self.j, 2.0 * d[None, :])]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        dv = V.pt(self.j) - V.pt(self.i)
        return np.array([-2.0 * dv @ dv])

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.length_param: np.array([-2.0 * p[self.length_param]])}

    def d2phi_dp2(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.length_param: np.array([-2.0])}

    def scale(self, p: dict[str, float]) -> Arr:
        return np.array([1.0 / (2.0 * abs(p[self.length_param]))])

    def length_error(self, X: StateAccess, p: dict[str, float]) -> float:
        return abs(float(np.linalg.norm(X.pt(self.j) - X.pt(self.i))) - abs(p[self.length_param]))


@dataclass
class MixedDistance(_Base):
    """Distance whose length is a mixed coordinate s: Φ = |r_j − r_i|² − s² (s06 damper length s_d;
    García de Jalón eq 2.61). Jacobian: −2dᵀ, 2dᵀ, −2s on s; γ = −2ḋᵀḋ + 2ṡ². Row scale 1/(2 s_ref)."""

    i: str
    j: str
    scalar: str
    s_ref: float
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 1
        self.label = self.label or f"mixed distance {self.i}-{self.j} = {self.scalar}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        d = X.pt(self.j) - X.pt(self.i)
        s = X.sc(self.scalar)
        return np.array([d @ d - s * s])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        d = X.pt(self.j) - X.pt(self.i)
        return [(self.i, -2.0 * d[None, :]), (self.j, 2.0 * d[None, :]),
                (self.scalar, np.array([[-2.0 * X.sc(self.scalar)]]))]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        dv = V.pt(self.j) - V.pt(self.i)
        sd = V.sc(self.scalar)
        return np.array([-2.0 * dv @ dv + 2.0 * sd * sd])

    def scale(self, p: dict[str, float]) -> Arr:
        return np.array([1.0 / (2.0 * abs(self.s_ref))])

    def length_error(self, X: StateAccess, p: dict[str, float]) -> float:
        return abs(float(np.linalg.norm(X.pt(self.j) - X.pt(self.i))) - abs(X.sc(self.scalar)))


@dataclass
class PlaneSphere(_Base):
    """Point of a body turning about a fixed chassis axis (A, ê): plane plus sphere (s06 "Revolute").

    Φ = [(r − A)ᵀê − h, (r − A)ᵀ(r − A) − R²]; Φ_r = [êᵀ; 2(r − A)ᵀ]; γ = [0, −2ṙᵀṙ].
    h and R are parameters (``h_param``, ``r_param``; h = 0 at design when A is the foot point).
    Row scale [1, 1/(2R)]. The sphere row counts as a distance for the link checksum.
    """

    point: str
    A: Arr
    e: Arr
    h_param: str
    r_param: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 2
        self.A = np.asarray(self.A, dtype=float)
        self.e = np.asarray(self.e, dtype=float) / np.linalg.norm(self.e)
        self.params = (self.h_param, self.r_param)
        self.label = self.label or f"revolute {self.point}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        d = X.pt(self.point) - self.A
        R = p[self.r_param]
        return np.array([d @ self.e - p[self.h_param], d @ d - R * R])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        d = X.pt(self.point) - self.A
        return [(self.point, np.vstack([self.e, 2.0 * d]))]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        v = V.pt(self.point)
        return np.array([0.0, -2.0 * v @ v])

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.h_param: np.array([-1.0, 0.0]), self.r_param: np.array([0.0, -2.0 * p[self.r_param]])}

    def d2phi_dp2(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.r_param: np.array([0.0, -2.0])}

    def scale(self, p: dict[str, float]) -> Arr:
        return np.array([1.0, 1.0 / (2.0 * abs(p[self.r_param]))])

    def length_error(self, X: StateAccess, p: dict[str, float]) -> float:
        d = X.pt(self.point) - self.A
        return max(abs(float(np.linalg.norm(d)) - abs(p[self.r_param])), abs(float(d @ self.e) - p[self.h_param]))


@dataclass
class FormL(_Base):
    """Rigid-body point on a body turning about a fixed axis (s06 "Form L"):
    Φ = r_P − O − α1 ê − α2 b − α3 ê × b, b = r_M − O. Linear: Φ_rP = I, Φ_rM = −α2 I − α3 ẽ, γ = 0."""

    point: str
    O: Arr
    e: Arr
    M: str
    alpha: Arr
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 3
        self.O = np.asarray(self.O, dtype=float)
        self.e = np.asarray(self.e, dtype=float)
        self.alpha = np.asarray(self.alpha, dtype=float)
        self.label = self.label or f"form L {self.point} on ({self.M})"

    @staticmethod
    def coefficients(P: Arr, O: Arr, e: Arr, M: Arr) -> tuple[Arr, Arr]:
        """α = X̄⁻¹ (P̄ − O), X̄ = [ê, b̄, ê × b̄] (s06; García de Jalón eqs 4.53–4.55). Returns (α, X̄)."""
        b = np.asarray(M, float) - O
        X = np.column_stack([e, b, np.cross(e, b)])
        return np.linalg.solve(X, np.asarray(P, float) - O), X

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        b = X.pt(self.M) - self.O
        a1, a2, a3 = self.alpha
        return X.pt(self.point) - self.O - a1 * self.e - a2 * b - a3 * np.cross(self.e, b)

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        _, a2, a3 = self.alpha
        return [(self.point, _I3.copy()), (self.M, -a2 * _I3 - a3 * skew(self.e))]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        return np.zeros(3)


@dataclass
class FormB(_Base):
    """Rigid-body point on a three-point body (s06 "Form B", the upright LBJ, UBJ, TRO):
    Φ = r_P − r_i − α1 a − α2 b − α3 a × b with a = r_j − r_i, b = r_k − r_i.
    Φ_rj = −α1 I + α3 b̃, Φ_rk = −α2 I − α3 ã, Φ_ri = −I − Φ_rj − Φ_rk; γ = 2 α3 ȧ × ḃ."""

    point: str
    i: str
    j: str
    k: str
    alpha: Arr
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 3
        self.alpha = np.asarray(self.alpha, dtype=float)
        self.label = self.label or f"form B {self.point} on ({self.i},{self.j},{self.k})"

    @staticmethod
    def coefficients(P: Arr, ri: Arr, rj: Arr, rk: Arr) -> tuple[Arr, Arr]:
        """α = X̄⁻¹ (P̄ − r̄_i), X̄ = [ā, b̄, ā × b̄] (s06). Returns (α, X̄)."""
        a = np.asarray(rj, float) - ri
        b = np.asarray(rk, float) - ri
        X = np.column_stack([a, b, np.cross(a, b)])
        return np.linalg.solve(X, np.asarray(P, float) - ri), X

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        ri = X.pt(self.i)
        a = X.pt(self.j) - ri
        b = X.pt(self.k) - ri
        a1, a2, a3 = self.alpha
        return X.pt(self.point) - ri - a1 * a - a2 * b - a3 * np.cross(a, b)

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        ri = X.pt(self.i)
        a = X.pt(self.j) - ri
        b = X.pt(self.k) - ri
        a1, a2, a3 = self.alpha
        Jj = -a1 * _I3 + a3 * skew(b)
        Jk = -a2 * _I3 - a3 * skew(a)
        return [(self.point, _I3.copy()), (self.j, Jj), (self.k, Jk), (self.i, -_I3 - Jj - Jk)]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        vi = V.pt(self.i)
        return 2.0 * self.alpha[2] * np.cross(V.pt(self.j) - vi, V.pt(self.k) - vi)


@dataclass
class RackPrismatic(_Base):
    """Rack sliding on a fixed chassis axis with travel s as a mixed coordinate (s06 "Prismatic"):
    Φ = r_TRI − r_TI0 − s ê_k; Φ_rTRI = I, Φ_s = −ê_k, γ = 0."""

    point: str
    origin: Arr
    e: Arr
    scalar: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 3
        self.origin = np.asarray(self.origin, dtype=float)
        self.e = np.asarray(self.e, dtype=float) / np.linalg.norm(self.e)
        self.label = self.label or f"rack {self.point}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        return X.pt(self.point) - self.origin - X.sc(self.scalar) * self.e

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        return [(self.point, _I3.copy()), (self.scalar, -self.e[:, None])]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        return np.zeros(3)


@dataclass
class PointDriver(_Base):
    """Driver on a linear function of one point: Φ = cᵀ r_P − p (s06 driving coordinates).

    With c = e_z on WC this is the wheel-centre height driver; on CP the locked contact-point driver;
    on LBJ the oracle's driver. ν = 1 per unit of p, γ = 0.
    """

    point: str
    c: Arr
    target_param: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 1
        self.c = np.asarray(self.c, dtype=float)
        self.params = (self.target_param,)
        self.label = self.label or f"driver {self.target_param}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        return np.array([self.c @ X.pt(self.point) - p[self.target_param]])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        return [(self.point, self.c[None, :].copy())]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        return np.zeros(1)

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.target_param: np.array([-1.0])}


@dataclass
class ScalarDriver(_Base):
    """Driver on a mixed coordinate: Φ = s − p (rack travel, damper length). ν = 1, γ = 0 (s06 table)."""

    scalar: str
    target_param: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 1
        self.params = (self.target_param,)
        self.label = self.label or f"driver {self.target_param}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        return np.array([X.sc(self.scalar) - p[self.target_param]])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        return [(self.scalar, np.ones((1, 1)))]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        return np.zeros(1)

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        return {self.target_param: np.array([-1.0])}


@dataclass
class PointTarget(_Base):
    """Prescribed point position: Φ = r_P − (p_x, p_y, p_z) (three linear rows). Used for crank
    drivers of textbook mechanisms (the crank pin follows an analytic path) and for planar
    mechanisms (one row fixing z). ``components`` selects which of x, y, z rows are kept."""

    point: str
    target_params: tuple[str, ...]
    components: tuple[int, ...] = (0, 1, 2)
    label: str = ""

    def __post_init__(self) -> None:
        self.m = len(self.components)
        if len(self.target_params) != self.m:
            raise ValueError("PointTarget needs one parameter per kept component")
        self.params = tuple(self.target_params)
        self.label = self.label or f"point target {self.point}"

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        r = X.pt(self.point)
        return np.array([r[c] - p[n] for c, n in zip(self.components, self.target_params)])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        return [(self.point, _I3[list(self.components), :].copy())]

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:
        return np.zeros(self.m)

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        out = {}
        for r, n in enumerate(self.target_params):
            v = np.zeros(self.m)
            v[r] = -1.0
            out[n] = v
        return out


def _contact_grad(C, S, n, R):  # noqa: ANN001, ANN202 - complex-safe (complex-step second derivatives)
    """Gradient of f = n·C − R √(1 − (n·a)²), a = (S − C)/|S − C|, with respect to (C, S, n, R)."""
    u = S - C
    L = np.sqrt(u @ u)
    a = u / L
    c = n @ a
    s = np.sqrt(1.0 - c * c)
    k = R * c / s                       # ∂f/∂c
    dc_du = (n - c * a) / L             # ∂c/∂u
    gC = n - k * dc_du
    gS = k * dc_du
    gn = C + k * a
    gR = -s
    return gC, gS, gn, gR


@dataclass
class GroundContact(_Base):
    """Geometric contact-point driver on a ground plane of any attitude (s06 driver table, "Geometric contact
    point", generalised from n = e_z to the ground normal n seen from the body, s01 "Body-referenced and
    ground-referenced angles"):

        Φ = n·P_disc − d = n·C − R √(1 − (n·a)²) − d,   a = (SP − C)/|SP − C|

    i.e. the lowest point along n of the rigid disc of radius R in the wheel plane (s02 "Contact point",
    P = C + R û_P) lies on the plane n·r = d. With n = e_z this is s06's z_WC − R_L √(1 − u_z²) − z* (row
    1 − c on z_WC and c on z_SP). Parameters (all may vary along a path): the unit normal ``n_params``
    (n_x, n_y, n_z), the plane offset ``target_param`` d (mm) and the effective rolling radius ``r_param``
    R (mm; R_L for a rigid tyre, R_L − tyre deflection for the linear-tyre extension). Row scale 1 (mm).

    The row depends on q and p jointly (n·C), so Φ_qp ≠ 0 and Φ_pp has cross terms: ``gamma_full`` returns
    the complete γ = −d²Φ/ds² along (q′, p′) − Φ_p p″ by a complex-step derivative of the analytic gradient
    (exact to round-off), and the system uses it instead of the constant-Hessian rule.
    """

    wc: str
    sp: str
    n_params: tuple[str, str, str]
    target_param: str
    r_param: str
    label: str = ""

    def __post_init__(self) -> None:
        self.m = 1
        self.n_params = tuple(self.n_params)  # type: ignore[assignment]
        self.params = (*self.n_params, self.target_param, self.r_param)
        self.label = self.label or f"ground contact {self.wc}"

    def _n(self, p: dict[str, float]) -> Arr:
        return np.array([p[k] for k in self.n_params], dtype=float)

    def contact_height(self, X: StateAccess, p: dict[str, float]) -> float:
        """n·P_disc (mm): the driven coordinate (its value at design is the driver's design value)."""
        C, S, n = X.pt(self.wc), X.pt(self.sp), self._n(p)
        a = (S - C) / np.linalg.norm(S - C)
        c = float(n @ a)
        return float(n @ C) - p[self.r_param] * math.sqrt(max(0.0, 1.0 - c * c))

    def residual(self, X: StateAccess, p: dict[str, float]) -> Arr:
        return np.array([self.contact_height(X, p) - p[self.target_param]])

    def jacobian(self, X: StateAccess, p: dict[str, float]) -> list[tuple[str, Arr]]:
        gC, gS, _, _ = _contact_grad(X.pt(self.wc), X.pt(self.sp), self._n(p), p[self.r_param])
        return [(self.wc, gC[None, :]), (self.sp, gS[None, :])]

    def dphi_dp(self, X: StateAccess, p: dict[str, float]) -> dict[str, Arr]:
        _, _, gn, gR = _contact_grad(X.pt(self.wc), X.pt(self.sp), self._n(p), p[self.r_param])
        out = {k: np.array([float(gn[i])]) for i, k in enumerate(self.n_params)}
        out[self.target_param] = np.array([-1.0])
        out[self.r_param] = np.array([float(gR)])
        return out

    def _second(self, X: StateAccess, V: StateAccess, p: dict[str, float], dp: dict[str, float]) -> float:
        """d²Φ/ds² along (q′, p′) by complex step on the analytic gradient (h = 1e-20: exact to round-off)."""
        h = 1e-20
        C, S, n, R = X.pt(self.wc), X.pt(self.sp), self._n(p), p[self.r_param]
        dC, dS = V.pt(self.wc), V.pt(self.sp)
        dn = np.array([dp.get(k, 0.0) for k in self.n_params], dtype=float)
        dR = float(dp.get(self.r_param, 0.0))
        g = _contact_grad(C + 1j * h * dC, S + 1j * h * dS, n + 1j * h * dn, R + 1j * h * dR)
        val = g[0] @ dC + g[1] @ dS + g[2] @ dn + g[3] * dR
        return float(np.imag(val) / h)

    def gamma_q(self, X: StateAccess, V: StateAccess) -> Arr:  # pragma: no cover - the system calls gamma_full
        raise NotImplementedError("GroundContact needs the parameters: use gamma_full")

    def gamma_full(self, X: StateAccess, V: StateAccess, p: dict[str, float], dp: dict[str, float],
                   ddp: dict[str, float]) -> Arr:
        """γ = −(d²Φ/ds² at fixed q″, p″) − Φ_p p″ for Φ_q q″ = γ."""
        g = -self._second(X, V, p, dp)
        for k, col in self.dphi_dp(X, p).items():
            g -= float(col[0]) * float(ddp.get(k, 0.0))
        return np.array([g])


DRIVER_TYPES = (PointDriver, ScalarDriver, PointTarget, GroundContact)


def is_driver(c: object) -> bool:
    """True for driver rows (they are appended after the kinematic rows)."""
    return isinstance(c, DRIVER_TYPES)


SignatureFn = Callable[[StateAccess], Sequence[float]]
