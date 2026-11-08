"""Minimal wheel outputs (s02 "Wheel outputs"), body-referenced, left-wheel template (s = +1).

Inside: mm and rad. The returned ``WheelOutputs`` carries angles in degrees and lengths in mm, as the
conventions require for outputs (s01 "Units of outputs"). Every angle is an atan2 of solved points.
Rates (per mm of the sweep parameter) are filled when the velocity solution q′ is given.

Extension point for the next builder: add fields here (roll centre, anti-geometry, MR², ground-
referenced variants) computed from the same ``_Pose``; the right-wheel sign handling (s01: δ_R = −δ of
the mirrored left) belongs in a wrapper that knows ``CornerHardpoints.mirrored``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.model.corner import CornerModel
from suspkin.status import Status

Arr = NDArray[np.float64]
EX, EY, EZ = np.eye(3)
DEG = 180.0 / math.pi


def spin_axis(model: CornerModel, X) -> Arr:  # noqa: ANN001 - StateAccess
    """Outward spin-axis unit vector a = σ(SP − WC)/|SP − WC| (s01, s02; σ fixed at design)."""
    a = X.pt("SP") - X.pt("WC")
    return model.spin_sign * a / np.linalg.norm(a)


def contact_point_disc(C: Arr, a: Arr, R_L: float, n: Arr = EZ) -> tuple[Arr, Arr, Status]:
    """Disc contact point P = C + R_L û_P (s02 "Contact point"). Returns (P, û_P, status); the status is
    ``DIVIDE_BY_ZERO`` when |a·n| > 0.999 (spin axis nearly vertical), as s02 asks the tool to flag."""
    u = -n + float(n @ a) * a
    nu = float(np.linalg.norm(u))
    if abs(float(a @ n)) > 0.999 or nu == 0.0:
        return C - R_L * n, -n, Status.DIVIDE_BY_ZERO
    u = u / nu
    return C + R_L * u, u, Status.OK


def camber(a: Arr, n: Arr = EZ) -> float:
    """γ = atan2(−a·n, ‖a − (a·n)n‖), rad; negative = top inboard (s02 "Camber"; 3-D definition)."""
    an = float(a @ n)
    return math.atan2(-an, float(np.linalg.norm(a - an * n)))


def toe_left(a: Arr) -> float:
    """Left-wheel toe = atan2(a·x̂, a·ŷ), rad, toe-in positive (s02 "Toe"); steer δ = −toe."""
    return math.atan2(float(a @ EX), float(a @ EY))


def projected_camber_change(a0: Arr, a1: Arr) -> float:
    """Blundell §4.10.6 projected camber change: rotation about +x of the spin axis projected on the YZ
    plane, sign converted so that negative = top inboard (book definition, s02 "Camber" test). rad."""
    u, v = a0[1:], a1[1:]
    return -math.atan2(u[0] * v[1] - u[1] * v[0], float(u @ v))


def projected_toe_change(a0: Arr, a1: Arr) -> float:
    """Blundell §4.10.6 projected toe change: rotation about +z of the spin axis projected on the XY
    plane, sign converted to toe-in positive for a left wheel. rad."""
    u, v = a0[:2], a1[:2]
    return -math.atan2(u[0] * v[1] - u[1] * v[0], float(u @ v))


def upright_twist(X, V, keys: tuple[str, ...] = ("WC", "LBJ", "UBJ", "TRO", "SP", "CP")) -> tuple[Arr, Arr]:  # noqa: ANN001
    """(ω, v_C) per unit of s from the velocity solution, by the least-squares normal equation of
    s02: [Σ(|d|²I − d dᵀ)] ω = Σ d × w, d = r_i − r_C, w = q′_i − q′_C."""
    C, vC = X.pt(keys[0]), V.pt(keys[0])
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for k in keys[1:]:
        d = X.pt(k) - C
        w = V.pt(k) - vC
        A += (d @ d) * np.eye(3) - np.outer(d, d)
        b += np.cross(d, w)
    return np.linalg.solve(A, b), vC.copy()


@dataclass
class WheelOutputs:
    """Wheel outputs at one pose. Lengths mm, angles deg (s01). ``rates`` holds d/ds values when q′ is
    given (s = sweep parameter, usually z_W in mm): keys end in _per_mm (mm/mm, deg/mm)."""

    wheel_centre: Arr
    spin_axis: Arr
    contact_point: Arr
    contact_point_locked: Arr
    camber_deg: float
    toe_deg: float
    steer_deg: float
    caster_deg: float
    kpi_deg: float
    scrub_radius_mm: float
    trail_mm: float
    scrub_radius_locked_mm: float
    trail_locked_mm: float
    bump_wc_mm: float
    bump_contact_mm: float
    half_track_change_mm: float
    half_track_change_locked_mm: float
    half_track_change_wc_mm: float
    wheel_recession_mm: float
    contact_locked_rise_mm: float
    contact_locked_fore_aft_mm: float
    damper_length_mm: float | None
    status: Status = Status.OK
    rates: dict[str, float] = field(default_factory=dict)
    omega: Arr | None = None

    def rates_per_wheel_travel(self) -> dict[str, float]:
        """``rates`` divided by dz_W/ds, i.e. d/dz_W (mm/mm, deg/mm), for a sweep driven by something
        other than the wheel-centre height (s02: dX/dz_W). Empty if no rates were computed."""
        if not self.rates:
            return {}
        k = self.rates["wheel_centre_z_per_mm"]
        out = {name: v / k for name, v in self.rates.items() if name != "wheel_centre_z_per_mm"}
        out["omega_x"], out["omega_y"], out["omega_z"] = (float(w) / k for w in self.omega)
        return out


def _ground_point(Lp: Arr, u: Arr, P: Arr, n: Arr = EZ) -> Arr:
    """Steering axis meets the plane through P normal to n: G_s = L + ((P − L)·n / u·n) u (s02)."""
    return Lp + float((P - Lp) @ n) / float(u @ n) * u


def wheel_outputs(model: CornerModel, q: ArrayLike, qd: ArrayLike | None = None) -> WheelOutputs:
    """Minimal s02 outputs for the corner at coordinates q, optionally with rates from q′ = dq/ds.

    Steering axis L = LBJ, U = UBJ; contact point P = disc lowest point (default), P_k = the locked
    upright point CP. Half-track change Δy_P = (P − P_0)·ŷ, wheel recession WR = −(C − C_0)·x̂ (rearward
    positive, s02). Damper length is s_d (mm) when the corner has a damper.
    """
    S = model.system
    X, X0 = S.state(q), S.state(model.q0)
    R_L = model.loaded_radius
    a, a0 = spin_axis(model, X), spin_axis(model, X0)
    C, C0 = X.pt("WC"), X0.pt("WC")
    P, uP, st = contact_point_disc(C, a, R_L)
    P0, _, _ = contact_point_disc(C0, a0, R_L)
    Pk, Pk0 = X.pt("CP"), X0.pt("CP")
    Lp, Up = X.pt("LBJ"), X.pt("UBJ")
    u = (Up - Lp) / np.linalg.norm(Up - Lp)
    caster = math.atan2(-float(u @ EX), float(u @ EZ))
    kpi = math.atan2(-float(u @ EY), float(u @ EZ))
    if abs(float(u @ EZ)) < 1e-12:
        st = Status.DIVIDE_BY_ZERO
        d = dk = np.full(3, np.nan)
    else:
        d = _ground_point(Lp, u, P) - P
        dk = _ground_point(Lp, u, Pk) - Pk
    gam, toe = camber(a), toe_left(a)
    sd = X.sc("s_d") if "s_d" in S.scalars else None
    out = WheelOutputs(
        wheel_centre=C.copy(), spin_axis=a, contact_point=P, contact_point_locked=Pk.copy(),
        camber_deg=gam * DEG, toe_deg=toe * DEG, steer_deg=-toe * DEG, caster_deg=caster * DEG, kpi_deg=kpi * DEG,
        scrub_radius_mm=-float(d @ EY), trail_mm=float(d @ EX),
        scrub_radius_locked_mm=-float(dk @ EY), trail_locked_mm=float(dk @ EX),
        bump_wc_mm=float((C - C0) @ EZ), bump_contact_mm=float((P - P0) @ EZ),
        half_track_change_mm=float((P - P0) @ EY), half_track_change_locked_mm=float((Pk - Pk0) @ EY),
        half_track_change_wc_mm=float((C - C0) @ EY), wheel_recession_mm=-float((C - C0) @ EX),
        contact_locked_rise_mm=float((Pk - Pk0) @ EZ), contact_locked_fore_aft_mm=float((Pk - Pk0) @ EX),
        damper_length_mm=sd, status=st)
    if qd is not None:
        V = S._vstate(qd)  # noqa: SLF001 - velocity accessor of the same system
        w, vC = upright_twist(X, V)
        adot = np.cross(w, a)
        vP = vC + np.cross(w, P - C)
        r = out.rates
        r["camber_per_mm"] = -float(adot @ EZ) / math.cos(gam) * DEG
        dd = (a[0] * adot[1] - a[1] * adot[0]) / (a[0] ** 2 + a[1] ** 2)
        r["toe_per_mm"] = -dd * DEG
        r["wheel_centre_z_per_mm"] = float(vC @ EZ)
        r["contact_point_velocity_x"], r["contact_point_velocity_y"], r["contact_point_velocity_z"] = map(float, vP)
        r["half_track_rate"] = float(vP @ EY)       # s·v_P·ŷ, bump-scrub slope (upright-fixed point at P)
        r["recession_rate"] = -float(vC @ EX)
        if sd is not None:
            r["damper_length_rate"] = float(V.sc("s_d"))
        out.omega = w
    return out
