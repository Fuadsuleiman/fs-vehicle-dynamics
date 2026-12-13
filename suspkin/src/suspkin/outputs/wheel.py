"""Wheel outputs (s02 "Wheel outputs") on the left-wheel template (s = +1), body-referenced by default.

Inside: mm and rad. The returned ``WheelOutputs`` carries angles in degrees and lengths in mm, as the
conventions require for outputs (s01 "Units of outputs"). Every angle is an atan2 of solved points.
Rates (per mm of the sweep parameter) are filled when the velocity solution q′ is given.

A ground-referenced variant is obtained by passing the ground normal ``n`` seen from the body (s01
"Body-referenced and ground-referenced angles"); x̂ and ŷ are then e_x projected into the ground plane and
n × x̂. Right-wheel values in the vehicle frame come from ``suspkin.outputs.side.for_side`` (s01 sign rule).
Axle-level outputs (roll centres, roll camber and steer, Ackermann) are in ``suspkin.outputs.axle`` and
``suspkin.outputs.steering``; motion ratios in ``suspkin.outputs.motion``; instant centres and anti-geometry in
``suspkin.outputs.instant``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.model.corner import CornerModel
from suspkin.outputs.rigid import upright_twist as _twist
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


def upright_twist(X, V, keys: tuple[str, ...] | None = None) -> tuple[Arr, Arr]:  # noqa: ANN001
    """(ω, v_C) per unit of s from the velocity solution, by the least-squares normal equation of
    s02: [Σ(|d|²I − d dᵀ)] ω = Σ d × w, d = r_i − r_C, w = q′_i − q′_C."""
    t = _twist(X, V, None, keys)
    return t.omega, t.v_ref


def ground_axes(n: ArrayLike = EZ) -> tuple[Arr, Arr, Arr]:
    """(n, x̂, ŷ): ground normal, e_x projected into the ground plane, ŷ = n × x̂ (s01, s02 "Symbols")."""
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    x = EX - float(EX @ n) * n
    x = x / np.linalg.norm(x)
    return n, x, np.cross(n, x)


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
    #: s02 "Spindle offset at hub height": r_h (+ axis inboard of C), x_h (+ axis ahead of C), r_h cos λ
    spindle_offset_mm: float = float("nan")
    hub_offset_x_mm: float = float("nan")
    spindle_offset_perp_mm: float = float("nan")
    #: s02 "Steered caster and steered KPI", labelled "wheel frame" (axes turn with the wheel heading)
    caster_wheel_frame_deg: float = float("nan")
    kpi_wheel_frame_deg: float = float("nan")
    #: steering-axis ground point G_s (mm) and the s02 identity residuals (should be ~1e-12 mm)
    steer_axis_ground_point: Arr | None = None
    identity_residual_mm: float = float("nan")

    def rates_per_wheel_travel(self) -> dict[str, float]:
        """``rates`` divided by dz_W/ds, i.e. d/dz_W (mm/mm, deg/mm), for a sweep driven by something
        other than the wheel-centre height (s02: dX/dz_W). Empty if no rates were computed."""
        if not self.rates:
            return {}
        k = self.rates["wheel_centre_z_per_mm"]
        # second-derivative terms need the full chain rule; they are valid only when s = z_W already
        out = {name: v / k for name, v in self.rates.items()
               if name != "wheel_centre_z_per_mm" and not name.endswith("_quadratic")}
        out["omega_x"], out["omega_y"], out["omega_z"] = (float(w) / k for w in self.omega)
        return out


def _ground_point(Lp: Arr, u: Arr, P: Arr, n: Arr = EZ) -> Arr:
    """Steering axis meets the plane through P normal to n: G_s = L + ((P − L)·n / u·n) u (s02)."""
    return Lp + float((P - Lp) @ n) / float(u @ n) * u


def _atan2_rate(y: float, x: float, dy: float, dx: float) -> float:
    """d/ds atan2(y, x) = (x y′ − y x′)/(x² + y²)."""
    return (x * dy - y * dx) / (x * x + y * y)


def _atan2_curv(y: float, x: float, dy: float, dx: float, ddy: float, ddx: float) -> float:
    """d²/ds² atan2(y, x): N = x y′ − y x′, D = x² + y², N′ = x y″ − y x″, D′ = 2(x x′ + y y′)."""
    N, D = x * dy - y * dx, x * x + y * y
    return ((x * ddy - y * ddx) * D - N * 2.0 * (x * dx + y * dy)) / (D * D)


def wheel_outputs(model: CornerModel, q: ArrayLike, qd: ArrayLike | None = None, qdd: ArrayLike | None = None,
                  n: ArrayLike = EZ) -> WheelOutputs:
    """s02 wheel outputs for the corner at coordinates q (left template, s = +1).

    Parameters: ``qd`` = q′ = dq/ds and ``qdd`` = q″ = d²q/ds² for the sweep parameter s (exact solutions of
    the velocity and acceleration equations, s07); ``n`` = ground normal seen from the body (default e_z:
    body-referenced outputs; any other n gives the "ground" variants of s01).

    Conventions (s01/s02): camber negative top inboard, toe-in positive (steer δ = −toe, left turn +),
    caster positive top rearward, KPI positive top inboard, scrub r_s positive when the axis meets the ground
    inboard of the contact point, trail t_m positive ahead, spindle offset r_h positive with the axis inboard
    of the wheel centre, hub offset x_h positive with the axis ahead of it. Steering axis L = LBJ, U = UBJ.
    Contact point P = disc lowest point (default); P_k = the locked upright point CP. Half-track change
    Δy_P = (P − P_0)·ŷ, wheel recession WR = −(C − C_0)·x̂ (rearward +). Lengths mm, angles deg.

    ``rates`` (with ``qd``): camber_per_mm and toe_per_mm in deg per unit s (s02 bump camber / bump steer
    when s = z_W), caster_per_mm, contact_point_velocity_x/y/z (upright-fixed point at P), half_track_rate
    (ε_BScd,Y), recession_rate, damper_length_rate, wheel_centre_z_per_mm. With ``qdd`` also
    camber_quadratic and toe_quadratic = ½ d²/ds² (deg per unit s², Dixon ε_BC2 and ε_BS2 when s = z_W).
    """
    S = model.system
    X, X0 = S.state(q), S.state(model.q0)
    n, xh, yh = ground_axes(n)
    R_L = model.loaded_radius
    a, a0 = spin_axis(model, X), spin_axis(model, X0)
    C, C0 = X.pt("WC"), X0.pt("WC")
    P, uP, st = contact_point_disc(C, a, R_L, n)
    P0, _, _ = contact_point_disc(C0, a0, R_L, n)
    Pk, Pk0 = X.pt("CP"), X0.pt("CP")
    if model.steer_axis_keys is None:            # no steering axis (trailing arms): steering-axis outputs NaN
        Lp, Up = C - n, C + n
    else:
        Lp, Up = X.pt(model.steer_axis_keys[0]), X.pt(model.steer_axis_keys[1])
    u = (Up - Lp) / np.linalg.norm(Up - Lp)
    un = float(u @ n)
    caster = math.atan2(-float(u @ xh), un)
    kpi = math.atan2(-float(u @ yh), un)
    gam = camber(a, n)
    toe = math.atan2(float(a @ xh), float(a @ yh))
    hdg = np.cross(a, n)
    hdg = hdg / np.linalg.norm(hdg)                 # ĥ = s (a × n)/|.|, s = +1
    lat = np.cross(n, hdg)                          # l̂ = s (n × ĥ), outboard
    nan3 = np.full(3, np.nan)
    if abs(un) < 1e-12:
        st = Status.DIVIDE_BY_ZERO
        G = Gk = H = nan3
    else:
        G, Gk, H = _ground_point(Lp, u, P, n), _ground_point(Lp, u, Pk, n), _ground_point(Lp, u, C, n)
    d, dk, dh = G - P, Gk - Pk, H - C
    r_s, t_m = -float(d @ yh), float(d @ xh)
    r_h, x_h = -float(dh @ yh), float(dh @ xh)
    hgt = float((C - P) @ n)
    ident = max(abs(r_h - (r_s + hgt * math.tan(kpi) + float((C - P) @ yh))),
                abs(t_m - (x_h + hgt * math.tan(caster) + float((C - P) @ xh))))
    sd = X.sc("s_d") if "s_d" in S.scalars else None
    if not np.all(np.isfinite(np.asarray(q, dtype=float))):
        st = Status.INPUT_OUT_OF_RANGE              # NaN/inf coordinates: the outputs are NaN, never OK (s12)
    out = WheelOutputs(
        wheel_centre=C.copy(), spin_axis=a, contact_point=P, contact_point_locked=Pk.copy(),
        camber_deg=gam * DEG, toe_deg=toe * DEG, steer_deg=-toe * DEG, caster_deg=caster * DEG, kpi_deg=kpi * DEG,
        scrub_radius_mm=r_s, trail_mm=t_m,
        scrub_radius_locked_mm=-float(dk @ yh), trail_locked_mm=float(dk @ xh),
        bump_wc_mm=float((C - C0) @ n), bump_contact_mm=float((P - P0) @ n),
        half_track_change_mm=float((P - P0) @ yh), half_track_change_locked_mm=float((Pk - Pk0) @ yh),
        half_track_change_wc_mm=float((C - C0) @ yh), wheel_recession_mm=-float((C - C0) @ xh),
        contact_locked_rise_mm=float((Pk - Pk0) @ n), contact_locked_fore_aft_mm=float((Pk - Pk0) @ xh),
        damper_length_mm=sd, status=st,
        spindle_offset_mm=r_h, hub_offset_x_mm=x_h, spindle_offset_perp_mm=r_h * math.cos(kpi),
        caster_wheel_frame_deg=math.atan2(-float(u @ hdg), un) * DEG,
        kpi_wheel_frame_deg=math.atan2(-float(u @ lat), un) * DEG,
        steer_axis_ground_point=G, identity_residual_mm=ident)
    if qd is not None:
        _fill_rates(out, model, X, S.velocity_state(qd), None if qdd is None else S.velocity_state(qdd), a, u, n, xh,
                    yh, gam, sd)
    if model.steer_axis_keys is None:
        for k in ("caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "scrub_radius_locked_mm", "trail_locked_mm",
                  "spindle_offset_mm", "hub_offset_x_mm", "spindle_offset_perp_mm", "caster_wheel_frame_deg",
                  "kpi_wheel_frame_deg", "identity_residual_mm"):
            setattr(out, k, math.nan)
        out.steer_axis_ground_point = np.full(3, np.nan)
        for k in ("caster_per_mm", "kpi_per_mm"):
            if k in out.rates:
                out.rates[k] = math.nan
    return out


def _fill_rates(out: WheelOutputs, model: CornerModel, X, V, A2, a: Arr, u: Arr, n: Arr, xh: Arr,  # noqa: ANN001
                yh: Arr, gam: float, sd: float | None) -> None:
    """Exact rates from the twist (s02 "Bump camber and bump steer gradients"; s03 "Bump caster")."""
    tw = _twist(X, V, A2)
    w, vC = tw.omega, tw.v_ref
    adot = np.cross(w, a)
    keys = model.steer_axis_keys
    if keys is None or (keys[0] in model.upright_keys and keys[1] in model.upright_keys):
        udot = np.cross(w, u)                       # steering axis fixed in the upright (ball joints)
    else:                                           # e.g. MacPherson: L on the upright, U = strut top on the body
        dL = X.pt(keys[1]) - X.pt(keys[0])
        dv = V.pt(keys[1]) - V.pt(keys[0])
        nL = float(np.linalg.norm(dL))
        udot = (dv - u * float(u @ dv)) / nL
    vP = tw.velocity_at(out.contact_point)
    r = out.rates
    r["camber_per_mm"] = -float(adot @ n) / math.cos(gam) * DEG
    ax, ay = float(a @ xh), float(a @ yh)
    r["toe_per_mm"] = _atan2_rate(ax, ay, float(adot @ xh), float(adot @ yh)) * DEG
    r["caster_per_mm"] = _atan2_rate(-float(u @ xh), float(u @ n), -float(udot @ xh), float(udot @ n)) * DEG
    r["kpi_per_mm"] = _atan2_rate(-float(u @ yh), float(u @ n), -float(udot @ yh), float(udot @ n)) * DEG
    r["wheel_centre_z_per_mm"] = float(vC @ n)
    r["contact_point_velocity_x"], r["contact_point_velocity_y"], r["contact_point_velocity_z"] = map(float, vP)
    r["half_track_rate"] = float(vP @ yh)       # s·v_P·ŷ, bump-scrub slope (upright-fixed point at P)
    r["recession_rate"] = -float(vC @ xh)
    if sd is not None:
        r["damper_length_rate"] = float(V.sc("s_d"))
    out.omega = w
    if A2 is not None:
        add = np.cross(tw.alpha, a) + np.cross(w, adot)   # ä = α × a + ω × (ω × a) (s02)
        azd, azdd = float(adot @ n), float(add @ n)
        g1 = -azd / math.cos(gam)                          # sin γ = −a·n  =>  γ″ = (−ä·n + sin γ γ′²)/cos γ
        r["camber_quadratic"] = 0.5 * (-azdd + math.sin(gam) * g1 * g1) / math.cos(gam) * DEG
        r["toe_quadratic"] = 0.5 * _atan2_curv(ax, ay, float(adot @ xh), float(adot @ yh), float(add @ xh),
                                               float(add @ yh)) * DEG
