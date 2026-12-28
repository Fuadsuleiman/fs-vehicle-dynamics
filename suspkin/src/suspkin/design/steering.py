"""Ackermann from a target: where the outer tie-rod point (TRO) must be for a wanted Ackermann percentage at full
lock (s04, s08).

The question a designer asks is "we want 150 % Ackermann at 23.4 mm of rack: where do the steering points go?". The
answer here moves only TRO on the upright (the rack point TRI stays where the rack is) and solves, with the exact
corner model at every trial:

* %Ackermann at the stated rack travel = the target (``outputs.steering``, angles from straight ahead);
* one more condition, the ``keep`` option, because two coordinates of TRO in plan are free:
  ``ratio`` the steering rate on centre (deg of road wheel per mm of rack) stays as it is, so the steering feels
  the same around straight ahead; ``inner`` the inner wheel reaches a stated angle at full lock; ``arm`` the
  steering-arm length (TRO to the kingpin axis) stays as it is; ``lateral`` TRO moves sideways only (one unknown);
* the bump steer at ride height stays as it is, by trimming TRO's height (``keep_bump_steer``).

Method: a damped Newton iteration on the two plan coordinates with a finite-difference Jacobian (each residual is a
handful of exact pose solves, about 30 ms), the height trimmed by bracketing and bisection between the passes. A
trial that does not assemble at the stated lock is treated as far from the target, so the search stays on the side
where the linkage works. The result reports the lock before and after (``outputs.lock``) with the over-centre margin,
because a high Ackermann percentage always brings the inner wheel's linkage close to its toggle.

Coordinates are returned in the car's frame (ISO 8855, left wheel) and in the hardpoint file's own CAD frame, left and
right, ready to type into CAD.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field, replace
from typing import Any, Callable

import numpy as np

from suspkin.model.corner import build_corner
from suspkin.outputs.lock import LockAnalysis, lock_analysis
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.steering import steer_state

KEEP = ("ratio", "inner", "arm", "lateral")


class SteeringDesignError(ValueError):
    """A request the designer cannot take (user-facing)."""


@dataclass
class AckermannDesign:
    """``design_ackermann`` result. Points in mm; ``*_cad`` in the hardpoint file's own frame and units."""

    ok: bool
    message: str
    target_pct: float
    rack_travel_mm: float
    keep: str
    achieved_pct: float
    tro_before: list[float]
    tro_after: list[float]
    tro_before_cad: list[float]
    tro_after_cad: list[float]
    tro_after_cad_right: list[float]
    move_mm: list[float]                 # car frame: forward, left, up
    move_length_mm: float
    bump_steer_before_deg_per_m: float
    bump_steer_after_deg_per_m: float
    arm_length_before_mm: float
    arm_length_after_mm: float
    arm_angle_before_deg: float          # steering arm from straight back/forward toward the car centreline, in plan
    arm_angle_after_deg: float
    tie_rod_length_before_mm: float
    tie_rod_length_after_mm: float
    before: dict[str, Any] = field(default_factory=dict)
    after: dict[str, Any] = field(default_factory=dict)
    cad_axes: str = ""
    notes: list[str] = field(default_factory=list)
    evaluations: int = 0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _left(hf: Any) -> Any:
    cs = [c for c in hf.corners.values() if c.side == "left"] or list(hf.corners.values())
    return cs[0]


def _model(hf: Any, tro: np.ndarray) -> Any:
    hp = _left(hf)
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    pts["TRO"] = np.asarray(tro, float)
    return build_corner(replace(hp, points=pts))


def _bump_steer(model: Any, h: float = 5.0) -> float:
    """Toe change per metre of bump at ride height (deg/m), central difference over ±h mm."""
    p1 = solve_pose(model, rack_travel=0.0, wheel_centre_z=h)
    p0 = solve_pose(model, rack_travel=0.0, wheel_centre_z=-h)
    if not (p1.ok and p0.ok):
        return math.nan
    return (p1.wheel().toe_deg - p0.wheel().toe_deg) / (2.0 * h) * 1000.0


def _arm(P: dict[str, np.ndarray], tro: np.ndarray) -> tuple[float, float]:
    """Steering-arm length in plan (TRO to the kingpin axis at TRO's height) and its angle from the car's
    longitudinal axis toward the centreline (deg; + = the arm points inboard)."""
    lbj, ubj = np.asarray(P["LBJ"], float), np.asarray(P["UBJ"], float)
    dz = ubj[2] - lbj[2]
    t = (tro[2] - lbj[2]) / dz if abs(dz) > 1e-9 else 0.0
    kp = lbj + t * (ubj - lbj)
    dx, dy = tro[0] - kp[0], tro[1] - kp[1]
    length = math.hypot(dx, dy)
    ang = math.degrees(math.atan2(-dy, abs(dx))) if length > 1e-9 else 0.0
    return length, ang


def _lock_summary(la: LockAnalysis) -> dict[str, Any]:
    f = la.full
    return {"rack_mm": f.rack_mm, "inner_deg": f.inner_deg, "outer_deg": f.outer_deg, "ackermann_pct": f.ackermann_pct,
            "radius_outer_m": f.radius_outer_m, "circle_kerb_m": f.circle_kerb_m,
            "on_centre_deg_per_mm": la.on_centre_deg_per_mm, "over_centre_rack_mm": la.over_centre_rack_mm,
            "over_centre_margin_mm": la.over_centre_margin_mm,
            "rows": [{"rack_mm": r.rack_mm, "inner_deg": r.inner_deg, "outer_deg": r.outer_deg,
                      "ackermann_pct": r.ackermann_pct, "ok": r.ok} for r in la.rows]}


def design_ackermann(hf: Any, target_pct: float, rack_travel: float, wheelbase: float, track: float,
                     keep: str = "ratio", inner_deg: float | None = None, keep_bump_steer: bool = True,
                     tyre_width: float | None = None, c_factor: float | None = None, tol_pct: float = 0.05,
                     max_move: float = 150.0, progress: Callable[[float, str], None] | None = None) -> AckermannDesign:
    """Solve TRO of the front hardpoint file ``hf`` for ``target_pct`` % Ackermann at ``rack_travel`` mm of rack
    (module docstring). ``wheelbase`` and ``track`` (contact points) in mm. ``keep`` one of ``KEEP``; ``inner_deg`` is
    the inner wheel angle wanted at full lock for ``keep='inner'``."""
    if keep not in KEEP:
        raise SteeringDesignError(f"keep must be one of {', '.join(KEEP)}")
    if not (math.isfinite(target_pct) and -200.0 <= target_pct <= 400.0):
        raise SteeringDesignError("the Ackermann target must be between -200 and 400 %")
    if not (math.isfinite(rack_travel) and 2.0 <= rack_travel <= 150.0):
        raise SteeringDesignError("the rack travel each way must be between 2 and 150 mm")
    if keep == "inner" and not (inner_deg is not None and 5.0 <= float(inner_deg) <= 60.0):
        raise SteeringDesignError("give the inner wheel angle at full lock, between 5 and 60 deg")
    hp = _left(hf)
    if "TRO" not in hp.points or "TRI" not in hp.points:
        raise SteeringDesignError("the front corner has no tie rod points (TRO, TRI)")
    tro0 = np.asarray(hp.points["TRO"], float)
    tri = np.asarray(hp.points["TRI"], float)
    m0 = _model(hf, tro0)
    if "rack_travel" not in m0.drivers:
        raise SteeringDesignError("the front corner has no rack steering")
    P0 = m0.system.all_points(m0.q0)
    s00 = steer_state(m0, 0.0, 0.0, wheelbase)
    if s00.status.name != "OK":
        raise SteeringDesignError(f"the corner does not solve at ride height ({s00.status.value})")
    rate0 = 0.5 * (s00.ddelta_left_per_mm + s00.ddelta_right_per_mm)
    bs0 = _bump_steer(m0)
    arm0, ang0 = _arm(P0, tro0)
    n_eval = [0]
    L = float(wheelbase)

    def measure(tro: np.ndarray) -> tuple[float, float, float, float]:
        """(Ackermann % at the lock, on-centre rate, inner angle at the lock, arm length); NaN where it does not solve."""
        n_eval[0] += 1
        try:
            m = _model(hf, tro)
            st = steer_state(m, rack_travel, 0.0, L)
            if st.status.name != "OK" or not math.isfinite(st.ackermann_pct):
                return math.nan, math.nan, math.nan, math.nan
            sz = steer_state(m, 0.0, 0.0, L)
            d0 = sz.delta_left_deg
            dl, dr = st.delta_left_deg - d0, st.delta_right_deg + d0
            inner = max(abs(dl), abs(dr))
            return st.ackermann_pct, 0.5 * (sz.ddelta_left_per_mm + sz.ddelta_right_per_mm), inner, _arm(P0, tro)[0]
        except Exception:  # noqa: BLE001 - a trial geometry that does not build is simply far from the target
            return math.nan, math.nan, math.nan, math.nan

    def residual(v: np.ndarray, dz: float) -> np.ndarray:
        tro = tro0 + np.array([v[0], v[1], dz]) if keep != "lateral" else tro0 + np.array([0.0, v[0], dz])
        a, rate, inner, arm = measure(tro)
        if not math.isfinite(a):
            return np.full(1 if keep == "lateral" else 2, 1e3)
        r1 = (a - target_pct) / 10.0
        if keep == "lateral":
            return np.array([r1])
        if keep == "ratio":
            r2 = (rate - rate0) / rate0 * 100.0
        elif keep == "inner":
            r2 = (inner - float(inner_deg)) * 2.0          # type: ignore[arg-type]
        else:
            r2 = (arm - arm0) / max(arm0, 1.0) * 100.0
        return np.array([r1, r2])

    def newton(v0: np.ndarray, dz: float, iters: int = 14) -> tuple[np.ndarray, float]:
        v = np.asarray(v0, float).copy()
        r = residual(v, dz)
        cost = float(r @ r)
        for _ in range(iters):
            if cost < (tol_pct / 10.0) ** 2:
                break
            n = len(v)
            J = np.zeros((len(r), n))
            h = 0.25
            for j in range(n):
                e = np.zeros(n)
                e[j] = h
                rp = residual(v + e, dz)
                J[:, j] = (rp - r) / h
            try:
                step = np.linalg.lstsq(J, -r, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
            nrm = float(np.linalg.norm(step))
            if nrm > 12.0:                                   # trust region: at most 12 mm a step
                step *= 12.0 / nrm
            lam = 1.0
            improved = False
            for _ in range(6):
                vn = np.clip(v + lam * step, -max_move, max_move)
                rn = residual(vn, dz)
                cn = float(rn @ rn)
                if cn < cost:
                    v, r, cost, improved = vn, rn, cn, True
                    break
                lam *= 0.5
            if not improved:
                break
        return v, cost

    def trim_height(v: np.ndarray, dz: float) -> float:
        """TRO height change that restores the bump steer (bracket outward from the current trim, then bisect)."""
        if not keep_bump_steer or not math.isfinite(bs0):
            return dz

        def f(z: float) -> float:
            tro = tro0 + (np.array([v[0], v[1], z]) if keep != "lateral" else np.array([0.0, v[0], z]))
            try:
                return _bump_steer(_model(hf, tro)) - bs0
            except Exception:  # noqa: BLE001
                return math.nan
        f0 = f(dz)
        if not math.isfinite(f0) or abs(f0) < 0.02:
            return dz
        for w in (2.0, 5.0, 10.0, 20.0):
            for a, b in ((dz - w, dz), (dz, dz + w)):
                fa, fb = f(a), f(b)
                if math.isfinite(fa) and math.isfinite(fb) and fa * fb <= 0:
                    for _ in range(14):
                        mid = 0.5 * (a + b)
                        fm = f(mid)
                        if not math.isfinite(fm):
                            break
                        if fa * fm <= 0:
                            b, fb = mid, fm
                        else:
                            a, fa = mid, fm
                    return 0.5 * (a + b)
        return dz

    # starting guesses: where the arm is now, then inboard / outboard and fore / aft moves (the target may be on the
    # far side of parallel steer from the current geometry)
    seeds2 = [(0.0, 0.0), (-10.0, -30.0), (-25.0, -40.0), (0.0, -20.0), (10.0, 20.0), (0.0, 30.0), (-40.0, -50.0)]
    seeds1 = [(0.0,), (-20.0,), (-45.0,), (20.0,), (45.0,)]
    best_v: np.ndarray | None = None
    best_cost, dz = math.inf, 0.0
    seeds = seeds1 if keep == "lateral" else seeds2
    for i, sd in enumerate(seeds):
        if progress is not None:
            progress(0.05 + 0.6 * i / len(seeds), "Searching for the tie-rod point")
        v, cost = newton(np.array(sd, float), 0.0)
        if cost < best_cost:
            best_v, best_cost = v, cost
        if best_cost < (tol_pct / 10.0) ** 2:
            break
    assert best_v is not None
    v = best_v
    for k in range(3):                                       # trim the height for bump steer, re-solve the plan position
        if progress is not None:
            progress(0.7 + 0.08 * k, "Keeping the bump steer")
        dz_new = trim_height(v, dz)
        if abs(dz_new - dz) < 0.01:
            dz = dz_new
            break
        dz = dz_new
        v, best_cost = newton(v, dz)
    tro1 = tro0 + (np.array([v[0], v[1], dz]) if keep != "lateral" else np.array([0.0, v[0], dz]))
    a1, _rate1, _inner1, arm1 = measure(tro1)
    ok = math.isfinite(a1) and abs(a1 - target_pct) <= max(10.0 * tol_pct, 0.5) and best_cost < 0.05
    notes: list[str] = []
    m1 = _model(hf, tro1)
    if progress is not None:
        progress(0.95, "Checking the lock")
    la0 = lock_analysis(m0, L, track, rack_travel, c_factor, tyre_width)
    try:
        la1 = lock_analysis(m1, L, track, rack_travel, c_factor, tyre_width)
        after = _lock_summary(la1)
        notes += la1.notes
    except Exception as exc:  # noqa: BLE001
        after, ok = {}, False
        notes.append(f"the new geometry does not solve over the rack travel ({exc})")
    from suspkin.forces.structure import CadFrame
    cf = CadFrame.from_file(hf)
    mirror = np.array([1.0, -1.0, 1.0])
    ax = hf.conventions.get("cad_axes") if isinstance(getattr(hf, "conventions", None), dict) else None
    cad_axes = (f"CAD axes: forward {ax.get('forward')}, up {ax.get('up')}" if isinstance(ax, dict)
                else ("The file's frame is the car frame: x forward, y left, z up" if cf.name == "ISO8855"
                      else f"File frame {cf.name}"))
    if ok:
        msg = (f"{round(a1, 1) + 0.0:.1f} % Ackermann at {rack_travel:g} mm of rack with the outer tie-rod point moved "
               f"{float(np.linalg.norm(tro1 - tro0)):.1f} mm.")
    elif math.isfinite(a1):
        msg = (f"The target was not reached: the closest geometry found gives {a1:.1f} % at {rack_travel:g} mm of "
               f"rack. Try another 'keep' option, a shorter rack travel or a lower target.")
    else:
        msg = "No geometry was found that steers to the stated rack travel. Try a shorter rack travel or a lower target."
    if after.get("over_centre_margin_mm") is not None and after["over_centre_margin_mm"] < 0.15 * rack_travel:
        notes.append("High Ackermann puts the inner wheel's linkage close to its toggle: fit a solid rack stop at the "
                     "stated travel and check the result on the car.")
    if after and math.isfinite(after.get("radius_outer_m", math.nan)) and math.isfinite(la0.full.radius_outer_m) \
            and after["radius_outer_m"] > la0.full.radius_outer_m * 1.05:
        notes.append(f"The turning radius grows from {la0.full.radius_outer_m:.2f} m to {after['radius_outer_m']:.2f} m: "
                     "more Ackermann means the outer wheel turns less, and the outer wheel sets the circle.")
    notes.append("Check the new point against the rim, the brake caliper and the upright in CAD: suspkin moves the "
                 "point, it does not check that an arm can be built there.")
    return AckermannDesign(
        ok=bool(ok), message=msg, target_pct=float(target_pct), rack_travel_mm=float(rack_travel), keep=keep,
        achieved_pct=float(a1) if math.isfinite(a1) else math.nan,
        tro_before=[float(x) for x in tro0], tro_after=[float(x) for x in tro1],
        tro_before_cad=[float(x) for x in cf.point(tro0)], tro_after_cad=[float(x) for x in cf.point(tro1)],
        tro_after_cad_right=[float(x) for x in cf.point(tro1 * mirror)],
        move_mm=[float(x) for x in (tro1 - tro0)], move_length_mm=float(np.linalg.norm(tro1 - tro0)),
        bump_steer_before_deg_per_m=float(bs0), bump_steer_after_deg_per_m=float(_bump_steer(m1)),
        arm_length_before_mm=float(arm0), arm_length_after_mm=float(arm1) if math.isfinite(arm1) else math.nan,
        arm_angle_before_deg=float(ang0), arm_angle_after_deg=float(_arm(P0, tro1)[1]),
        tie_rod_length_before_mm=float(np.linalg.norm(tro0 - tri)), tie_rod_length_after_mm=float(np.linalg.norm(tro1 - tri)),
        before=_lock_summary(la0), after=after, cad_axes=cad_axes, notes=notes, evaluations=n_eval[0])


__all__ = ["AckermannDesign", "KEEP", "SteeringDesignError", "design_ackermann"]
