"""The body's place over the ground from the four wheels' travel, and every clearance point's height there.

**Static height.** At the design pose (the car with its driver, on the loaded radius) the ground is the vehicle's
design plane n0·r = d0 (``vehicle.model``: fitted through the four static disc contact points), so a body point r is
h = n0·r − d0 above it.

**A pose from four wheel travels** (``support_pose``). Each corner is solved exactly at its wheel-centre travel z (mm,
bump +, relative to the body; the travel driver of ``suspkin.travel``), rack centred. Its tyre is the rigid disc of the
wheel plane with radius R (the loaded radius, less the tyre's extra deflection when that option is on). For a ground
normal n seen from the body, the disc's lowest point P = C + R û (û the in-plane direction closest to −n) is where the
wheel would touch. The ground is the plane under the four P that the body rests on: through three of them with the
fourth on or above it (four wheels on a plane when the travels are consistent; a car whose axles reach their limits at
different roll angles stands on three wheels and the fourth hangs, which is said). Of the two such planes (the car can
rock about either diagonal) the one under the centre of gravity is taken: its projection falls inside the support
triangle. The normal and the contact points depend on each other, so they are iterated to 1e-12 (a few passes). The
body's heave, roll and pitch follow from the plane (ISO 8855: roll + right side down, pitch + nose down).

This is exact rigid-body geometry: no small-angle step, no linearised motion ratio. The heights are the signed
distances of the body points to that plane.

**Tyre deflection** (an option). With the tyre's vertical stiffness k_t, a corner's radius at travel z is
R_L − ΔF/k_t, with ΔF the spring's extra wheel load there: F_w(z) = F_s(z)·MR(z) − F_s0·MR0 by virtual work, F_s the
spring force from the exact damper length (preload from the static corner load), MR = −dL/dz from the solved corner.
A wheel never extends past its unloaded radius. The bump stop and the anti-roll bar are not in this load: the
geometric envelope is the support at the travel limits, not an equilibrium (``loaded`` solves the equilibrium).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin.constants import G_STANDARD
from suspkin.status import Status

Arr = NDArray[np.float64]
CORNERS = ("FL", "FR", "RL", "RR")
AXLE = {"FL": "front", "FR": "front", "RL": "rear", "RR": "rear"}
M = np.diag([1.0, -1.0, 1.0])
#: the assumed tyre vertical stiffness (N/mm) when the car data and the wheel spec give none: the rims library's
#: generic 13 in FS tyre (suspkin/library/rims.yaml fs_13in)
TYRE_KT_DEFAULT = 95.0


@dataclass
class CornerState:
    """One corner solved at a wheel-centre travel (vehicle frame: right corners mirrored)."""

    name: str
    z_mm: float
    ok: bool
    status: str
    q: Arr | None = None
    C: Arr | None = None                       # wheel centre
    a: Arr | None = None                       # outward spin axis (template), vehicle frame
    L: float = math.nan                        # damper length (mm) or NaN
    mr: float = math.nan                       # motion ratio −dL/dz
    message: str = ""


@dataclass
class SupportPose:
    """The body over the ground (body frame): the ground plane n·r = d (n unit, up), the contacts, the corners and
    the radius each wheel had, the wheel that hangs (None when four touch) and the body motion from design."""

    n: Arr
    d: float
    contacts: dict[str, Arr]
    corners: dict[str, CornerState]
    radii: dict[str, float]
    lifted: str | None = None
    lift_mm: float = 0.0
    heave_mm: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    ok: bool = True
    message: str = ""
    tyre_load_N: dict[str, float] = field(default_factory=dict)

    def height(self, r: Arr) -> float:
        """Height of a body point above this ground (mm)."""
        return float(self.n @ np.asarray(r, float) - self.d)

    def transform(self) -> list[float]:
        """Body -> world, row-major 4 x 4, for drawing: the ground normal onto +z, the ground at z = 0."""
        return display_transform(self.n, self.d)


def display_transform(n: Arr, d: float) -> list[float]:
    """Body -> world (row-major 4 x 4): rotate n onto +z and put the plane n·r = d at z = 0 (as the Kinematics view's
    roll poses, ``server.session._vehicle_json``)."""
    n = np.asarray(n, float)
    ez = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, ez)
    s, c = float(np.linalg.norm(v)), float(n @ ez)
    if s < 1e-15:
        R = np.eye(3)
    else:
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + K + K @ K * ((1 - c) / s ** 2)
    T = np.eye(4)
    T[:3, :3] = R
    T[2, 3] = -d
    return [float(x) for x in T.ravel()]


class CarGeometry:
    """The open car's corners for the clearance: one wheel-centre-driven corner model per vehicle corner (the
    vehicle model's own corner, its points in the body frame, right corners on the mirrored template), solved at any
    travel and cached; the design plane, the reference point and the CG station."""

    def __init__(self, vm: Any, cg_x_mm: float | None = None, cg_height_mm: float | None = None) -> None:
        from suspkin.model.corner import build_corner
        self.vm = vm
        self.models: dict[str, Any] = {}
        for nm in CORNERS:
            c = vm.corners.get(nm)
            if c is None:
                raise ValueError(f"the {AXLE[nm]} axle is an axle-level end (solid axle or twist beam): the clearance "
                                 "envelope is built for independent corners")
            self.models[nm] = build_corner(c.model.hardpoints)
        self.n0, self.d0 = np.asarray(vm.n0, float), float(vm.d0)
        self._cache: dict[tuple[str, float], CornerState] = {}
        P = np.array([vm.design_contact(k) for k in CORNERS])
        self.x_front, self.x_rear = float(P[:2, 0].mean()), float(P[2:, 0].mean())
        self.contacts0 = {k: P[i] for i, k in enumerate(CORNERS)}
        x = self.x_rear + 0.5 * (self.x_front - self.x_rear) if cg_x_mm is None else float(cg_x_mm)
        h = 280.0 if cg_height_mm is None else float(cg_height_mm)
        zg = (self.d0 - self.n0[0] * x) / self.n0[2]
        self.cg = np.array([x, 0.0, zg]) + h * self.n0

    def static_height(self, r: Arr) -> float:
        """Height of a body point above the design ground (mm): the car with its driver, on the loaded radius."""
        return float(self.n0 @ np.asarray(r, float) - self.d0)

    def wheel_centre(self, name: str) -> Arr:
        return self.vm.design_wheel_centre(name)

    def corner(self, name: str, z: float) -> CornerState:
        """The corner solved at wheel-centre travel ``z`` (mm, bump +), rack centred; cached."""
        key = (name, round(float(z), 9))
        if key in self._cache:
            return self._cache[key]
        st = self._solve(name, float(z))
        if len(self._cache) > 512:
            self._cache.pop(next(iter(self._cache)))
        self._cache[key] = st
        return st

    def _solve(self, name: str, z: float) -> CornerState:
        from suspkin.travel import solved_line
        model = self.models[name]
        q = None
        msg = ""
        if abs(z) < 1e-12:
            q = model.q0
        else:
            try:
                zs, _d, ends, qs = solved_line(model, 100.0 if abs(z) > 40.0 else 45.0)
                i = int(np.argmin(np.abs(zs - z)))
                r = model.solve(qs[i], wheel_centre_z=z)
                if r.status is Status.OK:
                    q = r.q
                else:
                    msg = f"{r.status.value}"
            except Exception as exc:  # noqa: BLE001 - fall back to a continuation from design
                msg = str(exc)
            if q is None:
                res = model.solve_by_continuation(wheel_centre_z=z)
                if getattr(res, "q", None) is not None and getattr(res, "status", Status.OK) is Status.OK:
                    q = res.q
                else:
                    st = getattr(res, "status", Status.NO_SOLUTION)
                    return CornerState(name, z, False, getattr(st, "value", str(st)),
                                       message=f"{name} does not assemble at {z:+.1f} mm of wheel travel "
                                               f"({getattr(res, 'message', '') or msg})")
        X = model.system.state(q)
        c = self.vm.corners[name]
        C = c.to_vehicle(X.pt("WC"))
        a_t = model.spin_sign * (X.pt("SP") - X.pt("WC"))
        a = c.to_vehicle(a_t / np.linalg.norm(a_t))
        L = X.sc("s_d") if "s_d" in model.system.scalars else math.nan
        return CornerState(name, z, True, "OK", q, C, a, float(L))

    def motion_ratio(self, name: str, z: float, h: float = 0.25) -> float:
        """−dL/dz at travel z by a central difference of exact solves (NaN without a damper)."""
        a, b = self.corner(name, z - h), self.corner(name, z + h)
        if not (a.ok and b.ok) or not (math.isfinite(a.L) and math.isfinite(b.L)):
            return math.nan
        return -(b.L - a.L) / (2 * h)

    def radius(self, name: str) -> float:
        return float(self.models[name].loaded_radius)

    # ------------------------------------------------------------------------------------------- support
    def support_pose(self, travel: Mapping[str, float], radii: Mapping[str, float] | None = None,
                     tyre_load: Mapping[str, float] | None = None) -> SupportPose:
        """The body over the ground with each corner at its wheel-centre travel (module docstring)."""
        cs = {k: self.corner(k, float(travel.get(k, 0.0))) for k in CORNERS}
        R = {k: float((radii or {}).get(k, self.radius(k))) for k in CORNERS}
        bad = [s for s in cs.values() if not s.ok]
        if bad:
            return SupportPose(self.n0.copy(), self.d0, {}, cs, R, ok=False,
                               message="; ".join(s.message for s in bad))
        n = self.n0.copy()
        P: dict[str, Arr] = {}
        d = self.d0
        lifted, lift = None, 0.0
        for _ in range(30):
            P = {k: _disc_low(cs[k].C, cs[k].a, R[k], n) for k in CORNERS}
            n_new, d, lifted, lift = self._plane(P)
            if float(np.linalg.norm(n_new - n)) < 1e-13:
                n = n_new
                break
            n = n_new
        P = {k: _disc_low(cs[k].C, cs[k].a, R[k], n) for k in CORNERS}
        n, d, lifted, lift = self._plane(P)
        sp = SupportPose(n, d, P, cs, R, lifted, lift, tyre_load_N=dict(tyre_load or {}))
        self._motion(sp)
        return sp

    def _plane(self, P: Mapping[str, Arr]) -> tuple[Arr, float, str | None, float]:
        """The support plane under four points (module docstring): (n, d, the hanging corner or None, its gap)."""
        pts = np.array([P[k] for k in CORNERS])
        cands = []
        for j in range(4):
            idx = [i for i in range(4) if i != j]
            a, b, c = pts[idx]
            nn = np.cross(b - a, c - a)
            ln = float(np.linalg.norm(nn))
            if ln < 1e-12:
                continue
            nn = nn / ln
            if nn @ self.n0 < 0:
                nn = -nn
            dd = float(nn @ a)
            gap = float(nn @ pts[j] - dd)
            cands.append((j, nn, dd, gap, idx))
        if not cands:
            return self.n0.copy(), self.d0, None, 0.0
        flat = max(abs(c[3]) for c in cands) < 1e-9
        if flat:                                       # four on one plane: the least-squares plane through them all
            j, nn, dd, gap, idx = min(cands, key=lambda c: abs(c[3]))
            return nn, dd, None, 0.0
        ok = [c for c in cands if c[3] >= -1e-9]
        if not ok:
            ok = cands
        best = None
        for c in ok:
            j, nn, dd, gap, idx = c
            g = self.cg - (float(nn @ self.cg) - dd) * nn          # the CG projected onto the plane
            inside = _in_triangle(g, pts[idx[0]], pts[idx[1]], pts[idx[2]], nn)
            if inside:
                best = c
                break
        if best is None:                              # the CG over the diagonal: the plane that rests lower
            best = max(ok, key=lambda c: c[2])
        j, nn, dd, gap, idx = best
        return nn, dd, CORNERS[j], gap

    def _motion(self, sp: SupportPose) -> None:
        """Heave, roll and pitch of the body from design (ISO 8855, deg) from the ground plane seen from the body."""
        n, n0 = sp.n, self.n0
        roll = math.degrees(math.atan2(n[1], n[2]) - math.atan2(n0[1], n0[2]))
        pitch = math.degrees(math.atan2(-n[0], n[2]) - math.atan2(-n0[0], n0[2]))
        ref = getattr(self.vm, "ref_point", np.zeros(3))
        sp.roll_deg, sp.pitch_deg = roll, pitch
        sp.heave_mm = sp.height(ref) - self.static_height(ref)

    # ------------------------------------------------------------------------------------------- tyre loads
    def wheel_load_change(self, name: str, z: float, spring_rate: float | None, static_N: float,
                          unsprung_kg: float, stop_gap: float | None = None, stop_rate: float | None = None) -> float:
        """The spring's extra wheel load at travel z (N, + more load; module docstring), with the bump stop's force
        beyond its gap (damper mm from ride height) when its rate (N/mm at the damper) is given; 0 without a spring
        rate or a damper."""
        if spring_rate is None or not math.isfinite(spring_rate) or abs(z) < 1e-12:
            return 0.0
        s0, s = self.corner(name, 0.0), self.corner(name, z)
        mr0, mr = self.motion_ratio(name, 0.0), self.motion_ratio(name, z)
        if not (s.ok and math.isfinite(mr0) and math.isfinite(mr) and abs(mr0) > 1e-6):
            return 0.0
        Fs0 = max(static_N - unsprung_kg * G_STANDARD, 0.0) / mr0
        comp = s0.L - s.L
        Fs = Fs0 + spring_rate * comp
        if stop_gap is not None and stop_rate is not None and comp > stop_gap:
            Fs += stop_rate * (comp - stop_gap)
        return Fs * mr - Fs0 * mr0

    def damper_compression(self, name: str, z: float) -> float:
        """Damper compression from ride height at travel z (mm, NaN without a damper)."""
        s0, s = self.corner(name, 0.0), self.corner(name, z)
        return s0.L - s.L if s.ok else math.nan


def _disc_low(C: Arr, a: Arr, R: float, n: Arr) -> Arr:
    """The wheel disc's lowest point along −n (the in-plane direction closest to −n)."""
    u = -n + float(n @ a) * a
    nu = float(np.linalg.norm(u))
    if nu < 1e-12:
        return C - R * n
    return C + R * u / nu


def _in_triangle(p: Arr, a: Arr, b: Arr, c: Arr, n: Arr, tol: float = 1e-9) -> bool:
    """p (on the plane of a, b, c with normal n) inside the triangle (barycentric signs)."""
    s = [float(np.cross(v - u, p - u) @ n) for u, v in ((a, b), (b, c), (c, a))]
    return all(x >= -tol for x in s) or all(x <= tol for x in s)


__all__ = ["AXLE", "CORNERS", "CarGeometry", "CornerState", "SupportPose", "TYRE_KT_DEFAULT", "display_transform"]
