"""The body's pose under a steady braking or lateral acceleration, from the springs, the anti-roll bars, the
suspension's anti geometry and the tyres, and the clearance points' heights there (docs/clearance.md).

Quasi-static equilibrium of the whole car on the vehicle solve (``vehicle.solve.solve_motion``): the unknowns are the
body's heave, roll and pitch; for each the four corners are solved with their tyres on the ground, and

* each corner's vertical tyre load follows from the corner's own equilibrium along its bump motion (virtual work):
  F·v_P + F_u·v_C + F_s·dL/dg + Q_arb = 0, with F the tyre's force at the contact point (v_P the velocity of the
  upright point there per unit of contact height g), F_u the unsprung mass's weight and inertia at the wheel centre,
  F_s the spring force from the exact damper length (preloaded so that the design pose is the static one) and Q_arb
  the bar's torque through its lever (θ_L − θ_R twist). The horizontal tyre forces enter through v_P: that is the anti
  geometry (anti-dive, anti-lift, jacking) exactly, from the solved linkage. An inboard brake reacts its torque on
  the body: its braking force then acts through the wheel centre's velocity v_C instead;
* braking: the axle's share by the brake bias, half per wheel; lateral: each tyre's force in proportion to its load
  (equal friction use);
* the whole car is in equilibrium: the sum of the vertical loads carries the weight, and the moments of the tyre forces
  about the centre of gravity vanish in roll and pitch (Newton on the three unknowns, the Jacobian by differences);
* with the tyre's vertical stiffness k_t each tyre's radius is R_L − ΔF_z/k_t at its own load (solved with the
  pose).

No downforce is included (a car at speed sits lower: say so), and no bump stop (a pose that needs one is flagged by
the travel it reaches). Missing car data takes the generic FS values of ``cardata.ASSUMED`` and every result says so.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.constants import G_STANDARD
from suspkin.ground.cardata import ClearanceCarData
from suspkin.ground.geometry import AXLE, CORNERS, CarGeometry
from suspkin.status import Status

G = G_STANDARD * 1e3            # mm/s^2 (forces in N with masses in kg: m·G_STANDARD)

#: the load cases: (id, label, braking g factor, lateral g factor) of the car data's maximum braking / lateral
CASES: list[tuple[str, str, float, float]] = [
    ("braking", "Maximum braking", 1.0, 0.0),
    ("lateral_left", "Maximum lateral, left turn", 0.0, 1.0),
    ("lateral_right", "Maximum lateral, right turn", 0.0, -1.0),
    ("combined_left", "Braking in a left turn (0.71 of each)", math.sqrt(0.5), math.sqrt(0.5)),
    ("combined_right", "Braking in a right turn (0.71 of each)", math.sqrt(0.5), -math.sqrt(0.5)),
]


@dataclass
class LoadedPose:
    """One load case solved: body motion (heave mm, roll deg, pitch deg), the ground plane seen from the body, tyre
    loads (N) and wheel travels (mm), the point heights (mm), status and notes."""

    case: str
    label: str
    ax_g: float
    ay_g: float
    ok: bool
    motion: dict[str, float] = field(default_factory=dict)
    n: Any = None
    d: float = math.nan
    loads_N: dict[str, float] = field(default_factory=dict)
    travel_mm: dict[str, float] = field(default_factory=dict)
    heights: dict[str, float] = field(default_factory=dict)
    iterations: int = 0
    residual: list[float] = field(default_factory=list)
    message: str = ""
    notes: list[str] = field(default_factory=list)
    pose: Any = None

    def to_dict(self) -> dict[str, Any]:
        return {"case": self.case, "label": self.label, "ax_g": self.ax_g, "ay_g": self.ay_g, "ok": self.ok,
                "motion": dict(self.motion), "loads_N": dict(self.loads_N), "travel_mm": dict(self.travel_mm),
                "heights": dict(self.heights), "iterations": self.iterations, "message": self.message,
                "notes": list(self.notes)}


class _Registry:
    """Tyre load changes per body motion: the LinearTyre callable (the continuation interpolates the radius between
    the start's and the target's registered loads, so every start is consistent)."""

    def __init__(self) -> None:
        self.by: dict[tuple, dict[str, float]] = {}

    @staticmethod
    def key(m: Any) -> tuple:
        return tuple(round(float(np.real(x)), 10) for x in m.vector())

    def __call__(self, name: str, m: Any) -> float:
        return float(self.by.get(self.key(m), {}).get(name, 0.0))


class LoadSolver:
    """The quasi-static solve of one car (module docstring)."""

    def __init__(self, vm: Any, geom: CarGeometry, cd: ClearanceCarData, tyre: bool = True) -> None:
        from suspkin.vehicle import LinearTyre, VehicleMotion, solve_motion
        self._VM, self._solve = VehicleMotion, solve_motion
        self.geom, self.cd, self.tyre_on = geom, cd, bool(tyre)
        self.kt = float(cd["tyre_vertical_stiffness_N_per_mm"])
        self.reg = _Registry()
        self.vm = replace(vm, tyre=LinearTyre(self.kt, self.reg)) if self.tyre_on else vm
        m, ff = cd["mass_kg"], cd["front_weight_fraction"]
        self.m = m
        W = m * G_STANDARD
        self.Fz0 = {"FL": W * ff / 2, "FR": W * ff / 2, "RL": W * (1 - ff) / 2, "RR": W * (1 - ff) / 2}
        self.mu = {k: cd[f"unsprung_mass_{AXLE[k]}_kg"] for k in CORNERS}
        self.k = {k: cd[f"spring_rate_{AXLE[k]}"] for k in CORNERS}
        self.r_cg = np.asarray(geom.cg, float)
        n0 = np.asarray(vm.n0, float)
        x0 = np.array([1.0, 0.0, 0.0]) - n0[0] * n0
        self.x0 = x0 / np.linalg.norm(x0)
        self.y0 = np.cross(n0, self.x0)
        self.n0 = n0
        self.vp0 = solve_motion(self.vm, VehicleMotion())
        if not self.vp0.ok:
            raise ValueError(f"the car does not stand at its design pose: {self.vp0.status.value}")
        self.L0: dict[str, float] = {}
        self.Fs0: dict[str, float] = {}
        for k in CORNERS:
            kin = self._kin(self.vp0, k)
            self.L0[k] = kin["L"]
            Fu = -self.mu[k] * G_STANDARD * n0
            # the design pose is static: the spring preload that carries the static corner load
            self.Fs0[k] = -(self.Fz0[k] + float(Fu @ kin["vC"])) / kin["dL"] if abs(kin["dL"]) > 1e-9 else 0.0

    # ------------------------------------------------------------------------------------------- per corner
    def _kin(self, vp: Any, k: str) -> dict[str, Any]:
        from suspkin.vehicle.outputs import _contact_kin
        sol = vp.corners[k]
        c = self.vm.corners[k]
        S = c.model.system
        P, vP, _om, vC = _contact_kin(self.vm, sol)
        qd = sol.pose.qd["ground_contact"]
        has_d = "s_d" in S.scalars
        L = float(S.state(sol.q).sc("s_d")) if has_d else 0.0
        dL = float(S.velocity_state(qd).sc("s_d")) if has_d else 0.0
        return {"P": P, "vP": vP, "vC": vC, "L": L, "dL": dL, "q": sol.q, "qd": qd}

    def _arb(self, vp: Any) -> dict[str, float]:
        """The bar's generalised force per corner (N per unit contact height)."""
        from suspkin.arb.kinematics import lever_state
        out = {k: 0.0 for k in CORNERS}
        for ax, spec in (self.vm.arbs or {}).items():
            L, R = ("FL", "FR") if ax == "front" else ("RL", "RR")
            st = {}
            for nm in (L, R):
                sol = vp.corners[nm]
                st[nm] = lever_state(spec, self.vm.corners[nm].model, sol.q, sol.pose.qd["ground_contact"])
            if not all(s.ok for s in st.values()):
                continue
            K = spec.stiffness.k_Nmm_per_rad
            tw = st[L].theta - st[R].theta
            out[L] = -K * tw * st[L].rate
            out[R] = K * tw * st[R].rate
        return out

    def _forces(self, vp: Any, motion: Any, ax_g: float, ay_g: float) -> tuple[dict[str, float], dict[str, Any]]:
        """Tyre loads and force vectors per corner at a solved pose (module docstring)."""
        n, _d = self.vm.ground_plane(motion)
        n = np.real(np.asarray(n, complex)).astype(float)
        # the ground's axes seen from the body: the design ground axes turned with the body
        phi, th = math.radians(motion.roll_deg), math.radians(motion.pitch_deg)
        cp, sp, ct, st_ = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th)
        Rm = np.array([[ct, 0, st_], [0, 1, 0], [-st_, 0, ct]]) @ np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
        xg, yg = Rm.T @ self.x0, Rm.T @ self.y0
        acc = (-ax_g * xg + ay_g * yg) * G_STANDARD
        Q = self._arb(vp)
        bf = self.cd["brake_front_fraction"]
        Fz: dict[str, float] = {}
        F: dict[str, Any] = {}
        for k in CORNERS:
            kin = self._kin(vp, k)
            ax = AXLE[k]
            share = bf if ax == "front" else 1.0 - bf
            Fx = -share * self.m * ax_g * G_STANDARD / 2.0
            v_brake = kin["vC"] if self.cd.brake_reaction.get(ax) == "inboard" else kin["vP"]
            Fs = self.Fs0[k] + self.k[k] * (self.L0[k] - kin["L"])
            Fu = -self.mu[k] * (G_STANDARD * n + acc)
            rhs = -(Fx * float(xg @ v_brake) + float(Fu @ kin["vC"]) + Fs * kin["dL"] + Q[k])
            den = float(n @ kin["vP"]) + ay_g * float(yg @ kin["vP"])
            fz = rhs / den
            Fz[k] = fz
            F[k] = {"P": kin["P"], "F": fz * n + Fx * xg + ay_g * fz * yg}
        return Fz, {"F": F, "n": n, "xg": xg, "yg": yg}

    def _residual(self, x: Sequence[float], ax_g: float, ay_g: float, start: Any, dm: float = 0.0
                  ) -> tuple[np.ndarray, Any, dict[str, float], Any]:
        """r(x) = (ΣFz − W, roll moment, pitch moment) at body motion x (heave, roll, pitch), with the tyre radii at
        their own loads (a few secant passes at the same motion)."""
        motion = self._VM(float(x[0]), float(x[1]), float(x[2]))
        key = self.reg.key(motion)
        dF = dict(self.reg.by.get(key) or (self.reg.by.get(self.reg.key(start.motion)) if start is not None else None)
                  or {})
        vp = None
        Fz: dict[str, float] = {}
        last: dict[str, tuple[float, float]] = {}
        for _it in range(8 if self.tyre_on else 1):
            if self.tyre_on:
                self.reg.by[key] = dict(dF)
            vp = self._solve(self.vm, motion, start)
            if not vp.ok:
                raise ArithmeticError(f"the car does not assemble at heave {motion.heave_mm:.1f} mm, roll "
                                      f"{motion.roll_deg:.2f} deg, pitch {motion.pitch_deg:.2f} deg: {vp.status.value}"
                                      + (f" ({vp.placards[0]})" if vp.placards else ""))
            Fz, info = self._forces(vp, motion, ax_g, ay_g)
            if not self.tyre_on:
                break
            worst = 0.0
            new = {}
            for k in CORNERS:
                f = Fz[k] - self.Fz0[k]                     # the load change the tyre should carry
                d_now = dF.get(k, 0.0)
                g = f - d_now                               # g(ΔF) = f(ΔF) − ΔF = 0
                if k in last and abs(d_now - last[k][0]) > 1e-9:
                    slope = (g - last[k][1]) / (d_now - last[k][0])
                else:
                    kw = self.k[k] * 1.0
                    slope = -1.0 - kw / self.kt
                slope = min(slope, -0.2)
                last[k] = (d_now, g)
                new[k] = d_now - g / slope
                worst = max(worst, abs(g) / self.kt)
            if worst < 1e-4:
                break
            dF = new
        F = info["F"]
        W = (self.m - dm) * G_STANDARD          # dm: a mass taken out at the CG's station (the driver)
        Mv = np.zeros(3)
        for k in CORNERS:
            Mv += np.cross(F[k]["P"] - self.r_cg, F[k]["F"])
        r = np.array([sum(Fz.values()) - W, float(Mv @ info["xg"]) * 1e-3, float(Mv @ info["yg"]) * 1e-3])
        return r, vp, Fz, info

    # ------------------------------------------------------------------------------------------- solve
    def solve(self, case: str, label: str, ax_g: float, ay_g: float, x0: Sequence[float] | None = None,
              J0: np.ndarray | None = None, tol: Sequence[float] = (0.5, 0.05, 0.05), dm: float = 0.0
              ) -> tuple[LoadedPose, Any]:
        """Equilibrium at a steady acceleration (braking ax_g > 0, lateral ay_g: + a left turn). Returns the pose
        and the Jacobian for the next case."""
        x = np.array(x0 if x0 is not None else self._guess(ax_g, ay_g), float)
        h = np.array([0.2, 0.02, 0.02])
        out = LoadedPose(case, label, ax_g, ay_g, False)
        start = self.vp0
        try:
            r, vp, Fz, info = self._residual(x, ax_g, ay_g, start, dm)
            J = J0
            it = 0
            for it in range(1, 25):
                if np.all(np.abs(r) < np.asarray(tol)):
                    break
                if J is None or it % 6 == 0:
                    J = np.zeros((3, 3))
                    for j in range(3):
                        xp = x.copy()
                        xp[j] += h[j]
                        J[:, j] = (self._residual(xp, ax_g, ay_g, vp, dm)[0] - r) / h[j]
                dx = -np.linalg.solve(J, r)
                lim = np.array([15.0, 1.5, 1.5])               # a step at most this far (mm, deg, deg)
                sc = float(np.max(np.abs(dx) / lim))
                if sc > 1.0:
                    dx = dx / sc
                xn = x + dx
                rn, vpn, Fzn, infon = self._residual(xn, ax_g, ay_g, vp, dm)
                # Broyden's update keeps the chord Jacobian close between the full ones
                J = J + np.outer((rn - r) - J @ dx, dx) / float(dx @ dx)
                x, r, vp, Fz, info = xn, rn, vpn, Fzn, infon
            out.iterations = it
            out.residual = [float(v) for v in r]
            out.ok = bool(np.all(np.abs(r) < np.asarray(tol) * 4))
            if not out.ok:
                out.message = (f"the equilibrium did not converge (residual {r[0]:.1f} N, {r[1]:.2f} N m, "
                               f"{r[2]:.2f} N m)")
        except (ArithmeticError, np.linalg.LinAlgError) as exc:
            out.message = str(exc)
            return out, None
        motion = self._VM(float(x[0]), float(x[1]), float(x[2]))
        n, d = self.vm.ground_plane(motion)
        out.n = np.real(np.asarray(n, complex)).astype(float)
        out.d = float(np.real(d))
        out.pose = vp
        out.motion = {"heave_mm": float(x[0]), "roll_deg": float(x[1]), "pitch_deg": float(x[2])}
        out.loads_N = {k: float(v) for k, v in Fz.items()}
        from suspkin.vehicle.outputs import corner_outputs
        for k in CORNERS:
            o = corner_outputs(vp, k, gradients=False)
            out.travel_mm[k] = float(o.get("bump_wc_mm", math.nan))
        lift = [k for k, v in Fz.items() if v < 0]
        if lift:
            out.notes.append(f"{', '.join(lift)} would need a negative tyre load: that wheel lifts and the pose is not "
                             "a four-wheel equilibrium (the clearance shown is the limit before the lift)")
        return out, J

    def _guess(self, ax_g: float, ay_g: float) -> np.ndarray:
        return np.zeros(3)


def no_driver_pose(vm: Any, geom: CarGeometry, cd: ClearanceCarData, points: Sequence[Any], tyre: bool = True
                   ) -> LoadedPose:
    """The car at rest without its driver (FS Rules 2026 T8.2.4): the driver's mass (car data, else 75 kg assumed)
    taken out at the centre of gravity's station, the springs and tyres finding the new pose. Each point's height."""
    solver = LoadSolver(vm, geom, cd, tyre)
    dm = cd["driver_mass_kg"]
    lp, _J = solver.solve("no_driver", f"without the {dm:g} kg driver", 0.0, 0.0, dm=dm)
    if lp.ok:
        for p in points:
            lp.heights[p.id] = float(lp.n @ np.asarray(p.xyz, float) - lp.d)
    return lp


def loaded_poses(vm: Any, geom: CarGeometry, cd: ClearanceCarData, points: Sequence[Any], tyre: bool = True,
                 cases: Sequence[str] | None = None, travel: Mapping[str, Mapping[str, Any]] | None = None
                 ) -> list[LoadedPose]:
    """Every load case (``CASES``) at the car data's maximum braking and lateral acceleration, each point's height
    there, and a note where a corner goes past its travel (a bump stop would carry it there)."""
    solver = LoadSolver(vm, geom, cd, tyre)
    ab, ay = cd["max_braking_g"], cd["max_lateral_g"]
    out: list[LoadedPose] = []
    J = None
    for cid, label, fb, fl in CASES:
        if cases is not None and cid not in cases:
            continue
        turn = "left turn" if fl > 0 else "right turn"
        lab = (f"{ab * fb:.2g} g braking" if not fl else f"{ay * abs(fl):.2g} g lateral, {turn}" if not fb else
               f"{ab * fb:.2g} g braking with {ay * abs(fl):.2g} g lateral, {turn}")
        lp, Jn = solver.solve(cid, lab, ab * fb, ay * fl, J0=J)
        J = Jn if Jn is not None else J
        if lp.ok:
            for p in points:
                lp.heights[p.id] = float(lp.n @ np.asarray(p.xyz, float) - lp.d)
            for k, z in lp.travel_mm.items():
                t = (travel or {}).get(AXLE[k]) or {}
                lo, hi = t.get("design_range") or (None, None)
                if hi is not None and z > hi + 0.05:
                    lp.notes.append(f"{k} reaches {z:.1f} mm of bump, past its {hi:.1f} mm travel: the bump stop or the "
                                    "damper's end would carry it (not modelled here)")
                elif lo is not None and z < lo - 0.05:
                    lp.notes.append(f"{k} reaches {-z:.1f} mm of rebound, past its {-lo:.1f} mm travel")
        out.append(lp)
    return out


__all__ = ["CASES", "LoadSolver", "LoadedPose", "loaded_poses", "no_driver_pose"]
