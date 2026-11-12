"""The vehicle-model extensions in one place: elastokinematics (``dynamics.elasto``), the steering system
(``dynamics.steering``), aero maps (``dynamics.aeromap``) and the road under the wheels (``dynamics.road``), with the
small hooks the model, the build and the run logging call (``model.Model.evaluate`` / ``step``, ``build.build_car``,
``simulate.simulate``).

Compliance state. ``State.cl`` holds what the compliance of the next step needs from this one: the four corners'
compliance toe and camber (rad, from their loads in the template frames: Fx, Fy, Fz, Mx, the spin torque on the
upright, Mz; [0:8]), the two subframe roll angles of the chassis twist (rad; [8:10]), the rack force (N; [10]) and
the twist's bump offsets y_W θ with the second derivatives of the damper length and the ARB angle there ([11:23]).
It is None at the start of a run (the first step is rigid).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.elasto import Elasto, build_elasto
from suspkin.dynamics.model import _cross
from suspkin.dynamics.steering import SteeringSystem, build_steering

Arr = NDArray[np.float64]
NAMES = ("FL", "FR", "RL", "RR")
CL_N = 23
SIDE = np.array([1.0, -1.0, 1.0, -1.0])
MIRROR = np.array([[1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, 1.0], [1.0, -1.0, 1.0]])      # polar: M f
AXIAL = np.array([[1.0, 1.0, 1.0], [-1.0, 1.0, -1.0], [1.0, 1.0, 1.0], [-1.0, 1.0, -1.0]])      # axial: −M m
EZ = np.array([0.0, 0.0, 1.0])
_AX = np.array([0, 0, 1, 1])
#: the compliance state is refreshed every UPDATE_EVERY steps (2 ms at the 1 ms step): the elastic modes of the links,
#: the steering and the chassis are far above the vehicle's, so a quasi-static compliance lagging 2 ms changes the
#: runs by less than the step's own error, and it keeps a compliant run near real time
UPDATE_EVERY = 2

#: channels logged by ``log`` (unit, description); registered into ``simulate.CHANNELS``
EXTRA_CHANNELS: dict[str, tuple[str, str]] = {
    "rack_force": ("N", "force of the front linkages on the rack (+ toward +y)"),
    "steering_torque": ("N m", "steering-wheel torque the driver applies (+ to the left)"),
    "steering_angle": ("deg", "steering-wheel angle from the rack and the C-factor (+ left)"),
    "rack_compliance": ("mm", "rack travel from the steering compliance (rack force / steering stiffness)"),
    "chassis_twist": ("deg", "chassis twist: front subframe roll minus rear"),
    "ride_height_front": ("mm", "front ride-height change at the axle line, above the road"),
    "ride_height_rear": ("mm", "rear ride-height change at the axle line, above the road"),
    "aero_balance": ("-", "share of the downforce on the front axle"),
    "aero_ClA": ("m²", "live ClA from the aero map"),
    "aero_CdA": ("m²", "live CdA from the aero map"),
    "aero_cop_x": ("m", "centre of pressure behind the front axle line"),
    "aero_pitch": ("deg", "aero pitch from the two ride heights (nose down +)"),
}
for _n in NAMES:
    EXTRA_CHANNELS[f"compliance_steer_{_n}"] = ("deg", f"{_n} compliance steer (toe-in +)")
    EXTRA_CHANNELS[f"compliance_camber_{_n}"] = ("deg", f"{_n} compliance camber (top out +)")
    EXTRA_CHANNELS[f"road_z_{_n}"] = ("mm", f"road height under the {_n} wheel")
for _n in NAMES[:2]:
    EXTRA_CHANNELS[f"rack_force_{_n}"] = ("N", f"{_n} linkage's share of the rack force")


def _rot_small(a: Arr, toe: Arr, cam: Arr) -> Arr:
    """Spin axes a (4, 3) turned by the compliance toe and camber (rad; module docstring of ``elasto``): toe about the
    vertical, camber about the wheel's heading h ≈ (a_y, −a_x, 0). First order in the angles (below 0.5° the
    second-order terms are under 4e-5 of the angle) and in the axis' vertical component."""
    ax, ay, az = a[:, 0], a[:, 1], a[:, 2]
    k1, k2 = SIDE * toe, SIDE * cam
    out = np.empty_like(a)
    out[:, 0] = ax + k1 * ay + k2 * ax * az
    out[:, 1] = ay - k1 * ax + k2 * ay * az
    out[:, 2] = az - k2 * (ay * ay + ax * ax)
    return out


@dataclass
class VehicleExt:
    """Steering system (or None), compliance (or None) and logging state."""

    steering: SteeringSystem | None
    elasto: Elasto | None
    info: dict[str, Any] = field(default_factory=dict)
    _last: tuple[float, float] = (-1.0, 0.0)

    # ------------------------------------------------------------------ hooks in Model.evaluate
    def rack(self, st: Any) -> float:
        """The rack travel the corner maps see (mm): the input plus the steering compliance's travel."""
        el, cl = self.elasto, st.cl
        if el is None or cl is None or not math.isfinite(el.k_steer):
            return st.rack
        return st.rack + float(cl[10]) / el.k_steer * 1e3

    def apply(self, e: dict[str, Arr], st: Any) -> None:
        """Compliance steer and camber on the spin axes, chassis twist on the element lengths (in place)."""
        el, cl = self.elasto, st.cl
        if el is None or cl is None:
            return
        if el.corners is not None:
            toe, cam = cl[0:4], cl[4:8]
            e["a"] = _rot_small(e["a"], toe, cam)
            e["toe"] = e["toe"] + toe
            e["camber"] = e["camber"] + cam
            e["c_toe"], e["c_cam"] = toe, cam
        if el.twist is not None:
            dy, d2L, d2t = cl[11:15], cl[15:19], cl[19:23]
            Ls, ths = e["L_s"], e["th_s"]
            e["L"] = e["L"] - (Ls - 0.5 * d2L * dy) * dy
            e["L_s"] = Ls - d2L * dy
            e["th"] = e["th"] - (ths - 0.5 * d2t * dy) * dy
            e["th_s"] = ths - d2t * dy

    # ------------------------------------------------------------------ hook at the end of Model.step
    def update(self, p: Any, st: Any, ev: dict[str, Any], inp: Any, n: Any, dt: float) -> None:
        """The compliance state for the next step from this step's loads (``n.cl``). Plain float arithmetic: the
        arrays are 4 long, where a numpy call costs more than the arithmetic."""
        el = self.elasto
        if el is None:
            return
        if st.cl is not None and int(round(st.t / dt)) % UPDATE_EVERY:
            return                                          # n.cl is the copy of st.cl: held for this step
        R = st.R
        T_out = self.t_out(p, ev, inp)
        cl = np.zeros(CL_N)
        Fx, Fy, Fz = (np.asarray(ev[k], float) for k in ("Fx", "Fy", "Fz"))
        Mx, Mz = np.asarray(ev["Mx"], float), np.asarray(ev["Mz"], float)
        xw, yw, nw = ev["x_w"], ev["y_w"], ev["n"]
        F_b = (Fx[:, None] * xw + Fy[:, None] * yw + Fz[:, None] * nw) @ R
        M_b = (Mx[:, None] * xw + Mz[:, None] * nw) @ R
        e = ev["e"]
        sn = n.s.tolist()
        if el.corners is not None:
            FB, MB, A = F_b.tolist(), M_b.tolist(), e["a"].tolist()
            RP = (ev["rhoP"] + p.r_cg - e["W"]).tolist()
            To = T_out.tolist()
            L = []
            for c in range(4):
                fx, fy, fz = FB[c]
                rx, ry, rz = RP[c]
                mx, my, mz = MB[c]
                mx, my, mz = mx + ry * fz - rz * fy, my + rz * fx - rx * fz, mz + rx * fy - ry * fx   # at W
                ax, ay, az = A[c]
                k = mx * ax + my * ay + mz * az + To[c]           # free spin removed, the reacted torque added
                mx, my, mz = mx - k * ax, my - k * ay, mz - k * az
                if c % 2:                                         # right corners: forces M f, couples −M m
                    L.append([fx, -fy, fz, -mx, my, -mz])
                else:
                    L.append([fx, fy, fz, mx, my, mz])
            toe, cam = el.corners.angles_list(sn, L)
            cl[0:4], cl[4:8] = toe, cam
        if el.twist is not None:
            tw = el.twist
            Q = ((ev["F_sp"] + ev["F_dm"] + ev["F_bs"] + ev["F_ds"]) * ev["Ls"] + ev["Q_arb"]).tolist()
            y = e["W"][:, 1].tolist()
            t0 = st.cl[8:10].tolist() if st.cl is not None else [0.0, 0.0]
            thf = t0[0] + (-(y[0] * Q[0] + y[1] * Q[1]) - tw.K[0] * t0[0]) / tw.J[0]
            thr = t0[1] + (-(y[2] * Q[2] + y[3] * Q[3]) - tw.K[1] * t0[1]) / tw.J[1]
            d2L, d2t = tw.second_list(sn)
            cl[8], cl[9] = thf, thr
            cl[11:15] = [y[0] * thf, y[1] * thf, y[2] * thr, y[3] * thr]
            cl[15:19], cl[19:23] = d2L, d2t
        if self.steering is not None and math.isfinite(el.k_steer):
            q, _ = self.steering.rack_force(p, st, ev, T_out, ev["ud"][0:3], self.rack(st), F_b, M_b)
            cl[10] = q
        n.cl = cl

    @staticmethod
    def t_out(p: Any, ev: dict[str, Any], inp: Any) -> Arr:
        """Spin torque reacted on each upright (N m): hub-motor drive and outboard brakes."""
        T = np.zeros(4)
        if p.powertrain.outboard:                           # as the model's T_out (hub motors on the upright)
            T = T + np.asarray(inp.drive, float)
        if p.brakes.outboard:
            T = T + np.asarray(ev["T_brake"], float)
        return T

    # ------------------------------------------------------------------ logging (simulate)
    def log(self, logged: dict[str, list[Any]], model: Any, st: Any, ev: dict[str, Any], inp: Any) -> None:
        p = model.p
        e = ev["e"]
        rk = self.rack(st)
        if self.steering is not None:
            q, parts = self.steering.rack_force(p, st, ev, self.t_out(p, ev, inp), ev.get("ud", np.zeros(14))[0:3], rk)
            t0, r0 = self._last
            rate = (st.rack - r0) / (st.t - t0) if 0 <= t0 < st.t else 0.0
            self._last = (st.t, st.rack)
            logged["rack_force"].append(q)
            logged["steering_torque"].append(self.steering.wheel_torque(q, rate))
            logged["steering_angle"].append(self.steering.wheel_angle_deg(st.rack))
            logged["rack_force_FL"].append(float(parts[0]))
            logged["rack_force_FR"].append(float(parts[1]))
        else:
            for k in ("rack_force", "steering_torque", "steering_angle", "rack_force_FL", "rack_force_FR"):
                logged[k].append(0.0)
        logged["rack_compliance"].append(rk - st.rack)
        cl = st.cl
        el = self.elasto
        tw = math.degrees(float(cl[8] - cl[9])) if (cl is not None and el is not None and el.twist is not None) else 0.0
        logged["chassis_twist"].append(tw)
        ct, cc = e.get("c_toe", np.zeros(4)), e.get("c_cam", np.zeros(4))
        for i, nm in enumerate(NAMES):
            logged[f"compliance_steer_{nm}"].append(math.degrees(float(ct[i])))
            logged[f"compliance_camber_{nm}"].append(math.degrees(float(cc[i])))
        log_aero(logged, model, ev)
        Pw = ev["Pw"]
        zr = model.road.at(Pw[:, 0], Pw[:, 1])[0] if model.road.profile is not None else np.zeros(4)
        for i, nm in enumerate(NAMES):
            logged[f"road_z_{nm}"].append(float(zr[i]) * 1e3)


#: KPIs of the extensions for run comparisons (key, unit, label), appended to ``runs.KPIS``
EXT_KPIS = (("steering_torque_max_Nm", "N m", "peak steering-wheel torque"), ("rack_force_max_N", "N", "peak rack force"),
            ("compliance_steer_max_deg", "deg", "peak front compliance steer"),
            ("chassis_twist_max_deg", "deg", "peak chassis twist"), ("aero_balance_mean", "-", "mean aero balance"),
            ("dFz_rms_FL_N", "N", "RMS tyre-load variation FL"), ("dFz_rms_RL_N", "N", "RMS tyre-load variation RL"),
            ("heave_rms", "mm", "RMS heave"), ("pitch_rms", "deg", "RMS pitch"),
            ("body_resonance_FL_hz", "Hz", "body resonance (FL)"), ("wheel_hop_FL_hz", "Hz", "wheel hop (FL)"))


def summary(c: dict[str, Arr], window: Arr | None = None) -> dict[str, Any]:
    """Run KPIs of the extension channels over the KPI window: peak steering-wheel torque and rack force, peak front
    compliance steer and chassis twist, the mean aero balance while there is downforce."""
    if "steering_torque" not in c or not len(c["steering_torque"]):
        return {}
    w = np.ones(len(c["steering_torque"]), bool) if window is None else window
    out: dict[str, Any] = {"steering_torque_max_Nm": float(np.max(np.abs(c["steering_torque"][w]))),
                           "rack_force_max_N": float(np.max(np.abs(c["rack_force"][w]))),
                           "compliance_steer_max_deg": float(max(np.max(np.abs(c["compliance_steer_FL"][w])),
                                                                 np.max(np.abs(c["compliance_steer_FR"][w])))),
                           "chassis_twist_max_deg": float(np.max(np.abs(c["chassis_twist"][w])))}
    on = w & (c["downforce"] > 1.0) if "downforce" in c else w & False
    out["aero_balance_mean"] = float(np.mean(c["aero_balance"][on])) if on.any() else None
    return out


def log_aero(logged: dict[str, list[Any]], model: Any, ev: dict[str, Any]) -> None:
    p = model.p
    Df, Dr, Dd = ev["aero"]
    dh_f, dh_r = ev["dh"]
    L = float(p.x_axle[0] - p.x_axle[1])
    if model.road.profile is not None and not (p.aero.rh_front is not None or getattr(p.aero, "table", None) is not None):
        # the model left the road out of the ride heights (the aero does not use them): above the road here
        pa = ev["Ww"][:, :2].reshape(2, 2, 2).mean(1)
        za, _ = model.road.at(pa[:, 0], pa[:, 1])
        dh_f, dh_r = dh_f - float(za[0]), dh_r - float(za[1])
    last = getattr(p.aero, "last", None) or {}
    bal = last.get("balance", p.aero.front_split)
    logged["ride_height_front"].append(dh_f * 1e3)
    logged["ride_height_rear"].append(dh_r * 1e3)
    logged["aero_balance"].append(float(Df / (Df + Dr)) if (Df + Dr) > 1e-6 else float(bal))
    logged["aero_ClA"].append(float(last.get("ClA", p.aero.ClA)))
    logged["aero_CdA"].append(float(last.get("CdA", p.aero.CdA)))
    logged["aero_cop_x"].append((1.0 - (float(Df / (Df + Dr)) if (Df + Dr) > 1e-6 else float(bal))) * L)
    logged["aero_pitch"].append(math.degrees((dh_r - dh_f) / L))


def log_hook(logged: dict[str, list[Any]], model: Any, st: Any, ev: dict[str, Any], inp: Any) -> None:
    """Append one sample of every ``EXTRA_CHANNELS`` channel (zeros where a feature is off)."""
    x = getattr(model.p, "ext", None)
    if x is not None:
        x.log(logged, model, st, ev, inp)
        return
    for k in EXTRA_CHANNELS:
        if not k.startswith(("ride_height", "aero_")):
            logged[k].append(0.0)
    log_aero(logged, model, ev)


# ------------------------------------------------------------------------------------------- build
def attach(setup: Any, params: Any, maps: Any, use_cache: bool = True) -> dict[str, Any]:
    """Attach the extensions to compiled ``params`` (aero map, steering system, compliance); returns info for the
    car's report."""
    from suspkin.dynamics.aeromap import build_aero, summary
    L = float(params.x_axle[0] - params.x_axle[1])
    params.aero = build_aero(setup, params.aero, L)
    info: dict[str, Any] = {"aero": summary(params.aero)}
    steering = None
    if maps.front.has_rack and len(maps.rack) >= 3:
        steering = build_steering(setup, maps, float(params.K_arb[0]))
        info["steering"] = {"c_factor_mm_per_rev": steering.c_factor * 1e3, "rack_friction_N": steering.friction,
                            "power_assist": steering.assist, "positive_rack_steers": "left" if steering.sigma > 0
                            else "right"}
    elasto = build_elasto(setup, params, maps, use_cache=use_cache)
    if elasto is not None:
        info["compliance"] = {"enabled": True, **elasto.info}
    else:
        info["compliance"] = {"enabled": False}
    params.ext = VehicleExt(steering, elasto, info) if (steering is not None or elasto is not None) else None
    return info


def kingpin_summary(setup: Any) -> dict[str, float]:
    """Front kingpin geometry at the design pose (engine): caster, KPI, scrub radius, mechanical trail and the
    tie-rod steering arm."""
    from suspkin.dynamics.steering import hand_rack_force, kingpin_geometry
    g = kingpin_geometry(setup.front_file)
    arm = hand_rack_force(g, np.zeros(3))["arm_m"]
    return {"caster_deg": g["caster_deg"], "kpi_deg": g["kpi_deg"], "scrub_radius_mm": g["scrub_radius_mm"],
            "trail_mm": g["trail_mm"], "steering_arm_mm": arm * 1e3}


__all__ = ["CL_N", "EXTRA_CHANNELS", "VehicleExt", "attach", "kingpin_summary", "log_hook"]
