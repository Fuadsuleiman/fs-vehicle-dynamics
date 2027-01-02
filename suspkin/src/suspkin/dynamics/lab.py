"""Setup lab: how the car answers to a setup change, solved at once on the full model (docs/setup_lab.md).

The lab takes a dynamics setup and a handful of changes (springs, front and rear anti-roll bars, mass, CG, grip,
aero, brake bias) and solves the car quasi-statically over a sweep of lateral acceleration at one speed
(``qss.QuasiStatic``: the simulation's own model with the exact corner kinematics, the MF tyre and the aero, in
equilibrium under the d'Alembert loads). Two setups solved side by side are the app's A and B.

Per setup it returns

* the attitude over the sweep: roll, pitch, heave, wheel travel, damper travel, camber to ground, wheel loads, bar
  twist and torque, each tyre's utilisation of its friction ellipse;
* the handling diagram: the slip angle each axle needs for its share of the lateral force (both wheels of an axle at
  one slip angle, static toe and Ackermann left out), found by bisection on the MF pure-lateral curve at each wheel's
  load and inclination. Front minus rear slip angle is the understeer angle, its slope against a_y in the linear
  range the understeer gradient (deg/g, + = understeer);
* the limit: the largest a_y at which every tyre is inside its ellipse (``QuasiStatic.feasible``), the axle that
  gets there first (front = the car pushes, rear = it is loose) and the utilisation of the other axle there;
* the usual numbers: roll gradient (secant at ``ref_g``), lateral load transfer split (front share of the left to
  right wheel-load difference at ``ref_g``), roll stiffness from springs and bars, ride frequencies, the wheel that
  lifts first, and optionally the braking and traction limits at the same speed with the pitch per g.

Anti-roll bars are given the way a setup engineer thinks of them: the roll stiffness each bar adds to its axle,
N·m per degree of body roll (``lab.arb_front_Nm_per_deg``, ``lab.arb_rear_Nm_per_deg``). With bar geometry in the
setup that becomes the bar's own rate through its exact lever kinematics; without geometry the lab takes a linear
lever (``NOMINAL_ARB_RATE`` deg of bar twist per mm of wheel travel), which gives the same roll stiffness, load
transfer and attitude: only the bar's own rate and twist then depend on the lever assumed, and are marked so.

``arb_for_targets`` solves the two bars for a wanted roll gradient and load transfer split (Newton on the full
model, the Jacobian by finite differences).

Everything is quasi-steady: the attitude the car settles to at each acceleration. Transient overshoot, damping and
the driver are the time-domain simulation's (``dynamics.simulate``); the lab says so.
"""
from __future__ import annotations

import math
import threading
from collections import OrderedDict
from typing import Any, Callable, Mapping

import numpy as np

from suspkin.dynamics.model import G, euler_from_R

Arr = Any
NAMES = ("FL", "FR", "RL", "RR")
#: assumed bar lever when a setup has no ARB geometry: degrees of bar twist per mm of wheel travel
NOMINAL_ARB_RATE = 0.5

#: the knobs of the lab: id -> (setup key or lab key, label, unit, lower, upper, step)
KNOBS: "OrderedDict[str, tuple[str, str, str, float, float, float]]" = OrderedDict([
    ("spring_front", ("springs.front.rate_N_per_mm", "Front spring rate", "N/mm", 10.0, 150.0, 0.5)),
    ("spring_rear", ("springs.rear.rate_N_per_mm", "Rear spring rate", "N/mm", 10.0, 150.0, 0.5)),
    ("arb_front", ("lab.arb_front_Nm_per_deg", "Front anti-roll bar", "N m/deg", 0.0, 1500.0, 5.0)),
    ("arb_rear", ("lab.arb_rear_Nm_per_deg", "Rear anti-roll bar", "N m/deg", 0.0, 1500.0, 5.0)),
    ("heave_front", ("springs.front.heave_rate_N_per_mm", "Front heave spring, at the wheel", "N/mm", 0.0, 300.0, 1.0)),
    ("heave_rear", ("springs.rear.heave_rate_N_per_mm", "Rear heave spring, at the wheel", "N/mm", 0.0, 300.0, 1.0)),
    ("mass", ("mass.total_kg", "Mass with driver", "kg", 150.0, 450.0, 1.0)),
    ("cg_height", ("mass.cg_height_mm", "CG height", "mm", 150.0, 450.0, 1.0)),
    ("front_weight", ("mass.front_weight_fraction", "Front weight share", "%", 35.0, 65.0, 0.1)),
    ("grip", ("lab.grip", "Tyre grip scale", "", 0.5, 1.5, 0.01)),
    ("cla", ("aero.ClA_m2", "Downforce, ClA", "m2", 0.0, 6.0, 0.05)),
    ("aero_front", ("aero.front_split", "Aero balance, front share", "%", 20.0, 70.0, 0.5)),
    ("brake_bias", ("brakes.bias_front", "Brake bias, front share", "%", 40.0, 85.0, 0.5)),
    # offered only with a tyre file that has inflation-pressure terms (``has_pressure_terms``)
    ("pressure", ("tyre.pressure_kPa", "Tyre pressure", "kPa", 30.0, 300.0, 1.0)),
])
_PERCENT = {"front_weight", "aero_front", "brake_bias"}

#: knobs that change the geometry itself, through the car's alignment adjusters (camber shims, push or pullrod
#: length): id -> (axle, alignment target, label, unit, lower, upper, step). The dynamics here cannot apply them: the
#: server solves the adjusters on the Kinematics car and hands the lab a setup on that geometry (server.lab), the
#: way an alignment sweep of the Simulation does. Each new value costs a fresh set of corner maps (seconds, then
#: cached), so the app offers them as typed fields, not sliders.
GEO_KNOBS: "OrderedDict[str, tuple[str, str, str, str, float, float, float]]" = OrderedDict([
    ("camber_front", ("front", "camber_deg", "Front static camber", "deg", -6.0, 3.0, 0.1)),
    ("camber_rear", ("rear", "camber_deg", "Rear static camber", "deg", -6.0, 3.0, 0.1)),
    ("ride_front", ("front", "ride_height_mm", "Front ride height, from the design position", "mm", -30.0, 30.0, 0.5)),
    ("ride_rear", ("rear", "ride_height_mm", "Rear ride height, from the design position", "mm", -30.0, 30.0, 0.5)),
])


class LabError(ValueError):
    """A lab request that cannot be solved (user-facing)."""


# ----------------------------------------------------------------------------------------------- building the car

_lock = threading.Lock()
_probe_cache: "OrderedDict[tuple, tuple[list[float], list[bool]]]" = OrderedDict()
_car_cache: "OrderedDict[tuple, Any]" = OrderedDict()


def _freeze(x: Any) -> Any:
    if isinstance(x, Mapping):
        return tuple(sorted((str(k), _freeze(v)) for k, v in x.items()))
    if isinstance(x, (list, tuple)):
        return tuple(_freeze(v) for v in x)
    return x


def _geo_key(setup: Any) -> tuple:
    """Identity of the geometry and bar levers of a setup (the files' paths and times, the ARB geometry and rate)."""
    out: list[Any] = []
    for f in (setup.front_file, setup.rear_file):
        try:
            st = f.stat()
            out.append((str(f), st.st_mtime_ns, st.st_size))
        except OSError:
            out.append((str(f), 0, 0))
    for ax in ("front", "rear"):
        out.append((str(setup.get(f"arb.{ax}.geometry")), str(setup.get(f"arb.{ax}.rate_deg_per_mm"))))
    return tuple(out)


def _with_levers(setup: Any) -> tuple[Any, list[bool]]:
    """The setup with a bar lever on both axles: its own geometry or rate, else the nominal linear lever. Returns the
    setup and, per axle, whether the lever is the assumed one."""
    ch: dict[str, Any] = {}
    assumed = []
    for ax in ("front", "rear"):
        geo, rate = setup.get(f"arb.{ax}.geometry"), setup.get(f"arb.{ax}.rate_deg_per_mm")
        nominal = geo in (None, "") and rate in (None, "")
        assumed.append(bool(nominal))
        if nominal:
            ch[f"arb.{ax}.rate_deg_per_mm"] = NOMINAL_ARB_RATE
    return (setup.with_values(ch) if ch else setup), assumed


def _twist_per_roll(setup: Any) -> tuple[list[float], list[bool]]:
    """Bar twist per unit of body roll (deg/deg) on each axle, from a probe build with a unit bar, cached."""
    from suspkin.dynamics.build import build_car
    s, assumed = _with_levers(setup)
    key = _geo_key(s)
    with _lock:
        hit = _probe_cache.get(key)
    if hit is not None:
        return hit
    probe = s.with_values({"arb.front.at_bar_Nm_per_deg": 1.0, "arb.rear.at_bar_Nm_per_deg": 1.0})
    car = _build(probe)
    tpr = [float(x) for x in car.info["arb_twist_per_roll"]]
    with _lock:
        _probe_cache[key] = (tpr, assumed)
        while len(_probe_cache) > 8:
            _probe_cache.popitem(last=False)
    return tpr, assumed


def _build(s: Any) -> Any:
    """``build_car`` with its one expected failure said in words the user can act on: a car that does not settle on
    its springs (a spring rate or a mass out of proportion, a ride height the travel cannot reach) is a setup to
    fix, not an internal error."""
    from suspkin.dynamics.build import build_car
    try:
        return build_car(s)
    except RuntimeError as exc:
        why = " ".join(str(exc).split()).rstrip(".") or type(exc).__name__
        raise LabError("This car's model cannot be built with these values: it does not come to rest on its "
                       f"springs ({why}). Check the spring rates, the mass and the ride heights in the Simulation "
                       "tab's setup; the Setup lab and Lap time use that setup.") from None


#: the MF 6.1 coefficients that carry the inflation pressure
PRESSURE_COEFFS = ("PPX1", "PPX2", "PPX3", "PPX4", "PPY1", "PPY2", "PPY3", "PPY4", "PPY5", "PPZ1", "PPZ2", "PPMX1",
                   "PFZ1")
_tir_pressure: dict[tuple, bool] = {}


def has_pressure_terms(setup: Any) -> bool:
    """True when the setup's tyre file can answer to inflation pressure: an MF 6.1 file (``tyre.mf61``) with a
    nominal pressure and at least one pressure coefficient. An MF 5.2 file has none; an MF 6.1 file fitted at one
    pressure has the model but nothing in it."""
    from suspkin.tyre import load_tir
    p = setup.resolve_path(setup.get("tyre.file"))
    if p is None:
        return False
    try:
        st = p.stat()
        key = (str(p), st.st_mtime_ns, st.st_size)
    except OSError:
        return False
    with _lock:
        hit = _tir_pressure.get(key)
    if hit is None:
        try:
            tf = load_tir(p, accept_mf61=True)
            nom = tf.params.get("NOMPRES")
            hit = (str(tf.tyre_model) == "MF61" and isinstance(nom, float) and nom > 1000.0
                   and any(isinstance(tf.params.get(k), float) and tf.params.get(k) != 0.0 for k in PRESSURE_COEFFS))
        except Exception:  # noqa: BLE001 - a file that does not load is reported where the car is built
            hit = False
        with _lock:
            _tir_pressure[key] = bool(hit)
            while len(_tir_pressure) > 16:
                _tir_pressure.pop(next(iter(_tir_pressure)))
    return bool(hit)


def resolve(setup: Any, changes: Mapping[str, Any]) -> tuple[Any, dict[str, Any]]:
    """Apply lab changes (knob ids or setup keys) to a setup. Returns the changed setup and what was resolved:
    ``{bar_Nm_per_deg: [f, r], twist_per_roll: [f, r], lever_assumed: [f, r]}``."""
    real: dict[str, Any] = {}
    lab: dict[str, float] = {}
    for k, v in changes.items():
        key = KNOBS[k][0] if k in KNOBS else k
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise LabError(f"'{k}' must be a finite number")
        v = float(v)
        if k in KNOBS:
            _key, label, unit, lo, hi, _step = KNOBS[k]
            if not lo - 1e-9 <= v <= hi + 1e-9:
                raise LabError(f"{label} must be between {lo:g} and {hi:g} {unit}".rstrip())
            if k in _PERCENT:
                v = v / 100.0
        if key.startswith("lab."):
            lab[key] = v
        else:
            real[key] = v
    if "tyre.pressure_kPa" in real and not has_pressure_terms(setup):
        raise LabError("Tyre pressure cannot be changed with this tyre file: it has no inflation pressure terms (an "
                       "MF 6.1 file with pressure coefficients has them).")
    if "lab.grip" in lab:
        real["tyre.LMUX"] = float(setup.get("tyre.LMUX")) * lab["lab.grip"]
        real["tyre.LMUY"] = float(setup.get("tyre.LMUY")) * lab["lab.grip"]
    s = setup.with_values(real) if real else setup
    info: dict[str, Any] = {}
    bars = {ax: lab.get(f"lab.arb_{ax}_Nm_per_deg") for ax in ("front", "rear")}
    if any(v is not None for v in bars.values()):
        s, assumed = _with_levers(s)
        tpr, _ = _twist_per_roll(s)
        ch = {}
        for i, ax in enumerate(("front", "rear")):
            if bars[ax] is None:
                continue
            if tpr[i] <= 1e-9:
                raise LabError(f"the {ax} bar's lever does not move with roll: check its geometry")
            ch[f"arb.{ax}.at_bar_Nm_per_deg"] = bars[ax] / tpr[i] ** 2
        s = s.with_values(ch)
        info = {"twist_per_roll": tpr, "lever_assumed": assumed}
    return s, info


def lab_car(setup: Any, changes: Mapping[str, Any]) -> tuple[Any, dict[str, Any]]:
    """The built car of a setup with lab changes (a small cache of recent builds)."""
    from suspkin.dynamics.build import build_car
    s, info = resolve(setup, changes)
    key = (_geo_key(s), _freeze(s.values))
    with _lock:
        car = _car_cache.get(key)
        if car is not None:
            _car_cache.move_to_end(key)
    if car is None:
        car = _build(s)
        with _lock:
            _car_cache[key] = car
            while len(_car_cache) > 12:
                _car_cache.popitem(last=False)
    return car, info


def knob_values(setup: Any) -> dict[str, Any]:
    """The knobs with the setup's own values: ``[{id, label, unit, min, max, step, value}]`` and the base car's
    summary. A bar value is the roll stiffness the setup's bar adds (0 without a bar)."""
    car, _ = lab_car(setup, {})
    out = []
    kphi_arb = [float(x) for x in car.info["k_phi_arb_Nm_per_deg"]]
    for kid, (key, label, unit, lo, hi, step) in KNOBS.items():
        if kid == "pressure":
            tyre = car.params.tyre
            if not has_pressure_terms(setup):              # no pressure terms in the file: no knob
                continue
            v = float(tyre.p) / 1e3
            rng = getattr(tyre, "pressure_range", None)
            lo, hi = (rng[0] / 1e3, rng[1] / 1e3) if rng else (round(0.5 * v), round(1.6 * v))
            out.append({"id": kid, "label": label, "unit": unit, "min": min(lo, v), "max": max(hi, v), "step": step,
                        "value": round(v, 3), "typed": True, "group": "tyre",
                        "note": ("The file's fitted range" if rng else "No fitted range in the file: half to 1.6 "
                                 "times its pressure") + f", {min(lo, v):g} to {max(hi, v):g} kPa."})
            continue
        if key == "lab.arb_front_Nm_per_deg":
            v = kphi_arb[0]
        elif key == "lab.arb_rear_Nm_per_deg":
            v = kphi_arb[1]
        elif key == "lab.grip":
            v = 1.0
        else:
            try:
                v = float(setup.get(key) or 0.0)
            except KeyError:                               # a key older setups do not have: the heave springs
                v = 0.0
            if kid in _PERCENT:
                v *= 100.0
        out.append({"id": kid, "label": label, "unit": unit, "min": lo, "max": max(hi, v), "step": step,
                    "value": round(v, 4)})
    return {"knobs": out}


# ----------------------------------------------------------------------------------------------- the solve

def _axle_slip(tyre: Any, mirror: Any, Fz: Any, gamma: Any, idx: tuple[int, int], F_req: float) -> tuple[float, bool]:
    """Slip angle magnitude (deg) at which the two wheels ``idx`` of an axle give the lateral force ``F_req`` (N,
    model frame) together, both at one slip angle; (angle, saturated)."""
    if abs(F_req) < 1e-6:
        return 0.0, False
    fz = np.array([max(float(Fz[i]), 0.0) for i in idx])
    g = np.array([float(mirror[i] * gamma[i]) for i in idx])
    m = np.array([float(mirror[i]) for i in idx])

    def force(a: float) -> float:
        y = tyre.fy0(fz, m * a, g)["Fy0"]
        return float(np.sum(m * y))
    # which sign of the slip angle gives a force of the wanted sign (the tyre's own convention decides)
    sgn = 1.0 if (force(0.02) - force(-0.02)) * F_req > 0 else -1.0
    grid = np.linspace(0.0, 0.35, 36)
    vals = np.array([force(sgn * a) for a in grid]) * math.copysign(1.0, F_req)
    need = abs(F_req)
    k = int(np.argmax(vals))
    if vals[k] < need:
        return math.degrees(float(grid[k])), True
    j = int(np.argmax(vals[: k + 1] >= need))
    lo, hi = (float(grid[j - 1]) if j > 0 else 0.0), float(grid[j])
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        if force(sgn * mid) * math.copysign(1.0, F_req) >= need:
            hi = mid
        else:
            lo = mid
    return math.degrees(0.5 * (lo + hi)), False


def _point(q: Any, V: float, ax: float, ay: float, z0: float) -> dict[str, Any] | None:
    r = q.solve(V, ax, ay)
    if not r.get("ok"):
        return None
    st, ev = r["state"], r["ev"]
    phi, th, _psi = euler_from_R(st.R)
    p = q.p
    x_f, x_r = q.x_axle
    L = x_f - x_r
    Fy_f = q.M * ay * (q.x_cg - x_r) / L
    Fy_r = q.M * ay - Fy_f
    af, sat_f = _axle_slip(p.tyre, p.tyre_mirror, r["Fz"], r["gamma"], (0, 1), Fy_f)
    ar, sat_r = _axle_slip(p.tyre, p.tyre_mirror, r["Fz"], r["gamma"], (2, 3), Fy_r)
    u = np.asarray(r["utilisation"], float)
    u = np.where(np.isfinite(u), u, 9.99)
    return {"ay_g": ay / G, "ax_g": ax / G, "roll_deg": math.degrees(phi), "pitch_deg": math.degrees(th),
            "heave_mm": (float(st.X[2]) - z0) * 1e3,
            "Fz": [float(x) for x in r["Fz"]], "travel_mm": [float(x) * 1e3 for x in st.s],
            "damper_mm": [float(x) * 1e3 for x in ev["comp"]],
            "camber_deg": [math.degrees(float(x)) for x in r["gamma"]],
            "util": [float(x) for x in u], "arb_torque_Nm": [float(x) for x in np.atleast_1d(ev["T_arb"])],
            "arb_twist_deg": [math.degrees(float(x)) for x in np.atleast_1d(ev["tw"])],
            "slip_front_deg": af, "slip_rear_deg": ar, "sat_front": sat_f, "sat_rear": sat_r,
            "understeer_deg": af - ar, "drive_ok": bool(r.get("drive_ok", True)),
            "fx_N": [float(x) for x in r["fx"]], "cap_x_N": [float(x) for x in r["cap_x"]]}


def yaw_moment_diagram(q: Any, pts: list[dict[str, Any]], V: float, beta_max_deg: float = 8.0,
                       delta_max_deg: float = 12.0, n: int = 13) -> dict[str, Any]:
    """Yaw moment diagram (Milliken's MMM, constant speed): the lateral acceleration and the yaw moment of the car
    held at a body slip angle β and a front steer angle δ, over a grid of both.

    Each tyre's lateral force is the MF pure-lateral force at its own slip angle, load and inclination. The slip
    angle of wheel i at (x_i, y_i) from the CG is δ_i − atan((V sin β + x_i r) / (V cos β − y_i r)) with the yaw
    rate of the steady path r = a_y / V. Loads and inclinations are the quasi-static sweep's (``pts``) at the
    lateral acceleration the forces give, mirrored for a right turn, so load transfer, roll camber and aero are the
    full model's; the acceleration is found by fixed-point iteration (the loads depend on it). Both front wheels
    steer by δ (static toe and Ackermann left out, as in the handling diagram); the tyres' aligning moments and
    aligning moments are left out. With a braking or driving acceleration held through the sweep, each wheel
    carries the longitudinal force of the quasi-static solve (brake bias, driven wheels) and its lateral force is
    scaled by the room that force leaves in the friction ellipse, sqrt(1 − (F_x / F_x,max)²).

    Signs (ISO 8855): δ and a_y positive to the left, β positive when the car's velocity points left of its nose,
    N positive when it turns the nose left. A stable car has dN/dβ > 0 (the moment turns the nose into the
    velocity).

    The diagram is drawn on the steady path (r = a_y / V), which at low speed is dominated by the yaw-rate term.
    The two derivatives reported with it are the classical ones at straight running (r = 0): the control moment
    dN/dδ (the front axle's cornering stiffness times its distance to the CG) and the static directional stability
    dN/dβ (b C_r − a C_f: positive when the rear axle's stiffness moment is the larger)."""
    p = q.p
    tyre, m = p.tyre, np.asarray(p.tyre_mirror, float)
    fxt = np.array([pt.get("fx_N", [0.0] * 4) for pt in pts], float)                 # held braking or driving force
    # an axle's longitudinal force is shared equally by its two wheels (brakes, a differential, hub motors without
    # torque vectoring): a left to right difference would be a yaw moment of the controller's, not the chassis's
    fxt[:, 0:2] = fxt[:, 0:2].mean(axis=1, keepdims=True)
    fxt[:, 2:4] = fxt[:, 2:4].mean(axis=1, keepdims=True)
    cxt = np.maximum(np.array([pt.get("cap_x_N", [1.0] * 4) for pt in pts], float), 1e-9)
    ayt = np.array([pt["ay_g"] for pt in pts]) * G
    Fzt = np.array([pt["Fz"] for pt in pts], float)                                  # (k, 4)
    gt = np.radians(np.array([pt["camber_deg"] for pt in pts], float)) * m[None, :]  # tyre-frame inclination
    x_f, x_r = q.x_axle
    xs = np.array([x_f, x_f, x_r, x_r], float) - q.x_cg
    tf, tr = float(q.car.info["track_front_m"]), float(q.car.info["track_rear_m"])
    ys = np.array([tf / 2, -tf / 2, tr / 2, -tr / 2])
    swap = np.array([1, 0, 3, 2])

    def lateral(i: int, fz: Arr, a: Arr, g: Arr) -> Arr:
        return m[i] * np.asarray(tyre.fy0(fz, m[i] * a, g)["Fy0"], float)
    one = np.array([float(Fzt[0, 0])])
    sgn = 1.0 if float(lateral(0, one, np.array([0.02]), np.zeros(1))[0]) > 0 else -1.0

    def evaluate(B: Arr, D: Arr, path: bool) -> tuple[Arr, Arr, float]:
        """(a_y, N, last change of a_y) at slip angles B and steer D; ``path``: yaw rate of the steady path
        r = a_y / V (the diagram), else r = 0 (the car pointed and steered on a straight: the derivatives)."""
        steer = np.stack((D, D, np.zeros_like(D), np.zeros_like(D)))                 # (4, N)
        ay = np.zeros_like(B)
        Fy = np.zeros((4, B.size))
        Fx = np.zeros((4, B.size))
        step = math.inf
        for _ in range(60):
            r = ay / V if path else np.zeros_like(ay)
            left = ay >= 0
            mag = np.clip(np.abs(ay), 0.0, float(ayt[-1]))
            tot = np.zeros_like(B)
            for i in range(4):
                k = int(swap[i])
                fz = np.where(left, np.interp(mag, ayt, Fzt[:, i]), np.interp(mag, ayt, Fzt[:, k]))
                g = np.where(left, np.interp(mag, ayt, gt[:, i]), np.interp(mag, ayt, gt[:, k]))
                slip = steer[i] - np.arctan2(V * np.sin(B) + xs[i] * r, V * np.cos(B) - ys[i] * r)
                # the braking or driving force the wheel already carries takes its share of the friction ellipse
                Fx[i] = np.where(left, np.interp(mag, ayt, fxt[:, i]), np.interp(mag, ayt, fxt[:, k]))
                cap = np.where(left, np.interp(mag, ayt, cxt[:, i]), np.interp(mag, ayt, cxt[:, k]))
                room = np.sqrt(np.clip(1.0 - (Fx[i] / cap) ** 2, 0.0, 1.0))
                Fy[i] = lateral(i, np.maximum(fz, 0.0), sgn * slip, g) * room
                tot += Fy[i] * np.cos(steer[i]) + Fx[i] * np.sin(steer[i])
            new = tot / q.M
            step = float(np.max(np.abs(new - ay)))
            ay = ay + 0.5 * (new - ay)
            if step < 1e-3:
                break
        N = np.zeros_like(B)
        for i in range(4):                               # N = x F_y,body - y F_x,body of each wheel
            N += xs[i] * (Fy[i] * np.cos(steer[i]) + Fx[i] * np.sin(steer[i])) \
                - ys[i] * (Fx[i] * np.cos(steer[i]) - Fy[i] * np.sin(steer[i]))
        return ay, N, step
    betas = np.radians(np.linspace(-beta_max_deg, beta_max_deg, n))
    deltas = np.radians(np.linspace(-delta_max_deg, delta_max_deg, n))
    B, D = (g.ravel() for g in np.meshgrid(betas, deltas, indexing="ij"))
    ay, N, step = evaluate(B, D, True)
    # the classical derivatives at straight running (r = 0), by central differences of 0.25 deg
    h = math.radians(0.25)
    ay0, N0, _ = evaluate(np.array([h, -h, 0.0, 0.0]), np.array([0.0, 0.0, h, -h]), False)
    ayg = (ay / G).reshape(n, n)
    Nn = N.reshape(n, n)
    stab = float(N0[0] - N0[1]) / 0.5                    # N m per deg of body slip
    ctrl = float(N0[2] - N0[3]) / 0.5                    # N m per deg of steer
    c_axle = [float(q.M * (ay0[2] - ay0[3]) / 0.5), float(-q.M * (ay0[0] - ay0[1]) / 0.5)]   # Y_delta, -Y_beta (N/deg)
    # the largest lateral acceleration the car holds in trim (N = 0), along the lines of constant steer
    trim = 0.0
    for jd in range(n):
        col, acc = Nn[:, jd], ayg[:, jd]
        for ib in range(n - 1):
            if col[ib] == 0.0 or col[ib] * col[ib + 1] < 0:
                t = 0.0 if col[ib] == col[ib + 1] else col[ib] / (col[ib] - col[ib + 1])
                trim = max(trim, abs(float(acc[ib] + t * (acc[ib + 1] - acc[ib]))))
    k = int(np.argmax(ayg))
    L = float(x_f - x_r)
    return {"beta_deg": [float(math.degrees(x)) for x in betas], "delta_deg": [float(math.degrees(x)) for x in deltas],
            "ay_g": [[float(v) for v in row] for row in ayg], "N_Nm": [[float(v) for v in row] for row in Nn],
            "stability_Nm_per_deg": stab, "control_Nm_per_deg": ctrl, "ay_trim_g": trim,
            "front_cornering_stiffness_N_per_deg": c_axle[0], "total_cornering_stiffness_N_per_deg": c_axle[1],
            "static_margin_pct": 100.0 * stab / (c_axle[1] * L) if c_axle[1] > 0 else math.nan,
            "ay_peak_g": float(ayg.ravel()[k]), "N_at_peak_Nm": float(Nn.ravel()[k]),
            "N_scale_Nm": q.M * G * L, "converged": bool(step < 1e-2), "speed_mps": V}


def _limit(q: Any, V: float, f: Callable[[float], bool], hi: float) -> float:
    """Largest acceleration in [0, hi] with ``f`` true: 0.25 g steps up, then 7 bisections (about 0.004 g)."""
    return float(q._bisect(f, 0.0, hi, n=7))


def solve_setup(setup: Any, changes: Mapping[str, Any] | None = None, speed_kph: float = 50.0, ax_g: float = 0.0,
                n: int = 13, ref_g: float = 0.5, longitudinal: bool = False) -> dict[str, Any]:
    """Solve one setup (module docstring). ``speed_kph`` the speed of the sweep, ``ax_g`` a longitudinal
    acceleration held through it (0 = pure cornering, negative = braking), ``n`` sweep points from 0 to the limit."""
    from suspkin.dynamics.qss import QuasiStatic
    if not (math.isfinite(speed_kph) and 5.0 <= speed_kph <= 200.0):
        raise LabError("the speed must be between 5 and 200 km/h")
    if not (math.isfinite(ax_g) and -3.0 <= ax_g <= 2.0):
        raise LabError("the longitudinal acceleration must be between -3 and 2 g")
    n = int(min(max(n, 5), 41))
    car, rinfo = lab_car(setup, changes or {})
    q = QuasiStatic(car)
    V = speed_kph / 3.6
    ax = ax_g * G
    notes: list[str] = []
    r0 = q.solve(V, 0.0, 0.0)
    if not r0.get("ok"):
        raise LabError("the car does not reach static equilibrium with this setup")
    z0 = float(r0["state"].X[2])
    if not q.feasible(V, ax, 0.0):
        notes.append(f"the car cannot hold {ax_g:+.2f} g in a straight line at {speed_kph:g} km/h: the sweep is at 0 g")
        ax = 0.0
    ay_max = _limit(q, V, lambda a: q.feasible(V, ax, a), 4.0 * G)
    ays = np.linspace(0.0, ay_max, n) if ay_max > 0 else np.array([0.0])
    pts = [p for p in (_point(q, V, ax, float(a), z0) for a in ays) if p is not None]
    if len(pts) < 2:
        raise LabError("the car has no lateral grip left at this speed and longitudinal acceleration")
    last = pts[-1]
    uf, ur = max(last["util"][0], last["util"][1]), max(last["util"][2], last["util"][3])
    limiting = "front" if uf >= ur else "rear"

    def at(g: float, key: str) -> Any:
        xs = [p["ay_g"] for p in pts]
        if isinstance(pts[0][key], list):
            return [float(np.interp(g, xs, [p[key][i] for p in pts])) for i in range(len(pts[0][key]))]
        return float(np.interp(g, xs, [p[key] for p in pts]))
    gref = min(ref_g, 0.8 * last["ay_g"])
    fz0, fzr = pts[0]["Fz"], at(gref, "Fz")
    dF = [(fzr[1] - fzr[0]) - (fz0[1] - fz0[0]), (fzr[3] - fzr[2]) - (fz0[3] - fz0[2])]
    lltd = 100.0 * dF[0] / (dF[0] + dF[1]) if abs(dF[0] + dF[1]) > 1e-6 else math.nan
    roll_grad = (at(gref, "roll_deg") - pts[0]["roll_deg"]) / gref if gref > 1e-6 else math.nan
    # understeer gradient: least squares slope of (front - rear slip) against a_y over the first 40 % of the range
    lin = [p for p in pts if p["ay_g"] <= 0.4 * last["ay_g"] + 1e-9]
    if len(lin) >= 3:
        A = np.array([[p["ay_g"]] for p in lin])
        us = float(np.linalg.lstsq(A, np.array([p["understeer_deg"] for p in lin]), rcond=None)[0][0])
    else:
        us = math.nan
    lift_g = None
    for a, b in zip(pts[:-1], pts[1:]):
        fa, fb = min(a["Fz"]), min(b["Fz"])
        if fa > 20.0 >= fb:
            lift_g = a["ay_g"] + (fa - 20.0) / max(fa - fb, 1e-9) * (b["ay_g"] - a["ay_g"])
            break
    info = car.info
    kphi_s = [float(x) for x in info["k_phi_springs_Nm_per_deg"]]
    kphi_a = [float(x) for x in info["k_phi_arb_Nm_per_deg"]]
    kw = [float(info["wheel_rate_N_per_mm"][0]), float(info["wheel_rate_N_per_mm"][2])]
    kt = float(info["tyre"]["vertical_stiffness_N_per_m"]) / 1e3
    ms = float(info["mass_sprung_kg"])
    xs_cg = float(info["cg_sprung_m"][0])
    xf, xr = q.x_axle
    fs_share = (xs_cg - xr) / (xf - xr)
    freq = []
    kh = [float(x) for x in info.get("heave_rate_N_per_mm", [0.0, 0.0])]
    for i, share in enumerate((fs_share, 1.0 - fs_share)):
        ride = (kw[i] + kh[i]) * kt / (kw[i] + kh[i] + kt)
        freq.append(math.sqrt(ride * 1e3 / max(ms * share / 2.0, 1e-9)) / (2.0 * math.pi))
    tot = sum(kphi_s) + sum(kphi_a)
    kpi: dict[str, Any] = {
        "ay_max_g": last["ay_g"], "limiting_axle": limiting,
        "balance": "understeer at the limit: the front tyres run out first" if limiting == "front"
        else "oversteer at the limit: the rear tyres run out first",
        "util_front_at_limit": uf, "util_rear_at_limit": ur,
        "understeer_gradient_deg_per_g": us, "roll_gradient_deg_per_g": roll_grad, "lltd_front_pct": lltd,
        "ref_g": gref, "roll_at_limit_deg": last["roll_deg"],
        "k_phi_springs_Nm_per_deg": kphi_s, "k_phi_arb_Nm_per_deg": kphi_a,
        "k_phi_front_share_pct": 100.0 * (kphi_s[0] + kphi_a[0]) / tot if tot > 0 else math.nan,
        "wheel_rate_N_per_mm": kw, "ride_frequency_Hz": freq, "wheel_lift_g": lift_g,
        "arb_bar_Nm_per_deg": [float(x) for x in info["arb_bar_Nm_per_deg"]],
        "arb_lever_assumed": rinfo.get("lever_assumed", [False, False]),
        "mass_kg": float(info["mass_total_kg"]), "static_Fz_N": pts[0]["Fz"],
        "downforce_N": float(sum(pts[0]["Fz"]) - float(info["mass_total_kg"]) * G),
        "heave_rate_N_per_mm": kh,
    }
    if longitudinal:
        rest = q.solve(1.0, 0.0, 0.0)                    # at a walking pace: no downforce
        if rest.get("ok"):
            d = (np.asarray(r0["state"].s, float) - np.asarray(rest["state"].s, float)) * 1e3
            kpi["aero_sink_mm"] = [float(0.5 * (d[0] + d[1])), float(0.5 * (d[2] + d[3]))]
    if lift_g is not None:
        notes.append(f"an inside wheel is unloaded from {lift_g:.2f} g")
    if any(kpi["arb_lever_assumed"][i] and kphi_a[i] > 0 for i in range(2)):
        notes.append("no anti-roll bar geometry in this setup: the bar acts through an assumed lever, so its roll "
                     "stiffness is exact and its own rate and twist are indicative")
    if longitudinal:
        bmax = _limit(q, V, lambda a: q.feasible(V, -a, 0.0), 4.0 * G)
        tmax = _limit(q, V, lambda a: q.feasible(V, a, 0.0), 3.0 * G)
        pb = _point(q, V, -min(bmax, G), 0.0, z0)
        kpi.update({"brake_max_g": bmax / G, "drive_max_g": tmax / G,
                    "pitch_gradient_deg_per_g": None if pb is None or min(bmax, G) <= 0 else
                    (pb["pitch_deg"] - pts[0]["pitch_deg"]) / (min(bmax, G) / G)})
    ymd = None
    if longitudinal:
        try:
            ymd = yaw_moment_diagram(q, pts, V)
            ymd["ax_g"] = ax / G
            kpi.update({"yaw_stability_Nm_per_deg": ymd["stability_Nm_per_deg"],
                        "yaw_control_Nm_per_deg": ymd["control_Nm_per_deg"], "ymd_ay_trim_g": ymd["ay_trim_g"],
                        "static_margin_pct": ymd["static_margin_pct"],
                        "ymd_N_at_peak_Nm": ymd["N_at_peak_Nm"]})
        except Exception as exc:  # noqa: BLE001 (a tyre model without the pure-lateral call: said, the rest stands)
            notes.append(f"the yaw moment diagram could not be computed: {exc}")
    return {"speed_kph": speed_kph, "ax_g": ax / G, "points": pts, "kpi": kpi, "notes": notes, "ymd": ymd,
            "names": list(NAMES), "wheelbase_m": float(info["wheelbase_m"]),
            "track_m": [float(info["track_front_m"]), float(info["track_rear_m"])],
            "cg_height_m": float(info["cg_total_m"][2]), "tyre": {k: info["tyre"].get(k) for k in ("model", "peak_mu_y")}}


def arb_for_targets(setup: Any, changes: Mapping[str, Any], roll_gradient: float | None, lltd_pct: float | None,
                    speed_kph: float = 50.0, ref_g: float = 0.5, max_bar: float = 3000.0) -> dict[str, Any]:
    """Front and rear bar roll stiffness (N·m/deg) for a wanted roll gradient (deg/g) and lateral load transfer
    split (front %) on the full model, the other changes kept. With one target only the other bar stays where
    ``changes`` has it. Returns ``{ok, arb_front, arb_rear, roll_gradient_deg_per_g, lltd_front_pct, message}``."""
    from suspkin.dynamics.qss import QuasiStatic
    if roll_gradient is None and lltd_pct is None:
        raise LabError("give a roll gradient, a load transfer split, or both")
    if roll_gradient is not None and not 0.05 <= roll_gradient <= 5.0:
        raise LabError("the roll gradient target must be between 0.05 and 5 deg/g")
    if lltd_pct is not None and not 20.0 <= lltd_pct <= 80.0:
        raise LabError("the load transfer split target must be between 20 and 80 % front")
    base = {k: v for k, v in changes.items()}
    V = speed_kph / 3.6
    cur = knob_values(setup)["knobs"]
    start = {k["id"]: k["value"] for k in cur}
    x = np.array([float(base.get("arb_front", start["arb_front"])), float(base.get("arb_rear", start["arb_rear"]))])

    def measure(v: np.ndarray) -> tuple[float, float]:
        ch = {**base, "arb_front": float(min(max(v[0], 0.0), max_bar)), "arb_rear": float(min(max(v[1], 0.0), max_bar))}
        # the knob range does not bind the solver
        car, _ = lab_car(setup, {**{k: w for k, w in ch.items() if k not in ("arb_front", "arb_rear")},
                                 "lab.arb_front_Nm_per_deg": ch["arb_front"], "lab.arb_rear_Nm_per_deg": ch["arb_rear"]})
        q = QuasiStatic(car)
        a0, a1 = q.solve(V, 0.0, 0.0), q.solve(V, 0.0, ref_g * G)
        if not (a0.get("ok") and a1.get("ok")):
            return math.nan, math.nan
        roll = math.degrees(euler_from_R(a1["state"].R)[0] - euler_from_R(a0["state"].R)[0]) / ref_g
        d = [(a1["Fz"][1] - a1["Fz"][0]) - (a0["Fz"][1] - a0["Fz"][0]), (a1["Fz"][3] - a1["Fz"][2]) - (a0["Fz"][3] - a0["Fz"][2])]
        return roll, 100.0 * d[0] / (d[0] + d[1])

    def res(v: np.ndarray) -> np.ndarray:
        roll, lltd = measure(v)
        out = []
        if roll_gradient is not None:
            out.append((roll - roll_gradient) / max(roll_gradient, 1e-6) * 100.0)
        if lltd_pct is not None:
            out.append(lltd - lltd_pct)
        return np.array(out)

    free = [0, 1] if (roll_gradient is not None and lltd_pct is not None) else \
        ([0, 1] if roll_gradient is not None else [0, 1])
    r = res(x)
    for _ in range(12):
        if not np.all(np.isfinite(r)) or float(np.max(np.abs(r))) < 0.05:
            break
        J = np.zeros((len(r), len(free)))
        for j, i in enumerate(free):
            e = np.zeros(2)
            e[i] = 10.0
            J[:, j] = (res(np.clip(x + e, 0.0, max_bar)) - r) / 10.0
        step = np.linalg.lstsq(J, -r, rcond=None)[0]     # one target: the minimum-norm change of the two bars
        xn = x.copy()
        for j, i in enumerate(free):
            xn[i] = min(max(x[i] + float(np.clip(step[j], -400.0, 400.0)), 0.0), max_bar)
        rn = res(xn)
        if not np.all(np.isfinite(rn)):
            break
        if float(np.max(np.abs(rn))) >= float(np.max(np.abs(r))) - 1e-9 and np.allclose(xn, x):
            break
        x, r = xn, rn
    roll, lltd = measure(x)
    ok = bool(np.all(np.isfinite(r)) and float(np.max(np.abs(r))) < 0.5)
    msg = ""
    if not ok:
        hit = [n for n, v in (("front", x[0]), ("rear", x[1])) if v <= 1e-6 or v >= max_bar - 1e-6]
        msg = ("The targets cannot be met with anti-roll bars alone"
               + (f": the {' and '.join(hit)} bar is at its limit" if hit else "")
               + ". The values shown are the closest found: change the springs, the roll centre heights or the targets.")
    return {"ok": ok, "arb_front": float(x[0]), "arb_rear": float(x[1]), "roll_gradient_deg_per_g": float(roll),
            "lltd_front_pct": float(lltd), "message": msg}


__all__ = ["GEO_KNOBS", "KNOBS", "LabError", "NOMINAL_ARB_RATE", "has_pressure_terms", "arb_for_targets", "knob_values", "lab_car", "resolve", "solve_setup",
           "yaw_moment_diagram"]
