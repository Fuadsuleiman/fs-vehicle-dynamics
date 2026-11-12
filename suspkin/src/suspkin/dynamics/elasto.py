"""Elastokinematics in the full-vehicle model: compliance steer and camber of every corner under its tyre loads, the
steering system's compliance (column and rack mounting), and the chassis' torsional stiffness between the axles.

Corner compliance (``CornerCompliance``). The engine's compliant corner (``suspkin.compliance``: links EA/L, rod ends
and inboard bearings per link, ball joints, chassis brackets, bushes per pickup; s09) is solved at the axle's bump
nodes (rack 0, the K&C convention: wheel-centre height held, rack rigid here because the steering compliance is
applied at the vehicle level) for six unit loads on the left template's upright: the three forces at the wheel
centre and the three couples. The result is a 2 × 6 matrix C(s) per axle (toe-in + and camber top-out +, rad per N
and per N m), interpolated linearly in bump. In the time loop each upright's load is the tyre force F at the model's
own contact point P moved to the wheel centre W, with the couple (P − W) × F + M_tyre less its part about the spin
axis (a free-rolling wheel turns, it does not load the upright about its axle) and plus the spin torque reacted on
the upright (an outboard brake or a hub motor, −T_out a). The loads in the template frame (right corners mirrored:
forces M f, couples −M m) give Δtoe = C_toe·L and Δcamber = C_camber·L, applied to the map's
spin axis as small rotations about the vertical and about the wheel's heading: the wheel angles are the kinematic
map plus the compliance under the current tyre loads, refreshed every 2 ms (``ext.UPDATE_EVERY``; the elastic modes of
the links are far above the vehicle modes, so the quasi-static compliance may lag by that much).

Steering compliance. The rack force Q_R (``dynamics.steering``) moves the rack by Q_R / k_s with
1/k_s = 1/k_mount + 1/(k_col (2π/C)²): the rack mounting in series with the column's torsion seen at the rack
through the C-factor (the driver holds the steering wheel). The compliant rack travel enters the corner maps, so
both front wheels steer by the exact kinematic steer of that travel.

Chassis torsion (``ChassisTwist``). The front and rear suspensions are mounted on massless subframes that roll by θ_a
relative to the sprung body against torsion springs K_a: a uniform torsion tube of stiffness K_c (front axle to rear
axle) split at the sprung CG, K_f = K_c L / a and K_r = K_c L / b (a, b the CG distances to the front and rear axle).
The springs, dampers, stops and the ARB of an axle see the wheel bump relative to its subframe, s − y_W θ_a, and the
subframe's equilibrium K_a θ_a = −Σ y_W Q_el (Q_el the elements' generalised force on the bump) is solved by one
Newton step per time step. Each axle's elastic roll stiffness is then the two-springs-in-series value
K_φ K_a / (K_φ + K_a), which moves the lateral load transfer toward the axle with the larger share of the sprung
mass's roll moment (validated against that closed form, dynamics_validation.md case 12).
"""
from __future__ import annotations

import hashlib
import json
import math
import pickle
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]
LOADS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
NODES_MM = (-40.0, -30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 40.0)
NMDEG = 180.0 / math.pi
TABLE_VERSION = 2


def corner_spec(values: Mapping[str, Any], rack_rigid: bool = True) -> Any:
    """The engine's ``CompliantSpec`` of one axle from the setup's ``compliance.<axle>`` block (N/mm):
    ``rod_end_radial_N_per_mm`` (every rod end), ``inboard_bearing_radial_N_per_mm`` (wishbone legs' chassis-side
    bearings or bushes), ``ball_joint_radial_N_per_mm`` / ``ball_joint_axial_N_per_mm``, ``bracket_N_per_mm``,
    ``links`` (per link: ``rod_end_radial_N_per_mm``, ``inboard_bearing_radial_N_per_mm``, ``axial_N_per_mm`` the
    link's own EA/L) and ``bushings`` (per pickup, the engine's {k: [kx, ky, kz], R}); ``rack_N_per_mm`` when the
    rack is not rigid."""
    from suspkin.compliance.model import Bearing, spec_from_dict
    v = dict(values or {})
    el: dict[str, Any] = {}

    def f(key: str, default: float) -> float:
        x = v.get(key)
        return float(default if x in (None, "") else x)
    el["rod_ends"] = {"radial_N_per_mm": f("rod_end_radial_N_per_mm", 30000.0),
                      "axial_N_per_mm": f("rod_end_axial_N_per_mm", 5000.0)}
    el["inboard_bearings"] = {"radial_N_per_mm": f("inboard_bearing_radial_N_per_mm", 40000.0),
                              "axial_N_per_mm": f("inboard_bearing_axial_N_per_mm", 10000.0)}
    el["ball_joints"] = {"radial_N_per_mm": f("ball_joint_radial_N_per_mm", 50000.0),
                         "axial_N_per_mm": f("ball_joint_axial_N_per_mm", 10000.0)}
    el["brackets"] = {"default": f("bracket_N_per_mm", 10000.0)}
    if v.get("bushings"):
        el["bushings"] = dict(v["bushings"])
    el["rack"] = "rigid" if rack_rigid else f("rack_N_per_mm", 10000.0)
    sp = spec_from_dict(el, "compliance")
    for link, lv in (v.get("links") or {}).items():
        if not isinstance(lv, Mapping):
            continue
        if lv.get("rod_end_radial_N_per_mm") not in (None, ""):
            sp.rod_ends_by_link[str(link)] = Bearing(float(lv["rod_end_radial_N_per_mm"]),
                                                     float(lv.get("rod_end_axial_N_per_mm") or 5000.0))
        if lv.get("inboard_bearing_radial_N_per_mm") not in (None, ""):
            sp.inboard_bearings_by_link[str(link)] = Bearing(float(lv["inboard_bearing_radial_N_per_mm"]),
                                                             float(lv.get("inboard_bearing_axial_N_per_mm") or 10000.0))
        if lv.get("axial_N_per_mm") not in (None, ""):
            sp.links[str(link)] = float(lv["axial_N_per_mm"])
    return sp


def _corner_model(hf_path: Path) -> Any:
    from suspkin.model.corner import build_corner
    from suspkin.model.hardpoints import load_hardpoints
    hf = load_hardpoints(hf_path)
    hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    return build_corner(hp)


def unit_loads() -> list[Any]:
    """The six template-frame unit loads of ``LOADS`` on the upright: forces of 1000 N at the wheel centre and
    couples of 1 N m (N mm in the engine), so the model's own contact point and wheel-centre moments carry the lever
    arm exactly."""
    from suspkin.forces.structure import PatchLoad
    z3 = (0.0, 0.0, 0.0)
    return [PatchLoad(z3, z3, body_force=(1000.0, 0.0, 0.0)), PatchLoad(z3, z3, body_force=(0.0, 1000.0, 0.0)),
            PatchLoad(z3, z3, body_force=(0.0, 0.0, 1000.0)), PatchLoad(z3, (1000.0, 0.0, 0.0)),
            PatchLoad(z3, (0.0, 1000.0, 0.0)), PatchLoad(z3, (0.0, 0.0, 1000.0))]


SCALE = (1e-3, 1e-3, 1e-3, 1.0, 1.0, 1.0)              # per N of the 1000 N unit forces; per N m of the 1 N m moments


def coefficients_at(model: Any, q: Any, spec: Any, spring_rate: float | None) -> Arr:
    """2 × 6: (Δtoe, Δcamber) in rad per N (forces) and per N m (moments) at one pose (wheel centre held)."""
    from suspkin.compliance.generic import compliant_corner
    from suspkin.forces.structure import TorqueReaction
    cc = compliant_corner(model, q, spec, hold="wheel_centre_z", spring_rate=spring_rate)
    C = np.zeros((2, 6))
    for k, ld in enumerate(unit_loads()):
        d = cc.solve_linear(ld, TorqueReaction())
        if not d.ok:
            raise RuntimeError(f"compliance: the {LOADS[k]} unit load did not solve ({d.status.value})")
        C[0, k] = math.radians(d.toe_deg) * SCALE[k]
        C[1, k] = math.radians(d.camber_deg) * SCALE[k]
    return C


def coefficient_table(hf_path: Path, spec: Any, spring_rate: float | None, nodes_mm: tuple[float, ...] = NODES_MM,
                      use_cache: bool = True) -> tuple[Arr, Arr]:
    """(bump nodes (m), C (n, 2, 6)) of an axle's left template (cached on disk by the hardpoint file, the spec and
    the nodes)."""
    from suspkin.dynamics.maps import cache_dir
    from suspkin.outputs.pose import solve_pose
    h = hashlib.sha256()
    h.update(Path(hf_path).read_bytes())
    h.update(json.dumps([TABLE_VERSION, spec.to_dict(), spring_rate, list(nodes_mm)], sort_keys=True,
                        default=str).encode())
    f = cache_dir() / f"compl-{h.hexdigest()[:24]}.pkl"
    if use_cache and f.is_file():
        try:
            with f.open("rb") as fh:
                return pickle.load(fh)
        except Exception:  # noqa: BLE001 - rebuilt
            pass
    m = _corner_model(Path(hf_path))
    C = np.zeros((len(nodes_mm), 2, 6))
    for i, z in enumerate(nodes_mm):
        kw: dict[str, float] = {"wheel_centre_z": float(z)}
        if "rack_travel" in m.drivers:
            kw["rack_travel"] = 0.0
        pose = solve_pose(m, **kw)
        if not pose.ok:
            raise RuntimeError(f"compliance: the corner does not solve at bump {z:g} mm")
        C[i] = coefficients_at(m, pose.q, spec, spring_rate)
    out = (np.asarray(nodes_mm, float) * 1e-3, C)
    if use_cache:
        import os
        tmp = f.with_name(f"{f.name}.{os.getpid()}.tmp")             # parallel sweep processes write their own
        with tmp.open("wb") as fh:
            pickle.dump(out, fh)
        tmp.replace(f)
    return out


_C4 = np.arange(4)


@dataclass
class CornerCompliance:
    """Per corner (FL, FR, RL, RR) the compliance matrices at the bump nodes: ``C`` (4, n, 2, 6)."""

    s: Arr
    C: Arr

    def __post_init__(self) -> None:
        self.CL = self.C.tolist()
        self.s0 = float(self.s[0])
        self.hs = float(self.s[1] - self.s[0])
        self.n = len(self.s)

    def angles_list(self, s: list[float], L: list[list[float]]) -> tuple[list[float], list[float]]:
        """``angles`` with plain lists: (Δtoe (4), Δcamber (4))."""
        toe, cam = [0.0] * 4, [0.0] * 4
        for c in range(4):
            x = (s[c] - self.s0) / self.hs
            i = min(max(int(math.floor(x)), 0), self.n - 2)
            t = min(max(x - i, 0.0), 1.0)
            A, B = self.CL[c][i], self.CL[c][i + 1]
            l = L[c]
            ta, ca, tb, cb = A[0], A[1], B[0], B[1]
            toe[c] = sum(((1 - t) * ta[k] + t * tb[k]) * l[k] for k in range(6))
            cam[c] = sum(((1 - t) * ca[k] + t * cb[k]) * l[k] for k in range(6))
        return toe, cam

    def angles(self, s: Arr, L: Arr) -> Arr:
        """(4, 2): (Δtoe, Δcamber) rad at bumps s (m) for template-frame loads L (4, 6)."""
        x = (np.asarray(s) - self.s[0]) / (self.s[1] - self.s[0])
        i = np.minimum(np.maximum(x.astype(int) - (x < 0), 0), len(self.s) - 2)
        t = np.minimum(np.maximum(x - i, 0.0), 1.0)[:, None, None]
        Ci = (1.0 - t) * self.C[_C4, i] + t * self.C[_C4, i + 1]
        return (Ci * L[:, None, :]).sum(2)


@dataclass
class ChassisTwist:
    """Torsion of the chassis between the axles: segment stiffnesses K (front, rear) N m/rad, the Newton slope
    J = K + K_φ,susp per axle; ``s`` and ``d2`` the bump nodes and the second derivatives of the damper length and
    the ARB lever angle there (4, n, 2), so the elements see their length and its rate at the relative bump."""

    K: Arr
    J: Arr
    K_total: float
    s: Arr | None = None
    d2: Arr | None = None

    def second(self, s: Arr) -> Arr:
        """(4, 2): d²L/ds², d²θ/ds² at the bumps s (m)."""
        x = (np.asarray(s) - self.s[0]) / (self.s[1] - self.s[0])
        i = np.minimum(np.maximum(x.astype(int) - (x < 0), 0), len(self.s) - 2)
        t = np.minimum(np.maximum(x - i, 0.0), 1.0)[:, None]
        return (1.0 - t) * self.d2[_C4, i] + t * self.d2[_C4, i + 1]

    def __post_init__(self) -> None:
        if self.d2 is not None:
            self.d2L = self.d2.tolist()
            self.s0 = float(self.s[0])
            self.hs = float(self.s[1] - self.s[0])
            self.n = len(self.s)

    def second_list(self, s: list[float]) -> tuple[list[float], list[float]]:
        """``second`` as lists: (d²L/ds² (4), d²θ/ds² (4))."""
        a, b = [0.0] * 4, [0.0] * 4
        for c in range(4):
            x = (s[c] - self.s0) / self.hs
            i = min(max(int(math.floor(x)), 0), self.n - 2)
            t = min(max(x - i, 0.0), 1.0)
            u, v = self.d2L[c][i], self.d2L[c][i + 1]
            a[c] = (1 - t) * u[0] + t * v[0]
            b[c] = (1 - t) * u[1] + t * v[1]
        return a, b

    def update(self, theta: Arr, Q_el: Arr, y: Arr) -> Arr:
        Qt = np.array([-(y[0] * Q_el[0] + y[1] * Q_el[1]), -(y[2] * Q_el[2] + y[3] * Q_el[3])])
        return theta + (Qt - self.K * theta) / self.J


def series(*k: float) -> float:
    """Springs in series (inf = rigid)."""
    c = sum(0.0 if not math.isfinite(x) else 1.0 / x for x in k)
    return math.inf if c == 0 else 1.0 / c


@dataclass
class Elasto:
    """The compliance of a car: corners (or None), the steering stiffness at the rack (N/m, inf = rigid) and the
    chassis twist (or None); ``info`` for reports."""

    corners: CornerCompliance | None
    k_steer: float
    twist: ChassisTwist | None
    info: dict[str, Any] = field(default_factory=dict)


def build_elasto(setup: Any, params: Any, maps: Any, use_cache: bool = True) -> Elasto | None:
    """The ``Elasto`` of a setup, or None when ``compliance.enabled`` is false (rigid)."""
    if not bool(setup.get("compliance.enabled")):
        return None
    info: dict[str, Any] = {}
    corners = None
    if bool(setup.get("compliance.corners")):
        tabs = {}
        for ax, path in (("front", setup.front_file), ("rear", setup.rear_file)):
            spec = corner_spec(setup.get(f"compliance.{ax}"))
            k = float(setup.get(f"springs.{ax}.rate_N_per_mm"))
            tabs[ax] = coefficient_table(Path(path), spec, k, use_cache=use_cache)
        s = tabs["front"][0]
        C = np.stack([tabs["front"][1], tabs["front"][1], tabs["rear"][1], tabs["rear"][1]])
        corners = CornerCompliance(s, C)
        i0 = list(NODES_MM).index(0.0)
        Rl = float(params.tyre.R0) - params.M_total * 9.80665 / 4.0 / max(float(params.tyre.Cz), 1.0)
        for ax in ("front", "rear"):
            c0 = tabs[ax][1][i0]
            # per kN at the contact patch (static loaded radius below the wheel centre), K&C signs: Fy inboard
            fy = -(c0[:, 1] + Rl * c0[:, 3]) * 1e3
            info[f"compliance_{ax}"] = {
                "steer_fy_deg_per_kN": math.degrees(fy[0]), "camber_fy_deg_per_kN": math.degrees(fy[1]),
                "steer_fx_deg_per_kN": math.degrees(c0[0, 0]) * 1e3, "steer_mz_deg_per_Nm": math.degrees(c0[0, 5]),
                "loaded_radius_mm": Rl * 1e3}
    k_steer = math.inf
    if bool(setup.get("compliance.steering_system")):
        c = float(setup.get("steering.c_factor_mm_per_rev")) * 1e-3
        kc = float(setup.get("compliance.steering.column_Nm_per_deg") or math.inf) * NMDEG
        km = float(setup.get("compliance.steering.rack_mount_N_per_mm") or math.inf) * 1e3
        k_steer = series(km, kc * (2 * math.pi / c) ** 2)
        info["steering_stiffness_at_rack_N_per_mm"] = k_steer * 1e-3
    twist = None
    kt = setup.get("compliance.chassis_torsion_Nm_per_deg")
    if kt not in (None, "") and float(kt) > 0:
        Kc = float(kt) * NMDEG
        x_f, x_r = (float(v) for v in params.x_axle)
        L = x_f - x_r
        xs = float(params.r_cg[0])
        a, b = max(x_f - xs, 1e-3), max(xs - x_r, 1e-3)
        K = np.array([Kc * L / a, Kc * L / b])
        e = maps.evaluate(np.zeros(4), 0.0)
        y = e["W"][:, 1]
        kw = params.k_spring * e["L_s"] ** 2
        ths = e["th_s"]
        Ks = np.array([kw[0] * y[0] ** 2 + kw[1] * y[1] ** 2 + params.K_arb[0] * (ths[0] * y[0] - ths[1] * y[1]) ** 2,
                       kw[2] * y[2] ** 2 + kw[3] * y[3] ** 2 + params.K_arb[1] * (ths[2] * y[2] - ths[3] * y[3]) ** 2])
        from suspkin.dynamics.maps import CH
        jr = [maps.nr // 2, maps.nr // 2, 0, 0]
        d2 = np.stack([maps.D[c, jr[c], :, :][:, [CH["L_s"][0], CH["th_s"][0]]] for c in range(4)])
        twist = ChassisTwist(K, K + Ks, Kc, maps.s.copy(), d2)
        info["chassis_segments_Nm_per_deg"] = (K / NMDEG).tolist()
    return Elasto(corners, k_steer, twist, info)


__all__ = ["ChassisTwist", "CornerCompliance", "Elasto", "LOADS", "build_elasto", "coefficient_table",
           "coefficients_at", "corner_spec", "series", "unit_loads"]
