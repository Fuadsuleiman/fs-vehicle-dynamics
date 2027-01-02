"""Cross-check of suspkin against the team's Simscape K&C results and the team's MATLAB solver
``Team/ulm019_indep_kinematics.m`` (ULM019), with each tool's definitions reproduced exactly.

Definitions of the team tools, read from the code (not from labels):

* Team ground plane. ``ulm019_build_vehicle.m`` puts z = 0 at zGround = mean(WC_F,up − R_F, WC_R,up − R_R)
  with R the Setup sheet's loaded radii (225.5 / 223.4 mm): 10.85 mm (front) and 10.60 mm (rear) above the
  undeflected-tyre ground that suspkin uses (F03 / R03).
* MATLAB (``ulm019_indep_kinematics``): KPI and caster of the ball-joint line (s02 projected angles);
  scrub "at the wheel-centre plane" = y_WC − y_G and trail = x_G − x_WC with G the axis-ground point on the
  team ground; bump camber / steer = central difference over ±10 mm of wheel-centre z, deg/m, 3-D camber
  (−asin a_z) and toe atan2(a_x, a_y); MR = −Δℓ/20 mm (damper eye-to-eye), + = shortens in bump. Static
  camber/toe in its cross-check table are the Setup values copied, not computed. Its spin axis is the CAD
  point F02/R02.
* Simscape (``Testrigs/Quarter_Car/sm_car_knc_calc_susp_metrics.m``): camber/toe from the upright with the
  Setup angles (``Upright.aCamber/aToe``); caster from the SAE 850219 estimate atan2(sin γ(−q) − sin γ(+q),
  sin toe(+q) − sin toe(−q)) at toe = static ± 1°, KPI from the same paper's x-axis formula; hub offsets by a
  Pratt circle fit of the wheel-centre path in plan during the ±0.95 rad handwheel steer test; scrub =
  hub-lateral offset − tan(KPI)·h and trail = hub-longitudinal offset + tan(caster)·h with h the wheel-centre
  height over the team ground; bump camber/steer and spring ratio over ±10 mm of post height. The rear
  corner is tested in the front slot with a rack in line with the toe-link chassis point R10.

The emulations below rebuild those procedures on suspkin's exact kinematics. Every number of the
report ``reports/ulm019_crosscheck.md`` comes from ``scripts/ulm019_crosscheck.py`` through this module.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray
from scipy.optimize import brentq

from suspkin.io.xlsx_import import spin_axis_from_alignment
from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import HardpointFile, load_hardpoints, load_hardpoints_dict
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.wheel import wheel_outputs

Arr = NDArray[np.float64]
DEG = 180.0 / math.pi
HANDWHEEL_RAD = 0.95          # Maneuver qSteerCaster in ulm019_knc_front/rear.m
TOE_Q_DEG = 1.0               # Maneuver qToeForCaster
BUMP_TEST_MM = 10.0           # zOffsetBumpTest


# ------------------------------------------------------------------------------------------- inputs

def load_corner_doc(path: str | Path) -> dict[str, Any]:
    """The raw YAML document (source frame), for variants (CAD spin axis, rack in the rig)."""
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def variant(doc: dict[str, Any], alignment: str = "setup", rack: bool = False,
            drivers: tuple[str, ...] | None = None) -> CornerModel:
    """Model of the document's corner with the CAD spin axis (``alignment='cad'``: SP = SP_CAD) and/or with
    the tie-rod / toe-link inner point on a rack along the car's y axis (``rack=True``, as in the rig)."""
    d = copy.deepcopy(doc)
    blk = d["corners"][0]
    if alignment == "cad":
        blk["points"]["SP"] = list(blk["extra_points"]["SP_CAD"])
        blk.pop("alignment", None)
    if rack:
        hf0 = load_hardpoints_dict(copy.deepcopy(d))
        R = _rotation(hf0)
        blk["topology"]["steering"] = {"type": "rack", "axis": [float(v) for v in R.T @ np.array([0.0, 1.0, 0.0])]}
    hf = load_hardpoints_dict(d)
    hp = next(c for c in hf.corners.values() if c.side == "left")
    return build_corner(hp, drivers)


def _rotation(hf: HardpointFile) -> Arr:
    from suspkin.model.frames import rotation_from_axes

    ax = hf.conventions["cad_axes"]
    return rotation_from_axes(ax["forward"], ax["up"])


def team_ground_z(front: HardpointFile, rear: HardpointFile) -> dict[str, float]:
    """Height (our z, mm) of the team's ground plane on each axle: mean over axles of (WC_up − R_stated) in
    CAD, minus each file's own ground (``origin_offset`` up component). See module doc."""
    up = {}
    for name, hf in (("front", front), ("rear", rear)):
        R = _rotation(hf)
        o_up = float(R[2] @ np.asarray(hf.conventions["origin_offset"], float))
        wc = next(c for c in hf.corners.values() if c.side == "left").points["WC"]
        up[name] = (float(wc[2]) + o_up, o_up, hf.vehicle_value("loaded_radius_stated_mm"))
    zg = 0.5 * sum(wc_up - r for wc_up, _, r in up.values())
    return {k: zg - o for k, (_, o, _) in up.items()}


# ------------------------------------------------------------------------------------- team MATLAB

def _axis_ground(model: CornerModel, q: Arr, z_ground: float) -> tuple[Arr, Arr]:
    X = model.system.state(q)
    L, U = X.pt("LBJ"), X.pt("UBJ")
    u = (U - L) / np.linalg.norm(U - L)
    return L + (z_ground - L[2]) / u[2] * u, X.pt("WC")


@dataclass
class TeamMetrics:
    """The nine metrics of the team's cross-check, with the team's definitions (see module doc)."""

    static_camber_deg: float
    static_toe_deg: float
    kpi_deg: float
    caster_deg: float
    scrub_wc_mm: float
    trail_wc_mm: float
    bump_camber_deg_per_m: float
    bump_steer_deg_per_m: float
    motion_ratio: float


def team_metrics(model: CornerModel, z_ground: float, window: float = BUMP_TEST_MM) -> TeamMetrics:
    """``ulm019_indep_kinematics`` definitions on suspkin's solution (exact positions, ±``window`` mm
    central differences of camber, toe and damper length)."""
    w0 = wheel_outputs(model, model.q0)
    G, C = _axis_ground(model, model.q0, z_ground)
    pp, pm = solve_pose(model, wheel_centre_z=window), solve_pose(model, wheel_centre_z=-window)
    wp, wm = wheel_outputs(model, pp.q), wheel_outputs(model, pm.q)
    lp, lm = (motion_outputs(model, p.q).damper_length_mm for p in (pp, pm))
    k = 1000.0 / (2.0 * window)
    return TeamMetrics(w0.camber_deg, w0.toe_deg, w0.kpi_deg, w0.caster_deg, float(C[1] - G[1]),
                       float(G[0] - C[0]), (wp.camber_deg - wm.camber_deg) * k, (wp.toe_deg - wm.toe_deg) * k,
                       -(lp - lm) / (2.0 * window))


# ------------------------------------------------------------------------------------ Simscape method

def pratt_circle(xy: Arr) -> tuple[float, float, float]:
    """Pratt algebraic circle fit (port of the template's CircleFitByPratt.m): (x_c, y_c, R)."""
    c = xy.mean(axis=0)
    X, Y = xy[:, 0] - c[0], xy[:, 1] - c[1]
    Z = X * X + Y * Y
    Mxx, Myy, Mxy = (X * X).mean(), (Y * Y).mean(), (X * Y).mean()
    Mxz, Myz, Mzz = (X * Z).mean(), (Y * Z).mean(), (Z * Z).mean()
    Mz = Mxx + Myy
    cov = Mxx * Myy - Mxy * Mxy
    A2 = 4 * cov - 3 * Mz * Mz - Mzz
    A1 = Mzz * Mz + 4 * cov * Mz - Mxz * Mxz - Myz * Myz - Mz ** 3
    A0 = Mxz * Mxz * Myy + Myz * Myz * Mxx - Mzz * cov - 2 * Mxz * Myz * Mxy + Mz * Mz * cov
    x = 0.0
    y = 1e20
    for _ in range(20):
        yold, y = y, A0 + x * (A1 + x * (A2 + 4.0 * x * x))
        if abs(y) > abs(yold):
            x = 0.0
            break
        dx = y / (A1 + x * (2 * A2 + 16.0 * x * x))
        x -= dx
        if x != 0 and abs(dx / x) < 1e-12:
            break
    det = x * x - x * Mz + cov
    xc = (Mxz * (Myy - x) - Myz * Mxy) / det / 2.0
    yc = (Myz * (Mxx - x) - Mxz * Mxy) / det / 2.0
    return xc + c[0], yc + c[1], math.sqrt(xc * xc + yc * yc + Mz + 2 * x)


@dataclass
class SimscapeEmulation:
    """The Simscape K&C post-processing rebuilt on suspkin's kinematics (see module doc)."""

    held: str
    caster_deg: float
    kpi_deg: float
    camber_per_toe: float
    hub_lat_offset_mm: float
    hub_long_offset_mm: float
    scrub_mm: float
    trail_mm: float
    bump_caster_deg_per_m: float
    notes: list[str] = field(default_factory=list)


def _toe_pose(model: CornerModel, held: str, toe: float, z: float):  # noqa: ANN202
    def f(r: float) -> float:
        return wheel_outputs(model, solve_pose(model, **{held: z, "rack_travel": r}).q).toe_deg - toe
    r = brentq(f, -15.0, 15.0, xtol=1e-12)
    return solve_pose(model, **{held: z, "rack_travel": r})


def _heading_axis(model: CornerModel, q: Arr) -> Arr:
    """Upright-fixed wheel x axis: the static heading a0 × e_z rotated with the upright (Kabsch fit)."""
    S = model.system
    X0, X = S.state(model.q0), S.state(q)
    keys = ("WC", "LBJ", "UBJ", "TRO", "SP")
    A = np.array([X0.pt(k) - X0.pt("WC") for k in keys])
    B = np.array([X.pt(k) - X.pt("WC") for k in keys])
    U, _, Vt = np.linalg.svd(B.T @ A)
    Rm = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
    a0 = wheel_outputs(model, model.q0).spin_axis
    h0 = np.cross(a0, [0.0, 0.0, 1.0])
    return Rm @ (h0 / np.linalg.norm(h0))


def _caster_850219(model: CornerModel, held: str, z: float) -> tuple[float, float, dict[int, Any]]:
    """Caster estimate at absolute toe ±q (the template searches min |toe ∓ q| over the logged steer test, so
    the targets are absolute toe angles, not static ± q)."""
    poses = {k: _toe_pose(model, held, k * TOE_Q_DEG, z) for k in (-1, 1)}
    w = {k: wheel_outputs(model, p.q) for k, p in poses.items()}
    s = math.sin
    cas = math.atan2(s(math.radians(w[-1].camber_deg)) - s(math.radians(w[1].camber_deg)),
                     s(math.radians(w[1].toe_deg)) - s(math.radians(w[-1].toe_deg))) * DEG
    cpt = (w[1].camber_deg - w[-1].camber_deg) / (w[1].toe_deg - w[-1].toe_deg)
    return cas, cpt, poses


def simscape_emulation(model: CornerModel, h_wc_mm: float, c_factor: float, held: str = "wheel_centre_z",
                       handwheel_rad: float = HANDWHEEL_RAD) -> SimscapeEmulation:
    """Rebuild the Simscape K&C caster, KPI, hub offsets, scrub, trail and bump caster (module doc) for a
    rack model whose bump driver ``held`` stands for the rig post (wheel-centre or contact-point height)."""
    cas, cpt, poses = _caster_850219(model, held, 0.0)
    hx = {k: _heading_axis(model, p.q) for k, p in poses.items()}
    C1, C2 = math.asin(hx[1][2]), math.asin(hx[-1][2])                    # camberX = asin(x_z)
    T1, T2 = math.atan2(-hx[1][0], hx[1][1]), math.atan2(-hx[-1][0], hx[-1][1])  # toeX
    kpi = -math.atan((-math.tan(math.radians(cas)) + (math.sin(C1) - math.sin(C2)) / (math.sin(T2) - math.sin(T1)))
                     * (math.sin(T2) - math.sin(T1)) / (math.cos(T2) - math.cos(T1))) * DEG
    rack = handwheel_rad * c_factor / (2.0 * math.pi)
    X0 = model.system.state(model.q0).pt("WC")
    pts = []
    for r in np.linspace(-rack, rack, 81):
        p = solve_pose(model, **{held: 0.0, "rack_travel": float(r)})
        C = model.system.state(p.q).pt("WC")
        if abs(C[0] - X0[0]) <= 10.0:
            pts.append(C[:2])
    xc, yc, _ = pratt_circle(np.array(pts))
    hub_lat, hub_long = float(X0[1] - yc), float(xc - X0[0])
    casp, _, _ = _caster_850219(model, held, BUMP_TEST_MM)
    casn, _, _ = _caster_850219(model, held, -BUMP_TEST_MM)
    notes = [f"steer test rack ±{rack:.3f} mm (handwheel ±{handwheel_rad} rad, c = {c_factor:g} mm/rev), "
             f"{len(pts)} wheel-centre points within 10 mm of x_WC in the circle fit; {held} held"]
    return SimscapeEmulation(held, cas, kpi, cpt, hub_lat, hub_long,
                             hub_lat - math.tan(math.radians(kpi)) * h_wc_mm,
                             hub_long + math.tan(math.radians(cas)) * h_wc_mm,
                             (casp - casn) / (2 * BUMP_TEST_MM) * 1000.0, notes)


# ------------------------------------------------------------------------------- other template rows

def template_extras(model: CornerModel, spring_rate: float, y_wc_team: float) -> dict[str, float]:
    """Simscape template metrics that are pure kinematics: roll steer/camber (single wheel, post at
    ±tan 2°·y_WC, differences over the 4°), WC recession rates over ±10 mm (as the template: Δx/Δz, Δy/Δz),
    spring ratio over ±10 mm, and the suspension rate over ±20 mm of a linear spring with zero preload
    (F_w = k (ℓ_0 − ℓ) MR, MR exact; the template also includes the static load path, so this is approximate)."""
    pz = math.tan(math.radians(2.0)) * y_wc_team
    pp, pm = solve_pose(model, wheel_centre_z=pz), solve_pose(model, wheel_centre_z=-pz)
    wp, wm = wheel_outputs(model, pp.q), wheel_outputs(model, pm.q)
    b = {s: solve_pose(model, wheel_centre_z=s * BUMP_TEST_MM) for s in (1, -1)}
    cb = {s: model.system.state(p.q).pt("WC") for s, p in b.items()}
    l0 = motion_outputs(model, model.q0).damper_length_mm

    def wheel_force(z: float) -> float:
        p = solve_pose(model, wheel_centre_z=z)
        mo = motion_outputs(model, p.q, p.bump(), p.qdd)
        return spring_rate * (l0 - mo.damper_length_mm) * mo.motion_ratio

    return {"roll_steer_deg": wp.toe_deg - wm.toe_deg, "roll_camber_deg": wp.camber_deg - wm.camber_deg,
            "wc_recession_long": float(cb[1][0] - cb[-1][0]) / (2 * BUMP_TEST_MM),
            "wc_recession_lat": -float(cb[1][1] - cb[-1][1]) / (2 * BUMP_TEST_MM),
            "suspension_rate_N_per_mm": (wheel_force(20.0) - wheel_force(-20.0)) / 40.0,
            "pz_roll_mm": pz}


def load_team_csv(path: str | Path) -> dict[str, tuple[float, float, str]]:
    """Team cross-check CSV: metric -> (Simscape, Independent, unit)."""
    import csv

    out = {}
    with open(path, encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            out[r["Metric"]] = (float(r["Simscape"]), float(r["Independent"]), r["Unit"])
    return out


def load_template_csv(path: str | Path) -> dict[str, float]:
    """Simscape template metrics CSV: name -> value."""
    import csv

    with open(path, encoding="utf-8") as fh:
        return {r["Names"]: float(r["Values"]) for r in csv.DictReader(fh)}


def spin_axis_check(camber: float, toe: float) -> Arr:
    """Re-export of the importer's alignment axis, for the report's static-alignment row."""
    return spin_axis_from_alignment(camber, toe)


def ulm019_models(data_dir: str | Path) -> dict[str, Any]:
    """Front and rear documents, files and the models used by the cross-check."""
    out: dict[str, Any] = {}
    for ax in ("front", "rear"):
        path = Path(data_dir) / f"ulm019_{ax}.yaml"
        doc = load_corner_doc(path)
        out[ax] = {"path": str(path), "doc": doc, "file": load_hardpoints(path),
                   "model": variant(doc), "model_cad": variant(doc, "cad"),
                   "rack_wc": variant(doc, rack=ax == "rear", drivers=("wheel_centre_z", "rack_travel")),
                   "rack_cp": variant(doc, rack=ax == "rear", drivers=("contact_point_z", "rack_travel"))}
    return out
