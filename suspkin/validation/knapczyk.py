"""Knapczyk & Maniowski (2006) rig validation: suspkin's five-link prediction in the paper's pose coordinates.

Referent: Mech. Mach. Theory 41 (2006) 1031-1047, Fig. 3 (p.1036; kinematic rig, main spring removed, platform
drives z, other platform freedoms released, three repetitions, mean "+" and +-2 sigma (CI) dashed bounds) and
Fig. 7 (p.1043; elastokinematic rig, f_x on both wheels, mean regression line and +-2 sigma lines). Both figures were
digitised by ``scripts/validation_knapczyk_digitise.py`` into ``validation/knapczyk/*.csv``.

Pose coordinates (paper eqs 1-4, s01 Knapczyk row): o^k = the wheel centre B6 in the car frame (mm); y_hat = the
knuckle's y axis = the outward spin axis (b6 = [0, 50, 0] mm in the knuckle frame);
delta = atan2(-y_x, y_y) (steer; = -toe-in of a left wheel), gamma = atan(y_z / sqrt(y_x^2 + y_y^2))
(= -camber in s02 terms), phi = the rotation about y_hat taking 0x_hat = [cos delta, sin delta, 0] to the knuckle's
x axis (eq 4, Rodrigues; wheel pitch). The knuckle rotation at a solved pose is the least-squares rotation (Kabsch)
of the carrier points from design times the published A1 orientation R^{k,c}.

The figure's o_z axis is the knuckle-origin height in the car frame (the same o^k vector whose x and y the top row
plots): the datum pose (A1) is o_z = 20 mm, so suspkin's wheel_centre_z travel is o_z - 20.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
FIG3 = HERE / "knapczyk" / "fig3_digitised.csv"
FIG7 = HERE / "knapczyk" / "fig7_digitised.csv"
EXAMPLE = ROOT / "data" / "examples" / "multilink_knapczyk_five_rod.yaml"
REFERENCE = ROOT / "tests" / "reference" / "knapczyk_2006.yaml"
DATUM_OZ_MM = 20.0
QUANTITIES = ("o_x_mm", "o_y_mm", "delta_deg", "gamma_deg", "phi_deg")


def read_csv(path: str | Path) -> list[dict[str, Any]]:
    """Rows of a digitised CSV (comment lines start with '#'); numeric fields as float."""
    with open(path) as fh:
        rows = list(csv.DictReader(line for line in fh if not line.startswith("#")))
    out = []
    for r in rows:
        out.append({k: (v if k == "quantity" else float(v)) for k, v in r.items()})
    return out


def fig3(path: str | Path = FIG3) -> dict[str, dict[str, np.ndarray]]:
    """Digitised Fig. 3 by quantity: o_z, measured mean, lower, upper, half-width (all arrays, sorted by o_z)."""
    out: dict[str, dict[str, np.ndarray]] = {}
    for q in QUANTITIES:
        rs = sorted((r for r in read_csv(path) if r["quantity"] == q), key=lambda r: r["o_z_mm"])
        lo, up = np.array([r["bound_lower"] for r in rs]), np.array([r["bound_upper"] for r in rs])
        out[q] = {"o_z": np.array([r["o_z_mm"] for r in rs]), "mean": np.array([r["measured_mean"] for r in rs]),
                  "lower": lo, "upper": up, "half_width": 0.5 * (up - lo),
                  "paper_model": np.array([r["paper_model"] for r in rs])}
    return out


def kabsch(P0: np.ndarray, P1: np.ndarray) -> np.ndarray:
    """Least-squares rotation R with P1 - c1 ~ R (P0 - c0) (rows are points)."""
    A, B = P0 - P0.mean(0), P1 - P1.mean(0)
    U, _, Vt = np.linalg.svd(A.T @ B)
    D = np.diag([1.0, 1.0, float(np.sign(np.linalg.det(Vt.T @ U.T)))])
    return Vt.T @ D @ U.T


def pose_angles(R: np.ndarray) -> tuple[float, float, float]:
    """(delta, gamma, phi) in degrees from the knuckle rotation R = [x_hat y_hat z_hat] (paper eqs 3-4)."""
    x, y = R[:, 0], R[:, 1]
    delta = math.atan2(-y[0], y[1])
    gamma = math.atan2(y[2], math.hypot(y[0], y[1]))
    x0 = np.array([math.cos(delta), math.sin(delta), 0.0])
    phi = math.atan2(float(np.cross(x0, x) @ y), float(x0 @ x))
    return math.degrees(delta), math.degrees(gamma), math.degrees(phi)


def model() -> Any:
    """The suspkin five-link corner of the example file (Table 1 + A1 geometry, rod 5 the toe link)."""
    from suspkin.model import build_corner, load_hardpoints
    hf = load_hardpoints(EXAMPLE)
    return build_corner(next(iter(hf.corners.values())))


def a1_rotation() -> np.ndarray:
    """The published datum knuckle orientation R^{k,c} (A1, p.1045), re-orthonormalised (printed to 4 decimals)."""
    R = np.asarray(yaml.safe_load(REFERENCE.read_text())["A1"]["R_kc"], float)
    U, _, Vt = np.linalg.svd(R)
    return U @ Vt


def predict(o_z_mm: Any) -> dict[str, np.ndarray]:
    """suspkin's o_x, o_y (mm) and delta, gamma, phi (deg) at knuckle-origin heights o_z (mm, car frame)."""
    from suspkin.outputs.pose import solve_pose
    m = model()
    keys = tuple(k for k in m.upright_keys if k != "CP")
    X0 = m.system.state(m.q0)
    P0 = np.array([X0.pt(k) for k in keys])
    R0 = a1_rotation()
    out = {k: [] for k in QUANTITIES}
    zs = np.asarray(o_z_mm, float)
    order = np.argsort(np.abs(zs - DATUM_OZ_MM))           # continuation outward from the datum
    res: dict[int, tuple[float, ...]] = {}
    q_up = q_dn = None
    for i in order:
        z = float(zs[i])
        start = q_up if z >= DATUM_OZ_MM else q_dn
        p = solve_pose(m, start, wheel_centre_z=z - DATUM_OZ_MM) if start is not None else \
            solve_pose(m, wheel_centre_z=z - DATUM_OZ_MM)
        if not p.ok:
            res[i] = (math.nan,) * 5
            continue
        if z >= DATUM_OZ_MM:
            q_up = p.q
        else:
            q_dn = p.q
        X = m.system.state(p.q)
        P1 = np.array([X.pt(k) for k in keys])
        R = kabsch(P0, P1) @ R0
        wc = X.pt("WC")
        res[i] = (float(wc[0]), float(wc[1]), *pose_angles(R))
    for i in range(zs.size):
        for k, v in zip(QUANTITIES, res[i]):
            out[k].append(v)
    return {k: np.asarray(v) for k, v in out.items()}


def increments(z: np.ndarray, y: np.ndarray, z_ref: float = DATUM_OZ_MM) -> np.ndarray:
    """y(z) - y(z_ref), y(z_ref) by linear interpolation in z (for offset-free comparisons)."""
    o = np.argsort(z)
    return y - float(np.interp(z_ref, z[o], y[o]))


def compliance_prediction() -> dict[str, dict[str, float]]:
    """suspkin's M1, M2 and M3 knuckle displacement under f_x = -1 kN at both wheels (Knapczyk eq 37), in Fig. 7's
    units (x, y, z mm; e_x, e_y, e_z deg), from suspkin.compliance.knapczyk."""
    from suspkin.compliance import knapczyk as K
    d = yaml.safe_load(REFERENCE.read_text())
    out = {}
    for name, t in (("M1", K.m1(d)[1]), ("M2", K.m2(d)), ("M3", K.m3(d)[0])):
        t = np.asarray(t, float)
        out[name] = {"x_mm": 1e3 * t[0], "y_mm": 1e3 * t[1], "z_mm": 1e3 * t[2], "ex_deg": math.degrees(t[3]),
                     "ey_deg": math.degrees(t[4]), "ez_deg": math.degrees(t[5])}
    return out


#: accuracy requirement for the adequacy step (s11: set before the comparison, not from it): s11's proposed rig
#: uncertainty targets, +-0.5 mm for positions and +-0.1 deg for angles ("Instrument resolution and uncertainty
#: requirements"); the paper's own instrument uncertainty is +-0.5/1.0 mm and +-0.1/0.2 deg (95 %)
REQUIREMENT = {"o_x_mm": 0.5, "o_y_mm": 0.5, "delta_deg": 0.1, "gamma_deg": 0.1, "phi_deg": 0.1}


def metrics_table(path: str | Path = FIG3) -> dict[str, dict[str, float]]:
    """Per Fig. 3 quantity: s11 Route A (absolute values, no adjustment) and Route C, the same Route A on
    increments from the datum o_z = 20 mm (one offset per curve removed: a diagnostic, recorded as a calibration-type
    adjustment and not counted as validation evidence, s11), suspkin minus the authors' own model curve, and the
    adequacy decision for the absolute comparison."""
    from validation.metrics import adequacy, route_a, route_c
    f = fig3(path)
    out: dict[str, dict[str, float]] = {}
    for q in QUANTITIES:
        d = f[q]
        pr = predict(d["o_z"])[q]
        a = route_a(d["o_z"], pr, d["mean"], d["half_width"])
        c = route_c(d["o_z"], pr, d["lower"], d["upper"])
        ai = route_a(d["o_z"], increments(d["o_z"], pr), increments(d["o_z"], d["mean"]), d["half_width"])
        pm = d["paper_model"]
        ok = np.isfinite(pm)
        out[q] = {"n_points": int(d["o_z"].size), "band_half_width_mean": float(np.mean(d["half_width"])),
                  "abs_avg": a.abs_avg, "ci_avg": a.ci_avg, "abs_max": a.abs_max, "z_at_max": a.z_at_max,
                  "ci_at_max": a.ci_at_max, "ci_avg_if_sem": a.ci_if_sigma_is_sem_avg,
                  "mean_signed_error": float(np.mean(a.error)),
                  "d_avg": c.d_avg, "d_max": c.d_max, "fraction_inside_band": c.fraction_inside,
                  "incr_abs_avg": ai.abs_avg, "incr_abs_max": ai.abs_max,
                  "suspkin_minus_paper_model_max": float(np.max(np.abs(pr[ok] - pm[ok]))),
                  "requirement": REQUIREMENT[q],
                  "adequacy": adequacy(a.abs_avg, a.ci_avg, REQUIREMENT[q])}
    return out


def compliance_table(path: str | Path = FIG7) -> dict[str, dict[str, float]]:
    """Fig. 7 at f_x = -1 kN: the measured regression value and its +-2 sigma band against suspkin's M1-M3
    (``compliance_prediction``). Route C distance d (0 = inside the band) and the error E = model - regression."""
    meas = {r["quantity"]: r for r in read_csv(path)}
    pred = compliance_prediction()
    out: dict[str, dict[str, float]] = {}
    for q, r in meas.items():
        row = {"regression": r["regression_at_minus_1kN"], "half_width": r["half_width"],
               "slope_per_kN": r["slope_per_kN"]}
        for mname, vals in pred.items():
            v = vals[q]
            row[f"{mname}"] = v
            row[f"{mname}_error"] = v - r["regression_at_minus_1kN"]
            row[f"{mname}_d"] = max(0.0, r["band_lower"] - v, v - r["band_upper"])
        out[q] = row
    return out
