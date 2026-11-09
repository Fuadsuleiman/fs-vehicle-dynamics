"""Phase-3 review: independent check of the pushrod-rim claim and its sensitivity to the assumed rim and pushrod
sizes. Every number in docs/review_phase3.md, section "Pushrod and rim", comes from this script.

    python scripts/review_phase3_check.py          (about 2 minutes)

suspkin is used only to solve the poses (the phase-1/2 reviewed solver). The rim, the spin axis, the signed
distance and the steer angle are computed here, independently of suspkin.clearance: the pushrod core PO-PI is
sampled at 2001 points, each point is put in the rim's meridian plane (t along the outboard spin axis from WC, rho
radial), and its signed distance to the rim's meridian polygon is the distance to the polygon's edges, negative
when t0 <= t <= tn and rho >= r(t) (np.interp). Steer (s02, left wheel) = atan2(-a_x, a_y).
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.solver.continuation import ContinuationOptions  # noqa: E402
from suspkin.sweeps import _follow, _model_of  # noqa: E402

CARS = {"current": "data/ulm019_front.yaml",
        "B0": "reports/ulm019_design_studies/B0_ackermann_parallel_15mm_box.yaml",
        "B1": "reports/ulm019_design_studies/B1_ackermann_keep_toggle.yaml",
        "B2": "reports/ulm019_design_studies/B2_ackermann_parallel.yaml",
        "B3": "reports/ulm019_design_studies/B3_ackermann_anti.yaml"}
BUMPS = [-20.6, -20.0, -15.0, -10.0, -5.0, 0.0, 10.0, 20.0, 30.0]      # -20.6 = damper rebound limit (sheet)
RACKS = sorted({round(x, 2) for x in np.arange(-30.0, 30.01, 0.5)})
#: The build's envelope (studies/ulm019_envelope.yaml): 13 in rim, 7 in between bead seats, 12 mm flanges.
BASE = dict(rb=150.0, rf=161.0, w=177.8, fw=12.0, bs=20.0, tp=10.0, off=0.0, dia=16.0)


def poses(path: str) -> dict:
    """{(bump, rack): (WC, SP, PO, PI)} for every grid point the continuation reaches."""
    model, _, _ = _model_of(str(ROOT / path), None)
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    out = {}
    line = _follow(model, model.q0, "wheel_centre_z", BUMPS, {}, o)
    for z in BUMPS:
        col = _follow(model, line[z][0], "rack_travel", RACKS, {"wheel_centre_z": z}, o)
        for r in RACKS:
            q = col[r][0]
            if q is not None:
                X = model.system.state(q)
                out[(z, r)] = tuple(X.pt(k).copy() for k in ("WC", "SP", "PO", "PI"))
    return out


def profile(p: dict) -> np.ndarray:
    h = p["w"] / 2
    pts = [(-h - p["fw"], p["rf"]), (-h + p["bs"], p["rf"]), (-h + p["bs"] + p["tp"], p["rb"]),
           (h - p["bs"] - p["tp"], p["rb"]), (h - p["bs"], p["rf"]), (h + p["fw"], p["rf"])]
    return np.array(pts) + [p["off"], 0.0]


def signed(P2: np.ndarray, prof: np.ndarray, outer: float = 1e4) -> np.ndarray:
    poly = np.vstack([prof, [prof[-1, 0], outer], [prof[0, 0], outer]])
    best = np.full(len(P2), np.inf)
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        e = b - a
        t = np.clip(((P2 - a) @ e) / (e @ e), 0, 1)
        best = np.minimum(best, np.linalg.norm(P2 - (a + t[:, None] * e), axis=1))
    t, rho = P2[:, 0], P2[:, 1]
    inside = (t >= prof[0, 0]) & (t <= prof[-1, 0]) & (rho >= np.interp(t, prof[:, 0], prof[:, 1]))
    return np.where(inside, -best, best)


def pushrod_rim(g: tuple, prof: np.ndarray, rad: float, n: int = 2001) -> tuple[float, float, float, float]:
    """(clearance mm, distance of the closest point from PO mm, its t, its rho)."""
    WC, SP, PO, PI = g
    a = (WC - SP) / np.linalg.norm(WC - SP)
    s = np.linspace(0.0, 1.0, n)
    V = PO + np.outer(s, PI - PO) - WC
    t = V @ a
    rho = np.linalg.norm(V - np.outer(t, a), axis=1)
    d = signed(np.column_stack([t, rho]), prof)
    k = int(np.argmin(d))
    return float(d[k] - rad), float(s[k] * np.linalg.norm(PI - PO)), float(t[k]), float(rho[k])


def steer(g: tuple) -> float:
    a = g[0] - g[1]
    return math.degrees(math.atan2(-a[0], a[1]))


def worst(P: dict, p: dict, sel) -> tuple:  # noqa: ANN001
    prof, best = profile(p), (math.inf, None, None, None)
    for k, g in P.items():
        if sel(k, steer(g)):
            v = pushrod_rim(g, prof, p["dia"] / 2)
            if v[0] < best[0]:
                best = (v[0], k, steer(g), v)
    return best


REPORT_GRID = lambda k, s: k[0] >= -20.0 and abs(k[1] / 5 - round(k[1] / 5)) < 1e-9   # noqa: E731
LOCK28 = lambda k, s: k[0] >= -20.6 and abs(s) <= 28.0                                  # noqa: E731
LOCK25 = lambda k, s: k[0] >= -20.6 and abs(s) <= 25.0                                  # noqa: E731


def main() -> None:
    P = {c: poses(f) for c, f in CARS.items()}
    print("## 1. Independent re-computation at the build's envelope (pushrod 16 mm)\n")
    print("| car | report grid (bump -20..30, rack ±30, 5 mm): min (mm) | at bump, rack | wheel steer there (deg) | "
          "closest point: from PO (mm), t, rho | |steer| <= 28 deg, bump >= -20.6 | |steer| <= 25 deg |")
    print("|---|---|---|---|---|---|---|")
    for c in CARS:
        a, b, d = (worst(P[c], BASE, s) for s in (REPORT_GRID, LOCK28, LOCK25))
        print(f"| {c} | {a[0]:+.1f} | {a[1][0]:+g}, {a[1][1]:+g} | {a[2]:+.1f} | {a[3][1]:.0f}, {a[3][2]:+.1f}, "
              f"{a[3][3]:.1f} | {b[0]:+.1f} (rack {b[1][1]:+g}) | {d[0]:+.1f} |")
    cur = P["current"]
    print("\n## 2. Wheel steer of the current car against rack travel (bump 0)\n")
    print("| rack (mm) | " + " | ".join(f"{r:+g}" for r in (-27.5, -25, -22.5, -20, -15, 0, 15, 20, 25, 28, 30)) + " |")
    print("|---" * 12 + "|")
    print("| steer (deg) | " + " | ".join(f"{steer(cur[(0.0, r)]):+.1f}" for r in
                                         (-27.5, -25, -22.5, -20, -15, 0, 15, 20, 25, 28, 30)) + " |")
    print(f"\nmost negative rack solved at bump 0: {min(k[1] for k in cur if k[0] == 0.0):+g} mm (toggle beyond)")
    z0 = {k: pushrod_rim(g, profile(BASE), 8.0)[0] for k, g in cur.items() if k[1] == 0.0}
    print(f"pushrod-rim at zero steer: bump 0 {z0[(0.0, 0.0)]:+.1f} mm, bump -20.6 {z0[(-20.6, 0.0)]:+.1f} mm")
    print("\n## 3. Sensitivity, current car (one assumption changed at a time)\n")
    print("| assumption | value | report grid (to 38 deg) | |steer| <= 28 deg | |steer| <= 25 deg |")
    print("|---|---|---|---|---|")
    sweeps = [("barrel inner radius rb (mm)", "rb", [127.0, 135.0, 140.0, 150.0]),
              ("lip inner radius rf (mm)", "rf", [152.0, 155.0, 158.0, 161.0, 164.0, 167.0]),
              ("width between bead seats w (mm)", "w", [152.4, 165.1, 177.8, 190.5, 203.2]),
              ("flange thickness fw (mm)", "fw", [6.0, 9.0, 12.0, 15.0]),
              ("rim centre plane offset from F01 (mm, + outboard)", "off", [-10.0, -5.0, 0.0, 5.0, 10.0]),
              ("pushrod diameter (mm)", "dia", [12.0, 14.0, 16.0, 19.0, 20.0])]
    for lab, key, vals in sweeps:
        for v in vals:
            p = dict(BASE, **{key: v})
            if key == "rf":
                p["rb"] = min(p["rb"], v)
            r = [worst(cur, p, s)[0] for s in (REPORT_GRID, LOCK28, LOCK25)]
            print(f"| {lab} | {v:g} | {r[0]:+.1f} | {r[1]:+.1f} | {r[2]:+.1f} |")
    print("\n## 4. Largest inboard-edge distance e = w/2 + fw - offset (mm inboard of F01 along the spin axis) at "
          "which the current car is clear (build: e = 100.9 mm)\n")
    print("| pose set | lip radius rf (mm) | clear (>= 0 mm) for e <= | 5 mm required for e <= |")
    print("|---|---|---|---|")
    for name, sel in (("report grid (to 38 deg)", REPORT_GRID), ("|steer| <= 28 deg", LOCK28),
                      ("|steer| <= 25 deg", LOCK25)):
        for rf in (155.0, 161.0, 167.0):
            out = []
            for tgt in (0.0, 5.0):
                def g(e: float) -> float:
                    return worst(cur, dict(BASE, rf=rf, off=BASE["w"] / 2 + BASE["fw"] - e), sel)[0] - tgt
                out.append(brentq(g, 60.0, 130.0, xtol=0.05))
            print(f"| {name} | {rf:g} | {out[0]:.1f} | {out[1]:.1f} |")


if __name__ == "__main__":
    main()
