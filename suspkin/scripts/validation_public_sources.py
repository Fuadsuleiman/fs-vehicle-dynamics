"""Print every number quoted in reports/validation_public_sources.md (markdown tables).

Run from suspkin/:  python3 -I scripts/validation_public_sources.py
"""
from __future__ import annotations

import copy
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from suspkin.model import build_corner, load_hardpoints_dict  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.topology import corner_mobility  # noqa: E402
from suspkin.topology.axle import AxleError, axle_from_dict, build_axle  # noqa: E402
from validation import chrono as C  # noqa: E402
from validation import knapczyk as K  # noqa: E402
from validation import race as R  # noqa: E402


def chrono() -> None:
    print("## Chrono geometric verification\n")
    print("| Template | suspkin topology | links checked | max link error over +-60 mm (mm) | design residual (mm) |"
          " Grubler / numerical mobility | camber at -60 / +60 mm (deg) | toe at -60 / +60 mm (deg) |"
          " WC y at -60 / +60 mm (mm) |")
    print("|---|---|---|---|---|---|---|---|---|")
    for t in ("DoubleWishbone", "MacPhersonStrut", "MultiLink", "SemiTrailingArm"):
        doc = C.load_case(t)
        m = build_corner(next(iter(load_hardpoints_dict(copy.deepcopy(doc)).corners.values())))
        raw = C.read_json(C.DATA / "suspension" / C.CASES[t][0])
        L0 = C.chrono_link_lengths(raw)
        err, q = 0.0, None
        kw = {"rack_travel": 0.0} if "rack_travel" in m.drivers else {}
        for z in np.arange(-60.0, 61.0, 10.0):
            p = solve_pose(m, q, wheel_centre_z=float(z), **kw) if q is not None else \
                solve_pose(m, wheel_centre_z=float(z), **kw)
            q = p.q
            X = m.system.state(p.q)
            for key, L in L0.items():
                a, b = key.split("-")
                err = max(err, abs(float(np.linalg.norm(X.pt(a) - X.pt(b))) - L))
        rep = corner_mobility(m)
        cur = C.suspkin_curve(doc, [-60.0, 60.0])
        print(f"| {t} | {m.topology_name} | {len(L0)} | {err:.1e} | {m.system.checksum(m.q0, m.p0):.1e} | "
              f"{rep.grubler.mobility} / {rep.numerical_mobility} | {cur['camber_deg'][0]:+.3f} / "
              f"{cur['camber_deg'][1]:+.3f} | {cur['toe_deg'][0]:+.3f} / {cur['toe_deg'][1]:+.3f} | "
              f"{cur['wc_y_mm'][0]:.2f} / {cur['wc_y_mm'][1]:.2f} |")
    rank, s = C.rigid_axle_locator_rank(C.read_json(C.DATA / "suspension" / "SolidAxle.json"))
    try:
        axle_from_dict(C.load_case("SolidAxle", include_trackbar=True))
        msg = "accepted"
    except AxleError as e:
        msg = str(e).splitlines()[-1].strip()
    m4 = build_axle(axle_from_dict(C.load_case("SolidAxle", include_trackbar=False)))
    print(f"\nSolidAxle: independent locator rank {rank} (singular values {np.round(s, 4).tolist()}), "
          f"mobility {6 - rank}; suspkin with track bar: {msg}; four links alone: mobility {m4.mobility}.\n")


def knapczyk() -> None:
    print("## Knapczyk Fig. 3 (kinematic rig), s11 Route A / C\n")
    print("| SRQ | n | band +-2s (mean) | abs |E| avg +- CI90 | |E| max (at o_z) +- CI | mean signed E | d avg / max |"
          " inside band | offset-removed |E| avg / max | suspkin - paper model max | requirement | adequacy |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for q, t in K.metrics_table().items():
        print(f"| {q} | {t['n_points']} | {t['band_half_width_mean']:.3f} | {t['abs_avg']:.3f} +- {t['ci_avg']:.3f} |"
              f" {t['abs_max']:.3f} ({t['z_at_max']:+.0f} mm) +- {t['ci_at_max']:.3f} | {t['mean_signed_error']:+.3f} |"
              f" {t['d_avg']:.3f} / {t['d_max']:.3f} | {100 * t['fraction_inside_band']:.0f} % |"
              f" {t['incr_abs_avg']:.3f} / {t['incr_abs_max']:.3f} | {t['suspkin_minus_paper_model_max']:.3f} |"
              f" {t['requirement']} | {t['adequacy']} |")
    p = K.predict([20.0])
    print("\nDatum o_z = 20 mm: " + ", ".join(f"{k} {float(v[0]):.4f}" for k, v in p.items()))
    print("\n## Knapczyk Fig. 7 (compliance rig) at f_x = -1 kN\n")
    print("| component | measured regression | band +-2s | M1 (E, d) | M2 (E, d) | M3 (E, d) |")
    print("|---|---|---|---|---|---|")
    for q, r in K.compliance_table().items():
        cells = " | ".join(f"{r[m]:+.3f} ({r[m + '_error']:+.3f}, {r[m + '_d']:.3f})" for m in ("M1", "M2", "M3"))
        print(f"| {q} | {r['regression']:+.3f} | {r['half_width']:.3f} | {cells} |")


def race() -> None:
    print("\n## RACE demo KPIs\n")
    print("| KPI | unit | RACE | suspkin | diff | rounding +- | category | verdict | note |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in R.compare():
        sv = "" if math.isnan(r["suspkin"]) else f"{r['suspkin']:.4g}"
        dv = "" if math.isnan(r["diff"]) else f"{r['diff']:+.3g}"
        print(f"| {r['kpi']} | {r['unit']} | {r['race']} | {sv} | {dv} | {r['half_unit']:g} | {r['category']} | "
              f"{r['verdict']} | {r['note']} |")
    k = R.kpis()
    print("\nExtra: " + ", ".join(f"{n} {k[n]:.4f}" for n in (
        "castor_angle", "kingpin_inclination", "castor_trail", "scrub_radius", "bump_camber",
        "percent_ackermann_full_rack", "ackermann_steer_axis_track_mm", "bump_steer_fit_pm50")))


if __name__ == "__main__":
    chrono()
    knapczyk()
    race()
