"""Rim-clearance addendum to reports/ulm019_design_studies.md (phase 3). Every number in that report's section
"Rim clearance (phase 3)" comes from this script; it does not rerun the design optimisations.

    python scripts/ulm019_clearance_addendum.py          (about 15 minutes)

Cars: the current car (data/ulm019_front.yaml) and the committed Study A and Study B option geometries
(reports/ulm019_design_studies/A*.yaml, B*.yaml). Envelope: studies/ulm019_envelope.yaml (assumed 13 in rim,
link and rod-end sizes), with the pair list restricted to the rim pairs reported here.

Poses: the suspkin.sweep continuation (bump at zero rack, then rack at each bump, s06 Algorithm C) over
wheel-centre bump -20.6 ... +33.3 mm (the stated damper travel, phase-1 report) and rack -30 ... +30 mm in 0.5 mm
steps; a rack the tie rod cannot reach (beyond the toggle) is not a pose. Wheel steer (s02, left wheel) is
atan2(-a_x, a_y) of the spin axis a = WC - SP, as in scripts/review_phase3_check.py. Steer limits: |steer| <= 28 deg
(the Setup sheet's inner-lock estimate), |steer| <= 25 deg, and zero steer (rack 0). Clearance is signed (negative
= overlap), mm, from suspkin.clearance.pair_distances.

Then, for the current car with |steer| <= 28 deg: the largest inboard-edge distance e (mm inboard of F01 along the
spin axis, e = width/2 + flange_width - offset; the envelope gives 100.9 mm) at which the pushrod is clear of the
rim, and at which it keeps 5 mm, by moving the rim offset and solving with brentq (0.05 mm).
"""
from __future__ import annotations

import copy
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.clearance import envelope_from_dict, pair_distances  # noqa: E402
from suspkin.clearance.scene import auto_pairs, build_scene  # noqa: E402
from suspkin.solver.continuation import ContinuationOptions  # noqa: E402
from suspkin.sweeps import _follow, _model_of  # noqa: E402

ENV = ROOT / "studies" / "ulm019_envelope.yaml"
DS = "reports/ulm019_design_studies"
CARS = [("current car", "data/ulm019_front.yaml"),
        ("A0", f"{DS}/A0_toggle_mu10_at_30.yaml"), ("A1", f"{DS}/A1_toggle_margin_2mm.yaml"),
        ("A2", f"{DS}/A2_toggle_margin_5mm.yaml"), ("A3", f"{DS}/A3_toggle_margin_2mm_F11_only.yaml"),
        ("B0", f"{DS}/B0_ackermann_parallel_15mm_box.yaml"), ("B1", f"{DS}/B1_ackermann_keep_toggle.yaml"),
        ("B2", f"{DS}/B2_ackermann_parallel.yaml"), ("B3", f"{DS}/B3_ackermann_anti.yaml")]
BUMPS = [-20.6, -20.0, -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 33.3]
RACKS = sorted({round(x, 2) for x in np.arange(-30.0, 30.01, 0.5)})
PAIRS = [("tie_rod", "rim"), ("rod_end_TRO", "rim"), ("pushrod", "rim"),
         ("lower_front", "rim"), ("lower_rear", "rim"), ("upper_front", "rim"), ("upper_rear", "rim")]
COLS = [("tie rod", ["tie_rod~rim"]), ("F11 rod end", ["rod_end_TRO~rim"]), ("pushrod", ["pushrod~rim"]),
        ("wishbones", ["lower_front~rim", "lower_rear~rim", "upper_front~rim", "upper_rear~rim"])]
LIMITS = [("|steer| <= 28 deg", lambda r, s: abs(s) <= 28.0), ("|steer| <= 25 deg", lambda r, s: abs(s) <= 25.0),
          ("zero steer (rack 0)", lambda r, s: r == 0.0)]


def envelope(offset: float | None = None):  # noqa: ANN201
    doc = yaml.safe_load(ENV.read_text(encoding="utf-8"))
    doc = copy.deepcopy(doc)
    doc["pairs"] = [list(p) for p in PAIRS]
    if offset is not None:
        doc["rim"]["offset"] = offset
    return envelope_from_dict(doc, ENV.parent, str(ENV))


def steer(model, q) -> float:  # noqa: ANN001
    X = model.system.state(q)
    a = X.pt("WC") - X.pt("SP")
    return math.degrees(math.atan2(-a[0], a[1]))


def poses(path: str):  # noqa: ANN201
    """(model, [(bump, rack, steer deg, q)]) for every grid point the continuation reaches."""
    model, _, _ = _model_of(str(ROOT / path), None)
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    out = []
    line = _follow(model, model.q0, "wheel_centre_z", BUMPS, {}, o)
    for z in BUMPS:
        qz = line[z][0]
        if qz is None:
            continue
        col = _follow(model, qz, "rack_travel", RACKS, {"wheel_centre_z": z}, o)
        for r in RACKS:
            q = col[r][0]
            if q is not None:
                out.append((z, r, steer(model, q), q))
    return model, out


def worst(model, P, env, names, sel):  # noqa: ANN001, ANN201
    """Smallest clearance over the pairs ``names`` and the poses ``sel`` accepts: (mm, pair, bump, rack, steer)."""
    pairs = [p for p in auto_pairs(model, build_scene(model, model.q0, env), env) if p.name in names]
    best = (math.inf, "", math.nan, math.nan, math.nan)
    for z, r, s, q in P:
        if not sel(r, s):
            continue
        for n, (d, _, _) in pair_distances(model, q, env, pairs).items():
            if d < best[0]:
                best = (float(d), n, z, r, s)
    return best


def cell(b: tuple) -> str:
    return f"{b[0]:+.1f} ({b[2]:+g}, {b[3]:+g}, {b[4]:+.0f}°)"


def main() -> None:
    env = envelope()
    rp = env.rim_params
    e0 = rp["width"] / 2 + rp["flange_width"] - rp.get("offset", 0.0)
    print("## Envelope (assumptions, studies/ulm019_envelope.yaml)\n")
    print(f"rim: barrel inner radius {rp['barrel_radius']:g} mm, lip (bead-seat) inner radius {rp['flange_radius']:g} "
          f"mm, width between bead seats {rp['width']:g} mm, flanges {rp['flange_width']:g} mm, offset "
          f"{rp.get('offset', 0.0):g} mm (centre plane at F01): inboard edge e = {e0:.1f} mm inboard of F01")
    print(f"diameters: tie rod {env.diameters['tie_rod']:g}, pushrod {env.diameters['pushrod']:g}, wishbone "
          f"{env.diameters['wishbone']:g}, rod ends {env.rod_end_diameter:g} mm; required to the rim "
          f"{env.required.get('rim', 0.0):g} mm")
    print(f"grid: bump {BUMPS[0]:+g} ... {BUMPS[-1]:+g} mm ({len(BUMPS)}), rack {RACKS[0]:+g} ... {RACKS[-1]:+g} mm "
          f"step 0.5\n")
    P = {}
    for label, path in CARS:
        P[label] = poses(path)
        m, ps = P[label]
        s = [p[2] for p in ps]
        print(f"{label}: {len(ps)} poses solved; steer {min(s):+.1f} ... {max(s):+.1f} deg; "
              f"rack solved {min(p[1] for p in ps):+g} ... {max(p[1] for p in ps):+g} mm", flush=True)
    for lname, sel in LIMITS:
        print(f"\n## Minimum clearance to the rim (mm), {lname}; cell: min (bump, rack, steer)\n")
        print("| car | " + " | ".join(c for c, _ in COLS) + " |")
        print("|---" * (len(COLS) + 1) + "|")
        for label, _ in CARS:
            m, ps = P[label]
            cells = []
            for cname, names in COLS:
                b = worst(m, ps, env, names, sel)
                cells.append(cell(b) + (f" {b[1].split('~')[0]}" if cname == "wishbones" else ""))
            print(f"| {label} | " + " | ".join(cells) + " |", flush=True)
    m, ps = P["current car"]
    sel = LIMITS[0][1]
    sub = [p for p in ps if sel(p[1], p[2])]
    print("\n## Current car, |steer| <= 28 deg, lip radius as assumed: largest inboard-edge distance e (mm)\n")
    for tgt in (0.0, 5.0):
        def g(e: float) -> float:
            return worst(m, sub, envelope(offset=e0 - e), ["pushrod~rim"], sel)[0] - tgt
        e = brentq(g, 80.0, 110.0, xtol=0.05)
        print(f"pushrod clearance >= {tgt:g} mm for e <= {e:.1f} mm")


if __name__ == "__main__":
    main()
