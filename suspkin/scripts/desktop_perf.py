"""Desktop-app engine timings and the interpolation error of the drag fast path (ULM019).

    python scripts/desktop_perf.py

Prints: the precompute time of each fine table (one at a time, no other load), the exact-solve time, and the largest
difference between the linearly interpolated 0.25 mm table and the exact solve at 40 bumps between the rows.
"""
from __future__ import annotations

import statistics
import time

import numpy as np

from suspkin.server.session import Session


def main() -> None:
    s = Session()
    t0 = time.perf_counter()
    s.open(example="ulm019")
    print(f"open: {time.perf_counter() - t0:.3f} s")
    for kind, axle in (("bump", "front"), ("bump", "rear"), ("rack", "front")):
        t = s.table(kind, axle, 0.0, -30.0, 30.0, 0.25)
        print(f"{kind} table {axle}: {t['rows']} rows in {t['compute_s']:.2f} s")
    r = s.roll_table(0.0, -3.0, 3.0, 0.1)
    print(f"roll table: {len(r['x'])} poses in {r['compute_s']:.2f} s")
    times = []
    for b in np.linspace(-24, 24, 20):
        t1 = time.perf_counter()
        s.solve("FL", float(b), 0.0)
        times.append(time.perf_counter() - t1)
    print(f"exact corner solve: median {1000 * statistics.median(times):.1f} ms, max {1000 * max(times):.1f} ms")
    t = s.table("bump", "front", 0.0, -30.0, 30.0, 0.25)
    x = np.array(t["x"])
    worst: dict[str, float] = {}
    rng = np.random.default_rng(1)
    for b in rng.uniform(-29.5, 29.5, 40):
        ex = s.solve("FL", float(b), 0.0)
        for k in ("motion_ratio", "camber_deg", "toe_deg", "damper_length_mm", "wheel_rate_N_per_mm"):
            yi = float(np.interp(b, x, np.array(t["columns"][k], float)))
            worst[k] = max(worst.get(k, 0.0), abs(yi - ex["readouts"][k]))
        pi = np.array([np.interp(b, x, [p[i] for p in t["points"]["UBJ"]]) for i in range(3)])
        worst["UBJ_mm"] = max(worst.get("UBJ_mm", 0.0), float(np.linalg.norm(pi - np.array(ex["points"]["UBJ"]))))
    print("largest interpolation error (0.25 mm table vs exact): " + ", ".join(f"{k} {v:.2e}" for k, v in worst.items()))


if __name__ == "__main__":
    main()
