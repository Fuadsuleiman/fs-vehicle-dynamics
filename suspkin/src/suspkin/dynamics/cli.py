"""``python -m suspkin dynamics …``: run a setup on a track, sweep a parameter, run the verification cases, benchmark
the integrator, and summarise a tyre file (qualitatively: model, side, peak μ; never its coefficients).

    python -m suspkin dynamics run SETUP.yaml --track skidpad [--pct 0.85] [--store DIR] [--set KEY=VALUE ...]
    python -m suspkin dynamics sweep SETUP.yaml --key arb.front.at_bar_Nm_per_deg --values 0 150 300 --track skidpad
    python -m suspkin dynamics validate [--only understeer roll_lltd …] [--json OUT.json]
    python -m suspkin dynamics bench [SETUP.yaml]
    python -m suspkin dynamics tyre FILE.tir [--LMUY 0.6]
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import yaml


def add_parser(sub: Any) -> None:
    dy = sub.add_parser("dynamics", help="full-vehicle dynamics: run, sweep, validate, bench, tyre summary")
    ds = dy.add_subparsers(dest="dcmd", required=True)
    r = ds.add_parser("run", help="run a setup on a track and store the run")
    r.add_argument("setup")
    r.add_argument("--track", default="skidpad", help="accel | skidpad | csv:PATH | step_steer | ramp_steer | bump | "
                                                       "kerb | sine | circle")
    r.add_argument("--pct", type=float, default=0.85, help="driver's share of the GG-V limit (default 0.85)")
    r.add_argument("--store", default="sim_runs", help="run store folder (default ./sim_runs)")
    r.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE", help="setup changes (YAML values)")
    sw = ds.add_parser("sweep", help="run one setup parameter over values in parallel")
    sw.add_argument("setup")
    sw.add_argument("--key", required=True)
    sw.add_argument("--values", nargs="+", required=True)
    sw.add_argument("--track", default="skidpad")
    sw.add_argument("--store", default="sim_runs")
    sw.add_argument("--workers", type=int)
    va = ds.add_parser("validate", help="the verification cases against the analytical references")
    va.add_argument("--only", nargs="*")
    va.add_argument("--json")
    be = ds.add_parser("bench", help="integrator speed: µs per step and the real-time factor of the FS events")
    be.add_argument("setup", nargs="?")
    ty = ds.add_parser("tyre", help="summarise a .tir file (model, side, peak friction); no coefficients printed")
    ty.add_argument("file")
    ty.add_argument("--LMUX", type=float)
    ty.add_argument("--LMUY", type=float)


def _spec(t: str) -> dict[str, Any]:
    if t.startswith("csv:"):
        return {"kind": "csv", "path": t[4:]}
    return {"kind": t}


def run(a: Any) -> int:
    from suspkin.dynamics.setup import load_setup
    if a.dcmd == "run":
        from suspkin.dynamics.sweep import run_one
        s = load_setup(a.setup)
        if a.set:
            s = s.with_values({k: yaml.safe_load(v) for k, v in (x.split("=", 1) for x in a.set)})
        out = run_one(s.raw, str(s.base_dir), _spec(a.track), {"pct_of_limit": a.pct}, store=a.store)
        t = out["timing"].get("time_s")
        print(f"{out['name']}: {out['status']}" + (f", time {t:.3f} s" if t is not None else ""))
        for k, v in out["summary"].items():
            if isinstance(v, float):
                print(f"  {k}: {v:.4g}")
        for e in out["events"]:
            print(f"  [{e['severity']}] {e['t']:.2f} s {e['message']}")
        print(f"  real-time factor {out['perf']['realtime_factor']:.2f}; stored as {out['id']} in {a.store}")
        return 0 if out["status"] == "completed" else 2
    if a.dcmd == "sweep":
        from suspkin.dynamics.sweep import sweep
        s = load_setup(a.setup)
        res = sweep(s, a.key, [yaml.safe_load(v) for v in a.values], _spec(a.track), a.store, workers=a.workers)
        for v, r in zip(a.values, res):
            t = r["timing"].get("time_s")
            print(f"{a.key} = {v}: {r['status']}" + (f", {t:.3f} s" if t is not None else "") + f"  ({r['id']})")
        return 0
    if a.dcmd == "validate":
        from suspkin.dynamics.validation import run_all
        res = run_all(a.only)
        ok = True
        for case, rows in res.items():
            print(case)
            for r in rows:
                ok &= bool(r["pass"])
                ref = "" if r.get("analytic") is None else f" vs {r['analytic']:.4g}"
                sim = r["sim"] if not isinstance(r["sim"], float) else f"{r['sim']:.4g}"
                print(f"  {'PASS' if r['pass'] else 'FAIL'}  {r['name']}: {sim}{ref} {r.get('unit', '')} "
                      f"(tolerance {r['tolerance']})")
        if a.json:
            Path(a.json).write_text(json.dumps(res, indent=1, default=str))
        return 0 if ok else 2
    if a.dcmd == "bench":
        return _bench(a.setup)
    if a.dcmd == "tyre":
        from suspkin.tyre import load_tyre
        sc = {k: v for k, v in (("LMUX", a.LMUX), ("LMUY", a.LMUY)) if v is not None}
        t = load_tyre(a.file, sc)
        s = t.summary()
        print(f"model {s['model']}, side {s['tyre_side']}, USE_MODE {s['use_mode']}")
        print(f"peak mu_y {s['peak_mu_y']:.2f} at {abs(s['peak_alpha_deg']):.1f} deg, peak mu_x {s['peak_mu_x']:.2f} "
              f"at FNOMIN (LMUX {s['LMUX']:g}, LMUY {s['LMUY']:g})")
        for w in s["warnings"]:
            print(f"warning: {w}")
        return 0
    return 1


def _bench(path: str | None) -> int:
    import numpy as np

    from suspkin.dynamics import tracks
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.model import Inputs, initial_state, static_equilibrium
    from suspkin.dynamics.qss import ggv_for
    from suspkin.dynamics.simulate import simulate
    from suspkin.dynamics.validation import BASELINE
    car = load_car(path or BASELINE)
    m = car.model()
    st = static_equilibrium(m, initial_state(m, 15.0), solve_preload=False)
    n = 2000
    t0 = time.perf_counter()
    for _ in range(n):
        st, _ = m.step(st, Inputs(rack=-3.0, drive=np.full(4, 20.0)), 1e-3)
    us = (time.perf_counter() - t0) / n * 1e6
    print(f"model step: {us:.0f} µs (h = 1 ms: {1e3 / us:.2f} × real time for the bare model)")
    ggv_for(car)
    for name, tr in (("acceleration", tracks.acceleration()), ("skidpad", tracks.skidpad())):
        r = simulate(car, tr)
        print(f"{name}: simulated {r.perf['sim_s']:.2f} s in {r.perf['wall_s']:.2f} s wall, "
              f"{r.perf['realtime_factor']:.2f} × real time ({r.perf['us_per_step']:.0f} µs per step with driver and "
              f"logging); result {r.timing.get('time_s')}")
    return 0
