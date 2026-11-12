"""``python -m suspkin dynamics …``: run a setup on a track, sweep a parameter, run the verification cases, benchmark
the integrator, and summarise a tyre file (qualitatively: model, side, peak μ; never its coefficients).

    python -m suspkin dynamics run SETUP.yaml --track skidpad [--pct 0.85] [--store DIR] [--set KEY=VALUE ...]
    python -m suspkin dynamics sweep SETUP.yaml --key arb.front.at_bar_Nm_per_deg --values 0 150 300 --track skidpad
    python -m suspkin dynamics validate [--only understeer roll_lltd …] [--json OUT.json]
    python -m suspkin dynamics bench [SETUP.yaml]
    python -m suspkin dynamics tyre FILE.tir [--LMUY 0.6] [--pressure-kPa 90]
    python -m suspkin dynamics loads RUN_ID [--store DIR] [--fea OUT.csv] [--rainflow OUT.csv]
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
    ty.add_argument("--pressure-kPa", type=float, dest="pressure_kPa", help="inflation pressure (MF 6.1 files)")
    lo = ds.add_parser("loads", help="link and pickup loads over a stored run: peak table, FEA and rainflow CSV")
    lo.add_argument("run_id")
    lo.add_argument("--store", default="sim_runs", help="run store folder (default ./sim_runs)")
    lo.add_argument("--fea", metavar="OUT.csv", help="write the top-N peak instants as FEA load cases (loads CSV)")
    lo.add_argument("--rainflow", metavar="OUT.csv", help="write the rainflow cycle histograms per member")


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
        ld = out.get("loads") or {}
        if ld.get("status") == "ok":
            print(f"  link loads stored ({ld['wall_s']:.1f} s): python -m suspkin dynamics loads {out['id']} "
                  f"--store {a.store}")
        elif ld:
            print(f"  link loads: {ld.get('status')}: {ld.get('message', '')}")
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
    if a.dcmd == "loads":
        return _loads(a)
    if a.dcmd == "bench":
        return _bench(a.setup)
    if a.dcmd == "tyre":
        from suspkin.tyre import load_tyre
        sc = {k: v for k, v in (("LMUX", a.LMUX), ("LMUY", a.LMUY)) if v is not None}
        t = load_tyre(a.file, sc, pressure_Pa=None if a.pressure_kPa is None else a.pressure_kPa * 1e3)
        s = t.summary()
        print(f"model {s['model']}, side {s['tyre_side']}, USE_MODE {s['use_mode']}")
        if s["model"] == "MF61":
            rng = s.get("pressure_range_kPa")
            print(f"pressure {s['pressure_kPa']:.0f} kPa (nominal {s['nominal_pressure_kPa']:.0f} kPa"
                  + (f", fitted {rng[0]:.0f} to {rng[1]:.0f} kPa" if rng else "") + "), turn slip off")
        print(f"peak mu_y {s['peak_mu_y']:.2f} at {abs(s['peak_alpha_deg']):.1f} deg, peak mu_x {s['peak_mu_x']:.2f} "
              f"at FNOMIN (LMUX {s['LMUX']:g}, LMUY {s['LMUY']:g})")
        for w in s["warnings"]:
            print(f"warning: {w}")
        return 0
    return 1


def _loads(a: Any) -> int:
    from suspkin.dynamics import linkloads as LL
    try:
        doc, _ = LL.load_loads(a.store, a.run_id)
    except KeyError as exc:
        print(f"error: {str(exc).strip(chr(39))}")
        return 2
    print(f"{'member':42s} {'max tension N':>14s} {'at s':>8s} {'max compression N':>18s} {'at s':>8s}")
    for p in doc["peaks"]:
        if p["kind"] != "member":
            continue
        te, co = p.get("tension"), p.get("compression")
        def f(x: Any, key: str, w: int, d: int) -> str:
            return f"{x[key]:{w}.{d}f}" if x else f"{'-':>{w}s}"
        print(f"{p['corner'] + ' ' + p['label']:42s} {f(te, 'value_N', 14, 0)} {f(te, 't', 8, 2)} "
              f"{f(co, 'value_N', 18, 0)} {f(co, 't', 8, 2)}")
    c = doc["checks"]
    print(f"checks: upright force residual {c['upright_force_residual_max']:.1e}, moment "
          f"{c['upright_moment_residual_max']:.1e}; spring closure {c['spring_closure_error_max']:.1e}; channels "
          f"against the exact solves {c['interp_error_max']:.1e}")
    for ins in doc["instants"]:
        print(f"  {ins['name']}: {ins['load_case']} at {ins['distance_m']:.1f} m")
    for kind, out in (("fea", a.fea), ("rainflow", a.rainflow)):
        if out:
            Path(out).write_text(LL.export_text(a.store, a.run_id, kind))
            print(f"wrote {out}")
    return 0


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
