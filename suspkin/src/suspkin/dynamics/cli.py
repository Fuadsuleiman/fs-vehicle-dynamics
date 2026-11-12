"""``python -m suspkin dynamics …``: run a setup on a track, sweep a parameter, run the verification cases, benchmark
the integrator, and summarise a tyre file (qualitatively: model, side, peak μ; never its coefficients).

    python -m suspkin dynamics run SETUP.yaml --track skidpad [--pct 0.85] [--store DIR] [--set KEY=VALUE ...]
    python -m suspkin dynamics sweep SETUP.yaml --key arb.front.at_bar_Nm_per_deg --values 0 150 300 --track skidpad
    python -m suspkin dynamics validate [--only understeer roll_lltd …] [--json OUT.json]
    python -m suspkin dynamics bench [SETUP.yaml]
    python -m suspkin dynamics tyre FILE.tir [--LMUY 0.6]
    python -m suspkin dynamics run SETUP.yaml --track rig4 --param input=sine_sweep pattern=heave amplitude_mm=3
    python -m suspkin dynamics run SETUP.yaml --track step_steer --road road.yaml --set compliance.enabled=true
    python -m suspkin dynamics sweep SETUP.yaml --key compliance.enabled --values false true --track step_steer
    python -m suspkin dynamics compliance SETUP.yaml     # compliance steer and camber, kingpin geometry, stiffnesses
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
    _track_args(r)
    sw = ds.add_parser("sweep", help="run one setup parameter over values in parallel")
    sw.add_argument("setup")
    sw.add_argument("--key", required=True)
    sw.add_argument("--values", nargs="+", required=True)
    sw.add_argument("--track", default="skidpad")
    sw.add_argument("--store", default="sim_runs")
    sw.add_argument("--workers", type=int)
    _track_args(sw)
    co = ds.add_parser("compliance", help="the setup's compliance coefficients, steering stiffness, kingpin geometry")
    co.add_argument("setup")
    va = ds.add_parser("validate", help="the verification cases against the analytical references")
    va.add_argument("--only", nargs="*")
    va.add_argument("--json")
    be = ds.add_parser("bench", help="integrator speed: µs per step and the real-time factor of the FS events")
    be.add_argument("setup", nargs="?")
    ty = ds.add_parser("tyre", help="summarise a .tir file (model, side, peak friction); no coefficients printed")
    ty.add_argument("file")
    ty.add_argument("--LMUX", type=float)
    ty.add_argument("--LMUY", type=float)


def _track_args(p: Any) -> None:
    p.add_argument("--param", nargs="*", default=[], metavar="KEY=VALUE",
                   help="track or rig parameters (YAML values), e.g. speed=12 or input=step for --track rig4")
    p.add_argument("--road", help="a YAML file with a list of road features (dynamics.road): bumps, kerbs, camber, "
                                  "profile, iso8608")


def _spec(t: str, a: Any = None) -> dict[str, Any]:
    spec: dict[str, Any] = {"kind": "csv", "path": t[4:]} if t.startswith("csv:") else {"kind": t}
    for x in getattr(a, "param", None) or []:
        k, v = x.split("=", 1)
        spec[k] = yaml.safe_load(v)
    if getattr(a, "road", None):
        doc = yaml.safe_load(Path(a.road).read_text())
        spec["road"] = doc.get("road", doc) if isinstance(doc, dict) else doc
    return spec


def run(a: Any) -> int:
    from suspkin.dynamics.setup import load_setup
    if a.dcmd == "run":
        from suspkin.dynamics.sweep import run_one
        s = load_setup(a.setup)
        if a.set:
            s = s.with_values({k: yaml.safe_load(v) for k, v in (x.split("=", 1) for x in a.set)})
        out = run_one(s.raw, str(s.base_dir), _spec(a.track, a), {"pct_of_limit": a.pct}, store=a.store)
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
        res = sweep(s, a.key, [yaml.safe_load(v) for v in a.values], _spec(a.track, a), a.store, workers=a.workers)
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
    if a.dcmd == "compliance":
        return _compliance(a.setup)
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


def _compliance(path: str) -> int:
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.ext import kingpin_summary
    from suspkin.dynamics.setup import load_setup
    s = load_setup(path)
    car = build_car(s.with_values({"compliance.enabled": True}))
    info = car.info.get("compliance", {})
    for ax in ("front", "rear"):
        c = info.get(f"compliance_{ax}") or {}
        if c:
            print(f"{ax}: compliance steer {c['steer_fy_deg_per_kN']:+.4f} deg/kN and camber "
                  f"{c['camber_fy_deg_per_kN']:+.4f} deg/kN per kN of Fy inboard at the contact patch, rack rigid "
                  f"(toe-in +, top out +); steer {c['steer_fx_deg_per_kN']:+.4f} deg/kN of free-rolling Fx, "
                  f"{c['steer_mz_deg_per_Nm']:+.5f} deg/N m of Mz")
    if "steering_stiffness_at_rack_N_per_mm" in info:
        print(f"steering stiffness at the rack: {info['steering_stiffness_at_rack_N_per_mm']:.0f} N/mm "
              "(rack mounting in series with the column through the C-factor)")
    if "chassis_segments_Nm_per_deg" in info:
        f, r = info["chassis_segments_Nm_per_deg"]
        print(f"chassis torsion {s.get('compliance.chassis_torsion_Nm_per_deg')} Nm/deg: segments front {f:.0f}, "
              f"rear {r:.0f} Nm/deg (split at the sprung CG)")
    k = kingpin_summary(s)
    print(f"front kingpin at design: caster {k['caster_deg']:.2f} deg, KPI {k['kpi_deg']:.2f} deg, scrub radius "
          f"{k['scrub_radius_mm']:.1f} mm, mechanical trail {k['trail_mm']:.1f} mm, steering arm "
          f"{abs(k['steering_arm_mm']):.1f} mm")
    st = car.info.get("steering", {})
    if st:
        print(f"steering: C-factor {st['c_factor_mm_per_rev']:g} mm/rev, rack friction {st['rack_friction_N']:g} N, "
              f"power assist {st['power_assist']:g}")
    if not s.get("compliance.enabled"):
        print("note: compliance.enabled is false in this setup (runs are rigid); the values above are what it gives "
              "when enabled")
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
