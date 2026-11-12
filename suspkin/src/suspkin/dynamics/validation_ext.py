"""Verification cases of the link loads over a run, the MF 6.1 tyre and the tyre thermal model
(docs/dynamics_validation.md §11 to §14). Registered in ``dynamics.validation.CASES`` (``python -m suspkin dynamics
validate``), tested by ``tests/validation/test_dynamics_validation.py``."""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from pathlib import Path

# (not imported from dynamics.validation, which imports this module to register the cases)
BASELINE = Path(__file__).resolve().parents[3] / "data" / "examples" / "generic_fs_car" / "dynamics" / "baseline.yaml"


def _check(name: str, sim: float, ref: float, tol: float, unit: str, rel: bool = True, note: str = "") -> dict:
    err = (sim - ref) / ref if rel else sim - ref
    return {"name": name, "sim": sim, "analytic": ref, "error": err, "tolerance": tol, "relative": rel,
            "unit": unit, "pass": abs(err) <= tol, "note": note}

_CACHE: dict[str, Any] = {}


def skidpad_loads_run(arb_Nm_per_deg: float = 300.0) -> dict[str, Any]:
    """The generic car on the skidpad (front ARB on, so the drop link is in the structure) with the link loads."""
    key = f"skidpad{arb_Nm_per_deg}"
    if key not in _CACHE:
        from suspkin.dynamics import tracks
        from suspkin.dynamics.build import build_car
        from suspkin.dynamics.linkloads import LoadRecorder, compute_run_loads
        from suspkin.dynamics.setup import load_setup
        from suspkin.dynamics.simulate import simulate
        car = build_car(load_setup(BASELINE).with_values({"arb.front.at_bar_Nm_per_deg": arb_Nm_per_deg}))
        rec = LoadRecorder(car)
        run = simulate(car, tracks.skidpad(), samplers=[rec])
        _CACHE[key] = {"car": car, "run": run, "res": compute_run_loads(car, run, rec)}
    return _CACHE[key]


def steady_instant(run: Any) -> int:
    """A sample in the middle of the longest quasi-steady stretch of the second right-hand lap."""
    from suspkin.dynamics.simulate import steady_mask
    c = run.channels
    m = steady_mask(c, run.meta.get("log_hz", 100.0)) & (c["ay"] < -0.5)
    idx = np.flatnonzero(m)
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
    best = max(runs, key=len)
    return int(best[len(best) // 2])


def quasi_static_reference(res: dict[str, Any], k: int, ci: int) -> Any:
    """The engine's quasi-static solver (``forces.structure.corner_loads``) for corner ci at sample k, written
    independently of ``linkloads.exact_corner``: the corner's whole upright load as one force at the wheel centre
    (PatchLoad body force) and one moment about it (no patch force, so no spin-torque bookkeeping), at the pose
    solved from scratch at the sample's bump and rack, the drop link from both sides' exact lever angles."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.arb.loads import drop_link_point_load
    from suspkin.dynamics.linkloads import AXLE_OF, LoadsContext, SIDES
    from suspkin.forces.structure import PatchLoad, corner_loads
    from suspkin.outputs.pose import solve_pose
    d = res["data"]
    ctx = _CACHE.setdefault("ctx", LoadsContext.for_car(_CACHE[next(k_ for k_ in _CACHE if k_.startswith("skidpad"))]
                                                       ["car"]))
    ax = ctx.axles[AXLE_OF[ci]]
    m = ax.model

    def pose(cj: int) -> Any:
        r = d["rack"][k] * (-1.0 if SIDES[cj] == "right" else 1.0) if AXLE_OF[ci] == "front" else 0.0
        tr = {"wheel_centre_z": float(d["s"][k, cj] * 1e3)}
        if "rack_travel" in m.drivers:
            tr["rack_travel"] = float(r)
        return solve_pose(m, **tr)
    p = pose(ci)
    F = d["F_tyre"][k, ci] + d["F_body"][k, ci]
    M = d["M_C"][k, ci] * 1e3
    pls = []
    if ax.spec_k is not None:
        po = pose(ci + 1 if SIDES[ci] == "left" else ci - 1)
        pl, _ = drop_link_point_load(ax.spec_k, m, p.q, lever_state(ax.spec_geo, m, po.q).theta, SIDES[ci])
        pls.append(pl)
    return corner_loads(m, p.q, PatchLoad((0.0, 0.0, 0.0), tuple(M), body_force=tuple(F)), side=SIDES[ci],
                        kappa_design=math.inf, point_loads=pls)


def loads_skidpad_case() -> list[dict]:
    """Link loads at a steady skidpad instant against the quasi-static solver for the same corner loads (0.1 %),
    the upright equilibrium at every sample and the dynamics closing through the spring member."""
    from suspkin.dynamics.linkloads import CORNERS
    R = skidpad_loads_run()
    res, run = R["res"], R["run"]
    k = steady_instant(run)
    worst, worst_name, n = 0.0, "", 0
    for ci, cn in enumerate(CORNERS):
        ref = quasi_static_reference(res, k, ci)
        big = max(abs(mf.axial_N) for mf in ref.members if mf.kind == "two_force")
        for mf in ref.members:
            key = f"link_{mf.name}_{cn}"
            if mf.kind != "two_force" or key not in res["channels"] or abs(mf.axial_N) < 0.02 * big:
                continue
            e = abs(res["channels"][key][k] - mf.axial_N) / abs(mf.axial_N)
            n += 1
            if e > worst:
                worst, worst_name = e, f"{cn} {mf.name}"
        for pk in ref.pickups[ref.idealisation]:
            key = f"pickup_{pk.point}_{cn}"
            mag = float(np.linalg.norm(pk.force_N))
            if key not in res["channels"] or mag < 0.02 * big:
                continue
            e = abs(res["channels"][key][k] - mag) / mag
            n += 1
            if e > worst:
                worst, worst_name = e, f"{cn} pickup {pk.point}"
    c = res["checks"]
    t = float(run.channels["time"][k])
    return [
        {"name": f"skidpad, t = {t:.2f} s (a_y {run.channels['ay'][k]:.2f} g): largest member / pickup difference "
                 f"from the quasi-static solver ({n} loads, worst {worst_name})", "sim": worst, "analytic": 0.0,
         "tolerance": "< 0.1 %", "unit": "relative", "pass": worst < 1e-3, "note": ""},
        _check("upright ΣF / applied load, every sample", c["upright_force_residual_max"], 0.0, 1e-6, "relative",
               rel=False),
        _check("upright ΣM / (applied load × loaded radius), every sample", c["upright_moment_residual_max"], 0.0,
               1e-4, "relative", rel=False),
        _check("spring member force against the model's spring + damper + stop force, every sample",
               c["spring_closure_error_max"], 0.0, 2e-3, "relative", rel=False),
        _check("interpolated channels against the exact solves at the peaks", c["interp_error_max"], 0.0, 2e-3,
               "relative", rel=False),
    ]


def rainflow_case() -> list[dict]:
    """ASTM E1049-85 rainflow worked example (Fig. 6): −2, 1, −3, 5, −1, 3, −4, 4, −2."""
    from suspkin.forces.rainflow import rainflow
    c = rainflow([-2, 1, -3, 5, -1, 3, -4, 4, -2])
    got: dict[float, float] = {}
    for r, cnt in zip(c.range, c.count):
        got[float(r)] = got.get(float(r), 0.0) + float(cnt)
    want = {3.0: 0.5, 4.0: 1.5, 6.0: 0.5, 8.0: 1.0, 9.0: 0.5}
    return [{"name": f"ASTM E1049 example, range {r:g}", "sim": got.get(r, 0.0), "analytic": v, "tolerance": "exact",
             "unit": "cycles", "pass": got.get(r, 0.0) == v, "note": ""} for r, v in want.items()] + \
        [{"name": "ASTM E1049 example, no other ranges", "sim": sorted(got), "analytic": None, "tolerance": "exact",
          "unit": "", "pass": set(got) == set(want), "note": ""}]


def _mf_grid(n: int = 400, seed: int = 3) -> tuple[np.ndarray, ...]:
    rng = np.random.default_rng(seed)
    return (rng.uniform(150, 3000, n), rng.uniform(-0.4, 0.4, n), rng.uniform(-0.3, 0.3, n), rng.uniform(-0.1, 0.1, n),
            rng.uniform(0.5, 35, n))


def mf61_reduction_case() -> list[dict]:
    """MF 6.1 with the pressure at NOMPRES and every 6.1-only coefficient neutral against MF 5.2 of the same
    coefficients: at zero camber for the synthetic 5.2 file, and at any camber for it with PHY3 = PVY3 = 0 (the 5.2
    camber terms 6.1 replaced by PKY6, PKY7)."""
    from suspkin.tyre import SYNTHETIC_TYRE, parse_tir, tyre_from_tir
    txt = SYNTHETIC_TYRE.read_text()
    to61 = (lambda s: s.replace("'MF_05'", "'MF_61'").replace("FITTYP                    = 5",
                                                                "FITTYP                    = 61"))
    nocam = txt.replace("PHY3                      = 0.06", "PHY3                      = 0.0") \
        .replace("PVY3                      = -0.60", "PVY3                      = 0.0")
    Fz, k, a, g, v = _mf_grid()
    out = []
    for name, src, gam in (("zero camber, synthetic 5.2 coefficients", txt, 0.0 * g),
                           ("camber ±0.1 rad, PHY3 = PVY3 = 0", nocam, g)):
        t5 = tyre_from_tir(parse_tir(src))
        t6 = tyre_from_tir(parse_tir(to61(src), accept_mf61=True))
        f5, f6 = t5.forces(Fz, k, a, gam, v), t6.forces(Fz, k, a, gam, v)
        err = max(float(np.max(np.abs(getattr(f5, q) - getattr(f6, q)))) for q in ("Fx", "Fy", "Mz", "Mx", "My"))
        s5, s6 = t5.forces4(Fz, k, a, gam, v), t6.forces4(Fz, k, a, gam, v)
        err = max(err, max(float(np.max(np.abs(x - y))) for x, y in zip(s5, s6)))
        out.append({"name": f"MF 6.1 = MF 5.2, {name} (Fx, Fy, Mz, Mx, My; {len(Fz)} points, N and N m)", "sim": err,
                    "analytic": 0.0, "tolerance": "< 1e-9", "unit": "N", "pass": err < 1e-9, "note": ""})
    return out


def mf61_pressure_reference(Fz: float, kappa: float, alpha: float, gamma: float, p: float, c: dict) -> dict:
    """An independent transcription of the MF 6.1 pure-slip equations with pressure (Pacejka 2012 eqs 4.E9-4.E30,
    turn slip off, λ = 1, α and γ as angles): Fx0, Fy0, the cornering and slip stiffnesses and the trail peak D_t."""
    Fz0 = c["FNOMIN"]
    dfz = (Fz - Fz0) / Fz0
    dpi = (p - c["NOMPRES"]) / c["NOMPRES"]
    Cx = c["PCX1"]
    mux = (c["PDX1"] + c["PDX2"] * dfz) * (1 + c["PPX3"] * dpi + c["PPX4"] * dpi ** 2) * (1 - c["PDX3"] * gamma ** 2)
    Kx = Fz * (c["PKX1"] + c["PKX2"] * dfz) * math.exp(c["PKX3"] * dfz) * (1 + c["PPX1"] * dpi + c["PPX2"] * dpi ** 2)
    Ex = min((c["PEX1"] + c["PEX2"] * dfz + c["PEX3"] * dfz ** 2) * (1 - c["PEX4"] * math.copysign(1, kappa)), 1.0)
    Bx = Kx / (Cx * mux * Fz)
    Fx0 = mux * Fz * math.sin(Cx * math.atan(Bx * kappa - Ex * (Bx * kappa - math.atan(Bx * kappa))))
    Ky = c["PKY1"] * Fz0 * (1 + c["PPY1"] * dpi) * (1 - c["PKY3"] * abs(gamma)) * math.sin(
        c["PKY4"] * math.atan(Fz / ((c["PKY2"] + c["PKY5"] * gamma ** 2) * (1 + c["PPY2"] * dpi) * Fz0)))
    Kyg = Fz * (c["PKY6"] + c["PKY7"] * dfz) * (1 + c["PPY5"] * dpi)
    SVyg = Fz * (c["PVY3"] + c["PVY4"] * dfz) * gamma
    SHy = (Kyg * gamma - SVyg) / Ky
    ay = alpha + SHy
    muy = (c["PDY1"] + c["PDY2"] * dfz) * (1 + c["PPY3"] * dpi + c["PPY4"] * dpi ** 2) * (1 - c["PDY3"] * gamma ** 2)
    Cy = c["PCY1"]
    Ey = min((c["PEY1"] + c["PEY2"] * dfz) * (1 + c["PEY5"] * gamma ** 2 - (c["PEY3"] + c["PEY4"] * gamma)
                                             * math.copysign(1, ay)), 1.0)
    By = Ky / (Cy * muy * Fz)
    Fy0 = muy * Fz * math.sin(Cy * math.atan(By * ay - Ey * (By * ay - math.atan(By * ay)))) + SVyg
    Dt = Fz * (c["UNLOADED_RADIUS"] / Fz0) * (c["QDZ1"] + c["QDZ2"] * dfz) * (1 - c["PPZ1"] * dpi) * \
        (1 + c["QDZ3"] * abs(gamma) + c["QDZ4"] * gamma ** 2)
    return {"Fx0": Fx0, "Fy0": Fy0, "Kx": Kx, "Ky": Ky, "Dt": Dt, "mux": mux, "muy": muy}


def mf61_pressure_case() -> list[dict]:
    """MF 6.1 pressure sensitivity of the synthetic 6.1 tyre against ``mf61_pressure_reference`` at 60, 83 (nominal)
    and 110 kPa."""
    from suspkin.tyre import SYNTHETIC_TYRE_MF61, load_tir, load_tyre
    c = load_tir(SYNTHETIC_TYRE_MF61, accept_mf61=True).params
    t = load_tyre(SYNTHETIC_TYRE_MF61)
    worst = 0.0
    rows = []
    for p in (60e3, 83e3, 110e3):
        tp = t.with_pressure(p)
        for Fz in (500.0, 1100.0, 2200.0):
            for kappa, alpha, gamma in ((0.05, 0.06, 0.0), (-0.12, -0.15, 0.03), (0.2, 0.25, -0.05)):
                ref = mf61_pressure_reference(Fz, kappa, alpha, gamma, p, c)
                x = tp.fx0(np.array([Fz]), np.array([kappa]), np.array([gamma]))
                y = tp.fy0(np.array([Fz]), np.array([alpha]), np.array([gamma]))
                for got, want in ((x[0][0], ref["Fx0"]), (y["Fy0"][0], ref["Fy0"]), (x[2][0], ref["Kx"]),
                                  (y["Ky"][0], ref["Ky"])):
                    worst = max(worst, abs(float(got) - want) / max(abs(want), 1.0))
        ky = float(tp.fy0(np.array([1100.0]), np.array([0.0]), np.array([0.0]))["Ky"][0])
        mu = tp.peak_mu()[0]
        rows.append((p, ky, mu))
    out = [{"name": "Fx0, Fy0, K_xκ, K_yα against the independent transcription, 3 pressures × 3 loads × 3 slips",
            "sim": worst, "analytic": 0.0, "tolerance": "< 1e-10", "unit": "relative", "pass": worst < 1e-10,
            "note": ""}]
    for p, ky, mu in rows:
        out.append({"name": f"{p / 1e3:.0f} kPa: cornering stiffness at FNOMIN, peak μy", "sim": f"{-ky:.0f} N/rad, "
                    f"{mu:.3f}", "analytic": None, "tolerance": "information", "unit": "", "pass": True, "note": ""})
    return out


def thermal_case() -> list[dict]:
    """The lumped tyre temperature for a constant slip power against T_ss = T_amb + η P / h(V) and the exponential
    approach T_ss + (T0 − T_ss) e^(−h t / C), through the model's own update at a 1 ms step."""
    from suspkin.tyre.thermal import TyreThermal
    th = TyreThermal(n=1)
    P, V = np.array([1500.0]), np.array([15.0])
    h = float(th.h(V)[0])
    Tss = float(th.steady_temperature(P, V)[0])
    tau = th.heat_capacity_J_per_K / h
    dt = 1e-3
    worst = 0.0
    T0 = float(th.T[0])
    for step in range(1, int(5 * tau / dt) + 1):
        th.advance(P, V, dt)
        if step % 1000 == 0:
            ref = Tss + (T0 - Tss) * math.exp(-h * step * dt / th.heat_capacity_J_per_K)
            worst = max(worst, abs(float(th.T[0]) - ref))
    th2 = TyreThermal(n=1)
    for _ in range(int(40 * tau)):
        th2.advance(P, V, 1.0)
    return [_check("steady temperature after 40 time constants (°C)", float(th2.T[0]), Tss, 1e-9, "°C"),
            {"name": f"exponential approach over 5 time constants (τ = {tau:.0f} s), largest difference",
             "sim": worst, "analytic": 0.0, "tolerance": "< 1e-9 °C", "unit": "°C", "pass": worst < 1e-9, "note": ""}]


EXTRA_CASES = {"link_loads": loads_skidpad_case, "rainflow": rainflow_case, "mf61_reduction": mf61_reduction_case,
               "mf61_pressure": mf61_pressure_case, "tyre_thermal": thermal_case}
