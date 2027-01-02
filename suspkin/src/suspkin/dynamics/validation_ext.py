"""Verification cases of the link loads over a run, the MF 6.1 tyre and the tyre thermal model
(docs/dynamics_validation.md §11 to §14). Registered in ``dynamics.validation.CASES`` (``python -m suspkin dynamics
validate``), tested by ``tests/validation/test_dynamics_validation.py``."""
from __future__ import annotations

import math
from typing import Any, Mapping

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
    """MF 6.1 with the pressure at NOMPRES and every 6.1-only coefficient neutral (zero, PKY4 = 2, QSY7 = 1: the
    6.1 rolling-resistance moment leads with Fz0 (Fz/Fz0)^QSY7, so it is MF 5.2's Fz lead only for QSY7 = 1) against
    MF 5.2 of the same coefficients: at zero camber for the synthetic 5.2 file, and at any camber for it with PHY3 = PVY3 = 0 (the 5.2
    camber terms 6.1 replaced by PKY6, PKY7)."""
    from suspkin.tyre import SYNTHETIC_TYRE, parse_tir, tyre_from_tir
    txt = SYNTHETIC_TYRE.read_text(encoding="utf-8")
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


def _lp(lam: float) -> float:
    """λ′μ = A_μ λ*μ / (1 + (A_μ − 1) λ*μ), A_μ = 10 (Pacejka 2012 eq. 4.E8)."""
    return 10.0 * lam / (1.0 + 9.0 * lam)


def mf61_pressure_reference(Fz: float, kappa: float, alpha: float, gamma: float, p: float, c: dict,
                            lmux: float = 1.0, lmuy: float = 1.0) -> dict:
    """An independent transcription of the MF 6.1 pure-slip equations with pressure (Pacejka 2012 eqs 4.E9-4.E30,
    turn slip off, every λ = 1 but λ*μx = ``lmux``, λ*μy = ``lmuy``, α and γ as angles): Fx0, Fy0 (with the
    horizontal and vertical shifts S_Hx, S_Vx, S_Hy, S_Vy and λ′μ), the cornering and slip stiffnesses and the trail
    peak D_t."""
    Fz0 = c["FNOMIN"]
    dfz = (Fz - Fz0) / Fz0
    dpi = (p - c["NOMPRES"]) / c["NOMPRES"]
    sgn = lambda x: math.copysign(1.0, x) if x != 0 else 0.0  # noqa: E731
    Cx = c["PCX1"]
    SHx = c.get("PHX1", 0.0) + c.get("PHX2", 0.0) * dfz
    kx = kappa + SHx
    mux = (c["PDX1"] + c["PDX2"] * dfz) * (1 + c["PPX3"] * dpi + c["PPX4"] * dpi ** 2) * (1 - c["PDX3"] * gamma ** 2) \
        * lmux
    Kx = Fz * (c["PKX1"] + c["PKX2"] * dfz) * math.exp(c["PKX3"] * dfz) * (1 + c["PPX1"] * dpi + c["PPX2"] * dpi ** 2)
    Ex = min((c["PEX1"] + c["PEX2"] * dfz + c["PEX3"] * dfz ** 2) * (1 - c["PEX4"] * sgn(kx)), 1.0)
    Bx = Kx / (Cx * mux * Fz)
    SVx = Fz * (c.get("PVX1", 0.0) + c.get("PVX2", 0.0) * dfz) * _lp(lmux)
    Fx0 = mux * Fz * math.sin(Cx * math.atan(Bx * kx - Ex * (Bx * kx - math.atan(Bx * kx)))) + SVx
    Ky = c["PKY1"] * Fz0 * (1 + c["PPY1"] * dpi) * (1 - c["PKY3"] * abs(gamma)) * math.sin(
        c["PKY4"] * math.atan(Fz / ((c["PKY2"] + c["PKY5"] * gamma ** 2) * (1 + c["PPY2"] * dpi) * Fz0)))
    Kyg = Fz * (c["PKY6"] + c["PKY7"] * dfz) * (1 + c["PPY5"] * dpi)
    SVyg = Fz * (c["PVY3"] + c["PVY4"] * dfz) * gamma * _lp(lmuy)
    SVy = Fz * (c.get("PVY1", 0.0) + c.get("PVY2", 0.0) * dfz) * _lp(lmuy) + SVyg
    SHy = c.get("PHY1", 0.0) + c.get("PHY2", 0.0) * dfz + (Kyg * gamma - SVyg) / Ky
    ay = alpha + SHy
    muy = (c["PDY1"] + c["PDY2"] * dfz) * (1 + c["PPY3"] * dpi + c["PPY4"] * dpi ** 2) * (1 - c["PDY3"] * gamma ** 2) \
        * lmuy
    Cy = c["PCY1"]
    Ey = min((c["PEY1"] + c["PEY2"] * dfz) * (1 + c["PEY5"] * gamma ** 2 - (c["PEY3"] + c["PEY4"] * gamma)
                                             * sgn(ay)), 1.0)
    By = Ky / (Cy * muy * Fz)
    Fy0 = muy * Fz * math.sin(Cy * math.atan(By * ay - Ey * (By * ay - math.atan(By * ay)))) + SVy
    Dt = Fz * (c["UNLOADED_RADIUS"] / Fz0) * (c["QDZ1"] + c["QDZ2"] * dfz) * (1 - c["PPZ1"] * dpi) * \
        (1 + c["QDZ3"] * abs(gamma) + c["QDZ4"] * gamma ** 2)
    return {"Fx0": Fx0, "Fy0": Fy0, "Kx": Kx, "Ky": Ky, "Dt": Dt, "mux": mux, "muy": muy, "By": By, "Cy": Cy,
            "SHy": SHy, "SVy": SVy, "dfz": dfz, "dpi": dpi}


def mf61_reference(Fz: float, kappa: float, alpha: float, gamma: float, Vx: float, p: float, c: dict,
                   lmux: float = 1.0, lmuy: float = 1.0) -> dict:
    """An independent transcription of the full MF 6.1 steady state (Pacejka 2012 §4.3.2 / 4.E: pure slip
    ``mf61_pressure_reference``, combined slip 4.E50-4.E68, M_x 4.E69, M_y 4.E70 led by Fz0 with (Fz/Fz0)^QSY7,
    the combined aligning moment 4.E71-4.E78), λ as in ``mf61_pressure_reference``, Vx > 0: Fx, Fy, Mz, Mx, My."""
    r = mf61_pressure_reference(Fz, kappa, alpha, gamma, p, c, lmux, lmuy)
    q = lambda k: c.get(k, 0.0)  # noqa: E731
    Fz0, R0, dfz, dpi = c["FNOMIN"], c["UNLOADED_RADIUS"], r["dfz"], r["dpi"]
    sgn = lambda x: math.copysign(1.0, x) if x != 0 else 0.0  # noqa: E731
    # combined Fx (4.E50-E57)
    Bxa = (q("RBX1") + q("RBX3") * gamma ** 2) * math.cos(math.atan(q("RBX2") * kappa))
    Cxa, Exa, SHxa = c.get("RCX1", 1.0), min(q("REX1") + q("REX2") * dfz, 1.0), q("RHX1")
    G = lambda B, C, E, x: math.cos(C * math.atan(B * x - E * (B * x - math.atan(B * x))))  # noqa: E731
    Fx = G(Bxa, Cxa, Exa, alpha + SHxa) / G(Bxa, Cxa, Exa, SHxa) * r["Fx0"]
    # combined Fy (4.E58-E68)
    DVyk = r["muy"] * Fz * (q("RVY1") + q("RVY2") * dfz + q("RVY3") * gamma) * math.cos(math.atan(q("RVY4") * alpha))
    SVyk = DVyk * math.sin(q("RVY5") * math.atan(q("RVY6") * kappa))
    SHyk = q("RHY1") + q("RHY2") * dfz
    Byk = (q("RBY1") + q("RBY4") * gamma ** 2) * math.cos(math.atan(q("RBY2") * (alpha - q("RBY3"))))
    Cyk, Eyk = c.get("RCY1", 1.0), min(q("REY1") + q("REY2") * dfz, 1.0)
    Fy = G(Byk, Cyk, Eyk, kappa + SHyk) / G(Byk, Cyk, Eyk, SHyk) * r["Fy0"] + SVyk
    # aligning moment (4.E31-E49, 4.E71-E78)
    Ky = r["Ky"]
    SHt = q("QHZ1") + q("QHZ2") * dfz + (q("QHZ3") + q("QHZ4") * dfz) * gamma
    at, ar = alpha + SHt, alpha + r["SHy"] + r["SVy"] / Ky
    Bt = (q("QBZ1") + q("QBZ2") * dfz + q("QBZ3") * dfz ** 2) * (1 + q("QBZ5") * abs(gamma) + q("QBZ6") * gamma ** 2) \
        / lmuy
    Ct = q("QCZ1")
    Et = min((q("QEZ1") + q("QEZ2") * dfz + q("QEZ3") * dfz ** 2)
             * (1 + (q("QEZ4") + q("QEZ5") * gamma) * (2 / math.pi) * math.atan(Bt * Ct * at)), 1.0)
    Br = q("QBZ9") / lmuy + q("QBZ10") * r["By"] * r["Cy"]
    Dr = Fz * R0 * lmuy * ((q("QDZ6") + q("QDZ7") * dfz) + ((q("QDZ8") + q("QDZ9") * dfz) * (1 + q("PPZ2") * dpi)
                                                         + (q("QDZ10") + q("QDZ11") * dfz) * abs(gamma)) * gamma)
    kk = (r["Kx"] / Ky) ** 2 * kappa ** 2
    at_eq = math.atan(math.sqrt(math.tan(at) ** 2 + kk)) * sgn(at)
    ar_eq = math.atan(math.sqrt(math.tan(ar) ** 2 + kk)) * sgn(ar)
    s = R0 * (q("SSZ1") + q("SSZ2") * Fy / Fz0 + (q("SSZ3") + q("SSZ4") * dfz) * gamma)
    trail = r["Dt"] * G(Bt, Ct, Et, at_eq) * math.cos(alpha)
    Mz = -trail * (Fy - SVyk) + Dr * math.cos(math.atan(Br * ar_eq)) * math.cos(alpha) + s * Fx
    # overturning (4.E69) and rolling resistance (4.E70) moments
    Mx = R0 * Fz * (q("QSX1") - q("QSX2") * gamma * (1 + q("PPMX1") * dpi) + q("QSX3") * Fy / Fz0
                    + q("QSX4") * math.cos(q("QSX5") * math.atan((q("QSX6") * Fz / Fz0) ** 2))
                    * math.sin(q("QSX7") * gamma + q("QSX8") * math.atan(q("QSX9") * Fy / Fz0))
                    + q("QSX10") * math.atan(q("QSX11") * Fz / Fz0) * gamma)
    v = Vx / c.get("LONGVL", 16.7)
    My = -R0 * Fz0 * (q("QSY1") + q("QSY2") * Fx / Fz0 + q("QSY3") * abs(v) + q("QSY4") * v ** 4
                      + (q("QSY5") + q("QSY6") * Fz / Fz0) * gamma ** 2) * (Fz / Fz0) ** q("QSY7") \
        * (p / c["NOMPRES"]) ** q("QSY8")
    return {"Fx": Fx, "Fy": Fy, "Mz": Mz, "Mx": Mx, "My": My, **{k: r[k] for k in ("Fx0", "Fy0", "Kx", "Ky")}}


#: changes to the synthetic 6.1 coefficients for the combined-slip check, so that every term the synthetic file
#: leaves at zero is exercised: the horizontal and vertical shifts, the 6.1 M_x and M_y terms, QSY7 ≠ 0, 1
MF61_PERTURB = {"PHX1": 0.002, "PHX2": -0.001, "PVX1": 0.01, "PVX2": -0.005, "PHY1": 0.003, "PHY2": -0.002,
                "PVY1": 0.02, "PVY2": -0.01, "PVY4": 0.05, "QSX1": 0.004, "QSX2": 0.3, "QSX3": 0.02, "QSX4": 0.05,
                "QSX5": 1.1, "QSX6": 0.4, "QSX7": 0.6, "QSX8": 0.3, "QSX9": 0.8, "QSX10": 0.05, "QSX11": 1.2,
                "PPMX1": 0.2, "QSY2": 0.002, "QSY3": 0.003, "QSY4": 0.001, "QSY5": 0.05, "QSY6": 0.02, "QSY7": 0.85,
                "RVY1": 0.02, "RVY5": 1.9, "RVY6": 8.0, "QHZ1": 0.002, "QHZ3": 0.05, "SSZ1": 0.01, "SSZ2": 0.005}


def mf61_with(values: Mapping[str, float]) -> Any:
    """The synthetic MF 6.1 file with some coefficients changed (``values``), parsed (a test coefficient set)."""
    import re
    from suspkin.tyre import SYNTHETIC_TYRE_MF61, parse_tir
    txt = SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8")
    for k, v in values.items():
        txt, n = re.subn(rf"^{k}(\s*)=\s*\S+", lambda m: f"{k}{m.group(1)}= {v!r}", txt, count=1, flags=re.M)
        if not n:
            txt = txt.replace("[ROLLING_COEFFICIENTS]\n", f"[ROLLING_COEFFICIENTS]\n{k} = {v!r}\n", 1)
    return parse_tir(txt, accept_mf61=True)


def mf61_combined_case() -> list[dict]:
    """The full MF 6.1 model (combined slip, every moment, the numpy and the per-step scalar path) against
    ``mf61_reference`` for the synthetic 6.1 coefficients with ``MF61_PERTURB``, 3 pressures, λμ 1 and 0.8."""
    from suspkin.tyre import tyre_from_tir
    tir = mf61_with(MF61_PERTURB)
    c = tir.params
    worst = {q: 0.0 for q in ("Fx", "Fy", "Mz", "Mx", "My")}
    rng = np.random.default_rng(11)
    pts = [(rng.uniform(300, 2500), rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), rng.uniform(-0.06, 0.06),
            rng.uniform(3.0, 30.0)) for _ in range(40)]
    for p in (60e3, 83e3, 110e3):
        for lam in (1.0, 0.8):
            t = tyre_from_tir(tir, {"LMUX": lam, "LMUY": lam}, None, p)
            Fz, k, a, g, v = (np.array(x) for x in zip(*pts))
            f = t.forces(Fz, k, a, g, v)
            s4 = dict(zip(("Fx", "Fy", "Mz", "Mx", "My"), t.forces4(Fz, k, a, g, v)))
            for i, pt in enumerate(pts):
                ref = mf61_reference(*pt, p, c, lam, lam)
                for q in worst:
                    sc = max(abs(ref[q]), 1.0)
                    worst[q] = max(worst[q], abs(float(getattr(f, q)[i]) - ref[q]) / sc,
                                   abs(float(s4[q][i]) - ref[q]) / sc)
    return [{"name": f"MF 6.1 combined slip {q} against the independent transcription (40 points × 3 pressures × "
             f"λμ 1, 0.8; numpy and scalar paths)", "sim": w, "analytic": 0.0, "tolerance": "< 1e-9",
             "unit": "relative", "pass": w < 1e-9, "note": ""} for q, w in worst.items()]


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
    out = [_check("steady temperature after 40 time constants (°C)", float(th2.T[0]), Tss, 1e-9, "°C"),
           {"name": f"exponential approach over 5 time constants (τ = {tau:.0f} s), largest difference",
            "sim": worst, "analytic": 0.0, "tolerance": "< 1e-9 °C", "unit": "°C", "pass": worst < 1e-9, "note": ""}]
    return out + thermal_ode_case() + thermal_heating_case()


def thermal_ode_case() -> list[dict]:
    """The temperature for a slip power and a speed that vary in time, P(t) = 1500 + 800 sin(0.05 t) W,
    V(t) = 15 + 5 sin(0.03 t) m/s, against an independent RK4 integration of C dT/dt = η P − (h0 + h1 V)(T − T_amb)
    written out from the parameters (10 ms steps, the model's update with P and V at the step midpoint), 300 s."""
    from suspkin.tyre.thermal import TyreThermal
    th = TyreThermal(n=1, initial_C=40.0)
    C, eta, h0, h1, Ta = (th.heat_capacity_J_per_K, th.heating_share, th.cooling_W_per_K, th.cooling_W_per_K_per_mps,
                          th.ambient_C)
    Pf = lambda tt: 1500.0 + 800.0 * math.sin(0.05 * tt)  # noqa: E731
    Vf = lambda tt: 15.0 + 5.0 * math.sin(0.03 * tt)  # noqa: E731
    f = lambda tt, T: (eta * Pf(tt) - (h0 + h1 * Vf(tt)) * (T - Ta)) / C  # noqa: E731
    dt, T, worst = 0.01, 40.0, 0.0
    for k in range(30000):
        tt = k * dt
        k1 = f(tt, T)
        k2 = f(tt + dt / 2, T + dt / 2 * k1)
        k3 = f(tt + dt / 2, T + dt / 2 * k2)
        k4 = f(tt + dt, T + dt * k3)
        T += dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        th.advance(np.array([Pf(tt + dt / 2)]), np.array([Vf(tt + dt / 2)]), dt)
        worst = max(worst, abs(float(th.T[0]) - T))
    return [{"name": "time-varying slip power and speed over 300 s against an independent RK4 integration, largest "
             "difference", "sim": worst, "analytic": 0.0, "tolerance": "< 1e-3 °C", "unit": "°C",
             "pass": worst < 1e-3, "note": f"end temperature {T:.2f} °C"}]


def thermal_heating_case() -> list[dict]:
    """The heating input and the grip scaling inside the full model (baseline car, thermal model on, 12 m/s with a
    steer and a drive torque, open loop, 3 s): the slip power each tyre is heated with against the friction power
    |F_x V_sx| + |F_y V_cy| of the model's tyre forces on the kinematic sliding speeds of its contact points (equal
    to the relaxed-slip form in a steady state), and at the first step the lateral forces against the tyre's own
    evaluation at the grip scale of the initial temperature (the mirrored slips of the right tyres included)."""
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.model import Inputs, Model
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.simulate import run_params
    from suspkin.dynamics.validation import BASELINE
    car = build_car(load_setup(BASELINE).with_values({"tyre.thermal.enabled": True}))
    p = run_params(car.params)
    m = Model(p)
    st = car.static.copy()
    st.V[0] = 12.0
    st.Om[:] = 12.0 / p.tyre.R0
    inp = Inputs(8.0, np.full(4, 40.0), np.zeros(4))
    s0 = p.thermal.scale.copy()
    st, ev = m.step(st, inp, 1e-3)
    mir = p.tyre_mirror
    sc = float(s0[0])                                  # the four tyres start at the same temperature
    t_s = p.tyre.with_scaling(LMUX=float(p.tyre.LMUX) * sc, LMUY=float(p.tyre.LMUY) * sc)
    ref = t_s.forces(ev["Fz"], ev["kappa"], mir * ev["alpha"], mir * ev["gamma"], ev["Vcx"])
    f_err = float(np.max(np.abs(np.asarray(ev["Fy"]) - mir * ref.Fy)))
    for _ in range(2999):
        st, ev = m.step(st, inp, 1e-3)
    Pind = np.abs(np.asarray(ev["Fx"]) * ev["Vsx"]) + np.abs(np.asarray(ev["Fy"]) * ev["Vcy"])
    rel = float(np.max(np.abs(p.thermal.power - Pind) / np.maximum(Pind, 1.0)))
    return [{"name": "model: tyre heating power against |Fx Vsx| + |Fy Vcy| of the contact points, 4 tyres "
             "(largest relative difference)", "sim": rel, "analytic": 0.0, "tolerance": "< 1 %", "unit": "relative",
             "pass": rel < 0.01, "note": f"slip power {np.round(Pind).tolist()} W"},
            {"name": "model: lateral force at the initial grip scale against the tyre evaluated at that scale", "sim":
             f_err, "analytic": 0.0, "tolerance": "< 1e-6 N", "unit": "N", "pass": f_err < 1e-6,
             "note": f"grip scale {float(s0[0]):.3f}"}]


EXTRA_CASES = {"link_loads": loads_skidpad_case, "rainflow": rainflow_case, "mf61_reduction": mf61_reduction_case,
               "mf61_pressure": mf61_pressure_case, "mf61_combined": mf61_combined_case, "tyre_thermal": thermal_case}
