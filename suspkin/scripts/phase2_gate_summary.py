"""Phase-2 exit-gate numbers (the values behind docs/build_notes_phase2.md section 4).

    python scripts/phase2_gate_summary.py        (about 1 minute)

Runs the same problems as tests/unit/test_design.py and test_tolerance.py and prints the achieved values
(the tests assert thresholds on them).
"""
from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.design import DesignEvaluator, problem_from_dict, quantity_values, run_design  # noqa: E402
from suspkin.design.problem import _quantities  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.sensitivity import OUTPUTS, with_coordinates  # noqa: E402
from suspkin.tolerance import monte_carlo, stack_up, tolerance_spec  # noqa: E402

CURVES = (("camber_deg", 1e-3), ("toe_deg", 1e-3), ("half_track_change_mm", 1e-2), ("motion_ratio", 1e-4))
PERTURB = {"LF.z": 12.0, "LR.z": -15.0, "UF.z": 10.0, "UR.y": -14.0, "TRI.y": 18.0, "TRI.z": -11.0, "DC.y": 15.0,
           "UBJ.z": -12.0}


def recovery(path: Path, cid: str, perturb: dict, travel: dict) -> None:
    hf = load_hardpoints(path)
    hp = hf.corners[cid]
    drv = build_corner(hp).drivers
    tg = []
    for out, tol in CURVES:
        qs = _quantities({"output": out, "travel": travel}, dict(OUTPUTS), {}, drv, hf.axle, "t")
        v, _ = quantity_values(hp, [q for q, _ in qs], drv)
        tg.append({"output": out, "travel": travel, "values": [float(x) for x in v], "tolerance": tol})
    hp_p = with_coordinates(hp, {(k.split(".")[0], "xyz".index(k[-1])): v for k, v in perturb.items()})
    var: dict = {}
    for lab in perturb:
        var.setdefault(lab.split(".")[0], {})[lab[-1]] = [-30.0, 30.0]
    prob = problem_from_dict({"schema": "suspkin.design/1", "variables": var, "targets": tg},
                             hardpoint_file=dataclasses.replace(hf, corners={cid: hp_p}))
    res = run_design(prob)
    xt = np.array([hp.points[v.coord[0]][v.coord[1]] for v in prob.variables])
    dx = res.x - xt
    names = [v.label for v in prob.variables]
    curve = {o: max(abs(t.after - t.target) for t in res.targets if t.group == o) for o, _ in CURVES}
    sv = res.rank_final.singular_values
    null = [list(d) for d in res.rank_start.null_directions]
    i = names.index("LF.x") if "LF.x" in names and null else None
    mx = np.abs(np.delete(dx, i)).max() if i is not None else np.abs(dx).max()
    print(f"{path.name} {cid}: {len(names)} coordinates moved by {min(abs(v) for v in perturb.values()):g}-"
          f"{max(abs(v) for v in perturb.values()):g} mm; status {res.status.value}; {res.n_evaluations} evaluations, "
          f"{res.n_jacobians} Jacobians; f = {res.best.f:.2e}")
    print("  max |curve - target|: " + ", ".join(f"{o} {v:.1e}" for o, v in curve.items()))
    print(f"  max |x - x_true| = {mx:.1e} mm" + (" (excluding LF.x)" if i is not None else "")
          + f"; sigma_min/sigma_max = {sv.min() / sv.max():.1e}; null directions at start: {null or 'none'}")
    if i is not None:
        ev = DesignEvaluator(prob)
        J = ev.target_jacobian(ev.z_of(res.x))
        _, s, vt = np.linalg.svd(J)
        rng = vt[s > 1e-6 * s.max()]
        dz = ev.z_of(res.x) - ev.z_of(xt)
        print(f"  LF.x error {dx[i]:+.2f} mm (null direction, regularised, rho = {res.rho:g}); range-space part of "
              f"the error {np.abs(rng.T @ (rng @ dz) * ev.D).max():.1e} mm")


def jacobian_check() -> None:
    sys.path.insert(0, str(ROOT / "tests"))
    sys.path.insert(0, str(ROOT / "tests" / "unit"))
    from test_design import _jac_problem  # noqa: PLC0415

    ev = DesignEvaluator(_jac_problem())
    z = np.array([0.1, -0.2, 0.15, 0.05, -0.1, 0.2, 0.1])
    worst = 0.0
    for M, fn in ((ev.jacobian(z), ev.residuals), (ev.ineq_jac(z), ev.ineq)):
        fd = np.zeros_like(M)
        for j in range(ev.n):
            e = np.zeros(ev.n)
            e[j] = 1e-4
            fd[:, j] = (fn(z + e) - fn(z - e)) / 2e-4
        rows = [i for i in range(M.shape[0]) if np.abs(fd[i]).max() > 1e-6]     # KPI at design does not move
        worst = max(worst, max(np.abs(M[i] - fd[i]).max() / np.abs(fd[i]).max() for i in rows))
    print(f"design Jacobian vs central differences of full re-solves ({ev.n} variables, "
          f"{len(ev.targets)} targets, {len(ev.ineq_names)} constraint rows; rows that do not move excluded): "
          f"max error / row max = {worst:.1e}")


def mc_check() -> None:
    for path, cid in ((ROOT / "data" / "ulm019_front.yaml", "FL"), (ROOT / "data" / "ulm019_rear.yaml", "RL")):
        hp = load_hardpoints(path).corners[cid]
        m = build_corner(hp)
        doc = {"schema": "suspkin.tolerance/1", "default": 1.0, "classes": {"cnc": 0.5},
               "points": {"LBJ": "cnc", "UBJ": "cnc", "TRO": "cnc", "WC": "cnc", "TRI": {"x": 1.0, "y": 0.5, "z": 0.5}},
               "outputs": ["toe_deg", "camber_deg", "bump_steer_deg_per_m", "krc_height_mm", "motion_ratio"],
               "travel": {"wheel_centre_z": [-25, 0, 25]}, "monte_carlo": {"n": 400, "seed": 7}}
        st = stack_up(hp, tolerance_spec(doc, hp, m.drivers), m.drivers)
        mc = monte_carlo(st)
        r = mc.sample_std / np.where(mc.linear_std > 0, mc.linear_std, np.nan)
        ok = ~mc.second_order & (st.worst_case > 1e-8)
        print(f"{path.name}: MC {mc.n} samples, {mc.n_failed} failed; sigma_MC/sigma_lin over unflagged outputs "
              f"{np.nanmin(r[ok]):.3f}-{np.nanmax(r[ok]):.3f}; max nonlinearity unflagged {mc.nonlinearity_ratio[ok].max():.3f}; "
              f"flagged: {sorted({st.spec.outputs[i] for i, _ in zip(*np.nonzero(mc.second_order))})} "
              f"(MR nonlinearity up to {mc.nonlinearity_ratio[st.spec.outputs.index('motion_ratio')].max():.3f})")


def main() -> None:
    recovery(ROOT / "data" / "reference" / "blundell_4_10_front_left.yaml", "FL", dict(PERTURB, **{"LF.x": 15.0}),
             {"wheel_centre_z": {"range": [-60, 60], "n": 9}})
    for p, c in (("ulm019_front.yaml", "FL"), ("ulm019_rear.yaml", "RL")):
        recovery(ROOT / "data" / p, c, dict(PERTURB, **{"PI.y": 10.0}), {"wheel_centre_z": {"range": [-25, 25], "n": 9}})
    jacobian_check()
    mc_check()


if __name__ == "__main__":
    main()
