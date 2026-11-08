"""ULM019 worked design studies (phase 2): writes reports/ulm019_design_studies.md and the optimised hardpoint
files in reports/ulm019_design_studies/. Every number in the report comes from this script.

    python scripts/ulm019_design_studies.py            (about 3 minutes)

Study A: smallest moves of F10/F11 that clear the front tie-rod toggle at ±30 mm rack with bump steer held.
Study B: Ackermann options (keep about 85 % pro with the toggle cleared, parallel, anti) from F11 and the rack end.
Study C: tolerance ranking and recommended tolerances, front and rear (studies/ulm019_C_tolerance_*.yaml).
The studies are options for the team; every box, margin, tolerance and band is an assumption stated in the files.
"""
from __future__ import annotations

import copy
import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.design import problem_from_dict, run_design  # noqa: E402
from suspkin.design.problem import sheet_id  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.outputs.steering import steer_state  # noqa: E402
from suspkin.sensitivity import OUTPUTS  # noqa: E402
from suspkin.solver.continuation import ContinuationOptions  # noqa: E402
from suspkin.tolerance import allocate, monte_carlo, report_markdown, stack_up, tolerance_spec  # noqa: E402

STUDIES = ROOT / "studies"
OUT = ROOT / "reports" / "ulm019_design_studies"
REPORT = ROOT / "reports" / "ulm019_design_studies.md"
FRONT = ROOT / "data" / "ulm019_front.yaml"
REAR = ROOT / "data" / "ulm019_rear.yaml"


def f(v: float, d: int = 2) -> str:
    return "NA" if v is None or not math.isfinite(v) else f"{v:.{d}f}"


def toggle_rack(hp) -> float:  # noqa: ANN001
    """Exact rack travel (mm, left template, negative = left turn) where the tie rod toggles: the end of an
    Algorithm C sweep from 0 towards −45 mm (TRAVEL_LIMIT), or NaN when −45 mm is reached."""
    m = build_corner(hp)
    r = m.sweep(-45.0, 0.0, path=m.path(rack_travel=1.0), options=ContinuationOptions(h0=1.0, h_min=1e-4))
    return math.nan if r.status.ok else float(r.s_reached)


def steering_facts(hp, L: float, c: float) -> dict[str, float]:  # noqa: ANN001
    """Ackermann at 5/10/20 mm, steering ratio at 5 mm, inner wheel angle at 25 mm, toggle travel and margins."""
    m = build_corner(hp)
    out = {}
    for r in (5.0, 10.0, 20.0):
        s = steer_state(m, r, wheelbase=L, c_factor=c)
        out[f"ack{int(r)}"] = s.ackermann_pct
        if r == 5.0:
            out["ratio"] = s.steering_ratio
    s25 = steer_state(m, 25.0, wheelbase=L, c_factor=c)
    out["inner25"] = abs(s25.delta_right_deg)            # right wheel is the inner one at +25 mm (right turn)
    out["toggle"] = toggle_rack(hp)
    for r in (-30.0, -25.0):
        p = solve_pose(m, rack_travel=r)
        out[f"mu{int(-r)}"] = OUTPUTS["tie_rod_toggle_angle_deg"](m, p.q, p.p) if p.ok else math.nan
    p0 = solve_pose(m)
    out["bs"] = OUTPUTS["bump_steer_deg_per_m"](m, p0.q, p0.p)
    out["bc"] = OUTPUTS["bump_camber_deg_per_m"](m, p0.q, p0.p)
    out["tierod"] = float(np.linalg.norm(hp.points["TRO"] - hp.points["TRI"]))
    toe = []
    for z in (-25.0, 25.0):
        pz = solve_pose(m, wheel_centre_z=z)
        toe.append(OUTPUTS["toe_deg"](m, pz.q, pz.p) - OUTPUTS["toe_deg"](m, p0.q, p0.p))
    out["dtoe_m25"], out["dtoe_p25"] = toe
    return out


def run(doc: dict, name: str):  # noqa: ANN201
    prob = problem_from_dict(doc, base_dir=STUDIES, source=f"scripts/ulm019_design_studies.py:{name}")
    res = run_design(prob)
    OUT.mkdir(parents=True, exist_ok=True)
    res.write_hardpoints(OUT / f"{name}.yaml")
    (OUT / f"{name}.md").write_text(res.to_markdown())
    return res


def moves_text(res) -> str:  # noqa: ANN001
    hp = res.problem.corner
    parts = [f"{m.label} {m.after - m.before:+.2f}" + (" (at box)" if m.at_bound else "") for m in res.moves
             if abs(m.after - m.before) >= 0.005]
    ids = sorted({sheet_id(hp, m.label.split('.')[0]) for m in res.moves})
    return f"{', '.join(parts) or 'none'} mm ({'/'.join(ids)})"


def max_move(res) -> float:  # noqa: ANN001
    by: dict[str, float] = {}
    for m in res.moves:
        k = m.label.split(".")[0]
        by[k] = by.get(k, 0.0) + (m.after - m.before) ** 2
    return math.sqrt(max(by.values()))


def toe_residual(res) -> float:  # noqa: ANN001
    return max(abs(t.after - t.target) for t in res.targets if t.group == "bump steer held")


def steering_table(rows: list[tuple[str, dict, str]]) -> list[str]:
    L = ["| option | status | moves | largest point move (mm) | Ackermann 5 / 10 / 20 mm (%) | bump steer at design "
         "(deg/m) | toe change at −25 / +25 mm (deg) | toggle at rack (mm) | μ at −25 / −30 mm (deg) | steering ratio "
         "at 5 mm | inner wheel at 25 mm (deg) | tie rod (mm) |", "|" + "---|" * 12]
    for name, s, extra in rows:
        L.append(f"| {name} | {extra} | {s['moves']} | {f(s['maxmove'])} | {f(s['ack5'], 1)} / {f(s['ack10'], 1)} / "
                 f"{f(s['ack20'], 1)} | {f(s['bs'], 3)} | {f(s['dtoe_m25'], 4)} / {f(s['dtoe_p25'], 4)} | "
                 f"{'none to −45' if not math.isfinite(s['toggle']) else f(s['toggle'], 2)} | {f(s['mu25'], 1)} / "
                 f"{f(s['mu30'], 1)} | {f(s['ratio'], 3)} | {f(s['inner25'], 1)} | {f(s['tierod'], 2)} |")
    return L


def main() -> None:
    hf = load_hardpoints(FRONT)
    hp0 = hf.corners["FL"]
    L, c = float(hf.vehicle_value("wheelbase_mm")), float(hf.vehicle_value("c_factor_mm_per_rev"))
    base = steering_facts(hp0, L, c)
    base.update(moves="none (current car)", maxmove=0.0)
    lines = ["# ULM019 design studies (phase 2)", "",
             "Generated by `scripts/ulm019_design_studies.py`; every number below comes from that script. The studies "
             "show how to use `suspkin design` and `suspkin tolerance` on the team car. They are **options, not "
             "decisions**: the team chooses the targets, and every box, margin, tolerance and band is an assumption "
             "written in the problem files under `studies/`. Coordinates are the ISO 8855 reference frame of the "
             "left-front template (x forward, y left, z up from the ground through F03), so a +y move of F11 is "
             "outboard. Optimised hardpoint files and the full run reports are in `reports/ulm019_design_studies/`.",
             "", "Common settings: design parameter set (s07: link lengths follow the moved points), wheelbase "
             f"{L:g} mm and c-factor {c:g} mm/rev from the Setup sheet, bump steer held means toe at 11 wheel travels "
             "over ±25 mm kept at the current curve within 0.005–0.01°, and 'smallest moves' is the s08 "
             "regularisation √ρ·Δx/D with ρ = 0.01 and D the box half-width. μ is the tie-rod transmission angle "
             "(0 at toggle, 90° ideal); the toggle rack travel is found by an exact continuation sweep.", ""]

    # ---------------------------------------------------------------------------------------- study A
    docA = yaml.safe_load((STUDIES / "ulm019_A_toggle.yaml").read_text())
    variants = [("A1: F10 + F11, μ ≥ 10° at ±30 mm", "A1_toggle_10deg", docA),
                ("A2: F10 + F11, μ ≥ 20° at ±30 mm", "A2_toggle_20deg", _with(docA, ("constraints", 0, "min_angle_deg"), 20.0)),
                ("A3: F11 only, μ ≥ 10° at ±30 mm", "A3_toggle_F11_only", _only(docA, "F11"))]
    rowsA = [("current car", base, "—")]
    resA = {}
    for title, name, doc in variants:
        r = run(doc, name)
        s = steering_facts(r.hardpoints, L, c) if r.hardpoints is not None else {}
        s.update(moves=moves_text(r), maxmove=max_move(r))
        lam = next((cr.multiplier for cr in r.constraints if "-30" in cr.name), math.nan)
        rowsA.append((title, s, f"{r.status.value}, λ = {lam:.2g}"))
        resA[name] = (r, s, lam)
    a1, sa1, lam1 = resA["A1_toggle_10deg"]
    a2, sa2, _ = resA["A2_toggle_20deg"]
    a3, sa3, _ = resA["A3_toggle_F11_only"]
    lines += ["## Study A — front tie-rod toggle", "",
              f"Today the inner front tie rod toggles at rack {f(base['toggle'], 2)} mm (left template; the right wheel "
              f"mirrors at +{f(-base['toggle'], 2)} mm), inside the Setup sheet's ±30 mm. μ at −25 mm is "
              f"{f(base['mu25'], 1)}°. Problem: `studies/ulm019_A_toggle.yaml` — free F10 (TRI) and F11 (TRO) x, y, z "
              "in a ±15 mm box (assumption), bump steer held, tie rod assembled with μ ≥ μ_min at ±30 mm rack, "
              "smallest moves. The rack end cannot be assembled at the start, so the run raises the constraint's "
              "rack travel from 90 % to 100 % in steps (s08 continuation).", ""]
    lines += steering_table(rowsA)
    lines += ["", "Headlines:", "",
              f"- A1 clears the toggle with {f(sa1['maxmove'])} mm as the largest point move: {sa1['moves']}. "
              f"The tie rod now reaches toggle at {f(sa1['toggle'], 2)} mm. Bump steer stays at "
              f"{f(sa1['bs'], 3)} deg/m (was {f(base['bs'], 3)}), largest toe-curve change {f(toe_residual(a1), 4)}°.",
              f"- The margin is cheap in curve error: the multiplier of the −30 mm toggle constraint is λ = {lam1:.2g} "
              f"per degree of μ (objective f = ½Σr², r in target tolerances; s08: df*/dδ = −λ), against f = "
              f"{a1.best.f:.2g} at the A1 optimum. Its real costs are the moves and the steering side effects below.",
              f"- Trade-off: clearing the toggle moves Ackermann at 10 mm from {f(base['ack10'], 1)} % to "
              f"{f(sa1['ack10'], 1)} % (A1) and {f(sa2['ack10'], 1)} % (A2); the steering ratio at 5 mm goes from "
              f"{f(base['ratio'], 3)} to {f(sa1['ratio'], 3)} (A1).",
              f"- A2 (20° margin) needs {f(sa2['maxmove'])} mm and toggles at "
              f"{'no point up to −45 mm' if not math.isfinite(sa2['toggle']) else f(sa2['toggle'], 2) + ' mm'}.",
              f"- μ falls steeply just before the toggle: μ ≥ 10° at 30 mm leaves only "
              f"{f(-sa1['toggle'] - 30.0)} mm of rack before toggle (A1), 20° leaves {f(-sa2['toggle'] - 30.0)} mm "
              "(A2). Choose μ_min from the rack-stop tolerance and the compliance the team wants to allow, not from "
              "the angle alone.",
              f"- A3 (F11 only) needs {f(sa3['maxmove'])} mm on the steering arm; status {a3.status.value}.",
              "- Check before adopting: the inner-wheel lock angle at 30 mm rack and tyre/rim clearance to the moved "
              "F11 are not modelled; the Setup sheet's 28° inner-lock estimate already disagrees with the geometry "
              "(phase-1 report).", ""]

    # ---------------------------------------------------------------------------------------- study B
    docB = yaml.safe_load((STUDIES / "ulm019_B_ackermann.yaml").read_text())
    keep = _with(docB, ("targets", 0, "value"), round(base["ack10"], 1))
    keep["constraints"].append({"type": "toggle", "rack": 30, "min_angle_deg": 10})
    optsB = [("B1: keep ≈85 % pro, toggle cleared (μ ≥ 10° at ±30 mm)", "B1_ackermann_keep_toggle", keep),
             ("B2: parallel (0 %)", "B2_ackermann_parallel", _with(docB, ("targets", 0, "value"), 0.0)),
             ("B3: anti (−20 %)", "B3_ackermann_anti", _with(docB, ("targets", 0, "value"), -20.0))]
    small = _with(docB, ("targets", 0, "value"), 0.0)
    small["variables"] = {"F11": {a: [-15, 15] for a in "xyz"}, "F10": {a: [-15, 15] for a in "xz"}}
    optsB.insert(0, ("B0: parallel (0 %) in a ±15 mm box", "B0_ackermann_parallel_15mm_box", small))
    rowsB = [("current car", base, "—")]
    resB = {}
    for title, name, doc in optsB:
        r = run(doc, name)
        s = steering_facts(r.hardpoints, L, c) if r.hardpoints is not None else {}
        s.update(moves=moves_text(r), maxmove=max_move(r))
        rowsB.append((title, s, r.status.value))
        resB[name] = (r, s)
    resB_small = resB["B0_ackermann_parallel_15mm_box"]
    lines += ["## Study B — Ackermann", "",
              f"Today: {f(base['ack10'], 1)} % pro-Ackermann at 10 mm rack (s04 definition, from straight ahead), "
              "although F11's note calls the arm 'NEG' (negative Ackermann). Problem: `studies/ulm019_B_ackermann.yaml` "
              "— free F11 (steering-arm point) x, y, z and the rack end F10 x, z in a ±30 mm box (assumption), "
              "Ackermann at 10 mm as a target (±1 %), bump steer held, smallest moves. The rack end moves "
              "symmetrically on both sides (the right corner is the mirror). B0 shows why the box is ±30 mm: in "
              f"the ±15 mm box of study A the closest to parallel is {f(resB_small[1]['ack10'], 1)} % "
              f"({resB_small[0].status.value}).", ""]
    lines += steering_table(rowsB)
    b2, sb2 = resB["B2_ackermann_parallel"]
    b3, sb3 = resB["B3_ackermann_anti"]
    b1, sb1 = resB["B1_ackermann_keep_toggle"]
    lines += ["", "Headlines:", "",
              f"- B1 keeps {f(sb1['ack10'], 1)} % and clears the toggle (now at "
              f"{'none to −45' if not math.isfinite(sb1['toggle']) else f(sb1['toggle'], 2)} mm) with "
              f"{f(sb1['maxmove'])} mm: {sb1['moves']}.",
              f"- B2 parallel steer: {sb2['moves']}; F11 moves {f(sb2['maxmove'])} mm. Bump steer "
              f"{f(sb2['bs'], 3)} deg/m, toggle {'none to −45 mm' if not math.isfinite(sb2['toggle']) else 'at ' + f(sb2['toggle'], 2) + ' mm'}, "
              f"steering ratio {f(sb2['ratio'], 3)}.",
              f"- B3 anti-Ackermann (−20 %): {sb3['moves']}; largest move {f(sb3['maxmove'])} mm. Bump steer "
              f"{f(sb3['bs'], 3)} deg/m, toggle {'none to −45 mm' if not math.isfinite(sb3['toggle']) else 'at ' + f(sb3['toggle'], 2) + ' mm'}, "
              f"steering ratio {f(sb3['ratio'], 3)}.",
              "- Moving F11 outboard by 20–30 mm brings the outer tie-rod ball towards the rim; rim and brake clearance "
              "are not modelled and must be checked in CAD. If the 'NEG' arm in STEERING.stp is the intended part, the "
              "typed F11 may be from a different arm: re-measure before choosing an option.", ""]

    # ---------------------------------------------------------------------------------------- study C
    lines += ["## Study C — tolerance ranking and recommended tolerances", "",
              "Files: `studies/ulm019_C_tolerance_front.yaml`, `..._rear.yaml`. Tolerances are intervals (s11): the "
              "headline is the first-order worst case W = Σ|S|t; RSS is shown only for comparison. Monte Carlo with "
              "2000 samples inside the box checks the linearisation (s07). Recommended tolerances: the balanced "
              "allocation that keeps both bands (toe at ±25 mm within ±0.1°, camber gain at design within ±1 deg/m), "
              "rounded down to 0.05 mm.", ""]
    for axle, path, cid in (("front", FRONT, "FL"), ("rear", REAR, "RL")):
        hpx = load_hardpoints(path).corners[cid]
        m = build_corner(hpx)
        spec = tolerance_spec(yaml.safe_load((STUDIES / f"ulm019_C_tolerance_{axle}.yaml").read_text()), hpx,
                              m.drivers)
        st = stack_up(hpx, spec, m.drivers)
        mc = monte_carlo(st)
        al = allocate(st)
        (OUT / f"C_tolerance_{axle}.md").write_text(report_markdown(st, mc, al, title=f"ULM019 {axle}"))
        lines += _study_c_section(axle, st, mc, al)
    lines += ["## Reproduce", "", "```", "python scripts/ulm019_design_studies.py",
              "python -m suspkin design studies/ulm019_A_toggle.yaml --out a1.yaml --plot",
              "python -m suspkin tolerance data/ulm019_front.yaml --tol studies/ulm019_C_tolerance_front.yaml", "```", ""]
    REPORT.write_text("\n".join(lines))
    print(f"report -> {REPORT}")


def _study_c_section(axle, st, mc, al) -> list[str]:  # noqa: ANN001
    spec, hp = st.spec, st.hp
    sid = {p: sheet_id(hp, p) for p in spec.points}
    i_toe = spec.outputs.index("toe_deg")
    i_bc = spec.outputs.index("bump_camber_deg_per_m")
    i_bs = spec.outputs.index("bump_steer_deg_per_m")
    j0 = [j for j, k in enumerate(spec.travel) if dict(k).get("wheel_centre_z", 0.0) == 0.0][0]
    jt = st.widest("toe_deg")
    flagged = sorted({spec.outputs[i] for i, j in zip(*np.nonzero(mc.second_order))})
    L = [f"### {axle.capitalize()}", "",
         f"At the assumed tolerances: toe at {_lab(spec.travel[jt])} ±{st.worst_case[i_toe, jt]:.3f}° worst case "
         f"(RSS ±{st.rss[i_toe, jt]:.3f}°), bump steer at design ±{st.worst_case[i_bs, j0]:.2f} deg/m, camber gain at "
         f"design ±{st.worst_case[i_bc, j0]:.2f} deg/m. Monte Carlo ({mc.n} samples, {mc.n_failed} failed): toe "
         f"σ {mc.sample_std[i_toe, jt]:.4f}° against linear {mc.linear_std[i_toe, jt]:.4f}°, nonlinearity "
         f"{100 * mc.nonlinearity_ratio[i_toe, jt]:.1f} % of W; outputs where the second-order term matters: "
         f"{', '.join(flagged) or 'none'}.", "",
         "| rank | bump steer (toe at " + _lab(spec.travel[jt]) + ") | share | camber gain at design | share |",
         "|---|---|---|---|---|"]
    a, b = st.shares("toe_deg", jt), st.shares("bump_camber_deg_per_m", j0)
    for n in range(6):
        L.append(f"| {n + 1} | {a[n][0]} ({sid[a[n][0]]}) {a[n][3]} | {100 * a[n][1]:.1f} % | {b[n][0]} ({sid[b[n][0]]}) "
                 f"{b[n][3]} | {100 * b[n][1]:.1f} % |")
    L += ["", f"Band usage at the assumed tolerances: max W/B = {al.usage_given.max():.2f} "
          f"({'bands met' if al.usage_given.max() <= 1 else 'bands NOT met'}); a common scale "
          f"λ = {al.scale:.2f} would meet them. Recommended (balanced allocation, {al.balanced_status}):", "",
          "| point | sheet id | assumed ± (mm) | recommended ± (mm) | alone ± (mm) |", "|---|---|---|---|---|"]
    rec = np.floor(al.balanced / 0.05 + 1e-9) * 0.05 if al.balanced is not None else None
    for n, p in enumerate(al.points):
        r = "NA" if rec is None else f"{max(rec[n], 0.05):.2f}"
        alone = "—" if not math.isfinite(al.alone[n]) else f"{al.alone[n]:.2f}"
        L.append(f"| {p} | {sid[p]} | {al.given[n]:g} | {r} | {alone} |")
    i_mr = spec.outputs.index("motion_ratio")
    L += ["", f"WC and the rocker, pushrod and damper points (PO, PI, RA1, RA2, RD, DC) do not move bump steer or "
          "camber gain (\"alone\" is — or very large), so the allocation gives them its 2 mm cap: that is not a "
          "recommendation. Set them from the motion-ratio requirement instead: at the assumed tolerances MR at design "
          f"is {st.nominal[i_mr, j0]:.4f} ± {st.worst_case[i_mr, j0]:.4f} (worst case), and MR is where the "
          f"second-order term matters (nonlinearity {100 * mc.nonlinearity_ratio[i_mr].max():.1f} % of W; full table "
          f"in `reports/ulm019_design_studies/C_tolerance_{axle}.md`)."]
    if rec is not None:
        spec2 = copy.deepcopy(spec)
        spec2.t = np.array([max(rec[al.points.index(k)], 0.05) for k, _ in spec.coords])
        st2 = stack_up(hp, spec2, st.drivers)
        L += ["", f"Check with the rounded recommendation: toe at ±25 mm ±{max(st2.worst_case[i_toe]):.3f}° (band 0.1), "
              f"camber gain ±{st2.worst_case[i_bc, j0]:.2f} deg/m (band 1.0)."]
    return L + [""]


def _lab(k) -> str:  # noqa: ANN001
    from suspkin.design import travel_label
    return travel_label(k)


def _with(doc: dict, path: tuple, value) -> dict:  # noqa: ANN001
    d = copy.deepcopy(doc)
    x = d
    for p in path[:-1]:
        x = x[p]
    x[path[-1]] = value
    return d


def _only(doc: dict, point: str) -> dict:
    d = copy.deepcopy(doc)
    d["variables"] = {point: d["variables"][point]}
    return d


if __name__ == "__main__":
    main()
