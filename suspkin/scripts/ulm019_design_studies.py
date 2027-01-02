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
#: Setup-sheet rack stop (mm); the toggle margins are measured beyond it.
RACK_STOP = 30.0
#: Study A rack margins to toggle beyond the stop (mm, ASSUMPTION for the team to replace).
MARGINS = (2.0, 5.0)
REAR = ROOT / "data" / "ulm019_rear.yaml"


def f(v: float, d: int = 2) -> str:
    return "NA" if v is None or not math.isfinite(v) else f"{v:.{d}f}"


def toggle_rack(hp) -> tuple[float, float]:  # noqa: ANN001
    """Exact rack travel (mm, left template, negative = left turn) where the tie rod toggles: the end of an
    Algorithm C sweep from 0 towards −45 mm (TRAVEL_LIMIT), or NaN when −45 mm is reached; and the left-wheel
    steer angle δ_L (deg, yaw sense) at the last accepted point of the sweep (NaN when there is no toggle)."""
    m = build_corner(hp)
    r = m.sweep(-45.0, 0.0, path=m.path(rack_travel=1.0), options=ContinuationOptions(h0=1.0, h_min=1e-4))
    if r.status.ok:
        return math.nan, math.nan
    from suspkin.outputs.wheel import wheel_outputs
    last = min(r.points, key=lambda pt: abs(pt.s - r.s_reached))      # points are in order of s, not of the sweep
    return float(r.s_reached), -float(wheel_outputs(m, last.q).toe_deg)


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
    out["toggle"], d_tog = toggle_rack(hp)
    # margins to toggle, as clear quantities (review phase 2): rack travel beyond the ±30 mm stop, the tie-rod
    # transmission angle μ at the stop (0 = toggle) and the wheel steer left between the stop and the toggle
    out["rack_margin"] = math.inf if not math.isfinite(out["toggle"]) else -out["toggle"] - RACK_STOP
    for r in (-30.0, -25.0):
        p = solve_pose(m, rack_travel=r)
        out[f"mu{int(-r)}"] = OUTPUTS["tie_rod_toggle_angle_deg"](m, p.q, p.p) if p.ok else math.nan
        if r == -RACK_STOP:
            from suspkin.outputs.wheel import wheel_outputs
            out["steer30"] = -float(wheel_outputs(m, p.q).toe_deg) if p.ok else math.nan
    out["steer_margin"] = d_tog - out["steer30"] if math.isfinite(d_tog) else math.nan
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
    (OUT / f"{name}.md").write_text(res.to_markdown(), encoding="utf-8")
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


RIM_HEADING = "## Rim clearance (phase 3)"


def _rim_section() -> list[str]:
    """The section 'Rim clearance (phase 3)' is written from ``scripts/ulm019_clearance_addendum.py`` (its numbers
    come from that script, not from this one); it is carried over unchanged when this report is regenerated."""
    if not REPORT.exists():
        return []
    txt = REPORT.read_text(encoding="utf-8")
    a = txt.find(RIM_HEADING)
    b = txt.find("\n## Reproduce", a)
    return [] if a < 0 or b < 0 else txt[a:b].rstrip("\n").split("\n") + [""]


def main() -> None:
    hf = load_hardpoints(FRONT)
    hp0 = hf.corners["FL"]
    L, c = float(hf.vehicle_value("wheelbase_mm")), float(hf.vehicle_value("c_factor_mm_per_rev"))
    base = steering_facts(hp0, L, c)
    base.update(moves="none (current car)", maxmove=0.0)
    lines = ["# ULM019 design studies (phase 2)", "",
             "Generated by `scripts/ulm019_design_studies.py`; every number below comes from that script"
             + (", except the section 'Rim clearance (phase 3)', whose numbers come from "
                "`scripts/ulm019_clearance_addendum.py`" if _rim_section() else "") + ". The studies "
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
    # Review phase 2: the margin is a rack travel to toggle beyond the ±30 mm stop (m = MARGINS), imposed as the
    # toggle check at rack ±(30 + m) with a small μ (2°). The phase-2 build's "μ ≥ 10° at ±30 mm" is kept as A0 to
    # show what an angle margin means in rack travel.
    docA = yaml.safe_load((STUDIES / "ulm019_A_toggle.yaml").read_text(encoding="utf-8"))
    m1, m2 = MARGINS
    rack_at = ("constraints", 0, "rack")
    old = _with(_with(docA, rack_at, RACK_STOP), ("constraints", 0, "min_angle_deg"), 10.0)
    variants = [("A0: angle margin μ ≥ 10° at ±30 mm (phase-2 build)", "A0_toggle_mu10_at_30", old),
                (f"A1: F10 + F11, rack margin ≥ {m1:g} mm", "A1_toggle_margin_2mm", _with(docA, rack_at, RACK_STOP + m1)),
                (f"A2: F10 + F11, rack margin ≥ {m2:g} mm", "A2_toggle_margin_5mm", _with(docA, rack_at, RACK_STOP + m2)),
                (f"A3: F11 only, rack margin ≥ {m1:g} mm", "A3_toggle_margin_2mm_F11_only",
                 _only(_with(docA, rack_at, RACK_STOP + m1), "F11"))]
    rowsA = [("current car", base, "—")]
    resA = {}
    for title, name, doc in variants:
        r = run(doc, name)
        s = steering_facts(r.hardpoints, L, c) if r.hardpoints is not None else {}
        s.update(moves=moves_text(r), maxmove=max_move(r))
        rk = -float(doc["constraints"][0]["rack"])
        lam = next((cr.multiplier for cr in r.constraints if f"rack {rk:+g}" in cr.name), math.nan)
        rt = np.array([(t.after - t.target) / t.tolerance for t in r.targets])
        s["f_curve"], s["f"] = 0.5 * float(rt @ rt), r.best.f
        rowsA.append((title, s, f"{r.status.value}, λ = {lam:.2g}"))
        resA[name] = (r, s, lam)
    a0, sa0, _ = resA["A0_toggle_mu10_at_30"]
    a1, sa1, _ = resA["A1_toggle_margin_2mm"]
    a2, sa2, _ = resA["A2_toggle_margin_5mm"]
    a3, sa3, _ = resA["A3_toggle_margin_2mm_F11_only"]
    ks = [s["mu30"] / math.sqrt(s["rack_margin"]) for _, s, _ in rowsA[1:]
          if math.isfinite(s.get("rack_margin", math.nan)) and s["rack_margin"] > 0]
    lines += ["## Study A — front tie-rod toggle", "",
              f"Today the inner front tie rod toggles at rack {f(base['toggle'], 2)} mm (left template; the right wheel "
              f"mirrors at +{f(-base['toggle'], 2)} mm), inside the Setup sheet's ±30 mm. μ at −25 mm is "
              f"{f(base['mu25'], 1)}°. Problem: `studies/ulm019_A_toggle.yaml` — free F10 (TRI) and F11 (TRO) x, y, z "
              "in a ±15 mm box (assumption), bump steer held, smallest moves, and a **rack margin** m: the tie rod "
              "must still assemble, with μ ≥ 2°, at rack ±(30 + m) mm, so it toggles at least m mm of rack beyond "
              "the stop. The rack end cannot be assembled at the start, so the run ramps the check's rack travel "
              "up to its full value (s08 continuation, D21).", "",
              "Margins to toggle, three ways (all measured beyond the ±30 mm stop, left wheel in a left turn): the "
              "**rack margin** (rack travel between the stop and the toggle, mm), the **transmission angle** μ at "
              "the stop (the tie rod's angle out of the plane of the kingpin axis and the steering arm; 0 at toggle) "
              "and the **steer margin** (wheel steer between the stop and the toggle). μ is not proportional to the "
              f"rack margin: near the fold μ ≈ k·√(rack margin), with k = {min(ks):.1f}–{max(ks):.1f} °/√mm on these "
              "designs, so an angle margin of 10° is only about 0.8 mm of rack, while the steering ratio grows "
              "without bound and the wheel still turns several degrees in that last millimetre.", "",
              "| option | toggle at rack (mm) | rack margin beyond ±30 mm (mm) | μ at −30 mm (deg) | wheel steer at −30 mm "
              "(deg) | wheel steer at toggle (deg) | steer margin (deg) |", "|" + "---|" * 7]
    for name, s, _ in rowsA:
        tg = s.get("toggle", math.nan)
        L_ = s.get("steer30", math.nan)
        lines.append(f"| {name} | {'none to −45' if not math.isfinite(tg) else f(tg, 2)} | "
                     f"{'> 15' if not math.isfinite(tg) else f(s['rack_margin'], 2)} | {f(s['mu30'], 1)} | {f(L_, 1)} | "
                     f"{'—' if not math.isfinite(tg) else f(L_ + s['steer_margin'], 1)} | {f(s['steer_margin'], 1)} |")
    lines += [""]
    lines += steering_table(rowsA)
    lines += ["", "Headlines:", "",
              f"- The phase-2 build's A0 (μ ≥ 10° at ±30 mm) is confirmed numerically (toggle at {f(sa0['toggle'], 2)} mm) "
              f"but its \"10° margin\" is a rack margin of only {f(sa0['rack_margin'])} mm, with "
              f"{f(sa0['steer_margin'], 1)}° of wheel steer left in it: a rack-stop tolerance or rack/steering compliance "
              "of 1 mm takes the tie rod over centre. It does not clear the toggle in any useful sense.",
              f"- A1 (rack margin ≥ {m1:g} mm) needs {f(sa1['maxmove'])} mm as the largest point move: {sa1['moves']}. "
              f"The tie rod toggles at {f(sa1['toggle'], 2)} mm ({f(sa1['rack_margin'])} mm beyond the stop; μ at the stop "
              f"{f(sa1['mu30'], 1)}°). Bump steer stays at {f(sa1['bs'], 3)} deg/m (was {f(base['bs'], 3)}), largest "
              f"toe-curve change {f(toe_residual(a1), 4)}°.",
              f"- A2 (rack margin ≥ {m2:g} mm) needs {f(sa2['maxmove'])} mm and toggles at "
              f"{'no point up to −45 mm' if not math.isfinite(sa2['toggle']) else f(sa2['toggle'], 2) + ' mm'} "
              f"(μ at the stop {f(sa2['mu30'], 1)}°). A3 (F11 only, ≥ {m1:g} mm) needs {f(sa3['maxmove'])} mm on the "
              f"steering arm and toggles at {f(sa3['toggle'], 2)} mm; status {a3.status.value}.",
              f"- Cost of the margin: the objective f = ½Σr² (curve residuals in target tolerances plus the s08 move "
              f"term) is {sa1['f']:.2g} for A1 and {sa2['f']:.2g} for A2, of which the curve part is only "
              f"{sa1['f_curve']:.2g} and {sa2['f_curve']:.2g}: bump steer is held almost exactly either way, and the "
              "multiplier λ of the toggle check (per degree of μ at ±(30 + m) mm) mostly prices the moves. The real "
              "costs are the moves and the steering side effects below.",
              f"- Trade-off: Ackermann at 10 mm goes from {f(base['ack10'], 1)} % to {f(sa1['ack10'], 1)} % (A1), "
              f"{f(sa2['ack10'], 1)} % (A2) and {f(sa3['ack10'], 1)} % (A3); the steering ratio at 5 mm goes from "
              f"{f(base['ratio'], 3)} to {f(sa1['ratio'], 3)} (A1) and {f(sa2['ratio'], 3)} (A2).",
              "- Choose m from the rack-stop tolerance plus the rack and steering-column compliance the team allows "
              f"(m = {m1:g} and {m2:g} mm here are assumptions). The wheel steer at the stop (the inner lock) also "
              "changes; rim clearance of the moved F11 and its tie rod is in 'Rim clearance (phase 3)' below; the "
              "Setup sheet's 28° inner-lock estimate already disagrees with the geometry (phase-1 report).", ""]

    # ---------------------------------------------------------------------------------------- study B
    docB = yaml.safe_load((STUDIES / "ulm019_B_ackermann.yaml").read_text(encoding="utf-8"))
    keep = _with(docB, ("targets", 0, "value"), round(base["ack10"], 1))
    keep["constraints"].append({"type": "toggle", "rack": RACK_STOP + MARGINS[0], "min_angle_deg": 2})
    optsB = [(f"B1: keep ≈85 % pro, rack margin to toggle ≥ {MARGINS[0]:g} mm", "B1_ackermann_keep_toggle", keep),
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
              f"- B1 keeps {f(sb1['ack10'], 1)} % with a rack margin to toggle of {f(sb1['rack_margin'])} mm (toggle at "
              f"{'none to −45' if not math.isfinite(sb1['toggle']) else f(sb1['toggle'], 2)} mm) with "
              f"{f(sb1['maxmove'])} mm: {sb1['moves']}.",
              f"- B2 parallel steer: {sb2['moves']}; F11 moves {f(sb2['maxmove'])} mm. Bump steer "
              f"{f(sb2['bs'], 3)} deg/m, toggle {'none to −45 mm' if not math.isfinite(sb2['toggle']) else 'at ' + f(sb2['toggle'], 2) + ' mm'}, "
              f"steering ratio {f(sb2['ratio'], 3)}.",
              f"- B3 anti-Ackermann (−20 %): {sb3['moves']}; largest move {f(sb3['maxmove'])} mm. Bump steer "
              f"{f(sb3['bs'], 3)} deg/m, toggle {'none to −45 mm' if not math.isfinite(sb3['toggle']) else 'at ' + f(sb3['toggle'], 2) + ' mm'}, "
              f"steering ratio {f(sb3['ratio'], 3)}.",
              "- Moving F11 outboard by 20–30 mm brings the outer tie-rod ball towards the rim; rim clearance against an "
              "assumed 13 in rim is in 'Rim clearance (phase 3)' below; brake (caliper, disc) clearance is not "
              "modelled and must be checked in CAD. If the 'NEG' arm in STEERING.stp is the intended part, the "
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
        spec = tolerance_spec(yaml.safe_load((STUDIES / f"ulm019_C_tolerance_{axle}.yaml").read_text(encoding="utf-8")), hpx,
                              m.drivers)
        st = stack_up(hpx, spec, m.drivers)
        mc = monte_carlo(st)
        al = allocate(st)
        (OUT / f"C_tolerance_{axle}.md").write_text(report_markdown(st, mc, al, title=f"ULM019 {axle}"), encoding="utf-8")
        lines += _study_c_section(axle, st, mc, al)
    lines += _rim_section()
    lines += ["## Reproduce", "", "```", "python scripts/ulm019_design_studies.py",
              "python scripts/ulm019_clearance_addendum.py",
              "python -m suspkin design studies/ulm019_A_toggle.yaml --out a1.yaml --plot",
              "python -m suspkin tolerance data/ulm019_front.yaml --tol studies/ulm019_C_tolerance_front.yaml", "```", ""]
    REPORT.write_text("\n".join(lines), encoding="utf-8")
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
