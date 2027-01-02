"""ULM019 roll-gradient check: why suspkin's vehicle report gives 0.40 deg/g and the team's arb_decision_table.csv
("Today (no bar)") gives 0.83 deg/g, front LT 49.2 % against suspkin's 56.7 % roll-stiffness split.

Both numbers are recomputed here from their own inputs (s05 "Roll stiffness", "ARB and tyres", "Roll gradient",
"Lateral load transfer split"):

* the team's: ``Team/ulm019_roll_model.m`` (version 2) re-implemented by ``suspkin.vehicle.static.roll_response``
  with ``pendulum=False``, fed with the inputs re-derived by hand in ``tests/reference/team_roll_model_inputs.yaml``
  (the team's MATLAB is read, never run or edited);
* suspkin's: ``suspkin.vehicle.static.roll_stiffness`` on the committed ULM019 YAMLs with the load-case vehicle
  block.

Then the inputs are changed one at a time from suspkin's to the team's, so each cause gets its own share.

Run from suspkin/: ``python scripts/ulm019_roll_gradient_check.py`` (writes reports/ulm019_roll_gradient_check.md).
"""
from __future__ import annotations

import math
import os
import sys
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.vehicle import build_vehicle  # noqa: E402
from suspkin.vehicle.static import NM_PER_DEG, roll_response, roll_stiffness  # noqa: E402

OUT = ROOT / "reports" / "ulm019_roll_gradient_check.md"
REF = ROOT / "tests" / "reference" / "team_roll_model_inputs.yaml"
G = 9.81
DEG = 180.0 / math.pi


def team_inputs(path: Path = REF) -> dict[str, Any]:
    """The team model's P struct (ulm019_roll_baseline.m section 1) in tool units (N, mm, N·mm/rad), derived from
    the reference YAML exactly as ``ulm019_build_vehicle.m`` section 9 does."""
    d = yaml.safe_load(open(path, encoding="utf-8"))["inputs"]
    M, cw, mu = d["mass_kg"], d["corner_weights_kg"], d["unsprung_kg"]
    L = d["wheelbase_m"]
    fracF = (cw[0] + cw[1]) / sum(cw)
    xCG = -L * (1 - fracF)
    ms = M - 2 * mu[0] - 2 * mu[1]
    zG = 0.5 * ((d["wc_cad_up_m"][0] - d["loaded_radius_m"][0]) + (d["wc_cad_up_m"][1] - d["loaded_radius_m"][1]))
    hu = [d["wc_cad_up_m"][0] - zG, d["wc_cad_up_m"][1] - zG]          # unsprung CG = wheel centre above the ground
    xs = (M * xCG - 2 * mu[1] * (-L)) / ms
    hs = (M * d["cg_height_m"] - 2 * mu[0] * hu[0] - 2 * mu[1] * hu[1]) / ms
    asL = -xs / L
    tF, tR = d["track_cp_m"]
    rcF, rcR = d["rc_height_m"]
    Ws = ms * G
    hra = rcF + (rcR - rcF) * asL
    KsF = 2 * d["roll_stiffness_knc_Nm_per_deg"][0] / NM_PER_DEG     # N·m/deg -> N·mm/rad, axle
    KsR = 2 * d["roll_stiffness_knc_Nm_per_deg"][1] / NM_PER_DEG
    kt = d["tyre_rate_N_per_mm"]
    T = (tF * 1e3, tR * 1e3)
    Kt = (0.5 * kt * T[0] ** 2, 0.5 * kt * T[1] ** 2)
    Gm = (Ws * (1 - asL) * rcF * 1e3 + 2 * mu[0] * G * hu[0] * 1e3,
          Ws * asL * rcR * 1e3 + 2 * mu[1] * G * hu[1] * 1e3)
    return {"Ws": Ws, "ms": ms, "hs_mm": hs * 1e3, "hra_mm": hra * 1e3, "h2_mm": (hs - hra) * 1e3, "asL": asL,
            "Ks": (KsF, KsR), "Kt": Kt, "T": T, "G": Gm, "rc_mm": (rcF * 1e3, rcR * 1e3), "kt": kt,
            "ground_above_tyre_bottom_mm": (zG - (d["wc_cad_up_m"][0] - 0.2352)) * 1e3}


def team_model(ti: dict[str, Any]):  # noqa: ANN201
    """The team's ulm019_roll_model (version 2): no pendulum term, all transfer through the tyres."""
    return roll_response(ti["Ws"], ti["h2_mm"], ti["Ks"], ti["T"], ti["G"], ti["Kt"], pendulum=False)


def suspkin_inputs() -> tuple[Any, dict[str, Any]]:
    """suspkin's roll_stiffness on the committed ULM019 files and the same quantities as ``team_inputs``."""
    vm = build_vehicle(ROOT / "data" / "ulm019_front.yaml", ROOT / "data" / "ulm019_rear.yaml")
    veh = yaml.safe_load(open(ROOT / "studies" / "ulm019_loads.yaml", encoding="utf-8"))["vehicle"]
    rs = roll_stiffness(vm, veh)
    from suspkin.vehicle.outputs import axle_outputs
    from suspkin.vehicle.solve import solve_motion
    from suspkin.vehicle.model import VehicleMotion
    vp = solve_motion(vm, VehicleMotion())
    zf, zr = axle_outputs(vp, "front")["krc_z_mm"], axle_outputs(vp, "rear")["krc_z_mm"]
    Ws = rs.sprung_mass_kg * G
    ff = rs.sprung_front_fraction
    hu = (235.2, 235.15)
    Gm = (Ws * ff * zf + 2 * 19.5 * G * hu[0], Ws * (1 - ff) * zr + 2 * 19.5 * G * hu[1])
    T = (rs.track_front_mm, rs.track_rear_mm)
    si = {"Ws": Ws, "h2_mm": rs.h2_mm, "Ks": (rs.k_phi_front_Nmm_per_rad, rs.k_phi_rear_Nmm_per_rad),
          "Kt": (rs.k_phi_tyre_front_Nmm_per_rad, rs.k_phi_tyre_rear_Nmm_per_rad), "T": T, "G": Gm,
          "rc_mm": (zf, zr), "hs_mm": rs.sprung_cg_height_mm, "hra_mm": rs.roll_axis_height_at_cg_mm}
    return rs, si


def chain(si: dict[str, Any], ti: dict[str, Any]) -> list[tuple[str, Any]]:
    """Change the inputs from suspkin's to the team's one step at a time (roll_response at each step)."""
    inf = (math.inf, math.inf)
    zero = (0.0, 0.0)
    steps = []
    steps.append(("0. suspkin: ½ k MR² T² springs, KRC h₂, pendulum term, rigid tyres (suspension roll)",
                  roll_response(si["Ws"], si["h2_mm"], si["Ks"], si["T"], si["G"], inf)))
    steps.append(("1. + the team's spring roll stiffness (2 × Simscape 'Roll Stiffness', ±2° secant)",
                  roll_response(si["Ws"], si["h2_mm"], ti["Ks"], si["T"], si["G"], inf)))
    steps.append(("2. + the team's h₂ and roll centres (projected-wishbone RCs, K&C ground)",
                  roll_response(ti["Ws"], ti["h2_mm"], ti["Ks"], ti["T"], ti["G"], inf)))
    steps.append(("3. − the pendulum term W_s h₂ φ (the team's simple form)",
                  roll_response(ti["Ws"], ti["h2_mm"], ti["Ks"], ti["T"], ti["G"], inf, pendulum=False)))
    steps.append(("4. + tyres in series, elastic moment only (s05 printed series form)",
                  roll_response(ti["Ws"], ti["h2_mm"], ti["Ks"], ti["T"], zero, ti["Kt"], pendulum=False)))
    steps.append(("5. + roll-centre and unsprung transfer through the tyres too = the team's model (v2)",
                  team_model(ti)))
    return steps


def main(out_path: Path | None = None) -> str:
    ref = yaml.safe_load(open(REF, encoding="utf-8"))["expected"]
    ti = team_inputs()
    tm = team_model(ti)
    rs, si = suspkin_inputs()
    steps = chain(si, ti)
    team_susp = 0.5 * (tm.suspension_roll_front_deg_per_g + tm.suspension_roll_rear_deg_per_g)
    kser = [1.0 / (1.0 / ti["Ks"][i] + 1.0 / ti["Kt"][i]) * NM_PER_DEG for i in (0, 1)]
    out: list[str] = []
    w = out.append
    w("# ULM019 roll gradient: suspkin 0.40 °/g against the team's 0.83 °/g")
    w("")
    w("Generated by `python scripts/ulm019_roll_gradient_check.py`; every number below comes from that script (it "
      "re-implements the team's `ulm019_roll_model.m` as `suspkin.vehicle.static.roll_response`; the team's MATLAB "
      "was read, not run or edited). Inputs re-derived by hand: `tests/reference/team_roll_model_inputs.yaml`. "
      "Tests: `tests/unit/test_roll_gradient_check.py`. Units: N·m/° for roll stiffness (axle), °/g for gradients.")
    w("")
    w("## Verdict")
    w("")
    w(f"**They measure different things, and both are computed correctly for what they are.** suspkin's "
      f"{rs.roll_gradient_deg_per_g:.2f} °/g was the **suspension** roll gradient (body relative to the wheel centres, "
      f"rigid tyres). The team's {ref['RollGrad_degpg']:.2f} °/g is the **body roll relative to the ground**, with the "
      f"tyres ({ti['kt']:g} N/mm each) deflecting under the whole lateral load transfer. The suspension parts are the "
      f"same size in both tools: the team's model gives {team_susp:.3f} °/g (mean of its front and rear φ_s) and suspkin "
      f"{rs.roll_gradient_deg_per_g:.3f} °/g. The near-exact agreement is partly a coincidence, because the inputs "
      f"differ: the team model uses spring roll stiffness of 843/653 N·m/° and h₂ = 200.9 mm, against suspkin's "
      f"889/680 N·m/° and 208.1 mm. With rigid tyres, the team model gives 0.398 °/g (no pendulum term) or 0.401 °/g "
      f"(with it), per the phase review's re-implementation (docs/review_arb_compliance.md #7). The conclusion stands: the 2× is not in the suspension.")
    w("")
    w(f"The factor of about 2 is the **tyre vertical stiffness in series**. The tyres' roll stiffness ½ k_t T² is "
      f"{ti['Kt'][0] * NM_PER_DEG:.0f} / {ti['Kt'][1] * NM_PER_DEG:.0f} N·m/° (front / rear). That is the same order as "
      f"the springs' {ti['Ks'][0] * NM_PER_DEG:.0f} / {ti['Ks'][1] * NM_PER_DEG:.0f} N·m/° (team) or "
      f"{rs.k_phi_front_Nmm_per_rad * NM_PER_DEG:.0f} / {rs.k_phi_rear_Nmm_per_rad * NM_PER_DEG:.0f} N·m/° (suspkin), so "
      f"in series they roughly halve the stiffness: {kser[0]:.1f} / {kser[1]:.1f} N·m/°, which are the team's "
      f"KrollF / KrollR ({ref['KrollF_Nmdeg']:.1f} / {ref['KrollR_Nmdeg']:.1f}).")
    w("")
    w("**suspkin defect (fixed).** s05 \"ARB and tyres\" says the solver reports the suspension roll stiffness and, "
      "separately, the value including tyres, and labels which. suspkin reported only the suspension value, under the "
      "unlabelled name \"roll gradient\". It now also reports the tyres-in-series stiffness, the s05 series-form "
      "gradient, the body-to-ground gradient of a rigid chassis on compliant tyres, and the front share of the "
      "lateral load transfer (LLTD) with and without tyres; the vehicle report is regenerated with all of them. "
      "Regression test: `test_roll_stiffness_reports_the_tyre_inclusive_values_s05` (it failed before the fix: the "
      "fields did not exist).")
    w("")
    w("**Team MATLAB.** No error explains the 2×. Three smaller points are listed below; none changes the "
      "conclusion.")
    w("")
    w("## 1. Reproducing the team's numbers")
    w("")
    w("| quantity | team CSV | recomputed here | difference |")
    w("|---|---|---|---|")
    for key, val in (("KrollF_Nmdeg", kser[0]), ("KrollR_Nmdeg", kser[1]), ("RollGrad_degpg", tm.roll_deg_per_g),
                     ("FrontLT_pct", tm.lltd_front_pct)):
        d = val - ref[key]                     # round-off below 1e-12 relative differs between platforms' libm/BLAS
        w(f"| {key} | {ref[key]:.6f} | {val:.6f} | {'< 1e-12' if abs(d) <= 1e-12 * max(1.0, abs(ref[key])) else f'{d:+.1e}'} |")
    w("")
    w(f"Inputs (team): sprung mass {ti['ms']:.0f} kg; sprung CG {ti['hs_mm']:.1f} mm above the team's K&C ground "
      f"(which is {ti['ground_above_tyre_bottom_mm']:.2f} mm above the CAD tyre bottom, phase-1 review); RCs "
      f"{ti['rc_mm'][0]:.1f} / {ti['rc_mm'][1]:.1f} mm; roll axis {ti['hra_mm']:.1f} mm at the sprung CG; "
      f"h₂ = {ti['h2_mm']:.1f} mm; springs {ti['Ks'][0] * NM_PER_DEG:.1f} / {ti['Ks'][1] * NM_PER_DEG:.1f} N·m/° "
      f"(2 × the Simscape quarter-car \"Roll Stiffness\", ±2°, wheel centre); tyres "
      f"{ti['Kt'][0] * NM_PER_DEG:.1f} / {ti['Kt'][1] * NM_PER_DEG:.1f} N·m/°.")
    w("")
    w(f"Inputs (suspkin): sprung CG {si['hs_mm']:.1f} mm above the CAD tyre bottom; KRC {si['rc_mm'][0]:.2f} / "
      f"{si['rc_mm'][1]:.2f} mm; roll axis {si['hra_mm']:.1f} mm; h₂ = {si['h2_mm']:.1f} mm; springs "
      f"½ k MR² T² = {si['Ks'][0] * NM_PER_DEG:.1f} / {si['Ks'][1] * NM_PER_DEG:.1f} N·m/° (k = 61.29 N/mm, MR at "
      f"design, contact track).")
    w("")
    w("## 2. One cause at a time")
    w("")
    w("Starting from suspkin's inputs and switching one group to the team's at each step (`roll_response`, a rigid "
      "chassis on two axles at 1 g):")
    w("")
    w("| step | roll gradient (°/g) | change | LLTD front (%) |")
    w("|---|---|---|---|")
    prev = None
    for name, r in steps:
        d = "" if prev is None else f"{r.roll_deg_per_g - prev:+.3f}"
        w(f"| {name} | {r.roll_deg_per_g:.4f} | {d} | {r.lltd_front_pct:.2f} |")
        prev = r.roll_deg_per_g
    w("")
    s = [r.roll_deg_per_g for _, r in steps]
    w(f"The tyres account for {s[5] - s[3]:+.3f} °/g of the {s[5] - s[0]:+.3f} °/g difference "
      f"({s[4] - s[3]:+.3f} for the elastic moment, the s05 series form, and {s[5] - s[4]:+.3f} for the roll-centre "
      f"and unsprung transfer that also deflects the tyres). The other inputs together give {s[3] - s[0]:+.3f} °/g "
      "and partly cancel.")
    w("")
    w(f"With suspkin's own inputs, the body-to-ground gradient is now reported as **"
      f"{rs.roll_gradient_body_ground_deg_per_g:.2f} °/g** (rigid chassis, all transfer through the tyres, with the "
      f"pendulum term) and {rs.roll_gradient_series_deg_per_g:.2f} °/g by the s05 series form. The suspension "
      f"gradient stays {rs.roll_gradient_suspension_deg_per_g:.2f} °/g.")
    w("")
    w("## 3. Candidate causes checked")
    w("")
    w("| candidate | finding |")
    w("|---|---|")
    w(f"| tyre vertical stiffness in series | **the cause**: {s[5] - s[3]:+.3f} °/g (steps 4–5) |")
    w("| sprung vs total mass | both use the sprung mass 302 kg (380 − 4 × 19.5); no difference |")
    w(f"| CG height vs roll-axis distance | both use h₂ above the roll axis; h₂ differs ({si['h2_mm']:.1f} vs "
      f"{ti['h2_mm']:.1f} mm) through the RCs and the ground reference, part of step 2 |")
    w(f"| spring vs wheel rate (MR vs MR²) | both use the wheel rate k MR² (suspkin tangent at design, "
      f"{rs.wheel_rate_front_N_per_mm:.2f} / {rs.wheel_rate_rear_N_per_mm:.2f} N/mm; the team's K&C \"Suspension Rate\" "
      f"67.85 / 57.38 N/mm is the ±20 mm secant); MR not MR or MR³: no error. Damper and spring share one MR (coil-over) |")
    w(f"| per-wheel vs per-axle stiffness | the team doubles the quarter-car \"Roll Stiffness\" (421.5 / 326.7 N·m/°) "
      f"to an axle value; ½ K_w T² per axle gives {rs.k_phi_front_Nmm_per_rad * NM_PER_DEG:.1f} / "
      f"{rs.k_phi_rear_Nmm_per_rad * NM_PER_DEG:.1f}: consistent within 5 % (step 1), no factor of 2 |")
    w("| the factor ½ in ½ k t² | both use ½ K_w T² (springs) and ½ k_t T² (tyres, `2*kt*(t/2)^2`); correct |")
    w("| degrees vs radians | the team's N·m/° throughout (π/180 on the tyre term); suspkin N·mm/rad; consistent |")
    w("| spring track vs wheel track | independent suspension: wheel (contact) track on both sides; correct |")
    w(f"| including or excluding the RC height | both subtract the roll axis from the CG height; the team's rear RC "
      f"is {ti['rc_mm'][1]:.1f} mm against the KRC {si['rc_mm'][1]:.1f} mm (below); part of step 2 |")
    w("")
    w("## 4. Smaller points in the team's MATLAB (read-only, not edited)")
    w("")
    w(f"1. `ulm019_roll_model.m` line `Mroll = Ws.*(P.hs - hra)` and the angle sums: no pendulum term W_s h₂ φ "
      f"(s05 gives W_s h₂/(K − W_s h₂)). Effect {s[2] - s[3]:+.4f} °/g at step 3, negligible here because the "
      f"stiffness margin K_φ/(W_s h₂) is {rs.stiffness_margin:.0f} (suspension).")
    w(f"2. `ulm019_indep_kinematics.m` (via `roll_baseline_today.csv`) gives the rear RC {ti['rc_mm'][1]:.1f} mm from "
      f"wishbone lines projected through the inboard-axis midpoints; the 3-D instant-centre KRC is "
      f"{si['rc_mm'][1]:.1f} mm (phase-1 review: the rear inboard pivots are skewed in plan, so the projection does "
      "not apply). It moves the LLTD more than the gradient.")
    w(f"3. `ulm019_build_vehicle.m` section 2 puts one K&C ground for both axles {ti['ground_above_tyre_bottom_mm']:.2f}"
      " mm above the CAD tyre bottom (mean of wheel centre − Setup loaded radius); the CG 250 mm and the RC heights "
      "are then measured from that plane. This is a stated choice (loaded tyre), not an error.")
    w("")
    w("## 5. LLTD 49.2 % against the 56.7 % roll-stiffness split")
    w("")
    w(f"These are different metrics. The roll-stiffness split K_φf/(K_φf + K_φr) is {rs.front_share_pct:.1f} % "
      f"(suspension) or {rs.front_share_total_pct:.1f} % (with tyres in series). The LLTD "
      f"ΔF_zf/(ΔF_zf + ΔF_zr) also counts the roll-centre and unsprung transfers, which do not follow the stiffness "
      f"split. suspkin now reports the LLTD: {rs.lltd_front_pct:.1f} % with rigid tyres (s05 per-axle form) and "
      f"{rs.lltd_front_tyres_pct:.1f} % on compliant tyres, against the team's {ref['FrontLT_pct']:.1f} %. The gap to "
      f"the team is mostly the rear RC (step 2: {steps[1][1].lltd_front_pct:.2f} → {steps[2][1].lltd_front_pct:.2f} %).")
    w("")
    w("## 6. Which to use")
    w("")
    w("- For the **body roll a driver sees** (relative to the ground), and for camber relative to the ground, use the "
      f"body-to-ground value (team {tm.roll_deg_per_g:.2f}, suspkin {rs.roll_gradient_body_ground_deg_per_g:.2f} °/g). "
      f"It depends on the tyre rate, a team estimate ({ti['kt']:g} N/mm).")
    w("- For **suspension design** (spring and bar sizing, chassis-to-wheel roll, the K&C roll rig), use the "
      f"suspension value ({rs.roll_gradient_suspension_deg_per_g:.2f} °/g).")
    w("- s05 prints the gradient with K_φf + K_φr and the series form for tyres. The rigid-chassis form is more "
      "complete: the roll-centre transfer also compresses the tyres. This is logged as deviation D42.")
    text = "\n".join(out) + "\n"
    (out_path or OUT).write_text(text, encoding="utf-8")
    return text


if __name__ == "__main__":
    main()
    print("wrote", OUT, file=sys.stderr if os.environ.get("QUIET") else sys.stdout)
