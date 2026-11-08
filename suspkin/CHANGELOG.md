# Changelog

Dated, newest first. Changes to an output definition are flagged **[output definition]**.

## 0.3.0 (2026-11-08): phase 2 (sensitivity, tolerance, design from targets)

- `suspkin.tolerance` and `python -m suspkin tolerance`: per-coordinate tolerances (default, classes, per-point and
  per-axis overrides) in `suspkin.tolerance/1` YAML; first-order worst-case interval (s11) and labelled RSS of every
  output at every travel point from the exact s07 sensitivities; Monte Carlo check with worst-case vertices and a
  second-order flag; ranked contributors; inverse use (common scale and balanced per-point allocation for allowed
  bands); long CSV.
- `suspkin.design` and `python -m suspkin design`: `suspkin.design/1` problem files (free coordinates with
  packaging boxes, curve and scalar targets with tolerances and weights, `hold` and `reference` target values,
  link-length / clearance / toggle / output / MR / assembly constraints); nested exact evaluation with
  continuation-ordered warm starts and branch checks; exact design Jacobian; SciPy TRF for bounds-only problems,
  SLSQP or trust-constr with constraints, restarts and a Gauss–Newton SQP polish; Latin-hypercube multi-start;
  finite penalties for failed assemblies; ramp continuation for constraint probes; independent KKT check,
  multipliers with df*/dδ, SVD rank report with named null directions and regularisation; second-order check;
  report, optimised hardpoint YAML in the source frame, plots.
- **[output definition]** New sensitivity outputs: `krc_height_mm`, `krc_migration`, `dmr_dz_per_m`,
  `half_track_change_wc_mm`, `wheel_recession_mm`, `spindle_offset_mm`, `tie_rod_toggle_angle_deg` (new: tie-rod
  transmission angle, D24), `rack_per_steer_mm_per_deg`, `steer_axis_ground_x/y_mm`; composite `ackermann_pct` and
  anti % targets. `sensitivity.sensitivities_at_poses` reuses the perturbed models over many poses;
  `with_coordinates` (WC carries SP and CP).
- Exit-gate tests: Blundell §4.10 and ULM019 front/rear rebuilt from their curves, design Jacobian against full
  re-solves, Monte Carlo against the linear stack-up, robustness, Nocedal / Thomas et al. engine cases.
- `reports/ulm019_design_studies.md` (toggle, Ackermann, tolerance studies) from `scripts/ulm019_design_studies.py`;
  `scripts/phase2_gate_summary.py`; `docs/design_format.md`; deviations D17–D25.

## 0.2.0 (2026-11-08): phase 1b (outputs, ULM019 import, sweeps, cross-check)

- `suspkin.io.xlsx_import` and `python -m suspkin import-xlsx`: the team workbook to `data/ulm019_front.yaml`
  and `data/ulm019_rear.yaml`; frame `CAD_AXES` in the hardpoint format; `vehicle` and `provenance` blocks;
  user-typed `lengths`.
- s06 input checks 3 (rack centre on the rack line), 4 (typed lengths) and 7 (0.1 mm chassis perturbation).
- **[output definition]** New outputs: spindle offset r_h and hub offset x_h, wheel-frame caster and KPI,
  ground-referenced variants (any ground normal), bump caster and KPI rates, ε_BC2 and ε_BS2 from q″, FVIC and
  SVIC (homogeneous), instant screw axis and instant steer axis, kinematic RC with Dixon's velocity form and
  exact migration, roll camber / roll steer / roll toe (body and ground), anti-dive / rise / lift / squat with
  the s03 force-line table, MR / MR² / dMR/dz / rocker angle and rate / pushrod length, wheel rate, wheel
  angles, Ackermann % (s04, from straight-ahead) and steering ratio; right-wheel wrapper `outputs.side.for_side`.
- `suspkin.sensitivity`: design-set hardpoint sensitivities by implicit differentiation (s07).
- `suspkin.sweep` / `SweepTable` and `python -m suspkin sweep` (CSV with version stamp and input echo, s11
  placard codes C and D, optional `--plot`).
- `suspkin.crosscheck`, `scripts/ulm019_crosscheck.py` and `reports/ulm019_crosscheck.md`: ULM019 against the
  team's Simscape K&C and MATLAB solver; Simscape template baseline reproduced.
- Golden files `tests/golden/` and `scripts/regenerate_golden.py` (s12).
- Deviations D14–D16 logged.

## 0.1.0 (2026-11-08): phase 0 and phase 1a (solver core)

- Package skeleton, README, conventions summary, theory-deviation log.
- Hardpoint file format `suspkin.hardpoints/1` and a validating loader.
- Theory reference test cases and reader scripts copied into `tests/reference/` and run under pytest.
- Constraint library of s06, the point-coordinate corner (double wishbone, push/pullrod to a rocker, damper,
  rack or fixed toe link), Algorithm N, Algorithm C, velocity and acceleration solves, the closed-form oracle.
- Minimal wheel outputs **[output definition]**: wheel centre, spin axis, disc contact point P and locked
  P_k, camber, toe, caster, KPI, scrub, trail, half-track change, wheel recession, damper length.
