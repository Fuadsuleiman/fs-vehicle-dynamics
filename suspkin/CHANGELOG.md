# Changelog

Dated, newest first. Changes to an output definition are flagged **[output definition]**.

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
