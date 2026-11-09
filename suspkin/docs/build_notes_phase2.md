# Build notes, phase 2: sensitivity, tolerance and design from targets

Branch `suspkin/phase2`, on top of phase 1 (`suspkin/phase1`, 37e067d). Section references (s07, s08, s11 …) are to
the team's Suspension kinematics theory reference. Every number below comes from a test in `tests/`, from
`python scripts/phase2_gate_summary.py` (gate values) or from `python scripts/ulm019_design_studies.py` (which
writes `reports/ulm019_design_studies.md`).

## 1. What was added

```text
src/suspkin/
├── sensitivity/hardpoints.py   + sensitivities_at_poses, with_coordinates (WC carries SP/CP), pose_at, new outputs
├── tolerance.py                tolerance spec, interval stack-up, Monte Carlo check, allocation, report
├── design/
│   ├── engine.py               generic scaled NLP: TRF / SLSQP / trust-constr, restarts, GN-SQP polish,
│   │                           independent KKT + multipliers, rank (SVD), reduced Hessian, LHS multi-start
│   ├── problem.py              suspkin.design/1 parser: variables, targets (curves, scalars, Ackermann, anti), constraints
│   ├── evaluate.py             nested evaluation: probes solved by continuation order, branch check, design Jacobian
│   └── run.py                  run_design, ramp continuation, tables, markdown, hardpoint YAML writer, plots
└── __main__.py                 + `design` and `tolerance` commands
studies/                        ULM019 study problems (A toggle, B Ackermann, C tolerance front/rear)
scripts/ulm019_design_studies.py, scripts/phase2_gate_summary.py
reports/ulm019_design_studies.md, reports/ulm019_design_studies/   (optimised YAMLs and per-run reports)
docs/design_format.md           problem and tolerance file formats
```

## 2. API

| Call | Returns / notes |
|---|---|
| `sensitivity.sensitivities_at_poses(model, poses, outputs_per_pose, coords, eps=1e-3, carry=CARRY)` | one (n_out × n_coord) dy/db per pose (s07 design set); the ±eps models are built once per coordinate and reused at every pose. `hardpoint_sensitivity` now shares the column routine |
| `sensitivity.with_coordinates(hp, {(key, axis): Δ}, carry)` | moved corner; WC carries SP and CP so the static alignment is kept |
| `sensitivity.OUTPUTS` | + `krc_height_mm`, `krc_migration`, `dmr_dz_per_m`, `half_track_change_wc_mm`, `wheel_recession_mm`, `spindle_offset_mm`, `tie_rod_toggle_angle_deg`, `rack_per_steer_mm_per_deg`, `steer_axis_ground_x/y_mm`; `OUTPUT_UNITS` |
| `tolerance.tolerance_spec(doc, hp, drivers)` / `load_tolerances(path, hp, drivers)` | `ToleranceSpec` (coords, t, outputs, travel, allowed bands, MC settings, assumptions) |
| `tolerance.stack_up(hp, spec)` | `StackUp`: `nominal`, `S` [output, travel, coord], `worst_case` = Σ\|S\|t, `rss`, `shares(output, j)`, `widest(output)`, `point_matrix()` |
| `tolerance.monte_carlo(stack, n, seed)` | `MonteCarlo`: `sample_std`, `linear_std`, `mean_shift`, `observed_range`, `vertex_hi/lo`, `nonlinearity_ratio`, `second_order`, standard errors |
| `tolerance.allocate(stack)` | `Allocation`: common `scale` λ, `balanced` per-point tolerances (max Σ log t, SLSQP in log t), `alone`, band usage |
| `tolerance.run_tolerance(corner_yaml, tol_yaml, corner=None, mc=None)`, `report_markdown`, `stack_csv_rows` | CLI back end |
| `design.load_problem(path)` / `problem_from_dict(doc, base_dir, source, hardpoint_file=None)` | `DesignProblem`; `DesignInputError` on a bad file |
| `design.run_design(problem, multistart=None, seed=None, method=None)` | `DesignResult`: `status` (`DesignStatus`), `x`, `best` / `runs` / `minima` (`LocalResult`: f, KKT residual and test, multipliers, rank, reduced-Hessian eigenvalues, ramp stages), `targets`, `constraints`, `moves`, `outputs` (before → after), `warnings`; `.to_markdown()`, `.write_hardpoints(path)`; `plot_result(res, png)` |
| `design.DesignEvaluator(problem, rho)` | the problem as an engine `Problem` in z = (x − x_base)/D: `residuals`, `jacobian`, `ineq`, `ineq_jac`, `ok`, `evaluate(z, jac)` |
| `design.engine.local_solve(problem, z0, method)`, `multistart`, `kkt_check`, `rank_report`, `FunctionProblem` | generic engine, also used by the textbook tests |
| `python -m suspkin design problem.yaml --out result.yaml [--report r.md] [--plot [png]] [--multistart N]` | exit 0 CONVERGED, 2 other status (best design still written), 1 input error |
| `python -m suspkin tolerance corner.yaml --tol tol.yaml [--corner] [--mc N] [--out r.md] [--csv long.csv]` | exit 0, 2 if a travel point failed, 1 input error |

Formats: `docs/design_format.md`.

## 3. How it works (and where it departs from the reference)

- **Exact Jacobians.** Every target and output constraint is a function of probe outputs (an output at a travel
  point). Probes are solved in order of distance from design, each stepped in from the nearest solved probe in ≤ 5 mm
  steps or warm-started from the previous evaluation, with the branch signature checked against the design
  position. dy/dx comes from `sensitivities_at_poses` (s07 implicit differentiation, design set: link lengths and
  body constants follow the moved point); composite quantities (Ackermann %) use the chain rule through their
  closed-form combine function.
- **Engine** (s08). Variables scaled by the box half-width; bounds-only problems by SciPy TRF (D22); constrained
  problems by SLSQP with restarts and a Gauss–Newton SQP polish on the active set (D20), or trust-constr. After every
  local solve an independent KKT check estimates the multipliers by BVLS on the active set (D25) and applies the
  s08 test relative to the size of the cancelling terms (D17). The SVD of the scaled target Jacobian names null and
  weak directions; `regularisation: auto` adds ρ = 1e-4 only when a null direction exists (D23). Latin-hypercube
  multi-start; distinct minima are listed.
- **Failures are statuses.** A probe that does not assemble makes the evaluation not OK: residuals become a finite
  penalty (10 × the largest start residual, at least 1e3) with a zero Jacobian, inequalities become −1, so TRF
  shrinks its trust region and SLSQP backtracks (s08 "a failed assembly is a rejected step"). A start that does not
  assemble returns `START_NOT_ASSEMBLED`; constraint probes marked `ramp` (the toggle check) are ramped in from a
  smaller rack travel (D21).
- **Tolerances are intervals** (s11; D18). Headline W = Σ\|S\|t; RSS labelled. The design set holds static toe and
  camber by construction, the s07 adjuster default (D19). Monte Carlo samples the box (uniform as an exploration
  device), solves each sample exactly, evaluates the two linear worst-case vertices, and flags an output when the
  exact model departs from the linear one by more than 5 % of W or the mean shifts by more than 0.1 σ and 3 standard
  errors.
- **Toggle margin.** New output `tie_rod_toggle_angle_deg` (D24): the tie-rod transmission angle about the kingpin
  axis, 0 at toggle; the exact toggle location is still the TRAVEL_LIMIT of a continuation sweep.

## 4. Tests and gate results

`pytest` from `suspkin/`: **641 tests: 631 passed, 10 skipped, 0 failed** (about 100 s). Phase 1 had 582 passed,
10 skipped; the 49 new tests are in four files.

| File | Tests | What they check |
|---|---|---|
| `test_design_engine.py` | 12 | gate (f): TC-NOC-20 Rosenbrock (LS and general), NOC-21 equality QP x* and λ = (3, −2), NOC-22 active-set QP x* = (1.4, 1.7), λ₁ = 0.8 (the corrected value), NOC-23 Ex 12.1–12.4 and 12.8 (x, λ, reduced Hessian 1.4, and df*/dδ = −λ by relaxing the disc), NOC-25 SQP test problem, NOC-31 extended Rosenbrock, THO-01 Branin (0.397887) and Rosenbrock box by multi-start; bound multipliers; rank report names a null direction; LHS strata; failed start is a status |
| `test_design.py` | 23 | gates (a), (b), (c), (e): below; Ackermann composite = `steer_state` (85.08 %); finite penalty; multistart with non-assembling starts; written YAML reloads (Blundell and ULM019 CAD frame, RACK_C kept on the rack line); problem-file errors; CLI; `reference` targets from another file; toggle angle → 0 at −27.9 mm |
| `test_tolerance.py` | 14 | spec classes and overrides, interval algebra, static toe/camber held, stack-up = `hardpoint_sensitivity`, gate (d) front and rear, allocation meets the bands (re-run stack-up), impossible band reported, file errors, CLI and CSV |
| `test_sensitivity.py` (phase 1) | 4 | unchanged; the refactored column routine passes the re-solve check |

Gate values (`scripts/phase2_gate_summary.py`):

- **(a) Blundell §4.10.** 9 coordinates moved by 10–18 mm (LF.x, LF.z, LR.z, UF.z, UR.y, UBJ.z, TRI.y, TRI.z, DC.y),
  ±30 mm boxes, targets camber, toe, half-track change and MR at 9 travels over ±60 mm. CONVERGED in 32 evaluations.
  The start has exactly one null direction (LF along its own pivot axis) which the tool names and regularises
  (ρ = 1e-4). Curves match to 1.3e-9° (camber), 4.1e-9° (toe), 4.0e-8 mm (track), 6.1e-11 (MR); every coordinate
  except LF.x is back to 3.2e-5 mm; the range-space part of the coordinate error is 3.3e-5 mm, LF.x stays +15 mm off
  (it is not identifiable from any curve).
- **(b) ULM019.** 9 coordinates (the 8 above without LF.x, plus PI.y) moved by 10–18 mm, 9 travels over ±25 mm, full
  rank. Front: 23 evaluations, curves within 2.3e-13, coordinates within 1.8e-10 mm, σ_min/σ_max 7.7e-5. Rear:
  17 evaluations, curves within 2.6e-13, coordinates within 2.0e-10 mm, σ_min/σ_max 2.7e-4.
- **(c) Design Jacobian** (7 variables including WC.z, 11 targets including KRC height and migration, dMR/dz, bump
  steer and Ackermann, 4 constraint rows including the toggle angle and a link length) against central differences of
  full re-solves: max error 6.7e-9 of the row maximum (test: 1e-6).
- **(d) Monte Carlo vs linear on ULM019** (400 samples, 45 coordinates, ±0.5/±1 mm): 0 failures; σ_MC/σ_lin
  0.94–1.01 (front) and 0.93–1.01 (rear) over the unflagged outputs, nonlinearity ≤ 2.7 % of W. The motion ratio
  is flagged (nonlinearity up to 19 % of W): the short rocker links make its second-order term matter.
- **(e) Robustness.** An unreachable link length returns INFEASIBLE, an unreachable bump-steer target returns
  TARGETS_NOT_MET with the bound multiplier reported, a toggle check at ±30 mm on the current car returns
  START_NOT_ASSEMBLED without the ramp and CONVERGED with it.

## 5. ULM019 design studies (reports/ulm019_design_studies.md)

Options for the team, not decisions; all boxes, margins, tolerances and bands are assumptions in `studies/`.

- **A (toggle).** Today the inner tie rod toggles at −27.91 mm rack. *Revised in the phase-2 review*: the margin is
  the rack travel to toggle beyond the ±30 mm stop, not an angle (near the fold μ ≈ 11°·√(rack margin), so the
  first build's "μ ≥ 10° at ±30 mm", kept as A0, toggles at −30.82 mm: 0.82 mm of rack). With F10/F11 free in
  ±15 mm and bump steer held, a 2 mm rack margin needs at most 5.76 mm (A1, toggle −32.03 mm, μ 15.6° at the
  stop), 5 mm needs 9.48 mm (A2, −35.03 mm, μ 24.2°), F11 alone 4.32 mm for 2 mm (A3). Ackermann at 10 mm falls
  from 85.1 % to 76.5 / 70.5 / 70.0 %; bump steer changes by < 0.03 deg/m. See `docs/review_phase2.md`.
- **B (Ackermann).** Keeping 85 % with a 2 mm rack margin to toggle needs 18.81 mm (F11 and the rack end z;
  13.45 mm in the first build for the 0.87 mm margin of μ ≥ 10°). Parallel and
  −20 % anti need a ±30 mm box (the ±15 mm box reaches 18.6 % at best): F11 about 20–27 mm outboard and 20–25 mm
  rearward, rack end 26–30 mm forward; bump steer is held within 0.12 deg/m; the toggle disappears up to −45 mm; the
  steering ratio magnitude rises from 3.96 to 5.52 / 5.88; inner lock at 25 mm rack drops from 38.1° to 20.6 / 18.9°.
- **C (tolerance).** At ±0.5 mm CNC / ±1 mm welded the worst-case toe at ±25 mm is ±0.245° front and ±0.289° rear
  (RSS ±0.10 / ±0.13°), 2.5× and 2.9× the assumed ±0.1° band; camber gain at design is ±3.10 / ±3.99 deg/m against
  ±1 deg/m. Bump steer is driven by the z of TRI, LR, TRO, LBJ, LF (front) and TRI, UR, UBJ, TRO (rear); camber gain
  by UR, UBJ, UF z (front) and LR, UR z (rear). The recommended tolerances (balanced allocation, rounded down to
  0.05 mm) are 0.10–0.40 mm on the arm and steering points, except rear LF (2 mm cap) and UF (1.10 mm); the rocker
  and damper points are left to the MR requirement, where the Monte Carlo flags the second-order term.

## 6. Gaps

1. **As-built parameter set and adjusters** (s07): tolerances use the design set (D19). Link-length tolerances
   (rod ends, tie-rod length) and explicit adjuster unknowns are not implemented.
2. **SQP details** (s08): no second-order correction or elastic mode (SciPy SLSQP); inconsistent linearisations show
   as INFEASIBLE. The augmented-Lagrangian alternative and the simultaneous (García de Jalón) recovery of a start
   that cannot be assembled are not implemented; such starts are reported and skipped.
3. **Robust design** (s08 continuous robust objective) and left–right asymmetry σ (s07, double-bump steer) are not
   implemented; the tolerance study is one corner at a time.
4. **Targets not available:** roll steer / roll camber and roll-centre migration in roll (need the two-corner roll
   solve inside the evaluator), anti % with a brake split, Dixon's 2-D seed (s08 "Starts from a sound seed") and the
   Dixon Table 12.10.2 recovery case (no 2-D model in the suite).
5. **Packaging** is boxes, link lengths and point-to-point distances only: no rim, brake or chassis-tube clearance
   (no CAD geometry). Studies A and B move F11 towards the rim and must be checked in CAD.
6. **Speed.** Each evaluation re-solves every probe; a 6-variable constrained study takes 10–30 s, the 2000-sample
   Monte Carlo about 40 s per corner. Fine for the team car; no parallelism.
7. **Code health.** Ruff C901 flags seven new functions (complexity 13–18 against 12), as in phase 1; no mypy run.
8. Deviations D17–D25 are in `docs/theory_deviations.md`.
