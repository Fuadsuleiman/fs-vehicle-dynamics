# Build notes, phase 1b: outputs, ULM019 import, sweeps and the cross-check

Branch `suspkin/phase1`, on top of phase 1a (`docs/build_notes_phase1a.md`). Section references (s01 …) are to
the team's Suspension kinematics theory reference. Every number below comes from a test in `tests/` or from
`scripts/ulm019_crosscheck.py` (which writes `reports/ulm019_crosscheck.md`).

## 1. What was added

```text
src/suspkin/
├── io/xlsx_import.py        team workbook -> hardpoint YAML (+ checks, provenance)
├── outputs/
│   ├── wheel.py             extended: spindle offset, wheel-frame caster/KPI, ground normal n, ε_BC2/ε_BS2, caster/KPI rates
│   ├── rigid.py             upright twist (ω, v) and its derivative (α, a) by the s02 least-squares equations
│   ├── pose.py              solve_pose(): Newton (+ Algorithm C fallback), residual check, q′ per driver, q″ (bump)
│   ├── instant.py           FVIC/SVIC (homogeneous), screw axis, AntiConfig/anti_outputs
│   ├── axle.py              kinematic RC (homogeneous), heave RC + exact migration, roll_state (roll camber/steer)
│   ├── steering.py          steer_state (δ_L, δ_R, Ackermann %, steering ratio), instant steer axis
│   ├── motion.py            MR, MR², dMR/dz, rocker angle/rate, pushrod length, wheel_rate
│   └── side.py              for_side(): right-wheel vehicle-frame values from the left template (s01)
├── sensitivity/hardpoints.py  design-set d(output)/d(hardpoint) by implicit differentiation (s07)
├── sweeps.py                suspkin.sweep(), SweepTable, read_csv
├── crosscheck.py            team MATLAB definitions and the Simscape K&C post-processing rebuilt on suspkin
└── __main__.py              python -m suspkin sweep | import-xlsx
data/ulm019_front.yaml, ulm019_rear.yaml           generated from the workbook (do not edit)
data/reference/simscape_dwishbone_template.yaml    Simscape template corner (read-only copy of its data)
reports/ulm019_crosscheck.{md,csv}, simscape_template_check.csv
scripts/ulm019_crosscheck.py, regenerate_golden.py
tests/golden/*.csv                                  s12 golden files
```

## 2. API additions

| Call | Returns / notes |
|---|---|
| `suspkin.io.import_xlsx(path, out_dir=None, stem="ulm019", alignment="setup")` | `ImportReport(issues, warnings, checks, documents, written)`; writes only when every check passes. `read_suspension_sheet`, `sheet_to_documents` for the steps |
| `python -m suspkin import-xlsx <xlsx> [--out-dir] [--alignment setup\|cad]` | exit 1 and nothing written on any import issue |
| `suspkin.sweep(corner, bump=(a,b,h), steer=None\|(a,b,h), corner_id=None, anti=None)` | `SweepTable`: `columns` (numpy arrays, units in names and `.units`), `status`, `placards` (s11 codes C/D), `meta` (tool version, input SHA-256, options). `.select(...)`, `.row(i)`, `.to_csv(path)`; `sweeps.read_csv` |
| `python -m suspkin sweep <yaml> --bump A B --step S [--steer A B --steer-step S] --out f.csv [--plot [png]]` | exit 0 OK, 1 input rejected, 2 some points failed |
| `outputs.pose.solve_pose(model, q_start=None, **travel)` | `Pose` with `qd[driver]`, `qdd` (bump), `.wheel(column, n)`, `.twist()` |
| `outputs.wheel.wheel_outputs(model, q, qd, qdd=None, n=e_z)` | new fields `spindle_offset_mm`, `hub_offset_x_mm`, `spindle_offset_perp_mm`, `caster/kpi_wheel_frame_deg`, `steer_axis_ground_point`, `identity_residual_mm`; rates add `caster_per_mm`, `kpi_per_mm`, `camber_quadratic`, `toe_quadratic` |
| `outputs.instant.fvic/svic(P, v_P, ω)`, `screw_axis(twist)`, `anti_outputs(axle, v_P, v_C, AntiConfig)` | homogeneous centres with `at_infinity` (|v|/|ω| > 1e5 mm, D14) |
| `outputs.axle.kinematic_roll_centre(...)`, `heave_roll_centre(model, z)`, `roll_state(model, φ_deg)` | KRC (y, z, flags, sin angle, IRCs); velocity-form cross-check; exact dZ_K/dz; roll camber body/ground, roll toe, ε_RS; `ROLL_GROUND_PLACARD` |
| `outputs.steering.steer_state(model, rack, heave, wheelbase, c_factor)`, `instant_steer_axis(pose)` | δ_L, δ_R (yaw sense), Ackermann % from straight-ahead and with static toe, steering ratio (signed, s04) |
| `outputs.motion.motion_outputs(model, q, qd, qdd)`, `wheel_rate(k, MR, dMR/dz, F)` | MR compression-positive (s01/s05), chain rule for any driver |
| `outputs.side.for_side(w, "right")` | s01 sign rule: physical signs kept, δ and lateral vectors mirrored, ω_R = (−ω_x, ω_y, −ω_z) |
| `sensitivity.hardpoint_sensitivity(model, outputs, points, **travel)` | `Sensitivity.matrix`, `.get(output, point)`; built-in outputs in `OUTPUTS` (angles, scrub, trail, bump steer/camber, swing-arm slope, MR); `sensitivity_by_resolve` for checks |
| `CornerModel.input_checks(perturbation=True)` | adds s06 checks 3 (`extra_points.RACK_C` on the rack line), 4 (`lengths:` typed lengths) and 7 (`perturbation_check`) |
| Hardpoint format | `frame: CAD_AXES` + `cad_axes: {forward, up}`; `lengths`; `vehicle` and `provenance` blocks (`HardpointFile.vehicle_value(key)`) |

## 3. ULM019 import

- Frame from the Setup sheet's axis codes (R = [e_F; e_L; e_U], e_L = e_U × e_F, the same construction as
  `ulm019_build_vehicle.m`); x = 0 at the CAD front axle line, y = 0 on the centreline, z = 0 through the
  undeflected-tyre bottom of each axle (F03 / R03). Wheel centres land at z = 235.200 (front) and 235.150 (rear).
  Every link length is preserved to 5.7e-14 mm. R_L = |F03 − F01| = 235.325 mm, so the disc contact point sits
  on the ground to 3e-4 mm.
- Static alignment: the Setup values (−1.87° / −0.27° front, −1.60° / +0.06° rear) with SP rebuilt from them,
  which is what the team's Simscape model does. **The CAD spin axis F02 gives front toe −0.493°** (the CAD
  steer offset the Setup notes describe); camber and the rear agree with the sheet within the 0.011° resolution
  of points typed to 0.01 mm over 50 mm. `alignment="cad"` uses F02/R02 as typed.
- Blank ARB rows: no ARB. Rear: toe link R10/R11 as a fixed link. Source column, notes and the Setup items are in
  `provenance` and `vehicle`. The importer flags R01, whose Source is CAD while its note says X is an estimate.

## 4. Tests

`pytest` from `suspkin/`: **580 tests: 570 passed, 10 skipped, 0 failed** (about 17 s). `tests/reference/`:
397 passed, 7 skipped (unchanged). `tests/unit/`: 173 passed, 3 skipped (TC-DIX-02, -04 and -05 moved from n/a
to covered).

| File | Tests | What they check |
|---|---|---|
| `test_xlsx_import.py` | 18 | rotation codes; WC z 235.2 / 235.15; F06 by hand; contact point on the ground; Setup and CAD alignments (F02 −0.493° flagged); left side y > 0; every link length preserved; topology, symmetry, no ARB; Source provenance; changed layout, blank point, partial ARB, bad units/axes/side rejected; another CAD frame gives the same car; committed YAMLs current; files written |
| `test_input_checks.py` | 5 | CAD_AXES = CREO_ULM019; frame errors; check 4; check 3; check 7 on two corners |
| `test_outputs_full.py` | 23 | s02 Blundell values: r_h 70.773 / 71.193, x_h −0.829 / −3.451, identities to 1e-9 mm, caster/KPI and scrub/trail at P and P_k at strut −100; ground relations (1° roll and pitch); ε_BC2, ε_BS2 vs differences of exact rates; right-wheel mirror test (s01); FVIC/SVIC at design, −50, −100 and LS ω vs three-point; screw axis (Knapczyk Table 3, Blundell); instant steer axis through G and D, pitch 0; steered caster/KPI 4.4321/8.4984; KRC 21.93 mm, velocity form = IC to 1e-9 mm, migration vs differences; KRC closed forms, coincident and parallel lines; TC-DIX-04, TC-DIX-05 (corrected ε_B1,SB = 4.075, ε_H2,Roll = 1.2495); TC-DIX-02; roll test 1 (ε_RS 2.9128e-4, ±1.001767) and central differences of the two-corner roll solve; anti cases (Milliken P10.6, Gillespie Ex 1, inboard drive); MR 0.591 and dMR/dz vs differences, driver independence; Dixon wheel rate 48 N/mm; Ackermann definition; steer symmetry, rates, ratio |
| `test_sensitivity.py` | 4 | implicit dy/db vs central differences of full re-solves (8 outputs × 7 points × 3 axes, Blundell and ULM019 front, 1e-6 of the row maximum); step independence; failure status |
| `test_sweep.py` | 5 | sweep = direct outputs; TRAVEL_LIMIT rows NaN with status (illustrative corner over-centre); steer grid symmetry and KRC rows; CSV round trip; CLI exit codes |
| `test_golden.py` | 7 | six golden cases (ULM019 front/rear heave, front lock-to-lock + heave-steer box corners, front/rear roll ±3°, Blundell heave), inputs' SHA-256 |
| `test_ulm019_crosscheck.py` | 6 | team ground 10.85 / 10.60 mm; MATLAB agreement within its printed precision; MATLAB gradients with its CAD axis; Simscape agreement or rebuilt-method agreement for every row; bump-caster sampling bound; committed report CSV current |

## 5. ULM019 cross-check summary (reports/ulm019_crosscheck.md)

- **Team MATLAB = suspkin** on all nine metrics with the MATLAB definitions (scrub/trail from the wheel-centre
  plane on the team ground, ±10 mm differences): within 5e-5 on angles, scrub, trail, MR. Bump camber/steer
  agree to 1e-4 deg/m once suspkin uses MATLAB's CAD spin axis; with the Setup axis they differ by 0.0015 (front
  steer) and 0.003 deg/m (rear steer) — the static-toe input, not the solver.
- **Simscape = suspkin** on every kinematic gradient (bump camber, bump steer, spring ratio, ±2° roll steer and
  camber, recession, camber per toe): within 1e-4.
- **Simscape ≠ geometry** on caster (front 0.031°, rear 0.086°), KPI (rear 0.077°), scrub (0.15 / 0.31 mm),
  trail (0.12 / 0.40 mm) and hub offsets: Simscape reports the SAE 850219 estimate from its steer test, not the
  ball-joint line. Rebuilding that estimator on suspkin (wheel-centre height held, toe ±1° absolute) reproduces
  Simscape to 3e-5° and 3e-3 mm. On the template's own baseline car the estimator is 0.24° (caster) and 0.17°
  (KPI) off the ball-joint line; suspkin reproduces every kinematic metric of that baseline.
- Bump caster: Simscape's value is a difference of two estimates sampled at the nearest logged toe; the gap to
  the rebuild needs less than 0.003° of toe-sample error.

Problems in the team's material: front toe input differs between Simscape (−0.27°) and the MATLAB solver
(−0.493° from F02); the MATLAB "Independent" static camber/toe rows copy the input; Simscape caster/KPI/scrub/
trail are estimator values (and the template rebuilds sample toes as |toe − q| ± q); template labels for
recession and bump caster have the wrong sign; the K&C ground is one plane for both axles, the mean of
(wheel-centre height − loaded radius), 10.85 / 10.60 mm above the CAD tyre bottom (effective radii
224.35 / 224.55 mm; corrected after the phase-1 review); the inner front tie rod reaches toggle at rack −27.9 mm, inside the ±30 mm estimate;
the hardpoints give pro-Ackermann (85 % at 10 mm rack from straight-ahead) though F11's note says
"negative-Ackermann" arm; the stated damper travel limits wheel travel to −20.6 / +33.3 mm front and
−22.8 / +35.4 mm rear; R01's Source column says CAD for an estimate.

Headline ULM019 outputs (design): front KRC 29.0 mm, rear 58.8 mm; MR 1.066 (front) and 0.976 (rear) with
dMR/dz 1.41 and 2.40 1/m; roll steer ε_RS +0.050 (front) and +0.154 (rear) deg/deg; anti-squat 28.0 % (rear
hub motors, all drive at the rear); anti-dive 2.5 % front if the front took all the braking. Arc-length
continuation was not needed: both corners sweep ±40 mm in bump without a fold; the only fold is the steering
toggle above.

## 6. Assumptions stated in outputs

- Anti-geometry: brakes outboard, rear drive by hub motors (both reacted in the upright, so contact-point force
  lines), drive front share 0. The Setup sheet has no brake split, so anti-dive/rise are reported for the axle
  taking all the braking (`*_full_share_pct`) and as NaN until a split is given (`--brake-front-fraction`).
  The sheet's unsprung-mass note lists a hub motor in every corner: if the car is 4WD, set
  `AntiConfig.drive["front"] = "outboard"` and the drive share.
- Roll: suspension roll in a body-fixed rig; ground camber with rigid tyres (`ROLL_GROUND_PLACARD`).
- Ackermann from the straight-ahead position (static toe removed); the absolute variant is reported as well.

## 7. Remaining gaps

1. Arc-length continuation through folds (s06) — not needed for ULM019 in bump; the steering toggle is a real
   end of travel and is reported as TRAVEL_LIMIT.
2. ARB modelling (points are imported as extra points only) and ARB motion ratio / roll stiffness (s05).
3. Sensitivities of velocity-level outputs are available (bump steer, MR, swing-arm slope); of the KRC height
   and of acceleration-level outputs (dMR/dz, ε_BS2) are not. No tolerance stack-up / Monte Carlo yet.
4. Force-based RC, jacking, link loads (s03/s09); the credibility card generator (s11) — sweeps carry the
   placard codes C and D only.
5. Roll with a roll driver on non-symmetric axles (asymmetric cars), combined heave–roll–pitch body motion.
6. Ruff C901 still flags `validate_corner_dict`, `continuation`, `corner_oracle` (phase 1a); no mypy run.
7. CI on two platforms (s12) is not set up.
