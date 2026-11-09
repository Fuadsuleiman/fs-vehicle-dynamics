# Build notes, forces: quasi-static loads for structural design

Branch `suspkin/forces`, from `main` at 53508e4 (phases 1–3 merged). Section references (s03, s05, s09, s12 …) are to
the team's Suspension kinematics theory reference. Every number below comes from a test in `tests/`, from
`python scripts/forces_gate_summary.py` (gate values) or from `python scripts/ulm019_loads_report.py` (which writes
`reports/ulm019_loads.md` and the FEA CSVs in `reports/ulm019_loads/`).

## 1. What was added

```text
src/suspkin/forces/
├── structure.py     the s09 structure at a pose, loads -> Q, min-norm multipliers, recovery, placards, CornerLoads
├── cases.py         vehicle data (Setup sheet), s05 weight transfer, LoadCase, deflected pose, run, envelope, CSV
└── rollcentre.py    scrub rate from link loads, FBRC (3 routes), jacking, Morse & Starkey, Gerrard closed forms
__main__.py          + `loads`
studies/ulm019_loads.yaml                        the ULM019 cases (every value an assumption)
data/reference/gerrard_matched_corner.yaml       T 1500, RCH 150, RCM 0.5, K_WR 20 N/mm (generated)
scripts/ulm019_loads_report.py, forces_gate_summary.py, make_gerrard_matched_corner.py
reports/ulm019_loads.md, reports/ulm019_loads/{front,rear}_loads.csv
tests/reference/blundell_4_10_adams_loads.yaml   Blundell Table 4.14 ADAMS column and the s09 values
docs/loads_format.md                             load-case file and loads CSV
```

Version 0.5.0. No new dependencies.

## 2. API

| Call | Returns / notes |
|---|---|
| `forces.corner_loads(model, q, load, *, side, reaction, arm_model, idealisation, cad, travel, kappa_design, bracket)` | `CornerLoads`. `q` a solved pose of the kinematic model; `load: PatchLoad` in the vehicle frame of `side`; never raises on a solver failure |
| `PatchLoad(force, moment, fx_brake, fx_drive, body_force, patch)` | tyre force and moment at the contact patch ('disc' point at the pose, or the 'locked' upright point CP); the brake / drive parts of Fx; a force on the upright at the wheel centre (unsprung inertia); `.scaled(k)`, `.mirrored()` |
| `TorqueReaction(brake, drive)` | 'outboard' (upright) or 'inboard' (chassis via driveshaft) |
| `CadFrame.from_file(hf)` | the hardpoint file's CAD frame: `.point(r)`, `.vector(f)` |
| `CornerLoads` | `status`, `message`, `members` (`MemberForce`: name, kind, body, ends, `axial_N` tension +, length), `joints` (`JointForce`: force on a body from another, vehicle and CAD), `pickups[idealisation]` (`PickupForce`: force on the chassis, position and force in both frames), `spring_force_compression_N`, `rack_force_N`, `rocker_pivot_N`, `equilibrium` {body: (force, moment) residual}, `cond`, `rank`, `placards`, `warnings`, `redundant_rows`; `.member(name)`, `.joint(name)`, `.pickup(point, idealisation)`, `.to_dict()` |
| `forces.build_structure(model, q, arm_model, bracket)`, `solve_multipliers(S, Q)`, `structure.upright_wrench`, `generalised_force` | the steps, for tests and for a GUI that wants the structure itself |
| `forces.cases.load_cases(path)` / `cases_from_dict(doc)` | `CaseFile`; `LoadCaseError` on a bad file |
| `cases.axle_from_file(hf)`, `vehicle_from(doc, axles)` | `Axle` (model, CAD frame, track, KRC, MR, wheel rate, roll stiffness, design κ); `Vehicle` with `sources` per value |
| `cases.tyre_loads(vehicle, case, corners)` | `CornerTyreLoad` per corner (s05 transfer, friction / wheel-lift placards) |
| `cases.deflected_pose(axle, load, side, static)` | (pose, iterations, status): spring force F_s0 + k(ℓ0 − ℓ) = locked-spring load |
| `cases.run_cases(axles, vehicle, cases, envelope, only_axles, idealisation, progress)` | `LoadsRun`: `results`, `failed`, `envelope` {tension, compression, pickup, joint}, `.to_dict()` |
| `cases.run_loads_file(corner_file, cases_file)` | the CLI back end: (run, meta) |
| `cases.loads_csv(run, envelope_rows, meta)`, `assumptions_table(run)` | FEA CSV text; (item, value, source) rows |
| `forces.rollcentre.wheel_force_state(model, pose, side)` | P, v_P, ω, MR, scrub rate from the velocity solve and from the link loads |
| `rollcentre.force_roll_centre(left, right, fy_left, fy_right, k_left, k_right, y_ref)` | `ForceRollCentre`: `h_link_loads`, `h_moment`, `h_dixon`, KRC, jacking per wheel / axle |
| `rollcentre.morse_starkey(model, HalfVehicle, a_y_g)` | `HalfVehicleState` (roll, CG rise, tyre loads, spring forces, FBRC, corner loads) |
| `rollcentre.gerrard_*` | eqs 5 (2mg), 12/13, 15, 17, 20 and the force ratio n |
| `python -m suspkin loads corner.yaml --cases cases.yaml --out loads.csv [--idealisation] [--envelope-rows] [--json]` | exit 0 all solved, 2 some pose or load solve failed (rows carry the status), 1 input error |

## 3. How it works

- **Structure** (s09). At the solved points of the kinematic model a separate point-coordinate system is built:
  nodes LBJ, UBJ, TRO (+ TRI and the rack scalar, PO, PI, RD); every wishbone leg, the tie rod or toe link, the
  push/pullrod and the spring/damper are distance rows (two-force members); the rocker is a tetrahedral truss on RA1,
  RA2; the upright is the rigid triangle LBJ–UBJ–TRO; a rod or damper end on an arm is braced to the two pickups
  and the ball joint (s09's strut mount C) or, with `bracket="plate"`, a Form B point on the arm triangle (D29); the
  spring length and the rack are locked (temporary constraints, s09). The system is square and 0-DOF; rows are
  scaled as in s06 so the scaled multiplier of a distance row is its axial force N = 2λL (tension +).
- **Loads.** The tyre wrench at P is mapped onto LBJ, UBJ, TRO by the Form B rigid-body relation (Q = C_Pᵀ f); a
  moment by exact couples. The spin-axis torque of the brake / drive part of Fx stays on the upright when reacted
  outboard and goes to the driveshaft when inboard; that of the free-rolling part goes to the wheel's inertia (D31).
- **Solve.** `numpy.linalg.lstsq` on Φ̃_qᵀλ̃ = Q (minimum norm, s09); rank, condition number, residual. A
  rank-deficient structure whose load is not carried returns SINGULAR_JACOBIAN; a redundant one (rank < rows)
  returns the minimum-norm loads with REDUNDANT_CONSTRAINTS, a `NonUniqueLoadsWarning` and the rows and mounts in
  the null space.
- **Recovery.** Joint force on the upright = sum of the arm members' (and plate rows') forces on the pin (s09
  "multi-point bodies"); pickup force = the members' force on the chassis point. The spherical + inline and equal
  splits move only the axial component along each mount pair (s09 step 6).
- **Self-check** after every solve: force and moment residual of the upright, both arms, the rocker and the whole
  corner from the recovered forces, relative to the applied load; above 1e-6 the status is ACCURACY_LOST (s12).
- **Placards** (s12): HARD above κ 1e8, SOFT above 100 × the design-pose κ, LARGE_LOAD above 20 × the applied load (tyre + body force, or moment / loaded radius),
  BRACKET_TRUSS when a bracket member carries > 3 × the rod load, FRICTION_LIMIT and WHEEL_LIFT from the cases.
- **Cases** (s05): rigid-body weight transfer, the s05 lateral split with the kinematic RCs and ½ k MR² T² roll
  stiffness per axle, wheel splits in proportion to vertical load, ideal braking without a bias, unsprung gravity
  and inertia at the wheel centre, aligning torque −t_p F_y. Each case at ride height or at its deflected pose,
  then at every envelope pose (D34).
- **FBRC** (s03/s09): three routes (D30); the Morse & Starkey iteration uses the 3-D link loads in place of the
  θ resolution and a stated tyre split (D32).

## 4. Tests and gate results

`pytest` from `suspkin/`: **763 passed, 10 skipped, 0 failed** (about 4 min; main had 719 passed, 10 skipped; the 44
new tests are in three files).

| File | Tests | What they check |
|---|---|---|
| `test_forces.py` | 23 | Blundell gate against ADAMS and TC-BLU-06; s09 truss split and member loads; lateral load, MR, jacking; virtual work over travel (3 corners); global equilibrium on random poses and wrenches, both sides (3 corners); zero load and linearity; left/right mirror; CAD frame; multipliers vs re-solved virtual displacements (3 corners); tie-rod, pushrod, damper and rack loads against the independent kinematic model; brake/drive torque reaction; redundant rigid arms (warning, rows, mounts, unique loads, axial-only difference); toggle approach; singular bracket; bad inputs; JSON |
| `test_forces_rollcentre.py` | 11 | scrub rate link loads = velocity; FBRC routes = KRC for a symmetric axle with any split; undefined FBRC; Badiru divergence with a_y; Morse & Starkey spring equilibrium and jack-up; TC-GER-01/03/04/06; the matched corner's geometry; eq 12 identity and eq 15 agreement; roll gain = 2mg eq 5 |
| `test_loadcases.py` | 10 | Setup-sheet vehicle values and sources; static and longitudinal balance, ideal braking; s05 lateral transfer with its overturning invariant; single-wheel impacts and friction placards; deflected pose; run, envelope and CSV; case-file and vehicle errors; CLI exit codes; committed FEA CSV current (regeneration check) |

Gate values (`scripts/forces_gate_summary.py`):

- **Blundell §4.10 static load case** (10 kN at P, strut locked), against the ADAMS column of Table 4.14 (spherical +
  inline split): F_A31 (645.173, 2006.948, 3412.360), F_B31 (−204.112, 3022.800, 3353.266), F_C37 (116.421, −349.263,
  −16919.843), F_D34 (−557.482, −4680.486, 10154.217), F_E21 (−557.482, −1453.911, 47.583), F_F21 (0, −2787.021,
  91.212), F_G24 (557.482, 4240.932, −138.794), F_H54 (0, 439.554, −15.423) N. Worst difference from the printed
  ADAMS values 0.043 N (F_C37z, ADAMS prints 6 significant figures); against TC-BLU-06 within 0.01 N. Strut
  16 923.847 N, force ratio 0.590882 = the velocity MR. The book's hand-column typos are not reproduced. The truss
  split matches s09 within 4.6e-4 N; rigid two-spherical arms: rank 24 of 26 rows, one warning, the four mounts
  named, ball-joint / toe-link / strut loads equal to the truss ones within 3.3e-11 N.
- **Virtual work**: F_s,c = F·v_P/MR against `motion_outputs` over bump −20 … +25 mm: worst 3.8e-15 relative
  (Blundell, ULM019 front and rear).
- **Equilibrium**: worst body residual 2.1e-14 of the applied load over 36 random poses, wrenches and sides.
- **Load–sensitivity consistency**: each multiplier against Qᵀ dq/dL_k from central differences of re-solved
  virtual displacements: worst 3.6e-10 of the largest member force; and the tie-rod, pushrod, damper and rack loads
  against the independent kinematic model (plane + sphere revolutes, Form B upright) to 1e-6.
- **FBRC**: Blundell 21.9271 mm by all three routes = KRC for any split (s09 21.93); ULM019 front |FBRC − KRC| 0.034,
  0.138, 0.315 mm at 0.5, 1.0, 1.5 g (0 at 0.01 g), growing with load transfer (Badiru).
- **Gerrard**: TC-GER-03 table, −1.238, 0.218 rad/g (2mg), 1014 N, 25.3 mm reproduced. Matched corner: link-load
  jacking 9.6 / 61.5 / 265.2 / 1362 N against eq 15's 10.1 / 63.4 / 253.4 / 1014 N at 0.1 / 0.25 / 0.5 / 1 g (eq 12
  with the model's own line elevations: exact); roll gain 0.222713 rad/g against eq 5 with 2mg and K_eff 0.222712
  (4mg: 0.445) (D33).

## 5. ULM019 (reports/ulm019_loads.md)

All on team estimates (380 kg, CG 250 mm, 45.3 % front, 19.5 kg unsprung) and assumed case magnitudes (1.6 g
cornering and braking, 1 g acceleration, 3 g bump, Blundell's pothole and kerb ratios, μ 1.7, 10 mm trail). Front:
lower front leg 8.82 kN tension, upper rear leg 6.50 kN tension, pushrod 4.06 kN compression, lower ball joint
6.67 kN, all from the pothole case; without the impacts the lower front leg 4.84 kN (braking) and the pushrod 3.04 kN
(3 g bump). Rear: upper rear leg 9.69 kN, lower front leg 8.93 kN, pushrod 5.54 kN (pothole); 4.45 / 4.01 kN without
the impacts. FBRC = KRC at design; at 1.6 g −0.4 mm (front) and −4.4 mm (rear) from the KRC, jack-up +0.7 / +2.0 mm.
Tie rod near the toggle: 278 N cornering / 1663 N braking at rack −20 mm, 6.6 kN braking at −27.8 mm, growing as
(Δrack)^−0.5.

## 6. API cleanups a GUI would need (not done here)

1. **One result protocol.** `CornerLoads`, `LoadsRun`, `ForceRollCentre` and `HalfVehicleState` have `to_dict()`,
   but phase 1–3 results do not all (`WheelOutputs`, `SweepTable`, `ClearanceResult`, `DesignResult` use their own
   CSV/markdown writers). A common `to_dict()` / `from_dict()` and a schema version on every result.
2. **Model handles.** Every entry point takes a `CornerModel` built from a `CornerHardpoints`, and the CAD frame lives
   on the `HardpointFile`. A GUI wants one `Car` object (both axles, vehicle block, CAD frame, cached design poses
   and κ) passed everywhere; `forces.cases.Axle` is a first step.
3. **Progress and cancel.** `run_cases` takes `progress(i, n, label)`; the sweeps, clearance, design and tolerance
   runs take none, and nothing can be cancelled. A shared callback that may return False to stop.
4. **Warnings.** Library warnings are strings in `warnings`/`placards` lists (and one Python warning class here).
   A structured `Placard(code, severity, message, where)` type across modules.
5. **Mutable dataclasses.** `WheelOutputs` and `CornerLoads` are mutable (status is set after construction). Frozen
   results with explicit constructors would make caching safe.
6. **Units at the boundary.** Internally mm/N/rad; outputs mix degrees and per-mm rates; a GUI needs a units table
   per field (the sweep tables have one, the force results carry units in their field names only).
7. **Private helpers used across modules.** `forces.structure.CadFrame.from_file` uses `model.hardpoints._check_conventions`;
   the design and clearance modules reach into each other similarly. A public `conventions()` accessor.

## 7. Gaps

1. **No compliance.** Rigid links and joints (s09 "Compliance and elastokinematics" not implemented: no bushes, no
   Knapczyk M1/M2 levels); loads near the bump stops and under large loads are where compliance matters (Blundell
   §4.7).
2. **Bracket idealisation.** The pushrod ends sit 5–9 mm out of the upper-wishbone plane; the truss bracket members
   carry up to 1.7 × the pushrod load and the upper-leg axial loads depend on that idealisation (BRACKET_TRUSS does
   not fire at 3 ×). For leg sizing an arm FEA with the ball-joint and pushrod loads applied is the better route.
3. **No bump stops, no ARB, rigid tyres.** The deflected pose ignores the damper travel limits; the ULM019 rear
   pothole load at its deflected pose does not assemble (TRAVEL_LIMIT: the travel needed is beyond the solvable
   range), so the impacts run at ride height plus the envelope poses.
4. **No tyre model.** Lateral split in proportion to load, no slip or camber thrust; Morse & Starkey without tyre
   data (D32); aligning torque by a fixed trail; the combined case exceeds μ at the rear (placard).
5. **Half vehicle per axle.** The FBRC/jacking iteration solves one axle at a time with its own roll stiffness; the
   whole-car roll coupling and the pitch/heave of the full car are not solved (s09 route 2 for the full vehicle and
   Haug §12.5 are not implemented: Haug's tyre stiffness is not published).
6. **Dynamic and fatigue loads** are out of scope (quasi-static only; impacts as Blundell's static ratios).
7. **Code health.** Ruff C901 flags `build_structure` (20), `_recover` (18), `vehicle_from` (14), `morse_starkey`
   (13); no mypy run.
8. Deviations D29–D34 are in `docs/theory_deviations.md`.
