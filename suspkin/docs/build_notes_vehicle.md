# Build notes, vehicle: full-vehicle kinematics and the GUI application layer

Branch `suspkin/vehicle`, from `origin/suspkin/forces` (61afae5, PR #2). Section references (s01 … s06) are to the
team's Suspension kinematics theory reference. Every number below comes from a test in `tests/`, from
`python scripts/vehicle_gate_summary.py` (gate values) or from `python scripts/ulm019_vehicle_report.py` (which
writes `reports/ulm019_vehicle.md`). Version 0.6.0. No new dependencies.

## 1. What was added

```text
src/suspkin/
├── solver/constraints.py   + GroundContact: the s06 geometric contact-point driver on a ground of any attitude (D37)
├── solver/system.py        γ from a constraint's gamma_full when its row has Φ_qp ≠ 0
├── model/corner.py         + driver "ground_contact" (parameters gnd:nx, gnd:ny, gnd:nz, gnd:R, drv:ground_contact)
├── vehicle/
│   ├── model.py            VehicleModel, build_vehicle, vehicle_from_xlsx, VehicleMotion, RigidTyre, LinearTyre
│   ├── solve.py            solve_motion, motion_sweep (N-D continuation), CornerSolution, VehiclePose, MotionGrid
│   ├── outputs.py          corner_outputs, axle_outputs, vehicle_outputs, pose_channels, roll_centre_migration
│   ├── static.py           roll_stiffness (s05 split, roll gradient, forces-branch vehicle parameters)
│   └── closedform.py       Dixon §8.7–8.11 and Gerrard eqs 6–11 oracles (tests only)
├── app/
│   ├── channels.py         channel registry, lookup, channels_markdown (docs/CHANNELS.md)
│   ├── project.py          suspkin.project/1: Project, load_project, new_project, validate_project, MIGRATIONS
│   ├── results.py          RunResult and the six subclasses, JSON encode/decode, inputs_hash, CancelToken
│   ├── runs.py             run_sweep, run_vehicle_motion, run_loads, run_design, run_tolerance, run_clearance
│   └── store.py            ResultsStore, compare, Comparison
├── sweeps.py, clearance/check.py, tolerance.py   + optional progress hooks
└── __main__.py             + python -m suspkin project new | run | list | compare
data/reference/blundell_appA_{front,rear}.yaml   Blundell & Harty App. A swing-arm vehicle (generated)
scripts/make_blundell_appA_vehicle.py, ulm019_vehicle_report.py, vehicle_gate_summary.py, generate_channels_doc.py
tests/reference/blundell_appA.yaml               App. A Tables A.16/A.17 values and the B.8/B.9 expectations
reports/ulm019_vehicle.md, docs/CHANNELS.md
tests/unit/test_vehicle.py (20 tests), tests/unit/test_app.py (17 tests)
```

## 2. Vehicle API (`suspkin.vehicle`)

| Call | Returns / notes |
|---|---|
| `build_vehicle(front, rear, offsets=None, c_factor=None, ref_point=None, tyre=None, ground_fit=True)` | `VehicleModel`. Files (path, dict, `HardpointFile`) with the left corner (right mirrored) or both corners (asymmetric car). The rear file enters the front file's frame through the CAD frames (`axle_offset`; ULM019 +0.25 mm in z) unless `offsets={'rear': (dx, 0, dz)}`. Raises `VehicleError` / `HardpointError` at the boundary |
| `vehicle_from_xlsx(path)` | the same through `suspkin.io.import_xlsx` (no files written) |
| `VehicleModel` | `corners` {FL, FR, RL, RR: `VehicleCorner`(model, side, mirrored)}, `n0`/`d0` design ground, `levels`, `ref_point`, `c_factor`, `tyre`, `vehicle_data`; `wheelbase_mm`, `track_mm(axle, at='contact'|'wc')`, `design_contact(name)`, `ground_plane(motion)` → (n_B, d_B), `corner_params(name, motion)`, `summary()` |
| `VehicleMotion(heave_mm, roll_deg, pitch_deg, rack_mm)` | heave + body up (wheels rebound), roll + right side down, pitch + nose down, rack + toward +y (s01) |
| `solve_motion(vm, motion, start=None, options=None, transmission=None, only=None)` | `VehiclePose`: `corners[name]` → `CornerSolution` (q, p, status, `qd_motion[v]` exact dq/dv for heave/roll/pitch/rack, `pose`: an `outputs.pose.Pose` with the driver columns), `status` (worst corner), `placards` (continuation κ placards, failures, transmission-angle placards per corner). Never raises on a solver failure |
| `motion_sweep(vm, axes, base=None, options=None, transmission=None, progress=None)` | `MotionGrid` over any of heave/roll/pitch/rack; breadth-first continuation from the grid point nearest the design; `poses[idx]`, `axes`, `shape`, `motion_at(idx)` |
| `corner_outputs(vp, name, gradients=True)` | dict: every `WHEEL_KEYS` channel in the body frame and with a `ground_` prefix, wheel centre, contact point, bump, half-track, recession, rolling radius, tyre deflection, damper length, MR, transmission angles, and `<out>_per_<var>` gradients |
| `axle_outputs(vp, axle, anti=None, straight=None)` | KRC (body and ground), IRCs, Gerrard CRC (eqs 10–11), tracks, suspension roll φ_S and dφ_S/dφ, roll steer / roll camber per φ and per φ_S, anti %, SVICs; for a rack axle δ_L, δ_R from straight ahead at the same body motion, Ackermann %, steer-axis track, steering-wheel angle, steering ratio |
| `vehicle_outputs(vp, cg_x_mm=None)` | wheelbase per side and change, pitch centre per side, roll axis angle and height / y at the CG x |
| `pose_channels(vp, anti=None)` | all of the above as one dict (`FL.camber_deg`, `front.krc_z_mm`, `roll_axis_angle_deg`) |
| `roll_centre_migration(vm, motion, axle, dphi_deg)` | dY_K/dφ, dZ_K/dφ (body and ground) by central differences of re-solved poses |
| `vehicle.static.roll_stiffness(vm, cases_vehicle, spring_rates)` | `RollStiffness`: ½ k MR² T² per axle, the velocity form Σ k(∂x/∂φ)², the force term Σ F ∂²x/∂φ², the split, h₂, roll gradient, margin, sources |
| `RigidTyre()`, `LinearTyre(k_t, load_change)` | rolling radius R_L, or R_L − ΔF_z/k_t for a stated load change (extension point) |
| `build_corner(hp, ("ground_contact", "rack_travel"))` | a single corner driven by the contact on a ground plane: travel `ground_contact=+h` raises the plane by h (contact-point bump) |

### How it works

- **Contact driver** (s06, D37). Φ = n·C − R √(1 − (n·a)²) − d: the lowest point along n of the rigid disc of
  radius R lies on the plane n·r = d. With n = e_z it is s06's z_WC − R_L √(1 − u_z²) − z* (dz_WC/dz_contact =
  0.999158 at +20 mm on the illustrative corner, as s06). The row couples q and p, so its γ is complete (complex step
  of the analytic gradient) and verified against second differences including a tilted ground (rel 1e-6).
- **Body motion.** The ground plane seen from the body is n_B = Rᵀn0, d_B = d0 − n0·c − z n0_z + n_B·c, R =
  R_y(θ)R_x(φ) about the reference point c (default: design ground, centreline, mid-wheelbase). Each corner gets its
  template normal (M n for a right corner), its plane offset plus its ground level, its rolling radius and the rack
  (+s left template, −s right template). The four corners are independent systems that share parameters (no ARB).
- **Continuation.** Each corner follows the straight motion line by Algorithm C with s measured in equivalent wheel
  travel (max of |Δz|, |Δφ|·W, |Δθ|·X, |Δs| in mm), so h0 = 2 mm, h_max = 5 mm mean the same everywhere. A grid is
  covered breadth first from the point nearest the design; a point is reached from its parent, so a failure (the
  inner tie-rod toggle at rack −27.9 mm) stays local and is reported with its status.
- **Derivatives.** q′_v = −Φ_q⁻¹ Φ_p ∂p/∂v with ∂p/∂v by complex step; output gradients by central differences
  along that tangent (exact up to O(ε²), ε = 1e-4; the body camber and toe gradients equal the closed-form s02 rates to
  rel 1e-7, test). FVICs and SVICs use the corner's rack-fixed bump column (the 1-DOF motion relative to the body).
- **Frames.** Body outputs use e_z; ground outputs use n_B. Right corners keep physical signs (`for_side`). The
  KRC is in the body transverse plane; its ground-frame position is the body point mapped by the pose (Dixon eq
  8.12.1 without the small-angle form) and its height is n_B·K − d_B.

## 3. Application layer (`suspkin.app`) and GUI integration guide

### 3.1 Objects

| Object | What it is |
|---|---|
| `Project` (`load_project(path)`, `new_project(folder, name, front, rear, sections, vehicle)`) | the project file `suspkin.project/1`: `corners` {front, rear}, `vehicle` overrides (mass_kg, cg_height_mm, front_weight_fraction, unsprung masses, mu, c_factor_mm_per_rev, ref_point_mm, spring_rate_front/rear, …), named `load_cases`, `design_problems`, `tolerance_specs` {file, axle}, `clearance_envelopes`, `results_dir`. Paths relative to the project file. `schema_version` 1; `MIGRATIONS[v]` upgrades v → v + 1 (v0 had `hardpoints`); `ProjectError.issues` lists every problem |
| Requests | `SweepRequest(axle, bump, steer)`, `VehicleMotionRequest(axes, base, gradients, roll_stiffness, load_cases, channels)`, `LoadsRequest(cases, axles, idealisation, envelope)`, `DesignRequest(problem, multistart, seed, method)`, `ToleranceRequest(spec, mc)`, `ClearanceRequest(axle, envelope, bump, steer)`; all frozen dataclasses with a `label` |
| `run_*(project, request, progress=None, cancel=None)` | returns `SweepRunResult`, `VehicleMotionResult`, `LoadsResult`, `DesignRunResult`, `ToleranceResult`, `ClearanceRunResult` (all `RunResult`) |
| `RunResult` | `inputs` (request, project fingerprint, every input file with its SHA-256), `inputs_hash`, `outputs` {channel: ndarray}, `dims` {channel: dimension names}, `axes` {dimension: coordinates}, `labels` {categorical dimension: names}, `status` (per point, flattened C order), `overall_status` (OK, PARTIAL, FAILED, CANCELLED, INPUT_ERROR), `message`, `placards` (per point), `timings` (s), `version`, `created`, `run_id`, `label`, `meta`; `to_dict()` / `from_dict()` / `to_json()` / `from_json()` / `equals()` |
| `CancelToken` | `cancel()` from the GUI thread; the run stops at its next progress report with CANCELLED |
| `ResultsStore(project)` | `save(result)` → `<results_dir>/<created>_<kind>_<run_id>.json`; `list(kind=None)` → `RunSummary`; `load(run_id or prefix)`; `compare(a, b)` |
| `compare(a, b)` | `Comparison`: per channel max |Δ|, RMS Δ, max relative Δ, changed entries, NaN-pattern changes, shape changes; channels only in one run; status changes; input changes (request fields and file hashes); `changed(tol)`, `to_markdown()`, `to_dict()` |
| `REGISTRY`, `lookup(key)`, `unregistered(keys)` | `Channel(name, unit, frame, scope, sign, description, source)` for every channel; `lookup` strips `FL.`/`front.` prefixes and resolves `member.*.axial_N`-style patterns |

### 3.2 Building a front end on it

1. **Open a car**: `proj = load_project("car/project.yaml")`. Show `ProjectError.issues` in a dialog if it fails;
   every issue is a sentence naming the key. A new car is `new_project(...)` (or `python -m suspkin project new`).
2. **Run in a worker thread**: `res = run_vehicle_motion(proj, VehicleMotionRequest({"roll": [0, 1, 2, 3], "rack":
   [-10, 0, 10]}), progress=cb, cancel=token)`. `cb(fraction, message)` is called from the worker thread with a
   monotone fraction 0 … 1: marshal it to the UI thread. The run never prints and never raises on a solver failure
   or a bad input file; check `res.overall_status` and show `res.message`.
3. **Plot**: an output `res.outputs[name]` has dimensions `res.dims[name]`; each dimension is either a numeric axis
   (`res.axes[d]`, e.g. roll in deg) or a categorical one (`res.labels[d]`, e.g. load cases). Label the axis and
   the legend from `lookup(name)`: unit, frame, "positive means" and description. Scalars have dims `[]`.
4. **Statuses and placards**: `res.status[i]` and `res.placards[i]` belong to grid point i in C order over the
   dims of the grid (vehicle: the request axes; sweep and loads: rows; clearance: rack × bump). Grey out non-OK
   points (their outputs are NaN) and show the placard text (s11 codes: C = outside the stated travel, D = solver
   warnings, condition-number and transmission-angle placards).
5. **Keep runs**: `ResultsStore(proj).save(res)`; list with `.list()`; reload with `.load(run_id)`. Equal
   `inputs_hash` means the same request on the same file contents (paths may differ); use it to offer "already
   computed".
6. **Before/after a design change**: run, save, change a hardpoint file (or point the project at the optimised
   YAML written by a design run), run again, then `compare(before, after)` and show `changed(tol)` sorted by
   `max_abs_diff`, plus `input_changes` to say what changed.
7. **Units and signs** are those of s01 everywhere (docs/CHANNELS.md); never convert in the GUI except for display
   preferences.
8. **Schema evolution**: when the project file format changes, bump `SCHEMA_VERSION`, add `MIGRATIONS[old]`, and
   keep reading old files; run records carry `schema: suspkin.run/1` and the suspkin `version`.

### 3.3 CLI

`python -m suspkin project new DIR --front F --rear R [--cases NAME=PATH] [--design NAME=PATH] [--envelope NAME=PATH]
[--tolerance NAME=PATH:AXLE]`; `project run PROJECT KIND [--request req.yaml] [--set key=value] [--label L]` (exit 0
OK, 2 partial / failed / cancelled, 1 input error; the record is saved either way); `project list PROJECT`;
`project compare PROJECT RUN_A RUN_B [--out diff.md] [--tol T]`.

## 4. Tests and gate results

`pytest` from `suspkin/`: **852 passed, 10 skipped, 0 failed** (about 4 min) (forces branch: 815 passed, 10 skipped). New: `test_vehicle.py` (20) and
`test_app.py` (17).

| Test | What it checks (reference) |
|---|---|
| `test_ground_contact_driver_s06_values` | s06: dz_WC/dz_contact = 0.999158 at +20 mm; Jacobian row and γ (tilted ground, mixed terms) against differences |
| `test_zero_motion_is_the_static_design` | q equal to design (2.8e-14 mm), design outputs; rear offset 0.25 mm (F03/R03); design-ground pitch from the 0.25 mm and D30's contact heights |
| `test_pure_symmetric_heave_reproduces_the_single_corner_sweep` | heave −15 mm: every corner output equals `suspkin.sweep` at the same z_W (worst 3.6e-12) |
| `test_body_gradients_equal_the_exact_rates` | tangent-difference gradients = s02 exact rates (rel 1e-7) |
| `test_small_roll_matches_the_phase_1b_axle_roll_function` | roll steer and roll camber per φ_S equal `roll_state` (0.05033064 / 0.15449182, to 2e-8); KRC equal; s02 ground relation ∓1 |
| `test_rolled_krc_matches_dixon` (ULM019, Gerrard-matched) | Dixon eqs 8.8.2–8.8.3 identity (1.3e-13 mm); dB/dφ = ε_B1,Roll − ½Tε0 (rel 8.3e-4 ULM019, 4.6e-6 matched; without the scrub term 2 % and 8 % off, D39); H0 = ½Tε0 |
| `test_dixon_closed_forms_reproduce_tc_dix_05` | part1 TC-DIX-05 (ex1, ex2, corrected 4.075 and −7.350) |
| `test_gerrard_crc_eqs_10_11_on_the_matched_model` | eqs 10–11 = KRC at 0.5–4° (5.7e-14 mm); RCM = d(IRCH)/db = 0.49999 (D41); CRC y at 1° within 0.18 % of eq 8; part2 TC-GER-02 |
| `test_blundell_appendix_a_vehicle_and_roll_centre_regression` | wheelbase 2765.90, tracks 1487.80 / 1450.00 (notes B.8); FVIC at the Table A.16 pivots; TC-BLU-08 implied ground −153.63 / −152.31 mm (expected −153.6 / −152.3 ± 0.2), RC 181.03 / 199.71 mm above it |
| `test_mirror_symmetry_roll_left_equals_minus_roll_right` | FL(+φ) = FR(−φ) for every physical output, steer and y flip, gradients odd; KRC y odd, z even |
| `test_pitch_centre_and_anti_agree_with_the_corner_outputs` | anti % = phase-1b sweep anti columns (1e-9); pitch centre = intersection rebuilt from the anti % alone |
| `test_full_axle_ackermann_equals_phase_1b_at_zero_roll` | = `steer_state` on the same poses (85.08419 %); wheel centres held 85.07826 % (steer jacking, < 0.5); cot law re-derived |
| `test_multi_dimensional_grid_statuses_and_transmission_placards` | roll × rack 3 × 4 grid: rack −29 → FL TRAVEL_LIMIT, rest OK; transmission placard at −26 mm; progress calls |
| `test_linear_tyre_extension_point`, `test_asymmetric_car_and_explicit_right_corner`, `test_pose_channels_and_roll_axis`, `test_roll_stiffness_split_and_roll_gradient`, `test_vehicle_from_the_workbook_equals_the_yaml_build`, `test_ulm019_vehicle_report_is_current` | as named (the last is a regeneration check) |
| `test_app.py` | project validation (every issue listed), JSON project, v0 → v1 migration; every run kind runs and round-trips through strict JSON (arrays, dtypes, shapes); vehicle result layout; inputs hash stable under labels and folder moves, changed by a request or file change; progress monotone 0 → 1; cancellation after 3 reports and before start; bad inputs → INPUT_ERROR; store save/list/load and before/after compare (F11 moved 2 mm: front channels change, rear do not); registry covers every emitted output, the sweep table, the sensitivity outputs, every vehicle channel and the roll-stiffness fields; CHANNELS.md current; CLI new/run/list/compare and exit codes |

The registry coverage test fails when any run emits a key that `lookup` cannot resolve, so a new output needs a
registry line (and `python scripts/generate_channels_doc.py`).

## 5. ULM019 headlines (reports/ulm019_vehicle.md)

- KRC front 28.99 mm, rear 59.02 mm (body frame; 58.77 above the rear tyre bottom). In roll both move to +y, the
  inside of a left turn (Dixon: ε_BScd1 < −2/T on both axles), and drop: at 3° front (81.2, 25.0) mm, rear
  (378.2, 14.0) mm; lateral migration 28.6 → 24.1 mm/° front and 128 → 122 mm/° rear (near-parallel rear lines).
- Roll steer +0.0509 / +0.1558 °/° of body roll (+0.0503 / +0.1545 per φ_S, as phase 1b): roll oversteer at the
  front, understeer at the rear; ground camber of the outer wheel +0.875 / +0.760 °/° (12.5 / 24.0 % recovered).
- Ackermann 85.1 % at ±10 mm rack level; in a left turn with 3° roll 88.5 %; 97.6 % at ±20 mm.
- Pitch centre 1428 mm behind the front axle, 5.8 mm high; anti-dive 2.5 %, anti-rise 28.0 %, anti-squat 28.0 %
  (full share; CG 250 mm team estimate).
- Roll stiffness 889 / 680 N·m/° (springs only): 56.7 % front; roll gradient 0.40 °/g with the team-estimate
  302 kg sprung mass and CG (h₂ 208 mm).

## 6. Gaps

1. **No ARB, no compliance, rigid tyres.** The linear tyre takes a stated load change; vertical equilibrium with the
   springs (sprung-mass heave/roll under load, Haug §12.5) is not solved, so a motion is imposed, not found.
2. **Flat ground only**: no road profile, no per-wheel ground heights beyond the design levels; no yaw (irrelevant
   on flat ground) and no rear steer.
3. **Roll-centre migration** is by central differences of re-solved poses (the exact derivative needs q″ of the
   corners along the motion, available but not wired); the 2-D KRC uses the body transverse plane at the mean contact
   x, not the 3-D screw-axis construction (s03 adopts the projected-velocity point).
4. **Force-based RC of the full car** (whole-car roll coupling) is still the half-vehicle of the forces branch.
5. **Run API**: design cancellation is checked only before and after the optimisation (no hook inside SciPy);
   runs are single-threaded; results are plain JSON (large grids with every gradient channel make large files: an
   NPZ/HDF5 sidecar for the arrays would be the next step); `compare` matches channels by name and needs equal
   shapes for an element-wise diff.
6. **Project file** holds the vehicle overrides used by loads and roll stiffness; the design problems and tolerance
   specs keep their own hardpoint paths (a design problem is not re-pointed at the project's corner files).
7. **Code health**: ruff C901 flags `validate_project` (26) and `run_vehicle_motion` (14), as in the earlier phases;
   no mypy run.
8. Deviations D37–D41 are in `docs/theory_deviations.md`.
