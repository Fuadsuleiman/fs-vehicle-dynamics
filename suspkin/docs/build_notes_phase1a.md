# Build notes, phase 1a: phase 0 and the solver core

Branch `suspkin/phase1`. These notes are for the next builder, who will add the full output set, the
ULM019 spreadsheet import and the cross-checks. Section references (s01, s06, …) are to the team's
Suspension kinematics theory reference. Every number below comes from a test in `tests/` or from
`python scripts/verification_summary.py`.

## 1. Layout

```text
suspkin/
├── pyproject.toml, README.md, CHANGELOG.md, .gitignore
├── src/suspkin/
│   ├── status.py            Status enum (s12 + s06 codes)
│   ├── geometry/            skew, triple product, foot on axis, column-normalised cond; tripod.py: points3s, points2shp
│   ├── model/               frames.py (s01 transforms), hardpoints.py (YAML format + loader), corner.py (s06 corner)
│   ├── solver/              constraints.py, system.py, newton.py (Alg. N), continuation.py (Alg. C),
│   │                        velocity.py, paths.py, rank.py, oracle.py
│   └── outputs/wheel.py     minimal s02 outputs
├── data/reference/          blundell_4_10_front_left.yaml, illustrative_pushrod_corner.yaml (s06 corner)
├── docs/                    CONVENTIONS.md, hardpoint_format.md, theory_deviations.md, this file
├── scripts/verification_summary.py
└── tests/
    ├── conftest.py          fixtures, np.seterr(all="raise"), puts the reference checkers on sys.path
    ├── unit/                package tests
    └── reference/           theory YAMLs + reader scripts, copied unchanged apart from paths
```

`results/` is ignored. s12's `card/`, `sensitivity/`, `validation/` and the golden-file folders do not exist
yet.

## 2. Public API

Units: mm and rad inside the code; `WheelOutputs` reports mm and degrees. ISO 8855 axes, left-wheel
template. No solver routine raises on a solver failure. Each one returns a result carrying a `Status`. The
hardpoint loader is the user-facing boundary, so it raises `HardpointError` instead.

### 2.1 Hardpoints (`suspkin.model`)

| Function / class | Signature | Returns |
|---|---|---|
| `load_hardpoints` | `(path) -> HardpointFile` | Validated file. Raises `HardpointError(issues)`, where each `Issue(status, message)` |
| `load_hardpoints_dict` | `(doc: dict, source="<dict>") -> HardpointFile` | Same, from a parsed YAML dict. Use this when an importer builds the dict |
| `validate_corner_dict` | `(block, conventions) -> (list[Issue], CornerHardpoints \| None)` | Non-raising validation of one corner block |
| `HardpointFile` | `name, source, axle, conventions, corners: dict[id, CornerHardpoints], path` | |
| `CornerHardpoints` | `corner_id, side, mirrored, points: dict[str, (3,)], topology, loaded_radius, static_camber_deg, static_toe_deg, extra_points, warnings, name` | Points in the reference frame, mm, on the left template |
| `Topology` | `suspension, steering ('rack' \| 'fixed_toe_link'), rack_axis (unit), rod: RodSpec \| None, damper_on` | `RodSpec(kind='pushrod' \| 'pullrod', attach='lower_wishbone' \| 'upper_wishbone' \| 'upright')`. `damper_on` is 'rocker', a body name, or None |
| `model.frames.to_reference` | `(points, frame, units, origin_offset) -> dict` | r = s R (r_src − o_src). Frames: ISO8855, BLUNDELL_BOOK, SAE, CREO_ULM019. Units: mm, m, in, ft |

The format is specified in `docs/hardpoint_format.md`. Point keys are the s06 symbols: LF LR UF UR LBJ UBJ TRO
TRI WC SP CP PO PI RA1 RA2 RD DC. Points the format does not know go under `extra_points`, for example
anti-roll-bar points for the next builder.

### 2.2 Corner model (`suspkin.model.corner`)

| Function / method | Signature | Returns |
|---|---|---|
| `build_corner` | `(hp: CornerHardpoints, drivers: Sequence[str] \| None = None) -> CornerModel` | The default drivers are `("wheel_centre_z", "rack_travel")` with a rack and `("wheel_centre_z",)` with a fixed toe link. Raises `ValueError` only for a driver name that is unknown or does not fit the topology (a programming error) |
| `DRIVERS` | dict | `wheel_centre_z`, `contact_point_z` (locked CP), `lower_ball_joint_z`, `rack_travel`, `damper_length` |
| `driver_param(name)` | `-> "drv:<name>"` | The parameter that holds a driver's absolute target, in mm |
| `CornerModel.params` | `(overrides=None, **travel) -> dict` | Full parameter dict. Each driver target is its design value plus the travel, e.g. `params(wheel_centre_z=20, rack_travel=-5)`. `overrides` sets raw parameters such as `{"L:TRO-TRI": 340.0}` |
| `CornerModel.path` | `(**rates) -> LinearPath` | A straight path from design. `path(wheel_centre_z=1.0)` makes s the wheel-centre travel z_W in mm |
| `CornerModel.solve` | `(q_start=None, options=None, overrides=None, **travel) -> NewtonResult` | One Algorithm N solve, started from design or from `q_start` |
| `CornerModel.solve_by_continuation` | `(options=None, **travel) -> SweepPoint \| SweepResult` | Reaches the travel by Algorithm C along a straight line. Returns the final point, or the failed `SweepResult` |
| `CornerModel.sweep` | `(s_min, s_max, stops=(), path=None, options=None, **rates) -> SweepResult` | Two-sided Algorithm C sweep from s = 0 |
| `CornerModel.input_checks` | `() -> list[Issue]` | s06 checks 2, 4 and 5: design residual (INCONSISTENT_INPUT), rank (REDUNDANT_CONSTRAINTS), mobility equal to the number of drivers, basis cond (COLLINEAR_POINTS) |
| `CornerModel.mobility` | property | f = n − rank(Φ_q) of the kinematic rows |
| attributes | `hardpoints, system, q0, p0, drivers, design_driver_values, loaded_radius, spin_sign, basis_cond` | `spin_sign` makes the spin axis `a = spin_sign·(SP − WC)/|·|` point outboard |

The model, per s06:

- **Unknowns:** LBJ, UBJ, TRO, WC, CP, SP; then TRI and the scalar `rack` with a rack; PO and PI with a rod; RD
  and the scalar `s_d` with a damper.
- **Kinematic rows:**
  - plane + sphere for LBJ about LF–LR and UBJ about UF–UR;
  - the distances LBJ–UBJ, LBJ–TRO, UBJ–TRO;
  - Form B for WC, CP and SP;
  - the rack prismatic;
  - the distance TRO–TRI;
  - PO on its body (Form L about that arm's axis, or Form B on the upright);
  - the distance PO–PI;
  - plane + sphere for PI about RA1–RA2;
  - RD by Form L on the rocker (or on an arm, or Form B on the upright);
  - the mixed distance |RD − DC|² − s_d² = 0.
- **Drivers:** appended as rows.

The full s06 corner has n = 32 and m = 30, so f = 2. Blundell's corner (fixed toe link, strut on the upper
arm) has n = 22 and m = 21, so f = 1.

Parameter names, which an importer or a sweep may override:

- `L:<i>-<j>`: link lengths (mm), e.g. `L:TRO-TRI`, `L:PO-PI`, `L:LBJ-UBJ`;
- `h:<body>` and `R:<body>`: plane offset and radius of the revolutes, for `lower_wishbone`, `upper_wishbone`
  and `rocker`;
- `drv:<driver>`: the driver targets.

### 2.3 Solver (`suspkin.solver`)

| Function / class | Signature | Returns |
|---|---|---|
| `ConstraintSystem` | `(points, scalars, fixed, constraints, params, signature=[])` | `residual(q,p)`, `jacobian(q,p)` (analytic), `row_scale(p)` (D), `dphi_dp`, `d2phi_dp2`, `nu(q,p,dp)` = −Φ_p p′, `gamma(q,qd,p,dp,ddp)`, `length_errors`, `checksum`, `branch_signature(q)`, `impose_drivers`, `rank_kinematic`, `state(q)` / `velocity_state(qd)` accessors (`.pt(key)`, `.sc(key)`), `pack`, `unpack`, `all_points`, `index(key)`, `p(overrides)` |
| constraints | `Distance(i, j, length_param)`, `MixedDistance(i, j, scalar, s_ref)`, `PlaneSphere(point, A, e, h_param, r_param)`, `FormL(point, O, e, M, alpha)`, `FormB(point, i, j, k, alpha)`, `RackPrismatic(point, origin, e, scalar)`, `PointDriver(point, c, target_param)`, `ScalarDriver(scalar, target_param)`, `PointTarget(point, target_params, components)` | Each gives residual, Jacobian blocks, γ (constant-Hessian part), ∂Φ/∂p, ∂²Φ/∂p², row scale and length error. `FormL.coefficients` and `FormB.coefficients` compute α from the design geometry |
| `solve_position` | `(problem, q0, p, options: NewtonOptions = None) -> NewtonResult` | Algorithm N |
| `NewtonOptions` | `tol_r=1e-10, tol_x=1e-10, tol_g=1e-6, tol_check=1e-9, c1=1e-4, rho=0.5, n_trial=10, k_max=25, line_search=True, lm_fallback=True, jacobian_override=None` | s06 constants. `line_search=False, lm_fallback=False` gives plain Newton, used only for textbook iterate tables |
| `NewtonResult` | `q, status, iterations, residual_inf, step_inf, checksum, cond_scaled, sigma_min, pivot_ratio, history: list[IterRecord(k, residual_inf, step_inf, alpha, method, q)], flags, message` | Also `.ok`, `.step_ratios`, `.quadratic_ratios` |
| `GenericProblem` | `(fun, jac, n)` | For non-corner textbook systems |
| `continuation` | `(system, q0, path, s_end, s_start=0.0, stops=(), options=None) -> SweepResult` | Algorithm C in one direction |
| `sweep` | `(system, q0, path, s_min, s_max, stops=(), options=None) -> SweepResult` | Both directions from s = 0, merged in increasing s |
| `ContinuationOptions` | `h0=5, h_min=1e-3, h_max=10, grow_iters=2, shrink_iters=5, jump_floor=1.0, jump_factor=0.2, predictor_order=2, soft_kappa_factor=100, hard_kappa=1e8, stop_on_det_change=True, newton=NewtonOptions()` | Use `jump_floor` of about 0.05 for mechanisms in metres |
| `SweepResult` | `status, points: list[SweepPoint], s_reached, kappa0, message, last_attempt` | `.at(s)` returns the point at s; `.stops` returns the points on requested stops |
| `SweepPoint` | `s, q, qd (= dq/ds, exact), params, iterations, residual_inf, checksum, cond_scaled, det_sign, h, is_stop, warnings` | `warnings` carries SOFT_PLACARD / HARD_PLACARD |
| `LinearPath(base, direction)`, `FunctionPath(f, df=None, d2f=None)` | | Parameter paths p(s). `FunctionPath` differentiates by complex step when `f` accepts complex s |
| `velocity` | `(system, q, p, dp, fac=None) -> q′` | Solves Φ_q q′ = −Φ_p p′ |
| `acceleration` | `(system, q, qd, p, dp=None, ddp=None, fac=None) -> q″` | Solves Φ_q q″ = γ |
| `driver_derivatives` | `(system, q, p) -> {driver param: dq/d(target)}` | Exact d/dz of every coordinate, for each driver |
| `factorise` | `(system, q, p) -> Factorised` | One LU factorisation for many right-hand sides; `SINGULAR_JACOBIAN` on a zero pivot |
| `rank.numerical_rank(J, rtol=1e-9)`, `rank.redundant_rows(J)` | | SVD rank; pivoted QR of Jᵀ |
| `oracle.corner_oracle` | `(model, z_lbj, rack_travel=0.0) -> OracleResult(status, q, points)` | Closed-form s06 sequence, for a model built with the `lower_ball_joint_z` driver. `q` is in the model's layout |
| `geometry.points3s`, `geometry.points2shp` | `-> TripodResult(status, roots, discriminant)` | Both roots; `NO_SOLUTION` for a negative discriminant |

### 2.4 Outputs (`suspkin.outputs`)

`wheel_outputs(model, q, qd=None) -> WheelOutputs` returns:

- `wheel_centre`, `spin_axis` (outboard), `contact_point` (disc P), `contact_point_locked` (P_k = CP);
- `camber_deg` (3-D, s02), `toe_deg` (toe-in +), `steer_deg`, `caster_deg`, `kpi_deg`;
- `scrub_radius_mm`, `trail_mm` (at P), `scrub_radius_locked_mm`, `trail_locked_mm` (at P_k);
- `bump_wc_mm` (z_W), `bump_contact_mm` (z_P);
- half-track change at P, P_k and WC (`half_track_change_mm`, `_locked_mm`, `_wc_mm`);
- `wheel_recession_mm` (rearward +), `contact_locked_rise_mm`, `contact_locked_fore_aft_mm`, `damper_length_mm`;
- `status`.

With `qd`, it also fills `rates` per unit s and `omega`:

- `camber_per_mm`, `toe_per_mm` (deg/mm);
- `contact_point_velocity_x/y/z`, `half_track_rate`, `recession_rate`;
- `damper_length_rate`, `wheel_centre_z_per_mm`.

`rates_per_wheel_travel()` divides the rates by dz_W/ds, which is needed when the sweep is driven by something
other than z_W. The helpers are `camber`, `toe_left`, `contact_point_disc`, `projected_camber_change` and
`projected_toe_change` (Blundell's book definition), and `upright_twist`. Steering axis: L = LBJ, U = UBJ.
Normal: n = e_z. Every output is body-referenced only.

## 3. How drivers and topology are specified

- **Topology:** in the hardpoint file, `corners[].topology`:
  - `steering: {type: rack, axis: [...]}` or `{type: fixed_toe_link}`;
  - `rod: {type: pushrod|pullrod, attach: lower_wishbone|upper_wishbone|upright}` or `none` (a rod implies a
    rocker on RA1–RA2);
  - `damper: {attach: rocker|lower_wishbone|upper_wishbone|upright}` or `none`.

  The key is `attach` and not `on`, because YAML 1.1 reads `on` as `true`.
- **Drivers:** `build_corner(hp, drivers=(...))`. The number of drivers must equal the mobility, and
  `input_checks()` reports a mismatch. Driver targets are parameters `drv:<name>`. Travel is always relative
  to design: `model.params(wheel_centre_z=+20)`, `model.path(wheel_centre_z=1.0, rack_travel=0.2)` for a
  combined straight path, or any `ParameterPath`. A path may also move non-driver parameters (link lengths,
  revolute radii). That is the hook used by the manufactured-solution test, assembly by continuation and,
  later, adjustable links or tolerance stacks.
- **Blundell §4.10:** the book drives by strut length. The tests do the same with
  `build_corner(hp, drivers=("damper_length",))` and `path(damper_length=1.0)` over s = −100 … 0.

## 4. Tests and results

`pytest` from `suspkin/` gives **512 tests: 499 passed, 13 skipped, 0 failed** (run time about 6 s).

- `tests/reference/` (404 tests: 397 passed, 7 skipped). The skips come from the theory harness itself: 4
  cases have no reference computation and 3 are not computable from the YAML.
  - `testcases/test_cases.py`: 293 tests, part 1 + part 2 schema and recomputation.
  - `readers/tc1/test_part1.py`: 101 tests.
  - `test_reader_scripts.py`: 10 tests, the s06, blun2 and ober2 reader scripts run with key outputs checked.
- `tests/unit/` (108 tests: 102 passed, 6 skipped). The skips are the n/a core cases.

| File | Tests | What they check |
|---|---|---|
| `test_hardpoints.py` | 27 | Blundell and axle files load, origin shift, symmetric partner, right-corner mirroring, s01 Blundell-book transform (966.1, 743.9, 165.9) → (0, −743.9, 318.9), Creo frame and metres. Rejections: missing point, missing rocker point, NaN/inf/text values, wrong vector length, zero-length link and pivot axis, collinear wishbone/rocker/upright, missing frame/units/origin, missing conventions block, unknown frame/units, bad schema/topology, unknown point key. Extra points kept, alignment-mismatch warning, radius-or-CP rule, all problems reported together |
| `test_newton.py` | 9 | TC-HAU-02 (regular: OK in 5 iterations with the book's iterates and ‖Δq_k‖/‖Δq_{k−1}‖² → 1/√2; singular: ratio 0.5, NOT_CONVERGED + LINEAR_CONVERGENCE; no root: plain Newton reproduces the printed meander, Algorithm N returns NO_SOLUTION), TC-NIK-05 iterates, TC-HAU-03 residual history and velocity, Nocedal (11.30) steps, Powell (linear, flagged), singular start and NaN residual give a status, not an exception |
| `test_tripod.py` | 3 | TC-BLU-04 both roots; NO_SOLUTION and COLLINEAR statuses; Points2SHP |
| `test_mechanisms.py` | 6 | Point-coordinate textbook mechanisms through the library and Algorithms N/C: TC-HAU-04 right and wrong branch, TC-HAU-06 det J sign change → BRANCH_JUMP and lock-up → TRAVEL_LIMIT within 1e-5 s of t_lock with speed ratio 6.5325, TC-HAU-07 ranks, TC-NIK-02 four-bar over 40 steps with exact velocities and accelerations, TC-HAU-01 positions, velocities and accelerations |
| `test_corner.py` | 31 | s06 DOF 32/30/2 and Blundell 22/21/1. Five topology variants (pullrod on the upper arm, pushrod on the upright, damper on the lower arm with no rocker, no damper, fixed toe link) assemble and sweep ±20 mm. Cold +25 mm: OK in 6 iterations with the s06 residual history 25, 4.58, 0.379, 3.24e-3, 2.34e-7 and quadratic ratios 0.9e-2–1.4e-2. Predictor iterations ≤ 5, mean ≤ 4. Wrong Jacobian (5 % in two entries): the same q to 1e-9 mm but ≥ 2 more iterations and unbounded quadratic ratio. ACCURACY_LOST. Impossible link lengths give NO_SOLUTION/NOT_CONVERGED and never an exception. Assembly by continuation stops at reach with TRAVEL_LIMIT. Rocker over-centre TRAVEL_LIMIT at 39.9243 mm, then NO_SOLUTION at +41. Mirror root changes the signature; corrector jump → BRANCH_JUMP. Oracle vs Newton < 1e-9 mm (s06 corner over z_LBJ −40…+30, with rack ±, Blundell −60…+90); oracle NO_SOLUTION. Analytic Jacobian vs central differences at 3–4 poses per corner (≤ 1e-7 relative). γ vs FD. Φ_p vs FD. q′ vs central difference of solved positions (wheel z and rack). Redundant distance → rank 30 of 31, pivoted QR names it |
| `test_blundell.py` | 8 | TC-BLU-01 (`compare()` with the case tolerances; every coordinate within 0.001 mm of ADAMS except C_z at 0.0014 mm, see D1), Newton effort ≤ 4 iterations per 5 mm step, s02 output values at design and at strut −100, TC-BLU-03 curve, TC-BLU-02 velocities, s02 exact rates at design and at −100, rates against differences of the curve |
| `test_mms.py` | 4 | Manufactured motion of the full corner (upright rigid motion, rocker rotation, rack; wishbone h and R, pushrod and tie-rod lengths and driver targets vary with s): positions < 1e-9 mm at h = 5 and 2.5 over ±40 mm, velocities < 1e-9, camber and toe equal the analytic values to 1e-10° |
| `test_dixon_2d.py` | 1 | TC-DIX-09 as a 3-D corner (axes along x, planar toe link): local fit ε_BScd0, ε_BScd1, ε_BC1, ε_BC2 within the case tolerance |
| `test_core_suite_map.py` | 19 | Every s10a core case (+ TC-BLU-01..03) is either mapped to an existing test or n/a with a reason (6 skips: TC-NIK-07 body-coordinate KAP output; TC-DIX-11 rigid axle; TC-DIX-07 single-pivot arms; TC-DIX-02 steering output; TC-DIX-04, -05 roll centres) |

Headline numbers (`scripts/verification_summary.py`):

- **TC-BLU-01, strut −100 mm, 20 steps, 1–3 Newton iterations per step:**
  - max |position − ADAMS| = 0.00140 mm (C_z); every other coordinate ≤ 0.00042 mm;
  - toe change (book projected) +1.80209° (book +1.802); camber change −2.38214° (book −2.382);
  - 3-D s02 camber −2.38096°;
  - link checksum ≤ 1.6e-13 mm.
- **TC-BLU-02:** the relative velocity error against ADAMS is ≤ 1.5e-6 for V_C, V_D, V_G and V_P, and
  9.7e-5 for V_H (the ADAMS Hooke joint, see the TC-BLU-02 notes). Damper speed 1988.909 mm/s.
- **Oracle vs Newton:** 2.3e-13 mm.

## 5. Known gaps (for the next builder)

1. **Outputs.** Only the minimal set exists, all body-referenced with n = e_z. Not yet written:
   - ground-referenced variants;
   - spindle offset;
   - the bump camber and bump steer quadratic terms from q″ (q″ is available from `acceleration`);
   - roll camber and roll steer, roll centres, instant axis, anti-geometry;
   - steering ratio and Ackermann;
   - MR and MR², and wheel rate. The damper length and its rate are there; MR = −ds_d/dz_W.

   The extension point is `outputs/wheel.py`. Add fields computed from the same solved points and `qd`.
2. **Right wheel.** A right corner is mirrored onto the left template (`mirrored=True`), but no wrapper yet
   applies the s01 sign rule δ_R = −δ(mirrored left) or reports right-side quantities in the vehicle frame.
3. **Drivers not implemented:** the geometric contact-point driver (Dixon's bump, z_WC − R_L √(1 − u_z²)), the
   rocker-angle driver, anti-roll-bar coupling, and the unit-vector, universal and cylindrical constraint
   forms of the library.
4. **Folds.** Arc-length continuation through folds is not implemented (s06 "Arc-length continuation"). A
   fold ends a sweep with TRAVEL_LIMIT.
5. **Input checks.** s06 check 3 (points on an axis), check 7 (perturb each chassis point by 0.1 mm) and
   the INCONSISTENT_INPUT path for user-typed lengths, beyond the design residual, are not implemented.
6. **Not started:** hardpoint sensitivities (s07), golden files, the credibility card, CI, and modified
   Newton.
7. **ULM019.** There is no spreadsheet import yet. The format already has the `CREO_ULM019` frame (+Z forward,
   +Y up, +X left), `units: mm`, `origin_offset` (the Creo origin sits 217.9 mm below the front wheel centre,
   so the offset to the ground plane must be set), `rod.attach: upper_wishbone` and
   `steering: fixed_toe_link` for the rear (R10/R11). The import should build a dict and call
   `load_hardpoints_dict`.
8. **Blundell C_z.** The exact solution is 0.0014 mm from ADAMS at the strut mount (D1), so "every
   coordinate within 0.001 mm" holds for all coordinates but that one.
9. **Code health.** Ruff C901 still flags `validate_corner_dict` (16), `continuation` (14) and `corner_oracle`
   (13) against the limit of 12. There is no mypy run yet.
10. Deviations and reference corrections D1–D13 are in `docs/theory_deviations.md`.
