# Review: suspkin/vehicle (full-vehicle kinematics and the application layer)

Independent review of branch `suspkin/vehicle` at 917ef8c (built on `suspkin/forces`). I did not write this
code, and I treated every claim as unproven until I checked it. I read BUILD.md, s01–s05,
docs/build_notes_vehicle.md and deviations D37–D41 in full.

The headline numbers were recomputed by a standalone script that does not import suspkin. It has its own rigid-upright
kinematics (5 link lengths plus the disc contact on a plane), its own twist null space, FVIC and SVIC, and its own
homogeneous line intersection. All fixes have a regression test in `tests/unit/test_review_vehicle.py`, or a
corrected test in `test_vehicle.py`. Each of those tests failed on 917ef8c and passes after its fix.

## 1. The two headline numbers

### 1.1 ULM019 rear roll-centre migration: **physically right; no sign, frame or definition error**

**Sign of +lateral.** By s01, +y is to the left, and roll + puts the right side down, as in a left turn. +y is therefore the
inside of the turn. In my model the body-frame ground normal is n_B = R_x(φ)ᵀe_z = (0, sin φ, cos φ). The left wheel
rebounds and the right wheel bumps, and the report's bump values (FL −31.5 mm, FR +31.6 mm at 3°) agree with that.

**Independent instant centres at design** (ISO body frame, front file's ground, mm):

| | contact (y, z) | FVIC (y, z) | front-view swing arm \|Y_C − Y_E\| | tan θ_SA | ½T tan θ_SA | ε1 = dtanθ_SA/dz_P | −2/T |
|---|---|---|---|---|---|---|---|
| front | (604.68, 0.0003) | (−4248.8, 232.6) | 4853.5 | 0.04793 | 28.98 | −1.872 /m | −1.654 /m |
| rear | (577.57, 0.2505) | (−1823.3, 244.5) | 2400.9 | 0.10174 | 58.76 (KRC z 59.01) | −3.991 /m | −1.731 /m |

**KRC of the rolled car.** Each corner is solved with its contact on the rolled plane, and the right corner is the left
template at −φ, mirrored.

| roll | front KRC (y, z) independent | report | rear KRC (y, z) independent | report |
|---|---|---|---|---|
| 1° | (28.42, 28.51) | (28.38, 28.51) | (128.05, 53.95) | (128.04, 53.96) |
| 3° | (81.31, 24.99) | (81.17, 25.00) | (378.28, 14.03) | (378.24, 14.04) |

The ≤ 0.14 mm differences come from the report's fitted design ground, which is pitched 0.0093° with its rotation
point 0.125 mm high. With `ground_fit=False` the tool gives (81.305, 24.988) and (378.283, 14.029), which equal my
values to 0.01 mm.

**Why the rear moves 378 mm.** At 3° the outer (right) rear FVIC has dropped from z = 245 to z = −6 mm
(y = +1514). The outer swing-arm line is then almost flat. The inner FVIC has risen to (−2089, 570), so the inner
line slopes at about 0.21. The flat outer line therefore meets the inner line far toward the inside wheel. The physical
cause is that a swing centre 2.4 m from the wheel moves about 8 mm per mm of bump, because both arms rotate and the
intersection is far away.

Dixon's ε_B1,Roll = −½T(1 + ½Tε1)/ε0 gives +128.6 mm/° for the rear. Adding D39's scrub term −½Tε0 gives
+127.6 mm/°, against the tool's 128.29 mm/°. The front gives 28.9 mm/° against 28.55. The rear ratio is
(1 + ½Tε1)/ε0 = −12.83, against −2.76 at the front.

**Finding #5.** The report said that the migration is large "because the swing-arm lines are close to parallel". The
rear lines are actually the *less* parallel pair: sin 0.20 at the rear against 0.10 at the front. The rear migrates 4.5×
faster because its ε1 is 2.3× the no-migration value −2/T, while the front's ε1 is close to it. I corrected the report
text and left the numbers unchanged.

### 1.2 Anti-dive 2.5 %, anti-squat 28 %, pitch centre: **correct for the stated assumptions**

**Reference points (s03 table).** ULM019 has outboard brakes front and rear (calipers on the uprights), so braking uses the
contact point and θ_g. The rear has hub motors, so drive torque is reacted on the upright, and driving also uses the
contact point and θ_g. `AntiConfig` defaults to brakes outboard/outboard and drive none/outboard, and
`studies/ulm019_loads.yaml` says the same. Both rear columns therefore use the same tan θ_g, which is why anti-rise
(full share) equals anti-squat.

**Independent side-view instant centres** (x forward, z up). The slope uses s_a = +1 at the front and −1 at the rear.

| | SVIC (x, z) | side-view arm length from the wheel centre \|X_C − X_E\| | tan θ_g (contact) | tan θ_c (wheel centre) | 100·tanθ_g·L/H |
|---|---|---|---|---|---|
| front | (4.88e6, −19856): at infinity, equivalent to a line rising rearward | 4.9e6 mm (side-view arms parallel) | 0.004068 | 0.00348 | **2.52 %** |
| rear | (822.1, 107.6): 2373 mm ahead of the rear contact | 2373.1 mm | 0.04524 | −0.0523 | **28.04 %** |

These use H = 250 mm and L = 1549.8 mm. By hand for the rear: (107.6 − 0.25)/(822.1 + 1550.99) = 0.04524.

**"Full share"** means the axle takes all of the force: p = 1 for anti-dive and 1 − p = 1 for anti-rise. For
anti-squat, t = 0, so all drive is at the rear. That is true for ULM019, because `drive_front_fraction: 0.0`, so the
anti-squat number is the real value. The report also gives ideal braking, p = 0.453 + H/L = 0.614 (an assumption):
2.52 × 0.614 = 1.55 % anti-dive and 28.04 × 0.386 = 10.8 % anti-rise. Both reproduce.

**Pitch centre.** The front line is z = 0.004068(−1.236 − x) and the rear line is z = 0.2505 + 0.04524(x + 1550.99).
They intersect at x = −1428.2 mm and z = 5.81 mm, which matches the report's (−1428.2, 5.8). D40 defines the vehicle
pitch centre as the intersection of the two contact-point lines. That matches the force lines used for these layouts,
so the number is consistent with the instant centres.

One caveat (Low #11): in the ±1° pitch rows the anti % is taken in the body frame. It is not Blundell's "notional
pitched geometry", and the column does not say so.

## 2. Findings

Severity: High = wrong result or data loss; Medium = a stated guarantee broken, or a misleading report statement;
Low = robustness, test strength or labelling; Info = verified, no action.

| # | Severity | File:line (after fixes) | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 1 | Medium | src/suspkin/app/project.py:193, src/suspkin/app/store.py:173 | `results_dir` accepted an absolute path or `../x`, so run records were written outside the project folder. Record file names were built from a loaded record's `run_id` / `kind` / `created` without sanitising | `results_dir: ../outside_up` and an absolute path both wrote records outside the project (CLI probe); `RunResult(run_id="../../escaped")` was saved two levels up | Fixed 348a753; tests `test_results_dir_must_stay_inside_the_project_folder`, `test_store_never_writes_a_record_outside_its_folder` |
| 2 | Medium | src/suspkin/__main__.py:444, project.py `migrate`, store.py `list` | The CLI crashed with TypeError tracebacks on `--set axes=1`, `--set base=3`, a `--request` file that is a list or a number, and `schema_version: null`. A record without `run_id` made `project list` raise KeyError | 5 crashes reproduced | Fixed c2efa01; test `test_cli_never_raises_on_bad_values` |
| 3 | Low | src/suspkin/app/results.py:143 | The inputs hash depended on the number form: `[0, 1]` and `[0.0, 1.0]`, or `-0.0` and `0.0`, gave different hashes, so the GUI "already computed" check missed equal requests. Dict order and float repr were already stable | direct hash comparison | Fixed 77e81bc; test `test_inputs_hash_ignores_int_float_and_signed_zero_forms` |
| 4 | Low | tests/unit/test_vehicle.py:358 | `test_full_axle_ackermann…` asserted `x + t == x − d + d + t`, a tautology that cannot fail | inspection | Fixed 31bfe87: now checks δ from straight ahead = steer_state δ − static steer (±0.27°). A mutation of the right-wheel δ fails it |
| 5 | Medium | scripts/ulm019_vehicle_report.py (report "Reading the numbers") | Wrong mechanism given for the 378 mm rear migration ("lines close to parallel"; the rear lines are the less parallel pair) | §1.1 | Fixed b818fb3; report regenerated, numbers unchanged; test `test_report_explains_the_rear_migration_by_dixons_factor_not_by_parallel_lines` |
| 6 | Low | src/suspkin/app/runs.py:223 | `run_vehicle_motion` passes only `cg_height_mm` to the anti config. A project's `brake_front_fraction` / `drive_front_fraction` are validated but ignored, so `front.anti_braking_pct` is always NaN (the full-share channels are fine) | inspection | Open |
| 7 | Low | src/suspkin/vehicle/outputs.py:218; tests/unit/test_vehicle.py:224 | "Gerrard CRC − KRC = 0" (report column and test part 1) intersects the same two lines in IRC form, so it is an identity, not a gate. The real Gerrard gate is the measured RCM = 0.5 and eq 8 within 1 %, plus TC-GER-02 | inspection | Open (wording) |
| 8 | Low | src/suspkin/app/results.py:107 | Scalar NaN / ±inf in `meta` or `inputs` decode as `None` / `"inf"`; only arrays round-trip exactly. `equals()` still holds because it compares encoded forms | inspection | Open |
| 9 | Low | src/suspkin/app/channels.py:276 | `lookup` strips an `FL.` / `front.` prefix without checking the channel's scope, so an axle channel under a corner prefix resolves. The coverage test does fail for a key with no entry (checked) | inspection | Open |
| 10 | Low | tests/unit/test_vehicle.py:249, 458 | Loose tolerances: CRC y against Gerrard eq 8 rel 1e-2; velocity-form roll stiffness rel 1e-2 (observed 0.3–0.5 %) | runs | Open; both are justified by first-order theory |
| 11 | Low | report pitch table | Anti % at ±1° pitch is body-frame (tan of the body-frame force line). This is not labelled, and it is not Blundell's pitched-geometry form | §1.2 | Open |
| 12 | Info | src/suspkin/vehicle/model.py:191 | Body pose: R = R_y(θ)R_x(φ) about the ref point c, n_B = Rᵀn0, d_B = d0 − n0·c − z n0_z + n_B·c, derived and correct. Roll + = right side down, pitch + = nose down (+x goes to −z), heave + = body up | derivation | Verified |
| 13 | Info | src/suspkin/solver/constraints.py:443 | Contact driver Φ = n·C − R√(1 − (n·a)²) − d is the lowest point of the disc along n. Ground camber = body camber ∓ φ is tested (2e-3) | derivation | Verified |
| 14 | Info | src/suspkin/vehicle/outputs.py:110 | Mirrored ω uses −Mω (a pseudovector), which is correct | derivation | Verified |
| 15 | Info | D39 | The scrub term −½Tε0: B = [(z_L − z_R) + ½T(ε_L − ε_R) + ε_L s_L − ε_R s_R]/(ε_L + ε_R) with outward scrub s_i = ε0 z_i and z_R = −z_L = ½Tφ. The extra term is ε0(s_L − s_R)/(2ε0) = −½Tε0 φ. The claim holds | own derivation | Verified |
| 16 | Info | src/suspkin/vehicle/solve.py:208 | Continuation in N-D grids: breadth-first from the point nearest the design, each point from its solved parent. A failed corner restarts from the design along the straight line, so failures stay local (rack −29 mm test) | inspection, test | Verified |
| 17 | Info | tests/unit/test_vehicle.py:300 | The mirror test can fail: removing the mirroring of the right corner's ground normal fails it. A global roll-sign error passes the mirror test but fails the Dixon, Gerrard and ground-camber tests (mutation run: 4 failures) | mutation | Verified |
| 18 | Info | tests (Blundell App. A) | The gate compares against TC-BLU-08's implied ground (−153.6 / −152.3 ± 0.2) from Table A.17, an independent book value. dg/dRC ≈ −1.55, so the RC must be within about 0.13 mm | arithmetic | Verified |
| 19 | Info | src/suspkin/app/runs.py | Cancellation is checked at every progress report (the design run only before and after, as documented); progress is monotone 0 → 1; the v0 → v1 migration hook works; validation lists every issue | tests | Verified |

Counts: High 0, Medium 3, Low 8, Info 8. Five fixes were made (#1–#5).

## 3. Tests

`pytest` from `suspkin/`: 852 passed and 10 skipped before the review. After it: 859 passed and 10 skipped (7 new test
cases in `tests/unit/test_review_vehicle.py`, one of them run on 3 paths; one existing test was corrected).
