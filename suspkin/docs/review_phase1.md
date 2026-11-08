# Phase 1 review (independent)

Reviewer: Claude (independent of the builders), branch `suspkin/phase1` from 81effc3. Scope: correctness
against the theory reference (s01–s07, s12), test quality, robustness, the ULM019 claims in
`reports/ulm019_crosscheck.md`, and code quality.

The car claims were checked with `scripts/review_independent_check.py`. That script was written for this
review and does not import suspkin. It reads the team workbook, converts Creo to ISO 8855, and solves the
corner as a rigid upright with scipy least squares. Every number below comes from that script or from the
test suite.

Severity: **High** = a wrong or misleading result that a user would act on; **Medium** = a wrong status or
a stale value reachable through the public API; **Low** = an edge case, a misleading message or a weak
test; **Info** = verified correct, or a note for the team.

## Findings

| Severity | File:line | Issue | Evidence | Status |
|---|---|---|---|---|
| High | src/suspkin/outputs/steering.py:42 | `ackermann_percent` took the wheel with the larger \|δ\| as the "inner" wheel. An anti-Ackermann axle, where the outer wheel steers more, was relabelled and reported as positive Ackermann, so the % could never be negative. That is exactly the question the F11 "NEG" label raises. | `ackermann_percent(10°, 12°)` (left turn, outer steers more) returned +120.8 %, the same value as the pro-Ackermann pair (12°, 10°). Fixed: the inner wheel is now the one on the turn side, from the sign of δ_L + δ_R, so anti-Ackermann reads negative (Dixon f_A < 0). Regression test: `test_ackermann_inner_wheel_is_the_turn_side_not_the_larger_angle`. ULM019 values are unchanged, because its inner wheel does steer more. | fixed (06642dc) |
| Medium | tests/unit/test_outputs_full.py:397 (old) | The right-turn assertion `ackermann_percent(-di, -do) == 100` fed in an anti-Ackermann pair (left wheel larger in a right turn) and expected +100 %. The test pinned the bug above. | Corrected to `(-do, -di)` in the same commit. | fixed (06642dc) |
| Medium | src/suspkin/outputs/pose.py:52 | `Pose.wheel()` on a failed pose (TRAVEL_LIMIT, NO_SOLUTION, NaN travel) returned `WheelOutputs` with status OK, computed from the unsolved start coordinates. For a NaN driver these were the design values. This breaks s12 rule 3 ("never return a stale point as if solved"). Internal callers check `pose.ok`, but direct API users would not be warned. | `solve_pose(bl, wheel_centre_z=1000).wheel().status` was OK. The outputs now carry the pose status. Test: `test_failed_pose_wheel_outputs_are_not_labelled_ok`. | fixed (92a2cf8) |
| Medium | src/suspkin/outputs/wheel.py:211 | NaN in q gave NaN scrub, trail and contact point, but status OK (NaN propagation). | `wheel_outputs(m, q with q[0]=nan)` returned status OK and scrub NaN. It now returns INPUT_OUT_OF_RANGE. Test: `test_wheel_outputs_flag_non_finite_coordinates`. | fixed (425ecae) |
| Low | src/suspkin/solver/newton.py:277 | A NaN or inf driver target went through LU and LM and was reported as SINGULAR_JACOBIAN, which points the user at the geometry, not the input (s12 rule 1, Dixon IE 1). | `solve_pose(bl, wheel_centre_z=nan).status` was SINGULAR_JACOBIAN. It is now INPUT_OUT_OF_RANGE, returned without iterating. Test: `test_non_finite_travel_is_an_input_status`. | fixed (7ee7b41) |
| Low | src/suspkin/solver/continuation.py:201 | In a two-sided `sweep`, `s_reached` is always the upward half's, even when the downward half is the one that stopped. | Blundell `sweep(-300, 20)` returns BRANCH_JUMP with the message "stopped at s = −185.9" but `s_reached` = 20.0. Now the half that stopped sets `s_reached` (a downward-only sweep also reported 0.0). Test: `test_two_sided_sweep_reports_s_reached_of_the_half_that_stopped` (fails before the fix). | fixed (d014b60) |
| Low | src/suspkin/solver/continuation.py:137 | `continuation` with s_end = s_start makes a zero step and appends a duplicate point. | `model.sweep(0, 0)` returns 2 points, both at s = 0. Now one point. Test: `test_zero_length_sweep_returns_one_point`. | fixed (5d2e25f) |
| Low | src/suspkin/sweeps.py:157 | A NaN in a sweep range passes the range check and fails later with "cannot convert float NaN to integer". A raise is allowed at this user-facing boundary, but the message is wrong. | `suspkin.sweep(..., bump=(nan, 10, 5))`. Now "a sweep range must be finite numbers". Test: `test_non_finite_sweep_range_has_a_clear_message`. | fixed (6a580bf) |
| Low | src/suspkin/outputs/pose.py:63 | `Pose.twist()` on a failed pose raises KeyError, because `qd` is empty, instead of returning a status. | Reading of the code. Callers check `pose.ok` first. Now an all-NaN `Twist` with the pose status (new `Twist.status`). Test: `test_failed_pose_twist_is_a_status_not_a_key_error`. | fixed (e34f933) |
| Low | tests/unit/test_outputs_full.py:425, tests/unit/test_sweep.py:49 | Tautologies: δ_L(+r) = −δ_R(−r) compares one solved pose with itself, because steer_state builds δ_R(−r) from the template at +r, so it cannot fail. The ±r Ackermann equality in test_sweep is tautological for the same reason. | Reading of `steer_state`: `dr = wr.toe_deg` from the pose at −s. A real mirror test would solve the mirrored right corner as its own model (as `test_right_wheel_wrapper_mirror_test` does for heave). Both tests now solve a mirrored right corner as its own model (`conftest.mirrored_pair`) and rebuild δ and Ackermann from the two solved wheels; both fail when the mirror in `steer_state` is broken. | fixed (8b05141) |
| Low | tests/unit/test_ulm019_crosscheck.py:87 | `test_report_csv_is_current` compares the code with its own saved CSV. That is a regeneration check, not evidence. The real checks in the file are the MATLAB and Simscape comparisons. | Reading. Docstring now labels it a regeneration check. | fixed (28ad8dc) |
| Low | reports/ulm019_crosscheck.md ("How the comparison is made") | It says the team ground uses "the Setup loaded-radius estimates 225.5 / 223.4 mm". `ulm019_build_vehicle.m:59` actually uses one ground for both axles, the mean of WC_z − R_L, so the effective radii are 224.35 / 224.55 mm. The 10.85 / 10.60 mm offsets and the 224.35 mm lever arm in the report are right. | zGround = ((217.9 − 225.5) + (218.1 − 223.4))/2 = −6.45 mm (CAD Y). Report text corrected and regenerated; test pins 224.35 / 224.55 mm. | fixed (3022178) |
| Low | src/suspkin/outputs/side.py:20 | Dead entry: `_ODD_RATES` lists `steer_per_mm`, which no function produces. | grep | fixed (b146197) |
| Info | src/suspkin/io/xlsx_import.py, model/frames.py | Creo → ISO frame and origin verified independently: x = Z, y = X, z = Y − Y_tyre-bottom (per axle). All 15 moving and chassis points of both corners match the loaded YAML to 0.0 mm, and every left-corner point has y > 0 (the rack centre F12 has y = 0). Static alignment from F01/F02: camber −1.8682°, toe −0.4930° (front); from R01/R02: −1.5930°, +0.0573° (rear). These match the importer's CAD-axis values and the sheet notes. | `scripts/review_independent_check.py` | verified |
| Info | src/suspkin/outputs/wheel.py | s02 signs checked against s01: camber atan2(−a·n, ·), toe atan2(a·x, a·y) with toe-in positive, caster atan2(−u·x, u·z), KPI atan2(−u·y, u·z), scrub −(G−P)·y, trail (G−P)·x, MR = −dℓ/dz. My independent s02 scrub and trail at the disc point (42.4058 / 14.2649 mm front, 41.0329 / −27.0762 rear), MR over ±10 mm (1.0653 / 0.9756) and the front-view-IC kinematic RC (29.0 / 58.8 mm) match the report. The FVIC, SVIC and anti-geometry sign algebra checks out. | as above | verified |
| Info | src/suspkin/solver/newton.py, continuation.py | Algorithm N and C match s06: tol_r = tol_x = 1e-10, tol_G = 1e-6, tol_check = 1e-9, c1 = 1e-4, ρ = 0.5, n_trial = 10, k_max = 25; Garwick exit; LM λ0 = 1e-3·max diag, ×4 / ÷3; checksum after every solve; C accept test (status, signature, max(1 mm, 0.2 h‖q̇‖∞)), step control, κ placards, det J stop. The departures are logged (D2–D6). | Reading against s06 | verified |
| Info | tests/unit/test_blundell.py:59 | The ADAMS test does compare against the book: TC-BLU-01 `points_final` is the MSC.ADAMS column of Blundell Table 4.15, and tests/reference/testcases/part2.yaml is byte-identical to the theory copy. Tolerance 0.001 mm (C_z 0.0015 mm, D1). | `diff` of the YAMLs | verified |
| Info | tests/golden/ulm019_*.csv | The ULM019 golden files pin values the tool computed itself (as golden files do). Independent agreement for static alignment, MR, damper limits, steer angles and Ackermann (below) makes them trustworthy at design and in steer. | review script | note |
| Info | Team/ulm019_indep_kinematics.m:49-50 (team code, not changed) | The team's projected-wishbone roll centre (arm lines through the inboard-axis midpoints) gives a rear RC of 82.6 mm, against 58.8 mm from the 3-D instant centre. The rear inboard pivots are skewed in plan (R04/R05 X = 332/300), so the projected construction does not apply there. Front: 28.2 vs 29.0 mm. | review check, not committed | tell the team |

### Style and code-quality notes (not changed)

- `steering.py:103` builds a failed `SteerState` from a positional `*([nan] * 15)`. Adding one field would
  silently shift every value. Use keyword arguments or a `failed()` constructor.
- `WheelOutputs` has 30+ mutable fields. A frozen dataclass, with `rates` kept separate, would stop
  accidental edits. (The review fix sets `status` on it, so it relies on the class being mutable.)
- Docstrings are good overall: units, sign conventions and s-section citations are present on the public
  functions. Some module docstrings are very dense for students (wheel.py, axle.py). A short worked example
  would help more than more formulas.
- The public API is spread across `suspkin.model`, `suspkin.outputs.*` and `suspkin.sweeps`, while
  `suspkin.__all__` exports only `sweep`, `SweepTable` and `Status`. Exporting `load_hardpoints`,
  `build_corner`, `solve_pose` and `wheel_outputs` too would match the README quick start.
- `xlsx_import.read_suspension_sheet` imports `re` and `openpyxl` inside the function. That is fine for
  openpyxl, which is optional at import time, but `re` belongs at module level. (Fixed, 4eaf36f.)
- `tests/unit/test_ulm019_crosscheck.py` decides which rows to skip by matching verdict text ("explained",
  "noise", "sampling"). A verdict enum would be sturdier.

## Verdicts on the ULM019 claims

| Claim | Verdict | Numbers (independent script) |
|---|---|---|
| (a) The front inner tie rod goes over-centre at about −27.9 mm rack, inside the ±30 mm estimate | **Confirmed** | Toggle (no assembly beyond) at rack −27.907 mm on the left template, where δ_L = 54.8° (left wheel inner in a left turn). By symmetry the right wheel toggles at +27.9 mm. Caveat: the Setup sheet estimates "about 28° inner lock at 30 mm", but the geometry gives 37.9° inner already at 25 mm. Either TRI (from STEERING.stp, which the sheet says does not line up with the rack) or the arm is not what was assumed. Re-measure before choosing a rack stop. Report now states the inconsistency (fixed, 3511db1). |
| (b) The hardpoints give about 85 % pro-Ackermann, although F11 is labelled "NEG" | **Confirmed** | s04 definition (inner = turn side, ideal outer from the cot law, angles from straight ahead, T = 1124.55 mm between steer-axis ground points, L = 1549.8 mm): 81.75 % at 5 mm, **85.08 % at 10 mm**, 97.59 % at 20 mm, 110.33 % at 25 mm. At +10 mm (right turn): δ_R = −12.053°, δ_L = −10.225°, so the inner (right) wheel steers more, which is pro-Ackermann. Before fix 06642dc the tool could not have reported anti-Ackermann at all. After the fix it still reports pro, so the conflict with the "NEG" label is real and should be checked in CAD. |
| (c) The sheet's damper travel limits the wheel to about −20.6 mm in rebound | **Confirmed** | Damper 178.450 mm static; +21.6 mm extension is reached at wheel travel **−20.57 mm** front (−22.77 mm rear); −35.4 mm compression at +33.32 / +35.38 mm. Total 53.9 / 58.2 mm against the 50 mm of T2.5.1. The damper data on the sheet are estimates. |
| (d) Simscape's caster, KPI, scrub and trail differences come from its SAE 850219 steer-test estimator, not the ball-joint axis | **Partly** | Caster and KPI: confirmed exactly. Rebuilding the template's 850219 formulas (toe ±1°, wheel centre held) gives caster 3.3455° / −3.8922° and x-axis KPI 1.1925° / 1.9122°, equal to Simscape to 4 decimals. The ball-joint values are 3.3765 / −3.9784° and 1.1924 / 1.8350°. Scrub and trail: rear scrub (−0.303 of −0.308 mm), rear trail and front trail (−0.122 of −0.121 mm) come from the angle estimate. The **front scrub difference (−0.154 mm) comes almost entirely from the Pratt circle-fit hub offset (−0.1537 mm), not from 850219 (−0.0003 mm)**. So the cause is the template's steer-test post-processing (850219 plus the circle fit), not 850219 alone. Either way, it is not the ball-joint axis. Report now gives the hub-fit / 850219 split (fixed, 70264e0). |
| (e) Simscape and the team MATLAB run with different front static toe (−0.27 vs −0.493) | **Confirmed** | Simscape `Toe` = −0.2700° (knc_front_template_metrics.csv, from `aToe` on the Setup sheet). `ulm019_indep_kinematics.m` builds the spin axis from F01–F02 (CAD), which gives −0.4930°. Its cross-check row prints the Setup value (`Car.staticToe(1)`, ulm019_knc_front.m:44), so "Static toe AGREE" compares the input with itself. The effect on front bump steer is small: 4.8512 vs 4.8497 deg/m. |
| (f) The K&C ground sits 10.85 mm above the CAD tyre bottom | **Confirmed** (wording: partly) | One ground for both axles: zGround = mean(WC_z − R_L) = −6.45 mm (CAD Y). That is **10.85 mm** above F03 (Y −17.3) and 10.60 mm above R03 (Y −17.05). The effective rig radius is therefore 224.35 / 224.55 mm, not the per-axle 225.5 / 223.4 mm the report text suggested (fixed, 3022178). |

## Test suite after the review

`pytest` from suspkin/: 574 passed, 10 skipped (570 before; four review regression tests added).
After the follow-up fixes of the open findings: 582 passed, 10 skipped.
