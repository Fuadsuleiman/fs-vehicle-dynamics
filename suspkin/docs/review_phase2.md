# Independent review, phase 2 (tolerance and design from targets)

Reviewer's scope: branch `suspkin/phase2` at 7672e6b. I read BUILD.md, s01, s07, s08, the phase-2 build notes,
D17–D25 and the design-studies report, then checked the maths and every study number with my own script,
`scripts/review_phase2_check.py`. It uses the solver and output functions only to evaluate. The toggle search
(own rack walk plus bisection), the exact transmission angle, Ackermann (own cot law), the Study C stack-up
(S by central differences of full re-solves), the allocation (own trust-constr solve), the Jacobian check and an
independent-seed Monte Carlo are all written there, not taken from `suspkin.tolerance` or `suspkin.design`.
`--multiplier` re-runs the design to difference f*. `pytest` from `suspkin/`: **643 passed, 10 skipped**
(was 631 + 10; 12 new tests).

## Findings

| # | Severity | file:line | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 1 | High | `studies/ulm019_A_toggle.yaml:14`, `scripts/ulm019_design_studies.py:141–183` (7672e6b) | Study A's "10° tie-rod margin at ±30 mm" is a transmission angle, not a margin. Near the fold μ ≈ k·√(rack travel to toggle), with k = 10.6–11.3 °/√mm on every design here. So μ = 10° at the stop means the toggle is only 0.82 mm of rack beyond it. The headline "A1 clears the toggle" was therefore unsound: 1 mm of rack-stop tolerance or compliance takes the tie rod over centre. B1 had the same definition (0.87 mm). | Own toggle walk: A1(old) toggle −30.821 mm, μ(−30) = 10.00°, μ(−30)/√0.821 = 11.04. A2(old) −33.367 mm, μ 20.0°, k = 10.90. Wheel steer at the stop 47.6°, at the toggle 56.2°, so 8.6° of steer sits in the last 0.82 mm of rack. | **Fixed** 3b03e33: margin = rack travel beyond the stop (check at rack 30 + m with μ ≥ 2°), m = 2 and 5 mm. The report now shows rack margin, μ at the stop and steer margin side by side. Old run kept as A0. Test `test_study_designs_keep_their_rack_margin_to_toggle` (the old B1 file fails it at 0.865 mm). |
| 2 | Medium | `src/suspkin/design/run.py:138` | The constraint-travel ramp (D21) moved the design only when the stage bound was active. A rack margin written as "assemble at 30 + m with a small μ" is inactive at every stage, so the design never moved and the run stalled at the toggle with ASSEMBLY_FAILED. The problem itself is easily feasible. | Before the fix: rack 32, μ ≥ 2° gave "ramp stalled at tau = 0.872". After: CONVERGED in 10 s, f = 4.145e-4, the same optimum as a slow 3e-3-step ramp. | **Fixed** a2b3d07. The ramped lower bounds are raised for the intermediate stages only (5, 10, 20 … × scale) when the next stage does not assemble or the step was halved. The final stage and the stored problem keep their own bound. Test `test_ramp_does_not_stall_when_the_toggle_bound_is_small`. D21 updated. |
| 3 | Medium | `src/suspkin/design/problem.py:412` | NaN marks a 'hold' target internally, so `value: .nan`, `.inf` or a NaN in `values:` silently became "keep the baseline value", and the run reported CONVERGED. | `value: nan` gave CONVERGED, x unchanged. | **Fixed** df4af7a: non-finite explicit values are an input error. Two cases added to `test_problem_file_errors_are_input_errors`. |
| 4 | Medium | `src/suspkin/design/run.py:228` | When the start could not assemble a ramped constraint probe (the ULM019 toggle check), the start SVD was skipped. `regularisation: auto` then never applied ρ and named no null direction; only a warning at the solution remained. | Toggle problem plus DC.y (DC.y does not move toe): rank_start None, ρ = 0. | **Fixed** 18e2834: the start check uses the first ramp stage that assembles (targets are never ramped). Test `test_rank_check_runs_when_only_a_ramped_constraint_fails_at_the_start`. |
| 5 | Low | `src/suspkin/tolerance.py:152` | `allocation: {min: 0}` crashed with a math domain error (log 0). `monte_carlo: {n: -3}` crashed with a negative array size. min > max silently made every band "infeasible". | Error messages as shown. | **Fixed** 033bc76: input errors. Three cases added to `test_tolerance_file_errors`. |
| 6 | Low | `scripts/ulm019_design_studies.py:168` (7672e6b) | "The margin is cheap in curve error: λ = 0.00012 … against f = 0.0011". Both λ and f include the s08 move term √ρ·z: 61 % of f (0.000674 of 0.001113) and 58 % of the re-solved df*/dμ. The curve part was 0.000439. | `--multiplier`: f(9.5°) = 0.0010545, f(10.5°) = 0.0011766, so df*/dμ_min = 1.2215e-4 against λ = 1.2206e-4. The multiplier and its sign (df*/dδ = −λ for a relaxation) are correct; the wording was not. | **Fixed** in 3b03e33: the report now gives f and its curve part separately (A1 0.0022 / 0.00086). |
| 7 | Low | `src/suspkin/design/engine.py:440` | Bounds that exclude the start: the seed is silently clipped onto the box, and 'hold' targets come from the baseline outside it. The result is right (TARGETS_NOT_MET, x on the bound), but no warning says the baseline was outside the box. | TRI.z bounds [base + 3, base + 8] gave TARGETS_NOT_MET at base + 3. | Open (no wrong answer) |
| 8 | Low | `tests/unit/test_tolerance.py:96–97` | Gate (d) asserts the observed MC range lies within W(1 + nonlinearity). By the definition of `nonlinearity_ratio`, from the same samples, this always holds, so it cannot fail. The σ, mean-shift and flag assertions below it are real. | \|exact − nominal\| ≤ \|linear − nominal\| + \|exact − linear\| ≤ W + nonlin·W. | Open (test-only) |
| 9 | Info | `src/suspkin/sensitivity/hardpoints.py:248, 282` | The phase-1 `hardpoint_sensitivity` moves WC without SP/CP (`_moved`). The stack-up uses `CARRY`, so the two disagree for WC. `test_stack_up_uses_the_s07_sensitivities` compares only TRI and LF, so it cannot see this. | Reading of the code. | Open (document or align) |
| 10 | Info | `docs/theory_deviations.md` D24 | "A fold location is not a smooth function of the hardpoints near the fold" is not right. A generic fold moves smoothly with parameters (it solves Φ = 0, Φ_q v = 0). The real reason to use μ is that the fold needs an extra solve. μ itself is a sound measure: the exact transmission angle (tie rod against TRO's actual steer velocity, WC held) differs from μ by < 0.06°, and μ = 0.01–0.03° at the true toggle. | Own check, all designs. | Note |
| 11 | Info | `tests/unit/test_design.py:342` | μ < 1.5° at −27.9 mm is loose. The toggle is at −27.907 mm and μ there is 0.02°. | Own toggle walk. | Note |

No issue found in these items (each checked):

- **Stack-up.** W = Σ\|S\|t and RSS = √Σ(St)² (±3σ for σ = t/3) are right, and tolerances are intervals. The allocation, max Σ log t subject to A t ≤ B with A_ip = Σ_c\|S\|, is solved correctly: own trust-constr gives the same t to 3 digits. "alone" = min B/A per point.
- **Monte Carlo.** Uniform sampling in the box, compared with the linear σ under the same sampling (√ΣS²t²/3), which is a fair comparison. Seeded by default_rng, with failures counted.
- **Design.** Variable scaling D = box half-width; constraint scaling; multipliers by BVLS, with sign L = f − λᵀc and bounds as ±e_j columns; SVD rank report on the target rows only; LHS multi-start; status codes.
- **Design Jacobian.** Own central differences of full re-solves (my own probe walk) on study A, 6 variables, with curve, Ackermann, KRC, bump-steer and toggle rows, at the A0 solution and an interior point. The error falls as h², from 1.5e-5 at h = 0.01 mm to 1.5e-7 at h = 1e-3 mm, so the Jacobian is exact up to truncation.
- **Gates (a) and (b).** Both start from the perturbed car and use curves as their only information. The regularisation pulls towards the perturbed start, never the answer. I re-ran `phase2_gate_summary.py`: every value in build-notes §4 is reproduced.
- **LF.x null direction.** On Blundell §4.10 LF–LR is exactly along −x, and sliding LF 15 mm along it changes every curve by 0.0 (bitwise). LF.z by 1 mm moves camber 0.032°. The explanation in the tests and notes is correct.

## Study verdicts

| Claim (7672e6b report) | Verdict | Numbers (own script) |
|---|---|---|
| A: toggle today at −27.91 mm, μ at −25 mm 19.3° | Confirmed | −27.907 mm; μ 19.28° (exact angle 19.24°) |
| A: "μ ≥ 10° at ±30 mm" design toggles at −30.82, needs 4.13 mm, Ackermann 10 mm 78.9 % | Confirmed as numbers | −30.821 mm; 78.90 % |
| A: "A1 clears the toggle", "10° margin" | **Refuted / corrected** | Rack margin is 0.82 mm, k = 11.0 °/√mm. Corrected study (3b03e33): **2 mm** rack margin needs a 5.76 mm move (toggle −32.03, μ at stop 15.6°, Ackermann 76.5 %). **5 mm** needs 9.48 mm (−35.03, 24.2°, 70.5 %). **F11 only, 2 mm** needs 4.32 mm (−32.03, 16.0°, 70.0 %). Own check: −32.033 / −35.035 / −32.032 mm; 76.46 / 70.45 / 70.00 %. |
| A: "0.82 mm left at 10°, 3.37 mm at 20°" | Confirmed | 0.821 / 3.367 mm. This was the report's own correct observation, but it contradicted the headline. |
| A: multiplier λ = 0.00012 per degree | Confirmed (value and sign); wording corrected | 1.2206e-4 against re-solved df*/dμ_min = 1.2215e-4. 58 % of it is the move term. |
| B: current car 85.1 % pro-Ackermann at 10 mm (inner = turn side) | Confirmed | Own cot law with inner = turn side: 81.75 / 85.08 / 97.59 % at 5/10/20 mm. At rack +s (right turn) the right wheel is inner and steers more. |
| B0/B2/B3: 18.6 %, 0.0 %, −20.0 %, no toggle to −45 mm, moves as tabled | Confirmed | 18.61 / 0.00 / −20.00 %; anti reads negative. No toggle before −45 mm in all three. |
| B1: keep 85 %, "toggle cleared" with 13.45 mm | **Corrected** | Old B1 had a 0.87 mm rack margin. With a 2 mm margin: 18.81 mm, toggle −32.04 mm, 85.10 % (own check −32.036 mm, 85.10 %). |
| C: toe at ±25 mm W ±0.245° front / ±0.289° rear, RSS ±0.101 / ±0.125° | Confirmed | 0.2454 / 0.2890°; RSS 0.1012 / 0.1246° |
| C: bump steer ±9.43 / ±10.73 deg/m, camber gain ±3.10 / ±3.99 deg/m, MR ±0.0652 / ±0.0702 | Confirmed | 9.4306 / 10.7346; 3.1028 / 3.9932; 0.0652 / 0.0702 |
| C: shares (front toe TRI 31.3, LR 17.9, TRO 15.1 %; rear TRI 34.0, UR 29.0 %; camber UR/UBJ/UF, LR/UR) | Confirmed | Identical to 0.1 % |
| C: common scale 0.32 / 0.25; recommended tolerances; rounded check 0.090° / 0.87 and 0.094° / 0.87 | Confirmed | 0.3223 / 0.2504. Allocation matches to 0.01 mm, e.g. front LBJ 0.193 → 0.15, rear LR 0.143 → 0.10. Rounded check 0.0896° / 0.872 and 0.0939° / 0.866. |
| C: Monte Carlo toe σ 0.0605 against linear 0.0584 | Confirmed; note | An independent seed gives 0.0586 (SE 0.0009), so the 3.6 % gap is sampling noise and the linear model holds. MR is flagged correctly. |

Overall: the maths of `suspkin.tolerance` and `suspkin.design` matches s07/s08 (with D17–D25). The gates are honest.
Study A's conclusion was the one unsound claim, and the corrected study replaces it. The team should still
choose m from the rack-stop tolerance and the steering compliance, and check the inner lock (43–45° at the stop
with a 2 mm margin) and rim clearance in CAD.
