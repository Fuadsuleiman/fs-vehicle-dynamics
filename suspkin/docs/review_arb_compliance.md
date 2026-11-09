# Review: ARB, compliance and the tyre-inclusive roll gradient (`suspkin/arb-compliance`, a615d34)

Independent review of the ARB (`suspkin.arb`), compliance (`suspkin.compliance`) and roll-gradient (D42) work. Every
number below was recomputed by the reviewer: by hand or with scratch scripts written for this review, which import
nothing from suspkin. The exceptions are labelled "suspkin run". The team's MATLAB (`Team/ulm019_roll_model.m`,
`ulm019_vehicle_params.m`, `ulm019_build_vehicle.m`, `ulm019_arb_decision.m`) was read and re-implemented, but not
run or edited.

**Test suite.** At a615d34: **895 passed, 10 skipped, 0 failed** (4 min). After the fixes: **917 passed, 10
skipped**. The new tests are `tests/unit/test_review_arb_compliance.py` (5, each failing at a615d34) and
`tests/unit/test_cli_arb_compliance.py` (17).

## Findings

| # | Severity | File:line (a615d34) | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 1 | Medium | `src/suspkin/arb/study.py:108`, `src/suspkin/compliance/study.py:191` | A misspelt ARB option name or an unknown compliance axle was silently dropped. `run_arb(…, options=["Frnot 200"])` returned FAILED with 0 channels and no message. `run_compliance(…, axles=["middle"])` (or `[]`) returned FAILED with 9 all-NaN channels. A single option name given as a string was split into its letters. | Probe script; `test_unknown_arb_option_is_an_input_error_naming_it`, `test_unknown_compliance_axle_is_an_input_error_naming_it` | Fixed 519c28d: these are now `ARBError` / `ComplianceError` → INPUT_ERROR, and the message names the bad and the valid names |
| 2 | Medium | `scripts/ulm019_compliance_study.py:158`, `reports/ulm019_compliance.md:153` | The headline called the front's +0.095 °/kN toe-in under Fy "compliance understeer on the outer wheel". It is compliance **oversteer**. The wording was hard-coded and did not depend on the sign. | "Fy inboard" is the outer wheel's cornering force. Toe-in (+, s01) turns that wheel's heading toward the car centreline, which is into the turn. The inner wheel gets toe-out from its outboard force, which also steers it into the turn. Front wheels steering into the turn add to the driver's steer, which is oversteer. At the rear the same sign gives understeer. | Fixed e5861ed: `compliance.study.lateral_steer_effect`, report regenerated, build-notes headline annotated; `test_lateral_compliance_steer_sense`, `test_compliance_report_names_the_front_toe_in_as_oversteer` |
| 3 | Low | `docs/theory_deviations.md:53` (D45) | D45 said M3 reproduces the subframe x, z, e_y "within 4 %". The computed errors are 5.9 %, 4.1 % and 3.8 %, and the test allows 6 %. The explanation (k^A1 and the rod-1 U-joint are unpublished) is sound but incomplete. The approximation also moves the main spring onto the knuckle as K₁₇ − J₁₅ᵀ diag(k) J₁₅ (eq 30 puts the real k_l6 on rod 1), and it takes A6 about the car origin, although A6's reference point is unstated and A6 cannot be rebuilt from Table 1. | suspkin run of `knapczyk.m3` against the Table 2 values: knuckle q_x −0.00015 (−0.0003), e_z −0.00017 (−0.0004) | Fixed 06a3a96 (doc) |
| 4 | Low | `tests/unit/test_compliance.py:51`, `:203` | The M1 test began with `float(s @ s) / 1.0 > 0 and …`, which is always true, and checked 2.03e5 to 1 %. The 1/k share-scaling check used rel = 0.05, but the scaling holds to 6e-5 (0.500030; the small residual comes from the hold row). | suspkin run | Fixed 06a3a96: the M1 check is 2.031e5 to 0.2 % and the 1/k check is rel 1e-3 |
| 5 | Medium | `src/suspkin/__main__.py:126` | There was no CLI for the new studies. `project run` did not accept `arb` or `compliance`, although `RUNNERS` had both. `project new` could not add the `arb_studies` or `compliance_studies` sections. A single `--set options=NAME` became a string, which the runner split into letters. | Task item 6 | Fixed 97f2941. Added `python -m suspkin arb STUDY [--option N …] [--no-loads] [--json]` and `python -m suspkin compliance STUDY [--axle …] [--no-curves] [--json]` (strict JSON); `project new --arb-study / --compliance-study NAME=PATH`; `project run … arb / compliance`; `project run … vehicle_motion --roll-gradient`, which prints the labelled gradients. Bad inputs give exit 1 and a message (17 tests, including broken YAML, a wrong schema, unknown names and fields, and a flag on the wrong kind) |
| 6 | Low | `src/suspkin/app/runs.py:287` | The vehicle run's roll stiffness ignored the project override `vehicle.tyre_vertical_stiffness_N_per_mm`. `VEHICLE_KEYS` allows that key, but the file's 88.37 N/mm was always used. | `test_vehicle_run_uses_the_project_tyre_rate` (88.37 ≠ 1e9 before the fix) | Fixed dad32cd |
| 7 | Low | `reports/ulm019_roll_gradient_check.md:7`, `tests/unit/test_roll_gradient_check.py:67` | The report says "the team's own model gives 0.396 °/g for the suspension part … which matches suspkin's 0.396". That is a coincidence of different inputs. The team's 0.3956 is the mean of its per-axle φ_s (0.413 / 0.379) inside the compliant-tyre solution. The team's like-for-like rigid-tyre value is 0.398 (no pendulum) or 0.401 (with the pendulum term), from springs of 843/653 against 889/680 N·m/° and h₂ of 200.9 against 208.1 mm. The test pins this coincidence to 5e-5. | Reviewer's re-implementation of `ulm019_roll_model.m` with K_t → ∞ | Fixed: sentence reworded to call the agreement a coincidence, with the like-for-like values; test docstring updated |
| 8 | Info | `reports/ulm019_roll_gradient_check.md` §2 | The one-cause-at-a-time decomposition depends on the order. With the tyres added last (the report's order) they contribute +0.431 °/g. Added first, on suspkin's own inputs, they contribute +0.439 °/g, and the other inputs −0.006 °/g. | Reviewer's 3 × 3 solve | Noted; the verdict holds in either order |
| 9 | Low | `tests/unit/test_compliance.py:90` | The M3 small components are checked to abs 2.5e-4 against values of 2–4e-4. That checks only sign and order of magnitude (errors of 49 % on q_x and 57 % on e_z). The test labels M3 approximate. | suspkin run | Fixed: the test now asserts same sign and within a factor of 2.5, stated explicitly. A tighter check needs the unpublished k^A1 (D45) |
| 10 | Info | `tests/unit/test_compliance.py:239` | `k_s = 31.96 / 0.591 ** 2 * 0.591 ** 2` is just 31.96. The Blundell fidelity test is qualitative, as s09 says. | Reading | Noted |
| 11 | Info | `studies/ulm019_compliance.yaml` | The 0.1 °/kN target is an assumed lateral-force guide that is also applied to braking. Every stiffness is assumed (brackets 10 kN/mm, rod ends 30 kN/mm, …). | Reading | Noted: the "exceeds the target" verdict is arithmetic on assumed rates |

Counts: **0 High, 3 Medium, 5 Low, 3 Info.** Six were fixed: #1, #2, #5 and #6 with regression tests, and #3 and #4
in documentation and tests. #7 and #9 are fixed; #8, #10 and #11 are noted.

## Verdict: roll-gradient decomposition — confirmed

The reviewer's own re-implementation of `ulm019_roll_model.m` (v2), using the team's inputs re-derived from
`ulm019_build_vehicle.m`:

- Sprung mass 302 kg; h_s = 256.60 mm above the team's ground (zGround = −6.45 mm CAD, which is 10.85 mm above the
  tyre bottom); a_s/L = 0.55927.
- Roll centres 26.93 / 78.35 mm; h₂ = 200.91 mm.
- K_s = 2 × (421.49 / 326.65) N·m/°; K_t = ½ k_t T² = 1127.84 / 1028.94 N·m/°.

It reproduces the team exactly: KF/KR = **482.411 / 399.593 N·m/°**, **0.828525 °/g**, **49.170 % LLTD**.

With suspkin's inputs:

- h_s = 253.83 mm above the CAD tyre bottom.
- KRC 28.99 / 59.02 mm; h₂ = 208.04 mm.
- K_s = ½ k MR² T² = 889.2 / 679.8 N·m/° (k = 61.29 N/mm; MR 1.0662 / 0.9759, which the reviewer recomputed from the
  hardpoints by a velocity analysis).

The results are:

| quantity | value |
|---|---|
| suspension gradient, s05 W_s h₂/(K − W_s h₂) | **0.3955 °/g** |
| s05 series form | **0.688 °/g** |
| body to ground, rigid chassis on 88.37 N/mm tyres, all transfer through the tyres, with pendulum | **0.834 °/g** |
| LLTD, rigid tyres / tyres | 50.08 / 50.54 % |

The report's steps reproduce: 0.3955 → … → 0.4006 (team h₂, RCs and springs) → 0.3978 (no pendulum) → 0.6749
(elastic moment through the tyres) → 0.8285. The tyres in series account for **+0.431 of the +0.433 °/g** gap, as
claimed.

- **No pendulum term in the team MATLAB:** confirmed. `Mroll = Ws.*(P.hs - hra)` has no W_s h₂ φ term. The effect is
  −0.003 °/g at a stiffness margin of 146.
- **Rear RC 78 mm against our 59 mm KRC:** confirmed. `P.rcR = RR.RCheight` = 78.35 mm (`roll_baseline_today.csv`,
  from `ulm019_indep_kinematics`). The reviewer's own 3-D instant-screw KRC (null twist of the five rods, contact
  point of the disc, line to the centreline) gives **58.76 mm rear** and 28.98 mm front, against suspkin's 59.02 and
  28.99. A 2-D front-view projection through the inboard-axis midpoints gives 82.6 mm above the CAD tyre bottom, so
  the projected construction is what puts the rear RC high. The team's exact construction was not re-run.

## Verdict: bar sizes — confirmed

The assumptions are as stated in `studies/ulm019_arb.yaml`:

- Solid steel bar, G = 79.3 GPa.
- Lateral U-bar, active length 2|J_y| = 428.08 mm (front) and 464.0 mm (rear).
- 100 mm lever.
- Drop link vertical, 25 mm inboard of the rocker axis.

The reviewer's own velocity analysis (upright null twist → upper-wishbone rotation → pushrod → rocker rate 0.01675 /
0.01612 rad/mm → drop-link end → lever) gives a one-sided R_A of **0.23861 / 0.23053 °/mm**, which is suspkin's
value. The twist per roll is R_A T = 5.036 / 4.648. The bar follows from K_bar = K_φ/(R_A T)² and
d = (32 K_bar L/(π G))^¼:

| target at the wheels | K_bar (N·m/°) | J (mm⁴) | solid Ø |
|---|---|---|---|
| front 200 N·m/° | 7.886 | 2439 | **12.56 mm** |
| front 400 N·m/° | 15.77 | 4878 | **14.93 mm** |
| rear 1000 N·m/° | 46.29 | 15 520 | **19.94 mm** |

These match the claimed 12.6–14.9 and 19.9 mm.

The formulas also check:

- G J/L with J = π(OD⁴ − ID⁴)/32 is correct.
- The roll wheel rate 2K R_A², one-sided K R_A², and zero in heave follow from U = ½K(R_A T φ)².
- The coupling sign T_L = −Kθ_tw, T_R = +Kθ_tw with θ_tw = θ_L − θ_R is −∂U/∂θ. It is physical because the mirror
  reverses the rotation sense on the right template, so equal bump gives equal template angles and no twist.
- Blade levers in series (1/K = 1/K_t + 2/k_b) are correct.

K_bar scales with (lever/offset)², so Ø scales with (lever/offset)^½. All of these sizes depend on the assumed
geometry.

## Verdict: compliance-steer headlines

**Sign convention: correct.** Δtoe = −e_z: suspkin run, +0.0915 °/kN against −e_z = +0.0912 °/kN on the default
spec. An aligning moment Mz > 0 gives toe-out (−0.0065 °/(N·m)). Δcamber = −e_x, per s09.

| headline | value | meaning |
|---|---|---|
| front Fy | **+0.095 °/kN** | the outer front wheel toes in and steers into the turn: compliance **oversteer**, not understeer (#2, fixed) |
| rear Fy | **+0.027 °/kN** | toe-in on the outer rear wheel: compliance understeer |
| front braking | **−0.218 °/kN** | toe-out on both front wheels |

The braking value is |−0.218| > 0.1, so "exceeds the target" is correct arithmetic. The largest share is bracket
LF at −0.0995 °/kN, a factor of 1.00 on its own, and the whole path needs to be about 2.2× stiffer. The value is
only as good as the assumed bracket and joint rates.

**Knapczyk gates.** The gates compare against copies of the paper's published A2 (J₁₅, twist of freedom), A4 (C),
A5 (K₁₇), A6 and Tables 2–3 in `tests/reference/knapczyk_2006.yaml`. The reviewer checked those copies entry by
entry against `notes/papers.md` §4.6 and `notes/papers_pdfcheck.md` §3, which were PDF-checked by the papers
reader. The PDF itself was not opened in this review. They are not code output.

- M1 reproduces A4 to 0.16 % of its largest entry.
- M2 e_y is 0.01325 against 0.0134.

**M3 shortfall.** The explanation is sound in direction (k^A1 is indeed missing from A3), but it is incomplete; see
#3.

**Other compliance checks:**

- Bushing rotation R diag(k) Rᵀ, with R checked orthonormal, is correct.
- Γᵀ K Γ passes an energy identity to 1e-12.
- Symmetric and PSD.
- In the rigid limit the deflection scales as 1/k.
- Linear against nonlinear agrees to 0.5 % at 1 kN.

## App layer

- The new outputs (`arb.*`, `compliance.*`, `front./rear.arb_*`, and the RollStiffness tyre and ARB fields) are all
  in the registry. `docs/CHANNELS.md` is current.
- `lookup('arb.front_nonexistent')` and `lookup('compliance.nope')` return None, so there is no wildcard that would
  hide a missing entry, and the completeness tests in `test_arb_compliance_app.py` bite.
- ARB and compliance results round-trip through JSON and the results store, both from the new CLI tests and from
  `project list`.
