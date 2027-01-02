# Audit of the test suite: coverage and mutation testing

Scope: the engine `suspkin/src/suspkin`, branch `suspkin/audit-mutation` from `suspkin/dyn-integration` at 83d364e.
Question: how well do the tests guard the code? Method: branch coverage of the whole suite (one run), then mutation
testing of the numerical cores, one module at a time, against that module's own tests. Every surviving mutant was
triaged. Where it marked a real gap, a test was added that kills it, using a physical expectation (a textbook value,
a closed form, a symmetry, a conservation law, a finite difference or the agreement of two independent
transcriptions), never the value the code returns today.

## Summary

- **Coverage was already high and barely moves:** lines 91.5 % → 91.7 %, branches 81.0 % → 81.4 %. In the
  numerical cores the gain is larger where the new tests reach untested branches: geometry branches 77 → 100 %,
  solver 90 → 93 %, tyre 81 → 89 %.
- **The tests check much less than they run.** Over 1002 sampled mutants of 35 core modules, the module tests killed
  **67 %** before the audit and **85 %** after it. Of the 146 mutants still alive, 114 are equivalent, tuning
  constants, dead or cosmetic code, and 32 mark gaps that remain (triage below).
- **Three real bugs**, each fixed with a regression test that fails on 83d364e:
  1. Algorithm N reported NO_SOLUTION at an exact singular root, where Φ = 0 (d066f4f, 976b35c).
  2. `build_corner` did not enforce one driver per degree of freedom, and a sweep then crashed (a0f8858).
  3. Sizing a bladed anti-roll bar beyond the blades' limit returned a bar labelled with the target that delivers
     only 82 % of it (2b02dad).
- **200 new tests in 8 files**, together about 3 s. Every one of them passes on 83d364e except the three bug tests.
- **Largest risk left:** the dynamics map cache (keyed on the hardpoint file and `MAP_VERSION`, not on the engine
  code) means dynamics tests and users can run on maps built by an older engine. The full-vehicle time loop is
  guarded mainly by slow validation runs.

## Method

**Coverage.** One full run (`pytest --cov`, coverage 7.17.3, `branch = True`, `dynamic_context = test_function`):
1777 passed, 14 skipped, 83.5 min. Another audit shared the two CPUs, so the run took longer than the usual 36 min.
The per-test contexts recorded which tests execute each line. Those contexts chose the tests for each mutant.
"After" coverage is that run combined with a coverage run of the new tests alone. For the three files the fixes
changed (`solver/newton.py`, `model/corner.py`, `arb/kinematics.py`), the old run's line numbers were mapped onto the
new source with difflib. The full suite was not run a second time.

**Mutation tool.** A small AST mutator of my own (about 450 lines, kept outside the repository). mutmut and
cosmic-ray would have rerun a 36-minute suite, or needed per-module configuration, for every mutant. It parses one
module and enumerates mutation points:

- flipped signs: unary minus dropped, `a − b` → `b − a`;
- swapped operators: `+ ↔ −`, `* ↔ /`, `** → *`, `// → *`, `% → //`, and the same for `+=`/`−=`, `*=`/`/=`;
- comparisons negated (`< → >=`, `== → !=`, `is → is not`, `in → not in`) and boundaries (`< ↔ <=`, `> ↔ >=`);
- `and ↔ or`, `not x → x`, `break ↔ continue`;
- off-by-one and changed constants: integer `n → n + 1`, float `x → 2x` (0 → 1);
- removed lines: assignments to attributes and subscripts, augmented assignments, call statements → `pass`.

Docstrings, `raise`/`assert` statements, warnings, logging, f-strings, annotations and `__all__` are skipped.
Tolerances below 1e-4 are skipped too, because doubling one is equivalent by design. So is `a − b → b − a` inside
`norm()` or `abs()`. Each mutant is applied to a copy of the source tree. It is run in a forked pytest process
(numpy and scipy imported once) with `-x`. A run counts as killed when a test fails, the run times out (generous:
30 s + 5 × the measured time of the tests), or the module cannot be imported.

**"That module's tests".** For each mutant: the tests whose coverage context executed one of the mutated lines,
restricted to the test files that name the module's package (`suspkin.solver` for `solver/newton.py`), fastest
first, up to 20 s of measured test time. For lines that run at import (class defaults, signatures), every test that
reaches the module was used. The budget leaves out the slowest validation runs (the 3 s energy simulation, lap
simulations of several minutes). So a survivor here is a mutant that **the module's fast tests** do not catch.
Spot checks show that the slow validation tests do catch some of them (the mass-matrix and Coriolis mutants of the
vehicle model). The new tests catch those in about a second instead.

**Sampling and the after pass.** Seeded random samples per module: every mutant of the small modules, 15–60 of
the large ones (8521 mutants in the 35 modules, 1002 run). The after pass re-runs every survivor with all the new
tests added (they run first). The new tests were frozen in a copy for that pass, and a control run of the
unmutated code had to pass before any mutant ran. Two modules had their code changed by a fix (`solver/newton.py`,
`arb/kinematics.py`). For those, each surviving mutant was mapped onto the fixed source (same mutation, same
statement) and re-run there. Tests added late in the audit were checked against the survivors they target
(a re-run of those mutants only): `dynamics/maps.py`, three Newton mutants, one ARB and two linear-tyre mutants.

## Coverage per package

| package | statements | line before | line after | branches | branch before | branch after |
|---|---:|---:|---:|---:|---:|---:|
| solver | 1215 | 97.3 % | 98.5 % | 206 | 89.8 % | 93.3 % |
| geometry | 88 | 93.2 % | 98.9 % | 22 | 77.3 % | 100.0 % |
| model | 675 | 92.9 % | 92.9 % | 274 | 89.8 % | 89.9 % |
| outputs | 851 | 97.1 % | 97.8 % | 164 | 86.6 % | 89.6 % |
| forces | 2298 | 94.4 % | 95.0 % | 740 | 86.1 % | 87.8 % |
| arb | 737 | 89.7 % | 91.6 % | 212 | 73.1 % | 75.7 % |
| compliance | 1453 | 96.4 % | 96.4 % | 502 | 89.8 % | 89.8 % |
| dynamics | 6931 | 92.1 % | 92.2 % | 1674 | 79.7 % | 79.8 % |
| tyre | 888 | 95.3 % | 97.6 % | 156 | 81.4 % | 88.5 % |
| vehicle | 1289 | 95.9 % | 95.9 % | 302 | 83.8 % | 83.8 % |
| io | 574 | 88.2 % | 88.2 % | 200 | 73.5 % | 73.5 % |
| diagnostics | 1072 | 92.0 % | 92.0 % | 332 | 84.0 % | 84.0 % |
| cad | 6353 | 89.3 % | 89.3 % | 2708 | 79.2 % | 79.2 % |
| topology | 1654 | 92.1 % | 92.1 % | 530 | 81.9 % | 81.9 % |
| clearance | 1043 | 93.7 % | 93.7 % | 344 | 87.5 % | 87.5 % |
| design | 1725 | 89.5 % | 89.5 % | 596 | 78.7 % | 78.7 % |
| sensitivity | 153 | 92.2 % | 92.2 % | 30 | 80.0 % | 80.0 % |
| library | 45 | 93.3 % | 93.3 % | 16 | 81.2 % | 81.2 % |
| (top level) | 1667 | 94.8 % | 94.8 % | 442 | 86.0 % | 86.0 % |
| app | 2084 | 93.7 % | 93.7 % | 658 | 83.3 % | 83.3 % |
| server | 4557 | 84.3 % | 84.3 % | 1776 | 75.3 % | 75.3 % |
| **total** | 37352 | 91.5 % | 91.7 % | 11884 | 81.0 % | 81.4 % |

The gain is small by design. This audit was about how strongly the tests check what they run, not about running
more lines. The lines the new tests add are the riskiest numerical branches in the next section.

## Uncovered code ranked by risk

Risk 1 = a wrong number reported as valid; 2 = a wrong status or a crash on a rare input; 3 = a message, a report
field or a user-interface path. Numerical cores first, then io/diagnostics/cad, then server/app.

| Risk | Where (83d364e) | What was not run | Now |
|---|---|---|---|
| 1 | `arb/kinematics.py:349-350` | sizing a bar with blades in series | tested; it was wrong (bug 3) |
| 1 | `tyre/mf61.py:124-141` | relaxation lengths from the carcass stiffnesses (a 6.1 fit without PTY1) | tested: σ = K/C (Pacejka 2012 §7.2) |
| 1 | `tyre/mf52.py:139-143, 235`, `mf61.py:224` | the effective radius without BREFF/DREFF/FREFF or without a vertical stiffness; the uncombined forces | tested against the closed forms |
| 1 | `forces/structure.py:319-321`, `forces/generic.py:166-170, 369` | a point load on the upright (Form B transfer) and on a generic arm | tested by statics (Varignon, whole-corner equilibrium) |
| 1 | `solver/newton.py:301-303` | the Garwick round-off exit | tested with an exact power-of-two sawtooth |
| 1 | `dynamics/maps.py:326-328, 342-355` | linear extrapolation beyond the bump grid; the replay hardpoints | tested on synthetic maps |
| 1 | `forces/rollcentre.py:298-301` | the 'equal' and numeric lateral splits of the Morse & Starkey half-vehicle | tested (axle equilibrium, sprung share on the chassis) |
| 1 | `dynamics/maps.py:93-101, 129-206` | building a map where grid points fail: filling them, trimming rack lines | **untested** (needs a linkage that fails inside the grid; see also the cache gap below) |
| 1 | `dynamics/elements.py:173-210` | traction control and the load split of the base `Powertrain.torques` | not tested: production builds `EVPowertrain`, which overrides it (dead code below) |
| 2 | `geometry/tripod.py:30-37, 83, 90` | degenerate quadratics, coincident circles, a failed Points2SHP | tested |
| 2 | `solver/newton.py:291, 313`, `solver/system.py`, `solver/velocity.py` | plain-Newton zero pivot, line-search failure without LM, non-square factorisation | tested |
| 2 | `solver/oracle.py:125` | the oracle with the damper on the upright | tested |
| 2 | `outputs/wheel.py:43`, `outputs/axle.py:212`, `outputs/steering.py:103` | the vertical-spin-axis contact point, failed roll and steer states | tested |
| 2 | `arb/loads.py:77-130` | failure paths and the Newton loop of `deflected_axle_poses` | **untested** beyond one integration test |
| 2 | `dynamics/simulate.py` (40 lines), `dynamics/linkloads.py` (42) | event and failure paths of the time loop and of the link-load recorder | **untested** |
| 2 | `io/xlsx_import.py`, `diagnostics/checks.py` | malformed-workbook and rare-check paths (68 and 86 lines) | not in scope of this audit |
| 3 | `cad/` (679 lines), `dynamics/cli.py` (114), `dynamics/sweep.py` (39) | mostly error and wrapper paths | not in scope |
| 3 | `server/` (714 lines), `app/` (132) | user-interface and request-error paths | not in scope (lowest priority as asked) |

## Mutation scores per module

| module | mutants | sampled | no coverage | killed before | score before | killed after | score after |
|---|---:|---:|---:|---:|---:|---:|---:|
| solver/constraints.py | 412 | 60 | 0 | 45 | 75 % | 59 | 98 % |
| solver/continuation.py | 144 | 25 | 0 | 13 | 52 % | 18 | 72 % |
| solver/newton.py | 282 | 50 | 3 | 21 | 42 % | 30 | 60 % |
| solver/oracle.py | 61 | 15 | 1 | 13 | 87 % | 14 | 93 % |
| solver/paths.py | 30 | 15 | 0 | 4 | 27 % | 13 | 87 % |
| solver/rank.py | 15 | 15 | 1 | 6 | 40 % | 13 | 87 % |
| solver/system.py | 106 | 25 | 0 | 21 | 84 % | 22 | 88 % |
| solver/velocity.py | 13 | 13 | 2 | 8 | 62 % | 11 | 85 % |
| geometry/primitives.py | 36 | 36 | 0 | 27 | 75 % | 36 | 100 % |
| geometry/tripod.py | 113 | 60 | 1 | 48 | 80 % | 56 | 93 % |
| outputs/axle.py | 185 | 30 | 0 | 25 | 83 % | 27 | 90 % |
| outputs/instant.py | 100 | 25 | 0 | 21 | 84 % | 23 | 92 % |
| outputs/motion.py | 44 | 20 | 0 | 9 | 45 % | 18 | 90 % |
| outputs/pose.py | 26 | 15 | 0 | 12 | 80 % | 12 | 80 % |
| outputs/rigid.py | 42 | 20 | 0 | 16 | 80 % | 20 | 100 % |
| outputs/side.py | 13 | 13 | 0 | 11 | 85 % | 13 | 100 % |
| outputs/steering.py | 77 | 20 | 1 | 14 | 70 % | 18 | 90 % |
| outputs/transmission.py | 86 | 25 | 1 | 13 | 52 % | 19 | 76 % |
| outputs/wheel.py | 229 | 40 | 1 | 35 | 88 % | 39 | 98 % |
| forces/axle_loads.py | 412 | 25 | 1 | 21 | 84 % | 21 | 84 % |
| forces/cases.py | 645 | 30 | 0 | 23 | 77 % | 25 | 83 % |
| forces/generic.py | 353 | 30 | 1 | 21 | 70 % | 21 | 70 % |
| forces/rainflow.py | 170 | 20 | 0 | 15 | 75 % | 19 | 95 % |
| forces/rollcentre.py | 288 | 30 | 0 | 27 | 90 % | 29 | 97 % |
| forces/structure.py | 448 | 30 | 0 | 24 | 80 % | 26 | 87 % |
| arb/kinematics.py | 269 | 35 | 1 | 27 | 77 % | 29 | 83 % |
| arb/loads.py | 69 | 20 | 1 | 12 | 60 % | 14 | 70 % |
| arb/model.py | 168 | 25 | 2 | 18 | 72 % | 25 | 100 % |
| arb/study.py | 97 | 15 | 0 | 8 | 53 % | 13 | 87 % |
| dynamics/elements.py | 344 | 35 | 7 | 16 | 46 % | 19 | 54 % |
| dynamics/maps.py | 516 | 25 | 6 | 9 | 36 % | 16 | 64 % |
| dynamics/model.py | 845 | 40 | 0 | 22 | 55 % | 31 | 78 % |
| tyre/linear.py | 38 | 20 | 4 | 5 | 25 % | 18 | 90 % |
| tyre/mf52.py | 820 | 50 | 0 | 22 | 44 % | 44 | 88 % |
| tyre/mf61.py | 1025 | 50 | 1 | 36 | 72 % | 45 | 90 % |
| **total** | | 1002 | 35 | 668 | 67 % | 856 | 85 % |

"no coverage" = mutants on lines no test executes; they count as survivors. By package, before → after: solver
60 → 83 %, geometry 78 → 96 %, outputs 75 → 91 %, forces 79 → 85 %, arb 68 → 85 %, the dynamics core 47 → 66 %, the
tyre models 52 → 89 %.

## Real bugs found

| # | Severity | Where | Bug | Evidence | Fix |
|---|---|---|---|---|---|
| 1 | Medium | `solver/newton.py`, `_lm` | A solve that starts, or lands after a Newton step, **exactly on a root where the Jacobian is singular** ended **NO_SOLUTION**, although Φ = 0 there. This is a lock-up root: the first LU pivot is exactly 0, so Algorithm N goes to LM. LM's converged test needed a previous small step. Every LM trial at a zero merit predicts no reduction, so each was rejected and the solve ended "LM could not reduce the merit function" at a residual of 1e-16. A start *near* the same root converged OK. | Haug Ex 4.3.1 at t = π/4 from x = cos t: NO_SOLUTION, `residual_inf` 1.1e-16. x² = 0 from 0: NO_SOLUTION. A Newton step landing exactly on a singular root: NO_SOLUTION. | **Fixed** d066f4f, refined 976b35c. A stationary point of the merit with ‖DΦ‖∞ ≤ tol_check is now returned as OK (`_finish` still checks the link checksum); NO_SOLUTION above it, as before. The 102 existing tests that reach the LM fallback pass. Test `test_a_start_exactly_at_a_lock_up_root_is_a_solution`. |
| 2 | Low | `model/corner.py`, `build_corner` | The docstring says the number of drivers must equal the mobility (2 with a rack), but nothing checked it. One driver on a rack corner built an under-determined system (m = n − 1). LM "solved" it to a least-squares point reported **OK**. The sweep then crashed with an IndexError deep in the velocity state, not the documented ValueError. Design files take their drivers from the user. | `build_corner(direct-acting example, drivers=("lower_ball_joint_z",)).sweep(...)`: IndexError at `solver/system.py:44`. | **Fixed** a0f8858: ValueError naming the degrees of freedom. Test `test_a_corner_needs_one_driver_per_degree_of_freedom`. The 201 existing tests that build corners with explicit drivers pass. |
| 3 | Medium | `arb/kinematics.py`, `size_bar_for_target` | Sizing a **bladed** bar for a wheel-roll target beyond what the two blades allow gave a negative torsion rate (1/K = 1/K_t + 2/k_b needs K < k_b/2). The code replaced it with ∞ and returned a bar labelled "sized for X N·m/deg", with a NaN diameter, that delivers only the blades' limit. An ARB study then reports an option that misses its own target. | Generic example bar, 25 × 4 × 90 mm blades at 30°: a 150 N·m/deg target gave 123.5 N·m/deg (82 %). | **Fixed** 2b02dad: ARBError giving the reachable limit, which the app reports as an input error. Test `test_sizing_with_blades_returns_the_target`. The 47 existing ARB tests pass. |

Each bug test fails on 83d364e and passes on the fix. The other 197 new tests pass on 83d364e as well: they pin
behaviour that was already correct.

Observations that are not bugs:

- **The dynamics map cache does not know the engine version.** `dynamics/maps.py:map_key` hashes the hardpoint file,
  the grid, the ARB geometry and `MAP_VERSION`, but not the code that builds the maps (the solver, the outputs, the
  map builder). The cache is in `~/.cache/suspkin/maps` (46 maps on this machine, shared by every worktree and
  branch). Only the STEP-import and visuals tests set `SUSPKIN_CACHE`. So a change to the kinematics engine reaches
  neither the dynamics tests nor users' runs until `MAP_VERSION` is bumped by hand. Mutation testing showed this
  directly: mutants of `build_axle_map` survive every dynamics test, because the maps come from the cache. The
  link-load influence cache (`dynamics/linkloads.py`) works the same way. Recommendation: put a hash of the engine
  sources (or the package version plus a build id) into the key, and point `SUSPKIN_CACHE` at a session directory
  in `tests/conftest.py` (a cold cache costs a few seconds per distinct car).
- `forces/generic.py`: when an arm itself carries a point load (an ARB drop link on a MacPherson lower arm), the
  "truss" pickup table falls back to the 'equal' split of the pivots' axial thrust, because two-force legs cannot
  carry an interior load. The fallback is labelled in `PickupForce.idealisation`. The same force booked on the
  upright at the joint gives truss legs instead. The perpendicular components and the totals agree.
- `dynamics.model.initial_state` spins the wheels at V/(R0 − static deflection), about 1.3 % off the MF effective
  rolling radius. Every caller (`place_car`, `build`, `rig`, `cli`, `validation`) then runs `static_equilibrium`,
  which sets Ω = V_cx/R_e exactly. So no run starts with slip.
- A free-rolling Fx at the contact patch reaches the upright without its spin moment (no bearing torque). So
  whole-corner moment balance holds only when Fx is a braking or driving force. This is the documented model, and
  the new equilibrium tests say so.

## Triage of the surviving mutants

**Real gaps, now killed by a new test** (188 of the 334 before-survivors), by module:

- `solver/constraints.py`: Jacobian blocks (one block of MixedDistance had a sign mutant that lived), γ terms,
  parameter derivatives, the unit normal of PointOnPlane, list coefficients of LinearDriver, default labels. Every
  constraint class is now checked against central differences of its own residual.
- `solver/newton.py`: step and quadratic ratios, pivot ratio and condition placards, Armijo backtracking
  (`alpha /= rho` lived), a step accepted at the last halving, the Garwick exit, the LM exits. Also: convergence
  needing both a small residual *and* a small step (`and → or` lived), and the NO_SOLUTION status.
- `solver/continuation.py`, `paths.py`, `rank.py`, `velocity.py`, `system.py`: SOFT/HARD placards, start-point and
  fractional stops, path derivatives (an even test function had hidden `s − h ↔ h − s`), rank of 1 × 1 and scaled
  matrices, the closed-form slider-crank velocity and acceleration, the assembled Φ_p and Φ_pp.
- `geometry/*`: the cancellation-free quadratic, double roots, tangent circles, near-collinear bases, the
  column-normalised condition number, the axis direction of `foot_on_axis`.
- `tyre/*`: every Magic Formula term on an invented tyre with all coefficients non-zero (closed forms at a load off
  nominal, slopes at the shifted origin, combined weights, Mx, My, Mz), every λ ≠ 1 through both transcriptions
  (numpy and the float closure), the MF 6.1 pressure terms, pressure reference and range warning, the
  carcass-stiffness relaxation, and the linear verification tyre.
- `outputs/*`: projected camber and toe of a known rotation; rates per wheel travel by the chain rule; the damper
  length rate; the rocker angle (two independent rocker points); the motion ratio and its derivative; the rigid twist
  reproducing every upright point's q′ and q″. Also the IC classification, the KRC height above the contact line, the
  transmission thresholds, per-side steering ratios and the left/right mirror rules.
- `forces/*`: point loads on the upright and on arms, the equilibrium self-check, the Morse & Starkey splits, the
  ASTM E1049 histograms, the mirrored wheel force state, the load-case vehicle validation.
- `arb/*`: blade, torsion and series rates, the lever equilibrium, the drop-link point load, its member length and
  the sign of its tension (from the link's end points), the sizing round trip, a shifted bar, the ARB study (sizing,
  lb/in springs, tube, option validation).
- `dynamics/*`: the one-step energy order catches the mass-matrix coupling `M[0:3, 3:6]` (its removal lived) and the
  factor 2 of the Coriolis term. Rodrigues is checked against `expm`. The downforce split checks the rear moment sign.
  Also: free rolling at the start, stop energy against stop force, the damper table, aero, brakes, the locked diff,
  Hermite maps on a synthetic cubic, mean steer and replay points.

**Still alive (146)**, by category:

| Category | Count | Where (examples) |
|---|---:|---|
| Equivalent: no input can tell the mutant apart | 69 | `<` vs `<=` at float equalities; `a − b → b − a` under an even function (`cos(atan(·))`, a square, a norm of a slice); the two roots of Points3S swapped (they are ±t about the base plane); any foot point on an axis line (`forces/generic.py:90`); `zip(range(4), three names)`; exact couples independent of the lever h (`structure.py:435`); defaults that every caller overrides (`_Base.m`, `Pose.iterations`, `reversals(gate=)`); keys that no MF 6.1 equation reads (`NOT_IN_61`) |
| Tuning: changes iterations or step sizes, not results | 18 | Newton: LM λ₀, the damping scale, the stall count, the inner-loop cap. Algorithm C: h₀, the shrink factor, the predictor coefficient. Finite-difference steps (`paths.py` h_fd, `arb/loads.py` h), iteration caps, the initial guess of the static equilibrium |
| Dead or legacy code | 19 | the base `Powertrain.wheel_limit`/`torques` (13) and `DamperTable._lookup` (3); `AxleMap.channel` and `CarMaps.axle_idx`; `MF52Tyre.width`, read only through `getattr(..., 0.2)`, while every test tyre is 0.2 m wide |
| Cosmetic: messages, labels, report fields | 8 | hint and message texts (`forces/structure.py:715`, `axle_loads.py:287`), a source label (`cases.py:236`), an iteration count in a report tuple, the map-build progress counter, the wheel spin angle (display only), the turn-slip warning |
| **Remaining gaps** (behaviour no fast test checks) | 32 | next section: the ARB (11: the coupled axle deflection, status and rate channels, single-axle studies), map building (6), placards of generic corners and of the axle structure (5), the vehicle model (4), six single paths |

## Dead or unreachable code

| Where | What | Proposal |
|---|---|---|
| `dynamics/elements.py:40-44` `DamperTable._lookup` | never called (the table uses `force`) | **remove** |
| `dynamics/elements.py:56-58` `DamperTable.low_speed_rate` | never called | **remove** |
| `dynamics/maps.py:282` `CarMaps.axle_idx` | set, never read | **remove** |
| `dynamics/maps.py:78` `AxleMap.channel` | never called | **remove** (or use it in the tests of the map layout) |
| `dynamics/elements.py:152-216` `Powertrain.wheel_limit`, `Powertrain.torques` | production builds `EVPowertrain` (`dynamics/powertrain.py`), which overrides both. Only `tests/unit/test_dynamics.py::test_powertrain_limits_and_power_cap` constructs the base class. Its traction control (lines 199-210) has never run. | keep for now: removing it would delete an existing test. Move that test to `EVPowertrain`, then remove. |
| `geometry/primitives.py:17` `triple_product` | exported in `geometry.__all__`, never used in the package (now tested) | keep (public helper) |

## Remaining risky gaps

1. **The map and link-load caches hide engine changes** (observation above). This is the gap that most weakens
   what the dynamics tests can show. Fix proposed; not applied, because changing the cache key and the test cache
   location is a decision for the maintainers (cold caches make the suite slower).
2. **The full-vehicle time loop beyond one step** (`dynamics/model.py` 78 %, `simulate.py`). Still alive: the drag
   pitching-moment arm (`pdr − r_cg`), whose effect is small because the example car's drag height is close to its CG
   height; the spin relative to the upright in the spin equation (`Ω − Ω_par ṡ`); the low-speed slip damping (VXLOW);
   the wheel-lock holding torques of `_hold`. The validation suite exercises them in runs of 30 s to 5 min. A fast
   test needs a power balance with drag and slip on. It was not written, for lack of time.
3. **Map building** (`dynamics/maps.py`: grid repair, rack-line trimming, the 1/m conversion of W_ss in the map
   rows). Hidden by the cache (gap 1), and the repair paths need a linkage that fails inside the grid.
4. **The coupled ARB axle deflection** (`arb/loads.py:deflected_axle_poses`): the Newton loop on the two wheel
   travels, its finite-difference Jacobian (a sign mutant lived), its default rack and its failure statuses. One
   integration test, on a file named after a car, reaches it.
5. **Placards of generic corners and axle structures** (`forces/generic.py:178, 404`, `axle_loads.py:280`,
   `structure.py:806`): the SOFT/LARGE_LOAD thresholds and the condition number behind them are not checked by any
   test that reaches a near-singular generic corner or axle.
6. **The rest of the ARB module.** The `arb_droplink_rate` channel, the ARB status channels when one side fails, the
   drop-link reach check and the body checks of other topologies (`arb/kinematics.py:89-90, 219, 282, 372, 482`);
   single-axle ARB studies and the study's load-case switch (`arb/study.py:56, 177`).
7. **Rarely used paths with small effects.** The 'points:' body attachment and one Form L grouping in generic loads
   (`generic.py:167, 325`). The deflected-pose condition of a load case (`cases.py:716`). The transmission angles of
   a model without a bump column (`transmission.py:259`). `driver_derivatives` without a factorisation passed in
   (`solver/velocity.py:72`). The NO_SOLUTION → SINGULAR_JACOBIAN relabel for non-finite residuals
   (`solver/newton.py:298`).

## New tests

All in `tests/unit/`: 200 tests, about 3 s together on this machine. The slowest is 0.4 s
(`test_steer_state_beyond_the_rack_travel_fails_cleanly`), so none needs a marker. They use only the reference
corners (`data/reference`), the generic examples (`data/examples`, including the generic FS car), and invented
coefficient sets written in the test. The shipped synthetic tyre is read only through the code's own reader.

| File | Tests | What |
|---|---:|---|
| `test_audit_solver_geometry.py` | 41 | Algorithm N exits and diagnostics, Algorithm C, paths, rank, velocity, oracle, sphere intersections, the driver count |
| `test_audit_constraints.py` | 55 | every constraint against finite differences of its residual |
| `test_audit_tyre.py` | 31 | MF 5.2 / 6.1 closed forms, slopes, λ factors, both transcriptions, pressure, the linear tyre |
| `test_audit_outputs.py` | 17 | wheel, axle, steering, motion, rigid-twist, transmission and side outputs |
| `test_audit_forces.py` | 22 | statics of the corner loads, Morse & Starkey, rainflow, load-case validation |
| `test_audit_arb.py` | 11 | bar, blade, lever, drop link, sizing, study |
| `test_audit_dynamics_model.py` | 17 | energy order, momentum, Rodrigues, downforce split, free rolling, corner maps |
| `test_audit_dynamics_elements.py` | 6 | stops, damper table, aero, brakes, locked differential |
