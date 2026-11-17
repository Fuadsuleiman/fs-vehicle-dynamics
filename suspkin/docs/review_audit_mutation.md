# Audit of the test suite: coverage and mutation testing

Scope: the engine `suspkin/src/suspkin`, branch `suspkin/audit-mutation` from `suspkin/dyn-integration` at 83d364e.
Question: how well do the tests guard the code? Method: branch coverage of the whole suite (one run), then mutation
testing of the numerical cores, one module at a time, against that module's own tests. Every surviving mutant was
triaged. Where it marked a real gap, a test was added that kills it, using a physical expectation (a textbook value,
a closed form, a symmetry, a conservation law or a finite difference), never the value the code returns today.

**Result.** Line coverage was already high (91.5 %, branches 81.0 %). The mutation score of the module tests was
not: **67 %** over 1002 sampled mutants of 35 core modules. Many lines were executed by tests that did not check
them. Typical cases: the Magic Formula terms whose coefficient is zero in the shipped synthetic tyre; every λ
scaling factor (all 1 in the tests); the Jacobian blocks of the constraint library (the solver still converges with
a wrong block); the rocker angle; the attitude update; the mass matrix of the full-vehicle model. With 345 new
tests in 9 files (all fast: the whole set runs in about 12 s) the score is **84 %**. Most mutants still alive are
equivalent. The audit found **three real bugs**, each fixed with a regression test (table below).

## Method

**Coverage.** One full run (`pytest --cov`, coverage 7.17.3, `branch = True`, `dynamic_context = test_function`):
1777 passed, 14 skipped, 83.5 min. Another audit shared the two CPUs, so the run took longer than the usual 36 min.
The per-test contexts recorded which tests execute each line. Those contexts chose the tests for each mutant.
"After" coverage is that run combined with a coverage run of the new tests alone. For the three files the fixes
changed (`solver/newton.py`, `model/corner.py`, `arb/kinematics.py`), the old run's line numbers were mapped onto the
new source with difflib. The full suite was not run a second time.

**Mutation tool.** A small AST mutator of my own. mutmut and cosmic-ray would have rerun a 36-minute suite, or
needed per-module configuration, for every mutant. The mutator is about 450 lines and is kept outside the
repository. It parses one module and enumerates mutation points:

- flipped signs: unary minus dropped, `a − b` → `b − a`;
- swapped operators: `+ ↔ −`, `* ↔ /`, `** → *`, `// → *`, `% → //`, and the same for `+=`/`−=`, `*=`/`/=`;
- comparisons negated (`< → >=`, `== → !=`, `is → is not`, `in → not in`) and boundaries (`< ↔ <=`, `> ↔ >=`);
- `and ↔ or`, `not x → x`, `break ↔ continue`;
- off-by-one and changed constants: integer `n → n + 1`, float `x → 2x` (0 → 1);
- removed lines: assignments to attributes and subscripts, augmented assignments, call statements → `pass`.

Docstrings, `raise`/`assert` statements, warnings, logging, f-strings, annotations and `__all__` are skipped.
Tolerances below 1e-4 are skipped too, because doubling one is equivalent by design. So is `a − b → b − a` inside
`norm()` or `abs()`. Each mutant is applied to a copy of the source tree. It is run in a forked pytest process
(numpy and scipy imported once) with `-x`. A run counts as killed when a test fails, the run times out, or the
module cannot even be imported.

**"That module's tests".** For each mutant: the tests whose coverage context executed one of the mutated lines,
restricted to test files that name the module's package (`suspkin.solver` for `solver/newton.py`), fastest first,
up to 20 s of measured test time. For lines that run at import (class defaults, signatures), every test that
reaches the module was used. The budget leaves out the slowest validation runs (the 3 s energy simulation, the
lap simulations). So a survivor here is a mutant that **the module's fast tests** do not catch. Spot checks show
some of the slow tests catch a few of them. The new tests were written to catch those mutants in about a second
instead (for example `test_one_step_energy_change_is_second_order`).

**Sampling.** Seeded random samples per module: every mutant of the small modules, 15–60 of the large ones (8521
mutants in the 35 modules, 1002 run). "After" re-runs each surviving mutant with the new tests added. Two modules
had their code changed by a fix (`solver/newton.py`, `arb/kinematics.py`). For those, the "after" column is a fresh
sample of the same size from the fixed code.

## Coverage per package

<!--COVERAGE_TABLE-->

Numerical cores first, then io, diagnostics and cad, then app and server, as asked. The coverage gain is small by
design: this audit was about how strongly the tests check what they run, not about running more lines. The lines
the new tests add are the riskiest numerical branches listed in the next section.

## Uncovered code ranked by risk

Ranked by what a silent error there would do to a result. Risk 1 = a wrong number reported as valid; 2 = a wrong
status or a crash on a rare input; 3 = a message or report field.

| Risk | Where (before the audit) | What was not run | Now |
|---|---|---|---|
| 1 | `tyre/mf61.py:124-141` | relaxation lengths from the carcass stiffnesses (a 6.1 fit without PTY1) | tested: σ = K/C (Pacejka 2012 §7.2) |
| 1 | `tyre/mf52.py:139-143`, `mf61.py:224`, `mf52.py:235` | the effective radius without BREFF/DREFF/FREFF and without a vertical stiffness; the uncombined forces | tested against the closed forms |
| 1 | `forces/structure.py:319-321`, `forces/generic.py:166-170, 369` | a point load on the upright (Form B transfer) and on a generic arm | tested by statics (Varignon, whole-corner equilibrium) |
| 1 | `arb/kinematics.py:349-350` | sizing a bar with blades in series | tested; it was wrong (bug 3) |
| 1 | `solver/newton.py:301-303` | the Garwick round-off exit | tested with an exact power-of-two sawtooth |
| 1 | `dynamics/maps.py:326-328` | linear extrapolation of the corner maps beyond the bump grid | tested on a synthetic cubic map |
| 1 | `forces/rollcentre.py:298-301` | the 'equal' and numeric lateral splits of the Morse & Starkey half-vehicle | tested (axle equilibrium, sprung share on the chassis) |
| 1 | `dynamics/elements.py:173-210` | traction control and the load split of the *base* `Powertrain.torques` | not tested: production uses `EVPowertrain`, which overrides it (see dead code) |
| 2 | `geometry/tripod.py:30-37, 83, 90` | degenerate quadratics, coincident circles | tested |
| 2 | `solver/newton.py:291, 313` | plain-Newton zero pivot, line-search failure without LM | tested |
| 2 | `solver/oracle.py:125` | the oracle with the damper on the upright | tested |
| 2 | `outputs/wheel.py:43` | the contact point with a vertical spin axis | tested |
| 2 | `outputs/axle.py:212`, `outputs/steering.py:103` | failed roll and steer states (NaN fill) | tested |
| 2 | `dynamics/maps.py:93-101, 152-206` | filling grid points that did not solve, trimming rack lines that never solve | **still untested** (needs a linkage that fails inside the map grid) |
| 2 | `dynamics/simulate.py`, `dynamics/linkloads.py` (40 and 42 lines) | event and failure paths of the time loop and the link-load recorder | **still untested** |
| 3 | `dynamics/cli.py` (114 lines), `dynamics/sweep.py` | CLI wrappers and parameter sweeps | not in scope |
| 3 | `server/` (714 lines), `cad/` (679 lines) | mostly error and UI paths | not in scope (lowest priority as asked) |

## Mutation scores per module

<!--MUTATION_TABLE-->

"no coverage" = mutants on lines no test executes (counted as survivors in the score). The after score of the
remaining survivors is mostly equivalent mutants (next sections). By package, before → after: solver 54 → 91 %,
geometry 78 → 94 %, tyre 52 → 86 %, outputs 76 → 92 %, forces 80 → 87 %, arb 71 → 79 %, dynamics core
50 → 55 % (see "Remaining risky gaps").

## Real bugs found

| # | Severity | Where | Bug | Evidence | Fix |
|---|---|---|---|---|---|
| 1 | Medium | `solver/newton.py`, `_lm` | A solve that starts, or lands after a Newton step, **exactly on a root where the Jacobian is singular** (a lock-up root: the first LU pivot is exactly 0, so Algorithm N goes to LM) ended **NO_SOLUTION**, although Φ = 0 there. LM's converged test needed a previous small step. Every LM trial at a zero merit predicts no reduction, so each was rejected and the solve ended with "LM could not reduce the merit function" at residual 1e-16. A start *near* the same root converged OK. | Haug Ex 4.3.1 at t = π/4 from x = cos t: NO_SOLUTION, `residual_inf` 1.1e-16. x² = 0 from 0: NO_SOLUTION. A Newton step landing exactly on a singular root: NO_SOLUTION. | **Fixed** d066f4f, refined 976b35c: a stationary point of the merit with ‖DΦ‖∞ ≤ tol_check is returned as OK (`_finish` still checks the link checksum); NO_SOLUTION above it, as before. The 102 tests that reach the LM fallback pass. Test `test_a_start_exactly_at_a_lock_up_root_is_a_solution`. |
| 2 | Low | `model/corner.py`, `build_corner` | The docstring says the number of drivers must equal the mobility (2 with a rack), but nothing checked it. One driver on a rack corner built an under-determined system (m = n − 1). LM "solved" it to a least-squares point reported **OK**. The sweep then crashed with an IndexError deep in the velocity state, not the documented ValueError. Design files take their drivers from the user. | `build_corner(direct-acting corner, drivers=("lower_ball_joint_z",)).sweep(...)`: IndexError in `system.py:44`. | **Fixed** a0f8858: ValueError naming the degrees of freedom. Test `test_a_corner_needs_one_driver_per_degree_of_freedom`; the 201 tests that build corners with explicit drivers pass. |
| 3 | Medium | `arb/kinematics.py`, `size_bar_for_target` | Sizing a **bladed** bar for a wheel-roll target beyond what the two blades allow (1/K = 1/K_t + 2/k_b needs K < k_b/2) gave a negative torsion rate. The code replaced it with ∞ and returned a bar labelled "sized for X N·m/deg", with a NaN diameter, that delivers only the blades' limit. The ARB study then reports an option that does not meet its target. | Generic example bar, 25 × 4 × 90 mm blades at 30°: a 150 N·m/deg target gave 123.5 N·m/deg (82 %). | **Fixed** 2b02dad: ARBError giving the reachable limit, which the app reports as an input error. Test `test_sizing_with_blades_returns_the_target`; the 47 existing ARB tests pass. |

Each test was checked to fail on the original code (83d364e) and pass on the fix.

Observations that are not bugs:

- `forces/generic.py`: when an arm itself carries a point load (an ARB drop link on a MacPherson lower arm), the
  "truss" pickup table falls back to the 'equal' split of the pivots' axial thrust. Two-force legs cannot carry an
  interior load. The fallback is labelled in `PickupForce.idealisation`. The same force booked on the upright at the
  joint gives truss legs instead. The perpendicular components and the totals agree. Readers comparing "truss"
  tables between such cases should look at the label.
- `dynamics.model.initial_state` spins the wheels at V/(R0 − static deflection), about 1.3 % off the MF effective
  rolling radius. Every caller (`place_car`, `build`, `rig`, `cli`, `validation`) then runs `static_equilibrium`,
  which sets Ω = V_cx/R_e exactly. So no run starts with slip.
- A free-rolling Fx at the contact patch is passed to the upright without its spin moment (no bearing torque). So
  whole-corner moment balance holds only when Fx is a braking or driving force. This is the documented model, and the
  new equilibrium tests state it.

## Triage of the surviving mutants

Every survivor was read. The categories:

**Killed by a new test (real gaps), by module.**

- `solver/constraints.py`: Jacobian blocks (a sign of one block of MixedDistance and others), γ terms, parameter
  derivatives, the unit normal of PointOnPlane, list coefficients of LinearDriver, default labels. Every
  constraint class is now checked against central differences of its own residual
  (`test_audit_constraints.py`).
- `solver/newton.py`: the step-ratio and quadratic-ratio diagnostics, the pivot ratio and condition placards, the
  Armijo backtracking (`alpha /= rho` lived), the Garwick exit and the LM exits.
- `solver/continuation.py`: the SOFT/HARD condition placards, start-point stops, sweeps with fractional stops.
- `solver/paths.py`: complex-step and finite-difference path derivatives (an even test function hid `s − h ↔ h − s`).
- `solver/rank.py`, `velocity.py`, `system.py`: rank of 1 × 1 and relative scales, the closed-form velocity and
  acceleration of the slider-crank, the assembled Φ_p and Φ_pp.
- `geometry/*`: the cancellation-free quadratic, double roots, tangent circles, near-collinear bases, the
  column-normalised condition number, the axis direction of `foot_on_axis`.
- `tyre/mf52.py`, `mf61.py`: every Magic Formula term on an invented tyre with all coefficients non-zero (closed
  forms at a load off nominal, slopes at the shifted origin, combined weights, Mx, My, Mz); every λ ≠ 1 through
  both transcriptions (numpy and the float closure); the MF 6.1 pressure terms, the pressure reference and range
  warning, and the carcass-stiffness relaxation.
- `outputs/*`: projected camber and toe of a known rotation, rates per wheel travel by the chain rule, the
  damper-length rate, the rocker angle (two independent rocker points), the motion ratio and its derivative, the
  rigid twist reproducing every upright point's q′ and q″, the IC classification, the KRC height above the contact
  line, the transmission thresholds, per-side steering ratios, and the left/right mirror rules.
- `forces/*`: point loads on the upright and on arms, the equilibrium self-check, the Morse & Starkey splits, the
  rainflow histograms of the ASTM E1049 example, the mirrored wheel force state, the load-case vehicle validation.
- `arb/*`: blade, torsion and series rates, the lever equilibrium, the drop-link point load and its member length,
  the sizing round trip.
- `dynamics/model.py`: the one-step energy check catches the mass-matrix coupling `M[0:3, 3:6]` (a removed line
  lived) and the factor 2 of the Coriolis bias term. The Rodrigues update is checked against `expm`. The downforce
  split checks the rear moment sign.
- `dynamics/elements.py`, `maps.py`: stop energy vs force, the damper table, aero, brakes, the locked diff, the
  Hermite maps on a synthetic cubic, the mirrored right corners.

<!--SURVIVOR_LIST-->

## Dead or unreachable code

| Where | What | Proposal |
|---|---|---|
| `dynamics/elements.py:40-44` `DamperTable._lookup` | never called (the table uses `force`) | **remove** |
| `dynamics/elements.py:56-58` `DamperTable.low_speed_rate` | never called | **remove** |
| `dynamics/elements.py:152-216` `Powertrain.wheel_limit`, `Powertrain.torques` | production builds `EVPowertrain` (`dynamics/powertrain.py`), which overrides both; only `tests/unit/test_dynamics.py::test_powertrain_limits_and_power_cap` constructs the base class. Its traction control (lines 199-210) has never run. | keep: removing it would delete an existing test. Mark the base methods as the interface, or move that test to `EVPowertrain`. |
| `geometry/primitives.py:17` `triple_product` | exported in `geometry.__all__`, never used in the package | keep (public helper); the branch signature computes its own triple product |
| `solver/constraints.py:72` `_Base.m = 0` | always overwritten in `__post_init__` | harmless |

## Remaining risky gaps

1. **The full-vehicle time loop beyond one step** (`dynamics/model.py` 68 %, `maps.py`, `simulate.py`). The
   module's fast tests run single steps or short rigs. The physics of whole runs (energy over 3 s, step steer, lap
   times) sits in validation tests of 30 s to 5 min, outside a per-mutant budget. Left alive: the drag pitching-moment
   arm (`pdr − r_cg`; the drag height is close to the CG height in the example car, so the arm is small), the spin
   relative to the upright in the spin equation, the low-speed slip damping (VXLOW), and the static-equilibrium
   internals. They need a slow test or a dedicated fast one (a power balance with drag on). Not written, for time.
2. **`dynamics/maps.py` grid repair** (filling points that did not solve, trimming rack lines). This needs a
   linkage that fails inside the grid; no fixture has one.
3. **The legacy `Powertrain.torques`** (see dead code): its traction control and load split are untested. That is
   harmless only while nothing constructs the base class.
4. **`arb/study.py`** (53 %): the lb/in conversion of the springs, the tube option, the option validation. Only one
   integration test runs it, on a file named after a car, which the audit did not reuse.
5. **`forces/generic.py` placards** (SOFT/HARD/LARGE_LOAD for non-double-wishbone corners): the thresholds are not
   checked by any test that reaches a near-singular generic corner.
6. **Slow-test dependence.** About a third of the mutants that the module tests miss in the dynamics core are
   probably caught by the slow validation suite (spot checks of the mass matrix and Coriolis mutants agree with the
   energy run). Mutation-testing the slow tests was not affordable on two shared CPUs.

## New tests

All in `tests/unit/`, 345 tests, about 12 s together on this machine. The slowest single test is 1.1 s
(`test_roll_state_beyond_assembly_is_a_failure_with_nan_outputs`). None needs a marker. They use only the reference
corners (`data/reference`), the generic examples (`data/examples`), invented coefficient sets written in the test,
and the shipped synthetic tyre data through the code's own reader.

| File | Tests | What |
|---|---:|---|
| `test_audit_solver_geometry.py` | 47 | Algorithm N exits and diagnostics, Algorithm C, paths, rank, velocity, oracle, sphere intersections |
| `test_audit_constraints.py` | 55 | every constraint against finite differences of its residual |
| `test_audit_tyre.py` | 33 | MF 5.2 / 6.1 closed forms, slopes, λ factors, transcriptions, pressure, linear tyre |
| `test_audit_outputs.py` | 19 | wheel, axle, steering, motion, rigid, transmission, side outputs |
| `test_audit_forces.py` | 25 | statics of the corner loads, Morse & Starkey, rainflow, load-case validation |
| `test_audit_arb.py` | 5 | bar, blade, lever, drop link, sizing |
| `test_audit_dynamics_model.py` | 16 | energy order, momentum, Rodrigues, downforce split, free rolling, corner maps |
| `test_audit_dynamics_elements.py` | 6 | stops, damper table, aero, brakes, locked differential |
