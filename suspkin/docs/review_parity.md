# Independent review: suspkin parity phase (0a600fd..db983f5, branch `suspkin/general`)

The reviewer did not see this code being written. Every claim in `docs/build_notes_parity.md`, `docs/TOPOLOGIES.md`
and D51–D56 was treated as unproven. No repo file was modified. All scripts and outputs are in this directory:
`scripts/indep_loads.py`, `scripts/twist_check.py`, `scripts/arb_probe.py`, `scripts/bad_cars.py`,
`scripts/dw_outputs.sh`, and `probe/`, `dw_base/`, `dw_head/`. Snapshots of both commits (made with `git archive`, so
no worktree metadata was added to the repo) are in `base_0a600fd/` and `head_db983f5/`.

## Summary

| Area | Verdict |
|---|---|
| MacPherson loads (strut force, side load, bending at SL, tie rod) | **Correct.** Matches the reviewer's own 7 × 7 knuckle + strut free body at three poses, including two off-design poses with rack and a patch moment, to 1.2e-14 relative. The left and right results mirror exactly. |
| Solid-axle loads (four-link, Panhard, Watt's) | **Correct for brake, lateral and vertical loads.** The reviewer's own Watt's free body (crank moment balance about its pivot axis, done by hand) agrees with suspkin to the printed 1e-3 N on every member and on the lateral chassis load. |
| Live-axle propshaft reaction | **Sign is reversed relative to its own documented convention (High, F1).** |
| Leaf rate | **Formula and factor correct.** It is the Bhandari / Shigley form. The n_f definition differs from the standard one (F6). |
| Twist beam G J / L and roll stiffness | **Correct.** The reviewer's semi-trailing-equivalent closed form for dθ/dφ (−2.869565) and the spring roll stiffness both agree to 5e-16. |
| ARB, axle bar (2 y_D / r) and corner bodies | **Correct**, with two silent wrong-attachment cases (F2, F3). |
| Instant kingpin | Definition (the steer screw axis with the spring locked) and the s02 sign formulas are correct: caster atan2(−u_x, u_z), KPI atan2(−u_y, u_z), scrub −d·y, trail d·x on the left template. |
| Mixed roll split | The s05 formulas (h₂, gradient) are correct. An axle-level end's ARB is never included (F4). |
| Double wishbone unchanged | **Holds numerically.** With base and head each run against its own `src`, the CSVs are byte-identical after path normalisation: sweeps of 11 DW files (bump, and bump × rack), ULM019 loads front and rear with envelope rows, ARB study, compliance study, tolerance. Golden files are unchanged (0 diff lines). The only differences are added metadata (`# rim: envelope`, `"extras": {}`) and the intended D53 checker change on ULM019 (F12). |
| Hygiene | 0 files changed outside `suspkin/`. No GPL text or data in `suspkin/`. Repo `git status` was clean after the reviewer's runs. |

## Test results

* `pytest` in the repo (`suspkin/`, head db983f5): **1152 passed, 10 skipped** (547 s). The commit message says 1140
  passed; the count is stale (F14).
* Head snapshot in scratch: 1116 passed, 45 skipped, 1 failed. Base 0a600fd snapshot in scratch, run against its own
  `src` via PYTHONPATH: 1014 passed, 45 skipped, 1 failed. In both, the failure is `test_ulm019_reports_are_current[arb]`
  and the extra skips are the team data under `Team/` that the snapshot does not have. Both are environment effects:
  regenerated from the repo, the ARB report is identical to the committed one.
* `scripts/parity_gate_summary.py` reproduces every number in the build notes.

## Findings

### F1 (High): live-axle propshaft reaction has the opposite sign to its documented `pinion_sense`
`src/suspkin/forces/axle_loads.py:129` and `:142` (docstring `:11`, `docs/loads_format.md` §parity, TOPOLOGIES).

`T_drive += EY·(d × fx_drive EX)` with d = P − C ≈ (0, 0, −R) gives T = −R·Fx. That is the tyre force's moment about
the wheel centre, which is minus the drive torque on the wheel. The docstring defines T as "the wheel torques about
+y". The code then sets `mx = −σ T / i = +σ R ΣFx / i`.

The reviewer's derivation runs as follows. Forward drive spins the wheels about +y, and the shafts put +R Fx about y
on them. σ = +1 is documented as "propshaft clockwise seen from the front", which is a spin vector along −x. The
propshaft therefore puts a torque of 2 R Fx / i along **−x** on the pinion, and so on the axle assembly. That is the
classic live-axle effect: it unloads the right rear wheel for a clockwise-from-the-front engine. suspkin applies
**+x**.

Reviewer's free body (`scripts/indep_loads.py`, Panhard axle, 2 × 2000 N drive, i = 4): with the reviewer's sign it
differs from suspkin by 30 %; with the opposite sign it agrees to 2e-5. suspkin reports +299 954 N·mm and the reviewer
gets −300 000 N·mm.

* **Failure scenario.** A user follows the documented convention for a conventional RWD live axle. The spring and
  locator loads come out with the left/right asymmetry mirrored: here ±245 N on each spring, about 10 % of the
  spring load. The FEA CSV is then silently wrong.
* **Why the tests miss it.** `test_live_axle_propshaft_reaction_by_virtual_work_in_roll` checks only that the applied
  m_x is carried consistently. It never checks its sign.
* **Fix.** Use T = +R Fx (that is, `−EY·(d × Fx EX)`) or flip the formula. Add a test that pins the sign with a
  hand-derived case, for example "σ = +1 drive: right spring compression decreases".

### F2 (Medium): ARB `attach: arm` (and `strut`, `knuckle`) silently means the wheel carrier on any topology
`src/suspkin/arb/kinematics.py:72` (`CARRIER_BODIES`), with `attachment_points` at `:75` onwards.

`arm` is documented as "a trailing arm". On a MacPherson and on a double wishbone it resolves to (WC, SP, CP), the
wheel carrier, as `scripts/arb_probe.py` shows. The DW error message even lists `arm`, `strut` and `knuckle` as valid
DW bodies.

* **Failure scenario.** A user writes `attach: arm` meaning the lower control arm. The bar is put on the knuckle with
  no message, so the lever ratio, the ARB roll stiffness and the drop-link loads are all wrong.
* **Fix.** Accept `arm` only on trailing and semi-trailing arms, and `strut` / `knuckle` only on a MacPherson.
  Elsewhere, refuse and name the topology's bodies.

### F3 (Medium): twist-beam ARB with `points:A,B,C` mirrors the right drop link onto the left half's points
`src/suspkin/arb/kinematics.py:359` (`mirrored_spec`) and `:374`.

`mirrored_spec` mirrors the coordinates but keeps `attach`, so the right drop link is rigid to the **left** half. In
roll, the reviewer measured v_D,z = 0.405 on the left and 0.0157 on the "right", where about −0.405 is expected
(`scripts/arb_probe.py`). The result is dθ_tw/dφ = 3.90 instead of about 2 × that lever's value, and K_φ is wrong by
about 4×, with `ok = 1`. The docstring says "'points:A,B,C' of either twist-beam half". TOPOLOGIES marks this
"partial, not verified", but the function returns the number with no warning.

* **Fix.** Map the point names `_L` → `_R` in the mirrored attachment (or require explicit right-half points), and
  refuse when no mirror exists. Add a twist-beam closed-form test.

### F4 (Medium): an axle-level end never includes an ARB in its roll stiffness; doc says it does
`src/suspkin/vehicle/axle_end.py:18` (docstring: "springs, leaf rates, beam torsion, ARB") and
`src/suspkin/forces/axle_loads.py` (`axle_from_axle_file` builds `Axle(..., None)` with no ARB).

`axle_level_arb` is never called by any run path (grep). TOPOLOGIES claims "ARB (lever, roll stiffness, drop-link
loads): yes" for solid axles, but `axle_loads` takes no point loads, so drop-link loads are not coupled for any axle.
The gap list mentions only the twist beam.

* **Failure scenario.** A four-link rear with a bar gets a roll split, LLTD and gradient without the bar, with no
  warning.
* **Fix.** Add an `arb` block to axle files and add `axle_level_arb` K_φ in `axle_from_axle_file`. Otherwise, correct
  the docstring and the TOPOLOGIES row to "kinematics only" and warn in `mixed_roll_split`.

### F5 (Medium): review #10 is declared, not fixed; 8 of 22 bad cars have their check outranked by a critical co-finding
`tests/unit/test_diagnostics.py:171`, BAD_COFIRE. `scripts/bad_cars.py` ranks the findings by severity.

The intended check fires on all 22 bad cars at the expected severity. But camber_recovery, ic_length,
roll_centre.height (each with a critical `clearance.clash`), scrub_radius (critical `damper.stroke`),
roll_centre.ground_crossing (critical bump steer and lateral migration), linkage.transmission (3 criticals),
bump_steer_linearity and tolerance.sensitive_points (critical bump steer and clash) are all *warnings* outranked by
criticals.

Several declarations describe real defects of the bad car rather than physics coupling: "raising the lower pivots
brings the lower rear leg to the tie rod" is an actual clash. The build notes say the lower-pivot cars move TRI so
bump steer is not critical, yet `roll_centre.ground_crossing` (line 65) was not given the TRI move and still fires
critical bump steer. The test does not constrain co-fire severity, and "(warning)" in a declaration is not enforced.

* **Fix.** Give the ground-crossing car the TRI move. Re-tune the bad cars so that no undeclared *critical* fires.
  Store the allowed severity in BAD_COFIRE and assert it. Assert that the intended check is the highest-severity
  finding, or declare the exceptions explicitly.

### F6 (Medium): leaf `full_leaves` / `graduated_leaves` meaning differs from the standard form
`src/suspkin/topology/stiffness.py:111`, D52.

The factor is correct. For half span l, k_half = E b t³ (3n_f + 2n_g)/(12 l³), so k = W/δ = 4 E b t³ (3n_f + 2n_g)/(3
L³). The reviewer re-derived it from δ_g = 6 P l³/(E n_g b t³) and δ_f = 4 P l³/(E n_f b t³).

In Bhandari §10.17 and the SAE design-manual form, n_g **includes the master leaf** (master plus graduated leaves form
the uniform-strength plate) and n_f is the number of **extra** full-length leaves. suspkin documents "full-length
leaves prismatic" with the default full_leaves = 1. A user who counts the master leaf as one of the full leaves gets
(3·2 + 2·3) = 12 instead of (3·1 + 2·4) = 11 for "master + 1 extra full + 3 graduated", which overstates the rate by
9 %. The span L is eye-to-eye, with no U-bolt clamp (ineffective length) correction.

* **Fix.** Name the inputs `extra_full_leaves` and `graduated_leaves_incl_master` (or document it), and add an optional
  clamp length.

### F7 (Medium): `pair_distances` / `build_scene` still use the generic fs_13in rim silently; design `min_clearance` gives a bare KeyError
`src/suspkin/clearance/scene.py:218`, `src/suspkin/clearance/check.py:150`, `src/suspkin/design/problem.py:485`.

`pair_distances(m, q, load_envelope(None))` on ULM019 (no wheel spec) returns `tie_rod~rim` 46.75 mm and so on
against the generic 13 in rim. This contradicts D53's "never a silent generic rim". `clearance_sweep` and the checker
call `resolve_rim`; these API paths do not. The design problem validates pairs without `resolve_rim` (generic rim),
then evaluates with it (no rim). `python -m suspkin design` with `min_clearance: rod_end_TRO~rim` on ULM019 printed
`input error: 'rod_end_TRO~rim'` (`probe/design`).

* **Fix.** Call `resolve_rim` inside `build_scene` (or in `pair_distances` and at `problem.py:485`). Raise a named
  error: "pair X~rim needs a rim: the corner has no wheel spec".

### F8 (Low): `steering.bump_steer` remedy names a tie rod on trailing arms
`src/suspkin/diagnostics/checks.py:277`.

`trailing_arm_dixon` and `semi_trailing_arm_dixon` get "raise or lower the inner tie-rod (rack) point…", but these
topologies have no tie rod. Their toe change comes from the pivot-axis sweep and slope. `swing_arm` has no
`trailing_arm` entry and falls back to the DW "upper/lower arm length ratio".

* **Fix.** Add per-topology entries for the bump-steer remedy and the trailing-arm `swing_arm` remedy.

### F9 (Low): deflected axle case without spring rates reports only "pose did not solve (INPUT_OUT_OF_RANGE)"
`src/suspkin/forces/axle_loads.py:371`, `:441`.

Every example axle run with the deflected default fails with this message (`probe/loads/*.log`); the cause is the
missing `vehicle.spring_rate_N_per_mm`. The corner path shows the same message.

* **Fix.** Return a message that names the missing rates.

### F10 (Low): s05 margin rule not applied in `mixed_roll_split`
`src/suspkin/vehicle/axle_end.py:124`.

The function returns NaN only when the denominator is ≤ 0. s05 requires reporting K_φ / (W_s h₂) and warning below 2.

### F11 (Low): tests that assert nothing or are tautological
* `tests/unit/test_parity_axle_loads.py:230`: "deflected: each spring force = static + k (ℓ0 − ℓ)" is a comment with
  no assertion.
* `tests/unit/test_parity_vehicle.py:97`: `Kr > 35.0 * 0.0`. The share and gradient assertions re-implement the
  code's own formula; only the overturning identity is independent.
* The multilink rack test asserts only `isfinite`.
* The Watt's linkage has no independent free-body test (the reviewer's passes).
* The propshaft test is sign-blind (F1).

### F12 (Low / info): ULM019 checker now reports no rim clash
`data/ulm019_front.yaml` has no wheel spec. At 0a600fd, `check` reported two criticals (lower_front~rim −2.4 mm and
pushrod~rim −5.9 mm at full rack). Now it reports a warning that the rim cannot be checked. This is per D53, but the
team's own car file should get a `wheel.rim_preset`.

### F13 (Low): μ sourcing (#13)
No hidden tool default: a cases file without μ, tyre or category is refused with a clear message (`probe/loads`).
However:
* `io/templates.py:60` writes `vehicle.category: fs` into every `template` file, so a road car started from a template
  silently gets μ 1.7 unless edited.
* The `vehicle_from` docstring says "leaves it NaN" but the code returns `inf` (`cases.py:219` vs `:227`).

### F14 (Low): minor documentation and messages
* The build notes and commit message give a stale test count (1140 against 1152 in the repo).
* "Bending at the knuckle clamp SL" is the moment at whatever point SL is. TOPOLOGIES allows SL to be "the lower
  spring seat", in which case the label is wrong.
* The spring is assumed coaxial with the strut, so an offset or inclined spring (the usual side-load reduction)
  cannot be represented. This should be stated.
* #14: a non-numeric axle point also produces a spurious follow-on "point 'P1' is not in points".

## Review fixes

| # | Verdict |
|---|---|
| #10 | Partially fixed: all 22 bad cars now run with every check and the co-firings are declared, but 8 are outranked by criticals (F5). |
| #11 | Mostly topology-correct. The MacPherson KPI, camber, RC and anti text is physically right (the reviewer checked the strut-perpendicular construction). Gaps: bump steer and trailing-arm swing arm (F8). |
| #13 | Fixed: no tool-wide μ. Template caveat (F13). |
| #14 | Fixed: coincident or collinear points, zero-length links, a spin axis under 1 mm and missing points are all named (`probe/axerr`). |

## Topology × analysis probe (`probe/`)

| Probe | Result |
|---|---|
| Loads CLI | Runs on all 14 examples. The no-damper corners (semi-trailing arm, five-link) are refused clearly ("mechanism … needs a spring/damper"). |
| Clearance | Runs on every corner topology. Axle files are refused with the #9 message. The real example clashes (four-link L1 against L2, Dixon 2-D toe link against the arm) are geometry, not a bug. |
| Tolerance | Runs on MacPherson, four-link and trailing arm (NA steering outputs on the trailing arm). |
| Design | Runs on the MacPherson toggle. An axle file is refused clearly. |
| Checker | Runs on every example with exit codes 0 or 2. |

TOPOLOGIES matches the observed behaviour except for the ARB rows (F2, F3, F4).
