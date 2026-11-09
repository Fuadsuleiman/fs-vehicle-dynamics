# Independent review, phase 3 (clearance, CAD link, exports)

Reviewer's scope: branch `suspkin/phase3` at 5a3d21d. I read BUILD.md, s01, s02, the phase-3 build notes,
`docs/cad_link.md`, `docs/clearance_format.md`, D27–D28 and the design-studies and clearance reports. I then
checked the maths and the pushrod–rim claim with my own code. `scripts/review_phase3_check.py` uses suspkin only
to solve poses; the rim, spin axis, signed distance and steer angle are written there. The regression and
independent tests are in `tests/unit/test_review_phase3.py`. `pytest` from `suspkin/`: **719 passed, 10 skipped**
(was 680 + 10; 39 new tests).

## Findings

| # | Severity | file:line | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 9 | High | `reports/ulm019_clearance_study_b.md` "All pairs" and "Reading the tables"; `docs/build_notes_phase3.md` §5 (5a3d21d) | "No option is clear at full lock, and neither is the current car … −8.9 mm" overstates the evidence. The current car's −8.9 mm is at rack −25 mm, where the inner wheel is at **38°**. That is 2.9 mm of rack before the tie-rod toggle and 10° beyond the Setup sheet's 28° lock estimate. The text also says the barrel radius "drives every rim number", but it has no effect: the contact is at the inboard edge corner of the assumed rim. | Own script, section "Pushrod and rim" below. The value is reproduced independently (−8.8 mm; −8.87 mm at 20 001 samples). Clearance is −3.5 mm at ≤ 28° of steer, −1.6 mm at ≤ 25°, +7.0 mm at zero steer and full rebound. Barrel 127–150 mm: no change. | **Fixed** e782175: the statement is rewritten in the report generator, the regenerated report and the build notes (wording below). |
| 1 | Medium | `src/suspkin/cad/link.py:99` | Alias keys were upper-cased but their spaces were not turned into `_`, while CAD names were. So the documented alias `"Tie rod outer FL": F11` (`docs/cad_link.md`) could never match, and the import reported F11 missing. | `resolve_name("Tie rod outer FL")` gave `TIE_ROD_OUTER_FL`, not `F11`. | **Fixed** 6b51374. Test `test_alias_with_spaces_resolves`. |
| 3 | Medium | `src/suspkin/cad/link.py:249` | `_collect` used the first name that "resolves", trying the instance name before the part name. Any upper-case word resolves, so a CAD-generated instance name (`INST_7`) hid the part's `HP_LBJ`, and the import rejected the file with "point LBJ is not in the STEP file". It fails loudly, never silently. | Hand-written STEP fixture with generic instance names: REJECTED with 6 missing points. | **Fixed** 83c4727: a name carrying the hardpoint mark (alias, pattern, prefix, sheet ID) wins. Test `test_generic_instance_name_does_not_hide_the_part_name`. |
| 5 | Medium | `src/suspkin/export.py:117` | The damper-pot table's "compression from static" took the static length from `np.interp(0, z, L)`. With a bump range that excludes 0, this clamps to the first row. With `--bump 5 20`, damper travel read 0 at +5 mm of wheel travel. | Before: 0.000 at z = +5. After: 5.373, equal to the full-range table. | **Fixed** 79811e6: the static length comes from the design row, or from a design solve. Test `test_damper_travel_is_from_static_when_the_grid_excludes_zero`. |
| 6 | Medium | `src/suspkin/clearance/scene.py:106` | Several envelope values slipped through the checks. Non-numeric values (`wishbone: abc`, `required: {rim: abc}`) and a ragged `profile` raised a bare ValueError. A missing mesh raised FileNotFoundError. A NaN rim offset, NaN profile, negative rod-end diameter or negative `trim_mm` was **accepted**: NaN clearances, reported as "10 pairs below required". | CLI fuzzing (12 cases). | **Fixed** 960ec19: every number is checked as finite, then raised as EnvelopeError. 12 parametrised cases in `test_bad_envelope_values_are_envelope_errors`. |
| 7 | Medium | `src/suspkin/__main__.py:291` | The CLI crashed with a traceback on: a reversed or zero-step range, a missing YAML or STEP, an unreadable STEP file, a missing workbook, and an unwritable output. `--deg 40` on 5 rows wrote a meaningless fit and returned 0; `--deg -1` crashed. | 11 cases, each a traceback before the fix. | **Fixed** dba8956: ValueError and OSError become "input error", exit 1. Solver failures stay statuses. The fit degree must be < the number of solved rows. Test `test_cli_bad_input_is_an_input_error_not_a_traceback[0–10]`. |
| 2 | Low | `src/suspkin/cad/link.py:154` | With a `pattern:` set, a name was matched against the pattern first, so aliases were never reached. The module docstring gives the order as aliases, then pattern. | `resolve_name("LBJ centre")` gave None with a pattern. | **Fixed** 3daf4e0. Test `test_alias_is_tried_before_the_pattern`. |
| 8 | Low | `tests/unit/test_clearance_geometry.py:102, 163` | The two-sided tolerances against brute force are loose: 2.5 mm for random boxes and 1.5 mm for random rims. The one-sided checks (code ≤ brute force) are strict, so a missed closer point would still fail; an overestimated distance would not. | Own dense meridian reference: 155 segments, max deviation 1.1e-3 mm (reference sampling) and never above it. Random rotated boxes: 6.8e-4 mm. | **Mitigated** e493bf6: `test_capsule_rim_against_a_dense_independent_reference` (0.01 mm, including segments through the axis, the lip and the wall) and nine degenerate capsule cases. |
| 10 | Low | `docs/build_notes_phase3.md:158` | "The rim offset is the largest unknown." F01 is the rim mid-plane by the sheet's own note ("Rim / tyre axis, rim mid-plane"). The unknown that matters is the axial position of the inboard edge (width and flange thickness), then the lip radius. | Sensitivity table below. | **Fixed** in this commit. |
| 11 | Low | `reports/ulm019_design_studies.md:36, 55` | The brief calls the design-studies report "updated", but phase 3 did not change it: the last change is 3b03e33, in phase 2. It still says rim clearance "is not modelled and must be checked in CAD". | `git log -- reports/ulm019_design_studies.md`. | **Fixed** (follow-up): section 'Rim clearance (phase 3)' added from `scripts/ulm019_clearance_addendum.py` (the long design run is not repeated), the two sentences corrected in the report and its generator. |
| 12 | Info | `data/ulm019_front.yaml` (Setup: max rack ±30, "about 28° inner-wheel lock") | The sheet's rack limit and lock estimate disagree with the geometry. Rack −20 gives 27.0°, −25 gives 38.1°, −27.5 gives 48.6°, and the toggle is beyond −27.9 mm. The outer wheel reaches 29.8° at +30. A ±30 mm stop is not reachable on the inner side, so "full lock" is a steering-stop decision. Phase 2 noted the same. | Section 2 of the script output. | Note for the team |
| 4 | Info | `tests/unit/test_cad.py:34–46` | Is the round-trip gate circular? Its fixtures are written by `write_step` and read by `read_step`, so both sides go through OpenCascade. A placement bug in `_trsf` would still show: the expected values are composed in numpy. A shared OpenCascade convention would not. | A STEP file written as text (no OpenCascade on the writing side): 3 nesting levels, rotations about all axes, metres. Every point comes back at the numpy global coordinates within 1e-9 mm. The reversed composition order would be > 100 mm off, and a fourth branch at depth 1 is also right. Through `cad_import` in template mode, the Blundell points come back within 1e-9 mm. A missing point is rejected and nothing is written. | **Verified**: not circular. Fixture kept as `test_hand_written_step_*`. |

No issue found in these items (each checked):

- **Distance maths.** I wrote independent closed forms for capsule–capsule. The degenerate cases are all exact to
  1e-12 in either argument order: parallel (overlapping and disjoint span), collinear (overlapping and with a gap),
  anti-parallel touching, both and one zero length, crossing touching (0) and crossing cores (−(r₁ + r₂)). Random
  segment pairs, 30 % of them parallel, agree with brute force to 7e-15.
- **Other primitives.** Capsule–sphere and the capsule–box cases are exact: outside a face, an edge, a core through
  the box (−h − r), a core ending on a face (−r) and a point inside. Random rotated boxes match a dense SDF to
  6.8e-4 mm. For capsule–rim, a segment crossing the axis inside the barrel gives 95.000 exactly. A segment crossing
  the axis inboard, passing the lip corner, gives 14.100 exactly. Points in the barrel, inside the wall and on a
  radial ray through the lip are all exact. 300 random segments are never above the dense reference.
- **Sign.** Overlap is negative everywhere. For capsule–capsule, capsule–sphere and capsule–box the value is minus
  the core's penetration depth inflated by the radius.
- **Body attachment** (s02). The rim origin is the solved WC, and its axis is a = (WC − SP)/\|·\| times the spin
  sign. Its outboard sense is checked: a = (−0.005, 0.999, 0.033) at design, so camber −1.87° and toe as solved.
  The rim is therefore steered and cambered with the upright at every pose. The upright frame [a × z, a, z] is
  right-handed and rigid (the existing test, plus a check of the caliper composition C + Rᵀc and axes A·R). Links
  and rod ends are built from solved points at each pose. PO is on the upper wishbone (topology), trimmed against
  its own legs and not against the rim. The pushrod does not steer and the rim does: in the independent script the
  clearance changes from +7.0 mm at zero steer to −8.8 mm at 38°.
- **Units and Creo frame.** Mm against m and a mislabelled header are handled (existing tests). In workbook mode,
  the import reuses the xlsx importer's `_frame`, `_corner_doc`, `_add_derived` and `_import_checks`, with no
  duplicate conversion code. Duplicate names at different positions are rejected, and at the same position they
  give a warning (existing test, and a hand fixture at 1537 mm apart).
- **Exports.** The damper-pot inversion was checked against the solver: dz_W/dx = 1/MR from differences of the
  table (rtol 2e-3), and the fit slope at static is 1/MR. Rocker angle is from design (−4.82° at +5 mm, with or
  without 0 in the grid). Every header has the `# units:` line, and the s11 circularity warning is in all three
  files.

## Pushrod and rim

All numbers in this section come from `python scripts/review_phase3_check.py`, about 2 minutes. My sampling
(2001 points on the pushrod core) reads penetration up to 0.1 mm lower than the build's refined minimum.

**Where and what.** The pushrod is the capsule F13 (PO, on the upper wishbone) to F14 (PI, rocker), 373.6 mm long
and 16 mm in diameter. Its closest point to the rim is 45–53 mm from PO. In the rim's frame that point sits at
t ≈ −100 mm along the spin axis and ρ ≈ 162 mm from it. It is the **inboard edge corner of the assumed rim's inner
lip** (t₀ = −(177.8/2 + 12) = −100.9 mm, r = 161 mm). The barrel is never involved. As the wheel steers, the rim's
inboard lip swings past the pushrod, which stays with the wishbone. Rebound brings the pushrod's outboard end
lower and closer to the lip.

**Independent re-computation at the build's envelope.**

| car | report grid min (mm) | at bump, rack | wheel steer there | ≤ 28° steer, bump ≥ −20.6 | ≤ 25° steer |
|---|---|---|---|---|---|
| current | −8.8 | −20, −25 | +38.0° (inner) | −3.5 (rack +28, outer) | −1.6 |
| B0 | −1.7 | −20, +30 | −25.4° (outer) | −1.8 | −1.5 |
| B1 | −10.7 | −20, −30 | +40.8° (inner) | −2.0 | −1.4 |
| B2 | −1.0 | −20, +30 | −24.3° | −1.1 | −1.1 |
| B3 | −0.4 | −20, +30 | −23.4° | −0.6 | −0.6 |

At zero steer the pushrod clears the assumed rim by 12.0 mm at ride height and 7.0 mm at full rebound
(−20.6 mm, the sheet's damper limit).

**Is the pose reachable?** Bump −20 mm is inside the damper's rebound limit (−20.6 mm), and rack −25 mm is inside the
sheet's ±30 mm. But on the current car rack −25 mm turns the inner wheel 38°, close to the toggle (beyond −27.9 mm),
while the sheet's own estimate is about 28° of inner lock (rack ≈ −20.4 mm). The −8.9 mm therefore depends on a
lock the team does not intend. At the intended lock the assumed envelope still shows a small overlap (−3.5 mm at
the outer wheel, rack +28), but that is within the assumptions' own uncertainty.

**Sensitivity**, current car, one assumption changed at a time. Columns: the report's grid (up to 38°), ≤ 28° of
steer, ≤ 25° of steer.

| assumption | values → clearance (mm): report grid / ≤ 28° / ≤ 25° |
|---|---|
| barrel inner radius 127, 135, 140, 150 mm (10–11.8 in diameter) | −8.8 / −3.5 / −1.6 for all: **no effect** |
| lip inner radius 152, 155, 158, 161, 164, 167 mm | −11.9/−8.1/−6.3, −10.9/−6.6/−4.7, −9.9/−5.0/−3.2, −8.8/−3.5/−1.6, −7.8/−1.9/0.0, −6.4/−0.4/+1.6 |
| width between bead seats 6, 6.5, 7, 7.5, 8 in | +2.1/+7.4/+9.2, −3.5/+1.9/+3.8, −8.8/−3.5/−1.6, −13.0/−8.6/−6.9, −17.2/−12.6/−11.1 |
| flange thickness 6, 9, 12, 15 mm | −3.9/+1.6/+3.5, −6.5/−0.9/+1.0, −8.8/−3.5/−1.6, −10.8/−6.1/−4.1 |
| rim mid-plane offset from F01 −10, −5, 0, +5, +10 mm (+ outboard) | −15.4/−10.9/−9.4, −12.1/−7.8/−5.8, −8.8/−3.5/−1.6, −4.7/+0.8/+2.7, −0.3/+5.1/+6.9 |
| pushrod diameter 12, 14, 16, 19, 20 mm | −6.8/−1.5/+0.4, −7.8/−2.5/−0.6, −8.8/−3.5/−1.6, −10.3/−5.0/−3.1, −10.8/−5.5/−3.6 |

The result hangs on one number: how far inboard of F01 the rim's inner edge sits, e = w/2 + flange − offset. The
clearance changes by about 0.8 mm for each mm of e. The lip radius gives 0.3–0.5 mm per mm and the pushrod diameter
0.5 mm per mm. The barrel radius does not matter. The offset is not a free parameter: the sheet defines F01 as the
rim mid-plane, so only a CAD mistake there would move it.

**Minimum rim geometry for which the current car is clear**, as the largest inboard-edge distance e (mm inboard of
F01; the build assumes 100.9):

| pose set | lip radius 155 mm | 161 mm | 167 mm |
|---|---|---|---|
| report grid (to 38°): clear / 5 mm | 87.4 / 81.8 | 90.6 / 84.9 | 93.7 / 88.0 |
| ≤ 28° steer: clear / 5 mm | 93.2 / 87.3 | 96.8 / 91.0 | 100.4 / 94.6 |
| ≤ 25° steer: clear / 5 mm | 95.3 / 89.4 | 99.1 / 93.2 | 102.8 / 96.9 |

For example, with a 161 mm lip and the intended 28° lock, the current car is clear with a 13 × 6.5 in rim and
12 mm flanges (e = 94.6). A 13 × 7 rim is clear if its inboard flange is about 6 mm thick (e = 94.9). The 13 × 7 rim
with 12 mm flanges assumed in the build is not clear (e = 100.9). The car does not get the 5 mm requirement unless
e ≤ 91 mm.

**Verdict.** The geometry is right: with the assumed rim, the pushrod's outboard end passes inside the rim's
inboard lip at full rebound and large lock. The checker's −8.9 mm is reproduced independently. But the claim as
stated (a −8.9 mm clash "at full lock") rests on two choices that are not evidence about the car:

- a lock of 38°, which is near the toggle and not the intended lock;
- a rim inboard edge at 100.9 mm, which comes from assumed width and flange values.

Realistic values make the clash shrink to a few mm or vanish. **Revised statement**, now in the report and the
build notes: "Against the assumed rim, the pushrod (about 45–50 mm from F13) reaches the rim's inboard edge at full
rebound with large lock: −8.9 mm on the current car at rack −25 mm (38° of inner-wheel steer, near the toggle);
about −3.5 mm when limited to 28° of steer; +7 mm clear at zero steer. This is a flag to check in CAD, not a
demonstrated interference. It is set by the axial position of the rim's inboard edge (about 0.8 mm per mm), the
lip radius and the pushrod diameter, not by the barrel radius. With a 161 mm lip the current car is clear at
28° when the inboard edge is within about 97 mm of F01."
