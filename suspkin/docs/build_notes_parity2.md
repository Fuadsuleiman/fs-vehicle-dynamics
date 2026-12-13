# Build notes, parity 2: review fixes, axle ends in the vehicle, compliance on every topology

Branch `suspkin/general`, from db983f5 (the parity phase, reviewed in `docs/review_parity.md`). Section references
(s01 … s12) are to the team's Suspension kinematics theory reference; deviations D57–D60 are in
`docs/theory_deviations.md`. Every number below comes from a test named in the tables (run `pytest` from
`suspkin/`). The double wishbone is unchanged: no file under `tests/golden/` changed, and every double-wishbone
output of the reference cars, the generic FS car and ULM019 (sweeps with and without rack, clearance maps, the
checker, loads with envelope rows, the ARB, compliance and tolerance studies, the four-corner vehicle in heave, roll,
pitch and rack with gradients, the static roll split) is byte-identical to db983f5 after removing run metadata (the
report paths and run times, the checker's new `preset_source` key, and the input hash of the generic FS car's front
file, whose header comment changed).

## 1. Review findings

| # | Severity | Fix | Commit | Regression test (failed before the fix) |
|---|---|---|---|---|
| F1 | High | Live-axle propshaft reaction: T is the half-shaft torque on the wheel, +R F_x about +y, so m_x = −σ ΣT / i (−x for σ = +1); `propshaft_reaction_Nmm` quantity; D57. With the tyre loads fixed by the case, σ = +1 raises the right spring compression by \|m_x\| / s (333.3 N for 2 × 2000 N, i = 4, s = 900 mm) | 89737bd | `test_review_parity.py::test_f1_live_axle_drive_torque_reaction_sign_against_a_hand_free_body` (Panhard and four-link, σ = ±1: every member against a hand free body of the whole axle, the sign of m_x, the spring asymmetry) |
| F2 | Medium | ARB attachments resolve to the named body or are refused naming the corner's bodies: `arm` only on trailing / semi-trailing arms, `strut` / `knuckle` only on a MacPherson, `points:A,B,C` on one rigid body | d838562 | `test_f2_carrier_alias_on_the_wrong_topology_is_refused_by_name`, `test_f2_attachment_resolves_to_the_named_body`, `test_f2_points_on_two_bodies_are_refused` |
| F3 | Medium | A twist-beam `points:A,B,C` bar: the right drop link is mirrored onto the right half (`*_L` → `*_R`), refused across halves or without a mirror partner | d838562 | `test_f3_twist_beam_arb_points_use_the_correct_half_closed_form_roll_stiffness` (dθ_tw/dφ and K_φ against the semi-trailing closed form to 1e-9, v_D,z left = −right), `test_f3_…_refused` |
| F4 | Medium | Axle files take an `arb` block; its K_bar (dθ_tw/dφ)² is in `axle_roll_stiffness`, `axle_from_axle_file` and `mixed_roll_split`; its drop-link forces act on the axle in `axle_loads`, with the bar reactions as chassis pickups | dfeea97 | `test_f4_axle_file_arb_enters_the_roll_stiffness_and_the_mixed_roll_split` (K_bar (2 y_D / r)², 1e-9), `test_f4_axle_arb_drop_link_loads_by_virtual_work`, `test_f4_axle_arb_block_errors_are_named` |
| F5 | Medium | Review #10 fixed: the bad cars re-made minimal from the clean car (the tie rod moved with the arms and bump steer re-zeroed; scrub by a wheel offset; the transmission car by the rocker arm angle with the damper stroke that near-toggle motion ratio needs; the ground-crossing car with the TRI move and converging arms), run with every check; `BAD_COFIRE` holds the allowed severity and the physics; the intended check is asserted to be the highest-severity finding (`BAD_OUTRANKED` would name an exception: none). The axle bad cars likewise (`AXLE_BAD`) | fff0e1e, 64d7fae | `test_diagnostics.py::test_bad_car_with_all_checks_fires_only_declared_checks` (22 cars), `test_cofire_declarations_name_real_checks`, `test_axle_bad_cars_with_all_checks` (8 of the old cars fail the new ranking assertion) |
| F6 | Medium | Leaf rate inputs by the standard (Bhandari §10.17 / Shigley) form: `graduated_leaves_incl_master` (master + graduated, ≥ 1) and `extra_full_leaves` (≥ 0), whole numbers; the old keys refused as ambiguous; optional U-bolt `clamp_length_mm` × `clamp_factor` (default 2/3) off the span; D52. No worked example is in the theory notes, so the test uses the standard formula by hand and Castigliano | e3cdaee | `test_f6_leaf_counts_follow_the_standard_form_master_in_the_graduated_group` (master + 1 extra + 3 graduated = 11: 77.3461 N/mm for L 1000, b 50, t 8), `test_f6_leaf_clamp_length_shortens_the_effective_span`, `test_f6_leaf_inputs_are_validated` |
| F7 | Medium | `build_scene` and `pair_distances` resolve the car's rim (`resolve_rim`): no silent 13 in rim; a rim pair without a wheel spec is `RimNotChecked`; a design `min_clearance` to the rim without a wheel spec is a `DesignInputError` naming the missing wheel spec (CLI: "input error: … needs a rim") | bd52e1c | `test_f7_pair_distances_and_build_scene_never_use_a_silent_generic_rim`, `test_f7_the_rim_comes_from_the_wheel_spec_in_pair_distances`, `test_f7_design_min_clearance_to_the_rim_without_a_wheel_spec_is_a_named_input_error` |
| F8 | Low | Bump-steer remedies per topology (the pivot axis on trailing arms, the toe link on multilinks, TRI / TRO on a MacPherson); a trailing-arm swing-arm remedy; a topology without an entry gets generic text, never the double-wishbone parts | cc164f0 | `test_f8_every_remedy_names_the_topologys_own_parts`, `test_f8_semi_trailing_bump_steer_finding_names_the_pivot_axis` |
| F9 | Low | A deflected case without spring rates names the missing rates and the key (axle springs by name; a corner axle) | be28653 | `test_f9_deflected_axle_case_without_spring_rates_names_the_missing_rates`, `test_f9_deflected_corner_case_without_a_spring_rate_names_it` |
| F10 | Low | `mixed_roll_split` applies the s05 margin rule: `stiffness_margin`, no gradient at ≤ 1, a warning below 2 | b614022 | `test_f10_mixed_roll_split_applies_the_s05_stiffness_margin_rule` (margins 5, 1.5, 0.8) |
| F11 | Low | Tests strengthened: the deflected axle springs = F₀ + k(ℓ₀ − ℓ) asserted; the rear roll stiffness from the curvature of the elastic energy over solved poses (1e-4) and the gradient as the fixed point of the roll-moment balance; the multilink instant kingpin against a finite-difference carrier rotation (1e-6 deg) and the toggle angle by hand; a hand 7 × 7 free body of the Watt's linkage (1e-8); the propshaft sign (F1) | b614022 | `test_parity_axle_loads.py::test_axle_load_cases_and_csv`, `test_parity_vehicle.py::test_mixed_car_roll_split_and_gradient`, `test_parity_multilink_steer.py::test_multilink_on_a_rack_steers_and_reports_an_instant_kingpin`, `test_review_parity.py::test_f11_watts_linkage_against_a_hand_free_body` |
| F12 | Low / info | ULM019 has no wheel spec, so its rim is not checked (D53). Decision: no rim is added to the team's car file (there is no rim drawing in `Team/`; an assumed rim in the car file would be the silent assumption D53 removes). The ULM019 clearance studies name their assumed rim explicitly (`studies/ulm019_envelope.yaml`), and the checker warns that the rim cannot be checked | (docs) | `test_parity_clearance` (rim missing → not checked), `test_f7_…` |
| F13 | Low | `template` writes `vehicle.category` only when chosen (`--category fs | club_race | road`; null plus a "choose" note otherwise); the wizard marks a `--defaults` category; the checker reports `preset_source` and says when it used the default fs preset (table, markdown); `vehicle_from` docstring: μ is +inf (not NaN) without a friction check | 51844d3 | `test_f13_template_does_not_set_the_category_silently` |
| F14 | Low | Strut bending labelled at the point SL (the clamp only when SL is the clamp); the coaxial spring stated (an offset or inclined spring cannot be represented); a non-numeric axle point reported once; the stale count corrected (1152 passed, 10 skipped at db983f5, `build_notes_parity.md` §11); new quantity channels described | fab3f6a | `test_f14_non_numeric_axle_point_is_reported_once`, `test_f14_strut_bending_is_labelled_at_sl_and_the_spring_is_coaxial` |

## 2. Gaps closed (TOPOLOGIES gap list, in the order asked)

### 2.1 Axle ends inside the four-wheel vehicle (gap 3; c610e56; D59)

* `build_vehicle(front, rear)` takes an axle file at either end (`vehicle.axle_end.AxleEnd`: the axle model in the
  body frame by the two files' frames). `solve_motion` / `motion_sweep` solve it at every grid point on the vehicle's
  fitted ground and reference point (both wheels on the plane by the s06 contact driver, stepped from the
  neighbouring grid point), then the axle's own pose and `axle_outputs`.
* `pose_channels`: the axle's wheels as corner channels (`RL.camber_deg`, `RL.toe_deg`, `RL.steer_deg`, wheel centre,
  disc contact point, bump, half-track change, recession, and d(camber, toe, steer)/d(heave, roll, pitch) by central
  differences of re-solved ends), the axle's channels as `rear.axle.*` and its roll centre as `rear.krc_*`; the
  wheelbase per side and the roll axis of the mixed car. The rack steers the corner end only.
* Static roll split of a mixed car (`vehicle.static.roll_stiffness`): the axle end by the s05 general form of its
  model (springs, beam, ARB); the app's vehicle run with `roll_stiffness`; `run_loads` with axle files in the
  project's `corners`; the checker on a mixed project (corner and axle checks; the vehicle checks reported as not
  applicable, with the reason).

| Test (`test_parity2_vehicle.py`) | Reference | Result |
|---|---|---|
| the axle end in the vehicle, 6 motions (heave ±, roll ±, pitch, combined) × MacPherson + twist beam and double wishbone + four-link | `axle_end_pose` of the axle file on its own about the same reference point | camber, toe, wheel centres, heave, roll, track change to 1e-7; both contact points on the ground plane to 1e-7 mm |
| the corner end of the mixed car | the same front in a four-corner vehicle (generic FS rear) | every FL / FR channel (gradients included) to 1e-9 |
| heave × roll grid of the mixed car | its own grid by central differences; the rack | RL camber per roll to 2e-3; the rack leaves the axle alone (1e-12) |
| static roll split of a mixed car | `axle_from_axle_file` and `mixed_roll_split` | K_φ rear 1e-12, share 1e-9, gradient 1e-6 |
| app (vehicle run with roll stiffness, `run_loads`, checker) on a mixed project | — | OK; `RL+RR` rows next to the corner rows; axle and corner checks run |

### 2.2 Compliance for every topology (gap 1; 107bb88; D58)

`compliance.generic`: the compliant-element assembly built from any topology's own constraint system (module
docstring). `GenericCompliantCorner` has the `CompliantCorner` interface, so the compliance study, the Maxwell–Mohr
ranking, the required stiffness and the 6 × 6 run unchanged on MacPherson, multilink and trailing arms;
`AxleCompliance` does solid axles and twist beams per wheel (the right wheel's response to a left-wheel load is the
coupling, `_R` coefficients). `compliance.study` dispatches by topology and takes axle files.

| Test (`test_parity2_compliance.py`) | Reference | Result |
|---|---|---|
| 6 × 6 Cartesian compliance, 7 corner examples and both wheels of 5 axle examples | Maxwell reciprocity | symmetric to 1e-9 relative; positive semi-definite |
| Maxwell–Mohr shares | the linear toe response | sum to it to 1e-7 |
| rigid limit, 12 examples | every stiffness × 1e6 | the deflection / 1e6 to 1e-5 |
| MacPherson tie rod, five-link link, four-link toe link (one elastic link, all else rigid) | λ = F·v_P / k from the kinematic model's own velocity per unit link length | link force 1e-7, Δtoe 1e-6 |
| four-link solid axle, one elastic locator | the same, heave and roll held | both wheels' Δtoe 1e-6 |
| twist beam, the left spring elastic, the right wheel held | k ℓ'² λ = F_z v_Pz from the heave and roll columns | wheel-centre rise and spring force 1e-7 |
| trailing arm, a single bush at P1 | the arm's rotation about the rigid pivot P2: a hand 5 × 5 KKT system | rotation 1e-7, Δtoe 1e-6, bush force 1e-7 |
| compliance study on a MacPherson front and a Panhard rear | — | coefficients, ranking, 6 × 6 |

### 2.3 Axle-level clearance and design from targets (gaps 2 and 4; 591f45e; D60)

* `clearance.axle.axle_clearance_sweep`: the axle tube, every locator, the Panhard rod, the Watt's rods and crank, the
  leaf links, a twist beam's arms and cross beam, both rims (from the axle file's `wheel.rim_preset` / `wheel.rim`,
  never a silent rim) and the envelope's chassis items over heave × roll; `python -m suspkin clearance AXLE.yaml`
  and `run_clearance` on an axle end.
* `design.axle`: axle points against any axle output over heave × roll poses (value, values, hold), with
  min-clearance inequalities; `python -m suspkin design` on a problem whose `hardpoints` is an axle file.

| Test (`test_parity2_axle_clearance_design.py`) | Reference | Result |
|---|---|---|
| the four-link tube under a chassis box in heave and roll | by hand: 420 − (300 + h) − 37.5; in roll the common perpendicular of the box edge and the tilted core | 1e-6 mm |
| rims from the wheel spec; no rim without one; a rim pair without one | — | named `RimNotChecked` |
| CLI and app clearance on axle files | — | heave × roll maps |
| the Panhard axle-end height to a roll centre 30 mm higher | the written file re-loaded and re-solved on its own | within the 0.2 mm tolerance |
| the same with two variables and an active clearance constraint | — | constraint met, target met |

### 2.4 Steered solid axle (optional): not done

Listed in `docs/TOPOLOGIES.md` ("Remaining gaps").

## 3. Merge of `suspkin/validation`

`git merge origin/suspkin/validation` (1b417ee, built from the older general branch): no conflicts (the branch only
adds files: `suspkin/validation/`, `tests/validation/`, three scripts, `docs/build_notes_validation.md`,
`reports/validation_public_sources.md`). Merge commit dd4a706. `tests/validation/`: 63 passed, 4 skipped (the Chrono
curve comparisons, pending PyChrono), unchanged. `scripts/validation_public_sources.py` prints output identical to
the validation branch's own run (every validation number reproduces): the rim (D53) and μ (D56) changes do not
touch the validation cases, so no validation test needed an update.

## 4. Remaining gaps

1. The tolerance stack-up on an axle file.
2. A steered solid axle.
3. Axle-level clearance as a checker check (the sweep, CLI and app run it).
4. Ball joints rigid in the generic compliance assembly.
5. No pitch centre for a vehicle with an axle end.

## 5. Tests

`pytest` from `suspkin/`: see §6. New files: `test_review_parity.py` (F1–F14), `test_parity2_vehicle.py`,
`test_parity2_compliance.py`, `test_parity2_axle_clearance_design.py`; extended `test_diagnostics.py` (bad cars),
`test_parity_axle_loads.py`, `test_parity_vehicle.py`, `test_parity_multilink_steer.py`, `test_clearance.py` (the
design clearance test names its rim, F7) and `test_review_general.py` (#9: an axle file is now a vehicle end; the
single-corner analyses still refuse it, with the new message).

## 6. Counts

`pytest` from `suspkin/` (serial, after the merge): **1323 passed, 14 skipped, 0 failed** (7 min 51 s). The 14 skips
are the 10 of the parity phase (reference cases not computable, core-suite rows not applicable to a double wishbone)
and the 4 pending Chrono curve comparisons of `tests/validation/`. Before this phase: 1152 passed, 10 skipped
(db983f5). `tests/validation/`: 63 passed, 4 skipped. Note: `tests/unit/test_clearance_geometry.py` draws from a
module-level random generator, so its sample depends on the test order under `pytest -n` (pytest-xdist); the serial
run is the reference.

## 7. Parity 3: the five remaining gaps closed

Same branch, from fbfd9aa. Tests in `tests/unit/test_parity3_gaps.py`; deviations D61–D64. The double wishbone path
is untouched (no file under `tests/golden/` changed).

| Gap | What | Reference (test) |
|---|---|---|
| 1. Tolerance on axle files | `tolerance.axle_stack_up` / `axle_monte_carlo` / `run_axle_tolerance` (the `suspkin.tolerance/1` file with axle point names, `AXLE_UNITS` outputs, travel in `heave` mm, `roll` deg, `steer` mm); worst case, RSS, shares, allocation and the reports of the corner machinery; S by central differences of re-built axles (D64); `run_tolerance` / the CLI dispatch on an axle file | Panhard axle, ±0.01 mm on 42 coordinates, 300 samples: √3 σ_MC = RSS within 4 standard errors of a sample σ, W ≥ RSS (and ≤ √n RSS), linearisation error < 1 % of W |
| 2. Steered solid axle | `topology.steering`: knuckles on axle-fixed kingpins, track rod, drag link from a slider (driver `steer`); `steer_deg_L/R`, `steer_axis_track_mm`, `ackermann_pct` (s04); Grübler 3 = numerical rank | the trapezoid four-bar closed form for δ_R(δ_L) to 1e-8°, the s04 % Ackermann by hand to 1e-9, the s04 signs (δ_L = −Δtoe_L, inner wheel steers more), the mirrored axle (drag link on the right) to 1e-9, track rod and drag link in the clearance scene, named errors |
| 3. Axle clearance in the checker | `axle.clearance` (7th axle check) over the check travel; no wheel spec = the "rims not checked" warning; bad car `AXLE_BAD["axle.clearance"]` (lower links 120 mm outboard into the rims): critical, the highest and only finding | `test_parity3_gaps`, `test_diagnostics.py::test_axle_bad_cars_with_all_checks` (the clean four-link now carries a road 16 in rim) |
| 4. Ball joints in the generic assembly | `CompliantSpec.generic_ball_joint` (from `ball_joints` when given): arm ball joints split into M@arm and M with a 3 × 3 spring (D61); rigid by default | rigid limit k × 1e4, 1e6, 1e8 (error ≤ 50/k of the twist) on MacPherson, two multilinks, trailing arm (no joint); 6 × 6 symmetric to 1e-9 |
| 5. Pitch centre with an axle end | `pitch_centre_{left,right}_*` of a mixed car: the axle wheel's heave line through its SVIC (D62) | a symmetric four-link rear: the side-view link intersection by hand (1666.67, 316.67 mm) = `rear.axle.svic_*_L` to 1e-6 mm; the pitch centre on the hand rear line and on the front corner's SVIC line |

Remaining: a steered axle is kinematics only (no steering loads; a vehicle's rack does not drive an axle end's drag
link; no pitman arc); generic ball-joint bores along +z; the twist beam's shear centre stays rigid.

Counts: `pytest` from `suspkin/` (serial): **1333 passed, 14 skipped, 0 failed** (1332 + 1 in the full run; the one
failure, the duplicated-link mobility bad car whose twin links now also show as an `axle.clearance` clash, was declared
as a co-finding and `test_diagnostics.py`, `test_parity3_gaps.py`, `test_app.py` re-run green: 84 passed). Before:
1323 passed, 14 skipped. New: 9 tests in `test_parity3_gaps.py` and the `axle.clearance` bad car.
