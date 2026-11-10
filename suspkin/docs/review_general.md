# Review: suspkin as a general tool (branch `suspkin/general`, reviewed at 3cdc623)

Independent review of the general-tool phase: the topology library, the setup checker (`suspkin.diagnostics`), the
options libraries, the generic input path and the app/CLI layer. Every claim in `docs/build_notes_general.md`,
`docs/TOPOLOGIES.md` and deviations D47–D50 was treated as unproven. Each fix has its own commit and a regression
test in `tests/unit/test_review_general.py` that failed before the fix. Line numbers are at 3cdc623.

## Verdicts

| Area | Verdict |
|---|---|
| Topologies (MacPherson, multilink, trailing / semi-trailing, solid axle, twist beam, DW direct / pullrod) | **Correct.** Constraints and drivers are sound, Grübler equals the Jacobian rank on all 14 examples, and the redundancy detection is real. The reviewer's own solvers agree to 1e-13 on MacPherson, five-link and Panhard axle points, camber, toe and track, and to 6e-8 mm on the roll centre. |
| Double wishbone bit-for-bit | **Holds.** No file under `tests/golden/` changed since ebff343: the last regeneration is 4f0527d, an earlier phase. The DW `build_corner` path is untouched (one dispatch line), and every generalisation is a no-op for the DW (default keys). The review's own fixes are also no-ops for the DW. |
| Textbook verification | **Mostly against book data.** TC-DIX-10, TC-DIX-07, TC-DIX-06, TC-DIX-11 and TC-KNA-01 compare with the case values (part1/part2 YAML) as well as the reader scripts. Blundell §4.10 as a multilink was compared only with the DW code; the review adds a direct TC-BLU-01 (ADAMS) comparison, and it passes. Gillespie's roll axes are closed-form constructions, not book numbers, and are stated as such. |
| Setup checker | **Physics sound, with real gaps (fixed).** The clearance check never had the rim in its scene. The axle roll-steer explanation had the effect backwards. A typo in `--only` read as a clean car. The bad-car tests do not show that *only* the intended check fires (17 of 22 bad cars also trip other checks; see "Bad cars"). Thresholds are presented as defaults (thresholds.yaml header, "design-practice range"). |
| Hidden car constants | **None found.** The reviewer searched all 87 non-integer ULM019 coordinates and vehicle values in `src/**/*.py` and `src/**/*.yaml`: 0 hits. The grep test scanned Python only; it now also scans the library YAML. |
| Generic input | **Works.** X rearward / Z up / metres / offset origin round-trips through `convert --inverse`, `template` and `CAD_AXES` files to 1e-12. A left-handed frame cannot be written with forward/up codes (a proper rotation is built), but an explicit left-handed matrix was accepted silently (fixed). |
| App / CLI | New outputs are registered and serialise (`unregistered()` is empty, JSON round trip). The CLI did not crash on any of 13 bad inputs, but some messages were uninformative (fixed or listed below). |

## Findings

Severity: **High** = wrong result or a check that silently does not do what it says; **Medium** = an unsupported
case that fails unclearly, or a misleading output; **Low** = wording, docs, robustness.

| # | Severity | File:line (3cdc623) | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 6 | High | diagnostics/checks.py:579 | `clearance.clash` built `Envelope(required=…)` with no `rim_profile`, so **the rim was never in the scene**: only link-to-link pairs were checked, despite the doc ("links / rod ends vs the generic rim envelope"). Every car was also checked against the 13 in FS rim, whatever the preset. | The bad car "steering arm into the rim" (TRO z = 400) fired only `upper_rear~tie_rod`. After the fix it also fires `tie_rod~rim` −41.9 mm, `rod_end_TRO~rim` −44.9 mm and the wishbone legs against the rim at full lock; the clean car stays clean. | Fixed 324fb54: rim profile from the preset's `clearance_rim_preset` (fs_13in / race_17in / road_16in, overridable), named in the finding |
| 1 | Medium | forces/structure.py:249, clearance/scene.py:300, clearance/check.py:182, arb/kinematics.py:72 | DW-only analyses on another topology failed with `input error: 'UF'` (loads CLI and app, FEA, compliance, clearance), or `KeyError 'UBJ'` (an ARB on the "upright"). | `python -m suspkin loads macpherson… --cases …` printed `input error: 'UF'`; `clearance` on the semi-trailing arm printed `'LF'`. | Fixed 3aedf10: `TopologyNotSupported` "… is not supported for topology macpherson (supported: double_wishbone); use … link_loads" |
| 2 | Medium | sensitivity/hardpoints.py:103 | `tie_rod_toggle_angle` (the design "toggle" constraint, kingpin measure) read `UBJ`: any MacPherson or multilink design study with a toggle constraint failed. | `design` with `{type: toggle}` on the MacPherson example: `input error: 'UBJ'`. | Fixed 513dace: uses `model.steer_axis_keys` (LBJ→ST, virtual kingpin); NaN without an axis; the DW is unchanged |
| 7 | Medium | diagnostics/axle_checks.py:88 | `axle.roll_steer` explanation: "a rear axle that steers into the turn causes oversteer". This is backwards: steering towards the inside is roll understeer at the rear. The sign was not interpreted. | + = the axle steers left in a right-side-down roll (left turn), so it steers towards the inside. Dixon's Panhard axle (−0.26 deg/deg) is rear roll *oversteer*. | Fixed 5db921d: the title and explanation give roll under/oversteer from the sign and the axle |
| 4 | Medium | diagnostics/run.py:103, app/runs.py:625 | `check --only <typo>` (and `DiagnosticsRequest(only=…)`) ran nothing and exited 0 with an empty table: it read as a clean car. | `check macpherson… --only nonexistent.check` gave "0 checks run", rc 0. | Fixed 42553fc, 73ad5b8: `validate_check_ids`; input error naming the known ids |
| 3 | Medium | model/frames.py:63 | `frame_rotation` / `to_reference` accepted any 3×3 matrix: a left-handed CAD frame given as a matrix mirrored the car silently. Hardpoint files cannot name a matrix, only `CAD_AXES`, which is always proper. | `to_reference(…, diag(1, −1, 1))` returned the mirrored point. | Fixed 8bca71c: must be orthonormal with det +1; the message points to `convert --mirror` |
| 9 | Medium | model/hardpoints.py:486 | An axle file used as a vehicle end (project `corners`, `sweep`, vehicle run) said only "schema must be 'suspkin.hardpoints/1'" plus "corners must be a list": it did not say that axle topologies are not supported there. | `sweep solid_axle_dixon_panhard.yaml`. | Fixed 00f8c6a: names the gap and the commands that take the file |
| 10 | Medium | tests/unit/test_diagnostics.py:99; generic_fs_car/front.yaml header; build_notes §4 | "each test makes ONE deliberate change … and expects exactly that check to fire". The tests run `only=[cid]`, so they cannot show this, and it is not true: 17 of 22 bad cars also fire other checks (16 before the rim fix), often critical ones (table below). Usually this is physics (moving the lower pivots moves the RC, the anti and the bump steer together). Two cases are misleading: the `linkage.transmission` bad car also fails `assembly.range` (critical), and the `input.plausibility` bad car (WC z +100) fires a critical bump steer. | `scripts/review_general_bad_cars.py`. | Open, documented. The claim is reworded in the build notes; tightening the bad cars is left to the authors |
| 8 | Low | diagnostics/checks.py:386 | A pure trailing arm always got a *warning* "roll centre goes to infinity", with the remedy "shorter swing arms". The lines are parallel by design (s03 table: "rolled trailing arms"), so the remedy does not exist. | `check trailing_arm_dixon.yaml`. | Fixed cf1d186: info when the design FVIC is at infinity, as `geometry.ic_length` already does |
| 11 | Low | diagnostics/checks.py:329, 456, 476 | The remedies are worded for double wishbones on every topology: "shorten the upper arm" (camber recovery), "change the rocker arm lengths" (motion ratio), "upper/lower arm length ratio" (IC length). They are wrong for a MacPherson, a trailing arm or a direct-acting damper. | Reading. | Open |
| 12 | Low | diagnostics/run.py:69; build notes §4 | "no finding at all on its four corners": the symmetric partners are skipped (same points), so two corners plus the vehicle are checked (44 evaluated, 5 not applicable). This is correct behaviour; the wording is inaccurate. | `check generic_fs_car/project.yaml --json`. | Build notes reworded |
| 13 | Low | library/defaults.yaml:6 | The load-case tool default `mu: 1.7` (and the fs load-case preset 1.6 g / −1.6 g / 1.0 g / 3 g) equals the ULM019 study values. They are FS-typical, but `mu` is applied to any car whose case file omits it, a road car included. | Comparison with studies/ulm019_loads.yaml. | Open (stated tool default) |
| 14 | Low | diagnostics/axle_checks.py:33 | `build_axle` and `axle_sweep` are not wrapped: a geometric degeneracy surfaces as `input.load: LinAlgError: Singular matrix` (twist beam with the shear centre on a bush), not as a named axle finding. A non-numeric coordinate is reported as "point 'P1' is not in points". | Bad-input probes. | Open (no crash, unclear message) |
| 15 | Low | topology/axle.py:682 | The comment called the left wheel "outer" in a right-side-down roll; it is the inner one. The `camber_recovery` check itself uses the right sign. | s01: + roll = right side down = left turn. | Fixed 73ad5b8 (comment) |
| 16 | Low | tests/unit/test_library.py:118 | The grep test scanned Python constants only; the defaults now live in YAML. | Reading. | Fixed 7e76bb6: also scans `src/**/*.yaml` |
| 17 | Info | build notes §3 | "Blundell §4.10 as a multilink" was verified against the DW code only. | — | Added TC-BLU-01 against the ADAMS values: toe 1.8021 / 1.802, camber −2.3821 / −2.382, rise 164.506 / 164.506, half-track −39.133 / −39.133, strut 436.1032 / 436.1032 (f6b58f9) |

### Bad cars: other checks that also fire

All checks were run on each bad car with the fs preset, after the rim fix, using `python scripts/review_general_bad_cars.py`.

| Bad car for | Also fires |
|---|---|
| damper.stroke, motion_ratio.level, motion_ratio.progression, steering.ackermann, steering.bump_steer | nothing |
| assembly.range (rack 60 mm) | clearance.clash (critical: the wheel at 60 mm of rack) |
| anti.pitch | clearance.clash (critical) |
| compliance.steer_camber | steering.ackermann |
| geometry.caster | compliance.steer_camber, geometry.trail |
| geometry.trail | clearance.clash (critical), compliance.steer_camber |
| geometry.kpi | clearance.clash (warning), steering.ackermann |
| geometry.scrub_radius | damper.stroke (critical), steering.ackermann, steering.bump_steer |
| geometry.camber_recovery | anti.pitch, clearance.clash (critical), roll_centre.height, steering.bump_steer (critical) |
| geometry.ic_length | anti.pitch, clearance.clash (critical), geometry.camber_recovery, roll_centre.height, steering.bump_steer (critical) |
| roll_centre.height | clearance.clash (critical), steering.bump_steer (critical) |
| roll_centre.ground_crossing | roll_centre.lateral_migration (critical), steering.bump_steer (critical) |
| roll_centre.lateral_migration | camber_recovery, ic_length, ground_crossing, rc height, steering.bump_steer (critical) |
| linkage.transmission | assembly.range (critical), damper.stroke (critical), motion_ratio.level (critical), motion_ratio.progression |
| steering.bump_steer_linearity | clearance.clash (critical), rc lateral migration, steering.bump_steer (critical), tolerance |
| tolerance.sensitive_points | clearance.clash, rc ground crossing / migration, steering.bump_steer (critical), bump_steer_linearity |
| input.plausibility | anti.pitch, clearance.clash, scrub radius, trail, rc height / migration, steering.ackermann, steering.bump_steer (critical) |
| clearance.clash | 10 others (the steering arm moved 250 mm) |

17 of the 22 bad cars fire other checks as well (16 of 22 before the rim was in the scene).

## Independent topology checks

`python scripts/review_general_indep_checks.py` (run from `suspkin/`) prints every number below. Nothing from
suspkin is used in the reference solves. The camber, toe and contact-point half-track are recomputed with the
reviewer's own formulas: camber = atan2(−a_z, |a_xy|), toe-in = atan2(a_x, a_y) on the left template, P = WC + R_L ·
unit(−n + (n·a)a).

| Topology (example) | Reviewer's formulation | Range | Max difference |
|---|---|---|---|
| MacPherson (Blundell §2.3.2, rack) | lower-arm angle θ (closed-form LBJ on its circle) + unit quaternion of the knuckle about LBJ; ST on the knuckle line SL–SU (2 rows in a frame normal to the axis), tie-rod length, ‖q‖ = 1, WC height: `fsolve`, 5 × 5 | bump −80 … +80 mm, rack 0 and +15 mm (34 poses) | camber 1.6e-13 °, toe 4.9e-14 °, half-track 9.1e-13 mm, knuckle points 2.3e-13 mm |
| Five-link (Knapczyk) | ZYX Euler angles + translation of the carrier; 5 link lengths + WC height: `fsolve` | bump −80 … +80 mm (17 poses) | camber 3.2e-14 °, toe 3.5e-14 °, half-track 1.1e-13 mm, points 1.4e-13 mm |
| Solid axle, three-link + Panhard (Dixon axle 2) | ZYX Euler + translation of the axle; 4 link lengths, mean WC z, z_L − z_R = −T sin φ: Levenberg–Marquardt. RC from a central difference (±1e-4°) of the solved pose: the instant axis crossing x = AC_x | (h, φ) = (0,0), (±30,0), (0,±3°), (25,4°), (−20,−5°), (50,6°) | camber L/R 3.2e-14 °, toe L/R 1.5e-14 °, half-track 1.1e-13 mm, RC z 5.6e-8 mm, RC y 3.7e-9 mm, roll steer 9.3e-11 deg/deg, points 3.4e-13 mm |

Selected values (reference = suspkin to the digits shown):

| Case | Camber (°) | Toe-in (°) | Half-track change (mm) |
|---|---|---|---|
| MacPherson, bump +80, rack 0 | 0.66005 | −0.74953 | −11.17664 |
| MacPherson, bump −80, rack +15 | 1.51254 | −3.91336 | −19.74892 |
| Five-link, bump +80 | −3.70661 | −0.24669 | 4.18997 |
| Five-link, bump −80 | 0.71644 | 0.02894 | −17.34830 |

| Panhard axle | RC z (mm) | RC y (mm) | Roll steer (deg/deg) | camber_L (body) (°) |
|---|---|---|---|---|
| design | 361.0345 | 0.0000 | −0.2603 | 0.0000 |
| heave +50, roll +6° | 351.8982 | −3.4822 | −0.0857 | 6.0000 |
| heave −20, roll −5° | 378.1428 | 10.4589 | −0.3250 | −5.0000 |

### DOF: Grübler against the Jacobian rank (every example)

| Example | n | kinematic rows | rank | f (numerical) | Grübler gross − idle |
|---|---|---|---|---|---|
| double_wishbone_direct_acting | 26 | 24 | 24 | 2 | 3 − 1 = 2 |
| double_wishbone_pullrod | 32 | 30 | 30 | 2 | 4 − 2 = 2 |
| macpherson_blundell_2_3_2 (rack) | 26 | 24 | 24 | 2 | 4 − 2 = 2 (rod spin, tie-rod spin) |
| macpherson_dixon_strut_2d (toe link) | 22 | 21 | 21 | 1 | 3 − 2 = 1 |
| multilink_blundell_4_10_two_arms | 28 | 27 | 27 | 1 | 2 − 1 = 1 |
| multilink_four_link | 31 | 30 | 30 | 1 | 4 − 3 = 1 |
| multilink_knapczyk_five_rod | 24 | 23 | 23 | 1 | 6 − 5 = 1 |
| trailing / semi-trailing arm | 13 / 9 | 12 / 8 | 12 / 8 | 1 | 1 − 0 = 1 |
| solid_axle four-link / Panhard | 41 | 39 | 39 | 2 | 6 − 4 = 2 |
| solid_axle_watts | 50 | 48 | 48 | 2 | 7 − 5 = 2 |
| solid_axle_hotchkiss_leaf | 41 | 38 | 38 | 3 (heave, roll, wind-up held) | 5 − 2 = 3 |
| twist_beam | 35 | 33 | 33 | 2 | 2 − 0 = 2 |

The reviewer's hand counts agree. MacPherson: bodies arm, knuckle, rod, tie rod, rack (5); removed: revolute 5 +
4 spherical × 3 + cylindrical 4 + prismatic 5 = 26; 30 − 26 = 4, minus 2 idle spins = 2. Watt's: crank and two rods
add 18 − (5 + 12) − 2 idle = −1. Leaf: 2 links + the in-plane row leave 3.

Redundancy probes (the reviewer's, not the tests'):
- Knapczyk L3 put on L4's line. Reported: 1 redundant row ("link L3"), and f = 2 against Grübler 1.
- Four-link axle with the upper-left link collinear with the upper-right link. Reported: "link upper_left" redundant, and f = 3 against 2.

### Constraints and drivers

- **MacPherson.** The cylindrical joint is parallel-2 (ST − SL) × (SU − SL), with the row of the largest axis
  component dropped at design (s06 rule). The row choice is fixed, which is fine for strut axes within about 45° of
  vertical (the loader warns within 12° of horizontal). The strut is the damper (mixed coordinate). The steering
  axis is LBJ → ST, and its rate uses the point velocities, because ST is on the body (exact; verified by central
  differences in the tests).
- **Multilink.** The element count (Σ links + 2 Σ arms + 1 = 5) is checked with an add/remove hint. The virtual
  kingpin (D47) is the steer screw axis with the spring locked, carried on the carrier. It is labelled as fixed at
  design, and it is honest.
- **Trailing arms.** WC is plane + sphere about P1–P2, and the other points are Form L. There is no steering axis
  (NaN outputs, the checks are not applicable).
- **Solid axle.** The heave (mean WC z) and roll (z_L − z_R = −T sin φ) drivers are exact for a rigid axle. The roll
  centre is the instant roll axis at the axle plane. The leaf wind-up is held by a third driver (D49).
- **Twist beam.** The bending row (AL − S) × (AR − S) is the x component only (D48). It is invariant in heave and
  leaves the semi-trailing equivalence in roll (tested to 1e-9).

## Gaps: analyses and the new topologies

After the fixes, each unsupported case fails with a stated reason, not a KeyError or a wrong number.

| Analysis | DW | MacPherson | Multilink | Trailing arms | Solid axle / twist beam |
|---|---|---|---|---|---|
| Sweep, outputs, sensitivities, vehicle model | yes | yes | yes | yes (no steering axis) | `axle_sweep` only; **not a vehicle end** (#9 message) |
| Loads / FEA (`forces.corner_loads`, pickups, CSV) | yes | `TopologyNotSupported` → `topology.forces.link_loads` (members, joints, spring, rack) | same | same | `axle_link_loads` |
| Compliance (`CompliantCorner`, study) | yes | `TopologyNotSupported` | same | same | none |
| Clearance (scene, check) | yes | `TopologyNotSupported` (checker: not applicable) | same | same | none |
| ARB | yes | lower arm (LF, LR, LBJ exist) works; rocker/upright → clear error | clear error | clear error | none |
| Design | yes | runs (toggle constraint fixed #2) | runs | runs | none |
| Tolerance | yes | runs | runs | runs | none |
| Setup checker | 26 checks | geometry, steering, RC, MR; compliance and clearance not applicable | same; KPI etc. NaN without a virtual kingpin | same, no steering-axis checks | 6 axle checks (no input-plausibility check) |

Not fixed (listed for the authors): #10 (tighten the bad cars so each fires only its check, or assert the full
set), #11 (topology-aware remedies), #13 (`mu` default by category), #14 (axle build errors as named findings),
a `mirror_lateral` option in hardpoint-file conventions (a left-handed CAD export now needs `convert --mirror`
first), and the solid axle as a vehicle end.

## Tests

`pytest` from `suspkin/`: **1050 passed, 10 skipped, 0 failed**, against 1023 passed / 10 skipped at 3cdc623. The 27
new tests are in `tests/unit/test_review_general.py`. The numbers in this review come from that file,
`scripts/review_general_indep_checks.py` and `scripts/review_general_bad_cars.py`.
