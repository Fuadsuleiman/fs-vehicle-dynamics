# Build notes, general: suspkin as a general-purpose tool for any car

Branch `suspkin/general`, from `origin/suspkin/arb-compliance` (ebff343, PR #4, stacked on #3 and #2). Section
references (s01 … s12) are to the team's Suspension kinematics theory reference. ULM019 is only a test car: nothing
below depends on its data. Every number comes from a test in `tests/`. Version 0.8.0. No new dependencies.

## 1. What was added

```text
src/suspkin/
├── solver/constraints.py    + UnitVector, Dot (dot-1/2, universal), Parallel (parallel-1/2, cylindrical, cross_rows),
│                              Spherical, PointOnPlane, prismatic(), LinearDriver
├── solver/system.py         + upright_keys (the carrier points of the twist, carried by the state accessor)
├── model/corner.py          + CornerModel.steer_axis_keys / upright_keys / topology_name / notes; build_corner
│                              dispatches non-double-wishbone corners to the topology library
├── model/hardpoints.py      topology-aware point names, required points, link pairs, geometry checks; Topology.options
├── topology/                base (GrublerCount, mobility_report, helpers, finish_corner), double_wishbone (the phase-1
│                              code, registered), macpherson, multilink (+ virtual_kingpin), trailing_arm, axle
│                              (suspkin.axle/1: solid axle, twist beam), forces (multiplier link loads, any topology)
├── diagnostics/             findings, thresholds, context, checks (26), axle_checks (6), run (diagnose_*)
├── library/                 rims, bearings, brackets, arb, load_cases, thresholds, defaults (.yaml) + loader
├── io/convert.py            any CAD convention <-> ISO 8855 mm, point tables (CSV / YAML)
├── io/templates.py          per-topology templates (YAML / CSV / XLSX) and their import
├── cli_general.py           check, topologies, template, convert, library, axle; the new-vehicle wizard
└── app/                     + run_diagnostics, run_axle, project section axles, check keys, channels diagnostics.* axle.*
data/examples/               one example per topology (scripts/make_topology_examples.py) + generic_fs_car/ (clean car)
docs/TOPOLOGIES.md, this file; deviations D47-D50
```

Clearance (`clearance.scene`), compliance (`compliance.model`), the ARB material (`arb.model`), the load-case tool
defaults (`forces.cases.TOOL_DEFAULTS`) and the transmission placards (`outputs.transmission`) now read their defaults
from `library/defaults.yaml` (same values: every earlier test passes unchanged).

## 2. The refactor and the double wishbone

`build_corner(hp)` keeps the phase-1 code path for `topology.suspension: double_wishbone` and hands any other
topology to `suspkin.topology.CORNER_TOPOLOGIES[name].build`. Every corner model has WC, SP and CP as unknowns, so
the s02–s05 outputs, `suspkin.sweep`, `solve_pose`, the vehicle model, `roll_state`, the sensitivities and the checker
work unchanged. Three generalisations, all no-ops for the double wishbone:

- `wheel_outputs` takes the steering axis from `model.steer_axis_keys` (default LBJ, UBJ); when one end is not on the
  carrier (the MacPherson top mount) its rate comes from the point velocities instead of ω × u; with no axis the
  steering-axis outputs are NaN;
- `outputs.rigid.upright_twist` takes the carrier points from the system (`upright_keys`; default the phase-1 set);
- `outputs.transmission` skips the steer-link angle when there is no steer link.

The golden files (s12) and all 917 earlier tests pass unchanged: the double wishbone is bit-for-bit.

## 3. Topologies and verification

`docs/TOPOLOGIES.md` gives each topology's points, options, model and counts. Verification (`test_topologies.py`,
`test_axle_topologies.py`):

| Topology | Textbook case | Independent check | Mirror |
|---|---|---|---|
| MacPherson | TC-DIX-10 (Dixon 2-D strut) local ε_BC1, ε_BC2, ε_BScd0, ε_BScd1 equal the reader's closed form to 1e-8 and the case values within 1.1e-3 | rotation-vector body-coordinate solve (`tests/unit/body_solver.py`, scipy, no suspkin code) at 4 poses with rack: knuckle points to 1e-7 mm; caster / KPI / camber / toe rates against central differences to 1e-7; knuckle equilibrium of the multiplier loads to 1e-8 of the load; virtual work of the strut force | right corner typed separately (rack r ↔ −r); vehicle roll ±2° FL(+φ) = FR(−φ) |
| Multilink | TC-KNA-01: the carrier twist equals the null twist of the rod Jacobian rebuilt from Table 1 (compliance.screw) to 1e-9 and the published A2 twist within 3e-3; screw direction within 2e-3, pitch within 1e-3 m | Blundell §4.10 as two A-arms + toe link equals the double wishbone over ±60 mm (14 outputs, 1e-9 rel / 1e-7 abs) and its virtual kingpin passes through LBJ and UBJ to 1e-6 mm; as a five-link with coincident virtual joints the wheel outputs agree; four-link body-coordinate solve to 1e-7 mm | four-link right corner typed separately |
| Trailing / semi-trailing arm | TC-DIX-07: twelve rigid-arm cases (3-point fit at ±100 mm) equal the reader to 1e-7 deg/dm and the book within 0.004; TC-DIX-06 trailing arm: exact rate = tan γ0 cos δ0 / R_P to 1e-7, Dixon's small-angle form within 1e-3 | s03: the FVIC is where the pivot axis pierces the contact point's transverse plane, to 1e-6 mm | semi-trailing right corner; vehicle roll |
| Double wishbone direct acting / pullrod | (phase 1) | generic loads = forces module (spring, rack) to 1e-7; Grübler = rank | right corner |
| Solid axle | TC-DIX-11 axles 1 (four-link) and 2 (three-link + Panhard): pose at heave 50 mm + roll 6° (surge, sway, steer) equal the reader's Newton solve to 1e-9 and the case within 2e-6; all heave and roll fits and the roll-scrub RC heights within the case tolerance; pitch = the case's regression value | Gillespie's constructions: the roll axis through the link-pair intersections (four-link), the lower-link intersection and the Panhard rod's centre-plane crossing, the lower links and the Watt's pivot, the leaf seats: RC height, Dixon's roll-scrub height and the roll steer to 1e-9 (four-link 395.576 mm vs Dixon's fitted 0.395191 m) | the asymmetric Panhard axle mirrored in y (L ↔ R, RC y odd, axle steer odd, roll steer even) |
| Twist beam | — (D48) | heave column = trailing arm about B_L–B_R, roll column = semi-trailing arm about B_L–S, camber rates to 1e-9; S fixed in roll; no twist in heave | symmetric twist ± in roll |

Every example: Grübler mobility = numerical mobility, no redundant row, a ±30 mm × ±3° (axles) or ±20 mm (corners)
sweep solves, and the multiplier loads are in equilibrium (residual < 1e-9) and satisfy virtual work. A duplicated
link (five-link) is named as redundant and its extra mobility reported; a wrong element count is rejected with how
many to add or remove.

## 4. The setup checker

`suspkin.diagnostics.diagnose_path(path)` takes a project, a hardpoint file or an axle file and returns a `Report`
of `Finding`s (id, severity, title, measured, unit, threshold, where {corner, pose}, why, remedies, reference, data);
`python -m suspkin check` prints the table (exit 0 / 2 critical / 1 input not loaded), `--markdown` the explanations,
`--json` the data; `app.run_diagnostics` returns it as a run record. A check that does not apply (a trailing arm has no
KPI; no wheelbase → no Ackermann) is listed as not applicable with the reason, never failed; a check that crashes
becomes a warning finding, never an exception.

The context is lazy: one bump × rack sweep over the preset travel (rack ±`max_rack_travel_mm`), the design pose, the
roll states at 0 and ±1°, the sensitivities, compliance and clearance only when a check needs them. A full corner
takes about 1–4 s; the clean car's whole project (four corners and the vehicle) about 2 s.

| Check | Measures | Threshold key(s) |
|---|---|---|
| `topology.mobility` | Grübler vs rank, redundant rows | – (critical) |
| `assembly.range` | any unsolved pose over travel × rack | – (critical) |
| `linkage.transmission` | min transmission angle of steer link and rod | `transmission_warning_deg`, `_critical_deg` |
| `steering.bump_steer` | bump steer at ride height | `bump_steer_deg_per_m`, `bump_steer_critical_deg_per_m` |
| `steering.bump_steer_linearity` | max deviation of the toe curve from a line | `bump_steer_nonlinearity_deg` |
| `steering.ackermann` | Ackermann % at a reference rack, sign vs `vehicle.ackermann_intent` | `ackermann_pct` |
| `geometry.kpi`, `.caster`, `.scrub_radius`, `.trail` | at design (steered wheels) | `kpi_deg`, `caster_deg`, `scrub_radius_mm`, `trail_mm` |
| `geometry.camber_recovery` | share of body roll returned as outer-wheel camber | `camber_recovery_pct` |
| `roll_centre.height`, `.ground_crossing`, `.lateral_migration` | KRC height, sign change over travel, dY/dφ | `rc_height_front/rear_mm`, `rc_lateral_migration_*` |
| `geometry.ic_length` | front-view swing-arm length; an FVIC at infinity is judged like a finite one past the upper bound (warning; info for a pure trailing arm) | `fvic_length_mm` |
| `anti.pitch` | anti-dive / anti-squat / anti-lift: the actual percentage when the brake (`brake_front_fraction`) or drive share (`drive_front_fraction`, or a stated two-wheel `drive`) is known; otherwise the full share as an upper bound (info above the range, warning when negative, never critical). The force line follows the vehicle's `brake_reaction` / `drive_reaction` / `drive` (default outboard brakes, rear hub motors), stated in every finding | `anti_*_pct`, `anti_critical_pct` |
| `motion_ratio.level`, `.progression` | MR, dMR/dz (falling rate) | `motion_ratio(_critical)`, `dmr_dz_per_m` |
| `damper.stroke` | damper travel needed vs `vehicle.damper_travel_mm` / `damper_stroke_mm` | – (critical) |
| `compliance.steer_camber` | Δtoe, Δcamber per kN of Fy, library stiffness classes (double wishbone) | `compliance_*_deg_per_kN` |
| `clearance.clash` | links / rod ends vs each other and the generic rim envelope of the preset (double wishbone) | `clearance_required_mm`, `clearance_rim_preset` |
| `tolerance.sensitive_points` | coordinates whose ±t moves bump steer / camber gain beyond a limit | `sensitivity_*` |
| `input.plausibility` | far points, units, side swap, very short links, coincident points, ground vs R_L | `plausible_coordinate_mm`, `short_link_warning_mm`, `wheel_centre_vs_radius_mm` |
| `vehicle.symmetry` | max left/right point difference | `asymmetry_*_mm` |
| `vehicle.roll_stiffness_split` | front share (with tyres) | `roll_stiffness_front_pct` |
| `vehicle.roll_gradient` | s05 stiffness margin K_φ/(W_s h₂) (critical at or below 1, or not finite: no roll restoring moment; warning below 2), suspension and body-to-ground gradients, the roll model's notes as info | `roll_gradient_suspension_deg_per_g`, `roll_gradient_deg_per_g`, their `_critical_` bands (fs 2.5 / 3.0 deg/g: at 1.5 g ≈ 40 mm of wheel travel at a 600 mm half track, past the checked travel) |
| `axle.mobility`, `.assembly`, `.roll_centre`, `.roll_steer`, `.bump_steer`, `.motion_ratio` | the axle topologies | as above, `axle_roll_steer_deg_per_deg` |

A value a range check gets as NaN or ±inf (an output that could not be computed at a solved pose) is a warning that
says the limit could not be checked, never a silent pass; the sweep row carries a wheel-output status other than OK
as a `D` placard and `wheel_outputs_ok = 0`.

Thresholds: `library/thresholds.yaml` (`common` + presets `fs`, `club_race`, `road`; design-practice ranges, stated
as such), the preset chosen by `--preset`, else `vehicle.category`, else fs; overrides from `--thresholds FILE` (or the
project's `check_thresholds`), unknown keys rejected.

Tests (`test_diagnostics.py`): the clean generic FS car (`data/examples/generic_fs_car/`, made-up geometry tuned with
the checker) has **no finding at all** on its corners (the symmetric partners share the left corners' points and are checked once) and the vehicle, with every check evaluated; for every
check a bad car (the clean car with one change, e.g. the inner tie rod 8 mm high, the pushrod nearly along the rocker
arm, a front-steer tie rod for compliance, the steering arm in the rim) triggers it at the expected severity and the
clean car does not (other checks can fire on the bad car too: docs/review_general.md #10); the axle checks on Dixon's axles; a meta-test fails when a check is registered without a bad car.
On ULM019 (the test car) the checker reproduces the earlier reviews' findings on its own: the tie-rod toggle inside
±30 mm rack (`assembly.range`), the damper running out of rebound travel, bump steer 4.8 deg/m, 12 % camber
compensation, TRI z the most tolerance-sensitive coordinate.

## 5. Options libraries, generic input

- `suspkin.library`: `load_library`, `preset`, `presets`, `default`; `SUSPKIN_LIBRARY=/dir` overrides any file. Rim
  presets are labelled generic envelopes; the user's measurements take priority. `test_library.py` loads every
  library, builds every rim profile, parses every load-case set as a case file, checks the presets share keys, that
  the code's defaults equal the library values, the override directory, and **greps the source** (non-docstring
  constants) for ULM019 strings and the test car's distinctive numbers outside the example adapters (the workbook
  importer, the CAD workbook mode, the MATLAB cross-check).
- `suspkin.io.convert`: any CAD convention by its forward and up axis codes (proper rotation; mirrored export with
  `mirror_lateral`), units, origin; CSV / YAML point tables; round trips to 1e-9 for five conventions in the tests.
- `suspkin.io.templates`: a working template per topology in YAML (commented per point), CSV or XLSX, in any CAD
  convention; `read_template` imports a filled CSV / XLSX. Every topology × format × a +Z-forward / +Y-up metre frame
  loads and sweeps (tests).
- `python -m suspkin project new DIR --wizard` asks category, units, CAD forward and up axes, origin, front and rear
  topology, wheelbase, format, and writes the templates and a validated project; `--defaults` non-interactive.

## 6. Tests

`pytest` from `suspkin/`: **1023 passed, 10 skipped, 0 failed** (about 5 min; the arb-compliance branch had 917 passed,
10 skipped, all unchanged). New: `test_constraint_library.py` (8), `test_topologies.py` (29),
`test_axle_topologies.py` (15), `test_diagnostics.py` (31), `test_library.py` (14), `test_general_app_cli.py` (9).
The registry coverage, the every-run-kind and the every-check-has-a-bad-car tests fail when a run kind, a channel or a
check is added without its test.

## 7. Gaps

1. **Twist beam**: a rigid kinematic idealisation (D48): no beam torsional or bending stiffness (so no roll stiffness
   from the beam), no bush compliance; the shear-centre position is an input. Its bush reactions are internal rows.
2. **Not yet topology-general**: the double-wishbone structure of `forces.corner_loads` (truss arms, brackets, CAD
   pickups, mount idealisations), the compliance corner, the clearance scene (link capsules by DW point names), the ARB
   attachment bodies and the tolerance / design studies' point carry rules are double-wishbone only. The new topologies
   have the generic multiplier loads (`link_loads`, `axle_link_loads`: members, joints, spring, rack, strut side load)
   but no pickup idealisations or FEA CSV; the checker marks compliance and clearance not applicable for them.
3. **Axle topologies in the vehicle model**: `build_vehicle` takes corner files; a solid axle or twist beam runs alone
   (`run_axle`, the checker) and is not yet one end of a four-wheel vehicle (roll split, roll gradient with it).
4. **Multilink kingpin**: the virtual kingpin is fixed in the carrier at design (D47). Multilink rockers (pushrod on a
   link) are not modelled; a damper sits on the carrier or an A-arm.
5. **Leaf springs**: kinematic equivalent with wind-up held (D49); no leaf rate or shackle.
6. **Blundell §2.3.2**: the MacPherson example is a reconstruction (minus signs lost in print, I at y = 650 per s13);
   the book gives no numbers for it, so the MacPherson oracle is Dixon's 2-D strut plus the body-coordinate solve.
   Haug §12.5's car could not be closed from its tables (TC-HAU-11 notes), so it is not a test here.
7. **Checker thresholds** are design-practice ranges, not laws, and the compliance and clearance checks use the
   library's generic stiffness classes and rim envelope: estimates until the user's own data replace them.
8. `test_core_suite_map.py` still lists TC-DIX-07 and TC-DIX-11 as "n/a: not a double-wishbone corner" (the file was
   left unchanged); both are now covered by `test_topologies.py` and `test_axle_topologies.py`.
9. Code health: no ruff in the environment (pyflakes clean on the new packages); no mypy run.
10. Independent review (docs/review_general.md): fixed the rim missing from the checker's clearance scene, the
    'not supported for topology X' errors of the double-wishbone-only analyses, the MacPherson toggle-angle KeyError,
    unknown check ids, left-handed frame matrices, the axle roll-steer sign wording; open: topology-aware remedies,
    bad cars that fire only their own check, `mu` default by category, axle build errors as named findings.
