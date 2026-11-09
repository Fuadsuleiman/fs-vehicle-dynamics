# Review: suspkin.forces (branch `suspkin/forces`, head d1a887a on main 53508e4)

Independent review of the corner link loads (s09), load cases (s05), force-based roll centre and jacking (s03/s09),
FEA CSV, the `loads` CLI and `reports/ulm019_loads.md`. Read in full: BUILD.md; s09; s03 force-based RC, Morse &
Starkey and jacking parts; s05; s01; `docs/build_notes_forces.md`; `docs/theory_deviations.md`; the report.

My own check is `scripts/review_forces_check.py`. It does not import `suspkin.forces`. It takes solved point positions
from the reviewed kinematic solver and then works out the statics in a different formulation:
- 6 rigid-body equations of the upright in the two lower-leg forces, the upper ball-joint force and the tie rod;
- the pushrod and damper forces from moment balance about the upper-arm axis and the rocker axis;
- the bracket node and node UBJ for the upper legs.

The script also recomputes the tyre loads from s05 by hand. It runs Blundell §4.10 from the s09 coordinates alone.
The regression tests are `tests/unit/test_review_forces.py`; each failed before its fix.

## Findings

| # | Severity | file:line | Issue | Evidence | Status |
|---|---|---|---|---|---|
| 1 | Medium | scripts/ulm019_loads_report.py:329 | Report §5 outer-wheel tie rod: the FR cornering load (already in the right corner's vehicle frame) was `.mirrored()` and then passed with `side="right"`, which mirrors again. This put the lateral force outboard on the template and flipped Mz | Reported +113 N; correct single mirror −10.4 N (code) = −10.4 N (independent statics with Fy inboard, Mz = −t_p F_y) | Fixed 24ba453, report regenerated |
| 2 | Medium | reports/ulm019_loads.md:10–12 | Headline gives upper-wishbone leg loads (rear upper-rear 9.69 kN, front 6.50 kN) as plain maxima. They are truss-bracket values: the pushrod end is 5–9 mm off the arm plane (D29). The qualification was only in §3 | Same solve with `bracket="plate"`: rear 5.04 kN, front 4.08 kN; rear bump_3g 4.45 kN truss vs 0.98 kN plate. Ball-joint, pushrod and lower-leg loads are identical in both | Fixed cd0e91e: headline gives both values |
| 3 | Medium | src/suspkin/forces/cases.py:313 (`_case`), `cases_from_dict` | The CLI crashed with a traceback on a string `pneumatic_trail_mm`, `factors` as a list, a scalar envelope, `vehicle` as a list, or a non-mapping case. `corners: FL` (a string), an unknown corner or `cases: []` gave an empty run with exit 0. NaN/inf factors became failed solves (exit 2), not input errors | Probe of 17 bad files: 5 TypeError/AttributeError crashes, 3 silent empty runs | Fixed 63a5d44 (all input errors, exit 1; unknown corners named) |
| 4 | Medium | src/suspkin/forces/structure.py:648 | Near the front tie-rod toggle, loads many times the straight-ahead value are reported with status OK and no placard. With κ_design = 14.9, the soft κ placard (100 × design) cannot fire before the toggle: κ is only 562 at −27.905 mm. LARGE_LOAD (20 × applied) fires only within about 0.005 mm of it. At the toggle the pose returns TRAVEL_LIMIT (no crash, no number) | Braking tie rod 6574 N at −27.8 and 23 615 N at −27.9 (OK, no placard); 46 699 / 96 830 N at −27.905 / −27.906; TRAVEL_LIMIT from −27.9069. Report §5 discloses this | Fixed f86d538: transmission-angle placard (D36, `outputs.transmission`) raised from the kinematics for the tie rod / toe link and pushrod (rocker and arm). μ = 61.42° at ride height, 0.92° at −27.9 mm; TRANSMISSION_WARNING from rack −24.77 mm (μ < 20°), TRANSMISSION_CRITICAL from −27.12 mm (μ < 10°), DEFAULT thresholds, configurable. Loads at a critical pose are flagged `near_toggle` (results, CSV, report §5). Golden files 4f0527d; design `toggle` constraint `measure: transmission` and run-report warnings 8633ae3; tests `tests/unit/test_transmission.py` |
| 5 | Low | src/suspkin/forces/cases.py:498 | WHEEL_LIFT placard list was shared across corners. Every later corner in the case got earlier corners' lift placards | a_y = 3 g: FR, RL and RR carried "WHEEL_LIFT: FL …" | Fixed fcbd8c0 |
| 6 | Low | src/suspkin/forces/cases.py:721 | CSV joint rows: the header said "force on the named body from the other", but no column named the body | `lower_ball_joint` row: on upright or on arm? | Fixed 4ae570f: `on_body`, `from_body` columns, header, loads_format.md |
| 7 | Low | src/suspkin/forces/structure.py:453 | CSV joint rows left X_cad, Y_cad, Z_cad blank. An upright FEA needs the ball-joint positions in Creo | front_loads.csv joint rows | Fixed 1a57382 (LBJ at design = typed Creo point) |
| 8 | Low | src/suspkin/forces/structure.py:653 | LARGE_LOAD was measured against \|tyre force\| only (floor 1e-300), so any moment-only or body-force-only load tripped it | `PatchLoad(moment=(0, 0, 2e4))` → LARGE_LOAD | Fixed dd40622 (tyre + body force, or moment / R_L); ULM019 report placards unchanged |
| 9 | Low | src/suspkin/forces/structure.py:456 (`_jsonable`) | `to_dict()` of a failed result held NaN, and `--json` wrote non-standard JSON (a browser's `JSON.parse` rejects it) | `json.dumps(..., allow_nan=False)` raised | Fixed 15fa929 (NaN/inf → null; round-trip equality now holds) |
| 10 | Low | docs/theory_deviations.md:38 (D30) | Said the ULM019 design contact points sit 0.29 mm above z = 0 | Solve: 2.86e-4 mm front, 5.11e-4 mm rear | Fixed 1b75127 (doc) |
| 11 | Low | src/suspkin/forces/structure.py:258 | Rigid-arm (`arm_model="rigid"`) minimum-norm mount split is not s09's "min-norm splits it equally", and this was not logged. s09's row (−278.741 each) is reproduced by `equal` | Blundell LF x = 16.8 N, LR x = −574.3 N on the arm | Documented as D35 (1b75127); labelled `min_norm`, not unique |
| 12 | Low | src/suspkin/forces/structure.py:377 | Free rolling removes only the spin-axis torque of the free part of Fx. The small spin-axis components of Fy, Fz and the given moment (through toe and camber) stay on the upright, although a free wheel cannot pass any spin torque | Order 10²–10³ N·mm in the kerb case; negligible on member loads | Open |
| 13 | Low | src/suspkin/forces/structure.py:623 | A rank-deficient structure (a mechanism) whose current load happens to be carried returns OK with no placard | Zero load on the singular-bracket Gerrard corner | Open (suggest a MECHANISM placard when rank < n) |
| 14 | Info | tests/unit/test_forces_rollcentre.py:150 | "Eq 12 with the model's own IRC equals the link-load jacking exactly" is an identity: the scrub rate is the slope of the swing-arm line by construction | The substantive Gerrard checks are eq 15 within 6 % to 0.5 g and the 2mg roll gain | Noted |
| 15 | Info | tests/unit/test_forces.py:130 | "Damper force = wheel load / MR" is not circular: the force comes from the structure's Jacobian, and MR and v_P from the kinematic velocity solve with plane + sphere revolutes. Both share the Distance/FormB constraint library, so the external evidence is the Blundell ADAMS gate and this review's statics | Independent statics: Blundell strut 16 923.847 N, members to 1e-3 N | Noted |
| 16 | Info | reports/ulm019_loads.md:10 | Rear headline prints "pushrod 5.54 kN compression (pothole)" twice | Cosmetic | Open |

These were checked and found correct:

- **Statics and signs.**
  - N = λ̃ (scaled rows) is tension-positive.
  - Pickup vectors are the force on the chassis. The Blundell gate compares −pickup with ADAMS F_A31 etc. (force on the arm from ground) and agrees.
  - The tyre wrench reaches the upright by Form B and exact couples.
- **Brake and drive torque.**
  - With outboard brakes, and with ULM019's rear hub motors (stator on the upright, `drive_reaction: outboard`), the spin torque stays on the upright.
  - With inboard brakes or drive, it is removed and reported.
- **CAD frame.**
  - The back-transform r_cad = Rᵀ r/s + o equals `frames.from_reference` and inverts the importer's r = s R (r_cad − o).
  - For ULM019 (FX, FY, FZ)_cad = (F_y, F_z, F_x), and positions return the typed Creo points.
- **Gate.**
  - The ADAMS values in `tests/reference/blundell_4_10_adams_loads.yaml` equal the PDF-checked theory notes (blundell_pdfcheck_p181-360.md B5). They were not taken from code output.
  - The test bound is 0.05 N (worst 0.043 N, the ADAMS rounding), and it asserts that the worst error is above 1e-3. That rules out a self-comparison.
- **Load cases.**
  - The s05 lateral split, m g a_x h / L and ideal braking were recomputed by hand: cornering FL (335, 210), FR (2367, 1479), RL (620, 387), RR (2643, 1652) N; braking (−2121, 1325); pothole (−3605, 2803).
  - Every magnitude is labelled as an assumption in the cases file and in the report's assumptions table: 1.6 g, 3 g bump, Blundell Table 4.8 impact ratios, μ 1.7, 10 mm trail, ideal braking.
- **FBRC and jacking.**
  - The moment form, Dixon's closed form and the s09 3-D route match the docs.
  - All three equal the independently coded KRC to 1e-9 mm for the symmetric axle with any split.
  - The Gerrard 2mg check runs a half vehicle under his assumptions: CG fixed in the body, split in proportion to load, axle sprung mass, effective wheel rate, 0.1 g.
  - The matched corner keeps a 0.2 scrub rate that Gerrard ignores, so eq 15 agrees only to 6 %, as stated.
- **Redundancy.**
  - lstsq gives the minimum-norm λ.
  - The warning names the non-unique rows and the mounts LF, LR, UF, UR.
  - The truss default is determinate (rank = rows).
- **GUI.**
  - No `print` in `suspkin/forces`.
  - `to_dict()` is JSON round-trip equal for CornerLoads and HalfVehicleState, including failed results after #9.

## ULM019 headline numbers

The independent statics in `scripts/review_forces_check.py` use the same poses and the s05 tyre loads. The envelope maxima were searched again over the same grid.

| Number | Report | Independent | Verdict |
|---|---|---|---|
| Front lower wishbone front leg, pothole FL, bump +30, rack −20 | 8.82 kN tension | 8819.7 N | **Confirmed** |
| Rear upper wishbone rear leg, pothole RL, bump +30 | 9.69 kN tension | 9689.0 N (truss bracket); 5.04 kN with the plate bracket | **Confirmed** as the truss value. The headline now states the idealisation and the 5.04 kN plate value (#2) |
| Front pushrod, pothole FL, bump −20, rack +20 | 4.06 kN compression | 4061.1 N | **Confirmed** |
| Rear pushrod, pothole RL, bump −20 | 5.54 kN compression | 5540.4 N | **Confirmed** |
| Front tie rod, braking, ride height, rack −20 mm | 1663 N compression | 1663.1 N | **Confirmed** |
| Tie rod toward the toggle (braking) | 2048 / 6574 / 23 615 / 46 699 N at −25 / −27.8 / −27.9 / −27.905 mm | 2048.0 / 6573.5 / 23 615.1 / 46 699.1 N | **Confirmed**. Toggle at −27.9069 → TRAVEL_LIMIT (status, no crash). Before #4 no placard before about −27.905; now TRANSMISSION_CRITICAL from −27.12 mm and the −27.9 mm load is flagged near toggle (#4, fixed f86d538) |
| Outer (FR) tie rod at the same lock | +113 N | −10.4 N | **Corrected** to −10 N (#1) |

## Tests

`pytest` from `suspkin/`: before the review 763 passed, 10 skipped; after the fixes **793 passed, 10 skipped, 0 failed** (the 30 new tests are in `tests/unit/test_review_forces.py`). After #4 (f86d538): **815 passed, 10 skipped, 0 failed** (22 new tests in `tests/unit/test_transmission.py`, each failing before the fix).
