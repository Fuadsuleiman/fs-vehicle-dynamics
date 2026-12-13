# Build notes, parity: every analysis on every topology

Branch `suspkin/general`, from 0a600fd (the reviewed general tool, 1050 passed). Section references (s01 … s12) are to
the team's Suspension kinematics theory reference. Every number below comes from a test in `tests/unit/test_parity_*.py`
or from `python scripts/parity_gate_summary.py` (run from `suspkin/`). The double wishbone is bit-for-bit unchanged: no
file under `tests/golden/` changed, the double-wishbone code paths are untouched (each generalisation dispatches on
`topology_name` before reaching them) and every earlier double-wishbone test passes unchanged. The support matrix is
in `docs/TOPOLOGIES.md`.

## 1. Loads / FEA

| Piece | What |
|---|---|
| `forces.generic.generic_corner_loads` (called by `forces.corner_loads` for every non-double-wishbone corner) | the topology's own constraint system with the spring/damper and the rack locked (s09); scaled `lstsq` multipliers; the force on every chassis point read from the constraint blocks (−Φ_cᵀλ); a body on a chassis axis (A-arm, trailing arm, an arm carrying the damper or a drop link) as a rigid body whose axis wrench is split between its two bushes: `truss` (a pure A-arm: two pin-ended legs, unique), `spherical_inline` (ADAMS), `equal`; joints on the carrier; spring and rack forces; the MacPherson strut side load (transverse top-mount force) and the strut bending moment at the knuckle clamp SL |
| `forces.axle_loads.axle_loads` | solid axles and twist beams: both wheels' tyre wrenches on one structure; locators, Panhard rod, Watt's linkage, leaf-equivalent links, bushes, spring seats as pickups; live-axle drive torque in the housing and, with `final_drive_ratio`, the propshaft reaction m_x = −σ T/i; `inboard` (de Dion); leaf wind-up couple; twist-beam torsion moment |
| load cases (`forces.cases.run_cases`) | an axle-level axle (`axle_from_axle_file`, `load_axle_any`) runs each case once for both wheels (ride, explicit heave, or deflected: Newton on heave and roll until every spring holds F₀ + k(ℓ₀ − ℓ)) and over the envelope heaves; any mix with corner axles; the FEA CSV and the envelope unchanged (corner `RL+RR`, side `axle`); `quantity` CSV rows and `quantity.*` app channels for the topology values |

Verification:

| Test | Reference | Result |
|---|---|---|
| Blundell §4.10 written as a multilink (two A-arms + toe link) | MSC.ADAMS column of Table 4.14 (spherical + inline) and s09's truss split and leg loads | worst 0.0426 N (ADAMS prints ~6 figures; the double-wishbone gate is the same 0.043 N); lower-arm truss split = s09 to 2e-3 N; strut 16 923.847 N |
| MacPherson (Blundell §2.3.2) | knuckle free body solved from the hardpoints alone (6 × 6) | strut 4143.205 N, side load 1075.047 N, bending at SL 452.22 N·m, tie rod −194.776 N, legs: all to 1e-9 relative |
| every sprung corner topology (5 examples × 3 poses) | virtual work F_s = f·v_P / MR (s09) | worst 6.3e-15 relative |
| MacPherson rack | virtual power with the spring held | 1e-8 relative |
| random loads, both sides, mirror, CAD frame | equilibrium (multiplier, carrier, whole corner) | < 1e-10 of the load |
| solid axles (four-link, Panhard) | independent rigid-axle free body (6 × 6) | 1e-8 relative |
| every axle example | virtual work along the heave and roll columns | 1e-9 |
| live axle | propshaft reaction by virtual work in roll | 1e-8 |

## 2. Compliance

**Not done.** `CompliantCorner` still builds the double-wishbone s09 structure and refuses other topologies with
`TopologyNotSupported` (named, tested). The generic structure of §1 is the natural base (its members and bushes are the
compliant elements); see §10.

## 3. Clearance

* `clearance.scene.links_of` / `point_body` build any topology's capsules from its own constraints: ball-ended links,
  the two legs of every arm on a chassis axis (`wishbone`; a trailing arm, which is the carrier itself: `arm`), the
  damper, and the MacPherson strut SL → ST (`strut`); the wheel frame of a non-double-wishbone corner uses WC − CP
  (`carrier_frame`). New library diameters: link 19, strut 50, arm 40, axle tube 75 mm (assumptions, echoed).
* **The rim comes from the car** (review general #1, D53): `resolve_rim` takes the envelope file's rim, else the
  corner's `wheel.rim_preset` / `wheel.rim`, else no rim, with `ClearanceResult.rim_checked = False` and an
  assumption line; the checker's `clearance.clash` then warns "clearance to the rim cannot be checked: no wheel spec".
  The generic FS car now states `wheel: {rim_preset: fs_13in}`; the ULM019 tests and scripts name the assumed rim.
* Tests (`test_parity_clearance`): the scene of every corner topology; the MacPherson strut inside a long cylindrical
  rim against the closed form R_c − r − max(d(SL), d(ST)) at every grid pose (< 1e-6 mm); right corner typed
  separately = left (rack mirrored); rim from parameters / preset / missing; the checker on a MacPherson.
* Axle-level clearance (axle tube, locators against the rims) is **not done**.

## 4. ARB

`arb.kinematics.attachment_points`: a drop link on any moving body: the double-wishbone bodies as before; `upright`,
`carrier`, `knuckle`, `strut`, `arm` (the wheel carrier's best Form B basis); any arm on a chassis axis by its tag
(`lower_arm`, `arm_A1`); `axle` (a solid axle); `points:A,B,C` (the generic attachment). `axle_level_arb`: a bar on a
solid axle, the right half mirrored, θ_tw = θ_L + θ_R (a reflection reverses the rotation sense), K_φ = K (dθ_tw/dφ)².
The generic load solve carries a drop-link force on the carrier or on an arm (the arm passes its share to the ball
joint and the rest to its pivots). Tests (`test_parity_arb`): lever rate = central difference on five attachments;
solid axle dθ_tw/dφ = 2 y_D / r = 6.000000000 at design, zero in heave, K_φ against a central difference; the
MacPherson load with a drop link on the lower arm by virtual work (1e-9); an attachment the corner lacks is refused by
name.

## 5. Design from targets, tolerance

The design and tolerance studies take point names, so any topology's points are variables; the toggle constraint
uses the model's steering axis (`steer_axis_keys`: LBJ → ST, the virtual kingpin), fixed in the review, and runs on a
MacPherson (review test) and on a multilink on a rack (`test_parity_multilink_steer`). Axle-level design is not done.

## 6. Vehicle

`vehicle.axle_end.axle_end_pose`: a solid axle or twist beam under a body heave, roll and pitch about a reference
point (D55): both wheels on the ground plane seen from the body by the s06 contact driver, then the axle's own
outputs. `mixed_roll_split`: roll split, s05 gradient and lateral load transfer of any mix of corner and axle-level
ends (MacPherson + twist beam, double wishbone + four-link tested). Load cases mix both kinds (§1). Tests
(`test_parity_vehicle`): zero motion = design; body heave h → axle −h; body roll 2° → a rigid axle flat on the
ground (axle roll −1.99992°, Dixon's Rz Rx Ry decomposition with the locators' small steer) with both contact points
on the plane; pitch about a reference ahead of the axle = the equivalent heave; mirror; the roll split and gradient
recomputed by hand and the s05 overturning identity (1e-9). **Not done**: an axle end inside `build_vehicle` /
`motion_sweep` / the app vehicle run (rack steer, per-corner channels of the four-wheel model), and a steered solid
axle.

## 7. Multilink steer

A multilink already steers through a tie rod on a rack (`steering: rack`). New: `instant_kingpin(model, q)`, the
screw axis of the steer input at the pose (D54), with caster, KPI, scrub and trail; with real ball joints it follows
LBJ → UBJ exactly (2.8e-14 deg over ±40 mm against the double wishbone).

## 8. Stiffness models (D51, D52)

* Twist beam: `topology.beam` = {k_Nmm_per_rad} | {J_mm4} | {section: tube, D_mm, d_mm} | {section: open,
  segments: [[b, t], …]}, G_MPa (steel default), length_mm (default bush spacing); K_t = G J / L. Roll stiffness by
  K_t (dθ/dφ)² (test: against a central difference of the solved twist, and the closed-form open-section K).
* Leaf: `locators[].rate` = {k_N_per_mm} | {span_mm, width_mm, thickness_mm, full_leaves, graduated_leaves, E_MPa};
  k = 4 E b t³ (3 n_f + 2 n_g)/(3 L³) (test: Castigliano integration of the two cantilever sets to 1e-9; e.g. 39.254
  N/mm for L 1200, b 60, t 7, 2 + 3 leaves); the leaf becomes the seat spring, and the axle roll stiffness follows
  the s05 spring-track rule ½ k s² (2e-3).
* `forces.axle_loads.axle_roll_stiffness`: Σ k (∂x/∂φ)² + K_t (∂θ/∂φ)² (s05 general form) and the heave rate.

## 9. Review findings

| # | Fix | Test |
|---|---|---|
| 1 (rim) | rim from the wheel spec, never a silent generic rim (§3, D53) | `test_parity_clearance`, `test_review_general` |
| 10 (bad cars) | every bad car run with **all** checks; its check fires at the expected severity and any other check that fires is declared in `BAD_COFIRE` with its physics. Five bad cars were made minimal: anti-pitch (upper-arm side-view tilt instead of the lower pivots: only `anti.pitch` fires), clearance (a 10 in rim in the 13 in corner: only `clearance.clash`), input plausibility (the loaded radius 35 mm off: only `input.plausibility`), trail and KPI (the steering arm kept: no critical co-finding); the lower-pivot cars move TRI with the arm (bump steer no longer critical) | `test_diagnostics.py::test_bad_car_with_all_checks_fires_only_declared_checks` (22 cars) |
| 11 (remedies) | `diagnostics.checks.REMEDIES`: KPI, caster, camber recovery, RC height, swing arm, anti, MR level and progression name the strut top mount / lower arm (MacPherson), the links (multilink), the pivot axis (trailing arms); the double-wishbone text is unchanged | `test_parity_checker` |
| 13 (μ) | no tool-wide μ (D56): cases file, tyre spec, or the category preset (fs 1.7, club_race 1.4, road 1.0); else an input error | `test_parity_loads::test_mu_…` |
| 14 (axle errors) | `build_axle` raises `AxleError` naming coincident / collinear points; the checker reports it as `input.load` | `test_parity_axle_loads::test_degenerate_…` |

## 10. Gaps (exactly what is left)

1. **Compliance** for any topology other than the double wishbone (`CompliantCorner`, the compliance study): refused
   by name.
2. **Axle-level clearance** (axle tube, locators, both rims over heave × roll): no scene; corner topologies only.
3. **Axle end inside the four-wheel vehicle model** (`build_vehicle`, `motion_sweep`, the app's vehicle run, the
   per-corner channels): the axle end is solved beside it (`vehicle.axle_end`); a project's `corners` still take corner
   files only (review #9 message). **Steered solid axle**: not modelled.
4. **Design and tolerance studies on axle-level topologies**: not done (corner topologies work).
5. ARB on a twist beam: `points:A,B,C` kinematics only, no test; twist-beam ARB drop-link loads are not coupled into
   `axle_loads`.
6. App: `run_loads` takes the project's corner files; axle files run through `python -m suspkin loads AXLE.yaml
   --cases …` (`run_loads_file`) and `forces.cases.run_cases`.

## 11. Tests

`pytest` from `suspkin/`: 1152 passed, 10 skipped at db983f5 (the commit message's 1140 was stale; review parity
F14, measured again in parity 2). New files: `test_parity_loads.py`,
`test_parity_axle_loads.py`, `test_parity_clearance.py`, `test_parity_arb.py`, `test_parity_multilink_steer.py`,
`test_parity_vehicle.py`, `test_parity_checker.py`; extended `test_diagnostics.py` (bad cars with all checks).
