# Suspension topologies

suspkin builds every topology from the same s06 constraint library (distance, plane + sphere revolute, Form L / Form B
rigid points, cylindrical / parallel, dot, spherical, point-on-plane, prismatic, mixed-coordinate damper, drivers), so
the solver (Algorithms N and C), the velocity and acceleration solves, the outputs, the sweeps, the vehicle model, the
link loads and the setup checker work on all of them. `python -m suspkin topologies` lists them;
`python -m suspkin template NAME --out file.yaml|.csv|.xlsx` writes a working template in your CAD frame and units.

Corner topologies live in `suspkin.hardpoints/1` files (`topology.suspension`), axle topologies in `suspkin.axle/1`
files. Points are in the file's frame and units (`conventions`, any CAD convention through `frame: CAD_AXES`); inside,
everything is ISO 8855 mm on the left-wheel template (s01). Every topology's mobility is counted by Grübler and checked
against the numerical rank of Φ_q at design (`suspkin.topology.corner_mobility`, `AxleModel.mobility_report`), with
redundant rows named by pivoted QR (s06 check 5).

| Topology | Level | Drivers | Steering axis (s02 L, U) | Loads | Example | Verified against |
|---|---|---|---|---|---|---|
| `double_wishbone` | corner | wheel-centre z, contact z, ground contact, LBJ z, damper length, rack | LBJ → UBJ | `forces.corner_loads` (truss, brackets, pickups) and `topology.forces.link_loads` | `data/reference/*.yaml`, `double_wishbone_direct_acting.yaml`, `double_wishbone_pullrod.yaml` | Blundell §4.10 ADAMS, TC-DIX-09 … (phases 1–3) |
| `macpherson` | corner | as above (no damper-on-rocker) | LBJ → strut top mount | `forces.corner_loads` (generic structure: pickups, joints, strut side load and bending, CSV) and `link_loads` | `macpherson_blundell_2_3_2.yaml`, `macpherson_dixon_strut_2d.yaml` | TC-DIX-10 (Dixon 2-D strut) to 1e-8; body-coordinate solve to 1e-7 mm; knuckle equilibrium |
| `multilink` (`five_link`, `four_link`, `custom`) | corner | as above | design virtual kingpin (D47) | `link_loads`: every link's axial force, A-arm ball joints | `multilink_knapczyk_five_rod.yaml`, `multilink_four_link.yaml`, `multilink_blundell_4_10_two_arms.yaml` | TC-KNA-01 twist and screw; double wishbone as multilink = double wishbone to 1e-9; body-coordinate solve |
| `trailing_arm`, `semi_trailing_arm` | corner | wheel-centre z, contact z, ground contact, damper length | none (caster, KPI, scrub, trail NaN) | `link_loads`: pivot reaction, spring | `trailing_arm_dixon.yaml`, `semi_trailing_arm_dixon.yaml` | TC-DIX-07 (12 rigid-arm cases) to 1e-7 deg/dm; TC-DIX-06 closed form; s03 FVIC construction |
| `solid_axle` | axle | heave, roll (+ wind-up for leaves, + steer for a steered beam axle) | kingpin KL_s → KU_s (steered) | `axle_link_loads`: every locator, springs | `solid_axle_dixon_four_link.yaml`, `solid_axle_dixon_panhard.yaml`, `solid_axle_watts.yaml`, `solid_axle_hotchkiss_leaf.yaml` | TC-DIX-11 axles 1 and 2 (pose, fits, roll-scrub RC) to 1e-9; Gillespie roll-axis constructions to 1e-9 |
| `twist_beam` | axle | heave, roll | — | `axle_link_loads`: springs (bush reactions internal) | `twist_beam.yaml` | semi-trailing-arm equivalence (heave about B_L–B_R, roll about B–S) to 1e-9 (D48) |

Every topology also has a left/right mirror test (the right corner typed as its own block equals the left template
with the s01 sign rule; the asymmetric Panhard axle mirrored in y; a MacPherson / semi-trailing vehicle rolled ±2°),
and the generic multiplier loads are checked by virtual work (spring force = f·v_P / MR) and, on the double wishbone,
against the forces module to 1e-9.

## Support matrix: topology × analysis (parity 2 and 3, `docs/build_notes_parity2.md`)

**yes** = supported and verified against an independent reference (the test file is named); **partial** = supported
with the stated limit; **no** = refused with a named reason (never a KeyError or a silent wrong number).

| Analysis | Double wishbone (all variants) | MacPherson | Multilink (4 / 5 / custom) | Trailing / semi-trailing arm | Solid axle (four-link, Panhard, Watt's, leaf) | Twist beam |
|---|---|---|---|---|---|---|
| Kinematics, sweeps, outputs, sensitivities | yes | yes | yes | yes (no steering axis) | yes (`axle_sweep`) | yes |
| Loads / FEA (`corner_loads`, cases, envelope, CSV, transmission placard) | yes (s09 structure, ADAMS) | yes: + strut side load and strut bending at SL (`test_parity_loads`) | yes: Blundell as multilink = ADAMS to 0.043 N | yes (needs a spring/damper) | yes, axle-level: both wheels, Panhard / Watt's lateral (hand free bodies), live-axle drive + propshaft reaction (sign by a hand free body, review parity F1), leaf wind-up, the axle file's ARB drop links (`test_parity_axle_loads`, `test_review_parity`) | yes: bushes, beam torsion moment, ARB drop links |
| Stiffness models | springs, ARB | springs, ARB | springs, ARB | springs, ARB | springs, **leaf rate** (standard counts, clamp; F6), ARB (`arb` block) | springs, **beam torsion** G J / L, ARB (`arb` block) |
| Compliance (study, ranking, 6 × 6) | yes (s09 structure, `CompliantCorner`) | yes: generic assembly (`compliance.generic`; Maxwell, rigid limit, tie rod by hand: `test_parity2_compliance`); ball joints rigid by default, a finite stiffness when given (`ball_joints`; rigid limit and Maxwell: `test_parity3_gaps`) | yes (a link by hand) | yes (a single bush by hand) | yes: `AxleCompliance` per wheel and coupling (a locator by hand) | yes (the spring by hand; bushes as nodes) |
| Clearance (scene, sweep, checker; rim from the wheel spec) | yes | yes: strut tube, arm legs, tie rod, rim (`test_parity_clearance`) | yes: links, A-arm legs, toe link, rim | yes: arm legs, rim | yes: axle tube, locators, Panhard / Watt's, leaf links, a steered axle's track rod and drag link, both rims over heave × roll (`clearance.axle`; tube vs box by hand: `test_parity2_axle_clearance_design`); in the checker as `axle.clearance` (`test_parity3_gaps`) | yes: arms, cross beam, rims; in the checker |
| ARB (lever, roll stiffness, drop-link loads) | yes (rocker, arms, upright) | yes: lower arm, strut / knuckle (MacPherson names only, F2) | yes: any A-arm, carrier | yes: the arm (`arm` on trailing arms only) | yes: on the axle body, θ_tw = θ_L + θ_R; the axle file's `arb` block in the roll stiffness, the roll split and the loads (F4) | yes: `points:A,B,C` of the left half, mirrored onto the right half (closed form, F3) |
| Design (targets, toggle constraint) | yes | yes (toggle on LBJ → ST) | yes (rack or toe link; toggle on the virtual kingpin) | yes (no toggle: not steered) | yes: axle points against axle outputs over heave × roll, min clearance (`design.axle`) | yes (as the solid axle) |
| Tolerance stack-up | yes | yes | yes | yes | yes: `tolerance.axle_stack_up` (worst case, RSS, Monte Carlo, allocation; S by central differences of re-built axles; MC = RSS/√3 and W ≥ RSS: `test_parity3_gaps`) | yes (as the solid axle) |
| Steering | rack / toe link | rack / toe link | rack / toe link, **instant kingpin per pose** (`instant_kingpin`) | none | **steered beam axle**: kingpins, knuckles, track rod, drag link on a slider (`topology.steering`; kinematics only; s04 steer angles and % Ackermann; the trapezoid closed form and a mirror test: `test_parity3_gaps`) | none |
| Vehicle | four-wheel model (heave, roll, pitch, rack) | yes (corner end) | yes (corner end) | yes (corner end) | yes: an end of `build_vehicle` / `motion_sweep` / the app vehicle run, per-wheel and axle channels, the roll split (against `axle_end_pose` and the four-corner car: `test_parity2_vehicle`), the pitch centre from the axle's SVIC (hand four-link: `test_parity3_gaps`); the rack does not steer an axle end (a steered axle end is held straight) | yes (as the solid axle) |
| Setup checker | 26 checks | geometry, steering, RC, MR, clearance, remedies named for the strut | same, remedies for links | same, remedies for the pivot axis (no tie rod) | 7 axle checks (with `axle.clearance`: no wheel spec = a named "rims not checked" warning); a mixed project: corner + axle checks, vehicle checks not applicable (named) | 7 axle checks |

### Remaining gaps

The five parity-2 gaps are closed (parity 3, `docs/build_notes_parity2.md` §7). Limits that remain:

1. A steered solid axle is kinematics only: no steering loads or compliance study of the steering linkage beyond the
   generic assembly (the drag-link slider is treated as the rack), and the vehicle's rack does not drive an axle
   end's drag link (an axle end is held straight in a vehicle run). The steer input is a drag link on a slider (a
   pitman arm is not modelled).
2. Generic-assembly ball joints have their bore along the body z axis (D61); the twist beam's shared shear centre
   stays rigid.

## Double wishbone (`double_wishbone`)

Unchanged from the phase-1 corner (`docs/hardpoint_format.md`): LF, LR, UF, UR, LBJ, UBJ, TRO, TRI, WC, SP, (CP);
`rod: {type: pushrod | pullrod, attach: lower_wishbone | upper_wishbone | upright}` with PO, PI, RA1, RA2; `damper:
{attach: rocker | lower_wishbone | upper_wishbone | upright}` with RD, DC. **Direct acting** is `rod: none` with the
damper on an arm or the upright; **pullrod** is `rod: {type: pullrod, attach: upper_wishbone}` with a low rocker (same
equations as a pushrod, s06). Grübler: two arms, upright, tie rod (+ rack) (+ rod and rocker); idle spins of the
ball-ended links.

## MacPherson strut (`macpherson`)

```yaml
topology: {suspension: macpherson, steering: {type: rack, axis: [0, 1, 0]}, damper: strut, strut_joint: cylindrical}
points: {LF, LR, LBJ, ST, SL, TRO, TRI, WC, SP, (CP)}
```

| Point | Meaning |
|---|---|
| LF, LR | lower control arm inboard pivots (chassis) |
| LBJ | lower ball joint (knuckle) |
| ST | strut top mount: the centre of the top-mount spherical joint, on the strut axis (chassis) |
| SL | a second point of the strut sliding axis, on the knuckle/tube (the strut clamp or the lower spring seat) |
| TRO, TRI | tie rod (TRI on the rack) or toe link (TRI fixed: rear "Chapman" strut) |
| WC, SP, CP | wheel centre, spin-axis point, optional locked contact point |

Model: lower arm by plane + sphere; knuckle rigid on LBJ, TRO, SL (three distances) with SU (the knuckle-fixed copy of
ST at design), WC, SP, CP by Form B; the strut cylindrical joint as parallel-2 (ST − SL) × (SU − SL) = 0 with two rows
kept by s06's rule; the strut is the damper (|ST − SL| = s_d). A prismatic strut has the same kinematics (the rod's spin
is idle). Grübler: 6·5 − 26 = 4, minus 2 idle spins = 2 (rack) or 1 (toe link). Loads: the strut force, the top-mount
transverse load (the strut side load), the tie-rod force and the lower-ball-joint force.

## Multilink (`multilink`)

```yaml
topology: {suspension: multilink, layout: five_link | four_link | custom, links: [L1, L2, ...], arms: [A1, ...],
           steering: {type: fixed_toe_link}, damper: {attach: upright | A1}}
points: {L1I, L1O, ..., A1F, A1R, A1O, ..., TRO, TRI, WC, SP, (CP), (RD, DC)}
```

Link n is a ball-ended rod from the chassis point `LnI` to the carrier point `LnO` (one distance); arm n is an A-arm on
the chassis pivots `AnF`, `AnR` with its ball joint `AnO` on the carrier (plane + sphere: two constraints); TRO–TRI is
the steer or toe link. The loader checks Σ links + 2 Σ arms + 1 = 5 (Grübler: one wheel-travel freedom) and says how
many to add or remove. `five_link` = four links + toe link (Knapczyk's five-rod), `four_link` = one A-arm + two links +
toe link, `custom` anything else (two arms + toe link is a double wishbone). Carrier ends may coincide (a virtual ball
joint). A damper sits on the carrier (`upright`) or on an arm (a ball-ended link has no defined spin). The steering axis
is the design virtual kingpin (D47).

## Trailing and semi-trailing arm (`trailing_arm`, `semi_trailing_arm`)

```yaml
topology: {suspension: semi_trailing_arm, variant: semi_trailing, damper: {attach: arm}}
points: {P1, P2, WC, SP, (CP), (RD, DC)}
```

The arm is the wheel carrier, turning about the chassis axis P1 → P2 (the two bush centres): WC by plane + sphere, the
other carrier points by Form L. Grübler 6 − 5 = 1. The model reports the axis sweep (plan view, + when the axis runs
rearward going outboard) and slope, and notes a declared variant that does not match the geometry. A trailing arm with
a toe link is a multilink.

## Axle topologies (`suspkin.axle/1`)

```yaml
schema: suspkin.axle/1
name: ...
axle: rear
conventions: {frame: ISO8855, units: mm, origin: ...}
symmetric: true              # every *_L point without a *_R partner is mirrored
topology:
  suspension: solid_axle
  locators:
    - {type: link, name: lower_left, chassis: P1, axle: P5}
    - {type: panhard, chassis: P3, axle: P7}
    - {type: watts, pivot: WB, pivot_axis: [1, 0, 0], ends: [WE1, WE2], chassis: [WC1, WC2]}
    - {type: leaf, side: left, eye: LE_L, seat: LS_L}
  springs: [{name: L, axle: SS_L, chassis: SC_L}, {name: R, axle: SS_R, chassis: SC_R}]
points: {WC_L, SP_L, (CP_L), WC_R, SP_R, ..., every named point}
wheel: {loaded_radius: 300}
```

- **Solid axle**: a rigid axle body (both wheels) with the best-conditioned three axle points as basis and every other
  axle point by Form B. Locators: `link` / `panhard` (one distance), `watts` (a crank on an axle-fixed pivot axis, end 1
  on its circle, end 2 by Form B on the crank, two rods: net one constraint), `leaf` (D49). Four constraints leave heave
  and roll; leaves leave wind-up too, held by a driver. Four-link (two lower + two upper triangulated links), three-link
  + Panhard, three-link + Watt's and Hotchkiss are all examples.
- **Twist beam**: `topology: {suspension: twist_beam, bush_left: B_L, bush_right: B_R, shear_centre: S, springs: [...]}`,
  D48; optional `beam: {k_Nmm_per_rad} | {J_mm4} | {section: tube, D_mm, d_mm} | {section: open, segments: [[b, t],
  ...]}` (+ `G_MPa`, `length_mm`): the Saint-Venant torsional stiffness K_t = G J / L (D51).
- **Leaf rate**: a `leaf` locator with `rate: {k_N_per_mm} | {span_mm, width_mm, thickness_mm,
  graduated_leaves_incl_master, extra_full_leaves, E_MPa, clamp_length_mm, clamp_factor}` is also the axle's spring
  at its seat (D52). Counts as in Bhandari §10.17: `graduated_leaves_incl_master` = the master leaf plus the graduated
  leaves (≥ 1), `extra_full_leaves` = full-length leaves besides the master (≥ 0); `span_mm` eye to eye, the optional
  U-bolt spacing `clamp_length_mm` shortens it by `clamp_factor` (default 2/3) of itself.
- **ARB block** of an axle file: `arb: {type, points: {rocker_end, lever_end, junction, bearing}, stiffness:
  {at_bar_Nm_per_deg | bar: {...}}, attach}` (the suspkin.arb/1 form, the file's frame and units, the bar's LEFT half;
  `attach` defaults to `axle` on a solid axle, a twist beam needs `points:A,B,C` of its left half); the right half
  is the mirror image. Its K_bar (∂θ_tw/∂φ)² is in the axle's roll stiffness and its drop-link forces in the loads.
- **Steered solid axle** (`topology.steering`, kinematics only):
  `steering: {kingpins: {L: [KL_L, KU_L], R: [KL_R, KU_R]}, arms: [TA_L, TA_R], drag_link: {chassis: DL, arm: TA_L,
  axis: [0, 1, 0]}}` (the kingpin and arm names shown are the defaults). Each wheel turns on its knuckle about the
  axle-fixed kingpin KL_s → KU_s; the track rod joins TA_L and TA_R; the drag link joins the chassis point DL, which
  slides along `axis` by the steer travel (driver `steer`, mm), to a knuckle point. Outputs `steer_deg_L/R` (s04 yaw
  sense from design, left turn +), `steer_travel_mm`, `steer_axis_track_mm` (between the kingpin ground intercepts)
  and `ackermann_pct` (s04 rule, L = `vehicle.wheelbase_mm`). `solve_axle(model, q, heave, roll, steer_mm=…)`.
- **Wheel block** of an axle file: `loaded_radius`, and `rim_preset` / `rim` for the clearance rims (D53).
- **As a vehicle end**: a project's `corners: {front: corner.yaml, rear: axle.yaml}` (either end); the axle file's
  points are in its own frame and are brought into the front file's frame like a rear corner file (`axle_offset`:
  give the CAD coordinates, not a shifted origin).
- **Vehicle block** of an axle file (loads): `spring_rate_N_per_mm` (number or {spring: rate}), `drive: {type:
  live_axle | inboard, final_drive_ratio, pinion_sense}`.

Drivers: `heave` = mean wheel-centre height, `roll` = z_L − z_R; `solve_axle(model, heave_mm, roll_deg)` and
`axle_sweep(model, heave=(a, b, h), roll=(a, b, h))` take the body roll in degrees (s01: + right side down). Outputs
(`AXLE_UNITS`, channels `axle.*`): per wheel camber, toe-in (physical sign on both wheels), wheel centre, half-track
change, recession, single-wheel bump camber and bump steer, SVIC and anti %, spring length and motion ratios; axle roll,
steer and pitch (Dixon's R = Rz Rx Ry), surge, sway, the roll centre (instant roll axis at the axle plane, Gillespie's
construction) and Dixon's roll-scrub height (D50), roll-axis inclination, roll steer, roll camber, track change; for a
twist beam the beam twist and the kinematic RC of the two swing-arm lines.
`python -m suspkin axle FILE --heave A B STEP --roll A B STEP --out axle.csv`; `app.run_axle` with the project's
`axles:` section; `python -m suspkin check FILE` runs the axle checks.

## Adding a topology

Subclass `topology.base.CornerTopology` (point names, required points, link pairs, parse, geometry checks, Grübler,
build with `finish_corner`, template), register it in `topology.CORNER_TOPOLOGIES`, give it an example in
`scripts/make_topology_examples.py`, and a verification test against a textbook case, an independent check and a mirror
test (`tests/unit/test_topologies.py`); `test_every_corner_topology_template_loads_builds_and_matches_grubler` then
covers its template.
