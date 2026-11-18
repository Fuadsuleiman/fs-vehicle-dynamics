# Alignment, travel source and car data

Three things a car needs beyond its CAD hardpoints: the adjusters that set its alignment in the garage, the wheel
travel its dampers and linkage allow, and the car data (springs, dampers, mass, brakes) the outputs need. All three
live in the project file (`suspkin.project/1`). The CAD hardpoint files are never rewritten by them.

## Adjusters

Engine: `suspkin.alignment` (`schema`, `adjust`, `apply`). App: the Alignment panel in the Kinematics tab
(`server/alignment.py`, `desktop/ui/src/components/Alignment.tsx`).

Each adjuster changes one dimension of one part. The corner is then assembled again by the s06 solver
(`CornerModel.solve` with parameter overrides, ramped in four steps). The spring is held where it was: the damper keeps
its CAD length, so the car stands on the same spring compression, and the rack stays centred. A corner without a
damper holds its wheel-centre height instead. The solved pose is the new design pose, and every other link keeps its
length.

| Setting | Unit | Part | Exact change |
|---|---|---|---|
| `camber_shim_mm` | mm | shim stack at the upper ball joint, on the wishbone side | the ball joint, as carried by the upper wishbone, moves by exactly the stack change along the shim axis: `camber_shim.axis` when declared, else the wishbone's outboard direction (from its pivot axis UF-UR to UBJ, square to that axis). More shims push the top of the upright out, toward positive camber |
| `toe_turns` | turns | tie rod (rack) or toe link (fixed) | the length TRO-TRI changes by turns times the length per turn: `toe_link.pitch_mm` for a single rod end (`thread: single`, default), twice it for a turnbuckle (`thread: turnbuckle`). The upright turns about the steering axis until the link fits. Positive lengthens the link |
| `rod_turns` | turns | push or pullrod | the length PO-PI changes by turns times the length per turn (as the toe link). With the damper held, the wheel moves relative to the body |
| `caster_mm` | mm | spacers on the upper wishbone's pivot bolts (only when `caster` is declared) | UF, UR and the ball joint move by exactly c along the pivot axis, forward positive |

The shims are modelled at the upper ball joint, not at the inboard pivots. Every other point of the upper wishbone (a
pushrod or damper pickup on it, PO or RD) stays where it is on the arm: its rigid-body coefficients are taken again
against the ball joint's new place on the arm, and caster spacers move it with the arm. Points on other bodies in
`extra_points` (an anti-roll bar drop link on the rocker, sensors) do not follow an adjuster.

A setting outside its adjuster's range (`range_mm`, `range_turns`), or shims that would take more out than the
declared CAD stack, are refused with the range, in the panel and in a sweep.

### Readouts

Per corner at the design pose: camber, toe (in positive), caster and KPI (deg, relative to the body), the damper length
and the ride-height change. The ride-height change is the body's change at that corner, up positive: minus the change
of the disc contact point's height in the body frame. A longer pushrod raises the car. A shim or a tie-rod turn also
moves the ride height a little, because the corner is re-assembled on the same spring length.

### Target solve

Typing a value into a readout solves the adjuster that sets it: camber with the shims, toe with the tie rod or toe link,
ride height with the rod, caster with the spacers. Each is a 1-D Brent root solve inside the adjuster's range
(`range_mm`, `range_turns`), with the other settings held. Several targets are solved in turn until all hold
(Gauss-Seidel, tolerance 1e-4 deg and 1e-3 mm). The bracket is found by walking out from the current setting over
settings that assemble, so a range end where the corner cannot be built never hides a reachable target. A target out
of reach names the range the adjuster gives.

### Ride height at a floor point

The Alignment tab also shows the front and rear ride height: the static height above the ground of the clearance
points marked as the floor at each axle (docs/clearance.md). Typing a ride height there solves that axle's push or
pullrod turns: the target becomes the axle's ride-height change for the solve above, weighted by where the point is
between the axles, and the exact static height is computed again until it is within 0.005 mm. One undo step.

### Garage units

`garage_text` writes a setting the way a mechanic reads it: "add 2 shims of 1.0 mm plus 0.40 mm", "stack 4 shims of
0.5 mm plus 0.25 mm (CAD 6 shims of 0.5 mm)" when the CAD stack is declared, "0.80 turns out (+1.00 mm, about 5
flats)" ("lengthen 0.80 turns (+2.00 mm, about 5 flats, turnbuckle)" for a turnbuckle), "2.00 mm forward (1 spacer
of 2.0 mm moved to the front of the pivots)".

## Schema

```yaml
alignment:
  adjusters:                       # optional, per axle; every key has a default
    front:
      camber_shim: {shim_mm: 1.0, stack_mm: 3.0, axis: [0, 1, 0], range_mm: [-10, 10]}
      toe_link: {pitch_mm: 1.25, thread: single, range_turns: [-8, 8]}   # M8x1.25 rod end; turnbuckle: 2x pitch
      rod: {pitch_mm: 1.25, thread: turnbuckle, range_turns: [-10, 10]}
      caster: {spacer_mm: 2.0, range_mm: [-10, 10]}         # only when the car has caster spacers
  active: wet                      # the setup the app shows, checks and simulates (default: baseline)
  setups:
    baseline: {}                   # every adjuster at its CAD setting
    wet:
      front: {camber_shim_mm: 1.0, toe_turns: -0.5}         # both corners of the axle (linked)
      rear: {rod_turns: 1.0}
      corners: {FR: {camber_shim_mm: 1.5}}                  # an unlinked corner: its own values on top of the axle's
      symmetric: true                                       # FR differs: use the left setting for both sides
      note: rain setup
```

`baseline` is the CAD geometry: it holds no settings, cannot be renamed or deleted, and the first change made while it
is active goes into a new setup ("setup 1", renamable). Reset to baseline sets every adjuster of the active setup back
to its CAD setting.

| Key | Default |
|---|---|
| `camber_shim.shim_mm` | 1.0 mm (one shim) |
| `camber_shim.stack_mm` | none: the stack is shown as a change from CAD |
| `camber_shim.axis` | the upper wishbone's outboard direction (left template, reference frame) |
| `toe_link.pitch_mm`, `rod.pitch_mm` | 1.25 mm per turn |
| `toe_link.thread`, `rod.thread` | `single` (one rod end turns); `turnbuckle` changes the length by twice the pitch per turn |
| `caster` | not declared: no caster adjuster |
| ranges | shims and caster ±10 mm, toe link ±8 turns, rod ±10 turns |

Settings are changes from the CAD geometry; a missing key is 0. A setup name is 1 to 40 letters, digits, spaces,
`-`, `_` or `.`. `validate_alignment` lists every problem, and `load_project` refuses a block with any.

### Symmetry

An axle follows its left corner by default and both sides move together. Unlinking a corner gives it its own values
(`corners:`). The kinematic model of an axle is its left corner with the right one mirrored, and the dynamics corner maps
are mirrored the same way. When a right corner's values differ from its left corner's, the app's checks, the CLI check
(one critical `alignment.asymmetric` finding) and the simulation are refused until the corner is linked again or the
user chooses "use the left setting for both sides (symmetric approximation)" (`symmetric: true`). Once chosen, every
output says so: a banner on every tab, the viewport readout of that corner ("left setting"; without the choice it shows
no values at all), an `alignment.symmetric_approximation` info finding in the app and CLI checks, Compare, the run's
geometry line, the report's assumptions and the setup sheet. The right corner's own values stay solved per corner in the
Alignment panel and on the setup sheet.

### Where the alignment goes

`suspkin.alignment.apply` applies the active setup on top of the files and of any unsaved point edits:

- the Kinematics session (`Session.edited`): every table, readout, curve, clearance and force;
- the checker: the app's check, and `python -m suspkin check project.yaml` (its report names the active setup) and
  every project run (`diagnose_path`, `project_vehicle`, `run_sweep`, `run_check`, `run_loads`, `run_clearance`,
  `run_tolerance`), so the CLI and the app agree;
- the simulation: a run of the open car simulates its aligned geometry and its car data, saved or not (a snapshot of the
  hardpoint files and of the project's vehicle block, without the `alignment` block so it is never applied twice), and
  the run's geometry line names the setup. A setup that names a project that is not open runs that project's active
  setup from a snapshot of its files (`alignment.apply.snapshot_files`, in the cache folder);
- Compare: File, Compare with... offers the car's other named setups (`/api/compare/open {setup}`); the compared setup
  is rebuilt from the open car as it is now (its edits, car data and adjusters) for every comparison;
- the design report (its summary names the setup) and its inputs hash (the project fingerprint carries the block).

Undo and redo record each alignment change as the whole block before and after. Reset to baseline sets every adjuster of
the active setup back to its CAD setting. File, Save writes the block into the project file (a car opened without a
project file needs Save as).

### Sweeps

A Simulation sweep can step `alignment.<front|rear>.<key>`: a readout target (`camber_deg`, `toe_deg`,
`ride_height_mm`, `caster_deg`; each step solved to its adjuster) or a setting (`camber_shim_mm`, `toe_turns`,
`rod_turns`, `caster_mm`). Both corners of the axle take each value. Values are a list or "a to b in n steps", for
example "front camber -1.0 to -3.0 in 5 steps". After the sweep the panel plots a result (lap time, understeer gradient,
peak lateral acceleration, roll gradient, ...) against the swept value.

### Setup sheet

`suspkin.app.setup_sheet.build_setup_sheet(session, out, setup)` writes `<out>.pdf` (one A4 landscape page) and
`<out>.xlsx` for a named setup. Per corner it gives the camber, toe, caster and ride-height change, the camber and toe at
CAD, the shim stack, the tie-rod or toe-link turns, the rod turns, the caster spacers, the spring rate and the anti-roll
bar. The bar comes from the Simulation setup when it is this car's, otherwise from the hardpoint file.

## Travel source

Engine: `suspkin.travel`. The bump slider, the checker, the clearance sweep, the bump video, Compare and the design report
take the wheel travel from the car. Per axle and side, the real travel is the smallest of:

1. **the damper**: the wheel travel where the damper is fully compressed (bump) or fully extended (rebound). The
   damper's travel from the design position is `damper_travel_mm: [bump, rebound]` (damper mm from static), or
   `damper_stroke_mm` with `damper_compressed_at_design_mm` (how far it is compressed at ride height, from fully
   extended). Without the position, mid-stroke is assumed and said. The damper displacement is the exact damper length
   of the corner solved along the travel, which is the integral of the motion ratio, not a constant ratio. Each crossing
   is refined by secant steps on exact solves;
2. **the linkage**: where Algorithm C stops along the wheel-centre travel (TRAVEL_LIMIT: a toggle, lock-up or
   over-centre, or another solver failure). The search runs to 45 mm, and to 100 mm only when a needed limit lies
   beyond.

A side the damper does not end (no damper data, or the damper still has travel where the linkage stops or at 100 mm)
takes the preset's design travel, capped by the linkage limit, and its note says why. The bump stop
(`bump_stop_gap_mm`, the damper travel from ride height to the stop's contact) does not end the travel: the travel is
checked through to full damper compression or the linkage, and where the stop engages is shown (a mark and a tooltip
on the slider, a note, an info finding of `damper.stroke`).

Each end carries its source and a sentence, for example "bump 27.1 mm: damper fully compressed". A value is given per
axle (`{front: 57, rear: 50}`) or once for both. One rule builds each axle's vehicle data
(`suspkin.travel.axle_vehicle`), and the app, the checker, the sweep placards (C) and the simulation's stops all use
it: the other axle's file for car-level values (CG, wheelbase), this axle's file on top, then the project's block on top
key by key and per axle. A project value for one axle never hides the other axle's file value, and the project's
`spring_rate_<axle>` is that axle's spring. The damper data is one group: a stroke and design position in the project
replace the file's `damper_travel_mm` and the reverse, and the travel's notes say which source was used.

- **Design travel.** The checker judges over the design travel. That is the real travel, unless the project sets
  `design_travel_mm: {front: [bump, rebound], rear: [...]}`. A design travel beyond the car's is noted.
- **Preset.** When neither a damper nor a bump stop is known, the preset's design travel applies (fs ±25 mm, club
  ±40 mm, road ±70 mm), capped by the linkage limit. The slider hint and a missing-data line say so.
- **The damper check.** When the travel comes from the car, `damper.stroke` judges the damper against the preset's
  travel: a damper that ends the travel short of it is critical, posed at the wheel travel where the damper bottoms or
  tops out. With a project design travel, the damper must cover that travel.
- **Slider.** The slider spans the real range plus a 5 mm margin each side, drawn hatched (beyond the limit). Beyond
  the limit the pose still solves, and a banner names the limit it is past.

## Car data

The Car data form (Kinematics ribbon, Setup group; the Alignment panel; offered when the STEP import saves a car) writes
the project's `vehicle` block (`server/cardata.py`). Every field is optional and has a unit and one line on why it
matters:

| Field | Key | Unit |
|---|---|---|
| spring rate per axle | `spring_rate_front`, `spring_rate_rear` | N/mm at the spring |
| damper stroke per axle | `damper_stroke_mm: {front, rear}` | mm |
| damper compressed at ride height | `damper_compressed_at_design_mm: {front, rear}` | mm |
| bump stop gap | `bump_stop_gap_mm: {front, rear}` | mm at the damper |
| design travel | `design_travel_mm: {front: [bump, rebound], rear: ...}` | mm of wheel travel |
| total mass with driver | `mass_kg` | kg |
| CG height | `cg_height_mm` | mm |
| front weight fraction | `front_weight_fraction` | - |
| brake bias, front share | `brake_front_fraction` | - |
| brakes, front and rear | `brake_reaction: {front, rear}` | outboard or inboard |
| driven axles | `drive` | rear, front, awd or none |
| drive, front and rear | `drive_reaction: {front, rear}` | outboard or inboard |
| tyre vertical stiffness | `tyre_vertical_stiffness_N_per_mm` | N/mm (ground clearance; 95 assumed without it) |
| maximum braking deceleration | `max_braking_g` | g (ground clearance load case; 1.6 assumed) |
| maximum lateral acceleration | `max_lateral_g` | g (ground clearance load case; 1.6 assumed) |

A blank field takes the hardpoint file's value, shown in grey. Values are checked before they are kept: shares (weight
split, brake bias) from 0 to 1 (65 is refused with "did you mean 0.65?"), masses, CG height and spring rates
positive, the damper compressed at ride height no more than its stroke. A CG height under 50 mm is kept with a warning
(a value in metres?). From 0.3.1 the form also warns, with the words the workbook's Checks use, when a value is
outside the FS ranges of `suspkin/model/guards.py`: spring rate 5 to 500 N/mm, damper stroke 20 to 150 mm, bump-stop
gap 0 to 100 mm, mass 150 to 450 kg, CG height 150 to 450 mm, weight split and brake bias 0.3 to 0.8. A spring rate
that looks like another unit is refused with the value it probably meant, for example "rear spring rate 45000 N/mm is
not an FS spring (5 to 500 N/mm): did you mean 45 N/mm (the value looks like N/m)?" (or lbf/in). A wheel rate over
1000 N/mm is never shown silently: the readout carries a warning icon and a tooltip naming the spring rate as the
likely cause. Anything that fails while the car is rebuilt or described leaves the car and its project exactly
as they were, so a saved project always opens again. The project file is validated the same way on opening, with the
same messages. A missing value shows as one line with a Set button, never as an error. For example: "Front spring rate not set: wheel rate, roll stiffness and the simulation need it". The
wheel rate readout says "not set" until there is a spring rate (the project's, else the file's `spring_rate_N_per_mm`).
