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
| `toe_turns` | turns | tie rod (rack) or toe link (fixed) | the length TRO-TRI changes by turns times `toe_link.pitch_mm`; the upright turns about the steering axis until the link fits. Positive is longer ("out") |
| `rod_turns` | turns | push or pullrod | the length PO-PI changes by turns times `rod.pitch_mm`. With the damper held, the wheel moves relative to the body |
| `caster_mm` | mm | spacers on the upper wishbone's pivot bolts (only when `caster` is declared) | UF, UR and the ball joint move by exactly c along the pivot axis, forward positive |

The shims are modelled at the upper ball joint, not at the inboard pivots. Points on other bodies in
`extra_points` (an anti-roll bar drop link on the rocker, sensors) do not follow an adjuster.

### Readouts

Per corner at the design pose: camber, toe (in positive), caster and KPI (deg, relative to the body), the damper length
and the ride-height change. The ride-height change is the body's change at that corner, up positive: minus the change
of the disc contact point's height in the body frame. A longer pushrod raises the car. A shim or a tie-rod turn also
moves the ride height a little, because the corner is re-assembled on the same spring length.

### Target solve

Typing a value into a readout solves the adjuster that sets it: camber with the shims, toe with the tie rod or toe link,
ride height with the rod, caster with the spacers. Each is a 1-D Brent root solve inside the adjuster's range
(`range_mm`, `range_turns`), with the other settings held. Several targets are solved in turn until all hold
(Gauss-Seidel, tolerance 1e-4 deg and 1e-3 mm). A target out of reach names the range the adjuster gives.

### Garage units

`garage_text` writes a setting the way a mechanic reads it: "add 2 shims of 1.0 mm plus 0.40 mm", "stack 4 shims of
0.5 mm plus 0.25 mm (CAD 6 shims of 0.5 mm)" when the CAD stack is declared, "0.80 turns out (+1.00 mm, about 5
flats)", "2.00 mm forward (1 spacer of 2.0 mm moved to the front of the pivots)".

## Schema

```yaml
alignment:
  adjusters:                       # optional, per axle; every key has a default
    front:
      camber_shim: {shim_mm: 1.0, stack_mm: 3.0, axis: [0, 1, 0], range_mm: [-10, 10]}
      toe_link: {pitch_mm: 1.25, range_turns: [-8, 8]}     # M8x1.25 rod ends
      rod: {pitch_mm: 1.25, range_turns: [-10, 10]}
      caster: {spacer_mm: 2.0, range_mm: [-10, 10]}         # only when the car has caster spacers
  active: wet                      # the setup the app shows, checks and simulates (default: baseline)
  setups:
    baseline: {}                   # every adjuster at its CAD setting
    wet:
      front: {camber_shim_mm: 1.0, toe_turns: -0.5}         # both corners of the axle (linked)
      rear: {rod_turns: 1.0}
      corners: {FR: {camber_shim_mm: 1.5}}                  # an unlinked corner: its own values on top of the axle's
      note: rain setup
```

| Key | Default |
|---|---|
| `camber_shim.shim_mm` | 1.0 mm (one shim) |
| `camber_shim.stack_mm` | none: the stack is shown as a change from CAD |
| `camber_shim.axis` | the upper wishbone's outboard direction (left template, reference frame) |
| `toe_link.pitch_mm`, `rod.pitch_mm` | 1.25 mm per turn |
| `caster` | not declared: no caster adjuster |
| ranges | shims and caster ±10 mm, toe link ±8 turns, rod ±10 turns |

Settings are changes from the CAD geometry; a missing key is 0. A setup name is 1 to 40 letters, digits, spaces,
`-`, `_` or `.`. `validate_alignment` lists every problem, and `load_project` refuses a block with any.

### Symmetry

An axle follows its left corner by default and both sides move together. Unlinking a corner gives it its own values
(`corners:`). The kinematic model of an axle is its left corner with the right one mirrored, and the dynamics corner maps
are mirrored the same way. So the 3D view, the curves, the checks and the simulation use each axle's left-corner
settings. A right corner's own values are solved and shown per corner in the Alignment panel and on the setup sheet, and
the panel and every run's geometry line name the unlinked corners.

### Where the alignment goes

`suspkin.alignment.apply` applies the active setup on top of the files and of any unsaved point edits:

- the Kinematics session (`Session.edited`): every table, readout, curve, clearance and force;
- the checker: the app's check, and `python -m suspkin check project.yaml` and project runs (`diagnose_path`,
  `project_vehicle`, `run_sweep`, `run_check`), so the CLI and the app agree;
- the simulation: a run of the open car simulates its aligned geometry (a snapshot of the hardpoint files, without the
  `alignment` block so it is never applied twice), and the run's geometry line names the setup;
- Compare: File, Compare with... offers the car's other named setups (`/api/compare/open {setup}`);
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
2. **the bump stop** (bump side): `bump_stop_gap_mm`, the damper travel from ride height to the stop's contact;
3. **the linkage**: where Algorithm C stops along the wheel-centre travel (TRAVEL_LIMIT: a toggle, lock-up or
   over-centre, or another solver failure). The search runs to 45 mm, and to 100 mm only when a needed limit lies
   beyond.

Each end carries its source and a sentence, for example "bump 27.1 mm: damper fully compressed". A value is given per
axle (`{front: 57, rear: 50}`) or once for both; a hardpoint file's vehicle block is its own axle's, and the project's
`vehicle` block goes on top.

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

A blank field takes the hardpoint file's value, shown in grey. A missing value shows as one line with a Set button,
never as an error. For example: "Front spring rate not set: wheel rate, roll stiffness and the simulation need it". The
wheel rate readout says "not set" until there is a spring rate (the project's, else the file's `spring_rate_N_per_mm`).
