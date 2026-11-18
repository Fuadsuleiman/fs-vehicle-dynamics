# Hardpoint file format (`suspkin.hardpoints/1`)

A hardpoint file is YAML. It describes one corner, or the two corners of an axle. The loader is
`suspkin.model.load_hardpoints(path)`. It validates the whole file and raises `HardpointError`, which lists
every problem with its s12 status code. On success every point is in the reference frame (ISO 8855, mm)
on the left-wheel template.

Example: `data/reference/blundell_4_10_front_left.yaml`.

```yaml
schema: suspkin.hardpoints/1          # required, exact string
name: Team car front axle             # free text
source: "CAD export 2026-10-01"       # free text: where the numbers came from
axle: front                           # optional: front | rear
conventions:                          # required
  frame: ISO8855                      # ISO8855 | BLUNDELL_BOOK | SAE | CREO_ULM019 | CAD_AXES
  # cad_axes: {forward: "+Z", up: "+Y"}   # with CAD_AXES: the CAD axis codes pointing forward and up
  units: mm                           # mm | m | in | ft
  origin: "ground, mid-track, front axle line"   # required text: what the file's origin is
  origin_offset: [0, 0, 0]            # optional: OUR origin written in the file's frame and units
corners:                              # one corner, or two (an axle)
  - id: FL
    side: left                        # left | right
    symmetric_partner: FR             # optional: add the mirrored partner corner
    topology:
      suspension: double_wishbone     # the only type in this version
      steering: {type: rack, axis: [0, 1, 0]}      # or {type: fixed_toe_link}
      rod: {type: pushrod, attach: upper_wishbone} # or none; attach: lower_wishbone | upper_wishbone | upright
      damper: {attach: rocker}        # rocker | lower_wishbone | upper_wishbone | upright | none
    points:                           # see the table below
      LF: [x, y, z]
      ...
    extra_points:                     # optional: any other named points (anti-roll bar, sensors)
      ARB_DROPLINK: [x, y, z]
    wheel:
      loaded_radius: 230.0            # file units; needed unless CP is given
      rim_preset: fs_13in             # optional clearance rim (library rims.yaml), or rim: {barrel_radius: ...}:
                                      # the rim parameters are mm, whatever the file's units (as an envelope file)
    alignment:                        # optional, deg: stated static values, checked against the points
      camber_deg: -1.5
      toe_deg: 0.0
    lengths:                          # optional: user-typed lengths "I-J: value" (file units), s06 check 4
      TRO-TRI: 340.0
    provenance: {...}                 # optional, free-form traceability (ignored by the solver)
vehicle:                              # optional vehicle data: key -> {value, unit, source, note}
  wheelbase_mm: {value: 1549.8, unit: mm, source: derived}
  # anti geometry (outputs.instant.anti_config_from_vehicle; the load cases' vocabulary). Defaults: outboard brakes,
  # rear drive reacted outboard (hub motors), brake and drive shares unknown (full-share percentages only)
  brake_reaction: {front: outboard, rear: inboard}   # outboard: calipers on the upright | inboard: on the body
  drive_reaction: {rear: inboard}                    # outboard: hub motors | inboard: diff and shafts on the body
  drive: rear                                        # driven axles: rear | front | awd | 4wd | none
  brake_front_fraction: 0.65                         # front share of the brake force (actual anti %)
provenance: {...}                     # optional file-level import metadata
```

Files written by `suspkin.io.xlsx_import` (for example `data/ulm019_front.yaml`) use `frame: CAD_AXES` with the
numbers as typed on the team spreadsheet, record every value's Source column under `provenance`, keep the
CAD spin-axis point as `extra_points.SP_CAD`, the tyre-bottom point as `CP_CAD` and the rack centre as
`RACK_C`, and carry the Setup sheet's vehicle data under `vehicle`. Regenerate them with
`python -m suspkin import-xlsx Team/Hardpoints/FS_Car_Suspension_Input.xlsx --out-dir suspkin/data`; never edit
them by hand.

To type a car's points by hand, use the hardpoint workbook (`python -m suspkin workbook-template`,
`docs/hardpoint_workbook.md`): its importer writes these files.

`damper` uses the key `attach`, not `on`, because YAML 1.1 reads a bare `on` as the boolean `true`.

## Points

The keys are the symbols of s06 ("The reference corner").

| Key | Meaning | Needed when |
|---|---|---|
| LF, LR | lower wishbone front and rear inboard pivots (chassis) | always |
| UF, UR | upper wishbone front and rear inboard pivots (chassis) | always |
| LBJ, UBJ | lower and upper ball joints | always |
| TRO | tie-rod (toe-link) outer ball joint on the upright | always |
| TRI | tie-rod inner ball joint: on the rack at rack travel 0 (rack), or on the chassis (fixed toe link) | always |
| WC | wheel centre | always |
| SP | a second point on the spin axis, inboard or outboard of WC | always |
| CP | locked contact point at design | optional; default is the disc lowest point at design, from `loaded_radius` |
| PO, PI | push/pullrod outer end (on the body named by `rod.attach`) and inner end (on the rocker) | with a rod |
| RA1, RA2 | two points on the rocker axis (chassis) | with a rod |
| RD, DC | damper moving end (on the body named by `damper.attach`) and chassis end | with a damper |

The rocker exists exactly when a rod is given. A pushrod and a pullrod use the same equations (s06). Only
`attach` and the point positions differ.

## Frames

The loader applies `r = s R (r_src − o_src)` (s01). Here `R` comes from `frame`, `s` from `units`, and
`o_src = origin_offset`. A `side: right` corner is given in the vehicle frame (y < 0). The loader mirrors it
with M = diag(1, −1, 1) onto the left template and sets `mirrored = True`. A `symmetric_partner` copies the
left-template geometry with the side flipped.

## Validation (rejections)

| Check | Status |
|---|---|
| `schema`, `conventions.frame`, `conventions.units`, `conventions.origin` missing or unknown | INPUT_OUT_OF_RANGE |
| a point the topology needs is missing; an unknown point key | INPUT_OUT_OF_RANGE |
| a coordinate that is not a finite number (NaN, inf, text) | INPUT_OUT_OF_RANGE |
| a link or axis shorter than 1 mm (wishbone legs and axes, upright edges, tie rod, rod, rocker axis, damper, WC–SP) | INPUT_OUT_OF_RANGE |
| wishbone ball joint within 1 mm of its pivot axis, or column-normalised cond of the arm basis > 1e3 | COLLINEAR_POINTS |
| LBJ, UBJ, TRO collinear (column-normalised cond > 1e3) | COLLINEAR_POINTS |
| PI (or a rocker-mounted RD) within 1 mm of the rocker axis | COLLINEAR_POINTS |
| spin axis nearly vertical (\|a·n\| > 0.999) | INPUT_OUT_OF_RANGE |
| no `loaded_radius` and no CP; a non-positive or non-finite radius | INPUT_OUT_OF_RANGE |

Warnings (kept in `CornerHardpoints.warnings`, no rejection):

- the stated static camber or toe differs from the hardpoints by more than 0.05°;
- the wheel centre is not at y > 0 on the left template;
- `plausibility (error): …` and `plausibility (warning): …`: the guards of `suspkin/model/guards.py` (from 0.3.1),
  which the hardpoint workbook's Checks sheet, its importer and the STEP import share. They cover static camber, toe,
  caster and KPI (an unsteered axle's only beyond ±30°), the wheel axis (WC to SP 5 to 150 mm, SP inboard, within 15°
  of lateral, WC outboard of the ball joints and TRO), the upright's envelope (LBJ, UBJ, TRO and PO within 350 mm of
  WC), TRO outboard of TRI, the order of the points (front pivots ahead, UBJ above LBJ, ball joints outboard, upper
  pivots not more than 10 mm below the lower ones) and the rocker axis (RA1 to RA2 at least 5 mm). The loader only warns, because a theory reference may be
  deliberately extreme. The importers refuse the errors, and so does the simulation before a run
  (`docs/dynamics.md`).

After building the model, `CornerModel.input_checks()` runs the s06 model-level checks: the design residual,
user-typed `lengths` against the points (check 4, INCONSISTENT_INPUT above 1e-6 mm), the rack centre
`extra_points.RACK_C` on the rack line (check 3), the rank of Φ_q (REDUNDANT_CONSTRAINTS), mobility = number
of drivers, basis condition numbers, and (check 7) a 0.1 mm move of every chassis point along x, y and z with
the link lengths kept, after which the corner must still assemble.

`CAD_AXES` builds R = [e_F; e_L; e_U] from the two axis codes, with e_L = e_U × e_F (a proper rotation for any
right-handed CAD frame); `+Z` forward and `+Y` up equals `Z_FORWARD_Y_UP` (the old name `CREO_ULM019` still loads).
Any other convention: `suspkin.io.convert` and `python -m suspkin convert` (point tables), or the templates
(`python -m suspkin template TOPOLOGY --forward ... --up ...`).

## Alignment adjusters and travel source

The hardpoint file is the CAD geometry. Garage adjustments (camber shims at the upper ball joint, tie-rod or toe-link
turns, push or pullrod turns, caster spacers) are saved in the project as named setups and applied on top of the
file: they never rewrite it. The vehicle block's `damper_travel_mm`, or `damper_stroke_mm` with
`damper_compressed_at_design_mm`, and `bump_stop_gap_mm` set the wheel travel the app and the checker use. The
schema, the exact hardpoint change of each adjuster and the travel-source rules are in `docs/alignment.md`.

## Other corner topologies

`topology.suspension` may be `double_wishbone` (this page), `macpherson`, `multilink`, `trailing_arm` or
`semi_trailing_arm`. Each topology has its own point keys, options and checks: see `docs/TOPOLOGIES.md`. Axle
topologies (`solid_axle`, `twist_beam`) use the `suspkin.axle/1` file described there.
