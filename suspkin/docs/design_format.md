# Design problem and tolerance file formats

Two YAML formats drive phase 2. Coordinates, boxes and tolerances are in the **reference frame** (ISO 8855:
x forward, y left, z up, mm, left-wheel template), whatever frame the hardpoint file itself uses. A point can be
named by its symbol (`TRI`) or, for imported files, by its workbook id (`F10`). Travel values are mm from the
design position. Examples: `studies/ulm019_A_toggle.yaml`, `studies/ulm019_B_ackermann.yaml`,
`studies/ulm019_C_tolerance_front.yaml`.

## Design problem (`schema: suspkin.design/1`, s08)

```yaml
schema: suspkin.design/1
name: my study
hardpoints: ../data/ulm019_front.yaml     # relative to this file
corner: FL                                # default: the first left corner
vehicle: {wheelbase_mm: 1549.8, cg_height_mm: 250}   # default: the hardpoint file's vehicle block
variables:                                # the free coordinates; every other point is fixed
  F10: {y: [-15, 15], z: [-15, 15]}       # packaging box relative to the baseline, mm
  TRO: {x: {bounds: [-60, -40]}}          # or absolute bounds
fixed: [LF, LR]                           # optional check that these are not free
targets: [...]
constraints: [...]
options: {multistart: 4, seed: 1, method: auto, regularisation: auto, max_iter: 200, start: {TRI.y: 160}}
```

`SP` and `CP` cannot be free: they are construction points. Moving `WC` moves `SP` (and a typed `CP`) with it, so
the static camber and toe stay as typed.

### Targets

Each entry gives one output at one or more travel points:

| key | meaning |
|---|---|
| `output` | a name of `suspkin.sensitivity.OUTPUTS` (below), or `ackermann_pct`, `anti_braking_pct`, `anti_driving_pct` |
| `travel` | a sweep: `{wheel_centre_z: {range: [-25, 25], n: 11}}`, `{range: [a, b], step: h}`, a list, or a number; several drivers give their Cartesian product |
| `at` | one travel point instead of a sweep; default: the design position |
| `value` / `values` | one value for every point, a list matching the points, `hold` (the baseline car's own values: "keep it as it is") or `{reference: other.yaml, corner: FL}` (another car's values: "rebuild a past car") |
| `tolerance` | one residual unit, in output units (residual r = weight·(y − y*)/tolerance, s08); defaults per unit: 0.01°, 0.1 mm, 0.001 for ratios |
| `weight` | multiplies the residual (default 1) |
| `name` | label in the report |

`ackermann_pct` (s04, from straight ahead, left template at +rack and mirrored right at −rack) takes `rack`
(default 10 mm), `heave` and `wheelbase_mm`. Anti percentages are for the axle taking all the braking or drive,
with brakes and hub motors outboard (s03), and need `vehicle: {cg_height_mm, wheelbase_mm}`.

Outputs available as targets or constraints: `camber_deg`, `toe_deg`, `caster_deg`, `kpi_deg`, `scrub_radius_mm`,
`trail_mm`, `half_track_change_mm`, `half_track_change_wc_mm`, `wheel_recession_mm`, `spindle_offset_mm`,
`bump_camber_deg_per_m` (camber gain), `bump_steer_deg_per_m`, `swing_arm_slope`, `krc_height_mm` (kinematic RC,
velocity form), `krc_migration` (dZ_K/dz_W), `motion_ratio`, `dmr_dz_per_m` (rising rate), `transmission_steer_link_deg`, `transmission_rod_rocker_deg`, `transmission_rod_arm_deg` (D36: μ, 90° ideal, 0° toggle), `tie_rod_toggle_angle_deg`,
`rack_per_steer_mm_per_deg`, `steer_axis_ground_x_mm`, `steer_axis_ground_y_mm`.

### Constraints (feasible means c ≥ 0, s08)

| type | keys | meaning |
|---|---|---|
| `link_length` / `distance` | `points: [A, B]`, `min`, `max` | distance between two design-position points (mm) |
| `min_distance` | `points`, `min` | clearance between two points |
| `toggle` | `rack` (default 30), `min_angle_deg` (default: the critical transmission-angle threshold, 10° DEFAULT), `measure` (`kingpin`, default: the D24 geometric angle `tie_rod_toggle_angle_deg`; `transmission`: the velocity-based angle `transmission_steer_link_deg` of the s12 transmission-angle placard, D36; on ULM019 they agree to 0.1° from straight ahead to the toggle and to about 1° on the other lock), `heave`, `ramp` (default true) | the tie rod's transmission angle μ ≥ min at rack ±rack; when the rack end does not assemble at the start the check is ramped in from a smaller rack travel (D21). μ is not a rack margin: near the toggle μ ≈ k·√(rack travel to toggle), k ≈ 11 °/√mm on ULM019, so μ ≥ 10° at the stop leaves under 1 mm. To require a rack margin m beyond a stop s, put the check at `rack: s + m` with a small `min_angle_deg` (study A: 32 mm, 2°) |
| `output` | `output`, `travel`/`at`, `min`, `max`, `scale` | any output bounded at the travel points |
| `motion_ratio` | `travel`, `min`, `max` | shorthand for an MR output constraint |
| `assembly` | `travel` | travel points that must assemble (solved at every evaluation; a failure rejects the step) |

`scale` divides the constraint (s08 rule 3; defaults 1 mm, 1°, 0.01 for ratios). Multipliers in the report are per
unit of the constraint: df*/dδ = −λ is the change of the optimal objective per unit relaxation.

### Options

`method`: `auto` (bounded least squares when there are no constraints, SLSQP otherwise), `lsq`, `slsqp`,
`trust-constr`. `multistart`: extra Latin-hypercube starts in the box. `regularisation`: `auto` (ρ = 1e-4 only if
the targets have a null direction), a number ρ (always; gives "smallest moves"), or `off`. `start`: a start point
other than the baseline, as `{TRI.y: value}` in absolute mm.

### Results

`python -m suspkin design problem.yaml --out result.yaml [--report r.md] [--plot [png]] [--multistart N]` writes the
optimised hardpoint file in the input file's own frame and units (with a `provenance.design` note) and a markdown
report: status, KKT residual and test, multipliers, rank and weak directions, ramp stages, the hardpoint moves,
targets before → after, constraints, and a standard table of outputs before → after. Exit code 0 when CONVERGED,
2 for any other status (the best design is still written), 1 for an input error.

Statuses: `CONVERGED`, `TARGETS_NOT_MET` (optimal within the box, but some target value is more than one tolerance
off), `NOT_CONVERGED`, `INFEASIBLE`, `START_NOT_ASSEMBLED`, `ASSEMBLY_FAILED`.

## Tolerance file (`schema: suspkin.tolerance/1`, s07 with s11 intervals)

```yaml
schema: suspkin.tolerance/1
assumptions: ["CNC parts +-0.5 mm", "..."]     # echoed in the report
default: 1.0                                    # ± mm for every coordinate not listed
classes: {cnc: 0.5, welded: 1.0}
points: {LBJ: cnc, TRI: {x: 1.0, y: 0.5, z: 0.5}, F04: 0.8}
exclude: [WC]                                   # SP and CP are always excluded (WC carries SP)
outputs: [toe_deg, camber_deg, bump_steer_deg_per_m]
travel: {wheel_centre_z: [-25, 0, 25]}
monte_carlo: {n: 2000, seed: 1}
allowed:                                        # inverse use: bands the tolerances must keep
  - {output: toe_deg, travel: {wheel_centre_z: [-25, 25]}, band: 0.1}
allocation: {min: 0.05, max: 2.0}               # mm, range of suggested tolerances
```

`python -m suspkin tolerance corner.yaml --tol tol.yaml [--mc N] [--out report.md] [--csv long.csv]` prints the
worst-case interval W = Σ|S|t (headline) and RSS (labelled) of every output at every travel point, the Monte
Carlo check (σ against the linear σ, mean shift, nonlinearity and the second-order flag), the ranked contributors,
and for `allowed` bands a common scale factor and a balanced per-point allocation (max Σ log t).

## Transmission-angle placard in the design report

The comparison table lists the transmission angles (D36): the steer link at the rack limit (rack corner) or at
design (toe link), and the rod against the rocker and against its arm at ±25 mm bump. When an angle of the
optimised design falls below a threshold the run report adds `WARNING: TRANSMISSION_WARNING` or
`TRANSMISSION_CRITICAL`. Thresholds: `options: {transmission_angle_warning_deg: 20, transmission_angle_critical_deg:
10}`, else the hardpoint file's `vehicle` block, else these DEFAULTS.

