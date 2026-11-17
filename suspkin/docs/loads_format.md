# Load-case file format (`suspkin.loadcases/1`) and the loads CSV

Used by `suspkin.forces.cases` and `python -m suspkin loads corner.yaml --cases cases.yaml --out loads.csv`.
Example: `studies/ulm019_loads.yaml`. Units: mm, N, kg, g; ISO 8855 axes (x forward, y left, z up).

```yaml
schema: suspkin.loadcases/1
axles: {front: ../data/ulm019_front.yaml, rear: ../data/ulm019_rear.yaml}   # paths relative to this file
vehicle: {...}          # overrides; anything missing comes from the hardpoint files' vehicle block (Setup sheet)
defaults: {pose: deflected}                # any case key, applied to every case
cases: [...]            # a list, or the word 'standard' (suspkin.forces.cases.STANDARD_CASES)
envelope: {bump_mm: [-20, 0, 30], rack_mm: [-20, 0, 20]}
placards: {transmission_angle_warning_deg: 20, transmission_angle_critical_deg: 10}   # optional; DEFAULTS shown
```

## placards

Transmission-angle placard thresholds (D36, `suspkin.outputs.transmission`), degrees from toggle (μ = 90° ideal,
0° toggle) for the tie rod / toe link against the steering arm and the pushrod against the rocker and its arm.
Precedence: this block, then the hardpoint file's `vehicle` block (same keys), then the DEFAULTS 20° (warning) and
10° (critical). Every load solved at a pose with a critical angle carries `TRANSMISSION_CRITICAL` and is flagged
`near_toggle` in the results, the CSV and the report.

## vehicle

| Key | Meaning | Default source |
|---|---|---|
| `mass_kg`, `cg_height_mm` | total mass with driver, CG height above ground | Setup sheet (team estimate) |
| `front_weight_fraction` | static front share | Setup corner weights |
| `wheelbase_mm` | | hardpoint file (derived) |
| `track_front_mm`, `track_rear_mm` | contact-point track at design | geometry |
| `unsprung_mass_front_kg`, `unsprung_mass_rear_kg` | per corner | Setup sheet |
| `unsprung_cg_front_mm`, `unsprung_cg_rear_mm` | unsprung CG height | wheel-centre height |
| `roll_stiffness_front`, `roll_stiffness_rear` | N·mm/rad, springs (+ ARB if you add it) | ½ k MR² T² |
| `rc_height_front_mm`, `rc_height_rear_mm` | roll-centre heights for the lateral transfer | kinematic RC at design |
| `mu` | friction for the FRICTION_LIMIT placard | 1.7 (tool default) |
| `cla_m2`, `aero_balance_front`, `air_density_kg_m3` | downforce ½ρV²·CL·A at the case `speed_kph` | 0, 0.5, 1.2 |
| `lateral_split`, `longitudinal_split` | wheel split within an axle: `proportional` (to Fz) or `equal` | proportional |
| `brake_front_fraction` | number, or `ideal` (in proportion to the dynamic axle loads) | ideal |
| `drive_front_fraction` | | 0 |
| `pneumatic_trail_mm` | aligning torque Mz = −t_p F_y | 0 |
| `brake_reaction`, `drive_reaction` | `{front: outboard\|inboard, rear: ...}`: where the spin torque is reacted; else the hardpoint files' (or project's) vehicle block, the same keys the anti geometry reads | outboard |

The other axle is needed for the lateral transfer split (its roll stiffness and RC height): give its file under
`axles:` or give its values in `vehicle:`; otherwise the run stops with an input error naming the missing values.

## cases

| Key | Meaning |
|---|---|
| `name`, `description` | required name (unique); free text |
| `ax_g`, `ay_g` | longitudinal (+ forward) and lateral (+ left turn: the right wheels are outer) acceleration, g |
| `vertical_g` | vertical load factor (1 = static, 3 = the 3 g bump case) |
| `speed_kph` | for aero |
| `factors: {fx, fy, fz}` | single-wheel case: tyre force = factor × the corner's static load (Fy + = outboard), applied to each corner in turn, or only to `corners: [FL, ...]` |
| `fx_source` | single-wheel Fx is `brake`, `drive` or `free` (free rolling: no spin torque on the upright) |
| `pose` | `ride` (design pose) or `deflected` (the spring deflection under this load, iterated per corner) |
| `bump_mm`, `rack_mm` | explicit pose instead |
| `pneumatic_trail_mm` | per-case override |

Every case is also solved at every `envelope` pose (bump × rack; rack only on a rack-steered axle) with the same tyre
loads. The load envelope is the maximum tension and compression of every member, and the largest joint and pickup
force, over all cases and poses, with the governing case, corner and pose.

## The loads CSV

Comment lines (`#`) first: units, frames, sign rules, the input files. Then one row per record:

| Column | Meaning |
|---|---|
| `case, corner, axle, side, pose_source, bump_mm, rack_mm` | which solve (`pose_source`: ride, deflected, explicit, envelope) |
| `status, placards` | s12 status; `;`-separated placards (LARGE_LOAD, SOFT_PLACARD, HARD_PLACARD, BRACKET_TRUSS, REDUNDANT_CONSTRAINTS, FRICTION_LIMIT, WHEEL_LIFT, TRANSMISSION_WARNING, TRANSMISSION_CRITICAL) |
| `record` | `member` (axial force), `joint` (force on a body from another), `pickup` (force on the chassis) |
| `item, point, idealisation` | member name / joint name / pickup label; its point(s); the mount split |
| `axial_N` | member force, tension positive |
| `x_mm, y_mm, z_mm, Fx_N, Fy_N, Fz_N` | position and force, vehicle frame of the corner's own side |
| `X_cad, Y_cad, Z_cad, FX_cad_N, FY_cad_N, FZ_cad_N` | the same in the hardpoint file's CAD frame and units (ULM019: Creo, +X left, +Y up, +Z forward, mm) |
| `transmission_min_deg, near_toggle` | smallest transmission angle at the pose (deg) and `yes` when it is below the critical threshold: every load of that solve is near a toggle (it grows like 1/sin μ) and is unreliable for sizing |
| `on_body, from_body` | joint rows: the force is on `on_body` from `from_body` (e.g. `upright` from `lower_wishbone`; negate it for the other body); pickup rows: `chassis`, `suspension`; member rows: the body the member belongs to |

Pickup forces are the force **on the chassis** (apply them as they are to a frame model; negate them for the
suspension-side bracket). Joint forces are the force on `on_body` from `from_body`. Only the case poses are written unless `--envelope-rows`. `--json run.json` writes the whole
run (`LoadsRun.to_dict()`).

## Parity phase: any topology, axle files, friction

* `python -m suspkin loads FILE --cases CASES` takes a corner file of any topology or an axle file
  (`suspkin.axle/1`: solid axle, twist beam; both wheels in one solve, corner `RL+RR`, side `axle`). An axle file's
  `vehicle` block may give `spring_rate_N_per_mm` (a number or {spring name: rate}) and `drive: {type: live_axle |
  inboard, final_drive_ratio: i, pinion_sense: ±1}`; leaf `rate` and twist-beam `beam` stiffness in its `topology`.
  `pinion_sense: +1` = the propshaft turns clockwise seen from the front (spin vector −x). The axle then takes the
  propshaft torque m_x = −σ ΣT / i with T = +R F_x per driven wheel (the half-shaft torque, about +y). With the tyre
  loads fixed by the case, the springs hold that couple: for σ = +1 the right spring compression rises and the left
  falls by |m_x| / s (review parity F1). The value is written as the quantity `propshaft_reaction_Nmm` (CSV
  `quantity` row, app channel `quantity.propshaft_reaction_Nmm`).
* CSV `record = quantity` rows carry named topology values in `axial_N` (MacPherson `strut_side_load_N`,
  `strut_bending_moment_SL_Nmm`; axle springs, `leaf_windup_moment_Nmm`, `beam_torsion_moment_Nmm`).
* Friction μ: the cases file's `vehicle.mu`, else a tyre spec (`vehicle.tyre: {mu: …}` in the cases file or a
  hardpoint file), else the `vehicle.category` preset (fs 1.7, club_race 1.4, road 1.0); no tool-wide default.

## Load cases from a simulation run

`python -m suspkin dynamics loads RUN_ID --fea fea.csv` (or the app's Loads view, "FEA load cases") writes the top-N
peak instants of a run (docs/dynamics.md §7) in the same CSV: `case` is `peakNN_t<time>s`, every instant has all four
corners, `pose_source` is `dynamic` (the sample's own pose), `rack_mm` the corner's own template rack travel (a right
corner: minus the car's rack). The loads on each upright are the dynamic ones (tyre force and moments, unsprung
gravity and inertia, gyroscopic moment, outboard torque reaction, ARB drop link); the header lines name each
instant's time, distance, load case and the members that peak there. `--rainflow` writes the rainflow cycle
histograms (`corner, member, range_lo_N, range_hi_N, cycles, mean_N`).
