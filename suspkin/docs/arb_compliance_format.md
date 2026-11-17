# ARB, ARB-study and compliance-study files

All files are YAML. Points are in the reference frame of the named axle file (ISO 8855: x forward, y left, z up, mm,
z = 0 on the CAD tyre bottom; the frame `data/ulm019_*.yaml` are converted into), **left side**; the right side is the
mirror. Units: mm, N, N/mm, N·m/deg at the boundary. Every value without a measurement is an assumption: say so in
`assumptions`.

## `suspkin.arb/1`: one anti-roll bar

```yaml
schema: suspkin.arb/1
name: front U-bar
type: u_bar                  # u_bar | t_bar | blade (arb.model docstring)
attach: rocker               # body of the drop link's lower end: rocker | upright | lower_wishbone | upper_wishbone
points:                      # the spreadsheet's F19-F22 / R18-R21 (Simscape sSuspension, sOutboard, sInboard, sMount)
  rocker_end: [x, y, z]      # drop link on the rocker
  lever_end: [x, y, z]       # drop link on the lever
  junction: [x, y, z]        # lever-to-bar junction (on the bar axis)
  bearing: [x, y, z]         # bar bearing (on the bar axis)
stiffness:                   # exactly one of:
  at_bar_Nm_per_deg: 15.0    #   end-to-end bar twist stiffness
  # bar: {od_mm: 16, id_mm: 13, active_length_mm: 428, shear_modulus_MPa: 79300}   # G J / L (length: type default)
  # at_wheels_Nm_per_deg: 300                                                   # sized by arb.study
blade: {width_mm: 25, thickness_mm: 4, length_mm: 100, angle_deg: 0, youngs_MPa: 210000, tip: free}   # type blade only
                             # tip: free (default: drop link with rod ends, unsymmetric bending) | guided (tip held on
                             # the load line, the stiffer 3E I(θ)/L³ form); both agree at angle 0 and 90 (D44)
assumptions: ["..."]
```

From a hardpoint file: the xlsx importer keeps the four ARB rows as `extra_points` (`ARB_DROPLINK_ROCKER`,
`ARB_DROPLINK_LEVER`, `ARB_LEVER_BAR`, `ARB_MOUNT`); `arb.arb_from_file` builds the bar from them and the `vehicle`
items `arb_type`, `arb_stiffness_at_bar_Nm_per_deg` or `arb_bar_od_mm` / `arb_bar_id_mm` /
`arb_bar_active_length_mm` / `arb_shear_modulus_MPa`. `build_vehicle` and `forces.cases.axle_from_file` use it by
default.

## `suspkin.arbstudy/1`: parametric bar options

```yaml
schema: suspkin.arbstudy/1
axles: {front: ../data/ulm019_front.yaml, rear: ../data/ulm019_rear.yaml}
cases: ulm019_loads.yaml          # vehicle block (mass, CG) and the load cases for the drop-link forces
bars: {front: <suspkin.arb/1>, rear: <suspkin.arb/1>}   # geometry; the stiffness is sized per option
tube_id_over_od: 0.8
options:
  - {name: "Front 300", front: 300, rear: 0, springs_lbin: [350, 350], source: "..."}   # N·m/deg AT THE WHEELS
```

`python -m` has no command for it; run it through `suspkin.app.run_arb(project, ARBRequest("name"))` (project section
`arb_studies`) or `scripts/ulm019_arb_study.py`.

## `suspkin.compliance/1`: compliance study

```yaml
schema: suspkin.compliance/1
axles: {front: ../data/ulm019_front.yaml, rear: ../data/ulm019_rear.yaml}
cases: ulm019_loads.yaml          # optional: kinematic + compliant curves per case (impact cases skipped)
hold: wheel_centre_z              # K&C rig (default) | none (the spring carries the vertical load)
target_steer_deg_per_kN: 0.1
bump_mm: [-20, -10, 0, 10, 20, 30]
elements:                         # compliance.model.spec_from_dict; 'rigid' or inf for a rigid element
  links: {default: {od_mm: 15.88, wall_mm: 0.89, E_MPa: 205000}, tie_rod: {...}, pushrod: 60000}   # tube or N/mm
  rod_ends: {radial_N_per_mm: 30000, axial_N_per_mm: 5000}           # tie rod / toe link and push/pullrod ends
  inboard_bearings: {radial_N_per_mm: 40000, axial_N_per_mm: 10000}  # wishbone chassis bearings, bore on the mount axis
  ball_joints: {radial_N_per_mm: 50000, axial_N_per_mm: 10000}       # LBJ, UBJ, bore along LBJ -> UBJ
  brackets: {default: 10000, LF: [kx, ky, kz]}                       # chassis pickups; number, diagonal or 3x3
  bushings: {LR: {k: [7825, 7825, 944], R: [[...], [...], [...]]}}   # in series with the bracket; R columns = axes
  rack: 10000                     # along the rack
  spring: 61.29                   # optional; default the hardpoint file's spring rate
  upright: rigid                  # extension points: upright, rocker, arm_brackets bar stiffness
  assumptions: ["..."]
axle_elements: {rear: {brackets: {default: 8000}}}   # optional per-axle overrides
```

Run through `suspkin.app.run_compliance(project, ComplianceRequest("name"))` (project section `compliance_studies`) or
`scripts/ulm019_compliance_study.py`. Unit loads (left template): Fy 1 kN inboard at the disc contact point, Fx 1 kN
braking at the contact point (outboard brake), Mz 1 N·m; outputs toe-in + and camber top-out + (s01).
