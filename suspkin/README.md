# suspkin

suspkin is a **general-purpose suspension kinematics and vehicle-dynamics tool for any car**. It solves suspensions in
natural (point) coordinates: the Cartesian coordinates of every moving hardpoint are the unknowns, and the equations
are link lengths, rigid-body conditions, joints of the s06 constraint library and drivers. From the solved points it
computes the wheel outputs (camber, toe, caster, KPI, scrub, trail, contact points, half-track change, recession,
damper length), roll centres, anti-geometry, motion ratios, steering, loads and compliance, with exact derivatives
from the velocity solution.

It is made for the user who brings a car, picks options, and wants to be told what is wrong with the setup and why:

- **Topologies** (`suspkin.topology`, `docs/TOPOLOGIES.md`): double wishbone (pushrod, pullrod or direct-acting),
  MacPherson strut, multilink (Knapczyk five-rod, four-link, any custom set of links and A-arms), trailing and
  semi-trailing arm; at axle level the solid axle (four-link, three-link + Panhard, Watt's linkage, Hotchkiss leaf
  equivalent) and the twist beam. Each has a point schema with validation, a Grübler count checked against the
  Jacobian rank (redundant elements named), drivers, outputs, link loads and a working example in `data/examples/`.
- **Every analysis on every topology** (`docs/TOPOLOGIES.md` support matrix, `docs/build_notes_parity.md`): loads and
  the FEA export for MacPherson (with the strut side load and bending), multilink and trailing arms on their own
  constraint systems; axle-level loads for solid axles (Panhard / Watt's lateral loads, live-axle drive and propshaft
  reactions, leaf wind-up) and twist beams, mixed with corner axles in the load cases; clearance from any topology's
  links, arms and strut **with the car's own rim** (`wheel: {rim_preset: …}` or `wheel.rim`; no wheel spec = the rim is
  reported as not checked, never assumed); ARBs on any moving body (`attach: lower_arm | strut | arm_A1 | axle |
  points:A,B,C`, and an `arb` block in an axle file); twist-beam torsion and leaf-spring rate models; the instant
  multilink kingpin. Parity 2 (`docs/build_notes_parity2.md`): **an axle file is a vehicle end** (a project's
  `corners: {rear: solid_axle.yaml}`: `build_vehicle`, the heave / roll / pitch motion sweeps, the vehicle run with
  the roll split, `run_loads`, the checker), **compliance on every topology** (`compliance.generic`: the compliant
  element assembly from each topology's own constraints, with the study, ranking and 6 × 6 on MacPherson,
  multilink, trailing arms, solid axles and twist beams), **axle-level clearance** (axle tube, locators, rims over
  heave × roll) and **axle-level design from targets** (`python -m suspkin design` on an axle problem). Parity 3:
  the **tolerance study on axle files**, a **steered solid axle** (kingpins, track rod, drag link; kinematics only),
  **axle clearance in the checker**, optional **ball-joint stiffness** in the generic compliance assembly and the
  **pitch centre** of a car with an axle end (`docs/TOPOLOGIES.md` lists what remains).
- **Setup checker** (`suspkin.diagnostics`, `python -m suspkin check CAR`): 26 corner and vehicle checks plus 7 axle
  checks on any corner, axle or
  vehicle (toggle and transmission angles, assembly over the travel, Ackermann against the declared intent, bump steer
  and its linearity, camber compensation, roll-centre height / migration / ground crossing, swing-arm length, anti
  %, motion ratio and its progression, damper stroke, scrub, trail, KPI, caster, roll-stiffness split, roll gradient
  with and without tyres, compliance steer and camber, clearance clashes, left/right asymmetry, suspicious inputs,
  tolerance-sensitive points, mobility and redundancy). Every finding gives the measured value and the threshold,
  where it occurs, why it matters, the usual remedies and the theory section. Thresholds are presets for FS/FSAE,
  club racing and road cars, all editable; the remedies name the parts of the corner's own topology.
- **Options libraries** (`suspkin.library`, editable YAML): generic rim and tyre envelopes (10 and 13 in FS, 15–18 in
  road and race; your measurements take priority), rod-end, bearing, bushing and bracket stiffness classes, ARB
  materials and types, load-case sets per category, checker thresholds, and every tool default. The source holds no
  car-specific constant (a test greps for them).
- **Any input**: per-topology templates in YAML, CSV or XLSX, a new-vehicle wizard
  (`python -m suspkin project new DIR --wizard`), and a frame/units converter for any CAD axis convention
  (`python -m suspkin convert`, `suspkin.io.convert`). The ULM019 workbook importer is one example adapter; ULM019 is
  the test car, not a dependency.

### Full-vehicle dynamics

`suspkin.dynamics` drives the car around FS events, drawn tracks and test rigs on the engine's exact corner
kinematics with an MF 5.2 or MF 6.1 tyre (pressure terms, optional thermal model), computes the link and pickup
loads over every run (peak table, FEA load cases of the peak instants, rainflow histograms), and compares setups run
against run (desktop Simulation tab, or
`python -m suspkin dynamics run data/examples/generic_fs_car/dynamics/baseline.yaml --track skidpad`). The replay
draws each wheel's load, tyre force and grip as arrows on the moving car. Equations,
assumptions and limits: [docs/dynamics.md](docs/dynamics.md); verification: [docs/dynamics_validation.md](docs/dynamics_validation.md).
Your own tyre files are never committed: load your own `.tir`. The repository ships invented synthetic tyres (MF 5.2 and MF 6.1) and one tyre published under CC BY 4.0 ([data/tyres/README.md](data/tyres/README.md)).

### Type a car step by step, real data, handling manoeuvres (0.10.0)

- **New car, step by step** ([docs/guided_entry.md](docs/guided_entry.md)): one hardpoint or value at a time, with
  a drawing, checks as you type, and a real hardpoint workbook written at the end.
- **Real data** ([docs/real_data.md](docs/real_data.md)): one published Formula Student tyre (CC BY 4.0), two real
  FS driverless courses and the Silverstone Grand Prix outline (MIT), and a tool to trace your event's course from a
  picture of its map.
- **Handling manoeuvres** ([docs/manoeuvres.md](docs/manoeuvres.md)): steering frequency response, braking and
  lifting off in a turn, the ISO 3888-2 double lane change and a slalom, each with its numbers.
- **Tyre pressure, camber and ride height** as knobs in the Setup lab and the lap time study, solved on the car's
  own adjusters.
- **Undo everywhere, crash recovery, a log and a problem report**
  ([docs/recovery_and_reports.md](docs/recovery_and_reports.md)).

### The car's numbers, the Setup lab and lap time in points (0.9.0)

- **Car numbers, steering lock, Ackermann from a target, what moves this** ([docs/numbers.md](docs/numbers.md)):
  every headline value in one table (`python -m suspkin numbers PROJECT --csv numbers.csv`), the wheel angles and
  turning radius over the rack travel, the tie-rod point for an Ackermann target in your CAD coordinates
  (`python -m suspkin ackermann PROJECT --target 100`), and the single hardpoint moves that change one geometry number
  by a wanted amount, with their side effects.
- **Setup lab** ([docs/setup_lab.md](docs/setup_lab.md)): two setups side by side on the full vehicle model with
  front and rear anti-roll bars, the cornering limit and which axle sets it, understeer gradient, load transfer
  distribution, bars for a target and the yaw moment diagram.
- **Lap time** ([docs/quicklap.md](docs/quicklap.md)): the four events on the measured g-g-V envelope, the Formula
  Student points and what a step of each parameter is worth in seconds and points.
- **Link safety factors and bar sizing** ([docs/strength.md](docs/strength.md)): yield and buckling factors of every
  link over the load cases with your tubes, and the solid or hollow section of an anti-roll bar for a rate. Heave
  springs and the yaw moment diagram under braking are in the Setup lab.
- What other tools do and where suspkin stands: [docs/competitors.md](docs/competitors.md).

### Saving, comparing designs, design report

The desktop app saves hardpoint edits back into the YAML files (comments and style kept), the CAD part assignment and
the simulation setup (`suspkin.app.saving`), compares the open car with another design or a saved version
(`suspkin.app.compare`: hardpoint, result and checker differences, A − B) and exports a design report as PDF and Excel
(`suspkin.app.report`; `pip install -e ".[report]"`). See [desktop/README.md](desktop/README.md).

### Any car in five steps

```bash
python -m suspkin project new mycar --wizard            # topology, units, CAD forward/up axes, format
#   edit mycar/front.yaml and rear.yaml (or the .xlsx and: python -m suspkin template import front.xlsx --out front.yaml)
python -m suspkin check mycar/project.yaml --markdown mycar/check.md     # findings: what is wrong and why
python -m suspkin sweep mycar/front.yaml --bump -30 30 --step 5 --out front.csv
python -m suspkin project run mycar/project.yaml vehicle_motion --roll-gradient
python -m suspkin project run mycar/project.yaml diagnostics             # the same checks through suspkin.app
```

`python -m suspkin topologies` lists the topologies, `python -m suspkin library list` the presets,
`python -m suspkin check data/examples/generic_fs_car/project.yaml` runs the checker on the clean reference car.

What else it covers (phases 1a, 1b, 2, 3, forces, vehicle, ARB and compliance; the worked examples use the test car
ULM019):

- hardpoint files in YAML, with a validating loader (`suspkin.model.load_hardpoints`);
- the point-coordinate corner of s06 (double wishbone, pushrod or pullrod to a rocker, damper, rack steering or a
  fixed toe link) and the other topologies above, built from the same constraint library;
- Newton's method with the s06 safeguards (Algorithm N), continuation through travel (Algorithm C),
  velocity and acceleration solves, and a closed-form oracle;
- the s02–s05 outputs (wheel geometry, instant centres, kinematic roll centre, roll camber and steer,
  anti-geometry, motion ratio, steering and Ackermann) and s07 hardpoint sensitivities, checked against
  Blundell & Harty's §4.10 ADAMS results and textbook cases;
- an example adapter for one team's spreadsheet (the ULM019 workbook importer), a sweep API and command line, and
  the ULM019 cross-check against that team's Simscape and MATLAB results (`reports/ulm019_crosscheck.md`);
- **phase 2, the design tool:** tolerance stack-up of every hardpoint coordinate (`suspkin.tolerance`: worst-case
  intervals per s11, RSS beside it, Monte Carlo check of the linearisation, ranked contributors, tolerances needed
  for an allowed output band) and design from targets (`suspkin.design`: bounded least squares or SQP on chosen
  hardpoint coordinates with exact Jacobians, packaging boxes, link-length, clearance, toggle, MR and assembly
  constraints, multi-start, KKT / multiplier / rank report). Worked ULM019 studies:
  `reports/ulm019_design_studies.md`;
- **phase 3, packaging and the CAD link:** clearance checking (`suspkin.clearance`: link capsules, rod-end spheres,
  a rim inner envelope, a caliper box on the upright and chassis boxes or meshes on the solved pose, analytic
  distances, a bump × steer sweep with per-pair minimum, location and pose, and a `min_clearance` design
  constraint); the CAD link (`suspkin.cad`, optional OpenCascade: STEP import of named hardpoints with global
  placements, fits, unit handling, the ULM019 frame conversion, import checks and a diff; STEP and CSV export);
  lap-sim and data-logger tables (`suspkin.export`). Study B with the assumed rim: `reports/ulm019_clearance_study_b.md`;
- **forces, structural loads (s09):** quasi-static link loads from Lagrange multipliers at any solved pose
  (`suspkin.forces`: tyre wrench at the contact patch with brake/drive torque reacted outboard or inboard, the
  spring and rack locked as temporary constraints, tension-positive axial force in every link, ball-joint, rocker and
  rack loads, chassis pickup vectors in the vehicle and CAD frames under the s09 mount idealisations, minimum-norm
  multipliers with a warning for redundant models, an equilibrium self-check and s12 placards on every solve);
  load cases with quasi-static weight transfer from the Setup sheet (`suspkin.forces.cases`), the load envelope and
  an FEA CSV; the force-based roll centre, jacking, a Morse & Starkey half-vehicle and Gerrard's closed forms
  (`suspkin.forces.rollcentre`). ULM019 loads: `reports/ulm019_loads.md` (team-estimate inputs);
- **vehicle, full-vehicle kinematics:** four corners on one body over a flat ground plane (`suspkin.vehicle`):
  heave, roll, pitch and a shared front rack in any combination, each corner's travel from its tyre contact staying
  on the ground (rigid tyre, linear-tyre extension point), N-D motion grids by continuation with statuses and
  placards, per-corner outputs in the body and ground frames, the kinematic RC of the rolled car (homogeneous
  intersection, parallel lines and asymmetry handled), Gerrard's combined RC, roll-centre migration and the roll
  axis, roll steer and roll camber, track and wheelbase change, the pitch centre and anti %, full-axle Ackermann in
  combined roll and steer, steering-wheel angle, the roll-stiffness split and the roll gradients (suspension, and body
  to ground with the tyres in series), the LLTD. ULM019: `reports/ulm019_vehicle.md`, and why the team's 0.83 °/g
  and the suspension 0.40 °/g differ (the tyres): `reports/ulm019_roll_gradient_check.md`;
- **anti-roll bars** (`suspkin.arb`): U-bar, T-bar and blade/lever bars on the spreadsheet's four ARB points (the
  Simscape template's 4-point lever ARB), torsional stiffness from OD/ID/length/G or given, exact lever kinematics,
  the ARB motion ratio one-sided and in roll, ARB wheel rate, roll stiffness per axle, the drop-link transmission
  angle placard; wired into the vehicle (couples left and right in roll only; split and gradients) and the load cases
  (drop-link loads, bar bearing, envelope, FEA CSV). ULM019 parametric study on an assumed geometry:
  `reports/ulm019_arb.md`;
- **compliance and elastokinematics** (`suspkin.compliance`): Knapczyk's twists, screws and Cartesian stiffness and
  compliance (M1/M2/M3 reproduced from the published data), a compliant corner on the forces structure (links, rod
  ends, spherical bearings, ball joints, chassis brackets, oriented bushes, rack, spring; upright/rocker stiffness as
  an extension point), linear and nonlinear equilibrium under a contact-patch wrench, compliance steer and camber,
  lateral stiffness, the deflection screw, a per-element ranking and the stiffness each element needs, kinematic +
  compliant curves per load case. ULM019 with assumed FS-typical stiffnesses: `reports/ulm019_compliance.md`;
- **the application layer for a GUI** (`suspkin.app`): a project file with schema versions and migrations, a
  channel registry (`docs/CHANNELS.md`), run functions for sweeps, vehicle motion, loads, design, tolerance,
  clearance, ARB studies and compliance studies returning JSON-round-trip results with an inputs hash, progress and cancellation, a results store with
  run comparison, and `python -m suspkin project new|run|list|compare`.

The hardpoint YAML is the single source of truth: the solver never reads CAD.

`docs/build_notes_phase1a.md`, `docs/build_notes_phase1b.md`, `docs/build_notes_phase2.md` and
`docs/build_notes_phase3.md`, `docs/build_notes_forces.md`, `docs/build_notes_vehicle.md` (with the GUI
integration guide), `docs/build_notes_arb_compliance.md` and `docs/build_notes_general.md` (topologies, checker,
libraries, generic input) describe the API and the remaining gaps; `docs/TOPOLOGIES.md` the topologies and their files; `docs/CHANNELS.md` lists every output channel;
`docs/design_format.md` the design-problem and tolerance file formats, `docs/loads_format.md` the load-case file and
the loads CSV, `docs/clearance_format.md` the clearance envelope, `docs/arb_compliance_format.md` the ARB, ARB-study and
compliance-study files, `docs/cad_link.md` the CAD link (and what
the team must provide to import the real ULM019 STEP files).

## Install

Python 3.10 or newer. From this folder:

```bash
pip install -e .            # numpy, scipy, pyyaml, openpyxl
pip install -e ".[test]"    # adds pytest
pip install -e ".[cad]"     # optional: OpenCascade (cadquery-ocp) for the STEP import and export
pip install -e ".[check]"   # optional: python-fcl and trimesh, extra cross-checks of the clearance distances
pip install -e ".[report]"  # optional: reportlab (BSD) and openpyxl (MIT) for the PDF / Excel design report
```

The tests that need OpenCascade or python-fcl skip cleanly when they are missing.

## Run the tests

```bash
cd suspkin
pytest
```

`tests/unit/` holds the package tests. `tests/reference/` holds the theory reference's test-case YAMLs and
reader scripts, copied unchanged apart from paths (see `tests/reference/README.md`). `tests/validation/` holds the
validation against public sources (Chrono::Vehicle templates, Knapczyk & Maniowski's rig, the RACE demo, OpenSus;
`docs/build_notes_validation.md`, `reports/validation_public_sources.md`). The independent reviews and their
regression tests: `docs/review_*.md`, `tests/unit/test_review_*.py`.

## Quick start

```python
from suspkin.model import load_hardpoints, build_corner
from suspkin.outputs import wheel_outputs

corner = load_hardpoints("data/reference/blundell_4_10_front_left.yaml").corners["FL"]
model = build_corner(corner)                       # driver: wheel-centre z
sweep = model.sweep(-50.0, 50.0, stops=[-50, 0, 50], wheel_centre_z=1.0)
pt = sweep.at(50.0)
out = wheel_outputs(model, pt.q, pt.qd)            # angles in degrees, lengths in mm
print(sweep.status, out.camber_deg, out.toe_deg, out.rates["camber_per_mm"])
```

## Command line

```bash
python -m suspkin workbook-template --out hardpoint_workbook.xlsx   # the hardpoint input workbook (docs/hardpoint_workbook.md)
python -m suspkin import-workbook hardpoint_workbook.xlsx --out-dir my_car
python -m suspkin import-xlsx ../Team/Hardpoints/FS_Car_Suspension_Input.xlsx --out-dir data
python -m suspkin sweep data/ulm019_front.yaml --bump -30 30 --step 1 --out results.csv --plot
python -m suspkin sweep data/ulm019_front.yaml --bump -20 20 --step 10 --steer -25 25 --steer-step 5
python scripts/ulm019_crosscheck.py          # regenerates reports/ulm019_crosscheck.*
python -m suspkin design studies/ulm019_A_toggle.yaml --out a1.yaml --plot      # design from targets (s08)
python -m suspkin tolerance data/ulm019_front.yaml --tol studies/ulm019_C_tolerance_front.yaml --out tol.md
python scripts/ulm019_design_studies.py      # regenerates reports/ulm019_design_studies.md (about 3 min)
python scripts/phase2_gate_summary.py        # the phase-2 exit-gate numbers
python -m suspkin clearance data/ulm019_front.yaml --env studies/ulm019_envelope.yaml --out map.csv --plot
python -m suspkin cad-export data/ulm019_front.yaml --out points.step --csv points.csv
python -m suspkin cad-import points.step --map names.yaml --out corner.yaml --previous data/ulm019_front.yaml
python -m suspkin cad-pick list-faces car.step      # pick hardpoints on exact STEP geometry (docs/cad_pick.md)
python -m suspkin export-tables data/ulm019_front.yaml --out tables/      # lap-sim and logger CSVs
python scripts/ulm019_clearance_study_b.py   # regenerates reports/ulm019_clearance_study_b.md (about 1 min)
python scripts/phase3_gate_summary.py        # the phase-3 exit-gate numbers
python -m suspkin loads data/ulm019_front.yaml --cases studies/ulm019_loads.yaml --out front_loads.csv
python scripts/ulm019_loads_report.py        # regenerates reports/ulm019_loads.md and reports/ulm019_loads/*.csv
python scripts/forces_gate_summary.py        # the forces gate numbers (Blundell 4.10 ADAMS loads etc.)
python scripts/ulm019_vehicle_report.py      # regenerates reports/ulm019_vehicle.md (about 30 s)
python scripts/generate_channels_doc.py      # regenerates docs/CHANNELS.md from the channel registry
python -m suspkin project new car --front data/ulm019_front.yaml --rear data/ulm019_rear.yaml \
    --cases ulm019=studies/ulm019_loads.yaml
python -m suspkin project run car/project.yaml vehicle_motion --set axes.roll=0,1,2,3 --set axes.rack=-10,0,10
python -m suspkin project list car/project.yaml
python -m suspkin project compare car/project.yaml RUN_A RUN_B --out diff.md
python -m suspkin arb studies/ulm019_arb.yaml --option "Front 300" --json arb.json   # bars sized to wheel targets
python -m suspkin compliance studies/ulm019_compliance.yaml --axle front --no-curves  # compliance steer / camber
python -m suspkin project run car/project.yaml vehicle_motion --roll-gradient --set load_cases=ulm019
python -m suspkin project run car/project.yaml arb --set study=ulm019 --set "options=Front 300"  # after --arb-study ulm019=PATH
```

```python
from suspkin.vehicle import build_vehicle, solve_motion, VehicleMotion, pose_channels, motion_sweep
vm = build_vehicle("data/ulm019_front.yaml", "data/ulm019_rear.yaml")
vp = solve_motion(vm, VehicleMotion(roll_deg=2.0, rack_mm=-10.0))      # roll + = right side down; rack + = +y
ch = pose_channels(vp)
print(vp.status, ch["front.krc_y_mm"], ch["front.krc_z_mm"], ch["front.ackermann_pct"], ch["FR.ground_camber_deg"])
grid = motion_sweep(vm, {"roll": [0, 1, 2, 3], "rack": [-20, -10, 0, 10, 20]})   # continuation, status per point

from suspkin.app import load_project, run_vehicle_motion, VehicleMotionRequest, ResultsStore
proj = load_project("car/project.yaml")
res = run_vehicle_motion(proj, VehicleMotionRequest({"roll": [0, 1, 2, 3]}), progress=lambda f, m: None)
ResultsStore(proj).save(res)                    # JSON record; res.to_dict() / RunResult.from_dict()
```

```python
from suspkin.model import load_hardpoints, build_corner
from suspkin.outputs.pose import solve_pose
from suspkin.forces import corner_loads, PatchLoad, CadFrame

hf = load_hardpoints("data/ulm019_front.yaml")
model = build_corner(hf.corners["FL"])
pose = solve_pose(model, wheel_centre_z=10.0, rack_travel=-5.0)
r = corner_loads(model, pose.q, PatchLoad(force=(-2000.0, 800.0, 1500.0), fx_brake=-2000.0),
                 cad=CadFrame.from_file(hf))
print(r.status, r.placards, r.member("pushrod").axial_N)        # N, tension +
print(r.pickup("LF").force_N, r.pickup("LF").force_cad_N)       # force on the chassis, vehicle and Creo frames
r.to_dict()                                                     # JSON-ready
```

```python
from suspkin.clearance import clearance_sweep, load_envelope
res = clearance_sweep("data/ulm019_front.yaml", load_envelope("studies/ulm019_envelope.yaml"))
for r in res.violations:
    print(r.pair, r.min_mm, r.bump_mm, r.rack_mm)  # signed clearance (mm) and the pose where it is smallest
```

```python
from suspkin.design import load_problem, run_design
res = run_design(load_problem("studies/ulm019_A_toggle.yaml"))
print(res.status, res.best.kkt_residual)
print(res.to_markdown())                      # moves, targets before -> after, constraints and multipliers
res.write_hardpoints("a1.yaml")               # in the input file's own frame and units

from suspkin.tolerance import run_tolerance, report_markdown
stack, mc, alloc = run_tolerance("data/ulm019_front.yaml", "studies/ulm019_C_tolerance_front.yaml", mc=500)
print(report_markdown(stack, mc, alloc))
```

```python
import suspkin
table = suspkin.sweep("data/ulm019_rear.yaml", bump=(-30, 30, 1))
print(table.select(bump_mm=0.0).row(0)["motion_ratio"], table.status[0])
```

## Theory and conventions

The specification is the team's Suspension kinematics theory reference. Code docstrings cite its sections,
for example "s06 Algorithm N step 6". In short: ISO 8855 axes (x forward, y left, z up), mm, N and radians
inside the code, outputs in mm and degrees, left-wheel template. See `docs/CONVENTIONS.md`. Places where the
code departs from the reference, or where the reference needed a correction, are logged in
`docs/theory_deviations.md`.

Exported logger channels carry this warning, and it applies to any use of them: logged wheel travel computed with
this MR is not independent evidence for validating this model (circularity; see the s11 validation section).

- Hardpoint input workbook (Excel, with a picture of every point; the recommended way to type a car's hardpoints):
  `docs/hardpoint_workbook.md`
- Hardpoint file format: `docs/hardpoint_format.md`; design and tolerance files: `docs/design_format.md`;
  clearance envelope: `docs/clearance_format.md`; CAD link: `docs/cad_link.md`; CAD picking: `docs/cad_pick.md`; load cases: `docs/loads_format.md`
- API and status: `docs/build_notes_phase1a.md`, `docs/build_notes_phase1b.md`, `docs/build_notes_phase2.md`,
  `docs/build_notes_phase3.md`, `docs/build_notes_forces.md`, `docs/build_notes_vehicle.md`; channels:
  `docs/CHANNELS.md`
- Changes: `CHANGELOG.md`
