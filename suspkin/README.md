# suspkin

suspkin is the team's suspension kinematics tool. It solves one corner of a double-wishbone suspension in
natural (point) coordinates: the Cartesian coordinates of every moving hardpoint are the unknowns, and the
equations are link lengths, rigid-body conditions and drivers. From the solved points it computes the wheel
outputs (camber, toe, caster, KPI, scrub, trail, contact points, half-track change, recession, damper length).
The velocity solution gives exact derivatives with respect to travel.

What it covers (phases 1a, 1b, 2, 3 and forces):

- hardpoint files in YAML, with a validating loader (`suspkin.model.load_hardpoints`);
- the point-coordinate corner of s06: double wishbone, pushrod or pullrod to a rocker, damper, and rack
  steering or a fixed toe link;
- Newton's method with the s06 safeguards (Algorithm N), continuation through travel (Algorithm C),
  velocity and acceleration solves, and a closed-form oracle;
- the s02–s05 outputs (wheel geometry, instant centres, kinematic roll centre, roll camber and steer,
  anti-geometry, motion ratio, steering and Ackermann) and s07 hardpoint sensitivities, checked against
  Blundell & Harty's §4.10 ADAMS results and textbook cases;
- the team spreadsheet importer, a sweep API and command line, and the ULM019 cross-check against the team's
  Simscape and MATLAB results (`reports/ulm019_crosscheck.md`);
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
  (`suspkin.forces.rollcentre`). ULM019 loads: `reports/ulm019_loads.md` (team-estimate inputs).

The hardpoint YAML is the single source of truth: the solver never reads CAD.

`docs/build_notes_phase1a.md`, `docs/build_notes_phase1b.md`, `docs/build_notes_phase2.md` and
`docs/build_notes_phase3.md` and `docs/build_notes_forces.md` describe the API and the remaining gaps;
`docs/design_format.md` the design-problem and tolerance file formats, `docs/loads_format.md` the load-case file and
the loads CSV, `docs/clearance_format.md` the clearance envelope, `docs/cad_link.md` the CAD link (and what
the team must provide to import the real ULM019 STEP files).

## Install

Python 3.10 or newer. From this folder:

```bash
pip install -e .            # numpy, scipy, pyyaml, openpyxl
pip install -e ".[test]"    # adds pytest
pip install -e ".[cad]"     # optional: OpenCascade (cadquery-ocp) for the STEP import and export
pip install -e ".[check]"   # optional: python-fcl and trimesh, extra cross-checks of the clearance distances
```

The tests that need OpenCascade or python-fcl skip cleanly when they are missing.

## Run the tests

```bash
cd suspkin
pytest
```

`tests/unit/` holds the package tests. `tests/reference/` holds the theory reference's test-case YAMLs and
reader scripts, copied unchanged apart from paths (see `tests/reference/README.md`).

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
python -m suspkin export-tables data/ulm019_front.yaml --out tables/      # lap-sim and logger CSVs
python scripts/ulm019_clearance_study_b.py   # regenerates reports/ulm019_clearance_study_b.md (about 1 min)
python scripts/phase3_gate_summary.py        # the phase-3 exit-gate numbers
python -m suspkin loads data/ulm019_front.yaml --cases studies/ulm019_loads.yaml --out front_loads.csv
python scripts/ulm019_loads_report.py        # regenerates reports/ulm019_loads.md and reports/ulm019_loads/*.csv
python scripts/forces_gate_summary.py        # the forces gate numbers (Blundell 4.10 ADAMS loads etc.)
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

- Hardpoint file format: `docs/hardpoint_format.md`; design and tolerance files: `docs/design_format.md`;
  clearance envelope: `docs/clearance_format.md`; CAD link: `docs/cad_link.md`; load cases: `docs/loads_format.md`
- API and status: `docs/build_notes_phase1a.md`, `docs/build_notes_phase1b.md`, `docs/build_notes_phase2.md`,
  `docs/build_notes_phase3.md`, `docs/build_notes_forces.md`
- Changes: `CHANGELOG.md`
