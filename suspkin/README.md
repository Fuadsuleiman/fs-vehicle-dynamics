# suspkin

suspkin is the team's suspension kinematics tool. It solves one corner of a double-wishbone suspension in
natural (point) coordinates: the Cartesian coordinates of every moving hardpoint are the unknowns, and the
equations are link lengths, rigid-body conditions and drivers. From the solved points it computes the wheel
outputs (camber, toe, caster, KPI, scrub, trail, contact points, half-track change, recession, damper length).
The velocity solution gives exact derivatives with respect to travel.

What it covers (phases 1a and 1b):

- hardpoint files in YAML, with a validating loader (`suspkin.model.load_hardpoints`);
- the point-coordinate corner of s06: double wishbone, pushrod or pullrod to a rocker, damper, and rack
  steering or a fixed toe link;
- Newton's method with the s06 safeguards (Algorithm N), continuation through travel (Algorithm C),
  velocity and acceleration solves, and a closed-form oracle;
- the s02–s05 outputs (wheel geometry, instant centres, kinematic roll centre, roll camber and steer,
  anti-geometry, motion ratio, steering and Ackermann) and s07 hardpoint sensitivities, checked against
  Blundell & Harty's §4.10 ADAMS results and textbook cases;
- the team spreadsheet importer, a sweep API and command line, and the ULM019 cross-check against the team's
  Simscape and MATLAB results (`reports/ulm019_crosscheck.md`).

`docs/build_notes_phase1a.md` and `docs/build_notes_phase1b.md` describe the API and the remaining gaps.

## Install

Python 3.10 or newer. From this folder:

```bash
pip install -e .            # numpy, scipy, pyyaml, openpyxl
pip install -e ".[test]"    # adds pytest
```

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

- Hardpoint file format: `docs/hardpoint_format.md`
- API and status of this phase: `docs/build_notes_phase1a.md`
- Changes: `CHANGELOG.md`
