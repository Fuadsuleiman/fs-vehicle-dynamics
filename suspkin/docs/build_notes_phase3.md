# Build notes, phase 3: clearance, CAD link and exports

Branch `suspkin/phase3`, on top of phase 2 (`suspkin/phase2`, c99d0b6). Section references (s01, s02, s11 …) are to
the team's Suspension kinematics theory reference, which has no clearance or CAD section (D27, D28): the method notes
and the project plan's agreed CAD rules were used instead. Every number below comes from a test in `tests/`, from
`python scripts/phase3_gate_summary.py` (gate values) or from `python scripts/ulm019_clearance_study_b.py` (which
writes `reports/ulm019_clearance_study_b.md`).

## 1. What was added

```text
src/suspkin/
├── clearance/
│   ├── geometry.py      Capsule, Sphere, Box, Revolved, Mesh; analytic distances; STL reader
│   ├── scene.py         envelope file (suspkin.envelope/1), defaults (assumptions), upright frame, scene, pair rules
│   └── check.py         bump × rack sweep, ClearanceResult (per-pair minimum + pose, map, CSV, markdown), plot,
│                        clearance_output (for design)
├── cad/
│   ├── step.py          OCP only: XCAF read with global placements, unit detection, named-point STEP writer,
│   │                    sphere / cylinder fits, STEP tessellation for chassis meshes
│   └── link.py          map file (suspkin.cadmap/1), naming rule, workbook and template import, checks, diff,
│                        export (STEP + CSV)
├── export.py            lap-sim tables, damper-pot and rocker-angle logger tables with polynomial fits
├── design/problem.py    + constraint type min_clearance
└── __main__.py          + clearance, cad-import, cad-export, export-tables
studies/ulm019_envelope.yaml                      assumed 13 in rim, link and rod-end sizes, required clearances
scripts/ulm019_clearance_study_b.py, scripts/phase3_gate_summary.py
reports/ulm019_clearance_study_b.md, reports/ulm019_clearance/   (per-option maps and reports)
docs/clearance_format.md, docs/cad_link.md
```

`pyproject.toml`: version 0.4.0, extras `cad = [cadquery-ocp]` and `check = [python-fcl, trimesh]` (test cross-checks
only). The core dependency list is unchanged.

## 2. API

| Call | Returns / notes |
|---|---|
| `clearance.clearance_sweep(corner, env=None, bump=None, steer=None, corner_id=None)` | `ClearanceResult`: `bumps`, `racks`, `pairs`, `table[pair]` (n_rack × n_bump signed clearance, NaN where a pose failed), `status`, `results` (`PairResult`: `min_mm`, `required_mm`, `bump_mm`, `rack_mm`, `point_a`, `point_b`, `.clash`, `.ok`), `.clashes`, `.violations`, `.min_map()`, `.to_csv()`, `.to_markdown()` |
| `clearance.load_envelope(path)` / `envelope_from_dict(doc)` | `Envelope`; `EnvelopeError` on a bad file; None = defaults |
| `clearance.pair_distances(model, q, env)` | {pair: (clearance, point_a, point_b)} at one pose |
| `clearance.build_scene(model, q, env)`, `upright_frame(X, spin_sign)` | primitives at a pose; (C, R) of the upright |
| `clearance.geometry.distance(p1, p2)` and `capsule_capsule`, `capsule_sphere`, `capsule_box`, `capsule_revolved`, `capsule_mesh` | `Distance(value, point_a, point_b)` |
| `clearance.clearance_output(env, pair)` | an `OutputFn` for `suspkin.design` |
| `cad.link.cad_import(step, cmap, out=None, previous=None)` | `CadImportReport`: `ok`, `issues`, `warnings`, `points`, `fits`, `units`, `checks`, `diff`, `documents`, `written`, `.to_markdown()`; writes only when OK |
| `cad.link.cad_export(yaml, out_step, csv_path=None, names='auto', prefix='HP_', unit='mm', both_sides=False)`, `export_points(yaml, names, both_sides)` | rows written (file frame and units) |
| `cad.link.load_cadmap(path)` / `cadmap_from_dict`, `resolve_name(name, cmap)`, `diff_documents(new_doc, old_path)` | |
| `cad.step.read_step(path)`, `write_step(path, Node, unit)`, `step_length_unit(path)`, `fit_sphere(shape)`, `fit_cylinder_midpoint(shape)`, `mesh_step(path)` | OCP layer |
| `export.export_tables(corner, out_dir, bump=(-30, 30, 1), deg=3)` | `ExportResult(files, fits: {damper, rocker: PolyFit}, n_failed)` |
| CLI | `clearance` (exit 0 / 2 clash, below required or unsolved / 1 input), `cad-import` (0 / 1), `cad-export` (0 / 1), `export-tables` (0 / 2 if a row failed) |

Formats: `docs/clearance_format.md`, `docs/cad_link.md`; `min_clearance` in `docs/clearance_format.md`.

## 3. How it works

- **Primitives on the solved pose.** Links are capsules between their two solved end points; rod ends spheres at the
  joint; the rim a solid of revolution about the s02 spin axis C + t·a (the rim's inner profile, t along a outboard);
  the caliper a box in an upright frame built from upright points only (C, a and the steering axis L → U with its
  a-component removed; D27). Chassis boxes and meshes are body-fixed. Nothing is carried by joint angles.
- **Distances** (all signed except meshes): closed-form segment–segment and point–segment; the box SDF minimised
  along the core segment (convex, one minimum); the rim by the exact meridian-plane distance (the closest point of a
  solid of revolution lies in the query point's half-plane), minimised along the segment by ≤ 2 mm sampling plus
  Brent refinement of every local minimum; meshes by exact segment–triangle distances.
- **Pairs.** Every link and rod end against the rim, caliper and chassis; links sharing no end point against each
  other; ends attached to the other body trimmed by 30 mm (pushrod end on its wishbone, chassis pickups in boxes);
  never trimmed against the rim. Configurable (`pairs`, `ignore`, `required`).
- **Sweep.** The same Algorithm C continuation as `suspkin.sweep` (bump at zero rack, then rack at each bump); a
  failed grid point keeps its status and NaN clearances. Roll is not a grid axis (D27).
- **CAD import.** XCAF walk with accumulated placements; OpenCascade converts the STEP length unit to mm, the header
  unit is parsed and reported, and `units:` overrides a wrong header. Workbook mode replaces X, Y, Z of the workbook's
  Hardpoints rows and runs `suspkin.io.xlsx_import`'s own `_frame`, `_corner_doc`, `_add_derived` and
  `_import_checks` (no conversion code is duplicated). Template mode replaces the points of a hardpoint file. Then the
  link-length, track, wheelbase, s06 input, unit-spacing, left/right and change checks.
- **Exports.** One `suspkin.sweep` in z_W at zero rack; damper travel is the compression from static (s01/s05 MR
  direction), so dz_W/dx = 1/MR; cubic least-squares fits with RMS and max residual in the header. Every export
  header carries the s11 circularity warning.

## 4. Tests and gate results

`pytest` from `suspkin/`: **680 passed, 10 skipped, 0 failed** (about 3.5 min, with cadquery-ocp and python-fcl
installed). Phase 2 had 644 passed, 10 skipped; the 36 new tests are in four files. Without OCP `test_cad.py` (10
tests) skips as a whole and `test_core_works_without_ocp` (in `test_export.py`) still runs; without python-fcl one
geometry test skips.

| File | Tests | What they check |
|---|---|---|
| `test_clearance_geometry.py` | 10 | closed forms (crossing / parallel / collinear capsules, box faces / edges / penetration, polygon SDF, cylinder end faces); 40 random capsule pairs and spheres, 30 random boxes and 12 random rims against brute-force sampling (k-d tree); capsule in a cylinder = R − max ρ − r to 1e-6; mesh = box outside; dispatch; STL ASCII and binary; python-fcl capsule and box distances to 1e-3 mm (skipped without fcl) |
| `test_clearance.py` | 12 | scene attached to the pose (rigid upright frame, caliper moves with it), pair rules, envelope errors, **gate**: clean geometry, pushrod through the upper wishbone (analytic), tie rod in a cylinder (analytic), tie rod moved into the rim (dense and 3-D brute force), reports, failed grid points, `min_clearance` design constraint (Jacobian against differences, converged run meets it), CLI |
| `test_cad.py` | 10 | naming rule; nested placements; **gate** round trips (ULM019 workbook mode, both axles; Blundell template mode in metres) with solver outputs; mm vs m, mislabelled file rejected then fixed by `units:`; missing and duplicate names; sphere-band and bush fits; left/right mirror check and a flagged 2 mm asymmetry; diff against the previous file; CLI |
| `test_export.py` | 4 | lap-sim columns equal the sweep, units and warning in every header; damper table monotonic, fit slope at static = 1/MR (2e-3), table slope = 1/MR; rocker table; Blundell without rocker; CLI; the core, clearance and CSV export run with OCP blocked |

Gate values (`scripts/phase3_gate_summary.py`):

- **Clearance, seeded clashes.**
  - Pushrod through the upper wishbone (s06 illustrative corner, PI moved 56 mm forward): the checker's minimum
    −2.1699 mm at bump −30, rack −20 equals the analytic line distance's minimum at the same pose; largest error
    over the 35-point grid 3.2e-14 mm. Clear at ride height (a rebound-only clash).
  - Tie rod in a cylinder about the spin axis seeded 3 mm inside the largest tie-rod radius: −3.0000 mm at bump +30,
    rack −25, the analytic worst pose; largest error 1.2e-12 mm.
  - Tie rod moved into the assumed rim (F11 60 mm down): −4.3846 mm at bump −30, rack −25, the argmin of an
    independent dense evaluation (20 001 points per segment); largest error over 55 poses 4.4e-6 mm. At that pose
    with the rim enlarged by 20 mm (a separated case), a 3-D brute-force sampling of the rim surface agrees within
    0.1 mm (test).
  - Clean geometry: ULM019 front as built, default envelope, bump ±30 mm × rack ±15 mm: 0 clashes, smallest
    clearance 1.17 mm.
- **CAD round trip** (ULM019 front + rear exported in the Creo frame, placed in two nested rotated and translated
  sub-assemblies, re-imported through the workbook): every point within 1.1e-9 mm (front, 19 points) and 7.9e-10 mm
  (rear, 18 points) against the 0.01 mm gate; wheelbase 1549.8 mm; the solver's sweep (65 rows × 63 outputs front with
  steer, 13 × 58 rear) agrees to 9.5e-10 relative (STEP keeps 13 significant digits) with identical statuses.
  Blundell (template mode, metres): within 1e-8 mm, outputs to 1e-9 relative.

## 5. ULM019 study B with the rim envelope (`reports/ulm019_clearance_study_b.md`)

Grid: bump −20 … +30 mm (inside the stated damper travel), rack ±30 mm, 5 mm steps. Envelope (all assumptions):
13 in rim with barrel radius 150 mm, 161 mm under the bead seats, 177.8 mm between bead seats, rim centre plane at
F01; wishbones 19 mm, tie rod and pushrod 16 mm, rod ends 22 mm; no caliper, disc or hub; required 5 mm to the rim,
3 mm between links.

- **F11 and the tie rod against the rim: every option stays feasible.** Tie rod to rim 30.0 (current), 35.5 (B0),
  30.8 (B1), 35.2 (B2), 31.6 mm (B3); the F11 rod end 43.8, 41.5, 52.1, 37.4, 33.5 mm. B3 (F11 27 mm outboard,
  25 mm rearward) brings the rod end 10 mm closer than today. Tie rod to the other links ≥ 6.7 mm everywhere.
- **All pairs, against the assumed envelope: the pushrod reaches the assumed rim's inboard edge at full rebound
  and large lock** (statement revised by the phase-3 review, `docs/review_phase3.md`). The limiting pair is the
  pushrod, about 45–50 mm from its wishbone end F13, against the inboard edge corner of the assumed rim: −8.9 mm
  (current, rack −25), −1.7 (B0), −10.8 (B1), −1.0 (B2), −0.4 mm (B3) at ±30 mm rack and bump −20 mm. On the current
  car that pose has the inner wheel at about 38° of steer, 2.9 mm of rack before the tie-rod toggle and well past the
  Setup sheet's 28° lock estimate; limited to 28° of wheel steer the overlap is about −3.5 mm, to 25° about −1.6 mm,
  and at zero steer the pushrod clears the assumed rim by 7 mm at full rebound. At ±25 mm rack B0, B2 and B3 are at
  1.0 / 1.5 / 1.9 mm (below the 5 mm requirement), the current car and B1 overlap; at ±15 mm rack the options have
  4.5–5.2 mm and the current car 3.4 mm.
- This is a flag to check in CAD, not a demonstrated interference. The barrel radius has no effect; the result is
  set by the axial position of the rim's inboard edge (about 0.8 mm per mm), its lip radius and the pushrod
  diameter. With a 161 mm lip the current car is clear up to 28° of steer when the inboard edge is within about
  97 mm of F01 (assumed: 100.9 mm), and has 5 mm when it is within about 91 mm. With the real rim and caliper
  drawing the run is `python scripts/ulm019_clearance_study_b.py` after editing `studies/ulm019_envelope.yaml`.

## 6. What the team must provide to run the CAD import on the real ULM019 STEP files

The full list with reasons is in `docs/cad_link.md`. In short:

1. The front and rear corner (or car) STEP files in the Creo frame (+Z fwd, +Y up, +X left), AP214/AP242 with names,
   and the export unit.
2. One named datum point per hardpoint, named `HP_F01` … `HP_F22` and `HP_R01` … `HP_R21` (prefix optional), or an
   `aliases:` table from their own names; blank ARB rows need none. Check on the first export that every point is
   listed as "named point" (Creo must write the datum points as geometry; coordinate systems are not read).
3. For points that cannot be datum points: the name of the solid carrying a true spherical (ball, spherical bearing)
   or cylindrical (bush) face, as a `fits:` entry.
4. The workbook `Team/Hardpoints/FS_Car_Suspension_Input.xlsx` (Setup sheet: CAD axes, units, alignment, layout).
5. Optionally right-side points with `_R` for the mirror check, the previous YAMLs for the change report, and a past
   car's STEP with its known hardpoints for the regression set.

Then: `python -m suspkin cad-import car.step --map names.yaml --out data/ulm019.yaml --previous data/ulm019_front.yaml
--report cad_import.md`.

## 7. Gaps

1. **Assumed geometry.** Every clearance number uses the assumed 13 in rim, link and rod-end sizes; no caliper, disc,
   hub, upright body or tyre is modelled. The largest unknown is the axial position of the rim's inboard edge
   (width and flange thickness; F01 is the rim mid-plane per the sheet), then its lip radius (review phase 3).
2. **Named coordinate systems** are not read (D28); hardpoints must be exported as points. Datum-point export from
   Creo was not tested with a real Creo file: the fixtures are generated with OpenCascade.
3. **No real CAD regression car.** The regression set is Blundell §4.10 and ULM019 from their YAMLs; a past car STEP
   is needed.
4. **Creo macro.** The CSV format is documented, but no Creo macro is provided (the Creo API could not be verified).
5. **Mesh distances** are unsigned (an overlap reads −radius) and O(n_triangles) per capsule; large chassis meshes
   should be decimated. Fixed chassis items against the rim (wheel to chassis, tyre envelope) are not checked.
6. **Clearance sweep speed**: about 15 s for a 11 × 13 grid with 41 pairs; the `min_clearance` constraint is
   piecewise smooth (the closest feature can switch), which SLSQP tolerates but which is not differentiable at a
   switch.
7. **Exports**: tables at zero rack only (no steer tables), symmetric-heave roll centre, track at the contact point of
   a symmetric axle; the logger fits are polynomials fitted to the model, valid only inside their stated range.
8. **Code health.** Ruff C901 flags `cadmap_from_dict` (17), `envelope_from_dict` (17), `auto_pairs` (14) and the
   phase-2 `_constraints` (now 16) and `problem_from_dict` (13); no mypy run.
9. Deviations D27–D28 are in `docs/theory_deviations.md`.
