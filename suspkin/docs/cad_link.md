# CAD link (`suspkin.cad`)

The hardpoint YAML is the **single source of truth**: the solver never reads CAD. The CAD link converts in both
directions and checks.

**Picking on solids.** When the CAD model has no named datum points, the user picks every hardpoint on the 3D
assembly: a spherical joint's sphere, a bush's cylinder, a disc. Each pick is snapped to the exact B-rep geometry
by `suspkin.cad.pick`, the headless engine of the picking GUI. It exports the same hardpoint YAML through this
module's writer, with provenance per point, and re-locates the picks in a revised STEP file. See `docs/cad_pick.md`
and `python -m suspkin cad-pick`. Nothing is assigned automatically.

Install the optional extra: `pip install suspkin[cad]` (OpenCascade through `cadquery-ocp`, module `OCP`). The core
package, the clearance checker and the CSV export work without it; the STEP calls raise an `ImportError` that names
the extra.

## Agreed rules (project plan) and where they are implemented

| rule | implementation |
|---|---|
| Naming rule in CAD: every hardpoint is a named reference point or coordinate system | Named points: a part or component instance holding one vertex, or a named vertex sub-shape. Names resolved by the map file's rule (below). `cad-import` does not read named coordinate systems: the XCAF shape tree holds shapes, and a STEP coordinate system has none (D28). The pick engine reads them from the STEP entity model as candidate hardpoints that the user assigns (`docs/cad_pick.md` section 5). That reader is tested on synthetic files, not yet on a real CAD export |
| Read names and assembly placement through XCAF, always global | `cad.step.read_step`: walks the XCAF tree from the free shapes and multiplies every component placement into its parent's. Tested with points inside two nested, rotated and translated sub-assemblies |
| Geometric fitting as a fallback, fit quality reported | `fits:` in the map file: sphere centre from the spherical faces of a named shape (least squares on surface samples), or the axis of a cylindrical face intersected with the mid-plane of its axial extent; RMS and maximum residual reported; an RMS above `fit_rms_max_mm` (0.05) is an error |
| One vehicle convention on import | ULM019 (`workbook:` mode): the points go through `suspkin.io.xlsx_import`'s own frame, origin and alignment code (Creo +Z forward, +Y up, +X left; x = 0 on the front axle line, y = 0 on the centreline, z = 0 on the tyre bottom F03 / R03). Any other car (`template:` mode): the template file's conventions |
| Automatic import checks | every expected point present or fitted; conflicting duplicates rejected (same-place duplicates warned); link lengths in range; every s06 model input check; track and (with both axles) wheelbase in range; a median point spacing far from 10–5000 mm is reported as a unit error; left/right agreement when right-side points are present (asymmetry above `symmetry_tol_mm` flagged); change since the previous file (every point's move in the reference frame) |
| Two-way link, re-import identical | `cad-export` writes STEP (named points) and CSV; the exit-gate test exports ULM019 front + rear and Blundell, re-imports, and finds every point within 1e-8 mm and identical solver outputs |
| Regression set from a past car | Blundell §4.10 (template mode, metres) and ULM019 (workbook mode) are the set today; add a real past-car STEP with its known hardpoints when one is available |

## Map file (`schema: suspkin.cadmap/1`)

```yaml
schema: suspkin.cadmap/1
workbook: ../../Team/Hardpoints/FS_Car_Suspension_Input.xlsx   # ULM019 mode: frame, alignment, topology from Setup
# template: ../data/blundell.yaml                              # or: any hardpoint file (its frame and topology)
alignment: setup            # workbook mode: static camber/toe from the Setup sheet (default) or 'cad' (F02/R02)
axles: [front, rear]        # default: the axles with at least one point in the STEP file
units: auto                 # or mm | m | in: the unit of the numbers in the file, overriding a wrong STEP header
naming:
  prefix: HP_               # stripped (default HP_)
  right_suffix: _R          # marks right-side points (default _R), used for the left/right check
  aliases: {LOWER_BALL_JOINT_FL: F06, "Tie rod outer FL": F11}   # descriptive names -> sheet ID or point key
  pattern: 'PT-(?P<id>[FR]\d\d)(?P<side>-R)?'                   # optional regex with a group 'id'
fits:
  F06: {shape: LBJ_BEARING, type: sphere}
  F04: {shape: LF_BUSH, type: cylinder}
checks: {link_length_mm: [10, 1000], track_mm: [900, 1600], wheelbase_mm: [1525, 2000], symmetry_tol_mm: 0.5,
         change_tol_mm: 0.01, fit_rms_max_mm: 0.05}
```

Names are upper-cased; spaces become underscores. After the prefix and suffix are removed, a name resolves to a ULM019
sheet ID (F01–F22, R01–R21) or a suspkin point key (LBJ, SP_CAD, …; `FL.LBJ` when a template has several corners).
Names that do not resolve are ignored. In workbook mode F02 is the CAD spin-axis point and F03 the tyre-bottom
point, exactly as typed on the sheet.

## Commands

```bash
python -m suspkin cad-import car.step --map names.yaml --out data/ulm019.yaml [--previous old.yaml] [--report r.md]
python -m suspkin cad-export data/ulm019_front.yaml --out points.step [--csv points.csv] [--names auto|sheet|key]
                             [--prefix HP_] [--unit mm|m|in] [--both-sides]
```

`cad-import` with both axles writes `<stem>_front.yaml` and `<stem>_rear.yaml`; nothing is written when any check
fails (exit 1, the errors are printed). `cad-export` writes the points in the hardpoint file's own frame and units
(the Creo frame for the ULM019 files), as one part per point named `HP_<name>` in an assembly per corner;
`--both-sides` adds the mirrored right corner of a symmetric file with suffix `_R`.

## The CSV for a CAD macro

`cad-export --csv` writes one row per point: `name, sheet_id, key, corner, side, x, y, z`, with the frame, units and
origin offset in `#` header lines. The coordinates are in the hardpoint file's frame and units, so for ULM019 they are
Creo coordinates in mm and can be placed directly in the car assembly's coordinate system. A Creo user would read the
file with a short macro or script in whatever automation the team already uses (for example a program that creates
one datum point per row, named after the `name` column, in the assembly's default coordinate system), or by converting
the rows into the point-file format that their Creo version's datum-point import accepts. We could not verify Creo's
API or its point-file format here, so no Creo commands are given; the STEP file is the route this repository tests.
Whatever route is used, re-export the points from Creo as STEP and run `cad-import` with `--previous`: the diff
must show no point moved more than 0.01 mm.

## What the team must provide to run the import on the real ULM019 STEP files

1. **The STEP files** of the front and rear corner assemblies (or the whole car) in the Creo frame (+Z forward, +Y up,
   +X car left), AP214 or AP242, exported with names (Creo's STEP export settings that keep feature and component
   names), and a note of the export unit.
2. **One named datum point per hardpoint**, named by the sheet ID (`HP_F01` … `HP_F22`, `HP_R01` … `HP_R21`; the
   `HP_` prefix is optional) or by a name in an `aliases:` table that the team writes once. Blank sheet rows (the
   ARB points of a car without an ARB) need no point. F02 is the second spin-axis point, F03 the undeflected tyre
   bottom, F12 the rack centre, as on the sheet. Datum points must be exported as geometry: check on the first export
   that `cad-import` lists every point as "named point" (if Creo writes datum points without a vertex, place each
   hardpoint as a tiny named part or a named sketch point instead). `cad-import` does not read coordinate systems.
   `cad-pick list-faces` lists the named coordinate systems it finds as candidates. Alternatively, pick the
   hardpoints on the solids with `suspkin.cad.pick` (`docs/cad_pick.md`).
3. For any hardpoint that cannot be a datum point, the **name of the solid** that carries it and the fit type: a
   spherical bearing or ball (sphere) or a bush (cylinder). The face must be a true sphere or cylinder in the STEP
   file (not tessellated); the import reports the residual.
4. **The workbook** `Team/Hardpoints/FS_Car_Suspension_Input.xlsx` with its Setup sheet (CAD axes, units, static
   alignment, layout, rod attachment, symmetry); its Hardpoints rows supply the labels, the CAD supplies X, Y, Z.
5. **Right-side points** (`_R` suffix) if the team wants the left/right mirror check; otherwise only the left side.
6. The **previous YAML** (`data/ulm019_front.yaml`, `_rear.yaml`) for the change report, and a decision on the
   tolerance for "changed" (default 0.01 mm).
7. A **past car** STEP with its known hardpoint file, to add to the regression set.
