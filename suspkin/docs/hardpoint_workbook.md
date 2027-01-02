# Hardpoint workbook (`suspkin.workbook/1`)

An Excel workbook made for suspkin. Every point the software needs is listed with its symbol, its plain name, a
picture of where it is on a corner, and which centre to measure. You type the numbers exactly as your CAD gives them,
in your CAD's own axes and units, and the importer turns them into hardpoint files (`suspkin.hardpoints/1`,
`docs/hardpoint_format.md`) and a project with the car data. It is the recommended way to give suspkin a car's
hardpoints by hand. The team's old suspension input sheet still imports exactly as before (`import-xlsx`, and
`import-workbook` tells the two apart).

## Make one

- App: File, New hardpoint workbook… Choose each axle's suspension, spring and damper layout and steering, your CAD's
  units and axes, and whether the right side mirrors the left.
- Command line:

```bash
python -m suspkin workbook-template --out hardpoint_workbook.xlsx \
    [--front-layout pushrod:lower_wishbone] [--rear-layout pullrod:upper_wishbone] \
    [--front-steering rack] [--rear-steering fixed_toe_link] \
    [--topology double_wishbone | --rear-topology solid_axle ...] [--front-variant five_link] \
    [--units mm|m|in] [--forward=+X] [--up=+Z] [--origin X Y Z] [--asymmetric]
python -m suspkin workbook-template --fill-from project.yaml --out car.xlsx   # a workbook filled with a car
```

A minus axis code needs the `=` form (`--forward=-Z`), as argparse reads `-Z` as an option.

The layouts are the STEP import's spring paths: a pushrod or pullrod on the lower wishbone, upper wishbone or upright
driving a rocker, or a direct-acting damper on one of them. The workbook is generated from the same definitions the
importer reads with (`suspkin/io/workbook/spec.py`): the point keys and their needed-ness per option
(`model.hardpoints.required_points`), the plain names (the app's), the units and CAD axis codes (`model.frames`), the
Car data form's fields (`server/cardata.py`) and the CAD import's check ranges (`cad/link.py`). Nothing in it is kept
by hand.

![New hardpoint workbook](../desktop/docs/screenshots/workbook-new.png)

## The sheets

Arial throughout, sentence case, suspkin's palette. Light yellow cells are the only cells to edit; the README sheet
has the colour legend.

| Sheet | What it holds |
|---|---|
| README | How to fill it in (six steps), the colour legend, the frame, what the pictures show and when they do not |
| Setup | The car name and category; the units (mm, m, in); the CAD axis pointing forward and the one pointing up, with a live "your CAD X axis points ..." readout and a picture of suspkin's axes; where your CAD origin is (in words) and suspkin's origin in your CAD coordinates; "Right side: mirror the left"; per axle the push or pull rod, what it attaches to, what the damper attaches to and the steering (rack or toe link, fixed, no steering), the loaded tyre radius and the front rack travel; then the car data of the Car data form, each with its unit and a one-line reason; then the ground clearance points (from 0.3.2, docs/clearance.md): the five default points with a picture of where each is on a generic car (side and front view, the point in red) and three rows for points of your own, X, Y, Z in your CAD's units and axes. The import writes them into the project's `ground_clearance` block in the car's frame (never into the hardpoint files); a row with only some of X, Y, Z is an error naming its cells |
| FL, FR, RL, RR | One row per point: picture, symbol, plain name, where to measure, X, Y, Z, source note, status |
| Checks | Live checks with a summary line on top |
| Example | The generic FS car (`data/examples/generic_fs_car`), filled in: the expected format. Not read by the importer |
| Lists (hidden) | The dropdown lists, the frame table of the 24 axis-code pairs, the record of what the workbook was made for |

![README](../desktop/docs/screenshots/workbook-readme.png)

![Setup](../desktop/docs/screenshots/workbook-setup.png)

### Corner sheets and pictures

Every row has a picture: a generic double wishbone corner in a front view (the wheel on the right) and a side view
(from the car's left, the front of the car to the left, so "front pivot" and "rear pivot" cannot be confused). The
point is red, the parts it belongs to are in their link-family colours and named under the front view, everything
else is grey. Where a part's place varies between cars (the tie rod or toe link, where the push or pullrod attaches,
the rocker and the damper), a line under the front view says the drawn place is only indicative. The "Where to measure"
text names the joint itself, for example "the toe link's inner joint: on the bolt axis of its chassis bracket, at the
mid-gap between the lugs", wherever the car has it.

The pictures are generic drawings of a made-up corner, never a team's CAD. They are drawn for the 9 spring paths times
rack or toe link, 283 PNG files shipped in `suspkin/io/workbook/img/`. `python scripts/make_workbook_pictures.py`
regenerates them from the Python renderer `suspkin/io/workbook/pictures.py` (Pillow, the bundled Source Sans 3), and
`--check` compares the shipped files with a fresh render. A workbook shows the pictures of the layout chosen when it
was made. If Setup then names another layout, the rows still follow Setup (a point not needed turns grey), and Checks
warns that the pictures were drawn for another layout.

The other topologies of `docs/TOPOLOGIES.md` get their sheets with plain names and "where to measure" but no
pictures. These are the MacPherson strut, the multilink (five and four link), the trailing and semi-trailing arm, and,
as one sheet per axle, the solid axle (the four-link example's locators) and the twist beam. The README sheet says so.

![A corner sheet filled with the generic car](../desktop/docs/screenshots/workbook-corner.png)

The status column turns green (ok), amber (check), red (to fix) or grey (not needed, optional, mirrored) through
conditional formatting on a hidden severity column.

![Wrong rows: a partial row, a point on the other side, a missing point](../desktop/docs/screenshots/workbook-corner-wrong.png)

### Checks

All formulas use Excel 2007 functions (`INDEX`, `MATCH`, `COUNTIFS`, `IFERROR`, `SQRT` ...), and a recalculation
gives no formula error in any state of the workbook (tested with LibreOffice). Each row has a status and a severity:

| Check | Red | Amber |
|---|---|---|
| Setup: car name, units, CAD axes, origin, mirror switch, each axle's dropdowns, a damper on a rocker without a rod, the loaded radius (unless CP is given) | invalid or missing | no car name; pictures drawn for another layout |
| Car data (FS ranges, from 0.3.1) | a spring rate outside 2 to 1000 N/mm, with a hint ("did you mean 45 N/mm (the value looks like N/m)?", or lbf/in); compressed at ride height outside the stroke; a value that is not a car's at all (damper stroke outside 5 to 400 mm, bump-stop gap outside 0 to 300 mm, mass outside 50 to 3000 kg, CG height outside 50 to 1500 mm with a value in metres named, a share outside 0 to 1 with a percentage named) | a spring rate of 2 to 5 or 500 to 1000 N/mm; outside the FS ranges: damper stroke 20 to 150 mm, bump-stop gap 0 to 100 mm, mass 150 to 450 kg, CG height 150 to 450 mm, weight split and brake bias 0.3 to 0.8 |
| Every needed point given | text in a number cell; partial rows; missing points | |
| Every symbol, and every Setup item, on one row only | a copied row (the importer names both cells) | |
| Coordinates in the unit chosen (a likely unit slip) | every coordinate under 20 mm, or one over 20 m | |
| The numbers are in the unit chosen | the track and the wheelbase fit the FS ranges only in another unit ("these look like inches") | |
| Points on the corner's own side | an exported corner with its wheel centre or most points over the centreline (typed with the other side's sign); an outboard point more than 100 mm over; a chassis point across the centreline while most of the others are on the corner's side (a sign slip) | a chassis point on the centreline; most chassis points across (a geometry or frame like that on purpose) |
| Track (2 x wheel centre y) and wheelbase | | outside the CAD import's FS ranges (900 to 1600 mm, 1525 to 2000 mm) |
| Link lengths: wishbone legs, upright, tie rod or toe link, push or pullrod, damper eye to eye, spin axis | | outside the usual FS range (150 to 750, 120 to 400, 100 to 700, 150 to 700, 120 to 450, 10 to 300 mm), shown in the chosen unit |
| Static alignment per corner, from WC and SP (the solver's conventions, `outputs/wheel.py`) | camber over 10°, toe over 5°, the message naming the points ("camber 32.0 deg from WC and SP: check WC and SP") | camber over 4°, toe over 1.5° |
| Caster and KPI per corner, from LBJ and UBJ | steered axle: caster outside −5 to 15°, KPI outside −5 to 20°; unsteered (fixed toe link): beyond ±30° | unsteered axle outside those ranges |
| The wheel axis | WC and SP under 5 mm apart; SP not inboard of WC; the spin axis more than 15° from lateral; WC not outboard of LBJ, UBJ and TRO (MacPherson: LBJ and TRO) | WC and SP 5 to 20 mm or over 150 mm apart |
| The upright's envelope | LBJ, UBJ, TRO (and PO on the upright or a wishbone) more than 350 mm from WC: a unit or sign slip | |
| The tie rod or toe link | TRO not outboard of TRI | |
| The order of the points | a wishbone's front pivot less than 20 mm ahead of its rear pivot; UBJ not above LBJ; a ball joint not outboard of its pivots; the upper pivots more than 10 mm below the lower ones | the upper pivots within 10 mm of the lower ones' height |
| Rocker axis RA1 to RA2 | under 5 mm | under 15 mm ("use the two bearing mid-planes, as far apart as the rocker allows") |
| The ground under each corner (WC height minus the loaded radius) | left and right of an axle more than 20 mm apart | left and right 5 to 20 mm apart; front and rear more than 50 mm apart |
| Left and right, per point, when both are given | | more than the CAD import's symmetry tolerance (0.5 mm) apart; over 10 mm: "one of them was probably measured on a face, not the joint centre (or the car is asymmetric by design)" |

These checks come from `suspkin/model/guards.py`, which the importer, the STEP import's step 4, the hardpoint loader
(as warnings) and the simulation's geometry check before a run (`docs/dynamics.md`) share, with the same thresholds.
They catch the errors of hand-typed points: a wheel centre typed 45 mm off (527 for 572) is green on every other
check, but it puts WC 2.8 mm from SP and gives 32° of camber. A pivot measured on a bracket face instead of the bolt
axis is usually 5 to 15 mm off. The README's steps and every corner sheet (row 5) say: "Measure the joint centre (ball
centre, bolt axis at mid-gap, bearing mid-plane), never a face or edge: a face is typically 5 to 15 mm off".

![Checks of the generic car](../desktop/docs/screenshots/workbook-checks.png)

![Checks with wrong rows](../desktop/docs/screenshots/workbook-checks-wrong.png)

## Import

- App: File, Import hardpoint workbook… (three steps).
  1. Workbook: read the file. The page shows which format it is, the units and axes, each axle's layout, and the
     points given and missing.
  2. Hardpoints: per corner, every row with its status, its workbook cell and its point in suspkin's frame, beside the
     corner diagram (the STEP import's). Fix a problem in Excel, save, and click Read again.
  3. Check and save: this is the STEP import's step 4. Every problem has its words, its fix with the workbook cell, and
     a Go to that selects the row. What was skipped or assumed is one line, the points read and missing another. The
     corners must assemble and move through bump and steer; when one does not, the likely point is named. Save writes
     `<name>.yaml`, `<name>_front.yaml` and `<name>_rear.yaml` and opens the car.
- Command line:

```bash
python -m suspkin import-workbook car.xlsx --out-dir DIR [--stem NAME] \
    [--skip-steering front] [--skip-damper rear] [--mirror-right front]
```

The importer runs the same checks with the same thresholds. It also refuses a formula with no saved value (open
and save the workbook in Excel first), takes a dropdown typed as its internal value (`pullrod`) as the Checks sheet
does, and warns when the Setup layout is not the one the pictures were drawn for. Errors name the sheet and the cell, for example `FL!F12: UBJ (Upper ball joint): partial row, Y is blank. Fill X, Y
and Z, or clear the row`. The static alignment, wheel axis and order checks are errors at import and have a Go to in
the check step. The importer also solves each corner at design for its bump steer, which a spreadsheet cannot: over
40°/m is an error (the simulation refuses it too), over 20°/m a warning, at the TRO cell. Nothing is written while an error remains (exit 1). On the team's old sheet the command does
exactly what `import-xlsx` does.

![Hardpoints step](../desktop/docs/screenshots/workbook-import-points.png)

![Check and save](../desktop/docs/screenshots/workbook-import-check.png)

### What is written

- The points are kept exactly as typed: `frame: CAD_AXES` with the Setup axis codes, units and `origin_offset`, and
  the origin text. The loader converts them (r = s R (r_src - o_src)). The round trip of the generic FS car through a
  workbook gives its points to 1e-9 mm in all 24 axis-code pairs and mm, m and in (`tests/unit/test_workbook.py`).
- A rack's axis is the car's lateral axis written in the CAD frame.
- Each point carries its source note and cells: `provenance.points.UBJ: {source: "CAD: sphere centre", sheet_id:
  FL!E12:G12}`. The app shows them in the point's properties.
- "Right side: mirror the left" Yes writes the left corner with `symmetric_partner`. No writes both corners (the right
  in suspkin's frame, mirrored by the loader).
- The hardpoint files' `vehicle` block holds the wheelbase (from the two wheel centres), the category and the front
  rack travel. The project's `vehicle` block holds the car data, exactly as the Car data form writes it.
- An axle-topology axle is written as `suspkin.axle/1`, with the example's locators and springs.

### Skipping what is not designed yet

These are the STEP import's rules (app: the Skip buttons; command line: the flags).

- A missing tie rod or toe link on a double wishbone axle is assumed for zero bump steer at design, on both corners of
  the axle (`cad.pick.assume`). It is labelled as assumed in the files, the app and the checker.
- A missing damper on a rocker is left out of the model (no wheel rate).
- On an asymmetric workbook, a gap on a right corner makes that side the mirror of the left, and its typed points feed
  the symmetry check only.

## Code

`suspkin/io/workbook/`: `spec.py` (the definitions), `template.py` (the workbook), `pictures.py` and `img/` (the
pictures), `fill.py` (a workbook filled with a car), `reader.py` (the importer, `detect_format`) and `cli.py`. The
app's side is `server/workbook_import.py` and `desktop/ui/src/components/WorkbookImport.tsx`. The workbook's
screenshots come from `scripts/make_workbook_screenshots.py` (LibreOffice and Poppler) and the app's from
`desktop/ui/tests/docs-workbook-screenshots.spec.ts`.
