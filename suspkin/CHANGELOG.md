# Changelog

Dated, newest first. Changes to an output definition are flagged **[output definition]**.

## 0.5.0 (2026-12-30): type a car step by step, real tyre and track data, handling manoeuvres, undo everywhere, recovery

Engine 0.10.0.

- **New car, step by step** (File and the start screen; `server.guided`, docs/guided_entry.md): a sheet in the
  app's own look that asks for one hardpoint or one car value at a time, with a drawing of where the point sits,
  Next, Skip and Back, paste of three numbers from CAD, and a check of each value as it is typed (wrong side of the
  car, two points in one place, an unlikely link length). The sheet on the left shows every row and what is still
  missing. At the end it writes a real hardpoint workbook, reads it back through the workbook import and opens the
  car. An unfinished entry is kept and offered at the next start.
- **A published Formula Student tyre** (`data/tyres/fs_tyre_harsh_shyrokau_2019.tir`, docs/real_data.md): the
  Magic Formula coefficients of Harsh and Shyrokau, Applied Sciences 9(24), 5328, 2019 (CC BY 4.0), as published.
  Chosen in the Simulation's tyre card, which names the source, says what the file lacks (camber and pressure
  terms, loads beyond 600 to 1000 N), warns when the tyre's radius is not the car's wheel, and offers the paper's
  grip against temperature fit to the tyre thermal model. The repository and the installer accept this file by name
  only: any other tyre file is still refused by the same guards.
- **Real courses** (`data/examples/tracks`, docs/real_data.md): the cone layouts of the FS Germany and FS Italy
  driverless trackdrive courses (from AMZ Racing's fssim, MIT) and the outline of the Silverstone Grand Prix circuit
  (from f1-circuits, MIT), each with its source and licence in its header. Chosen in the Simulation's track panel
  and beside the autocross and endurance tracks of the Lap time tab. No coordinates of Formula Student UK's own
  course are published; the Silverstone file is the Grand Prix circuit and says so.
- **Trace a track from a picture** (Simulation, Track): open the course map of an event as a picture, mark a known
  distance, click along the track, and use the result in the Simulation or save it as a centreline CSV.
- **Track files with the distance to each edge** (`x_m, y_m, w_tr_right_m, w_tr_left_m`, the layout of TUM's
  racetrack database) are read, with the centreline moved to the middle of the track. That database is not bundled.
- **Handling manoeuvres** (Simulation, Track; `dynamics.manoeuvres`, docs/manoeuvres.md): steering frequency
  response (gain and phase of yaw rate, lateral acceleration, body slip and roll; bandwidth; coherence), braking in
  a turn, lifting off in a turn, the double lane change of ISO 3888-2 sized from the car's width, and a slalom. Each
  is run like a track and answered with its numbers, replayed with its cones, and compared between runs.
- **Tyre pressure, camber and ride height as setup knobs** (Setup lab and Lap time; docs/setup_lab.md): typed
  fields. Camber and ride height are solved on the car's own adjusters and the kinematic maps rebuilt, so the lab's
  table and the lap time study answer "what is half a degree of camber worth". Pressure appears only with a tyre
  file that has inflation pressure terms.
- **Undo everywhere**: Ctrl+Z and Ctrl+Y step through hardpoint edits, Car data, the Simulation's setup values and
  tyre, and the Setup lab's knobs, copies and resets (the last 200 steps). The buttons name the step.
- **Autosave and crash recovery** (`app.recovery`, docs/recovery_and_reports.md): a recovery copy of unsaved work
  is written a moment after each change and offered at the next start after a crash or a power cut. The car's own
  files are never touched. Not recovered: the assignment of CAD parts to bodies, and runs in progress.
- **Log file, Report a problem, About** (`app.logs`, `app.update`): the engine keeps a log (1 MB, three older
  files); File, Help, Report a problem writes one zip with the logs and versions, the car's files only if ticked,
  never a tyre or CAD file; About shows the versions and whether a newer release exists (asked of GitHub's public
  release list at most once a day, sending nothing about you; can be switched off). Keys lists the shortcuts.
- **The UI suites run in CI** on every push (job "UI tests"), beside the engine tests on Windows and the installer.
- **[output definition] Ride height moves the CG.** A ride height set through the alignment (the Simulation's
  ride height sweep, the new ride height knobs) now moves the sprung mass with the body: the CG height follows by
  the mass-weighted mean of the two axles' change. Before, the body moved and the CG height stayed at the setup's
  value. A ride height sweep run before this release will differ slightly.
- The 3D track view draws a coarser ground grid under a circuit of kilometres, so the track can be seen.

Fixed:

- **Sweep videos are saved again.** The WebM writer failed with "Video not saved: Maximum call stack size exceeded"
  on any video larger than about 100 kB, which is every video of a real window. It now writes the same bytes from
  typed arrays, at any size, without holding the page.
- **The engine stops work nobody waits for.** A sweep table being computed for a geometry the car no longer has
  (another car was opened, a point was moved) is stopped at once. Opening cars or moving points in quick succession
  used to leave minutes of such work running, and everything else waited behind it.
- **A finished run is no longer lost at the last moment.** Under load a simulation that had just sent its result
  could be reported as "the simulation process ended unexpectedly (exit code 0)". What the process sent before it
  ended is now read first.
- **The Simulation tab shows the engine's newest state.** Answers can arrive in another order than they were asked
  for. Every description of the setup now carries a revision, and an older one never replaces a newer one on
  screen; only the track asked for last is shown. Before, a value just typed could snap back to the old one while
  the engine had the new one, and the track of four clicked points could replace the track of five.
- The draw pad of a drawn track no longer moves down under the pointer once the track is known.
- The name prompt (New setup, Rename setup) and the Car data form no longer wipe what is typed in their first
  instant.
- A panel that opened in the same instant as its data arrived could keep showing its "loading" state until
  something else changed: every panel now reads its data once more when it starts listening.

## 0.4.0 (2026-12-30): the numbers without a hand calculation, the Setup lab, lap time in points, wheel forces on the moving car

Engine 0.9.0. What other tools do and where suspkin stands after this release: docs/competitors.md.

- **Car numbers** (Kinematics, bottom tab; `python -m suspkin numbers`; docs/numbers.md): one table of every
  headline value of the open car: dimensions, mass, static alignment and gains, springs and rates, roll stiffness
  from springs and bars with and without the tyres, roll gradients, load transfer distribution, anti geometry, wheel
  travel, steering lock. Search, click a row to copy it, copy all, save as CSV. A value that cannot be computed says
  why; a value that rests on an assumed input says so.
- **Steering** (bottom tab): inner and outer wheel angles, Ackermann and turning radius over the rack travel, the
  steering rate on centre, steering ratio and turns lock to lock, and the rack travel left before the linkage goes
  over centre. **Rack travel** and **rack travel per steering wheel turn** are now Car data fields.
- **Ackermann from a target** (`design.steering`, `python -m suspkin ackermann`): type the Ackermann wanted at full
  lock; the outer tie-rod point is solved holding the steering rate on centre, a chosen inner angle, the arm length
  or the lateral position, with the bump steer kept. The new point is given in the hardpoint file's own CAD axes,
  left and right, and can be applied as one undoable edit. A target that cannot be met is reported as such.
- **What moves this** (bottom tab, `design.moves`): pick a number (roll centre height, camber gain, bump steer,
  motion ratio, caster, kingpin inclination, scrub radius, trail, track change) and the change wanted. Every single
  move of one hardpoint in one direction that does it is listed shortest first, re-solved on the moved geometry, with
  everything else it changes and the new point in CAD coordinates.
- **Setup lab** (new tab, `dynamics.lab`, docs/setup_lab.md): two setups side by side on the full vehicle model,
  solved while a slider moves. Front and rear anti-roll bars (as roll stiffness added to the axle), springs, mass, CG
  height, weight distribution, tyre grip, downforce and aero balance, brake bias. Drawn: both axles of both setups
  rolling at the chosen lateral acceleration with wheel loads and grip used. Charts of roll, wheel loads, understeer
  angle and grip used; a table of A, B and the difference: cornering limit and which axle sets it, understeer
  gradient, roll gradient, load transfer distribution, roll stiffness, ride frequencies, braking and traction limits.
  **Bars for a target** solves the two bars for a roll gradient and a load transfer split. **Yaw moment diagram** of
  each setup with the static margin and the control moment. Send B to the Simulation tab with one button.
- **Lap time** (new tab, `dynamics.quicklap`, docs/quicklap.md): acceleration, skidpad, autocross and endurance
  timed in seconds of computing on the g-g-V envelope measured on the full model, including the boundary in combined
  braking or driving and cornering (no assumed ellipse). Points by FS Rules 2027 D 9.1.1 with the fastest team's
  times typed or assumed and said. Speed trace, track map coloured by speed, g-g diagram with the lap on it, energy.
  **What each change is worth**: seconds and points for one step of mass, CG height, weight distribution, grip,
  downforce, drag, power, bars, springs and brake bias.
- **A refreshed look and feel** (`desktop/DESIGN.md`, `ui/src/polish.css`): panels are rounded sheets on a cooler
  workspace, one ultramarine accent, menus and dialogs float with a soft shadow, and every button, tab, row, field
  and slider answers the pointer the same way (a colour change, a small press, an accent focus ring). Sliders have a
  thumb you can aim at, scrollbars are quiet, the panel you switch to fades in. Light and dark themes; all motion is
  off under the system's reduced-motion setting. The bottom tabs wrap on a narrow window.
- **The start screen no longer hangs.** Every time it showed, the app asked the engine whether STEP files can be
  read, and the engine answered by loading the whole CAD kernel: 10 to 30 s (longer from a network drive) during
  which every other request waited, so the screen stuttered and its buttons seemed dead. The answer is now a lookup
  (0.2 s; the kernel loads when a STEP file is actually read). While the engine itself is starting, the start
  screen is already shown, says so, and enables its buttons the moment the engine answers.
- **Every button answers the pointer** with a tint on hover and a deeper one while pressed, and nothing moves or
  changes size under the pointer. **Escape closes the dialog on top wherever the keyboard focus is** (a dialog opened
  with the mouse used to ignore it). A car whose model cannot be built is reported in words by the Setup lab and Lap
  time instead of as an internal error, and the engine's log keeps the origin of any unexpected error. The bar
  target buttons wait for a target. `tests/buttons.spec.ts` hovers and clicks every tab and ribbon button.
- **Car data keeps what you type.** A value typed into the form before its values had arrived from the engine was
  wiped when they did (Apply then said "Nothing changed"); typed fields are now kept. A wheel drawn in a mirrored 2D
  view no longer logs an SVG error.
- **Wheel forces on the moving car** (Simulation replay, on by default; the **Forces** button or F;
  docs/dynamics.md): every wheel carries a standing arrow for its load, an arrow on the ground for the force its tyre
  makes (green, amber from three quarters of its grip, red at the limit) and a ring for the grip it has at that
  load, so an arrow that reaches its ring is at the limit. A card gives load, tyre force and grip used per wheel for
  the frame shown, another the car's acceleration over the run with the frame as a dot. The arrows are drawn over
  the car and keep their size on the screen at any zoom; minus and plus on the card make them shorter or longer. On
  the 4-post rig the wheels
  show their load. The replay sends `forces` (`Fx`, `Fy`, `Fz`, `cap_x`, `cap_y` per frame and wheel).
- **Replay: a camera from above, a larger view and keys.** **Above** looks straight down with the car's nose up the
  screen. The button in the corner of the view hides the plots. Space plays, the arrow keys step a frame (ten with
  Shift), Home rewinds, 1 to 4 pick the camera. The bar under the view wraps on a narrow window and the cards over
  it shrink or step aside instead of covering the car.
- **Find anything** (Ctrl+K, or the field in the title bar): one list of every panel and command that filters as you
  type. The words for a value lead to the panel that holds it: "roll stiffness" to Car numbers, "ackermann" to
  Steering, "buckling" to Safety factors, "anti roll bar" to the Setup lab.
- **Empty screens say what to do.** Lap time and Checks used to open on a blank sheet with one grey line; they now
  say what the screen works out and carry the button that does it.
- **Safety factors of the links** (Forces tab, `suspkin.strength`, docs/strength.md): every wishbone leg, tie rod,
  toe link, push and pull rod with its worst tension and compression over the four load cases, checked as a
  pin-ended tube against yield and against buckling (Euler, or Johnson's parabola below the transition slenderness).
  Tube diameter, wall and material are typed per link and kept per car; a link without a tube is computed with an
  example tube and marked.
- **Heave (third) springs** (`springs.front.heave_rate_N_per_mm`, `springs.rear.heave_rate_N_per_mm`): a spring per
  axle on the mean travel of its two wheels, in the vehicle model (quasi-static and time-domain), as knobs of the
  Setup lab and carried to the Simulation setup. Unloaded at the static ride height. The lab shows the ride height
  lost to downforce per axle.
- **Size a bar** (Setup lab): the solid diameter and the hollow sections that give a lab bar's rate over an active
  length, with mass and the safety factor in shear at the twist of the cornering limit.
- **Yaw moment diagram under braking and power**: with a longitudinal acceleration held, each wheel carries its
  braking or driving force and its lateral force is scaled by the room left in the friction ellipse.
- **[output definition] Quasi-static solver** (`dynamics.qss`): the car's acceleration is horizontal. It was applied
  along the rolled and pitched body's axes, which added M a sin(angle) to the tyre loads (3 to 4 % too much total
  load at 1.9 g). The four loads now sum to weight plus downforce at any acceleration. Cornering limits from the
  quasi-static solver, the GG-V envelope and the lap times built on it drop by about 1 to 2 %.
- **Simulation, model failure against spin** (`dynamics.simulate`): a spin detected while a corner's forces are
  already past ten times its static load is reported as the model failure it follows ("the model failed ...: body
  slip 26 deg ... with a corner's forces already past a car's; RL went first ..."), as the yaw and roll rate limits
  already were. Which limit a blowing-up model reached first (5 g, or 25 deg of body slip) changed with the last
  digit of the arithmetic, so the same wrong spring rate could be reported either way on two machines.
- Tests: `test_numbers_steering.py`, `test_moves.py`, `test_lab_quicklap.py`, `test_strength.py`, `test_replay_forces.py` (each result re-measured with the
  outputs module or checked against a closed form, never against the solver's own residual).

## 0.3.2 (2026-11-18): ride height and ground clearance (docs/clearance.md)

- **Clearance points** (`suspkin.ground`): named points of the sprung mass in the car's frame, stored in the project's
  new `ground_clearance` block and never mixed into the hardpoints. Five defaults ("Front wing lowest point, left" and
  right, "Floor at the front axle", "Floor at the rear axle", "Lowest point of the chassis or skid") and any point of
  the user's own (a diffuser, a jacking point, endplate corners), each with a kind (front wing, aero, floor,
  chassis). Entered in the app's new Ground clearance tab, on the hardpoint workbook's Setup sheet (a section with a
  picture of where each default point is, generic side and front views; imported into the project, converted from the
  CAD frame), or picked from a CAD vertex of a STEP car (snap to the nearest vertex, or the lowest vertex of the
  clicked part; a part on a moving body is said).
- **Static ride height and ground clearance** with the driver (the design plane through the static contact points,
  the loaded radius), in the Ground clearance tab, in the 3D view (each point labelled with its height) and in the
  Alignment tab: the front and rear ride height from the floor points. Typing a ride height there solves the axle's
  push or pullrod turns (the existing ride-height solve, iterated on the exact static height, one undo step).
- **Worst case over the travel limits**: full dive, dive with rear rebound, squat, full roll both ways, roll plus
  dive both ways, full heave, full rebound and the lowest of the 16 combinations of the corners' limits, from the
  travel source (damper stroke, linkage, design travel; the preset's said). The body is placed exactly on the ground
  under its four tyres from the four solved corners (on three, said, when the axles reach their limits at different
  roll angles); the tyre's vertical deflection is an option (Car data's stiffness, else 95 N/mm assumed and said).
  A table of point x condition with each row's minimum and the condition that sets it, and every pose shown in 3D with
  the ground.
- **Checks with the FS Rules 2026 numbers**: a point at or below the ground red (T2.2.2 for aero devices), within the
  margin amber (default 5 mm), a static clearance under 30 mm red (T2.2.1), the aero height limits at static and full
  rebound (T8.2.1: 250 mm in front of the front axle and outboard of the front tyre's inboard point, 500 mm / 1.1 m
  either side of the head restraint), the wheel travel and jounce per axle (T2.5.1). The app and the docs tell users to
  check their competition's current rules (FSUK adds its supplementary rules).
- **Braking and cornering**: the pose at the car data's maximum braking deceleration and lateral acceleration (new Car
  data fields, 1.6 g assumed when not set), solved on the vehicle solve with the springs, anti-roll bars, the anti
  geometry from the linkage and the tyre deflection: "at 1.6 g braking the front wing lowest point, left is 12 mm above
  the ground", every assumed value named. No downforce, no bump stop (said).
- **Simulation**: a car with clearance points logs each point's height above the road (`ground_clearance_<id>`), the
  lowest (`ground_clearance_min`) and the absolute ride heights at the floor points (`ride_height_abs_front`,
  `ride_height_abs_rear`); a run event when a point touches the ground (an error for an aero device) or comes below
  the margin; the result line "Minimum ground clearance 8.2 mm: Front wing lowest point, left at t = 3.42 s (52 m)".
- **Car data**: tyre vertical stiffness, maximum braking deceleration and maximum lateral acceleration in the form
  (`tyre_vertical_stiffness_N_per_mm`, `max_braking_g`, `max_lateral_g`).
- **Fix: the STEP wizard's assumed steering on one side only.** Skipping only the outer tie-rod point of a corner whose
  inner point was kept (from the CAD, or mirrored from the other side) put TRO on the assumed steering arm at the wheel
  centre's height and kept the TRI that was not synthesised with it: that corner had about -131 deg/m of bump steer.
  TRO is now placed for the kept TRI (zero bump steer at design, tested).
- **Review fixes before release.** The workbook importer keeps a typed TRI when TRO is assumed (it gave the same
  -130 deg/m as the wizard). The envelope says which assumed car data its tyre deflection rests on, makes those minima
  amber at least and shows the rigid-tyre minimum beside them. The bump stop's force beyond its gap is in the full-bump
  tyre load when its rate is given (new Car data field), else the full-bump rows are marked approximate. T8.2.1 is red
  at static with and without the driver (new Car data field, 75 kg assumed) and amber at full rebound; a point over
  500 mm behind the front axle without the head restraint's station is amber. The 250 mm zone starts at the front
  tyre's most inboard point under camber. T2.2.1 has an amber margin above 30 mm. The workbook takes more than three
  user points and their ride-height flag; a default floor point whose ride height was cleared stays cleared; the
  ride-height target solves an unlinked right corner too.
- **Fix: undo back to the baseline setup.** The Kinematics car's vehicle model was built from the project's alignment
  block, which still held the setup undone, until the next change: roll poses and the vehicle readouts showed the
  undone setup. The car is now built from the session's geometry whenever the project's block moves points.

## 0.3.1 (2026-11-18): guards against typed hardpoints and car data; a model that failed is not a spin

- **Plausibility guards** (`suspkin/model/guards.py`), one set of thresholds shared by the workbook's Checks sheet
  (Excel 2007 formulas), its importer (the same severity, naming the sheet and cell), the STEP import's typed
  coordinates (step 4, with a Go to) and the hardpoint loader (warnings). A wheel centre typed 45 mm off used to pass
  every check and then show 32° of camber; it is now red.
  - Static alignment per corner, in the solver's conventions: camber (red over 10°, amber over 4°), toe (red over 5°,
    amber over 1.5°), caster (−5 to 15°) and KPI (−5 to 20°). The message names the points.
  - The wheel axis: WC to SP 5 to 150 mm (amber under 20 mm), SP inboard of WC, within 15° of lateral, WC outboard of
    the ball joints and TRO.
  - The order of the points: front pivots at least 20 mm ahead of the rear ones, UBJ above LBJ, ball joints outboard
    of their pivots, upper pivots above the lower ones, and the rocker axis points at least 5 mm apart (amber under
    15 mm).
  - The ground under each corner (WC height minus the loaded radius): left and right of an axle (amber over 5 mm,
    red over 20 mm) and the rake (amber over 50 mm).
  - Left against right: above 10 mm the amber says "one of them was probably measured on a face, not the joint
    centre (or the car is asymmetric by design)".
  - The upright's envelope (LBJ, UBJ, TRO, PO within 350 mm of WC), TRO outboard of TRI, a chassis point across the
    centreline (a sign slip), and at import the bump steer at design (red over 40°/m, amber over 20°/m).
  - An unsteered axle's caster and KPI outside the usual range are amber (red only beyond ±30°); the upper pivots
    are red only more than 10 mm below the lower ones, amber when level.
  - README and every corner sheet: "Measure the joint centre (ball centre, bolt axis at mid-gap, bearing mid-plane),
    never a face or edge".
- **Car data in FS ranges** (Setup checks, the Car data form, the importer). These are spring rate, damper stroke,
  compressed at ride height, bump-stop gap, mass, CG height, weight split and brake bias. A value outside the FS
  range is amber; one that is not a car's at all (a unit slip) is red. A spring rate in N/m or lbf/in is refused with
  the value it probably meant. A wheel rate over 1000 N/mm shows a warning icon and a tooltip.
- **Simulation: the geometry check before a run** (`dynamics/precheck.py`). It covers static alignment, the wheel
  axis, the upright's envelope, a bump steer over 40°/m, corner-map points that do not solve near design and a spring
  rate in N/m or lbf/in. The run is refused with the
  corner and points named ("RL camber is 32.0° (from WC and SP): fix the hardpoints first"). The app has **Run
  anyway** (for a run or a sweep), and `dynamics run` and `dynamics sweep` have `--run-anyway`.
- **Simulation: a model that failed is not a spin.** A run whose state is not a car's (over 5 g, a force over
  100 kN, body rates beyond a spinning car's) stops as `model_failed`. It names the corner that went first and the
  inputs to check. A link over 100 kN in the run's link loads names the link ("RL toe link force 600 kN at 0.40 s:
  check the RL toe link and wheel points").
- **Start screen**: New hardpoint workbook and Import hardpoint workbook cards beside Import from STEP.
- Playwright: each spec starts from a clean car (app.spec no longer fails after alignment.spec).

## 0.3.0 (2026-11-18): the hardpoint workbook (docs/hardpoint_workbook.md)

- **A hardpoint input workbook made for suspkin.** `python -m suspkin workbook-template` and File, New hardpoint
  workbook… write an Excel workbook for the car's layout. It is generated from the importer's own definitions: the
  point keys, plain names, needed points per option, units, CAD axis codes and the Car data form's fields.
  - Setup has the units, the CAD axes forward and up, the origin, the right-side mirror switch, each axle's rod,
    damper and steering, and the car data.
  - One sheet per corner has a picture of every point (front and side view, the point in red), its plain name, where
    to measure it, X, Y, Z, a source note and a live status.
  - Checks has live formulas (Excel 2007 functions): needed points given, partial rows, link lengths in the chosen
    unit, left and right symmetry, the wrong side, the rocker axis, a likely unit slip, track and wheelbase.
  - An Example sheet shows the generic FS car filled in.
  - The other topologies get names and "where to measure" without pictures.
- **Its import.** `python -m suspkin import-workbook` and File, Import hardpoint workbook… write the hardpoint files
  (numbers as typed, `frame: CAD_AXES`, each point's source note and cells in its provenance) and a project with the
  car data. Every problem names its sheet and cell. In the app the check-and-save step is the STEP import's, with the
  same skips (an assumed steering, a damper left out, a right side mirrored).
- **The team's old sheet imports as before.** `import-xlsx` is unchanged, and `import-workbook` tells the two formats
  apart. The STEP import's "Fill missing from a hardpoint file" reads the new workbook too.
- **Generic pictures** (283 PNG files) are drawn by `suspkin/io/workbook/pictures.py` and regenerated by
  `scripts/make_workbook_pictures.py` (`--check`). Where a part's place varies between cars (the tie rod or toe link,
  the rod's attachment, the rocker), they say the drawn place is indicative, and "where to measure" names the joint.

## 0.2.9 (2026-11-18): alignment setups, travel from the car, car data (docs/alignment.md); Import STEP picks snap to joint centres

- **Review fixes.**
  - Camber shims and caster spacers no longer drag a pushrod or damper pickup on the upper wishbone: the point stays
    on the arm. On the bundled team car's front, +2 mm of shims now raises the car 0.45 mm; it lowered it 0.73 mm
    before.
  - Each corner's checks use its own axle file's vehicle block plus the project's per axle, never the front file's for
    the rear.
  - The project's damper stroke and design position replace a file's `damper_travel_mm` as a group, and the notes say
    which source was used.
  - The project's spring rates reach the roll stiffness check, the compliance check and the load cases.
- **Car data is validated and rolled back.** Shares must be 0 to 1 ("did you mean 0.65?"), masses, CG height and
  rates positive, and the compressed length at most the stroke. A CG in metres is warned. Any failure leaves the car
  and its project unchanged, so a saved project always opens.
- **Travel.**
  - A side the damper does not end takes the preset's travel, capped by the linkage, with a note. It is never the
    linkage limit or the 100 mm search horizon by itself.
  - The bump stop no longer ends the checked travel. Where it engages is shown as a slider mark and tooltip and a
    `damper.stroke` info finding.
  - The sweep placards and the simulation's stops use the same source.
- **The active setup reaches everything.**
  - Project loads, clearance and tolerance runs.
  - A simulation setup of a project that is not open, through a snapshot of its files.
  - The simulation snapshot also carries unsaved car data.
  - The CLI check report names the active setup.
- **Asymmetric setups.** A right corner set apart from its left one refuses the checks (app and CLI) and the
  simulation until the user chooses "use the left setting for both sides (symmetric approximation)". Once chosen,
  every output says so, and the viewport never shows the left values labelled as the right corner.
- **Setups and adjusters.**
  - `baseline` is the CAD geometry and read-only; the first change makes "setup 1".
  - Settings outside their range, or a negative shim stack, are refused.
  - Target solves find a reachable target when a range end does not assemble.
  - The Adjusters form merges into the declaration and keeps declared ranges.
  - New `thread: single | turnbuckle` (a turnbuckle is twice the pitch per turn).
  - Garage text says "lengthen" or "shorten".
  - Compare with another setup follows the open car.
  - Properties show a moved point's CAD position and its position with the setup.

- **Alignment panel with real adjusters** (Kinematics tab, ribbon Setup group). Per corner: camber, toe, caster, KPI,
  ride-height change and the adjusters that set them. The adjusters are camber shims at the upper ball joint, tie-rod or
  toe-link turns, push or pullrod turns, and caster spacers when declared. Each adjuster is an exact hardpoint change:
  a shim moves the ball joint on the wishbone by its thickness along the shim axis, and a turn changes the link length
  by the thread pitch. The corner is then re-assembled by the solver with the damper at its CAD length
  (`suspkin.alignment`). Typing an adjuster applies it. Typing a readout solves the adjuster that reaches it (1-D Brent,
  several targets in turn) and shows it in garage units ("add 2 shims of 1.0 mm plus 0.40 mm", "0.80 turns out").
  Both sides of an axle move together unless a corner is unlinked. Undo and redo cover every change. Reset to baseline
  goes back to the CAD, and the panel shows each value against CAD.
- **Named setups in the project** (`alignment:` block: adjusters, setups, active). The CAD hardpoint files are never
  rewritten. The active setup is the geometry of the app, the checker (also `python -m suspkin check` and project runs),
  the simulation runs, the design report and Compare, which offers the car's other setups. A Simulation sweep can step
  `alignment.<axle>.<camber_deg | toe_deg | ride_height_mm | caster_deg | camber_shim_mm | toe_turns | rod_turns |
  caster_mm>`, for example "front camber -1.0 to -3.0 in 5 steps". It plots a result (lap time, understeer gradient,
  ...) against the swept value.
- **Garage setup sheet** (PDF and xlsx) per named setup: per corner camber, toe, caster, ride height, shim stack, rod-end
  turns, spring and anti-roll bar (`suspkin.app.setup_sheet`).
- **The wheel travel comes from the car** (`suspkin.travel`). The bump and rebound travel per axle is the smallest of
  the damper stroke converted through the solved damper length (the integral of the motion ratio), the bump stop gap
  and the linkage limit (TRAVEL_LIMIT). The source of each end is stated ("bump 27.1 mm: damper fully compressed").
  `design_travel_mm` per axle overrides it. The preset's travel applies only when nothing is known, and the app says
  so. The bump slider spans the real range with a hatched beyond-limit margin. The checker, the clearance sweep, the
  bump video, Compare and the design report use the same travel. **The checker's results change:** the generic car is
  now checked over -28.6 to 27.1 mm (front) instead of ±25 mm. `damper.stroke` now judges a car-derived travel against
  the preset's: on the bundled team car the front damper tops out at 20.6 mm of rebound, short of the preset's 25 mm,
  and the finding is posed there. Two bad cars of the checker tests now set `design_travel_mm: [25, 25]` to keep
  their ±25 mm.
- **Car data form** (Kinematics tab, Alignment panel, and offered when the STEP import saves a car). It covers spring
  rates, damper stroke and design position, bump stop gap, mass, CG height, weight split, brake bias and the brake and
  drive layout. Every field is optional, with its unit and why it matters. A missing value is one line with a Set button
  ("Front spring rate not set: wheel rate, roll stiffness and the simulation need it"), and the wheel rate says "not
  set" instead of "no spring". The project's `spring_rate_front` / `spring_rate_rear` now reach the app's wheel rate.
  New project vehicle keys: `damper_compressed_at_design_mm`, `bump_stop_gap_mm`, `design_travel_mm`.
  `damper_stroke_mm` and `damper_travel_mm` also take `{front, rear}`.

## 0.2.9 (2026-11-18): test-strength audit and engine caches

- **Import STEP: a long session keeps what the detection found.** A state fuzzer (`tests/unit/step_fuzz.py`) drives
  the wizard's routes through random sessions (express, the frame confirmed, swapped, flipped and set again, loaded
  radius, toe, confirm and undo, picks on faces, typed and mirrored points, skip and put back, fill, topology, picks
  saved and loaded, the unit, the file read again) and checks after every step that a fresh high point is never lost
  or moved unless the user changed it, that no two rows share a joint, that "by elimination" never appears on a
  corner whose wishbones were found, and that the counts agree. It found that **choosing another unit** ("the
  numbers are in: cm" or inches) crashed the recognition (two parts' features compared by value, numpy arrays in an
  `in` test) and left the import with the new unit and the old points: every vehicle coordinate was then off by the
  unit's factor. The recognition no longer crashes, and a unit change that fails changes nothing.
- **Import STEP: a picked face snaps to the joint's centre.** A click on a ball, a rod end or a spherical bearing
  gives its sphere centre; on a bolt shank or a lug of a clevis, the point on the bolt's axis midway between the
  lugs; on a bush, bore or rocker bearing, its mid-plane on its axis; on a rocker's pivot bore or bolt, its two ends
  to choose from. The detection's own features and exact snaps are used, and the preview says what it snapped to
  ("snapped: bolt axis, clevis mid-gap"). Several features near the click are offered as choices, none preferred.
  With none within reach the point stays on the clicked surface, labelled "on a surface, not a joint centre: check
  it", at low confidence, with a step 4 line and a warning listing such points.
- **Import STEP: a rear toe link is never called steering.** On an axle with fixed toe links the rows, the corner
  diagram, the missing-points banner, the skip buttons and texts, the step 2 axle and free-upright boxes, the
  evidence, the assumed-points label and the hardpoint files' provenance say "toe link (fixed, no steering)"; the
  assumed toe links are placed so that the toe does not change over bump.
- Import STEP: after the front steering is skipped (or its points given), step 3 no longer says "give TRO and TRI":
  the note names what is still missing, or goes. "N points found automatically" counts only the engine's own
  points accepted unchanged (the engine counts them: `summary.found_auto`); a pick, a typed, mirrored, filled or
  assumed point, a chosen alternative or a suggestion from the other side is not one of them. Typed coordinates
  name the axes next to every field, the axes toggle and the Apply button say which frame the numbers are in, and
  the row and its properties say which frame a typed point was given in.

- Simulation caches (corner maps, link-load influence, compliance tables, GG-V envelopes) and the STEP
  tessellation cache are keyed on a fingerprint of the engine code. A map built by an older engine was reused
  after an update before; an update now starts from an empty cache and removes the old folders.
- Mutation and coverage audit (docs/review_audit_mutation.md): 200 new tests; the Newton solver accepts a solve
  that lands on a lock-up root, build_corner refuses a corner without one driver per degree of freedom, and ARB
  sizing refuses a target the blades cannot reach instead of returning a bar labelled with it.

## 0.2.8 (2026-11-17): audit fixes: physics, app, and invariants on random cars (docs/review_audit_invariants.md)

- **[output definition] Blade ARB stiffness by unsymmetric bending (D44).** A blade's tip rate along the drop-link
  force was 3E I(θ)/L³ with I(θ) = I₁cos²θ + I₂sin²θ, which holds only for a tip guided on the load line. A drop
  link with rod ends leaves the tip free sideways, so the default is now 1/k = L³/(3E) (cos²θ/I₁ + sin²θ/I₂).
  The old form stays as `blade: {tip: guided}`. Blade bars at angles between 0 and 90° become softer, for example
  a 25 × 3 × 80 mm steel blade at 45° goes from 2438 to 136 N/mm at the tip, and a 16 × 1.5 mm bar with two such
  blades from 11.50 to 4.74 N·m/deg. Bar sizing for a wheel target (`arb.study`, `size_bar_for_target`) now gives a
  stiffer torsion part. Flat (0°) and edge-on (90°) blades are unchanged. No shipped example uses a blade.

- **A roll stiffness margin at or below 1 is critical.** `vehicle.roll_gradient` passed a car whose springs and bars
  cannot hold the body in roll (margin K_φ/(W_s h₂) ≤ 1, a NaN gradient) with no finding. It is now critical ("the
  body has no roll restoring moment: springs or bars far too soft, or a unit mistake"); a margin below 2 warns
  (s05); the roll model's other notes come through as info. New critical bands `roll_gradient_suspension_critical_
  deg_per_g` and `roll_gradient_critical_deg_per_g` (fs 2.5 and 3.0 deg/g, club 4 and 5, road 10 and 12). A roll
  axis at or above the sprung CG now has an infinite margin and a (negative) gradient instead of no gradient, as
  `mixed_roll_split` already did.

- **[output definition] Anti geometry follows the brake and drive layout, and the checker judges the actual
  percentage.** The layout was fixed at outboard brakes and rear hub motors everywhere. The vehicle data (hardpoint
  file or project `vehicle:`) now takes `brake_reaction` and `drive_reaction` ({front, rear}: outboard | inboard,
  the load cases' keys) with `drive` and the shares (`outputs.instant.anti_config_from_vehicle`). The sweeps, the
  checker, the vehicle outputs, the app's side view and comparison, the project runs and the design problems'
  `anti_*_pct` outputs read it. The load cases fall back to the files' `brake_reaction` / `drive_reaction`. Without
  these keys nothing changes, except that a stated two-wheel `drive` now fixes the drive split, so the generic car's
  `anti_driving_pct` is filled. `anti.pitch` used the full-share value (this axle taking all the force) against
  limits meant for the actual one. It now judges the actual percentage when the share is known. Otherwise the full
  share is an upper bound: info above the range, a warning when negative, never critical. A rear anti-lift of
  116.9 % full share was critical; with 35 % rear braking it is 40.9 % and passes. An inboard rear drive's −0.6 %
  anti-squat warns. Every finding states the layout. The side view shows the layout under the anti values. A design
  problem's anti output with an inboard layout now starts the force line at the wheel centre; it took the contact
  point's velocity for both.
- **Non-finite values no longer pass the checker.** A NaN or infinite value in a range check is a warning saying the
  limit could not be checked. An FVIC at infinity is judged like a finite swing arm past the range (a warning; it
  was info), except on a pure trailing arm. A wheel-output status other than OK (DIVIDE_BY_ZERO) reaches the sweep
  row as a `D` placard.
- **Dynamics runs say when the corner maps are not the kinematics.** A `map_failed_points` warning at t = 0 when a
  map grid point did not solve and was filled. A `map_extrapolation` event when the wheel travel passes the last
  solved node (`maps.solved_range`, `maps.MapWatch`). Both show in the simulation results' events.
- QSS: the braking capacity uses the tyre's peak on the braking side of the slip ratio (κ ≤ 0). The drive force
  limit uses the effective rolling radius for the wheel speed and the loaded radius for the force, not R0, so it
  is 2 to 5 % higher on the generic car (where the torque limit binds).
- `forces.rollcentre` uses standard gravity 9.80665 m/s² (`suspkin.constants.G_STANDARD`, shared with the dynamics)
  instead of 9.81. Its per-g outputs change by 0.03 %.
- The racing line warns, with the widths, where the track is narrower than the car plus its margins. It used to
  hold the line on the middle there without a word. The run gets a `track_warning` event and the CLI prints it.

## Unreleased: the assumed steering follows its geometry

- **The assumed label never outlives its geometry.** The hardpoint file stores the assumed tie-rod points and a
  frame-free signature of the points they rest on. The setup checker, the point properties, the readouts, the toe
  plot, the report (PDF and xlsx: bump steer, steer curves, points, Assumed section), the simulation runs and
  compare check it against the current points: unchanged is assumed; a wishbone, upright or wheel point moved is
  stale (`steering.assumed` a warning, the bump steer measured and checked); the tie-rod points moved is designed.
- In the wizard the assumed steering is placed again after every point change (pick, typed, mirrored, fill, undo,
  alternative, relabel, toe or origin change, picks file on a revised STEP file, which keeps how, note and
  confidence and the typed points' recipe). Put back and Undo give the rows back as missing for good. Skipping one
  corner never replaces the other corner's tie rod from the CAD; `cad.assumed` names the corners and points.
- `zero_bump_steer` raises (with the reason) instead of a silent 0, refuses a tie rod outside 100 to 700 mm and
  notes the brake disc and rim.
- The clevis rule raises a rod end to high only when the bolt's axis is on its lug bores and the ball is centred
  along the bolt, each within 0.1 mm (a ball 0.8 mm along its bolt, a bolt 0.5 mm off its bores: medium).
- A skipped damper is in the hardpoint provenance, the checker (`topology.skipped`, info), the report and the wizard
  with "Put the damper back" (back on what it was attached to); a topology change ends a stale skip; a relabel keeps
  the symmetry skips; the wizard's undo snapshot holds the skips.
- Corner diagram: the points' states told apart (found, proposed below high, typed, mirrored, filled, assumed,
  skipped, missing), the rod and damper on the body named by their attach, tie rod or toe link from the topology, a
  group role for screen readers. The "found automatically" count leaves out picked and typed points.

### App review fixes

- **The checker keeps the project's `check_thresholds` after an edit** (the Checks tab, the Properties flags, Compare
  and the report): an edited car is checked against the same limits file as the unedited one. Save as rebases the
  limits file's path to the new folder (as `cad.step`), and a project whose limits file is missing does not load.
- **A simulation run of the open car simulates its unsaved Kinematics edits.** The edited hardpoint files are
  snapshotted into the run store and the run's setup points at them, so the corner maps (cached by the files' bytes)
  are of the edited geometry. The setup panel says which geometry the next run simulates, each run stores and shows
  the geometry it simulated, and the report repeats it per run. The report lists only runs of its own car (others are
  named as left out) and a rig run's report lists no lap KPIs.
- **Compare diffs the hardpoints in the body frame**, each axle's origin offset added (as the 3D ghost and the report
  draw them): two files that give the same point in different origins no longer show every point moved. A new axle
  layout table (and the report's "Compare layout" sheet) gives the wheelbase and each axle's origin offset.
- **Clearance sweep minima are dropped after an edit or a rack change**, and the label never describes a sweep that
  was not run.
- Corner and roll tables refuse more than 2001 rows (400, with the reason), as the clearance sweep does.
- The server answers 404 only for a missing route (`NoRoute`); a `KeyError` or `IndexError` in a handler is a 400
  with its message. A non-ASCII token is a 401, not a 500. `/api/edit` takes exactly three finite numbers (`"123"`
  was read as [1, 2, 3], `5` gave a 500). `/api/sim/save` is reachable.
- **Paths**: Save, Save as, the setup save and the report need a full path, and the browser's path field starts with
  one (the car's folder, or the home folder for a bundled example). The report asks before replacing its files and
  keeps dots in the name ("car_v1.5" gives `car_v1.5.pdf`, as Save as now gives `car_v1.5.yaml`). The STEP export and
  the picks file refuse the bundled folder. Save as rebases relative `wheel.tyre_file` paths in the copied hardpoint
  files.
- **Properties**: Enter on an unchanged coordinate commits nothing (the text is compared with what was shown); values
  show at least 3 decimals, up to 6 when they have them; the frame line names the axle's x and z origin offset.
- **xlsx import, convert and templates**: the Setup sheet's Unit column is honoured (m, cm, in, g, N/m ... converted;
  any other unit refused); a Hardpoints ID on two rows is an error; a partly filled row is "incomplete", not missing.
  `convert.read_points` of a hardpoint file applies that file's frame, units and origin. CSV and XLSX templates keep
  the `vehicle` block (and its `category`) through the round trip, and a partly filled template row is a
  `ConvertError` naming the row.
- **Keyboard**: the model tree rows, the finding and area rows and the view-cube faces are reached with Tab, moved
  through with the arrow keys and activated with Enter or Space.
- The Simulation tab shortens Windows paths too; the report summary names the rod ("pushrod on the lower wishbone")
  and the damper ("on the rocker") in words; a cancelled sweep says "Sweep cancelled after N of M runs."

## 0.2.7 (2026-11-17): Import STEP for a car still in design

- **Skip: not designed yet.** A steering not designed yet (no rack in the CAD) is assumed for zero bump steer at
  design (three-position synthesis on the wishbones' motion, Milliken RCVD ch. 17), labelled "assumed: steering not
  designed" everywhere (checklist, picks file, hardpoint provenance, project, readouts, toe plot); the setup checker
  shows an info item and does not measure bump steer or Ackermann; step 4 says where the rack goes for zero bump
  steer. A damper not designed yet is left out; a right-side point can be left out of the symmetry check. One click
  on the step 2 stop ("Confirm, and skip the front steering") goes straight to the checks.
- **Corner diagram** on the right in step 3: a generic double-wishbone corner with every point named in plain words,
  the missing ones red; clicking selects the row; a toggle to the 3D view. Points are spelled out wherever shown.
- **Step 4 shows only what needs the user**: errors with a fix button, one "Assumed or skipped" line, one "found
  automatically" line; parts and picks in a closed Advanced section; the tyre-radius note is a field hint.
- No CAD part is ever preselected (a selection carried over from another file showed "Assign selected (936)").
- A rod end up to 1 mm off its bolted clevis stays high (the clevis point is the hardpoint by rule).

## Unreleased: Import STEP from a file to a saved car in a few clicks

Review fixes:

- Fill from a file never places a point from a mirrored or left/right-swapped file: the shared points must span
  three directions (a coplanar set, such as three points or the four wheel centres, fitted a mirrored file exactly
  with a half turn and put points 480 to 700 mm off at medium), at least six of them or two corners; a mirror image
  or a turn above 3 deg is refused; one residual above 3 mm, or an error above 3 mm at the farthest filled point, is
  a poor fit too (Fill anyway gives low confidence, the RMS in the note); an origin 50 mm or more away is asked
  about. The fit works in mm (a unit override in metres refused every file). The file loader's warnings are shown.
- Accept and check stops at step 2 when the frame is below high confidence (one line why), never accepts a low
  point (listed, and asked for unless it is on a symmetry-only corner), and lists the frame first and the toe used
  for free uprights, on steps 3 and 4.
- A point typed in the vehicle frame (allowed once the frame is confirmed) or mirrored keeps its vehicle meaning
  when the origin moves (a corrected loaded radius moved it 28 mm); a frame change resets it. The wizard says how
  far the origin moved.
- Live checks are never stale: dropped and run again on a frame, origin, toe, topology or picks change and on every
  undo; one worker, superseded jobs dropped; the UI follows them after every change.
- The culprit considers every point that decides the locking link (the kingpin for a tie rod, the rocker axis and
  PO's body for a rod) and never names an exact CAD point.
- Points typed or filled stay a warning in step 4 per corner, whether or not the corner solves.
- Express puts the frame, points and loaded radius back when it fails; axle names in a file are read as whole words;
  a topology with `rod: {type: none}` loads (it crashed the checklist).

- **Accept and check** (step 1): confirms the proposed frame with the loaded radius shown (the CAD tyre's radius
  until one is typed), accepts every proposal, runs the checks and opens step 4; what was accepted below high
  confidence is listed with Go to. With points missing it stops on step 3 showing only those rows.
- **Fill missing from a hardpoint file…** (step 3): a hardpoint file in any frame, units and origin, a project or
  the team workbook; aligned on the CAD points both hold by a least-squares rigid fit with its RMS (over 2 mm:
  nothing filled, Fill anyway); fills only the missing rows (typed, medium, citing the file).
- **Mirror from the other side** for every missing point whose other side has one.
- **Live check**: a typed, filled, mirrored or picked point checks its corners at once (bump +-25 mm, rack +-15 mm,
  mobility); a corner that does not solve names the link that locks and the point that is probably wrong
  (`suspkin.cad.pick.culprit`), ranked by where each point came from.
- Coordinates are entered with their axes said in words, or in the vehicle frame (toggle).
- Step 4: every message has a plain fix and a Go to; the checks' thresholds reviewed for false alarms on a valid
  car (docs/step_import.md, Checks before saving).
- Fixed: a confirmed suggested point that was a mirror image (typed, no STEP file recorded) was refused by the
  export as "not confirmed".

## 0.2.6 (2026-11-16): Import STEP saves a car whose rocker bearings are close together

- The link-length check (10 to 1000 mm, against wrong units or a misnamed point) no longer applies to two points on
  an axis: a rocker's two bearings 9 mm apart (RA1-RA2) blocked "Save hardpoints and project". Links (wishbone legs,
  rods, tie rods, damper) are still checked; any pair under 1 mm is still rejected by the loader.
- Step 4: when the checks fail to run, the wizard says so and offers "Run the checks again" instead of showing
  "Running the checks..." forever.

## 0.2.5 (2026-11-16): Import STEP, review of the real-CAD reading

- Front and rear: the axle without links when the other has toe links is at most medium; when the only links are a
  mirrored pair of balls on one lateral line (a rack's ends or two toe links alike) the front is a guess (low); the
  free uprights' steer is never front evidence. Until the frame is confirmed, a front or up below high caps every
  point (a front/rear swap was proposed high, 56 points high at the wrong corners); confirming lifts the cap.
- Free uprights per corner: an upright no tie rod or toe link holds is at most medium (with "Keep the CAD position"
  too); one free upright turned against its held partner is turned to the partner's toe (was high, up to 2.2 mm
  off), its suggested TRO turned with it; both free and steered: turned to 0 deg toe or the toe typed in step 2
  (each turns on its own, so their mean is not design intent); not steered (mirror images): not turned, the static
  toe kept. The route's toe takes
  'auto'; the step shows the toe used and "Use the default".
- Toe sign: toe-in positive as the model (atan2(a.x, a.y) of the outward spin axis): the import showed the opposite
  sign and the demo's `toe_deg` built toe-out.
- Overlapping rod designs: chosen by name only, so PO and PI are at most medium when their rod ends disagree (was
  high 0.8 mm off under another name); a rod end shared by designs counts for each, so every design is named.
- A turned pick in a revised file whose upright moved is reported changed (the stored angle was re-applied).
- Picks file: the toe is applied before a new scale and labels again without a frame; a partly bad toe changes
  nothing; a new toe keeps the confirmations of rows that did not move.
- Concept parts: by the part's own name or its immediate sub-assembly's, not a folder higher up.
- Cancel: a cancel that reaches the engine before the load it cancels, or before the worker call starts, still
  stops it (the wizard asks again while the load has not answered; the worker call checks the load is still
  wanted). Was: the reading went on and the Read button stayed disabled.
- Demo: `rod_variant_name`, `rod_variant_offset_mm`; a move and an upright turn compose. Tests: the review cases in
  `tests/unit/test_step_realcad.py`.

## 0.2.5 (2026-11-16): Import STEP reads a team's real CAD

Developed against a team's real Creo assembly (confidential, not in the repository); its habits are reproduced by
synthetic cars in the tests.

- Wheels: the tyre is the widest round part on the spin axis (its exact bounding along the axis), the wheel centre its
  mid-plane, cross-checked with the rim's and projected onto the hub bearing bore's axis (a wheel assembly mated off
  the upright's axis); a tyre's sidewall tori need not be symmetric; a wheel's radius is its tyre's outside, never a
  torus's R + r (a large fillet on the upright broke the axle test). The spin axis is the bore the wheel bearings fit
  into; SP is midway between two bearings. Cambered and toed wheels are no special case.
- Clevises: a ball within 5 mm of a bolt sits in that clevis; the clevis point is on the bolt, midway across the free
  gap between the lugs. Rod-end points (PO, PI, TRO, TRI, RD, DC) are the mounting member's clevis (medium with the
  offset when the CAD ball disagrees by more than 0.1 mm, the ball an alternative); ball joints of the wishbones stay
  the spherical bearing's centre (medium when it is off its bolt). Spacer pairs around an eye and clevises with
  nothing in them give the gap's point.
- The assembly tree: two to four ball joints in one sub-assembly are one member (a wishbone, a rod, a toe link); the
  upright includes the lugs and bolts of its sub-assembly. Overlapping designs of a rod are ranked (marked old or
  concept last, then the current part-number family), never averaged, the others listed as alternatives; concept and
  sketch parts are left out (noted).
- Rocker: an eye must carry something; the pivot is the one whose lever arm the rod acts across; RA1 and RA2 are the
  mid-planes of two pivot bearings when there are two. No coil-over in the CAD: the chassis eye is a mount of its own
  parallel to the rocker's free eye (medium).
- Missing members: a member found on one side only is suggested on the other (snapped to its empty clevis: medium; else
  the mirror image, typed: low) and stays missing until confirmed; missing on both sides (front tie rods): asked for,
  never invented. Front axle without a rack: the axle with no toe link when the other has toe links (high when its
  wheels are steered too); it gets a rack topology.
- Free uprights: an axle with no tie rod whose uprights sit turned about the kingpin: WC and SP are turned exactly
  (snap `turn`) to the toe set in the frame step (route `POST /api/step/frame {toe: {front, rear}}`, default 0 deg,
  null keeps the CAD); the CAD position stays an alternative.
- Notes: left and right differences above 0.5 mm; the datum-only warning says to export datum points as geometry.
- Snap: mode `axis_extent` (the axis of a face of revolution at its extent), combinations `axis_point` and `turn`
  (recipes round-trip through picks files and `relocate`).
- Wizard: step 2 shows uprights free to steer and their toe; step 3 lists the missing points ("Go to") and the
  suggested ones (status Suggested).
- `realistic_car(options=...)`: camber and toe, a tyre with unequal shoulders, tyre and rim off the axis, spherical
  bearings at the inboard ends, rod ends and toe links off their bolts, free uprights turned about the kingpin,
  overlapping rod designs, a concept part, a datum-only part; `omit` `RL:tie_rod:link` leaves the clevises; the demo
  CLI takes `--omit` and `--options`. Tests: `tests/unit/test_step_realcad.py`, the habits test in
  `desktop/ui/tests/step-import.spec.ts`.

## Unreleased (2026-11-16): Import STEP, review fixes: never a confident wrong point

- Pivots without a bush (a welded wishbone, a bush welded into its tube, thick chassis lugs) are taken at the bore of
  the member between the lugs or the mid-plane of the joint's axial extent (an exact midpoint of the outer lug ends),
  never a single lug (was 18 mm off along the axis); tubes link a pivot by its axis, not by the chosen bore (every
  wishbone of the insert car was missing).
- Wheel centre: two equal shoulder tori of a filleted tyre give their mid-plane, a shoulder torus alone is never the
  centre (was 65 mm off at high confidence); thin discs are excluded from the rim rule (the brake disc gave a centre
  55 mm inboard); the candidates are cross-checked and disagreeing ones are low with the reason. The spin point is the
  bearing that sits in a bore (a driveshaft's CV joint was taken, 60 mm off).
- Wheels: the four candidates that form a car (lateral parallel spin axes, two axles side by side, similar radii)
  instead of the four largest radii (a steering wheel replaced a road wheel: 53 confident mislabels); one wheel per
  place; a line carrying two wheels is split at the wheel features, so coaxial driveshafts and a spool never merge
  the rear wheels (was 3 wheels, no frame). Driveshafts on the spin axis are not assigned to the upright.
- Tolerances across parts 0.2 mm (were 0.02 mm: 5 micrometres of placement noise lost members), near misses noted;
  within one part 0.02 mm; sphere faces clustered by distance. Confidence comes from the evidence: roles guessed by
  elimination in a corner whose wishbones were not both found are low, a tie rod is high only as a two-ball link not
  on a wishbone axis, and every proposal is cross-checked against its mirrored corner (3 mm) and lowered when they
  disagree. Joints go to the corner on their side of the centre plane and axle, not to the nearest wheel.
- Loading runs outside the import's lock: the state answers with `loading` and the progress, `POST
  /api/step/cancel` and close kill the worker at once (were blocked up to 30 min on a hung file), `wait: false`
  answers at once; the wizard has a Cancel button while reading, Escape or closing cancels.
- A typed or picked front wheel centre defines the origin when no wheel was found; an axle that was not found can be
  added in step 2; the centre plane's lateral coordinate is asked for when it cannot come from both front wheel
  centres (was 0 silently). Frame changes (swap, flip, new axes) move picked and typed points to the corner and key
  that now name the same feature, or reset them, and the wizard says so. Axis codes only within 0.05 deg (was 0.5),
  the snapped angle shown; the frame selects without a proposed frame keep each other's choice.
- Files: picks saved with a .yaml suffix added (never replaced: `car.v2` becomes `car.v2.yaml`), asking before
  replacing and written atomically; Save writes the four files to a staging folder and moves them into place; a
  picks file is validated completely before anything is applied; part keys and assignment rules are linear in the
  number of parts (5000 parts: 0.01 s, was 1.6 s per call).
- `realistic_car(options=...)`: welded or insert wishbones, lug thickness, filleted or missing tyre, no rim, a
  steering wheel, rear driveshafts, per-part placement noise. Tests: `tests/unit/test_step_detect_robust.py`, the
  hang and cancel, frame change, picks file and performance tests in `tests/unit/test_step_import.py`, the Cancel
  button in `desktop/ui/tests/step-import.spec.ts`.

## Unreleased (2026-11-16): Import STEP, hardpoints found in the geometry

- **Import STEP** (ribbon and start screen; it was disabled): a four-step wizard that reads a STEP assembly, finds
  the wheels, joints and members from OpenCascade's exact faces and **proposes** every hardpoint of a double wishbone
  car (push or pullrod, rocker, coil-over, rack or toe link) with confidence, evidence and alternatives; the user
  confirms them (one by one or every high-confidence one), picks another face (exact snap preview; a fit only when
  accepted, labelled), types coordinates (labelled typed) or renames them. Frame (forward, up, which axle is the
  front), loaded radius and topology are proposed and confirmed; the checks (pick-session validation, assembly and
  travel solve, mobility, symmetry) gate saving; the hardpoint files, the project and a picks file are written and
  the car opens with every CAD part assigned to its body. No naming in CAD is needed. `docs/step_import.md`.
- `suspkin.cad.pick.detect`: feature extraction, wheel and joint recognition, member roles, frame proposal, labelling
  for any confirmed frame, and part-to-body proposals from the confirmed hardpoints' features.
- `server.step_import`: `/api/step/*` routes; OpenCascade runs in a persistent worker process (progress on the event
  stream, a hung file can be stopped); it also seeds the CAD parts cache.
- Picks: a `typed` status for coordinates the user types (`typed_point`, `PickSession.assign_typed`; kept by
  `relocate`), `PickSession.length_scale` for a unit override (export in ISO 8855, scaled). Project `cad.length_scale`.
- CAD parts: new bodies `damper_body` and `damper_shaft` (each rotates about its own eye, so the body stays on the
  chassis eye and the shaft on the rocker eye); assignment rules may name an occurrence (`path#2`) so identically
  named parts keep their bodies; the parts layer warns when almost no part touches the car's hardpoints (the cause
  of every part proposed as "Chassis: touches no hardpoint"). The start screen's Import from STEP no longer loads the
  parts around the example car.
- `suspkin.cad.demo.realistic_car` (and `python -m suspkin.cad.demo --realistic`): a synthetic car whose members are
  built from parts (bushes, spherical bearings, rod ends, rocker, coil-over, upright, hub, rim, tyre), in any CAD
  frame, unit and naming, with members left out or moved, for the tests. Tests: `tests/unit/test_step_import.py`,
  `desktop/ui/tests/step-import.spec.ts`.

## Unreleased (2026-11-12): desktop start screen and guided tour

- Start screen at launch when no car is open (it replaces the bare "Open a car" dialog, which stays in File and the
  title bar): New car from hardpoints (a front and rear hardpoint pair, or a copy of the generic FS car template
  written to a project file the user names), Open project (the native Open dialog in the desktop app, a path field in
  a browser), Import from STEP (the parts load around the template car or the user's own hardpoint pair; when the
  engine has no OpenCascade it says so and points to the hardpoint route), Recent projects (kept in the page's
  localStorage, newest first, moved or deleted files flagged and removable), a smaller "Examples to explore" section
  and a "What you can do" strip. File, Start screen brings it back over an open car.
- Guided tour of 8 steps over the real workspace (File menu, Kinematics ribbon, Checks and Simulation tabs, model
  tree, 3D view, Properties, results, status bar): spotlight, Next / Back / Skip, arrow keys and Escape, focus kept
  in the card and returned afterwards. Offered once after the first car opens; File, Help, Guided tour, the title
  bar's help button and F1 start it (with no car open, the generic example is opened first). Works at 1024 x 640 in
  both themes.
- The File menu takes the keyboard (arrow keys, Home, End, Escape); the open dialog closes with Escape. Failures to
  list the examples, reopen the last car or start the tour are shown instead of ignored.
- Server: `POST /api/new_from_template` (`server.welcome`; copies a bundled car with Save as's writer, refuses
  relative paths, folders, existing files without `overwrite` and the bundled data folder) and `POST /api/exists`
  (at most 50 paths); `/api/health` reports `cad` (STEP files can be read). Tests: `tests/unit/test_welcome.py`,
  `desktop/ui/tests/welcome.spec.ts`.

## Unreleased (2026-11-12): fixes from the independent review of the dynamics integration

The default rigid and compliant results are unchanged (every channel of the skidpad and acceleration runs identical
bit for bit). Regression tests: `tests/unit/test_integration_review.py`.

- Link loads with inboard motors: the drive torque no longer reacts on the upright (the recorder follows the
  model's `powertrain.outboard`, as does the steering-torque hand calculation). Changes the link loads of inboard
  cars (up to about 270 N·m per upright with the default motor).
- Body-mounted rotors (inboard motors, a diff): their reflected inertia G² J_rotor enters the wheel-spin equation only
  (`Params.J_body`), no longer the gyroscopic momentum on the upright (about 30 % less gyroscopic steer and camber
  moment for an inboard car; the diff layouts change the same way).
- Torque vectoring adds its left/right difference on top of the incoming split: with `torque_split: load` a zero yaw
  demand keeps the load split. Changes runs with TV on and the load split only.
- MF 6.1 rolling-resistance moment: led by Fz0 with (Fz/Fz0)^QSY7 (Pacejka 2012 eq. 4.E70) instead of Fz; QSY7 = 1
  is the MF 5.2 form. A 6.1 file without QSY7 reads it as 1; the synthetic 6.1 file now has QSY7 = 1 (it had 0, the
  5.2 form under the old equation), so its results are unchanged. **[output definition]** M_y of MF 6.1 files with
  QSY7 ≠ 1 changes by the factor (Fz0/Fz).
- ISO 8608 roads: at most 20 km per feature, the rig's speed × duration at most 20 km (speed ≤ 100 m/s, duration ≤
  600 s); beyond, a RoadError or RigError (HTTP 400) instead of exhausting the memory; the record is kept as compact
  float arrays.
- Comparing runs: the overlays fetch the plot channels as optional, so runs stored by an earlier version and 4-post
  rig runs compare (against time when a run has no distance); a run whose channels cannot be loaded is reported in
  the Simulation tab instead of the overlays vanishing.
- Tyre thermal model on (still off by default): the GG-V envelope the driver targets and the QSS report use the tyre
  grip at the start of the run (LMUX, LMUY × the grip scale at `initial_C`; summary `qss_tyre_grip_scale`, shown
  beside the QSS prediction), and traction control's feed-forward cap follows the tyres' current grip. Thermal
  skidpad (thermal runs only): QSS 4.832 → 5.145 s, simulated 5.017 s with a track-limit event → 5.140 s with none
  (−0.1 % against the QSS).
- MF 6.1 files: the wheel radius in the powertrain panel and the tyre width of the racing line's half width are read
  (they fell back to 0.23 m and the default width).
- Tyre files: an unlisted [UNITS] PRESSURE refuses only an MF 6.x file (MF 5.2 warns: it has no pressure terms);
  'N/m2' is accepted.
- Server: channel lists that are not lists of names, and a non-numeric step, are a 400 (were a 500).
- Link loads: the recorder uses the compliant rack (`ext.rack`) with a compliant steering system; the docstring
  states that the compliance toe and camber are not part of the solved pose. The influence cache writes a temporary
  file of its own per process and thread (parallel sweep workers raced on one name).
- Per-run state: `simulate.run_params` gives each run (and each rig run) its own powertrain, tyre temperatures,
  steering-rate memory and aero operating point; the rig's ISO post velocity includes the fade-in term z ġ.
- Validation (docs/dynamics_validation.md): MF 6.1 combined slip and every moment against an independent
  transcription with the 6.1 terms the synthetic file leaves at zero (§13a); the thermal model against an
  independent RK4 integration and its heating input and grip scaling inside the model (§14); the aero map against a
  hand calculation with a non-constant map, heave and pitch (§27); the battery power at fixed operating points
  against T ω / (η_g η_m η_inv) (§17); §22 to §27 name `validation_vehicle`.

## Unreleased (2026-11-12): vehicle model, compliance, rough roads and rigs, steering torque, aero maps

All in new modules (`dynamics.ext`, `elasto`, `steering`, `road`, `rig`, `aeromap`, `validation_vehicle`), with small
hooks in the model, the build, the logging, the sweep and the server; with the extensions off (the default) the
results are unchanged. docs/dynamics.md §5, docs/dynamics_validation.md cases 22 to 27.

- Elastokinematics: compliance steer and camber per corner from the engine's compliant corner (rod ends and inboard
  bearings or bushes per link, ball joints, brackets, bushes per pickup), the steering column and rack mounting,
  the chassis torsion between the axles; a rigid toggle (`compliance.enabled`) in the setup panel and the sweep.
  Engine: `CompliantSpec.rod_ends_by_link` and `inboard_bearings_by_link`.
- Road features on any track (profile, cambered road, bumps, kerbs, ISO 8608 classes A to H), drawn in the replay;
  the 4-post rig (sine sweep, sine, step, ISO road; heave, pitch, roll, warp or one corner) with the tyre-load
  variation, heave, pitch, roll and their frequency responses.
- Steering: rack force through the exact kingpin geometry, steering-wheel torque through the C-factor, rack
  friction, power assist; channels `steering_torque`, `steering_angle`, `rack_force`.
- Aero maps over front and rear ride height (ClA, CdA, balance or centre of pressure) at the live ride heights.
- The app: compliance and steering groups and a per-link editor, road features, the 4-post rig, a sweep panel that
  compares its runs, the rig's frequency responses, new plots.

## Unreleased (2026-11-12): link loads over a run, MF 6.1 tyre, tyre thermal model

- Link loads over a simulation run (`dynamics.linkloads`): every member and pickup load at every sample from the
  dynamic upright loads with the engine's s09 solver (structure grid, exact solves at the peaks), the peak table with
  time, track position and load case, the top-N peak instants as FEA load cases in the loads CSV, rainflow
  histograms (`forces.rainflow`, ASTM E1049), the checks (upright equilibrium, spring closure). CLI
  `dynamics loads`, routes `/api/sim/loads*`, the Loads view and force-coloured links in the Simulation tab.
- MF 6.1 (`tyre.mf61`): pressure terms, 6.1 camber terms, combined slip, turn slip off, relaxation as 5.2; selected by
  FITTYP 61; setup `tyre.pressure_kPa`; synthetic file `data/tyres/synthetic_generic_fs_mf61.tir`.
- Tyre thermal model (`tyre.thermal`, off by default): lumped temperature per tyre, grip scaling against temperature.
- Validation: docs/dynamics_validation.md §11 to §15.
## Unreleased (2026-11-12): electric powertrain and the fastest-line driver

- Electric powertrain (`dynamics.powertrain`): 1, 2 or 4 motors, hub or inboard, through a reduction; peak and
  continuous torque-speed envelopes with thermal derating, an efficiency map (or the generic loss model), the
  battery as OCV(SOC) plus a resistance with voltage sag, the FS 80 kW limit at the accumulator output, regen with a
  front share and the charge limits, PI traction control, torque vectoring (yaw-rate reference, gain, on/off),
  energy and lumped motor and inverter thermal. Channels for every motor and the battery; energy and SOC KPIs.
  Generic assumed defaults only. **[output definition]** the drive torque now follows this model (the generic car's
  accel and skidpad results move by under 1 %).
- Endurance: N laps of a closed course (`--track endurance`, an invented 360 m example), energy and SOC per lap.
- Racing line (`dynamics.racing_line`): minimum-curvature line inside the cones less half the car width and a margin,
  the QSS profile on it (periodic on a circuit), the QSS prediction against the simulated time in every run; the
  replay draws the line. `python -m suspkin dynamics line`.
- The app: a powertrain section in the setup panel (wheel-force envelope, pack), a driving-line choice, energy and
  QSS rows in the result, powertrain plots; TV on against off through the existing run comparison.
- Validation (docs/dynamics_validation.md §16-21): acceleration against the envelope integration, the energy balance,
  torque vectoring against the bicycle model with the controller, the ring, the 90° corner and the lap against QSS.

## Unreleased (2026-11-12): saving, compare and report, independent-review fixes

The review is in `theory/notes/review_save_compare_report.md`; each finding has a regression test in
`tests/unit/test_saving_review.py`.

- Front and rear in one hardpoint file: Save in place only with identical edits on both axles, Save as writes a file
  per axle; no edit is lost or moved to the other axle.
- An edit made during a save is kept: the session lock spans snapshot, write and reload, and only the saved edits
  are cleared.
- A setup saved with a project is used on reopen, also when it simulates the generic car; Save as keeps a generic
  setup on the generic car instead of pointing it at a car the simulator cannot drive.
- Compare: checker findings are matched within each (check, corner) group by title, limit and pose, so the bump and
  rebound `damper.stroke` findings stay apart and every finding is counted once.
- Metre files save (decimals scale with the unit); a .json project is written as JSON; CRLF line endings and file
  permissions are kept; Save as asks before replacing files.
- The report names the tyre by its file name only; the PDF and the workbook are written atomically and never into
  the bundled data.
- The synthetic tyre is found through `SUSPKIN_DATA`; the sidecar bundles `data/tyres` and every example file
  (dynamics setups, ARB geometry, tracks). Map cache version 4 (rack-line trimming).
- UI: recent setups ask before discarding changes; compare requests are ordered and the diff follows A; ghost
  materials, replay trail and listeners are disposed; a close right after a change still asks; a page that does not
  answer a close within 5 s no longer blocks it; the warning box and the pressed segment follow DESIGN.md.
- The unsupported-topology message is in words ("the front suspension (trailing arm) has no steering rack").

## Unreleased (2026-11-11): saving, compare designs, design report

- **Saving** (`suspkin.app.saving`; File menu, Ctrl+S, Ctrl+Shift+S): hardpoint edits written back into the hardpoint
  YAML as text (only the moved points' lines change; comments, order, number style and the file's own frame, units and
  origin kept; flow and block lists), the CAD part-to-body assignment as per-part `cad.assign` rules in the project,
  the simulation setup with its car and tyre references rebased. Save as writes a project, its two hardpoint files and
  `<name>.dynsetup.yaml`; reopening the project brings its setup back. Atomic writes; the bundled examples are never
  overwritten. Unsaved-changes marker in the title ("ULM019* - suspkin"), a prompt on open and on close (native
  dialogs in the desktop app via tauri-plugin-dialog, a path field in a browser), recent files. Tests: a round trip of
  every example hardpoint file, an edit, Save as and reopen of ULM019 (CAD frame) giving identical solver outputs, the
  CAD assignment, the setup, the whole design.
- **Compare designs** (`suspkin.app.compare`; File, Compare with…): a second car or a saved version as B; a dashed
  ghost in 3D and in the 2D front and side views, B's curves overlaid on the plots, hardpoint differences (dx, dy, dz,
  changed only), results at design and over the travel with deltas, checker findings as fixed, new and unchanged.
  Tests check the deltas against direct engine sweeps and the checker.
- **Design report** (`suspkin.app.report`; File, Export report): PDF (reportlab, Source Sans 3 bundled under SIL OFL
  1.1, vector charts, page numbers) and Excel (openpyxl, one sheet per section, numbers with units): car and
  topology, hardpoints, static values, curves over bump, roll and steer, checker findings with reasons and remedies,
  optional comparison and simulation sections, assumed values, engine version and inputs SHA-256. New optional extra
  `report = ["reportlab>=4.0,<6", "openpyxl>=3.1,<4"]`; a clear message without them. Tests: both example cars, the
  workbook's numbers against direct engine runs, page 1 rendered.
- The Simulation's dirty state follows the opened car before it is reported.
- Screenshots: `compare-designs.png`, `report-page1.png` (`scripts/report_page_png.py`).

## Unreleased (2026-11-11): Simulation follows the opened car, readable replay

- **Bug**: with ULM019 open, the Simulation silently used the generic example car. It now simulates the opened car:
  its bundled setup if it has one, otherwise a setup built from its own hardpoint, mass, spring and travel data with
  everything else assumed and tagged. The Setup panel shows "Car: ULM019" and "Use generic example car"; a topology
  the simulator cannot drive falls back with the reason shown. Corner weights give the weight split; a single
  unsprung mass applies to both axles.
- Corner maps drop rack lines that never solve (ULM019's front locks before its stated 30 mm) and the rack limit
  follows (27.5 mm).
- **Replay**: "the car just moves straight" was the chase camera locked to the car's heading over a bare road. The
  default view now frames the whole track with a fading path ribbon, a car marker, a ground grid and the FS skidpad
  cones from the rules layout (cones along the edges on other tracks). Camera modes: Track, Follow (north up),
  Chase (lagged yaw, higher and further back). Drawn wheel steer is checked against the engine's toe channel
  within 0.1°.
- Tests: car selection (opened car, bundled setup, unsupported topology, explicit setup), the ULM019 build with the
  trimmed rack, and a Playwright run of the ULM019 skidpad checking that the car circles on screen and the wheels steer.

## Unreleased (2026-11-11): dynamics, independent-review fixes

The review is in `theory/notes/review_dynamics.md`.

- **Run store**: run ids must match `[A-Za-z0-9_-]{1,64}` and resolve directly inside the store (symlinks followed);
  `../`, absolute paths and symlinks out of the store are refused (load, delete, compare, the `/api/sim` routes).
- **Understeer gradient** **[output definition]**: computed from quasi-steady samples only, as road-wheel steer
  minus Ackermann (δ − L r/V) against a_y: the slope over 0.2–0.6 g, or the secant at the steady a_y; the method is
  stored and shown, and runs with no steady part show "not available". A stiffer front ARB now reads as more
  understeer (skidpad, ARB 0 → 300 Nm/deg: 0.75 → 1.01 deg/g), with a regression test.
- **Driver**: curvature feed-forward δ = L κ + K a_y with 0.05–0.35 s preview, front-axle course and Stanley
  feedback, a lateral integral that resets on a curvature sign change, bleeds, is clamped and frozen at the rack
  stop. No cones on the skidpad at 85 % and 95 % or on the new example autocross (tests).
- **Brakes**: stick-slip holding torque solved through the mass matrix; the car holds on a 10 % grade at full
  pedal without creep (test). Regen is not modelled (documented).
- Track projection is stateless (a reused track starts at its start); roll or pitch beyond 60° stops a run as
  `rollover`; `t_max` is bounded to 600 s.
- Runs and sweeps run in child processes; cancelling a sweep stops every worker (test).
- The QSS includes the outboard brake / hub-motor torque reaction; the sim's effective anti-dive matches the engine
  within 1 point (new validation case; the earlier 21 % was body pitch projecting the braking force).
- `.tir` errors give the line number or key, never file contents; a missing longitudinal relaxation fit is warned.
- Assumed values are tagged throughout (setup files may list their own), computed ones are "derived"; the app shows
  names ("Front ARB 300 Nm/deg") and auto-names runs; a damper table editor with a force-velocity preview.
- Launch: torque demand ramp and a traction-control feed-forward cap at the tyre's peak Fx; no limit cycle.

## Unreleased (2026-11-11): full-vehicle dynamics and the Simulation tab

- **`suspkin.tyre`**: MF 5.2 / PAC2002 `.tir` reader (MF 6.x refused unless asked for, PAC89 / PAC94 / Fiala / FTire
  refused with the model named) and the Magic Formula 5.2: Fx, Fy, Mz, Mx, My with combined slip, camber, load,
  scaling factors (LMUX / LMUY exposed as track grip scaling) and the relaxation lengths; a fast float path for the
  time loop. Only an invented synthetic tyre ships (`data/tyres/synthetic_generic_fs.tir`); `*.tir` is ignored.
- **`suspkin.dynamics`**: a 14-DOF time-domain car (sprung 6, four bumps along the engine's exact kinematic paths,
  four wheel spins, rack input) assembled by Kane's method on corner maps precomputed from the engine (camber, toe,
  track and wheelbase change, motion ratio, ARB lever angle, instant-centre rotation); springs with ride-height
  preload, damper tables, ARBs in N·m/deg at the bar through the arb package, bump and droop stops, aero with an
  optional ride-height map, hub-motor or differential powertrains with traction control and the 80 kW limit, brakes
  with bias, rolling resistance; semi-implicit 1 ms integrator.
- Tracks and driver: FS acceleration, the rules skidpad, centreline CSV or drawn tracks, rigs (single-wheel bump,
  kerb, sine road, step and ramp steer, constant radius, ISO 8608 roughness); a quasi-static GG-V envelope from the
  full model for the speed target; pure-pursuit path following with a PI speed controller. Off track, cones, spins,
  wheel lift and bump-stop contact are reported.
- Runs: data-logger channels, laps and the skidpad timing rule, a run store, comparisons as setup and KPI deltas,
  parallel sweeps; `python -m suspkin dynamics run | sweep | validate | bench | tyre`.
- Server `/api/sim/*` routes and the desktop **Simulation** tab (setup editor with assumed values marked, tyre
  loading, track picker and drawing, run with progress and cancel, 3D replay with the suspension moving, channel
  plots synced to the replay, comparison overlays and delta table).
- Verification against analytical references (docs/dynamics_validation.md): understeer gradient, roll gradient,
  LLTD and the front-ARB shift, heave / pitch / wheel-hop frequencies, energy and momentum, gyroscopic moment, step
  steer and timestep convergence, FS event times. Docs: docs/dynamics.md.
## Unreleased (2026-11-11): desktop visuals, independent-review fixes

The review is in `theory/notes/review_visuals.md`.

- **Robustness**: every JSON number must be finite (NaN and Infinity are refused at parsing and in `_num`);
  `deflection_mm` is 0.01 to 50 mm; tessellation runs in a spawned worker process killed after
  `SUSPKIN_CAD_TIMEOUT_S`, so OpenCascade can no longer freeze the engine; the CAD cache is written atomically,
  user-only (0700 / 0600), and a broken file is deleted and rebuilt; the clearance sweep step is 0.5 to 25 mm and at most
  2000 poses; a relative STEP path resolves against the project folder; assignment rules are checked.
- **Measuring with CAD**: a hardpoint within 10 px of the cursor wins over the CAD part drawn in front of it.
- **Overlays** dispose their geometries and materials (GPU memory stays flat while dragging with measurements and
  clearance shown).
- **2D views in roll**: vehicle poses carry the front and side view outputs (instant centres from the contact-point
  twist, anti, the rolled car's roll centre); with one wheel moved there is no roll centre and the view says why. An
  instant centre at infinity is drawn as parallel construction lines labelled "IC at infinity".
- **Force ramp**: every stop at least 3:1 against the viewport in both themes, protan / deutan / tritan separation
  checked; the scale ends at the largest force rounded to a 1-2-5 step of a tenth of it.
- **Video**: sweeps are encoded with WebCodecs at a fixed 30 fps into WebM (own muxer), so the duration does not
  depend on the render speed.
- **Performance**: frame times count drawn frames only and are stated as software-rendered; CAD falls back to merged
  meshes per body without WEBGL_multi_draw; wheels share geometry, use a single-sided tyre and an opaque merged rim,
  and drop to 18 segments beyond 3.5 m.
- Tests: `test_server_visuals.py` 21; Playwright 19 (visuals 11).

## Unreleased (2026-11-11): desktop app, visual upgrades

- **Wheels and rims**: a parametric tyre (section width, aspect ratio, rim diameter) and rim (diameter, width, offset,
  spokes) from the wheel spec's tyre file, tyre block or rims preset, else a labelled default
  (`server/visuals.py wheel_geometry`); placed on the engine's wheel centre and outboard spin axis, so camber and toe
  of the drawing equal the engine's (Playwright compares them to 2e-4 deg).
- **Body transforms**: every exact solve, table row and roll pose carries the rigid transform of each body (upright,
  wishbones, tie rod or toe link, push/pullrod, rocker, damper, rack), a Kabsch fit of the engine's points.
- **CAD parts**: project key `cad: {step, frame, origin_offset_mm, deflection_mm, assign}` (new in
  `suspkin.project/1`, optional) and `/api/cad/*`: tessellation with the `suspkin.cad.pick` loader, cached by SHA-256,
  a binary mesh, a coarse level of detail (vertex clustering) drawn while the view moves, part-to-body proposals by
  the nearest hardpoints that the user confirms or changes. Parts follow their body at every pose. New example
  `generic_fs_car_cad` with a placeholder assembly from `python -m suspkin.cad.demo`.
- **2D views**: "Front view, instant centres" and "Side view, anti geometry", live with the drag; the solve and the
  tables carry the sweep's `fvic_*`, `svic_*`, `cp_*`, `wc_*` and `anti_*` columns, shown in the Properties panel too.
- **Clearance** of nominated pairs now and over the bump sweep (`/api/clearance`, `suspkin.clearance` plus CAD meshes;
  exact mesh-to-mesh distance for two CAD parts), red and amber against a threshold, linked to checker findings.
- **Forces**: links coloured by axial force under braking, cornering, bump or combined (`/api/forces`,
  `suspkin.forces`), editable g values, a colour-blind-safe diverging ramp in both themes, a legend in N and a hover
  readout; a vehicle value no file gives is asked for.
- **Measuring tool** (point to point, point to line, angle between links, height above the ground; hardpoints, links and
  CAD vertices snap; measurements follow the car), **section view** (x, y or z plane, offset slider, cheap caps),
  **video export** (bump, roll or steer sweep or the live view to WebM) and a **PNG at 2x**.
- The readout box beside the wheel no longer covers the view toolbar.
- Tests: `tests/unit/test_server_visuals.py` 16 (pytest 1436 passed, 14 skipped); Playwright 17 (`visuals.spec.ts` 9
  new). Screenshots: views-2d, clearance, forces, measure, cad-parts (generic examples only).

## Unreleased (2026-11-11): desktop app, independent-review fixes

The review is in `theory/notes/review_desktop.md`.

- **Checker counts from the engine**: `/api/check` returns `passed` (checks run - errors - warnings); the ribbon showed
  38 passed for ULM019 where the engine has 35. motion_ratio checks are in the "Damper and motion ratio" area.
- **Rack and roll limits**: both are clamped to their table ranges like bump. Before a table exists they fall back to
  exact solves, and a pose that does not assemble is never drawn: the value goes back to the last solved pose. Messages
  name the axis ("Cannot reach rack -29.50 mm: TRAVEL_LIMIT …"); `/api/solve` gives `limit_axis`.
- **Server hardening**: request bodies over 16 MB get 413, a negative or non-numeric `Content-Length` a 400 (no
  traceback); every request must carry `Host: 127.0.0.1:<port>` or `localhost:<port>` (421 otherwise); the served
  page no longer contains the token (the launch URL carries it in the fragment); `--exit-with-stdin` ends the engine
  with the desktop shell.
- **Engine stopped**: failed solves and fetches are caught everywhere; an "Engine stopped" dialog with Restart keeps the
  last solved pose. The progress text clears per task and shows the percentage. Undo and redo move their stack only
  after the engine accepts. The Tauri shell opens the window at once, reports a sidecar that exits, and restarts it.
- **Tauri**: the before-build and before-dev hooks run `npm` in `../ui` (object form with `cwd`); the crates follow
  `2` with a committed `Cargo.lock`; the CSP has no `'unsafe-inline'` scripts; the CI template uses `macos-15-intel`
  instead of the retired `macos-13`. The Linux build was run (`.deb`) and the app tested under Xvfb.
- **Follow system** re-themes the 3D view and the plots when the OS theme changes.
- **Drag**: a fixed 0.2 mm of bump per pixel (Shift 0.05, Ctrl 1), a faint design-pose ghost, a tighter default
  framing (the bounding box, not its sphere), and the readout placed beside the tyre.
- A refused edit gives a sentence instead of "float division by zero". The sidecar build finds the examples by folder.
- Playwright writes its screenshots to `ui/test-results/shots/`; `npm run screenshots` alone rewrites `docs/screenshots/`.
- Tests: `tests/unit/test_server.py` 19 (new: body limits, Host check, no token in the page, rack-limit axis,
  refused edit, pass count, exit with stdin); Playwright 8 (new: steer before the rack table, engine stop and restart;
  follow-system 3D and pass count added to existing tests).

## Unreleased (2026-11-11): desktop app v1

- **New: `python -m suspkin serve`** (`suspkin.server`), a stdlib JSON-over-HTTP server on 127.0.0.1 with a random
  port and token and a Server-Sent Events progress stream. It wraps the engine: open a project, a hardpoint pair or
  a bundled example; exact corner solves; fine bump / rack tables (0.25 mm) and roll tables (0.1 deg) for the
  drag fast path, with the reachable range and the engine status that ends it; full-vehicle roll poses; hardpoint
  edits (rebuilt and refused when the s06 input checks fail); the setup checker with the pose of each finding.
  Tests: `tests/unit/test_server.py`.
- **New: desktop UI** in `desktop/` (Vite, TypeScript, Preact, three.js, uPlot; Tauri 2 shell with the engine as a
  PyInstaller sidecar, plus a CI template for installers). See `desktop/README.md`; the Tauri build was not run in
  the development container (no webkit2gtk).
- `SweepTable` keeps the solved coordinates of each row (`q`), so a pose can be drawn.
- ULM019 has a bundled project file, `data/examples/ulm019/project.yaml`.

## Unreleased (2026-11-11): first real CAD exports

Tested on the team's Creo exports (a 32 MB AP203 chassis + suspension file, and a 71 MB AP214 full car with
1474 instances and 61,752 faces; not committed).

- **Fixed: segfault reading part names.** `label.FindAttribute(id, TDataStd_Name())` crashed inside OpenCascade on
  the AP214 file and killed the process. `cad.step._name` now walks the label's attributes.
- **New: warning for parts with no geometry.** `load_assembly` lists them in `Assembly.empty_instances`, and one
  warning names them, with counts, and the likely causes: datum-only parts, and excluded, suppressed or empty
  simplified-representation components. The `list-faces` CLI prints it.
- **New: readable names for placeholder bodies.** `display_name` / `Instance.display_name` show the nearest named
  parent, e.g. `HUB-0001 › COMPOUND`, for an exporter's placeholder body name (`SOLID`, `COMPOUND`,
  `SHELL`, `PRODUCT_ID_n_PRODUCT_DEFINITION` …). They are in `summary_rows()["display"]`,
  `Mesh.instance_display` and the CLI. References keep the full path.
- Tests: `tests/unit/test_cad_pick_realfile.py`.

## Unreleased (2026-11-10): CAD pick engine, independent-review fixes

The review is in `theory/notes/review_pick/review_pick.md`. Each finding has a regression test in
`tests/unit/test_cad_pick_review.py`, and each of those tests fails on 1c26bf3.

- **Relocation never re-targets a pick and never reports a moved part as unchanged** (HIGH-1, HIGH-2).
  - A face reference stores its part's placement, and a face is matched by its **part-local** signature.
  - An edited feature is `changed: re-pick needed`. A clevis's sibling bore is no longer taken: it was "moved
    32 mm".
  - Hit points follow the part's rigid motion, rotation included.
  - The re-snapped point must equal the mapped old point.
  - Any rotation or translation of the owning part reports `moved`, with `rotation_deg`. A 90° bracket was
    "unchanged".
  - A rename at the same placement is `renamed, verify`, never assigned.
  - A cylinder end survives an axis reversed on re-export (LOW-3).
- **Rear-corner origin** (HIGH-3): `axle_line='WC'` is refused on a rear corner, and `validate` requires a rear
  x_WC of minus a wheelbase. The origin stays on the front axle line (s01).
- **Frame references** (MEDIUM-1, LOW-10):
  - a ground plane normal must be within 0.5° of up, and a centre plane normal within 0.5° of lateral;
  - the only keys allowed are `ground='CP'` and a front corner's `axle_line='WC'`.
- **Picks loader** (MEDIUM-2): `validate_picks_doc` schema check, and every point goes through `assign`. A missing
  or mismatched status, an unknown key or a fit stored as exact is refused.
- **One picks file, one STEP** (MEDIUM-3):
  - every recipe records `step_sha256`;
  - `assign`, the combinations and `snap --picks` refuse a pick from another file;
  - `apply` refuses a changed or missing STEP unless `--force`.
- **Fits** (MEDIUM-4, LOW-2): degenerate fits are refused (radius above 10× the face size). `residual_max_mm` is
  the dense maximum (grid, edges, local refinement); RMS is documented as parameter-weighted.
- **Low:**
  - mirrored placements give outward triangles (LOW-1);
  - combinations and a non-integer `edge` return statuses instead of raising (LOW-4);
  - `relocate` on a malformed document returns `{error}` (LOW-5);
  - csys: a product name shared by several products, or mixed length units, is reported instead of guessed
    (LOW-6, LOW-7);
  - axle topologies are named as unsupported (LOW-8);
  - `assign_extra`, `set_alignment` and `set_lengths` are exported (LOW-9).

## Unreleased (2026-11-10): CAD pick engine (`suspkin.cad.pick`)

- **Hardpoints picked on exact STEP geometry**, the headless engine of a click-to-pick GUI (`docs/cad_pick.md`).
  Automation is off: the user picks every point.
  - `load_assembly`: an XCAF read with global placements (`read_step`), stable face references (instance path,
    occurrence, face index, geometric signature), a viewing mesh with a face ID per triangle, and the file's unit.
  - `snap`, in modes `sphere_centre`, `cylinder_axis_mid`, `cylinder_axis_at`, `circle_centre`, `vertex`,
    `torus_centre`, `cone_apex`, `cone_axis_at` and `plane_point`, from the analytic surface, never the mesh.
    `midpoint`, `axis_axis` (with the gap) and `axis_plane` combine two picks. A non-analytic face is refused
    ("not an exact sphere"), with the `sphere_fit` / `cylinder_fit` / `circle_fit` fallback labelled as a fit,
    with residuals.
- **`PickSession`**: the required and optional points from the topology library.
  - `assign`, `unassign` and `status`.
  - An explicit CAD-to-vehicle frame (presets, axis codes or a rotation, plus the ground, centre-plane and
    front-axle references) that is never defaulted ("frame not set", D65). `suggest_frame` only suggests.
  - Validation with the CAD import checks, the s06 input checks and the setup checker, with "not run" reasons on
    partial data.
  - Export to the hardpoint YAML through the CAD link's writer, with provenance per point.
- **`suspkin.picks/1`** files and **`relocate`** in a revised STEP file. Each point is reported unchanged, moved
  (distance), not found, ambiguous (never chosen) or refused.
- **Named coordinate systems** are read from the STEP entity model as candidate picks (`csys_point`). This is
  tested on synthetic files only.
- `read_step` also returns each part's name and global placement, plus the assembly nodes on request. Existing
  results are unchanged.
- CLI `python -m suspkin cad-pick list-faces | snap | apply | relocate`. `scripts/cad_pick_accuracy.py` gives the
  measured accuracy per mode.
- The solver, the outputs and the golden files are unchanged.

## Unreleased (2026-11-10): parity 3, the five parity-2 gaps closed

- **Tolerance stack-up on axle files** (`tolerance.axle_stack_up`, `axle_monte_carlo`, `run_axle_tolerance`; the
  `tolerance` command and `run_tolerance` dispatch on an axle file): worst case, RSS, Monte Carlo, shares and the
  allocation of the corner machinery; S by central differences of re-built axles (D64).
- **Steered solid axle** (`topology.steering` on a solid axle, kinematics only, D63): kingpins, knuckles, track rod,
  drag link on a slider; new axle channels `steer_deg_L/R`, `steer_travel_mm`, `steer_axis_track_mm`,
  `ackermann_pct` (s04). The axle's wheel carrier is its knuckle on a steered axle (`topology.axle.wheel_body`).
- **Axle clearance in the setup checker** (`axle.clearance`): tube, locators, track rod / drag link and the rims
  from the axle file's wheel spec; without a wheel spec a named "rims not checked" warning (never a silent rim).
- **Ball joints in the generic compliance assembly** (D61): rigid by default, a finite stiffness from the compliance
  file's `ball_joints` (`CompliantSpec.generic_ball_joint`). **[output definition]** a compliance file that gives
  `ball_joints` now also makes the arm ball joints of MacPherson and multilink corners elastic.
- **Pitch centre of a car with an axle end** (D62): `pitch_centre_{left,right}_{x,z}_mm` from the axle's heave
  side-view line through its SVIC.
- The double wishbone is unchanged (golden files untouched).

## Unreleased (2026-11-10): parity 2, review fixes, axle ends in the vehicle, compliance everywhere

- **Review parity fixes** (`docs/review_parity.md`, `docs/build_notes_parity2.md`, `tests/unit/test_review_parity.py`):
  **[output definition]** the live-axle propshaft reaction sign (m_x = −σ ΣT / i with T = +R F_x; F1, D57); ARB
  attachments resolve to the named body or are refused (`arm` on trailing arms, `strut` / `knuckle` on MacPherson
  only, `points:A,B,C` on one rigid body; F2); a twist-beam `points:A,B,C` bar mirrored onto the right half (F3);
  an axle file's `arb` block in the roll stiffness, the mixed roll split and the loads (F4); the bad cars made
  minimal with the intended check the highest-severity finding and severities in the co-fire declarations (F5,
  review general #10); **[output definition]** leaf-rate inputs `graduated_leaves_incl_master` /
  `extra_full_leaves` and a U-bolt clamp (the old keys refused; F6); `pair_distances` / `build_scene` use the car's
  rim, a rim pair without a wheel spec and a design `min_clearance` to the rim are named input errors (F7);
  topology-aware bump-steer and trailing-arm remedies (F8); missing spring rates named (F9); the s05 stiffness margin
  in `mixed_roll_split` (F10); strengthened tests (F11); `template` leaves `vehicle.category` to the user
  (`--category`) and the checker says when it used the default preset (F13); strut bending labelled at SL, the
  coaxial-spring assumption stated, a non-numeric axle point reported once (F14).
- **Axle files as vehicle ends** (D59): `build_vehicle`, `solve_motion` / `motion_sweep`, `pose_channels` (wheels as
  corner channels, `<axle>.axle.*`), the static roll split, the project vehicle run, `run_loads` and the checker on a
  mixed car (MacPherson + twist beam, double wishbone + four-link tested).
- **Compliance on every topology** (`compliance.generic`, D58): the compliant-element assembly from each topology's
  constraints; the compliance study on MacPherson, multilink, trailing arms and axle files (`AxleCompliance`).
- **Axle-level clearance** (`clearance.axle`) and **axle-level design from targets** (`design.axle`) (D60); the
  `clearance` and `design` commands and `run_clearance` take axle files.
- **Validation merged** from `suspkin/validation` (Chrono::Vehicle adapter, Knapczyk & Maniowski rig, RACE demo,
  OpenSus; `tests/validation/`, unchanged: every validation number reproduces).
- The double wishbone is unchanged (golden files untouched, every double-wishbone output bit-identical).

## Parity (2026-11-10): every analysis on every topology

- **Loads / FEA on every topology**: `forces.corner_loads` solves MacPherson, multilink and trailing-arm corners on
  their own constraint system (`forces.generic`; pickups in vehicle and CAD frames with the truss / spherical-inline /
  equal splits, joints, spring and rack, MacPherson strut side load and strut bending moment at SL, transmission
  placard); axle-level loads `forces.axle_loads` (solid axles, twist beams; live-axle drive and propshaft reaction;
  leaf wind-up; beam torsion); axle files in the load cases (`load_axle_any`, `axle_from_axle_file`), mixed with corner
  axles; FEA CSV `quantity` rows; app channels `quantity.*`.
- **Stiffness models** `topology.stiffness`: twist-beam torsion (Saint-Venant, `topology.beam`) and the multi-leaf rate
  (`locators[].rate`, the leaf becomes the seat spring) (D51, D52); `axle_roll_stiffness`.
- **Clearance on every corner topology** (strut tube, arm legs, links); **[output definition]** the rim comes from the
  car's wheel spec (`wheel.rim_preset` / `wheel.rim`) or the envelope file; with neither the rim is not in the scene
  and the result / checker say so (D53; review general #1); the threshold key `clearance_rim_preset` is removed; the
  generic FS example car states its rim.
- **ARB on any moving body** (`attach: carrier | knuckle | strut | lower_arm | arm | arm_<name> | axle |
  points:A,B,C`); `axle_level_arb` for a solid axle; drop-link loads on arms in the generic load solve.
- **Multilink**: `instant_kingpin` (the steer screw axis per pose, D54).
- **Vehicle**: `vehicle.axle_end` (an axle end under heave / roll / pitch, D55), `mixed_roll_split`.
- **Review findings**: bad cars checked with every check and declared co-firing (`BAD_COFIRE`, five cars made
  minimal; #10); topology-aware remedies (#11); **[output definition]** no tool-wide μ: cases file, tyre spec or the
  category preset (D56; #13); degenerate axles as named `AxleError`s (#14).
- The double wishbone is unchanged (golden files untouched).

## 0.8.0 (2026-11-09): a general-purpose tool for any car

- **Topology library** `suspkin.topology`: corner topologies are pluggable definitions (point schema, validation,
  Grübler count, build from the s06 constraint library); the double wishbone is unchanged bit-for-bit (every golden
  file and every earlier test passes unchanged). New: `macpherson` (cylindrical strut through a spherical top mount),
  `multilink` (`five_link`, `four_link`, `custom` links and A-arms; design virtual kingpin, D47), `trailing_arm` and
  `semi_trailing_arm`; axle level (`suspkin.topology.axle`, `suspkin.axle/1` files): `solid_axle` (link, Panhard,
  Watt's, leaf-equivalent locators) and `twist_beam` (D48), with heave / roll drivers, per-wheel and axle outputs,
  roll centre and roll steer. `topology.forces.link_loads` / `axle_link_loads`: multiplier link loads for any topology.
- **[output definition]** for the new topologies only: the steering axis is LBJ → strut top mount (MacPherson) or the
  design virtual kingpin (multilink); trailing arms have none (caster, KPI, scrub, trail NaN). The double wishbone's
  outputs are unchanged.
- Constraint library (`solver.constraints`): `UnitVector`, `Dot` (dot-1/dot-2, universal), `Parallel` (parallel-1/2,
  cylindrical, s06 row selection `cross_rows`), `Spherical`, `PointOnPlane`, `prismatic`, `LinearDriver`.
- **Setup checker** `suspkin.diagnostics` (26 corner and vehicle checks, 6 axle checks; findings with severity / measured / threshold / where / why /
  remedies / theory reference), presets `fs`, `club_race`, `road`; `python -m suspkin check`; `app.run_diagnostics`.
- **Options libraries** `suspkin.library` (rims, bearings, brackets, arb, load_cases, thresholds, defaults; user copy
  via `SUSPKIN_LIBRARY`): the clearance envelope defaults, compliance stiffness classes, ARB material, load-case tool
  defaults and transmission placards now read from it (same values).
- Generic input: `suspkin.io.convert` (any CAD axis convention), `suspkin.io.templates` (YAML / CSV / XLSX per
  topology), `project new --wizard`, `template`, `convert`, `library`, `axle`, `topologies` commands; frame name
  `Z_FORWARD_Y_UP` (the old `CREO_ULM019` name still loads); `import-xlsx --stem` defaults to the adapter's own stem.
- App: `run_diagnostics` / `DiagnosticsRequest`, `run_axle` / `AxleRequest`, result kinds `diagnostics` and `axle`,
  project section `axles`, project key `check_thresholds`, vehicle keys for the checker (`max_rack_travel_mm`,
  `damper_travel_mm`, `damper_stroke_mm`, `ackermann_intent`, `drive`, `category`); every new channel registered.
- Examples `data/examples/` (Blundell §2.3.2 and Dixon strut MacPherson, Knapczyk five-rod, Blundell §4.10 as a
  multilink, four-link, Dixon trailing and semi-trailing arms, direct-acting and pullrod double wishbones, Dixon's rigid
  axles, Watt's, Hotchkiss, twist beam, the clean generic FS car); `scripts/make_topology_examples.py`.
- Docs: `docs/TOPOLOGIES.md`, `docs/build_notes_general.md`, deviations D47–D50, README. Tests: 1023 passed, 10
  skipped (917 earlier tests unchanged; 106 new).

## 0.7.0 (2026-11-09): anti-roll bars, compliance and elastokinematics, the roll-gradient check

- **[output definition]** `vehicle.static.roll_stiffness`: `roll_gradient_deg_per_g` is now labelled the
  **suspension** roll gradient (unchanged value); new labelled fields per s05 "ARB and tyres": tyre roll stiffness
  ½ k_t T², the roll stiffness including tyres, its split, the s05 series-form gradient, the body-to-ground gradient
  of a rigid chassis on compliant tyres (`roll_response`, D42), each axle's suspension roll, and the LLTD with and
  without tyres. `k_phi_front/rear_Nmm_per_rad` now include any anti-roll bar (springs + ARB = suspension); the
  springs alone are `k_phi_springs_*`. ULM019 (no bar): suspension 0.396 °/g, body to ground 0.834 °/g; the team's
  0.83 °/g is reproduced to round-off (`reports/ulm019_roll_gradient_check.md`).
- `suspkin.arb`: `ARBSpec` (u_bar, t_bar, blade; rocker / arm / upright attachment), `BarStiffness` (G J / L, given at
  the bar, blade in series, or sized from a wheel target), `lever_state`, `corner_arb_outputs`, `axle_arb_outputs`,
  `arb_summary`, `size_bar_for_target`, `drop_link_forces`, `arb.loads` (drop-link point loads, axle deflection with
  the bar), `arb.study` (`suspkin.arbstudy/1`); `build_vehicle(..., arbs=)`, `VehicleModel.with_arb`, ARB channels in
  `pose_channels`; `forces.cases.axle_from_file(..., arb=)` and `run_cases` with drop-link loads.
- `forces.structure.PointLoad` and `corner_loads(..., point_loads=)`: a known force on an extra rocker or upright node
  (the drop link), its member and its chassis reaction reported.
- `suspkin.compliance`: `screw` (twists, screws, rod rows, null twist, JCN, Cartesian stiffness, constrained
  compliance, bushing stiffness, subframe stiffness), `knapczyk` (M1, M2, M3 from the published data), `model`
  (`CompliantSpec` and the `elements` block), `corner` (`CompliantCorner`: linear and nonlinear equilibrium,
  `cartesian_compliance`, unit-load `contributions`), `study` (`suspkin.compliance/1`).
- `suspkin.app`: `run_arb` / `ARBRequest`, `run_compliance` / `ComplianceRequest`, result kinds `arb` and
  `compliance`, project sections `arb_studies` and `compliance_studies`; registry entries for every new channel.
- Reports: `reports/ulm019_roll_gradient_check.md`, `reports/ulm019_arb.md`, `reports/ulm019_compliance.md`;
  `reports/ulm019_vehicle.md` regenerated. Studies `studies/ulm019_arb.yaml`, `studies/ulm019_compliance.yaml` (every
  value an assumption). Tests `test_roll_gradient_check.py`, `test_arb.py`, `test_compliance.py`,
  `test_arb_compliance_app.py`. Deviations D42–D46. `docs/build_notes_arb_compliance.md`,
  `docs/arb_compliance_format.md`.

## 0.6.0 (2026-11-09): vehicle (full-vehicle kinematics) and the GUI application layer

- **[output definition]** new driver `ground_contact` (`suspkin.solver.constraints.GroundContact`, `build_corner(hp,
  ("ground_contact", ...))`): the s06 geometric contact-point driver generalised to a ground plane of any attitude
  (lowest point of the rigid disc on n·r = d; parameters `gnd:nx/ny/nz`, `gnd:R`). It depends on q and p jointly, so
  `ConstraintSystem.gamma` takes a constraint's complete γ from `gamma_full` (D37). Existing drivers are unchanged.
- `suspkin.vehicle`: `build_vehicle(front, rear)` (files, dicts or `HardpointFile`; mirrored or explicit right
  corners; the rear file brought into the front frame by the CAD frames, ULM019 +0.25 mm; design ground fitted
  through the four contact points), `vehicle_from_xlsx`, `VehicleMotion(heave, roll, pitch, rack)`, `solve_motion`,
  `motion_sweep` (N-D grids by continuation between neighbours, progress hook), `RigidTyre` / `LinearTyre`;
  `corner_outputs`, `axle_outputs`, `vehicle_outputs`, `pose_channels` (body and ground frames, exact motion
  gradients), `roll_centre_migration`, `vehicle.static.roll_stiffness` (s05 split and roll gradient with the
  forces-branch vehicle parameters), `vehicle.closedform` (Dixon §8.7–8.11 and Gerrard eqs 6–11 oracles).
- `suspkin.app`: project file `suspkin.project/1` (schema version 1, migration hooks, validation), channel
  registry and `docs/CHANNELS.md`, `run_sweep`, `run_vehicle_motion`, `run_loads`, `run_design`, `run_tolerance`,
  `run_clearance` (request dataclasses in, `RunResult` subclasses out: inputs, inputs hash, numpy outputs, axes,
  labels, statuses, placards, timings, version; strict-JSON `to_dict` / `from_dict`; progress callback and
  `CancelToken`), `ResultsStore` and `compare`, `python -m suspkin project new|run|list|compare`.
- `sweep`, `clearance_sweep` and `tolerance.monte_carlo` take an optional `progress(i, n, label)` hook.
- Tests: `tests/unit/test_vehicle.py`, `tests/unit/test_app.py`. Data: Blundell & Harty App. A swing-arm vehicle
  (`data/reference/blundell_appA_{front,rear}.yaml` from `scripts/make_blundell_appA_vehicle.py` and
  `tests/reference/blundell_appA.yaml`). Report `reports/ulm019_vehicle.md` (`scripts/ulm019_vehicle_report.py`);
  `docs/build_notes_vehicle.md`; deviations D37–D41.

## 0.5.x (2026-11-09): transmission-angle placard (review_forces #4)

- **[output definition]** `suspkin.outputs.transmission`: transmission angle μ (deg, mechanism-design convention,
  90° ideal, 0° toggle, folded onto [0°, 90°]) of the tie rod / toe link against the steering arm and of the
  push/pullrod against the rocker and against its arm, from the velocity solution (D36). `TransmissionConfig`
  thresholds, DEFAULT warning < 20° and critical < 10°, set from a loads cases file `placards` block, design
  `options`, or the hardpoint `vehicle` block. Placards TRANSMISSION_WARNING / TRANSMISSION_CRITICAL.
- `Pose.transmission()`; sweep channels `transmission_steer_link_deg`, `transmission_rod_rocker_deg`,
  `transmission_rod_arm_deg` and 'D' placards; `sensitivity.OUTPUTS` entries of the same names.
- `corner_loads(..., transmission=)`: `CornerLoads.transmission_deg`, `near_toggle` (critical angle at the pose:
  every load of the result is flagged, NEAR_TOGGLE warning); envelope entries carry `near_toggle`; loads CSV columns
  `transmission_min_deg`, `near_toggle`.
- Design: the `toggle` constraint can use the same angle (`measure: transmission`; default `kingpin`, D24, so the
  committed studies are unchanged) with `min_angle_deg` defaulting to the critical threshold; the comparison table
  lists the transmission angles and the report warns when the optimised design is below a threshold.

## 0.5.0 (2026-11-09): forces (quasi-static loads for structural design)

- `suspkin.forces`: `corner_loads(model, q, PatchLoad, side, reaction, arm_model, idealisation, bracket, cad)` builds
  the 0-DOF s09 structure at a solved pose (spring/damper and rack locked as temporary constraints, wishbone legs and
  rocker as pin-jointed trusses, pushrod or damper end on an arm braced by bracket members or, `bracket="plate"`,
  attached by Form B) and solves Φ_qᵀλ = Q by minimum-norm least squares. `CornerLoads`: tension-positive axial
  force of every member, ball-joint / rod-end / damper joint forces, rack force, rocker pivot resultant, chassis
  pickup vectors in the vehicle and CAD frames under the truss, spherical + inline (ADAMS) and equal splits, per-body
  equilibrium residuals, condition number, status (OK, SINGULAR_JACOBIAN, ACCURACY_LOST, INPUT_OUT_OF_RANGE) and
  placards (LARGE_LOAD, SOFT/HARD_PLACARD, BRACKET_TRUSS, REDUNDANT_CONSTRAINTS with `NonUniqueLoadsWarning`);
  `to_dict()`. Brake and drive torques reacted outboard (upright) or inboard (driveshaft); free-rolling Fx; unsprung
  gravity and inertia at the wheel centre; right corners mirrored.
- `suspkin.forces.cases` and `python -m suspkin loads corner.yaml --cases cases.yaml --out loads.csv`:
  `suspkin.loadcases/1` files (`docs/loads_format.md`), vehicle data from the Setup sheet with sources, s05 weight
  transfer, standard cases (static, 3 g bump, cornering, braking, acceleration, combined, pothole, kerb strike), the
  deflected pose, the load envelope over cases × bump × rack with the governing case, FEA CSV with units and both
  frames, progress callback.
- `suspkin.forces.rollcentre`: scrub rate from link loads, the FBRC by the s09 3-D link-load route, the s03 moment
  form and Dixon's closed form, jacking per wheel and axle, the Morse & Starkey half vehicle, Gerrard's eqs 5 (2mg),
  12–15, 17, 20.
- Gates: Blundell §4.10 static load case against the ADAMS column (worst 0.043 N) and TC-BLU-06 (0.01 N); virtual
  work F_s = F·v_P/MR over travel (3.8e-15); equilibrium on random poses and wrenches (2.1e-14); multipliers against
  re-solved virtual displacements (3.6e-10); kinematic-model cross-check of the tie-rod, pushrod, damper and rack
  loads; redundancy warning; linearity; toggle and singular statuses; FBRC = KRC for a symmetric axle and the
  divergence under load (Badiru); Gerrard TC-GER-01/03/04/06 and a Gerrard-matched corner
  (`data/reference/gerrard_matched_corner.yaml`, `scripts/make_gerrard_matched_corner.py`).
- `reports/ulm019_loads.md` and `reports/ulm019_loads/*.csv` from `scripts/ulm019_loads_report.py` and
  `studies/ulm019_loads.yaml`; `scripts/forces_gate_summary.py`; `docs/build_notes_forces.md`; deviations D29–D34.

## 0.4.0 (2026-11-09): phase 3 (clearance, CAD link, exports)

- `suspkin.clearance` and `python -m suspkin clearance`: `suspkin.envelope/1` files (link capsule diameters per
  type, rod-end spheres, a rim inner envelope as a solid of revolution, an optional caliper box in the upright frame,
  chassis boxes and STL/STEP meshes, required clearances, pair rules); analytic capsule–capsule, –sphere, –box,
  –revolved and –mesh distances; primitives rebuilt on each solved pose; bump × rack sweep with per-pair minimum,
  closest points and pose, clearance map CSV, markdown report and heat-map plot. Defaults are stated assumptions
  (13 in rim, 19 / 16 / 22 mm links and rod ends).
- `min_clearance` constraint type in `suspkin.design/1` problems.
- `suspkin.cad` (optional extra `suspkin[cad]`, OpenCascade via cadquery-ocp) and `python -m suspkin cad-import`,
  `cad-export`: XCAF walk with global placements; naming rule (ULM019 sheet IDs, keys, aliases, regex); sphere and
  cylinder fits with residuals; STEP unit detection and override; workbook mode reusing the xlsx importer's Creo
  frame conversion and checks, template mode for any hardpoint file; import checks (presence, duplicates, link
  lengths, s06 input checks, track, wheelbase, unit spacing, left/right asymmetry) and a diff against the previous
  file; STEP (named points) and CSV export.
- `suspkin.export` and `python -m suspkin export-tables`: lap-sim lookup tables (camber, toe, MR, MR², kinematic RC
  height, track against wheel travel) and logger tables (damper-pot and rocker-angle to wheel travel with polynomial
  fits), units and the s11 circularity warning in every header.
- Exit-gate tests: seeded pushrod-through-wishbone and tie-rod-into-rim clashes found at the right pose (errors
  3e-14 / 1e-12 / 4e-6 mm against analytic and dense references), a clean geometry with no clash; YAML → STEP → YAML
  round trips within 1e-8 mm with identical solver outputs.
- `reports/ulm019_clearance_study_b.md` (study B options with the assumed rim) from
  `scripts/ulm019_clearance_study_b.py`; `scripts/phase3_gate_summary.py`; `docs/clearance_format.md`,
  `docs/cad_link.md`, `docs/build_notes_phase3.md`; deviations D27–D28.

## 0.3.0 (2026-11-08): phase 2 (sensitivity, tolerance, design from targets)

- `suspkin.tolerance` and `python -m suspkin tolerance`: per-coordinate tolerances (default, classes, per-point and
  per-axis overrides) in `suspkin.tolerance/1` YAML; first-order worst-case interval (s11) and labelled RSS of every
  output at every travel point from the exact s07 sensitivities; Monte Carlo check with worst-case vertices and a
  second-order flag; ranked contributors; inverse use (common scale and balanced per-point allocation for allowed
  bands); long CSV.
- `suspkin.design` and `python -m suspkin design`: `suspkin.design/1` problem files (free coordinates with
  packaging boxes, curve and scalar targets with tolerances and weights, `hold` and `reference` target values,
  link-length / clearance / toggle / output / MR / assembly constraints); nested exact evaluation with
  continuation-ordered warm starts and branch checks; exact design Jacobian; SciPy TRF for bounds-only problems,
  SLSQP or trust-constr with constraints, restarts and a Gauss–Newton SQP polish; Latin-hypercube multi-start;
  finite penalties for failed assemblies; ramp continuation for constraint probes; independent KKT check,
  multipliers with df*/dδ, SVD rank report with named null directions and regularisation; second-order check;
  report, optimised hardpoint YAML in the source frame, plots.
- **[output definition]** New sensitivity outputs: `krc_height_mm`, `krc_migration`, `dmr_dz_per_m`,
  `half_track_change_wc_mm`, `wheel_recession_mm`, `spindle_offset_mm`, `tie_rod_toggle_angle_deg` (new: tie-rod
  transmission angle, D24), `rack_per_steer_mm_per_deg`, `steer_axis_ground_x/y_mm`; composite `ackermann_pct` and
  anti % targets. `sensitivity.sensitivities_at_poses` reuses the perturbed models over many poses;
  `with_coordinates` (WC carries SP and CP).
- Exit-gate tests: Blundell §4.10 and ULM019 front/rear rebuilt from their curves, design Jacobian against full
  re-solves, Monte Carlo against the linear stack-up, robustness, Nocedal / Thomas et al. engine cases.
- `reports/ulm019_design_studies.md` (toggle, Ackermann, tolerance studies) from `scripts/ulm019_design_studies.py`;
  `scripts/phase2_gate_summary.py`; `docs/design_format.md`; deviations D17–D25.

## 0.2.0 (2026-11-08): phase 1b (outputs, ULM019 import, sweeps, cross-check)

- `suspkin.io.xlsx_import` and `python -m suspkin import-xlsx`: the team workbook to `data/ulm019_front.yaml`
  and `data/ulm019_rear.yaml`; frame `CAD_AXES` in the hardpoint format; `vehicle` and `provenance` blocks;
  user-typed `lengths`.
- s06 input checks 3 (rack centre on the rack line), 4 (typed lengths) and 7 (0.1 mm chassis perturbation).
- **[output definition]** New outputs: spindle offset r_h and hub offset x_h, wheel-frame caster and KPI,
  ground-referenced variants (any ground normal), bump caster and KPI rates, ε_BC2 and ε_BS2 from q″, FVIC and
  SVIC (homogeneous), instant screw axis and instant steer axis, kinematic RC with Dixon's velocity form and
  exact migration, roll camber / roll steer / roll toe (body and ground), anti-dive / rise / lift / squat with
  the s03 force-line table, MR / MR² / dMR/dz / rocker angle and rate / pushrod length, wheel rate, wheel
  angles, Ackermann % (s04, from straight-ahead) and steering ratio; right-wheel wrapper `outputs.side.for_side`.
- `suspkin.sensitivity`: design-set hardpoint sensitivities by implicit differentiation (s07).
- `suspkin.sweep` / `SweepTable` and `python -m suspkin sweep` (CSV with version stamp and input echo, s11
  placard codes C and D, optional `--plot`).
- `suspkin.crosscheck`, `scripts/ulm019_crosscheck.py` and `reports/ulm019_crosscheck.md`: ULM019 against the
  team's Simscape K&C and MATLAB solver; Simscape template baseline reproduced.
- Golden files `tests/golden/` and `scripts/regenerate_golden.py` (s12).
- Deviations D14–D16 logged.

## 0.1.0 (2026-11-08): phase 0 and phase 1a (solver core)

- Package skeleton, README, conventions summary, theory-deviation log.
- Hardpoint file format `suspkin.hardpoints/1` and a validating loader.
- Theory reference test cases and reader scripts copied into `tests/reference/` and run under pytest.
- Constraint library of s06, the point-coordinate corner (double wishbone, push/pullrod to a rocker, damper,
  rack or fixed toe link), Algorithm N, Algorithm C, velocity and acceleration solves, the closed-form oracle.
- Minimal wheel outputs **[output definition]**: wheel centre, spin axis, disc contact point P and locked
  P_k, camber, toe, caster, KPI, scrub, trail, half-track change, wheel recession, damper length.
