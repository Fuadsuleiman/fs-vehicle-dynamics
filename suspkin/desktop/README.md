# suspkin desktop (v1)

A CAD-style workspace for the suspkin engine: open a car, see it in 3D, drag a wheel through bump, roll and steer
it, read the curves and run the setup checker. Every number on screen comes from the Python engine
(`python -m suspkin serve`); the UI does no kinematics.

```
desktop/
  ui/                     Vite + TypeScript + Preact + three.js + uPlot (the front end)
  src-tauri/              Tauri 2 shell: starts the engine as a sidecar and opens the window
  sidecar/                PyInstaller entry point and build script for the engine sidecar
  .github-workflow-template.yml   CI that builds Windows, macOS and Linux installers
  DESIGN.md               design tokens (both themes), type, spacing, icons, link colours
  docs/screenshots/       light, dark, drag in progress, checker, 2D views, clearance, forces, measure, CAD parts,
                          the STEP import checklist and part bodies, the wheel forces on the replay, Find anything
                          (deviceScaleFactor 2; generic examples only for the visuals)
src/suspkin/server/       the engine server: session.py (engine calls), http.py (routes, token, events)
```

## Run in development (browser)

Two terminals, from `suspkin/`:

```bash
python -m suspkin serve --port 8765 --token dev        # the engine (127.0.0.1 only)
cd desktop/ui && npm ci && npm run dev                  # http://localhost:5173, /api is proxied to 8765
```

Or one process with the production build: `cd desktop/ui && npm run build`, then
`python -m suspkin serve --port 8765 --ui desktop/ui/dist` and open the printed URL. It carries the token in the
fragment (`http://127.0.0.1:8765/#token=…`); a fragment is never sent over the network, and the served page itself
never contains the token.

The server prints one line on start, `{"event": "listening", "port": …, "token": …, "url": …}`. Every `/api` call
needs the token (`X-Suspkin-Token` header, or `?token=` for the event stream). Every request must name the server
in its `Host` header (`127.0.0.1:<port>` or `localhost:<port>`; anything else is refused with 421, which stops DNS
rebinding); request bodies are limited to 16 MB (413), and a bad `Content-Length` is a 400. Routes are listed in
`src/suspkin/server/http.py`. `--exit-with-stdin` (the desktop shell's mode) stops the server when its parent goes.

## Using it

- **Start screen** (at launch with no car open, and File, Start screen): a new car from your front and rear
  hardpoint files or from a copy of the generic FS car template, Open project, Import from STEP, recent projects
  (kept in the app's local storage; moved files are flagged) and the examples. **Guided tour**: F1, the help button in
  the title bar or File, Help; offered once after the first car opens.
- **New car, step by step** (File, the start screen; `docs/guided_entry.md`): a sheet that asks for one hardpoint
  or one car value at a time, with a drawing of where the point sits, Next, Skip and Back, paste of three numbers,
  and checks as you type. At the end it writes a real hardpoint workbook and opens the car. An unfinished entry is
  kept and offered at the next start.
- **Open a car**: File or the folder button. The bundled examples are ULM019 (`data/examples/ulm019/project.yaml`,
  the team's hardpoint pair) and the generic FS car. A project file or a front / rear hardpoint YAML pair can be
  opened by path.
- **Car numbers, Steering, What moves this** (Kinematics, bottom tabs; `docs/numbers.md`): every headline value of
  the car in one searchable table with copy and CSV; the wheel angles, Ackermann and turning radius over the rack
  travel with the tie-rod point for an Ackermann target in your CAD coordinates; the single hardpoint moves that
  change one geometry number by the amount you want, with their side effects. Each proposed move is applied with one
  button and undone with Ctrl+Z.
- **Setup lab** (tab; `docs/setup_lab.md`): setups A and B side by side on the full vehicle model. Sliders for
  springs, front and rear anti-roll bars, mass, CG, weight distribution, grip, aero and brake bias; the lateral
  acceleration slider rolls both drawings; charts, the A against B table, bars for a target and the yaw moment
  diagram. "Send B to Simulation" makes B the Simulation tab's setup.
- **Typed setup knobs** (Setup lab and Lap time): tyre pressure (with a tyre file that has pressure terms), front
  and rear static camber, front and rear ride height. Each is solved on the car's own adjusters with the kinematic
  maps rebuilt.
- **Handling manoeuvres** (Simulation, Track; `docs/manoeuvres.md`): steering frequency response, braking in a
  turn, lifting off in a turn, double lane change (ISO 3888-2) and slalom, each answered with its numbers.
- **Real data** (`docs/real_data.md`): one published Formula Student tyre (CC BY 4.0) in the tyre card, two real
  FS driverless courses and the Silverstone Grand Prix outline in the course lists, and **Trace a track from a
  picture** for an event's course published only as a map.
- **Undo everywhere, recovery, logs** (`docs/recovery_and_reports.md`): Ctrl+Z and Ctrl+Y across hardpoints, Car
  data, the Simulation's setup and the Setup lab; a recovery copy of unsaved work offered after a crash; a log file;
  File, Help, Report a problem (one zip, the car only if ticked); About with a check for a newer version.
- **Safety factors** (Forces tab, `docs/strength.md`): press Safety factors, type each link's tube (outer diameter,
  wall, material) and read the factor against yield and buckling over the four load cases.
- **Lap time** (tab; `docs/quicklap.md`): time the four events for the Simulation setup or lab A or B, see the
  points, the speed trace, the track coloured by speed and the g-g diagram, and what a step of each parameter is
  worth in seconds and points.
- **Wheel forces on the replay** (Simulation tab; `docs/dynamics.md`): run an event and watch each wheel's load, the
  force its tyre makes and the grip it has as arrows and a ring on the moving car, with the numbers and the car's
  acceleration in two cards. Forces (or F) shows and hides them; Above (or 4) looks straight down on the car; the
  button in the corner of the view hides the plots. Space plays, the arrow keys step a frame
  ([wheel-forces.png](docs/screenshots/wheel-forces.png)).
- **Find anything** (Ctrl+K, or the field in the title bar): type what you are after ("roll stiffness",
  "ackermann", "buckling", "dark") and press Enter to go to the panel that holds it or run the command
  ([find-anything.png](docs/screenshots/find-anything.png)).
- **Model tree**: axles, corners and hardpoints; squares are inboard (chassis-side) points, circles outboard ones,
  coloured by link family. Selecting a point shows its design position (at least 3 decimals, up to 6 when the value
  has them, so what is shown reads back as the value); type a new value and press Enter: the car is rebuilt and
  re-solved. Enter on a field whose text was not changed edits nothing. The frame line names the axle's origin offset
  (x and z) that the body frame adds. Ctrl+Z / Ctrl+Y undo and redo edits. An edit moves the left template, so both
  corners of the axle follow (the car is symmetric). The tree works from the keyboard: Tab reaches it, the arrow
  keys move between rows and open or close a group, Enter or Space selects.
- **3D view**: drag a tyre with the left button to move that corner in bump: 0.2 mm of bump per pixel of mouse
  movement along the wheel's travel on screen, whatever the zoom; hold Shift for fine (0.05 mm/px) or Ctrl for coarse
  (1 mm/px). While a corner is away from its design pose, its design pose is drawn as thin lines. The readout next to the
  wheel shows bump, motion ratio, wheel rate (k MR², no static spring-force term), camber, toe and damper length;
  the plot cursors follow. While dragging, values are interpolated from a 0.25 mm sweep the server precomputes in
  the background (each row an exact engine solve); on release the exact solve at that pose replaces them. At an
  assembly limit the wheel stops and the message names the axis and the engine status (for example
  "Stopped at rack -27.75 mm: TRAVEL_LIMIT …"), or the end of the swept range. Before a table is ready, bump, rack
  and roll fall back to exact solves; a pose that does not assemble is never drawn: the value goes back to the last
  pose the engine solved and the message says why.
- **Saving** (File, the floppy button, Ctrl+S, Ctrl+Shift+S): Save writes the hardpoint edits into the car's own YAML
  files (only the moved points' lines change: comments, key order, number style and the file's own frame, units and
  origin are kept, for flow lists and block lists alike), the CAD part-to-body assignment into the project file (as
  per-part `cad.assign` rules, so a reload gives the same assignment), and a changed simulation setup into its file
  (or `<project>.dynsetup.yaml` beside the project). Save as writes a project file plus `<name>_front.yaml` and
  `<name>_rear.yaml` beside it, every path rebased, and `<name>.dynsetup.yaml` referencing them and the tyre file; the
  app then works on the saved copy, and opening it again brings its simulation setup back. Every write goes through a
  temporary file and an atomic rename that keeps the file's permissions and line endings (a new file gets the
  umask default); numbers are written to 1e-6 mm or finer in the file's own unit (9 decimals in a metre file). The
  bundled examples are never overwritten (Save on one opens Save as); Save as asks before replacing existing files and
  refuses the car's own files as a target. A car whose front and rear axle are one hardpoint file is saved in place
  only when both axles carry the same edits; otherwise Save as writes a file per axle. The session is locked from the
  snapshot of the edits to the reload, so an edit made during a save lands on the saved files and stays unsaved. A
  setup saved with a project (`<name>.dynsetup.yaml`) is used whenever the project opens, also when it simulates the
  generic car (a topology the simulator cannot drive, or the user's choice); Save as keeps such a setup on the
  generic car. Paths in saved files are relative within one project tree and absolute when they would climb to the
  filesystem root or above the home folder; Save as rebases the project's `check_thresholds` and each corner's
  relative `wheel.tyre_file`, so the copy reads the same files. Save, Save as and the report take a full path only (a
  relative one would land wherever the engine runs); the browser's path field starts with one, in the car's folder
  or, for a bundled example, the home folder. A dot in the name stays ("car_v1.5" gives `car_v1.5.yaml`). The
  title bar shows unsaved changes as "ULM019* - suspkin"; opening another car, or closing the window, asks first. The
  desktop app uses the native save, open and confirm dialogs (tauri-plugin-dialog); a browser gets a path field. File
  lists the recent files.
- **Compare designs** (File, Compare with…): opens a second car or a saved version as B, the reference; the open car,
  with its unsaved edits, is A, and every difference is A − B, computed by the engine (`suspkin.app.compare`). B is
  drawn as a dashed ghost at its design pose in the 3D view and in the 2D front and side views, its bump curves are
  overlaid on the plots (legend A / B), and the bottom Compare tab lists the hardpoint differences (dx, dy, dz per
  point in the body frame, each axle's origin offset added as for the ghost, "Changed points only"; two files that
  give the same point in different origins show no difference), the axle layout (wheelbase and each axle's origin
  offset, A, B and A − B), the results at design and over the travel (camber, toe, caster, KPI, scrub, trail,
  roll centre, motion ratio, bump steer, camber gain, half-track change, anti %: both ends, the change across the
  travel and the largest A − B on it) and the checker findings side by side (fixed: in B only; new: in A only;
  unchanged). An edit of A re-runs the comparison.
- **Design report** (File, Export report): a PDF and an Excel workbook of the open design for a design event or
  review, written by the engine (`suspkin.app.report`, the optional `report` extra: reportlab and openpyxl): the car
  and topology, the hardpoint table, static values, curves over bump, roll and steer from the same tables the app
  draws, the checker findings with their reasons and remedies, optionally the comparison and the simulation (setup,
  KPIs, channel plots of the selected or compared runs, run deltas), the assumed values, and the engine version with
  a SHA-256 of the inputs. The workbook has one sheet per section with real numbers and units; the PDF is set in
  Source Sans 3 with vector charts and page numbers. Without reportlab the engine says which package to install. The
  checker uses the project's `check_thresholds`, edited or not. Only runs of this car are reported (a run of another
  car is named as left out), each with the geometry it simulated; a rig run lists no lap KPIs. Existing report files
  are replaced only after the app asks.
- **Engine stopped**: if the engine stops answering, a dialog says so and the view keeps the last solved pose.
  Restart starts a new sidecar (desktop) or reconnects to a restarted `python -m suspkin serve` (browser) and
  reopens the car from its files.
- **Motion bar**: bump (selected corner), roll (full-vehicle solve, 0.1 deg table) and steer (rack, 0.25 mm table),
  each with live dragging and a play button.
- **Navigation**: View > Mouse picks Creo (default), SolidWorks, CATIA, NX or Fusion. Rotation is about the point
  under the cursor; F fits; the view cube and View ribbon ease to standard views; perspective / orthographic toggle.

  | Preset | Rotate | Pan | Zoom |
  |---|---|---|---|
  | Creo | middle | Shift+middle | Ctrl+middle, wheel |
  | SolidWorks | middle | Ctrl+middle | Shift+middle, wheel |
  | CATIA | middle+left or middle+right | middle | Ctrl+middle, wheel |
  | NX | middle | Shift+middle, middle+right | Ctrl+middle, middle+left, wheel |
  | Fusion | Shift+middle | middle | wheel |

  The CATIA "click while holding middle" zoom is approximated by Ctrl+middle.
- **Checks**: Checks > Run checks runs `suspkin.diagnostics` with the Formula Student, club race or road limits. The
  list is the same as `python -m suspkin check` (an end-to-end test compares them). Selecting a finding shows why it
  matters and the remedies; "Show at …" (or a click in the bottom Checks tab) moves the car to the pose of the
  finding and highlights the corner. The project's `check_thresholds` apply before and after an edit. Finding and
  area rows are reached with Tab, moved through with the arrow keys and picked with Enter or Space; so are the faces
  of the view cube.
- **Wheels and rims**: a parametric tyre (section width, aspect ratio, rim diameter) and rim (diameter, width, offset,
  spokes) from the corner's wheel spec: `wheel.tyre_file` (a `.tir` file's UNLOADED_RADIUS, WIDTH, RIM_RADIUS),
  `wheel.tyre` (`unloaded_radius_mm` or `outer_diameter_mm`, `section_width_mm`, `aspect_ratio`, `rim_diameter_mm`),
  `wheel.rim` (rims-library parameters or a preset, plus `spokes` and `offset`) or `wheel.rim_preset`; otherwise a
  default sized from the loaded radius, labelled in the legend. Each wheel sits at the engine's wheel centre with its
  axis on the engine's outboard spin axis, so camber and toe at every pose are the engine's (a test compares them).
- **Import STEP** (ribbon, Kinematics, Model, or the start screen's Import from STEP; needs OpenCascade): a
  full-window wizard. 1 choose the STEP file (native dialog; a path field in a browser): it is read in a worker
  process and the engine proposes every hardpoint from the exact faces (ball joints, bearings, rod ends, bushes, the
  rocker bore, hub bearing, rim and tyre), with a unit override when the file's unit is wrong. 2 confirm the proposed
  forward and up (triad in the view; swap front and rear, flip up), the loaded radius of each axle and the topology
  of each axle. 3 the checklist per corner: status, confidence, coordinates; a selected row highlights its face and
  part and dims (or hides) the rest; Confirm (Enter), Confirm all high-confidence, alternatives, Pick a face (exact
  snap preview), Enter coordinates (typed), your own name; arrow keys move through the rows. 4 the checks (errors
  block saving), every CAD part with its body and the reason (per part, selected parts or a name pattern), Save
  hardpoints and project: the hardpoint files, the project with the CAD block and a picks file (a revised STEP file
  re-locates the picks) are written and the car opens with its parts on their bodies. `docs/step_import.md`.
- **CAD parts**: a project's `cad: {step: car.step, frame?, origin_offset_mm?, deflection_mm?, assign?}` (or Model >
  CAD parts > a STEP path) is tessellated on the server (`suspkin.cad.pick` loader; about 1/4000 of the model size,
  cached by the file's SHA-256 in `~/.cache/suspkin/cad` or `SUSPKIN_CACHE`, user-only, written atomically and rebuilt
  when broken) and drawn as one batched mesh. OpenCascade runs in a worker process that is stopped after
  `SUSPKIN_CAD_TIMEOUT_S` (default 1800 s), so a bad file never blocks the engine; `deflection_mm` is 0.01 to 50 and a
  relative STEP path is relative to the project file. Each part is
  proposed for the body whose solved design points it touches (wishbones, upright and wheel, tie rod or toe link,
  push/pullrod, rocker, damper, rack; anything else stays on the chassis); `assign` rules (`pattern: FL:upright`) come
  first. The model tree lists the parts by body with a visibility eye; a selected part's Properties give the body it
  follows (change it there), the reason for the proposal and its transparency; Confirm accepts all proposals. A part
  on a moving body follows that body's rigid transform at every pose (a Kabsch fit of the body's engine points, sent
  with every solve, table row and roll pose). The example "generic FS car with CAD" carries a placeholder assembly made
  from the hardpoints by `python -m suspkin.cad.demo`.
- **2D views** (Analysis > 2D views, or "Front and side views" above the 3D view): "Front view, instant centres" of the
  active axle (projected links, both wheels, ball joints to each front-view instant centre, the swing-arm lines from
  the contact patches and, at symmetric poses, the roll centre) and "Side view, anti geometry" of the active corner
  (side-view instant centre, the force lines from the contact patch and the wheel centre, the CG height and the 100 %
  line, anti-dive or anti-rise and anti-lift or anti-squat in %). Every value is the engine's (sweep columns
  `fvic_*`, `svic_*`, `krc_*`, `anti_*`), the same numbers as the new "Front and side view" rows of the Properties
  panel, and both follow the wheel drag. Without shares in the file the anti values are for the axle taking the
  whole force ("full share").
- **Clearance** (bottom tab): the minimum distance between nominated pairs (default: every link to the car's own rim,
  and each rocker CAD part to the nearest chassis parts; add any pair of links, rod ends, rim and CAD parts) at the
  current pose and, with "Over the sweep", over the bump travel, with the pose of the minimum. It uses
  `suspkin.clearance` (the project's clearance envelope or the defaults; CAD parts are meshes on their bodies). Red
  below the threshold, amber within twice it, with a dimension line and the value in 3D. A checker clearance finding
  links to its pair, and "Show at" on such a finding opens this tab. The sweep minima belong to the geometry, rack and
  travel they were measured at: an edit or a rack change drops them (the label then says "Current pose") until the
  sweep is run again.
- **Forces** (Analysis > Forces or the bottom tab): links coloured by axial force under braking, cornering, bump or
  combined (the `suspkin.forces` standard cases; the g values are editable), each corner at its current pose, with a
  purple-to-orange tension / compression ramp, a legend in N and a hover readout. Vehicle values come from the project
  and hardpoint files; one that no file gives is asked for, never assumed.
- **Measure** (Analysis > Measure or the bottom tab): point to point, point to line, angle between links and distance to
  the ground plane. Hardpoints, links (their ends) and CAD vertices snap; a hardpoint within 10 px of the cursor wins
  over a CAD part in front of it, and picks see through the tyres. A measurement
  holds its references, so it follows the car as it moves.
- **Section** (Analysis or View > Section): a clipping plane normal to x, y or z with a draggable offset; cut parts show
  a flat cap colour (back faces), which is exact for closed parts.
- **Export** (View > Export): a bump, roll or steer sweep at a fixed 30 fps (WebCodecs, each frame time-stamped), or
  whatever moves until Stop recording (MediaRecorder), to WebM, and a PNG of the 3D view at twice its size.
- **Theme**: View > Light, Dark or Follow system.
- **Status bar**: residual and scaled condition number of the last exact solve, frame, units, limits preset.

## Tests

```bash
cd suspkin && python -m pytest tests/unit/test_server.py         # server API (part of the full pytest)
cd desktop/ui && npm run build && npx playwright test             # starts the server on 8777 itself
cd desktop/ui && npm run screenshots                              # regenerates docs/screenshots on purpose
```

New in 0.5.0: `tests/unit/test_recovery.py`, `test_logs_update.py`, `test_sim_undo.py`, `test_lab_alignment.py`,
`test_manoeuvres.py`, `test_guided.py`, `test_published_tyre.py`, `test_real_courses.py`; `ui/tests/recovery.spec.ts`,
`about.spec.ts`, `undo.spec.ts`, `manoeuvres.spec.ts`, `guided.spec.ts`, `realdata.spec.ts` (and a typed knobs test
in `lab.spec.ts`). The UI suites run in CI on every push (`.github/workflows/suspkin-windows.yml`, job "UI tests").

`tests/unit/test_step_import.py` covers the STEP import (recognition on synthetic assemblies in several CAD frames,
units and namings, missing members, a revised file, part bodies, the routes end to end with the opened car's
kinematics); `ui/tests/step-import.spec.ts` runs the whole wizard on a synthetic unnamed STEP (with a face pick, at
1024 x 640 in both themes) and checks the opened car's kinematics against the known car and every part's body.

`tests/unit/test_server_visuals.py` covers the server additions (wheel sizes, transforms per pose, the CAD mesh
endpoint and proposals on a synthetic STEP generated in the test and on the bundled example, clearance against
`suspkin.clearance`, forces against `corner_loads`). `ui/tests/visuals.spec.ts` covers wheels (camber and toe of the
drawing against the engine), the 2D views against the Properties panel during a drag, CAD parts (proposals,
visibility, transparency, a part following its body's transform), clearance, forces, measuring, section, video and
PNG export and the readout placement; it writes both themes of each to `ui/test-results/shots/` and frame times to
`ui/test-results/perf-visuals.json`.

The Playwright tests cover loading a car, middle-drag rotation, wheel drag (interpolated readout against the
engine, exact on release), limit stops (including steer typed before the rack table exists), the theme switch
(including the 3D view following the OS theme), the checker and its pass count against the CLI, and a stopped and
restarted engine. They write `ui/test-results/perf.json` (frame times, readout latency, table compute times) and
their screenshots to `ui/test-results/shots/` (ignored). Only `npm run screenshots` writes `docs/screenshots/`.

## Measured performance

From `python scripts/desktop_perf.py` (engine alone, ULM019) and `ui/test-results/perf.json` (the wheel-drag
end-to-end test, headless Chromium with software WebGL):

| Quantity | Value |
|---|---|
| Bump table, 241 rows (0.25 mm over ±30 mm), front / rear | 3.3 s / 2.2 s alone; 4.2 s / 2.9 s during the UI test |
| Rack table, 241 rows | 3.2-3.4 s |
| Roll table, 61 poses (0.1 deg over ±3 deg) | 3.6 s |
| Exact corner solve (release) | 38 ms median in the engine; about 100 ms round trip from the page |
| Largest interpolation error of the 0.25 mm table | motion ratio 5e-6, camber 4e-6 deg, toe 4e-6 deg, damper 5e-5 mm, wheel rate 6e-4 N/mm, UBJ position 3.5e-5 mm |
| Readout latency during a drag (interpolate + update) | 0.1 ms median, 0.5 ms max |
| Frame time during a drag (v1 measurement, which also counted idle animation frames) | 16.7 ms median and p95; render 2-6 ms (command submission only) |
| Frame time during a drag with the synthetic CAD parts (33 parts, 10.6 k triangles), drawn frames only | 33 ms median, 0.83 s p95 (software WebGL on 2 loaded CPU cores) |
| One full draw of the generic car, synchronous (render + readPixels), software WebGL | 89 ms with the wheels, 52 ms without (19 k triangles in all; wheels share geometry and drop to 18 segments beyond 3.5 m) |
| Large STEP, manual check (1457 parts, 71 MB): first tessellation at 0.89 mm | 86 s in a worker process, 1.86 M triangles; cached reload 1.5 s in the engine, 0.4 s to build the batch |
| Same, coarse level of detail (10 mm vertex clustering, drawn while the view moves) | 222 k triangles, 1.7 s to make |
| Same, one synchronous draw in software WebGL | full detail 1.85 s, coarse 0.26 s |

## Download for Windows

The workflow `.github/workflows/suspkin-windows.yml` builds the Windows installer on a GitHub Windows runner: on
every push to `suspkin/dyn-integration` (build and smoke test only) and, for a tag `suspkin-desktop-v*`, as a
GitHub Release with the `-setup.exe` (NSIS) and the `.msi`. Before it bundles, the
workflow runs the engine's unit tests on Windows, freezes the sidecar and smoke-tests it (the server starts; a
skidpad run with link loads completes from the frozen executable). The installer is not code-signed yet, so
SmartScreen asks once: More info, then Run anyway. WebView2 is installed by the setup if it is missing.

## Build installers

Tauri 2 needs Rust, the platform WebView (WebView2 / WebKit / webkit2gtk-4.1) and, for the sidecar, PyInstaller:

```bash
cd suspkin
pip install -e . pyinstaller==6.22.3
python desktop/sidecar/build_sidecar.py                  # -> desktop/src-tauri/engine/ (one folder; with OpenCascade if suspkin[cad] is installed)
cd desktop/ui && npm ci && npm run build
cd ../src-tauri && npx @tauri-apps/cli@2.12.4 build       # installers in src-tauri/target/release/bundle/
```

The `beforeBuildCommand` / `beforeDevCommand` in `tauri.conf.json` use the object form with `"cwd": "../ui"`. A
plain-string command runs in the frontend directory the Tauri 2 CLI discovers; the `cwd` of the object form is
resolved from `src-tauri/`, where the CLI changes directory first (tauri-cli `dev.rs` / `build.rs`). `Cargo.lock`
is committed (made with `cargo generate-lockfile`; CI builds with `--locked`).

`.github-workflow-template.yml` does this on Windows, macOS (arm64 on `macos-latest`, x64 on `macos-15-intel`;
`macos-13` was retired) and Ubuntu; copy it to
`.github/workflows/` at the repository root to use it (it is kept inside `suspkin/` because this branch may not
change files outside it).

## Not done in v1

- **Desktop builds tested on Linux only.** In this container `cargo check`, the PyInstaller sidecar and
  `tauri build --bundles deb` succeed (an 80 MB `.deb`), and the built app was run under Xvfb (WebKitGTK): it starts the
  sidecar, opens and draws a car, shows the Engine stopped dialog when the sidecar is killed, restarts it, and leaves
  no engine process behind when the app is terminated. Windows and macOS installers come only from the workflow
  template, which has not been run.
- Import STEP recognises double wishbone corners only, on synthetic assemblies in the tests; other topologies and
  anti-roll bars are picked by hand (`docs/step_import.md`, Limits).
- Only the double-wishbone family (push / pullrod, rocker, damper, rack or toe link) is drawn with named links; other
  topologies open but show points and the upright only.
- Calipers are not drawn (rims and tyres are, parametric).
- Loads, compliance, design, clearance and the Table / Output tabs of the mockup are not in v1.
- The compared design (B) is drawn at its design pose only; it does not follow the bump, roll or steer of A.
- The native close prompt (Tauri) was checked with `cargo check` only, not in a running desktop build.
- Combined bump and roll: a wheel drag while the car is rolled resets the roll to 0 first.
- **Every frame time here is software-rendered** (SwiftShader in headless Chromium, no GPU in the container), and
  `vp.perf.frameTimes` now holds intervals between frames that were drawn (an animation frame with nothing to draw
  is not counted). About 60 fps on a mid laptop with the large STEP is **not verified**. The CAD parts are one
  BatchedMesh (one draw call) when the browser has WEBGL_multi_draw; without it (checked at start: some desktop
  webviews) each body's parts are merged into one mesh, rebuilt when a part is shown, hidden or made transparent. The
  coarse level of detail cuts the triangles drawn while moving by 88 %.
- CAD parts: the part-to-body proposals are only as good as the STEP frame and origin in the project's `cad` block;
  a rim spins with nothing (it follows the upright). Mesh-to-mesh clearance treats intersecting parts as touching.
  Clearance with CAD parts is per corner (parts of that corner's bodies and chassis parts within 700 mm).
- Video export records the 3D canvas only (no labels or panels); the PNG is the 3D view at twice its size. Sweep
  videos are encoded frame by frame with WebCodecs at a fixed 30 fps (a slow machine still writes the right
  duration); where WebCodecs is missing, and for "Record view", MediaRecorder follows the wall clock.
- In roll the 2D views show the rolled car (vehicle pose: instant centres from the contact-point twist, the roll
  centre in the body frame); with one wheel moved alone there is no roll centre, and the view says so.
