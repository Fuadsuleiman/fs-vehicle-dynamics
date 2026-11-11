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
  docs/screenshots/       light, dark, drag in progress, checker (deviceScaleFactor 2)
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

- **Open a car**: File or the folder button. The bundled examples are ULM019 (`data/examples/ulm019/project.yaml`,
  the team's hardpoint pair) and the generic FS car. A project file or a front / rear hardpoint YAML pair can be
  opened by path.
- **Model tree**: axles, corners and hardpoints; squares are inboard (chassis-side) points, circles outboard ones,
  coloured by link family. Selecting a point shows its design position; type a new value and press Enter: the car
  is rebuilt and re-solved. Ctrl+Z / Ctrl+Y undo and redo edits. An edit moves the left template, so both corners of
  the axle follow (the car is symmetric).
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
  finding and highlights the corner.
- **Theme**: View > Light, Dark or Follow system.
- **Status bar**: residual and scaled condition number of the last exact solve, frame, units, limits preset.

## Tests

```bash
cd suspkin && python -m pytest tests/unit/test_server.py         # server API (part of the full pytest)
cd desktop/ui && npm run build && npx playwright test             # starts the server on 8777 itself
cd desktop/ui && npm run screenshots                              # regenerates docs/screenshots on purpose
```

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
| Frame time during a drag | 16.7 ms median and p95 (display-locked 60 fps), 33 ms max; render 2-6 ms |

## Build installers

Tauri 2 needs Rust, the platform WebView (WebView2 / WebKit / webkit2gtk-4.1) and, for the sidecar, PyInstaller:

```bash
cd suspkin
pip install -e . pyinstaller==6.22.3
python desktop/sidecar/build_sidecar.py                  # -> desktop/src-tauri/binaries/suspkin-server-<triple>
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
- Hardpoint picking from STEP (the ribbon entry is disabled; v2).
- Only the double-wishbone family (push / pullrod, rocker, damper, rack or toe link) is drawn with named links; other
  topologies open but show points and the upright only.
- Rims and calipers are not drawn; the tyre is a cylinder from the wheel spec or a labelled default size.
- Loads, compliance, design, clearance and the Table / Output tabs of the mockup are not in v1. Saving an edited car
  back to YAML is not in v1 (edits live in the session).
- Combined bump and roll: a wheel drag while the car is rolled resets the roll to 0 first.
- Frame times were measured with software WebGL (SwiftShader) in headless Chromium; a GPU will be faster.
