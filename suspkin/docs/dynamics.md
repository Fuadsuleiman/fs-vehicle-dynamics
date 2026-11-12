# Full-vehicle dynamics (`suspkin.dynamics`, `suspkin.tyre`)

A time-domain model of the whole car, built on the suspkin engine's exact corner kinematics: a driver drives it
around a track or a test rig, and the app replays the run with the suspension moving and plots the channels a data
logger would record. Setups (spring rates, an anti-roll bar at a given N·m/deg, aero, tyre grip) are compared run
against run. This page states the equations, what is assumed and where the model stops. The verification against
analytical references is in [dynamics_validation.md](dynamics_validation.md).

```bash
python -m suspkin dynamics run data/examples/generic_fs_car/dynamics/baseline.yaml --track skidpad
python -m suspkin dynamics sweep data/examples/generic_fs_car/dynamics/baseline.yaml \
    --key arb.front.at_bar_Nm_per_deg --values 0 150 300 --track skidpad
python -m suspkin dynamics validate          # every verification case, PASS / FAIL with numbers
python -m suspkin dynamics bench             # µs per step and the real-time factor
python -m suspkin dynamics tyre my.tir       # model, side, peak μ (never the coefficients)
python -m suspkin serve --ui desktop/ui/dist # the desktop app: Simulation tab
```

## 1. Model

### Bodies and coordinates

| Body | DOF | Coordinates |
|---|---|---|
| Sprung mass | 6 | CG position X (world), attitude R (body to world); speeds V, ω in body axes |
| Unsprung mass, each corner | 1 | wheel-centre bump s_i (m, + up relative to the body) along the corner's kinematic path |
| Wheel spin, each corner | 1 | Ω_i (rad/s) about the left-pointing spin axis, relative to the body |
| Steering | input | rack travel (mm, + toward +y), rate-limited, from the driver or a rig |
| Tyre slip states, each corner | 2 first-order | longitudinal and lateral carcass deflections (relaxation lengths) |

Frames follow s01 (ISO 8855: x forward, y left, z up). The body frame is the engine's: origin on the design ground
under the front axle line, so every corner map, CG and aero point is in the same coordinates as the hardpoint files.

### Equations of motion

With generalised speeds u = (V, ω, ṡ₁…₄, Ω₁…₄), Kane's method gives M(q) u̇ = Q − C(q, u) exactly for this set of
bodies:

* the unsprung mass of corner i is a point mass at the wheel centre W_i(s_i, rack); its velocity is
  v_i = V + ω × ρ_i + W_s ṡ_i (ρ_i = W_i − r_cg) and its acceleration adds the bias
  b_i = ω × V + ω × (ω × ρ_i) + 2 ω × W_s ṡ_i + W_ss ṡ_i²;
* the wheel and, for hub motors, the coaxial motor rotor are spin inertias J_w and J_r (the rotor turns at the
  reduction G times the wheel): the spin equation sees J_w + G² J_r, the gyroscopic angular momentum is
  (J_w + J_r)(a·ω) + (J_w + G J_r) Ω. The roll moment this produces in a turn is checked separately
  (dynamics_validation.md, case 5);
* M is the 14 × 14 mass matrix of the sprung inertia, the four point masses and the spin inertias, C every
  velocity-product term. The transport term ω × V of the body-frame CG velocity is integrated as a rotation of V
  over the step (M⁻¹ of its generalised force is exactly (ω × V, 0, …)), which keeps the kinetic energy of
  translation exact.

### Generalised forces

* **Tyre forces** act at the contact point P (below). Their partial velocity on s_i is that of the tyre material
  point, W_s + Ω⊥ × (P − W), Ω the upright's angular velocity per unit bump from the engine (Ω⊥ without its spin
  component). So a lateral force jacks the body through the corner's own swing-arm geometry and a longitudinal
  force through its side-view geometry: the force-based roll centre and the anti-dive / anti-squat terms come out of
  the kinematics, they are not separate inputs. Tyre moments Mz, Mx and the rolling-resistance moment act on the
  wheel.
* **Drive and brake torques** act on Ω_i. An outboard torque (hub motor, outboard brake) reacts on the upright,
  which adds −T (Ω·a) to the bump equation; an inboard one reacts on the body. This is the textbook difference
  between outboard anti-dive (contact-point path) and inboard anti-squat (wheel-centre path).
* **Spring, damper, bump and droop stops** act along the damper: Q_s = F dL/ds (F compression +, dL/ds = −MR from
  the engine).
* **Anti-roll bar**: Q_s,L = −K (θ_L − θ_R) dθ_L/ds and Q_s,R = +K (θ_L − θ_R) dθ_R/ds with K the bar stiffness at
  the bar (N·m/deg in the setup) and θ the lever angle from `suspkin.arb.kinematics.lever_state` on the axle's ARB
  geometry (a `suspkin.arb/1` file). Without a geometry an ARB motion ratio R_A (deg/mm, flagged assumed) gives
  θ = R_A z. The roll stiffness at the wheels is K (dθ_tw/dφ)², reported per setup.
* **Gravity** on every mass; **aero** downforce ½ρ ClA V² split front/rear at the axle lines (optionally scaled by
  front and rear ride-height tables) and drag ½ρ CdA V² at its height.

### Corner kinematics from the engine

`dynamics.maps` solves each axle's left template with the engine on a grid of wheel-centre bump (−45 … 45 mm,
2.5 mm) × rack travel (± the rack limit, 2.5 mm) by Algorithm C continuation (s06), and keeps for every grid point
the exact s07 derivatives: W, dW/ds, d²W/ds², the spin axis a and da/ds = Ω × a, Ω, the damper length and dL/ds,
the ARB lever angle and its rate, caster, camber and toe. In the time loop they are evaluated by cubic Hermite
interpolation in bump (with the exact derivatives at the nodes) and linear in rack; right corners are the mirrored
template at −rack. A grid point the engine cannot assemble is filled from its neighbours and listed in the car's
`map_failed_points`. Maps are cached on disk (keyed by the hardpoint file's bytes, the grid and the ARB geometry).

What this keeps from the engine: camber, toe and steer against bump and rack, track and wheelbase change, the
motion ratio and its progression, the ARB lever ratio, the instant centres (through Ω), the anti geometry and the
force-based roll centre. Topologies: every corner topology the engine solves with a `wheel_centre_z` driver
(double wishbone push/pullrod, direct acting, MacPherson, multilink, trailing arms); axle ends (solid axle, twist
beam) are not in the dynamics yet.

### Tyre contact and the Magic Formula

* **Contact**: the wheel is a rigid disc of radius R0 (the `.tir` UNLOADED_RADIUS) in the wheel plane; P is where
  the plane's downward radius meets the road; the deflection ρ = R0 − (distance from W to the road along that
  radius). Fz = Cz ρ + Kz ρ̇ ≥ 0 (VERTICAL_STIFFNESS, VERTICAL_DAMPING) along the road normal. A wheel that leaves
  the ground has Fz = 0 and is reported.
* **Forces**: MF 5.2 (Pacejka 2006 §4.3.2, the MF-Tyre 5.2 / PAC2002 set): Fx, Fy with combined slip (the G_xα and
  G_yκ weighting functions and the κ-induced side force), Mz (pneumatic trail, residual moment, the equivalent slip
  angles and the s Fx term), Mx and My, camber and load dependence, all scaling factors. Sign convention ISO-W:
  tan α = V_cy/|V_cx|, κ = −V_sx/|V_cx|, inclination γ positive with the top of the wheel to the right, so a left
  wheel's γ is −camber and a right wheel's +camber.
* **Side**: a tyre measured as `TYRESIDE = 'RIGHT'` is mirrored on the left corners (α, γ and the lateral outputs
  change sign), as MSC Adams does.
* **Transients**: first-order relaxation (Pacejka 2006 §7.2): σκ du/dt-form with the MF5.2 lengths
  σκ = Fz (PTX1 + PTX2 dfz) e^(−PTX3 dfz) R0/Fz0 and σα = PTY1 sin(2 atan(Fz/(PTY2 Fz0)))(1 − PKY3|γ|) R0, integrated
  exactly over the step; below VXLOW a damping term is added (the deflection model then behaves as a damped spring
  at standstill, so the acceleration event starts from rest).
* **Effective rolling radius** from BREFF, DREFF, FREFF.
* **Track grip scaling**: LMUX and LMUY (default 1.0) scale the peak friction. A rig (belt) measurement usually
  gives more grip than a track surface; the app shows this note beside the two values.

The reader (`suspkin.tyre.tir`) accepts the MF 5.2 / PAC2002 key sets (missing keys take the neutral MF5.2 values),
refuses MF 6.x unless `allow_mf6=True` (then it evaluates the 6.x file with the 5.2 equations at the nominal
pressure and says so), and refuses PAC89, PAC94, Fiala, MF-Swift contact models and FTire with a message naming the
model. Units: meter or mm, newton, radians, second.

### Elements and inputs

| Element | Model |
|---|---|
| Coil spring | F = max(F0 + k (L0 − L), 0); ride-height mode solves F0 so the design pose is the static pose; or a given preload |
| Damper | piecewise-linear force against damper velocity, bump and rebound tables (m/s, N), end slopes extrapolated |
| Bump stop | elastomer k x (1 + (x/x_p)²) beyond a damper-travel gap; droop stop linear beyond the droop gap |
| ARB | per axle, optional: K at the bar through the arb package's lever kinematics (above) |
| Aero | ClA, CdA, front split, air density, drag height, optional ClA scale tables against front and rear ride height |
| Powertrain | `hub4` (four hub motors), `rear_hub2`, `rear_diff` / `front_diff` (one motor, open diff or a locked one as a stiff viscous coupling); per-motor torque, power and speed limits, efficiency, the total power limit (FS 80 kW); traction control holding the driven wheels near a slip target, with a feed-forward cap at 95 % of the tyre's peak Fx at the wheel's current load times the wheel radius (so a launch does not ring between grip and spin); the driver ramps the torque demand from zero to full over at least 0.15 s; torque split by axle load, equal left/right (or every wheel by its load) |
| Brakes | total torque capacity, front bias, outboard or inboard; stick-slip: a wheel turning slower than 0.5 rad/s relative to its carrier is held by the torque that stops it (solved through the mass matrix with the other inputs), up to the capacity, so a braked car holds on a grade and does not creep; faster, the torque is Coulomb at the pedal's capacity. Regenerative braking is not modelled: the motors only drive, and every braking torque goes through the friction brakes |
| Rolling resistance | the `.tir` QSY1… My, or a coefficient |

### Integrator

Semi-implicit (symplectic) Euler at a fixed 1 ms step: u ← u + h M⁻¹(Q − C); then X, R (exponential map), s, the
rack, and the slip states from the new speeds. The driver and traction control are sampled at 200 Hz, the channels
logged at 100 Hz. Stability margin at 1 ms: wheel hop ωh ≈ 0.11, the relaxation and low-speed slip dynamics are
integrated exactly; convergence and energy behaviour are in the validation page.

Speed (generic FS car, synthetic tyre, measured with `python -m suspkin dynamics bench`; this machine had 2 cores
shared with other jobs, so the numbers vary by about ±30 %): 0.55 ms per step for the bare model. In the app every run
is a separate child process (multiprocessing spawn), so it does not share the server's interpreter lock and two runs
use two cores. Measured through the server (`SimSession`, cached maps and GG-V, the 22.5 s skidpad run, 0.74 ms
per step with the driver, traction control and logging): one run 1.35× real time (16.6 s wall); two runs at once
1.37× and 1.32× each (17.9 s wall for both), so a second run costs the first nothing on a 2-core machine. The first run of a new geometry builds the corner maps (≈ 7 s, then cached) and the
GG-V envelope (≈ 8 s, cached per setup).

A run's simulated time is bounded: `t_max` must be between 0 and 600 s (the server refuses anything else). A body
roll or pitch beyond 60° stops the run with the status `rollover`. The first run of a new geometry builds the corner maps (≈ 7 s, then cached) and the
GG-V envelope (≈ 8 s, cached per setup).

### Static equilibrium

At the start of every run the body height, roll, pitch and the four bumps are solved (scipy `root`) for vertical
equilibrium at the start speed (aero included); in ride-height mode the spring preloads are solved once at rest so
the design pose is static.

## 2. Driver, speed target and tracks

* **Speed target (QSS)**: `dynamics.qss` solves the full model quasi-statically for a speed and an acceleration
  (d'Alembert loads, tyre forces placed at the contact points, so the load transfer, camber and jacking are the
  model's own), takes each tyre's MF peak at its load and camber, and finds a_y,max(V), a_x,max(V), a_x,min(V) by
  bisection: the GG-V envelope. A two-pass profile (lateral limit, forward with drive, backward with braking) times
  the driver's share of the limit (default 85 %) is the speed target. The QSS envelope assumes every tyre can reach
  its own peak at once; the full model cannot quite (Ackermann, relaxation, the yaw balance), which is why the
  default share is below 100 %.
* **Path following**: steady-state feed-forward plus feedback at the front axle,
  δ = L κ̄ + K V² κ̄ − k_ψ e_ψ − atan(k_e e / V) − k_i ∫e, where κ̄ is the path curvature averaged over the next
  0.05–0.35 s of travel (preview), K the car's linear understeer gradient from the tyre's cornering stiffness at the
  static loads (bicycle model, so K V² κ̄ = K a_y), e_ψ the course of the front-axle velocity against the path
  heading and e the lateral error. The integral resets when the previewed curvature changes sign (the skidpad
  change of circle, a slalom), bleeds with a 2 s time constant, is clamped to ±1 m s and is frozen while the rack is
  at its stop (anti-windup). The road-wheel angle goes to the rack through the engine's steer-vs-rack table. The
  track projection keeps no state between runs: each call searches near the driver's last index and falls back to
  a global search, so a track object reused for a second run starts at its start. **Speed**: feed-forward from the profile plus PI on the error; the demand becomes throttle (through the
  powertrain limits) or brake. Running wide at the limit lowers the target, as a driver lifts.
* **Rigs**: open-loop rack input (step steer, ramp steer) with a speed hold, single-wheel bump, kerb strike, sine
  road (in or anti phase), constant radius, and an ISO 8608 random road on any straight.
* **Tracks**: FS acceleration (75 m, standing start 0.30 m behind the line); the FS skidpad from the rules geometry
  (centres 18.25 m apart, circles 15.25 m and 21.25 m, two right laps then two left, time = mean of the second right
  and the second left lap); any centreline from a CSV (x, y, optional width and elevation) or drawn in the app.
* **Events, never hidden**: a wheel over the track edge (a cone), all four wheels off (off track: the run stops), a
  spin (body slip > 25° or heading 70° off the path), a wheel lifting, a bump stop touched, a non-finite state.
  Every run has a status: completed, off_track, spun, rollover, time_limit, cancelled or numerical_failure. The
  app's result panel says "No cones hit" or the count. With the driver as above the generic car hits no cones on
  the skidpad at 85 % and 95 % of the limit and on the example autocross (`data/examples/tracks/autocross_example.csv`,
  an invented 244 m course: straight, slalom, hairpin, sweeper) at 85 % (tests/validation).

## 2a. Which car, and the replay

The Simulation tab simulates the car open in the kinematics workspace. When that car has a bundled dynamics setup
naming the same hardpoint files (the generic FS car), that setup is used; otherwise a setup is built from the car's own
files (`dynamics.setup.setup_for_car`): its hardpoints, and so its kinematic maps, motion ratios and rack, plus
whatever its hardpoint and project files give (mass, CG height, weight split or corner weights, unsprung masses,
spring rates, damper travel, rack travel). Everything else is the generic defaults, tagged assumed, with the
synthetic tyre. The Setup panel names the car ("Car: ULM019") and offers "Use generic example car". A topology the
simulator cannot drive (a solid axle or twist beam, or a front axle without a rack) falls back to the generic car,
and the panel says why. If the front linkage does not solve to the full stated rack travel (ULM019 locks between
27.5 and 30 mm), the rack lines that never solve are dropped from the map, symmetrically, and the rack limit becomes
the last one that solves; the car's info notes say so.

The replay opens on the whole track from a three-quarter view (drag to orbit, wheel to zoom), with the car's path as a
ribbon that fades with age, a ring under the car, a 1 m and 5 m ground grid, and cones: the FS skidpad from the rules
layout (16 inside each inner circle, 13 outside each outer circle away from the crossing, the entry and exit lanes),
other tracks every 3 to 5 m along both edges. "Follow" keeps the car centred, north up; "Chase" sits behind and above
the car and turns with it after a 0.6 s lag. Each wheel is drawn from the engine's corner points at its bump and the
frame's rack, so the drawn steer equals the engine's toe channel within 0.1° (Playwright test).

## 3. Results

Channels (100 Hz): speed, a_x, a_y, yaw rate, roll, pitch, heave, body slip, rack and road-wheel steer, throttle,
brake, distance, lateral error, the understeer angle δ − L r/V, downforce, drag; per corner Fz, Fx, Fy, Mz, slip
angle and ratio, camber to ground, damper travel and velocity, spring, damper, ARB and bump-stop force, bump-stop
contact, wheel travel and speed, drive and brake torque, toe. Summaries: time and laps (or the skidpad rule), peak
accelerations, and the roll and understeer gradients and LLTD from the quasi-steady samples only (|da_y/dt| and
|dr/dt| small, the car on a constant-curvature part of the path, |a_y| ≥ 0.1 g): the understeer gradient is the
slope of δ − L r/V (road-wheel steer minus Ackermann) against a_y when the quasi-steady samples span 0.2–0.6 g, and
otherwise the secant through the origin at the steady a_y (a skidpad, one load level). The method is stored with the
run and shown under the gradients; a run with no quasi-steady part (acceleration, a slalom) shows "not available".
For a gradient over the whole linear range use the ramp-steer or constant-radius rig. Runs are stored with the full
resolved setup (`dynamics.runs`), so a comparison lists the setup keys that differ and the KPI deltas, and overlays
the channels against distance. `dynamics.sweep` runs a parameter list in parallel processes.

## 4. Assumptions and limits (be honest when comparing with Adams)

What the model does not do, all of which MSC Adams Car can:

* **Flexible bodies**: no modal flex bodies (Adams: MNF). Compliance is quasi-static (§5): compliance steer and
  camber from the engine's linear compliant corner, the steering column and rack mounting, and the chassis torsion
  as massless subframe springs. The compliant deflection of the wheel centre itself is not applied (only the wheel's
  angles), and the compliance coefficients are taken at rack 0 (not against steer).
* **Bushings and joints**: linear stiffness only (per link rod ends, inboard bearings or bushes, ball joints,
  brackets, bushes per pickup); no bushing damping, nonlinearity, joint friction or lash (Adams: full nonlinear
  bushings).
* **Tyre**: MF 5.2 with first-order relaxation and a rigid-disc contact on a smooth road. No FTire or MF-Swift
  (belt dynamics, enveloping of short obstacles, high-frequency content), no MF 6.x pressure terms, no tyre
  temperature or wear. The single-wheel bump and kerb rigs therefore overstate the input of short sharp obstacles.
* **Unsprung bodies**: each unsprung mass is a point at the wheel centre moving on the kinematic path (its
  rotational inertia apart from spin is ignored; the links are massless).
* **Steering**: the driver commands the rack (position control); the steering-wheel torque (§5) is an output, it does
  not drive a steering-wheel inertia. Rack friction acts on the torque, not on the rack motion.
* **Driveline**: no shaft compliance or backlash; a locked differential is a stiff viscous coupling; motor maps are
  a torque, power and speed limit.
* **Aero**: maps over front and rear ride height (so pitch) with the centre of pressure (§5); no yaw or roll
  sensitivity, no transient aero.
* **Integrator**: fixed-step first order (Adams uses variable-step stiff integrators); the 1 ms step is verified by
  convergence tests, not adaptive error control.
* **Driver**: curvature feed-forward with preview and a PI speed controller; no driver model of perception delay
  or limit-seeking; the QSS speed target is a quasi-static envelope.
* **Regenerative braking**: not modelled (the motors only drive).
* **Tyre stiffness**: the vertical stiffness given in a corner file (front.yaml 95 N/mm in the example) and the one
  in the `.tir` (the synthetic file's) can differ; the dynamics use the setup's `tyre.vertical_stiffness_N_per_mm`
  when it is set and the `.tir` value when it is empty, and the engine's static wheel rate uses the corner file.
* **Relaxation**: a `.tir` without a longitudinal relaxation fit (no PTX1, PTX2) gets the lateral relaxation length
  for the longitudinal one too; the app and the CLI print a warning when that happens.
* **Track CSV**: columns x, y (m), optional width and z (or elevation), in that order when there is no header row;
  lines starting with # are comments. The centreline is resampled to a spline at 0.5 m and treated as a closed
  circuit when its ends are within 3 m (or 1.5 point spacings); otherwise it is timed between gates 2 m after the
  start and 1 m before the end.

Car-specific data live only in data files (`data/examples/...`, the user's setup and `.tir`); defaults are generic
FS values in `src/suspkin/library/dynamics_defaults.yaml`, and every value taken from there is listed as assumed in
the run and marked in the app. A setup file can also mark its own values as assumed (a top-level `assumed:` list of
keys or key prefixes; the example car marks its wheel inertias, dampers, aero, powertrain and brakes this way), and
values the model computes when the file leaves them empty (spring preloads in ride-height mode, the tyre vertical
stiffness and rolling resistance from the `.tir`) are tagged "derived". Editing a value in the app clears its
assumed tag. The app names every value ("Front ARB 300 Nm/deg", "Rear spring 35 N/mm"), never a dotted key, and runs
are named after the event and the setup changes ("Skidpad, front ARB 300 Nm/deg").

## 5. Elastokinematics, rough roads, the 4-post rig, steering torque and aero maps

All in new modules (`dynamics.ext` and the modules it joins: `elasto`, `steering`, `road`, `rig`, `aeromap`); the
model, the build and the logging call them through small hooks, and with every extension off (the default) the
results are bit for bit the earlier ones (`tests/unit/test_dynamics_ext.py`).

```bash
python -m suspkin dynamics compliance SETUP.yaml        # compliance coefficients, steering stiffness, kingpin
python -m suspkin dynamics sweep SETUP.yaml --key compliance.enabled --values false true --track skidpad
python -m suspkin dynamics run SETUP.yaml --track straight --road road.yaml --param speed=15 duration_s=6
python -m suspkin dynamics run SETUP.yaml --track rig4 --param input=sine_sweep pattern=heave amplitude_mm=3
```

### Compliance (`compliance:` in the setup; `dynamics.elasto`)

| Key | Default (typical FS, assumed) |
|---|---|
| `enabled` | false (the rigid model); the rigid toggle, also in the setup panel and the sweep |
| `corners`, `steering_system` | true, true: the parts that `enabled` switches on |
| `chassis_torsion_Nm_per_deg` | 1500 (front axle to rear axle); null = rigid |
| `steering.column_Nm_per_deg`, `steering.rack_mount_N_per_mm` | 15, 8000 |
| `<axle>.rod_end_radial_N_per_mm`, `inboard_bearing_radial_N_per_mm`, `ball_joint_radial_N_per_mm`, `bracket_N_per_mm` | 30000, 40000, 50000, 10000 |
| `<axle>.links.<link>` | per link: `rod_end_radial_N_per_mm`, `inboard_bearing_radial_N_per_mm` (a wishbone leg's chassis bearing or bush), `axial_N_per_mm` (the link's EA/L) |
| `<axle>.bushings.<pickup>` | the engine's bushes per pickup: `{k: [kx, ky, kz], R}` |

* **Corners**: the engine's compliant corner (`suspkin.compliance`, s09) is solved at bump nodes −40 … 40 mm for
  unit forces at the wheel centre and unit couples on the upright; the 2 × 6 matrices give the compliance toe and
  camber of each corner from its upright load: the tyre force at the model's contact point moved to the wheel
  centre, its couple without the part about the spin axis (a free wheel turns) and with the spin torque an outboard
  brake or a hub motor reacts on the upright. They turn the spin axis by small rotations about the vertical and the
  wheel's heading: wheel angles = kinematic map + compliance under the current loads (refreshed every 2 ms).
* **Steering**: 1/k_s = 1/k_mount + 1/(k_col (2π/C)²); the rack force moves the rack by Q_R / k_s, and the corner maps
  give both front wheels the exact steer of that travel.
* **Chassis torsion**: the front and rear suspensions sit on massless subframes rolling against the chassis'
  segments K_c L/a and K_c L/b (a uniform torsion tube split at the sprung CG); the springs, dampers, stops and ARB
  see the bump relative to their subframe, so each axle's elastic roll stiffness becomes K_φ K_seg/(K_φ + K_seg) and
  the lateral load transfer moves toward the axle that carries more of the sprung roll moment.
* Per-link stiffnesses are an engine extension too: `CompliantSpec.rod_ends_by_link` and `inboard_bearings_by_link`
  (`rod_ends: {default: …, tie_rod: …}` in a `suspkin.compliance/1` file).
* The GG-V speed target is computed with the rigid model.

### Road surfaces and the 4-post rig (`dynamics.road`, `dynamics.rig`)

A track spec carries `road:` features in track coordinates (arc length s, lateral l, left +): `profile` (height
against distance), `camber` (cross slope in %, + left up, with ramps), `bump` (1 − cos, a side or both), `kerb`
(a step over a ramp between two lateral offsets), `iso8608` (classes A … H, seeded; the standard's harmonic sum
on a 0.05 m grid, independent left and right wheel tracks). Each wheel reads the surface at its own (s, l), so
features follow curved tracks; the road normal tilts the contact. The replay draws the surface at true scale,
shaded by height.

The 4-post rig (`rig4`) stands the car on four posts (brakes held; pads fixed, or floating without horizontal tyre
force): a logarithmic sine sweep, a single sine, a step or an ISO road passing at a speed (the rear posts see the
front's road a wheelbase later), in heave, pitch, roll, warp or one corner. The tyre damping sees the post's
velocity. Outputs: tyre-load variation per corner (RMS, minimum), heave, pitch, roll, the body over each wheel, and
their frequency responses H1 against the post input (Welch, 4 s Hann segments) with the coherence; the body
resonance and the wheel hop are picked from them.

### Steering torque (`steering:` keys; `dynamics.steering`)

`c_factor_mm_per_rev` (90), `rack_friction_N` (60), `power_assist` (0), all assumed. The rack force is the
generalised force of everything on the front uprights along the rack with the bumps held: tyre forces at the contact
point through W_r + Ω⊥_r × (P − W), the tyre moments, the outboard torque reaction, the spring, damper and stop
forces through ∂L/∂r, the unsprung weight and inertia, the ARB. Ω_r (the upright's rotation per rack travel) comes
from Kabsch rotations of the engine's solved upright points between the map's rack lines. In static equilibrium this
equals the kingpin form: the moment of the tyre loads about the exact kingpin axis k̂ (with its caster and KPI) from
the scrub radius r_s and the mechanical trail t at the contact point,
M_kp = k_z (−t F_y − r_s F_x − F_z (r_s tan caster + t tan KPI) + M_z), divided by the steering arm of the tie rod.
Steering-wheel torque T_sw = (1 − assist) σ (−Q_R + F_f tanh(ṙ/1 mm/s)) C/2π, + to the left. Channels:
`steering_torque`, `steering_angle`, `rack_force` (and per front corner), `rack_compliance`.

### Aero maps (`aero.map`; `dynamics.aeromap`)

`aero.map` (inline or a YAML file): `design_ride_height_mm` [front, rear], the two axes `front_ride_height_mm`,
`rear_ride_height_mm` and the tables `ClA`, `CdA` and `balance_front` (or `cop_x_mm` behind the front axle).
Interpolation: bicubic Hermite with Catmull-Rom slopes, clamped at the edges; the live ride heights are the axle
lines' heights above the road under them. With no map the constant coefficients act exactly as before. Channels:
`ride_height_front/rear`, `aero_ClA`, `aero_CdA`, `aero_balance`, `aero_cop_x`, `aero_pitch`.

### Speed

Measured on the 2-core machine while two other builds ran on it (load average about 2, so the absolute numbers vary
by ±15 %), the 22.5 s skidpad run as the server runs it (`run_one`: driver, traction control, logging), three runs
each, interleaved: rigid (the default) 1.33, 1.36 and 1.37 × real time (729 to 753 µs per step; the steering-torque
channels cost about 4 µs per step at the 100 Hz log rate); compliance on 1.23, 1.25 and 1.27 × real time (791 to 815
µs per step). The compliance state is refreshed every 2 ms (`ext.UPDATE_EVERY`) and applied every step. The bare
model step, interleaved in one process: rigid 564 µs, compliant 629 µs. Road features cost about 40 µs per road read
(the projection is reused while the car moves less than 0.25 m).

## 6. Tyre data policy

Real tyre fits (a manufacturer's MF-Tyre file, FSAE TTC data) are confidential. The repository ships only
`data/tyres/synthetic_generic_fs.tir`, an invented and clearly labelled MF 5.2 file used by the tests, examples and
screenshots; `suspkin/.gitignore` ignores every other `.tir`; the app and the CLI print a tyre's model, side and peak
friction, never its coefficients. Load your own `.tir` from your disk (setup `tyre.file`, or the app's tyre field).
