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
python -m suspkin dynamics tyre my.tir       # model, side, peak μ (never the coefficients); --pressure-kPa for MF 6.1
python -m suspkin dynamics loads RUN_ID --store sim_runs --fea fea.csv --rainflow rainflow.csv   # link loads (§7)
python -m suspkin dynamics run data/examples/generic_fs_car/dynamics/baseline.yaml --track endurance --laps 3 \
    --line optimised --set powertrain.torque_vectoring.enabled=true
python -m suspkin dynamics line endurance    # the minimum-curvature line and its QSS lap time
python -m suspkin serve --ui desktop/ui/dist # the desktop app: Simulation tab
```

In the app a run of the car open in the Kinematics workspace simulates that car with its unsaved edits: the edited
hardpoint files (and the project file the setup names) are written to a snapshot in the run store
(`<store>/geometry/<hash>/`), the run's setup points at it, and the corner maps are built for it (their cache is keyed
on the files' bytes, so on the edited geometry). The setup panel says which geometry the next run simulates, and each
run stores and shows the geometry it simulated (`meta.geometry`); the design report repeats it per run. A setup for
another car (the generic example) never takes the edits, and says so. A cancelled sweep says how many of its runs
finished.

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

* **MF 6.1** (`suspkin.tyre.mf61`, Pacejka 2012 §4.3.2): a file with `FITTYP = 61` (or 'MF_61') selects it. It adds
  the inflation-pressure terms (PPX1–PPX4 on K_xκ and μx, PPY1–PPY5 on K_yα, μy and the camber stiffness, PPZ1–PPZ2
  on the trail and the residual moment, PPMX1, QSY8 on rolling resistance, PFZ1 on the vertical stiffness), the 6.1
  camber model (camber stiffness PKY6, PKY7 with the shift (K_yγ0 γ − S_Vyγ)/K_yα instead of 5.2's PHY3; PKY4,
  PKY5, PEY5, QBZ6, QDZ10, QDZ11, RBX3, RBY4, QSX4–QSX11, QSY5–QSY7) and λ′μ on the vertical shifts. The
  rolling-resistance moment is eq. 4.E70, −R0 Fz0 (…)(Fz/Fz0)^QSY7 (p/p0)^QSY8: MF 5.2's R0 Fz lead is QSY7 = 1
  (the value a file without QSY7 gets). The pressure is
  the setup's `tyre.pressure_kPa` (empty: the file's INFLPRES, else NOMPRES; outside PRESMIN–PRESMAX a warning says
  the terms are extrapolated). Turn slip is off (ζ = 1; the file's turn-slip coefficients are reported as unused).
  Relaxation lengths as for 5.2 (PTX*, PTY*), or K/C from LONGITUDINAL_STIFFNESS and LATERAL_STIFFNESS for a file
  without PTY1. As in the 5.2 implementation, α and γ enter as angles (the TNO equations write tan α and sin γ; under
  0.4 % apart below 6°), so with the pressure at NOMPRES and the 6.1-only coefficients neutral the model gives the
  5.2 result to round-off (dynamics_validation.md §12).
* **Tyre thermal model** (`suspkin.tyre.thermal`, off by default, `tyre.thermal.enabled`): one lumped surface/carcass
  temperature per tyre, C dT/dt = η P − (h0 + h1 |V|)(T − T_amb) with the slip power P = |Fx κ Vcx| + |Fy tan α Vcx|,
  integrated exactly per step; a piecewise-linear grip curve s(T) multiplies LMUX and LMUY of that tyre (peak force,
  not slip stiffness). Every value is a generic assumed default (heat capacity 3000 J/K, η 0.6, h0 4 W/K, h1 1.2 W/K
  per m/s, grip 0.90 at 30 °C, 1.0 at 80 °C, 0.88 at 130 °C). Channels `tyre_temp_*` (°C), `tyre_grip_scale_*`,
  `tyre_slip_power_*` (W). The GG-V speed target and the QSS report use the grip at the start of the run (LMUX,
  LMUY × s(`initial_C`), 0.883 at the default 25 °C; summary `qss_tyre_grip_scale`), and traction control's
  feed-forward cap follows each tyre's current grip; as the tyres warm up the driver keeps that starting target.

The reader (`suspkin.tyre.tir`) accepts the MF 5.2 / PAC2002 key sets (missing keys take the neutral MF5.2 values)
and MF 6.1 through `suspkin.tyre.load_tyre` (a plain `load_tir` still refuses 6.x, since the 5.2 class cannot
evaluate it); MF 6.2 is refused unless `allow_mf6=True` (then it is evaluated with the 5.2 equations at the nominal
pressure and says so); PAC89, PAC94, Fiala, MF-Swift contact models and FTire are refused with a message naming the
model. Units: meter or mm, newton, radians, second, pascal (or kPa, bar, psi).

### Elements and inputs

| Element | Model |
|---|---|
| Coil spring | F = max(F0 + k (L0 − L), 0); ride-height mode solves F0 so the design pose is the static pose; or a given preload |
| Damper | piecewise-linear force against damper velocity, bump and rebound tables (m/s, N), end slopes extrapolated |
| Bump stop | elastomer k x (1 + (x/x_p)²) beyond a damper-travel gap; droop stop linear beyond the droop gap |
| ARB | per axle, optional: K at the bar through the arb package's lever kinematics (above) |
| Aero | ClA, CdA, front split, air density, drag height, optional ClA scale tables against front and rear ride height |
| Powertrain | the electric powertrain (below): `hub4` (four motors), `rear_hub2` (two rear motors), `rear_diff` / `front_diff` (one motor, open diff or a locked one as a stiff viscous coupling); hub or inboard motors through a reduction; motor envelope, efficiency map, battery with voltage sag, the FS 80 kW limit, regen, traction control, torque vectoring, energy and thermal; the driver ramps the torque demand from zero to full over at least 0.15 s; torque split by axle load, equal left/right (or every wheel by its load) |
| Brakes | total torque capacity, front bias, outboard or inboard; stick-slip: a wheel turning slower than 0.5 rad/s relative to its carrier is held by the torque that stops it (solved through the mass matrix with the other inputs), up to the capacity, so a braked car holds on a grade and does not creep; faster, the torque is Coulomb at the pedal's capacity. With regen on, the motors supply the brake torque first and the friction brakes the rest (below) |
| Rolling resistance | the `.tir` QSY1… My, or a coefficient |

### Electric powertrain (`dynamics.powertrain`)

One, two or four motors, each through a reduction G with a gear efficiency η_g. Hub motors sit on the upright (their
torque reacts there, the outboard anti path, and the rotor's gyroscopic moment acts on the upright); inboard motors
(`powertrain.motor_location: inboard`) sit on the body and drive through shafts (the torque reacts on the body, the
rotor's reflected inertia G² J_r adds to the wheel's spin equation only, as `Params.J_body`: the rotor is not on the
upright, so it adds no gyroscopic momentum there; the same for the one motor of a diff layout). The chain per motor, wheel to battery (in regen
each efficiency multiplies instead of dividing):

| Stage | Model |
|---|---|
| Motor envelope | T ≤ T_avail, T ω ≤ P_avail V_dc / V_rated, n ≤ n_max at the shaft; T_avail, P_avail go from the peak values to the continuous ones as the motor (120 → 150 °C) or the inverter (70 → 85 °C) heats, linearly between the two temperatures. The corner speed of a permanent-magnet motor scales with the DC voltage, so battery sag lowers the power |
| Motor efficiency | a table η(T, n) (`powertrain.motor.efficiency_map`, torque_Nm × speed_rpm, bilinear), or by default the generic loss model P_loss = c_cu T² + c_fe (n / n_max)^1.5 + c_0 turned into such a table (peak ≈ 96 %); or a constant |
| Inverter | constant efficiency η_i |
| Battery | OCV(SOC) per cell (a table) × the series count, a pack resistance R: terminal voltage OCV − I R, the current for a terminal power P is I = (OCV − sqrt(OCV² − 4 R P)) / 2R, SOC −= I dt / Q. Discharge is limited by the rule limit at the accumulator output (FS 80 kW, held 0.4 % below because the wheel speed rises between two torque updates), the discharge current limit and the minimum cell voltage; charge by the charge current limit and the maximum cell voltage (a full pack takes little regen) |
| Regen | the driver's brake torque per wheel is met first by the motors: a share `regen.front_share` of the regen on the front axle, never more on an axle than that axle's brake demand (so the brake balance is kept), within the motor envelope and the charge limit, faded out between 10 and 4 km/h; the friction brakes supply the rest |
| Traction control | the feed-forward cap at 95 % of the tyre's peak Fx at the wheel's load times the radius, then per driven wheel a PI controller on the slip ratio above the target (default 0.10): cut = K_p e + K_i ∫e, kept between 0 and the wheel's torque, the integral frozen at those bounds (anti-windup) and unwound when the slip falls below the target |
| Torque vectoring | a yaw-moment demand M_z = K_tv (r_ref − r) with r_ref = V δ / (L + K_ref V²), the steady-state yaw rate of a car with the reference understeer gradient K_ref (default 0, neutral), limited to a_y,max / V; on each driven axle with a motor per wheel ΔT = M_z R_loaded / t is added to the right and taken from the left torque of the incoming split (`torque_split`; M_z = 0 leaves it unchanged; the axle sum kept, each wheel within ± its limit). It acts on drive and on regen torques, above 3 m/s; on/off and the gain are setup keys |
| Energy | every model step the wheel work Σ T ω_rel (the step's midpoint wheel speed relative to the upright: exactly the power of the drive torque in the equations of motion); every 10 ms it is passed down the chain with the efficiencies at the interval's operating point. Logged: the chemical energy ∫ OCV I dt, the energy at the accumulator output, the battery, inverter, motor and gear losses, regen |
| Thermal | per motor and inverter a lumped mass C dT/dt = P_loss − (T − T_coolant) / R_th (exact exponential update), the losses of the chain above |

All the defaults (`library/dynamics_defaults.yaml`) are generic assumed values: 21 / 10 N·m peak / continuous, 35 /
15 kW, 20 000 rpm, 13:1, a 140-cell 14 Ah pack with 0.30 Ω, 200 A discharge and 60 A charge. No product's data.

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

With the electric powertrain (energy flow every step, the electrical and thermal update every 10 ms, the
controllers at 200 Hz, the powertrain channels at 100 Hz) the skidpad runs at 1.31× real time and one flying lap of
the endurance example on the optimised line at 1.29×, measured on the process's CPU time (`perf.realtime_factor_cpu`,
best of three) because the machine was shared (load average 5 on 2 cores; the wall-clock factors were 1.21× and
1.25×). The same measurement of the code before the powertrain gives 1.30× on the skidpad: the powertrain costs
nothing measurable. The racing line takes about 1 s per track (cached), the periodic QSS profile 0.1 s.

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
  The acceleration is horizontal: it is turned into the rolled and pitched body before the equilibrium is solved
  (engine 0.9.0), so the four wheel loads sum to the weight plus the downforce at any acceleration. The same
  solver feeds the Setup lab (docs/setup_lab.md) and the Lap time tab's measured envelope (docs/quicklap.md).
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
* **Racing line** (`dynamics.racing_line`, track option `line: optimised` for drawn, CSV and endurance tracks): the
  centreline moved sideways, P_i = C_i + α_i n_i, inside the track less half the car's width (wheel-centre track plus
  half a tyre width) and a margin (default 0.3 m), minimising the discrete bending energy Σ θ_i² / ds̄_i ≈ ∫ κ² ds
  (θ the turning angle at a point, ds̄ the mean adjoining segment length): a bounded nonlinear least-squares problem
  in α (scipy `least_squares`, trust-region reflective, sparse tridiagonal Jacobian) on the centreline resampled every
  ~1 m. On an open course the start stays on the centreline. Where the track is narrower than the car plus the
  margin on both sides the line is held on the middle there and the line track says so (`info["warnings"]`, a
  `track_warning` event in the run, a CLI warning). ∫ κ² ds, not Σ κ² over fixed points, is what makes the
  problem scale: in a ring the line is the outer circle, a corner is opened out edge to apex to edge. The line is a
  track of its own (half widths measured to the original edges, the gates and the start moved to the same places), so
  the driver follows it unchanged and the cone events still use the real edges. The QSS profile on the line is the
  full model's GG-V envelope as before; a circuit gets the periodic profile (three laps solved, the middle one kept),
  so the speed at the line is the flying-lap speed. Every run reports the QSS prediction of its timed part at the
  driver's share of the limit (the profile the driver targets) and at the full limit, against the simulated time.
* **Endurance**: N laps of a closed course (`--track endurance`, the invented example
  `data/examples/tracks/endurance_example.csv`, 360 m, 4 m wide, or any closed CSV), flying start at 10 m/s 2 m
  before the line; per lap the time, the energy at the accumulator output and the SOC at the lap's end.
* **Rigs**: open-loop rack input (step steer, ramp steer) with a speed hold, single-wheel bump, kerb strike, sine
  road (in or anti phase), constant radius, and an ISO 8608 random road on any straight.
* **Tracks**: FS acceleration (75 m, standing start 0.30 m behind the line); the FS skidpad from the rules geometry
  (centres 18.25 m apart, circles 15.25 m and 21.25 m, two right laps then two left, time = mean of the second right
  and the second left lap); any centreline from a CSV (x, y, optional width and elevation) or drawn in the app.
* **Events, never hidden**: a wheel over the track edge (a cone), all four wheels off (off track: the run stops), a
  spin (body slip > 25° or heading 70° off the path), a wheel lifting, a bump stop touched, a non-finite state.
  Every run has a status: completed, off_track, spun, rollover, time_limit, cancelled, numerical_failure or
  model_failed ("the model failed"). The app's result panel says "No cones hit" or the count.
* **The geometry check before a run** (`dynamics.precheck`, from 0.3.1). A run is refused when the car's points are
  not a car's: the static-alignment and wheel-axis guards of the hardpoint workbook's Checks (|camber| over 10°,
  |toe| over 5°, the spin axis more than 15° from lateral, WC and SP under 5 mm apart, SP not inboard of WC, WC not
  outboard of the ball joints and the tie rod, the upright's points within 350 mm of WC, TRO outboard of TRI), a bump
  steer at design over 40°/m (from the corner map), corner-map points that do not solve within ±20 mm of design, or a
  spring rate that looks like another unit (N/m, lbf/in). Every corner given is checked, a right corner given on its
  own and a right-only file too; a mirrored partner once, as its left. The message names the corner and the points, for example "RL
  camber is 32.0° (from WC and SP): fix the hardpoints first". The app shows **Run anyway** under it, which repeats
  the refused action (a run or a sweep), and the CLI takes `dynamics run … --run-anyway` and `dynamics sweep …
  --run-anyway`. A run made anyway carries the issues as its first events.
* **A model that failed is not a spin.** The run stops as `model_failed` when the state is not a car's: |a_x| or
  |a_y| over 5 g, a tyre or suspension force over 100 kN, or a yaw rate over 300°/s or a roll rate over 200°/s
  while a corner's forces have left a car's range (a car rolling over with plausible forces is still a rollover). The
  event names the corner that went first (the first whose tyre or suspension force passed 10 times its static
  load within the last 0.5 s) and the inputs to check. After the run, a link force over 100 kN in the link loads also makes the run
  `model_failed`, naming the link that passed first, for example "RL toe link force 600 kN at 0.40 s: check the RL
  toe link and wheel points". This applies even when the driver checks had already called the run spun. A car that
  genuinely loses grip with plausible forces still ends as spun. Typical causes are a hand-typed point (a wheel
  centre typed 45 mm off tilts the wheel 32°) and a spring rate typed in N/m. With the driver as above the generic car hits no cones on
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

### Wheel forces on the replay

While the car moves, each wheel carries what its tyre is doing (the **Forces** button of the ribbon, or F):

- a **standing arrow** beside the tyre: the load on the wheel;
- an **arrow on the ground** from the contact patch: the force the tyre makes on the car, the sum of its
  longitudinal and lateral force, in the direction it acts. It is green while the tyre has grip in hand, turns amber
  from three quarters of its grip and red at the limit;
- a **ring on the ground**: the grip the tyre has at that load. An arrow that reaches the ring is at the limit.

The card over the view gives the same three things as numbers for the frame shown (load, tyre force, grip used with
a bar per wheel), and the length of arrow that stands for 1 kN. A second card draws the car's acceleration over the
whole run, with the frame shown as a dot: up is accelerating, down is braking, a left turn is on the left. The
arrows are drawn over the car so a wheel never hides one, and they grow with the camera's distance, so 1 kN is about
the same length on the screen from behind the car and from the whole-track view (where the rings are left out: four
of them are a blot around a car that small). The minus and plus beside the scale make them shorter or longer, from
0.5 to 3 times.

What is drawn is the run's own channels, `Fx_*`, `Fy_*` and `Fz_*` (the tyre model's forces in the wheel's own
axes, the contact load), at the replay's frame times. The ring is the tyre model's pure-slip peaks at the frame's
load and zero camber, the longitudinal one on the side of the slip the force has (driving or braking), drawn as an
ellipse; "grip used" is the force measured in that ellipse, `hypot(Fx / Fx_max, Fy / Fy_max)`. A real tyre's
combined-slip boundary is not exactly an ellipse and camber moves the peaks, so the figure can pass 100 % by a few
points at the limit: read it as how close the tyre is, not as a pass or fail. On the 4-post rig the tyres make no
horizontal force: the wheels show their load only.

Screenshots (the generic car on the synthetic tyre, at the hardest cornering of a skidpad run):
[from above](../desktop/docs/screenshots/wheel-forces.png), [from behind](../desktop/docs/screenshots/wheel-forces-chase.png).

**From above** (camera 4) looks straight down with the car's nose up the screen, the view the arrows and rings are
read in. **Larger view** (the button in the corner of the view) hides the plots. Keys, while no field has the
focus: Space plays and pauses, the left and right arrows step one frame (ten with Shift), Home rewinds, F shows and
hides the forces, 1 to 4 pick the camera (whole track, follow, chase, from above).

In the app the setup panel has a powertrain section (the total wheel force against speed: peak, at the power
limit and continuous; the pack) and the battery and control fields; the run panel offers the driving line
(centreline or optimised) for drawn, CSV and endurance tracks, and the replay draws the optimised line on the track
([racing-line.png](../desktop/docs/screenshots/racing-line.png), [powertrain.png](../desktop/docs/screenshots/powertrain.png)).
Torque vectoring on against off is two runs ticked for comparison: the setup difference, the energy and the
yaw-moment overlay.

## 3. Results

Channels (100 Hz): speed, a_x, a_y, yaw rate, roll, pitch, heave, body slip, rack and road-wheel steer, throttle,
brake, distance, lateral error, the understeer angle δ − L r/V, downforce, drag; per corner Fz, Fx, Fy, Mz, slip
angle and ratio, camber to ground, damper travel and velocity, spring, damper, ARB and bump-stop force, bump-stop
contact, wheel travel and speed, drive and brake torque, toe; the powertrain's battery voltage, current and power,
SOC, energy, the torque-vectoring yaw moment, its activity and yaw-rate reference, and per motor torque, speed, DC
power, motor and inverter temperature, the traction-control cut and the derating. Summaries: time and laps (or the skidpad rule), peak
accelerations, and the roll and understeer gradients and LLTD from the quasi-steady samples only (|da_y/dt| and
|dr/dt| small, the car on a constant-curvature part of the path, |a_y| ≥ 0.1 g): the understeer gradient is the
slope of δ − L r/V (road-wheel steer minus Ackermann) against a_y when the quasi-steady samples span 0.2–0.6 g, and
otherwise the secant through the origin at the steady a_y (a skidpad, one load level). The method is stored with the
run and shown under the gradients; a run with no quasi-steady part (acceleration, a slalom) shows "not available".
For a gradient over the whole linear range use the ramp-steer or constant-radius rig. Runs are stored with the full
resolved setup (`dynamics.runs`), so a comparison lists the setup keys that differ and the KPI deltas, and overlays
the channels against distance. `dynamics.sweep` runs a parameter list in parallel processes.

Events besides the driving ones (shown in the simulation results): `map_failed_points` (warning, t = 0) when a corner
map has grid points that did not solve and were filled from their neighbours (`car.info["map_failed_points"]`);
`map_extrapolation` (warning, once per corner and direction) when the wheel travel passes the last solved map node
contiguous with the design (`maps.solved_range`): beyond it the kinematics are the filled nodes or the end slope
continued past the grid, not the solved corner; `track_warning` (t = 0) for a track note, such as a racing line
held on the middle of a track narrower than the car plus its margins.

Ground clearance (from 0.3.2, docs/clearance.md): a car with clearance points (the open car's, saved or not, or those
of the project the setup names) also logs each point's height above the road (`ground_clearance_<id>`, static height
plus the run's change), the lowest (`ground_clearance_min`) and the absolute ride heights at the floor points
(`ride_height_abs_front`, `ride_height_abs_rear`), has the events `ground_contact` (a point reached the ground: an
error for an aero device, FS Rules 2026 T2.2.2) and `ground_margin` (below the margin), and the summary's
`ground_clearance_line` ("Minimum ground clearance 8.2 mm: Front wing lowest point, left at t = 3.42 s (52 m)"). The
4-post rig has none (its posts are the ground).

## 4. Assumptions and limits (be honest when comparing with Adams)

What the model does not do, all of which MSC Adams Car can:

* **Flexible bodies**: no modal flex bodies (Adams: MNF). Compliance is quasi-static (§5): compliance steer and
  camber from the engine's linear compliant corner, the steering column and rack mounting, and the chassis torsion
  as massless subframe springs. The compliant deflection of the wheel centre itself is not applied (only the wheel's
  angles), and the compliance coefficients are taken at rack 0 (not against steer).
* **Bushings and joints**: linear stiffness only (per link rod ends, inboard bearings or bushes, ball joints,
  brackets, bushes per pickup); no bushing damping, nonlinearity, joint friction or lash (Adams: full nonlinear
  bushings).
* **Tyre**: MF 5.2 or MF 6.1 (pressure terms, no turn slip) with first-order relaxation and a rigid-disc contact
  (the road under it may carry bumps, kerbs and roughness, §5). No FTire or MF-Swift (belt dynamics, enveloping of short obstacles, high-frequency content), no
  wear; the thermal model is a single lumped temperature with generic assumed values, not a fitted thermal tyre. The single-wheel bump and kerb rigs therefore overstate the input of short sharp obstacles.
* **Unsprung bodies**: each unsprung mass is a point at the wheel centre moving on the kinematic path (its
  rotational inertia apart from spin is ignored; the links are massless).
* **Steering**: the driver commands the rack (position control); the steering-wheel torque (§5) is an output, it does
  not drive a steering-wheel inertia. Rack friction acts on the torque, not on the rack motion.
* **Driveline**: no shaft compliance or backlash; a locked differential is a stiff viscous coupling.
* **Electric powertrain**: the battery is OCV(SOC) plus one resistance (no RC polarisation, no cell temperature or
  ageing); motor and inverter thermal are one lumped mass each with a constant coolant temperature; the default
  efficiency map is a generic loss model, not a measured motor; no current-controller dynamics (the torque is set at
  the driver's 200 Hz). Torque vectoring is a proportional yaw-rate controller, traction control a PI on the slip
  ratio: no model-predictive control or slip estimation (the slip is the model's own).
* **Racing line**: minimum curvature, not minimum time (they differ where a straight before a corner is worth more
  than the corner, and in a ring, where minimum time would take the inner circle); the car width is a fixed margin,
  not the swept path of a yawing car.
* **Aero**: maps over front and rear ride height (so pitch) with the centre of pressure (§5); no yaw or roll
  sensitivity, no transient aero.
* **Integrator**: fixed-step first order (Adams uses variable-step stiff integrators); the 1 ms step is verified by
  convergence tests, not adaptive error control.
* **Driver**: curvature feed-forward with preview and a PI speed controller; no driver model of perception delay
  or limit-seeking; the QSS speed target is a quasi-static envelope.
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
`data/tyres/synthetic_generic_fs.tir` and `data/tyres/synthetic_generic_fs_mf61.tir`, invented and clearly labelled
MF 5.2 and MF 6.1 files (own coefficients, not fitted to or copied from any tyre) used by the tests, examples and
screenshots; `suspkin/.gitignore` ignores every other `.tir`; the app and the CLI print a tyre's model, side and peak
friction, never its coefficients. Load your own `.tir` from your disk (setup `tyre.file`, or the app's tyre field).

## 7. Link loads over a run (`dynamics.linkloads`)

Every stored run carries the force in every suspension member and on every chassis pickup at every logged sample
(100 Hz), computed after the run (a 22 s skidpad: about 1.5 s; the first run of a new geometry adds about 7 s to
solve the structure grid, then cached). Double-wishbone corners only (the s09 structure); other topologies say so.

**Loads on the upright.** At each sample `LoadRecorder` takes from the model, in body axes: the tyre force F at the
contact point P and the tyre moments; the outboard drive or brake torque T_out (its stator or caliper reaction on the
upright); the unsprung mass's gravity and inertia m_u (g − a_W) at the wheel centre W, a_W from the model's own
accelerations; the gyroscopic moment −h ȧ of the wheel and hub-motor rotor; and the ARB: its drop-link force from the
bar torque K (θ_L − θ_R) (or, for a bar given only by a motion ratio, the equivalent force along the wheel path). The
upright then carries F_C = F + m_u (g − a_W) at W and M_C = (P − W) × F + M_t − (a·((P − W) × F + M_t)) a − T_out a
− h ȧ about W (the bearing passes no spin moment). These are exactly the loads of the model's bump equation, so the
locked spring member of the s09 structure must come out as the model's spring + damper + stop force: that is checked
at every sample.

**Solve.** At a fixed pose every link load is linear in the upright load (Φ_qᵀ λ = Q). The engine's structure
(`forces.structure`, truss wishbones, pushrod bracket, rocker truss with the drop-link node) is solved once per node
of the corner map's bump × rack grid for nine unit loads (force and moment at W, drop-link force); a sample is the
bilinear blend of its four nodes. Each member's largest tension and compression, and each pickup's largest force,
are located on these channels and solved again exactly with `forces.structure.corner_loads` at the sample's own
pose (placards, transmission angles, joints, CAD frame): the peak table shows the exact values, and the largest
difference from the channels is reported (0.03 % on the skidpad).

**Outputs.**

* channels `link_<member>_<corner>` (N, tension +: wishbone legs front and rear, tie rod or toe link, push or
  pullrod, spring and damper, ARB drop link), `pickup_<point>_<corner>` and `rocker_pivot_<corner>` (|F|, N; the
  vectors are in `loads.npz`);
* the peak table: per member max tension and max compression, per pickup the largest force, each with its time,
  distance along the track, x, y and the load case at that instant ("braking 0.62 g", "right turn 1.60 g", "bump,
  wheel load 3.1 × static");
* the top-N (8) peak instants as FEA load cases in the loads CSV of docs/loads_format.md (`loads_fea.csv`, one case
  per instant with all four corners, `pose_source` dynamic): every instant is the peak of at least one member, ranked
  by how many members peak there, at least 0.1 s apart. These replace guessed 3 g cases with what the car sees;
* rainflow cycle histograms per member (`loads_rainflow.csv`, ASTM E1049-85 counting in `forces.rainflow`, 20 range
  bins per member, half cycles count 0.5, with the mean of the cycles in each bin);
* checks with every run: upright ΣF and ΣM from the recovered joint forces, the spring closure, the exact solves'
  own equilibrium, the channel-to-exact difference.

In the app the Simulation tab's bottom area switches between Channels and Loads: the peak table of a corner (a
click on a peak jumps the replay to that instant), the member channels against time with the replay cursor, the
exports, and "Colour links by force", which draws the replay's links in the kinematics workspace's force ramp
(purple compression, orange tension, symmetric scale) at the replay time. The server routes are in
`server/sim_loads.py`; the CLI is `python -m suspkin dynamics loads RUN_ID`.

**Limits.** The links are massless and the upright is the s09 rigid triangle; the wheel's transverse inertia, joint
friction and compliance are not modelled (as in the dynamics). The load cases are as good as the setup's assumed
values (dampers, aero, tyre). Truss bracket idealisation: see the BRACKET_TRUSS placard (docs/loads_format.md).
