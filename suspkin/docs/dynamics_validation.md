# Dynamics verification against analytical references

Every number below comes from `python -m suspkin dynamics validate` (`src/suspkin/dynamics/validation.py`); the
same cases are the pytest file `tests/validation/test_dynamics_validation.py`, which fails if any leaves its
tolerance. Car: the generic FS car (`data/examples/generic_fs_car`, 280 kg, CG 280 mm, 47 % front, 45 N/mm springs,
example ARB geometry), synthetic tyre. These are verification cases (the code solves its equations correctly and
agrees with the textbook models where those apply), not validation against a measured car: that needs your car's
logged data.

**Linear cases.** The comparisons with a linear reference use the linear verification tyre (`suspkin.tyre.linear`:
C_α = 20 000 N/rad per tyre, load-insensitive, no camber thrust, no aligning moment), no aero, no rolling
resistance, an open rear differential (equal left/right torque, so the drive adds no yaw moment) and a 0.01 kg m²
wheel spin inertia (so the gyroscopic roll moment, which the textbook models leave out, is negligible; case 5 checks
it on its own). Everything else is the full model: the engine's corner kinematics, roll steer, jacking, tyre
vertical compliance, unsprung masses. Steady states are held at 15 m/s with a fixed rack for 5 s.

## 1. Understeer gradient vs the bicycle model

Reference: Gillespie eq. 6-15, K = W_f/C_f − W_r/C_r with the static axle loads, plus the roll-steer term
(ε_r − ε_f) dφ/da_y (Gillespie eq. 6-19) with ε from the corner maps (here ≈ 1e-4 rad/rad, negligible).
Measured: the understeer angle δ − L r/V divided by a_y, δ the mean front road-wheel angle from the rack.

| Case | Simulated (deg/g) | Analytical (deg/g) | Error | Tolerance |
|---|---|---|---|---|
| a_y = 0.43 g | −0.2352 | −0.2363 | −0.4 % | ±3 % |
| a_y = 0.86 g | −0.2323 | −0.2363 | −1.7 % | ±3 % |
| front C_α × 0.7 (understeering) | +0.5585 | +0.5560 | +0.4 % | ±3 % |

With a hub-motor torque split that follows each wheel's load (`powertrain.torque_split: load`) the gradient moves
toward oversteer: the outer wheels drive harder, a yaw moment the bicycle model does not have. This is why the
default split is by axle load with equal left and right torque.

## 2. Roll gradient and lateral load-transfer distribution, with and without a front ARB

Reference (`analytic.roll_response`): Milliken RCVD ch. 18 as one linear system: per axle
ΔF T = K_φ φ_s + N a_y (suspension roll stiffness from the wheel rate k MR² − F dMR/dz and the ARB at the wheels
K_bar (dθ_tw/dφ)², non-elastic moment from the kinematic roll-centre heights the engine computes), tyres in series
(½ k_t T²), a rigid body, gravity on the rolled sprung mass. The unsprung masses' own inertia acts through their
wheel-centre swing line, which is what an independent linkage does; the textbook form that puts it fully at the
unsprung CG height is reported beside it.

The ARB: 300 N·m/deg at the bar on the example geometry, converted by the arb package's lever kinematics
(twist per roll 1.20) to 433 N·m/deg at the wheels.

| Case | Simulated | Analytical | Textbook form | Error | Tolerance |
|---|---|---|---|---|---|
| Roll gradient, no ARB | 0.738 deg/g | 0.721 deg/g | 0.675 deg/g | +2.3 % | ±4 % |
| Roll gradient, front ARB 300 N·m/deg | 0.641 deg/g | 0.624 deg/g | 0.589 deg/g | +2.7 % | ±4 % |
| LLTD front, no ARB | 0.4853 | 0.4904 | 0.4910 | −0.005 | ±0.01 |
| LLTD front, front ARB 300 N·m/deg | 0.5395 | 0.5455 | 0.5402 | −0.006 | ±0.01 |
| **LLTD shift from the front ARB** | **+0.0541** | **+0.0550** | | −1.6 % | ±5 % |

The remaining ≈ 2.5 % in roll is of the size of the effects the linear model leaves out (the lateral shift of the
CG and of the contact patches as the car rolls).

**Why the simulated roll gradient is ≈ 9 % above the textbook form** (0.738 against 0.675 deg/g): the textbook form
puts the unsprung masses' lateral inertia force at the unsprung CG height and lets it bypass the springs. In an
independent linkage the unsprung mass swings about its instant centre, so part of its inertia force reaches the
body through the links and the springs: the analytical model with that load path (0.721 deg/g) already accounts
for ≈ 7 of the 9 points. The remaining ≈ 2.3 % is the lateral shift of the sprung CG (its gravity moment grows with
roll) and of the contact patches as the tyres deflect and camber, which neither linear form includes. With a front
ARB the same split holds (0.641 against 0.589 and 0.624).

## 3. Natural frequencies: heave, pitch, wheel hop

Reference: the four-DOF pitch-plane half car (Gillespie §5, Wong ch. 7): sprung heave and pitch, front and rear
unsprung pairs, suspension rates 2 k_w (k_w = k MR² − F dMR/dz from the engine), tyre rates 2 k_t. Simulated: the
full model's vertical DOF linearised at the static pose (central differences of its generalised forces, its own
mass matrix), and an undamped time-domain free response.

| Mode | Full model (Hz) | Half car (Hz) | Error | Tolerance |
|---|---|---|---|---|
| Heave | 3.929 | 3.934 | −0.1 % | ±2 % |
| Pitch | 5.284 | 5.323 | −0.7 % | ±2 % |
| Front wheel hop | 17.38 | 17.50 | −0.7 % | ±2 % |
| Rear wheel hop | 17.12 | 17.21 | −0.5 % | ±2 % |
| Heave, time domain (FFT of the integrated response) | 3.922 | 3.929 (linearised) | −0.2 % | ±2 % |

Roll (7.4 Hz in the full model) is not in the table: the half-car roll formula needs the roll axis, which the
vertical-only linearisation does not fix.

## 4. Energy and momentum with no damping and no tyre slip

Dampers and tyre damping off, tyre horizontal forces off (no slip), no aero; the car at 10 m/s with a vertical
velocity, roll, pitch and yaw rates and four wheel-hop velocities, spinning wheels, for 3 s.

| Check | Result | Tolerance |
|---|---|---|
| Largest energy error / oscillation energy, h = 1 ms, sampled every step | 2.36 % | < 3 % |
| The same at h = 0.25 ms relative to h = 1 ms | 0.25 | < 0.5 (falls with the step) |
| Horizontal linear momentum drift over 3 s | 3.9e-7 (relative) | < 1e-3 |

The energy error falls in proportion to the step (0.25 for a 4× smaller step), so it is the first-order
integrator's bounded oscillation, not a non-conservative term in the equations, and it does not grow over the run.
The earlier 1.4 % came from sampling the energy at the 100 Hz log rate, which missed the largest excursions; it is
now taken at every step and the tolerance (3 %) is set from that. A fixed-step symplectic Euler cannot do better
than O(h); for energy-sensitive studies use a smaller step (`dt=0.25e-3`: ≈ 0.6 %). A coil spring that leaves its seat is accounted for in the
potential energy.

## 5. Gyroscopic roll moment of the spinning wheels

In a steady turn the wheels (J_w = 0.15 kg m²) and the hub-motor rotors (2.7e-4 kg m² at 13:1) carry angular
momentum (J_w + G J_r) Ω; the yaw rate turns it and the tyres must supply Σ (J_w + G J_r) Ω r of extra overturning
moment. Measured as the difference of Σ ΔFz T per g between the run with spinning wheels and the linear case:

| Simulated | Predicted | Error | Tolerance |
|---|---|---|---|
| 24.3 N·m per g | 25.1 N·m per g | −3.0 % | ±10 % |

This is ≈ 3 % of the car's overturning moment: real for a hub-motor FS car and missing from the textbook roll
models, which is why cases 1–3 run with a small spin inertia.

## 6. Step steer and timestep convergence

Full model, MF tyre, 15 m/s, rack step to −4 mm at 0.3 s (rate-limited at 300 mm/s), speed held.

| Check | Result | Tolerance |
|---|---|---|
| Yaw-rate rise time 10–90 % | 0.09 s | 0.03–0.30 s |
| Yaw-rate overshoot | 0.9 % | < 25 % |
| Steady yaw rate vs a slow ramp to the same rack | 29.34 vs 29.38 deg/s (−0.2 %) | ±2 % |
| Largest yaw-rate difference from h = 0.25 ms, h = 2 / 1 / 0.5 ms | 5.4 % / 2.3 % / 0.77 % of the peak | decreasing; 1 ms < 3 % |

The driver and the rack are sampled at every step here (driver rate 1/h), so the comparison is of the integrator
alone; the difference is largest during the 0.1 s transient and under 0.3 % in the steady state.

The error falls faster than linearly with the step; at the default 1 ms the largest difference (2.3 % of the peak
yaw rate, during the 0.1 s transient) is the cost of a fixed-step first-order integrator.

## 7. FS event times (synthetic tyre, generic car, driver at 85 % of the GG-V limit)

| Event | Result | Plausible range |
|---|---|---|
| Acceleration, 75 m | 3.55 s | 3.2–4.5 s |
| Skidpad (mean of the 2nd right and 2nd left lap) | 4.87 s (laps 4.88, 4.89, 4.89, 4.86 s) | 4.5–5.8 s |

The launch rises smoothly to ≈ 1.15 g (torque demand ramped over 0.15 s, traction control capped at 95 % of the
tyre's peak Fx at each wheel's load); the earlier ringing between grip and spin is gone.

## 8. Driver: cones

The driver (feed-forward from the previewed curvature and the car's understeer, a lateral integral reset at each
curvature reversal; docs/dynamics.md §2) must keep the car inside the cones:

| Run | Cones hit | Largest lateral error | Time |
|---|---|---|---|
| Skidpad at 85 % of the limit | 0 | 0.65 m | 4.87 s |
| Skidpad at 95 % of the limit | 0 | 0.81 m | 4.79 s |
| Example autocross (`data/examples/tracks/autocross_example.csv`) at 85 % | 0 | 0.71 m | 16.65 s |

## 9. Run KPIs: sign of a setup change

The understeer gradient, roll gradient and LLTD in a run's summary use only its quasi-steady samples (docs/dynamics.md
§3; the method is shown in the app). Skidpad, front ARB 0 → 300 Nm/deg:

| KPI | Change | Expected |
|---|---|---|
| Understeer gradient (steer minus Ackermann against a_y, steady-state secant) | +0.26 deg/g (0.75 → 1.01) | > 0: more understeer |
| Roll gradient | −0.10 deg/g | < 0 |
| LLTD front | +0.052 | > 0 |

The review found the opposite sign for the understeer gradient: it was a slope fitted over every sample with
0.1 < |a_y| < 0.6 g, transients and the change of circle included, where the steer the driver holds against a_y is
not a steady-state quantity. A skidpad has only one steady a_y, so a slope through it is undefined; the secant
through the origin is used instead.

## 10. Anti-dive: the model against the engine

Outboard brakes, 0.35 pedal from 20 m/s, no aero. The front anti-dive is the share of the front load transfer that
the linkage carries as jacking force instead of through the springs. Reference: the engine's
`anti_braking_full_share_pct` at design × the front share of the brake force.

| Check | Model | Engine | Tolerance |
|---|---|---|---|
| Front anti-dive at level attitude (horizontal and outboard-reaction jacking) | 15.54 % | 15.43 % | ±1 point |

The review measured 19.5–21 % from the spring travel in the time run. Root cause: the jacking terms match (above);
the difference is that the braking body pitches nose-down by ≈ 0.6°, which tilts the body's z axis so the ground's
horizontal braking force has a component along it (≈ 12 N per front wheel, ≈ 3.7 points), and the review's
travel-based estimate used the wheel rate k MR² without the −F dMR/dz term. Both are physical behaviours of a car
that pitches, not modelling errors; with the pitch included the model reads 19.2 %. The QSS now includes the
outboard brake and hub-motor torque reaction at the upright, so the GG-V envelope sees the same anti forces.

## 11. Electric powertrain: straight-line acceleration against the envelope

The generic car (four hub motors, 21 N·m peak at 13:1, the 80 kW limit) on a linear tyre stiff vertically
(C_z = 1000 N/mm, so the rolling radius stays R0) with a constant slip stiffness (C_κ = 200 000 N), traction control
off, full throttle from rest on the FS acceleration track, aero on. Reference (`validation_pt.envelope_accel`): an
independent RK4 integration of (M + Σ J_eff / R²) dv/dt = F(v) − ½ ρ CdA v², F the peak-torque envelope until the
terminal power reaches the limit (0.4 % below 80 kW), then the force at that power (every motor at the same torque,
the motor map, gear and inverter efficiencies at the operating point, the voltage-scaled motor power), the wheels
turning faster than v / R by the slip F / (4 C_κ).

| Check | Simulated | Integration | Error | Tolerance |
|---|---|---|---|---|
| 75 m time | 3.328 s | 3.330 s | −0.05 % | ±0.5 % |
| Speed at 75 m | 34.70 m/s | 34.67 m/s | +0.08 % | ±0.5 % |
| Largest power at the accumulator output | 79.82 kW | 80 kW (rule) | −0.2 % | ±0.5 % |

## 12. Energy balance

The generic car (MF tyre, traction control on) accelerates at full throttle from rest for 3 s and brakes at 35 % pedal
for 1.5 s (to 10 m/s, no wheel sticks), regen on. Every term is integrated independently: the battery's chemical
energy ∫ OCV I dt and its I²R, inverter, motor and gear losses from the powertrain's own account; the model's
mechanical energy (kinetic, gravity, springs, stops, ARB, tyre) from `Model.energy` at the start and the end; every
dissipation from the power of its own generalised force (the full Q minus Q with that force switched off, times the
step's midpoint speeds): tyre forces and moments, aero, dampers, tyre damping, friction brakes.

| Term | kJ |
|---|---|
| Battery, chemical | 163.66 |
| Electrical and gear losses (battery, inverter, motor, gear) | 31.62 |
| Mechanical energy change | 14.72 |
| Dissipated (tyres 9.9, aero 29.4, friction brakes 77.9, dampers and tyre damping 0.02) | 117.31 |
| **Losses + mechanical change + dissipated** | **163.66 (−2e-6 relative; tolerance ±0.5 %)** |
| Regen at the terminals (during the stop) | 22.62 |
| Wheel work: the powertrain's account / the model's drive-torque power | 132.04 / 132.04 (< 1e-9) |

The regen is small against the friction brakes because the pack starts at 95 % SOC: the maximum cell voltage limits
the charge current to 28 A.

## 13. Torque vectoring: yaw moment and understeer gradient

The understeering linear verification car (front C_α × 0.7, case 1) with four hub motors, steady turn at 15 m/s with
a fixed rack, reference understeer K_ref = 0. Reference: the bicycle model with the controller's yaw moment
M = K_tv (r_ref − r), r_ref = V δ / L: the understeer angle u satisfies u = K_0 a_y − M (C_f + C_r) / (L C_f C_r)
and r_ref − r = V u / L, so K = K_0 / (1 + K_tv V (C_f + C_r) / (L² C_f C_r)), K_0 from case 1.

| Gain (N·m s/rad) | K simulated (deg/g) | K predicted | Error | Yaw moment from the tyres' Fx / commanded (N·m) |
|---|---|---|---|---|
| 0 (off) | 0.5561 | 0.5560 | +0.03 % | 0 / 0 |
| 1000 | 0.4033 | 0.4032 | +0.03 % | 37.6 / 37.5 |
| 3000 | 0.2602 | 0.2601 | +0.03 % | 75.2 / 75.1 |

The yaw moment has the sign of r_ref − r (it adds yaw to an understeering car) and the gradient falls toward the
reference with the gain. Tolerance ±2 % on K and on the moment.

## 14. Racing line on a ring

A closed ring of centreline radius 15 m, 4 m wide; car half width 0.695 m, margin 0.3 m. Minimum ∫κ² ds puts the line
on the outer limit, R + w/2 − 0.995 = 16.005 m.

| Check | Result | Reference | Tolerance |
|---|---|---|---|
| Line radius (mean) | 16.0050 m | 16.005 m | ±0.2 % |
| Radius spread (max − min) | 0.13 mm | 0 (a circle) | < 20 mm |
| QSS speed on the line | 17.782 m/s | sqrt(a_y,max(v) R) = 17.778 m/s (a_y,max 2.01 g) | ±1 % |

## 15. Racing line through a 90° corner

Straight 40 m, a 90° left corner of 10 m centreline radius, straight 40 m, 8 m wide, QSS at the full limit:

| Check | Optimised line | Centreline |
|---|---|---|
| QSS time between the gates | 4.61 s | 5.21 s (−11.5 %) |
| Tightest radius | 14.5 m | 9.9 m |

## 16. Simulated lap against the QSS prediction

The endurance example (`data/examples/tracks/endurance_example.csv`, invented, 360 m, 4 m wide), two laps from a
flying start, the driver at 85 % of the limit; the second (flying) lap against the QSS time of the periodic profile
the driver targets.

| Line | Simulated lap 2 | QSS prediction (85 %) | Difference | QSS at the full limit | Cones |
|---|---|---|---|---|---|
| Centreline | 20.22 s | 19.79 s | +2.2 % | 18.07 s | 0 |
| Optimised | 18.86 s | 18.23 s | +3.5 % | 16.62 s | 0 |

Tolerance ±5 %. The simulated lap is slower than the profile because the driver's speed controller lags the target out
of the corners (it trails by about 2 km/h while accelerating) and the transient tyre forces do not reach the
quasi-static peak at once. The optimised line is 1.36 s (6.7 %) faster than the centreline in the simulation and 1.56
s in QSS.

## Speed

`python -m suspkin dynamics bench` (2-core machine shared with other jobs; ±30 %): 0.55 ms per model step at
h = 1 ms (1.8 × real time for the bare model). Through the server, each run in its own process (skidpad, 22.5 s
simulated, driver, traction control and logging, 0.74 ms per step): one run 1.35 × real time; two runs at once
1.37 × and 1.32 × each.

With the electric powertrain (§11-16): skidpad 1.31× and one endurance lap on the optimised line 1.29× real time on
the process's CPU time (`perf.realtime_factor_cpu`, best of three, on a shared 2-core machine); the code before the
powertrain measured the same way: 1.30×.
