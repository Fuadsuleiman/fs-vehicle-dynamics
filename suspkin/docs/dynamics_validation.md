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

## 11. Link loads over a run against the quasi-static solver

`dynamics.validation_ext.loads_skidpad_case`: the generic car on the skidpad with a front ARB of 300 Nm/deg (so the
drop link is in the structure), MF 5.2 synthetic tyre. At a steady-state instant (middle of the longest quasi-steady
stretch of the second right lap) each corner's whole upright load (tyre force and moments, unsprung gravity and
inertia, gyroscopic moment, torque reaction) is given to the engine's quasi-static solver
`forces.structure.corner_loads` as one force at the wheel centre and one moment, at the pose solved from scratch, with
the drop link from both sides' exact lever angles; this is written independently of the link-load module's own exact
path. Compared: every two-force member and every pickup above 2 % of the corner's largest member load.

| Check | Result | Tolerance |
|---|---|---|
| Largest difference, t = 7.18 s, a_y = −1.51 g (64 member and pickup loads; worst FR rocker bearing 1) | 0.018 % | < 0.1 % |
| Upright ΣF / applied load, every sample (2 270 samples × 4 corners) | 3.1e-15 | < 1e-6 |
| Upright ΣM / (applied load × loaded radius), every sample | 9.2e-6 | < 1e-4 |
| Spring member force against the model's spring + damper + stop force, every sample | 1.5e-4 | < 2e-3 |
| Interpolated channels against the exact solves at the 75 peak instants | 3.1e-4 | < 2e-3 |
| Exact solves' own body equilibrium (s12 check) | 4.8e-14 | < 1e-9 |

The equilibrium is taken from the recovered joint forces (ball joints, tie rod) on the upright, not from the
multiplier equations. The spring closure is the strong check: the structure's locked spring force equals the force
the model's suspension elements produce only if the upright loads above are the model's own (the inertia, the
gyroscopic moment, the torque reactions and the contact point at the deflected radius). The remaining 1e-4 is the
corner-map and structure-grid interpolation at 2.5 mm.

## 12. MF 6.1 reduces to MF 5.2

`mf61_reduction_case`: the synthetic MF 5.2 file read as MF 6.1 (FITTYP 61), so every 6.1-only coefficient is at its
neutral value (zero, PKY4 = 2, QSY7 = 1) and the pressure at NOMPRES; 400 random points, Fz 150 to 3000 N, κ ±0.4, α ±0.3 rad,
γ ±0.1 rad, Vx 0.5 to 35 m/s; Fx, Fy, Mz, Mx, My from both the numpy and the scalar time-loop evaluations.

| Case | Largest difference | Tolerance |
|---|---|---|
| Zero camber, the synthetic 5.2 coefficients | 0.0 N | < 1e-9 |
| Camber ±0.1 rad, the same file with PHY3 = PVY3 = 0 | 9.1e-13 N | < 1e-9 |

At non-zero camber MF 6.1 replaces 5.2's camber shift PHY3 and the camber force of PVY3/PVY4 at small slip by the
camber stiffness PKY6/PKY7 (S_Hy = (K_yγ0 γ − S_Vyγ)/K_yα), drops QBZ4 and takes QDZ3 on |γ|: the two are the same
model when those 5.2 terms are zero, which the second row checks. The rolling-resistance moment of MF 6.1 (Pacejka
2012 eq. 4.E70) leads with Fz0 and carries the load law (Fz/Fz0)^QSY7, where MF 5.2 leads with Fz: the two are equal
only for QSY7 = 1 (the neutral value a 6.1 file without QSY7 gets, and the value of the synthetic 6.1 file). Real 6.1
fits have QSY7 of about 0.85 to 1; `tests/unit/test_integration_review.py` checks the load law for QSY7 = 0, 0.85, 1.

## 13. MF 6.1 pressure sensitivity

`mf61_pressure_case`: the synthetic MF 6.1 tyre at 60, 83 (nominal) and 110 kPa, three loads and three slip and
camber combinations, against `mf61_pressure_reference`, an independent transcription of the pure-slip equations with
pressure (Pacejka 2012 eqs 4.E9 to 4.E30), written apart from `tyre.mf61`.

| Check | Result | Tolerance |
|---|---|---|
| Fx0, Fy0, K_xκ, K_yα, 27 points per pressure | 5.0e-13 relative | < 1e-10 |
| 60 kPa: cornering stiffness at FNOMIN, peak μy | 23 841 N/rad, 1.740 | information |
| 83 kPa | 24 997 N/rad, 1.650 | information |
| 110 kPa | 25 552 N/rad, 1.564 | information |

Higher pressure: more cornering stiffness (PPY1, PPY2 > 0), less friction (PPY3 < 0), stiffer vertically (PFZ1),
as the invented coefficients intend.

### 13a. MF 6.1 combined slip and moments against an independent transcription

`mf61_combined_case`: the full 6.1 steady state (combined slip 4.E50 to 4.E68, M_x 4.E69, M_y 4.E70, the combined
aligning moment 4.E71 to 4.E78, with the pure-slip shifts S_Hx, S_Vx, S_Hy, S_Vy and λ′μ) against `mf61_reference`,
written apart from `tyre.mf61`. The coefficients are the synthetic 6.1 file with the terms it leaves at zero set
(`MF61_PERTURB`: PHX1/2, PVX1/2, PHY1/2, PVY1/2, PVY4, QSX1 to QSX11, PPMX1, QSY2 to QSY6, QSY7 = 0.85, RVY1/5/6,
QHZ1/3, SSZ1/2), 40 random points (Fz 300 to 2500 N, κ and α ±0.25, γ ±0.06 rad, Vx 3 to 30 m/s) at 60, 83 and
110 kPa and λμ 1 and 0.8, numpy and per-step scalar paths.

| Output | Largest relative difference | Tolerance |
|---|---|---|
| Fx | 7.5e-13 | < 1e-9 |
| Fy | 1.1e-12 | < 1e-9 |
| Mz | 1.9e-12 | < 1e-9 |
| Mx | 1.3e-12 | < 1e-9 |
| My | 3.1e-14 | < 1e-9 |

## 14. Tyre thermal model: analytical steady state

`thermal_case`: one tyre, constant slip power P = 1500 W at V = 15 m/s (h = 4 + 1.2 × 15 = 22 W/K, C = 3000 J/K,
η = 0.6, T_amb = 25 °C), through the model's own update.

| Check | Result | Analytical | Tolerance |
|---|---|---|---|
| Temperature after 40 time constants, 1 s steps | 65.9091 °C | T_ss = 25 + 0.6 × 1500 / 22 = 65.9091 °C | 1e-9 relative |
| Largest difference from T_ss + (T0 − T_ss) e^(−h t / C) over 5 τ (τ = 136 s), 1 ms steps | 5.1e-11 °C | | < 1e-9 °C |

Those two rows check the update against the closed form it implements. Independent of it:

* `thermal_ode_case`: P(t) = 1500 + 800 sin(0.05 t) W, V(t) = 15 + 5 sin(0.03 t) m/s over 300 s against an RK4
  integration of C dT/dt = η P − (h0 + h1 V)(T − T_amb) written out from the parameters (10 ms steps): largest
  difference 5.3e-8 °C (tolerance 1e-3 °C).
* `thermal_heating_case`: the baseline car with the thermal model on, 12 m/s with a steer and a drive torque, open
  loop for 3 s. The power each tyre is heated with against |F_x V_sx| + |F_y V_cy| of the model's tyre forces on the
  kinematic sliding speeds of the contact points (the relaxed-slip form equals it in a steady state): largest
  relative difference 0.14 % (tolerance 1 %; 1946, 465, 1342, 552 W). At the first step the lateral forces against
  the tyre evaluated with LMUX, LMUY × the initial grip scale 0.883 (right tyres mirrored): 0.0 N.

## 15. Rainflow counting

`rainflow_case`: the worked example of ASTM E1049-85 (Fig. 6, history −2, 1, −3, 5, −1, 3, −4, 4, −2) gives the
standard's counts exactly: range 3: 0.5, range 4: 1.5, range 6: 0.5, range 8: 1.0, range 9: 0.5 cycles, and no other
range.
## 16. Electric powertrain: straight-line acceleration against the envelope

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

## 17. Energy balance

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

Every loss above is a difference along the same chain, so the closure holds whatever the efficiencies are (η in place
of 1/η closes as well). `ev_power_point_case` checks the chain itself at fixed operating points: the terminal power it
books against T ω / (η_g η_m η_inv) driving and T ω η_g η_m η_inv in regen, η_m from the motor map at the motor
torque and speed.

| Operating point (per wheel) | Chain | Hand | Tolerance |
|---|---|---|---|
| +60 N·m at 80 rad/s, drive | 21.195 kW | 21.195 kW (−2e-16 relative) | 1e-9 |
| −45 N·m at 120 rad/s, regen | −19.281 kW | −19.281 kW (−2e-16 relative) | 1e-9 |

## 18. Torque vectoring: yaw moment and understeer gradient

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

## 19. Racing line on a ring

A closed ring of centreline radius 15 m, 4 m wide; car half width 0.695 m, margin 0.3 m. Minimum ∫κ² ds puts the line
on the outer limit, R + w/2 − 0.995 = 16.005 m.

| Check | Result | Reference | Tolerance |
|---|---|---|---|
| Line radius (mean) | 16.0050 m | 16.005 m | ±0.2 % |
| Radius spread (max − min) | 0.13 mm | 0 (a circle) | < 20 mm |
| QSS speed on the line | 17.782 m/s | sqrt(a_y,max(v) R) = 17.778 m/s (a_y,max 2.01 g) | ±1 % |

## 20. Racing line through a 90° corner

Straight 40 m, a 90° left corner of 10 m centreline radius, straight 40 m, 8 m wide, QSS at the full limit:

| Check | Optimised line | Centreline |
|---|---|---|
| QSS time between the gates | 4.61 s | 5.21 s (−11.5 %) |
| Tightest radius | 14.5 m | 9.9 m |

## 21. Simulated lap against the QSS prediction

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

With the tyre thermal model on, the envelope the driver targets and the QSS times use the tyre grip at the start of
the run (LMUX, LMUY × the grip scale at `initial_C`, 0.883 for the default curve at 25 °C; summary
`qss_tyre_grip_scale`). Skidpad with the thermal model on: QSS 5.145 s, simulated 5.140 s (−0.1 %), no track-limit
event (before, the warm-tyre envelope gave a QSS of 4.832 s and the driver overdrove the cold tyres: 5.017 s with a
track-limit event).

## 22. Compliance steer and camber against the engine's compliance study

`validation_vehicle.compliance_case`. The generic car with compliance on (defaults: rod ends 30 000, inboard bearings
40 000, ball joints 50 000, brackets 10 000 N/mm; steering column 15 N·m/deg and rack mounting 8000 N/mm, 2749 N/mm
in series at the rack through the 90 mm/rev C-factor). A static K&C load in the vehicle model: the car level at its
static heights, 1 kN inboard added to one tyre's lateral force, the compliance state updated from the loads exactly
as a time step does, the wheel's toe and camber change read from its spin axis. Reference: the engine's
`compliance.study.axle_compliance` with the same elements, the rack support at the model's steering stiffness and
the model's loaded radius (233.4 mm).

| Corner | Quantity | Model (deg/kN) | Engine study (deg/kN) | Error | Tolerance |
|---|---|---|---|---|---|
| FL, FR | compliance steer (rack mounting and column in series) | 0.04447 | 0.04472 | −0.56 % | ±1 % |
| FL, FR | compliance camber | 0.06390 | 0.06377 | +0.20 % | ±1 % |
| RL | compliance steer | 0.083866 | 0.083866 | −2e-7 | ±1 % |
| RL | compliance camber | 0.060287 | 0.060287 | 3e-8 | ±1 % |

The rear (no rack) agrees to the solver's precision. At the front the corner part agrees as well and the 0.56 %
is the rack: in the engine's K&C structure the spring is an element beside the wheel-centre hold, so a little of
the load goes through it (rack force 185.30 N against the model's 185.94 N per kN; with a 0.001 N/mm spring the
engine gives 186.25 N, and its own virtual-work rack force at the same pose is 186.25 N). The model's rack force
(the generalised force along the rack with the bumps held, §5 of dynamics.md) is the vehicle's: on the car the
spring is not held. Two conventions had to match for this: the load must be applied at the same contact point (the
model's deflected tyre, not the hardpoint file's loaded radius: 3.9 mm lower, 3 % on the rack force) and on a level
body (the static car pitches 0.03°, which moves the contact point 0.12 mm behind the wheel centre, 1 % on the rack
force through the 13.7 rad/m steer rate).

## 23. Chassis torsion: load transfer against two springs in series

`validation_vehicle.twist_case`. Linear verification car (as case 2), compliance on with only the chassis torsion. The
reference is case 2's linear roll model with each axle's suspension roll stiffness in series with its chassis
segment, K_φ K_seg/(K_φ + K_seg), K_seg = K_c L/a at the front and K_c L/b at the rear (`analytic.roll_response`
with `k_segments`). The model is solved quasi-statically: d'Alembert a_y = 0.5 g, the axle lateral forces from the
yaw balance, no steer (so the motion ratio is the straight-ahead one), the subframe twist iterated to equilibrium.

| Case | Model LLTD front | Closed form | Difference | Tolerance |
|---|---|---|---|---|
| ARB 0, chassis rigid | 0.49053 | 0.49045 | +0.0001 | ±0.002 |
| ARB 0, chassis 1000 N·m/deg | 0.48344 | 0.48330 | +0.0001 | ±0.002 |
| ARB 0, chassis 300 N·m/deg | 0.47401 | 0.47380 | +0.0002 | ±0.002 |
| ARB 300, chassis rigid | 0.54530 | 0.54547 | −0.0002 | ±0.002 |
| ARB 300, chassis 1000 N·m/deg | 0.52623 | 0.52629 | −0.0001 | ±0.002 |
| ARB 300, chassis 300 N·m/deg | 0.50227 | 0.50220 | +0.0001 | ±0.002 |
| **Shift from the 300 N·m/deg chassis, ARB 0** | **−0.01652** | **−0.01665** | −0.8 % | ±3 % |
| **Shift from the 300 N·m/deg chassis, ARB 300** | **−0.04304** | **−0.04326** | −0.5 % | ±3 % |
| Time-domain steady turn (15 m/s, rack −3 mm), chassis 300 | 0.47087 | 0.47380 | −0.003 | ±0.01 (as case 2) |

A soft chassis moves the load transfer toward the rear (this car's sprung CG is behind mid-wheelbase, so the front
segment is the longer, softer one), and it takes away much of a front ARB's effect: 300 N·m/deg of chassis halves the
ARB's +0.055 shift. The time-domain number carries case 2's −0.005 offset from the steered motion ratio.

## 24. Steering-wheel torque against a hand calculation from scrub and trail

`validation_vehicle.steering_case`. Linear verification car, quasi-static states (prescribed tyre forces, no aligning
moment, d'Alembert loads). Hand: per front corner, the trail t and the scrub radius r_s at the contact point from
the engine's kingpin axis (LBJ–UBJ at that corner's bump), M_kp = k_z (−t F_y − r_s F_x − F_z (r_s tan caster +
t tan KPI)) plus the unsprung weight's moment about the axis, the rack force through the tie rod's statics
k̂·((TRO − L) × d̂), and T_sw = Σ F_rack C/2π. Model: the generalised rack force (§5 of dynamics.md).

| Case | Model | Hand | Error | Tolerance |
|---|---|---|---|---|
| 0.5 g cornering, steering-wheel torque (trail 14.0 mm, scrub 15.1 mm) | 1.6828 N·m | 1.6821 N·m | +0.04 % | ±1 % |
| 0.5 g cornering, rack force | 117.48 N | 117.43 N | +0.04 % | ±1 % |
| Braking 700 N left, 300 N right front, outboard brakes | −1.2051 N·m | −1.2056 N·m | −0.04 % | ±1 % |

The agreement shows that with the spring length held the upright of this double wishbone turns about LBJ–UBJ, so
the model's general form (spring and weight terms included) reduces to the kingpin statics. In a left turn the
driver holds a left torque (positive), as the trail's self-centring requires.

## 25. 4-post rig against the 2-DOF quarter car

`validation_vehicle.quarter_car_case`. The generic car on the rig, posts in heave, 1 mm sine dwells, floating pads,
linear dampers (1500 N·s/m), no aero, the pitch inertia set to I_yy = m_s a b (dynamic index 1, so the sprung mass
acts as two independent masses over the axles). Reference: the 2-DOF quarter car with m_s = the front share over two
(51.8 kg), m_u 14 kg, the wheel rate from case 2 (55.17 N/mm incl. the spring-force term), c × MR², tyre 105 N/mm
with its damping. Response: body over the front-left wheel per post displacement, a least-squares fit over the last
whole cycles of each dwell.

| f (Hz) | Model (mm/mm) | Quarter car | Error | Phase model / quarter car |
|---|---|---|---|---|
| 1 | 1.0640 | 1.0639 | 0.00 % | −0.1° / −0.4° |
| 2 | 1.2844 | 1.2846 | −0.02 % | −3.1° / −3.8° |
| 3 | 1.7685 | 1.7695 | −0.06 % | −13.5° / −14.7° |
| 4.5 | 2.7567 | 2.7287 | +1.03 % | −66.4° / −68.2° |
| 6 | 1.5929 | 1.5806 | +0.78 % | −119.1° / −120.8° |
| 10 | 0.5031 | 0.5044 | −0.25 % | −154.4° / −157.6° |
| 14 | 0.2557 | 0.2554 | +0.14 % | −173.4° / −178.5° |
| 17 | 0.1674 | 0.1655 | +1.15 % | 175.2° / 168.8° |
| Tyre-load variation 4.5 / 10 / 17 Hz (N/mm) | 133.0 / 117.2 / 125.3 | 131.6 / 118.4 / 127.2 | +1.1 / −1.0 / −1.5 % | |

Tolerance ±2.5 % on every magnitude. What the quarter car leaves out: the unsprung mass moves on its kinematic path
(track change, camber), the motion ratio changes over the stroke, and the disc contact turns with the camber; near
the body resonance and the wheel hop these add about 1 %. The sweep's H1 estimate (the rig's default output) is
within 2 % of these below 4 Hz and 4 % at the resonance, where a 30 s sweep passes faster than the response
settles: use a longer sweep or the sine dwells for a sharper peak.

## 26. Random road PSD against its ISO 8608 class

`validation_vehicle.road_psd_case`. A 2000 m profile per class (seeded), Welch PSD (100 m Hann segments), least squares
of log G_d over 0.05 to 2 cycles/m.

| Class | G_d(n0), waviness 2 fixed (m³) | Nominal | Error | Fitted waviness |
|---|---|---|---|---|
| A | 1.596e-5 | 1.6e-5 | −0.25 % | 2.003 |
| C | 2.560e-4 | 2.56e-4 | −0.01 % | 2.007 |
| D | 1.0226e-3 | 1.024e-3 | −0.14 % | 2.000 |
| C on a track, read along the left wheel track (1100 m) | 2.479e-4 | 2.56e-4 | −3.2 % | |

Tolerances ±10 % on G_d (a class spans a factor of 4) and ±0.05 on the waviness. Every fit lands in its own class.

## 27. Aero map: the constant map is the constant model

`validation_vehicle.aero_case`. Step steer at 20 m/s for 3 s with the baseline aero (ClA 3.0, CdA 1.2, 45 % front) and
with a 3 × 3 map holding those constants: every logged channel identical, largest difference **0.0** (exact; the
interpolation adds increments to the node value, so a constant table returns it unchanged). A map linear in both ride
heights on an 8 mm sine road: the ClA applied at every sample against the table at the logged live ride heights,
largest relative difference 3e-16 while the ClA varies by 0.31 m².

Both checks read the map through the model's own ride heights, so a wrong ride-height sign or a swapped axis would
appear on both sides. `aero_hand_case` checks the loads against a hand calculation: a bilinear map (ClA 3.0 + 0.02
(h_f − 30) − 0.008 (h_r − 40) + 0.0004 (h_f − 30)(h_r − 40), balance 0.40 + 0.002 (h_f − 30), CdA 1.2 + 0.003
(h_r − 40), design heights 30 and 40 mm), the body heaved by +7.3, −6.1, +2.5, −3.0 mm and pitched by 0, 0, +0.4,
−0.5° at 20 m/s, the ride heights from the rigid-body geometry of the axle-line points: front and rear downforce and
drag against ½ρV² ClA(h_f, h_r) split by the balance and ½ρV² CdA, largest relative difference 2.7e-16 (tolerance
1e-9). Swapping the table axes or the ride-height sign fails it.

## Speed

With the vehicle-model extensions (dynamics.md §5, measured with two other builds sharing the 2-core machine): the
skidpad as the server runs it, rigid 1.33 to 1.37 × real time, compliance on 1.23 to 1.27 × real time; the 4-post
rig (200 Hz logging) about 1.0 × real time. On the merged code (link loads, MF 6.1, thermal, electric powertrain and the
vehicle-model extensions; 2026-11-12, three skidpad runs each, the machine shared with other jobs): rigid 1.29, 1.29
and 1.34 × real time (1.30 to 1.35 on CPU time), compliance on 1.16, 1.19 and 1.20 × (1.17 to 1.21 on CPU time).

`python -m suspkin dynamics bench` (2-core machine shared with other jobs; ±30 %): 0.55 ms per model step at
h = 1 ms (1.8 × real time for the bare model). Through the server, each run in its own process (skidpad, 22.5 s
simulated, driver, traction control and logging, 0.74 ms per step): one run 1.35 × real time; two runs at once
1.37 × and 1.32 × each.

With the link-load recorder and the MF 6.1 / thermal hooks (2026-11-12, measured back to back with the previous
commit on the same machine while other jobs shared its 2 cores): skidpad 1.31 × and 1.33 × real time against 1.23 ×
and 1.40 × before, the same within the noise. The link loads are computed after the run (≈ 1.5 s for the 22 s
skidpad, cached structure grid).
With the electric powertrain (§16-21): skidpad 1.31× and one endurance lap on the optimised line 1.29× real time on
the process's CPU time (`perf.realtime_factor_cpu`, best of three, on a shared 2-core machine); the code before the
powertrain measured the same way: 1.30×.
After the fixes of the integration review (2026-11-12, back to back with the previous commit, shared 2-core machine):
the bare model step 583 to 764 µs against 593 to 688 µs before; skidpad (as `simulate` runs it, logging included)
rigid 1.14 × real time (1.16 on CPU time) against 1.11 × before, compliance on 1.04 × (1.05) against 1.11 × before,
the same within the machine's noise; every channel of the rigid and compliant skidpad and acceleration runs is
identical to before.
