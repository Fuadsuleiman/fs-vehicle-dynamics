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
| Largest energy error / oscillation energy, h = 1 ms | 1.4 % | < 2 % |
| The same at h = 0.25 ms relative to h = 1 ms | 0.40 | < 0.5 (falls with the step) |
| Horizontal linear momentum drift over 3 s | 3.9e-7 (relative) | < 1e-3 |

The energy error shrinks with the step, so it is the integrator's, not a non-conservative term in the equations. A coil spring that leaves its seat is accounted for in the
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

The error falls faster than linearly with the step; at the default 1 ms the largest difference (2.3 % of the peak
yaw rate, during the 0.1 s transient) is the cost of a fixed-step first-order integrator.

## 7. FS event times (synthetic tyre, generic car, driver at 85 % of the GG-V limit)

| Event | Result | Plausible range |
|---|---|---|
| Acceleration, 75 m | 3.59 s | 3.2–4.5 s |
| Skidpad (mean of the 2nd right and 2nd left lap) | 4.99 s (laps 5.11, 4.94, 5.54, 5.01 s) | 4.5–5.8 s |

The skidpad run touches a cone at each change of circle (reported as track-limit events): the pure-pursuit driver
cannot anticipate the curvature reversal as a person would.

## Speed

`python -m suspkin dynamics bench` (2-core machine shared with other jobs; ±30 %): 0.55 ms per model step at
h = 1 ms (1.8 × real time for the bare model); the acceleration run 1.5 × real time and the skidpad 1.15 × real
time with the driver, traction control and logging.
