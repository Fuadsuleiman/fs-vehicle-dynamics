# Design run: ULM019 study B: front Ackermann at 10 mm rack, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully
- Hardpoints: data/ulm019_front.yaml corner FL; 5 free coordinates, 12 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 355, Jacobians 168
- Method: slsqp; optimiser message: Optimization terminated successfully
- Objective f = ½‖r‖² = 0.00338683 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 4.22e-09 (test 5.83e-06); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 0.010891 … 287182.549715
- Ramp: tau 0.850: CONVERGED, f = 1.805e-09, 51 evaluations
- Ramp: tau 0.850: CONVERGED, f = 1.805e-09, 1 evaluations (stage bounds raised by 1 step)
- Ramp: tau 0.850: CONVERGED, f = 3.936e-05, 28 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.875: CONVERGED, f = 0.0003226, 30 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.900: CONVERGED, f = 0.0008796, 51 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.925: CONVERGED, f = 0.001712, 58 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.950: CONVERGED, f = 0.00282, 30 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.975: CONVERGED, f = 0.004208, 30 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 1.000: CONVERGED, f = 0.003387, 33 evaluations
- Singular values of the scaled target Jacobian at the start: 617, 110, 22.5, 0.0473, 0.00233 (ratio 3.77e-06)
  - weakly determined direction: TRI.x +0.73, TRO.z +0.45, TRI.z +0.42, TRO.y -0.24, TRO.x -0.17
  - weakly determined direction: TRI.x -0.67, TRO.z +0.47, TRI.z +0.44, TRO.x -0.35, TRO.y -0.14
- Singular values of the scaled target Jacobian at the solution: 536, 97, 19.6, 0.0433, 0.0018 (ratio 3.37e-06)
  - weakly determined direction: TRI.x +0.78, TRO.z +0.41, TRI.z +0.38, TRO.y -0.23, TRO.x -0.12
  - weakly determined direction: TRI.x -0.60, TRO.z +0.50, TRI.z +0.47, TRO.x -0.37, TRO.y -0.15
- WARNING: TRANSMISSION_WARNING: transmission_steer_link_deg @ rack_travel=-30 = 15.06° after the design (warning < 20°, critical < 10° (default); 0° = toggle)

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -57.467 | -9.367 | [-78.10, -18.10] |  |  |
| TRO.y | F11 | 531.000 | 525.299 | -5.701 | [501.00, 561.00] |  |  |
| TRO.z | F11 | 149.300 | 164.581 | +15.281 | [119.30, 179.30] |  |  |
| TRI.x | F10 | -49.700 | -54.743 | -5.043 | [-79.70, -19.70] |  |  |
| TRI.z | F10 | 157.350 | 171.639 | +14.289 | [127.35, 187.35] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| Ackermann at 10 mm rack | rack=+10 | % | 85.1000 | 1 | 85.0803 | 85.0995 | -0.02 | -0.00 | yes |
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.01 | -0.2431 | -0.2432 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.01 | -0.2718 | -0.2718 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.01 | -0.2889 | -0.2889 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.01 | -0.2944 | -0.2944 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.01 | -0.2882 | -0.2881 | 0.00 | 0.00 | yes |
| bump steer held | design | deg | -0.2700 | 0.01 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.01 | -0.2398 | -0.2398 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.01 | -0.1974 | -0.1975 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.01 | -0.1426 | -0.1427 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.01 | -0.0753 | -0.0753 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.01 | 0.0049 | 0.0050 | 0.00 | 0.01 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +32 >= 2 | 84.7307 | 87.6552 |  | 0.0000 | -0.0000 |
| toggle margin @ rack -32 >= 2 | NA | 2.0000 | yes | 0.0001 | -0.0001 |

λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal objective per unit relaxation of that limit (s08).

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | 0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | 0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8232 | 0.0005 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8227 | -0.0077 |
| krc_height_mm @ design | mm | 28.9834 | 28.9823 | -0.0011 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1300 | -0.0000 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | 0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | -0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7098 | 0.0000 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2432 | -0.0001 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7934 | -0.0000 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | -0.0000 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0050 | 0.0001 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6218 | 0.0000 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 85.0995 | 0.0191 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 15.0612 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 88.4703 | 1.2603 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1584 | 0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5586 | 0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | 0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | -0.0000 |
