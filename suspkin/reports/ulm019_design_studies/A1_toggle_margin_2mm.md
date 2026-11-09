# Design run: ULM019 study A: front tie rod toggle at least 2 mm of rack beyond the +-30 mm rack stop, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully; Gauss-Newton SQP polish on the active set
- Hardpoints: data/ulm019_front.yaml corner FL; 6 free coordinates, 11 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 368, Jacobians 187
- Method: slsqp; optimiser message: Optimization terminated successfully; Gauss-Newton SQP polish on the active set
- Objective f = ½‖r‖² = 0.00216712 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 7.8e-09 (test 1.48e-05); max violation 4.19e-11
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 0.009992 … 311723.735753
- Ramp: tau 0.850: CONVERGED, f = 7.616e-24, 1 evaluations
- Ramp: tau 0.850: CONVERGED, f = 7.616e-24, 1 evaluations (stage bounds raised by 1 step)
- Ramp: tau 0.850: CONVERGED, f = 2.6e-05, 48 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.875: CONVERGED, f = 0.0002122, 41 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.900: CONVERGED, f = 0.0005683, 36 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.925: CONVERGED, f = 0.001084, 29 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.950: CONVERGED, f = 0.001748, 75 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.975: CONVERGED, f = 0.002553, 28 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 1.000: CONVERGED, f = 0.002167, 46 evaluations
- Singular values of the scaled target Jacobian at the start: 618, 25.7, 0.358, 0.00526, 2.44e-05, 6.96e-07 (ratio 1.13e-09)
  - weakly determined direction: TRO.y -0.84, TRO.x +0.53, TRO.z +0.08, TRI.y +0.05
  - weakly determined direction: TRI.y -0.66, TRO.z -0.56, TRI.z -0.50, TRO.y -0.09, TRI.x -0.05
- Singular values of the scaled target Jacobian at the solution: 558, 23.4, 0.315, 0.00485, 2.31e-05, 5.46e-07 (ratio 9.78e-10)
  - weakly determined direction: TRO.y -0.85, TRO.x +0.52, TRO.z +0.08
  - weakly determined direction: TRI.y -0.66, TRO.z -0.55, TRI.z -0.49, TRO.y -0.09, TRI.x -0.06
- WARNING: rank deficiency at the start: the targets do not see the direction TRI.x -0.96, TRI.y +0.20, TRO.x +0.10, TRO.y +0.10, TRI.z -0.09, TRO.z -0.09; regularised towards the baseline with rho = 0.01
- WARNING: rank deficiency at the start: the targets do not see the direction TRI.y -0.54, TRO.x -0.53, TRO.z +0.36, TRI.z +0.36, TRO.y -0.31, TRI.x -0.26; regularised towards the baseline with rho = 0.01
- WARNING: TRANSMISSION_WARNING: transmission_steer_link_deg @ rack_travel=-30 = 15.60° after the design (warning < 20°, critical < 10° (default); 0° = toggle)

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRI.x | F10 | -49.700 | -47.737 | +1.963 | [-64.70, -34.70] |  |  |
| TRI.y | F10 | 155.400 | 151.961 | -3.439 | [140.40, 170.40] |  |  |
| TRI.z | F10 | 157.350 | 160.521 | +3.171 | [142.35, 172.35] |  |  |
| TRO.x | F11 | -48.100 | -52.864 | -4.764 | [-63.10, -33.10] |  |  |
| TRO.y | F11 | 531.000 | 530.421 | -0.579 | [516.00, 546.00] |  |  |
| TRO.z | F11 | 149.300 | 152.488 | +3.188 | [134.30, 164.30] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.005 | -0.2431 | -0.2430 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.005 | -0.2718 | -0.2718 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.005 | -0.2889 | -0.2890 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.005 | -0.2944 | -0.2945 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.005 | -0.2882 | -0.2882 | 0.00 | -0.01 | yes |
| bump steer held | design | deg | -0.2700 | 0.005 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.005 | -0.2398 | -0.2398 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.005 | -0.1974 | -0.1973 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.005 | -0.1426 | -0.1426 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.005 | -0.0753 | -0.0752 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.005 | 0.0049 | 0.0048 | 0.00 | -0.02 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +32 >= 2 | 84.7307 | 84.6276 |  | 0.0000 | -0.0000 |
| toggle margin @ rack -32 >= 2 | NA | 2.0000 | yes | 0.0000 | -0.0000 |

λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal objective per unit relaxation of that limit (s08).

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | 0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8242 | -0.0005 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8397 | 0.0094 |
| krc_height_mm @ design | mm | 28.9834 | 28.9848 | 0.0014 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1300 | -0.0000 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7098 | -0.0000 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2430 | 0.0001 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7934 | 0.0000 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | 0.0000 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0048 | -0.0001 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6218 | -0.0000 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 76.4624 | -8.6180 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 15.5992 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 86.9494 | -0.2605 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1583 | -0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5586 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | 0.0000 |
