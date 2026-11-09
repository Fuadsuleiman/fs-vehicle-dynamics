# Design run: ULM019 study A: front tie rod toggle at least 2 mm of rack beyond the +-30 mm rack stop, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully
- Hardpoints: data/ulm019_front.yaml corner FL; 6 free coordinates, 11 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 378, Jacobians 237
- Method: slsqp; optimiser message: Optimization terminated successfully
- Objective f = ½‖r‖² = 0.00602066 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 6.82e-06 (test 2.38e-05); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 0.009972 … 275040.568385
- Ramp: tau 0.750: CONVERGED, f = 7.616e-24, 1 evaluations
- Ramp: tau 0.775: CONVERGED, f = 2.201e-24, 1 evaluations
- Ramp: tau 0.775: CONVERGED, f = 2.201e-24, 1 evaluations (stage bounds raised by 1 step)
- Ramp: tau 0.775: CONVERGED, f = 1.765e-05, 24 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.800: CONVERGED, f = 0.0002122, 42 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.825: CONVERGED, f = 0.00061, 28 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.850: CONVERGED, f = 0.001197, 45 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.875: CONVERGED, f = 0.001961, 29 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.900: CONVERGED, f = 0.002889, 27 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.925: CONVERGED, f = 0.003971, 27 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.950: CONVERGED, f = 0.005196, 29 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.975: CONVERGED, f = 0.006555, 32 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 1.000: CONVERGED, f = 0.006021, 38 evaluations
- Singular values of the scaled target Jacobian at the start: 618, 25.7, 0.358, 0.00526, 2.44e-05, 6.96e-07 (ratio 1.13e-09)
  - weakly determined direction: TRO.y -0.84, TRO.x +0.53, TRO.z +0.08, TRI.y +0.05
  - weakly determined direction: TRI.y -0.66, TRO.z -0.56, TRI.z -0.50, TRO.y -0.09, TRI.x -0.05
- Singular values of the scaled target Jacobian at the solution: 524, 22.1, 0.291, 0.00461, 2.22e-05, 5.66e-07 (ratio 1.08e-09)
  - weakly determined direction: TRO.y -0.85, TRO.x +0.52, TRO.z +0.09, TRI.z +0.04
  - weakly determined direction: TRI.y -0.67, TRO.z -0.55, TRI.z -0.49, TRO.y -0.09, TRI.x -0.06
- WARNING: rank deficiency at the start: the targets do not see the direction TRI.x -0.96, TRI.y +0.20, TRO.x +0.10, TRO.y +0.10, TRI.z -0.09, TRO.z -0.09; regularised towards the baseline with rho = 0.01
- WARNING: rank deficiency at the start: the targets do not see the direction TRI.y -0.54, TRO.x -0.53, TRO.z +0.36, TRI.z +0.36, TRO.y -0.31, TRI.x -0.26; regularised towards the baseline with rho = 0.01

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRI.x | F10 | -49.700 | -46.396 | +3.304 | [-64.70, -34.70] |  |  |
| TRI.y | F10 | 155.400 | 149.845 | -5.555 | [140.40, 170.40] |  |  |
| TRI.z | F10 | 157.350 | 162.519 | +5.169 | [142.35, 172.35] |  |  |
| TRO.x | F11 | -48.100 | -56.006 | -7.906 | [-63.10, -33.10] |  |  |
| TRO.y | F11 | 531.000 | 530.379 | -0.621 | [516.00, 546.00] |  |  |
| TRO.z | F11 | 149.300 | 154.487 | +5.187 | [134.30, 164.30] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.005 | -0.2431 | -0.2430 | 0.00 | 0.03 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.005 | -0.2718 | -0.2718 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.005 | -0.2889 | -0.2891 | 0.00 | -0.03 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.005 | -0.2944 | -0.2946 | 0.00 | -0.03 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.005 | -0.2882 | -0.2882 | 0.00 | -0.02 | yes |
| bump steer held | design | deg | -0.2700 | 0.005 | -0.2700 | -0.2700 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.005 | -0.2398 | -0.2397 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.005 | -0.1974 | -0.1973 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.005 | -0.1426 | -0.1425 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.005 | -0.0753 | -0.0752 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.005 | 0.0049 | 0.0047 | 0.00 | -0.03 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +35 >= 2 | 82.0789 | 81.8293 |  | 0.0000 | -0.0000 |
| toggle margin @ rack -35 >= 2 | NA | 2.0000 | yes | 0.0001 | -0.0001 |

λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal objective per unit relaxation of that limit (s08).

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | -0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | -0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | 0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8245 | -0.0009 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8464 | 0.0160 |
| krc_height_mm @ design | mm | 28.9834 | 28.9858 | 0.0024 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1300 | -0.0000 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7098 | -0.0000 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2430 | 0.0002 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7934 | 0.0000 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | 0.0000 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0047 | -0.0002 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6217 | -0.0000 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 70.4512 | -14.6292 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 24.1768 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 86.4565 | -0.7535 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1583 | -0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5586 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | 0.0000 |
