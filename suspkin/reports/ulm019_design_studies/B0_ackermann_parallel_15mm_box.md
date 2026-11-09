# Design run: ULM019 study B: front Ackermann at 10 mm rack, bump steer held

- Status: **TARGETS_NOT_MET** — `ftol` termination condition is satisfied.; 1 of 12 target values are more than one tolerance off (achievable optimum within the bounds)
- Hardpoints: data/ulm019_front.yaml corner FL; 5 free coordinates, 12 target values, 0 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 13, Jacobians 12
- Method: lsq; optimiser message: `ftol` termination condition is satisfied.
- Objective f = ½‖r‖² = 173.726 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 1.18e-07 (test 0.000652); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J): reduced Hessian eigenvalues 15.851647 … 52610.718575
- Singular values of the scaled target Jacobian at the start: 309, 55, 11.2, 0.0236, 0.00117 (ratio 3.77e-06)
  - weakly determined direction: TRI.x +0.73, TRO.z +0.45, TRI.z +0.42, TRO.y -0.24, TRO.x -0.17
  - weakly determined direction: TRI.x -0.67, TRO.z +0.47, TRI.z +0.44, TRO.x -0.35, TRO.y -0.14
- Singular values of the scaled target Jacobian at the solution: 229, 37.6, 8.54, 0.021, 0.000858 (ratio 3.74e-06)
  - weakly determined direction: TRI.x +0.78, TRO.z +0.41, TRI.z +0.38, TRO.y -0.20, TRO.x -0.19
  - weakly determined direction: TRI.x -0.61, TRO.z +0.50, TRI.z +0.47, TRO.x -0.40, TRO.y -0.05

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -63.100 | -15.000 | [-63.10, -33.10] | lower | 16.4975 |
| TRO.y | F11 | 531.000 | 546.000 | +15.000 | [516.00, 546.00] | upper | 42.8986 |
| TRO.z | F11 | 149.300 | 158.329 | +9.029 | [134.30, 164.30] |  |  |
| TRI.x | F10 | -49.700 | -34.700 | +15.000 | [-64.70, -34.70] | upper | 7.2411 |
| TRI.z | F10 | 157.350 | 166.508 | +9.158 | [142.35, 172.35] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| Ackermann at 10 mm rack | rack=+10 | % | 0.0000 | 1 | 85.0803 | 18.6122 | 85.08 | 18.61 | no |
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.01 | -0.2431 | -0.2370 | 0.00 | 0.61 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.01 | -0.2718 | -0.2686 | 0.00 | 0.32 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.01 | -0.2889 | -0.2877 | 0.00 | 0.12 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.01 | -0.2944 | -0.2943 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.01 | -0.2882 | -0.2884 | 0.00 | -0.02 | yes |
| bump steer held | design | deg | -0.2700 | 0.01 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.01 | -0.2398 | -0.2392 | 0.00 | 0.06 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.01 | -0.1974 | -0.1958 | 0.00 | 0.16 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.01 | -0.1426 | -0.1399 | 0.00 | 0.27 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.01 | -0.0753 | -0.0714 | 0.00 | 0.39 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.01 | 0.0049 | 0.0099 | 0.00 | 0.50 | yes |

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | 0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8289 | -0.0053 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.9213 | 0.0909 |
| krc_height_mm @ design | mm | 28.9834 | 28.9970 | 0.0135 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1274 | 0.0026 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4045 | -0.0008 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7101 | -0.0004 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2370 | 0.0061 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7919 | 0.0015 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3014 | -0.0003 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0099 | 0.0050 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6230 | 0.0012 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 18.6122 | -66.4681 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 53.7741 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 71.3158 | -15.8942 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1581 | -0.0002 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5588 | 0.0002 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0001 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | -0.0000 |
