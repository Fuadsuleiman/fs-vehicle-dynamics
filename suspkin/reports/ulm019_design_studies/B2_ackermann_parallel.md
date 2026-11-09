# Design run: ULM019 study B: front Ackermann at 10 mm rack, bump steer held

- Status: **CONVERGED** — `ftol` termination condition is satisfied.
- Hardpoints: data/ulm019_front.yaml corner FL; 5 free coordinates, 12 target values, 0 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 25, Jacobians 17
- Method: lsq; optimiser message: `ftol` termination condition is satisfied.
- Objective f = ½‖r‖² = 0.0319072 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 3.47e-09 (test 5.87e-05); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J): reduced Hessian eigenvalues 0.010003 … 180470.585335
- Singular values of the scaled target Jacobian at the start: 617, 110, 22.5, 0.0473, 0.00233 (ratio 3.77e-06)
  - weakly determined direction: TRI.x +0.73, TRO.z +0.45, TRI.z +0.42, TRO.y -0.24, TRO.x -0.17
  - weakly determined direction: TRI.x -0.67, TRO.z +0.47, TRI.z +0.44, TRO.x -0.35, TRO.y -0.14
- Singular values of the scaled target Jacobian at the solution: 425, 69.2, 15.3, 0.0412, 0.00162 (ratio 3.82e-06)
  - weakly determined direction: TRI.x +0.78, TRO.z +0.41, TRI.z +0.38, TRO.y -0.20, TRO.x -0.20
  - weakly determined direction: TRI.x -0.60, TRO.z +0.49, TRI.z +0.47, TRO.x -0.43

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -67.660 | -19.560 | [-78.10, -18.10] |  |  |
| TRO.y | F11 | 531.000 | 550.882 | +19.882 | [501.00, 561.00] |  |  |
| TRO.z | F11 | 149.300 | 157.031 | +7.731 | [119.30, 179.30] |  |  |
| TRI.x | F10 | -49.700 | -23.582 | +26.118 | [-79.70, -19.70] |  |  |
| TRI.z | F10 | 157.350 | 165.565 | +8.215 | [127.35, 187.35] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| Ackermann at 10 mm rack | rack=+10 | % | 0.0000 | 1 | 85.0803 | 0.0007 | 85.08 | 0.00 | yes |
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.01 | -0.2431 | -0.2421 | 0.00 | 0.10 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.01 | -0.2718 | -0.2720 | 0.00 | -0.02 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.01 | -0.2889 | -0.2897 | 0.00 | -0.08 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.01 | -0.2944 | -0.2952 | 0.00 | -0.08 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.01 | -0.2882 | -0.2886 | 0.00 | -0.05 | yes |
| bump steer held | design | deg | -0.2700 | 0.01 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.01 | -0.2398 | -0.2394 | 0.00 | 0.05 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.01 | -0.1974 | -0.1967 | 0.00 | 0.07 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.01 | -0.1426 | -0.1419 | 0.00 | 0.07 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.01 | -0.0753 | -0.0751 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.01 | 0.0049 | 0.0039 | 0.00 | -0.10 | yes |

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | -0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8293 | -0.0057 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.9274 | 0.0970 |
| krc_height_mm @ design | mm | 28.9834 | 28.9979 | 0.0144 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1300 | -0.0001 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7098 | -0.0001 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2421 | 0.0010 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7932 | 0.0002 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | 0.0001 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0039 | -0.0010 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6216 | -0.0002 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 0.0007 | -85.0796 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 63.7764 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 65.9657 | -21.2442 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1583 | -0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5586 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | 0.0000 |
