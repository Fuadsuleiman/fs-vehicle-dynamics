# Design run: ULM019 study B: front Ackermann at 10 mm rack, bump steer held

- Status: **CONVERGED** — `xtol` termination condition is satisfied.
- Hardpoints: data/ulm019_front.yaml corner FL; 5 free coordinates, 12 target values, 0 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 30, Jacobians 21
- Method: lsq; optimiser message: `xtol` termination condition is satisfied.
- Objective f = ½‖r‖² = 0.0485018 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 1.63e-09 (test 6.7e-05); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J): reduced Hessian eigenvalues 0.010588 … 153891.689631
- Singular values of the scaled target Jacobian at the start: 617, 110, 22.5, 0.0473, 0.00233 (ratio 3.77e-06)
  - weakly determined direction: TRI.x +0.73, TRO.z +0.45, TRI.z +0.42, TRO.y -0.24, TRO.x -0.17
  - weakly determined direction: TRI.x -0.67, TRO.z +0.47, TRI.z +0.44, TRO.x -0.35, TRO.y -0.14
- Singular values of the scaled target Jacobian at the solution: 392, 63.8, 13.7, 0.0411, 0.00153 (ratio 3.90e-06)
  - weakly determined direction: TRI.x +0.79, TRO.z +0.40, TRI.z +0.37, TRO.x -0.21, TRO.y -0.20
  - weakly determined direction: TRI.x -0.58, TRO.z +0.49, TRI.z +0.47, TRO.x -0.46

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -73.106 | -25.006 | [-78.10, -18.10] |  |  |
| TRO.y | F11 | 531.000 | 558.356 | +27.356 | [501.00, 561.00] |  |  |
| TRO.z | F11 | 149.300 | 156.869 | +7.569 | [119.30, 179.30] |  |  |
| TRI.x | F10 | -49.700 | -19.700 | +30.000 | [-79.70, -19.70] | upper | 0.0000 |
| TRI.z | F10 | 157.350 | 165.736 | +8.386 | [127.35, 187.35] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| Ackermann at 10 mm rack | rack=+10 | % | -20.0000 | 1 | 85.0803 | -19.9991 | 105.08 | 0.00 | yes |
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.01 | -0.2431 | -0.2419 | 0.00 | 0.12 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.01 | -0.2718 | -0.2721 | 0.00 | -0.03 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.01 | -0.2889 | -0.2899 | 0.00 | -0.09 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.01 | -0.2944 | -0.2954 | 0.00 | -0.10 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.01 | -0.2882 | -0.2887 | 0.00 | -0.06 | yes |
| bump steer held | design | deg | -0.2700 | 0.01 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.01 | -0.2398 | -0.2392 | 0.00 | 0.06 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.01 | -0.1974 | -0.1965 | 0.00 | 0.09 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.01 | -0.1426 | -0.1418 | 0.00 | 0.08 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.01 | -0.0753 | -0.0750 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.01 | 0.0049 | 0.0037 | 0.00 | -0.12 | yes |

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | 0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8306 | -0.0070 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.9501 | 0.1197 |
| krc_height_mm @ design | mm | 28.9834 | 29.0012 | 0.0178 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1301 | -0.0001 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7099 | -0.0001 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2419 | 0.0012 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7931 | 0.0003 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | 0.0001 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0037 | -0.0012 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6215 | -0.0003 |
| ackermann_pct @ rack=+10 | % | 85.0803 | -19.9991 | -105.0794 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 73.7822 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 60.1213 | -27.0886 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1583 | -0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5585 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | 0.0000 |
