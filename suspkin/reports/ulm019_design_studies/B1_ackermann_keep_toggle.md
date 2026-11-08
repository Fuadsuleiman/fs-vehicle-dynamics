# Design run: ULM019 study B: front Ackermann at 10 mm rack, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully; Gauss-Newton SQP polish on the active set
- Hardpoints: data/ulm019_front.yaml corner FL; 5 free coordinates, 12 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 257, Jacobians 113
- Method: slsqp; optimiser message: Optimization terminated successfully; Gauss-Newton SQP polish on the active set
- Objective f = ½‖r‖² = 0.0017362 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 5.56e-10 (test 4.51e-06); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 0.011065 … 309829.313064
- Ramp: tau 0.900: CONVERGED, f = 1.805e-09, 46 evaluations
- Ramp: tau 0.925: CONVERGED, f = 8.383e-05, 55 evaluations
- Ramp: tau 0.950: CONVERGED, f = 0.0003992, 44 evaluations
- Ramp: tau 0.975: CONVERGED, f = 0.0009496, 38 evaluations
- Ramp: tau 1.000: CONVERGED, f = 0.001736, 29 evaluations
- Singular values of the scaled target Jacobian at the solution: 557, 100, 20.3, 0.0443, 0.00194 (ratio 3.48e-06)
  - weakly determined direction: TRI.x +0.77, TRO.z +0.42, TRI.z +0.39, TRO.y -0.23, TRO.x -0.14
  - weakly determined direction: TRI.x -0.62, TRO.z +0.50, TRI.z +0.47, TRO.x -0.36, TRO.y -0.15

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -54.807 | -6.707 | [-78.10, -18.10] |  |  |
| TRO.y | F11 | 531.000 | 526.913 | -4.087 | [501.00, 561.00] |  |  |
| TRO.z | F11 | 149.300 | 160.224 | +10.924 | [119.30, 179.30] |  |  |
| TRI.x | F10 | -49.700 | -53.260 | -3.560 | [-79.70, -19.70] |  |  |
| TRI.z | F10 | 157.350 | 167.562 | +10.212 | [127.35, 187.35] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| Ackermann at 10 mm rack | rack=+10 | % | 85.1000 | 1 | 85.0803 | 85.0996 | -0.02 | -0.00 | yes |
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.01 | -0.2431 | -0.2432 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.01 | -0.2718 | -0.2718 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.01 | -0.2889 | -0.2889 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.01 | -0.2944 | -0.2944 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.01 | -0.2882 | -0.2881 | 0.00 | 0.00 | yes |
| bump steer held | design | deg | -0.2700 | 0.01 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.01 | -0.2398 | -0.2398 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.01 | -0.1974 | -0.1975 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.01 | -0.1426 | -0.1427 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.01 | -0.0753 | -0.0753 | 0.00 | -0.00 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.01 | 0.0049 | 0.0050 | 0.00 | 0.01 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +30 >= 10 | 86.3132 | 87.6432 |  | 0.0000 | -0.0000 |
| toggle margin @ rack -30 >= 10 | NA | 10.0000 | yes | 0.0002 | -0.0002 |

λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal objective per unit relaxation of that limit (s08).

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | 0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | -0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8233 | 0.0003 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8247 | -0.0057 |
| krc_height_mm @ design | mm | 28.9834 | 28.9826 | -0.0009 |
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
| ackermann_pct @ rack=+10 | % | 85.0803 | 85.0996 | 0.0193 |
| tie_rod_toggle_angle_deg @ rack_travel=-30 | deg | NA | 10.0000 | NA |
| tie_rod_toggle_angle_deg @ rack_travel=+30 | deg | 86.3132 | 87.6432 | 1.3300 |
