# Design run: ULM019 study A: front tie rod clear of toggle at +-30 mm rack, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully (after a restart); Gauss-Newton SQP polish on the active set
- Hardpoints: data/ulm019_front.yaml corner FL; 6 free coordinates, 11 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 142, Jacobians 79
- Method: slsqp; optimiser message: Optimization terminated successfully (after a restart); Gauss-Newton SQP polish on the active set
- Objective f = ½‖r‖² = 0.00368147 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 7.57e-09 (test 1.98e-05); max violation 2.55e-12
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 0.009981 … 295984.149872
- Ramp: tau 0.900: CONVERGED, f = 0.0007233, 27 evaluations
- Ramp: tau 0.950: CONVERGED, f = 0.001947, 24 evaluations
- Ramp: tau 1.000: CONVERGED, f = 0.003681, 63 evaluations
- Singular values of the scaled target Jacobian at the solution: 544, 22.8, 0.304, 0.00474, 2.26e-05, 5.7e-07 (ratio 1.05e-09)
  - weakly determined direction: TRO.y -0.85, TRO.x +0.52, TRO.z +0.09
  - weakly determined direction: TRI.y -0.67, TRO.z -0.55, TRI.z -0.49, TRO.y -0.09, TRI.x -0.06

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRI.x | F10 | -49.700 | -46.945 | +2.755 | [-64.70, -34.70] |  |  |
| TRI.y | F10 | 155.400 | 151.282 | -4.118 | [140.40, 170.40] |  |  |
| TRI.z | F10 | 157.350 | 161.370 | +4.020 | [142.35, 172.35] |  |  |
| TRO.x | F11 | -48.100 | -54.138 | -6.038 | [-63.10, -33.10] |  |  |
| TRO.y | F11 | 531.000 | 530.573 | -0.427 | [516.00, 546.00] |  |  |
| TRO.z | F11 | 149.300 | 153.341 | +4.041 | [134.30, 164.30] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.005 | -0.2431 | -0.2430 | 0.00 | 0.03 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.005 | -0.2718 | -0.2718 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.005 | -0.2889 | -0.2890 | 0.00 | -0.02 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.005 | -0.2944 | -0.2945 | 0.00 | -0.02 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.005 | -0.2882 | -0.2882 | 0.00 | -0.01 | yes |
| bump steer held | design | deg | -0.2700 | 0.005 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.005 | -0.2398 | -0.2397 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.005 | -0.1974 | -0.1973 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.005 | -0.1426 | -0.1425 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.005 | -0.0753 | -0.0752 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.005 | 0.0049 | 0.0048 | 0.00 | -0.03 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +30 >= 20 | 86.3132 | 85.8555 |  | 0.0000 | -0.0000 |
| toggle margin @ rack -30 >= 20 | NA | 20.0000 | yes | 0.0004 | -0.0004 |

λ ≥ 0 per unit of the constraint (L = f − λᵀc); df*/dδ = −λ is the change of the optimal objective per unit relaxation of that limit (s08).

## Outputs (before → after)

| output | unit | before | after | change |
|---|---|---|---|---|
| camber_deg @ design | deg | -1.8700 | -1.8700 | -0.0000 |
| toe_deg @ design | deg | -0.2700 | -0.2700 | 0.0000 |
| caster_deg @ design | deg | 3.3765 | 3.3765 | 0.0000 |
| kpi_deg @ design | deg | 1.1924 | 1.1924 | 0.0000 |
| scrub_radius_mm @ design | mm | 42.4058 | 42.4058 | 0.0000 |
| trail_mm @ design | mm | 14.2649 | 14.2649 | -0.0000 |
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8244 | -0.0007 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8431 | 0.0128 |
| krc_height_mm @ design | mm | 28.9834 | 28.9853 | 0.0019 |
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
| ackermann_pct @ rack=+10 | % | 85.0803 | 73.4055 | -11.6748 |
| tie_rod_toggle_angle_deg @ rack_travel=-30 | deg | NA | 20.0000 | NA |
| tie_rod_toggle_angle_deg @ rack_travel=+30 | deg | 86.3132 | 85.8555 | -0.4577 |
