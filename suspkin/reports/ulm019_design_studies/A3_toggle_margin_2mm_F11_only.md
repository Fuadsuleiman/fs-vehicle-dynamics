# Design run: ULM019 study A: front tie rod toggle at least 2 mm of rack beyond the +-30 mm rack stop, bump steer held

- Status: **CONVERGED** — Optimization terminated successfully
- Hardpoints: data/ulm019_front.yaml corner FL; 3 free coordinates, 11 target values, 2 constraints
- Starts: 1 (1 converged), distinct minima: 1; evaluations 186, Jacobians 75
- Method: slsqp; optimiser message: Optimization terminated successfully
- Objective f = ½‖r‖² = 0.00513625 (r in tolerances); KKT residual ‖∇f − Aᵀλ‖∞ = 6.36e-09 (test 3.36e-05); max violation 0
- Regularisation rho = 0.01
- Second-order check (approximate: Gauss-Newton J^T J minus sum(lambda Hess c) by differences): reduced Hessian eigenvalues 296.429103 … 157085.208850
- Ramp: tau 0.850: CONVERGED, f = 7.616e-24, 1 evaluations
- Ramp: tau 0.850: CONVERGED, f = 7.616e-24, 1 evaluations (stage bounds raised by 1 step)
- Ramp: tau 0.850: CONVERGED, f = 6.403e-05, 14 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.875: CONVERGED, f = 0.0005145, 15 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.900: CONVERGED, f = 0.001358, 62 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.925: CONVERGED, f = 0.002552, 16 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.950: CONVERGED, f = 0.004063, 15 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 0.975: CONVERGED, f = 0.005857, 15 evaluations (stage bounds raised by 2 steps)
- Ramp: tau 1.000: CONVERGED, f = 0.005136, 30 evaluations
- Singular values of the scaled target Jacobian at the start: 419, 20.1, 0.357 (ratio 8.52e-04)
  - weakly determined direction: TRO.y +0.85, TRO.x -0.53
- Singular values of the scaled target Jacobian at the solution: 396, 19, 0.319 (ratio 8.06e-04)
  - weakly determined direction: TRO.y +0.85, TRO.x -0.53
- WARNING: TRANSMISSION_WARNING: transmission_steer_link_deg @ rack_travel=-30 = 16.01° after the design (warning < 20°, critical < 10° (default); 0° = toggle)

## Hardpoint moves (reference frame, mm)

| coordinate | sheet id | before | after | change | box | at bound | multiplier (f per mm) |
|---|---|---|---|---|---|---|---|
| TRO.x | F11 | -48.100 | -50.381 | -2.281 | [-63.10, -33.10] |  |  |
| TRO.y | F11 | 531.000 | 534.662 | +3.662 | [516.00, 546.00] |  |  |
| TRO.z | F11 | 149.300 | 149.127 | -0.173 | [134.30, 164.30] |  |  |

## Targets (before → after)

| target | point | unit | target | tolerance | before | after | residual before | residual after | met |
|---|---|---|---|---|---|---|---|---|---|
| bump steer held | wheel_centre_z=-25 | deg | -0.2431 | 0.005 | -0.2431 | -0.2429 | 0.00 | 0.04 | yes |
| bump steer held | wheel_centre_z=-20 | deg | -0.2718 | 0.005 | -0.2718 | -0.2719 | 0.00 | -0.01 | yes |
| bump steer held | wheel_centre_z=-15 | deg | -0.2889 | 0.005 | -0.2889 | -0.2891 | 0.00 | -0.03 | yes |
| bump steer held | wheel_centre_z=-10 | deg | -0.2944 | 0.005 | -0.2944 | -0.2946 | 0.00 | -0.03 | yes |
| bump steer held | wheel_centre_z=-5 | deg | -0.2882 | 0.005 | -0.2882 | -0.2883 | 0.00 | -0.02 | yes |
| bump steer held | design | deg | -0.2700 | 0.005 | -0.2700 | -0.2700 | 0.00 | 0.00 | yes |
| bump steer held | wheel_centre_z=+5 | deg | -0.2398 | 0.005 | -0.2398 | -0.2397 | 0.00 | 0.02 | yes |
| bump steer held | wheel_centre_z=+10 | deg | -0.1974 | 0.005 | -0.1974 | -0.1972 | 0.00 | 0.03 | yes |
| bump steer held | wheel_centre_z=+15 | deg | -0.1426 | 0.005 | -0.1426 | -0.1425 | 0.00 | 0.03 | yes |
| bump steer held | wheel_centre_z=+20 | deg | -0.0753 | 0.005 | -0.0753 | -0.0752 | 0.00 | 0.01 | yes |
| bump steer held | wheel_centre_z=+25 | deg | 0.0049 | 0.005 | 0.0049 | 0.0047 | 0.00 | -0.04 | yes |

## Constraints

| constraint | before | after | active | multiplier λ | df*/dδ |
|---|---|---|---|---|---|
| toggle margin @ rack +32 >= 2 | 84.7307 | 81.4836 |  | 0.0000 | -0.0000 |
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
| bump_camber_deg_per_m @ design | deg/m | -11.8236 | -11.8249 | -0.0013 |
| bump_steer_deg_per_m @ design | deg/m | 4.8304 | 4.8523 | 0.0219 |
| krc_height_mm @ design | mm | 28.9834 | 28.9867 | 0.0033 |
| krc_migration @ design | mm/mm | -0.1300 | -0.1300 | -0.0000 |
| motion_ratio @ design | - | 1.0662 | 1.0662 | -0.0000 |
| dmr_dz_per_m @ design | 1/m | 1.4053 | 1.4053 | 0.0000 |
| swing_arm_slope @ design | mm/mm | 0.0480 | 0.0480 | 0.0000 |
| camber_deg @ wheel_centre_z=-25 | deg | -1.7098 | -1.7098 | -0.0000 |
| toe_deg @ wheel_centre_z=-25 | deg | -0.2431 | -0.2429 | 0.0002 |
| half_track_change_mm @ wheel_centre_z=-25 | mm | -1.7934 | -1.7933 | 0.0001 |
| camber_deg @ wheel_centre_z=+25 | deg | -2.3011 | -2.3011 | 0.0000 |
| toe_deg @ wheel_centre_z=+25 | deg | 0.0049 | 0.0047 | -0.0002 |
| half_track_change_mm @ wheel_centre_z=+25 | mm | 0.6218 | 0.6217 | -0.0001 |
| ackermann_pct @ rack=+10 | % | 85.0803 | 69.9964 | -15.0839 |
| transmission_steer_link_deg @ rack_travel=-30 | deg | NA | 16.0095 | NA |
| transmission_steer_link_deg @ rack_travel=+30 | deg | 87.2099 | 83.7751 | -3.4349 |
| transmission_rod_rocker_deg @ wheel_centre_z=-25 | deg | 67.1583 | 67.1583 | -0.0000 |
| transmission_rod_rocker_deg @ wheel_centre_z=+25 | deg | 66.5586 | 66.5586 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=-25 | deg | 54.7895 | 54.7895 | -0.0000 |
| transmission_rod_arm_deg @ wheel_centre_z=+25 | deg | 64.0153 | 64.0153 | 0.0000 |
