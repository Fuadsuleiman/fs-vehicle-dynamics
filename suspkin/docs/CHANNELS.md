# Output channels

Generated from `suspkin.app.channels.REGISTRY` by `python scripts/generate_channels_doc.py`; do not edit by hand. Conventions are those of the theory reference s01: ISO 8855 axes (x forward, y left, z up), mm and degrees, bump positive (wheel up relative to the body), roll positive right side down, pitch positive nose down, steer positive to the left on both wheels, toe-in and camber-top-out positive.

In a vehicle run a corner channel is emitted as `FL.<name>` (FR, RL, RR) and an axle channel as `front.<name>` / `rear.<name>`; an axle-level end (solid axle, twist beam) gives its wheels as corner channels and its axle channels as `rear.axle.<name>` (the `axle.*` entries). Right-wheel values keep their physical sign (toe-in, camber); only yaw-sense steer and lateral coordinates change sign. `*` matches one dynamic name (a member, pickup or clearance pair). Frames: body = vehicle body axes; ground = measured against the ground plane (ground normal seen from the body); chassis = force on the chassis in body axes; - = none.

## Grid coordinates

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| `bump_mm` | mm | body | + wheel up relative to the body (bump) | wheel-centre travel z_W of a corner sweep | s01 |
| `rack_mm` | mm | body | + rack toward +y (left) | rack travel | s04 |
| `heave_mm` | mm | ground | + body up relative to the ground (wheels rebound) | body heave at the reference point | s01 |
| `roll_deg` | deg | ground | + right side down (right-hand about +x, a left turn) | body roll relative to the ground | s01 |
| `pitch_deg` | deg | ground | + nose down (right-hand about +y) | body pitch relative to the ground | s01 |

## Corner channels

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| `iterations` | - | - | count | Newton iterations of the pose solve | s06 |
| `residual_inf_mm` | mm | - | magnitude | largest scaled constraint residual after the solve | s06 |
| `cond_scaled` | - | - | magnitude | 2-norm condition number of the row-scaled Jacobian (placards) | s06 s12 |
| `status_ok` | - | - | 1 = solved | corner solved at this motion (failed corners have no row values) | s12 |
| `wc_x_mm` | mm | body | + forward | wheel-centre x | s02 |
| `wc_y_mm` | mm | body | + left (right wheels negative) | wheel-centre y | s02 |
| `wc_z_mm` | mm | body | + up | wheel-centre z | s02 |
| `cp_x_mm` | mm | body | + forward | disc contact point x (lowest point of the rigid disc along the ground normal) | s02 |
| `cp_y_mm` | mm | body | + left | disc contact point y | s02 |
| `cp_z_mm` | mm | body | + up | disc contact point z | s02 |
| `camber_deg` | deg | body | - top of the wheel inboard (both sides) | camber against the body z axis (3-D, atan2) | s01 s02 |
| `toe_deg` | deg | body | + toe-in (both sides) | toe against the body x axis | s01 s02 |
| `steer_deg` | deg | body | + left turn (yaw sense, both wheels) | steer angle; left wheel −toe, right wheel +toe | s01 s02 |
| `caster_deg` | deg | body | + top of the steering axis rearward | caster, side-view projection | s01 s02 |
| `kpi_deg` | deg | body | + top of the steering axis inboard | kingpin inclination, front-view projection | s01 s02 |
| `caster_wheel_frame_deg` | deg | body | + top rearward in the wheel's heading frame | steered caster (wheel frame) | s02 |
| `kpi_wheel_frame_deg` | deg | body | + top inboard in the wheel's frame | steered KPI (wheel frame) | s02 |
| `scrub_radius_mm` | mm | body | + steering axis meets the ground inboard of the contact point | scrub radius at the disc contact point | s01 s02 |
| `trail_mm` | mm | body | + steering axis meets the ground ahead of the contact point | mechanical trail at the disc contact point | s01 s02 |
| `scrub_radius_locked_mm` | mm | body | + inboard | scrub radius at the locked (upright-fixed) contact point P_k | s02 |
| `trail_locked_mm` | mm | body | + ahead | trail at the locked contact point P_k | s02 |
| `spindle_offset_mm` | mm | body | + axis inboard of the wheel centre | spindle offset at hub height r_h | s02 |
| `hub_offset_x_mm` | mm | body | + axis ahead of the wheel centre | side-view hub (castor) offset x_h | s02 |
| `bump_wc_mm` | mm | body | + wheel up relative to the body | wheel-centre bump z_W from design | s01 s02 |
| `bump_contact_mm` | mm | body | + up | contact-point bump z_P from design (Dixon's suspension bump) | s02 |
| `half_track_change_mm` | mm | body | + outboard | half-track change at the disc contact point | s02 |
| `half_track_change_locked_mm` | mm | body | + outboard | half-track change of the locked contact point | s02 |
| `half_track_change_wc_mm` | mm | body | + outboard | half-track change of the wheel centre | s02 |
| `wheel_recession_mm` | mm | body | + rearward | wheel-centre recession from design | s02 |
| `bump_camber_deg_per_m` | deg/m | body | + camber more positive in bump | bump camber dγ/dz_W (exact) | s02 |
| `bump_steer_deg_per_m` | deg/m | body | + toe-in in bump | bump steer d toe/dz_W (exact) | s02 s04 |
| `bump_caster_deg_per_m` | deg/m | body | + caster grows in bump | bump caster (exact) | s03 |
| `camber_quadratic_deg_per_m2` | deg/m^2 | body | + curvature toward positive camber | ½ d²γ/dz_W² (ε_BC2) | s02 |
| `toe_quadratic_deg_per_m2` | deg/m^2 | body | + curvature toward toe-in | ½ d²toe/dz_W² (ε_BS2) | s02 |
| `swing_arm_slope` | mm/mm | body | + track grows in bump (line rises inboard) | front-view swing-arm slope v_y/v_z at the contact point (ε_BScd,Y) | s02 s03 |
| `pitch_arm_slope` | mm/mm | body | + contact point moves forward in bump | side-view slope v_x/v_z at the contact point | s03 |
| `recession_rate` | mm/mm | body | + rearward per mm of bump | d(wheel recession)/dz_W | s02 |
| `fvic_y_mm` | mm | body | + left | front-view instant centre y (NaN at infinity) | s02 s03 |
| `fvic_z_mm` | mm | body | + up | front-view instant centre z | s02 s03 |
| `fvic_at_infinity` | bool | - | 1 = at infinity | FVIC farther than 1e5 mm from the contact point (D14) | s03 |
| `svic_x_mm` | mm | body | + forward | side-view instant centre x (NaN at infinity) | s02 s03 |
| `svic_z_mm` | mm | body | + up | side-view instant centre z | s02 s03 |
| `svic_at_infinity` | bool | - | 1 = at infinity | SVIC farther than 1e5 mm | s03 |
| `toe_per_rack_deg_per_mm` | deg/mm | body | + toe-in per mm of rack (+y) | toe change per mm of rack travel | s04 |
| `damper_length_mm` | mm | - | length | damper (spring) length | s05 |
| `motion_ratio` | - | - | + damper shortens in bump | MR = damper compression / wheel-centre bump | s01 s05 |
| `motion_ratio_sq` | - | - | positive | MR² (wheel rate = k MR²) | s05 |
| `dmr_dz_per_m` | 1/m | - | + rising rate | dMR/dz_W | s05 |
| `rocker_angle_deg` | deg | - | right-hand about RA1→RA2 | rocker rotation from design | s05 |
| `rocker_rate_deg_per_mm` | deg/mm | - | right-hand about RA1→RA2 | rocker rotation per mm of bump | s05 |
| `pushrod_length_mm` | mm | - | length | push/pullrod length (constant: a check) | s05 |
| `transmission_steer_link_deg` | deg | - | 90 ideal, 0 toggle | transmission angle of the tie rod / toe link (D36 placard) | D36 |
| `transmission_rod_rocker_deg` | deg | - | 90 ideal, 0 toggle | transmission angle of the rod against the rocker | D36 |
| `transmission_rod_arm_deg` | deg | - | 90 ideal, 0 toggle | transmission angle of the rod against its arm | D36 |
| `tie_rod_toggle_angle_deg` | deg | - | 0 at toggle | tie-rod angle out of the kingpin-arm plane (D24) | D24 |
| `rack_per_steer_mm_per_deg` | mm/deg | - | + rack +y per degree of toe | rack travel per degree of wheel steer | s04 |
| `steer_axis_ground_x_mm` | mm | body | + forward | steering-axis ground point x | s02 |
| `steer_axis_ground_y_mm` | mm | body | + left | steering-axis ground point y | s02 |
| `ground_camber_deg` | deg | ground | - top of the wheel inboard | camber against the ground normal (SAE inclination) | s01 s02 |
| `ground_toe_deg` | deg | ground | + toe-in | toe in the ground plane | s01 |
| `ground_steer_deg` | deg | ground | + left turn | steer angle in the ground plane (yaw sense) | s01 |
| `ground_caster_deg` | deg | ground | + top rearward | caster against the ground normal (ν_g = ν − θ) | s01 |
| `ground_kpi_deg` | deg | ground | + top inboard | KPI against the ground normal | s01 |
| `ground_scrub_radius_mm` | mm | ground | + inboard | scrub radius in the true ground plane | s01 |
| `ground_trail_mm` | mm | ground | + ahead | mechanical trail in the true ground plane | s01 |
| `ground_spindle_offset_mm` | mm | ground | + inboard | spindle offset measured in the ground axes | s01 s02 |
| `ground_hub_offset_x_mm` | mm | ground | + ahead | hub offset measured in the ground axes | s01 s02 |
| `rolling_radius_mm` | mm | - | positive | rolling radius of the disc (R_L, or R_L − deflection with a linear tyre) | s01 |
| `tyre_deflection_mm` | mm | - | + compressed | radial tyre deflection R_L − R (0 for the rigid tyre) | s01 |
| `camber_deg_per_heave` | deg/mm | body | + camber more positive | d(camber_deg)/d(heave) per mm of body heave (+ up), exact velocity solution | s02 s07 |
| `camber_deg_per_roll` | deg/deg | body | + camber more positive | d(camber_deg)/d(roll) per degree of roll (+ right down), exact velocity solution | s02 s07 |
| `camber_deg_per_pitch` | deg/deg | body | + camber more positive | d(camber_deg)/d(pitch) per degree of pitch (+ nose down), exact velocity solution | s02 s07 |
| `camber_deg_per_rack` | deg/mm | body | + camber more positive | d(camber_deg)/d(rack) per mm of rack (+y), exact velocity solution | s02 s07 |
| `ground_camber_deg_per_heave` | deg/mm | ground | + ground camber more positive | d(ground_camber_deg)/d(heave) per mm of body heave (+ up), exact velocity solution | s02 s07 |
| `ground_camber_deg_per_roll` | deg/deg | ground | + ground camber more positive | d(ground_camber_deg)/d(roll) per degree of roll (+ right down), exact velocity solution | s02 s07 |
| `ground_camber_deg_per_pitch` | deg/deg | ground | + ground camber more positive | d(ground_camber_deg)/d(pitch) per degree of pitch (+ nose down), exact velocity solution | s02 s07 |
| `ground_camber_deg_per_rack` | deg/mm | ground | + ground camber more positive | d(ground_camber_deg)/d(rack) per mm of rack (+y), exact velocity solution | s02 s07 |
| `toe_deg_per_heave` | deg/mm | body | + toe-in | d(toe_deg)/d(heave) per mm of body heave (+ up), exact velocity solution | s02 s07 |
| `toe_deg_per_roll` | deg/deg | body | + toe-in | d(toe_deg)/d(roll) per degree of roll (+ right down), exact velocity solution | s02 s07 |
| `toe_deg_per_pitch` | deg/deg | body | + toe-in | d(toe_deg)/d(pitch) per degree of pitch (+ nose down), exact velocity solution | s02 s07 |
| `toe_deg_per_rack` | deg/mm | body | + toe-in | d(toe_deg)/d(rack) per mm of rack (+y), exact velocity solution | s02 s07 |
| `steer_deg_per_heave` | deg/mm | body | + left turn | d(steer_deg)/d(heave) per mm of body heave (+ up), exact velocity solution | s02 s07 |
| `steer_deg_per_roll` | deg/deg | body | + left turn | d(steer_deg)/d(roll) per degree of roll (+ right down), exact velocity solution | s02 s07 |
| `steer_deg_per_pitch` | deg/deg | body | + left turn | d(steer_deg)/d(pitch) per degree of pitch (+ nose down), exact velocity solution | s02 s07 |
| `steer_deg_per_rack` | deg/mm | body | + left turn | d(steer_deg)/d(rack) per mm of rack (+y), exact velocity solution | s02 s07 |
| `ground_steer_deg_per_heave` | deg/mm | ground | + left turn | d(ground_steer_deg)/d(heave) per mm of body heave (+ up), exact velocity solution | s02 s07 |
| `ground_steer_deg_per_roll` | deg/deg | ground | + left turn | d(ground_steer_deg)/d(roll) per degree of roll (+ right down), exact velocity solution | s02 s07 |
| `ground_steer_deg_per_pitch` | deg/deg | ground | + left turn | d(ground_steer_deg)/d(pitch) per degree of pitch (+ nose down), exact velocity solution | s02 s07 |
| `ground_steer_deg_per_rack` | deg/mm | ground | + left turn | d(ground_steer_deg)/d(rack) per mm of rack (+y), exact velocity solution | s02 s07 |
| `arb_lever_angle_deg` | deg | body | + right-hand about the bar axis J→B (left template) | ARB lever angle from design | s05 |
| `arb_rate_deg_per_mm` | deg/mm | body | as arb_lever_angle_deg per mm of bump | ARB motion ratio R_A = dθ/dz_W (one-sided, exact) | s05 |
| `arb_transmission_deg` | deg | - | 90 ideal, 0 toggle | drop link / ARB lever transmission angle | D36 |
| `arb_droplink_rate` | mm/mm | body | + drop-link end moves toward the lever end | drop-link end velocity along the link per mm of bump | s05 |
| `arb_lever_arm_mm` | mm | body | positive | ARB lever radius at the pose | s05 |
| `arb_status_ok` | - | - | 1 = assembled | the ARB drop link assembles at this pose | s12 |

## Axle channels

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| `krc_height_mm` | mm | body | + above the static ground | kinematic RC height of the symmetric axle (sensitivity output) | s03 s07 |
| `krc_y_mm` | mm | body | + left | kinematic RC lateral position (homogeneous IC construction; NaN at infinity) | s03 |
| `krc_z_mm` | mm | body | + up from the static ground (body frame) | kinematic RC height relative to the body | s03 |
| `krc_velocity_form_z_mm` | mm | body | + up | Dixon's velocity-form KRC height (symmetric heave check) | s03 |
| `krc_migration` | mm/mm | body | + RC rises in heave | dZ_K/dz_W in symmetric heave (exact) | s03 |
| `krc_at_infinity` | bool | - | 1 = parallel swing-arm lines | KRC at infinity (no height reported) | s03 |
| `krc_sin_angle` | - | - | 0 = parallel lines | sine of the angle between the swing-arm lines (conditioning) | s03 |
| `krc_ground_y_mm` | mm | ground | + left | KRC lateral position in the ground frame | s03 (eq 8.12.1) |
| `krc_ground_z_mm` | mm | ground | + above the ground plane | KRC height above the ground | s03 |
| `krc_above_contact_line_mm` | mm | ground | + above | KRC height above the mean contact point, along the ground normal | s03 |
| `irc_left_z_mm` | mm | body | + up | left swing-arm line crossing of y = 0 (Gerrard IRCH) | s03 |
| `irc_right_z_mm` | mm | body | + up | right swing-arm line crossing of y = 0 (Gerrard IRCH) | s03 |
| `crc_y_mm` | mm | body | + left | Gerrard combined RC, eqs 10–11 (equals the KRC) | s03 Gerrard |
| `crc_z_mm` | mm | body | + up from the static ground | Gerrard combined RC height (body frame) | s03 Gerrard |
| `crc_z_mean_ground_mm` | mm | body | + up | Gerrard eq 11: CRC height above the mean displaced ground | s03 Gerrard |
| `track_contact_mm` | mm | body | positive | track between the disc contact points (body y) | s02 |
| `track_change_mm` | mm | body | + wider | track change from design at the contact points | s02 |
| `track_contact_ground_mm` | mm | ground | positive | contact-point track measured in the ground plane | s02 |
| `track_wc_mm` | mm | body | positive | wheel-centre track | s02 |
| `suspension_roll_deg` | deg | body | + right side down | suspension roll φ_S of the wheel-centre line (J670e 9.4.17) | s02 |
| `suspension_roll_per_roll` | deg/deg | - | positive | dφ_S/dφ: suspension roll per degree of body roll | s02 |
| `steer_mean_deg` | deg | body | + left turn | mean steer ½(δ_L + δ_R) | s04 |
| `ground_steer_mean_deg` | deg | ground | + left turn | mean steer in the ground plane | s04 |
| `roll_steer_deg_per_deg` | deg/deg | body | + axle steers left under right-side-down roll (front: roll oversteer) | roll steer ε_RS per degree of body roll | s02 s04 |
| `roll_steer_suspension_deg_per_deg` | deg/deg | body | + as roll_steer | roll steer per degree of suspension roll φ_S (s02 definition) | s02 |
| `roll_camber_left_deg_per_deg` | deg/deg | body | + camber more positive | dγ_L/dφ (body) per degree of body roll | s02 |
| `roll_camber_right_deg_per_deg` | deg/deg | body | + camber more positive | dγ_R/dφ (body) per degree of body roll | s02 |
| `roll_camber_ground_left_deg_per_deg` | deg/deg | ground | + ground camber more positive | dγ_g,L/dφ (SAE roll camber) | s02 |
| `roll_camber_ground_right_deg_per_deg` | deg/deg | ground | + ground camber more positive | dγ_g,R/dφ | s02 |
| `roll_camber_suspension_left_deg_per_deg` | deg/deg | body | + | dγ_L/dφ_S per degree of suspension roll | s02 |
| `roll_camber_suspension_right_deg_per_deg` | deg/deg | body | + | dγ_R/dφ_S per degree of suspension roll | s02 |
| `anti_braking_pct` | % | - | 100 = links react all of it | anti-dive (front) / anti-rise (rear) with the stated brake share | s01 s03 |
| `anti_driving_pct` | % | - | 100 = links react all of it | anti-lift (front) / anti-squat (rear) with the stated drive share | s01 s03 |
| `anti_braking_full_share_pct` | % | - | 100 = links react all | braking anti % if this axle took all the braking | s03 |
| `anti_driving_full_share_pct` | % | - | 100 = links react all | driving anti % if this axle took all the drive | s03 |
| `delta_left_deg` | deg | ground | + left turn | left steer from straight ahead at the same body motion | s04 |
| `delta_right_deg` | deg | ground | + left turn | right steer from straight ahead | s04 |
| `ackermann_pct` | % | ground | 100 = Ackermann, 0 parallel, < 0 anti | Ackermann % (cot law, inner = turn side, from straight ahead) | s04 |
| `ackermann_pct_absolute` | % | ground | as ackermann_pct | Ackermann % with the static toe kept in | s04 |
| `steer_axis_track_mm` | mm | ground | positive | distance between the steer-axis ground points (cot-law T) | s04 |
| `steering_ratio` | deg/deg | - | + for a normal (left wheel left) steering | G = (360/c)/(dδ_m/ds) | s04 |
| `steering_wheel_angle_deg` | deg | - | + rack toward +y | δ_SW = 360 s / c (c-factor, Setup sheet) | s04 |
| `svic_left_x_mm` | mm | body | + forward | left side-view instant centre x | s03 |
| `svic_left_z_mm` | mm | body | + up | left side-view instant centre z | s03 |
| `svic_left_at_infinity` | bool | - | 1 = at infinity | left SVIC at infinity | s03 |
| `pitch_arm_slope_left` | mm/mm | body | + contact moves forward in bump | left side-view slope v_x/v_z | s03 |
| `svic_right_x_mm` | mm | body | + forward | right side-view instant centre x | s03 |
| `svic_right_z_mm` | mm | body | + up | right side-view instant centre z | s03 |
| `svic_right_at_infinity` | bool | - | 1 = at infinity | right SVIC at infinity | s03 |
| `pitch_arm_slope_right` | mm/mm | body | + contact moves forward in bump | right side-view slope v_x/v_z | s03 |
| `steer_mean_per_heave` | deg/mm | body | + left turn | mean steer per mm of body heave (+ up) | s04 |
| `ground_steer_mean_per_heave` | deg/mm | ground | + left turn | mean ground steer per mm of body heave (+ up) | s04 |
| `steer_mean_per_roll` | deg/deg | body | + left turn | mean steer per degree of roll (+ right down) | s04 |
| `ground_steer_mean_per_roll` | deg/deg | ground | + left turn | mean ground steer per degree of roll (+ right down) | s04 |
| `steer_mean_per_pitch` | deg/deg | body | + left turn | mean steer per degree of pitch (+ nose down) | s04 |
| `ground_steer_mean_per_pitch` | deg/deg | ground | + left turn | mean ground steer per degree of pitch (+ nose down) | s04 |
| `steer_mean_per_rack` | deg/mm | body | + left turn | mean steer per mm of rack (+y) | s04 |
| `ground_steer_mean_per_rack` | deg/mm | ground | + left turn | mean ground steer per mm of rack (+y) | s04 |
| `arb_twist_deg` | deg | body | θ_L − θ_R (template angles) | bar twist | s05 s09 |
| `arb_torque_Nm` | N·m | - | K_bar θ_tw | bar torque | s09 |
| `arb_twist_per_heave_deg_per_mm` | deg/mm | - | 0 for a symmetric pose | bar twist per mm of body heave (the bar adds nothing in heave) | s05 |
| `arb_twist_per_roll` | deg/deg | - | as arb_twist_deg | bar twist per degree of body roll (ARB linkage ratio) | s05 |
| `arb_k_phi_velocity_Nm_per_deg` | N·m/deg | - | positive | axle ARB roll stiffness K_bar (dθ_tw/dφ)² at the pose | s05 |
| `arb_droplink_left_N` | N | - | + tension | left drop-link axial force from the bar twist | s09 |
| `arb_droplink_right_N` | N | - | + tension | right drop-link axial force from the bar twist | s09 |
| `arb_transmission_min_deg` | deg | - | 90 ideal, 0 toggle | smaller drop-link transmission angle of the axle | D36 |

## Vehicle channels

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| `wheelbase_left_mm` | mm | body | positive | left contact-point wheelbase | s02 |
| `pitch_centre_left_x_mm` | mm | body | + forward | left pitch centre x (front and rear side-view lines) | s03 |
| `pitch_centre_left_z_mm` | mm | body | + up | left pitch centre z | s03 |
| `pitch_centre_left_at_infinity` | bool | - | 1 = parallel lines | left pitch centre at infinity | s03 |
| `wheelbase_right_mm` | mm | body | positive | right contact-point wheelbase | s02 |
| `pitch_centre_right_x_mm` | mm | body | + forward | right pitch centre x (front and rear side-view lines) | s03 |
| `pitch_centre_right_z_mm` | mm | body | + up | right pitch centre z | s03 |
| `pitch_centre_right_at_infinity` | bool | - | 1 = parallel lines | right pitch centre at infinity | s03 |
| `wheelbase_change_mm` | mm | body | + longer | mean wheelbase change from design | s02 |
| `roll_axis_angle_deg` | deg | body | + front KRC higher than rear | inclination of the kinematic roll axis | s03 |
| `roll_axis_height_at_cg_mm` | mm | body | + up | roll-axis height at the CG (reference) x | s03 s05 |
| `roll_axis_y_at_cg_mm` | mm | body | + left | roll-axis lateral position at the CG x | s03 |
| `spring_rate_front_N_per_mm` | N/mm | - | positive | front spring rate | s05 |
| `spring_rate_rear_N_per_mm` | N/mm | - | positive | rear spring rate | s05 |
| `motion_ratio_front` | - | - | + damper shortens in bump | front MR at design | s05 |
| `motion_ratio_rear` | - | - | + damper shortens in bump | rear MR at design | s05 |
| `wheel_rate_front_N_per_mm` | N/mm | - | positive | front wheel rate k MR² | s05 |
| `wheel_rate_rear_N_per_mm` | N/mm | - | positive | rear wheel rate k MR² | s05 |
| `track_front_mm` | mm | body | positive | front contact track | s05 |
| `track_rear_mm` | mm | body | positive | rear contact track | s05 |
| `k_phi_front_Nmm_per_rad` | N·mm/rad | - | positive | front suspension roll stiffness ½ K_w T² (springs only) | s05 |
| `k_phi_rear_Nmm_per_rad` | N·mm/rad | - | positive | rear suspension roll stiffness | s05 |
| `k_phi_front_velocity_Nmm_per_rad` | N·mm/rad | - | positive | front Σ k (∂x/∂φ)² from the vehicle roll solve | s05 |
| `k_phi_rear_velocity_Nmm_per_rad` | N·mm/rad | - | positive | rear Σ k (∂x/∂φ)² | s05 |
| `k_phi_front_force_term_Nmm_per_rad` | N·mm/rad | - | + stiffening | front Σ F ∂²x/∂φ² (static spring force term) | s05 |
| `k_phi_rear_force_term_Nmm_per_rad` | N·mm/rad | - | + stiffening | rear Σ F ∂²x/∂φ² | s05 |
| `front_share_pct` | % | - | front share | front share of the suspension roll stiffness | s05 |
| `sprung_mass_kg` | kg | - | positive | sprung mass (team estimate unless stated) | s05 |
| `sprung_cg_height_mm` | mm | body | + up | sprung CG height | s05 |
| `sprung_front_fraction` | - | - | front share | sprung weight on the front axle | s05 |
| `h2_mm` | mm | body | + CG above the roll axis | sprung CG height above the kinematic roll axis | s05 |
| `roll_gradient_deg_per_g` | deg/g | - | + right side down in a left turn | SUSPENSION roll gradient (body vs wheel centres, rigid tyres) W_s h₂/(K_f + K_r − W_s h₂); = roll_gradient_suspension_deg_per_g | s05 |
| `stiffness_margin` | - | - | > 1 stable | K_φ / (W_s h₂) | s05 |
| `tyre_rate_N_per_mm` | N/mm | - | positive | tyre vertical rate per tyre used for the with-tyres values (Setup sheet unless stated) | s05 |
| `k_phi_tyre_front_Nmm_per_rad` | N·mm/rad | - | positive | front tyre roll stiffness ½ k_t T² | s05 |
| `k_phi_tyre_rear_Nmm_per_rad` | N·mm/rad | - | positive | rear tyre roll stiffness ½ k_t T² | s05 |
| `k_phi_total_front_Nmm_per_rad` | N·mm/rad | - | positive | front roll stiffness including tyres: suspension (springs + ARB) in series with ½ k_t T² | s05 |
| `k_phi_total_rear_Nmm_per_rad` | N·mm/rad | - | positive | rear roll stiffness including tyres | s05 |
| `front_share_total_pct` | % | - | front share | front share of the roll stiffness including tyres | s05 |
| `roll_gradient_suspension_deg_per_g` | deg/g | - | + right side down in a left turn | suspension roll gradient (body vs wheel centres, rigid tyres) | s05 |
| `roll_gradient_series_deg_per_g` | deg/g | - | + right side down in a left turn | body roll vs ground, tyres in series with the elastic moment only (s05 printed form) | s05 |
| `roll_gradient_body_ground_deg_per_g` | deg/g | - | + right side down in a left turn | body roll vs ground: rigid chassis on compliant tyres, all load transfer through the tyres, pendulum term (D42) | s05 D42 |
| `suspension_roll_front_deg_per_g` | deg/g | - | + right side down | front suspension roll φ_s in the body-vs-ground solution | s05 D42 |
| `suspension_roll_rear_deg_per_g` | deg/g | - | + right side down | rear suspension roll φ_s in the body-vs-ground solution | s05 D42 |
| `lltd_front_pct` | % | - | front share | front share of the lateral load transfer, rigid tyres (s05 per-axle form; not the roll-stiffness split) | s05 |
| `lltd_front_tyres_pct` | % | - | front share | front share of the lateral load transfer on compliant tyres (D42) | s05 D42 |
| `k_phi_springs_front_Nmm_per_rad` | N·mm/rad | - | positive | front spring roll stiffness ½ k MR² T² (k_phi_front includes the ARB) | s05 |
| `k_phi_springs_rear_Nmm_per_rad` | N·mm/rad | - | positive | rear spring roll stiffness ½ k MR² T² | s05 |
| `k_phi_arb_front_Nmm_per_rad` | N·mm/rad | - | positive | front ARB roll stiffness K_bar R_A² T² (closed form at design) | s05 |
| `k_phi_arb_rear_Nmm_per_rad` | N·mm/rad | - | positive | rear ARB roll stiffness K_bar R_A² T² | s05 |
| `k_phi_arb_front_velocity_Nmm_per_rad` | N·mm/rad | - | positive | front ARB roll stiffness K_bar (dθ_tw/dφ)² from the vehicle roll solve | s05 |
| `k_phi_arb_rear_velocity_Nmm_per_rad` | N·mm/rad | - | positive | rear ARB roll stiffness K_bar (dθ_tw/dφ)² | s05 |
| `arb_twist_per_roll_front` | deg/deg | - | sign of the template lever angles | front bar twist per degree of body roll (Milliken's ARB linkage ratio) | s05 |
| `arb_twist_per_roll_rear` | deg/deg | - | sign of the template lever angles | rear bar twist per degree of body roll | s05 |
| `arb_rate_front_deg_per_mm` | deg/mm | body | + lever turns right-hand about J→B in bump | front ARB motion ratio R_A = dθ/dz_W, one-sided | s05 |
| `arb_rate_rear_deg_per_mm` | deg/mm | body | + lever turns right-hand about J→B in bump | rear ARB motion ratio R_A, one-sided | s05 |
| `arb_bar_front_Nm_per_deg` | N·m/deg | - | positive | front bar twist stiffness at the bar (end to end) | s05 |
| `arb_bar_rear_Nm_per_deg` | N·m/deg | - | positive | rear bar twist stiffness at the bar | s05 |
| `arb_wheel_rate_roll_front_N_per_mm` | N/mm | - | positive | front ARB wheel rate in pure roll 2 K_bar R_A² (0 in heave, half one-sided) | s05 s09 |
| `arb_wheel_rate_roll_rear_N_per_mm` | N/mm | - | positive | rear ARB wheel rate in pure roll | s05 s09 |

## Run-level channels (loads, clearance, tolerance, design)

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| `loads.bump_mm` | mm | body | + wheel up | wheel-centre bump of the load pose | s09 |
| `loads.rack_mm` | mm | body | + toward +y | rack travel of the load pose | s09 |
| `loads.tyre_Fx_N` | N | body | + forward on the tyre | tyre force x at the contact patch (vehicle frame of the side) | s09 |
| `loads.tyre_Fy_N` | N | body | + left on the tyre | tyre force y | s09 |
| `loads.tyre_Fz_N` | N | body | + up on the tyre | tyre vertical load | s09 |
| `loads.spring_force_compression_N` | N | - | + compression | spring/damper force | s09 |
| `loads.rack_force_N` | N | - | + along +rack axis on the rack | rack force | s09 |
| `loads.transmission_min_deg` | deg | - | 90 ideal, 0 toggle | smallest transmission angle at the pose | D36 |
| `loads.solved` | - | - | 1 = solved | load solve succeeded | s12 |
| `member.*.axial_N` | N | - | + tension | axial force of a two-force member (wishbone leg, tie rod, rod, damper) | s09 |
| `pickup.*.Fx_N` | N | chassis | force ON the chassis, + forward | pickup force x (truss idealisation unless stated) | s09 |
| `pickup.*.Fy_N` | N | chassis | force ON the chassis, + left | pickup force y | s09 |
| `pickup.*.Fz_N` | N | chassis | force ON the chassis, + up | pickup force z | s09 |
| `quantity.*` | see name | chassis | unit and sign in the name | a topology quantity of a load solve (parity phase): MacPherson strut_side_load_N (top-mount transverse force on the strut), strut_bending_moment_SL_Nmm (strut bending at the point SL: the knuckle clamp when SL is the clamp; spring coaxial), strut_side_load_{x,y,z}_N; axle spring_force_compression_<name>_N, leaf_windup_moment_Nmm, beam_twist_deg, beam_torsion_moment_Nmm, beam_bending_row_moment_Nmm (D48), propshaft_reaction_Nmm (m_x on a live axle, -sigma sum(T)/i), arb_droplink_left_N / arb_droplink_right_N (tension +) and arb_twist_deg of an axle file's bar | s09 |
| `arb.front_rate_deg_per_mm` | deg/mm | - | per option | front one-sided ARB motion ratio R_A | s05 s09 |
| `arb.front_twist_per_roll` | deg/deg | - | per option | front bar twist per degree of roll (closed form R_A T) | s05 s09 |
| `arb.front_k_bar_Nm_per_deg` | N·m/deg | - | per option | front bar twist stiffness sized for the option (at the bar) | s05 s09 |
| `arb.front_solid_od_mm` | mm | - | per option | front solid steel bar diameter for that stiffness | s05 s09 |
| `arb.front_tube_od_mm` | mm | - | per option | front tube outer diameter (ID/OD of the study) | s05 s09 |
| `arb.front_tube_id_mm` | mm | - | per option | front tube inner diameter | s05 s09 |
| `arb.front_active_length_mm` | mm | - | per option | front bar active length | s05 s09 |
| `arb.front_k_phi_arb_Nm_per_deg` | N·m/deg | - | per option | front ARB roll stiffness at the wheels K_bar R_A² T² (closed form) | s05 s09 |
| `arb.front_k_phi_arb_velocity_Nm_per_deg` | N·m/deg | - | per option | front ARB roll stiffness from the vehicle roll solve | s05 s09 |
| `arb.front_wheel_rate_roll_N_per_mm` | N/mm | - | per option | front ARB wheel rate in pure roll 2 K_bar R_A² | s05 s09 |
| `arb.front_wheel_rate_one_sided_N_per_mm` | N/mm | - | per option | front ARB wheel rate in one-sided bump K_bar R_A² | s05 s09 |
| `arb.front_transmission_design_deg` | deg | - | per option | front drop-link transmission angle at design | s05 s09 |
| `arb.front_transmission_min_deg` | deg | - | per option | front smallest drop-link transmission angle over the study travel | s05 s09 |
| `arb.front_lever_arm_mm` | mm | - | per option | front lever arm | s05 s09 |
| `arb.front_drop_link_length_mm` | mm | - | per option | front drop-link length | s05 s09 |
| `arb.front_drop_link_max_abs_N` | N | - | per option | front largest drop-link axial force over the load cases at their case poses | s05 s09 |
| `arb.rear_rate_deg_per_mm` | deg/mm | - | per option | rear one-sided ARB motion ratio R_A | s05 s09 |
| `arb.rear_twist_per_roll` | deg/deg | - | per option | rear bar twist per degree of roll (closed form R_A T) | s05 s09 |
| `arb.rear_k_bar_Nm_per_deg` | N·m/deg | - | per option | rear bar twist stiffness sized for the option (at the bar) | s05 s09 |
| `arb.rear_solid_od_mm` | mm | - | per option | rear solid steel bar diameter for that stiffness | s05 s09 |
| `arb.rear_tube_od_mm` | mm | - | per option | rear tube outer diameter (ID/OD of the study) | s05 s09 |
| `arb.rear_tube_id_mm` | mm | - | per option | rear tube inner diameter | s05 s09 |
| `arb.rear_active_length_mm` | mm | - | per option | rear bar active length | s05 s09 |
| `arb.rear_k_phi_arb_Nm_per_deg` | N·m/deg | - | per option | rear ARB roll stiffness at the wheels K_bar R_A² T² (closed form) | s05 s09 |
| `arb.rear_k_phi_arb_velocity_Nm_per_deg` | N·m/deg | - | per option | rear ARB roll stiffness from the vehicle roll solve | s05 s09 |
| `arb.rear_wheel_rate_roll_N_per_mm` | N/mm | - | per option | rear ARB wheel rate in pure roll 2 K_bar R_A² | s05 s09 |
| `arb.rear_wheel_rate_one_sided_N_per_mm` | N/mm | - | per option | rear ARB wheel rate in one-sided bump K_bar R_A² | s05 s09 |
| `arb.rear_transmission_design_deg` | deg | - | per option | rear drop-link transmission angle at design | s05 s09 |
| `arb.rear_transmission_min_deg` | deg | - | per option | rear smallest drop-link transmission angle over the study travel | s05 s09 |
| `arb.rear_lever_arm_mm` | mm | - | per option | rear lever arm | s05 s09 |
| `arb.rear_drop_link_length_mm` | mm | - | per option | rear drop-link length | s05 s09 |
| `arb.rear_drop_link_max_abs_N` | N | - | per option | rear largest drop-link axial force over the load cases at their case poses | s05 s09 |
| `arb.k_phi_front_Nm_per_deg` | N·m/deg | - | per option | front suspension roll stiffness (springs + ARB) | s05 |
| `arb.k_phi_rear_Nm_per_deg` | N·m/deg | - | per option | rear suspension roll stiffness (springs + ARB) | s05 |
| `arb.front_share_pct` | % | - | per option | front share of the suspension roll stiffness | s05 |
| `arb.front_share_total_pct` | % | - | per option | front share including tyres in series | s05 |
| `arb.roll_gradient_suspension_deg_per_g` | deg/g | - | per option | suspension roll gradient | s05 |
| `arb.roll_gradient_series_deg_per_g` | deg/g | - | per option | roll gradient, tyres in series (s05 form) | s05 |
| `arb.roll_gradient_body_ground_deg_per_g` | deg/g | - | per option | body roll vs ground, rigid chassis on tyres (D42) | s05 |
| `arb.lltd_front_pct` | % | - | per option | front LLTD, rigid tyres | s05 |
| `arb.lltd_front_tyres_pct` | % | - | per option | front LLTD on compliant tyres (D42) | s05 |
| `arb.target_front_Nm_per_deg` | N·m/deg | - | per option | front bar target at the wheels | s05 |
| `arb.target_rear_Nm_per_deg` | N·m/deg | - | per option | rear bar target at the wheels | s05 |
| `arb.spring_front_N_per_mm` | N/mm | - | per option | front spring rate of the option | s05 |
| `arb.spring_rear_N_per_mm` | N/mm | - | per option | rear spring rate of the option | s05 |
| `compliance.steer_fy_inboard_deg_per_kN` | deg/kN | body | + toe-in | compliance steer under 1 kN lateral force inboard at the contact point, wheel-centre height held | s09 |
| `compliance.camber_fy_inboard_deg_per_kN` | deg/kN | body | + camber top out | compliance camber under 1 kN lateral force inboard at the contact point | s09 |
| `compliance.wc_fy_inboard_x_mm_per_kN` | mm/kN | body | + along +x | wheel-centre deflection x under 1 kN lateral force inboard at the contact point | s09 |
| `compliance.wc_fy_inboard_y_mm_per_kN` | mm/kN | body | + along +y | wheel-centre deflection y under 1 kN lateral force inboard at the contact point | s09 |
| `compliance.wc_fy_inboard_z_mm_per_kN` | mm/kN | body | + along +z | wheel-centre deflection z under 1 kN lateral force inboard at the contact point | s09 |
| `compliance.share_fy_inboard_deg` | deg per unit load | - | as the compliance steer | share of each elastic element in the compliance steer under 1 kN lateral force inboard at the contact point (unit-load theorem) [axle, element] | s09 |
| `compliance.steer_fx_braking_deg_per_kN` | deg/kN | body | + toe-in | compliance steer under 1 kN braking force at the contact point (outboard brake), wheel-centre height held | s09 |
| `compliance.camber_fx_braking_deg_per_kN` | deg/kN | body | + camber top out | compliance camber under 1 kN braking force at the contact point (outboard brake) | s09 |
| `compliance.wc_fx_braking_x_mm_per_kN` | mm/kN | body | + along +x | wheel-centre deflection x under 1 kN braking force at the contact point (outboard brake) | s09 |
| `compliance.wc_fx_braking_y_mm_per_kN` | mm/kN | body | + along +y | wheel-centre deflection y under 1 kN braking force at the contact point (outboard brake) | s09 |
| `compliance.wc_fx_braking_z_mm_per_kN` | mm/kN | body | + along +z | wheel-centre deflection z under 1 kN braking force at the contact point (outboard brake) | s09 |
| `compliance.share_fx_braking_deg` | deg per unit load | - | as the compliance steer | share of each elastic element in the compliance steer under 1 kN braking force at the contact point (outboard brake) (unit-load theorem) [axle, element] | s09 |
| `compliance.steer_mz_deg_per_Nm` | deg/(N·m) | body | + toe-in | compliance steer under 1 N·m aligning moment, wheel-centre height held | s09 |
| `compliance.camber_mz_deg_per_Nm` | deg/(N·m) | body | + camber top out | compliance camber under 1 N·m aligning moment | s09 |
| `compliance.wc_mz_x_mm_per_Nm` | mm/(N·m) | body | + along +x | wheel-centre deflection x under 1 N·m aligning moment | s09 |
| `compliance.wc_mz_y_mm_per_Nm` | mm/(N·m) | body | + along +y | wheel-centre deflection y under 1 N·m aligning moment | s09 |
| `compliance.wc_mz_z_mm_per_Nm` | mm/(N·m) | body | + along +z | wheel-centre deflection z under 1 N·m aligning moment | s09 |
| `compliance.share_mz_deg` | deg per unit load | - | as the compliance steer | share of each elastic element in the compliance steer under 1 N·m aligning moment (unit-load theorem) [axle, element] | s09 |
| `compliance.required_fy_inboard_factor_alone` | - | - | ≤ 1 meets the target | factor by which each element alone must be stiffened to keep its share under the target (fy_inboard) [axle, element] | s09 |
| `compliance.required_fy_inboard_rate_N_per_mm` | N/mm | - | positive | current rate of each element [axle, element] | s09 |
| `compliance.required_fy_inboard_rate_alone_N_per_mm` | N/mm | - | positive | rate each element needs alone for the target (fy_inboard) [axle, element] | s09 |
| `compliance.required_fx_braking_factor_alone` | - | - | ≤ 1 meets the target | factor by which each element alone must be stiffened to keep its share under the target (fx_braking) [axle, element] | s09 |
| `compliance.required_fx_braking_rate_N_per_mm` | N/mm | - | positive | current rate of each element [axle, element] | s09 |
| `compliance.required_fx_braking_rate_alone_N_per_mm` | N/mm | - | positive | rate each element needs alone for the target (fx_braking) [axle, element] | s09 |
| `compliance.lateral_stiffness_patch_N_per_mm` | N/mm | - | positive | lateral stiffness at the contact point, wheel-centre height held | s09 |
| `compliance.curve_toe_kinematic_deg` | deg | body | s01 signs | rigid kinematic toe (+ toe-in) [axle, case corner, bump] | s09 |
| `compliance.curve_toe_total_deg` | deg | body | s01 signs | toe with the case load on the compliant corner [axle, case corner, bump] | s09 |
| `compliance.curve_camber_kinematic_deg` | deg | body | s01 signs | rigid kinematic camber (+ top out) [axle, case corner, bump] | s09 |
| `compliance.curve_camber_total_deg` | deg | body | s01 signs | camber with the case load on the compliant corner [axle, case corner, bump] | s09 |
| `clearance.min_mm` | mm | body | - overlap | minimum signed clearance over all pairs per grid point | D27 |
| `clearance.*` | mm | body | - overlap | signed clearance of one pair over bump × rack | D27 |
| `clearance.pair_min_mm` | mm | body | - overlap | minimum clearance of each pair over the grid | D27 |
| `clearance.pair_required_mm` | mm | - | positive | required clearance of each pair | D27 |
| `tolerance.nominal` | output units | - | as the output | nominal output [output, travel] | s07 |
| `tolerance.worst_case` | output units | - | half-width | worst-case interval half-width W = Σ|S|t | s07 s11 |
| `tolerance.rss` | output units | - | half-width | RSS half-width (±3σ only for measured scatter) | s07 s11 |
| `tolerance.sensitivity` | output units/mm | - | d output / d coordinate | S [output, travel, coordinate] | s07 |
| `tolerance.tolerance_mm` | mm | - | ± | coordinate tolerance t | s07 |
| `tolerance.mc_sample_std` | output units | - | magnitude | Monte Carlo standard deviation of the exact outputs | s07 |
| `tolerance.mc_linear_std` | output units | - | magnitude | linear-model standard deviation under the same sampling | s07 |
| `tolerance.mc_nonlinearity` | - | - | fraction of W | nonlinearity ratio of the Monte Carlo check | s07 |
| `tolerance.allocation_given_mm` | mm | - | ± | largest given tolerance per point | s07 |
| `tolerance.allocation_balanced_mm` | mm | - | ± | balanced allocation per point (max Σ log t) | s07 |
| `tolerance.allocation_alone_mm` | mm | - | ± | band-limited tolerance if only that point varied | s07 |
| `tolerance.allocation_scale` | - | - | factor | common scale λ that meets every band | s07 |
| `design.variable_before_mm` | mm | body | coordinate | design variable before (reference frame) | s08 |
| `design.variable_after_mm` | mm | body | coordinate | design variable after | s08 |
| `design.variable_lower_mm` | mm | body | coordinate | lower bound | s08 |
| `design.variable_upper_mm` | mm | body | coordinate | upper bound | s08 |
| `design.target_value` | target units | - | as the target | target value | s08 |
| `design.target_tolerance` | target units | - | positive | target tolerance (weight 1/tol) | s08 |
| `design.target_before` | target units | - | as the target | value before | s08 |
| `design.target_after` | target units | - | as the target | value after | s08 |
| `design.constraint_before` | constraint units | - | as the constraint | constraint value before | s08 |
| `design.constraint_after` | constraint units | - | as the constraint | constraint value after | s08 |
| `design.constraint_multiplier` | 1/constraint units | - | ≥ 0 active inequality | KKT multiplier | s08 |
| `design.output_before` | output units | - | as the output | reported output before | s08 |
| `design.output_after` | output units | - | as the output | reported output after | s08 |
| `design.objective` | - | - | ≥ 0 | objective f at the best local solution | s08 |
| `design.kkt_residual` | - | - | magnitude | independent KKT residual | s08 |
| `design.n_evaluations` | - | - | count | model evaluations | s08 |
| `diagnostics.measured` | finding units | - | as the finding (labels name the check) | measured value of each finding of the setup checker (NaN when not numeric); unit, threshold, why and remedies in meta.findings | suspkin.diagnostics |
| `diagnostics.severity` | - | - | 0 info, 1 warning, 2 critical | severity level of each finding | suspkin.diagnostics |
| `diagnostics.n_critical` | - | - | count | number of critical findings | suspkin.diagnostics |
| `diagnostics.n_warning` | - | - | count | number of warnings | suspkin.diagnostics |
| `diagnostics.n_info` | - | - | count | number of info findings | suspkin.diagnostics |
| `diagnostics.n_checks` | - | - | count | checks evaluated (per corner) | suspkin.diagnostics |
| `axle.heave_mm` | mm | body | + wheels up relative to the body (mean wheel-centre height) | axle heave from design | suspkin.topology.axle |
| `axle.roll_deg` | deg | body | + right side down (body roll, s01) | body roll relative to the axle | suspkin.topology.axle |
| `axle.camber_deg_L` | deg | body | + top out (physical, both wheels) | camber (left wheel) | suspkin.topology.axle |
| `axle.toe_deg_L` | deg | body | + toe-in (physical, both wheels) | toe (left wheel) | suspkin.topology.axle |
| `axle.wc_x_mm_L` | mm | body | + forward | wheel-centre x (left wheel) | suspkin.topology.axle |
| `axle.wc_y_mm_L` | mm | body | + left | wheel-centre y (left wheel) | suspkin.topology.axle |
| `axle.wc_z_mm_L` | mm | body | + up | wheel-centre z (left wheel) | suspkin.topology.axle |
| `axle.half_track_change_mm_L` | mm | body | + outward | half-track change at the disc contact point (left wheel) | suspkin.topology.axle |
| `axle.wheel_recession_mm_L` | mm | body | + rearward | wheel-centre recession (left wheel) | suspkin.topology.axle |
| `axle.bump_camber_deg_per_m_L` | deg/m | body | + camber gain toward top out in bump | single-wheel bump camber (the other wheel held) (left wheel) | suspkin.topology.axle |
| `axle.bump_steer_deg_per_m_L` | deg/m | body | + toe-in in bump | single-wheel bump steer (the other wheel held) (left wheel) | suspkin.topology.axle |
| `axle.svic_x_mm_L` | mm | body | + forward | side-view instant centre x (heave column) (left wheel) | suspkin.topology.axle |
| `axle.svic_z_mm_L` | mm | body | + up | side-view instant centre z (heave column) (left wheel) | suspkin.topology.axle |
| `axle.anti_driving_pct_L` | % | body | 100 % = no pitch from the tractive force | anti-squat (rear) / anti-lift (front), solid-axle drive (left wheel) | suspkin.topology.axle |
| `axle.anti_braking_pct_L` | % | body | 100 % = no pitch from the brake force | anti-dive (front) / anti-lift (rear) (left wheel) | suspkin.topology.axle |
| `axle.spring_length_mm_L` | mm | body | length | spring/damper length (left wheel) | suspkin.topology.axle |
| `axle.spring_mr_single_wheel_L` | - | - | + spring shortens when this wheel bumps | spring motion ratio, single-wheel bump (left wheel) | suspkin.topology.axle |
| `axle.spring_mr_heave_L` | - | - | + spring shortens in heave | spring motion ratio in heave (left wheel) | suspkin.topology.axle |
| `axle.steer_deg_L` | deg | body | + left turn (yaw sense, s04) | steered solid axle: steer angle from design (left wheel) | suspkin.topology.axle |
| `axle.camber_deg_R` | deg | body | + top out (physical, both wheels) | camber (right wheel) | suspkin.topology.axle |
| `axle.toe_deg_R` | deg | body | + toe-in (physical, both wheels) | toe (right wheel) | suspkin.topology.axle |
| `axle.wc_x_mm_R` | mm | body | + forward | wheel-centre x (right wheel) | suspkin.topology.axle |
| `axle.wc_y_mm_R` | mm | body | + left | wheel-centre y (right wheel) | suspkin.topology.axle |
| `axle.wc_z_mm_R` | mm | body | + up | wheel-centre z (right wheel) | suspkin.topology.axle |
| `axle.half_track_change_mm_R` | mm | body | + outward | half-track change at the disc contact point (right wheel) | suspkin.topology.axle |
| `axle.wheel_recession_mm_R` | mm | body | + rearward | wheel-centre recession (right wheel) | suspkin.topology.axle |
| `axle.bump_camber_deg_per_m_R` | deg/m | body | + camber gain toward top out in bump | single-wheel bump camber (the other wheel held) (right wheel) | suspkin.topology.axle |
| `axle.bump_steer_deg_per_m_R` | deg/m | body | + toe-in in bump | single-wheel bump steer (the other wheel held) (right wheel) | suspkin.topology.axle |
| `axle.svic_x_mm_R` | mm | body | + forward | side-view instant centre x (heave column) (right wheel) | suspkin.topology.axle |
| `axle.svic_z_mm_R` | mm | body | + up | side-view instant centre z (heave column) (right wheel) | suspkin.topology.axle |
| `axle.anti_driving_pct_R` | % | body | 100 % = no pitch from the tractive force | anti-squat (rear) / anti-lift (front), solid-axle drive (right wheel) | suspkin.topology.axle |
| `axle.anti_braking_pct_R` | % | body | 100 % = no pitch from the brake force | anti-dive (front) / anti-lift (rear) (right wheel) | suspkin.topology.axle |
| `axle.spring_length_mm_R` | mm | body | length | spring/damper length (right wheel) | suspkin.topology.axle |
| `axle.spring_mr_single_wheel_R` | - | - | + spring shortens when this wheel bumps | spring motion ratio, single-wheel bump (right wheel) | suspkin.topology.axle |
| `axle.spring_mr_heave_R` | - | - | + spring shortens in heave | spring motion ratio in heave (right wheel) | suspkin.topology.axle |
| `axle.steer_deg_R` | deg | body | + left turn (yaw sense, s04) | steered solid axle: steer angle from design (right wheel) | suspkin.topology.axle |
| `axle.axle_roll_deg` | deg | body | + right-hand about +x (left side up) | axle roll relative to the body (Dixon R = Rz Rx Ry) | suspkin.topology.axle |
| `axle.axle_steer_deg` | deg | body | + axle points left (yaw +z) | axle steer relative to the body | suspkin.topology.axle |
| `axle.axle_pitch_deg` | deg | body | + right-hand about +y | axle pitch (wind-up) relative to the body | suspkin.topology.axle |
| `axle.axle_sway_mm` | mm | body | + left | axle-centre lateral displacement | suspkin.topology.axle |
| `axle.axle_surge_mm` | mm | body | + forward | axle-centre longitudinal displacement | suspkin.topology.axle |
| `axle.roll_centre_y_mm` | mm | body | + left | roll centre: instant roll axis at the axle plane, y | suspkin.topology.axle |
| `axle.roll_centre_z_mm` | mm | body | + up | roll centre: instant roll axis at the axle plane, height (Gillespie construction) | suspkin.topology.axle |
| `axle.roll_axis_inclination_deg` | deg | body | + axis rises forward | side-view inclination of the instant roll axis | suspkin.topology.axle |
| `axle.roll_scrub_height_mm` | mm | body | + up | Dixon's roll-velocity RC height: mean lateral contact-point scrub per rad of roll | suspkin.topology.axle |
| `axle.roll_steer_deg_per_deg` | deg/deg | body | + axle steers left per degree of body roll (right side down) | axle roll steer | suspkin.topology.axle |
| `axle.roll_camber_deg_per_deg` | deg/deg | body | + left camber toward top out per degree of body roll | roll camber (body frame) | suspkin.topology.axle |
| `axle.track_change_mm` | mm | body | + wider | track change at the contact points | suspkin.topology.axle |
| `axle.beam_twist_deg` | deg | body | relative rotation of the halves about y | twist-beam twist | suspkin.topology.axle |
| `axle.krc_y_mm` | mm | body | + left | twist beam: kinematic RC of the two swing-arm lines, y (s03) | suspkin.topology.axle |
| `axle.krc_z_mm` | mm | body | + up | twist beam: kinematic RC height (s03) | suspkin.topology.axle |
| `axle.steer_travel_mm` | mm | - | + along the drag-link axis | steered solid axle: drag-link chassis-end travel | suspkin.topology.axle |
| `axle.ackermann_pct` | % | - | 100 = Ackermann, 0 = parallel, < 0 anti | steered solid axle: s04 % Ackermann | suspkin.topology.axle |
| `axle.steer_axis_track_mm` | mm | body | length | steered solid axle: distance between the kingpin ground intercepts | suspkin.topology.axle |

406 channels.

## Ground clearance (`suspkin.ground`, docs/clearance.md)

| Name | Unit | Frame | Positive means | Description | Ref |
|---|---|---|---|---|---|
| static height of a clearance point | mm | ground | + above the ground | n0·r − d0 over the design plane, with the driver, loaded radius | docs/clearance.md |
| envelope height (point x condition) | mm | ground | + above the ground | the point's distance to the support plane under the four tyres at the condition's travel limits | docs/clearance.md |
| `ground_clearance_<id>` (simulation) | mm | road | + above the road | the point's height above the road under it, static plus the run's change | docs/clearance.md |
| `ground_clearance_min` (simulation) | mm | road | + above the road | the lowest clearance point at each sample | docs/clearance.md |
| `ride_height_abs_front`, `ride_height_abs_rear` (simulation) | mm | road | + above the road | the floor points that give the ride heights, absolute | docs/clearance.md |
