# Tolerance stack-up: ULM019 rear

Corner RL; 45 toleranced coordinates on 15 points; design parameter set (s07); tolerances treated as intervals (s11).

Assumptions (replace with the team's values):

- CNC-machined parts (upright ball-joint and steering-arm seats, hub, rocker eyes): +-0.5 mm per coordinate
- Welded chassis tabs and brackets (wishbone, toe-link, rocker-pivot and damper mounts; pushrod tab on the wishbone): +-1.0 mm per coordinate
- Allowed bands: bump steer, toe at +-25 mm wheel travel within +-0.1 deg; camber gain at design within +-1 deg/m
- Design parameter set (s07): a point error moves the point at ride height and the links follow; static toe and camber are reset at alignment

Default ±1 mm; classes cnc ±0.5 mm, welded ±1 mm.

| point | sheet id | class | ±t x / y / z (mm) |
|---|---|---|---|
| LF | R04 | welded | 1 / 1 / 1 |
| LR | R05 | welded | 1 / 1 / 1 |
| UF | R07 | welded | 1 / 1 / 1 |
| UR | R08 | welded | 1 / 1 / 1 |
| LBJ | R06 | cnc | 0.5 / 0.5 / 0.5 |
| UBJ | R09 | cnc | 0.5 / 0.5 / 0.5 |
| TRO | R11 | cnc | 0.5 / 0.5 / 0.5 |
| TRI | R10 | welded | 1 / 1 / 1 |
| WC | R01 | cnc | 0.5 / 0.5 / 0.5 |
| PO | R12 | welded | 1 / 1 / 1 |
| PI | R13 | cnc | 0.5 / 0.5 / 0.5 |
| RA1 | R14 | welded | 1 / 1 / 1 |
| RA2 | R15 | welded | 1 / 1 / 1 |
| RD | R16 | cnc | 0.5 / 0.5 / 0.5 |
| DC | R17 | welded | 1 / 1 / 1 |

## First-order interval at each travel point

W = Σ|S|t is the worst-case half-width; RSS = √Σ(St)² (valid only for measured independent scatter).
Monte Carlo: 2000 samples inside the box, 0 failed to assemble; 'nonlin' = max |exact − linear| / W over the samples and the two worst-case vertices; flag at 0.05.

| output | travel | nominal | W (±) | RSS (±) | MC range | σ MC / σ lin | mean shift | nonlin | flag |
|---|---|---|---|---|---|---|---|---|---|
| toe_deg (deg) | wheel_centre_z=-25 | -0.345493 | 0.275 | 0.1223 | [-0.1993, 0.2103] | 0.07135 / 0.0706 | -0.00179 | 0.0124 |  |
| toe_deg (deg) | design | 0.06 | 1.305e-10 | 1.303e-10 | [-2.607e-13, 2.607e-13] | 4.515e-14 / 7.524e-11 | -1.3e-15 | 0 |  |
| toe_deg (deg) | wheel_centre_z=+25 | 0.43387 | 0.289 | 0.1246 | [-0.2054, 0.2173] | 0.07268 / 0.07194 | 0.00179 | 0.0126 |  |
| bump_steer_deg_per_m (deg/m) | wheel_centre_z=-25 | 17.023 | 11.92 | 4.936 | [-8.805, 8.084] | 2.88 / 2.85 | 0.0718 | 0.0125 |  |
| bump_steer_deg_per_m (deg/m) | design | 15.5022 | 10.73 | 4.899 | [-8.061, 8.224] | 2.858 / 2.828 | 0.0714 | 0.00934 |  |
| bump_steer_deg_per_m (deg/m) | wheel_centre_z=+25 | 14.4947 | 12.49 | 5.122 | [-8.805, 9.217] | 2.986 / 2.957 | 0.072 | 0.015 |  |
| camber_deg (deg) | wheel_centre_z=-25 | -1.02738 | 0.1025 | 0.04493 | [-0.07384, 0.07229] | 0.0263 / 0.02594 | 0.000967 | 0.0166 |  |
| camber_deg (deg) | design | -1.6 | 4.896e-11 | 2.731e-11 | [-6.528e-14, 6.506e-14] | 2.303e-14 / 1.577e-11 | -1.26e-15 | 0 |  |
| camber_deg (deg) | wheel_centre_z=+25 | -2.22934 | 0.1003 | 0.04349 | [-0.06852, 0.0701] | 0.02549 / 0.02511 | -0.00083 | 0.00923 |  |
| bump_camber_deg_per_m (deg/m) | wheel_centre_z=-25 | -22.025 | 4.34 | 1.85 | [-2.997, 3.154] | 1.083 / 1.068 | -0.0418 | 0.0168 |  |
| bump_camber_deg_per_m (deg/m) | design | -23.9044 | 3.993 | 1.759 | [-2.802, 2.808] | 1.03 / 1.015 | -0.0358 | 0.00917 |  |
| bump_camber_deg_per_m (deg/m) | wheel_centre_z=+25 | -26.5968 | 4.223 | 1.733 | [-2.692, 2.834] | 1.016 / 1.001 | -0.0307 | 0.0126 |  |
| krc_height_mm (mm) | wheel_centre_z=-25 | 92.1147 | 10.04 | 4.505 | [-6.779, 6.292] | 2.643 / 2.601 | 0.0743 | 0.018 |  |
| krc_height_mm (mm) | design | 58.7606 | 9.446 | 4.514 | [-6.561, 6.378] | 2.653 / 2.606 | 0.0643 | 0.0127 |  |
| krc_height_mm (mm) | wheel_centre_z=+25 | 26.8716 | 9.977 | 4.64 | [-6.922, 6.982] | 2.732 / 2.679 | 0.0549 | 0.0175 |  |
| motion_ratio (-) | wheel_centre_z=-25 | 0.918841 | 0.08311 | 0.02947 | [-0.04817, 0.04856] | 0.01722 / 0.01702 | 0.00029 | 0.155 | 2nd order |
| motion_ratio (-) | design | 0.97593 | 0.07024 | 0.02918 | [-0.04422, 0.04217] | 0.01693 / 0.01685 | 0.000205 | 0.0389 |  |
| motion_ratio (-) | wheel_centre_z=+25 | 1.01226 | 0.07999 | 0.02971 | [-0.05091, 0.05192] | 0.01707 / 0.01715 | 2.65e-05 | 0.0638 | 2nd order |

## Ranked contributors (share of the worst-case band, at the travel point where it is widest)

- **toe_deg** at wheel_centre_z=+25 (W = ±0.289): TRI (R10) 34.0 % (z); UR (R08) 29.0 % (z); UBJ (R09) 14.8 % (z); TRO (R11) 14.3 % (z); UF (R07) 6.0 % (z)
- **bump_steer_deg_per_m** at wheel_centre_z=+25 (W = ±12.49): TRI (R10) 33.5 % (z); UR (R08) 29.7 % (z); UBJ (R09) 14.4 % (z); TRO (R11) 14.0 % (z); UF (R07) 4.9 % (z)
- **camber_deg** at wheel_centre_z=-25 (W = ±0.1025): LR (R05) 33.2 % (z); UR (R08) 29.2 % (z); LBJ (R06) 15.0 % (z); UBJ (R09) 12.2 % (z); TRI (R10) 5.4 % (z)
- **bump_camber_deg_per_m** at wheel_centre_z=-25 (W = ±4.34): LR (R05) 33.4 % (z); UR (R08) 29.9 % (z); LBJ (R06) 15.1 % (z); UBJ (R09) 12.7 % (z); TRI (R10) 4.5 % (z)
- **krc_height_mm** at wheel_centre_z=-25 (W = ±10.04): LR (R05) 46.2 % (z); LBJ (R06) 20.7 % (z); TRI (R10) 9.2 % (z); UR (R08) 8.1 % (z); WC (R01) 5.1 % (z)
- **motion_ratio** at wheel_centre_z=-25 (W = ±0.08311): RA1 (R14) 39.1 % (y); PI (R13) 21.0 % (z); RD (R16) 12.8 % (z); PO (R12) 11.5 % (y); UR (R08) 5.0 % (z)

## Tolerance allocation for the allowed bands

Bands: toe_deg at wheel_centre_z=-25 within ±0.1; toe_deg at wheel_centre_z=+25 within ±0.1; bump_camber_deg_per_m at design within ±1

Band usage at the given tolerances: max W/B = 3.99. A common scale λ = 0.25 on every given tolerance meets every band.

Balanced allocation (optimal): maximise Σ log t_p with t in [0.05, 2] mm, so each point's tolerance is inversely proportional to its priced sensitivity.

| point | sheet id | given ± (mm) | λ·given | balanced ± (mm) | alone ± (mm) |
|---|---|---|---|---|---|
| LF | R04 | 1 | 0.25 | 2 | 15.1 |
| LR | R05 | 1 | 0.25 | 0.143 | 0.785 |
| UF | R07 | 1 | 0.25 | 1.15 | 4.55 |
| UR | R08 | 1 | 0.25 | 0.121 | 0.853 |
| LBJ | R06 | 0.5 | 0.125 | 0.16 | 0.869 |
| UBJ | R09 | 0.5 | 0.125 | 0.136 | 1.03 |
| TRO | R11 | 0.5 | 0.125 | 0.301 | 1.21 |
| TRI | R10 | 1 | 0.25 | 0.254 | 1.02 |
| WC | R01 | 0.5 | 0.125 | 2 | 49.8 |
| PO | R12 | 1 | 0.25 | 2 | inf |
| PI | R13 | 0.5 | 0.125 | 2 | inf |
| RA1 | R14 | 1 | 0.25 | 2 | inf |
| RA2 | R15 | 1 | 0.25 | 2 | inf |
| RD | R16 | 0.5 | 0.125 | 2 | inf |
| DC | R17 | 1 | 0.25 | 2 | inf |

'alone' = the tolerance at which that point alone would use the whole tightest band.
