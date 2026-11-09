# Tolerance stack-up: ULM019 front

Corner FL; 45 toleranced coordinates on 15 points; design parameter set (s07); tolerances treated as intervals (s11).

Assumptions (replace with the team's values):

- CNC-machined parts (upright ball-joint and steering-arm seats, hub, rocker eyes): +-0.5 mm per coordinate
- Welded chassis tabs and brackets (wishbone, rack, rocker-pivot and damper mounts; pushrod tab on the wishbone): +-1.0 mm per coordinate
- Allowed bands: bump steer, toe at +-25 mm wheel travel within +-0.1 deg; camber gain at design within +-1 deg/m
- Design parameter set (s07): a point error moves the point at ride height and the links follow; static toe and camber are reset at alignment

Default ±1 mm; classes cnc ±0.5 mm, welded ±1 mm.

| point | sheet id | class | ±t x / y / z (mm) |
|---|---|---|---|
| LF | F04 | welded | 1 / 1 / 1 |
| LR | F05 | welded | 1 / 1 / 1 |
| UF | F07 | welded | 1 / 1 / 1 |
| UR | F08 | welded | 1 / 1 / 1 |
| LBJ | F06 | cnc | 0.5 / 0.5 / 0.5 |
| UBJ | F09 | cnc | 0.5 / 0.5 / 0.5 |
| TRO | F11 | cnc | 0.5 / 0.5 / 0.5 |
| TRI | F10 | welded | 1 / 1 / 1 |
| WC | F01 | cnc | 0.5 / 0.5 / 0.5 |
| PO | F13 | welded | 1 / 1 / 1 |
| PI | F14 | cnc | 0.5 / 0.5 / 0.5 |
| RA1 | F15 | welded | 1 / 1 / 1 |
| RA2 | F16 | welded | 1 / 1 / 1 |
| RD | F17 | cnc | 0.5 / 0.5 / 0.5 |
| DC | F18 | welded | 1 / 1 / 1 |

## First-order interval at each travel point

W = Σ|S|t is the worst-case half-width; RSS = √Σ(St)² (valid only for measured independent scatter).
Monte Carlo: 2000 samples inside the box, 0 failed to assemble; 'nonlin' = max |exact − linear| / W over the samples and the two worst-case vertices; flag at 0.05.

| output | travel | nominal | W (±) | RSS (±) | MC range | σ MC / σ lin | mean shift | nonlin | flag |
|---|---|---|---|---|---|---|---|---|---|
| toe_deg (deg) | wheel_centre_z=-25 | -0.243115 | 0.2454 | 0.1012 | [-0.1787, 0.1679] | 0.06048 / 0.05842 | 0.000126 | 0.0248 |  |
| toe_deg (deg) | design | -0.27 | 3.618e-10 | 1.658e-10 | [-8.016e-14, 1.325e-13] | 3.085e-14 / 9.573e-11 | 2.31e-14 | 0 |  |
| toe_deg (deg) | wheel_centre_z=+25 | 0.00490379 | 0.2344 | 0.09722 | [-0.163, 0.1756] | 0.05809 / 0.05613 | 0.000149 | 0.0175 |  |
| bump_steer_deg_per_m (deg/m) | wheel_centre_z=-25 | -6.88578 | 10.47 | 4.156 | [-6.82, 7.333] | 2.485 / 2.4 | -0.011 | 0.0239 |  |
| bump_steer_deg_per_m (deg/m) | design | 4.83037 | 9.431 | 3.958 | [-6.614, 7.047] | 2.366 / 2.285 | 0.000682 | 0.0195 |  |
| bump_steer_deg_per_m (deg/m) | wheel_centre_z=+25 | 17.326 | 9.688 | 3.834 | [-6.424, 7] | 2.29 / 2.214 | 0.0111 | 0.0162 |  |
| camber_deg (deg) | wheel_centre_z=-25 | -1.70979 | 0.08079 | 0.03087 | [-0.05114, 0.0552] | 0.01788 / 0.01782 | 0.000597 | 0.0128 |  |
| camber_deg (deg) | design | -1.87 | 5.751e-11 | 2.891e-11 | [-6.528e-14, 6.506e-14] | 4.007e-14 / 1.669e-11 | -7.32e-16 | 0 |  |
| camber_deg (deg) | wheel_centre_z=+25 | -2.30114 | 0.07923 | 0.02981 | [-0.05317, 0.04891] | 0.01726 / 0.01721 | -0.000519 | 0.00751 |  |
| bump_camber_deg_per_m (deg/m) | wheel_centre_z=-25 | -0.935945 | 3.5 | 1.274 | [-2.295, 2.161] | 0.7387 / 0.7358 | -0.0259 | 0.0137 |  |
| bump_camber_deg_per_m (deg/m) | design | -11.8236 | 3.103 | 1.206 | [-2.157, 1.946] | 0.6982 / 0.6962 | -0.0221 | 0.00841 |  |
| bump_camber_deg_per_m (deg/m) | wheel_centre_z=+25 | -22.7278 | 3.298 | 1.188 | [-2.106, 1.975] | 0.6875 / 0.6859 | -0.0195 | 0.0077 |  |
| krc_height_mm (mm) | wheel_centre_z=-25 | 32.7063 | 7.683 | 2.532 | [-4.521, 4.796] | 1.475 / 1.462 | 0.044 | 0.0139 |  |
| krc_height_mm (mm) | design | 28.9834 | 7.042 | 2.478 | [-4.577, 4.676] | 1.437 / 1.431 | 0.0349 | 0.0088 |  |
| krc_height_mm (mm) | wheel_centre_z=+25 | 26.29 | 7.501 | 2.484 | [-4.675, 4.775] | 1.436 / 1.434 | 0.0273 | 0.009 |  |
| motion_ratio (-) | wheel_centre_z=-25 | 1.0298 | 0.08146 | 0.02788 | [-0.04722, 0.04912] | 0.01625 / 0.0161 | 0.000312 | 0.156 | 2nd order |
| motion_ratio (-) | design | 1.06617 | 0.06518 | 0.02636 | [-0.04149, 0.04045] | 0.0153 / 0.01522 | 0.000166 | 0.0533 | 2nd order |
| motion_ratio (-) | wheel_centre_z=+25 | 1.05712 | 0.07124 | 0.02415 | [-0.04036, 0.04446] | 0.01394 / 0.01394 | -0.000179 | 0.0941 | 2nd order |

## Ranked contributors (share of the worst-case band, at the travel point where it is widest)

- **toe_deg** at wheel_centre_z=-25 (W = ±0.2454): TRI (F10) 31.3 % (z); LR (F05) 17.9 % (z); TRO (F11) 15.1 % (z); LBJ (F06) 14.1 % (z); LF (F04) 11.4 % (z)
- **bump_steer_deg_per_m** at wheel_centre_z=-25 (W = ±10.47): TRI (F10) 30.6 % (z); LR (F05) 18.2 % (z); TRO (F11) 15.8 % (z); LBJ (F06) 14.8 % (z); LF (F04) 10.6 % (z)
- **camber_deg** at wheel_centre_z=-25 (W = ±0.08079): UR (F08) 21.3 % (z); UBJ (F09) 19.7 % (z); UF (F07) 19.2 % (z); LR (F05) 11.9 % (z); LBJ (F06) 10.3 % (z)
- **bump_camber_deg_per_m** at wheel_centre_z=-25 (W = ±3.5): UR (F08) 21.2 % (z); UBJ (F09) 20.4 % (z); UF (F07) 18.8 % (z); LR (F05) 11.7 % (z); LBJ (F06) 10.6 % (z)
- **krc_height_mm** at wheel_centre_z=-25 (W = ±7.683): LR (F05) 18.8 % (z); LBJ (F06) 17.0 % (z); LF (F04) 14.1 % (z); UR (F08) 11.9 % (z); UBJ (F09) 11.3 % (z)
- **motion_ratio** at wheel_centre_z=-25 (W = ±0.08146): RA1 (F15) 37.1 % (y); PI (F14) 25.1 % (z); RD (F17) 13.0 % (z); PO (F13) 11.3 % (y); UBJ (F09) 3.6 % (y)

## Tolerance allocation for the allowed bands

Bands: toe_deg at wheel_centre_z=-25 within ±0.1; toe_deg at wheel_centre_z=+25 within ±0.1; bump_camber_deg_per_m at design within ±1

Band usage at the given tolerances: max W/B = 3.1. A common scale λ = 0.322 on every given tolerance meets every band.

Balanced allocation (optimal): maximise Σ log t_p with t in [0.05, 2] mm, so each point's tolerance is inversely proportional to its priced sensitivity.

| point | sheet id | given ± (mm) | λ·given | balanced ± (mm) | alone ± (mm) |
|---|---|---|---|---|---|
| LF | F04 | 1 | 0.322 | 0.437 | 3.47 |
| LR | F05 | 1 | 0.322 | 0.32 | 2.27 |
| UF | F07 | 1 | 0.322 | 0.275 | 1.66 |
| UR | F08 | 1 | 0.322 | 0.265 | 1.51 |
| LBJ | F06 | 0.5 | 0.161 | 0.193 | 1.44 |
| UBJ | F09 | 0.5 | 0.161 | 0.139 | 0.814 |
| TRO | F11 | 0.5 | 0.161 | 0.362 | 1.35 |
| TRI | F10 | 1 | 0.322 | 0.348 | 1.3 |
| WC | F01 | 0.5 | 0.161 | 2 | 409 |
| PO | F13 | 1 | 0.322 | 2 | inf |
| PI | F14 | 0.5 | 0.161 | 2 | inf |
| RA1 | F15 | 1 | 0.322 | 2 | inf |
| RA2 | F16 | 1 | 0.322 | 2 | inf |
| RD | F17 | 0.5 | 0.161 | 2 | inf |
| DC | F18 | 1 | 0.322 | 2 | inf |

'alone' = the tolerance at which that point alone would use the whole tightest band.
