# Clearance check: current car (ulm019_front.yaml)

- tool: suspkin 0.4.0
- input: /home/claude/fs-vehicle-dynamics/suspkin/data/ulm019_front.yaml
- input_sha256: 2c5287c4bbe9f3b49c7e6b758db5b99867ad5ce47e29980b452f7b9732a7e879
- envelope: /home/claude/fs-vehicle-dynamics/suspkin/studies/ulm019_envelope.yaml
- corner: FL
- grid: bump -20..+30 (11), rack -30..+30 (13)
- conventions: ISO 8855 reference frame (x fwd, y left, z up), mm, left-wheel template; clearance signed, negative = overlap

Assumptions (replace with drawings):

- links (capsule diameters): wishbone tube 19 mm, tie rod 16 mm, pushrod 16 mm; damper body not checked
- rod ends: 22 mm spheres at F11 (TRO), F10 (TRI), F13 (PO) and F14 (PI)
- rim: 13 in, inner radius 161 mm under the bead seats (330.2 mm bead-seat diameter less a 4 mm wall), barrel inner radius 150 mm, 177.8 mm (7 in) between bead seats, 12 mm flanges, 20 mm bead seats, 10 mm taper, rim centre plane through the wheel centre F01
- caliper: not modelled (no drawing); brake disc and hub not modelled
- required clearance: 5 mm to the rim, 3 mm between links (packaging practice, not a rule)
- a pushrod end on its wishbone is trimmed 30 mm (the bracket is part of the wishbone)
- grid: wheel-centre bump -20 ... +30 mm (inside the stated damper travel -20.6 / +33.3 mm), rack -30 ... +30 mm

**4 clash(es), 4 pair(s) below the required clearance** over bump -20 … +30 mm × rack -30 … +30 mm (some grid points did not solve; see the map).

| pair | min clearance (mm) | required (mm) | verdict | at bump (mm) | at rack (mm) | closest point on first (x, y, z mm) | on second |
|---|---|---|---|---|---|---|---|
| pushrod~rim | -8.87 | 5 | CLASH | -20 | -25 | (-13.5, 482.2, 368.1) | (-8.1, 475.2, 368.2) |
| lower_rear~rim | -3.16 | 5 | CLASH | +30 | -25 | (-46.6, 446.8, 137.9) | (-44.1, 445.7, 139.6) |
| lower_front~rim | -3.16 | 5 | CLASH | +30 | +30 | (67.7, 457.6, 137.3) | (65.3, 456.2, 138.7) |
| upper_rear~rim | -1.70 | 5 | CLASH | -20 | -25 | (-65.7, 431.3, 315.3) | (-64.2, 430.7, 314.7) |
| lower_rear~rod_end_TRO | 6.74 | 3 | ok | -20 | -25 | (-17.9, 501.9, 114.7) | (-18.6, 502.7, 121.4) |
| lower_rear~tie_rod | 9.00 | 3 | ok | -20 | -15 | (-39.2, 443.4, 118.7) | (-39.0, 444.0, 127.7) |
| upper_front~rim | 11.29 | 5 | ok | -20 | +30 | (57.3, 436.0, 315.2) | (66.1, 440.4, 320.9) |
| rod_end_PO~rim | 24.54 | 5 | ok | -20 | -25 | (-12.1, 507.9, 339.4) | (-25.4, 514.9, 358.9) |
| tie_rod~rim | 30.02 | 5 | ok | +30 | -25 | (-32.9, 432.4, 172.1) | (-57.7, 435.4, 155.4) |
| upper_rear~pushrod | 34.76 | 3 | ok | -20 | +30 | (-26.9, 491.7, 314.5) | (-11.3, 487.6, 345.3) |
| lower_front~rod_end_TRO | 35.55 | 3 | ok | -20 | -25 | (16.3, 520.9, 108.4) | (-11.4, 508.1, 126.6) |
| upper_front~pushrod | 37.94 | 3 | ok | -20 | +30 | (15.9, 494.6, 313.8) | (-3.6, 488.0, 345.7) |
| lower_front~tie_rod | 38.55 | 3 | ok | -20 | -25 | (16.3, 520.9, 108.4) | (-13.7, 507.0, 128.1) |
| rod_end_TRO~rim | 43.75 | 5 | ok | +25 | -25 | (-25.7, 502.8, 166.9) | (-47.0, 496.1, 129.2) |
| lower_rear~rod_end_TRI | 68.69 | 3 | ok | +30 | +30 | (-119.2, 214.1, 130.9) | (-59.3, 189.4, 153.7) |
| rod_end_PI~rim | 137.27 | 5 | ok | -20 | -25 | (-31.9, 285.6, 626.1) | (-116.4, 393.8, 624.7) |
| upper_rear~tie_rod | 140.86 | 3 | ok | +30 | +0 | (-81.7, 362.8, 314.6) | (-50.6, 370.5, 177.4) |
| upper_rear~rod_end_TRO | 143.22 | 3 | ok | +30 | -25 | (-33.2, 485.6, 333.7) | (-21.5, 502.9, 192.0) |
| upper_front~rod_end_TRO | 148.48 | 3 | ok | +30 | -25 | (17.4, 497.6, 335.9) | (-18.0, 503.8, 191.8) |
| upper_front~tie_rod | 151.48 | 3 | ok | +30 | -25 | (17.4, 497.6, 335.9) | (-18.7, 503.9, 188.9) |
| lower_rear~upper_rear | 164.72 | 3 | ok | +30 | -25 | (-83.9, 330.7, 144.8) | (-98.2, 325.3, 308.8) |
| lower_front~upper_front | 164.95 | 3 | ok | +30 | -25 | (114.8, 344.7, 145.7) | (99.9, 326.1, 308.9) |
| tie_rod~rod_end_PO | 169.39 | 3 | ok | +30 | -25 | (-20.0, 503.9, 189.1) | (-7.1, 498.3, 357.9) |
| pushrod~rod_end_TRO | 169.39 | 3 | ok | +30 | -25 | (-6.8, 498.2, 360.9) | (-19.8, 503.8, 192.1) |
| tie_rod~pushrod | 172.39 | 3 | ok | +30 | -25 | (-20.0, 503.9, 189.1) | (-6.8, 498.2, 360.9) |
| lower_rear~upper_front | 181.35 | 3 | ok | +30 | -25 | (-4.8, 527.9, 158.0) | (13.9, 508.6, 337.3) |
| lower_front~upper_rear | 183.75 | 3 | ok | +30 | -25 | (5.3, 557.7, 160.0) | (-12.2, 536.6, 341.7) |
| upper_rear~rod_end_TRI | 198.19 | 3 | ok | -20 | +30 | (-96.9, 318.9, 311.3) | (-52.2, 192.4, 165.4) |
| lower_rear~rod_end_PO | 201.43 | 3 | ok | +30 | -25 | (-11.1, 514.0, 157.1) | (-6.5, 498.8, 357.9) |
| lower_front~rod_end_TRI | 201.43 | 3 | ok | +30 | +30 | (137.4, 283.0, 132.9) | (-40.0, 190.5, 156.1) |
| lower_front~rod_end_PO | 203.67 | 3 | ok | +30 | -25 | (21.1, 526.2, 157.8) | (-4.8, 499.4, 358.0) |
| lower_rear~pushrod | 204.43 | 3 | ok | +30 | -25 | (-11.1, 514.0, 157.1) | (-6.4, 498.6, 360.9) |
| lower_front~pushrod | 206.67 | 3 | ok | +30 | -25 | (21.1, 526.2, 157.8) | (-5.2, 499.0, 361.0) |
| rod_end_TRI~rim | 232.69 | 5 | ok | -10 | -25 | (-56.5, 139.1, 157.3) | (-200.1, 322.1, 155.1) |
| upper_front~rod_end_TRI | 239.32 | 3 | ok | -20 | +30 | (93.6, 319.9, 312.4) | (-43.4, 191.3, 164.2) |
| upper_rear~rod_end_PI | 298.07 | 3 | ok | -20 | +30 | (-96.8, 323.6, 327.4) | (-27.5, 279.2, 613.9) |
| upper_front~rod_end_PI | 313.22 | 3 | ok | -20 | +30 | (95.5, 323.6, 327.0) | (-20.9, 279.1, 614.4) |
| pushrod~rod_end_TRI | 340.99 | 3 | ok | -20 | +30 | (-10.2, 461.5, 372.0) | (-48.5, 194.0, 164.1) |
| tie_rod~rod_end_PI | 454.53 | 3 | ok | -20 | +30 | (-50.1, 241.5, 161.0) | (-25.5, 276.7, 613.5) |
| lower_rear~rod_end_PI | 488.27 | 3 | ok | -20 | +30 | (-106.2, 268.2, 132.0) | (-26.7, 277.4, 613.6) |
| lower_front~rod_end_PI | 510.34 | 3 | ok | -20 | +30 | (128.3, 315.1, 127.6) | (-21.7, 278.4, 614.0) |

Minimum clearance over all pairs (mm), rows rack, columns bump:

| rack \ bump | -20 | -15 | -10 | -5 | +0 | +5 | +10 | +15 | +20 | +25 | +30 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| -30 | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a |
| -25 | -8.9 | -8.3 | -7.5 | -6.7 | -5.8 | -4.9 | -3.9 | -2.9 | -2.5 | -2.9 | -3.2 |
| -20 | -0.9 | 0.1 | 1.1 | 2.1 | 3.2 | 4.2 | 5.3 | 6.4 | 7.5 | 8.7 | 9.9 |
| -15 | 3.4 | 4.5 | 5.6 | 6.7 | 7.8 | 8.9 | 10.1 | 11.2 | 12.4 | 13.6 | 14.9 |
| -10 | 5.8 | 6.9 | 8.1 | 9.3 | 10.4 | 11.6 | 12.8 | 13.5 | 14.0 | 14.6 | 15.2 |
| -5 | 6.9 | 8.1 | 9.3 | 10.5 | 11.6 | 12.2 | 12.7 | 13.3 | 13.8 | 14.3 | 14.8 |
| +0 | 7.2 | 8.4 | 9.6 | 10.8 | 11.6 | 12.2 | 12.6 | 13.1 | 13.6 | 14.1 | 14.5 |
| +5 | 6.6 | 7.9 | 9.1 | 10.3 | 11.5 | 12.1 | 12.6 | 13.0 | 13.4 | 13.9 | 14.3 |
| +10 | 5.5 | 6.7 | 7.9 | 9.1 | 10.3 | 11.5 | 12.6 | 12.9 | 13.3 | 13.7 | 14.0 |
| +15 | 3.7 | 4.9 | 6.1 | 7.3 | 8.5 | 9.7 | 10.9 | 12.0 | 13.2 | 13.5 | 13.8 |
| +20 | 1.4 | 2.6 | 3.8 | 4.9 | 6.1 | 7.2 | 8.4 | 9.5 | 10.7 | 11.8 | 11.9 |
| +25 | -1.4 | -0.3 | 0.9 | 2.0 | 3.1 | 4.2 | 5.3 | 6.4 | 6.5 | 5.7 | 4.9 |
| +30 | -4.8 | -3.6 | -2.5 | -1.5 | -0.4 | 0.5 | -0.2 | -0.9 | -1.7 | -2.4 | -3.2 |
