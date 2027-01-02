# Courses that come with suspkin

Centreline files for the Simulation and Lap time tabs: `x, y` in metres, an optional `width` column, comment
lines starting with `#` (each file says in its own header where it is from).

| File | What it is | Real? |
|---|---|---|
| `autocross_example.csv` | A made-up autocross-style course | No |
| `endurance_example.csv` | A made-up closed course | No |
| `fsg_trackdrive_fssim.csv` | Formula Student Germany driverless trackdrive course, 308 m lap, 3.3 to 5.1 m wide | Yes: the cone layout |
| `fsi_trackdrive_fssim.csv` | Formula SAE Italy driverless trackdrive course, 217 m lap, 3.2 to 5.0 m wide | Yes: the cone layout |
| `silverstone_gp_outline.csv` | Silverstone Grand Prix circuit, 5.9 km | Yes: the outline, no width |

## Where the real ones are from

**The two trackdrive courses** are the cone positions distributed with fssim, the Formula Student Driverless
simulator of AMZ Racing (https://github.com/AMZ-Racing/fssim, files `FSG.yaml` and `FSI.yaml`), MIT License,
Copyright (c) 2019 Akademischer Motorsportverein Zürich. fssim gives two lines of cones; suspkin needs a centreline
and a width. The centreline here lies midway between the two cone lines along its own normal, the width is their
distance there, both smoothed over 3 m and sampled every metre. The centreline is within about 0.2 m of the true
middle everywhere (checked against the cone lines); the cone positions themselves are not changed. These are short
courses made for driverless cars. They are not an endurance track, but their corners and widths are a real
Formula Student course's.

**The Silverstone outline** is from f1-circuits by Tomislav Bacinger (https://github.com/bacinger/f1-circuits,
`circuits/gb-1948.geojson`), MIT License, Copyright (c) 2019-2025 Tomislav Bacinger. Its 134 points in longitude
and latitude were projected to metres about the outline's centre (WGS 84), joined by a smooth closed curve and
sampled every 2 m. Length 5897 m against the circuit's stated 5891 m. The source has no width and no elevation,
and its points are about 44 m apart, so corner radii are approximate. **It is the Grand Prix circuit, not the
Formula Student course.** Formula Student UK lays its sprint and endurance courses out with cones on part of the
venue, publishes them as a picture, and changes them; no coordinates of them are published.

## Your own event's course

- A centreline CSV of your own (`x, y` and optionally `width`): Simulation, Track, Centreline CSV file.
- A file with the distance to each edge instead of a width (`x_m, y_m, w_tr_right_m, w_tr_left_m`, the layout of
  TUM's open racetrack database) is read too. That database is not bundled (its licence is LGPL and its data comes
  from OpenStreetMap); download a file from it yourself and open it.
- A course published only as a picture (an event handbook's map): Simulation, Track, Trace a track from a picture.
  Mark two points a known distance apart, click along the middle of the track, and save the result as a CSV.
