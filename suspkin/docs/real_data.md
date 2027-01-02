# Real tyre and track data

What suspkin ships that was measured on a real tyre or laid out at a real event, where each came from, and what
could not be had. Details and licences: `data/tyres/README.md` and `data/examples/tracks/README.md`.

## Tyre

**One published Formula Student tyre** is bundled: `data/tyres/fs_tyre_harsh_shyrokau_2019.tir`, the Magic Formula
coefficients printed in Appendix A of D. Harsh and B. Shyrokau, "Tire Model with Temperature Effects for Formula SAE
Vehicle", Applied Sciences 9(24), 5328, 2019 (https://doi.org/10.3390/app9245328), open access under CC BY 4.0. A
tyre developed by Formula Student Team Delft with Apollo Vredestein, measured on a flat-track rig.

Choose it in Simulation, Tyre, "Tyres that come with suspkin". The card names the source and says what this tyre
does not have:

- It is a 10 inch tyre of 0.17 m unloaded radius. A car drawn for a larger wheel sits lower on it; the card says
  by how much.
- It was measured at two loads (600 and 1000 N). Outside them the fit extrapolates.
- It has no camber terms and no inflation pressure terms, so camber and pressure change nothing with it.
- The paper fits grip against tyre temperature. "Use it as the thermal model's grip curve" switches the tyre
  thermal model on with that fit, from 20 to 80 °C.

The file is as published: no coefficient was changed. The header lists the few keywords added so the file loads.

![The tyre card with the published tyre: its source and what it lacks](../desktop/docs/screenshots/published-tyre.png)

**Why only one.** Formula Student tyre force data is otherwise distributed through the FSAE Tire Test Consortium,
whose members may not share it. Tyre makers' files are confidential. Your own team's tyre file is loaded with
Simulation, Tyre, Load, and stays on your computer.

## Tracks

| Course | What it is |
|---|---|
| FS Germany driverless trackdrive, 308 m | The real cone layout, from AMZ Racing's fssim (MIT) |
| FS Italy driverless trackdrive, 217 m | The real cone layout, from AMZ Racing's fssim (MIT) |
| Silverstone Grand Prix circuit, 5.9 km | The real outline, from f1-circuits (MIT); no width in the source |

Choose them in Simulation, Track, Centreline CSV file, Course, and in the Lap time tab beside the autocross and
endurance tracks.

**What could not be had.** No coordinates of Formula Student UK's sprint or endurance course are published.
The event lays them out with cones on part of the venue, publishes a picture, and changes them. The Silverstone file
is the Grand Prix circuit, not that course.

![The Silverstone Grand Prix outline as the Simulation's track](../desktop/docs/screenshots/real-course-silverstone.png)

## Your own event's course

- **Trace a track from a picture** (Simulation, Track, or Find anything). Open the course map from the event
  handbook as a picture, click the two ends of a known distance and type it, then click along the middle of the
  track. Use it in the Simulation at once or save it as a centreline CSV for the Lap time tab. A traced track is as
  accurate as the picture, the scale and the clicks: check its length against the one the event states.
- **A centreline CSV** with `x, y` and optionally `width` and `z`.
- **A file with the distance to each edge** (`x_m, y_m, w_tr_right_m, w_tr_left_m`, the layout of TUM's open
  racetrack database) is read too; the centreline is moved to the middle of the track. That database is LGPL and
  built on OpenStreetMap data, so it is not bundled: download a file from it yourself.

![Tracing a course from a picture: scale, then clicks along the track](../desktop/docs/screenshots/trace-track.png)

## Tests

`tests/unit/test_published_tyre.py`, `tests/unit/test_real_courses.py`, `desktop/ui/tests/realdata.spec.ts`.
