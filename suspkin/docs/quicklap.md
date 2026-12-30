# Lap time: every event in seconds, the points, and what each change is worth

The **Lap time** tab times the four dynamic events (acceleration, skidpad, autocross, one endurance lap and the
22 km), scores them with the Formula Student formula and tells you how many seconds and points one step of each car
parameter is worth. It runs in seconds because it does not integrate the car in time: it measures what the full
vehicle model can do at each speed and drives the track on that envelope.

Engine: `dynamics/quicklap.py`. Routes: `server/quicklap.py`. Tests: `tests/unit/test_lab_quicklap.py`.

## Method

### 1. The measured g-g-V envelope

At six speeds from 4 to 30 m/s the quasi-static solver (`dynamics.qss.QuasiStatic`: the simulation's 14 degree of
freedom model with exact corner kinematics, load transfer through springs, bars and roll centres, the aero map, the
Magic Formula tyres, the motor's torque and power limits) is asked for the largest acceleration the car can hold:

- pure cornering, pure braking, pure driving (bisection on feasibility);
- **and the boundary in between**: along directions 30 and 60 degrees from pure cornering toward braking and toward
  driving, again by bisection on the full model.

Most quasi-steady lap simulations join the three pure limits with an ellipse. The real boundary is not one: braking
moves load to the front and leaves the rear tyres as the limit in combined braking and cornering; under power the
motor or the driven tyres limit. Measuring the boundary removes that assumption.

Two criteria for "the car can hold it" in the combined region:

| Criterion | Meaning | Use |
|---|---|---|
| **axle** (default) | each axle's two tyres together inside the ellipse of their summed capacities | a car whose driver and torque distribution use both tyres of an axle; matches the pure limits and what the time-domain run achieves |
| **tyre** | every single tyre inside its own ellipse | the conservative bound: no tyre ever saturates |

The acceleration is horizontal: it is rotated into the rolled and pitched body before the equilibrium is solved, so
the wheel loads sum to weight plus downforce at any g. (Left along the body's own axes, the lateral acceleration has
a vertical part that loads the tyres by 3 to 4 % at 1.9 g; this was corrected in 0.4.0 and it lowered the cornering
limits by about 1 to 2 %.)

### 2. The speed profile

The three-pass quasi-steady profile on the track's curvature: the apex speed where v² x curvature equals the
cornering limit at that speed, a forward pass with the driving acceleration the envelope leaves at the local lateral
acceleration, a backward pass with the braking it leaves. A circuit is solved over three laps and the middle one is
kept, so the lap is a flying lap. Timing follows the event: 75 m from a standing start, the skidpad's timed circles
averaged, the autocross from a standing start, the endurance lap flying.

**Share of the limit** scales the whole envelope. 100 % is the car at its limit everywhere, which no driver holds;
a good driver sits at 90 to 97 %. Compare setups at the same share.

**Line**: the track's centre line, or the minimum-curvature racing line inside the track width
(`dynamics.racing_line`).

### 3. Energy

The integral of the positive tractive force (mass x acceleration + drag + rolling resistance) over the lap at the
wheels, divided by the powertrain efficiency for the accumulator. No recuperation is counted; the number says so.

### 4. Points

FS Rules 2027 v1.0, D 9.1.1 (unchanged from 2026):

    score = (Pmax - Pmin) x ((Tmax - Tteam) / (Tmax - Tmin))² + Pmin      for Tteam < Tmax, else Pmin

| Event | Pmax | Pmin | Tmax |
|---|---|---|---|
| Skidpad | 50 | 5 % of Pmax | 1.35 x Tmin |
| Acceleration | 50 | 5 % of Pmax | 1.7 x Tmin |
| Autocross | 100 | 10 % of Pmax | 1.4 x Tmin |
| Endurance | 250 | 10 % of Pmax | 1.5 x Tmin |

Tmin is the fastest team's time. Type the times of the competition you are preparing for (last year's results on the
same kind of track). Left empty, suspkin assumes the fastest team is 5 % quicker than your car at this share of the
limit, and marks every score built on that as assumed. Check the current rules of your competition: the factors
differ between competitions and years. Efficiency points are not scored here.

### 5. What each change is worth

One parameter is stepped at a time, the car is rebuilt, its envelope measured again and every event re-timed:

mass +10 kg, CG height +10 mm, front weight +1 %, tyre grip x1.05, ClA +0.25 m2, CdA +0.1 m2, power +5 kW, front
and rear anti-roll bar +100 N m/deg, front and rear spring +10 N/mm, brake bias +2 %.

With a tyre file that has inflation pressure terms, tyre pressure +10 kPa is stepped too.

**Camber and ride height** ("Also camber and ride height", off by default because each one re-solves the suspension):
front and rear static camber -0.5 deg, front and rear ride height -5 mm. Each is set on the car's own adjusters and
the kinematic maps rebuilt, exactly as in the Setup lab; the step sizes can be typed. A step the adjusters cannot
reach is listed with its reason, not left out.

The table gives seconds per event and points per event for each step, sorted by total points, with a bar. This is
the number to bring to a design review: "10 kg is 9 points; 0.25 of ClA is 10".

### 6. The tracks

Acceleration and skidpad are the rules' own. Autocross and endurance use the track you choose beside them: a course
that comes with suspkin (two invented ones and three real ones, `docs/real_data.md`), your own centreline CSV, or
a course traced from a picture of the event's map.

## Reading the tab

- **Events table**: time, points (and the assumed or typed Tmin), top and mean speed, peak lateral, braking and
  driving g, energy.
- **Speed trace** against distance for the selected event, and the **track map** coloured by speed.
- **g-g diagram**: the envelope at three speeds with the lap's own points on it. A lap that never reaches the
  boundary in braking is limited by the track, not the car.
- **Setup**: time the Simulation tab's setup, or Setup lab A or B, so a lab comparison turns into seconds and points
  with one click.

## Accuracy and limits

No yaw inertia, no damper or tyre lag, no driver model: the result is the steady-state bound, a few percent quicker
than a time-domain run of the same car at the same share of the limit. Use it for differences between setups and
concepts, where the common optimism cancels; use the Simulation tab's lap (the same model integrated in time with a
driver) for the absolute time and the transient behaviour. Tyre temperature and wear are not modelled over the
endurance: the 22 km is the lap time times the number of laps.

The approach follows the open literature on quasi-steady-state lap simulation (TUM's open-source
laptime-simulation and its sensitivity analysis; the g-g-V and g-g-g-V diagram methods) with the difference stated
above: the envelope comes from this car's full multibody model rather than from a point mass or a two-track model
with an assumed ellipse.

## API

`GET /api/quick/info` (rules, steps, criteria), `POST /api/quick/events {setup?, changes?, pct, criterion?, line?,
autocross?, endurance?, t_min?}`, `POST /api/quick/sensitivity {..., steps?}`.
