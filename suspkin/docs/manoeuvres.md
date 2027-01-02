# Handling manoeuvres

Simulation tab, Track, "Handling manoeuvres". Five tests a test driver runs to describe a car, driven on the
simulation's own 14-degree-of-freedom model and answered with their numbers. Engine: `suspkin.dynamics.manoeuvres`.

| Manoeuvre | What is driven | What you read |
|---|---|---|
| Steering frequency response | Constant speed; the rack swept as a sine from a low to a high frequency | Gain and phase of yaw rate, lateral acceleration, body slip and roll against the front road-wheel angle; steady gain; yaw bandwidth; peak ratio; phase at 1 Hz |
| Braking in a turn | A circle held at a chosen lateral acceleration; then the rack is held and the brake pedal set | Yaw rate and lateral acceleration against their reference after 1 s and 2 s; change of body slip; how far the car leaves the circle |
| Lifting off in a turn | The same, with the throttle released and no brake | The same numbers |
| Double lane change | The cone lanes of ISO 3888-2, sized from the car's width, at a held speed | Time, peak lateral acceleration, yaw rate, body slip, roll, steer; cones touched; least room to a lane |
| Slalom | A line of cones a chosen distance apart at a held speed | Peak values; steering frequency; how far the yaw rate lags the steering; least room to a cone |

Choose one in the track list, set its fields (the defaults are Formula Student sized) and press Run. The numbers
appear under the run with a note on each one that needs explaining; the frequency response also draws its gain and
phase curves. Runs are saved, replayed in 3D (the cones are drawn) and compared like any other run: the comparison
table has a row for each manoeuvre number.

![A double lane change run, with its numbers](../desktop/docs/screenshots/manoeuvre-lane-change.png)

![The steering frequency response: gain and phase](../desktop/docs/screenshots/manoeuvre-frequency-response.png)

## How each is measured

**Steering frequency response.** The rack follows an exponential sine sweep (each octave gets the same time), faded
in and out over 3 % of the run. The transfer functions are H1 estimates (cross spectrum over input spectrum) from the
mean front road-wheel angle. Coherence is reported: near 1 means the response is linear at that amplitude and the
curves can be trusted; a lower value means the tyres were pushed out of their linear range and the amplitude should
be reduced. Check: on the example car the steady yaw gain is within 2 % of the kinematic value V / (L (1 + K V²)).

**Braking and lifting off in a turn.** The driver model holds the circle until the car has settled. From then the
rack is frozen and the pedal is held, so what the car does is its own. The reference is what the first circle would
need at the falling speed: yaw rate V / R and lateral acceleration V² / R. A ratio above 1 means the car turns in
(tightens); below 1 it runs wide.

**Double lane change.** The course is ISO 3888-2: an entry lane 12 m long, 13.5 m to an offset lane 11 m long,
12.5 m to an exit lane 12 m long. Lane widths follow the car's width w: 1.1 w + 0.25 m, w + 1.0 m, and the larger
of 1.3 w + 0.25 m and 3.0 m. The offset lane's near edge is 1 m beyond the entry lane's far edge. The driven line
is the smoothest line that fits through the cones with 0.15 m to spare, and the driver looks a shorter distance
ahead than on a lap. The car is checked as a box: all four corners against every cone.

**Slalom.** The line passes each cone on alternate sides. The steering frequency is the speed over twice the cone
spacing, and the lag is the time between the steering and the yaw rate crossing zero.

## What is standard and what is not

- The courses, inputs and measured ratios follow ISO 7401 (frequency response), ISO 7975 (braking in a turn),
  ISO 9816 (lift-off) and ISO 3888-2 (lane change). The fixed test conditions those standards ask of a road car
  (a 100 m circle, road speeds) are not Formula Student's, so radius, speed and deceleration are fields.
- The standards steer with the steering wheel. The simulation's input is the rack, and every gain is per degree
  of mean front road-wheel angle. Multiply by the steering ratio (Kinematics, Steering) for a steering wheel gain.
- **Lane change, exit lane.** The standard draws the exit lane in line with the entry lane. Here the exit lane's
  right-hand edge is put in line with the entry lane's right-hand edge. Its width differs from the entry lane's,
  so its centre is offset slightly from the entry lane's centre.
- **Lane change, speed.** ISO 3888-2 has a road car coast through the course. Here the speed is held, which is
  the harder and more repeatable test.
- **Lift-off** is a released throttle with no drive torque. Coast regeneration is not modelled, so an electric
  car that regenerates on lift-off will slow, and turn in, more than shown.

## Tests

`tests/unit/test_manoeuvres.py` (the course dimensions against the standard, the frequency response against the
kinematic steady gain, a tightening and a widening car in the turn tests, a car too wide for the slalom touching
cones) and `desktop/ui/tests/manoeuvres.spec.ts`.
