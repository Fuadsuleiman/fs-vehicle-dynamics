# Ride height and ground clearance (`suspkin.ground`)

How low the car gets: the static ride height and ground clearance with the driver, the worst case over the wheel
travel limits, the car under braking and cornering, the FS Rules checks, and the clearance over a simulation run.
Engine: `suspkin.ground` (`spec`, `geometry`, `envelope`, `loaded`, `analysis`, `simrun`). App: the Ground clearance
tab of the Kinematics bottom panel (`server/ground.py`, `desktop/ui/src/components/Ground.tsx`) and the ride heights
in the Alignment tab.

Not to be confused with `suspkin.clearance` (docs/clearance_format.md): the packaging clearance between the
suspension's own parts.

**Rules.** Rule numbers are from the **FS Rules 2026**. FSUK applies the FS Rules with its own supplementary rules.
Check your competition's current rules: the limits below are what this version checks, not legal advice.

| Rule | What the app checks |
|---|---|
| T2.2.1 | static ground clearance of any part other than the tyres, with the driver: at least 30 mm |
| T2.2.2 | aero devices must not touch the track by design, fabrication or as a consequence of moving: red when an aero point reaches the ground in any condition |
| T8.2.1 | aero height limits: lower than 250 mm in front of the front axle and outboard of the front tyre's inboard point; lower than 500 mm forward of the head restraint; lower than 1.1 m behind it. Red at static with and without the driver; amber at full rebound |
| T8.2.4 | the T8.2.1 limits apply with or without the driver and in any suspension setup: the car without its driver is solved at rest (the driver's mass from Car data, else 75 kg assumed); full rebound, the highest the travel takes the car, is amber |
| T2.5.1 | at least 50 mm of usable wheel travel, at least 25 mm of it jounce, with the driver seated: from the travel source |

## Clearance points

A clearance point is a **body point** (it moves with the chassis, never with a wheel) in the car's frame: the
reference frame of the front hardpoint file (ISO 8855, mm; x forward, y left, z up; origin on the static ground, mid
track, on the front axle line). The points live in the project file and are **never mixed into the hardpoints**:

```yaml
ground_clearance:
  margin_mm: 5                      # amber below this (default 5 mm)
  head_restraint_x_mm: -1400        # optional: where the head restraint is, for T8.2.1's 500 mm / 1.1 m split
  points:
    - {id: front_wing_left, name: "Front wing lowest point, left", kind: front_wing, xyz: [820, 380, 48]}
    - {id: floor_front, name: Floor at the front axle, kind: floor, xyz: [0, 0, 32], ride_height: front}
    - {id: diffuser_edge, name: Diffuser edge, kind: aero, xyz: [-1950, 0, 95], source: "CAD vertex of DIFFUSER"}
```

| Default point | Kind | Where to measure |
|---|---|---|
| Front wing lowest point, left | front wing | the endplate's lower edge or the main plane's leading edge, in front of the front axle |
| Front wing lowest point, right | front wing | the same on the right |
| Floor at the front axle | floor, **front ride height** | the underside of the floor or monocoque on the centreline at the front axle line |
| Floor at the rear axle | floor, **rear ride height** | the underside of the floor or undertray on the centreline at the rear axle line |
| Lowest point of the chassis or skid | chassis | the frame's lowest point, a skid block or the jacking bar |

Any other point is added by name (a diffuser edge, a jacking point, endplate corners) with its kind: `front_wing`,
`aero` (any other aero device: T2.2.2 and T8.2.1 apply), `floor` or `chassis`. One point per axle may carry
`ride_height: front | rear`: its static height is that axle's ride height.

Three ways to enter them:

1. **In the app**, Ground clearance tab, Points: type x, y and z (a point is kept once all three are given; "x, y,
   z" pasted into one field sets the three), add a point by name, change its kind, clear or remove it. File, Save
   writes them into the project.
2. **On the workbook's Setup sheet** (docs/hardpoint_workbook.md): a "Ground clearance points" section with the five
   defaults, each with a picture of where it is on a generic car (side and front view, the point in red), and three
   rows for points of your own (more are added when a car with more is written), with a "gives the ride height"
   column (front, rear or blank). X, Y, Z are in your CAD's units and axes, like the corner sheets; the import converts
   them to the car's frame and writes the project's block, each point's source naming its cells. A row with only some
   of X, Y, Z is an error naming the cells.
3. **From a CAD vertex** of a car whose CAD parts are loaded (a project from a STEP, or CAD parts, Load): the
   crosshair button of a point, then a click on a CAD part, snaps to the nearest vertex of the clicked triangle; the
   arrows button takes the **lowest vertex of the clicked part** (lowest over the design ground). A part assigned to a
   moving body (an upright, a wishbone) is said: a clearance point belongs to the chassis, wing or floor.

## Static ride height and ground clearance

At the design pose (the car with its driver, on the loaded radius) the ground is the vehicle's design plane
n0·r = d0, the plane through the four static tyre contact points (`vehicle.model`). A point's static clearance is
h = n0·r − d0. The front and rear ride heights are the static heights of the floor points.

The **Alignment tab** shows both ride heights. Typing a target at a floor point solves that axle's push or pullrod
turns: the target is turned into the axle's ride-height change for the existing ride-height solve (docs/alignment.md,
"Target solve"), weighted by where the point is between the axles, and the static height is computed again on the
re-assembled car until it is within 0.005 mm. Both corners of the axle take the turns (a right corner set on its own is solved too,
and that is said); the change is one undo step and
goes into a named setup as any alignment change.

## Worst case over the travel limits (geometric envelope)

Each condition puts every corner at a wheel-centre travel taken from the car's travel limits (`suspkin.travel`: the
damper fully compressed or fully extended, the linkage's limit, or the project's design travel; the fs preset's when
the car's are not known, and then said). b is the axle's full bump, r its full rebound, 0 static:

| Condition | FL | FR | RL | RR |
|---|---|---|---|---|
| Static, with the driver | 0 | 0 | 0 | 0 |
| Full dive (front at full bump, rear static) | b | b | 0 | 0 |
| Full dive with the rear at full rebound | b | b | r | r |
| Full squat (rear at full bump, front at full rebound) | r | r | b | b |
| Full roll, right side down (left turn) | r | b | r | b |
| Full roll, left side down (right turn) | b | r | b | r |
| Roll plus dive, right side down | 0 | b | r | 0 |
| Roll plus dive, left side down | b | 0 | 0 | r |
| Full heave (all four at full bump) | b | b | b | b |
| Full rebound (all four at full rebound) | r | r | r | r |
| Any combination of the travel limits | the lowest of the 16 combinations of each corner's two limits, per point |

Roll plus dive is the superposition of the dive with rear rebound and the roll, each corner clipped to its limit: the
outer front corner bumps in both (full bump), the inner rear rebounds in both (full rebound), the other two cancel.

**The body's pose.** Each corner is solved exactly at its travel (rack centred). Its tyre is the rigid disc of the
wheel plane; for a ground normal n the disc's lowest point is where it touches. The ground is the plane under the four
contact points that the body rests on: through three of them with the fourth on or above it. With consistent travels
all four touch; when the axles reach their limits at different roll angles the car stands on three wheels and the
fourth hangs, which the notes say ("RL hangs 5.5 mm above the ground"). Of the two planes the car can rock between, the
one under the centre of gravity is taken. The normal and the contacts are iterated to 1e-12. Heave, roll and pitch
follow from the plane; given back to the vehicle solve (`solve_motion`) they put every corner at its travel again
(tested). A point's height is its signed distance to that plane: exact rigid-body geometry, no small-angle step.

**Tyre deflection** (the "Tyre deflection" option, on by default). Each tyre's radius is R_L − ΔF/k_t at its travel,
with ΔF the spring's extra wheel load there (virtual work: F_s(z) MR(z) − F_s0 MR0, the spring force from the exact
damper length and preloaded by the static corner load). A wheel never extends past its unloaded radius. A bump stop
whose gap is below full bump adds its force beyond the gap when its rate is given (Car data: bump stop rate, N/mm at
the damper); without the rate the full-bump conditions are marked "approximate: bump stop load not included" and their
minima are amber at least. The anti-roll bar is not in this load: the envelope is the support at the travel limits,
not an equilibrium. k_t is the Car data's tyre vertical stiffness, else the wheel spec's tyre or rim preset, else
**95 N/mm, assumed** (the rims library's generic 13 in FS tyre).

The tyre deflection rests on car data: k_t, the spring rates, the mass and weight split, the unsprung masses. When any
of them is assumed, every envelope result says which ones, the minima that rest on them are amber at least ("it rests
on assumed car data (...): 7.6 mm with rigid tyres"), and the table shows the lowest value with rigid tyres beside it,
so the spread the missing data makes is in view (on the generic car an unentered spring rate of 45 or 90 N/mm moves
the front wing's minimum from -17.7 to -39.8 mm; 7.6 mm with rigid tyres).

The table gives every point in every condition (mm above the ground), the lowest of each row outlined, the condition
that sets it (with the corner states for "any combination") and the lowest of all. The eye button of a condition
shows that pose in the 3D view: the corners at their travel, the body over the ground (z = 0), every point labelled
with its height. Back to the design pose, or any slider move, leaves it.

## Braking and cornering (load cases)

Beside the geometric limits, the pose the car actually takes at its maximum braking deceleration and lateral
acceleration (Car data: `max_braking_g`, `max_lateral_g`; **1.6 g each, assumed**, when not set), solved on the
vehicle solve with the springs, the anti-roll bars, the anti geometry and the tyres:

* the unknowns are the body's heave, roll and pitch; at each, the four corners are solved with their tyres on the
  ground;
* each corner's vertical tyre load follows from the corner's own equilibrium along its bump motion (virtual work):
  F·v_P + F_u·v_C + F_s·dL/dg + Q_arb = 0, with v_P the velocity of the upright point at the contact patch per unit of
  contact height (the horizontal tyre forces through it are the anti-dive, anti-lift and jacking forces, exactly from
  the solved linkage; an inboard brake acts through the wheel centre's velocity v_C instead), F_u the unsprung mass's
  weight and inertia, F_s the spring force from the exact damper length (preloaded so that the design pose is static)
  and Q_arb the bar's torque through its lever;
* braking forces by the brake bias, half per wheel; lateral forces in proportion to each tyre's load;
* the whole car is in equilibrium: the vertical loads carry the weight, and the tyre forces' moments about the
  centre of gravity vanish in roll and pitch (Newton, the Jacobian by differences, Broyden updates);
* each tyre's radius is R_L − ΔF_z/k_t at its own load (solved with the pose).

Five cases: maximum braking, maximum lateral left and right, and braking in a turn at 0.71 of each (on the friction
ellipse). The result reads "at 1.6 g braking the front wing lowest point, left is 12 mm above the ground", with the
values that were assumed named on the same line ("assumed: maximum braking deceleration 1.6 g, ..."). Missing car data
takes the simulator's generic FS values (mass 280 kg, CG height 280 mm, weight split 0.47, unsprung 14 kg per corner,
brake bias 0.65, springs 45 N/mm), always said. **No downforce** is included (a car at speed sits lower) and **no bump
stop** (a corner that goes past its travel is noted).

## Checks

The Checks view of the tab lists, with the rule numbers:

* a point at or below the ground in any condition: **red** (for an aero device: FS Rules 2026 T2.2.2);
* a point above the ground but within the margin (default 5 mm, the Margin field): **amber**;
* a static clearance under 30 mm: **red**; within the margin above 30 mm: **amber** (T2.2.1);
* an aero point above its T8.2.1 limit at static, with or without the driver: **red**; above it only at full
  rebound, or within the margin under it: **amber**. The 250 mm limit applies to a point in front of the front axle and
  outboard of the front tyre's most inboard point (the inboard sidewall under the static camber: its centre half the
  tyre width in along the spin axis, reaching R sqrt(1 - a_y²) further in; the width from the wheel spec's tyre or
  rim preset, else 200 mm assumed and said); else 500 mm forward of the head restraint and 1.1 m behind it. Without
  `head_restraint_x_mm` a point behind the front axle is held to 1.1 m, and one higher than 500 mm less the margin is
  amber: "give the head restraint's station to check T8.2.1". A clearance point is usually a device's lowest point:
  add its highest point too to check the height limit properly;
* per axle, the wheel travel from the travel source: at least 50 mm, at least 25 mm of it jounce (T2.5.1): **red**
  below; **amber** when the travel is the preset's, not the car's.

## Simulation

A run of a car with clearance points (the open car's points, saved or not; or those of the project the setup names)
logs, at every sample, each point's height above the road under it:
h(t) = h_static + (z_world(t) − z_road(x, y) − z_body), the static clearance plus the change the run makes (the
same definition as the run's "ride height change at the axles"). This is the run's own world: its tyre model's
radius at the static load may differ from the hardpoint file's loaded radius, and the clearance at rest then differs
from the static clearance by that difference. Tested against the kinematic engine: the body placed from the run's
four wheel travels and its tyres' radii gives every channel to 0.05 mm.

| Channel | Unit | |
|---|---|---|
| `ground_clearance_<id>` | mm | each point's height above the road |
| `ground_clearance_min` | mm | the lowest point at each sample |
| `ride_height_abs_front`, `ride_height_abs_rear` | mm | the floor points that give the ride heights, absolute |

Events: the first time a point reaches the ground ("Front wing lowest point, left touched the ground at t = 3.42 s
(52 m); lowest -4.1 mm at t = 3.47 s"), an error for an aero device (T2.2.2), else a warning; for a point that never
does, the first time it is below the margin. The result line: "Minimum ground clearance 8.2 mm: Front wing lowest
point, left at t = 3.42 s (52 m)". The 4-post rig has no clearance channels (its posts are the ground).

## Car data

| Field | Key | Unit | Without it |
|---|---|---|---|
| tyre vertical stiffness | `tyre_vertical_stiffness_N_per_mm` | N/mm | the wheel spec's tyre or rim preset, else 95 N/mm assumed |
| maximum braking deceleration | `max_braking_g` | g | 1.6 g assumed |
| maximum lateral acceleration | `max_lateral_g` | g | 1.6 g assumed |
| bump stop rate | `bump_stop_rate_N_per_mm: {front, rear}` | N/mm at the damper | full-bump clearance marked approximate |
| driver mass | `driver_mass_kg` | kg | 75 kg assumed (the car without its driver, T8.2.4) |

## API

`GET /api/ground` and `POST /api/ground {action}`: `points` (change points, the margin and the head restraint's
station), `analyse` (`loads`: the load cases, a background task; `tyre`), `pose` (`condition`, `any:<point>` or
`case`: a pose for the 3D view), `pick` (`part`, `xyz`, `lowest`: a CAD vertex in the car's frame), `target` (`axle`,
`mm`: the ride height at the floor point) and `restore` (the whole block).

From Python: `suspkin.ground.analyse(vm, spec, travel, vehicle, spring_rates, tyre_deflection=True, loads=True)`.
