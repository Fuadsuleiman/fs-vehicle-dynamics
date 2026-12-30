# Setup lab: two setups side by side, with front and rear anti-roll bars

The **Setup lab** tab answers "what does the car do if I change this" while you drag the slider. Two setups, A and
B, are solved on the full vehicle model and drawn next to each other: the front and the rear of the car seen from
behind, rolling and pitching as the lateral acceleration changes, with each tyre's load and how much of its grip it
is using.

Engine: `dynamics/lab.py`. Routes: `server/lab.py`. Tests: `tests/unit/test_lab_quicklap.py`.

## What you can change

Each of these has an A value and a B value (type it or drag the slider):

| Knob | Unit | Note |
|---|---|---|
| Front and rear spring rate | N/mm | at the spring |
| **Front and rear anti-roll bar** | N m/deg | the roll stiffness the bar adds to its axle, per degree of body roll. 0 = no bar |
| **Front and rear heave spring** | N/mm at the wheel | a third spring: the rate it adds to each wheel when both wheels of the axle move together, nothing in roll. 0 = none |
| Mass with driver, CG height, front weight share | kg, mm, % | |
| Tyre grip scale | - | scales the tyre's friction (a damp track, a softer compound) |
| Downforce (ClA) and aero balance | m2, % front | |
| Brake bias | % front | used by the braking limit |
| **Front and rear static camber** | deg | typed. The alignment is solved on the car's own adjusters for this camber, and the kinematic maps (camber, toe, roll centre, motion ratio over travel) are rebuilt on the adjusted geometry |
| **Front and rear ride height** | mm from the drawn height | typed. Both corners of the axle are moved by their adjusters; the body moves with them, so the CG height follows and the maps are rebuilt |
| **Tyre pressure** | kPa | typed. Shown only when the tyre file has inflation pressure terms (an MF 6.1 file with a nominal pressure and a pressure coefficient) |

The last three are typed fields without a slider: each change re-solves the suspension, which takes a second or
two, not a slider's twentieth of a second. Under them the tab says what the alignment solve did (the adjuster
turns it took, the CG shift). The handling diagram takes both wheels of an axle at one slip angle, so static toe and
Ackermann are not in it; camber is. A camber or ride height the adjusters cannot reach is refused with the reason.

Above the drawings: the lateral acceleration slider (the car is drawn at that g, left turn positive), the speed (it
sets the downforce), a braking or driving acceleration held during the sweep (to look at corner entry and exit), and
the exaggeration of the drawn motion. **Play a slalom** runs the slider left and right.

**Copy A to B / B to A** to start a comparison from a known setup. **Send B to Simulation** writes B's values into
the Simulation tab's setup (the springs, the bars as bar rates, the mass and aero values, the pressure) and sets
B's camber and ride height as the car's alignment, so the lap or manoeuvre you run next uses it. Every knob change,
copy, reset and send is one step of Ctrl+Z.

## The anti-roll bars

A bar is entered as roll stiffness added to the axle because that is the number that decides the car's balance, and
the number you compare with the springs' roll stiffness on the same screen. The table shows what it means for the
part: the bar's own torsional rate (N m per degree of bar twist) and, in the charts, the bar's twist and torque.

- If the setup has bar geometry (arm, drop link, pick-up points), the lever between wheel travel and bar twist is the
  exact one, and the bar rate and twist are the real part's.
- If it has none, the lab assumes a linear lever of 0.5 degree of twist per mm of wheel travel and says so. The roll
  stiffness, the load transfer and the car's attitude do not depend on that assumption (the stiffness is what you
  typed); only the bar rate and twist shown do.

**Bars for a target**: type the roll gradient (deg/g) and the front share of the lateral load transfer (%) you want;
the lab solves the two bars on the full model (Newton with a finite-difference Jacobian) and puts them in B. A target
that needs a negative bar (softer than the springs alone) is reported as not reachable.

## The heave springs

A third spring per axle that works only when the two wheels move together: it holds the car up against downforce
and against dive and squat without stiffening it in roll. It is entered as the rate it adds at each wheel in pure
heave (its own rate times its motion ratio squared, halved if one spring serves both wheels). It is unloaded at the
static ride height, so adding one does not move the car. In the table: the ride frequencies rise, the pitch gradient
under braking and the ride height lost to downforce fall, and the roll gradient and the load transfer split stay
where they were. The time-domain Simulation carries it too (setup keys `springs.front.heave_rate_N_per_mm`,
`springs.rear.heave_rate_N_per_mm`). It has no damper of its own, and the linear ride model of the validation
reports does not include it.

**Size a bar** (below Bars for a target) turns a lab bar into a solid diameter and a list of hollow sections with
their mass and safety factor in shear: docs/strength.md.

## What is solved

At each lateral acceleration of the sweep the car is put in equilibrium under the inertial loads: the simulation's
own 14 degree of freedom model with the exact corner kinematics, springs, bars, bump stops, the Magic Formula tyre
and the aero map (`dynamics.qss.QuasiStatic`). The acceleration is horizontal: it is turned into the rolled and
pitched body before it is applied, so the four wheel loads always sum to the weight plus the downforce.

From the solved states:

- **Roll, pitch, heave, wheel and damper travel, camber to the ground, the four wheel loads** at every g.
- **Grip used** per tyre: the force asked of it over what it can give at its load and camber (friction ellipse of the
  pure-slip peaks). 100 % on an axle is that axle's limit.
- **Cornering limit**: the largest lateral acceleration at which every tyre is inside its ellipse, and **which axle
  gets there first**: front = understeer at the limit, rear = oversteer at the limit.
- **Understeer angle**: the slip angle each axle needs for its share of the lateral force, front minus rear, against
  lateral acceleration (the handling diagram). Its slope in the linear range is the **understeer gradient** (deg/g,
  positive = understeer). Static toe and Ackermann are left out so the curve shows the chassis balance.
- **Roll gradient** (deg/g, body to ground) and **lateral load transfer distribution** (front share, %) at 0.5 g.
- Roll stiffness from springs and from bars per axle, the front share, wheel rates, ride frequencies, the g at which
  an inside wheel unloads, and the braking and traction limits with the pitch per g.

The table lists A, B and B - A for each of these.

## The yaw moment diagram

The second chart view. For each setup: the yaw moment and the lateral acceleration of the car held at a body slip
angle (±8°) and a front steer angle (±12°), with the wheel loads and cambers of the full model's sweep. The height of
the envelope is the yaw moment the car can make, and where it meets zero on the right is the cornering limit in
trim. The table gives the static margin (positive = understeer), the control moment per degree of steer, and the yaw
moment left at the largest lateral acceleration (negative = the car pushes).

**Under braking or power**: set "Braking or power" and the diagram is drawn with that acceleration held. Each wheel
carries the longitudinal force of the quasi-static solve (the brake bias, the driven wheels), shared equally left and
right on an axle, and its lateral force is scaled by the room that leaves in the friction ellipse. Braking moves the
static margin toward oversteer and shrinks the diagram; that is what trail braking feels like. The diagram's trim
limit lets an unloaded inside wheel saturate, while "Maximum lateral acceleration" in the table stops when the first
tyre reaches its ellipse, so under hard braking the diagram's limit is the higher of the two. Aligning moments, static
toe and Ackermann are left out.

## What it is not

Everything is quasi-steady: the attitude the car settles to at each acceleration. Turn-in response, damping,
overshoot and the driver are the time-domain Simulation tab's. Use the lab to choose springs, bars and balance, then
run the manoeuvre or the lap to see the transient.

## Speed

A setup change rebuilds the car in about 0.1 s once the corner maps are cached (about 6 s the first time for a new
geometry) and a 13-point sweep solves in about 0.4 s. While a slider moves, the lab solves a coarse sweep first and
the full one when the slider rests.

## API

`GET /api/lab/state` (the knobs with their ranges and the Simulation setup's values), `POST /api/lab/solve
{changes, speed_kph?, ax_g?, n?, longitudinal?}`, `POST /api/lab/arb_targets {changes, roll_gradient, lltd_pct}`,
`POST /api/lab/apply {changes}`.
