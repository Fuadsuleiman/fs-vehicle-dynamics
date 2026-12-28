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
| Mass with driver, CG height, front weight share | kg, mm, % | |
| Tyre grip scale | - | scales the tyre's friction (a damp track, a softer compound) |
| Downforce (ClA) and aero balance | m2, % front | |
| Brake bias | % front | used by the braking limit |

Above the drawings: the lateral acceleration slider (the car is drawn at that g, left turn positive), the speed (it
sets the downforce), a braking or driving acceleration held during the sweep (to look at corner entry and exit), and
the exaggeration of the drawn motion. **Play a slalom** runs the slider left and right.

**Copy A to B / B to A** to start a comparison from a known setup. **Send B to Simulation** writes B's values into
the Simulation tab's setup (the springs, the bars as bar rates, the mass and aero values), so the lap or manoeuvre
you run next uses it.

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
