# Car numbers, steering lock, Ackermann from a target, what moves this

Four things that used to need a hand calculation next to the app. All of them read the open car with its unsaved
edits and the active alignment setup, and none of them changes it unless you press a button that says so.

| Where in the app | Engine | Command line |
|---|---|---|
| Kinematics, bottom tab **Car numbers** | `server/numbers.py` | `python -m suspkin numbers PROJECT [--csv FILE] [--json]` |
| Kinematics, bottom tab **Steering** | `outputs/lock.py`, `design/steering.py` | `python -m suspkin ackermann PROJECT --target 100 [--rack 25] [--keep ratio]` |
| Kinematics, bottom tab **What moves this** | `design/moves.py` | (app and API only) |

## Car numbers

One table of every headline value of the car, in eight groups: dimensions, mass, static alignment and gains, springs
and rates, roll, anti geometry, wheel travel, steering. Type in the search box to filter ("roll stiffness",
"radius"). Click a row to copy "name: value unit". **Copy all** puts the whole table on the clipboard as text,
**Save CSV** writes `group,name,value,unit,note,source`.

A row that cannot be computed is not left blank: it says why (no spring rate in Car data, no rack on this axle). A
row that rests on an assumed input says so in its source (a rack travel of 30 mm when neither the hardpoint file nor
Car data states one).

Definitions that matter when you compare with a hand calculation:

- **Wheel rate** = spring rate x motion ratio squared, motion ratio = spring travel per wheel travel at the design
  position. **Ride rate** = wheel rate in series with the tyre.
- **Roll stiffness, springs** per axle = wheel rate x track squared / 2 (N mm/rad, shown in N m/deg). **Roll
  stiffness, suspension** adds the anti-roll bar. **With tyres** puts the tyre in series at each wheel.
- **Roll gradient, suspension** is body roll relative to the wheels per g; **body to ground** includes the tyres.
  The moment arm is the sprung centre of gravity above the roll axis under it.
- **Load transfer distribution** is the front axle's share of the total lateral load transfer: the elastic part
  through the roll stiffness, the geometric part through the roll centres, the unsprung part through the wheel
  centre heights.
- **Turning radius** is to the centre of the outer front tyre's contact patch: wheelbase / sin(outer angle). The
  kerb-to-kerb circle adds half the tyre width and doubles it. The radii of the rear axle centre from each front
  wheel are in the lock table; they are equal only at 100 % Ackermann.
- **Ackermann %** = (inner - outer) / (inner - ideal outer) x 100 at the stated rack travel, the ideal outer angle
  from the wheelbase and the track of the steering axes at the ground. 100 % is true Ackermann, 0 % parallel,
  negative anti-Ackermann.

## Steering

The table gives the inner and outer wheel angles, the Ackermann percentage and the turning radius over the rack
travel, in ten steps up to full lock, with a chart of the two angles. Beside it: the steering rate on centre
(deg of road wheel per mm of rack), the steering ratio and the turns lock to lock when Car data has the rack travel
per steering wheel turn, and the **margin to over centre**: how many mm of rack are left before the tie rod and the
steering arm line up and the linkage stops steering. If the stated lock is past that point the table says so and
uses the last rack travel that solves.

Set the rack travel in **Car data** ("Front rack travel each way"); it is also read from the hardpoint file and
from the workbook's Setup sheet. "Rack travel per steering wheel turn" (the C-factor) is in Car data too.

### Ackermann from a target

Type the Ackermann you want at full lock and press **Find the tie-rod point**. suspkin moves the outer tie-rod point
on the upright, leaves the rack and the inner point where they are, and shows the new point in the coordinates of
your hardpoint file (your CAD axes), left and right, with a copy button. What it holds while it moves the point:

| Keep | Meaning |
|---|---|
| the steering rate on centre | the same deg per mm of rack at straight ahead, so the steering feels the same around centre |
| a chosen inner wheel angle at lock | you type the inner angle; the outer follows from the Ackermann target |
| the steering arm length | the point moves on a circle about the steering axis |
| the lateral position | the point moves fore and aft only (the packaging in the wheel decides the rest) |

The height of the point is trimmed so the bump steer stays what it was (untick to let it go). The result table
compares now and new: Ackermann, both angles, turning radius, steering rate, margin to over centre, bump steer, arm
length and angle. **Move the point on the car** applies it as one edit that Ctrl+Z undoes.

If the target cannot be reached under the chosen constraint the answer says so and shows the closest geometry; it
never reports a target it did not meet. A solution with less than 15 % of the rack travel left before over centre
carries a warning. The designer moves a point; whether an arm can be built there is for CAD.

The solve is a damped Newton iteration on the plan coordinates of the point with a finite-difference Jacobian,
started from several seeds, each candidate evaluated on the exact linkage solve (`outputs.steering.steer_state`).

## What moves this

Pick an axle, a number and the change you want ("roll centre height by -10 mm", or "to 35 mm"). The list shows every
single move of one hardpoint in one direction that does it within the longest move you allow, shortest first, with
the value after the move, everything else it changes, and the new point in your CAD coordinates. **Move it** applies
one as an undoable edit.

Numbers that can be asked for and that appear as side effects: roll centre height, camber gain in bump, bump steer,
motion ratio, caster, kingpin inclination, scrub radius, mechanical trail, track change per mm of bump. Static
camber and toe are left out because they are reset with the adjusters after any move.

Method: the exact first derivatives of every number with respect to every hardpoint coordinate
(`sensitivity.hardpoints`) give the candidate moves (move = wanted change / derivative). The shortest are then solved
on the moved geometry, the move is corrected by secant steps until the change is met to 1 %, and the side effects are
read from the moved geometry, not from the derivative. A move the nonlinear model does not confirm to 5 % is dropped.
Moving the wheel centre carries the spin axis and the contact point with it.

Limits: one point at a time. A change that needs two points to move together (a roll centre move at constant camber
gain) is a job for the design search (`python -m suspkin design`, docs/design_format.md).

## API

`GET /api/numbers`, `POST /api/numbers/save {path}`, `GET /api/steering/lock`,
`POST /api/steering/design {target_pct, rack_travel_mm?, keep?, inner_deg?, keep_bump_steer?}`,
`GET /api/moves/info`, `POST /api/moves/find {axle, target, change, max_move_mm?}`.

Tests: `tests/unit/test_numbers_steering.py`, `tests/unit/test_moves.py`.
