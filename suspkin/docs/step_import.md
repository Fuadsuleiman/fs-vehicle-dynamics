# STEP import: hardpoints found in the geometry, confirmed by the user

The desktop app's **Import STEP** (ribbon, Kinematics, Model; or the start screen's "Import from STEP") turns a STEP
assembly of a car into the app's hardpoint files and a project, with no naming in CAD. The engine reads the file
with OpenCascade, recognises the suspension from the exact B-rep faces, and **proposes** every hardpoint with a
confidence, the evidence and ranked alternatives. The user confirms or corrects each one; nothing is accepted
silently. The car then opens with the CAD parts loaded and every part assigned to the body it moves with.

Engine: `suspkin.cad.pick.detect` (recognition, part bodies), `suspkin.server.step_import` (the wizard's state and
routes, the OpenCascade worker process). It builds on the pick engine (`docs/cad_pick.md`): every coordinate is an
exact snap (`snap`) of a B-rep face, the same recipes, `PickSession` for validation and export, `relocate` for a
revised file.

## Workflow (four steps)

1. **STEP file.** The native Open dialog in the desktop app (a path field in a browser). The file is read in a
   persistent worker process, outside the import's lock: the server keeps answering (the import state reports
   `loading` with the progress), and **Cancel** (or Escape, or closing the wizard) stops the reading at once, killing
   the worker; the next file starts a new one. Then the model is recognised. Shown:
   parts, faces, the file's length unit, an override of the unit ("the numbers are in": mm, cm, m, in; a model that
   is not the size of a car gets a suggestion, e.g. a model 1000 times too small was drawn in metres), what was
   found and what was not.
2. **Frame and axles.** The proposed forward and up (CAD axis codes, or a rotation when the car is not on the CAD
   axes), with the evidence; Swap front and rear, Flip up and down; the wheels by corner; the loaded radius of each
   axle (it puts the ground plane: the origin is on the ground, the centre plane between the front wheel centres and
   the front axle line, s01; a typed or picked front wheel centre defines it when no wheel was found, and the centre
   plane's lateral coordinate is asked for when it cannot come from the left and right front wheel centres); an axle
   that was not found can be added (its points are then picked or typed); the topology of each axle (spring path: push or pullrod and the body it is on, or a
   direct-acting damper; rack or fixed toe link), proposed from what was found and editable. Confirm the frame.
   Swapping front and rear, flipping up or choosing other axes renames the corners and keys of the physical points
   (FL becomes RR, front pivots become rear ones): every picked or typed point moves to the row that now names the
   same feature, and the wizard lists what moved and what was reset ("Frame changed: N picked points re-checked").
   Axis codes are used when the proposed frame is within 0.05 deg of the CAD axes (the angle is shown); otherwise
   the exact rotation is kept.
3. **Hardpoints.** A checklist per corner (FL, RL exported; FR, RR for the symmetry check): status (proposed,
   confirmed, missing), confidence, coordinates in the vehicle frame. Selecting a row highlights its face (accent)
   and its part, dims the other parts (or shows only that part) and lists the evidence and the alternatives.
   Actions: Confirm (Enter), Confirm all high-confidence, Undo, choose an alternative, **Pick a face** (click a face
   in the view: the engine snaps it exactly and offers the modes that apply, a fit only with an explicit "accept a
   fit", labelled fit in the files), Enter coordinates (CAD frame, mm; recorded as `typed`), your own name for the
   point. Link lines are drawn between the points (solid when both ends are confirmed, dashed while proposed).
4. **Check and save.** The checks (below), errors block saving, warnings are listed. The CAD parts with their
   proposed body and the reason, editable per part, for the selected parts or for every part whose name matches a
   pattern. Save hardpoints and project writes `<name>_front.yaml`, `<name>_rear.yaml`, the project `<name>.yaml`
   (with the CAD block: STEP path, frame, origin, the length scale of a unit override, and every part's body as
   `cad.assign` rules) and `<name>.picks.yaml`, then opens the car with its CAD parts. A name without a .yaml suffix
   gets one added (`car.v2` becomes `car.v2.yaml`). The four files are written into a staging folder first and then
   moved into place, so a failure leaves none of them (the answer names what was written); existing files are
   replaced only after the question. Save picks follows the same rules (written atomically, asks before replacing).

The picks file (`suspkin.stepimport/1`) holds the confirmed picks (recipes with face references), the frame, the
loaded radii, the topology, the user's names and part-body changes. Loaded on the same STEP file, it restores
everything; on a **revised** STEP file every pick goes through `relocate`: unchanged and moved points are confirmed
again (moved ones by the exact rigid motion of their part); changed, renamed or lost ones go back to the fresh
proposal with the reason. Typed points carry their coordinates and are kept.

## What is detected and how

All from exact geometry; names are hints that raise or lower confidence, never decide.

| step | method |
|---|---|
| features | per part: spherical faces grouped by centre (clustered by distance, with the fraction of a full sphere they cover); cylindrical faces with axis, radius, exact axial extent (`axial_extent`) and whether the face is a hole (face orientation, mirrored placements accounted for), grouped into coaxial sets and contiguous runs; tori |
| wheels | coaxial clusters of cylinders and tori across parts (rim, tyre, disc, hub, bearings). A line that carries two wheels (left and right without camber) is split at its wheel features (the largest radii), and only what lies within 250 mm of each wheel stays with it, so driveshafts and a spool between them never merge the two. Of the candidates (60 mm radius or more, two features or more; one per place), the four that form a car: two axles of two wheels whose spin axes are parallel within 15 deg and whose centres differ along them, similar radii (within 15 % on an axle, 60 % between axles), the two axle lines parallel and side by side (wheelbase at right angles to them, 500 mm or more); tyre or rim evidence first, then the radius. A round part that is not one of them (a steering wheel, a sprocket) is reported and ignored. Without four, one axle (or one side) is kept and the frame is set by hand |
| WC | candidates: the tyre torus centre; the mid-plane between two equal shoulder tori (a filleted tyre: each torus is off the centre plane, a torus tangent to a tread or sidewall cylinder is a shoulder and never the centre alone); the mid-plane of the rim barrel or tyre tread (a cylinder of 100 to 320 mm radius at least a quarter of its radius wide, so never a brake disc). High when two independent features agree within 1 mm (or a single full tyre torus), medium for one feature, low for all when they disagree (the reason is given); no candidate: missing |
| SP | the hub bearing's mid-plane on the spin axis: a bearing ring that sits in a bore on the axis (its outside radius is that bore's radius), or that bore; high when the ring fits its housing, medium otherwise (a ring that fits nothing, such as a driveshaft's CV joint, is ranked after) |
| joints | sphere centres of radius 3 to 40 mm covering 20 % or more of a sphere (a ball and its race are one joint); pivots: hole runs of radius 2.5 to 45 mm and length 4 to 160 mm on axes that carry no ball and are not a wheel axis, clustered by touching extents (a bush, its bracket lugs and the bolt are one pivot). The pivot point is the mid-plane of the joint, as the hardpoint loader's inboard-pivot rule: the bush's (a hollow part of one run); without a bush, the bore of the member that sits between the other parts' lugs (a welded wishbone's insert); else the mid-plane of the joint's whole axial extent (the midpoint of the outer ends of the two outermost lugs, an exact `midpoint` snap). Never a single lug. When the member's bore and the extent disagree by more than 0.5 mm the pivot is medium. Other bores of the pivot are alternatives |
| hosts, links | a part hosts a joint when one of its spheres has that centre or one of its coaxial sets has its axis through the joint within its extent and 12 mm. Two joints are linked when a cylinder of one part lies on the line through both (covering at least a quarter of the segment): tubes, rods, damper bodies, springs. A pivot is met by its axis (the closest approach of the two axes, within the pivot's axial extent and 20 mm), so a tube aimed at the pivot is found whichever bore gives its point. Tolerances below |
| upright | the part with a hole on the wheel's axis (the hub bearing bore) hosting two or more ball joints; without one, the joints inside the wheel |
| wishbones | two inboard joints each linked (or sharing a part) with one upright ball joint, at 10 to 150 deg, 60 mm or more apart; bushes on one common axis add confidence. Lower or upper by the ball joint's height, front or rear pivot by x |
| rocker | a part with a pivot bore (ranked by the chassis parts on its axis and its length) hosting two or more eyes; RA1 and RA2 are the bore's ends (RA1 the rear one) |
| rod | a rocker eye linked to a joint on an arm or the upright (its part, or the nearest arm triangle within 80 mm): pushrod when the rocker eye is above the outer end, pullrod below |
| coil-over | another rocker eye linked to a joint on no moving member (DC); without a rocker, a link from an arm or the upright to a chassis joint is a direct-acting damper |
| tie rod | the remaining upright joint linked to an inboard joint that is not on a wishbone's pivot axis; high only for a two-force link with a ball or rod end at both ends; rack when a cylinder lies on the line through both inner tie-rod joints of the axle (the rack housing or bar), else a fixed toe link |
| corners | each joint belongs to the corner on its side of the centre plane (between the left and right wheels) and on its axle (its forward coordinate against the midpoint between the axles), so a joint near the centreline or between the axles never flips side; without four wheels the nearest wheel |
| frame | lateral from the left and right wheel centres, forward from the two axles; up: where the parts other than the wheels reach farther from the wheel centres, with the CAD convention of a positive up axis; front: the axle with the steering rack |

**Confidence** comes from the evidence, never by default. High: the role comes from geometric evidence (hosts,
links, a coaxial pivot pair, a two-ball tie rod, a rocker with its rod or damper) and the point is an exact snap;
medium: a fallback (one wheel-centre feature, a single piece of arm evidence, a pivot whose bore and extent
disagree, a link that is not two balls); low: alternatives, and every role guessed by elimination in a corner whose
two wishbones were not both found (the tie rod, rod, rocker and damper there); every role is at most medium when the
upright was not identified by its hub bearing bore. Then each proposal is **cross-checked against its mirrored
partner** (FL with FR, RL with RR): the mirror image about the centre plane between the two wheels must agree within
3 mm, else both are low with the distance; a point whose partner was not found is at most medium. So "Confirm all
high-confidence" only confirms points that are exact, found by their role's evidence and symmetric.

**Tolerances.** The faces of one part are exact relative to each other (0.02 mm: coaxial faces, sphere faces with
one centre). Features of different parts are placed by the assembly's mates, which an export holds only to a few
micrometres: a joint centre on another part's axis, two coaxial features, a ball and its race are one within
0.2 mm; axes are parallel within 0.011 deg. A cylinder that passes within 1 mm of joint centres but not within
0.2 mm is counted in the notes ("not used as link evidence"), never used. With per-part placement noise of up to
0.03 mm every point of the synthetic car is still found (within the noise).

### Part-to-body assignment

With the confirmed hardpoints, from the features each part carries (`detect.propose_bodies`), in this order: a
part on a wheel's spin axis follows that upright (hub, bearings, disc, rim, tyre); a part hosting two or more points
of one body is that body (the upright's lugs and bore, the rocker); a tube, rod, shank, damper body or spring on the
line between two points of one body is that body (a coil-over part nearer the chassis eye is the **damper body**,
nearer the moving eye the **damper shaft**, centred on both the spring, body "damper"); on a pivot axis between two
chassis points a bush follows the moving member and a pin or bracket is the chassis; the rack bar follows the rack
and its housing is the chassis; a bearing ball follows the housing whose bore fits it; a housing follows the member
that is not the clevis; a bolt follows the lugs its radius fits; a bracket at a chassis point is the chassis. A part
on no hardpoint (frame tubes, bodywork) is placed by the existing nearest-hardpoint proposal, now in the right frame.
The damper body and shaft are new bodies (`visuals.ANCHORED`): each rotates about its own eye, so the body stays on
DC and the shaft on RD as the damper shortens.

The earlier result "Chassis: touches no hardpoint" for every part came from comparing a STEP in its own CAD frame
with the generic example's hardpoints. Import STEP no longer loads parts around the example car; the CAD parts layer
now warns when almost no part touches the open car's hardpoints (another frame or another car).

## Checks before saving

- the pick session's validation per axle (`PickSession.validate`): link lengths, median point spacing (unit),
  track, wheelbase with the other axle, left/right symmetry from the right-side points, every s06 input check and the
  setup checker's findings;
- the corner assembles at design and over bump −25 to +25 mm (and rack ±15 mm on a rack axle), with the mobility
  from Grübler against the numerical rank (`corner_mobility`);
- confirmed fits and typed points are listed as warnings; missing hardpoints and an unconfirmed frame are errors.

## Accuracy (measured, synthetic STEP files of the generic FS car, `tests/unit/test_step_import.py`)

| case | result |
|---|---|
| unnamed flat assembly, Creo frame (+Z forward, +Y up), origin offset | 64 of 64 hardpoints, all high confidence, largest error 2e-12 mm; frame +Z / +Y, front by the rack |
| pullrod front (upper wishbone), pushrod rear | all found; topology pullrod on the upper wishbone |
| misleading names (lower arm called "upper A-arm", German and random names), SolidWorks-like −Z forward | all found |
| CATIA (−X forward, +Z up) in metres; ISO in inches; a car 25 deg off the CAD axes | all found (< 1e-9 mm; rotation within 1e-9) |
| tie rod and coil-over left out | reported missing with the reason; the rest exact |
| robustness (`tests/unit/test_step_detect_robust.py`, `realistic_car(options=...)`) | welded one-piece wishbones between 5 mm lugs and bushes welded into the tubes: all exact (before: 18 mm along the pivot axis, or every wishbone missing); a filleted tyre (two shoulder tori): WC exact, high (before: 65 mm off, high); no analytic tyre or rim: WC missing, the rest exact (before: WC on the brake disc, 55 mm inboard); a steering wheel in the cockpit: ignored (before: 53 confident mislabels); per-part placement noise 0.005 and 0.03 mm: every point within the noise (before: TRO/TRI high 190 and 237 mm off, or 32 missing); rear driveshafts and a spool on the spin axis: 4 wheels, all exact, the drive line not on the upright (before: 3 wheels, no frame); a member left out: the roles guessed by elimination are not high |
| revised file with the upper wishbone moved 2 mm | every pick found: UF, UR, UBJ moved by exactly 2 mm, the rest unchanged; typed points kept |
| part bodies | 198 of 199 parts by their features, the frame tubes by the fallback (chassis): all correct |
| whole wizard (server routes and Playwright) | the opened car's camber, toe, roll centre, motion ratio and damper length over bump and rack equal the known car's to 6e-12 (asserted 1e-6) |

## Limits

- Double wishbone corners only (push or pullrod with a rocker, direct-acting dampers; rack or fixed toe link). Other
  topologies, and anti-roll bars (a third rocker eye is reported, not proposed), are picked by hand
  (`docs/cad_pick.md`).
- Joints must be modelled: a ball joint as a spherical face (ball, bearing or rod end), a bush or bore as a cylinder
  hole. A joint drawn as a plain block, a B-spline ball or a tessellated part is not found; pick it (a fit is offered,
  labelled).
- Links are recognised by a cylinder on the line through both joint centres (to 0.2 mm; a pivot by its axis). A tube
  that does not point at its joint centre gives no link evidence; the role then falls back to geometry (lower
  confidence) or is missing. Mates that are off by more than 0.2 mm lose the evidence (near misses are reported).
- Four wheels that form a car are needed for the proposed frame; with fewer the frame is set by hand (Forward and Up),
  and an axle that was not found is added in step 2. A car modelled as one side only needs the centre plane's lateral
  coordinate (asked for in step 2).
- A wheel with neither an analytic tyre nor a rim barrel (a B-spline supplier model) has no wheel centre: it is
  reported missing and picked or typed. A rim whose barrel is not centred on the tyre gives a low-confidence WC.
- Pivots without a bush are taken at the mid-plane of the joint's axial extent: an asymmetric clevis (lugs of
  different thickness, a spacer on one side) gives a mid-plane that is not the bush's; check such pivots.
- The loaded radius is not in the CAD (a tyre is drawn unloaded): it is typed in step 2.
- Up is proposed from the parts' extent and the CAD convention; front from the steering rack. Without a rack the
  front axle is a guess (low confidence): check the triad.
- Tested on synthetic assemblies only; real CAD exports (Creo, SolidWorks, CATIA) are not part of the tests.
