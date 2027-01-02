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

## The quick path: Accept and check

Most files need no step-by-step review. After the file is read, step 1 offers **Accept and check** with the loaded
radius of each axle (filled with the tyre's radius in the CAD, which is usually drawn unloaded: type the loaded
radius if you know it). One click confirms the proposed frame, accepts every proposed point (high, medium and
suggested), and runs the checks of step 4 (`POST /api/step/express`):

- a frame proposed below high confidence (which axle is the front, or which way is up, is inferred) stops on step 2
  first, with the reason in one line; **Confirm the frame and continue** goes on (`frame_ok`);
- a point proposed at low confidence is never accepted: it is listed ("Not taken: low confidence") and asked for
  with the missing ones. One on a right corner (used for the symmetry check only) does not hold the import up;
- nothing missing: the wizard opens step 4 with the results. What was taken at less than high confidence is listed
  under "Accepted for you at less than high confidence", on step 3 and step 4, frame first, then one item per axle
  whose uprights nothing holds in the CAD (the toe they are turned to, and where that toe came from: the default or
  typed in step 2), then the points; each with a **Go to** that opens it in step 3 (or step 2);
- points the CAD does not hold (a tie rod or a rack left out): the wizard stops on step 3 showing only those rows,
  with the ways to give them (below); every corner is checked as soon as its points are complete. A fill that gives
  every point left goes straight to step 4 (its note shown there); otherwise **Check and save** opens it.

When the loaded radius is the radius of the tyre drawn in the CAD (the default), step 4 says so: a CAD tyre is
usually drawn unloaded, so every height in the vehicle frame is off by its deflection. Correcting it in step 2 moves
the origin (the wizard says by how much); points typed in the vehicle frame or mirrored keep their meaning and move
with it. If express fails part way, the frame, the points and the loaded radius are put back.

Clicks from a STEP file to a saved car: Browse (the file is read on choosing it), Accept and check, Save hardpoints
and project, OK in the save dialog; with a frame below high add Confirm the frame and continue; with points missing
from the CAD add Fill missing from a hardpoint file and the file. The four steps stay available for anyone who wants
to review each point.

## Points that do not exist yet: Skip

A car in design often has no steering rack yet, so its tie rods are nowhere. **Skip: not designed yet** (on the
missing row, on the missing banner per axle, on the step 4 error, and on the step 2 stop as "Confirm, and skip the
front steering: not designed yet") is the user's explicit choice, never automatic, and never silent: step 4 shows one
"Assumed or skipped" line, and saving is not blocked.

- **Steering** (TRO, TRI; a toe link at the rear): the tie rods (toe links) of both corners of the axle are
  *assumed for zero bump steer at design* (`suspkin.cad.pick.assume`). An axle with fixed toe links (most rears)
  has no steering, and the wizard never calls it one: its links are "toe link (fixed, no steering)" in the rows,
  the corner diagram, the step 2 axle and the free-upright box, and the skip reads "Skip the rear toe links (fixed,
  no steering): not designed yet", assumed so that the toe does not change over bump. The outer point, when it is missing too, goes
  on a 70 mm steering arm at the wheel centre's height, perpendicular to the kingpin, behind it (in front when the
  rod's outer end is behind). The inner point comes from three-position synthesis: with the toe held, the wishbones
  move the upright to -10, 0 and +10 mm of wheel travel; the three positions of the outer point lie on a circle, and
  every point of the circle's axis keeps the tie rod's length through all three, so the toe does not change. The point
  of the axis at the outer point's fore-aft position is taken (a rack straight across the car). This is the analytic
  form of the classic rule that the tie rod points at the instant centre of the upright's motion with the length that
  matches the arms (Milliken and Milliken, *Race Car Vehicle Dynamics*, 1995, chapter 17 "Suspension Geometry", bump
  steer; Reimpell, Stoll and Betzler, *The Automotive Chassis*, 2001, chapter 3). On the example cars the bump steer
  at design is under 0.05 deg/m and the toe changes under 0.01 deg over +-25 mm. The points are labelled "assumed:
  steering not designed", low confidence, in the checklist, the picks file, the hardpoint files' provenance (read by
  the app's point properties), the project (`cad.assumed`), the readouts and the toe plot ("bump steer zero by
  construction, not measured"). The setup checker shows `steering.assumed` as an info item and does not run the bump
  steer and Ackermann checks ("not measured"). The line also says where the rack goes: "for zero bump steer the inner
  tie-rod points go at x, z, y +-..., a rack about N mm between the inner ball joints".
  The skip assumes only what is missing (or already assumed): a corner whose tie rod is in the CAD keeps it, and
  `cad.assumed` names the corners and points that are assumed. When the inputs cannot give a real steering (the
  wishbones lock, the toe cannot be held, a tie rod shorter than 100 mm or longer than 700 mm), the skip is refused
  with the reason, never a silent fallback. The step 3 note that asks for the front tie rods the CAD does not hold
  ("give TRO and TRI") says only what is still missing of them, and goes once they are given, skipped or assumed. The steering arm is placed without the brake disc and rim: the note says
  to check that it clears them.
- **The assumed steering follows its geometry.** In the wizard it is placed again after every change of a point it
  rests on (a pick, typed or mirrored point, a fill, an undo, a choice of alternative, a relabel, a toe or origin
  change, a picks file on a revised STEP file, whose rows keep their "assumed" label). Put back (or Undo on one
  assumed row) gives the row back as missing; it is never assumed again by a later change, and the skip record names
  only what is still assumed. The hardpoint file stores the assumed values and a frame-free signature of the points
  they rest on (LF, LR, UF, UR, LBJ, UBJ, WC, SP: their distances). Everywhere after the export (the setup checker,
  the point properties, the readouts, the toe plot, the report and the simulation setup) the current points are
  compared with it: unchanged, the steering is assumed; a point it rests on moved, it is stale ("the assumed
  steering no longer gives zero bump steer: place it again or design it"), the bump steer is measured and checked,
  and `steering.assumed` is a warning; the assumed points themselves all moved, the steering is designed and nothing
  says assumed any more.
- **Damper** (RD or DC of a left corner with a rocker): the axle's damper is left out (topology damper none); the
  corners still move, without a wheel rate. The other side's point can also be mirrored instead. Step 3 shows the
  skip with "Put the damper back" (it goes back on what it was attached to), step 4's line has the same button, the
  hardpoint file's provenance says `skipped: damper`, the setup checker lists `topology.skipped` as an info item and
  the report's Assumed section lists it. A topology change that gives the axle a damper again ends the skip.
- **A right-corner point**: the right side only feeds the symmetry check, so the point is left out of it.

Other points (the wishbones, the upright, the wheel) cannot be skipped: the corner does not move without them; they
can be picked, entered, mirrored or filled from a hardpoint file.

## Points the CAD does not hold

- **Fill missing from a hardpoint file…** (step 3, `POST /api/step/fill`, `suspkin.cad.pick.fill`): a suspkin
  hardpoint file (`suspkin.hardpoints/1`, any frame, units and origin), a project (`suspkin.project/1`, its front and
  rear files) or the team workbook (`python -m suspkin import-xlsx` format, read with `suspkin.io.xlsx_import`). Its
  points are brought into the vehicle frame by its own conventions, then into the STEP file's axes with the
  confirmed frame and origin, and aligned by the points both hold: a least-squares rigid fit (rotation and
  translation, Kabsch; never a scale; in mm whatever the file's unit) on the points found in the CAD geometry as it
  sits (not typed, suggested or turned points), since the two origins (and a small pitch of the axle) may differ.
  Both sets are already in the STEP file's axes, so the fit is a check as much as an alignment. Nothing is filled
  when the shared points cannot tell a wrong file apart: fewer than six unless they are on two corners; on a line or
  in a plane (three points, or the four wheel centres: a mirrored or left/right-swapped file fits a plane exactly
  with a half turn); a mirror image; a turn above 3 deg. Nothing is filled either when the alignment is poor: an
  RMS above 2 mm, one residual above 3 mm, or an error above 3 mm at the farthest filled point (the residual
  scaled by its distance from the shared points); **Fill anyway, at low confidence** then fills with the RMS in
  the note. An origin more than 50 mm from ours is asked about (**Fill with its own origin**). The RMS, the number
  of shared points, the worst ones and the file loader's own warnings (a wheel centre on the wrong side) are always
  reported. Only the missing rows are filled: status typed, medium confidence, the note "from <file>" (kept in the
  picks file).
- **Mirror from FR** (or the other side, `POST /api/step/mirror`): for any missing (or typed) point whose other side
  has a point, the mirror image about the vehicle's centre plane: typed, medium when the other side's point is CAD
  geometry, low otherwise.
- **Enter coordinates**: the axes are said in words next to the fields from the confirmed frame ("in the STEP file's
  axes, mm: X left, Y up, Z forward"); a toggle takes them in the vehicle frame instead (x forward, y left, z up
  from the origin), as the checklist shows them.

## Live check and culprits

When a point is typed, filled, mirrored or picked, each corner of that axle is checked at once in the background
(the same kinematic check as step 4: bump -25 to +25 mm, rack -15 to +15 mm, mobility) on its current points
(confirmed, else proposed); the result is on the corner in step 3 ("This corner solves ..."). When a corner does not
solve, `suspkin.cad.pick.culprit` says why: it follows the linkage one link at a time (the lower wishbone turned
about LF-LR, UBJ on its circle about UF-UR at the upright's length, TRO on its circle about the kingpin, PI on its
circle about the rocker axis) until a link cannot reach, and names that link, its length, the bump or rack travel
where it locks, and which point is probably wrong among those that decide whether the link reaches: the tie rod's
TRO, TRI and the kingpin LBJ, UBJ; the rod's PO, PI, the rocker axis RA1, RA2 and the points of the body carrying PO.
Suspects are ranked by where each point came from: typed by hand first, then filled from a file or mirrored,
suggested or low confidence, medium; an exact CAD point is never named: when every point of the link is CAD
geometry the message says no typed or uncertain point is suspected. The other side's length of the same link and the
usual range for an FS car are added as hints. For example: "the tie rod
(TRO to TRI) is 412 mm long and locks at -10 mm bump: TRI is probably wrong (TRI typed by hand); the FR side's is
330 mm". The suspect row is marked and the corner's note has a Go to. A typed tie rod that solves but steers more
than 1 deg over the bump travel is noted too. The checks run one at a time in one background thread, the latest
per corner (a superseded one is dropped); every result is dropped and checked again when the frame, the origin, the
toe, the topology or a picks file changes what the points mean, and after any undo. Points typed or filled stay a
warning in step 4 even when their corner solves (solving shows they are consistent, not that they are right).

## Picking a face: the joint's centre

A click on a face (**Pick a face**, `POST /api/step/snap`) snaps to the joint feature of that part, from the
detection's own features and exact snaps (`detect.pick_features`), never to the clicked surface when a joint is near:

| What was clicked | Where the point goes | Shown as |
| --- | --- | --- |
| a ball, a rod end or a spherical bearing (any face of the part) | the sphere centre | snapped: sphere centre |
| a bolt shank or a lug of a clevis that holds a ball | on the bolt's axis, midway between the lugs | snapped: bolt axis, clevis mid-gap |
| a lug or bolt of a pivot with a gap (an empty clevis too) | the same rule | snapped: bolt axis, clevis mid-gap |
| a bush, or a bore of a pivot | its mid-plane on its axis | snapped: bush mid-plane, on its axis |
| a rocker's pivot bearing | the bearing's mid-plane on its axis | snapped: bearing mid-plane, on its axis |
| a rocker's pivot bore, its bolt or bracket (no bearings) | both ends of the bore on the axis, to choose | snapped: rocker pivot axis at the bore's start or end |
| a part whose bore axis runs through a ball (a wishbone tube's end, a rocker eye, a damper eye) | the sphere centre | snapped: sphere centre, on this part's bore axis |
| a hub bearing, a tyre or rim face of a wheel feature | the wheel centre or the spin axis point | snapped: wheel centre, spin axis point |

A feature of the clicked face itself is taken up to 80 mm from the click, one the part only hosts up to 40 mm. When
several joint features are that near (a rocker plate between its pivot and its eyes, a pivot bolt with its two
bore ends), all are offered and none is preferred: the user chooses ("3 joint features are near the click: choose
the one that is RA1"). With no joint feature near the click, the point stays on the exact face where it was clicked
(`surface_point`), labelled "on a surface, not a joint centre: check it", at low confidence; step 4 lists every such
point ("Picked on a surface, not a joint centre: RL PO") and the checks give it a warning with a Go to. The face's own
snaps (sphere centre, cylinder axis, circle centre, vertex, fits) are still listed below. A joint pick is the
detection's exact snap: picked by the user, high, its label kept in the row, the picks file and the step-4 counts
(a pick is never counted as found automatically).

## The corner diagram

While points are missing (or one is selected) in step 3, the right pane shows a generic double-wishbone corner seen
from the front (a tie rod to a rack at the front, a toe link at the rear; pushrod, pull rod or a damper on a
wishbone as the axle's topology): every point named in plain words ("Tie rod inner"), the missing ones red, the
selected one highlighted. The drawing and the words under it say where each point came from: found in the CAD
(filled), proposed below high confidence (an orange ring: check it), typed, mirrored or filled from a file (hollow),
assumed or skipped (dashed), missing (red). The rod's outer end and a damper not on a rocker are drawn on the body
the topology attaches them to, and the steering link is a tie rod or a toe link as the topology says. The drawing is
a group of buttons for a screen reader, each point named with its state. Clicking a point selects its row; "Show in 3D" opens the 3D view at
the point (or at the corner's wheel centre for a missing one). Diagram and 3D view are a toggle in the pane's header.
Points are spelled out wherever a user reads them: "Tie rod outer (TRO)".

## Step 4: only what needs the user

Step 4 shows the errors (each with a fix button: Go to, and Skip where the point can be skipped), one "Assumed or
skipped" line, a line listing the points picked on a surface (not a joint centre), and one line "N points found
automatically, M at medium confidence: Show". The engine counts N (`summary.found_auto`, each row's `auto`): the
rows whose point is the detection's own proposal, accepted unchanged. A point picked, typed, mirrored, filled,
assumed, chosen among the alternatives or suggested from the other side is not counted, and neither is a proposal
not accepted yet; M is how many of them are below high confidence (`summary.found_auto_conf`). Behind Show: the
accepted list, the warnings and the kinematic summaries. The CAD parts and their bodies and the picks file are in a closed
"Advanced" section; no part is ever selected unless the user selects it (a selection never carries over from another
file). The tyre-radius note is a hint at the loaded-radius field.

A rod end whose CAD ball sits up to 1 mm off its bolted clevis, radially, is kept at high confidence: the clevis point
is the rod end's hardpoint by rule. Only when the clevis itself is consistent: the bolt's axis on its lug bores within
0.1 mm, and the ball centred along the bolt within 0.1 mm (a ball shifted along its bolt is an asymmetric spacer stack:
the joint may be the ball, not the clevis midpoint). A ball shifted 0.8 mm along its bolt, a bolt 0.5 mm off its
bores, an offset beyond 1 mm, or no bolt: medium.

## Workflow (four steps)

1. **STEP file.** The native Open dialog in the desktop app (a path field in a browser). The file is read in a
   persistent worker process, outside the import's lock: the server keeps answering (the import state reports
   `loading` with the progress), and **Cancel** (or Escape, or closing the wizard) stops the reading at once, killing
   the worker; the next file starts a new one. A cancel that arrives before the load it cancels is sent again
   until that load answers. Then the model is recognised. Shown:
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
   the exact rotation is kept. **Uprights free to steer**: an upright that no tie rod or toe link holds in the CAD
   can sit turned about its kingpin. The step shows each wheel's CAD toe (toe-in positive, atan2(a.x, a.y) of the
   outward spin axis, as the model reports it) and the toe the free uprights are turned to. Steering turns both
   wheels of an axle the same way, so un-steering removes that common turn and keeps the static toe: by default
   both free uprights are turned to the mean of their two toes (the two then mirror images); one free upright
   whose partner is held is turned to the partner's toe. Uprights that are mirror images (not steered) are not
   turned. A toe typed here overrides the default ("Use the default" restores it); "Keep the CAD position" leaves
   them as they are. Either way the points of a free upright are at most medium (where it sits is not CAD
   geometry). On an axle with fixed toe links (no steering) the box says so: "Rear upright: no toe link (fixed,
   no steering) in the CAD", and its uprights are "turned", never "steered".
3. **Hardpoints.** A checklist per corner (FL, RL exported; FR, RR for the symmetry check): status (proposed,
   confirmed, missing), confidence, coordinates in the vehicle frame. Selecting a row highlights its face (accent)
   and its part, dims the other parts (or shows only that part) and lists the evidence and the alternatives.
   Actions: Confirm (Enter), Confirm all high-confidence, Undo, choose an alternative, **Pick a face** (click a face
   in the view: the engine snaps it exactly and offers the modes that apply, a fit only with an explicit "accept a
   fit", labelled fit in the files; see Picking a face), Enter coordinates (the axes are named next to each field:
   "X left" in the STEP file's axes or "x forward" in the vehicle frame; the toggle between the two is shown pressed,
   Apply says which ("Apply in the vehicle frame"), and the row and its properties say which axes a typed point was
   given in), your own name for the point. Link lines are drawn between the points (solid when both ends are confirmed, dashed while proposed).
   What the CAD does not hold is asked for: a banner lists the missing points per corner ("Go to" the first one),
   each is picked on a face or typed. A member the CAD holds on one side only is **suggested** from the other side
   (status Suggested, never high) and listed too: check each one before confirming it.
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
| wheels | coaxial clusters of cylinders and tori across parts (rim, tyre, disc, hub, bearings). Each wheel's radius is its tyre's outside (the widest round part, below), never a torus's R + r (a fillet on a hub or upright can be larger than the tyre). A line that carries two wheels (left and right without camber) is split at its wheel features (the largest radii), and only what lies within 250 mm of each wheel stays with it, so driveshafts and a spool between them never merge the two. Of the candidates (60 mm radius or more, two features or more; one per place), the four that form a car: two axles of two wheels whose spin axes are parallel within 15 deg and whose centres differ along them, similar radii (within 15 % on an axle, 60 % between axles), the two axle lines parallel and side by side (wheelbase at right angles to them, 500 mm or more); tyre or rim evidence first, then the radius. A round part that is not one of them (a steering wheel, a sprocket) is reported and ignored. Without four, one axle (or one side) is kept and the frame is set by hand |
| spin axis | the hub bearing bore: the bore of the part (the upright) that the wheel bearings fit into (a bore face of the ring's outside radius), not the tyre's own axis: a wheel assembly mated a little off the upright's axis gives the same spin axis |
| WC | the mid-plane of the tyre's axial extent: the tyre is the round part on the spin axis with the largest radial extent (OpenCascade's tight bounding of its exact faces in the axis frame; 100 mm radius or more, a quarter of its radius wide), its mid-plane snapped exactly (a face of revolution spanning the whole width at its mid-plane, or the midpoint of the faces at both ends, mode `axis_extent`), projected onto the spin axis (`axis_point`; the offset is in the evidence). Sidewall and shoulder tori need not be symmetric. High when the rim's mid-plane (the next round part) agrees within 1 mm, medium with one round part, low for both when they disagree. An exact feature on the same plane (a tyre torus, two equal shoulder tori, the rim barrel) gives the snap when there is one. Without a round part (no analytic tyre or rim): the older features (torus, shoulder pair, rim barrel), else missing |
| SP | midway between the wheel bearings that fit the hub bearing bore (two rings: the midpoint of their mid-planes, on the spin axis); one ring: its mid-plane; high. Without a housing: a bearing ring that sits in a bore on the axis, or that bore (a ring that fits nothing, such as a driveshaft's CV joint, is ranked after) |
| joints | sphere centres of radius 3 to 40 mm covering 20 % or more of a sphere (a ball and its race are one joint); pivots: hole runs of radius 2.5 to 45 mm and length 4 to 160 mm on axes that carry no ball and are not a wheel axis, clustered by touching extents (a bush, its bracket lugs and the bolt are one pivot). The pivot point is the mid-plane of the joint, as the hardpoint loader's inboard-pivot rule: the bush's (a hollow part of one run); without a bush, the bore of the member that sits between the other parts' lugs (a welded wishbone's insert); else the mid-plane of the joint's whole axial extent (the midpoint of the outer ends of the two outermost lugs, an exact `midpoint` snap). Never a single lug. When the member's bore and the extent disagree by more than 0.5 mm the pivot is medium. Other bores of the pivot are alternatives |
| clevises | a ball whose centre is within 5 mm of a bolt's axis (a solid cylinder of 1.9 to 6.5 mm radius, never a ball's or race's own pin), or of lug holes, sits in that clevis: the clevis point is on the bolt's axis, midway across the free gap between the lugs (spacers, washers and lugs of other parts merged into runs; the ball's own housing around it left out), an exact `axis_point` of the midpoint of the two lug faces' ends. The offset between ball and clevis is the CAD's mate error. A clevis with nothing in it (a member left out) is a pivot of its own; a clevis that is a pair of spacers around an eye with no ball gives its gap too |
| members | the assembly tree: two to four ball joints whose balls share one sub-assembly (and no more) are one member (a wishbone with its three spherical bearings, a rod or toe link with its two rod ends); its three ball joints in one sub-assembly make a wishbone high. The upright is the hub bearing bore's part with the lugs, bolts and spacers of its own sub-assembly (when that sub-assembly is not the wheel's). Parts named concept or sketch are left out of the recognition (named in the notes) |
| hosts, links | a part hosts a joint when one of its spheres has that centre or one of its coaxial sets has its axis through the joint within its extent and 12 mm. Two joints are linked when a cylinder of one part lies on the line through both (covering at least a quarter of the segment): tubes, rods, damper bodies, springs. A pivot is met by its axis (the closest approach of the two axes, within the pivot's axial extent and 20 mm), so a tube aimed at the pivot is found whichever bore gives its point. Tolerances below |
| upright | the part with a hole on the wheel's axis (the hub bearing bore) hosting two or more ball joints; without one, the joints inside the wheel |
| wishbones | two inboard joints each linked (or sharing a part) with one upright ball joint, at 10 to 150 deg, 60 mm or more apart; bushes on one common axis add confidence. Lower or upper by the ball joint's height, front or rear pivot by x |
| rocker | a part with a pivot bore hosting two or more eyes (a ball joint, or a bore with something in it: never a bare hole, a rocker drilled for other motion ratios); ranked by: an eye linked to a joint on an arm or the upright (the rod), a pivot that carries something, the rod acting across the lever arm (pivot to rod eye) rather than along it, two equal bearings on the pivot, then the chassis parts on its axis and its length. RA1 and RA2: the mid-planes of the two pivot bearings when there are two, else the bore's ends (RA1 the rear one) |
| rod | a rocker eye linked (a tube, or one sub-assembly) to a joint on an arm or the upright (its part or sub-assembly, or the nearest arm triangle within 80 mm): pushrod when the rocker eye is above the outer end, pullrod below. Overlapping alternative designs of the rod (each its own sub-assembly; a rod end shared by several designs counts for each) are ranked by name: marked old or concept last, then the longest common name prefix with the corner's other members; never averaged, the others are alternatives and every design is named in the notes. A name proves nothing: when the designs' rod ends disagree by more than 0.1 mm, PO and PI are at most medium |
| coil-over | another rocker eye linked to a joint on no moving member (DC); without a rocker, a link from an arm or the upright to a chassis joint is a direct-acting damper. No coil-over in the CAD: the chassis eye is a mount of its own (a small sub-assembly holding one eye) whose axis is parallel to the rocker's free eye, 100 to 400 mm away: medium (several: low) |
| tie rod | the remaining upright joint linked to an inboard joint that is not on a wishbone's pivot axis; high only for a two-force link with a ball or rod end at both ends; rack when a cylinder lies on the line through both inner tie-rod joints of the axle (the rack housing or bar), else a fixed toe link. A front axle with no tie rod in the CAD gets a rack topology and its TRO and TRI are asked for |
| link ends | PO, PI, TRO, TRI, RD and DC are the mounting member's clevis point (a rod end's place along its link is its thread's, not a design point); the ball is an alternative when they disagree. LBJ, UBJ and the inboard pivots are the ball's centre (a spherical bearing in its member); the clevis is an alternative when the ball is off its bolt |
| missing members | a member found on one side only: suggested on the other from the mirror image, snapped to a clevis with nothing in it within 5 mm (medium, exact from the clevis) or the mirror image typed (low); the key stays missing until the user confirms the suggestion. Missing on both sides: missing, asked for |
| free uprights | per corner: no TRO or TRI found (nothing holds the upright). Its WC and SP (and TRO, or PO on the upright) are at most medium. Turned about the kingpin (LBJ to UBJ, snap `turn`; the CAD position the first alternative) when it sits turned: both of an axle free and steered (half the difference of their toes above 0.05 deg): to 0 deg toe, or the toe set in step 2 (each free upright turns on its own, so neither its CAD toe nor the mean of the two is design intent; mirror-image free uprights are not turned, their static toe kept); one free and more than 0.25 deg off its held partner: to the partner's toe. A suggested point on a turned upright (its clevis found where the upright sits in the CAD) is turned with it. A picks file's turned point is never re-turned in a revised file whose upright moved: it is reported changed |
| corners | each joint belongs to the corner on its side of the centre plane (between the left and right wheels) and on its axle (its forward coordinate against the midpoint between the axles), so a joint near the centreline or between the axles never flips side; without four wheels the nearest wheel |
| frame | lateral from the left and right wheel centres, forward from the two axles; up: where the parts other than the wheels reach farther from the wheel centres, with the CAD convention of a positive up axis; front: the axle with the steering rack (high); without a rack: the axle with no links when the other axle has links from its uprights to inboard joints, taken as toe links (medium: a rear axle whose toe links are left out looks the same); when those links are a mirrored pair of balls on one lateral line they may as well be a rack's two ends, so the front is a guess (low); one side's tie rod only, its inner end on a lateral bar or housing (the rack): that axle (medium). How the free uprights are turned is never front or rear evidence. Until the user confirms the frame, a front or up below high caps every point at that confidence (a wrong front names every corner wrong) |

**Confidence** comes from the evidence, never by default. High: the role comes from geometric evidence (hosts,
links, a coaxial pivot pair, a two-ball tie rod, a rocker with its rod or damper) and the point is an exact snap;
medium: a fallback (one wheel-centre feature, a single piece of arm evidence, a pivot whose bore and extent
disagree, a link that is not two balls); low: alternatives, and every role guessed by elimination in a corner whose
two wishbones were not both found (the tie rod, rod, rocker and damper there); every role is at most medium when the
upright was not identified by its hub bearing bore. Then each proposal is **cross-checked against its mirrored
partner** (FL with FR, RL with RR): the mirror image about the centre plane between the two wheels must agree within
3 mm, else both are low with the distance; a point whose partner was not found is at most medium; differences of
more than 0.5 mm (and up to 3 mm) are listed in the notes without lowering anything. A ball and its clevis that
disagree by more than 0.1 mm make the point medium with the offset. So "Confirm all high-confidence" only confirms
points that are exact, found by their role's evidence and symmetric.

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

Every message has a plain fix and a **Go to** (the point, corner or step it is about; `issues` in the answer of
`/api/step/validate`); a corner that does not solve gets the culprit of the live check.

No check may be a false alarm on a valid FS car. The thresholds were reviewed against what a real car can do:
link lengths 10 to 1000 mm on links only (not on two points of an axis: a rocker's bearings can be 9 mm apart);
median point spacing 10 to 5000 mm (units); track 900 to 1600 mm and wheelbase 1525 to 2000 mm (FS rules: 1525 mm
minimum); the s06 input checks (collinear points under a condition number of 1e3 or 1 mm, zero-length links under 1
mm, the design residual, rank and a 0.1 mm perturbation) fail only on degenerate geometry; bump +-25 mm is the
travel the FS rules require; rack +-15 mm is less than an FS rack moves; a pose away from design that does not solve
is a warning, only design is an error; asymmetry above 0.5 mm is a warning.

## Accuracy (measured, synthetic STEP files of the generic FS car, `tests/unit/test_step_import.py`)

| case | result |
|---|---|
| unnamed flat assembly, Creo frame (+Z forward, +Y up), origin offset | 64 of 64 hardpoints, all high confidence, largest error 2e-12 mm; frame +Z / +Y, front by the rack |
| pullrod front (upper wishbone), pushrod rear | all found; topology pullrod on the upper wishbone |
| misleading names (lower arm called "upper A-arm", German and random names), SolidWorks-like −Z forward | all found |
| CATIA (−X forward, +Z up) in metres; ISO in inches; a car 25 deg off the CAD axes | all found (< 1e-9 mm; rotation within 1e-9) |
| tie rod and coil-over left out | reported missing with the reason; the rest exact |
| robustness (`tests/unit/test_step_detect_robust.py`, `realistic_car(options=...)`) | welded one-piece wishbones between 5 mm lugs and bushes welded into the tubes: all exact (before: 18 mm along the pivot axis, or every wishbone missing); a filleted tyre (two shoulder tori): WC exact, high (before: 65 mm off, high); no analytic tyre or rim: WC missing, the rest exact (before: WC on the brake disc, 55 mm inboard); a steering wheel in the cockpit: ignored (before: 53 confident mislabels); per-part placement noise 0.005 and 0.03 mm: every point within the noise (before: TRO/TRI high 190 and 237 mm off, or 32 missing); rear driveshafts and a spool on the spin axis: 4 wheels, all exact, the drive line not on the upright (before: 3 wheels, no frame); a member left out: the roles guessed by elimination are not high |
| real-CAD habits (`tests/unit/test_step_realcad.py`, `realistic_car(options=...)`, named sub-assemblies) | cambered and toed wheels, a tyre drawn as a cylinder with unequal shoulder tori, tyre and rim 0.3 mm off the upright's axis, spherical bearings at the inboard ends, a rod end 0.5 mm off the bolt of its clevis, a toe link 3 mm off both bolts, the front tie rods and rack and the rear-left toe link left out, the front uprights turned about their kingpins (2.8 deg of steer, unequal toe), three overlapping pushrod designs (one marked _OLD), a concept sketch and a datum-only part: frame +Z / +Y, the front from the toe links at medium (every point at most medium until the frame is confirmed); every proposed point exact (< 1e-3 mm, the turned front WC and SP < 1e-6 mm at the toe set, the toe checked with the model's own function); the clevis points medium with the offset; the rear-left toe link suggested from its empty clevises (medium, exact); the front tie rods missing and asked for; the current pushrod design used; no high point off the truth. The same mate errors in a flat, unnamed file: nothing confidently wrong |
| review cases (`tests/unit/test_step_realcad.py`) | the rack left out with the front tie rods present and the rear toe links left out with the rear uprights turned: front a guess (low), nothing high; both rear toe links left out at a static toe: nothing turned, exact, medium; one free upright turned 1 or 3 deg: turned to its partner's toe, exact, medium, the suggested TRO turned with it; overlapping rod designs under any names whose rod ends disagree: PO and PI medium, every design named; designs that agree: high; a turned pick in a revised file with the upright moved: changed |
| revised file with the upper wishbone moved 2 mm | every pick found: UF, UR, UBJ moved by exactly 2 mm, the rest unchanged; typed points kept |
| part bodies | 198 of 199 parts by their features, the frame tubes by the fallback (chassis): all correct |
| whole wizard (server routes and Playwright) | the opened car's camber, toe, roll centre, motion ratio and damper length over bump and rack equal the known car's to 6e-12 (asserted 1e-6) |

## A long session keeps its points (the session fuzzer)

`tests/unit/step_fuzz.py` drives the routes through random sessions of 15 to 40 actions: express, the frame
confirmed, swapped, flipped and set again by its axes, the loaded radius, the toe, confirm and undo, choices,
picks on the corner's faces, typed and mirrored points, skip and put back, fill from a file, topology changes,
picks saved and loaded (at once or later), the unit and the file read again. After every step: a row the fresh
detection found at high confidence is still there, at the same point and still high, unless the user changed that
row (by name in the proposed frame, by point in another); no two engine-made rows of a corner share a point; "by
elimination" never appears on a corner whose wheel had both wishbones; the summary agrees with the rows, the
found-automatically count with the rows it counts, and the import's unit with its detection's. The repository runs
it on synthetic cars with a team's CAD habits (`tests/unit/test_step_session.py`). It found that a unit change
("the numbers are in: cm" or inches) crashed the recognition and kept the old points under the new unit, every
vehicle coordinate off by the unit's factor: the recognition no longer crashes, and a unit change whose
recognition fails changes nothing.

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
- Developed against a team's real Creo assembly (hundreds of parts, overlapping old designs, members left out, mates that
  are not exact); that file is confidential and not part of the tests: its habits are reproduced synthetically
  (`realistic_car` options). SolidWorks and CATIA exports are tested synthetically only.
- Mates: a ball within 5 mm of a bolt is taken to sit in that clevis; a rod end farther off its bolt, or a member
  whose sub-assembly is not mated at all, is not recognised (pick it).
- A member missing on both sides (front tie rods and rack) is never invented: type or pick its points. A suggestion
  from the other side assumes a symmetric car (check it).
- Free uprights are turned about the kingpin from LBJ and UBJ; a steering arm modelled without a clevis gives no
  TRO.
- Datum-only parts (datum points exported without geometry) give nothing to snap: they are listed in the warnings;
  exporting the datum points as geometry (points or coordinate systems) gives named, exact points.
