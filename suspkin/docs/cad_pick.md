# CAD pick engine (`suspkin.cad.pick`)

The headless engine behind a click-to-pick GUI. The desktop app's Import STEP wizard adds automatic recognition on
top of it (`suspkin.cad.pick.detect`, `docs/step_import.md`): every hardpoint is proposed from the exact faces and
the user confirms it; `PickSession` still assigns only what the user confirmed. The user picks every hardpoint by clicking on a 3D STEP assembly.
**Automation is off**: the software never assigns a hardpoint on its own. A click lands on a mesh triangle, the
triangle's face ID names an exact B-rep face, and `snap` takes the coordinates from that face's analytic surface or
edge (`BRepAdaptor_Surface` / `BRepAdaptor_Curve`). They never come from the mesh. The hardpoint YAML stays the single
source of truth (`docs/cad_link.md`). Picking only writes it.

Needs OpenCascade: `pip install suspkin[cad]` (`cadquery-ocp`, module `OCP`). Importing `suspkin.cad.pick` works
without it. Loading a file then raises `ImportError` naming the extra.

```python
from suspkin.cad.pick import load_assembly, snap, axis_axis, PickSession, save_picks, relocate

asm = load_assembly("car.step", deflection=0.1)          # mesh for the viewer + exact faces
r = snap(asm, face_id, "sphere_centre")                   # face_id from the clicked triangle
s = PickSession({"suspension": "double_wishbone", "steering": {"type": "rack"},
                 "rod": {"type": "pushrod", "attach": "upper_wishbone"}, "damper": {"attach": "rocker"}},
                step=asm, symmetric_partner="FR")
s.assign("LBJ", r)                                        # only the user assigns
s.set_frame(preset="creo", ground=ground_pick, centreline=centre_pick, axle_line="WC")
s.set_wheel(loaded_radius=230.0)                          # unless CP is picked
s.validate(); s.export("data/car_front.yaml")
save_picks(s, "car_front.picks.yaml")
report = relocate("car_front.picks.yaml", "car_rev_B.step")
```

## 1. Loading: `load_assembly(step, deflection=0.1, angular_deflection=0.5, mesh=True) -> Assembly`

The file is read through XCAF with `suspkin.cad.step.read_step`. Every component placement is multiplied into its
parent's, so **every coordinate is in the global frame of the STEP file (the root assembly), in mm**. OpenCascade
converts the file's length unit on reading. `Assembly.units` reports the unit found in the file
(`step_length_unit`: `mm`, `m`, `in`, …, `mm_per_unit`), using the CAD link's `step_length_unit`. An unrecognised
unit is a warning. A file OpenCascade cannot read raises `ValueError`.

| `Assembly` field | content |
|---|---|
| `path`, `sha256` | the file and its hash (provenance) |
| `units` | `{step_length_unit, mm_per_unit, note}` |
| `instances` | one `Instance` per placed part: `index`, `path`, `occurrence`, `names`, `part`, `placement` (4 × 4, mm, global), `first_face`, `n_faces` |
| `faces` | one `FaceInfo` per face: `id` (global, 0-based), `instance`, `index` (1-based in the part), `surface`, `signature`, `ref` (a `FaceRef`) |
| `mesh` | the viewing mesh (`Mesh`, below), or None with `mesh=False` |
| `csys`, `csys_note` | named coordinate systems (section 5) and what was read |

Helpers: `asm.face(id | FaceRef | dict)` returns the `FaceInfo`, or None. `asm.find_instances(path)`,
`asm.faces_of(path, occurrence=None, surface=None)` and `asm.summary_rows()` (the `list-faces` table) are also
available.

### Mesh and face-ID data format (what the GUI renders)

| `Mesh` field | dtype, shape | meaning |
|---|---|---|
| `vertices` | float64 (V, 3) | vertex positions, mm, global STEP frame |
| `triangles` | int32 (T, 3) | vertex indices. Counter-clockwise seen from outside the solid (the face orientation is applied), so `cross(v1 − v0, v2 − v0)` is the outward normal |
| `face_id` | int32 (T,) | global face ID of each triangle, an index into `Assembly.faces`. **This is what a click returns** |
| `face_instance` | int32 (F,) | instance index of each face, an index into `instance_paths` / `Assembly.instances` |
| `face_surface` | str (F,) | surface type of each face: `plane`, `cylinder`, `cone`, `sphere`, `torus`, `bspline`, `bezier`, `revolution`, `extrusion`, `offset`, `other`, `tessellated` |
| `instance_paths` | str (I,) | instance paths |
| `deflection`, `angular_deflection` | float | the tessellation settings (mm, rad). Viewing only |

Each face has its own vertices, and faces are not welded, so a face can be highlighted by masking
`face_id == k`. `Mesh.to_arrays()` returns the arrays as a dict (`numpy.savez`, GPU buffers). The CLI's
`list-faces --mesh m.npz` writes exactly these arrays.

### Face reference (`FaceRef`), stable across sessions

| field | meaning |
|---|---|
| `instance` | instance path: the instance (or part) names from the root, joined by `/`, e.g. `CAR/SUSPENSION/CORNER/LBJ_BEARING` |
| `occurrence` | 1 for a unique path. Identical parts under the same names count 1, 2, … in file order |
| `face` | 1-based face index within the part (OpenCascade's indexed face map of the part, fixed for a given part definition) |
| `placement` | the instance's global placement (4 × 4, mm). With it, `local_signature` gives the face's signature in part-local coordinates, which relocation verifies |
| `signature` | `surface`, `params` (sphere/cylinder `radius`, cone `semi_angle` (rad) and `ref_radius`, torus `major_radius` / `minor_radius`, B-spline degrees and pole counts, tessellated triangle count), `area` (mm²), `centroid`, `position` (sphere `centre`, cylinder `origin` + `axis`, cone `apex` + `axis`, torus `centre` + `axis`, plane `origin` + `normal`). All values are global |

`FaceRef.to_dict()` / `FaceRef.from_dict()` give plain YAML/JSON.

## 2. Snapping: `snap(assembly, face_ref, mode, hit_point=None, *, end=None, edge=None, hit_tol_mm=1.0)`

`face_ref` is a global face ID, a `FaceRef` (or its dict) or a `FaceInfo`. `hit_point` is the clicked mesh point
(mm, global). It is used only to *choose* something: which vertex, which circular edge, where along an axis, where
on a plane. It is never used as the coordinate of the analytic part of the result. A hit more than `hit_tol_mm`
from the face is refused ("wrong face or wrong frame?"). **`snap` never raises.** It returns a `SnapResult`:

| field | meaning |
|---|---|
| `status` | `exact` (analytic geometry), `fit` (least squares: labelled fit, **not** exact), `typed` (coordinates the user typed: `typed_point`, `PickSession.assign_typed`; kept by `relocate`), `refused` (the mode does not apply: `message` says why, `suggestion` gives the mode to use instead), `error` (an unexpected OpenCascade failure, as text) |
| `ok`, `exact`, `status_code` | a point is available; status is `exact`; the s12 status (OK, INPUT_OUT_OF_RANGE for refused, SUBROUTINE_FAILED for error) |
| `point` | mm, global STEP frame |
| `axis` | (origin, unit direction) for the axis modes, cone, torus and circle |
| `plane` | (origin, unit normal) for `plane_point` |
| `radius`, `residual_rms_mm`, `residual_max_mm`, `gap_mm` | where they apply |
| `recipe` | how to recompute the pick: face reference (with placement), mode, hit, end, edge, or the inputs of a two-pick combination, plus the snapped `point` and the `step_sha256` of the file the pick was made on. `save_picks` and `relocate` use it. A pick belongs to exactly one STEP file |
| `details` | e.g. `axial_extent`, `length_mm`, `extent_from`, `within_face`, `hit_to_face_mm`, `edge`, `minor_radius`, `semi_angle_deg` |

### Modes and the accuracy each guarantees

"File precision" means the result is computed in float64 from the numbers in the STEP file, which a STEP writer
stores with about 12 significant digits. Measured values are in section 7.

| mode | face | needs | result | guarantee |
|---|---|---|---|---|
| `sphere_centre` | sphere | – | centre, radius | file precision |
| `cylinder_axis_mid` | cylinder | – | axis point at the mid-plane of the face's axial extent; axis; radius | file precision. The extent comes in closed form from circle and line boundary edges (bushes, bores). Other boundary curves are found by a bounded search to ~1e-14 relative (`details.extent_from`) |
| `cylinder_axis_at` | cylinder | `hit_point` or `end='start'`/`'end'` | the axis point nearest the hit, or at the face's start or end along the axis direction | `end`: file precision. Hit: the point is exactly on the axis, and its position along the axis is the hit's projection (as accurate as the click) |
| `circle_centre` | any face with a circular edge | `hit_point` (picks the nearest circle), or `edge` (1-based within the face), or a single circle | centre, normal, radius | file precision |
| `vertex` | any | `hit_point` (unless the face has one vertex) | the nearest B-rep vertex | file precision |
| `torus_centre` | torus | – | centre, axis, major radius (`details.minor_radius`) | file precision |
| `cone_apex` | cone | – | apex, axis | file precision |
| `cone_axis_at` | cone | `hit_point` | axis point nearest the hit | on the axis; position along it from the hit |
| `plane_point` | plane | `hit_point` | the hit projected onto the exact plane; the plane | the normal and the offset are exact. The in-plane position comes from the hit. Used for ground and centre-plane references and for `axis_plane` |
| `sphere_fit` | any (B-spline, tessellated, …) | – | least-squares sphere centre | **fit**: RMS and max residual reported |
| `cylinder_fit` | any | – | least-squares axis at the mid-plane of the sampled extent | **fit**: residuals reported. The mid-plane comes from surface samples |
| `circle_fit` | any edge | `hit_point` or `edge` | least-squares circle on the edge | **fit**: residuals reported |

Fit residuals:

- `residual_rms_mm` is the RMS over the fitting samples, which are a uniform UV grid kept inside the face. It is
  parameter-weighted, not area-weighted.
- `residual_max_mm` is the **dense** maximum: an 81 × 81 UV grid, 400 samples per boundary edge, then a bounded
  local refinement from the three worst points. A tessellated face uses every triangulation node.
  `details.max_from` says which.
- A **degenerate fit** is refused. That means a fitted radius more than 10× the sampled size, for example a sphere
  or cylinder fitted to a nearly flat face, or a circle to a nearly straight edge. Such a fit has a tiny RMS and a
  meaningless centre.

Two-pick combinations (inputs are `SnapResult`s). Each is exact when both inputs are exact, and otherwise a fit
that carries the larger residual:

| function | result |
|---|---|
| `midpoint(a, b)` | the midpoint (`details.separation_mm`) |
| `axis_axis(a, b, at='mid'|'a'|'b')` | the closest points of two axes and their midpoint (or the point on one axis). `gap_mm` is the distance between the axes, and `details` gives both closest points and the angle. Parallel axes are refused |
| `axis_plane(a, p)` | the intersection of an axis pick with a `plane_point` pick. An axis parallel to the plane is refused |

Refusals are clear and never guessed:

- A mode on the wrong analytic surface: "not an exact sphere: face 12 is a plane; exact snap refused (modes for a
  plane: plane_point)".
- A non-analytic face (B-spline, Bézier, surface of revolution, offset, tessellated): "not an exact sphere: face 17
  is a bspline surface, not an analytic sphere; exact snap refused. Fallback: mode 'sphere_fit' (a least-squares
  fit, residual reported, labelled fit, not exact)", with `suggestion='sphere_fit'`.
- Other refusals: a missing or far hit, an unknown mode or face, a missing edge, parallel axes.

## 3. Pick session and checklist: `PickSession(topology, *, corner_id='FL', side='left', axle='front', step=None, name='', symmetric_partner=None, vehicle=None)`

The session covers the five **corner** topologies. Axle topologies (`solid_axle`, `twist_beam`, `suspkin.axle/1`
files) are refused with a message saying so. `topology` is a corner topology name (its template's topology block is used, and `status()['topology_note']` says
so) or a topology block exactly as in a hardpoint file. The block's vectors (`steering.axis`) are in vehicle axes
(ISO 8855). The checklist comes from the topology library and is **not hard-coded**:

- `required`: the `required_points` of the parsed topology;
- `optional`: the other keys whose description says "optional" (CP);
- `unused`: keys the topology knows but these options do not use, which `assign` refuses (for example the rod points
  of a double wishbone without a rod).

| call | does |
|---|---|
| `assign(key, snap_result)` | assigns a successful pick. `KEY_R` assigns a right-side partner, used only by the symmetry check. Returns `{ok, message}`. Not assigned: a refused snap; an unknown or unused key; a status that does not match the recipe's mode (a fit can never be exact); a pick made on **another STEP file** (its `step_sha256` differs from the session's: relocate first) |
| `assign_extra(key, snap_result)` | an extra point (anti-roll bar pickup, sensor), written to `extra_points` |
| `set_alignment(camber_deg, toe_deg)`, `set_lengths({"I-J": mm})` | the stated static alignment and the user-typed lengths, written to the corner's `alignment` and `lengths` and checked by the loader (s06 check 4) |
| `unassign(key)` | `{ok, message}` |
| `status()` | `required` / `optional` / `right_side`: per key `{state: assigned|missing, status, mode, point, residual_rms_mm, description}`. Also `missing`, `assigned`, `unused`, `fits`, `frame` (`frame not set` / `frame incomplete: …` / `frame set`), `wheel` and `complete` |
| `set_frame(...)` | the CAD-to-vehicle frame (below). Returns `{ok, message}`. Never raises |
| `suggest_frame(wheel_centres, ground=None, ground_points=None)` | a `FrameSuggestion`. **Never applied** |
| `set_wheel(loaded_radius)` | the static loaded radius (mm). Needed unless CP is picked |
| `validate(partner=None)` | the checks the data allow (below) |
| `to_document()` | `(doc, [])` or `(None, reasons)` |
| `export(path, partner=None)` | validates and writes the hardpoint YAML. Writes nothing while incomplete or failing |
| `to_picks()` / `PickSession.from_picks(doc)` | the `suspkin.picks/1` document |

### Frame: never a silent default

s01: r = s R (r_src − o_src). Until `set_frame` is called, `status()['frame']` is **"frame not set"**, and
validation and export say so. The axes are given as exactly one of:

- `preset`, from `FRAME_PRESETS`:

  | preset | axes | note |
  |---|---|---|
  | `creo` | +Z forward, +Y up | +X to the car's left, the ULM019 layout |
  | `solidworks` | +Z forward, +Y up | Front plane XY |
  | `catia` | −X forward, +Z up | X rearward, Y right: automotive body frame |
  | `fusion` | +Z forward, +Y up | default Y up |
  | `iso8855` | +X forward, +Z up | model already in vehicle axes |

  These are typical layouts. A CAD system has no fixed car orientation, so confirm the preset with `suggest_frame`;
- `forward` + `up`: CAD axis codes, e.g. `'+Z'`, `'+Y'`;
- `rotation`: a custom 3 × 3 matrix (rows: vehicle x, y, z in CAD components) for a model not aligned with the CAD
  axes.

The origin is given as `origin` (a CAD point) or as all of `ground` (a point on the ground plane: a `plane_point`
on a ground plate, or `'CP'`), `centreline` (a point on the car's centre plane) and `axle_line` (a point on the
front axle line: `'WC'` for a front corner; a rear corner needs a front-axle point). Each reference is a CAD point or
a `SnapResult`. Only these hardpoint keys are allowed:

- `ground='CP'` (the tyre-bottom point);
- `axle_line='WC'`, **for a front corner only**.

Any other key, or a typo, is refused at once. Until the references resolve, the status is "frame incomplete". The
references are checked:

- a ground pick that carries a plane must have its normal within 0.5° of the frame's up axis;
- a centre-plane pick must have its normal within 0.5° of the lateral axis;
- a pick from another STEP file is refused.

**Rear corners:** s01 puts x = 0 on the **front** axle line for the whole car. A rear corner therefore cannot use
its own WC as `axle_line` (refused, with the reason). Give a point on the front axle line, for example the front
wheel centre from the front assembly, or the origin itself. `validate` also requires a rear WC at x = −(a wheelbase
in 1525–2000 mm), so a rear file with its origin on the rear axle is never exported.

`suggest_frame` infers the axes from picks:

- up: the normal of a ground plane pick, signed toward the wheels; or the mean wheel centre minus tyre-bottom point;
- forward: the mean front minus the mean rear wheel centre (keys FL, FR, RL, RR), made perpendicular to up; or
  left × up from a left/right pair. With both, the left/right pair is a cross-check.

It returns the vectors, the nearest axis codes (or None when the model is off the axes by more than `tol_deg`), the
matching presets, the rotation and notes. It does not touch the session.

### Validation (`validate`)

The CAD import checks of `suspkin.cad.link` are reused, not duplicated:

- link lengths in range, on the assigned pairs while the corner is partial;
- median point spacing (a unit check);
- track;
- wheelbase, with a partner axle (a `PickSession` or a hardpoint YAML);
- left/right symmetry, from `KEY_R` picks;
- every s06 model input check (`CornerModel.input_checks`);
- the setup checker (`suspkin.diagnostics`), whose findings are listed and do not block export.

On partial data the checks that can run do. Every other check appears under `not_run` with the reason (for example
"corner incomplete: required hardpoints missing: UBJ, …; frame not set").

### Export

The YAML is the normal `suspkin.hardpoints/1`, written by the CAD link's writer:

- With an axis-code frame: `frame: CAD_AXES` with `cad_axes`, the points as picked (CAD mm) and
  `origin_offset` = o_src. The block's `steering.axis` is converted to CAD axes.
- With a custom rotation: `frame: ISO8855`, the points converted, and the rotation recorded.
- Provenance per point in `corners[0].provenance.cad_pick[KEY]`: `file`, `mode`, `exact`, `status`,
  `residual_rms_mm`, `residual_max_mm` and `recipe` (face reference(s) with signature, hit, end, edge). The file
  level records `step_file`, `step_sha256`, `units` and `frame`.

## 4. Picks file and relocation

`save_picks(session, path)` writes `schema: suspkin.picks/1`. It holds `step` (file and **sha256**: the file binds
to one STEP), `corner`, `topology`, `frame`, `wheel`, `vehicle`, `alignment`, `lengths`, `points` and
`extra_points`. Each pick is stored as {point, status, mode, residuals, radius, axis, plane, recipe}.

`load_picks(path)` validates the document first (`validate_picks_doc`): unknown keys, a missing status, a status
that does not match the recipe, a mode that differs from the recipe and a missing sha256 are all refused. Every
point then goes through `assign`, so a fit never loads as exact and a pick from another STEP file never loads.

`relocate(picks, new_step, tol_mm=1e-6)` finds every pick (and every frame reference) in a revised STEP file. It
**never re-targets a pick to another feature, and never reports a moved part as unchanged.** Every face
reference stores the face's signature and its part's global placement, so the face's **part-local** signature is
known (centroid, axis, normal and centre in the part's own coordinates). For each face:

1. **Same instance path:** the faces whose part-local signature matches (the same surface type, parameters and area
   at the same place in the part). The face index is verified, not trusted, so a renumbered face is still found.
   When several placed copies of the part carry the face, the copy at the old placement wins; otherwise the pick
   is **ambiguous**.
2. **The instance still exists but no face matches:** **changed: re-pick needed**. The feature was edited (resized,
   moved within the part, remodelled, e.g. a sphere turned into a B-spline). A sibling feature of the same shape,
   such as the other bore of a clevis, is never taken in its place.
3. **No instance with that path:** a face with the same part-local signature in a part at **the same placement** is
   reported as **renamed, verify**, with the new path and point. It is never assigned: the user picks it again to
   accept it. Otherwise the result is **not found**.

The found face is then re-snapped with the pick's own mode:

- The stored hit point is mapped through the part's rigid motion, M = T_new · T_old⁻¹, which is exact for rotations
  too.
- A cylinder `end` is resolved by position, so it survives an axis reversed on re-export.
- The re-snapped point must equal M applied to the old point, to 1e-6 mm. Otherwise the pick is **changed**.

Each point is reported as:

- **unchanged** only when the point did not move *and* its part did not move;
- **moved** for any rotation or translation of the owning part, with `distance_mm` and `rotation_deg` (e.g. "moved
  40.000 mm (its part rotated 90.000 deg)", or "moved 0.000 mm (its part rotated 40.107 deg)" for a part spun
  about the point);
- **changed**, **renamed, verify**, **not found**, **ambiguous** (the candidates listed, never chosen), or
  **refused**.

The result holds `points`, `frame`, `summary` and `session`, a new `PickSession` with the unchanged and moved points
only. A malformed picks document gives `{error: …}` instead of raising.

## 5. Named coordinate systems

OpenCascade's XCAF tree holds shapes, and a STEP coordinate system has no shape, so XCAF drops it (D28 in the CAD
link). OCP does expose the STEP entity model. `suspkin.cad.pick.csys` reads it there:

1. it finds every named `AXIS2_PLACEMENT_3D` item of a shape representation;
2. it finds that item's product through `SHAPE_DEFINITION_REPRESENTATION`, following shape-representation
   relationships;
3. it places the item at every XCAF node of that product name, in mm, from the file's unit.

`Assembly.csys` lists the candidates (name, instance, occurrence, origin, axes). `csys_point(asm, name,
instance=None, occurrence=None)` turns one into an exact pick, and the user assigns it like any other. A name placed
several times is refused until the instance is given. A csys is not placed when two distinct products share its
product name (not guessed), or when the file's representation contexts assign different length units (the reader
scales by one unit). **Tested** on synthetic files with csys entities in a part's
and in an assembly's representation, in mm and m. **Not yet checked on a real Creo, SolidWorks or CATIA export**:
a CAD system that writes its datums in another structure (for example only as constructive geometry) shows "no
named coordinate system" in `csys_note`, and nothing is faked.

## 6. Command line

```bash
python -m suspkin cad-pick list-faces car.step [--surface cylinder] [--instance BUSH] [--json f.json] [--mesh m.npz]
python -m suspkin cad-pick snap car.step --face 12 --mode cylinder_axis_mid [--hit X Y Z] [--end start|end]
                                         [--edge K] [--picks p.yaml --key LF [--topology double_wishbone]]
python -m suspkin cad-pick snap car.step --csys CSYS_LBJ [--picks p.yaml --key LBJ]
python -m suspkin cad-pick apply p.yaml --out car.yaml [--preset creo | --forward +Z --up +Y]
                                 [--origin X Y Z | --ground X Y Z --centreline X Y Z --axle-line WC]
                                 [--loaded-radius 230] [--partner rear.yaml] [--force]
python -m suspkin cad-pick relocate p.yaml car_rev_B.step [--out p_rev_B.yaml] [--report r.md]
```

Exit codes:

- 0: success.
- 1: a snap was refused, or an export was rejected (the reasons are printed and nothing is written). `snap --picks`
  against a STEP file other than the picks file's is refused. `apply` refuses when the STEP file changed or is
  missing, unless `--force`; run `relocate` first.
- 2: `relocate` ran, but a pick was not found, was ambiguous or was refused.

## 7. Accuracy (measured)

`python scripts/cad_pick_accuracy.py` measures the largest coordinate error (mm) against the known global value. The
fixtures use two nested sub-assemblies, a mm file and a m file with exact-decimal placements, plus a file with
general rotations whose direction cosines carry 12 digits.

| mode | mm file | m file | general rotations |
|---|---|---|---|
| sphere_centre | 5.7e-14 | 5.7e-14 | 1.6e-11 |
| cylinder_axis_mid | 5.7e-14 | 5.7e-14 | 2.4e-11 |
| cylinder_axis_at (end) | 5.7e-14 | 5.7e-14 | 2.6e-11 |
| cylinder_axis_at (hit) | 1.1e-13 | 1.1e-13 | 2.7e-11 |
| torus_centre | 1.1e-13 | 1.1e-13 | 1.6e-11 |
| cone_apex | 6.3e-12 | 6.3e-12 | 8.6e-12 |
| cone_axis_at | 5.7e-14 | 5.7e-14 | 7.5e-12 |
| circle_centre | 5.7e-14 | 5.7e-14 | 2.8e-11 |
| vertex | 5.7e-14 | 5.7e-14 | 3.9e-11 |
| plane_point | 5.7e-14 | 5.7e-14 | 3.2e-11 |
| axis_plane | 2.3e-13 | 2.3e-13 | 2.9e-11 |
| axis_axis | 5.7e-14 | 5.7e-14 | 3.1e-11 |
| midpoint | 5.7e-14 | 5.7e-14 | 1.6e-11 |
| sphere_fit on a B-spline sphere (error / RMS residual) | 8.5e-14 / 4.2e-13 | 5.7e-14 / 4.7e-13 | 1.2e-11 / 4.3e-13 |

The tests assert ≤ 1e-9 mm for every exact mode. They also assert bit-identical snaps with a 50× coarser mesh or no
mesh.

Full corners were built as solids (spherical joints, bushes, a brake disc and hub, a rocker pivot, crossing pins,
damper eyes) and every point was picked through the API, then exported and solved (`test_cad_pick.py`):

| corner | frame, unit | points | max point error vs the source file | max relative output difference (bump × steer sweep) |
|---|---|---|---|---|
| s06 illustrative pushrod double wishbone | Creo, mm | 17 | 6.4e-12 mm | 1.0e-11 |
| Blundell & Harty §2.3.2 MacPherson | CATIA, m | 10 | 2.5e-13 mm | 8.5e-11 |

Relocation (tests in `test_cad_pick.py` and the review regressions in `test_cad_pick_review.py`):

| case | result |
|---|---|
| unchanged file | every point unchanged |
| LF bush slid 2 mm | exactly LF `moved 2.000 mm`; the 16 others and both frame references unchanged |
| parts reordered | all found |
| part deleted | `not found` |
| the bush replaced by two same-named copies | `ambiguous`, two candidates, not chosen |
| stale face index | found by the part-local signature search |
| sphere remodelled as a B-spline | `changed` |
| clevis lug thickened (its bore edited), with and without the part moving | LF `changed`; never moved onto the other lug |
| bracket rotated 90° / 180° | the vertex and the pin both `moved` by the exact rigid motion |
| ball spun about its own centre | `moved 0.000 mm (its part rotated …)` |
| general rotation of two parts | each pick found on its own face, `moved` by the exact motion |
| fillet added | the edited face `changed`, the pin found |
| part renamed | `renamed, verify`, not assigned |
| renamed and moved | `not found` |
| hub axis reversed on re-export | the end pick unchanged |

## 8. Limits

- A part that was renamed *and* moved is "not found". A rename alone is offered as "renamed, verify". Both are
  re-picked by the user.
- A feature edited inside its part is always "changed", even when the edit was tiny. Relocation trades
  convenience for never guessing.
- The face index is OpenCascade's indexed face map. A CAD re-export can renumber faces, and the part-local
  signature search handles that.
- Tessellated faces: tested on an AP242 file written by OpenCascade, not on a CAD system's export.
- The GUI itself (viewer, ray casting onto the mesh) is not part of this module. The GUI maps a click to `face_id`
  and the hit point.


## Real-file behaviour (added 2026-11-11)

- `Assembly.empty_instances` lists instance paths with no faces, and `Assembly.warnings` holds one message naming
  them. **The GUI should show this warning on load.** A Creo datum-points part, for example, exports with no
  geometry.
- Show `Instance.display_name`, also available as `Mesh.instance_display` and `summary_rows()[i]["display"]`, in
  trees and listings. Keep `path` and `FaceRef.instance` as the references.
- Measured on a 71 MB Creo AP214 full car (1474 instances, 61,752 faces): `load_assembly(mesh=False)` takes 70 s.
  All 1528 spherical faces snap exactly. The wheel-bearing ball rows fit circles to 1e-7 mm, giving exact spin
  axes.
