# CAD pick engine (`suspkin.cad.pick`)

The headless engine behind a click-to-pick GUI. The user picks every hardpoint by clicking on a 3D STEP assembly.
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
| `signature` | `surface`, `params` (sphere/cylinder `radius`, cone `semi_angle` (rad) and `ref_radius`, torus `major_radius` / `minor_radius`, B-spline degrees and pole counts, tessellated triangle count), `area` (mm²), `centroid`, `position` (sphere `centre`, cylinder `origin` + `axis`, cone `apex` + `axis`, torus `centre` + `axis`, plane `origin` + `normal`). All values are global |

`FaceRef.to_dict()` / `FaceRef.from_dict()` give plain YAML/JSON.

## 2. Snapping: `snap(assembly, face_ref, mode, hit_point=None, *, end=None, edge=None, hit_tol_mm=1.0)`

`face_ref` is a global face ID, a `FaceRef` (or its dict) or a `FaceInfo`. `hit_point` is the clicked mesh point
(mm, global). It is used only to *choose* something: which vertex, which circular edge, where along an axis, where
on a plane. It is never used as the coordinate of the analytic part of the result. A hit more than `hit_tol_mm`
from the face is refused ("wrong face or wrong frame?"). **`snap` never raises.** It returns a `SnapResult`:

| field | meaning |
|---|---|
| `status` | `exact` (analytic geometry), `fit` (least squares: labelled fit, **not** exact), `refused` (the mode does not apply: `message` says why, `suggestion` gives the mode to use instead), `error` (an unexpected OpenCascade failure, as text) |
| `ok`, `exact`, `status_code` | a point is available; status is `exact`; the s12 status (OK, INPUT_OUT_OF_RANGE for refused, SUBROUTINE_FAILED for error) |
| `point` | mm, global STEP frame |
| `axis` | (origin, unit direction) for the axis modes, cone, torus and circle |
| `plane` | (origin, unit normal) for `plane_point` |
| `radius`, `residual_rms_mm`, `residual_max_mm`, `gap_mm` | where they apply |
| `recipe` | how to recompute the pick: face reference, mode, hit, end, edge, or the inputs of a two-pick combination. `save_picks` and `relocate` use it |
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

`topology` is a corner topology name (its template's topology block is used, and `status()['topology_note']` says
so) or a topology block exactly as in a hardpoint file. The block's vectors (`steering.axis`) are in vehicle axes
(ISO 8855). The checklist comes from the topology library and is **not hard-coded**:

- `required`: the `required_points` of the parsed topology;
- `optional`: the other keys whose description says "optional" (CP);
- `unused`: keys the topology knows but these options do not use, which `assign` refuses (for example the rod points
  of a double wishbone without a rod).

| call | does |
|---|---|
| `assign(key, snap_result)` | assigns a successful pick. `KEY_R` assigns a right-side partner, used only by the symmetry check. Returns `{ok, message}`. A refused snap, an unknown key or an unused key is not assigned |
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
front axle line: `'WC'` for a front corner; a rear corner needs a front-axle point). Each reference is a CAD point,
a `SnapResult` or the key of an assigned point. Until the references resolve, the status is "frame incomplete".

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

`save_picks(session, path)` writes `schema: suspkin.picks/1`. The file holds the `step` (file, sha256, units), the
`corner` (id, side, axle, name, symmetric_partner), the `topology` block, the `frame` (preset or codes or rotation,
and the origin references, a snap reference with its recipe), `wheel`, `vehicle`, and `points`. Each point is
stored as {point, status, mode, residuals, recipe, axis, plane}. `load_picks(path)` reads it back.

`relocate(picks, new_step, tol_mm=1e-6)` finds every pick (and every frame reference) in a revised STEP file. For
each face, in order:

1. the same instance path, occurrence and face index, verified by the full signature (same surface type, parameters
   and area: the same shape; centroid and axis or normal: the same place);
2. otherwise, the faces of the instance(s) with that path are searched: a unique full-signature match (the part was
   renumbered or reordered), then a unique intrinsic match (the same face, moved);
3. otherwise "not found". **Two or more equally good candidates are "ambiguous" and are never chosen**: the
   candidates are listed.

The pick is then recomputed with its own mode. A stored hit point moves with the face's centroid, which is exact
for a translated part. Each point is reported as `unchanged` (within `tol_mm`), `moved` ("moved 2.000 mm", with
`distance_mm`), `not found`, `ambiguous` or `refused` (the face was found, but the mode no longer applies, e.g. a
sphere remodelled as a B-spline is not the same shape). The result holds `points`, `frame`, `summary` and `session`:
a new `PickSession` with the found points, the others left for the user to pick again.

## 5. Named coordinate systems

OpenCascade's XCAF tree holds shapes, and a STEP coordinate system has no shape, so XCAF drops it (D28 in the CAD
link). OCP does expose the STEP entity model. `suspkin.cad.pick.csys` reads it there:

1. it finds every named `AXIS2_PLACEMENT_3D` item of a shape representation;
2. it finds that item's product through `SHAPE_DEFINITION_REPRESENTATION`, following shape-representation
   relationships;
3. it places the item at every XCAF node of that product name, in mm, from the file's unit.

`Assembly.csys` lists the candidates (name, instance, occurrence, origin, axes). `csys_point(asm, name,
instance=None, occurrence=None)` turns one into an exact pick, and the user assigns it like any other. A name placed
several times is refused until the instance is given. **Tested** on synthetic files with csys entities in a part's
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
                                 [--loaded-radius 230] [--partner rear.yaml]
python -m suspkin cad-pick relocate p.yaml car_rev_B.step [--out p_rev_B.yaml] [--report r.md]
```

Exit codes:

- 0: success.
- 1: a snap was refused, or an export was rejected (the reasons are printed and nothing is written).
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

Relocation (tests):

- an unchanged file: every point `unchanged`;
- the LF bush slid 2 mm: exactly LF `moved 2.000 mm`, the 16 others and both frame references `unchanged`;
- parts reordered: all found;
- a part deleted: that point `not found`;
- the bush replaced by two identical same-named instances: `ambiguous`, two candidates, not chosen;
- a stale face index: found by the signature search;
- a sphere remodelled as a B-spline: `not found`.

## 8. Limits

- Relocation keys on instance paths (names). A renamed part or instance is "not found" and must be picked again.
- A hit point is carried to the revised part by the face's centroid shift. This is exact for translated parts and
  approximate for a rotated part. It matters only for hit-dependent modes (`cylinder_axis_at` with a hit,
  `plane_point`, `vertex`, `circle_centre` with several circles).
- The face index is OpenCascade's indexed face map. A CAD re-export can renumber faces, and the signature search
  handles that.
- Tessellated faces: tested on an AP242 file written by OpenCascade, not on a CAD system's export.
- The GUI itself (viewer, ray casting onto the mesh) is not part of this module. The GUI maps a click to `face_id`
  and the hit point.
