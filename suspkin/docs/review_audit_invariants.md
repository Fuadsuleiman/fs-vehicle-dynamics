# Invariant audit (property tests over random valid cars)

Branch `suspkin/audit-invariants`, based on `suspkin/dyn-integration` 83d364e. The property tests are in
`tests/property/` (`property_cars.py` is the random-car generator); the regression test of every finding is in
`tests/property/test_audit_regressions.py`, named after its number here.

## Method

Random valid corners are perturbations (each coordinate moved by U(−a, a), a = 3–6 mm by base) of the shipped
examples, one base per topology family of `docs/TOPOLOGIES.md`: the generic FS car front and rear and the s06
illustrative corner (pushrod on a rocker), the pullrod example, the direct-acting example, Blundell §4.10, the
MacPherson strut, the multilinks (two arms, four-link, Knapczyk five-rod), the trailing and semi-trailing arms, and
the solid-axle (four-link, Panhard, Watt's, Hotchkiss) and twist-beam axle files. A draw is rejected when the loader
refuses it, the model does not build, the Grübler/rank report is not clean, or the corner does not solve at ±25 mm
bump (±8 mm rack when steered). Index 0 of every base is the unperturbed example. Seeded numpy (hypothesis is not
installed); `SUSPKIN_PROPERTY_EXAMPLES` (default 2) sets the cars per base and invariant, `SUSPKIN_PROPERTY_SEED` the
seed.

## Findings

### 1. Kinematic roll centre of coincident swing-arm lines reported at the body origin (low)

**What was wrong.** `outputs.axle.kinematic_roll_centre` returned (0, 0) whenever the two swing-arm lines coincide
(K = l_L × l_R ≈ 0). That is right only when the common line lies on the static ground. A trailing arm on a lateral
pivot axis (ω_x = 0) has both lines horizontal through the contact points at every heave, so at −15 mm heave the
KRC came out at z = 0 in the body frame while the lines (and Dixon's velocity form, which the module states agrees
to round-off) are at z = −14.6 mm; `z_above_ground_line_mm` then read +14.6 mm instead of 0. The vehicle axle
channels (`krc_z_mm`, `krc_ground_z_mm`) and the twist-beam KRC share the function.

**Cause.** The degenerate branch assumed "coincident lines on the ground".

**Fix.** The coincident case returns the common line's crossing of the centre plane Y = 0 (the IRC), which is (0, 0)
for a line on the ground (the existing closed-form test still holds). Found by the velocity-form invariant (KRC
z = Z_P + Y_P v_y/v_z in symmetric heave) on the base trailing arm.

### 2. `front_weight_fraction` of the Setup sheet ignored by `vehicle_from` (medium)

**What was wrong.** `forces.cases.vehicle_from` documents the precedence "cases file over Setup sheet over derived
values", and reads `total_mass_kg`, `cg_height_mm` and `wheelbase_mm` from the hardpoint files' `vehicle` block, but
looked `front_weight_fraction` up only in the cases file and the corner weights. The shipped generic FS car states
`front_weight_fraction: 0.47` in that block and has no corner weights, so `vehicle.static.roll_stiffness` of the
example car (and the app's vehicle run with `roll_stiffness` on its project, whose `vehicle:` is empty) raised
`LoadCaseError: vehicle value 'front_weight_fraction' is not in the cases file, the Setup sheet or derivable`. The
setup checker and the server's visuals copied the key in by hand, which hid the gap there.

**Cause.** The `pick` call had no Setup-sheet key for this value.

**Fix.** `pick("front_weight_fraction", "front_weight_fraction", corner_w)`: cases file, then the Setup sheet, then
the corner weights. Found while building the roll-stiffness monotonicity property on random generic cars.

### 3. A failed roll state had no status (low)

**What was wrong.** `outputs.axle.roll_state` on a roll that does not solve (a non-finite angle, or a roll beyond the
travel) returned a `RollState` whose `status` was `None`, whose `krc` was NaN and whose `placards` was the
failure status. Callers test `rs.status is not Status.OK` and then report `rs.status.value`: the checker's
`geometry.camber_recovery` therefore crashed with `AttributeError` (turned into a "check could not run" warning by
the report) instead of saying that the symmetric roll does not solve.

**Cause.** `_failed_roll` passed 15 NaNs positionally where the dataclass has 14 float fields between `z_mm` and
`krc`, so every later field shifted by one.

**Fix.** 14 NaNs, and `krc` and `status` passed by keyword. Found by the "no NaN leaks: invalid inputs return
their status" sweep.

### 4. Non-finite body motion crashed the vehicle solve (low)

**What was wrong.** `vehicle.solve_motion` with an infinite heave, roll, pitch or rack built the continuation path
`v0 + (v1 − v0) t` before any input check; at t = 0 that is ∞ · 0, an invalid operation, so under the s12 test rule
`numpy.seterr(all="raise")` it raised `FloatingPointError` (with numpy's defaults it returned
INPUT_OUT_OF_RANGE by accident, after NaN propagated through the corner solve). A NaN rack also left the rear corners
solved and reported 158 channels for an invalid input.

**Cause.** No input check at the boundary of `solve_motion` (the corner solve checks its inputs first, s12).

**Fix.** A non-finite motion returns a `VehiclePose` whose corners and axle ends all carry INPUT_OUT_OF_RANGE, with
the motion in the warning; no channel is reported.

### 5. `symmetric: true` axle files mirrored in the file's frame, not about the centre plane (medium)

**What was wrong.** `topology.axle.axle_from_dict` completed a symmetric axle file by copying every `*_L` point to
`*_R` with the file's second coordinate negated, before the frame transform. That is the vehicle centre plane only
when the file's second axis is the lateral one and its origin offset has no lateral part. In a `CAD_AXES` file with
+Z forward and +Y up (lateral = CAD X) the twist-beam example's right half landed 1.5 m away (the Hotchkiss example's
1.36 m) and the axle did not solve; in an ISO-axes file with a lateral `origin_offset` the right half was mirrored
about the wrong plane. Corner files were not affected (their right partner is mirrored in the reference frame).

**Cause.** `_mirror_points` worked on the raw numbers.

**Fix.** The point is taken to the reference frame, mirrored with M = diag(1, −1, 1) (s01: y = 0 is mid-track) and
written back in the file's frame and units, so the rest of the loader is unchanged. Found by the frame-invariance
property on the axle files.

### 6. Watt's pivot axis and drag-link axis of an axle file not rotated into the reference frame (medium)

**What was wrong.** The points of an axle file go through the file's frame (s01 r = s R (r_src − o)), but the Watt's
linkage `pivot_axis` and the steered axle's `drag_link.axis` were used as typed, as ISO 8855 components. A Watt's
axle written in a +Z forward / +Y up frame (its pivot axis correctly given as CAD +Z) was built with a vertical crank
axis and refused as degenerate; a steered axle's drag link slid along the wrong direction. The corner's rack axis is
rotated (`direction_to_reference`), so the two kinds of file disagreed.

**Cause.** The axle topology parser has no frame argument; the directions were never transformed.

**Fix.** `axle_from_dict` rotates `pivot_axis` (when given; the default stays fore-aft, ISO +x) and `drag_link.axis`
with the file's rotation, as the corner loader does for the rack axis. All shipped axle examples are ISO 8855, so
their results are unchanged.

### 7. Roll-steer term of the bicycle understeer reference used the body roll (low; validation reference only)

**What was wrong.** `dynamics.analytic.bicycle_understeer` (the reference of `python -m suspkin dynamics validate`
case 1 and of the property test of the steady state) adds the roll-steer term (ε_r − ε_f) dφ/da_y with ε the mean
road-wheel steer per roll from `axle_data`. `axle_data` measures ε per **suspension** roll (it moves the two wheels
∓(T/2)φ relative to the body), but the term multiplied it by the **body** roll gradient of `roll_response`, which
also counts the tyre deflection, and used one roll for both axles although the two axles' suspension rolls differ
(φ = φ_s,a + φ_t,a per axle). On the generic car the roll steer is 1e-4 deg/deg and the error invisible; on a random
car with a pullrod front (front roll steer −0.50, rear +0.24 deg/deg) the reference said 0.73 deg/g where the
simulated steady state is 0.60 deg/g (21 %).

**Cause.** The wrong roll gradient in the product.

**Fix.** K_rs = ε_r dφ_s,r/da_y − ε_f dφ_s,f/da_y with each axle's suspension roll gradient (the field comment of
`AxleData.steer_per_roll` now says "per suspension roll"). The pullrod car then agrees within 4 %, the generic car's
validation numbers move by under 1e-4 deg/g. No model code changed: only the analytical reference.

### 8. Dynamics setup accepted non-physical masses, inertias, damper forces and stops (low)

**What was wrong.** `dynamics.setup.validate` range-checks the total mass, CG height, springs, ARB, aero, tyre
scaling and powertrain, but not `mass.unsprung_kg`, `mass.wheel_inertia_kgm2`, `mass.cg_y_mm`, the gyration radii,
given `mass.inertia` values, the damper *forces* (only their velocities) or the `stops` block. A NaN or negative
value reached the run: a negative unsprung mass or wheel inertia (an indefinite mass matrix) and a NaN damper force
ended as `numerical_failure`, a NaN CG offset or stop gap as a raw `RuntimeError` from the static-equilibrium solve,
and a negative bump-stop rate ran to `completed` with the stop pulling the wheel into it.

**Cause.** The keys were never listed in `validate`.

**Fix.** Unsprung masses and wheel inertias: two finite numbers > 0; gyration radii and given inertias > 0; the CG
offset finite; damper forces finite and ≥ 0 (a magnitude, as the tables are written); stop gaps and rates finite
and ≥ 0, the progression > 0. The baseline, its linear variant and the car-derived setups validate unchanged. Found by
the "invalid inputs raise the documented status" sweep (SetupError at the setup boundary).
