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

## Invariants covered

`SUSPKIN_PROPERTY_EXAMPLES` = n gives, per base and invariant, the unperturbed example plus n − 1 random cars
(default n = 2: 293 tests, about 6 min on the shared 2-CPU machine; the deep run used n = 6). Bases per family are
listed in `property_cars.py`.

| Module | File | Invariants |
|---|---|---|
| model, solver | `test_corner_invariants.py` | frame (random CAD axis codes), unit (mm, m, in) and origin-offset invariance of the points, q0, input checks and every wheel / motion / transmission output and rate; residual and link lengths over bump × rack; solve to a pose and back; a right corner typed as the mirror image loads onto the left template, `for_side` mirrors it |
| outputs | `test_corner_invariants.py` | camber, toe, caster, KPI gain, recession, MR, dMR/dz, rocker rate, ½ second derivatives, toe per rack against central differences; KRC = Dixon's velocity form in heave, KRC migration by differences; a symmetric axle rolled ±φ mirrors (camber, toe, steer, ground camber, every gradient, KRC) and its roll gradients match differences |
| vehicle | `test_vehicle_invariants.py` | every pose channel (≈ 300, ARBs on) mirrors under (heave, roll, pitch, rack) → (heave, −roll, pitch, −rack) with a parity rule; a straight symmetric car has no lateral asymmetry; frame / unit / origin invariance of both axle files; stiffer front or rear springs and a stiffer front bar move the LLTD the right way and lower the roll gradient; closed-form and velocity ARB roll stiffness within 2 % |
| forces | `test_forces_invariants.py` | the chassis pickups balance the applied force and moment (1e-9); virtual work F·v/MR for the spring (vertical, lateral and outboard-braking loads); superposition; right corner under the mirrored load; frame / unit invariance; a corner without a spring refuses a vertical load (SINGULAR_JACOBIAN); non-finite loads give INPUT_OUT_OF_RANGE; left-turn and right-turn load cases (deflected poses, braking) mirror |
| arb | `test_arb_invariants.py` | lever rate against differences; drop-link virtual work = −K θ_tw dθ/dz; spring force with the drop link as a known load by virtual work |
| compliance | `test_compliance_invariants.py` | Maxwell symmetry and PSD of the 6 × 6; homogeneity of degree −1 (rigid spring); a stiffer structure is never more compliant; frame / unit invariance |
| clearance | `test_clearance_invariants.py` | clearance map frame / unit invariance (wheel-spec rim); capsule–capsule, capsule–box, capsule–rim against dense sampling |
| sensitivity, tolerance | `test_sensitivity_tolerance_invariants.py` | implicit dy/db against re-solves; Σ of the x-columns = 0 (fore-aft translation of the whole corner), = 1 for the steer-axis ground x; stack-up nominal, W and RSS frame / unit invariant, W ≥ RSS |
| design | `test_design_invariants.py` | a moved TRI is recovered from the original car's toe curve; the same run on the car typed in another frame and inches gives the same optimum |
| diagnostics | `test_diagnostics_invariants.py` | the checker's findings, severities, values, evaluated and skipped checks are frame / unit invariant on a rough (±15 mm) car with findings |
| topology (axles) | `test_axle_invariants.py` | solid axle (four-link, Panhard, Watt's, leaf) and twist beam: frame / unit / origin (lateral included) invariance of points and every axle output in heave and roll; symmetric axles rolled ±φ mirror; solve and back |
| dynamics | `test_dynamics_invariants.py` | a straight symmetric car does not yaw, roll or drift (1e-9); left and right step steer mirror; understeer gradient (bicycle + roll steer), roll gradient and LLTD against the linear references; energy conserved within the O(h) bound with damping and slip off, halving with h; step-steer yaw rate converges as h → 0 |

## Invariants that hold only within a documented modelling choice

* The bicycle reference assumes zero static toe. A linear tyre on a toed wheel carries ±C_α·toe at straight ahead;
  those forces turn with the steer and add a yaw moment (about 0.03 deg/g at ±0.3° of toe on the generic car). The
  dynamics property test therefore aligns the random cars to zero toe, camber kept (`align_toe`).
* The roll-steer term inherits the roll model's error: the analytic suspension roll (`roll_response`) is 2–5 % off
  the simulated one (dynamics_validation.md §2 uses 4 %), so K is compared to 3 % of the tyre term plus 5 % of the
  roll-steer term.
* A trailing arm on an exactly lateral pivot has parallel swing-arm lines in roll: the homogeneous KRC is at
  infinity (NaN, s03). The mirror test compares NaN with NaN there.
* Corner sweeps (`sweeps.sweep`) of a right corner report left-template values (the sweep metadata says
  "left-wheel template"); vehicle-frame right-wheel values come from `outputs.side.for_side` and the vehicle model.
* `CompliantSpec.scaled` keeps the spring, so the compliance scales exactly only with a rigid spring (K&C hold on the
  wheel-centre height does not lock the spring: the upright's rotation still moves it).
* ARB roll stiffness: the closed form K R_A² T² and the velocity form K (dθ_tw/dφ)² agree to about 1 % (D43).
* Energy: the fixed-step symplectic Euler has a bounded O(h) energy error (dynamics_validation.md §4), 2.6 % at 1 ms.
* Tolerances and design variables are in the reference frame (docs/design_format.md); the stack-up is invariant to
  CAD axis codes for isotropic tolerances only.
* The hardpoint file's `wheel.rim` parameters are mm whatever the file's units (the clearance and the 3-D view read
  them as mm), while `wheel.loaded_radius` is in file units. Now stated in docs/hardpoint_format.md, not changed.

## Not checked

* The dynamics with the MF tyre (only the linear verification tyre: a fitted tyre need not be left/right symmetric —
  conicity, ply steer — so the mirror invariant does not apply to it); closed-loop driver runs and tracks.
* Dynamics fronts other than double wishbone (MacPherson, multilink fronts with a rack were not built into cars);
  axle ends are not in the dynamics.
* Axle-level loads, compliance, clearance, design and tolerance under frame changes (only the axle kinematics).
* Arbitrary (non axis-aligned) input rotations: the loader takes CAD axis codes, so the 24 axis permutations are the
  rotations tested; an explicit rotation matrix is only a programmatic input.
* STEP / CAD import, the server, the app runs, reports and exports.
* hypothesis is not installed: the generator is seeded numpy (no shrinking of failing cases).
