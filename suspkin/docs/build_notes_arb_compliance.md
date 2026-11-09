# Build notes, ARB and compliance: anti-roll bars, elastokinematics and the roll-gradient check

Branch `suspkin/arb-compliance`, from `origin/suspkin/vehicle` (0eb9eea, PR #3, stacked on PR #2). Section references
(s01, s02, s05, s09) are to the team's Suspension kinematics theory reference. Every number below comes from a test in
`tests/`, from `python scripts/arb_compliance_gate_summary.py` (gate values), or from the report scripts
`scripts/ulm019_roll_gradient_check.py`, `scripts/ulm019_arb_study.py` and `scripts/ulm019_compliance_study.py`.
Version 0.7.0. No new dependencies.

## 1. What was added

```text
src/suspkin/
├── vehicle/static.py      + roll_response (rigid chassis on compliant tyres), tyre-inclusive and ARB fields (D42)
├── arb/
│   ├── model.py           ARBSpec (u_bar, t_bar, blade; rocker/arm/upright), BarStiffness, Blade, suspkin.arb/1, arb_from_file
│   ├── kinematics.py      lever_state, corner/axle ARB outputs, arb_summary, size_bar_for_target, drop_link_forces
│   ├── loads.py           drop-link point loads, deflected_axle_poses (both corners with the bar)
│   └── study.py           suspkin.arbstudy/1: options at the wheels, sized bars, split, gradients, drop-link loads
├── compliance/
│   ├── screw.py           twists, screws, rod rows, null twist, JCN, Cartesian stiffness/compliance, bushes, subframe
│   ├── knapczyk.py        M1, M2, M3 rebuilt from the published data
│   ├── model.py           CompliantSpec, Tube, Bearing, the elements block
│   ├── corner.py          CompliantCorner: linear and nonlinear equilibrium, cartesian_compliance, unit-load shares
│   └── study.py           suspkin.compliance/1: coefficients, screw, ranking, required stiffness, combined curves
├── forces/structure.py    + PointLoad, corner_loads(point_loads=...)
├── forces/cases.py        + Axle.arb, axle_from_file(arb=...), run_cases with drop-link loads
├── vehicle/model.py       + VehicleModel.arbs, with_arb, build_vehicle(arbs=...)
├── vehicle/outputs.py     + ARB corner and axle channels in pose_channels
└── app/                   + run_arb, run_compliance, ARBRequest, ComplianceRequest, project sections, registry
studies/ulm019_arb.yaml, studies/ulm019_compliance.yaml            (every value an assumption)
tests/reference/knapczyk_2006.yaml, tests/reference/team_roll_model_inputs.yaml
reports/ulm019_roll_gradient_check.md, ulm019_arb.md, ulm019_compliance.md; ulm019_vehicle.md regenerated
docs/arb_compliance_format.md, this file; deviations D42–D46
```

## 2. API

| Call | Returns / notes |
|---|---|
| `vehicle.static.roll_stiffness(vm, cases_vehicle, spring_rates, tyre_rate=None)` | `RollStiffness`: as before (`roll_gradient_deg_per_g` = **suspension**), plus `k_phi_springs_*`, `k_phi_arb_*` (closed and velocity), `arb_*` (R_A, twist per roll, bar rate, roll wheel rate), `k_phi_tyre_*`, `k_phi_total_*`, `front_share_total_pct`, `roll_gradient_series_deg_per_g`, `roll_gradient_body_ground_deg_per_g`, `suspension_roll_*`, `lltd_front_pct`, `lltd_front_tyres_pct` |
| `vehicle.static.roll_response(Ws, h2, K_s, track, geometric, K_t, pendulum)` | `RollResponse`: body roll, suspension roll per axle, elastic moments, load transfer per wheel, LLTD (D42) |
| `arb.arb_from_dict(doc)`, `load_arb(path)`, `arb_from_file(hf)` | `ARBSpec`; `ARBError` at the boundary |
| `arb.lever_state(spec, model, q, qd=None)` | `LeverState`: θ, θ′, D, L, ρ, û, transmission angle, status (TRAVEL_LIMIT when the link cannot reach) |
| `arb.corner_arb_outputs(spec, model, pose)`, `axle_arb_outputs(spec, vp, axle)` | channel dicts (registry: `arb_*`) |
| `arb.arb_summary(spec, model, T)`, `size_bar_for_target(spec, model, T, K_wheels)` | closed forms (s05); the spec with the sized bar and its steel diameter |
| `arb.study.load_arb_study / run_arb_study` | `OptionResult` per option |
| `build_vehicle(..., arbs={'front': spec})`, `vm.with_arb(axle, spec)` | bars in the body frame (rear shifted by the axle offset) |
| `forces.cases.axle_from_file(hf, spring_rate, arb=...)`, `run_cases(...)` | drop link `arb_drop_link` in `members`, bar bearing `ARB_B` in `pickups`, the envelope and the FEA CSV |
| `forces.structure.PointLoad`, `corner_loads(..., point_loads=[...])` | known force on an extra rocker / upright node |
| `compliance.CompliantCorner(model, q, spec, hold='wheel_centre_z', spring_rate)` | `.solve_linear(load, reaction, point_forces)`, `.solve_nonlinear(...)` → `Deflection` (twist, screw, Δtoe, Δcamber, wheel-centre and patch deflection, element forces, status); `.contributions(load, 'toe'|'camber')`; `cartesian_compliance(cc)` |
| `compliance.screw.*`, `compliance.knapczyk.*` | Knapczyk's machinery and the published-data models |
| `compliance.study.load_compliance_study / run_compliance_study / compliance_run_arrays` | `AxleCompliance` per axle |
| `app.run_arb(project, ARBRequest(study, options, loads))`, `app.run_compliance(project, ComplianceRequest(study, axles, curves))` | `ARBRunResult` (dims ['option']), `ComplianceRunResult` (['axle'], ['axle','element'], ['axle','case','bump']); JSON round trip; every channel registered |

Formats: `docs/arb_compliance_format.md`.

## 3. How it works

- **ARB (s05, s09, D43, D44).** The drop link's rocker end D is rigid on its body (Form B coefficients on three body
  points), the lever end L turns about the bar axis J → B, and |L − D| = ℓ gives the lever angle in closed form (the
  root nearest the previous one). θ′ is exact from the corner's velocity column. Template angles make equal bump give
  equal angles, so θ_tw = θ_L − θ_R twists only in roll. K_φ,ARB = K_bar R_A² T² (closed, contact track) and
  K_bar (dθ_tw/dφ)² (vehicle roll solve). The bar adds no constraint; in the load cases its torque is a known
  drop-link force on the rocker, and a deflected case solves both corners of the axle together (Newton on the two
  wheel travels). At an envelope pose the other side keeps its case pose. The drop-link transmission angle is D36's μ
  with the lever-end velocity; the same placard thresholds.
- **Roll gradient (D42).** `roll_response` solves M_f + M_r = W_s h₂(1 + pφ), φ = M_i/K_s,i + (M_i + G_i)/K_t,i:
  rigid tyres give s05's W_s h₂/(K − W_s h₂); G = 0 gives s05's series form; p = 0 is the team's v2 model.
- **Compliance (s09, D45, D46).** The forces module's 0-DOF structure at a solved pose becomes elastic: members in
  series with their rod ends / inboard bearings along the link, chassis brackets (and bushes) as 3 × 3 springs on
  split nodes, ball joints as 3 × 3 springs between arm and upright, the rack lock as a spring, the main spring at its
  rate. The rest stays rigid, plus a hold row on the wheel-centre height (K&C). Linear: null-space solve of the KKT
  system at the unloaded pose. Nonlinear: Newton on the KKT residual (forward-difference Jacobian, load stepping).
  Loads are the forces module's tyre wrench (`upright_wrench`: free-rolling and brake/drive reaction) as
  fixed-direction forces at upright material points. Δtoe and Δcamber come from the rotated spin axis with the s02
  definitions. Element shares come from the unit-load theorem with the load conjugate to Δtoe.

## 4. Tests and gate results

`pytest` from `suspkin/`: **895 passed, 10 skipped, 0 failed** (about 4 min) (the vehicle branch had 859 passed, 10 skipped). New test files:
`test_roll_gradient_check.py` (6), `test_arb.py` (11), `test_compliance.py` (13), `test_arb_compliance_app.py` (6).

| Gate | Value (`scripts/arb_compliance_gate_summary.py`, tests) |
|---|---|
| Team roll model reproduced (`ulm019_roll_model.m` v2) | 0.828525 °/g, 49.1699 %, KF 482.411, KR 399.593 N·m/° to < 1e-12 |
| Knapczyk J₁₅ from Table 1 + A1 | 4.3e-4 against A2; null twist 3.7e-4 against t_f; JCN 7.797 (7.80) |
| Knapczyk screw of t_f | ê (0.4835, 0.8718, 0.0785), r (0.9081, 0.2003, 0.0951) m, p 0.0255 m |
| M1 compliance | A4 to 8.6e-9 SI (0.16 % of its largest entry), rank one, 2.03e5 N/m; twist = Table 2 M1 to 1e-4; h 0.0953° (0.0952) |
| M2 stiffness, twist | K₁₇ rebuilt with k_l1 = 7.00 to 0.14 % of A5 (0.70 leaves a 6.3e6 N/m eigenvalue); e_y 0.01325 vs 0.0134 (1.1 %, r_kd = 0.28 m), others within 1e-4; screw within Table 3's rounding |
| M3 (approximate, D45) | knuckle e_y 0.01929 / 0.0196, e_x −0.00218 / −0.0021, q_z 0.00165 / 0.0017; subframe x −0.00066 / −0.0007, z −0.00048 / −0.0005, e_y 0.00577 / 0.0060; Table 3 M3 and subframe screws from Table 2 by eq 8 |
| Bushing R diag(k) Rᵀ and Γᵀ K Γ | energy identity, 1e-12 |
| Maxwell reciprocity | 6 × 6 compliance at the wheel centre symmetric to 4e-16 of its largest entry, PSD (front and rear) |
| Rigid limit | stiffness × 1e6: Δtoe 9.1e-8 °/kN, scaling 1/k; no hold, elements × 1e3: the nonlinear equilibrium is the rigid kinematic pose at the same wheel-centre height to 1e-3 mm |
| Linear against nonlinear | 10 N: 5e-5 relative; 1 kN: 0.5 % (front Δtoe 0.09152 / 0.09198 °) |
| Finite differences | constraint Jacobian and elastic Hessian to 1e-6; linear compliance = central difference of nonlinear solves at ±20 N to 1e-4 |
| Unit-load ranking | shares add to the linear response to 1e-7 |
| Blundell fidelity (qualitative, no numerical TC-BLU case) | §4.10 corner with Table 4.4 linear bushes: camber and toe within 0.1° of the rigid curves at −60, 0, +60 mm; more than twice the +60 mm deviation at +100 mm with an assumed stop |
| ARB lever rate | equals a central difference of the closed-form angle to 1e-6 (front, rear, −20 … +25 mm) |
| ARB in heave / roll | twist 0 and dθ_tw/dz = 0 in heave; dθ_tw/dφ = central difference to 1e-5; K_φ velocity form within 1 % of the closed form |
| Drop-link force by virtual power | N û·v_D = T θ′ on both sides to 1e-9 |
| Load cases with a bar | every solve in equilibrium (< 1e-9), braking drop link 0, cornering links opposite, outer spring force lower |

## 5. ULM019 headlines

- **Roll gradient (Part B).** suspkin's 0.40 °/g was the **suspension** gradient; the team's 0.83 °/g is the body
  roll relative to the ground on 88.37 N/mm tyres. The tyres in series account for +0.431 of the +0.433 °/g
  difference (+0.277 elastic moment, +0.154 roll-centre and unsprung transfer through the tyres); the team's own model
  gives 0.396 °/g for the suspension part. suspkin now reports both (0.396 suspension, 0.834 body to ground,
  0.688 s05 series form) and the LLTD (50.1 % rigid tyres, 50.5 % with tyres; the team 49.2 %, mostly its rear RC of
  78 mm against the 59 mm KRC). `reports/ulm019_roll_gradient_check.md`.
- **ARB study (assumed geometry: drop link 25 mm inboard of the rocker axis, vertical drop link, 100 mm lever,
  lateral U-bar).** Twist per roll 5.04 (front) / 4.65 (rear); front 200–400 N·m/° at the wheels → split 61.6–65.5 %,
  body-to-ground gradient 0.79–0.76 °/g, bar 7.9–15.8 N·m/° (solid 12.6–14.9 mm); rear 1000 → split 34.6 %, LLTD
  43.6 %, 0.70 °/g, bar 46.3 N·m/° (19.9 mm). Within 0.011 °/g and 1.5 LLTD points of the team's model on the same
  options. Drop links up to 1.2 kN (rear 1500, cornering). `reports/ulm019_arb.md`.
- **Compliance (assumed FS-typical stiffnesses).** Compliance steer under Fy: front +0.095, rear +0.027 °/kN (toe-in,
  inside 0.1 °/kN; the outer wheels steer into the turn, so compliance oversteer at the front and understeer at the
  rear, review arb-compliance #2); camber +0.064 / +0.092 °/kN; braking −0.218 / −0.128 °/kN (toe-out; exceeds 0.1 °/kN at the
  front); lateral stiffness at the patch 3379 / 2044 N/mm. The chassis brackets dominate: front LR (0.049 °/kN) then
  the rack support (−0.030, opposing) and LF; rear the toe-link inner bracket (0.026). `reports/ulm019_compliance.md`.

## 6. Gaps

1. **ULM019 ARB geometry is assumed**: no ARB in CAD. The bar size scales with (lever / rocker offset)²; re-run with
   real points (F19–F22 / R18–R21).
2. **ARB envelope convention**: at an envelope pose the other corner keeps its case pose, so the drop-link force there
   is a one-sided twist; the study's headline uses the case poses only.
3. **M3 approximate** (D45): k^A1 and the rod-1 U-joint are not published; the small knuckle components differ.
4. **Compliance model**: truss wishbones (no arm bending; bracket members rigid by default), no torsional bush terms
   (D46), upright and rocker rigid by default (extension points exist), no tyre compliance in the K&C coefficients, no
   preload / geometric stiffness in the linear solve (the nonlinear solve has it), no hysteresis or nonlinear bushes.
   Every stiffness is an assumption; the absolute values need one rig measurement to calibrate.
5. **Combined curves** add the linear compliance under each case's tyre load at the rigid pose of each travel; they do
   not re-solve the spring equilibrium with compliance (route 2 with elastic links), and impact cases are skipped.
6. **Body-to-ground gradient** ignores the CG shift from tyre roll (W_s h_ra φ_t, second order) and uses one tyre
   rate for all four tyres.
7. **Run API**: CLI `python -m suspkin arb | compliance`, `project run … arb | compliance` and `project run …
   vehicle_motion --roll-gradient` added in the review (arb-compliance #5); the nonlinear compliance solve uses a dense finite-difference Jacobian (about 0.2 s per load).
8. Deviations D42–D46 are in `docs/theory_deviations.md`.
