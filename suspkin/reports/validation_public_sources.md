# Verification and validation against public sources

suspkin 0.8.0, branch `suspkin/validation`. Every number below is printed by
`python3 -I scripts/validation_public_sources.py` (run from `suspkin/`) and pinned by the tests in
`tests/validation/`. Section references (s01 … s12) are to the team's theory reference.

## What counts as what (Oberkampf & Roy, s11)

- **Verification** asks whether the code solves its equations right. A comparison with **another code** (Project
  Chrono, RACE Software, OptimumK, a CAD motion study) is a *code-to-code comparison*: verification-type evidence,
  and weak evidence, because both codes can share a definition or input error (O&R p.27, p.58–59, p.173–174; s11).
  NASA's Validation Level 2 would accept agreement with a higher-fidelity model only if that model has its own
  validation score of at least 2; neither Chrono's generic templates nor the RACE demo has one we can cite, so both
  are logged as **code comparison, not validation**.
- **Validation** is the accuracy assessment of the model against **measurement** of the same system response
  quantity (SRQ), with the measurement uncertainty attached (O&R p.25–38). Here only Knapczyk & Maniowski's rig data
  are measurements. The metric is reported in the SRQ's units with its interval and carries no accuracy requirement;
  adequacy is a separate decision against a requirement set beforehand (s11 "Reporting and adequacy").
- **Calibration** (adjusting a parameter to agree) is not validation. Nothing below was tuned. One diagnostic removes
  a constant offset per curve (Knapczyk "offset-removed"); it is reported as such and not counted as evidence.

## 1. Project Chrono::Vehicle templates (cross-tool verification)

| Item | Value |
|---|---|
| Source | github.com/projectchrono/chrono, `data/vehicle/generic/{suspension,vehicle}`, commit 91f13f93 (2026-11-09) |
| Licence | BSD-3-Clause; the 10 JSON files and the licence are copied to `validation/chrono/data/` |
| Kind | code comparison (verification) |
| Adapter | `validation/chrono.py`: Chrono template frame (x fwd, y left, z up, m, left side) + Suspension Location → ISO 8855 mm; point maps per template in its docstring |
| PyChrono | **not available.** `pip install pychrono` installs pychrono 1.1.0 from PyPI, an unrelated MIT timing/scheduling library (metadata "managing delays, scheduling tasks…", author striatp, 10 kB, no `pychrono.vehicle`). The real bindings (pychrono 10.0.0) are on the `projectchrono` conda channel only (~535 MB + CUDA/MKL/VSG); no conda in the environment and fetching conda tooling was not permitted. |
| Chrono reference curves | **PENDING.** `scripts/validation_chrono_reference.py` (written, not run) generates `validation/chrono/<Template>_heave.csv`; the comparison test then runs (camber, toe 1e-3 deg; spindle position 1e-2 mm) instead of skipping. |

What runs now: geometric consistency of the conversion and of suspkin on Chrono's geometry.

| Template → suspkin | Rigid distances checked (from the JSON alone) | Max distance error over ±60 mm travel | Design residual | Grübler / numerical mobility | suspkin camber at −60 / +60 mm | toe at −60 / +60 mm | WC y at −60 / +60 mm | Verdict |
|---|---|---|---|---|---|---|---|---|
| DoubleWishbone → `double_wishbone` (rack, direct-acting) | 10 | 2.3e-13 mm | 8.6e-14 mm | 2 / 2 | +0.499 / −1.032° | +2.565 / −1.326° | 1087.88 / 1100.44 mm | consistent; curves pending |
| MacPhersonStrut → `macpherson` | 7 | 2.3e-13 mm | 6.6e-14 mm | 2 / 2 | +1.101 / −0.603° | +1.824 / −2.179° | 1095.74 / 1097.15 mm | consistent; curves pending |
| MultiLink (5-link) → `multilink` custom (A-arm + 2 links + tie rod) | 9 | 2.3e-13 mm | 2.3e-14 mm | 2 / 2 | +1.366 / −2.309° | −0.143 / +0.156° | 953.45 / 938.64 mm | consistent; curves pending |
| SemiTrailingArm → `semi_trailing_arm` | 3 | 3.4e-13 mm | 1.3e-13 mm | 1 / 1 | +1.602 / −1.711° | +1.127 / −0.945° | 1108.14 / 1090.07 mm | consistent; curves pending |
| SolidAxle → `suspkin.axle/1` | lower/upper link, track bar | — | four links alone: zero | 4 links + track bar: rank 5 (independent screw count), **mobility 1**; four links alone: 2 / 2 | — | — | — | **finding**: Chrono's rigid locator set leaves one freedom; suspkin rejects it ("remove 1") |

The solid-axle finding: Chrono's generic SolidAxle joins each of two lower links, two upper links and the track bar
to the chassis by a universal joint and to the axle by a spherical joint, one distance constraint each, so 5 of the
axle's 6 freedoms are removed (singular values of the 5 × 6 screw Jacobian 1.874 … 0.0165, rank 5, computed from
the JSON without suspkin). With ideal joints that axle can heave but not roll; Chrono tolerates it through its
constraint solver, suspkin's solid axle (heave and roll, s06 Grübler check) refuses it by design. The cross-tool
curve for it is therefore left out; the four-link subset is a valid two-freedom suspkin axle.

## 2. Knapczyk & Maniowski (2006): rig validation of the multilink (five-rod) corner

| Item | Value |
|---|---|
| Source | J. Knapczyk, M. Maniowski, Mech. Mach. Theory 41 (2006) 1031–1047; Fig. 3 (p.1036) kinematic rig; Fig. 7 (p.1043) compliance rig |
| Licence | Elsevier, paywalled; PDF not committed. Only numbers read off two figures are stored (`validation/knapczyk/`, SOURCE.md) |
| Kind | **validation** (measurement on a rig; unit-level: one corner, body fixed, spring removed) |
| Model inputs | Table 1 joint coordinates (measured on a CMM by the authors) + A1 datum orientation, already in `data/examples/multilink_knapczyk_five_rod.yaml` (TC-KNA-01). No calibration. Not blind (the figure was seen before the comparison). |
| Referent | mean of 3 repetitions and ±2σ (CI) bounds, digitised by `scripts/validation_knapczyk_digitise.py` (±1 px ≈ ±0.7 mm in o_z, ±0.17 mm o_x, ±0.15 mm o_y, ±0.007° δ, ±0.03° γ, ±0.06° φ). Instrument uncertainty stated by the paper (95 %): ±0.5, 1.0, 1.0 mm; ±0.1, 0.2, 0.1°. |
| SRQs | knuckle origin o_x, o_y (mm) and angles δ (steer = −toe), γ (= −camber), φ (wheel pitch) vs o_z, −100…+100 mm (paper eqs 3–4) |
| Metric | s11 Route A (comparison of means; s = half band / 2, n = 3, t₀.₀₅,₂ = 2.920, 90 % CI) and Route C (area metric d, deterministic model vs the band) |
| Requirement for adequacy (set beforehand) | s11 rig targets: ±0.5 mm positions, ±0.1° angles |

suspkin reproduces the published datum pose at o_z = 20 mm: o = (−1.9000, 711.7000) mm, δ 0.1531°, γ 0.9569°,
φ 3.6483° against A1's 0.155°, 0.957°, 3.647°.

| SRQ | n | Band ±2σ (mean) | \|Ẽ\|avg ± CI₉₀ | \|Ẽ\|max (at o_z) ± CI | Mean signed Ẽ | d avg / max | Points inside band | Offset-removed \|Ẽ\|avg / max (diagnostic) | Adequacy (absolute) |
|---|---|---|---|---|---|---|---|---|---|
| o_x (mm) | 21 | 0.909 | 1.174 ± 0.759 | 2.504 (−81) ± 0.821 | −0.785 | 0.420 / 1.529 | 43 % | 1.297 / 3.012 | inconclusive |
| o_y (mm) | 21 | 1.484 | 0.521 ± 1.248 | 1.753 (+90) ± 1.243 | −0.021 | 0.007 / 0.279 | 95 % | 0.453 / 1.980 | inconclusive |
| δ (deg) | 20 | 0.198 | 0.196 ± 0.166 | 0.241 (−9) ± 0.166 | −0.187 | 0.017 / 0.045 | 30 % | 0.035 / 0.213 | inconclusive |
| γ (deg) | 21 | 0.245 | 0.345 ± 0.206 | 0.421 (−28) ± 0.207 | −0.343 | 0.100 / 0.176 | 0 % | 0.040 / 0.104 | inadequate |
| φ (deg) | 21 | 0.186 | 0.275 ± 0.157 | 0.609 (−91) ± 0.152 | +0.277 | 0.121 / 0.429 | 24 % | 0.144 / 0.351 | inadequate |

**Validation metric (headline):** camber-type angle γ: |Ẽ|avg = 0.345 ± 0.206° (90 %), |Ẽ|max = 0.421°, area
metric d avg 0.100°, max 0.176°; toe-type angle δ: |Ẽ|avg = 0.196 ± 0.166°, d avg 0.017°; lateral position o_y:
|Ẽ|avg = 0.52 ± 1.25 mm with 95 % of points inside the measured band.

Reading:

- The angle errors are mostly a **constant offset** (mean signed Ẽ ≈ |Ẽ|avg for δ, γ, φ). With one offset per
  curve removed, γ agrees to 0.040° on average and δ to 0.035°, inside the bands. The offset is in the referent's
  definition, not in suspkin: the paper's **own model curve** in Fig. 3 reads γ ≈ 1.57° at the datum height,
  where its A1 datum (which suspkin reproduces) is 0.957°; the measured knuckle pose is "with respect to the rig
  base" (p.1035), whose alignment to the car frame is not given. So absolute angles are not comparable to better
  than about 0.3–0.6°, and the shape comparison is the meaningful one. This is recorded, not calibrated away.
- o_x drifts in rebound (Ẽ = −2.5 mm at o_z = −81 mm, beyond the band); the offset-removed form does not help, so
  this is a shape difference. The paper's own model curve is closer to suspkin there (suspkin − paper model ≤ 0.88
  mm) than to the measurement: both rigid models miss the same rebound trend, consistent with rubber bushings
  (the paper's later sections) that a rigid five-rod model does not carry.
- If the published σ were already the standard error of the mean, the Route A intervals would be √3 larger
  (`ci_avg_if_sem`, e.g. γ ± 0.358°), and γ would read inconclusive rather than inadequate.

Compliance rig (Fig. 7, f_x = −1 kN at both wheels; suspkin's `compliance.knapczyk` M1–M3; Route C d against the
measured ±2σ band, E = model − regression):

| Component | Measured regression | Band ±2σ | M1 (E, d) | M2 (E, d) | M3 (E, d) |
|---|---|---|---|---|---|
| x (mm) | −0.362 | 0.965 | −0.155 (+0.207, 0) | +0.436 (+0.798, 0) | −0.153 (+0.209, 0) |
| y (mm) | −0.061 | 1.210 | −0.021 (+0.039, 0) | +0.137 (+0.197, 0) | +0.129 (+0.190, 0) |
| z (mm) | +0.806 | 2.377 | +1.734 (+0.929, 0) | +1.679 (+0.874, 0) | +1.651 (+0.846, 0) |
| e_x (deg) | −0.161 | 0.144 | +0.046 (+0.207, **0.058**) | −0.140 (+0.021, 0) | −0.125 (+0.036, 0) |
| e_y (deg) | +1.292 | 1.413 | +0.083 (−1.209, 0) | +0.759 (−0.533, 0) | +1.105 (−0.187, 0) |
| e_z (deg) | −0.000 | 0.027 | +0.007 (+0.008, 0) | −0.013 (−0.012, 0) | −0.010 (−0.010, 0) |

M3 lies inside every band; M1 misses e_x, as the paper says. The bands are wide (hysteresis scatter), so d = 0 is
"no evidence of mismatch", not evidence of match (s11 Route C).

## 3. RACE Software double-wishbone demo (cross-tool comparison)

| Item | Value |
|---|---|
| Source | RACE Software, "Demo Simulation – Double Wishbone Suspension – ADVANCED" (2024), race.software/wp-content/uploads/2024/05/RACE_Software_Demo_Simulation_Double_Wishbone_Suspension_ADVANCED.pdf, read 2026-11-10 |
| Licence | none stated (all rights reserved): only the numbers are stored, in `validation/race/race_demo_published_values.yaml`, marked "third-party published values, used for comparison only"; no text, figure or PDF copied |
| Kind | code comparison (verification) |
| Inputs | Table 1 (17 hardpoints), Table 3 (spring 30 N/mm, ARB 10000 N·mm/deg, R_L 300 mm, wheelbase 2200 mm, rack 80 mm) |
| Frame and roles | inferred (Fig. 1 unreadable): X rearward, Y right, Z up, ground Z = 800, left front corner; p-numbers mapped by position (`validation/race.py`). Supported by caster sign, ARB 19.8/39.7 N/mm reproduced, RACE's internal wheel-rate-in-roll identity |
| Metric | difference suspkin − RACE against the report's rounding (half a printed unit); gradients/rates also within 5 % |
| Result | of 55 KPIs: **15 agree to printed precision, 7 within 5 %, 18 discrepancies, 15 not compared** |

Agreements (printed precision): damper and spring ratio 0.7347 (0.73), ARB ratio 0.4912 (0.49), ARB rate at drop
link 19.83 / 39.65 N/mm (19.8 / 39.7), steering ratio 0.3697 deg/mm (0.37), lock angles 29.88 / −31.53° (29.9 /
−31.5), caster 5.102° (5.1), bump camber −20.34 deg/m (−20.3), Ackermann 20.25 % (20), anti-dive 0.0106 N/N and
0.606° (0.011, 0.6), anti-lift −0.0094 N/N and −0.541° (−0.009, −0.5).
Within 5 %: roll camber, bump/roll steer at −25 mm, bump castor 3.62 (3.7), recession 9.45 (9.1) mm/m, contact
lateral migration 70.4 (71.9) mm/m, RC wheel-load variation 0.0704 (0.072) N/N.

Differences explained by definition (the suspkin value quoted uses RACE's definition once identified):

| KPI | suspkin default | RACE | Definition difference |
|---|---|---|---|
| Lock angles | +31.53 / −29.88° (left wheel, rack +80 / −80) | −31.5 / +29.9 | RACE: + = steering right, its "right rack" is +Y = ISO −y |
| Ackermann | 20.65 % (T = steer-axis ground track 1461 mm) | 20 % | RACE uses the contact-patch track (1500 mm): 20.25 % |
| Caster, trail | 5.194°, 18.18 mm (LBJ–UBJ line) | 5.1°, 17.1 mm | RACE's agree with the instant steer axis (s02, wheel centre held): 5.102°, 17.20 mm |
| Bump camber | −20.17 deg/m (derivative at design) | −20.3 | least-squares slope over ±50 mm: −20.34 |
| Roll camber / steer | = bump values (body-referenced, independent corner) | −20.4, −2.9 … | same quantity per m of opposite wheel travel |
| Anti-dive / anti-lift | (angles) | N/N and deg | RACE's N/N = tan of the side-view path angle (contact point for braking, wheel centre for traction, sign flipped) |
| RC wheel-load variation | 0.0704 | 0.072 N/N | = front-view swing slope at the contact = 2h/T |

Discrepancies (not explained by any definition found; flagged):

| KPI | suspkin | RACE | Diff | Probable cause (hypothesis, not shown) |
|---|---|---|---|---|
| Static camber, toe | 0, 0 | −0.02, +0.03° | 0.02, 0.03° | RACE evaluates at a static-load pose of its compliant ("ADVANCED", bushed) model; the design hardpoints have a lateral spin axis |
| Track | 1500.0 | 1500.3 mm | 0.3 mm | same static pose |
| KPI | 8.63 (instant axis) / 8.62 (ball joints) | 8.5° | 0.13° | unknown definition or static pose |
| Trail (instant axis) | 17.20 | 17.1 mm | 0.10 mm | just outside rounding |
| Scrub radius | 19.26 / 19.70 | 20.6 mm | 1.3 mm | unknown definition or static pose |
| WC offsets x, y | −9.09, 65.15 | −9.6, 64.3 mm | 0.5, 0.85 mm | same |
| Bump/roll steer on centre, at +25 mm | −3.18, −1.97 | −3.0 (−2.9), −1.7 deg/m | 0.18–0.28 deg/m | bush deflection under spring preload in RACE's compliant model; the ±50 mm slope (−3.20) does not close it |
| Wheel rate on centre, ±25 mm, in roll | 19.66, 20.83, 18.59, 29.22 | 28.4, 30.2, 27, 37.9 N/mm | −8.4 … −9.4 N/mm | a near-constant ~8.7 N/mm extra in all four, including roll: a parallel stiffness, e.g. bush torsional rates; suspkin uses k·MR² + F·dMR/dz with RACE's k and installed load |
| Spring installed length | 321.29 (\|p58 − p59\|) | 326.4 mm | 5.1 mm | RACE's installed state is not the design hardpoints (its load 4845 N = 5000 − 30 × 5.17 is consistent with 326.4 − 321.3) |
| RC height | 52.81 (kinematic, s03) | 54 mm | 1.2 mm | RACE lists it under the lateral-force test (force-based, compliant); 0.072 × 750 = 54 |

Not compared (15): the 12 compliance KPIs (need the bush rates, which the report does not tabulate), the static
tie-rod load (needs corner load and bush preloads), the spring installed load (needs the preload reference length)
and the rack travel (an input).

## 4. OpenSus FSAE hardpoints (GPL-3)

| Item | Value |
|---|---|
| Source | github.com/A-CGray/OpenSus, commit 6b90265b, `Examples/SuspensionPlottingExample.m` |
| Licence | GPL-3: **not committed**. The test reads the team's local copy from `$SUSPKIN_OPENSUS_DIR` (default `/home/claude/theory/validation_data/opensus_fsae`) and skips when absent |
| Kind | static-geometry verification (OpenSus publishes no outputs) |
| Compared | front and rear corners build, design residual zero, Grübler = numerical mobility, ±25 mm sweep solves; caster and KPI at design equal the ball-joint construction to 1e-9° |
| Result | passes locally (4 tests); skipped where the data are absent |

## Credibility card: Validation factor (s11 template, proposed student adaptation)

| Factor | Evidence level | Review level | Score (0.7 E + 0.3 R, capped at E + 0.5) | Target | Gap | Evidence reference |
|---|---|---|---|---|---|---|
| Validation | **1.5** | 0 | **1.05** | 2 | 0.95 (yellow) | this report; `tests/validation/` |

Evidence: Level 1 met (textbook referents and sanity tests: Blundell, Dixon, Gillespie cases in earlier phases).
Level 2 ("agrees with experiments on unit problems, meeting program requirements") is **partly** met: one
experimental unit problem (Knapczyk five-rod corner on a rig, measured inputs, no calibration) gives o_y inside the
band at 95 % of points and δ, γ shapes within 0.04° once the referent's frame offset is removed, but the absolute
angles miss the ±0.1° requirement (γ inadequate, δ inconclusive) and o_x misses the rebound trend. The Chrono and
RACE comparisons are code comparisons and do not raise the validation level (O&R; NASA would need the other model's
own validation ≥ 2, which is not documented). Review: none yet.

Validation evidence (three fields, s11): accuracy assessment — unit tier, SRQs o_x, o_y, δ, γ, φ, n = 3 replications
(published mean and ±2σ only), Routes A and C, γ |Ẽ|avg 0.345 ± 0.206°, |Ẽ|max 0.421°, d avg 0.100°, not blind;
prediction uncertainty at other conditions — not assessed (no hardpoint uncertainty published); adequacy against
±0.1° / ±0.5 mm — **inconclusive to inadequate** for absolute pose, adequate in shape for δ and γ.

PCMM model-validation element: 1.0 (quantitative, but for SRQs and conditions not directly relevant to our car: a
road-car rear multilink on a rig). Not validated: the team's car, double-wishbone pushrod corners, steer, combined
motions, compliance of our joints. A corner-jig test on our car (s11 benchmark tier) is what reaches Level 2–3.

## Gaps

1. Chrono reference curves pending (needs the conda-only PyChrono); the comparison tests skip until the CSVs exist.
2. Knapczyk data are digitised from figures (±1 px); the rig-frame alignment of the angles is not published.
3. RACE's p-number roles and frame are inferred; its Fig. 1 should be checked by a person.
4. No Chrono or RACE result carries its own validation, so neither raises the Validation level.
