# Conventions (summary of s01)

This is a short summary. Section s01 ("Conventions") of the team's Suspension kinematics theory reference
is the authority. When the two differ, s01 wins and this page is wrong.

## Frame, units, origin

| Item | Rule |
|---|---|
| Axes | ISO 8855, right-handed: x forward, y left, z up |
| Origin | ground plane, mid-track, front-axle line, static design ride height |
| Units inside the code | mm, N, rad |
| Units of outputs | mm and degrees (gradients in deg/mm or deg/m, stated per output) |
| Side | formulas are written for the left wheel. A right corner is mirrored onto the left template with M = diag(1, −1, 1), which is applied to points only, and its angles are recomputed |

## Signs

| Quantity | Positive when |
|---|---|
| Bump (jounce) | the wheel moves up relative to the body |
| Roll φ | right side down (right-hand rotation about +x) |
| Pitch θ | nose down (right-hand rotation about +y) |
| Steer δ | left turn, on both wheels (right-hand rotation about +z) |
| Camber γ | top of the wheel outboard; negative = top inboard. Relative to the body unless labelled "ground" |
| Toe | toe-in, per wheel; total toe = toe_L + toe_R |
| Caster ν | top of the steering axis rearward |
| KPI λ | top of the steering axis inboard |
| Scrub radius r_s | the steering axis meets the ground inboard of the contact point |
| Mechanical trail t_m | the steering axis meets the ground ahead of the contact point |
| Motion ratio | spring (damper) displacement ÷ wheel displacement, compression positive. MR and MR² reported together |

## Adopted definitions

- Spin axis **a**: the unit vector from the wheel centre C to an outboard point on the spin axis.
- Steering axis **u**: from the lower point L (LBJ) to the upper point U (UBJ).
- Reference travel: the wheel-centre vertical displacement relative to the body, z_W.
- Contact point P: the lowest point of a rigid disc of the loaded radius in the wheel plane. P_k is the
  upright-fixed (locked) point that coincides with P at design.
- Angles from vectors: always atan2, never acos or asin alone.
- Caster, KPI, scrub and trail are projected angles and distances in the vehicle side and front elevations.
- Transmission angle μ of a two-force link (tie rod / toe link, push/pullrod; D36): the mechanism-design
  convention, 90° ideal and 0° (or 180°) toggle, μ = atan2(|ê·v_B|, |ê × v_B|) with ê the link direction and v_B
  the velocity of the driven point, reported folded onto [0°, 90°]. Placard thresholds (DEFAULT): warning < 20°,
  critical < 10°.

## Source frames supported by the hardpoint loader

`r = s R (r_src − o_src)` (s01 "Transforms into our frame"): `ISO8855` (also Dixon and Blundell §4.10),
`BLUNDELL_BOOK` (x rearward, y right, z up), `SAE` (x forward, y right, z down), and `CREO_ULM019` (the team
car's CAD frame: +Z forward, +Y up, +X car left). Units: `mm`, `m`, `in`, `ft`.
