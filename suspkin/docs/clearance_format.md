# Clearance envelope file (`schema: suspkin.envelope/1`)

`python -m suspkin clearance corner.yaml --env envelope.yaml [--bump A B --step S] [--steer A B --steer-step S]
[--out map.csv] [--report r.md] [--plot [png]]` sweeps the corner over bump × rack travel and reports, for every
checked pair of primitives, the minimum signed clearance (mm, negative = overlap) with the closest points and the
pose where it occurs, plus a clearance map (one row per grid point). Exit code 0 when every pair meets its required
clearance at every solved grid point, 2 otherwise (a clash, a pair below its required clearance or an unsolved grid
point), 1 for an input error. Coordinates are the reference frame (ISO 8855, mm, left-wheel template).

Every default is an **assumption**; the report lists the assumptions in force. Example: `studies/ulm019_envelope.yaml`.

```yaml
schema: suspkin.envelope/1
name: my car
assumptions: ["...", "..."]                   # echoed in the report and the CSV (default: generated from the sizes)
links: {wishbone: 19, tie_rod: 16, toe_link: 16, pushrod: 16, pullrod: 16, damper: null}  # capsule diameters, mm
rod_ends: {diameter: 22, points: [TRO, TRI, PO, PI]}  # spheres; null disables
rim:                                          # inner envelope, a solid of revolution about the spin axis
  barrel_radius: 150                          # mm (13 in rim assumed by default)
  flange_radius: 161                          # inner radius under the bead seats
  width: 177.8                                # between the bead seats
  flange_width: 12
  bead_seat_width: 20
  taper: 10
  offset: 0                                   # rim centre plane, mm outboard of the wheel centre WC
  # or: profile: [[t, r], ...]               # explicit inner profile, t along the outboard spin axis from WC
caliper: {centre: [x, y, z], half_size: [hx, hy, hz], axes: [[...], [...], [...]]}   # optional, upright frame
chassis:                                      # optional, body-fixed, reference frame unless frame: is given
  - {name: frame_tube, type: box, centre: [x, y, z], half_size: [hx, hy, hz]}
  - {name: tub, type: mesh, file: tub.stl, units: mm}           # STL, or STEP with suspkin[cad]
required: {default: 3, rim: 5, "pushrod~upper_rear": 2}         # mm: exact pair, then member name, then default
pairs: auto                                   # or a list [[a, b], ...]
ignore: [[pushrod, damper]]
trim_mm: 30                                   # see the pair rules
sweep: {bump: [-30, 30, 5], rack: [-30, 30, 5]}   # default grid (start, stop, step), overridden by the CLI
```

## Primitives and attachment

| name | primitive | carried by |
|---|---|---|
| `lower_front`, `lower_rear`, `upper_front`, `upper_rear` | capsule LF–LBJ, LR–LBJ, UF–UBJ, UR–UBJ | the wishbone |
| `tie_rod` (`toe_link` at the rear) | capsule TRI–TRO | itself (ends on the rack / chassis and the upright) |
| `pushrod` / `pullrod` | capsule PO–PI | itself |
| `damper` (only with a diameter) | capsule RD–DC | itself |
| `rod_end_<P>` | sphere at P | P's body |
| `rim` | solid of revolution about C + t·a | wheel / upright |
| `caliper` | box in the upright frame | upright |
| chassis items | box or triangle mesh | body |

The upright frame is built from upright points only (s02 symbols): origin C = WC, ŷ_u = a (outboard spin axis),
ẑ_u = the steering axis LBJ → UBJ with its a-component removed, x̂_u = ŷ_u × ẑ_u. At design with zero toe x̂_u is
about forward and ẑ_u about up.

## Pair rules (`pairs: auto`)

- Every link and rod end against the rim, the caliper and each chassis item; every two links that share no end
  point; every rod end against every link it is not part of.
- Skipped: two links that share an end point (they touch by construction), a rod end against a link on its own body,
  rod end against rod end, rim against caliper.
- A link end carried by the other primitive's body is trimmed by `trim_mm` (the pushrod end PO on its wishbone, a
  chassis pickup inside a chassis box). Links are never trimmed against the rim or the caliper.

## Distances

Analytic (`suspkin.clearance.geometry`, tested against closed forms, brute-force sampling and, when installed,
python-fcl): capsule–capsule and capsule–sphere in closed form; capsule–box by a 1-D minimisation of the convex box
signed-distance function along the core segment; capsule–revolved by the exact 2-D meridian distance minimised along
the segment (sampled at ≤ 2 mm, every local minimum refined by Brent); capsule–mesh by exact segment–triangle
distances (unsigned).

## Roll

A corner in a body-fixed rig sees body roll only as wheel travel relative to the body, and every primitive is
attached either to the corner or to the body, so roll adds no pose that the bump axis does not cover. It is not a
separate grid axis.

## Design constraint

`{type: min_clearance, pair: tie_rod~rim | pairs: [...], envelope: env.yaml, min: 5, travel: {...}}` in a
`suspkin.design/1` problem: the signed clearance of each pair (mm) ≥ min at every travel point; `min` defaults to the
envelope's required clearance. The design Jacobian of the clearance uses the same s07 route as every other output.

## The rim (parity phase, D53)

The rim is the car's own: the envelope file's `rim:` (parameters, `profile`, or `{preset: fs_13in, ...overrides}`
from `library/rims.yaml`), else the corner's wheel spec in the hardpoint file, `wheel: {loaded_radius: 230,
rim_preset: fs_13in}` or `wheel: {rim: {barrel_radius: …, flange_radius: …, width: …, offset: …}}`. With neither, the
scene has no rim: `ClearanceResult.rim_checked` is False, the report's assumptions say "NO RIM … NOT checked", and
the setup checker warns that clearance to the rim cannot be checked. `rim: null` in an envelope file turns the rim
off on purpose. Every corner topology has a scene (MacPherson strut tube `strut`, A-arm legs, multilink links
`link_*`, trailing-arm legs `arm`); their default diameters are `link`, `strut`, `arm` in `library/defaults.yaml`.
