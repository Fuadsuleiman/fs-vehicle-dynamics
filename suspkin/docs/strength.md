# Link safety factors and anti-roll bar sizing

Two strength checks on loads suspkin already computes. Engine: `suspkin/strength.py`; routes: `server/strength.py`;
tests: `tests/unit/test_strength.py`.

## Safety factors of the links

**Where**: Kinematics, bottom tab **Forces**, button **Safety factors**.

Every two-force link (wishbone legs, tie rod or toe link, push or pull rod) of both axles is listed with:

- its length (the distance between its two hardpoints);
- the largest tension and the largest compression it sees over the four load cases (braking, cornering, bump,
  combined) on either side of the car. Hover a force to see which case and corner gives it. The accelerations of a
  case are the ones set in the Forces tab, so editing a case there changes the table;
- its tube: outer diameter, wall thickness and material, which you type. **all front / all rear** copies a row's
  tube to every link of that axle. Tubes are kept on this computer for this car;
- the safety factor against yield, against buckling, and the lowest of them with what governs. Below 1.5 is marked,
  below 1 is red.

Until you type a link's tube, its row is computed with a 16 x 1.5 mm steel tube and marked **example tube**. That
tube is not your car's.

### The formulas

For a tube of outer diameter D and inner diameter d: area A = pi/4 (D² - d²), second moment I = pi/64 (D⁴ - d⁴),
radius of gyration r = sqrt(I/A), slenderness lambda = K L / r with K = 1 (pinned at both ends, the right value for
rod ends and spherical bearings).

- **Yield**: factor = yield strength x A / force, in tension and in compression.
- **Buckling**, compression only. A slender link (lambda above the transition sqrt(2 pi² E / yield)) follows Euler:
  P = pi² E I / (K L)². A stockier one follows Johnson's parabola: P = yield x A x (1 - yield x lambda² / (4 pi² E)),
  which stays below the yield load where Euler would promise more than the material can carry. The two meet at the
  transition, at half the yield load. The table says which one applied.

### What is not checked

- Rod ends, threaded inserts, welds, brackets and bolts. On most cars one of these fails before the tube.
- Bending. A pushrod or pullrod mounted on a wishbone is carried to the arm's three points by bracket members, so
  the legs' forces are those of a truss; the bending of a leg between its ends is not in the numbers. A bent or
  cranked link is not a pin-ended column.
- Fatigue, and loads beyond the four cases (a kerb strike, an off).
- The material values are typical handbook figures (for example 435 MPa for normalised 25CrMo4, 276 MPa for
  6061-T6). Use the certificate of the tube you buy, and remember that a weld in heat-treated aluminium or in 4130
  lowers the strength next to it.

## Sizing an anti-roll bar

**Where**: Setup lab, left column, **Size a bar**.

Pick one of the four bars of the lab (A or B, front or rear). The lab already knows the bar's own torsional rate for
the roll stiffness you asked of it, and how far the bar twists at the cornering limit. Type the active length (the
part of the bar that twists, between the arms) and choose the material. The table lists the solid bar and the hollow
sections with the same rate:

- rate K = G J / L with J = pi (D⁴ - d⁴) / 32, so the solid diameter is (32 K L / (pi G))^(1/4) and for a chosen
  outer diameter the inner one follows;
- mass of the active length, and what the tube saves against the solid bar;
- the shear stress at the outer surface at the twist of the cornering limit, tau = G x twist x D / (2 L), as a
  safety factor against the shear yield (yield / sqrt(3)). A larger, thinner tube is lighter and more stressed at
  the same twist;
- a wall under 1 mm is marked thin.

What it leaves out: the arms' bending and the play of the bearings make the built bar softer than its torsion
section (by a few percent to a few tens of percent), and splines, flats, bends and welds raise the stress locally.
Without bar geometry in the setup, the lab's bar rate and twist rest on an assumed lever (docs/setup_lab.md), and so
does the size.

## API

`GET /api/strength/info` (materials), `POST /api/strength/links {cases?, tubes?, end_factor?, vehicle?}`,
`POST /api/strength/bar {rate_Nm_per_deg, length_mm, material, twist_deg?}`.
