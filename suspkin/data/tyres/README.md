# Tyre files that come with suspkin

Three `.tir` files are in this folder. Two are invented, one is from the open literature. Nothing else belongs
here: a team's own tyre data is usually confidential, and suspkin reads it from wherever the team keeps it.

| File | What it is | Use it for |
|---|---|---|
| `synthetic_generic_fs.tir` | Invented MF 5.2 coefficients that look like a Formula Student slick. Not a real tyre. | Examples, tests, trying the app |
| `synthetic_generic_fs_mf61.tir` | The same idea in MF 6.1, with invented inflation pressure terms. Not a real tyre. | Trying the pressure fields |
| `fs_tyre_harsh_shyrokau_2019.tir` | A real Formula Student tyre, as published. | A real tyre to compare against |

## The published tyre

Source: D. Harsh and B. Shyrokau, "Tire Model with Temperature Effects for Formula SAE Vehicle", Applied Sciences
9(24), 5328, 2019, https://doi.org/10.3390/app9245328. The article is open access under the Creative Commons
Attribution 4.0 licence (CC BY 4.0, https://creativecommons.org/licenses/by/4.0/), which allows copying and
adapting with credit to the authors. The file holds the values of the article's Appendix A, "Tire Property File":
a tyre developed by Formula Student Team Delft with Apollo Vredestein, measured on a flat-track tyre test rig.

What was changed, and nothing else:

1. The article states `FITTYP = 62` (MF 6.2). Every coefficient it gives belongs to the MF 6.1 set, and suspkin
   evaluates MF 6.1, so the file here states `FITTYP = 61`. An MF 6.2 solver may differ in terms this file does
   not use.
2. The blocks a `.tir` file must have and the article does not print were added: units (SI), tyre side, use mode,
   reference speed. They are marked `added` in the file.

No coefficient was changed. The article notes that coefficients it does not list are zero.

What to know before using it:

- **Wheel size.** The file's unloaded radius is 0.17 m (it follows from its own rim radius 0.127 m and aspect
  ratio). A car drawn for a larger wheel sits lower on this tyre; the Simulation tab warns when the tyre's radius
  and the car's wheel centre height disagree.
- **Loads.** It was measured at 600 N and 1000 N. Far from those loads the fit extrapolates.
- **Camber and pressure.** The fit has no camber coefficient and no inflation pressure coefficient: camber changes
  the tyre's attitude in suspkin but not this tyre's grip, and the pressure fields stay hidden.
- **Combined slip.** Only five combined-slip coefficients are given; the article names combined slip as future work.
- **Offsets.** The lateral force at zero slip is about 13 % of the load at 600 N (`PVY1 = 0.1`, `PHY1 = 0.008`).
  suspkin mirrors the tyre for the right side of the car, so the two offsets oppose each other across an axle.
- **Peak.** The lateral force peaks near 15 degrees of slip at 600 N (peak friction 1.75 one way, 1.55 the
  other), the longitudinal force near 13 % slip (1.57). These are what the published coefficients give.

## Temperature

The article extends the Magic Formula with a tread temperature: with `dT = (T - TREF) / TREF`, friction is
multiplied by `1 + T3 dT + T4 dT²` and the stiffnesses by similar terms (`TY1`, `TY2`, `TX1`, `TX2`). The file
carries these values (`TREF = 50` °C).

suspkin's tyre thermal model scales grip with a curve of factor against temperature. In the Simulation tab, the
button "Use it as the thermal model's grip curve" builds that curve from `TY3`, `TY4`, `TX3`, `TX4` and `TREF`,
from 20 to 80 °C, and switches the thermal model on. Outside that range the curve is held at its end values: the
article's measurements end near 80 °C and the quadratic says nothing beyond them. The stiffness terms are not
used. How fast the tyre heats and cools is still the thermal model's own setting, not the article's thermal model.

## Other tyres

Hoosier, Avon, Continental and Goodyear do not publish force and moment data for their Formula Student tyres. The
usual source is the FSAE Tire Test Consortium, whose data is for members only and may not be redistributed, so
none of it is here. Load your own `.tir` in the Simulation tab (MF 5.2 or MF 6.1).
