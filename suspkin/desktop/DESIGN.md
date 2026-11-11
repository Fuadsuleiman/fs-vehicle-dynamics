# suspkin desktop: design reference

The approved mockups (Main, Picking, Checker, light and dark) are the source of truth. This file copies their
tokens into semantic names; `ui/src/styles.css` defines exactly these variables, and the 3D viewport and plots read
the same variables at runtime, so a theme switch recolours everything.

## Principles

- Light CAD-style chrome: white title bar and tab strip, a grey Office-style ribbon with labelled groups, panels
  with a grey header strip and 1 px borders, 3 px gutters between panels.
- Sentence case everywhere ("Run checks", "Corner at design pose"). No all-caps labels, no letter-spacing, no
  middle-dot separators, no coloured left stripes, no decorative monospace (numbers use tabular figures of the
  text font).
- The dark theme is mid-grey (panels `#2A2E33`, workspace `#1F2226`), never near-black with neon.
- Colour carries meaning only for link families, severities and the accent.

## Type

| Use | Font | Size / weight |
|---|---|---|
| Everything | Source Sans 3 (bundled, `@fontsource/source-sans-3`), then Segoe UI, system-ui | 13 px / 400 |
| Panel headers, group headers in grids, selected names | same | 13 px / 600 |
| Ribbon button labels | same | 12 px / 400, line-height 1.15 |
| Ribbon group captions, small notes, plot ticks | same | 11.5 px (ticks 10.5 px) |
| Numbers | same, `font-variant-numeric: tabular-nums` | right-aligned in grids |

## Spacing and sizes

| Element | Size |
|---|---|
| Title bar | 30 px, icon buttons 26 x 24 |
| Ribbon tab strip | 28 px; tabs padding 4 x 14 px; the active tab joins the ribbon (ribbon background, 1 px border, no bottom border) |
| Ribbon | 86 px; large buttons 64 px wide, 24 px icon, 1.5 px stroke; group caption under the buttons; 1 px group divider |
| Panel header | 26 px, padding 0 8 px, weight 600 |
| Tree row | 22 px; indent 12 px per level; 12 px chevron, 16 px glyph |
| Grid row (properties) | padding 3 x 8 px; label column 110 px |
| Bottom results panel | 214 px |
| Side panels | Model 268 px, Properties 300 px, Areas 240 px |
| Status bar | 22 px, items separated by 1 px rules |
| Radius | 2 px on inputs and buttons; panels square |

## Colour tokens

Light and dark values are from the mockups' `--kXXXXXX` map (the name was the light hex).

| Token | Light | Dark | Mockup key | Use |
|---|---|---|---|---|
| `--bg-app` | `#E9EBEE` | `#1F2226` | kE9EBEE | workspace behind panels |
| `--surface` | `#FFFFFF` | `#2A2E33` | kFFFFFF | panels, title bar, tab strip, inputs |
| `--surface-overlay` | `#FFFFFFE6` | `#2A2E33E6` | kFFFFFFE6 | legend over the viewport |
| `--ribbon` | `#F6F7F8` | `#2C3035` | kF6F7F8 | ribbon, motion bar, search field |
| `--panel-header` | `#EEF0F2` | `#353A40` | kEEF0F2 | panel and tab headers |
| `--section` | `#F3F5F7` | `#31363B` | kF3F5F7 | group rows inside grids |
| `--border` | `#C9CED4` | `#474D54` | kC9CED4 | panel and input borders |
| `--border-titlebar` | `#D3D8DD` | `#40464D` | kD3D8DD | title bar rule |
| `--border-group` | `#D7DBE0` | `#40464D` | kD7DBE0 | ribbon group dividers, inactive tabs |
| `--border-subtle` | `#E3E6E9` | `#3C4248` | kE3E6E9 | rules inside panels, plot grid |
| `--border-faint` | `#EEF0F2` | `#353A40` | kEEF0F2 | grid cell rules |
| `--border-strong` | `#AEB6BE` | `#5C646C` | kAEB6BE | small buttons |
| `--border-menu` | `#8C959E` | `#7F8891` | k8C959E | menus, tooltips |
| `--text` | `#1C2126` | `#E4E7EA` | k1C2126 | body text |
| `--text-2` | `#33393F` | `#C9CED4` | k33393F | title, secondary text, icons |
| `--text-3` | `#4E5862` | `#AEB6BE` | k4E5862 | units, inactive tabs |
| `--text-muted` | `#5A646E` | `#A3ABB3` | k5A646E | captions, meta columns |
| `--text-disabled` | `#9AA3AC` | `#6E7780` | k9AA3AC | disabled icons |
| `--icon` | `#24303C` | `#D5DADF` | k24303C | ribbon icons |
| `--accent` | `#1F5FAF` | `#4C8BE0` | k1F5FAF | File tab, focus, slider, plot cursor |
| `--accent-strong` | `#174A8A` | `#9CC3F5` | k174A8A | link hover, selected label |
| `--accent-hover` | `#DCE6F2` | `#34465C` | kDCE6F2 | ribbon hover, pressed ribbon button |
| `--accent-hover-border` | `#9DB8DA` | `#4F6F99` | k9DB8DA | pressed ribbon button border |
| `--accent-selected` | `#CFE0F5` | `#2F4A6E` | kCFE0F5 | selected tree / table row, view-cube face |
| `--accent-selected-border` | `#8EB2E0` | `#5A7FB0` | k8EB2E0 | selected row outline |
| `--accent-wash` | `#1F5FAF33` | `#4C8BE055` | k1F5FAF33 | selection halo |
| `--text-selection` | `#B9D1EE` | `#3A5A85` | kB9D1EE | `::selection` |
| `--viewport-top` | `#C9D3DE` | `#3B424A` | kC9D3DE | viewport gradient, top |
| `--viewport-bottom` | `#F2F4F6` | `#24282C` | kF2F4F6 | viewport gradient, 70 % down |
| `--cube-top` | `#E9EDF1` | `#565E66` | kE9EDF1 | view cube top face |
| `--cube-side` | `#DDE2E7` | `#4A5158` | kDDE2E7 | view cube side faces |
| `--cube-edge` | `#7C8690` | `#8A939C` | k7C8690 | view cube edges, centre lines |
| `--cube-front-edge` | `#5B83B8` | `#6F9BD6` | k5B83B8 | view cube front edge |
| `--ground-line` | `#4E5862` | `#AEB6BE` | k4E5862 | ground line |
| `--ground-hatch` | `#8C959E` | `#7F8891` | k8C959E | ground hatch / grid |
| `--chassis-fill` | `#E4E8EC` | `#31363C` | kE4E8EC | chassis outline fill |
| `--chassis-edge` | `#AEB6BE` | `#5C646C` | kAEB6BE | chassis outline |
| `--tyre` | `#3A4249` | `#15181B` | k3A4249 | tyre |
| `--tyre-edge` | `#1C2126` | `#E4E7EA` | k1C2126 | tyre outline, point outlines |
| `--rim` | `#BFC6CD` | `#5E666F` | kBFC6CD | rim face |
| `--upright` | `#5A6470` | `#8E98A2` | k5A6470 | upright and spindle |
| `--rocker-fill` | `#D5DADF` | `#454C53` | kD5DADF | rocker plate |
| `--point-fill` | `#FFFFFF` | `#2A2E33` | kFFFFFF | point glyph fill |
| `--error` | `#C62828` | `#FF6B6B` | kC62828 | error icon |
| `--error-text` | `#B71C1C` | `#FF8A80` | kB71C1C | error value |
| `--error-bar` | `#E57373` | `#C94F4F` | kE57373 | error part of a bar |
| `--warning` | `#B26A00` | `#F2B24C` | kB26A00 | warning icon |
| `--warning-text` | `#8A5A00` | `#F2C46B` | k8A5A00 | warning value |
| `--warning-wash` | `#FFF3D6` | `#4A3A14` | kFFF3D6 | flagged value cell |
| `--ok` | `#2E7D32` | `#5CC26A` | k2E7D32 | passed |
| `--run` | `#1F8A70` | `#3DBE9A` | k1F8A70 | run / play icons |
| `--shadow` | `#00000033` | `#00000080` | k00000033 | menu shadow |
| `--on-accent` | `#FFFFFF` | `#FFFFFF` | on-accent | text on the accent |

## Link families (viewport, tree glyphs, legend, plots)

| Family | Light | Dark | Mockup key |
|---|---|---|---|
| Lower wishbone `--link-lower` | `#2B6CB0` | `#5B9BE0` | k2B6CB0 |
| Upper wishbone `--link-upper` | `#1F8A70` | `#3DBE9A` | k1F8A70 |
| Tie rod / toe link `--link-tierod` | `#B7791F` | `#E0A84A` | kB7791F |
| Pushrod, rocker, damper `--link-rod` | `#3D4650` | `#C3CAD1` | k3D4650 |
| Roll centre `--roll-centre` | `#C0392B` | `#F06A5A` | kC0392B |

Axis triad: x `--link-lower`, y `--roll-centre`, z `--link-upper` (as in the mockup).

## Visuals (wheels, CAD parts, analyses)

| Token | Light | Dark | Use |
|---|---|---|---|
| `--force-c2` | `#2E1166` | `#E4DEFF` | full compression (ramp end) |
| `--force-c1` | `#54439A` | `#B6A9F2` | half compression |
| `--force-0` | `#6E747B` | `#8E979F` | no force |
| `--force-t1` | `#B35F0E` | `#E8932E` | half tension |
| `--force-t2` | `#7A3500` | `#FFB25E` | full tension (ramp end) |
| `--force-none` | `#4A5057` | `#C3CAD1` | a link with no member force (rocker axis, spindle) |
| `--cad-fixed` | `#B9C1C9` | `#5E666F` | CAD parts on the chassis |
| `--cad-moving` | `#8E99A5` | `#7C8690` | CAD parts on a moving body |
| `--cad-upright` | `#7C8792` | `#8E98A2` | CAD parts on an upright or wheel |
| `--section-cap` | `#6B7682` | `#AEB6BE` | cut faces of the section view |
| `--clr-bad` | `#C62828` | `#FF6B6B` | clearance below the threshold (as `--error`) |
| `--clr-near` | `#B26A00` | `#F2B24C` | clearance within twice the threshold (as `--warning`) |
| `--clr-ok` | `#4E5862` | `#AEB6BE` | clearance dimension otherwise |
| `--measure` | `#1F5FAF` | `#4C8BE0` | measurement lines (as `--accent`) |

- The force ramp is diverging purple (compression) to orange (tension) after ColorBrewer PuOr. Every stop has at
  least 3:1 contrast against both ends of the viewport gradient in its theme (light: 3.0 to 10.0; dark: 3.4 to 7.8),
  and the stops stay apart under simulated protan, deutan and tritan vision (Machado 2009, CIELAB dE: full compression
  to full tension 80 / 87 / 56 light, 69 / 70 / 43 dark; half compression to zero at least 13). The scale is symmetric
  and ends at the largest drawn |force| rounded up to a 1-2-5 step of a tenth of it (3619 N gives 4000 N). The legend says "Compression" and
  "Tension" and the unit N; a hover readout gives the value.
- Clearance: red below the threshold, amber within twice it, a dimension line between the closest points and the
  value beside it. Severity colours only; a dot plus words in the table.
- Wheels: tyre `--tyre` (60 % opacity, so the linkage reads through it), rim `--rim` (metallic). The 2D views use the
  link-family colours, the inboard square and outboard circle glyphs, `--accent` for instant centres and
  `--roll-centre` for the swing-arm lines and the roll centre.
- Segmented controls (load cases, measurement kinds) are adjacent 2 px-radius buttons; the pressed one uses
  `--accent-selected`. No pills.

Plot lines use the family colour of the quantity: camber `--link-lower`, toe `--link-tierod`, roll-centre height
`--roll-centre`, motion ratio `--link-rod`. The plot cursor is a dashed `--accent` line with a square marker and a
boxed value.

## Glyphs

- Inboard (chassis-side) points: squares (`M8 8h8v8h-8z`); outboard and moving points: circles (`r 4`). In 3D:
  cubes and spheres in the family colour.
- Tree: folder for the car and groups, cube (Tabler `box`) for axles and corners.
- Icons: Tabler Icons (MIT, `@tabler/icons` 3.24.0), outline, 1.5 px stroke at 24 px in the ribbon, 1.7 px at
  15-16 px in the title bar and the view toolbar. Ribbon icons are `--icon`, except the active motion (`--accent`)
  and run / play (`--run`).

## Links (hyperlinks)

`a { color: var(--accent) }`, hover `var(--accent-strong)`; no underline in panels ("Open checks").

## Focus

`outline: 2px solid var(--accent); outline-offset: 1px` on `:focus-visible` for buttons, inputs and selects.
