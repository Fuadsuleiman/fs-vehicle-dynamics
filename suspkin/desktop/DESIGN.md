# suspkin desktop: design reference

The layout comes from the approved mockups (Main, Picking, Checker, light and dark); the colours, corners and
motion were refreshed in 0.4.0 ("Shape, depth and motion" below). This file names the tokens; `ui/src/styles.css` defines exactly these variables, and the 3D viewport and plots read
the same variables at runtime, so a theme switch recolours everything.

## Principles

- A calm instrument: cool, quiet surfaces so that colour is free to mean something. Panels are rounded sheets on a
  tinted workspace with 6 px gutters; the title bar and tab strip are white; the ribbon is a pale band with labelled
  groups.
- One accent, ultramarine (`--accent`), for what is selected, focused or primary. Link families, severities and the
  force ramp keep their own colours and are never used for chrome.
- Corners say what a thing is: 6 px for what you press or type in, 8 px for what holds other things, 10 px for what
  floats above the page. Only floating things (menus, dialogs, tips, legends) cast a shadow.
- Every control answers the pointer the same way: colour within 110 ms, a small press on click, an accent ring on
  keyboard focus. What the user opens arrives with a short fade; nothing moves on its own. `prefers-reduced-motion`
  turns all of it off.
- Sentence case everywhere ("Run checks", "Corner at design pose"). No all-caps labels, no letter-spacing, no
  middle-dot separators, no coloured left stripes, no pill tabs, no decorative monospace (numbers use tabular
  figures of the text font).
- The dark theme is mid-grey (panels `#272B31`, workspace `#1C1F24`), never near-black with neon.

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
| Panel header and panel tabs | 28 px, padding 0 10 px, weight 600; the selected tab has a 2 px accent line on top |
| Tree row | 22 px; indent 12 px per level; 12 px chevron, 16 px glyph |
| Grid row (properties) | padding 3 x 8 px; label column 110 px |
| Bottom results panel | 214 px |
| Side panels | Model 268 px, Properties 300 px, Areas 240 px |
| Status bar | 22 px, items separated by 1 px rules |
| Radius | 6 px on inputs, buttons and rows; 8 px on panels; 10 px on menus, dialogs and cards (`polish.css`) |
| Gutters | 6 px between panels and around the workspace |

## Shape, depth and motion

`ui/src/polish.css` is loaded after every other stylesheet. `styles.css` and the tab stylesheets give the structure;
`polish.css` gives every control its corners, its answer to the pointer and its focus ring, so a new component gets
them by using the existing classes (`.btn`, `.btn.primary`, `.btn.link`, `.field`, `.iconbtn`, `.rb`, `.panel`,
`.ptabs`, `.findings`, `.dialog`, `.empty`).

| Token | Value | Use |
|---|---|---|
| `--r-ctl` | 6 px | buttons, fields, tree and list rows |
| `--r-card` | 8 px | panels |
| `--r-float` | 10 px | menus, dialogs, toasts, start-screen cards |
| `--dur-1` | 110 ms | colour answering the pointer |
| `--dur-2` | 180 ms | something opening, a press settling |
| `--ease` | `cubic-bezier(0.2, 0.7, 0.2, 1)` | every transition |
| `--elev-float` | two soft layers | the only shadow: things above the page |
| `--ring` | 3 px of `--accent-wash` | focus of a field |

- Buttons: every button tints on hover (`--accent-hover`) and deepens while pressed (`--accent-selected`); nothing
  moves or changes size under the pointer, so a click cannot slide off its button. `.btn.primary` is the one
  accent-filled button of
  a dialog or form.
- Sliders: a 4 px track and a 14 px ringed thumb that grows under the pointer and fills while dragged.
- Scrollbars: 11 px, a rounded thumb, no track.
- Tabs: text tabs with an accent line on top of the selected one. Never pills.
- Arrival: a panel the user switches to fades in over `--dur-2`; menus and dialogs also rise 6 px.
- Empty screens: a screen that has nothing to show yet says what it works out and carries the button that does it
  (`.invite`: an icon on an accent tint, a heading, one line, the button). Lap time and Checks use it. A one-line
  `.empty` is for a panel that waits on a selection, not on work.
- Find anything (`components/Palette.tsx`, Ctrl+K): a floating field under the ribbon and a list that filters as it
  is typed in. One row per place or command: icon, name, its key if it has one, its group on the right in
  `--text-3`. The selected row is filled with `--accent-selected`. Keys are shown as `kbd` chips (4 px corners).
  A new panel or command gets a row there, with the words a user would type for what it holds.
- Over a 3D view: cards on `--surface-overlay` with `--r-card` corners and the float shadow, never touching the
  edge (8 px). They do not take the pointer. They are sized by the view, not the window (`container-type: size` on
  the view): a narrow view keeps the numbers and drops their key, a short one drops the second card.

### Forces drawn on the car (Simulation replay)

| What | Drawn as | Colour |
|---|---|---|
| Load on a wheel | a standing arrow beside the tyre, outboard | `--text-2` |
| Force a tyre makes | an arrow on the ground from the contact patch | `--ok`, to `--warning` from 75 % of the grip, to `--error` at 100 % |
| Grip at that load | a ring on the ground around the contact patch | `--text-3` |

The same three colours mean the same in the card's bars. Forces are drawn over the car (no depth test): an arrow a
wheel hides cannot be read. Their length is in metres per kN and grows with the camera's distance, so a force keeps
its size on the screen; the card always quotes the scale in use. Colour is never the only carrier: the card gives
the percentage next to every bar.

### Full-screen sheets (STEP import, New car step by step, Trace a track)

A job with steps that needs the whole window uses the `.stepwiz` sheet: a head row with the title, what is open and
Close; panels side by side under it. The steps and their fields are on the left in cards (`--r-card`, the card of
the step in hand on `--accent-selected`); what is being worked on (the 3D view, the sheet's row with its drawing,
the picture) fills the right. One primary button at a time. Guided entry (`guided.css`) and the track tracer
(`trace.css`) add no colours of their own: links and points in drawings use the link family tokens.

A setup value that cannot follow a slider (it re-solves the suspension) is a typed field without a slider, under a
small head that says so (`lab-typed-head`); it never looks like a slider that is slow.

## Colour tokens

Light and dark values are from the mockups' `--kXXXXXX` map (the name was the light hex).

| Token | Light | Dark | Mockup key | Use |
|---|---|---|---|---|
| `--bg-app` | `#E7EBF1` | `#1C1F24` | kE9EBEE | workspace behind panels |
| `--surface` | `#FFFFFF` | `#272B31` | kFFFFFF | panels, title bar, tab strip, inputs |
| `--surface-overlay` | `#FFFFFFE6` | `#272B31E6` | kFFFFFFE6 | legend over the viewport |
| `--ribbon` | `#F7F9FC` | `#2A2F36` | kF6F7F8 | ribbon, motion bar, search field |
| `--panel-header` | `#F2F5F9` | `#30353D` | kEEF0F2 | panel and tab headers |
| `--section` | `#F5F7FA` | `#2D3239` | kF3F5F7 | group rows inside grids |
| `--border` | `#D3D9E1` | `#424953` | kC9CED4 | panel and input borders |
| `--border-titlebar` | `#DCE1E8` | `#3B424B` | kD3D8DD | title bar rule |
| `--border-group` | `#DFE4EA` | `#3B424B` | kD7DBE0 | ribbon group dividers, inactive tabs |
| `--border-subtle` | `#E7EBF0` | `#373D46` | kE3E6E9 | rules inside panels, plot grid |
| `--border-faint` | `#F0F3F6` | `#31363E` | kEEF0F2 | grid cell rules |
| `--border-strong` | `#B3BCC8` | `#5A6470` | kAEB6BE | small buttons |
| `--border-menu` | `#98A2AE` | `#7F8891` | k8C959E | menus, tooltips |
| `--text` | `#151B23` | `#E6E9ED` | k1C2126 | body text |
| `--text-2` | `#2D3540` | `#C9CFD7` | k33393F | title, secondary text, icons |
| `--text-3` | `#4A5563` | `#ABB4BF` | k4E5862 | units, inactive tabs |
| `--text-muted` | `#596473` | `#A0AAB6` | k5A646E | captions, meta columns |
| `--text-disabled` | `#9AA5B1` | `#6B7581` | k9AA3AC | disabled icons |
| `--icon` | `#27313D` | `#D4DAE1` | k24303C | ribbon icons |
| `--accent` | `#2B59D9` | `#5B84F0` | k1F5FAF | File tab, focus, slider, plot cursor |
| `--accent-strong` | `#1E42A8` | `#A6BDFA` | k174A8A | link hover, selected label |
| `--accent-hover` | `#E8EEFC` | `#2F3A56` | kDCE6F2 | ribbon hover, pressed ribbon button |
| `--accent-hover-border` | `#B4C5F3` | `#4B62A0` | k9DB8DA | pressed ribbon button border |
| `--accent-selected` | `#D8E2FB` | `#2F406D` | kCFE0F5 | selected tree / table row, view-cube face |
| `--accent-selected-border` | `#9CB2EE` | `#5C79C6` | k8EB2E0 | selected row outline |
| `--accent-wash` | `#2B59D933` | `#5B84F055` | k1F5FAF33 | selection halo |
| `--text-selection` | `#C6D4F8` | `#3B4F88` | kB9D1EE | `::selection` |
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
| `--point-fill` | `#FFFFFF` | `#272B31` | kFFFFFF | point glyph fill |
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
| `--measure` | `#2B59D9` | `#5B84F0` | measurement lines (as `--accent`) |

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
