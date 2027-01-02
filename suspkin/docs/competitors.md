# What other suspension and lap-time tools do, and where suspkin stands

A survey made in December 2026 from the tools' own pages and repositories (links at the end), to decide what
suspkin 0.4.0 should add. It lists features, not quality: a row says a tool advertises or documents the feature,
not that it was run and compared here. Prices and feature lists change; check the linked pages.

## The tools

| Tool | Kind | What stands out |
|---|---|---|
| OptimumKinematics (OptimumG) | commercial, desktop | the reference kinematics tool of many teams: motions (heave, roll, pitch, steer), many channels, add-on Forces and Optimization modules sold separately |
| Sunfish Labs Vehicle Dynamics Workbench | commercial, browser | a "what moves this" search for hardpoint moves with their side effects, ARB rates for a balance target, link loads with buckling and yield safety factors, a rules checklist, STEP, IGES and Excel in and out |
| Applied Racing Dynamics | commercial, browser | live heave, roll and steer sliders with roll centre and instant centre overlays, ARB and heave spring channels, a yaw moment diagram with longitudinal acceleration, a quasi-steady lap simulation with a track heat map and a parameter impact study |
| RACE Software | commercial | a virtual kinematics and compliance rig: vertical, roll, steer, lateral, braking and traction tests with a report of the usual figures |
| SusProg3D | commercial, desktop | long-standing geometry program covering many suspension types |
| Dynatune-XL | commercial, Excel | spreadsheet modules for ride, handling and K&C figures |
| Adams Car, Altair MotionSolve, Simscape Multibody | commercial, general multibody | full flexible multibody models, the industry tools; heavy to set up for a student team |
| LABSUS | open source | force overlays, a third (heave) element, hollow bar sizing, a hardpoint optimiser, quasi-static load transfer and steer sweeps, a four-post rig, straight-line and brake-bias sweeps, a transient model, K&C data overlay |
| KinematiK | open source | inverse synthesis of hardpoints from targets, with a blind-test validation |
| bellcrank.io | commercial, browser | a newer browser tool: joint reactions and member loads drawn in the 3D view, shared links to a design |
| Vehicle Physics Pro | commercial, simulation kit for Unity | real-time vehicle simulation; its 2026 posts animate a new wheel dynamics model as plots of the tyre force, coloured by its size |
| VSusp, Racing Aspirations | free, browser | two-dimensional front-view geometry for learning |
| OptimumLap (OptimumG) | free | point-mass quasi-steady lap time with batch runs |
| TUM laptime-simulation | open source | quasi-steady lap time on a racing line with a sensitivity analysis |

## Feature by feature

"0.4.0" marks what this release added. "Before" was already in suspkin.

| Feature | Seen in | suspkin |
|---|---|---|
| Exact 3D kinematics of double wishbone, pushrod, pullrod; heave, roll, steer; all the usual channels | all kinematics tools | Before. Also MacPherson, multilink, trailing and semi-trailing arm, twist beam, solid axle, De Dion (docs/TOPOLOGIES.md) |
| Live sliders with roll centre and instant centre overlays | Applied Racing Dynamics, OptimumKinematics | Before (Kinematics tab: bump, roll, steer, play) |
| One table of the car's headline numbers, copy and export | several, as reports | **0.4.0**: Car numbers, with search, copy and CSV (docs/numbers.md) |
| Steering lock: inner and outer angles, Ackermann, turning radius, over-centre margin | channels in most tools; rarely one table | **0.4.0**: Steering tab |
| Solve a hardpoint from an Ackermann target | optimisers in OptimumKinematics, LABSUS, KinematiK | **0.4.0**: Ackermann from a target, with four choices of what to hold, the bump steer kept, the answer in your CAD coordinates |
| "What moves this": the hardpoint moves for a wanted change, with side effects | Sunfish Labs | **0.4.0**: What moves this. Every move is re-solved on the moved geometry, so the side effects are the nonlinear ones |
| Hardpoint optimiser for several targets | OptimumKinematics (module), LABSUS, KinematiK | Before (`python -m suspkin design`, docs/design_format.md); command line only |
| Roll gradient, load transfer distribution, ride frequencies | Sunfish Labs, LABSUS, Dynatune-XL | Before in the vehicle branch; **0.4.0** puts them in Car numbers and the Setup lab |
| ARB rates for a roll gradient and balance target | Sunfish Labs | **0.4.0**: Bars for a target, solved on the full nonlinear model |
| Two setups side by side, changed live | (not found as such) | **0.4.0**: Setup lab, front and rear ARB, springs, mass, CG, grip, aero, brake bias |
| Understeer gradient and handling diagram | LABSUS, Dynatune-XL | **0.4.0**: Setup lab |
| Yaw moment diagram, also under braking and power | Applied Racing Dynamics | **0.4.0**: Setup lab, with the loads and cambers of the full model and the held braking or driving force in each tyre's friction ellipse |
| ARB geometry, bar twist and torque | Applied Racing Dynamics, LABSUS | Before (`suspkin.arb`: U-bar, T-bar, blade); the Setup lab shows twist and torque |
| Link loads from tyre forces | OptimumKinematics (module), Sunfish Labs, LABSUS | Before (Forces tab, load cases, loads CSV) |
| Buckling and yield safety factors of the links | Sunfish Labs | **0.4.0**: Forces tab, Safety factors: every link over the four load cases, Euler or Johnson buckling, tube and material per link (docs/strength.md) |
| Third (heave) spring | Applied Racing Dynamics, LABSUS | **0.4.0**: a heave spring per axle in the vehicle model, the Setup lab and the Simulation (a rate at the wheel; no geometry or damper of its own) |
| Hollow bar sizing from a rate | LABSUS | **0.4.0**: Setup lab, Size a bar: solid and hollow sections for the lab's bar rate, mass and safety factor in shear |
| Virtual K&C rig with compliance | RACE Software, Adams Car | Before (`suspkin.compliance`: bushing, rod-end and bracket stiffness, compliance steer and camber); no single K&C report page |
| Rules checks | Sunfish Labs | Before (Checks tab, FS Rules 2026 numbers, ground clearance) |
| Tolerance stack-up | (not found) | Before (`suspkin.tolerance`) |
| STEP import, Excel workbook import | Sunfish Labs, OptimumKinematics (Excel) | Before (STEP wizard, hardpoint workbook) |
| Transient full-vehicle simulation with a tyre model | Adams Car, MotionSolve, Simscape, LABSUS | Before (Simulation tab: 14 degrees of freedom, MF 5.2 and 6.1, driver, powertrain, four-post rig) |
| Quasi-steady lap time | OptimumLap, Applied Racing Dynamics, TUM | Before; **0.4.0**: the envelope measured in combined braking and cornering instead of an assumed ellipse, all four events at once |
| Points for the events | student theses, team spreadsheets | **0.4.0**: FS Rules 2027 D 9.1.1 |
| Parameter impact on lap time | Applied Racing Dynamics, TUM | **0.4.0**: seconds and points per step of twelve parameters |
| Track map coloured by speed | Applied Racing Dynamics | **0.4.0** |
| Forces on each wheel as arrows while the car moves | Altair MotionView and HyperView (arrows for the vertical, lateral and longitudinal force at each tyre's contact patch, one colour, a scale in force per length, an offset so the wheel does not hide them); bellcrank.io (static loads and joint reactions drawn in 3D) | **0.4.0**: Simulation replay: on every wheel a load arrow, a tyre force arrow coloured by the grip it uses and the grip ellipse it lives in, drawn over the car and scaled with the zoom, with the numbers, a g-g trace and a camera from above (docs/dynamics.md) |
| Find a panel or a number by typing | general desktop software (command palettes) | **0.4.0**: Find anything, Ctrl+K: "roll stiffness", "ackermann" or "buckling" opens the panel that holds it |

## What suspkin still does not do

Stated plainly so nobody plans around a feature that is not there:

- the strength checks cover the tubes only: no rod ends, inserts, welds, brackets, bending or fatigue;
- the heave spring is a rate at the wheel: it has no hardpoints, rocker geometry or damper of its own;
- the bar sizing is the torsion section: the arms' bending and the bearings are not in it;
- the yaw moment diagram leaves out the tyres' aligning moments, static toe and Ackermann;
- the lap-time tab is quasi-steady: tyre temperature and wear over an endurance are not modelled there;
- the hardpoint optimiser has no page in the desktop app;
- no flexible bodies: compliance is by lumped stiffness, not finite elements.

## Sources

Read in December 2026.

- Sunfish Labs: https://sunfish-labs.com/vehicle-dynamics/fsae-suspension-software and
  https://sunfish-labs.com/solver/vs/optimumkinematics
- Applied Racing Dynamics, March 2026 update: https://www.appliedracingdynamics.com/blog/march-2026-update-30/29
- OptimumKinematics: https://optimumg.com/product/optimumkinematics/ ; OptimumLap: https://optimumg.com/product/optimumlap/
- RACE Software: https://race.software
- SusProg3D: https://www.susprog.com
- Dynatune-XL: https://www.dynatune-xl.com/whats-new.html
- LABSUS: https://github.com/ZZzyy714227/Labsus
- KinematiK: https://github.com/frederikexd/kinematik
- TUM laptime-simulation: https://github.com/TUMFTM/laptime-simulation
- Altair MotionView, Force Graphics tab (arrows for the vertical, lateral and longitudinal tyre force at each contact
  patch, with a scale in force per length and an offset so the wheel does not hide them):
  https://help.altair.com/2021/hwdesktop/mv/topics/motionview/autotire_force_graphics_tab_r.htm
- bellcrank.io (static loads and joint reactions drawn in 3D): https://bellcrank.io and https://bellcrank.io/feature/forces
- Vehicle Physics Pro, posts on its wheel dynamics model (read as search excerpts, not the full posts):
  https://instagram.com/reel/DZ4-K_8tWyw and https://x.com/VehiclePhysics/status/2058903310485073942
- A search of Instagram and X for suspension and lap-time tools found little beyond these: team accounts, student
  projects and the tools' own profiles (Applied Racing Dynamics, RACE Software). What they show of their products is
  on their own sites, listed above.
- Quasi-steady-state lap simulation with g-g-g-v diagrams: https://arxiv.org/abs/2504.10225
- Formula Student Rules 2026 v1.1: https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS-Rules_2026_v1.1.pdf
- Formula Student Rules 2027 v1.0: https://www.formulastudent.de/fileadmin/user_upload/all/2027/rules/FS_Rules_2027_v1.0.pdf
