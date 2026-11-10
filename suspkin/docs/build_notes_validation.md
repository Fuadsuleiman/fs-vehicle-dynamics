# Build notes, validation: public sources as verification and validation cases

Branch `suspkin/validation`, from `origin/suspkin/general` (3cdc623), in a separate worktree while the general branch
is under review. Only new files: `validation/` (adapters and data), `tests/validation/`, `scripts/validation_*.py`,
`reports/validation_public_sources.md` and this note. No core code changed, so a later merge with the reviewer's
edits is clean. Results and the credibility-card entry are in `reports/validation_public_sources.md`.

## Layout

```text
suspkin/validation/              (not part of the installed package; tests put suspkin/ on sys.path)
├── chrono.py                    Chrono JSON reader (comments, trailing commas), template -> suspkin maps, link
│                                lengths and the solid-axle screw rank from the JSON alone, comparison post-processing
├── chrono/data/                 5 generic suspension + 5 vehicle JSONs, BSD-3 LICENSE (copied unchanged)
├── chrono/SOURCE.md             provenance; why the reference CSVs are pending; how to generate them
├── metrics.py                   s11 Route A (comparison of means), Route C (area metric), adequacy rule
├── knapczyk.py                  knuckle pose (o_x, o_y, delta, gamma, phi) from a solved pose; metric tables
├── knapczyk/                    fig3_digitised.csv, fig7_digitised.csv, SOURCE.md
├── race.py                      RACE frame/role inference, corner + ARB documents, KPIs, comparison rules
└── race/race_demo_published_values.yaml   third-party published values, used for comparison only
scripts/validation_chrono_reference.py      PyChrono reference generator (refuses the PyPI impostor; not run)
scripts/validation_knapczyk_digitise.py     Fig. 3 / Fig. 7 digitiser (needs the PDF's figure rasters, Pillow)
scripts/validation_public_sources.py        prints every number of the report
tests/validation/                           test_validation_{chrono,knapczyk,race,opensus_local}.py
```

## Decisions

- **PyChrono.** `pip install pychrono` is an unrelated PyPI package (1.1.0, a timing library; checked from the wheel
  metadata without installing). Project Chrono's bindings are conda-only (`projectchrono` channel, pychrono 10.0.0).
  No conda here and fetching it was not permitted, so the cross-tool curves are pending and their tests skip with
  the reason. The reference script checks the package metadata and `pychrono.vehicle` before doing anything.
- **Chrono maps.** Chrono's suspension frame is already ISO-like, so the conversion is a unit change plus the
  vehicle's Suspension Location. Non-zero static camber/toe angles are rejected rather than converted with an
  unverified sign. Multilink: Chrono's universal-spherical links are one distance each; its spring on the trailing
  link has no suspkin home and is dropped (not needed for camber, toe, spindle position).
- **Solid axle.** Chrono's four links + track bar are 5 constraints (rank 5 by an independent screw count): a
  one-freedom axle with ideal joints. suspkin's solid axle keeps heave and roll and rejects that set; the tests
  document both, and the four links alone are checked as a valid suspkin axle.
- **Knapczyk referent.** The paper prints no rig-result table, so Fig. 3 and Fig. 7 were digitised from the
  embedded rasters (marker detection, symmetric band from the dashes, RANSAC lines for Fig. 7), checked by overlay.
  Fig. 3's o_z is the knuckle-origin height in the car frame (datum 20 mm). The band ±2σ is read as 2 × the
  single-measurement standard deviation of 3 repetitions; the alternative reading is reported.
- **Absolute vs offset-removed.** The validation metric is the absolute one (no adjustment). The offset-removed
  metric is a diagnostic; the offset is shown to be in the referent (the paper's own model curve is offset from
  its own A1 datum by the same order).
- **RACE.** No licence: only numbers, with citation and the required label. Frame and p-number roles inferred from
  geometry and cross-checked with RACE's own internal identities. Every KPI has a rule (`COMPARE`) and a computed
  verdict; definition alignments use RACE's definition once identified and keep suspkin's default beside it.
- **OpenSus.** GPL-3 data are read only from a local folder (`$SUSPKIN_OPENSUS_DIR`); the test skips without it.
  Nothing from OpenSus is in the repository.
- All downloaded files are parsed as text; nothing from them is executed. Scripts that read them run with `-I`.

## Tests

`pytest` from `suspkin/`: **1086 passed, 14 skipped, 0 failed** (about 7 min; the general branch had 1023 passed,
10 skipped, all unchanged). `tests/validation/`: 63 passed and 4 skipped (the 4 Chrono curve comparisons, pending);
the 4 OpenSus tests pass with the local data and skip without it. `tests/validation/` has no `conftest.py` on
purpose: the unit tests do `from conftest import ...`, and a second conftest module would shadow the top-level one;
each validation test module puts `suspkin/` on `sys.path` itself.

## Gaps

1. Chrono reference curves (needs PyChrono from conda); the script has not been run and may need API adjustments.
2. Chrono link-load comparison (joint reactions) and the HMMWV bushing variant: not started.
3. Knapczyk: digitised data (±1 px); rig-frame alignment unknown; no hardpoint uncertainty published, so no
   Route C prediction interval from inputs.
4. RACE: roles inferred; its 12 compliance KPIs need bush rates it does not publish.
5. No validation against measurements of the team's own car (s11 benchmark tier): the next step for Level 2–3.
