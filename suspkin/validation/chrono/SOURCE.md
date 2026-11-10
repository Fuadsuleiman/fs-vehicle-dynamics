# Project Chrono::Vehicle data and reference curves

## Copied input data (`data/`)

- Repository: https://github.com/projectchrono/chrono
- Commit: 91f13f9321443eea9b127557126b0ab4863027e8 (2026-11-09)
- Files (paths in the repository): `data/vehicle/generic/suspension/{DoubleWishbone,MacPhersonStrut,MultiLink,SemiTrailingArm,SolidAxle}.json`
  and `data/vehicle/generic/vehicle/Vehicle_{DoubleWishbones,MacPhersonStruts,MultiLinks,SemiTrailingArm,SolidAxles}.json`,
  copied unchanged.
- Licence: BSD-3-Clause, "Copyright (c) 2016, Project Chrono Development Team"; full text in `data/LICENSE`.
  Redistribution with the notice is permitted.
- Accessed: 2026-11-09 (downloaded), copied here 2026-11-10.
- Treated as untrusted data: `validation/chrono.py` parses the text (comments and trailing commas stripped by a small
  tokenizer, then `json.loads`); nothing is executed.

## Reference curves (`<Template>_heave.csv`): PENDING

No Chrono reference curve is stored yet. In the build environment (2026-11-10):

- `pip install pychrono` resolves to **pychrono 1.1.0 on PyPI, an unrelated MIT-licensed timing/scheduling library**
  ("A package for managing delays, scheduling tasks, timing functions...", author Sébastien / github.com/striatp,
  a 10 kB pure-Python wheel with `pychrono/{classes,decorators,functions}.py` and no `vehicle` module). Its metadata
  was read from the downloaded wheel without installing it. It is not Project Chrono.
- The real Project Chrono Python bindings are published only on the `projectchrono` conda channel
  (`pychrono 10.0.0`, about 535 MB per build, depending on CUDA 12.8, MKL, OpenMPI, VulkanSceneGraph, Irrlicht).
  The channel index was reachable, but there was no conda/mamba in the environment and fetching conda tooling was
  not permitted, so the bindings could not be installed or run.

To generate the curves (any machine with conda):

```
conda create -n chrono -c projectchrono -c conda-forge pychrono=10.0.0 python=3.12
conda activate chrono
python -I suspkin/scripts/validation_chrono_reference.py <chrono checkout>/data suspkin/validation/chrono
```

then record here: Chrono version and build string, the Chrono data commit (must equal the one above), the date, the
commit of `scripts/validation_chrono_reference.py` used, and the platform. The script is written against the
Chrono 9/10 Python API but has not been run; expect small API adjustments on first use. The tests in
`tests/validation/test_validation_chrono.py::test_suspkin_equals_chrono_reference_curves` then compare suspkin
against the CSVs (camber and toe 1e-3 deg, spindle position 1e-2 mm) and no longer skip.

The SolidAxle template is excluded from the curves: with rigid joints its four links and track bar remove 5 of the
axle's 6 freedoms (rank 5 by an independent screw count), so it cannot follow independent left/right post travel
without compliance, and suspkin's solid axle (heave and roll, 4 locators) rejects that locator set by design.
