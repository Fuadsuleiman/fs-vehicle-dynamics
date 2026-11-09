# Reference test data (copied from the theory reference)

These files come from the team's Suspension kinematics theory reference working tree, so that the
repository stands alone. They are pure-maths checks and must pass unchanged.

| Here | Origin |
|---|---|
| `testcases/part1.yaml`, `part2.yaml` | the 146 verification cases (s10a, s10b) |
| `testcases/verify_part2.py`, `test_cases.py` | part 2 checker and the combined pytest adapter |
| `readers/tc1/` | part 1 reference re-computations (`cases_*.py`), `verify_part1.py`, `test_part1.py` |
| `readers/s06/` | solver-section reader scripts (`nc_lib.py`, `newton_ref.py`, ...) |
| `readers/blun2/` | Blundell §4.10 reader scripts (positions, velocities, accelerations) |
| `readers/ober2/mms_demo.py` | the manufactured-solution demo of s06 |

The originals live under a folder called `work/`, which the repository `.gitignore` ignores, so it is
renamed `readers/` here. The only edits are path fixes:

- `testcases/test_cases.py`: `TC1` points at `../readers/tc1` instead of `../work/tc1`;
- `readers/blun2/acc.py`, `chk.py`: open their sibling script relative to `__file__`, not by an
  absolute path;
- `readers/blun2/vel.py`: saves its `.npy` to `$SUSPKIN_TMP` (or the system temp dir), not into the
  theory tree.

`test_reader_scripts.py` runs every reader script in a subprocess and checks a few key printed numbers.
The suspkin package's own tests (in `tests/unit/`) load these YAML files with `load_cases()` and
`compare()` from the checkers and pass the solver's output in place of the reference functions.
