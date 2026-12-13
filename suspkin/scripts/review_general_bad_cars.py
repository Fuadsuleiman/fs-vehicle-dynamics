"""Every bad car of tests/unit/test_diagnostics.py with ALL checks run: which other checks fire besides the intended
one (docs/review_general.md, finding #10). Run from suspkin/:  python scripts/review_general_bad_cars.py"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(HERE, "tests", "unit"), os.path.join(HERE, "tests")]

import test_diagnostics as T  # noqa: E402

from suspkin.diagnostics import diagnose_file  # noqa: E402

for cid, (change, _sev) in sorted(T.BAD_FRONT.items()):
    rep = diagnose_file(T._front(change))
    ids = sorted({(f.id, f.severity) for f in rep.findings})
    print(f"{cid:32s} fired={[s for i, s in ids if i == cid]} others={[x for x in ids if x[0] != cid]}")
