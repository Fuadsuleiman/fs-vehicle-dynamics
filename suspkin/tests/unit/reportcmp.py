"""Regenerated reports compared across platforms: the text must be identical except that a printed number may
differ by one unit in its last printed digit (round-off differs between Windows and Linux libm/BLAS builds)."""
from __future__ import annotations

import difflib
import re

_NUM = re.compile(r"[-+]?\d+(?:\.(\d+))?(?:[eE][-+]?\d+)?")


def _close(a: str, b: str) -> bool:
    if a == b:
        return True
    try:
        x, y = float(a), float(b)
    except ValueError:
        return False
    m = _NUM.fullmatch(a)
    if m is None or "e" in a.lower():
        return abs(x - y) <= 1e-9 * max(abs(x), abs(y), 1e-300) or (abs(x) < 1e-12 and abs(y) < 1e-12)
    unit = 10.0 ** -(len(m.group(1)) if m.group(1) else 0)
    return abs(x - y) <= 1.01 * unit


def assert_same_report(want: str, got: str) -> None:
    if want == got:
        return
    wl, gl = want.splitlines(), got.splitlines()
    ok = len(wl) == len(gl)
    if ok:
        for a, b in zip(wl, gl):
            if a == b:
                continue
            na, nb = [m.group(0) for m in _NUM.finditer(a)], [m.group(0) for m in _NUM.finditer(b)]
            if _NUM.sub("#", a) != _NUM.sub("#", b) or not all(_close(x, y) for x, y in zip(na, nb)):
                ok = False
                break
    if not ok:
        raise AssertionError("".join(difflib.unified_diff(want.splitlines(True), got.splitlines(True), n=0))[:4000])
