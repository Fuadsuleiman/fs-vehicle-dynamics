"""Write the pictures of the hardpoint workbook (src/suspkin/io/workbook/img/): one PNG per point of every
double-wishbone variant (rack or fixed toe link, each standard spring path), front and side view, and the axes picture
of the Setup sheet. Generic drawings of a made-up corner (suspkin.io.workbook.pictures), never a team's CAD.

    python scripts/make_workbook_pictures.py            # write them
    python scripts/make_workbook_pictures.py --check    # compare the shipped files with a fresh render

``--check`` exits 1 when a picture is missing or extra, when its drawing (img/drawing.json: the hash of its drawing
calls, the same on every platform) changed, or, on Linux where the files are made, when its pixels differ (mean
absolute difference above 0.5 of 255).
"""
from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from suspkin.io.workbook import pictures  # noqa: E402

TOL = 0.5


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="compare the shipped pictures with a fresh render")
    a = ap.parse_args(argv)
    if not a.check:
        paths = pictures.render_all()
        print(f"{len(paths)} pictures written to {pictures.IMG_DIR}")
        return 0
    import json

    from PIL import Image
    with tempfile.TemporaryDirectory() as tmp:
        fresh = {p.name: p for p in pictures.render_all(tmp)}
        shipped = {p.name: p for p in pictures.IMG_DIR.glob("*.png")}
        bad = [f"missing: {n}" for n in sorted(set(fresh) - set(shipped))]
        bad += [f"not drawn any more: {n}" for n in sorted(set(shipped) - set(fresh))]
        # the drawing (geometry, colours, words) on every platform; the pixels where the files are made (Linux):
        # font hinting and antialiasing differ between operating systems
        rec = pictures.IMG_DIR / pictures.DRAWING_FILE
        want = json.loads(rec.read_text(encoding="utf-8")) if rec.is_file() else {}
        for n, h in pictures.drawing_hashes().items():
            if want.get(n) != h:
                bad.append(f"drawing differs: {n}")
        if sys.platform.startswith("linux"):
            for n in sorted(set(fresh) & set(shipped)):
                d = pictures.difference(Image.open(fresh[n]), Image.open(shipped[n]))
                if d > TOL:
                    bad.append(f"differs: {n} (mean difference {d:.2f})")
    for b in bad:
        print(b)
    print(f"{len(fresh)} pictures checked, {len(bad)} problem(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
