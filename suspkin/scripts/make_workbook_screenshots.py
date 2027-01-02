"""Screenshots of the hardpoint workbook for docs/hardpoint_workbook.md (desktop/docs/screenshots/workbook-*.png):
the generic FS car typed into a fresh template (data/examples/generic_fs_car; mm, CAD = ISO 8855), recalculated and
printed by LibreOffice one sheet at a time, the first page of each cropped to its content. Generic data only.

    python scripts/make_workbook_screenshots.py [--out DIR]

Needs LibreOffice (soffice) and Poppler (pdftoppm).
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

MACRO = """<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE script:module PUBLIC "-//OpenOffice.org//DTD OfficeDocument 1.0//EN" "module.dtd">
<script:module xmlns:script="http://openoffice.org/2000/script" script:name="Module1" script:language="StarBasic">
Sub ToPdf()
  ThisComponent.calculateAll()
  Dim args(0) As New com.sun.star.beans.PropertyValue
  args(0).Name = "FilterName"
  args(0).Value = "calc_pdf_Export"
  Dim u As String
  u = ThisComponent.getURL()
  ThisComponent.storeToURL(Left(u, Len(u) - 5) &amp; ".pdf", args())
  ThisComponent.close(True)
End Sub
</script:module>"""
#: (sheet, file name, workbook, rows hidden so that the interesting ones are on the first page)
SHOTS = [("README", "workbook-readme.png", "empty", ""), ("Setup", "workbook-setup.png", "filled", ""),
         ("FL", "workbook-corner.png", "filled", ""), ("Checks", "workbook-checks.png", "filled", ""),
         ("FL", "workbook-corner-wrong.png", "wrong", "top"), ("Checks", "workbook-checks-wrong.png", "wrong", "setup")]


def _pdf(xlsx: Path, sheet: str, tmp: Path, hide: str = "") -> Path:
    """The sheet alone as a PDF; ``hide``: 'top' hides the first point rows (the wrong rows below show), 'setup' the
    Setup checks."""
    import openpyxl
    wb = openpyxl.load_workbook(xlsx)
    for ws in wb.worksheets:
        ws.sheet_state = "visible" if ws.title == sheet else "hidden"
    ws = wb[sheet]
    for r in range(1, ws.max_row + 1):
        if (hide == "top" and ws.cell(r, 2).value in ("LF", "LR", "UF", "UR", "LBJ")) or \
                (hide == "setup" and ws.cell(r, 2).value == "Setup"):
            ws.row_dimensions[r].hidden = True
    wb.active = wb.sheetnames.index(sheet)
    one = tmp / f"{sheet}_{xlsx.stem}.xlsx"
    wb.save(one)
    prof = tmp / "profile"
    env = dict(os.environ, SAL_USE_VCLPLUGIN="svp")
    if not (prof / "user" / "basic" / "Standard" / "Module1.xba").exists():
        subprocess.run(["soffice", "--headless", "--terminate_after_init", f"-env:UserInstallation={prof.as_uri()}"],
                       capture_output=True, timeout=180, env=env)
        (prof / "user" / "basic" / "Standard").mkdir(parents=True, exist_ok=True)
        (prof / "user" / "basic" / "Standard" / "Module1.xba").write_text(MACRO, encoding="utf-8")
    subprocess.run(["soffice", "--headless", f"-env:UserInstallation={prof.as_uri()}", "--norestore",
                    "macro:///Standard.Module1.ToPdf", str(one)], capture_output=True, timeout=300, env=env)
    return one.with_suffix(".pdf")


def _png(pdf: Path, out: Path) -> None:
    from PIL import Image, ImageChops
    base = pdf.with_suffix("")
    subprocess.run(["pdftoppm", "-png", "-r", "110", "-f", "1", "-l", "1", str(pdf), str(base)], check=True)
    page = next(pdf.parent.glob(base.name + "*.png"))
    im = Image.open(page).convert("RGB")
    bg = Image.new("RGB", im.size, (255, 255, 255))
    box = ImageChops.difference(im, bg).getbbox()
    if box:
        im = im.crop((max(0, box[0] - 16), max(0, box[1] - 16), min(im.width, box[2] + 16), min(im.height, box[3] + 16)))
    im.save(out, optimize=True)


def main(argv: list[str] | None = None) -> int:
    from suspkin.io.workbook.fill import fill_workbook, template_from_project
    from suspkin.io.workbook.reader import read_workbook
    from suspkin.io.workbook.template import write_workbook
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "desktop" / "docs" / "screenshots"))
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="suspkin_wb_shots_") as t:
        tmp = Path(t)
        books = {"empty": write_workbook(tmp / "empty.xlsx"),
                 "filled": template_from_project(tmp / "filled.xlsx", ROOT / "data/examples/generic_fs_car/project.yaml")}
        wrong = Path(shutil.copy(books["filled"], tmp / "wrong.xlsx"))
        fl = read_workbook(wrong).sheets["FL"]
        ubj, tro = list(fl["UBJ"].raw), list(fl["TRO"].raw)
        fill_workbook(wrong, wrong, {"FL": {"UBJ": [ubj[0], None, ubj[2]], "TRO": [tro[0], -tro[1], tro[2]],
                                            "TRI": None}})
        books["wrong"] = wrong
        for sheet, name, book, hide in SHOTS:
            _png(_pdf(books[book], sheet, tmp, hide), out / name)
            print(f"wrote {out / name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
