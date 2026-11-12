"""Regenerate desktop/docs/screenshots/report-page1.png: page 1 of the generic FS car's design report.

PYTHONPATH=src python scripts/report_page_png.py
"""
import tempfile
from pathlib import Path

import pypdfium2 as pdfium

from suspkin.app.report import build_report
from suspkin.server.session import Session

ROOT = Path(__file__).resolve().parents[1]

if __name__ == "__main__":
    s = Session()
    s.open(example="generic_fs_car")
    with tempfile.TemporaryDirectory() as d:
        r = build_report(s, Path(d) / "generic FS car report")
        page = pdfium.PdfDocument(r["pdf"])[0]
        out = ROOT / "desktop/docs/screenshots/report-page1.png"
        page.render(scale=2.0).to_pil().save(out)
        print(out)
