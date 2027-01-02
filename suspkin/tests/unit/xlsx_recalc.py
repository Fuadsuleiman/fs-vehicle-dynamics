"""Recalculate an .xlsx with LibreOffice for the workbook tests, so that its formulas' values can be read
(openpyxl writes formulas without values).

``recalc(path)`` recalculates the file in place and returns {status, total_errors, total_formulas}. It runs the xlsx
skill's ``recalc.py`` when one is found (``SUSPKIN_XLSX_RECALC``, else the skill folders of this machine; ``SUSPKIN_XLSX_RECALC=soffice`` forces the
other way), else
LibreOffice directly: a fresh profile with a one-line Basic macro (calculateAll, store) on a copy, whose values are
then read. ``available()`` says whether either can run (the tests skip otherwise).
"""
from __future__ import annotations

import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ERRORS = ("#N/A", "#VALUE!", "#REF!", "#NAME?", "#DIV/0!", "#NUM!", "#NULL!")
_MACRO = """<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE script:module PUBLIC "-//OpenOffice.org//DTD OfficeDocument 1.0//EN" "module.dtd">
<script:module xmlns:script="http://openoffice.org/2000/script" script:name="Module1" script:language="StarBasic">
Sub Recalc()
  ThisComponent.calculateAll()
  ThisComponent.store()
  ThisComponent.close(True)
End Sub
</script:module>"""


def skill_script() -> str | None:
    """The xlsx skill's recalc.py, when this machine has it."""
    env = os.environ.get("SUSPKIN_XLSX_RECALC")
    if env == "soffice":                   # force LibreOffice directly
        return None
    if env and Path(env).is_file():
        return env
    for pat in ("/root/.claude/skills/**/xlsx/scripts/recalc.py", str(Path.home() / ".claude/skills/**/xlsx/scripts/recalc.py")):
        hits = sorted(glob.glob(pat, recursive=True))
        if hits:
            return hits[0]
    return None


def available() -> bool:
    return skill_script() is not None or shutil.which("soffice") is not None


def count_errors(path: str | Path) -> tuple[int, int]:
    """(cells holding an error value, formula cells) of a recalculated workbook."""
    import openpyxl
    vals = openpyxl.load_workbook(path, data_only=True)
    forms = openpyxl.load_workbook(path)
    n_err = n_f = 0
    for ws in forms.worksheets:
        wv = vals[ws.title]
        for row in ws.iter_rows():
            for c in row:
                if isinstance(c.value, str) and c.value.startswith("="):
                    n_f += 1
                    v = wv[c.coordinate].value
                    if isinstance(v, str) and v.strip() in ERRORS:
                        n_err += 1
    return n_err, n_f


def recalc(path: str | Path, timeout: int = 180) -> dict:
    """Recalculate ``path`` in place (see the module docstring)."""
    script = skill_script()
    if script is not None:
        r = subprocess.run([sys.executable, script, str(path), str(timeout)], capture_output=True, text=True,
                           timeout=timeout + 60)
        out = json.loads(r.stdout[r.stdout.index("{"):])
        if "error" in out:
            raise RuntimeError(f"recalc.py: {out['error']}")
        return {"status": out["status"], "total_errors": out["total_errors"], "total_formulas": out["total_formulas"],
                "engine": "recalc.py"}
    with tempfile.TemporaryDirectory(prefix="suspkin_lo_") as tmp:
        prof = Path(tmp) / "profile"
        url = prof.as_uri()
        env = dict(os.environ, SAL_USE_VCLPLUGIN="svp")
        subprocess.run(["soffice", "--headless", "--terminate_after_init", f"-env:UserInstallation={url}"],
                       capture_output=True, timeout=timeout, env=env)
        mdir = prof / "user" / "basic" / "Standard"
        mdir.mkdir(parents=True, exist_ok=True)
        (mdir / "Module1.xba").write_text(_MACRO, encoding="utf-8")
        work = Path(tmp) / Path(path).name
        shutil.copy(path, work)
        subprocess.run(["soffice", "--headless", f"-env:UserInstallation={url}", "--norestore",
                        "macro:///Standard.Module1.Recalc", str(work)], capture_output=True, timeout=timeout, env=env)
        # LibreOffice's copy holds the formulas and their values: it replaces the file
        shutil.copy(work, path)
    n_err, n_f = count_errors(path)
    return {"status": "success" if n_err == 0 else "errors_found", "total_errors": n_err, "total_formulas": n_f,
            "engine": "soffice"}
