"""Regression tests for the independent app review (desktop server, saving, compare, report, imports).

Each test names the finding it guards. The cars are copies of the bundled generic FS car in a temporary folder."""
from __future__ import annotations

import json
import math
import os
import shutil
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.server.session import Session, SessionError, _left

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"
TOKEN = "audit-token"


def generic_copy(folder: Path, thresholds: dict | None = None, name: str = "project.yaml") -> Path:
    """The generic car copied to ``folder`` (project, front, rear), optionally with a ``check_thresholds`` file."""
    folder.mkdir(parents=True, exist_ok=True)
    for f in ("front.yaml", "rear.yaml"):
        shutil.copy(GENERIC / f, folder / f)
    doc = yaml.safe_load((GENERIC / "project.yaml").read_text(encoding="utf-8"))
    if thresholds is not None:
        (folder / "limits").mkdir(exist_ok=True)
        (folder / "limits" / "th.yaml").write_text(yaml.safe_dump(thresholds), encoding="utf-8")
        doc["check_thresholds"] = "limits/th.yaml"
    p = folder / name
    p.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return p


def nudge(s: Session, axle: str = "front", key: str = "TRO", dx: float = 0.5) -> None:
    v = [float(x) for x in _left(s.files[axle]).points[key]]
    v[0] += dx
    s.edit(axle, key, v)


# ------------------------------------------------------------------ 1. check_thresholds after an edit
STRICT = {"short_link_warning_mm": 1000.0}          # every link is "short": one warning per link and corner


def test_checker_keeps_the_project_thresholds_after_an_edit(tmp_path):
    s = Session()
    s.open(str(generic_copy(tmp_path / "car", STRICT)))
    plain = Session()
    plain.open(str(generic_copy(tmp_path / "plain")))
    before = s.check("fs")["counts"]
    assert before["warning"] > plain.check("fs")["counts"]["warning"]       # the limits file is read
    nudge(s)
    after = s.check("fs")["counts"]
    assert after["warning"] >= before["warning"] - 2 and after["warning"] > 0
    assert s.thresholds_path() == (tmp_path / "car" / "limits" / "th.yaml")


def test_compare_and_report_use_the_project_thresholds(tmp_path):
    from suspkin.app.compare import compare
    a, b = Session(), Session()
    a.open(str(generic_copy(tmp_path / "a", STRICT)))
    b.open(str(generic_copy(tmp_path / "b", STRICT)))
    nudge(a)
    nudge(b, dx=-0.5)
    out = compare(a, b, "fs", True)
    assert out["checks"]["counts"]["a"]["warning"] > 0 and out["checks"]["counts"]["b"]["warning"] > 0


# ------------------------------------------------------------------ 2. Save as rebases check_thresholds
def test_save_as_rebases_check_thresholds(tmp_path):
    from suspkin.app.saving import save_kinematics
    s = Session()
    s.open(str(generic_copy(tmp_path / "car", STRICT)))
    want = s.check("fs")["counts"]
    out = tmp_path / "elsewhere" / "deeper" / "copy.yaml"
    out.parent.mkdir(parents=True)
    save_kinematics(s, str(out))
    doc = yaml.safe_load(out.read_text(encoding="utf-8"))
    assert (out.parent / doc["check_thresholds"]).resolve() == (tmp_path / "car" / "limits" / "th.yaml").resolve()
    assert s.check("fs")["counts"] == want                     # the session now works on the copy


def test_validate_project_reports_a_missing_thresholds_file(tmp_path):
    from suspkin.app.project import ProjectError, load_project
    p = generic_copy(tmp_path / "car", STRICT)
    (tmp_path / "car" / "limits" / "th.yaml").unlink()
    with pytest.raises(ProjectError, match="check_thresholds"):
        load_project(p)


# ------------------------------------------------------------------ 12. Save as rebases wheel.tyre_file
def test_save_as_rebases_relative_tyre_files(tmp_path):
    from suspkin.app.saving import save_kinematics
    p = generic_copy(tmp_path / "car")
    f = tmp_path / "car" / "front.yaml"
    text = f.read_text(encoding="utf-8")
    assert "wheel: {loaded_radius: 230.0, rim_preset: fs_13in}" in text
    f.write_text(text.replace("wheel: {loaded_radius: 230.0, rim_preset: fs_13in}",
                              "wheel: {loaded_radius: 230.0, rim_preset: fs_13in, tyre_file: tyres/front.dat}"),
                 encoding="utf-8")
    r = tmp_path / "car" / "rear.yaml"
    rt = r.read_text(encoding="utf-8")
    line = next(ln for ln in rt.splitlines() if ln.startswith("  wheel: {"))
    r.write_text(rt.replace(line, "  wheel:\n    loaded_radius: 230.0\n    rim_preset: fs_13in\n"
                                  "    tyre_file: 'my tyres/rear.dat'   # block style, quoted"), encoding="utf-8")
    s = Session()
    s.open(str(p))
    out = tmp_path / "other" / "copy.yaml"
    save_kinematics(s, str(out))
    for ax, want in (("front", tmp_path / "car" / "tyres" / "front.dat"),
                     ("rear", tmp_path / "car" / "my tyres" / "rear.dat")):
        saved = out.with_name(f"copy_{ax}.yaml")
        refs = [c["wheel"].get("tyre_file") for c in yaml.safe_load(saved.read_text(encoding="utf-8"))["corners"]
                if isinstance(c.get("wheel"), dict) and c["wheel"].get("tyre_file")]
        assert refs and all((saved.parent / t).resolve() == want.resolve() for t in refs), (ax, refs)
    assert "# the car's rim" in out.with_name("copy_front.yaml").read_text(encoding="utf-8")    # comments kept
    assert "# block style, quoted" in out.with_name("copy_rear.yaml").read_text(encoding="utf-8")
