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
