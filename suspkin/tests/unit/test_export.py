"""Lap-sim lookup tables and data-logger channel exports."""
import os
import subprocess
import sys

import numpy as np
import pytest

from conftest import BLUNDELL_YAML, ROOT
from suspkin.export import CIRCULARITY_WARNING, export_tables
from suspkin.sweeps import sweep

FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")


def _read(path):
    head, rows = [], []
    for ln in open(path, encoding="utf-8").read().splitlines():
        (head if ln.startswith("#") else rows).append(ln)
    names = rows[0].split(",")
    data = np.array([[float("nan") if v == "NA" else float(v) for v in r.split(",")] for r in rows[1:]])
    return head, {n: data[:, i] for i, n in enumerate(names)}


def test_lapsim_and_logger_tables(tmp_path):
    res = export_tables(FRONT, tmp_path, bump=(-30, 30, 1))
    assert set(res.files) == {"lapsim", "damper", "rocker"} and res.n_failed == 0
    t = sweep(FRONT, bump=(-30, 30, 1), anti=False)
    head, lap = _read(res.files["lapsim"])
    assert any(CIRCULARITY_WARNING in h for h in head)
    units = next(h for h in head if h.startswith("# units:"))
    for col in ("wheel_travel_mm=mm", "camber_deg=deg", "toe_deg=deg", "motion_ratio=-", "roll_centre_height_mm=mm",
                "track_mm=mm"):
        assert col in units
    assert np.allclose(lap["camber_deg"], t["camber_deg"], atol=1e-8)
    assert np.allclose(lap["motion_ratio"], t["motion_ratio"], atol=1e-8)
    assert np.allclose(lap["roll_centre_height_mm"], t["krc_z_mm"], atol=1e-6)
    assert np.allclose(lap["track_mm"], 2 * t["cp_y_mm"], atol=1e-6)
    i0 = int(np.flatnonzero(lap["wheel_travel_mm"] == 0)[0])
    assert lap["roll_centre_height_mm"][i0] == pytest.approx(29.0, abs=0.1)       # phase-1 report value
    # damper pot: x = compression from static; dz/dx at static is 1/MR (the MR inverted)
    head, dmp = _read(res.files["damper"])
    assert any(CIRCULARITY_WARNING in h for h in head) and any(h.startswith("# fit:") for h in head)
    assert dmp["damper_travel_mm"][i0] == pytest.approx(0.0, abs=1e-9)
    assert np.all(np.diff(dmp["damper_travel_mm"]) > 0)                        # MR > 0 over the range
    fit = res.fits["damper"]
    slope = fit.coeffs[1]
    mr0 = float(t["motion_ratio"][i0])
    assert slope == pytest.approx(1.0 / mr0, rel=2e-3)
    assert fit.max_abs < 0.1 and np.max(np.abs(fit(dmp["damper_travel_mm"]) - dmp["wheel_travel_mm"])) <= \
        fit.max_abs + 1e-6       # the CSV keeps 9 significant digits
    # exact table inversion: the table itself is exact; between samples the slope is 1/MR
    dz = np.gradient(dmp["wheel_travel_mm"], dmp["damper_travel_mm"])
    assert np.allclose(dz[5:-5], 1.0 / dmp["motion_ratio"][5:-5], rtol=2e-3)
    head, rk = _read(res.files["rocker"])
    assert any(CIRCULARITY_WARNING in h for h in head)
    assert rk["rocker_angle_deg"][i0] == pytest.approx(0.0, abs=1e-9)
    assert res.fits["rocker"].max_abs < 0.1


def test_degree_and_no_rocker(tmp_path):
    res = export_tables(BLUNDELL_YAML, tmp_path, bump=(-40, 40, 2), deg=5)
    assert "rocker" not in res.files and "damper" in res.files       # Blundell: strut on the upper arm
    assert len(res.fits["damper"].coeffs) == 6


def test_cli_export_tables(tmp_path):
    from suspkin.__main__ import main

    assert main(["export-tables", FRONT, "--out", str(tmp_path), "--bump", "-10", "10", "--step", "2"]) == 0
    assert (tmp_path / "lapsim_FL.csv").exists() and (tmp_path / "logger_damper_FL.csv").exists()


def test_core_works_without_ocp(tmp_path):
    # lives here, not in test_cad.py, which is skipped as a whole when OCP is missing
    """The core package, the clearance checker and the CSV export never import OpenCascade; the STEP calls say
    how to install it."""
    code = (
        "import sys; sys.modules['OCP'] = None\n"
        "import suspkin, suspkin.clearance, suspkin.cad, suspkin.export\n"
        "from suspkin.cad.link import export_points, cad_export\n"
        f"assert export_points({BLUNDELL_YAML!r})\n"
        "assert not suspkin.cad.have_ocp()\n"
        "try:\n"
        f"    cad_export({BLUNDELL_YAML!r}, {str(tmp_path / 'x.step')!r})\n"
        "except ImportError as e:\n"
        "    assert 'suspkin[cad]' in str(e); print('ok')\n")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT, encoding="utf-8")
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip().endswith("ok")
