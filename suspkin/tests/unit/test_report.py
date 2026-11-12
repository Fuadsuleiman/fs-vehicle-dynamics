"""Design report: the PDF and the workbook build for both example cars, and the workbook's numbers are the engine's
(direct sweeps, the hardpoint files, the checker); the optional compare and simulation sections; a clear message when
the optional packages are missing."""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("reportlab")
openpyxl = pytest.importorskip("openpyxl")

from suspkin.app.report import ReportError, build_report  # noqa: E402
from suspkin.model.hardpoints import load_hardpoints  # noqa: E402
from suspkin.server.session import Session  # noqa: E402
from suspkin.sweeps import sweep  # noqa: E402

DATA = Path(__file__).resolve().parents[2] / "data"


def _open(ex):
    s = Session()
    s.open(example=ex)
    return s


def _sheet(wb, name, start=None):
    ws = wb[name]
    rows = [list(r) for r in ws.iter_rows(values_only=True)]
    if start is not None:
        i = next(i for i, r in enumerate(rows) if r and r[0] == start)
        return rows[i], rows[i + 1:]
    return rows


@pytest.mark.parametrize("ex,project", [("generic_fs_car", "generic_fs_car/project.yaml"), ("ulm019", "ulm019/project.yaml")])
def test_report_builds_and_its_numbers_are_the_engines(tmp_path, ex, project):
    from suspkin.app.project import load_project
    from suspkin.diagnostics.run import diagnose_path
    s = _open(ex)
    r = build_report(s, tmp_path / f"{ex} report")
    pdf, xlsx = Path(r["pdf"]), Path(r["xlsx"])
    assert pdf.name == f"{ex} report.pdf" and pdf.stat().st_size > 20_000 and xlsx.is_file()
    wb = openpyxl.load_workbook(xlsx)
    assert {"Summary", "Hardpoints", "Static", "Bump front", "Bump rear", "Roll", "Checks", "Assumed"} <= set(wb.sheetnames)
    proj = load_project(DATA / "examples" / project)
    # static values = a direct engine sweep at the design pose
    head, rows = _sheet(wb, "Static", "Axle")
    static = {(a, q): v for a, q, v, _ in rows}
    for ax in ("front", "rear"):
        hf = load_hardpoints(proj.corners[ax])
        t = sweep(hf, bump=(-5.0, 5.0, 5.0))
        i0 = int(np.argmin(np.abs(np.asarray(t["bump_mm"]))))
        lab = "Front" if ax == "front" else "Rear"
        for col, name in (("camber_deg", "Camber"), ("toe_deg", "Toe (positive in)"), ("caster_deg", "Caster"),
                          ("krc_z_mm", "Roll-centre height"), ("motion_ratio", "Motion ratio (damper / wheel)")):
            assert static[(lab, name)] == pytest.approx(float(t[col][i0]), abs=1e-6), (ax, col)
    # hardpoints = the files' left-template points (reference frame, plus the axle offset)
    head, rows = _sheet(wb, "Hardpoints", "Axle")
    pts = {(a, k): (x, y, z) for a, k, _, _, x, y, z in rows}
    d = s.describe()
    for ax in ("front", "rear"):
        hf = load_hardpoints(proj.corners[ax])
        left = next(c for c in hf.corners.values() if c.side == "left")
        off = d["axles"][ax]["offset"]
        for k, v in left.points.items():
            got = pts[("Front" if ax == "front" else "Rear", k)]
            assert np.allclose(got, np.asarray(v) + np.asarray(off), atol=1e-6), (ax, k)
    # every checker finding, with its reasons and remedies
    rep = diagnose_path(DATA / "examples" / project, "fs").to_dict()
    head, rows = _sheet(wb, "Checks", "Severity")
    assert len(rows) == len(rep["findings"])
    assert {(r[1], r[2]) for r in rows} == {(f["id"], f["where"].get("corner", "")) for f in rep["findings"]}
    if rows:
        assert all(r[7] and r[8] is not None for r in rows)     # why and remedies are filled
    summary = dict((r[0], r[1]) for r in _sheet(wb, "Summary") if r[0])
    assert summary["Inputs sha256"] == r["data"]["inputs_sha256"] and len(summary["Inputs sha256"]) == 64
    assert summary["Engine"].startswith("suspkin ")
    # the PDF: pages numbered, page 1 renders
    pdfium = pytest.importorskip("pypdfium2")
    doc = pdfium.PdfDocument(str(pdf))
    n = len(doc)
    assert n >= 3
    text = doc[0].get_textpage().get_text_range()
    assert d["name"] in text and f"Page 1 of {n}" in text
    img = doc[0].render(scale=1.0).to_pil()
    assert img.size[0] > 500 and len(np.unique(np.asarray(img.convert("L")))) > 20


def test_report_with_compare_and_simulation_sections(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    from suspkin.server.sim import SimSession
    a = _open("generic_fs_car")
    p = next(c for c in a.files["front"].corners.values() if c.side == "left").points
    a.edit("front", "UBJ", (np.asarray(p["UBJ"]) + [0, 0, 4.0]).tolist())
    b = _open("generic_fs_car")
    sim = SimSession()
    sim.load_setup(example="generic_fs_car/baseline")
    ids = []
    for arb in (0.0, 300.0):
        sim.change({"arb.front.at_bar_Nm_per_deg": arb})
        j = sim.start_run({"kind": "step_steer", "speed": 12.0}, t_max=3.0)["job"]
        o = sim.wait(j, 600)
        assert o["state"] == "done", o
        ids.append(o["result"]["id"] if isinstance(o["result"], dict) else o["result"])
    r = build_report(a, tmp_path / "full", "fs", sim, ids, b)
    wb = openpyxl.load_workbook(r["xlsx"])
    assert {"Compare points", "Compare results", "Compare checks", "Sim setup", "Sim KPIs", "Run deltas"} <= set(wb.sheetnames)
    head, rows = _sheet(wb, "Compare points", "Axle")
    assert [(x[0], x[1]) for x in rows] == [("front", "UBJ")] and rows[0][4] == pytest.approx(4.0)
    data = r["data"]
    assert data["simulation"]["tyre"]["synthetic"] is True
    assert data["simulation"]["deltas"]["setup"][0]["label"] == "Front ARB"
    assert any("Air density" in x["what"] for x in data["assumed"])
    pdfium = pytest.importorskip("pypdfium2")
    doc = pdfium.PdfDocument(r["pdf"])
    text = "".join(doc[i].get_textpage().get_text_range() for i in range(len(doc)))
    assert "Comparison with another design" in text and "Full-vehicle simulation" in text and "Assumed values" in text


def test_missing_report_packages_give_a_clear_message(monkeypatch, tmp_path):
    s = _open("generic_fs_car")
    monkeypatch.setitem(sys.modules, "reportlab", None)
    with pytest.raises(ReportError, match=r"pip install 'suspkin\[report\]'"):
        build_report(s, tmp_path / "x")
