"""The general-purpose layer through the app and the CLI: run_diagnostics and run_axle (JSON round trip, every output
registered), every run kind exercised by a test, the CLI check / template / convert / library / axle / topologies
commands and the new-vehicle wizard; the frame converter against hand-computed rotations."""
from __future__ import annotations

import json
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.__main__ import main
from suspkin.app import (RESULT_KINDS, RUNNERS, AxleRequest, DiagnosticsRequest, RunResult, load_project,
                         new_project, run_axle, run_diagnostics, unregistered)
from suspkin.io.convert import ConvertError, convert_file, from_iso, read_points, to_iso

CAR = os.path.join(ROOT, "data", "examples", "generic_fs_car")
EX = os.path.join(ROOT, "data", "examples")


@pytest.fixture(scope="module")
def proj(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("gen")
    return new_project(tmp / "car", "generic", os.path.join(CAR, "front.yaml"), os.path.join(CAR, "rear.yaml"),
                       {"axles": {"twist": os.path.join(EX, "twist_beam.yaml"),
                                  "panhard": os.path.join(EX, "solid_axle_dixon_panhard.yaml")}},
                       vehicle={"category": "fs"})


@pytest.fixture(scope="module")
def results(proj):
    return {"diagnostics": run_diagnostics(proj, DiagnosticsRequest()),
            "axle": run_axle(proj, AxleRequest("panhard", (-20.0, 20.0, 20.0), (-2.0, 2.0, 2.0)))}


@pytest.mark.parametrize("kind", ["diagnostics", "axle"])
def test_new_run_kinds_round_trip_and_register_every_output(kind, results):
    r = results[kind]
    assert type(r) is RESULT_KINDS[kind] and r.overall_status == "OK", r.message
    back = RunResult.from_json(json.dumps(r.to_dict(), allow_nan=False))
    assert back.equals(r)
    assert not unregistered(r.outputs), unregistered(r.outputs)


def test_every_run_kind_is_exercised_by_a_test():
    """Bites when a run kind is added without a test that runs it (test_app.REQUESTS, test_arb_compliance_app, here)."""
    import test_app
    covered = set(test_app.REQUESTS) | {"arb", "compliance", "diagnostics", "axle"}
    assert set(RUNNERS) == covered and set(RESULT_KINDS) == covered


def test_run_diagnostics_layout_and_the_axle_findings(results, proj):
    r = results["diagnostics"]
    n = len(r.labels["finding"])
    assert r.outputs["diagnostics.measured"].shape == (n,) and r.dims["diagnostics.severity"] == ["finding"]
    assert len(r.meta["findings"]) == n and all("why" in f and "remedies" in f for f in r.meta["findings"])
    # the clean car itself has no finding: everything reported comes from the two axle-topology files
    assert all(lbl.startswith("axle.") for lbl in r.labels["finding"]) and float(r.outputs["diagnostics.n_checks"]) > 40
    car_only = run_diagnostics(proj, DiagnosticsRequest(axles=False, corners=False))
    assert float(car_only.outputs["diagnostics.n_warning"]) == 0 and car_only.meta["worst"] == "ok"
    bad = run_diagnostics(proj, DiagnosticsRequest(preset="rally"))
    assert bad.overall_status == "INPUT_ERROR" and "rally" in bad.message


def test_project_axles_section_round_trips(proj, tmp_path):
    p = load_project(proj.path)
    assert set(p.axles) == {"twist", "panhard"} and p.to_document()["axles"]
    r = run_axle(p, AxleRequest("nope"))
    assert r.overall_status == "INPUT_ERROR" and "axles" in r.message


# ------------------------------------------------------------------------------------------------ CLI

def test_cli_check_exit_codes_and_reports(tmp_path, capsys):
    assert main(["check", os.path.join(CAR, "project.yaml"), "--markdown", str(tmp_path / "r.md"),
                 "--json", str(tmp_path / "r.json")]) == 0
    out = capsys.readouterr().out
    assert "0 critical" in out and (tmp_path / "r.md").read_text(encoding="utf-8").startswith("# Setup check")
    assert json.loads((tmp_path / "r.json").read_text(encoding="utf-8"))["worst"] == "ok"
    bad = yaml.safe_load(open(os.path.join(CAR, "front.yaml"), encoding="utf-8"))
    bad["corners"][0]["points"]["TRI"][2] = 145.0
    (tmp_path / "bad.yaml").write_text(yaml.safe_dump(bad), encoding="utf-8")
    assert main(["check", str(tmp_path / "bad.yaml"), "--only", "steering.bump_steer"]) == 2
    assert "steering.bump_steer" in capsys.readouterr().out
    (tmp_path / "broken.yaml").write_text("schema: suspkin.hardpoints/1\ncorners: 3\n", encoding="utf-8")
    assert main(["check", str(tmp_path / "broken.yaml")]) == 1
    assert main(["check", os.path.join(EX, "solid_axle_dixon_panhard.yaml"), "--preset", "road"]) == 0
    assert main(["check", os.path.join(CAR, "front.yaml"), "--thresholds", str(tmp_path / "missing.yaml")]) == 1


def test_cli_wizard_writes_a_working_vehicle(tmp_path, monkeypatch, capsys):
    """project new --wizard: answers for a MacPherson front and a multilink rear in metres with a CAD frame of +Z
    forward / +Y up, as a spreadsheet: the templates load, the project validates and the checker runs on it."""
    answers = iter(["my car", "road", "m", "+Z", "+Y", "0 0 0", "macpherson", "multilink", "2600", "xlsx"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    assert main(["project", "new", str(tmp_path / "car"), "--wizard"]) == 0
    p = load_project(tmp_path / "car" / "project.yaml")
    assert p.name == "my car" and p.vehicle["category"] == "road"
    assert (tmp_path / "car" / "front.xlsx").is_file() and (tmp_path / "car" / "rear.xlsx").is_file()
    f = yaml.safe_load((tmp_path / "car" / "front.yaml").read_text(encoding="utf-8"))
    assert f["conventions"]["cad_axes"] == {"forward": "+Z", "up": "+Y"} and f["conventions"]["units"] == "m"
    assert f["corners"][0]["topology"]["suspension"] == "macpherson"
    from suspkin.diagnostics import diagnose_path
    rep = diagnose_path(tmp_path / "car" / "project.yaml")
    assert rep.evaluated and not any(fd.id == "input.load" for fd in rep.findings)
    assert main(["project", "new", str(tmp_path / "car2"), "--wizard", "--defaults"]) == 0
    assert main(["project", "new", str(tmp_path / "car3")]) == 1          # neither --wizard nor --front/--rear


def test_cli_template_import_convert_library_axle_topologies(tmp_path, capsys):
    x = tmp_path / "ml.xlsx"
    assert main(["template", "multilink", "--out", str(x), "--units", "in", "--forward=-X", "--up", "+Z"]) == 0
    assert main(["template", "import", str(x), "--out", str(tmp_path / "ml.yaml")]) == 0
    from suspkin import sweep
    assert sweep(str(tmp_path / "ml.yaml"), bump=(-10, 10, 10)).ok
    assert main(["template", "solid_axle", "--out", str(tmp_path / "ax.yaml")]) == 0
    assert main(["axle", str(tmp_path / "ax.yaml"), "--roll", "-2", "2", "2", "--out", str(tmp_path / "a.csv")]) == 0
    (tmp_path / "p.csv").write_text("name,x,y,z\nA,10,20,30\n", encoding="utf-8")
    assert main(["convert", str(tmp_path / "p.csv"), "--forward", "+Z", "--up", "+Y", "--units", "m",
                 "--out", str(tmp_path / "q.yaml")]) == 0
    assert yaml.safe_load((tmp_path / "q.yaml").read_text(encoding="utf-8"))["A"] == [30000.0, 10000.0, 20000.0]
    assert main(["library", "show", "rims", "fs_10in"]) == 0 and "generic envelope" in capsys.readouterr().out
    assert main(["library", "list"]) == 0 and main(["topologies"]) == 0
    assert "twist_beam" in capsys.readouterr().out
    assert main(["template", "no_such_topology", "--out", str(tmp_path / "z.yaml")]) == 1


def test_converter_rotations_and_round_trip(tmp_path):
    """Any CAD convention: forward/up codes give a proper rotation (left = up × forward); to_iso ∘ from_iso = id; a
    known case by hand (+Y forward, +X up => left = x × y = +z_cad: ISO (x, y, z) = (y, z, x)_cad); left-handed
    exports mirror."""
    rng = np.random.default_rng(3)
    pts = {f"P{i}": rng.normal(size=3) * 500 for i in range(6)}
    for fwd, up in (("+X", "+Z"), ("+Z", "+Y"), ("-X", "+Z"), ("+Y", "-Z"), ("-Z", "+X")):
        back = to_iso(from_iso(pts, fwd, up, "in", (1, 2, 3)), fwd, up, "in", (1, 2, 3))
        for k in pts:
            np.testing.assert_allclose(back[k], pts[k], atol=1e-9)
    r = to_iso({"A": [1.0, 2.0, 3.0]}, "+Y", "+X")["A"]
    np.testing.assert_allclose(r, [2.0, 3.0, 1.0])
    m = to_iso({"A": [1.0, 2.0, 3.0]}, "+X", "+Z", mirror_lateral=True)["A"]
    np.testing.assert_allclose(m, [1.0, -2.0, 3.0])
    with pytest.raises(ConvertError, match="parallel"):
        to_iso({"A": [0, 0, 0]}, "+X", "-X")
    (tmp_path / "bad.csv").write_text("label,a,b\n", encoding="utf-8")
    with pytest.raises(ConvertError, match="name,x,y,z"):
        read_points(tmp_path / "bad.csv")
    (tmp_path / "c.csv").write_text("name,x,y,z\nWC,0,600,230\n", encoding="utf-8")
    info = convert_file(tmp_path / "c.csv", tmp_path / "c_cad.csv", "+Z", "+Y", inverse=True)
    assert info["points"] == 1 and read_points(tmp_path / "c_cad.csv")["WC"].tolist() == [600.0, 230.0, 0.0]
