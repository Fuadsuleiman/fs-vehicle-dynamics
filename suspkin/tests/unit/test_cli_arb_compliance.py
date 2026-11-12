"""Command line for the ARB and compliance studies and the roll gradient (review arb-compliance #5): ``python -m
suspkin arb``, ``python -m suspkin compliance``, ``project new --arb-study / --compliance-study``, ``project run
arb | compliance`` and ``project run vehicle_motion --roll-gradient``; every bad input is an exit code and a
message, never a traceback."""
import json
import os

import pytest

from conftest import ROOT
from suspkin.__main__ import main

F_YAML = os.path.join(ROOT, "data", "ulm019_front.yaml")
R_YAML = os.path.join(ROOT, "data", "ulm019_rear.yaml")
ARB = os.path.join(ROOT, "studies", "ulm019_arb.yaml")
COMP = os.path.join(ROOT, "studies", "ulm019_compliance.yaml")
CASES = os.path.join(ROOT, "studies", "ulm019_loads.yaml")


def test_arb_command_sizes_the_bars_and_writes_strict_json(tmp_path, capsys):
    out = tmp_path / "arb.json"
    assert main(["arb", ARB, "--option", "Front 300", "--option", "Rear 1000", "--no-loads", "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "Front 300" in text and "13.9 mm" in text and "19.9 mm" in text      # the report's bar sizes
    rows = json.loads(out.read_text(encoding="utf-8"), parse_constant=lambda c: pytest.fail(f"non-strict JSON {c}"))
    assert [r["name"] for r in rows] == ["Front 300", "Rear 1000"]
    assert rows[0]["axle"]["front"]["k_phi_arb_Nm_per_deg"] == pytest.approx(300.0, rel=1e-9)


def test_compliance_command_prints_the_coefficients_and_the_steer_sense(tmp_path, capsys):
    out = tmp_path / "c.json"
    assert main(["compliance", COMP, "--axle", "front", "--no-curves", "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "compliance steer, Fy inboard (deg/kN, + toe-in): 0.0950" in text
    assert "lateral-force compliance oversteer" in text and "fx_braking exceeds" in text
    d = json.loads(out.read_text(encoding="utf-8"), parse_constant=lambda c: pytest.fail(f"non-strict JSON {c}"))
    assert set(d) == {"front"} and d["front"]["coefficients"]["steer_fx_braking_deg_per_kN"] < -0.1


@pytest.mark.parametrize("argv", [
    ["arb", ARB, "--option", "nope", "--no-loads"],              # unknown option
    ["arb", "does_not_exist.yaml"],                              # missing file
    ["arb", COMP],                                               # wrong schema
    ["compliance", ARB],
    ["compliance", "does_not_exist.yaml"],
])
def test_bad_study_inputs_are_exit_code_1(argv, capsys):
    assert main(argv) == 1
    assert "input error" in capsys.readouterr().out


def test_broken_study_files_are_exit_code_1(tmp_path, capsys):
    import yaml
    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text("schema: [unclosed\n", encoding="utf-8")
    doc = yaml.safe_load(open(ARB, encoding="utf-8"))
    doc["axles"] = {"front": F_YAML, "rear": R_YAML}
    doc["options"][2]["front"] = "abc"
    opt = tmp_path / "opt.yaml"
    opt.write_text(yaml.safe_dump(doc), encoding="utf-8")
    doc = yaml.safe_load(open(COMP, encoding="utf-8"))
    doc["axles"] = {"front": F_YAML, "rear": R_YAML}
    doc["elements"]["nope"] = 1
    els = tmp_path / "els.yaml"
    els.write_text(yaml.safe_dump(doc), encoding="utf-8")
    for argv, msg in ((["arb", str(bad_yaml)], "cannot read"), (["compliance", str(bad_yaml)], "cannot read"),
                      (["arb", str(opt)], "option Front 300"), (["compliance", str(els)], "nope")):
        assert main(argv) == 1, argv
        out = capsys.readouterr().out
        assert "input error" in out and msg in out, (argv, out)


def test_bad_axle_choice_is_an_argparse_error_not_a_traceback(capsys):
    with pytest.raises(SystemExit) as e:
        main(["compliance", COMP, "--axle", "middle"])
    assert e.value.code == 2 and "invalid choice" in capsys.readouterr().err


@pytest.fixture(scope="module")
def project_file(tmp_path_factory):
    folder = tmp_path_factory.mktemp("cli_arbc") / "car"
    assert main(["project", "new", str(folder), "--front", F_YAML, "--rear", R_YAML, "--cases", f"loads={CASES}",
                 "--arb-study", f"ulm={ARB}", "--compliance-study", f"c={COMP}"]) == 0
    return str(folder / "project.yaml")


def test_project_run_vehicle_motion_roll_gradient(project_file, capsys):
    capsys.readouterr()
    assert main(["project", "run", project_file, "vehicle_motion", "--roll-gradient", "--set", "load_cases=loads"]) == 0
    text = capsys.readouterr().out
    assert "roll gradient, suspension (deg/g, rigid tyres): 0.396" in text
    assert "roll gradient, body to ground (deg/g, tyres): 0.834" in text
    assert "roll gradient, s05 series form (deg/g): 0.688" in text and "LLTD front (%, rigid tyres / tyres): 50.1 / 50.5" in text


def test_project_run_arb_and_compliance_with_one_name(project_file, capsys):
    """A single option or axle on the command line is a one-element list (not split into its letters)."""
    assert main(["project", "run", project_file, "arb", "--set", "study=ulm", "--set", "options=Front 300",
                 "--set", "loads=false"]) == 0
    assert main(["project", "run", project_file, "compliance", "--set", "study=c", "--set", "axles=rear",
                 "--set", "curves=false"]) == 0
    from suspkin.app import ResultsStore, load_project
    store = ResultsStore(load_project(project_file))
    runs = {s.kind: store.load(s.run_id) for s in store.list()}
    assert runs["arb"].labels["option"] == ["Front 300"] and runs["compliance"].labels["axle"] == ["rear"]


@pytest.mark.parametrize("argv,code", [
    (["arb", "--set", "study=nope"], 1),                         # not in the project
    (["arb", "--set", "study=ulm", "--set", "options=Frnot"], 1),
    (["compliance", "--set", "study=c", "--set", "axles=middle"], 1),
    (["sweep", "--roll-gradient"], 1),                           # the flag is for vehicle_motion only
    (["arb", "--set", "study=ulm", "--set", "nonsense=1"], 1),   # unknown request field
])
def test_project_run_bad_inputs(project_file, argv, code, capsys):
    assert main(["project", "run", project_file] + argv) == code
    assert "Traceback" not in capsys.readouterr().out


def test_project_new_rejects_a_section_without_a_path(tmp_path, capsys):
    assert main(["project", "new", str(tmp_path / "p"), "--front", F_YAML, "--rear", R_YAML,
                 "--compliance-study", "nopath"]) == 1
    assert "NAME=PATH" in capsys.readouterr().out
