"""Options libraries (suspkin.library): every file loads, presets are complete and usable by the code that reads
them, the user override directory works, and the source tree holds no car-specific constant (the grep test)."""
from __future__ import annotations

import ast
import math
import os
import pathlib

import pytest
import yaml
from conftest import ROOT

from suspkin import library
from suspkin.clearance.scene import DEFAULT_RIM, rim_profile

SRC = pathlib.Path(ROOT) / "src" / "suspkin"


@pytest.mark.parametrize("name", library.NAMES)
def test_every_library_loads(name):
    doc = library.load_library(name)
    assert doc["schema"] == library.SCHEMA and doc["library"] == name


def test_rim_presets_are_generic_envelopes_that_build_profiles():
    for k in library.presets("rims"):
        p = library.preset("rims", k)
        assert "generic envelope" in p["label"]
        prof = rim_profile(p["rim"])
        assert prof.shape == (6, 2) and p["tyre"]["loaded_radius_mm"] > p["rim"]["flange_radius"]
    text = library.library_path("rims").read_text(encoding="utf-8")
    assert "YOUR OWN MEASUREMENTS TAKE PRIORITY" in text
    assert DEFAULT_RIM == library.preset("rims", library.default("clearance.rim_preset"))["rim"]
    assert {"fs_10in", "fs_13in", "road_15in", "road_16in", "race_17in", "race_18in"} <= set(library.presets("rims"))


def test_stiffness_classes_and_materials_are_positive():
    for k in library.presets("bearings"):
        p = library.preset("bearings", k)
        vals = p.get("k") or [p["radial_N_per_mm"], p["axial_N_per_mm"]]
        assert all(v > 0 for v in vals)
    for k in library.presets("brackets"):
        assert library.preset("brackets", k)["k_N_per_mm"] > 0
    arb = library.load_library("arb")
    assert all(m["G_MPa"] > 0 and m["E_MPa"] > m["G_MPa"] for m in arb["materials"].values())
    assert set(arb["types"]) == {"u_bar", "t_bar", "blade"}


def test_load_case_sets_parse_as_case_files():
    from suspkin.forces.cases import cases_from_dict
    for k in library.presets("load_cases"):
        p = library.preset("load_cases", k)
        cf = cases_from_dict({"schema": "suspkin.loadcases/1", "vehicle": {"mu": p["mu"]}, "cases": p["cases"]})
        assert len(cf.cases) == len(p["cases"])


def test_threshold_presets_have_the_same_keys():
    lib = library.load_library("thresholds")
    keys = [set(p) for p in lib["presets"].values()]
    assert all(k == keys[0] for k in keys)
    for p in lib["presets"].values():
        for k, v in p.items():
            if isinstance(v, list):
                assert len(v) == 2 and v[0] <= v[1], k


def test_code_defaults_come_from_the_library():
    from suspkin.compliance.model import CompliantSpec
    from suspkin.forces.cases import TOOL_DEFAULTS
    from suspkin.outputs.transmission import DEFAULT_CRITICAL_DEG, DEFAULT_WARNING_DEG
    assert TOOL_DEFAULTS == library.default("load_cases")
    assert (DEFAULT_WARNING_DEG, DEFAULT_CRITICAL_DEG) == (library.default("transmission.warning_deg"),
                                                           library.default("transmission.critical_deg"))
    sp = CompliantSpec()
    rod = library.preset("bearings", library.default("compliance.rod_end"))
    assert sp.rod_end.radial_N_per_mm == rod["radial_N_per_mm"]
    assert sp.bracket_default == library.preset("brackets", library.default("compliance.bracket"))["k_N_per_mm"]


def test_user_library_directory_overrides_a_file(tmp_path, monkeypatch):
    doc = library.load_library("thresholds")
    doc["presets"]["fs"]["kpi_deg"] = [1.0, 2.0]
    (tmp_path / "thresholds.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    monkeypatch.setenv("SUSPKIN_LIBRARY", str(tmp_path))
    from suspkin.diagnostics import load_thresholds
    assert load_thresholds("fs").range("kpi_deg") == (1.0, 2.0)
    assert library.library_path("rims").parent == library.HERE        # a missing file falls back to the package
    with pytest.raises(library.LibraryError, match="known"):
        library.preset("rims", "rim_that_does_not_exist")


#: files that are adapters for one team's data (the ULM019 workbook and CAD naming, its MATLAB cross-check)
ADAPTERS = {"io/xlsx_import.py", "cad/link.py", "crosscheck.py"}
#: the frame registry keeps the legacy alias name so old files load
ALLOWED_STRINGS = {("model/frames.py", "CREO_ULM019")}
#: distinctive values of the test car (Setup sheet and derived): springs 61.29 N/mm, tyre 88.37 N/mm, c-factor
#: 82 mm/rev, Creo origin 217.9 mm, wheelbase 1549.8 mm, 45.3 % front, CAD radius 235.325, team ground radii
ULM019_NUMBERS = {61.29, 88.37, 82.0, 217.9, 1549.8, 0.453, 235.325, 224.35, 224.55, 10.85, 17.3, 17.05, 235.2, 235.15}


def _constants(path: pathlib.Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    docs = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and node.body and \
                isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant):
            docs.add(id(node.body[0].value))
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and id(node) not in docs:
            yield node


def test_source_tree_has_no_ulm019_specific_constants():
    """Grep test: outside the example adapters, no code constant (string or number, docstrings excluded) belongs to
    the test car; every default lives in the options library."""
    bad = []
    for p in sorted(SRC.rglob("*.py")):
        rel = p.relative_to(SRC).as_posix()
        if rel in ADAPTERS:
            continue
        for node in _constants(p):
            v = node.value
            if isinstance(v, str) and "ulm" in v.lower() and (rel, v) not in ALLOWED_STRINGS:
                bad.append(f"{rel}:{node.lineno} {v!r}")
            if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and float(v) in ULM019_NUMBERS:
                bad.append(f"{rel}:{node.lineno} {v!r}")
    assert not bad, "car-specific constants in the source:\n" + "\n".join(bad)
    assert (SRC / "library" / "defaults.yaml").is_file() and os.path.getsize(SRC / "library" / "defaults.yaml") > 0
