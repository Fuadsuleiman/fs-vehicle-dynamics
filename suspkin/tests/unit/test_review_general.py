"""Regression tests from the independent review of the general-tool phase (docs/review_general.md).

Each test failed before its fix. Analyses that are double-wishbone only must say so for another topology (not a
KeyError on a point name, not a wrong number), and the generic outputs must use the topology's own steering axis."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.model import build_corner, load_hardpoints
from suspkin.model.corner import TopologyNotSupported

EX = os.path.join(ROOT, "data", "examples")


def _corner(name):
    return next(iter(load_hardpoints(os.path.join(EX, name)).corners.values()))


NON_DW = ("macpherson_blundell_2_3_2.yaml", "multilink_four_link.yaml", "semi_trailing_arm_dixon.yaml")


# ------------------------------------------------------------------------------------------- review #1

@pytest.mark.parametrize("name", NON_DW)
def test_loads_structure_on_another_topology_says_not_supported(name):
    """The double-wishbone s09 structure (truss arms, brackets, rocker truss) refuses another topology by name, not
    KeyError('UF'); corner_loads itself now solves every topology on its own constraint system (parity phase,
    tests/unit/test_parity_loads.py): OK with a spring, SINGULAR_JACOBIAN with the reason without one."""
    from suspkin.forces.structure import PatchLoad, build_structure, corner_loads
    from suspkin.status import Status
    m = build_corner(_corner(name))
    with pytest.raises(TopologyNotSupported, match=m.topology_name) as ei:
        build_structure(m, m.q0)
    assert "corner_loads" in str(ei.value)
    r = corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0)))
    assert r.status in (Status.OK, Status.SINGULAR_JACOBIAN) and "'UF'" not in r.message


@pytest.mark.parametrize("name", NON_DW)
def test_clearance_runs_on_another_topology(name):
    """Parity phase: the clearance scene is built from any topology's own constraints (no 'LF' KeyError, no
    refusal); the example files have no wheel spec, so the rim is reported as not checked."""
    from suspkin.clearance import clearance_sweep
    m = build_corner(_corner(name))
    res = clearance_sweep(m, bump=(-10.0, 10.0, 10.0))
    assert not res.rim_checked and res.solved


def test_compliance_corner_on_another_topology_says_not_supported():
    from suspkin.compliance import CompliantCorner, CompliantSpec
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    with pytest.raises(TopologyNotSupported, match="macpherson"):
        CompliantCorner(m, m.q0, CompliantSpec())


def test_cli_loads_and_clearance_name_the_topology(tmp_path, capsys):
    from suspkin.__main__ import main
    cases = tmp_path / "cases.yaml"
    cases.write_text(yaml.safe_dump({"schema": "suspkin.loadcases/1",
                                     "vehicle": {"mass_kg": 1200.0, "cg_height_mm": 500.0,
                                                 "front_weight_fraction": 0.6, "mu": 1.0},
                                     "cases": [{"name": "static_1g"}]}), encoding="utf-8")
    f = os.path.join(EX, "macpherson_blundell_2_3_2.yaml")
    rc = main(["loads", f, "--cases", str(cases), "--out", str(tmp_path / "l.csv")])
    out = capsys.readouterr().out
    assert "'UF'" not in out
    if rc == 1:                                   # parity phase: loads run on a MacPherson; any input error is named
        assert "vehicle value" in out or "spring" in out
    main(["clearance", f])
    out = capsys.readouterr().out
    assert "'UF'" not in out and "not supported" not in out


def test_arb_on_a_body_the_topology_lacks_says_not_supported():
    """An ARB drop link on a body the corner lacks (the 'upper_wishbone' of a MacPherson): TopologyNotSupported, not
    KeyError (since the parity phase the MacPherson 'upright' / strut / lower arm are valid attachments)."""
    from suspkin.arb.kinematics import _body_alpha
    from suspkin.arb.model import ARBSpec, BarStiffness
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    spec = ARBSpec("u_bar", np.array([0.0, 500.0, 200.0]), np.array([0.0, 500.0, 100.0]),
                   np.array([100.0, 500.0, 100.0]), np.array([100.0, 400.0, 100.0]),
                   BarStiffness(1e6, "test"), "upper_wishbone")
    with pytest.raises(TopologyNotSupported, match="macpherson"):
        _body_alpha(spec, m)


def test_double_wishbone_loads_still_run():
    from suspkin.forces.structure import PatchLoad, corner_loads
    m = build_corner(next(iter(load_hardpoints(os.path.join(EX, "double_wishbone_pullrod.yaml")).corners.values())))
    assert corner_loads(m, m.q0, PatchLoad(force=(0.0, 0.0, 1000.0))).ok


# ------------------------------------------------------------------------------------------- review #2

def test_tie_rod_toggle_angle_uses_the_topology_steering_axis():
    """sensitivity.tie_rod_toggle_angle (the design 'toggle' constraint, measure kingpin) read UBJ: KeyError on a
    MacPherson. It now uses the model's s02 steering axis (LBJ -> strut top mount) and is NaN without one."""
    from suspkin.sensitivity import tie_rod_toggle_angle
    m = build_corner(_corner("macpherson_blundell_2_3_2.yaml"))
    X = m.system.state(m.q0)
    L, U, T, tri = X.pt("LBJ"), X.pt("ST"), X.pt("TRO"), X.pt("TRI")
    u = (U - L) / np.linalg.norm(U - L)
    r = T - L
    t = np.cross(u, r - (r @ u) * u)
    d = T - tri
    ref = math.degrees(math.asin(abs(d @ t) / (np.linalg.norm(d) * np.linalg.norm(t))))
    assert tie_rod_toggle_angle(m, m.q0) == pytest.approx(ref, abs=1e-12)
    mt = build_corner(_corner("semi_trailing_arm_dixon.yaml"))
    assert math.isnan(tie_rod_toggle_angle(mt, mt.q0))


def test_design_toggle_constraint_runs_on_a_macpherson(tmp_path):
    from suspkin.design import load_problem, run_design
    p = tmp_path / "d.yaml"
    p.write_text(yaml.safe_dump({
        "schema": "suspkin.design/1", "name": "mac toggle", "corner": "FL",
        "hardpoints": os.path.join(EX, "macpherson_blundell_2_3_2.yaml"),
        "variables": {"TRI": {"z": [-5, 5]}},
        "targets": [{"name": "bs", "output": "toe_deg", "travel": {"wheel_centre_z": {"range": [-20, 20], "n": 3}},
                     "values": "hold", "tolerance": 0.05}],
        "constraints": [{"type": "toggle", "rack": 10, "min_angle_deg": 2}],
        "options": {"multistart": 0, "method": "slsqp"}}), encoding="utf-8")
    res = run_design(load_problem(p))
    from suspkin.design.run import DesignStatus
    assert res.status is DesignStatus.CONVERGED, res.message


# ------------------------------------------------------------------------------------------- review #3

def test_explicit_left_handed_or_non_rotation_frame_is_rejected():
    """frames.to_reference / frame_rotation took any 3x3 matrix: a left-handed CAD frame given as a matrix mirrored
    the car silently (left wheel to the right). A matrix that is not a proper rotation is now an input error that
    points to the mirrored-export option; proper rotations and the named frames are unchanged."""
    from suspkin.model.frames import FRAMES, frame_rotation, rotation_from_axes, to_reference
    with pytest.raises(ValueError, match="left-handed"):
        to_reference({"WC": [0.0, 600.0, 250.0]}, np.diag([1.0, -1.0, 1.0]), "mm")
    with pytest.raises(ValueError, match="rotation"):
        frame_rotation(np.diag([2.0, 1.0, 1.0]))
    R = rotation_from_axes("-X", "+Z")
    assert np.array_equal(frame_rotation(R), R)
    for name, M in FRAMES.items():
        assert np.array_equal(frame_rotation(name), M)


# ------------------------------------------------------------------------------------------- review #4

@pytest.mark.parametrize("name", ["macpherson_blundell_2_3_2.yaml", "twist_beam.yaml"])
def test_check_with_an_unknown_check_id_is_an_input_error(name, capsys):
    """`check --only steering.bumpsteer` (a typo) ran nothing and exited 0 with an empty table, i.e. a clean car. An
    unknown id is now an input.load finding naming the known ids (exit 1)."""
    from suspkin.__main__ import main
    from suspkin.diagnostics import diagnose_path
    rep = diagnose_path(os.path.join(EX, name), only=["steering.bumpsteer"])
    assert [f.id for f in rep.findings] == ["input.load"] and "steering.bumpsteer" in rep.findings[0].title
    assert main(["check", os.path.join(EX, name), "--only", "steering.bumpsteer"]) == 1
    capsys.readouterr()
    ok = diagnose_path(os.path.join(EX, name), only=["axle.roll_steer", "steering.bump_steer"])
    assert not [f for f in ok.findings if f.id == "input.load"]


def test_axle_file_category_selects_the_preset(tmp_path):
    """An axle file's vehicle.category picks the threshold preset like a hardpoint file's (it was always fs)."""
    from suspkin.diagnostics import diagnose_path
    d = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), encoding="utf-8"))
    d.setdefault("vehicle", {})["category"] = "road"
    p = tmp_path / "a.yaml"
    p.write_text(yaml.safe_dump(d), encoding="utf-8")
    assert diagnose_path(p).meta["preset"] == "road"
    assert diagnose_path(p, preset="club_race").meta["preset"] == "club_race"


# ------------------------------------------------------------------------------------------- review #6

@pytest.mark.parametrize("rim", ["fs_13in", "race_17in", "road_16in"])
def test_clearance_check_uses_the_cars_own_rim(rim, monkeypatch):
    """clearance.clash checked every car against the 13 in FS rim envelope. Since the parity phase the rim is the
    car's own wheel spec (wheel.rim_preset from the options library, or wheel.rim), whatever the threshold preset,
    and the finding data name it; without a wheel spec there is no rim and a warning says the rim was not checked."""
    import suspkin.clearance as cl
    from suspkin.diagnostics import diagnose_file
    from suspkin.library import preset as lib_preset
    from suspkin.model import load_hardpoints_dict
    seen = {}
    real = cl.clearance_sweep

    def spy(model, env, **kw):
        res = real(model, env, **kw)
        seen["rim"] = dict(res.envelope.rim_params)
        seen["assumptions"] = list(res.envelope.assumptions)
        return res
    monkeypatch.setattr(cl, "clearance_sweep", spy)
    d = yaml.safe_load(open(os.path.join(EX, "generic_fs_car", "front.yaml"), encoding="utf-8"))
    d["corners"][0]["wheel"]["rim_preset"] = rim
    diagnose_file(load_hardpoints_dict(d), preset="road", only=["clearance.clash"])
    want = {k: float(v) for k, v in lib_preset("rims", rim)["rim"].items()}
    assert seen["rim"] == want and any(rim in a for a in seen["assumptions"])


def test_clearance_without_a_wheel_spec_says_the_rim_is_not_checked():
    from suspkin.diagnostics import diagnose_file
    from suspkin.model import load_hardpoints_dict
    d = yaml.safe_load(open(os.path.join(EX, "generic_fs_car", "front.yaml"), encoding="utf-8"))
    d["corners"][0]["wheel"].pop("rim_preset")
    rep = diagnose_file(load_hardpoints_dict(d), only=["clearance.clash"])
    f = [x for x in rep.findings if "cannot be checked" in x.title]
    assert len(f) == 1 and f[0].severity == "warning" and "wheel" in " ".join(f[0].remedies)
    assert not any("rim" in x.data.get("pair", "") for x in rep.findings)


def test_clearance_check_includes_the_rim():
    """The checker built its Envelope without a rim profile, so the rim was never in the scene: 'the steering arm
    in the rim' only fired through a link-link pair. A rim pair now fires, and the clean car stays clean."""
    from suspkin.diagnostics import diagnose_file
    from suspkin.model import load_hardpoints_dict
    d = yaml.safe_load(open(os.path.join(EX, "generic_fs_car", "front.yaml"), encoding="utf-8"))
    clean = diagnose_file(load_hardpoints_dict(d), only=["clearance.clash"])
    assert not clean.findings
    d["corners"][0]["points"]["TRO"][2] = 400.0          # the BAD_FRONT 'steering arm into the rim' car
    rep = diagnose_file(load_hardpoints_dict(d), only=["clearance.clash"])
    assert any("rim" in f.data.get("pair", "") for f in rep.findings), [f.title for f in rep.findings]


# ------------------------------------------------------------------------------------------- review #7

@pytest.mark.parametrize("axle,effect", [("rear", "oversteer"), ("front", "understeer")])
def test_axle_roll_steer_finding_states_the_handling_effect_by_sign_and_axle(axle, effect):
    """The axle.roll_steer explanation said 'a rear axle that steers into the turn causes oversteer', the wrong way
    round (steering towards the inside of the turn is roll understeer at the rear). The finding now gives the
    effect from the sign and the axle: Dixon's Panhard axle (-0.26 deg/deg: steers right in a left turn) is roll
    oversteer as a rear axle and roll understeer as a front axle."""
    from suspkin.diagnostics import diagnose_path
    d = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), encoding="utf-8"))
    d["axle"] = axle
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, "a.yaml")
        with open(p, "w", encoding="utf-8") as fh:
            yaml.safe_dump(d, fh)
        rep = diagnose_path(p, preset="road", only=["axle.roll_steer"])
    (f,) = rep.findings
    assert f.measured < 0 and effect in f.title and effect in f.why
    other = "understeer" if effect == "oversteer" else "oversteer"
    assert other not in f.title
    assert "into the turn causes oversteer" not in f.why


def test_run_diagnostics_with_an_unknown_check_id_is_an_input_error(tmp_path):
    """The app run had the same hole as the CLI (review #4): DiagnosticsRequest(only=('typo',)) ran nothing and
    returned OK with zero findings."""
    from suspkin.app import DiagnosticsRequest, new_project, run_diagnostics
    car = os.path.join(EX, "generic_fs_car")
    proj = new_project(tmp_path / "car", "generic", os.path.join(car, "front.yaml"), os.path.join(car, "rear.yaml"),
                       vehicle={"category": "fs"})
    r = run_diagnostics(proj, DiagnosticsRequest(only=("steering.bumpsteer",), axles=False))
    assert r.overall_status == "INPUT_ERROR" and "steering.bumpsteer" in r.message


# ------------------------------------------------------------------------------------------- verification (review)

def test_blundell_4_10_as_a_multilink_reproduces_the_book_adams_values_tc_blu_01(part2_cases):
    """The multilink verification compared Blundell §4.10 written as two A-arms + toe link only with the double
    wishbone code. This compares it with the book: strut shortened by 100 mm, Blundell's ADAMS toe, camber,
    contact-point rise, half-track change and initial strut length (TC-BLU-01) within the case tolerance."""
    from verify_part1 import compare

    from suspkin.outputs import projected_camber_change, projected_toe_change, wheel_outputs
    case = part2_cases["TC-BLU-01"]
    m = build_corner(_corner("multilink_blundell_4_10_two_arms.yaml"), drivers=("damper_length",))
    res = m.sweep(-100.0, 0.0, stops=sorted(set(np.linspace(-100.0, 0.0, 21).tolist())), damper_length=1.0)
    w0, w = wheel_outputs(m, m.q0), wheel_outputs(m, res.at(-100.0).q)
    toe = math.degrees(projected_toe_change(w0.spin_axis, w.spin_axis))
    got = {"strut_length_initial_mm": m.design_driver_values["damper_length"], "delta_toe_deg": toe,
           "delta_steer_about_z_deg": -toe,
           "delta_camber_deg": math.degrees(projected_camber_change(w0.spin_axis, w.spin_axis)),
           "contact_point_rise_mm": w.contact_locked_rise_mm, "delta_half_track_Pk_mm": w.half_track_change_locked_mm}
    exp = {k: case["expected"][k] for k in got}
    assert not compare(exp, got, case["tolerance"])


def test_options_library_yaml_has_no_ulm019_specific_constants():
    """The grep test (test_library) scans Python constants only, but the defaults now live in the library YAML
    files: scan them too (numbers outside comments, and any 'ulm' text)."""
    import pathlib
    import re

    from test_library import ULM019_NUMBERS
    bad = []
    for p in sorted((pathlib.Path(ROOT) / "src" / "suspkin").rglob("*.yaml")):
        for i, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
            code = line.split("#")[0]
            if "ulm" in code.lower():
                bad.append(f"{p.name}:{i} {code.strip()}")
            bad += [f"{p.name}:{i} {m}" for m in re.findall(r"(?<![\w.])-?\d+\.?\d*(?![\w.])", code)
                    if float(m) in ULM019_NUMBERS]
    assert not bad, bad


def test_trailing_arm_rc_at_infinity_in_roll_is_info_not_a_warning():
    """A pure trailing arm has parallel (horizontal) swing-arm lines by design: the RC 'at infinity' in roll is
    inherent (s03 'Lines parallel but distinct: rolled trailing arms'), so roll_centre.lateral_migration reports it
    as info like geometry.ic_length does, not as a warning whose remedy ('shorter swing arms') does not exist."""
    from suspkin.diagnostics import diagnose_path
    rep = diagnose_path(os.path.join(EX, "trailing_arm_dixon.yaml"), only=["roll_centre.lateral_migration"])
    (f,) = rep.findings
    assert f.severity == "info" and "trailing" in f.why


# ------------------------------------------------------------------------------------------- review #9

def test_axle_topology_file_where_corners_are_expected_says_not_supported(tmp_path, capsys):
    """A solid axle or twist beam where one corner is expected (a single-corner sweep): the error said only "schema
    must be 'suspkin.hardpoints/1'" and then that 'corners' is missing. It names what the file is and the commands
    that take it. Parity 2: an axle file is now a vehicle end (the four-wheel model), so the message no longer says
    that the vehicle is unsupported; the single-corner analyses still refuse it."""
    from suspkin.__main__ import main
    from suspkin.model.hardpoints import HardpointError
    f = os.path.join(EX, "solid_axle_dixon_panhard.yaml")
    with pytest.raises(HardpointError, match="solid_axle.*this analysis takes one corner") as ei:
        load_hardpoints(f)
    assert "python -m suspkin axle" in str(ei.value) and "vehicle end" in str(ei.value)
    assert main(["sweep", f, "--out", str(tmp_path / "s.csv")]) == 1
    assert "takes one corner" in capsys.readouterr().out
