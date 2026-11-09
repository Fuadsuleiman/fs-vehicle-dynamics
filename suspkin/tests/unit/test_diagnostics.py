"""Setup checker (suspkin.diagnostics): a clean reference car passes every check; for every check a deliberately bad
car (the clean car with ONE change) triggers it. A meta-test fails when a check is registered without a bad car."""
from __future__ import annotations

import copy
import json
import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.diagnostics import (CHECKS, Report, ThresholdError, diagnose_file, diagnose_path, diagnose_vehicle,
                                 load_thresholds)
from suspkin.model import load_hardpoints_dict

CAR = os.path.join(ROOT, "data", "examples", "generic_fs_car")
EX = os.path.join(ROOT, "data", "examples")
FRONT = yaml.safe_load(open(os.path.join(CAR, "front.yaml")))
REAR = yaml.safe_load(open(os.path.join(CAR, "rear.yaml")))


def P(d):
    return d["corners"][0]["points"]


def setp(key, idx, val):
    return lambda d: P(d)[key].__setitem__(idx, val)


def point(key, val):
    return lambda d: P(d).__setitem__(key, list(val))


def veh(key, val):
    return lambda d: d["vehicle"].__setitem__(key, val)


def many(*fns):
    def go(d):
        for f in fns:
            f(d)
    return go


#: check id -> (change to the clean front corner, expected severity of the finding)
BAD_FRONT = {
    "assembly.range": (veh("max_rack_travel_mm", 60.0), "critical"),                 # beyond the tie-rod toggle
    "linkage.transmission": (point("PI", [-5, 240, 474]), "warning"),                # pushrod nearly along the rocker arm
    "steering.bump_steer": (setp("TRI", 2, 145.0), "critical"),                      # inner tie rod 8 mm high
    "steering.bump_steer_linearity": (setp("TRI", 1, 430.0), "warning"),             # tie rod far too short
    "steering.ackermann": (veh("ackermann_intent", "anti"), "warning"),              # intent contradicts the geometry
    "geometry.kpi": (setp("UBJ", 1, 505.0), "warning"),                              # upper ball joint 40 mm inboard
    "geometry.caster": (setp("UBJ", 0, 20.0), "warning"),                            # upper ball joint ahead
    "geometry.scrub_radius": (many(setp("LBJ", 1, 520.0), setp("UBJ", 1, 495.0)), "warning"),
    "geometry.trail": (many(setp("LBJ", 0, -20.0), setp("UBJ", 0, -35.0)), "warning"),
    "geometry.camber_recovery": (many(setp("LF", 2, 190.0), setp("LR", 2, 190.0)), "warning"),
    "roll_centre.height": (many(setp("LF", 2, 150.0), setp("LR", 2, 156.0)), "warning"),
    "roll_centre.ground_crossing": (many(setp("LF", 2, 95.0), setp("LR", 2, 101.0)), "warning"),
    "roll_centre.lateral_migration": (many(setp("UF", 2, 320.0), setp("UR", 2, 320.0)), "critical"),
    "geometry.ic_length": (many(setp("LF", 2, 190.0), setp("LR", 2, 196.0)), "warning"),
    "anti.pitch": (many(setp("LF", 2, 90.0), setp("LR", 2, 140.0)), "critical"),
    "motion_ratio.level": (point("RD", [0, 252, 450]), "critical"),
    "motion_ratio.progression": (many(point("RD", [0, 215, 495]), setp("DC", 1, 30.0)), "warning"),
    "damper.stroke": (veh("damper_travel_mm", [10.0, 10.0]), "critical"),
    "compliance.steer_camber": (many(setp("TRO", 0, 70.0), setp("TRI", 0, 75.0)), "warning"),   # front steer
    "clearance.clash": (setp("TRO", 2, 400.0), "critical"),                           # steering arm into the rim
    "tolerance.sensitive_points": (setp("TRI", 1, 470.0), "warning"),                 # very short tie rod
    "input.plausibility": (setp("WC", 2, 330.0), "warning"),                          # ground not at z = 0
}


def _front(change=None):
    d = copy.deepcopy(FRONT)
    if change is not None:
        change(d)
    return load_hardpoints_dict(d)


@pytest.fixture(scope="module")
def clean():
    return diagnose_path(os.path.join(CAR, "project.yaml"))


def test_clean_car_passes_every_check(clean):
    """The generic FS car: no finding of any severity on the four corners and the vehicle, every check evaluated on
    a corner it applies to (the rear's steering-axis checks are not applicable: not steered)."""
    assert clean.findings == [], clean.table()
    run = {e.split(" [")[0] for e in clean.evaluated}
    assert run == set(CHECKS), set(CHECKS) - run
    assert all("not a steered wheel" in v or "no rack" in v for v in clean.skipped.values())


@pytest.mark.parametrize("cid", sorted(BAD_FRONT))
def test_bad_car_triggers_its_check(cid):
    change, sev = BAD_FRONT[cid]
    rep = diagnose_file(_front(change), only=[cid])
    hits = [f for f in rep.findings if f.id == cid]
    assert hits, f"{cid} did not fire: {rep.skipped}"
    assert any(f.severity == sev for f in hits), [(f.severity, f.measured) for f in hits]
    f = hits[0]
    assert f.why and f.remedies and f.reference and f.where.get("corner") == "FL" and f.threshold
    ok = diagnose_file(_front(), only=[cid])
    assert not [x for x in ok.findings if x.id == cid] and cid in {e.split(" [")[0] for e in ok.evaluated}


def test_bad_inputs_units_side_far_points_and_short_links(tmp_path):
    """input.plausibility: metres labelled mm (critical), a left corner on the right (warning), a point kilometres
    away (critical), a 10 mm link (warning)."""
    d = copy.deepcopy(FRONT)
    for k, v in P(d).items():
        P(d)[k] = [x / 1000.0 for x in v]
    d["corners"][0]["wheel"]["loaded_radius"] = 0.23
    f = tmp_path / "metres.yaml"
    f.write_text(yaml.safe_dump(d))
    rep = diagnose_path(f)                         # the loader rejects it; the checker names the likely cause
    assert any(f.id == "input.plausibility" and f.severity == "critical" and "metres" in f.title for f in rep.findings)
    d = copy.deepcopy(FRONT)
    for k, v in P(d).items():
        P(d)[k] = [v[0], -v[1], v[2]]
    d["corners"][0]["topology"]["steering"]["axis"] = [0, 1, 0]
    rep = diagnose_file(load_hardpoints_dict(d), only=["input.plausibility"])
    assert any("swapped" in f.title for f in rep.findings)
    rep = diagnose_file(_front(setp("DC", 1, 9000.0)), only=["input.plausibility"])
    assert any(f.severity == "critical" and "far" in f.title for f in rep.findings)
    rep = diagnose_file(_front(point("PO", [5, 520, 140])), only=["input.plausibility"])
    assert not rep.findings
    rep = diagnose_file(_front(point("TRO", [-70, 255, 140])), only=["input.plausibility"])
    assert any("very short" in f.title for f in rep.findings)


def test_redundant_multilink_triggers_topology_mobility():
    d = yaml.safe_load(open(os.path.join(EX, "multilink_knapczyk_five_rod.yaml")))
    P(d)["L2I"], P(d)["L2O"] = list(P(d)["L1I"]), list(P(d)["L1O"])
    rep = diagnose_file(load_hardpoints_dict(d), only=["topology.mobility"])
    assert {f.severity for f in rep.findings if f.id == "topology.mobility"} == {"critical"}
    assert any("redundant" in f.title for f in rep.findings)
    ok = diagnose_file(load_hardpoints_dict(yaml.safe_load(open(os.path.join(EX, "multilink_knapczyk_five_rod.yaml")))),
                       only=["topology.mobility"])
    assert not ok.findings


def _vehicle(front=None, rear=None, only=None):
    f, r = copy.deepcopy(FRONT), copy.deepcopy(REAR)
    if front:
        front(f)
    if rear:
        rear(r)
    return diagnose_vehicle(load_hardpoints_dict(f), load_hardpoints_dict(r), corners=False, only=only)


def test_vehicle_checks_roll_split_gradient_and_symmetry():
    rep = _vehicle(rear=veh("spring_rate_N_per_mm", 150.0))
    assert [f.id for f in rep.findings] == ["vehicle.roll_stiffness_split"] and rep.findings[0].measured < 45.0
    soft = veh("spring_rate_N_per_mm", 8.0)
    rep = _vehicle(front=soft, rear=soft)
    g = [f for f in rep.findings if f.id == "vehicle.roll_gradient"]
    assert len(g) == 2 and {f.where["pose"] for f in g} == {"suspension (rigid tyres)", "body to ground (with tyres)"}
    assert g[1].measured > g[0].measured                     # the tyres in series add roll (D42)

    def asym(d):
        c = d["corners"][0]
        c.pop("symmetric_partner")
        rc = copy.deepcopy(c)
        rc.update(id="FR", side="right")
        rc["points"] = {k: [v[0], -v[1], v[2]] for k, v in c["points"].items()}
        rc["points"]["UBJ"][0] += 1.5
        d["corners"].append(rc)
    rep = _vehicle(front=asym, only=["vehicle.symmetry"])
    assert [(f.id, f.severity) for f in rep.findings] == [("vehicle.symmetry", "warning")]
    assert rep.findings[0].measured == pytest.approx(1.5) and "UBJ" in rep.findings[0].title
    assert not _vehicle(only=["vehicle.symmetry"]).findings


def _axle_rep(doc, only=None, preset="road", thresholds=None):
    from suspkin.diagnostics.axle_checks import diagnose_axle
    from suspkin.topology.axle import axle_from_dict
    return diagnose_axle(axle_from_dict(doc), load_thresholds(preset, thresholds), only)


def test_axle_checks_clean_four_link_and_bad_axles():
    """Axle topologies (road preset): the Dixon four-link is clean; the Panhard axle's inclined roll axis gives roll
    steer and single-wheel bump steer; a duplicated link makes it redundant; a raised upper link pair lifts the RC
    out of range; an inclined spring drops the motion ratio; a huge travel fails to assemble."""
    four = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_four_link.yaml")))
    assert not _axle_rep(four).findings
    pan = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml")))
    ids = {f.id for f in _axle_rep(pan).findings}
    assert {"axle.roll_steer", "axle.bump_steer"} <= ids
    dup = copy.deepcopy(four)
    dup["points"]["P3"], dup["points"]["P7"] = list(dup["points"]["P2"]), list(dup["points"]["P6"])
    assert any(f.id == "axle.mobility" and f.severity == "critical" for f in _axle_rep(dup, ["axle.mobility"]).findings)
    hi = copy.deepcopy(four)
    for k in ("P2", "P3", "P6", "P7"):
        hi["points"][k][2] += 300.0
    assert any(f.id == "axle.roll_centre" for f in _axle_rep(hi, ["axle.roll_centre"]).findings)
    inc = copy.deepcopy(four)
    inc["points"]["SC_L"], inc["points"]["SC_R"] = [0.0, 100.0, 330.0], [0.0, -100.0, 330.0]
    assert any(f.id == "axle.motion_ratio" for f in _axle_rep(inc, ["axle.motion_ratio"]).findings)
    rep = _axle_rep(four, ["axle.assembly"], thresholds={"travel": {"bump_mm": 400.0, "rebound_mm": 400.0}})
    assert any(f.id == "axle.assembly" for f in rep.findings)


def test_every_registered_check_has_a_bad_car():
    """Bites when a check is added without a deliberately bad car in this file."""
    covered = set(BAD_FRONT) | {"topology.mobility", "vehicle.roll_stiffness_split", "vehicle.roll_gradient",
                                "vehicle.symmetry"}
    assert set(CHECKS) == covered, set(CHECKS) ^ covered


def test_thresholds_presets_overrides_and_errors(tmp_path):
    fs, road = load_thresholds("fs"), load_thresholds("road")
    assert fs.range("kpi_deg") != road.range("kpi_deg") and fs.sources["kpi_deg"] == "fs"
    p = tmp_path / "t.yaml"
    p.write_text(yaml.safe_dump({"preset": "club_race", "caster_deg": [0.0, 20.0]}))
    t = load_thresholds(None, p)
    assert t.preset == "club_race" and t.range("caster_deg") == (0.0, 20.0) and t.sources["caster_deg"] == str(p)
    with pytest.raises(ThresholdError, match="unknown threshold keys"):
        load_thresholds("fs", {"castor_deg": [0, 1]})
    with pytest.raises(ThresholdError, match="unknown threshold preset"):
        load_thresholds("rally")
    # the same car is clean on fs, but the road preset's ±70 mm of travel is beyond what this FS corner can do
    rep = diagnose_file(_front(), preset="road", only=["damper.stroke"])
    assert any(f.id == "damper.stroke" for f in rep.findings) and rep.meta["preset"] == "road"
    assert diagnose_file(_front()).meta["preset"] == "fs"              # from vehicle.category


def test_report_formats_and_load_errors(tmp_path):
    rep = diagnose_file(_front(BAD_FRONT["steering.bump_steer"][0]), only=["steering.bump_steer", "geometry.kpi"])
    assert isinstance(rep, Report) and rep.worst == "critical"
    s = json.dumps(rep.to_dict(), allow_nan=False)
    assert "steering.bump_steer" in s and "CRITICAL" in rep.table() and "Usual remedies" in rep.to_markdown()
    bad = tmp_path / "bad.yaml"
    bad.write_text("schema: suspkin.hardpoints/1\nconventions: {frame: ISO8855, units: mm, origin: g}\ncorners: []\n")
    r = diagnose_path(bad)
    assert r.worst == "critical" and r.findings[0].id == "input.load"
    r = diagnose_path(tmp_path / "missing.yaml")
    assert r.findings[0].id == "input.load"
    assert math.isfinite(rep.findings[0].measured) and np.isfinite(rep.meta["time_s"])


def test_every_topology_example_can_be_checked():
    """The checker runs on every corner and axle example without an unexpected 'check could not run'."""
    for name in sorted(os.listdir(EX)):
        if not name.endswith(".yaml"):
            continue
        rep = diagnose_path(os.path.join(EX, name))
        assert not [f for f in rep.findings if "could not run" in f.title], (name, rep.table())
        assert rep.evaluated
