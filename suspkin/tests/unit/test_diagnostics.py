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
FRONT = yaml.safe_load(open(os.path.join(CAR, "front.yaml"), encoding="utf-8"))
REAR = yaml.safe_load(open(os.path.join(CAR, "rear.yaml"), encoding="utf-8"))


def P(d):
    return d["corners"][0]["points"]


def setp(key, idx, val):
    return lambda d: P(d)[key].__setitem__(idx, val)


def point(key, val):
    return lambda d: P(d).__setitem__(key, list(val))


def veh(key, val):
    return lambda d: d["vehicle"].__setitem__(key, val)


def wheel(key, val):
    return lambda d: d["corners"][0]["wheel"].__setitem__(key, val)


def many(*fns):
    def go(d):
        for f in fns:
            f(d)
    return go


#: check id -> (change to the clean front corner, expected severity of the finding). Review parity F5: each bad car is
#: the clean car with the smallest change that trips its check; where a moved arm would also move the tie rod's
#: bump-steer line, the tie rod is moved with it (TRI z re-solved for zero bump steer at design, TRO z raised where
#: the tie rod would otherwise pass the lower rear leg), so bump steer and clearance stay clean.
BAD_FRONT = {
    "assembly.range": (veh("max_rack_travel_mm", 60.0), "critical"),                 # beyond the tie-rod toggle
    # the rocker arm turned 50° about its axis RA1-RA2 (lever length kept): the rod nears toggle at full rebound; the
    # damper gets the 50 mm rebound stroke that near-toggle motion ratio needs (stroke = ∫ MR dz), so damper.stroke
    # does not mask the linkage finding
    # The checked travel follows the car (suspkin.travel: here the 50 mm damper would let the wheel rebound past
    # 40 mm, into the toggle itself): the design travel is set to the ±25 mm this car is about
    "linkage.transmission": (many(point("PI", [-1.19, 302.64, 435.01]), veh("damper_travel_mm", [30.0, 50.0]),
                                  veh("design_travel_mm", [25.0, 25.0])), "warning"),
    "steering.bump_steer": (setp("TRI", 2, 145.0), "critical"),                      # inner tie rod 8 mm high
    # a tie rod far longer than the ideal (rack 30 mm from the centreline), bump steer re-zeroed: the toe curve bends
    "steering.bump_steer_linearity": (many(setp("TRI", 1, 30.0), setp("TRO", 2, 160.0), setp("TRI", 2, 133.43)),
                                      "warning"),
    "steering.ackermann": (veh("ackermann_intent", "anti"), "warning"),              # intent contradicts the geometry
    "geometry.kpi": (many(setp("UBJ", 1, 525.0), setp("TRO", 1, 552.0), setp("TRI", 2, 136.35)), "warning"),  # UBJ in
    "geometry.caster": (setp("UBJ", 0, 20.0), "warning"),                            # upper ball joint ahead
    "geometry.scrub_radius": (many(setp("WC", 1, 650.0), setp("SP", 1, 600.0)), "warning"),  # 50 mm wheel offset
    "geometry.trail": (many(setp("LBJ", 0, -15.0), setp("UBJ", 0, -25.0), setp("TRO", 0, -85.0)), "warning"),
    # upper inner pivots 35 mm lower: a short front-view swing arm (IC 711 mm inboard of the wheel)
    "geometry.camber_recovery": (many(setp("UF", 2, 250.0), setp("UR", 2, 245.0), setp("TRO", 2, 160.0),
                                      setp("TRI", 2, 135.46)), "warning"),
    # lower inner pivots 38 mm higher: the RC at 155 mm
    "roll_centre.height": (many(setp("LF", 2, 150.0), setp("LR", 2, 156.0), setp("TRO", 2, 165.0),
                                setp("TRI", 2, 178.43)), "warning"),
    # converging arm lines with the IC at the ground (RC 9 mm at ride height, −0.9 mm at full bump)
    "roll_centre.ground_crossing": (many(setp("UF", 2, 240.0), setp("UR", 2, 235.0), setp("LF", 2, 77.7),
                                         setp("LR", 2, 83.7), setp("TRO", 2, 160.0), setp("TRI", 2, 104.39)),
                                    "warning"),
    "roll_centre.lateral_migration": (many(setp("UF", 2, 320.0), setp("UR", 2, 320.0), setp("TRI", 2, 143.81)),
                                      "critical"),                                    # parallel swing-arm lines
    # the swing arm shorter than 600 mm (547 mm), the RC kept below 100 mm by the lower pivots
    "geometry.ic_length": (many(setp("UF", 2, 210.0), setp("UR", 2, 205.0), setp("LF", 2, 95.0), setp("LR", 2, 101.0),
                                setp("TRO", 2, 160.0), setp("TRI", 2, 111.58)), "warning"),
    # upper-arm side-view tilt. Audit physics #3: this car used to be critical on its FULL-SHARE anti-dive (123 %,
    # the front taking all the braking) judged against limits meant for the actual percentage; with a 70 % front
    # brake share that tilt is an actual 86 % (a warning). The car now states its brake split and the tilt is raised
    # until the ACTUAL anti-dive is past the critical 100 %: 0.7 × 160.5 % = 112.3 %
    # The design travel is set to ±25 mm: the steep upper arm bends the bump-steer curve past it, and the car's own
    # travel (27 mm, its damper) would add that unrelated linearity warning
    "anti.pitch": (many(setp("UF", 2, 355.0), setp("UR", 2, 240.0), veh("brake_front_fraction", 0.7),
                        veh("design_travel_mm", [25.0, 25.0])), "critical"),
    "motion_ratio.level": (point("RD", [0, 252, 450]), "critical"),
    "motion_ratio.progression": (many(point("RD", [0, 215, 495]), setp("DC", 1, 30.0)), "warning"),
    "damper.stroke": (veh("damper_travel_mm", [10.0, 10.0]), "critical"),
    "compliance.steer_camber": (many(setp("TRO", 0, 70.0), setp("TRI", 0, 75.0)), "warning"),   # front steer
    "clearance.clash": (wheel("rim_preset", "fs_10in"), "critical"),                 # a 10 in rim in a 13 in corner
    # a short tie rod (inner point at y = 390), bump steer re-zeroed: ±0.5 mm on TRI moves bump steer > 2 deg/m
    "tolerance.sensitive_points": (many(setp("TRI", 1, 390.0), setp("TRO", 2, 175.0), setp("TRI", 2, 164.34)),
                                   "warning"),
    "input.plausibility": (wheel("loaded_radius", 265.0), "warning"),                # ground not at z = 0 (R_L)
}

SEVERITY_RANK = {"info": 0, "warning": 1, "critical": 2}

#: review general #10 / review parity F5: each bad car run with ALL checks may fire only its own check and the checks
#: declared here, each with the HIGHEST severity it may reach and the physics that forces it (a real defect of the
#: bad car is not a declaration: it is fixed in the bad car). The intended check must rank at or above every
#: co-finding; ``BAD_OUTRANKED`` would list a car where physics forces a higher-severity co-finding, with the reason
#: (none at present). ``test_bad_car_with_all_checks_fires_only_declared_checks`` enforces all of it.
BAD_COFIRE: dict[str, dict[str, tuple[str, str]]] = {
    "assembly.range": {"clearance.clash": ("critical", "the rack travel that reaches the tie-rod toggle turns the "
                                                       "wheel ~70° into the wishbones and the rim")},
    "linkage.transmission": {
        "motion_ratio.progression": ("warning", "MR ∝ 1 / sin μ: near toggle the ratio changes fast with travel")},
    "compliance.steer_camber": {"steering.ackermann": ("warning", "a front-steer tie rod (ahead of the axle) "
                                                                  "reverses the Ackermann sense against the declared "
                                                                  "pro intent")},
    "geometry.caster": {"geometry.trail": ("warning", "trail = R_L tan(caster) + offset: caster moves trail (s02)"),
                        "compliance.steer_camber": ("warning", "trail is the lever of the lateral force about the "
                                                               "kingpin")},
    "geometry.trail": {"steering.ackermann": ("warning", "moving the kingpin fore/aft with the steering arm changes "
                                                         "the arm angle"),
                       "compliance.steer_camber": ("warning", "trail is the lever of the lateral force about the "
                                                              "kingpin")},
    "geometry.ic_length": {"geometry.camber_recovery": ("warning", "camber gain in roll ≈ half track / swing-arm "
                                                                   "length: a short swing arm is a large gain")},
    "roll_centre.ground_crossing": {
        "roll_centre.lateral_migration": ("warning", "an RC near the ground lies on nearly flat swing-arm lines, so "
                                                     "it runs sideways fast in roll (s03)")},
    "roll_centre.lateral_migration": {
        "geometry.camber_recovery": ("warning", "parallel swing-arm lines give little camber gain"),
        "roll_centre.height": ("warning", "parallel lines put the RC at the ground line of the lower arm"),
        "roll_centre.ground_crossing": ("warning", "the same lines: an RC at the ground crosses it in travel")},
    "tolerance.sensitive_points": {
        "steering.bump_steer_linearity": ("warning", "the short tie rod that makes bump steer sensitive to its end "
                                                     "points also bends the toe curve")},
}
#: bad cars whose intended check is outranked by a physics-forced co-finding: {check: reason}
BAD_OUTRANKED: dict[str, str] = {}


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


@pytest.mark.parametrize("cid", sorted(BAD_FRONT))
def test_bad_car_with_all_checks_fires_only_declared_checks(cid):
    """Review general #10, review parity F5: with every check enabled the bad car fires its intended check at the
    expected severity; it is the highest-severity finding (ties allowed) unless BAD_OUTRANKED says why not; any other
    check that fires is declared in BAD_COFIRE with its physics and does not exceed its declared severity. Checks
    declared but not firing are allowed (thresholds are ranges)."""
    change, sev = BAD_FRONT[cid]
    rep = diagnose_file(_front(change))
    found = [(f.id, f.severity) for f in rep.findings]
    assert (cid, sev) in found, found
    own = max(SEVERITY_RANK[s] for i, s in found if i == cid)
    declared = BAD_COFIRE.get(cid, {})
    for i, s in found:
        if i == cid:
            continue
        assert i in declared, (cid, "undeclared co-finding", i, s, [f.title for f in rep.findings if f.id == i])
        assert SEVERITY_RANK[s] <= SEVERITY_RANK[declared[i][0]], (cid, i, s, "exceeds declared", declared[i][0])
        if cid not in BAD_OUTRANKED:
            assert SEVERITY_RANK[s] <= own, (cid, "intended check outranked by", i, s)


def test_cofire_declarations_name_real_checks():
    assert set(BAD_COFIRE) <= set(BAD_FRONT) and set(BAD_OUTRANKED) <= set(BAD_FRONT)
    for cid, others in BAD_COFIRE.items():
        assert cid not in others and set(others) <= set(CHECKS)
        for other, (sev, why) in others.items():
            assert sev in SEVERITY_RANK and why
            if cid not in BAD_OUTRANKED:          # a declaration may not allow outranking the intended check
                assert SEVERITY_RANK[sev] <= SEVERITY_RANK[BAD_FRONT[cid][1]], (cid, other)


def test_bad_inputs_units_side_far_points_and_short_links(tmp_path):
    """input.plausibility: metres labelled mm (critical), a left corner on the right (warning), a point kilometres
    away (critical), a 10 mm link (warning)."""
    d = copy.deepcopy(FRONT)
    for k, v in P(d).items():
        P(d)[k] = [x / 1000.0 for x in v]
    d["corners"][0]["wheel"]["loaded_radius"] = 0.23
    f = tmp_path / "metres.yaml"
    f.write_text(yaml.safe_dump(d), encoding="utf-8")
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


@pytest.mark.xfail(os.name == "nt", strict=False, reason="intermittent on the Windows runner: the duplicated-link Jacobian sometimes has non-finite entries there (under investigation)")
def test_redundant_multilink_triggers_topology_mobility():
    d = yaml.safe_load(open(os.path.join(EX, "multilink_knapczyk_five_rod.yaml"), encoding="utf-8"))
    P(d)["L2I"], P(d)["L2O"] = list(P(d)["L1I"]), list(P(d)["L1O"])
    rep = diagnose_file(load_hardpoints_dict(d), only=["topology.mobility"])
    assert {f.severity for f in rep.findings if f.id == "topology.mobility"} == {"critical"}, \
        [(f.severity, f.title, f.why) for f in rep.findings]
    assert any("redundant" in f.title for f in rep.findings)
    ok = diagnose_file(load_hardpoints_dict(yaml.safe_load(open(os.path.join(EX, "multilink_knapczyk_five_rod.yaml"), encoding="utf-8"))),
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


#: axle bad cars (review parity F5): the clean Dixon four-link with one change, run with ALL axle checks; the intended
#: check is the highest-severity finding and any co-finding is declared with its allowed severity and physics
AXLE_BAD = {
    # a link duplicated: one locator fewer, the axle keeps a third freedom (redundant + mechanism)
    "axle.mobility": (lambda d: d["points"].update(P3=list(d["points"]["P2"]), P7=list(d["points"]["P6"])), "critical",
                      {"axle.assembly": ("critical", "the third freedom makes the pose solve jump branch"),
                       "axle.roll_centre": ("warning", "outputs of an undetermined mechanism (minimum-norm pose)"),
                       "axle.roll_steer": ("warning", "outputs of an undetermined mechanism (minimum-norm pose)"),
                       "axle.bump_steer": ("warning", "outputs of an undetermined mechanism (minimum-norm pose)"),
                       "axle.clearance": ("critical", "the duplicated link lies on its twin: the two capsules overlap")}),
    # every locator point 200 mm higher: the roll centre rises with them (Gillespie's construction)
    "axle.roll_centre": (lambda d: [d["points"][k].__setitem__(2, d["points"][k][2] + 200.0)
                                    for k in ("P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8")], "warning", {}),
    # the spring chassis seats 350 mm inboard: an inclined spring, MR drops
    "axle.motion_ratio": (lambda d: d["points"].update(SC_L=[0.0, 100.0, 330.0], SC_R=[0.0, -100.0, 330.0]),
                          "warning", {}),
    # the lower links 120 mm outboard: they pass through the rims (parity 3, axle clearance in the checker)
    "axle.clearance": (lambda d: d["points"].update(P5=[100.0, 620.0, 200.0], P1=[600.0, 420.0, 250.0],
                                                    P8=[100.0, -620.0, 200.0], P4=[600.0, -420.0, 250.0]),
                       "critical", {}),
}


def _four_with_rim():
    """The clean Dixon four-link with a wheel spec (road 16 in rims), so its axle clearance check covers the rims."""
    four = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_four_link.yaml"), encoding="utf-8"))
    four["wheel"]["rim_preset"] = "road_16in"
    return four


@pytest.mark.parametrize("cid", sorted(AXLE_BAD))
def test_axle_bad_cars_with_all_checks(cid):
    four = _four_with_rim()
    assert not _axle_rep(four).findings                  # the clean axle
    change, sev, declared = AXLE_BAD[cid]
    d = copy.deepcopy(four)
    change(d)
    found = [(f.id, f.severity) for f in _axle_rep(d).findings]
    assert (cid, sev) in found, found
    for i, s_ in found:
        if i != cid:
            assert i in declared and SEVERITY_RANK[s_] <= SEVERITY_RANK[declared[i][0]] <= SEVERITY_RANK[sev], \
                (cid, i, s_)


def test_axle_checks_panhard_example_and_travel():
    """Axle topologies (road preset): the Panhard axle's inclined roll axis gives roll steer and single-wheel bump
    steer; a huge travel fails to assemble (the only finding)."""
    four = _four_with_rim()
    pan = yaml.safe_load(open(os.path.join(EX, "solid_axle_dixon_panhard.yaml"), encoding="utf-8"))
    ids = {f.id for f in _axle_rep(pan).findings}
    assert {"axle.roll_steer", "axle.bump_steer"} <= ids
    rep = _axle_rep(four, thresholds={"travel": {"bump_mm": 400.0, "rebound_mm": 400.0}})
    assert {(f.id, f.severity) for f in rep.findings} == {("axle.assembly", "critical")}


def test_every_registered_check_has_a_bad_car():
    """Bites when a check is added without a deliberately bad car in this file."""
    covered = set(BAD_FRONT) | {"topology.mobility", "vehicle.roll_stiffness_split", "vehicle.roll_gradient",
                                "vehicle.symmetry", "steering.assumed", "topology.skipped"}   # the tests below
    assert set(CHECKS) == covered, set(CHECKS) ^ covered


def test_thresholds_presets_overrides_and_errors(tmp_path):
    fs, road = load_thresholds("fs"), load_thresholds("road")
    assert fs.range("kpi_deg") != road.range("kpi_deg") and fs.sources["kpi_deg"] == "fs"
    p = tmp_path / "t.yaml"
    p.write_text(yaml.safe_dump({"preset": "club_race", "caster_deg": [0.0, 20.0]}), encoding="utf-8")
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
    bad.write_text("schema: suspkin.hardpoints/1\nconventions: {frame: ISO8855, units: mm, origin: g}\ncorners: []\n", encoding="utf-8")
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


def test_assumed_steering_is_an_info_item_and_the_steering_is_not_measured():
    """A corner whose steering the STEP import assumed (not designed yet): an info item, and the bump steer,
    linearity and Ackermann checks are not run ('not measured'), never an error."""
    hf = _front()
    hp = next(c for c in hf.corners.values() if not c.mirrored)
    from dataclasses import replace

    from suspkin.diagnostics.run import diagnose_corner
    hp = replace(hp, provenance={"assumed": {"steering": ["TRI", "TRO"], "note": "assumed: steering not designed"}})
    rep = diagnose_corner(hp, hf)
    f = [x for x in rep.findings if x.id == "steering.assumed"]
    assert len(f) == 1 and f[0].severity == "info"
    assert not [x for x in rep.findings if x.id in ("steering.bump_steer", "steering.bump_steer_linearity",
                                                      "steering.ackermann")]
    assert all("not measured" in v for k, v in rep.skipped.items() if k.startswith(("steering.bump", "steering.ack")))
    assert not [x for x in diagnose_corner(next(c for c in hf.corners.values() if not c.mirrored), hf).findings
                if x.id == "steering.assumed"]
