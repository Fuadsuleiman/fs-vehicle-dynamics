"""Regression tests of the alignment review (docs/alignment.md): a pushrod on the upper wishbone under shims and caster
spacers, per-axle vehicle data in the checker, the project's car data over the files', car data validation and
rollback, the travel's unknown sides and the bump stop, the active setup in every run, asymmetric setups, the adjuster
declaration merge, setting ranges, target brackets, Compare following the car."""
import copy
import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.alignment.adjust import AlignmentError, adjust_corner, corner_readouts, solve_targets, upper_joint_on_arm
from suspkin.alignment.apply import left_corner, project_files
from suspkin.alignment.schema import axle_adjusters
from suspkin.app.project import load_project
from suspkin.model.hardpoints import load_hardpoints, load_hardpoints_dict
from suspkin.server.alignment import act
from suspkin.server.cardata import set_car_data
from suspkin.server.session import Session, SessionError, examples
from suspkin.travel import axle_travel, axle_vehicle, vehicle_axle_travel

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"
FS = {"bump_mm": 25.0, "rebound_mm": 25.0}


def team_id() -> str:
    return next(k for k in examples() if not k.startswith("generic"))


def team_files() -> dict[str, Path]:
    return load_project(examples()[team_id()]["path"]).corners


def copy_car(folder: Path, vehicle: dict | None = None, front_vehicle: dict | None = None,
             rear_vehicle: dict | None = None) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for ax, extra in (("front", front_vehicle), ("rear", rear_vehicle)):
        doc = yaml.safe_load((GENERIC / f"{ax}.yaml").read_text())
        doc["vehicle"].update(extra or {})
        (folder / f"{ax}.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
    (folder / "project.yaml").write_text(yaml.safe_dump({"schema": "suspkin.project/1", "schema_version": 1,
                                                         "name": "copy", "corners": {"front": "front.yaml",
                                                                                     "rear": "rear.yaml"},
                                                         "vehicle": dict(vehicle or {})}))
    return folder / "project.yaml"


def d(P, a, b):
    return float(np.linalg.norm(np.asarray(P[a], float) - np.asarray(P[b], float)))


# ------------------------------------------------------------------ 1. a pushrod on the upper wishbone
@pytest.mark.parametrize("axle", ["front", "rear"])
@pytest.mark.parametrize("sett", [{"camber_shim_mm": 2.0}, {"camber_shim_mm": -1.5}, {"caster_mm": 4.0},
                                  {"camber_shim_mm": 1.0, "caster_mm": -2.0}])
def test_a_rod_on_the_upper_wishbone_stays_on_the_arm(axle, sett):
    hp = left_corner(load_hardpoints(team_files()[axle]))
    assert hp.topology.rod.attach == "upper_wishbone"
    P0 = {k: np.asarray(v, float) for k, v in hp.points.items()}
    adj = axle_adjusters({"adjusters": {axle: {"caster": {"spacer_mm": 2.0}}}}, axle)
    res = adjust_corner(hp, adj, sett)
    P = res.points
    b = upper_joint_on_arm(hp, adj, sett)              # the ball joint on the arm, CAD pose of the arm
    c = sett.get("caster_mm", 0.0)
    e = P0["UR"] - P0["UF"]
    fwd = (e if e[0] >= 0 else -e) / np.linalg.norm(e)
    arm = {"UF": P0["UF"] + c * fwd, "UR": P0["UR"] + c * fwd, "UBJ": b, "PO": P0["PO"] + c * fwd}
    # hand rigid-body check: the upper arm (pivots, ball joint, pushrod pickup) keeps its shape around the new ball
    # joint place; every other body keeps every length; the damper and the rack are held
    for a_, b_ in (("PO", "UF"), ("PO", "UR"), ("PO", "UBJ"), ("UBJ", "UF"), ("UBJ", "UR")):
        assert d(P, a_, b_) == pytest.approx(d(arm, a_, b_), abs=1e-7), (a_, b_)
    for a_, b_ in (("LBJ", "UBJ"), ("LBJ", "TRO"), ("UBJ", "TRO"), ("WC", "SP"), ("LBJ", "WC"), ("TRO", "TRI"),
                   ("PO", "PI"), ("RD", "DC"), ("LBJ", "LF"), ("LBJ", "LR"), ("PI", "RA1"), ("PI", "RA2"), ("RD", "PI")):
        assert d(P, a_, b_) == pytest.approx(d(P0, a_, b_), abs=1e-7), (a_, b_)
    for k in ("UF", "UR"):
        assert np.allclose(P[k], arm[k], atol=1e-12)


def test_shims_on_an_upper_wishbone_pushrod_raise_the_car():
    """The review's numbers (an independent rigid-arm solve): +2 mm of shims on the team car's front give +0.446 mm of
    ride height (the pushrod pickup no longer dragged by the ball joint, which gave -0.73 mm)."""
    hp = left_corner(load_hardpoints(team_files()["front"]))
    adj = axle_adjusters({}, "front")
    base = corner_readouts(hp, base=hp)
    r = adjust_corner(hp, adj, {"camber_shim_mm": 2.0}).readouts
    assert r["ride_height_mm"] == pytest.approx(0.446, abs=0.005)
    rear = left_corner(load_hardpoints(team_files()["rear"]))
    rb = corner_readouts(rear, base=rear)
    rr = adjust_corner(rear, axle_adjusters({}, "rear"), {"camber_shim_mm": 2.0}).readouts
    assert rr["camber_deg"] - rb["camber_deg"] == pytest.approx(0.441, abs=0.005)
    assert rr["ride_height_mm"] == pytest.approx(0.291, abs=0.005)
    assert base["damper_length_mm"] == pytest.approx(r["damper_length_mm"], abs=1e-8)


# ------------------------------------------------------------------ 2. each corner its own file's vehicle block
@pytest.mark.parametrize("short", ["front", "rear"])
def test_the_checker_takes_each_axles_own_damper(short):
    from suspkin.diagnostics.run import diagnose_vehicle
    docs = {ax: yaml.safe_load((GENERIC / f"{ax}.yaml").read_text()) for ax in ("front", "rear")}
    docs[short]["vehicle"]["damper_travel_mm"] = [12.0, 12.0]
    other = "rear" if short == "front" else "front"
    docs[other]["vehicle"]["damper_travel_mm"] = [30.0, 30.0]
    hf = {ax: load_hardpoints_dict(docs[ax], str(GENERIC / f"{ax}.yaml")) for ax in docs}
    rep = diagnose_vehicle(hf["front"], hf["rear"], "fs", only=["damper.stroke"])
    corners = {f.where["corner"] for f in rep.findings if f.id == "damper.stroke"}
    assert corners == {"FL" if short == "front" else "RL"}
    t = vehicle_axle_travel(hf[short], {}, short, FS)
    f = next(x for x in rep.findings if "bump travel" in x.title)
    assert f.measured == pytest.approx(t.bump.value_mm, abs=1e-6)


def test_a_project_per_axle_value_never_hides_the_other_axles_file_value():
    v = axle_vehicle({"bump_stop_gap_mm": 8.0, "spring_rate_N_per_mm": 40.0},
                     {"bump_stop_gap_mm": {"front": 5.0}, "spring_rate_front": 30.0}, "rear")
    assert v["bump_stop_gap_mm"] == 8.0 and v["spring_rate_N_per_mm"] == 40.0
    v = axle_vehicle({"bump_stop_gap_mm": 8.0}, {"bump_stop_gap_mm": {"front": 5.0}, "spring_rate_front": 30.0},
                     "front")
    assert v["bump_stop_gap_mm"] == 5.0 and v["spring_rate_N_per_mm"] == 30.0
    # the other file: car-level values only, never its springs or dampers
    v = axle_vehicle({}, {}, "rear", {"cg_height_mm": 280.0, "spring_rate_N_per_mm": 45.0,
                                      "damper_travel_mm": [30, 30]})
    assert v == {"cg_height_mm": 280.0}


# ------------------------------------------------------------------ 3. the project's damper data as a group
def test_project_damper_stroke_beats_the_files_damper_travel():
    s = Session()
    s.open(example=team_id())
    before = s.travel("front")["fs"]
    set_car_data(s, {"damper_stroke_mm.front": 40.0, "damper_compressed_at_design_mm.front": 30.0})
    t = s.travel("front")["fs"]
    assert t["bump"]["value_mm"] < 10.0 < before["bump"]["value_mm"]        # 10 mm of bump left at the damper
    assert any("project car data" in n and "stroke 40 mm, 30 mm compressed" in n for n in t["notes"])
    assert any("hardpoint file" in n for n in s.travel("rear")["fs"]["notes"])
    hp = left_corner(s.cad_file("front"))
    hand = axle_travel(hp, {"damper_travel_mm": [10.0, 30.0]}, "front", FS)
    assert t["range"] == pytest.approx(list(hand.range()), abs=1e-6)


# ------------------------------------------------------------------ 4. the project's spring rates everywhere
def test_car_data_spring_rates_reach_the_checker():
    s = Session()
    s.open(example="generic_fs_car")
    r0 = s.check("fs")
    assert not [f for f in r0["findings"] if f["id"].startswith("vehicle.roll")]
    set_car_data(s, {"spring_rate_front": 1.0, "spring_rate_rear": 1.0})
    assert s.edited("front").vehicle_value("spring_rate_N_per_mm") == 1.0
    r1 = s.check("fs")
    assert [f for f in r1["findings"] if f["id"] == "vehicle.roll_gradient" and f["severity"] == "critical"]
    from suspkin.diagnostics.context import CornerContext
    from suspkin.diagnostics.thresholds import load_thresholds
    hf = s.files["rear"]
    ctx = CornerContext(left_corner(hf), load_thresholds("fs"), hf, "rear", dict(s.project.vehicle))
    assert ctx.vnum("spring_rate_N_per_mm") == 1.0                         # the compliance check's spring


def test_loads_use_the_projects_spring_rate(tmp_path, monkeypatch):
    import suspkin.forces.cases as cases
    pp = copy_car(tmp_path / "car", {"spring_rate_front": 33.0})
    seen = {}
    orig = cases.axle_from_file

    def spy(hf, spring_rate=None, *a, **k):
        seen[hf.axle] = spring_rate
        return orig(hf, spring_rate, *a, **k)
    monkeypatch.setattr(cases, "axle_from_file", spy)
    doc = yaml.safe_load(pp.read_text())
    shutil.copy(ROOT / "data" / "examples" / "generic_fs_car" / "front.yaml", tmp_path / "car" / "unused.yaml")
    from suspkin.app.runs import LoadsRequest, run_loads
    lc = sorted((ROOT / "studies").glob("*loads*.yaml"))
    if not lc:
        pytest.skip("no load-case file bundled")
    doc["load_cases"] = {"lc": str(lc[0])}
    pp.write_text(yaml.safe_dump(doc))
    try:
        run_loads(load_project(pp), LoadsRequest(cases="lc"))
    except Exception:  # noqa: BLE001 - the case file may not fit this car; the axles are built first
        pass
    assert seen.get("front") == 33.0 and seen.get("rear") is None


# ------------------------------------------------------------------ 5. car data validation and rollback
def test_bad_car_data_is_refused_and_never_wedges_the_session(tmp_path):
    from suspkin.app.saving import save_kinematics
    pp = copy_car(tmp_path / "car")
    s = Session()
    s.open(str(pp))
    with pytest.raises(SessionError, match=r"did you mean 0\.65\?"):
        set_car_data(s, {"brake_front_fraction": 65.0})
    assert s.project.vehicle == {} and not s.project_dirty
    s.describe()
    for vals, msg in (({"mass_kg": -5.0}, "positive"), ({"spring_rate_front": -3.0}, "positive"),
                      ({"front_weight_fraction": 47.0}, "did you mean 0.47"),
                      ({"damper_compressed_at_design_mm.front": 80.0, "damper_stroke_mm.front": 50.0}, "more than"),
                      ({"design_travel_mm.front": [-5.0, 20.0]}, "invalid value")):
        with pytest.raises(SessionError, match=msg):
            set_car_data(s, vals)
    r = set_car_data(s, {"cg_height_mm": 0.28})
    assert "metres" in r["warnings"][0]
    set_car_data(s, {"brake_front_fraction": 0.6, "cg_height_mm": 280.0})
    save_kinematics(s)
    s2 = Session()
    s2.open(str(pp))
    assert s2.project.vehicle == {"brake_front_fraction": 0.6, "cg_height_mm": 280.0}


def test_a_failure_while_describing_rolls_the_car_data_back(tmp_path, monkeypatch):
    s = Session()
    s.open(str(copy_car(tmp_path / "car")))
    import suspkin.server.cardata as cd
    monkeypatch.setattr(cd, "car_data_state", lambda s_: (_ for _ in ()).throw(RuntimeError("boom")))
    with pytest.raises(SessionError, match="boom"):
        set_car_data(s, {"mass_kg": 270.0})
    assert s.project.vehicle == {} and not s.project_dirty


# ------------------------------------------------------------------ 6. the travel's unknown sides and the bump stop
def test_a_bump_stop_alone_leaves_both_ends_at_the_preset_and_is_reported():
    hp = left_corner(load_hardpoints(GENERIC / "front.yaml"))
    t = axle_travel(hp, {"bump_stop_gap_mm": 20.0}, "front", FS)
    assert (t.bump.source, t.rebound.source) == ("preset", "preset") and t.range() == (-25.0, 25.0)
    assert not t.known and t.bump_stop_mm == pytest.approx(18.0, abs=0.1)
    assert any("bump stop engages at 18.0 mm" in n for n in t.notes)


def test_a_one_sided_damper_and_a_damper_beyond_the_search():
    hp = left_corner(load_hardpoints(GENERIC / "front.yaml"))
    # the damper does not end the rebound: never the linkage's 89 mm or the search horizon, the preset, said so
    t = axle_travel(hp, {"damper_travel_mm": [30.0, 400.0]}, "front", FS)
    assert t.bump.source == "damper" and t.rebound.source == "preset" and t.rebound.value_mm == 25.0
    assert t.known_sides == ("bump",) and not t.known
    assert any(n.startswith("rebound: the damper does not end") for n in t.notes)
    # capped by the linkage when the preset reaches past it
    t = axle_travel(hp, {"damper_travel_mm": [400.0, 30.0]}, "front", {"bump_mm": 70.0, "rebound_mm": 70.0})
    assert t.bump.source == "linkage" and t.bump.value_mm < 70.0


def test_bump_stop_reported_by_the_checker_and_the_sweep_placards_use_the_same_source():
    from suspkin.diagnostics.run import diagnose_file
    from suspkin.sweeps import _damper_limits
    doc = yaml.safe_load((GENERIC / "front.yaml").read_text())
    doc["vehicle"].pop("damper_travel_mm")
    doc["vehicle"].update({"damper_stroke_mm": 50.0, "damper_compressed_at_design_mm": 20.0,
                           "bump_stop_gap_mm": 12.0})
    hf = load_hardpoints_dict(doc, str(GENERIC / "front.yaml"))
    assert _damper_limits(hf) == (30.0, 20.0)
    rep = diagnose_file(hf, "fs", only=["damper.stroke"])
    f = [x for x in rep.findings if "bump stop" in x.title]
    assert f and f[0].severity == "info"


def test_the_dynamics_stops_follow_the_projects_damper(tmp_path):
    from suspkin.dynamics.setup import _car_values
    pp = copy_car(tmp_path / "car", {"damper_stroke_mm": {"front": 50.0}, "damper_compressed_at_design_mm":
                                     {"front": 20.0}, "bump_stop_gap_mm": {"front": 9.0}})
    p = load_project(pp)
    v = _car_values(p.corners["front"], p.corners["rear"], p.vehicle)
    assert v["stops"]["front"]["bump_gap_mm"] == 9.0 and v["stops"]["front"]["droop_gap_mm"] == 20.0
    assert v["stops"]["rear"]["droop_gap_mm"] == 30.0                  # the rear file's own damper_travel_mm


# ------------------------------------------------------------------ 7. the active setup in every run
def _aligned_project(tmp_path: Path) -> Path:
    pp = copy_car(tmp_path / "car")
    doc = yaml.safe_load(pp.read_text())
    doc["alignment"] = {"active": "wet", "setups": {"baseline": {}, "wet": {"front": {"camber_shim_mm": -2.0}}}}
    pp.write_text(yaml.safe_dump(doc))
    return pp


def test_a_simulation_setup_of_an_aligned_project_runs_its_geometry(tmp_path):
    from suspkin.dynamics.setup import setup_for_car, setup_from_dict
    pp = _aligned_project(tmp_path)
    p = load_project(pp)
    raw = setup_for_car(p.corners["front"], p.corners["rear"], "copy", pp)
    st = setup_from_dict(raw, tmp_path, "t")
    want = project_files(p)["front"]
    got = left_corner(load_hardpoints(st.front_file))
    assert np.allclose(got.points["UBJ"], left_corner(want).points["UBJ"], atol=1e-5)
    assert not np.allclose(got.points["UBJ"], left_corner(load_hardpoints(p.corners["front"])).points["UBJ"])
    assert [Path(x).resolve() for x in st.car_key_files] == [Path(p.corners[a]).resolve() for a in ("front", "rear")]


def test_project_runs_use_the_active_setup(tmp_path):
    from suspkin.app.runs import ClearanceRequest, run_clearance
    from suspkin.clearance import clearance_sweep
    p = load_project(_aligned_project(tmp_path))
    res = run_clearance(p, ClearanceRequest(axle="front", bump=(-10.0, 10.0, 10.0), steer=None))
    want = clearance_sweep(project_files(p)["front"], None, (-10.0, 10.0, 10.0), None)
    cad = clearance_sweep(p.corners["front"], None, (-10.0, 10.0, 10.0), None)
    got = np.asarray(res.outputs["clearance.min_mm"], float)
    assert np.allclose(got, np.asarray(want.min_map(), float), equal_nan=True)
    assert not np.allclose(got, np.asarray(cad.min_map(), float), equal_nan=True)


def test_unsaved_car_data_reaches_the_simulation_snapshot(tmp_path):
    from suspkin.server.http import App
    pp = copy_car(tmp_path / "car")
    app = App("t")
    app.session.open(str(pp))
    set_car_data(app.session, {"spring_rate_front": 33.0, "mass_kg": 265.0})
    app.sim.setup()
    g = app.sim.describe()["geometry"]
    assert g["edited"] and "unsaved project data" in g["label"]
    raw, geo = app.sim._geometry_raw(app.sim.raw)
    snap = load_project(raw["car"]["project"])
    assert snap.vehicle["spring_rate_front"] == 33.0 and "alignment" not in snap.raw
    from suspkin.dynamics.setup import setup_from_dict
    st = setup_from_dict(raw, app.sim.base_dir, "t")
    assert st.get("springs.front.rate_N_per_mm") == 33.0 and st.get("mass.total_kg") == 265.0


# ------------------------------------------------------------------ 8. asymmetric setups
def test_an_unlinked_right_corner_is_refused_until_accepted(tmp_path):
    from suspkin.app.saving import save_kinematics
    from suspkin.diagnostics.run import diagnose_path
    from suspkin.server.http import App
    pp = copy_car(tmp_path / "car")
    app = App("t")
    s = app.session
    s.open(str(pp))
    act(s, {"action": "unlink", "corner": "FR"})
    act(s, {"action": "set", "corner": "FR", "settings": {"camber_shim_mm": 1.0}})
    m = s.describe()
    assert m["alignment"]["unlinked_right"] == ["FR"] and not m["alignment"]["symmetric"]
    with pytest.raises(SessionError, match="refused"):
        s.check("fs")
    app.sim.setup()
    with pytest.raises(SessionError, match="refused"):
        app.sim._geometry_raw(app.sim.raw)
    save_kinematics(s)
    rep = diagnose_path(pp, "fs")
    assert [f.id for f in rep.findings] == ["alignment.asymmetric"] and rep.findings[0].severity == "critical"
    act(s, {"action": "symmetric"})
    rep = s.check("fs")
    assert any(f["id"] == "alignment.symmetric_approximation" and f["severity"] == "info" for f in rep["findings"])
    raw, geo = app.sim._geometry_raw(app.sim.raw)
    assert "symmetric approximation" in app.sim.describe()["geometry"]["label"]
    save_kinematics(s)
    rep = diagnose_path(pp, "fs")
    assert "alignment.symmetric_approximation" in [f.id for f in rep.findings]
    assert "alignment: setup 'setup 1'" in rep.table() and "Alignment: setup" in rep.to_markdown()


# ------------------------------------------------------------------ 9-12
def test_the_adjusters_form_merges_into_the_declaration():
    s = Session()
    s.open(example="generic_fs_car")
    act(s, {"action": "adjusters", "axle": "front", "adjusters": {"camber_shim": {"range_mm": [-3.0, 3.0],
                                                                                  "axis": [0.0, 1.0, 0.0]}}})
    act(s, {"action": "adjusters", "axle": "front", "adjusters": {"camber_shim": {"shim_mm": 0.5}}})
    cs = s.alignment["adjusters"]["front"]["camber_shim"]
    assert cs == {"range_mm": [-3.0, 3.0], "axis": [0.0, 1.0, 0.0], "shim_mm": 0.5}
    act(s, {"action": "adjusters", "axle": "front", "adjusters": {"caster": {"spacer_mm": 2.0}}})
    act(s, {"action": "adjusters", "axle": "front", "adjusters": {"caster": None}})
    assert "caster" not in s.alignment["adjusters"]["front"]
    with pytest.raises(SessionError, match="outside the adjuster's range -3 to 3"):
        act(s, {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 3.5}})


def test_settings_outside_the_range_or_below_the_cad_stack_are_refused():
    from suspkin.server.http import App
    hp = left_corner(load_hardpoints(GENERIC / "front.yaml"))
    adj = axle_adjusters({"adjusters": {"front": {"camber_shim": {"stack_mm": 2.0}}}}, "front")
    with pytest.raises(AlignmentError, match="negative stack"):
        adjust_corner(hp, adj, {"camber_shim_mm": -3.0})
    with pytest.raises(AlignmentError, match="outside the adjuster's range"):
        adjust_corner(hp, adj, {"toe_turns": 9.0})
    adjust_corner(hp, adj, {"camber_shim_mm": -2.0})
    app = App("t")
    app.session.open(example="generic_fs_car")
    with pytest.raises(SessionError, match="outside the adjuster's range"):
        app._kin_alignment("front", "rod_turns", 12.0)


def test_a_reachable_target_is_found_when_a_range_end_does_not_assemble():
    hp = left_corner(load_hardpoints(GENERIC / "front.yaml"))
    b = corner_readouts(hp, base=hp)
    adj = axle_adjusters({"adjusters": {"front": {"camber_shim": {"range_mm": [-80, 80]},
                                                  "toe_link": {"range_turns": [-80, 80]}}}}, "front")
    with pytest.raises(AlignmentError):
        adjust_corner(hp, adj, {"toe_turns": 80.0})
    for tg in ({"camber_deg": b["camber_deg"] + 0.5}, {"toe_deg": 0.2}):
        r = solve_targets(hp, adj, {}, tg)
        k, v = next(iter(tg.items()))
        assert abs(adjust_corner(hp, adj, r["settings"]).readouts[k] - v) < 0.005


def test_compare_with_another_setup_follows_the_open_car():
    from suspkin.server.http import App
    app = App("t")
    s = app.session
    s.open(example="generic_fs_car")
    act(s, {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 1.0}})
    app.route("POST", "/api/compare/open", {"setup": "baseline"})
    ubj = [float(x) for x in left_corner(s.files["front"]).points["UBJ"]]
    s.edit("front", "UBJ", [ubj[0] + 3.0, ubj[1], ubj[2]])
    out = app.route("POST", "/api/compare/diff", {"preset": "fs", "checks": False})
    b_ubj = left_corner(app.compare.edited("front")).points["UBJ"]
    assert b_ubj[0] == pytest.approx(ubj[0] + 3.0)                  # B is the edited car with the baseline setup
    assert out["b"]["name"].endswith("setup 'baseline'")
