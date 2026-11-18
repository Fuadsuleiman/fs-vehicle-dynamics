"""Ride height and ground clearance (suspkin.ground, docs/clearance.md): the body pose from four wheel travels against
hand geometry and the vehicle solve, the envelope's travel limits, the FS Rules 2026 checks (red and amber), the load
cases, the project and workbook round trips, a CAD vertex picked from a synthetic STEP, the simulation's channels and
events, and the app's ride-height target."""
from __future__ import annotations

import copy
import math
import os

import numpy as np
import pytest
import yaml

from conftest import ROOT
from suspkin.app.project import load_project, project_from_dict
from suspkin.app.runs import project_vehicle
from suspkin.ground import spec as S
from suspkin.ground.analysis import analyse, car_geometry
from suspkin.ground.cardata import clearance_car_data
from suspkin.ground.envelope import CONDITIONS, corner_travel, envelope
from suspkin.model.hardpoints import load_hardpoints
from suspkin.travel import vehicle_axle_travel

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
PROJ = os.path.join(GEN, "project.yaml")
WING = [700.0, 350.0, 60.0]


@pytest.fixture(scope="module")
def car():
    p = load_project(PROJ)
    vm = project_vehicle(p)
    cd = clearance_car_data({"mass_kg": 280, "cg_height_mm": 280, "front_weight_fraction": 0.47},
                            {"front": 45.0, "rear": 45.0})
    return p, vm, car_geometry(vm, cd), cd


def _travel(p, vehicle=None):
    return {ax: vehicle_axle_travel(load_hardpoints(p.corners[ax]), vehicle if vehicle is not None else p.vehicle,
                                    ax).to_dict() for ax in ("front", "rear")}


def _spec(*pts, **kw):
    return S.parse_block({"points": [dict(p) for p in pts], **kw})


def _pt(pid, xyz, kind="chassis", name=None, **kw):
    return {"id": pid, "name": name or pid.replace("_", " "), "kind": kind, "xyz": list(xyz), **kw}


# ------------------------------------------------------------------------------------------------ geometry
def test_static_height_is_the_height_above_the_design_ground(car):
    _p, vm, g, _cd = car
    for r in ([0, 0, 40], WING, [-1550, -300, 75]):
        assert g.static_height(r) == pytest.approx(float(vm.n0 @ np.array(r, float) - vm.d0), abs=1e-12)
    sp = g.support_pose({k: 0.0 for k in ("FL", "FR", "RL", "RR")})
    assert sp.lifted is None and sp.height(WING) == pytest.approx(60.0, abs=1e-9)
    assert abs(sp.roll_deg) < 1e-9 and abs(sp.pitch_deg) < 1e-9 and abs(sp.heave_mm) < 1e-9


def test_dive_is_a_pitch_about_the_rear_contacts_by_hand(car):
    """Full dive (front wheels up b relative to the body, rear static): the ground seen from the body is the plane
    through the rear contact line and the front one b higher, so the body pitches nose down by atan(b/L) about the
    rear contacts and a point at (x, z) is (z − b (x − x_r)/L) cos θ above the ground. Only the contact points'
    small fore-aft and camber shifts separate the engine's exact pose from the hand value."""
    _p, _vm, g, _cd = car
    b, L, xr = 25.0, g.x_front - g.x_rear, g.x_rear
    sp = g.support_pose({"FL": b, "FR": b, "RL": 0.0, "RR": 0.0})
    assert sp.lifted is None
    th = math.atan(b / L)
    assert sp.pitch_deg == pytest.approx(math.degrees(th), abs=0.02)
    assert abs(sp.roll_deg) < 1e-9
    for x, y, z in (WING, (0.0, 0.0, 40.0), (-1550.0, 0.0, 50.0), (-800.0, -200.0, 30.0)):
        hand = (z - b * (x - xr) / L) * math.cos(th)
        assert sp.height([x, y, z]) == pytest.approx(hand, abs=0.3), (x, z)
    # the rigid-body motion of the reported pose (heave at the reference point, pitch about it) gives every height
    c = np.asarray(g.vm.ref_point, float)
    t = math.radians(sp.pitch_deg)
    R = np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    for r in (WING, [-1900.0, 0.0, 120.0], [300.0, -250.0, 80.0]):
        w = R @ (np.array(r) - c) + c + np.array([0, 0, sp.heave_mm])
        assert w[2] - g.vm.d0 == pytest.approx(sp.height(r), abs=1e-6)


def test_roll_is_a_rotation_about_the_centreline_by_hand(car):
    """Full roll with the same ±a on both axles (equal tracks: four contacts on one plane): roll atan(2a/T) and a
    point at lateral y is (z + a y/(T/2)) cos φ above the ground (right side down)."""
    _p, _vm, g, _cd = car
    a, T = 20.0, g.vm.track_mm("front")
    sp = g.support_pose({"FL": -a, "FR": a, "RL": -a, "RR": a})
    phi = math.atan(2 * a / T)
    assert sp.lifted is None or sp.lift_mm < 0.05
    assert sp.roll_deg == pytest.approx(math.degrees(phi), abs=0.03)
    for x, y, z in (WING, (700.0, -350.0, 60.0), (-1550.0, 0.0, 50.0), (-500.0, 280.0, 35.0)):
        hand = (z + a * y / (T / 2)) * math.cos(phi)
        assert sp.height([x, y, z]) == pytest.approx(hand, abs=0.3), (y, z)


def test_support_pose_matches_the_vehicle_solve(car):
    """The body pose solved from the four wheel travels, given to the existing vehicle solve as (heave, roll, pitch),
    puts every corner back at its travel and every point at the same height."""
    from suspkin.vehicle import VehicleMotion, solve_motion
    from suspkin.vehicle.outputs import corner_outputs
    _p, vm, g, _cd = car
    for tr in ({"FL": 25.0, "FR": 25.0, "RL": -20.0, "RR": -20.0}, {"FL": -15.0, "FR": 15.0, "RL": -15.0, "RR": 15.0}):
        sp = g.support_pose(tr)
        vp = solve_motion(vm, VehicleMotion(sp.heave_mm, sp.roll_deg, sp.pitch_deg))
        assert vp.ok
        for k, z in tr.items():
            assert corner_outputs(vp, k, gradients=False)["bump_wc_mm"] == pytest.approx(z, abs=0.05), k
        n, d = vm.ground_plane(vp.motion)
        n = np.real(np.asarray(n, complex)).astype(float)
        for r in (WING, [0, 0, 40], [-1900, 0, 120]):
            assert float(n @ np.array(r, float) - np.real(d)) == pytest.approx(sp.height(r), abs=0.05)


def test_axles_at_different_roll_limits_stand_on_three_wheels(car):
    _p, _vm, g, _cd = car
    sp = g.support_pose({"FL": -28.0, "FR": 27.0, "RL": -10.0, "RR": 10.0})
    assert sp.lifted in ("FL", "FR", "RL", "RR") and sp.lift_mm > 1.0
    gaps = {k: sp.height(P) for k, P in sp.contacts.items()}
    assert min(gaps.values()) == pytest.approx(0.0, abs=1e-9) and gaps[sp.lifted] == pytest.approx(sp.lift_mm, abs=1e-6)


# ------------------------------------------------------------------------------------------------ envelope
def test_envelope_conditions_take_the_car_travel_limits(car):
    p, _vm, g, cd = car
    tr = _travel(p)
    gs = _spec(_pt("front_wing_left", WING, "front_wing"))
    env = envelope(g, gs, tr, cd, tyre_deflection=False)
    lim = {ax: (tr[ax]["design_range"][1], -tr[ax]["design_range"][0]) for ax in ("front", "rear")}
    assert "damper fully compressed" in env.travel["front"]["bump_text"]
    for cid, _label, state in CONDITIONS:
        sp = env.poses[cid]
        want = corner_travel(state, lim)
        for k in ("FL", "FR", "RL", "RR"):
            assert sp.corners[k].z_mm == pytest.approx(want[k], abs=1e-9), (cid, k)
    assert env.poses["dive"].corners["FL"].z_mm == pytest.approx(lim["front"][0], abs=1e-9) and lim["front"][0] > 25
    # the 16 combinations include the named ones: 'any' is never above any named condition
    h = env.heights["front_wing_left"]
    states = {c_[0]: c_[2] for c_ in CONDITIONS}
    assert h["any"] <= min(v for c, v in h.items() if c != "any" and "0" not in states[c]) + 1e-9
    # a project design travel overrides the damper's
    veh = {**p.vehicle, "design_travel_mm": {"front": [20.0, 15.0], "rear": [18.0, 12.0]}}
    env2 = envelope(g, gs, _travel(p, veh), cd, tyre_deflection=False)
    assert env2.poses["dive_rebound"].corners["FR"].z_mm == pytest.approx(20.0)
    assert env2.poses["dive_rebound"].corners["RL"].z_mm == pytest.approx(-12.0)
    assert env2.travel["front"]["bump_text"] == "design travel set in the project"


def test_tyre_deflection_lowers_the_car_at_full_bump(car):
    p, _vm, g, cd = car
    gs = _spec(_pt("floor_front", [0, 0, 40], "floor", ride_height="front"))
    tr = _travel(p)
    rigid = envelope(g, gs, tr, cd, tyre_deflection=False)
    soft = envelope(g, gs, tr, cd, tyre_deflection=True)
    d = rigid.heights["floor_front"]["heave_bump"] - soft.heights["floor_front"]["heave_bump"]
    # the spring's extra wheel load at full bump over the tyre's stiffness (about k MR² z / k_t)
    assert 5.0 < d < 25.0
    assert soft.heights["floor_front"]["static"] == pytest.approx(40.0, abs=1e-9)
    assert "assumed" not in " ".join(soft.notes) or cd.sources["tyre_vertical_stiffness_N_per_mm"] == "assumed"


def _checks(env, rule=None, sev=None, point=None):
    return [c for c in env.checks if (rule is None or c["rule"] == rule) and (sev is None or c["severity"] == sev)
            and (point is None or c["point"] == point)]


def test_checks_t222_t221_red_and_the_margin_amber(car):
    p, _vm, g, cd = car
    tr = _travel(p)
    gs = _spec(_pt("front_wing_left", [700, 350, 35], "front_wing"), _pt("floor_front", [0, 0, 25], "floor"),
               _pt("high", [0, 0, 200], "chassis"))
    env = envelope(g, gs, tr, cd, tyre_deflection=False)
    c = _checks(env, "T2.2.2", "error", "front_wing_left")
    assert len(c) == 1 and "touches the ground" in c[0]["text"] and "FS Rules 2026 T2.2.2" in c[0]["text"]
    assert c[0]["value_mm"] <= 0
    assert len(_checks(env, "T2.2.1", "error", "floor_front")) == 1
    assert "below the 30 mm minimum" in _checks(env, "T2.2.1", point="floor_front")[0]["text"]
    assert not _checks(env, "T2.2.1", point="high") and _checks(env, sev="ok", point="high")
    # amber: lowest between 0 and the margin; a chassis point is no aero device (no rule number)
    low = env.minimum("high")[0]
    z = 200.0 - low + 3.0                       # the same point lowered so that its lowest is 3 mm
    env2 = envelope(g, _spec(_pt("skid", [0, 0, z], "chassis")), tr, cd, tyre_deflection=False)
    assert env2.minimum("skid")[0] == pytest.approx(3.0, abs=1e-3)
    a = _checks(env2, sev="warning", point="skid")
    assert len(a) == 1 and a[0]["id"] == "ground.margin" and a[0]["rule"] == ""
    env3 = envelope(g, _spec(_pt("skid", [0, 0, z], "chassis"), margin_mm=2.0), tr, cd, tyre_deflection=False)
    assert not _checks(env3, sev="warning", point="skid")


def test_checks_t821_front_wing_height_static_and_full_rebound(car):
    p, _vm, g, cd = car
    tr = _travel(p)
    env = envelope(g, _spec(_pt("wing_top", [700, 550, 200], "front_wing")), tr, cd, tyre_deflection=False)
    rise = env.heights["wing_top"]["heave_rebound"] - 200.0
    assert rise > 20
    # red at full rebound only: above 250 mm there, below it static
    z = 250.0 - rise + 2.0
    env = envelope(g, _spec(_pt("wing_top", [700, 550, z], "front_wing")), tr, cd, tyre_deflection=False)
    r = _checks(env, "T8.2.1", "error")
    assert [c["condition"] for c in r] == ["heave_rebound"] and "250 mm limit" in r[0]["text"]
    assert "outboard of the front tyre's inboard point" in r[0]["text"]
    # amber within the margin under the limit
    z = 250.0 - rise - 2.0
    env = envelope(g, _spec(_pt("wing_top", [700, 550, z], "front_wing")), tr, cd, tyre_deflection=False)
    assert [c["severity"] for c in _checks(env, "T8.2.1")] == ["warning"]
    # static above the limit: red at static too
    env = envelope(g, _spec(_pt("wing_top", [700, 550, 260], "front_wing")), tr, cd, tyre_deflection=False)
    assert {c["condition"] for c in _checks(env, "T8.2.1", "error")} == {"static", "heave_rebound"}
    # on the centreline (inboard of the tyres): the 500 mm limit forward of the head restraint
    env = envelope(g, _spec(_pt("nose", [700, 0, 260], "front_wing")), tr, cd, tyre_deflection=False)
    assert not _checks(env, "T8.2.1")
    # behind the front axle: 500 mm forward of the head restraint, 1.1 m behind it (its station given)
    hr = {"head_restraint_x_mm": -1400.0}
    env = envelope(g, _spec(_pt("sidepod", [-1000, 300, 600], "aero"), **hr), tr, cd, tyre_deflection=False)
    assert [c["limit_mm"] for c in _checks(env, "T8.2.1", "error")] == [500.0, 500.0]
    env = envelope(g, _spec(_pt("rear_wing", [-1900, 0, 600], "aero"), **hr), tr, cd, tyre_deflection=False)
    assert not _checks(env, "T8.2.1")
    env = envelope(g, _spec(_pt("rear_wing", [-1900, 0, 600], "aero")), tr, cd, tyre_deflection=False)
    assert not _checks(env, "T8.2.1")       # without the station: the 1.1 m limit behind the front axle


def test_checks_t251_wheel_travel_from_the_travel_source(car):
    p, _vm, g, cd = car
    gs = _spec(_pt("floor_front", [0, 0, 40], "floor"))
    env = envelope(g, gs, _travel(p), cd, tyre_deflection=False)
    assert [c["severity"] for c in _checks(env, "T2.5.1")] == ["ok", "ok"]
    veh = {**p.vehicle, "design_travel_mm": {"front": [20.0, 25.0], "rear": [30.0, 15.0]}}
    env = envelope(g, gs, _travel(p, veh), cd, tyre_deflection=False)
    f, r = _checks(env, "T2.5.1")
    assert f["severity"] == "error" and "20.0 mm of jounce, under 25 mm" in f["text"]
    assert r["severity"] == "error" and "45.0 mm of wheel travel, under 50 mm" in r["text"]
    # the preset's travel (no damper data): amber, said
    tr = {ax: {**t, "known": False} for ax, t in _travel(p).items()}
    env = envelope(g, gs, tr, cd, tyre_deflection=False)
    assert [c["severity"] for c in _checks(env, "T2.5.1")] == ["warning", "warning"]
    assert all("preset" in c["text"] for c in _checks(env, "T2.5.1"))


# ------------------------------------------------------------------------------------------------ load cases
def test_load_cases_braking_dives_and_cornering_rolls(car):
    p, vm, _g, _cd = car
    gs = _spec(_pt("front_wing_left", WING, "front_wing", name="Front wing lowest point, left"),
               _pt("front_wing_right", [700, -350, 60], "front_wing", name="Front wing lowest point, right"),
               _pt("floor_front", [0, 0, 40], "floor", ride_height="front"))
    a = analyse(vm, gs, _travel(p), {"mass_kg": 280, "cg_height_mm": 280, "front_weight_fraction": 0.47},
                {"front": 45.0, "rear": 45.0}, tyre_deflection=True, loads=True)
    by = {lp.case: lp for lp in a.loads}
    assert set(by) == {"braking", "lateral_left", "lateral_right", "combined_left", "combined_right"}
    assert all(lp.ok for lp in a.loads)
    br = by["braking"]
    assert br.motion["pitch_deg"] > 0.3 and br.heights["front_wing_left"] < 60.0 - 5
    # equilibrium: the loads carry the weight; the longitudinal transfer is m a h / L (the whole car's)
    W = 280 * 9.80665
    assert sum(br.loads_N.values()) == pytest.approx(W, abs=1.0)
    dF = (br.loads_N["FL"] + br.loads_N["FR"]) - W * 0.47
    assert dF == pytest.approx(280 * 9.80665 * 1.6 * 280 / 1550, rel=0.03)
    L, R = by["lateral_left"], by["lateral_right"]
    assert L.motion["roll_deg"] > 0.5 and R.motion["roll_deg"] == pytest.approx(-L.motion["roll_deg"], abs=1e-3)
    assert L.heights["front_wing_left"] == pytest.approx(R.heights["front_wing_right"], abs=1e-3)
    assert L.heights["front_wing_right"] < 60.0 < L.heights["front_wing_left"]   # right side down in a left turn
    d = a.to_dict()
    line = next(x for x in d["loads"] if x["case"] == "braking")["lines"][0]
    assert line.startswith("at 1.6 g braking the front wing lowest point, left is") and line.endswith("above the ground")
    assert "maximum braking deceleration 1.6 g" in d["loads"][0]["assumed"]       # not in the car data: assumed


# ------------------------------------------------------------------------------------------------ the spec
def test_spec_defaults_validation_and_changes():
    gs = S.parse_block({})
    assert [p.id for p in gs.points] == S.DEFAULT_IDS and not gs.set_points()
    assert gs.floor_point("front") is None and gs.by_id("floor_front").ride_height == "front"
    bad = S.validate_block({"points": [{"id": "Bad Id", "name": "", "kind": "wing", "xyz": [1, 2]}], "margin_mm": -1})
    assert any("margin_mm" in m for m in bad) and any(".id must be" in m for m in bad)
    bad = S.validate_block({"points": [{"id": "a", "name": "A", "kind": "wing", "xyz": [1, 2]}]})
    assert any("kind must be" in m for m in bad) and any("xyz must be" in m for m in bad)
    assert any("another unit" in m for m in S.validate_block({"points": [{"id": "a", "name": "A", "xyz": [0, 0, 1e5]}]}))
    gs = S.apply_changes(gs, {"points": [{"id": "floor_front", "xyz": [0, 0, 40]},
                                         {"name": "Diffuser, trailing edge", "kind": "aero", "xyz": [-1900, 0, 120]}],
                              "margin_mm": 4})
    assert gs.floor_point("front").id == "floor_front" and gs.by_id("diffuser_trailing_edge").aero
    blk = gs.to_block()
    assert blk["margin_mm"] == 4 and [p["id"] for p in blk["points"]] == ["floor_front", "diffuser_trailing_edge"]
    assert blk["points"][0]["source"] == "typed"
    gs = S.apply_changes(gs, {"points": [{"id": "diffuser_trailing_edge", "ride_height": "front"}]})
    assert gs.floor_point("front").id == "diffuser_trailing_edge" and gs.by_id("floor_front").ride_height is None
    gs = S.apply_changes(gs, {"points": [{"id": "floor_front", "remove": True},
                                         {"id": "diffuser_trailing_edge", "remove": True}]})
    assert not gs.set_points() and gs.by_id("floor_front") is not None
    with pytest.raises(S.GroundSpecError):
        S.apply_changes(gs, {"points": [{"id": "nope", "xyz": [0, 0, 1]}]})


def test_project_keeps_the_points_apart_from_the_hardpoints(tmp_path):
    doc = yaml.safe_load(open(PROJ, encoding="utf-8"))
    doc["corners"] = {k: os.path.join(GEN, v) for k, v in doc["corners"].items()}
    doc["ground_clearance"] = {"points": [_pt("front_wing_left", WING, "front_wing", name="Front wing lowest point, left")]}
    doc["vehicle"] = {"max_braking_g": 1.4, "max_lateral_g": 1.5, "tyre_vertical_stiffness_N_per_mm": 120.0}
    pr = project_from_dict(doc, tmp_path, path=tmp_path / "p.yaml")
    pr.save()
    back = load_project(tmp_path / "p.yaml")
    assert back.ground_clearance == doc["ground_clearance"] and back.vehicle["max_braking_g"] == 1.4
    assert "ground_clearance" in back.fingerprint()
    for ax in ("front", "rear"):
        assert "front_wing_left" not in load_hardpoints(back.corners[ax]).corners[next(iter(
            load_hardpoints(back.corners[ax]).corners))].points
    bad = dict(doc, ground_clearance={"points": [{"id": "x", "name": "X", "xyz": "here"}]})
    with pytest.raises(Exception, match="xyz must be"):
        project_from_dict(bad, tmp_path)


# ------------------------------------------------------------------------------------------------ workbook
def test_workbook_round_trip_of_the_clearance_points(tmp_path):
    from suspkin.io.workbook.fill import template_from_project
    from suspkin.io.workbook.reader import import_workbook
    import openpyxl
    doc = yaml.safe_load(open(PROJ, encoding="utf-8"))
    doc["corners"] = {k: os.path.join(GEN, v) for k, v in doc["corners"].items()}
    pts = [_pt("front_wing_left", WING, "front_wing", name="Front wing lowest point, left"),
           _pt("floor_rear", [-1550, 0, 52.5], "floor", name="Floor at the rear axle", ride_height="rear"),
           _pt("diffuser_edge", [-1900.25, 10, 120], "aero", name="Diffuser edge")]
    doc["ground_clearance"] = {"points": pts}
    pp = tmp_path / "car.yaml"
    pp.write_text(yaml.safe_dump(doc), encoding="utf-8")
    # in another CAD frame and unit: forward -Z, up +Y, metres, an origin offset
    wb = template_from_project(tmp_path / "car.xlsx", pp, units="m", forward="-Z", up="+Y", origin=(0.1, -0.2, 0.3))
    ws = openpyxl.load_workbook(wb)["Setup"]
    keys = [str(ws.cell(r, 5).value) for r in range(1, ws.max_row + 1) if str(ws.cell(r, 5).value or "").startswith("ground:")]
    assert keys[:5] == [f"ground:{i}" for i in S.DEFAULT_IDS] and len(keys) == 8
    assert len(ws._images) >= 6                    # the axes picture and one picture per default point
    rep = import_workbook(wb)
    assert rep.ok, [p.line() for p in rep.errors]
    got = {p["id"]: p for p in rep.project["ground_clearance"]["points"]}
    assert set(got) == {"front_wing_left", "floor_rear", "diffuser_edge"}
    for p in pts:
        g = got[p["id"]]
        assert np.allclose(g["xyz"], p["xyz"], atol=1e-6) and g["kind"] == p["kind"] and g["name"] == p["name"]
        assert g["source"].startswith("workbook Setup!F")
    assert got["floor_rear"]["ride_height"] == "rear"
    S.parse_block(rep.project["ground_clearance"])         # a valid block
    # a half-typed row is an error naming the cells
    wbk = openpyxl.load_workbook(wb)
    ws = wbk["Setup"]
    r = next(r for r in range(1, ws.max_row + 1) if ws.cell(r, 5).value == "ground:chassis_lowest")
    ws.cell(r, 6).value = 0.5
    wbk.save(tmp_path / "half.xlsx")
    rep = import_workbook(tmp_path / "half.xlsx")
    assert any("X, Y and Z must all be numbers" in p.text and p.cell == f"F{r}:H{r}" for p in rep.errors)


# ------------------------------------------------------------------------------------------------ the app
@pytest.fixture(scope="module")
def app(tmp_path_factory):
    from suspkin.server.http import App
    tmp = tmp_path_factory.mktemp("ground")
    os.environ.setdefault("SUSPKIN_CACHE", str(tmp / "cache"))
    os.environ.setdefault("SUSPKIN_RECENT", str(tmp / "recent.json"))
    a = App("test")
    yield a, tmp
    a.step.worker.stop()


def test_cad_vertex_picked_from_a_synthetic_step(app):
    """A synthetic STEP with a skid block and a front wing (a part placed by its instance): the nearest vertex snaps
    exactly, the lowest vertex of a part is its lowest corner in the car's frame, and a part on a moving body is
    said."""
    from suspkin.cad.demo import synthetic_car
    from suspkin.cad.step import Node, write_step
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    a, tmp = app
    a.route("POST", "/api/open", {"example": "generic_fs_car"})
    base = tmp / "car.step"
    synthetic_car(os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml"), base)
    skid = Node("skid_block", shape=BRepPrimAPI_MakeBox(gp_Pnt(-900.0, -60.0, 22.0), gp_Pnt(-700.0, 60.0, 40.0)).Shape())
    T = np.eye(4)
    T[:3, 3] = [600.0, 0.0, 30.0]                   # the wing's instance placement in the assembly
    wing = Node("front_wing", placement=T,
                shape=BRepPrimAPI_MakeBox(gp_Pnt(0.0, -400.0, 0.0), gp_Pnt(250.0, 400.0, 15.0)).Shape())
    root = Node("car_with_aero", children=[Node("aero", children=[skid, wing])])
    step = write_step(tmp / "aero.step", root)
    st = a.route("POST", "/api/cad/load", {"step": str(step)})
    parts = {p["display"]: p["id"] for p in st["parts"]}
    i_skid = next(i for n, i in parts.items() if "skid" in n)
    i_wing = next(i for n, i in parts.items() if "wing" in n)
    r = a.route("POST", "/api/ground", {"action": "pick", "part": i_skid, "lowest": True})
    assert r["xyz"][2] == pytest.approx(22.0, abs=1e-3) and -900 - 1e-3 <= r["xyz"][0] <= -700 + 1e-3
    assert r["on_chassis"] and "its lowest" in r["source"] and "warning" not in r
    r = a.route("POST", "/api/ground", {"action": "pick", "part": i_wing, "xyz": [849.6, 399.3, 30.4]})
    assert r["xyz"] == pytest.approx([850.0, 400.0, 30.0], abs=1e-3)       # the placed corner, snapped
    r = a.route("POST", "/api/ground", {"action": "pick", "part": i_wing, "lowest": True})
    assert r["xyz"][2] == pytest.approx(30.0, abs=1e-3)
    # the picked point becomes a clearance point with its source
    s2 = a.route("POST", "/api/ground", {"action": "points", "points": [{"id": "front_wing_left", "xyz": r["xyz"],
                                                                          "source": r["source"]}]})
    p = next(x for x in s2["points"] if x["id"] == "front_wing_left")
    assert p["source"].startswith("CAD vertex of") and s2["static"]["front_wing_left"] == pytest.approx(30.0, abs=1e-3)
    # a part on a moving body: said
    a.route("POST", "/api/cad/assign", {"changes": {str(i_wing): "FL:upright"}})
    r = a.route("POST", "/api/ground", {"action": "pick", "part": i_wing, "lowest": True})
    assert not r["on_chassis"] and "not the chassis" in r["warning"]
    with pytest.raises(Exception, match="no CAD part"):
        a.route("POST", "/api/ground", {"action": "pick", "part": 9999, "lowest": True})


def test_app_state_pose_and_ride_height_target(app):
    a, _tmp = app
    a.route("POST", "/api/open", {"example": "generic_fs_car"})
    st = a.route("GET", "/api/ground", {})
    assert [p["id"] for p in st["points"]] == S.DEFAULT_IDS and "envelope" not in st
    st = a.route("POST", "/api/ground", {"action": "points", "points": [
        {"id": "floor_front", "xyz": [0, 0, 40]}, {"id": "floor_rear", "xyz": [-1550, 0, 50]},
        {"id": "front_wing_left", "xyz": WING}]})
    assert st["ride_height"]["front"]["mm"] == pytest.approx(40.0) and st["ride_height"]["rear"]["mm"] == pytest.approx(50.0)
    assert st["envelope"]["overall"]["point"] == "front_wing_left" and a.session.project_dirty
    pose = a.route("POST", "/api/ground", {"action": "pose", "condition": "dive"})
    assert pose["motion"]["pitch_deg"] > 0.5 and len(pose["transform"]) == 16
    assert pose["heights"]["front_wing_left"] == pytest.approx(
        next(r for r in st["envelope"]["rows"] if r["point"] == "front_wing_left")["heights"]["dive"], abs=1e-3)
    assert pose["corners"]["FL"]["readouts"]["camber_deg"] is not None
    # the ride height typed at the front floor point: the front rod is solved, both corners, the rear untouched
    r = a.route("POST", "/api/ground", {"action": "target", "axle": "front", "mm": 46.0})
    assert r["achieved_mm"] == pytest.approx(46.0, abs=0.01)
    assert r["ground"]["ride_height"]["front"]["mm"] == pytest.approx(46.0, abs=0.01)
    sett = r["alignment"]["corners"]
    assert sett["FL"]["settings"]["rod_turns"] > 0.5 and sett["FR"]["settings"]["rod_turns"] == sett["FL"]["settings"]["rod_turns"]
    assert sett["RL"]["settings"]["rod_turns"] == 0
    assert "lengthen" in r["solved"]["garage"]["rod_turns"]
    # undo (the alignment block back): the car is rebuilt on the baseline, the ride height back (0.3.2 fix: the
    # vehicle model used to keep the undone setup when the baseline moves no point)
    a.route("POST", "/api/alignment", {"action": "restore", "block": r["before"]})
    assert a.route("GET", "/api/ground", {})["ride_height"]["front"]["mm"] == pytest.approx(40.0, abs=1e-6)
    with pytest.raises(Exception, match="no floor point"):
        a.route("POST", "/api/ground", {"action": "points", "points": [{"id": "floor_rear", "remove": True}]})
        a.route("POST", "/api/ground", {"action": "target", "axle": "rear", "mm": 50.0})


# ------------------------------------------------------------------------------------------------ simulation
def test_simulation_channels_events_and_the_result_line(tmp_path):
    """A wing 12 mm above the ground over a 25 mm bump: the clearance channel starts at the static height, the run
    has the 'touched the ground' event (an error, T2.2.2) and the result line names the point and the time."""
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.sweep import run_one
    from suspkin.ground.simrun import spec_for_project
    from suspkin.dynamics.runs import load_run
    s = load_setup(os.path.join(GEN, "dynamics", "baseline.yaml"))
    doc = yaml.safe_load(open(PROJ, encoding="utf-8"))
    doc["corners"] = {k: os.path.join(GEN, v) for k, v in doc["corners"].items()}
    doc["ground_clearance"] = {"points": [_pt("front_wing_left", [700, 350, 12], "front_wing",
                                              name="Front wing lowest point, left"),
                                          _pt("floor_front", [0, 0, 40], "floor", name="Floor at the front axle",
                                              ride_height="front")]}
    pp = tmp_path / "car.yaml"
    pp.write_text(yaml.safe_dump(doc), encoding="utf-8")
    spec = spec_for_project(pp)
    assert [p["static_mm"] for p in spec["points"]] == pytest.approx([12.0, 40.0])
    r = run_one(copy.deepcopy(s.raw), str(s.base_dir), {"kind": "straight", "duration_s": 1.5, "road": [
        {"kind": "bump", "at_m": 15, "height_mm": 25, "side": "both"}]}, store=str(tmp_path / "runs"), loads=False,
        meta={"ground_clearance": spec})
    ev = [e for e in r["events"] if e["kind"] == "ground_contact"]
    assert len(ev) == 1 and ev[0]["severity"] == "error"
    assert ev[0]["message"].startswith("Front wing lowest point, left touched the ground at t = ") and "T2.2.2" in ev[0]["message"]
    assert r["summary"]["ground_clearance_line"].startswith("Minimum ground clearance")
    assert r["summary"]["ground_clearance_min_point"] == "Front wing lowest point, left"
    assert r["summary"]["ground_clearance_min_mm"] <= 0
    run, _meta = load_run(tmp_path / "runs", r["id"])
    ch = run.channels
    assert {"ground_clearance_front_wing_left", "ground_clearance_floor_front", "ground_clearance_min",
            "ride_height_abs_front"} <= set(ch)
    assert ch["ride_height_abs_front"][0] == pytest.approx(40.0, abs=1.5)
    assert np.allclose(ch["ground_clearance_min"], np.minimum(ch["ground_clearance_front_wing_left"],
                                                              ch["ground_clearance_floor_front"]))
    # the absolute ride height follows the existing ride-height change channel at the front axle line (the road under
    # the point is sampled at the point itself, under the axle line there: a tenth of a mm on the bump's flank)
    assert np.allclose(ch["ride_height_abs_front"] - 40.0, ch["ride_height_front"], atol=0.25)
