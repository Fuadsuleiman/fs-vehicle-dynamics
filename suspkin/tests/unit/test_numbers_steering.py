"""Car numbers, the steering lock analysis and the Ackermann designer (server.numbers, outputs.lock,
design.steering).

Every number in the table is compared with the engine function it comes from or with a hand formula, the lock
analysis with ``steer_state`` and closed forms, and the designer is checked by re-measuring the geometry it returns
with the steering outputs (never with its own residual)."""
from __future__ import annotations

import math
import os

import numpy as np
import pytest

from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.lock import DEFAULT_RACK_MM, lock_analysis
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.steering import ideal_outer_angle, steer_state
from suspkin.server.session import Session

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GENERIC = os.path.join(ROOT, "data", "examples", "generic_fs_car", "project.yaml")
FRONT = os.path.join(ROOT, "data", "examples", "generic_fs_car", "front.yaml")


@pytest.fixture(scope="module")
def session():
    s = Session()
    s.open(path=GENERIC)
    return s


@pytest.fixture(scope="module")
def numbers(session):
    from suspkin.server.numbers import car_numbers
    return car_numbers(session)


def _row(data, rid):
    for g in data["groups"]:
        for r in g["rows"]:
            if r["id"] == rid:
                return r
    raise KeyError(rid)


def _model():
    hf = load_hardpoints(FRONT)
    hp = [c for c in hf.corners.values() if c.side == "left"][0]
    return hf, build_corner(hp)


# ------------------------------------------------------------------------------------------------- lock analysis

def test_lock_rows_are_the_steering_outputs():
    _hf, m = _model()
    la = lock_analysis(m, 1550.0, 1200.0, 25.0)
    assert la.rack_source == "car" and la.full.rack_mm == pytest.approx(25.0)
    st = steer_state(m, 25.0, 0.0, 1550.0)
    inner = max(abs(st.delta_left_deg), abs(st.delta_right_deg))
    outer = min(abs(st.delta_left_deg), abs(st.delta_right_deg))
    assert la.full.inner_deg == pytest.approx(inner, abs=1e-9)
    assert la.full.outer_deg == pytest.approx(outer, abs=1e-9)
    assert la.full.ackermann_pct == pytest.approx(st.ackermann_pct, abs=1e-9)
    assert len(la.rows) == 10 and all(r.ok for r in la.rows)
    assert [r.rack_mm for r in la.rows] == pytest.approx(np.linspace(2.5, 25.0, 10))


def test_turning_radius_closed_forms():
    _hf, m = _model()
    L, T = 1550.0, 1200.0
    f = lock_analysis(m, L, T, 25.0, tyre_width=200.0).full
    do, di = math.radians(f.outer_deg), math.radians(f.inner_deg)
    assert f.radius_outer_m == pytest.approx(L / math.sin(do) / 1e3, rel=1e-12)
    assert f.radius_inner_m == pytest.approx(L / math.sin(di) / 1e3, rel=1e-12)
    assert f.radius_rear_axle_outer_m == pytest.approx((L / math.tan(do) - T / 2) / 1e3, rel=1e-12)
    assert f.radius_rear_axle_inner_m == pytest.approx((L / math.tan(di) + T / 2) / 1e3, rel=1e-12)
    assert f.circle_kerb_m == pytest.approx(2 * (f.radius_outer_m + 0.1), rel=1e-12)
    # the outer wheel always sweeps the larger circle
    assert f.radius_outer_m > f.radius_inner_m


def test_rear_axle_radii_agree_at_100_percent_ackermann():
    """Geometry check of the definitions: with the ideal outer angle the two rear-axle radii are one point."""
    L, T, di = 1550.0, 1124.0, math.radians(27.0)
    do = ideal_outer_angle(di, T, L)
    assert L / math.tan(do) - T / 2 == pytest.approx(L / math.tan(di) + T / 2, rel=1e-12)


def test_lock_default_rack_is_said():
    _hf, m = _model()
    la = lock_analysis(m, 1550.0, 1200.0, None)
    assert la.rack_source == "assumed" and la.rack_travel_mm == DEFAULT_RACK_MM
    assert any("assumed" in n for n in la.notes)


def test_lock_steering_ratio_and_turns():
    _hf, m = _model()
    la = lock_analysis(m, 1550.0, 1200.0, 25.0, c_factor=90.0)
    assert la.lock_to_lock_turns == pytest.approx(2 * 25.0 / 90.0)
    # steering wheel deg per road wheel deg = (360 / c) / (dδ/ds)
    assert la.steering_ratio == pytest.approx((360.0 / 90.0) / la.on_centre_deg_per_mm, rel=1e-9)
    assert math.isnan(lock_analysis(m, 1550.0, 1200.0, 25.0).steering_ratio)


def test_lock_over_centre_is_where_the_linkage_stops():
    """A steering arm short enough to toggle: the reported rack travel solves, a little more does not."""
    from dataclasses import replace
    hf, _m = _model()
    hp = [c for c in hf.corners.values() if c.side == "left"][0]
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    kp = 0.5 * (pts["LBJ"] + pts["UBJ"])
    pts["TRO"] = np.array([kp[0] - 28.0, kp[1] - 18.0, pts["TRO"][2]])       # a 33 mm arm
    m = build_corner(replace(hp, points=pts))
    la = lock_analysis(m, 1550.0, 1200.0, 25.0, search_factor=4.0)
    assert la.over_centre_rack_mm is not None
    oc = la.over_centre_rack_mm
    assert steer_state(m, oc - 0.05, 0.0, 1550.0).status.name == "OK"
    assert steer_state(m, oc + 0.6, 0.0, 1550.0).status.name != "OK"
    assert la.over_centre_margin_mm == pytest.approx(oc - 25.0)
    if oc < 25.0:                                          # the stated lock is past the toggle: said, and the lock moved
        assert la.full.rack_mm == pytest.approx(oc, abs=1e-6) and any("over centre" in n for n in la.notes)


def test_lock_needs_a_rack():
    hf = load_hardpoints(os.path.join(ROOT, "data", "examples", "generic_fs_car", "rear.yaml"))
    hp = [c for c in hf.corners.values() if c.side == "left"][0]
    with pytest.raises(ValueError, match="rack"):
        lock_analysis(build_corner(hp), 1550.0, 1200.0, 25.0)


# ------------------------------------------------------------------------------------------------- car numbers

def test_numbers_groups_and_no_silent_blank(numbers):
    ids = [g["id"] for g in numbers["groups"]]
    assert ids == ["dimensions", "mass", "alignment", "rates", "roll", "anti", "travel", "steering"]
    for g in numbers["groups"]:
        for r in g["rows"]:
            assert r["label"] and isinstance(r["digits"], int)
            if r["value"] is None:
                assert r["note"], f"{r['id']} has no value and no reason"
            else:
                assert isinstance(r["value"], str) or math.isfinite(r["value"])


def test_numbers_match_the_engine(session, numbers):
    from suspkin.vehicle.static import NM_PER_DEG, roll_stiffness
    vm = session._vm
    assert _row(numbers, "wheelbase")["value"] == pytest.approx(vm.wheelbase_mm)
    assert _row(numbers, "track_front_cp")["value"] == pytest.approx(vm.track_mm("front"))
    fl = session.solve("FL", 0.0, 0.0)["readouts"]
    for rid, key in (("camber_front", "camber_deg"), ("caster_front", "caster_deg"), ("kpi_front", "kpi_deg"),
                     ("mr_front", "motion_ratio"), ("rc_height_front", "krc_z_mm"), ("wheel_rate_front", "wheel_rate_N_per_mm")):
        assert _row(numbers, rid)["value"] == pytest.approx(fl[key], abs=1e-9)
    rs = roll_stiffness(vm, {}, {ax: session.spring_rate(ax) for ax in ("front", "rear")})
    assert _row(numbers, "k_phi_front")["value"] == pytest.approx(rs.k_phi_front_Nmm_per_rad * NM_PER_DEG)
    assert _row(numbers, "k_phi_rear")["value"] == pytest.approx(rs.k_phi_rear_Nmm_per_rad * NM_PER_DEG)
    assert _row(numbers, "roll_gradient_susp")["value"] == pytest.approx(rs.roll_gradient_suspension_deg_per_g)
    assert _row(numbers, "roll_gradient_body")["value"] == pytest.approx(rs.roll_gradient_body_ground_deg_per_g)
    assert _row(numbers, "lltd")["value"] == pytest.approx(rs.lltd_front_pct)


def test_numbers_hand_formulas(numbers):
    """Roll stiffness = half the wheel rate times the track squared; ride rate = the series of wheel and tyre."""
    kw = _row(numbers, "wheel_rate_front")["value"]
    T = _row(numbers, "track_front_cp")["value"]
    assert _row(numbers, "k_phi_springs_front")["value"] == pytest.approx(0.5 * kw * T * T * 1e-3 * math.pi / 180.0, rel=1e-9)
    kt = _row(numbers, "tyre_rate")["value"]
    assert _row(numbers, "ride_rate_front")["value"] == pytest.approx(kw * kt / (kw + kt), rel=1e-12)
    spring, mr = _row(numbers, "spring_front")["value"], _row(numbers, "mr_front")["value"]
    assert kw == pytest.approx(spring * mr * mr, rel=1e-9)
    total = _row(numbers, "k_phi_front")["value"] + _row(numbers, "k_phi_rear")["value"]
    assert _row(numbers, "k_phi_total")["value"] == pytest.approx(total)
    assert _row(numbers, "k_phi_share")["value"] == pytest.approx(100 * _row(numbers, "k_phi_front")["value"] / total)
    m, f = _row(numbers, "mass")["value"], _row(numbers, "front_weight")["value"] / 100
    assert _row(numbers, "corner_load_front")["value"] == pytest.approx(m * f / 2 * 9.80665)
    bump, reb = _row(numbers, "travel_bump_front")["value"], _row(numbers, "travel_rebound_front")["value"]
    assert _row(numbers, "travel_total_front")["value"] == pytest.approx(bump + reb)


def test_numbers_steering_rows_are_the_lock_analysis(session, numbers):
    from suspkin.server.numbers import lock_state
    ls = lock_state(session)
    assert ls["available"]
    assert _row(numbers, "lock_inner")["value"] == pytest.approx(ls["full"]["inner_deg"])
    assert _row(numbers, "turn_radius")["value"] == pytest.approx(ls["full"]["radius_outer_m"])
    assert _row(numbers, "ackermann_lock")["value"] == pytest.approx(ls["full"]["ackermann_pct"])
    assert _row(numbers, "rack_travel")["value"] == pytest.approx(25.0)


def test_numbers_follow_car_data_and_edits():
    from suspkin.server.cardata import set_car_data
    from suspkin.server.numbers import car_numbers
    s = Session()
    s.open(path=GENERIC)
    before = car_numbers(s)
    set_car_data(s, {"max_rack_travel_mm": 20.0, "c_factor_mm_per_rev": 80.0, "spring_rate_front": 60.0})
    after = car_numbers(s)
    assert after["generation"] != before["generation"]
    assert _row(after, "rack_travel")["value"] == pytest.approx(20.0) and _row(after, "rack_travel")["source"] == "Car data"
    assert _row(after, "lock_turns")["value"] == pytest.approx(0.5)
    assert _row(after, "lock_inner")["value"] < _row(before, "lock_inner")["value"]
    assert _row(after, "spring_front")["value"] == pytest.approx(60.0)
    assert _row(after, "k_phi_front")["value"] == pytest.approx(_row(before, "k_phi_front")["value"] * 60.0 / 45.0, rel=1e-9)
    assert s.describe()["axles"]["front"]["max_rack_travel_mm"] == pytest.approx(20.0)


def test_numbers_csv_and_text(numbers):
    from suspkin.server.numbers import numbers_csv, numbers_text
    csv = numbers_csv(numbers).splitlines()
    assert csv[0] == "group,name,value,unit,note,source"
    assert sum(len(g["rows"]) for g in numbers["groups"]) == len(csv) - 1
    assert any(line.startswith("Dimensions,Wheelbase,1550.0,mm") for line in csv)
    txt = numbers_text(numbers)
    assert "Turning radius, outer front wheel" in txt and "-0.000" not in txt


def test_numbers_cli(tmp_path, capsys):
    from suspkin.__main__ import main
    out = tmp_path / "n.csv"
    assert main(["numbers", GENERIC, "--csv", str(out)]) == 0
    assert "Roll gradient, suspension" in capsys.readouterr().out
    assert out.read_text(encoding="utf-8").startswith("group,name,value")


# ------------------------------------------------------------------------------------------------- Ackermann designer

@pytest.mark.parametrize("target,keep,kw", [(100.0, "ratio", {}), (60.0, "lateral", {}), (0.0, "ratio", {}),
                                             (80.0, "inner", {"inner_deg": 22.0}), (50.0, "arm", {})])
def test_design_reaches_the_target_when_remeasured(target, keep, kw):
    from dataclasses import replace
    from suspkin.design.steering import design_ackermann
    hf, m0 = _model()
    d = design_ackermann(hf, target, 25.0, 1550.0, 1200.0, keep=keep, **kw)
    assert d.ok, d.message
    hp = [c for c in hf.corners.values() if c.side == "left"][0]
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    pts["TRO"] = np.asarray(d.tro_after, float)
    m1 = build_corner(replace(hp, points=pts))
    st = steer_state(m1, 25.0, 0.0, 1550.0)
    assert st.ackermann_pct == pytest.approx(target, abs=0.5)

    def bump_steer(m):
        a, b = solve_pose(m, rack_travel=0.0, wheel_centre_z=5.0), solve_pose(m, rack_travel=0.0, wheel_centre_z=-5.0)
        return (a.wheel().toe_deg - b.wheel().toe_deg) * 100.0
    assert bump_steer(m1) == pytest.approx(bump_steer(m0), abs=0.05)           # deg/m, kept
    s0, s1 = steer_state(m0, 0.0, 0.0, 1550.0), steer_state(m1, 0.0, 0.0, 1550.0)
    if keep == "ratio":
        assert s1.ddelta_left_per_mm == pytest.approx(s0.ddelta_left_per_mm, rel=2e-3)
    if keep == "lateral":
        assert d.move_mm[0] == pytest.approx(0.0, abs=1e-9)
    if keep == "inner":
        assert max(abs(st.delta_left_deg), abs(st.delta_right_deg)) == pytest.approx(22.0, abs=0.05)
    if keep == "arm":
        assert d.arm_length_after_mm == pytest.approx(d.arm_length_before_mm, rel=5e-3)
    # the rack point is never touched, and the result's own summary is the re-measured geometry
    assert d.after["ackermann_pct"] == pytest.approx(st.ackermann_pct, abs=1e-6)
    assert d.tro_after_cad_right[1] == pytest.approx(-d.tro_after_cad[1])


def test_design_reports_cad_coordinates_of_a_cad_frame_file(tmp_path):
    """A file typed in CAD axes (forward +Z, up +Y): the new point comes back in those axes."""
    import yaml
    from suspkin.design.steering import design_ackermann
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    conv = doc["conventions"]
    assert str(conv["frame"]).upper() == "ISO8855"
    # the same car typed as X left, Y up, Z forward
    conv["frame"] = "CAD_AXES"
    conv["cad_axes"] = {"forward": "+Z", "up": "+Y"}
    cs = doc["corners"]
    for c in (cs.values() if isinstance(cs, dict) else cs):
        c["points"] = {k: [v[1], v[2], v[0]] for k, v in c["points"].items()}
        ax = c["topology"]["steering"]["axis"]             # the rack axis is a direction in the file's frame too
        c["topology"]["steering"]["axis"] = [ax[1], ax[2], ax[0]]
    p = tmp_path / "front_cad.yaml"
    p.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    hf = load_hardpoints(p)
    d = design_ackermann(hf, 100.0, 25.0, 1550.0, 1200.0)
    assert d.ok and "forward +Z" in d.cad_axes
    # CAD (X left, Y up, Z forward) of the car-frame point (x forward, y left, z up)
    assert d.tro_after_cad == pytest.approx([d.tro_after[1], d.tro_after[2], d.tro_after[0]], abs=1e-9)
    ref = design_ackermann(load_hardpoints(FRONT), 100.0, 25.0, 1550.0, 1200.0)
    assert d.tro_after == pytest.approx(ref.tro_after, abs=1e-3)


def test_design_says_when_the_target_cannot_be_met():
    from suspkin.design.steering import design_ackermann
    hf, _m = _model()
    d = design_ackermann(hf, 390.0, 25.0, 1550.0, 1200.0, keep="arm")
    assert not d.ok and ("not reached" in d.message or "No geometry" in d.message)


@pytest.mark.parametrize("kw,msg", [({"target_pct": 900.0}, "between"), ({"rack_travel": 0.5}, "rack travel"),
                                    ({"keep": "nothing"}, "keep must be"), ({"keep": "inner"}, "inner wheel angle")])
def test_design_refuses_bad_requests(kw, msg):
    from suspkin.design.steering import SteeringDesignError, design_ackermann
    hf, _m = _model()
    args = {"target_pct": 100.0, "rack_travel": 25.0, "keep": "ratio", **kw}
    with pytest.raises(SteeringDesignError, match=msg):
        design_ackermann(hf, args["target_pct"], args["rack_travel"], 1550.0, 1200.0, keep=args["keep"])


def test_ackermann_cli(capsys):
    from suspkin.__main__ import main
    assert main(["ackermann", GENERIC, "--target", "100"]) == 0
    out = capsys.readouterr().out
    assert "100.0 % Ackermann at 25 mm of rack" in out and "new, right" in out
