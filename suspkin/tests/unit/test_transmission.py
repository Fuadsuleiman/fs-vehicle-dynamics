"""Transmission-angle placard (review_forces #4, D36; outputs.transmission).

Near the ULM019 front tie-rod toggle (rack -27.907 mm) the tie-rod load reached 23.6 kN with status OK and no
placard: the condition-number placard cannot fire before the toggle. These tests failed before the fix (no
``outputs.transmission``, no TRANSMISSION_* placards, no ``near_toggle`` flag, no sweep/CSV channel).
"""
import math
import os

import numpy as np
import pytest
from conftest import ROOT

from suspkin.forces.cases import axle_from_file, cases_from_dict, loads_csv, run_cases, vehicle_from
from suspkin.forces.structure import PatchLoad, corner_loads
from suspkin.model.corner import build_corner
from suspkin.model.hardpoints import load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.transmission import (CRITICAL, WARNING, TransmissionConfig, released_velocity,
                                          transmission_angles, transmission_config)
from suspkin.sweeps import sweep

FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")
REAR = os.path.join(ROOT, "data", "ulm019_rear.yaml")


@pytest.fixture(scope="module")
def front():
    return build_corner(load_hardpoints(FRONT).corners["FL"])


@pytest.fixture(scope="module")
def rear():
    return build_corner(load_hardpoints(REAR).corners["RL"])


def _mu(e, v):
    e, v = np.asarray(e, float), np.asarray(v, float)
    return math.degrees(math.asin(min(1.0, abs(e @ v) / np.linalg.norm(e) / np.linalg.norm(v))))


# ------------------------------------------------------------------------------------- fires near the toggle

def test_placard_fires_on_ulm019_front_approaching_toggle(front):
    """Steer-link μ falls monotonically to 0 as rack -> -27.9 mm; warning below 20°, critical below 10°."""
    mus, levels = [], []
    for r in (0.0, -20.0, -25.0, -27.0, -27.5, -27.8, -27.9):
        rep = solve_pose(front, rack_travel=r).transmission()
        mus.append(rep.angle("steer_link").angle_deg)
        levels.append(rep.placards)
    assert all(a > b for a, b in zip(mus, mus[1:]))
    assert levels[:2] == [[], []]
    assert levels[2] == [WARNING] and levels[3] == [WARNING]            # -25: 19.24°, -27: 10.72°
    assert levels[4] == levels[5] == levels[6] == [CRITICAL]
    assert mus[-1] == pytest.approx(0.916, abs=0.01)
    # the load solve at -27.9 mm (23.6 kN braking in the report) is flagged, still status OK
    cl = corner_loads(front, solve_pose(front, rack_travel=-27.9).q, PatchLoad((-2121.0, 0.0, 1325.0), fx_brake=-2121.0))
    assert cl.ok and CRITICAL in cl.placards and cl.near_toggle
    assert cl.transmission_min_deg == pytest.approx(0.916, abs=0.01)
    assert any(w.startswith("NEAR_TOGGLE") for w in cl.warnings)


def test_placard_raised_by_sweep_channel():
    """Raised from the kinematics: the sweep table carries the angle channels and the 'D' placard."""
    t = sweep(FRONT, bump=(0.0, 0.0, 1.0), steer=(-27.5, 27.5, 2.5))
    for name in ("transmission_steer_link_deg", "transmission_rod_rocker_deg", "transmission_rod_arm_deg"):
        assert t.units[name] == "deg" and np.all(np.isfinite(t[name]))
    row = {float(r): (float(m), p) for r, m, p in zip(t["rack_mm"], t["transmission_steer_link_deg"], t.placards)}
    assert "D TRANSMISSION_CRITICAL" in row[-27.5][1]
    assert "D TRANSMISSION_WARNING" in row[-25.0][1]
    assert "TRANSMISSION" not in row[-22.5][1] and "TRANSMISSION" not in row[27.5][1]
    assert "warning < 20°, critical < 10°" in t.meta["transmission_angle_placard"]


def test_thresholds_are_configurable(front):
    pose = solve_pose(front, rack_travel=-20.0)                       # μ 31.9°
    assert pose.transmission().placards == []
    assert pose.transmission(TransmissionConfig(40.0, 35.0, "test")).placards == [CRITICAL]
    cfg = transmission_config({"transmission_angle_warning_deg": {"value": 35.0}}, source="vehicle block")
    assert (cfg.warning_deg, cfg.critical_deg) == (35.0, 10.0) and "default" in cfg.source
    assert pose.transmission(cfg).placards == [WARNING]
    assert TransmissionConfig().source == "default"
    with pytest.raises(ValueError):
        TransmissionConfig(10.0, 20.0)
    with pytest.raises(ValueError):
        transmission_config({"critical_deg": "x"})


def test_loads_run_flags_near_toggle_results_in_csv(front):
    hf = load_hardpoints(FRONT)
    ax = {"front": axle_from_file(hf)}
    doc = {"schema": "suspkin.loadcases/1",
           "vehicle": {"mu": 1.7, "track_rear_mm": 1200.0, "roll_stiffness_rear": 3e8, "rc_height_rear_mm": 50.0,
                       "unsprung_mass_rear_kg": 19.5, "unsprung_cg_rear_mm": 218.0},
           "placards": {"transmission_angle_critical_deg": 10.0},
           "cases": [{"name": "braking", "ax_g": -1.6, "pose": "ride"}],
           "envelope": {"bump_mm": [0.0], "rack_mm": [0.0, -27.9]}}
    cf = cases_from_dict(doc)
    run = run_cases(ax, vehicle_from(cf.vehicle, ax), cf.cases, cf.envelope,
                    transmission=transmission_config(cf.placards))
    near = [r for r in run.results if r.rack_mm == -27.9]
    ride = [r for r in run.results if r.rack_mm == 0.0]
    assert near and all(r.loads.near_toggle and CRITICAL in r.loads.placards for r in near)
    assert ride and not any(r.loads.near_toggle for r in ride)
    e = run.envelope["compression"]["front:tie_rod"]
    assert e.rack_mm == -27.9 and e.near_toggle and e.transmission_min_deg < 1.0
    csv = loads_csv(run, envelope_rows=True).splitlines()
    head = next(line for line in csv if line.startswith("case,")).split(",")
    i, j = head.index("near_toggle"), head.index("transmission_min_deg")
    rows = [line.split(",") for line in csv if line.startswith("braking,FL,")]
    assert {r[i] for r in rows if r[6] == "-27.900"} == {"yes"}
    assert {r[i] for r in rows if r[6] == "0.000"} == {"no"}
    assert float(next(r for r in rows if r[6] == "-27.900")[j]) == pytest.approx(0.916, abs=0.01)
    with pytest.raises(Exception):
        cases_from_dict({**doc, "placards": {"transmission_angle_critical_deg": 50.0}})


# ------------------------------------------------------------------------------------- quiet at ride height

def test_no_placard_at_ride_height(front, rear):
    for m, steer in ((front, 61.419), (rear, 75.106)):
        rep = solve_pose(m).transmission()
        assert rep.placards == [] and rep.messages == []
        assert rep.angle("steer_link").angle_deg == pytest.approx(steer, abs=1e-3)
        assert rep.angle("rod_rocker").angle_deg > 85.0 and rep.angle("rod_arm").angle_deg > 55.0
        cl = corner_loads(m, solve_pose(m).q, PatchLoad((0.0, 0.0, 1000.0)))
        assert not cl.near_toggle and not any(p.startswith("TRANSMISSION") for p in cl.placards)
    assert rear.hardpoints.topology.steering != "rack"
    assert solve_pose(rear).transmission().angle("steer_link").link == "toe_link"
    t = sweep(REAR, bump=(-30.0, 30.0, 15.0))
    assert not any("TRANSMISSION" in p for p in t.placards)


# ------------------------------------------------------------------------------------- independent geometry

@pytest.mark.parametrize("rack", [0.0, -20.0, -27.0])
def test_steer_link_angle_against_finite_difference_of_positions(front, rack):
    """Independent: the direction TRO moves between two solved poses (rack ± 1e-3 mm), no velocity solve."""
    h = 1e-3
    P = solve_pose(front, rack_travel=rack)
    qa = front.solve(P.q, rack_travel=rack + h).q
    qb = front.solve(P.q, rack_travel=rack - h).q
    S = front.system
    d = S.state(qa).pt("TRO") - S.state(qb).pt("TRO")
    X = S.state(P.q)
    mu_fd = _mu(X.pt("TRO") - X.pt("TRI"), d)
    assert P.transmission().angle("steer_link").angle_deg == pytest.approx(mu_fd, abs=1e-4)


def test_toe_link_angle_against_link_length_perturbation(rear):
    """Independent: lengthen/shorten the toe link by ±1e-4 mm with the wheel centre held; TRO moves along the
    motion the toe link prevents (no SVD)."""
    P = solve_pose(rear)
    S, L = rear.system, rear.p0["L:TRO-TRI"]
    qa = rear.solve(P.q, overrides={"L:TRO-TRI": L + 1e-4}).q
    qb = rear.solve(P.q, overrides={"L:TRO-TRI": L - 1e-4}).q
    d = S.state(qa).pt("TRO") - S.state(qb).pt("TRO")
    X = S.state(P.q)
    mu_fd = _mu(X.pt("TRO") - X.pt("TRI"), d)
    assert P.transmission().angle("steer_link").angle_deg == pytest.approx(mu_fd, abs=1e-3)
    # the bump column alone is useless for a fixed toe link: v_TRO is perpendicular to the link by construction
    V = S.velocity_state(P.qd["wheel_centre_z"])
    assert _mu(X.pt("TRO") - X.pt("TRI"), V.pt("TRO")) < 1e-6


@pytest.mark.parametrize("rack", [0.0, -25.0, -27.8])
def test_released_motion_equals_rack_column_for_a_tie_rod(front, rack):
    P = solve_pose(front, rack_travel=rack)
    row = next(r0 for c, (r0, _) in zip(front.system.constraints, front.system._rows)
               if getattr(c, "label", "") == "tie rod")
    v = front.system.velocity_state(released_velocity(front, P.q, P.p, row)).pt("TRO")
    X = front.system.state(P.q)
    assert _mu(X.pt("TRO") - X.pt("TRI"), v) == pytest.approx(P.transmission().angle("steer_link").angle_deg,
                                                               abs=1e-7)


@pytest.mark.parametrize("bump", [-25.0, 0.0, 25.0])
@pytest.mark.parametrize("path", [FRONT, REAR])
def test_rod_angles_against_fixed_axis_rotation(path, bump):
    """Independent: PI turns about the rocker axis RA1-RA2 and PO about the arm axis UF-UR, so their directions
    of motion are ê × (r − r_axis) from the hardpoints alone."""
    hf = load_hardpoints(path)
    m = build_corner(next(c for c in hf.corners.values() if c.side == "left"))
    P = solve_pose(m, wheel_centre_z=bump)
    X, H = m.system.state(P.q), m.hardpoints.points
    rod = X.pt("PI") - X.pt("PO")
    rep = P.transmission()
    for key, pt, (a, b) in (("rod_rocker", "PI", ("RA1", "RA2")), ("rod_arm", "PO", ("UF", "UR"))):
        e = (H[b] - H[a]) / np.linalg.norm(H[b] - H[a])
        v = np.cross(e, X.pt(pt) - H[a])
        assert rep.angle(key).angle_deg == pytest.approx(_mu(rod, v), abs=1e-6), key


def test_agrees_with_kingpin_measure(front):
    """The D24 geometric (kingpin-axis) angle is a close but different measure; both reach 0 at the toggle."""
    from suspkin.sensitivity import tie_rod_toggle_angle

    for r in (0.0, -20.0, -27.9):
        P = solve_pose(front, rack_travel=r)
        assert P.transmission().angle("steer_link").angle_deg == pytest.approx(tie_rod_toggle_angle(front, P.q),
                                                                               abs=0.1)


# ------------------------------------------------------------------------------------- small angle = large load

def test_small_transmission_angle_is_a_large_tie_rod_load(front):
    """A steer moment M on the upright is reacted by the tie rod with N sin μ ≈ M / r: N grows like 1/sin μ."""
    load = PatchLoad((0.0, 0.0, 0.0), (0.0, 0.0, 1.0e4))
    rows = []
    for r in (0.0, -20.0, -25.0, -27.0, -27.5, -27.8, -27.9):
        P = solve_pose(front, rack_travel=r)
        cl = corner_loads(front, P.q, load)
        mu = cl.transmission_deg["transmission_steer_link_deg"]
        rows.append((mu, abs(cl.member("tie_rod").axial_N), cl.near_toggle))
    ns = [n * math.sin(math.radians(mu)) for mu, n, _ in rows]
    assert max(ns) / min(ns) < 1.01                      # 168 N·(sin μ) at every rack
    assert rows[-1][1] / rows[0][1] > 50 and rows[-1][0] < 1.0 and rows[-1][2]
    assert not rows[0][2]
    brake = PatchLoad((-2121.0, 0.0, 1325.0), fx_brake=-2121.0)
    n0 = abs(corner_loads(front, solve_pose(front).q, brake).member("tie_rod").axial_N)
    n1 = abs(corner_loads(front, solve_pose(front, rack_travel=-27.9).q, brake).member("tie_rod").axial_N)
    assert n1 > 10 * n0


def test_angles_nan_on_failed_pose(front):
    P = solve_pose(front, rack_travel=-28.0)
    assert not P.ok
    rep = P.transmission()
    assert rep.placards == [] and all(math.isnan(a.angle_deg) for a in rep.angles)


def test_design_toggle_constraint_can_use_the_transmission_angle():
    from suspkin.design.problem import problem_from_dict
    from suspkin.sensitivity.hardpoints import OUTPUTS

    doc = {"schema": "suspkin.design/1", "hardpoints": FRONT, "corner": "FL",
           "variables": {"TRO": {"y": [-5, 5]}},
           "targets": [{"output": "toe_deg", "value": 0.0, "tolerance": 1.0}],
           "constraints": [{"type": "toggle", "rack": 25, "measure": "transmission"}]}
    p = problem_from_dict(doc)
    names = [c.quantity.name for c in p.output_constraints]
    assert names == ["transmission_steer_link_deg @ rack_travel=+25", "transmission_steer_link_deg @ rack_travel=-25"]
    assert all(c.lo == 10.0 for c in p.output_constraints)          # the critical DEFAULT
    with pytest.raises(Exception):
        problem_from_dict({**doc, "constraints": [{"type": "toggle", "rack": 25, "measure": "nope"}]})
    p2 = problem_from_dict({**doc, "constraints": [{"type": "toggle", "rack": 25}],
                            "options": {"transmission_angle_critical_deg": 15.0}})
    assert p2.output_constraints[0].quantity.name.startswith("tie_rod_toggle_angle_deg")
    assert p2.output_constraints[0].lo == 15.0
    m = build_corner(load_hardpoints(FRONT).corners["FL"])
    P = solve_pose(m, rack_travel=-25.0)
    assert OUTPUTS["transmission_steer_link_deg"](m, P.q, P.p) == pytest.approx(
        transmission_angles(m, P.q, P.p).angle("steer_link").angle_deg, abs=1e-12)
