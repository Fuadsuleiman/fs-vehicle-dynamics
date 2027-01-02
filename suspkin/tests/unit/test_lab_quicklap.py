"""Setup lab and quick lap (dynamics.lab, dynamics.quicklap) and their routes.

The lab's numbers are checked against independent references: the static roll-stiffness functions of the vehicle
branch, the bar's closed form, the direction every textbook gives for a bar change, and the quasi-static solver's own
loads. The quick lap is checked against closed forms on a constant-radius circle and a straight, the points against
the rules' formula at its end points, and the envelope against the pure limits it must contain."""
from __future__ import annotations

import json
import math
import os
import urllib.error
import urllib.request

import numpy as np
import pytest

from suspkin.dynamics import lab
from suspkin.dynamics import quicklap as ql
from suspkin.dynamics.model import G
from suspkin.dynamics.setup import load_setup

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BASE = os.path.join(ROOT, "data", "examples", "generic_fs_car", "dynamics", "baseline.yaml")


@pytest.fixture(scope="module")
def setup():
    return load_setup(BASE)


@pytest.fixture(scope="module")
def base(setup):
    return lab.solve_setup(setup, {}, n=9, longitudinal=True)


@pytest.fixture(scope="module")
def envelope(setup):
    car, _ = lab.lab_car(setup, {})
    return car, ql.measure_envelope(car)


# ------------------------------------------------------------------------------------------------- lab

def test_knobs_carry_the_setup_values(setup):
    k = {x["id"]: x for x in lab.knob_values(setup)["knobs"]}
    # every knob but the tyre pressure: this setup's tyre file is MF 5.2, which has no pressure terms
    assert list(k) == [i for i in lab.KNOBS if i != "pressure"]
    assert k["spring_front"]["value"] == pytest.approx(float(setup.get("springs.front.rate_N_per_mm")))
    assert k["front_weight"]["value"] == pytest.approx(100 * float(setup.get("mass.front_weight_fraction")))
    assert k["arb_front"]["value"] == 0.0 and k["grip"]["value"] == 1.0
    for x in k.values():
        assert x["min"] <= x["value"] <= x["max"] and x["step"] > 0


def test_bar_knob_is_the_roll_stiffness_it_adds(setup):
    """300 N·m/deg asked for is 300 N·m/deg in the built car (the exact lever kinematics of the bar geometry)."""
    car, info = lab.lab_car(setup, {"arb_front": 300.0, "arb_rear": 120.0})
    assert car.info["k_phi_arb_Nm_per_deg"][0] == pytest.approx(300.0, rel=1e-6)
    assert car.info["k_phi_arb_Nm_per_deg"][1] == pytest.approx(120.0, rel=1e-6)
    # K_bar (dθ/dφ)² = K_φ
    for i in range(2):
        assert car.info["arb_bar_Nm_per_deg"][i] * info["twist_per_roll"][i] ** 2 == pytest.approx((300.0, 120.0)[i], rel=1e-6)


def test_bar_without_geometry_takes_the_nominal_lever_and_says_so(setup):
    s = setup.with_values({"arb.front.geometry": None, "arb.rear.geometry": None})
    car, info = lab.lab_car(s, {"arb_front": 250.0})
    assert info["lever_assumed"] == [True, True]
    assert car.info["k_phi_arb_Nm_per_deg"][0] == pytest.approx(250.0, rel=1e-6)
    r = lab.solve_setup(s, {"arb_front": 250.0}, n=7)
    assert any("assumed lever" in n for n in r["notes"])
    # the roll stiffness and so the attitude are those of the car with the real lever
    ref = lab.solve_setup(setup, {"arb_front": 250.0}, n=7)
    assert r["kpi"]["roll_gradient_deg_per_g"] == pytest.approx(ref["kpi"]["roll_gradient_deg_per_g"], rel=0.01)
    assert r["kpi"]["lltd_front_pct"] == pytest.approx(ref["kpi"]["lltd_front_pct"], abs=0.3)


def test_static_numbers_against_the_vehicle_branch(base):
    """Roll stiffness from the springs and the body-to-ground roll gradient: the kinematics branch's values."""
    from suspkin.server.session import Session
    from suspkin.vehicle.static import NM_PER_DEG, roll_stiffness
    s = Session()
    s.open(example="generic_fs_car")
    rs = roll_stiffness(s._vm, {}, {ax: s.spring_rate(ax) for ax in ("front", "rear")})
    k = base["kpi"]
    assert k["k_phi_springs_Nm_per_deg"][0] == pytest.approx(rs.k_phi_springs_front_Nmm_per_rad * NM_PER_DEG, rel=2e-3)
    assert k["k_phi_springs_Nm_per_deg"][1] == pytest.approx(rs.k_phi_springs_rear_Nmm_per_rad * NM_PER_DEG, rel=2e-3)
    # the full model has the aero load and the exact kinematics on top of the static formula: within 5 %
    assert k["roll_gradient_deg_per_g"] == pytest.approx(rs.roll_gradient_body_ground_deg_per_g, rel=0.05)
    assert k["lltd_front_pct"] == pytest.approx(rs.lltd_front_tyres_pct, abs=1.5)


def test_sweep_is_the_quasi_static_solve(setup, base):
    from suspkin.dynamics.qss import QuasiStatic
    car, _ = lab.lab_car(setup, {})
    q = QuasiStatic(car)
    p = base["points"][4]
    r = q.solve(50.0 / 3.6, 0.0, p["ay_g"] * G)
    assert p["Fz"] == pytest.approx([float(x) for x in r["Fz"]], rel=1e-9)
    # vertical balance: the four loads carry the weight and the downforce at every point. The acceleration is
    # horizontal, so rolling the body must not load the tyres (it did by M a sin(roll) when the d'Alembert
    # acceleration was left along the rolled body's axes)
    for pt in base["points"]:
        assert sum(pt["Fz"]) == pytest.approx(sum(base["points"][0]["Fz"]), rel=1.5e-3)
    assert base["points"][0]["roll_deg"] == pytest.approx(0.0, abs=1e-6)
    assert base["points"][0]["understeer_deg"] == pytest.approx(0.0, abs=1e-9)
    # a left turn loads the right wheels and rolls the body right side down
    last = base["points"][-1]
    assert last["Fz"][1] > last["Fz"][0] and last["Fz"][3] > last["Fz"][2] and last["roll_deg"] > 0


def test_wheel_loads_sum_to_the_weight_without_aero(setup):
    """No wing: the four loads are M g at any lateral or longitudinal acceleration, to 0.05 %."""
    from suspkin.dynamics.qss import QuasiStatic
    car, _ = lab.lab_car(setup, {"cla": 0.0})
    q = QuasiStatic(car)
    W = car.params.M_total * G
    for ax, ay in ((0.0, 0.6), (0.0, 1.3), (-1.2, 0.0), (0.5, 0.0), (-0.7, 0.8)):
        r = q.solve(50.0 / 3.6, ax * G, ay * G)
        assert r["ok"] and float(np.sum(r["Fz"])) == pytest.approx(W, rel=5e-4), (ax, ay)
    # and the lateral transfer is the moment balance of the whole car about the ground: ΔFz T/2 summed = M ay h
    r = q.solve(50.0 / 3.6, 0.0, 1.0 * G)
    Fz = np.asarray(r["Fz"], float)
    tf, tr = float(car.info["track_front_m"]), float(car.info["track_rear_m"])
    moment = (Fz[1] - Fz[0]) * tf / 2 + (Fz[3] - Fz[2]) * tr / 2
    h = float(car.info["cg_total_m"][2])
    assert moment == pytest.approx(car.params.M_total * G * h, rel=0.03)        # the CG moves a little with roll


def test_limit_is_the_feasibility_boundary(setup, base):
    from suspkin.dynamics.qss import QuasiStatic
    car, _ = lab.lab_car(setup, {})
    q = QuasiStatic(car)
    a = base["kpi"]["ay_max_g"] * G
    assert q.feasible(50.0 / 3.6, 0.0, a - 0.02 * G) and not q.feasible(50.0 / 3.6, 0.0, a + 0.03 * G)
    k = base["kpi"]
    assert max(k["util_front_at_limit"], k["util_rear_at_limit"]) == pytest.approx(1.0, abs=0.01)
    assert k["limiting_axle"] == ("front" if k["util_front_at_limit"] >= k["util_rear_at_limit"] else "rear")
    assert 1.0 < k["brake_max_g"] < 3.0 and 0.3 < k["drive_max_g"] < 2.5 and k["pitch_gradient_deg_per_g"] > 0


def test_bars_move_the_balance_the_textbook_way(setup, base):
    """A front bar raises the front share of the load transfer and adds understeer; a rear bar does the opposite;
    both lower the roll gradient (Milliken ch. 18)."""
    f = lab.solve_setup(setup, {"arb_front": 400.0}, n=9)["kpi"]
    r = lab.solve_setup(setup, {"arb_rear": 400.0}, n=9)["kpi"]
    b = base["kpi"]
    assert f["lltd_front_pct"] > b["lltd_front_pct"] + 3 and r["lltd_front_pct"] < b["lltd_front_pct"] - 3
    assert f["understeer_gradient_deg_per_g"] > b["understeer_gradient_deg_per_g"] > r["understeer_gradient_deg_per_g"]
    assert f["roll_gradient_deg_per_g"] < b["roll_gradient_deg_per_g"] and r["roll_gradient_deg_per_g"] < b["roll_gradient_deg_per_g"]
    assert f["k_phi_arb_Nm_per_deg"] == pytest.approx([400.0, 0.0], abs=1e-3)


def test_other_knobs(setup, base):
    b = base["kpi"]
    # 10 % less friction: a little less than 10 % of the cornering limit is lost, because the smaller load transfer
    # gives part of it back through the tyre's load sensitivity
    low = lab.solve_setup(setup, {"grip": 0.9}, n=7)["kpi"]["ay_max_g"]
    assert 0.90 * b["ay_max_g"] - 0.01 <= low <= 0.95 * b["ay_max_g"]
    assert lab.solve_setup(setup, {"cg_height": 330.0}, n=7)["kpi"]["roll_gradient_deg_per_g"] > b["roll_gradient_deg_per_g"]
    assert lab.solve_setup(setup, {"mass": 300.0}, n=7)["kpi"]["mass_kg"] == pytest.approx(300.0)
    no_aero = lab.solve_setup(setup, {"cla": 0.0}, n=7)["kpi"]
    assert no_aero["downforce_N"] == pytest.approx(0.0, abs=2.0) and no_aero["ay_max_g"] < b["ay_max_g"]
    stiff = lab.solve_setup(setup, {"spring_front": 90.0}, n=7)["kpi"]
    assert stiff["ride_frequency_Hz"][0] > b["ride_frequency_Hz"][0] and stiff["ride_frequency_Hz"][1] == pytest.approx(b["ride_frequency_Hz"][1])


def test_braking_into_the_corner_costs_lateral_grip(setup, base):
    r = lab.solve_setup(setup, {}, ax_g=-0.8, n=7)
    assert r["ax_g"] == pytest.approx(-0.8) and r["kpi"]["ay_max_g"] < base["kpi"]["ay_max_g"] - 0.2
    assert r["points"][0]["pitch_deg"] > 0.05                  # nose down


def test_yaw_moment_diagram(setup, base):
    """The diagram against what it must reduce to: point symmetry, zero at the origin, the control moment a C_f
    with C_f taken straight from the tyre model, a static margin whose sign follows the weight distribution and
    the understeer gradient, and a trim limit next to the feasibility limit."""
    y = base["ymd"]
    a, N = np.array(y["ay_g"]), np.array(y["N_Nm"])
    assert y["converged"] and a.shape == N.shape == (13, 13)
    assert np.allclose(a, -a[::-1, ::-1], atol=1e-6) and np.allclose(N, -N[::-1, ::-1], atol=1e-3)
    assert abs(a[6, 6]) < 1e-6 and abs(N[6, 6]) < 1e-3
    # more steer to the left at no body slip: more lateral acceleration to the left
    assert np.all(np.diff(a[6, 4:9]) > 0)
    car, _ = lab.lab_car(setup, {})
    p = car.params
    fz = float(base["points"][0]["Fz"][0])
    h = math.radians(0.25)
    f = [float(np.asarray(p.tyre.fy0(np.array([fz]), np.array([s * h]), np.zeros(1))["Fy0"])[0]) for s in (1, -1)]
    c_front = 2.0 * abs(f[0] - f[1]) / 0.5                                  # N/deg, both front tyres, no camber
    assert y["front_cornering_stiffness_N_per_deg"] == pytest.approx(c_front, rel=0.03)
    arm = float(p.x_axle[0]) - float(car.info["cg_total_m"][0])
    # a C_f, plus the small rear force the load transfer of that lateral acceleration makes through the camber thrust
    assert y["control_Nm_per_deg"] == pytest.approx(y["front_cornering_stiffness_N_per_deg"] * arm, rel=0.04)
    assert y["ay_trim_g"] == pytest.approx(base["kpi"]["ay_max_g"], rel=0.05)
    nose = lab.solve_setup(setup, {"front_weight": 54.0}, n=9, longitudinal=True)
    tail = lab.solve_setup(setup, {"front_weight": 42.0}, n=9, longitudinal=True)
    assert nose["kpi"]["static_margin_pct"] > 1.0 > -1.0 > tail["kpi"]["static_margin_pct"]
    assert nose["kpi"]["understeer_gradient_deg_per_g"] > 0 > tail["kpi"]["understeer_gradient_deg_per_g"]
    # the quick solve (while a slider moves) does not compute it
    assert lab.solve_setup(setup, {}, n=7)["ymd"] is None


def test_arb_for_targets_is_met_on_the_model(setup):
    a = lab.arb_for_targets(setup, {}, 0.60, 52.0)
    assert a["ok"], a
    r = lab.solve_setup(setup, {"arb_front": a["arb_front"], "arb_rear": a["arb_rear"]}, n=9)["kpi"]
    assert r["roll_gradient_deg_per_g"] == pytest.approx(0.60, abs=0.01) and r["lltd_front_pct"] == pytest.approx(52.0, abs=0.3)
    bad = lab.arb_for_targets(setup, {}, 1.5, 50.0)            # softer than the springs alone: no bar can do it
    assert not bad["ok"] and "cannot be met" in bad["message"]


@pytest.mark.parametrize("ch,kw,msg", [({"spring_front": 5000.0}, {}, "between"), ({"nonsense": 1.0}, {}, None),
                                       ({}, {"speed_kph": 900.0}, "speed"), ({"mass": float("nan")}, {}, "finite")])
def test_lab_refuses_bad_requests(setup, ch, kw, msg):
    with pytest.raises((lab.LabError, Exception), match=msg):
        lab.solve_setup(setup, ch, **kw)


# ------------------------------------------------------------------------------------------------- envelope and lap

def test_envelope_contains_the_pure_limits(envelope):
    from suspkin.dynamics.qss import QuasiStatic
    car, env = envelope
    q = QuasiStatic(car)
    i = 2
    V = float(env.speeds[i])
    assert q.feasible(V, 0.0, env.ay_max[i] - 0.03 * G) and not q.feasible(V, 0.0, env.ay_max[i] + 0.05 * G)
    assert q.feasible(V, env.drive[i, 0] - 0.03 * G, 0.0) and q.feasible(V, -(env.brake[i, 0] - 0.03 * G), 0.0)
    # the boundary falls from the straight-line limit to zero at the cornering limit, never rising on the way (flat
    # where the motor's power is the limit; 0.02 m/s² is the bisection's resolution)
    for tab in (env.drive, env.brake):
        assert np.all(np.diff(tab, axis=1) <= 0.02) and np.allclose(tab[:, -1], 0.0)
    assert env.ax(V, 0.0, True) == pytest.approx(env.drive[i, 0]) and env.ax(V, 10 * G, False) == 0.0


def test_combined_points_are_feasible_and_inside_the_ellipse(envelope):
    """The measured combined boundary is feasible on the model and never outside the ellipse of the pure limits by
    more than the bisection tolerance (the ellipse is the optimistic assumption it replaces)."""
    from suspkin.dynamics.qss import QuasiStatic
    car, env = envelope
    q = QuasiStatic(car)
    i = 2
    V = float(env.speeds[i])
    for f in (0.4, 0.7):
        ay = f * env.ay_max[i]
        for drive, sign, tab in ((True, 1.0, env.drive), (False, -1.0, env.brake)):
            ax = env.ax(V, ay, drive)
            assert ql.feasible(q, V, sign * 0.93 * ax, 0.97 * ay, "axle")
            assert ax <= tab[i, 0] * math.sqrt(1 - f * f) * 1.03
    tyre = ql.measure_envelope(car, criterion="tyre")
    assert np.all(tyre.brake <= env.brake + 0.02 * G) and np.allclose(tyre.ay_max, env.ay_max)


def test_profile_on_a_circle_and_a_straight(envelope):
    """Constant radius: v² / R = the cornering limit at that speed. A straight from rest: v² = 2 ∫ a ds."""
    from types import SimpleNamespace
    _car, env = envelope
    R = 20.0
    s = np.linspace(0.0, 200.0, 801)
    v = ql.speed_profile(SimpleNamespace(s=s, kappa=np.full(len(s), 1 / R)), env, 1.0, v_start=1e9)
    vc = float(v[len(v) // 2])
    assert vc * vc / R == pytest.approx(env.ay(vc), rel=2e-3)
    half = ql.speed_profile(SimpleNamespace(s=s, kappa=np.full(len(s), 1 / R)), env, 0.8, v_start=1e9)
    assert half[len(v) // 2] ** 2 / R == pytest.approx(0.8 * env.ay(float(half[len(v) // 2])), rel=2e-3)
    st = ql.speed_profile(SimpleNamespace(s=s, kappa=np.zeros(len(s))), env, 1.0, v_start=0.0, v_cap=200.0)
    assert st[0] == 0.0 and np.all(np.diff(st) > 0)
    ds = s[1] - s[0]
    e = sum(env.ax(float(st[i]), 0.0, True) * ds for i in range(40))
    assert st[40] ** 2 == pytest.approx(2 * e, rel=1e-6)


def test_events_times_and_energy(envelope):
    car, env = envelope
    ev = ql.events(car, pct=1.0)
    e = ev["events"]
    assert list(e) == ["acceleration", "skidpad", "autocross", "endurance"]
    assert e["acceleration"]["length_m"] == pytest.approx(75.0) and 2.5 < e["acceleration"]["time_s"] < 6.0
    # skidpad: a circle of the rules' radius at the cornering limit
    rc = 0.5 * (15.25 + 3.0)
    t = e["skidpad"]["time_s"]
    v = 2 * math.pi * rc / t
    assert v * v / rc == pytest.approx(env.ay(v), rel=0.02)
    assert e["endurance"]["time_s"] == pytest.approx(e["endurance"]["lap_time_s"] * e["endurance"]["laps"])
    assert e["endurance"]["laps"] == pytest.approx(ql.ENDURANCE_KM * 1e3 / e["endurance"]["length_m"])
    for r in e.values():
        assert r["energy_battery_kWh"] >= r["energy_wheel_kWh"] > 0 and r["v_max_kph"] >= r["v_mean_kph"] > 0
    slower = ql.events(car, pct=0.9)["events"]
    assert all(slower[k]["time_s"] > e[k]["time_s"] for k in e)
    assert sorted(ev["assumed_t_min"]) == sorted(e) and ev["points_max"] == 450.0


def test_score_is_the_rules_formula():
    r = ql.RULES["skidpad"]
    assert ql.score("skidpad", 5.0, 5.0) == pytest.approx(r["points"])
    assert ql.score("skidpad", 5.0 * r["tmax"], 5.0) == pytest.approx(r["pmin"] * r["points"])
    assert ql.score("skidpad", 99.0, 5.0) == pytest.approx(r["pmin"] * r["points"])
    t = 5.5
    want = (50 - 2.5) * ((6.75 - t) / (6.75 - 5.0)) ** 2 + 2.5          # D 9.1.1 by hand: T_max = 1.35 T_min
    assert ql.score("skidpad", t, 5.0) == pytest.approx(want)
    assert ql.score("endurance", 1500.0, 1400.0) == pytest.approx((250 - 25) * ((2100 - 1500) / 700) ** 2 + 25)
    assert ql.score("acceleration", 3.0, 4.0) == pytest.approx(50.0)     # quicker than the stated fastest: full points


def test_sensitivity_signs(setup):
    r = ql.sensitivity(setup, {}, ["mass", "grip", "cla"], pct=1.0)
    rows = {x["id"]: x for x in r["rows"]}
    assert rows["mass"]["dt"]["autocross"] > 0 and rows["mass"]["dpoints_total"] < 0
    assert rows["grip"]["dt"]["skidpad"] < 0 and rows["grip"]["dpoints_total"] > 0
    assert rows["cla"]["dt"]["skidpad"] < 0
    assert [x["id"] for x in r["rows"]] == sorted(rows, key=lambda k: -abs(rows[k]["dpoints_total"]))
    with pytest.raises(ql.QuickLapError, match="unknown"):
        ql.sensitivity(setup, {}, ["wings"])


def test_quick_lap_refuses_rigs(envelope):
    car, env = envelope
    with pytest.raises(ql.QuickLapError, match="event or a track"):
        ql.lap(car, {"kind": "rig4"}, env=env)
    with pytest.raises(ql.QuickLapError, match="between 0.5 and 1.0"):
        ql.lap(car, {"kind": "skidpad"}, pct=1.4, env=env)


# ------------------------------------------------------------------------------------------------- routes

@pytest.fixture(scope="module")
def server():
    from suspkin.server.http import start_in_thread
    httpd, app, port = start_in_thread("t")
    yield f"http://127.0.0.1:{port}", app
    httpd.shutdown()


def call(base, path, body=None):
    req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                 method="GET" if body is None else "POST",
                                 headers={"X-Suspkin-Token": "t", "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=600) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_routes(server, tmp_path):
    base, app = server
    assert call(base, "/api/numbers")[0] == 400                 # no car open
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    st, n = call(base, "/api/numbers")
    assert st == 200 and [g["id"] for g in n["groups"]][-1] == "steering"
    out = tmp_path / "numbers.csv"
    assert call(base, "/api/numbers/save", {"path": str(out)})[0] == 200 and out.read_text().startswith("group,name")
    assert call(base, "/api/numbers/save", {"path": str(out)})[0] == 400          # exists, no overwrite
    assert call(base, "/api/numbers/save", {"path": "relative.csv"})[0] == 400
    st, lk = call(base, "/api/steering/lock")
    assert st == 200 and lk["available"] and len(lk["rows"]) == 10
    st, d = call(base, "/api/steering/design", {"target_pct": 80.0, "keep": "lateral"})
    assert st == 200 and d["ok"] and d["after"]["ackermann_pct"] == pytest.approx(80.0, abs=0.5)
    assert call(base, "/api/steering/design", {"target_pct": "x"})[0] == 400
    # applying the point as an ordinary edit gives the designed Ackermann in the lock table
    assert call(base, "/api/edit", {"axle": "front", "key": "TRO", "xyz": d["tro_after"]})[0] == 200
    assert call(base, "/api/steering/lock")[1]["full"]["ackermann_pct"] == pytest.approx(80.0, abs=0.5)
    assert call(base, "/api/edit", {"axle": "front", "key": "TRO", "xyz": None})[0] == 200
    st, ls = call(base, "/api/lab/state")
    # the setup knobs (no pressure with an MF 5.2 tyre) and the open car's camber and ride height
    assert st == 200 and len(ls["knobs"]) == len(lab.KNOBS) - 1 + len(lab.GEO_KNOBS) and ls["car"]
    st, a = call(base, "/api/lab/solve", {"changes": {"arb_rear": 300.0}, "n": 7})
    assert st == 200 and a["kpi"]["k_phi_arb_Nm_per_deg"][1] == pytest.approx(300.0, abs=0.01) and len(a["points"]) == 7
    assert call(base, "/api/lab/solve", {"changes": {"wings": 1}})[0] == 400
    assert call(base, "/api/lab/solve", {"changes": {"arb_rear": 1e9}})[0] == 400
    st, t = call(base, "/api/lab/arb_targets", {"changes": {}, "roll_gradient": 0.6, "lltd_pct": 52.0})
    assert st == 200 and t["ok"]
    st, ap = call(base, "/api/lab/apply", {"changes": {"spring_front": 55.0, "arb_rear": 200.0}})
    assert st == 200 and "springs.front.rate_N_per_mm" in ap["changed"] and ap["dirty"]["simulation"]
    fields = {f["key"]: f["value"] for f in call(base, "/api/sim/setup")[1]["fields"]}
    assert fields["springs.front.rate_N_per_mm"] == pytest.approx(55.0)
    # the sent setup is the lab's baseline now
    knobs = {k["id"]: k["value"] for k in call(base, "/api/lab/state")[1]["knobs"]}
    assert knobs["spring_front"] == pytest.approx(55.0) and knobs["arb_rear"] == pytest.approx(200.0, abs=0.01)
    st, info = call(base, "/api/quick/info")
    assert st == 200 and info["rules"]["endurance"]["points"] == 250.0 and len(info["steps"]) == len(ql.STEPS) + len(ql.GEO_STEPS)
    st, ev = call(base, "/api/quick/events", {"pct": 95, "t_min": {"skidpad": 4.0}})
    assert st == 200 and "skidpad" not in ev["assumed_t_min"] and ev["events"]["skidpad"]["t_min_s"] == 4.0
    assert len(ev["gg"]) == 3 and ev["events"]["autocross"]["trace"]["s_m"]
    assert call(base, "/api/quick/events", {"pct": 95, "autocross": {"kind": "csv", "path": "x.csv"}})[0] == 400
    assert call(base, "/api/quick/events", {"pct": 95, "t_min": {"skidpad": -1}})[0] == 400
    st, sn = call(base, "/api/quick/sensitivity", {"pct": 95, "steps": ["mass"]})
    assert st == 200 and sn["rows"][0]["id"] == "mass" and sn["rows"][0]["dt"]["endurance"] > 0


def test_availability_check_does_not_load_the_cad_kernel():
    """The start screen asks whether STEP files can be read every time it shows. Importing OpenCascade for the answer
    took 10 to 30 s with the interpreter lock held, and every other request waited behind it: the home screen
    stuttered and its buttons seemed dead. The module is looked up, never imported."""
    import subprocess
    import sys
    code = ("import sys, time; t = time.perf_counter(); from suspkin.server.welcome import cad_available; "
            "a = cad_available(); dt = time.perf_counter() - t; "
            "assert isinstance(a, bool); assert 'OCP' not in sys.modules, 'the kernel was imported'; "
            "assert dt < 5.0, dt; print('ok')")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0 and "ok" in r.stdout, r.stderr[-400:]


def test_an_unbuildable_car_is_said_in_words(setup, server, monkeypatch):
    """A car that does not settle on its springs is a setup to fix, not an internal error: the lab and the lap time
    answer 400 with what to check."""
    def no_rest(_s):
        raise RuntimeError("static equilibrium not found: The iteration is not making good progress,\n as measured")
    monkeypatch.setattr("suspkin.dynamics.build.build_car", no_rest)
    with pytest.raises(lab.LabError, match="cannot be built") as ei:
        lab.lab_car(setup, {"mass": 301.0})                         # a key the cache has not seen
    assert "Simulation tab" in str(ei.value) and "\n" not in str(ei.value)
    base, _app = server
    assert call(base, "/api/open", {"example": "generic_fs_car"})[0] == 200
    st, r = call(base, "/api/lab/solve", {"changes": {"mass": 302.0}})
    assert st == 400 and "cannot be built" in r["error"]
