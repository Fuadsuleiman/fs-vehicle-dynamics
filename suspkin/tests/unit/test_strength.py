"""Link safety factors, anti-roll bar sizing, the heave spring and the yaw moment diagram under braking.

Closed forms checked by hand formulas written out here; the server's link table is rebuilt from the forces route and
the hardpoints, so it is never compared with itself."""
from __future__ import annotations

import json
import math
import os
import urllib.error
import urllib.request

import numpy as np
import pytest

from suspkin.strength import StrengthError, bar_options, bar_rate, link_check, material, tube

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BASE = os.path.join(ROOT, "data", "examples", "generic_fs_car", "dynamics", "baseline.yaml")
STEEL = material("steel_4130_n")


def test_tube_section():
    t = tube(16.0, 1.5)
    assert t["id_mm"] == pytest.approx(13.0)
    assert t["area_mm2"] == pytest.approx(math.pi / 4 * (16 ** 2 - 13 ** 2))
    assert t["I_mm4"] == pytest.approx(math.pi / 64 * (16 ** 4 - 13 ** 4)) and t["J_mm4"] == pytest.approx(2 * t["I_mm4"])
    solid = tube(10.0, 5.0)
    assert solid["id_mm"] == 0.0 and solid["r_gyration_mm"] == pytest.approx(2.5)          # d / 4 for a solid bar
    for od, wall in ((0.0, 1.0), (16.0, 9.0), (float("nan"), 1.0), (16.0, -1.0)):
        with pytest.raises(StrengthError):
            tube(od, wall)


def test_link_euler_and_johnson_by_hand():
    E, sy = STEEL["E_MPa"], STEEL["yield_MPa"]
    t = tube(12.0, 1.0)
    # slender: Euler
    c = link_check(600.0, 0.0, 1000.0, 12.0, 1.0, STEEL)
    assert c["buckling_method"] == "Euler" and c["slenderness"] == pytest.approx(600.0 / t["r_gyration_mm"])
    assert c["buckling_load_N"] == pytest.approx(math.pi ** 2 * E * t["I_mm4"] / 600.0 ** 2)
    assert c["sf_buckling"] == pytest.approx(c["buckling_load_N"] / 1000.0) and c["sf_yield_tension"] is None
    assert c["sf_yield_compression"] == pytest.approx(sy * t["area_mm2"] / 1000.0)
    assert c["sf_min"] == pytest.approx(c["sf_buckling"]) and c["governs"] == "buckling"
    # stocky: Johnson, below the yield load and above Euler's promise capped by yield
    s = link_check(150.0, 0.0, 1000.0, 12.0, 1.0, STEEL)
    lam = 150.0 / t["r_gyration_mm"]
    assert s["buckling_method"] == "Johnson"
    assert s["buckling_load_N"] == pytest.approx(sy * t["area_mm2"] * (1 - sy * lam ** 2 / (4 * math.pi ** 2 * E)))
    assert s["buckling_load_N"] < s["yield_load_N"]
    # the two curves meet at the transition slenderness, at half the yield load
    L_c = math.sqrt(2 * math.pi ** 2 * E / sy) * t["r_gyration_mm"]
    a, b = link_check(L_c * 0.999, 0, 1, 12.0, 1.0, STEEL), link_check(L_c * 1.001, 0, 1, 12.0, 1.0, STEEL)
    assert a["buckling_method"] == "Johnson" and b["buckling_method"] == "Euler"
    assert a["buckling_load_N"] == pytest.approx(b["buckling_load_N"], rel=5e-3) == pytest.approx(0.5 * a["yield_load_N"], rel=5e-3)
    # fixed ends carry four times the pinned Euler load (a link long enough to stay in Euler's range at K = 0.5)
    assert link_check(1200.0, 0, 1, 12.0, 1.0, STEEL, end_factor=0.5)["buckling_load_N"] == pytest.approx(
        4 * link_check(1200.0, 0, 1, 12.0, 1.0, STEEL)["buckling_load_N"])
    # tension only: no buckling; no load: no factor
    tn = link_check(300.0, 2000.0, 0.0, 16.0, 1.5, STEEL)
    assert tn["sf_buckling"] is None and tn["sf_min"] == pytest.approx(tn["yield_load_N"] / 2000.0) and tn["governs"] == "yield in tension"
    assert link_check(300.0, 0.0, 0.0, 16.0, 1.5, STEEL)["sf_min"] is None
    assert tn["mass_g"] == pytest.approx(tube(16.0, 1.5)["area_mm2"] * 300.0 * 7850e-6)


def test_bar_sizing_by_hand():
    mat = material("steel_42crmo4_qt")
    G = mat["G_MPa"]
    rate, L, twist = 60.0, 500.0, 8.0
    b = bar_options(rate, L, mat, twist_deg=twist)
    K = rate * 1e3 * 180 / math.pi
    assert b["solid"]["od_mm"] == pytest.approx((32 * K * L / (math.pi * G)) ** 0.25)
    assert bar_rate(b["solid"]["od_mm"], b["solid"]["od_mm"] / 2, L, mat) == pytest.approx(rate)
    assert len(b["hollow"]) >= 5
    for h in b["hollow"]:
        assert bar_rate(h["od_mm"], h["wall_mm"], L, mat) == pytest.approx(rate, rel=1e-9)        # same rate
        assert h["mass_g"] < b["solid"]["mass_g"] and h["mass_saving_pct"] > 0                    # for less mass
        # τ = T r / J with T = K θ, written with the section, not with G θ D / 2 L
        J = tube(h["od_mm"], h["wall_mm"])["J_mm4"]
        assert h["shear_stress_MPa"] == pytest.approx(K * math.radians(twist) * h["od_mm"] / 2 / J, rel=1e-9)
        assert h["sf_shear"] == pytest.approx(mat["yield_MPa"] / math.sqrt(3) / h["shear_stress_MPa"])
    # a larger tube is lighter and more stressed at the same twist
    assert [h["mass_g"] for h in b["hollow"]] == sorted((h["mass_g"] for h in b["hollow"]), reverse=True)
    assert [h["sf_shear"] for h in b["hollow"]] == sorted((h["sf_shear"] for h in b["hollow"]), reverse=True)
    nt = bar_options(rate, L, mat)
    assert nt["solid"]["sf_shear"] is None and nt["solid"]["max_twist_deg"] == pytest.approx(
        math.degrees(mat["yield_MPa"] / math.sqrt(3) * 2 * L / (G * nt["solid"]["od_mm"])))
    assert bar_options(rate, L, mat, ods_mm=[5.0])["hollow"] == []                                 # too small to be this stiff
    softer = bar_options(rate, L, material("aluminium_7075_t6"))
    assert softer["solid"]["od_mm"] > b["solid"]["od_mm"]
    with pytest.raises(StrengthError):
        bar_options(0.0, L, mat)
    with pytest.raises(StrengthError):
        material("unobtainium")
    assert material("steel_s355", {"yield_MPa": 420.0})["yield_MPa"] == 420.0


# ------------------------------------------------------------------------------------------------- routes

@pytest.fixture(scope="module")
def server():
    from suspkin.server.http import start_in_thread
    httpd, app, port = start_in_thread("t")
    yield f"http://127.0.0.1:{port}"
    httpd.shutdown()


def call(base, path, body=None):
    req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                 method="GET" if body is None else "POST",
                                 headers={"X-Suspkin-Token": "t", "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_link_table_is_the_forces_route_and_the_hardpoints(server):
    assert call(server, "/api/strength/links", {})[0] == 400                      # no car open
    assert call(server, "/api/open", {"example": "generic_fs_car"})[0] == 200
    st, info = call(server, "/api/strength/info")
    assert st == 200 and {m["id"] for m in info["materials"]} >= {"steel_4130_n", "aluminium_7075_t6"}
    st, r = call(server, "/api/strength/links", {})
    assert st == 200 and r["ok"] and [c["name"] for c in r["cases"]] == ["braking", "cornering", "bump_3g", "brake_corner"]
    cases = call(server, "/api/forces/cases")[1]["cases"]
    worst: dict = {}
    for c in cases:
        f = call(server, "/api/forces", {"case": {k: c[k] for k in ("name", "ax_g", "ay_g", "vertical_g")}})[1]
        for cid, corner in f["corners"].items():
            axle = "front" if cid[0] == "F" else "rear"
            for m in corner["members"]:
                w = worst.setdefault((axle, m["name"]), [0.0, 0.0])
                w[0], w[1] = max(w[0], m["axial_N"]), max(w[1], -m["axial_N"])
    rows = {(x["axle"], x["member"]): x for x in r["rows"]}
    assert len(rows) == 12 and not any("spring" in k[1] or "rocker" in k[1] or "upright" in k[1] for k in rows)
    for key, x in rows.items():
        assert x["tension_N"] == pytest.approx(worst[key][0], abs=1e-2) and x["compression_N"] == pytest.approx(worst[key][1], abs=1e-2)
        assert x["example"] and x["tube"]["od_mm"] == 16.0
        chk = link_check(x["length_mm"], x["tension_N"], x["compression_N"], 16.0, 1.5, STEEL)
        assert x["sf_min"] == pytest.approx(chk["sf_min"]) and x["governs"] == chk["governs"]
    # the length is the distance between the link's two hardpoints in the file
    from suspkin.model import load_hardpoints
    hf = load_hardpoints(os.path.join(ROOT, "data", "examples", "generic_fs_car", "front.yaml"))
    pts = [c for c in hf.corners.values() if c.side == "left"][0].points
    for member, (i, j) in (("pushrod", ("PO", "PI")), ("tie_rod", ("TRO", "TRI")), ("lower_wishbone_front_leg", ("LBJ", "LF"))):
        assert rows[("front", member)]["length_mm"] == pytest.approx(
            float(np.linalg.norm(np.asarray(pts[i], float) - np.asarray(pts[j], float))), abs=1e-6)
    assert any("example" in n for n in r["notes"])
    # the car's own tube on one link: that row is no longer an example, and a thinner tube has a lower factor
    st, r2 = call(server, "/api/strength/links", {"tubes": {"front": {"pushrod": {"od_mm": 12.0, "wall_mm": 1.0, "material": "aluminium_7075_t6"}}}})
    p2 = {(x["axle"], x["member"]): x for x in r2["rows"]}[("front", "pushrod")]
    assert st == 200 and not p2["example"] and p2["sf_min"] < rows[("front", "pushrod")]["sf_min"]
    assert p2["tube"]["material"] == "aluminium_7075_t6" and p2["governs"] == "buckling"
    assert call(server, "/api/strength/links", {"tubes": {"front": {"pushrod": {"od_mm": 4.0, "wall_mm": 3.0}}}})[0] == 400
    assert call(server, "/api/strength/links", {"end_factor": 9})[0] == 400
    st, b = call(server, "/api/strength/bar", {"rate_Nm_per_deg": 60.0, "length_mm": 500.0, "material": "steel_42crmo4_qt", "twist_deg": 8.0})
    assert st == 200 and b["solid"]["od_mm"] == pytest.approx(21.56, abs=0.01) and b["hollow"][0]["od_mm"] == 22.0
    assert call(server, "/api/strength/bar", {"rate_Nm_per_deg": -1, "length_mm": 500.0})[0] == 400


# ------------------------------------------------------------------------------------------------- heave spring

@pytest.fixture(scope="module")
def setup():
    from suspkin.dynamics.setup import load_setup
    return load_setup(BASE)


def test_heave_spring_acts_in_heave_and_not_in_roll(setup):
    from suspkin.dynamics import lab
    from suspkin.dynamics.model import Inputs
    base = lab.solve_setup(setup, {}, n=9, longitudinal=True)["kpi"]
    hv = lab.solve_setup(setup, {"heave_front": 60.0, "heave_rear": 60.0}, n=9, longitudinal=True)["kpi"]
    assert hv["heave_rate_N_per_mm"] == [60.0, 60.0] and base["heave_rate_N_per_mm"] == [0.0, 0.0]
    # roll is untouched: gradient, load transfer split, cornering limit
    assert hv["roll_gradient_deg_per_g"] == pytest.approx(base["roll_gradient_deg_per_g"], rel=0.01)
    assert hv["lltd_front_pct"] == pytest.approx(base["lltd_front_pct"], abs=0.2)
    assert hv["ay_max_g"] == pytest.approx(base["ay_max_g"], rel=0.01)
    # heave and pitch are stiffer: less pitch under braking, less sink under the wings, higher ride frequency
    assert hv["pitch_gradient_deg_per_g"] < 0.8 * base["pitch_gradient_deg_per_g"]
    for i in range(2):
        assert 0 < hv["aero_sink_mm"][i] < 0.7 * base["aero_sink_mm"][i]
        kw, kt = base["wheel_rate_N_per_mm"][i], 0.0
        car, _ = lab.lab_car(setup, {})
        kt = float(car.info["tyre"]["vertical_stiffness_N_per_m"]) / 1e3
        ride0, ride1 = kw * kt / (kw + kt), (kw + 60.0) * kt / (kw + 60.0 + kt)
        assert hv["ride_frequency_Hz"][i] / base["ride_frequency_Hz"][i] == pytest.approx(math.sqrt(ride1 / ride0), rel=1e-6)
        # the sink under the same downforce goes with the ride rate (the wheel's part of it: the tyre is in series)
        assert hv["aero_sink_mm"][i] / base["aero_sink_mm"][i] == pytest.approx(kw / (kw + 60.0), rel=0.12)
    # the static position is the same car's: the spring is unloaded there
    c0, _ = lab.lab_car(setup, {})
    c1, _ = lab.lab_car(setup, {"heave_front": 60.0, "heave_rear": 60.0})
    assert c1.info["static_s_mm"] == pytest.approx(c0.info["static_s_mm"], abs=1e-9)
    from suspkin.dynamics.model import Model
    fz0 = np.asarray(Model(c0.params).evaluate(c0.static, Inputs())["Fz"], float)
    fz1 = np.asarray(Model(c1.params).evaluate(c1.static, Inputs())["Fz"], float)
    assert np.all(fz0 > 100.0) and fz1 == pytest.approx(fz0, rel=1e-9)        # the same wheel loads at rest
    # energy: both front wheels 1 mm into bump store k z² (U = ½ (2 k) z²); one up and one down store nothing
    m = Model(c1.params)
    import copy
    st = copy.deepcopy(c1.static)
    e0 = m.energy(st, m.evaluate(st, Inputs()))["arb"]
    s_keep = np.array(st.s, float)
    st.s = s_keep + np.array([1e-3, 1e-3, 0.0, 0.0])
    e_heave = m.energy(st, m.evaluate(st, Inputs()))["arb"] - e0
    st.s = s_keep + np.array([1e-3, -1e-3, 0.0, 0.0])
    e_roll = m.energy(st, m.evaluate(st, Inputs()))["arb"] - e0
    st.s = s_keep
    assert e_heave == pytest.approx(60e3 * 1e-6, rel=1e-6) and e_roll == pytest.approx(0.0, abs=1e-9)
    with pytest.raises(Exception, match="heave"):
        from suspkin.dynamics.build import build_car
        build_car(setup.with_values({"springs.front.heave_rate_N_per_mm": -5.0}))


def test_yaw_moment_diagram_under_braking(setup):
    from suspkin.dynamics import lab
    free = lab.solve_setup(setup, {}, n=9, longitudinal=True)
    brk = lab.solve_setup(setup, {}, ax_g=-0.8, n=9, longitudinal=True)
    y0, yb = free["ymd"], brk["ymd"]
    assert y0["ax_g"] == pytest.approx(0.0) and yb["ax_g"] == pytest.approx(-0.8) and yb["converged"]
    a, N = np.array(yb["ay_g"]), np.array(yb["N_Nm"])
    assert np.allclose(a, -a[::-1, ::-1], atol=1e-6) and np.allclose(N, -N[::-1, ::-1], atol=1e-3)
    assert abs(N[6, 6]) < 1e-3                                # equal brake forces left and right: no moment at rest
    # braking unloads the rear axle and uses part of its grip: less stable, less lateral acceleration in trim
    assert yb["static_margin_pct"] < y0["static_margin_pct"] - 2.0
    assert yb["ay_trim_g"] < y0["ay_trim_g"] - 0.1
    # the room left in the ellipse: with all the grip used for braking there is no lateral force left
    limit = lab.solve_setup(setup, {}, ax_g=-(free["kpi"]["brake_max_g"] - 0.02), n=5, longitudinal=True)["ymd"]
    assert limit["ay_trim_g"] < 0.6 * y0["ay_trim_g"]


def test_a_car_with_heave_springs_runs_in_time(tmp_path):
    """The time-domain model carries the heave springs too: a skidpad run completes at the same lap time (they do
    nothing in steady roll) with less dive on the way in."""
    from test_precheck import DYN, _car, run_one
    out0 = run_one(_car(tmp_path / "a", {}), str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "r0"))
    out1 = run_one(_car(tmp_path / "b", {}, {"springs.front.heave_rate_N_per_mm": 60.0, "springs.rear.heave_rate_N_per_mm": 60.0}),
                   str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "r1"))
    assert out0["status"] == out1["status"] == "completed"
    assert out1["timing"]["time_s"] == pytest.approx(out0["timing"]["time_s"], rel=0.02)
    assert not any(e["kind"].startswith("model_failed") for e in out1["events"])
