"""suspkin.forces.cases: vehicle data from the Setup sheet, quasi-static weight transfer (s05), case parsing, the
deflected pose, the load envelope, the FEA CSV and the ``loads`` command."""
import copy
import csv
import io
import os

import pytest
import yaml
from conftest import ROOT

from suspkin.__main__ import main
from suspkin.forces.cases import (SCHEMA, LoadCase, LoadCaseError, axles_from_files, cases_from_dict, deflected_pose,
                                  load_envelope, loads_csv, run_cases, run_loads_file, tyre_loads, vehicle_from)
from suspkin.forces.structure import PatchLoad, corner_loads
from suspkin.outputs.motion import motion_outputs
from suspkin.status import Status

ULM_F = os.path.join(ROOT, "data", "ulm019_front.yaml")
ULM_R = os.path.join(ROOT, "data", "ulm019_rear.yaml")
CASES = os.path.join(ROOT, "studies", "ulm019_loads.yaml")
G = 9.81


@pytest.fixture(scope="module")
def axles():
    return axles_from_files({"front": ULM_F, "rear": ULM_R})


@pytest.fixture(scope="module")
def vehicle(axles):
    return vehicle_from({"category": "fs"}, axles)      # μ from the FS category preset (review general #13)


def _corners(axles):
    return {cid: (an, sd) for an, a in axles.items() for cid, sd in a.corners.items()}


def test_vehicle_defaults_come_from_the_setup_sheet_and_are_labelled(vehicle):
    v = vehicle
    assert v.mass_kg == 380.0 and v.cg_height_mm == 250.0
    assert v.front_weight_fraction == pytest.approx((85.9 + 86.2) / 380.0)     # 45.3 % (estimated corner weights)
    assert v.wheelbase_mm == pytest.approx(1549.8)
    assert v.unsprung_mass_front_kg == 19.5 and v.unsprung_mass_rear_kg == 19.5
    assert "team estimate" in v.sources["mass_kg"] and "team estimate" in v.sources["cg_height_mm"]
    assert "team estimate" in v.sources["unsprung_mass_front_kg"]
    assert v.mu == 1.7 and v.sources["mu"].startswith("category preset fs")
    # roll stiffness per axle = ½ k MR² T² from the springs (no ARB)
    assert v.roll_stiffness_front == pytest.approx(0.5 * 61.29 * 1.066172513 ** 2 * v.track_front_mm ** 2, rel=1e-6)


def test_static_and_longitudinal_loads_balance_the_car(axles, vehicle):
    c = _corners(axles)
    st = tyre_loads(vehicle, LoadCase("s"), c)
    assert sum(t.load.force[2] for t in st.values()) == pytest.approx(380.0 * G)
    assert st["FL"].load.force[2] == pytest.approx(0.5 * 380 * G * vehicle.front_weight_fraction)
    br = tyre_loads(vehicle, LoadCase("b", ax_g=-1.2), c)
    fz = {k: t.load.force[2] for k, t in br.items()}
    assert sum(fz.values()) == pytest.approx(380.0 * G)
    dfront = fz["FL"] + fz["FR"] - (st["FL"].load.force[2] + st["FR"].load.force[2])
    assert dfront == pytest.approx(380 * G * 1.2 * 250.0 / 1549.8)            # m g a h / L
    assert sum(t.load.force[0] for t in br.values()) == pytest.approx(-1.2 * 380 * G)
    # ideal braking: Fx/Fz equal on every wheel
    ratios = [t.load.force[0] / t.load.force[2] for t in br.values()]
    assert max(ratios) == pytest.approx(min(ratios))
    assert all(t.load.fx_brake == t.load.force[0] for t in br.values())
    ac = tyre_loads(vehicle, LoadCase("a", ax_g=1.0), c)
    assert ac["FL"].load.force[0] == 0.0 and ac["RL"].load.fx_drive > 0          # rear hub motors


def test_lateral_transfer_follows_s05_and_the_overturning_check(axles, vehicle):
    c = _corners(axles)
    v = vehicle
    t = tyre_loads(v, LoadCase("c", ay_g=1.0), c)
    dzf = 0.5 * (t["FR"].load.force[2] - t["FL"].load.force[2])
    dzr = 0.5 * (t["RR"].load.force[2] - t["RL"].load.force[2])
    # s05 invariant: ΔF_zf T_f + ΔF_zr T_r = W_s A_y h_s + W_s h2 φ + unsprung terms (φ = roll per g)
    Ws, hs = v.sprung_mass_kg * G, v.sprung_cg_height_mm
    bL = v.sprung_front_fraction
    h2 = hs - v.rc_height_front_mm - (1 - bL) * (v.rc_height_rear_mm - v.rc_height_front_mm)
    phi = Ws * h2 / (v.roll_stiffness_front + v.roll_stiffness_rear - Ws * h2)
    unsp = 2 * G * (v.unsprung_mass_front_kg * v.unsprung_cg_front_mm + v.unsprung_mass_rear_kg * v.unsprung_cg_rear_mm)
    lhs = dzf * v.track_front_mm + dzr * v.track_rear_mm
    assert lhs == pytest.approx(Ws * hs + Ws * h2 * phi + unsp, rel=1e-12)
    assert sum(x.load.force[1] for x in t.values()) == pytest.approx(380 * G)
    assert t["FR"].load.force[1] / t["FR"].load.force[2] == pytest.approx(t["FL"].load.force[1] / t["FL"].load.force[2])
    # the outer wheel carries more, and the unsprung body force acts at the wheel centre
    assert t["FR"].load.force[2] > t["FL"].load.force[2]
    assert t["FL"].load.body_force == pytest.approx((0.0, -19.5 * G, -19.5 * G))


def test_single_wheel_impact_and_friction_placards(axles, vehicle):
    c = _corners(axles)
    t = tyre_loads(vehicle, LoadCase("kerb", factors={"fy": -2.49, "fz": 1.11}, fx_source="free"), c)
    fz0 = 0.5 * 380 * G * vehicle.front_weight_fraction
    assert t["FL"].load.force == pytest.approx((0.0, -2.49 * fz0, 1.11 * fz0))     # inboard on the left wheel
    assert t["FR"].load.force[1] == pytest.approx(2.49 * fz0)                         # inboard on the right wheel
    assert t["FL"].placards == []                                                     # impacts are not friction-bound
    t = tyre_loads(vehicle, LoadCase("x", ay_g=2.5), c)
    assert any(p.startswith("FRICTION_LIMIT") for p in t["FR"].placards)
    only = tyre_loads(vehicle, LoadCase("p", corners=("RL",), factors={"fx": -4.27, "fz": 3.32}), c)
    assert list(only) == ["RL"] and only["RL"].load.fx_brake == only["RL"].load.force[0]


def test_deflected_pose_balances_the_spring(axles):
    a = axles["front"]
    static = PatchLoad((0.0, 0.0, 844.15), body_force=(0.0, 0.0, -19.5 * G))
    load = PatchLoad((0.0, 0.0, 3 * 844.15), body_force=(0.0, 0.0, -3 * 19.5 * G))
    pose, it, st = deflected_pose(a, load, "left", static)
    assert st is Status.OK and 1 < it < 20
    z = float(a.model.system.state(pose.q).pt("WC")[2]) - a.model.design_driver_values["wheel_centre_z"]
    assert 10.0 < z < 30.0                                                           # bump under 3 g
    F0 = corner_loads(a.model, a.model.q0, static).spring_force_compression_N
    ell0 = a.model.system.state(a.model.q0).sc("s_d")
    F_have = F0 + a.spring_rate * (ell0 - a.model.system.state(pose.q).sc("s_d"))
    assert corner_loads(a.model, pose.q, load).spring_force_compression_N == pytest.approx(F_have, rel=1e-6)
    p_static, _, _ = deflected_pose(a, static, "left", static)
    assert float(a.model.system.state(p_static.q).pt("WC")[2]) == pytest.approx(
        a.model.design_driver_values["wheel_centre_z"], abs=1e-9)
    mo = motion_outputs(a.model, pose.q, pose.bump())
    assert mo.motion_ratio > 0


def test_run_envelope_and_csv(axles, vehicle):
    cases = [LoadCase("static_1g"), LoadCase("bump_3g", vertical_g=3.0, pose="deflected"),
             LoadCase("cornering", ay_g=1.5)]
    calls = []
    run = run_cases(axles, vehicle, cases, {"bump_mm": [-10.0, 0.0, 20.0], "rack_mm": [-10.0, 0.0, 10.0]},
                    only_axles=["front"], progress=lambda i, n, s: calls.append((i, n)))
    assert run.status is Status.OK and not run.failed
    assert calls and calls[-1][0] == calls[-1][1] - 1
    env = run.envelope
    e = env["compression"]["front:pushrod"]
    best = max(-r.loads.member("pushrod").axial_N for r in run.results)
    assert e.value == pytest.approx(best) and e.case == "bump_3g"
    assert env["tension"]["front:tie_rod"].value == pytest.approx(max(r.loads.member("tie_rod").axial_N
                                                                       for r in run.results))
    assert load_envelope(run.results)["pickup"].keys() == env["pickup"].keys()
    text = loads_csv(run, meta={"input": "test"})
    head = [ln for ln in text.splitlines() if ln.startswith("#")]
    assert any("units: lengths mm; forces N" in h for h in head) and any("# input: test" == h for h in head)
    rows = list(csv.DictReader(io.StringIO("\n".join(ln for ln in text.splitlines() if not ln.startswith("#")))))
    pk = [r for r in rows if r["record"] == "pickup" and r["case"] == "bump_3g" and r["corner"] == "FR"]
    assert {r["point"] for r in pk} == {"LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC"}
    lf = next(r for r in pk if r["point"] == "LF")
    assert float(lf["X_cad"]) < 0                                       # right corner: CAD X (left) negative
    assert float(lf["FX_cad_N"]) == pytest.approx(float(lf["Fy_N"]), abs=2e-3)
    assert {r["pose_source"] for r in rows} == {"ride", "deflected"}    # envelope rows only on request
    assert "envelope" in {r["pose_source"] for r in csv.DictReader(io.StringIO("\n".join(
        ln for ln in loads_csv(run, envelope_rows=True).splitlines() if not ln.startswith("#"))))}
    import json
    json.dumps(run.to_dict())


def test_case_file_errors():
    good = {"schema": SCHEMA, "cases": [{"name": "a"}]}
    assert cases_from_dict(good).cases[0].name == "a"
    assert [c.name for c in cases_from_dict({"schema": SCHEMA}).cases][:2] == ["static_1g", "bump_3g"]
    bad = [{"schema": "x"}, {**good, "cases": [{"name": "a"}, {"name": "a"}]}, {**good, "cases": [{"ay_g": 1}]},
           {**good, "cases": [{"name": "a", "ay_g": "big"}]}, {**good, "cases": [{"name": "a", "pose": "flying"}]},
           {**good, "cases": [{"name": "a", "colour": 1}]}, {**good, "cases": [{"name": "a", "factors": {"fw": 1}}]},
           {**good, "cases": [{"name": "a", "ax_g": float("nan")}]}, {**good, "cases": 3}]
    for doc in bad:
        with pytest.raises(LoadCaseError):
            cases_from_dict(doc)


def test_vehicle_errors(axles):
    for over in ({"mass_kg": -1.0}, {"front_weight_fraction": 1.5}, {"lateral_split": "sideways"},
                 {"brake_reaction": {"front": "hub"}}, {"cg_height_mm": float("nan")}):
        with pytest.raises(LoadCaseError):
            vehicle_from(over, axles)
    with pytest.raises(LoadCaseError, match="track_rear_mm"):
        vehicle_from({"category": "fs"}, {"front": axles["front"]})        # no rear axle and no rear values: an input error


def test_loads_cli(tmp_path):
    out = tmp_path / "loads.csv"
    js = tmp_path / "run.json"
    assert main(["loads", ULM_F, "--cases", CASES, "--out", str(out), "--json", str(js)]) == 0
    text = out.read_text(encoding="utf-8")
    assert "static_1g" in text and "bump_3g" in text and "pickup" in text
    assert js.exists()
    run, meta = run_loads_file(ULM_R, CASES)
    assert meta["axle"] == "rear" and not run.failed
    # input errors: exit 1, no traceback
    bad = tmp_path / "bad.yaml"
    bad.write_text("schema: nope\n", encoding="utf-8")
    assert main(["loads", ULM_F, "--cases", str(bad), "--out", str(out)]) == 1
    assert main(["loads", ULM_F, "--cases", str(tmp_path / "missing.yaml"), "--out", str(out)]) == 1
    doc = yaml.safe_load(open(CASES, encoding="utf-8"))
    d2 = copy.deepcopy(doc)
    d2.pop("axles")
    one = tmp_path / "one_axle.yaml"
    one.write_text(yaml.safe_dump(d2), encoding="utf-8")
    assert main(["loads", ULM_F, "--cases", str(one), "--out", str(out)]) == 1     # the rear axle's data missing
    # a failed pose is exit 2 with the failure in the CSV
    d3 = copy.deepcopy(doc)
    d3["axles"] = {"rear": os.path.join(ROOT, "data", "ulm019_rear.yaml")}
    d3["cases"] = [{"name": "far", "bump_mm": 200.0}]
    d3["envelope"] = {}
    far = tmp_path / "far.yaml"
    far.write_text(yaml.safe_dump(d3), encoding="utf-8")
    assert main(["loads", ULM_F, "--cases", str(far), "--out", str(out)]) == 2
    assert ",status," in out.read_text(encoding="utf-8")


def test_committed_fea_csv_is_current():
    """Regeneration check (not evidence): reports/ulm019_loads/front_loads.csv equals a fresh run."""
    run, meta = run_loads_file(ULM_F, CASES)
    meta = {**meta, "corner file": "data/ulm019_front.yaml", "cases file": "studies/ulm019_loads.yaml"}
    committed = open(os.path.join(ROOT, "reports", "ulm019_loads", "front_loads.csv"), encoding="utf-8").read()
    assert loads_csv(run, False, meta) == committed
