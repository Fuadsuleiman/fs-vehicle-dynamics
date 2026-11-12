"""Roll-gradient discrepancy (suspkin 0.40 °/g against the team's 0.83 °/g): s05 "ARB and tyres" requires the
suspension roll stiffness and, separately, the value including tyres, labelled. Before this branch suspkin reported
only the suspension value; these tests failed then (``roll_response`` and the tyre fields did not exist)."""
from __future__ import annotations

import importlib.util
import math
import os

import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEAM = os.path.join(ROOT, "..", "Team", "Results", "ULM019")


def _script():
    spec = importlib.util.spec_from_file_location("rgc", os.path.join(ROOT, "scripts", "ulm019_roll_gradient_check.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def rgc():
    return _script()


def test_roll_response_reproduces_the_team_roll_model_exactly(rgc):
    """The team's ulm019_roll_model.m v2 (no pendulum term, all transfer through the tyres) re-implemented by
    roll_response with the hand-derived inputs gives the team's CSV values to round-off: 0.828525 °/g, 49.1699 %,
    KF 482.411 / KR 399.593 N·m/° (tyres in series)."""
    from suspkin.vehicle.static import NM_PER_DEG
    ref = yaml.safe_load(open(rgc.REF, encoding="utf-8"))["expected"]
    ti = rgc.team_inputs()
    tm = rgc.team_model(ti)
    assert tm.roll_deg_per_g == pytest.approx(ref["RollGrad_degpg"], rel=1e-10)
    assert tm.lltd_front_pct == pytest.approx(ref["FrontLT_pct"], rel=1e-10)
    for i, key in enumerate(("KrollF_Nmdeg", "KrollR_Nmdeg")):
        k = 1.0 / (1.0 / ti["Ks"][i] + 1.0 / ti["Kt"][i]) * NM_PER_DEG
        assert k == pytest.approx(ref[key], rel=1e-10)


def test_reference_inputs_equal_the_team_csvs():
    """The hand-typed inputs and expected values equal the team's result files (read-only)."""
    csv = os.path.join(TEAM, "roll_baseline_today.csv")
    if not os.path.exists(csv):
        pytest.skip("team results not present")
    import csv as _csv
    ref = yaml.safe_load(open(os.path.join(ROOT, "tests", "reference", "team_roll_model_inputs.yaml"), encoding="utf-8"))
    row = next(_csv.DictReader(open(csv, encoding="utf-8")))
    assert float(row["RollGrad_degpg"]) == ref["expected"]["RollGrad_degpg"]
    assert float(row["RCfront_mm"]) / 1e3 == pytest.approx(ref["inputs"]["rc_height_m"][0], rel=1e-14)
    arb = next(_csv.DictReader(open(os.path.join(TEAM, "arb_decision_table.csv"), encoding="utf-8")))
    assert arb["Setup"] == "Today (no bar)" and float(arb["Roll_degpg"]) == 0.83 and float(arb["FrontLT_pct"]) == 49.2
    for ax, val in (("front", 421.487824643616), ("rear", 326.653497471302)):
        rows = list(_csv.DictReader(open(os.path.join(TEAM, f"knc_{ax}_template_metrics.csv"), encoding="utf-8")))
        assert float(next(r for r in rows if r["Names"] == "Roll Stiffness")["Values"]) == val


def test_team_suspension_roll_equals_suspkin(rgc):
    """The team model's own suspension roll (mean φ_s) is 0.3956 °/g, suspkin's suspension gradient 0.3956 °/g:
    the 2× is not in the suspension. The near-equality is partly a coincidence of different inputs (review #7);
    these values are pinned only as regression values, not as an equivalence."""
    tm = rgc.team_model(rgc.team_inputs())
    rs, _ = rgc.suspkin_inputs()
    team_susp = 0.5 * (tm.suspension_roll_front_deg_per_g + tm.suspension_roll_rear_deg_per_g)
    assert team_susp == pytest.approx(0.39564, abs=5e-5)
    assert rs.roll_gradient_suspension_deg_per_g == pytest.approx(0.39558, abs=5e-5)


def test_roll_response_limits_are_the_s05_forms():
    """Rigid tyres: W_s h₂/(K − W_s h₂) (pendulum) and W_s h₂/K (simple form); no geometric moment: the s05 series
    form 1/K = 1/K_T + 1/K_s; LLTD with rigid tyres = the s05 per-axle split."""
    from suspkin.vehicle.static import roll_response
    Ws, h2, Ks, T, Gm = 3000.0, 200.0, (5e7, 4e7), (1200.0, 1150.0), (8e5, 2e6)
    r = roll_response(Ws, h2, Ks, T, Gm)
    assert r.roll_deg_per_g == pytest.approx(math.degrees(Ws * h2 / (9e7 - Ws * h2)), rel=1e-12)
    r0 = roll_response(Ws, h2, Ks, T, Gm, pendulum=False)
    assert r0.roll_deg_per_g == pytest.approx(math.degrees(Ws * h2 / 9e7), rel=1e-12)
    Kt = (6e7, 5.5e7)
    ser = [1 / (1 / Ks[i] + 1 / Kt[i]) for i in (0, 1)]
    rs_ = roll_response(Ws, h2, Ks, T, (0.0, 0.0), Kt)
    assert rs_.roll_deg_per_g == pytest.approx(math.degrees(Ws * h2 / (sum(ser) - Ws * h2)), rel=1e-12)
    # s05 per-axle LLTD (rigid tyres)
    dF = [(Ws * h2 * Ks[i] / (9e7 - Ws * h2) + Gm[i]) / T[i] for i in (0, 1)]
    assert r.lltd_front_pct == pytest.approx(100 * dF[0] / sum(dF), rel=1e-12)


def test_roll_stiffness_reports_the_tyre_inclusive_values_s05(ulm=None):
    """ULM019 (team-estimate mass and CG, tyre 88.37 N/mm from the Setup sheet): the suspension gradient is
    unchanged (0.3956 °/g); the tyre roll stiffness is ½ k_t T²; the series-form and body-to-ground gradients are
    reported (0.688 and 0.834 °/g); the LLTD equals the forces branch's s05 lateral transfer split."""
    from suspkin.forces.cases import LoadCase, axle_from_file, tyre_loads, vehicle_from
    from suspkin.vehicle import build_vehicle
    from suspkin.vehicle.static import roll_stiffness
    vm = build_vehicle(os.path.join(ROOT, "data", "ulm019_front.yaml"), os.path.join(ROOT, "data", "ulm019_rear.yaml"))
    veh = yaml.safe_load(open(os.path.join(ROOT, "studies", "ulm019_loads.yaml"), encoding="utf-8"))["vehicle"]
    rs = roll_stiffness(vm, veh)
    assert rs.roll_gradient_deg_per_g == rs.roll_gradient_suspension_deg_per_g == pytest.approx(0.39558, abs=5e-5)
    assert rs.tyre_rate_N_per_mm == 88.37 and rs.sources["tyre_rate"].startswith("hardpoint file")
    for ax in ("front", "rear"):
        T = getattr(rs, f"track_{ax}_mm")
        Kt = getattr(rs, f"k_phi_tyre_{ax}_Nmm_per_rad")
        assert Kt == pytest.approx(0.5 * 88.37 * T * T, rel=1e-12)
        Ks = getattr(rs, f"k_phi_{ax}_Nmm_per_rad")
        assert getattr(rs, f"k_phi_total_{ax}_Nmm_per_rad") == pytest.approx(1 / (1 / Ks + 1 / Kt), rel=1e-12)
    assert rs.roll_gradient_series_deg_per_g == pytest.approx(0.6881, abs=5e-4)
    assert rs.roll_gradient_body_ground_deg_per_g == pytest.approx(0.8344, abs=5e-4)
    # LLTD rigid tyres = forces.cases s05 split at 1 g (to 1e-3: the vehicle uses the body-frame KRC on the fitted
    # design ground, the forces branch each axle file's own ground, 0.25 mm apart at the rear)
    axles = {k: axle_from_file(vm.hardpoint_files[k]) for k in ("front", "rear")}
    v = vehicle_from(veh, axles)
    tl = tyre_loads(v, LoadCase("c", ay_g=1.0), {"FL": ("front", "left"), "FR": ("front", "right"),
                                                  "RL": ("rear", "left"), "RR": ("rear", "right")})
    dFf = 0.5 * (tl["FR"].load.force[2] - tl["FL"].load.force[2])
    dFr = 0.5 * (tl["RR"].load.force[2] - tl["RL"].load.force[2])
    assert rs.lltd_front_pct == pytest.approx(100 * dFf / (dFf + dFr), rel=1e-3)
    # no tyre rate -> NaN, labelled
    rs2 = roll_stiffness(vm, veh, tyre_rate=float("nan"))
    assert math.isnan(rs2.roll_gradient_body_ground_deg_per_g)


def test_roll_gradient_check_report_is_current(rgc, tmp_path):
    """reports/ulm019_roll_gradient_check.md equals a fresh run (regeneration check)."""
    text = rgc.main(tmp_path / "r.md")
    with open(os.path.join(ROOT, "reports", "ulm019_roll_gradient_check.md"), encoding="utf-8") as fh:
        want = fh.read()
    if want != text:
        import difflib
        raise AssertionError("".join(difflib.unified_diff(want.splitlines(True), text.splitlines(True), n=0))[:4000])
