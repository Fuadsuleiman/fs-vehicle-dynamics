"""Sweep API (suspkin.sweep), CSV round trip and the command line."""
import math
import os

import numpy as np
import pytest
from conftest import BLUNDELL_YAML, PUSHROD_YAML, ROOT, load_yaml, mirrored_pair

import suspkin
from suspkin.__main__ import main
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.side import for_side
from suspkin.outputs.steering import ackermann_percent
from suspkin.status import Status
from suspkin.sweeps import read_csv

ULM_FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")


def test_sweep_matches_direct_pose_outputs():
    t = suspkin.sweep(PUSHROD_YAML, bump=(-20, 20, 10))
    assert t.ok and len(t) == 5 and list(t["bump_mm"]) == [-20, -10, 0, 10, 20]
    m = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])
    p = solve_pose(m, wheel_centre_z=10.0, rack_travel=0.0)
    w = p.wheel()
    i = 3
    assert t["camber_deg"][i] == pytest.approx(w.camber_deg, abs=1e-12)
    assert t["bump_steer_deg_per_m"][i] == pytest.approx(1000 * w.rates["toe_per_mm"], abs=1e-10)
    assert t["wc_z_mm"][i] - t["wc_z_mm"][2] == pytest.approx(10.0, abs=1e-9)
    assert t["krc_z_mm"][i] == pytest.approx(t["krc_velocity_form_z_mm"][i], abs=1e-9)
    assert np.all(t["motion_ratio_sq"] == t["motion_ratio"] ** 2)
    assert t.units["bump_steer_deg_per_m"] == "deg/m"


def test_sweep_failed_points_are_statuses_not_stale():
    """s06 illustrative corner: rocker over-centre near +39.9 mm (TRAVEL_LIMIT); points beyond are NaN."""
    t = suspkin.sweep(PUSHROD_YAML, bump=(-10, 45, 5))
    st = dict(zip(t["bump_mm"], t.status))
    assert st[35.0] is Status.OK and st[40.0] is Status.TRAVEL_LIMIT and st[45.0] is Status.TRAVEL_LIMIT
    i = list(t["bump_mm"]).index(45.0)
    assert math.isnan(t["camber_deg"][i]) and "TRAVEL_LIMIT" in t.placards[i]
    assert not t.ok


def test_steer_grid_symmetry_and_axle_columns():
    t = suspkin.sweep(ULM_FRONT, bump=(-10, 10, 10), steer=(-20, 20, 10))
    assert t.ok and len(t) == 15
    # Review fix: the sweep builds the right wheel from the left template at -rack, so comparing its own
    # columns at +-rack is a tautology. The right corner here is typed in mirrored (CAD X -> -X) and solved
    # as its own model; angles and Ackermann are rebuilt from the two solved wheels.
    hf, hl, hr = mirrored_pair(load_yaml(ULM_FRONT), lateral_axis=0)
    mL, mR = build_corner(hl), build_corner(hr)
    L = hf.vehicle_value("wheelbase_mm")

    def wheels(z, r):
        pl, pr = solve_pose(mL, wheel_centre_z=z, rack_travel=r), solve_pose(mR, wheel_centre_z=z, rack_travel=r)
        assert pl.ok and pr.ok
        return pl.wheel(), for_side(pr.wheel(), "right")

    for z in (-10.0, 0.0, 10.0):
        l0, r0 = wheels(z, 0.0)
        ack = {}
        for r in (10.0, -10.0):
            row = t.select(bump_mm=z, rack_mm=r)
            wl, wr = wheels(z, r)
            assert row["delta_left_deg"][0] == pytest.approx(wl.steer_deg, abs=1e-9)
            assert row["delta_right_deg"][0] == pytest.approx(wr.steer_deg, abs=1e-9)
            T = float(np.linalg.norm((wl.steer_axis_ground_point - wr.steer_axis_ground_point)[:2]))
            ack[r] = ackermann_percent(math.radians(wl.steer_deg - l0.steer_deg),
                                       math.radians(wr.steer_deg - r0.steer_deg), T, L)
            assert row["ackermann_pct"][0] == pytest.approx(ack[r], abs=1e-6)
        lp, rp = wheels(z, 10.0)
        lm, rm = wheels(z, -10.0)
        assert lp.steer_deg == pytest.approx(-rm.steer_deg, abs=1e-9)    # left at +r mirrors right at -r
        assert abs(lp.steer_deg + rp.steer_deg) > 0.5                     # the two wheels do differ
        assert ack[10.0] == pytest.approx(ack[-10.0], abs=1e-6)           # left turn = right turn
    assert np.isnan(t.select(rack_mm=10.0)["krc_z_mm"]).all()          # KRC only on zero-rack rows
    assert np.isfinite(t.select(rack_mm=0.0)["krc_z_mm"]).all()
    with pytest.raises(ValueError):
        suspkin.sweep(BLUNDELL_YAML, bump=(0, 10, 5), steer=(-5, 5, 5))  # no rack
    with pytest.raises(ValueError):
        suspkin.sweep(BLUNDELL_YAML, bump=(10, 0, 5))


@pytest.mark.parametrize("bad", [(math.nan, 10, 5), (0, math.inf, 5), (0, 10, math.nan)])
def test_non_finite_sweep_range_has_a_clear_message(bad):
    """Review finding (sweeps.py:157): a NaN range failed later with 'cannot convert float NaN to integer'."""
    with pytest.raises(ValueError, match="finite"):
        suspkin.sweep(BLUNDELL_YAML, bump=bad)


def test_csv_round_trip(tmp_path):
    t = suspkin.sweep(BLUNDELL_YAML, bump=(-30, 30, 15))
    f = tmp_path / "s.csv"
    t.to_csv(f)
    r = read_csv(f)
    assert r.meta["tool"].startswith("suspkin") and r.meta["input_sha256"]
    for k in t.columns:
        a, b = t[k], r[k]
        assert np.allclose(a, b, rtol=1e-11, atol=1e-12, equal_nan=True), k
    assert r.status == t.status


def test_cli(tmp_path, capsys):
    out = tmp_path / "r.csv"
    assert main(["sweep", ULM_FRONT, "--bump", "-10", "10", "--step", "5", "--out", str(out)]) == 0
    assert len(read_csv(out)) == 5
    assert main(["sweep", ULM_FRONT, "--bump", "0", "0", "--steer", "-30", "30", "--steer-step", "30",
                 "--out", str(out)]) == 2                                   # inner-wheel toggle before 30 mm
    assert "TRAVEL_LIMIT" in capsys.readouterr().out
    bad = tmp_path / "bad.yaml"
    bad.write_text("schema: nope\ncorners: []\n", encoding="utf-8")
    assert main(["sweep", str(bad), "--out", str(out)]) == 1
    xlsx = os.path.join(os.path.dirname(ROOT), "Team", "Hardpoints", "FS_Car_Suspension_Input.xlsx")
    if os.path.exists(xlsx):
        assert main(["import-xlsx", xlsx, "--out-dir", str(tmp_path), "--stem", "x"]) == 0
        assert (tmp_path / "x_front.yaml").exists()
