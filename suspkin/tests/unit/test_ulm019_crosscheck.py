"""ULM019 cross-check (reports/ulm019_crosscheck.md): suspkin with the team's definitions agrees with the
team MATLAB solver and with Simscape's own post-processing rebuilt on suspkin, within the explained
tolerances; and the committed report CSV is current."""
import csv
import importlib.util
import math
import os

import pytest
from conftest import ROOT

REPO = os.path.dirname(ROOT)
RES = os.path.join(REPO, "Team", "Results", "ULM019")
pytestmark = pytest.mark.skipif(not os.path.exists(os.path.join(RES, "knc_front_crosscheck.csv")),
                                reason="team results not in this checkout")

_spec = importlib.util.spec_from_file_location("ulmcc", os.path.join(ROOT, "scripts", "ulm019_crosscheck.py"))
cc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cc)


@pytest.fixture(scope="module")
def rows():
    from suspkin.crosscheck import team_ground_z, ulm019_models
    M = ulm019_models(os.path.join(ROOT, "data"))
    zg = team_ground_z(M["front"]["file"], M["rear"]["file"])
    out = []
    for ax in ("front", "rear"):
        out += cc.axle_rows(ax, M, zg)[0]
    return out


def _unit(u):
    return {"deg/deg": "-", "mm/mm": "-"}.get(u, u)


def test_team_ground_plane():
    from suspkin.crosscheck import team_ground_z
    from suspkin.model import load_hardpoints
    zg = team_ground_z(load_hardpoints(os.path.join(ROOT, "data", "ulm019_front.yaml")),
                       load_hardpoints(os.path.join(ROOT, "data", "ulm019_rear.yaml")))
    assert zg["front"] == pytest.approx(10.85) and zg["rear"] == pytest.approx(10.60)
    # Review verdict (f): one averaged ground, so the effective rig radii are 224.35 / 224.55 mm
    M = cc.ulm019_models(os.path.join(ROOT, "data"))
    zg = team_ground_z(M["front"]["file"], M["rear"]["file"])
    h = {ax: cc.axle_rows(ax, M, zg)[1]["h"] for ax in ("front", "rear")}
    assert h["front"] == pytest.approx(224.35) and h["rear"] == pytest.approx(224.55)


def test_simscape_scrub_and_trail_split_into_hub_fit_and_850219():
    """Review verdict (d): the Simscape - team scrub and trail differences are the circle-fit hub offset plus
    the SAE 850219 angle estimate x h, and the front scrub difference is almost all hub fit."""
    from suspkin.crosscheck import team_ground_z, ulm019_models
    M = ulm019_models(os.path.join(ROOT, "data"))
    zg = team_ground_z(M["front"]["file"], M["rear"]["file"])
    info = {ax: cc.axle_rows(ax, M, zg)[1] for ax in ("front", "rear")}
    for ax in ("front", "rear"):
        for key in ("scrub_split", "trail_split"):
            total, hub, est = info[ax][key]
            assert hub + est == pytest.approx(total, abs=1e-9), (ax, key)
    total, hub, est = info["front"]["scrub_split"]
    assert abs(hub) > 0.95 * abs(total) and abs(est) < 1e-3
    total, hub, est = info["rear"]["scrub_split"]
    assert abs(est) > 0.95 * abs(total)


def test_setup_rack_estimate_does_not_fit_the_geometry():
    """Review verdict (a): the Setup note "about 28 deg inner lock at 30 mm" is inconsistent with the points.
    The inner wheel is near 37.9 deg from straight ahead at 25 mm, and the inner tie rod toggles before 30 mm."""
    from suspkin.crosscheck import ulm019_models
    from suspkin.outputs.steering import steer_state
    m = ulm019_models(os.path.join(ROOT, "data"))["front"]["model"]
    d0 = steer_state(m, 0.0).delta_left_deg
    inner25 = abs(steer_state(m, 25.0).delta_right_deg + d0)
    assert inner25 == pytest.approx(37.9, abs=0.05)
    lim = m.sweep(-30.0, 0.0, path=m.path(rack_travel=1.0))
    assert lim.status.value == "TRAVEL_LIMIT" and lim.s_reached == pytest.approx(-27.907, abs=5e-3)


def test_matlab_agreement_same_definitions(rows):
    for r in rows:
        if r["team_matlab"] is None:
            continue
        if r["metric"] in ("Bump camber", "Bump steer"):
            continue                                        # MATLAB uses the CAD spin axis: next test
        assert abs(r["suspkin_minus_matlab"]) <= cc.TOL_MATLAB[_unit(r["unit"])], r


def test_matlab_gradients_with_its_cad_spin_axis():
    from suspkin.crosscheck import load_team_csv, team_ground_z, team_metrics, ulm019_models
    M = ulm019_models(os.path.join(ROOT, "data"))
    zg = team_ground_z(M["front"]["file"], M["rear"]["file"])
    for ax in ("front", "rear"):
        team = load_team_csv(os.path.join(RES, f"knc_{ax}_crosscheck.csv"))
        tc = team_metrics(M[ax]["model_cad"], zg[ax])
        assert tc.bump_camber_deg_per_m == pytest.approx(team["Bump camber"][1], abs=1.5e-4)
        assert tc.bump_steer_deg_per_m == pytest.approx(team["Bump steer"][1], abs=1.5e-4)


def test_simscape_agreement_or_method_explained(rows):
    for r in rows:
        if r["simscape"] is None or "noise" in r["verdict"] or "sampling" in r["verdict"]:
            continue
        u = _unit(r["unit"])
        same = abs(r["suspkin_minus_simscape"]) <= max(cc.TOL.get(u, 1e-4), 1e-4 if u == "-" else 0)
        method = r["simscape_minus_method"] is not None and abs(r["simscape_minus_method"]) <= cc.TOL_METHOD[u]
        assert same or method, r
        if not same:
            assert "explained" in r["verdict"], r


def test_bump_caster_within_toe_sampling(rows):
    """Simscape bump caster is a difference of two estimates; the remaining gap needs < 0.005 deg of toe-sample
    error at one of its four samples (see report)."""
    for r in rows:
        if r["metric"] == "Bump caster":
            caster = next(x["suspkin"] for x in rows if x["axle"] == r["axle"] and x["metric"] == "Caster")
            eps = abs(r["simscape_minus_method"]) * 0.02 * 2.0 / abs(caster)
            assert eps < 5e-3, (r["axle"], eps)


def test_report_csv_is_current(rows):
    """Regeneration check only, not evidence: the saved reports/ulm019_crosscheck.csv must equal what the
    code computes now (rerun scripts/ulm019_crosscheck.py when it fails). The checks against the team MATLAB
    and Simscape are the other tests in this file."""
    with open(os.path.join(ROOT, "reports", "ulm019_crosscheck.csv"), encoding="utf-8") as fh:
        saved = list(csv.DictReader(fh))
    assert len(saved) == len(rows)
    for s, r in zip(saved, rows):
        assert s["metric"] == r["metric"] and s["verdict"] == r["verdict"]
        for k in ("simscape", "team_matlab", "suspkin", "simscape_method_wc_held"):
            if r[k] is None:
                assert s[k] == ""
            else:
                assert float(s[k]) == pytest.approx(r[k], rel=1e-5, abs=1e-9), (r["metric"], k)
                assert math.isfinite(float(s[k]))
