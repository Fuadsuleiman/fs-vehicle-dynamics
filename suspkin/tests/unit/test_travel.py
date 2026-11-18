"""The travel range from the car (suspkin.travel, docs/alignment.md "Travel source"): the damper stroke against a hand
integration of the motion ratio, and a car where each limit (damper, bump stop, linkage) governs."""
from pathlib import Path

import numpy as np
import pytest

from suspkin.model.corner import build_corner
from suspkin.model.hardpoints import load_hardpoints
from suspkin.sweeps import sweep
from suspkin.travel import axle_travel, damper_available, integrate_mr, vehicle_axle_travel

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"
FS = {"bump_mm": 25.0, "rebound_mm": 25.0}


def left(hf):
    return next(c for c in hf.corners.values() if c.side == "left")


def _team_front():
    from suspkin.app.project import load_project
    from suspkin.server.session import examples
    pid = next(k for k in examples() if not k.startswith("generic"))
    return load_project(examples()[pid]["path"]).corners["front"]


def _hand(hp, level, side, lo=-60.0, hi=60.0, step=0.25):
    """Hand check: the damper compression from a trapezoidal integration of the swept motion ratio (no damper
    length used), and the wheel travel where it reaches ``level`` on ``side``."""
    t = sweep(hp, bump=(lo, hi, step), anti=False)
    z, mr = np.asarray(t["bump_mm"]), np.asarray(t["motion_ratio"])
    ok = np.isfinite(mr)
    z, mr = z[ok], mr[ok]
    comp = integrate_mr(z, mr)
    f = comp if side > 0 else -comp
    idx = np.flatnonzero(z * side > 0)
    idx = idx[np.argsort(np.abs(z[idx]))]
    pz, pf = 0.0, 0.0
    for i in idx:
        if f[i] >= level:
            return abs(pz + (level - pf) / (f[i] - pf) * (z[i] - pz))
        pz, pf = z[i], f[i]
    return None


@pytest.mark.parametrize("which", ["generic", "team"])
def test_damper_stroke_travel_matches_a_hand_integration_of_the_motion_ratio(which):
    f = GENERIC / "front.yaml" if which == "generic" else _team_front()
    hf = load_hardpoints(f)
    hp = left(hf)
    tr = vehicle_axle_travel(hf, {}, None, FS)
    b, r, _ = damper_available({k: (v.get("value") if isinstance(v, dict) else v) for k, v in hf.vehicle.items()}, None)
    assert tr.known and tr.bump.source == "damper" and tr.rebound.source == "damper"
    assert tr.bump.text == "damper fully compressed" and tr.rebound.text == "damper fully extended"
    assert tr.bump.value_mm == pytest.approx(_hand(hp, b, +1), abs=0.02)
    assert tr.rebound.value_mm == pytest.approx(_hand(hp, r, -1), abs=0.02)
    # exact: the corner solved at that travel has the damper at its stop
    m = build_corner(hp)
    d0 = m.system.state(m.q0).sc("s_d")
    pt = m.solve_by_continuation(wheel_centre_z=tr.bump.value_mm)
    assert d0 - m.system.state(pt.q).sc("s_d") == pytest.approx(b, abs=1e-6)
    # not a constant ratio: MR at design times the damper travel misses it
    mr0 = float(sweep(hp, bump=(0, 0, 1), anti=False)["motion_ratio"][0])
    assert abs(b / mr0 - tr.bump.value_mm) > 0.05
    assert tr.design_range() == tr.range()


def test_stroke_and_design_position_give_the_damper_travel():
    v = {"damper_stroke_mm": {"front": 50.0, "rear": 46.0}, "damper_compressed_at_design_mm": {"front": 18.0}}
    assert damper_available(v, "front")[:2] == (32.0, 18.0)
    b, r, notes = damper_available(v, "rear")
    assert (b, r) == (23.0, 23.0) and "mid-stroke assumed" in notes[0]
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    tr = axle_travel(hp, v, "front", FS)
    assert tr.bump.source == "damper" and tr.bump.value_mm == pytest.approx(_hand(hp, 32.0, +1), abs=0.02)
    assert tr.rebound.value_mm == pytest.approx(_hand(hp, 18.0, -1), abs=0.02)


def test_each_limit_governs_in_turn():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    # (a) the damper: both sides
    tr = axle_travel(hp, {"damper_travel_mm": [30.0, 30.0]}, "front", FS)
    assert (tr.bump.source, tr.rebound.source) == ("damper", "damper")
    # (b) a bump stop 12 mm in at the damper does not end the travel (it is checked through to full damper
    # compression); where it engages is reported
    tr = axle_travel(hp, {"damper_travel_mm": [30.0, 30.0], "bump_stop_gap_mm": 12.0}, "front", FS)
    assert tr.bump.source == "damper" and tr.rebound.source == "damper"
    assert tr.bump_stop_mm == pytest.approx(_hand(hp, 12.0, +1), abs=0.02) and tr.bump_stop_mm < tr.bump.value_mm
    assert any("bump stop engages at" in n for n in tr.notes)
    # (c) a damper far longer than the linkage: that side is the preset's travel capped by the linkage, and with
    # the road preset's 70 mm the toggle ends the bump travel
    tr = axle_travel(hp, {"damper_travel_mm": [200.0, 30.0]}, "front", FS)
    assert tr.bump.source == "preset" and tr.bump.value_mm == 25.0 and tr.rebound.source == "damper"
    tr = axle_travel(hp, {"damper_travel_mm": [200.0, 30.0]}, "front", {"bump_mm": 70.0, "rebound_mm": 70.0})
    assert tr.bump.source == "linkage" and tr.rebound.source == "damper"
    assert "TRAVEL_LIMIT" in tr.bump.text or "linkage limit" in tr.bump.text
    m = build_corner(hp)
    from suspkin.solver.continuation import SweepPoint
    assert isinstance(m.solve_by_continuation(wheel_centre_z=tr.bump.value_mm - 1.0), SweepPoint)
    assert not isinstance(m.solve_by_continuation(wheel_centre_z=tr.bump.value_mm + 1.0), SweepPoint)


def test_nothing_known_falls_back_to_the_preset_and_says_so():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    tr = axle_travel(hp, {}, "front", FS)
    assert not tr.known and tr.bump.source == "preset" and tr.bump.value_mm == 25.0
    assert any("preset" in n for n in tr.notes)
    # a preset beyond the linkage limit is capped by it
    tr = axle_travel(hp, {}, "front", {"bump_mm": 70.0, "rebound_mm": 70.0})
    assert tr.bump.source == "linkage" and tr.bump.value_mm < 70.0 and tr.rebound.source == "preset"


def test_a_design_travel_overrides_what_the_checker_judges():
    hp = left(load_hardpoints(GENERIC / "front.yaml"))
    tr = axle_travel(hp, {"damper_travel_mm": [30.0, 30.0], "design_travel_mm": {"front": [20.0, 22.0]}}, "front", FS)
    assert tr.design_range() == (-22.0, 20.0) and tr.bump.source == "damper"
    assert tr.design_bump.source == "design"
    from suspkin.diagnostics.context import CornerContext
    from suspkin.diagnostics.thresholds import load_thresholds
    hf = load_hardpoints(GENERIC / "front.yaml")
    ctx = CornerContext(left(hf), load_thresholds("fs"), hf, "front", {"design_travel_mm": {"front": [20.0, 22.0]}})
    assert ctx.travel_range() == (-22.0, 20.0)
    ctx = CornerContext(left(hf), load_thresholds("fs"), hf, "front", {})
    lo, hi = ctx.travel_range()
    t = vehicle_axle_travel(hf, {}, "front", FS)
    assert (lo, hi) == pytest.approx(t.range()) and hi != 25.0


def test_the_checker_flags_a_damper_that_ends_the_travel_short_of_the_preset():
    from suspkin.diagnostics.run import diagnose_file
    hf = load_hardpoints(GENERIC / "front.yaml")
    rep = diagnose_file(hf, "fs", only=["damper.stroke"])
    assert not rep.findings                                    # 30 mm of damper: 27 mm of wheel travel, past 25
    rep = diagnose_file(hf, "road", only=["damper.stroke"])    # the road preset asks for 70 mm
    f = [x for x in rep.findings if x.id == "damper.stroke"]
    assert f and f[0].severity == "critical" and "short of the 70 mm" in f[0].title
