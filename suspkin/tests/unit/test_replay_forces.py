"""The tyre forces sent with a replay (server/sim.py ``_replay_forces``): the arrows the app draws on each wheel of the
moving car, and the grip ellipse each arrow lives in."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from suspkin.dynamics.validation import BASELINE
from suspkin.server.sim import SimSession

NAMES = ("FL", "FR", "RL", "RR")


def fake_run(n: int = 11, drop: str | None = None) -> SimpleNamespace:
    """A run whose channels are simple ramps: FL carries 100 N more than FR, and so on."""
    t = np.linspace(0.0, 1.0, n)
    ch = {"time": t}
    for k, name in enumerate(NAMES):
        ch[f"Fz_{name}"] = 1000.0 + 100.0 * k + 200.0 * t
        ch[f"Fy_{name}"] = -300.0 * t
        ch[f"Fx_{name}"] = 50.0 * (k - 1.5) * np.ones(n)
    if drop:
        ch.pop(drop)
    return SimpleNamespace(channels=ch)


def test_forces_are_the_runs_channels_at_the_frame_times():
    tf = np.array([0.0, 0.25, 0.55, 1.0])
    out = SimSession._replay_forces(fake_run(), None, tf)
    assert set(out) == {"Fx", "Fy", "Fz"}                       # no car: arrows without the grip ellipse
    Fz = np.asarray(out["Fz"])
    assert Fz.shape == (4, 4)                                   # frames by wheels, FL FR RL RR
    assert Fz[:, 0] == pytest.approx(1000.0 + 200.0 * tf)
    assert Fz[2] == pytest.approx([1110.0, 1210.0, 1310.0, 1410.0])
    assert np.asarray(out["Fy"])[:, 3] == pytest.approx(-300.0 * tf)
    assert np.asarray(out["Fx"])[0] == pytest.approx([-75.0, -25.0, 25.0, 75.0])


def test_a_lifted_wheel_carries_no_negative_load():
    run = fake_run()
    run.channels["Fz_FR"] = -50.0 * np.ones(11)
    out = SimSession._replay_forces(run, None, np.array([0.5]))
    assert np.asarray(out["Fz"])[0, 1] == 0.0


@pytest.mark.parametrize("drop", ["Fz_RR", "time"])
def test_a_run_without_tyre_loads_gets_no_arrows(drop):
    assert SimSession._replay_forces(fake_run(drop=drop), None, np.array([0.0, 0.5])) == {}


@pytest.mark.parametrize("drop", ["Fx_RL", "Fy_FL"])
def test_a_run_with_loads_only_gets_load_arrows_and_no_ellipse(drop):
    """The 4-post rig keeps the tyre loads and no horizontal force: there is no grip to compare a force with."""
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.setup import load_setup
    out = SimSession._replay_forces(fake_run(drop=drop), build_car(load_setup(BASELINE)), np.array([0.0, 0.5]))
    assert set(out) == {"Fx", "Fy", "Fz"}
    assert not np.asarray(out["Fx"]).any() and not np.asarray(out["Fy"]).any()
    assert np.asarray(out["Fz"])[1] == pytest.approx([1100.0, 1200.0, 1300.0, 1400.0])


def test_no_frames_or_no_channels_gets_no_arrows():
    assert SimSession._replay_forces(fake_run(), None, np.zeros(0)) == {}
    assert SimSession._replay_forces(SimpleNamespace(channels={}), None, np.array([0.0])) == {}
    assert SimSession._replay_forces(SimpleNamespace(), None, np.array([0.0])) == {}


def test_grip_ellipse_follows_the_load_and_the_side_of_the_slip():
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.qss import QuasiStatic
    from suspkin.dynamics.setup import load_setup
    car = build_car(load_setup(BASELINE))
    run = fake_run()
    tf = np.array([0.0, 0.5, 1.0])
    out = SimSession._replay_forces(run, car, tf)
    cx, cy, Fz, Fx = (np.asarray(out[k]) for k in ("cap_x", "cap_y", "Fz", "Fx"))
    assert cx.shape == cy.shape == Fz.shape == (3, 4)
    assert (cx > 0).all() and (cy > 0).all()
    assert (np.diff(cy, axis=0) > 0).all() and (np.diff(cy[0]) > 0).all()     # more load, more grip
    # the ellipse is the tyre's pure-slip peaks at that load (interpolated on a load grid, so a little off)
    q = QuasiStatic(car)
    drive, lat = q.capacity(np.full(4, Fz[1, 2]), np.zeros(4))
    brake, _ = q.capacity(np.full(4, Fz[1, 0]), np.zeros(4), braking=True)
    assert cy[1, 2] == pytest.approx(lat[0], rel=0.02)
    assert Fx[1, 2] > 0 and cx[1, 2] == pytest.approx(drive[0], rel=0.02)     # RL drives in this run
    assert Fx[1, 0] < 0 and cx[1, 0] == pytest.approx(brake[0], rel=0.02)     # FL brakes
    # a tyre at 1 kN and more grips with a friction coefficient a racing tyre can have
    assert 0.8 < (cy / Fz).min() and (cy / Fz).max() < 3.0
