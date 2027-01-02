"""Full-vehicle dynamics invariants on random generic FS cars (a random front and rear corner, the baseline setup,
the linear verification tyre so that the analytical references apply: no aero, no rolling resistance, an open rear
differential, a small wheel spin inertia; docs/dynamics_validation.md).

* straight line: a symmetric car driven straight does not yaw, roll or drift sideways;
* mirror: a left step steer mirrors the right one (yaw rate, roll, a_y, understeer angle, left/right Fz);
* steady state at small inputs: the understeer gradient against the bicycle model with roll steer, the roll gradient
  and LLTD against the rigid-chassis roll model (analytic.roll_response); the cars are aligned to zero static toe
  (``align_toe``) as the bicycle model assumes;
* energy: with dampers, tyre damping and tyre slip forces off, the total energy is conserved within the bounded
  O(h) error of the symplectic Euler step, and halving the step halves the error;
* convergence: the step-steer yaw-rate response converges as the step is refined.

Each random car builds its corner maps (≈ 12 s), so the default run uses one random car (index 1; index 0 is the
shipped car, which the validation suite covers); ``SUSPKIN_PROPERTY_EXAMPLES`` = n > 2 runs n − 1 random generic
cars and the pullrod-front car.
"""
from __future__ import annotations

import copy
import os

import numpy as np
import pytest
import yaml

import property_cars as G

C_ALPHA = 20000.0
#: (front corner base, index): random generic cars, plus (deep runs) a random pullrod front, another rod and rocker
#: layout with 0.5 deg/deg of roll steer (the car that found audit #7)
CARS = [("dw_pushrod", i) for i in range(1, max(2, G.N_EXAMPLES))] + ([("dw_pullrod", 1)] if G.N_EXAMPLES > 2 else [])


def align_toe(pts):
    """Zero static toe, camber kept: the spin-axis point SP turned about z onto the lateral plane through WC (the
    alignment of a built car; the bicycle reference assumes zero static toe, which a toed linear tyre breaks: its
    toe forces turn with the steer and add a yaw moment, ≈ 0.03 deg/g at ±0.3° of toe)."""
    wc, sp = np.asarray(pts["WC"], float), np.asarray(pts["SP"], float)
    d = sp - wc
    pts["SP"] = [float(x) for x in wc + np.array([0.0, np.sign(d[1]) * np.hypot(d[0], d[1]), d[2]])]


@pytest.fixture(scope="module", params=CARS, ids=[f"{k}#{i}" for k, i in CARS])
def car(request, tmp_path_factory):
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.setup import load_setup, setup_from_dict
    from suspkin.dynamics.validation import BASELINE, LINEAR_CASE
    from suspkin.tyre.linear import LinearTyre

    front, i = request.param
    d = tmp_path_factory.mktemp(f"dyncar_{front}{i}")
    old = os.environ.get("SUSPKIN_CACHE")
    os.environ["SUSPKIN_CACHE"] = str(d / "cache")
    try:
        files = {}
        for ax, key, partner in (("front", front, "FR"), ("rear", "dw_pushrod_rear", "RR")):
            doc = copy.deepcopy(G.cached_corner(key, i).doc)
            doc["corners"][0]["symmetric_partner"] = partner
            align_toe(doc["corners"][0]["points"])
            doc["vehicle"] = yaml.safe_load((G.DATA / "examples" / "generic_fs_car" / f"{ax}.yaml")
                                            .read_text(encoding="utf-8")).get("vehicle", {})
            files[ax] = d / f"{ax}.yaml"
            files[ax].write_text(yaml.safe_dump(doc), encoding="utf-8")
        raw = copy.deepcopy(load_setup(BASELINE).raw)
        raw["car"] = {"front": str(files["front"]), "rear": str(files["rear"])}
        for ax in ("front", "rear"):
            g = raw["arb"][ax].get("geometry")
            if front != "dw_pushrod" and ax == "front":
                raw["arb"][ax].pop("geometry", None)      # the example bar is laid out for the pushrod rocker
            elif g:
                raw["arb"][ax]["geometry"] = str((BASELINE.parent / g).resolve())
        raw["tyre"]["file"] = str((BASELINE.parent / raw["tyre"]["file"]).resolve())
        s = setup_from_dict(raw, d).with_values(LINEAR_CASE)
        yield build_car(s, tyre=LinearTyre(C_alpha=C_ALPHA, C_kappa=40000.0, R0=0.24, Cz=105000.0))
    finally:
        if old is None:
            os.environ.pop("SUSPKIN_CACHE", None)
        else:
            os.environ["SUSPKIN_CACHE"] = old


def _run(car, rack, t=3.0, dt=1e-3, **kw):
    from suspkin.dynamics import tracks
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.simulate import simulate

    tr = tracks.straight(400, width_m=400, speed=15.0)
    return simulate(car, tr, OpenLoop(car, rack=rack, v_target=15.0), t_max=t, dt=dt, stop_on=(), **kw).channels


def test_straight_symmetric_car_does_not_yaw(car):
    c = _run(car, lambda t: 0.0)
    for k in ("yaw_rate", "roll", "ay"):
        assert np.abs(c[k]).max() < 1e-9, k
    for a, b in (("Fz_FL", "Fz_FR"), ("Fz_RL", "Fz_RR")):
        assert np.allclose(c[a], c[b], rtol=1e-9, atol=1e-6)


def test_left_and_right_step_steer_mirror(car):
    a = _run(car, lambda t: -2.0 * min(t / 0.5, 1.0))
    b = _run(car, lambda t: 2.0 * min(t / 0.5, 1.0))
    assert abs(a["yaw_rate"][-1]) > 5.0
    for k in ("yaw_rate", "roll", "ay", "understeer_angle", "steer"):
        assert np.allclose(a[k], -b[k], rtol=1e-9, atol=1e-9 * np.abs(a[k]).max()), k
    for k in ("vx", "pitch", "heave"):
        assert np.allclose(a[k], b[k], rtol=1e-9, atol=1e-12 + 1e-9 * np.abs(a[k]).max()), k
    for l, r in (("FL", "FR"), ("RL", "RR")):
        assert np.allclose(a[f"Fz_{l}"], b[f"Fz_{r}"], rtol=1e-9, atol=1e-6)


def test_steady_state_matches_the_linear_references(car):
    from suspkin.dynamics import analytic
    from suspkin.dynamics.validation import steady_turn

    ref = analytic.bicycle_understeer(car, (2 * C_ALPHA, 2 * C_ALPHA))
    rr = analytic.roll_response(car)
    for rack in (-1.0, -3.0):
        s = steady_turn(car, rack)
        # 3 % on the tyre term (the validation tolerance) and 5 % on the roll-steer term, which inherits the error of
        # the roll model's suspension roll (the roll gradient tolerance below)
        tol = 0.03 * abs(ref["K_tyre_deg_per_g"]) + 0.05 * abs(ref["K_roll_steer_deg_per_g"])
        assert s["K_deg_per_g"] == pytest.approx(ref["K_deg_per_g"], abs=tol)
        assert s["roll_deg_per_g"] == pytest.approx(rr["roll_gradient_deg_per_g"], rel=0.05)
        assert s["lltd_front"] == pytest.approx(rr["lltd_front"], abs=0.01)


def test_energy_is_conserved_without_damping_and_slip(car):
    from suspkin.dynamics.elements import Aero
    from suspkin.dynamics.model import Inputs, Model, initial_state, static_equilibrium

    p = car.params.with_(damping=False, tyre_damping=False, tyre_horizontal=False, aero=Aero(0, 0, 0.5, 1.2, 0.3))
    m = Model(p)
    eq = static_equilibrium(m, initial_state(m, 10.0), solve_preload=False)
    st0 = eq.copy()
    st0.V = st0.V + np.array([0.0, 0.0, 0.15])
    st0.w = np.array([0.3, 0.2, 0.4])
    st0.sd = np.array([0.1, -0.2, 0.15, 0.05])
    E0 = m.energy(st0)["total"]
    e_osc = E0 - m.energy(eq)["total"]
    err = {}
    for dt in (1e-3, 5e-4):
        st, worst = st0.copy(), 0.0
        for _ in range(int(1.0 / dt)):
            st, _ = m.step(st, Inputs(), dt)
            worst = max(worst, abs(m.energy(st)["total"] - E0))
        err[dt] = worst / e_osc
    assert err[1e-3] < 0.03
    assert err[5e-4] < 0.65 * err[1e-3]          # O(h): halving the step about halves the bounded error


def test_step_steer_converges_with_the_time_step(car):
    res = {}
    for dt in (2e-3, 1e-3, 5e-4, 2.5e-4):
        res[dt] = _run(car, lambda t: -3.0 if t > 0.2 + 1e-9 else 0.0, t=1.0, dt=dt, log_hz=100.0, driver_hz=1.0 / dt)
    ref = res[2.5e-4]
    peak = np.abs(ref["yaw_rate"]).max()
    errs = [np.abs(np.interp(ref["time"], res[dt]["time"], res[dt]["yaw_rate"]) - ref["yaw_rate"]).max() / peak
            for dt in (2e-3, 1e-3, 5e-4)]
    assert errs[0] > errs[1] > errs[2]
    assert errs[1] < 0.03
