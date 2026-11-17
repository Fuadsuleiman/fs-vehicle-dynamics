"""Audit (docs/review_audit_mutation.md): the full-vehicle equations of motion checked by their invariants, fast.

Kane's equations of a conservative system (no damping, no tyre slip, no aero) conserve the total energy exactly,
so the energy change over one integrator step of length h is O(h²): halving h quarters it. A wrong term of the
mass matrix, of the velocity-product (bias) terms or of the generalised forces adds a power error P and the change
becomes P h (halving h only halves it). The 3 s energy run of the validation suite (33 s) checks the same physics
but sits outside the per-module test budget; this one-step check takes a second. With no horizontal external force
the horizontal momentum is kept to the integrator's O(h²) error in every step.

The attitude update uses Rodrigues' formula: it must equal the matrix exponential of [w]× and be a rotation.
"""
import math

import numpy as np
import pytest
import scipy.linalg as sla

from suspkin.dynamics.model import Inputs, Model, initial_state, rot_exp, static_equilibrium


@pytest.fixture(scope="module")
def conservative():
    from suspkin.dynamics import validation as V
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.elements import Aero
    car = load_car(V.BASELINE)
    p = car.params.with_(damping=False, tyre_damping=False, tyre_horizontal=False, aero=Aero(0, 0, 0.5, 1.2, 0.3))
    m = Model(p)
    return m, static_equilibrium(m, initial_state(m, 10.0), solve_preload=False)


def _momentum(m, st):
    p = m.p
    e = p.maps.evaluate(st.s, st.rack)
    vu = st.V + np.cross(st.w, e["W"] - p.r_cg) + e["W_s"] * st.sd[:, None]
    return st.R @ (p.M_s * st.V + (p.m_u[:, None] * vu).sum(0))


@pytest.mark.parametrize("seed", range(3))
def test_one_step_energy_change_is_second_order(conservative, seed):
    m, st_eq = conservative
    rng = np.random.default_rng(seed)
    st0 = st_eq.copy()
    st0.V = st0.V + np.array([0.0, 0.3 * rng.standard_normal(), 0.2 * rng.standard_normal()])
    st0.w = rng.normal(scale=0.4, size=3)
    st0.sd = rng.normal(scale=0.2, size=4)
    E0 = m.energy(st0)["total"]
    dE = []
    for h in (1e-4, 5e-5, 2.5e-5):
        st, _ = m.step(st0.copy(), Inputs(), h)
        dE.append(m.energy(st)["total"] - E0)
    r1, r2 = dE[0] / dE[1], dE[1] / dE[2]
    assert 3.6 < r1 < 4.4 and 3.6 < r2 < 4.4, (dE, r1, r2)
    assert abs(dE[2]) / 2.5e-5 < 5.0                     # the residual power falls with h (watts at h = 25 µs)
    # horizontal momentum: no horizontal external force; one 1 ms step keeps it to 1e-7 (the integrator's error,
    # O(h²) per step; a wrong force or mass term moves it by orders of magnitude more)
    P0 = _momentum(m, st0)
    st, _ = m.step(st0.copy(), Inputs(), 1e-3)
    assert np.linalg.norm(_momentum(m, st)[:2] - P0[:2]) <= 1e-7 * max(1.0, np.linalg.norm(P0[:2]))


@pytest.mark.parametrize("w", [[0.3, -0.2, 0.5], [1e-3, 2e-3, -4e-3], [0.0, 0.0, 2.5], [1.0, 1.0, 1.0], [2e-13, 0, 0]])
def test_rodrigues_rotation_is_the_matrix_exponential(w):
    w = np.asarray(w, float)
    W = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    R = rot_exp(w)
    np.testing.assert_allclose(R, sla.expm(W), atol=1e-12)
    if np.linalg.norm(w) > 1e-12:
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-14)
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-14)
        np.testing.assert_allclose(R @ w, w, atol=1e-14)          # the axis is fixed
    th = np.linalg.norm(w)
    if th > 1e-6:
        assert math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))) == pytest.approx(th, rel=1e-9)


def test_downforce_reaches_the_axles_in_its_split():
    """Downforce ½ρV²C_lA is applied at the axle lines (s: elements.Aero): in the vertical static equilibrium at
    speed the front and rear axle loads grow by exactly the front and rear shares (moment balance about the CG),
    up to the small change of the contact geometry with the ride height."""
    from suspkin.dynamics import validation as V
    from suspkin.dynamics.build import load_car
    from suspkin.dynamics.elements import Aero
    p0 = load_car(V.BASELINE).params
    Fz = {}
    for tag, aero in (("off", Aero(0.0, 0.0, 0.4, 1.2, 0.3)), ("on", Aero(3.0, 0.0, 0.4, 1.2, 0.3))):
        m = Model(p0.with_(aero=aero, tyre_horizontal=False))
        st = static_equilibrium(m, initial_state(m, 20.0), solve_preload=False)
        Fz[tag] = m.accelerations(st, Inputs())[1]["Fz"]
    down = 0.5 * 1.2 * 20.0 ** 2 * 3.0
    dF = Fz["on"] - Fz["off"]
    assert dF[0] + dF[1] == pytest.approx(0.4 * down, rel=5e-3)
    assert dF[2] + dF[3] == pytest.approx(0.6 * down, rel=5e-3)
    assert dF[0] == pytest.approx(dF[1], rel=1e-9) and dF[2] == pytest.approx(dF[3], rel=1e-9)


def test_a_run_starts_rolling_freely_at_its_speed(conservative):
    """initial_state: the body moves at the given speed and every wheel spins at V/R_e, so the longitudinal slip of
    every tyre is (close to) zero at the start (no launch transient from a skidding or spinning wheel)."""
    m, _ = conservative
    for v in (5.0, 20.0):
        st = initial_state(m, v)
        assert st.V[0] == v and not st.w.any()
        # before any equilibrium solve: Ω = V/(R0 − static deflection), the loaded radius, which differs from the
        # MF effective rolling radius by ~1 % (the equilibrium solve then sets Ω = V_cx/R_e exactly)
        Re = float(m.p.tyre.effective_radius(m.p.M_total * m.p.gravity / 4.0))
        np.testing.assert_allclose(st.Om * Re, v, rtol=3e-2)
        st = static_equilibrium(m, st, solve_preload=False)
        ev = m.accelerations(st, Inputs())[1]
        slip = np.asarray(ev["Vsx"]) / np.abs(np.asarray(ev["Vcx"]))      # instantaneous slip ratio, −V_sx/|V_cx|
        assert np.abs(slip).max() < 2e-3, slip


def _synthetic_maps():
    """Front and rear AxleMaps whose every channel is a known cubic in s (and, on the front, linear in rack), with
    exact derivatives: cubic Hermite interpolation must reproduce them to round-off."""
    from suspkin.dynamics.maps import NCH, AxleMap
    s = np.linspace(-0.04, 0.04, 9)
    rack = np.linspace(-20.0, 20.0, 5)
    k = np.arange(NCH, dtype=float)

    def f(si, r):          # value per channel
        return 0.1 + 0.01 * k + (0.5 + 0.02 * k) * si - (2.0 + 0.1 * k) * si ** 2 + (30.0 - k) * si ** 3 + 1e-3 * k * r

    def df(si, r):
        return (0.5 + 0.02 * k) - 2 * (2.0 + 0.1 * k) * si + 3 * (30.0 - k) * si ** 2

    def mk(axle, racks):
        V = np.array([[f(si, r) for si in s] for r in racks])
        D = np.array([[df(si, r) for si in s] for r in racks])
        pts = np.zeros((len(racks), len(s), 1, 3))
        return AxleMap(axle, s, np.asarray(racks, float), V, D, pts, ["WC"], has_rack=len(racks) > 1)

    return mk("front", rack), mk("rear", [0.0]), f, df


@pytest.mark.parametrize("sv, rack", [(0.013, 7.5), (-0.031, -12.0), (0.0, 0.0), (0.04, 20.0), (0.021, -3.3)])
def test_corner_maps_interpolate_cubics_exactly(sv, rack):
    """CarMaps: cubic Hermite in bump with the exact derivatives, linear in rack: a cubic-in-s, linear-in-rack
    channel is reproduced exactly; the right corners carry the mirrored template at −rack (polar vectors y → −y,
    axial vectors (Ω, the left-pointing spin axis a) the other two components), the rear the rack-free map."""
    from suspkin.dynamics.maps import CH, CarMaps
    front, rear, f, _ = _synthetic_maps()
    cm = CarMaps(front, rear)
    e = cm.evaluate(np.full(4, sv), rack)
    want_f, want_r = f(sv, rack), f(sv, 0.0)
    want_fr = f(sv, -rack)
    polar, axial = np.array([1, -1, 1.0]), np.array([-1, 1, -1.0])
    for name, (i0, w) in CH.items():
        got = np.asarray(e[name]).reshape(4, -1)
        np.testing.assert_allclose(got[0], want_f[i0:i0 + w], rtol=1e-12, atol=1e-12, err_msg=name)
        np.testing.assert_allclose(got[2], want_r[i0:i0 + w], rtol=1e-12, atol=1e-12, err_msg=name)
        mir = polar if name in ("W", "W_s", "W_ss") else axial if name in ("a", "a_s", "Om") else np.ones(1)
        np.testing.assert_allclose(got[1], want_fr[i0:i0 + w] * mir, rtol=1e-12, atol=1e-12, err_msg=name)
        np.testing.assert_allclose(got[3], want_r[i0:i0 + w] * mir, rtol=1e-12, atol=1e-12, err_msg=name)


def test_corner_maps_extrapolate_linearly_beyond_the_grid():
    """Beyond the bump grid the maps continue along the end tangent (the exact end derivative)."""
    from suspkin.dynamics.maps import CH, CarMaps
    front, rear, f, df = _synthetic_maps()
    cm = CarMaps(front, rear)
    for sv, end in ((0.05, 0.04), (-0.055, -0.04)):
        e = cm.evaluate(np.full(4, sv), 0.0)
        want = f(end, 0.0) + (sv - end) * df(end, 0.0)
        i0, _ = CH["L"]
        assert float(e["L"][0]) == pytest.approx(want[i0], rel=1e-12)
        assert float(e["L"][2]) == pytest.approx(want[i0], rel=1e-12)
    # and beyond the rack grid the rack is clamped to its end line
    e1, e2 = cm.evaluate(np.zeros(4), 20.0), cm.evaluate(np.zeros(4), 35.0)
    np.testing.assert_allclose(e1["W"], e2["W"])


def test_mean_steer_and_replay_points_of_the_corner_maps():
    """mean_steer: a left-pointing spin axis turned by δ about z is (−sin δ, cos δ, 0), so the front axle's mean steer
    at a rack travel is δ (left turn +) when the right corner mirrors the left (δ(−r) = −δ(r)). corner_points: the
    replay hardpoints are bilinear in bump and rack, exact for points that move linearly in both."""
    from suspkin.dynamics.maps import CH, AxleMap, CarMaps, NCH
    s = np.linspace(-0.04, 0.04, 9)
    rack = np.linspace(-20.0, 20.0, 5)
    delta = lambda r: 0.012 * r                                       # noqa: E731  rad per mm of rack
    i0, _ = CH["a"]

    def mk(axle, racks):
        V = np.zeros((len(racks), len(s), NCH))
        for j, r in enumerate(racks):
            V[j, :, i0:i0 + 3] = (-math.sin(delta(r)), math.cos(delta(r)), 0.0)
        pts = np.array([[[[1.0 + 2.0 * si + 0.01 * r, 3.0 - 0.5 * si, 0.2 * r]] for si in s] for r in racks])
        return AxleMap(axle, s, np.asarray(racks, float), V, np.zeros_like(V), pts, ["P"], has_rack=len(racks) > 1)

    cm = CarMaps(mk("front", rack), mk("rear", [0.0]))
    for r in (-20.0, -10.0, 0.0, 10.0, 20.0):
        assert cm.mean_steer(r) == pytest.approx(delta(r), abs=1e-14)
    for si, r in ((0.013, 7.5), (-0.031, -12.0), (0.037, 19.0)):          # inside the grid (its ends are clipped)
        p = cm.corner_points("front", si, r)
        np.testing.assert_allclose(p, [[1.0 + 2.0 * si + 0.01 * r, 3.0 - 0.5 * si, 0.2 * r]], atol=1e-12)
    np.testing.assert_allclose(cm.corner_points("rear", 0.01, 0.0), [[1.02, 2.995, 0.0]], atol=1e-12)
