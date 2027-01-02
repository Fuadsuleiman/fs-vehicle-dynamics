"""Audit (docs/review_audit_mutation.md): the force elements of the full-vehicle model by their physics.

* stops: the stored energy is the integral of the stop forces (dE/dc = F_bump + F_droop), so the model's energy
  balance holds;
* damper: piecewise-linear through the table points, rebound mirrored, the end slopes continued beyond both ends;
* aero: ½ρV² C_lA split front/rear, drag ½ρV|V| C_dA (opposing the motion), ride-height scaling;
* brakes: the pedal share split by the bias, conserving the total;
* locked differential: equal and opposite coupling torques that close the wheel-speed difference without
  overshoot at any step size.
"""
import numpy as np
import pytest

from suspkin.dynamics.elements import Aero, Brakes, DamperTable, Powertrain, Stops


def test_stop_energy_is_the_integral_of_the_stop_forces():
    st = Stops(np.array([0.02, 0.015]), np.array([150e3, 90e3]), np.array([0.005, 0.008]), np.array([0.025, 0.03]),
               np.array([2e6, 1e6]))
    h = 1e-7
    for c in (-0.06, -0.031, -0.01, 0.0, 0.017, 0.021, 0.04):
        x = np.full(2, c)
        fb, fd = st.force(x)
        dE = (st.energy(x + h) - st.energy(x - h)) / (2 * h)
        np.testing.assert_allclose(dE, fb + fd, rtol=1e-6, atol=1e-6)
        assert np.all(fb >= 0.0) and np.all(fd <= 0.0)
    # inside both gaps nothing acts and nothing is stored
    fb, fd = st.force(np.array([0.01, -0.02]))
    assert not fb.any() and not fd.any() and not st.energy(np.array([0.01, -0.02])).any()
    # the elastomer law k x (1 + (x/x_p)²) beyond the gap
    fb, _ = st.force(np.array([0.03, 0.03]))
    np.testing.assert_allclose(fb, [150e3 * 0.01 * (1 + (0.01 / 0.005) ** 2), 90e3 * 0.015 * (1 + (0.015 / 0.008) ** 2)])


def test_damper_table_interpolation_and_extrapolation():
    d = DamperTable.from_tables([[0, 0], [0.05, 150], [0.3, 350]], [[0, 0], [0.1, 300], [0.4, 600]])
    # through the points, mirrored rebound
    np.testing.assert_allclose(d.force(np.array([0.0, 0.05, 0.3, -0.1, -0.4])), [0.0, 150.0, 350.0, -300.0, -600.0])
    # linear between them
    assert float(d.force(np.array([0.175]))[0]) == pytest.approx(250.0)
    assert float(d.force(np.array([-0.25]))[0]) == pytest.approx(-450.0)
    # the last segment's slope beyond each end (800 N s/m in bump, 1000 N s/m in rebound)
    np.testing.assert_allclose(d.force(np.array([0.5, 1.0])), [350.0 + 800.0 * 0.2, 350.0 + 800.0 * 0.7])
    np.testing.assert_allclose(d.force(np.array([-0.6, -1.0])), [-600.0 - 1000.0 * 0.2, -600.0 - 1000.0 * 0.6])
    # a mixed array takes each element's branch
    np.testing.assert_allclose(d.force(np.array([0.5, 0.05, -0.6])), [510.0, 150.0, -800.0])


def test_aero_forces_closed_form_and_ride_height_scaling():
    a = Aero(ClA=3.2, CdA=1.4, front_split=0.42, rho=1.2, drag_height=0.3)
    q = 0.5 * 1.2 * 20.0 ** 2
    f, r, d = a.forces(20.0)
    assert (f, r, d) == pytest.approx((q * 3.2 * 0.42, q * 3.2 * 0.58, q * 1.4))
    assert a.forces(-20.0)[2] == pytest.approx(-d)     # reversing: drag still opposes the motion (V|V|)
    s = Aero(3.2, 1.4, 0.42, 1.2, 0.3, rh_front=np.array([-0.02, 0.0, 0.02]), scale_front=np.array([1.1, 1.0, 0.8]),
             rh_rear=np.array([-0.02, 0.02]), scale_rear=np.array([0.9, 1.1]))
    fs, rs, ds = s.forces(20.0, dh_front=0.01, dh_rear=-0.01)
    assert fs == pytest.approx(f * 0.9) and rs == pytest.approx(r * 0.95) and ds == pytest.approx(d)


def test_brakes_split_by_the_bias_and_clip_the_pedal():
    b = Brakes(max_total=4000.0, bias_front=0.65)
    T = b.torques(0.5)
    np.testing.assert_allclose(T, [650.0, 650.0, 350.0, 350.0])
    assert T.sum() == pytest.approx(2000.0)
    np.testing.assert_allclose(b.torques(1.7), b.torques(1.0)) and np.testing.assert_allclose(b.torques(-1.0), 0.0)


@pytest.mark.parametrize("layout, i, j", [("rear_diff", 2, 3), ("front_diff", 0, 1)])
def test_locked_differential_closes_the_speed_difference_without_overshoot(layout, i, j):
    p = Powertrain(layout, 60.0, 4.0, 80e3, 20000.0, 0.95, 80e3, diff="locked", tc_enabled=False)
    J = np.full(4, 0.4)
    om = np.array([50.0, 52.0, 55.0, 49.0])
    for dt in (1e-4, 1e-3, 5e-3, 2e-2):
        t = p.coupling(om, J, dt)
        assert t[i] == -t[j] and t.sum() == 0.0
        assert np.count_nonzero(t) == 2
        assert np.sign(t[i]) == np.sign(om[j] - om[i])          # the slower wheel is driven up
        new = om + t * dt / J
        r = (new[j] - new[i]) / (om[j] - om[i])
        assert 0.0 <= r < 1.0                                   # closes, never overshoots
    assert not Powertrain(layout, 60.0, 4.0, 80e3, 20000.0, 0.95, 80e3, diff="open").coupling(om, J, 1e-3).any()
    assert not Powertrain("hub4", 21.0, 13.0, 35e3, 20000.0, 0.92, 80e3, diff="locked").coupling(om, J, 1e-3).any()
