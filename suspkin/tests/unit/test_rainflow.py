"""Rainflow counting (ASTM E1049-85 §5.4.4) and the cycle histograms (suspkin.forces.rainflow)."""
import numpy as np
import pytest

from suspkin.forces.rainflow import rainflow, range_histogram, range_mean_matrix, reversals


def _by_range(c):
    out = {}
    for r, n in zip(c.range, c.count):
        out[float(r)] = out.get(float(r), 0.0) + float(n)
    return out


def test_astm_e1049_worked_example():
    c = rainflow([-2, 1, -3, 5, -1, 3, -4, 4, -2])
    assert _by_range(c) == {3.0: 0.5, 4.0: 1.5, 6.0: 0.5, 8.0: 1.0, 9.0: 0.5}
    # the one full cycle is E-F (−1 to 3), mean 1
    full = [(r, m) for r, m, n in c.to_rows() if n == 1.0]
    assert full == [(4.0, 1.0)]


def test_reversals_drop_plateaus_and_monotonic_points():
    v, i = reversals([0, 1, 1, 2, 3, 2, 2, 1, 4])
    assert v.tolist() == [0, 3, 1, 4] and i.tolist() == [0, 4, 7, 8]
    v, _ = reversals([0, 1, 0.9, 3, 0], gate=0.5)          # the 0.1 dip is inside the gate
    assert v.tolist() == [0, 3, 0]


def test_sine_counts_one_cycle_per_period_and_histograms_conserve_cycles():
    t = np.linspace(0, 10, 4001)
    x = 100 * np.sin(2 * np.pi * t) + 20
    c = rainflow(x)
    full = c.count[np.isclose(c.range, 200, rtol=1e-3)].sum()
    assert full == pytest.approx(10.0, abs=0.5)
    e, n, m = range_histogram(c, 10)
    assert n.sum() == pytest.approx(c.total) and e[-1] == pytest.approx(c.range.max())
    assert abs(m[-1] - 20) < 1.0                             # the full cycles of the top bin swing about 20
    M = range_mean_matrix(c, e, [-100, 0, 50, 100])
    assert M.sum() == pytest.approx(c.total)


def test_degenerate_histories():
    assert rainflow([]).total == 0.0 and rainflow([5.0]).total == 0.0
    c = rainflow([0.0, 2.0])
    assert c.to_rows() == [(2.0, 1.0, 0.5)]
    with pytest.raises(ValueError):
        rainflow([0, np.nan, 1])
