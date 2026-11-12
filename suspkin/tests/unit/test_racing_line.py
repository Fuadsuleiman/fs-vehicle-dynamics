"""Racing line and QSS lap prediction (suspkin.dynamics.racing_line)."""
import math

import numpy as np
import pytest

from suspkin.dynamics import tracks
from suspkin.dynamics.qss import GGV, speed_profile
from suspkin.dynamics.racing_line import (bending_energy, line_track, optimise_offsets, periodic_profile,
                                          profile_time, qss_time)
from suspkin.dynamics.sweep import track_from_spec


def ring(R=15.0, w=4.0):
    th = np.linspace(0.0, 2 * math.pi, 73)[:-1]
    return tracks.from_points(np.column_stack((R * np.sin(th), R - R * np.cos(th))), w, closed=True, name="ring")


def ggv(ay=15.0, ax=10.0, axn=-15.0):
    sp = np.array([1.0, 10.0, 20.0, 40.0])
    return GGV(sp, np.full(4, ay), np.full(4, ax), np.full(4, axn))


def test_bending_energy_of_a_circle():
    th = np.linspace(0, 2 * math.pi, 401)[:-1]
    for r in (5.0, 20.0):
        P = np.column_stack((r * np.cos(th), r * np.sin(th)))
        assert bending_energy(P, True) == pytest.approx(2 * math.pi / r, rel=1e-3)


def test_ring_line_is_the_outer_circle_and_inside_the_bounds():
    t = ring()
    opt = optimise_offsets(t, 0.7, 0.3)
    a = opt["alpha"]
    assert np.all(a >= -(t.hw_right - 1.0) - 1e-6) and np.all(a <= t.hw_left - 1.0 + 1e-6)
    assert np.allclose(a, -1.0, atol=2e-3)                    # the outer limit (the left normal points inward)
    assert opt["energy_line"] < opt["energy_centreline"]


def test_narrow_track_keeps_the_centreline():
    t = ring(w=1.8)
    a = optimise_offsets(t, 0.7, 0.3)["alpha"]
    assert np.allclose(a, 0.0, atol=1e-5)


def test_line_track_keeps_the_edges_timing_and_start():
    from suspkin.dynamics.sweep import endurance_track_path
    t = tracks.from_csv(endurance_track_path(), 4.0, laps=2)
    lt = line_track(t, 0.7, 0.3)
    assert lt.closed and lt.timing["kind"] == "laps" and lt.timing["laps"] == 2
    assert lt.length < t.length
    assert lt.start["s"] == pytest.approx(lt.length - 2.0)
    le, re = lt.edges()
    le0, re0 = t.edges()
    # the line's edges are the original edges (the half widths are measured along the centreline's normals, so
    # they differ a little where the line crosses the track at an angle)
    s0 = np.linspace(0, t.length, 7200)
    dense = np.column_stack((np.interp(s0, t.s, le0[:, 0]), np.interp(s0, t.s, le0[:, 1])))
    d = np.min(np.hypot(le[:, None, 0] - dense[None, :, 0], le[:, None, 1] - dense[None, :, 1]), axis=1)
    assert np.percentile(d, 95) < 0.1 and d.max() < 0.3
    assert np.all(lt.hw_left >= 0.7 + 0.3 - 0.05) and np.all(lt.hw_right >= 0.7 + 0.3 - 0.05)
    assert lt.info["bending_energy_line"] < lt.info["bending_energy_centreline"]


def test_open_track_starts_on_the_centreline_and_maps_the_gates():
    c = tracks.from_points([(0, 0), (40, 0), (50, 10), (50, 50)], 8.0, closed=False)
    lt = line_track(c, 0.7, 0.3)
    assert abs(lt.offsets[0]) < 1e-3
    g0, g1 = lt.timing["gates_m"]
    assert g0 == pytest.approx(c.timing["gates_m"][0], abs=0.05)
    assert g1 == pytest.approx(lt.length - 1.0, abs=0.3)


def test_track_spec_line_option():
    t = track_from_spec({"kind": "points", "xy": [[0, 0], [40, 0], [50, 10], [50, 50]], "width_m": 8.0,
                         "line": "optimised"})
    assert t.info["racing_line"] == "minimum curvature"
    with pytest.raises(ValueError, match="optimised line"):
        track_from_spec({"kind": "accel", "line": "optimised"})
    with pytest.raises(ValueError, match="line must be"):
        track_from_spec({"kind": "points", "xy": [[0, 0], [40, 0], [50, 10]], "line": "fast"})
    e = track_from_spec({"kind": "endurance", "laps": 4})
    assert e.closed and e.timing["laps"] == 4 and "Endurance" in e.name


def test_periodic_profile_and_qss_time_on_a_ring():
    t = ring(R=20.0, w=3.0)
    g = ggv(ay=12.0)
    v = periodic_profile(t, g, 1.0)
    assert np.allclose(v, math.sqrt(12.0 * 20.0), rtol=0.02)
    assert qss_time(t, v) == pytest.approx(t.length / math.sqrt(12.0 * 20.0), rel=0.02)
    assert v[0] == pytest.approx(v[-1], rel=1e-3)


def test_profile_time_constant_speed():
    t = tracks.from_points([(0, 0), (50, 0), (100, 0)], 4.0, closed=False)
    assert profile_time(t, np.full(len(t.s), 10.0), 2.0, 92.0) == pytest.approx(9.0, rel=1e-6)


def test_corner_line_beats_the_centreline_in_qss():
    from suspkin.dynamics.validation_pt import corner_track
    c = corner_track()
    lt = line_track(c, 0.7, 0.3)
    g = ggv()
    assert qss_time(lt, speed_profile(lt, g, 1.0)) < qss_time(c, speed_profile(c, g, 1.0))
