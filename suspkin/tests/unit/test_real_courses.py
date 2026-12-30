"""The real courses that come with suspkin (data/examples/tracks/README.md) and the track files suspkin reads: each
real file says where it is from, loads as a closed course of the stated length, and can be lapped; a file that
gives the distance to each edge instead of a width is read with the centreline moved to the middle."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from suspkin.dynamics import tracks
from suspkin.server.sim import COURSES, bundled_courses

ROOT = Path(__file__).resolve().parents[2]
TRACKS = ROOT / "data" / "examples" / "tracks"


def test_every_course_is_listed_and_a_real_one_names_its_source_and_licence():
    listed = {c["name"]: c for c in bundled_courses()}
    assert set(listed) == set(COURSES) == {p.stem for p in TRACKS.glob("*.csv")}
    for name, c in listed.items():
        if c["real"]:
            assert "MIT License" in c["about"] and "Copyright (c)" in c["about"] and "github.com" in c["about"], name
        else:
            assert "ade-up" in c["about"] or "invented" in c["label"], name
    assert listed["silverstone_gp_outline"]["width_m"] == 12.0 and listed["fsg_trackdrive_fssim"]["width_m"] is None
    assert "not a Formula Student course" in listed["silverstone_gp_outline"]["about"]


@pytest.mark.parametrize("name, lap, wmin, wmax", [("fsg_trackdrive_fssim", 307.6, 3.2, 5.1),
                                                   ("fsi_trackdrive_fssim", 216.5, 3.1, 5.1)])
def test_the_trackdrive_courses_are_closed_fs_courses(name, lap, wmin, wmax):
    t = tracks.from_csv(TRACKS / f"{name}.csv", laps=1)
    assert t.closed and t.length == pytest.approx(lap, abs=1.5)
    w = t.hw_left + t.hw_right
    assert wmin <= w.min() and w.max() <= wmax
    # starts on the start line heading +x, as the simulator's starting pose
    assert math.hypot(t.x[0], t.y[0]) < 1.0 and abs(t.psi[0]) < 0.4
    # hairpins of a real FS course: tight, but not tighter than a car can turn
    r_min = 1.0 / np.abs(t.kappa).max()
    assert 2.0 < r_min < 6.0
    # the rules' minimum track width is 3 m: the cone lines respect it
    assert w.min() >= 3.0


def test_silverstone_is_the_grand_prix_circuit_in_metres():
    t = tracks.from_csv(TRACKS / "silverstone_gp_outline.csv", width_m=12.0)
    assert t.closed and t.length == pytest.approx(5891.0, rel=0.005)       # the circuit's stated length, to 0.5 %
    assert np.ptp(t.x) == pytest.approx(1031.0, abs=15.0) and np.ptp(t.y) == pytest.approx(1716.0, abs=15.0)
    area = 0.5 * float(np.sum(t.x[:-1] * t.y[1:] - t.x[1:] * t.y[:-1]))
    assert area < 0                                                         # driven clockwise
    assert (t.hw_left + t.hw_right) == pytest.approx(12.0)


def test_a_real_course_is_lapped_by_the_quick_lap(tmp_path):
    from suspkin.dynamics import quicklap as ql
    from suspkin.dynamics.lab import lab_car
    from suspkin.dynamics.setup import load_setup
    car, _ = lab_car(load_setup(ROOT / "data" / "examples" / "generic_fs_car" / "dynamics" / "baseline.yaml"), {})
    env = ql.measure_envelope(car)
    r = ql.lap(car, {"kind": "csv", "path": str(TRACKS / "fsg_trackdrive_fssim.csv")}, pct=1.0, env=env)
    # a 308 m lap of hairpins and short straights: between 15 and 45 km/h average for an FS car at its limit
    v_avg = 307.6 / r["time_s"] * 3.6
    assert 25.0 < v_avg < 70.0, r["time_s"]


def test_a_file_with_the_distance_to_each_edge_is_read_with_the_line_moved_to_the_middle(tmp_path):
    # a circle of radius 50 m as the reference line, 2 m to the right edge (outside) and 6 m to the left (inside)
    th = np.linspace(0, 2 * np.pi, 181)[:-1]
    f = tmp_path / "circle.csv"
    f.write_text("# x_m,y_m,w_tr_right_m,w_tr_left_m\n" + "\n".join(
        f"{50 * math.cos(a):.4f},{50 * math.sin(a):.4f},2.0,6.0" for a in th) + "\n", encoding="utf-8")
    t = tracks.from_csv(f)
    assert t.closed
    r = np.hypot(t.x, t.y)
    assert r == pytest.approx(48.0, abs=0.05)                  # moved 2 m to the left (towards the centre): the middle
    assert (t.hw_left + t.hw_right) == pytest.approx(8.0, abs=1e-6)
    assert t.length == pytest.approx(2 * math.pi * 48.0, rel=0.002)
    # the same columns named in an ordinary header line, and a plain width file, still read
    g = tmp_path / "named.csv"
    g.write_text("x_m,y_m,w_tr_right_m,w_tr_left_m\n0,0,1.5,2.5\n10,0,1.5,2.5\n20,0,1.5,2.5\n30,0,1.5,2.5\n", encoding="utf-8")
    t2 = tracks.from_csv(g)
    assert t2.y == pytest.approx(0.5) and (t2.hw_left + t2.hw_right) == pytest.approx(4.0)
    h = tmp_path / "plain.csv"
    h.write_text("x,y,width\n0,0,4\n10,0,4\n20,1,4\n30,3,4\n", encoding="utf-8")
    assert (tracks.from_csv(h).hw_left * 2) == pytest.approx(4.0)
    bad = tmp_path / "bad.csv"
    bad.write_text("x_m,y_m,w_tr_right_m,w_tr_left_m\n0,0,-1,2\n10,0,1,2\n20,0,1,2\n", encoding="utf-8")
    with pytest.raises(ValueError, match="must be positive"):
        tracks.from_csv(bad)


def test_a_traced_track_is_saved_as_a_centreline_file_that_loads(tmp_path, monkeypatch):
    from suspkin.server.http import App
    from suspkin.server.session import SessionError
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    app = App("t")
    th = np.linspace(0, 2 * np.pi, 25)[:-1]
    xy = [[round(40 * math.cos(a) - 40, 3), round(25 * math.sin(a), 3)] for a in th]
    out = app.route("POST", "/api/sim/track_save", {"path": str(tmp_path / "my course"), "xy": xy, "width_m": 3.5,
                                                    "name": "FS UK sprint, traced", "closed": True})
    f = Path(out["path"])
    assert f.suffix == ".csv" and out["closed"] is True and out["points"] == 25
    text = f.read_text(encoding="utf-8")
    assert text.startswith("# FS UK sprint, traced: a centreline traced from a picture in suspkin.") and "x,y,width" in text
    t = tracks.from_csv(f)
    assert t.closed and t.length == pytest.approx(out["length_m"], abs=0.5) and (t.hw_left * 2) == pytest.approx(3.5)
    # an ellipse of half axes 40 and 25 m: its circumference, to the accuracy of 24 points and a smooth curve
    assert t.length == pytest.approx(math.pi * (3 * 65 - math.sqrt((3 * 40 + 25) * (40 + 3 * 25))), rel=0.02)
    with pytest.raises(SessionError, match="already exist"):
        app.route("POST", "/api/sim/track_save", {"path": str(f), "xy": xy, "width_m": 3.5})
    with pytest.raises(SessionError, match="at least three points"):
        app.route("POST", "/api/sim/track_save", {"path": str(tmp_path / "b.csv"), "xy": xy[:2]})
    with pytest.raises(SessionError, match="between 0.5 and 60 m"):
        app.route("POST", "/api/sim/track_save", {"path": str(tmp_path / "c.csv"), "xy": xy, "width_m": 0})
    with pytest.raises(SessionError, match="full path"):
        app.route("POST", "/api/sim/track_save", {"path": "relative.csv", "xy": xy})
