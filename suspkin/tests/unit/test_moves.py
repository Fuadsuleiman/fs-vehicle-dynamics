"""What moves this (design.moves): every listed move is re-measured on the moved geometry with the outputs module,
so the test never trusts the search's own numbers."""
from __future__ import annotations

import os
from dataclasses import replace

import numpy as np
import pytest

from suspkin.design.moves import TARGETS, MovesError, values, what_moves
from suspkin.model import build_corner, load_hardpoints
from suspkin.outputs.pose import solve_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FRONT = os.path.join(ROOT, "data", "examples", "generic_fs_car", "front.yaml")
REAR = os.path.join(ROOT, "data", "examples", "generic_fs_car", "rear.yaml")


def _moved(hf, m):
    hp = [c for c in hf.corners.values() if c.side == "left"][0]
    pts = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    d = np.asarray(m.xyz_after, float) - pts[m.point]
    pts[m.point] = np.asarray(m.xyz_after, float)
    if m.point == "WC":                                    # the hub carries the wheel (the CARRY rule)
        for k in ("SP", "CP"):
            if k in pts:
                pts[k] = pts[k] + d
    return build_corner(replace(hp, points=pts))


@pytest.mark.parametrize("path,target,change", [(FRONT, "krc_height_mm", -10.0), (FRONT, "bump_steer_deg_per_m", 0.5),
                                                (FRONT, "bump_camber_deg_per_m", -5.0), (FRONT, "motion_ratio", 0.05),
                                                (FRONT, "trail_mm", 3.0), (REAR, "krc_height_mm", 8.0)])
def test_every_move_does_what_it_says(path, target, change):
    hf = load_hardpoints(path)
    r = what_moves(hf, target, change)
    assert r.moves and r.base[target] == pytest.approx(values(build_corner([c for c in hf.corners.values() if c.side == "left"][0]))[target])
    assert [abs(m.move_mm) for m in r.moves] == sorted(abs(m.move_mm) for m in r.moves)
    for m in r.moves:
        assert abs(m.move_mm) <= r.max_move_mm and m.point not in ("SP", "CP")
        after = values(_moved(hf, m))
        assert after[target] - r.base[target] == pytest.approx(change, rel=0.05)
        assert m.after[target] == pytest.approx(after[target], abs=1e-6)
        for k, v in m.side.items():                         # the side effects are the moved geometry's, not a slope
            assert after[k] - r.base[k] == pytest.approx(v, abs=1e-6)
        # one point, one direction
        hp = [c for c in hf.corners.values() if c.side == "left"][0]
        d = np.asarray(m.xyz_after) - np.asarray(hp.points[m.point], float)
        assert np.count_nonzero(np.abs(d) > 1e-12) == 1 and d["xyz".index(m.to_dict()["axis"])] == pytest.approx(m.move_mm)


def test_the_known_answers():
    """Raising the outer lower ball joint lowers the roll centre; the tie-rod heights are the bump-steer adjusters;
    the rocker and pushrod points set the motion ratio and nothing else."""
    hf = load_hardpoints(FRONT)
    rc = what_moves(hf, "krc_height_mm", -10.0).moves[0]
    assert rc.point == "LBJ" and rc.direction == "up"
    bs = what_moves(hf, "bump_steer_deg_per_m", 0.5).moves
    assert {bs[0].point, bs[1].point} == {"TRI", "TRO"} and not bs[0].side and abs(bs[0].move_mm) < 0.5
    mr = what_moves(hf, "motion_ratio", 0.05).moves
    assert all(m.point in ("PI", "PO", "RA1", "RA2", "RD", "DC") and not m.side for m in mr[:4])


def test_design_position_is_the_reference():
    hf = load_hardpoints(FRONT)
    m = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    v = values(m)
    w = solve_pose(m).wheel()
    assert v["caster_deg"] == pytest.approx(w.caster_deg) and v["kpi_deg"] == pytest.approx(w.kpi_deg)
    assert v["scrub_radius_mm"] == pytest.approx(w.scrub_radius_mm) and v["trail_mm"] == pytest.approx(w.trail_mm)
    assert set(v) == set(TARGETS)


def test_cad_frame_and_refusals(tmp_path):
    import yaml
    doc = yaml.safe_load(open(FRONT, encoding="utf-8"))
    doc["conventions"]["frame"] = "CAD_AXES"
    doc["conventions"]["cad_axes"] = {"forward": "+Z", "up": "+Y"}
    cs = doc["corners"]
    for c in (cs.values() if isinstance(cs, dict) else cs):
        c["points"] = {k: [v[1], v[2], v[0]] for k, v in c["points"].items()}
        ax = c["topology"]["steering"]["axis"]
        c["topology"]["steering"]["axis"] = [ax[1], ax[2], ax[0]]
    p = tmp_path / "front_cad.yaml"
    p.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    r = what_moves(load_hardpoints(p), "krc_height_mm", -10.0)
    m = r.moves[0]
    assert "forward +Z" in r.cad_axes and m.point == "LBJ"
    assert m.xyz_after_cad == pytest.approx([m.xyz_after[1], m.xyz_after[2], m.xyz_after[0]], abs=1e-9)
    assert m.move_cad == pytest.approx([0.0, m.move_mm, 0.0], abs=1e-9)        # up is the file's +Y
    hf = load_hardpoints(FRONT)
    for kw, msg in (({"target": "wings"}, "unknown number"), ({"change": 0.0}, "other than zero"),
                    ({"change": float("nan")}, "other than zero"), ({"max_move": 500.0}, "between 1 and 100")):
        args = {"target": "krc_height_mm", "change": 5.0, "max_move": 25.0, **kw}
        with pytest.raises(MovesError, match=msg):
            what_moves(hf, args["target"], args["change"], max_move=args["max_move"])
    far = what_moves(hf, "krc_height_mm", -400.0, max_move=5.0)
    assert not far.moves and "No single point" in far.notes[0]


def test_moves_routes():
    import json
    import urllib.error
    import urllib.request

    from suspkin.server.http import start_in_thread
    httpd, _app, port = start_in_thread("t")
    base = f"http://127.0.0.1:{port}"

    def call(path, body=None):
        req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                     method="GET" if body is None else "POST",
                                     headers={"X-Suspkin-Token": "t", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=120) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())
    try:
        assert call("/api/moves/info")[0] == 400
        assert call("/api/open", {"example": "generic_fs_car"})[0] == 200
        st, info = call("/api/moves/info")
        assert st == 200 and set(info["axles"]) == {"front", "rear"} and len(info["targets"]) == len(TARGETS)
        st, r = call("/api/moves/find", {"axle": "front", "target": "krc_height_mm", "change": -10.0})
        assert st == 200 and r["moves"][0]["point"] == "LBJ" and r["axle"] == "front"
        m = r["moves"][0]
        assert call("/api/edit", {"axle": "front", "key": m["point"], "xyz": m["xyz_after"]})[0] == 200
        now = call("/api/moves/info")[1]["axles"]["front"]["krc_height_mm"]
        assert now == pytest.approx(info["axles"]["front"]["krc_height_mm"] - 10.0, abs=0.5)
        assert call("/api/moves/find", {"axle": "middle", "target": "krc_height_mm", "change": 1})[0] == 400
        assert call("/api/moves/find", {"axle": "front", "target": "krc_height_mm", "change": "x"})[0] == 400
        assert call("/api/moves/find", {"axle": "front", "target": "wings", "change": 1})[0] == 400
    finally:
        httpd.shutdown()
