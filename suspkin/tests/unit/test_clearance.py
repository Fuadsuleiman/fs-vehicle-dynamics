"""Clearance scene, sweep and the phase-3 exit gate ("finds a seeded clash"): a seeded interference is found at the
right pose with the distance within 0.1 mm of an analytic or brute-force value, and a clean geometry reports no
clash. Also the design ``min_clearance`` constraint."""
import copy
import math

import numpy as np
import pytest
import yaml

from conftest import PUSHROD_YAML, load_yaml
from suspkin.clearance import (Capsule, Revolved, clearance_sweep, envelope_from_dict, load_envelope,
                               pair_distances, upright_frame)
from suspkin.clearance.geometry import capsule_revolved, polygon_sdf_many
from suspkin.clearance.scene import EnvelopeError, auto_pairs, build_scene
from suspkin.model import load_hardpoints, load_hardpoints_dict
from suspkin.model.corner import build_corner
from suspkin.sensitivity.hardpoints import with_coordinates
from suspkin.sweeps import _follow
from suspkin.solver.continuation import ContinuationOptions

ULM_F = "data/ulm019_front.yaml"
S = "suspkin.envelope/1"


@pytest.fixture(scope="module")
def ulm_front():
    """ULM019 front-left with the ASSUMED generic 13 in FS rim as its wheel spec (the team's file has no rim; since
    the parity phase the clearance check takes the rim from the car's wheel spec and never assumes one silently)."""
    import dataclasses
    import os

    c = load_hardpoints(os.path.join(os.path.dirname(__file__), "..", "..", ULM_F)).corners["FL"]
    return dataclasses.replace(c, wheel_spec={"rim_preset": "fs_13in"})


def _grid_states(model, bumps, racks):
    """Solved q at every grid point by the same continuation as the checker (independent of the checker's loop)."""
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    out = {}
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    for z in bumps:
        col = _follow(model, line[z][0], "rack_travel", racks, {"wheel_centre_z": z}, o)
        for r in racks:
            out[(z, r)] = col[r][0]
    return out


def test_scene_attaches_to_the_solved_pose(ulm_front):
    m = build_corner(ulm_front)
    env = load_envelope(None)
    ps = __import__("suspkin.outputs.pose", fromlist=["solve_pose"]).solve_pose(m, None, wheel_centre_z=20.0,
                                                                                 rack_travel=-15.0)
    items = {it.name: it for it in build_scene(m, ps.q, env)}
    X = m.system.state(ps.q)
    assert np.allclose(items["tie_rod"].primitive.a, X.pt("TRI")) and np.allclose(items["tie_rod"].primitive.b,
                                                                                    X.pt("TRO"))
    C, R = upright_frame(X, m.spin_sign)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-12) and np.linalg.det(R) == pytest.approx(1.0)
    rim = items["rim"].primitive
    assert np.allclose(rim.origin, X.pt("WC")) and rim.axis @ (X.pt("SP") - X.pt("WC")) * m.spin_sign > 0
    # the upright frame is rigid: upright points keep their frame coordinates between poses
    X0 = m.system.state(m.q0)
    C0, R0 = upright_frame(X0, m.spin_sign)
    for k in ("LBJ", "UBJ", "TRO"):
        assert np.allclose(R @ (X.pt(k) - C), R0 @ (X0.pt(k) - C0), atol=1e-9)
    # a caliper box fixed in the upright frame moves with it
    env2 = envelope_from_dict({"schema": S, "caliper": {"centre": [60, -40, 90], "half_size": [30, 20, 45]}})
    cal = {it.name: it for it in build_scene(m, ps.q, env2)}["caliper"].primitive
    assert np.allclose(cal.centre, C + R.T @ np.array([60, -40, 90.0]))
    assert np.allclose(cal.axes, R)


def test_auto_pairs_rules(ulm_front):
    m = build_corner(ulm_front)
    env = load_envelope(None)
    pairs = {p.name: p for p in auto_pairs(m, build_scene(m, m.q0, env), env)}
    assert "lower_front~lower_rear" not in pairs          # shared LBJ
    assert "tie_rod~rod_end_TRO" not in pairs             # the rod end of the link itself
    # the pushrod end PO is on the upper wishbone (ULM019): checked against its legs with PO trimmed
    assert pairs["upper_rear~pushrod"].trim_b == (("PO", 30.0),)
    assert pairs["tie_rod~rim"].trim_a == () and pairs["tie_rod~rim"].trim_b == ()
    assert "rim~caliper" not in pairs
    env2 = envelope_from_dict({"schema": S, "ignore": [["tie_rod", "rim"]]})
    assert "tie_rod~rim" not in {p.name for p in auto_pairs(m, build_scene(m, m.q0, env2), env2)}
    with pytest.raises(EnvelopeError):
        bad = envelope_from_dict({"schema": S, "pairs": [["tie_rod", "nothing"]]})
        auto_pairs(m, build_scene(m, m.q0, bad), bad)


def test_envelope_file_errors(tmp_path):
    for doc in ({"schema": "x"}, {"schema": S, "links": {"spring": 3}}, {"schema": S, "links": {"wishbone": -1}},
                {"schema": S, "rim": {"barrel_radius": 170, "flange_radius": 160}},
                {"schema": S, "rim": {"diameter": 13}},
                {"schema": S, "rim": {"profile": [[0, 150], [-10, 150]]}},
                {"schema": S, "caliper": {"centre": [0, 0], "half_size": [1, 1, 1]}},
                {"schema": S, "caliper": {"centre": [0, 0, 0], "half_size": [1, 1, 1], "axes": [[1, 0, 0], [0, 1, 0],
                                                                                              [0, 0, -1]]}},
                {"schema": S, "chassis": [{"name": "a", "type": "sphere"}]}):
        with pytest.raises(EnvelopeError):
            envelope_from_dict(doc)
    p = tmp_path / "e.yaml"
    p.write_text("schema: suspkin.envelope/1\nrequired: {default: 3, rim: 8}\n", encoding="utf-8")
    env = load_envelope(p)
    assert env.required_for("tie_rod~rim", "tie_rod", "rim") == 8 and env.required_for("a~b", "a", "b") == 3


def test_gate_clean_geometry_reports_no_clash(ulm_front):
    """ULM019 front as built, assumed 13 in rim and link sizes, bump ±30 mm, rack ±15 mm: no clash."""
    res = clearance_sweep(build_corner(ulm_front), None, bump=(-30, 30, 10), steer=(-15, 15, 5))
    assert res.solved
    assert res.clashes == []
    assert min(r.min_mm for r in res.results) > 1.0


def test_gate_pushrod_through_upper_wishbone_analytic():
    """Seed: s06 illustrative corner (pushrod on the lower wishbone) with the rocker end PI moved 56 mm forward,
    so the pushrod passes close to the upper front leg. Analytic reference: the distance between the two lines,
    |(PO − UF)·n|, n = (PI − PO) × (UBJ − UF) normalised, valid when both closest points are interior. The clash
    exists only in rebound; the checker must find the same worst pose and the same value to 0.1 mm."""
    d = load_yaml(PUSHROD_YAML)
    d["corners"][0]["points"]["PI"][0] += 56.0
    m = build_corner(load_hardpoints_dict(d).corners["FL"])
    env = envelope_from_dict({"schema": S, "rim": None, "rod_ends": None, "pairs": [["upper_front", "pushrod"]]})
    bumps, racks = [-30.0, -20, -10, 0, 10, 20, 30], [-20.0, -10, 0, 10, 20]
    res = clearance_sweep(m, env, bump=(-30, 30, 10), steer=(-20, 20, 10))
    assert res.solved
    ana = np.full((len(racks), len(bumps)), np.nan)
    for (z, r), q in _grid_states(m, bumps, racks).items():
        X = m.system.state(q)
        PO, PI, UF, UBJ = (X.pt(k) for k in ("PO", "PI", "UF", "UBJ"))
        n = np.cross(PI - PO, UBJ - UF)
        n /= np.linalg.norm(n)
        ana[racks.index(r), bumps.index(z)] = abs(float((PO - UF) @ n)) - 9.5 - 8.0
    T = res.table["upper_front~pushrod"]
    assert np.max(np.abs(T - ana)) < 0.1
    assert np.max(np.abs(T - ana)) < 1e-9                       # in fact exact
    r = res.results[0]
    i, j = np.unravel_index(np.argmin(ana), ana.shape)
    assert r.clash and (r.bump_mm, r.rack_mm) == (bumps[j], racks[i])
    assert r.bump_mm == -30.0 and r.min_mm == pytest.approx(ana.min(), abs=0.1)
    assert np.all(T[:, bumps.index(0)] > 0)                    # clear at ride height: a rebound clash only
    # unseeded corner: no clash for this pair
    m0 = build_corner(load_hardpoints_dict(load_yaml(PUSHROD_YAML)).corners["FL"])
    assert clearance_sweep(m0, env, bump=(-30, 30, 10), steer=(-20, 20, 10)).clashes == []


def test_gate_tie_rod_in_a_cylinder_analytic(ulm_front):
    """Analytic case: a cylinder of radius R about the spin axis, long enough to cover the whole tie rod. The radial
    distance from an axis is convex along a segment, so the clearance is R − max(ρ_TRI, ρ_TRO) − r. R is seeded 3 mm
    inside the largest tie-rod radius on the grid, so the tie rod enters the cylinder at one pose only."""
    m = build_corner(ulm_front)
    bumps, racks = [-30.0, -15, 0, 15, 30], [-25.0, -15, -5, 0, 5, 15, 25]
    states = _grid_states(m, bumps, racks)
    rho = {}
    for k, q in states.items():
        X = m.system.state(q)
        C, Rf = upright_frame(X, m.spin_sign)
        a = Rf[1]
        rho[k] = max(np.linalg.norm((X.pt(p) - C) - ((X.pt(p) - C) @ a) * a) for p in ("TRI", "TRO"))
    Rc = max(rho.values()) + 8.0 - 3.0
    env = envelope_from_dict({"schema": S, "rod_ends": None, "rim": {"profile": [[-2000, Rc], [2000, Rc]]},
                              "pairs": [["tie_rod", "rim"]]})
    res = clearance_sweep(m, env, bump=(-30, 30, 15), steer=(-25, 25, 5))
    T = res.table["tie_rod~rim"]
    for (z, r), v in rho.items():
        assert T[res.racks.index(r), res.bumps.index(z)] == pytest.approx(Rc - v - 8.0, abs=1e-6)
    worst = max(rho, key=rho.get)
    out = res.results[0]
    assert out.clash and (out.bump_mm, out.rack_mm) == worst and out.min_mm == pytest.approx(-3.0, abs=0.1)
    assert sum(1 for v in rho.values() if Rc - v - 8.0 < 0) >= 1


def _local_patch_brute(rev: Revolved, cap: Capsule, near: np.ndarray, half: float = 6.0, h: float = 0.05):
    """Brute force near a reported closest point: the rim surface (inner profile and the two end faces) sampled at
    ``h`` mm within ``half`` mm of ``near``, and the capsule core at 0.02 mm; nearest pair minus the radius."""
    from scipy.spatial import cKDTree

    a = rev.axis
    v = near - rev.origin
    t0 = float(v @ a)
    w = v - t0 * a
    e1 = w / np.linalg.norm(w)
    e2 = np.cross(a, e1)
    prof = rev.profile
    rho0 = float(np.linalg.norm(w))
    ts = np.arange(t0 - half, t0 + half + h, h)
    ths = np.arange(-half, half + h, h) / rho0
    pts = []
    tin = ts[(ts >= prof[0, 0]) & (ts <= prof[-1, 0])]
    rr = np.interp(tin, prof[:, 0], prof[:, 1])
    for th in ths:
        er = math.cos(th) * e1 + math.sin(th) * e2
        pts.append(rev.origin + tin[:, None] * a + rr[:, None] * er)
        for te, re in ((prof[0, 0], prof[0, 1]), (prof[-1, 0], prof[-1, 1])):
            rs = np.arange(max(re, rho0 - half), rho0 + half + h, h)
            pts.append(rev.origin + te * a + rs[:, None] * er)
    P = np.vstack(pts)
    L = np.linalg.norm(cap.b - cap.a)
    s = np.linspace(0, 1, int(L / 0.02) + 1)[:, None]
    Q = cap.a + s * (cap.b - cap.a)
    tree = cKDTree(P)
    return float(tree.query(Q, k=1)[0].min()) - cap.radius


def test_gate_tie_rod_moved_into_the_rim(ulm_front):
    """Seed: F11 (TRO) moved 60 mm down (towards the rim barrel). The assumed 13 in rim must report a tie-rod clash;
    the worst pose is the grid argmin of an independent dense evaluation (2-D meridian distance at 20 001 points of
    the segment), and the worst value matches a 3-D brute-force sampling of the rim surface to 0.1 mm. With F11 as
    built the same pair is clear."""
    m = build_corner(with_coordinates(ulm_front, {("TRO", 2): -60.0}))
    env = envelope_from_dict({"schema": S, "rod_ends": None, "pairs": [["tie_rod", "rim"]]})
    res = clearance_sweep(m, env, bump=(-30, 30, 15), steer=(-25, 25, 5))
    out = res.results[0]
    assert out.clash
    dense = {}
    for (z, r), q in _grid_states(m, res.bumps, res.racks).items():
        items = {it.name: it for it in build_scene(m, q, env)}
        cap, rev = items["tie_rod"].primitive, items["rim"].primitive
        s = np.linspace(0, 1, 20001)[:, None]
        V = cap.a + s * (cap.b - cap.a) - rev.origin
        t = V @ rev.axis
        rho = np.linalg.norm(V - t[:, None] * rev.axis, axis=1)
        dense[(z, r)] = float(polygon_sdf_many(rev.polygon(), np.column_stack([t, rho]))[0].min()) - cap.radius
        assert res.table["tie_rod~rim"][res.racks.index(r), res.bumps.index(z)] == pytest.approx(dense[(z, r)],
                                                                                                  abs=1e-4)
    assert (out.bump_mm, out.rack_mm) == min(dense, key=dense.get)
    # 3-D brute force at the worst pose (signed value only defined when separated: check a clear neighbour too)
    q = _grid_states(m, [out.bump_mm], [out.rack_mm])[(out.bump_mm, out.rack_mm)]
    items = {it.name: it for it in build_scene(m, q, env)}
    d = capsule_revolved(items["tie_rod"].primitive, items["rim"].primitive)
    assert d.value == pytest.approx(out.min_mm, abs=1e-9)
    # the same pose with a slightly larger rim (clear by construction): brute force within 0.1 mm
    big = Revolved(items["rim"].primitive.origin, items["rim"].primitive.axis,
                   items["rim"].primitive.profile + np.array([0.0, 20.0]))
    dc = capsule_revolved(items["tie_rod"].primitive, big)
    assert dc.value > 0
    assert _local_patch_brute(big, items["tie_rod"].primitive, dc.point_b) == pytest.approx(dc.value, abs=0.1)
    # unseeded: clear
    clean = clearance_sweep(build_corner(ulm_front), env, bump=(-30, 30, 15), steer=(-25, 25, 5))
    assert clean.clashes == [] and clean.results[0].min_mm > 20


def test_pair_distances_and_reports(ulm_front, tmp_path):
    m = build_corner(ulm_front)
    env = load_envelope(None)
    dd = pair_distances(m, m.q0, env)
    assert all(math.isfinite(v[0]) for v in dd.values())
    res = clearance_sweep(m, env, bump=(-10, 10, 10), steer=(-10, 10, 10))
    md = res.to_markdown("t")
    assert "Assumptions" in md and "13 in FS rim" in md and "tie_rod~rim" in md
    res.to_csv(tmp_path / "c.csv")
    txt = (tmp_path / "c.csv").read_text(encoding="utf-8")
    assert "# assumption:" in txt and "min_clearance_mm,limiting_pair" in txt
    assert len([ln for ln in txt.splitlines() if not ln.startswith("#")]) == 1 + 9


def test_failed_grid_points_are_statuses_not_stale(ulm_front):
    """ULM019 toggles at rack −27.9 mm: the −30 mm row has a failure status and NaN clearances."""
    res = clearance_sweep(build_corner(ulm_front), None, bump=(0, 0, 1), steer=(-30, 0, 30))
    i = res.racks.index(-30.0)
    assert not res.status[i][0].ok
    assert all(math.isnan(res.table[p.name][i, 0]) for p in res.pairs)
    assert not res.solved


def test_design_min_clearance_constraint(tmp_path):
    """``min_clearance`` in a design problem: the rod end of F11 must clear the assumed rim by 3 mm more than now,
    with bump steer held; the run converges with the constraint active and its design Jacobian row matches a
    central difference of full re-solves."""
    import os

    from suspkin.design import load_problem, run_design
    from suspkin.design.evaluate import DesignEvaluator

    root = os.path.join(os.path.dirname(__file__), "..", "..")
    m = build_corner(load_hardpoints(os.path.join(root, ULM_F)).corners["FL"])
    env = envelope_from_dict({"schema": "suspkin.envelope/1", "rim": {"preset": "fs_13in"}})   # the assumed rim (D53)
    c0 = pair_distances(m, m.q0, env)["rod_end_TRO~rim"][0]
    prob = {"schema": "suspkin.design/1", "hardpoints": os.path.abspath(os.path.join(root, ULM_F)), "corner": "FL",
            "variables": {"F11": {"x": [-10, 10], "y": [-10, 10], "z": [-10, 10]}, "F10": {"z": [-10, 10]}},
            "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20, 0, 20]}, "values": "hold",
                         "tolerance": 0.01}],
            "constraints": [{"type": "min_clearance", "pair": "rod_end_TRO~rim", "min": round(c0 + 3.0, 3),
                             "envelope": "env.yaml"}],
            "options": {"regularisation": 0.01}}
    (tmp_path / "env.yaml").write_text("schema: suspkin.envelope/1\nrim: {preset: fs_13in}   # assumed generic rim\n", encoding="utf-8")
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump(prob), encoding="utf-8")
    P = load_problem(p)
    assert len(P.output_constraints) == 1 and P.output_constraints[0].lo == pytest.approx(c0 + 3.0, abs=1e-3)
    ev = DesignEvaluator(P, 0.0)
    z = np.array([0.1, -0.2, 0.15, 0.05])
    J = ev.ineq_jac(z)[0]
    h = 1e-3
    fd = [(ev.ineq(z + h * np.eye(4)[k])[0] - ev.ineq(z - h * np.eye(4)[k])[0]) / (2 * h) for k in range(4)]
    assert np.allclose(J, fd, rtol=1e-5, atol=1e-6 * max(1.0, float(np.max(np.abs(fd)))))
    res = run_design(P)
    assert res.status.ok, res.message
    hp = with_coordinates(m.hardpoints, {v.coord: x - v.base for v, x in zip(P.variables, res.x)})
    m2 = build_corner(hp)
    assert pair_distances(m2, m2.q0, env)["rod_end_TRO~rim"][0] >= c0 + 3.0 - 1e-3
    bad = dict(prob, constraints=[{"type": "min_clearance", "pair": "tie_rod~moon"}])
    p.write_text(yaml.safe_dump(bad), encoding="utf-8")
    from suspkin.design import DesignInputError

    with pytest.raises(DesignInputError):
        load_problem(p)


def test_copy_does_not_mutate(ulm_front):
    hp = copy.deepcopy(ulm_front)
    clearance_sweep(build_corner(hp), None, bump=(0, 0, 1), steer=(0, 0, 1))
    assert np.allclose(hp.points["TRO"], ulm_front.points["TRO"])


def test_cli_clearance(tmp_path):
    import os

    from suspkin.__main__ import main

    root = os.path.join(os.path.dirname(__file__), "..", "..")
    f = os.path.join(root, ULM_F)
    env = tmp_path / "env.yaml"
    env.write_text("schema: suspkin.envelope/1\nrequired: {default: 0}\nsweep: {bump: [-20, 20, 10], rack: [-10, 10, 10]}\n", encoding="utf-8")
    code = main(["clearance", f, "--env", str(env), "--out", str(tmp_path / "m.csv"), "--report", str(tmp_path / "r.md"),
                 "--plot", str(tmp_path / "m.png")])
    assert code == 0 and (tmp_path / "m.csv").exists() and "Clearance check" in (tmp_path / "r.md").read_text(encoding="utf-8")
    env.write_text("schema: suspkin.envelope/1\nrequired: {default: 500}\nsweep: {bump: [0, 0, 1], rack: [0, 0, 1]}\n", encoding="utf-8")
    assert main(["clearance", f, "--env", str(env)]) == 2
    env.write_text("schema: wrong\n", encoding="utf-8")
    assert main(["clearance", f, "--env", str(env)]) == 1
