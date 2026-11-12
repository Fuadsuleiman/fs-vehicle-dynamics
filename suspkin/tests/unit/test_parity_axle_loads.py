"""Axle-level loads and stiffness models (docs/build_notes_parity.md §1, §8): solid axles (four-link, Panhard,
Watt's, leaf-equivalent) and the twist beam, both wheels loaded together.

References: an independent rigid-axle free body (6 × 6: locator and spring axial forces from the solved point
positions, no multipliers); virtual work along the heave and roll columns (s09); the propshaft reaction by virtual
work in roll; the twist-beam torsion moment and roll stiffness by virtual work and central differences (s05 ARB form);
the leaf rate against a numerical Castigliano integration of the graduated (triangular-plate) and full-length
(prismatic) cantilevers; the s05 spring-track rule for a leaf axle; axle load cases and the FEA CSV; named errors for
a degenerate axle (review general #14).
"""
from __future__ import annotations

import copy
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.forces.axle_loads import (axle_from_axle_file, axle_loads, axle_roll_stiffness, beam_twist,
                                       run_axle_case)
from suspkin.forces.structure import PatchLoad
from suspkin.topology.axle import AxleError, axle_from_dict, build_axle, solve_axle
from suspkin.topology.forces import point_map
from suspkin.topology.stiffness import leaf_rate, twist_beam_torsion

EX = os.path.join(ROOT, "data", "examples")
AXLES = ("solid_axle_dixon_four_link.yaml", "solid_axle_dixon_panhard.yaml", "solid_axle_watts.yaml",
         "solid_axle_hotchkiss_leaf.yaml", "twist_beam.yaml")


def _doc(name):
    with open(os.path.join(EX, name), encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _model(name, edit=None):
    d = _doc(name)
    if edit:
        edit(d)
    return build_axle(axle_from_dict(d, name))


def _loads(fxl=-800.0, fxr=-600.0):
    return {"left": PatchLoad((fxl, 1400.0, 3600.0), (0.0, 0.0, -2e4), fx_brake=fxl, body_force=(0.0, 0.0, -300.0)),
            "right": PatchLoad((fxr, 900.0, 2400.0), (0.0, 0.0, -1e4), fx_brake=fxr, body_force=(0.0, 0.0, -300.0))}


def _patch_velocity(m, pose, col, side):
    from suspkin.forces.axle_loads import _wheel
    X = m.system.state(pose.q)
    C, _, P = _wheel(m, X, side[0].upper())
    body = m.bodies.get("axle", m.bodies.get(side))
    carrier = [k for k in body if k in m.system.points]
    return (point_map(m.system, pose.q, P, carrier) @ pose.qd[col],
            point_map(m.system, pose.q, C, carrier) @ pose.qd[col])


@pytest.mark.parametrize("name", AXLES)
def test_spring_forces_by_virtual_work_in_heave_and_roll(name):
    """Σ F_s (−∂ℓ_s/∂v) = Σ_wheels (F·v_P + F_body·v_C) for v = heave and roll (moments by the patch rotation):
    two equations that fix both spring forces, from the velocity solve only; 1e-9 relative."""
    m = _model(name)
    pose = solve_axle(m, heave_mm=12.0, roll_deg=1.5)
    ld = {"left": PatchLoad((0.0, 1400.0, 3600.0), body_force=(0.0, 0.0, -300.0)),
          "right": PatchLoad((0.0, 900.0, 2400.0), body_force=(0.0, 0.0, -300.0))}
    r = axle_loads(m, pose.q, ld)
    assert r.ok, r.message
    for col in ("heave", "roll"):
        work = 0.0
        for side in ("left", "right"):
            vP, vC = _patch_velocity(m, pose, col, side)
            work += np.asarray(ld[side].force) @ vP + np.asarray(ld[side].body_force) @ vC
        spring = sum(-mf.axial_N * -float(pose.qd[col][m.system.index(m.springs[mf.name.split("_", 1)[1]])])
                     for mf in r.members if mf.body == "spring")
        assert spring == pytest.approx(work, rel=1e-9, abs=1e-6)


@pytest.mark.parametrize("name", ("solid_axle_dixon_four_link.yaml", "solid_axle_dixon_panhard.yaml"))
def test_solid_axle_loads_match_an_independent_free_body(name):
    """The axle as one rigid body: four locator forces along their links and two spring forces along the springs
    balance both wheels' tyre wrenches (6 × 6 solve from the solved point positions)."""
    from suspkin.forces.axle_loads import _wheel
    m = _model(name)
    pose = solve_axle(m, heave_mm=-10.0, roll_deg=-2.0)
    X = m.system.state(pose.q)
    P = m.system.all_points(pose.q)
    ld = _loads()
    r = axle_loads(m, pose.q, ld)
    assert r.ok
    elems = [mf for mf in r.members]
    cols = []
    for mf in elems:                                  # unit tension: pulls the axle end towards the chassis end
        ax_end, ch_end = (mf.j, mf.i) if mf.i in m.system.fixed else (mf.i, mf.j)
        u = (P[ch_end] - P[ax_end]) / np.linalg.norm(P[ch_end] - P[ax_end])
        cols.append(np.concatenate([u, np.cross(P[ax_end], u)]))
    b = np.zeros(6)
    for side, sd in (("left", "L"), ("right", "R")):
        C, a, Pp = _wheel(m, X, sd)
        F, Mz = np.asarray(ld[side].force), np.asarray(ld[side].moment)
        Fb = np.asarray(ld[side].body_force)
        b -= np.concatenate([F + Fb, np.cross(Pp, F) + Mz + np.cross(C, Fb)])
    N = np.linalg.solve(np.column_stack(cols), b)
    for mf, n in zip(elems, N):
        assert mf.axial_N == pytest.approx(n, rel=1e-8, abs=1e-6), mf.name


@pytest.mark.parametrize("name", AXLES)
def test_axle_equilibrium_on_random_loads(name):
    rng = np.random.default_rng(3)
    m = _model(name)
    for _ in range(3):
        pose = solve_axle(m, heave_mm=float(rng.uniform(-20, 20)), roll_deg=float(rng.uniform(-3, 3)))
        ld = {s: PatchLoad(tuple(rng.uniform(-3000, 3000, 3)), tuple(rng.uniform(-1e5, 1e5, 3)),
                           fx_drive=float(rng.uniform(-500, 500))) for s in ("left", "right")}
        r = axle_loads(m, pose.q, ld, final_drive_ratio=3.9)
        assert r.ok, r.message
        assert max(max(v) for v in r.equilibrium.values()) < 1e-10


def test_live_axle_propshaft_reaction_by_virtual_work_in_roll():
    """With final_drive_ratio i the housing takes m_x = −σ T/i (T the wheels' drive torque): the change of the spring
    forces against the same load without it satisfies Σ ΔF_s (−∂ℓ_s/∂roll) = m_x ω_x(roll)."""
    from suspkin.outputs.rigid import upright_twist
    m = _model("solid_axle_dixon_panhard.yaml")
    pose = solve_axle(m)
    ld = {s: PatchLoad((1200.0, 0.0, 3000.0), fx_drive=1200.0) for s in ("left", "right")}
    a = axle_loads(m, pose.q, ld)
    b = axle_loads(m, pose.q, ld, final_drive_ratio=4.0)
    mx = b.applied["propshaft_reaction_Nmm"]
    assert mx != 0.0
    w = upright_twist(m.system.state(pose.q), m.system.velocity_state(pose.qd["roll"]), None, m.bodies["axle"]).omega
    dF = {mf.name: mb.axial_N - mf.axial_N for mf, mb in zip(a.members, b.members) if mf.body == "spring"}
    lhs = sum(-v * -float(pose.qd["roll"][m.system.index(m.springs[k.split("_", 1)[1]])]) for k, v in dF.items())
    assert lhs == pytest.approx(mx * float(w[0]), rel=1e-8)


def _with_beam(d):
    d["topology"]["beam"] = {"section": "open", "segments": [[90.0, 5.0], [90.0, 5.0], [60.0, 5.0]], "G_MPa": 79300.0,
                             "length_mm": 900.0}


def test_twist_beam_torsion_model_and_roll_stiffness():
    """K_t = G Σ b t³/3 / L (Saint-Venant, open section); dθ/dheave = 0; dθ/dφ from the velocity solve = a central
    difference of the solved twist; K_φ,beam = K_t (dθ/dφ)²."""
    m = _model("twist_beam.yaml", _with_beam)
    Kt = m.notes["beam_torsion"].value
    assert Kt == pytest.approx(79300.0 * (90 * 125 / 3 * 2 + 60 * 125 / 3) / 900.0, rel=1e-12)
    pose = solve_axle(m)
    _, rh = beam_twist(m, pose.q, pose.qd["heave"])
    _, rr = beam_twist(m, pose.q, pose.qd["roll"])
    assert abs(rh) < 1e-12
    h = 0.01
    tp, _ = beam_twist(m, solve_axle(m, roll_deg=h).q)
    tm, _ = beam_twist(m, solve_axle(m, roll_deg=-h).q)
    dth_dphi = (tp - tm) / (2 * np.radians(h))
    assert rr * (-m.track_wc) == pytest.approx(dth_dphi, rel=1e-6)
    ks = axle_roll_stiffness(m, pose, {n: 30.0 for n in m.springs})
    assert ks["k_phi_beam_Nmm_per_rad"] == pytest.approx(Kt * dth_dphi ** 2, rel=1e-6)


def test_twist_beam_torque_is_carried_by_the_locked_springs_by_virtual_work():
    """At a rolled pose with no tyre load the beam torque K_t θ is held by the springs alone:
    Σ F_s (−∂ℓ_s/∂v) = −K_t θ ∂θ/∂v for v = heave and roll (virtual work of the beam's potential ½ K_t θ²)."""
    m = _model("twist_beam.yaml", _with_beam)
    pose = solve_axle(m, roll_deg=3.0)
    r = axle_loads(m, pose.q, {})
    assert r.ok
    th, rr = beam_twist(m, pose.q, pose.qd["roll"])
    _, rh = beam_twist(m, pose.q, pose.qd["heave"])    # not zero once rolled (only at design)
    Kt = m.notes["beam_torsion"].value
    for col, rhs in (("heave", -Kt * th * rh), ("roll", -Kt * th * rr)):
        lhs = sum(-mf.axial_N * -float(pose.qd[col][m.system.index(m.springs[mf.name.split("_", 1)[1]])])
                  for mf in r.members if mf.body == "spring")
        assert lhs == pytest.approx(rhs, rel=1e-8, abs=1e-6)


def test_leaf_rate_against_castigliano_integration():
    """k = 4 E b t³ (3 n_f + 2 n_g)/(3 L³) against δ = ∫ M m /(E I) dx of each half (a cantilever of length L/2
    carrying half the seat load): graduated leaves with I(x) = n_g b t³ x/(12 l), full leaves with I = n_f b t³/12."""
    from scipy.integrate import quad
    E, L, b, t, nf, ng = 206000.0, 1200.0, 60.0, 7.0, 2.0, 3.0
    k = leaf_rate({"span_mm": L, "width_mm": b, "thickness_mm": t, "extra_full_leaves": nf,
                   "graduated_leaves_incl_master": ng}).value
    l, P = L / 2, 1.0                                # unit load at each eye: seat load 2
    I_g = lambda x: ng * b * t ** 3 / 12 * x / l     # noqa: E731
    I_f = nf * b * t ** 3 / 12
    d_g, _ = quad(lambda x: (P * x) * x / (E * I_g(x)), 0, l)
    d_f = P * l ** 3 / (3 * E * I_f)
    k_half = 1 / d_g + 1 / d_f                       # the two leaf sets in parallel: eye load per eye deflection
    assert k == pytest.approx(2 * k_half, rel=1e-9)  # seat load W, eye loads W/2: k = W / δ = 2 k_half


def test_leaf_axle_roll_stiffness_follows_the_spring_track_rule():
    """A leaf rate makes the leaf the spring at its seat: K_φ = Σ k (∂x/∂φ)² ≈ ½ k s² with s the seat spacing (s05
    "spring track"); the heave rate is 2k."""
    def edit(d):
        for lc in d["topology"]["locators"]:
            lc["rate"] = {"k_N_per_mm": 25.0}
        d["topology"]["springs"] = []
    m = _model("solid_axle_hotchkiss_leaf.yaml", edit)
    assert set(m.springs) == {"leaf_left", "leaf_right"}
    pose = solve_axle(m)
    ks = axle_roll_stiffness(m, pose, {n: 25.0 for n in m.springs})
    P = m.system.all_points(pose.q)
    s = float(P["LS_L"][1] - P["LS_R"][1])
    assert ks["k_phi_springs_Nmm_per_rad"] == pytest.approx(0.5 * 25.0 * s * s, rel=2e-3)
    assert ks["heave_rate_N_per_mm"] == pytest.approx(50.0, rel=1e-6)


def test_axle_load_cases_and_csv(tmp_path):
    from suspkin.forces.cases import cases_from_dict, loads_csv, run_cases, vehicle_from
    d = _doc("solid_axle_dixon_panhard.yaml")
    d["vehicle"] = {"spring_rate_N_per_mm": 40.0, "drive": {"type": "live_axle", "final_drive_ratio": 3.7}}
    p = tmp_path / "axle.yaml"
    p.write_text(yaml.safe_dump(d), encoding="utf-8")
    a = axle_from_axle_file(str(p))
    assert a.name == "rear" and a.corners == {"RL": "left", "RR": "right"}
    assert a.roll_stiffness_Nmm_per_rad > 0 and np.isfinite(a.krc_height_mm)
    cf = cases_from_dict({"schema": "suspkin.loadcases/1", "vehicle": {
        "mass_kg": 1400.0, "cg_height_mm": 550.0, "front_weight_fraction": 0.55, "mu": 1.0, "wheelbase_mm": 2600,
        "track_front_mm": 1500, "roll_stiffness_front": 4e7, "rc_height_front_mm": 80, "unsprung_mass_front_kg": 40,
        "unsprung_mass_rear_kg": 60, "unsprung_cg_front_mm": 300},
        "cases": [{"name": "corner", "ay_g": 0.8}, {"name": "bump", "vertical_g": 2.5, "pose": "deflected"},
                  {"name": "pothole", "corners": ["RL"], "factors": {"fz": 3.0}}]})
    v = vehicle_from(cf.vehicle, {"rear": a})
    run = run_cases({"rear": a}, v, cf.cases, {"bump_mm": [-20.0, 20.0]})
    assert not run.failed and {r.case for r in run.results} == {"corner", "bump", "pothole"}
    bump = next(r for r in run.results if r.case == "bump" and r.pose_source == "deflected")
    # deflected (review parity F11: this was a comment only): each spring force = static + k (ℓ0 − ℓ) at the solved
    # pose, the static forces from the design pose under the static loads, ℓ from the pose itself
    from suspkin.forces.axle_loads import axle_deflected_pose
    from suspkin.forces.cases import tyre_loads
    tl = tyre_loads(v, next(c for c in cf.cases if c.name == "bump"), {"RL": ("rear", "left"), "RR": ("rear", "right")})
    ld = {"left": tl["RL"].load, "right": tl["RR"].load}
    st = {"left": tl["RL"].static_load, "right": tl["RR"].static_load}
    pose, _, status = axle_deflected_pose(a, ld, st, a.drive)
    assert status.value == "OK"
    m = a.model
    r0 = axle_loads(m, solve_axle(m).q, st)
    r1 = axle_loads(m, pose.q, ld)
    for n, sc in m.springs.items():
        F0 = r0.extras[f"spring_force_compression_spring_{n}_N"]
        ell0, ell = float(m.q0[m.system.index(sc)]), float(pose.q[m.system.index(sc)])
        assert r1.extras[f"spring_force_compression_spring_{n}_N"] == pytest.approx(F0 + 40.0 * (ell0 - ell), rel=1e-6)
    assert pose.travel["heave"] == pytest.approx(bump.bump_mm, abs=1e-9)
    csv = loads_csv(run)
    assert "RL+RR" in csv and "panhard" in csv
    assert bump.bump_mm > 0.0


def test_degenerate_axle_geometry_is_a_named_input_error():
    """Review general #14: a twist beam whose shear centre lies on the line bush → wheel centre is reported as an
    AxleError naming the points, not LinAlgError."""
    d = _doc("twist_beam.yaml")
    P = d["points"]
    bl, wc = np.asarray(P["B_L"], float), np.asarray(P["WC_L"], float)
    d2 = copy.deepcopy(d)
    d2["points"]["S"] = [float(x) for x in (bl + 0.5 * (wc - bl))]
    d2["symmetric"] = True
    with pytest.raises(AxleError) as ei:
        build_axle(axle_from_dict(d2, "bad.yaml"))
    msg = str(ei.value)
    assert "LinAlgError" not in msg.split("(")[0] and ("collinear" in msg or "apart" in msg)
    assert "S" in msg
