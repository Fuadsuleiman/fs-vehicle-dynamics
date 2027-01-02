"""Solid axles and twist beams as a vehicle end; mixed cars (docs/build_notes_parity.md §6).

References (closed form, rigid tyres on flat ground): body heave h → the axle heaves by −h relative to the body with
both contact points on the ground; body roll φ → a rigid axle stays flat on the ground, so its roll relative to the
body is −φ; nose-down pitch θ about a reference L/2 ahead of a rear axle raises the body there by (L/2) sin θ, so
the axle moves as for a body heave of +(L/2) sin θ; zero motion is the design. A mixed car
(MacPherson front, twist-beam rear; double wishbone front, four-link rear): roll split K_f/(K_f + K_r) and the s05
gradient W_s h₂ /(K − W_s h₂) recomputed by hand from the two axles' values; left/right mirror of the axle end.
"""
from __future__ import annotations

import math
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.forces.axle_loads import axle_from_axle_file
from suspkin.topology.axle import build_axle, load_axle, solve_axle
from suspkin.vehicle.axle_end import axle_end_pose, mixed_roll_split

EX = os.path.join(ROOT, "data", "examples")


@pytest.fixture(scope="module", params=["solid_axle_dixon_panhard.yaml", "solid_axle_dixon_four_link.yaml",
                                        "twist_beam.yaml"])
def axle(request):
    return build_axle(load_axle(os.path.join(EX, request.param)))


def test_zero_motion_is_the_design(axle):
    e = axle_end_pose(axle)
    assert e.ok and np.allclose(e.pose.q, axle.q0, atol=1e-9)


def test_body_heave_and_roll_closed_forms(axle):
    e = axle_end_pose(axle, heave_mm=15.0)
    assert e.ok and e.outputs["heave_mm"] == pytest.approx(-15.0, abs=1e-6)
    if "axle" in axle.bodies:
        r = axle_end_pose(axle, roll_deg=2.0)
        assert r.ok
        # flat on the ground (Dixon's Rz Rx Ry roll; the small axle steer and pitch of the locators take 1e-4 deg)
        assert r.outputs["axle_roll_deg"] == pytest.approx(-2.0, abs=5e-4)
        assert r.outputs["roll_deg"] == pytest.approx(2.0, abs=5e-4)
        X = axle.system.state(r.pose.q)
        n, d = r.ground
        from suspkin.forces.axle_loads import _wheel
        for s in ("L", "R"):
            P = _wheel(axle, X, s)[2]
            assert float(n @ P) - d == pytest.approx(0.0, abs=1e-4)              # both wheels on the ground (Newton tol)


def test_pitch_about_a_reference_ahead_of_the_axle(axle):
    L2 = 800.0
    th = 1.5
    e = axle_end_pose(axle, pitch_deg=th, ref=(L2, 0.0, 0.0))
    h = axle_end_pose(axle, heave_mm=L2 * math.sin(math.radians(th)))   # nose down: the body rises behind ref
    assert e.ok and h.ok
    assert e.outputs["heave_mm"] == pytest.approx(h.outputs["heave_mm"], abs=0.5)  # + the small pitch of the axle


def test_axle_end_mirror_symmetry():
    a = build_axle(load_axle(os.path.join(EX, "solid_axle_dixon_four_link.yaml")))
    p, m = axle_end_pose(a, roll_deg=2.0), axle_end_pose(a, roll_deg=-2.0)
    assert p.outputs["camber_deg_L"] == pytest.approx(m.outputs["camber_deg_R"], abs=1e-7)
    assert p.outputs["roll_centre_z_mm"] == pytest.approx(m.outputs["roll_centre_z_mm"], abs=1e-6)


@pytest.mark.parametrize("front,rear", [("macpherson_blundell_2_3_2.yaml", "twist_beam.yaml"),
                                        ("double_wishbone_pullrod.yaml", "solid_axle_dixon_four_link.yaml")])
def test_mixed_car_roll_split_and_gradient(front, rear, tmp_path):
    from suspkin.forces.cases import axle_from_file, vehicle_from
    from suspkin.model import load_hardpoints_dict
    fd = yaml.safe_load(open(os.path.join(EX, front), encoding="utf-8"))
    fd.setdefault("vehicle", {})["spring_rate_N_per_mm"] = 30.0
    F = axle_from_file(load_hardpoints_dict(fd))
    rd = yaml.safe_load(open(os.path.join(EX, rear), encoding="utf-8"))
    rd["vehicle"] = {"spring_rate_N_per_mm": 35.0}
    if "twist_beam" in rear:
        rd["topology"]["beam"] = {"k_Nmm_per_rad": 2.0e7}
    p = tmp_path / "rear.yaml"
    p.write_text(yaml.safe_dump(rd), encoding="utf-8")
    R = axle_from_axle_file(str(p))
    v = vehicle_from({"mass_kg": 1200.0, "cg_height_mm": 520.0, "front_weight_fraction": 0.6, "wheelbase_mm": 2600.0,
                      "unsprung_mass_front_kg": 40.0, "unsprung_mass_rear_kg": 45.0, "category": "road"},
                     {"front": F, "rear": R})
    out = mixed_roll_split(F, R, v)
    Kf, Kr = F.roll_stiffness_Nmm_per_rad, R.roll_stiffness_Nmm_per_rad
    # review parity F11: the rear roll stiffness independently, as the curvature of the elastic energy
    # U = Σ ½ k (ℓ − ℓ0)² (+ ½ K_t θ² of the beam) over solved poses rolled ±h (no velocity columns)
    from suspkin.forces.axle_loads import beam_twist
    m = R.model

    def U(phi_deg):
        q = solve_axle(m, roll_deg=phi_deg).q
        e = sum(0.5 * 35.0 * (float(q[m.system.index(sc)]) - float(m.q0[m.system.index(sc)])) ** 2
                for sc in m.springs.values())
        if "beam_torsion" in m.notes:
            e += 0.5 * m.notes["beam_torsion"].value * beam_twist(m, q)[0] ** 2
        return e
    h = 0.05
    k_energy = (U(h) - 2 * U(0.0) + U(-h)) / math.radians(h) ** 2
    assert Kr == pytest.approx(k_energy, rel=1e-4)
    if "twist_beam" in rear:
        # the beam carries part of it: the beam-only curvature K_t (dθ/dφ)² is a real share of K_r
        kb = m.notes["beam_torsion"].value * ((beam_twist(m, solve_axle(m, roll_deg=h).q)[0]
                                                - beam_twist(m, solve_axle(m, roll_deg=-h).q)[0])
                                               / (2 * math.radians(h))) ** 2
        assert 0.05 * Kr < kb < Kr and np.isfinite(R.krc_height_mm)
    assert out["front_share_pct"] == pytest.approx(100 * Kf / (Kf + Kr), rel=1e-12)
    Ws = v.sprung_mass_kg * 9.81
    h2 = v.sprung_cg_height_mm - F.krc_height_mm - (1 - v.sprung_front_fraction) * (R.krc_height_mm - F.krc_height_mm)
    # the gradient as the fixed point of the roll-moment balance K φ = W_s h₂ (A_y + φ) at A_y = 1 g (s05), iterated
    phi = 0.0
    for _ in range(200):
        phi = Ws * h2 * (1.0 + phi) / (Kf + Kr)
    assert out["roll_gradient_suspension_deg_per_g"] == pytest.approx(math.degrees(phi), rel=1e-10)
    # overturning check (s05): ΔF_f T_f + ΔF_r T_r = W_s h a_y + unsprung (lateral 1 g)
    lhs = out["load_transfer_front_N_per_g"] * v.track_front_mm + out["load_transfer_rear_N_per_g"] * v.track_rear_mm
    rhs = Ws * v.sprung_cg_height_mm + 2 * 9.81 * (v.unsprung_mass_front_kg * v.unsprung_cg_front_mm +
                                                   v.unsprung_mass_rear_kg * v.unsprung_cg_rear_mm)
    assert lhs == pytest.approx(rhs + Ws * h2 * math.radians(out["roll_gradient_suspension_deg_per_g"]), rel=1e-9)
