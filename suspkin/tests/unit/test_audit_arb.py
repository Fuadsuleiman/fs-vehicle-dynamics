"""Audit (docs/review_audit_mutation.md): the anti-roll bar by closed forms and statics, on the generic FS car's
example bar (made-up geometry) and the pushrod reference corner.

* blade: rotational rate seen at the bar = k_tip a² = 3EI/a (cantilever of length a), torsion G J/L, springs in
  series, the tube diameter for a stiffness (round trip with ID/OD ≠ 0);
* the drop link: its length, the lever equilibrium N ê·(ρ × û) = ∓K θ_tw on both sides, the point load put on the
  rocker and the bearing reaction (equal and opposite);
* sizing with blades: the sized bar gives the wheel-roll target back through the closed-form summary;
* the spec's dictionary form round-trips, blade included.
"""
import math
import os

import numpy as np
import pytest

from suspkin.arb import arb_summary, lever_state, size_bar_for_target, torsion_rate
from suspkin.arb.kinematics import drop_link_forces
from suspkin.arb.loads import drop_link_point_load
from suspkin.arb.model import (NMDEG_TO_NMMRAD, Blade, BarStiffness, arb_from_dict, load_arb, series,
                               solid_diameter_for)
from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CAR = os.path.join(ROOT, "data", "examples", "generic_fs_car")


@pytest.fixture(scope="module")
def bar_and_corner():
    spec = load_arb(os.path.join(CAR, "dynamics", "arb_front.yaml"))
    spec = spec.with_stiffness(BarStiffness(15.0 * NMDEG_TO_NMMRAD, "test"))
    hf = load_hardpoints(os.path.join(CAR, "front.yaml"))
    return spec, build_corner([c for c in hf.corners.values() if c.side == "left"][0])


def test_blade_and_bar_rates_closed_form():
    E = 210_000.0
    b, t, a = 25.0, 4.0, 90.0
    I_flat, I_edge = b * t ** 3 / 12.0, t * b ** 3 / 12.0
    flat, edge = Blade(b, t, a, 0.0, E), Blade(b, t, a, 90.0, E)
    assert flat.tip_rate_N_per_mm() == pytest.approx(3 * E * I_flat / a ** 3, rel=1e-14)
    assert flat.rotational_rate_Nmm_per_rad() == pytest.approx(3 * E * I_flat / a, rel=1e-14)   # k_tip a²
    assert edge.rotational_rate_Nmm_per_rad() == pytest.approx(3 * E * I_edge / a, rel=1e-12)
    G = 79_300.0
    assert torsion_rate(20.0, 12.0, 400.0, G) == pytest.approx(G * math.pi * (20 ** 4 - 12 ** 4) / 32 / 400, rel=1e-14)
    assert series(100.0, 100.0) == pytest.approx(50.0) and series(3.0, 6.0) == pytest.approx(2.0)
    assert series(40.0, math.inf) == 40.0 and series(math.inf) == math.inf and series(0.5, 0.5) == 0.25
    for ratio in (0.0, 0.6):
        k = 2.5e6
        od = solid_diameter_for(k, 450.0, G, ratio)
        assert torsion_rate(od, ratio * od, 450.0, G) == pytest.approx(k, rel=1e-12)
    assert torsion_rate(solid_diameter_for(2.5e6, 450.0), 0.0, 450.0) == pytest.approx(2.5e6, rel=1e-12)   # solid, steel


def test_drop_link_geometry_and_lever_equilibrium(bar_and_corner):
    spec, m = bar_and_corner
    assert spec.drop_link_length_mm == pytest.approx(float(np.linalg.norm(spec.lever_end - spec.rocker_end)))
    K = spec.stiffness.k_Nmm_per_rad
    pl_, pr_ = solve_pose(m, wheel_centre_z=12.0), solve_pose(m, wheel_centre_z=-9.0)
    L, R = lever_state(spec, m, pl_.q), lever_state(spec, m, pr_.q)
    assert L.ok and R.ok
    nl, nr = drop_link_forces(spec, L, R)
    th = L.theta - R.theta
    e = spec.axis
    # moment of the link force N(−û) (on the lever, from D toward... the link pulls the lever end toward D) about ê
    assert nl * float(e @ np.cross(L.rho, -L.u)) == pytest.approx(K * th, rel=1e-12)
    assert nr * float(e @ np.cross(R.rho, -R.u)) == pytest.approx(-K * th, rel=1e-12)
    # the point load on the left rocker and its bearing reaction
    pl, info = drop_link_point_load(spec, m, pl_.q, R.theta, "left")
    assert info["twist"] == pytest.approx(th) and info["torque_Nmm"] == pytest.approx(K * th)
    assert info["axial_N"] == pytest.approx(nl)
    np.testing.assert_allclose(pl.force, nl * L.u)
    np.testing.assert_allclose(pl.reaction_force, -nl * L.u)
    np.testing.assert_allclose(pl.position, L.D) and np.testing.assert_allclose(pl.other_end, L.L)
    # tension positive: a link in tension pulls the rocker point D toward the lever end L (checked from the two
    # positions, not from the solver's unit vector)
    DL = np.asarray(L.L) - np.asarray(L.D)
    assert float(np.asarray(pl.force) @ DL) == pytest.approx(nl * float(np.linalg.norm(DL)), rel=1e-9)
    assert pl.body == spec.attach
    # the right corner (template pose, mirrored into its vehicle frame): the opposite twist, mirrored vectors
    pr, info_r = drop_link_point_load(spec, m, pr_.q, L.theta, "right")
    assert info_r["twist"] == pytest.approx(th)
    np.testing.assert_allclose(pr.force, (nr * R.u) * [1, -1, 1])
    np.testing.assert_allclose(pr.position, R.D * [1, -1, 1])


def _blade_spec(spec, thickness=4.0):
    d = {k: v for k, v in spec.to_dict().items() if k != "stiffness"}
    return arb_from_dict({**d, "type": "blade", "stiffness": {"at_bar_Nm_per_deg": 1.0},
                          "blade": {"width_mm": 25.0, "thickness_mm": thickness, "length_mm": 90.0, "angle_deg": 30.0}})


def test_sizing_with_blades_returns_the_target(bar_and_corner):
    """Torsion part + two blades in series sized for a wheel-roll target give that target back; a target above the
    blades' own limit (kb/2 with a rigid torsion bar) is an ARBError, not a bar labelled with the target that
    delivers less (the bug this audit fixed: it returned an infinite torsion rate, a NaN diameter and 82 % of a
    150 N·m/deg target)."""
    from suspkin.arb.model import ARBError
    spec, m = bar_and_corner
    blade_spec = _blade_spec(spec)
    bl = Blade(25.0, 4.0, 90.0, 30.0)
    kb = bl.rotational_rate_Nmm_per_rad()
    T = 1200.0
    # since the physics audit a 30° blade is the free-tip (drop link with rod ends) rate, far softer than the old
    # guided formula: the blades alone allow about 15.5 N·m/deg here
    for target in (5.0, 12.0):
        sized = size_bar_for_target(blade_spec, m, T, target)
        assert arb_summary(sized, m, T).k_phi_Nm_per_deg == pytest.approx(target, rel=1e-10)
        st = sized.stiffness
        assert st.k_Nmm_per_rad == pytest.approx(series(st.torsion_Nmm_per_rad, kb / 2.0), rel=1e-12)
        assert torsion_rate(st.od_mm, 0.0, st.active_length_mm) == pytest.approx(st.torsion_Nmm_per_rad, rel=1e-10)
        assert st.target_at_wheels_Nm_per_deg == target
    limit = arb_summary(blade_spec.with_stiffness(BarStiffness(kb / 2.0, "blades only")), m, T).k_phi_Nm_per_deg
    assert 12.0 < limit < 20.0
    for target in (20.0, 1e9):
        with pytest.raises(ARBError, match="beyond what these blades allow"):
            size_bar_for_target(blade_spec, m, T, target)
    # without blades any target is reachable
    plain = size_bar_for_target(spec, m, T, 150.0)
    assert arb_summary(plain, m, T).k_phi_Nm_per_deg == pytest.approx(150.0, rel=1e-10)


def test_spec_dictionary_identifies_the_bar(bar_and_corner):
    """``ARBSpec.to_dict`` keys the elasto-kinematic table cache (``dynamics.elasto``): it carries the points, the
    stiffness and the blade, so two bars that differ only in the blade do not share a cached table."""
    spec, _ = bar_and_corner
    a, b = _blade_spec(spec, 4.0).to_dict(), _blade_spec(spec, 5.0).to_dict()
    assert a["blade"]["thickness_mm"] == 4.0 and a != b
    assert a["points"] == b["points"] and a["type"] == "blade"
    assert "blade" not in spec.to_dict()


def test_drop_link_member_in_the_corner_loads_keeps_its_length(bar_and_corner):
    """The drop link is a rigid two-force member: applied to the corner load solve as a point load on the rocker,
    it is reported with its axial force and with the spec's link length at every pose, and the bar bearing carries
    the opposite force."""
    from suspkin.forces.structure import PatchLoad, corner_loads
    spec, m = bar_and_corner
    for z in (-15.0, 0.0, 18.0):
        p = solve_pose(m, wheel_centre_z=z)
        other = lever_state(spec, m, solve_pose(m, wheel_centre_z=-z).q)
        pl, info = drop_link_point_load(spec, m, p.q, other.theta, "left")
        r = corner_loads(m, p.q, PatchLoad(force=(0.0, 400.0, 2000.0)), point_loads=[pl])
        assert r.ok
        link = [mf for mf in r.members if mf.name == "arb_drop_link"]
        assert len(link) == 1
        assert link[0].length_mm == pytest.approx(spec.drop_link_length_mm, rel=1e-9)
        assert link[0].axial_N == pytest.approx(info["axial_N"])
        bearing = [pk for pk in r.pickups["truss"] if pk.point == "ARB_B"]
        np.testing.assert_allclose(bearing[0].force_N, pl.reaction_force)


def _study(tmp_path, options, bars=("front", "rear")):
    import yaml
    doc = {"schema": "suspkin.arbstudy/1",
           "axles": {"front": os.path.join(CAR, "front.yaml"), "rear": os.path.join(CAR, "rear.yaml")},
           "bars": {k: yaml.safe_load(open(os.path.join(CAR, "dynamics", f"arb_{k}.yaml"), encoding="utf-8"))
                    for k in bars},
           "options": options, "tube_id_over_od": 0.75, "cases": "loads.yaml"}
    veh = {"category": "fs", "mass_kg": 280.0, "cg_height_mm": 290.0, "front_weight_fraction": 0.47,
           "wheelbase_mm": 1550.0, "unsprung_mass_front_kg": 12.0, "unsprung_mass_rear_kg": 13.0}
    (tmp_path / "loads.yaml").write_text(yaml.safe_dump({"schema": "suspkin.loadcases/1", "vehicle": veh,
                                                         "cases": [{"name": "static"}]}), encoding="utf-8")
    p = tmp_path / "study.yaml"
    p.write_text(yaml.safe_dump(doc), encoding="utf-8")
    return p


def test_arb_study_sizes_each_option_and_converts_the_springs(tmp_path):
    """An ARB study option: each axle's bar is sized for its wheel-roll target (the closed form gives it back), the
    springs in lb/in are converted with 1 N/mm = 5.7101 lb/in, the tube is sized for the same stiffness, and a
    0 target means no bar on that axle."""
    from suspkin.arb.study import LBIN_PER_NMM, load_arb_study, run_arb_study
    p = _study(tmp_path, [{"name": "a", "front": 120.0, "rear": 0.0, "springs_lbin": [300.0, 350.0]}])
    res = run_arb_study(load_arb_study(p), loads=False)
    assert len(res) == 1 and LBIN_PER_NMM == pytest.approx(5.7101)
    r = res[0]
    assert r.spring_front_N_per_mm == pytest.approx(300.0 / 5.7101) and r.spring_rear_N_per_mm == pytest.approx(350.0 / 5.7101)
    assert r.target_front_Nm_per_deg == 120.0 and r.target_rear_Nm_per_deg == 0.0
    assert r.axle["front"]["k_phi_arb_Nm_per_deg"] == pytest.approx(120.0, rel=1e-9)
    assert r.axle["rear"]["k_bar_Nm_per_deg"] == 0.0
    kb = r.axle["front"]["k_bar_Nm_per_deg"] * NMDEG_TO_NMMRAD
    L = r.axle["front"]["active_length_mm"]
    assert torsion_rate(r.axle["front"]["solid_od_mm"], 0.0, L) == pytest.approx(kb, rel=1e-9)
    od_t, id_t = r.axle["front"]["tube_od_mm"], r.axle["front"]["tube_id_mm"]
    assert id_t == pytest.approx(0.75 * od_t) and torsion_rate(od_t, id_t, L) == pytest.approx(kb, rel=1e-9)
    # the vehicle roll solve sees the same bar: the velocity-form roll stiffness agrees with the closed form
    assert r.axle["front"]["k_phi_arb_velocity_Nm_per_deg"] == pytest.approx(120.0, rel=2e-2)


@pytest.mark.parametrize("bad", [
    {"options": [{"front": 100.0}]},                                    # no name
    {"options": [{"name": "x", "front": -5.0}]},                        # negative target
    {"options": [{"name": "x", "rear": 50.0}], "bars": ("front",)},     # a target on an axle without a bar
    {"options": []},
])
def test_arb_study_rejects_bad_options(tmp_path, bad):
    from suspkin.arb.model import ARBError
    from suspkin.arb.study import load_arb_study
    p = _study(tmp_path, bad["options"], bad.get("bars", ("front", "rear")))
    with pytest.raises(ARBError):
        load_arb_study(p)


def test_a_shifted_bar_moves_every_point(bar_and_corner):
    """``ARBSpec.shifted`` (the rear axle offset of a vehicle): every point moves by the offset, the lengths and the
    axis do not change."""
    spec, _ = bar_and_corner
    dv = np.array([-1550.0, 0.0, 12.0])
    sh = spec.shifted(dv)
    for k, v in spec.points().items():
        np.testing.assert_allclose(sh.points()[k], v + dv)
    assert sh.drop_link_length_mm == pytest.approx(spec.drop_link_length_mm)
    np.testing.assert_allclose(sh.axis, spec.axis)
