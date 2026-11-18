"""Audit (docs/review_audit_mutation.md): quasi-static corner loads checked by statics alone.

* Varignon: a point load F at X on the rigid upright and the equivalent wrench (F at the wheel centre plus the free
  couple (X − C) × F) must load every pickup and every member outside the upright identically, on every topology
  (the point-load path of ``forces.structure`` and ``forces.generic`` had no test).
* Whole-corner equilibrium: the forces the corner puts on the chassis add up to the external loads, and so do
  their moments.
"""
import os

import numpy as np
import pytest

from suspkin.forces.structure import PatchLoad, PointLoad, corner_loads
from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose
from suspkin.status import Status

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CORNERS = ["data/reference/illustrative_pushrod_corner.yaml", "data/examples/multilink_four_link.yaml",
           "data/examples/macpherson_blundell_2_3_2.yaml"]
UPRIGHT_MEMBER = ("upright_",)


@pytest.fixture(scope="module", params=CORNERS)
def corner(request):
    hf = load_hardpoints(os.path.join(ROOT, request.param))
    model = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    pose = solve_pose(model, wheel_centre_z=5.0)
    assert pose.ok
    return model, pose


def _pickups(res):
    return {pk.point: np.asarray(pk.force_N) for pk in res.pickups["truss"]}


def test_point_load_on_the_upright_equals_its_wrench_at_the_wheel_centre(corner):
    model, pose = corner
    C = model.system.state(pose.q).pt("WC")
    X = C + np.array([30.0, -40.0, 60.0])
    F = np.array([200.0, -500.0, 900.0])
    patch = (100.0, 300.0, 2000.0)
    a = corner_loads(model, pose.q, PatchLoad(force=patch), point_loads=[PointLoad("caliper", "upright", tuple(X),
                                                                                     tuple(F))])
    b = corner_loads(model, pose.q, PatchLoad(force=patch, body_force=tuple(F), moment=tuple(np.cross(X - C, F))))
    assert a.ok and b.ok
    pa, pb = _pickups(a), _pickups(b)
    assert set(pa) == set(pb)
    scale = max(float(np.abs(v).max()) for v in pb.values())
    for k in pb:
        np.testing.assert_allclose(pa[k], pb[k], atol=1e-9 * scale, err_msg=k)
    ma = {m.name: m.axial_N for m in a.members if not m.name.startswith(UPRIGHT_MEMBER)}
    mb = {m.name: m.axial_N for m in b.members if not m.name.startswith(UPRIGHT_MEMBER)}
    assert set(ma) == set(mb) and ma
    for k in mb:
        assert ma[k] == pytest.approx(mb[k], abs=1e-9 * scale), k
    # and the point load matters: the same patch load without it loads the corner differently
    c = corner_loads(model, pose.q, PatchLoad(force=patch))
    assert max(float(np.abs(_pickups(c)[k] - pb[k]).max()) for k in pb) > 1.0


def test_chassis_forces_balance_the_external_loads(corner):
    """Σ pickup forces = patch force + body force + point loads; Σ moments about the origin likewise (the patch
    force acting at the contact point the result reports, the free couple added). Fx is a braking force reacted
    on the upright (outboard brake), so no part of the load is a free-rolling spin torque."""
    model, pose = corner
    X = model.system.state(pose.q)
    C = X.pt("WC")
    Xp = C + np.array([-25.0, 15.0, -50.0])
    Fp = np.array([-300.0, 150.0, 400.0])
    patch, body, mom = np.array([-400.0, 1200.0, 2500.0]), np.array([0.0, 0.0, -150.0]), np.array([3e3, 5e3, -8e3])
    r = corner_loads(model, pose.q, PatchLoad(force=tuple(patch), moment=tuple(mom), body_force=tuple(body),
                                              fx_brake=-400.0),
                     point_loads=[PointLoad("p", "upright", tuple(Xp), tuple(Fp))])
    assert r.ok
    pk = r.pickups["truss"]
    total = sum((np.asarray(p.force_N) for p in pk), np.zeros(3))
    np.testing.assert_allclose(total, patch + body + Fp, atol=1e-8 * np.abs(patch).max())
    P = np.asarray(r.applied["patch_point_mm"])
    m_ext = np.cross(P, patch) + mom + np.cross(C, body) + np.cross(Xp, Fp)
    m_chassis = sum((np.cross(np.asarray(p.position_mm), np.asarray(p.force_N)) for p in pk), np.zeros(3))
    np.testing.assert_allclose(m_chassis, m_ext, atol=1e-8 * np.abs(m_ext).max())


@pytest.mark.parametrize("split", ["equal", 0.7, "proportional"])
def test_morse_starkey_lateral_split_and_axle_equilibrium(split):
    """Steady cornering of a symmetric axle (s03 Morse & Starkey): whatever the lateral split, the tyre loads carry
    the whole weight (N_L + N_R = W_s + 2 W_u, ground frame) and the whole lateral force (S_L + S_R = (W_s + 2W_u) a_y);
    'equal' and a numeric right share split the lateral force as asked, 'proportional' in the ratio of the vertical
    loads. A left turn (a_y > 0) loads the right (outer) wheel and rolls the body right side down."""
    from conftest import PUSHROD_YAML

    from suspkin.constants import G_STANDARD
    from suspkin.forces.rollcentre import HalfVehicle, morse_starkey
    m = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])
    hv = HalfVehicle(sprung_mass_kg=120.0, cg_height_mm=280.0, spring_rate=45.0, unsprung_mass_kg=12.0, split=split)
    a = 1.2
    s = morse_starkey(m, hv, a)
    assert s.status is Status.OK, s.message
    W = (120.0 + 2 * 12.0) * G_STANDARD            # the module's g since the physics audit (9.80665)
    assert s.fz_left + s.fz_right == pytest.approx(W, rel=1e-9)
    assert s.fy_left + s.fy_right == pytest.approx(W * a, rel=1e-9)
    want_right = {"equal": 0.5, 0.7: 0.7}.get(split, s.fz_right / (s.fz_left + s.fz_right))
    assert s.fy_right == pytest.approx(want_right * W * a, rel=1e-9)
    assert s.fz_right > s.fz_left and s.roll_deg > 0.0
    # the chassis carries the sprung share only: tyre forces plus the unsprung weight and inertia (−m_u g, −m_u a_y)
    # reach the pickups as W_s (a_y, 1) turned into the body frame by the roll angle
    phi = np.radians(s.roll_deg)
    c_, s_ = np.cos(phi), np.sin(phi)
    Rg = np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
    Ws = 120.0 * G_STANDARD
    on_chassis = sum((np.asarray(p.force_N) for r in (s.loads_left, s.loads_right) for p in r.pickups["truss"]),
                     np.zeros(3))
    np.testing.assert_allclose(on_chassis, Rg.T @ np.array([0.0, Ws * a, Ws]), rtol=1e-6, atol=1e-6 * Ws)


@pytest.mark.parametrize("path, arm", [("data/examples/macpherson_blundell_2_3_2.yaml", "lower_arm"),
                                       ("data/examples/multilink_four_link.yaml", "arm_A1")])
def test_point_load_on_a_generic_arm(path, arm):
    """A point load carried by an arm (generic topologies): the chassis pickups balance it with the patch load
    (forces and moments), and a load applied at the arm's outer joint loads the chassis exactly as the same load
    applied to the upright at that joint (the joint is shared by the two bodies), in the same mount split."""
    from suspkin.forces.generic import arm_bodies
    hf = load_hardpoints(os.path.join(ROOT, path))
    model = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    pose = solve_pose(model, wheel_centre_z=-6.0)
    X = model.system.state(pose.q)
    M, A, B = arm_bodies(model)[arm]
    pM = X.pt(M)
    pA = model.system.fixed[A] if A in model.system.fixed else X.pt(A)
    pB = model.system.fixed[B] if B in model.system.fixed else X.pt(B)
    Xl = 0.5 * pM + 0.3 * pA + 0.2 * pB            # inside the arm triangle
    F = np.array([150.0, -400.0, 650.0])
    patch = np.array([80.0, 900.0, 2400.0])
    # Fx is a braking force (outboard brake, reacted on the upright): no free-rolling spin torque is dropped
    r = corner_loads(model, pose.q, PatchLoad(force=tuple(patch), fx_brake=80.0),
                     point_loads=[PointLoad("dl", arm, tuple(Xl), tuple(F))])
    assert r.ok, r.message
    pk = r.pickups["truss"]
    total = sum((np.asarray(p.force_N) for p in pk), np.zeros(3))
    np.testing.assert_allclose(total, patch + F, atol=1e-8 * np.abs(patch).max())
    P = np.asarray(r.applied["patch_point_mm"])
    m_ext = np.cross(P, patch) + np.cross(Xl, F)
    m_ch = sum((np.cross(np.asarray(p.position_mm), np.asarray(p.force_N)) for p in pk), np.zeros(3))
    np.testing.assert_allclose(m_ch, m_ext, atol=1e-8 * np.abs(m_ext).max())
    on_arm = corner_loads(model, pose.q, PatchLoad(force=tuple(patch)),
                          point_loads=[PointLoad("j", arm, tuple(pM), tuple(F))])
    on_up = corner_loads(model, pose.q, PatchLoad(force=tuple(patch)),
                         point_loads=[PointLoad("j", "upright", tuple(pM), tuple(F))])
    # the pivots' axial thrust is statically indeterminate: compare in one split ('equal'); the truss table falls
    # back to that split, and says so, when the arm itself carries a load (no two-force legs can take it)
    a = {p.point: np.asarray(p.force_N) for p in on_arm.pickups["equal"]}
    b = {p.point: np.asarray(p.force_N) for p in on_up.pickups["equal"]}
    assert set(a) == set(b)
    for k in b:
        np.testing.assert_allclose(a[k], b[k], atol=1e-8 * np.abs(patch).max(), err_msg=k)
    lab = {p.point: p.idealisation for p in on_arm.pickups["truss"]}
    assert lab[A] == lab[B] == "equal"


def test_equilibrium_self_check_covers_every_body():
    """The solve reports its own equilibrium residuals (s12) for the upright, the arms and the whole corner; all
    are at round-off for a solved load case."""
    from conftest import PUSHROD_YAML
    model = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])
    pose = solve_pose(model, wheel_centre_z=10.0)
    r = corner_loads(model, pose.q, PatchLoad(force=(-300.0, 1500.0, 2600.0), moment=(0.0, 4e3, -6e3)))
    assert r.ok
    assert "upright" in r.equilibrium and len(r.equilibrium) >= 3
    for body, (fr, mr) in r.equilibrium.items():
        assert fr < 1e-9 and mr < 1e-9, body


def test_rainflow_histograms_of_the_astm_example():
    """ASTM E1049 example cycles binned by hand: ranges {3: ½, 4: 1½, 6: ½, 8: 1, 9: ½}, unit bins from 0 to 10; the
    range × mean matrix puts the full cycle (range 4, mean 1) and the half cycles in their cells."""
    from suspkin.forces.rainflow import rainflow, range_histogram, range_mean_matrix
    c = rainflow([-2, 1, -3, 5, -1, 3, -4, 4, -2])
    edges, counts, means = range_histogram(c, bins=10, max_range=10.0)
    np.testing.assert_allclose(edges, np.arange(11.0))
    want = np.zeros(10)
    want[[3, 4, 6, 8, 9]] = [0.5, 1.5, 0.5, 1.0, 0.5]
    np.testing.assert_allclose(counts, want)
    assert counts.sum() == c.total == 4.0
    # the mean of the cycle means in the range-4 bin: one full cycle at mean 1 and one half cycle
    r4 = [(m, n) for r, m, n in c.to_rows() if r == 4.0]
    assert means[4] == pytest.approx(sum(m * n for m, n in r4) / sum(n for _, n in r4))
    assert np.isnan(means[0])
    # default edges: equal bins up to the largest range, which lands in the last bin
    e2, c2, _ = range_histogram(c, bins=3)
    np.testing.assert_allclose(e2, [0.0, 3.0, 6.0, 9.0]) and np.testing.assert_allclose(c2, [0.0, 2.0, 2.0])
    M = range_mean_matrix(c, np.arange(11.0), np.array([-2.0, 0.0, 2.0]))
    assert M.shape == (10, 2) and M.sum() == 4.0
    assert M[4, 1] == pytest.approx(sum(n for r, m, n in c.to_rows() if r == 4.0 and m >= 0.0))
    for r, m, n in c.to_rows():
        assert M[int(r), 0 if m < 0.0 else 1] >= n


def test_right_wheel_force_state_is_the_mirror_of_the_left():
    """Left/right symmetry of the s09 wheel force state: contact point and its velocity mirror as polar vectors,
    the upright angular velocity as an axial vector, and the lateral scrub rates change sign."""
    from conftest import PUSHROD_YAML

    from suspkin.forces.rollcentre import wheel_force_state
    m = build_corner(load_hardpoints(PUSHROD_YAML).corners["FL"])
    p = solve_pose(m, wheel_centre_z=9.0)
    L, R = wheel_force_state(m, p, "left"), wheel_force_state(m, p, "right")
    np.testing.assert_allclose(R.P, L.P * [1, -1, 1]) and np.testing.assert_allclose(R.v_P, L.v_P * [1, -1, 1])
    np.testing.assert_allclose(R.omega, L.omega * [-1, 1, -1], atol=1e-15)
    assert R.scrub_rate_kinematic == -L.scrub_rate_kinematic and R.motion_ratio == L.motion_ratio
    assert L.scrub_rate_link_loads == pytest.approx(L.scrub_rate_kinematic, rel=1e-6)    # s09: the two agree


@pytest.mark.parametrize("key", ["mass_kg", "wheelbase_mm", "track_front_mm", "track_rear_mm"])
@pytest.mark.parametrize("value", [0.0, -5.0])
def test_load_case_vehicle_needs_positive_mass_wheelbase_and_tracks(key, value):
    """Each of mass, wheelbase and both tracks must be > 0 on its own (zero included); the others valid."""
    from conftest import PUSHROD_YAML

    from suspkin.forces.cases import LoadCaseError, axles_from_files, vehicle_from
    axles = axles_from_files({"front": PUSHROD_YAML, "rear": PUSHROD_YAML})
    good = {"category": "fs", "mass_kg": 280.0, "wheelbase_mm": 1550.0, "track_front_mm": 1200.0,
            "track_rear_mm": 1180.0, "cg_height_mm": 280.0, "front_weight_fraction": 0.47,
            "unsprung_mass_front_kg": 12.0, "unsprung_mass_rear_kg": 13.0, "roll_stiffness_front": 3e7,
            "roll_stiffness_rear": 3.5e7, "rc_height_front_mm": 40.0, "rc_height_rear_mm": 60.0}
    assert vehicle_from(good, axles).mass_kg == 280.0
    with pytest.raises(LoadCaseError):
        vehicle_from({**good, key: value}, axles)
