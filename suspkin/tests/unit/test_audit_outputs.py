"""Audit (docs/review_audit_mutation.md): wheel outputs checked by geometry and by the chain rule.

* Projected (Blundell §4.10.6) camber and toe changes of a spin axis turned by a known angle about x or z.
* The disc contact point when the spin axis is vertical (the s02 DIVIDE_BY_ZERO fallback).
* ``rates_per_wheel_travel``: rates per unit of another driver (damper length) divided by dz_W/ds equal the rates of
  the same pose driven by the wheel-centre height (chain rule), the upright angular velocity included.
* ``damper_length_rate`` equals a central difference of the damper length over bump.
"""
import math

import numpy as np
import pytest
from conftest import PUSHROD_YAML

from suspkin.model import load_hardpoints
from suspkin.model.corner import build_corner
from suspkin.outputs.pose import solve_pose
from suspkin.outputs.wheel import camber, contact_point_disc, projected_camber_change, projected_toe_change, toe_left
from suspkin.status import Status


def Rx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Rz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.mark.parametrize("deg", [-3.0, -0.5, 1.0, 4.0])
def test_projected_changes_of_a_known_rotation(deg):
    """A left wheel's outward spin axis a0 turned by φ about +x: projected camber change −φ (a positive φ lifts the
    axis, top inboard, negative camber), equal to the 3-D camber change. Turned by ψ about +z: projected toe change
    −ψ, equal to the change of toe_left (toe-in positive); and each is blind to the other rotation."""
    t = math.radians(deg)
    for a0 in (np.array([0.0, 1.0, 0.0]), Rz(math.radians(2.0)) @ Rx(math.radians(-1.0)) @ np.array([0.0, 1.0, 0.0])):
        a1 = Rx(t) @ a0
        u, v = a0[1:], a1[1:]
        ang = math.atan2(u[0] * v[1] - u[1] * v[0], float(u @ v))
        assert projected_camber_change(a0, a1) == pytest.approx(-ang, abs=1e-14)
        if a0[0] == 0.0:
            assert projected_camber_change(a0, a1) == pytest.approx(-t, abs=1e-14)
            assert projected_camber_change(a0, a1) == pytest.approx(camber(a1) - camber(a0), abs=1e-14)
            assert projected_toe_change(a0, a1) == pytest.approx(0.0, abs=1e-15)
        a2 = Rz(t) @ a0
        if a0[0] == 0.0:
            assert projected_toe_change(a0, a2) == pytest.approx(-t, abs=1e-14)
            assert projected_toe_change(a0, a2) == pytest.approx(toe_left(a2) - toe_left(a0), abs=1e-14)
            assert projected_camber_change(a0, a2) == pytest.approx(0.0, abs=1e-15)


def test_contact_point_with_a_vertical_spin_axis_is_flagged():
    """s02: the disc's lowest point is undefined when the spin axis is (nearly) the ground normal; the fallback is
    the point R_L below the centre along −n, with DIVIDE_BY_ZERO."""
    C, n = np.array([10.0, 600.0, 230.0]), np.array([0.0, 0.0, 1.0])
    P, u, st = contact_point_disc(C, n, 230.0, n)
    assert st is Status.DIVIDE_BY_ZERO
    np.testing.assert_allclose(P, C - 230.0 * n) and np.testing.assert_allclose(u, -n)
    a = np.array([0.0, math.cos(0.1), -math.sin(0.1)])         # 0.1 rad of positive camber: a regular disc
    P, u, st = contact_point_disc(C, a, 230.0, n)
    assert st is Status.OK and abs(u @ a) < 1e-15 and u[2] < 0
    np.testing.assert_allclose(P, C + 230.0 * np.array([0.0, -math.sin(0.1), -math.cos(0.1)]), atol=1e-12)


@pytest.fixture(scope="module")
def pushrod_pair():
    c = load_hardpoints(PUSHROD_YAML).corners["FL"]
    return build_corner(c), build_corner(c, drivers=("damper_length", "rack_travel"))


def test_rates_per_wheel_travel_follow_the_chain_rule(pushrod_pair):
    mz, md = pushrod_pair
    pz = solve_pose(mz, wheel_centre_z=12.0, rack_travel=-4.0)
    assert pz.ok
    sd = float(mz.system.state(pz.q).sc("s_d"))
    pd = solve_pose(md, damper_length=sd - md.design_driver_values["damper_length"], rack_travel=-4.0)
    assert pd.ok
    np.testing.assert_allclose(pd.q, pz.q, atol=1e-8)
    wz, wd = pz.wheel(), pd.wheel("damper_length")
    per_z = wd.rates_per_wheel_travel()
    assert per_z, "rates were computed"
    for k, v in wz.rates.items():
        if k in per_z:
            assert per_z[k] == pytest.approx(v, rel=1e-6, abs=1e-9), k
    for i, ax in enumerate("xyz"):
        assert per_z[f"omega_{ax}"] == pytest.approx(float(wz.omega[i]), rel=1e-6, abs=1e-12)
    assert not any(k.endswith("_quadratic") for k in per_z) and "wheel_centre_z_per_mm" not in per_z
    # 1 / (dz_W/ds_d) is the damper motion ratio: dz_W/ds_d · ds_d/dz_W = 1
    assert wd.rates["wheel_centre_z_per_mm"] * wz.rates["damper_length_rate"] == pytest.approx(1.0, rel=1e-9)


def test_damper_length_rate_is_the_derivative_of_the_damper_length(pushrod_pair):
    mz, _ = pushrod_pair
    h = 1e-3
    L = [float(mz.system.state(solve_pose(mz, wheel_centre_z=8.0 + d).q).sc("s_d")) for d in (h, -h)]
    w = solve_pose(mz, wheel_centre_z=8.0).wheel()
    assert w.rates["damper_length_rate"] == pytest.approx((L[0] - L[1]) / (2 * h), rel=1e-7)
    assert w.damper_length_mm == pytest.approx(float(mz.system.state(solve_pose(mz, wheel_centre_z=8.0).q).sc("s_d")))
    # and the empty case: no rates, nothing to convert
    assert solve_pose(mz, wheel_centre_z=8.0).wheel("no_such_driver").rates_per_wheel_travel() == {}


def test_heave_roll_centre_height_above_the_contact_line(pushrod_pair):
    """Dixon's 'relative to ground' KRC height is Z_K − Z_P with P the displaced disc contact point; the homogeneous
    construction and the velocity form h = Z_P + Y_P v_y/v_z agree to round-off."""
    from suspkin.outputs.axle import heave_roll_centre
    mz, _ = pushrod_pair
    for heave in (-15.0, 0.0, 20.0):
        h = heave_roll_centre(mz, heave)
        P = solve_pose(mz, wheel_centre_z=heave).wheel().contact_point
        assert h.status is Status.OK
        assert h.z_above_ground_line_mm == pytest.approx(h.krc.z - P[2], abs=1e-9)
        assert h.krc.z == pytest.approx(h.z_velocity_form_mm, abs=1e-8)
        assert h.track_contact_mm == pytest.approx(2.0 * P[1], abs=1e-9)


def test_roll_state_beyond_assembly_is_a_failure_with_nan_outputs(pushrod_pair):
    from suspkin.outputs.axle import roll_state
    mz, _ = pushrod_pair
    ok = roll_state(mz, 1.0)
    assert ok.status is Status.OK
    bad = roll_state(mz, 60.0)                 # far beyond the linkage's travel
    assert bad.status is not Status.OK
    # every output is NaN; the requested roll and its arc length (phi_deg, z_mm) are inputs, kept since the
    # invariant audit gave a failed roll state its status and fields
    outs = {k: v for k, v in vars(bad).items() if isinstance(v, float) and k not in ("phi_deg", "z_mm")}
    assert len(outs) >= 14 and all(math.isnan(v) for v in outs.values()), outs


def test_instant_centre_classification_and_direction_at_infinity():
    """D14: a front-view IC farther than 1e5 mm from the contact point is 'at infinity' and then carries the unit
    direction of the swing-arm line instead of a point; ω_x = 0 (pure translation in the view) is at infinity."""
    from suspkin.outputs.instant import INFINITY_MM, fvic
    P = np.array([0.0, 600.0, 0.0])
    near = fvic(P, np.array([0.0, 0.3, 1.0]), np.array([1.0 / 2000.0, 0.0, 0.0]))       # IC 2 m inboard
    assert not near.at_infinity and near.direction is None
    np.testing.assert_allclose(near.point, [600.0 - 2000.0, 0.0 + 0.3 * 2000.0])
    assert near.distance_mm == pytest.approx(math.hypot(2000.0, 600.0))
    far = fvic(P, np.array([0.0, 0.3, 1.0]), np.array([1.0 / 150000.0, 0.0, 0.0]))     # 1.5e5 mm away
    assert INFINITY_MM == 1e5 and far.at_infinity and far.point is None
    assert np.linalg.norm(far.direction) == pytest.approx(1.0)
    par = fvic(P, np.array([0.0, 0.3, 1.0]), np.zeros(3))
    assert par.at_infinity and par.distance_mm == math.inf
    assert np.linalg.norm(par.direction) == pytest.approx(1.0)
    # the direction is the swing-arm line, normal to the contact point's velocity (v_y, v_z) in the view
    for ic in (far, par):
        np.testing.assert_allclose(ic.direction, np.array([-1.0, 0.3]) / math.hypot(1.0, 0.3), atol=1e-12)


def test_transmission_thresholds_validation_levels_and_sources():
    """D36 placard thresholds: numbers in [0, 90]°, critical ≤ warning; μ below critical is critical, below warning
    a warning (strictly: μ equal to a threshold is the milder level), NaN undefined. Thresholds come key by key
    from the first source that sets them, long or short key, a {value: ...} mapping accepted."""
    from suspkin.outputs.transmission import (DEFAULT_CRITICAL_DEG, DEFAULT_WARNING_DEG, TransmissionConfig,
                                              angle_between_link_and_motion, transmission_config)
    for bad in (-1.0, 90.5, math.nan, math.inf, "15"):
        with pytest.raises(ValueError):
            TransmissionConfig(warning_deg=bad)
    with pytest.raises(ValueError):
        TransmissionConfig(warning_deg=10.0, critical_deg=12.0)
    assert TransmissionConfig(90.0, 0.0).warning_deg == 90.0 and TransmissionConfig(5.0, 5.0).critical_deg == 5.0
    c = TransmissionConfig(20.0, 10.0)
    assert [c.level(x) for x in (9.999, 10.0, 19.999, 20.0, 45.0, math.nan)] == \
        ["critical", "warning", "warning", "ok", "ok", "undefined"]
    t = transmission_config({"transmission_angle_critical_deg": {"value": 7.0}}, {"warning_deg": 25.0})
    assert (t.warning_deg, t.critical_deg) == (25.0, 7.0)
    t = transmission_config(None, {"critical_deg": 4.0})
    assert (t.warning_deg, t.critical_deg) == (DEFAULT_WARNING_DEG, 4.0)
    assert transmission_config().source == "default"
    # μ = asin(|ê·v̂|): 90° for motion along the link, 0° across it; NaN for a degenerate or non-finite vector
    assert angle_between_link_and_motion([2.0, 0, 0], [0, 0, 5.0]) == pytest.approx(0.0, abs=1e-12)
    assert angle_between_link_and_motion([2.0, 0, 0], [3.0, 0, 3.0]) == pytest.approx(45.0)
    assert angle_between_link_and_motion([0, 1.0, 0], [0, -4.0, 0]) == pytest.approx(90.0)
    for e, v in (([np.nan, 0, 0], [1.0, 0, 0]), ([1.0, 0, 0], [np.inf, 0, 0]), ([0.0, 0, 0], [1.0, 0, 0]),
                 ([1.0, 0, 0], [0.0, 0, 0])):
        assert math.isnan(angle_between_link_and_motion(e, v))
    assert DEFAULT_CRITICAL_DEG <= DEFAULT_WARNING_DEG


def test_steer_state_beyond_the_rack_travel_fails_cleanly(pushrod_pair):
    """A rack travel the linkage cannot reach gives a failed SteerState (status from the pose, every angle NaN),
    not an exception; inside the travel the Ackermann law of the s04 definition holds (ideal outer angle: 100 %)."""
    from suspkin.outputs.steering import ackermann_percent, ideal_outer_angle, steer_state
    mz, _ = pushrod_pair
    bad = steer_state(mz, 400.0, wheelbase=1550.0, c_factor=90.0)
    assert bad.status is not Status.OK and math.isnan(bad.delta_left_deg) and math.isnan(bad.ackermann_pct)
    ok = steer_state(mz, 10.0, wheelbase=1550.0, c_factor=90.0)
    assert ok.status is Status.OK and ok.delta_left_deg > 0 and ok.delta_right_deg > 0     # a left turn
    di = math.radians(20.0)
    do = ideal_outer_angle(di, 1200.0, 1550.0)
    assert 1.0 / math.tan(do) - 1.0 / math.tan(di) == pytest.approx(1200.0 / 1550.0)
    assert ackermann_percent(di, do, 1200.0, 1550.0) == pytest.approx(100.0)
    assert ackermann_percent(-do, -di, 1200.0, 1550.0) == pytest.approx(100.0)               # right turn
    assert ackermann_percent(di, di, 1200.0, 1550.0) == pytest.approx(0.0)
    assert math.isnan(ackermann_percent(math.radians(0.5), math.radians(0.5), 1200.0, 1550.0))
    assert math.isnan(ackermann_percent(0.1, -0.1, 1200.0, 1550.0))


def test_rocker_angle_is_the_rigid_rotation_of_the_rocker_and_its_rate_the_derivative(pushrod_pair):
    """The rocker turns as a rigid body about RA1 → RA2: the angle reported from PI equals the rotation of the
    other rocker point RD measured independently (right-hand about RA1 → RA2), and the reported rate equals a
    central difference of the angle over bump."""
    from suspkin.outputs.motion import motion_outputs
    mz, _ = pushrod_pair
    S = mz.system
    hp = mz.hardpoints
    A, B = np.asarray(hp.points["RA1"], float), np.asarray(hp.points["RA2"], float)
    e = (B - A) / np.linalg.norm(B - A)

    def angle_of(key, q):
        r0 = S.state(mz.q0).pt(key) - A
        r = S.state(q).pt(key) - A
        r0, r = r0 - (r0 @ e) * e, r - (r @ e) * e
        return math.atan2(float(e @ np.cross(r0, r)), float(r0 @ r))

    for z in (-20.0, 15.0):
        p = solve_pose(mz, wheel_centre_z=z)
        mo = motion_outputs(mz, p.q, p.bump(), p.qdd)
        assert math.radians(mo.rocker_angle_deg) == pytest.approx(angle_of("RD", p.q), abs=1e-9)
        assert math.radians(mo.rocker_angle_deg) == pytest.approx(angle_of("PI", p.q), abs=1e-12)
        h = 1e-3
        fd = (angle_of("RD", solve_pose(mz, wheel_centre_z=z + h).q) -
              angle_of("RD", solve_pose(mz, wheel_centre_z=z - h).q)) / (2 * h)
        assert math.radians(mo.rocker_rate_deg_per_mm) == pytest.approx(fd, rel=1e-6)
        assert mo.pushrod_length_mm == pytest.approx(float(np.linalg.norm(S.state(p.q).pt("PO") -
                                                                          S.state(p.q).pt("PI"))))
    assert motion_outputs(mz, mz.q0).rocker_angle_deg == 0.0


def test_steering_ratios_per_side(pushrod_pair):
    """G = (360/c)/(dδ/ds) for each wheel and for the mean, with dδ/ds the exact rate (= the difference of δ)."""
    from suspkin.outputs.steering import steer_state
    mz, _ = pushrod_pair
    c, r, h = 90.0, 8.0, 1e-3
    st = steer_state(mz, r, c_factor=c)
    hi, lo = steer_state(mz, r + h, c_factor=c), steer_state(mz, r - h, c_factor=c)
    dl = (hi.delta_left_deg - lo.delta_left_deg) / (2 * h)
    dr = (hi.delta_right_deg - lo.delta_right_deg) / (2 * h)
    assert st.ddelta_left_per_mm == pytest.approx(dl, rel=1e-6)
    assert st.ddelta_right_per_mm == pytest.approx(dr, rel=1e-6)
    assert st.steering_ratio_left == pytest.approx(360.0 / c / dl, rel=1e-6)
    assert st.steering_ratio_right == pytest.approx(360.0 / c / dr, rel=1e-6)
    assert st.steering_ratio == pytest.approx(360.0 / c / (0.5 * (dl + dr)), rel=1e-6)
    assert math.isnan(steer_state(mz, r).steering_ratio)            # no C-factor, no ratio


def test_motion_ratio_and_its_derivative_by_differences(pushrod_pair):
    """s05: MR = −dℓ/dz_W, dMR/dz_W and the rising-rate factor (dMR/dz_W)/MR, against central differences of the
    damper length over bump (q′ and q″ are exact; nothing is differenced in the code)."""
    from suspkin.outputs.motion import motion_outputs, wheel_rate
    mz, _ = pushrod_pair
    S = mz.system

    def ell(z):
        return float(S.state(solve_pose(mz, wheel_centre_z=z).q).sc("s_d"))

    z, h = 10.0, 1e-2
    p = solve_pose(mz, wheel_centre_z=z)
    mo = motion_outputs(mz, p.q, p.bump(), p.qdd)
    mr_fd = -(ell(z + h) - ell(z - h)) / (2 * h)
    dmr_fd = -(ell(z + h) - 2 * ell(z) + ell(z - h)) / h ** 2
    assert mo.motion_ratio == pytest.approx(mr_fd, rel=1e-6)
    assert mo.damper_length_rate == pytest.approx(-mr_fd, rel=1e-6)
    assert mo.motion_ratio_sq == pytest.approx(mr_fd ** 2, rel=1e-6)
    assert mo.dmr_dz_per_mm == pytest.approx(dmr_fd, rel=1e-3, abs=1e-7)
    assert mo.rising_rate_factor == pytest.approx(mo.dmr_dz_per_mm / mo.motion_ratio, rel=1e-12)
    assert mo.damper_length_mm == pytest.approx(ell(z))
    # without q″: no dMR/dz; without q′: no rates at all
    assert math.isnan(motion_outputs(mz, p.q, p.bump()).dmr_dz_per_mm)
    assert math.isnan(motion_outputs(mz, p.q).motion_ratio)
    # Dixon Table 14.14.1: MR² k_s + F_s dMR/dz = 32 + 16 = 48 N/mm
    assert wheel_rate(50.0, 0.8, 0.004, 4000.0) == pytest.approx(48.0)


def test_upright_twist_reproduces_every_upright_point_velocity_and_acceleration(pushrod_pair):
    """Rigid-body kinematics of the upright: v = v_C + ω × d and a = a_C + α × d + ω × (ω × d) reproduce the exact
    q′ and q″ of every upright point (the twist is fitted by least squares, exact for a rigid body)."""
    from suspkin.outputs.rigid import UPRIGHT_KEYS, upright_twist
    mz, _ = pushrod_pair
    S = mz.system
    p = solve_pose(mz, wheel_centre_z=-12.0, rack_travel=6.0)
    X, V, A2 = S.state(p.q), S.velocity_state(p.bump()), S.velocity_state(p.qdd)
    tw = upright_twist(X, V, A2)
    for k in UPRIGHT_KEYS:
        np.testing.assert_allclose(tw.velocity_at(X.pt(k)), V.pt(k), atol=1e-10, err_msg=k)
        np.testing.assert_allclose(tw.acceleration_at(X.pt(k)), A2.pt(k), atol=1e-10, err_msg=k)
    with pytest.raises(ValueError):
        upright_twist(X, V).acceleration_at(X.pt("WC"))


def test_right_wheel_outputs_are_the_mirror_image_of_the_left(pushrod_doc):
    """Left/right symmetry (s01): with the right corner typed as the mirror image of the left, the right wheel's
    vehicle-frame contact point moves by the mirrored left motion (v_y changes sign, v_x and v_z do not), its
    angular velocity is the axial-vector mirror (−ω_x, ω_y, −ω_z), and every physically signed angle is equal."""
    from conftest import mirrored_pair

    from suspkin.outputs.side import for_side
    _, left, right = mirrored_pair(pushrod_doc)
    ml, mr = build_corner(left), build_corner(right)
    wl = for_side(solve_pose(ml, wheel_centre_z=14.0, rack_travel=0.0).wheel(), "left")
    wr = for_side(solve_pose(mr, wheel_centre_z=14.0, rack_travel=0.0).wheel(), "right")
    np.testing.assert_allclose(wr.contact_point, wl.contact_point * [1, -1, 1], atol=1e-9)
    for k, sgn in (("contact_point_velocity_x", 1), ("contact_point_velocity_y", -1), ("contact_point_velocity_z", 1),
                   ("camber_per_mm", 1), ("toe_per_mm", 1), ("half_track_rate", 1)):
        assert wr.rates[k] == pytest.approx(sgn * wl.rates[k], abs=1e-12), k
    np.testing.assert_allclose(wr.omega, wl.omega * [-1, 1, -1], atol=1e-15)
    assert wr.camber_deg == pytest.approx(wl.camber_deg) and wr.toe_deg == pytest.approx(wl.toe_deg)
    assert wr.steer_deg == pytest.approx(-wl.steer_deg)
    with pytest.raises(ValueError):
        for_side(wl, "centre")
