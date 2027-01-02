"""Corner-level invariants over random valid corners of every topology (model, solver, s02–s05 outputs).

* frame invariance: the same corner typed in a random CAD_AXES frame, unit (mm, m, in) and origin offset gives the
  same reference-frame points, design coordinates, wheel and motion outputs, rates and transmission angles;
* derivatives: every exact rate (bump camber, bump steer, caster and KPI gain, recession, MR, dMR/dz, rocker rate,
  the ½-second derivatives, toe per rack) equals a central difference of solved poses; KRC migration likewise and the
  KRC equals Dixon's velocity form in heave;
* closure: the constraint residual and the link lengths at every pose of a bump × steer sweep; solving to a pose and
  back returns the design;
* mirror symmetry: a symmetric axle rolled +φ mirrors the one rolled −φ (camber, toe, steer, gradients, KRC).
"""
from __future__ import annotations

import math

import numpy as np
import pytest

import property_cars as G
from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs.axle import heave_roll_centre, roll_state
from suspkin.outputs.motion import motion_outputs
from suspkin.outputs.pose import solve_pose

ALL = G.FAMILIES + ("dw_pushrod_s06", "dw_blundell", "multilink_two_arms")


def _pose(model, **travel):
    p = solve_pose(model, **travel)
    assert p.ok, (travel, p.status, p.message)
    return p


def _outs(model, **travel):
    p = _pose(model, **travel)
    return p, p.wheel(), motion_outputs(model, p.q, p.bump(), p.qdd)


def _close(a, b, tol, what):
    a, b = np.asarray(a, float), np.asarray(b, float)
    assert a.shape == b.shape and np.allclose(a, b, rtol=tol, atol=tol, equal_nan=True), (what, a, b)


# --------------------------------------------------------------------------------------------- frame invariance
@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_frame_units_and_origin_do_not_change_any_output(key, index):
    rc = G.cached_corner(key, index)
    rng = np.random.default_rng([G.SEED, 7, index, G._stable(key)])
    for _ in range(2):
        fwd, up = G.random_cad_frame(rng)
        units = str(rng.choice(["mm", "m", "in"]))
        off = rng.uniform(-800.0, 800.0, 3) / {"mm": 1.0, "m": 1000.0, "in": 25.4}[units]
        hf = load_hardpoints_dict(G.to_source_frame(rc.doc, fwd, up, units, off))
        hp = next(iter(hf.corners.values()))
        m2 = build_corner(hp)
        what = f"{rc!r} in {fwd}/{up} {units}"
        for k, v in rc.hp.points.items():
            _close(hp.points[k], v, 1e-9, f"{what}: point {k}")
        _close(hp.loaded_radius, rc.hp.loaded_radius, 1e-9, what)
        _close(hp.topology.rack_axis, rc.hp.topology.rack_axis, 1e-12, what)
        _close(m2.q0, rc.model.q0, 1e-8, what)
        assert [i.message for i in m2.input_checks()] == [i.message for i in rc.model.input_checks()], what
        travels = [{"wheel_centre_z": -20.0}, {"wheel_centre_z": 15.0}]
        if "rack_travel" in rc.model.drivers:
            travels.append({"wheel_centre_z": 5.0, "rack_travel": -6.0})
        for tr in travels:
            p1, w1, mo1 = _outs(rc.model, **tr)
            p2, w2, mo2 = _outs(m2, **tr)
            for k, v in vars(w1).items():
                if k not in ("status", "rates", "omega") and v is not None:
                    _close(getattr(w2, k), v, 1e-7, f"{what} {tr}: {k}")
            for k, v in w1.rates.items():
                _close(w2.rates[k], v, 1e-7, f"{what} {tr}: rate {k}")
            for k, v in vars(mo1).items():
                _close(getattr(mo2, k), v, 1e-7, f"{what} {tr}: {k}")
            _close([a.angle_deg for a in p2.transmission().angles], [a.angle_deg for a in p1.transmission().angles],
                   1e-7, f"{what} {tr}: transmission")


# --------------------------------------------------------------------------------------------- derivatives
H = 1e-3


@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_exact_rates_match_central_differences_of_solved_poses(key, index):
    m = G.cached_corner(key, index).model
    for z in (-15.0, 0.0, 12.0):
        p, w, mo = _outs(m, wheel_centre_z=z)
        _, wp, mp = _outs(m, wheel_centre_z=z + H)
        _, wm, mm = _outs(m, wheel_centre_z=z - H)
        for rate, attr in (("camber_per_mm", "camber_deg"), ("toe_per_mm", "toe_deg"),
                           ("caster_per_mm", "caster_deg"), ("kpi_per_mm", "kpi_deg"),
                           ("recession_rate", "wheel_recession_mm")):
            fd = (getattr(wp, attr) - getattr(wm, attr)) / (2 * H)
            assert w.rates[rate] == pytest.approx(fd, rel=1e-5, abs=1e-7, nan_ok=True), (key, index, z, rate)
        for q, attr in (("camber_quadratic", "camber_deg"), ("toe_quadratic", "toe_deg")):
            fd2 = 0.5 * (getattr(wp, attr) - 2 * getattr(w, attr) + getattr(wm, attr)) / H ** 2
            assert w.rates[q] == pytest.approx(fd2, rel=1e-3, abs=1e-6), (key, index, z, q)
        assert w.rates["wheel_centre_z_per_mm"] == pytest.approx(1.0, abs=1e-9)
        if math.isfinite(mo.motion_ratio):
            assert mo.motion_ratio == pytest.approx(-(mp.damper_length_mm - mm.damper_length_mm) / (2 * H), rel=1e-6)
            assert mo.dmr_dz_per_mm == pytest.approx((mp.motion_ratio - mm.motion_ratio) / (2 * H), rel=1e-4,
                                                     abs=1e-8)
        if math.isfinite(mo.rocker_rate_deg_per_mm):
            fd = (mp.rocker_angle_deg - mm.rocker_angle_deg) / (2 * H)
            assert mo.rocker_rate_deg_per_mm == pytest.approx(fd, rel=1e-6)
        if "rack_travel" in m.drivers:
            pr = _pose(m, wheel_centre_z=z, rack_travel=3.0)
            fd = (_pose(m, wheel_centre_z=z, rack_travel=3.0 + H).wheel().toe_deg
                  - _pose(m, wheel_centre_z=z, rack_travel=3.0 - H).wheel().toe_deg) / (2 * H)
            assert pr.wheel("rack_travel").rates["toe_per_mm"] == pytest.approx(fd, rel=1e-5)


@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_roll_centre_velocity_form_and_migration(key, index):
    m = G.cached_corner(key, index).model
    for z in (-15.0, 0.0, 12.0):
        hr = heave_roll_centre(m, z)
        if hr.krc.at_infinity:
            continue
        assert hr.krc.z == pytest.approx(hr.z_velocity_form_mm, rel=1e-7, abs=1e-7), (key, index, z)
        fd = (heave_roll_centre(m, z + H).krc.z - heave_roll_centre(m, z - H).krc.z) / (2 * H)
        assert hr.migration_dz_per_mm == pytest.approx(fd, rel=1e-4, abs=1e-6), (key, index, z)


# --------------------------------------------------------------------------------------------- closure
@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_residual_and_link_lengths_hold_over_bump_and_steer(key, index):
    m = G.cached_corner(key, index).model
    S = m.system
    racks = (-8.0, 0.0, 8.0) if "rack_travel" in m.drivers else (0.0,)
    q = None
    for r in racks:
        for z in np.linspace(-25.0, 25.0, 6):
            tr = {"wheel_centre_z": float(z)} | ({"rack_travel": r} if "rack_travel" in m.drivers else {})
            p = solve_pose(m, q, **tr)
            assert p.ok, (key, index, tr, p.status)
            assert S.checksum(p.q, p.p) < 1e-7
            assert float(np.max(np.abs(S.length_errors(p.q, p.p)), initial=0.0)) < 1e-7
            assert m.driver_value(p.q, "wheel_centre_z") - m.design_driver_values["wheel_centre_z"] \
                == pytest.approx(z, abs=1e-8)
            q = p.q
    back = solve_pose(m, q, **{d: 0.0 for d in m.drivers})
    assert back.ok and np.allclose(back.q, m.q0, atol=1e-7), (key, index)


# --------------------------------------------------------------------------------------------- mirror symmetry
@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_rolled_symmetric_axle_mirrors(key, index):
    m = G.cached_corner(key, index).model
    for phi in (0.7, 1.8):
        a, b = roll_state(m, phi), roll_state(m, -phi)
        assert a.status.name == "OK" and b.status.name == "OK"
        pairs = [(a.camber_left_deg, b.camber_right_deg), (a.toe_left_deg, b.toe_right_deg),
                 (a.steer_mean_deg, -b.steer_mean_deg), (a.ground_camber_left_deg, b.ground_camber_right_deg),
                 (a.roll_camber_left, -b.roll_camber_right), (a.roll_camber_ground_left, -b.roll_camber_ground_right),
                 (a.roll_toe_left, -b.roll_toe_right), (a.roll_steer, b.roll_steer), (a.krc.z, b.krc.z),
                 (a.krc.y, -b.krc.y)]
        for i, (u, v) in enumerate(pairs):
            assert u == pytest.approx(v, rel=1e-7, abs=1e-7, nan_ok=True), (key, index, phi, i)
        # gradients against central differences of the roll solve
        h = 1e-3
        ap, am = roll_state(m, phi + h), roll_state(m, phi - h)
        for grad, attr in ((a.roll_camber_left, "camber_left_deg"), (a.roll_camber_ground_right, "ground_camber_right_deg"),
                           (a.roll_toe_right, "toe_right_deg"), (a.roll_steer, "steer_mean_deg")):
            assert grad == pytest.approx((getattr(ap, attr) - getattr(am, attr)) / (2 * h), rel=1e-5, abs=1e-7)


@pytest.mark.parametrize("key,index", G.corner_cases(ALL))
def test_a_right_corner_typed_as_the_mirror_image_is_the_left_template(key, index):
    """s01: a right corner typed in as its own block (y → −y, the rack axis mirrored with it) loads onto the same
    left template, and ``for_side`` gives its vehicle-frame outputs: mirrored points, the same physical angles, the
    yaw-sense steer negated."""
    from suspkin.outputs.side import for_side

    rc = G.cached_corner(key, index)
    hf = load_hardpoints_dict(G.mirrored_right_doc(rc.doc))
    left, right = (hf.corners[c] for c in hf.corners)
    assert right.side == "right" and right.mirrored
    for k, v in left.points.items():
        assert np.allclose(right.points[k], v, atol=1e-12), k
    assert np.allclose(right.topology.rack_axis, left.topology.rack_axis, atol=1e-15)
    mr = build_corner(right)
    p = _pose(mr, wheel_centre_z=12.0)
    wl, wr = _pose(rc.model, wheel_centre_z=12.0).wheel(), for_side(p.wheel(), "right")
    M = np.diag([1.0, -1.0, 1.0])
    assert np.allclose(wr.wheel_centre, M @ wl.wheel_centre) and np.allclose(wr.spin_axis, M @ wl.spin_axis)
    for k in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm", "half_track_change_mm"):
        assert getattr(wr, k) == pytest.approx(getattr(wl, k), abs=1e-12, nan_ok=True), k
    assert wr.steer_deg == pytest.approx(-wl.steer_deg, abs=1e-12)
