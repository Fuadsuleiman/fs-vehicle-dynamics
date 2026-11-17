"""Four-corner vehicle invariants over random generic FS cars (a random front and rear double wishbone with pushrod
and rocker, the rear on a fixed toe link).

* mirror symmetry: the motion (heave, roll, pitch, rack) and its mirror (heave, −roll, pitch, −rack) give every
  channel mirrored: FL ↔ FR, RL ↔ RR, left ↔ right, with the sign of each channel set by its parity (a lateral
  coordinate, a yaw-sense steer or a roll angle is odd; a derivative with respect to roll or rack flips the parity);
* frame and unit invariance of the whole vehicle (both axle files in one CAD frame and unit, each with its own
  origin offset);
* monotonicity: a stiffer front spring or a stiffer front ARB moves the lateral load transfer forward and does not
  increase the roll gradient; a stiffer spring on either axle lowers the roll gradient.
"""
from __future__ import annotations

import copy
import math
import re

import numpy as np
import pytest

import property_cars as G
from suspkin.arb.model import BarStiffness, load_arb
from suspkin.model import load_hardpoints_dict
from suspkin.vehicle import VehicleMotion, build_vehicle, pose_channels, solve_motion
from suspkin.vehicle.static import roll_stiffness

CASES = [i for _, i in G.corner_cases(("dw_pushrod",))]
SWAP = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}


def car_docs(index):
    fd = copy.deepcopy(G.cached_corner("dw_pushrod", index).doc)
    rd = copy.deepcopy(G.cached_corner("dw_pushrod_rear", index).doc)
    fd["corners"][0]["symmetric_partner"] = "FR"
    rd["corners"][0]["symmetric_partner"] = "RR"
    return fd, rd


def car(index):
    fd, rd = car_docs(index)
    return build_vehicle(load_hardpoints_dict(fd), load_hardpoints_dict(rd))


def mirror_key(k):
    head, _, rest = k.partition(".")
    if head in SWAP:
        return f"{SWAP[head]}.{rest}"
    return re.sub(r"left|right", lambda m: {"left": "right", "right": "left"}[m.group(0)], k)


def parity(k):
    """−1 for a channel that changes sign under the y-mirror, +1 otherwise."""
    name = k.split(".")[-1]
    odd = bool(re.search(r"(^|_)steer_(deg|mean)|delta_|(^|_)y_|_y$|^suspension_roll", name))
    if name.startswith("roll_camber"):
        odd = True          # camber per roll: an even quantity per an odd variable
    if name.startswith("roll_steer"):
        odd = False         # steer per roll: odd per odd
    if name in ("arb_twist_deg", "arb_torque_Nm", "arb_twist_per_heave_deg_per_mm", "arb_twist_per_roll"):
        odd = True          # θ_L − θ_R changes sign with the mirror
    if re.search(r"_per_(rack|roll)$", name):
        odd = not odd
    return -1.0 if odd else 1.0


def with_bars(vm, k_front=1.0, k_rear=0.5):
    """The car with the generic car's ARB geometry front and rear (bar stiffness N·m/deg at the bar)."""
    d = G.DATA / "examples" / "generic_fs_car" / "dynamics"
    for ax, k in (("front", k_front), ("rear", k_rear)):
        spec = load_arb(d / f"arb_{ax}.yaml")
        vm = vm.with_arb(ax, spec.with_stiffness(BarStiffness(k * 1000.0 * 180.0 / math.pi, "test")))
    return vm


@pytest.mark.parametrize("index", CASES)
def test_mirrored_motion_mirrors_every_channel(index):
    vm = with_bars(car(index))
    rng = np.random.default_rng([G.SEED, 17, index])
    for _ in range(2):
        h, r, p, k = rng.uniform(-8, 8), rng.uniform(-2, 2), rng.uniform(-1, 1), rng.uniform(-8, 8)
        a = pose_channels(solve_motion(vm, VehicleMotion(h, r, p, k)))
        b = pose_channels(solve_motion(vm, VehicleMotion(h, -r, p, -k)))
        assert a and set(map(mirror_key, a)) == set(b)
        bad = [(key, v, b[mirror_key(key)]) for key, v in a.items()
               if parity(key) * v != pytest.approx(b[mirror_key(key)], rel=1e-6, abs=1e-6, nan_ok=True)]
        assert not bad


@pytest.mark.parametrize("index", CASES)
def test_straight_symmetric_car_has_no_lateral_asymmetry(index):
    vm = car(index)
    c = pose_channels(solve_motion(vm, VehicleMotion(4.0, 0.0, 0.5, 0.0)))
    for key, v in c.items():
        if parity(key) < 0 and mirror_key(key) == key:
            assert v == pytest.approx(0.0, abs=1e-7), key
        elif key.startswith(("FL.", "RL.")):
            assert parity(key) * v == pytest.approx(c[mirror_key(key)], rel=1e-7, abs=1e-7, nan_ok=True), key


@pytest.mark.parametrize("index", CASES)
def test_vehicle_channels_do_not_depend_on_frame_units_or_origin(index):
    vm = car(index)
    fd, rd = car_docs(index)
    rng = np.random.default_rng([G.SEED, 19, index])
    fwd, up = G.random_cad_frame(rng)
    units = str(rng.choice(["m", "in"]))
    s = {"m": 1000.0, "in": 25.4}[units]
    o = rng.uniform(-400, 400, 3) / s
    vm2 = build_vehicle(load_hardpoints_dict(G.to_source_frame(fd, fwd, up, units, o)),
                        load_hardpoints_dict(G.to_source_frame(rd, fwd, up, units, o)))
    for mot in (VehicleMotion(5.0, 1.0, -0.5, 4.0), VehicleMotion(-6.0, -1.5, 0.8, -3.0)):
        a, b = pose_channels(solve_motion(vm, mot)), pose_channels(solve_motion(vm2, mot))
        assert set(a) == set(b)
        for key, v in a.items():
            assert b[key] == pytest.approx(v, rel=1e-6, abs=1e-6, nan_ok=True), key


@pytest.mark.parametrize("index", CASES)
def test_stiffer_springs_and_bars_move_the_load_transfer_and_reduce_roll(index):
    vm = car(index)
    prev = None
    for kf in (30.0, 45.0, 60.0):
        rs = roll_stiffness(vm, spring_rates={"front": kf, "rear": 45.0})
        if prev is not None:
            assert rs.roll_gradient_deg_per_g < prev.roll_gradient_deg_per_g
            assert rs.lltd_front_pct > prev.lltd_front_pct
            assert rs.lltd_front_tyres_pct > prev.lltd_front_tyres_pct
            assert rs.roll_gradient_body_ground_deg_per_g < prev.roll_gradient_body_ground_deg_per_g
        prev = rs
    prev = None
    for kr in (30.0, 45.0, 60.0):
        rs = roll_stiffness(vm, spring_rates={"front": 45.0, "rear": kr})
        if prev is not None:
            assert rs.roll_gradient_deg_per_g < prev.roll_gradient_deg_per_g
            assert rs.lltd_front_pct < prev.lltd_front_pct
        prev = rs
    arb = load_arb(G.DATA / "examples" / "generic_fs_car" / "dynamics" / "arb_front.yaml")
    prev = None
    for kb in (0.0, 1.0, 3.0):         # N·m/deg at the bar
        rs = roll_stiffness(vm.with_arb("front", arb.with_stiffness(BarStiffness(kb * 1000.0 * 180.0 / math.pi, "t"))))
        if prev is not None:
            assert rs.k_phi_arb_front_Nmm_per_rad > prev.k_phi_arb_front_Nmm_per_rad
            assert rs.lltd_front_pct > prev.lltd_front_pct
            assert rs.roll_gradient_deg_per_g < prev.roll_gradient_deg_per_g
        # closed form K R_A² T² and the velocity form K (dθ_tw/dφ)² agree to about 1 % (D43)
        assert rs.k_phi_arb_front_velocity_Nmm_per_rad == pytest.approx(rs.k_phi_arb_front_Nmm_per_rad, rel=0.02)
        prev = rs
