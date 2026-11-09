"""TC-DIX-09: Dixon's 2-D double wishbone (Table 12.10.2) built as a 3-D corner with pivot axes along x.

The 2-D front view (right wheel, y outward, z up, m) maps onto our left-wheel template with y outward.
A toe link parallel to the lower arm, offset 60 mm in x, keeps the motion planar (the upright cannot
steer), so the 3-D solver must reproduce Dixon's planar numbers. The book's driver is the lower-arm
angle over ±0.005 rad (21 points); the same 21 positions are reached with the LBJ-height driver."""
import math

import numpy as np
from verify_part1 import compare

from suspkin.model import build_corner, load_hardpoints_dict
from suspkin.outputs import wheel_outputs
from suspkin.status import Status


def test_dixon_2d_double_wishbone(part1_cases):
    case = part1_cases["TC-DIX-09"]
    i = case["inputs"]
    D, B = np.array(i["upper_ball_joint_D"]), np.array(i["lower_ball_joint_B"])
    tu, tl = math.radians(i["upper_arm"]["angle_deg"]), math.radians(i["lower_arm"]["angle_deg"])
    Lu, Ll = i["upper_arm"]["length"], i["lower_arm"]["length"]
    C = D - Lu * np.array([math.cos(tu), math.sin(tu)])
    A = B - Ll * np.array([math.cos(tl), math.sin(tl)])
    E0 = np.array(i["contact_point_E0"])

    def p3(x, yz):
        return [x, float(yz[0]), float(yz[1])]
    doc = {"schema": "suspkin.hardpoints/1", "name": "Dixon 12.10 2-D double wishbone as 3-D",
           "conventions": {"frame": "ISO8855", "units": "m", "origin": "Dixon front view: ground, wheel plane"},
           "corners": [{"id": "FL", "side": "left",
                        "topology": {"steering": {"type": "fixed_toe_link"}, "rod": "none", "damper": "none"},
                        "points": {"LF": p3(0.1, A), "LR": p3(-0.1, A), "UF": p3(0.1, C), "UR": p3(-0.1, C),
                                   "LBJ": p3(0.0, B), "UBJ": p3(0.0, D), "TRO": p3(0.06, B), "TRI": p3(0.06, A),
                                   "WC": [0.0, 0.7, 0.3], "SP": [0.0, 0.6, 0.3], "CP": p3(0.0, E0)},
                        "wheel": {"loaded_radius": 0.3}}]}
    corner = load_hardpoints_dict(doc).corners["FL"]
    model = build_corner(corner, drivers=("lower_ball_joint_z",))
    assert model.mobility == 1 and model.input_checks() == []
    z0 = model.design_driver_values["lower_ball_joint_z"]
    phis = np.linspace(-0.005, 0.005, 21)
    dz = [1000.0 * (A[1] + Ll * math.sin(tl + p)) - z0 for p in phis]   # LBJ heights of the book's 21 angles
    res = model.sweep(min(dz), max(dz), stops=dz, lower_ball_joint_z=1.0)
    assert res.status is Status.OK
    rise, scrub, cam = [], [], []
    for s in dz:
        w = wheel_outputs(model, res.at(s).q)
        rise.append(w.contact_locked_rise_mm / 1000.0)
        scrub.append(w.half_track_change_locked_mm / 1000.0)
        cam.append(math.radians(w.camber_deg))
        assert abs(w.toe_deg) < 1e-9          # the toe link keeps the motion planar
    pc, ps = np.polyfit(rise, cam, 2), np.polyfit(rise, scrub, 2)
    out = {"local": {"eps_BScd0": ps[1], "eps_BScd1": 2 * ps[0], "eps_BC1": pc[1], "eps_BC2": pc[0]}}
    fails = compare(case["expected"], out, case["tolerance"])
    assert not fails, fails
