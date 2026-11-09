"""Closed-form sphere intersections (s06 oracle; TC-BLU-04, Blundell §2.3.1)."""
import numpy as np
from verify_part1 import compare

from suspkin.geometry import points2shp, points3s
from suspkin.status import Status


def test_blundell_three_point_method(part2_cases):
    """TC-BLU-04: both roots of the three-point method (Dixon Points3S), mirror images about plane ABC."""
    case = part2_cases["TC-BLU-04"]
    i = case["inputs"]
    L = i["lengths"]
    res = points3s(i["A"], i["B"], i["C"], L["DA"], L["DB"], L["DC"])
    assert res.status is Status.OK and len(res.roots) == 2
    r1 = max(res.roots, key=lambda r: r[1])   # the book picks root 1 by D_y
    r2 = min(res.roots, key=lambda r: r[1])
    assert not compare(case["expected"], {"root1": r1, "root2": r2}, case["tolerance"])
    for r in res.roots:
        np.testing.assert_allclose([np.linalg.norm(r - np.array(i[k])) for k in "ABC"],
                                   [L["DA"], L["DB"], L["DC"]], atol=1e-9)


def test_points3s_no_solution_and_collinear():
    assert points3s([0, 0, 0], [10, 0, 0], [0, 10, 0], 1.0, 1.0, 1.0).status is Status.NO_SOLUTION
    assert points3s([0, 0, 0], [10, 0, 0], [20, 0, 0], 5.0, 5.0, 15.0).status is Status.COLLINEAR_POINTS


def test_points2shp_roots_on_plane():
    p1, p2 = np.array([120.0, 220, 110]), np.array([-130.0, 230, 100])
    target = np.array([0.0, 560, 120])
    r1, r2 = np.linalg.norm(target - p1), np.linalg.norm(target - p2)
    res = points2shp(p1, p2, r1, r2, 120.0)
    assert res.status is Status.OK
    best = max(res.roots, key=lambda r: r[1])   # outboard root, left wheel
    np.testing.assert_allclose(best, target, atol=1e-9)
    assert points2shp(p1, p2, 10.0, 10.0, 500.0).status is Status.NO_SOLUTION
