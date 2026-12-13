"""Independent body-coordinate solver for the topology tests (not suspkin code).

A rigid wheel carrier is a rotation vector θ and a translation t about its design wheel centre C0:
x = C0 + t + R(θ)(x0 − C0). Each topology's joints are written directly as scalar equations of the carrier pose
(and of any extra unknowns such as the rack travel), and solved by ``scipy.optimize.least_squares`` stepping from
the design pose. Nothing from suspkin is imported, so a test that compares this with the natural-coordinate model
compares two different formulations and two different solvers."""
from __future__ import annotations

from typing import Callable

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class Carrier:
    """Pose map of a rigid carrier with design points ``pts`` about ``C0``."""

    def __init__(self, pts: dict[str, np.ndarray], C0: np.ndarray) -> None:
        self.pts = {k: np.asarray(v, float) for k, v in pts.items()}
        self.C0 = np.asarray(C0, float)

    def at(self, x: np.ndarray) -> dict[str, np.ndarray]:
        R = Rotation.from_rotvec(x[:3]).as_matrix()
        t = x[3:6]
        return {k: self.C0 + t + R @ (v - self.C0) for k, v in self.pts.items()}


def solve(fun: Callable[[np.ndarray, float], np.ndarray], n: int, targets: list[float], steps: int = 10) -> list[np.ndarray]:
    """Solve fun(x, s) = 0 for each target s (ascending from 0 or descending), stepping from x = 0 at s = 0."""
    out = []
    x = np.zeros(n)
    s_prev = 0.0
    for s in targets:
        for k in range(1, steps + 1):
            si = s_prev + (s - s_prev) * k / steps
            r = least_squares(lambda y: fun(y, si), x, xtol=1e-15, ftol=1e-15, gtol=1e-15, method="lm")
            x = r.x
        assert np.max(np.abs(fun(x, s))) < 1e-9, np.max(np.abs(fun(x, s)))
        out.append(x.copy())
        s_prev = s
    return out


def on_circle(p: np.ndarray, a: np.ndarray, b: np.ndarray, p0: np.ndarray) -> list[float]:
    """p turns about the axis a → b: same axial position and radius as p0."""
    e = (b - a) / np.linalg.norm(b - a)

    def ax(v):
        d = v - a
        return d @ e, np.linalg.norm(d - (d @ e) * e)
    h, r = ax(p)
    h0, r0 = ax(p0)
    return [h - h0, r - r0]


def dist(p: np.ndarray, q: np.ndarray, L: float) -> float:
    return float(np.linalg.norm(p - q) - L)


def line_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Vector from the line a → b to p, projected out (2 independent components used by the caller)."""
    e = (b - a) / np.linalg.norm(b - a)
    d = p - a
    return d - (d @ e) * e
