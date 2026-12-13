"""Validation metrics after Oberkampf & Roy Ch. 12, as adopted in the theory reference s11 ("Comparing the model with
measurements": Routes A, B and C).

A validation metric reports the model - measurement difference in the SRQ's own units with the experimental
uncertainty attached; it contains no accuracy requirement and no pass/fail (s11, O&R p.489-490). Adequacy is a
separate decision against a requirement written down beforehand (``adequacy``).

Published referents give a measured mean and a +-2 sigma band from n repetitions, not the raw repetitions. We take
the band half-width h as 2 s, s the sample standard deviation of one measurement ("+-2 sigma (CI)" with sigma from
the three repetitions), so the Route A 90 % interval on the mean is t_{0.05,n-1} s / sqrt(n) (s11 Route A). If the
authors' sigma were already the standard error of the mean, the interval would be sqrt(n) times wider; ``route_a``
reports both so the reader can see the sensitivity to that reading.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike
from scipy import stats


@dataclass(frozen=True)
class RouteA:
    """Comparison of means (s11 Route A, O&R Eqs 12.17-12.22), absolute form."""

    z: np.ndarray
    error: np.ndarray                 # E~(z) = model - measured mean
    ci: np.ndarray                    # 90 % half-width t s / sqrt(n)
    abs_avg: float                    # |E~|_avg over [z_l, z_u] (trapezoidal)
    ci_avg: float
    abs_max: float
    z_at_max: float
    ci_at_max: float
    n: int
    t: float
    ci_if_sigma_is_sem_avg: float     # CI_avg if the published sigma were the standard error of the mean


@dataclass(frozen=True)
class RouteC:
    """Area metric for a deterministic prediction against interval data (s11 Route C, O&R Eq 12.58; one interval
    per z: the published band)."""

    d: np.ndarray
    d_avg: float
    d_max: float
    z_at_max: float
    fraction_inside: float


def _avg(z: np.ndarray, y: np.ndarray) -> float:
    o = np.argsort(z)
    z, y = z[o], y[o]
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(z)) / (z[-1] - z[0]))


def route_a(z: ArrayLike, model: ArrayLike, mean: ArrayLike, half_width_2sigma: ArrayLike, n: int = 3,
            confidence: float = 0.90) -> RouteA:
    """s11 Route A with s(z) = half_width / 2 (module docstring). Units are the SRQ's."""
    z, m, e, h = (np.asarray(a, float) for a in (z, model, mean, half_width_2sigma))
    t = float(stats.t.ppf(1.0 - (1.0 - confidence) / 2.0, n - 1))
    s = h / 2.0
    E = m - e
    ci = t * s / math.sqrt(n)
    k = int(np.argmax(np.abs(E)))
    return RouteA(z, E, ci, _avg(z, np.abs(E)), _avg(z, ci), float(abs(E[k])), float(z[k]), float(ci[k]), n, t,
                  _avg(z, t * s))


def route_c(z: ArrayLike, model: ArrayLike, lower: ArrayLike, upper: ArrayLike) -> RouteC:
    """s11 Route C closed form with a deterministic model (gamma_L = gamma_R = model) and one interval datum per z:
    d(z) = max(0, lower - model, model - upper). d = 0 means no evidence of mismatch at z, never evidence of match."""
    z, m, lo, up = (np.asarray(a, float) for a in (z, model, lower, upper))
    d = np.maximum(0.0, np.maximum(lo - m, m - up))
    k = int(np.argmax(d))
    return RouteC(d, _avg(z, d), float(d[k]), float(z[k]), float(np.mean(d == 0.0)))


def adequacy(error: float, ci: float, requirement: float) -> str:
    """s11 decision rule for an interval E~ +- ci against an accuracy requirement +-A set beforehand."""
    lo, hi = error - ci, error + ci
    if -requirement <= lo and hi <= requirement:
        return "adequate"
    if hi < -requirement or lo > requirement:
        return "inadequate"
    return "inconclusive"
