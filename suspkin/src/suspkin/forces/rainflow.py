"""Rainflow cycle counting (ASTM E1049-85 (2017), §5.4.4 "Rainflow Counting") and cycle histograms, for fatigue
studies of the link loads of a simulation run (``suspkin.dynamics.linkloads``).

Written from the standard's procedure, in numpy (no third-party fatigue package):

1. the load history is reduced to its reversals (peaks and valleys; plateaus and points on a monotonic run are
   dropped; an optional hysteresis ``gate`` removes reversals that do not move the load by more than the gate);
2. the reversals are read one by one onto a stack. With X the range of the two most recent points and Y the range of
   the two before (adjacent), while X ≥ Y: if Y contains the starting point S of the history, Y is counted as a half
   cycle and its first point is discarded (S moves on); otherwise Y is counted as one cycle and both its points are
   discarded;
3. at the end every range left on the stack is counted as a half cycle.

The worked example of the standard (Fig. 6, history −2, 1, −3, 5, −1, 3, −4, 4, −2) gives ranges 3: 0.5, 4: 1.5,
6: 0.5, 8: 1.0, 9: 0.5 cycles (``tests/unit/test_rainflow.py``).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

Arr = NDArray[np.float64]


def reversals(x: ArrayLike, gate: float = 0.0) -> tuple[Arr, NDArray[np.int64]]:
    """(values, indices) of the peaks and valleys of ``x`` (first and last points included). ``gate`` > 0 drops a
    reversal that does not move the load by more than ``gate`` from the previous kept one (hysteresis filter)."""
    a = np.asarray(x, float).ravel()
    if a.size == 0:
        return a.copy(), np.zeros(0, np.int64)
    if not np.all(np.isfinite(a)):
        raise ValueError("rainflow: the load history must be finite")
    keep = np.flatnonzero(np.concatenate(([True], np.diff(a) != 0.0)))         # drop plateau repeats
    v = a[keep]
    if v.size < 3:
        return v, keep.astype(np.int64)
    d = np.sign(np.diff(v))
    turn = np.flatnonzero(d[1:] != d[:-1]) + 1                                  # direction changes
    idx = np.concatenate(([0], turn, [v.size - 1]))
    vals, inds = v[idx], keep[idx].astype(np.int64)
    if gate > 0.0 and vals.size > 2:
        ov, oi = [vals[0]], [inds[0]]
        for val, ind in zip(vals[1:], inds[1:]):
            if len(ov) >= 2 and (val - ov[-1]) * (ov[-1] - ov[-2]) > 0:          # same direction: extend
                ov[-1], oi[-1] = val, ind
            elif abs(val - ov[-1]) > gate:
                ov.append(val)
                oi.append(ind)
        vals, inds = np.asarray(ov), np.asarray(oi, np.int64)
    return vals, inds


@dataclass
class Cycles:
    """Counted cycles: ``range`` (peak to valley, ≥ 0), ``mean``, ``count`` (0.5 or 1.0) and the sample indices of
    each cycle's first and second reversal."""

    range: Arr
    mean: Arr
    count: Arr
    i0: NDArray[np.int64]
    i1: NDArray[np.int64]

    @property
    def total(self) -> float:
        return float(self.count.sum())

    def to_rows(self) -> list[tuple[float, float, float]]:
        return [(float(r), float(m), float(c)) for r, m, c in zip(self.range, self.mean, self.count)]


def rainflow(x: ArrayLike, gate: float = 0.0) -> Cycles:
    """Rainflow-count the load history ``x`` (ASTM E1049 §5.4.4, see the module docstring)."""
    vals, inds = reversals(x, gate)
    rng, mean, cnt, a0, a1 = [], [], [], [], []
    stack: list[int] = []                       # indices into vals
    start = 0                                   # position of S (the history's starting point) in vals, while on stack

    def count(i: int, j: int, c: float) -> None:
        rng.append(abs(vals[j] - vals[i]))
        mean.append(0.5 * (vals[i] + vals[j]))
        cnt.append(c)
        a0.append(inds[i])
        a1.append(inds[j])

    for k in range(len(vals)):
        stack.append(k)
        while len(stack) >= 3:
            X = abs(vals[stack[-1]] - vals[stack[-2]])
            Y = abs(vals[stack[-2]] - vals[stack[-3]])
            if X < Y:
                break
            if stack[-3] == start:              # Y contains S: half cycle, discard its first point, S moves on
                count(stack[-3], stack[-2], 0.5)
                stack.pop(-3)
                start = stack[0]
            else:                               # a full cycle: discard both points of Y
                count(stack[-3], stack[-2], 1.0)
                del stack[-3:-1]
    for i, j in zip(stack[:-1], stack[1:]):     # the residue: half cycles
        count(i, j, 0.5)
    return Cycles(np.asarray(rng, float), np.asarray(mean, float), np.asarray(cnt, float),
                  np.asarray(a0, np.int64), np.asarray(a1, np.int64))


def range_histogram(c: Cycles, bins: int | ArrayLike = 20, max_range: float | None = None) -> tuple[Arr, Arr, Arr]:
    """(edges, cycles per bin, mean of the cycle means per bin) of the cycle ranges. ``bins`` an int (equal bins from
    0 to ``max_range``, default the largest range) or explicit edges."""
    if np.ndim(bins) == 0:
        top = float(max_range if max_range is not None else (c.range.max() if c.range.size else 1.0)) or 1.0
        edges = np.linspace(0.0, top, int(bins) + 1)
    else:
        edges = np.asarray(bins, float)
    which = np.clip(np.searchsorted(edges, c.range, side="right") - 1, 0, len(edges) - 2)
    counts = np.bincount(which, weights=c.count, minlength=len(edges) - 1)[: len(edges) - 1].astype(float)
    msum = np.bincount(which, weights=c.count * c.mean, minlength=len(edges) - 1)[: len(edges) - 1].astype(float)
    means = np.divide(msum, counts, out=np.full_like(msum, np.nan), where=counts > 0)
    return edges, counts, means


def range_mean_matrix(c: Cycles, range_edges: ArrayLike, mean_edges: ArrayLike) -> Arr:
    """Cycles counted into a (range bin × mean bin) matrix (a rainflow matrix for a Goodman-type correction)."""
    re, me = np.asarray(range_edges, float), np.asarray(mean_edges, float)
    i = np.clip(np.searchsorted(re, c.range, side="right") - 1, 0, len(re) - 2)
    j = np.clip(np.searchsorted(me, c.mean, side="right") - 1, 0, len(me) - 2)
    out = np.zeros((len(re) - 1, len(me) - 1))
    np.add.at(out, (i, j), c.count)
    return out


__all__ = ["Cycles", "rainflow", "range_histogram", "range_mean_matrix", "reversals"]
