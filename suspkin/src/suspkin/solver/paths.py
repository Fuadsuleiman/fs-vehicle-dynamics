"""Parameter paths p(s) for Algorithm C: how driver targets (and, for manufactured solutions or
adjustable links, link lengths) vary with the sweep parameter s (s06 Algorithm C; s06 "Manufactured
solutions": the constraint library accepts link lengths that vary with travel).

A path returns *overrides* of the system defaults: ``values(s)`` (mm), ``d1(s)`` = dp/ds and
``d2(s)`` = d²p/ds². Parameters a path does not mention keep their defaults and have zero rates.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Mapping, Protocol

import numpy as np


class ParameterPath(Protocol):
    """p(s) and its first two derivatives, as dicts of parameter name → value."""

    def values(self, s: float) -> dict[str, float]: ...

    def d1(self, s: float) -> dict[str, float]: ...

    def d2(self, s: float) -> dict[str, float]: ...


@dataclass(frozen=True)
class LinearPath:
    """p(s) = base + s · direction. Example: bump sweep ``LinearPath({"drv_wheel_centre_z": z0},
    {"drv_wheel_centre_z": 1.0})`` so that s is the wheel-centre travel z_W in mm."""

    base: Mapping[str, float]
    direction: Mapping[str, float]

    def values(self, s: float) -> dict[str, float]:
        out = dict(self.base)
        for k, v in self.direction.items():
            out[k] = out.get(k, 0.0) + s * v
        return out

    def d1(self, s: float) -> dict[str, float]:
        return dict(self.direction)

    def d2(self, s: float) -> dict[str, float]:
        return {}


@dataclass(frozen=True)
class FunctionPath:
    """p(s) from a function returning a dict. Derivatives: analytic ``df``/``d2f`` if given, else the
    complex step for d1 (exact to round-off when ``f`` accepts complex s, e.g. numpy trigonometry),
    falling back to a central difference, and a central difference of d1 for d2."""

    f: Callable[[complex | float], Mapping[str, complex | float]]
    df: Callable[[float], Mapping[str, float]] | None = None
    d2f: Callable[[float], Mapping[str, float]] | None = None
    h_complex: float = 1e-30
    h_fd: float = 1e-4
    _complex_ok: list[bool] = field(default_factory=list, compare=False, repr=False)

    def values(self, s: float) -> dict[str, float]:
        return {k: float(np.real(v)) for k, v in self.f(s).items()}

    def d1(self, s: float) -> dict[str, float]:
        if self.df is not None:
            return dict(self.df(s))
        if not self._complex_ok or self._complex_ok[0]:
            try:
                fv = self.f(complex(s, self.h_complex))
                out = {k: float(np.imag(v)) / self.h_complex for k, v in fv.items()}
                if not self._complex_ok:
                    self._complex_ok.append(True)
                return out
            except (TypeError, ValueError):
                self._complex_ok.append(False)
        fp, fm = self.f(s + self.h_fd), self.f(s - self.h_fd)
        return {k: float(np.real(fp[k] - fm[k])) / (2.0 * self.h_fd) for k in fp}

    def d2(self, s: float) -> dict[str, float]:
        if self.d2f is not None:
            return dict(self.d2f(s))
        h = self.h_fd
        dp, dm = self.d1(s + h), self.d1(s - h)
        return {k: (dp[k] - dm[k]) / (2.0 * h) for k in dp}
