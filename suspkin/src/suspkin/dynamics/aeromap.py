"""Aero maps for the full-vehicle model: downforce (ClA), drag (CdA) and the centre of pressure as tables over the
front and rear ride heights, interpolated smoothly and applied at the live ride heights.

Setup (``aero`` section; every map value is the user's or an example's, the constant coefficients stay the default)::

    aero:
      ClA_m2: 3.0                        # constant coefficients: used when there is no map
      CdA_m2: 1.2
      front_split: 0.45
      map:                               # or map: path/to/aero_map.yaml (the same keys)
        design_ride_height_mm: [30, 40]  # front, rear ride height at the design pose (where the map is read at rest)
        front_ride_height_mm: [10, 20, 30, 40, 50]
        rear_ride_height_mm: [20, 30, 40, 50, 60]
        ClA: [[...], ...]                # rows: front ride height, columns: rear ride height (m²)
        CdA: [[...], ...]                # m²
        balance_front: [[...], ...]      # share of the downforce on the front axle, or
        cop_x_mm: [[...], ...]           # centre of pressure behind the front axle line (mm)

Pitch is the difference of the two ride heights over the wheelbase, so a front × rear table holds the pitch
sensitivity too (the ``aero_pitch`` channel reports it).

Interpolation: cubic Hermite in both directions with Catmull-Rom slopes (C1 continuous, exact on the nodes and for
any table that is linear in each direction), clamped to the table edges (the value at the edge is held, no
extrapolation). Every table point is used as given; no smoothing.

Application: the downforce D = ½ρ ClA V² acts at the centre of pressure, applied as the two equivalent forces at the
front and rear axle lines (D × balance and D × (1 − balance)); drag ½ρ CdA V² at ``drag_height_mm``. The ride
heights are the live heights of the body's axle-line points above the road under them (design value plus the change),
so a rough road, a kerb or a 4-post rig moves the aero load too.

A map with constant tables is the constant-coefficient model exactly (same arithmetic; ``validation_vehicle.aero_case``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.elements import Aero

Arr = NDArray[np.float64]


class AeroMapError(ValueError):
    """A bad aero map (user-facing)."""


def _slopes(v: Arr, x: Arr, axis: int) -> Arr:
    """Catmull-Rom (centred finite-difference) slopes along ``axis``, one-sided at the ends."""
    if v.shape[axis] < 2:
        return np.zeros_like(v)
    return np.gradient(v, x, axis=axis, edge_order=1)


def _herm(a: Arr, b: Arr, da: Arr, db: Arr, t: float, h: float) -> Arr:
    """Cubic Hermite between values a, b with slopes da, db over an interval of length h, at t in [0, 1]."""
    return a + (t * t * (3.0 - 2.0 * t)) * (b - a) + h * ((t * (1.0 - t) ** 2) * da - (t * t * (1.0 - t)) * db)


@dataclass
class Table2D:
    """A smooth table z(u, w) on a rectilinear grid (bicubic Hermite with Catmull-Rom slopes, clamped). Several
    stacked tables share the grid: ``z`` is (n_u, n_w, k)."""

    u: Arr
    w: Arr
    z: Arr

    def __post_init__(self) -> None:
        u, w, z = self.u, self.w, self.z
        zu = _slopes(z, u, 0)
        zw = _slopes(z, w, 1)
        zuw = _slopes(zu, w, 1)
        self._d = (z, zu, zw, zuw)

    def __call__(self, uu: float, ww: float) -> Arr:
        u, w = self.u, self.w
        z, zu, zw, zuw = self._d
        uu = min(max(uu, float(u[0])), float(u[-1]))
        ww = min(max(ww, float(w[0])), float(w[-1]))
        if len(u) == 1 and len(w) == 1:
            return z[0, 0].copy()
        i = 0 if len(u) == 1 else min(int(np.searchsorted(u, uu, side="right")) - 1, len(u) - 2)
        j = 0 if len(w) == 1 else min(int(np.searchsorted(w, ww, side="right")) - 1, len(w) - 2)
        i, j = max(i, 0), max(j, 0)
        i1 = i if len(u) == 1 else i + 1
        j1 = j if len(w) == 1 else j + 1
        hu = float(u[i1] - u[i]) or 1.0
        hw = float(w[j1] - w[j]) or 1.0
        t = (uu - float(u[i])) / hu if len(u) > 1 else 0.0
        s = (ww - float(w[j])) / hw if len(w) > 1 else 0.0
        # cubic Hermite along u at the two w nodes (values and w-slopes), then along w; written as a base value plus
        # increments so a constant table returns its value exactly
        vj = _herm(z[i, j], z[i1, j], zu[i, j], zu[i1, j], t, hu)
        vj1 = _herm(z[i, j1], z[i1, j1], zu[i, j1], zu[i1, j1], t, hu)
        sj = _herm(zw[i, j], zw[i1, j], zuw[i, j], zuw[i1, j], t, hu)
        sj1 = _herm(zw[i, j1], zw[i1, j1], zuw[i, j1], zuw[i1, j1], t, hu)
        return _herm(vj, vj1, sj, sj1, s, hw)


@dataclass
class AeroMap(Aero):
    """``Aero`` with ClA, CdA and the front balance from a ride-height map (module docstring). ``forces`` keeps the
    ``Aero`` interface: (front downforce, rear downforce, drag) at the axle lines."""

    table: Table2D | None = None
    rh_design: tuple[float, float] = (0.03, 0.04)       # m
    wheelbase: float = 1.53
    source: str = ""
    last: dict[str, float] = field(default_factory=dict)

    def coefficients(self, rh_front: float, rh_rear: float) -> tuple[float, float, float]:
        """(ClA, CdA, front balance) at absolute ride heights (m)."""
        if self.table is None:
            return self.ClA, self.CdA, self.front_split
        v = self.table(rh_front * 1e3, rh_rear * 1e3)
        return float(v[0]), float(v[1]), float(v[2])

    def forces(self, vx: float, dh_front: float = 0.0, dh_rear: float = 0.0) -> tuple[float, float, float]:
        q = 0.5 * self.rho * vx * abs(vx)
        rf, rr = self.rh_design[0] + dh_front, self.rh_design[1] + dh_rear
        cl, cd, bal = self.coefficients(rf, rr)
        down = q * cl
        self.last = {"ClA": cl, "CdA": cd, "balance": bal, "rh_front": rf, "rh_rear": rr}
        return down * bal, down * (1.0 - bal), q * cd


def _num_list(v: Any, name: str) -> Arr:
    try:
        a = np.asarray(v, float)
    except (TypeError, ValueError) as exc:
        raise AeroMapError(f"aero.map.{name} must be a list of numbers") from exc
    if a.ndim != 1 or len(a) < 1 or not np.all(np.isfinite(a)) or np.any(np.diff(a) <= 0):
        raise AeroMapError(f"aero.map.{name} must be a strictly increasing list of numbers (mm)")
    return a


def parse_map(doc: Mapping[str, Any], wheelbase_m: float, source: str = "aero.map") -> dict[str, Any]:
    """Validate a map document; returns {u, w, z (n_u, n_w, 3), rh_design (m, m)}."""
    if not isinstance(doc, Mapping):
        raise AeroMapError(f"{source} must be a mapping or a file path")
    u = _num_list(doc.get("front_ride_height_mm"), "front_ride_height_mm")
    w = _num_list(doc.get("rear_ride_height_mm"), "rear_ride_height_mm")

    def tab(key: str) -> Arr:
        v = doc.get(key)
        a = np.asarray(v, float) if v is not None else None
        if a is None or a.shape != (len(u), len(w)) or not np.all(np.isfinite(a)):
            raise AeroMapError(f"{source}.{key} must be a {len(u)} × {len(w)} table (rows front ride height, "
                               f"columns rear ride height)")
        return a
    cl, cd = tab("ClA"), tab("CdA")
    if doc.get("balance_front") is not None:
        bal = tab("balance_front")
    elif doc.get("cop_x_mm") is not None:
        bal = 1.0 - tab("cop_x_mm") * 1e-3 / wheelbase_m
    else:
        raise AeroMapError(f"{source} needs balance_front or cop_x_mm")
    if np.any(cl < 0) or np.any(cd < 0):
        raise AeroMapError(f"{source}: ClA and CdA must be >= 0")
    rh = doc.get("design_ride_height_mm")
    if not (isinstance(rh, (list, tuple)) and len(rh) == 2):
        raise AeroMapError(f"{source}.design_ride_height_mm must be [front, rear] (mm)")
    return {"u": u, "w": w, "z": np.stack((cl, cd, bal), axis=2), "rh_design": (float(rh[0]) * 1e-3,
                                                                              float(rh[1]) * 1e-3)}


def load_map_doc(value: Any, base_dir: Path) -> tuple[Mapping[str, Any] | None, str]:
    """The map document of ``aero.map`` (inline mapping or a YAML file path) and where it came from."""
    if value in (None, "", {}):
        return None, ""
    if isinstance(value, Mapping):
        return value, "setup"
    import yaml
    p = Path(str(value)).expanduser()
    p = p if p.is_absolute() else (base_dir / p).resolve()
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except OSError as exc:
        raise AeroMapError(f"aero.map: cannot read {p} ({exc})") from exc
    if isinstance(doc, Mapping) and "map" in doc and isinstance(doc["map"], Mapping):
        doc = doc["map"]
    return doc, str(p)


def build_aero(setup: Any, base: Aero, wheelbase_m: float) -> Aero:
    """The ``Aero`` of a setup: ``base`` (constant coefficients) unless ``aero.map`` is set, else an ``AeroMap``."""
    try:
        raw = setup.get("aero.map")
    except KeyError:
        raw = None
    doc, src = load_map_doc(raw, Path(setup.base_dir))
    if doc is None:
        return base
    m = parse_map(doc, wheelbase_m)
    return AeroMap(base.ClA, base.CdA, base.front_split, base.rho, base.drag_height, base.rh_front, base.scale_front,
                   base.rh_rear, base.scale_rear, Table2D(m["u"], m["w"], m["z"]), m["rh_design"], wheelbase_m, src)


def constant_map(ClA: float, CdA: float, split: float, rh_design_mm: tuple[float, float] = (30.0, 40.0)) -> dict:
    """A map document with constant tables (the validation of the map against the constant model)."""
    u, w = [10.0, 30.0, 50.0], [20.0, 40.0, 60.0]
    return {"design_ride_height_mm": list(rh_design_mm), "front_ride_height_mm": u, "rear_ride_height_mm": w,
            "ClA": [[ClA] * 3] * 3, "CdA": [[CdA] * 3] * 3, "balance_front": [[split] * 3] * 3}


def summary(aero: Aero) -> dict[str, Any]:
    if isinstance(aero, AeroMap) and aero.table is not None:
        t = aero.table
        return {"kind": "map", "source": aero.source, "points": [len(t.u), len(t.w)],
                "front_mm": [float(t.u[0]), float(t.u[-1])], "rear_mm": [float(t.w[0]), float(t.w[-1])],
                "ClA_range": [float(t.z[:, :, 0].min()), float(t.z[:, :, 0].max())],
                "design_ride_height_mm": [aero.rh_design[0] * 1e3, aero.rh_design[1] * 1e3]}
    return {"kind": "constant", "ClA": aero.ClA, "CdA": aero.CdA, "front_split": aero.front_split}


__all__ = ["AeroMap", "AeroMapError", "Table2D", "build_aero", "constant_map", "parse_map", "summary"]
_ = math
