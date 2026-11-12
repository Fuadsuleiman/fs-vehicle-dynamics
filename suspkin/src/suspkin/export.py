"""Exports for other tools (phase 3): lap-sim lookup tables and data-logger channel conversions.

Every table comes from one ``suspkin.sweep`` in wheel-centre bump z_W (s01 reference travel) at zero rack, so the
values are the ones the rest of the tool reports. Units are in the column names and in a ``# units:`` header line.

* ``lapsim_<corner>.csv``: camber, toe, motion ratio (and MR²), kinematic roll-centre height (symmetric heave,
  s03) and track at the contact point (2·y_P, symmetric axle; s01 contact point P) against wheel travel.
* ``logger_damper_<corner>.csv``: damper-pot travel (damper compression from static, + = shorter, the MR
  direction of s01/s05) → wheel travel, with a polynomial fit z_W = Σ c_k x^k (the MR inverted); and
  ``logger_rocker_<corner>.csv`` the same for the rocker angle.

Circularity (s11 "Circularity trap on track"): a logger channel converted with this model's MR is not
independent evidence for the model. The warning is written into every export header.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin import __version__

Arr = NDArray[np.float64]

CIRCULARITY_WARNING = ("WARNING: logged wheel travel computed with this MR is not independent evidence for "
                       "validating this model (circularity; see the s11 validation section). Validate against raw "
                       "sensor channels only and document the formula of every derived channel.")


@dataclass
class PolyFit:
    """z = Σ coeffs[k] x^k (ascending powers), fitted by least squares; residuals in the output unit."""

    x_name: str
    y_name: str
    coeffs: list[float]
    rms: float
    max_abs: float
    x_range: tuple[float, float]

    def __call__(self, x: float | Arr) -> float | Arr:
        return np.polynomial.polynomial.polyval(x, self.coeffs)


@dataclass
class ExportResult:
    """Files written and the logger fits."""

    files: dict[str, str] = field(default_factory=dict)
    fits: dict[str, PolyFit] = field(default_factory=dict)
    n_failed: int = 0
    meta: dict[str, Any] = field(default_factory=dict)


def _write(path: Path, header: Sequence[str], cols: dict[str, Arr], units: dict[str, str]) -> None:
    names = list(cols)
    lines = [f"# {h}" for h in header]
    lines.append("# units: " + ", ".join(f"{n}={units[n]}" for n in names))
    lines.append(",".join(names))
    n = len(next(iter(cols.values())))
    for i in range(n):
        lines.append(",".join("NA" if not math.isfinite(float(cols[k][i])) else f"{float(cols[k][i]):.9g}"
                              for k in names))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def fit_poly(x: Arr, y: Arr, deg: int, x_name: str, y_name: str) -> PolyFit:
    """Least-squares polynomial y(x) of degree ``deg`` on the finite samples."""
    m = np.isfinite(x) & np.isfinite(y)
    if not 0 <= deg < int(np.count_nonzero(m)):
        raise ValueError(f"fit degree {deg} needs 0 <= deg < the number of solved rows ({int(np.count_nonzero(m))}); "
                         "widen the bump range or lower --deg")
    c = np.polynomial.polynomial.polyfit(x[m], y[m], deg)
    r = y[m] - np.polynomial.polynomial.polyval(x[m], c)
    return PolyFit(x_name, y_name, [float(v) for v in c], float(np.sqrt(np.mean(r ** 2))), float(np.max(np.abs(r))),
                   (float(np.min(x[m])), float(np.max(x[m]))))


def export_tables(corner: Any, out_dir: str | Path, bump: Sequence[float] = (-30.0, 30.0, 1.0), deg: int = 3,
                  corner_id: str | None = None) -> ExportResult:
    """Write the lap-sim and logger tables of a corner into ``out_dir`` (see the module docstring).

    ``bump`` (start, stop, step) of wheel-centre travel in mm; ``deg`` the polynomial degree of the logger fits.
    Rows that do not solve are written as NA and left out of the fits (counted in ``n_failed``)."""
    from suspkin.sweeps import sweep

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    t = sweep(corner, bump=bump, corner_id=corner_id, anti=False)
    cid = t.meta.get("corner", "corner")
    res = ExportResult(n_failed=sum(1 for s in t.status if not s.ok), meta=dict(t.meta))
    head = [f"suspkin {__version__} export from {t.meta.get('input', '')} (sha256 {t.meta.get('input_sha256', '')})",
            f"corner {cid}, {t.meta.get('conventions', '')}",
            "wheel travel = wheel-centre bump z_W relative to the body (s01), + = up; zero rack (straight ahead)"]
    z = t["bump_mm"]
    lap = {"wheel_travel_mm": z, "camber_deg": t["camber_deg"], "toe_deg": t["toe_deg"],
           "motion_ratio": t["motion_ratio"], "motion_ratio_sq": t["motion_ratio_sq"],
           "roll_centre_height_mm": t["krc_z_mm"], "track_mm": 2.0 * t["cp_y_mm"],
           "half_track_change_mm": t["half_track_change_mm"]}
    units = {"wheel_travel_mm": "mm", "camber_deg": "deg (- = top in)", "toe_deg": "deg (+ = toe-in)",
             "motion_ratio": "- (damper compression / wheel travel)", "motion_ratio_sq": "-",
             "roll_centre_height_mm": "mm (kinematic RC, symmetric heave, s03)",
             "track_mm": "mm (2 y_P, contact point, symmetric axle)", "half_track_change_mm": "mm (+ = outboard)",
             "damper_travel_mm": "mm (+ = compression from static)", "rocker_angle_deg": "deg (right-hand about "
             "RA1->RA2, from design)"}
    f = out / f"lapsim_{cid}.csv"
    _write(f, head + ["lap-sim lookup table; " + CIRCULARITY_WARNING], lap, units)
    res.files["lapsim"] = str(f)
    d0 = math.nan
    if "damper_length_mm" in t.columns:
        # static damper length from the design row; a grid without 0 gets it from its own design solve (np.interp
        # would clamp to the first row: review phase 3 #5)
        t0 = t if np.any(z == 0.0) else sweep(corner, bump=(0.0, 0.0, 1.0), corner_id=corner_id, anti=False)
        d0 = float(t0["damper_length_mm"][int(np.flatnonzero(t0["bump_mm"] == 0.0)[0])])
    if "damper_length_mm" in t.columns and math.isfinite(d0):
        x = d0 - t["damper_length_mm"]
        fit = fit_poly(x, z, deg, "damper_travel_mm", "wheel_travel_mm")
        res.fits["damper"] = fit
        f = out / f"logger_damper_{cid}.csv"
        _write(f, head + [CIRCULARITY_WARNING, _fit_line(fit),
                          "damper-pot channel (damper compression from static) -> wheel travel; inverts the MR"],
               {"damper_travel_mm": x, "wheel_travel_mm": z, "motion_ratio": t["motion_ratio"]},
               {**units, "motion_ratio": "-"})
        res.files["damper"] = str(f)
    if "rocker_angle_deg" in t.columns and np.any(np.isfinite(t["rocker_angle_deg"])):
        x = t["rocker_angle_deg"]
        fit = fit_poly(x, z, deg, "rocker_angle_deg", "wheel_travel_mm")
        res.fits["rocker"] = fit
        f = out / f"logger_rocker_{cid}.csv"
        _write(f, head + [CIRCULARITY_WARNING, _fit_line(fit), "rocker-angle channel -> wheel travel"],
               {"rocker_angle_deg": x, "wheel_travel_mm": z}, units)
        res.files["rocker"] = str(f)
    return res


def _fit_line(fit: PolyFit) -> str:
    terms = " + ".join(f"({c:.9g})*x^{k}" for k, c in enumerate(fit.coeffs))
    return (f"fit: {fit.y_name} = {terms}, x = {fit.x_name}, valid for x in [{fit.x_range[0]:.3f}, "
            f"{fit.x_range[1]:.3f}]; residual RMS {fit.rms:.2e}, max {fit.max_abs:.2e} mm")
