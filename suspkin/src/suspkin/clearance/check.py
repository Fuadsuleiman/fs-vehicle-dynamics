"""Clearance sweep: every checked pair at every point of a bump × steer grid (``python -m suspkin clearance``).

Poses are solved by the same Algorithm C continuation as ``suspkin.sweep`` (bump at zero rack, then rack at each
bump, so the assembly branch is kept, s06); the primitives are rebuilt from the solved points at each pose
(``scene.build_scene``) and the signed clearance of every pair is computed with the analytic distance functions of
``geometry``. A grid point that does not solve is reported with its status and no clearance (s12: never a stale
point).

Roll: a single corner in a body-fixed rig sees body roll only as wheel travel relative to the body, and every
primitive here is attached to the corner or to the body, so roll adds no pose that the bump axis does not already
cover. Roll is therefore not a separate grid axis (it would matter for parts fixed to the ground or to the other
corner, which are not modelled).
"""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from suspkin import __version__
from suspkin.clearance.geometry import distance
from suspkin.clearance.scene import (Envelope, EnvelopeError, Item, Pair, auto_pairs, build_scene, load_envelope,
                                     resolve_rim, trimmed)
from suspkin.model.corner import CornerModel
from suspkin.solver.continuation import ContinuationOptions
from suspkin.status import Status

Arr = NDArray[np.float64]


@dataclass(frozen=True)
class PairResult:
    """Minimum over the grid for one pair: clearance (mm), required (mm), closest points and the pose."""

    pair: str
    min_mm: float
    required_mm: float
    bump_mm: float
    rack_mm: float
    point_a: Arr
    point_b: Arr

    @property
    def clash(self) -> bool:
        """The primitives overlap somewhere on the grid."""
        return self.min_mm < 0.0

    @property
    def ok(self) -> bool:
        """The clearance meets the required margin everywhere on the grid."""
        return self.min_mm >= self.required_mm


@dataclass
class ClearanceResult:
    """Clearance of every pair over the grid. ``table[pair]`` is an (n_rack × n_bump) array of clearances (NaN
    where the pose did not solve); ``status`` the same shape of ``Status``."""

    bumps: list[float]
    racks: list[float]
    pairs: list[Pair]
    table: dict[str, Arr]
    status: list[list[Status]]
    results: list[PairResult]
    envelope: Envelope
    meta: dict[str, Any] = field(default_factory=dict)
    points: dict[str, list[list[tuple[Arr, Arr] | None]]] = field(default_factory=dict)

    @property
    def rim_checked(self) -> bool:
        """False when the scene has no rim because the car has no wheel spec (``scene.resolve_rim``)."""
        return self.envelope.rim_source != "missing"

    @property
    def clashes(self) -> list[PairResult]:
        """Pairs that overlap at some grid point."""
        return [r for r in self.results if r.clash]

    @property
    def violations(self) -> list[PairResult]:
        """Pairs below their required clearance at some grid point."""
        return [r for r in self.results if not r.ok]

    @property
    def solved(self) -> bool:
        return all(s.ok for row in self.status for s in row)

    def min_map(self) -> Arr:
        """(n_rack × n_bump) minimum clearance over all pairs."""
        out = np.full((len(self.racks), len(self.bumps)), np.nan)
        for p in self.pairs:
            T = self.table[p.name]
            out = np.where(np.isfinite(T) & ~(T >= out), T, out)
        return out

    def to_csv(self, path: str | Path) -> None:
        """Clearance map, one row per grid point: bump, rack, status, minimum, limiting pair, every pair (mm)."""
        names = [p.name for p in self.pairs]
        mm = self.min_map()
        lines = [f"# {k}: {v}" for k, v in self.meta.items()]
        lines += [f"# assumption: {a}" for a in self.envelope.assumptions]
        lines.append("# units: bump_mm=mm, rack_mm=mm, clearance columns = signed clearance in mm (negative = "
                     "overlap)")
        lines.append(",".join(["bump_mm", "rack_mm", "status", "min_clearance_mm", "limiting_pair"] + names))
        for i, r in enumerate(self.racks):
            for j, z in enumerate(self.bumps):
                vals = [self.table[n][i, j] for n in names]
                lim = names[int(np.nanargmin(vals))] if names and np.any(np.isfinite(vals)) else ""
                row = [f"{z:g}", f"{r:g}", self.status[i][j].value, _f(mm[i, j]), lim] + [_f(v) for v in vals]
                lines.append(",".join(row))
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")

    def to_markdown(self, title: str = "") -> str:
        """Report: assumptions, per-pair minimum with location and pose, and the minimum clearance map."""
        L = [f"# Clearance check{': ' + title if title else ''}", ""]
        L += [f"- {k}: {v}" for k, v in self.meta.items()]
        L += ["", "Assumptions (replace with drawings):", ""] + [f"- {a}" for a in self.envelope.assumptions]
        bad = self.violations
        L += ["", f"**{len(self.clashes)} clash(es), {len(bad)} pair(s) below the required clearance** over "
              f"bump {self.bumps[0]:+g} … {self.bumps[-1]:+g} mm × rack {self.racks[0]:+g} … {self.racks[-1]:+g} mm"
              f"{'' if self.solved else ' (some grid points did not solve; see the map)'}.", ""]
        L += ["| pair | min clearance (mm) | required (mm) | verdict | at bump (mm) | at rack (mm) | closest point "
              "on first (x, y, z mm) | on second |", "|---|---|---|---|---|---|---|---|"]
        for r in sorted(self.results, key=lambda r: r.min_mm if math.isfinite(r.min_mm) else math.inf):
            v = "CLASH" if r.clash else ("below required" if not r.ok else "ok")
            L.append(f"| {r.pair} | {r.min_mm:.2f} | {r.required_mm:g} | {v} | {r.bump_mm:+g} | {r.rack_mm:+g} | "
                     f"{_p(r.point_a)} | {_p(r.point_b)} |")
        mm = self.min_map()
        L += ["", "Minimum clearance over all pairs (mm), rows rack, columns bump:", "",
              "| rack \\ bump | " + " | ".join(f"{z:+g}" for z in self.bumps) + " |",
              "|---" * (len(self.bumps) + 1) + "|"]
        for i, r in enumerate(self.racks):
            L.append(f"| {r:+g} | " + " | ".join("n/a" if not math.isfinite(v) else f"{v:.1f}" for v in mm[i]) + " |")
        return "\n".join(L) + "\n"


def _f(x: float) -> str:
    return "NA" if not math.isfinite(float(x)) else f"{float(x):.6f}"


def _p(x: Arr | None) -> str:
    return "—" if x is None else "(" + ", ".join(f"{v:.1f}" for v in x) + ")"


def pair_distances(model: CornerModel, q: Arr, env: Envelope, pairs: Sequence[Pair] | None = None
                   ) -> dict[str, tuple[float, Arr, Arr]]:
    """Signed clearance (mm) and closest points of every pair at coordinates ``q``. The rim is the car's own
    (``scene.resolve_rim``); without a wheel spec there is no rim and a pair naming it raises ``RimNotChecked``
    (review parity F7)."""
    env = resolve_rim(env, getattr(model, "hardpoints", None))
    items = build_scene(model, q, env)
    by = {it.name: it for it in items}
    prs = auto_pairs(model, items, env) if pairs is None else pairs
    out = {}
    for p in prs:
        missing = [n for n in (p.a, p.b) if n not in by]
        if missing:
            raise rim_error(p.name) if "rim" in missing else EnvelopeError(
                f"pair {p.name}: {missing} not in the scene of this corner")
        d = distance(trimmed(by[p.a], p.trim_a), trimmed(by[p.b], p.trim_b))
        out[p.name] = (d.value, d.point_a, d.point_b)
    return out


class RimNotChecked(EnvelopeError):
    """A clearance pair names the rim, but the corner has no wheel spec and the envelope names no rim (D53)."""


def rim_error(pair: str) -> RimNotChecked:
    """The named input error for a rim pair without a rim (review parity F7)."""
    return RimNotChecked(f"pair {pair} needs a rim: the corner has no wheel spec (give wheel.rim_preset or wheel.rim "
                         "in the hardpoint file, or a rim in the envelope file); clearance to the rim is not checked")


def scene_items(model: CornerModel, q: Arr, env: Envelope) -> list[Item]:
    """The primitives at coordinates ``q`` (re-exported for plots and tests)."""
    return build_scene(model, q, env)


def _axis(spec: Sequence[float] | None, default: Sequence[float]) -> list[float]:
    from suspkin.sweeps import _grid

    return _grid(tuple(spec) if spec is not None else tuple(default))


def clearance_sweep(corner: Any, env: Envelope | str | Path | None = None, bump: Sequence[float] | None = None,
                    steer: Sequence[float] | None = None, corner_id: str | None = None,
                    options: ContinuationOptions | None = None, progress: Any = None) -> ClearanceResult:
    """Clearance of every pair over bump × rack travel (mm from design; (start, stop, step) like ``sweep``).

    ``corner``: YAML path, ``HardpointFile``, ``CornerHardpoints`` or ``CornerModel``. ``env``: an ``Envelope``,
    an envelope YAML path, or None for the defaults (all assumptions). Defaults for the grid come from the envelope
    file's ``sweep`` block, else bump −30 … 30 step 5 and, with a rack, rack −30 … 30 step 5 (the Setup sheet's
    ±30 mm). Never raises on a solver failure: a failed grid point carries its status and NaN clearances.
    ``progress(i, n, label)`` (optional) is called once per bump line; an exception it raises propagates.
    """
    from suspkin.model.corner import driver_param  # noqa: F401  (documented dependency)
    from suspkin.sweeps import _follow, _model_of

    model, hf, src = _model_of(corner, corner_id)
    env = env if isinstance(env, Envelope) else load_envelope(env)
    env = resolve_rim(env, model.hardpoints)      # the car's own rim, or none (never a silent generic rim)
    if model.topology_name != "double_wishbone":
        import copy as _copy
        env = _copy.copy(env)
        d = env.diameters
        env.assumptions = list(env.assumptions) + [
            f"{model.topology_name} capsules from its constraints (mm): links {d.get('link')}, arm legs (A-arm) "
            f"{d.get('wishbone')}, trailing arm {d.get('arm')}, strut {d.get('strut')}, damper "
            f"{d.get('damper') or 'not checked'}"]
    rack = "rack_travel" in model.drivers
    bumps = _axis(bump if bump is not None else env.sweep.get("bump"), (-30.0, 30.0, 5.0))
    racks = _axis(steer if steer is not None else env.sweep.get("rack"), (-30.0, 30.0, 5.0)) if rack else [0.0]
    o = options or ContinuationOptions(h0=2.0, h_max=5.0)
    pairs = auto_pairs(model, build_scene(model, model.q0, env), env)
    table = {p.name: np.full((len(racks), len(bumps)), np.nan) for p in pairs}
    pts: dict[str, list[list[Any]]] = {p.name: [[None] * len(bumps) for _ in racks] for p in pairs}
    status = [[Status.OK] * len(bumps) for _ in racks]
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    for j, z in enumerate(bumps):
        if progress is not None:
            progress(j, len(bumps), f"bump {z:g}")
        qz, st, _ = line[z]
        col = {0.0: (qz, st, [])} if (qz is None or not rack) else \
            _follow(model, qz, "rack_travel", racks, {"wheel_centre_z": z}, o)
        for i, r in enumerate(racks):
            q, s, _ = col.get(r, (None, st, []))
            if q is None:
                status[i][j] = s if s is not Status.OK else Status.SUBROUTINE_FAILED
                continue
            for name, (d, pa, pb) in pair_distances(model, q, env, pairs).items():
                table[name][i, j] = d
                pts[name][i][j] = (pa, pb)
    results = []
    for p in pairs:
        T = table[p.name]
        req = env.required_for(p.name, p.a, p.b)
        if np.all(~np.isfinite(T)):
            results.append(PairResult(p.name, math.nan, req, math.nan, math.nan, None, None))  # type: ignore
            continue
        i, j = np.unravel_index(int(np.nanargmin(T)), T.shape)
        pa, pb = pts[p.name][i][j]
        results.append(PairResult(p.name, float(T[i, j]), req, bumps[j], racks[i], pa, pb))
    meta = {"tool": f"suspkin {__version__}", "input": src or "<object>",
            "input_sha256": hashlib.sha256(Path(src).read_bytes()).hexdigest() if src else "",
            "envelope": env.source, "corner": model.hardpoints.corner_id,
            "grid": f"bump {bumps[0]:+g}..{bumps[-1]:+g} ({len(bumps)}), rack {racks[0]:+g}..{racks[-1]:+g} "
                    f"({len(racks)})",
            "conventions": "ISO 8855 reference frame (x fwd, y left, z up), mm, left-wheel template; clearance "
                           "signed, negative = overlap",
            "rim": env.rim_source, "topology": model.topology_name}
    return ClearanceResult(bumps, racks, pairs, table, status, results, env, meta, pts)


def plot_clearance(res: ClearanceResult, png: str) -> str | None:
    """Heat map of the minimum clearance over bump × rack (matplotlib, optional). Returns the path or None."""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    mm = res.min_map()
    fig, ax = plt.subplots(figsize=(7, 5))
    im = ax.pcolormesh(res.bumps, res.racks, mm, shading="nearest", cmap="RdYlGn")
    fig.colorbar(im, ax=ax, label="minimum clearance over all pairs (mm, < 0 = overlap)")
    if np.nanmin(mm) < 0 < np.nanmax(mm):
        ax.contour(res.bumps, res.racks, mm, levels=[0.0], colors="k")
    ax.set_xlabel("wheel-centre bump z_W (mm, + up)")
    ax.set_ylabel("rack travel (mm, + toward +y)")
    ax.set_title(f"{res.meta.get('input', '')} {res.meta.get('corner', '')}")
    fig.tight_layout()
    fig.savefig(png, dpi=120)
    plt.close(fig)
    return png


def clearance_output(env: Envelope, pair: str):  # noqa: ANN201
    """An output function (model, q, params) -> signed clearance of ``pair`` (mm) for ``suspkin.design``."""
    def fn(m: CornerModel, q: Arr, p: Mapping[str, float]) -> float:
        e = resolve_rim(env, m.hardpoints)
        prs = [x for x in auto_pairs(m, build_scene(m, q, e), e) if x.name == pair]
        if not prs:
            raise KeyError(pair)
        return pair_distances(m, q, e, prs)[pair][0]

    return fn
