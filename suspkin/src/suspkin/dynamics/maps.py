"""Corner kinematic maps for the dynamics: the suspkin engine's exact corner solution, precomputed on a grid of
wheel-centre bump × rack travel and interpolated smoothly in the time loop.

For each axle the left template (the axle's hardpoint file, s01) is solved on the grid by Algorithm C continuation
(``suspkin.sweeps._follow``: bump at zero rack, then rack at each bump, s06), and every grid point carries the exact
derivatives of ``outputs.pose.solve_pose`` (s07, one LU per point, nothing differenced):

=========  ====================================================================================================
channel    meaning (template frame, SI: m, rad; s = wheel-centre bump z_W in m)
=========  ====================================================================================================
W          wheel centre (body frame, the axle offset added)
W_s        dW/ds, the wheel-centre path direction (≈ +z)
W_ss       d²W/ds² (the path curvature; enters the unsprung acceleration)
a          spin-axis unit vector (outboard on the template)
a_s        da/ds = Ω × a
Om         upright angular velocity per unit bump Ω (rad/m): the locked contact point moves as W_s + Ω × (P − W)
L, L_s     damper length and dL/ds (= −motion ratio)
th, th_s   ARB lever angle θ and dθ/ds (``suspkin.arb.kinematics.lever_state``; 0 without an ARB geometry)
caster     caster angle (rad, for the upright pitch rotation)
camber     camber relative to the body (rad, top outboard +)
toe        toe angle (rad, toe-in +)
=========  ====================================================================================================

Interpolation: cubic Hermite in s with the exact derivative where the engine gives one (W, W_s, a, L, θ) and a
centred difference elsewhere, linear in rack; linear extrapolation beyond the grid (a grid point that did not solve
is filled from its neighbours and reported in ``AxleMap.failed``). The map also keeps every solved hardpoint per grid
point, for the replay of the moving suspension.

Right corners use the left template mirrored in y (M = diag(1, −1, 1), s01): points and polar vectors are M v,
axial vectors (Ω) and the spin axis turned to point left are −M v, and the right corner at rack r is the template at
−r.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import pickle
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]

#: channel name -> (start index, width)
CH: dict[str, tuple[int, int]] = {"W": (0, 3), "W_s": (3, 3), "W_ss": (6, 3), "a": (9, 3), "a_s": (12, 3),
                                  "Om": (15, 3), "L": (18, 1), "L_s": (19, 1), "th": (20, 1), "th_s": (21, 1),
                                  "caster": (22, 1), "camber": (23, 1), "toe": (24, 1)}
NCH = 25
#: channels whose s-derivative is another channel (exact): value -> derivative
EXACT_D = {"W": "W_s", "W_s": "W_ss", "a": "a_s", "L": "L_s", "th": "th_s"}
MAP_VERSION = 4                 # 4: rack lines that never solve are trimmed


@dataclass
class AxleMap:
    """One axle's corner map (left template). ``V``/``D`` are (n_rack, n_s, NCH) values and s-derivatives; ``s``
    (m) and ``rack`` (mm) the grids; ``points`` (n_rack, n_s, n_pts, 3) the solved hardpoints (m, body frame);
    ``point_names``; ``failed`` the grid points filled by extrapolation; ``has_rack``; ``loaded_radius`` (m)."""

    axle: str
    s: Arr
    rack: Arr
    V: Arr
    D: Arr
    points: Arr
    point_names: list[str]
    failed: list[tuple[float, float]] = field(default_factory=list)
    has_rack: bool = False
    loaded_radius: float = 0.23
    has_arb_geometry: bool = False
    source: str = ""

    def channel(self, name: str, ir: int = 0) -> Arr:
        i0, w = CH[name]
        return self.V[ir, :, i0:i0 + w]


def _fill_failed(V: Arr, ok: NDArray[np.bool_]) -> None:
    """Fill grid points that did not solve along s from the nearest solved ones (linear extrapolation)."""
    nr, ns, _ = V.shape
    for j in range(nr):
        good = np.flatnonzero(ok[j])
        if len(good) == 0:
            raise ValueError("no grid point of a rack line solved")
        for i in range(ns):
            if ok[j, i]:
                continue
            if i < good[0]:
                a, b = good[0], good[min(1, len(good) - 1)]
            elif i > good[-1]:
                a, b = good[-1], good[max(len(good) - 2, 0)]
            else:
                lo, hi = good[good < i][-1], good[good > i][0]
                V[j, i] = V[j, lo] + (V[j, hi] - V[j, lo]) * (i - lo) / (hi - lo)
                continue
            V[j, i] = V[j, a] + (V[j, a] - V[j, b]) * ((i - a) / (a - b) if a != b else 0.0)


def build_axle_map(hf: Any, axle: str, offset_mm: Any, s_range_mm: tuple[float, float, float] = (-45.0, 45.0, 2.5),
                   rack_range_mm: tuple[float, float, float] | None = None, arb_spec: Any = None,
                   progress: Callable[[float, str], None] | None = None) -> AxleMap:
    """Solve the axle's left template on the bump × rack grid and build its map (module docstring)."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.model.corner import build_corner
    from suspkin.outputs.pose import solve_pose
    from suspkin.solver.continuation import ContinuationOptions
    from suspkin.status import Status
    from suspkin.sweeps import _follow, _grid

    hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    model = build_corner(hp)
    has_rack = "rack_travel" in model.drivers and rack_range_mm is not None
    bumps = _grid(s_range_mm)
    racks = _grid(rack_range_mm) if has_rack else [0.0]
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    states: dict[tuple[float, float], Any] = {}
    for z in bumps:
        qz = line[z][0]
        if not has_rack:
            states[(0.0, z)] = qz
            continue
        if qz is None:
            for r in racks:
                states[(r, z)] = None
            continue
        for r, v in _follow(model, qz, "rack_travel", racks, {"wheel_centre_z": z}, o).items():
            states[(r, z)] = v[0]
    nr, ns = len(racks), len(bumps)
    V = np.zeros((nr, ns, NCH))
    ok = np.zeros((nr, ns), bool)
    off = np.asarray(offset_mm, float)
    names = list(model.system.all_points(model.q0).keys())
    pts = np.zeros((nr, ns, len(names), 3))
    failed = []
    n_tot = nr * ns
    for j, r in enumerate(racks):
        th_prev = 0.0
        order = sorted(range(ns), key=lambda i: abs(bumps[i]))      # from design outward: ARB branch continuity
        th_by_i: dict[int, float] = {}
        for i in order:
            z = bumps[i]
            if progress is not None and (j * ns + i) % 16 == 0:
                progress((j * ns + i) / n_tot, f"{axle} map: bump {z:+.1f} mm, rack {r:+.1f} mm")
            q = states.get((r, z))
            if q is None:
                failed.append((r, z))
                continue
            trav = {"wheel_centre_z": z}
            if "rack_travel" in model.drivers:
                trav["rack_travel"] = r
            pose = solve_pose(model, q, **trav)
            if not pose.ok:
                failed.append((r, z))
                continue
            w = pose.wheel()
            tw = pose.twist()
            C = np.asarray(w.wheel_centre, float)
            a = np.asarray(w.spin_axis, float)
            om = np.asarray(tw.omega, float)                          # rad/mm
            v_c = tw.velocity_at(C)                                  # mm/mm
            a_c = tw.acceleration_at(C)                              # mm/mm²
            row = np.zeros(NCH)
            row[0:3] = (C + off) * 1e-3
            row[3:6] = v_c
            row[6:9] = a_c * 1e3                                     # 1/m
            row[9:12] = a
            row[12:15] = np.cross(om, a) * 1e3                       # per m
            row[15:18] = om * 1e3                                    # rad/m
            if w.damper_length_mm is not None:
                row[18] = w.damper_length_mm * 1e-3
                row[19] = w.rates.get("damper_length_rate", math.nan)
            if arb_spec is not None:
                prev = th_by_i.get(i - 1 if z > 0 else i + 1, th_prev)
                st = lever_state(arb_spec, model, pose.q, pose.qd["wheel_centre_z"], prev)
                if st.ok:
                    row[20], row[21] = st.theta, st.rate * 1e3          # rad, rad/m
                    th_by_i[i] = st.theta
            row[22] = math.radians(w.caster_deg)
            row[23] = math.radians(w.camber_deg)
            row[24] = math.radians(w.toe_deg)
            if not np.all(np.isfinite(row)):
                failed.append((r, z))
                continue
            V[j, i] = row
            ok[j, i] = True
            P = model.system.all_points(pose.q)
            pts[j, i] = (np.array([P[k] for k in names]) + off) * 1e-3
    # a rack line that never solves (the linkage locks before the stated rack travel) is trimmed, symmetrically so
    # the grid stays centred; the car's rack limit is then the map's (build.py)
    while nr > 1 and (not ok[0].any() or not ok[-1].any()):
        racks = racks[1:-1]
        V, ok, pts = V[1:-1], ok[1:-1], pts[1:-1]
        failed = [f for f in failed if f[0] in racks]
        nr = len(racks)
    _fill_failed(V, ok)
    if not ok.all():
        # extrapolate the points the same way (drawing only)
        flat = pts.reshape(nr, ns, -1)
        _fill_failed(flat, ok)
        pts = flat.reshape(pts.shape)
    s = np.array(bumps) * 1e-3
    D = _derivatives(V, s)
    return AxleMap(axle, s, np.array(racks, float), V, D, pts, names, failed, has_rack, model.loaded_radius * 1e-3,
                   arb_spec is not None, getattr(hf, "source", ""))


def _derivatives(V: Arr, s: Arr) -> Arr:
    D = np.gradient(V, s, axis=1)
    for name, dname in EXACT_D.items():
        i0, w = CH[name]
        j0, _ = CH[dname]
        D[:, :, i0:i0 + w] = V[:, :, j0:j0 + w]
    return D


# ------------------------------------------------------------------------------------------- cache

_FINGERPRINT: str | None = None


def engine_fingerprint() -> str:
    """A short hash of the engine's code: the source of every suspkin module, or, in a frozen build (no .py files),
    the version and the executable's size and time. Cached maps, influence tables, compliance tables and GG-V
    envelopes are kept under it, so a result built by another engine version is never reused."""
    global _FINGERPRINT
    if _FINGERPRINT is None:
        import sys

        import suspkin
        h = hashlib.sha256(suspkin.__version__.encode())
        root = Path(suspkin.__file__).resolve().parent
        files = sorted(root.rglob("*.py"))
        if files and not getattr(sys, "frozen", False):
            for f in files:
                h.update(f.relative_to(root).as_posix().encode())
                h.update(f.read_bytes())
        else:
            st = Path(sys.executable).stat()
            h.update(f"{sys.executable}|{st.st_size}|{st.st_mtime_ns}".encode())
        _FINGERPRINT = h.hexdigest()[:12]
    return _FINGERPRINT


def cache_root() -> Path:
    """``SUSPKIN_CACHE`` (or ``~/.cache/suspkin``) / ``engine-<fingerprint>``; folders of other engine versions are
    removed the first time (best effort), so an update starts from an empty cache."""
    import shutil
    base = Path(os.environ.get("SUSPKIN_CACHE", Path.home() / ".cache" / "suspkin"))
    d = base / f"engine-{engine_fingerprint()}"
    if not d.is_dir():
        d.mkdir(parents=True, exist_ok=True)
        for old in list(base.glob("engine-*")) + [base / "maps", base / "linkloads"]:
            if old != d and old.is_dir():
                shutil.rmtree(old, ignore_errors=True)
    return d


def cache_dir() -> Path:
    d = cache_root() / "maps"
    d.mkdir(parents=True, exist_ok=True)
    return d


def map_key(hf_path: Path, axle: str, offset: Any, s_range: Any, rack_range: Any, arb_doc: Any) -> str:
    h = hashlib.sha256()
    h.update(Path(hf_path).read_bytes())
    h.update(json.dumps([MAP_VERSION, axle, [float(x) for x in offset], list(s_range),
                         list(rack_range) if rack_range else None, arb_doc], sort_keys=True, default=str).encode())
    return h.hexdigest()[:24]


def cached_axle_map(hf_path: Path, axle: str, offset: Any, s_range: Any, rack_range: Any, arb_spec: Any,
                    arb_doc: Any, progress: Callable[[float, str], None] | None = None,
                    use_cache: bool = True) -> AxleMap:
    """``build_axle_map`` with an on-disk cache keyed on the hardpoint file's bytes, the grid and the ARB geometry."""
    from suspkin.model.hardpoints import load_hardpoints
    key = map_key(hf_path, axle, offset, s_range, rack_range, arb_doc)
    f = cache_dir() / f"{key}.pkl"
    if use_cache and f.is_file():
        try:
            with f.open("rb") as fh:
                return pickle.load(fh)
        except Exception:  # noqa: BLE001 - a stale or broken cache entry is rebuilt
            pass
    m = build_axle_map(load_hardpoints(hf_path), axle, offset, s_range, rack_range, arb_spec, progress)
    if use_cache:
        tmp = f.with_suffix(".tmp")
        with tmp.open("wb") as fh:
            pickle.dump(m, fh)
        tmp.replace(f)
    return m


def solved_range(am: AxleMap) -> tuple[float, float]:
    """(s_lo, s_hi) in m: the bump range of solved grid nodes contiguous with the design (s = 0) on every rack line
    of the map; beyond it the map is extrapolated (filled failed nodes, then the end slope past the grid)."""
    zs = np.asarray(am.s, float) * 1e3
    ns = len(zs)
    i0 = int(np.argmin(np.abs(zs)))
    bad = np.zeros((len(am.rack), ns), bool)
    for r, z in am.failed:
        j = int(np.argmin(np.abs(np.asarray(am.rack, float) - r))) if am.has_rack and len(am.rack) > 1 else 0
        bad[j, int(np.argmin(np.abs(zs - z)))] = True
    lo, hi = 0, ns - 1
    for j in range(bad.shape[0]):
        if bad[j, i0]:
            return float(am.s[i0]), float(am.s[i0])
        i = i0
        while i + 1 < ns and not bad[j, i + 1]:
            i += 1
        hi = min(hi, i)
        i = i0
        while i - 1 >= 0 and not bad[j, i - 1]:
            i -= 1
        lo = max(lo, i)
    return float(am.s[lo]), float(am.s[hi])


def failed_points_text(am: AxleMap, limit: int = 6) -> str:
    """The failed grid points of an axle map in words ('' when none)."""
    if not am.failed:
        return ""
    pts = ", ".join(f"(rack {r:+g}, bump {z:+g})" for r, z in am.failed[:limit])
    more = f" and {len(am.failed) - limit} more" if len(am.failed) > limit else ""
    return (f"{am.axle} corner map: {len(am.failed)} grid point(s) did not solve and were filled from their "
            f"neighbours (mm): {pts}{more}")


class MapWatch:
    """Watches a run's wheel travel against the corner maps: one message per corner and direction the first time the
    travel passes the last solved node (``solved_range``). Beyond it the map is not the kinematics: a failed node
    filled from its neighbours, or the end slope continued past the grid (``CarMaps.evaluate``)."""

    NAMES = ("FL", "FR", "RL", "RR")

    def __init__(self, maps: "CarMaps") -> None:
        f, r = solved_range(maps.front), solved_range(maps.rear)
        self.lo = np.array([f[0], f[0], r[0], r[0]])
        self.hi = np.array([f[1], f[1], r[1], r[1]])
        self.grid = (float(maps.s[0]), float(maps.s[-1]))
        self.seen: set[tuple[int, int]] = set()

    def check(self, s: Arr) -> list[str]:
        out = []
        for i in range(4):
            for side, past, lim in ((1, s[i] > self.hi[i] + 1e-9, self.hi[i]), (-1, s[i] < self.lo[i] - 1e-9,
                                                                                 self.lo[i])):
                if past and (i, side) not in self.seen:
                    self.seen.add((i, side))
                    beyond = s[i] > self.grid[1] or s[i] < self.grid[0]
                    out.append(f"{self.NAMES[i]} wheel travel {s[i] * 1e3:+.1f} mm passed the last solved corner-map "
                               f"node ({lim * 1e3:+.1f} mm{', the end of the map grid' if beyond else ''}): the "
                               "kinematics are extrapolated from there (widen the map bump range or fix the geometry)")
        return out


# ------------------------------------------------------------------------------------------- evaluation

class CarMaps:
    """The four corners' maps stacked for vectorised evaluation. Corner order FL, FR, RL, RR; ``side`` +1 left,
    −1 right; ``axle_idx`` 0 front, 1 rear. The right corners' maps are the mirrored templates with the rack grid
    reversed (template rack = −rack), so a corner is indexed by the car's rack travel directly; the cubic Hermite
    pieces are precomputed as polynomial coefficients per grid interval."""

    def __init__(self, front: AxleMap, rear: AxleMap) -> None:
        if not np.allclose(front.s, rear.s):
            raise ValueError("front and rear maps need the same bump grid")
        self.front, self.rear = front, rear
        self.s = front.s
        self.ds = float(front.s[1] - front.s[0])
        self.s0 = float(front.s[0])
        self.ns = len(front.s)
        self.rack = front.rack
        self.nr = len(front.rack)
        self.dr = float(front.rack[1] - front.rack[0]) if self.nr > 1 else 1.0
        self.r0 = float(front.rack[0])
        if self.nr > 1 and not np.allclose(front.rack, -front.rack[::-1]):
            raise ValueError("the rack grid must be symmetric about 0")
        self.axle_idx = np.array([0, 0, 1, 1])
        self.side = np.array([1.0, -1.0, 1.0, -1.0])
        polar = np.array([1.0, -1.0, 1.0])
        axial = np.array([-1.0, 1.0, -1.0])
        mir = np.ones(NCH)
        for name, f in (("W", polar), ("W_s", polar), ("W_ss", polar), ("a", axial), ("a_s", axial), ("Om", axial)):
            i0, _ = CH[name]
            mir[i0:i0 + 3] = f
        V = np.zeros((4, self.nr, self.ns, NCH))
        D = np.zeros_like(V)
        V[0], D[0] = front.V, front.D
        V[1], D[1] = front.V[::-1] * mir, front.D[::-1] * mir
        V[2], D[2] = rear.V[0][None], rear.D[0][None]
        V[3], D[3] = rear.V[0][None] * mir, rear.D[0][None] * mir
        self.V, self.D = V, D
        ds = self.ds
        v0, v1, d0, d1 = V[:, :, :-1], V[:, :, 1:], D[:, :, :-1] * ds, D[:, :, 1:] * ds
        # value(t) = c0 + c1 t + c2 t² + c3 t³ on each interval (cubic Hermite)
        self.CF = np.stack((v0, d0, -3 * v0 - 2 * d0 + 3 * v1 - d1, 2 * v0 + d0 - 2 * v1 + d1), axis=3)
        self._corner = np.arange(4)

    def evaluate(self, s: Arr, rack_mm: float) -> dict[str, Arr]:
        """Corner quantities at bump s (m, shape (4,)) and rack travel (mm, toward +y), in the body frame with the
        right corners mirrored: every vector (4, 3), every scalar (4,)."""
        x = (s - self.s0) / self.ds
        i = np.minimum(np.maximum(x.astype(int) - (x < 0), 0), self.ns - 2)
        t = x - i
        tc = np.minimum(np.maximum(t, 0.0), 1.0)
        tp = np.stack((np.ones(4), tc, tc * tc, tc * tc * tc), axis=1)[:, :, None]
        c = self._corner
        if self.nr > 1:
            y = (rack_mm - self.r0) / self.dr
            j = min(max(int(math.floor(y)), 0), self.nr - 2)
            u = min(max(y - j, 0.0), 1.0)
            jr = np.array([j, j, 0, 0])
            out = (self.CF[c, jr, i] * tp).sum(1)
            if u > 0.0:
                j2 = np.array([j + 1, j + 1, 0, 0])
                out2 = (self.CF[c, j2, i] * tp).sum(1)
                out[:2] = (1.0 - u) * out[:2] + u * out2[:2]
        else:
            jr = np.zeros(4, int)
            out = (self.CF[c, jr, i] * tp).sum(1)
        if (t < 0.0).any() or (t > 1.0).any():
            ext = (np.where(t < 0.0, t, np.where(t > 1.0, t - 1.0, 0.0)) * self.ds)[:, None]
            dend = np.where((t < 0.0)[:, None], self.D[c, jr, i], self.D[c, jr, i + 1])
            out = out + ext * dend
        return {"W": out[:, 0:3], "W_s": out[:, 3:6], "W_ss": out[:, 6:9], "a": out[:, 9:12], "a_s": out[:, 12:15],
                "Om": out[:, 15:18], "L": out[:, 18], "L_s": out[:, 19], "th": out[:, 20], "th_s": out[:, 21],
                "caster": out[:, 22], "camber": out[:, 23], "toe": out[:, 24]}

    def mean_steer(self, rack_mm: float, s: float = 0.0) -> float:
        """Mean road-wheel steer angle (rad, left turn +) of the front axle at rack travel ``rack_mm`` (heading of
        the spin axes: δ = atan2(−a_x, a_y) for the left-pointing axis)."""
        e = self.evaluate(np.full(4, s), rack_mm)
        a = e["a"][:2]
        return float(np.mean(np.arctan2(-a[:, 0], a[:, 1])))

    def corner_points(self, axle: str, s: float, rack_template_mm: float) -> Arr:
        """Hardpoints (n_pts, 3, m, template frame + offset) at bump s (m) and template rack: bilinear in the grid."""
        m = self.front if axle == "front" else self.rear
        x = float(np.clip((s - self.s0) / self.ds, 0, self.ns - 1.000001))
        i = int(x)
        t = x - i
        if m.has_rack and len(m.rack) > 1:
            y = float(np.clip((rack_template_mm - m.rack[0]) / (m.rack[1] - m.rack[0]), 0, len(m.rack) - 1.000001))
            j = int(y)
            u = y - j
        else:
            j, u = 0, 0.0
        jn = min(j + 1, len(m.rack) - 1)
        p = (1 - u) * ((1 - t) * m.points[j, i] + t * m.points[j, i + 1]) + \
            u * ((1 - t) * m.points[jn, i] + t * m.points[jn, i + 1])
        return p
