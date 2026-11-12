"""Road surfaces under each wheel: a height profile along the track, a cambered (cross-sloped) road, single bumps and
kerbs at chosen distances, and ISO 8608 random roughness (classes A to H, seeded), on any track.

A road is a list of features in track coordinates: the arc length s along the centreline (m) and the lateral offset
l from it (m, left +). Each wheel's (s, l) comes from projecting the car's centre on the centreline and adding the
wheel's offset along and across the local heading, so the features follow a curved track. The surface height is the
sum of the features; its gradient is returned in world axes for the tyre contact normal.

Features (``road:`` list of a track spec or a setup-independent road file)::

    - {kind: profile, s_m: [0, 20, 40], z_mm: [0, 15, 0]}                  # height against distance, full width
    - {kind: camber, from_m: 10, to_m: 60, slope_pct: 2.0, ramp_m: 5}      # cross slope, + = left side higher
    - {kind: bump, at_m: 30, height_mm: 30, length_m: 0.5, side: left}     # (1 − cos) bump; side left|right|both
    - {kind: kerb, at_m: 45, height_mm: 40, length_m: 2.0, ramp_m: 0.05, from_l_m: 0.4, to_l_m: 1.2}
    - {kind: iso8608, class: C, seed: 1, from_m: 0, to_m: 200}            # random roughness, left and right tracks

ISO 8608 (2016): displacement PSD G_d(n) = G_d(n0) (n/n0)^−w, n0 = 0.1 cycles/m, waviness w = 2, class
geometric means G_d(n0) = 16, 64, 256, 1024, 4096, 16384, 65536, 262144 × 10⁻⁶ m³ for A to H. The profile is the
standard's harmonic sum h(x) = Σ √(2 G_d(n_i) Δn) cos(2π n_i x + φ_i), n_i = i Δn over 0.011 to 2.83 cycles/m (the
classification band), Δn = 1 / (record length), phases φ_i uniform from the seed: built by an inverse FFT on a 0.05 m
grid and read by linear interpolation. The left and right wheel tracks are independent records (different phases);
between them the height is blended linearly in l (|l| < 0.5 m), beyond they hold their own track.
"""
from __future__ import annotations

import math
from array import array
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]
ISO_CLASSES = {c: 16e-6 * 4 ** k for k, c in enumerate("ABCDEFGH")}
ISO_N0 = 0.1
ISO_BAND = (0.011, 2.83)
KINDS = ("profile", "camber", "bump", "kerb", "iso8608")
#: the longest ISO 8608 record (m): a road is generated on a power-of-two grid of 0.05 m, so 20 km is 2^19 points
#: (about 17 MB with its gradient); longer requests are refused (RoadError) rather than exhausting the memory
ISO_MAX_LENGTH_M = 20000.0


class RoadError(ValueError):
    """A bad road feature (user-facing)."""


def iso8608_profile(iso_class: str, seed: int, length_m: float, ds: float = 0.05, n_tracks: int = 2,
                    band: tuple[float, float] = ISO_BAND, waviness: float = 2.0) -> tuple[Arr, Arr]:
    """(x grid (m), heights (n_tracks, n) m) of ISO 8608 random roads (module docstring), deterministic per seed."""
    c = str(iso_class).upper()
    if c not in ISO_CLASSES:
        raise RoadError(f"ISO 8608 class must be one of {', '.join(ISO_CLASSES)}, got {iso_class!r}")
    Gd = ISO_CLASSES[c]
    if not (math.isfinite(length_m) and length_m <= ISO_MAX_LENGTH_M + 100.0) or not ds > 0:
        raise RoadError(f"ISO 8608 road: the record length must be at most {ISO_MAX_LENGTH_M / 1e3:g} km, "
                        f"got {length_m:g} m")
    n = int(2 ** math.ceil(math.log2(max(length_m, 10.0) / ds)))
    L = n * ds
    dn = 1.0 / L
    k = np.arange(n // 2 + 1)
    nn = k * dn
    G = np.zeros_like(nn)
    on = (nn >= band[0]) & (nn <= band[1])
    G[on] = Gd * (nn[on] / ISO_N0) ** (-waviness)
    amp = np.sqrt(2.0 * G * dn)
    rng = np.random.default_rng(int(seed))
    out = np.zeros((n_tracks, n))
    for t in range(n_tracks):
        ph = rng.uniform(0.0, 2.0 * math.pi, len(nn))
        # h(x_m) = Σ a_k cos(2π k m / n + φ_k) = Re Σ (a_k e^{iφ_k}) e^{2πi k m / n}: irfft with the n/2 factor
        spec = amp * np.exp(1j * ph) * (n / 2.0)
        spec[0] = 0.0
        out[t] = np.fft.irfft(spec, n)
    return np.arange(n) * ds, out


def psd_welch(x: Arr, z: Arr, seg_m: float = 100.0) -> tuple[Arr, Arr]:
    """One-sided displacement PSD G_d(n) (m³) of a profile z on a uniform grid x (Welch, Hann, 50 % overlap)."""
    from scipy.signal import welch
    ds = float(x[1] - x[0])
    f, P = welch(z, fs=1.0 / ds, window="hann", nperseg=int(seg_m / ds), noverlap=int(seg_m / ds) // 2,
                 detrend="constant", scaling="density")
    return f, P


def fit_class(n: Arr, G: Arr, band: tuple[float, float] = (0.05, 2.0)) -> dict[str, float]:
    """Least-squares fit of log G = log G0 − w log(n/n0) over ``band``: G_d(n0), the waviness w, and G_d(n0) with
    w fixed at 2 (the ISO classification); the nearest class."""
    m = (n >= band[0]) & (n <= band[1]) & (G > 0)
    X = np.log(n[m] / ISO_N0)
    Y = np.log(G[m])
    A = np.vstack((np.ones_like(X), -X)).T
    c, *_ = np.linalg.lstsq(A, Y, rcond=None)
    g2 = float(np.exp(np.mean(Y + 2.0 * X)))
    cls = min(ISO_CLASSES, key=lambda k: abs(math.log(ISO_CLASSES[k] / g2)))
    return {"Gd_n0": float(np.exp(c[0])), "waviness": float(c[1]), "Gd_n0_w2": g2, "class": cls}


@dataclass
class Feature:
    """One road feature (module docstring); ``z(s, l)`` returns (height, dz/ds, dz/dl) in m."""

    kind: str
    p: dict[str, Any]
    _tab: Any = None
    _c: Any = None
    _sl: float = 0.0
    _ds: float = 0.05
    _lists: Any = None
    #: the arc-length span outside which the feature is zero (fast path)
    lo: float = -math.inf
    hi: float = math.inf

    def z(self, s: Arr, l: Arr, half_track: float) -> tuple[Arr, Arr, Arr] | None:
        """(z, dz/ds, dz/dl) at the points (s, l), or None where the feature is zero at every point."""
        if self.kind != "profile" and (float(np.max(s)) < self.lo or float(np.min(s)) > self.hi):
            return None
        out = [self.z1(a, b, half_track) for a, b in zip(np.asarray(s, float).tolist(), np.asarray(l, float).tolist())]
        z, g, d = zip(*out)
        return np.array(z), np.array(g), np.array(d)

    def z1(self, s: float, l: float, ht: float) -> tuple[float, float, float]:
        """One point: (z, dz/ds, dz/dl) in m (plain floats: the time loop reads four to six points per step)."""
        k, p = self.kind, self.p
        if k == "profile":
            ss, zz, dz = self._tab
            return float(np.interp(s, ss, zz)), float(np.interp(s, ss, dz)), 0.0
        if s < self.lo or s > self.hi:
            return 0.0, 0.0, 0.0
        if k == "camber":
            a, b, ramp = self._c
            sl = self._sl
            if ramp > 0:
                w = min(max(min((s - a) / ramp + 1.0, (b - s) / ramp + 1.0), 0.0), 1.0)
                dw = 1.0 / ramp if (a - ramp < s < a) else (-1.0 / ramp if (b < s < b + ramp) else 0.0)
            else:
                w, dw = (1.0 if a <= s <= b else 0.0), 0.0
            return sl * l * w, sl * l * dw, sl * w
        if k == "bump":
            x0, h, L = self._c
            if not self._on(l):
                return 0.0, 0.0, 0.0
            u = (s - x0) / L
            return (0.5 * h * (1 - math.cos(2 * math.pi * u)), 0.5 * h * 2 * math.pi / L * math.sin(2 * math.pi * u),
                    0.0)
        if k == "kerb":
            x0, h, L, r = self._c
            if not self._on(l):
                return 0.0, 0.0, 0.0
            up = min(max((s - x0) / r, 0.0), 1.0)
            dn = min(max((s - x0 - L) / r, 0.0), 1.0)
            g = (h / r if x0 < s < x0 + r else 0.0) - (h / r if x0 + L < s < x0 + L + r else 0.0)
            return h * (up - dn), g, 0.0
        if k == "iso8608":
            H0, H1, D0, D1 = self._lists
            u = min(max((s - self.lo) / self._ds, 0.0), len(H0) - 1.000001)
            i = int(u)
            f = u - i
            zl = H0[i] + f * (H0[i + 1] - H0[i])
            zr = H1[i] + f * (H1[i + 1] - H1[i])
            gl = D0[i] + f * (D0[i + 1] - D0[i])
            gr = D1[i] + f * (D1[i + 1] - D1[i])
            ht = max(ht, 0.1)
            wl = min(max(0.5 + 0.5 * l / ht, 0.0), 1.0)             # 1 on the left wheel track and beyond
            dl = (zl - zr) / (2 * ht) if abs(l) < ht else 0.0
            return float(wl * zl + (1 - wl) * zr), float(wl * gl + (1 - wl) * gr), float(dl)
        raise RoadError(f"unknown road feature '{k}'")

    def _on(self, l: float) -> bool:
        p = self.p
        if "from_l_m" in p or "to_l_m" in p:
            return float(p.get("from_l_m", -1e9)) <= l <= float(p.get("to_l_m", 1e9))
        side = str(p.get("side", "both"))
        return l > 0 if side == "left" else (l < 0 if side == "right" else True)


def make_feature(d: Mapping[str, Any]) -> Feature:
    """Validate one feature mapping (module docstring)."""
    if not isinstance(d, Mapping) or d.get("kind") not in KINDS:
        raise RoadError(f"a road feature needs kind: one of {', '.join(KINDS)}")
    k, p = str(d["kind"]), {kk: v for kk, v in d.items() if kk != "kind"}

    def num(key: str, default: float | None = None, pos: bool = False) -> float:
        v = p.get(key, default)
        try:
            x = float(v)
        except (TypeError, ValueError) as exc:
            raise RoadError(f"road {k}: {key} must be a number") from exc
        if not math.isfinite(x) or (pos and x <= 0):
            raise RoadError(f"road {k}: {key} must be {'> 0' if pos else 'finite'}")
        return x
    f = Feature(k, p)
    if k == "profile":
        ss, zz = np.asarray(p.get("s_m", []), float), np.asarray(p.get("z_mm", []), float) * 1e-3
        if len(ss) < 2 or len(ss) != len(zz) or np.any(np.diff(ss) <= 0):
            raise RoadError("road profile: s_m (increasing) and z_mm need the same length, at least 2 points")
        f._tab = (ss, zz, np.gradient(zz, ss))
    elif k == "camber":
        num("slope_pct")
        if abs(float(p.get("slope_pct", 0))) > 30:
            raise RoadError("road camber: slope_pct must be within ±30 %")
        r = float(p.get("ramp_m", 0.0))
        f.lo, f.hi = float(p.get("from_m", 0.0)) - r, float(p.get("to_m", 1e9)) + r
        f._c = (float(p.get("from_m", 0.0)), float(p.get("to_m", 1e9)), r)
        f._sl = float(p.get("slope_pct", 0.0)) / 100.0
    elif k == "bump":
        x0, h, L = num("at_m"), num("height_mm", 30.0), num("length_m", 0.5, pos=True)
        f.lo, f.hi = x0, x0 + L
        f._c = (x0, h * 1e-3, L)
    elif k == "kerb":
        x0, h, L = num("at_m"), num("height_mm", 40.0), num("length_m", 2.0, pos=True)
        r = max(float(p.get("ramp_m", 0.05)), 1e-3)
        f.lo, f.hi = x0, x0 + L + r
        f._c = (x0, h * 1e-3, L, r)
    elif k == "iso8608":
        a = num("from_m", 0.0)
        b = num("to_m", a + 200.0)
        f.lo, f.hi = a, b
        if b <= a:
            raise RoadError("road iso8608: to_m must be beyond from_m")
        if b - a > ISO_MAX_LENGTH_M:
            raise RoadError(f"road iso8608: from_m to to_m must span at most {ISO_MAX_LENGTH_M / 1e3:g} km "
                            f"(got {(b - a) / 1e3:g} km)")
        xg, H = iso8608_profile(str(p.get("class", "C")), int(p.get("seed", 1)), b - a + 2.0)
        f._tab = (xg, H, np.gradient(H, float(xg[1] - xg[0]), axis=1))
        f._ds = float(xg[1] - xg[0])
        # compact float arrays (8 bytes a point; indexing gives plain floats, as fast as a list in ``z1``)
        f._lists = (array("d", H[0]), array("d", H[1]), array("d", f._tab[2][0]), array("d", f._tab[2][1]))
    return f


@dataclass
class RoadSurface:
    """The features of a road on a track (module docstring). ``profile(x, y)`` (world, m) is the callable the model's
    ``Road`` takes: (z, dz/dx, dz/dy)."""

    track: Any
    features: list[Feature]
    half_track: float = 0.5
    _hint: int | None = None
    specs: list[dict[str, Any]] = field(default_factory=list)
    _last: tuple[float, ...] | None = None

    def local(self, x: Arr, y: Arr) -> tuple[Arr, Arr, float]:
        """(s, l) of world points (projection of their centre, then the offsets along and across the heading). A
        centre within 0.25 m of the last projected one reuses it (the offsets along the heading are exact on a
        straight and off by κ d²/2 on a curve: below 0.1 mm for d = 0.25 m and a 5 m radius)."""
        xl, yl = x.tolist(), y.tolist()
        n = len(xl)
        cx, cy = sum(xl) / n, sum(yl) / n
        lp = self._last
        if lp is not None and (cx - lp[0]) ** 2 + (cy - lp[1]) ** 2 < 0.0625:
            _, _, s0, l0, psi, c, sn = lp
            ddx, ddy = cx - lp[0], cy - lp[1]
            s0, l0 = s0 + ddx * c + ddy * sn, l0 - ddx * sn + ddy * c
        else:
            s0, l0, self._hint = self.track.project(cx, cy, self._hint)
            _, _, psi, _ = self.track.at(s0)
            c, sn = math.cos(psi), math.sin(psi)
            self._last = (cx, cy, s0, l0, psi, c, sn)
        ss = [s0 + (a - cx) * c + (b - cy) * sn for a, b in zip(xl, yl)]
        ll = [l0 - (a - cx) * sn + (b - cy) * c for a, b in zip(xl, yl)]
        return np.array(ss), np.array(ll), psi

    def surface_sl(self, s: Arr, l: Arr) -> tuple[Arr, Arr, Arr]:
        """(z, dz/ds, dz/dl) at track coordinates (arrays of any shape), the sum of the features."""
        sa, la = np.asarray(s, float), np.asarray(l, float)
        sl, ll = sa.ravel().tolist(), la.ravel().tolist()
        lo, hi = min(sl), max(sl)
        act = [f for f in self.features if f.kind == "profile" or not (hi < f.lo or lo > f.hi)]
        n = len(sl)
        z, gs, gl = [0.0] * n, [0.0] * n, [0.0] * n
        ht = self.half_track
        for f in act:
            z1 = f.z1
            for i in range(n):
                a, b, c = z1(sl[i], ll[i], ht)
                if a or b or c:
                    z[i] += a
                    gs[i] += b
                    gl[i] += c
        shp = sa.shape
        return np.array(z).reshape(shp), np.array(gs).reshape(shp), np.array(gl).reshape(shp)

    def profile(self, x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        s, l, psi = self.local(np.asarray(x, float), np.asarray(y, float))
        z, gs, gl = self.surface_sl(s, l)
        c, sn = math.cos(psi), math.sin(psi)
        return z, gs * c - gl * sn, gs * sn + gl * c

    def reset(self) -> None:
        """Forget the last projection (a new run on the same track object)."""
        self._hint, self._last = None, None

    def grid(self, ds: float = 0.25, n_l: int = 9, max_points: int = 12000) -> dict[str, Any]:
        """The surface sampled along the track for drawing: s (m), l (m), z (mm), the world x, y of each node."""
        t = self.track
        wmax = min(float(max(np.max(t.hw_left), np.max(t.hw_right))), 3.0)
        n_s = int(min(max(t.length / ds, 2), max_points // n_l))
        ss = np.linspace(0.0, t.length, n_s)
        # short features (bumps, kerb edges) sampled finely so their height and shape show
        extra = []
        for f in self.features:
            if f.kind == "bump":
                extra.append(np.linspace(f.lo, f.hi, 21))
            elif f.kind == "kerb":
                x0, _, L, r = f._c
                extra += [np.linspace(x0 - 0.02, x0 + r + 0.02, 6), np.linspace(x0 + L - 0.02, x0 + L + r + 0.02, 6)]
        if extra:
            ss = np.unique(np.clip(np.concatenate([ss] + extra), 0.0, t.length))
        ll = np.linspace(-wmax, wmax, n_l)
        S, Lg = np.meshgrid(ss, ll, indexing="ij")
        z, _, _ = self.surface_sl(S.ravel(), Lg.ravel())
        xs = np.interp(ss, t.s, t.x)
        ys = np.interp(ss, t.s, t.y)
        ps = np.interp(ss, t.s, t.psi)
        X = xs[:, None] - np.sin(ps)[:, None] * ll[None, :]
        Y = ys[:, None] + np.cos(ps)[:, None] * ll[None, :]
        return {"s_m": ss.tolist(), "l_m": ll.tolist(), "z_mm": np.round(z.reshape(S.shape) * 1e3, 2).tolist(),
                "x": np.round(X, 3).tolist(), "y": np.round(Y, 3).tolist(),
                "features": self.specs}


def attach(track: Any, features: Sequence[Mapping[str, Any]], half_track_m: float = 0.5) -> Any:
    """Put road ``features`` on ``track`` (its ``road`` callable, on top of any profile it already has); the specs go
    in ``track.info['road']`` for the replay."""
    if not features:
        return track
    if not isinstance(features, (list, tuple)):
        raise RoadError("road must be a list of features")
    feats = []
    for f in features:
        f = dict(f) if isinstance(f, Mapping) else f
        if isinstance(f, dict) and f.get("kind") == "iso8608" and "to_m" not in f:
            f["to_m"] = float(track.length)
        feats.append(f)
    features = feats
    fs = [make_feature(f) for f in features]
    surf = RoadSurface(track, fs, half_track_m, specs=[dict(f) for f in features])
    base: Callable[[Arr, Arr], tuple[Arr, Arr, Arr]] | None = track.road

    def prof(x: Arr, y: Arr) -> tuple[Arr, Arr, Arr]:
        z, gx, gy = surf.profile(x, y)
        if base is not None:
            z0, gx0, gy0 = base(x, y)
            return z + z0, gx + gx0, gy + gy0
        return z, gx, gy
    track.road = prof
    track.surface = surf
    track.info = {**track.info, "road": surf.specs}
    return track


__all__ = ["ISO_CLASSES", "ISO_MAX_LENGTH_M", "KINDS", "Feature", "RoadError", "RoadSurface", "attach", "fit_class", "iso8608_profile",
           "make_feature", "psd_welch"]
