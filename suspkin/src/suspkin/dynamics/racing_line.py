"""Fastest-line driver support: a minimum-curvature racing line inside the track limits, the periodic QSS speed profile
of a circuit, and the QSS lap-time prediction a run is compared with.

**Line.** The line is the centreline moved sideways, P_i = C_i + α_i n_i (n the centreline's left normal), with
−(w_right − m) ≤ α_i ≤ w_left − m, m = half the car's width plus a margin. It minimises the discrete bending energy
Σ θ_i² / ds̄_i ≈ ∫ κ² ds (θ_i the turning angle at point i, ds̄_i the mean of the two adjoining segment lengths): a
bounded nonlinear least-squares problem in α (scipy ``least_squares``, trust-region reflective, sparse tridiagonal
Jacobian), solved on the centreline resampled every ~1 m and interpolated back. On a closed course every point is free;
on an open one the start is held on the centreline (the car starts there) and the end is free. ∫ κ² ds (not Σ κ²
over fixed points) is what makes the problem scale correctly: a circle of radius r costs 2π/r, so in a ring the line
is a concentric circle on the outer limit, and a corner is opened out from edge to apex to edge.

The line becomes a ``Track`` of its own (smooth spline at 0.5 m), with the half widths measured from the line to the
original edges, the timing gates and the start moved to the same places along the course, so the existing driver,
timing and cone events work on it unchanged.

**Speed.** The QSS profile on the line is ``qss.speed_profile`` (the full model's GG-V envelope). A circuit gets the
periodic profile (three laps solved, the middle one kept) so the speed at the line is the flying-lap speed.
"""
from __future__ import annotations

from types import SimpleNamespace
from typing import Any

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]
_CACHE: dict[tuple, Any] = {}


def car_half_width(car: Any) -> float:
    """Half the car's width over the tyres (m): the wider track's wheel centres plus half a tyre width."""
    w = float(getattr(car.params.tyre, "width", 0.2) or 0.2)
    return 0.5 * max(float(car.info["track_front_m"]), float(car.info["track_rear_m"])) + 0.5 * w


def setup_half_width(s: Any) -> float:
    """The same from a setup's hardpoint files (no maps built): the wheel centres' |y| plus half the tyre width."""
    from suspkin.model.hardpoints import load_hardpoints
    y = 0.6
    try:
        ys = []
        for f in (s.front_file, s.rear_file):
            h = load_hardpoints(f)
            for c in h.corners.values():
                ys.append(abs(float(np.asarray(c.points["WC"]).ravel()[1])) * 1e-3)
        y = max(ys)
    except Exception:  # noqa: BLE001 - a typical FS half track
        pass
    w = 0.2
    try:
        from suspkin.tyre import load_tir
        p = s.resolve_path(s.get("tyre.file"))
        w = float(load_tir(p, accept_mf61=True).get("WIDTH", w) or w) if p else w
    except Exception:  # noqa: BLE001
        pass
    return y + 0.5 * w


def _turning(P: Arr, closed: bool) -> tuple[Arr, Arr]:
    """(turning angle θ_i, mean adjoining segment length ds̄_i) at every point (closed) or every interior point."""
    if closed:
        e0 = P - np.roll(P, 1, axis=0)
        e1 = np.roll(P, -1, axis=0) - P
    else:
        e0 = P[1:-1] - P[:-2]
        e1 = P[2:] - P[1:-1]
    cr = e0[:, 0] * e1[:, 1] - e0[:, 1] * e1[:, 0]
    dt = (e0 * e1).sum(1)
    th = np.arctan2(cr, dt)
    ds = 0.5 * (np.hypot(e0[:, 0], e0[:, 1]) + np.hypot(e1[:, 0], e1[:, 1]))
    return th, ds


def bending_energy(P: Arr, closed: bool) -> float:
    """Σ θ² / ds̄ ≈ ∫ κ² ds of a polyline (1/m)."""
    th, ds = _turning(P, closed)
    return float(np.sum(th * th / ds))


def optimise_offsets(track: Any, half_width: float, margin: float = 0.3, spacing: float = 1.0,
                     hold_start_m: float = 3.0) -> dict[str, Any]:
    """Minimum-curvature offsets α (m, left +) at every centreline sample of ``track`` (see the module docstring)."""
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix
    closed = bool(track.closed)
    n_all = len(track.x)
    pts = n_all - 1 if closed else n_all                       # a closed centreline repeats its first point
    step = max(1, int(round(spacing / max(track.length / max(n_all - 1, 1), 1e-6))))
    idx = np.arange(0, pts, step)
    if not closed and idx[-1] != n_all - 1:
        idx = np.append(idx, n_all - 1)
    C = np.column_stack((track.x[idx], track.y[idx]))
    psi = track.psi[idx]
    N = np.column_stack((-np.sin(psi), np.cos(psi)))
    m = half_width + margin
    ub = track.hw_left[idx] - m
    lb = -(track.hw_right[idx] - m)
    narrow = ub <= lb
    warn: list[str] = []
    if narrow.any():
        # audit physics #6: the line used to be squeezed onto the mid-point silently where the track is narrower
        # than the car plus its margins on both sides
        width = track.hw_left[idx] + track.hw_right[idx]
        j = int(np.argmin(width))
        s_n = track.s[idx][narrow]
        warn.append(f"the track is narrower than the car plus margin (2 × ({half_width:.2f} + {margin:.2f}) = "
                    f"{2 * m:.2f} m) at {int(narrow.sum())} of {len(idx)} line samples, between {float(s_n.min()):.1f} "
                    f"and {float(s_n.max()):.1f} m (narrowest {float(width[j]):.2f} m at {float(track.s[idx][j]):.1f} "
                    "m): the line is held on the middle of the track there, with the car over the edges")
    mid = 0.5 * (ub + lb)
    ub = np.where(narrow, mid + 1e-6, ub)
    lb = np.where(narrow, mid - 1e-6, lb)
    if not closed:
        s_i = track.s[idx]
        hold = s_i - s_i[0] <= hold_start_m + float(track.start.get("s", 0.0))
        lb = np.where(hold, -1e-4, lb)
        ub = np.where(hold, 1e-4, ub)
    n = len(idx)

    def fun(a: Arr) -> Arr:
        P = C + a[:, None] * N
        th, ds = _turning(P, closed)
        return th / np.sqrt(ds)

    rows = n if closed else n - 2
    J = lil_matrix((rows, n), dtype=int)
    for r in range(rows):
        c = r if closed else r + 1
        for k in (c - 1, c, c + 1):
            J[r, k % n] = 1
    x0 = np.clip(np.zeros(n), lb, ub)
    sol = least_squares(fun, x0, bounds=(lb, ub), jac_sparsity=J.tocsr(), method="trf", x_scale=1.0,
                        ftol=1e-10, xtol=1e-10, gtol=1e-10, max_nfev=200)
    a = sol.x
    # back onto every centreline sample (periodic for a circuit)
    s_i = track.s[idx]
    if closed:
        L = track.length
        alpha = np.interp(track.s, np.concatenate((s_i, [L])), np.concatenate((a, [a[0]])), period=None)
    else:
        alpha = np.interp(track.s, s_i, a)
    P0 = C
    return {"alpha": alpha, "energy_centreline": bending_energy(P0, closed),
            "energy_line": bending_energy(C + a[:, None] * N, closed), "nfev": int(sol.nfev),
            "status": int(sol.status), "half_width_m": half_width, "margin_m": margin, "bound_m": m,
            "narrow_samples": int(narrow.sum()), "warnings": warn}


def line_track(track: Any, half_width: float, margin: float = 0.3) -> Any:
    """The optimised line as a ``Track`` (see the module docstring); cached per centreline and width."""
    from suspkin.dynamics.tracks import Track, _resample
    key = (track.name, len(track.x), round(float(np.sum(track.x) + 3 * np.sum(track.y)), 6),
           round(float(np.sum(track.hw_left) + np.sum(track.hw_right)), 6), round(half_width, 4), round(margin, 4))
    if key in _CACHE:
        return _CACHE[key]
    opt = optimise_offsets(track, half_width, margin)
    a = opt["alpha"]
    nx, ny = -np.sin(track.psi), np.cos(track.psi)
    x, y = track.x + a * nx, track.y + a * ny
    idx = np.arange(len(track.x), dtype=float)
    extra = [track.hw_left - a, track.hw_right + a, idx] + ([np.asarray(track.z, float)] if track.z is not None else [])
    xs, ys, ex = x, y, extra
    if track.closed:
        xs, ys, ex = x[:-1], y[:-1], [e[:-1] for e in extra]
    X, Y, E = _resample(xs, ys, bool(track.closed), 0.5, ex)
    t = Track(f"{track.name}, optimised line", track.kind, X, Y, np.maximum(E[0], 0.05), np.maximum(E[1], 0.05),
              E[3] if track.z is not None else None, bool(track.closed), road=track.road)
    if track.closed:
        t.x[-1], t.y[-1] = t.x[0], t.y[0]
    # where along the line a centreline arc length lies: through the centreline sample index
    idx_new = E[2]
    if track.closed:
        idx_new = idx_new.copy()
        idx_new[-1] = len(track.x) - 1

    def s_new(s_old: float) -> float:
        if track.closed:
            s_old = s_old % track.length
        i = float(np.interp(s_old, track.s, idx))
        return float(np.interp(i, idx_new, t.s))
    tm = dict(track.timing)
    if "gates_m" in tm:
        tm["gates_m"] = [s_new(g) if not (track.closed and g == 0.0) else 0.0 for g in tm["gates_m"]]
    if "sectors_m" in tm:
        tm["sectors_m"] = [s_new(g) for g in tm["sectors_m"]]
    if "lap_m" in tm:
        tm["lap_m"] = t.length
    t.timing = tm
    st = dict(track.start)
    if track.closed:
        st["s"] = t.length - (track.length - float(st.get("s", 0.0)))
    else:
        st["s"] = s_new(float(st.get("s", 0.0)))
    t.start = st
    t.info = {**track.info, "racing_line": "minimum curvature", "centreline_length_m": track.length,
              "line_length_m": t.length, "bending_energy_centreline": opt["energy_centreline"],
              "bending_energy_line": opt["energy_line"], "half_width_m": half_width, "margin_m": margin,
              "warnings": list(track.info.get("warnings", [])) + list(opt["warnings"]),
              "centreline_xy": np.column_stack((track.x, track.y)).tolist()}
    t.offsets = a
    t.centreline = track
    if len(_CACHE) > 16:
        _CACHE.clear()
    _CACHE[key] = t
    return t


def periodic_profile(track: Any, ggv: Any, pct: float) -> Arr:
    """The QSS speed profile of a circuit at its flying-lap speeds: three laps in a row, the middle one kept."""
    from suspkin.dynamics.qss import speed_profile
    s, k = track.s, track.kappa
    n = len(s)
    L = track.length
    s3 = np.concatenate((s[:-1], s[:-1] + L, s + 2 * L))
    k3 = np.concatenate((k[:-1], k[:-1], k))
    v3 = speed_profile(SimpleNamespace(s=s3, kappa=k3), ggv, pct, v_start=1e9)
    return v3[n - 1:2 * n - 1].copy()


def profile_time(track: Any, profile: Arr, s0: float, s1: float) -> float:
    """∫ ds / v from s0 to s1 (m) on the profile (trapezoidal on 1/v, the profile interpolated)."""
    ss = np.linspace(s0, s1, max(int((s1 - s0) / 0.1), 10) + 1)
    sw = ss % track.length if track.closed else ss
    v = np.maximum(np.interp(sw, track.s, profile), 0.05)
    inv = 1.0 / v
    return float(np.sum(0.5 * (inv[1:] + inv[:-1]) * np.diff(ss)))


def qss_time(track: Any, profile: Arr) -> float | None:
    """QSS time of the timed part: between the first and last gate, one lap of a circuit, or the skidpad's two timed
    laps (their mean)."""
    tm = track.timing
    kind = tm.get("kind")
    if kind == "laps":
        return profile_time(track, profile, 0.0, track.length)
    g = tm.get("gates_m") or []
    if kind == "skidpad" and len(g) >= 5:
        return 0.5 * (profile_time(track, profile, g[1], g[2]) + profile_time(track, profile, g[3], g[4]))
    if kind == "gates" and len(g) >= 2:
        return profile_time(track, profile, g[0], g[-1])
    return None


def qss_report(track: Any, profile: Arr, run: Any, ggv: Any = None) -> dict[str, Any]:
    """The QSS lap-time prediction at the driver's share of the limit (the profile the driver targets) and at the
    full limit, against the simulated time."""
    out: dict[str, Any] = {}
    tq = qss_time(track, profile)
    if tq is None:
        return out
    out["qss_time_s"] = tq
    pct = run.meta.get("pct_of_limit")
    if ggv is not None:
        from suspkin.dynamics.qss import speed_profile
        full = periodic_profile(track, ggv, 1.0) if track.closed else \
            speed_profile(track, ggv, 1.0, v_start=float(track.start.get("speed", 0.0)))
        out["qss_time_full_limit_s"] = qss_time(track, full)
    t = run.timing.get("time_s")
    if t is not None:
        out["sim_vs_qss_pct"] = (float(t) - tq) / tq * 100.0
    out["qss_pct_of_limit"] = pct
    out["line"] = "optimised" if track.info.get("racing_line") else "centreline"
    return out
