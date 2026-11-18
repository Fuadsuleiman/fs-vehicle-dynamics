"""Adjuster settings mapped to exact hardpoint changes (docs/alignment.md "Adjusters").

Each adjuster changes one dimension of one part, and the corner is then assembled again by the s06 solver
(``CornerModel.solve`` with parameter overrides) with the spring held where it was: the damper at its CAD length (the
car standing on the same spring compression) and the rack centred. Corners without a damper hold the wheel-centre
height instead. The new design pose is the solved one, so every link keeps its length except the adjusted one.

* **Camber shims at the upper ball joint.** The shim stack sits between the upper wishbone's outer end and the ball
  joint: a stack change of d moves the ball joint, as carried by the wishbone, by exactly d along the shim axis (the
  ``axis`` given, else the wishbone's own outboard direction: from its pivot axis UF-UR to UBJ, square to the axis).
  More shims push the top of the upright outboard (camber toward positive).
* **Toe link or tie-rod length.** n turns change the link length TRO-TRI by n × the length per turn: the thread pitch
  for a single rod end (``thread: single``, default), twice it for a turnbuckle (``thread: turnbuckle``, left and right
  hand threads); the upright turns about the steering axis until the link fits.
* **Push or pullrod length.** n turns change PO-PI by n × the length per turn (as the toe link). With the damper held,
  the wheel moves relative to the body: the static ride height changes by the change of the contact point's height
  (body up positive).
* **Caster spacers** (only when declared). Moving spacers from behind to in front of the upper wishbone's pivots moves
  the wishbone along its pivot bolts by c (forward positive): UF, UR and the ball joint move by c along the axis.

Every other point of the upper wishbone (a pushrod or damper pickup on it, PO or RD) stays where it is on the arm:
its rigid-body coefficients are taken against the ball joint's new place on the arm, so a shim moves the ball joint
and nothing else on the wishbone. Points on other bodies (``extra_points`` such as an anti-roll bar drop link on the
rocker) do not follow. Settings outside their adjuster's range, or a shim stack below zero, are refused.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping

import numpy as np

from suspkin.alignment.schema import SETTING_KEYS, TARGETS
from suspkin.geometry.primitives import foot_on_axis
from suspkin.model.corner import CornerModel, build_corner
from suspkin.model.hardpoints import CornerHardpoints
from suspkin.status import Status

#: points of the double wishbone that move with the wheel, the rocker or the damper (replaced by the re-assembly)
MOVING = ("LBJ", "UBJ", "TRO", "WC", "SP", "CP", "PO", "PI", "RD")
#: how a target readout is matched (deg or mm)
TARGET_TOL = {"camber_deg": 1e-4, "toe_deg": 1e-4, "caster_deg": 1e-4, "ride_height_mm": 1e-3}
FLATS_PER_TURN = 6


class AlignmentError(ValueError):
    """An adjuster setting the corner cannot take (no such part, a pose that does not assemble, a target out of
    range); the message is for the user."""


@dataclass
class CornerAlignment:
    """A corner with its adjusters applied: the new left-template points, the static readouts and what changed."""

    points: dict[str, np.ndarray]
    readouts: dict[str, float]
    settings: dict[str, float]
    status: str = "OK"
    link_change_mm: dict[str, float] = field(default_factory=dict)
    joint_on_arm: np.ndarray | None = None

    def moved(self, base: Mapping[str, Any], tol: float = 1e-9) -> dict[str, list[float]]:
        """The points that differ from ``base`` (left template, mm), as edits."""
        out = {}
        for k, v in self.points.items():
            b = base.get(k)
            if b is None or not np.allclose(np.asarray(b, float), v, atol=tol, rtol=0):
                out[k] = [float(x) for x in v]
        return out


def _upper_frame(hp: CornerHardpoints) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(foot of UBJ on the axis UF-UR, unit axis e (UF -> UR), unit radial outboard direction)."""
    P = hp.points
    foot, e, _ = foot_on_axis(P["UBJ"], P["UF"], P["UR"])
    r = np.asarray(P["UBJ"], float) - foot
    return foot, e, r / np.linalg.norm(r)


def _forward(e: np.ndarray) -> np.ndarray:
    """The pivot axis direction pointing forward (+x); the axis as given when it is square to x."""
    return e if e[0] >= 0 else -e


def shim_axis(hp: CornerHardpoints, adj: Mapping[str, Any]) -> np.ndarray:
    """Unit direction a shim moves the upper ball joint: the declared ``camber_shim.axis``, else the wishbone's
    outboard direction (square to its pivot axis, toward UBJ)."""
    ax = (adj.get("camber_shim") or {}).get("axis")
    if ax is not None:
        a = np.asarray(ax, float)
        return a / np.linalg.norm(a)
    return _upper_frame(hp)[2]


def upper_joint_on_arm(hp: CornerHardpoints, adj: Mapping[str, Any], settings: Mapping[str, float]) -> np.ndarray:
    """Where the ball joint sits relative to the upper wishbone after the shims and caster spacers, written in the
    CAD pose of the wishbone: UBJ + d·axis + c·(pivot axis, forward). |result − UBJ| = d for a shim alone."""
    P = hp.points
    d = float(settings.get("camber_shim_mm", 0.0))
    c = float(settings.get("caster_mm", 0.0))
    _, e, _ = _upper_frame(hp)
    return np.asarray(P["UBJ"], float) + d * shim_axis(hp, adj) + c * _forward(e)


def per_turn(spec: Mapping[str, Any]) -> float:
    """Length change per turn (mm) of a threaded link: the pitch, twice it for a turnbuckle."""
    return float(spec["pitch_mm"]) * (2.0 if spec.get("thread", "single") == "turnbuckle" else 1.0)


def adjuster_range(adj: Mapping[str, Any], key: str) -> tuple[float, float]:
    """The allowed (low, high) of a setting: the declared range, the shims also no lower than minus the CAD stack."""
    lo, hi = _range(adj, key)
    if key == "camber_shim_mm" and adj["camber_shim"].get("stack_mm") is not None:
        lo = max(lo, -float(adj["camber_shim"]["stack_mm"]))
    return lo, hi


def check_settings(adj: Mapping[str, Any], settings: Mapping[str, float]) -> None:
    """Refuse a setting outside its adjuster's range or a negative shim stack (AlignmentError, with the range)."""
    for key, unit in SETTING_KEYS.items():
        v = float(settings.get(key, 0.0) or 0.0)
        if key == "caster_mm" and not adj.get("caster"):
            if v:
                raise AlignmentError("this axle declares no caster spacers (alignment.adjusters.<axle>.caster)")
            continue
        lo, hi = adjuster_range(adj, key)
        if v < lo - 1e-9 or v > hi + 1e-9:
            st = adj["camber_shim"].get("stack_mm") if key == "camber_shim_mm" else None
            if st is not None and v < -float(st) - 1e-9:
                raise AlignmentError(f"camber shims {v:+g} mm would leave a negative stack: the CAD stack is "
                                     f"{float(st):g} mm, so at most {float(st):g} mm can come out")
            raise AlignmentError(f"{_adj_label(key)} {v:+g} {unit} is outside the adjuster's range "
                                 f"{lo:g} to {hi:g} {unit}")


def _drivers(hp: CornerHardpoints) -> tuple[str, ...]:
    hold = "damper_length" if hp.topology.damper_on is not None else "wheel_centre_z"
    return (hold, "rack_travel") if hp.topology.steering == "rack" else (hold,)


def _overrides(hp: CornerHardpoints, model: CornerModel, adj: Mapping[str, Any],
               settings: Mapping[str, float]) -> tuple[dict[str, float], dict[str, float]]:
    """The model parameters the settings change, and the change of each adjusted link length (mm)."""
    p0, P = model.p0, hp.points
    ov: dict[str, float] = {}
    links: dict[str, float] = {}
    d, c = float(settings.get("camber_shim_mm", 0.0)), float(settings.get("caster_mm", 0.0))
    if d or c:
        foot, e, _ = _upper_frame(hp)
        b = upper_joint_on_arm(hp, adj, settings) - foot     # relative to the CAD foot and axis (baked in the model)
        # the model's revolute is plane + sphere about the CAD foot A: (r - A)·e = h and |r - A| = R
        ov["h:upper_wishbone"] = float(b @ e)
        ov["R:upper_wishbone"] = float(np.linalg.norm(b))
    t = float(settings.get("toe_turns", 0.0))
    if t:
        dl = t * per_turn(adj["toe_link"])
        ov["L:TRO-TRI"] = p0["L:TRO-TRI"] + dl
        links["TRO-TRI"] = dl
    r = float(settings.get("rod_turns", 0.0))
    if r:
        if "L:PO-PI" not in p0:
            raise AlignmentError("this corner has no push or pullrod: a rod length cannot be set")
        dl = r * per_turn(adj["rod"])
        ov["L:PO-PI"] = p0["L:PO-PI"] + dl
        links["PO-PI"] = dl
    del P
    return ov, links


def _arm_points(hp: CornerHardpoints, model: CornerModel, adj: Mapping[str, Any], settings: Mapping[str, float]
                ) -> list[tuple[Any, np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """The Form L rows of points on the upper wishbone (a rod or damper pickup), written against the ball joint UBJ:
    (constraint, O at CAD, α at CAD, O after, α after). After the shims and spacers the ball joint sits elsewhere on
    the arm (``upper_joint_on_arm``) and the spacers move the whole arm along its pivots, so each point's
    coefficients are taken again against the new ball joint place, with the point itself unmoved on the arm."""
    from suspkin.solver.constraints import FormL
    d, c = float(settings.get("camber_shim_mm", 0.0)), float(settings.get("caster_mm", 0.0))
    if not (d or c):
        return []
    _, e, _ = _upper_frame(hp)
    shift = c * _forward(e)
    bj = upper_joint_on_arm(hp, adj, settings)
    out = []
    for con in model.system.constraints:
        if isinstance(con, FormL) and con.M == "UBJ":
            O0, a0 = np.asarray(con.O, float).copy(), np.asarray(con.alpha, float).copy()
            O1 = O0 + shift
            a1, _ = FormL.coefficients(np.asarray(hp.points[con.point], float) + shift, O1, con.e, bj)
            out.append((con, O0, a0, O1, a1))
    return out


def adjust_corner(hp: CornerHardpoints, adj: Mapping[str, Any], settings: Mapping[str, float],
                  steps: int = 4) -> CornerAlignment:
    """The corner with the adjuster ``settings`` (``schema.SETTING_KEYS``) applied: re-assembled by the solver with
    the damper (or the wheel-centre height) and the rack held at their CAD values. Raises AlignmentError."""
    if hp.topology.suspension != "double_wishbone":
        raise AlignmentError(f"the alignment adjusters are modelled for the double wishbone, not "
                             f"{hp.topology.suspension.replace('_', ' ')}")
    s = {k: float(settings.get(k, 0.0) or 0.0) for k in SETTING_KEYS}
    check_settings(adj, s)
    model = build_corner(hp, _drivers(hp))
    ov, links = _overrides(hp, model, adj, s)
    arm = _arm_points(hp, model, adj, s)
    P = {k: np.asarray(v, float).copy() for k, v in hp.points.items()}
    if ov:
        q = model.q0
        for i in range(1, steps + 1):
            part = {k: model.p0[k] + (v - model.p0[k]) * i / steps for k, v in ov.items()}
            for con, O0, a0, O1, a1 in arm:                # points on the upper wishbone stay on the arm
                con.O, con.alpha = O0 + (O1 - O0) * i / steps, a0 + (a1 - a0) * i / steps
            r = model.solve(q, overrides=part)
            if r.status is not Status.OK:
                raise AlignmentError(f"the corner does not assemble with these settings ({r.status.value}): a link "
                                     "or a joint would have to stretch. Use a smaller change.")
            q = r.q
        X = model.system.all_points(q)
        for k in MOVING:
            if k in P and k in X:
                P[k] = np.asarray(X[k], float)
        if s["caster_mm"]:
            _, e, _ = _upper_frame(hp)
            for k in ("UF", "UR"):
                P[k] = P[k] + s["caster_mm"] * _forward(e)
    new = replace(hp, points=P, static_camber_deg=None, static_toe_deg=None)
    ro = corner_readouts(new, base=hp)
    return CornerAlignment(P, ro, s, "OK", links, upper_joint_on_arm(hp, adj, s) if (s["camber_shim_mm"] or
                                                                                    s["caster_mm"]) else None)


def corner_readouts(hp: CornerHardpoints, base: CornerHardpoints | None = None) -> dict[str, float]:
    """Static camber, toe, caster, KPI (deg), damper length (mm) and the ride-height change against ``base`` (mm, the
    body higher positive: the contact point lower in the body frame) at the corner's design pose."""
    from suspkin.outputs.pose import solve_pose
    m = build_corner(hp)
    p = solve_pose(m, **{d: 0.0 for d in m.drivers})
    if not p.ok:
        raise AlignmentError(f"the adjusted corner does not solve at its design pose ({p.status.value})")
    w = p.wheel()
    cp = np.asarray(w.contact_point, float)
    out = {"camber_deg": float(w.camber_deg), "toe_deg": float(w.toe_deg), "caster_deg": float(w.caster_deg),
           "kpi_deg": float(w.kpi_deg), "damper_length_mm": float(w.damper_length_mm)
           if w.damper_length_mm is not None else math.nan, "contact_z_mm": float(cp[2]),
           "wheel_centre_z_mm": float(w.wheel_centre[2])}
    if base is not None:
        if base is hp:
            out["ride_height_mm"] = 0.0
        else:
            b = corner_readouts(base)
            out["ride_height_mm"] = -(out["contact_z_mm"] - b["contact_z_mm"])
    else:
        out["ride_height_mm"] = 0.0
    return out


def _range(adj: Mapping[str, Any], key: str) -> tuple[float, float]:
    if key == "camber_shim_mm":
        r = adj["camber_shim"]["range_mm"]
    elif key == "toe_turns":
        r = adj["toe_link"]["range_turns"]
    elif key == "rod_turns":
        r = adj["rod"]["range_turns"]
    else:
        r = (adj.get("caster") or {}).get("range_mm", [-10.0, 10.0])
    return float(r[0]), float(r[1])


def solve_targets(hp: CornerHardpoints, adj: Mapping[str, Any], settings: Mapping[str, float],
                  targets: Mapping[str, float], tol: Mapping[str, float] | None = None,
                  sweeps: int = 8) -> dict[str, Any]:
    """The settings that reach the target readouts (``schema.TARGETS``: camber_deg -> camber shims, toe_deg -> toe
    turns, ride_height_mm -> rod turns, caster_deg -> caster spacers), each by a 1-D root solve (Brent) inside its
    adjuster range, with the other settings held; several targets are solved in turn until all hold (Gauss-Seidel).
    Returns {settings, readouts, iterations}. Raises AlignmentError for a target out of reach."""
    from scipy.optimize import brentq
    tol = {**TARGET_TOL, **dict(tol or {})}
    s = {k: float(settings.get(k, 0.0) or 0.0) for k in SETTING_KEYS}
    for k in targets:
        if k not in TARGETS:
            raise AlignmentError(f"unknown target '{k}' (known: {', '.join(TARGETS)})")
        if k == "caster_deg" and not adj.get("caster"):
            raise AlignmentError("caster can be set only with caster spacers declared for this axle")
        if k == "ride_height_mm" and "rod" not in str(hp.topology.rod.kind if hp.topology.rod else ""):
            raise AlignmentError("ride height is set by the push or pullrod length; this corner has no rod")
    cache: dict[tuple, dict[str, float]] = {}

    def ro(st: Mapping[str, float]) -> dict[str, float]:
        key = tuple(round(st[k], 12) for k in SETTING_KEYS)
        if key not in cache:
            cache[key] = adjust_corner(hp, adj, st).readouts
        return cache[key]
    it = 0
    for it in range(1, sweeps + 1):
        for out, key in TARGETS.items():
            if out not in targets:
                continue
            want = float(targets[out])
            lo, hi = adjuster_range(adj, key)

            def f(v: float) -> float:
                try:
                    return ro({**s, key: v})[out] - want
                except AlignmentError:
                    return math.nan
            f0 = f(s[key])
            if math.isfinite(f0) and abs(f0) <= tol[out]:
                continue
            x0 = s[key] if math.isfinite(f0) else 0.5 * (lo + hi)
            br = _bracket(f, x0, lo, hi)
            if br is not None:
                s[key] = float(brentq(f, br[0], br[1], xtol=1e-10, rtol=1e-12, maxiter=200))
                continue
            lo, hi = _assembling(f, lo, hi, x0)
            fl, fh = f(lo), f(hi)
            if not (math.isfinite(fl) and math.isfinite(fh)) or fl * fh > 0:
                reach = [v + want for v in (fl, fh) if math.isfinite(v)]
                span = f"{min(reach):.3f} to {max(reach):.3f}" if len(reach) == 2 else "a range that does not assemble"
                raise AlignmentError(f"{_label(out)} {want:g} is out of reach of the {_adj_label(key)} "
                                     f"({lo:g} to {hi:g} {SETTING_KEYS[key]} gives {span})")
            s[key] = float(brentq(f, lo, hi, xtol=1e-10, rtol=1e-12, maxiter=200))
        r = ro(s)
        if all(abs(r[o] - float(v)) <= tol[o] for o, v in targets.items()):
            break
    else:
        r = ro(s)
        bad = [o for o, v in targets.items() if abs(r[o] - float(v)) > tol[o]]
        raise AlignmentError(f"the targets {', '.join(bad)} could not all be met together")
    return {"settings": s, "readouts": ro(s), "iterations": it}


def _bracket(f: Any, x0: float, lo: float, hi: float) -> tuple[float, float] | None:
    """The nearest sign change of f around ``x0`` inside [lo, hi], walking out on both sides in growing steps over
    settings that assemble (a range end that does not assemble is never needed); None when there is none."""
    f0 = f(x0)
    if not math.isfinite(f0):
        return None
    if f0 == 0.0:
        return (x0, x0 + 1e-12) if x0 + 1e-12 <= hi else (x0 - 1e-12, x0)
    h0 = (hi - lo) / 400.0
    state = {+1: (x0, f0, h0, True), -1: (x0, f0, h0, True)}
    for _ in range(200):
        moved = False
        for d in (+1, -1):
            x, fx, h, alive = state[d]
            if not alive:
                continue
            xn = min(hi, x + h) if d > 0 else max(lo, x - h)
            if xn == x:
                state[d] = (x, fx, h, False)
                continue
            fn = f(xn)
            if not math.isfinite(fn):
                state[d] = (x, fx, h, False)          # the corner stops assembling: no root that way
                continue
            if (fn > 0) != (fx > 0) or fn == 0.0:
                return (x, xn) if d > 0 else (xn, x)
            state[d] = (xn, fn, h * 1.6, True)
            moved = True
        if not moved:
            return None
    return None


def _assembling(f: Any, lo: float, hi: float, mid: float, iters: int = 40) -> tuple[float, float]:
    """The bracket [lo, hi] shrunk toward ``mid`` (a setting that assembles) until both ends assemble: a range end
    where the corner cannot be built is replaced by the farthest setting that still assembles (bisection)."""
    def end(x: float) -> float:
        if math.isfinite(f(x)):
            return x
        good, bad = mid, x
        for _ in range(iters):
            m = 0.5 * (good + bad)
            if math.isfinite(f(m)):
                good = m
            else:
                bad = m
            if abs(bad - good) < 1e-6:
                break
        return good
    return end(lo), end(hi)


def _label(out: str) -> str:
    return {"camber_deg": "camber", "toe_deg": "toe", "ride_height_mm": "ride height", "caster_deg": "caster"}[out]


def _adj_label(key: str) -> str:
    return {"camber_shim_mm": "camber shims", "toe_turns": "toe link", "rod_turns": "rod length",
            "caster_mm": "caster spacers"}[key]


def _plural(n: int, one: str, many: str) -> str:
    return f"{n} {one if n == 1 else many}"


def garage_text(key: str, value: float, adj: Mapping[str, Any]) -> str:
    """A setting in the words a mechanic uses: '2 shims of 1.0 mm plus 0.4 mm', '0.80 turns out (about 5 flats)'."""
    v = float(value)
    if key == "camber_shim_mm":
        cs = adj["camber_shim"]
        shim = float(cs["shim_mm"])
        stack = cs.get("stack_mm")
        if stack is not None:
            total = float(stack) + v
            if total < -1e-9:
                return f"not possible: the stack would be {total:.2f} mm (CAD stack {_mm(float(stack))} mm)"
            return "stack " + _stack(total, shim) + (f" (CAD {_stack(float(stack), shim)})" if abs(v) > 1e-9 else
                                                       " (as CAD)")
        if abs(v) < 1e-9:
            return "as CAD"
        return ("add " if v > 0 else "remove ") + _stack(abs(v), shim)
    if key in ("toe_turns", "rod_turns"):
        spec = adj["toe_link"] if key == "toe_turns" else adj["rod"]
        if abs(v) < 1e-9:
            return "as CAD"
        flats = round(abs(v) * FLATS_PER_TURN)
        fl = "less than a flat" if flats == 0 else f"about {_plural(flats, 'flat', 'flats')}"
        tb = ", turnbuckle" if spec.get("thread") == "turnbuckle" else ""
        return (f"{'lengthen' if v > 0 else 'shorten'} {abs(v):.2f} turns ({'+' if v > 0 else '-'}"
                f"{abs(v) * per_turn(spec):.2f} mm, {fl}{tb})")
    if key == "caster_mm":
        sp = float((adj.get("caster") or {}).get("spacer_mm", 2.0))
        if abs(v) < 1e-9:
            return "as CAD"
        n = abs(v) / sp
        whole = round(n)
        cnt = _plural(int(whole), "spacer", "spacers") if abs(n - whole) < 1e-6 else f"{n:.2f} spacers"
        return f"{abs(v):.2f} mm {'forward' if v > 0 else 'rearward'} ({cnt} of {_mm(sp)} mm moved " \
               f"{'to the front' if v > 0 else 'to the rear'} of the pivots)"
    raise KeyError(key)


def _mm(x: float) -> str:
    """A thickness as a mechanic writes it: one decimal at least (1.0, 0.25)."""
    t = f"{x:g}"
    return t if "." in t or "e" in t else f"{x:.1f}"


def _stack(total: float, shim: float) -> str:
    n = int(math.floor(total / shim + 1e-9))
    rem = total - n * shim
    head = _plural(n, f"shim of {_mm(shim)} mm", f"shims of {_mm(shim)} mm") if n else ""
    if rem > 1e-6:
        return f"{head} plus {rem:.2f} mm".strip() if head else f"{rem:.2f} mm"
    return head or "no shims"


__all__ = ["AlignmentError", "CornerAlignment", "MOVING", "adjust_corner", "adjuster_range", "check_settings",
           "per_turn", "corner_readouts", "garage_text",
           "shim_axis", "solve_targets", "upper_joint_on_arm"]
