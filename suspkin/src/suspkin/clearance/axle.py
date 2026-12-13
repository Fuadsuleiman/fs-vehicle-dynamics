"""Clearance of the axle topologies (parity 2, TOPOLOGIES gap 2): a solid axle's tube, its locators (links, Panhard
rod, Watt's rods and crank, leaf-equivalent links) and a twist beam's arms and cross beam, against each other, both
rims and the envelope's chassis items, over a heave × roll grid of the axle (s06 continuation by Newton from the
neighbouring pose; ``docs/clearance_format.md``).

Scene (every capsule from the axle model's own constraints, diameters from the envelope or the library defaults,
all assumptions, echoed): the axle tube WC_L → WC_R (``axle_tube``, a solid axle); each locator ``Distance`` that is not
inside a rigid body as a ``link`` capsule; the Watt's crank WE1 → WE2 (``link``); a twist-beam half as the arm capsule
B → WC (``arm``) and the cross beam AL → AR (``axle_tube``); each wheel's rim from the axle file's ``wheel.rim_preset``
/ ``wheel.rim`` or the envelope (``scene.resolve_rim``: never a silent generic rim); the envelope's chassis items.
Pairs: every two moving primitives of different bodies that share no end point, every moving primitive against
each rim (except its own wheel's carrier) and the chassis items; a link end carried by the other primitive's body
is trimmed by ``trim_mm`` (its attachment). The result is a ``check.ClearanceResult`` with ``bumps`` = axle heave (mm)
and ``racks`` = body roll (deg) (``meta['axes']`` says so).
"""
from __future__ import annotations

import copy
import hashlib
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from suspkin import __version__
from suspkin.clearance.check import ClearanceResult, PairResult, rim_error
from suspkin.clearance.geometry import Capsule, Revolved, distance
from suspkin.clearance.scene import Envelope, EnvelopeError, Item, Pair, load_envelope, resolve_rim, trimmed
from suspkin.solver.constraints import Distance
from suspkin.status import Status

RIGID_LABELS = ("axle", "beam", "knuckle")


def _bodies_of(model: Any) -> dict[str, str]:
    """Point name -> body name ('axle', 'left', 'right'); chassis points -> 'chassis'."""
    out: dict[str, str] = {k: "chassis" for k in model.system.fixed}
    for b, pts in model.bodies.items():
        for p in pts:
            if out.get(p, "chassis") == "chassis":
                out[p] = b
    return out


def axle_scene(model: Any, q: Any, env: Envelope) -> list[Item]:
    """Every primitive of the axle at coordinates ``q`` (module docstring)."""
    S = model.system
    X = S.state(q)
    P = S.all_points(q)
    body = _bodies_of(model)
    d = env.diameters
    items: list[Item] = []
    solid = "axle" in model.bodies
    steer = (model.notes or {}).get("steering")
    if solid and d.get("axle_tube") and steer:       # a steered beam: the beam between the kingpin mid-points
        kp = steer["kingpins"]
        a, b = (0.5 * (P[kp[s][0]] + P[kp[s][1]]) for s in ("L", "R"))
        items.append(Item("axle_tube", Capsule(a, b, 0.5 * d["axle_tube"]), "axle", (kp["L"][0], kp["R"][0]),
                          "axle_tube"))
    elif solid and d.get("axle_tube"):
        items.append(Item("axle_tube", Capsule(P["WC_L"].copy(), P["WC_R"].copy(), 0.5 * d["axle_tube"]), "axle",
                          ("WC_L", "WC_R"), "axle_tube"))
    if not solid:
        for s, side in (("L", "left"), ("R", "right")):
            B = model.hardpoints.topology.get(f"bush_{side}", f"B_{s}")
            if d.get("arm") and B in P:
                items.append(Item(f"arm_{s}", Capsule(P[B].copy(), P[f"WC_{s}"].copy(), 0.5 * d["arm"]), side,
                                  (B, f"WC_{s}"), "arm"))
        if d.get("axle_tube") and "AL" in P and "AR" in P:
            items.append(Item("cross_beam", Capsule(P["AL"].copy(), P["AR"].copy(), 0.5 * d["axle_tube"]), "beam",
                              ("AL", "AR"), "axle_tube"))
    seen = set()
    for c in S.constraints:
        if not isinstance(c, Distance) or c.label.split(" ")[0] in RIGID_LABELS:
            continue
        bi, bj = body.get(c.i, "chassis"), body.get(c.j, "chassis")
        if bi == bj and bi != "chassis":
            continue
        if c.label == "watts crank":
            continue
        name = c.label.replace(" ", "_")
        while name in seen:
            name += "_2"
        seen.add(name)
        if d.get("link"):
            items.append(Item(name, Capsule(P[c.i].copy(), P[c.j].copy(), 0.5 * d["link"]), name, (c.i, c.j), "link"))
    if "WE1" in P and "WE2" in P and d.get("link"):
        items.append(Item("watts_crank", Capsule(P["WE1"].copy(), P["WE2"].copy(), 0.5 * d["link"]), "watts_crank",
                          ("WE1", "WE2"), "link"))
    if env.rim_profile is not None:
        for s in ("L", "R"):
            C = np.asarray(X.pt(f"WC_{s}"), float)
            a = X.pt(f"SP_{s}") - C
            a = a / np.linalg.norm(a)
            a = a if a[1] * (1.0 if s == "L" else -1.0) >= 0 else -a       # outboard spin axis
            rb = f"knuckle_{s}" if f"knuckle_{s}" in model.bodies else ("axle" if solid else ("left" if s == "L"
                                                                                             else "right"))
            items.append(Item(f"rim_{s}", Revolved(C, a, np.asarray(env.rim_profile, float)), rb, (f"WC_{s}",), "rim"))
    for ch in env.chassis:
        items.append(Item(ch.name, ch.primitive, "chassis", (), "chassis"))
    return items


def _trims(a: Item, b: Item, body: dict[str, str], trim: float) -> tuple[tuple[str, float], ...]:
    if a.kind not in ("link", "arm") or b.kind == "rim":
        return ()
    return tuple((e, trim) for e in a.ends if body.get(e) == b.body or (b.kind == "chassis" and body.get(e) == "chassis"))


def axle_pairs(model: Any, items: Sequence[Item], env: Envelope) -> list[Pair]:
    """Default pairs (module docstring), or the envelope's ``pairs``; ``ignore`` removes pairs."""
    body = _bodies_of(model)
    by = {it.name: it for it in items}
    ign = {frozenset(p) for p in env.ignore}
    if env.pairs is not None:
        cand = []
        for a, b in env.pairs:
            if a not in by or b not in by:
                if "rim" in (a, b) or a.startswith("rim") or b.startswith("rim"):
                    raise rim_error(f"{a}~{b}")
                raise EnvelopeError(f"pairs: {a}~{b}: unknown primitive (known: {sorted(by)})")
            cand.append((a, b))
    else:
        moving = [it for it in items if it.kind not in ("rim", "chassis")]
        fixed = [it for it in items if it.kind in ("rim", "chassis")]
        cand = []
        for n, a in enumerate(moving):
            for b in moving[n + 1:]:
                if a.body == b.body or set(a.ends) & set(b.ends):
                    continue
                if {a.body, b.body} <= {"beam", "left", "right"} and "beam" in (a.body, b.body):
                    continue                          # the cross beam is welded to both twist-beam halves
                cand.append((a.name, b.name))
            for f in fixed:
                if f.kind == "rim" and (f.body == a.body or set(f.ends) & set(a.ends)):
                    continue
                cand.append((a.name, f.name))
    out = []
    for a, b in cand:
        if frozenset((a, b)) in ign:
            continue
        ia, ib = by[a], by[b]
        out.append(Pair(a, b, _trims(ia, ib, body, env.trim_mm), _trims(ib, ia, body, env.trim_mm)))
    return out


def axle_pair_distances(model: Any, q: Any, env: Envelope, pairs: Sequence[Pair] | None = None
                        ) -> dict[str, tuple[float, Any, Any]]:
    """Signed clearance (mm) and closest points of every pair at coordinates ``q``."""
    env = resolve_rim(env, model.hardpoints)
    items = axle_scene(model, q, env)
    by = {it.name: it for it in items}
    prs = axle_pairs(model, items, env) if pairs is None else pairs
    out = {}
    for p in prs:
        if p.a not in by or p.b not in by:
            raise rim_error(p.name)
        dd = distance(trimmed(by[p.a], p.trim_a), trimmed(by[p.b], p.trim_b))
        out[p.name] = (dd.value, dd.point_a, dd.point_b)
    return out


def _grid(spec: Sequence[float] | None, default: tuple[float, float, float]) -> list[float]:
    from suspkin.sweeps import _grid as g
    return g(tuple(spec) if spec is not None else default)


def axle_clearance_sweep(axle: Any, env: Envelope | str | Path | None = None, heave: Sequence[float] | None = None,
                         roll: Sequence[float] | None = None) -> ClearanceResult:
    """Clearance of every pair over heave × roll (``(start, stop, step)``; defaults heave −30 … 30 step 10 mm, roll
    −3 … 3 step 1.5 deg, or the envelope's ``sweep`` block keys ``heave`` / ``roll``). ``axle``: an axle YAML path,
    ``AxleHardpoints`` or ``AxleModel``. Each grid point is solved by Newton from its neighbour (``solve_axle``); a
    failed point carries its status and NaN clearances. Never raises on a solver failure."""
    from suspkin.topology.axle import AxleHardpoints, build_axle, load_axle, solve_axle
    src = ""
    if isinstance(axle, (str, Path)):
        src = str(axle)
        axle = load_axle(axle)
    model = build_axle(axle) if isinstance(axle, AxleHardpoints) else axle
    env = env if isinstance(env, Envelope) else load_envelope(env)
    env = resolve_rim(env, model.hardpoints)
    env = copy.copy(env)
    d = env.diameters
    env.assumptions = list(env.assumptions) + [
        f"{model.topology_name} capsules from its constraints (mm): axle tube / cross beam {d.get('axle_tube')}, "
        f"locators and Watt's crank {d.get('link')}, twist-beam arms {d.get('arm')}"]
    hs = _grid(heave if heave is not None else env.sweep.get("heave"), (-30.0, 30.0, 10.0))
    rs = _grid(roll if roll is not None else env.sweep.get("roll"), (-3.0, 3.0, 1.5))
    pairs = axle_pairs(model, axle_scene(model, model.q0, env), env)
    table = {p.name: np.full((len(rs), len(hs)), np.nan) for p in pairs}
    pts: dict[str, list[list[Any]]] = {p.name: [[None] * len(hs) for _ in rs] for p in pairs}
    status = [[Status.OK] * len(hs) for _ in rs]
    for j, h in enumerate(hs):
        prev = None
        for i, r in enumerate(rs):
            pose = solve_axle(model, None if prev is None else prev.q, h, r)
            if not pose.ok:
                status[i][j] = pose.status
                continue
            prev = pose
            for name, (dd, pa, pb) in axle_pair_distances(model, pose.q, env, pairs).items():
                table[name][i, j] = dd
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
        results.append(PairResult(p.name, float(T[i, j]), req, hs[j], rs[i], pa, pb))
    meta = {"tool": f"suspkin {__version__}", "input": src or "<object>",
            "input_sha256": hashlib.sha256(Path(src).read_bytes()).hexdigest() if src else "",
            "envelope": env.source, "corner": f"{model.hardpoints.axle} axle",
            "axes": "bump_mm = axle heave (mm, + up), rack_mm = body roll (deg, + right side down)",
            "grid": f"heave {hs[0]:+g}..{hs[-1]:+g} ({len(hs)}), roll {rs[0]:+g}..{rs[-1]:+g} deg ({len(rs)})",
            "conventions": "ISO 8855 reference frame of the axle file, mm; clearance signed, negative = overlap",
            "rim": env.rim_source, "topology": model.topology_name}
    return ClearanceResult(hs, rs, pairs, table, status, results, env, meta, pts)


__all__ = ["axle_clearance_sweep", "axle_pair_distances", "axle_pairs", "axle_scene"]
