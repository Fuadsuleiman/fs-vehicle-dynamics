"""What moves this: the single hardpoint moves that change one geometry number by a wanted amount, ranked by how
little they move, each with what else it changes.

A designer who wants "the front roll centre 10 mm lower" has sixteen points and three directions to try. The
sensitivity matrix of the corner (``sensitivity.hardpoints``: exact first derivatives of every output with respect
to every hardpoint coordinate) answers which coordinates do it at all; this module turns it into a list of moves:

1. the linear estimate, move = wanted change / (d target / d coordinate), for every coordinate of every point;
2. moves longer than ``max_move`` are dropped (a 60 mm move is a new suspension, and the derivative no longer holds);
3. the shortest are re-solved on the moved geometry: the move is corrected by a secant step so the target change is
   met on the nonlinear model, and every other number is read from the moved geometry, not from the derivative.

Nothing is optimised and nothing is hidden: one point, one direction, one number. The static camber and toe are not
in the list of numbers: they are set with the adjusters on the built car, and moving the hub carries the wheel with
it (the ``CARRY`` rule of the stack-up).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from suspkin.model import build_corner
from suspkin.outputs.pose import solve_pose
from suspkin.sensitivity.hardpoints import CARRY, OUTPUTS, hardpoint_sensitivity, with_coordinates

#: The numbers that can be asked for and that are reported as side effects: id -> (label, unit, digits).
TARGETS: dict[str, tuple[str, str, int]] = {
    "krc_height_mm": ("Roll centre height", "mm", 1),
    "bump_camber_deg_per_m": ("Camber gain in bump", "deg/m", 1),
    "bump_steer_deg_per_m": ("Bump steer", "deg/m", 2),
    "motion_ratio": ("Motion ratio", "-", 3),
    "caster_deg": ("Caster", "deg", 2),
    "kpi_deg": ("Kingpin inclination", "deg", 2),
    "scrub_radius_mm": ("Scrub radius", "mm", 1),
    "trail_mm": ("Mechanical trail", "mm", 1),
    "swing_arm_slope": ("Track change per mm of bump", "mm/mm", 4),
}

#: Points that are not design freedoms of the linkage: the spin-axis and contact points follow the hub.
NOT_MOVED = ("SP", "CP")

#: Plain names of the directions of the left corner in the car's frame (x forward, y left, z up).
DIRECTIONS = (("forward", "rearward"), ("outboard", "inboard"), ("up", "down"))

#: A side effect smaller than this share of the number's own size is not worth a line (and at least these absolute
#: amounts, in the number's unit).
SIDE_FLOOR: dict[str, float] = {
    "krc_height_mm": 0.5, "bump_camber_deg_per_m": 0.5, "bump_steer_deg_per_m": 0.05, "motion_ratio": 0.005,
    "caster_deg": 0.05, "kpi_deg": 0.05, "scrub_radius_mm": 0.3, "trail_mm": 0.3, "swing_arm_slope": 0.01,
}


class MovesError(ValueError):
    """A request that cannot be answered (unknown number, no change asked, geometry does not solve)."""


@dataclass
class Move:
    point: str
    axis: int
    move_mm: float
    direction: str
    achieved: float
    linear_move_mm: float
    after: dict[str, float]
    side: dict[str, float]
    xyz_after: list[float]
    xyz_after_cad: list[float]
    move_cad: list[float]
    verified: bool

    def to_dict(self) -> dict[str, Any]:
        return {"point": self.point, "axis": "xyz"[self.axis], "move_mm": self.move_mm, "direction": self.direction,
                "achieved": self.achieved, "linear_move_mm": self.linear_move_mm, "after": self.after,
                "side": self.side, "xyz_after": self.xyz_after, "xyz_after_cad": self.xyz_after_cad,
                "move_cad": self.move_cad, "verified": self.verified}


@dataclass
class Moves:
    target: str
    change: float
    base: dict[str, float]
    moves: list[Move]
    too_long: int
    no_effect: int
    max_move_mm: float
    cad_axes: str
    notes: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        label, unit, digits = TARGETS[self.target]
        return {"target": self.target, "label": label, "unit": unit, "digits": digits, "change": self.change,
                "base": self.base, "moves": [m.to_dict() for m in self.moves], "too_long": self.too_long,
                "no_effect": self.no_effect, "max_move_mm": self.max_move_mm, "cad_axes": self.cad_axes,
                "notes": self.notes,
                "targets": [{"id": k, "label": v[0], "unit": v[1], "digits": v[2]} for k, v in TARGETS.items()]}


def _left(hf: Any) -> Any:
    left = [c for c in hf.corners.values() if c.side == "left"]
    if not left:
        raise MovesError("the hardpoint file has no left corner")
    return left[0]


def values(model: Any) -> dict[str, float]:
    """The target numbers of a corner at its design position; raises ``MovesError`` when it does not solve."""
    pose = solve_pose(model)
    if not pose.ok:
        raise MovesError("the geometry does not solve at its design position")
    out = {}
    for name in TARGETS:
        try:
            out[name] = float(OUTPUTS[name](model, pose.q, pose.p))
        except Exception:  # noqa: BLE001 (a number this topology does not have: no motion ratio without a spring)
            out[name] = math.nan
    return out


def _cad(hf: Any) -> tuple[Any, str]:
    from suspkin.forces.structure import CadFrame
    frame = CadFrame.from_file(hf)
    conv = getattr(hf, "conventions", None) or {}
    axes = conv.get("cad_axes") if isinstance(conv, dict) else None
    if str(conv.get("frame", "ISO8855")).upper() == "CAD_AXES" and isinstance(axes, dict):
        text = f"the file's axes: forward {axes.get('forward')}, up {axes.get('up')}"
    else:
        text = "the car's axes: x forward, y left, z up"
    return frame, text


def what_moves(hf: Any, target: str, change: float, max_move: float = 25.0, top: int = 12,
               points: Any = None) -> Moves:
    """The single-coordinate moves of the left corner of ``hf`` that change ``target`` by ``change`` (in the number's
    unit), shortest first. ``max_move`` (mm) bounds a move; ``top`` bounds the list."""
    if target not in TARGETS:
        raise MovesError(f"unknown number '{target}': one of {', '.join(TARGETS)}")
    if isinstance(change, bool) or not isinstance(change, (int, float)) or not math.isfinite(float(change)) or change == 0:
        raise MovesError("the wanted change must be a number other than zero")
    if not 1.0 <= float(max_move) <= 100.0:
        raise MovesError("the longest move allowed must be between 1 and 100 mm")
    change = float(change)
    hp = _left(hf)
    model = build_corner(hp)
    base = values(model)
    if not math.isfinite(base[target]):
        raise MovesError(f"this axle has no {TARGETS[target][0].lower()}")
    names = [n for n in TARGETS if math.isfinite(base[n])]
    keys = [k for k in hp.points if k not in NOT_MOVED and (points is None or k in points)]
    S = hardpoint_sensitivity(model, tuple(names), points=keys)
    if S.status.name != "OK":
        raise MovesError("the sensitivities could not be computed at the design position")
    it = names.index(target)
    frame, cad_axes = _cad(hf)
    cand: list[tuple[float, str, int, float]] = []
    too_long = no_effect = 0
    scale = max(abs(change), 1e-12)
    for j, lab in enumerate(S.labels):
        s = float(S.matrix[it, j])
        key, ax = lab.split(".")
        if not math.isfinite(s) or abs(s) * max_move < 1e-3 * scale:
            no_effect += 1
            continue
        mv = change / s
        if abs(mv) > max_move:
            too_long += 1
            continue
        cand.append((abs(mv), key, "xyz".index(ax), mv))
    cand.sort()
    moves: list[Move] = []

    def evaluate(key: str, axis: int, mv: float) -> dict[str, float] | None:
        try:
            m2 = build_corner(with_coordinates(hp, {(key, axis): mv}, CARRY), model.drivers)
            return values(m2)
        except Exception:  # noqa: BLE001 (the moved geometry does not assemble: not a usable move)
            return None

    for _, key, axis, mv0 in cand[: max(int(top), 1) * 2]:
        mv, after, verified = mv0, evaluate(key, axis, mv0), False
        if after is not None and math.isfinite(after[target]):
            got = after[target] - base[target]
            for _ in range(3):                                   # secant steps on the nonlinear model
                if abs(got - change) <= 0.01 * scale or got * change <= 0:
                    break
                nxt = mv * change / got
                if abs(nxt) > max_move:
                    break
                a2 = evaluate(key, axis, nxt)
                if a2 is None or not math.isfinite(a2[target]):
                    break
                mv, after, got = nxt, a2, a2[target] - base[target]
            verified = abs(got - change) <= 0.05 * scale
        if after is None or not verified:
            continue
        side = {}
        for n in names:
            if n == target:
                continue
            d = after[n] - base[n]
            if math.isfinite(d) and abs(d) >= SIDE_FLOOR[n]:
                side[n] = d
        p0 = np.asarray(hp.points[key], float)
        p1 = p0.copy()
        p1[axis] += mv
        d = np.zeros(3)
        d[axis] = mv
        moves.append(Move(key, axis, float(mv), DIRECTIONS[axis][0 if mv > 0 else 1], float(after[target] - base[target]),
                          float(mv0), {n: after[n] for n in names}, side, [float(v) for v in p1],
                          [float(v) for v in frame.point(p1)], [float(v) for v in frame.vector(d)], True))
        if len(moves) >= top:
            break
    moves.sort(key=lambda m: (abs(m.move_mm), len(m.side)))
    notes = []
    if not moves:
        notes.append(f"No single point reaches this within {max_move:g} mm. Ask for a smaller change, allow a longer "
                     f"move, or change two points together in the design search.")
    if too_long:
        notes.append(f"{too_long} coordinate{'s' if too_long != 1 else ''} would need more than {max_move:g} mm and "
                     f"{'are' if too_long != 1 else 'is'} left out.")
    notes.append("Each line moves one point in one direction on the left side; the right side mirrors it. Camber and "
                 "toe are reset with the adjusters after a move and are not listed.")
    return Moves(target, change, {n: base[n] for n in names}, moves, too_long, no_effect, float(max_move), cad_axes, notes)


__all__ = ["DIRECTIONS", "Move", "Moves", "MovesError", "NOT_MOVED", "TARGETS", "values", "what_moves"]
