"""Server side of the "What moves this" tab: single hardpoint moves for a wanted change of one geometry number
(``design.moves``) on the open car, with its unsaved edits."""
from __future__ import annotations

import math
from typing import Any

from suspkin.server.session import SessionError, finite


def _clean(d: Any) -> Any:
    if isinstance(d, dict):
        return {k: _clean(v) for k, v in d.items()}
    if isinstance(d, (list, tuple)):
        return [_clean(v) for v in d]
    if isinstance(d, float):
        return finite(d)
    return d


def _axle(s: Any, body: dict[str, Any]) -> str:
    axle = str(body.get("axle", "front"))
    if axle not in ("front", "rear") or axle not in s.models:
        raise SessionError("axle must be 'front' or 'rear' of the open car")
    return axle


def info(s: Any) -> dict[str, Any]:
    """The numbers that can be asked for, with their value now on each axle."""
    from suspkin.design.moves import TARGETS, MovesError, values
    from suspkin.model import build_corner
    from suspkin.server.session import _left
    s._need()
    axles: dict[str, Any] = {}
    for axle in ("front", "rear"):
        if axle not in s.models:
            continue
        try:
            axles[axle] = _clean(values(build_corner(_left(s.edited(axle)))))
        except (MovesError, Exception):  # noqa: BLE001
            axles[axle] = {}
    return {"targets": [{"id": k, "label": v[0], "unit": v[1], "digits": v[2]} for k, v in TARGETS.items()],
            "axles": axles, "generation": s.generation}


def find(s: Any, body: dict[str, Any]) -> dict[str, Any]:
    """``{axle, target, change, max_move_mm?}`` -> the ranked moves. Nothing is changed: the app applies a chosen
    move as an ordinary point edit (``xyz_after``), which can be undone."""
    from suspkin.design.moves import MovesError, what_moves
    s._need()
    axle = _axle(s, body)

    def num(key: str, default: float | None = None) -> float:
        v = body.get(key, default)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise SessionError(f"'{key}' must be a finite number")
        return float(v)
    try:
        res = what_moves(s.edited(axle), str(body.get("target", "")), num("change"), max_move=num("max_move_mm", 25.0))
    except MovesError as exc:
        raise SessionError(str(exc)) from None
    out = _clean(res.to_dict())
    out["axle"] = axle
    out["generation"] = s.generation
    return out


__all__ = ["find", "info"]
