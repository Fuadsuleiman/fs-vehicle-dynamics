"""Server side of the Steering tab: the Ackermann designer on the open car (``design.steering``)."""
from __future__ import annotations

import math
from typing import Any, Callable

from suspkin.server.session import SessionError, finite


def _clean(d: Any) -> Any:
    if isinstance(d, dict):
        return {k: _clean(v) for k, v in d.items()}
    if isinstance(d, (list, tuple)):
        return [_clean(v) for v in d]
    if isinstance(d, float):
        return finite(d)
    return d


def design(s: Any, body: dict[str, Any], progress: Callable[[float, str], None] | None = None) -> dict[str, Any]:
    """Solve the outer tie-rod point for ``{target_pct, rack_travel_mm, keep, inner_deg?, keep_bump_steer?}`` on the
    open car's front axle (with its unsaved edits and the active alignment setup). Nothing is changed: the app applies
    the returned ``tro_after`` as an ordinary point edit, which can be undone."""
    from suspkin.design.steering import SteeringDesignError, design_ackermann
    s._need()

    def num(key: str, default: float | None = None) -> float:
        v = body.get(key, default)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
            raise SessionError(f"'{key}' must be a finite number")
        return float(v)
    hf = s.edited("front")
    vm = s._vm
    rack = num("rack_travel_mm", finite(hf.vehicle_value("max_rack_travel_mm")) or 30.0)
    inner = body.get("inner_deg")
    width = None
    try:
        from suspkin.server.session import _left
        width = s._wheel(_left(hf), s.models["front"], s.project.corners["front"]).get("width_mm")
    except Exception:  # noqa: BLE001
        width = None
    proj = (s.project.vehicle if s.project else {}) or {}
    try:
        res = design_ackermann(hf, num("target_pct"), rack, float(vm.wheelbase_mm), float(vm.track_mm("front")),
                               keep=str(body.get("keep", "ratio")), inner_deg=None if inner is None else num("inner_deg"),
                               keep_bump_steer=bool(body.get("keep_bump_steer", True)), tyre_width=width,
                               c_factor=proj.get("c_factor_mm_per_rev"), progress=progress)
    except SteeringDesignError as exc:
        raise SessionError(str(exc)) from None
    out = _clean(res.to_dict())
    out["generation"] = s.generation
    out["stated_rack_travel_mm"] = finite(hf.vehicle_value("max_rack_travel_mm"))
    return out


__all__ = ["design"]
