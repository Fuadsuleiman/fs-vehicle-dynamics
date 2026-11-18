"""Before a run: the car's geometry checked for the errors that make the dynamics meaningless (a wheel centre typed
45 mm off tilts the wheel 30 deg; a toe link 15 mm off gives 80 deg/m of bump steer). The same static-alignment and
wheel-axis guards as the hardpoint workbook's Checks sheet (``model.guards``), the bump steer of each axle's corner
map at design and the map's grid points that did not solve in the working range.

``geometry_issues(front_file, rear_file)`` needs only the hardpoint files (fast: the app refuses before a process
starts); ``map_issues(car)`` the built car's corner maps. ``check(...)`` raises ``GeometryRefused`` with every error in
words naming the corner and the points; a run with ``force`` (the app's "Run anyway", the CLI's ``--run-anyway``)
skips it and records the issues as events.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np

from suspkin.model import guards as G

#: |bump steer| at design above this (deg/m) refuses the run (an FS car has a few deg/m; model.guards' limit)
BUMP_STEER_DEG_PER_M = G.BUMP_STEER_DEG_PER_M
#: map grid points that did not solve within this bump (mm) of design, on the straight-ahead rack line, refuse it
MAP_FAILED_WORKING_MM = 20.0
#: the guards that make a run meaningless (static alignment and the wheel axis)
REFUSING = ("camber", "toe", "spin_length", "spin_lateral", "sp_inboard", "wc_outboard", "envelope",
            "tro_outboard")
FIX = "fix the hardpoints first"


class GeometryRefused(ValueError):
    """The run was refused: ``issues`` (dicts: corner, code, points, text) say why."""

    def __init__(self, issues: list[dict[str, Any]]) -> None:
        self.issues = issues
        super().__init__(refusal_text(issues))

    def __reduce__(self) -> Any:                # crosses a process pool (sweeps) with its issues
        return (GeometryRefused, (self.issues,))


def _issue(corner: str, code: str, keys: Iterable[str], text: str, severity: str = "error") -> dict[str, Any]:
    return {"corner": corner, "code": code, "points": list(keys), "text": text, "severity": severity}


def _words(corner: str, g: G.Guard) -> str:
    pts = " and ".join(g.keys[:2]) if g.code != "wc_outboard" else ", ".join(g.keys)
    if g.code in ("camber", "toe"):
        return f"{corner} {g.code} is {g.value:.1f}° (from {pts}): {FIX}"
    if g.code == "spin_lateral":
        return f"{corner} spin axis is {g.value:.1f}° from lateral (from {pts}): {FIX}"
    if g.code == "spin_length":
        return f"{corner} WC and SP are {g.value:.1f} mm apart (the spin axis is undefined): {FIX}"
    if g.code == "sp_inboard":
        return f"{corner} SP is not inboard of WC: {FIX}"
    return f"{corner} {g.text}; {FIX}"


def corner_issues(corners: dict[str, Any]) -> list[dict[str, Any]]:
    """The refusing guards of hardpoint corners (corner id -> ``Hardpoints``, points on the left template). A corner
    generated as its partner's mirror image is checked once, as its partner (``guards.distinct_corners``); a right
    corner given on its own, or a right-only file, is checked."""
    out = []
    for cid, c in G.distinct_corners(corners):
        for g in G.corner_guards(c.points, **G.topology_args(c.topology)):
            if g.severity == "error" and g.code in REFUSING:
                out.append(_issue(cid, g.code, g.keys, _words(cid, g)))
    return out


def geometry_issues(front_file: str | Path, rear_file: str | Path) -> list[dict[str, Any]]:
    """The refusing guards of both axles' hardpoint files."""
    from suspkin.model.hardpoints import load_hardpoints
    out = []
    for f in (front_file, rear_file):
        out += corner_issues(load_hardpoints(f).corners)
    return out


def setup_issues(setup: Any) -> list[dict[str, Any]]:
    """A spring rate of the dynamics setup that looks like another unit (N/m, lbf/in): the run would blow up."""
    out = []
    for ax in ("front", "rear"):
        try:
            v = setup.get(f"springs.{ax}.rate_N_per_mm")
        except Exception:  # noqa: BLE001 - a setup without the key: nothing to check
            continue
        if v is None:
            continue
        for sev, _fid, text in G.car_data_guards({f"spring_rate_{ax}": v}):
            if sev == "error" and "did you mean" in text:
                cid = "FL" if ax == "front" else "RL"
                out.append(_issue(cid, "spring_rate", (), f"the {text}: fix the car data first"))
    return out


def bump_steer_deg_per_m(am: Any) -> float:
    """d(toe)/d(bump) at design (s = 0, straight ahead) of an axle map (left template), deg/m."""
    from suspkin.dynamics.maps import CH
    ir = int(np.argmin(np.abs(np.asarray(am.rack, float)))) if len(am.rack) > 1 else 0
    i0 = int(np.argmin(np.abs(np.asarray(am.s, float))))
    return math.degrees(float(am.D[ir, i0, CH["toe"][0]]))


def map_issues(car: Any) -> list[dict[str, Any]]:
    """Bump steer above ``BUMP_STEER_DEG_PER_M`` and grid points that did not solve in the working range, per axle
    (named by its left corner: the dynamics use each axle's left corner for both sides)."""
    out = []
    for am, cid, link in ((car.maps.front, "FL", "tie rod (TRI, TRO)"), (car.maps.rear, "RL", "toe link (TRI, TRO)")):
        bs = bump_steer_deg_per_m(am)
        if abs(bs) > BUMP_STEER_DEG_PER_M:
            out.append(_issue(cid, "bump_steer", ("TRI", "TRO"),
                              f"{cid} bump steer is {bs:.0f}°/m at design (over {BUMP_STEER_DEG_PER_M:g}°/m): check "
                              "the "
                              f"{link} and the wheel points; {FIX}"))
        bad = sorted({z for r, z in am.failed if abs(r) < 1e-9 and abs(z) <= MAP_FAILED_WORKING_MM})
        if bad:
            out.append(_issue(cid, "map_failed", (),
                              f"the {am.axle} corner does not solve at {', '.join(f'{z:+g}' for z in bad)} mm of bump "
                              f"(within ±{MAP_FAILED_WORKING_MM:g} mm of design): {FIX}"))
    return out


def refusal_text(issues: list[dict[str, Any]]) -> str:
    head = "; ".join(i["text"] for i in issues[:4]) + (f"; and {len(issues) - 4} more" if len(issues) > 4 else "")
    return f"Run refused: {head}. (Run anyway only if you know the geometry is right.)"


def check(car: Any = None, front_file: str | Path | None = None, rear_file: str | Path | None = None,
          force: bool = False, setup: Any = None) -> list[dict[str, Any]]:
    """Every issue of the car (its setup's hardpoint files and spring rates, its corner maps); raises
    ``GeometryRefused`` unless ``force``. Without a car: ``setup`` (its files and springs), or the two files."""
    if car is not None:
        setup = car.setup
    if setup is not None:
        front_file, rear_file = setup.front_file, setup.rear_file
    issues = geometry_issues(front_file, rear_file) if front_file is not None and rear_file is not None else []
    if setup is not None:
        issues += setup_issues(setup)
    if car is not None:
        issues += map_issues(car)
    if issues and not force:
        raise GeometryRefused(issues)
    return issues


# ------------------------------------------------------------------------------------------------ during the run
#: |a_x| or |a_y| above this (g) is not a car: the model failed
ACCEL_MAX_G = 5.0
#: a link's axial force above this (N) is not a car's
LINK_MAX_N = 100e3
#: a tyre or upright force above this (N) in the run: the model failed (checked at every log sample)
UPRIGHT_MAX_N = 100e3
#: body rates above these (deg/s) are a failed model when a corner's forces have also left a car's range (a car
#: rolling over or spinning reaches them with plausible forces: that is a rollover or a spin)
YAW_RATE_MAX_DEG_S = 300.0
ROLL_RATE_MAX_DEG_S = 200.0
#: a body rate above this (deg/s) is a failed model whatever the forces
BODY_RATE_ABSURD_DEG_S = 1000.0

MODEL_FAILED = "model_failed"


def failure_hint(corner: str | None, what: str) -> str:
    """Which inputs to check after a model failure at ``corner`` (``what``: the link or quantity that went first)."""
    if corner is None:
        return "check the hardpoints (static alignment, bump steer) and the car data (spring rates, masses)"
    w = what.lower()
    if "toe" in w or "tie" in w or "track_rod" in w:
        return f"check the {corner} {'tie rod' if corner[0] == 'F' else 'toe link'} and wheel points"
    if "wishbone" in w or "arm" in w:
        return f"check the {corner} wishbone and wheel points"
    if "push" in w or "pull" in w or "rod" in w or "spring" in w or "damper" in w:
        return f"check the {corner} rod, rocker and spring rate"
    return f"check the {corner} wheel points (WC, SP) and the corner's hardpoints"


__all__ = ["ACCEL_MAX_G", "BODY_RATE_ABSURD_DEG_S", "BUMP_STEER_DEG_PER_M", "GeometryRefused", "LINK_MAX_N",
           "MODEL_FAILED", "ROLL_RATE_MAX_DEG_S", "UPRIGHT_MAX_N", "YAW_RATE_MAX_DEG_S", "bump_steer_deg_per_m",
           "check", "corner_issues", "failure_hint", "geometry_issues", "map_issues", "refusal_text", "setup_issues"]
