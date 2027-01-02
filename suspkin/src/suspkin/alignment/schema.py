"""The ``alignment`` block of a project file (docs/alignment.md "Schema").

```yaml
alignment:
  adjusters:                      # optional, per axle; every key has a default
    front:
      camber_shim: {shim_mm: 1.0, stack_mm: 3.0, axis: [0, 1, 0], range_mm: [-10, 10]}
      toe_link: {pitch_mm: 1.25, range_turns: [-8, 8]}
      rod: {pitch_mm: 1.25, range_turns: [-10, 10]}
      caster: {spacer_mm: 2.0, range_mm: [-10, 10]}      # only when the car has caster spacers
  active: wet                     # the setup the app shows and simulates (default: baseline)
  setups:
    baseline: {}                  # every adjuster at its CAD setting
    wet:
      front: {camber_shim_mm: 1.0, toe_turns: -0.5}      # both corners of the axle (linked)
      rear: {rod_turns: 1.0}
      corners: {FR: {camber_shim_mm: 1.5}}              # an unlinked corner: its own values on top of the axle's
      note: free text
      symmetric: true             # unlinked right corners: use the left setting for both sides (symmetric model)
```

``baseline`` is the CAD geometry and holds no settings. ``symmetric`` is the user's acceptance that the kinematic
model and the simulation, which are symmetric, use each axle's left-corner settings for an unlinked right corner that
differs; without it the checks and the simulation of such a setup are refused.

Settings are changes from the CAD geometry: ``camber_shim_mm`` the shim stack at the upper ball joint (mm, more
shims positive), ``toe_turns`` the tie rod / toe link (rod-end turns, longer positive: "out"), ``rod_turns`` the push or
pullrod (turns, longer positive), ``caster_mm`` the upper wishbone moved along its pivot axis by spacers (mm, forward
positive). A missing key is 0.
"""
from __future__ import annotations

import copy
import math
import re
from typing import Any, Mapping

#: setting keys of a corner and their units
SETTING_KEYS = {"camber_shim_mm": "mm", "toe_turns": "turns", "rod_turns": "turns", "caster_mm": "mm"}
#: target readout -> the adjuster that sets it
TARGETS = {"camber_deg": "camber_shim_mm", "toe_deg": "toe_turns", "ride_height_mm": "rod_turns",
           "caster_deg": "caster_mm"}
CORNER_AXLE = {"FL": "front", "FR": "front", "RL": "rear", "RR": "rear"}

DEFAULTS: dict[str, dict[str, Any]] = {
    "camber_shim": {"shim_mm": 1.0, "stack_mm": None, "axis": None, "range_mm": [-10.0, 10.0]},
    "toe_link": {"pitch_mm": 1.25, "thread": "single", "range_turns": [-8.0, 8.0]},
    "rod": {"pitch_mm": 1.25, "thread": "single", "range_turns": [-10.0, 10.0]},
}
CASTER_DEFAULT = {"spacer_mm": 2.0, "range_mm": [-10.0, 10.0]}
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.\-]{0,39}$")


def default_alignment() -> dict[str, Any]:
    """The block of a project without one: default adjusters, one 'baseline' setup (the CAD geometry), active."""
    return {"adjusters": {}, "active": "baseline", "setups": {"baseline": {}}}


def axle_adjusters(block: Mapping[str, Any] | None, axle: str) -> dict[str, Any]:
    """The adjusters of an axle with every default filled in; ``caster`` is None unless declared."""
    given = ((block or {}).get("adjusters") or {}).get(axle) or {}
    out: dict[str, Any] = {}
    for k, d in DEFAULTS.items():
        out[k] = {**copy.deepcopy(d), **dict(given.get(k) or {})}
    cs = given.get("caster")
    out["caster"] = None if not cs else {**CASTER_DEFAULT, **(cs if isinstance(cs, Mapping) else {})}
    out["declared"] = sorted(k for k in given if given.get(k))
    return out


def corner_settings(setup: Mapping[str, Any] | None, corner: str) -> dict[str, float]:
    """The settings of one corner in a named setup: the axle's values with the corner's own on top (missing = 0)."""
    setup = setup or {}
    out = {k: 0.0 for k in SETTING_KEYS}
    for src in (setup.get(CORNER_AXLE[corner]) or {}, (setup.get("corners") or {}).get(corner) or {}):
        for k, v in src.items():
            if k in SETTING_KEYS and isinstance(v, (int, float)) and not isinstance(v, bool):
                out[k] = float(v)
    return out


def linked(setup: Mapping[str, Any] | None, corner: str) -> bool:
    """True when the corner follows its axle (no per-corner values)."""
    return corner not in ((setup or {}).get("corners") or {})


def _finite(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def validate_alignment(block: Any) -> list[str]:
    """Every problem with an ``alignment`` block, as messages (empty = valid)."""
    if block is None:
        return []
    if not isinstance(block, Mapping):
        return ["alignment must be a mapping {adjusters, setups, active}"]
    issues: list[str] = []
    for k in block:
        if k not in ("adjusters", "setups", "active", "note"):
            issues.append(f"alignment: unknown key '{k}' (adjusters, setups, active)")
    adj = block.get("adjusters") or {}
    if not isinstance(adj, Mapping):
        issues.append("alignment.adjusters must map front / rear to their adjusters")
        adj = {}
    known = {"camber_shim": {"shim_mm", "stack_mm", "axis", "range_mm", "at"},
             "toe_link": {"pitch_mm", "range_turns", "thread"}, "rod": {"pitch_mm", "range_turns", "thread"},
             "caster": {"spacer_mm", "range_mm"}}
    for ax, a in adj.items():
        if ax not in ("front", "rear"):
            issues.append(f"alignment.adjusters.{ax}: unknown axle (front, rear)")
            continue
        if not isinstance(a, Mapping):
            issues.append(f"alignment.adjusters.{ax} must be a mapping")
            continue
        for name, spec in a.items():
            where = f"alignment.adjusters.{ax}.{name}"
            if name not in known:
                issues.append(f"{where}: unknown adjuster (camber_shim, toe_link, rod, caster)")
                continue
            if name == "caster" and spec is True:
                continue
            if not isinstance(spec, Mapping):
                issues.append(f"{where} must be a mapping")
                continue
            for k, v in spec.items():
                if k not in known[name]:
                    issues.append(f"{where}.{k}: unknown key (known: {sorted(known[name])})")
                elif k == "thread":
                    if v not in ("single", "turnbuckle"):
                        issues.append(f"{where}.thread must be single (one rod end turns) or turnbuckle (left and "
                                      "right hand threads: twice the pitch per turn)")
                elif k == "at":
                    if v != "upper_ball_joint":
                        issues.append(f"{where}.at: the shims are modelled at the upper ball joint (upper_ball_joint)")
                elif k == "axis":
                    if v is not None and not (isinstance(v, list) and len(v) == 3 and all(_finite(x) for x in v)
                                              and any(abs(float(x)) > 1e-9 for x in v)):
                        issues.append(f"{where}.axis must be a nonzero [x, y, z] direction (left template)")
                elif k in ("range_mm", "range_turns"):
                    if not (isinstance(v, list) and len(v) == 2 and all(_finite(x) for x in v) and v[0] < v[1]):
                        issues.append(f"{where}.{k} must be [low, high] with low < high")
                elif k == "stack_mm":
                    if v is not None and not (_finite(v) and float(v) >= 0):
                        issues.append(f"{where}.stack_mm must be a number >= 0 (the CAD shim stack)")
                elif not (_finite(v) and float(v) > 0):
                    issues.append(f"{where}.{k} must be a positive number")
    setups = block.get("setups") or {}
    if not isinstance(setups, Mapping):
        issues.append("alignment.setups must map a setup name to its settings")
        setups = {}
    for name, st in setups.items():
        where = f"alignment.setups.{name}"
        if not isinstance(name, str) or not NAME_RE.match(name):
            issues.append(f"{where}: a setup name is 1 to 40 letters, digits, spaces, '-', '_' or '.'")
        if st is None:
            continue
        if not isinstance(st, Mapping):
            issues.append(f"{where} must be a mapping")
            continue
        if name == "baseline" and any(k != "note" for k in st):
            issues.append("alignment.setups.baseline is the CAD geometry and holds no settings: put them in a named "
                          "setup")
        for k, v in st.items():
            if k == "note":
                if not isinstance(v, str):
                    issues.append(f"{where}.note must be text")
            elif k == "symmetric":
                if not isinstance(v, bool):
                    issues.append(f"{where}.symmetric must be true (use the left setting for both sides) or false")
            elif k in ("front", "rear"):
                issues += _settings_issues(f"{where}.{k}", v)
            elif k == "corners":
                if not isinstance(v, Mapping):
                    issues.append(f"{where}.corners must map FL, FR, RL, RR to settings")
                    continue
                for c, cv in v.items():
                    if c not in CORNER_AXLE:
                        issues.append(f"{where}.corners.{c}: unknown corner (FL, FR, RL, RR)")
                    else:
                        issues += _settings_issues(f"{where}.corners.{c}", cv)
            else:
                issues.append(f"{where}.{k}: unknown key (front, rear, corners, symmetric, note)")
    act = block.get("active")
    if act is not None and act not in setups and act != "baseline":
        issues.append(f"alignment.active '{act}' is not one of the setups ({', '.join(map(str, setups)) or 'none'})")
    return issues


def _settings_issues(where: str, v: Any) -> list[str]:
    if v is None:
        return []
    if not isinstance(v, Mapping):
        return [f"{where} must be a mapping of settings ({', '.join(SETTING_KEYS)})"]
    out = []
    for k, x in v.items():
        if k not in SETTING_KEYS:
            out.append(f"{where}.{k}: unknown setting (known: {', '.join(SETTING_KEYS)})")
        elif not _finite(x):
            out.append(f"{where}.{k} must be a finite number")
    return out


__all__ = ["CASTER_DEFAULT", "CORNER_AXLE", "DEFAULTS", "SETTING_KEYS", "TARGETS", "axle_adjusters",
           "corner_settings", "default_alignment", "linked", "validate_alignment"]
