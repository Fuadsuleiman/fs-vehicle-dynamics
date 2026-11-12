"""Checker thresholds: a preset of the options library (``suspkin/library/thresholds.yaml``: fs, club_race, road)
over the ``common`` values, with the user's overrides on top (a YAML file or a dict). Ranges are [lo, hi]."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml

from suspkin.library import load_library

DEFAULT_PRESET = "fs"


class ThresholdError(ValueError):
    """A bad threshold file or an unknown preset or key."""


@dataclass
class Thresholds:
    """Resolved thresholds. ``values`` holds every key; ``sources`` says where each came from (preset name,
    'common' or the user file)."""

    preset: str
    values: dict[str, Any]
    sources: dict[str, str] = field(default_factory=dict)

    def range(self, key: str) -> tuple[float, float]:
        """A [lo, hi] range; ±inf where a side is open (null in YAML)."""
        v = self.values.get(key)
        if not isinstance(v, (list, tuple)) or len(v) != 2:
            raise ThresholdError(f"threshold '{key}' is not a [lo, hi] range (preset {self.preset})")
        lo = -math.inf if v[0] is None else float(v[0])
        hi = math.inf if v[1] is None else float(v[1])
        return lo, hi

    def num(self, key: str) -> float:
        v = self.values.get(key)
        try:
            return float(v)
        except (TypeError, ValueError) as exc:
            raise ThresholdError(f"threshold '{key}' must be a number (preset {self.preset})") from exc

    def travel(self) -> dict[str, float]:
        t = dict(self.values.get("travel") or {})
        return {k: float(v) for k, v in t.items()}

    def text(self, key: str, unit: str = "") -> str:
        lo, hi = self.range(key)
        f = lambda x: "-inf" if x == -math.inf else ("inf" if x == math.inf else f"{x:g}")  # noqa: E731
        return f"[{f(lo)}, {f(hi)}] {unit}".strip()


def load_thresholds(preset: str | None = None, overrides: str | Path | Mapping[str, Any] | None = None) -> Thresholds:
    """Thresholds for ``preset`` (default fs) from the library, with ``overrides`` (a YAML path or a mapping, which
    may itself name a ``preset:``) on top. Unknown keys in the overrides are an error (a typo would otherwise be a
    silently ignored limit)."""
    lib = load_library("thresholds")
    ov: dict[str, Any] = {}
    src_name = "user"
    if overrides is not None:
        if isinstance(overrides, Mapping):
            ov = dict(overrides)
        else:
            p = Path(overrides)
            try:
                ov = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
            except (OSError, yaml.YAMLError) as exc:
                raise ThresholdError(f"cannot read thresholds {p}: {exc}") from exc
            if not isinstance(ov, Mapping):
                raise ThresholdError(f"{p}: not a mapping")
            src_name = str(p)
            ov = dict(ov)
    preset = str(ov.pop("preset", None) or preset or DEFAULT_PRESET)
    ov.pop("schema", None)
    if preset not in lib["presets"]:
        raise ThresholdError(f"unknown threshold preset '{preset}' (known: {sorted(lib['presets'])})")
    vals: dict[str, Any] = {}
    srcs: dict[str, str] = {}
    for k, v in (lib.get("common") or {}).items():
        vals[k], srcs[k] = v, "common"
    for k, v in lib["presets"][preset].items():
        vals[k], srcs[k] = v, preset
    bad = sorted(set(ov) - set(vals))
    if bad:
        raise ThresholdError(f"unknown threshold keys {bad} (known: {sorted(vals)})")
    for k, v in ov.items():
        if k == "travel" and isinstance(v, Mapping):
            vals[k] = {**vals.get("travel", {}), **v}
        else:
            vals[k] = v
        srcs[k] = src_name
    return Thresholds(preset, vals, srcs)


__all__ = ["DEFAULT_PRESET", "ThresholdError", "Thresholds", "load_thresholds"]
