"""Options libraries: editable YAML presets the user picks from (suspkin.library/1).

* ``rims`` – generic rim and tyre envelopes (10 / 13 in FS, 15–18 in road and race); YOUR MEASUREMENTS TAKE PRIORITY;
* ``bearings`` – rod-end, spherical-bearing, ball-joint and bushing stiffness classes;
* ``brackets`` – chassis bracket stiffness classes;
* ``arb`` – anti-roll-bar materials and bar types;
* ``load_cases`` – load-case sets per category (fs, club_race, road);
* ``thresholds`` – setup-checker threshold presets per category (suspkin.diagnostics);
* ``defaults`` – every tool default (load cases, transmission placards, clearance envelope, compliance classes).

``load_library(name)`` reads the packaged file, or ``<dir>/<name>.yaml`` when the environment variable
``SUSPKIN_LIBRARY`` names a directory holding the user's own copy (a missing file there falls back to the packaged
one). ``preset(name, key)`` returns one preset, ``presets(name)`` the keys; ``default(path)`` a defaults value by dotted
path (``"transmission.warning_deg"``). Everything is plain dicts.
"""
from __future__ import annotations

import copy
import os
from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml

HERE = Path(__file__).resolve().parent
SCHEMA = "suspkin.library/1"
NAMES = ("rims", "bearings", "brackets", "arb", "load_cases", "thresholds", "defaults")


class LibraryError(KeyError):
    """An unknown library or preset (names the known ones)."""


def library_path(name: str) -> Path:
    """The file a library is read from: ``$SUSPKIN_LIBRARY/<name>.yaml`` if it exists, else the packaged one."""
    if name not in NAMES:
        raise LibraryError(f"unknown library '{name}' (known: {list(NAMES)})")
    user = os.environ.get("SUSPKIN_LIBRARY")
    if user:
        p = Path(user) / f"{name}.yaml"
        if p.is_file():
            return p
    return HERE / f"{name}.yaml"


@lru_cache(maxsize=None)
def _read(path: str) -> dict[str, Any]:
    doc = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict) or doc.get("schema") != SCHEMA:
        raise LibraryError(f"{path}: not a {SCHEMA} file")
    return doc


def load_library(name: str) -> dict[str, Any]:
    """The library document (a deep copy: callers may edit it)."""
    return copy.deepcopy(_read(str(library_path(name))))


def presets(name: str) -> list[str]:
    """Preset keys of a library."""
    return list((load_library(name).get("presets") or {}).keys())


def preset(name: str, key: str) -> dict[str, Any]:
    """One preset of a library (a copy); ``LibraryError`` naming the known keys."""
    doc = load_library(name)
    for section in ("presets", "materials", "types"):
        block = doc.get(section) or {}
        if key in block:
            return copy.deepcopy(block[key])
    raise LibraryError(f"library '{name}' has no preset '{key}' (known: {presets(name)})")


def default(path: str) -> Any:
    """A tool default by dotted path in ``defaults.yaml`` (e.g. ``"clearance.rim_preset"``)."""
    node: Any = load_library("defaults")
    for part in path.split("."):
        if not isinstance(node, dict) or part not in node:
            raise LibraryError(f"no tool default '{path}' in {library_path('defaults')}")
        node = node[part]
    return node


__all__ = ["NAMES", "SCHEMA", "LibraryError", "library_path", "load_library", "presets", "preset", "default"]
