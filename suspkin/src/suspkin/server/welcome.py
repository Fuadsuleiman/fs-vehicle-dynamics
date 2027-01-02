"""The desktop app's start screen: a new car from a bundled template, and which recent project files still exist.

* ``new_from_template(path, template)`` copies a bundled example car (by default the generic FS car) to a new
  project file the user chose: the project at ``path`` and its hardpoint files beside it (``<stem>_front.yaml``,
  ``<stem>_rear.yaml``), written by the same code as Save as, so the copy opens, edits and saves like any project.
  The new project is named after the file (or its folder for ``project.yaml``). Existing files are replaced only
  with ``overwrite``; the bundled data folder is never written.
* ``existing(paths)`` says which of the given files exist (the start screen flags recent projects that moved).
"""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

from suspkin.server.session import Session, SessionError, examples

#: the template used when the request names none
DEFAULT_TEMPLATE = "generic_fs_car"
#: longest accepted path (characters) and most paths per existence query
MAX_PATH = 4096
MAX_PATHS = 50


def _path(v: Any, what: str) -> Path:
    if not isinstance(v, str) or not v.strip():
        raise SessionError(f"give the {what} as a file path")
    if len(v) > MAX_PATH or "\x00" in v:
        raise SessionError(f"the {what} is not a valid file path")
    p = Path(v.strip()).expanduser()
    if not p.is_absolute():
        raise SessionError(f"the {what} must be a full path (for example C:\\cars\\my_car.yaml or /home/me/my_car.yaml)")
    return p


def new_from_template(path: Any, template: Any = None, overwrite: Any = False) -> dict[str, Any]:
    """Copy the template car to the project file ``path``; returns ``{path, saved, name, template}``."""
    from suspkin.app.saving import SaveError, save_kinematics
    p = _path(path, "new project file")
    if p.exists() and p.is_dir():
        raise SessionError(f"{p} is a folder: give the new project file's name inside it")
    if p.suffix.lower() not in (".yaml", ".yml"):
        p = p.with_name(p.name + ".yaml")                 # car_v1.5 -> car_v1.5.yaml
    tid = DEFAULT_TEMPLATE if template in (None, "") else template
    if not isinstance(tid, str):
        raise SessionError("template must be an example id")
    ex = examples()
    if tid not in ex:
        raise SessionError(f"unknown template '{tid}' (known: {', '.join(sorted(ex))})")
    if not isinstance(overwrite, bool):
        raise SessionError("overwrite must be true or false")
    s = Session()
    s.open(example=tid)
    name = p.parent.name if p.stem.lower() == "project" and p.parent.name else p.stem
    s.project = replace(s.project, name=name)
    try:
        r = save_kinematics(s, str(p), overwrite)
    except SaveError as exc:
        raise SessionError(str(exc)) from None
    return {"path": r["path"], "saved": r["saved"], "name": name, "template": tid}


def existing(paths: Any) -> dict[str, Any]:
    """``{"exists": [bool per path]}``: True for a path that is an existing file."""
    if not isinstance(paths, list) or not all(isinstance(x, str) for x in paths):
        raise SessionError("paths must be a list of file paths")
    if len(paths) > MAX_PATHS:
        raise SessionError(f"at most {MAX_PATHS} paths per request")
    out = []
    for x in paths:
        try:
            out.append(bool(x) and len(x) <= MAX_PATH and "\x00" not in x and Path(x).expanduser().is_file())
        except OSError:
            out.append(False)
    return {"exists": out}


def cad_available() -> bool:
    """True when STEP files can be read (OpenCascade is installed).

    Asked by the start screen every time it shows, so it must not load the kernel: importing OpenCascade takes 10 to
    30 s (longer from a network drive) with the interpreter lock held, and every other request (open a project, list
    the examples) waited behind it. The module is looked up, not imported; the import happens when a STEP file is
    actually read."""
    import importlib.util
    try:
        return importlib.util.find_spec("OCP") is not None
    except (ImportError, ValueError):
        return False
