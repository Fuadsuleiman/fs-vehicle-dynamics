"""Saving a design: hardpoint edits written back to the hardpoint YAML files (comments, key order, number style
and the file's own frame and units kept), the project file (corners, the CAD part-to-body assignment), and the
simulation setup; every write is atomic, and the bundled examples are never overwritten (they need Save as).

Hardpoint files are edited as text: each edited point's line ``KEY: [x, y, z]`` inside its corner's ``points:``
block is replaced, the value converted from the reference frame (ISO 8855, mm, left-wheel template) to the file's
frame, units and origin (and mirrored for a right-side corner). A file whose points are not one flow list per line
is rewritten from its parsed document instead (comments other than the header are then lost; the result says so).
"""
from __future__ import annotations

import copy
import json
import os
import re
import tempfile
import time
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import yaml


class SaveError(ValueError):
    """A save that cannot be done as asked (user-facing message)."""


# ------------------------------------------------------------------ files
def bundled_root() -> Path:
    """The bundled data folder (examples, the synthetic tyre): never overwritten."""
    env = os.environ.get("SUSPKIN_DATA")
    return (Path(env) if env else Path(__file__).resolve().parents[3] / "data").resolve()


def is_bundled(path: str | Path) -> bool:
    p = Path(path).resolve()
    root = bundled_root()
    return p == root or root in p.parents


def write_atomic(path: str | Path, text: str) -> Path:
    """Write ``text`` to ``path`` through a temporary file in the same folder and an atomic rename."""
    p = Path(path).resolve()
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{p.name}.", suffix=".tmp", dir=str(p.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, p)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return p


def _refuse_bundled(paths: list[Path]) -> None:
    bad = [str(p) for p in paths if is_bundled(p)]
    if bad:
        raise SaveError(f"{Path(bad[0]).name} is a bundled example and is never overwritten: use Save as to write "
                        "your own copy")


def _num(x: float) -> str:
    """A coordinate as written in the hardpoint files: up to 6 decimals, at least one."""
    v = round(float(x), 6)
    if v == 0.0:
        v = 0.0
    s = f"{v:.6f}".rstrip("0")
    return s + "0" if s.endswith(".") else s


def _rel(target: Path, base: Path) -> str:
    try:
        return os.path.relpath(Path(target).resolve(), Path(base).resolve())
    except ValueError:                                   # another drive on Windows
        return str(Path(target).resolve())


# ------------------------------------------------------------------ hardpoint files
def _file_frame(doc: Mapping[str, Any]) -> tuple[Any, str, Any]:
    from suspkin.model.hardpoints import _frame_of
    conv = doc.get("conventions") or {}
    issues: list[Any] = []
    frame = _frame_of(conv, issues)
    if frame is None:
        raise SaveError("the hardpoint file's conventions.frame cannot be read")
    return frame, str(conv.get("units", "mm")), conv.get("origin_offset") or (0.0, 0.0, 0.0)


def _to_file(doc: Mapping[str, Any], side: str, xyz_ref: Any) -> list[float]:
    from suspkin.model.frames import from_reference
    frame, units, off = _file_frame(doc)
    v = np.asarray(xyz_ref, float).copy()
    if side == "right":
        v[1] = -v[1]                                     # the template is the left wheel (s01 mirroring)
    return [float(x) for x in from_reference({"p": v}, frame, units, off)["p"]]


def hardpoints_with_edits(path: str | Path, edits: Mapping[str, Any]) -> tuple[str, bool]:
    """The hardpoint file's text with the left-template ``edits`` ({point key: xyz, reference frame, mm}) applied to
    every corner block that carries points; (text, comments_kept)."""
    p = Path(path)
    text = p.read_text(encoding="utf-8")
    if not edits:
        return text, True
    doc = yaml.safe_load(text)
    blocks = doc.get("corners") or []
    lines = text.splitlines(keepends=True)
    todo: list[tuple[int, str, list[float]]] = []
    ok = True
    for blk in blocks:
        cid = str(blk.get("id"))
        side = str(blk.get("side", "left"))
        pts = blk.get("points") or {}
        start = next((i for i, ln in enumerate(lines)
                      if re.match(r"^\s*-\s+id:\s*['\"]?" + re.escape(cid) + r"['\"]?\s*(#.*)?$", ln)), None)
        if start is None:
            ok = False
            break
        ind_item = len(lines[start]) - len(lines[start].lstrip(" "))
        end = next((i for i in range(start + 1, len(lines))
                    if lines[i].strip() and not lines[i].lstrip().startswith("#")
                    and len(lines[i]) - len(lines[i].lstrip(" ")) <= ind_item), len(lines))
        pl = next((i for i in range(start, end) if re.match(r"^\s*points:\s*(#.*)?$", lines[i])), None)
        if pl is None:
            ok = False
            break
        ind_pts = len(lines[pl]) - len(lines[pl].lstrip(" "))
        pend = next((i for i in range(pl + 1, end) if lines[i].strip() and not lines[i].lstrip().startswith("#")
                     and len(lines[i]) - len(lines[i].lstrip(" ")) <= ind_pts), end)
        for key, xyz in edits.items():
            if key not in pts:
                continue
            flow = r"^\s*" + re.escape(key) + r"\s*:\s*\[[^\]]*\]\s*(#.*)?$"
            idx = next((i for i in range(pl + 1, pend) if re.match(flow, lines[i].rstrip("\r\n"))), None)
            if idx is not None:
                todo.append((idx, key, _to_file(doc, side, xyz)))
                continue
            # block style: "KEY:" then three "- number" lines
            kl = next((i for i in range(pl + 1, pend)
                       if re.match(r"^\s*" + re.escape(key) + r"\s*:\s*(#.*)?$", lines[i].rstrip("\r\n"))), None)
            item = r"^(\s*-\s*)([-+0-9.eE]+)(\s*(#.*)?)$"
            if kl is None or kl + 3 >= len(lines) + 1 or \
                    not all(re.match(item, lines[kl + j].rstrip("\r\n")) for j in (1, 2, 3)):
                ok = False
                break
            todo.append((-(kl + 1), key, _to_file(doc, side, xyz)))
        if not ok:
            break
    if ok:
        for idx, key, v in todo:
            if idx < 0:                                   # block-style list: one number per line
                for j in range(3):
                    ln = lines[-idx + j]
                    eol = "\r\n" if ln.endswith("\r\n") else "\n" if ln.endswith("\n") else ""
                    m = re.match(r"^(\s*-\s*)([-+0-9.eE]+)(\s*(#.*)?)$", ln[:len(ln) - len(eol)])
                    assert m is not None
                    lines[-idx + j] = f"{m.group(1)}{_num(v[j])}{m.group(3)}{eol}"
                continue
            ln = lines[idx]
            eol = "\r\n" if ln.endswith("\r\n") else "\n" if ln.endswith("\n") else ""
            body = ln[:len(ln) - len(eol)]
            m = re.match(r"^(\s*" + re.escape(key) + r"\s*:\s*)\[[^\]]*\](\s*(#.*)?)$", body)
            assert m is not None
            lines[idx] = f"{m.group(1)}[{', '.join(_num(x) for x in v)}]{m.group(2)}{eol}"
        return "".join(lines), True
    # fallback: the parsed document, with the header comment kept
    for blk in blocks:
        pts = blk.get("points") or {}
        for key, xyz in edits.items():
            if key in pts:
                pts[key] = [float(_num(x)) for x in _to_file(doc, str(blk.get("side", "left")), xyz)]
    head = "".join(ln for ln in text.splitlines(keepends=True)[:40] if ln.startswith("#"))
    return head + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), False


def check_hardpoint_text(text: str, edits: Mapping[str, Any], source: str = "<saved>") -> None:
    """The saved text loads and its left-template points equal the edits (within the 1e-6 mm of the written
    numbers); SaveError otherwise."""
    from suspkin.model.hardpoints import load_hardpoints_dict
    hf = load_hardpoints_dict(yaml.safe_load(text), source)
    left = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    for k, v in edits.items():
        d = float(np.max(np.abs(np.asarray(left.points[k], float) - np.asarray(v, float))))
        if d > 1e-4:
            raise SaveError(f"the saved {k} reads back {d:.2e} mm away from the edited value")


# ------------------------------------------------------------------ project files
def _cad_rules(cad: Any) -> dict[str, str]:
    """Per-part rules ({exact instance path: body}) that reproduce the CAD part-to-body assignment on reload."""
    def esc(s: str) -> str:
        return re.sub(r"([\[\]*?])", r"[\1]", s)
    out: dict[str, str] = {}
    for p in cad.parts:
        b = cad.assignment.get(p["id"])
        if b is None:
            continue
        key = esc(str(p.get("path") or p.get("name") or p["id"]))
        out[key] = b
    return out


def project_document(project: Any, new_path: Path, corners: Mapping[str, Path], cad: Any = None) -> dict[str, Any]:
    """The project document for ``new_path``: the project's own content with every path rebased to the new folder,
    the corners replaced, and the CAD assignment as rules."""
    from dataclasses import replace
    pr = replace(project, path=Path(new_path).resolve(), corners={k: Path(v).resolve() for k, v in corners.items()})
    doc = pr.to_document()
    raw = dict(project.raw or {})
    # run records stay inside the project folder: the same relative folder beside the new file
    rd = raw.get("results_dir", "runs")
    doc["results_dir"] = rd if isinstance(rd, str) and not Path(rd).is_absolute() and ".." not in Path(rd).parts \
        else "runs"
    for k in ("notes", "check_thresholds"):
        if k in raw:
            doc[k] = copy.deepcopy(raw[k])
    c = raw.get("cad")
    if isinstance(c, Mapping) or cad is not None:
        c = dict(c or {})
        if c.get("step"):
            step = Path(str(c["step"]))
            step = step if step.is_absolute() else (project.base_dir / step)
            c["step"] = _rel(step, Path(new_path).parent)
        elif cad is not None and cad.source.get("step"):
            c["step"] = _rel(Path(str(cad.source["step"])), Path(new_path).parent)
            for k in ("frame", "origin_offset_mm"):
                if cad.source.get(k) is not None:
                    c[k] = cad.source[k]
        if cad is not None:
            c["assign"] = _cad_rules(cad)
        doc["cad"] = c
    return doc


def header(kind: str, source: str = "") -> str:
    from suspkin import __version__ as v
    return (f"# {kind}, saved by suspkin {v} on {time.strftime('%Y-%m-%d %H:%M')}"
            + (f" (from {source})" if source else "") + "\n")


def dump(doc: Mapping[str, Any]) -> str:
    return yaml.safe_dump(dict(doc), sort_keys=False, allow_unicode=True, width=120)


# ------------------------------------------------------------------ the kinematics session
def save_kinematics(s: Any, path: str | Path | None = None) -> dict[str, Any]:
    """Save the open car. ``path`` None: write the hardpoint edits into the car's own files and the CAD assignment
    into its project file (refused for bundled files and for a car opened without a project file when the CAD
    assignment changed). ``path``: Save as a project file there, with the hardpoint files beside it
    (``<stem>_front.yaml``, ``<stem>_rear.yaml``); the session then works on the saved copy."""
    from suspkin.model.hardpoints import load_hardpoints
    s._need()
    proj = s.project
    edits = {ax: dict(s.edits[ax]) for ax in ("front", "rear")}
    cad_dirty = bool(getattr(s, "cad_dirty", False)) and s.cad is not None
    notes: list[str] = []
    written: list[str] = []
    if path is None:
        targets = [Path(proj.corners[ax]) for ax in ("front", "rear") if edits[ax]]
        if cad_dirty:
            if proj.path is None:
                raise SaveError("this car was opened from its hardpoint files, without a project file: use Save as "
                                "to keep the CAD part assignment")
            targets.append(Path(proj.path))
        _refuse_bundled(targets)
        for ax in ("front", "rear"):
            if not edits[ax]:
                continue
            f = Path(proj.corners[ax])
            text, kept = hardpoints_with_edits(f, edits[ax])
            check_hardpoint_text(text, edits[ax], str(f))
            write_atomic(f, text)
            written.append(str(f))
            if not kept:
                notes.append(f"{f.name}: its points are not one list per line, so the file was rewritten and its "
                             "comments (except the header) are gone")
        if cad_dirty:
            doc = project_document(proj, Path(proj.path), proj.corners, s.cad)
            head = "".join(ln for ln in Path(proj.path).read_text(encoding="utf-8").splitlines(keepends=True)
                           if ln.startswith("#")) or header("Project")
            write_atomic(proj.path, head + dump(doc))
            written.append(str(proj.path))
        with s._lock:
            s.files = {ax: load_hardpoints(proj.corners[ax]) for ax in ("front", "rear")}
            s.edits = {"front": {}, "rear": {}}
            s.cad_dirty = False
            s._rebuild()
        return {"saved": written, "notes": notes, "path": str(proj.path or proj.corners["front"])}
    # Save as
    p = Path(path).expanduser().resolve()
    if p.suffix.lower() not in (".yaml", ".yml"):
        p = p.with_suffix(".yaml")
    same = Path(proj.corners["front"]).resolve() == Path(proj.corners["rear"]).resolve()
    outs = {"front": p.with_name(f"{p.stem}_front.yaml"), "rear": p.with_name(f"{p.stem}_rear.yaml")}
    if same:
        outs = {"front": p.with_name(f"{p.stem}_corners.yaml"), "rear": p.with_name(f"{p.stem}_corners.yaml")}
    _refuse_bundled([p, *outs.values()])
    texts = {}
    for ax in ("front", "rear"):
        text, kept = hardpoints_with_edits(proj.corners[ax], edits[ax])
        if edits[ax]:
            check_hardpoint_text(text, edits[ax], str(outs[ax]))
        if not kept:
            notes.append(f"{outs[ax].name}: rewritten from the parsed file (comments other than the header are gone)")
        texts[ax] = text
    doc = project_document(proj, p, outs, s.cad)
    for ax in ("front", "rear"):
        write_atomic(outs[ax], texts[ax])
        written.append(str(outs[ax]))
    write_atomic(p, header("Project", str(proj.path or "")) + dump(doc))
    written.append(str(p))
    cad = s.cad
    s.open(path=str(p))
    if cad is not None:
        s.cad = cad                                       # the parts stay loaded; their assignment is now saved
    s.cad_dirty = False
    return {"saved": written, "notes": notes, "path": str(p)}


# ------------------------------------------------------------------ the simulation setup
def setup_document(raw: Mapping[str, Any], old_base: Path, new_dir: Path) -> dict[str, Any]:
    """The setup document with its file references (car, tyre, ARB geometry) rebased from ``old_base`` to
    ``new_dir``."""
    doc = copy.deepcopy(dict(raw))

    def rb(v: Any) -> Any:
        if not v:
            return v
        q = Path(str(v))
        q = q if q.is_absolute() else (Path(old_base) / q)
        return _rel(q.resolve(), new_dir)
    car = doc.get("car") or {}
    for k in ("project", "front", "rear"):
        if car.get(k):
            car[k] = rb(car[k])
    if isinstance(doc.get("tyre"), dict) and doc["tyre"].get("file"):
        doc["tyre"]["file"] = rb(doc["tyre"]["file"])
    for ax in ("front", "rear"):
        g = ((doc.get("arb") or {}).get(ax) or {})
        if isinstance(g.get("geometry"), str):
            g["geometry"] = rb(g["geometry"])
    return doc


def save_setup(sim: Any, path: str | Path | None = None, project: str | Path | None = None) -> dict[str, Any]:
    """Save the simulation setup: to its own file (``path`` None; refused for a bundled example or a setup that has
    no file yet), or Save as ``path``. ``project`` (Save as of the whole design) points the setup's car at that
    project file."""
    from suspkin.dynamics.setup import setup_from_dict
    sim._ensure()
    if path is None:
        src = Path(str(sim.source))
        if not (src.suffix.lower() in (".yaml", ".yml") and src.is_file()):
            raise SaveError("this setup has no file yet: use Save as")
        _refuse_bundled([src])
        p = src
    else:
        p = Path(path).expanduser().resolve()
        if p.suffix.lower() not in (".yaml", ".yml"):
            p = p.with_suffix(".yaml")
        _refuse_bundled([p])
    doc = setup_document(sim.raw, Path(sim.base_dir), p.parent)
    if project is not None:
        doc["car"] = {"project": _rel(Path(project), p.parent)}
    setup_from_dict(doc, p.parent, str(p))                     # validates before writing
    write_atomic(p, header("Simulation setup") + dump(doc))
    with sim._lock:
        sim.raw, sim.raw0 = doc, copy.deepcopy(doc)
        sim.base_dir, sim.source = p.parent, str(p)
        sim._tyre_info = None
        st = dict(sim.car_status)
        st.update({"mode": "file", "message": ""})
        sim.car_status = st
    return {"saved": [str(p)], "path": str(p)}


# ------------------------------------------------------------------ recent files
def recent_path() -> Path:
    env = os.environ.get("SUSPKIN_RECENT")
    return Path(env) if env else Path.home() / ".suspkin" / "recent.json"


def recent(limit: int = 10) -> list[dict[str, Any]]:
    """Recently opened or saved files that still exist, newest first."""
    try:
        rows = json.loads(recent_path().read_text())
    except (OSError, ValueError):
        return []
    return [r for r in rows if isinstance(r, dict) and Path(str(r.get("path", ""))).is_file()][:limit]


def add_recent(path: str | Path, kind: str, name: str = "") -> None:
    p = str(Path(path).resolve())
    rows = [r for r in recent(50) if r.get("path") != p]
    rows.insert(0, {"path": p, "kind": kind, "name": name or Path(p).stem, "time": time.strftime("%Y-%m-%d %H:%M")})
    try:
        write_atomic(recent_path(), json.dumps(rows[:20], indent=1))
    except OSError:
        pass
