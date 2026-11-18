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
import math
import os
import re
import tempfile
import threading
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


_UMASK_LOCK = threading.Lock()


def _new_file_mode() -> int:
    """The mode a new file gets here (0666 less the umask)."""
    with _UMASK_LOCK:
        um = os.umask(0o022)
        os.umask(um)
    return 0o666 & ~um


def write_atomic(path: str | Path, data: str | bytes) -> Path:
    """Write ``data`` (text, written as given: its line endings are kept, or bytes) to ``path`` through a temporary
    file in the same folder and an atomic rename. An existing file keeps its permissions; a new one gets the
    umask's default."""
    p = Path(path).resolve()
    p.parent.mkdir(parents=True, exist_ok=True)
    try:
        mode = p.stat().st_mode & 0o7777
    except FileNotFoundError:
        mode = _new_file_mode()
    fd, tmp = tempfile.mkstemp(prefix=f".{p.name}.", suffix=".tmp", dir=str(p.parent))
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data.encode("utf-8") if isinstance(data, str) else data)
            fh.flush()
            os.fsync(fh.fileno())
        os.chmod(tmp, mode)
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


def _decimals(units: str) -> int:
    """Decimals written for a coordinate in ``units``: 1e-6 mm or finer whatever the unit (6 for mm, 9 for m)."""
    from suspkin.model.frames import UNITS
    return 6 + max(0, math.ceil(math.log10(UNITS.get(units, 1.0)) - 1e-12))


def _num(x: float, nd: int = 6) -> str:
    """A coordinate as written in the hardpoint files: up to ``nd`` decimals, at least one."""
    v = round(float(x), nd)
    if v == 0.0:
        v = 0.0
    s = f"{v:.{nd}f}".rstrip("0")
    return s + "0" if s.endswith(".") else s


def _rel(target: Path, base: Path) -> str:
    """``target`` relative to the folder ``base`` when both sit under one project tree; absolute when the relative
    path would have to climb to the filesystem root or above the home folder (it would break when the folder moves)."""
    t, b = Path(target).resolve(), Path(base).resolve()
    try:
        common = Path(os.path.commonpath([t, b]))
    except ValueError:                                   # another drive on Windows
        return str(t)
    home = Path.home().resolve()
    if t.is_relative_to(b):
        return t.relative_to(b).as_posix()
    if common == Path(common.anchor) or common == home or common in home.parents:
        return str(t)
    try:
        return Path(os.path.relpath(t, b)).as_posix()
    except ValueError:                                   # another drive on Windows
        return str(t)


def _read_text(p: Path) -> str:
    """A file's text with its line endings as they are (CRLF stays CRLF)."""
    return p.read_bytes().decode("utf-8")


def _eol(text: str) -> str:
    return "\r\n" if "\r\n" in text else "\n"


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
    text = _read_text(p)
    if not edits:
        return text, True
    doc = yaml.safe_load(text)
    nd = _decimals(str((doc.get("conventions") or {}).get("units", "mm")))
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
                    lines[-idx + j] = f"{m.group(1)}{_num(v[j], nd)}{m.group(3)}{eol}"
                continue
            ln = lines[idx]
            eol = "\r\n" if ln.endswith("\r\n") else "\n" if ln.endswith("\n") else ""
            body = ln[:len(ln) - len(eol)]
            m = re.match(r"^(\s*" + re.escape(key) + r"\s*:\s*)\[[^\]]*\](\s*(#.*)?)$", body)
            assert m is not None
            lines[idx] = f"{m.group(1)}[{', '.join(_num(x, nd) for x in v)}]{m.group(2)}{eol}"
        return "".join(lines), True
    # fallback: the parsed document, with the header comment kept
    for blk in blocks:
        pts = blk.get("points") or {}
        for key, xyz in edits.items():
            if key in pts:
                pts[key] = [float(_num(x, nd)) for x in _to_file(doc, str(blk.get("side", "left")), xyz)]
    head = "".join(ln for ln in text.splitlines(keepends=True)[:40] if ln.startswith("#"))
    body = yaml.safe_dump(doc, sort_keys=False, allow_unicode=True)
    if _eol(text) == "\r\n":
        body = body.replace("\n", "\r\n")
    return head + body, False


def _file_refs(doc: Any) -> list[str]:
    """Every ``tyre_file`` value of a hardpoint document (the wheel specs of its corners), as written."""
    out: list[str] = []
    if isinstance(doc, Mapping):
        for k, v in doc.items():
            if k == "tyre_file" and isinstance(v, str) and v:
                out.append(v)
            else:
                out += _file_refs(v)
    elif isinstance(doc, list):
        for v in doc:
            out += _file_refs(v)
    return out


def _set_file_refs(doc: Any, new: Mapping[str, str]) -> None:
    if isinstance(doc, Mapping):
        for k, v in list(doc.items()):
            if k == "tyre_file" and isinstance(v, str) and v in new:
                doc[k] = new[v]
            else:
                _set_file_refs(v, new)
    elif isinstance(doc, list):
        for v in doc:
            _set_file_refs(v, new)


def rebase_hardpoint_text(text: str, old_dir: Path, new_dir: Path) -> str:
    """The hardpoint file's text for a copy in ``new_dir``: every relative ``wheel.tyre_file`` rebased from
    ``old_dir`` (the original's folder), so the copy reads the same tyre file. The line is edited in place (comments
    kept); a value the text edit cannot place is written through the parsed document instead."""
    doc = yaml.safe_load(text)
    refs = sorted({r for r in _file_refs(doc) if not Path(r).is_absolute()})
    if not refs or Path(old_dir).resolve() == Path(new_dir).resolve():
        return text
    new = {r: _rel(Path(old_dir) / r, Path(new_dir)) for r in refs}
    out = text
    for r, n in new.items():
        rep = n if re.fullmatch(r"[A-Za-z0-9_./\\:~+-]+", n) else json.dumps(n)
        pat = r"(tyre_file\s*:\s*)(?:'" + re.escape(r.replace("'", "''")) + r"'|\"" + re.escape(r) + r"\"|" + \
            re.escape(r) + r"(?=\s*(?:[,}#\r\n]|$)))"
        out = re.sub(pat, lambda m: m.group(1) + rep, out)
    try:
        ok = sorted(_file_refs(yaml.safe_load(out))) == sorted(new.get(v, v) for v in _file_refs(doc))
    except yaml.YAMLError:
        ok = False
    if ok:
        return out
    _set_file_refs(doc, new)
    head = "".join(ln for ln in text.splitlines(keepends=True)[:40] if ln.startswith("#"))
    body = yaml.safe_dump(doc, sort_keys=False, allow_unicode=True)
    return head + (body.replace("\n", "\r\n") if _eol(text) == "\r\n" else body)


def check_hardpoint_text(text: str, edits: Mapping[str, Any], source: str = "<saved>") -> None:
    """The saved text loads and its left-template points equal the edits (within 1e-4 mm; the numbers are written
    to 1e-6 mm or finer in any unit); SaveError otherwise."""
    from suspkin.model.hardpoints import load_hardpoints_dict
    hf = load_hardpoints_dict(yaml.safe_load(text), source)
    left = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
    for k, v in edits.items():
        d = float(np.max(np.abs(np.asarray(left.points[k], float) - np.asarray(v, float))))
        if d > 1e-4:
            raise SaveError(f"the saved {k} reads back {d:.2e} mm away from the edited value")


# ------------------------------------------------------------------ project files
def _cad_rules(cad: Any) -> dict[str, str]:
    """Per-part rules ({exact instance path: body}) that reproduce the CAD part-to-body assignment on reload; a path
    shared by several parts (identical names) gets ``#occurrence``."""
    def esc(s: str) -> str:
        return re.sub(r"([\[\]*?#])", r"[\1]", s)
    out: dict[str, str] = {}
    count: dict[str, int] = {}
    for p in cad.parts:
        count[str(p.get("path"))] = count.get(str(p.get("path")), 0) + 1
    for p in cad.parts:
        b = cad.assignment.get(p["id"])
        if b is None:
            continue
        key = esc(str(p.get("path") or p.get("name") or p["id"]))
        if count.get(str(p.get("path")), 0) > 1:
            key += f"#{int(p.get('occurrence', 1))}"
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
    if "notes" in raw:
        doc["notes"] = copy.deepcopy(raw["notes"])
    ct = raw.get("check_thresholds")
    if isinstance(ct, str) and ct:
        # the checker limits file stays where it is: its path is rebased to the new folder (as cad.step)
        q = Path(ct)
        doc["check_thresholds"] = _rel(q if q.is_absolute() else (project.base_dir / q), Path(new_path).parent)
    elif ct is not None:
        doc["check_thresholds"] = copy.deepcopy(ct)
    c = raw.get("cad")
    if isinstance(c, Mapping) or cad is not None:
        c = dict(c or {})
        if c.get("step"):
            step = Path(str(c["step"]))
            step = step if step.is_absolute() else (project.base_dir / step)
            c["step"] = _rel(step, Path(new_path).parent)
        elif cad is not None and cad.source.get("step"):
            c["step"] = _rel(Path(str(cad.source["step"])), Path(new_path).parent)
            for k in ("frame", "origin_offset_mm", "length_scale"):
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


def project_text(doc: Mapping[str, Any], path: Path, head: str = "", like: str = "") -> str:
    """A project document as its file type wants it: JSON for a .json path, otherwise YAML after the comment
    header; with the line endings of ``like`` (the file it replaces)."""
    if Path(path).suffix.lower() == ".json":
        out = json.dumps(dict(doc), indent=2) + "\n"
    else:
        out = head + dump(doc)
    if like and _eol(like) == "\r\n":
        out = out.replace("\r\n", "\n").replace("\n", "\r\n")
    return out


def _axle_edits(edits: Mapping[str, Mapping[str, Any]], same: bool) -> tuple[dict[str, Any] | None, list[str]]:
    """For front and rear in one file: the single edit set that file can take (None when the two axles' edits
    differ, so one file cannot hold both), and the points that differ."""
    if not same:
        return None, []
    f, r = dict(edits["front"]), dict(edits["rear"])
    keys = sorted(set(f) | set(r))
    diff = [k for k in keys if k not in f or k not in r or not np.allclose(f[k], r[k], atol=1e-9)]
    return (f if not diff else None), diff


# ------------------------------------------------------------------ the kinematics session
def save_kinematics(s: Any, path: str | Path | None = None, overwrite: bool = False) -> dict[str, Any]:
    """Save the open car. ``path`` None: write the hardpoint edits into the car's own files and the CAD assignment
    into its project file (refused for bundled files, and for a car opened without a project file when the CAD
    assignment changed). ``path``: Save as a project file there, with the hardpoint files beside it
    (``<stem>_front.yaml``, ``<stem>_rear.yaml``); existing files there are replaced only with ``overwrite``; the
    session then works on the saved copy.

    The session lock is held from the snapshot of the edits to the reload, so an edit that arrives meanwhile waits
    and lands on the saved files; only the edits that were saved are cleared. When the front and rear axle are the
    same file, Save writes one file only if both axles carry the same edits (else Save as writes two files)."""
    from suspkin.model.hardpoints import load_hardpoints
    s._need()
    with s._lock:
        proj = s.project
        edits = {ax: {k: list(map(float, v)) for k, v in s.edits[ax].items()} for ax in ("front", "rear")}
        cad_dirty = bool(getattr(s, "cad_dirty", False)) and s.cad is not None
        # the alignment setups and the car data live in the project file (never in the hardpoint files)
        proj_dirty = bool(getattr(s, "project_dirty", False))
        same = Path(proj.corners["front"]).resolve() == Path(proj.corners["rear"]).resolve()
        one, differ = _axle_edits(edits, same)
        notes: list[str] = []
        written: list[str] = []
        if path is None:
            if same and differ and (edits["front"] or edits["rear"]):
                name = Path(proj.corners["front"]).name
                raise SaveError(f"the front and rear axle are the same hardpoint file ({name}) and their edits differ "
                                f"({', '.join(differ)}): one file cannot hold both. Use Save as, "
                                "which writes a file per axle")
            targets = [Path(proj.corners[ax]) for ax in ("front", "rear") if edits[ax]]
            if cad_dirty or proj_dirty:
                if proj.path is None:
                    what = "the CAD part assignment" if cad_dirty else "the alignment setups and the car data"
                    raise SaveError(f"this car was opened from its hardpoint files, without a project file: use Save "
                                    f"as to keep {what}")
                targets.append(Path(proj.path))
            _refuse_bundled(targets)
            axes = ["front"] if same else ["front", "rear"]
            for ax in axes:
                if not edits[ax]:
                    continue
                f = Path(proj.corners[ax])
                text, kept = hardpoints_with_edits(f, edits[ax])
                check_hardpoint_text(text, edits[ax], str(f))
                write_atomic(f, text)
                written.append(str(f))
                if not kept:
                    notes.append(f"{f.name}: its corner block is not laid out as the saver expects, so the file was "
                                 "rewritten from its parsed content and its comments (except the header) were removed")
            if cad_dirty or proj_dirty:
                old = _read_text(Path(proj.path))
                doc = project_document(proj, Path(proj.path), proj.corners, s.cad if cad_dirty else None)
                head = "".join(ln for ln in old.splitlines(keepends=True) if ln.startswith("#")).replace("\r\n", "\n") \
                    or header("Project")
                write_atomic(proj.path, project_text(doc, Path(proj.path), head, old))
                written.append(str(proj.path))
            s.files = {ax: load_hardpoints(proj.corners[ax]) for ax in ("front", "rear")}
            _clear_saved(s, edits)
            s.cad_dirty = False
            s.project_dirty = False
            s._rebuild()
            return {"saved": written, "notes": notes, "path": str(proj.path or proj.corners["front"])}
        # Save as
        p = Path(path).expanduser().resolve()
        if p.suffix.lower() not in (".yaml", ".yml", ".json"):
            p = p.with_name(p.name + ".yaml")             # car_v1.5 -> car_v1.5.yaml, never car_v1.yaml
        split = not same or one is None
        if split:
            outs = {"front": p.with_name(f"{p.stem}_front.yaml"), "rear": p.with_name(f"{p.stem}_rear.yaml")}
        else:
            outs = {"front": p.with_name(f"{p.stem}_corners.yaml"), "rear": p.with_name(f"{p.stem}_corners.yaml")}
        _refuse_bundled([p, *outs.values()])
        own = {Path(proj.corners[ax]).resolve() for ax in ("front", "rear")}
        if proj.path:
            own.add(Path(proj.path).resolve())
        if p in own:
            raise SaveError(f"{p.name} is this car's own file: Save as needs a new project file name")
        exists = [q.name for q in {p, *outs.values(), p.with_name(f"{p.stem}.dynsetup.yaml")} if q.exists()]
        if exists and not overwrite:
            raise SaveError(f"already exist: {', '.join(sorted(exists))}. Replace them?")
        texts = {}
        for ax in ("front", "rear"):
            text, kept = hardpoints_with_edits(proj.corners[ax], edits[ax])
            text = rebase_hardpoint_text(text, Path(proj.corners[ax]).parent, outs[ax].parent)
            if edits[ax]:
                check_hardpoint_text(text, edits[ax], str(outs[ax]))
            if not kept:
                notes.append(f"{outs[ax].name}: rewritten from the parsed file (comments other than the header were "
                             "removed)")
            texts[ax] = text
        doc = project_document(proj, p, outs, s.cad)
        for ax in (("front", "rear") if split else ("front",)):
            write_atomic(outs[ax], texts[ax])
            written.append(str(outs[ax]))
        write_atomic(p, project_text(doc, p, header("Project", str(proj.path or ""))))
        written.append(str(p))
        cad = s.cad
        late = {ax: {k: v for k, v in s.edits[ax].items() if k not in edits[ax] or
                     not np.allclose(v, edits[ax][k], atol=1e-12)} for ax in ("front", "rear")}
        s.open(path=str(p))
        if any(late.values()):                            # cannot happen under the lock; kept for safety
            s.edits = late
            s._rebuild()
        if cad is not None:
            s.cad = cad                                   # the parts stay loaded; their assignment is now saved
        s.cad_dirty = False
        s.project_dirty = False
        return {"saved": written, "notes": notes, "path": str(p)}


def _clear_saved(s: Any, saved: Mapping[str, Mapping[str, Any]]) -> None:
    """Drop the session edits that were written (same point, same value); any other edit stays, now relative to the
    reloaded files."""
    for ax in ("front", "rear"):
        keep = {}
        for k, v in s.edits[ax].items():
            if k in saved[ax] and np.allclose(v, saved[ax][k], atol=1e-12):
                continue
            keep[k] = v
        s.edits[ax] = keep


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
            p = p.with_name(p.name + ".yaml")             # car_v1.5 -> car_v1.5.yaml, never car_v1.yaml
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
        rows = json.loads(recent_path().read_text(encoding="utf-8"))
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
