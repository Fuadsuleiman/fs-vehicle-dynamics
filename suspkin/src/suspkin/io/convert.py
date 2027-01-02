"""Generic frame and units converter: named points from any CAD axis convention into the reference frame (ISO 8855,
mm; s01 "Transforms into our frame") and back. Nothing here is tied to one CAD package or car.

A CAD convention is given by which CAD axis points forward and which points up (``forward='+Z', up='+Y'``); the
rotation follows (left = up × forward, a proper rotation for any right-handed CAD frame; ``frames.rotation_from_axes``).
A left-handed CAD export (rare: a mirrored assembly) is handled with ``mirror_lateral=True``. ``origin`` is the
reference origin (ground, centreline, front axle line) written in CAD coordinates and units.

Point tables are CSV with a header ``name,x,y,z`` (extra columns kept as text), or YAML ``{name: [x, y, z]}``.
"""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml
from numpy.typing import NDArray

from suspkin.model.frames import UNITS, rotation_from_axes

Arr = NDArray[np.float64]


class ConvertError(ValueError):
    """A bad point table or convention (the message names it)."""


def convention_rotation(forward: str = "+X", up: str = "+Z") -> Arr:
    """R (CAD → ISO 8855) from the CAD axis codes of the forward and up directions."""
    try:
        return rotation_from_axes(forward, up)
    except ValueError as exc:
        raise ConvertError(str(exc)) from exc


def to_iso(points: Mapping[str, Sequence[float]], forward: str = "+X", up: str = "+Z", units: str = "mm",
           origin: Sequence[float] = (0.0, 0.0, 0.0), mirror_lateral: bool = False) -> dict[str, Arr]:
    """Points (CAD frame, CAD units) → reference frame, mm: r = s R (r_cad − o) (then y → −y when mirrored)."""
    if units not in UNITS:
        raise ConvertError(f"units '{units}' unknown; use one of {sorted(UNITS)}")
    R = convention_rotation(forward, up)
    o = np.asarray(origin, float)
    out = {}
    for k, v in points.items():
        a = np.asarray(v, float)
        if a.shape != (3,) or not np.all(np.isfinite(a)):
            raise ConvertError(f"point {k}: not a finite [x, y, z]")
        r = UNITS[units] * (R @ (a - o))
        if mirror_lateral:
            r[1] = -r[1]
        out[str(k)] = r
    return out


def from_iso(points: Mapping[str, Sequence[float]], forward: str = "+X", up: str = "+Z", units: str = "mm",
             origin: Sequence[float] = (0.0, 0.0, 0.0), mirror_lateral: bool = False) -> dict[str, Arr]:
    """The inverse of ``to_iso``: reference-frame mm → CAD frame and units."""
    if units not in UNITS:
        raise ConvertError(f"units '{units}' unknown; use one of {sorted(UNITS)}")
    R = convention_rotation(forward, up)
    o = np.asarray(origin, float)
    out = {}
    for k, v in points.items():
        r = np.asarray(v, float).copy()
        if mirror_lateral:
            r[1] = -r[1]
        out[str(k)] = R.T @ (r / UNITS[units]) + o
    return out


def read_points(path: str | Path) -> dict[str, Arr]:
    """A point table: CSV (name,x,y,z) or YAML {name: [x, y, z]}, or a hardpoint file: its first corner's points in
    the reference frame (ISO 8855, mm), the file's own frame, units and origin applied (``load_hardpoints``)."""
    p = Path(path)
    if not p.is_file():
        raise ConvertError(f"{p}: file not found")
    if p.suffix.lower() == ".csv":
        with p.open(newline="", encoding="utf-8") as fh:
            rd = csv.DictReader(fh)
            need = {"name", "x", "y", "z"}
            if rd.fieldnames is None or not need <= {f.strip().lower() for f in rd.fieldnames}:
                raise ConvertError(f"{p}: the header must contain name,x,y,z")
            out = {}
            for i, row in enumerate(rd):
                row = {k.strip().lower(): (v or "").strip() for k, v in row.items() if k}
                if not row.get("name"):
                    continue
                try:
                    out[row["name"]] = np.array([float(row["x"]), float(row["y"]), float(row["z"])])
                except ValueError as exc:
                    raise ConvertError(f"{p} row {i + 2} ({row['name']}): {exc}") from exc
            return out
    try:
        doc = yaml.safe_load(p.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ConvertError(f"{p}: YAML error {exc}") from exc
    if isinstance(doc, Mapping) and "corners" in doc:
        from suspkin.model.hardpoints import HardpointError, load_hardpoints_dict
        try:
            first = str((doc["corners"] or [{}])[0].get("id"))
            hf = load_hardpoints_dict(doc, str(p))
        except (HardpointError, KeyError, IndexError, TypeError, AttributeError) as exc:
            raise ConvertError(f"{p}: not a valid hardpoint file ({exc})") from exc
        c = hf.corners.get(first) or next(iter(hf.corners.values()))
        return {str(k): np.asarray(v, float) for k, v in c.points.items()}
    if not isinstance(doc, Mapping):
        raise ConvertError(f"{p}: expected a mapping name -> [x, y, z]")
    return {str(k): np.asarray(v, float) for k, v in doc.items()}


def write_points(path: str | Path, points: Mapping[str, Sequence[float]], digits: int = 6) -> Path:
    """Write a point table (CSV or YAML by extension)."""
    p = Path(path)
    if p.suffix.lower() == ".csv":
        with p.open("w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["name", "x", "y", "z"])
            for k, v in points.items():
                w.writerow([k] + [f"{float(x):.{digits}f}" for x in v])
    else:
        p.write_text(yaml.safe_dump({k: [round(float(x), digits) for x in v] for k, v in points.items()},
                                    sort_keys=False, default_flow_style=None), encoding="utf-8")
    return p


def convert_file(src: str | Path, dst: str | Path, forward: str = "+X", up: str = "+Z", units: str = "mm",
                 origin: Sequence[float] = (0.0, 0.0, 0.0), mirror_lateral: bool = False, inverse: bool = False) -> \
        dict[str, Any]:
    """Convert a point table between a CAD convention and the reference frame (``inverse``: reference → CAD).
    Returns {'points': n, 'rotation': R rows, 'scale': s}."""
    pts = read_points(src)
    fn = from_iso if inverse else to_iso
    out = fn(pts, forward, up, units, origin, mirror_lateral)
    write_points(dst, out)
    return {"points": len(out), "rotation": convention_rotation(forward, up).tolist(), "scale": UNITS[units]}


__all__ = ["ConvertError", "convention_rotation", "to_iso", "from_iso", "read_points", "write_points", "convert_file"]
