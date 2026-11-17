"""Visual extras of the desktop app: wheel and rim sizes, rigid body transforms per pose, CAD parts around the
linkage, clearance between nominated pairs and axial link forces under a load case.

No kinematics here beyond bookkeeping, as in ``session``:

* body transforms are rigid fits (Kabsch) of the engine's solved points of each body onto the same points at the
  design pose, so a CAD part attached to a body moves exactly as the engine's points of that body;
* CAD meshes come from ``suspkin.cad.pick.assembly.load_assembly`` (the picking loader: instances, global
  placements, the viewing mesh), cached on disk by the file's SHA-256 and the tessellation tolerance;
* clearance uses ``suspkin.clearance`` (the scene of capsules, rod ends and the car's own rim, the envelope file and
  the analytic distance functions); CAD parts join the scene as meshes carried by their body;
* forces use ``suspkin.forces`` (``vehicle_from``, ``tyre_loads``, ``corner_loads``) at each corner's current pose.

Frames: ISO 8855 body frame, mm. Corner points and transforms are on each axle's left template (plus the axle
offset) unless a function says otherwise; a right corner is the mirror (y -> -y) of the template, and its transform
is ``M T M`` with ``M = diag(1, -1, 1)``.
"""
from __future__ import annotations

import fnmatch
import hashlib
import math
import os
import re
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

#: default visual rim when a corner has no rim in its wheel spec (drawn and labelled as a default)
DEFAULT_RIM_DIAMETER_MM = 330.2          # 13 in bead seat
DEFAULT_RIM_WIDTH_MM = 177.8             # 7 in
DEFAULT_SPOKES = 5
DEFAULT_TYRE_WIDTH_MM = 200.0

#: points never used for a body fit (the contact point is not fixed in the upright)
_NOT_FITTED = {"CP"}

CORNER_NAMES = {"FL": "front left", "FR": "front right", "RL": "rear left", "RR": "rear right"}
BODY_NAMES = {"upright": "upright and wheel", "lower_wishbone": "lower wishbone", "upper_wishbone": "upper wishbone",
              "tie_rod": "tie rod", "toe_link": "toe link", "pushrod": "pushrod", "pullrod": "pullrod",
              "rocker": "rocker", "damper": "damper", "damper_body": "damper body", "damper_shaft": "damper shaft",
              "rack": "steering rack", "chassis": "chassis"}

#: two-point bodies that rotate about their first point instead of moving with the midpoint: a coil-over's body
#: stays on its chassis eye and its shaft on its moving eye while the damper length changes (the spring and the
#: whole damper, body "damper", keep the midpoint)
ANCHORED = {"damper_body", "damper_shaft"}


def _f(x: Any, nd: int = 6) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


# ================================================================================================= wheels

def read_tyre_file(path: str | Path) -> dict[str, float]:
    """UNLOADED_RADIUS and WIDTH of a tyre property file (``.tir``, MF-Tyre / PAC format), in mm. The file's
    [UNITS] LENGTH (meter, mm, ...) is honoured; values without a unit section are taken as metres (the format's
    default). Raises ValueError when neither field is present."""
    txt = Path(path).read_text(errors="ignore", encoding="utf-8")
    scale = 1000.0
    m = re.search(r"^\s*LENGTH\s*=\s*'?([A-Za-z]+)'?", txt, re.M | re.I)
    if m:
        u = m.group(1).lower()
        scale = {"meter": 1000.0, "metre": 1000.0, "m": 1000.0, "mm": 1.0, "millimeter": 1.0, "millimetre": 1.0,
                 "inch": 25.4, "in": 25.4}.get(u, 1000.0)
    out: dict[str, float] = {}
    for key, name in (("UNLOADED_RADIUS", "unloaded_radius_mm"), ("WIDTH", "width_mm"),
                      ("RIM_RADIUS", "rim_radius_mm"), ("RIM_WIDTH", "rim_width_mm"), ("ASPECT_RATIO", "aspect_ratio")):
        m = re.search(rf"^\s*{key}\s*=\s*([-+0-9.eE]+)", txt, re.M)
        if m:
            v = float(m.group(1))
            out[name] = v if name == "aspect_ratio" else v * scale
    if "unloaded_radius_mm" not in out and "width_mm" not in out:
        raise ValueError(f"{path}: no UNLOADED_RADIUS or WIDTH in the tyre file")
    return out


def wheel_geometry(hp: Any, model: Any, base_dir: str | Path | None = None) -> dict[str, Any]:
    """Tyre and rim sizes for drawing a corner's wheel (never used in a result).

    Sources, first found wins: the wheel spec's ``tyre_file`` (UNLOADED_RADIUS, WIDTH, RIM_RADIUS), its ``tyre``
    block (``unloaded_radius_mm`` or ``outer_diameter_mm``, ``width_mm`` or ``section_width_mm``,
    ``aspect_ratio``, ``rim_diameter_mm``), the ``rim_preset`` of the rims library (tyre and rim); otherwise a
    labelled default sized from the loaded radius. The rim comes from ``wheel.rim`` (parameters or a preset) or the
    preset, with ``spokes`` (default 5) and ``offset`` (mm, + outboard)."""
    from suspkin.library import preset as _preset

    spec = dict(getattr(hp, "wheel_spec", None) or {})
    R_L = float(model.loaded_radius)
    lib: dict[str, Any] = {}
    if spec.get("rim_preset"):
        try:
            lib = dict(_preset("rims", str(spec["rim_preset"])))
        except Exception:  # noqa: BLE001 - an unknown preset: the default size, labelled
            lib = {}
    # ---- rim
    rim_src, rim = "", None
    r = spec.get("rim")
    if isinstance(r, Mapping) and "preset" in r:
        try:
            rim = {**dict(_preset("rims", str(r["preset"]))["rim"]), **{k: v for k, v in r.items() if k != "preset"}}
            rim_src = f"wheel spec: rim preset {r['preset']}"
        except Exception:  # noqa: BLE001
            rim = None
    elif isinstance(r, Mapping):
        rim, rim_src = dict(r), "wheel spec: rim"
    if rim is None and lib.get("rim"):
        rim, rim_src = dict(lib["rim"]), f"wheel spec: preset {spec['rim_preset']}"
    rim_default = rim is None
    if rim is not None and "flange_radius" in rim:
        rim_d = 2.0 * float(rim["flange_radius"])
        rim_w = float(rim.get("width", DEFAULT_RIM_WIDTH_MM)) + 2.0 * float(rim.get("flange_width", 0.0))
        barrel = float(rim.get("barrel_radius", 0.9 * rim_d / 2))
    elif rim is not None and "diameter_mm" in rim:
        rim_d, rim_w = float(rim["diameter_mm"]), float(rim.get("width_mm", DEFAULT_RIM_WIDTH_MM))
        barrel = 0.9 * rim_d / 2
    else:
        rim_d, rim_w, barrel = DEFAULT_RIM_DIAMETER_MM, DEFAULT_RIM_WIDTH_MM, 0.9 * DEFAULT_RIM_DIAMETER_MM / 2
        rim_default = True
    offset = float((rim or {}).get("offset", (rim or {}).get("offset_mm", 0.0)) or 0.0)
    spokes = int((rim or {}).get("spokes", spec.get("spokes", DEFAULT_SPOKES)))
    # ---- tyre
    t_src, R_out, width, ar = "", None, None, None
    tf = spec.get("tyre_file")
    if tf:
        p = Path(str(tf))
        if not p.is_absolute() and base_dir is not None:
            p = Path(base_dir) / p
        try:
            tv = read_tyre_file(p)
            R_out, width = tv.get("unloaded_radius_mm"), tv.get("width_mm")
            if tv.get("rim_radius_mm") and rim_default:
                rim_d, rim_default = 2.0 * tv["rim_radius_mm"], False
                rim_src = f"tyre file {p.name}: RIM_RADIUS"
            ar = tv.get("aspect_ratio")
            t_src = f"tyre file {p.name}: UNLOADED_RADIUS, WIDTH"
        except (OSError, ValueError) as exc:
            t_src = f"tyre file not read ({exc})"
    ty = spec.get("tyre") if isinstance(spec.get("tyre"), Mapping) else None
    if R_out is None and ty:
        if ty.get("unloaded_radius_mm"):
            R_out = float(ty["unloaded_radius_mm"])
        elif ty.get("outer_diameter_mm"):
            R_out = float(ty["outer_diameter_mm"]) / 2.0
        width = width or ty.get("section_width_mm") or ty.get("width_mm")
        ar = ar or ty.get("aspect_ratio")
        if ty.get("rim_diameter_mm") and rim_default:
            rim_d, rim_default, rim_src = float(ty["rim_diameter_mm"]), False, "wheel spec: tyre rim diameter"
        if R_out is None and width and ar and not rim_default:
            R_out = rim_d / 2.0 + float(width) * float(ar)
        t_src = t_src if t_src and not t_src.startswith("tyre file not") else "wheel spec: tyre"
    if R_out is None and lib.get("tyre"):
        lt = lib["tyre"]
        R_out, width = float(lt["outer_diameter_mm"]) / 2.0, width or float(lt["width_mm"])
        t_src = f"wheel spec: preset {spec['rim_preset']}"
    tyre_default = R_out is None
    if tyre_default:
        R_out = R_L
        t_src = (f"default visual size: loaded radius {R_L:.1f} mm, width {DEFAULT_TYRE_WIDTH_MM:g} mm "
                 "(no wheel spec in the file)")
    width = float(width or DEFAULT_TYRE_WIDTH_MM)
    R_out = float(R_out)
    rim_d = min(rim_d, 2.0 * R_out - 20.0)              # a rim never larger than its tyre
    barrel = min(barrel, rim_d / 2.0 - 4.0)
    ar_calc = (R_out - rim_d / 2.0) / width
    return {
        "radius_mm": R_out, "width_mm": width, "default": tyre_default, "source": t_src, "loaded_radius_mm": R_L,
        "tyre": {"outer_radius_mm": R_out, "section_width_mm": width,
                 "aspect_ratio": float(ar) if ar else ar_calc, "rim_diameter_mm": rim_d,
                 "default": tyre_default, "source": t_src},
        "rim": {"diameter_mm": rim_d, "width_mm": min(rim_w, width * 1.05), "offset_mm": offset, "spokes": spokes,
                "barrel_radius_mm": barrel, "default": rim_default,
                "source": rim_src or f"default visual rim: {rim_d:.0f} mm, {rim_w:.0f} mm wide, {spokes} spokes "
                                     "(no rim in the wheel spec)"},
        "spin_sign": float(model.spin_sign)}


# ================================================================================================= bodies

def body_points(model: Any) -> dict[str, list[str]]:
    """The solved points that each rigid body of a corner carries (left template), for the rigid fits. A double
    wishbone has an upright (with the wheel), lower and upper wishbones, a tie rod or toe link, a push/pullrod,
    a rocker, a damper and a steering rack; any other topology has its wheel carrier and the chassis."""
    pts = set(model.system.all_points(model.q0))
    out: dict[str, list[str]] = {"upright": [k for k in model.upright_keys if k not in _NOT_FITTED and k in pts]}
    if getattr(model, "topology_name", "double_wishbone") != "double_wishbone":
        return {k: v for k, v in out.items() if v}
    top = model.hardpoints.topology
    out["lower_wishbone"] = ["LF", "LR", "LBJ"]
    out["upper_wishbone"] = ["UF", "UR", "UBJ"]
    out["tie_rod" if top.steering == "rack" else "toe_link"] = ["TRI", "TRO"]
    if top.rod is not None:
        out[top.rod.kind] = ["PO", "PI"]
        if top.rod.attach in out and "PO" in pts:
            out[top.rod.attach] = out[top.rod.attach] + ["PO"]
    if {"RA1", "RA2", "PI", "RD"} <= pts:
        out["rocker"] = ["RA1", "RA2", "PI", "RD"]
    if {"RD", "DC"} <= pts:
        out["damper"] = ["RD", "DC"]
        out["damper_body"] = ["DC", "RD"]
        out["damper_shaft"] = ["RD", "DC"]
    if top.steering == "rack" and "TRI" in pts:
        out["rack"] = ["TRI"]
    return {k: [p for p in v if p in pts] for k, v in out.items() if all(p in pts for p in v)}


def chassis_points(model: Any) -> list[str]:
    """Points fixed in the chassis."""
    return [k for k in model.system.all_points(model.q0) if k in model.system.fixed]


def rigid_fit(A: Any, B: Any) -> np.ndarray:
    """4 x 4 rigid transform T with B ≈ T A (Kabsch, least squares, det +1). Collinear points (a two-point link)
    give the smallest rotation that turns the line of A onto the line of B; one point a translation."""
    A, B = np.asarray(A, float).reshape(-1, 3), np.asarray(B, float).reshape(-1, 3)
    T = np.eye(4)
    ca, cb = A.mean(0), B.mean(0)
    if len(A) == 1:
        T[:3, 3] = cb - ca
        return T
    H = (A - ca).T @ (B - cb)
    U, S, Vt = np.linalg.svd(H)
    if len(A) == 2 or S[1] <= 1e-9 * max(S[0], 1e-300):
        da, db = A[-1] - A[0], B[-1] - B[0]
        da, db = da / np.linalg.norm(da), db / np.linalg.norm(db)
        v, c = np.cross(da, db), float(da @ db)
        s = float(np.linalg.norm(v))
        if s < 1e-15:
            R = np.eye(3) if c > 0 else -np.eye(3) + 2 * np.outer(_perp(da), _perp(da))
        else:
            K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R = np.eye(3) + K + K @ K * ((1 - c) / s ** 2)
    else:
        d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
        R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    T[:3, :3] = R
    T[:3, 3] = cb - R @ ca
    return T


def _perp(d: np.ndarray) -> np.ndarray:
    e = np.eye(3)[int(np.argmin(np.abs(d)))]
    p = np.cross(d, e)
    return p / np.linalg.norm(p)


def body_transforms(bodies: Mapping[str, Sequence[str]], design: Mapping[str, Any], pose: Mapping[str, Any]
                    ) -> dict[str, list[float] | None]:
    """Rigid transform (row-major 4 x 4, 16 numbers) of every body from the design pose to ``pose``; None for a
    body with a point that did not solve. ``design`` and ``pose`` map point keys to xyz (same frame)."""
    out: dict[str, list[float] | None] = {}
    for b, keys in bodies.items():
        try:
            A = np.array([design[k] for k in keys], float)
            B = np.array([pose[k] for k in keys], float)
        except (KeyError, TypeError, ValueError):
            out[b] = None
            continue
        if not (np.all(np.isfinite(A)) and np.all(np.isfinite(B))):
            out[b] = None
            continue
        T = rigid_fit(A, B)
        if b in ANCHORED and len(A) == 2:
            T[:3, 3] = B[0] - T[:3, :3] @ A[0]            # the first point stays on its solved point
        out[b] = [float(round(x, 12)) for x in T.ravel()]
    return out


MIRROR = np.diag([1.0, -1.0, 1.0, 1.0])


def mirror_transform(T: Sequence[float]) -> list[float]:
    """The transform of the right corner from its left template's: M T M."""
    return [float(x) for x in (MIRROR @ np.asarray(T, float).reshape(4, 4) @ MIRROR).ravel()]


# ================================================================================================= CAD

#: accepted tessellation tolerance (mm): finer is useless for viewing, coarser is not a part any more
DEFLECTION_RANGE = (0.01, 50.0)
#: longest tessellation allowed (s; ``SUSPKIN_CAD_TIMEOUT_S``): the worker process is killed after it
CAD_TIMEOUT_S = 1800.0


def cache_dir() -> Path:
    """Folder for tessellated STEP files: ``SUSPKIN_CACHE`` or ``~/.cache/suspkin/cad``, user-only (0700): the
    meshes are the team's CAD."""
    env = os.environ.get("SUSPKIN_CACHE")
    p = Path(env) if env else Path.home() / ".cache" / "suspkin" / "cad"
    p.mkdir(parents=True, exist_ok=True, mode=0o700)
    try:
        os.chmod(p, 0o700)
    except OSError:
        pass
    return p


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _read_cache(f: Path) -> dict[str, Any] | None:
    """A cached tessellation, or None. A file that does not load (truncated, not a zip, missing arrays) is deleted
    so that the caller tessellates again."""
    if not f.is_file():
        return None
    try:
        with np.load(f, allow_pickle=False) as z:
            out = {"vertices": np.asarray(z["vertices"]), "triangles": np.asarray(z["triangles"]),
                   "parts": _rows_from(z), "deflection_mm": float(z["deflection"])}
        if out["vertices"].ndim != 2 or out["triangles"].ndim != 2:
            raise ValueError("bad shapes")
        return out
    except Exception:  # noqa: BLE001 - any broken cache file (BadZipFile, EOFError, KeyError ...) is rebuilt
        try:
            f.unlink()
        except OSError:
            pass
        return None


def _tessellate_to(step: str, deflection: float | None, angular: float, out: str) -> None:
    """Worker: tessellate ``step`` and write the cache file ``out`` atomically (a temporary file in the same folder,
    then ``os.replace``), user-only (0600). Runs in its own process (``tessellate``)."""
    if os.environ.get("SUSPKIN_TEST_TESSELLATE_HANG"):          # tests: a tessellation that never finishes
        import time
        while True:
            time.sleep(1)
    from suspkin.cad.pick.assembly import _mesh, load_assembly

    asm = load_assembly(step, mesh=False)
    defl = auto_deflection(asm) if deflection is None else float(deflection)
    m = _mesh(asm.instances, asm.faces, defl, angular)
    write_tessellation(asm, m, defl, out)


def auto_deflection(asm: Any) -> float:
    """1/4000 of the model's size (face centroids), at least 0.1 mm: about 1 mm for a whole car."""
    C = np.array([f.signature.get("centroid", [np.nan] * 3) for f in asm.faces], float).reshape(-1, 3)
    C = C[np.all(np.isfinite(C), axis=1)]
    diag = float(np.linalg.norm(C.max(0) - C.min(0))) if len(C) else 1000.0
    return max(0.1, diag / 4000.0)


def cache_file(sha: str, deflection: float | None = None, angular: float = 0.5) -> Path:
    from suspkin.dynamics.maps import engine_fingerprint
    tag = "auto" if deflection is None else f"{float(deflection):g}"
    return cache_dir() / f"{sha[:24]}_{tag}_{angular:g}_{engine_fingerprint()}.npz"    # another engine re-reads


def write_tessellation(asm: Any, m: Any, defl: float, out: str | Path) -> None:
    """Write the per-part viewing mesh of a loaded assembly as a cache file (atomic, user-only)."""
    tri_inst = m.face_instance[m.face_id] if len(m.face_id) else np.zeros(0, np.int32)
    order = np.argsort(tri_inst, kind="stable")
    tris = m.triangles[order]
    tri_inst = tri_inst[order]
    V = m.vertices.astype(np.float32)
    n_inst = len(asm.instances)
    t_start = np.searchsorted(tri_inst, np.arange(n_inst), "left")
    t_end = np.searchsorted(tri_inst, np.arange(n_inst), "right")
    v_start = np.zeros(n_inst, np.int64)
    v_end = np.zeros(n_inst, np.int64)
    for i in range(n_inst):
        if t_end[i] > t_start[i]:
            seg = tris[t_start[i]:t_end[i]]
            v_start[i], v_end[i] = int(seg.min()), int(seg.max()) + 1
    rows = {"path": np.array([i.path for i in asm.instances], dtype=str),
            "display": np.array([i.display_name for i in asm.instances], dtype=str),
            "part": np.array([i.part for i in asm.instances], dtype=str),
            "occurrence": np.array([i.occurrence for i in asm.instances], np.int32),
            "t_start": t_start.astype(np.int64), "t_end": t_end.astype(np.int64), "v_start": v_start, "v_end": v_end}
    import tempfile
    fd, tmp = tempfile.mkstemp(prefix=".tess-", suffix=".npz", dir=os.path.dirname(str(out)))
    try:
        if hasattr(os, "fchmod"):          # POSIX; Windows has no mode bits (mkstemp files are private there)
            os.fchmod(fd, 0o600)
        with os.fdopen(fd, "wb") as fh:
            np.savez(fh, vertices=V, triangles=tris.astype(np.uint32), deflection=np.float64(defl), **rows)
        os.replace(tmp, out)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _worker(step: str, deflection: float | None, angular: float, out: str, errors: Any) -> None:
    try:
        _tessellate_to(step, deflection, angular, out)
    except BaseException as exc:  # noqa: BLE001 - reported to the parent, which raises it as a user error
        errors.put(f"{type(exc).__name__}: {exc}")
        raise SystemExit(1)


def tessellate(step: str | Path, deflection: float | None = None, angular: float = 0.5,
               progress: Any = None, timeout_s: float | None = None) -> dict[str, Any]:
    """Per-part viewing meshes of a STEP assembly in its own global frame (mm), from the cache when the same file
    (SHA-256) was tessellated with the same tolerances. ``deflection`` None picks 1/4000 of the model's size, at
    least 0.1 mm. Returns vertices (V, 3) float32, triangles (T, 3) uint32 and one row per instance (path,
    display name, occurrence, part name, vertex and triangle ranges).

    OpenCascade runs in a separate process (it holds the interpreter lock and can hang on a bad file or tolerance),
    killed after ``timeout_s`` (default ``SUSPKIN_CAD_TIMEOUT_S`` or 1800 s): the engine keeps answering."""
    step = Path(step).resolve()
    if not step.is_file():
        raise FileNotFoundError(f"no such STEP file: {step}")
    if deflection is not None and not (math.isfinite(float(deflection)) and
                                       DEFLECTION_RANGE[0] <= float(deflection) <= DEFLECTION_RANGE[1]):
        raise ValueError("deflection_mm must be between {:g} and {:g} mm".format(*DEFLECTION_RANGE))
    sha = _sha256(step)
    f = cache_file(sha, deflection, angular)
    got = _read_cache(f)
    if got is not None:
        return {**got, "sha256": sha, "cached": True, "path": str(step)}
    import multiprocessing as mp
    import time
    if progress:
        progress(0.05, "tessellating the STEP file in a worker process")
    ctx = mp.get_context("spawn")
    errors = ctx.Queue()
    proc = ctx.Process(target=_worker, args=(str(step), deflection, angular, str(f), errors), daemon=True)
    proc.start()
    limit = float(timeout_s if timeout_s is not None else os.environ.get("SUSPKIN_CAD_TIMEOUT_S", CAD_TIMEOUT_S))
    t0 = time.monotonic()
    while proc.is_alive() and time.monotonic() - t0 < limit:
        proc.join(0.5)
        if progress:
            progress(0.5, f"tessellating ({time.monotonic() - t0:.0f} s)")
    if proc.is_alive():
        proc.kill()
        proc.join(5)
        raise TimeoutError(f"tessellating {step.name} did not finish within {limit:g} s; the worker was stopped "
                           "(try a larger deflection_mm)")
    if proc.exitcode != 0:
        msg = ""
        try:
            msg = errors.get(timeout=1)
        except Exception:  # noqa: BLE001
            pass
        raise ValueError(f"{step.name}: the STEP file could not be tessellated ({msg or f'exit code {proc.exitcode}'})")
    got = _read_cache(f)
    if got is None:
        raise ValueError(f"{step.name}: the tessellation worker wrote no usable mesh")
    return {**got, "sha256": sha, "cached": False, "path": str(step)}


def _rows_from(z: Any) -> list[dict[str, Any]]:
    z = {k: np.asarray(z[k]) for k in ("path", "display", "part", "occurrence", "t_start", "t_end", "v_start", "v_end")}
    n = len(z["path"])
    return [{"index": i, "path": str(z["path"][i]), "display": str(z["display"][i]), "part": str(z["part"][i]),
             "occurrence": int(z["occurrence"][i]), "t": [int(z["t_start"][i]), int(z["t_end"][i])],
             "v": [int(z["v_start"][i]), int(z["v_end"][i])]} for i in range(n)]


def frame_matrix(frame: Any = None, origin_offset_mm: Sequence[float] | None = None,
                 length_scale: float | None = None) -> np.ndarray:
    """4 x 4 from the STEP file's frame to the ISO 8855 body frame: r = s R (r_cad - o). ``frame``: a name of
    ``suspkin.model.frames.FRAMES``, ``{forward, up}`` axis codes ('+Z', '-X' ...), a 3 x 3 rotation or None (the
    STEP is already in the body frame); ``length_scale`` s: true mm per CAD mm (a unit override, default 1)."""
    from suspkin.model.frames import frame_rotation, rotation_from_axes

    if frame is None:
        R = np.eye(3)
    elif isinstance(frame, Mapping):
        R = rotation_from_axes(str(frame["forward"]), str(frame["up"]))
    else:
        R = frame_rotation(frame)
    o = np.asarray(origin_offset_mm if origin_offset_mm is not None else (0.0, 0.0, 0.0), float)
    sc = float(length_scale or 1.0)
    T = np.eye(4)
    T[:3, :3] = sc * R
    T[:3, 3] = -sc * (R @ o)
    return T


class CadParts:
    """The CAD parts of the open car: meshes in the body frame, the part-to-body proposals and the confirmed
    assignment.

    Bodies are named ``<corner>:<body>`` (``FL:upright``, ``RR:lower_wishbone`` ...) or ``chassis``. A part is
    proposed for the body whose solved design points it touches most (``propose``); the user confirms or changes
    the proposals (``assign``). Rules ``{pattern: body}`` (fnmatch on the instance path or display name) are
    applied before the nearest-hardpoint proposal."""

    def __init__(self, tess: Mapping[str, Any], T: np.ndarray, source: Mapping[str, Any]) -> None:
        V = np.asarray(tess["vertices"], np.float64)
        self.vertices = (V @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        self.triangles = np.asarray(tess["triangles"], np.uint32)
        self.parts = [dict(p) for p in tess["parts"] if p["t"][1] > p["t"][0]]
        for k, p in enumerate(self.parts):
            p["id"] = k
            vv = self.vertices[p["v"][0]:p["v"][1]]
            p["bbox"] = [[float(x) for x in vv.min(0)], [float(x) for x in vv.max(0)]]
            p["triangles"] = p["t"][1] - p["t"][0]
        self.sha256 = str(tess.get("sha256", ""))
        self.cached = bool(tess.get("cached", False))
        self.deflection_mm = float(tess.get("deflection_mm", 0.0))
        self.source = dict(source)
        self.assignment: dict[int, str] = {}
        self.proposal: dict[int, dict[str, Any]] = {}
        self.confirmed = False

    def part_vertices(self, i: int) -> np.ndarray:
        p = self.parts[i]
        return self.vertices[p["v"][0]:p["v"][1]]

    def part_triangles(self, i: int) -> np.ndarray:
        """(n, 3, 3) triangles of a part, body frame (mm)."""
        p = self.parts[i]
        return self.vertices[self.triangles[p["t"][0]:p["t"][1]]].astype(np.float64)

    def propose(self, corners: Mapping[str, Mapping[str, Any]], rules: Mapping[str, str] | None = None,
                tol_mm: float = 15.0, reasons: Mapping[str, str] | None = None) -> None:
        """Proposals for every part. ``corners``: corner -> {"points": {key: xyz body frame at design},
        "bodies": {body: [keys]}, "chassis": [keys], "wc": key of the wheel centre}.

        Per corner and body: a hit is a body point within ``tol_mm`` of the part's mesh, or the wheel centre and
        spin-axis point inside the part's box for the upright (a rim or hub surrounds them). The body with the
        most hits (at least two; ties to the body whose points the part covers best) wins; a part touching a
        single moving point goes to the body that carries that point; anything else is chassis."""
        from suspkin.clearance.geometry import _point_triangles

        self.proposal = {}
        rules = dict(rules or {})
        for p in self.parts:
            i = p["id"]
            occ = f"{p['path']}#{p.get('occurrence', 1)}"
            pat = next((pt for pt in rules if fnmatch.fnmatch(p["path"], pt) or fnmatch.fnmatch(occ, pt)
                        or fnmatch.fnmatch(p["display"], pt)), None)
            if pat is not None:
                rule = rules[pat]
                why = (reasons or {}).get(pat)
                self.proposal[i] = {"body": rule, "hits": [], "reason": why or f"rule {rule!r}"}
                continue
            lo, hi = np.asarray(p["bbox"][0]), np.asarray(p["bbox"][1])
            small = float(np.linalg.norm(hi - lo)) < 900.0
            tris: np.ndarray | None = None
            best: tuple[int, float, int, str, list[str]] | None = None
            chassis_hits: list[str] = []
            single: list[tuple[float, str, str]] = []
            for c, info in corners.items():
                P = info["points"]
                fixed = set(info.get("chassis", []))
                keys = {k for ks in info["bodies"].values() for k in ks} | fixed
                d: dict[str, float] = {}
                for k in keys:
                    x = P.get(k)
                    if x is None:
                        continue
                    x = np.asarray(x, float)
                    if np.any(x < lo - tol_mm) or np.any(x > hi + tol_mm):
                        continue
                    if tris is None:
                        tris = self.part_triangles(i)
                    d[k] = math.sqrt(float(np.min(_point_triangles(x, tris)[0])))
                    inside = bool(np.all(x >= lo) and np.all(x <= hi))
                    if k in ("WC", "SP") and inside and small:
                        d[k] = 0.0             # a rim or hub surrounds the wheel centre and spin axis
                chassis_hits += [f"{c} {k}" for k in fixed if d.get(k, math.inf) <= tol_mm]
                for b, ks in info["bodies"].items():
                    hits = [k for k in ks if d.get(k, math.inf) <= tol_mm]
                    moving = [k for k in hits if k not in fixed]
                    if len(hits) >= 2 and moving:
                        cand = (len(moving), len(hits) / len(ks), len(hits), f"{c}:{b}", hits)
                        if best is None or cand[:3] > best[:3]:
                            best = cand
                    elif len(moving) == 1:
                        single.append((d[moving[0]], f"{c}:{b}", moving[0]))
            if best is not None:
                c, b = best[3].split(":")
                self.proposal[i] = {"body": best[3], "hits": best[4],
                                    "reason": f"touches {', '.join(best[4])} of the {CORNER_NAMES[c]} "
                                              f"{BODY_NAMES.get(b, b)}"}
            elif single and not chassis_hits and small:
                # a part on one moving point: the body that carries the point (the upright for a ball joint)
                single.sort()
                pt = single[0][2]
                cands = [x for x in single if x[2] == pt]
                pick = next((x for x in cands if x[1].endswith(":upright")), cands[0])
                c, b = pick[1].split(":")
                self.proposal[i] = {"body": pick[1], "hits": [pt],
                                    "reason": f"touches {pt} only; carried by the {CORNER_NAMES[c]} "
                                              f"{BODY_NAMES.get(b, b)}"}
            else:
                self.proposal[i] = {"body": "chassis", "hits": chassis_hits[:6],
                                    "reason": "touches chassis pickups only" if chassis_hits else
                                    "touches no hardpoint"}
        self.assignment = {i: v["body"] for i, v in self.proposal.items()}
        self.confirmed = False
        # a STEP file whose parts touch none of the car's hardpoints is in another frame, or of another car
        self.warning = ""
        n = len(self.proposal)
        touched = sum(1 for v in self.proposal.values() if v.get("hits") or not v["reason"].startswith("touches no"))
        if n >= 5 and touched <= max(1, n // 20) and not rules:
            self.warning = (f"{n - touched} of the {n} CAD parts touch none of this car's hardpoints: the STEP file "
                            "is in another frame (set the STEP frame and origin), or it is of another car. Use "
                            "Import STEP to take the hardpoints from the STEP file itself.")

    def assign(self, changes: Mapping[Any, str], valid: set[str], confirm: bool) -> None:
        """Change assignments ({part id: body}) and optionally confirm them all; ValueError for an unknown body."""
        for k, b in changes.items():
            i = int(k)
            if not 0 <= i < len(self.parts):
                raise ValueError(f"no CAD part {i}")
            if b not in valid:
                raise ValueError(f"unknown body {b!r} (known: {sorted(valid)})")
            self.assignment[i] = b
        if confirm:
            self.confirmed = True

    def describe(self) -> dict[str, Any]:
        """Parts (no vertex data): id, path, display name, triangle count, box, proposal and assignment."""
        rows = []
        for p in self.parts:
            i = p["id"]
            rows.append({"id": i, "path": p["path"], "display": p["display"], "occurrence": p["occurrence"],
                         "triangles": p["triangles"], "bbox": p["bbox"], "v": p["v"], "t": p["t"],
                         "proposal": self.proposal.get(i), "body": self.assignment.get(i, "chassis")})
        return {"parts": rows, "sha256": self.sha256, "cached": self.cached, "deflection_mm": self.deflection_mm,
                "vertices": int(len(self.vertices)), "triangles": int(len(self.triangles)),
                "confirmed": self.confirmed, "source": self.source, "warning": getattr(self, "warning", "")}

    def mesh_bytes(self, lod: int = 0) -> bytes:
        """Binary mesh: 'SKM1', vertex count, triangle count (uint32 each), float32 xyz, uint32 indices; for
        ``lod`` 1 (the coarse level drawn while the view moves) followed by four uint32 per part (first and end
        vertex, first and end triangle)."""
        if lod == 0:
            V, T, tail = self.vertices, self.triangles, b""
        else:
            V, T, R = self.coarse()
            tail = np.ascontiguousarray(R, np.uint32).tobytes()
        head = np.array([len(V), len(T)], np.uint32).tobytes()
        return b"SKM1" + head + np.ascontiguousarray(V, np.float32).tobytes() + \
            np.ascontiguousarray(T, np.uint32).tobytes() + tail

    def coarse(self, cell_mm: float | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """A coarse level of detail by vertex clustering (vertices of a part within one ``cell_mm`` grid cell merge,
        degenerate triangles drop): (vertices, triangles, per-part ranges (P, 4)). Default cell: the
        tessellation tolerance x 11 (about 10 mm for a whole car), at least 5 mm. Display only."""
        cell = float(cell_mm or max(5.0, 11.0 * self.deflection_mm))
        key = (cell,)
        if getattr(self, "_coarse", None) and self._coarse[0] == key:
            return self._coarse[1]
        nv = len(self.vertices)
        part_of = np.zeros(nv, np.int64)
        for p in self.parts:
            part_of[p["v"][0]:p["v"][1]] = p["id"]
        q = np.floor(self.vertices.astype(np.float64) / cell).astype(np.int64)
        keys = np.column_stack([part_of, q])
        uniq, inv = np.unique(keys, axis=0, return_inverse=True)
        inv = inv.ravel()
        V = np.zeros((len(uniq), 3))
        np.add.at(V, inv, self.vertices.astype(np.float64))
        V /= np.bincount(inv, minlength=len(uniq))[:, None]
        T = inv[self.triangles.astype(np.int64)]
        ok = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
        T = T[ok]
        _, first = np.unique(np.sort(T, axis=1), axis=0, return_index=True)
        T = T[np.sort(first)]
        tp = uniq[T[:, 0], 0]
        order = np.argsort(tp, kind="stable")
        T, tp = T[order], tp[order]
        vp = uniq[:, 0]
        R = np.zeros((len(self.parts), 4), np.int64)
        ids = np.arange(len(self.parts))
        R[:, 0], R[:, 1] = np.searchsorted(vp, ids, "left"), np.searchsorted(vp, ids, "right")
        R[:, 2], R[:, 3] = np.searchsorted(tp, ids, "left"), np.searchsorted(tp, ids, "right")
        out = (V.astype(np.float32), T.astype(np.uint32), R)
        self._coarse = (key, out)
        return out


# ================================================================================================= clearance

def _closest_on_triangles(P: np.ndarray, A: np.ndarray, B: np.ndarray, C: np.ndarray) -> np.ndarray:
    """Closest point on triangle (A, B, C)[k] to P[k], row by row (Ericson 5.1.5, vectorised)."""
    ab, ac, ap = B - A, C - A, P - A
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = P - B
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = P - C
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        den = va + vb + vc
        v, w = vb / den, vc / den
        out = A + ab * v[:, None] + ac * w[:, None]
        # edges and vertices (later assignments take priority over earlier ones, as in Ericson's early returns)
        m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        t = d2 / (d2 - d6)
        out[m] = (A + ac * t[:, None])[m]
        m = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
        t = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        out[m] = (B + (C - B) * t[:, None])[m]
        m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        t = d1 / (d1 - d3)
        out[m] = (A + ab * t[:, None])[m]
    out[(d6 >= 0) & (d5 <= d6)] = C[(d6 >= 0) & (d5 <= d6)]
    out[(d3 >= 0) & (d4 <= d3)] = B[(d3 >= 0) & (d4 <= d3)]
    out[(d1 <= 0) & (d2 <= 0)] = A[(d1 <= 0) & (d2 <= 0)]
    return out


def _closest_segments(p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Closest points of segment pairs row by row (Ericson 5.1.9, vectorised)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e = np.einsum("ij,ij->i", d1, d1), np.einsum("ij,ij->i", d2, d2)
    f, c = np.einsum("ij,ij->i", d2, r), np.einsum("ij,ij->i", d1, r)
    b = np.einsum("ij,ij->i", d1, d2)
    den = a * e - b * b
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(den > 1e-12, np.clip((b * f - c * e) / den, 0, 1), 0.0)
        t = np.where(e > 1e-12, (b * s + f) / e, 0.0)
        lo, hi = t < 0, t > 1
        s = np.where(lo, np.where(a > 1e-12, np.clip(-c / a, 0, 1), 0.0), s)
        s = np.where(hi, np.where(a > 1e-12, np.clip((b - c) / a, 0, 1), 0.0), s)
    t = np.clip(t, 0, 1)
    return p1 + d1 * s[:, None], p2 + d2 * t[:, None]


def mesh_mesh(A: np.ndarray, B: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Unsigned distance between two triangle meshes (n x 3 x 3, mm) and the closest points on each.

    The closest vertex pair bounds the distance; triangle pairs whose boxes are farther apart than that bound are
    dropped, and every remaining pair gets the exact triangle-triangle distance of separated triangles (the six
    vertex-triangle and nine edge-edge distances). Exact for meshes that do not intersect; an intersection reads
    as a small positive value (the closest vertex-edge distance), which the caller treats as contact."""
    from scipy.spatial import cKDTree

    A, B = np.asarray(A, float), np.asarray(B, float)
    va, vb = A.reshape(-1, 3), B.reshape(-1, 3)
    d, j = cKDTree(vb).query(va)
    k = int(np.argmin(d))
    best = (float(d[k]), va[k].copy(), vb[j[k]].copy())
    alo, ahi, blo, bhi = A.min(1), A.max(1), B.min(1), B.max(1)

    def box_gap(lo1: np.ndarray, hi1: np.ndarray, lo2: np.ndarray, hi2: np.ndarray) -> np.ndarray:
        return np.linalg.norm(np.maximum(0.0, np.maximum(lo1 - hi2, lo2 - hi1)), axis=-1)

    ia = np.flatnonzero(box_gap(alo, ahi, blo.min(0), bhi.max(0)) <= best[0])
    ib = np.flatnonzero(box_gap(blo, bhi, alo[ia].min(0) if len(ia) else alo.min(0),
                                ahi[ia].max(0) if len(ia) else ahi.max(0)) <= best[0])
    if not len(ia) or not len(ib):
        return best
    for c0 in range(0, len(ia), max(1, 200000 // max(1, len(ib)))):
        sa = ia[c0:c0 + max(1, 200000 // max(1, len(ib)))]
        g = box_gap(alo[sa][:, None], ahi[sa][:, None], blo[ib][None], bhi[ib][None])
        pa, pb = np.nonzero(g <= best[0])
        if not len(pa):
            continue
        TA, TB = A[sa[pa]], B[ib[pb]]
        cands = []
        for v in range(3):
            q = _closest_on_triangles(TA[:, v], TB[:, 0], TB[:, 1], TB[:, 2])
            cands.append((TA[:, v], q))
            q = _closest_on_triangles(TB[:, v], TA[:, 0], TA[:, 1], TA[:, 2])
            cands.append((q, TB[:, v]))
        for e1 in ((0, 1), (1, 2), (2, 0)):
            for e2 in ((0, 1), (1, 2), (2, 0)):
                cands.append(_closest_segments(TA[:, e1[0]], TA[:, e1[1]], TB[:, e2[0]], TB[:, e2[1]]))
        for x, y in cands:
            dd = np.linalg.norm(x - y, axis=1)
            m = int(np.argmin(dd))
            if dd[m] < best[0]:
                best = (float(dd[m]), x[m].copy(), y[m].copy())
    return best


def _size(T: np.ndarray) -> float:
    """Largest triangle edge length of a mesh."""
    if len(T) == 0:
        return 0.0
    e = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2)
    return float(e.max())


# ================================================================================================= session glue

def _corner_info(s: Any) -> dict[str, dict[str, Any]]:
    """Design points (body frame, right corners mirrored), bodies and chassis points of the four corners."""
    from suspkin.server.session import CORNERS

    out = {}
    for c, (axle, side) in CORNERS.items():
        P = s._design[axle]
        if side == "right":
            P = {k: v * np.array([1.0, -1.0, 1.0]) for k, v in P.items()}
        out[c] = {"points": P, "bodies": s.bodies[axle], "chassis": chassis_points(s.models[axle])}
    return out


def valid_bodies(s: Any) -> set[str]:
    from suspkin.server.session import CORNERS

    return {"chassis"} | {f"{c}:{b}" for c, (ax, _) in CORNERS.items() for b in s.bodies[ax]}


def cad_load(s: Any, step: str | None = None, frame: Any = None, origin_offset_mm: Any = None,
             deflection_mm: float | None = None, rules: Mapping[str, str] | None = None,
             progress: Any = None, reasons: Mapping[str, str] | None = None) -> dict[str, Any]:
    """Load (or reload) the CAD parts of the open car: the given STEP file or the project's ``cad`` block."""
    s._need()
    spec = s.cad_spec() or {}
    step = step or spec.get("step")
    if not step:
        raise ValueError("this car names no STEP file: give one (project cad.step, or a path)")
    if not Path(str(step)).is_absolute():
        # a relative path is relative to the project file's folder, never to the server's working directory
        base = Path(s.project.path).parent if getattr(s.project, "path", None) else None
        if base is None:
            raise ValueError("a relative STEP path needs a project file: give an absolute path")
        step = str((base / str(step)).resolve())
    rules = rules if rules is not None else spec.get("rules")
    bad = {k: v for k, v in (rules or {}).items() if v not in valid_bodies(s)}
    if bad:
        raise ValueError(f"assignment rules name unknown bodies {bad} (known: {sorted(valid_bodies(s))})")
    frame = frame if frame is not None else spec.get("frame")
    off = origin_offset_mm if origin_offset_mm is not None else spec.get("origin_offset_mm")
    defl = deflection_mm if deflection_mm is not None else spec.get("deflection_mm")
    import time
    t0 = time.perf_counter()
    sc = spec.get("length_scale") if step == spec.get("step") or frame is None else None
    tess = tessellate(step, defl, progress=progress)
    src = {"step": str(step), "frame": frame, "origin_offset_mm": off}
    if sc:
        src["length_scale"] = sc
    cp = CadParts(tess, frame_matrix(frame, off, sc), src)
    if progress:
        progress(0.9, "proposing part-to-body assignments")
    cp.propose(_corner_info(s), rules, reasons=reasons)
    s.cad = cp
    out = cp.describe()
    out["load_s"] = round(time.perf_counter() - t0, 3)
    out["bodies"] = sorted(valid_bodies(s))
    return out


def cad_assign(s: Any, changes: Mapping[Any, str], confirm: bool = False) -> dict[str, Any]:
    if s.cad is None:
        raise ValueError("no CAD parts are loaded")
    s.cad.assign(changes, valid_bodies(s), confirm)
    if changes:
        s.cad_dirty = True
    out = s.cad.describe()
    out["bodies"] = sorted(valid_bodies(s))
    return out


def envelope_of(s: Any) -> Any:
    """The project's clearance envelope (``clearance_envelopes``: 'default' or the first), else the defaults."""
    from suspkin.clearance.scene import envelope_from_dict, load_envelope

    envs = getattr(s.project, "clearance_envelopes", {}) or {}
    p = envs.get("default") or next(iter(envs.values()), None)
    return load_envelope(p) if p else envelope_from_dict(None)


def _template_q(s: Any, corner: str, bump: float, rack: float) -> tuple[Any, Any]:
    """Coordinates of a corner's left template at (bump, car rack) and the status (the exact solve's sweep)."""
    from suspkin.server.session import CORNERS

    axle, side = CORNERS[corner]
    has_rack = "rack_travel" in s.models[axle].drivers
    rt = (rack if side == "left" else -rack) if has_rack else 0.0
    t = s._sweep(axle, (bump, bump, 1.0), (rt, rt, 1.0) if has_rack else None)
    i = next((j for j in range(len(t)) if abs(t["bump_mm"][j] - bump) < 1e-9 and abs(t["rack_mm"][j] - rt) < 1e-9), 0)
    return (t.q[i] if t.q else None), t.status[i]


def _cad_items(s: Any, corner: str, q: Any) -> list[Any]:
    """CAD parts as clearance meshes in the corner's template frame: the parts of this corner's bodies moved by
    their body transform at q, and the chassis parts within reach of the corner (fixed)."""
    from suspkin.clearance.geometry import Mesh
    from suspkin.clearance.scene import Item
    from suspkin.server.session import CORNERS

    if s.cad is None:
        return []
    axle, side = CORNERS[corner]
    off = np.asarray(s._vm.offsets[axle], float)
    sgn = np.array([1.0, -1.0, 1.0]) if side == "right" else np.ones(3)
    T = s.transforms(axle, q)
    wc = s._design[axle]["WC"] * sgn
    items = []
    for p in s.cad.parts:
        b = s.cad.assignment.get(p["id"], "chassis")
        if b == "chassis":
            lo, hi = np.asarray(p["bbox"][0]), np.asarray(p["bbox"][1])
            gap = float(np.linalg.norm(np.maximum(0.0, np.maximum(lo - wc, wc - hi))))
            if gap > 700.0:
                continue
            body, M = "chassis", None
        elif b.startswith(corner + ":"):
            body = b.split(":", 1)[1]
            M = T.get(body)
            if M is None:
                continue
        else:
            continue
        tri = s.cad.part_triangles(p["id"]) * sgn - off          # template frame (body frame for the left side)
        if M is not None:
            M4 = np.asarray(M, float).reshape(4, 4)
            # the transform is in the body frame (offset included): shift, apply, shift back
            tri = (tri + off) @ M4[:3, :3].T + M4[:3, 3] - off
        items.append(Item(f"cad:{p['id']}", Mesh(tri, p["display"]), body, (), "cad"))
    return items


def clearance_items(s: Any, corner: str) -> dict[str, Any]:
    """The clearance primitives of a corner at design (links, rod ends, the car's own rim, CAD parts) and the
    default nominated pairs: every link to the rim, the tie rod or toe link to the rim, and every CAD part of the
    rocker to the nearest chassis CAD parts."""
    from suspkin.clearance.scene import build_scene, resolve_rim
    from suspkin.server.session import CORNERS

    s._need()
    axle, _ = CORNERS[corner]
    model = s.models[axle]
    env = resolve_rim(envelope_of(s), getattr(model, "hardpoints", None))
    items = build_scene(model, model.q0, env) + _cad_items(s, corner, model.q0)
    names = {it.name: _label(s, it) for it in items}
    pairs: list[list[str]] = []
    if "rim" in names:
        pairs += [[it.name, "rim"] for it in items if it.kind in ("wishbone", "pushrod", "pullrod", "tie_rod",
                                                                    "toe_link", "link", "arm", "strut")]
    rockers = [it for it in items if it.kind == "cad" and it.body == "rocker"]
    chassis = [it for it in items if it.kind == "cad" and it.body == "chassis"]
    for r in rockers:
        c0 = r.primitive.triangles.reshape(-1, 3).mean(0)
        near = sorted(chassis, key=lambda c: float(np.min(np.linalg.norm(c.primitive.triangles.reshape(-1, 3)[::7]
                                                                         - c0, axis=1))))
        pairs += [[r.name, c.name] for c in near[:2]]
    return {"corner": corner, "items": [{"name": it.name, "label": names[it.name], "kind": it.kind, "body": it.body}
                                        for it in items],
            "pairs": pairs, "rim": env.rim_source, "envelope": env.source,
            "required": {k: float(v) for k, v in env.required.items()}, "assumptions": list(env.assumptions)}


def _label(s: Any, it: Any) -> str:
    if it.kind == "cad" and s.cad is not None:
        return s.cad.parts[int(it.name.split(":")[1])]["display"]
    return it.name.replace("_", " ")


def _pair_distance(model: Any, by: Mapping[str, Any], a: str, b: str, trim: float) -> tuple[float, Any, Any]:
    from suspkin.clearance.geometry import Mesh, distance
    from suspkin.clearance.scene import _end_trims, trimmed

    ia, ib = by[a], by[b]
    pa, pb = trimmed(ia, _end_trims(ia, ib, model, trim)), trimmed(ib, _end_trims(ib, ia, model, trim))
    if isinstance(pa, Mesh) and isinstance(pb, Mesh):
        return mesh_mesh(pa.triangles, pb.triangles)
    d = distance(pa, pb)
    return float(d.value), d.point_a, d.point_b


def clearance(s: Any, corner: str, bump: float, rack: float, pairs: Sequence[Sequence[str]] | None = None,
              sweep: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """Signed clearance (mm, negative = overlap) of the nominated pairs of a corner at its current pose (bump mm,
    car rack mm) and, with ``sweep`` {bump: [lo, hi, step], rack: [lo, hi, step]?}, the minimum over that grid with
    the pose where it occurs. Closest points are in the body frame (right corners mirrored), for the dimension
    line. Uses ``suspkin.clearance`` (scene, the car's own rim, distance functions); CAD parts are meshes."""
    from suspkin.clearance.scene import build_scene, resolve_rim
    from suspkin.server.session import CORNERS, SessionError

    s._need()
    if corner not in CORNERS:
        raise SessionError(f"unknown corner '{corner}' (FL, FR, RL, RR)")
    axle, side = CORNERS[corner]
    model = s.models[axle]
    env = resolve_rim(envelope_of(s), getattr(model, "hardpoints", None))
    if pairs is None:
        pairs = clearance_items(s, corner)["pairs"]
    off = np.asarray(s._vm.offsets[axle], float)
    sgn = np.array([1.0, -1.0, 1.0]) if side == "right" else np.ones(3)

    def scene(q: Any) -> dict[str, Any]:
        return {it.name: it for it in build_scene(model, q, env) + _cad_items(s, corner, q)}

    def out_pt(p: Any) -> list[float | None]:
        return [_f(x, 4) for x in (np.asarray(p, float) + off) * sgn]

    def measure(q: Any) -> dict[str, tuple[float, Any, Any]]:
        by = scene(q)
        res = {}
        for a, b in pairs:
            if a not in by or b not in by:
                raise SessionError(f"pair {a}~{b}: not in the scene of this corner (known: {sorted(by)})")
            res[f"{a}~{b}"] = _pair_distance(model, by, a, b, env.trim_mm)
        return res

    q, st = _template_q(s, corner, float(bump), float(rack))
    if q is None or st.value != "OK":
        raise SessionError(f"the corner does not assemble at bump {bump:+.2f} mm, rack {rack:+.2f} mm ({st.value})")
    now = measure(q)
    rows = []
    by0 = scene(q)
    for a, b in pairs:
        k = f"{a}~{b}"
        d, pa, pb = now[k]
        rows.append({"pair": k, "a": a, "b": b, "label_a": _label(s, by0[a]), "label_b": _label(s, by0[b]),
                     "required_mm": env.required_for(k, a, b),
                     "now": {"mm": _f(d, 4), "point_a": out_pt(pa), "point_b": out_pt(pb)}})
    res: dict[str, Any] = {"corner": corner, "bump": bump, "rack": rack, "pairs": rows, "rim": env.rim_source,
                           "envelope": env.source, "generation": s.generation}
    if sweep:
        has_rack = "rack_travel" in model.drivers
        bl = [float(x) for x in sweep.get("bump", (-25.0, 25.0, 5.0))]
        _check_grid("bump", bl)
        if sweep.get("rack"):
            _check_grid("rack", [float(x) for x in sweep["rack"]])
        rl = sweep.get("rack")
        rt = (rack if side == "left" else -rack) if has_rack else 0.0
        if rl and has_rack:
            r3 = [float(x) for x in rl]
            r3 = [r3[0], r3[1], r3[2]] if side == "left" else [-r3[1], -r3[0], r3[2]]
        else:
            r3 = [rt, rt, 1.0] if has_rack else None
        t = s._sweep(axle, (bl[0], bl[1], bl[2]), tuple(r3) if r3 else None)
        best: dict[str, tuple[float, float, float, Any, Any]] = {}
        bad = 0
        for i in range(len(t)):
            qi = t.q[i] if t.q else None
            if qi is None or t.status[i].value != "OK":
                bad += 1
                continue
            for k, (d, pa, pb) in measure(qi).items():
                if k not in best or d < best[k][0]:
                    rr = float(t["rack_mm"][i])
                    best[k] = (d, float(t["bump_mm"][i]), rr if side == "left" else -rr, pa, pb)
        for r in rows:
            b = best.get(r["pair"])
            r["sweep"] = None if b is None else {"min_mm": _f(b[0], 4), "bump": b[1], "rack": b[2],
                                                 "point_a": out_pt(b[3]), "point_b": out_pt(b[4])}
        res["sweep"] = {"bump": bl, "rack": rl, "poses": len(t), "unsolved": bad}
    return res


#: clearance sweep grid: step bounds (mm) and the largest number of poses one request may ask for
SWEEP_STEP_MM = (0.5, 25.0)
SWEEP_MAX_POSES = 2000


def _check_grid(name: str, g: Sequence[float]) -> None:
    from suspkin.server.session import SessionError
    if len(g) != 3 or not all(math.isfinite(x) for x in g) or g[1] < g[0]:
        raise SessionError(f"sweep {name} must be [lo, hi, step] with finite lo <= hi")
    if not SWEEP_STEP_MM[0] <= g[2] <= SWEEP_STEP_MM[1]:
        raise SessionError(f"sweep {name} step must be between {SWEEP_STEP_MM[0]:g} and {SWEEP_STEP_MM[1]:g} mm")
    if (g[1] - g[0]) / g[2] + 1 > SWEEP_MAX_POSES or abs(g[0]) > 500 or abs(g[1]) > 500:
        raise SessionError(f"sweep {name}: at most {SWEEP_MAX_POSES} poses within +-500 mm")


# ================================================================================================= forces

#: the load cases of the app's force colouring (``suspkin.forces.cases.STANDARD_CASES`` by name)
FORCE_CASES = ("braking", "cornering", "bump_3g", "brake_corner")


def force_cases() -> list[dict[str, Any]]:
    from suspkin.forces.cases import STANDARD_CASES

    by = {c.name: c for c in STANDARD_CASES}
    label = {"braking": "Braking", "cornering": "Cornering", "bump_3g": "Bump", "brake_corner": "Combined"}
    return [{"name": n, "label": label[n], "description": by[n].description, "ax_g": by[n].ax_g,
             "ay_g": by[n].ay_g, "vertical_g": by[n].vertical_g} for n in FORCE_CASES]


def _force_axles(s: Any) -> dict[str, Any]:
    from suspkin.forces.cases import axle_from_file

    key = (s.generation,)
    if key not in s._forces_axles:
        s._forces_axles = {key: {ax: axle_from_file(s.edited(ax)) for ax in ("front", "rear")}}
    return s._forces_axles[key]


def forces(s: Any, case: Mapping[str, Any], vehicle: Mapping[str, Any] | None = None,
           poses: Mapping[str, Mapping[str, float]] | None = None) -> dict[str, Any]:
    """Axial force (N, tension +) of every member of the four corners under a load case at each corner's pose.

    ``case``: {name, ax_g, ay_g, vertical_g} (g; ISO: a_x + forward, a_y + left turn). The vehicle values come from
    the project's ``vehicle`` block, the hardpoint files and ``vehicle`` here (``vehicle_from``; no friction
    check); a value no source gives is reported in ``missing`` (ok False) instead of being assumed. ``poses``:
    corner -> {bump, rack} (mm; car rack), default design."""
    import re as _re

    from suspkin.forces.cases import LoadCase, LoadCaseError, tyre_loads, vehicle_from
    from suspkin.forces.structure import TorqueReaction, corner_loads
    from suspkin.server.session import CORNERS

    s._need()
    axles = _force_axles(s)
    given: dict[str, Any] = {}
    for hf in (s.files["front"], s.files["rear"]):
        v = hf.vehicle_value("front_weight_fraction")
        if v is not None:
            given["front_weight_fraction"] = float(v)
    from suspkin.app.project import VEHICLE_KEYS
    given.update({k: v for k, v in (s.project.vehicle or {}).items() if k in VEHICLE_KEYS})
    given.update({k: float(v) for k, v in (vehicle or {}).items() if v is not None})
    missing: list[str] = []
    probe = dict(given)
    veh = None
    for _ in range(40):
        try:
            veh = vehicle_from(probe, axles, require_mu=False)
            break
        except LoadCaseError as exc:
            m = _re.search(r"vehicle value '(\w+)'", str(exc))
            if not m:
                if missing:          # the probe values themselves are not a consistent car: report the gaps
                    break
                return {"ok": False, "missing": missing, "message": str(exc)}
            missing.append(m.group(1))
            probe[m.group(1)] = 0.5 if "fraction" in m.group(1) else 1.0
    if missing or veh is None:
        return {"ok": False, "missing": missing,
                "message": "Give " + ", ".join(missing) + " (no file names them and they cannot be derived)."}
    lc = LoadCase(str(case.get("name", "case")), str(case.get("description", "")),
                  ax_g=float(case.get("ax_g", 0.0)), ay_g=float(case.get("ay_g", 0.0)),
                  vertical_g=float(case.get("vertical_g", 1.0)))
    ids = {}
    for an, a in axles.items():
        for cid, sd in a.corners.items():
            ids[(an, sd)] = cid
    file_corners = {cid: (an, sd) for (an, sd), cid in ids.items()}
    tl = tyre_loads(veh, lc, file_corners)
    out: dict[str, Any] = {}
    for c, (axle, side) in CORNERS.items():
        cid = ids.get((axle, side))
        if cid is None:
            continue
        t = tl[cid]
        p = (poses or {}).get(c, {})
        q, st = _template_q(s, c, float(p.get("bump", 0.0)), float(p.get("rack", 0.0)))
        if q is None or st.value != "OK":
            out[c] = {"ok": False, "status": st.value, "members": []}
            continue
        a = axles[axle]
        cl = corner_loads(a.model, q, t.load, side=side, cad=a.cad,
                          reaction=TorqueReaction(veh.brake_reaction.get(axle, "outboard"),
                                                  veh.drive_reaction.get(axle, "outboard")))
        out[c] = {"ok": cl.ok, "status": cl.status.value, "message": cl.message, "placards": list(cl.placards),
                  "tyre_force_N": [_f(x, 3) for x in t.load.force],
                  "members": [{"name": m.name, "kind": m.kind, "i": m.i, "j": m.j, "axial_N": _f(m.axial_N, 3),
                               "label": m.label} for m in cl.members]}
    return {"ok": True, "case": {"name": lc.name, "ax_g": lc.ax_g, "ay_g": lc.ay_g, "vertical_g": lc.vertical_g},
            "corners": out, "vehicle_sources": dict(veh.sources), "generation": s.generation,
            "vehicle": {k: _f(getattr(veh, k), 6) for k in ("mass_kg", "cg_height_mm", "front_weight_fraction",
                                                            "wheelbase_mm")}}
