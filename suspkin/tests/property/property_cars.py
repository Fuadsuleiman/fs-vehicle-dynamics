"""Random valid corners, axles and cars for the property tests (seeded numpy; hypothesis is not a dependency).

Every random car is a perturbation of one of the shipped examples (``data/reference``, ``data/examples``, the
generic FS car), one per topology family of ``docs/TOPOLOGIES.md``: double wishbone with pushrod, pullrod or a
direct-acting damper, MacPherson, multilink (two arms, four-link, five-rod), trailing and semi-trailing arm, and the
solid-axle and twist-beam axle files. Each point moves by a uniform amount within ``amp`` mm; a draw is rejected
(and redrawn) when the loader refuses it, the model does not build, the mobility report is not clean, or the corner
does not solve over the bump travel the tests use. The base documents are first written in a canonical form
(ISO 8855, mm, no origin offset, left corner only) so that every frame / unit transform starts from the same numbers.

Cost control: ``SUSPKIN_PROPERTY_EXAMPLES`` (default 2) random cars per base and invariant, ``SUSPKIN_PROPERTY_SEED``
(default 20261117) the base seed. ``SUSPKIN_PROPERTY_EXAMPLES=25`` is the deep run.
"""
from __future__ import annotations

import copy
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterator

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data"

N_EXAMPLES = int(os.environ.get("SUSPKIN_PROPERTY_EXAMPLES", "2"))
SEED = int(os.environ.get("SUSPKIN_PROPERTY_SEED", "20261117"))

#: base corner files: (key, path relative to data/, perturbation amplitude mm)
CORNER_BASES: dict[str, tuple[str, float]] = {
    "dw_pushrod": ("examples/generic_fs_car/front.yaml", 6.0),
    "dw_pushrod_rear": ("examples/generic_fs_car/rear.yaml", 6.0),
    "dw_pushrod_s06": ("reference/illustrative_pushrod_corner.yaml", 4.0),
    "dw_pullrod": ("examples/double_wishbone_pullrod.yaml", 5.0),
    "dw_direct": ("examples/double_wishbone_direct_acting.yaml", 6.0),
    "dw_blundell": ("reference/blundell_4_10_front_left.yaml", 5.0),
    "macpherson": ("examples/macpherson_blundell_2_3_2.yaml", 5.0),
    "multilink_two_arms": ("examples/multilink_blundell_4_10_two_arms.yaml", 4.0),
    "multilink_four_link": ("examples/multilink_four_link.yaml", 4.0),
    "multilink_five_rod": ("examples/multilink_knapczyk_five_rod.yaml", 3.0),
    "trailing_arm": ("examples/trailing_arm_dixon.yaml", 6.0),
    "semi_trailing_arm": ("examples/semi_trailing_arm_dixon.yaml", 6.0),
}
#: the subsets most invariants run on (cheap default: one per topology family)
STEERED = ("dw_pushrod", "dw_pullrod", "dw_direct", "macpherson", "multilink_four_link")
FAMILIES = ("dw_pushrod", "dw_pullrod", "dw_direct", "macpherson", "multilink_four_link", "multilink_five_rod",
            "trailing_arm", "semi_trailing_arm")

AXLE_BASES: dict[str, tuple[str, float]] = {
    "solid_four_link": ("examples/solid_axle_dixon_four_link.yaml", 5.0),
    "solid_panhard": ("examples/solid_axle_dixon_panhard.yaml", 5.0),
    "solid_watts": ("examples/solid_axle_watts.yaml", 4.0),
    "solid_leaf": ("examples/solid_axle_hotchkiss_leaf.yaml", 4.0),
    "twist_beam": ("examples/twist_beam.yaml", 4.0),
}


def _load(rel: str) -> dict[str, Any]:
    return yaml.safe_load((DATA / rel).read_text(encoding="utf-8"))


def canonical_corner_doc(key: str) -> dict[str, Any]:
    """The base corner as a one-corner ISO 8855 mm document on the left template (points as the loader sees them)."""
    from suspkin.model import load_hardpoints_dict

    doc = _load(CORNER_BASES[key][0])
    hf = load_hardpoints_dict(copy.deepcopy(doc))
    blk = copy.deepcopy(next(b for b in doc["corners"]))
    c = hf.corners[blk["id"]]
    blk = {"id": "FL" if (doc.get("axle") or "front") == "front" else "RL", "side": "left",
           "topology": copy.deepcopy(blk["topology"]),
           "points": {k: [float(x) for x in v] for k, v in c.points.items() if k in blk["points"]},
           "wheel": {"loaded_radius": float(c.loaded_radius)} if c.loaded_radius else {}}
    st = blk["topology"].get("steering")
    if isinstance(st, dict) and "axis" in st:
        st["axis"] = [float(x) for x in c.topology.rack_axis]
    out = {"schema": "suspkin.hardpoints/1", "name": f"property {key}", "axle": doc.get("axle") or "front",
           "conventions": {"frame": "ISO8855", "units": "mm", "origin": "ground, mid-track, axle line"},
           "corners": [blk]}
    if doc.get("vehicle"):
        out["vehicle"] = copy.deepcopy(doc["vehicle"])
    return out


@dataclass
class RandomCorner:
    """One accepted random corner: its document (ISO, mm), the loaded corner and the built model."""

    key: str
    index: int
    doc: dict[str, Any]
    hp: Any
    model: Any

    def __repr__(self) -> str:   # shown in a failing parametrised test id
        return f"{self.key}#{self.index}"


def perturb_points(points: dict[str, list[float]], rng: np.random.Generator, amp: float) -> dict[str, list[float]]:
    """Every point moved by U(−amp, amp) mm per coordinate; CP (a construction point) follows WC."""
    out = {}
    dwc = None
    for k, v in points.items():
        d = rng.uniform(-amp, amp, 3)
        if k == "WC":
            dwc = d
        out[k] = [float(x) for x in np.asarray(v) + d]
    if "CP" in out and dwc is not None:
        out["CP"] = [float(x) for x in np.asarray(points["CP"]) + dwc]
    if "SP" in out and dwc is not None:      # keep the alignment sensible: SP moves with WC plus a small tilt
        # (±0.05 amp on a ~50 mm axis: static toe and camber within about ±0.35°, an aligned car)
        out["SP"] = [float(x) for x in np.asarray(points["SP"]) + dwc + rng.uniform(-0.05 * amp, 0.05 * amp, 3)]
    return out


def corner_accepts(model: Any, bump: float = 25.0, rack: float | None = 8.0) -> bool:
    """Accept a corner that solves at ±bump (and ±rack when steered) with a clean mobility report."""
    from suspkin.outputs.pose import solve_pose
    from suspkin.topology import corner_mobility

    try:
        if not corner_mobility(model).ok:
            return False
    except Exception:  # noqa: BLE001 - a draw the rank check cannot handle is simply rejected
        return False
    for z in (-bump, bump):
        if not solve_pose(model, wheel_centre_z=z).ok:
            return False
    if rack and "rack_travel" in model.drivers:
        for r in (-rack, rack):
            if not solve_pose(model, wheel_centre_z=0.0, rack_travel=r).ok:
                return False
    return True


def random_corner(key: str, index: int, amp: float | None = None,
                  accept: Callable[[Any], bool] = corner_accepts, max_tries: int = 40) -> RandomCorner:
    """The ``index``-th accepted random corner of base ``key`` (deterministic for a seed). Index 0 is the base."""
    from suspkin.model import HardpointError, build_corner, load_hardpoints_dict

    base = canonical_corner_doc(key)
    amp = CORNER_BASES[key][1] if amp is None else amp
    rng = np.random.default_rng([SEED, _stable(key), index])
    for _ in range(max_tries):
        doc = copy.deepcopy(base)
        if index > 0:
            blk = doc["corners"][0]
            blk["points"] = perturb_points(blk["points"], rng, amp)
        try:
            hf = load_hardpoints_dict(copy.deepcopy(doc))
        except HardpointError:
            continue
        hp = next(iter(hf.corners.values()))
        try:
            model = build_corner(hp)
        except Exception:  # noqa: BLE001 - a topology build refusal rejects the draw
            continue
        if accept(model):
            return RandomCorner(key, index, doc, hp, model)
        if index == 0:
            break
    raise RuntimeError(f"no accepted random corner for {key}#{index} in {max_tries} tries")


def _stable(key: str) -> int:
    return int.from_bytes(key.encode("utf-8")[:8].ljust(8, b"\0"), "little") % (2 ** 31)


def corner_cases(keys: tuple[str, ...] = FAMILIES, n: int | None = None) -> list[tuple[str, int]]:
    """(key, index) pairs for pytest parametrisation: the base (index 0) plus ``n`` − 1 random draws per key."""
    n = N_EXAMPLES if n is None else n
    return [(k, i) for k in keys for i in range(max(1, n))]


_CACHE: dict[tuple[str, int], RandomCorner] = {}


def cached_corner(key: str, index: int) -> RandomCorner:
    """``random_corner`` memoised for the test session (the models are not mutated by the tests)."""
    if (key, index) not in _CACHE:
        _CACHE[(key, index)] = random_corner(key, index)
    return _CACHE[(key, index)]


# ----------------------------------------------------------------------------- frame transforms

AXIS_CODES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")


def random_cad_frame(rng: np.random.Generator) -> tuple[str, str]:
    """A random right-handed CAD axis pair (forward, up) with different axes."""
    while True:
        f, u = rng.choice(AXIS_CODES, 2)
        if f[1] != u[1]:
            return str(f), str(u)


def to_source_frame(doc: dict[str, Any], forward: str, up: str, units: str, offset: np.ndarray) -> dict[str, Any]:
    """The same car written in a CAD_AXES frame, length unit and origin offset (the inverse of the loader's map
    r = s R (r_src − o)). Directions (the rack axis) take Rᵀ; the loaded radius and the stated lengths the unit."""
    from suspkin.model.frames import UNITS, rotation_from_axes

    R = rotation_from_axes(forward, up)
    s = UNITS[units]
    out = copy.deepcopy(doc)
    out["conventions"] = {"frame": "CAD_AXES", "cad_axes": {"forward": forward, "up": up}, "units": units,
                          "origin": "ground, mid-track, axle line", "origin_offset": [float(x) for x in offset]}

    def pt(v: list[float]) -> list[float]:
        return [float(x) for x in R.T @ (np.asarray(v, float) / s) + offset]

    for blk in out["corners"]:
        blk["points"] = {k: pt(v) for k, v in blk["points"].items()}
        if blk.get("extra_points"):
            blk["extra_points"] = {k: pt(v) for k, v in blk["extra_points"].items()}
        st = blk["topology"].get("steering")
        if isinstance(st, dict) and "axis" in st:
            st["axis"] = [float(x) for x in R.T @ np.asarray(st["axis"], float)]
        if blk.get("wheel", {}).get("loaded_radius"):
            blk["wheel"]["loaded_radius"] = float(blk["wheel"]["loaded_radius"]) / s
    return out


def mirrored_right_doc(doc: dict[str, Any]) -> dict[str, Any]:
    """The left corner of ``doc`` typed in again as an explicit right corner (y → −y, rack axis mirrored: the
    right half of a symmetric rack), in one two-corner axle file."""
    out = copy.deepcopy(doc)
    left = out["corners"][0]
    left.pop("symmetric_partner", None)
    right = copy.deepcopy(left)
    right["id"] = left["id"][0] + "R"
    right["side"] = "right"
    right["points"] = {k: [v[0], -v[1], v[2]] for k, v in right["points"].items()}
    st = right["topology"].get("steering")
    if isinstance(st, dict) and "axis" in st:
        ax = st["axis"]
        st["axis"] = [ax[0], -ax[1], ax[2]]
    out["corners"] = [left, right]
    return out


def iter_random(keys: tuple[str, ...], n: int | None = None) -> Iterator[RandomCorner]:
    """Every accepted random corner of ``corner_cases(keys, n)``."""
    for k, i in corner_cases(keys, n):
        yield cached_corner(k, i)


# ----------------------------------------------------------------------------- axles

def random_axle_doc(key: str, index: int, rng: np.random.Generator | None = None) -> dict[str, Any]:
    """An axle document with every point moved by U(−amp, amp) mm (a symmetric file stays symmetric: only the
    *_L points and the unsided points move, the loader mirrors the rest)."""
    rel, amp = AXLE_BASES[key]
    doc = _load(rel)
    if index == 0:
        return doc
    rng = rng or np.random.default_rng([SEED, _stable(key), index])
    pts = doc["points"]
    for k in list(pts):
        if doc.get("symmetric") and k.endswith("_R") and k[:-2] + "_L" in pts:
            continue
        d = rng.uniform(-amp, amp, 3)
        if not (k.endswith("_L") or k.endswith("_R")) and doc.get("symmetric"):
            d[1] = 0.0 if abs(pts[k][1]) < 1e-9 else d[1]
        pts[k] = [float(x) for x in np.asarray(pts[k], float) + d]
    return doc


def axle_to_source_frame(doc: dict[str, Any], forward: str, up: str, units: str, offset: np.ndarray) -> dict[str, Any]:
    """An axle document written in a CAD_AXES frame, unit and origin offset (as ``to_source_frame``). A symmetric
    file keeps its flag and only its own points, so the loader's mirror is exercised in the new frame; the Watt's
    pivot axis and the drag-link axis take Rᵀ."""
    from suspkin.model.frames import UNITS, rotation_from_axes

    R = rotation_from_axes(forward, up)
    s = UNITS[units]
    out = copy.deepcopy(doc)
    out["conventions"] = {"frame": "CAD_AXES", "cad_axes": {"forward": forward, "up": up}, "units": units,
                          "origin": "ground, mid-track, axle line", "origin_offset": [float(x) for x in offset]}
    out["points"] = {k: [float(x) for x in R.T @ (np.asarray(v, float) / s) + offset] for k, v in doc["points"].items()}
    for loc in out["topology"].get("locators") or []:
        if "pivot_axis" in loc:
            loc["pivot_axis"] = [float(x) for x in R.T @ np.asarray(loc["pivot_axis"], float)]
    st = out["topology"].get("steering")
    if st and st.get("drag_link"):
        st["drag_link"]["axis"] = [float(x) for x in R.T @ np.asarray(st["drag_link"]["axis"], float)]
    out["wheel"]["loaded_radius"] = float(doc["wheel"]["loaded_radius"]) / s
    return out
