"""Pictures of the hardpoint workbook: a generic schematic of a double-wishbone corner for every point, in a front view
and a side view, with that point in red, the parts it belongs to in their link-family colours (desktop/DESIGN.md) and
everything else grey. Generic drawings only: a made-up corner (the generic FS car's arms), never a team's CAD.

The corner is one 3-D point set per variant (``corner_points``: the steering, rack or fixed toe link, and the spring
path, one of ``spec.LAYOUTS``), projected twice:

* front view, seen from the front of the car with the wheel on the right, slightly from above and the side (as the
  app's corner diagram), so the front and rear pivots stand apart;
* side view, seen from the car's left, the front of the car to the left: here "front pivot" and "rear pivot" are
  obvious.

Where a member's place varies between cars (the tie rod or toe link, where the push or pullrod attaches, the rocker
and the damper), a line under the front view says the drawn position is only indicative (``placement_note``): the
point is the joint the sheet's "where to measure" names, wherever the car has it.

The renderer is plain Python (Pillow, drawn at 3x and reduced for smooth lines; the bundled Source Sans 3 font), so the
PNG files are reproducible: ``python scripts/make_workbook_pictures.py`` writes ``io/workbook/img/`` with
``drawing.json``, the hash of each picture's drawing calls (``drawing_hash``, the same on every platform), and
``--check`` compares the drawings on any platform and the pixels on Linux, where the shipped files are made.
"""
from __future__ import annotations

import hashlib
import json
import math
from functools import lru_cache
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.io.workbook.spec import DW_KEYS, INBOARD, LAYOUTS

IMG_DIR = Path(__file__).resolve().parent / "img"
#: size of one picture (px): the two views side by side
SIZE = (600, 262)
PANEL_W = 300
SS = 3                          # supersampling

GREY = (0xC3, 0xCA, 0xD1)
GREY_DARK = (0x9A, 0xA3, 0xAC)
RED = (0xC6, 0x28, 0x28)
TEXT = (0x33, 0x39, 0x3F)
MUTED = (0x5A, 0x64, 0x6E)
FAMILY = {"lower": (0x2B, 0x6C, 0xB0), "upper": (0x1F, 0x8A, 0x70), "tierod": (0xB7, 0x79, 0x1F),
          "rod": (0x3D, 0x46, 0x50), "upright": (0x5A, 0x64, 0x70), "wheel": (0x5A, 0x64, 0x70)}
TYRE_FILL = (0xEE, 0xF0, 0xF2)
TYRE_EDGE = (0xAE, 0xB6, 0xBE)
GROUND = (0x8C, 0x95, 0x9E)

#: the generic corner's arms, wheel and steering (ISO 8855 mm, left corner): the generic FS car's front axle
BASE: dict[str, list[float]] = {
    "LF": [150, 250, 112], "LR": [-150, 250, 118], "UF": [120, 300, 285], "UR": [-120, 300, 280],
    "LBJ": [5, 570, 120], "UBJ": [-10, 545, 330], "TRO": [-70, 560, 150], "TRI": [-75, 240, 137],
    "WC": [0, 600, 230], "SP": [0, 550, 230], "CP": [0, 600, 0]}
#: where the rod's outer end sits on each body
ROD_OUTER = {"lower_wishbone": [-5, 525, 135], "upper_wishbone": [-8, 505, 318], "upright": [-3, 553, 228]}
#: the rocker, damper and their chassis points above (pushrod) or below (pullrod) the arms
ROCKER_HIGH = {"PI": [-5, 285, 470], "RA1": [-30, 255, 430], "RA2": [25, 257, 437], "RD": [0, 235, 500],
               "DC": [0, 60, 470]}
ROCKER_LOW = {"PI": [-5, 268, 78], "RA1": [-30, 238, 108], "RA2": [25, 240, 114], "RD": [0, 218, 52],
              "DC": [0, 60, 84]}
#: a direct-acting damper: its moving end on the body and its chassis end
DIRECT = {"lower_wishbone": ([0, 430, 116], [0, 330, 440]), "upper_wishbone": ([0, 430, 300], [0, 300, 470]),
          "upright": ([-3, 553, 290], [-3, 380, 480])}
RADIUS = 230.0


def variant_id(steering: str, layout: str) -> str:
    """The file-name stem of a variant: ``rack__pushrod-lower_wishbone``."""
    return f"{'rack' if steering == 'rack' else 'toe'}__{layout.replace(':', '-')}"


def variants() -> list[tuple[str, str]]:
    """Every (steering, layout) the pictures are drawn for."""
    return [(st, lay) for st in ("rack", "fixed_toe_link") for lay in LAYOUTS]


def keys_of(layout: str) -> list[str]:
    """The points a variant has (a direct-acting corner has no rod and no rocker)."""
    rod = LAYOUTS[layout][0]
    return [k for k in DW_KEYS if rod != "none" or k not in ("PO", "PI", "RA1", "RA2")]


def picture_path(steering: str, layout: str, key: str) -> Path:
    """The shipped PNG of one point of one variant."""
    return IMG_DIR / f"{variant_id(steering, layout)}__{key}.png"


def corner_points(steering: str, layout: str) -> dict[str, np.ndarray]:
    """The generic corner of a variant (ISO 8855 mm, left corner)."""
    rod, att, dmp = LAYOUTS[layout]
    P = {k: np.array(v, float) for k, v in BASE.items()}
    if steering != "rack":
        P["TRI"] = np.array([-75.0, 300.0, 145.0])
    if rod != "none":
        P["PO"] = np.array(ROD_OUTER[att or "lower_wishbone"], float)
        for k, v in (ROCKER_HIGH if rod == "pushrod" else ROCKER_LOW).items():
            P[k] = np.array(v, float)
    else:
        rd, dc = DIRECT[dmp]
        P["RD"], P["DC"] = np.array(rd, float), np.array(dc, float)
    return P


def members(steering: str, layout: str, P: Mapping[str, np.ndarray]) -> list[dict[str, Any]]:
    """The drawn parts: {name, family, keys (the points it belongs to), lines [[a, b] of 3-D points], width}."""
    rod, att, dmp = LAYOUTS[layout]

    def on_kingpin(z: float) -> np.ndarray:
        a, b = P["LBJ"], P["UBJ"]
        t = (z - a[2]) / (b[2] - a[2])
        return a + t * (b - a)
    out = [
        {"name": "lower wishbone", "family": "lower", "keys": ["LF", "LR", "LBJ"],
         "lines": [[P["LF"], P["LBJ"]], [P["LR"], P["LBJ"]], [P["LF"], P["LR"]]], "w": 2.6},
        {"name": "upper wishbone", "family": "upper", "keys": ["UF", "UR", "UBJ"],
         "lines": [[P["UF"], P["UBJ"]], [P["UR"], P["UBJ"]], [P["UF"], P["UR"]]], "w": 2.6},
        {"name": "upright", "family": "upright", "keys": ["LBJ", "UBJ", "TRO", "WC", "SP", "CP"],
         "lines": [[P["LBJ"], P["UBJ"]], [on_kingpin(P["WC"][2]), P["SP"]], [on_kingpin(P["TRO"][2]), P["TRO"]]],
         "w": 3.4},
        {"name": "spin axis", "family": "wheel", "keys": ["WC", "SP"], "lines": [[P["SP"], P["WC"]]], "w": 1.6},
        {"name": "tie rod" if steering == "rack" else "toe link (fixed)", "family": "tierod", "keys": ["TRO", "TRI"],
         "lines": [[P["TRO"], P["TRI"]]], "w": 2.4},
    ]
    if steering == "rack":
        out.append({"name": "rack", "family": "tierod", "keys": ["TRI"],
                    "lines": [[P["TRI"], P["TRI"] * np.array([1, 0, 1]) + np.array([0, 40, 0])]], "w": 5.0,
                    "soft": True})
    if rod != "none":
        ra = 0.5 * (P["RA1"] + P["RA2"])
        out.append({"name": "pull rod" if rod == "pullrod" else "pushrod", "family": "rod", "keys": ["PO", "PI"],
                    "lines": [[P["PO"], P["PI"]]], "w": 2.2})
        out.append({"name": "rocker", "family": "rod", "keys": ["PI", "RA1", "RA2", "RD"],
                    "lines": [[P["PI"], ra], [ra, P["RD"]], [P["RD"], P["PI"]], [P["RA1"], P["RA2"]]], "w": 2.4,
                    "fill": [P["PI"], ra, P["RD"]]})
    out.append({"name": "damper", "family": "rod", "keys": ["RD", "DC"], "lines": [[P["RD"], P["DC"]]], "w": 4.2})
    return out


# ------------------------------------------------------------------------------------------------ projection
def front_xy(p: np.ndarray) -> tuple[float, float]:
    """Front view, the wheel on the right, a little from above and the side (rear points right and lower)."""
    s = 0.36
    return 20.0 + s * p[1] - 0.18 * p[0], 200.0 - s * p[2] - 0.10 * p[0]


def side_xy(p: np.ndarray) -> tuple[float, float]:
    """Side view from the car's left: the front of the car to the left."""
    s = 0.36
    return 150.0 - s * p[0], 200.0 - s * p[2]


@lru_cache(maxsize=4)
def _font(size: int, bold: bool = False) -> Any:
    from PIL import ImageFont
    here = Path(__file__).resolve().parents[2] / "library" / "fonts"
    name = "SourceSans3-Semibold.ttf" if bold else "SourceSans3-Regular.ttf"
    return ImageFont.truetype(str(here / name), size)


class _Canvas:
    """A supersampled drawing in picture pixels."""

    def __init__(self, size: tuple[int, int]) -> None:
        from PIL import Image, ImageDraw
        self.img = Image.new("RGB", (size[0] * SS, size[1] * SS), (255, 255, 255))
        self.d = ImageDraw.Draw(self.img)
        self.size = size
        #: every drawing call (rounded): the picture's geometry, the same on every platform (``drawing_hash``)
        self.ops: list[tuple[Any, ...]] = []

    def _op(self, *a: Any) -> None:
        def r(v: Any) -> Any:
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                return round(float(v), 1) + 0.0
            if isinstance(v, (list, tuple)):
                return [r(x) for x in v]
            return v
        self.ops.append(tuple(r(x) for x in a))

    def line(self, a: Sequence[float], b: Sequence[float], col: tuple[int, int, int], w: float) -> None:
        self._op("line", a, b, col, w)
        A, B = [c * SS for c in a], [c * SS for c in b]
        ww = max(1, int(round(w * SS)))
        self.d.line([tuple(A), tuple(B)], fill=col, width=ww)
        r = ww / 2.0
        for x, y in (A, B):
            self.d.ellipse([x - r, y - r, x + r, y + r], fill=col)

    def poly(self, pts: Sequence[Sequence[float]], fill: tuple[int, int, int], outline: Any = None,
             w: float = 1.0) -> None:
        self._op("poly", pts, fill, outline, w)
        self.d.polygon([(x * SS, y * SS) for x, y in pts], fill=fill, outline=outline,
                       width=max(1, int(round(w * SS))))

    def circle(self, c: Sequence[float], r: float, fill: Any, outline: Any = None, w: float = 1.0) -> None:
        self._op("circle", c, r, fill, outline, w)
        x, y = c[0] * SS, c[1] * SS
        R = r * SS
        self.d.ellipse([x - R, y - R, x + R, y + R], fill=fill, outline=outline, width=max(1, int(round(w * SS))))

    def rect(self, a: Sequence[float], b: Sequence[float], fill: Any, outline: Any = None, w: float = 1.0,
             radius: float = 0.0) -> None:
        self._op("rect", a, b, fill, outline, w, radius)
        box = [a[0] * SS, a[1] * SS, b[0] * SS, b[1] * SS]
        if radius:
            self.d.rounded_rectangle(box, radius=radius * SS, fill=fill, outline=outline,
                                     width=max(1, int(round(w * SS))))
        else:
            self.d.rectangle(box, fill=fill, outline=outline, width=max(1, int(round(w * SS))))

    def text(self, at: Sequence[float], s: str, col: tuple[int, int, int], size: float = 11.5, bold: bool = False,
             anchor: str = "ls") -> None:
        self._op("text", at, s, col, size, bold, anchor)
        self.d.text((at[0] * SS, at[1] * SS), s, fill=col, font=_font(int(round(size * SS)), bold), anchor=anchor)

    def done(self) -> Any:
        from PIL import Image
        small = self.img.resize(self.size, Image.Resampling.LANCZOS)
        return small.quantize(colors=64, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE)


def _marker(cv: _Canvas, xy: Sequence[float], key: str, col: tuple[int, int, int], big: bool) -> None:
    r = 5.2 if big else 2.6
    edge = (255, 255, 255) if big else col
    if key in INBOARD:
        cv.rect((xy[0] - r, xy[1] - r), (xy[0] + r, xy[1] + r), col, edge, 1.4 if big else 1.0)
    else:
        cv.circle(xy, r, col, edge, 1.4 if big else 1.0)


#: where the red point's label goes (dx, dy, anchor) in each view; the default is up and right
LABEL_FRONT = {"LF": (-9, -4, "rs"), "LR": (-9, 12, "rs"), "UF": (-9, -4, "rs"), "UR": (-9, 12, "rs"),
               "TRI": (0, -9, "ms"), "RA1": (-9, 10, "rs"), "RA2": (-9, -4, "rs"), "DC": (-9, 4, "rs"),
               "WC": (0, -9, "ms"), "SP": (-10, -6, "rs"), "CP": (-9, -4, "rs"), "LBJ": (9, 12, "ls"),
               "UBJ": (9, -4, "ls"), "TRO": (9, 12, "ls"), "PO": (9, -4, "ls"), "PI": (9, -4, "ls"),
               "RD": (9, -4, "ls")}
LABEL_SIDE = {"LF": (0, 16, "ms"), "LR": (0, 16, "ms"), "UF": (0, -9, "ms"), "UR": (0, -9, "ms"),
              "LBJ": (9, 14, "ls"), "UBJ": (9, -4, "ls"), "WC": (9, -6, "ls"), "SP": (-9, -6, "rs"),
              "CP": (9, -4, "ls"), "TRO": (9, 12, "ls"), "TRI": (9, -4, "ls"), "RA1": (9, -4, "ls"),
              "RA2": (-9, -4, "rs"), "PI": (0, -9, "ms"), "PO": (-9, 12, "rs"), "RD": (9, -4, "ls"),
              "DC": (-9, -4, "rs")}


def _view(cv: _Canvas, P: Mapping[str, np.ndarray], mem: list[dict[str, Any]], key: str, proj: Any, ox: float,
          side: bool, caption: str) -> None:
    def xy(p: np.ndarray) -> tuple[float, float]:
        x, y = proj(p)
        return x + ox, y
    # ground and the wheel (behind everything)
    gy = xy(np.array([0.0, 0.0, 0.0]))[1]
    if side:
        c = xy(P["WC"])
        cv.circle(c, RADIUS * 0.36, TYRE_FILL, TYRE_EDGE, 1.2)
        cv.circle(c, RADIUS * 0.36 * 0.70, (255, 255, 255), TYRE_EDGE, 1.0)
    else:
        a = xy(np.array([0.0, 520.0, 460.0]))
        b = xy(np.array([0.0, 690.0, 0.0]))
        cv.rect((a[0], a[1]), (b[0], b[1]), TYRE_FILL, TYRE_EDGE, 1.2, radius=10)
    cv.line((ox + 6, gy), (ox + PANEL_W - 6, gy), GROUND, 1.2)
    for i in range(int(ox + 10), int(ox + PANEL_W - 6), 9):
        cv.line((i, gy + 1), (i - 5, gy + 6), GROUND, 0.8)
    # grey parts first, then the highlighted ones on top
    hi = [m for m in mem if key in m["keys"]]
    lo = [m for m in mem if key not in m["keys"]]
    for group, coloured in ((lo, False), (hi, True)):
        for m in group:
            col = FAMILY[m["family"]] if coloured else GREY
            if m.get("soft"):
                col = tuple(int(0.55 * c + 0.45 * 255) for c in col) if coloured else (0xDD, 0xE1, 0xE5)
            if m.get("fill") is not None:
                fill = tuple(int(0.18 * c + 0.82 * 255) for c in col) if coloured else (0xEE, 0xF0, 0xF2)
                cv.poly([xy(p) for p in m["fill"]], fill)
            for a, b in m["lines"]:
                cv.line(xy(a), xy(b), col, m["w"] + (0.6 if coloured else 0.0))
    # the other points, small and grey; the asked one big and red with its symbol
    for k, p in P.items():
        if k != key:
            _marker(cv, xy(p), k, GREY_DARK, False)
    if key in P:
        at = xy(P[key])
        cv.circle(at, 9.5, (0xF8, 0xD7, 0xD7))
        _marker(cv, at, key, RED, True)
        dx, dy, anc = (LABEL_SIDE if side else LABEL_FRONT).get(key, (9, -4, "ls"))
        cv.text((at[0] + dx, at[1] + dy), key, RED, 13, True, anc)
    cv.text((ox + PANEL_W / 2, 222), caption, MUTED, 11, False, "ms")
    if not side:
        # the names of the highlighted parts, in their colours, under the front view
        names: list[tuple[str, str]] = []
        for m in hi:
            if m["name"] not in [n for n, _ in names] and m["name"] not in ("rack", "spin axis"):
                names.append((m["name"], m["family"]))
        widths = [_font(int(11 * SS), True).getlength(n) / SS for n, _ in names]
        gap = 12.0
        x = ox + PANEL_W / 2 - (sum(widths) + gap * (len(names) - 1)) / 2
        for (nm, fam), w in zip(names, widths):
            cv.text((x, 240), nm, FAMILY[fam], 11, True, "ls")
            x += w + gap
        note = placement_note(key, steering_word(mem), any(m["name"] == "rocker" for m in mem))
        if note:
            cv.text((ox + PANEL_W / 2, 256), note, MUTED, 10.5, False, "ms")
    else:
        # the direction of travel, so front and rear are never guessed
        y = 236.0
        cx = ox + PANEL_W / 2
        cv.line((cx - 62, y), (cx - 18, y), TEXT, 1.4)
        cv.poly([(cx - 68, y), (cx - 60, y - 4), (cx - 60, y + 4)], TEXT)
        cv.text((cx - 12, y + 4), "front of the car", TEXT, 11, True, "ls")


def steering_word(mem: list[dict[str, Any]]) -> str:
    """'tie rod' or 'toe link' (the drawn steering link)."""
    return "toe link" if any(m["name"].startswith("toe link") for m in mem) else "tie rod"


def placement_note(key: str, steer: str = "tie rod", rocker: bool = True) -> str:
    """The line under the front view for a member whose place varies between cars: the drawing shows one place, the
    joint is what to measure."""
    if key in ("TRO", "TRI"):
        return f"{steer[0].upper()}{steer[1:]}: height and position indicative, they vary by car"
    if key in ("PO", "PI"):
        return "Rod: where it attaches is indicative, it varies by car"
    if key in ("RA1", "RA2", "RD", "DC"):
        return ("Rocker and damper: position indicative, it varies by car" if rocker else
                "Damper: where it attaches is indicative, it varies by car")
    return ""


def render(steering: str, layout: str, key: str) -> Any:
    """The picture of one point (a Pillow image, palette PNG-ready)."""
    return _draw(steering, layout, key).done()


def _draw(steering: str, layout: str, key: str) -> "_Canvas":
    P = corner_points(steering, layout)
    if key not in P:
        raise KeyError(f"{key} is not a point of the {layout} variant")
    mem = members(steering, layout, P)
    cv = _Canvas(SIZE)
    _view(cv, P, mem, key, front_xy, 0.0, False, "Front view (the wheel on the right)")
    cv.line((PANEL_W, 8), (PANEL_W, SIZE[1] - 8), (0xE3, 0xE6, 0xE9), 1.0)
    _view(cv, P, mem, key, side_xy, float(PANEL_W), True, "Side view, from the car's left")
    return cv


def render_axes() -> Any:
    """The Setup sheet's picture of suspkin's frame: a car from above and from the side, x forward, y left, z up,
    the origin O on the ground, on the centreline, on the front axle line."""
    return _draw_axes().done()


def _draw_axes() -> "_Canvas":
    W, H = 560, 220
    cv = _Canvas((W, H))
    x_col, y_col, z_col = FAMILY["lower"], (0xC0, 0x39, 0x2B), FAMILY["upper"]
    body_fill, body_edge = (0xE4, 0xE8, 0xEC), (0xAE, 0xB6, 0xBE)
    tyre = (0x3A, 0x42, 0x49)

    def arrow(a: tuple[float, float], b: tuple[float, float], col: tuple[int, int, int]) -> None:
        d = np.array(b) - np.array(a)
        d = d / np.linalg.norm(d)
        n = np.array([-d[1], d[0]])
        tip = np.array(b)
        cv.line(a, tuple(tip - 6 * d), col, 2.2)
        cv.poly([tuple(tip), tuple(tip - 10 * d + 5 * n), tuple(tip - 10 * d - 5 * n)], col)
    # seen from above: forward up the page, the car's left to the left
    ox, oy = 140.0, 112.0
    cv.poly([(ox - 10, 40), (ox + 10, 40), (ox + 26, 100), (ox + 26, 190), (ox - 26, 190), (ox - 26, 100)],
            body_fill, body_edge, 1.2)
    for wx in (ox - 52, ox + 52):
        for wy in (oy, oy + 66):
            cv.rect((wx - 8, wy - 15), (wx + 8, wy + 15), tyre)
    cv.line((ox - 76, oy), (ox + 76, oy), (0x9A, 0xA3, 0xAC), 1.0)
    cv.text((ox + 80, oy + 4), "front axle", MUTED, 10.5)
    arrow((ox, oy), (ox, 22), x_col)
    cv.text((ox + 9, 36), "x forward", x_col, 12, True)
    arrow((ox, oy), (ox - 112, oy), y_col)
    cv.text((ox - 112, oy - 9), "y left", y_col, 12, True)
    cv.circle((ox, oy), 6.5, (255, 255, 255), z_col, 2.0)
    cv.circle((ox, oy), 2.2, z_col)
    cv.text((ox + 10, oy + 22), "z up (towards you)", z_col, 11, True)
    cv.text((ox, H - 6), "Seen from above", MUTED, 11, False, "ms")
    cv.line((W / 2, 10), (W / 2, H - 10), (0xE3, 0xE6, 0xE9), 1.0)
    # seen from the car's left: forward to the left
    gx, gy = 360.0, 170.0
    cv.poly([(gx - 30, gy - 52), (gx + 150, gy - 60), (gx + 175, gy - 30), (gx + 175, gy - 20), (gx - 30, gy - 30)],
            body_fill, body_edge, 1.2)
    for wx in (gx, gx + 130):
        cv.circle((wx, gy - 30), 30, (0x8E, 0x99, 0xA5), (0x5A, 0x64, 0x70), 1.2)
        cv.circle((wx, gy - 30), 17, (0xD5, 0xDA, 0xDF))
    cv.line((W / 2 + 10, gy), (W - 10, gy), GROUND, 1.4)
    for i in range(int(W / 2 + 14), int(W - 10), 9):
        cv.line((i, gy + 1), (i - 5, gy + 6), GROUND, 0.8)
    arrow((gx, gy), (gx, 30), z_col)
    cv.text((gx + 9, 40), "z up", z_col, 12, True)
    arrow((gx, gy), (gx - 92, gy), x_col)
    cv.text((gx - 92, gy - 9), "x forward", x_col, 12, True)
    cv.circle((gx, gy), 4.5, RED, (255, 255, 255), 1.2)
    cv.text((gx + 8, gy - 6), "O", RED, 12, True)
    cv.text((W * 0.75, H - 24), "O: ground, centreline, front axle line", RED, 10.5, True, "ms")
    cv.text((W * 0.75, H - 6), "Seen from the left", MUTED, 11, False, "ms")
    return cv


#: the ground clearance's default points (``suspkin.ground.spec.DEFAULTS``): a generic FS car seen from the left and
#: from the front, the point in red. Car outline in picture pixels (side view: forward to the left)
GROUND_IDS = ("front_wing_left", "front_wing_right", "floor_front", "floor_rear", "chassis_lowest")
GROUND_SIZE = (560, 200)


def ground_picture_path(pid: str) -> Path:
    """The shipped picture of a default clearance point."""
    return IMG_DIR / f"ground__{pid}.png"


def render_ground(pid: str) -> Any:
    """The Setup sheet's picture of a clearance point: where it is on a generic car, side view and front view."""
    return _draw_ground(pid).done()


def _draw_ground(pid: str) -> "_Canvas":
    W, H = GROUND_SIZE
    cv = _Canvas((W, H))
    body_fill, body_edge = (0xE4, 0xE8, 0xEC), (0xAE, 0xB6, 0xBE)
    tyre, rim = (0x5A, 0x64, 0x70), (0xD5, 0xDA, 0xDF)
    wing = FAMILY["lower"]
    gy = 168.0
    # ---- side view, from the car's left: forward to the left
    fx, rx, r = 92.0, 232.0, 30.0
    cv.poly([(42, gy - 16), (40, gy - 26), (70, gy - 44), (150, gy - 54), (170, gy - 82), (196, gy - 84),
             (212, gy - 60), (262, gy - 56), (276, gy - 30), (272, gy - 16)], body_fill, body_edge, 1.2)
    cv.rect((20, gy - 14), (60, gy - 9), wing)                       # front wing ahead of the front wheel
    cv.rect((18, gy - 24), (22, gy - 9), wing)                       # its endplate
    for x in (fx, rx):
        cv.circle((x, gy - r), r, tyre)
        cv.circle((x, gy - r), r * 0.55, rim)
    cv.line((10, gy), (290, gy), GROUND, 1.4)
    for i in range(14, 290, 9):
        cv.line((i, gy + 1), (i - 5, gy + 6), GROUND, 0.8)
    cv.text((150, H - 8), "Seen from the left (front to the left)", MUTED, 10.5, False, "ms")
    # ---- front view: the car's left on the right of the picture
    cx = 430.0
    cv.line((W / 2 + 4, 10), (W / 2 + 4, H - 10), (0xE3, 0xE6, 0xE9), 1.0)
    cv.poly([(cx - 34, gy - 16), (cx - 40, gy - 50), (cx - 18, gy - 86), (cx + 18, gy - 86), (cx + 40, gy - 50),
             (cx + 34, gy - 16)], body_fill, body_edge, 1.2)
    for sx in (-1, 1):
        cv.rect((cx + sx * 92 - 14, gy - 2 * r), (cx + sx * 92 + 14, gy), tyre, radius=4)
    cv.rect((cx - 108, gy - 14), (cx + 108, gy - 9), wing)           # front wing across the front
    for sx in (-1, 1):
        cv.rect((cx + sx * 106 - 2, gy - 26), (cx + sx * 106 + 2, gy - 9), wing)
    cv.line((W / 2 + 12, gy), (W - 10, gy), GROUND, 1.4)
    for i in range(int(W / 2 + 16), W - 10, 9):
        cv.line((i, gy + 1), (i - 5, gy + 6), GROUND, 0.8)
    cv.text((cx - 112, 22), "right", MUTED, 10.5)
    cv.text((cx + 112, 22), "left", MUTED, 10.5, False, "rs")
    cv.text((cx, H - 8), "Seen from the front", MUTED, 10.5, False, "ms")
    # ---- the point, red, in both views
    side = {"front_wing_left": (22, gy - 9), "front_wing_right": (22, gy - 9), "floor_front": (fx, gy - 16),
            "floor_rear": (rx, gy - 16), "chassis_lowest": (160, gy - 16)}[pid]
    front = {"front_wing_left": (cx + 106, gy - 9), "front_wing_right": (cx - 106, gy - 9),
             "floor_front": (cx, gy - 16), "floor_rear": (cx, gy - 16), "chassis_lowest": (cx, gy - 16)}[pid]
    for pt in (side, front):
        cv.circle(pt, 5.5, RED, (255, 255, 255), 1.4)
    word = {"front_wing_left": "lowest point of the front wing, left", "front_wing_right":
            "lowest point of the front wing, right", "floor_front": "floor at the front axle, centreline",
            "floor_rear": "floor at the rear axle, centreline", "chassis_lowest": "lowest point of the chassis or skid"}
    cv.text((12, 20), word[pid], RED, 12, True)
    return cv


def axes_path() -> Path:
    """The shipped axes picture."""
    return IMG_DIR / "axes.png"


def render_all(out_dir: str | Path | None = None) -> list[Path]:
    """Write every picture (``out_dir`` default: the package's ``img`` folder). Returns the paths."""
    out = Path(out_dir) if out_dir is not None else IMG_DIR
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for st, lay in variants():
        for k in keys_of(lay):
            p = out / picture_path(st, lay, k).name
            render(st, lay, k).save(p, optimize=True)
            paths.append(p)
    p = out / "axes.png"
    render_axes().save(p, optimize=True)
    paths.append(p)
    for pid in GROUND_IDS:
        p = out / ground_picture_path(pid).name
        render_ground(pid).save(p, optimize=True)
        paths.append(p)
    (out / DRAWING_FILE).write_text(json.dumps(drawing_hashes(), indent=0, sort_keys=True) + "\n", encoding="utf-8")
    return paths


#: the geometry record of the shipped pictures (file name -> ``drawing_hash``), written with them
DRAWING_FILE = "drawing.json"


def drawing_hash(steering: str | None = None, layout: str | None = None, key: str | None = None) -> str:
    """sha256 of a picture's drawing calls (points, sizes, colours, words; the axes picture with no arguments),
    rounded to 0.1 px: the same on every platform, unlike the pixels (font hinting and antialiasing differ)."""
    cv = _draw_axes() if steering is None else _draw(steering, layout or "", key or "")
    return hashlib.sha256(json.dumps(cv.ops).encode("utf-8")).hexdigest()


def drawing_hashes() -> dict[str, str]:
    """``drawing_hash`` of every shipped picture, by file name."""
    out = {picture_path(st, lay, k).name: drawing_hash(st, lay, k) for st, lay in variants() for k in keys_of(lay)}
    out["axes.png"] = drawing_hash()
    for pid in GROUND_IDS:
        out[ground_picture_path(pid).name] = hashlib.sha256(json.dumps(_draw_ground(pid).ops).encode("utf-8")).hexdigest()
    return out


def difference(a: Any, b: Any) -> float:
    """Mean absolute difference (0..255) of two pictures in RGB: the reproducibility check allows a little for
    another Pillow or FreeType version."""
    A = np.asarray(a.convert("RGB"), float)
    B = np.asarray(b.convert("RGB"), float)
    if A.shape != B.shape:
        return math.inf
    return float(np.mean(np.abs(A - B)))


__all__ = ["GROUND_IDS", "ground_picture_path", "render_ground", "render", "render_axes", "render_all", "drawing_hash", "drawing_hashes", "DRAWING_FILE", "picture_path", "axes_path", "variants", "keys_of", "variant_id",
           "corner_points", "IMG_DIR", "SIZE", "difference"]
