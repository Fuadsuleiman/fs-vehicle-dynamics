"""Digitise Knapczyk & Maniowski (2006) Fig. 3 (Mech. Mach. Theory 41, p.1036): measured knuckle pose against bounce.

The figure is a raster image embedded in the PDF (826 x 687 px). Extract it first, outside the repo (the paper is
paywalled and is not committed):

    pdfimages -f 6 -l 6 -png 1-s2.0-S0094114X05001941-main.pdf fig     # -> fig-000.png

then run, from suspkin/:

    python3 -I scripts/validation_knapczyk_digitise.py fig-000.png validation/knapczyk/fig3_digitised.csv

and for the compliance rig (Fig. 7, first image on PDF page 13: ``pdfimages -f 13 -l 13 -png ... f13``):

    python3 -I scripts/validation_knapczyk_digitise.py fig7 f13-000.png validation/knapczyk/fig7_digitised.csv

What it reads, per panel (o_x, o_y, delta, gamma, phi against o_z):
- the measurement markers ("+", the mean of three repetitions): centre of each horizontal bar 9..15 px long that has
  a vertical arm through its middle;
- the dashed +-2 sigma (CI) bounds: the band is mean +- 2 sigma, so it is symmetric about the markers. Per row, the
  distance from the marker curve to the nearest dash pixel (not a marker arm, not red, within MAX_HALF_PX) on each
  side is a half-width sample; a robust quadratic in o_z through all samples gives the half-width at each marker.
  Using both sides matters where the red model line hides one dashed line (gamma, phi);
- the authors' own model curve (red): the centroid of the red pixels per row (kept for reference only).

Axis calibration (pixel -> value) comes from the tick marks read off the image (constants below). Reading
uncertainty: +-1 px, i.e. o_z +-0.7 mm, o_x +-0.17 mm, o_y +-0.15 mm, delta +-0.007 deg, gamma +-0.03 deg,
phi +-0.06 deg; the half-width column (px) shows how many pixels each band spans. Needs Pillow (comes with matplotlib); not a test dependency.
"""
from __future__ import annotations

import csv
import sys

import numpy as np

# panel: (x_left_px, x_right_px, (px0, v0), (px1, v1), y_top_px, y_bottom_px, (row0, z0), (row1, z1))
PANELS = {
    "o_x_mm":      (70, 273, (127.0, 0.0), (244.0, 20.0), 9, 297, (153.5, 0.0), (9.0, 100.0)),
    "o_y_mm":      (341, 546, (409.0, 700.0), (477.0, 710.0), 9, 297, (153.5, 0.0), (9.0, 100.0)),
    "delta_deg":   (70, 273, (136.5, 0.0), (205.0, 0.5), 373, 662, (517.0, 0.0), (372.5, 100.0)),
    "gamma_deg":   (341, 546, (409.0, 0.0), (477.0, 2.0), 373, 662, (517.0, 0.0), (372.5, 100.0)),
    "phi_deg":     (612, 818, (697.0, 0.0), (782.5, 5.0), 373, 662, (517.0, 0.0), (372.5, 100.0)),
}
# label text boxes to ignore (x0, x1, y0, y1), px
MAX_HALF_PX = 30.0   # a dash further than this from the marker curve is not a bound
LABELS = [(105, 190, 250, 290), (465, 540, 250, 290), (175, 240, 580, 615), (495, 540, 585, 615),
          (760, 805, 585, 615)]


def _lin(p0, p1):
    (a0, v0), (a1, v1) = p0, p1
    k = (v1 - v0) / (a1 - a0)
    return lambda a: v0 + k * (np.asarray(a, float) - a0)


def _masks(img):
    a = img.astype(int)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    red = (r > 150) & (g < 120) & (b < 120)
    dark = (r < 130) & (g < 130) & (b < 130) & ~red
    for x0, x1, y0, y1 in LABELS:
        dark[y0:y1, x0:x1] = False
    return dark, red


def _markers(dark, xl, xr, yt, yb):
    out = []
    for y in range(yt + 2, yb + 3):
        row = dark[y, xl + 2:xr - 1]
        x = 0
        while x < row.size:
            if row[x]:
                s = x
                while x < row.size and row[x]:
                    x += 1
                n = x - s
                if 9 <= n <= 15:
                    cx = xl + 2 + s + (n - 1) / 2.0
                    ci = int(round(cx))
                    up = dark[max(y - 5, 0):y - 1, ci - 2:ci + 3].any(axis=1).sum()
                    dn = dark[y + 2:y + 6, ci - 2:ci + 3].any(axis=1).sum()
                    if up + dn >= 4:
                        out.append((cx, float(y)))
            else:
                x += 1
    out.sort(key=lambda t: t[1])
    merged = []
    for cx, y in out:
        if merged and abs(y - merged[-1][1]) <= 2 and abs(cx - merged[-1][0]) <= 3:
            continue
        merged.append((cx, y))
    return merged


def _robust_poly(z, x, deg=4, it=5):
    z, x = np.asarray(z, float), np.asarray(x, float)
    keep = np.ones(z.size, bool)
    for _ in range(it):
        c = np.polyfit(z[keep], x[keep], deg)
        res = x - np.polyval(c, z)
        s = 1.4826 * np.median(np.abs(res[keep])) + 0.5
        keep = np.abs(res) < 3 * s
    return c


def digitise(path: str) -> list[dict]:
    from PIL import Image
    img = np.asarray(Image.open(path).convert("RGB"))
    dark, red = _masks(img)
    rows = []
    for name, (xl, xr, t0, t1, yt, yb, z0, z1) in PANELS.items():
        val, zof = _lin(t0, t1), _lin(z0, z1)
        mk = _markers(dark, xl, xr, yt, yb)
        my, mx = np.array([m[1] for m in mk]), np.array([m[0] for m in mk])
        cm = np.polyfit(my, mx, 4)
        # dash candidates: dark pixels away from marker arms
        arm = np.zeros_like(dark)
        for cx, y in mk:
            ci, yi = int(round(cx)), int(y)
            arm[yi - 1:yi + 2, ci - 8:ci + 9] = True
            arm[yi - 8:yi + 9, ci - 2:ci + 3] = True
        hw = []                                       # (row, half-width px) samples from both dashed lines
        for y in range(yt + 3, yb - 2):
            xs = np.where(dark[y, xl + 3:xr - 2] & ~arm[y, xl + 3:xr - 2])[0] + xl + 3
            c = np.polyval(cm, y)
            d = np.abs(xs - c)
            for side in (xs < c, xs > c):
                ds = d[side & (d > 1.5) & (d <= MAX_HALF_PX)]
                if ds.size:
                    hw.append((y, ds.min()))
        ch = _robust_poly([h[0] for h in hw], [h[1] for h in hw], deg=2)
        for cx, y in mk:
            yi = int(y)
            rx = np.where(red[yi, xl:xr])[0]
            model = float(val(rx.mean() + xl)) if rx.size else float("nan")
            h = float(np.polyval(ch, y))
            lo, hi = float(val(cx - h)), float(val(cx + h))
            rows.append({"quantity": name, "o_z_mm": round(float(zof(y)), 2), "measured_mean": round(float(val(cx)), 4),
                         "bound_lower": round(min(lo, hi), 4), "bound_upper": round(max(lo, hi), 4),
                         "paper_model": round(model, 4), "half_width_px": round(h, 1)})
    return rows


# Fig. 7 (p.1043, the first image on PDF page 13): knuckle displacement against the longitudinal force f_x at both
# wheels. Per panel: (x_left, x_right) px for f_x = -2 .. +2 kN, two (row, value) ticks, (row_top, row_bottom).
FIG7 = {
    "x_mm":     (70.5, 270.0, (148.5, 0.0), (55.0, 1.0), 8, 288),
    "y_mm":     (368.5, 567.5, (142.0, 0.0), (44.5, 1.0), 8, 288),
    "z_mm":     (664.0, 863.0, (148.5, 0.0), (8.0, 5.0), 8, 288),
    "ex_deg":   (70.5, 270.0, (531.0, 0.0), (391.5, 0.5), 392, 670),
    "ey_deg":   (368.5, 567.5, (531.0, 0.0), (461.0, 2.0), 392, 670),
    "ez_deg":   (664.0, 863.0, (531.0, 0.0), (601.0, -0.05), 460, 670),
}


def _ransac_line(P: np.ndarray, tol: float = 1.5) -> np.ndarray:
    """Line row = c0 f + c1 with the most points within ``tol`` px (deterministic pair search), refitted by least
    squares on its inliers."""
    best, n = None, -1
    idx = np.linspace(0, len(P) - 1, min(len(P), 60)).astype(int)
    for i in idx:
        for j in idx:
            if P[j, 0] - P[i, 0] < 1.0:
                continue
            c = np.polyfit(P[[i, j], 0], P[[i, j], 1], 1)
            k = int(np.sum(np.abs(P[:, 1] - np.polyval(c, P[:, 0])) < tol))
            if k > n:
                best, n = c, k
    inl = np.abs(P[:, 1] - np.polyval(best, P[:, 0])) < tol
    return np.polyfit(P[inl, 0], P[inl, 1], 1)


def digitise_fig7(path: str) -> list[dict]:
    """Mean regression line (solid red) and +-2 sigma lines (dashed red) of each Fig. 7 panel: the centres of all red
    pixel runs per column; the line with the most support is the solid one (it is continuous), then the best line
    among the remaining points above it and below it are the dashed bounds (all three refitted on their inliers). Returns per panel the regression value and the band at f_x = -1 kN (the model's load case),
    the slope per kN and the half-width of the band."""
    from PIL import Image
    a = np.asarray(Image.open(path).convert("RGB")).astype(int)
    red = (a[..., 0] > 170) & (a[..., 1] < 120) & (a[..., 2] < 120)
    out = []
    for name, (xl, xr, t0, t1, yt, yb) in FIG7.items():
        val = _lin(t0, t1)
        pts = []                                   # (f_x, row) of every red run centre
        for x in range(int(xl) + 3, int(xr) - 2):
            ys = np.where(red[yt + 2:yb - 1, x])[0] + yt + 2
            if ys.size:
                f = -2.0 + 4.0 * (x - xl) / (xr - xl)
                pts += [(f, float(r.mean())) for r in np.split(ys, np.where(np.diff(ys) > 1)[0] + 1)]
        P = np.array(pts)
        cm = _ransac_line(P)                       # the solid line is the one with the most support
        rest = P[np.abs(P[:, 1] - np.polyval(cm, P[:, 0])) > 3.0]
        above = rest[rest[:, 1] < np.polyval(cm, rest[:, 0])]
        below = rest[rest[:, 1] > np.polyval(cm, rest[:, 0])]
        cu, cl = _ransac_line(above), _ransac_line(below)
        v = lambda c, f: float(val(np.polyval(c, f)))  # noqa: E731
        m1, u1, l1 = v(cm, -1.0), v(cu, -1.0), v(cl, -1.0)
        out.append({"quantity": name, "slope_per_kN": round(v(cm, 1.0) - v(cm, 0.0), 4),
                    "regression_at_minus_1kN": round(m1, 4), "band_lower": round(min(u1, l1), 4),
                    "band_upper": round(max(u1, l1), 4), "half_width": round(abs(u1 - l1) / 2, 4)})
    return out


def main(argv: list[str]) -> int:
    if len(argv) == 4 and argv[1] == "fig7":
        rows = digitise_fig7(argv[2])
        with open(argv[3], "w", newline="", encoding="utf-8") as fh:
            fh.write("# Knapczyk & Maniowski (2006) Fig. 7 (p.1043), digitised by "
                     "scripts/validation_knapczyk_digitise.py fig7: mean regression line and +-2 sigma (CI) lines of "
                     "the measured knuckle displacement against f_x at both wheels (3 repetitions); values read from "
                     "a figure; x, y, z in mm, angles in deg\n")
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"{len(rows)} rows -> {argv[3]}")
        return 0
    if len(argv) != 3:
        print(__doc__)
        return 1
    rows = digitise(argv[1])
    with open(argv[2], "w", newline="", encoding="utf-8") as fh:
        fh.write("# Knapczyk & Maniowski (2006) Mech. Mach. Theory 41:1031-1047, Fig. 3 (p.1036), digitised by "
                 "scripts/validation_knapczyk_digitise.py; measured mean of 3 repetitions and +-2 sigma (CI) bounds; "
                 "paper_model = the authors' own model curve (red); values read from a figure, not published "
                 "numbers; o_z, o_x, o_y in mm (car frame), angles in deg (paper's delta, gamma, phi)\n")
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows -> {argv[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
