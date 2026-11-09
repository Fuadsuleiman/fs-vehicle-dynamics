"""Write the topology example YAMLs in data/examples/ (one per corner topology, plus the axle examples).

Each example is a published or theory-reference geometry where one exists (Knapczyk five-rod, Dixon's 2-D strut and
rigid-arm cases, Dixon's rigid axles, Blundell's §4.10 corner as a multilink), and a stated reconstruction otherwise
(Blundell & Harty §2.3.2 MacPherson, whose minus signs were lost in print). The tests load every file; a test fails
when a committed file differs from what this script writes.

    python scripts/make_topology_examples.py [--check]
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data" / "examples"
CONV_MM = {"frame": "ISO8855", "units": "mm", "origin": "ground plane, mid-track, axle line"}


def _r(v, n: int = 6) -> list[float]:
    return [round(float(x), n) + 0.0 for x in v]


def _corner_doc(name: str, source: str, axle: str, cid: str, topology: dict, points: dict, R_L: float,
                conv: dict | None = None, note: str = "", vehicle: dict | None = None, **extra) -> dict:
    blk = {"id": cid, "side": "left", "topology": topology, "points": {k: _r(v) for k, v in points.items()},
           "wheel": {"loaded_radius": R_L}}
    blk.update(extra)
    if note:
        blk["provenance"] = {"note": note}
    doc = {"schema": "suspkin.hardpoints/1", "name": name, "source": source, "axle": axle,
           "conventions": conv or CONV_MM, "corners": [blk]}
    if vehicle:
        doc["vehicle"] = vehicle
    return doc


def knapczyk() -> dict:
    sys.path.insert(0, str(ROOT / "src"))
    from suspkin.compliance.knapczyk import geometry
    d = yaml.safe_load((ROOT / "tests" / "reference" / "knapczyk_2006.yaml").read_text())
    g = geometry(d)
    pts = {}
    for i in range(4):
        pts[f"L{i + 1}I"], pts[f"L{i + 1}O"] = g["A"][i] * 1e3, g["B"][i] * 1e3
    pts["TRI"], pts["TRO"] = g["A"][4] * 1e3, g["B"][4] * 1e3
    pts["WC"] = g["B6"] * 1e3
    pts["SP"] = pts["WC"] - g["R"] @ np.array([0.0, 50.0, 0.0])
    return _corner_doc("Knapczyk & Maniowski (2006) five-rod rear-left suspension",
                       "Knapczyk & Maniowski 2006, Mech. Mach. Theory 41, Table 1 + App. A1 (as rebuilt by "
                       "suspkin.compliance.knapczyk.geometry); rod 5 taken as the toe link TRO-TRI", "rear", "RL",
                       {"suspension": "multilink", "layout": "five_link", "steering": {"type": "fixed_toe_link"},
                        "damper": "none"}, pts, 300.0,
                       conv={"frame": "ISO8855", "units": "mm", "origin": "the paper's car frame (ground not given)"},
                       note="SP = B6 - 50 mm along the knuckle y axis (the knuckle origin); loaded radius 300 mm "
                            "assumed (not published)")


def blundell_macpherson() -> dict:
    """Blundell & Harty §2.3.2 Fig 2.14 (p.41). The OCR lost minus signs; this reconstruction takes x forward, y left,
    z up from the wheel centre, lower-arm pivots A (+125) / B (-115) at z = -80, the lower ball joint C at z = -90,
    the top mount D 15 mm behind C's line, the strut point G and the steering arm E above the hub, the rack end F
    near the centreline, H the contact point, and I at y = 650 (s13 errata: the book prints 65). Shifted up 270 mm
    so the ground (H) is at z = 0. A geometry example only: the book gives no numerical results for it."""
    raw = {"LF": [125, 350, -80], "LR": [-115, 350, -80], "LBJ": [5, 625, -90], "ST": [-15, 530, 545],
           "TRO": [155, 537, 250], "TRI": [25, 45, 270], "SL": [3, 545, 125], "CP": [0, 670, -270],
           "SP": [0, 650, 0], "WC": [0, 670, 0]}
    pts = {k: np.array(v, float) + np.array([0, 0, 270.0]) for k, v in raw.items()}
    return _corner_doc("Blundell & Harty §2.3.2 MacPherson strut (reconstructed signs)",
                       "Blundell & Harty (2004) §2.3.2, Fig 2.14, p.41; signs reconstructed (see provenance); "
                       "I.y = 650 per s13 errata", "front", "FL",
                       {"suspension": "macpherson", "steering": {"type": "rack", "axis": [0, 1, 0]}, "damper": "strut"},
                       pts, 270.0, note="A=LF, B=LR, C=LBJ, D=ST, E=TRO, F=TRI, G=SL, H=CP, I=SP, wheel centre on "
                                        "the I-J axis at y = 670 (the contact point H's plane); z shifted +270 mm",
                       vehicle={"wheelbase_mm": {"value": 2500.0, "unit": "mm", "source": "assumed for the example"},
                                "cg_height_mm": {"value": 500.0, "unit": "mm", "source": "assumed for the example"}})


def dixon_strut() -> dict:
    """Dixon Table 12.15.3 2-D strut (TC-DIX-10) as a planar 3-D MacPherson: lower-arm axis along x, a toe link
    parallel to the lower arm 60 mm ahead keeps the motion planar."""
    D, B = np.array([0.482, 0.710]), np.array([0.606, 0.196])
    L, th0 = 0.280, math.radians(-1.0)
    A = B - L * np.array([math.cos(th0), math.sin(th0)])
    u0 = np.array([-math.sin(math.radians(16.0)), math.cos(math.radians(16.0))])
    SL = D - 0.3 * u0

    def p3(x, yz):
        return np.array([x, yz[0], yz[1]]) * 1e3
    pts = {"LF": p3(0.1, A), "LR": p3(-0.1, A), "LBJ": p3(0.0, B), "ST": p3(0.0, D), "SL": p3(0.0, SL),
           "TRO": p3(0.06, B), "TRI": p3(0.06, A), "WC": [0.0, 700.0, 300.0], "SP": [0.0, 600.0, 300.0],
           "CP": [0.0, 700.0, 0.0]}
    return _corner_doc("Dixon §12.15 2-D strut as a planar MacPherson (TC-DIX-10)",
                       "Dixon (2009) §12.15, Table 12.15.3 inputs (theory testcases part1 TC-DIX-10)", "front", "FL",
                       {"suspension": "macpherson", "steering": {"type": "fixed_toe_link"}, "damper": "strut"},
                       pts, 300.0, note="slider 16° from vertical through the trunnion D; SL 300 mm down the axis")


def blundell_as_multilink() -> dict:
    """Blundell §4.10 double wishbone written as a multilink (two A-arms + toe link, strut on the upper arm)."""
    hf = yaml.safe_load((ROOT / "data" / "reference" / "blundell_4_10_front_left.yaml").read_text())
    c = hf["corners"][0]
    P = c["points"]
    m = {"A1F": P["LF"], "A1R": P["LR"], "A1O": P["LBJ"], "A2F": P["UF"], "A2R": P["UR"], "A2O": P["UBJ"],
         "TRO": P["TRO"], "TRI": P["TRI"], "WC": P["WC"], "SP": P["SP"], "RD": P["RD"], "DC": P["DC"]}
    if "CP" in P:
        m["CP"] = P["CP"]
    doc = _corner_doc("Blundell §4.10 double wishbone as a multilink (2 A-arms + toe link)", hf.get("source", ""),
                      "front", "FL", {"suspension": "multilink", "layout": "custom", "links": [], "arms": ["A1", "A2"],
                                      "steering": {"type": "fixed_toe_link"}, "damper": {"attach": "A2"}},
                      m, float(c["wheel"]["loaded_radius"]), conv=hf["conventions"],
                      note="same points as data/reference/blundell_4_10_front_left.yaml; LBJ = A1O, UBJ = A2O")
    return doc


def trailing() -> dict:
    """Dixon §11.4 trailing arm (TC-DIX-06): pitch arm 450 mm, static camber -0.05 rad, static toe-out 0.02 rad."""
    g0, d0 = -0.05, -0.02            # Dixon: camber (top out +), steer (toe-out +) of the left wheel
    a_in = np.array([math.cos(g0) * math.sin(d0), -math.cos(g0) * math.cos(d0), math.sin(g0)])
    WC = np.array([0.0, 700.0, 300.0])
    return _corner_doc("Dixon §11.4 trailing arm (TC-DIX-06 closed form)", "Dixon (2009) §11.4 worked example",
                       "rear", "RL", {"suspension": "trailing_arm", "variant": "trailing", "damper": {"attach": "arm"}},
                       {"P1": WC + [450.0, -300.0, 0.0], "P2": WC + [450.0, 0.0, 0.0], "WC": WC,
                        "SP": WC + 100.0 * a_in, "RD": WC + [-40.0, -60.0, -20.0], "DC": WC + [-60.0, -90.0, 300.0]},
                       300.0, note="axis lateral at wheel-centre height 450 mm ahead; Dixon's static camber -0.05 rad "
                                   "(top in) and static steer -0.02 rad (toe-in 1.15 deg) are in the spin axis")


def semi_trailing() -> dict:
    """Dixon Table 11.13.1 semi-trailing arm (θ = 72°, φ = 0, steer 2°, camber 2°): pivot axis through (0.45, 0, 0)
    from the wheel centre, direction (−cos φ cos θ, −cos φ sin θ, sin φ) (TC-DIX-07 reconstruction)."""
    th, ph = math.radians(72.0), 0.0
    u = np.array([-math.cos(ph) * math.cos(th), -math.cos(ph) * math.sin(th), math.sin(ph)])
    g0, d0 = math.radians(2.0), math.radians(2.0)
    a_in = np.array([math.cos(g0) * math.sin(d0), -math.cos(g0) * math.cos(d0), math.sin(g0)])
    WC = np.array([0.0, 700.0, 300.0])
    A = WC + np.array([450.0, 0.0, 0.0])
    return _corner_doc("Dixon Table 11.13.1 semi-trailing arm (TC-DIX-07, theta 72 deg)",
                       "Dixon (2009) §11.12-11.13 rigid arm, reconstructed pivot (theory testcases TC-DIX-07)", "rear",
                       "RL", {"suspension": "semi_trailing_arm", "variant": "semi_trailing", "damper": "none"},
                       {"P1": A, "P2": A + 300.0 * u, "WC": WC, "SP": WC + 100.0 * a_in}, 300.0,
                       note="pivot axis yaw 72 deg from x (18 deg sweep), level; static steer 2 deg, camber 2 deg")


def dw_variants() -> dict[str, dict]:
    """Direct-acting and pullrod double wishbones from the s06 illustrative corner's arms and upright."""
    base = yaml.safe_load((ROOT / "data" / "reference" / "illustrative_pushrod_corner.yaml").read_text())
    c = base["corners"][0]
    P = {k: v for k, v in c["points"].items()}
    arms = {k: P[k] for k in ("LF", "LR", "UF", "UR", "LBJ", "UBJ", "TRO", "TRI", "WC", "CP", "SP")}
    direct = dict(arms, RD=[-10.0, 470.0, 135.0], DC=[-20.0, 300.0, 520.0])
    pull = dict(arms, PO=[-12.0, 520.0, 305.0], PI=[-5.0, 214.0, 148.0], RA1=[-30.0, 250.0, 100.0],
                RA2=[30.0, 250.0, 100.0], RD=[0.0, 250.0, 35.0], DC=[0.0, 40.0, 35.0])
    out = {}
    for tag, pts, top, title in (
            ("double_wishbone_direct_acting", direct,
             {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]}, "rod": "none",
              "damper": {"attach": "lower_wishbone"}}, "direct-acting damper on the lower wishbone"),
            ("double_wishbone_pullrod", pull,
             {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]},
              "rod": {"type": "pullrod", "attach": "upper_wishbone"}, "damper": {"attach": "rocker"}},
             "pullrod from the upper wishbone to a low rocker")):
        out[tag] = _corner_doc(f"Double wishbone, {title} (example)", "s06 illustrative corner arms; rod/damper "
                               "points chosen for the example", "front", "FL", top, pts, 230.0)
    return out


def files() -> dict[str, dict]:
    out = {"macpherson_blundell_2_3_2.yaml": blundell_macpherson(), "macpherson_dixon_strut_2d.yaml": dixon_strut(),
           "multilink_knapczyk_five_rod.yaml": knapczyk(), "multilink_blundell_4_10_two_arms.yaml": blundell_as_multilink(),
           "trailing_arm_dixon.yaml": trailing(), "semi_trailing_arm_dixon.yaml": semi_trailing()}
    out.update({f"{k}.yaml": v for k, v in dw_variants().items()})
    from_tpl = four_link()
    out["multilink_four_link.yaml"] = from_tpl
    return out


def four_link() -> dict:
    """A generic four-link: lower A-arm, two upper links, toe link (made-up geometry for the example)."""
    pts = {"A1F": [200, 300, 130], "A1R": [-200, 320, 120], "A1O": [0, 640, 120], "L1I": [150, 330, 330],
           "L1O": [-40, 650, 340], "L2I": [-180, 340, 320], "L2O": [40, 645, 335], "TRO": [-130, 630, 180],
           "TRI": [-160, 300, 175], "WC": [0, 700, 270], "SP": [0, 650, 270], "RD": [-30, 540, 140], "DC": [-40, 420, 520]}
    return _corner_doc("Four-link: lower A-arm, two upper links, toe link (example)", "made-up example geometry",
                       "rear", "RL", {"suspension": "multilink", "layout": "four_link",
                                      "steering": {"type": "fixed_toe_link"}, "damper": {"attach": "A1"}},
                       pts, 270.0)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true", help="exit 1 if a committed file differs")
    a = ap.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    bad = []
    for name, doc in files().items():
        text = f"# Example ({name}): generated by scripts/make_topology_examples.py; do not edit by hand\n" + \
               yaml.safe_dump(doc, sort_keys=False, width=120)
        p = OUT / name
        if a.check:
            if not p.is_file() or p.read_text() != text:
                bad.append(name)
        else:
            p.write_text(text)
    if bad:
        print("out of date:", ", ".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
