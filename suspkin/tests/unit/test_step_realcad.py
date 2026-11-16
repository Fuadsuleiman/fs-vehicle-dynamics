"""The STEP import on synthetic cars built with the habits of a team's real CAD (``suspkin.cad.demo.realistic_car``
options): cambered and toed wheels, a tyre drawn as a cylinder with unequal shoulder tori, the tyre and rim mated
0.3 mm off the upright's axis, every member its own sub-assembly, spherical bearings at the wishbones' inboard ends,
a rod end 0.5 mm off the bolt of its clevis, a toe link 3 mm off both its bolts, one side's toe link and the front
tie rods and rack left out, front uprights turned about their kingpins (nothing holds them), overlapping alternative
designs of a pushrod (one marked _OLD), a concept sketch and a datum-only part.

Every case is exact or honest: never a high-confidence point more than 0.1 mm from the truth; a point the CAD does
not hold is missing or suggested at medium (from a clevis) or low (mirrored). Never a team's CAD. Skipped cleanly
without OCP."""
import os

import numpy as np
import pytest

from conftest import ROOT

pytest.importorskip("OCP")

from suspkin.cad.demo import realistic_car  # noqa: E402
from suspkin.cad.pick import load_assembly  # noqa: E402
from suspkin.cad.pick.detect import _toe_in_deg, detect, label  # noqa: E402

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
CORNERS = ("FL", "FR", "RL", "RR")
TOE = 0.3
HABITS = dict(camber_deg=-1.8, toe_deg=TOE, wheel_offset_mm=0.3, tyre="real", inboard="bearing",
              rod_end_offset_mm=0.5, toe_link_offset_mm=3.0, upright_turn_deg={"FL": 3.5, "FR": 2.1},
              rod_variants=("RL",), concept=True, datum_part=True)
OMIT = ("FL:tie_rod", "FR:tie_rod", "FL:steering", "FR:steering", "RL:tie_rod:link")


@pytest.fixture(scope="module")
def real(tmp_path_factory):
    p = tmp_path_factory.mktemp("realcad") / "real_habits.step"
    tr = realistic_car(FRONT, REAR, p, layout="creo", naming="named", omit=OMIT, options=HABITS)
    asm = load_assembly(p, mesh=False)
    det = detect(asm)
    return tr, asm, det, label(det, toe={"front": TOE})


def _safe(tr, lab, tol=0.1):
    """Never confidently wrong: every high proposal within ``tol`` of the truth, suggestions never high."""
    bad = []
    for c, cc in lab["corners"].items():
        for k, p in cc["proposals"].items():
            err = float(np.linalg.norm(p.point - tr["points"][c][k]))
            if p.confidence == "high" and err > tol:
                bad.append((c, k, round(err, 3)))
        for k, p in cc.get("suggested", {}).items():
            if p.confidence == "high":
                bad.append((c, k, "suggested at high"))
    assert not bad, bad


def test_real_habits_frame_and_every_point_exact_or_honest(real):
    tr, asm, det, lab = real
    fr = det.frame
    assert (fr.forward_code, fr.up_code) == ("+Z", "+Y") and fr.confidence != "low", fr.evidence
    # the front axle from the toe links on the other axle and the steered free uprights (no rack in the CAD)
    assert any("toe links" in e and "steered" in e for e in fr.evidence), fr.evidence
    _safe(tr, lab)
    found = 0
    for c in CORNERS:
        cc = lab["corners"][c]
        for k, p in cc["proposals"].items():
            found += 1
            assert p.snap.status == "exact", (c, k, p.snap.status)
            err = float(np.linalg.norm(p.point - tr["points"][c][k]))
            assert err < 1e-3, (c, k, err, p.evidence)
    # the front tie rods and rack are not in the CAD (both sides): missing, never invented
    for c in ("FL", "FR"):
        cc = lab["corners"][c]
        assert {"TRO", "TRI"} <= set(cc["missing"]) and not ({"TRO", "TRI"} & set(cc.get("suggested", {}))), c
        assert cc["topology"]["steering"]["type"] == "rack"
    assert found == 64 - 4 - 2                      # the front tie rods (4) and the rear-left toe link (2)


def test_cambered_toed_tyre_off_the_upright_axis(real):
    """No wheel pair is coaxial; the tyre (a cylinder with unequal shoulder tori) and the rim are mated 0.3 mm off
    the upright's axis: WC is the tyre's mid-plane on the hub bearing bore's axis, exact, high (tyre and rim agree);
    the tyre radius is the tyre's outside, not a torus R + r."""
    tr, asm, det, lab = real
    for c in ("RL", "RR"):
        p = lab["corners"][c]["proposals"]["WC"]
        assert p.confidence == "high" and p.snap.mode == "axis_point", (c, p.evidence)
        assert "0.30 mm off" in " ".join(p.evidence)
        assert np.linalg.norm(p.point - tr["points"][c]["WC"]) < 1e-6
    for w in det.wheels:
        assert abs(w.tyre_radius - 232.0) < 0.01, w.tyre_radius


def test_free_front_uprights_turned_back_about_the_kingpin(real):
    """The front uprights sit turned about their kingpins (no tie rod): detected, and WC and SP are turned back to
    the toe asked for (the CAD position the first alternative); with the CAD position kept they are far off."""
    tr, asm, det, lab = real
    fs = lab["free_steer"]["front"]
    assert abs(fs["steer_deg"] - 2.8) < 0.05, fs
    for c in ("FL", "FR"):
        for k in ("WC", "SP"):
            p = lab["corners"][c]["proposals"][k]
            assert p.confidence == "medium" and p.snap.mode == "turn", (c, k)
            assert np.linalg.norm(p.point - tr["points"][c][k]) < 1e-6, (c, k)
            assert "CAD position" in p.alternatives[0].evidence[0]
        P = lab["corners"][c]["proposals"]
        d = P["WC"].point - P["SP"].point
        out = np.array([1.0, 0, 0]) if c == "FL" else np.array([-1.0, 0, 0])
        assert abs(_toe_in_deg(d / np.linalg.norm(d), out, np.array([0, 0, 1.0]), np.array([0, 1.0, 0])) - TOE) < 1e-6
    cad = label(det, toe={"front": None})
    assert np.linalg.norm(cad["corners"]["FL"]["proposals"]["WC"].point - tr["points"]["FL"]["WC"]) > 1.0


def test_rod_end_off_its_bolt_and_toe_link_off_both_bolts(real):
    """A rod end 0.5 mm off the bolt of its clevis and a toe link 3 mm off both bolts: the joints are on the bolts,
    midway between the lugs (exact), medium with the CAD offset in the evidence; the balls are alternatives."""
    tr, asm, det, lab = real
    for c, k, off in (("FL", "PO", 0.5), ("RR", "TRO", 3.0), ("RR", "TRI", 3.0)):
        p = lab["corners"][c]["proposals"][k]
        assert p.confidence == "medium", (c, k, p.confidence)
        assert np.linalg.norm(p.point - tr["points"][c][k]) < 1e-6, (c, k)
        assert f"{off:.2f} mm off" in p.evidence[0] and "midway between its two lugs" in p.evidence[0], p.evidence
        assert any("CAD ball" in a.evidence[0] for a in p.alternatives)


def test_wishbone_inboard_spherical_bearings_are_exact_and_high(real):
    tr, asm, det, lab = real
    for c in CORNERS:
        for k in ("LF", "LR", "UF", "UR"):
            p = lab["corners"][c]["proposals"][k]
            assert p.confidence == "high" and p.snap.mode == "sphere_centre", (c, k, p.evidence)
            assert "sub-assembly" in " ".join(lab["corners"][c]["proposals"]["LBJ"].evidence)


def test_one_side_toe_link_missing_is_suggested_from_its_clevises(real):
    """The rear-left toe link is left out (the rear-right one is there): its points are suggested from the
    rear-left clevises found at the mirror image of the right side's (medium), and stay listed as missing."""
    tr, asm, det, lab = real
    rl = lab["corners"]["RL"]
    assert {"TRO", "TRI"} <= set(rl["missing"])
    for k in ("TRO", "TRI"):
        p = rl["suggested"][k]
        assert p.confidence == "medium" and "NOT IN THE CAD" in p.evidence[0], p.evidence
        assert np.linalg.norm(p.point - tr["points"]["RL"][k]) < 1e-6
    assert rl["topology"]["steering"]["type"] == "fixed_toe_link"


def test_overlapping_rod_designs_the_current_one_is_used(real):
    """Three designs of the rear-left pushrod overlap (one marked _OLD 0.8 mm off): the current one is used, never
    an average; the others are alternatives and the clutter is in the notes."""
    tr, asm, det, lab = real
    rl = lab["corners"]["RL"]
    note = next(n for n in rl["notes"] if "overlapping designs" in n)
    assert "'rod_RL' is used" in note and "rod_OLD_RL" in note, note
    po = rl["proposals"]["PO"]
    assert np.linalg.norm(po.point - tr["points"]["RL"]["PO"]) < 1e-6
    alts = [a.evidence[0] for a in po.alternatives]
    assert any("another design" in a and "rod_OLD_RL" in a for a in alts), alts
    for k in ("PI", "PO"):
        assert np.linalg.norm(rl["proposals"][k].point - tr["points"]["RL"][k]) < 1e-6


def test_concept_and_datum_only_parts(real):
    """A concept sketch is left out of the recognition (named in the notes); a datum-only part is reported with the
    advice to export its datum points as geometry."""
    tr, asm, det, lab = real
    assert any("concept" in n and "ROCKER_CONCEPT" in n for n in lab["notes"])
    assert any("suspension_points" in p for p in asm.empty_instances)
    assert any("datum points" in w and "exported as geometry" in w for w in asm.warnings)
    fl = lab["corners"]["FL"]["proposals"]
    for k in ("RA1", "RA2"):
        assert np.linalg.norm(fl[k].point - tr["points"]["FL"][k]) < 1e-6


def test_flat_assembly_with_the_mate_errors_is_never_confidently_wrong(tmp_path):
    """The same mate errors in a flat, unnamed file (no sub-assemblies to group the parts): whatever is proposed
    high is exact; the rest is lower, missing or suggested."""
    p = tmp_path / "flat.step"
    tr = realistic_car(FRONT, REAR, p, layout="solidworks", naming="unnamed", omit=("RL:tie_rod",),
                       options=dict(camber_deg=-1.6, toe_deg=-0.2, wheel_offset_mm=0.3, tyre="real",
                                    inboard="bearing", rod_end_offset_mm=0.5, toe_link_offset_mm=3.0))
    det = detect(load_assembly(p, mesh=False))
    assert det.frame is not None and (det.frame.forward_code, det.frame.up_code) == ("-Z", "+Y")
    lab = label(det)
    _safe(tr, lab)
    n_high = sum(p.confidence == "high" for cc in lab["corners"].values() for p in cc["proposals"].values())
    assert n_high >= 20, n_high


def test_toe_step_moves_the_free_uprights_in_the_wizard(real, tmp_path):
    """The wizard's frame step: the toe of the free front uprights is set (route body ``toe``), the turned WC and
    SP follow it, picked points are kept; null keeps the CAD position."""
    from suspkin.server.step_import import StepImport
    tr, asm, det, lab = real
    si = StepImport()
    try:
        st = si.load(str(tr["path"]))
        assert st["free_steer"]["front"]["target_toe_deg"] == 0.0
        row = lambda st, c, k: next(r for r in st["corners"][c]["rows"] if r["key"] == k)  # noqa: E731
        st = si.set_frame({"toe": {"front": TOE}})
        assert np.linalg.norm(np.array(row(st, "FL", "WC")["point"]) - tr["points"]["FL"]["WC"]) < 1e-6
        assert row(st, "FL", "TRO")["status"] == "missing" and row(st, "RL", "TRO")["suggested"]
        st = si.set_frame({"toe": {"front": None}})
        assert np.linalg.norm(np.array(row(st, "FL", "WC")["point"]) - tr["points"]["FL"]["WC"]) > 1.0
        with pytest.raises(ValueError):
            si.set_frame({"toe": {"front": 45.0}})
    finally:
        si.worker.stop()
