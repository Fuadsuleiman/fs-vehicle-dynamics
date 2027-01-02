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
from suspkin.cad.pick.detect import detect, label  # noqa: E402
from suspkin.outputs.wheel import toe_left  # noqa: E402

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
    # the frame confirmed (as in the wizard's step 2): an uncertain front no longer caps the points
    return tr, asm, det, label(det, toe={"front": TOE}, confirmed=True)


def _car(tmp, name, omit=(), layout="creo", naming="named", **options):
    p = tmp / f"{name}.step"
    tr = realistic_car(FRONT, REAR, p, layout=layout, naming=naming, omit=omit, options=options)
    return tr, detect(load_assembly(p, mesh=False))


def _toe(tr, c, P):
    """The toe of a corner's labelled WC and SP as the model reports it (``outputs.wheel.toe_left`` on the vehicle
    frame, a right wheel mirrored to the left template)."""
    R, o = np.asarray(tr["R"]), np.asarray(tr["origin"])
    a = R @ (P["SP"].point - o) - R @ (P["WC"].point - o)
    if c.endswith("R"):
        a = a * np.array([1.0, -1.0, 1.0])
    a = a / np.linalg.norm(a)
    return float(np.degrees(toe_left(a if a[1] >= 0 else -a)))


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
    # the front from the toe links of the other axle (no rack, no tie rods at the front): medium, never high (a rear
    # axle whose toe links are left out looks the same); the free uprights' steer is no evidence
    assert (fr.forward_code, fr.up_code, fr.confidence) == ("+Z", "+Y", "medium"), fr.evidence
    ev = " ".join(fr.evidence)
    assert "toe links" in ev and "taken as the rear" in ev and "steered" not in ev, ev
    unconfirmed = label(det, toe={"front": TOE})
    assert not [k for cc in unconfirmed["corners"].values() for k, p in cc["proposals"].items()
                if p.confidence == "high"]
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
        # the rear-left upright has no toe link holding it: its points are at most medium
        assert p.confidence == ("high" if c == "RR" else "medium") and p.snap.mode == "axis_point", (c, p.evidence)
        assert "0.30 mm off" in " ".join(p.evidence)
        assert np.linalg.norm(p.point - tr["points"][c]["WC"]) < 1e-6
    for w in det.wheels:
        assert abs(w.tyre_radius - 232.0) < 0.01, w.tyre_radius


def test_free_front_uprights_turned_back_about_the_kingpin(real):
    """The front uprights sit turned about their kingpins (no tie rod): detected, and WC and SP are turned back to
    the toe asked for (the CAD position the first alternative); with the CAD position kept they are far off."""
    tr, asm, det, lab = real
    # the demo built every wheel at TOE toe-in, the sign as the model reports it
    for c in CORNERS:
        Pt = {k: type("P", (), {"point": np.asarray(tr["points"][c][k])})() for k in ("WC", "SP")}
        assert abs(_toe(tr, c, Pt) - TOE) < 1e-9, c
    fs = lab["free_steer"]["front"]
    assert abs(fs["steer_deg"] - 2.8) < 0.05 and fs["turned"] and fs["free"] == ["FL", "FR"], fs
    # the CAD toes (sign as the model's): the steer turns both the same way about their kingpins
    t = {c: fs["corners"][c]["cad_toe_deg"] for c in ("FL", "FR")}
    assert abs(0.5 * (t["FL"] - t["FR"])) > 2.7 and fs["default_toe_deg"] == 0.0   # free: their mean is not design intent
    for c in ("FL", "FR"):
        for k in ("WC", "SP"):
            p = lab["corners"][c]["proposals"][k]
            assert p.confidence == "medium" and p.snap.mode == "turn", (c, k)
            assert np.linalg.norm(p.point - tr["points"][c][k]) < 1e-6, (c, k)
            assert "CAD position" in p.alternatives[0].evidence[0]
        assert abs(_toe(tr, c, lab["corners"][c]["proposals"]) - TOE) < 1e-6, c
    # "Keep the CAD position": not turned, still at most medium with the reason
    cad = label(det, toe={"front": None}, confirmed=True)
    for c in ("FL", "FR"):
        for k in ("WC", "SP"):
            p = cad["corners"][c]["proposals"][k]
            assert p.confidence in ("medium", "low") and any("nothing holds this upright" in e for e in p.evidence)
    assert np.linalg.norm(cad["corners"]["FL"]["proposals"]["WC"].point - tr["points"]["FL"]["WC"]) > 1.0


def test_rod_end_off_its_bolt_and_toe_link_off_both_bolts(real):
    """A rod end 0.5 mm off the bolt of its clevis and a toe link 3 mm off both bolts: the joints are on the bolts,
    midway between the lugs (exact), with the CAD offset in the evidence; the balls are alternatives. Within 1 mm of a
    bolted clevis the rod end stays high (the clevis point is the hardpoint by rule); 3 mm off is medium."""
    tr, asm, det, lab = real
    for c, k, off in (("FL", "PO", 0.5), ("RR", "TRO", 3.0), ("RR", "TRI", 3.0)):
        p = lab["corners"][c]["proposals"][k]
        assert p.confidence == ("high" if off <= 1.0 else "medium"), (c, k, p.confidence)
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


@pytest.mark.parametrize("name", ["rod_OLD", "rod_v2", "rocker_link", "rod_B"])
def test_overlapping_rod_designs_that_disagree_are_never_high(tmp_path, name):
    """Three designs of the rear-left pushrod overlap, one of them (named ``name``) 0.8 mm off at PO: the one used
    is chosen by name, which can be the wrong one; PO and PI are then never high, every design is named in the note
    and the others are alternatives (never averaged)."""
    tr, det = _car(tmp_path, name, rod_variants=("RL",), rod_variant_name=name)
    lab = label(det)
    _safe(tr, lab)
    rl = lab["corners"]["RL"]
    note = next(n for n in rl["notes"] if "overlapping designs" in n)
    for nm in ("rod_RL", f"{name}_RL", "spacer_design_rod_RL"):
        assert nm in note, note
    assert "differ by up to 0.80 mm" in note, note
    for k in ("PO", "PI"):
        p = rl["proposals"][k]
        assert p.confidence != "high", (k, p.evidence)
        err = float(np.linalg.norm(p.point - tr["points"]["RL"][k]))
        assert err < 1e-6 or abs(err - 0.8) < 1e-6, err          # one design's point, never an average
        assert any("another design" in a.evidence[0] for a in p.alternatives) or err > 0.0
    for c in ("FL", "FR", "RR"):
        for k in ("PO", "PI"):
            assert lab["corners"][c]["proposals"][k].confidence == "high"


def test_overlapping_rod_designs_that_agree_stay_high(tmp_path):
    """Overlapping designs whose rod ends all agree: the point is the same whichever is used: high."""
    tr, det = _car(tmp_path, "agree", rod_variants=("RL",), rod_variant_name="rod_v2", rod_variant_offset_mm=0.0)
    lab = label(det)
    _safe(tr, lab)
    rl = lab["corners"]["RL"]
    assert any("their rod ends agree" in n for n in rl["notes"]), rl["notes"]
    for k in ("PO", "PI"):
        assert rl["proposals"][k].confidence == "high", rl["proposals"][k].evidence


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
    lab = label(det, confirmed=True)
    _safe(tr, lab)
    n_high = sum(p.confidence == "high" for cc in lab["corners"].values() for p in cc["proposals"].values())
    assert n_high >= 20, n_high


def test_toe_step_moves_the_free_uprights_in_the_wizard(real, tmp_path):
    """The wizard's frame step: the toe of the free front uprights defaults to 0 deg (each turns on its own:
    their mean is not design intent), is set with the route body ``toe`` (the turned WC and SP follow; only the rows that moved lose
    their confirmation), null keeps the CAD position, 'auto' the default; a bad value changes nothing. Confirming
    the frame lifts the cap of an uncertain front."""
    from suspkin.server.step_import import StepImport
    tr, asm, det, lab = real
    si = StepImport()
    row = lambda st, c, k: next(r for r in st["corners"][c]["rows"] if r["key"] == k)  # noqa: E731
    try:
        st = si.load(str(tr["path"]))
        fs = st["free_steer"]["front"]
        assert fs["target_toe_deg"] == fs["default_toe_deg"] and st["toe"] == {}
        assert row(st, "RR", "LF")["confidence"] == "medium"          # the front is uncertain until confirmed
        st = si.set_frame({"loaded_radius": {"front": 230, "rear": 230}, "confirm": True})
        assert row(st, "RR", "LF")["confidence"] == "high"
        si.confirm(all_high=True)
        st = si.confirm(corner="FL", keys=["WC", "LBJ"])
        n_conf = st["summary"]["confirmed"]
        st = si.set_frame({"toe": {"front": TOE}})
        assert np.linalg.norm(np.array(row(st, "FL", "WC")["point"]) - tr["points"]["FL"]["WC"]) < 1e-6
        assert row(st, "FL", "WC")["status"] == "proposed"            # moved: confirmed again
        assert row(st, "FL", "LBJ")["status"] == "confirmed"          # did not move: kept
        assert st["summary"]["confirmed"] == n_conf - 1               # only WC moved
        assert row(st, "FL", "TRO")["status"] == "missing" and row(st, "RL", "TRO")["suggested"]
        with pytest.raises(ValueError):                               # all or nothing
            si.set_frame({"toe": {"rear": 0.5, "front": 45.0}})
        assert si.toe == {"front": TOE}
        st = si.set_frame({"toe": {"front": None}})
        assert np.linalg.norm(np.array(row(st, "FL", "WC")["point"]) - tr["points"]["FL"]["WC"]) > 1.0
        assert row(st, "FL", "WC")["confidence"] != "high"
        st = si.set_frame({"toe": {"front": "auto"}})
        assert st["toe"] == {} and st["free_steer"]["front"]["target_toe_deg"] == fs["default_toe_deg"]
    finally:
        si.worker.stop()


def test_front_rear_from_links_never_high_and_the_swap_is_never_confident(tmp_path):
    """The front's rack left out (its tie rods there) and the rear toe links left out with the rear uprights turned:
    the only axle with links has a mirrored pair of inner balls, a rack's ends or two toe links alike: the front is
    a guess (low) and no point is high at a wrong corner."""
    tr, det = _car(tmp_path, "swap", omit=("FL:steering", "FR:steering", "RL:tie_rod", "RR:tie_rod"),
                   upright_turn_deg={"RL": 2.0, "RR": 2.0})
    assert det.frame.confidence == "low", det.frame.evidence
    assert "a guess" in " ".join(det.frame.evidence)
    _safe(tr, label(det))


def test_rear_toe_links_left_out_the_static_toe_is_kept(tmp_path):
    """Both rear toe links left out, the uprights at their static toe (not steered): nothing is turned, the points
    stay where the CAD has them (exact) but at most medium (nothing holds the uprights)."""
    tr, det = _car(tmp_path, "static", omit=("RL:tie_rod", "RR:tie_rod"), toe_deg=-0.5)
    assert det.frame.confidence == "high"                              # the front by its rack
    lab = label(det)
    _safe(tr, lab)
    fs = lab["free_steer"]["rear"]
    assert not fs["turned"] and fs["target_toe_deg"] is None and abs(fs["default_toe_deg"] + 0.5) < 1e-6
    for c in ("RL", "RR"):
        for k in ("WC", "SP"):
            p = lab["corners"][c]["proposals"][k]
            assert p.confidence == "medium" and np.linalg.norm(p.point - tr["points"][c][k]) < 1e-6, (c, k)
        assert abs(_toe(tr, c, lab["corners"][c]["proposals"]) + 0.5) < 1e-6


@pytest.mark.parametrize("turn", [1.0, 3.0])
def test_one_free_upright_turned_to_its_partner(tmp_path, turn):
    """The rear-left toe link left out (its clevises there) and the upright turned about its kingpin: turned back to
    the rear-right's toe (medium), the suggested TRO turned with it (its clevis as the CAD has it, then turned)."""
    tr, det = _car(tmp_path, f"one{turn}", omit=("RL:tie_rod:link",), upright_turn_deg={"RL": turn})
    lab = label(det)
    _safe(tr, lab)
    fs = lab["free_steer"]["rear"]
    assert fs["free"] == ["RL"] and fs["turned"], fs
    rl = lab["corners"]["RL"]
    for k in ("WC", "SP"):
        p = rl["proposals"][k]
        assert p.confidence == "medium" and np.linalg.norm(p.point - tr["points"]["RL"][k]) < 1e-6, k
    tro = rl["suggested"]["TRO"]
    assert tro.confidence == "medium" and np.linalg.norm(tro.point - tr["points"]["RL"]["TRO"]) < 1e-6
    assert any("turned" in e and "free upright" in e for e in tro.evidence), tro.evidence


def test_a_turned_point_in_a_revised_file_is_changed_not_reapplied(real, tmp_path):
    """A pick turned about the kingpin (recipe ``turn``) in a revised file whose upright moved: the stored angle
    would give another toe, so the point is reported changed, never re-applied."""
    from suspkin.cad.pick.relocate import _relocate_recipe
    from suspkin.cad.pick.assembly import SIG_TOL
    tr, asm, det, lab = real
    rec = lab["corners"]["FL"]["proposals"]["WC"].snap.recipe
    assert rec["combine"] == "turn"
    assert _relocate_recipe(asm, rec, SIG_TOL)["status"] == "found"
    p = tmp_path / "moved.step"
    realistic_car(FRONT, REAR, p, layout="creo", naming="named", omit=OMIT, options=HABITS,
                  move={"FL:upright": [0.0, 0.0, 2.0], "FL:wheel": [0.0, 0.0, 2.0]})
    out = _relocate_recipe(load_assembly(p, mesh=False), rec, SIG_TOL)
    assert out["status"] == "changed" and "turn" in out["message"], out
