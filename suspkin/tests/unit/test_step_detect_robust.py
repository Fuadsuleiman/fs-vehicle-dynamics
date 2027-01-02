"""The STEP import's recognition (``suspkin.cad.pick.detect``) on synthetic cars built the way team CAD differs from
the clean synthetic car (``suspkin.cad.demo.realistic_car(options=...)``): welded wishbones and thick chassis lugs,
bushes welded into the tubes, a filleted tyre, a tyre and rim that are not analytic (the brake disc then the only
round part), a steering wheel in the cockpit, assembly mates that are not exact (per-part placement noise), rear
driveshafts on the spin axis. Each case must give exact points (within the noise) with the right labels, or report
them missing or at low confidence: never a high-confidence point more than 0.1 mm (plus the noise) from the truth.
Never a team's CAD. Skipped cleanly without OCP."""
import os

import numpy as np
import pytest

from conftest import ROOT

pytest.importorskip("OCP")

from suspkin.cad.demo import realistic_car  # noqa: E402
from suspkin.cad.pick import load_assembly  # noqa: E402
from suspkin.cad.pick.detect import detect, label, propose_bodies  # noqa: E402
from suspkin.model.corner import build_corner  # noqa: E402
from suspkin.model.hardpoints import load_hardpoints  # noqa: E402
from suspkin.server.visuals import body_points, chassis_points  # noqa: E402

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
CORNERS = ("FL", "FR", "RL", "RR")


def _car(tmp, name, layout="creo", **options):
    p = tmp / f"{name}.step"
    tr = realistic_car(FRONT, REAR, p, layout=layout, naming="unnamed", options=options)
    asm = load_assembly(p, mesh=False)
    return tr, asm, detect(asm)


def _safe(tr, det, noise=0.0):
    """No proposal is confidently wrong: every high-confidence point within 0.1 mm plus the noise of the truth, and
    every proposed key is a hardpoint of its corner. Returns the labels."""
    lab = label(det)
    tol = 0.1 + 5.0 * noise
    bad = []
    for c, cc in lab["corners"].items():
        for k, p in cc["proposals"].items():
            if k not in tr["points"][c]:
                bad.append((c, k, "not a hardpoint of the corner", p.confidence))
                continue
            err = float(np.linalg.norm(p.point - tr["points"][c][k]))
            if p.confidence == "high" and err > tol:
                bad.append((c, k, round(err, 3)))
    assert not bad, bad
    return lab


def _exact(tr, lab, noise=0.0, skip=()):
    """Every hardpoint of every corner found, at the truth within the noise (exact snaps)."""
    tol = 5.0 * noise + 1e-3
    for c in CORNERS:
        cc = lab["corners"][c]
        assert set(cc["missing"]) == set(skip), (c, cc["missing"])
        assert set(cc["proposals"]) == set(tr["points"][c]) - set(skip), c
        for k, p in cc["proposals"].items():
            assert p.snap.status == "exact", (c, k)
            err = float(np.linalg.norm(p.point - tr["points"][c][k]))
            assert err < tol, (c, k, err)


def test_welded_wishbone_with_thick_lugs(tmp_path):
    """One-piece wishbones (inserts, tubes and the ball joint housing one part) between 5 mm chassis lugs: the pivot
    is the wishbone's bore between the lugs (before: the shortest bore, a lug, 18 mm along the axis)."""
    tr, asm, det = _car(tmp_path, "weld", wishbone="welded", lug_mm=5.0)
    lab = _safe(tr, det)
    _exact(tr, lab)
    for c in ("FL", "RL"):
        for k in ("LF", "LR", "UF", "UR"):
            assert lab["corners"][c]["proposals"][k].confidence == "high", (c, k)


def test_bushes_welded_into_the_tubes(tmp_path):
    """Each bush is part of its tube: no separate bush sleeve; the tube still links its pivot (by the pivot's axis),
    so every wishbone is found (before: every wishbone point missing)."""
    tr, asm, det = _car(tmp_path, "insert", wishbone="insert", lug_mm=5.0)
    _exact(tr, _safe(tr, det))


def test_filleted_tyre_two_shoulder_tori(tmp_path):
    """A tread cylinder with filleted shoulders: the wheel centre is the mid-plane between the two equal tori,
    confirmed by the tread and the rim (before: one shoulder's centre, 65 mm off, high confidence)."""
    tr, asm, det = _car(tmp_path, "fillet", layout="iso8855", tyre="fillet")
    lab = _safe(tr, det)
    _exact(tr, lab)
    for c in CORNERS:
        p = lab["corners"][c]["proposals"]["WC"]
        assert p.confidence == "high" and p.snap.mode == "midpoint" and len(p.faces) == 2, (c, p.evidence)


def test_tyre_and_rim_not_analytic_brake_disc_is_not_the_wheel_centre(tmp_path):
    """No analytic tyre or rim (a supplier's B-spline model): the brake disc is thin, never the wheel's centre plane;
    WC is reported missing, everything else is exact (before: WC on the disc, 55 mm inboard)."""
    tr, asm, det = _car(tmp_path, "norim", layout="iso8855", tyre="none", rim=False)
    assert len(det.wheels) == 4 and (det.frame.forward_code, det.frame.up_code) == ("+X", "+Z")
    lab = _safe(tr, det)
    _exact(tr, lab, skip=("WC",))
    assert "tyre torus or rim barrel" in lab["corners"]["FL"]["missing"]["WC"]


def test_steering_wheel_in_the_cockpit_is_not_a_road_wheel(tmp_path):
    """A steering wheel (a torus of 129 mm) is larger than the road wheels' brake discs (no tyre or rim): the four
    wheels are the ones that form a car (lateral, parallel spin axes, two axles side by side), the steering wheel
    is ignored (before: it replaced a road wheel, 53 confident mislabels)."""
    tr, asm, det = _car(tmp_path, "sw", layout="iso8855", tyre="none", rim=False, steering_wheel=True)
    assert len(det.wheels) == 4 and (det.frame.forward_code, det.frame.up_code) == ("+X", "+Z")
    assert any("steering wheel" in n for n in det.notes)
    lab = _safe(tr, det)
    _exact(tr, lab, skip=("WC",))


def test_steering_wheel_with_tyres(tmp_path):
    tr, asm, det = _car(tmp_path, "sw2", layout="iso8855", steering_wheel=True)
    _exact(tr, _safe(tr, det))


@pytest.mark.parametrize("sigma", [0.005, 0.03])
def test_placement_noise(tmp_path, sigma):
    """Every part placed with a random offset (mates not exact): every point found within the noise (before: 0.005
    mm lost the RL upper wishbone and labelled the leftovers TRO and TRI at high confidence 190 and 237 mm off;
    0.03 mm lost 32 points)."""
    tr, asm, det = _car(tmp_path, f"noise{sigma}", noise_mm=sigma)
    assert len(det.wheels) == 4 and (det.frame.forward_code, det.frame.up_code) == ("+Z", "+Y")
    lab = _safe(tr, det, sigma)
    _exact(tr, lab, sigma)


def test_coaxial_rear_driveshafts(tmp_path):
    """Rear driveshafts and a spool on the common spin axis (zero camber and toe) no longer merge the two rear
    wheels; the hub bearing is the spin point (not the CV joint); the drive line is not on the upright."""
    tr, asm, det = _car(tmp_path, "drive", layout="iso8855", driveshafts=True)
    assert len(det.wheels) == 4 and det.frame is not None
    _exact(tr, _safe(tr, det))
    bodies, fixed, spin = {}, {}, {}
    for ax, f in (("front", FRONT), ("rear", REAR)):
        m = build_corner(next(c for c in load_hardpoints(f).corners.values() if c.side == "left"))
        for c in (("FL", "FR") if ax == "front" else ("RL", "RR")):
            bodies[c], fixed[c] = body_points(m), chassis_points(m)
            spin[c] = (tr["points"][c]["WC"], tr["points"][c]["SP"])
    res = propose_bodies(det.features, det.names, tr["points"], bodies, fixed, spin)
    wrong = {n: (res[i]["body"], tr["bodies"][n]) for i, n in enumerate(det.names)
             if i in res and res[i]["body"] != tr["bodies"][n]}
    assert not wrong, wrong


def test_a_missing_member_never_leaves_confident_guesses(tmp_path):
    """The RL upper wishbone and the FL tie rod left out: what remains is exact, and the roles guessed by
    elimination (or with no mirrored partner) are not high."""
    p = tmp_path / "omit.step"
    tr = realistic_car(FRONT, REAR, p, layout="creo", naming="unnamed", omit=("RL:upper_wishbone", "FL:tie_rod"))
    det = detect(load_assembly(p, mesh=False))
    lab = _safe(tr, det)
    rl = lab["corners"]["RL"]
    assert {"UF", "UR", "UBJ"} <= set(rl["missing"])
    for k in ("TRO", "TRI", "PO", "PI", "RD", "DC", "RA1", "RA2"):
        if k in rl["proposals"]:
            assert rl["proposals"][k].confidence != "high", k
    for k in ("TRO", "TRI"):
        assert lab["corners"]["FR"]["proposals"][k].confidence != "high"


def test_a_small_rake_is_kept_as_a_rotation(tmp_path):
    """A car 0.2 deg off the CAD axes: kept as the exact rotation (before: snapped to the axes below 0.5 deg, up to
    about 13 mm over the car); every point exact in the vehicle frame."""
    from scipy.spatial.transform import Rotation
    from suspkin.model.frames import rotation_from_axes
    R = Rotation.from_euler("y", 0.2, degrees=True).as_matrix() @ rotation_from_axes("+Z", "+Y")
    p = tmp_path / "rake.step"
    tr = realistic_car(FRONT, REAR, p, rotation=R, naming="unnamed")
    det = detect(load_assembly(p, mesh=False))
    assert det.frame.forward_code is None and abs(det.frame.angle_to_codes_deg - 0.2) < 1e-6
    assert np.allclose(det.frame.R, R, atol=1e-9)
    _exact(tr, _safe(tr, det))
