"""A user's long session in the Import STEP wizard keeps what the detection found (``tests/unit/step_fuzz.py``: random
sequences of the wizard's routes with the session invariants checked after every step), and a pick on a face snaps
to the joint feature of the part (a ball's sphere centre, a clevis on its bolt midway between the lugs, a bush, a
bearing), or stays a point on the surface at low confidence, said so in step 4. Synthetic cars only
(``suspkin.cad.demo``), built with a team's CAD habits; never a team's CAD."""
import os

import numpy as np
import pytest

from conftest import ROOT

pytest.importorskip("OCP")

from suspkin.cad.demo import realistic_car  # noqa: E402
from step_fuzz import StepFuzz, face_hits, shortest, summarise  # noqa: E402

GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
FRONT, REAR = os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml")
LR = {"front": 230.0, "rear": 230.0}
#: a team's habits (``test_step_realcad``): the front tie rods and rack and one rear toe link not in the CAD
HABITS = dict(camber_deg=-1.8, toe_deg=0.3, wheel_offset_mm=0.3, tyre="real", inboard="bearing",
              rod_end_offset_mm=0.5, toe_link_offset_mm=3.0, upright_turn_deg={"FL": 3.5, "FR": 2.1})
OMIT = ("FL:tie_rod", "FR:tie_rod", "FL:steering", "FR:steering", "RL:tie_rod:link")


def _app(tmp_path_factory, name):
    """A server of its own (one import each): a car loaded by one fixture is never replaced by another's."""
    from suspkin.server.http import App
    tmp = tmp_path_factory.mktemp(name)
    os.environ.setdefault("SUSPKIN_CACHE", str(tmp / "cache"))
    os.environ.setdefault("SUSPKIN_RECENT", str(tmp / "recent.json"))
    return App("test"), tmp


@pytest.fixture(autouse=True)
def _sync_live(monkeypatch):
    monkeypatch.setenv("SUSPKIN_STEP_LIVE_SYNC", "1")


def _row(st, c, k):
    return next(r for r in st["corners"][c]["rows"] if r["key"] == k)


# ================================================================================================= the session fuzzer

@pytest.fixture(scope="module")
def habits_car(tmp_path_factory):
    a, tmp = _app(tmp_path_factory, "habits")
    tr = realistic_car(FRONT, REAR, tmp / "habits.step", layout="creo", naming="named", origin=(5.0, -20.0, 320.0),
                       omit=OMIT, options=HABITS)
    a.step.load(str(tr["path"]))
    yield a, tmp, tr
    a.step.worker.stop()


def test_random_sessions_keep_what_the_detection_found(habits_car):
    """Sixty random sessions of 15 to 30 wizard actions (express, the frame confirmed, swapped, flipped and set
    again, loaded radius, toe, confirm and undo, picks on the corner's faces, typed and mirrored points, skip and put
    back, fill, topology, picks saved and loaded): after every step a fresh high row is where it was (or the user
    changed it), no two rows share a joint, no 'by elimination' on a corner with both wishbones, the counts agree."""
    a, tmp, tr = habits_car
    fz = StepFuzz(a, LR, tmp, w_scale=0)
    assert fz.base["n_high"] >= 30
    import random
    try:
        res = [fz.run(seed, random.Random(seed).randint(15, 30)) for seed in range(60)]
    finally:
        fz.close()
    s = summarise(res)
    worst = shortest(res, "")
    assert s["with_violation"] == 0, (s, worst)


def test_random_sessions_with_unit_changes_and_reading_the_file_again(habits_car):
    """The same invariants with the unit changed (cm and back) and the file read again among the actions; the
    import's scale is always its detection's (before the fix 28 of 120 such sessions broke it)."""
    a, tmp, tr = habits_car
    fz = StepFuzz(a, LR, tmp, w_scale=3, w_reload=1)
    import random
    try:
        res = [fz.run(seed, random.Random(seed).randint(10, 16)) for seed in range(100, 108)]
    finally:
        fz.close()
    s = summarise(res)
    assert s["with_violation"] == 0, (s, shortest(res, ""))
    assert any(st["path"] == "/api/step/scale" and st["ok"] for r in res for st in r["steps"])


# ================================================================================================= a pick snaps to the joint

#: part (the member's sub-assembly and the part's name in a 'named' car) -> the hardpoint its click is
PARTS = {
    ("rod_RL", "rod_end_outer"): "PO", ("rod_RL", "rod_end_inner"): "PI",
    ("tie_rod_RR", "rod_end_outer"): "TRO", ("tie_rod_RR", "rod_end_inner"): "TRI",
    ("lower_wishbone_mounts_RL", "bracket_LF"): "LF", ("lower_wishbone_mounts_RL", "bolt_LF"): "LF",
    ("upper_wishbone_mounts_RL", "bracket_UR"): "UR", ("upper_wishbone_mounts_RL", "bolt_UR"): "UR",
    ("upright_RL", "ball_joint_bolt_lower"): "LBJ", ("upright_RL", "ball_joint_bolt_upper"): "UBJ",
    ("tie_rod_mounts_RR", "toe_link_bracket"): "TRI", ("tie_rod_mounts_RR", "toe_link_bolt"): "TRI",
    ("damper_mounts_RL", "bracket"): "DC", ("damper_mounts_RL", "bolt"): "DC",
    ("lower_wishbone_RL", "bearing_front"): "LF", ("lower_wishbone_RL", "housing_front"): "LF",
    ("upper_wishbone_RL", "bearing_rear"): "UR", ("upper_wishbone_RL", "housing_rear"): "UR",
    ("lower_wishbone_RL", "ball_joint_bearing"): "LBJ", ("damper_RL", "eye_bearing_rocker"): "RD",
    ("damper_RL", "eye_bearing_chassis"): "DC",
}


@pytest.fixture(scope="module")
def named_car(tmp_path_factory):
    a, tmp = _app(tmp_path_factory, "named")
    tr = realistic_car(FRONT, REAR, tmp / "named.step", layout="creo", naming="named", origin=(12.5, -30.0, 400.0),
                       options={"inboard": "bearing"})
    a.step.load(str(tr["path"]))
    a.step.express(LR, frame_ok=True)
    yield a, tr, face_hits(a.step.mesh)
    a.step.worker.stop()


def _faces(si, member, part):
    inst = next(i for i in si.info["instances"] if i["path"].split("/")[-2:] == [member, part])
    return inst, list(range(inst["first_face"], inst["first_face"] + inst["n_faces"]))


def test_picks_on_rod_ends_lugs_bolts_and_bearings_snap_to_the_joint_exactly(named_car):
    """Every face of a rod end, a clevis lug, a bolt shank and a spherical bearing: the click snaps to the joint
    (within 0.01 mm of the true hardpoint), labelled as what it is ('snapped: sphere centre', 'bolt axis, clevis
    mid-gap', ...). Where several joint features are near, they are all offered and the truth is one of them."""
    a, tr, hits = named_car
    si = a.step
    worst, labels, n = 0.0, set(), 0
    for (member, part), key in PARTS.items():
        c = member.rsplit("_", 1)[1]
        truth = tr["points"][c][key]
        _, faces = _faces(si, member, part)
        for f in faces:
            if f not in hits:
                continue
            pv = si.snap(f, [float(x) for x in hits[f]])
            joints = [r for r in pv["results"] if r["mode"] == "joint"]
            assert joints, (member, part, f, pv["results"][:2])
            assert not any(r.get("surface") for r in pv["results"]), (member, part, f)
            d = [float(np.linalg.norm(np.asarray(r["point"]) - truth)) for r in joints]
            if pv["choices"] == 1:
                assert pv["snapped"] == joints[0]["label"] and joints[0]["label"].startswith("snapped: ")
                assert d[0] < 0.01, (member, part, f, joints[0]["label"], d[0])
                worst = max(worst, d[0])
            else:
                assert pv["snapped"] is None and min(d) < 0.01, (member, part, f, [r["label"] for r in joints], d)
            labels.add(joints[0]["label"])
            n += 1
    assert n > 60 and worst < 0.01
    assert {"snapped: sphere centre", "snapped: bolt axis, clevis mid-gap"} <= labels, labels


def test_a_joint_pick_is_assigned_exactly_and_kept_in_the_picks_file(named_car, tmp_path):
    """Use on a joint feature: the row is the detection's exact snap, picked by the user, high, with what it snapped
    to; the picks file keeps it."""
    a, tr, hits = named_car
    si = a.step
    _, faces = _faces(si, "rod_RL", "rod_end_outer")
    f = next(x for x in faces if x in hits)
    pv = si.snap(f, [float(x) for x in hits[f]])
    j = next(r for r in pv["results"] if r["mode"] == "joint")
    st = si.assign("RL", "PO", f, "joint", [float(x) for x in hits[f]], feature=j["feature"])
    r = _row(st, "RL", "PO")
    assert (r["status"], r["source"], r["how"], r["confidence"]) == ("confirmed", "picked", "joint", "high")
    assert r["note"] == j["label"] and np.linalg.norm(np.asarray(r["point"]) - tr["points"]["RL"]["PO"]) < 1e-6
    assert not r["auto"]                        # the user's pick, not counted as found automatically
    with pytest.raises(Exception, match="not a joint feature"):
        si.assign("RL", "PO", f, "joint", [float(x) for x in hits[f]], feature="j99999")
    p = str(tmp_path / "joint.picks.yaml")
    si.save_picks(p)
    st = si.load_picks(p)
    r = _row(st, "RL", "PO")
    assert (r["how"], r["confidence"], r["note"]) == ("joint", "high", j["label"])
    si.unconfirm("RL", "PO")
    si.confirm("RL", ["PO"])


def test_a_click_far_from_any_joint_stays_on_the_surface_at_low_confidence(named_car):
    """The middle of a pushrod tube is no joint: the click stays a point on the exact surface, labelled 'on a
    surface, not a joint centre: check it', low confidence, and step 4 lists it (a warning and the state's list)."""
    a, tr, hits = named_car
    si = a.step
    inst, faces = _faces(si, "rod_RL", "tube")
    po, pi = tr["points"]["RL"]["PO"], tr["points"]["RL"]["PI"]
    u = (pi - po) / np.linalg.norm(pi - po)
    n = np.cross(u, [0.0, 0.0, 1.0] if abs(u[2]) < 0.9 else [1.0, 0.0, 0.0])
    hit = 0.5 * (po + pi) + 8.0 * n / np.linalg.norm(n)     # on the tube's outer face (8 mm), at its middle
    for f in faces:                                         # the face the click is on (the outer cylinder)
        pv = si.snap(f, [float(x) for x in hit])
        if pv["surface"] == "cylinder" and pv["results"][0]["point"] is not None and pv["results"][0].get("surface"):
            break
    assert pv["choices"] == 0 and pv["snapped"] == "on a surface, not a joint centre: check it"
    s = pv["results"][0]
    assert s["mode"] == "surface_point" and s["surface"] and s["label"] == "on a surface, not a joint centre: check it"
    assert abs(float(np.linalg.norm(np.asarray(s["point"]) - hit))) < 0.05
    st = si.assign("RL", "PO", f, "surface_point", [float(x) for x in hit])
    r = _row(st, "RL", "PO")
    assert (r["status"], r["how"], r["confidence"]) == ("confirmed", "surface", "low")
    v = type(si).validate(si)
    assert v["surface"] == ["RL PO"]
    assert any("RL PO picked on a surface, not a joint centre" in i["text"] and i["severity"] == "warning"
               for i in v["issues"])
    si.unconfirm("RL", "PO")
    si.confirm("RL", ["PO"])
    assert type(si).validate(si)["surface"] == []


def test_several_joint_features_near_the_click_are_offered_not_guessed(named_car):
    """A rocker pivot bolt carries the pivot's two ends: both are offered, nothing is preferred (``snapped`` None)."""
    a, tr, hits = named_car
    si = a.step
    _, faces = _faces(si, "rocker_mounts_RL", "pivot_bolt")
    seen = False
    for f in faces:
        if f not in hits:
            continue
        pv = si.snap(f, [float(x) for x in hits[f]])
        if pv["choices"] > 1:
            seen = True
            assert pv["snapped"] is None
            pts = [np.asarray(r["point"]) for r in pv["results"] if r["mode"] == "joint"]
            for k in ("RA1", "RA2"):
                assert min(float(np.linalg.norm(p - tr["points"]["RL"][k])) for p in pts) < 0.01, k
    assert seen


# ================================================================================================= the unit of the numbers

def _points(st):
    return {(c, r["key"]): (r["status"], r["point"], r["vehicle"]) for c, cs in st["corners"].items() for r in cs["rows"]}


def test_another_unit_is_recognised_and_mm_again_gives_the_fresh_detection(habits_car):
    """'The numbers are in: cm' (or inches) recognised the car again and crashed in the wheel search (a dataclass
    compared by value: numpy arrays in an ``in`` test), so the import kept the old points under the new unit. Now the
    car is recognised at the new unit (the import's scale is its detection's), and back in mm it is the fresh
    detection again, point for point."""
    a, tmp, tr = habits_car
    si = a.step
    fresh = _points(si.state())
    for sc in (10.0, 25.4):
        st = si.set_scale(sc)
        assert st["scale"] == sc and si.det.scale == sc
    st = si.set_scale(1.0)
    assert si.det.scale == 1.0 and _points(st) == fresh


def test_a_recognition_that_fails_leaves_the_import_as_it_was(habits_car, monkeypatch):
    """A unit change whose recognition fails (here: the worker refuses) changes nothing: the scale, the frame and
    every point stay; before, the new scale was kept with the old points, and every vehicle coordinate was off by
    the unit's factor."""
    from suspkin.server.step_import import StepImportError
    a, tmp, tr = habits_car
    si = a.step
    st0 = si.set_frame({"loaded_radius": LR, "confirm": True})
    si.confirm(all_high=True)
    before = _points(si.state())
    real = si.worker.call

    def refuse(cmd, args=None, *rest, **kw):
        if cmd == "detect":
            raise StepImportError("ValueError: the recognition failed")
        return real(cmd, args, *rest, **kw)
    monkeypatch.setattr(si.worker, "call", refuse)
    with pytest.raises(StepImportError):
        si.set_scale(10.0)
    st = si.state()
    assert st["scale"] == 1.0 and st["frame"]["confirmed"] and _points(st) == before
    assert st0["frame"]["confirmed"]
