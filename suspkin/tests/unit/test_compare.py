"""Compare designs: hardpoint, result and checker differences of the open car (A, with its edits) against a second
design (B), checked against direct engine runs."""
from pathlib import Path

import numpy as np
import pytest

from suspkin.app.compare import BUMP, QUANTITIES, compare
from suspkin.server.session import Session
from suspkin.sweeps import sweep

DATA = Path(__file__).resolve().parents[2] / "data"


def _open(**kw):
    s = Session()
    s.open(**kw)
    return s


def _left(hf):
    return next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))


@pytest.fixture(scope="module")
def edited_vs_saved():
    a = _open(example="generic_fs_car")
    p = _left(a.files["front"]).points
    a.edit("front", "UBJ", (np.asarray(p["UBJ"]) + [0.0, -4.0, 3.0]).tolist())
    b = _open(example="generic_fs_car")
    return a, b, compare(a, b, "fs")


def test_hardpoint_differences_name_the_moved_point(edited_vs_saved):
    a, b, out = edited_vs_saved
    changed = [r for r in out["hardpoints"] if r["changed"]]
    assert [(r["axle"], r["key"]) for r in changed] == [("front", "UBJ")]
    assert np.allclose(changed[0]["d"], [0.0, -4.0, 3.0]) and abs(changed[0]["dist"] - 5.0) < 1e-9


def test_result_deltas_equal_direct_engine_runs(edited_vs_saved):
    a, b, out = edited_vs_saved
    # the comparison runs over the open car's design travel (suspkin.travel), the same source as its checks
    from suspkin.app.compare import design_travel
    trv = design_travel(a, "front")
    assert out["results"]["travel_by_axle"]["front"] == [trv[0], trv[1]] and trv[:2] != BUMP[:2]
    assert trv[:2] == pytest.approx(tuple(a.travel("front")["fs"]["design_range"]))
    ta = sweep(a.edited("front"), bump=trv, corner_id="FL")
    tb = sweep(DATA / "examples/generic_fs_car/front.yaml", bump=trv, corner_id="FL")
    i0 = int(np.argmin(np.abs(np.asarray(ta["bump_mm"]))))
    rows = {r["key"]: r for r in out["results"]["design"] if r["axle"] == "front"}
    for q, *_ in QUANTITIES:
        if q not in ta.columns or not np.isfinite(ta[q][i0]):
            continue
        assert rows[q]["a"] == pytest.approx(float(ta[q][i0]), abs=1e-9), q
        assert rows[q]["d"] == pytest.approx(float(ta[q][i0] - tb[q][i0]), abs=1e-9), q
    # the moved upper ball joint changes camber gain; the rear is untouched
    assert abs(rows["bump_camber_deg_per_m"]["d"]) > 1e-3
    rear = [r for r in out["results"]["design"] if r["axle"] == "rear" and r["d"] is not None]
    assert rear and all(abs(r["d"]) < 1e-9 for r in rear)
    trav = {r["key"]: r for r in out["results"]["travel"] if r["axle"] == "front"}
    ca = float(ta["camber_deg"][-1] - ta["camber_deg"][0])
    cb = float(tb["camber_deg"][-1] - tb["camber_deg"][0])
    assert trav["camber_deg"]["a_change"] == pytest.approx(ca, abs=1e-9)
    assert trav["camber_deg"]["d_change"] == pytest.approx(ca - cb, abs=1e-9)
    d = np.asarray(ta["camber_deg"]) - np.asarray(tb["camber_deg"])
    assert trav["camber_deg"]["d_max"] == pytest.approx(float(d[np.argmax(np.abs(d))]), abs=1e-9)


def test_checker_findings_are_matched_as_fixed_new_unchanged():
    from suspkin.diagnostics.run import diagnose_path
    a = _open(example="ulm019")
    b = _open(example="generic_fs_car")
    out = compare(a, b, "fs")
    fa = diagnose_path(DATA / "examples/ulm019/project.yaml", "fs").to_dict()["findings"]
    fb = diagnose_path(DATA / "examples/generic_fs_car/project.yaml", "fs").to_dict()["findings"]
    key = lambda f: (f["id"], f["where"].get("corner", ""))  # noqa: E731
    ka, kb = {key(f) for f in fa}, {key(f) for f in fb}
    c = out["checks"]
    assert {(x["id"], x["corner"]) for x in c["new"]} == ka - kb
    assert {(x["id"], x["corner"]) for x in c["fixed"]} == kb - ka
    assert {(x["id"], x["corner"]) for x in c["unchanged"]} == ka & kb
    assert len(c["new"]) > 0                            # ULM019 has findings the clean generic car does not
    # every point of either car is listed, with A − B where both have it
    keys = {(r["axle"], r["key"]) for r in out["hardpoints"]}
    assert ("front", "LBJ") in keys and all(r["d"] is not None or r["only"] for r in out["hardpoints"])
