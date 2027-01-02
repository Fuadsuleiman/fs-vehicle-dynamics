"""Regression tests of the independent review of the saving, compare and report work
(theory/notes/review_save_compare_report.md): one test per finding."""
import json
import os
import shutil
import stat
import threading
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.app import saving
from suspkin.app.saving import SaveError, save_kinematics
from suspkin.server.session import Session, _left

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data"
GEN = DATA / "examples" / "generic_fs_car"


@pytest.fixture(autouse=True)
def _recent(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_RECENT", str(tmp_path / "recent.json"))


def _pts(s, ax):
    return {k: np.asarray(v, float) for k, v in _left(s.files[ax]).points.items()}


# 1 ------------------------------------------------------------------------------------------------------------------
def test_front_and_rear_in_one_file_never_lose_or_swap_edits(tmp_path):
    f = tmp_path / "corner.yaml"
    shutil.copy(GEN / "front.yaml", f)
    s = Session()
    s.open(front=str(f), rear=str(f))
    p0 = _pts(s, "front")
    fv, rv = (p0["LBJ"] + [2, 0, 0]).tolist(), (p0["UBJ"] + [0, 0, 3]).tolist()
    s.edit("front", "LBJ", fv)
    s.edit("rear", "UBJ", rv)
    before = f.read_text(encoding="utf-8")
    with pytest.raises(SaveError, match="same hardpoint file"):
        save_kinematics(s)                               # one file cannot hold two different edit sets
    assert f.read_text(encoding="utf-8") == before and s.edits["front"] and s.edits["rear"]
    save_kinematics(s, tmp_path / "out" / "car.yaml")   # Save as: a file per axle, each with its own edits
    fr, rr = _pts(s, "front"), _pts(s, "rear")
    assert np.allclose(fr["LBJ"], fv) and np.allclose(fr["UBJ"], p0["UBJ"])
    assert np.allclose(rr["UBJ"], rv) and np.allclose(rr["LBJ"], p0["LBJ"])
    assert {Path(x).name for x in s.project.corners.values()} == {"car_front.yaml", "car_rear.yaml"}
    # the same edit on both axles: one file holds it, in place
    s2 = Session()
    s2.open(front=str(f), rear=str(f))
    s2.edit("front", "LBJ", fv)
    s2.edit("rear", "LBJ", fv)
    save_kinematics(s2)
    assert np.allclose(_pts(s2, "front")["LBJ"], fv) and np.allclose(_pts(s2, "rear")["LBJ"], fv)
    assert not any(s2.edits.values())


# 2 ------------------------------------------------------------------------------------------------------------------
def test_an_edit_during_a_save_is_kept(tmp_path, monkeypatch):
    shutil.copy(GEN / "front.yaml", tmp_path / "front.yaml")
    shutil.copy(GEN / "rear.yaml", tmp_path / "rear.yaml")
    s = Session()
    s.open(front=str(tmp_path / "front.yaml"), rear=str(tmp_path / "rear.yaml"))
    p0 = _pts(s, "front")
    saved_lbj = (p0["LBJ"] + [1, 0, 0]).tolist()
    late_ubj = (p0["UBJ"] + [0, 0, 2]).tolist()
    s.edit("front", "LBJ", saved_lbj)
    real = saving.write_atomic
    done = threading.Event()

    def slow(path, data):
        out = real(path, data)
        threading.Thread(target=lambda: (s.edit("front", "UBJ", late_ubj), done.set())).start()
        time.sleep(0.5)                                  # the edit arrives while the save is still running
        return out
    monkeypatch.setattr(saving, "write_atomic", slow)
    save_kinematics(s)
    assert done.wait(30)
    assert np.allclose(_pts(s, "front")["LBJ"], saved_lbj)       # saved
    assert "LBJ" not in s.edits["front"]
    assert np.allclose(s.edits["front"]["UBJ"], late_ubj)        # the late edit is still there, unsaved
    assert "UBJ" in s.edited("front").corners[_left(s.files["front"]).corner_id].points


# 3 ------------------------------------------------------------------------------------------------------------------
def _trailing_arm_project(d: Path) -> Path:
    src = DATA / "examples" / "trailing_arm_dixon.yaml"
    shutil.copy(src, d / "f.yaml")
    shutil.copy(src, d / "r.yaml")
    (d / "car.yaml").write_text("schema: suspkin.project/1\nschema_version: 1\nname: mine\n"
                                "corners: {front: f.yaml, rear: r.yaml}\n", encoding="utf-8")
    return d / "car.yaml"


def test_a_saved_fallback_setup_round_trips_and_save_as_keeps_the_generic_car(tmp_path):
    from suspkin.dynamics.build import build_car
    from suspkin.server.http import App
    proj = _trailing_arm_project(tmp_path)
    app = App("t")
    app.session.open(path=str(proj))
    d = app.sim.describe()
    assert d["car"]["mode"] == "generic" and "trailing arm" in d["car"]["message"]
    assert "Topology(" not in d["car"]["message"]                    # human words, not a Python repr
    app.sim.change({"springs.front.rate_N_per_mm": 33.0})
    app.save()
    app2 = App("t")
    app2.session.open(path=str(proj))
    d2 = app2.sim.describe()
    assert {f["key"]: f["value"] for f in d2["fields"]}["springs.front.rate_N_per_mm"] == 33.0
    assert d2["car"]["mode"] == "generic" and "car.dynsetup.yaml" in d2["car"]["message"]
    # Save as: the setup still names the generic car, so it builds, and its values are not given to this car
    out = app2.save(str(tmp_path / "copy" / "car2.yaml"))
    doc = yaml.safe_load((tmp_path / "copy" / "car2.dynsetup.yaml").read_text(encoding="utf-8"))
    assert "project" in doc["car"] and Path(doc["car"]["project"]).name == "project.yaml"
    assert "generic_fs_car" in str(doc["car"]["project"])
    app3 = App("t")
    app3.session.open(path=out["path"])
    st = app3.sim.setup()
    assert st.get("springs.front.rate_N_per_mm") == 33.0
    build_car(st)


def test_save_as_points_a_setup_of_the_car_itself_at_the_saved_copy(tmp_path):
    from suspkin.server.http import App
    app = App("t")
    app.session.open(example="ulm019")
    app.sim.describe()
    app.sim.change({"aero.ClA_m2": 2.2})
    app.save(str(tmp_path / "u.yaml"))
    doc = yaml.safe_load((tmp_path / "u.dynsetup.yaml").read_text(encoding="utf-8"))
    assert doc["car"] == {"project": "u.yaml"}
    # the generic car picked by the user stays the generic car on Save as
    app.sim.use_car("generic")
    app.sim.change({"aero.ClA_m2": 2.4})
    app.save(str(tmp_path / "v.yaml"), overwrite=True)
    doc = yaml.safe_load((tmp_path / "v.dynsetup.yaml").read_text(encoding="utf-8"))
    assert "generic_fs_car" in str(doc["car"].get("project", ""))


# 4 ------------------------------------------------------------------------------------------------------------------
def test_checker_diff_keeps_findings_that_share_a_check_and_corner():
    from suspkin.app.compare import checker_diff
    a = Session()
    a.open(example="ulm019")
    b = Session()
    b.open(example="generic_fs_car")
    fa, fb = a.check("road")["findings"], b.check("road")["findings"]
    d = checker_diff(fa, fb)
    assert len(d["new"]) + len(d["unchanged"]) == len(fa)
    assert len(d["fixed"]) + len(d["unchanged"]) == len(fb)
    # the bump and the rebound end of one check on one corner stay apart, and fixing one shows as fixed
    rb = [f for f in fa if f["id"] == "damper.stroke"]
    assert len({(f["where"]["corner"], f["title"]) for f in rb}) == len(rb)
    one = [f for f in fa if not (f["id"] == "damper.stroke" and "rebound" in f["title"])]
    d2 = checker_diff(one, fa)
    assert [x["b"]["title"] for x in d2["fixed"]] == [f["title"] for f in fa if f["id"] == "damper.stroke"
                                                      and "rebound" in f["title"]]
    assert not d2["new"]


# 5, 7, 8 -----------------------------------------------------------------------------------------------------------
def test_metre_files_save_and_crlf_and_permissions_are_kept(tmp_path):
    src = DATA / "reference" / "simscape_dwishbone_template.yaml"
    f = tmp_path / "m.yaml"
    f.write_bytes(src.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
    os.chmod(f, 0o664)
    s = Session()
    s.open(front=str(f), rear=str(f))
    p = _pts(s, "front")
    new = (p["LBJ"] + [1.2346, 0.3333, -0.7778]).tolist()
    s.edit("front", "LBJ", new)
    s.edit("rear", "LBJ", new)
    save_kinematics(s)
    raw = f.read_bytes()
    assert raw.count(b"\r\n") == raw.count(b"\n")                  # every line still ends in CRLF
    if os.name != "nt":                                          # Windows has no POSIX mode bits
        assert stat.S_IMODE(f.stat().st_mode) == 0o664
    assert np.allclose(_pts(s, "front")["LBJ"], new, atol=1e-5)
    # a new file gets the umask's default, not 0600
    old = os.umask(0o002)
    try:
        q = saving.write_atomic(tmp_path / "new.yaml", "x: 1\n")
    finally:
        os.umask(old)
    if os.name != "nt":
        assert stat.S_IMODE(q.stat().st_mode) == 0o664


# 6 ------------------------------------------------------------------------------------------------------------------
def test_a_json_project_is_written_back_as_json(tmp_path):
    from suspkin.app.project import load_project
    shutil.copy(GEN / "front.yaml", tmp_path / "front.yaml")
    shutil.copy(GEN / "rear.yaml", tmp_path / "rear.yaml")
    (tmp_path / "car.json").write_text(json.dumps({"schema": "suspkin.project/1", "schema_version": 1, "name": "j",
                                                   "corners": {"front": "front.yaml", "rear": "rear.yaml"},
                                                   "vehicle": {}}), encoding="utf-8")
    s = Session()
    s.open(path=str(tmp_path / "car.json"))

    class Cad:
        parts = [{"id": 0, "path": "asm/arm[1]", "name": "arm"}]
        assignment = {0: "FL:lower_wishbone"}
        source = {"step": str(DATA / "examples" / "generic_fs_car_cad" / "car.step")}
    s.cad, s.cad_dirty = Cad(), True
    save_kinematics(s)
    doc = json.loads((tmp_path / "car.json").read_text(encoding="utf-8"))
    assert doc["cad"]["assign"] == {"asm/arm[[]1[]]": "FL:lower_wishbone"}
    load_project(tmp_path / "car.json")


# 9 ------------------------------------------------------------------------------------------------------------------
def test_the_report_names_the_tyre_file_only(tmp_path, monkeypatch):
    pytest.importorskip("reportlab")
    openpyxl = pytest.importorskip("openpyxl")
    pdfium = pytest.importorskip("pypdfium2")
    from suspkin.app.report import build_report
    from suspkin.server.sim import SimSession
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    secret = tmp_path / "secret_team_folder"
    secret.mkdir()
    shutil.copy(DATA / "tyres" / "synthetic_generic_fs.tir", secret / "our_tyre.tir")
    s = Session()
    s.open(example="generic_fs_car")
    sim = SimSession()
    sim.load_setup(example="generic_fs_car/baseline")
    sim.load_tyre(str(secret / "our_tyre.tir"))
    r = build_report(s, tmp_path / "rep", sim=sim)
    doc = pdfium.PdfDocument(r["pdf"])
    text = "".join(doc[i].get_textpage().get_text_range() for i in range(len(doc)))
    assert "our_tyre.tir" in text and "secret_team_folder" not in text
    wb = openpyxl.load_workbook(r["xlsx"])
    cells = " ".join(str(c) for ws in wb for row in ws.iter_rows(values_only=True) for c in row if c is not None)
    assert "our_tyre.tir" in cells and "secret_team_folder" not in cells
    assert "secret_team_folder" not in json.dumps(r["data"], default=str)


# 10 -----------------------------------------------------------------------------------------------------------------
def test_the_synthetic_tyre_is_found_through_suspkin_data(tmp_path, monkeypatch):
    from suspkin.dynamics.setup import _synthetic_tyre
    data = tmp_path / "bundle" / "data"
    shutil.copytree(DATA / "tyres", data / "tyres")
    monkeypatch.setenv("SUSPKIN_DATA", str(data))
    monkeypatch.chdir(tmp_path)
    assert _synthetic_tyre() == (data / "tyres" / "synthetic_generic_fs.tir").resolve()


def test_the_sidecar_bundles_the_tyre_and_the_dynamics_examples():
    import importlib.util
    spec = importlib.util.spec_from_file_location("build_sidecar", ROOT / "desktop" / "sidecar" / "build_sidecar.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    files = {f.relative_to(DATA.resolve()).as_posix(): dest.replace("\\", "/") for f, dest in mod.bundled_data(DATA)}
    assert files["tyres/synthetic_generic_fs.tir"] == "data/tyres"
    assert "examples/generic_fs_car/dynamics/baseline.yaml" in files
    assert "examples/tracks/autocross_example.csv" in files
    assert files["tyres/synthetic_generic_fs_mf61.tir"] == "data/tyres"
    # the published tyre (CC BY 4.0) goes with the app; no other tyre file does
    assert files["tyres/fs_tyre_harsh_shyrokau_2019.tir"] == "data/tyres" and "tyres/README.md" in files
    assert sorted(k.split("/")[-1] for k in files if k.endswith(".tir")) == sorted(mod.PUBLIC_TYRES)


# 11 -----------------------------------------------------------------------------------------------------------------
def test_the_map_cache_version_changed_with_the_rack_trim():
    from suspkin.dynamics import maps
    assert maps.MAP_VERSION >= 4


# low ----------------------------------------------------------------------------------------------------------------
def test_save_as_asks_before_replacing_files_and_never_replaces_the_cars_own(tmp_path):
    s = Session()
    s.open(example="generic_fs_car")
    save_kinematics(s, tmp_path / "a.yaml")
    s = Session()
    s.open(example="generic_fs_car")
    with pytest.raises(SaveError, match="already exist"):
        save_kinematics(s, tmp_path / "b" / ".." / "a.yaml")
    save_kinematics(s, tmp_path / "a.yaml", overwrite=True)
    with pytest.raises(SaveError, match="own file"):
        save_kinematics(s, s.project.corners["front"], overwrite=True)


def test_the_report_is_not_written_into_the_bundled_data(tmp_path):
    pytest.importorskip("reportlab")
    from suspkin.app.report import ReportError, build_report
    s = Session()
    s.open(example="generic_fs_car")
    with pytest.raises(ReportError, match="bundled"):
        build_report(s, GEN / "report")
    assert not (GEN / "report.pdf").exists()


def test_paths_that_would_climb_out_of_the_project_tree_are_absolute(tmp_path):
    base = tmp_path / "proj" / "sub"
    assert saving._rel(tmp_path / "proj" / "tyres" / "t.tir", base) == "../tyres/t.tir"
    far = Path("/usr/share/x.tir")
    assert saving._rel(far, base) == str(far.resolve())            # Windows adds the drive
    assert saving._rel(base / "a.yaml", base) == "a.yaml"


def test_a_layout_the_saver_cannot_edit_line_by_line_is_reported(tmp_path):
    text = (GEN / "front.yaml").read_text(encoding="utf-8").replace("- id: FL\n  side: left", "- side: left\n  id: FL")
    f = tmp_path / "front.yaml"
    f.write_text(text, encoding="utf-8")
    shutil.copy(GEN / "rear.yaml", tmp_path / "rear.yaml")
    s = Session()
    s.open(front=str(f), rear=str(tmp_path / "rear.yaml"))
    p = _pts(s, "front")
    s.edit("front", "LBJ", (p["LBJ"] + [1, 0, 0]).tolist())
    out = save_kinematics(s)
    assert out["notes"] and "comments" in out["notes"][0]


# Windows ------------------------------------------------------------------------------------------------------------
def test_rank_falls_back_to_the_qr_iteration_svd_when_the_default_driver_fails(monkeypatch):
    """Windows OpenBLAS: gesdd reported "SVD did not converge" on a duplicated link; gesvd gives the same rank."""
    from suspkin.solver import rank
    J = np.array([[1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [0.0, 1.0, 0.0]])
    want = rank.numerical_rank(J)

    def broken(*a, **k):
        raise np.linalg.LinAlgError("SVD did not converge")
    monkeypatch.setattr(np.linalg, "svd", broken)
    assert rank.numerical_rank(J) == want == 2
    monkeypatch.setattr(rank.sla, "svd", broken)                     # both SVD drivers fail: pivoted QR
    assert rank.numerical_rank(J) == 2
    with pytest.raises(np.linalg.LinAlgError):
        rank.singular_values(np.array([[np.nan, 1.0]]))


def test_the_desktop_copies_the_examples_once_and_never_overwrites_edits(tmp_path):
    """Frozen app: the bundled data is unpacked to a temporary folder; it is copied to the user's documents once,
    edits there survive, and files new in an update are added."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("sk_sidecar", ROOT / "desktop" / "sidecar" / "suspkin_server.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    bundled, user = tmp_path / "mei" / "data", tmp_path / "docs" / "suspkin" / "data"
    (bundled / "examples" / "car").mkdir(parents=True)
    (bundled / "examples" / "car" / "project.yaml").write_text("name: car\n", encoding="utf-8")
    assert mod.install_user_data(bundled, user) == user
    f = user / "examples" / "car" / "project.yaml"
    assert f.read_text(encoding="utf-8") == "name: car\n"
    f.write_text("name: my edit\n", encoding="utf-8")
    (bundled / "tracks.csv").write_text("x\n", encoding="utf-8")            # new in an update
    mod.install_user_data(bundled, user)
    assert f.read_text(encoding="utf-8") == "name: my edit\n"
    assert (user / "tracks.csv").exists()
