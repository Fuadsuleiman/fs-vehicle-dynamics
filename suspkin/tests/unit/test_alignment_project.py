"""Named alignment setups and car data in the project and the app (server.alignment, server.cardata, app.setup_sheet):
round trips, Save and Save as, the geometry the checks, runs and sweeps use."""
import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.app.project import load_project, project_from_dict
from suspkin.server.alignment import act, state
from suspkin.server.cardata import car_data_state, set_car_data
from suspkin.server.session import Session, SessionError

ROOT = Path(__file__).resolve().parents[2]
GENERIC = ROOT / "data" / "examples" / "generic_fs_car"


def copy_car(folder: Path) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(GENERIC / f, folder / f)
    return folder / "project.yaml"


def test_project_round_trip_of_setups_and_car_data(tmp_path):
    doc = {"schema": "suspkin.project/1", "schema_version": 1, "name": "x",
           "corners": {"front": str(GENERIC / "front.yaml"), "rear": str(GENERIC / "rear.yaml")},
           "vehicle": {"spring_rate_front": 40.0, "damper_stroke_mm": {"front": 50.0, "rear": 48.0},
                       "damper_compressed_at_design_mm": 20.0, "bump_stop_gap_mm": {"rear": 12.0},
                       "design_travel_mm": {"front": [25.0, 25.0]}},
           "alignment": {"adjusters": {"front": {"camber_shim": {"shim_mm": 0.5}}}, "active": "wet",
                         "setups": {"baseline": {}, "wet": {"front": {"camber_shim_mm": -1.0}, "note": "rain"},
                                    "skidpad": {"rear": {"toe_turns": 0.5}, "corners": {"FR": {"toe_turns": 0.2}}}}}}
    p = project_from_dict(doc, tmp_path, path=tmp_path / "p.yaml")
    p.save(tmp_path / "p.yaml")
    q = load_project(tmp_path / "p.yaml")
    assert q.alignment == doc["alignment"] and q.vehicle == doc["vehicle"]
    bad = dict(doc, vehicle={"damper_stroke_mm": {"middle": 3}}, alignment={"setups": {"w": {"front": {"x": 1}}}})
    with pytest.raises(Exception) as ei:
        project_from_dict(bad, tmp_path)
    assert "damper_stroke_mm" in str(ei.value) and "unknown setting" in str(ei.value)


def test_setups_in_the_session_save_reopen_and_never_touch_the_hardpoint_files(tmp_path):
    pp = copy_car(tmp_path / "car")
    before = {f: (tmp_path / "car" / f).read_bytes() for f in ("front.yaml", "rear.yaml")}
    s = Session()
    s.open(str(pp))
    cam0 = s.solve("FL", 0.0)["readouts"]["camber_deg"]
    r = act(s, {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 1.0}})
    # the baseline is the CAD geometry: the first change went into a new setup
    assert r["created"] == "setup 1" and r["alignment"]["active"] == "setup 1"
    assert s.alignment["setups"]["baseline"] == {}
    fl = r["alignment"]["corners"]["FL"]
    assert fl["linked"] and r["alignment"]["corners"]["FR"]["settings"]["camber_shim_mm"] == 1.0
    cam1 = s.solve("FL", 0.0)["readouts"]["camber_deg"]
    assert cam1 - cam0 == pytest.approx(fl["diff"]["camber_deg"], abs=1e-6) and cam1 > cam0
    assert r["model"]["aligned"] and s.project_dirty
    act(s, {"action": "new", "name": "wet"})
    r = act(s, {"action": "solve", "corner": "RL", "targets": {"camber_deg": -1.5, "toe_deg": 0.1}})
    assert abs(r["alignment"]["corners"]["RL"]["readouts"]["camber_deg"] + 1.5) < 0.005
    assert abs(r["alignment"]["corners"]["RR"]["readouts"]["toe_deg"] - 0.1) < 0.005     # linked: both sides
    act(s, {"action": "unlink", "corner": "FR"})
    act(s, {"action": "set", "corner": "FR", "settings": {"toe_turns": 0.5}})
    st = state(s)
    assert not st["corners"]["FR"]["linked"] and st["corners"]["FL"]["settings"]["toe_turns"] == 0.0
    assert st["summary"]["unlinked_right"] == ["FR"] and "refused" in st["summary"]["notes"][0]
    with pytest.raises(SessionError, match="refused"):
        s.check("fs")                                # an unlinked right corner: refused until accepted or linked
    act(s, {"action": "symmetric"})
    rep = s.check("fs")
    assert any(f["id"] == "alignment.symmetric_approximation" for f in rep["findings"])
    assert "setup 'wet'" in rep["meta"]["alignment"]
    from suspkin.app.saving import save_kinematics
    save_kinematics(s)
    assert not s.project_dirty
    for f, b in before.items():
        assert (tmp_path / "car" / f).read_bytes() == b, f            # the CAD hardpoints are never rewritten
    doc = yaml.safe_load(pp.read_text())
    assert doc["alignment"]["active"] == "wet" and set(doc["alignment"]["setups"]) == {"baseline", "setup 1", "wet"}
    assert doc["alignment"]["setups"]["wet"]["symmetric"] is True
    s2 = Session()
    s2.open(str(pp))
    assert s2.alignment == s.alignment
    assert s2.solve("RL", 0.0)["readouts"]["camber_deg"] == pytest.approx(-1.5, abs=0.005)
    # the other setup, the baseline (the CAD), and a setup reset to it
    act(s2, {"action": "select", "name": "setup 1"})
    assert s2.solve("FL", 0.0)["readouts"]["camber_deg"] == pytest.approx(cam1, abs=1e-6)
    act(s2, {"action": "select", "name": "baseline"})
    assert s2.solve("FL", 0.0)["readouts"]["camber_deg"] == pytest.approx(cam0, abs=1e-9) and not s2.aligned
    act(s2, {"action": "select", "name": "setup 1"})
    act(s2, {"action": "reset"})
    assert s2.solve("FL", 0.0)["readouts"]["camber_deg"] == pytest.approx(cam0, abs=1e-9) and not s2.aligned
    for bad in ({"action": "rename", "name": "baseline", "to": "x"}, {"action": "delete", "name": "baseline"}):
        with pytest.raises(SessionError, match="CAD geometry"):
            act(s2, bad)


def test_save_as_keeps_the_setups_and_the_cad_files(tmp_path):
    from suspkin.app.saving import save_kinematics
    s = Session()
    s.open(example="generic_fs_car")
    act(s, {"action": "set", "corner": "FL", "settings": {"rod_turns": 1.0}})
    set_car_data(s, {"spring_rate_front": 41.0})
    with pytest.raises(Exception, match="Save as|bundled"):
        save_kinematics(s)                                  # a bundled example
    out = save_kinematics(s, tmp_path / "mine.yaml")
    q = load_project(out["path"])
    assert q.alignment["setups"]["setup 1"]["front"] == {"rod_turns": 1.0} and q.vehicle["spring_rate_front"] == 41.0
    assert q.alignment["setups"]["baseline"] == {} and q.alignment["active"] == "setup 1"
    f = yaml.safe_load((tmp_path / "mine_front.yaml").read_text())
    g = yaml.safe_load((GENERIC / "front.yaml").read_text())
    assert f["corners"][0]["points"] == g["corners"][0]["points"]
    assert s.aligned and not s.project_dirty                    # reopened from the saved copy, setup active


def test_refusals_leave_the_car_as_it_was():
    s = Session()
    s.open(example="generic_fs_car")
    blk = __import__("copy").deepcopy(s.alignment)
    for body, msg in (({"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 200.0}}, "refused"),
                      ({"action": "set", "corner": "XX", "settings": {"camber_shim_mm": 1.0}}, "unknown corner"),
                      ({"action": "solve", "corner": "FL", "targets": {"camber_deg": 40.0}}, "out of reach"),
                      ({"action": "new", "name": "baseline"}, "CAD geometry"),
                      ({"action": "delete", "name": "baseline"}, "CAD geometry"),
                      ({"action": "set", "corner": "FL", "settings": {"caster_mm": 1.0}}, "caster")):
        with pytest.raises(SessionError, match=msg):
            act(s, body)
    assert s.alignment == blk and not s.aligned and not s.project_dirty


def test_restore_is_undo():
    s = Session()
    s.open(example="generic_fs_car")
    r1 = act(s, {"action": "set", "corner": "FL", "settings": {"toe_turns": 1.0}})
    act(s, {"action": "restore", "block": r1["before"]})
    assert not s.aligned
    act(s, {"action": "restore", "block": r1["block"]})
    assert s.aligned and s.align_points["front"]


def test_the_alignment_reaches_checks_runs_sweeps_and_reports(tmp_path):
    from suspkin.app.runs import project_vehicle
    from suspkin.diagnostics.run import diagnose_path
    from suspkin.server.http import App
    pp = copy_car(tmp_path / "car")
    app = App("t")
    s = app.session
    s.open(str(pp))
    act(s, {"action": "new", "name": "wet"})
    act(s, {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": -2.0}})
    kg = app._kin_geometry()
    assert set(kg["edits"]["front"]) >= {"UBJ", "WC", "SP"} and kg["point_edits"]["front"] == []
    g = app.sim.describe()["geometry"]
    assert g["edited"] and "alignment setup 'wet'" in g["label"]
    raw, geo = app.sim._geometry_raw(app.sim.raw)
    from suspkin.dynamics.setup import setup_from_dict
    from suspkin.model.hardpoints import load_hardpoints
    st = setup_from_dict(raw, app.sim.base_dir, "t")
    snap = next(c for c in load_hardpoints(st.front_file).corners.values() if c.side == "left")
    assert np.allclose(snap.points["UBJ"], s.align_points["front"]["UBJ"], atol=1e-5)
    # a sweep step: front camber -1.0 deg solved to the shims on both corners
    kv = app._kin_alignment("front", "camber_deg", -1.0)
    from suspkin.alignment.adjust import corner_readouts
    from suspkin.alignment.apply import with_points
    hf = with_points(s.files["front"], kv["edits"]["front"])
    hp = next(c for c in hf.corners.values() if c.side == "left")
    assert corner_readouts(hp)["camber_deg"] == pytest.approx(-1.0, abs=0.005)
    fields = [f["key"] for f in app.sim.describe()["sweep_fields"]]
    assert "alignment.front.camber_deg" in fields and "alignment.rear.rod_turns" in fields
    # the saved project's checks (CLI) and project runs use the active setup, as the app does
    from suspkin.app.saving import save_kinematics
    save_kinematics(s)
    cli = diagnose_path(pp, "fs")
    rep = s.check("fs")
    assert [(f["id"], f["where"]["corner"]) for f in rep["findings"]] == [(f.id, f.where["corner"]) for f in cli.sorted()]
    vm = project_vehicle(load_project(pp))
    assert np.allclose(vm.corners["FL"].model.hardpoints.points["UBJ"], s.align_points["front"]["UBJ"], atol=1e-6)
    # compare a named setup with the open one
    b = s.with_setup("baseline")
    assert not b.aligned and "setup 'baseline'" in b.describe()["name"]


def test_setup_sheet_pdf_and_xlsx(tmp_path):
    import openpyxl
    from suspkin.app.setup_sheet import build_setup_sheet
    s = Session()
    s.open(example="generic_fs_car")
    act(s, {"action": "set", "corner": "FL", "settings": {"camber_shim_mm": 2.4, "toe_turns": 0.8}})
    r = build_setup_sheet(s, tmp_path / "sheet")
    assert Path(r["pdf"]).stat().st_size > 2000 and Path(r["xlsx"]).is_file()
    ws = openpyxl.load_workbook(r["xlsx"]).active
    rows = {str(row[0].value): [c.value for c in row[1:5]] for row in ws.iter_rows() if row[0].value}
    st = state(s)
    assert rows["Camber (deg)"][0] == pytest.approx(st["corners"]["FL"]["readouts"]["camber_deg"], abs=1e-4)
    assert rows["Camber shims"][0] == "add 2 shims of 1.0 mm plus 0.40 mm"
    assert rows["Tie rod / toe link"][1] == "lengthen 0.80 turns (+1.00 mm, about 5 flats)"
    assert rows["Spring"][0] == "45 N/mm"
    with pytest.raises(Exception, match="already exist"):
        build_setup_sheet(s, tmp_path / "sheet", overwrite=False)


def test_car_data_form_and_missing_lines(tmp_path):
    d = tmp_path / "bare"
    d.mkdir()
    for ax in ("front", "rear"):
        doc = yaml.safe_load((GENERIC / f"{ax}.yaml").read_text())
        doc.pop("vehicle")
        (d / f"{ax}.yaml").write_text(yaml.safe_dump(doc))
    (d / "project.yaml").write_text(yaml.safe_dump({"schema": "suspkin.project/1", "schema_version": 1, "name": "bare",
                                                    "corners": {"front": "front.yaml", "rear": "rear.yaml"}}))
    s = Session()
    m = s.open(str(d / "project.yaml"))
    ids = [x["id"] for x in m["car_data"]["missing"]]
    assert ids[:2] == ["spring_rate_front", "spring_rate_rear"] and "damper_stroke_mm.front" in ids
    assert all("not set" in x["text"] and ":" in x["text"] for x in m["car_data"]["missing"])
    assert s.solve("FL", 0.0)["readouts"]["wheel_rate_N_per_mm"] is None
    assert not m["axles"]["front"]["travel"]["fs"]["known"]
    f = {x["id"]: x for x in car_data_state(s)["fields"]}
    assert all(x["why"] and x["label"] for x in f.values()) and f["spring_rate_front"]["unit"] == "N/mm"
    r = set_car_data(s, {"spring_rate_front": 40.0, "damper_stroke_mm.front": 50.0,
                         "damper_compressed_at_design_mm.front": 20.0, "brake_reaction.rear": "inboard"})
    assert s.solve("FL", 0.0)["readouts"]["wheel_rate_N_per_mm"] > 0
    tf = r["model"]["axles"]["front"]["travel"]["fs"]
    assert tf["known"] and tf["bump"]["source"] == "damper"
    assert s.project.vehicle["brake_reaction"] == {"rear": "inboard"}
    with pytest.raises(SessionError, match="must be a number"):
        set_car_data(s, {"mass_kg": "heavy"})
    with pytest.raises(SessionError, match="invalid value"):
        set_car_data(s, {"brake_reaction.front": "sideways"})
    set_car_data(s, {"spring_rate_front": None})
    assert "spring_rate_front" in [x["id"] for x in car_data_state(s)["missing"]]
    from suspkin.app.saving import save_kinematics
    save_kinematics(s)
    assert load_project(d / "project.yaml").vehicle["damper_stroke_mm"] == {"front": 50.0}
