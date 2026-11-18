"""The simulation's geometry check before a run (dynamics.precheck) and the model-failure classification during it
(dynamics.simulate._blow_up, sweep._link_failure): a car whose typed geometry or car data is not a car's is refused
or ends as "model_failed" naming the corner, never as "spun". Synthetic cars (the generic FS car with one injected
error) only."""
from __future__ import annotations

import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from suspkin.dynamics import precheck as PC
from suspkin.dynamics.sweep import run_one

ROOT = Path(__file__).resolve().parents[2]
GEN = ROOT / "data" / "examples" / "generic_fs_car"
DYN = GEN / "dynamics"
#: the wheel centre typed 45 mm off (2.4 mm outboard of SP and 1.5 mm below it): the wheel tilts 32 deg
WC_TYPO = {"rear": {"WC": [-1550.0, 552.402, 228.5]}}
#: the rear toe link's inner point 30 mm high: about 90 deg/m of bump steer
TOE_HIGH = {"rear": {"TRI": [-1625.0, 300.0, 174.72]}}


def _car(tmp: Path, edits: dict, values: dict | None = None) -> dict:
    """A setup document of the generic car with ``edits`` (axle -> points of its left corner, vehicle mm)."""
    tmp.mkdir(parents=True, exist_ok=True)
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(GEN / f, tmp / f)
    for ax, pts in edits.items():
        d = yaml.safe_load((tmp / f"{ax}.yaml").read_text(encoding="utf-8"))
        d["corners"][0]["points"].update(pts)
        (tmp / f"{ax}.yaml").write_text(yaml.safe_dump(d, sort_keys=False), encoding="utf-8")
    raw = yaml.safe_load((DYN / "baseline.yaml").read_text(encoding="utf-8"))
    raw["car"] = {"project": str(tmp / "project.yaml")}
    for k, v in (values or {}).items():
        sec, ax, key = k.split(".")
        raw.setdefault(sec, {}).setdefault(ax, {})[key] = v
    return raw


def test_the_wheel_centre_typo_is_refused_before_the_run(tmp_path):
    raw = _car(tmp_path / "car", WC_TYPO)
    with pytest.raises(PC.GeometryRefused) as e:
        run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"))
    msg = str(e.value)
    assert msg.startswith("Run refused: RL camber is 32.0° (from WC and SP): fix the hardpoints first")
    assert "RL spin axis is 32.0° from lateral" in msg and "RL WC and SP are 2.8 mm apart" in msg
    assert {i["corner"] for i in e.value.issues} == {"RL"}
    assert not (tmp_path / "runs").exists()                       # nothing was run or stored
    # run anyway: the model cannot stand on it, and says why
    with pytest.raises(RuntimeError, match=r"the model failed before the run .*RL camber is 32.0°"):
        run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"), force=True)


def _setup_file(tmp_path: Path, edits: dict) -> Path:
    raw = _car(tmp_path / "car", edits)
    raw["tyre"]["file"] = str((DYN / raw["tyre"]["file"]).resolve())
    for ax in ("front", "rear"):
        raw["arb"][ax]["geometry"] = str((DYN / raw["arb"][ax]["geometry"]).resolve())
    p = tmp_path / "setup.yaml"
    p.write_text(yaml.safe_dump(raw, sort_keys=False), encoding="utf-8")
    return p


def test_the_app_refuses_the_run_and_the_sweep_before_a_process_starts(tmp_path, monkeypatch):
    from suspkin.server.session import SessionError
    from suspkin.server.sim import SimSession
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path / "runs"))
    sim = SimSession(lambda e: None)
    sim.load_setup(str(_setup_file(tmp_path, WC_TYPO)))
    spawned = []
    monkeypatch.setattr(sim, "_spawn", lambda *a, **k: spawned.append(k) or {"id": "r", "status": "completed"})
    with pytest.raises(SessionError, match=r"^Run refused: RL camber is 32.0° \(from WC and SP\): fix the hardpoints"):
        sim.start_run({"kind": "skidpad"})
    with pytest.raises(SessionError, match=r"^Run refused: RL camber"):
        sim.start_sweep("arb.front.at_bar_Nm_per_deg", [0.0, 100.0], {"kind": "skidpad"}, workers=1)
    assert spawned == []
    j = sim.start_run({"kind": "skidpad"}, force=True)["job"]           # Run anyway
    assert sim.wait(j, 60)["state"] == "done" and spawned == [{"force": True}]


def test_the_cli_refuses_and_names_the_corner(tmp_path, capsys):
    from suspkin.__main__ import main
    p = _setup_file(tmp_path, WC_TYPO)
    assert main(["dynamics", "run", str(p), "--track", "skidpad", "--store", str(tmp_path / "runs")]) == 2
    out = capsys.readouterr().out
    assert "geometry check failed" in out and "[error] RL camber is 32.0° (from WC and SP): fix the hardpoints" in out
    assert "--run-anyway" in out


def test_an_extreme_toe_link_is_refused_or_fails_never_spins(tmp_path):
    raw = _car(tmp_path / "car", TOE_HIGH)
    with pytest.raises(PC.GeometryRefused, match=r"RL bump steer is \d+°/m at design \(over 40°/m\): check the toe "
                                                 r"link \(TRI, TRO\)"):
        run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"))
    out = run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"),
                  force=True)
    assert out["status"] in ("completed", PC.MODEL_FAILED), out["status"]
    assert out["events"][0]["kind"] == "geometry_check" and "run anyway: RL bump steer" in out["events"][0]["message"]
    if out["status"] == PC.MODEL_FAILED:
        assert any("RL" in e["message"] for e in out["events"] if e["kind"].startswith("model_failed"))


def test_a_spring_rate_in_n_per_m_blows_up_as_a_model_failure_not_a_spin(tmp_path):
    """The rear springs typed in N/m (45000 'N/mm'): the integration blows up within seconds; the run stops as
    model_failed naming a rear corner and the spring, not as spun."""
    raw = _car(tmp_path / "car", {}, {"springs.rear.rate_N_per_mm": 45000.0})
    out = run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"),
                  t_max=20.0)
    assert out["status"] == PC.MODEL_FAILED
    ev = [e for e in out["events"] if e["kind"] == "model_failed"]
    assert ev and ev[0]["severity"] == "error"
    m = ev[0]["message"]
    assert m.startswith("the model failed at ") and "Not a spin" in m
    assert ("RL went first" in m or "RR went first" in m) and "spring rate" in m
    assert not any(e["kind"] == "spin" for e in out["events"])


def test_the_generic_car_runs_normally(tmp_path):
    raw = _car(tmp_path / "car", {})
    out = run_one(raw, str(DYN), {"kind": "skidpad"}, {"pct_of_limit": 0.85}, store=str(tmp_path / "runs"))
    assert out["status"] == "completed"
    assert 4.5 < out["timing"]["time_s"] < 5.5
    assert not any(e["kind"].startswith(("model_failed", "geometry_check")) for e in out["events"])
    assert out["loads"]["status"] == "ok" and out["loads"]["link_over"] is None


def test_clean_example_cars_pass_the_check():
    from suspkin.dynamics.build import load_car
    car = load_car(DYN / "baseline.yaml")
    assert PC.check(car) == []
    assert abs(PC.bump_steer_deg_per_m(car.maps.front)) < 1 and abs(PC.bump_steer_deg_per_m(car.maps.rear)) < 1
    assert PC.geometry_issues(ROOT / "data" / "ulm019_front.yaml", ROOT / "data" / "ulm019_rear.yaml") == []


def test_a_link_over_100_kn_names_the_link_that_went_first(tmp_path):
    """The link loads after a run: a link past 100 kN makes the run "model_failed" (even one the driver checks
    called spun), naming the corner and link that passed first and the inputs to check; the stored run says so."""
    from suspkin.dynamics.linkloads import first_link_over
    from suspkin.dynamics.runs import load_run, save_run
    from suspkin.dynamics.simulate import Event, Run
    from suspkin.dynamics.sweep import _link_failure
    t = np.linspace(0.0, 0.5, 51)
    res = {"t": t, "series": [("link_toe_link_RL", "RL", "toe_link", "member"),
                              ("link_tie_rod_FL", "FL", "tie_rod", "member"),
                              ("pickup_LF_RL", "RL", "LF", "pickup")],
           "channels": {"link_toe_link_RL": np.where(t >= 0.4, 6e5, 1e3), "link_tie_rod_FL": np.where(t >= 0.45, 2e5, 0),
                        "pickup_LF_RL": np.full(51, 9e5)}}
    first = first_link_over(res)
    assert first == {"corner": "RL", "link": "toe_link", "t": pytest.approx(0.4), "force_N": 6e5}
    assert first_link_over({**res, "channels": {k: v * 0.1 for k, v in res["channels"].items()}}) is None
    run = Run("r", "spun", {"time": t}, {"time": "s"}, [Event(0.44, "spin", "the car spun", "error")], {}, {"status": "spun"})
    rid = save_run(run, tmp_path)
    _link_failure(run, {"status": "ok", "link_over": first}, str(tmp_path), rid, None)
    assert run.status == PC.MODEL_FAILED
    assert run.events[-1].message.startswith("RL toe link force 600 kN at 0.40 s (over 100 kN): check the RL toe link "
                                             "and wheel points. The model failed")
    assert load_run(tmp_path, rid)[0].status == PC.MODEL_FAILED
    plain = Run("p", "completed", {"time": t}, {"time": "s"}, [], {}, {})
    _link_failure(plain, {"status": "ok", "link_over": None}, None, None, None)
    assert plain.status == "completed"


def test_the_app_refuses_before_a_process_starts():
    """The server's run and sweep check the hardpoints first and say "Run refused" (the app's Run anyway sends
    run_anyway: true)."""
    src = (ROOT / "src" / "suspkin" / "server" / "sim.py").read_text(encoding="utf-8")
    assert src.count("_check(None, st.front_file, st.rear_file)") == 2
    assert 'body.get("run_anyway") is True' in src
    ui = (ROOT / "desktop" / "ui" / "src" / "components" / "Simulation.tsx").read_text(encoding="utf-8")
    assert "const REFUSED = 'Run refused:'" in ui and 'data-testid="sim-run-anyway"' in ui
    assert PC.refusal_text([{"text": "RL camber is 32.0° (from WC and SP): fix the hardpoints first"}]).startswith(
        "Run refused:")
