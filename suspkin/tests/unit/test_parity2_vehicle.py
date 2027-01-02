"""Axle-level ends inside the four-wheel vehicle (parity 2, TOPOLOGIES gap 3): ``build_vehicle`` takes an axle file
(solid axle, twist beam) as either end, ``solve_motion`` / ``motion_sweep`` solve it with the corners, the vehicle
channels carry its wheels and axle, and the app layer (project vehicle run with roll stiffness, run_loads, the
checker) runs a mixed car.

References: the axle end in the vehicle against ``axle_end_pose`` of the axle on its own (the corner-level result
of D55) at heave, roll and pitch on the same ground and reference point; the vehicle's corner end against the same
corner in a four-corner vehicle (the front solve is independent of the rear end); the rack does not steer the axle;
the static roll split against ``mixed_roll_split``; the app runs.
"""
from __future__ import annotations

import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.topology.axle import build_axle, load_axle
from suspkin.vehicle import VehicleMotion, build_vehicle, motion_sweep, pose_channels
from suspkin.vehicle.axle_end import axle_end_pose
from suspkin.vehicle.solve import solve_motion

EX = os.path.join(ROOT, "data", "examples")
CAR = os.path.join(EX, "generic_fs_car")
WB = 2600.0
MIXED = [("macpherson_blundell_2_3_2.yaml", "twist_beam.yaml"),
         ("double_wishbone_pullrod.yaml", "solid_axle_dixon_four_link.yaml")]
REF = (-WB / 2, 0.0, 0.0)


def _mixed(front, rear):
    return build_vehicle(os.path.join(EX, front), os.path.join(EX, rear), offsets={"rear": (-WB, 0.0, 0.0)},
                         ref_point=REF, ground_fit=False)


@pytest.mark.parametrize("front,rear", MIXED)
@pytest.mark.parametrize("motion", [VehicleMotion(heave_mm=15.0), VehicleMotion(heave_mm=-12.0),
                                    VehicleMotion(roll_deg=2.0), VehicleMotion(roll_deg=-1.5),
                                    VehicleMotion(pitch_deg=1.0), VehicleMotion(heave_mm=5.0, roll_deg=1.0,
                                                                                pitch_deg=-0.5)])
def test_axle_end_in_the_vehicle_equals_the_axle_on_its_own(front, rear, motion):
    """Heave, roll and pitch: the rear axle in the vehicle (body frame, offset −2600 mm) gives the same camber, toe,
    wheel centres, axle roll and roll centre as ``axle_end_pose`` of the axle file on its own about the same
    reference point (the axle-file frame: ref + 2600 mm in x)."""
    vm = _mixed(front, rear)
    vp = solve_motion(vm, motion)
    assert vp.ok, vp.placards
    sol = vp.axle_ends["rear"]
    m = build_axle(load_axle(os.path.join(EX, rear)))
    e = axle_end_pose(m, motion.heave_mm, motion.roll_deg, motion.pitch_deg, ref=(REF[0] + WB, 0.0, 0.0), steps=4)
    assert e.ok
    for k in ("camber_deg_L", "camber_deg_R", "toe_deg_L", "toe_deg_R", "wc_y_mm_L", "wc_z_mm_R", "heave_mm",
              "roll_deg", "half_track_change_mm_L", "track_change_mm"):
        assert sol.outputs[k] == pytest.approx(e.outputs[k], abs=1e-7), k
    assert sol.outputs["wc_x_mm_L"] == pytest.approx(e.outputs["wc_x_mm_L"] - WB, abs=1e-7)
    ch = pose_channels(vp, gradients=False)
    assert ch["RL.camber_deg"] == pytest.approx(e.outputs["camber_deg_L"], abs=1e-7)
    assert ch["RR.toe_deg"] == pytest.approx(e.outputs["toe_deg_R"], abs=1e-7)
    assert ch["RL.steer_deg"] == pytest.approx(-e.outputs["toe_deg_L"], abs=1e-7)
    # both contact points on the ground plane seen from the body
    n, d = vm.ground_plane(motion)
    for w in ("RL", "RR"):
        P = np.array([ch[f"{w}.cp_x_mm"], ch[f"{w}.cp_y_mm"], ch[f"{w}.cp_z_mm"]])
        assert float(np.real(n) @ P) == pytest.approx(float(np.real(d)), abs=1e-7)


@pytest.mark.parametrize("front,rear", MIXED)
def test_corner_end_of_a_mixed_car_equals_the_four_corner_vehicle(front, rear):
    """The front corners of the mixed car match the same front in a four-corner vehicle (the generic FS rear as the
    other end, same reference point and ground): every FL channel to round-off over heave, roll and pitch."""
    vm = _mixed(front, rear)
    four = build_vehicle(os.path.join(EX, front), os.path.join(CAR, "rear.yaml"), offsets={"rear": (-WB, 0.0, 0.0)},
                         ref_point=REF, ground_fit=False)
    for mo in (VehicleMotion(heave_mm=10.0), VehicleMotion(roll_deg=1.5), VehicleMotion(pitch_deg=-0.8)):
        a = pose_channels(solve_motion(vm, mo), gradients=True)
        b = pose_channels(solve_motion(four, mo), gradients=True)
        keys = [k for k in b if k.startswith("FL.") or k.startswith("FR.")]
        assert keys and all(k in a for k in keys)
        for k in keys:
            assert a[k] == pytest.approx(b[k], rel=1e-9, abs=1e-9), k


def test_mixed_motion_sweep_grid_gradients_and_rack():
    """A heave × roll grid of the MacPherson + twist-beam car solves everywhere; the axle-wheel gradients equal a
    central difference of the grid; the rack steers the front and leaves the axle alone."""
    vm = _mixed(*MIXED[0])
    g = motion_sweep(vm, {"heave": [-10.0, 0.0, 10.0], "roll": [-1.0, 0.0, 1.0]})
    assert all(g.poses[i].ok for i in g.indices())
    ch = {i: pose_channels(g.poses[i]) for i in g.indices()}
    fd = (ch[(1, 2)]["RL.camber_deg"] - ch[(1, 0)]["RL.camber_deg"]) / 2.0
    assert ch[(1, 1)]["RL.camber_deg_per_roll"] == pytest.approx(fd, rel=2e-3)
    r0 = pose_channels(solve_motion(vm, VehicleMotion()), gradients=False)
    r1 = pose_channels(solve_motion(vm, VehicleMotion(rack_mm=10.0)), gradients=False)
    assert abs(r1["FL.toe_deg"] - r0["FL.toe_deg"]) > 0.5
    assert r1["RL.toe_deg"] == pytest.approx(r0["RL.toe_deg"], abs=1e-12)
    assert r1["rear.axle.camber_deg_L"] == pytest.approx(r0["rear.axle.camber_deg_L"], abs=1e-12)


def test_mixed_car_channels_are_registered_and_the_roll_axis_is_given():
    from suspkin.app.channels import unregistered
    vm = _mixed(*MIXED[1])
    ch = pose_channels(solve_motion(vm, VehicleMotion(roll_deg=1.0)))
    assert not unregistered(ch), unregistered(ch)
    assert np.isfinite(ch["roll_axis_angle_deg"]) and np.isfinite(ch["rear.krc_z_mm"])
    assert ch["wheelbase_left_mm"] == pytest.approx(WB, abs=20.0)


def test_mixed_car_static_roll_stiffness_matches_mixed_roll_split(tmp_path):
    """The vehicle run's roll stiffness of a mixed car: the axle end's K_φ is the axle model's s05 general form
    (= ``axle_from_axle_file``), the gradient that of ``mixed_roll_split`` with the same ends and vehicle."""
    from suspkin.forces.axle_loads import axle_from_axle_file
    from suspkin.forces.cases import axle_from_file, vehicle_from
    from suspkin.model import load_hardpoints_dict
    from suspkin.vehicle.axle_end import mixed_roll_split
    from suspkin.vehicle.static import roll_stiffness
    fd = yaml.safe_load(open(os.path.join(EX, MIXED[1][0]), encoding="utf-8"))
    fd.setdefault("vehicle", {})["spring_rate_N_per_mm"] = 30.0
    rd = yaml.safe_load(open(os.path.join(EX, MIXED[1][1]), encoding="utf-8"))
    rd["vehicle"] = {"spring_rate_N_per_mm": 35.0}
    pf, pr = tmp_path / "f.yaml", tmp_path / "r.yaml"
    pf.write_text(yaml.safe_dump(fd), encoding="utf-8")
    pr.write_text(yaml.safe_dump(rd), encoding="utf-8")
    vm = build_vehicle(str(pf), str(pr), offsets={"rear": (-WB, 0.0, 0.0)})
    cv = {"mass_kg": 1200.0, "cg_height_mm": 520.0, "front_weight_fraction": 0.6, "unsprung_mass_front_kg": 40.0,
          "unsprung_mass_rear_kg": 45.0}
    rs = roll_stiffness(vm, cv)
    F = axle_from_file(load_hardpoints_dict(fd))
    R = axle_from_axle_file(vm.axle_ends["rear"].model.hardpoints, name="rear")
    assert rs.k_phi_rear_Nmm_per_rad == pytest.approx(R.roll_stiffness_Nmm_per_rad, rel=1e-12)
    assert rs.k_phi_front_Nmm_per_rad == pytest.approx(F.roll_stiffness_Nmm_per_rad, rel=1e-9)
    v = vehicle_from({**cv, "wheelbase_mm": vm.wheelbase_mm}, {"front": F, "rear": R}, require_mu=False)
    ms = mixed_roll_split(F, R, v)
    assert rs.front_share_pct == pytest.approx(ms["front_share_pct"], rel=1e-9)
    assert rs.roll_gradient_deg_per_g == pytest.approx(ms["roll_gradient_suspension_deg_per_g"], rel=1e-6)


def _project(tmp_path, front, rear, cases=None):
    import shutil
    for f in (front, rear):
        shutil.copy(os.path.join(EX, f), tmp_path / f)
    d = yaml.safe_load((tmp_path / rear).read_text(encoding="utf-8"))
    d["vehicle"] = {"spring_rate_N_per_mm": 35.0, "drive": {"type": "live_axle", "final_drive_ratio": 3.9}}
    d["points"] = {k: [v[0] - WB, v[1], v[2]] for k, v in d["points"].items()}   # the axle 2600 mm behind
    (tmp_path / rear).write_text(yaml.safe_dump(d), encoding="utf-8")
    f = yaml.safe_load((tmp_path / front).read_text(encoding="utf-8"))
    f.setdefault("vehicle", {})["spring_rate_N_per_mm"] = 30.0
    (tmp_path / front).write_text(yaml.safe_dump(f), encoding="utf-8")
    doc = {"schema": "suspkin.project/1", "schema_version": 1, "name": "mixed", "corners": {"front": front,
                                                                                          "rear": rear},
           "vehicle": {"category": "road", "mass_kg": 1300.0, "cg_height_mm": 520.0, "front_weight_fraction": 0.58,
                       "unsprung_mass_front_kg": 40.0, "unsprung_mass_rear_kg": 50.0, "spring_rate_front": 30.0}}
    if cases:
        (tmp_path / "cases.yaml").write_text(yaml.safe_dump(cases), encoding="utf-8")
        doc["load_cases"] = {"std": "cases.yaml"}
    (tmp_path / "project.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    return tmp_path / "project.yaml"


def test_app_vehicle_run_loads_and_checker_on_a_mixed_project(tmp_path):
    """The app layer with an axle file as the rear end: the vehicle motion run (with roll stiffness), run_loads (the
    axle-level rows RL+RR next to the corner rows) and the checker (corner and axle checks; the vehicle checks not
    applicable with the reason)."""
    from suspkin.app.project import load_project
    from suspkin.app.runs import LoadsRequest, VehicleMotionRequest, run_loads, run_vehicle_motion
    from suspkin.diagnostics import diagnose_path
    cases = {"schema": "suspkin.loadcases/1", "vehicle": {"wheelbase_mm": WB},
             "cases": [{"name": "corner", "ay_g": 0.8}, {"name": "brake", "ax_g": -0.9}]}
    p = _project(tmp_path, "double_wishbone_pullrod.yaml", "solid_axle_dixon_panhard.yaml", cases)
    proj = load_project(p)
    r = run_vehicle_motion(proj, VehicleMotionRequest(axes={"roll": [-1.0, 0.0, 1.0]}, roll_stiffness=True))
    assert r.overall_status == "OK", r.placards
    assert r.outputs["RL.camber_deg"].shape == (3,) and np.isfinite(r.outputs["rear.axle.roll_centre_z_mm"]).all()
    assert float(r.outputs["k_phi_rear_Nmm_per_rad"]) > 0
    assert r.meta["vehicle"]["wheelbase_mm"] == pytest.approx(WB, abs=20.0)
    lr = run_loads(proj, LoadsRequest(cases="std"))
    assert lr.overall_status == "OK", lr.placards
    corners = set(lr.labels["corner"])
    assert "RL+RR" in corners and "FL" in corners
    assert any(k.startswith("member.panhard") for k in lr.outputs)
    rep = diagnose_path(p)
    ids = {f.id for f in rep.findings} | {e.split(" [")[0] for e in rep.evaluated}
    assert any(i.startswith("axle.") for i in ids) and any(i.startswith("geometry.") for i in ids)
    assert "vehicle.roll_stiffness_split" in rep.skipped and "axle-level end" in rep.skipped["vehicle.roll_stiffness_split"]
