"""Desktop-app visual extras over real HTTP: wheel and rim sizes, body transforms per pose, CAD parts (a synthetic
STEP generated here and the bundled example), clearance of nominated pairs and axial link forces.

Every number is checked against the engine module it comes from: transforms against the solved points,
clearance against ``suspkin.clearance``, forces against ``suspkin.forces.structure.corner_loads``."""
from __future__ import annotations

import json
import os
import urllib.error
import urllib.request

import numpy as np
import pytest

from suspkin.server import visuals
from suspkin.server.http import start_in_thread
from suspkin.server.session import Session

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GEN = os.path.join(ROOT, "data", "examples", "generic_fs_car")
TOKEN = "test-token"
M = np.diag([1.0, -1.0, 1.0])


@pytest.fixture(scope="module")
def server(tmp_path_factory):
    os.environ["SUSPKIN_CACHE"] = str(tmp_path_factory.mktemp("cadcache"))
    httpd, app, port = start_in_thread(TOKEN)
    yield f"http://127.0.0.1:{port}", app
    httpd.shutdown()


def call(base, path, body=None, raw=False):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, method="GET" if body is None else "POST")
    req.add_header("X-Suspkin-Token", TOKEN)
    req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            b = r.read()
            return r.status, (b if raw else json.loads(b))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def T4(t):
    return np.asarray(t, float).reshape(4, 4)


def apply(T, x):
    return T[:3, :3] @ np.asarray(x, float) + T[:3, 3]


# ----------------------------------------------------------------------------------------------- wheels

def test_wheel_sizes_from_the_preset_and_a_labelled_default(server):
    base, _ = server
    _, gen = call(base, "/api/open", {"example": "generic_fs_car"})
    w = gen["axles"]["front"]["wheel"]
    assert w["tyre"]["outer_radius_mm"] == 260.0 and w["tyre"]["section_width_mm"] == 200.0
    assert w["rim"]["diameter_mm"] == pytest.approx(322.0) and w["rim"]["spokes"] == 5
    assert w["tyre"]["aspect_ratio"] == pytest.approx((260.0 - 161.0) / 200.0)
    assert not w["default"] and "fs_13in" in w["source"] and w["spin_sign"] == -1.0
    _, ulm = call(base, "/api/open", {"example": "ulm019"})
    u = ulm["axles"]["front"]["wheel"]
    assert u["default"] and "default visual size" in u["tyre"]["source"] and u["rim"]["default"]
    assert u["tyre"]["outer_radius_mm"] == pytest.approx(u["loaded_radius_mm"])


def test_tyre_file_and_tyre_block(tmp_path):
    tir = tmp_path / "t.tir"
    tir.write_text("[UNITS]\nLENGTH = 'meter'\n[DIMENSION]\nUNLOADED_RADIUS = 0.2605\nWIDTH = 0.19\n"
                   "RIM_RADIUS = 0.1651\nRIM_WIDTH = 0.178\n", encoding="utf-8")
    assert visuals.read_tyre_file(tir) == pytest.approx({"unloaded_radius_mm": 260.5, "width_mm": 190.0,
                                                         "rim_radius_mm": 165.1, "rim_width_mm": 178.0})

    class HP:
        wheel_spec = {"tyre_file": "t.tir", "rim": {"diameter_mm": 330.2, "width_mm": 180, "spokes": 6,
                                                     "offset": 12.0}}

    class Mdl:
        loaded_radius, spin_sign = 250.0, -1.0
    g = visuals.wheel_geometry(HP, Mdl, tmp_path)
    assert g["tyre"]["outer_radius_mm"] == 260.5 and g["tyre"]["section_width_mm"] == 190.0
    assert g["rim"]["spokes"] == 6 and g["rim"]["offset_mm"] == 12.0 and "t.tir" in g["tyre"]["source"]
    HP.wheel_spec = {"tyre": {"section_width_mm": 205, "aspect_ratio": 0.4, "rim_diameter_mm": 330.2}}
    g = visuals.wheel_geometry(HP, Mdl, tmp_path)
    assert g["tyre"]["outer_radius_mm"] == pytest.approx(165.1 + 82.0)


# ----------------------------------------------------------------------------------------------- transforms

def test_rigid_fit_recovers_a_rigid_motion_and_handles_a_line():
    rng = np.random.default_rng(3)
    from scipy.spatial.transform import Rotation
    R = Rotation.from_euler("xyz", [10, -25, 40], degrees=True).as_matrix()
    A = rng.normal(size=(5, 3)) * 100
    B = A @ R.T + [3.0, -7.0, 11.0]
    T = visuals.rigid_fit(A, B)
    assert np.allclose(T[:3, :3], R, atol=1e-12) and np.allclose(T[:3, 3], [3, -7, 11], atol=1e-10)
    L = visuals.rigid_fit(A[:2], B[:2])
    assert np.allclose(apply(L, A[0]) - apply(L, A[1]), B[0] - B[1], atol=1e-9)
    assert np.isclose(np.linalg.det(L[:3, :3]), 1.0)


def test_transforms_per_pose_move_each_body_onto_its_solved_points(server):
    base, _ = server
    _, model = call(base, "/api/open", {"example": "generic_fs_car"})
    design = {k: np.array(v["xyz"]) for k, v in model["axles"]["front"]["points"].items()}
    bodies = model["axles"]["front"]["bodies"]
    assert set(bodies) >= {"upright", "lower_wishbone", "upper_wishbone", "tie_rod", "pushrod", "rocker", "damper"}
    for bump, rack in ((0.0, 0.0), (17.5, 0.0), (-12.0, 9.0)):
        _, r = call(base, "/api/solve", {"corner": "FL", "bump": bump, "rack": rack})
        P = {k: np.array(v) for k, v in r["points"].items()}
        for b, keys in bodies.items():
            T = T4(r["transforms"][b])
            assert np.isclose(np.linalg.det(T[:3, :3]), 1.0)
            for k in keys:
                # rigid bodies: every point of the body lands on the engine's point (two-point links on the line)
                if len(keys) > 2 or b == "rack":
                    assert np.linalg.norm(apply(T, design[k]) - P[k]) < 1e-6, (b, k)
        if bump == 0.0 and rack == 0.0:
            assert np.allclose(T4(r["transforms"]["upright"]), np.eye(4), atol=1e-9)
    # a right corner: M T M of the template maps the mirrored design onto the mirrored pose
    _, fr = call(base, "/api/solve", {"corner": "FR", "bump": 10.0, "rack": 5.0})
    Tr = np.diag([1, -1, 1, 1.0]) @ T4(fr["transforms"]["upright"]) @ np.diag([1, -1, 1, 1.0])
    assert np.allclose(Tr, T4(visuals.mirror_transform(fr["transforms"]["upright"])))
    assert np.linalg.norm(apply(Tr, M @ design["UBJ"]) - M @ np.array(fr["points"]["UBJ"])) < 1e-6


def test_table_rows_carry_the_transforms_of_the_exact_solves(server):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, t = call(base, "/api/table", {"kind": "bump", "axle": "front", "at": 0.0, "lo": -10, "hi": 10, "step": 2.5})
    i = t["x"].index(7.5)
    _, ex = call(base, "/api/solve", {"corner": "FL", "bump": 7.5, "rack": 0.0})
    for b, rows in t["transforms"].items():
        assert np.allclose(rows[i], ex["transforms"][b], atol=1e-9), b


def test_vehicle_pose_transforms_are_in_the_vehicle_frame(server):
    base, _ = server
    _, model = call(base, "/api/open", {"example": "generic_fs_car"})
    _, v = call(base, "/api/vehicle", {"roll": 1.5, "rack": 0.0})
    assert v["ok"]
    d = {k: M @ np.array(p["xyz"]) for k, p in model["axles"]["front"]["points"].items()}
    c = v["corners"]["FR"]
    T = T4(c["transforms"]["upright"])
    for k in ("LBJ", "UBJ", "TRO", "WC"):
        assert np.linalg.norm(apply(T, d[k]) - np.array(c["points"][k])) < 1e-6


def test_solve_carries_the_front_and_side_view_outputs_of_the_sweep(server):
    from suspkin.sweeps import sweep
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, r = call(base, "/api/solve", {"corner": "RL", "bump": 8.0, "rack": 0.0})
    t = sweep(os.path.join(GEN, "rear.yaml"), bump=(8.0, 8.0, 1.0))
    for k in ("fvic_y_mm", "fvic_z_mm", "svic_x_mm", "svic_z_mm", "cp_x_mm", "anti_braking_full_share_pct",
              "anti_driving_full_share_pct", "krc_z_mm"):
        assert r["readouts"][k] == pytest.approx(float(t[k][0]), abs=1e-8), k


# ----------------------------------------------------------------------------------------------- CAD

@pytest.fixture(scope="module")
def synthetic_step(tmp_path_factory):
    pytest.importorskip("OCP")
    from suspkin.cad.demo import synthetic_car
    out = tmp_path_factory.mktemp("cad") / "car.step"
    return str(synthetic_car(os.path.join(GEN, "front.yaml"), os.path.join(GEN, "rear.yaml"), out))


def test_cad_mesh_endpoint_and_proposals_on_a_synthetic_step(server, synthetic_step):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    assert call(base, "/api/cad/parts")[0] == 400
    code, cad = call(base, "/api/cad/load", {"step": synthetic_step})
    assert code == 200, cad
    by = {p["display"]: p for p in cad["parts"]}
    expect = {"upright_fl": "FL:upright", "rim_fr": "FR:upright", "lower_wishbone_rl": "RL:lower_wishbone",
              "upper_wishbone_rr": "RR:upper_wishbone", "tie_rod_fl": "FL:tie_rod", "tie_rod_rl": "RL:toe_link",
              "pushrod_fr": "FR:pushrod", "rocker_fl": "FL:rocker", "damper_rr": "RR:damper",
              "chassis_frame": "chassis"}
    for name, body in expect.items():
        assert by[name]["proposal"]["body"] == body, (name, by[name]["proposal"])
        assert by[name]["body"] == body
    assert not cad["confirmed"] and not cad["cached"]
    code, blob = call(base, "/api/cad/mesh", raw=True)
    assert code == 200 and blob[:4] == b"SKM1"
    nv, nt = np.frombuffer(blob[4:12], np.uint32)
    assert nv == cad["vertices"] and nt == cad["triangles"] and len(blob) == 12 + 12 * nv + 12 * nt
    V = np.frombuffer(blob[12:12 + 12 * int(nv)], np.float32).reshape(-1, 3)
    p = by["upright_fl"]
    vv = V[p["v"][0]:p["v"][1]]
    assert np.allclose(vv.min(0), p["bbox"][0], atol=1e-3)
    # the coarse level of detail: fewer triangles, every part's range inside the buffers, vertices near its box
    code, lo = call(base, "/api/cad/mesh_coarse", raw=True)
    assert code == 200 and lo[:4] == b"SKM1"
    lv, lt = (int(x) for x in np.frombuffer(lo[4:12], np.uint32))
    assert lt < nt
    R = np.frombuffer(lo[12 + 12 * lv + 12 * lt:], np.uint32).reshape(-1, 4)
    assert len(R) == len(cad["parts"]) and R[:, 1].max() <= lv and R[:, 3].max() <= lt
    LV = np.frombuffer(lo[12:12 + 12 * lv], np.float32).reshape(-1, 3)
    r = R[p["id"]]
    assert np.all(LV[r[0]:r[1]].min(0) >= np.asarray(p["bbox"][0]) - 5.0)
    # a second load comes from the cache
    _, again = call(base, "/api/cad/load", {"step": synthetic_step})
    assert again["cached"] and again["triangles"] == cad["triangles"]


def test_cad_assignments_are_confirmed_and_checked(server, synthetic_step):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, cad = call(base, "/api/cad/load", {"step": synthetic_step})
    pid = next(p["id"] for p in cad["parts"] if p["display"] == "damper_fl")
    code, out = call(base, "/api/cad/assign", {"changes": {str(pid): "FL:rocker"}, "confirm": True})
    assert code == 200 and out["confirmed"]
    assert next(p for p in out["parts"] if p["id"] == pid)["body"] == "FL:rocker"
    code, err = call(base, "/api/cad/assign", {"changes": {str(pid): "FL:nothing"}})
    assert code == 400 and "unknown body" in err["error"]


def test_bundled_example_with_cad_and_project_key(server):
    pytest.importorskip("OCP")
    base, _ = server
    _, model = call(base, "/api/open", {"example": "generic_fs_car_cad"})
    assert model["cad"]["step"].endswith("car.step") and not model["cad_loaded"]
    code, cad = call(base, "/api/cad/load", {})
    assert code == 200 and len(cad["parts"]) == 33
    assert {p["body"] for p in cad["parts"]} >= {"chassis", "FL:upright", "RR:rocker"}


def test_project_cad_block_is_validated(tmp_path):
    from suspkin.app.project import ProjectError, project_from_dict
    doc = {"schema": "suspkin.project/1", "schema_version": 1, "name": "x",
           "corners": {"front": os.path.join(GEN, "front.yaml"), "rear": os.path.join(GEN, "rear.yaml")},
           "cad": {"step": "missing.step", "colour": 1}}
    with pytest.raises(ProjectError) as e:
        project_from_dict(doc, tmp_path)
    assert "cad.step" in str(e.value) and "unknown keys" in str(e.value)


# ----------------------------------------------------------------------------------------------- clearance

def test_clearance_now_equals_suspkin_clearance(server):
    from suspkin.clearance.check import pair_distances
    from suspkin.clearance.scene import Pair, envelope_from_dict
    base, app = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, items = call(base, "/api/clearance/items", {"corner": "FL"})
    assert ["tie_rod", "rim"] in items["pairs"] and ["lower_front", "rim"] in items["pairs"]
    code, c = call(base, "/api/clearance", {"corner": "FL", "bump": 12.0, "rack": 4.0,
                                            "pairs": [["tie_rod", "rim"], ["lower_front", "rim"]],
                                            "sweep": {"bump": [-20, 20, 5]}})
    assert code == 200
    s: Session = app.session
    q, _ = visuals._template_q(s, "FL", 12.0, 4.0)
    ref = pair_distances(s.models["front"], q, envelope_from_dict(None),
                         [Pair("tie_rod", "rim"), Pair("lower_front", "rim")])
    for row in c["pairs"]:
        assert row["now"]["mm"] == pytest.approx(ref[row["pair"]][0], abs=1e-4)
        assert row["sweep"]["min_mm"] <= row["now"]["mm"] + 1e-9
        assert len(row["now"]["point_a"]) == 3 and len(row["now"]["point_b"]) == 3
    # the right corner: the mirror of the left at opposite rack
    _, cr = call(base, "/api/clearance", {"corner": "FR", "bump": 12.0, "rack": -4.0, "pairs": [["tie_rod", "rim"]]})
    assert cr["pairs"][0]["now"]["mm"] == pytest.approx(c["pairs"][0]["now"]["mm"], abs=1e-9)
    assert cr["pairs"][0]["now"]["point_a"][1] == pytest.approx(-c["pairs"][0]["now"]["point_a"][1], abs=1e-6)


def test_clearance_with_cad_parts_follows_the_rocker(server, synthetic_step):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, cad = call(base, "/api/cad/load", {"step": synthetic_step})
    _, items = call(base, "/api/clearance/items", {"corner": "FL"})
    rocker = next(p for p in items["pairs"] if p[0].startswith("cad:"))
    _, c0 = call(base, "/api/clearance", {"corner": "FL", "bump": 0.0, "rack": 0.0, "pairs": [rocker]})
    _, c1 = call(base, "/api/clearance", {"corner": "FL", "bump": 25.0, "rack": 0.0, "pairs": [rocker]})
    assert c0["pairs"][0]["now"]["mm"] != pytest.approx(c1["pairs"][0]["now"]["mm"], abs=1e-3)   # the rocker moves


def test_mesh_mesh_equals_brute_force():
    from suspkin.clearance.geometry import _point_triangles, _segments_segments
    rng = np.random.default_rng(7)
    for _ in range(4):
        A = rng.normal(size=(25, 3, 3)) * 20
        B = rng.normal(size=(25, 3, 3)) * 20 + [70.0, 5.0, 0.0]
        best = np.inf
        for a in A.reshape(-1, 3):
            best = min(best, np.sqrt(_point_triangles(a, B)[0].min()))
        for b in B.reshape(-1, 3):
            best = min(best, np.sqrt(_point_triangles(b, A)[0].min()))
        for t in A:
            for i, j in ((0, 1), (1, 2), (2, 0)):
                for k, l in ((0, 1), (1, 2), (2, 0)):
                    best = min(best, np.sqrt(_segments_segments(t[i], t[j], B[:, k], B[:, l])[0].min()))
        d, pa, pb = visuals.mesh_mesh(A, B)
        assert d == pytest.approx(best, abs=1e-9) and np.linalg.norm(pa - pb) == pytest.approx(d, abs=1e-9)


# ----------------------------------------------------------------------------------------------- forces

def test_forces_equal_corner_loads(server):
    from suspkin.forces.cases import LoadCase, axle_from_file, tyre_loads, vehicle_from
    from suspkin.forces.structure import TorqueReaction, corner_loads
    base, app = server
    call(base, "/api/open", {"example": "ulm019"})
    _, cases = call(base, "/api/forces/cases")
    assert [c["label"] for c in cases["cases"]] == ["Braking", "Cornering", "Bump", "Combined"]
    comb = cases["cases"][3]
    code, f = call(base, "/api/forces", {"case": comb, "poses": {"FL": {"bump": 10.0, "rack": 0.0}}})
    assert code == 200 and f["ok"], f
    s: Session = app.session
    axles = {ax: axle_from_file(s.edited(ax)) for ax in ("front", "rear")}
    v = vehicle_from({}, axles, require_mu=False)
    corners = {cid: (an, sd) for an, a in axles.items() for cid, sd in a.corners.items()}
    tl = tyre_loads(v, LoadCase("c", ax_g=comb["ax_g"], ay_g=comb["ay_g"], vertical_g=comb["vertical_g"]), corners)
    fl = next(cid for cid, (an, sd) in corners.items() if an == "front" and sd == "left")
    q, _ = visuals._template_q(s, "FL", 10.0, 0.0)
    ref = corner_loads(axles["front"].model, q, tl[fl].load, side="left", cad=axles["front"].cad,
                       reaction=TorqueReaction("outboard", "outboard"))
    got = {m["name"]: m["axial_N"] for m in f["corners"]["FL"]["members"]}
    for m in ref.members:
        assert got[m.name] == pytest.approx(m.axial_N, abs=1e-3)
    assert f["case"]["ax_g"] == comb["ax_g"] and "mass_kg" in f["vehicle_sources"]


def test_forces_name_a_missing_vehicle_value(server, monkeypatch):
    base, app = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    from suspkin.forces import cases as C
    real = C.vehicle_from

    def strict(given, axles, require_mu=True):      # a car whose files do not give the mass
        if "mass_kg" not in given:
            raise C.LoadCaseError("vehicle value 'mass_kg' is not in the cases file, the Setup sheet or derivable")
        return real(given, axles, require_mu)
    monkeypatch.setattr(C, "vehicle_from", strict)
    out = visuals.forces(app.session, {"name": "braking", "ax_g": -1.5})
    assert not out["ok"] and out["missing"] == ["mass_kg"] and "mass_kg" in out["message"]
    out = visuals.forces(app.session, {"name": "braking", "ax_g": -1.5}, {"mass_kg": 280.0})
    assert out["ok"] and out["vehicle"]["mass_kg"] == 280.0


# ----------------------------------------------------------------------------------------------- robustness

def test_non_finite_numbers_are_refused_everywhere(server):
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    req = urllib.request.Request(base + "/api/solve", data=b'{"corner": "FL", "bump": NaN}', method="POST")
    req.add_header("X-Suspkin-Token", TOKEN)
    try:
        urllib.request.urlopen(req, timeout=30)
        raise AssertionError("NaN accepted")
    except urllib.error.HTTPError as e:
        assert e.code == 400 and "finite" in json.loads(e.read())["error"]
    for body in ({"deflection_mm": 1e9}, {"deflection_mm": 0.0}, {"deflection_mm": -1}):
        code, out = call(base, "/api/cad/load", body)
        assert code == 400 and "deflection_mm" in out["error"]
    code, out = call(base, "/api/clearance", {"corner": "FL", "bump": 0, "rack": 0, "sweep": {"bump": [-25, 25, 1e-4]}})
    assert code == 400 and "step" in out["error"]
    code, out = call(base, "/api/cad/load", {"rules": {"*": "FL:nothing"}, "step": "x.step"})
    assert code == 400
    assert call(base, "/api/health")[0] == 200


def test_a_hanging_tessellation_is_stopped_and_the_engine_keeps_answering(server, synthetic_step, monkeypatch):
    base, _ = server
    monkeypatch.setenv("SUSPKIN_TEST_TESSELLATE_HANG", "1")
    monkeypatch.setenv("SUSPKIN_CAD_TIMEOUT_S", "4")
    import threading
    import time
    call(base, "/api/open", {"example": "generic_fs_car"})
    res = {}
    t = threading.Thread(target=lambda: res.update(r=call(base, "/api/cad/load", {"step": synthetic_step,
                                                                                 "deflection_mm": 0.77})))
    t.start()
    time.sleep(1.0)
    t0 = time.perf_counter()
    assert call(base, "/api/health")[0] == 200          # answered during the tessellation
    assert time.perf_counter() - t0 < 2.0
    t.join(60)
    code, out = res["r"]
    assert code == 400 and "did not finish" in out["error"]


def test_relative_step_resolves_against_the_project_folder(server):
    pytest.importorskip("OCP")
    base, _ = server
    call(base, "/api/open", {"example": "generic_fs_car_cad"})
    code, cad = call(base, "/api/cad/load", {"step": "car.step"})
    assert code == 200 and len(cad["parts"]) == 33


def test_a_broken_cache_file_is_rebuilt_and_the_cache_is_private(tmp_path, monkeypatch, synthetic_step):
    monkeypatch.setenv("SUSPKIN_CACHE", str(tmp_path / "c"))
    a = visuals.tessellate(synthetic_step, 0.9)
    files = list((tmp_path / "c").glob("*.npz"))
    assert len(files) == 1 and not a["cached"]
    if os.name != "nt":                                     # Windows has no POSIX mode bits
        assert (os.stat(tmp_path / "c").st_mode & 0o777) == 0o700 and (os.stat(files[0]).st_mode & 0o777) == 0o600
    data = files[0].read_bytes()
    files[0].write_bytes(data[: len(data) // 3])                   # truncated, as after a killed first load
    b = visuals.tessellate(synthetic_step, 0.9)
    assert not b["cached"] and len(b["triangles"]) == len(a["triangles"])
    assert visuals.tessellate(synthetic_step, 0.9)["cached"]
    assert not list((tmp_path / "c").glob(".tess-*"))              # no temporary file left behind


def test_vehicle_pose_carries_the_front_and_side_view_outputs(server):
    from suspkin.outputs.instant import svic
    base, app = server
    call(base, "/api/open", {"example": "generic_fs_car"})
    _, v0 = call(base, "/api/vehicle", {"roll": 0.0, "rack": 0.0})
    _, fl = call(base, "/api/solve", {"corner": "FL", "bump": 0.0, "rack": 0.0})
    for k in ("fvic_y_mm", "fvic_z_mm", "svic_x_mm", "svic_z_mm", "anti_braking_full_share_pct", "krc_z_mm"):
        assert v0["corners"]["FL"]["readouts"][k] == pytest.approx(fl["readouts"][k], abs=1e-6), k
    assert v0["corners"]["FR"]["readouts"]["fvic_y_mm"] == pytest.approx(-fl["readouts"]["fvic_y_mm"], abs=1e-6)
    _, v = call(base, "/api/vehicle", {"roll": 2.0, "rack": 0.0})
    r = v["corners"]["FL"]["readouts"]
    assert r["ic_frame_vehicle"] == 1.0 and r["krc_z_mm"] == v["axles"]["front"]["krc_z_mm"]
    assert abs(r["krc_y_mm"]) > 10.0                               # the roll centre moves sideways in roll
    assert r["fvic_y_mm"] != pytest.approx(fl["readouts"]["fvic_y_mm"], abs=1.0)


def test_tessellation_works_without_posix_mode_bits(tmp_path, monkeypatch, synthetic_step):
    """Windows has no os.fchmod: the tessellation cache must still be written (the desktop app's STEP import failed)."""
    monkeypatch.delattr(os, "fchmod", raising=False)
    out = tmp_path / "t.npz"
    visuals._tessellate_to(str(synthetic_step), None, 0.5, str(out))
    assert out.is_file() and out.stat().st_size > 0
