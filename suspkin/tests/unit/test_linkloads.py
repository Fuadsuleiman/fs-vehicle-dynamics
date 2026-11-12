"""Link loads over a simulation run (suspkin.dynamics.linkloads): the influence grid against the engine's solver,
the run's checks, the peak table, the FEA and rainflow exports, the store and the server routes."""
import csv
import io

import numpy as np
import pytest

from suspkin.dynamics import linkloads as LL
from suspkin.dynamics.validation import BASELINE

ROOT = BASELINE.parents[4]


@pytest.fixture(scope="module")
def bump(tmp_path_factory):
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.sweep import run_one
    store = tmp_path_factory.mktemp("runs")
    s = load_setup(BASELINE).with_values({"arb.front.at_bar_Nm_per_deg": 200.0})
    out = run_one(s.raw, str(s.base_dir), {"kind": "bump", "height_mm": 30, "speed": 12}, store=str(store))
    return store, out


@pytest.fixture(scope="module")
def ctx():
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.setup import load_setup
    car = build_car(load_setup(BASELINE).with_values({"arb.front.at_bar_Nm_per_deg": 200.0}))
    return LL.LoadsContext.for_car(car)


@pytest.mark.parametrize("side", ["left", "right"])
def test_grid_node_equals_the_engine_solver(ctx, side):
    """At a node the influence matrix times a load is exactly corner_loads with that load (members, pickups)."""
    from suspkin.arb.loads import drop_link_point_load
    from suspkin.forces.structure import PatchLoad, PointLoad, corner_loads
    ac = ctx.axles["front"]
    inf, m = ac.inf, ac.model
    j, i = len(inf.rack) // 2 + 2, len(inf.s) // 2 + 3
    q = inf.q[j, i]
    F = np.array([300.0, -1800.0, 2400.0])
    M = np.array([40.0, -15.0, 25.0])                                   # N·m about the wheel centre
    Farb = 400.0 * inf.lever_u[j, i]                                    # a drop-link force along the link
    sgn = np.array([1.0, -1.0, 1.0]) if side == "right" else np.ones(3)
    from suspkin.arb.kinematics import lever_state
    ls = lever_state(ac.spec_geo, m, q)
    pl = PointLoad("ARB_D", "rocker", sgn * ls.D, sgn * Farb, "arb_drop_link", 400.0, sgn * ls.L, "ARB_B",
                   sgn * ac.spec_geo.bearing, -sgn * Farb, "bearing")
    Ms = -sgn * M if side == "right" else M
    ref = corner_loads(m, q, PatchLoad((0, 0, 0), tuple(Ms * 1e3), body_force=tuple(sgn * F)), side=side,
                       kappa_design=1e9, point_loads=[pl])
    y = inf.Y[j, i] @ np.r_[F, M, Farb]
    for k, name in enumerate(inf.members):
        if name == "arb_drop_link":
            assert y[k] == pytest.approx(400.0, rel=1e-9)
            continue
        assert y[k] == pytest.approx(ref.member(name).axial_N, rel=1e-9, abs=1e-6)
    for pk in ref.pickups["truss"]:
        v = y[inf.row("pickup", pk.point)] * sgn
        assert v == pytest.approx(pk.force_N, rel=1e-9, abs=1e-6)


def test_a_run_stores_loads_that_close(bump):
    store, out = bump
    assert out["loads"]["status"] == "ok"
    doc, arr = LL.load_loads(store, out["id"])
    c = doc["checks"]
    assert c["upright_force_residual_max"] < 1e-9 and c["upright_moment_residual_max"] < 1e-4
    assert c["spring_closure_error_max"] < 2e-3 and c["interp_error_max"] < 2e-3
    assert c["exact_equilibrium_residual_max"] < 1e-9 and c["samples_outside_grid"] == 0
    for cn in LL.CORNERS:
        for m in ("lower_wishbone_front_leg", "upper_wishbone_rear_leg", "pushrod", "spring_damper"):
            assert f"link_{m}_{cn}" in arr
        assert f"pickup_LF_{cn}" in arr and f"rocker_pivot_{cn}" in arr
    assert "link_tie_rod_FL" in arr and "link_toe_link_RL" in arr and "link_arb_drop_link_FR" in arr
    # the single-wheel bump loads the left wheels hardest: the front-left pushrod peak is there and is large
    pk = {p["channel"]: p for p in doc["peaks"]}
    pr = pk["link_pushrod_FL"]["compression"]
    assert pr["exact"] and pr["value_N"] < -1500 and 1.5 < pr["t"] < 3.5 and "bump" in pr["load_case"]
    # a symmetric instant (before the bump): left and right agree
    k = 20
    for m in ("lower_wishbone_rear_leg", "pushrod", "tie_rod"):
        a, b = arr[f"link_{m}_FL"][k], arr[f"link_{m}_FR"][k]
        assert a == pytest.approx(b, rel=2e-3, abs=1.0)


def test_exports_in_the_loads_csv_format(bump):
    store, out = bump
    doc, _ = LL.load_loads(store, out["id"])
    text = LL.export_text(store, out["id"], "fea")
    rows = list(csv.DictReader(io.StringIO("\n".join(r for r in text.splitlines() if not r.startswith("#")))))
    from suspkin.forces.cases import CSV_COLUMNS
    assert list(rows[0]) == CSV_COLUMNS
    cases = {r["case"] for r in rows}
    assert cases == {i["name"] for i in doc["instants"]} and 1 <= len(cases) <= 8
    for cname in cases:
        assert {r["corner"] for r in rows if r["case"] == cname} == set(LL.CORNERS)
    assert {r["pose_source"] for r in rows} == {"dynamic"} and {r["status"] for r in rows} == {"OK"}
    assert {"member", "joint", "pickup"} <= {r["record"] for r in rows}
    rf = LL.export_text(store, out["id"], "rainflow")
    rr = list(csv.DictReader(io.StringIO("\n".join(r for r in rf.splitlines() if not r.startswith("#")))))
    tot = sum(float(r["cycles"]) for r in rr if r["corner"] == "FL" and r["member"] == "pushrod")
    assert tot == pytest.approx(doc["rainflow"]["link_pushrod_FL"]["total_cycles"])
    with pytest.raises(ValueError):
        LL.export_text(store, out["id"], "pdf")


def test_server_routes(bump, monkeypatch):
    from suspkin.server.session import SessionError
    from suspkin.server.sim import SimSession, route
    store, out = bump
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(store))
    sim = SimSession()
    d = route(sim, "POST", "/api/sim/loads", {"id": out["id"]})
    assert d["available"] and d["peaks"] and d["series"][0]["label"]
    assert d["member_ends"]["pushrod"] == ["PO", "PI"]
    ch = route(sim, "POST", "/api/sim/loads/channels", {"id": out["id"], "channels": ["link_pushrod_FL"], "step": 2})
    assert len(ch["t"]) == len(ch["channels"]["link_pushrod_FL"])
    ex = route(sim, "POST", "/api/sim/loads/export", {"id": out["id"], "kind": "rainflow"})
    assert ex["filename"].endswith("rainflow.csv") and "ASTM E1049" in ex["text"]
    with pytest.raises(SessionError):
        route(sim, "POST", "/api/sim/loads/channels", {"id": out["id"], "channels": ["nope"]})
    with pytest.raises(SessionError):
        route(sim, "POST", "/api/sim/loads/channels", {"id": "../x"})


def test_other_topologies_are_refused_by_name():
    from suspkin.model.corner import build_corner
    from suspkin.model.hardpoints import load_hardpoints
    hf = load_hardpoints(ROOT / "data" / "examples" / "macpherson_blundell_2_3_2.yaml")
    m = build_corner(next(iter(hf.corners.values())))
    with pytest.raises(LL.LinkLoadsUnavailable, match="macpherson"):
        LL._topology_check(m)
