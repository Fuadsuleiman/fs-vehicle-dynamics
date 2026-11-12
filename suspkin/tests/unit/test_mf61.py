"""MF 6.1 tyre (suspkin.tyre.mf61): file selection, the reduction to MF 5.2, pressure terms, the fast path."""
import numpy as np
import pytest

from suspkin.tyre import (SYNTHETIC_TYRE, SYNTHETIC_TYRE_MF61, MF52Tyre, MF61Tyre, UnsupportedTyreModel, load_tir,
                          load_tyre, parse_tir, tyre_from_tir)
from suspkin.dynamics.validation_ext import mf61_pressure_reference


@pytest.fixture(scope="module")
def t61():
    return load_tyre(SYNTHETIC_TYRE_MF61)


def _grid(n=300):
    rng = np.random.default_rng(7)
    return (rng.uniform(150, 3000, n), rng.uniform(-0.4, 0.4, n), rng.uniform(-0.3, 0.3, n),
            rng.uniform(-0.1, 0.1, n), rng.uniform(0.5, 35, n))


def test_fittyp_selects_the_model_and_the_file_is_synthetic(t61):
    assert isinstance(t61, MF61Tyre) and t61.tir.tyre_model == "MF61"
    assert isinstance(load_tyre(SYNTHETIC_TYRE), MF52Tyre) and not isinstance(load_tyre(SYNTHETIC_TYRE), MF61Tyre)
    assert "SYNTHETIC" in " ".join(t61.tir.header_comments) and "NOT A REAL TYRE" in " ".join(t61.tir.header_comments)
    assert t61.p == pytest.approx(83000.0) and t61.dpi == 0.0
    # plain parse_tir still refuses it (the 5.2 class cannot evaluate it); 6.2 stays refused
    with pytest.raises(UnsupportedTyreModel):
        load_tir(SYNTHETIC_TYRE_MF61)
    txt = SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8").replace("FITTYP                    = 61", "FITTYP                    = 62") \
        .replace("'MF_61'", "'MF_62'")
    with pytest.raises(UnsupportedTyreModel):
        parse_tir(txt, accept_mf61=True)


def test_reduces_to_mf52_at_nominal_pressure_with_the_61_terms_neutral():
    txt = SYNTHETIC_TYRE.read_text(encoding="utf-8")
    to61 = lambda s: s.replace("'MF_05'", "'MF_61'").replace("FITTYP                    = 5", "FITTYP                    = 61")  # noqa: E731
    Fz, k, a, g, v = _grid()
    t5, t6 = tyre_from_tir(parse_tir(txt)), tyre_from_tir(parse_tir(to61(txt), accept_mf61=True))
    for x, y in zip(t5.forces4(Fz, k, a, 0 * g, v), t6.forces4(Fz, k, a, 0 * g, v)):
        assert np.max(np.abs(x - y)) < 1e-9
    nc = txt.replace("PHY3                      = 0.06", "PHY3                      = 0.0") \
        .replace("PVY3                      = -0.60", "PVY3                      = 0.0")
    t5, t6 = tyre_from_tir(parse_tir(nc)), tyre_from_tir(parse_tir(to61(nc), accept_mf61=True))
    f5, f6 = t5.forces(Fz, k, a, g, v), t6.forces(Fz, k, a, g, v)
    for q in ("Fx", "Fy", "Mz", "Mx", "My"):
        assert np.max(np.abs(getattr(f5, q) - getattr(f6, q))) < 1e-9
    # PHY3 is not a 6.1 coefficient: reported, not used
    assert any("PHY3" in w for w in tyre_from_tir(parse_tir(to61(txt), accept_mf61=True)).tir.warnings)


@pytest.mark.parametrize("p", [60e3, 83e3, 110e3])
def test_pressure_terms_follow_an_independent_transcription(t61, p):
    c = t61.tir.params
    tp = t61.with_pressure(p)
    for Fz, kappa, alpha, gamma in ((400.0, 0.03, 0.04, 0.0), (1100.0, -0.1, -0.12, 0.04), (2500.0, 0.25, 0.3, -0.06)):
        ref = mf61_pressure_reference(Fz, kappa, alpha, gamma, p, c)
        x = tp.fx0(np.array([Fz]), np.array([kappa]), np.array([gamma]))
        y = tp.fy0(np.array([Fz]), np.array([alpha]), np.array([gamma]))
        assert float(x[0][0]) == pytest.approx(ref["Fx0"], rel=1e-11, abs=1e-9)
        assert float(y["Fy0"][0]) == pytest.approx(ref["Fy0"], rel=1e-11, abs=1e-9)
        assert float(y["Ky"][0]) == pytest.approx(ref["Ky"], rel=1e-11)
        assert float(x[2][0]) == pytest.approx(ref["Kx"], rel=1e-11)


def test_pressure_trends_and_vertical_stiffness(t61):
    lo, hi = t61.with_pressure(60e3), t61.with_pressure(110e3)
    ky = lambda t: abs(float(t.fy0(np.array([1100.0]), np.array([0.0]), np.array([0.0]))["Ky"][0]))  # noqa: E731
    assert ky(lo) < ky(t61) < ky(hi)                         # PPY1, PPY2 > 0 in the synthetic file
    assert lo.peak_mu()[0] > t61.peak_mu()[0] > hi.peak_mu()[0]   # PPY3 < 0
    assert hi.Cz == pytest.approx(110000.0 * (1 + 0.55 * (110 - 83) / 83))
    assert "outside" in t61.with_pressure(150e3).summary()["warnings"][-1]


def test_scalar_fast_path_and_mu_scale_agree_with_numpy(t61):
    Fz, k, a, g, v = _grid()
    for p, s in ((83e3, 1.0), (100e3, 0.85)):
        tp = t61.with_pressure(p)
        f = tp.forces(Fz, k, a, g, v, mu_scale=s)
        got = tp.forces4(Fz, k, a, g, v, np.full(len(Fz), s))
        for q, x in zip(("Fx", "Fy", "Mz", "Mx", "My"), got):
            assert np.max(np.abs(getattr(f, q) - x)) < 1e-9


def test_kpa_units_and_the_relaxation_lengths(t61):
    txt = SYNTHETIC_TYRE_MF61.read_text(encoding="utf-8").replace("PRESSURE                  = 'pascal'",
                                                  "PRESSURE                  = 'kPa'") \
        .replace("INFLPRES                  = 83000.0", "INFLPRES                  = 83.0") \
        .replace("NOMPRES                   = 83000.0", "NOMPRES                   = 83.0") \
        .replace("PRESMIN                   = 55000.0", "PRESMIN                   = 55.0") \
        .replace("PRESMAX                   = 120000.0", "PRESMAX                   = 120.0")
    t = tyre_from_tir(parse_tir(txt, accept_mf61=True))
    assert t.p == pytest.approx(83000.0) and t.pressure_range == pytest.approx((55000.0, 120000.0))
    sk, sa = t61.relaxation_lengths(np.array([1100.0]))
    assert 0.05 < float(sa[0]) < 0.4 and float(sk[0]) > 0.05


def test_the_dynamics_setup_runs_an_mf61_tyre_with_a_pressure():
    from suspkin.dynamics import tracks
    from suspkin.dynamics.build import build_car
    from suspkin.dynamics.driver import OpenLoop
    from suspkin.dynamics.setup import load_setup
    from suspkin.dynamics.simulate import simulate
    from suspkin.dynamics.validation import BASELINE
    s = load_setup(BASELINE).with_values({"tyre.file": str(SYNTHETIC_TYRE_MF61), "tyre.pressure_kPa": 95.0})
    assert s.sources["tyre.pressure_kPa"] == "setup"
    car = build_car(s)
    assert isinstance(car.params.tyre, MF61Tyre) and car.params.tyre.p == pytest.approx(95000.0)
    r = simulate(car, tracks.straight(400, width_m=400, speed=15.0), OpenLoop(car, rack=lambda t: -3.0 if t > 0.3 else 0.0,
                                                                              v_target=15.0), t_max=2.0, stop_on=())
    assert r.status in ("completed", "time_limit") and abs(r.channels["ay"][-1]) > 0.2
    assert load_setup(BASELINE).sources["tyre.pressure_kPa"] == "derived"


def test_the_app_shows_the_pressure_and_thermal_controls_when_relevant(tmp_path, monkeypatch):
    from suspkin.server.sim import SimSession
    monkeypatch.setenv("SUSPKIN_SIM_STORE", str(tmp_path))
    sim = SimSession()
    sim.load_setup(example="generic_fs_car/baseline")
    keys = lambda d: {f["key"] for f in d["fields"]}  # noqa: E731
    d = sim.describe()
    assert "tyre.pressure_kPa" not in keys(d) and "tyre.thermal.enabled" in keys(d)
    assert "tyre.thermal.heat_capacity_J_per_K" not in keys(d)
    d = sim.load_tyre(str(SYNTHETIC_TYRE_MF61))
    assert d["tyre"]["model"] == "MF61" and d["tyre"]["pressure_kPa"] == pytest.approx(83.0)
    assert "tyre.pressure_kPa" in keys(d)
    d = sim.change({"tyre.pressure_kPa": 100.0, "tyre.thermal.enabled": True})
    assert d["tyre"]["pressure_kPa"] == pytest.approx(100.0)
    assert "tyre.thermal.heat_capacity_J_per_K" in keys(d)
