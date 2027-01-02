"""The published Formula Student tyre (``data/tyres/fs_tyre_harsh_shyrokau_2019.tir``; Harsh and Shyrokau, Applied
Sciences 9(24), 5328, 2019, CC BY 4.0): the file holds the article's Appendix A values, the model evaluates them as
the Magic Formula says, and the app tells the user what the tyre is and where it does not fit the car."""
from __future__ import annotations

import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from suspkin.server.http import App
from suspkin.server.session import SessionError
from suspkin.server.sim import thermal_fit
from suspkin.tyre import load_tir, load_tyre
from suspkin.tyre.mf61 import MF61Tyre

ROOT = Path(__file__).resolve().parents[2]
TIR = ROOT / "data" / "tyres" / "fs_tyre_harsh_shyrokau_2019.tir"
EXAMPLE = ROOT / "data" / "examples" / "generic_fs_car"

# the article's Appendix A, typed here a second time from the article (not read from the file under test)
APPENDIX_A = {
    "UNLOADED_RADIUS": 0.17, "WIDTH": 0.2165, "RIM_RADIUS": 0.127, "RIM_WIDTH": 0.225, "ASPECT_RATIO": 0.1986,
    "MASS": 2.825, "IXX": 0.0538, "IYY": 0.1, "BELT_MASS": 2.2, "BELT_IXX": 0.05, "BELT_IYY": 0.08, "GRAVITY": -9.81,
    "FNOMIN": 600, "VERTICAL_STIFFNESS": 95000, "VERTICAL_DAMPING": 50, "BREFF": 8.4, "DREFF": 0.27, "FREFF": 0.07,
    "Q_RE0": 0.9974,
    "PCX1": 1.391, "PDX1": 1.5314, "PDX2": -0.04906, "PEX1": 0.4454, "PEX2": 0.2192, "PEX4": 0.1665, "PKX1": 43.63,
    "PKX2": 4.4735, "PKX3": 0.023027, "PHX1": -0.003839, "PHX2": 0.0044605, "PVX1": 0.04359, "PVX2": 0.007515,
    "RBX1": 10, "RBX2": 6, "RCX1": 1,
    "PCY1": 1.3318, "PDY1": 1.6502, "PDY2": -0.14737, "PEY1": 0.5, "PEY2": -9.1214e-7, "PKY1": -85, "PKY2": 5,
    "PKY4": 1.7923, "PHY1": 0.008, "PVY1": 0.1, "PVY2": -0.001143, "RBY1": 16, "RCY1": 1,
    "QBZ1": 7, "QBZ2": 2, "QCZ1": 1.2, "QDZ1": 0.12, "QDZ2": -0.02, "QEZ1": -2.8, "QEZ2": 3,
    "TY1": -0.25, "TY2": 0.15, "TY3": 0.25, "TY4": -0.1, "TX1": -0.25, "TX2": 0.15, "TX3": 0.25, "TX4": -0.1, "TREF": 50,
}


def test_the_file_holds_the_articles_values_and_nothing_else_of_its_own():
    tf = load_tir(TIR, accept_mf61=True)
    for k, v in APPENDIX_A.items():
        assert tf.params[k] == pytest.approx(v, rel=1e-12, abs=0.0), k
    # what the file adds is the frame a .tir needs, no coefficient: every other number in it is one of these
    added = {"FILE_VERSION", "FITTYP", "USE_MODE", "VXLOW", "LONGVL"}
    extra = {k for k, v in tf.params.items() if isinstance(v, float) and k not in APPENDIX_A} - added
    assert not extra, extra
    assert tf.tyre_model == "MF61" and tf.params["FITTYP"] == 61.0          # the article: 62, see the header
    head = " ".join(tf.header_comments)
    for words in ("Harsh", "Shyrokau", "10.3390/app9245328", "CC BY 4.0", "FITTYP = 62", "No coefficient was changed"):
        assert words in head, words


def test_the_model_gives_what_the_coefficients_say():
    t = load_tyre(TIR)
    assert isinstance(t, MF61Tyre) and t.R0 == pytest.approx(0.17) and t.Cz == pytest.approx(95000.0)
    A = APPENDIX_A
    Fz0 = 600.0
    v = np.array([15.0])

    def fy(Fz: float, a: float) -> float:
        return float(np.ravel(t.forces(np.array([Fz]), np.array([0.0]), np.array([a]), np.array([0.0]), v).Fy)[0])

    def fx(Fz: float, k: float) -> float:
        return float(np.ravel(t.forces(np.array([Fz]), np.array([k]), np.array([0.0]), np.array([0.0]), v).Fx)[0])
    for Fz in (600.0, 1000.0):
        dfz = (Fz - Fz0) / Fz0
        # cornering stiffness: K = PKY1 Fz0 sin(PKY4 atan(Fz / (PKY2 Fz0))) (MF 6.1, no camber, no pressure terms)
        K = A["PKY1"] * Fz0 * math.sin(A["PKY4"] * math.atan(Fz / (A["PKY2"] * Fz0)))
        h = 1e-4
        a0 = -A["PHY1"]                               # the curve's own centre: the horizontal shift SHy = PHY1
        assert (fy(Fz, a0 + h) - fy(Fz, a0 - h)) / (2 * h) == pytest.approx(K, rel=2e-3)
        # peak lateral friction: D = (PDY1 + PDY2 dfz) Fz, shifted by SVy = (PVY1 + PVY2 dfz) Fz
        D = (A["PDY1"] + A["PDY2"] * dfz) * Fz
        sv = (A["PVY1"] + A["PVY2"] * dfz) * Fz
        al = np.radians(np.linspace(-25, 25, 2001))
        f = np.array([fy(Fz, a) for a in al])
        assert f.max() == pytest.approx(D + sv, rel=2e-3) and f.min() == pytest.approx(-D + sv, rel=2e-3)
        # longitudinal: slip stiffness K = Fz (PKX1 + PKX2 dfz) exp(PKX3 dfz), peak (PDX1 + PDX2 dfz) Fz + SVx
        Kx = Fz * (A["PKX1"] + A["PKX2"] * dfz) * math.exp(A["PKX3"] * dfz)
        k0 = -(A["PHX1"] + A["PHX2"] * dfz)             # likewise SHx = PHX1 + PHX2 dfz
        assert (fx(Fz, k0 + h) - fx(Fz, k0 - h)) / (2 * h) == pytest.approx(Kx, rel=2e-3)
        ks = np.linspace(-0.4, 0.4, 1601)
        g = np.array([fx(Fz, k) for k in ks])
        svx = (A["PVX1"] + A["PVX2"] * dfz) * Fz
        assert g.max() == pytest.approx((A["PDX1"] + A["PDX2"] * dfz) * Fz + svx, rel=2e-3)
    # load sensitivity as measured: less friction at the higher load
    assert t.summary()["peak_mu_y"] == pytest.approx(1.7502, abs=2e-3)


def test_the_temperature_fit_becomes_a_grip_curve():
    fit = thermal_fit(load_tir(TIR, accept_mf61=True).params)
    assert fit is not None and fit["TREF_C"] == 50.0 and fit["linear"] == 0.25 and fit["quadratic"] == -0.1
    c = dict((T, f) for T, f in fit["curve"])
    assert c[50.0] == 1.0
    for T in (20.0, 40.0, 70.0, 80.0):
        d = (T - 50.0) / 50.0
        assert c[T] == pytest.approx(1 + 0.25 * d - 0.1 * d * d, abs=1e-4)
    assert max(c) == 80.0 and min(c) == 20.0                    # not beyond what was measured
    assert thermal_fit({"PCY1": 1.3}) is None and thermal_fit({"TY3": 0.2, "TY4": -0.1}) is None


def test_the_app_offers_it_says_whose_it_is_and_warns_about_the_wheel_size(tmp_path, monkeypatch):
    monkeypatch.setenv("SUSPKIN_AUTOSAVE", "0")
    monkeypatch.setenv("SUSPKIN_RECENT", str(tmp_path / "recent.json"))
    car = tmp_path / "car"
    car.mkdir()
    for f in ("front.yaml", "rear.yaml", "project.yaml"):
        shutil.copy(EXAMPLE / f, car / f)
    app = App("t")
    app.route("POST", "/api/open", {"path": str(car / "project.yaml")})
    d0 = app.route("GET", "/api/sim/setup", {})
    names = {t["name"]: t for t in d0["tyres"]}
    assert names["fs_tyre_harsh_shyrokau_2019"]["published"] and not names["fs_tyre_harsh_shyrokau_2019"]["synthetic"]
    assert names["synthetic_generic_fs"]["synthetic"] and "Harsh and Shyrokau" in names["fs_tyre_harsh_shyrokau_2019"]["label"]
    assert not d0["tyre"].get("published") and not [w for w in d0["tyre"]["warnings"] if "loaded radius" in w]

    d = app.route("POST", "/api/sim/tyre", {"bundled": "fs_tyre_harsh_shyrokau_2019"})
    ty = d["tyre"]
    assert "Applied Sciences 9(24), 5328, 2019" in ty["published"] and "CC BY 4.0" in ty["published"]
    assert ":COMMENT:" not in ty["published"]
    # the example car is drawn for a 230 mm wheel: on this small tyre it would sit about 67 mm lower, and the app says so
    w = [x for x in ty["warnings"] if "loaded radius" in x]
    assert len(w) == 1 and "67 mm lower" in w[0] and "230 mm" in w[0]
    # no pressure terms in the fit: no pressure field in the setup, no pressure knob in the lab
    assert not [f for f in d["fields"] if f["key"] == "tyre.pressure_kPa"]
    assert isinstance(d["undo"], int)                                   # loading it is one undo step
    assert ty["thermal_fit"]["curve"][0] == [20.0, 0.814]
    d2 = app.route("POST", "/api/sim/tyre", {"thermal_fit": True})
    assert app.sim.raw["tyre"]["thermal"]["enabled"] is True
    assert app.sim.raw["tyre"]["thermal"]["grip_curve"] == ty["thermal_fit"]["curve"]
    assert next(f for f in d2["fields"] if f["key"] == "tyre.thermal.enabled")["value"] is True
    # the synthetic tyre has no such fit, and an unknown name is refused in words
    app.route("POST", "/api/sim/tyre", {"bundled": "synthetic_generic_fs"})
    with pytest.raises(SessionError, match="no temperature fit"):
        app.route("POST", "/api/sim/tyre", {"thermal_fit": True})
    with pytest.raises(SessionError, match="no bundled tyre"):
        app.route("POST", "/api/sim/tyre", {"bundled": "../../secret"})
