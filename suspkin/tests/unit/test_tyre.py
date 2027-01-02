"""MF 5.2 tyre: the .tir reader and the Magic Formula against hand-derived values and published properties
(Pacejka 2006 §4.3.2). Only the invented synthetic tyre is used."""
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest

from suspkin.tyre import SYNTHETIC_TYRE, TyreFileError, UnsupportedTyreModel, load_tir, load_tyre, parse_tir
from suspkin.tyre.mf52 import inclination_from_camber

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def tyre():
    return load_tyre(SYNTHETIC_TYRE)


def _text():
    return SYNTHETIC_TYRE.read_text(encoding="utf-8")


# ------------------------------------------------------------------ reader

def test_reads_the_synthetic_tyre(tyre):
    assert tyre.tir.tyre_model == "MF52"
    assert tyre.R0 == pytest.approx(0.240) and tyre.Fz0 == pytest.approx(1000.0)
    assert tyre.Cz == pytest.approx(105000.0)
    assert tyre.tir.use_mode == 14 and tyre.side == "LEFT"
    assert "SYNTHETIC" in " ".join(tyre.tir.header_comments)


def test_trailing_comments_tables_and_quotes():
    t = parse_tir("[MODEL]\nPROPERTY_FILE_FORMAT = 'PAC2002' $ the PAC2002 key set\nFITTYP = 6\n"
                  "[DIMENSION]\nUNLOADED_RADIUS = +2.500e-001  $typarr( 7)\n[SHAPE]\n{radial width}\n 1.0 0.0\n 1.0 0.4\n"
                  "[VERTICAL]\nFNOMIN = 1.0D+03\n[LATERAL_COEFFICIENTS]\nPCY1 = 1.3\nPDY1 = 1.0\nPKY1 = -20\n")
    assert t.tyre_model == "MF52"
    assert t.num("UNLOADED_RADIUS") == pytest.approx(0.25) and t.num("FNOMIN") == pytest.approx(1000.0)
    assert t.tables["SHAPE"] == [[1.0, 0.0], [1.0, 0.4]]
    # keys a PAC2002 file leaves out take the neutral MF5.2 values
    from suspkin.tyre.mf52 import MF52Tyre
    m = MF52Tyre(t)
    assert m.PHY3 == 0.0 and m.LMUY == 1.0 and m.PCX1 == 1.0


def test_mm_units_are_converted():
    t = parse_tir("[UNITS]\nLENGTH = 'mm'\n[MODEL]\nFITTYP = 5\n[DIMENSION]\nUNLOADED_RADIUS = 240\n"
                  "[VERTICAL]\nFNOMIN = 1000\nVERTICAL_STIFFNESS = 105\n[LATERAL_COEFFICIENTS]\nPCY1 = 1.3\nPDY1 = 1\n"
                  "PKY1 = -20\n")
    assert t.num("UNLOADED_RADIUS") == pytest.approx(0.24) and t.num("VERTICAL_STIFFNESS") == pytest.approx(105000)


def test_refuses_mf61_unless_allowed():
    txt = _text().replace("PROPERTY_FILE_FORMAT      = 'MF_05'", "PROPERTY_FILE_FORMAT      = 'MF_61'") \
        .replace("FITTYP                    = 5", "FITTYP                    = 61")
    with pytest.raises(UnsupportedTyreModel, match="MF 6"):
        parse_tir(txt)
    t = parse_tir(txt, allow_mf6=True)
    assert t.tyre_model == "MF6_AS_MF52" and any("pressure" in w for w in t.warnings)


@pytest.mark.parametrize("fmt", ["PAC89", "PAC94", "FIALA", "FTIRE"])
def test_refuses_other_models(fmt):
    txt = _text().replace("'MF_05'", f"'{fmt}'").replace("FITTYP                    = 5", "FITTYP = 2")
    with pytest.raises(UnsupportedTyreModel, match="unsupported tyre model"):
        parse_tir(txt)


def test_bad_files_are_errors(tmp_path):
    with pytest.raises(TyreFileError):
        load_tir(tmp_path / "missing.tir")
    with pytest.raises(TyreFileError, match="FNOMIN"):
        parse_tir("[MODEL]\nFITTYP = 5\n[DIMENSION]\nUNLOADED_RADIUS = 0.2\n")
    with pytest.raises(TyreFileError, match="LENGTH"):
        parse_tir("[UNITS]\nLENGTH = 'inch'\n")


# ------------------------------------------------------------------ hand-derived values (Fz = FNOMIN, γ = 0: dfz = 0)

def test_pure_lateral_hand_value(tyre):
    # Ky = PKY1 Fz0 sin(2 atan(1/PKY2)) = -28·1000·sin(2 atan(1/1.8)) = -23773.58 N/rad
    # By = Ky/(Cy Dy) = -23773.58/(1.45·1700) = -9.64446; x = By·0.05
    # Fy = Dy sin(Cy atan(x - Ey(x - atan x))), Ey = PEY1 = -0.8  ->  -1071.805 N
    f = tyre.forces(1000.0, 0.0, 0.05, 0.0)
    assert float(f.Fy) == pytest.approx(-1071.8046, abs=1e-3)
    assert float(f.Ky) == pytest.approx(-23773.585, abs=1e-2)


def test_pure_longitudinal_hand_value(tyre):
    # Kx = PKX1 Fz = 40000 N, Bx = Kx/(Cx Dx) = 40000/(1.6·1700) = 14.70588, Ex = PEX1 = 0.2, κ = 0.05 -> 1424.220 N
    f = tyre.forces(1000.0, 0.05, 0.0, 0.0)
    assert float(f.Fx) == pytest.approx(1424.2198, abs=1e-3)
    assert float(f.Kx) == pytest.approx(40000.0)


def test_pneumatic_trail_at_zero_slip(tyre):
    # t(α→0) = Dt = Fz QDZ1 R0/Fz0 = 0.10·0.240 = 0.024 m: Mz/Fy -> -t for a small α (Mzr = 0 here: QDZ6 = 0)
    a = 1e-4
    f = tyre.forces(1000.0, 0.0, a, 0.0)
    assert float(-f.Mz / f.Fy) == pytest.approx(0.024, rel=1e-3)


# ------------------------------------------------------------------ published properties

def test_odd_symmetry(tyre):
    a = np.linspace(-0.3, 0.3, 61)
    k = np.linspace(-0.3, 0.3, 61)
    for fz in (400.0, 1000.0, 2200.0):
        fy = tyre.forces(fz, 0.0, a, 0.0).Fy
        fx = tyre.forces(fz, k, 0.0, 0.0).Fx
        mz = tyre.forces(fz, 0.0, a, 0.0).Mz
        np.testing.assert_allclose(fy, -fy[::-1], atol=1e-9)
        np.testing.assert_allclose(fx, -fx[::-1], atol=1e-9)
        np.testing.assert_allclose(mz, -mz[::-1], atol=1e-9)


def test_peak_location(tyre):
    # the peak of D sin(C atan(Bα − E(Bα − atan Bα))) is where Bα − E(Bα − atan Bα) = tan(π/(2C))
    from scipy.optimize import brentq
    C, E = 1.45, -0.8
    xp = brentq(lambda x: x - E * (x - math.atan(x)) - math.tan(math.pi / (2 * C)), 0.01, 10.0)
    By = abs(float(tyre.forces(1000.0, 0.0, 0.0, 0.0).Ky)) / (C * 1700.0)
    mu, a_peak = tyre.peak_mu(1000.0)
    assert abs(a_peak) == pytest.approx(xp / By, abs=1e-4)
    assert mu == pytest.approx(1.70, abs=1e-6)


def test_cornering_stiffness_is_bcd(tyre):
    h = 1e-6
    for fz in (1000.0, 600.0, 1800.0):
        f1, f0 = tyre.forces(fz, 0.0, h, 0.0), tyre.forces(fz, 0.0, -h, 0.0)
        slope = float(f1.Fy - f0.Fy) / (2 * h)
        y = tyre.fy0(np.array(fz), np.array(0.0), np.array(0.0))
        assert slope == pytest.approx(float(y["By"] * y["Cy"] * y["Dy"]), rel=1e-6)
        assert slope == pytest.approx(float(y["Ky"]), rel=1e-6)


def test_friction_ellipse_bound(tyre):
    K, A = np.meshgrid(np.linspace(-0.6, 0.6, 121), np.linspace(-0.5, 0.5, 121))
    for fz in (250.0, 1000.0, 2500.0):
        f = tyre.forces(fz, K, A, 0.0)
        r = np.sqrt((f.Fx / (f.mux * fz)) ** 2 + (f.Fy / (f.muy * fz)) ** 2)
        assert r.max() <= 1.01, fz          # MF does not enforce the ellipse; the synthetic fit stays within 1 %
        # combined slip never exceeds the pure-slip force
        assert np.all(np.abs(f.Fx) <= np.abs(tyre.forces(fz, K, 0.0, 0.0).Fx) + 1e-9)
        assert np.all(np.abs(f.Fy) <= np.abs(tyre.forces(fz, 0.0, A, 0.0).Fy) + 1e-9)


def test_load_sensitivity_and_grip_scaling(tyre):
    mus = [tyre.peak_mu(fz)[0] for fz in (500.0, 1000.0, 2000.0)]
    assert mus[0] > mus[1] > mus[2]                 # PDY2 < 0: μ falls with load
    low = tyre.with_scaling(LMUY=0.7, LMUX=0.8)
    assert low.peak_mu()[0] == pytest.approx(0.7 * mus[1], rel=1e-6)
    assert low.peak_mu(direction="x")[0] == pytest.approx(0.8 * tyre.peak_mu(direction="x")[0], rel=1e-6)
    # cornering stiffness is not a grip factor
    assert float(low.forces(1000, 0, 0, 0).Ky) == pytest.approx(float(tyre.forces(1000, 0, 0, 0).Ky))
    with pytest.raises(ValueError):
        tyre.with_scaling(LMUZ=1.0)


def test_camber_thrust_toward_the_lean(tyre):
    # γ < 0: the top leans left (ISO-W): the tyre pushes left (+Fy) at zero slip angle
    f = tyre.forces(1000.0, 0.0, 0.0, math.radians(-2.0))
    assert float(f.Fy) > 0
    # a left wheel with negative camber (top inboard) has γ > 0
    assert inclination_from_camber(math.radians(-2), 1) > 0
    assert inclination_from_camber(math.radians(-2), -1) < 0


def test_self_aligning_and_overturning(tyre):
    f = tyre.forces(1000.0, 0.0, 0.03, 0.0)
    assert float(f.Fy) < 0 and float(f.Mz) > 0       # Mz turns the wheel toward the velocity
    assert float(f.My) < 0                            # rolling resistance opposes forward rolling


def test_relaxation_lengths_and_radius(tyre):
    sk, sa = tyre.relaxation_lengths(1000.0)
    # σκ = Fz PTX1 R0/Fz0 = 0.6·0.24; σα = PTY1 sin(2 atan(1/PTY2)) R0 = 0.9 sin(2 atan 0.5)·0.24
    assert float(sk) == pytest.approx(0.144)
    assert float(sa) == pytest.approx(0.9 * math.sin(2 * math.atan(0.5)) * 0.24)
    re = float(tyre.effective_radius(1000.0))
    assert tyre.R0 - 1000.0 / tyre.Cz < re < tyre.R0


def test_vectorised_over_four_tyres(tyre):
    fz = np.array([700.0, 750.0, 900.0, 950.0])
    f = tyre.forces(fz, np.array([0.02, 0.0, -0.05, 0.1]), np.array([0.01, -0.02, 0.05, 0.0]),
                    np.array([0.0, 0.01, -0.02, 0.03]), 15.0)
    assert f.Fx.shape == (4,) and np.all(np.isfinite(f.Mz))


def test_only_the_synthetic_tyre_is_in_git():
    try:
        out = subprocess.run(["git", "ls-files", "*.tir", "*.TIR", "**/*.tir"], cwd=ROOT, capture_output=True,
                             text=True, check=True, encoding="utf-8").stdout.split()
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("not a git checkout")
    # the two invented tyres, and the one tyre from the open literature (CC BY 4.0, its source in its header)
    assert set(out) <= {"data/tyres/synthetic_generic_fs.tir", "data/tyres/synthetic_generic_fs_mf61.tir",
                        "data/tyres/fs_tyre_harsh_shyrokau_2019.tir"}


def test_a_bundled_tyre_is_invented_or_says_where_it_was_published():
    from suspkin.tyre import load_tir
    files = sorted((ROOT / "data" / "tyres").glob("*.tir"))
    assert len(files) >= 3
    for f in files:
        head = " ".join(load_tir(f, accept_mf61=True).header_comments)
        if f.name.startswith("synthetic_generic_fs"):
            assert "SYNTHETIC" in head and "NOT A REAL TYRE" in head
        else:
            # a real tyre: only with its publication, its licence, and what was changed, in the file itself
            assert "PUBLISHED TYRE" in head and "doi.org" in head and "CC BY 4.0" in head and "What was changed" in head, f.name
