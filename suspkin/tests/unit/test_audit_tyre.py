"""Audit (docs/review_audit_mutation.md): the Magic Formula against textbook closed forms and slopes, with an
invented MF 5.2 / 6.1 coefficient set in which *every* coefficient is non-zero, so that no term of the equations
is multiplied away (the shipped synthetic tyre leaves many of them at 0, which let mutants of those terms live).

All expectations are Pacejka's equations evaluated by hand at chosen points, derivatives by central differences,
or the agreement of the two independent transcriptions (numpy ``forces`` and the float closure ``forces4``)."""
import math

import numpy as np
import pytest

from suspkin.tyre import parse_tir, tyre_from_tir
from suspkin.tyre.mf52 import as_dict

# invented coefficients (NOT a real tyre): small, all non-zero, physically signed (PKY1 < 0, PDY2 < 0 ...)
FULL52 = dict(
    PCX1=1.55, PDX1=1.6, PDX2=-0.08, PDX3=2.0, PEX1=0.3, PEX2=0.1, PEX3=-0.05, PEX4=0.1, PKX1=30.0, PKX2=-2.0,
    PKX3=0.3, PHX1=0.002, PHX2=0.001, PVX1=0.01, PVX2=0.005, RBX1=12.0, RBX2=-9.0, RCX1=1.1, REX1=-0.4, REX2=0.2,
    RHX1=0.004, PTX1=0.6, PTX2=0.2, PTX3=0.3, QSX1=0.01, QSX2=0.6, QSX3=0.05,
    PCY1=1.4, PDY1=1.7, PDY2=-0.1, PDY3=3.0, PEY1=-0.6, PEY2=-0.3, PEY3=0.2, PEY4=-2.0, PKY1=-25.0, PKY2=1.9,
    PKY3=0.4, PHY1=0.003, PHY2=0.001, PHY3=0.05, PVY1=0.02, PVY2=0.01, PVY3=-0.3, PVY4=0.2, RBY1=10.0, RBY2=7.0,
    RBY3=0.01, RCY1=1.05, REY1=0.1, REY2=0.05, RHY1=0.01, RHY2=0.005, RVY1=0.05, RVY2=0.02, RVY3=-0.1,
    RVY4=20.0, RVY5=1.9, RVY6=8.0, PTY1=1.8, PTY2=2.2, QSY1=0.012, QSY2=0.01, QSY3=0.002, QSY4=0.001,
    QBZ1=9.0, QBZ2=-1.0, QBZ3=0.5, QBZ4=0.2, QBZ5=-0.3, QBZ9=12.0, QBZ10=0.2, QCZ1=1.2, QDZ1=0.09, QDZ2=-0.01,
    QDZ3=0.5, QDZ4=-3.0, QDZ6=0.004, QDZ7=-0.002, QDZ8=-0.1, QDZ9=0.02, QEZ1=-1.5, QEZ2=0.3, QEZ3=0.1, QEZ4=0.3,
    QEZ5=-0.5, QHZ1=0.002, QHZ2=-0.001, QHZ3=0.1, QHZ4=-0.05, SSZ1=0.02, SSZ2=-0.01, SSZ3=0.3, SSZ4=-0.1,
)
#: the extra MF 6.1 terms (pressure, the 6.1 camber and Mx terms), invented too
EXTRA61 = dict(
    PPX1=-0.4, PPX2=0.3, PPX3=-0.1, PPX4=0.1, PPY1=-0.5, PPY2=0.6, PPY3=-0.1, PPY4=0.05, PPY5=0.2, PPZ1=0.3,
    PPZ2=-0.2, PPMX1=0.4, PKY4=2.0, PKY5=0.3, PKY6=-0.8, PKY7=-0.3, PEY5=-1.0, RBX3=5.0, RBY4=3.0, QBZ6=0.2,
    QDZ10=0.02, QDZ11=-0.01, QSX4=0.05, QSX5=1.2, QSX6=0.8, QSX7=0.3, QSX8=-0.2, QSX9=0.4, QSX10=0.03, QSX11=0.5,
    QSY5=0.002, QSY6=-0.001, QSY7=0.9, QSY8=-0.4, PFZ1=0.7, PCFX1=0.2, PCFY1=-0.3,
)
FZ0, R0, CZ = 1000.0, 0.25, 100000.0


def tir_text(coeffs, fittyp=5, extra=""):
    model = "MF_05" if fittyp == 5 else "MF_61"
    lines = ["[UNITS]", "LENGTH = 'meter'", "FORCE = 'newton'", "ANGLE = 'radians'", "TIME = 'second'",
             "PRESSURE = 'pascal'", "[MODEL]", f"PROPERTY_FILE_FORMAT = '{model}'", f"FITTYP = {fittyp}",
             "TYRESIDE = 'LEFT'", "LONGVL = 16.0", "VXLOW = 1.0", "[DIMENSION]", f"UNLOADED_RADIUS = {R0}",
             "WIDTH = 0.2", "[VERTICAL]", f"FNOMIN = {FZ0}", f"VERTICAL_STIFFNESS = {CZ}", "[COEFFICIENTS]"]
    lines += [f"{k} = {v!r}" for k, v in coeffs.items()]
    return "\n".join(lines) + "\n" + extra


def make52(**over):
    c = dict(FULL52)
    c.update(over)
    return tyre_from_tir(parse_tir(tir_text(c)))


def make61(pressure=None, extra="NOMPRES = 80000.0\nINFLPRES = 80000.0\n", **over):
    c = dict(FULL52)
    c.update(EXTRA61)
    c.update(over)
    return tyre_from_tir(parse_tir(tir_text(c, 61, extra), accept_mf61=True), pressure_Pa=pressure)


@pytest.fixture(scope="module")
def t52():
    return make52()


@pytest.fixture(scope="module")
def t61():
    return make61(pressure=95000.0)


def _grid(n=40, seed=3):
    rng = np.random.default_rng(seed)
    return (rng.uniform(200.0, 2500.0, n), rng.uniform(-0.3, 0.3, n), rng.uniform(-0.25, 0.25, n),
            rng.uniform(-0.06, 0.06, n), rng.uniform(2.0, 30.0, n))


# ------------------------------------------------------------------ the two transcriptions agree term by term

@pytest.mark.parametrize("which", ["52", "61"])
def test_float_closure_matches_numpy_with_every_coefficient_non_zero(t52, t61, which):
    t = t52 if which == "52" else t61
    Fz, k, a, g, v = _grid()
    Fz[:3] = (0.5, 1.0, 3.0)          # light loads too: the closure's unloaded-tyre cut-off is at Fz <= 0 only
    f = t.forces(Fz, k, a, g, v)
    fx, fy, mz, mx, my = t.forces4(Fz, k, a, g, v)
    for name, got, ref in (("Fx", fx, f.Fx), ("Fy", fy, f.Fy), ("Mz", mz, f.Mz), ("Mx", mx, f.Mx), ("My", my, f.My)):
        np.testing.assert_allclose(got, ref, rtol=1e-10, atol=1e-9, err_msg=name)
    # the grip scale of the thermal model multiplies LMUX and LMUY in both
    s = np.full(len(Fz), 0.8)
    fx8, fy8, *_ = t.forces4(Fz, k, a, g, v, s)
    if which == "52":
        ref = t.with_scaling(LMUX=0.8 * t.LMUX, LMUY=0.8 * t.LMUY).forces(Fz, k, a, g, v)
    else:
        ref = t.forces(Fz, k, a, g, v, mu_scale=0.8)
    np.testing.assert_allclose(fx8, ref.Fx, rtol=1e-10, atol=1e-9)
    np.testing.assert_allclose(fy8, ref.Fy, rtol=1e-10, atol=1e-9)
    # an unloaded tyre makes no force in either
    for fz in (0.0, -20.0):
        out = t.forces4(np.array([fz]), np.array([0.1]), np.array([0.1]), np.array([0.02]), np.array([10.0]))
        assert all(float(x[0]) == 0.0 for x in out)
    assert float(t.forces(0.0, 0.1, 0.1).Fx) == 0.0 and float(t.forces(-50.0, 0.1, 0.1).Fy) == 0.0


# ------------------------------------------------------------------ pure slip: closed forms and slopes (MF 5.2)

def test_pure_longitudinal_closed_form_at_a_load_off_nominal(t52):
    """Pacejka (2006) 4.E9-4.E18 by hand at Fz = 1500 N (dfz = 0.5), γ = 0.02, κ = 0.07."""
    c = FULL52
    Fz, kap, gam = 1500.0, 0.07, 0.02
    dfz = 0.5
    shx = c["PHX1"] + c["PHX2"] * dfz
    kx = kap + shx
    mux = (c["PDX1"] + c["PDX2"] * dfz) * (1 - c["PDX3"] * gam ** 2)
    D = mux * Fz
    C = c["PCX1"]
    E = (c["PEX1"] + c["PEX2"] * dfz + c["PEX3"] * dfz ** 2) * (1 - c["PEX4"] * 1.0)
    K = Fz * (c["PKX1"] + c["PKX2"] * dfz) * math.exp(c["PKX3"] * dfz)
    B = K / (C * D)
    sv = Fz * (c["PVX1"] + c["PVX2"] * dfz)
    want = D * math.sin(C * math.atan(B * kx - E * (B * kx - math.atan(B * kx)))) + sv
    f = t52.forces(Fz, kap, 0.0, gam, combined=False)
    assert float(f.Fx) == pytest.approx(want, rel=1e-12)
    assert float(f.Kx) == pytest.approx(K, rel=1e-12) and float(f.mux) == pytest.approx(mux, rel=1e-12)


def test_pure_lateral_closed_form_at_a_load_off_nominal(t52):
    """Pacejka (2006) 4.E19-4.E30 by hand at Fz = 600 N (dfz = −0.4), γ = −0.03, α = −0.06."""
    c = FULL52
    Fz, alp, gam = 600.0, -0.06, -0.03
    dfz = -0.4
    shy = c["PHY1"] + c["PHY2"] * dfz + c["PHY3"] * gam
    ay = alp + shy
    muy = (c["PDY1"] + c["PDY2"] * dfz) * (1 - c["PDY3"] * gam ** 2)
    D = muy * Fz
    C = c["PCY1"]
    E = (c["PEY1"] + c["PEY2"] * dfz) * (1 - (c["PEY3"] + c["PEY4"] * gam) * math.copysign(1.0, ay))
    K = c["PKY1"] * FZ0 * math.sin(2 * math.atan(Fz / (c["PKY2"] * FZ0))) * (1 - c["PKY3"] * abs(gam))
    B = K / (C * D)
    sv = Fz * ((c["PVY1"] + c["PVY2"] * dfz) + (c["PVY3"] + c["PVY4"] * dfz) * gam)
    want = D * math.sin(C * math.atan(B * ay - E * (B * ay - math.atan(B * ay)))) + sv
    f = t52.forces(Fz, 0.0, alp, gam, combined=False)
    assert float(f.Fy) == pytest.approx(want, rel=1e-12)
    assert float(f.Ky) == pytest.approx(K, rel=1e-12) and float(f.muy) == pytest.approx(muy, rel=1e-12)


@pytest.mark.parametrize("Fz", [500.0, 1000.0, 2000.0])
def test_slip_stiffness_is_the_slope_at_the_shifted_origin(t52, Fz):
    """Kx = B C D is dFx0/dκ at κ = −S_Hx, Ky = dFy0/dα at α = −S_Hy (Pacejka 4.E15, 4.E25)."""
    dfz = (Fz - FZ0) / FZ0
    c = FULL52
    h = 1e-7
    k0 = -(c["PHX1"] + c["PHX2"] * dfz)
    fx = lambda k: float(t52.forces(Fz, k, 0.0, 0.0, combined=False).Fx)   # noqa: E731
    assert (fx(k0 + h) - fx(k0 - h)) / (2 * h) == pytest.approx(float(t52.forces(Fz, 0, 0, 0).Kx), rel=1e-6)
    g = 0.02
    a0 = -(c["PHY1"] + c["PHY2"] * dfz + c["PHY3"] * g)
    fy = lambda a: float(t52.forces(Fz, 0.0, a, g, combined=False).Fy)    # noqa: E731
    assert (fy(a0 + h) - fy(a0 - h)) / (2 * h) == pytest.approx(float(t52.forces(Fz, 0, 0, g).Ky), rel=1e-6)


def test_peak_friction_is_D_over_Fz(t52):
    """With the shifts and the vertical offset removed the peak of D sin(C atan(...)) is D: μ = D/Fz."""
    t = make52(PHX1=0.0, PHX2=0.0, PVX1=0.0, PVX2=0.0, PHY1=0.0, PHY2=0.0, PHY3=0.0, PVY1=0.0, PVY2=0.0,
               PVY3=0.0, PVY4=0.0)
    for Fz in (700.0, 1600.0):
        dfz = (Fz - FZ0) / FZ0
        assert t.peak_mu(Fz)[0] == pytest.approx(FULL52["PDY1"] + FULL52["PDY2"] * dfz, rel=1e-6)
        assert t.peak_mu(Fz, direction="x")[0] == pytest.approx(FULL52["PDX1"] + FULL52["PDX2"] * dfz, rel=1e-6)


# ------------------------------------------------------------------ combined slip weights

def test_combined_weights_are_one_at_zero_cross_slip(t52):
    """G_xα(α = 0) = 1 and G_yκ(κ = 0) = 1 by the normalisation (4.E55, 4.E64); S_Vyκ(κ = 0) = 0, so the combined
    forces equal the pure ones along each axis, and fall below them away from it."""
    for Fz in (600.0, 1400.0):
        k = np.linspace(-0.2, 0.2, 9)
        np.testing.assert_allclose(t52.forces(Fz, k, 0.0, 0.01).Fx, t52.forces(Fz, k, 0.0, 0.01, combined=False).Fx,
                                   rtol=1e-12, atol=1e-9)
        a = np.linspace(-0.2, 0.2, 9)
        np.testing.assert_allclose(t52.forces(Fz, 0.0, a, 0.01).Fy, t52.forces(Fz, 0.0, a, 0.01, combined=False).Fy,
                                   rtol=1e-12, atol=1e-9)
        both = t52.forces(Fz, 0.1, 0.1, 0.0)
        assert abs(float(both.Fx)) < abs(float(t52.forces(Fz, 0.1, 0.1, 0.0, combined=False).Fx))


def test_kappa_induced_side_force_closed_form(t52):
    """Combined side force Fy = G_yκ Fy0 + S_Vyκ with S_Vyκ = D_Vyκ sin(RVY5 atan(RVY6 κ)) (4.E58-4.E67), by hand
    at dfz = 0."""
    c = FULL52
    Fz, k, a, g = 1000.0, 0.08, 0.04, 0.01
    pure = float(t52.forces(Fz, k, a, g, combined=False).Fy)
    muy = float(t52.forces(Fz, k, a, g).muy)
    dvyk = muy * Fz * (c["RVY1"] + c["RVY3"] * g) * math.cos(math.atan(c["RVY4"] * a))
    svyk = dvyk * math.sin(c["RVY5"] * math.atan(c["RVY6"] * k))
    shyk, byk, eyk = c["RHY1"], c["RBY1"] * math.cos(math.atan(c["RBY2"] * (a - c["RBY3"]))), c["REY1"]
    G = lambda x: math.cos(c["RCY1"] * math.atan(byk * x - eyk * (byk * x - math.atan(byk * x))))  # noqa: E731
    assert float(t52.forces(Fz, k, a, g).Fy) == pytest.approx(G(k + shyk) / G(shyk) * pure + svyk, rel=1e-12)


def test_combined_longitudinal_weight_closed_form(t52):
    c = FULL52
    Fz, k, a = 1000.0, -0.05, 0.07
    pure = float(t52.forces(Fz, k, a, 0.0, combined=False).Fx)
    bxa = c["RBX1"] * math.cos(math.atan(c["RBX2"] * k))
    exa = c["REX1"]
    G = lambda x: math.cos(c["RCX1"] * math.atan(bxa * x - exa * (bxa * x - math.atan(bxa * x))))  # noqa: E731
    assert float(t52.forces(Fz, k, a, 0.0).Fx) == pytest.approx(G(a + c["RHX1"]) / G(c["RHX1"]) * pure, rel=1e-12)


# ------------------------------------------------------------------ moments

def test_overturning_and_rolling_resistance_closed_forms(t52):
    """Mx = R0 Fz (QSX1 − QSX2 γ + QSX3 Fy/Fz0) and My = −R0 Fz (QSY1 + QSY2 Fx/Fz0 + QSY3|V/Vref| + QSY4(V/Vref)⁴)
    (PAC2002); My changes sign with the rolling direction."""
    c = FULL52
    Fz, k, a, g, V = 1300.0, 0.03, -0.05, 0.02, 20.0
    f = t52.forces(Fz, k, a, g, V)
    assert float(f.Mx) == pytest.approx(R0 * Fz * (c["QSX1"] - c["QSX2"] * g + c["QSX3"] * float(f.Fy) / FZ0))
    v = V / 16.0
    my = -R0 * Fz * (c["QSY1"] + c["QSY2"] * float(f.Fx) / FZ0 + c["QSY3"] * v + c["QSY4"] * v ** 4)
    assert float(f.My) == pytest.approx(my, rel=1e-12)
    assert float(t52.forces(Fz, k, a, g, -V).My) == pytest.approx(
        R0 * Fz * (c["QSY1"] + c["QSY2"] * float(f.Fx) / FZ0 + c["QSY3"] * v + c["QSY4"] * v ** 4), rel=1e-12)


def test_aligning_moment_closed_form_in_pure_side_slip(t52):
    """Mz = −t Fy + Mzr + s Fx at κ = 0 (Fx is then the vertical offset S_Vx only), from 4.E31-4.E49 by hand."""
    c = FULL52
    Fz, a, g = 1000.0, 0.05, 0.0          # dfz = 0, γ = 0: only the base coefficients act
    f = t52.forces(Fz, 0.0, a, g, combined=False)
    Ky = float(f.Ky)
    shy, svy = c["PHY1"], Fz * c["PVY1"]
    At = a + c["QHZ1"]
    Ar = a + shy + svy / Ky
    Bt, Ct = c["QBZ1"], c["QCZ1"]
    Dt = Fz * c["QDZ1"] * R0 / FZ0
    Et = c["QEZ1"] * (1 + c["QEZ4"] * (2 / math.pi) * math.atan(Bt * Ct * At))
    Cy, muy = c["PCY1"], c["PDY1"]
    By = Ky / (Cy * muy * Fz)
    Br = c["QBZ9"] + c["QBZ10"] * By * Cy
    Dr = Fz * c["QDZ6"] * R0
    t = Dt * math.cos(Ct * math.atan(Bt * At - Et * (Bt * At - math.atan(Bt * At)))) * math.cos(a)
    mzr = Dr * math.cos(math.atan(Br * Ar)) * math.cos(a)
    s = R0 * (c["SSZ1"] + c["SSZ2"] * float(f.Fy) / FZ0)
    assert float(f.Mz) == pytest.approx(-t * float(f.Fy) + mzr + s * float(f.Fx), rel=1e-10)


# ------------------------------------------------------------------ radius and relaxation

def test_effective_radius_branches():
    """Without BREFF/DREFF/FREFF R_e is the loaded radius of a linear spring, R0 − Fz/Cz; without a vertical
    stiffness the radius stays R0; with them, the MF 5.2 law R0 − (Fz0/Cz)(D atan(B Fz/Fz0) + F Fz/Fz0)."""
    t = make52()
    assert float(t.effective_radius(800.0)) == pytest.approx(R0 - 800.0 / CZ)
    assert float(t.effective_radius(-5.0)) == pytest.approx(R0)                  # no load, no deflection
    t0 = tyre_from_tir(parse_tir(tir_text(FULL52).replace(f"VERTICAL_STIFFNESS = {CZ}", "")))
    assert float(t0.effective_radius(800.0)) == R0
    tr = tyre_from_tir(parse_tir(tir_text(FULL52, extra="BREFF = 8.0\nDREFF = 0.25\nFREFF = 0.07\n")))
    rd = 800.0 / FZ0
    assert float(tr.effective_radius(800.0)) == pytest.approx(R0 - FZ0 / CZ * (0.25 * math.atan(8.0 * rd)
                                                                                + 0.07 * rd))


def test_relaxation_lengths_closed_form(t52):
    c = FULL52
    Fz, g = 1500.0, 0.03
    dfz = 0.5
    sk, sa = t52.relaxation_lengths(Fz, g)
    assert float(sk) == pytest.approx(Fz * (c["PTX1"] + c["PTX2"] * dfz) * math.exp(-c["PTX3"] * dfz) * R0 / FZ0)
    assert float(sa) == pytest.approx(c["PTY1"] * math.sin(2 * math.atan(Fz / (c["PTY2"] * FZ0)))
                                      * (1 - c["PKY3"] * g) * R0)
    # the 5 mm floors keep an unloaded tyre finite
    sk0, sa0 = t52.relaxation_lengths(0.0)
    assert float(sk0) == 0.005 and float(sa0) == 0.005


def test_mf61_relaxation_from_the_carcass_stiffnesses():
    """An MF 6.1 fit without PTY1/PTX gives σα = |K_yα|/(C_y(1 + PCFY1 dpi)) and σκ = K_xκ/(C_x(1 + PCFX1 dpi))
    (Pacejka 2012 §7.2.2: relaxation length = slip stiffness / carcass stiffness)."""
    extra = "NOMPRES = 80000.0\nLATERAL_STIFFNESS = 90000.0\nLONGITUDINAL_STIFFNESS = 300000.0\n"
    t = make61(pressure=100000.0, extra=extra, PTY1=0.0, PTX1=0.0, PTX2=0.0)
    dpi = (100000.0 - 80000.0) / 80000.0
    Fz = np.array([600.0, 1200.0])
    sk, sa = t.relaxation_lengths(Fz, 0.02)
    f = t.forces(Fz, 0.0, 0.0, 0.02)
    np.testing.assert_allclose(sa, np.abs(f.Ky) / (90000.0 * (1 + EXTRA61["PCFY1"] * dpi)), rtol=1e-12)
    np.testing.assert_allclose(sk, np.abs(f.Kx) / (300000.0 * (1 + EXTRA61["PCFX1"] * dpi)), rtol=1e-12)
    # with a PTX fit the longitudinal length stays the MF 5.2 one
    t2 = make61(pressure=100000.0, extra=extra, PTY1=0.0)
    sk2, sa2 = t2.relaxation_lengths(Fz, 0.02)
    np.testing.assert_allclose(sk2, make52().relaxation_lengths(Fz, 0.02)[0], rtol=1e-12)
    np.testing.assert_allclose(sa2, sa, rtol=1e-12)


# ------------------------------------------------------------------ MF 6.1 pressure and camber terms

def test_mf61_pressure_terms_closed_form(t61):
    """Pacejka (2012) 4.E13, 4.E17, 4.E25: K_xκ ∝ (1 + PPX1 dpi + PPX2 dpi²), μx ∝ (1 + PPX3 dpi + PPX4 dpi²),
    μy ∝ (1 + PPY3 dpi + PPY4 dpi²); C_z ∝ (1 + PFZ1 dpi)."""
    e = EXTRA61
    dpi = (95000.0 - 80000.0) / 80000.0
    nominal = make61(pressure=80000.0)
    Fz = 1000.0
    a, b = t61.forces(Fz, 0.0, 0.0, 0.0), nominal.forces(Fz, 0.0, 0.0, 0.0)
    assert float(a.Kx / b.Kx) == pytest.approx(1 + e["PPX1"] * dpi + e["PPX2"] * dpi ** 2, rel=1e-12)
    assert float(a.mux / b.mux) == pytest.approx(1 + e["PPX3"] * dpi + e["PPX4"] * dpi ** 2, rel=1e-12)
    assert float(a.muy / b.muy) == pytest.approx(1 + e["PPY3"] * dpi + e["PPY4"] * dpi ** 2, rel=1e-12)
    assert t61.Cz == pytest.approx(CZ * (1 + e["PFZ1"] * dpi))
    assert nominal.Cz == pytest.approx(CZ)


def test_mf61_cornering_stiffness_closed_form(t61):
    """K_yα = PKY1 Fz0 (1 + PPY1 dpi)(1 − PKY3|γ|) sin(PKY4 atan(Fz/((PKY2 + PKY5 γ²)(1 + PPY2 dpi) Fz0)))."""
    c, e = FULL52, EXTRA61
    dpi = (95000.0 - 80000.0) / 80000.0
    Fz, g = 1400.0, 0.04
    want = c["PKY1"] * FZ0 * (1 + e["PPY1"] * dpi) * (1 - c["PKY3"] * g) * math.sin(
        e["PKY4"] * math.atan(Fz / ((c["PKY2"] + e["PKY5"] * g * g) * (1 + e["PPY2"] * dpi) * FZ0)))
    assert float(t61.forces(Fz, 0.0, 0.0, g).Ky) == pytest.approx(want, rel=1e-12)


def test_mf61_overturning_moment_closed_form(t61):
    """Pacejka (2012) 4.E69 with every Mx term."""
    c, e = FULL52, EXTRA61
    dpi = (95000.0 - 80000.0) / 80000.0
    Fz, g = 1200.0, 0.03
    f = t61.forces(Fz, 0.02, 0.04, g, 15.0)
    fy = float(f.Fy)
    want = R0 * Fz * (c["QSX1"] - c["QSX2"] * g * (1 + e["PPMX1"] * dpi) + c["QSX3"] * fy / FZ0
                      + e["QSX4"] * math.cos(e["QSX5"] * math.atan((e["QSX6"] * Fz / FZ0) ** 2))
                      * math.sin(e["QSX7"] * g + e["QSX8"] * math.atan(e["QSX9"] * fy / FZ0))
                      + e["QSX10"] * math.atan(e["QSX11"] * Fz / FZ0) * g)
    assert float(f.Mx) == pytest.approx(want, rel=1e-12)


def test_mf61_rolling_resistance_closed_form(t61):
    """Pacejka (2012) 4.E70: My = −R0 Fz0 (QSY1 + QSY2 Fx/Fz0 + QSY3|V/Vr| + QSY4 (V/Vr)⁴ + (QSY5 + QSY6 Fz/Fz0)γ²)
    (Fz/Fz0)^QSY7 (p/p0)^QSY8."""
    c, e = FULL52, EXTRA61
    Fz, g, V = 1200.0, 0.03, 12.0
    f = t61.forces(Fz, 0.02, 0.0, g, V)
    v = V / 16.0
    want = -R0 * FZ0 * (c["QSY1"] + c["QSY2"] * float(f.Fx) / FZ0 + c["QSY3"] * v + c["QSY4"] * v ** 4
                        + (e["QSY5"] + e["QSY6"] * Fz / FZ0) * g * g) * (Fz / FZ0) ** e["QSY7"] \
        * (95000.0 / 80000.0) ** e["QSY8"]
    assert float(f.My) == pytest.approx(want, rel=1e-12)


def test_mf61_slopes_and_symmetry_without_shifts():
    """With every shift, offset and asymmetry term at 0 (QEZ4 is the asymmetric Mz curvature) the 6.1 pure forces
    are odd in the slip and the slip stiffnesses are their slopes at the origin."""
    zero = {k: 0.0 for k in ("PHX1", "PHX2", "PVX1", "PVX2", "PHY1", "PHY2", "PHY3", "PVY1", "PVY2", "PVY3", "PVY4",
                             "PKY6", "PKY7", "PEX4", "PEY3", "PEY4", "RHX1", "RHY1", "RHY2", "RVY1", "RVY2", "RVY3",
                             "QHZ1", "QHZ2", "QHZ3", "QHZ4", "SSZ1", "SSZ2", "SSZ3", "SSZ4", "QDZ6", "QDZ7",
                             "QEZ4")}
    t = make61(pressure=90000.0, **zero)
    s = np.linspace(-0.25, 0.25, 21)
    for Fz in (500.0, 1500.0):
        fx = t.forces(Fz, s, 0.0, 0.0).Fx
        fy = t.forces(Fz, 0.0, s, 0.0).Fy
        mz = t.forces(Fz, 0.0, s, 0.0).Mz
        np.testing.assert_allclose(fx, -fx[::-1], atol=1e-9)
        np.testing.assert_allclose(fy, -fy[::-1], atol=1e-9)
        np.testing.assert_allclose(mz, -mz[::-1], atol=1e-9)
        h = 1e-7
        f0 = t.forces(Fz, 0.0, 0.0, 0.0)
        assert float(t.forces(Fz, h, 0, 0).Fx - t.forces(Fz, -h, 0, 0).Fx) / (2 * h) == pytest.approx(float(f0.Kx),
                                                                                                    rel=1e-6)
        assert float(t.forces(Fz, 0, h, 0).Fy - t.forces(Fz, 0, -h, 0).Fy) / (2 * h) == pytest.approx(float(f0.Ky),
                                                                                                    rel=1e-6)


def test_as_dict_carries_every_channel(t52):
    d = as_dict(t52.forces(1000.0, 0.05, 0.02))
    assert set(d) == {"Fx", "Fy", "Fz", "Mx", "My", "Mz", "mux", "muy", "Kx", "Ky"} and float(d["Fz"]) == 1000.0


def test_file_defaults_for_the_rolling_resistance_reference_speed():
    """A file without LONGVL uses the MF default reference speed 16.7 m/s in My (|V|/V_ref and (V/V_ref)⁴)."""
    txt = tir_text(FULL52).replace("LONGVL = 16.0\n", "")
    t = tyre_from_tir(parse_tir(txt))
    assert t.LONGVL == 16.7
    assert tyre_from_tir(parse_tir(tir_text(FULL52).replace("LONGVL = 16.0", "LONGVL = 0.0"))).LONGVL == 16.7
    c = FULL52
    f = t.forces(1000.0, 0.0, 0.0, 0.0, 25.0)
    v = 25.0 / 16.7
    assert float(f.My) == pytest.approx(-R0 * 1000.0 * (c["QSY1"] + c["QSY2"] * float(f.Fx) / FZ0 + c["QSY3"] * v
                                                       + c["QSY4"] * v ** 4), rel=1e-12)


def _all_scaled(model, seed=5):
    rng = np.random.default_rng(seed)
    keys = model._scaling_keys
    return {k: float(v) for k, v in zip(keys, rng.uniform(0.75, 1.3, len(keys)))}


@pytest.mark.parametrize("which", ["52", "61"])
def test_every_scaling_factor_is_applied_alike_by_both_transcriptions(t52, t61, which):
    """With every λ different from 1 (the shipped tyre and the tests above use 1, which makes λ·x and x/λ
    indistinguishable) the numpy and float forms still agree term by term."""
    t = t52 if which == "52" else t61
    ts = t.with_scaling(**_all_scaled(t))
    Fz, k, a, g, v = _grid(seed=8)
    f = ts.forces(Fz, k, a, g, v)
    fx, fy, mz, mx, my = ts.forces4(Fz, k, a, g, v)
    for name, got, ref in (("Fx", fx, f.Fx), ("Fy", fy, f.Fy), ("Mz", mz, f.Mz), ("Mx", mx, f.Mx), ("My", my, f.My)):
        np.testing.assert_allclose(got, ref, rtol=1e-10, atol=1e-9, err_msg=name)


def test_scaling_factor_meanings():
    """Pacejka's λ factors scale their quantity: LKX, LKY the slip stiffnesses, LMUX, LMUY the friction (and so
    the peak), LTR the pneumatic trail, LMX, LMY the overturning and rolling-resistance moments, LCX the shape
    factor (dFx0/dκ at the origin = B C D stays K_x: only the curve shape changes)."""
    base = make52(PHX1=0.0, PHX2=0.0, PVX1=0.0, PVX2=0.0, PHY1=0.0, PHY2=0.0, PHY3=0.0, PVY1=0.0, PVY2=0.0, PVY3=0.0,
                  PVY4=0.0, QHZ1=0.0, QHZ2=0.0, QHZ3=0.0, QHZ4=0.0, QDZ6=0.0, QDZ7=0.0, QDZ8=0.0, QDZ9=0.0, SSZ1=0.0,
                  SSZ2=0.0, SSZ3=0.0, SSZ4=0.0)
    Fz = 1200.0
    f0 = base.forces(Fz, 0.0, 0.0, 0.0)
    assert float(base.with_scaling(LKX=1.3).forces(Fz, 0, 0, 0).Kx / f0.Kx) == pytest.approx(1.3)
    assert float(base.with_scaling(LKY=0.8).forces(Fz, 0, 0, 0).Ky / f0.Ky) == pytest.approx(0.8)
    assert float(base.with_scaling(LMUX=0.7).forces(Fz, 0, 0, 0).mux / f0.mux) == pytest.approx(0.7)
    assert float(base.with_scaling(LMUY=0.7).forces(Fz, 0, 0, 0).muy / f0.muy) == pytest.approx(0.7)
    a = 1e-5                                            # small slip: Mz/Fy -> −t, the pneumatic trail
    trail = lambda t: float(-t.forces(Fz, 0.0, a, 0.0).Mz / t.forces(Fz, 0.0, a, 0.0).Fy)   # noqa: E731
    assert trail(base.with_scaling(LTR=1.25)) == pytest.approx(1.25 * trail(base), rel=1e-6)
    fa = base.forces(Fz, 0.02, 0.05, 0.03, 12.0)
    assert float(base.with_scaling(LMX=1.2).forces(Fz, 0.02, 0.05, 0.03, 12.0).Mx / fa.Mx) == pytest.approx(1.2)
    assert float(base.with_scaling(LMY=0.9).forces(Fz, 0.02, 0.05, 0.03, 12.0).My / fa.My) == pytest.approx(0.9)
    lc = base.with_scaling(LCX=1.2)
    h = 1e-7
    slope = float(lc.forces(Fz, h, 0, 0, combined=False).Fx - lc.forces(Fz, -h, 0, 0, combined=False).Fx) / (2 * h)
    assert slope == pytest.approx(float(f0.Kx), rel=1e-6)
    assert float(lc.forces(Fz, 0.3, 0, 0).Fx) != pytest.approx(float(base.forces(Fz, 0.3, 0, 0).Fx), rel=1e-3)


def test_linear_verification_tyre():
    """The verification tyre: Fx = C_κ κ, Fy = −C_α α on a loaded tyre and nothing on an unloaded one, no moments,
    a linear-spring rolling radius R0 − Fz/Cz and constant relaxation lengths."""
    from suspkin.tyre.linear import LinearTyre
    t = LinearTyre(C_alpha=31000.0, C_kappa=52000.0, R0=0.25, Cz=120000.0, relax_m=0.2)
    Fz = np.array([900.0, 0.0, 1500.0, -10.0])
    k, a = np.array([0.02, 0.05, -0.03, 0.1]), np.array([-0.01, 0.02, 0.04, 0.1])
    fx, fy, mz, mx, my = t.forces4(Fz, k, a, np.zeros(4), np.full(4, 10.0))
    np.testing.assert_allclose(fx, [52000.0 * 0.02, 0.0, 52000.0 * -0.03, 0.0])
    np.testing.assert_allclose(fy, [-31000.0 * -0.01, 0.0, -31000.0 * 0.04, 0.0])
    assert not mz.any() and not mx.any() and not my.any()
    np.testing.assert_allclose(t.fy0(Fz, a, 0 * a)["Fy0"], fy)
    np.testing.assert_allclose(t.fx0(Fz, k, 0 * k)[0], fx)
    np.testing.assert_allclose(t.effective_radius(Fz), [0.25 - 900.0 / 120000.0, 0.25, 0.25 - 1500.0 / 120000.0, 0.25])
    sk, sa = t.relaxation_lengths(Fz)
    np.testing.assert_allclose(sk, 0.2) and np.testing.assert_allclose(sa, 0.2)
    d = LinearTyre()
    assert (d.C_alpha, d.C_kappa, d.R0, d.Cz, d.Kz, d.relax_m, d.LMUX, d.LMUY) == (20000.0, 40000.0, 0.24, 105000.0,
                                                                                   0.0, 0.15, 1.0, 1.0)
    # no rolling resistance (QSY1 = 0, the model's c_rr fallback) and the MF default low-speed threshold
    assert d.QSY1 == 0.0 and d.VXLOW == 1.0


def test_neutral_shape_factors_when_a_file_leaves_them_out():
    """MF 5.2 neutral values for absent keys: the shape factors C (PCX1, PCY1, QCZ1, RCX1, RCY1) are 1 (a missing
    C must not zero the force), every other coefficient 0 and every λ 1."""
    keep = {k: v for k, v in FULL52.items() if k not in ("PCX1", "PCY1", "QCZ1", "RCX1", "RCY1", "PHX1", "QBZ9")}
    keep["PCY1"] = FULL52["PCY1"]                    # an essential lateral key (the reader checks it)
    t = tyre_from_tir(parse_tir(tir_text(keep)))
    assert (t.PCX1, t.QCZ1, t.RCX1, t.RCY1) == (1.0, 1.0, 1.0, 1.0) and t.PCY1 == FULL52["PCY1"]
    assert t.PHX1 == 0.0 and t.QBZ9 == 0.0 and t.LMUX == 1.0 and t.LKY == 1.0


def test_mf61_pressure_reference_and_range_warning():
    """Without NOMPRES (and without pressure coefficients) the model runs at its own pressure: dpi = 0, the MF 5.2
    limit of the 6.1 equations; pressure coefficients without NOMPRES are refused. A pressure outside
    [PRESMIN, PRESMAX] is warned about, one inside is not, and no range means no warning."""
    t = make61(pressure=None, extra="INFLPRES = 90000.0\n", **{k: 0.0 for k in EXTRA61 if k.startswith("PP")},
               PFZ1=0.0)
    assert t.dpi == 0.0 and t.p == t.p0 == 90000.0
    ref = make61(pressure=80000.0, **{k: 0.0 for k in EXTRA61 if k.startswith("PP")}, PFZ1=0.0)
    f, g = t.forces(1200.0, 0.05, 0.03, 0.01, 12.0), ref.forces(1200.0, 0.05, 0.03, 0.01, 12.0)
    # QSY8 (p/p0)^QSY8 also sees p/p0 = 1 in both
    for k in ("Fx", "Fy", "Mz", "Mx", "My"):
        assert float(getattr(f, k)) == pytest.approx(float(getattr(g, k)), rel=1e-12), k
    with pytest.raises(ValueError, match="NOMPRES"):
        make61(pressure=None, extra="INFLPRES = 90000.0\n")
    rng = "NOMPRES = 80000.0\nPRESMIN = 60000.0\nPRESMAX = 110000.0\n"
    assert make61(pressure=100000.0, extra=rng).pressure_warning == ""
    assert "outside" in make61(pressure=130000.0, extra=rng).pressure_warning
    assert make61(pressure=130000.0).pressure_warning == ""


def test_mf61_without_ptyx_or_carcass_stiffness_keeps_the_mf52_floor():
    """PTY1 = 0 and no LATERAL_STIFFNESS: no carcass route, the MF 5.2 law gives the 5 mm floor."""
    t = make61(pressure=90000.0, PTY1=0.0)
    sk, sa = t.relaxation_lengths(np.array([800.0]))
    assert float(sa[0]) == 0.005


def test_mf61_uncombined_forces_are_the_pure_slip_forces(t61):
    """combined=False: Fx and Fy are the pure-slip forces at each slip (no G weighting, no κ-induced side force)."""
    Fz, k, a, g = 1100.0, 0.06, -0.05, 0.02
    u = t61.forces(Fz, k, a, g, combined=False)
    assert float(u.Fx) == pytest.approx(float(t61.forces(Fz, k, 0.0, g).Fx), rel=1e-12)
    assert float(u.Fy) == pytest.approx(float(t61.fy0(np.array(Fz), np.array(a), np.array(g))["Fy0"]), rel=1e-12)
    assert abs(float(t61.forces(Fz, k, a, g).Fx)) < abs(float(u.Fx))
