"""Audit (docs/review_audit_mutation.md): every constraint of the natural-coordinate library against finite
differences of its own residual, at random non-solution states.

For each constraint: the Jacobian blocks equal ∂Φ/∂q (central differences), γ equals −d²Φ/dt² along q + t q̇ (second
difference, parameters fixed), ∂Φ/∂p and ∂²Φ/∂p² equal the differences in each parameter, and the link checksum
is the geometric length error. Mutants of the Jacobians (a sign of one block), of γ and of the parameter
derivatives lived because the solver still converges with a slightly wrong Jacobian; these checks pin them."""
import numpy as np
import pytest

from suspkin.solver import constraints as K


class State:
    """A dict-backed state accessor: point keys -> 3-vectors, scalar keys -> floats."""

    def __init__(self, pts, scs):
        self.p, self.s = pts, scs

    def pt(self, key):
        return np.asarray(self.p[key], float)

    def sc(self, key):
        return float(self.s[key])

    def moved(self, key, i, h):
        p = {k: v.copy() for k, v in self.p.items()}
        s = dict(self.s)
        if key in p:
            p[key][i] += h
        else:
            s[key] += h
        return State(p, s)

    def along(self, V, t):
        return State({k: v + t * V.p.get(k, 0.0) for k, v in self.p.items()},
                     {k: v + t * V.s.get(k, 0.0) for k, v in self.s.items()})


RNG = np.random.default_rng(11)
PTS = {k: RNG.normal(scale=150.0, size=3) for k in ("A", "B", "C", "D", "P", "M")}
PTS["U"] = RNG.normal(size=3)
PTS["U"] /= np.linalg.norm(PTS["U"]) * 1.05            # a near-unit vector, off the unit sphere
SCS = {"s": 312.0, "r": -7.5}
VEL = State({k: RNG.normal(size=3) for k in PTS}, {"s": 0.7, "r": -1.3})
X0 = State(PTS, SCS)
PAR = {"L": 233.0, "h": 4.0, "R": 120.0, "c": 0.3, "z": 17.0, "x1": 1.0, "x2": -2.0, "nx": 0.1, "ny": -0.2,
       "nz": 0.97, "d": -40.0, "RL": 228.0}


def constraints():
    e = np.array([0.3, -0.4, 0.86])
    return [
        K.Distance("A", "B", "L"),
        K.MixedDistance("C", "D", "s", 300.0),
        K.PlaneSphere("P", np.array([10.0, -5.0, 3.0]), 2.0 * e, "h", "R"),   # a non-unit axis: normalised
        K.FormL("P", np.array([1.0, 2.0, 3.0]), e / np.linalg.norm(e), "M", np.array([0.4, -1.2, 0.7])),
        K.FormB("P", "A", "B", "C", np.array([0.3, -0.6, 0.002])),
        K.RackPrismatic("D", np.array([5.0, 300.0, 1.0]), np.array([0.0, 2.0, 0.1]), "r"),
        K.PointDriver("A", np.array([0.2, 0.0, 1.0]), "z"),
        K.ScalarDriver("s", "z"),
        K.PointTarget("B", ("x1", "x2"), (0, 2)),
        K.GroundContact("C", "D", ("nx", "ny", "nz"), "d", "RL"),
        K.UnitVector("U"),
        K.Dot(("A", "B"), ("C", "D"), "c", 1e4),
        K.Dot(("U",), ("P", "M"), "c"),
        K.Parallel(("A", "B"), ("C", "D"), (0, 2), 1e4),
        K.Spherical("M", "P"),
        K.PointOnPlane("M", np.array([0.0, 30.0, 0.0]), np.array([0.0, 3.0, 4.0]), "h"),
        K.LinearDriver((("A", [0.5, 0.0, 0.5]), ("B", [0.0, -0.5, 0.5])), "z"),   # list coefficients
    ]


IDS = [type(c).__name__ + str(i) for i, c in enumerate(constraints())]


def _dense(c, X, p):
    out = {}
    for k, blk in c.jacobian(X, p):
        blk = np.asarray(blk, float)
        out[k] = out.get(k, 0.0) + blk
    return out


@pytest.mark.parametrize("c", constraints(), ids=IDS)
def test_jacobian_is_the_derivative_of_the_residual(c):
    J = _dense(c, X0, PAR)
    keys = set(PTS) | set(SCS)
    h = 1e-5
    for k in keys:
        n = 3 if k in PTS else 1
        fd = np.column_stack([(c.residual(X0.moved(k, i, h), PAR) - c.residual(X0.moved(k, i, -h), PAR)) / (2 * h)
                              for i in range(n)])
        got = J.get(k, np.zeros((c.m, n)))
        np.testing.assert_allclose(got, fd, rtol=1e-6, atol=1e-6 * max(1.0, np.abs(fd).max()), err_msg=k)
    assert np.asarray(c.residual(X0, PAR)).shape == (c.m,)


@pytest.mark.parametrize("c", constraints(), ids=IDS)
def test_gamma_is_minus_the_second_time_derivative(c):
    h = 1e-3
    f = lambda t: np.asarray(c.residual(X0.along(VEL, t), PAR), float)   # noqa: E731
    d2 = (f(h) - 2 * f(0.0) + f(-h)) / (h * h)
    if isinstance(c, K.GroundContact):
        g = c.gamma_full(X0, VEL, PAR, {}, {})
    else:
        g = c.gamma_q(X0, VEL)
    np.testing.assert_allclose(g, -d2, rtol=1e-5, atol=1e-6 * max(1.0, np.abs(d2).max()))


@pytest.mark.parametrize("c", constraints(), ids=IDS)
def test_parameter_derivatives(c):
    d1, d2 = c.dphi_dp(X0, PAR), c.d2phi_dp2(X0, PAR)
    assert set(d1) <= set(c.params) and set(d2) <= set(c.params)
    h = 1e-4
    for k in c.params:
        hi, lo = dict(PAR), dict(PAR)
        hi[k] += h
        lo[k] -= h
        rh, r0, rl = c.residual(X0, hi), c.residual(X0, PAR), c.residual(X0, lo)
        fd1 = (rh - rl) / (2 * h)
        fd2 = (rh - 2 * r0 + rl) / (h * h)
        np.testing.assert_allclose(d1.get(k, np.zeros(c.m)), fd1, rtol=1e-6, atol=1e-6, err_msg=k)
        if not isinstance(c, K.GroundContact):        # GroundContact's Φ_pp has cross terms: γ via gamma_full
            np.testing.assert_allclose(d2.get(k, np.zeros(c.m)), fd2, rtol=1e-4, atol=1e-3, err_msg=k)
    # every parameter the rows read is declared (the system builds ν = −Φ_p p′ from ``params``)
    for k in PAR:
        if k in c.params:
            continue
        hi = dict(PAR)
        hi[k] += 1.0
        np.testing.assert_array_equal(c.residual(X0, hi), c.residual(X0, PAR), err_msg=f"{k} read but not declared")


def test_ground_contact_gamma_full_with_moving_parameters():
    """γ = −d²Φ/ds² along (q′, p′) − Φ_p p″: second difference along q + s q′, p + s p′ + ½ s² p″."""
    c = K.GroundContact("C", "D", ("nx", "ny", "nz"), "d", "RL")
    dp = {"nx": 0.01, "ny": 0.02, "nz": -0.003, "d": 0.5, "RL": -0.2}
    ddp = {"nz": 0.004, "RL": 0.3, "d": -0.1}
    h = 1e-3

    def f(t):
        p = {k: v + t * dp.get(k, 0.0) + 0.5 * t * t * ddp.get(k, 0.0) for k, v in PAR.items()}
        return float(c.residual(X0.along(VEL, t), p)[0])

    d2 = (f(h) - 2 * f(0.0) + f(-h)) / (h * h)
    # Φ_q q″ = γ  <=>  d²Φ/ds² = Φ_q q″ + (rest) = 0 with q″ = 0 here, so γ = −(rest) = −d2
    assert float(c.gamma_full(X0, VEL, PAR, dp, ddp)[0]) == pytest.approx(-d2, rel=1e-5)


def test_length_errors_and_row_scales_are_geometric():
    d = np.linalg.norm(PTS["B"] - PTS["A"])
    assert K.Distance("A", "B", "L").length_error(X0, PAR) == pytest.approx(abs(d - 233.0))
    assert K.Distance("A", "B", "L").scale(PAR)[0] == pytest.approx(1 / (2 * 233.0))
    dm = np.linalg.norm(PTS["D"] - PTS["C"])
    assert K.MixedDistance("C", "D", "s", 300.0).length_error(X0, PAR) == pytest.approx(abs(dm - 312.0))
    assert K.MixedDistance("C", "D", "s", -300.0).scale(PAR)[0] == pytest.approx(1 / 600.0)
    ps = K.PlaneSphere("P", np.zeros(3), np.array([0.0, 0.0, 5.0]), "h", "R")
    r = PTS["P"]
    assert ps.length_error(X0, PAR) == pytest.approx(max(abs(np.linalg.norm(r) - 120.0), abs(r[2] - 4.0)))
    np.testing.assert_allclose(ps.scale(PAR), [1.0, 1 / 240.0])
    assert K.Spherical("M", "P").length_error(X0, PAR) == pytest.approx(np.linalg.norm(PTS["M"] - PTS["P"]))
    par = K.Parallel(("A", "B"), ("C", "D"), (0, 1, 2), 50.0)
    assert par.length_error(X0, PAR) == pytest.approx(
        np.linalg.norm(np.cross(PTS["B"] - PTS["A"], PTS["D"] - PTS["C"])) / 50.0)
    assert K.UnitVector("U", L_ref=800.0).scale(PAR)[0] == 400.0
    assert K.Dot(("A", "B"), ("C", "D"), "c", 250.0).scale(PAR)[0] == pytest.approx(1 / 250.0)
    assert K.Dot(("A", "B"), ("C", "D"), "c").scale(PAR)[0] == 1.0       # default: unscaled cosine rows
    # PointOnPlane measures the signed distance along the unit normal whatever the length of the typed normal
    pop = K.PointOnPlane("M", np.array([0.0, 30.0, 0.0]), np.array([0.0, 3.0, 4.0]), "h")
    assert pop.residual(X0, PAR)[0] == pytest.approx((PTS["M"] - [0, 30, 0]) @ np.array([0, 0.6, 0.8]) - 4.0)
    for c in constraints():
        if not isinstance(c, (K.Distance, K.MixedDistance, K.PlaneSphere, K.Spherical, K.Parallel)):
            assert c.length_error(X0, PAR) == 0.0
        assert len(c.scale(PAR)) == c.m


def test_driver_rows_and_their_parameters():
    """The drivers declare their targets (ν = −Φ_p p′ = p′ per unit of p), and are recognised as drivers."""
    for c in constraints():
        if K.is_driver(c):
            for k in c.params:
                if k in ("z", "x1", "x2", "d"):
                    assert -float(np.sum(c.dphi_dp(X0, PAR)[k])) == 1.0
    assert K.ScalarDriver("s", "z").params == ("z",)
    assert K.LinearDriver((("A", [1.0, 0, 0]),), "z").params == ("z",)
    assert K.PointOnPlane("M", np.zeros(3), np.array([0, 0, 1.0]), "h").params == ("h",)
    assert not K.is_driver(K.Distance("A", "B", "L")) and K.is_driver(K.ScalarDriver("s", "z"))


def test_default_labels_name_the_constraint():
    """Redundant rows and failed checks are reported to the user by the constraint's label (s06 redundancy
    report): every constraint gets a non-empty default label naming its kind and its point, and a given label
    is kept."""
    kinds = {"Distance": "distance", "MixedDistance": "mixed distance", "PlaneSphere": "revolute",
             "FormL": "form L", "FormB": "form B", "RackPrismatic": "rack", "PointDriver": "driver",
             "ScalarDriver": "driver", "PointTarget": "point target", "GroundContact": "ground contact",
             "UnitVector": "unit vector", "Dot": "dot", "Parallel": "parallel", "Spherical": "spherical",
             "PointOnPlane": "on plane", "LinearDriver": "driver"}
    for c in constraints():
        assert kinds[type(c).__name__] in c.label, (type(c).__name__, c.label)
    assert K.FormL("P", np.zeros(3), np.array([0, 0, 1.0]), "M", np.zeros(3)).label == "form L P on (M)"
    assert K.RackPrismatic("TRI", np.zeros(3), np.array([0, 1.0, 0]), "rack").label == "rack TRI"
    assert K.PointDriver("WC", np.array([0, 0, 1.0]), "drv_z").label == "driver drv_z"
    assert K.Distance("A", "B", "L", label="tie rod").label == "tie rod"
