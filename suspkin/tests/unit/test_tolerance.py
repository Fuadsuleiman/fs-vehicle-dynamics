"""Tolerance stack-up (s07, intervals per s11): interval algebra, consistency with the s07 sensitivities, exit
gate (d) Monte Carlo against the linear stack-up on ULM019, the inverse allocation, and the CLI."""
import csv
import dataclasses
import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.__main__ import main
from suspkin.design import DesignInputError
from suspkin.model import build_corner, load_hardpoints
from suspkin.sensitivity import hardpoint_sensitivity
from suspkin.tolerance import NONLINEAR_FLAG, allocate, monte_carlo, stack_up, tolerance_spec

ULM_FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")
ULM_REAR = os.path.join(ROOT, "data", "ulm019_rear.yaml")


def _spec(hp, drivers, **over):
    doc = {"schema": "suspkin.tolerance/1", "default": 1.0, "classes": {"cnc": 0.5, "welded": 1.0},
           "points": {"LBJ": "cnc", "UBJ": "cnc", "TRO": "cnc", "WC": "cnc", "TRI": {"x": 1.0, "y": 0.5, "z": 0.5}},
           "outputs": ["toe_deg", "camber_deg", "bump_steer_deg_per_m", "krc_height_mm", "motion_ratio"],
           "travel": {"wheel_centre_z": [-25, 0, 25]}, "monte_carlo": {"n": 400, "seed": 7},
           "allowed": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-25, 25]}, "band": 0.1},
                       {"output": "bump_steer_deg_per_m", "travel": {"wheel_centre_z": [0]}, "band": 2.0}]}
    doc.update(over)
    return tolerance_spec(doc, hp, drivers)


@pytest.fixture(scope="module")
def front():
    hp = load_hardpoints(ULM_FRONT).corners["FL"]
    m = build_corner(hp)
    spec = _spec(hp, m.drivers)
    return hp, spec, stack_up(hp, spec, m.drivers)


def test_spec_tolerances_classes_and_overrides(front):
    hp, spec, _ = front
    t = dict(zip(spec.labels, spec.t))
    assert t["LBJ.x"] == 0.5 and t["LF.z"] == 1.0 and t["TRI.x"] == 1.0 and t["TRI.y"] == 0.5
    assert not any(lab.startswith(("SP.", "CP.")) for lab in spec.labels)    # construction points excluded


def test_interval_algebra(front):
    _, spec, st = front
    W, R = st.worst_case, st.rss
    assert np.allclose(W, np.abs(st.S) @ spec.t) and np.all(W >= R - 1e-15)
    for o in spec.outputs:
        j = st.widest(o)
        sh = st.shares(o, j)
        assert abs(sum(s for _, s, _, _ in sh) - 1.0) < 1e-12 and sh[0][1] >= sh[-1][1]


def test_static_toe_and_camber_are_held_by_construction(front):
    """Design set (s07 'Adjusters'): moving any toleranced point (WC carries SP) keeps the static alignment."""
    _, spec, st = front
    j = spec.travel.index((("wheel_centre_z", 0.0),))
    for o in ("toe_deg", "camber_deg"):
        assert st.worst_case[spec.outputs.index(o), j] < 1e-8


def test_stack_up_uses_the_s07_sensitivities(front):
    """Review phase 2 #9: WC is included, so the stack-up's CARRY rule (WC moves SP and CP) must also be the rule
    of ``hardpoint_sensitivity``. Before the fix it moved WC alone, which tilts the spin axis."""
    hp, spec, st = front
    s = hardpoint_sensitivity(build_corner(hp), ("toe_deg", "bump_steer_deg_per_m"), points=["TRI", "LF", "WC"],
                              wheel_centre_z=25.0)
    j = spec.travel.index((("wheel_centre_z", 25.0),))
    for o in ("toe_deg", "bump_steer_deg_per_m"):
        for p in ("TRI", "LF", "WC"):
            cols = [spec.labels.index(f"{p}.{c}") for c in "xyz"]
            assert np.allclose(st.S[spec.outputs.index(o), j, cols], s.get(o, p), rtol=1e-7, atol=1e-9)


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_gate_d_monte_carlo_confirms_the_linear_stack_up_on_ulm019(axle):
    """s07 Monte Carlo check: N = 400 samples inside the tolerance box, each solved exactly. For every output
    that the flag does not mark, the sample σ equals the linear σ (same uniform sampling) within 4 standard
    errors σ/√(2N), the mean shift is not significant (the flag includes it), and the exact values at the two linear
    worst-case vertices are within NONLINEAR_FLAG of ±W. For every output, the half-difference of the two exact
    vertex values reproduces W to first order (``_vertex_odd_part_error``), and the same check rejects S × 2.
    The motion ratio is the output where the second-order term matters (the rocker links are short): the check
    must flag it."""
    hp = load_hardpoints(ULM_FRONT if axle == "front" else ULM_REAR).corners["FL" if axle == "front" else "RL"]
    m = build_corner(hp)
    spec = _spec(hp, m.drivers, allowed=[])
    st = stack_up(hp, spec, m.drivers)
    mc = monte_carlo(st)
    assert mc.n == 400 and mc.n_failed == 0
    W = st.worst_case
    # review phase 2 #8: the old range check (observed range within W(1 + nonlinearity)) held by the definition of
    # the nonlinearity ratio. This one compares W with exact re-solves and fails when S is wrong:
    err = _vertex_odd_part_error(mc, st)
    assert np.nanmax(np.where(mc.second_order, err, 0.0)) <= 0.05          # cubic remainder, short MR links
    assert np.nanmax(np.where(mc.second_order, 0.0, err)) <= 0.01
    bad = dataclasses.replace(st, S=2.0 * st.S)                             # injected error: S scaled by 2
    assert np.nanmin(np.where(W < 1e-8, np.inf, _vertex_odd_part_error(mc, bad))) > 0.4
    checked = 0
    for i, o in enumerate(spec.outputs):
        for j in range(len(spec.travel)):
            if W[i, j] < 1e-8:                                  # held by construction (static toe, camber)
                continue
            if mc.second_order[i, j]:
                continue
            checked += 1
            assert abs(mc.sample_std[i, j] - mc.linear_std[i, j]) <= 4 * mc.std_standard_error[i, j], (o, j)
            assert abs(mc.mean_shift[i, j]) <= max(0.1 * mc.linear_std[i, j], 3 * mc.mean_standard_error[i, j])
            assert mc.nonlinearity_ratio[i, j] <= NONLINEAR_FLAG
    assert checked >= 9
    k = spec.outputs.index("motion_ratio")
    assert mc.second_order[k].any()                          # second-order effect flagged on MR
    for o in ("toe_deg", "camber_deg", "bump_steer_deg_per_m", "krc_height_mm"):
        assert not mc.second_order[spec.outputs.index(o)].any(), o


def _vertex_odd_part_error(mc, st):
    """|½(y(b⁰ + sign(S)t) − y(b⁰ − sign(S)t)) − W| / W per output and travel point, NaN where W is held at 0.

    The two vertices are exact nonlinear solves (``monte_carlo``). Their half-difference is the odd part of the
    response at the worst-case corner: the linear term Σ|S|t = W plus O(t³), the quadratic term cancels. So it
    reproduces the linear worst case to first order whatever the curvature, and it uses S only through sign(S):
    a wrong magnitude of S (or of W) shows up directly. Measured on ULM019: below 5.4e-4 for toe, camber, bump
    steer and KRC; 3.0e-2 for MR (third-order term of the short rocker links)."""
    W = st.worst_case
    half = 0.5 * (mc.vertex_hi - mc.vertex_lo)
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(W < 1e-8, np.nan, np.abs(half - W) / W)


def test_allocation_meets_the_bands(front):
    hp, spec, st = front
    al = allocate(st)
    assert al.balanced_status == "optimal" and al.usage_given.max() > 1.0        # the given set is too loose
    assert al.usage_balanced.max() <= 1.0 + 1e-6 and abs(al.scale * al.usage_given.max() - 1.0) < 1e-12
    # re-run the stack-up with the balanced per-point tolerances: every band holds
    pts = {p: float(t) for p, t in zip(al.points, al.balanced)}
    spec2 = _spec(hp, st.drivers, points=pts, classes={})
    st2 = stack_up(hp, spec2, st.drivers)
    for o, trav, band in al.rows:
        i = spec2.outputs.index(o)
        j = [k for k in range(len(spec2.travel)) if _lab(spec2.travel[k]) == trav][0]
        assert st2.worst_case[i, j] <= band * (1 + 1e-6)
    # tie-rod and lower-arm points carry bump steer: they get the tightest tolerances
    order = [p for _, p in sorted(zip(al.balanced, al.points))]
    assert set(order[:3]) & {"TRI", "TRO", "LBJ", "LR"}


def _lab(k):
    from suspkin.design import travel_label
    return travel_label(k)


def test_allocation_reports_an_impossible_band(front):
    hp, spec, st = front
    spec.allowed[0].band = 1e-4
    al = allocate(st)
    assert al.balanced is None and al.balanced_status.startswith("infeasible")
    spec.allowed[0].band = 0.1


@pytest.mark.parametrize("over,msg", [({"points": {"LBJ": "steel"}}, "class"), ({"outputs": ["nope"]}, "unknown"),
                                      ({"default": -1}, "positive"), ({"schema": "x"}, "schema"),
                                      ({"points": {"ZZ": 1.0}}, "not in corner"),
                                      # review phase 2: these crashed later (log(0), negative array size)
                                      ({"allocation": {"min": 0.0, "max": 2.0}}, "allocation"),
                                      ({"allocation": {"min": 1.0, "max": 0.5}}, "allocation"),
                                      ({"monte_carlo": {"n": -3}}, "monte_carlo")])
def test_tolerance_file_errors(front, over, msg):
    hp, _, st = front
    with pytest.raises(DesignInputError, match=msg):
        _spec(hp, st.drivers, **over)


def test_cli_tolerance(tmp_path):
    doc = {"schema": "suspkin.tolerance/1", "default": 1.0, "outputs": ["toe_deg", "bump_steer_deg_per_m"],
           "travel": {"wheel_centre_z": [-25, 25]}, "monte_carlo": {"n": 5},
           "allowed": [{"output": "toe_deg", "travel": {"wheel_centre_z": [25]}, "band": 0.1}],
           "assumptions": ["test assumption"]}
    f = tmp_path / "tol.yaml"
    f.write_text(yaml.safe_dump(doc), encoding="utf-8")
    out, cs = tmp_path / "r.md", tmp_path / "r.csv"
    assert main(["tolerance", ULM_FRONT, "--tol", str(f), "--out", str(out), "--csv", str(cs)]) == 0
    md = out.read_text(encoding="utf-8")
    assert "test assumption" in md and "Ranked contributors" in md and "allocation" in md
    rows = list(csv.DictReader(open(cs, encoding="utf-8")))
    assert len(rows) == 2 * 2 * 45 and {"coordinate", "sensitivity_per_mm", "worst_case"} <= set(rows[0])
    f.write_text("schema: wrong\n", encoding="utf-8")
    assert main(["tolerance", ULM_FRONT, "--tol", str(f)]) == 1
