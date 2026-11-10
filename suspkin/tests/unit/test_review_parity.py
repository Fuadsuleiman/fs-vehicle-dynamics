"""Regression tests for the independent parity review (docs/review_parity.md, F1 ... F14). Each test failed before
its fix (docs/build_notes_parity2.md lists the fix commit per finding)."""
from __future__ import annotations

import os

import numpy as np
import pytest
import yaml
from conftest import ROOT

from suspkin.forces.axle_loads import axle_loads
from suspkin.forces.structure import PatchLoad
from suspkin.topology.axle import axle_from_dict, build_axle, solve_axle

EX = os.path.join(ROOT, "data", "examples")


def _doc(name):
    with open(os.path.join(EX, name)) as fh:
        return yaml.safe_load(fh)


# ------------------------------------------------------------------------------------------------ F1

def _hand_free_body(doc, fx, fz, ratio, sigma):
    """The whole live axle (housing, differential, shafts, wheels) as one rigid body at the design pose, written from
    the file's points alone. External loads: each tyre's force at its patch P = WC − R e_z (wheels upright at
    design), the propshaft torque on the pinion, and the four locator and two spring forces along their members.

    Propshaft (hand derivation): forward drive spins the wheels about +y; a forward patch force F_x needs a half-shaft
    torque T = +R F_x on each wheel about +y. The propshaft turns at i times the wheel speed and carries ΣT / i. With
    σ = +1 ("clockwise seen from the front": looking rearward, along −x, the shaft turns clockwise, so its spin vector
    is −x) the shaft delivers that torque along −x into the pinion: the axle gets m = −σ ΣT / i e_x.
    Returns {member: tension N} and m_x."""
    P = {k: np.asarray(v, float) for k, v in doc["points"].items()}
    R = float(doc["wheel"]["loaded_radius"])
    cols, names = [], []
    for lc in doc["topology"]["locators"]:
        a, c = P[lc["axle"]], P[lc["chassis"]]
        u = (c - a) / np.linalg.norm(c - a)                       # unit tension pulls the axle end to the chassis
        cols.append(np.concatenate([u, np.cross(a, u)]))
        names.append(f'{lc["type"]}_{lc["name"]}')
    for sp in doc["topology"]["springs"]:
        a, c = P[sp["axle"]], P[sp["chassis"]]
        u = (c - a) / np.linalg.norm(c - a)
        cols.append(np.concatenate([u, np.cross(a, u)]))
        names.append("spring_" + sp["name"])
    b = np.zeros(6)
    T = 0.0
    for s in ("L", "R"):
        Pp = P[f"WC_{s}"] - np.array([0.0, 0.0, R])
        F = np.array([fx, 0.0, fz])
        b -= np.concatenate([F, np.cross(Pp, F)])
        T += R * fx
    mx = -sigma * T / ratio if ratio else 0.0
    b -= np.concatenate([np.zeros(3), [mx, 0.0, 0.0]])
    N = np.linalg.solve(np.column_stack(cols), b)
    return dict(zip(names, N)), mx


@pytest.mark.parametrize("name", ("solid_axle_dixon_panhard.yaml", "solid_axle_dixon_four_link.yaml"))
@pytest.mark.parametrize("sigma", (1.0, -1.0))
def test_f1_live_axle_drive_torque_reaction_sign_against_a_hand_free_body(name, sigma):
    """F1 (High): the propshaft reaction had the opposite sign to its documented ``pinion_sense``. Against the hand
    free body above: every member force, the sign of the axle roll reaction m_x (−x for σ = +1 forward drive), and
    the left/right spring asymmetry it causes. The load case prescribes the tyre forces, so the springs must hold
    the propshaft couple: the springs push down on the axle at y = ±s/2, and a couple +M e_x from them needs
    ΔC_R − ΔC_L = M / s. For σ = +1 (m_x = −M) the RIGHT spring compression rises and the left one falls by
    M / s = 300 000 / 900 = 333.3 N each (s = 900 mm, the links carry none of it at design). In the whole car the
    body's opposite couple is shared by both axles' springs, so the rear tyres see the rest: the classic right-rear
    unloading (checked here as the sign of m_x)."""
    doc = _doc(name)
    m = build_axle(axle_from_dict(doc, name))
    pose = solve_axle(m)
    fx, fz, i = 2000.0, 3000.0, 4.0
    ld = {s: PatchLoad((fx, 0.0, fz), fx_drive=fx) for s in ("left", "right")}
    base = axle_loads(m, pose.q, ld)
    r = axle_loads(m, pose.q, ld, final_drive_ratio=i, pinion_sense=sigma)
    assert r.ok and base.ok
    ref, mx = _hand_free_body(doc, fx, fz, i, sigma)
    ref0, _ = _hand_free_body(doc, fx, fz, None, sigma)
    assert r.applied["propshaft_reaction_Nmm"] == pytest.approx(mx, rel=1e-9)
    assert np.sign(r.applied["propshaft_reaction_Nmm"]) == -sigma               # roll reaction about −σ x
    assert r.extras["propshaft_reaction_Nmm"] == r.applied["propshaft_reaction_Nmm"]
    assert mx == pytest.approx(-sigma * 2 * 300.0 * fx / i)
    got = {mf.name: mf.axial_N for mf in r.members}
    for k, v in ref.items():
        assert got[k] == pytest.approx(v, rel=1e-7, abs=1e-6), k
    for k, v in ref0.items():
        assert {mf.name: mf.axial_N for mf in base.members}[k] == pytest.approx(v, rel=1e-7, abs=1e-6), k
    comp = {mf.name: -mf.axial_N for mf in r.members if mf.body == "spring"}
    comp0 = {mf.name: -mf.axial_N for mf in base.members if mf.body == "spring"}
    dL, dR = comp["spring_L"] - comp0["spring_L"], comp["spring_R"] - comp0["spring_R"]
    assert np.sign(dR) == sigma and np.sign(dL) == -sigma           # σ = +1: right spring compression rises
    assert dR == pytest.approx(sigma * 300000.0 / 900.0, rel=1e-9)
    assert dL == pytest.approx(-dR, rel=1e-9)
