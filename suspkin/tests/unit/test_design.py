"""Exit gate of phase 2, "rebuilds a past car from its curves" (s08 "Test problems", the manufactured design
problems), plus the design-Jacobian check, robustness and the problem file / CLI.

(a) Blundell §4.10 and (b) ULM019 front and rear: the curves of the original car (camber, toe, half-track change
and motion ratio at 9 wheel-centre travels) are the targets; 8–9 hardpoint coordinates are moved by 10–18 mm and
freed in a ±30 mm box around the moved car; the optimiser must bring the curves back to the targets and the
coordinates back to the original car.

Non-uniqueness. When the targets cannot see a combination of coordinates (s08 "Rank deficiency"), the answer is
unique only up to that null space. The Blundell lower-arm pivot axis E–F is exactly parallel to x, so LF.x slides
the pivot along its own axis and changes nothing (s08: "Sliding an inboard pivot along its own pivot axis does
nothing"). Test (a) frees LF.x on purpose: the tool must detect the null direction, name it, regularise towards
the baseline (s08 rule 3) and still match the curves; the coordinates are then compared after removing the
null-space component, i.e. on the range of the scaled Jacobian. The other cases are full rank (σ_min/σ_max > 1e-6)
and the coordinates must agree directly.
"""
import copy
import dataclasses
import math
import os

import numpy as np
import pytest
import yaml
from conftest import BLUNDELL_YAML, ROOT

from suspkin.__main__ import main
from suspkin.design import (DesignEvaluator, DesignInputError, DesignStatus, load_problem, problem_from_dict,
                            quantity_values, run_design)
from suspkin.design.problem import _quantities
from suspkin.model import load_hardpoints, load_hardpoints_dict
from suspkin.outputs.steering import steer_state
from suspkin.model import build_corner
from suspkin.sensitivity import OUTPUTS, with_coordinates

ULM_FRONT = os.path.join(ROOT, "data", "ulm019_front.yaml")
ULM_REAR = os.path.join(ROOT, "data", "ulm019_rear.yaml")
STUDIES = os.path.join(ROOT, "studies")
CURVES = (("camber_deg", 1e-3), ("toe_deg", 1e-3), ("half_track_change_mm", 1e-2), ("motion_ratio", 1e-4))
PERTURB = {"LF.z": 12.0, "LR.z": -15.0, "UF.z": 10.0, "UR.y": -14.0, "TRI.y": 18.0, "TRI.z": -11.0, "DC.y": 15.0,
           "UBJ.z": -12.0}


def _coord(lab):
    k, a = lab.split(".")
    return k, "xyz".index(a)


def _recovery_problem(hp_true, hf_true, perturb, travel):
    """Targets = the true car's curves; start = the perturbed car; ±30 mm boxes around the start."""
    drivers = build_corner(hp_true).drivers
    tg = []
    for out, tol in CURVES:
        qs = _quantities({"output": out, "travel": travel}, dict(OUTPUTS), {}, drivers, hf_true.axle, "t")
        vals, st = quantity_values(hp_true, [q for q, _ in qs], drivers)
        assert st.ok
        tg.append({"output": out, "travel": travel, "values": [float(v) for v in vals], "tolerance": tol})
    hp_p = with_coordinates(hp_true, {_coord(k): v for k, v in perturb.items()})
    hf_p = dataclasses.replace(hf_true, corners={hp_true.corner_id: hp_p})
    var = {}
    for lab in perturb:
        k, a = lab.split(".")
        var.setdefault(k, {})[a] = [-30.0, 30.0]
    doc = {"schema": "suspkin.design/1", "name": "recovery", "variables": var, "targets": tg}
    return problem_from_dict(doc, hardpoint_file=hf_p)


def _true_x(prob, hp_true):
    return np.array([hp_true.points[v.coord[0]][v.coord[1]] for v in prob.variables])


def _check_recovery(res, hp_true, curve_tol=1e-6, x_tol=1e-4):
    assert res.status is DesignStatus.CONVERGED, res.message
    worst = max(abs(t.after - t.target) / t.tolerance * t.tolerance for t in res.targets)
    assert worst < curve_tol, worst              # every curve value within curve_tol of the original car
    assert all(t.met for t in res.targets)
    return np.abs(res.x - _true_x(res.problem, hp_true)).max() if x_tol else worst


def test_gate_a_blundell_recovers_the_car_up_to_the_pivot_axis_null_space():
    hf = load_hardpoints(BLUNDELL_YAML)
    hp = hf.corners["FL"]
    perturb = dict(PERTURB, **{"LF.x": 15.0})          # LF.x: along the E–F pivot axis, a true null direction
    prob = _recovery_problem(hp, hf, perturb, {"wheel_centre_z": {"range": [-60, 60], "n": 9}})
    res = run_design(prob)
    # the null direction is found, named and regularised (s08 rules 1 and 3)
    assert res.rank_start.deficient and res.rho > 0
    nd = res.rank_start.null_directions[0]
    assert set(nd) <= {"LF.x", "LF.z"} and len(res.rank_start.null_directions) == 1
    # in mm, the null direction is the start car's own E-F pivot axis (LF.z/LR.z were moved, so it is tilted)
    D = {v.label: v.scale for v in prob.variables}
    v = np.array([nd.get("LF.x", 0.0) * D["LF.x"], 0.0, nd.get("LF.z", 0.0) * D["LF.z"]])
    axis = prob.corner.points["LR"] - prob.corner.points["LF"]
    assert abs(v @ axis) / (np.linalg.norm(v) * np.linalg.norm(axis)) > 1 - 1e-6
    assert any("LF.x" in w for w in res.warnings)
    _check_recovery(res, hp, curve_tol=1e-5, x_tol=0)
    # agreement within the null space: project the coordinate error onto the range of the scaled Jacobian
    ev = DesignEvaluator(prob)
    J = ev.target_jacobian(ev.z_of(res.x))
    _, s, vt = np.linalg.svd(J)
    rng = vt[s > 1e-6 * s.max()]
    dz = ev.z_of(res.x) - ev.z_of(_true_x(prob, hp))
    assert np.abs(rng.T @ (rng @ dz) * ev.D).max() < 1e-3     # mm, range-space part of the error
    i = [v.label for v in prob.variables].index("LF.x")
    assert abs(res.x[i] - _true_x(prob, hp)[i]) > 1.0        # LF.x itself is not identifiable ...
    others = [j for j in range(len(res.x)) if j != i]
    assert np.abs(res.x[others] - _true_x(prob, hp)[others]).max() < 1e-3   # ... every other coordinate is


@pytest.mark.parametrize("axle", ["front", "rear"])
def test_gate_b_ulm019_recovers_the_car(axle):
    hf = load_hardpoints(ULM_FRONT if axle == "front" else ULM_REAR)
    hp = hf.corners["FL" if axle == "front" else "RL"]
    perturb = dict(PERTURB, **{"PI.y": 10.0})            # 9 coordinates, rocker included (MR curve)
    prob = _recovery_problem(hp, hf, perturb, {"wheel_centre_z": {"range": [-25, 25], "n": 9}})
    res = run_design(prob)
    sv = res.rank_final.singular_values
    assert sv.min() > 1e-6 * sv.max() and not res.rank_start.deficient and res.rho == 0.0
    err = _check_recovery(res, hp, curve_tol=1e-6, x_tol=1e-4)
    assert err < 1e-4, err                               # mm


def _jac_problem():
    doc = {
        "schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "vehicle": {"wheelbase_mm": 1549.8},
        "variables": {"TRI": {"y": [-10, 10], "z": [-10, 10]}, "TRO": {"x": [-10, 10]}, "LF": {"z": [-10, 10]},
                      "UR": {"y": [-10, 10]}, "PI": {"y": [-10, 10]}, "WC": {"z": [-5, 5]}},
        "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20, 15]}, "values": [0.0, 0.0]},
                    {"output": "camber_deg", "travel": {"wheel_centre_z": [20]}, "value": -2.0},
                    {"output": "motion_ratio", "travel": {"wheel_centre_z": [-10, 10]}, "value": 1.0},
                    {"output": "krc_height_mm", "value": 30.0}, {"output": "krc_migration", "value": 0.0},
                    {"output": "dmr_dz_per_m", "value": 0.0}, {"output": "bump_steer_deg_per_m", "value": 0.0},
                    {"output": "ackermann_pct", "rack": 10, "value": 50.0}, {"output": "kpi_deg", "value": 2.0}],
        "constraints": [{"type": "toggle", "rack": 20, "min_angle_deg": 10},
                        {"type": "link_length", "points": ["TRO", "TRI"], "min": 300, "max": 500}],
    }
    return problem_from_dict(doc, base_dir=ROOT)


def test_gate_c_design_jacobian_matches_finite_differences_of_full_resolves():
    """s07/s08: the analytic design Jacobian (implicit differentiation + combine chain rule) against central
    differences of complete re-solves of every probe, for curve, scalar, rate, acceleration-level (KRC migration,
    dMR/dz), composite (Ackermann) and constraint (toggle angle, link length) quantities."""
    prob = _jac_problem()
    ev = DesignEvaluator(prob)
    z = np.array([0.1, -0.2, 0.15, 0.05, -0.1, 0.2, 0.1])
    J = ev.jacobian(z)
    A = ev.ineq_jac(z)
    h = 1e-4                                            # scaled: 1e-3 mm for a ±10 mm box
    Jfd = np.zeros_like(J)
    Afd = np.zeros_like(A)
    for j in range(ev.n):
        e = np.zeros(ev.n)
        e[j] = h
        Jfd[:, j] = (ev.residuals(z + e) - ev.residuals(z - e)) / (2 * h)
        Afd[:, j] = (ev.ineq(z + e) - ev.ineq(z - e)) / (2 * h)
    for M, Mfd in ((J, Jfd), (A, Afd)):
        for i in range(M.shape[0]):
            scale = np.abs(Mfd[i]).max()
            assert np.abs(M[i] - Mfd[i]).max() <= 1e-6 * scale + 1e-9, (i, M[i], Mfd[i])


def test_ackermann_quantity_equals_steer_state():
    prob = _jac_problem()
    q = next(t.quantity for t in prob.targets if t.quantity.name.startswith("ackermann"))
    v, st = quantity_values(prob.corner, [q], prob.drivers)
    ss = steer_state(build_corner(prob.corner), 10.0, wheelbase=1549.8)
    assert st.ok and abs(v[0] - ss.ackermann_pct) < 1e-9 and abs(v[0] - 85.08) < 0.01


def test_gate_e_infeasible_targets_return_a_status():
    """Conflicting constraints and an unreachable link length: a clear status, never an exception."""
    doc = {"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"y": [-5, 5]}},
           "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20, 20]}, "values": "hold"}],
           "constraints": [{"type": "link_length", "points": ["TRO", "TRI"], "min": 450.0}]}
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert res.status is DesignStatus.INFEASIBLE
    assert res.constraints[0].value_after < 450 and math.isfinite(res.best.max_violation)
    md = res.to_markdown()
    assert "INFEASIBLE" in md


def test_gate_e_unreachable_targets_are_reported_not_met():
    doc = {"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"z": [-2, 2]}},
           "targets": [{"output": "bump_steer_deg_per_m", "value": -50.0, "tolerance": 0.1}]}
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert res.status is DesignStatus.TARGETS_NOT_MET
    assert res.moves[0].at_bound in ("lower", "upper") and res.moves[0].multiplier > 0


def test_start_outside_the_bounds_is_clipped_with_a_warning():
    """Review phase 2 #7: a box that excludes the baseline (TRI.z in [base + 3, base + 8]) used to clip the seed
    onto the box silently. The answer is unchanged (TARGETS_NOT_MET at base + 3), but the result must now say
    which variables were clipped and by how much, in a warning and in the status message."""
    doc = {"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"z": [3, 8]}},
           "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20, 20]}, "values": "hold"}]}
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert res.status is DesignStatus.TARGETS_NOT_MET
    assert abs(res.moves[0].after - res.moves[0].before - 3.0) < 1e-9
    w = [w for w in res.warnings if "outside the bounds" in w]
    assert len(w) == 1 and "TRI.z" in w[0] and "+3.000 mm" in w[0] and "baseline" in w[0], res.warnings
    assert "start clipped onto the bounds: TRI.z +3.000 mm" in res.message
    assert "WARNING: " + w[0] in res.to_markdown()
    # an explicit options.start outside the box is reported the same way, against the given start value
    base_z = res.moves[0].before
    doc["options"] = {"start": {"TRI.z": base_z + 10.0}}
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert "start clipped onto the bounds: TRI.z -2.000 mm" in res.message
    # a start inside the box gives no such note
    doc["variables"] = {"TRI": {"z": [-2, 2]}}
    doc.pop("options")
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert "clipped" not in res.message and not any("outside the bounds" in w for w in res.warnings)


def test_gate_e_start_that_does_not_assemble_is_handled():
    """The ULM019 front tie rod toggles at rack −27.9 mm, so the study-A toggle check at ±32 mm (2 mm rack margin
    beyond the ±30 mm stop) cannot be evaluated at the start. Without the ramp the run reports
    START_NOT_ASSEMBLED; with it (s08 continuation) it solves."""
    base = yaml.safe_load(open(os.path.join(STUDIES, "ulm019_A_toggle.yaml"), encoding="utf-8"))
    base["hardpoints"] = ULM_FRONT
    base["targets"][0]["travel"] = {"wheel_centre_z": [-20, 0, 20]}
    no_ramp = copy.deepcopy(base)
    no_ramp["constraints"][0]["ramp"] = False
    res = run_design(problem_from_dict(no_ramp, base_dir=ROOT))
    assert res.status is DesignStatus.START_NOT_ASSEMBLED and "rack_travel=-32" in res.message
    res = run_design(problem_from_dict(base, base_dir=ROOT))
    assert res.status is DesignStatus.CONVERGED and res.best.stages
    assert min(c.value_after for c in res.constraints) >= 2.0 - 1e-6


def test_rank_check_runs_when_only_a_ramped_constraint_fails_at_the_start():
    """Review phase 2: with the toggle check at ±30 mm (which the start car cannot assemble) the start rank check
    was skipped, so 'regularisation: auto' never saw a null direction. DC.y does not move toe at all."""
    doc = yaml.safe_load(open(os.path.join(STUDIES, "ulm019_A_toggle.yaml"), encoding="utf-8"))
    doc["hardpoints"] = ULM_FRONT
    doc["targets"][0]["travel"] = {"wheel_centre_z": [-20, 0, 20]}
    doc["variables"] = {"F11": {"x": [-15, 15], "y": [-15, 15], "z": [-15, 15]}, "DC": {"y": [-5, 5]}}
    doc["options"] = {"multistart": 0, "regularisation": "auto"}
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert res.rank_start is not None and res.rank_start.deficient
    assert any("DC.y" in d for d in res.rank_start.null_directions) and res.rho > 0
    assert res.status is DesignStatus.CONVERGED


def test_ramp_does_not_stall_when_the_toggle_bound_is_small():
    """Review phase 2: a rack margin to toggle is imposed as the check at rack 30 + m with a small μ. The bound is
    inactive at every intermediate ramp stage, so the design never moved and the ramp stalled at the toggle
    (ASSEMBLY_FAILED). Stage bounds are now raised for the intermediate stages only."""
    doc = yaml.safe_load(open(os.path.join(STUDIES, "ulm019_A_toggle.yaml"), encoding="utf-8"))
    doc["hardpoints"] = ULM_FRONT
    doc["targets"][0]["travel"] = {"wheel_centre_z": [-20, 0, 20]}
    doc["variables"] = {"F11": doc["variables"]["F11"]}
    doc["constraints"][0].update(rack=32, min_angle_deg=2)
    res = run_design(problem_from_dict(doc, base_dir=ROOT))
    assert res.status is DesignStatus.CONVERGED, res.message
    assert min(c.value_after for c in res.constraints) >= 2.0 - 1e-6
    assert res.problem.output_constraints[0].lo == 2.0          # the problem's own bound is restored


def test_failed_assembly_gives_a_finite_penalty():
    prob = load_problem(os.path.join(STUDIES, "ulm019_A_toggle.yaml"))
    for c in prob.output_constraints:
        c.quantity.ramp = False
    ev = DesignEvaluator(prob)
    z = np.zeros(ev.n)
    assert not ev.ok(z)
    assert np.all(np.isfinite(ev.residuals(z))) and np.all(ev.jacobian(z) == 0.0)
    assert np.all(ev.ineq(z) < 0) and np.all(np.isfinite(ev.ineq_jac(z)))


def test_multistart_survives_starts_that_do_not_assemble():
    prob = load_problem(os.path.join(STUDIES, "ulm019_A_toggle.yaml"))
    prob.targets = prob.targets[::5]
    res = run_design(prob, multistart=2, seed=4)
    assert len(res.runs) == 3 and res.status is DesignStatus.CONVERGED


def test_written_hardpoints_reload_and_reproduce_the_design(tmp_path):
    hf = load_hardpoints(BLUNDELL_YAML)
    prob = _recovery_problem(hf.corners["FL"], hf, {"TRI.z": 8.0, "UF.z": -6.0},
                             {"wheel_centre_z": {"range": [-40, 40], "n": 5}})
    res = run_design(prob)
    out = res.write_hardpoints(tmp_path / "out.yaml")
    hp2 = load_hardpoints(out).corners["FL"]
    for k in ("TRI", "UF", "LF", "WC"):
        assert np.abs(hp2.points[k] - res.hardpoints.points[k]).max() < 1e-5
    assert yaml.safe_load(out.read_text(encoding="utf-8"))["corners"][0]["provenance"]["design"]["status"] == "CONVERGED"


def test_ulm019_written_file_keeps_the_cad_frame_and_rack_centre(tmp_path):
    prob = load_problem(os.path.join(STUDIES, "ulm019_A_toggle.yaml"))
    prob.targets = prob.targets[::5]
    res = run_design(prob)
    out = res.write_hardpoints(tmp_path / "a.yaml")
    hf2 = load_hardpoints(out)
    hp2 = hf2.corners["FL"]
    assert np.abs(hp2.points["TRI"] - res.hardpoints.points["TRI"]).max() < 1e-5
    rc = hp2.extra_points["RACK_C"]
    assert abs(rc[0] - hp2.points["TRI"][0]) < 1e-5 and abs(rc[2] - hp2.points["TRI"][2]) < 1e-5 and rc[1] == 0
    assert not [i for i in build_corner(hp2).input_checks(perturbation=False) if "RACK" in i.message]


@pytest.mark.parametrize("doc,msg", [
    ({"schema": "x"}, "schema"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"SP": {"x": [-1, 1]}},
      "targets": [{"output": "toe_deg"}]}, "construction point"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"q": [-1, 1]}},
      "targets": [{"output": "toe_deg"}]}, "axis"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"x": [1, -1]}},
      "targets": [{"output": "toe_deg"}]}, "lo < hi"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"x": [-1, 1]}},
      "targets": [{"output": "nonsense"}]}, "unknown output"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"x": [-1, 1]}},
      "targets": [{"output": "toe_deg", "travel": {"bump": [1]}}]}, "not a driver"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"F10": {"x": [-1, 1]}}, "fixed": ["F10"],
      "targets": [{"output": "toe_deg"}]}, "also a design variable"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"x": [-1, 1]}},
      "targets": [{"output": "ackermann_pct", "rack": 0, "value": 0}]}, "rack != 0"),
    # review phase 2: an explicit NaN / inf target was silently turned into a 'hold' target
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"z": [-1, 1]}},
      "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20]}, "value": float("nan")}]}, "finite"),
    ({"schema": "suspkin.design/1", "hardpoints": ULM_FRONT, "variables": {"TRI": {"z": [-1, 1]}},
      "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-20, 20]}, "values": [0.0, float("inf")]}]},
     "finite"),
])
def test_problem_file_errors_are_input_errors(doc, msg):
    with pytest.raises(DesignInputError, match=msg):
        problem_from_dict(doc, base_dir=ROOT)


def test_cli_design_writes_result_and_report(tmp_path):
    src = yaml.safe_load(open(os.path.join(STUDIES, "ulm019_A_toggle.yaml"), encoding="utf-8"))
    src["hardpoints"] = ULM_FRONT
    src["targets"][0]["travel"] = {"wheel_centre_z": [-20, 20]}
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump(src), encoding="utf-8")
    out = tmp_path / "r.yaml"
    assert main(["design", str(p), "--out", str(out)]) == 0
    assert out.exists() and out.with_suffix(".md").exists()
    assert "CONVERGED" in out.with_suffix(".md").read_text(encoding="utf-8")
    bad = tmp_path / "bad.yaml"
    bad.write_text("schema: nope\n", encoding="utf-8")
    assert main(["design", str(bad), "--out", str(out)]) == 1


def test_reference_targets_from_another_car(tmp_path):
    """values: {reference: file} takes the target curve from another hardpoint file (rebuild a past car)."""
    doc = yaml.safe_load(open(BLUNDELL_YAML, encoding="utf-8"))
    d2 = copy.deepcopy(doc)
    d2["corners"][0]["points"]["TRI"][2] += 6.0
    (tmp_path / "moved.yaml").write_text(yaml.safe_dump(d2), encoding="utf-8")
    (tmp_path / "orig.yaml").write_text(yaml.safe_dump(doc), encoding="utf-8")
    prob = {"schema": "suspkin.design/1", "hardpoints": "moved.yaml", "variables": {"TRI": {"z": [-10, 10]}},
            "targets": [{"output": "toe_deg", "travel": {"wheel_centre_z": [-40, -20, 20, 40]},
                         "values": {"reference": "orig.yaml"}, "tolerance": 1e-3}]}
    res = run_design(problem_from_dict(prob, base_dir=tmp_path))
    assert res.status is DesignStatus.CONVERGED and abs(res.x[0] - load_hardpoints_dict(doc).corners["FL"].points["TRI"][2]) < 1e-5


def test_toggle_angle_goes_to_zero_at_the_ulm019_toggle():
    """D24: the transmission angle μ falls to about 0 where the rack sweep stops (−27.91 mm, phase-1 report)."""
    from suspkin.outputs.pose import solve_pose
    from suspkin.sensitivity import tie_rod_toggle_angle
    m = build_corner(load_hardpoints(ULM_FRONT).corners["FL"])
    mu = [tie_rod_toggle_angle(m, solve_pose(m, rack_travel=r).q) for r in (0.0, -25.0, -27.9)]
    assert mu[0] > mu[1] > mu[2] and mu[2] < 1.5 and abs(mu[0] - 61.457) < 1e-3


def _toggle_rack(hp):
    from suspkin.solver.continuation import ContinuationOptions
    m = build_corner(hp)
    r = m.sweep(-45.0, 0.0, path=m.path(rack_travel=1.0), options=ContinuationOptions(h0=1.0, h_min=1e-4))
    return math.nan if r.status.ok else float(r.s_reached)


@pytest.mark.parametrize("name,margin", [("A1_toggle_margin_2mm", 2.0), ("A2_toggle_margin_5mm", 5.0),
                                         ("A3_toggle_margin_2mm_F11_only", 2.0), ("B1_ackermann_keep_toggle", 2.0)])
def test_study_designs_keep_their_rack_margin_to_toggle(name, margin):
    """Review phase 2: study A stated a '10 deg margin at ±30 mm' that left 0.82 mm of rack before the toggle. The
    margin is now a rack travel beyond the ±30 mm stop; each written design must toggle beyond 30 + margin."""
    hp = load_hardpoints(os.path.join(ROOT, "reports", "ulm019_design_studies", f"{name}.yaml")).corners["FL"]
    tg = _toggle_rack(hp)
    assert math.isnan(tg) or -tg >= 30.0 + margin, tg


def test_an_angle_margin_at_the_stop_is_a_small_rack_margin():
    """Near the fold μ ≈ k√(rack margin), k ≈ 11 °/√mm on ULM019: the phase-2 'μ ≥ 10° at ±30 mm' design (A0)
    toggles less than 1 mm of rack beyond the stop."""
    hp = load_hardpoints(os.path.join(ROOT, "reports", "ulm019_design_studies", "A0_toggle_mu10_at_30.yaml")
                         ).corners["FL"]
    tg = _toggle_rack(hp)
    m = build_corner(hp)
    from suspkin.outputs.pose import solve_pose
    p = solve_pose(m, rack_travel=-30.0)
    mu = OUTPUTS["tie_rod_toggle_angle_deg"](m, p.q, p.p)
    assert abs(mu - 10.0) < 1e-3 and 0.0 < -tg - 30.0 < 1.0
    assert 10.0 < mu / math.sqrt(-tg - 30.0) < 12.0
