"""Where each case of the s10a minimal core suite (part1.yaml core_suite, plus part 2 TC-BLU-01..03) is
run by the solver, or why it is n/a for the solver core. Keeps the mapping honest: every core case must
appear here, and every "covered" entry must name an existing test."""
import os

import pytest
import verify_part1 as v1

HERE = os.path.dirname(os.path.abspath(__file__))

COVERED = {
    "TC-HAU-01": "test_mechanisms.py::test_driven_double_pendulum (positions, velocities, accelerations)",
    "TC-HAU-02": "test_newton.py::test_haug_ex431_regular_root",
    "TC-HAU-03": "test_newton.py::test_haug_prob453_residual_history",
    "TC-HAU-04": "test_mechanisms.py::test_slider_crank_branches",
    "TC-HAU-06": "test_mechanisms.py::test_bifurcation_det_sign_change_stops_sweep",
    "TC-HAU-07": "test_mechanisms.py::test_redundancy_by_rank",
    "TC-NIK-02": "test_mechanisms.py::test_four_bar_full_revolution",
    "TC-NIK-05": "test_newton.py::test_nikravesh_ex313_iterates",
    "TC-DIX-09": "test_dixon_2d.py::test_dixon_2d_double_wishbone",
    "TC-BLU-01": "test_blundell.py::test_tc_blu_01_positions_and_angles",
    "TC-BLU-02": "test_blundell.py::test_tc_blu_02_velocities",
    "TC-BLU-03": "test_blundell.py::test_tc_blu_03_bump_curve",
}

NOT_APPLICABLE = {
    "TC-NIK-07": "body-coordinate KAP output (body origins and angles, coupler point on a planar body); the "
                 "four-bar behaviour in point coordinates is covered by TC-NIK-02",
    "TC-DIX-11": "rigid axle with four links and a Panhard rod: not a double-wishbone corner",
    "TC-DIX-07": "wheel axis rotated about single pivot axes (trailing and semi-trailing arms): not a "
                 "double-wishbone corner",
    "TC-DIX-02": "steering geometry output (camber change under steer from KPI and caster): an output case "
                 "for the next builder (s04), not the solver core",
    "TC-DIX-04": "roll-centre output (GRC in double bump): next builder (s03)",
    "TC-DIX-05": "roll-centre migration in roll and single bump: next builder (s03)",
}


def test_every_core_case_is_mapped():
    core = set(v1.load_cases()["core_suite"]) | {"TC-BLU-01", "TC-BLU-02", "TC-BLU-03"}
    assert core == set(COVERED) | set(NOT_APPLICABLE)
    assert not set(COVERED) & set(NOT_APPLICABLE)


@pytest.mark.parametrize("case_id", sorted(COVERED))
def test_covered_case_has_a_test(case_id):
    fname, func = COVERED[case_id].split(" ")[0].split("::")
    with open(os.path.join(HERE, fname)) as fh:
        assert f"def {func}(" in fh.read()


@pytest.mark.parametrize("case_id", sorted(NOT_APPLICABLE))
def test_not_applicable(case_id):
    pytest.skip(f"n/a: {NOT_APPLICABLE[case_id]}")
