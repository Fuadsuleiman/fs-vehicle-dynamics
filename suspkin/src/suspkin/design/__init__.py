"""Design from targets (s08): bounded least squares / SQP on hardpoint coordinates with exact Jacobians from
the s07 implicit differentiation, multi-start, KKT and multiplier report, rank-deficiency diagnosis.

    from suspkin.design import load_problem, run_design
    res = run_design(load_problem("problem.yaml"))
    print(res.status, res.to_markdown()); res.write_hardpoints("result.yaml")
"""
from suspkin.design.engine import (DesignStatus, FunctionProblem, LocalResult, Problem, kkt_check,
                                   latin_hypercube, local_solve, multistart, rank_report)
from suspkin.design.evaluate import DesignEvaluator, Evaluation, quantity_values, solve_probes
from suspkin.design.problem import (DesignInputError, DesignProblem, load_problem, problem_from_dict, travel_key,
                                    travel_label)
from suspkin.design.run import DesignResult, design, plot_result, run_design, write_hardpoints

__all__ = ["DesignEvaluator", "DesignInputError", "DesignProblem", "DesignResult", "DesignStatus", "Evaluation",
           "FunctionProblem", "LocalResult", "Problem", "design", "kkt_check", "latin_hypercube", "load_problem",
           "local_solve", "multistart", "plot_result", "problem_from_dict", "quantity_values", "rank_report",
           "run_design", "solve_probes", "travel_key", "travel_label", "write_hardpoints"]
