"""Status codes returned by every solver routine (s12 "Status codes, not crashes"; s06 status table).

A routine never raises on a solver failure: it returns a result object whose ``status`` is one of
these members, plus optional ``flags`` (for example ``LINEAR_CONVERGENCE`` raised together with
``OK`` or ``NOT_CONVERGED``, per s06 Algorithm N step 10).
"""
from __future__ import annotations

from enum import Enum


class Status(str, Enum):
    """Solver and input-check outcomes. The string value equals the name used in the theory reference."""

    OK = "OK"                                        # s12 / Dixon IE 0
    INPUT_OUT_OF_RANGE = "INPUT_OUT_OF_RANGE"        # Dixon IE 1 (e.g. link shorter than 1 mm)
    NO_SOLUTION = "NO_SOLUTION"                      # Dixon IE 2 (pose cannot be assembled)
    ACCURACY_LOST = "ACCURACY_LOST"                  # Dixon IE 3 (checksum failed)
    NEGATIVE_SQRT = "NEGATIVE_SQRT"                  # Dixon IE 4
    ANGLE_DOMAIN = "ANGLE_DOMAIN"                    # Dixon IE 5
    LOG_DOMAIN = "LOG_DOMAIN"                        # Dixon IE 6
    DIVIDE_BY_ZERO = "DIVIDE_BY_ZERO"                # Dixon IE 7
    NOT_CONVERGED = "NOT_CONVERGED"                  # Dixon IE 8 (iteration cap)
    COLLINEAR_POINTS = "COLLINEAR_POINTS"            # Dixon IE 9
    SUBROUTINE_FAILED = "SUBROUTINE_FAILED"          # Dixon IE 10
    SINGULAR_JACOBIAN = "SINGULAR_JACOBIAN"          # s06: exact zero pivot and LM failed
    LINEAR_CONVERGENCE = "LINEAR_CONVERGENCE"        # s06: flag, step ratios settle to a constant >= 0.1
    BRANCH_JUMP = "BRANCH_JUMP"                      # s06 Algorithm C: signature / corrector / det J flip
    TRAVEL_LIMIT = "TRAVEL_LIMIT"                    # s06 Algorithm C: h < h_min at a fold
    REDUNDANT_CONSTRAINTS = "REDUNDANT_CONSTRAINTS"  # s06 input check 5
    INCONSISTENT_INPUT = "INCONSISTENT_INPUT"        # s06 input check 4

    def __str__(self) -> str:  # pragma: no cover - cosmetic
        return self.value

    @property
    def ok(self) -> bool:
        """True only for ``Status.OK``."""
        return self is Status.OK
