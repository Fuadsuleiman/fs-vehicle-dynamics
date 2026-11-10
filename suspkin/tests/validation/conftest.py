"""Validation tests: put suspkin/ on the path so ``import validation`` finds the adapters (suspkin/validation/)."""
import os
import sys

SUSPKIN = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if SUSPKIN not in sys.path:
    sys.path.insert(0, SUSPKIN)
