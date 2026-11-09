"""CAD link (phase 3): STEP import of named hardpoints through OpenCascade's XCAF layer, fallback geometric fits,
import checks and a diff against the previous hardpoint file, and STEP/CSV export. OpenCascade is optional
(``pip install suspkin[cad]``); the hardpoint YAML stays the single source of truth and the solver never reads CAD.
"""
from suspkin.cad.step import have_ocp, step_length_unit

__all__ = ["have_ocp", "step_length_unit"]
