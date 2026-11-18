"""Alignment adjusters and named setups (docs/alignment.md).

``schema``: the ``alignment`` block of a project (adjusters per axle, named setups, the active one), its defaults and
validation. ``adjust``: an adjuster setting mapped to an exact change of the hardpoints (re-assembly by the s06
solver), the static readouts (camber, toe, caster, ride height), target solves and the garage units.
"""
from suspkin.alignment.adjust import (AlignmentError, CornerAlignment, adjust_corner, corner_readouts, garage_text,
                                      solve_targets, upper_joint_on_arm)
from suspkin.alignment.schema import (CORNER_AXLE, SETTING_KEYS, TARGETS, axle_adjusters, corner_settings,
                                      default_alignment, validate_alignment)

__all__ = ["AlignmentError", "CORNER_AXLE", "CornerAlignment", "SETTING_KEYS", "TARGETS", "adjust_corner",
           "axle_adjusters", "corner_readouts", "corner_settings", "default_alignment", "garage_text",
           "solve_targets", "upper_joint_on_arm", "validate_alignment"]
