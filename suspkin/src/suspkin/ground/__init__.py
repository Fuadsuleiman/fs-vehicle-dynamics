"""Ride height and ground clearance (docs/clearance.md): named clearance points of the sprung mass, their static
height with the driver, the worst case over the travel limits (geometric envelope), the pose under braking and
cornering (load cases), the FS Rules 2026 checks (T2.2.1, T2.2.2, T8.2.1, T2.5.1) and the simulation's channels.

Not to be confused with ``suspkin.clearance``: the packaging clearance between the suspension's own parts."""
from suspkin.ground.analysis import GroundAnalysis, analyse, car_geometry
from suspkin.ground.spec import (ClearancePoint, GroundSpec, GroundSpecError, apply_changes, parse_block,
                                 validate_block)

__all__ = ["ClearancePoint", "GroundAnalysis", "GroundSpec", "GroundSpecError", "analyse", "apply_changes",
           "car_geometry", "parse_block", "validate_block"]
