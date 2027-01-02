"""suspkin: suspension kinematics in natural (point) coordinates.

Conventions (s01 of the team's Suspension kinematics theory reference): ISO 8855 axes (x forward,
y left, z up), mm, N and rad inside; outputs in mm and degrees; left-wheel template.
"""
from suspkin.status import Status

__version__ = "0.10.0"

from suspkin.sweeps import SweepTable, sweep  # noqa: E402  (needs __version__)

__all__ = ["Status", "SweepTable", "sweep", "__version__"]
