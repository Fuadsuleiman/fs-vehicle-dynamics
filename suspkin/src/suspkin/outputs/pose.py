"""A solved pose with its exact derivatives: the common input of the axle, steering and sweep outputs.

``solve_pose`` solves the corner at given driver travel (Newton from a start point, falling back to
Algorithm C continuation from design, s06), checks the residual (s12 "Iteration control and residual checks
after every solve") and then solves, with one LU factorisation, the velocity equation for every driver and
the acceleration equation for the bump driver (s07). Nothing is differenced.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.model.corner import CornerModel, driver_param
from suspkin.outputs.rigid import Twist, upright_twist
from suspkin.outputs.wheel import WheelOutputs, wheel_outputs
from suspkin.solver.continuation import ContinuationOptions, SweepPoint
from suspkin.solver.newton import NewtonOptions
from suspkin.solver.velocity import factorise
from suspkin.status import Status

if TYPE_CHECKING:  # pragma: no cover
    from suspkin.outputs.transmission import TransmissionConfig, TransmissionReport

Arr = NDArray[np.float64]


@dataclass
class Pose:
    """Solved corner state. ``qd[d]`` = dq/d(driver d) for every driver d of the model; ``qdd`` = d²q/dz_W²
    (bump driver, rack fixed). ``status`` is OK or the solver failure; derivatives are None on failure."""

    model: CornerModel
    travel: dict[str, float]
    q: Arr
    p: dict[str, float]
    status: Status
    qd: dict[str, Arr] = field(default_factory=dict)
    qdd: Arr | None = None
    iterations: int = 0
    residual_inf: float = float("nan")
    cond_scaled: float = float("nan")
    message: str = ""

    @property
    def ok(self) -> bool:
        """True when the pose solved and its derivatives exist."""
        return self.status is Status.OK and bool(self.qd)

    def bump(self) -> Arr:
        """dq/dz_W at fixed rack (requires the wheel_centre_z driver)."""
        return self.qd["wheel_centre_z"]

    def wheel(self, column: str = "wheel_centre_z", n: ArrayLike = (0.0, 0.0, 1.0)) -> WheelOutputs:
        """s02 wheel outputs with rates along driver ``column`` (q″ included for the bump column).

        On a failed pose the outputs are evaluated at the unsolved coordinates and carry the pose's failure
        status, never OK (s12 rule 3: no stale point is returned as if solved)."""
        qdd = self.qdd if column == "wheel_centre_z" else None
        w = wheel_outputs(self.model, self.q, self.qd.get(column), qdd, n)
        if not self.ok:
            w.status = self.status if self.status is not Status.OK else Status.SUBROUTINE_FAILED
        return w

    def twist(self, column: str = "wheel_centre_z") -> Twist:
        """Upright twist per unit of driver ``column`` (with α for the bump column).

        On a failed pose (no derivatives) the twist is all NaN and carries the pose's failure status
        (s12 rule 3), instead of raising."""
        if not self.ok:
            nan = np.full(3, np.nan)
            st = self.status if self.status is not Status.OK else Status.SUBROUTINE_FAILED
            return Twist(nan, nan.copy(), nan.copy(), status=st)
        S = self.model.system
        A2 = S.velocity_state(self.qdd) if (column == "wheel_centre_z" and self.qdd is not None) else None
        return upright_twist(S.state(self.q), S.velocity_state(self.qd[column]), A2)

    def transmission(self, config: "TransmissionConfig | None" = None) -> "TransmissionReport":
        """Transmission angles of the steer link and rod at this pose and their placards (``outputs.transmission``,
        DEFAULT thresholds when ``config`` is None). On a failed pose every angle is NaN and no placard is raised."""
        from suspkin.outputs.transmission import TransmissionReport, transmission_angles

        if not self.ok:
            rep = transmission_angles(self.model, self.model.q0, self.model.p0, None, config)
            nan = [type(a)(a.key, a.link, a.driven, a.point, float("nan"), a.motion) for a in rep.angles]
            return TransmissionReport(nan, rep.config)
        return transmission_angles(self.model, self.q, self.p, self.qd, config)


def solve_pose(model: CornerModel, q_start: ArrayLike | None = None, options: NewtonOptions | None = None,
               **travel: float) -> Pose:
    """Solve the corner at ``travel`` (driver name -> mm from design, e.g. wheel_centre_z=10, rack_travel=-5)
    and attach the exact derivatives. Never raises on a solver failure (s12): the Pose carries the status."""
    res = model.solve(q_start=q_start, options=options, **travel)
    q, it, rinf, cond = res.q, res.iterations, res.residual_inf, res.cond_scaled
    status, msg = res.status, res.message
    if not res.ok:
        cr = model.solve_by_continuation(ContinuationOptions(h0=2.0, h_max=5.0), **travel)
        if isinstance(cr, SweepPoint):
            q, it, rinf, cond, status, msg = cr.q, cr.iterations, cr.residual_inf, cr.cond_scaled, Status.OK, ""
        else:
            return Pose(model, dict(travel), np.asarray(q), model.params(**travel), cr.status, message=cr.message)
    p = model.params(**travel)
    S = model.system
    chk = S.checksum(q, p)
    if chk > 1e-6:
        return Pose(model, dict(travel), q, p, Status.ACCURACY_LOST, message=f"checksum {chk:.3e} mm after solve")
    fac = factorise(S, q, p)
    if fac.status is not Status.OK:
        return Pose(model, dict(travel), q, p, fac.status, message="singular Jacobian at the solved pose")
    qd = {d: fac.solve(S.nu(q, p, {driver_param(d): 1.0})) for d in model.drivers}
    qdd = None
    if "wheel_centre_z" in qd:
        dp = {driver_param("wheel_centre_z"): 1.0}
        qdd = fac.solve(S.gamma(q, qd["wheel_centre_z"], p, dp))
    return Pose(model, dict(travel), q, p, status, qd, qdd, it, rinf, cond, msg)
