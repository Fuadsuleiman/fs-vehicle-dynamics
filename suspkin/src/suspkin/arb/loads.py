"""Drop-link loads of an anti-roll bar in the quasi-static load cases (s09 "Quasi-static link loads", "Rotational
springs and ARBs": the drop links are two-force members, the bar a rotational spring between the two levers).

With the spring locked (s09 temporary constraint) the corner is 0-DOF, but the rocker is then held by two elastic
elements, the spring and the bar. Their split is fixed by the axle's deflected state: the bar twist
θ_tw = θ_L − θ_R comes from the two corners' poses, the bar torque K θ_tw sets each drop-link force
(``kinematics.drop_link_forces``), the drop-link force is applied to the rocker as a known load (``forces.PointLoad``),
and the locked spring carries the rest. The axle's deflected poses are found together (``deflected_axle_poses``,
s09 route 2 for two coupled DOF: the two wheel travels, Newton with a finite-difference 2 × 2 Jacobian). At an
envelope pose (one corner moved, the other unknown) the other corner keeps its case pose, so the twist is the
one-sided twist relative to it.
"""
from __future__ import annotations

import math
from typing import Any, Mapping

import numpy as np
from numpy.typing import NDArray

from suspkin.arb.kinematics import drop_link_forces, lever_state
from suspkin.arb.model import ARBSpec
from suspkin.status import Status

Arr = NDArray[np.float64]
M_MIRROR = np.diag([1.0, -1.0, 1.0])
DROP_LINK = "arb_drop_link"
BEARING = "ARB_B"


def drop_link_point_load(spec: ARBSpec, model: Any, q: Arr, theta_other: float, side: str,
                         other_state: Any = None) -> tuple[Any, dict[str, float]]:
    """The drop-link force on this corner's rocker as a ``forces.PointLoad`` in the vehicle frame of ``side``, for
    the twist between this corner's lever (at template pose ``q``) and the other side's lever angle
    ``theta_other`` (rad, template). Returns (point load or None when the lever cannot assemble, info) with info
    {theta, twist (rad), axial_N, torque_Nmm, transmission_deg}."""
    from suspkin.forces.structure import PointLoad
    st = lever_state(spec, model, q)
    if not st.ok:
        return None, {"theta": math.nan, "twist": math.nan, "axial_N": math.nan, "torque_Nmm": math.nan,
                      "transmission_deg": math.nan}
    if side == "left":
        other = other_state if other_state is not None else _phantom(st, theta_other)
        nl, _ = drop_link_forces(spec, st, other)
        N, th = nl, st.theta - theta_other
    else:
        other = other_state if other_state is not None else _phantom(st, theta_other)
        _, nr = drop_link_forces(spec, other, st)
        N, th = nr, theta_other - st.theta
    f_rocker = N * st.u                              # tension pulls D toward L
    f_chassis = -N * st.u                            # the link's force on the lever, carried by the bar bearing
    tf = (lambda v: M_MIRROR @ v) if side == "right" else (lambda v: np.asarray(v, float))
    pl = PointLoad("ARB_D", spec.attach, tf(st.D), tf(f_rocker), DROP_LINK, float(N), tf(st.L), BEARING,
                   tf(spec.bearing), tf(f_chassis), "anti-roll bar bearing (drop-link force through the lever; the "
                   "bar torque is reacted by the other side)")
    return pl, {"theta": st.theta, "twist": th, "axial_N": float(N),
                "torque_Nmm": spec.stiffness.k_Nmm_per_rad * th, "transmission_deg": st.transmission_deg}


class _phantom:  # noqa: N801  (a lever state stand-in carrying only the angle)
    def __init__(self, st: Any, theta: float) -> None:
        self.theta, self.rho, self.u = theta, st.rho, st.u


def deflected_axle_poses(axle: Any, loads: Mapping[str, tuple[Any, Any]], rack: float = 0.0,
                         reaction: Any = None, tol: float = 1e-6, max_iter: int = 30
                         ) -> dict[str, tuple[Any, int, Status]]:
    """Both corners of an axle with an ARB under their loads (``loads`` {'left' | 'right': (PatchLoad, static
    PatchLoad)}, vehicle frame of each side): find the wheel travels z_L, z_R at which each corner's locked-spring
    load, with the drop-link force of the bar twist applied, equals F_s0 + k(ℓ0 − ℓ) (s09 route 2). Newton on the
    two residuals with a forward-difference Jacobian (h = 0.05 mm). Returns {side: (pose, iterations, status)}."""
    from suspkin.forces.cases import _pose_at
    from suspkin.forces.structure import corner_loads
    m, k, spec = axle.model, axle.spring_rate, axle.arb
    sides = ("left", "right")
    if not math.isfinite(k) or k <= 0:
        return {s: (None, 0, Status.INPUT_OUT_OF_RANGE) for s in sides}
    p0 = _pose_at(m, 0.0, 0.0, None)
    if not p0.ok:
        return {s: (None, 0, p0.status) for s in sides}
    ell0 = m.system.state(p0.q).sc("s_d")
    F0 = {s: corner_loads(m, p0.q, loads[s][1], side=s, kappa_design=math.inf).spring_force_compression_N
          for s in sides}

    def resid(z: Arr, start: dict[str, Any]) -> tuple[Arr | None, dict[str, Any], Status]:
        poses = {}
        for i, s in enumerate(sides):
            ps = _pose_at(m, float(z[i]), rack, start.get(s))
            if not ps.ok:
                return None, poses, ps.status
            poses[s] = ps
        th = {s: lever_state(spec, m, poses[s].q).theta for s in sides}
        r = np.zeros(2)
        for i, s in enumerate(sides):
            o = sides[1 - i]
            pl, _ = drop_link_point_load(spec, m, poses[s].q, th[o], s)
            if pl is None:
                return None, poses, Status.TRAVEL_LIMIT
            cl = corner_loads(m, poses[s].q, loads[s][0], side=s, reaction=reaction, kappa_design=math.inf,
                              point_loads=[pl])
            if not cl.ok:
                return None, poses, cl.status
            F_have = F0[s] + k * (ell0 - m.system.state(poses[s].q).sc("s_d"))
            r[i] = cl.spring_force_compression_N - F_have
        return r, poses, Status.OK

    z = np.zeros(2)
    poses: dict[str, Any] = {}
    for it in range(1, max_iter + 1):
        r, poses, st = resid(z, poses)
        if r is None:
            return {s: (poses.get(s), it, st) for s in sides}
        Jm = np.zeros((2, 2))
        h = 0.05
        for j in range(2):
            dz = z.copy()
            dz[j] += h
            rj, _, stj = resid(dz, poses)
            if rj is None:
                return {s: (poses.get(s), it, stj) for s in sides}
            Jm[:, j] = (rj - r) / h
        try:
            step = -np.linalg.solve(Jm, r)
        except np.linalg.LinAlgError:
            return {s: (poses.get(s), it, Status.SINGULAR_JACOBIAN) for s in sides}
        z = z + step
        if np.max(np.abs(step)) < tol * max(1.0, float(np.max(np.abs(z)))):
            r, poses, st = resid(z, poses)
            return {s: (poses.get(s), it, st if r is not None else st) for s in sides}
    return {s: (poses.get(s), max_iter, Status.NOT_CONVERGED) for s in sides}


__all__ = ["BEARING", "DROP_LINK", "deflected_axle_poses", "drop_link_point_load"]
