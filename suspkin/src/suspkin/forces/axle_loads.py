"""Axle-level loads for solid axles and twist beams (s09 on the axle's own constraint system; docs/build_notes_parity.md
§1): both wheels' tyre loads act together on one structure, so a solid axle's locators (four-link, Panhard rod,
Watt's linkage, leaf-equivalent links) and a twist beam's bushes carry the sum.

* The springs are locked (temporary constraints, s09), a leaf axle's wind-up driver is kept as the wind-up lock (the
  leaves' wind-up stiffness, D49), and the system is 0-DOF; ``lstsq`` on the scaled Φ̃_qᵀλ̃ = Q (minimum norm).
* Tyre wrench per wheel at the disc contact point (vehicle frame, physical: each wheel's own force). The spin torque of
  the free-rolling part of Fx goes to the wheel's inertia, not the axle (D31). Brake torque is reacted on the axle
  (brakes on the axle housing). Drive torque: ``live_axle`` (default): the wheel torque is reacted in the housing (the
  differential is in it), and with ``final_drive_ratio`` i the propshaft torque on the housing about the pinion
  axis, m_x = −σ (T_L + T_R)/i. T is the drive torque the half shaft puts on each wheel about +y: forward drive spins
  the wheel about +y (s01), and a forward tyre force F_x at the patch needs T = +R F_x (R the patch's height below
  the wheel centre). σ = ``pinion_sense`` is +1 when the propshaft turns clockwise seen from the front, i.e. its spin
  vector points along −x; the propshaft delivers its torque T_p = ΣT/i along that spin vector to the pinion, so to
  the axle assembly: m_x = −σ ΣT/i. For σ = +1 the axle is twisted about −x (the classic live-axle effect that
  unloads the right rear wheel once the body's opposite couple is shared by both axles). With the tyre loads
  prescribed by the load case, the springs hold the couple: the right spring compression rises and the left one
  falls by |m_x| / s (review parity F1; ``tests/unit/test_review_parity.py``). ``inboard`` (de Dion, chassis-mounted differential): the drive torque goes
  to the chassis through the half shafts and is removed from the axle.
* A twist beam's torsional stiffness (``topology.stiffness``) acts as a known pair of moments ∓K_t θ about the beam
  axis on the two halves at the pose's twist θ (as the ARB drop-link force, D43); the locked springs carry the rest.
* Pickups: the force on the chassis at every fixed point (link chassis ends, Panhard / Watt's rod ends, leaf eyes,
  twist-beam bushes, spring seats) read from the constraint blocks (−Φ_cᵀλ, s09); the leaf lateral stiffness reaction
  at the mid-seat point; the leaf wind-up couple. Members: every locator's axial force N = 2λL, tension +; springs.

Result: a ``forces.CornerLoads`` with ``side='axle'`` and ``corner_id`` the two corner ids, so the envelope and the
FEA CSV work unchanged. Equilibrium (s12): the multiplier residual and the whole axle's force and moment balance from
the recovered pickups. Units N, mm, N·mm. Never raises on a solver failure.
"""
from __future__ import annotations

import math
from typing import Any, Mapping

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.forces.structure import (EQUILIBRIUM_TOL, IDEALISATIONS, LARGE_LOAD_FACTOR, CadFrame, CornerLoads,
                                      JointForce, MemberForce, PatchLoad, PickupForce)
from suspkin.solver.constraints import Distance, LinearDriver, MixedDistance, Parallel, PointOnPlane, ScalarDriver
from suspkin.solver.system import ConstraintSystem
from suspkin.status import Status
from suspkin.topology.forces import generalised_force, locked_system, rotation_map

Arr = NDArray[np.float64]
EX, EY = np.eye(3)[0], np.eye(3)[1]
DRIVES = ("live_axle", "inboard")


def cad_frame(ah: Any) -> CadFrame:
    """The CAD frame of an axle file (its ``conventions`` block), identity for ISO 8855."""
    from suspkin.model.frames import frame_rotation
    from suspkin.model.hardpoints import _check_conventions
    res = _check_conventions(ah.conventions, []) if getattr(ah, "conventions", None) else None
    if res is None:
        return CadFrame(np.eye(3))
    frame, units, off = res
    return CadFrame(frame_rotation(frame), units, np.asarray(off, float), frame if isinstance(frame, str) else "CAD")


def _wheel(model: Any, X: Any, side: str) -> tuple[Arr, Arr, Arr]:
    from suspkin.outputs.wheel import contact_point_disc
    from suspkin.topology.axle import _side_wheel
    a, *_ = _side_wheel(X, X, None, side, model.loaded_radius)
    C = X.pt(f"WC_{side}")
    P, _, _ = contact_point_disc(C, a, model.loaded_radius)
    return C, a, P


def beam_twist(model: Any, q: Arr, qd: Arr | None = None) -> tuple[float, float]:
    """Relative rotation θ = θ_L − θ_R of the twist-beam halves about the beam axis (rad, from design, + when the left
    half pitches more nose-up about +y) and its rate along ``qd`` (rad per unit of the driver)."""
    from suspkin.outputs.rigid import upright_twist
    from suspkin.topology.axle import _rotation_from
    Rl = _rotation_from(model, q, model.bodies["left"])
    Rr = _rotation_from(model, q, model.bodies["right"])
    Rrel = Rr.T @ Rl
    th = math.atan2(Rrel[0, 2] - Rrel[2, 0], Rrel[0, 0] + Rrel[2, 2])
    rate = math.nan
    if qd is not None:
        X, V = model.system.state(q), model.system.velocity_state(qd)
        wl = upright_twist(X, V, None, model.bodies["left"]).omega
        wr = upright_twist(X, V, None, model.bodies["right"]).omega
        rate = float((wl - wr) @ EY)
    return th, rate


def axle_loads(model: Any, q: ArrayLike, loads: Mapping[str, PatchLoad], *, drive: str = "live_axle",
               final_drive_ratio: float | None = None, pinion_sense: float = 1.0, cad: CadFrame | None = None,
               travel: Mapping[str, float] | None = None, corner_ids: tuple[str, str] = ("L", "R")) -> CornerLoads:
    """Loads of an axle (``topology.axle.AxleModel``) at the solved coordinates ``q`` for the tyre loads
    ``loads = {'left': PatchLoad, 'right': PatchLoad}`` (vehicle frame, each wheel's own force). See the module
    docstring for the torque reactions. Returns a ``CornerLoads`` (side 'axle')."""
    from suspkin.forces.structure import _failed
    if drive not in DRIVES:
        raise ValueError(f"drive must be one of {DRIVES}")
    travel = dict(travel or {})
    cad = cad or cad_frame(model.hardpoints)
    q = np.asarray(q, float)
    cid = "+".join(corner_ids)

    class _M:                                        # what _failed reads
        hardpoints = type("H", (), {"corner_id": cid})()
    if not np.all(np.isfinite(q)):
        return _failed(None, _M, "axle", travel, Status.INPUT_OUT_OF_RANGE, "non-finite pose coordinates", "truss",
                       "truss")
    if not model.springs:
        return _failed(None, _M, "axle", travel, Status.INPUT_OUT_OF_RANGE, "no springs in the axle file: the vertical "
                       "load has no path (add springs, or a leaf rate)", "truss", "truss")
    S = model.system
    L, pl = locked_system(S, list(model.springs.values()), dict(model.p0), q)
    if "windup" in model.drivers:
        wd = next(c for c in S.constraints if getattr(c, "target_param", "") == "drv:windup")
        pl["drv:windup"] = wd.value(S.state(q)) if hasattr(wd, "value") else float(wd.residual(S.state(q), {
            "drv:windup": 0.0})[0])
        L = ConstraintSystem(L.points, L.scalars, L.fixed, L.constraints + [wd], pl, list(L.signature),
                             upright_keys=L.upright_keys)
    X = S.state(q)
    Q = np.zeros(S.n)
    Fapp, Mapp = np.zeros(3), np.zeros(3)            # applied resultant, moment about the origin
    scale = 0.0
    applied: dict[str, Any] = {"drive": drive, "final_drive_ratio": final_drive_ratio, "topology": model.topology_name}
    T_drive = 0.0
    propshaft_mx = math.nan
    for side, sd in (("left", "L"), ("right", "R")):
        ld = loads.get(side) or PatchLoad()
        vals = [ld.force, ld.moment, ld.body_force, (ld.fx_brake, ld.fx_drive)]
        if not all(np.all(np.isfinite(np.asarray(v, float))) for v in vals):
            return _failed(None, _M, "axle", travel, Status.INPUT_OUT_OF_RANGE, "non-finite load", "truss", "truss")
        C, a, P = _wheel(model, X, sd)
        F, Mo, Fb = (np.asarray(v, float) for v in (ld.force, ld.moment, ld.body_force))
        d = P - C
        tau = lambda fx: float(a @ np.cross(d, fx * EX))   # noqa: E731 - spin torque of an Fx part about +a
        tau_free = tau(F[0] - ld.fx_brake - ld.fx_drive)
        tau_in = tau(ld.fx_drive) if drive == "inboard" else 0.0
        # drive torque of the half shaft on the wheel about +y: minus the tyre force's moment about C, = +R F_x
        T_drive -= float(EY @ np.cross(d, ld.fx_drive * EX))
        Mu = Mo - (tau_free + tau_in) * a
        body = model.bodies.get("axle", model.bodies.get(side))
        carrier = [k for k in body if k in S.points]
        Q += generalised_force(L, q, F, P, carrier, Mu)
        if np.any(Fb):
            Q += generalised_force(L, q, Fb, C, carrier)
        Fapp += F + Fb
        Mapp += np.cross(P, F) + Mu + np.cross(C, Fb)
        scale += float(np.linalg.norm(F) + np.linalg.norm(Fb))
        applied[f"patch_point_{side}_mm"], applied[f"patch_force_{side}_N"] = P, F
        applied[f"spin_torque_free_rolling_{side}_Nmm"] = tau_free
    if drive == "live_axle" and final_drive_ratio and "axle" in model.bodies:
        mx = -pinion_sense * T_drive / float(final_drive_ratio)
        carrier = [k for k in model.bodies["axle"] if k in S.points]
        Q += rotation_map(L, q, carrier).T @ (mx * EX)
        Mapp += mx * EX
        applied["propshaft_reaction_Nmm"] = mx
        propshaft_mx = mx
    elif drive == "live_axle":
        applied["propshaft_reaction_Nmm"] = "not included (no final_drive_ratio)"
    arb_links = _arb_drop_links(model, q, L) if getattr(model.hardpoints, "arb", None) is not None else []
    for lk in arb_links:
        if not lk["ok"]:
            return _failed(None, _M, "axle", travel, Status.TRAVEL_LIMIT, f"ARB: {lk['message']}", "truss", "truss")
        Q += generalised_force(L, q, lk["f"], lk["D"], lk["carrier"])
        scale += abs(lk["N"])
        applied[f"arb_droplink_{lk['side']}_N"] = lk["N"]
    tors = model.notes.get("beam_torsion")
    theta = math.nan
    if tors is not None and "left" in model.bodies:
        theta, _ = beam_twist(model, q)
        mom = tors.value * theta                     # moment on the left half about −y, on the right about +y
        for side, sgn in (("left", -1.0), ("right", 1.0)):
            carrier = [k for k in model.bodies[side] if k in S.points]
            Q += rotation_map(L, q, carrier).T @ (sgn * mom * EY)
        applied["beam_torsion_Nmm"] = mom
        scale += abs(mom) / max(model.loaded_radius, 1.0)
    scale = max(scale, 1e-300)
    J = L.jacobian(q, pl)
    D = L.row_scale(pl)
    Jt = (D[:, None] * J).T
    lam_s, _, rank, sv = np.linalg.lstsq(Jt, Q, rcond=1e-12)
    cond = float(sv[0] / sv[-1]) if sv.size == min(Jt.shape) and sv[-1] > 0 else math.inf
    resid = float(np.linalg.norm(Jt @ lam_s - Q)) / scale
    m_rows, n = J.shape
    if rank < n and resid > 1e-8:
        return _failed(None, _M, "axle", travel, Status.SINGULAR_JACOBIAN,
                       f"the axle structure is a mechanism at this pose (rank {rank} < {n}): the load is not carried "
                       f"(relative residual {resid:.2e})", "truss", "truss")
    lam = D * lam_s
    Pall = L.all_points(q)
    fixed = dict(L.fixed)
    members: list[MemberForce] = []
    chassis: dict[str, Arr] = {}
    labels: dict[str, str] = {}
    joints: list[JointForce] = []
    extras: dict[str, float] = {}
    body_pts = set().union(*[set(v) for v in model.bodies.values()])
    Mbend = np.zeros(3)
    r0 = 0
    for c in L.constraints:
        lc = lam[r0:r0 + c.m]
        r0 += c.m
        forces: dict[str, Arr] = {}
        for k, B in c.jacobian(X, pl):
            if k in Pall:
                forces[k] = forces.get(k, np.zeros(3)) - B.T @ lc
        if isinstance(c, ScalarDriver):
            continue
        if isinstance(c, LinearDriver):              # the wind-up lock: a couple the leaves carry to their eyes
            arm = float(np.linalg.norm(Pall["PN"] - Pall["AC"])) if "PN" in Pall else math.nan
            extras["leaf_windup_moment_Nmm"] = float(lc[0]) * arm
            for k, f in forces.items():
                chassis[f"windup@{k}"] = -f
                labels[f"windup@{k}"] = "leaf wind-up couple (reacted by the leaves at their eyes)"
            continue
        if isinstance(c, Distance) and c.label not in ("axle", "beam", "watts crank"):
            ell = float(np.linalg.norm(X.pt(c.j) - X.pt(c.i)))
            members.append(MemberForce(c.label.replace(" ", "_"), "two_force", c.label.split()[0], c.i, c.j,
                                       float(2.0 * lc[0] * ell), ell, c.label))
            for k, f in forces.items():
                if k in body_pts:
                    pv = Pall[k]
                    joints.append(JointForce(f"{c.label.replace(' ', '_')}_at_{k}", k, "axle", c.label, pv, f,
                                             cad.vector(f), cad.point(pv)))
        if isinstance(c, MixedDistance):
            ell = float(np.linalg.norm(X.pt(c.j) - X.pt(c.i)))
            members.append(MemberForce(c.label.replace(" ", "_"), "two_force", "spring", c.i, c.j,
                                       float(2.0 * lc[0] * ell), ell, f"{c.label} (locked, temporary)"))
        if isinstance(c, Parallel) and "beam twist" in c.label:
            # D48's bending row keeps one component of (AL − S) × (AR − S): not invariant under a rigid rotation of
            # the whole axle, so its forces carry a small net moment to ground (the idealised beam bending path);
            # reported, and taken out of the balance check
            bend = sum((np.cross(Pall[k], f) for k, f in forces.items()), np.zeros(3))
            extras["beam_bending_row_moment_Nmm"] = float(np.linalg.norm(bend))
            Mbend = Mbend + bend
            continue
        if isinstance(c, PointOnPlane):
            chassis[f"lateral@{c.point}"] = -forces[c.point]
            labels[f"lateral@{c.point}"] = "leaf lateral stiffness (at the seats' mid point)"
            Pall[f"lateral@{c.point}"] = Pall[c.point]
            continue
        for k, f in forces.items():
            if k in fixed:
                chassis[k] = chassis.get(k, np.zeros(3)) + f
                labels.setdefault(k, c.label)
    for k in [x for x in chassis if x.startswith("windup@")]:
        Pall[k] = Pall[k.split("@")[1]]
    for lk in arb_links:                             # the bar passes the drop-link force to the chassis (bearings)
        key = f"arb_lever_{lk['side']}"
        chassis[key], labels[key], Pall[key] = -lk["f"], "ARB bar (resultant at the lever end, via the bearings)", lk["L"]
        members.append(MemberForce(f"arb_drop_link_{lk['side']}", "two_force", "arb", f"ARB_D_{lk['side']}",
                                   f"ARB_L_{lk['side']}", float(lk["N"]), float(np.linalg.norm(lk["L"] - lk["D"])),
                                   "ARB drop link (tension +)"))
        joints.append(JointForce(f"arb_drop_link_{lk['side']}_on_axle", f"ARB_D_{lk['side']}", "axle", "arb drop link",
                                 lk["D"], lk["f"], cad.vector(lk["f"]), cad.point(lk["D"])))
        extras[f"arb_droplink_{lk['side']}_N"] = float(lk["N"])
    if arb_links:
        extras["arb_twist_deg"] = math.degrees(arb_links[0]["twist"])
    pickups = {ide: [PickupForce(k, labels.get(k, k), Pall[k] if k not in fixed else fixed[k], f,
                                 cad.point(Pall[k] if k not in fixed else fixed[k]), cad.vector(f), "unique")
                     for k, f in chassis.items()] for ide in IDEALISATIONS}
    spring_f = {m.name: -m.axial_N for m in members if m.body == "spring"}
    Fw = Fapp - sum(chassis.values(), np.zeros(3))
    Mw = Mapp + Mbend - sum((np.cross(Pall[k] if k not in fixed else fixed[k], f) for k, f in chassis.items()),
                            np.zeros(3))
    R = max(model.loaded_radius, 1.0)
    # moments about the origin: refer the moment residual to the axle centre's lever (|AC| small near the origin)
    eq = {"structure": (resid, 0.0), "axle": (float(np.linalg.norm(Fw)) / scale, float(np.linalg.norm(Mw)) / (scale * R))}
    extras.update({f"spring_force_compression_{k}_N": v for k, v in spring_f.items()})
    if math.isfinite(propshaft_mx):
        extras["propshaft_reaction_Nmm"] = float(propshaft_mx)
    if math.isfinite(theta):
        extras["beam_twist_deg"] = math.degrees(theta)
        extras["beam_torsion_moment_Nmm"] = float(applied["beam_torsion_Nmm"])
    res = CornerLoads(Status.OK, "", cid, "axle", travel, "truss", "truss", applied, members, joints, pickups,
                      float(sum(spring_f.values())) if spring_f else math.nan, math.nan, np.full(3, np.nan),
                      np.full(3, np.nan), eq, cond, int(rank), m_rows, extras=extras)
    if rank < m_rows:
        res.placards.append("REDUNDANT_CONSTRAINTS")
        res.warnings.append(f"REDUNDANT_CONSTRAINTS: {m_rows - rank} redundant row(s): minimum-norm loads (s09)")
    two = [abs(mf.axial_N) for mf in members]
    if two and max(two) > LARGE_LOAD_FACTOR * scale:
        res.placards.append("LARGE_LOAD")
        res.warnings.append(f"LARGE_LOAD: largest link load {max(two):.4g} N exceeds {LARGE_LOAD_FACTOR:g} x the "
                            f"applied load {scale:.4g} N")
    worst = max(max(v) for v in eq.values())
    if not worst <= EQUILIBRIUM_TOL:
        res.status = Status.ACCURACY_LOST
        res.message = f"equilibrium self-check failed: largest relative residual {worst:.2e} (s12)"
        res.warnings.append(res.message)
    return res


def _arb_drop_links(model: Any, q: Arr, L: Any) -> list[dict[str, Any]]:
    """Drop-link forces of an axle file's anti-roll bar at the pose ``q`` (review parity F4): the bar twist
    θ_tw = θ_L + θ_R (``arb.kinematics.axle_level_arb``: the right lever measured about the mirrored axis), the
    restoring torque −K θ_tw on each lever about its own axis, and from lever equilibrium the drop-link tension
    N = −T / (ê·(ρ × û_LD)) (``arb.kinematics.drop_link_forces``). The force on the axle body at D is N û (û from D
    to the lever end L)."""
    from suspkin.arb.kinematics import _rigid_bodies, attachment_points, lever_state, mirrored_spec
    spec = model.hardpoints.arb
    out = []
    states = {}
    for side, sp in (("left", spec), ("right", mirrored_spec(spec, model))):
        states[side] = (sp, lever_state(sp, model, q))
    tw = states["left"][1].theta + states["right"][1].theta
    K = spec.stiffness.k_Nmm_per_rad
    for side, (sp, st) in states.items():
        if not st.ok:
            out.append({"ok": False, "message": st.message, "side": side})
            continue
        den = float(sp.axis @ np.cross(st.rho, -st.u))
        N = (K * tw) / den if den != 0.0 else math.inf
        names = set(attachment_points(sp.attach, model))
        body = next(b for b in _rigid_bodies(model).values() if names <= b)
        out.append({"ok": True, "side": side, "N": N, "f": N * st.u, "D": st.D, "L": st.L, "twist": tw,
                    "carrier": [k for k in body if k in L.points]})
    return out


def axle_spring_rates(model: Any, rates: Mapping[str, float] | float | None = None) -> dict[str, float]:
    """Spring rate (N/mm) per spring of an axle: ``rates`` (one value for all, or {name: rate}), else the leaf model
    (``topology.stiffness.leaf_rate``), else the axle file's ``vehicle.spring_rate_N_per_mm`` (number or mapping by
    spring name). NaN when unknown."""
    v = model.hardpoints.vehicle.get("spring_rate_N_per_mm") if rates is None else rates
    out: dict[str, float] = {}
    for name in model.springs:
        k = math.nan
        if name in model.notes.get("spring_models", {}):
            k = float(model.notes["spring_models"][name].value)
        if isinstance(v, Mapping) and name in v:
            k = float(v[name])
        elif isinstance(v, (int, float)) and not name.startswith("leaf_"):
            k = float(v)
        out[name] = k
    return out


def axle_roll_stiffness(model: Any, pose: Any, rates: Mapping[str, float], arb: Any = None) -> dict[str, float]:
    """s05 general form: K_φ = Σ k_i (∂x_i/∂φ)² (+ K_t (∂θ/∂φ)² of a twist beam) (+ K_bar (∂θ_tw/∂φ)² of an
    anti-roll bar, ``arb.kinematics.axle_level_arb``; default the axle file's own ``arb`` block, review parity F4),
    N·mm/rad, from the roll column of the solved axle; with the spring-only, beam-only and ARB parts and the heave
    wheel rate per side (s05: for a beam axle the spring rate with the spring track)."""
    S = model.system
    dphi = -1.0 / model.track_wc                     # body roll per unit roll driver (rad/mm), s01
    qr, qh = pose.qd["roll"], pose.qd["heave"]
    ks, kh = 0.0, 0.0
    for name, sc in model.springs.items():
        k = rates.get(name, math.nan)
        i = S.index(sc)
        ks += k * (float(qr[i]) / dphi) ** 2
        kh += k * float(qh[i]) ** 2
    kb = 0.0
    tors = model.notes.get("beam_torsion")
    if tors is not None:
        _, rate = beam_twist(model, pose.q, qr)
        kb = tors.value * (rate / dphi) ** 2
    ka = 0.0
    spec = arb if arb is not None else getattr(model.hardpoints, "arb", None)
    if spec is not None:
        from suspkin.arb.kinematics import axle_level_arb
        ka = float(axle_level_arb(spec, model, pose)["k_phi_Nmm_per_rad"])
    return {"k_phi_springs_Nmm_per_rad": ks, "k_phi_beam_Nmm_per_rad": kb, "k_phi_arb_Nmm_per_rad": ka,
            "k_phi_Nmm_per_rad": ks + kb + ka, "heave_rate_N_per_mm": kh}


__all__ = ["axle_loads", "axle_spring_rates", "axle_roll_stiffness", "beam_twist", "cad_frame", "DRIVES"]


# ----------------------------------------------------------------------------------------------- load cases

def corner_ids(axle_name: str) -> tuple[str, str]:
    """Corner ids of an axle-level axle (s01 names): FL/FR or RL/RR."""
    return ("FL", "FR") if axle_name == "front" else ("RL", "RR")


def axle_from_axle_file(ah: Any, spring_rates: Mapping[str, float] | float | None = None,
                        name: str | None = None) -> Any:
    """A ``forces.cases.Axle`` for an axle-level topology (``suspkin.axle/1``): its ``model`` is the AxleModel. Track
    (contact), kinematic RC height, heave motion ratio, spring rate, roll stiffness by the s05 general form (springs,
    leaf rates, the twist-beam torsion and the file's anti-roll bar), wheel-centre height; ``kappa_design`` of the locked structure."""
    from suspkin.forces.cases import Axle, LoadCaseError
    from suspkin.topology.axle import axle_outputs, build_axle, load_axle, solve_axle
    if isinstance(ah, (str, bytes)) or hasattr(ah, "__fspath__"):
        ah = load_axle(ah)
    model = build_axle(ah)
    pose = solve_axle(model)
    if not pose.ok:
        raise LoadCaseError(f"{ah.name}: design pose of the axle does not solve ({pose.status.value})")
    out = axle_outputs(pose)
    rates = axle_spring_rates(model, spring_rates)
    ks = axle_roll_stiffness(model, pose, rates)
    X = model.system.state(pose.q)
    T = float(np.linalg.norm(_wheel(model, X, "L")[2][:2] - _wheel(model, X, "R")[2][:2]))
    rc = out.get("roll_centre_z_mm") if "axle" in model.bodies else out.get("krc_z_mm")
    mr = [out.get(f"spring_mr_heave_{s}", math.nan) for s in ("L", "R")]
    mr_v = float(np.nanmean(mr)) if np.any(np.isfinite(mr)) else math.nan
    k_mean = float(np.nanmean(list(rates.values()))) if rates and np.any(np.isfinite(list(rates.values()))) else math.nan
    an = name or ah.axle or "rear"
    S = model.system
    L, pl = locked_system(S, list(model.springs.values()), dict(model.p0), model.q0) if model.springs else (None, None)
    kap = math.inf
    if L is not None:
        J = L.row_scale(pl)[:, None] * L.jacobian(model.q0, pl)
        sv = np.linalg.svd(J, compute_uv=False)
        kap = float(sv[0] / sv[-1]) if sv[-1] > 0 else math.inf
    a = Axle(an, model, cad_frame(ah), {cid: sd for cid, sd in zip(corner_ids(an), ("left", "right"))}, T,
             float(rc) if rc is not None else math.nan, mr_v, k_mean, 0.5 * ks["heave_rate_N_per_mm"],
             ks["k_phi_Nmm_per_rad"], float(0.5 * (X.pt("WC_L")[2] + X.pt("WC_R")[2])), kap, None)
    a.arb = getattr(ah, "arb", None)
    a.arb_roll_stiffness_Nmm_per_rad = ks["k_phi_arb_Nmm_per_rad"]
    a.spring_rates = rates                          # type: ignore[attr-defined]
    a.drive = dict(ah.vehicle.get("drive") or {})   # type: ignore[attr-defined]
    return a


def is_axle_level(axle: Any) -> bool:
    """True when a ``forces.cases.Axle`` wraps an axle-level model (solid axle, twist beam)."""
    return hasattr(getattr(axle, "model", None), "bodies")


def _pose(model: Any, heave: float, roll_drv: float, start: Any = None) -> Any:
    from suspkin.topology.axle import solve_axle
    phi = -math.degrees(math.asin(max(-1.0, min(1.0, roll_drv / model.track_wc))))
    return solve_axle(model, None if start is None else start.q, heave, phi)


def axle_deflected_pose(axle: Any, loads: Mapping[str, PatchLoad], static: Mapping[str, PatchLoad],
                        drive: Mapping[str, Any] | None = None, tol: float = 1e-6, max_iter: int = 50
                        ) -> tuple[Any, int, Status]:
    """Pose of an axle under ``loads`` with every spring deflected (s09 route 2, the axle's two freedoms heave and
    roll): the static spring forces hold ``static`` at design (design = static ride height, an assumption); Newton on
    (heave, roll) with dF_spring/d(var) = −k ∂ℓ/∂var until the locked-spring loads equal F_0 + k(ℓ_0 − ℓ)."""
    m = axle.model
    rates = getattr(axle, "spring_rates", {})
    if not rates or not all(math.isfinite(k) and k > 0 for k in rates.values()):
        return None, 0, Status.INPUT_OUT_OF_RANGE
    kw = _drive_kw(drive)
    p0 = _pose(m, 0.0, 0.0)
    st0 = axle_loads(m, p0.q, static, **kw)
    if not st0.ok:
        return p0, 0, st0.status
    names = list(m.springs)
    F0 = np.array([st0.extras[f"spring_force_compression_spring_{n}_N"] for n in names])
    l0 = np.array([float(p0.q[m.system.index(m.springs[n])]) for n in names])
    k = np.array([rates[n] for n in names])
    var = np.zeros(2)                               # heave (mm), roll driver z_L − z_R (mm)
    pose = p0
    for it in range(1, max_iter + 1):
        pose = _pose(m, var[0], var[1], pose)
        if not pose.ok:
            return pose, it, pose.status
        r = axle_loads(m, pose.q, loads, **kw)
        if not r.ok:
            return pose, it, r.status
        idx = [m.system.index(m.springs[n]) for n in names]
        ell = np.array([float(pose.q[i]) for i in idx])
        have = F0 + k * (l0 - ell)
        need = np.array([r.extras[f"spring_force_compression_spring_{n}_N"] for n in names])
        Jm = np.column_stack([-k * np.array([float(pose.qd[d][i]) for i in idx]) for d in ("heave", "roll")])
        dv, *_ = np.linalg.lstsq(Jm, need - have, rcond=None)
        var = var + dv
        if np.max(np.abs(dv)) < tol * max(1.0, float(np.max(np.abs(var)))):
            pose = _pose(m, var[0], var[1], pose)
            return pose, it, pose.status
    return pose, max_iter, Status.NOT_CONVERGED


def missing_spring_rates(axle: Any) -> list[str]:
    """Spring names of an axle-level axle without a finite positive rate (the deflected pose needs them all)."""
    rates = getattr(axle, "spring_rates", {}) or {}
    return [n for n in axle.model.springs if not (math.isfinite(rates.get(n, math.nan)) and rates.get(n, 0.0) > 0)]


def _drive_kw(drive: Mapping[str, Any] | None) -> dict[str, Any]:
    d = dict(drive or {})
    return {"drive": str(d.get("type", "live_axle")), "final_drive_ratio": d.get("final_drive_ratio"),
            "pinion_sense": float(d.get("pinion_sense", 1.0))}


def run_axle_case(axle: Any, case: Any, tyres: Mapping[str, Any], envelope: Mapping[str, Any]) -> list[Any]:
    """Every pose of one case on an axle-level axle (``forces.cases.run_cases``): the case pose (ride, explicit heave
    or deflected under both wheels' loads) and the envelope heaves. Returns ``CaseResult``s (corner 'RL+RR')."""
    from suspkin.forces.cases import CaseResult, CornerTyreLoad
    m = axle.model
    ids = corner_ids(axle.name)
    by_side = {"left": tyres.get(ids[0]), "right": tyres.get(ids[1])}
    static = {sd: (t.static_load if t is not None and t.static_load is not None else PatchLoad()) for sd, t in
              by_side.items()}
    loads = {sd: (t.load if t is not None else static[sd]) for sd, t in by_side.items()}
    kw = _drive_kw(getattr(axle, "drive", None))
    rep = next((t for t in by_side.values() if t is not None), None)
    tyre = CornerTyreLoad("+".join(ids), axle.name, "axle", loads["left"], rep.static_fz_N if rep else math.nan,
                          [p for t in by_side.values() if t is not None for p in t.placards], None)
    jobs: list[tuple[str, float]] = [("case", case.bump_mm if case.bump_mm is not None else 0.0)]
    for b in envelope.get("bump_mm", [0.0]):
        if b != 0.0 or case.pose == "deflected" or case.bump_mm is not None:
            jobs.append(("envelope", float(b)))
    out = []
    for kind, b in jobs:
        it = 0
        if kind == "case" and case.pose == "deflected" and case.bump_mm is None:
            pose, it, st = axle_deflected_pose(axle, loads, static, getattr(axle, "drive", None))
            src = "deflected"
            if pose is not None and pose.ok:
                b = float(pose.travel.get("heave", math.nan))
        else:
            pose = _pose(m, b, 0.0)
            st = pose.status
            src = "envelope" if kind == "envelope" else ("explicit" if case.bump_mm is not None else case.pose)
        if pose is None or not pose.ok:
            cl = axle_loads(m, np.full(m.system.n, np.nan), loads, corner_ids=ids, **kw)
            cl.status, cl.message = st, f"pose did not solve ({st.value})"
            bad = missing_spring_rates(axle)
            if pose is None and bad:                 # review parity F9: name the missing input
                cl.message = (f"deflected pose needs every spring rate: none for {bad} (set "
                              "vehicle.spring_rate_N_per_mm in the axle file, a number or {spring: rate}, or a leaf "
                              "rate; or use pose: ride / bump_mm)")
        else:
            cl = axle_loads(m, pose.q, loads, cad=axle.cad, travel={"bump_mm": b, "rack_mm": 0.0}, corner_ids=ids,
                            **kw)
            cl.placards += [p.split(":")[0] for p in tyre.placards]
            cl.warnings += tyre.placards
        out.append(CaseResult(case.name, "+".join(ids), axle.name, "axle", b, 0.0, src, tyre, cl, it))
    return out


__all__ += ["axle_from_axle_file", "axle_deflected_pose", "run_axle_case", "is_axle_level", "corner_ids"]
