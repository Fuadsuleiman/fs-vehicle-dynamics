"""Corner loads for every corner topology from its own constraint system (s09 "Quasi-static link loads from Lagrange
multipliers", "Over-constrained wishbones and the mount load split", "Single loads by virtual power and temporary
constraints").

The double wishbone keeps its dedicated structure (``forces.structure.build_structure``: truss arms, brackets, rocker
truss). Every other corner topology (MacPherson, multilink, trailing and semi-trailing arm) is solved here on the
kinematic model itself, with the drivers replaced by temporary locks on the spring/damper length and the rack (s09),
so the structure is the topology's own 0-DOF constraint set and needs no per-topology code:

* Φ̃_qᵀ λ̃ = Q with the rows scaled as in the solver (s06), ``numpy.linalg.lstsq`` (minimum norm, s09); λ = D λ̃;
* the force a constraint puts on any point it names (moving or chassis) is −Φ_rᵀλ (s09 sign rule), so the force on a
  **chassis pickup** from a link, a strut top mount (cylindrical rows) or a spring end is read directly from the
  constraint's block for that fixed point;
* a body turning about a fixed chassis axis (an A-arm, the trailing arm, an arm carrying a damper) is the set of its
  plane + sphere and Form L rows; the chassis takes −Σf and −Σ(r − A) × f of the forces those rows put on the moving
  points (rigid-body equilibrium of the arm). That wrench (no moment about the axis: a frictionless revolute) is split
  between the two bush pickups A, B: F_B⊥ = (M_A × d)/|d|², the axial thrust per idealisation (s09): ``truss`` (an arm
  whose only moving point is its ball joint: two pin-ended legs, unique, = the double-wishbone default),
  ``spherical_inline`` (all thrust at the front bush, ADAMS) or ``equal``; an arm that carries more than its ball joint
  (a trailing arm, a damper on an arm) has no truss split and reports ``equal`` under the ``truss`` key;
* the rack lock gives the rack force, the s_d lock the spring/damper force (compression +), and the MacPherson
  cylindrical rows the strut side load (the transverse top-mount force) and the strut bending moment at the point
  SL, |(ST − SL) × F_side|: the moment the strut carries at whatever point SL is (the knuckle clamp when SL is
  the clamp; at a lower spring seat it is the moment there, not at the clamp). The spring is taken coaxial with the
  strut (its force acts along ST − SL), so an offset or inclined spring, the usual way to reduce the side load,
  cannot be represented: model its line separately (review parity F14).

Checks (s12): the multiplier residual, the carrier's force and moment balance from the recovered joint forces, and the
whole corner's balance from the recovered chassis pickups, all relative to the applied load. Units N, mm, N·mm; every
vector in the vehicle frame of the corner's side (right corners solved on the left template and mirrored, s01) and in
the CAD frame. Never raises on a solver failure.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.forces.structure import (EQUILIBRIUM_TOL, HARD_KAPPA, IDEALISATIONS, LARGE_LOAD_FACTOR, M_MIRROR,
                                      SOFT_KAPPA_FACTOR, CadFrame, CornerLoads, JointForce, MemberForce, PatchLoad,
                                      PickupForce, PointLoad, TorqueReaction, _failed, _transmission_placard,
                                      upright_wrench)
from suspkin.outputs.transmission import TransmissionConfig
from suspkin.solver.constraints import (Distance, FormB, FormL, MixedDistance, Parallel, PlaneSphere, RackPrismatic,
                                        ScalarDriver)
from suspkin.status import Status
from suspkin.topology.forces import INTERNAL, generalised_force, locked_system

Arr = NDArray[np.float64]


@dataclass
class _Shim:
    """What ``structure.upright_wrench`` reads from a Structure: the model and the kinematic coordinates."""

    model: Any
    q_kin: Arr


def _snake(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


def _axis_tag(c: Any) -> str:
    """'lower_arm' from 'lower_arm revolute (LBJ about LF-LR)'; the Form L label otherwise."""
    m = re.match(r"\s*(\S+) revolute", c.label)
    return m.group(1) if m else _snake(c.label)


def arm_bodies(model: Any) -> dict[str, tuple[str, str, str]]:
    """Moving bodies that turn about a fixed chassis axis, by name: {name: (moving point M, pivot A, pivot B)} (the
    plane + sphere rows of ``topology.base.revolute``). A point load on such a body maps onto M by Form L (s06)."""
    out: dict[str, tuple[str, str, str]] = {}
    for c in model.system.constraints:
        if isinstance(c, PlaneSphere):
            m = re.search(r"\((\S+) about (\S+)-(\S+)\)", c.label)
            if m:
                out[_axis_tag(c)] = (m.group(1), m.group(2), m.group(3))
    return out


def _arm_point_map(system: Any, q: Arr, X: Arr, M: str, A: Arr, B: Arr) -> Arr:
    """∂X/∂q (3 × n) of a point X rigid on a body turning about the fixed axis A → B with moving point M (Form L)."""
    st = system.state(q)
    e = (B - A) / np.linalg.norm(B - A)
    foot = A + ((st.pt(M) - A) @ e) * e
    al, _ = FormL.coefficients(X, foot, e, st.pt(M))
    fl = FormL("__X", foot, e, M, al)
    C = np.zeros((3, system.n))
    for key, blk in fl.jacobian(st, {}):
        if key == M:
            C[:, system.index(M)] = -blk
    return C


def _locked(model: Any, q: Arr) -> tuple[Any, dict[str, float]]:
    S = model.system
    p = dict(model.p0)
    for d in model.drivers:
        if d != "ground_contact":
            p[f"drv:{d}"] = model.driver_value(q, d)
    return locked_system(S, [s for s in ("s_d", "rack") if s in S.scalars], p, q)


def design_condition_generic(model: Any) -> float:
    """Scaled condition number of the locked structure at design (s12 soft placard reference)."""
    L, pl = _locked(model, np.asarray(model.q0, float))
    J = L.row_scale(pl)[:, None] * L.jacobian(model.q0, pl)
    sv = np.linalg.svd(J, compute_uv=False)
    return float(sv[0] / sv[-1]) if sv[-1] > 0 else math.inf


def _pivots(fixed: Mapping[str, Arr], A: Arr, e: Arr) -> tuple[str, str] | None:
    on = [k for k, r in fixed.items() if np.linalg.norm(np.cross(r - A, e)) < 1e-6]
    if len(on) < 2:
        return None
    best = max(((a, b) for i, a in enumerate(on) for b in on[i + 1:]),
               key=lambda ab: float(np.linalg.norm(fixed[ab[0]] - fixed[ab[1]])))
    a, b = best
    return (a, b) if fixed[a][0] >= fixed[b][0] else (b, a)      # front pivot first (spherical in the ADAMS split)


def generic_corner_loads(model: Any, q: ArrayLike, load: PatchLoad, *, side: str = "left",
                         reaction: TorqueReaction | None = None, idealisation: str = "truss",
                         cad: CadFrame | None = None, travel: Mapping[str, float] | None = None,
                         kappa_design: float | None = None, transmission: TransmissionConfig | None = None,
                         point_loads: Sequence[PointLoad] = ()) -> CornerLoads:
    """``forces.corner_loads`` for a non-double-wishbone corner (module docstring). ``point_loads`` act on the carrier
    ('upright' / 'carrier') or on an arm named by ``arm_bodies`` (e.g. 'lower_arm', 'A1'); the ARB drop link."""
    reaction = reaction or TorqueReaction()
    travel = dict(travel or {})
    cad = cad or CadFrame(np.eye(3))
    q = np.asarray(q, float)
    arm_model = "truss"
    if not np.all(np.isfinite(q)):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite pose coordinates", arm_model,
                       idealisation)
    vals = [load.force, load.moment, load.body_force, (load.fx_brake, load.fx_drive)]
    if not all(np.all(np.isfinite(np.asarray(v, float))) for v in vals):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite load", arm_model, idealisation)
    pls = [pl.template(side) for pl in point_loads]
    if not all(np.all(np.isfinite(np.asarray(pl.force, float))) and np.all(np.isfinite(np.asarray(pl.position, float)))
               for pl in pls):
        return _failed(None, model, side, travel, Status.INPUT_OUT_OF_RANGE, "non-finite point load", arm_model,
                       idealisation)
    S = model.system
    L, pl_ = _locked(model, q)
    tl = load.mirrored() if side == "right" else load
    w = upright_wrench(_Shim(model, q), tl, reaction)       # type: ignore[arg-type]
    carrier = [k for k in model.upright_keys if k in S.points]
    Q = generalised_force(L, q, w.force, w.point, carrier, w.moment)
    if np.any(w.body_force):
        Q = Q + generalised_force(L, q, w.body_force, w.wheel_centre, carrier)
    arms = arm_bodies(model)
    Pall = L.all_points(q)
    car_set = set(carrier)
    arm_loads: list[tuple[str, Arr, Arr, str, Arr, Arr]] = []      # point loads carried by an arm to its joint
    for pl in pls:
        pos, f = np.asarray(pl.position, float), np.asarray(pl.force, float)
        body = pl.body
        if body.startswith("points:"):                   # the generic attachment: its points' body
            pts = body[7:].split(",")
            body = "upright" if all(k in car_set or k in L.fixed for k in pts) else next(
                (t for t, (M, a, b) in arms.items() if M in pts), body)
        if body in ("upright", "carrier", "knuckle", "strut", "arm"):
            Q = Q + generalised_force(L, q, f, pos, carrier)
        elif body in arms:
            M, a, b = arms[body]
            fM = _arm_point_map(L, q, pos, M, Pall[a], Pall[b]).T @ f
            Q = Q + fM
            arm_loads.append((M, Pall[a], fM[L.index(M)], pl.name, pos, f))
        else:
            raise ValueError(f"point load {pl.name}: body must be 'upright' or one of {sorted(arms)}, got {pl.body!r}")
    scale_F = max(float(np.linalg.norm(w.force) + np.linalg.norm(w.body_force))
                  + sum(float(np.linalg.norm(np.asarray(pl.force, float))) for pl in pls),
                  float(np.linalg.norm(w.moment)) / max(model.loaded_radius, 1.0), 1e-300)
    J = L.jacobian(q, pl_)
    D = L.row_scale(pl_)
    Jt = (D[:, None] * J).T
    lam_s, _, rank, sv = np.linalg.lstsq(Jt, Q, rcond=1e-12)
    cond = float(sv[0] / sv[-1]) if sv.size == min(Jt.shape) and sv[-1] > 0 else math.inf
    resid = float(np.linalg.norm(Jt @ lam_s - Q)) / scale_F
    m_rows, n = J.shape
    if rank < n and resid > 1e-8:
        return _failed(None, model, side, travel, Status.SINGULAR_JACOBIAN,
                       f"the {model.topology_name} structure is a mechanism at this pose (rank {rank} < {n}): the load "
                       f"is not carried (relative residual {resid:.2e}); a corner needs a spring/damper (or a locked "
                       "wheel) for a vertical load", arm_model, idealisation)
    lam = D * lam_s
    mirror = side == "right"

    def V(v: Arr) -> Arr:
        return M_MIRROR @ np.asarray(v, float) if mirror else np.asarray(v, float)

    X = L.state(q)
    fixed = dict(L.fixed)
    car = set(carrier)
    members: list[MemberForce] = []
    chassis: dict[str, Arr] = {}                     # force on the chassis at a fixed point (template)
    chassis_lbl: dict[str, list[str]] = {}
    joint_f: dict[tuple[str, str], Arr] = {}         # (source, carrier point) -> force on the carrier
    axes: dict[tuple, dict[str, Any]] = {}
    spring = rack_force = math.nan
    side_load = bending = math.nan
    f_top = np.zeros(3)
    tie_tri = None
    r0 = 0
    for c in L.constraints:
        lc = lam[r0:r0 + c.m]
        r0 += c.m
        blocks = [(k, B) for k, B in c.jacobian(X, pl_) if k in Pall]
        forces: dict[str, Arr] = {}
        for k, B in blocks:                              # a point may appear in several blocks (Parallel's vectors)
            forces[k] = forces.get(k, np.zeros(3)) - B.T @ lc
        if isinstance(c, ScalarDriver):
            if c.scalar == "rack":
                pass
            elif c.scalar == "s_d":
                spring = float(-lc[0])
            continue
        if isinstance(c, (PlaneSphere, FormL)):
            A = c.A if isinstance(c, PlaneSphere) else c.O
            e = c.e / np.linalg.norm(c.e)
            e = e if (e[np.argmax(np.abs(e))] > 0) else -e
            foot = A - (A @ e) * e
            key = tuple(np.round(np.concatenate([e, foot]), 6))
            g = axes.setdefault(key, {"A": A, "e": e, "forces": [], "tag": None, "formL": False, "points": set()})
            if isinstance(c, PlaneSphere):
                g["tag"] = g["tag"] or _axis_tag(c)
            else:
                g["formL"] = True
            for k, f in forces.items():
                g["forces"].append((k, f))
                g["points"].add(k)
            continue
        internal = (isinstance(c, Distance) and c.label in INTERNAL) or isinstance(c, FormB) or \
            (all(k in car for k in forces) and not isinstance(c, (Parallel, MixedDistance)))
        if isinstance(c, Distance) and not internal:
            N = float(2.0 * lc[0] * np.linalg.norm(X.pt(c.j) - X.pt(c.i)))
            nm = _snake(c.label)
            if any(mf.name == nm for mf in members):
                nm = f"{nm}_{c.i}_{c.j}"
            body = "tie_rod" if "tie rod" in c.label else ("toe_link" if "toe link" in c.label else nm)
            members.append(MemberForce(nm, "two_force", body, c.i, c.j, N,
                                       float(np.linalg.norm(X.pt(c.j) - X.pt(c.i))), c.label))
            if "tie rod" in c.label:
                tie_tri = forces.get("TRI")
        if isinstance(c, MixedDistance):
            ell = float(np.linalg.norm(X.pt(c.j) - X.pt(c.i)))
            nm = "strut" if model.topology_name == "macpherson" else "spring_damper"
            members.append(MemberForce(nm, "two_force", "damper", c.i, c.j, float(2.0 * lc[0] * ell), ell,
                                       f"{c.label} (locked, temporary)"))
        if isinstance(c, Parallel) and "strut" in c.label and "ST" in forces:
            f_top = -forces["ST"]                        # force of the top mount on the strut (and the knuckle)
        if isinstance(c, RackPrismatic):
            continue                                     # the rack housing: reported through the tie rod at TRI
        if internal:
            continue
        for k, f in forces.items():
            if k in fixed:
                chassis[k] = chassis.get(k, np.zeros(3)) + f
                chassis_lbl.setdefault(k, []).append(c.label)
            elif k in car:
                src = ("strut_guide" if isinstance(c, Parallel) else
                       (("strut" if model.topology_name == "macpherson" else "spring_damper")
                        if isinstance(c, MixedDistance) else _snake(c.label)))
                joint_f[(src, k)] = joint_f.get((src, k), np.zeros(3)) + f
    if tie_tri is not None and "TRI" in S.points:
        chassis["TRI"] = tie_tri                         # tie rod on the rack: housing + steering (DW convention)
        chassis_lbl["TRI"] = ["tie-rod inner (rack: housing + steering)"]
        e_r = model.hardpoints.topology.rack_axis / np.linalg.norm(model.hardpoints.topology.rack_axis)
        rack_force = float(e_r @ tie_tri)
    if np.any(f_top):
        side_load = float(np.linalg.norm(f_top))
        bending = float(np.linalg.norm(np.cross(X.pt("ST") - X.pt("SL"), f_top)))
    # a point load on an arm: the arm passes its share to the ball joint (in the joint force) and the rest to its
    # pivots; as forces the arm group exerts: fM on the joint point, −f on the loaded point (arm equilibrium)
    for M, A0, fM, nm, pos, f in arm_loads:
        for g in axes.values():
            if M in g["points"] and np.linalg.norm(np.cross(A0 - g["A"], g["e"])) < 1e-6:
                g["forces"] += [(M, fM), (nm, -f)]
                Pall[nm] = pos
                break
    # bodies on fixed axes: chassis wrench split to the two pivots
    axis_pk: dict[str, dict[str, Arr]] = {ide: {} for ide in IDEALISATIONS}
    axis_ide: dict[str, str] = {}
    pivot_labels: dict[str, str] = {}
    for g in axes.values():
        piv = _pivots(fixed, g["A"], g["e"])
        tag = g["tag"] or "arm"
        F = -sum((f for _, f in g["forces"]), np.zeros(3))
        if piv is None:
            continue
        a, b = piv
        Aa, Bb = fixed[a], fixed[b]
        Mo = -sum((np.cross(Pall[k] - Aa, f) for k, f in g["forces"]), np.zeros(3))
        d = Bb - Aa
        e = d / np.linalg.norm(d)
        Fb_perp = np.cross(Mo, d) / (d @ d)
        Fa_perp = (F - (F @ e) * e) - Fb_perp
        ax = float(F @ e)
        single = (not g["formL"]) and len(g["points"]) == 1 and len(g["forces"]) == len(
            [k for k, _ in g["forces"] if k in g["points"]])            # a point load on the arm: no truss legs
        if single:
            G = Pall[next(iter(g["points"]))]
            ua, ub = (G - Aa) / np.linalg.norm(G - Aa), (G - Bb) / np.linalg.norm(G - Bb)
            Nab, *_ = np.linalg.lstsq(np.column_stack([ua, ub]), F, rcond=None)
            truss = {a: Nab[0] * ua, b: Nab[1] * ub}
            for pv, Nk in ((a, Nab[0]), (b, Nab[1])):
                Gk = next(iter(g["points"]))
                members.append(MemberForce(f"{tag}_leg_{pv}", "two_force", tag, Gk, pv, float(Nk),
                                           float(np.linalg.norm(G - fixed[pv])), f"{tag} leg {Gk}-{pv} (truss)"))
        else:
            truss = {a: Fa_perp + 0.5 * ax * e, b: Fb_perp + 0.5 * ax * e}
        axis_pk["truss"].update(truss)
        axis_pk["spherical_inline"].update({a: Fa_perp + ax * e, b: Fb_perp})
        axis_pk["equal"].update({a: Fa_perp + 0.5 * ax * e, b: Fb_perp + 0.5 * ax * e})
        axis_ide[a] = axis_ide[b] = "truss" if single else "equal"
        pivot_labels[a], pivot_labels[b] = f"{tag} pivot {a} (front)", f"{tag} pivot {b} (rear)"
        for k in g["points"]:
            if k in car and not (g["formL"] and all(p in car for p in g["points"])):
                src = f"{tag}_ball_joint" if single else tag
                fk = sum((f for kk, f in g["forces"] if kk == k), np.zeros(3))
                joint_f[(src, k)] = joint_f.get((src, k), np.zeros(3)) + fk
    for pl in pls:                                       # known element forces (drop link): member + reaction
        if pl.member:
            members.append(MemberForce(pl.member, "two_force", pl.member, pl.name, pl.reaction or "-",
                                       float(pl.axial_N), float(np.linalg.norm(np.asarray(pl.other_end, float)
                                                                               - np.asarray(pl.position, float)))
                                       if pl.other_end is not None else math.nan,
                                       f"{pl.member} (known force from its element)"))
    joints: list[JointForce] = []
    for (src, k), f in joint_f.items():
        pv, fv = V(Pall[k]), V(f)
        joints.append(JointForce(f"{src}_at_{k}", k, "carrier", src, pv, fv, cad.vector(fv), cad.point(pv)))
    for pl in pls:
        pv, fv = V(np.asarray(pl.position, float)), V(np.asarray(pl.force, float))
        joints.append(JointForce(f"{pl.member or pl.name}_on_{pl.body}", pl.name, pl.body, pl.member or pl.name, pv,
                                 fv, cad.vector(fv), cad.point(pv)))
    pickups: dict[str, list[PickupForce]] = {}
    for ide in IDEALISATIONS:
        lst = []
        for k, f in list(axis_pk[ide].items()) + list(chassis.items()):
            pv, fv = V(fixed[k] if k in fixed else Pall[k]), V(f)
            idl = (ide if ide != "truss" else axis_ide[k]) if k in axis_pk[ide] else "unique"
            lab = pivot_labels.get(k) or "; ".join(dict.fromkeys(chassis_lbl.get(k, [k])))
            lst.append(PickupForce(k, lab, pv, fv, cad.point(pv), cad.vector(fv), idl))
        for pl in pls:
            if pl.reaction and pl.reaction_force is not None:
                pv, fv = V(np.asarray(pl.reaction_position, float)), V(np.asarray(pl.reaction_force, float))
                lst.append(PickupForce(pl.reaction, pl.reaction_label or pl.reaction, pv, fv, cad.point(pv),
                                       cad.vector(fv), "unique"))
        pickups[ide] = lst
    # equilibrium (s12): carrier from its joint forces, whole corner from the chassis pickups
    C = w.wheel_centre
    Fapp = w.force + w.body_force
    Mapp = np.cross(w.point - C, w.force) + w.moment
    ext = [(np.asarray(pl.position, float), np.asarray(pl.force, float)) for pl in pls]
    Rref = max(model.loaded_radius, 1.0)
    Fc = Fapp + sum((f for (_, k), f in joint_f.items()), np.zeros(3))
    Mc = Mapp + sum((np.cross(Pall[k] - C, f) for (_, k), f in joint_f.items()), np.zeros(3))
    for pos, f in ext:
        if any(pl.body in ("upright", "carrier", "knuckle", "strut", "arm") and np.allclose(pl.position, pos)
               for pl in pls):
            Fc, Mc = Fc + f, Mc + np.cross(pos - C, f)
    pk_t = {k: f for k, f in list(axis_pk["truss"].items()) + list(chassis.items())}
    Fw = Fapp + sum((f for _, f in ext), np.zeros(3)) - sum(pk_t.values(), np.zeros(3))
    Mw = Mapp + sum((np.cross(pos - C, f) for pos, f in ext), np.zeros(3)) - \
        sum((np.cross(Pall[k] - C, f) for k, f in pk_t.items()), np.zeros(3))
    eq = {"structure": (resid, 0.0),
          "carrier": (float(np.linalg.norm(Fc)) / scale_F, float(np.linalg.norm(Mc)) / (scale_F * Rref)),
          "corner": (float(np.linalg.norm(Fw)) / scale_F, float(np.linalg.norm(Mw)) / (scale_F * Rref))}
    applied = {
        "patch_point_mm": V(w.point), "patch_force_N": V(w.force),
        "patch_moment_Nmm": (-(M_MIRROR @ np.asarray(tl.moment, float)) if mirror else np.asarray(tl.moment, float)),
        "upright_moment_Nmm": (-(M_MIRROR @ w.moment)) if mirror else w.moment,
        "body_force_N": V(w.body_force), "wheel_centre_mm": V(w.wheel_centre),
        "spin_torque_total_Nmm": w.torque_total, "spin_torque_free_rolling_Nmm": w.torque_free,
        "spin_torque_inboard_Nmm": w.torque_inboard, "brake_reaction": reaction.brake,
        "drive_reaction": reaction.drive, "patch": tl.patch, "topology": model.topology_name,
    }
    nan3 = np.full(3, np.nan)
    res = CornerLoads(Status.OK, "", model.hardpoints.corner_id, side, travel, arm_model, idealisation, applied,
                      members, joints, pickups, spring, rack_force, nan3, nan3.copy(), eq, cond, int(rank), m_rows)
    if math.isfinite(side_load):
        res.extras["strut_side_load_N"] = side_load
        res.extras["strut_bending_moment_SL_Nmm"] = bending
        ftv = V(f_top)
        res.extras.update({"strut_side_load_x_N": float(ftv[0]), "strut_side_load_y_N": float(ftv[1]),
                           "strut_side_load_z_N": float(ftv[2])})
    if rank < m_rows:
        res.placards.append("REDUNDANT_CONSTRAINTS")
        res.warnings.append(f"REDUNDANT_CONSTRAINTS: {m_rows - rank} redundant row(s): minimum-norm loads, the split "
                            "between redundant members is not unique (s09)")
    if not math.isfinite(cond) or cond > HARD_KAPPA:
        res.placards.append("HARD_PLACARD")
        res.warnings.append(f"HARD_PLACARD: scaled condition number {cond:.3g} > {HARD_KAPPA:.0e} (s12)")
    else:
        k0 = kappa_design if kappa_design is not None else design_condition_generic(model)
        if math.isfinite(k0) and cond > SOFT_KAPPA_FACTOR * k0:
            res.placards.append("SOFT_PLACARD")
            res.warnings.append(f"SOFT_PLACARD: scaled condition number {cond:.3g} > 100 x design value {k0:.3g} "
                                "(s12): near a singular pose, loads grow without bound")
    two = [abs(mf.axial_N) for mf in members if mf.kind == "two_force" and math.isfinite(mf.axial_N)]
    if two and max(two) > LARGE_LOAD_FACTOR * scale_F:
        res.placards.append("LARGE_LOAD")
        res.warnings.append(f"LARGE_LOAD: largest link load {max(two):.4g} N exceeds {LARGE_LOAD_FACTOR:g} x the "
                            f"applied load {scale_F:.4g} N")
    _transmission_placard(res, model, q, transmission)
    worst = max(max(v) for v in eq.values())
    if not (worst <= EQUILIBRIUM_TOL):
        res.status = Status.ACCURACY_LOST
        res.message = (f"equilibrium self-check failed: largest relative residual {worst:.2e} > {EQUILIBRIUM_TOL:.0e} "
                       "(s12 residual check)")
        res.warnings.append(res.message)
    return res


__all__ = ["generic_corner_loads", "design_condition_generic", "arm_bodies"]
