"""Link and pickup loads over a simulation run: the force in every suspension member and on every chassis pickup at
every logged sample, from the live tyre forces, wheel attitude and pose, with the engine's quasi-static force solver
(``suspkin.forces.structure``, s09) applied to the dynamic upright loads (d'Alembert).

What reaches the upright at a sample (body frame, corner i; ``LoadRecorder``):

* the tyre force F at the contact point P and the tyre moments M_t; the wheel bearing passes everything but the
  spin-axis moment, and an outboard drive or brake torque T_out reacts on the upright as −T_out a (hub motor stator,
  caliper), exactly as in the model's bump equation (docs/dynamics.md §1);
* the unsprung mass's gravity and inertia at the wheel centre W: m_u (g − a_W), a_W the absolute acceleration of W
  from the model's accelerations (V̇ + ω × V + ω̇ × ρ + ω × (ω × ρ) + 2 ω × W_s ṡ + W_s s̈ + W_ss ṡ²);
* the wheels' (and hub-motor rotors') gyroscopic moment −h ȧ, h = J_sum (a·ω) + J_g Ω;
* the anti-roll-bar drop-link force on the rocker (or upright), from the bar torque K (θ_L − θ_R) the model applies;
  a bar given only by a motion ratio (no geometry) acts as the equivalent force Q_arb W_s/|W_s|² at W.

So the upright carries F_C = F + m_u (g − a_W) at W and the moment M_C = (P − W) × F + M_t − (a·((P − W) × F +
M_t)) a − T_out a − h ȧ about W. The spring, damper and stops are one member along the damper (the s09 temporary
locked spring): its solved force is the model's spring + damper + stop force when the dynamics close, which is the
equilibrium check reported with every run.

Speed: at a fixed pose every link load is linear in the upright load (s09: Φ_qᵀ λ = Q). ``AxleInfluence`` solves the
engine's structure once per node of the corner map's bump × rack grid (exact pose, exact solver) for nine unit
loads (force and moment at W, drop-link force), and a sample is the bilinear blend of its four nodes times its load.
The peak instants are then solved again exactly with ``forces.structure.corner_loads`` at the sample's own pose
(placards, transmission angles, joints and the CAD frame included): those exact values are the peak table and the
FEA export, and their difference from the interpolated channels is reported (``interp_error``).

Topology: double-wishbone corners (push or pullrod, the s09 truss structure). Other topologies raise
``LinkLoadsUnavailable`` naming the topology.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import pickle
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

Arr = NDArray[np.float64]
CORNERS = ("FL", "FR", "RL", "RR")
SIDES = ("left", "right", "left", "right")
AXLE_OF = ("front", "front", "rear", "rear")
M_MIRROR = np.diag([1.0, -1.0, 1.0])
EX = np.array([1.0, 0.0, 0.0])
INFLUENCE_VERSION = 1
#: members whose loads are channels, peaks and rainflow histograms (two-force links; brackets, rocker and upright
#: truss members are internal to the idealisation and go only to the FEA export)
CHANNEL_KINDS = ("two_force",)
LABELS = {"lower_wishbone_front_leg": "Lower wishbone front leg", "lower_wishbone_rear_leg": "Lower wishbone rear leg",
          "upper_wishbone_front_leg": "Upper wishbone front leg", "upper_wishbone_rear_leg": "Upper wishbone rear leg",
          "tie_rod": "Tie rod", "toe_link": "Toe link", "pushrod": "Pushrod", "pullrod": "Pullrod",
          "spring_damper": "Spring and damper", "arb_drop_link": "ARB drop link", "rocker_pivot": "Rocker pivot",
          "LF": "Lower front pickup", "LR": "Lower rear pickup", "UF": "Upper front pickup",
          "UR": "Upper rear pickup", "TRI": "Tie rod inner (rack)", "RA1": "Rocker bearing 1",
          "RA2": "Rocker bearing 2", "DC": "Damper top mount", "ARB_B": "ARB bearing"}


class LinkLoadsUnavailable(ValueError):
    """The car's corners are not a topology the link-load structure solves."""


# ======================================================================================== recording during the run

def _arb_on_structure(car: Any, axle: str) -> bool:
    """True when the axle's ARB is a drop link the structure carries (a lever geometry on the rocker or upright)."""
    try:
        from suspkin.dynamics.build import _arb_spec
        spec, _ = _arb_spec(car.setup, axle)
    except Exception:  # noqa: BLE001 - no setup (a hand-made car): no drop link
        return False
    return spec is not None and spec.attach in ("rocker", "upright")


class LoadRecorder:
    """A ``simulate`` sampler: at every log sample, the loads on each upright (module docstring), body frame, SI
    (N, N·m). ``data()`` returns the arrays.

    The pose recorded is the bump s and the rack the corner maps saw (with ``compliance.steering_system`` the
    compliant rack ``ext.rack``, the input plus Q_R / k_s). The compliance toe and camber rotations of the wheel
    (``compliance``) are not part of the pose: the structure is solved at the kinematic pose of (s, rack), whose
    member directions differ from the compliant ones by those small rotations (a fraction of a degree); the loads
    on the upright are the dynamics' own."""

    def __init__(self, car: Any) -> None:
        p = car.params
        self.p = p
        self.m_u = np.asarray(p.m_u, float)
        self.Jsum = p.J_w + p.J_r
        self.Jg = p.J_w + p.J_r * p.G_r
        # the drive torque reacts on the upright only for motors on the upright (hub motors), as in the model's T_out
        self.hub = bool(p.powertrain.outboard)
        self.outboard = bool(p.brakes.outboard)
        # an ARB with a lever geometry on the rocker or upright is a drop link on the structure; one with only a
        # motion ratio (or a drop link on an arm) is applied as its equivalent wheel-centre force
        self.arb_geom = tuple(_arb_on_structure(car, ax) for ax in ("front", "rear"))
        self.rows: dict[str, list[Any]] = {k: [] for k in ("s", "sd", "rack", "F_tyre", "F_body", "M_C", "T_arb",
                                                            "F_susp", "Fz", "T_out")}

    def __call__(self, st: Any, ev: Mapping[str, Any], inp: Any) -> None:
        p = self.p
        R = st.R
        e = ev["e"]
        W, Ws, Wss, a, a_s = e["W"], e["W_s"], e["W_ss"], e["a"], e["a_s"]
        x_w, y_w, n = ev["x_w"], ev["y_w"], ev["n"]
        Fx, Fy, Fz = (np.asarray(ev[k], float) for k in ("Fx", "Fy", "Fz"))
        Mz, Mx, My = (np.asarray(ev[k], float) for k in ("Mz", "Mx", "My"))
        a_w = a @ R.T
        F_b = (Fx[:, None] * x_w + Fy[:, None] * y_w + Fz[:, None] * n) @ R
        Mt_b = (Mz[:, None] * n + Mx[:, None] * x_w + My[:, None] * a_w) @ R
        d = ev["rhoP"] + p.r_cg - W                                   # contact point from the wheel centre
        ud = ev["ud"]
        w, wd, sd, sdd = st.w, ud[3:6], st.sd, ud[6:10]
        rho = W - p.r_cg
        aW = (ud[0:3] + np.cross(wd, rho) + np.cross(w, np.cross(w, rho)) + 2.0 * np.cross(w, Ws) * sd[:, None]
              + Ws * sdd[:, None] + Wss * (sd ** 2)[:, None])
        g_b = R[2, :] * (-p.gravity)
        F_body = self.m_u[:, None] * (g_b[None, :] - aW)
        # ARB without a lever geometry: its generalised force as the equivalent force along the wheel path
        for ax, sl in ((0, slice(0, 2)), (1, slice(2, 4))):
            if not self.arb_geom[ax]:
                q = np.asarray(ev["Q_arb"], float)[sl]
                F_body[sl] += (q / np.einsum("ij,ij->i", Ws[sl], Ws[sl]))[:, None] * Ws[sl]
        Mtot = np.cross(d, F_b) + Mt_b
        spin = np.einsum("ij,ij->i", Mtot, a)
        T_brake = np.asarray(ev.get("T_brake", np.zeros(4)), float)
        T_out = (np.asarray(inp.drive, float) if self.hub else 0.0) + (T_brake if self.outboard else 0.0)
        T_out = np.broadcast_to(np.asarray(T_out, float), (4,))
        h = self.Jsum * np.einsum("ij,j->i", a, w) + self.Jg * st.Om
        adot = a_s * sd[:, None] + np.cross(w, a)
        M_C = Mtot - (spin + T_out)[:, None] * a - h[:, None] * adot
        r = self.rows
        r["s"].append(st.s.copy())
        r["sd"].append(st.sd.copy())
        # the rack the corner maps saw in the dynamics: with a compliant steering system the input plus Q_R / k_s
        r["rack"].append(float(p.ext.rack(st) if p.ext is not None else st.rack))
        r["F_tyre"].append(F_b)
        r["F_body"].append(F_body)
        r["M_C"].append(M_C)
        r["T_arb"].append(np.asarray(ev["T_arb"], float).copy())
        r["F_susp"].append(np.asarray(ev["F_sp"] + ev["F_dm"] + ev["F_bs"] + ev["F_ds"], float))
        r["Fz"].append(Fz.copy())
        r["T_out"].append(T_out.copy())

    def data(self) -> dict[str, Arr]:
        out = {k: np.asarray(v, float) for k, v in self.rows.items()}
        if not len(self.rows["s"]):
            out = {"s": np.zeros((0, 4)), "sd": np.zeros((0, 4)), "rack": np.zeros(0), "F_tyre": np.zeros((0, 4, 3)),
                   "F_body": np.zeros((0, 4, 3)), "M_C": np.zeros((0, 4, 3)), "T_arb": np.zeros((0, 2)),
                   "F_susp": np.zeros((0, 4)), "Fz": np.zeros((0, 4)), "T_out": np.zeros((0, 4))}
        return out


# ======================================================================================== the influence grid

@dataclass
class AxleInfluence:
    """Link loads per unit upright load on one axle's corner-map grid (left template). Inputs (columns):
    force at W (3, N), moment about W (3, N·m), drop-link force on its rocker node (3, N). Outputs (rows): the
    member axial forces (N, tension +), the chassis pickup forces (3 each) and the forces on the upright at its
    joints (3 each), all in the template frame."""

    axle: str
    s: Arr                          # bump grid, m
    rack: Arr                       # template rack grid, mm
    members: list[str]
    member_kind: list[str]
    member_ends: list[tuple[str, str]]
    pickups: list[str]
    joints: list[str]
    Y: Arr                          # (n_rack, n_s, n_out, 9)
    q: Arr                          # (n_rack, n_s, n_q) pose coordinates (warm starts for the exact solves)
    joint_r: Arr                    # (n_rack, n_s, n_joints, 3) joint positions relative to W, mm
    lever_u: Arr                    # (n_rack, n_s, 3) drop-link direction (template), zero without an ARB
    lever_den: Arr                  # (n_rack, n_s) ê·(ρ × −û): drop-link force N = −T / den
    ok: NDArray[np.bool_]
    has_arb: bool
    arb_body: str = ""
    rod_attach: str = ""
    steer_member: str = "tie_rod"

    @property
    def n_m(self) -> int:
        return len(self.members)

    def row(self, kind: str, name: str) -> int | slice:
        if kind == "member":
            return self.members.index(name)
        if kind == "pickup":
            i = self.n_m + 3 * self.pickups.index(name)
            return slice(i, i + 3)
        i = self.n_m + 3 * len(self.pickups) + 3 * self.joints.index(name)
        return slice(i, i + 3)

    def blend(self, s_m: Arr, rack_t: Arr) -> tuple[Arr, Arr, Arr]:
        """Bilinear blend weights: (indices (n, 4, 2) as (rack, s), weights (n, 4), outside-grid flag (n,))."""
        ns, nr = len(self.s), len(self.rack)
        x = (np.asarray(s_m, float) - self.s[0]) / (self.s[1] - self.s[0])
        out = (x < -1e-9) | (x > ns - 1 + 1e-9)
        x = np.clip(x, 0.0, ns - 1.000001)
        i = x.astype(int)
        t = x - i
        if nr > 1:
            y = (np.asarray(rack_t, float) - self.rack[0]) / (self.rack[1] - self.rack[0])
            out |= (y < -1e-9) | (y > nr - 1 + 1e-9)
            y = np.clip(y, 0.0, nr - 1.000001)
            j = y.astype(int)
            u = y - j
            jn = j + 1
        else:
            j = np.zeros_like(i)
            jn = j
            u = np.zeros_like(t)
        idx = np.stack([np.stack([j, i], -1), np.stack([j, i + 1], -1), np.stack([jn, i], -1),
                        np.stack([jn, i + 1], -1)], 1)
        wts = np.stack([(1 - u) * (1 - t), (1 - u) * t, u * (1 - t), u * t], 1)
        return idx, wts, out

    def interp(self, arr: Arr, idx: Arr, wts: Arr) -> Arr:
        """Blend a per-node array (n_rack, n_s, ...) at the samples."""
        g = arr[idx[..., 0], idx[..., 1]]                           # (n, 4, ...)
        return np.einsum("nk,nk...->n...", wts, g)


def _topology_check(model: Any) -> None:
    topo = getattr(model, "topology_name", "double_wishbone")
    if topo != "double_wishbone":
        raise LinkLoadsUnavailable(f"link loads over a run need double-wishbone corners (the s09 structure); this "
                                   f"corner is {str(topo).replace('_', ' ')}")


def _node_influence(model: Any, q: Arr, spec: Any) -> dict[str, Any]:
    """Influence matrix of one pose (exact structure solve, nine unit loads)."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.forces.structure import PointLoad, _upright_transfer, build_structure
    from suspkin.solver.constraints import Distance  # noqa: F401  (imported for the structure's rows)

    top = model.hardpoints.topology
    pls = []
    u = np.zeros(3)
    den = 0.0
    if spec is not None:
        ls = lever_state(spec, model, q)
        if not ls.ok:
            raise ValueError("ARB drop link cannot assemble")
        u = np.asarray(ls.u, float)
        den = float(spec.axis @ np.cross(ls.rho, -ls.u))
        pls.append(PointLoad("ARB_D", spec.attach, np.asarray(ls.D, float), np.zeros(3), "arb_drop_link", 0.0,
                             np.asarray(ls.L, float), "ARB_B", np.asarray(spec.bearing, float), np.zeros(3),
                             "anti-roll bar bearing"))
    S = build_structure(model, q, "truss", "truss", pls)
    X = model.system.state(S.q_kin)
    C = np.asarray(X.pt("WC"), float)
    n = S.system.n
    Qm = np.zeros((n, 9))

    def add_force(col: int, pt: Arr, f: Arr) -> None:
        for nd, B in _upright_transfer(S, pt).items():
            Qm[S.system.index(nd), col] += B.T @ f

    for k in range(3):
        add_force(k, C, np.eye(3)[k])
        # a unit moment (1 N·m = 1000 N·mm) as two opposite forces at C ± h u (generalised_force's couple)
        h = 100.0
        e = np.eye(3)[k]
        uu = np.eye(3)[(k + 1) % 3]
        f = 1000.0 / (2.0 * h) * np.cross(e, uu)
        add_force(3 + k, C + h * uu, f)
        add_force(3 + k, C - h * uu, -f)
        if pls:
            Qm[S.system.index("ARB_D"), 6 + k] += np.eye(3)[k]
    J = S.system.jacobian(S.q, S.p)
    D = S.system.row_scale(S.p)
    Jt = (D[:, None] * J).T
    lam = np.linalg.lstsq(Jt, Qm, rcond=1e-12)[0]                    # (m, 9)
    P = {k: np.asarray(v, float) for k, v in S.points().items()}
    names = [mb.name for mb in S.members]
    Nm = np.array([lam[S.rows[mb.name][0]] for mb in S.members])     # (n_m, 9)

    def unit(node: str, mb: Any) -> Arr:
        other = mb.j if node == mb.i else mb.i
        dv = P[other] - P[node]
        return dv / np.linalg.norm(dv)

    def node_force(node: str, pred: Any) -> Arr:
        f = np.zeros((3, 9))
        for k, mb in enumerate(S.members):
            if node in (mb.i, mb.j) and pred(mb):
                f += np.outer(unit(node, mb), Nm[k])
        return f

    pickups = sorted(S.system.fixed, key=lambda c: ["LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC"].index(c)
                     if c in ("LF", "LR", "UF", "UR", "TRI", "RA1", "RA2", "DC") else 99)
    rows_pk = [node_force(c, lambda mb: True) for c in pickups]
    steer = "tie_rod" if "tie_rod" in names else "toe_link"
    if top.steering == "rack":
        pickups.append("TRI")
        rows_pk.append(node_force("TRI", lambda mb: mb.name == steer))
    if pls:
        pickups.append("ARB_B")
        f = np.zeros((3, 9))
        f[:, 6:9] = -np.eye(3)                                     # the drop link's force on the bar bearing
        rows_pk.append(f)
    joints = ["LBJ", "UBJ", "TRO"]
    rows_j = [node_force("LBJ", lambda mb: mb.body == "lower_wishbone"),
              node_force("UBJ", lambda mb: mb.body == "upper_wishbone"),
              node_force("TRO", lambda mb: mb.name == steer)]
    if top.rod is not None and top.rod.attach == "upright":
        joints.append("PO")
        rows_j.append(node_force("PO", lambda mb: mb.name == top.rod.kind))
    if top.damper_on == "upright":
        joints.append("RD")
        rows_j.append(node_force("RD", lambda mb: mb.name == "spring_damper"))
    Y = np.vstack([Nm] + rows_pk + rows_j)
    if pls:                                                       # the drop link itself: N = u · F_arb
        Y = np.vstack([Y[:len(names)], np.r_[np.zeros(6), u][None, :], Y[len(names):]])
        names = names + ["arb_drop_link"]
    kinds = [mb.kind for mb in S.members] + (["two_force"] if pls else [])
    ends = [(mb.i, mb.j) for mb in S.members] + ([("ARB_D", "ARB_L")] if pls else [])
    jr = np.array([P[j] - C for j in joints])
    return {"Y": Y, "members": names, "kinds": kinds, "ends": ends, "pickups": pickups, "joints": joints,
            "joint_r": jr, "u": u, "den": den}


def build_axle_influence(model: Any, axle_map: Any, spec: Any, axle: str, progress: Any = None) -> AxleInfluence:
    """Solve the structure on every node of ``axle_map``'s grid (module docstring)."""
    from suspkin.solver.continuation import ContinuationOptions
    from suspkin.sweeps import _follow
    _topology_check(model)
    bumps = [float(round(x * 1e3, 6)) for x in axle_map.s]
    racks = [float(x) for x in axle_map.rack] if axle_map.has_rack else [0.0]
    o = ContinuationOptions(h0=2.0, h_max=5.0)
    line = _follow(model, model.q0, "wheel_centre_z", bumps, {}, o)
    states: dict[tuple[float, float], Any] = {}
    for z in bumps:
        qz = line[z][0]
        if not axle_map.has_rack or "rack_travel" not in model.drivers:
            states[(0.0, z)] = qz
            continue
        if qz is None:
            continue
        for r, v in _follow(model, qz, "rack_travel", racks, {"wheel_centre_z": z}, o).items():
            states[(r, z)] = v[0]
    nr, ns = len(racks), len(bumps)
    first = None
    res: dict[tuple[int, int], dict[str, Any]] = {}
    for j, r in enumerate(racks):
        for i, z in enumerate(bumps):
            if progress is not None and (j * ns + i) % 25 == 0:
                progress((j * ns + i) / (nr * ns), f"{axle} link-load grid: bump {z:+.1f} mm, rack {r:+.1f} mm")
            q = states.get((r, z))
            if q is None:
                continue
            try:
                d = _node_influence(model, np.asarray(q, float), spec)
            except (ValueError, np.linalg.LinAlgError):
                continue
            d["q"] = np.asarray(q, float)
            res[(j, i)] = d
            first = first or d
    if first is None:
        raise LinkLoadsUnavailable(f"the {axle} structure did not solve at any grid pose")
    n_out = first["Y"].shape[0]
    Y = np.zeros((nr, ns, n_out, 9))
    qq = np.zeros((nr, ns, len(first["q"])))
    jr = np.zeros((nr, ns) + first["joint_r"].shape)
    lu, ld = np.zeros((nr, ns, 3)), np.zeros((nr, ns))
    ok = np.zeros((nr, ns), bool)
    for (j, i), d in res.items():
        Y[j, i], qq[j, i], jr[j, i], lu[j, i], ld[j, i] = d["Y"], d["q"], d["joint_r"], d["u"], d["den"]
        ok[j, i] = True
    from suspkin.dynamics.maps import _fill_failed
    for arr in (Y, qq, jr, lu, ld):
        flat = arr.reshape(nr, ns, -1)
        _fill_failed(flat, ok)
        arr[...] = flat.reshape(arr.shape)
    top = model.hardpoints.topology
    return AxleInfluence(axle, np.asarray(axle_map.s, float), np.asarray(racks, float), first["members"],
                         first["kinds"], first["ends"], first["pickups"], first["joints"], Y, qq, jr, lu, ld, ok,
                         spec is not None, spec.attach if spec is not None else "",
                         top.rod.attach if top.rod is not None else "",
                         "tie_rod" if "tie_rod" in first["members"] else "toe_link")


def cached_axle_influence(hf_path: Path, model: Any, axle_map: Any, spec: Any, arb_doc: Any, axle: str,
                          progress: Any = None, use_cache: bool = True) -> AxleInfluence:
    from suspkin.dynamics.maps import cache_root
    h = hashlib.sha256()
    h.update(Path(hf_path).read_bytes())
    h.update(json.dumps([INFLUENCE_VERSION, axle, [float(x) for x in axle_map.s], [float(x) for x in axle_map.rack],
                         arb_doc], sort_keys=True, default=str).encode())
    d = cache_root() / "linkloads"
    d.mkdir(parents=True, exist_ok=True)
    f = d / f"{h.hexdigest()[:24]}.pkl"
    if use_cache and f.is_file():
        try:
            with f.open("rb") as fh:
                return pickle.load(fh)
        except Exception:  # noqa: BLE001 - a broken cache entry is rebuilt
            pass
    inf = build_axle_influence(model, axle_map, spec, axle, progress)
    if use_cache:
        # a name of its own per process and thread: parallel sweep workers building the same geometry each write
        # their own file and the last rename wins (a shared name races: one worker's rename removes the other's)
        tmp = f.with_name(f"{f.name}.{os.getpid()}.{threading.get_ident()}.tmp")
        with tmp.open("wb") as fh:
            pickle.dump(inf, fh)
        tmp.replace(f)
    return inf


# ======================================================================================== the car's context

@dataclass
class AxleContext:
    axle: str
    model: Any
    hf: Any
    cad: Any
    spec_geo: Any                   # ARB geometry (stiffness 1), or None
    spec_k: Any                     # ARB with the setup's bar stiffness, or None
    inf: AxleInfluence
    kappa_design: float
    transmission: Any


@dataclass
class LoadsContext:
    axles: dict[str, AxleContext]
    car: Any

    @staticmethod
    def for_car(car: Any, progress: Any = None, use_cache: bool = True) -> "LoadsContext":
        from suspkin.arb.model import arb_from_dict
        from suspkin.dynamics.build import _arb_spec
        from suspkin.forces.structure import CadFrame, design_condition
        from suspkin.model.corner import build_corner
        from suspkin.model.hardpoints import load_hardpoints
        from suspkin.outputs.transmission import transmission_config
        s = car.setup
        out = {}
        for k, (ax, path, amap) in enumerate((("front", s.front_file, car.maps.front),
                                              ("rear", s.rear_file, car.maps.rear))):
            hf = load_hardpoints(path)
            hp = next((c for c in hf.corners.values() if c.side == "left"), next(iter(hf.corners.values())))
            model = build_corner(hp)
            _topology_check(model)
            spec, doc = _arb_spec(s, ax)
            spec_k = None
            if spec is not None and spec.attach not in ("rocker", "upright"):
                spec, doc = None, None              # a drop link on an arm: applied as the equivalent force
            if spec is not None:
                spec_k = arb_from_dict({**doc, "stiffness": {"at_bar_Nm_per_deg":
                                                             float(s.get(f"arb.{ax}.at_bar_Nm_per_deg"))}})
            prog = None if progress is None else (lambda f, m, a=k: progress(0.5 * (a + f), m))
            inf = cached_axle_influence(Path(path), model, amap, spec, doc, ax, prog, use_cache)
            out[ax] = AxleContext(ax, model, hf, CadFrame.from_file(hf), spec, spec_k, inf, design_condition(model),
                                  transmission_config(hf.vehicle, source="vehicle block"))
        ctx = LoadsContext(out, car)
        # the recorder treats an ARB as a drop link only where the structure has one
        return ctx


# ======================================================================================== the run's loads

def _tpl(v: Arr, right: bool, axial: bool = False) -> Arr:
    """Vehicle-frame vectors (…, 3) of a corner onto the left template (mirror in y; axial vectors −M v)."""
    if not right:
        return v
    w = v * np.array([1.0, -1.0, 1.0])
    return -w if axial else w


def interpolated_loads(ctx: LoadsContext, rec: Mapping[str, Arr]) -> dict[str, Any]:
    """Every output at every sample by the influence grid: {corner: {"y": (n, n_out) side frame, "outside": (n,)
    bool, "arb_force": (n, 3)}} plus the upright equilibrium and the spring closure residuals."""
    n = len(rec["rack"])
    out: dict[str, Any] = {}
    for ci, cn in enumerate(CORNERS):
        ac = ctx.axles[AXLE_OF[ci]]
        inf = ac.inf
        right = SIDES[ci] == "right"
        rack_t = (-rec["rack"] if right else rec["rack"]) if AXLE_OF[ci] == "front" else np.zeros(n)
        idx, wts, outside = inf.blend(rec["s"][:, ci], rack_t)
        F_C = _tpl(rec["F_tyre"][:, ci] + rec["F_body"][:, ci], right)
        M_C = _tpl(rec["M_C"][:, ci], right, axial=True)
        F_arb = np.zeros((n, 3))
        if inf.has_arb:
            u = inf.interp(inf.lever_u, idx, wts)
            u /= np.maximum(np.linalg.norm(u, axis=1), 1e-12)[:, None]
            den = inf.interp(inf.lever_den, idx, wts)
            T = rec["T_arb"][:, 0 if AXLE_OF[ci] == "front" else 1] * 1e3 * (1.0 if right else -1.0)   # N·mm
            N = -T / np.where(np.abs(den) > 1e-12, den, 1e-12)
            F_arb = N[:, None] * u
        U = np.concatenate([F_C, M_C, F_arb], axis=1)                 # (n, 9)
        Yi = inf.interp(inf.Y, idx, wts)                              # (n, n_out, 9)
        y = np.einsum("noc,nc->no", Yi, U)
        # back to the corner's side: vector outputs mirrored for a right corner
        nm = inf.n_m
        if right:
            y[:, nm:] = (y[:, nm:].reshape(n, -1, 3) * np.array([1.0, -1.0, 1.0])).reshape(n, -1)
        # upright equilibrium from the recovered joint forces (template frame)
        j0 = nm + 3 * len(inf.pickups)
        fj = np.einsum("noc,nc->no", Yi[:, j0:], U).reshape(n, -1, 3)
        rj = inf.interp(inf.joint_r, idx, wts)                       # mm
        Fsum = F_C + fj.sum(1)
        Msum = M_C * 1e3 + np.cross(rj, fj).sum(1)
        if inf.has_arb and inf.arb_body == "upright":
            Fsum += F_arb
        ref = np.linalg.norm(rec["F_tyre"][:, ci], axis=1) + np.linalg.norm(rec["F_body"][:, ci], axis=1) + 1.0
        RL = float(ac.model.loaded_radius)
        k_sd = inf.members.index("spring_damper") if "spring_damper" in inf.members else None
        spring = -y[:, k_sd] if k_sd is not None else np.full(n, np.nan)
        out[cn] = {"y": y, "outside": outside, "arb_force": F_arb, "eq_force": np.linalg.norm(Fsum, axis=1) / ref,
                   "eq_moment": np.linalg.norm(Msum, axis=1) / (ref * RL), "spring": spring}
    return out


def exact_corner(ctx: LoadsContext, rec: Mapping[str, Arr], k: int, ci: int, cache: dict | None = None) -> Any:
    """The engine's ``corner_loads`` at sample k of corner ci, at its own exact pose, with the recorded upright
    loads (a ``forces.structure.CornerLoads``, vehicle frame of the corner's side)."""
    from suspkin.arb.kinematics import lever_state
    from suspkin.arb.loads import drop_link_point_load
    from suspkin.forces.structure import PatchLoad, TorqueReaction, corner_loads
    from suspkin.outputs.pose import solve_pose
    from suspkin.outputs.wheel import contact_point_disc, spin_axis
    cache = {} if cache is None else cache
    ax = AXLE_OF[ci]
    ac = ctx.axles[ax]
    m = ac.model

    def pose_of(cj: int) -> Any:
        key = (k, cj)
        if key in cache:
            return cache[key]
        right = SIDES[cj] == "right"
        z = float(rec["s"][k, cj] * 1e3)
        r_t = (float(-rec["rack"][k]) if right else float(rec["rack"][k])) if ax == "front" else 0.0
        idx, _, _ = ac.inf.blend(np.array([rec["s"][k, cj]]), np.array([r_t]))
        jq, iq = idx[0, 0]
        trav = {"wheel_centre_z": z}
        if "rack_travel" in m.drivers:
            trav["rack_travel"] = r_t
        ps = solve_pose(m, ac.inf.q[jq, iq], **trav)
        cache[key] = (ps, z, r_t)
        return cache[key]

    pose, z, r_t = pose_of(ci)
    side = SIDES[ci]
    right = side == "right"
    if not pose.ok:
        return None, z, r_t
    X = m.system.state(pose.q)
    C = np.asarray(X.pt("WC"), float)
    a = spin_axis(m, X)
    Ps, _, _ = contact_point_disc(C, a, m.loaded_radius)
    Ft = _tpl(rec["F_tyre"][k, ci], right)
    Fb = _tpl(rec["F_body"][k, ci], right)
    Mc = _tpl(rec["M_C"][k, ci], right, axial=True) * 1e3             # N·mm
    Mu = Mc - np.cross(Ps - C, Ft)
    tau_free = float(a @ np.cross(Ps - C, Ft[0] * EX))
    Mo = Mu + tau_free * a
    F_s, Mo_s, Fb_s = _tpl(Ft, right), _tpl(Mo, right, axial=True), _tpl(Fb, right)
    load = PatchLoad(tuple(F_s), tuple(Mo_s), 0.0, 0.0, tuple(Fb_s), "disc")
    pls = []
    if ac.spec_k is not None:
        cj = ci + 1 if not right else ci - 1
        po, _, _ = pose_of(cj)
        th_o = lever_state(ac.spec_geo, m, po.q).theta if po.ok else 0.0
        pl, _ = drop_link_point_load(ac.spec_k, m, pose.q, th_o, side)
        if pl is not None:
            pls.append(pl)
    cl = corner_loads(m, pose.q, load, side=side, reaction=TorqueReaction(), cad=ac.cad,
                      travel={"bump_mm": z, "rack_mm": r_t}, kappa_design=ac.kappa_design,
                      transmission=ac.transmission, point_loads=pls)
    return cl, z, r_t


# ======================================================================================== the result

def _load_case_label(ch: Mapping[str, Arr], k: int, fz: Arr, fz_static: Arr) -> str:
    ax = float(ch["ax"][k]) if "ax" in ch else 0.0
    ay = float(ch["ay"][k]) if "ay" in ch else 0.0
    parts = []
    if ax < -0.3:
        parts.append(f"braking {-ax:.2f} g")
    elif ax > 0.3:
        parts.append(f"traction {ax:.2f} g")
    if abs(ay) > 0.3:
        parts.append(f"{'left' if ay > 0 else 'right'} turn {abs(ay):.2f} g")
    ratio = float(np.max(fz / np.maximum(fz_static, 1.0)))
    if ratio > 1.6 and not parts:
        parts.append(f"bump, wheel load {ratio:.1f} × static")
    if not parts:
        v = float(ch["speed"][k]) if "speed" in ch else 0.0
        parts.append(f"straight, {v:.0f} km/h")
    return ", ".join(parts)


def compute_run_loads(car: Any, run: Any, rec: Mapping[str, Arr] | Any, top_n: int = 8, progress: Any = None,
                      ctx: LoadsContext | None = None, rainflow_bins: int = 20) -> dict[str, Any]:
    """The link loads of a finished run (module docstring): time channels, the peak table (exact solves), the
    top-N FEA instants, rainflow histograms and the checks. ``rec`` is the ``LoadRecorder`` (or its ``data()``)."""
    from suspkin.forces.rainflow import rainflow, range_histogram
    data = rec.data() if hasattr(rec, "data") else dict(rec)
    ctx = ctx or LoadsContext.for_car(car, progress)
    ch = run.channels
    n = len(data["rack"])
    if n == 0:
        raise ValueError("the run has no samples")
    if progress:
        progress(0.6, "link loads at every sample")
    il = interpolated_loads(ctx, data)
    t = np.asarray(ch["time"], float)[:n]
    dist = np.asarray(ch.get("distance", np.zeros(n)), float)[:n]
    xs, ys = np.asarray(ch.get("x", np.zeros(n)))[:n], np.asarray(ch.get("y", np.zeros(n)))[:n]
    fz_static = np.array([float(np.median(data["Fz"][: max(5, min(n, 20)), i])) for i in range(4)])
    chans: dict[str, Arr] = {}
    vectors: dict[str, Arr] = {}
    series: list[tuple[str, str, str, str]] = []                    # (channel, corner, item, kind)
    ends: dict[str, list[str]] = {}
    for ci, cn in enumerate(CORNERS):
        inf = ctx.axles[AXLE_OF[ci]].inf
        y = il[cn]["y"]
        for mi, (mn, kd) in enumerate(zip(inf.members, inf.member_kind)):
            if kd in CHANNEL_KINDS:
                key = f"link_{mn}_{cn}"
                chans[key] = y[:, mi]
                series.append((key, cn, mn, "member"))
                ends[mn] = list(inf.member_ends[mi])
        piv = np.zeros((n, 3))
        for pk in inf.pickups:
            v = y[:, inf.row("pickup", pk)]
            vectors[f"pickup_{pk}_{cn}"] = v
            key = f"pickup_{pk}_{cn}"
            chans[key] = np.linalg.norm(v, axis=1)
            series.append((key, cn, pk, "pickup"))
            if pk in ("RA1", "RA2"):
                piv = piv + v
        if "RA1" in inf.pickups:
            chans[f"rocker_pivot_{cn}"] = np.linalg.norm(piv, axis=1)
            vectors[f"rocker_pivot_{cn}"] = piv
            series.append((f"rocker_pivot_{cn}", cn, "rocker_pivot", "pickup"))
    # ---------------------------------------------------------------- peaks (located on the channels, solved exactly)
    if progress:
        progress(0.75, "peak instants: exact solves")
    cache: dict = {}
    exact: dict[tuple[int, int], Any] = {}

    def exact_at(k: int, ci: int) -> Any:
        if (k, ci) not in exact:
            exact[(k, ci)] = exact_corner(ctx, data, k, ci, cache)
        return exact[(k, ci)]

    def exact_value(cl: Any, item: str, kind: str) -> float | None:
        if cl is None or not cl.ok:
            return None
        if kind == "member":
            try:
                return float(cl.member(item).axial_N)
            except KeyError:
                return None
        if item == "rocker_pivot":
            return float(np.linalg.norm(cl.rocker_pivot_N))
        for pk in cl.pickups[cl.idealisation]:
            if pk.point == item:
                return float(np.linalg.norm(pk.force_N))
        return None

    peaks = []
    interp_err = []
    for key, cn, item, kind in series:
        ci = CORNERS.index(cn)
        v = chans[key]
        cases = (("tension", int(np.argmax(v))), ("compression", int(np.argmin(v)))) if kind == "member" else \
            (("magnitude", int(np.argmax(v))),)
        row: dict[str, Any] = {"channel": key, "corner": cn, "item": item, "kind": kind,
                               "label": LABELS.get(item, item.replace("_", " ").capitalize())}
        for which, k in cases:
            val = float(v[k])
            if which == "tension" and val <= 1.0 or which == "compression" and val >= -1.0 or abs(val) < 1.0:
                row[which] = None
                continue
            cl, z, r_t = exact_at(k, ci)
            ex = exact_value(cl, item, kind)
            if ex is not None and abs(ex) > 1.0:
                interp_err.append(abs(ex - val) / max(abs(ex), 1.0))
            fz = data["Fz"][k]
            row[which] = {"value_N": ex if ex is not None else val, "interpolated_N": val, "k": k, "t": float(t[k]),
                          "distance_m": float(dist[k]), "x_m": float(xs[k]), "y_m": float(ys[k]),
                          "load_case": _load_case_label(ch, k, fz, fz_static), "exact": ex is not None,
                          "near_toggle": bool(getattr(cl, "near_toggle", False)) if cl is not None else False}
        peaks.append(row)
    # ---------------------------------------------------------------- FEA instants
    cand: dict[int, float] = {}
    gov: dict[int, list[str]] = {}
    mx = {key: float(np.max(np.abs(chans[key]))) for key, *_ in series}
    for row in peaks:
        for which in ("tension", "compression", "magnitude"):
            p = row.get(which)
            if p:
                cand.setdefault(p["k"], 0.0)
                gov.setdefault(p["k"], []).append(f"{row['corner']} {row['label'].lower()} {which}")
    for k in cand:
        cand[k] = float(sum(abs(chans[key][k]) / mx[key] for key, *_ in series if mx[key] > 1.0))
    order = sorted(cand, key=lambda k: (-len(gov[k]), -cand[k]))
    picked: list[int] = []
    for k in order:
        if all(abs(t[k] - t[j]) >= 0.1 for j in picked):
            picked.append(k)
        if len(picked) >= top_n:
            break
    instants = [{"k": k, "t": float(t[k]), "distance_m": float(dist[k]), "x_m": float(xs[k]), "y_m": float(ys[k]),
                 "load_case": _load_case_label(ch, k, data["Fz"][k], fz_static), "governs": gov[k],
                 "name": f"peak{i + 1:02d}_t{t[k]:.3f}s"} for i, k in enumerate(sorted(picked, key=lambda kk: t[kk]))]
    for ins in instants:                                          # solve all four corners of each instant
        for ci in range(4):
            exact_at(ins["k"], ci)
    # ---------------------------------------------------------------- rainflow
    if progress:
        progress(0.9, "rainflow counting")
    rain = {}
    for key, cn, item, kind in series:
        if kind != "member":
            continue
        cyc = rainflow(chans[key], gate=0.0)
        edges, counts, means = range_histogram(cyc, rainflow_bins)
        rain[key] = {"corner": cn, "item": item, "edges_N": edges, "cycles": counts, "mean_N": means,
                     "total_cycles": cyc.total, "max_range_N": float(cyc.range.max()) if cyc.range.size else 0.0}
    # ---------------------------------------------------------------- checks
    eqf = max(float(np.max(il[c]["eq_force"])) for c in CORNERS)
    eqm = max(float(np.max(il[c]["eq_moment"])) for c in CORNERS)
    sp_err = []
    for ci, cn in enumerate(CORNERS):
        sp = il[cn]["spring"]
        fs = data["F_susp"][:, ci]
        sp_err.append(np.abs(sp - fs) / np.maximum(np.abs(fs), 0.05 * float(np.max(np.abs(fs))) + 1.0))
    sp_err = np.concatenate(sp_err)
    exact_eq = [max(max(v) for v in cl.equilibrium.values()) for (cl, *_r) in exact.values() if cl is not None
                and cl.equilibrium]
    checks = {"upright_force_residual_max": eqf, "upright_moment_residual_max": eqm,
              "exact_equilibrium_residual_max": max(exact_eq) if exact_eq else None,
              "spring_closure_error_max": float(np.max(sp_err)), "spring_closure_error_p99": float(np.percentile(sp_err, 99)),
              "interp_error_max": max(interp_err) if interp_err else 0.0,
              "interp_error_median": float(np.median(interp_err)) if interp_err else 0.0,
              "samples_outside_grid": int(sum(int(il[c]["outside"].sum()) for c in CORNERS)),
              "exact_solves": len(exact)}
    return {"n": n, "t": t, "channels": chans, "vectors": vectors, "series": series, "peaks": peaks,
            "instants": instants, "rainflow": rain, "checks": checks, "member_ends": ends, "exact": exact,
            "units": {k: "N" for k in chans}, "data": data,
            "arb": {ax: ctx.axles[ax].inf.has_arb for ax in ("front", "rear")}}


# ======================================================================================== exports

def fea_csv(res: Mapping[str, Any], run_name: str = "") -> str:
    """The top-N peak instants as FEA load cases in the loads CSV format (``forces.cases.loads_csv``,
    docs/loads_format.md): one case per instant, all four corners, exact solves; ``pose_source`` dynamic."""
    from suspkin.forces.cases import CaseResult, CornerTyreLoad, LoadsRun, loads_csv
    from suspkin.forces.structure import PatchLoad
    from suspkin.status import Status
    results, failed = [], []
    for ins in res["instants"]:
        for ci, cn in enumerate(CORNERS):
            cl, z, r_t = res["exact"][(ins["k"], ci)]
            if cl is None:
                continue
            ap = cl.applied
            load = PatchLoad(tuple(ap.get("patch_force_N", (0, 0, 0))), tuple(ap.get("patch_moment_Nmm", (0, 0, 0))),
                             body_force=tuple(ap.get("body_force_N", (0, 0, 0))))
            tl = CornerTyreLoad(cn, AXLE_OF[ci], SIDES[ci], load, 0.0, [])
            cr = CaseResult(ins["name"], cn, AXLE_OF[ci], SIDES[ci], z, r_t, "dynamic", tl, cl)
            (results if cl.ok else failed).append(cr)
    run = LoadsRun(None, [], results, {}, failed, Status.OK if not failed else Status.SUBROUTINE_FAILED)  # type: ignore[arg-type]
    meta = {"source": f"simulation run {run_name}" if run_name else "simulation run",
            "pose_source dynamic": "the sample's own pose; rack_mm is the corner's template rack travel (right "
                                   "corners: minus the car's rack)",
            "loads": "dynamic upright loads at the instant: tyre force and moments, unsprung gravity and inertia, "
                     "wheel gyroscopic moment, outboard torque reactions, ARB drop link (docs/dynamics.md §7)"}
    for ins in res["instants"]:
        meta[ins["name"]] = (f"t {ins['t']:.3f} s, distance {ins['distance_m']:.1f} m, {ins['load_case']}; governs: "
                             + "; ".join(ins["governs"][:6]))
    return loads_csv(run, meta=meta)


def rainflow_csv(res: Mapping[str, Any], run_name: str = "") -> str:
    """Rainflow cycle histograms per member (ASTM E1049 counting): one row per member and range bin."""
    import csv
    import io
    buf = io.StringIO()
    buf.write("# suspkin rainflow histograms of the link loads over a simulation run (ASTM E1049-85 rainflow "
              "counting, half cycles count 0.5)\n")
    if run_name:
        buf.write(f"# run: {run_name}\n")
    buf.write("# axial force N, tension +; range = peak to valley; mean_N = mean of the counted cycles' means in the "
              "bin\n")
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["corner", "member", "range_lo_N", "range_hi_N", "cycles", "mean_N"])
    for key, r in res["rainflow"].items():
        e = r["edges_N"]
        for b in range(len(r["cycles"])):
            mn = r["mean_N"][b]
            w.writerow([r["corner"], r["item"], f"{e[b]:.3f}", f"{e[b + 1]:.3f}", f"{r['cycles'][b]:g}",
                        "" if not math.isfinite(mn) else f"{mn:.3f}"])
    return buf.getvalue()


# ======================================================================================== store

def _js(x: Any) -> Any:
    if isinstance(x, dict):
        return {str(k): _js(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_js(v) for v in x]
    if isinstance(x, np.ndarray):
        return _js(x.tolist())
    if isinstance(x, (np.floating, float)):
        return float(x) if math.isfinite(float(x)) else None
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


def save_loads(store: str | Path, run_id: str, res: Mapping[str, Any], run_name: str = "") -> None:
    """Write ``loads.json`` (peaks, instants, rainflow, checks), ``loads.npz`` (channels and vectors) and the two
    CSV exports into the run's folder."""
    from suspkin.dynamics.runs import run_dir
    d = run_dir(store, run_id)
    doc = {"n": res["n"], "peaks": res["peaks"], "instants": res["instants"], "checks": res["checks"],
           "member_ends": res["member_ends"], "series": [list(s) for s in res["series"]],
           "rainflow": {k: {kk: vv for kk, vv in v.items()} for k, v in res["rainflow"].items()},
           "units": res["units"], "arb": res["arb"]}
    (d / "loads.json").write_text(json.dumps(_js(doc), indent=1), encoding="utf-8")
    arrays = {"t": res["t"]}
    arrays.update({f"ch__{k}": v for k, v in res["channels"].items()})
    arrays.update({f"vec__{k}": v for k, v in res["vectors"].items()})
    np.savez_compressed(d / "loads.npz", **arrays)
    (d / "loads_fea.csv").write_text(fea_csv(res, run_name), encoding="utf-8")
    (d / "loads_rainflow.csv").write_text(rainflow_csv(res, run_name), encoding="utf-8")


def has_loads(store: str | Path, run_id: str) -> bool:
    from suspkin.dynamics.runs import run_dir
    return (run_dir(store, run_id) / "loads.json").is_file()


def load_loads(store: str | Path, run_id: str) -> tuple[dict[str, Any], dict[str, Arr]]:
    """(loads.json document, {channel: array, 't': time})."""
    from suspkin.dynamics.runs import run_dir
    d = run_dir(store, run_id)
    if not (d / "loads.json").is_file():
        raise KeyError(f"run '{run_id}' has no link loads")
    doc = json.loads((d / "loads.json").read_text(encoding="utf-8"))
    with np.load(d / "loads.npz") as z:
        arr = {k[4:]: z[k] for k in z.files if k.startswith("ch__")}
        arr["t"] = z["t"]
    return doc, arr


def export_text(store: str | Path, run_id: str, kind: str) -> str:
    from suspkin.dynamics.runs import run_dir
    name = {"fea": "loads_fea.csv", "rainflow": "loads_rainflow.csv"}.get(kind)
    if name is None:
        raise ValueError("export kind must be 'fea' or 'rainflow'")
    f = run_dir(store, run_id) / name
    if not f.is_file():
        raise KeyError(f"run '{run_id}' has no link loads")
    return f.read_text(encoding="utf-8")


def first_link_over(res: Mapping[str, Any], limit_N: float | None = None) -> dict[str, Any] | None:
    """The first link (two-force member) whose axial force passes ``limit_N`` (default ``precheck.LINK_MAX_N``) in
    a run's loads: {corner, link, t, force_N} (the largest at that instant), or None."""
    from suspkin.dynamics.precheck import LINK_MAX_N
    lim = LINK_MAX_N if limit_N is None else float(limit_N)
    t = np.asarray(res["t"], float)
    best: tuple[int, float, str, str] | None = None
    for key, cn, item, kind in res["series"]:
        if kind != "member":
            continue
        y = np.abs(np.asarray(res["channels"][key], float))
        over = np.nonzero(y > lim)[0]
        if len(over):
            k = int(over[0])
            if best is None or k < best[0] or (k == best[0] and y[k] > best[1]):
                best = (k, float(y[k]), cn, item)
    if best is None:
        return None
    k, f, cn, item = best
    return {"corner": cn, "link": item, "t": float(t[k]), "force_N": f}


def run_and_store_loads(car: Any, run: Any, rec: Any, store: str | Path, run_id: str, progress: Any = None
                        ) -> dict[str, Any]:
    """Compute and store the link loads of a stored run; never raises (the status says why loads are missing)."""
    import time
    t0 = time.perf_counter()
    try:
        if progress:
            progress(0.99, "link loads over the run")
        res = compute_run_loads(car, run, rec)
        save_loads(store, run_id, res, run.name)
        return {"status": "ok", "wall_s": time.perf_counter() - t0, "checks": res["checks"],
                "link_over": first_link_over(res)}
    except LinkLoadsUnavailable as exc:
        return {"status": "unavailable", "message": str(exc)}
    except Exception as exc:  # noqa: BLE001 - a run is never lost because its loads failed
        return {"status": "failed", "message": f"{type(exc).__name__}: {exc}"}


__all__ = ["AxleInfluence", "LinkLoadsUnavailable", "LoadRecorder", "LoadsContext", "compute_run_loads",
           "exact_corner", "export_text", "first_link_over", "run_and_store_loads", "fea_csv", "has_loads", "interpolated_loads", "load_loads", "rainflow_csv",
           "save_loads"]
