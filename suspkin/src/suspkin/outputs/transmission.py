"""Transmission angles of the two-force links that drive a rotation, and the transmission-angle placard
(s12 "Condition-number placards", extended: review_forces #4; deviation D36).

Links checked (whichever the topology has):

* ``steer_link``: the tie rod (rack steering) or toe link (fixed inner end) TRI → TRO against the steering arm;
  driven point TRO on the upright;
* ``rod_rocker``: the push/pullrod PO → PI against the rocker; driven point PI;
* ``rod_arm``: the same rod against the body its outer end is fixed to (ULM019: the upper wishbone); driven
  point PO.

Convention (mechanism design, Norton / Uicker: the transmission angle μ of a four-bar is the angle between the
coupler and the output link; 90° is ideal, 0° and 180° are toggle). In 3-D the output link's direction is not
needed: the driven point B moves with velocity v_B ⟂ (output radius), so the angle between the link line ê and
v_B is the pressure angle α = 90° − μ. Hence

    μ = atan2(|ê · v_B|, |ê × v_B|) = asin(|ê · v̂_B|)       (degrees, folded onto [0°, 90°])

with ê the unit link direction and v̂_B the unit velocity of the driven (outboard) point from the velocity
solution (s07). 90° = the link pushes along the motion of the driven point; 0° = toggle (the link is
perpendicular to the motion, so a finite driven moment needs an unbounded link force: F ≈ M / (r sin μ)).
The fold μ and 180° − μ are equally far from toggle and the velocity alone cannot tell them apart, so the
folded value is reported. The literal "angle between the link and v_B" is α, not μ (90° at toggle).

Velocity used for v_B (exact, one LU factorisation, nothing is differenced):

* tie rod with a rack: the rack column dq/ds (wheel-centre height held) — the motion the tie rod drives;
* toe link (TRI fixed): the rigid-link row forces ê·v_TRO = 0 in every motion of the corner, so the bump
  column gives 0° identically. v_TRO is instead the motion the toe link prevents: the null vector of Φ_q with
  the toe-link row removed and every driver held (the upright steering about its instant axis). For a rack this
  is the same direction as the rack column (test);
* rod against the rocker and against its arm: the bump column dq/dz_W (v_PI, v_PO).

Thresholds (``TransmissionConfig``) are DEFAULTS proposed here, not s12 values: warning below 20°, critical
below 10° from toggle. They can be set per run (sweep, loads cases file ``placards``, design ``options``) or
per vehicle (hardpoint file ``vehicle`` block keys ``transmission_angle_warning_deg`` and
``transmission_angle_critical_deg``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.library import default as _library_default
from suspkin.model.corner import CornerModel, driver_param
from suspkin.solver.constraints import Distance
from suspkin.solver.velocity import factorise

Arr = NDArray[np.float64]

#: DEFAULT thresholds (deg from toggle). A proposal, like the s12 condition-number thresholds; revise from data.
DEFAULT_WARNING_DEG = float(_library_default("transmission.warning_deg"))     # suspkin/library/defaults.yaml
DEFAULT_CRITICAL_DEG = float(_library_default("transmission.critical_deg"))

#: Placard codes.
WARNING = "TRANSMISSION_WARNING"
CRITICAL = "TRANSMISSION_CRITICAL"

#: Output channels (sweep columns, sensitivity OUTPUTS), degrees.
CHANNELS = {"steer_link": "transmission_steer_link_deg", "rod_rocker": "transmission_rod_rocker_deg",
            "rod_arm": "transmission_rod_arm_deg"}

_KEYS = {"warning_deg": "transmission_angle_warning_deg", "critical_deg": "transmission_angle_critical_deg"}


@dataclass(frozen=True)
class TransmissionConfig:
    """Placard thresholds in degrees from toggle (μ). ``source`` says where they came from ('default' when the
    built-in DEFAULT values are used)."""

    warning_deg: float = DEFAULT_WARNING_DEG
    critical_deg: float = DEFAULT_CRITICAL_DEG
    source: str = "default"

    def __post_init__(self) -> None:
        for v in (self.warning_deg, self.critical_deg):
            if not (isinstance(v, (int, float)) and math.isfinite(v) and 0.0 <= v <= 90.0):
                raise ValueError(f"transmission-angle thresholds must be numbers in [0, 90] deg, got {v!r}")
        if self.critical_deg > self.warning_deg:
            raise ValueError(f"critical threshold {self.critical_deg} deg must not exceed the warning threshold "
                             f"{self.warning_deg} deg")

    @property
    def label(self) -> str:
        """e.g. 'warning < 20°, critical < 10° (default)'."""
        return f"warning < {self.warning_deg:g}°, critical < {self.critical_deg:g}° ({self.source})"

    def level(self, mu_deg: float) -> str:
        """'critical', 'warning', 'ok', or 'undefined' (NaN angle)."""
        if not math.isfinite(mu_deg):
            return "undefined"
        if mu_deg < self.critical_deg:
            return "critical"
        if mu_deg < self.warning_deg:
            return "warning"
        return "ok"


def transmission_config(*sources: Mapping[str, Any] | None, source: str = "") -> TransmissionConfig:
    """Thresholds from the first mapping that sets each key (``transmission_angle_warning_deg`` /
    ``transmission_angle_critical_deg``, or the short ``warning_deg`` / ``critical_deg``; a value may be a
    ``{value: ...}`` mapping as in the hardpoint ``vehicle`` block), else the DEFAULT. Raises ValueError for a
    non-numeric or out-of-range value."""
    vals: dict[str, float] = {}
    used = False
    for m in sources:
        if not m:
            continue
        for short, long in _KEYS.items():
            if short in vals:
                continue
            v = m.get(long, m.get(short))
            if isinstance(v, Mapping):
                v = v.get("value")
            if v is None:
                continue
            try:
                vals[short] = float(v)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{long} must be a number (deg), got {v!r}") from exc
            used = True
    return TransmissionConfig(vals.get("warning_deg", DEFAULT_WARNING_DEG),
                              vals.get("critical_deg", DEFAULT_CRITICAL_DEG),
                              (source or "configured") + ("" if len(vals) == 2 else " + default")
                              if used else "default")


@dataclass(frozen=True)
class TransmissionAngle:
    """One link: ``key`` (steer_link | rod_rocker | rod_arm), names, the driven point, μ in degrees and the
    velocity column used for the driven point's motion."""

    key: str
    link: str          # tie_rod | toe_link | pushrod | pullrod
    driven: str        # steering_arm | rocker | upper_wishbone | lower_wishbone | upright
    point: str         # TRO | PI | PO
    angle_deg: float
    motion: str        # rack column | toe-link-released null motion | bump column

    @property
    def channel(self) -> str:
        """Output channel name, e.g. ``transmission_steer_link_deg``."""
        return CHANNELS[self.key]

    @property
    def name(self) -> str:
        """e.g. 'tie_rod / steering_arm'."""
        return f"{self.link} / {self.driven}"


@dataclass
class TransmissionReport:
    """Transmission angles at one pose, the thresholds used, and the placards they raise."""

    angles: list[TransmissionAngle]
    config: TransmissionConfig
    placards: list[str] = field(default_factory=list)     # codes: TRANSMISSION_WARNING / TRANSMISSION_CRITICAL
    messages: list[str] = field(default_factory=list)     # one line per link below a threshold

    @property
    def critical(self) -> bool:
        """True when any link is below the critical threshold."""
        return CRITICAL in self.placards

    @property
    def min_deg(self) -> float:
        """Smallest μ over the links (NaN when none is defined)."""
        v = [a.angle_deg for a in self.angles if math.isfinite(a.angle_deg)]
        return min(v) if v else math.nan

    def channels(self) -> dict[str, float]:
        """{channel: μ deg} for the links this corner has."""
        return {a.channel: a.angle_deg for a in self.angles}

    def angle(self, key: str) -> TransmissionAngle:
        """Angle by key (KeyError if the corner has no such link)."""
        for a in self.angles:
            if a.key == key:
                return a
        raise KeyError(key)


def angle_between_link_and_motion(link: ArrayLike, velocity: ArrayLike) -> float:
    """μ = atan2(|ê·v|, |ê × v|) in degrees (= asin(|ê·v̂|), module docstring; atan2 per CONVENTIONS); NaN when
    either vector is zero or not finite."""
    e, v = np.asarray(link, float), np.asarray(velocity, float)
    ne, nv = float(np.linalg.norm(e)), float(np.linalg.norm(v))
    if not (math.isfinite(ne) and math.isfinite(nv)) or ne == 0.0 or nv <= 1e-12 * max(1.0, ne):
        return math.nan
    e = e / ne
    return math.degrees(math.atan2(abs(float(e @ v)), float(np.linalg.norm(np.cross(e, v)))))


def _steer_row(model: CornerModel) -> int | None:
    S = model.system
    for c, (r0, _) in zip(S.constraints, S._rows):
        if isinstance(c, Distance) and {c.i, c.j} == {"TRO", "TRI"}:
            return r0
    return None


def released_velocity(model: CornerModel, q: ArrayLike, p: Mapping[str, float], row: int) -> Arr | None:
    """Null vector of the scaled Φ_q with constraint row ``row`` removed (every driver held): the motion that row
    alone prevents, unit norm, sign arbitrary. None when the reduced Jacobian has more than one null direction."""
    S = model.system
    J = S.jacobian(q, p) * S.row_scale(p)[:, None]
    if not np.all(np.isfinite(J)):
        return None
    Jr = np.delete(J, row, axis=0)
    _, s, Vt = np.linalg.svd(Jr)
    if s.size >= 2 and s[-1] < 1e-10 * s[0]:          # a second null direction: the motion is not unique
        return None
    return Vt[-1]


def transmission_angles(model: CornerModel, q: ArrayLike, p: Mapping[str, float] | None = None,
                        qd: Mapping[str, Arr] | None = None, config: TransmissionConfig | None = None
                        ) -> TransmissionReport:
    """Transmission angles μ (deg, module docstring) of the steer link and the rod at coordinates ``q`` and the
    placards they raise under ``config`` (DEFAULT thresholds when None). ``qd`` = {driver: dq/d driver} from a
    ``Pose`` (computed here with one LU factorisation when omitted). Never raises on a singular pose: the
    angle is NaN when the velocity cannot be solved."""
    cfg = config or TransmissionConfig()
    S = model.system
    q = np.asarray(q, float)
    p = dict(model.p0 if p is None else p)
    if qd is None:
        fac = factorise(S, q, p)
        qd = {d: fac.solve(S.nu(q, p, {driver_param(d): 1.0})) for d in model.drivers}
    X = S.state(q)
    top = model.hardpoints.topology
    out: list[TransmissionAngle] = []
    has_steer = top.steering in ("rack", "fixed_toe_link")
    e_steer = X.pt("TRO") - X.pt("TRI") if has_steer else np.zeros(3)
    if not has_steer:
        pass                                        # no steer link (trailing arms): no steer-link angle
    elif "rack_travel" in qd:
        v = S.velocity_state(qd["rack_travel"]).pt("TRO")
        out.append(TransmissionAngle("steer_link", "tie_rod", "steering_arm", "TRO",
                                     angle_between_link_and_motion(e_steer, v), "rack column dq/ds"))
    else:
        row = _steer_row(model)
        vr = None if row is None else released_velocity(model, q, p, row)
        mu = math.nan if vr is None else angle_between_link_and_motion(e_steer, S.velocity_state(vr).pt("TRO"))
        link = "tie_rod" if top.steering == "rack" else "toe_link"
        out.append(TransmissionAngle("steer_link", link, "steering_arm", "TRO", mu,
                                     "null motion with the steer-link row released, drivers held"))
    if top.rod is not None:
        bump = next((d for d in model.drivers if d != "rack_travel"), None)
        e_rod = X.pt("PI") - X.pt("PO")
        if bump is not None and bump in qd:
            V = S.velocity_state(qd[bump])
            vi, vo = V.pt("PI"), V.pt("PO")
        else:
            vi = vo = np.full(3, np.nan)
        col = f"{bump} column" if bump else "none"
        out.append(TransmissionAngle("rod_rocker", top.rod.kind, "rocker", "PI",
                                     angle_between_link_and_motion(e_rod, vi), col))
        out.append(TransmissionAngle("rod_arm", top.rod.kind, top.rod.attach, "PO",
                                     angle_between_link_and_motion(e_rod, vo), col))
    rep = TransmissionReport(out, cfg)
    for a in out:
        lev = cfg.level(a.angle_deg)
        if lev in ("critical", "warning"):
            code = CRITICAL if lev == "critical" else WARNING
            lim = cfg.critical_deg if lev == "critical" else cfg.warning_deg
            rep.messages.append(f"{code}: {a.name} transmission angle {a.angle_deg:.2f}° < {lim:g}° "
                                f"({cfg.source} threshold; 0° = toggle, loads in the {a.link} grow like 1/sin μ)")
            if code not in rep.placards:
                rep.placards.append(code)
    if CRITICAL in rep.placards and WARNING in rep.placards:
        rep.placards.remove(WARNING)
    return rep
