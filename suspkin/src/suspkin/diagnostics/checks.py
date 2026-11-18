"""The checks of the setup checker. Each check is a function of a context returning a list of ``Finding`` (empty =
passed) or raising ``NotApplicable`` (the subject lacks what the check needs: it is listed, not failed).

Corner checks work on any corner topology; vehicle checks need the front and rear files. Every explanation says what
the quantity is, why it matters and what usually fixes it; every threshold comes from ``Thresholds`` (the options
library presets plus the user's overrides). Theory references are to the team's theory reference (s01 … s12).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable

import numpy as np

from suspkin.diagnostics.context import CornerContext, VehicleContext
from suspkin.diagnostics.findings import Finding
from suspkin.status import Status


class NotApplicable(Exception):
    """The check does not apply to this subject (the message says why)."""


@dataclass(frozen=True)
class Check:
    id: str
    scope: str            # corner | vehicle
    title: str
    reference: str
    fn: Callable[[Any], list[Finding]]


CHECKS: dict[str, Check] = {}


def check(id: str, scope: str, title: str, reference: str):  # noqa: ANN201, A002
    def deco(fn):  # noqa: ANN001, ANN202
        CHECKS[id] = Check(id, scope, title, reference, fn)
        return fn
    return deco


def _where(ctx: CornerContext, pose: str = "design") -> dict[str, str]:
    return {"corner": ctx.label, "pose": pose}


def _range(ctx: Any, cid: str, value: float, key: str, unit: str, title: str, why: str, remedies: list[str],
           where: dict[str, str], critical_key: str | None = None, low_title: str = "", high_title: str = "",
           data: dict | None = None) -> list[Finding]:
    """A finding when ``value`` is outside the [lo, hi] threshold ``key`` (critical outside ``critical_key``).

    A value that is not a finite number (NaN, ±inf: an output that could not be computed at a pose that solved) is a
    warning saying so, never a silent pass (audit physics #4). A check whose output is non-finite by design (an
    instant centre at infinity) handles that case itself before calling this."""
    if not math.isfinite(value):
        return [Finding(cid, "warning", f"{CHECKS[cid].title}: the value is not a finite number ({value}), so the "
                        "limit could not be checked", float(value), unit, ctx.th.text(key, unit), where,
                        why + " The output came out as a non-finite number at a pose that solved: usually a degenerate "
                        "geometry (a spin axis nearly vertical, a horizontal steering axis, parallel lines) or a "
                        "missing input; the sweep placards say which.",
                        ["check the points for a typing error", "check the sweep placards (D DIVIDE_BY_ZERO) at "
                         "this pose"], CHECKS[cid].reference, {**dict(data or {}), "non_finite": True})]
    lo, hi = ctx.th.range(key)
    if lo <= value <= hi:
        return []
    sev, lim = "warning", ctx.th.text(key, unit)
    if critical_key is not None:
        clo, chi = ctx.th.range(critical_key)
        if not clo <= value <= chi:
            sev, lim = "critical", ctx.th.text(critical_key, unit)
    t = (low_title if value < lo else high_title) or title
    return [Finding(cid, sev, t, float(value), unit, lim, where, why, remedies, CHECKS[cid].reference,
                    dict(data or {}))]



#: topology-aware remedies (review general #11): the parts a remedy names for each topology. The double wishbone
#: keeps its phase-1 wording; a key missing for a topology falls back to the double-wishbone text.
REMEDIES: dict[str, dict[str, list[str]]] = {
    "kpi": {
        "double_wishbone": ["move the upper ball joint / strut top mount outboard to reduce KPI",
                            "check the ball-joint points for a typing error if KPI is negative"],
        "macpherson": ["move the strut top mount (ST) outboard to reduce KPI (the steering axis runs LBJ -> ST)",
                       "move the lower ball joint (LBJ) inboard, or check ST and LBJ for a typing error if KPI is negative"],
        "multilink": ["change where the upper and lower links' lines meet (the virtual ball joints): bring the upper "
                      "virtual joint outboard to reduce KPI", "check the link points for a typing error if KPI is negative"],
    },
    "caster": {
        "double_wishbone": ["move the upper ball joint (or strut top) rearward relative to the lower one for more caster",
                            "check the x of the ball joints: a sign error in x gives negative caster"],
        "macpherson": ["move the strut top mount (ST) rearward relative to the lower ball joint for more caster",
                       "check the x of ST and LBJ: a sign error in x gives negative caster"],
        "multilink": ["move the upper links' virtual joint rearward relative to the lower one for more caster",
                      "check the x of the link points: a sign error gives negative caster"],
    },
    "camber_recovery": {
        "double_wishbone": ["shorten the upper arm or raise its inner pivot (shorter front-view swing arm) for more "
                            "recovery", "reduce roll itself (springs, anti-roll bar) when more camber gain would cost "
                            "bump camber"],
        "macpherson": ["incline the strut more (strut top mount ST inboard) or raise the lower-arm inner pivots (LF, LR): a "
                       "shorter front-view swing arm gives more recovery", "reduce roll itself (springs, anti-roll bar)"],
        "multilink": ["shorten the upper links or raise their inner points (shorter front-view swing arm) for more "
                      "recovery", "reduce roll itself (springs, anti-roll bar)"],
        "trailing_arm": ["a pure trailing arm gives no camber recovery in roll: sweep its pivot axis (semi-trailing) or "
                         "use another layout", "reduce roll itself (springs, anti-roll bar)"],
        "semi_trailing_arm": ["increase the pivot-axis sweep (P1-P2 more inclined in plan view) for more recovery",
                              "reduce roll itself (springs, anti-roll bar)"],
    },
    "rc_height": {
        "double_wishbone": ["raise or lower the inner pivots of the arms (front-view swing-arm lines)",
                            "set front and rear RC heights together: the roll axis inclination matters as much as "
                            "either"],
        "macpherson": ["raise or lower the lower-arm inner pivots (LF, LR) or change the strut inclination (the line "
                       "perpendicular to the strut through ST)", "set front and rear RC heights together"],
        "multilink": ["raise or lower the links' inner points (front-view swing-arm lines)",
                      "set front and rear RC heights together"],
        "trailing_arm": ["tilt the pivot axis P1-P2 in front view (a pure trailing arm puts the RC on the ground)",
                         "set front and rear RC heights together"],
        "semi_trailing_arm": ["change the pivot-axis slope and sweep (P1, P2 heights)",
                              "set front and rear RC heights together"],
    },
    "swing_arm": {
        "double_wishbone": ["change the upper/lower arm length ratio and the inner pivot heights",
                            "check against camber_recovery: both come from the same lines"],
        "macpherson": ["change the strut inclination (top mount ST) and the lower-arm angle (inner pivot heights)",
                       "check against camber_recovery: both come from the same lines"],
        "multilink": ["change the upper and lower links' lengths and inner point heights",
                      "check against camber_recovery: both come from the same lines"],
        "semi_trailing_arm": ["change the pivot-axis sweep and slope (P1, P2)",
                              "check against camber_recovery: both come from the same lines"],
        "trailing_arm": ["a pure trailing arm's front-view swing arm is at infinity (pivot axis P1-P2 square to the "
                         "car): tilt or sweep the axis for a finite one", "check against camber_recovery: both come "
                         "from the same axis"],
    },
    "bump_steer": {
        "double_wishbone": ["raise or lower the inner tie-rod (rack) point or the outer steering-arm point: bump steer "
                            "is most sensitive to their heights", "align the tie rod with the instant axis of the arms "
                            "(front view)", "use the design studies (suspkin design) to hold bump steer while moving "
                            "the points"],
        "macpherson": ["raise or lower the inner tie-rod point (TRI) or the steering-arm point (TRO): the tie rod should "
                       "follow the arc of TRO about the lower arm and the strut", "align the tie rod with the line "
                       "from the strut's instant centre (front view)", "use the design studies (suspkin design) to "
                       "hold bump steer while moving TRI / TRO"],
        "multilink": ["raise or lower the toe-link / tie-rod ends (TRI, TRO): the toe link sets the toe change of a "
                      "multilink", "change the other links' lengths and inner heights only together with the toe "
                      "link", "use the design studies (suspkin design) to hold bump steer while moving the points"],
        "trailing_arm": ["a trailing arm has no tie rod: its toe change in bump comes from the pivot axis P1-P2; "
                         "square the axis to the car's centreline in plan view (any sweep steers the wheel in bump)",
                         "check P1 and P2 for a typing error in x or y"],
        "semi_trailing_arm": ["a semi-trailing arm has no tie rod: its toe change in bump comes from the pivot axis "
                              "sweep (plan view) and slope (P1, P2); reduce the sweep or tilt the axis to cancel it",
                              "check P1 and P2 for a typing error"],
    },
    "anti": {
        "double_wishbone": ["tilt the arms' side-view instant centre lines (raise/lower the front or rear inner pivots)",
                            "state the brake/drive split (vehicle.brake_front_fraction) for the real share"],
        "macpherson": ["tilt the lower-arm pivot axis in side view (LF vs LR height) or move the strut top mount "
                       "fore/aft", "state the brake/drive split (vehicle.brake_front_fraction) for the real share"],
        "multilink": ["tilt the links' side-view lines (raise/lower their front or rear inner points)",
                      "state the brake/drive split (vehicle.brake_front_fraction) for the real share"],
        "trailing_arm": ["tilt the pivot axis or raise/lower the pivots P1, P2 relative to the wheel centre",
                         "state the brake/drive split (vehicle.brake_front_fraction) for the real share"],
        "semi_trailing_arm": ["raise/lower the pivots P1, P2 relative to the wheel centre",
                              "state the brake/drive split (vehicle.brake_front_fraction) for the real share"],
    },
    "mr_level": {
        "double_wishbone": ["change the rocker arm lengths (PI and RD distances to the rocker axis)",
                            "move the damper/rod pickup along the arm (direct acting)"],
        "macpherson": ["the strut is the spring: its motion ratio is set by its angle to the wheel path; change the strut "
                       "inclination (ST, SL) or use a spring seat offset", "check SL and ST (a mistyped point gives a "
                       "negative ratio)"],
        "multilink": ["move the damper's lower mount (RD) along its arm or on the carrier, closer to the wheel for a "
                      "higher ratio", "check RD and DC (a negative ratio means the damper extends in bump)"],
        "trailing_arm": ["move the damper's arm mount (RD) farther from the pivot axis for a higher ratio",
                         "check RD and DC (a negative ratio means the damper extends in bump)"],
        "semi_trailing_arm": ["move the damper's arm mount (RD) farther from the pivot axis for a higher ratio",
                              "check RD and DC (a negative ratio means the damper extends in bump)"],
    },
    "mr_progression": {
        "double_wishbone": ["rotate the rocker on its axis (change the rod and damper angles to the rocker arms)",
                            "move the damper pickup so it passes through the perpendicular to its rocker arm later "
                            "in bump"],
        "macpherson": ["change the strut's angle to the lower arm (ST fore/aft, inboard/outboard): a strut's ratio "
                       "progression comes from its inclination change", "use a progressive spring if the geometry "
                       "cannot change"],
        "multilink": ["move the damper's chassis mount (DC) so the damper passes through the perpendicular to its arm "
                      "later in bump", "use a progressive spring or a bump rubber"],
        "trailing_arm": ["move the damper's chassis mount (DC) so the damper is perpendicular to the arm later in bump",
                         "use a progressive spring or a bump rubber"],
        "semi_trailing_arm": ["move the damper's chassis mount (DC) so the damper is perpendicular to the arm later in "
                              "bump", "use a progressive spring or a bump rubber"],
    },
}


def remedies(ctx: CornerContext, key: str) -> list[str]:
    """The remedies of ``key`` for the corner's topology (``REMEDIES``). A topology with no entry gets a generic text
    naming its own points, never another topology's parts (review parity F8)."""
    name = getattr(getattr(getattr(ctx, "hp", None), "topology", None), "suspension", None) or "double_wishbone"
    table = REMEDIES[key]
    if name in table:
        return list(table[name])
    return [f"change the {name} points that set this output (docs/TOPOLOGIES.md lists them); suspkin design can "
            "move them against a target", "check the points for a typing error"]

def _need_model(ctx: CornerContext):  # noqa: ANN202
    if ctx.model is None:
        raise NotApplicable(f"the corner does not build: {ctx._cache.get('model_error', '')}")
    return ctx.model


def _need_table(ctx: CornerContext):  # noqa: ANN202
    _need_model(ctx)
    t = ctx.table()
    if t is None:
        raise NotApplicable(f"the sweep did not run: {ctx._cache.get('table_error', '')}")
    return t


def _pose_text(row: dict[str, float]) -> str:
    s = f"bump {row.get('bump_mm', 0.0):+g} mm"
    if "rack_mm" in row and row["rack_mm"] != 0.0:
        s += f", rack {row['rack_mm']:+g} mm"
    return s


# ================================================================================================ corner: model

@check("topology.mobility", "corner", "mobility and redundancy (Grübler against the Jacobian rank)",
       "s06 'Cross-check with Grübler', input checks 5 and 7")
def chk_mobility(ctx: CornerContext) -> list[Finding]:
    from suspkin.topology import corner_mobility
    m = _need_model(ctx)
    rep = corner_mobility(m)
    out = []
    for iss in rep.issues:
        red = iss.status is Status.REDUNDANT_CONSTRAINTS
        out.append(Finding(
            "topology.mobility", "critical", "redundant constraints" if red else "mobility differs from Grübler",
            float(rep.numerical_mobility), "DOF", f"{rep.grubler.mobility} DOF (Grübler)", _where(ctx),
            "The joints over-constrain the linkage (or two elements are the same line): it only assembles at exact "
            "geometry, it binds or carries indeterminate loads when built, and the kinematic outputs depend on "
            "manufacturing errors. " + iss.message,
            ["remove the duplicated or redundant element (a link that repeats another, a second lateral locator)",
             "move one pickup so the two lines are no longer coincident or parallel",
             "if the redundancy is intended (bushed design), model the compliance instead of rigid joints"],
            CHECKS["topology.mobility"].reference, {"grubler": rep.grubler.to_dict(), "redundant": list(rep.redundant)}))
    return out


@check("assembly.range", "corner", "the corner assembles over the requested travel and steer",
       "s06 Algorithm C (TRAVEL_LIMIT, BRANCH_JUMP), s12 status codes")
def chk_assembly(ctx: CornerContext) -> list[Finding]:
    t = _need_table(ctx)
    bad = [i for i, s in enumerate(t.status) if s is not Status.OK]
    if not bad:
        return []
    r = t.row(bad[0])
    lo, hi = ctx.travel_range()
    return [Finding("assembly.range", "critical", f"the corner does not assemble at {len(bad)} of {len(t)} checked poses",
                    r["status"], "", f"bump {lo:g} … {hi:g} mm" + (f", rack ±{ctx.rack_max:g} mm" if ctx.has_rack else ""),
                    _where(ctx, _pose_text(r)),
                    "A pose that cannot be assembled is a link reaching full stretch, a rocker or tie rod going over "
                    "centre, or a branch jump: the real car binds or flips there. Every output beyond it is meaningless.",
                    ["shorten the requested travel to what the geometry allows, or add bump stops before it",
                     "lengthen the link that reaches full stretch, or move its pickup",
                     "for a steering toggle: move the tie-rod pickups (see linkage.transmission)"],
                    CHECKS["assembly.range"].reference, {"failed_rows": bad, "message": t.placards[bad[0]]})]


@check("linkage.transmission", "corner", "linkage toggle and transmission angles within travel and steer",
       "s04 / s06 toggle, s12 transmission-angle placards (D36)")
def chk_transmission(ctx: CornerContext) -> list[Finding]:
    t = _need_table(ctx)
    out = []
    for col, what in (("transmission_steer_link_deg", "steer / toe link"), ("transmission_rod_rocker_deg", "rod at the rocker"),
                      ("transmission_rod_arm_deg", "rod at its arm")):
        if col not in t.columns:
            continue
        v = t[col]
        if not np.any(np.isfinite(v)):
            continue
        i = int(np.nanargmin(v))
        mu = float(v[i])
        warn, crit = ctx.th.num("transmission_warning_deg"), ctx.th.num("transmission_critical_deg")
        if mu >= warn:
            continue
        sev = "critical" if mu < crit else "warning"
        out.append(Finding("linkage.transmission", sev, f"{what} approaches toggle (transmission angle {mu:.1f}°)", mu,
                           "deg", f">= {warn:g} deg (critical < {crit:g})", _where(ctx, _pose_text(t.row(i))),
                           "At 0° the link is in line with the motion it should drive: the mechanism toggles, the "
                           "force in the link grows like 1/sin μ and a small travel can flip the branch.",
                           ["move the link's pickup on the driven body so the link stays more nearly perpendicular "
                            "to that body's motion", "reduce the rack travel or wheel travel at which the toggle occurs",
                            "for a rocker: change the rocker arm angle (PI) or the rod direction"],
                           CHECKS["linkage.transmission"].reference, {"column": col}))
    return out


# ================================================================================================ corner: steering

def _assumed(ctx: CornerContext) -> dict[str, Any] | None:
    """The corner's assumed steering (the STEP import's "skip: not designed yet") as it stands for the current
    points (``assume.assumed_status``: 'assumed' or 'stale'), or None."""
    from suspkin.cad.pick.assume import assumed_status
    prov = ctx.hp.provenance if isinstance(ctx.hp.provenance, dict) else {}
    return assumed_status(ctx.hp.points, prov.get("assumed"))


def _not_measured(ctx: CornerContext) -> None:
    a = _assumed(ctx)
    if a is not None and a["state"] == "assumed":
        raise NotApplicable("the steering is assumed (not designed yet): zero bump steer by construction, not "
                            "measured; Ackermann and the steering ratio are not known either")


@check("topology.skipped", "corner", "a member left out as not designed yet", "docs/step_import.md, Skip")
def chk_skipped(ctx: CornerContext) -> list[Finding]:
    prov = ctx.hp.provenance if isinstance(ctx.hp.provenance, dict) else {}
    sk = prov.get("skipped")
    if not isinstance(sk, dict) or not sk.get("damper"):
        return []
    return [Finding("topology.skipped", "info", "damper not designed yet: left out of the model", None, "", "",
                    _where(ctx), str(sk["damper"]), ["design the damper and import the STEP file again"],
                    CHECKS["topology.skipped"].reference, {"skipped": ["damper"]})]


@check("steering.assumed", "corner", "steering assumed, not designed", "docs/step_import.md, assumed steering")
def chk_steering_assumed(ctx: CornerContext) -> list[Finding]:
    a = _assumed(ctx)
    out: list[Finding] = []
    if a is None:
        return out
    keys = ", ".join(str(k) for k in a["keys"])
    if a["state"] == "stale":
        return out + [Finding("steering.assumed", "warning", f"assumed steering ({keys}) no longer zero bump steer",
                              None, "", "", _where(ctx), a["note"],
                              ["skip the steering again in Import STEP (it is placed again for zero bump steer)",
                               "design the steering (rack or toe link) and type or import its points"],
                              CHECKS["steering.assumed"].reference, {"assumed": a["keys"], "moved": a["changed"]})]
    return out + [Finding("steering.assumed", "info", f"steering not designed: {keys} assumed", None, "", "",
                          _where(ctx), a["note"],
                          ["design the steering (rack or toe link) and import the STEP file again, or type its points"],
                          CHECKS["steering.assumed"].reference, {"assumed": a["keys"]})]


@check("steering.bump_steer", "corner", "bump steer magnitude at ride height", "s02 bump steer, s04, Dixon §6")
def chk_bump_steer(ctx: CornerContext) -> list[Finding]:
    _not_measured(ctx)
    z = _need_table(ctx)
    z = ctx.zero_rack()
    i = int(np.argmin(np.abs(z["bump_mm"])))
    v = float(z["bump_steer_deg_per_m"][i])
    return _range(ctx, "steering.bump_steer", v, "bump_steer_deg_per_m", "deg/m",
                  "bump steer outside the target band",
                  "Toe change with wheel travel steers the car over bumps and in roll (roll steer). Large values make the "
                  "car nervous on uneven roads and change the balance with ride height; + means toe-in in bump.",
                  remedies(ctx, "bump_steer"), _where(ctx), critical_key="bump_steer_critical_deg_per_m")


@check("steering.bump_steer_linearity", "corner", "bump-steer curve linearity over the travel",
       "s04 'bump steer', Dixon ε_BS2")
def chk_bump_steer_linearity(ctx: CornerContext) -> list[Finding]:
    _not_measured(ctx)
    _need_table(ctx)
    z = ctx.zero_rack()
    ok = np.isfinite(z["toe_deg"])
    if ok.sum() < 3:
        raise NotApplicable("too few solved poses for a fit")
    x, y = z["bump_mm"][ok], z["toe_deg"][ok]
    c = np.polyfit(x, y, 1)
    dev = float(np.max(np.abs(y - np.polyval(c, x))))
    lo, hi = ctx.th.range("bump_steer_nonlinearity_deg")
    if dev <= hi:
        return []
    return [Finding("steering.bump_steer_linearity", "warning", "bump-steer curve is strongly curved", dev, "deg",
                    ctx.th.text("bump_steer_nonlinearity_deg", "deg"), _where(ctx, f"bump {x[0]:g} … {x[-1]:g} mm"),
                    "A curved toe curve steers differently in bump and rebound: the car reacts asymmetrically to bumps "
                    "and roll steer changes with load. The deviation from the best straight line is shown.",
                    ["match the tie-rod length and angle to the arms' instant centre (a tie rod of the 'wrong' "
                     "length gives a parabolic toe curve)", "check the steering-arm point height relative to the "
                     "ball joints"], CHECKS["steering.bump_steer_linearity"].reference, {"fit_slope_deg_per_mm": float(c[0])})]


@check("steering.ackermann", "corner", "Ackermann % and its sign against the declared intent", "s04 Ackermann")
def chk_ackermann(ctx: CornerContext) -> list[Finding]:
    _not_measured(ctx)
    if not ctx.has_rack:
        raise NotApplicable("no rack steering")
    L = ctx.vnum("wheelbase_mm")
    if not math.isfinite(L):
        raise NotApplicable("vehicle.wheelbase_mm not given")
    t = _need_table(ctx)
    if "ackermann_pct" not in t.columns:
        raise NotApplicable("no symmetric steer grid")
    s = t.select(bump_mm=0.0) if np.any(np.isclose(t["bump_mm"], 0.0)) else t
    rk = s["rack_mm"]
    ack = s["ackermann_pct"]
    ok = np.isfinite(ack) & (rk > 0)
    if not ok.any():
        raise NotApplicable("no solved steered pose")
    ref = ctx.th.num("ackermann_reference_steer_fraction") * ctx.rack_max
    i = int(np.argmin(np.where(ok, np.abs(rk - ref), np.inf)))
    a = float(ack[i])
    where = _where(ctx, f"rack ±{rk[i]:g} mm")
    out = _range(ctx, "steering.ackermann", a, "ackermann_pct", "%", "Ackermann outside the preset range",
                 "Ackermann sets how much more the inner wheel steers than the outer. 100 % is the low-speed "
                 "geometric ideal; at high lateral acceleration the inner tyre is lightly loaded and less (or anti) "
                 "Ackermann is common. Extreme values scrub the tyres or upset turn-in.",
                 ["move the outer tie-rod point fore/aft relative to the kingpin (steering-arm angle)",
                  "move the rack fore/aft (with a front rack: further forward reduces Ackermann)"], where)
    intent = ctx.v("ackermann_intent")
    if intent is not None:
        want = str(intent).lower()
        tol = 10.0
        sign_ok = {"pro": a > tol, "parallel": abs(a) <= tol, "anti": a < -tol}.get(want)
        if sign_ok is None:
            try:
                tgt = float(intent)
                sign_ok = abs(a - tgt) <= 15.0
                want = f"{tgt:g} %"
            except (TypeError, ValueError):
                sign_ok = True
        if not sign_ok:
            out.append(Finding("steering.ackermann", "warning", f"Ackermann {a:+.0f} % does not match the declared "
                               f"intent ({want})", a, "%", f"intent: {want}", where,
                               "The geometry does the opposite of what the design intent says (vehicle.ackermann_intent): "
                               "either the intent or a steering point is wrong. Pro means the inner wheel steers more.",
                               ["check the outer tie-rod point (steering-arm angle) against the intent",
                                "if the intent has changed, update vehicle.ackermann_intent"],
                               CHECKS["steering.ackermann"].reference, {"intent": str(intent)}))
    return out


# ================================================================================================ corner: geometry

def _design_wheel(ctx: CornerContext):  # noqa: ANN202
    _need_model(ctx)
    p = ctx.design()
    if p is None or not p.ok:
        raise NotApplicable("design pose does not solve")
    return p.wheel()


def _steer_axis(ctx: CornerContext) -> None:
    if _need_model(ctx).steer_axis_keys is None:
        raise NotApplicable(f"{ctx.model.topology_name}: no steering axis")
    if not ctx.has_rack:
        raise NotApplicable("not a steered wheel (the steering-axis ranges are for steered wheels)")


@check("geometry.kpi", "corner", "kingpin inclination range", "s02 KPI")
def chk_kpi(ctx: CornerContext) -> list[Finding]:
    _steer_axis(ctx)
    w = _design_wheel(ctx)
    return _range(ctx, "geometry.kpi", w.kpi_deg, "kpi_deg", "deg", "KPI outside the preset range",
                  "Kingpin inclination with the scrub radius sets the steering self-centring from vertical load and the "
                  "camber lost when steering. Too much makes the wheel jack the car up and lose camber at lock; negative "
                  "KPI (top outboard) is unusual and often a swapped or mistyped point.",
                  remedies(ctx, "kpi"), _where(ctx))


@check("geometry.caster", "corner", "caster angle range", "s02 caster")
def chk_caster(ctx: CornerContext) -> list[Finding]:
    _steer_axis(ctx)
    w = _design_wheel(ctx)
    return _range(ctx, "geometry.caster", w.caster_deg, "caster_deg", "deg", "caster outside the preset range",
                  "Caster gives straight-line stability, steering feel and camber gain with steer (outer wheel gains "
                  "negative camber). Negative caster is unstable; very high caster makes the steering heavy.",
                  remedies(ctx, "caster"), _where(ctx))


@check("geometry.scrub_radius", "corner", "scrub radius (ground offset) range", "s02 scrub radius")
def chk_scrub(ctx: CornerContext) -> list[Finding]:
    _steer_axis(ctx)
    w = _design_wheel(ctx)
    return _range(ctx, "geometry.scrub_radius", w.scrub_radius_mm, "scrub_radius_mm", "mm",
                  "scrub radius outside the preset range",
                  "The scrub radius is the lever of the longitudinal tyre forces about the steering axis: large values "
                  "feed braking, traction and bump forces into the steering (kickback, torque steer, pull with uneven "
                  "grip); positive = steering axis meets the ground inboard of the contact patch.",
                  ["move the ball joints outboard (closer to the wheel centre plane), or increase the wheel offset",
                   "reduce KPI, which lowers the scrub radius for the same wheel-centre offset"], _where(ctx))


@check("geometry.trail", "corner", "mechanical trail range", "s02 trail")
def chk_trail(ctx: CornerContext) -> list[Finding]:
    _steer_axis(ctx)
    w = _design_wheel(ctx)
    return _range(ctx, "geometry.trail", w.trail_mm, "trail_mm", "mm", "mechanical trail outside the preset range",
                  "Mechanical trail is the lever of the lateral tyre force about the steering axis: it sets the "
                  "self-aligning torque and steering weight. Negative trail makes the steering go light or unstable; "
                  "large trail makes it heavy.",
                  ["change caster (more caster = more trail)", "move the steering axis fore/aft relative to the wheel "
                   "centre (spindle offset in x)"], _where(ctx))


@check("geometry.camber_recovery", "corner", "camber gain against roll (camber compensation)", "s02 roll camber")
def chk_camber_recovery(ctx: CornerContext) -> list[Finding]:
    _need_model(ctx)
    rs = ctx.roll(0.0)
    if rs.status is not Status.OK:
        raise NotApplicable(f"symmetric roll does not solve ({rs.status.value})")
    outer = -float(rs.roll_camber_ground_left)          # the left wheel is the inner one in a right-side-down roll
    rec = 100.0 * (1.0 - outer)
    return _range(ctx, "geometry.camber_recovery", rec, "camber_recovery_pct", "%",
                  "camber compensation in roll outside the preset range",
                  "In roll the body leans and takes the wheels with it: without camber gain the outer tyre leans out by "
                  "the full roll angle and loses grip. The figure is the share of body roll the suspension gives back "
                  "as camber on the outer wheel (100 % = the outer wheel stays upright).",
                  remedies(ctx, "camber_recovery"),
                  _where(ctx, "roll 0°"), low_title="little camber compensation in roll",
                  high_title="very large camber compensation in roll (short swing arm)",
                  data={"outer_ground_camber_deg_per_deg": outer})


# ================================================================================================ corner: roll centre

def _rc_key(ctx: CornerContext) -> str:
    return "rc_height_rear_mm" if ctx.axle == "rear" else "rc_height_front_mm"


@check("roll_centre.height", "corner", "kinematic roll-centre height at ride height", "s03 KRC")
def chk_rc_height(ctx: CornerContext) -> list[Finding]:
    _need_table(ctx)
    z = ctx.zero_rack()
    i = int(np.argmin(np.abs(z["bump_mm"])))
    h = float(z["krc_z_mm"][i])
    return _range(ctx, "roll_centre.height", h, _rc_key(ctx), "mm", "roll-centre height outside the preset range",
                  "The roll-centre height splits lateral load transfer between the links (geometric, fast) and the "
                  "springs (elastic, through roll). A high RC reduces roll but jacks the car up and transfers load "
                  "abruptly; a low one gives more roll for the same springs.",
                  remedies(ctx, "rc_height"),
                  _where(ctx), data={"axle": ctx.axle or "unknown"})


@check("roll_centre.ground_crossing", "corner", "roll centre crossing the ground within the travel", "s03 KRC migration")
def chk_rc_crossing(ctx: CornerContext) -> list[Finding]:
    _need_table(ctx)
    z = ctx.zero_rack()
    h = z["krc_z_mm"]
    ok = np.isfinite(h)
    if ok.sum() < 2:
        raise NotApplicable("roll centre not available")
    if np.all(h[ok] > 0) or np.all(h[ok] < 0) or np.all(np.abs(h[ok]) < 1e-6):
        return []                                   # (all zero: coincident swing-arm lines on the ground, s03)
    lo, hi = float(np.nanmin(h)), float(np.nanmax(h))
    return [Finding("roll_centre.ground_crossing", "warning", "roll centre crosses the ground within the wheel travel",
                    lo, "mm", "stays on one side of the ground", _where(ctx, f"bump {z['bump_mm'][0]:g} … "
                                                                            f"{z['bump_mm'][-1]:g} mm"),
                    "When the roll centre passes through the ground the geometric (jacking) force reverses: the car "
                    "jacks up at one ride height and down at another, and the load transfer changes character with "
                    "ride height and aero load.",
                    ["raise the RC at ride height so its migration keeps it above ground",
                     "reduce the RC migration (arm length ratio, inner pivot heights)"],
                    CHECKS["roll_centre.ground_crossing"].reference, {"min_mm": lo, "max_mm": hi})]


@check("roll_centre.lateral_migration", "corner", "lateral roll-centre migration per degree of roll", "s03 KRC in roll")
def chk_rc_migration(ctx: CornerContext) -> list[Finding]:
    _need_model(ctx)
    a, b = ctx.roll(-1.0), ctx.roll(1.0)
    if a.status is not Status.OK or b.status is not Status.OK or a.krc is None or b.krc is None:
        raise NotApplicable("symmetric roll does not solve")
    if a.krc.at_infinity or b.krc.at_infinity:
        z = ctx.zero_rack() if ctx.table() is not None else None
        i0 = int(np.argmin(np.abs(z["bump_mm"]))) if z is not None and len(z) else None
        if i0 is not None and "fvic_at_infinity" in z.columns and z["fvic_at_infinity"][i0] > 0.5:
            # review general #8: parallel swing-arm lines by design (a pure trailing arm, equal parallel arms)
            return [Finding("roll_centre.lateral_migration", "info", "roll centre at infinity in roll (parallel "
                            "swing-arm lines by design)", math.inf, "mm/deg", ctx.th.text(
                                "rc_lateral_migration_mm_per_deg", "mm/deg"), _where(ctx, "roll ±1°"),
                            "The front-view swing-arm lines are parallel at ride height (a pure trailing arm, or "
                            "equal parallel arms), so in roll they stay parallel and the kinematic RC is at infinity "
                            "(s03 'Lines parallel but distinct'): inherent to the layout, not a fault. The load "
                            "transfer is then set by the springs; the force-based RC is the useful measure.",
                            ["accept it as a property of the layout", "converge the arm lines (or sweep a trailing "
                             "arm's pivot axis) if a finite roll centre is wanted"],
                            CHECKS["roll_centre.lateral_migration"].reference)]
        return [Finding("roll_centre.lateral_migration", "warning", "roll centre goes to infinity at ±1° of roll", math.inf,
                        "mm/deg", ctx.th.text("rc_lateral_migration_mm_per_deg", "mm/deg"), _where(ctx, "roll ±1°"),
                        "The two swing-arm lines become parallel in roll: the RC is undefined and flips side with "
                        "the smallest asymmetry, so the load transfer is unpredictable.",
                        ["make the front-view swing-arm lines converge more (shorter swing arms)"],
                        CHECKS["roll_centre.lateral_migration"].reference)]
    mig = abs(b.krc.y - a.krc.y) / 2.0
    return _range(ctx, "roll_centre.lateral_migration", mig, "rc_lateral_migration_mm_per_deg", "mm/deg",
                  "large lateral roll-centre migration",
                  "A roll centre that runs sideways in roll changes the effective roll-centre height and the jacking "
                  "between left and right turns and through a corner; it usually means nearly parallel swing-arm "
                  "lines (long, similar swing arms).",
                  ["shorten the front-view swing arms (more converging arm lines)",
                   "keep the RC height moderate: migration grows with nearly parallel arm lines"],
                  _where(ctx, "roll ±1°"), critical_key="rc_lateral_migration_critical_mm_per_deg")


@check("geometry.ic_length", "corner", "front-view instant-centre (swing-arm) length", "s03 FVIC")
def chk_ic_length(ctx: CornerContext) -> list[Finding]:
    _need_table(ctx)
    z = ctx.zero_rack()
    i = int(np.argmin(np.abs(z["bump_mm"])))
    if z["fvic_at_infinity"][i] > 0.5:
        # audit physics #4: an FVIC at infinity is the limit of a long swing arm, so it gets what a finite length past
        # the upper bound gets (a warning), not a softer info; only a pure trailing arm, parallel by its layout (no
        # front-view swing arm can exist), stays info, as roll_centre.lateral_migration treats it
        lo, hi = ctx.th.range("fvic_length_mm")
        inherent = getattr(getattr(ctx.hp, "topology", None), "suspension", "") == "trailing_arm"
        sev = "info" if inherent or hi == math.inf else "warning"
        return [Finding("geometry.ic_length", sev, "front-view instant centre at infinity (parallel arms): swing arm "
                        "longer than the range" if sev == "warning" else
                        "front-view instant centre at infinity (parallel arms)", math.inf,
                        "mm", ctx.th.text("fvic_length_mm", "mm"), _where(ctx),
                        "Parallel arm lines: no camber gain in bump and the RC at the arms' height ratio. Fine for some "
                        "designs; stated so it is a choice. It is judged like a finite swing arm longer than the "
                        "range (a nearly parallel pair of arms)." + (" A pure trailing arm has parallel lines by its "
                                                                     "layout." if inherent else ""),
                        ["converge the arm lines if camber gain is wanted"] + remedies(ctx, "swing_arm"),
                        CHECKS["geometry.ic_length"].reference, {"at_infinity": True})]
    L = abs(float(z["fvic_y_mm"][i] - z["cp_y_mm"][i]))
    return _range(ctx, "geometry.ic_length", L, "fvic_length_mm", "mm", "swing-arm length outside the preset range",
                  "The front-view swing-arm length sets the camber gain in bump (≈ 1/length) and, with its height, the "
                  "roll centre. A very short swing arm gives large camber and track changes (tyre scrub over bumps); "
                  "a very long one gives almost none.",
                  remedies(ctx, "swing_arm"), _where(ctx))


# ================================================================================================ corner: anti

@check("anti.pitch", "corner", "anti-dive, anti-squat and anti-lift ranges", "s03 anti geometry")
def chk_anti(ctx: CornerContext) -> list[Finding]:
    """The anti percentages of the axle against the preset ranges, which are for the actual percentage (this
    axle's share of the brake or drive force, s03: % = 100 · share · tan θ · L/H). With the share known
    (``brake_front_fraction``; ``drive_front_fraction`` or a stated two-wheel ``drive``) the actual value is judged.
    With it unknown only the full-share value (this axle taking the whole force) exists; since 0 <= share <= 1 the
    actual value lies between 0 and the full share, so a full share inside [0, hi] passes, a negative one warns (the
    sign does not depend on the share) and one above hi is an info asking for the share, never a critical. The
    brake / drive layout (``brake_reaction``, ``drive_reaction``, ``drive``; default outboard brakes and rear hub
    motors) sets the force line and is stated in every finding."""
    if ctx.axle not in ("front", "rear"):
        raise NotApplicable("the file does not say front or rear (axle:)")
    t = _need_table(ctx)
    if "anti_braking_full_share_pct" not in t.columns:
        raise NotApplicable("vehicle.cg_height_mm and vehicle.wheelbase_mm are needed")
    cfg = ctx.anti_config()
    if cfg is None:
        raise NotApplicable("vehicle.cg_height_mm and vehicle.wheelbase_mm are needed")
    z = ctx.zero_rack()
    i = int(np.argmin(np.abs(z["bump_mm"])))
    out: list[Finding] = []
    layout = cfg.layout_text()
    front = ctx.axle == "front"
    p, tr = cfg.brake_front_fraction, cfg.drive_front_fraction
    items = [("braking", "anti_dive_pct" if front else "anti_lift_pct",
              "anti-dive" if front else "anti-lift (rear, braking)",
              None if p is None else (p if front else 1.0 - p), "brake", "vehicle.brake_front_fraction")]
    if cfg.drive[ctx.axle] != "none":
        items.append(("driving", "anti_squat_pct" if not front else "anti_lift_pct",
                      "anti-squat" if not front else "anti-lift (front, driving)",
                      None if tr is None else (tr if front else 1.0 - tr), "drive",
                      "vehicle.drive_front_fraction (or drive: rear | front)"))
    for kind, key, name, share, force, share_key in items:
        full = float(z[f"anti_{kind}_full_share_pct"][i])
        why = (f"{name.capitalize()} is the share of the pitch load transfer the links carry instead of the springs "
               "(100 % = no pitch from that force). Too much makes the suspension stiff and jacking under "
               "braking/traction, and over 100 % pitches the car the wrong way; negative values add pitch. "
               f"Layout used: {layout}.")
        data = {"column": f"anti_{kind}_pct", "layout": layout, "full_share_pct": full}
        if share is not None:
            v = float(z[f"anti_{kind}_pct"][i])
            data.update(basis="actual", share=share)
            out += _range(ctx, "anti.pitch", v, key, "%", f"{name} outside the preset range",
                          why + f" Actual percentage: this axle takes {100 * share:.0f} % of the {force} force "
                          f"(full share {full:.1f} %).", remedies(ctx, "anti"), _where(ctx),
                          critical_key="anti_critical_pct", data=data)
            continue
        data.update(basis="full share", share=None, column=f"anti_{kind}_full_share_pct")
        if not math.isfinite(full):
            out += _range(ctx, "anti.pitch", full, key, "%", f"{name} (full share)", why, remedies(ctx, "anti"),
                          _where(ctx), data=data)
            continue
        lo, hi = ctx.th.range(key)
        if full < min(lo, 0.0):
            out.append(Finding("anti.pitch", "warning", f"{name} negative (full share)", full, "%",
                               ctx.th.text(key, "%"), _where(ctx), why + f" The {force} share is unknown (give "
                               f"{share_key}), so this is the full-share value; the sign holds whatever the share.",
                               remedies(ctx, "anti"), CHECKS["anti.pitch"].reference, data))
        elif full > hi:
            out.append(Finding("anti.pitch", "info", f"{name} full-share value above the range: give the {force} "
                               "split to judge it", full, "%", f"{ctx.th.text(key, '%')} (for the actual value; it "
                               "lies between 0 and the full share)", _where(ctx),
                               why + f" The {force} share is unknown (give {share_key}): the full-share value assumes "
                               "this axle takes the whole force, an upper bound of the actual percentage.",
                               [f"give {share_key} in the vehicle block"] + remedies(ctx, "anti"),
                               CHECKS["anti.pitch"].reference, data))
    return out


# ================================================================================================ corner: spring/damper

def _mr_row(ctx: CornerContext) -> tuple[Any, int]:
    _need_table(ctx)
    z = ctx.zero_rack()
    if "motion_ratio" not in z.columns or not np.any(np.isfinite(z["motion_ratio"])):
        raise NotApplicable("no spring/damper in the corner")
    return z, int(np.argmin(np.abs(z["bump_mm"])))


@check("motion_ratio.level", "corner", "motion ratio level", "s05 motion ratio")
def chk_mr_level(ctx: CornerContext) -> list[Finding]:
    z, i = _mr_row(ctx)
    mr = float(z["motion_ratio"][i])
    return _range(ctx, "motion_ratio.level", mr, "motion_ratio", "-", "motion ratio outside the preset range",
                  "The wheel rate is k·MR²: a low motion ratio needs a very stiff spring and a damper working over a "
                  "tiny stroke (poor resolution, friction dominates); a negative ratio means the damper extends in "
                  "bump (a mistyped point or the wrong rocker side).",
                  remedies(ctx, "mr_level"), _where(ctx), critical_key="motion_ratio_critical",
                  low_title="motion ratio low", high_title="motion ratio high")


@check("motion_ratio.progression", "corner", "motion-ratio progression (rising / falling rate)", "s05 rising-rate factor")
def chk_mr_progression(ctx: CornerContext) -> list[Finding]:
    z, i = _mr_row(ctx)
    d = float(z["dmr_dz_per_m"][i])
    return _range(ctx, "motion_ratio.progression", d, "dmr_dz_per_m", "1/m", "motion-ratio progression outside the band",
                  "dMR/dz sets how the wheel rate changes with travel: a falling rate (MR drops in bump) softens the "
                  "suspension as it compresses, so it bottoms easily and the platform changes with aero load; a "
                  "strongly rising rate makes the car harsh at full bump.",
                  remedies(ctx, "mr_progression"),
                  _where(ctx), low_title="falling-rate suspension (MR decreases in bump)",
                  high_title="strongly rising rate")


@check("damper.stroke", "corner", "damper stroke against wheel travel", "s05 motion ratio; s11 limits of operation")
def chk_damper_stroke(ctx: CornerContext) -> list[Finding]:
    """The damper's travel from the design position against the wheel travel. When the travel follows the car
    (``suspkin.travel``: it ends where the damper does), the requirement is the preset's design travel: a damper that
    ends the wheel travel short of it is critical. With a design travel set in the project, the damper must cover it."""
    from suspkin.travel import damper_available, solved_line
    z, _ = _mr_row(ctx)
    L = z["damper_length_mm"]
    if not np.any(np.isfinite(L)):
        raise NotApplicable("no damper length")
    i0 = int(np.argmin(np.abs(z["bump_mm"])))
    comp = float(L[i0] - np.nanmin(L))
    ext = float(np.nanmax(L) - L[i0])
    av = damper_available(ctx.vehicle, ctx.axle)
    if av is None:
        return [Finding("damper.stroke", "info", "damper travel not stated: stroke not checked", comp + ext, "mm",
                        "vehicle.damper_travel_mm [bump, rebound], or damper_stroke_mm with "
                        "damper_compressed_at_design_mm", _where(ctx),
                        "The checker needs the damper's available travel from static to compare with the travel the "
                        "geometry asks for.", ["add the damper stroke and its design position (Car data in the app, or "
                                               "vehicle.damper_stroke_mm and damper_compressed_at_design_mm)"],
                        CHECKS["damper.stroke"].reference)]
    avail_b, avail_r, _notes = av
    out = []
    lo, hi = ctx.travel_range()
    why = ("The damper reaches its end stop before the wheel reaches the travel the car is designed for: the stop "
           "becomes the spring, loads spike and the outputs beyond it are not real.")
    fixes = ["use a damper with more stroke, or a lower motion ratio",
             "reduce the design wheel travel / add a bump stop that engages first",
             "re-centre the static position in the stroke (preload/ride height)"]
    tr = ctx.travel()
    if tr is not None and tr.bump_stop_mm is not None:
        # the stop does not end the checked travel (that goes on to full damper compression): where it engages
        out.append(Finding("damper.stroke", "info", f"the bump stop engages at {tr.bump_stop_mm:.1f} mm of bump",
                           tr.bump_stop_mm, "mm", "", _where(ctx, f"bump {tr.bump_stop_mm:.6g} mm"),
                           "From there the bump stop adds its rate to the spring: the wheel rate rises and the car "
                           "rides on the stop in the hardest corners and bumps.",
                           ["check the stop's gap and rate against the wheel travel the car uses"],
                           CHECKS["damper.stroke"].reference, {"bump_stop_mm": tr.bump_stop_mm}))
    if tr is not None and tr.design_bump.source != "design":
        # the travel follows the car: the preset's travel is what the damper must allow
        req = ctx.th.travel()
        try:
            zl, dl, _e, _q = solved_line(ctx.model)
            d0 = float(dl[int(np.argmin(np.abs(zl)))])
        except Exception:  # noqa: BLE001 - the needed travel is then not stated
            zl = dl = None
        for what, side, key, lim, have in (("bump", 1, "bump_mm", tr.bump, avail_b),
                                           ("rebound", -1, "rebound_mm", tr.rebound, avail_r)):
            want = float(req.get(key, 25.0))
            c = tr.candidates.get(what, {}).get("damper")
            if c is None or c.value_mm >= want - 1e-6:
                continue
            need = math.nan
            if zl is not None:
                dz = np.interp(side * want, zl, dl, left=math.nan, right=math.nan)
                need = float(side * (d0 - dz)) if math.isfinite(dz) else math.nan
            out.append(Finding("damper.stroke", "critical", f"the damper ends the {what} travel at {c.value_mm:.1f} mm "
                               f"({c.text}), short of the {want:g} mm design travel of the preset", c.value_mm, "mm",
                               f">= {want:g} mm ({what})", _where(ctx, f"bump {side * c.value_mm:.6g} mm"), why, fixes,
                               CHECKS["damper.stroke"].reference,
                               {"needed": need, "available": have, "wheel_travel_mm": c.value_mm,
                                "required_mm": want}))
        return out
    for need, have, what in ((comp, avail_b, "bump"), (ext, avail_r, "rebound")):
        # 1e-6 mm: a travel that ends exactly at the damper's stop is not beyond it
        if need > have + 1e-6:
            out.append(Finding("damper.stroke", "critical", f"damper runs out of {what} travel within the requested "
                               f"wheel travel ({need:.1f} mm needed, {have:g} mm available)", need, "mm",
                               f"<= {have:g} mm ({what})", _where(ctx, f"bump {lo:g} … {hi:g} mm"), why, fixes,
                               CHECKS["damper.stroke"].reference, {"needed": need, "available": have}))
    return out


# ================================================================================================ corner: compliance, clearance

@check("compliance.steer_camber", "corner", "compliance steer and camber under lateral force", "s09 compliance")
def chk_compliance(ctx: CornerContext) -> list[Finding]:
    m = _need_model(ctx)
    if m.topology_name != "double_wishbone":
        raise NotApplicable(f"the compliance model covers the double wishbone (not {m.topology_name})")
    from suspkin.compliance import CompliantCorner, CompliantSpec
    from suspkin.forces.structure import PatchLoad
    p = ctx.design()
    if p is None or not p.ok:
        raise NotApplicable("design pose does not solve")
    k = ctx.vnum("spring_rate_N_per_mm")
    spec = CompliantSpec()
    try:
        cc = CompliantCorner(m, p.q, spec, spring_rate=k if math.isfinite(k) else None)
        F = ctx.th.num("compliance_load_N")
        d = cc.solve_linear(PatchLoad(force=(0.0, -F, 0.0)))
    except Exception as exc:  # noqa: BLE001 - reported, not raised (s12)
        raise NotApplicable(f"compliance solve failed: {exc}") from exc
    out = []
    if d.status is not Status.OK:
        raise NotApplicable(f"compliance solve status {d.status.value}")
    for val, key, what in ((d.toe_deg, "compliance_steer_deg_per_kN", "toe"),
                           (d.camber_deg, "compliance_camber_deg_per_kN", "camber")):
        v = float(val) * 1000.0 / F
        out += _range(ctx, "compliance.steer_camber", v, key, "deg/kN", f"compliance {what} under lateral force too large",
                      "Elastic deflection of the links, rod ends and brackets changes toe and camber under load: "
                      "compliance steer changes the balance with lateral g (it acts like roll steer) and makes the car "
                      "vague. Computed with the library's default stiffness classes: an estimate until measured.",
                      ["stiffen the dominant element (usually the chassis brackets of the toe/tie link and the lower "
                       "rear pickup; see suspkin compliance ranking)", "move the toe link so the lateral force line "
                       "passes closer to the compliance centre"], _where(ctx),
                      data={"assumption": "library default stiffness classes (defaults.yaml compliance)"})
    return out


@check("clearance.clash", "corner", "clearance clashes between links, strut, arms and the car's own rim", "clearance (D27)")
def chk_clearance(ctx: CornerContext) -> list[Finding]:
    """Every topology (parity phase): link / strut / arm capsules from the corner's own constraints, the rim from the
    corner's wheel spec (wheel.rim_preset or wheel.rim; review general #1, #6). Without a wheel spec the links are
    still checked against each other and a warning says that clearance to the rim cannot be checked: the checker
    never assumes a generic rim."""
    m = _need_model(ctx)
    from suspkin.clearance import clearance_sweep
    from suspkin.clearance.scene import Envelope, EnvelopeError, resolve_rim
    lo, hi = ctx.travel_range()
    steer = (-ctx.rack_max, ctx.rack_max, ctx.rack_max) if (ctx.has_rack and "rack_travel" in m.drivers) else None
    try:
        env = resolve_rim(Envelope(required={"default": ctx.th.num("clearance_required_mm")}), m.hardpoints)
    except EnvelopeError as exc:
        raise NotApplicable(f"the corner's wheel spec names an unknown rim: {exc}") from exc
    try:
        res = clearance_sweep(m, env, bump=(lo, hi, hi - lo), steer=steer)
    except Exception as exc:  # noqa: BLE001
        raise NotApplicable(f"clearance sweep failed: {exc}") from exc
    rim = env.rim_source
    out = []
    if not res.rim_checked:
        out.append(Finding("clearance.clash", "warning", "clearance to the rim cannot be checked: no wheel spec",
                           math.nan, "mm", "a wheel spec", _where(ctx, "all poses"),
                           "The corner has no rim: neither wheel.rim_preset (a rims.yaml preset) nor wheel.rim "
                           "(the rim drawing's parameters or profile) is given, so the links were checked against "
                           "each other only. The checker does not assume a generic rim.",
                           ["add wheel: {rim_preset: <preset>} to the corner (python -m suspkin library show rims)",
                            "or give the rim drawing as wheel.rim (barrel_radius, flange_radius, width, offset, ...)"],
                           CHECKS["clearance.clash"].reference, {"pair": "", "rim": "missing"}))
    for r in res.results:
        if r.ok:
            continue
        sev = "critical" if r.min_mm < 0 else "warning"
        out.append(Finding("clearance.clash", sev, f"{r.pair}: {'clash' if r.min_mm < 0 else 'below required clearance'}",
                           float(r.min_mm), "mm", f">= {r.required_mm:g} mm", _where(ctx, f"bump {r.bump_mm:+g} mm, rack "
                                                                                       f"{r.rack_mm:+g} mm"),
                           "Two parts occupy (or nearly occupy) the same space at this pose. The rim is the car's own "
                           f"({rim}); link and strut diameters are the library's generic sizes.",
                           ["move the link or its pickup away from the rim / other link",
                            "check with the real part drawings (a clearance envelope file)"],
                           CHECKS["clearance.clash"].reference, {"pair": r.pair, "rim": rim}))
    return out


@check("tolerance.sensitive_points", "corner", "hardpoints whose manufacturing tolerance moves bump steer or camber gain",
       "s07 hardpoint sensitivity, s11 tolerance")
def chk_sensitivity(ctx: CornerContext) -> list[Finding]:
    m = _need_model(ctx)
    from suspkin.sensitivity.hardpoints import hardpoint_sensitivity
    try:
        S = hardpoint_sensitivity(m, ("bump_steer_deg_per_m", "bump_camber_deg_per_m"))
    except Exception as exc:  # noqa: BLE001
        raise NotApplicable(f"sensitivity failed: {exc}") from exc
    if S.status is not Status.OK:
        raise NotApplicable(f"sensitivity status {S.status.value}")
    t = ctx.th.num("sensitivity_tolerance_mm")
    out = []
    for oi, (name, lim_key) in enumerate((("bump_steer_deg_per_m", "sensitivity_bump_steer_deg_per_m"),
                                          ("bump_camber_deg_per_m", "sensitivity_camber_gain_deg_per_m"))):
        lim = ctx.th.num(lim_key)
        row = np.abs(np.asarray(S.matrix[oi], float)) * t
        hits = [(S.labels[j], float(row[j])) for j in np.argsort(-row) if row[j] > lim]
        if hits:
            out.append(Finding("tolerance.sensitive_points", "warning",
                               f"±{t:g} mm on {', '.join(h[0] for h in hits[:4])} moves {name} by more than {lim:g}",
                               hits[0][1], "deg/m",
                               f"<= {lim:g} deg/m per ±{t:g} mm", _where(ctx),
                               "These coordinates must be held tighter than the general tolerance (or adjustable): a "
                               "manufacturing error of that size alone changes the output beyond its limit.",
                               ["give these points a tighter drawing tolerance or a shim/adjuster",
                                "run suspkin tolerance for the full stack-up and allocation"],
                               CHECKS["tolerance.sensitive_points"].reference, {"points": hits[:8]}))
    return out


# ================================================================================================ corner: inputs

@check("input.plausibility", "corner", "suspicious inputs (range, units, side, short links, ground)", "s01, s06 input checks")
def chk_plausibility(ctx: CornerContext) -> list[Finding]:
    from suspkin.model.hardpoints import link_pairs
    hp = ctx.hp
    P = hp.points
    out: list[Finding] = []
    lim = ctx.th.num("plausible_coordinate_mm")
    far = [(k, float(np.max(np.abs(v)))) for k, v in P.items() if np.max(np.abs(v)) > lim]
    if far:
        out.append(Finding("input.plausibility", "critical", f"points far from the car: {', '.join(k for k, _ in far)}",
                           far[0][1], "mm", f"|coordinate| <= {lim:g} mm", _where(ctx, "input"),
                           "A hardpoint metres away from the car is a typing error, a wrong origin or a units mistake.",
                           ["check the units and origin in conventions", "check the listed points for a typo"],
                           CHECKS["input.plausibility"].reference))
    spread = max(float(np.max(np.ptp(np.array(list(P.values())), axis=0))), 1e-9)
    if spread < 50.0:
        out.append(Finding("input.plausibility", "critical", "the whole corner fits in a few centimetres: units are "
                           "probably metres or inches typed as mm", spread, "mm", "a corner spans hundreds of mm",
                           _where(ctx, "input"), "suspkin converts with conventions.units; a file in metres labelled mm "
                           "gives a model 1000 times too small.", ["set conventions.units to m (or in)"],
                           CHECKS["input.plausibility"].reference))
    R = hp.loaded_radius
    if R is not None and np.isfinite(R) and R < 50.0 and spread > 50.0:
        out.append(Finding("input.plausibility", "critical", "loaded radius in different units from the points", R, "mm",
                           "a tyre radius of 150-400 mm", _where(ctx, "input"),
                           "The wheel radius looks like metres while the points are mm (mixed units).",
                           ["give wheel.loaded_radius in the file's units"], CHECKS["input.plausibility"].reference))
    elif R is not None and np.isfinite(R):
        dz = abs(float(P["WC"][2]) - R)
        if dz > ctx.th.num("wheel_centre_vs_radius_mm"):
            out.append(Finding("input.plausibility", "warning", "wheel-centre height and loaded radius disagree: the ground "
                               "is not at z = 0", dz, "mm", f"|z_WC − R_L| <= {ctx.th.num('wheel_centre_vs_radius_mm'):g} mm",
                               _where(ctx, "input"),
                               "suspkin measures heights (roll centres, anti %) from z = 0 = the ground. A wrong origin "
                               "shifts every height output by the same amount.",
                               ["set conventions.origin_offset so the ground is at z = 0",
                                "check wheel.loaded_radius"], CHECKS["input.plausibility"].reference, {"dz": dz}))
    if hp.warnings:
        for w in hp.warnings:
            if "y > 0" in w:
                out.append(Finding("input.plausibility", "warning", "left corner with its wheel centre at y < 0: left and "
                                   "right swapped?", float(P["WC"][1]), "mm", "y > 0 for a left corner",
                                   _where(ctx, "input"), "ISO axes have y to the LEFT; a right corner typed as side: left "
                                   "(or a CAD frame with y to the right) mirrors every output.",
                                   ["check side: and the frame (SAE has y to the right)"], CHECKS["input.plausibility"].reference))
    short = ctx.th.num("short_link_warning_mm")
    for i, j, what in link_pairs(hp.topology):
        if "axis" in what:
            continue                                # pivot and spin axes: two points of a direction, not a link
        if i in P and j in P:
            L = float(np.linalg.norm(P[j] - P[i]))
            if 1.0 <= L < short:
                out.append(Finding("input.plausibility", "warning", f"very short {what} ({i}-{j})", L, "mm",
                                   f">= {short:g} mm", _where(ctx, "input"),
                                   "A link only a few mm long is either two points typed the same by mistake or a part "
                                   "whose direction (and so its constraint) is poorly defined (s06 zero-length rule).",
                                   ["check the two points", "if real, check that it is meant to be a link"],
                                   CHECKS["input.plausibility"].reference))
    keys = list(P)
    for a in range(len(keys)):
        for b in range(a + 1, len(keys)):
            if np.linalg.norm(P[keys[a]] - P[keys[b]]) < 1e-6 and not (hp.topology.suspension == "multilink"):
                out.append(Finding("input.plausibility", "warning", f"points {keys[a]} and {keys[b]} coincide", 0.0, "mm",
                                   "distinct points", _where(ctx, "input"), "Two different pickups at the same position "
                                   "is usually a copy-paste error.", ["check both points"],
                                   CHECKS["input.plausibility"].reference))
    return out


# ================================================================================================ vehicle

def _vm(ctx: VehicleContext):  # noqa: ANN202
    vm = ctx.vm()
    if vm is None:
        raise NotApplicable(f"the vehicle does not build: {ctx._cache.get('vm_error', '')}")
    return vm


@check("vehicle.symmetry", "vehicle", "left/right asymmetry of the hardpoints", "s01 mirror rule")
def chk_symmetry(ctx: VehicleContext) -> list[Finding]:
    out = []
    for hf in (ctx.front, ctx.rear):
        cs = list(hf.corners.values())
        L = [c for c in cs if c.side == "left"]
        R = [c for c in cs if c.side == "right"]
        if not L or not R or (R[0].corner_id != L[0].corner_id and R[0].points is L[0].points):
            continue
        l, r = L[0], R[0]
        if l.points is r.points:
            continue
        diffs = [(k, float(np.linalg.norm(l.points[k] - r.points[k]))) for k in l.points if k in r.points]
        if not diffs:
            continue
        k, d = max(diffs, key=lambda x: x[1])
        warn, crit = ctx.th.num("asymmetry_warning_mm"), ctx.th.num("asymmetry_critical_mm")
        if d > warn:
            out.append(Finding("vehicle.symmetry", "critical" if d > crit else "warning",
                               f"{hf.axle or hf.name}: left and right differ by {d:.2f} mm at {k}", d, "mm",
                               f"<= {warn:g} mm (critical > {crit:g})", {"corner": f"{l.corner_id}/{r.corner_id}",
                                                                          "pose": "input"},
                               "An asymmetric car pulls, has different roll centres and bump steer left and right, and "
                               "balance changes between left and right turns. Often a measurement or typing error.",
                               ["check the point on both sides (CAD or measurement)",
                                "if intended (offset driver, asymmetric Panhard), state it"],
                               CHECKS["vehicle.symmetry"].reference, {"all": sorted(diffs, key=lambda x: -x[1])[:5]}))
    return out


def _roll_stiffness(ctx: VehicleContext):  # noqa: ANN202
    def run():
        from suspkin.vehicle.static import roll_stiffness
        vm = _vm(ctx)
        keys = ("mass_kg", "cg_height_mm", "front_weight_fraction", "unsprung_mass_front_kg", "unsprung_mass_rear_kg",
                "unsprung_cg_front_mm", "unsprung_cg_rear_mm", "mu")
        cases = {k: ctx.vehicle[k] for k in keys if k in ctx.vehicle and ctx.vehicle[k] is not None}
        if "mass_kg" not in cases and "total_mass_kg" in ctx.vehicle:
            cases["mass_kg"] = ctx.vehicle["total_mass_kg"]
        kt = ctx.vnum("tyre_vertical_stiffness_N_per_mm")
        # the project's spring rates (Car data) over the files' spring_rate_N_per_mm, per axle
        springs = {ax: float(ctx.vehicle[f"spring_rate_{ax}"]) for ax in ("front", "rear")
                   if isinstance(ctx.vehicle.get(f"spring_rate_{ax}"), (int, float))}
        try:
            return roll_stiffness(vm, cases, spring_rates=springs or None, tyre_rate=kt if math.isfinite(kt) else None)
        except Exception as exc:  # noqa: BLE001 - missing vehicle data is a not-applicable, never a crash
            ctx._cache["rs_error"] = f"{exc}"
            return None
    rs = ctx.cached("rs", run)
    if rs is None:
        raise NotApplicable(f"roll stiffness needs spring rates and vehicle data: {ctx._cache.get('rs_error', '')}")
    return rs


@check("vehicle.roll_stiffness_split", "vehicle", "front share of the roll stiffness", "s05 roll stiffness")
def chk_roll_split(ctx: VehicleContext) -> list[Finding]:
    rs = _roll_stiffness(ctx)
    v = rs.front_share_total_pct if math.isfinite(rs.front_share_total_pct) else rs.front_share_pct
    return _range(ctx, "vehicle.roll_stiffness_split", float(v), "roll_stiffness_front_pct", "%",
                  "roll-stiffness split outside the preset range",
                  "The front share of roll stiffness is the main steady-state balance tuner: more front share moves "
                  "lateral load transfer to the front tyres and adds understeer.",
                  ["change the anti-roll bars (suspkin arb) or the spring rates front/rear",
                   "check the motion ratios: the wheel rate goes with MR²"], {"corner": "vehicle", "pose": "design"})


@check("vehicle.roll_gradient", "vehicle", "roll gradient, with and without the tyres", "s05 roll gradient (D42)")
def chk_roll_gradient(ctx: VehicleContext) -> list[Finding]:
    rs = _roll_stiffness(ctx)
    where = {"corner": "vehicle", "pose": "suspension (rigid tyres)"}
    margin = float(rs.stiffness_margin)
    # s05 "Singularity": K_φ <= W_s h₂ has no roll gradient at all (audit physics #2: it used to pass as NaN)
    passed = [w for w in rs.warnings if not w.startswith("stiffness margin")]
    out = [Finding("vehicle.roll_gradient", "info", "roll stiffness model note", None, "", "",
                   {"corner": "vehicle", "pose": "design"}, w, [], CHECKS["vehicle.roll_gradient"].reference)
           for w in passed]
    data = {"stiffness_margin": margin, "k_phi_Nmm_per_rad": float(rs.k_phi_front_Nmm_per_rad +
                                                                     rs.k_phi_rear_Nmm_per_rad),
            "Ws_h2_Nmm": float(rs.k_phi_front_Nmm_per_rad + rs.k_phi_rear_Nmm_per_rad) / margin
            if math.isfinite(margin) and margin != 0 else math.nan}
    if not margin > 1.0 + 1e-9:
        return out + [Finding(
            "vehicle.roll_gradient", "critical",
            "the body has no roll restoring moment: springs or bars far too soft, or a unit mistake",
            margin, "-", "stiffness margin K_phi/(W_s h2) > 1 (warning below 2)", where,
            "The roll stiffness of the springs and bars (K_phi) is not larger than the overturning moment of the "
            "sprung weight about the roll axis per radian (W_s h2): the s05 roll gradient W_s h2/(K_phi - W_s h2) has "
            "no positive value, so the body would fall over in roll at the smallest lateral acceleration. On a real "
            "car this is almost always a spring rate in the wrong unit (N/mm against lbf/in or N/m), a missing anti-"
            "roll bar or a CG or roll-centre height typed wrong." + ("" if math.isfinite(margin) else
                                                                    " The margin is not a finite number: "
                                                                    "a spring rate, mass or height is missing or NaN."),
            ["check the spring rates and their unit (vehicle.spring_rate_N_per_mm)",
             "check the anti-roll bar stiffness and the CG and roll-centre heights",
             "stiffen the springs or bars"], CHECKS["vehicle.roll_gradient"].reference, data)]
    if margin < 2.0:
        out.append(Finding("vehicle.roll_gradient", "warning", "roll stiffness margin below 2: the roll gradient is "
                           "very sensitive to the roll stiffness", margin, "-", "stiffness margin K_phi/(W_s h2) >= 2",
                           where, "Below a margin of 2 a small change of the roll stiffness moves the roll gradient "
                           "a lot (s05 'Singularity'): the roll response is close to unstable.",
                           ["stiffen the springs or bars", "lower the CG or raise the roll axis"],
                           CHECKS["vehicle.roll_gradient"].reference, data))
    g = float(rs.roll_gradient_suspension_deg_per_g if math.isfinite(rs.roll_gradient_suspension_deg_per_g) else
              rs.roll_gradient_deg_per_g)
    out += _range(ctx, "vehicle.roll_gradient", g,
                  "roll_gradient_suspension_deg_per_g", "deg/g", "suspension roll gradient outside the preset range",
                  "Body roll per g relative to the axles (rigid tyres): it sets how far the camber and roll-steer curves "
                  "are used, the driver's feel and the transient load transfer.",
                  ["change spring rates or anti-roll bars", "raise the roll centres (less roll moment arm)"],
                  where, critical_key="roll_gradient_suspension_critical_deg_per_g")
    if math.isfinite(rs.roll_gradient_body_ground_deg_per_g):
        out += _range(ctx, "vehicle.roll_gradient", float(rs.roll_gradient_body_ground_deg_per_g), "roll_gradient_deg_per_g",
                      "deg/g", "roll gradient with tyres outside the preset range",
                      "Body roll relative to the ground per g, with the tyres' vertical compliance in series: what a "
                      "logger or the driver sees. Soft tyres can double the suspension figure.",
                      ["stiffer roll springs/bars; check the tyre vertical stiffness value"],
                      {"corner": "vehicle", "pose": "body to ground (with tyres)"},
                      critical_key="roll_gradient_critical_deg_per_g")
    return out


__all__ = ["CHECKS", "Check", "NotApplicable"]
