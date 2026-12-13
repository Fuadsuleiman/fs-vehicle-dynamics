"""RACE Software double-wishbone demo (third-party published values, used for comparison only) -> suspkin.

The fixture ``validation/race/race_demo_published_values.yaml`` holds the report's numbers with the citation. The
report does not state its axis convention or the meaning of each p-number (its Fig. 1 could not be read), so both
are inferred from the geometry and checked for consistency:

Frame. X runs rearward, Z up, Y negative on this corner. The kingpin LBJ -> UBJ (p6 -> p7) leans +30 mm in X over
330 mm in Z and the report's caster is +5.1 deg (top rearward), so +X is rearward; with Z up and a right-handed
frame (Adams/Car style: x rearward, y right, z up) the corner at Y < 0 is the **left** front wheel. Wheel centre
Z = 1100 with a 300 mm loaded radius and "ride height 0" puts the ground at Z = 800. To ISO 8855 (s01):
x = -(X - 1350) (front axle line), y = -Y, z = Z - 800.

Roles (p-number -> suspkin point), from position:
p1/p2 upper wishbone chassis front/rear (UF/UR, Z ~ 1300 at |Y| = 400); p3/p4 lower wishbone chassis front/rear
(LF/LR); p6 lower ball joint (LBJ); p7 upper ball joint (UBJ); p12 tie-rod outer (TRO, ahead of the axle: front
steer); p14 tie-rod inner on the rack (TRI); p9 wheel centre (WC, |Y| = 750 = half the 1500 mm track); p20 second
spin-axis point (SP); p55/p56 damper top (chassis) / bottom on the lower wishbone (DC/RD; p56 lies in the lower
wishbone plane Z = 1000); p58/p59 spring top / lower seat (p59 lies on the p55-p56 line, so the spring is coaxial
with the damper and moves with its lower body); p61 ARB bar end on the bar axis (lateral), p63 ARB lever end,
p65 drop-link lower end on the lower wishbone (Z = 1000). Checks that support the inference: the ARB rate at the
drop link from 10000 N mm/deg and the 170 mm lever reproduces the report's 19.8 / 39.7 N/mm exactly, and the
report's wheel rate in roll equals its on-centre wheel rate plus 2 x (ARB at drop link) x ARB ratio^2.
"""
from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

FIXTURE = Path(__file__).resolve().parent / "race" / "race_demo_published_values.yaml"
X_AXLE, Z_GROUND = 1350.0, 800.0

ROLES = {"UF": "p1", "UR": "p2", "LF": "p3", "LR": "p4", "LBJ": "p6", "UBJ": "p7", "TRO": "p12", "TRI": "p14",
         "WC": "p9", "SP": "p20", "DC": "p55", "RD": "p56"}
ARB_ROLES = {"rocker_end": "p65", "lever_end": "p63", "junction": "p61"}


def published() -> dict[str, Any]:
    """The fixture (third-party published values, used for comparison only)."""
    return yaml.safe_load(FIXTURE.read_text())


def to_iso(p: Any) -> list[float]:
    """RACE (X rearward, Y right, Z up, mm) -> ISO 8855 mm with origin on the ground under the front axle line."""
    X, Y, Z = (float(v) for v in p)
    return [X_AXLE - X, -Y, Z - Z_GROUND]


def hardpoints_doc(pub: dict[str, Any] | None = None) -> dict[str, Any]:
    """suspkin.hardpoints/1 document of the RACE corner (front left, rack along y, direct-acting damper)."""
    pub = pub or published()
    hp = pub["hardpoints_mm"]
    pts = {k: to_iso(hp[v]) for k, v in ROLES.items()}
    par = pub["parameters"]
    R = float(par["tyre_loaded_radius_mm"])
    pts["CP"] = [pts["WC"][0], pts["WC"][1], pts["WC"][2] - R]
    return {"schema": "suspkin.hardpoints/1", "name": "RACE Software double-wishbone demo (front left)",
            "source": pub["source"] + " (third-party published values, used for comparison only)", "axle": "front",
            "conventions": {"frame": "ISO8855", "units": "mm", "origin": "ground under the front axle line"},
            "corners": [{"id": "FL", "side": "left",
                         "topology": {"suspension": "double_wishbone", "steering": {"type": "rack", "axis": [0, 1, 0]},
                                      "rod": "none", "damper": {"attach": "lower_wishbone"}},
                         "points": pts, "wheel": {"loaded_radius": R}}],
            "vehicle": {"wheelbase_mm": {"value": float(par["wheelbase_mm"]), "unit": "mm", "source": "RACE Table 3"},
                        "cg_height_mm": {"value": 500.0, "unit": "mm", "source": "assumed (not used)"}}}


def arb_doc(pub: dict[str, Any] | None = None) -> dict[str, Any]:
    """suspkin.arb/1 of the RACE bar: lever p61 -> p63, drop link p63 -> p65 on the lower wishbone, bar axis lateral
    (the bearing is p61 moved to the centreline), 10000 N mm/deg end to end."""
    pub = pub or published()
    hp = pub["hardpoints_mm"]
    pts = {k: to_iso(hp[v]) for k, v in ARB_ROLES.items()}
    j = pts["junction"]
    pts["bearing"] = [j[0], 0.0, j[2]]
    return {"schema": "suspkin.arb/1", "name": "RACE demo bar", "type": "u_bar", "attach": "lower_wishbone",
            "points": pts,
            "stiffness": {"at_bar_Nm_per_deg": float(pub["parameters"]["arb_rate_Nmm_per_deg"]) / 1000.0},
            "assumptions": ["roles of p61/p63/p65 and the lateral bar axis inferred from the geometry"]}


def _row(table: Any, bump: float) -> dict[str, float]:
    t = table.select(rack_mm=0.0) if "rack_mm" in table.columns else table
    i = int(np.argmin(np.abs(t["bump_mm"] - bump)))
    return t.row(i)


def kpis() -> dict[str, float]:
    """suspkin's values for the RACE kinematic KPIs, keyed like the fixture. Spring and wheel rates use the report's
    own spring rate and installed load; nothing is fitted."""
    from suspkin import sweep
    from suspkin.arb.kinematics import arb_summary, corner_arb_outputs
    from suspkin.arb.model import arb_from_dict
    from suspkin.model import build_corner, load_hardpoints_dict
    from suspkin.outputs.motion import motion_outputs
    from suspkin.outputs.pose import solve_pose
    from suspkin.outputs.steering import steer_state

    pub = published()
    par = pub["parameters"]
    hf = load_hardpoints_dict(copy.deepcopy(hardpoints_doc(pub)))
    c = next(iter(hf.corners.values()))
    m = build_corner(c)
    tab = sweep(c, bump=(-25.0, 25.0, 25.0), steer=None, anti=False)
    r0, rb, rr = _row(tab, 0.0), _row(tab, 25.0), _row(tab, -25.0)
    out: dict[str, float] = {}
    out["static_camber"], out["static_toe"] = r0["camber_deg"], r0["toe_deg"]
    out["track_width_at_contact_patch"] = 2.0 * r0["cp_y_mm"]
    out["bump_camber"] = r0["bump_camber_deg_per_m"]
    out["bump_steer_on_centre"] = r0["bump_steer_deg_per_m"]
    out["bump_steer_25mm_bump"], out["bump_steer_25mm_rebound"] = rb["bump_steer_deg_per_m"], rr["bump_steer_deg_per_m"]
    out["roll_camber"], out["roll_steer_on_centre"] = out["bump_camber"], out["bump_steer_on_centre"]
    out["roll_steer_25mm_bump"], out["roll_steer_25mm_rebound"] = out["bump_steer_25mm_bump"], out["bump_steer_25mm_rebound"]
    out["bump_castor_knuckle_rotation"] = r0["bump_caster_deg_per_m"]
    out["kingpin_inclination"], out["castor_angle"] = r0["kpi_deg"], r0["caster_deg"]
    out["castor_trail"], out["scrub_radius"] = r0["trail_mm"], r0["scrub_radius_mm"]
    out["wheel_centre_longitudinal_offset"] = r0["hub_offset_x_mm"]
    out["wheel_centre_lateral_offset"] = r0["spindle_offset_mm"]
    out["kinematic_wheel_centre_recession"] = 1000.0 * r0["recession_rate"]
    out["contact_patch_lateral_migration"] = 1000.0 * r0["swing_arm_slope"]
    out["damper_ratio"] = out["spring_ratio"] = r0["motion_ratio"]
    # spring: p58 -> p59, p59 coaxial with the damper, so the spring length change is the damper's
    hp = pub["hardpoints_mm"]
    out["spring_installed_length"] = float(np.linalg.norm(np.subtract(hp["p58"], hp["p59"])))
    # wheel rate from the report's spring: k MR^2 + F dMR/dz (F = the report's installed load, compression +)
    k, F = float(par["spring_rate_N_per_mm"]), float(pub["kpis"]["spring_installed_load"][0])
    for key, z in (("wheel_rate_on_centre", 0.0), ("wheel_rate_25mm_bump", 25.0), ("wheel_rate_25mm_rebound", -25.0)):
        p = solve_pose(m, wheel_centre_z=z)
        mo = motion_outputs(m, p.q, p.bump(), p.qdd)
        out[key] = k * mo.motion_ratio ** 2 + F * mo.dmr_dz_per_mm
    # steering
    p0 = solve_pose(m, wheel_centre_z=0.0, rack_travel=0.0)
    out["steering_ratio_on_centre"] = abs(p0.wheel("rack_travel").rates["toe_per_mm"])
    rack = float(par["steering_rack_travel_mm"])
    st = steer_state(m, rack, wheelbase=float(par["wheelbase_mm"]))
    out["lock_angle_left_wheel_rack_plus"] = st.delta_left_deg
    out["lock_angle_left_wheel_rack_minus"] = steer_state(m, -rack).delta_left_deg
    out["percent_ackermann_full_rack"] = st.ackermann_pct
    out["ackermann_steer_axis_track_mm"] = st.steer_axis_track_mm
    # ARB
    spec = arb_from_dict(arb_doc(pub))
    track = out["track_width_at_contact_patch"]
    s = arb_summary(spec, m, track)
    ca = corner_arb_outputs(spec, m, solve_pose(m, wheel_centre_z=0.0))
    out["arb_ratio"] = abs(ca["arb_droplink_rate"])
    k_bar = s.k_bar_Nmm_per_rad
    out["arb_rate_at_droplink_single"] = k_bar / s.lever_arm_mm ** 2
    out["arb_rate_at_droplink_opposite"] = 2.0 * out["arb_rate_at_droplink_single"]
    out["wheel_rate_in_roll"] = out["wheel_rate_on_centre"] + s.wheel_rate_roll_N_per_mm
    # instant steer axis (s02): screw axis of the rack twist with the wheel-centre height held
    from suspkin.outputs.axle import heave_roll_centre
    from suspkin.outputs.steering import ackermann_percent, instant_steer_axis
    ax, cas, kpi = instant_steer_axis(p0)
    d = ax.direction if ax.direction[2] >= 0 else -ax.direction
    g = ax.point - ax.point[2] / d[2] * d
    cp = np.asarray([r0["cp_x_mm"], r0["cp_y_mm"], r0["cp_z_mm"]])
    out["castor_angle_instant_axis"], out["kingpin_inclination_instant_axis"] = cas, kpi
    out["castor_trail_instant_axis"], out["scrub_radius_instant_axis"] = float(g[0] - cp[0]), float(cp[1] - g[1])
    out["percent_ackermann_contact_track"] = ackermann_percent(math.radians(st.delta_left_deg),
                                                               math.radians(st.delta_right_deg), track,
                                                               float(par["wheelbase_mm"]))
    # RACE sign: + = steering to the right; its "right rack" is RACE +Y = ISO -y = suspkin rack -80
    out["lock_angle_full_right_rack"] = -out["lock_angle_left_wheel_rack_minus"]
    out["lock_angle_full_left_rack"] = -out["lock_angle_left_wheel_rack_plus"]
    out["bump_camber_fit_pm50"] = _fit(tab_wide := sweep(c, bump=(-50.0, 50.0, 1.0), steer=None, anti=False),
                                       "camber_deg")
    out["bump_steer_fit_pm50"] = _fit(tab_wide, "toe_deg")
    # side view: tan of the contact-point path angle (braking, outboard brakes) and of the wheel-centre path
    out["anti_dive_braking"] = r0["pitch_arm_slope"]
    out["anti_dive_braking_angle"] = math.degrees(math.atan(r0["pitch_arm_slope"]))
    out["anti_lift_traction"] = -r0["recession_rate"]
    out["anti_lift_traction_angle"] = -math.degrees(math.atan(r0["recession_rate"]))
    rc = heave_roll_centre(m).krc
    out["roll_centre_height"] = float(rc.z)
    out["roll_centre_height_wheel_load_variation"] = r0["swing_arm_slope"]
    return out


def _fit(table: Any, col: str) -> float:
    """Least-squares slope (per m) of a column over the whole bump range of a sweep."""
    return 1000.0 * float(np.polyfit(table["bump_mm"], table[col], 1)[0])


#: KPI -> (suspkin key, category, note). Categories: "direct" (same definition as far as the report states),
#: "aligned" (a definition difference identified and applied: the suspkin key uses RACE's definition),
#: "not_compared" (needs data the report does not give). Verdicts are computed in ``compare``.
COMPARE: dict[str, tuple[str | None, str, str]] = {
    "static_camber": ("static_camber", "direct", "design pose; rigid kinematics gives exactly 0"),
    "static_toe": ("static_toe", "direct", "design pose; rigid kinematics gives exactly 0"),
    "track_width_at_contact_patch": ("track_width_at_contact_patch", "direct", "2 x contact-point y"),
    "damper_ratio": ("damper_ratio", "direct", "damper length rate per wheel-centre travel (s05 MR)"),
    "spring_ratio": ("spring_ratio", "direct", "spring coaxial with the damper (p59 on p55-p56)"),
    "spring_installed_length": ("spring_installed_length", "direct", "|p58 - p59| at the design hardpoints"),
    "arb_ratio": ("arb_ratio", "direct", "drop-link end rate along the link per wheel travel"),
    "arb_rate_at_droplink_single": ("arb_rate_at_droplink_single", "direct", "K_bar / lever^2"),
    "arb_rate_at_droplink_opposite": ("arb_rate_at_droplink_opposite", "direct", "2 K_bar / lever^2"),
    "kingpin_inclination": ("kingpin_inclination_instant_axis", "aligned",
                            "instant steer axis (wheel centre held); LBJ-UBJ line gives 8.62 deg"),
    "castor_angle": ("castor_angle_instant_axis", "aligned",
                     "instant steer axis (wheel centre held); LBJ-UBJ line gives 5.19 deg"),
    "castor_trail": ("castor_trail_instant_axis", "aligned",
                     "instant steer axis ground point; LBJ-UBJ line gives 18.18 mm"),
    "scrub_radius": ("scrub_radius_instant_axis", "aligned",
                     "instant steer axis ground point; LBJ-UBJ line gives 19.70 mm"),
    "wheel_centre_longitudinal_offset": ("wheel_centre_longitudinal_offset", "direct", "s02 hub offset x"),
    "wheel_centre_lateral_offset": ("wheel_centre_lateral_offset", "direct", "s02 spindle offset"),
    "steering_ratio_on_centre": ("steering_ratio_on_centre", "direct", "|d toe / d rack| at centre"),
    "lock_angle_full_right_rack": ("lock_angle_full_right_rack", "aligned",
                                   "RACE + = steering right and RACE +Y = ISO -y: left wheel at suspkin rack -80"),
    "lock_angle_full_left_rack": ("lock_angle_full_left_rack", "aligned", "as above, suspkin rack +80"),
    "percent_ackermann_full_rack": ("percent_ackermann_contact_track", "aligned",
                                    "s04 formula with T = contact-patch track 1500 mm; with suspkin's default "
                                    "T = steer-axis ground-point track (1461 mm) it is 20.65 %"),
    "bump_camber": ("bump_camber_fit_pm50", "aligned", "least-squares slope over +-50 mm (the report's sweep "
                                                       "range); the derivative at design is -20.17 deg/m"),
    "roll_camber": ("bump_camber_fit_pm50", "aligned", "body-referenced roll camber per m of opposite wheel travel "
                                                       "= bump camber for an independent corner"),
    "bump_steer_on_centre": ("bump_steer_on_centre", "direct", "d toe / dz at design, toe-in + in bump"),
    "bump_steer_25mm_bump": ("bump_steer_25mm_bump", "direct", "d toe / dz at +25 mm"),
    "bump_steer_25mm_rebound": ("bump_steer_25mm_rebound", "direct", "d toe / dz at -25 mm"),
    "roll_steer_on_centre": ("roll_steer_on_centre", "direct", "= bump steer for an independent corner"),
    "roll_steer_25mm_bump": ("roll_steer_25mm_bump", "direct", "= bump steer at +25 mm"),
    "roll_steer_25mm_rebound": ("roll_steer_25mm_rebound", "direct", "= bump steer at -25 mm"),
    "bump_castor_knuckle_rotation": ("bump_castor_knuckle_rotation", "direct", "d caster / dz"),
    "kinematic_wheel_centre_recession": ("kinematic_wheel_centre_recession", "direct", "rearward + per m bump"),
    "contact_patch_lateral_migration": ("contact_patch_lateral_migration", "direct", "d y_CP / dz, outward +"),
    "wheel_rate_on_centre": ("wheel_rate_on_centre", "direct", "k MR^2 + F dMR/dz with RACE's k and installed "
                                                              "load"),
    "wheel_rate_25mm_bump": ("wheel_rate_25mm_bump", "direct", "as above at +25 mm"),
    "wheel_rate_25mm_rebound": ("wheel_rate_25mm_rebound", "direct", "as above at -25 mm"),
    "wheel_rate_in_roll": ("wheel_rate_in_roll", "direct", "on-centre wheel rate + 2 K_bar R_A^2"),
    "anti_dive_braking": ("anti_dive_braking", "aligned", "tan of the side-view contact-point path angle "
                                                          "(outboard brakes); the report's N/N equals it"),
    "anti_dive_braking_angle": ("anti_dive_braking_angle", "aligned", "side-view contact-point path angle"),
    "anti_lift_traction": ("anti_lift_traction", "aligned", "minus tan of the wheel-centre path angle (drive "
                                                            "torque reacted at the wheel centre)"),
    "anti_lift_traction_angle": ("anti_lift_traction_angle", "aligned", "minus the wheel-centre path angle"),
    "roll_centre_height": ("roll_centre_height", "direct", "kinematic roll centre (s03) at design"),
    "roll_centre_height_wheel_load_variation": ("roll_centre_height_wheel_load_variation", "aligned",
                                                "dFz/dFy = front-view swing slope at the contact point = 2 h / T"),
    "spring_installed_load": (None, "not_compared", "needs the report's preload reference length (not given)"),
    "static_toelink_load": (None, "not_compared", "needs corner load and bush preloads (not given)"),
    "steering_rack_travel_centre_to_full_lock": (None, "not_compared", "an input (80 mm), not a result"),
}
for _k in ("brake_steer", "braking_castor_compliance", "contact_patch_longitudinal_compliance",
           "camber_compliance_in_phase_0mm_trail", "contact_patch_compliance_in_phase_0mm_trail",
           "lateral_compliance_steer_0mm_trail", "lateral_compliance_steer_30mm_trail",
           "contact_patch_stiffness_in_phase_0mm_trail", "traction_steer", "traction_castor_compliance",
           "wheel_centre_longitudinal_compliance", "aligning_torque_toe_compliance"):
    COMPARE[_k] = (None, "not_compared", "compliance KPI: needs the report's bush rates (not tabulated)")


#: values the report prints without decimals while its neighbours carry one ("-3", "27"): a dropped ".0" is
#: assumed, so the rounding interval is +-0.05, not +-0.5 (the stricter reading)
DROPPED_DECIMAL = {"bump_steer_on_centre", "wheel_rate_25mm_rebound"}


def printed_half_unit(value: float, name: str = "") -> float:
    """Half a unit in the last printed digit of a fixture value (the rounding interval of the report)."""
    if name in DROPPED_DECIMAL:
        return 0.05
    s = repr(float(value)) if not float(value).is_integer() else str(int(value))
    return 0.5 * 10.0 ** (-(len(s.split(".")[1]) if "." in s else 0))


def compare(values: dict[str, float] | None = None, rel_tol: float = 0.05) -> list[dict[str, Any]]:
    """One row per RACE KPI: RACE value, suspkin value, difference, the report's rounding interval, verdict.
    Verdicts: "agrees (printed precision)" if |diff| <= half a printed unit; for gradients and rates (a unit with
    "/") "agrees within 5 %" if |diff| <= 5 % of |RACE| (the tolerance the public-data notes set for gradients);
    otherwise "discrepancy"; "not compared" with the reason."""
    pub = published()["kpis"]
    vals = values if values is not None else kpis()
    rows = []
    for name, (val, unit) in pub.items():
        key, cat, note = COMPARE[name]
        if key is None:
            rows.append({"kpi": name, "unit": unit, "race": val, "suspkin": math.nan, "diff": math.nan,
                         "half_unit": printed_half_unit(val, name), "category": cat, "verdict": "not compared",
                         "note": note})
            continue
        v = float(vals[key])
        diff = v - float(val)
        hu = printed_half_unit(val, name)
        if abs(diff) <= hu + 1e-12:
            verdict = "agrees (printed precision)"
        elif "/" in str(unit) and abs(diff) <= rel_tol * abs(float(val)):
            verdict = "agrees within 5 %"
        else:
            verdict = "discrepancy"
        rows.append({"kpi": name, "unit": unit, "race": val, "suspkin": v, "diff": diff, "half_unit": hu,
                     "category": cat, "verdict": verdict, "note": note})
    return rows
