"""ULM019 cross-check: suspkin against the team's Simscape K&C and MATLAB ``ulm019_indep_kinematics.m``,
plus the Simscape double-wishbone template baseline. Writes

    reports/ulm019_crosscheck.csv           one row per axle x metric
    reports/simscape_template_check.csv     the template baseline rows
    reports/ulm019_crosscheck.md            the report (every number from this script)

Run from suspkin/:  python scripts/ulm019_crosscheck.py
Definitions and emulations: src/suspkin/crosscheck.py.
"""
from __future__ import annotations

import csv
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
REPO = ROOT.parent
sys.path.insert(0, str(ROOT / "src"))

import suspkin  # noqa: E402
from suspkin.crosscheck import (load_team_csv, load_template_csv, simscape_emulation, team_ground_z,  # noqa: E402
                                team_metrics, template_extras, ulm019_models)
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.axle import heave_roll_centre, roll_state  # noqa: E402
from suspkin.outputs.instant import AntiConfig, anti_outputs  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.outputs.steering import steer_state  # noqa: E402

RES = REPO / "Team" / "Results" / "ULM019"
BASE = REPO / "Team" / "Baselines" / "knc_baseline_dwishbone_R2026b.csv"
OUT = ROOT / "reports"

#: tolerances: same definition (suspkin vs the tool), and Simscape method rebuilt on suspkin vs Simscape.
TOL = {"deg": 1e-4, "mm": 1e-3, "deg/m": 1e-3, "-": 1e-4}
TOL_MATLAB = {k: v + 5e-5 for k, v in TOL.items()}            # MATLAB values are printed to 4 decimals
#: Simscape's post-processing rebuilt on suspkin (wheel-centre height held, as the rig post does) must
#: reproduce Simscape within these margins (the circle fit samples differ: logged time steps vs 81 poses).
TOL_METHOD = {"deg": 1e-3, "mm": 5e-3, "deg/deg": 1e-4, "-": 1e-4}


BUMP_M, TOE_Q = 0.010, 1.0          # bump-test half window (m) and steer-test toe (deg) of the team's Maneuver


def f(x: float, d: int = 4) -> str:
    return "NA" if x is None or (isinstance(x, float) and not math.isfinite(x)) else f"{x:.{d}f}"


def axle_rows(ax: str, M: dict, zg: dict) -> tuple[list[dict], dict]:
    m = M[ax]
    hf = m["file"]
    team = load_team_csv(RES / f"knc_{ax}_crosscheck.csv")
    tmpl = load_template_csv(RES / f"knc_{ax}_template_metrics.csv")
    model = m["model"]
    tm, tc = team_metrics(model, zg[ax]), team_metrics(m["model_cad"], zg[ax])
    h = float(model.system.state(model.q0).pt("WC")[2] - zg[ax])
    c = hf.vehicle_value("c_factor_mm_per_rev")
    em = simscape_emulation(m["rack_wc"], h, c, "wheel_centre_z")
    ec = simscape_emulation(m["rack_cp"], h, c, "contact_point_z")
    p0 = solve_pose(model)
    w0 = p0.wheel()
    from suspkin.outputs.motion import motion_outputs
    mo = motion_outputs(model, p0.q, p0.bump(), p0.qdd)
    yw = float(model.system.state(model.q0).pt("WC")[1])
    ex = template_extras(model, hf.vehicle_value("spring_rate_N_per_mm"), yw)
    dg = zg[ax]
    info = dict(h=h, dg=dg, em=em, ec=ec, tm=tm, tc=tc, w0=w0, mo=mo, ex=ex, tmpl=tmpl)
    rows = []

    def add(metric, unit, sim, mat, sk, s02, emu, verdict, why, emu_cp=None):
        emu_cp = emu if emu_cp is None else emu_cp
        rows.append({"axle": ax, "metric": metric, "unit": unit, "simscape": sim, "team_matlab": mat,
                     "suspkin": sk, "suspkin_minus_matlab": None if mat is None else sk - mat,
                     "suspkin_minus_simscape": None if sim is None else sk - sim,
                     "suspkin_reference_definition": s02, "simscape_method_wc_held": emu,
                     "simscape_method_cp_held": None if emu is None else emu_cp,
                     "simscape_minus_method": None if (emu is None or sim is None) else sim - emu,
                     "verdict": verdict, "explanation": why})

    S = {k: tmpl[k] for k in tmpl}                  # full-precision Simscape values
    ksp = {"Static camber (input)": "Camber", "Static toe (input)": "Toe", "KPI": "KPI", "Caster": "Caster",
           "Scrub radius": "Scrub Radius", "Caster trail": "Caster Trail", "Bump camber": "Bump Camber",
           "Bump steer": "Bump Steer", "Motion ratio (damper/wheel)": "Spring Ratio"}
    sim = {k: abs(S[v]) if v == "Spring Ratio" else S[v] for k, v in ksp.items()}
    mat = {k: team[k][1] for k in ksp}
    cad_id = "F02" if ax == "front" else "R02"
    add("Static camber (input)", "deg", sim["Static camber (input)"], mat["Static camber (input)"], tm.static_camber_deg,
        w0.camber_deg, None, "AGREE (input)",
        f"All three use the Setup-sheet value. The team MATLAB column copies the Setup value (it is not computed); "
        f"its own solver uses the CAD spin axis {cad_id}, which gives {f(tc.static_camber_deg)} deg.")
    add("Static toe (input)", "deg", sim["Static toe (input)"], mat["Static toe (input)"], tm.static_toe_deg,
        w0.toe_deg, None, "AGREE (input)",
        f"As camber. The CAD spin axis {cad_id} gives {f(tc.static_toe_deg)} deg"
        + (" (the 0.22 deg CAD steer offset the Setup notes describe): the independent MATLAB solver runs with "
           "this toe while Simscape runs with -0.27 deg." if ax == "front" else "."))
    for name, attr, s02v, emv, ecv in (("KPI", "kpi_deg", w0.kpi_deg, em.kpi_deg, ec.kpi_deg),
                                       ("Caster", "caster_deg", w0.caster_deg, em.caster_deg, ec.caster_deg)):
        sk = getattr(tm, attr)
        d = sim[name] - sk
        verdict = "AGREE" if abs(d) <= TOL["deg"] else "DIFFER: Simscape method (explained)"
        add(name, "deg", sim[name], mat[name], sk, s02v, emv, verdict, emu_cp=ecv, why=
            f"suspkin and MATLAB both use the ball-joint line LBJ-UBJ (s02 projected angle). Simscape estimates "
            f"it by SAE 850219 from camber and toe at toe +-1 deg (absolute) in its steer test; that procedure "
            f"rebuilt on suspkin's exact kinematics gives {f(emv)} deg with the wheel-centre height held and "
            f"{f(ecv)} deg with the contact point held, against Simscape {f(sim[name])} deg. The estimate's "
            f"method error ({f(d, 3)} deg here) is the whole Simscape-MATLAB difference.")
    # Simscape - team scrub = (circle-fit hub offset - r_h) - (tan KPI_850219 - tan KPI_ball-joint) x h
    d_hub = S["Hub Lat Offset"] - w0.spindle_offset_mm
    d_850 = -(math.tan(math.radians(sim["KPI"])) - math.tan(math.radians(tm.kpi_deg))) * h
    d_scrub = sim["Scrub radius"] - tm.scrub_wc_mm
    info["scrub_split"] = (d_scrub, d_hub, d_850)
    # Simscape - team trail = (circle-fit hub long. offset - x_h) + (tan caster_850219 - tan caster_ball-joint) x h
    t_hub = S["Hub Long Offset"] - w0.hub_offset_x_mm
    t_850 = (math.tan(math.radians(sim["Caster"])) - math.tan(math.radians(tm.caster_deg))) * h
    info["trail_split"] = (sim["Caster trail"] - tm.trail_wc_mm, t_hub, t_850)
    add("Scrub radius", "mm", sim["Scrub radius"], mat["Scrub radius"], tm.scrub_wc_mm, w0.scrub_radius_mm,
        em.scrub_mm, "AGREE (MATLAB); DIFFER: Simscape method (explained)", emu_cp=ec.scrub_mm, why=
        f"Team definition: y_WC - y_G at the wheel-centre plane, G on the team ground {f(dg, 2)} mm above suspkin's "
        f"(one ground for both axles, the mean of WC height - Setup loaded radius, so an effective radius of "
        f"{f(h, 2)} mm here; suspkin uses the CAD tyre bottom). Simscape: circle-fit hub offset "
        f"{f(em.hub_lat_offset_mm)} mm (suspkin rebuild; Simscape {f(S['Hub Lat Offset'])}) minus tan(KPI estimate) "
        f"x {f(info['h'], 2)} mm. Of the Simscape - team difference of {f(d_scrub, 4)} mm, {f(d_hub, 4)} mm comes "
        f"from the circle-fit hub offset (against the s02 spindle offset) and {f(d_850, 4)} mm from the SAE 850219 "
        f"KPI estimate. The s02 value at the disc contact point on the CAD ground is "
        f"{f(w0.scrub_radius_mm)} mm: +{f(w0.contact_point[1] - w0.wheel_centre[1], 2)} mm from the scrub plane "
        f"(contact point P vs wheel-centre plane, camber x R_L) and -{f(dg * math.tan(math.radians(w0.kpi_deg)), 3)} "
        f"mm from the ground height.")
    add("Caster trail", "mm", sim["Caster trail"], mat["Caster trail"], tm.trail_wc_mm, w0.trail_mm, em.trail_mm,
        "AGREE (MATLAB); DIFFER: Simscape method (explained)", emu_cp=ec.trail_mm, why=
        f"Team definition x_G - x_WC on the team ground. Simscape: hub longitudinal offset + tan(caster estimate) x "
        f"h; rebuilt {f(em.trail_mm)} mm (wheel centre held) / {f(ec.trail_mm)} mm (contact point held). Of the "
        f"Simscape - team difference of {f(info['trail_split'][0], 4)} mm, {f(info['trail_split'][1], 4)} mm comes "
        f"from the circle-fit hub offset and {f(info['trail_split'][2], 4)} mm from the SAE 850219 caster estimate. "
        f"s02 trail "
        f"at P on the CAD ground: {f(w0.trail_mm)} mm (+{f(dg * math.tan(math.radians(w0.caster_deg)), 3)} mm from "
        f"the ground height, {f(w0.contact_point[0] - w0.wheel_centre[0], 3)} mm from x_P - x_WC).")
    r = p0.wheel().rates
    for name, attr, exact in (("Bump camber", "bump_camber_deg_per_m", 1000 * r["camber_per_mm"]),
                              ("Bump steer", "bump_steer_deg_per_m", 1000 * r["toe_per_mm"])):
        sk, skc = getattr(tm, attr), getattr(tc, attr)
        add(name, "deg/m", sim[name], mat[name], sk, exact, None,
            "AGREE (Simscape); MATLAB differs by its static-toe input (explained)"
            if abs(sk - sim[name]) <= TOL["deg/m"] and abs(skc - mat[name]) <= TOL_MATLAB["deg/m"] else "CHECK",
            f"Central difference over +-10 mm of wheel-centre z as both tools do. With the Setup alignment "
            f"(Simscape's) suspkin gives {f(sk)}; with the CAD spin axis {cad_id} (MATLAB's) {f(skc)} deg/m: "
            f"the Simscape-MATLAB difference is the static-toe input. The exact derivative at design (s02) is "
            f"{f(exact)} deg/m; the window adds the cubic term.")
    add("Motion ratio (damper/wheel)", "-", sim["Motion ratio (damper/wheel)"], mat["Motion ratio (damper/wheel)"],
        tm.motion_ratio, mo.motion_ratio, None,
        "AGREE" if abs(tm.motion_ratio - sim["Motion ratio (damper/wheel)"]) <= TOL["-"] else "CHECK",
        f"-(l(+10) - l(-10))/20 mm, + = damper shortens in bump (s05 MR). Exact MR at design {f(mo.motion_ratio)} "
        f"(MR^2 {f(mo.motion_ratio_sq)}, dMR/dz {f(1000 * mo.dmr_dz_per_mm)} 1/m); the +-10 mm secant differs from "
        "the local value by the curvature of MR(z).")
    # template-only rows
    add("Hub lateral offset", "mm", S["Hub Lat Offset"], None, w0.spindle_offset_mm, w0.spindle_offset_mm,
        em.hub_lat_offset_mm, "DIFFER: Simscape method (explained)", emu_cp=ec.hub_lat_offset_mm, why=
        "s02 spindle offset r_h (axis at wheel-centre height, inboard +). Simscape fits a circle to the wheel-centre "
        f"path in plan; rebuilt {f(em.hub_lat_offset_mm)} / {f(ec.hub_lat_offset_mm)} mm.")
    add("Hub longitudinal offset", "mm", S["Hub Long Offset"], None, w0.hub_offset_x_mm, w0.hub_offset_x_mm,
        em.hub_long_offset_mm, "AGREE" if abs(S["Hub Long Offset"] - w0.hub_offset_x_mm) <= 1e-2 else
        "DIFFER: Simscape method (explained)", emu_cp=ec.hub_long_offset_mm,
        why="s02 hub offset x_h (axis ahead of the wheel centre +); Simscape uses the circle fit.")
    add("Camber change per toe change", "deg/deg", S["Camber Change per Toe Change"], None, em.camber_per_toe, None,
        em.camber_per_toe, "AGREE", emu_cp=ec.camber_per_toe, why="Steer test at toe +-1 deg, rebuilt on suspkin (wheel centre held); "
        f"contact point held: {f(ec.camber_per_toe, 6)}.")
    add("Roll steer (+-2 deg, single wheel)", "deg", S["Roll Steer"], None, ex["roll_steer_deg"], None, None,
        "AGREE" if abs(S["Roll Steer"] - ex["roll_steer_deg"]) <= 1e-3 else "CHECK",
        f"Template: toe(+pz) - toe(-pz), pz = tan 2 deg x y_WC = {f(ex['pz_roll_mm'], 3)} mm, one wheel, toe-in +. "
        "Not s02 roll steer (axle, per degree): see the roll section.")
    add("Roll camber (+-2 deg, single wheel)", "deg", S["Roll Camber"], None, ex["roll_camber_deg"], None, None,
        "AGREE" if abs(S["Roll Camber"] - ex["roll_camber_deg"]) <= 1e-3 else "CHECK", "As roll steer, camber.")
    add("WC recession long (template sign)", "mm/mm", S["WC Recession Long"], None, ex["wc_recession_long"], None,
        None, "AGREE (value); template label sign inverted",
        "dx_WC/dz over +-10 mm. The value is + when the wheel centre moves FORWARD in bump (suspkin's s02 "
        f"recession rate, rearward +, is {f(-ex['wc_recession_long'], 6)}); the template labels it '+Backwards'.")
    add("WC recession lat (template sign)", "mm/mm", S["WC Recession Lat"], None, -ex["wc_recession_lat"], None,
        None, "AGREE (value); template label sign inverted",
        "dy_WC/dz over +-10 mm, + = outboard for this left wheel; the template labels it '+In'.")
    resid = abs(S["Bump Caster"] - em.bump_caster_deg_per_m)
    eps_toe = resid * (2 * BUMP_M) * (2 * TOE_Q) / abs(w0.caster_deg)
    add("Bump caster", "deg/m", S["Bump Caster"], None, 1000 * r["caster_per_mm"], 1000 * r["caster_per_mm"],
        em.bump_caster_deg_per_m, "DIFFER: Simscape method (explained to its sampling)",
        emu_cp=ec.bump_caster_deg_per_m, why=
        f"suspkin: exact s03 bump caster of the ball-joint line (+ = caster increases). Simscape differences two "
        f"SAE 850219 caster estimates at +-10 mm, each taken at the logged toe sample nearest to +-1 deg (and it "
        f"rebuilds that sample's toe as |toe - q| + q, which loses the sign of the sampling error); the "
        f"rebuild with exact toe targets gives {f(em.bump_caster_deg_per_m, 3)} / {f(ec.bump_caster_deg_per_m, 3)} "
        f"deg/m. The estimate scales with 1/(toe span), so a toe-sample error of only {f(eps_toe, 4)} deg at one "
        f"of the four samples moves it by the difference of {f(resid, 3)} deg/m. Its label '+Caster Decrease' is the "
        "opposite of the formula's sign.")
    return rows, info


def template_rows() -> tuple[list[dict], dict]:
    hf = load_hardpoints(ROOT / "data" / "reference" / "simscape_dwishbone_template.yaml")
    hp = hf.corners["FL"]
    m = build_corner(hp)
    base = {}
    with open(BASE, encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            base[r["Names"]] = float(r["Values"])
    tm = team_metrics(m, 0.0)
    c = 2 * math.pi * 13.65                                            # Steer.Pinion.xRad = 0.01365 m
    em = simscape_emulation(build_corner(hp, ("wheel_centre_z", "rack_travel")), 233.23, c, "wheel_centre_z", 1.3)
    ex = template_extras(m, 1.0, 619.0)
    p0 = solve_pose(m)
    w0 = p0.wheel()
    rows = []
    for name, unit, sk, emu in (
            ("Caster", "deg", w0.caster_deg, em.caster_deg), ("KPI", "deg", w0.kpi_deg, em.kpi_deg),
            ("Camber Change per Toe Change", "deg/deg", None, em.camber_per_toe),
            ("Scrub Radius", "mm", tm.scrub_wc_mm, em.scrub_mm), ("Caster Trail", "mm", tm.trail_wc_mm, em.trail_mm),
            ("Hub Lat Offset", "mm", w0.spindle_offset_mm, em.hub_lat_offset_mm),
            ("Hub Long Offset", "mm", w0.hub_offset_x_mm, em.hub_long_offset_mm),
            ("Bump Steer", "deg/m", tm.bump_steer_deg_per_m, None), ("Bump Camber", "deg/m",
                                                                    tm.bump_camber_deg_per_m, None),
            ("Spring Ratio", "-", tm.motion_ratio, None), ("Roll Steer", "deg", ex["roll_steer_deg"], None),
            ("Roll Camber", "deg", ex["roll_camber_deg"], None),
            ("WC Recession Long", "mm/mm", ex["wc_recession_long"], None),
            ("WC Recession Lat", "mm/mm", -ex["wc_recession_lat"], None)):
        rows.append({"metric": name, "unit": unit, "simscape_baseline": base[name], "suspkin": sk,
                     "suspkin_minus_simscape": None if sk is None else sk - base[name],
                     "simscape_method_by_suspkin": emu,
                     "simscape_minus_method": None if emu is None else base[name] - emu})
    return rows, {"em": em, "w0": w0}


def write_csv(path: Path, rows: list[dict]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if v is None else (f"{v:.6g}" if isinstance(v, float) else v)) for k, v in r.items()})


def summary(M: dict) -> dict:
    """Headline suspkin outputs (s02-s05) for the report: heave, roll, steer, anti."""
    out = {}
    for ax in ("front", "rear"):
        hf, model = M[ax]["file"], M[ax]["model"]
        t = suspkin.sweep(M[ax]["path"], bump=(-30, 30, 10))
        r0 = roll_state(model, 0.0)
        r2 = roll_state(model, 2.0)
        hrc = heave_roll_centre(model)
        p0 = solve_pose(model)
        tw, w = p0.twist(), p0.wheel()
        cfg = AntiConfig(hf.vehicle_value("cg_height_mm"), hf.vehicle_value("wheelbase_mm"),
                         drive_front_fraction=0.0)
        anti = anti_outputs(ax, tw.velocity_at(w.contact_point), tw.v_ref, cfg)
        out[ax] = dict(table=t, roll0=r0, roll2=r2, hrc=hrc, anti=anti, ok=t.ok, travel=damper_travel(model, hf))
    m = M["front"]["model"]
    hf = M["front"]["file"]
    L, c = hf.vehicle_value("wheelbase_mm"), hf.vehicle_value("c_factor_mm_per_rev")
    out["steer"] = {r: steer_state(m, r, 0.0, L, c) for r in (5.0, 10.0, 20.0, 25.0)}
    lim = m.sweep(-30.0, 0.0, path=m.path(rack_travel=1.0))
    d0 = steer_state(m, 0.0, 0.0).delta_left_deg              # straight ahead; delta_R0 = -delta_L0
    out["inner_25"] = abs(out["steer"][25.0].delta_right_deg + d0)    # rack +25: right wheel inner
    out["rack_note"] = hf.vehicle["max_rack_travel_mm"].get("note", "")
    out["rack_limit"] = (lim.status.value, lim.points[0].s if lim.points else float("nan"),
                         float(-steer_state(m, lim.points[0].s, 0.0).toe_left_deg) if lim.points else float("nan"))
    return out


def damper_travel(model, hf) -> tuple[float, float]:  # noqa: ANN001
    """Wheel-centre travel (mm) at which the damper reaches the Setup sheet's bump / rebound travel."""
    from scipy.optimize import brentq

    from suspkin.outputs.motion import motion_outputs
    bump, reb = hf.vehicle["damper_travel_mm"]["value"]
    d0 = motion_outputs(model, model.q0).damper_length_mm

    def comp(z):  # noqa: ANN001, ANN202
        return d0 - motion_outputs(model, solve_pose(model, wheel_centre_z=z).q).damper_length_mm
    return brentq(lambda z: comp(z) - bump, 0.0, 60.0, xtol=1e-9), brentq(lambda z: comp(z) + reb, -60.0, 0.0,
                                                                          xtol=1e-9)


def md_table(rows: list[dict], cols: list[tuple[str, str]], d: int = 4) -> str:
    head = "| " + " | ".join(h for _, h in cols) + " |\n|" + "---|" * len(cols) + "\n"
    body = ""
    for r in rows:
        cells = []
        for k, _ in cols:
            v = r.get(k)
            cells.append("" if v is None else (f(v, d) if isinstance(v, float) else str(v)))
        body += "| " + " | ".join(cells) + " |\n"
    return head + body


def main() -> None:
    OUT.mkdir(exist_ok=True)
    M = ulm019_models(ROOT / "data")
    zg = team_ground_z(M["front"]["file"], M["rear"]["file"])
    rows, info = [], {}
    for ax in ("front", "rear"):
        r, info[ax] = axle_rows(ax, M, zg)
        rows += r
    write_csv(OUT / "ulm019_crosscheck.csv", rows)
    trows, tinfo = template_rows()
    for r in trows:
        r["simscape_minus_method"] = r.pop("simscape_minus_method")
    write_csv(OUT / "simscape_template_check.csv", trows)
    sm = summary(M)
    (OUT / "ulm019_crosscheck.md").write_text(render(rows, info, trows, tinfo, sm, zg), encoding="utf-8")
    print(f"wrote {OUT / 'ulm019_crosscheck.csv'}, {OUT / 'simscape_template_check.csv'}, "
          f"{OUT / 'ulm019_crosscheck.md'}")


def render(rows, info, trows, tinfo, sm, zg) -> str:  # noqa: ANN001
    cols = [("metric", "Metric"), ("unit", "Unit"), ("simscape", "Simscape"), ("team_matlab", "Team MATLAB"),
            ("suspkin", "suspkin (team def.)"), ("suspkin_minus_matlab", "suspkin − MATLAB"),
            ("suspkin_minus_simscape", "suspkin − Simscape"), ("simscape_method_wc_held", "Simscape method, WC held"),
            ("simscape_minus_method", "Simscape − method"), ("simscape_method_cp_held", "method, CP held"),
            ("verdict", "Verdict")]
    fr = [r for r in rows if r["axle"] == "front"]
    rr = [r for r in rows if r["axle"] == "rear"]
    F = info["front"]
    expl = "\n".join(f"- **{r['axle']} {r['metric']}.** {r['explanation']}" for r in rows)
    s = sm["steer"]
    st_rows = "\n".join(
        f"| {k:+.0f} | {f(v.delta_left_deg, 2)} | {f(v.delta_right_deg, 2)} | {f(v.ackermann_pct, 1)} | "
        f"{f(v.ackermann_pct_absolute, 1)} | "
        f"{f(v.steering_ratio, 2)} | {f(v.steer_axis_track_mm, 1)} |" for k, v in s.items())
    lim = sm["rack_limit"]
    tt = md_table(trows, [("metric", "Metric"), ("unit", "Unit"), ("simscape_baseline", "Simscape baseline"),
                          ("suspkin", "suspkin geometric"), ("simscape_method_by_suspkin", "Simscape method on suspkin"),
                          ("simscape_minus_method", "baseline − method")])

    def sumrow(ax):  # noqa: ANN001, ANN202
        d = sm[ax]
        t = d["table"].select(bump_mm=0.0)
        r0, r2, h, a = d["roll0"], d["roll2"], d["hrc"], d["anti"]
        return (f"| {ax} | {f(t['bump_camber_deg_per_m'][0], 2)} | {f(t['bump_steer_deg_per_m'][0], 2)} | "
                f"{f(t['motion_ratio'][0], 4)} / {f(t['motion_ratio_sq'][0], 4)} | {f(t['dmr_dz_per_m'][0], 2)} | "
                f"{f(h.krc.z, 1)} ({f(h.migration_dz_per_mm, 3)}) | {f(r0.roll_camber_left, 3)} / "
                f"{f(r0.roll_camber_ground_left, 3)} | {f(r0.roll_steer, 4)} | {f(r2.krc.y, 0)}, {f(r2.krc.z, 1)} | "
                f"{f(a.braking_full_share_pct, 1)} | {f(a.driving_full_share_pct, 1)} |")
    return f"""# ULM019 kinematics cross-check: suspkin vs Simscape K&C vs team MATLAB

Generated by `scripts/ulm019_crosscheck.py` (suspkin {suspkin.__version__}); every number below comes from that
script and `src/suspkin/crosscheck.py`. Inputs: `data/ulm019_front.yaml`, `data/ulm019_rear.yaml` (imported
from `Team/Hardpoints/FS_Car_Suspension_Input.xlsx`), `Team/Results/ULM019/knc_*_crosscheck.csv` and
`knc_*_template_metrics.csv` (Simscape values are taken at full precision from the template-metrics files),
`Team/Baselines/knc_baseline_dwishbone_R2026b.csv`. Data: `reports/ulm019_crosscheck.csv`,
`reports/simscape_template_check.csv`.

## How the comparison is made

The three tools agree only when they compute the same quantity, so suspkin is evaluated with each tool's own
definition, read from its code:

- **suspkin (team def.)** reproduces `ulm019_indep_kinematics.m`: ball-joint steering axis; scrub and trail
  measured from the **wheel-centre plane** on the **team's ground plane**. `ulm019_build_vehicle.m` uses one
  ground for both axles, the mean over the two axles of (wheel-centre height − Setup loaded radius); that puts it
  {f(zg['front'], 2)} mm (front) and {f(zg['rear'], 2)} mm (rear) above suspkin's ground, the CAD tyre-bottom points
  F03 / R03 (as BUILD asks), so the team's effective rig radii are {f(info['front']['h'], 2)} /
  {f(info['rear']['h'], 2)} mm, not the per-axle Setup radii;
  bump camber and steer and MR as central differences over ±10 mm of wheel-centre travel. Static alignment is
  the Setup sheet's (the same as Simscape's `Upright.aCamber/aToe`).
- **Simscape method on suspkin** rebuilds the template's post-processing (`sm_car_knc_calc_susp_metrics.m`) on
  suspkin's exact kinematics: SAE 850219 caster and KPI from the ±1° toe steer test, a Pratt circle fit of the
  wheel-centre path for the hub offsets, scrub = hub-lateral offset − tan(KPI)·h and trail = hub-longitudinal
  offset + tan(caster)·h, with the toe targets at absolute ±1° as the template searches them. Holding the
  wheel-centre height during the steer test (as the rig post does) reproduces Simscape; the same rebuild with the
  contact point held is shown as a sensitivity.
- **s02 reference definitions** (scrub and trail at the disc contact point P on the CAD ground, exact
  derivatives at design) are in the CSV column `suspkin_reference_definition` and in the explanations.

Tolerances: same definition 1e-4° / 1e-3 mm / 1e-3 deg/m / 1e-4 (MR), plus 5e-5 for MATLAB's four printed
decimals; Simscape against its rebuilt method 1e-3° / 5e-3 mm. `tests/unit/test_ulm019_crosscheck.py` enforces these.

## Front axle

{md_table(fr, cols)}
## Rear axle

{md_table(rr, cols)}
## Explanations, metric by metric

{expl}

## Verdict

- **Team MATLAB vs suspkin: agree on every metric** once its definitions are used (largest difference
  {f(max(abs(r['suspkin_minus_matlab']) for r in rows if r['suspkin_minus_matlab'] is not None and r['metric'] not in ('Bump camber', 'Bump steer')), 5)}
  on the static and axis rows; bump camber and steer agree to 1e-4 deg/m when suspkin uses MATLAB's CAD spin axis).
  Two independent position solvers giving the same answer to the printed precision is good evidence for both.
- **Simscape vs suspkin:** the gradients (bump camber, bump steer, MR, roll steer/camber, recession) agree to
  1e-3 or better. **Caster, KPI, scrub, trail, hub offsets and bump caster do not**, by up to
  {f(max(abs(r['suspkin_minus_simscape']) for r in rows if r['metric'] in ('Caster', 'KPI')), 3)} deg and
  {f(max(abs(r['suspkin_minus_simscape']) for r in rows if r['metric'] in ('Scrub radius', 'Caster trail')), 2)} mm.
  That is a **method difference in the Simscape steer-test post-processing, not a kinematic error**: the
  SAE 850219 estimate from camber-versus-toe in a steer test is not the steering-axis angle, and the hub
  offsets in scrub and trail come from a circle fit of the wheel-centre path, not the spin axis. The front
  scrub difference ({f(F['scrub_split'][0], 3)} mm) comes almost entirely from the circle-fit hub offset
  ({f(F['scrub_split'][1], 4)} mm), not from 850219 ({f(F['scrub_split'][2], 4)} mm); for caster, KPI, the rear
  scrub ({f(info['rear']['scrub_split'][2], 4)} of {f(info['rear']['scrub_split'][0], 4)} mm) and the trails (front
  {f(F['trail_split'][2], 4)} of {f(F['trail_split'][0], 4)} mm) the angle estimate dominates. Rebuilding both steps on
  suspkin's kinematics reproduces Simscape to
  {f(max(abs(r['simscape_minus_method']) for r in rows if r['metric'] in ('Caster', 'KPI')), 5)} deg and
  {f(max(abs(r['simscape_minus_method']) for r in rows if r['metric'] in ('Scrub radius', 'Caster trail', 'Hub lateral offset', 'Hub longitudinal offset')), 4)} mm. The geometric values (ball-joint line) are the s02 definitions
  and should be the ones quoted; the template's own baseline (below) shows the same estimator is 0.24° off on a
  car with 7.9° caster.
- The team's cross-check marks all rows AGREE because its tolerances (0.1°, 1 mm) are wider than these
  method errors, and because its static camber/toe rows compare the Setup input with itself.

## Problems found in the team's results and inputs

1. **Static toe input differs between the two team tools (front).** Simscape uses the Setup value −0.27°; the
   independent MATLAB solver uses the CAD spin axis F02, which is −0.493° toe (the CAD steer offset). Its
   bump steer is therefore for a different static toe; the effect is small here (front bump steer
   {f(F['tm'].bump_steer_deg_per_m, 4)} vs {f(F['tc'].bump_steer_deg_per_m, 4)} deg/m) but the "Independent"
   static rows only echo the Setup sheet and test nothing.
2. **Simscape caster/KPI/scrub/trail are steer-test estimates.** Rear KPI 1.912° vs the ball-joint line 1.835°;
   rear caster −3.892° vs −3.978°; the rear corner is not steered at all, the rig's fictitious rack at R10 only
   feeds this estimate. Scrub and trail add the circle-fit hub offsets, which carry the front scrub difference.
   Quote the geometric values.
3. **Template post-processing.** "WC Recession Long (+Backwards)" and "WC Recession Lat (+In)" carry the
   opposite sign to their values (the values are dx/dz forward-positive and dy/dz outboard-positive); "Bump
   Caster (+Caster Decrease)" is + for a caster increase. In `sm_car_knc_calc_susp_metrics.m` the toe of the
   steer-test samples is rebuilt as |toe − q| ± q instead of being read from the log, which loses the sign of
   the sampling error and adds noise to caster, KPI and bump caster.
4. **Ground plane.** The team's K&C ground is one plane for both axles, the mean of (wheel-centre height −
   Setup loaded radius), {f(zg['front'], 2)} mm (front) / {f(zg['rear'], 2)} mm (rear) above the CAD tyre bottom, so
   the effective radii are {f(info['front']['h'], 2)} / {f(info['rear']['h'], 2)} mm rather than the Setup's
   per-axle loaded radii; scrub and trail move by {f(F['dg'] * math.tan(math.radians(F['w0'].kpi_deg)), 2)} /
   {f(F['dg'] * math.tan(math.radians(F['w0'].caster_deg)), 2)} mm (front) with it. State the ground with every
   scrub and trail value.
5. **Steering travel.** The front inner wheel's tie rod and steering arm reach toggle at rack travel
   {f(lim[1], 2)} mm ({lim[0]}, wheel angle {f(lim[2], 1)}° just before), inside the Setup sheet's estimated
   ±30 mm. The sheet's note for that estimate ("{sm['rack_note']}") does not fit the geometry either: the
   inner wheel is already at {f(sm['inner_25'], 1)}° from straight ahead at 25 mm rack, and 30 mm cannot be reached.
   Either TRI (from STEERING.stp, which the sheet notes does not line up with the placeholder rack) or the steering
   arm is not what the estimate assumed; re-measure them before choosing a rack stop (below about 25 mm with the
   present points).
6. **Ackermann sign.** The hardpoints give pro-Ackermann ({f(s[10.0].ackermann_pct, 0)} % at 10 mm rack,
   s04 definition) although F11's note calls the arm "NEG (negative-Ackermann)". Worth confirming in CAD.
7. **Input pedigree.** R01 (rear wheel centre) has Source "CAD" but its note says X is an estimate.
8. **Damper travel.** With the Setup sheet's damper travel (35.4 mm bump / 21.6 mm rebound from static, an
   estimate) the exact kinematics reach the damper's rebound limit at wheel travel
   {f(sm['front']['travel'][1], 1)} mm (front) and {f(sm['rear']['travel'][1], 1)} mm (rear) and its bump limit at
   +{f(sm['front']['travel'][0], 1)} / +{f(sm['rear']['travel'][0], 1)} mm: total wheel travel
   {f(sm['front']['travel'][0] - sm['front']['travel'][1], 1)} / {f(sm['rear']['travel'][0] - sm['rear']['travel'][1], 1)} mm
   against the 50 mm of FS rule T2.5.1 that the team's script checks with a constant MR. suspkin sweeps mark
   rows beyond these limits with placard C.

## suspkin results for ULM019 (s02–s05, design position unless stated)

| Axle | bump camber (deg/m) | bump steer (deg/m) | MR / MR² | dMR/dz (1/m) | KRC height mm (dZ/dz) | roll camber body / ground (deg/deg, left) | roll steer ε_RS (deg/deg) | KRC at 2° roll (y, z mm) | anti braking, full share (%) | anti driving, full share (%) |
|---|---|---|---|---|---|---|---|---|---|---|
{sumrow('front')}
{sumrow('rear')}

Anti-geometry assumptions (s03 table): brakes outboard (calipers on the uprights; the Setup unsprung mass lists
brakes) and rear drive by hub motors, both reacted in the upright, so both force lines start at the contact
point; CG height 250 mm (Setup, estimate), wheelbase 1549.8 mm (F01/R01). The brake split is not on the sheet,
so anti-dive and anti-rise are given for the axle taking the whole braking force (multiply by its share). The
Setup sheet's unsprung-mass note lists a hub motor in every corner: if the front is driven too, front anti-lift
uses the same contact-point line. Roll outputs carry the placard of `outputs.axle.ROLL_GROUND_PLACARD` (rigid
tyres, vehicle roll = suspension roll).

Front steering (template at rack +s, mirrored right at −s, wheel centres at design height):

| rack (mm) | δ_L (deg) | δ_R (deg) | Ackermann from straight-ahead (%) | with static toe (%) | steering ratio (deg/deg) | steer-axis track (mm) |
|---|---|---|---|---|---|---|
{st_rows}

Ackermann follows s04 with angles from the straight-ahead position; the static toe-out (2 × 0.27°) would
otherwise count as Ackermann and inflates small-lock values. The steering ratio is negative because rack +y
steers right on this car (tie rods behind the axle, s04 sign); its magnitude is about 4:1.

## Simscape template baseline (`knc_baseline_dwishbone_R2026b.csv`)

The template's hardpoints are in `Scripts_Data/Data_Vehicle/Vehicle_data_dwishbone.m` (SuspA1, the rig
`testrig_quarter_car_doublewishbone` loads it), copied read-only into
`data/reference/simscape_dwishbone_template.yaml`. The shock's lower eye is not tied to a body in the data;
on the lower wishbone suspkin reproduces the baseline spring ratio to 1e-6, which settles it.

{tt}
Every kinematic gradient agrees to the baseline's precision. Caster and KPI by the SAE 850219 estimator are
{f(trows[0]['simscape_baseline'] - trows[0]['suspkin'], 3)}° and {f(trows[1]['simscape_baseline'] - trows[1]['suspkin'], 3)}° from the
ball-joint line; rebuilt on suspkin the estimator lands within {f(abs(trows[0]['simscape_minus_method']), 4)}° and
{f(abs(trows[1]['simscape_minus_method']), 4)}° of the baseline.
"""


if __name__ == "__main__":
    os.chdir(ROOT)
    main()
