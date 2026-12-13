"""Checks of the axle topologies (solid axle, twist beam; ``suspkin.topology.axle``)."""
from __future__ import annotations

import math
from typing import Any, Iterable

import numpy as np

from suspkin.diagnostics.findings import Finding, Report
from suspkin.diagnostics.thresholds import Thresholds
from suspkin.status import Status

REF = {"axle.mobility": "s06 Grübler / rank", "axle.assembly": "s06 Algorithm C", "axle.roll_centre": "s03 rigid axles",
       "axle.roll_steer": "s02 roll steer, Gillespie solid-axle roll steer", "axle.bump_steer": "s04 bump steer",
       "axle.motion_ratio": "s05 motion ratio", "axle.clearance": "clearance (D27, D60)"}


def diagnose_axle(path_or_hp: Any, th: Thresholds, only: Iterable[str] | None = None) -> Report:
    """Run the axle checks; ``path_or_hp`` an axle file path or ``AxleHardpoints``."""
    from suspkin.topology.axle import AxleError, AxleHardpoints, axle_sweep, build_axle, load_axle
    want = set(only) if only is not None else None
    rep = Report(str(path_or_hp), meta={"preset": th.preset, "travel": th.travel()})
    try:
        ah = path_or_hp if isinstance(path_or_hp, AxleHardpoints) else load_axle(path_or_hp)
    except AxleError as exc:
        for i in exc.issues:
            rep.findings.append(Finding("input.load", "critical", i.message, i.status.value, "", "valid input",
                                        {"corner": "axle", "pose": "input"}, "The axle file was rejected.",
                                        ["fix the named key"], "docs/TOPOLOGIES.md"))
        return rep
    rep.subject = ah.name or str(path_or_hp)
    rep.meta["topology"] = ah.suspension
    try:
        m = build_axle(ah)
    except AxleError as exc:                         # degenerate geometry, named (review general #14)
        for i in exc.issues:
            rep.findings.append(Finding("input.load", "critical", i.message[:120], i.status.value, "", "valid input",
                                        {"corner": "axle", "pose": "input"}, i.message,
                                        ["move the named points apart (coincident or collinear points of one body)"],
                                        "docs/TOPOLOGIES.md"))
        return rep
    w = {"corner": ah.axle, "pose": "design"}

    def run(cid: str) -> bool:
        if want is None or cid in want:
            rep.evaluated.append(cid)
            return True
        return False
    if run("axle.mobility"):
        mr = m.mobility_report()
        for iss in mr.issues:
            rep.findings.append(Finding("axle.mobility", "critical", iss.message[:120], float(mr.numerical_mobility), "DOF",
                                        f"{mr.grubler.mobility} DOF", w, "The axle's locators over- or under-constrain "
                                        "it: it binds in roll or wanders. " + iss.message,
                                        ["remove the duplicated locator or add the missing one"], REF["axle.mobility"]))
    t = th.travel()
    lo, hi = -float(t.get("rebound_mm", 25.0)), float(t.get("bump_mm", 25.0))
    roll = float(t.get("roll_deg", 2.0))
    H, L = _vnum(ah, "cg_height_mm"), _vnum(ah, "wheelbase_mm")
    anti = None
    if math.isfinite(H) and math.isfinite(L):
        from suspkin.outputs.instant import AntiConfig
        anti = AntiConfig(H, L, drive={"front": "none", "rear": "solid_axle"}, brakes={"front": "outboard",
                                                                                         "rear": "solid_axle"})
    tab = axle_sweep(m, heave=(lo, hi, (hi - lo) / 4.0), roll=(-roll, roll, roll), anti=anti)
    if run("axle.assembly"):
        bad = [i for i, s in enumerate(tab.status) if s is not Status.OK]
        if bad:
            r = tab.row(bad[0])
            rep.findings.append(Finding("axle.assembly", "critical", f"the axle does not assemble at {len(bad)} poses",
                                        r["status"], "", f"heave {lo:g} … {hi:g} mm, roll ±{roll:g}°",
                                        {"corner": ah.axle, "pose": f"heave {r['heave_mm']:+g} mm, roll {r['roll_deg']:+g}°"},
                                        "A locator reaches full stretch or the linkage toggles inside the design travel.",
                                        ["lengthen or re-angle the locator that limits", "reduce the requested travel"],
                                        REF["axle.assembly"]))
    z = tab.select(heave_mm=0.0, roll_deg=0.0)
    key = "rc_height_rear_mm" if ah.axle == "rear" else "rc_height_front_mm"
    if run("axle.roll_centre") and len(z):
        h = float(z["roll_centre_z_mm"][0]) if math.isfinite(z["roll_centre_z_mm"][0]) else float(z["krc_z_mm"][0])
        a, b = th.range(key)
        if math.isfinite(h) and not a <= h <= b:
            rep.findings.append(Finding("axle.roll_centre", "warning", "axle roll-centre height outside the preset range",
                                        h, "mm", th.text(key, "mm"), w,
                                        "The roll-centre height of the axle (Gillespie: where the roll axis crosses the "
                                        "axle plane: the Panhard height, the Watt's pivot, the link intersections) sets "
                                        "the geometric load transfer and the roll moment arm.",
                                        ["move the lateral locator (Panhard / Watt's pivot) up or down",
                                         "change the upper/lower link convergence (four-link)"], REF["axle.roll_centre"]))
    if run("axle.roll_steer") and len(z):
        v = float(z["roll_steer_deg_per_deg"][0])
        a, b = th.range("axle_roll_steer_deg_per_deg")
        if math.isfinite(v) and not a <= v <= b:
            # review general #7: in a right-side-down roll (a left turn) v > 0 steers the axle left, towards the
            # inside of the turn: roll understeer at the rear, roll oversteer at the front (and the other way round)
            inside = v > 0
            effect = ("understeer" if inside else "oversteer") if ah.axle != "front" else \
                ("oversteer" if inside else "understeer")
            way = "inside" if inside else "outside"
            rep.findings.append(Finding("axle.roll_steer", "warning", f"large axle roll steer (roll {effect})", v,
                                        "deg/deg", th.text("axle_roll_steer_deg_per_deg", "deg/deg"), w,
                                        "The axle steers as the body rolls (Gillespie: the side-view inclination of "
                                        "the roll axis). + = the axle steers left in a right-side-down roll (a left "
                                        f"turn). This {ah.axle or 'rear'} axle steers towards the {way} of the turn: "
                                        f"roll {effect}. A rear axle steering towards the outside, or a front axle "
                                        "towards the inside, adds oversteer; the opposite adds understeer. Some roll "
                                        "understeer is often intended.",
                                        ["level the roll axis in side view (equalise the link-pair intersection or "
                                         "leaf-eye heights) to reduce it", "incline it the other way to change its "
                                         "sign"], REF["axle.roll_steer"], {"effect": f"roll {effect}"}))
    if run("axle.bump_steer") and len(z):
        for side in ("L", "R"):
            v = float(z[f"bump_steer_deg_per_m_{side}"][0])
            a, b = th.range("bump_steer_deg_per_m")
            if math.isfinite(v) and not a <= v <= b:
                rep.findings.append(Finding("axle.bump_steer", "warning", f"single-wheel bump steer ({side})", v, "deg/m",
                                            th.text("bump_steer_deg_per_m", "deg/m"), {"corner": side, "pose": "design"},
                                            "One wheel over a bump steers the axle (toe change).",
                                            ["re-angle the locating links in side view"], REF["axle.bump_steer"]))
    if run("axle.motion_ratio") and len(z):
        for side in ("L", "R"):
            v = float(z[f"spring_mr_heave_{side}"][0])
            a, b = th.range("motion_ratio")
            if math.isfinite(v) and not a <= v <= b:
                rep.findings.append(Finding("axle.motion_ratio", "warning", f"spring motion ratio ({side})", v, "-",
                                            th.text("motion_ratio"), {"corner": side, "pose": "design"},
                                            "Spring travel per wheel travel in heave; wheel rate = k·MR².",
                                            ["move the spring seat along the axle"], REF["axle.motion_ratio"]))
    if run("axle.clearance"):
        rep.findings += _clearance(m, ah, th, lo, hi, roll)
    rep.meta["table_rows"] = len(tab)
    _ = np
    return rep


def _clearance(m: Any, ah: Any, th: Thresholds, lo: float, hi: float, roll: float) -> list[Finding]:
    """Axle-level clearance over the check travel (heave lo … hi × roll ±roll, ``clearance.axle``): the axle tube, the
    locators (links, Panhard rod, Watt's rods and crank, leaf links), a twist beam's arms and cross beam, a steered
    axle's track rod and drag link, and both rims from the axle file's wheel spec. Without a wheel spec the parts are
    still checked against each other and a warning says the rims are NOT checked (never a silent generic rim, D53)."""
    from suspkin.clearance.axle import axle_clearance_sweep
    from suspkin.clearance.scene import Envelope, EnvelopeError, resolve_rim
    ref = REF["axle.clearance"]
    try:
        env = resolve_rim(Envelope(required={"default": th.num("clearance_required_mm")}), ah)
    except EnvelopeError as exc:
        return [Finding("axle.clearance", "warning", "the axle's wheel spec names an unknown rim", math.nan, "mm",
                        "a known rim", {"corner": ah.axle, "pose": "input"}, str(exc),
                        ["use a rims.yaml preset (python -m suspkin library show rims) or give wheel.rim"], ref)]
    try:
        res = axle_clearance_sweep(m, env, heave=(lo, hi, (hi - lo) / 2.0), roll=(-roll, roll, roll))
    except Exception as exc:  # noqa: BLE001
        return [Finding("axle.clearance", "warning", "axle clearance not evaluated", math.nan, "mm", "", {
            "corner": ah.axle, "pose": "input"}, f"the clearance sweep failed: {exc}", ["check the axle file"], ref)]
    out = []
    if not res.rim_checked:
        out.append(Finding("axle.clearance", "warning", "clearance to the rims not checked: no wheel spec", math.nan,
                           "mm", "a wheel spec", {"corner": ah.axle, "pose": "all poses"},
                           "The axle file has no rim: neither wheel.rim_preset (a rims.yaml preset) nor wheel.rim is "
                           "given, so the axle tube and locators were checked against each other only. The checker "
                           "does not assume a generic rim.",
                           ["add wheel: {rim_preset: <preset>} to the axle file (python -m suspkin library show rims)",
                            "or give the rim drawing as wheel.rim"], ref, {"pair": "", "rim": "missing"}))
    for r in res.results:
        if r.ok or not math.isfinite(r.min_mm):
            continue
        sev = "critical" if r.min_mm < 0 else "warning"
        out.append(Finding("axle.clearance", sev, f"{r.pair}: {'clash' if r.min_mm < 0 else 'below required clearance'}",
                           float(r.min_mm), "mm", f">= {r.required_mm:g} mm",
                           {"corner": ah.axle, "pose": f"heave {r.bump_mm:+g} mm, roll {r.rack_mm:+g}°"},
                           "Two parts of the axle (or a part and a rim) occupy, or nearly occupy, the same space at this "
                           f"pose. The rims are the axle file's own ({res.envelope.rim_source}); tube and link "
                           "diameters are the library's generic sizes.",
                           ["move the locator or its pickup away from the tube / rim / other link",
                            "check with the real part drawings (a clearance envelope file)"], ref,
                           {"pair": r.pair, "rim": res.envelope.rim_source}))
    return out


def _vnum(ah: Any, key: str) -> float:
    v = (ah.vehicle or {}).get(key)
    v = v.get("value") if isinstance(v, dict) else v
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan
