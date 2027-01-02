"""One call for the whole ground-clearance analysis of a car (the app, the CLI and the tests use it):
the static heights and ride heights, the geometric envelope with its checks, and the load cases.

``analyse(vm, gspec, travel, vehicle, spring_rates)`` returns a ``GroundAnalysis``; ``to_dict`` is the app's JSON.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np

from suspkin.ground import spec as S
from suspkin.ground.cardata import ClearanceCarData, clearance_car_data
from suspkin.ground.envelope import (COND_LABEL, CONDITIONS, Envelope, combo_text, envelope, tyre_widths, wheel_kt)
from suspkin.ground.geometry import CORNERS, CarGeometry, SupportPose
from suspkin.ground.loaded import LoadedPose, loaded_poses


def _f(x: Any, nd: int = 3) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


def car_geometry(vm: Any, cd: ClearanceCarData) -> CarGeometry:
    """The car's ``CarGeometry`` with its centre of gravity from the weight split and the CG height."""
    g = CarGeometry(vm, None, cd["cg_height_mm"])
    ff = cd["front_weight_fraction"]
    x = g.x_rear + ff * (g.x_front - g.x_rear)
    return CarGeometry(vm, x, cd["cg_height_mm"]) if abs(x - float(g.cg[0])) > 1e-9 else g


@dataclass
class GroundAnalysis:
    spec: S.GroundSpec
    geom: CarGeometry
    cd: ClearanceCarData
    env: Envelope | None
    loads: list[LoadedPose] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    def static(self) -> dict[str, float]:
        return {p.id: self.geom.static_height(p.xyz) for p in self.spec.set_points()}

    def ride_heights(self) -> dict[str, dict[str, Any]]:
        """Front and rear ride height from the floor points: {axle: {point, name, mm} | {point: None}}."""
        out = {}
        for ax in ("front", "rear"):
            p = self.spec.floor_point(ax)
            out[ax] = ({"point": p.id, "name": p.name, "mm": self.geom.static_height(p.xyz)} if p is not None
                       else {"point": None, "name": None, "mm": None})
        return out

    def pose_json(self, sp: SupportPose | LoadedPose) -> dict[str, Any]:
        """A pose for the Kinematics view: the corners' points and body transforms (vehicle frame), the body ->
        world transform (the ground at z = 0) and every point's height (the shape of ``/api/vehicle``)."""
        from suspkin.server.visuals import body_points, body_transforms
        from suspkin.ground.geometry import display_transform
        corners: dict[str, Any] = {}
        if isinstance(sp, SupportPose):
            n, d = sp.n, sp.d
            for k in CORNERS:
                cs = sp.corners[k]
                model = self.geom.models[k]
                vc = self.geom.vm.corners[k]
                if not cs.ok:
                    corners[k] = {"ok": False, "status": cs.status}
                    continue
                P = model.system.all_points(cs.q)
                P0 = model.system.all_points(model.q0)
                pts = {kk: vc.to_vehicle(v) for kk, v in P.items()}
                corners[k] = {"ok": True, "status": "OK", "points": {kk: [_f(x, 4) for x in v] for kk, v in pts.items()},
                              "transforms": body_transforms(body_points(model), {kk: vc.to_vehicle(v) for kk, v in P0.items()},
                                                            pts),
                              "readouts": self._readouts_support(k, cs)}
        else:
            n, d = sp.n, sp.d
            vp = sp.pose
            for k in CORNERS:
                sol = vp.corners[k]
                vc = self.geom.vm.corners[k]
                if not sol.ok:
                    corners[k] = {"ok": False, "status": sol.status.value}
                    continue
                model = vc.model
                P = model.system.all_points(sol.q)
                P0 = model.system.all_points(model.q0)
                pts = {kk: vc.to_vehicle(v) for kk, v in P.items()}
                corners[k] = {"ok": True, "status": "OK", "points": {kk: [_f(x, 4) for x in v] for kk, v in pts.items()},
                              "transforms": body_transforms(body_points(model), {kk: vc.to_vehicle(v) for kk, v in P0.items()},
                                                            pts),
                              "readouts": self._readouts_vehicle(vp, k)}
        heights = {p.id: _f(float(np.asarray(n) @ p.xyz - d), 3) for p in self.spec.set_points()}
        return {"ok": all(c.get("ok") for c in corners.values()), "corners": corners,
                "transform": display_transform(np.asarray(n, float), float(d)), "heights": heights,
                "axles": {"front": {"krc_y_mm": None, "krc_z_mm": None}, "rear": {"krc_y_mm": None, "krc_z_mm": None}},
                "placards": [], "roll": 0.0, "status": "OK"}

    KEYS = ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm")

    def _readouts_support(self, k: str, cs: Any) -> dict[str, Any]:
        """The corner's readouts at a support pose (body frame, the corner's own signs)."""
        from suspkin.outputs.side import for_side
        from suspkin.outputs.wheel import wheel_outputs
        out: dict[str, Any] = {"bump_mm": _f(cs.z_mm), "damper_length_mm": _f(cs.L),
                               "motion_ratio": _f(self.geom.motion_ratio(k, cs.z_mm), 4)}
        try:
            w = for_side(wheel_outputs(self.geom.models[k], cs.q), self.geom.vm.corners[k].side)
            out.update({kk: _f(getattr(w, kk), 4) for kk in self.KEYS})
        except Exception:  # noqa: BLE001 - the readout box shows what it has
            pass
        return out

    def _readouts_vehicle(self, vp: Any, k: str) -> dict[str, Any]:
        from suspkin.vehicle.outputs import corner_outputs
        o = corner_outputs(vp, k, gradients=False)
        out = {"bump_mm": _f(o.get("bump_wc_mm")), "damper_length_mm": _f(o.get("damper_length_mm")),
               "motion_ratio": _f(o.get("motion_ratio"), 4)}
        out.update({kk: _f(o.get(kk), 4) for kk in self.KEYS})
        return out

    def to_dict(self) -> dict[str, Any]:
        pts = self.spec.set_points()
        st = self.static()
        out: dict[str, Any] = {
            "points": [p.describe() for p in self.spec.points],
            "margin_mm": self.spec.margin_mm, "head_restraint_x_mm": self.spec.head_restraint_x_mm,
            "static": {k: _f(v) for k, v in st.items()}, "ride_height": {
                ax: {**v, "mm": _f(v["mm"])} for ax, v in self.ride_heights().items()},
            "car_data": self.cd.to_dict(), "notes": list(self.notes), "rules_note": S.CHECK_RULES,
            "conditions": [{"id": c[0], "label": c[1], "state": c[2]} for c in CONDITIONS]
            + [{"id": "any", "label": COND_LABEL["any"], "state": ""}],
            "axle_x_mm": {"front": self.geom.x_front, "rear": self.geom.x_rear},
        }
        if self.env is not None:
            e = self.env
            rows = []
            for p in pts:
                low, cond = e.minimum(p.id)
                rl, rc = e.minimum_rigid(p.id)
                rows.append({"point": p.id, "name": p.name, "kind": p.kind, "static": _f(st[p.id]),
                             "heights": {c: _f(v) for c, v in e.heights.get(p.id, {}).items()},
                             "heights_rigid": {c: _f(v) for c, v in e.heights_rigid.get(p.id, {}).items()},
                             "min_rigid_mm": _f(rl), "no_driver": _f(e.no_driver.get(p.id)),
                             "min_mm": _f(low), "min_condition": cond,
                             "min_label": COND_LABEL.get(cond, cond),
                             "combo": combo_text(e.any_combo[p.id]) if p.id in e.any_combo else ""})
            ov = e.overall()
            if ov and ov.get("combo"):
                ov["combo_text"] = combo_text(ov["combo"])
            out["envelope"] = {"rows": rows, "overall": {**ov, "mm": _f(ov["mm"])} if ov else None,
                               "checks": e.checks, "travel": e.travel, "notes": e.notes, "tyre": e.tyre,
                               "assumed": e.assumed, "assumed_text": e.assumed_text, "stop_missing": e.stop_missing,
                               "no_driver_text": e.no_driver_text,
                               "poses": {cid: {"heave_mm": _f(sp.heave_mm), "roll_deg": _f(sp.roll_deg, 4),
                                               "pitch_deg": _f(sp.pitch_deg, 4), "lifted": sp.lifted,
                                               "lift_mm": _f(sp.lift_mm), "ok": sp.ok, "message": sp.message,
                                               "travel_mm": {k: _f(sp.corners[k].z_mm) for k in CORNERS}}
                                         for cid, sp in e.poses.items() if not cid.startswith("combo:")}}
        if self.loads:
            out["loads"] = [self._load_row(lp) for lp in self.loads]
        return out

    def _load_row(self, lp: LoadedPose) -> dict[str, Any]:
        d = lp.to_dict()
        d["heights"] = {k: _f(v) for k, v in lp.heights.items()}
        assumed = self.cd.assumed_text()
        d["assumed"] = assumed
        lines = []
        if lp.ok:
            for p in self.spec.set_points():
                h = lp.heights.get(p.id)
                if h is None:
                    continue
                at = f"at {lp.label}" + ("," if "," in lp.label else "")
                nm = p.name[0].lower() + p.name[1:]
                lines.append(f"{at} the {nm} is {h:.0f} mm above the ground" if h > 0 else
                             f"{at} the {nm} touches the ground ({h:.1f} mm)")
        d["lines"] = lines
        return d

    def summary_line(self) -> str:
        """'Lowest: Front wing lowest point, left 3.2 mm at full dive (red)' for the status line."""
        if self.env is None:
            return ""
        ov = self.env.overall()
        if not ov:
            return ""
        return f"Lowest: {ov['name']} {ov['mm']:.1f} mm at {ov['label'].lower()}"


def analyse(vm: Any, gspec: S.GroundSpec, travel: Mapping[str, Mapping[str, Any]], vehicle: Mapping[str, Any],
            spring_rates: Mapping[str, float | None], tyre_deflection: bool = True, loads: bool = True,
            arb_note: bool = True) -> GroundAnalysis:
    """The static heights, the geometric envelope and (``loads``) the load cases of a car (module docstring)."""
    cd = clearance_car_data(vehicle, spring_rates, wheel_kt(vm))
    geom = car_geometry(vm, cd)
    notes: list[str] = []
    env = None
    if gspec.set_points():
        nd: dict[str, float] = {}
        nd_text = ""
        if any(p.aero for p in gspec.set_points()):
            # the aero height limits hold without the driver too (T8.2.4): the car at rest without its driver
            from suspkin.ground.loaded import no_driver_pose
            try:
                lp = no_driver_pose(vm, geom, cd, gspec.set_points(), tyre_deflection)
                if lp.ok:
                    nd = dict(lp.heights)
                    nd_text = (f"{cd['driver_mass_kg']:g} kg driver out at the CG's station"
                               + (f"; {cd.assumed_text(['driver_mass_kg'])}" if cd.sources.get("driver_mass_kg")
                                  == "assumed" else ""))
                else:
                    notes.append(f"the car without its driver could not be solved: {lp.message}")
            except (ValueError, ArithmeticError) as exc:
                notes.append(f"the car without its driver could not be solved: {exc}")
        env = envelope(geom, gspec, travel, cd, tyre_deflection, no_driver=nd, no_driver_text=nd_text)
    lps: list[LoadedPose] = []
    if loads and gspec.set_points():
        try:
            lps = loaded_poses(vm, geom, cd, gspec.set_points(), tyre_deflection, travel=travel)
        except (ValueError, ArithmeticError) as exc:
            notes.append(f"the load cases could not be solved: {exc}")
        a = cd.assumed_text()
        if a:
            notes.append(f"load cases: {a}")
        notes.append("load cases: no downforce (a car at speed sits lower) and no bump stop")
    return GroundAnalysis(gspec, geom, cd, env, lps, notes)


__all__ = ["GroundAnalysis", "analyse", "car_geometry"]
