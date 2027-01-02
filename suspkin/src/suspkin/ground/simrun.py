"""The ground clearance in a simulation run (docs/clearance.md "Simulation"): channels, events and the result line.

Each clearance point is a body point; at every logged sample its height above the road under it is

    h(t) = h_static + (z_world(t) − z_road(x, y) − z_body)

with z_world the point's height from the body's position and attitude, z_body its height in the body frame (the
height it has at the design pose over the design ground) and h_static its static height with the driver
(``geometry.CarGeometry.static_height``). So h is the static clearance plus the change the run makes, the same
definition as the run's "ride height change at the axles" channels, and at rest at the design pose it is the static
height exactly.

Channels: ``ground_clearance_<id>`` per point (mm), ``ground_clearance_min`` (the lowest point at each sample),
``ride_height_abs_front`` / ``ride_height_abs_rear`` (the floor points that give the ride heights, absolute mm).
Events: the first time a point reaches the ground ("Front wing lowest point, left touched the ground at t = 3.42 s
(52 m)", an error for an aero device, FS Rules 2026 T2.2.2) and, for a point that never does, the first time it is
under the margin. The summary has the run's lowest clearance, where and when (``ground_clearance_line``).
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import numpy as np


def run_spec(gspec: Any, geom: Any) -> dict[str, Any]:
    """The run's statement of the clearance points: {points: [{id, name, kind, xyz_mm, static_mm, ride_height}],
    margin_mm} (JSON-able: it goes to the run's process and is stored with the run)."""
    pts = []
    for p in gspec.set_points():
        pts.append({"id": p.id, "name": p.name, "kind": p.kind, "aero": p.aero,
                    "xyz_mm": [float(x) for x in p.xyz], "static_mm": float(geom.static_height(p.xyz)),
                    "ride_height": p.ride_height})
    return {"points": pts, "margin_mm": float(gspec.margin_mm)}


def spec_for_project(project_path: str | Any) -> dict[str, Any] | None:
    """``run_spec`` of a saved project's points (the CLI's runs, and a run of a setup that names a project), or None
    when the project has none."""
    from suspkin.app.project import load_project
    from suspkin.app.runs import project_vehicle
    from suspkin.ground.analysis import car_geometry
    from suspkin.ground.cardata import clearance_car_data
    from suspkin.ground.spec import parse_block
    proj = load_project(project_path)
    gs = parse_block(proj.ground_clearance or {})
    if not gs.set_points():
        return None
    vm = project_vehicle(proj)
    return run_spec(gs, car_geometry(vm, clearance_car_data(proj.vehicle, {})))


class GroundSampler:
    """A ``simulate`` sampler (``f(state, ev, inputs)`` per log sample, ``channels()``): the module docstring."""

    def __init__(self, spec: Mapping[str, Any], r_cg: Sequence[float], road: Any = None) -> None:
        self.points = list(spec.get("points") or [])
        self.margin = float(spec.get("margin_mm", 5.0))
        self.P = np.array([p["xyz_mm"] for p in self.points], float) * 1e-3          # body frame, m
        self.static = np.array([p["static_mm"] for p in self.points], float)
        self.r_cg = np.asarray(r_cg, float)
        self.road = road
        self.rows: list[np.ndarray] = []

    def __call__(self, st: Any, ev: Any, inp: Any) -> None:
        if not len(self.P):
            return
        W = st.X + (self.P - self.r_cg) @ st.R.T                  # world positions (m)
        zr = np.zeros(len(W))
        if self.road is not None and getattr(self.road, "profile", None) is not None:
            zr = np.asarray(self.road.at(W[:, 0], W[:, 1])[0], float)
        h = self.static + (W[:, 2] - zr - self.P[:, 2]) * 1e3
        self.rows.append(h)

    def heights(self) -> np.ndarray:
        """(samples, points) mm."""
        return np.asarray(self.rows, float).reshape(-1, len(self.points))

    def channels(self) -> dict[str, tuple[str, list[float]]]:
        H = self.heights()
        out: dict[str, tuple[str, list[float]]] = {}
        if not len(self.points):
            return out
        for j, p in enumerate(self.points):
            out[f"ground_clearance_{p['id']}"] = ("mm", H[:, j].tolist())
        out["ground_clearance_min"] = ("mm", (H.min(axis=1) if len(H) else np.zeros(0)).tolist())
        for ax in ("front", "rear"):
            j = next((i for i, p in enumerate(self.points) if p.get("ride_height") == ax), None)
            if j is not None:
                out[f"ride_height_abs_{ax}"] = ("mm", H[:, j].tolist())
        return out


def finish(run: Any, sampler: GroundSampler) -> None:
    """The run's events and summary from the sampled heights (module docstring)."""
    from suspkin.dynamics.simulate import Event
    H = sampler.heights()
    if not len(sampler.points) or not len(H):
        return
    t = np.asarray(run.channels.get("time", np.arange(len(H))), float)[:len(H)]
    dist = np.asarray(run.channels.get("distance", np.zeros(len(H))), float)[:len(H)]
    m = sampler.margin
    evs = []
    for j, p in enumerate(sampler.points):
        h = H[:, j]
        nm = p["name"]
        touch = np.flatnonzero(h <= 0.0)
        if len(touch):
            i = int(touch[0])
            low = int(np.argmin(h))
            rule = " (FS Rules 2026 T2.2.2: an aero device must not touch the track)" if p.get("aero") else ""
            evs.append(Event(float(t[i]), "ground_contact",
                             f"{nm} touched the ground at t = {t[i]:.2f} s ({dist[i]:.0f} m); lowest {h[low]:.1f} mm at "
                             f"t = {t[low]:.2f} s{rule}", "error" if p.get("aero") else "warning"))
            continue
        under = np.flatnonzero(h < m)
        if len(under):
            i = int(under[0])
            low = int(np.argmin(h))
            evs.append(Event(float(t[i]), "ground_margin",
                             f"{nm} came below the {m:g} mm margin at t = {t[i]:.2f} s ({dist[i]:.0f} m); lowest "
                             f"{h[low]:.1f} mm at t = {t[low]:.2f} s", "warning"))
    run.events.extend(evs)
    run.events.sort(key=lambda e: e.t)
    k = np.unravel_index(int(np.argmin(H)), H.shape)
    i, j = int(k[0]), int(k[1])
    p = sampler.points[j]
    s = run.summary if isinstance(run.summary, dict) else {}
    s["ground_clearance_min_mm"] = float(H[i, j])
    s["ground_clearance_min_point"] = p["name"]
    s["ground_clearance_min_t_s"] = float(t[i])
    s["ground_clearance_min_distance_m"] = float(dist[i])
    s["ground_clearance_line"] = (f"Minimum ground clearance {H[i, j]:.1f} mm: {p['name']} at t = {t[i]:.2f} s "
                                  f"({dist[i]:.0f} m)" + (" (it touched the ground)" if H[i, j] <= 0 else
                                                          f" (below the {m:g} mm margin)" if H[i, j] < m else ""))
    for ax in ("front", "rear"):
        key = f"ride_height_abs_{ax}"
        if key in run.channels and len(run.channels[key]):
            s[f"ride_height_{ax}_min_mm"] = float(np.min(run.channels[key]))
    run.summary = s
    run.meta["ground_clearance"] = {"points": [{k: p_[k] for k in ("id", "name", "kind", "static_mm")}
                                               for p_ in sampler.points], "margin_mm": m}


__all__ = ["GroundSampler", "finish", "run_spec", "spec_for_project"]
