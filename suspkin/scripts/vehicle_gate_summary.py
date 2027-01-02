"""Print the vehicle-phase gate numbers quoted in docs/build_notes_vehicle.md (each is asserted in
tests/unit/test_vehicle.py or tests/unit/test_app.py). Run from suspkin/:  python scripts/vehicle_gate_summary.py"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin import sweep  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.axle import heave_roll_centre, roll_state  # noqa: E402
from suspkin.outputs.instant import fvic  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402
from suspkin.outputs.steering import steer_state  # noqa: E402
from suspkin.vehicle import (VehicleMotion, axle_outputs, build_vehicle, corner_outputs, motion_sweep,  # noqa: E402
                             roll_centre_migration, solve_motion)
from suspkin.vehicle import closedform as cf  # noqa: E402
from suspkin.vehicle.outputs import _contact_kin  # noqa: E402

F, R = ROOT / "data/ulm019_front.yaml", ROOT / "data/ulm019_rear.yaml"
GER = ROOT / "data/reference/gerrard_matched_corner.yaml"


def left(p: Path):  # noqa: ANN201
    hf = load_hardpoints(p)
    return build_corner(next(c for c in hf.corners.values() if c.side == "left"))


def e0e1(p: Path) -> tuple[float, float]:
    m = left(p)

    def eps(z: float) -> tuple[float, float]:
        w = solve_pose(m, wheel_centre_z=z).wheel()
        return w.rates["contact_point_velocity_y"] / w.rates["contact_point_velocity_z"], w.contact_point[2]
    a, _ = eps(0.0)
    (bp, zp), (bm, zm) = eps(0.5), eps(-0.5)
    return a, (bp - bm) / (zp - zm)


def main() -> None:
    t0 = time.perf_counter()
    vm = build_vehicle(F, R)
    vl = build_vehicle(F, R, ground_fit=False)
    print(f"build ULM019 vehicle: {time.perf_counter() - t0:.3f} s")
    t0 = time.perf_counter()
    vp0 = solve_motion(vm, VehicleMotion())
    print(f"zero motion: max |q - q0| = {max(np.abs(s.q - vm.corners[k].model.q0).max() for k, s in vp0.corners.items()):.1e} mm"
          f" ({time.perf_counter() - t0:.3f} s)")
    # heave vs single-corner sweep
    vp = solve_motion(vm, VehicleMotion(heave_mm=-15.0))
    worst = 0.0
    for k, f in (("FL", F), ("RL", R)):
        c = corner_outputs(vp, k, gradients=False)
        t = sweep(f, bump=(c["bump_wc_mm"],) * 2 + (1.0,))
        i = int(np.flatnonzero(np.isclose(t["bump_mm"], c["bump_wc_mm"]))[0])
        for ch in ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "scrub_radius_mm", "trail_mm",
                   "half_track_change_mm", "motion_ratio"):
            worst = max(worst, abs(c[ch] - t[ch][i]))
        print(f"heave -15 mm: {k} z_W = {c['bump_wc_mm']:.4f} mm")
    print(f"heave = single-corner sweep: worst difference {worst:.1e} (deg / mm)")
    # roll_state at design
    v0 = solve_motion(vl, VehicleMotion())
    for ax, f in (("front", F), ("rear", R)):
        rs = roll_state(left(f), 0.0)
        a = axle_outputs(v0, ax)
        print(f"{ax}: roll steer /phi_S vehicle {a['roll_steer_suspension_deg_per_deg']:.8f} vs roll_state "
              f"{rs.roll_steer:.8f}; roll camber L {a['roll_camber_suspension_left_deg_per_deg']:.8f} vs "
              f"{rs.roll_camber_left:.8f}")
    # Dixon migration
    gv = build_vehicle(GER, GER, offsets={"rear": (-2000.0, 0.0, 0.0)})
    for name, v, p in (("ULM019 front", vm, F), ("Gerrard-matched", gv, GER)):
        e0, e1 = e0e1(p)
        T = v.track_mm("front")
        d = cf.dixon_roll_coefficients(T, e0, e1)
        mig = roll_centre_migration(v, VehicleMotion(), "front", 0.02)["krc_y_per_roll"] * 180 / math.pi
        print(f"{name}: dB/dphi model {mig:.2f} mm/rad; Dixon {d['eps_B1_Roll']:.2f}; Dixon - T e0/2 "
              f"{d['eps_B1_Roll'] - 0.5 * T * e0:.2f} (rel {abs(mig / (d['eps_B1_Roll'] - 0.5 * T * e0) - 1):.1e}); "
              f"H0 {d['H0']:.4f} vs KRC {axle_outputs(solve_motion(v, VehicleMotion()), 'front')['krc_z_mm']:.4f}")
    # identities: Dixon double bump and Gerrard eqs 10-11
    wid, wg = 0.0, 0.0
    for v in (vm, gv):
        for phi in (0.5, 1.0, 2.0, 3.0, 4.0):
            p = solve_motion(v, VehicleMotion(roll_deg=phi))
            a = axle_outputs(p, "front")
            PL, vL, _, _ = _contact_kin(v, p.corners["FL"])
            PR, vR, _, _ = _contact_kin(v, p.corners["FR"])
            B, H = cf.dixon_double_bump(PL[1] - PR[1], PL[2], PR[2], vL[1] / vL[2], -vR[1] / vR[2])
            wid = max(wid, abs(a["krc_y_mm"] - 0.5 * (PL[1] + PR[1]) - B), abs(a["krc_z_mm"] - H))
            wg = max(wg, abs(a["crc_y_mm"] - a["krc_y_mm"]), abs(a["crc_z_mm"] - a["krc_z_mm"]))
    print(f"Dixon double-bump identity: worst {wid:.1e} mm; Gerrard eqs 10-11 = KRC: worst {wg:.1e} mm")
    m = left(GER)
    hp, hm = heave_roll_centre(m, 0.5), heave_roll_centre(m, -0.5)
    zp = solve_pose(m, wheel_centre_z=0.5).wheel().contact_point[2]
    zm = solve_pose(m, wheel_centre_z=-0.5).wheel().contact_point[2]
    rcm = (hp.krc.irc_left_z - hm.krc.irc_left_z) / (zp - zm)
    e0, e1 = e0e1(GER)
    y8, _ = cf.gerrard_crc_pure_roll(1500.0, 150.0, rcm, math.radians(1.0))
    ym = axle_outputs(solve_motion(gv, VehicleMotion(roll_deg=1.0)), "front")["crc_y_mm"]
    print(f"Gerrard matched: RCM = d(IRCH)/db = {rcm:.5f} (1 + T e1/2 = {1 + 750 * e1:.5f}); CRC y at 1 deg "
          f"model {ym:.3f} vs eq 8 {y8:.3f} mm ({abs(ym / y8 - 1) * 100:.2f} %)")
    # Blundell App A
    ref = yaml.safe_load((ROOT / "tests/reference/blundell_appA.yaml").read_text(encoding="utf-8"))
    va = build_vehicle(ROOT / "data/reference/blundell_appA_front.yaml", ROOT / "data/reference/blundell_appA_rear.yaml")
    pa = solve_motion(va, VehicleMotion())
    print(f"Blundell App. A: wheelbase {va.wheelbase_mm:.2f}, track {va.track_mm('front'):.2f} / "
          f"{va.track_mm('rear'):.2f} mm")
    for ax, nm, key, rck in (("front", "FR", "front_right", "front_rc"), ("rear", "RR", "rear_right", "rear_rc")):
        P, vP, om, _ = _contact_kin(va, pa.corners[nm])
        ic = fvic(P, vP, om)
        z = axle_outputs(pa, ax)["krc_z_mm"]
        piv = ref["swing_arm_model"][key]["pivot"]
        t = z / ic.point[1]
        rc = ref["roll_stiffness_model"][rck][2]
        g = (rc - t * piv[2]) / (1 - t)
        print(f"  {ax}: FVIC ({ic.point[0]:.3f}, {ic.point[1]:.3f}) mm, KRC {z:.3f} mm above Z = -153; implied ground "
              f"{g:.2f} mm, RC {rc - g:.2f} mm above it")
    # Ackermann
    for rack in (10.0, -10.0, 20.0):
        p = solve_motion(vl, VehicleMotion(rack_mm=rack))
        a = axle_outputs(p, "front")
        st = steer_state(vl.corners["FL"].model, rack, 0.0, vl.wheelbase_mm, vl.c_factor,
                         poses=(p.corners["FL"].pose, p.corners["FR"].pose))
        held = steer_state(left(F), rack, 0.0, vl.wheelbase_mm, vl.c_factor)
        print(f"Ackermann rack {rack:+g}: vehicle {a['ackermann_pct']:.5f} %, steer_state same poses "
              f"{st.ackermann_pct:.5f}, wheel centres held {held.ackermann_pct:.5f}")
    t0 = time.perf_counter()
    g = motion_sweep(vm, {"roll": [-2.0, 0.0, 2.0], "rack": [-29.0, -26.0, 0.0, 26.0]})
    print(f"grid 3 x 4: {time.perf_counter() - t0:.2f} s; statuses " +
          ", ".join(f"{i}:{p.status.value}" for i, p in sorted(g.poses.items())))


if __name__ == "__main__":
    main()
