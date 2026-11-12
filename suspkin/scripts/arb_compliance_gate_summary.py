"""Gate values of the ARB and compliance branch (printed; the asserts are in tests/unit/test_compliance.py and
test_arb.py). Run from suspkin/: ``python scripts/arb_compliance_gate_summary.py``."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin.compliance import (CompliantCorner, CompliantSpec, cartesian_compliance, jacobian_condition,  # noqa
                                null_twist, screw_from_twist)
from suspkin.compliance import knapczyk as kn  # noqa: E402
from suspkin.forces.structure import PatchLoad  # noqa: E402
from suspkin.model import load_hardpoints  # noqa: E402
from suspkin.model.corner import build_corner  # noqa: E402
from suspkin.outputs.pose import solve_pose  # noqa: E402

KD = yaml.safe_load(open(ROOT / "tests" / "reference" / "knapczyk_2006.yaml", encoding="utf-8"))


def main() -> None:
    J = np.asarray(KD["A2"]["J15"], float)
    B6 = np.asarray(KD["A1"]["o_kc_mm"]) / 1e3
    print("Knapczyk")
    print(f"  J15 rebuilt vs A2: {np.abs(kn.jacobian(KD) - J).max():.2e}")
    t = null_twist(J)
    print(f"  null twist vs t_f: {np.abs(t - KD['A2']['twist_of_freedom']).max():.2e}; JCN(0.30 m) "
          f"{jacobian_condition(J, 0.30):.3f}")
    sc = screw_from_twist(KD["A2"]["twist_of_freedom"], B6)
    print(f"  screw e {np.round(sc.e_hat, 4)} r {np.round(sc.r, 4)} p {sc.pitch:.4f}")
    C, t1 = kn.m1(KD)
    A4 = 1e-5 * np.asarray(KD["A4_C_e5"])
    print(f"  M1 C vs A4: max {np.abs(C - A4).max():.2e} ({np.abs(C - A4).max() / np.abs(A4).max():.2%} of max); "
          f"twist {np.round(t1, 5)} vs {KD['table2']['M1']}; h {screw_from_twist(t1, B6).h_deg:.4f} deg")
    K17 = 1e7 * np.asarray(KD["A5_K17_e7"])
    print(f"  M2 K17 rebuilt vs A5: {np.abs(kn.m2_stiffness(KD) - K17).max() / np.abs(K17).max():.2%} of max")
    t2 = kn.m2(KD)
    s2 = screw_from_twist(t2, B6)
    print(f"  M2 twist {np.round(t2, 5)} vs {KD['table2']['M2']}; screw e {np.round(s2.e_hat, 4)} r "
          f"{np.round(s2.r, 4)} p {s2.pitch:.4f} h {s2.h_deg:.4f}")
    tk, ta = kn.m3(KD)
    print(f"  M3 knuckle {np.round(tk, 5)} vs {KD['table2']['M3']}")
    print(f"  M3 subframe {np.round(ta, 5)} vs {KD['table2']['M3_subframe']}")
    hf = load_hardpoints(ROOT / "data" / "ulm019_front.yaml")
    m = build_corner([c for c in hf.corners.values() if c.side == "left"][0])
    p = solve_pose(m)
    cc = CompliantCorner(m, p.q, CompliantSpec(), spring_rate=61.29)
    Cw = cartesian_compliance(cc)
    print("ULM019 front corner (default assumed elements)")
    print(f"  Maxwell |C - C^T|/max {np.abs(Cw - Cw.T).max() / np.abs(Cw).max():.1e}; min eig / max "
          f"{np.linalg.eigvalsh(0.5 * (Cw + Cw.T)).min() / np.linalg.eigvalsh(0.5 * (Cw + Cw.T)).max():.1e}")
    for F in (10.0, 1000.0):
        ld = PatchLoad((0.0, -F, 0.0))
        dl, dn = cc.solve_linear(ld), cc.solve_nonlinear(ld)
        print(f"  Fy {F:g} N: toe linear {dl.toe_deg:.6e} nonlinear {dn.toe_deg:.6e} (rel "
              f"{abs(dn.toe_deg / dl.toe_deg - 1):.1e})")
    stiff = CompliantCorner(m, p.q, CompliantSpec().scaled(1e6), spring_rate=61.29)
    print(f"  rigid limit x1e6: toe {stiff.solve_linear(PatchLoad((0.0, -1000.0, 0.0))).toe_deg:.2e} deg/kN")
    con = cc.contributions(PatchLoad((0.0, -1000.0, 0.0)))
    print(f"  unit-load shares sum {sum(con.values()):.6f} vs toe {cc.solve_linear(PatchLoad((0.0, -1000.0, 0.0))).toe_deg:.6f}")


if __name__ == "__main__":
    main()
