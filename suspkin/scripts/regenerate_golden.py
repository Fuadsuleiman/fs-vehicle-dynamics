"""Regenerate the golden files in tests/golden/ (s12 "Golden-file regression tests").

Golden files change only through this command, in a commit of their own that states the reason; an
unexplained golden-file change is a bug until proven otherwise (s12 rule 4).

    python scripts/regenerate_golden.py            # from suspkin/

Cases (s12 rule 1, at the edges of the limits of operation):
    ulm019_front_heave.csv    bump -30..30 step 5, rack 0
    ulm019_front_steer.csv    rack -25..25 step 5 at bump 0, and the heave-steer box corners (±30 mm, ±25 mm)
    ulm019_rear_heave.csv     bump -30..30 step 5
    ulm019_front_roll.csv / ulm019_rear_roll.csv   suspension roll -3..3 deg step 1 (axle outputs)
    blundell_heave.csv        Blundell §4.10 corner, bump -60..90 step 15
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from suspkin import __version__  # noqa: E402
from suspkin.model import build_corner, load_hardpoints  # noqa: E402
from suspkin.outputs.axle import roll_state  # noqa: E402
from suspkin.status import Status  # noqa: E402
from suspkin.sweeps import SweepTable, sweep  # noqa: E402

GOLD = ROOT / "tests" / "golden"
FRONT, REAR = ROOT / "data" / "ulm019_front.yaml", ROOT / "data" / "ulm019_rear.yaml"
BLUNDELL = ROOT / "data" / "reference" / "blundell_4_10_front_left.yaml"
ROLL_COLS = ("phi_deg", "z_mm", "camber_left_deg", "camber_right_deg", "ground_camber_left_deg",
             "ground_camber_right_deg", "toe_left_deg", "toe_right_deg", "steer_mean_deg", "roll_camber_left",
             "roll_camber_right", "roll_camber_ground_left", "roll_camber_ground_right", "roll_toe_left",
             "roll_toe_right", "roll_steer")


def _rel(p: Path) -> str:
    return str(p.relative_to(ROOT))


def roll_table(path: Path, corner: str) -> SweepTable:
    """Axle roll outputs over φ_S = −3…3° (s02 roll camber and roll steer, KRC in roll)."""
    m = build_corner(load_hardpoints(path).corners[corner])
    cols: dict[str, list[float]] = {k: [] for k in ROLL_COLS + ("krc_y_mm", "krc_z_mm")}
    st, pl = [], []
    for phi in np.arange(-3.0, 3.0 + 1e-9, 1.0):
        r = roll_state(m, float(phi))
        for k in ROLL_COLS:
            cols[k].append(getattr(r, k))
        cols["krc_y_mm"].append(r.krc.y if r.krc else float("nan"))
        cols["krc_z_mm"].append(r.krc.z if r.krc else float("nan"))
        st.append(r.status)
        pl.append("")
    units = {k: ("deg/deg" if k.startswith("roll_") else "mm" if k.endswith("_mm") else "deg") for k in cols}
    return SweepTable({k: np.array(v) for k, v in cols.items()}, st, pl,
                      {"tool": f"suspkin {__version__}", "input": _rel(path), "case": "roll -3..3 deg"}, units)


def cases() -> dict[str, SweepTable]:
    """Every golden case, computed now."""
    out = {
        "ulm019_front_heave": sweep(FRONT, bump=(-30, 30, 5)),
        "ulm019_rear_heave": sweep(REAR, bump=(-30, 30, 5)),
        "blundell_heave": sweep(BLUNDELL, bump=(-60, 90, 15)),
        "ulm019_front_roll": roll_table(FRONT, "FL"),
        "ulm019_rear_roll": roll_table(REAR, "RL"),
    }
    lock = sweep(FRONT, bump=(0, 0, 1), steer=(-25, 25, 5))
    box = sweep(FRONT, bump=(-30, 30, 60), steer=(-25, 25, 50))
    out["ulm019_front_steer"] = SweepTable(
        {k: np.concatenate([lock.columns[k], box.columns[k]]) for k in lock.columns},
        lock.status + box.status, lock.placards + box.placards, dict(lock.meta, steer="lock-to-lock + box corners"))
    for t in out.values():
        if "input" in t.meta:
            t.meta["input"] = _rel(Path(t.meta["input"])) if Path(t.meta["input"]).is_absolute() else t.meta["input"]
    return out


def main() -> None:
    GOLD.mkdir(parents=True, exist_ok=True)
    for name, t in cases().items():
        t.to_csv(GOLD / f"{name}.csv")
        bad = sum(s is not Status.OK for s in t.status)
        print(f"{name}: {len(t)} rows, {bad} not OK")


if __name__ == "__main__":
    main()
