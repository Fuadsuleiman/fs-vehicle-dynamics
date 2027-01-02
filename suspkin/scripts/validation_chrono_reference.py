"""Generate the Project Chrono reference curves for the cross-tool verification (validation/chrono/*.csv).

STATUS: NOT YET RUN. In the build environment (2026-11-10) the real PyChrono was not available:
``pip install pychrono`` installs an unrelated MIT timing library (pychrono 1.1.0, "managing delays, scheduling
tasks", author striatp, 10 kB wheel, no ``pychrono.vehicle``); the real bindings (pychrono 10.0.0) are published only
on the ``projectchrono`` conda channel (about 535 MB plus CUDA/MKL/VSG dependencies), and installing conda tooling
was not permitted there. This script is written against the Chrono 9/10 Python API from the Chrono demos and is
expected to need small API adjustments on first use. It refuses to run against the impostor package.

Run (in an environment with the real bindings, e.g. ``conda install -c projectchrono pychrono``):

    python -I scripts/validation_chrono_reference.py CHRONO_DATA_DIR validation/chrono

CHRONO_DATA_DIR is a full Chrono ``data/`` directory of the same commit as validation/chrono/data (91f13f93): the
vehicle JSONs reference chassis, wheel, tyre, brake, driveline and steering files that are not copied here.

What it does, per template in validation.chrono.CASES (except SolidAxle, which is 1-DOF in rigid kinematics):
1. builds the generic vehicle from its JSON, fixes the chassis, removes nothing else;
2. mounts the tested axle in ``ChSuspensionTestRigPushrod`` (actuators on the spindles, no tyre contact), springs
   left in but the motion quasi-static (0.02 m/s, gravity off) so that inertia and damping forces are negligible;
3. drives both spindles from -60 to +60 mm (left and right in phase) at rack centre, then at rack +-20 mm;
4. logs the left spindle position and orientation and writes CSV columns ``validation.chrono.CURVE_COLUMNS``
   (travel from the rig's own reference, spindle position in the vehicle frame in mm, camber and toe from the
   spindle y axis through ``validation.chrono.spindle_angles``, the same post-processing suspkin's side uses).

Then fill validation/chrono/SOURCE.md (Chrono version, commit, date, this script's commit) and the tests in
tests/validation/test_chrono_crosscheck.py compare suspkin against the CSVs (tolerances 1e-3 deg, 1e-2 mm).
"""
from __future__ import annotations

import csv
import sys
from importlib import metadata
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

from validation.chrono import CASES, CURVE_COLUMNS, quaternion_y_axis, spindle_angles  # noqa: E402

TRAVEL_MM = [float(z) for z in range(-60, 61, 5)]
RACKS_MM = (0.0, -20.0, 20.0)


def real_pychrono() -> tuple[bool, str]:
    """True only for Project Chrono's bindings with the vehicle module (metadata and import both checked)."""
    try:
        md = metadata.metadata("pychrono")
    except metadata.PackageNotFoundError:
        return False, "pychrono is not installed"
    text = " ".join(str(md.get(k, "")) for k in ("Summary", "Home-page", "Author", "Author-email", "Project-URL"))
    if "delays" in text or "striatp" in text:
        return False, f"pychrono {md.get('Version')} is the unrelated PyPI timing library, not Project Chrono"
    try:
        import pychrono.vehicle  # noqa: F401
    except ImportError as exc:
        return False, f"pychrono.vehicle cannot be imported: {exc}"
    return True, f"pychrono {md.get('Version')}"


def run_template(template: str, data_dir: Path, out_dir: Path) -> Path:
    import pychrono as chrono
    import pychrono.vehicle as veh

    susp, veh_json, axle, _ = CASES[template]
    veh.SetDataPath(str(data_dir / "vehicle") + "/")
    vehicle = veh.WheeledVehicle(veh.GetDataFile("generic/vehicle/" + veh_json), chrono.ChContactMethod_NSC)
    vehicle.Initialize(chrono.ChCoordsysd())
    vehicle.GetSystem().SetGravitationalAcceleration(chrono.ChVector3d(0, 0, 0))
    rows = []
    for rack in RACKS_MM:
        rig = veh.ChSuspensionTestRigPushrod(vehicle, [axle], 0.07)
        driver = veh.ChSuspensionTestRigDriver()          # inputs set below each step (normalised by 0.07 m)
        rig.SetDriver(driver)
        rig.Initialize()
        t, dt, speed = 0.0, 1e-3, 0.02
        for z in TRAVEL_MM:
            target = z / 1000.0
            while True:
                cur = rig.GetWheelTravel(0, veh.LEFT)
                if abs(cur - target) < 1e-6:
                    break
                step = max(-speed * dt, min(speed * dt, target - cur))
                driver.SetDisplacement(0, (cur + step) / 0.07, (cur + step) / 0.07)
                driver.SetSteering(rack / 80.0)
                rig.Advance(dt)
                t += dt
            pos = rig.GetSpindlePos(0, veh.LEFT)
            q = rig.GetSpindleRot(0, veh.LEFT)
            cam, toe = spindle_angles(quaternion_y_axis(q.e0, q.e1, q.e2, q.e3))
            rows.append([z, rack, 1000 * pos.x, 1000 * pos.y, 1000 * pos.z, cam, toe])
    path = out_dir / f"{template}_heave.csv"
    with open(path, "w", newline="", encoding="utf-8") as fh:
        fh.write(f"# Project Chrono {template} reference, scripts/validation_chrono_reference.py\n")
        w = csv.writer(fh)
        w.writerow(CURVE_COLUMNS)
        w.writerows(rows)
    return path


def main(argv: list[str]) -> int:
    ok, why = real_pychrono()
    if not ok:
        print(f"Project Chrono reference curves NOT generated: {why}.")
        return 2
    if len(argv) != 3:
        print(__doc__)
        return 1
    data_dir, out_dir = Path(argv[1]), Path(argv[2])
    for template in CASES:
        if template == "SolidAxle":
            continue
        print(run_template(template, data_dir, out_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
