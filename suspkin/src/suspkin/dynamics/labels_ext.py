"""Human names of the vehicle-model extension keys (compliance, steering system, aero map, road and rig); merged into
``labels.LABELS``."""
from __future__ import annotations

EXT_LABELS: dict[str, tuple[str, str]] = {
    "compliance.enabled": ("Compliance", ""), "compliance.corners": ("Corner compliance", ""),
    "compliance.steering_system": ("Steering-system compliance", ""),
    "compliance.chassis_torsion_Nm_per_deg": ("Chassis torsional stiffness", "Nm/deg"),
    "compliance.steering.column_Nm_per_deg": ("Steering column stiffness", "Nm/deg"),
    "compliance.steering.rack_mount_N_per_mm": ("Rack mounting stiffness", "N/mm"),
    "steering.c_factor_mm_per_rev": ("C-factor", "mm/rev"), "steering.rack_friction_N": ("Rack friction", "N"),
    "steering.power_assist": ("Power assist", ""), "aero.map": ("Aero map", ""),
}
for _ax, _Ax in (("front", "Front"), ("rear", "Rear")):
    EXT_LABELS.update({
        f"compliance.{_ax}.rod_end_radial_N_per_mm": (f"{_Ax} rod ends, radial", "N/mm"),
        f"compliance.{_ax}.inboard_bearing_radial_N_per_mm": (f"{_Ax} inboard bearings, radial", "N/mm"),
        f"compliance.{_ax}.ball_joint_radial_N_per_mm": (f"{_Ax} ball joints, radial", "N/mm"),
        f"compliance.{_ax}.bracket_N_per_mm": (f"{_Ax} chassis brackets", "N/mm"),
        f"compliance.{_ax}.links": (f"{_Ax} per-link stiffnesses", "N/mm"),
        f"compliance.{_ax}.bushings": (f"{_Ax} bushes", "N/mm"),
    })

EXT_TRACK_NAMES = {"rig4": "4-post rig"}
