"""Clearance checking (phase 3): link capsules, rod-end spheres, the rim inner envelope, an optional caliper box
and chassis geometry, attached to the solved pose, with analytic distance functions and a bump × steer sweep.

    from suspkin.clearance import clearance_sweep, load_envelope
    res = clearance_sweep("data/ulm019_front.yaml", load_envelope("envelope.yaml"))
    print(res.to_markdown()); res.to_csv("clearance.csv")
"""
from suspkin.clearance.check import (ClearanceResult, PairResult, clearance_output, clearance_sweep, pair_distances,
                                     plot_clearance)
from suspkin.clearance.geometry import (Box, Capsule, Distance, Mesh, Revolved, Sphere, capsule_box,
                                        capsule_capsule, capsule_mesh, capsule_revolved, capsule_sphere, distance)
from suspkin.clearance.scene import (DEFAULT_DIAMETERS, DEFAULT_RIM, DEFAULT_ROD_END, Envelope, EnvelopeError,
                                     build_scene, envelope_from_dict, load_envelope, rim_profile, upright_frame)

__all__ = ["Box", "Capsule", "ClearanceResult", "DEFAULT_DIAMETERS", "DEFAULT_RIM", "DEFAULT_ROD_END", "Distance",
           "Envelope", "EnvelopeError", "Mesh", "PairResult", "Revolved", "Sphere", "build_scene", "capsule_box",
           "capsule_capsule", "capsule_mesh", "capsule_revolved", "capsule_sphere", "clearance_output",
           "clearance_sweep", "distance", "envelope_from_dict", "load_envelope", "pair_distances", "plot_clearance",
           "rim_profile", "upright_frame"]
