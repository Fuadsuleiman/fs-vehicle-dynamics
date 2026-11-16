"""Hardpoint picking on a STEP assembly: the headless engine behind a click-to-pick GUI (``docs/cad_pick.md``).

The user picks every hardpoint; the software never assigns one on its own. A click lands on a triangle of the
viewing mesh, whose face ID names an exact B-rep face; ``snap`` then takes the coordinates from the face's exact
analytic surface (``BRepAdaptor_Surface``), never from the mesh, in the global frame of the STEP file (mm).

* ``load_assembly`` – XCAF read with global placements (``suspkin.cad.step.read_step``), stable face references,
  a viewing mesh with a face ID per triangle, named coordinate systems, the file's length unit;
* ``snap`` and ``midpoint`` / ``axis_axis`` / ``axis_plane`` / ``axis_point`` / ``turn`` – exact snaps, or a
  least-squares fit labelled as a fit;
* ``PickSession`` – the hardpoint checklist of a topology, assignments, the CAD-to-vehicle frame (never a silent
  default), validation with the existing import checks, export to the hardpoint YAML with provenance per point;
* ``save_picks`` / ``load_picks`` (``suspkin.picks/1``) and ``relocate`` – find every pick again in a revised STEP;
* ``detect`` (``suspkin.cad.pick.detect``) – automatic recognition: every hardpoint proposed from the exact faces,
  with confidence, evidence and alternatives, for the user to confirm (``docs/step_import.md``).

Needs OpenCascade (``pip install suspkin[cad]``).
"""
from suspkin.cad.pick.assembly import (Assembly, CoordinateSystem, FaceInfo, FaceRef, Instance, Mesh,
                                       load_assembly)
from suspkin.cad.pick.snap import (EXACT_MODES, FIT_MODES, MODES, SnapResult, axis_axis, axis_plane, axis_point,
                                   csys_point, midpoint, resnap, snap, turn, typed_point)
from suspkin.cad.pick.session import (FRAME_PRESETS, PICKS_SCHEMA, FrameSpec, FrameSuggestion, PickSession,
                                      load_picks, save_picks, suggest_frame)
from suspkin.cad.pick.relocate import relocate

__all__ = ["Assembly", "CoordinateSystem", "FaceInfo", "FaceRef", "Instance", "Mesh", "load_assembly",
           "EXACT_MODES", "FIT_MODES", "MODES", "SnapResult", "snap", "resnap", "midpoint", "axis_axis", "axis_plane",
           "axis_point", "turn", "csys_point", "typed_point", "FRAME_PRESETS", "PICKS_SCHEMA", "FrameSpec",
           "FrameSuggestion", "PickSession", "load_picks", "save_picks", "suggest_frame", "relocate"]
