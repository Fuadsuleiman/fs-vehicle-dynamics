"""Setup checker: run a battery of checks on any corner, axle or vehicle and return findings (id, severity,
measured value and threshold, where, why it matters, usual remedies, theory reference).

``diagnose_path(path)`` takes a project, a hardpoint file or an axle file; ``diagnose_corner``, ``diagnose_file``,
``diagnose_vehicle`` and ``diagnose_axle`` take loaded objects. Thresholds come from the options library presets
(``fs``, ``club_race``, ``road``; ``suspkin/library/thresholds.yaml``) with the user's overrides. ``CHECKS`` lists every
check; docs/build_notes_general.md explains them.
"""
from suspkin.diagnostics.checks import CHECKS, Check, NotApplicable
from suspkin.diagnostics.findings import SEVERITIES, Finding, Report
from suspkin.diagnostics.run import diagnose_axle, diagnose_corner, diagnose_file, diagnose_path, diagnose_vehicle
from suspkin.diagnostics.thresholds import DEFAULT_PRESET, ThresholdError, Thresholds, load_thresholds

__all__ = ["CHECKS", "Check", "NotApplicable", "SEVERITIES", "Finding", "Report", "diagnose_axle", "diagnose_corner",
           "diagnose_file", "diagnose_path", "diagnose_vehicle", "DEFAULT_PRESET", "ThresholdError", "Thresholds",
           "load_thresholds"]
