"""Application layer for a future GUI: project file, channel registry, run API, results store and compare.

Nothing here prints. Every run returns a ``RunResult`` with a JSON round trip; see docs/build_notes_vehicle.md
("GUI integration guide").
"""
from suspkin.app.channels import REGISTRY, Channel, channels_markdown, lookup, unregistered
from suspkin.app.project import (SCHEMA_VERSION, Project, ProjectError, load_project, migrate, new_project,
                                 project_from_dict, validate_project)
from suspkin.app.results import (RESULT_KINDS, ARBRunResult, AxleRunResult, DiagnosticsRunResult, CancelToken, ComplianceRunResult, ClearanceRunResult, DesignRunResult, LoadsResult,
                                 RunResult, SweepRunResult, ToleranceResult, VehicleMotionResult, inputs_hash)
from suspkin.app.runs import (RUNNERS, ARBRequest, AxleRequest, DiagnosticsRequest, run_axle, run_diagnostics, ClearanceRequest, ComplianceRequest, run_arb, run_compliance, DesignRequest, LoadsRequest, SweepRequest, ToleranceRequest,
                              VehicleMotionRequest, project_vehicle, run_clearance, run_design, run_loads, run_sweep,
                              run_tolerance, run_vehicle_motion)
from suspkin.app.store import Comparison, ResultsStore, compare

__all__ = ["REGISTRY", "Channel", "channels_markdown", "lookup", "unregistered", "SCHEMA_VERSION", "Project",
           "ProjectError", "load_project", "migrate", "new_project", "project_from_dict", "validate_project",
           "RESULT_KINDS", "CancelToken", "ClearanceRunResult", "DesignRunResult", "LoadsResult", "RunResult",
           "SweepRunResult", "ToleranceResult", "VehicleMotionResult", "inputs_hash", "RUNNERS", "ClearanceRequest",
           "DesignRequest", "LoadsRequest", "SweepRequest", "ToleranceRequest", "VehicleMotionRequest",
           "project_vehicle", "run_clearance", "run_design", "run_loads", "run_sweep", "run_tolerance",
           "run_vehicle_motion", "Comparison", "ResultsStore", "compare", "ARBRunResult", "ComplianceRunResult",
           "ARBRequest", "ComplianceRequest", "run_arb", "run_compliance", "DiagnosticsRunResult", "AxleRunResult",
           "DiagnosticsRequest", "AxleRequest", "run_diagnostics", "run_axle"]
