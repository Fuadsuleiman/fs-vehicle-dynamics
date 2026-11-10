"""Run results for the application layer: one dataclass shape for every run kind, with a stable inputs hash,
numpy outputs, statuses, placards, timings and the suspkin version, and an exact JSON round trip.

JSON encoding (``to_dict``): numpy arrays become ``{"__ndarray__": [shape], "dtype": ..., "data": [...]}``
with NaN as null and ±inf as the strings "inf" / "-inf" (strict JSON that a browser's JSON.parse accepts);
floats are written by Python's repr, so ``from_dict(json.loads(json.dumps(r.to_dict())))`` equals ``r``.

Progress and cancellation: a run takes ``progress(fraction, message)`` (0 … 1, never printed) and a
``CancelToken``; the run checks the token whenever it reports progress and stops with status CANCELLED.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, ClassVar, Mapping

import numpy as np

from suspkin import __version__

#: overall run statuses (per-point statuses are the solver Status values)
RUN_OK, RUN_PARTIAL, RUN_FAILED, RUN_CANCELLED, RUN_INPUT_ERROR = "OK", "PARTIAL", "FAILED", "CANCELLED", \
    "INPUT_ERROR"
RESULT_SCHEMA = "suspkin.run/1"

ProgressCallback = Callable[[float, str], Any]


class CancelToken:
    """Cooperative cancellation: the GUI calls ``cancel()``; the run stops at its next progress report."""

    def __init__(self) -> None:
        self._flag = False

    def cancel(self) -> None:
        self._flag = True

    @property
    def cancelled(self) -> bool:
        return self._flag


class RunCancelled(Exception):
    """Raised inside a run when its token is cancelled (caught by the run function)."""


class Reporter:
    """Wraps a progress callback and a cancel token; ``hook(i, n, label)`` is the library-level hook."""

    def __init__(self, progress: ProgressCallback | None, cancel: CancelToken | None, lo: float = 0.0,
                 hi: float = 1.0) -> None:
        self.progress, self.cancel, self.lo, self.hi = progress, cancel, lo, hi

    def check(self) -> None:
        if self.cancel is not None and self.cancel.cancelled:
            raise RunCancelled()

    def report(self, fraction: float, message: str) -> None:
        self.check()
        if self.progress is not None:
            self.progress(self.lo + (self.hi - self.lo) * max(0.0, min(1.0, fraction)), message)

    def hook(self, i: int, n: int, label: str) -> None:
        self.report(i / max(n, 1), label)

    def sub(self, lo: float, hi: float) -> "Reporter":
        """A reporter for a sub-range of the progress bar."""
        span = self.hi - self.lo
        return Reporter(self.progress, self.cancel, self.lo + span * lo, self.lo + span * hi)


# ------------------------------------------------------------------------------------------------ json

def encode(x: Any) -> Any:
    """JSON-safe form of x (arrays, numpy scalars, NaN/inf, tuples, paths)."""
    if isinstance(x, np.ndarray):
        flat = [encode(float(v)) if x.dtype.kind in "fc" else encode(v.item()) for v in x.ravel()]
        return {"__ndarray__": list(x.shape), "dtype": str(x.dtype), "data": flat}
    if isinstance(x, (np.floating, float)):
        f = float(x)
        if math.isnan(f):
            return None
        if math.isinf(f):
            return "inf" if f > 0 else "-inf"
        return f
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    if isinstance(x, Mapping):
        return {str(k): encode(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [encode(v) for v in x]
    if isinstance(x, Path):
        return str(x)
    if hasattr(x, "value") and hasattr(x, "name") and x.__class__.__module__.startswith("suspkin"):
        return x.value                       # enums (Status)
    return x


def decode(x: Any) -> Any:
    """Inverse of ``encode`` for arrays; other values are returned as stored."""
    if isinstance(x, Mapping) and "__ndarray__" in x:
        dt = np.dtype(x["dtype"])
        if dt.kind in "fc":
            vals = [math.nan if v is None else (math.inf if v == "inf" else (-math.inf if v == "-inf" else v))
                    for v in x["data"]]
            return np.array(vals, dtype=dt).reshape(x["__ndarray__"])
        return np.array(x["data"], dtype=dt).reshape(x["__ndarray__"])
    if isinstance(x, Mapping):
        return {k: decode(v) for k, v in x.items()}
    if isinstance(x, list):
        return [decode(v) for v in x]
    return x


def canonical_json(x: Any) -> str:
    """Key-sorted compact JSON of the encoded value (the hashed form)."""
    return json.dumps(encode(x), sort_keys=True, separators=(",", ":"), allow_nan=False)


def _numeric_normal(x: Any) -> Any:
    """Numbers in one form for hashing: an int and the equal float, and −0.0 and 0.0, hash alike (a GUI spin box
    may send 0 or 0.0 for the same request)."""
    if isinstance(x, bool) or x is None or isinstance(x, str):
        return x
    if isinstance(x, (int, float)):
        f = float(x)
        return 0.0 if f == 0.0 else f
    if isinstance(x, Mapping):
        return {k: _numeric_normal(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_numeric_normal(v) for v in x]
    return x


def inputs_hash(inputs: Mapping[str, Any]) -> str:
    """SHA-256 of the canonical JSON of the inputs (request, referenced file contents' hashes, project id):
    keys sorted, floats by repr, ints and equal floats (and ±0.0) treated as the same number."""
    return hashlib.sha256(json.dumps(_numeric_normal(encode(inputs)), sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def file_sha256(path: str | Path) -> str:
    """SHA-256 of a file's bytes (inputs hash ingredient)."""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ------------------------------------------------------------------------------------------------ results

@dataclass
class RunResult:
    """Common result of every run kind.

    ``inputs`` the echoed request and the referenced files (path and SHA-256); ``inputs_hash`` SHA-256 of
    ``inputs`` (stable: same inputs, same hash, on any machine); ``outputs`` channel -> numpy array (names in
    the channel registry, ``suspkin.app.channels``); ``axes`` grid coordinates of the array dimensions;
    ``dims`` the dimension names of each output; ``labels`` categorical coordinates (corner ids, case names,
    variables); ``status`` the per-point solver status (flattened in output order) and ``overall_status``
    OK / PARTIAL / FAILED / CANCELLED / INPUT_ERROR; ``placards`` per point (s11 codes); ``timings`` seconds;
    ``version`` the suspkin version; ``meta`` free-form assumptions and summaries.
    """

    kind: ClassVar[str] = "run"
    inputs: dict[str, Any] = field(default_factory=dict)
    inputs_hash: str = ""
    outputs: dict[str, np.ndarray] = field(default_factory=dict)
    axes: dict[str, list[float]] = field(default_factory=dict)
    dims: dict[str, list[str]] = field(default_factory=dict)
    labels: dict[str, list[str]] = field(default_factory=dict)
    status: list[str] = field(default_factory=list)
    overall_status: str = RUN_OK
    placards: list[str] = field(default_factory=list)
    timings: dict[str, float] = field(default_factory=dict)
    version: str = __version__
    created: str = ""
    run_id: str = ""
    label: str = ""
    message: str = ""
    meta: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not self.created:
            self.created = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
        if not self.run_id:
            self.run_id = uuid.uuid4().hex[:12]

    def to_dict(self) -> dict[str, Any]:
        """Strict-JSON dictionary (``json.dumps(..., allow_nan=False)`` works)."""
        return {"schema": RESULT_SCHEMA, "kind": self.kind, "inputs": encode(self.inputs),
                "inputs_hash": self.inputs_hash, "outputs": encode(self.outputs), "axes": encode(self.axes),
                "dims": self.dims, "labels": self.labels, "status": list(self.status),
                "overall_status": self.overall_status, "placards": list(self.placards),
                "timings": encode(self.timings), "version": self.version, "created": self.created,
                "run_id": self.run_id, "label": self.label, "message": self.message, "meta": encode(self.meta)}

    @classmethod
    def from_dict(cls, d: Mapping[str, Any]) -> "RunResult":
        """Rebuild a result (the subclass named by ``kind``)."""
        if d.get("schema") != RESULT_SCHEMA:
            raise ValueError(f"not a suspkin run record (schema {d.get('schema')!r})")
        klass = RESULT_KINDS.get(str(d.get("kind")), RunResult)
        return klass(inputs=decode(d["inputs"]), inputs_hash=d["inputs_hash"],
                     outputs={k: decode(v) for k, v in d["outputs"].items()},
                     axes=decode(d.get("axes", {})), dims=dict(d.get("dims", {})), labels=dict(d.get("labels", {})),
                     status=list(d.get("status", [])), overall_status=d.get("overall_status", RUN_OK),
                     placards=list(d.get("placards", [])), timings=decode(d.get("timings", {})),
                     version=d.get("version", ""), created=d.get("created", ""), run_id=d.get("run_id", ""),
                     label=d.get("label", ""), message=d.get("message", ""), meta=decode(d.get("meta", {})))

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), allow_nan=False)

    @classmethod
    def from_json(cls, s: str) -> "RunResult":
        return cls.from_dict(json.loads(s))

    def channels(self) -> list[str]:
        return list(self.outputs)

    def equals(self, other: "RunResult") -> bool:
        """Field-by-field equality (arrays compared with NaN == NaN)."""
        if type(self) is not type(other):
            return False
        a, b = self.to_dict(), other.to_dict()
        return canonical_json(a) == canonical_json(b)


class SweepRunResult(RunResult):
    kind = "sweep"


class VehicleMotionResult(RunResult):
    kind = "vehicle_motion"


class LoadsResult(RunResult):
    kind = "loads"


class DesignRunResult(RunResult):
    kind = "design"


class ToleranceResult(RunResult):
    kind = "tolerance"


class ClearanceRunResult(RunResult):
    kind = "clearance"


class ARBRunResult(RunResult):
    kind = "arb"


class ComplianceRunResult(RunResult):
    kind = "compliance"


class DiagnosticsRunResult(RunResult):
    kind = "diagnostics"


class AxleRunResult(RunResult):
    kind = "axle"


RESULT_KINDS: dict[str, type[RunResult]] = {c.kind: c for c in (DiagnosticsRunResult, AxleRunResult, ARBRunResult,
                                                                ComplianceRunResult, SweepRunResult,
                                                                VehicleMotionResult, LoadsResult,
                                                                DesignRunResult, ToleranceResult,
                                                                ClearanceRunResult)}


class Timer:
    """Named wall-clock timings (seconds) for ``RunResult.timings``."""

    def __init__(self) -> None:
        self.t0 = time.perf_counter()
        self.last = self.t0
        self.out: dict[str, float] = {}

    def lap(self, name: str) -> None:
        now = time.perf_counter()
        self.out[name] = self.out.get(name, 0.0) + now - self.last
        self.last = now

    def done(self) -> dict[str, float]:
        self.out["total_s"] = time.perf_counter() - self.t0
        return dict(self.out)
