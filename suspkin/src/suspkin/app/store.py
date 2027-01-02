"""Results store: run records saved as JSON in the project's results folder, listed and compared.

One file per run, ``<results_dir>/<created>_<kind>_<run_id>.json`` (the ``RunResult.to_dict`` record). The
GUI lists runs with ``ResultsStore.list()`` (cheap: reads the record headers), loads one with ``load(run_id)``
and compares two (for example before and after a design change) with ``compare(a, b)``: channel by channel,
the largest and RMS difference where the shapes agree, the channels only in one run, status changes and the
input differences (request fields and the SHA-256 of every input file).
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from suspkin.app.project import Project
from suspkin.app.results import RunResult, encode


@dataclass(frozen=True)
class RunSummary:
    """One line of a store listing."""

    run_id: str
    kind: str
    label: str
    created: str
    overall_status: str
    inputs_hash: str
    version: str
    path: str
    n_channels: int


@dataclass
class ChannelDiff:
    """Difference of one channel between run a and run b (b − a)."""

    name: str
    shape_a: tuple[int, ...]
    shape_b: tuple[int, ...]
    comparable: bool
    max_abs_diff: float = math.nan
    rms_diff: float = math.nan
    max_rel_diff: float = math.nan
    n_changed: int = 0
    n_nan_changed: int = 0
    mean_a: float = math.nan
    mean_b: float = math.nan


@dataclass
class Comparison:
    """``compare(a, b)``: per-channel differences, channels only in a / b, status changes and input changes."""

    run_a: str
    run_b: str
    kind_a: str
    kind_b: str
    same_inputs: bool
    channels: list[ChannelDiff] = field(default_factory=list)
    only_in_a: list[str] = field(default_factory=list)
    only_in_b: list[str] = field(default_factory=list)
    status_changes: list[tuple[int, str, str]] = field(default_factory=list)
    input_changes: list[tuple[str, Any, Any]] = field(default_factory=list)

    def changed(self, tol: float = 0.0) -> list[ChannelDiff]:
        """Channels whose largest difference exceeds ``tol`` (or whose shape or NaN pattern changed)."""
        return [c for c in self.channels if (not c.comparable) or c.n_nan_changed or c.max_abs_diff > tol]

    def to_dict(self) -> dict[str, Any]:
        return encode(asdict(self))

    def to_markdown(self, tol: float = 0.0, limit: int = 60) -> str:
        """A short report: input changes, then the changed channels sorted by largest difference."""
        out = [f"# Run comparison: {self.run_a} → {self.run_b}", "",
               f"kinds {self.kind_a} / {self.kind_b}; same inputs: {self.same_inputs}; "
               f"{len(self.channels)} common channels, {len(self.changed(tol))} changed (tol {tol:g}); "
               f"only in a: {len(self.only_in_a)}, only in b: {len(self.only_in_b)}; "
               f"status changes: {len(self.status_changes)}", ""]
        if self.input_changes:
            out += ["## Input changes", "", "| input | a | b |", "|---|---|---|"]
            out += [f"| {k} | {_short(a)} | {_short(b)} |" for k, a, b in self.input_changes]
            out.append("")
        ch = sorted(self.changed(tol), key=lambda c: -(c.max_abs_diff if math.isfinite(c.max_abs_diff) else math.inf))
        if ch:
            out += ["## Changed channels (b − a)", "",
                    "| channel | max |Δ| | RMS Δ | changed entries | mean a | mean b |", "|---|---|---|---|---|---|"]
            for c in ch[:limit]:
                if not c.comparable:
                    out.append(f"| {c.name} | shape {c.shape_a} → {c.shape_b} | | | {c.mean_a:.6g} | {c.mean_b:.6g} |")
                else:
                    out.append(f"| {c.name} | {c.max_abs_diff:.6g} | {c.rms_diff:.6g} | {c.n_changed} | "
                               f"{c.mean_a:.6g} | {c.mean_b:.6g} |")
            if len(ch) > limit:
                out.append(f"| … {len(ch) - limit} more | | | | | |")
        return "\n".join(out) + "\n"


def _short(x: Any) -> str:
    s = json.dumps(encode(x)) if not isinstance(x, str) else x
    return s if len(s) <= 60 else s[:57] + "…"


def _flatten(d: Any, prefix: str = "") -> dict[str, Any]:
    if isinstance(d, dict):
        out: dict[str, Any] = {}
        for k, v in d.items():
            out.update(_flatten(v, f"{prefix}{k}."))
        return out
    return {prefix[:-1]: d}


def _mean(a: np.ndarray) -> float:
    f = a[np.isfinite(a)] if a.dtype.kind in "fc" else a.astype(float)
    return float(np.mean(f)) if f.size else math.nan


def compare(a: RunResult, b: RunResult) -> Comparison:
    """Channel-by-channel difference b − a of two runs (any kinds; channels matched by name)."""
    cmp = Comparison(a.run_id, b.run_id, a.kind, b.kind, a.inputs_hash == b.inputs_hash)
    ka, kb = set(a.outputs), set(b.outputs)
    cmp.only_in_a, cmp.only_in_b = sorted(ka - kb), sorted(kb - ka)
    for k in sorted(ka & kb):
        x, y = np.asarray(a.outputs[k], float), np.asarray(b.outputs[k], float)
        d = ChannelDiff(k, tuple(x.shape), tuple(y.shape), x.shape == y.shape, mean_a=_mean(x), mean_b=_mean(y))
        if d.comparable:
            fx, fy = np.isfinite(x), np.isfinite(y)
            both = fx & fy
            d.n_nan_changed = int(np.sum(fx != fy))
            if both.any():
                diff = (y - x)[both]
                d.max_abs_diff = float(np.max(np.abs(diff)))
                d.rms_diff = float(np.sqrt(np.mean(diff ** 2)))
                scale = np.maximum(np.abs(x[both]), 1e-300)
                d.max_rel_diff = float(np.max(np.abs(diff) / scale))
                d.n_changed = int(np.sum(diff != 0.0))
            else:
                d.max_abs_diff = d.rms_diff = 0.0
        cmp.channels.append(d)
    for i, (sa, sb) in enumerate(zip(a.status, b.status)):
        if sa != sb:
            cmp.status_changes.append((i, sa, sb))
    fa, fb = _flatten(_hashable_inputs(a)), _flatten(_hashable_inputs(b))
    for k in sorted(set(fa) | set(fb)):
        if fa.get(k) != fb.get(k):
            cmp.input_changes.append((k, fa.get(k), fb.get(k)))
    return cmp


def _hashable_inputs(r: RunResult) -> dict[str, Any]:
    i = r.inputs
    return {"request": i.get("request", {}), "project": i.get("project", {}),
            "files": {k: v.get("sha256") if isinstance(v, dict) else v for k, v in i.get("files", {}).items()}}


def _safe(part: str) -> str:
    """A file-name component: letters, digits, '-' and '_' only (a loaded record's id, kind or time stamp
    cannot carry a path separator or '..' into the results folder)."""
    import re
    return re.sub(r"[^A-Za-z0-9_-]", "_", str(part)) or "_"


class ResultsStore:
    """Run records of a project folder (``Project.results_dir``), or of any folder."""

    def __init__(self, where: Project | str | Path) -> None:
        self.folder = Path(where.results_dir if isinstance(where, Project) else where)

    def save(self, result: RunResult) -> Path:
        """Write one run record (strict JSON) as ``<results_dir>/<created>_<kind>_<run_id>.json`` (an existing
        file of the same run is overwritten); returns its path. Name components are sanitised, so the record
        always lands inside the results folder."""
        self.folder.mkdir(parents=True, exist_ok=True)
        stamp = _safe(result.created.replace(":", "").replace("-", "").replace(".", ""))
        p = self.folder / f"{stamp}_{_safe(result.kind)}_{_safe(result.run_id)}.json"
        if p.resolve().parent != self.folder.resolve():          # never write outside the results folder
            raise ValueError(f"run record name {p.name!r} leaves the results folder")
        p.write_text(json.dumps(result.to_dict(), allow_nan=False), encoding="utf-8")
        return p

    def _files(self) -> list[Path]:
        return sorted(self.folder.glob("*.json")) if self.folder.is_dir() else []

    def list(self, kind: str | None = None) -> list[RunSummary]:
        """Every run record, oldest first (optionally of one kind)."""
        out = []
        for p in self._files():
            try:
                d = json.loads(p.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            if not isinstance(d, dict) or d.get("schema") != "suspkin.run/1" or (kind and d.get("kind") != kind):
                continue
            if not isinstance(d.get("run_id"), str) or not isinstance(d.get("kind"), str):
                continue                       # a damaged record is skipped, not a crash of the listing
            out.append(RunSummary(d["run_id"], d["kind"], d.get("label", ""), d.get("created", ""),
                                  d.get("overall_status", ""), d.get("inputs_hash", ""), d.get("version", ""), str(p),
                                  len(d.get("outputs", {}))))
        return sorted(out, key=lambda s: s.created)

    def path_of(self, run_id: str) -> Path:
        hits = [p for p in self._files() if p.stem.endswith(f"_{run_id}")]
        if not hits:
            hits = [Path(s.path) for s in self.list() if s.run_id.startswith(run_id)]
        if len(hits) != 1:
            raise KeyError(f"run '{run_id}': {'not found' if not hits else 'ambiguous'} in {self.folder}")
        return hits[0]

    def load(self, run_id: str) -> RunResult:
        """The run record with this id (or a unique id prefix)."""
        return RunResult.from_dict(json.loads(self.path_of(run_id).read_text(encoding="utf-8")))

    def compare(self, run_a: str, run_b: str) -> Comparison:
        return compare(self.load(run_a), self.load(run_b))
