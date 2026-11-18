"""Findings and the report of the setup checker (``suspkin.diagnostics``)."""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

SEVERITIES = ("info", "warning", "critical")
_RANK = {s: i for i, s in enumerate(SEVERITIES)}


@dataclass
class Finding:
    """One result of one check.

    ``id`` is the check id (``steering.bump_steer``); ``severity`` info / warning / critical; ``measured`` the value
    found (number or text) in ``unit``; ``threshold`` the limit it was compared with, as text (``[-4, 4] deg/m``);
    ``where`` the corner and pose (``{"corner": "FL", "pose": "bump +25 mm, rack 0"}``); ``why`` a plain-English
    explanation of why it matters; ``remedies`` the usual fixes, as options; ``reference`` the theory section."""

    id: str
    severity: str
    title: str
    measured: float | str | None = None
    unit: str = ""
    threshold: str = ""
    where: dict[str, str] = field(default_factory=dict)
    why: str = ""
    remedies: list[str] = field(default_factory=list)
    reference: str = ""
    data: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.severity not in SEVERITIES:
            raise ValueError(f"severity must be one of {SEVERITIES}")

    def to_dict(self) -> dict[str, Any]:
        """Plain dict (NaN as None) for JSON."""
        d = asdict(self)
        if isinstance(d["measured"], float) and not math.isfinite(d["measured"]):
            d["measured"] = None
        return d

    def measured_text(self) -> str:
        """Measured value formatted for a table."""
        m = self.measured
        if m is None:
            return "-"
        if isinstance(m, float):
            if not math.isfinite(m):
                return "n/a"
            return f"{m:.4g} {self.unit}".strip()
        return f"{m} {self.unit}".strip()


@dataclass
class Report:
    """Findings of a check run on one corner, axle or vehicle. ``evaluated`` lists the checks run (a check with no
    finding passed); ``skipped`` the checks not applicable, with the reason; ``meta`` the preset, travel and inputs."""

    subject: str
    findings: list[Finding] = field(default_factory=list)
    evaluated: list[str] = field(default_factory=list)
    skipped: dict[str, str] = field(default_factory=dict)
    meta: dict[str, Any] = field(default_factory=dict)

    def by_severity(self, severity: str) -> list[Finding]:
        return [f for f in self.findings if f.severity == severity]

    def ids(self, min_severity: str = "info") -> set[str]:
        """Check ids with a finding at or above ``min_severity``."""
        r = _RANK[min_severity]
        return {f.id for f in self.findings if _RANK[f.severity] >= r}

    @property
    def worst(self) -> str:
        """'ok' when nothing above info, else the worst severity."""
        if not self.findings:
            return "ok"
        w = max(self.findings, key=lambda f: _RANK[f.severity]).severity
        return "ok" if w == "info" else w

    def counts(self) -> dict[str, int]:
        return {s: len(self.by_severity(s)) for s in SEVERITIES}

    def sorted(self) -> list[Finding]:
        """Critical first, then warning, then info; stable within a severity."""
        return sorted(self.findings, key=lambda f: -_RANK[f.severity])

    def table(self, width: int = 110) -> str:
        """Plain-text findings table for the CLI."""
        rows = [("SEV", "CHECK", "WHERE", "MEASURED", "LIMIT", "FINDING")]
        for f in self.sorted():
            where = " ".join(v for v in (f.where.get("corner", ""), f.where.get("pose", "")) if v)
            rows.append((f.severity.upper(), f.id, where, f.measured_text(), f.threshold, f.title))
        w = [max(len(r[i]) for r in rows) for i in range(5)]
        lines = []
        for r in rows:
            head = "  ".join(r[i].ljust(w[i]) for i in range(5))
            lines.append(f"{head}  {r[5]}"[: max(width, len(head) + 20)])
        c = self.counts()
        lines.append("")
        lines.append(f"{self.subject}: {c['critical']} critical, {c['warning']} warning, {c['info']} info; "
                     f"{len(self.evaluated)} checks run, {len(self.skipped)} not applicable")
        if str(self.meta.get("preset_source", "")).startswith("default"):
            lines.append(f"thresholds: preset {self.meta.get('preset')} ({self.meta['preset_source']})")
        if self.meta.get("alignment"):
            lines.append(f"alignment: {self.meta['alignment']}")
        return "\n".join(lines)

    def to_markdown(self) -> str:
        """The report with the explanation and remedies of every finding."""
        c = self.counts()
        out = [f"# Setup check: {self.subject}", "",
               f"{c['critical']} critical, {c['warning']} warning, {c['info']} info. Preset: "
               f"{self.meta.get('preset', '-')}"
               + (f" ({self.meta['preset_source']})" if str(self.meta.get("preset_source", "")).startswith("default")
                  else "") + f". Checks run: {len(self.evaluated)}."
               + (f" Alignment: {self.meta['alignment']}." if self.meta.get("alignment") else ""), ""]
        for f in self.sorted():
            out += [f"## [{f.severity}] {f.title} (`{f.id}`)", "",
                    f"- Where: {f.where.get('corner', '-')} {f.where.get('pose', '')}".rstrip(),
                    f"- Measured: {f.measured_text()}; limit: {f.threshold or '-'}",
                    f"- Why it matters: {f.why}" if f.why else "",
                    "- Usual remedies:" if f.remedies else ""]
            out += [f"  - {r}" for r in f.remedies]
            out += [f"- Theory: {f.reference}" if f.reference else "", ""]
        if self.skipped:
            out += ["## Not applicable", ""] + [f"- `{k}`: {v}" for k, v in self.skipped.items()] + [""]
        return "\n".join(x for x in out if x is not None) + "\n"

    def to_dict(self) -> dict[str, Any]:
        return {"subject": self.subject, "worst": self.worst, "counts": self.counts(),
                "findings": [f.to_dict() for f in self.sorted()], "evaluated": list(self.evaluated),
                "skipped": dict(self.skipped), "meta": self.meta}

    def merge(self, other: "Report") -> None:
        """Append another report's findings (a vehicle report collects its corners)."""
        self.findings += other.findings
        self.evaluated += [e for e in other.evaluated if e not in self.evaluated]
        for k, v in other.skipped.items():
            self.skipped.setdefault(k, v)
