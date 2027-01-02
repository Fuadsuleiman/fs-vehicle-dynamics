"""The app's hardpoint workbook routes (File, New hardpoint workbook… and File, Import hardpoint workbook…):

====================================  ===========================================================================
GET  /api/workbook/options            the choices of the New dialog (topologies, spring paths, steering, units, axes)
POST /api/workbook/template           ``{path, front, rear, units, forward, up, mirror, origin, overwrite}``: write
                                      the template (``io.workbook.template``)
POST /api/workbook/load               ``{path}``: read a filled workbook, or the team's old sheet (told apart)
POST /api/workbook/reload             read the same file again (after fixing it in Excel), the skips kept
GET  /api/workbook/state              the rows of every corner (found, missing, assumed, skipped), the summary
POST /api/workbook/skip               ``{corner, key, undo}``: "Skip: not designed yet", as in the STEP import
POST /api/workbook/validate           the checks: the workbook's, the loader's, the assembly over bump and steer
POST /api/workbook/export             ``{path, overwrite}``: write the hardpoint files and the project, open the car
POST /api/workbook/close              forget the workbook
====================================  ===========================================================================

The check-and-save step is the STEP import's step 4 (``server.step_import``): every problem is an issue with its
words, a fix and a Go to (``goto``: the step, the corner and the point), plus the workbook cell it is in; what was
skipped or assumed is one line; the corners must assemble and move through bump and steer (``_kinematic_check``,
with ``cad.pick.culprit`` naming the likely point when they do not). Skipping follows the STEP import: a missing tie
rod or toe link is assumed for zero bump steer (both corners of the axle), a missing damper on a rocker is left out,
a right-side point (an asymmetric workbook) makes that side the mirror of the left.
"""
from __future__ import annotations

import copy
import os
import shutil
import tempfile
import threading
from pathlib import Path
from typing import Any, Mapping

from suspkin.io.workbook import spec as S

STEPS = {"workbook": 1, "points": 2, "check": 3}


class WorkbookImportError(ValueError):
    """A request the workbook import cannot serve (the message is for the user)."""


def options() -> dict[str, Any]:
    """The New hardpoint workbook dialog's choices."""
    return {"topologies": [{"value": t, "label": S.TOPOLOGY_TITLE[t], "pictures": t == "double_wishbone",
                            "axle": t in S.AXLE_TYPES} for t in S.CORNER_TYPES + S.AXLE_TYPES],
            "layouts": [{"value": k, "label": v} for k, v in S.LAYOUT_LABEL.items()],
            "steering": [{"value": v, "label": lab} for lab, v in S.STEERING_CHOICES],
            "variants": list(S.MULTILINK_LAYOUTS), "units": list(S.UNIT_CHOICES), "axes": list(S.AXIS_CODES),
            "defaults": {"front": {"topology": "double_wishbone", "layout": "pushrod:lower_wishbone",
                                   "steering": "rack"},
                         "rear": {"topology": "double_wishbone", "layout": "pushrod:lower_wishbone",
                                  "steering": "fixed_toe_link"},
                         "units": "mm", "forward": "+X", "up": "+Z", "mirror": True}}


def write_template(body: Mapping[str, Any]) -> dict[str, Any]:
    """``POST /api/workbook/template``."""
    from suspkin.app.saving import SaveError, _refuse_bundled
    from suspkin.io.workbook.template import write_workbook
    p = _full(body.get("path"), "the workbook's path (.xlsx)")
    if p.suffix.lower() != ".xlsx":
        p = p.with_suffix(".xlsx")
    try:
        _refuse_bundled([p])
    except SaveError as exc:
        raise WorkbookImportError(str(exc)) from None
    if p.exists() and not body.get("overwrite"):
        raise WorkbookImportError(f"already exist: {p}. Replace it?")
    opts = {}
    for ax in S.AXLES:
        b = body.get(ax) or {}
        if not isinstance(b, Mapping):
            raise WorkbookImportError(f"{ax} must be a mapping of the axle's options")
        d = options()["defaults"][ax]
        try:
            opts[ax] = S.options_from_layout(str(b.get("layout", d["layout"])), str(b.get("steering", d["steering"])),
                                             str(b.get("topology", d["topology"])), b.get("variant"), b.get("damper"))
        except ValueError as exc:
            raise WorkbookImportError(f"{ax}: {exc}") from None
    origin = body.get("origin", [0.0, 0.0, 0.0])
    try:
        origin = [float(v) for v in origin]
        if len(origin) != 3:
            raise ValueError
    except (TypeError, ValueError):
        raise WorkbookImportError("origin must be three numbers (suspkin's origin in the CAD's coordinates)") from None
    try:
        out = write_workbook(p, opts["front"], opts["rear"], str(body.get("units", "mm")),
                             str(body.get("forward", "+X")), str(body.get("up", "+Z")), bool(body.get("mirror", True)),
                             origin)
    except (ValueError, OSError) as exc:
        raise WorkbookImportError(str(exc)) from None
    return {"path": str(out), "front": opts["front"].describe(), "rear": opts["rear"].describe()}


def _full(p: Any, what: str) -> Path:
    if not isinstance(p, str) or not p.strip():
        raise WorkbookImportError(f"give {what}")
    q = Path(p.strip()).expanduser()
    if not q.is_absolute():
        raise WorkbookImportError(f"give the full path of the file, not '{p.strip()}'")
    return q


class WorkbookImport:
    """One workbook being imported (one per server)."""

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.reset()

    def reset(self) -> None:
        self.path: str | None = None
        self.kind: str | None = None
        self.data: Any = None
        self.report: Any = None
        self.team: Any = None                   # the team sheet's ImportReport
        self.skip: dict[str, set[str]] = {"steering": set(), "damper": set(), "right": set()}
        self.validation: dict[str, Any] | None = None

    # ------------------------------------------------------------------------------------------- reading
    def load(self, path: Any) -> dict[str, Any]:
        from suspkin.io.workbook.reader import FORMAT_TEAM, WorkbookError, detect_format, read_workbook
        p = _full(path, "the workbook's path (.xlsx)")
        try:
            kind = detect_format(p)
            if kind == FORMAT_TEAM:
                from suspkin.io.xlsx_import import read_suspension_sheet, sheet_to_documents
                team = sheet_to_documents(read_suspension_sheet(p))
                data = None
            else:
                data = read_workbook(p)
                team = None
        except (WorkbookError, KeyError, OSError) as exc:
            raise WorkbookImportError(str(exc).strip("'\"")) from None
        if self.path != str(p):
            self.skip = {"steering": set(), "damper": set(), "right": set()}
        self.path, self.kind, self.data, self.team = str(p), kind, data, team
        self._convert()
        return self.state()

    def reload(self) -> dict[str, Any]:
        if self.path is None:
            raise WorkbookImportError("no workbook is read: open one first")
        return self.load(self.path)

    def _convert(self) -> None:
        from suspkin.io.workbook.reader import workbook_to_documents
        self.validation = None
        if self.data is not None:
            self.report = workbook_to_documents(self.data, self.skip)

    def _need(self) -> None:
        if self.path is None:
            raise WorkbookImportError("no workbook is read: open one first")

    # ------------------------------------------------------------------------------------------- rows
    def _rows(self) -> dict[str, Any]:
        """Per corner: its rows {key, name, what, status, how, cell, note, skip, reason, point (vehicle mm)}."""
        if self.kind == "team":
            return self._team_rows()
        rep, data = self.report, self.data
        out: dict[str, Any] = {}
        errs: dict[tuple[str, str], str] = {}
        for p in rep.errors:
            if p.corner and p.key:
                errs.setdefault((p.corner, p.key), p.text + (f". {p.fix}" if p.fix else ""))
        mirror = str((data.setup.get("mirror") or ("Yes",))[0] or "").strip().lower() == "yes"
        for ax in S.AXLES:
            o = rep.options.get(ax) or data.generated[ax]
            if o.is_axle:
                continue
            assumed = self._assumed(ax)
            for cid in (S.LEFT_OF[ax], S.RIGHT_OF[ax]):
                right = cid == S.RIGHT_OF[ax]
                sheet = data.sheets.get(cid, {})
                mirrored = right and (mirror or ax in self.skip["right"])
                rows = []
                for k in S.corner_keys(o):
                    need = S.needed(k, o)
                    pc = sheet.get(k)
                    typed = pc is not None and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                                   for v in pc.raw)
                    r = {"key": k, "description": S.plain_name(k, o), "what": S.where_to_measure(k, o),
                         "cell": f"{cid}!E{pc.row}:G{pc.row}" if pc else "", "note": pc.note if pc else "",
                         "alias": "", "source": "", "how": None, "reason": "", "point": None, "vehicle": None,
                         "confidence": None, "skip": self.skip_kind(cid, k, o, mirror)}
                    steer_skip = ax in self.skip["steering"] and k in ("TRO", "TRI") and not typed and \
                        o.topology == "double_wishbone" and not mirrored
                    if (cid, k) in errs:
                        r.update(status="missing", reason=errs[(cid, k)])
                    elif k in assumed.get(cid, ()) or steer_skip:
                        r.update(status="confirmed", source="typed", how="assumed",
                                 reason="" if k in assumed.get(cid, ()) else "assumed once the other points are given")
                    elif typed and (need != "no" or mirrored):
                        r.update(status="confirmed", source="typed", how="file",
                                 note=pc.note or "from the workbook")
                    elif mirrored:
                        r.update(status="skipped", how="mirror", reason="mirrored from the left")
                    elif ax in self.skip["damper"] and k in ("RD", "DC"):
                        r.update(status="skipped", reason="the damper is left out (not designed yet)")
                    elif need == "yes":
                        r.update(status="missing", reason="not in the workbook: type it in "
                                                          f"{r['cell'].split(':')[0] or cid}")
                    else:
                        continue
                    pm = (rep.points_mm.get(cid) or {}).get(k)
                    if pm is None and typed and self.data is not None and rep.frame:
                        import numpy as np
                        fr = rep.frame
                        q = fr["scale"] * (np.asarray(fr["R"]) @ (np.asarray(pc.raw, float) - np.asarray(fr["origin"])))
                        pm = q
                    r["vehicle"] = None if pm is None else [float(v) for v in pm]
                    rows.append(r)
                out[cid] = {"axle": ax, "side": "right" if right else "left", "exported": not mirrored,
                            "mirrored": mirrored, "rows": rows}
        return out

    def _assumed(self, ax: str) -> dict[str, list[str]]:
        doc = (self.report.documents or {}).get(ax) if self.report else None
        out: dict[str, list[str]] = {}
        for blk in (doc or {}).get("corners", []):
            a = (blk.get("provenance") or {}).get("assumed") or {}
            if a.get("steering"):
                out[blk["id"]] = list(a["steering"])
        return out

    def _team_rows(self) -> dict[str, Any]:
        from suspkin.model.hardpoints import load_hardpoints_dict
        out = {}
        for ax, doc in (self.team.documents or {}).items():
            try:
                hf = load_hardpoints_dict(copy.deepcopy(doc), doc["name"])
            except ValueError:
                continue
            c = next(c for c in hf.corners.values() if not c.mirrored)
            prov = (doc["corners"][0].get("provenance") or {}).get("points") or {}
            rows = [{"key": k, "description": S.PLAIN_NAMES.get(k, (k, ""))[0], "what": "", "status": "confirmed",
                     "source": "typed", "how": "file", "cell": f"Hardpoints row {prov.get(k, {}).get('sheet_id', '')}",
                     "note": prov.get(k, {}).get("source", ""), "alias": "", "reason": "", "skip": None,
                     "vehicle": [float(v) for v in p], "point": None, "confidence": None}
                    for k, p in c.points.items()]
            out[S.LEFT_OF[ax]] = {"axle": ax, "side": "left", "exported": True, "mirrored": False, "rows": rows}
        return out

    def skip_kind(self, corner: str, key: str, o: S.AxleOptions | None = None,
                  mirror: bool | None = None) -> str | None:
        """What "Skip: not designed yet" does for a row (the STEP import's ``skip_kind``): 'steering', 'damper',
        'symmetry' or None."""
        if self.kind != "suspkin":
            return None
        ax = S.CORNER_AXLE.get(corner)
        if ax is None:
            return None
        o = o or (self.report.options.get(ax) if self.report else None) or self.data.generated[ax]
        if o.topology != "double_wishbone":
            return None
        if mirror is None:
            mirror = str((self.data.setup.get("mirror") or ("Yes",))[0] or "").strip().lower() == "yes"
        if key in ("TRO", "TRI"):
            return "steering"
        if corner == S.RIGHT_OF[ax] and not mirror:
            return "symmetry"
        if key in ("RD", "DC") and o.rod != "none":
            return "damper"
        return None

    def skip_row(self, corner: Any, key: Any, undo: bool = False) -> dict[str, Any]:
        """Skip (or put back) a row: as the STEP import's skip, recorded and said in step 3's assumed line."""
        self._need()
        if not isinstance(corner, str) or corner not in S.CORNERS or not isinstance(key, str):
            raise WorkbookImportError("give the corner (FL, FR, RL, RR) and the point")
        kind = self.skip_kind(corner, key)
        if kind is None:
            raise WorkbookImportError(f"{corner} {key} cannot be skipped: the corner does not move without it. Type it "
                                      "in the workbook and read it again")
        ax = S.CORNER_AXLE[corner]
        group = {"steering": "steering", "damper": "damper", "symmetry": "right"}[kind]
        if undo:
            self.skip[group].discard(ax)
        else:
            self.skip[group].add(ax)
        self._convert()
        st = self.state()
        st["message"] = (f"{corner} {key} put back" if undo else
                         {"steering": f"the {ax} steering is assumed (not designed yet)",
                          "damper": f"the {ax} damper is left out (not designed yet)",
                          "symmetry": f"{S.RIGHT_OF[ax]} mirrors {S.LEFT_OF[ax]}"}[kind])
        return st

    # ------------------------------------------------------------------------------------------- state
    def state(self) -> dict[str, Any]:
        if self.path is None:
            return {"loaded": False}
        corners = self._rows()
        summ = {"found": 0, "missing": 0, "skipped": 0, "assumed": 0}
        for cs in corners.values():
            for r in cs["rows"]:
                if r["status"] == "confirmed":
                    summ["assumed" if r["how"] == "assumed" else "found"] += 1
                elif r["status"] == "missing":
                    summ["missing"] += 1
                elif r.get("how") != "mirror":
                    summ["skipped"] += 1
        topo = {}
        problems = []
        car = Path(self.path).stem
        if self.kind == "suspkin":
            rep = self.report
            for ax in S.AXLES:
                o = rep.options.get(ax) or self.data.generated[ax]
                topo[ax] = o.block()
            problems = [self._issue(p) for p in rep.problems]
            name = (self.data.setup.get("car_name") or (None,))[0]
            car = str(name).strip() if name not in (None, "") else car
        else:
            for ax, doc in (self.team.documents or {}).items():
                topo[ax] = doc["corners"][0]["topology"]
            problems = [{"severity": "error", "axle": None, "text": i.message, "fix": "Fix the team sheet and read it "
                         "again", "goto": {"step": 1, "corner": None, "key": None}, "cell": ""}
                        for i in self.team.issues]
            problems += [{"severity": "warning", "axle": None, "text": w, "fix": "Only a note.",
                          "goto": {"step": 1, "corner": None, "key": None}, "cell": ""} for w in self.team.warnings]
        return {"loaded": True, "path": self.path, "kind": self.kind, "car": car, "topology": topo,
                "corners": corners, "summary": summ, "problems": problems, "skipped": self._skipped(),
                "generated": ({ax: S.options_meta(o) for ax, o in self.data.generated.items()}
                              if self.data is not None else None),
                "setup": self._setup_summary(), "validation": self.validation}

    def _setup_summary(self) -> list[dict[str, Any]]:
        if self.data is None:
            return []
        out = []
        for k in ("car_name", "units", "forward", "up", "origin_text", "mirror", "front.loaded_radius",
                  "rear.loaded_radius"):
            v, cell = self.data.setup.get(k, (None, ""))
            out.append({"key": k, "value": v, "cell": f"Setup!{cell}" if cell else ""})
        return out

    def _skipped(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if self.report is None:
            return out
        for t in self.report.assumed:
            ax = "front" if "front" in t.split()[:3] or t.startswith("FR") else "rear"
            out.setdefault(ax, []).append(t)
        return out

    def _issue(self, p: Any) -> dict[str, Any]:
        """A reader problem as a step 3 issue: words, the fix (with the cell) and a Go to."""
        ax = S.CORNER_AXLE.get(p.corner or "") if p.corner else None
        step = STEPS["points"] if p.corner in S.CORNERS and p.key else STEPS["workbook"]
        where = f"In the workbook: {p.where}. " if p.where else ""
        return {"severity": p.severity, "axle": ax, "text": p.text, "fix": where + (p.fix or ""),
                "goto": {"step": step, "corner": p.corner if p.corner in S.CORNERS else None,
                         "key": p.key if p.corner in S.CORNERS else None}, "cell": p.where}

    # ------------------------------------------------------------------------------------------- checks
    def documents(self) -> dict[str, dict[str, Any]]:
        if self.kind == "team":
            return dict(self.team.documents or {})
        return dict(self.report.documents or {})

    def validate(self) -> dict[str, Any]:
        """Step 3's checks: the workbook's own (cells), the loader's, then each corner assembled and moved through
        bump and steer, its likely culprit named when it does not."""
        self._need()
        from suspkin.model.hardpoints import HardpointError, load_hardpoints_dict
        from suspkin.server.step_import import _kinematic_check
        out: dict[str, Any] = {"axles": {}, "errors": [], "warnings": [], "issues": [], "ok": False}
        st = self.state()
        for i in st["problems"]:
            out["issues"].append(i)
            out["errors" if i["severity"] == "error" else "warnings"].append(
                f"{i['axle']}: {i['text']}" if i["axle"] else i["text"])
        docs = self.documents()
        if not out["errors"]:
            for ax in S.AXLES:
                if ax not in docs:
                    self._add(out, "error", ax, f"the {ax} axle was not imported", "Check its sheets", 1, None, None)
        for ax, doc in docs.items():
            if doc.get("schema") == "suspkin.axle/1":
                out["axles"][ax] = {"kinematics": None}
                continue
            try:
                hf = load_hardpoints_dict(copy.deepcopy(doc), doc["name"])
            except HardpointError as exc:
                self._add(out, "error", ax, str(exc), "Check the points of this axle", 2, S.LEFT_OF[ax], None)
                continue
            a: dict[str, Any] = {}
            for hp in hf.corners.values():
                if hp.mirrored and any(b.get("symmetric_partner") == hp.corner_id for b in doc["corners"]):
                    continue
                kin = _kinematic_check(hf, hp)
                a.setdefault("kinematics", kin)
                f = kin["failing"]
                if f["bump"] or f["rack"] or f["design"]:
                    prob = self._culprit(hp.corner_id, hp, kin)
                    sev = "error" if f["design"] or any(e.startswith("the corner does not") for e in kin["errors"]) \
                        else "warning"
                    self._add(out, sev, ax, f"{hp.corner_id}: {prob['text']}", prob["fix"] + self._cell_hint(
                        hp.corner_id, prob.get("key")), 2, hp.corner_id, prob.get("key"))
                for e in kin["errors"]:
                    if not e.startswith("the corner does not"):
                        self._add(out, "error", ax, f"{hp.corner_id}: {e}", "Check the points of this corner", 2,
                                  hp.corner_id, None)
                for w in kin["warnings"]:
                    if not w.startswith("the corner does not"):
                        self._add(out, "warning", ax, f"{hp.corner_id}: {w}", "Only a note: check the corner", 2,
                                  hp.corner_id, None)
            out["axles"][ax] = a
        out["assumed"] = [t for v in self._skipped().values() for t in v]
        out["ok"] = not out["errors"]
        self.validation = out
        return out

    def _cell_hint(self, corner: str, key: str | None) -> str:
        if not key or self.data is None:
            return ""
        pc = self.data.sheets.get(corner, {}).get(key)
        return f" In the workbook: {corner}!E{pc.row}:G{pc.row}." if pc else ""

    @staticmethod
    def _add(out: dict[str, Any], sev: str, ax: str | None, text: str, fix: str, step: int, corner: str | None,
             key: str | None) -> None:
        out["errors" if sev == "error" else "warnings"].append(f"{ax}: {text}" if ax else text)
        out["issues"].append({"severity": sev, "axle": ax, "text": text, "fix": fix,
                              "goto": {"step": step, "corner": corner, "key": key}, "cell": ""})

    def _culprit(self, corner: str, hp: Any, kin: Mapping[str, Any]) -> dict[str, Any]:
        from suspkin.cad.pick.culprit import SUSPICION, explain, scan
        partner = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}[corner]
        rows = {r["key"]: r for r in (self._rows().get(corner) or {}).get("rows", [])}
        sources = {k: ({"score": SUSPICION["suggested"], "label": "assumed (not designed yet)"} if r.get("how") ==
                       "assumed" else {"score": SUSPICION["filled"], "label": f"typed in the workbook ({r['cell']})"})
                   for k, r in rows.items()}
        try:
            sc = scan(hp.points, hp.topology)
        except Exception:  # noqa: BLE001 - the words without the scan
            sc = None
        return explain(corner, sc, kin.get("failing") or {}, sources, {}, partner)

    # ------------------------------------------------------------------------------------------- saving
    def export(self, app: Any, path: Any, overwrite: bool = False) -> dict[str, Any]:
        """Write ``<stem>_front.yaml``, ``<stem>_rear.yaml`` and the project ``path``, then open the car."""
        from suspkin.app.saving import SaveError, _refuse_bundled, add_recent, header
        self._need()
        pp = _full(path, "the project file's path")
        if pp.suffix.lower() not in (".yaml", ".yml"):
            pp = pp.with_suffix(".yaml")
        v = self.validate()
        if not v["ok"]:
            raise WorkbookImportError("not saved: " + "; ".join(v["errors"][:6]) +
                                      (f" (+{len(v['errors']) - 6} more)" if len(v["errors"]) > 6 else ""))
        files = {"front": pp.with_name(f"{pp.stem}_front.yaml"), "rear": pp.with_name(f"{pp.stem}_rear.yaml"),
                 "project": pp}
        try:
            _refuse_bundled(list(files.values()))
        except SaveError as exc:
            raise WorkbookImportError(str(exc)) from None
        exist = [str(f) for f in files.values() if f.exists()]
        if exist and not overwrite:
            raise WorkbookImportError("already exist: " + ", ".join(exist) + ". Replace them?")
        pp.parent.mkdir(parents=True, exist_ok=True)
        stage = Path(tempfile.mkdtemp(prefix=".suspkin-workbook-", dir=str(pp.parent)))
        written: list[str] = []
        try:
            if self.kind == "suspkin":
                from suspkin.io.workbook.reader import write_files
                write_files(self.report, stage, pp.stem)
            else:
                import yaml

                from suspkin.io.xlsx_import import dump_document
                for ax, doc in self.team.documents.items():
                    (stage / files[ax].name).write_text(dump_document(doc), encoding="utf-8")
                proj = {"schema": "suspkin.project/1", "schema_version": 1, "name": pp.stem,
                        "corners": {"front": files["front"].name, "rear": files["rear"].name}, "vehicle": {}}
                (stage / pp.name).write_text(header("suspkin project", f"team sheet {Path(self.path).name}")
                                             + yaml.safe_dump(proj, sort_keys=False, width=120), encoding="utf-8")
            for key in ("front", "rear", "project"):
                os.replace(stage / files[key].name, files[key])
                written.append(str(files[key]))
        except OSError as exc:
            raise WorkbookImportError(f"writing failed ({exc}); written: {', '.join(written) or 'nothing'}") from None
        finally:
            shutil.rmtree(stage, ignore_errors=True)
        out: dict[str, Any] = {"written": written, "path": str(pp), "validation": v}
        s = app.session
        out["model"] = s.open(str(pp))
        add_recent(str(pp), "project", out["model"].get("name", ""))
        # a workbook written by the guided entry: the car exists now, so the entry kept on disk has done its job
        g = getattr(app, "guided", None)
        if g is not None and getattr(g, "written", None) == self.path:
            g.discard()
            out["guided_done"] = True
        return out


def route(app: Any, method: str, path: str, body: Mapping[str, Any]) -> Any:
    """The /api/workbook/* routes (module docstring)."""
    from suspkin.server.session import NoRoute
    wi: WorkbookImport = app.workbook
    if method == "GET" and path == "/api/workbook/options":
        return options()
    with wi.lock:
        if method == "GET" and path == "/api/workbook/state":
            return wi.state()
        if method != "POST":
            raise NoRoute(path)
        if path == "/api/workbook/template":
            return app._task("Writing the hardpoint workbook", lambda p: write_template(body))
        if path == "/api/workbook/load":
            return app._task("Reading the hardpoint workbook", lambda p: wi.load(body.get("path")))
        if path == "/api/workbook/reload":
            return app._task("Reading the hardpoint workbook again", lambda p: wi.reload())
        if path == "/api/workbook/skip":
            return wi.skip_row(body.get("corner"), body.get("key"), bool(body.get("undo", False)))
        if path == "/api/workbook/validate":
            return app._task("Checking the imported hardpoints", lambda p: wi.validate())
        if path == "/api/workbook/export":
            return app._task("Writing the hardpoint files and opening the car", lambda p: wi.export(
                app, body.get("path"), bool(body.get("overwrite", False))))
        if path == "/api/workbook/close":
            wi.reset()
            return wi.state()
    raise NoRoute(path)


__all__ = ["WorkbookImport", "WorkbookImportError", "options", "write_template", "route"]
