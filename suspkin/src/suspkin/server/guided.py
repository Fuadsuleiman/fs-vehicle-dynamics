"""Guided entry (File, New car step by step…): the hardpoint workbook asked one value at a time.

The hardpoint workbook (``io.workbook``) asks for everything on a few sheets at once. Guided entry asks for the same
things, in the same words and with the same pictures, one after another: the car's name, where the CAD origin is,
then each hardpoint of each corner as three numbers in the team's own CAD frame, then the car's own numbers. Every
step can be filled, skipped or gone back to. What was typed is kept on disk after every step, so a closed app or a
crash loses nothing.

Nothing new is invented for the data itself. At the end the entry writes a real hardpoint workbook (the template of
``io.workbook.template`` filled by ``io.workbook.fill``) and hands it to the workbook import, whose checks and export
then run as for a workbook filled in Excel: the same file format, the same validation, the same car. The workbook
stays beside the car as its record and can be edited in Excel later.

==================================  =============================================================================
GET  /api/guided/options            the choices of the first page (as the New hardpoint workbook dialog), and
                                    whether an unfinished entry is waiting
POST /api/guided/start              ``{front, rear, units, forward, up, mirror}`` (``resume: true``: the waiting
                                    entry): the steps
GET  /api/guided/state              the steps, the one in hand, the reference picture, the points typed so far
POST /api/guided/set                ``{id, value}``: a value (text, number, choice, or [x, y, z]); ``null`` skips
POST /api/guided/goto               ``{at}``: go to a step
POST /api/guided/finish             ``{path, overwrite}``: write the workbook and read it into the workbook import
POST /api/guided/discard            forget the entry
==================================  =============================================================================

While the points come in they are looked at as far as one corner allows (``_warnings``): a point on the wrong side
of the car, two points in one place, a link far longer or shorter than a car's, a wheel centre at an impossible
height. These are warnings beside the step, never a refusal: the full checks are the workbook import's.
"""
from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from suspkin.io.workbook import spec as S

SCHEMA = "suspkin.guided/1"


class GuidedError(ValueError):
    """A request the guided entry cannot serve (the message is for the user)."""


def store_path() -> Path:
    """Where an unfinished entry is kept (beside the recovery copies)."""
    from suspkin.app.recovery import recovery_dir
    return recovery_dir().parent / "guided.json" if not os.environ.get("SUSPKIN_GUIDED") else Path(
        os.environ["SUSPKIN_GUIDED"])


def _num(v: Any) -> float | None:
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return float(v) if math.isfinite(float(v)) else None
    if isinstance(v, str):
        try:
            x = float(v.strip().replace(",", "."))
        except ValueError:
            return None
        return x if math.isfinite(x) else None
    return None


#: the order the points of a double wishbone corner are asked in: the wheel first (it fixes the scale and the side),
#: then each part from the chassis outwards
DW_ORDER = ("WC", "SP", "CP", "LF", "LR", "LBJ", "UF", "UR", "UBJ", "TRI", "TRO", "PO", "PI", "RA1", "RA2", "RD", "DC")
#: the workbook's words that point at its sheets, said for the screen instead
WORDS = ((" (on the body chosen on Setup)", ""),
         ("Leave blank to use the loaded radius on Setup.", "Skip it to give the loaded tyre radius instead (asked "
                                                            "after this corner's points)."),
         ("Not needed when the contact patch (CP) is given.", "Not needed when you gave the contact patch."),
         ("Fixed when the workbook is made (make a new workbook for another type).", ""))


def _words(text: str) -> str:
    for a, b in WORDS:
        text = text.replace(a, b)
    return text


#: lines of the "your points" sketch that are not a link of ``spec.link_rows``
EXTRA_LINES = (("PI", "RD"), ("RA1", "RA2"), ("LF", "LR"), ("UF", "UR"))


class GuidedEntry:
    """One guided entry (thread-safe)."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.cfg: dict[str, Any] | None = None
        self.steps: list[dict[str, Any]] = []
        self.at = 0
        self.written: str | None = None             # the workbook the entry was written to (``finish``)

    # ------------------------------------------------------------------------------------------- start
    @staticmethod
    def _opts(cfg: Mapping[str, Any]) -> dict[str, S.AxleOptions]:
        out = {}
        for ax in S.AXLES:
            b = cfg[ax]
            out[ax] = S.options_from_layout(str(b["layout"]), str(b["steering"]), str(b["topology"]), b.get("variant"),
                                            b.get("damper"))
        return out

    def start(self, body: Mapping[str, Any]) -> dict[str, Any]:
        from suspkin.server.workbook_import import options
        if body.get("resume"):
            if not self.load():
                raise GuidedError("no unfinished entry is waiting")
            return self.state()
        d = options()["defaults"]
        cfg: dict[str, Any] = {"units": str(body.get("units", d["units"])), "forward": str(body.get("forward", d["forward"])),
                               "up": str(body.get("up", d["up"])), "mirror": bool(body.get("mirror", True))}
        if cfg["units"] not in S.UNIT_CHOICES:
            raise GuidedError(f"units '{cfg['units']}' unknown; use one of {', '.join(S.UNIT_CHOICES)}")
        if S.axes_words(cfg["forward"], cfg["up"]) is None:
            raise GuidedError("The CAD axis pointing forward and the one pointing up must be two different axes.")
        for ax in S.AXLES:
            b = body.get(ax) or {}
            if not isinstance(b, Mapping):
                raise GuidedError(f"{ax} must be a mapping of the axle's options")
            cfg[ax] = {"topology": str(b.get("topology", d[ax]["topology"])), "layout": str(b.get("layout", d[ax]["layout"])),
                       "steering": str(b.get("steering", d[ax]["steering"])), "variant": b.get("variant"),
                       "damper": b.get("damper")}
        try:
            opts = self._opts(cfg)
            for o in opts.values():
                if not o.is_axle:
                    S.parsed(o)
        except ValueError as exc:
            raise GuidedError(str(exc)) from None
        with self._lock:
            self.cfg = cfg
            self.steps = self._build(cfg, opts)
            self.at = 0
            self.save()
        return self.state()

    def _build(self, cfg: Mapping[str, Any], opts: Mapping[str, S.AxleOptions]) -> list[dict[str, Any]]:
        """Every step, in the order it is asked."""
        U = cfg["units"]
        items = {i.key: i for i in S.setup_items(opts["front"], opts["rear"], U, cfg["forward"], cfg["up"], cfg["mirror"])}
        steps: list[dict[str, Any]] = []

        def setup(key: str, group: str, **over: Any) -> None:
            it = items.get(key)
            if it is None:
                return
            unit = U if it.unit == "@units" else it.unit
            st = {"id": f"setup:{key}", "kind": {"text": "text", "number": "number", "choice": "choice"}[it.kind],
                  "group": group, "label": it.label, "why": _words(it.why), "unit": unit, "required": bool(it.required),
                  "choices": list(it.choices), "value": it.default if it.kind != "number" else None, "status": "todo",
                  "setup": key}
            st.update(over)
            steps.append(st)

        setup("car_name", "The car", value="")
        setup("category", "The car", value=None)
        steps.append({"id": "origin", "kind": "xyz", "group": "The car", "label": "suspkin's origin in your CAD",
                      "why": "suspkin's origin is on the ground, on the car's centreline, on the front axle line. Type "
                             "where that point is in your CAD coordinates. Leave 0, 0, 0 when your CAD origin is "
                             "already there.", "unit": U, "required": True, "value": [0.0, 0.0, 0.0], "status": "todo"})
        setup("origin_text", "The car")
        sheets = []
        for ax in S.AXLES:
            o = opts[ax]
            if o.is_axle:
                sheets.append((f"{ax.capitalize()} axle", ax, None, S.axle_rows(o)))
            else:
                rows = S.corner_rows(o)
                if o.topology == "double_wishbone":
                    order = {k: i for i, k in enumerate(DW_ORDER)}
                    rows = sorted(rows, key=lambda r: order.get(r.key, 99))
                sheets.append((S.LEFT_OF[ax], ax, "left", rows))
                if not cfg["mirror"]:
                    sheets.append((S.RIGHT_OF[ax], ax, "right", rows))
        for sheet, ax, side, rows in sheets:
            o = opts[ax]
            title = f"{S.CORNER_TITLE[sheet]} corner" if side else sheet
            for r in rows:
                need = S.needed(r.key, o)
                if need == "no":
                    continue
                steps.append({"id": f"point:{sheet}:{r.key}", "kind": "point", "group": title, "label": r.name,
                              "why": _words(r.where), "meaning": r.meaning, "unit": U, "required": need == "yes", "value": None,
                              "status": "todo", "sheet": sheet, "axle": ax, "side": side, "key": r.key,
                              "family": r.family})
            if side in (None, "left"):
                # the ground under the wheel: from the contact patch when it was given, else from this radius
                setup(f"{ax}.loaded_radius", title, unless=f"point:{sheet}:CP",
                      why="Wheel centre to the ground at ride height: it places the ground under the wheel. Needed "
                          "unless you gave the contact patch of this corner.")
                if ax == "front":
                    setup("front.max_rack_travel_mm", title)
        for it in S.car_data_items():
            setup(it.key, "Car data")
        return steps

    # ------------------------------------------------------------------------------------------- persistence
    def save(self) -> None:
        if self.cfg is None:
            return
        from suspkin.app.saving import write_atomic
        p = store_path()
        try:
            p.parent.mkdir(parents=True, exist_ok=True)
            write_atomic(p, json.dumps({"schema": SCHEMA, "cfg": self.cfg, "at": self.at,
                                        "values": {s["id"]: [s["value"], s["status"]] for s in self.steps}}, indent=1))
        except OSError:
            pass                                            # the entry goes on in memory

    def load(self) -> bool:
        """Take up the entry kept on disk; False when there is none (or it is not readable)."""
        try:
            doc = json.loads(store_path().read_text(encoding="utf-8"))
            if doc.get("schema") != SCHEMA:
                return False
            cfg = doc["cfg"]
            opts = self._opts(cfg)
            steps = self._build(cfg, opts)
            vals = doc.get("values") or {}
            for s in steps:
                if s["id"] in vals:
                    s["value"], s["status"] = vals[s["id"]]
        except (OSError, ValueError, KeyError, TypeError):
            return False
        with self._lock:
            self.cfg, self.steps = cfg, steps
            self.at = min(max(int(doc.get("at", 0)), 0), len(steps))
        return True

    def waiting(self) -> dict[str, Any] | None:
        """The unfinished entry on disk, in a line ({name, done, total, when}); None without one."""
        p = store_path()
        try:
            doc = json.loads(p.read_text(encoding="utf-8"))
            vals = doc.get("values") or {}
            name = (vals.get("setup:car_name") or [""])[0] or ""
            done = sum(1 for v in vals.values() if v[1] == "done")
            import time
            return {"name": str(name), "done": done, "total": len(vals),
                    "when": time.strftime("%Y-%m-%d %H:%M", time.localtime(p.stat().st_mtime))}
        except (OSError, ValueError, KeyError, TypeError, IndexError):
            return None

    def discard(self) -> dict[str, Any]:
        with self._lock:
            self.cfg, self.steps, self.at, self.written = None, [], 0, None
        try:
            store_path().unlink()
        except OSError:
            pass
        return {"active": False}

    # ------------------------------------------------------------------------------------------- the steps
    def _need(self) -> None:
        if self.cfg is None:
            raise GuidedError("no guided entry is started")

    def _required(self, s: Mapping[str, Any]) -> bool:
        """Whether a step must be filled: its own flag, or (the loaded radius) only while the point that would
        make it unnecessary is not given."""
        if s.get("unless"):
            other = next((x for x in self.steps if x["id"] == s["unless"]), None)
            return other is None or other["status"] != "done"
        return bool(s["required"])

    def _step(self, sid: Any) -> dict[str, Any]:
        for s in self.steps:
            if s["id"] == sid:
                return s
        raise GuidedError(f"no step '{sid}'")

    def goto(self, at: Any) -> dict[str, Any]:
        self._need()
        if isinstance(at, bool) or not isinstance(at, int):
            raise GuidedError("at must be a step number")
        with self._lock:
            self.at = min(max(at, 0), len(self.steps))
            self.save()
        return self.state()

    def set(self, sid: Any, value: Any, stay: bool | str = False) -> dict[str, Any]:
        """Fill a step (or skip it with ``None``) and go on to the next; ``stay`` stays on the step filled (to
        read its warnings before going on); ``stay="warned"`` stays only when the value draws a warning. The
        screen's Next is that one call: filling and going on as two calls let a click on another row in between be
        undone by the second one."""
        self._need()
        with self._lock:
            s = self._step(sid)
            if value is None or (isinstance(value, str) and not value.strip() and s["kind"] != "xyz"):
                if s["id"] == "setup:car_name":
                    raise GuidedError("The car needs a name: it names the project and the hardpoint files.")
                s["value"], s["status"] = (None if s["kind"] != "xyz" else [0.0, 0.0, 0.0]), "skipped"
            elif s["kind"] in ("point", "xyz"):
                if not isinstance(value, (list, tuple)) or len(value) != 3:
                    raise GuidedError(f"{s['label']}: three numbers, X, Y and Z")
                xyz = [_num(v) for v in value]
                bad = [ax for ax, v in zip("XYZ", xyz) if v is None]
                if bad:
                    raise GuidedError(f"{s['label']}: {', '.join(bad)} {'is' if len(bad) == 1 else 'are'} not a number. "
                                      f"Type X, Y and Z in {S.UNIT_WORDS[self.cfg['units']]}, or skip the point.")
                s["value"], s["status"] = xyz, "done"
            elif s["kind"] == "number":
                x = _num(value)
                if x is None:
                    raise GuidedError(f"{s['label']}: a number{' in ' + s['unit'] if s['unit'] else ''}, or skip it")
                s["value"], s["status"] = x, "done"
            elif s["kind"] == "choice":
                if str(value) not in s["choices"]:
                    raise GuidedError(f"{s['label']}: one of {', '.join(s['choices'])}")
                s["value"], s["status"] = str(value), "done"
            else:
                s["value"], s["status"] = str(value).strip(), "done"
            i = self.steps.index(s)
            if stay == "warned":
                stay = bool(self._warnings(s))
            self.at = i if stay else min(i + 1, len(self.steps))
            self.save()
        return self.state()

    # ------------------------------------------------------------------------------------------- geometry
    def _frame(self) -> dict[str, Any]:
        from suspkin.model.frames import UNITS, rotation_from_axes
        assert self.cfg is not None
        o = self._step("origin")["value"] or [0.0, 0.0, 0.0]
        return {"R": rotation_from_axes(self.cfg["forward"], self.cfg["up"]), "scale": UNITS[self.cfg["units"]],
                "origin": np.array([float(v or 0.0) for v in o], float)}

    def _mm(self, sheet: str) -> dict[str, np.ndarray]:
        """The typed points of a sheet in suspkin's frame (ISO 8855: x forward, y left, z up; mm)."""
        fr = self._frame()
        return {s["key"]: fr["scale"] * (fr["R"] @ (np.array(s["value"], float) - fr["origin"]))
                for s in self.steps if s["kind"] == "point" and s["sheet"] == sheet and s["status"] == "done"}

    def _links(self, ax: str) -> list[tuple[str, str, str, float, float]]:
        assert self.cfg is not None
        return S.link_rows(self._opts(self.cfg)[ax])

    def _warnings(self, s: Mapping[str, Any]) -> list[str]:
        """What one corner's points already say about a point just typed (module docstring)."""
        if s["kind"] != "point" or s["status"] != "done":
            return []
        out: list[str] = []
        P = self._mm(s["sheet"])
        p = P[s["key"]]
        U = self.cfg["units"] if self.cfg else "mm"
        words = S.axes_words(self.cfg["forward"], self.cfg["up"]) if self.cfg else {}
        lat = next((a for a, w in (words or {}).items() if "left" in w or "right" in w), "Y")
        if s.get("side") == "left" and p[1] < -S.WRONG_SIDE_MM:
            out.append(f"This point is {abs(p[1]):.0f} mm on the car's right of the centreline, but this is a left "
                       f"corner. Check the sign of your {lat}, or the origin.")
        if s.get("side") == "right" and p[1] > S.WRONG_SIDE_MM:
            out.append(f"This point is {abs(p[1]):.0f} mm on the car's left of the centreline, but this is a right "
                       f"corner. Check the sign of your {lat}, or the origin.")
        for k, q in P.items():
            if k != s["key"] and float(np.linalg.norm(p - q)) < S.COINCIDENT_MM:
                out.append(f"This is the same place as {S.plain_name(k, self._opts(self.cfg)[s['axle']])} ({k}): two "
                           "different joints cannot be in one point.")
        for i, j, name, lo, hi in self._links(s["axle"]):
            if s["key"] in (i, j) and i in P and j in P:
                d = float(np.linalg.norm(P[i] - P[j]))
                if not lo <= d <= hi:
                    out.append(f"{name} would be {d:.0f} mm long (a car's is {lo:.0f} to {hi:.0f} mm). Check both "
                               f"ends{'' if U == 'mm' else ' and the unit (' + S.UNIT_WORDS[U] + ')'}.")
        if s["key"] in ("WC", "WC_L", "WC_R") and not 100.0 <= p[2] <= 450.0:
            out.append(f"The wheel centre would be {p[2]:.0f} mm above the ground (a tyre's radius is 150 to 350 mm): "
                       "suspkin's origin is on the ground. Check the origin you gave, or which axis is up.")
        if s["key"] == "WC" and s["axle"] == "front" and abs(p[0]) > 150.0:
            out.append(f"The front wheel centre would be {abs(p[0]):.0f} mm {'ahead of' if p[0] > 0 else 'behind'} the "
                       "front axle line, where suspkin's origin is. Check the origin you gave.")
        return out

    def _picture(self, s: Mapping[str, Any]) -> dict[str, Any] | None:
        """The reference corner of a point step, in two views, the point in hand marked; and the user's own points
        of that corner in the same two views."""
        if s["kind"] != "point":
            return None
        assert self.cfg is not None
        from suspkin.io.workbook import pictures as pic
        o = self._opts(self.cfg)[s["axle"]]
        ref = None
        if o.topology == "double_wishbone":
            lay = o.picture_layout()
            P = pic.corner_points(o.steering, lay)
            mem = pic.members(o.steering, lay, P)

            def two(p: Any) -> dict[str, list[float]]:
                f, sd = pic.front_xy(np.asarray(p, float)), pic.side_xy(np.asarray(p, float))
                return {"front": [round(float(f[0]), 2), round(float(f[1]), 2)],
                        "side": [round(float(sd[0]), 2), round(float(sd[1]), 2)]}
            ref = {"points": {k: two(v) for k, v in P.items() if S.needed(k, o) != "no"},
                   "members": [{"name": m["name"], "family": m["family"], "keys": m["keys"], "w": m["w"],
                                "soft": bool(m.get("soft")), "lines": [[two(a), two(b)] for a, b in m["lines"]]}
                               for m in mem]}
        mine = self._mm(s["sheet"])
        if s.get("side") == "right":
            mine = {k: v * np.array([1.0, -1.0, 1.0]) for k, v in mine.items()}       # drawn as the left corner
        pairs = [(i, j) for i, j, *_ in self._links(s["axle"])] + list(EXTRA_LINES)
        # the same two views as the reference (``pictures.front_xy``, ``side_xy``), so the two sketches read alike
        own = {"points": {k: {"front": [round(float(x), 2) for x in pic.front_xy(v)],
                              "side": [round(float(x), 2) for x in pic.side_xy(v)],
                              "mm": [round(float(x), 2) for x in v]} for k, v in mine.items()},
               "lines": [[i, j] for i, j in pairs if i in mine and j in mine]}
        return {"reference": ref, "own": own, "key": s["key"]}

    # ------------------------------------------------------------------------------------------- state
    def state(self) -> dict[str, Any]:
        with self._lock:
            if self.cfg is None:
                return {"active": False, "waiting": self.waiting()}
            cfg = self.cfg
            opts = self._opts(cfg)
            steps = []
            for i, s in enumerate(self.steps):
                d = {k: s.get(k) for k in ("id", "kind", "group", "label", "unit", "required", "value", "status",
                                            "key", "sheet", "family")}
                d["n"] = i
                d["required"] = self._required(s)
                d["warnings"] = self._warnings(s)
                steps.append(d)
            cur = self.steps[self.at] if self.at < len(self.steps) else None
            missing = [s["label"] + (f" ({s['group']})" if s["kind"] == "point" else "") for s in self.steps
                       if self._required(s) and s["status"] != "done" and s["id"] not in ("origin", "setup:origin_text")]
            name = self._step("setup:car_name")["value"] or ""
            groups: list[dict[str, Any]] = []
            for i, s in enumerate(self.steps):
                if not groups or groups[-1]["name"] != s["group"]:
                    groups.append({"name": s["group"], "first": i, "total": 0, "done": 0, "skipped": 0})
                g = groups[-1]
                g["total"] += 1
                g["done"] += s["status"] == "done"
                g["skipped"] += s["status"] == "skipped"
            return {
                "active": True, "at": self.at, "total": len(self.steps), "steps": steps, "groups": groups,
                "current": None if cur is None else {**{k: cur.get(k) for k in ("id", "kind", "group", "label", "why",
                                                                                 "meaning", "unit", "required", "value",
                                                                                 "status", "choices", "key", "sheet",
                                                                                 "side", "axle")},
                                                     "required": self._required(cur),
                                                     "warnings": self._warnings(cur), "picture": self._picture(cur)},
                "config": {"units": cfg["units"], "units_words": S.UNIT_WORDS[cfg["units"]], "forward": cfg["forward"],
                           "up": cfg["up"], "mirror": cfg["mirror"], "axes": S.axes_words(cfg["forward"], cfg["up"]),
                           "front": opts["front"].describe(), "rear": opts["rear"].describe()},
                "progress": {"done": sum(1 for s in self.steps if s["status"] == "done"),
                             "skipped": sum(1 for s in self.steps if s["status"] == "skipped"),
                             "warnings": sum(1 for s in steps if s["warnings"])},
                "car": str(name), "missing_required": missing, "can_finish": bool(str(name).strip()),
            }

    # ------------------------------------------------------------------------------------------- the end
    def finish(self, app: Any, path: Any, overwrite: bool = False) -> dict[str, Any]:
        """Write the hardpoint workbook of what was entered and read it into the workbook import (module docstring).
        The entry is kept until the car is exported, so going back to it loses nothing."""
        import tempfile

        from suspkin.app.saving import SaveError, _refuse_bundled
        from suspkin.io.workbook.fill import fill_workbook
        from suspkin.io.workbook.template import write_workbook
        from suspkin.server.workbook_import import WorkbookImportError, _full
        self._need()
        assert self.cfg is not None
        try:
            p = _full(path, "the workbook's path (.xlsx)")
        except WorkbookImportError as exc:
            raise GuidedError(str(exc)) from None
        if p.suffix.lower() != ".xlsx":
            p = p.with_suffix(".xlsx")
        try:
            _refuse_bundled([p])
        except SaveError as exc:
            raise GuidedError(str(exc)) from None
        if p.exists() and not overwrite:
            raise GuidedError(f"already exist: {p}. Replace it?")
        with self._lock:
            cfg = self.cfg
            opts = self._opts(cfg)
            name = str(self._step("setup:car_name")["value"] or "").strip()
            if not name:
                raise GuidedError("The car needs a name before its workbook can be written (the first step).")
            setup: dict[str, Any] = {}
            points: dict[str, dict[str, Any]] = {}
            for s in self.steps:
                if s["status"] != "done":
                    continue
                if s["kind"] == "point":
                    points.setdefault(s["sheet"], {})[s["key"]] = list(s["value"])
                elif s["id"] == "origin":
                    continue
                elif s.get("setup"):
                    setup[s["setup"]] = s["value"]
            origin = [float(v or 0.0) for v in (self._step("origin")["value"] or [0.0, 0.0, 0.0])]
        try:
            p.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory() as tmp:
                t = Path(tmp) / "template.xlsx"
                write_workbook(t, opts["front"], opts["rear"], cfg["units"], cfg["forward"], cfg["up"], cfg["mirror"], origin)
                fill_workbook(t, p, points=points, setup=setup)
        except (ValueError, KeyError, OSError) as exc:
            raise GuidedError(f"The workbook could not be written: {str(exc).strip(chr(39) + chr(34))}") from None
        try:
            wb = app.workbook.load(str(p))
        except WorkbookImportError as exc:
            raise GuidedError(f"The workbook was written to {p}, but could not be read back: {exc}") from None
        self.written = str(p)
        return {"path": str(p), "workbook": wb, "car": name}


def route(app: Any, method: str, path: str, body: Mapping[str, Any]) -> Any:
    from suspkin.server.session import NoRoute, SessionError
    g: GuidedEntry = app.guided
    try:
        if method == "GET" and path == "/api/guided/options":
            from suspkin.server.workbook_import import options
            return {**options(), "waiting": g.waiting(), "active": g.cfg is not None}
        if method == "GET" and path == "/api/guided/state":
            return g.state()
        if method != "POST":
            raise NoRoute(path)
        if path == "/api/guided/start":
            return g.start(body)
        if path == "/api/guided/set":
            stay = body.get("stay")
            return g.set(body.get("id"), body.get("value"), "warned" if stay == "warned" else bool(stay))
        if path == "/api/guided/goto":
            return g.goto(body.get("at"))
        if path == "/api/guided/finish":
            return g.finish(app, body.get("path"), bool(body.get("overwrite")))
        if path == "/api/guided/discard":
            return g.discard()
    except GuidedError as exc:
        raise SessionError(str(exc)) from None
    raise NoRoute(path)


__all__ = ["GuidedEntry", "GuidedError", "route", "store_path"]
