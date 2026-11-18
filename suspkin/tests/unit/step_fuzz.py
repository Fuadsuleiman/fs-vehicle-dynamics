"""A state-transition fuzzer for the Import STEP wizard (``suspkin.server.step_import``): random sequences of the
wizard's routes (express, frame set, confirm and swap, loaded radius, toe, confirm and undo, picks on faces, typed
coordinates, mirror, skip and put back, alias, fill, topology, picks save and load, the unit), each step followed by
the invariants a user's session must keep:

* ``kept``: a row the fresh detection found at high confidence never goes missing or moves to another point (another
  joint) unless the user changed that very row (a frame other than the one proposed, another unit or another
  topology on its axle suspend it: the names, the scale or the rows are then other ones by the user's choice);
* ``joint``: no two engine-made rows of a corner sit on the same point;
* ``elimination``: "a guess by elimination" never appears on a corner whose wheel had both wishbones found;
* ``counts``: the summary agrees with the rows, and ``found_auto`` counts the engine's own points still unchanged.

Used by ``test_step_session.py`` on synthetic cars (``suspkin.cad.demo``) and, outside the repository, on a team's
own file. The routes are called in the server's process (``route``), as the HTTP server calls them."""
from __future__ import annotations

import copy
import json
import random
import struct
import tempfile
import traceback
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from suspkin.server.step_import import LEFT_OF, RIGHT_OF, StepImportError, route

CODES = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]
SKIP_ATTRS = {"worker", "lock", "_live_busy", "_live_queue"}
MIRROR_CORNER = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}
#: forward reversed with up kept: left is reversed too (the car turned about up)
SWAP_CORNER = {"FL": "RR", "RR": "FL", "FR": "RL", "RL": "FR"}


def face_hits(mesh: bytes) -> dict[int, np.ndarray]:
    """One point on every face of the viewing mesh (a triangle's centroid), keyed by face id: where a click lands."""
    nv, nt, nf, _ = struct.unpack_from("<4I", mesh, 4)
    off = 20
    V = np.frombuffer(mesh, np.float32, nv * 3, off).reshape(-1, 3).astype(float)
    off += nv * 12
    T = np.frombuffer(mesh, np.uint32, nt * 3, off).reshape(-1, 3)
    off += nt * 12
    FID = np.frombuffer(mesh, np.uint32, nt, off)
    out: dict[int, np.ndarray] = {}
    for t, f in zip(T, FID):
        if int(f) not in out:
            out[int(f)] = V[t].mean(axis=0)
    return out


class StepFuzz:
    """Drives one loaded import (``app.step``) through random sequences; ``snapshot`` after the load, ``run`` per
    sequence (every sequence starts from the loaded file as it was read)."""

    def __init__(self, app: Any, loaded_radius: dict[str, float], tmp: Path, *, fast: bool = True,
                 fill_file: str | None = None, w_scale: int = 1, w_validate: int = 0, w_reload: int = 0) -> None:
        self.app, self.si, self.lr, self.tmp = app, app.step, dict(loaded_radius), Path(tmp)
        self.w_scale, self.w_validate, self.w_reload = w_scale, w_validate, w_reload
        self.saved: set = set()
        if fast:                                   # the live checks and the kinematic checks are not under test here
            self.si._live_start = lambda axles: None  # type: ignore[method-assign]
            self.si.validate = lambda: {"ok": False, "errors": [], "warnings": [], "issues": [],  # type: ignore
                                        "axles": {}, "assumed": []}
        self.pristine = self._save()
        self.hits = face_hits(self.si.mesh)
        self.base = self._baseline()
        self.fill_file = fill_file or self._fill_file()
        self.log: list[str] = []

    def close(self) -> None:
        """The import as it was read, with its own live and kinematic checks again."""
        self.si.__dict__.pop("_live_start", None)
        self.si.__dict__.pop("validate", None)
        self.restore()

    # ------------------------------------------------------------------ state
    def _save(self) -> dict[str, Any]:
        return {k: copy.deepcopy(v) for k, v in vars(self.si).items() if k not in SKIP_ATTRS}

    def restore(self) -> None:
        for k, v in self.pristine.items():
            setattr(self.si, k, copy.deepcopy(v))
        self.si._live_queue.clear()

    def call(self, path: str, body: dict[str, Any] | None = None) -> tuple[bool, Any]:
        """(ok, answer); a user-facing refusal (400) is (False, message); anything else is raised."""
        try:
            return True, route(self.app, "POST" if body is not None else "GET", path, body or {})
        except StepImportError as exc:
            return False, str(exc)

    def state(self) -> dict[str, Any]:
        return route(self.app, "GET", "/api/step/state", {})

    def _baseline(self) -> dict[str, Any]:
        """The fresh detection after the frame is confirmed with the loaded radius: its high rows, every wheel's
        wishbones."""
        self.restore()
        ok, st = self.call("/api/step/frame", {"loaded_radius": self.lr, "confirm": True})
        assert ok, st
        high = {}
        for c, cs in st["corners"].items():
            for r in cs["rows"]:
                if r["status"] == "proposed" and r["confidence"] == "high" and r["choice"] < 0:
                    high[(c, r["key"])] = np.asarray(r["point"], float)
        both = {}
        for wh in st["wheels"]:
            c = wh["corner"]
            rows = {r["key"]: r for r in (st["corners"].get(c) or {}).get("rows", [])} if c else {}
            both[wh["id"]] = all(rows.get(k, {}).get("source") == "detected" for k in
                                 ("LF", "LR", "LBJ", "UF", "UR", "UBJ"))
        codes = (st["frame"]["forward_code"], st["frame"]["up_code"])
        self.restore()
        return {"high": high, "both_arms": both, "codes": codes, "forward": st["frame"]["forward"],
                "up": st["frame"]["up"], "topology": copy.deepcopy(st["topology"]),
                "n_high": len(high)}

    def _fill_file(self) -> str:
        """A hardpoint file of the fresh proposals (vehicle frame), to fill missing rows from."""
        self.restore()
        ok, st = self.call("/api/step/frame", {"loaded_radius": self.lr, "confirm": True})
        corners = []
        for c in ("FL", "RL"):
            cs = st["corners"].get(c)
            if not cs:
                continue
            pts = {r["key"]: r["vehicle"] for r in cs["rows"] if r["vehicle"] is not None}
            for r in st["corners"][MIRROR_CORNER[c]]["rows"]:
                if r["key"] not in pts and r["vehicle"] is not None:
                    pts[r["key"]] = [r["vehicle"][0], -r["vehicle"][1], r["vehicle"][2]]
            if "TRO" not in pts and all(k in pts for k in ("LBJ", "UBJ")):      # a steering the CAD does not hold
                m = 0.5 * (np.asarray(pts["LBJ"]) + np.asarray(pts["UBJ"]))
                pts["TRO"] = [float(m[0]) - 70.0, float(m[1]) - 20.0, float(m[2])]
                pts["TRI"] = [float(m[0]) - 70.0, float(m[1]) - 320.0, float(m[2])]
            corners.append({"axle": cs["axle"], "side": "left", "points": pts,
                            "topology": copy.deepcopy(st["topology"][cs["axle"]])})
        p = self.tmp / "fuzz_fill.yaml"
        docs = {}
        for cc in corners:
            docs[cc["axle"]] = cc
        doc = {"schema": "suspkin.hardpoints/1", "name": "fuzz fill", "conventions": {"frame": "ISO8855", "units": "mm",
                                                                                "origin": "the STEP import's origin"},
               "corners": [{"id": "FL" if ax == "front" else "RL", "side": "left", "axle": ax, "topology": cc["topology"],
                            "points": cc["points"], "wheel": {"loaded_radius": self.lr[ax]}} for ax, cc in docs.items()]}
        p.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
        self.restore()
        return str(p)

    # ------------------------------------------------------------------ actions
    def _rand_row(self, rng: random.Random, st: dict[str, Any], corner: str | None = None) -> tuple[str, str] | None:
        cs = list(st.get("corners") or {})
        if not cs:
            return None
        c = corner or rng.choice(cs)
        rows = st["corners"][c]["rows"]
        if not rows:
            return None
        return c, rng.choice(rows)["key"]

    def action(self, rng: random.Random, st: dict[str, Any]) -> tuple[str, dict[str, Any], set]:
        """One random user action: (route, body, the rows it changes: (corner, key) or the special marks)."""
        kinds = (["express"] * 3 + ["confirm_frame"] * 3 + ["lr"] * 2 + ["toe"] * 3 + ["swap"] * 2 + ["flip"] +
                 ["codes_same"] + ["codes_reverse"] + ["reload"] * self.w_reload + ["confirm"] * 5 + ["confirm_all"] * 2 + ["unconfirm"] * 3 +
                 ["choose"] * 2 + ["pick"] * 6 + ["coords"] * 3 + ["mirror"] * 2 + ["skip"] * 3 + ["undo_skip"] * 3 +
                 ["alias"] + ["fill"] * 2 + ["topology"] * 2 + ["topology_back"] * 2 + ["picks"] * 2 +
                 ["scale"] * self.w_scale + ["right"] + ["parts"] + ["validate"] * self.w_validate)
        k = rng.choice(kinds)
        lr = {ax: v + rng.choice([0.0, 0.0, -3.5, 2.0]) for ax, v in self.lr.items()}
        if k == "express":
            sk = [ax for ax in ("front", "rear") if rng.random() < 0.5]
            return "/api/step/express", {"loaded_radius": rng.choice([None, self.lr, lr]),
                                         "frame_ok": rng.random() < 0.7, "skip_steering": sk}, {"*steering"}
        if k == "confirm_frame":
            return "/api/step/frame", {"loaded_radius": rng.choice([self.lr, lr]), "confirm": True}, set()
        if k == "lr":
            return "/api/step/frame", {"loaded_radius": lr}, set()
        if k == "toe":
            ax = rng.choice(["front", "rear"])
            return "/api/step/frame", {"toe": {ax: rng.choice([None, "auto", 0.0, 0.3, -0.5])}}, set()
        if k == "swap":
            return "/api/step/frame", {"swap_front": True}, {"*swap"}
        if k == "flip":
            return "/api/step/frame", {"flip_up": True}, {"*flip"}
        if k == "codes_reverse":
            f, u = self.base["codes"]
            if f and u:
                flip = rng.random() < 0.5
                f2 = ("-" if f[0] == "+" else "+") + f[1] if flip else f
                u2 = u if flip else ("-" if u[0] == "+" else "+") + u[1]
                return "/api/step/frame", {"forward": f2, "up": u2}, {"*codes"}
            return "/api/step/state", {}, set()
        if k == "reload":
            return "/api/step/load", {"path": self.si.info["path"]}, {"*reload"}
        if k == "codes_same":
            f, u = self.base["codes"]
            if f and u:
                return "/api/step/frame", {"forward": f, "up": u}, {"*codes"}
            return "/api/step/state", {}, set()
        if k == "confirm":
            row = self._rand_row(rng, st)
            if row is None:
                return "/api/step/state", {}, set()
            return "/api/step/confirm", {"corner": row[0], "keys": [row[1]]}, set()
        if k == "confirm_all":
            return "/api/step/confirm", rng.choice([{"all_high": True}, {}, {"corner": rng.choice(
                list(st.get("corners") or {"FL": 0})), "all_high": True}]), set()
        if k == "unconfirm":
            row = self._rand_row(rng, st)
            return ("/api/step/unconfirm", {"corner": row[0], "key": row[1]}, {row}) if row else ("/api/step/state", {},
                                                                                               set())
        if k == "choose":
            row = self._rand_row(rng, st)
            if row is None:
                return "/api/step/state", {}, set()
            r = next(x for x in st["corners"][row[0]]["rows"] if x["key"] == row[1])
            return "/api/step/choose", {"corner": row[0], "key": row[1],
                                        "index": rng.randint(-1, max(-1, len(r["alternatives"]) - 1))}, {row}
        if k == "pick":
            return self._pick(rng, st)
        if k == "coords":
            row = self._rand_row(rng, st)
            if row is None:
                return "/api/step/state", {}, set()
            r = next(x for x in st["corners"][row[0]]["rows"] if x["key"] == row[1])
            veh = rng.random() < 0.5
            base = r["vehicle"] if veh else r["point"]
            base = base if base is not None else [100.0, 500.0, 300.0]
            xyz = [float(v) + rng.choice([0.0, 0.0, 1.5]) for v in base]
            return "/api/step/coords", {"corner": row[0], "key": row[1], "xyz": xyz,
                                        "frame": "vehicle" if veh else "cad"}, {row}
        if k == "mirror":
            row = self._rand_row(rng, st)
            return ("/api/step/mirror", {"corner": row[0], "key": row[1]}, {row}) if row else ("/api/step/state", {}, set())
        if k in ("skip", "undo_skip"):
            row = self._rand_row(rng, st)
            if row is None:
                return "/api/step/state", {}, set()
            if k == "undo_skip":
                cand = [(c, r["key"]) for c, cs in st["corners"].items() for r in cs["rows"]
                        if r["status"] == "skipped" or r.get("how") == "assumed"]
                if cand:
                    row = rng.choice(cand)
            marks = {row, "*steering"}
            if row[1] in ("RD", "DC"):               # a damper skipped: its rows go on both corners of the axle
                cs = ("FL", "FR") if row[0].startswith("F") else ("RL", "RR")
                marks |= {(c, kk) for c in cs for kk in ("RD", "DC")}
            return "/api/step/skip", {"corner": row[0], "key": row[1], "undo": k == "undo_skip"}, marks
        if k == "alias":
            row = self._rand_row(rng, st)
            return ("/api/step/alias", {"corner": row[0], "key": row[1], "alias": rng.choice(["", "my name"])}, set()) \
                if row else ("/api/step/state", {}, set())
        if k == "fill":
            return "/api/step/fill", {"path": self.fill_file, "accept_poor": rng.random() < 0.5,
                                      "accept_shift": rng.random() < 0.5}, {"*fill"}
        if k == "topology":
            ax = rng.choice(["front", "rear"])
            v = rng.choice([{"rod": "pushrod", "attach": "lower_wishbone"}, {"rod": "pullrod", "attach": "upper_wishbone"},
                            {"rod": "none", "damper": "lower_wishbone"}, {"steering": "rack"},
                            {"steering": "fixed_toe_link"}])
            return "/api/step/topology", {"axle": ax, **v}, {"*topology"}
        if k == "topology_back":
            ax = rng.choice(["front", "rear"])
            t = self.base["topology"].get(ax)
            if not t:
                return "/api/step/state", {}, set()
            rod = t.get("rod") or {}
            body = {"axle": ax, "steering": t["steering"]["type"], "rod": rod.get("type", "none")}
            if rod.get("type") not in (None, "none"):
                body["attach"] = rod.get("attach")
            else:
                body["damper"] = (t.get("damper") or {}).get("attach")
            return "/api/step/topology", body, {"*topology"}
        if k == "picks":
            # save the session's picks, load them back at once, or load a file saved earlier in this session
            i = rng.randint(0, 2)
            p = str(self.tmp / f"fuzz_{i}.picks.yaml")
            how = rng.choice(["both", "save", "load"]) if i in self.saved else "both"
            return "*picks", {"path": p, "how": how, "slot": i}, {"*picks"} if how == "load" else set()
        if k == "scale":
            return "/api/step/scale", {"scale": rng.choice([10.0, 1.0])}, {"*scale"}
        if k == "parts":
            return "/api/step/parts", {}, set()
        if k == "validate":
            return "*validate", {}, set()
        if k == "right":
            return "/api/step/right", {"use": rng.random() < 0.5}, set()
        raise AssertionError(k)

    def _pick(self, rng: random.Random, st: dict[str, Any]) -> tuple[str, dict[str, Any], set]:
        row = self._rand_row(rng, st)
        if row is None:
            return "/api/step/state", {}, set()
        c, key = row
        # a face of this corner: one the rows highlight, or another face of a part of the corner
        faces = [f for r in st["corners"][c]["rows"] for f in r["faces"]]
        insts = {r["instance"] for r in st["corners"][c]["rows"] if r["instance"] is not None}
        for i in insts:
            inst = self.si.info["instances"][i]
            faces += list(range(inst["first_face"], inst["first_face"] + inst["n_faces"]))
        faces = [f for f in faces if f in self.hits]
        if not faces:
            return "/api/step/state", {}, set()
        f = rng.choice(faces)
        return "*pick", {"corner": c, "key": key, "face": f, "hit": [float(x) for x in self.hits[f]],
                         "accept_fit": rng.random() < 0.3, "which": rng.random()}, {row}

    def do(self, path: str, body: dict[str, Any]) -> tuple[bool, Any]:
        if path == "*picks":
            if body.get("how", "both") in ("both", "save"):
                ok, out = self.call("/api/step/picks/save", {"path": body["path"], "overwrite": True})
                if not ok:
                    return ok, out
                self.saved.add(body.get("slot"))
                if body.get("how") == "save":
                    return ok, out
            return self.call("/api/step/picks/load", {"path": body["path"]})
        if path == "*pick":
            ok, pv = self.call("/api/step/snap", {"face": body["face"], "hit": body["hit"]})
            if not ok:
                return ok, pv
            res = [r for r in pv["results"] if r["point"] is not None]
            if not res:
                return False, "no snap"
            r = res[min(len(res) - 1, int(body.get("which", 0.0) * len(res)))]      # a snap the user chose
            return self.call("/api/step/assign", {"corner": body["corner"], "key": body["key"], "face": body["face"],
                                                  "hit": body["hit"], "mode": r["mode"], "end": r.get("end"),
                                                  "accept_fit": body["accept_fit"]})
        if path == "/api/step/state":
            return True, self.state()
        if path == "*validate":
            try:
                return True, type(self.si).validate(self.si)
            except StepImportError as exc:
                return False, str(exc)
        return self.call(path, body)

    # ------------------------------------------------------------------ invariants
    def check(self, st: dict[str, Any], touched: list, topo_same: dict[str, bool], scale_same: bool) -> list[str]:
        bad: list[str] = []
        corners = st.get("corners") or {}
        # ---- the state is the detection's: the unit the points are read with is the one they were found with
        det = self.si.det
        if det is not None and abs(float(st.get("scale", 1.0)) - float(det.scale)) > 1e-12:
            bad.append(f"counts: the import's scale {st.get('scale')} is not its detection's {det.scale}")
        # ---- counts
        s = st["summary"]
        tally = {"confirmed": 0, "proposed": 0, "missing": 0, "skipped": 0}
        high = 0
        auto = 0
        for c, cs in corners.items():
            for r in cs["rows"]:
                tally[r["status"]] += 1
                if r["status"] == "proposed" and r["confidence"] == "high" and r["choice"] < 0:
                    high += 1
                if r.get("auto"):
                    auto += 1
        for k2, v in tally.items():
            if s.get(k2, 0) != v:
                bad.append(f"counts: summary {k2} {s.get(k2)} but {v} rows")
        if s["high"] != high:
            bad.append(f"counts: summary high {s['high']} but {high} rows")
        if "found_auto" in s and s["found_auto"] != auto:
            bad.append(f"counts: found_auto {s['found_auto']} but {auto} rows marked auto")
        for c, cs in corners.items():
            for r in cs["rows"]:
                if r.get("auto") and not (r["status"] == "confirmed" and r["source"] in ("detected", "suggested",
                                                                                          "alternative")):
                    bad.append(f"counts: {c} {r['key']} counted as found automatically but {r['status']} {r['source']}")
        # ---- no two engine rows on one point
        for c, cs in corners.items():
            eng = [(r["key"], np.asarray(r["point"], float)) for r in cs["rows"] if r["point"] is not None and (
                r["status"] == "proposed" or (r["status"] == "confirmed" and r["source"] in ("detected", "suggested")
                                              and r["choice"] < 0))]
            for i in range(len(eng)):
                for j in range(i + 1, len(eng)):
                    if float(np.linalg.norm(eng[i][1] - eng[j][1])) < 1e-6:
                        bad.append(f"joint: {c} {eng[i][0]} and {eng[j][0]} on the same point")
        # ---- by elimination with both wishbones found (in the fresh detection: at another unit the detection is
        # another one, whose wishbones may be gone)
        for wh in (st.get("wheels") or []) if scale_same else []:
            c = wh["corner"]
            if c in corners and self.base["both_arms"].get(wh["id"]):
                for r in corners[c]["rows"]:
                    if r["status"] in ("proposed", "confirmed") and any("elimination" in e for e in r["evidence"]):
                        bad.append(f"elimination: {c} {r['key']} 'by elimination' though wheel {wh['id']} has both "
                                   "wishbones")
        # ---- the fresh high rows kept: by name in the proposed frame, by point in another (the names change)
        if scale_same and all(topo_same.values()):
            orig = self.frame_original(st)
            pts = [np.asarray(r["point"], float) for cs in corners.values() for r in cs["rows"]
                   if r["point"] is not None and r["status"] != "missing"]
            for (c, k), p in self.base["high"].items():
                if any(float(np.linalg.norm(p - q)) < 1e-6 for q in touched):
                    continue
                if not orig:
                    if not any(float(np.linalg.norm(p - q)) < 1e-6 for q in pts):
                        bad.append(f"kept: {c} {k} of the fresh detection is on no row (frame changed)")
                    continue
                rows = {r["key"]: r for r in (corners.get(c) or {}).get("rows", [])}
                r = rows.get(k)
                if r is None:
                    bad.append(f"kept: {c} {k} is gone")
                elif r["status"] == "missing":
                    bad.append(f"kept: {c} {k} is missing")
                elif r["status"] == "skipped":
                    continue
                elif r["point"] is None or float(np.linalg.norm(np.asarray(r["point"], float) - p)) > 1e-6:
                    bad.append(f"kept: {c} {k} moved ({r['status']} {r['source']} {r['confidence']})")
                elif (st.get("frame") or {}).get("confirmed") and r["confidence"] != "high" and r["source"] in (
                        "detected", "") and r["choice"] < 0:
                    bad.append(f"kept: {c} {k} is no longer high ({r['status']} {r['confidence']}: "
                               f"{(r['evidence'] or [''])[-1][:80]})")
        return bad

    def frame_original(self, st: dict[str, Any]) -> bool:
        fr = st.get("frame") or {}
        return bool(fr) and np.allclose(fr["forward"], self.base["forward"], atol=1e-3) and \
            np.allclose(fr["up"], self.base["up"], atol=1e-3)

    # ------------------------------------------------------------------ one sequence
    def run(self, seed: int, n_steps: int, stop_at_first: bool = True) -> dict[str, Any]:
        rng = random.Random(seed)
        self.restore()
        self.saved = set()
        for i in range(3):
            (self.tmp / f"fuzz_{i}.picks.yaml").unlink(missing_ok=True)
        st = self.state()
        touched: list = []                 # the points of the rows the user changed (physical joints)
        topo_same = {"front": True, "rear": True}
        scale_same = True
        steps: list[dict[str, Any]] = []
        found: list[dict[str, Any]] = []
        for i in range(n_steps):
            path, body, marks = self.action(rng, st)
            before = {}
            for r in marks:
                if isinstance(r, tuple):
                    row = next((x for x in (st.get("corners", {}).get(r[0]) or {}).get("rows", []) if x["key"] == r[1]),
                               None)
                    if row is not None and row["point"] is not None:
                        before[r] = np.asarray(row["point"], float)
            try:
                ok, out = self.do(path, body)
            except Exception as exc:  # noqa: BLE001 - a 500: reported as a violation
                steps.append({"path": path, "body": body, "ok": False, "error": f"{type(exc).__name__}: {exc}"})
                found.append({"step": i, "violations": [f"crash: {type(exc).__name__}: {exc}"],
                              "trace": traceback.format_exc()[-1500:]})
                break
            steps.append({"path": path, "body": body, "ok": ok, **({} if ok else {"error": str(out)[:200]})})
            if ok:
                touched += list(before.values())
                if "*picks" in marks or "*reload" in marks:
                    # an earlier picks file or the file read again: the rows are the user's earlier state; the
                    # points the user changed since the start stay theirs, the rest must be the detection's
                    pass
                if marks & {"*swap", "*flip", "*codes"}:
                    topo_same = {"front": True, "rear": True}       # a new frame proposes the topology again
                if "*scale" in marks:
                    scale_same = float(body.get("scale", 1.0)) == 1.0
                if "*topology" in marks:
                    cur = self.state()
                    if self.frame_original(cur):
                        topo_same = {ax: _same_topology(cur["topology"].get(ax), self.base["topology"].get(ax))
                                     for ax in ("front", "rear")}
                    else:
                        topo_same[body["axle"]] = False
            st = self.state()
            v = self.check(st, touched, topo_same, scale_same)
            if v:
                found.append({"step": i, "violations": v})
                if stop_at_first:
                    break
        return {"seed": seed, "steps": steps, "found": found}


def _same_topology(a: Any, b: Any) -> bool:
    if a is None or b is None:
        return a is b
    def norm(t: Any) -> Any:
        rod = t.get("rod") or {}
        return (t["steering"]["type"], rod.get("type", "none"), rod.get("attach") if rod.get("type") not in (None, "none")
                else None, (t.get("damper") or {}).get("attach"))
    return norm(a) == norm(b)


def summarise(results: list[dict[str, Any]]) -> dict[str, Any]:
    kinds: dict[str, int] = {}
    for r in results:
        for f in r["found"]:
            for v in f["violations"]:
                k = v.split(":")[0]
                kinds[k] = kinds.get(k, 0) + 1
    return {"sequences": len(results), "with_violation": sum(1 for r in results if r["found"]), "by_kind": kinds}


def shortest(results: list[dict[str, Any]], kind: str) -> dict[str, Any] | None:
    best = None
    for r in results:
        for f in r["found"]:
            if any(v.startswith(kind) for v in f["violations"]):
                if best is None or f["step"] < best["step"]:
                    best = {"seed": r["seed"], "step": f["step"], "violations": f["violations"],
                            "steps": r["steps"][:f["step"] + 1]}
                break
    return best


def dumps(x: Any) -> str:
    return json.dumps(x, indent=1, default=str)


__all__ = ["StepFuzz", "summarise", "shortest", "dumps", "face_hits", "LEFT_OF", "RIGHT_OF", "tempfile"]
