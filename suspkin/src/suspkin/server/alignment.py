"""The Alignment panel's engine side (Kinematics tab; docs/alignment.md).

``GET /api/alignment`` gives ``state``: the named setups, the active one, the adjusters of each axle (defaults filled
in) and per corner its settings, whether it follows its axle (linked), the static readouts now and at the CAD
baseline (camber, toe, caster, KPI, ride height, damper length), their difference and each setting in garage units.
``POST /api/alignment`` takes ``{action, ...}`` (``act``) and answers ``{alignment: state, model: describe()}``:

==========  ==================================================================================================
set          ``{corner, settings: {key: value}}``: a linked corner sets its axle (both sides), an unlinked one itself
solve        ``{corner, targets: {camber_deg | toe_deg | ride_height_mm | caster_deg: value}}``: the adjusters that
             reach the targets (``alignment.solve_targets``), applied as ``set``
unlink       ``{corner}``: the corner keeps its current values as its own; ``link`` drops them (back to the axle's)
reset        the active setup back to the CAD baseline (every adjuster as CAD)
select       ``{name}``; ``new`` ``{name, copy?}`` (copy of the active setup unless ``copy`` is false); ``rename``
             ``{name, to}``; ``delete`` ``{name}``; ``note`` ``{note}``
adjusters    ``{axle, adjusters}``: the axle's adjuster declaration (shim size, CAD stack, axis, pitches, caster)
restore      ``{block}``: the whole alignment block (undo and redo)
==========  ==================================================================================================

Every change is validated, applied (the car is rebuilt on the new geometry) and refused, with the car left as it was,
when a corner does not assemble with it. It marks the project changed (saved with File, Save).
"""
from __future__ import annotations

import copy
import math
from typing import Any, Mapping

from suspkin.alignment.adjust import AlignmentError, adjust_corner, corner_readouts, garage_text, solve_targets
from suspkin.alignment.apply import active_setup, settings_text, unlinked_right
from suspkin.alignment.schema import (CORNER_AXLE, NAME_RE, SETTING_KEYS, TARGETS, axle_adjusters, corner_settings,
                                      linked, validate_alignment)

READOUT_KEYS = ("camber_deg", "toe_deg", "caster_deg", "kpi_deg", "ride_height_mm", "damper_length_mm")


def _f(x: Any, nd: int = 6) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


def model_summary(s: Any) -> dict[str, Any]:
    """The alignment line of ``describe()``: active setup, the setups, what it changes, notes."""
    name, st = active_setup(s.alignment)
    from suspkin.alignment.apply import asymmetry
    asym = asymmetry(st)
    right = asym["corners"]
    notes = [f"{ax} axle: {msg}; that axle is shown at its CAD settings" for ax, msg in s.align_error.items()]
    if right:
        notes.append(asym["text"])
    return {"active": name, "setups": list((s.alignment.get("setups") or {}).keys()), "label": settings_text(st),
            "aligned": bool(s.aligned), "unlinked_right": right, "symmetric": asym["accepted"],
            "notes": notes, "dirty": bool(s.project_dirty)}


def _supported(s: Any, axle: str) -> str:
    from suspkin.alignment.apply import left_corner
    hp = left_corner(s.cad_file(axle))
    if hp.topology.suspension != "double_wishbone":
        return f"the adjusters are modelled for the double wishbone, not {hp.topology.suspension.replace('_', ' ')}"
    return ""


def state(s: Any) -> dict[str, Any]:
    """Everything the Alignment panel shows (module docstring)."""
    from suspkin.alignment.apply import left_corner
    s._need()
    name, st = active_setup(s.alignment)
    out: dict[str, Any] = {"active": name, "setups": {k: {"note": (v or {}).get("note", ""),
                                                         "label": settings_text(v or {})}
                                                     for k, v in (s.alignment.get("setups") or {}).items()},
                           "adjusters": {}, "corners": {}, "summary": model_summary(s), "keys": dict(SETTING_KEYS),
                           "targets": dict(TARGETS)}
    for ax in ("front", "rear"):
        adj = axle_adjusters(s.alignment, ax)
        hp = left_corner(s.cad_file(ax))
        why = _supported(s, ax)
        out["adjusters"][ax] = {**adj, "supported": not why, "reason": why,
                                "has_rod": hp.topology.rod is not None, "rod_kind": getattr(hp.topology.rod, "kind", None),
                                "toe_link_kind": "tie rod" if hp.topology.steering == "rack" else "toe link"}
        base = None
        if not why:
            try:
                base = corner_readouts(hp, base=hp)
            except AlignmentError as exc:
                why = str(exc)
        for c in [k for k, a in CORNER_AXLE.items() if a == ax]:
            sett = corner_settings(st, c)
            entry: dict[str, Any] = {"axle": ax, "settings": sett, "linked": linked(st, c), "error": why or ""}
            entry["garage"] = {k: garage_text(k, v, adj) for k, v in sett.items() if k != "caster_mm" or adj["caster"]}
            if base is not None:
                entry["baseline"] = {k: _f(base.get(k)) for k in READOUT_KEYS}
                try:
                    cur = _readouts(s, ax, hp, adj, sett)
                    entry["readouts"] = {k: _f(cur.get(k)) for k in READOUT_KEYS}
                    entry["diff"] = {k: _f(cur[k] - base[k]) for k in READOUT_KEYS
                                     if math.isfinite(cur.get(k, math.nan)) and math.isfinite(base.get(k, math.nan))}
                except AlignmentError as exc:
                    entry["error"] = str(exc)
            out["corners"][c] = entry
    return out


def _readouts(s: Any, ax: str, hp: Any, adj: Mapping[str, Any], sett: Mapping[str, float]) -> dict[str, float]:
    key = (s.generation, ax, tuple(round(sett[k], 12) for k in SETTING_KEYS),
           repr(sorted((k, repr(v)) for k, v in adj.items())))
    cache = s.__dict__.setdefault("_align_cache", {})
    if key not in cache:
        if not any(abs(v) > 1e-12 for v in sett.values()):
            cache[key] = corner_readouts(hp, base=hp)
        else:
            cache[key] = adjust_corner(hp, adj, sett).readouts
        if len(cache) > 256:
            cache.pop(next(iter(cache)))
    return cache[key]


def _num(v: Any, what: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
        raise AlignmentError(f"{what} must be a finite number")
    return float(v)


def _corner(body: Mapping[str, Any]) -> str:
    c = str(body.get("corner", ""))
    if c not in CORNER_AXLE:
        raise AlignmentError(f"unknown corner '{c}' (FL, FR, RL, RR)")
    return c


def _set(st: dict[str, Any], corner: str, values: Mapping[str, float]) -> None:
    ax = CORNER_AXLE[corner]
    if linked(st, corner):
        blk = dict(st.get(ax) or {})
        blk.update(values)
        st[ax] = {k: v for k, v in blk.items() if abs(v) > 1e-12}
        if not st[ax]:
            st.pop(ax)
    else:
        cs = dict(st.get("corners") or {})
        cs[corner] = {**(cs.get(corner) or {}), **values}
        st["corners"] = cs


def act(s: Any, body: Mapping[str, Any]) -> dict[str, Any]:
    """Apply one Alignment panel action (module docstring); refuse it, with the car unchanged, when it does not
    validate or a corner does not assemble with it."""
    from suspkin.server.session import SessionError
    s._need()
    a = str(body.get("action", ""))
    with s._lock:
        block = copy.deepcopy(s.alignment)
        setups = block.setdefault("setups", {})
        name = block.get("active") or "baseline"
        setups.setdefault(name, {})
        created = ""
        if name == "baseline" and a in ("set", "solve", "unlink"):
            # the baseline is the CAD geometry, read-only: the first change makes a new setup from it
            i = 1
            while f"setup {i}" in setups:
                i += 1
            name = created = f"setup {i}"
            setups[name] = {}
            block["active"] = name
        st = setups[name] = dict(setups.get(name) or {})
        solved: dict[str, Any] = {}
        try:
            if a == "set":
                c = _corner(body)
                vals = body.get("settings") or {}
                if not isinstance(vals, Mapping) or not vals:
                    raise AlignmentError("settings must map an adjuster to a value")
                clean = {}
                for k, v in vals.items():
                    if k not in SETTING_KEYS:
                        raise AlignmentError(f"unknown setting '{k}' (known: {', '.join(SETTING_KEYS)})")
                    clean[k] = _num(v, k)
                _set(st, c, clean)
            elif a == "solve":
                from suspkin.alignment.apply import left_corner
                c = _corner(body)
                tg = body.get("targets") or {}
                if not isinstance(tg, Mapping) or not tg:
                    raise AlignmentError("targets must map a readout (camber_deg, toe_deg, ride_height_mm, "
                                         "caster_deg) to a value")
                tg = {k: _num(v, k) for k, v in tg.items()}
                ax = CORNER_AXLE[c]
                adj = axle_adjusters(block, ax)
                res = solve_targets(left_corner(s.cad_file(ax)), adj, corner_settings(st, c), tg)
                keys = {TARGETS[k] for k in tg}
                vals = {k: res["settings"][k] for k in keys}
                _set(st, c, vals)
                solved = {"settings": vals, "garage": {k: garage_text(k, v, adj) for k, v in vals.items()},
                          "readouts": {k: _f(res["readouts"].get(k)) for k in READOUT_KEYS},
                          "iterations": res["iterations"]}
            elif a == "unlink":
                c = _corner(body)
                full = corner_settings(st, c)
                cs = dict(st.get("corners") or {})
                cs[c] = {k: v for k, v in full.items()}
                st["corners"] = cs
            elif a == "link":
                c = _corner(body)
                cs = dict(st.get("corners") or {})
                cs.pop(c, None)
                if cs:
                    st["corners"] = cs
                else:
                    st.pop("corners", None)
            elif a == "symmetric":
                # the user's choice for unlinked right corners: use the left setting for both sides (the kinematic
                # model and the simulation are symmetric); false withdraws it
                if body.get("accept", True):
                    st["symmetric"] = True
                else:
                    st.pop("symmetric", None)
            elif a == "reset":
                note = st.get("note")
                st.clear()
                if note:
                    st["note"] = note
            elif a == "select":
                nm = str(body.get("name", ""))
                if nm not in setups:
                    raise AlignmentError(f"no setup named '{nm}'")
                block["active"] = nm
            elif a == "new":
                nm = str(body.get("name", "")).strip()
                if nm == "baseline":
                    raise AlignmentError("'baseline' is the CAD geometry: pick another name")
                if not NAME_RE.match(nm):
                    raise AlignmentError("a setup name is 1 to 40 letters, digits, spaces, '-', '_' or '.'")
                if nm in setups:
                    raise AlignmentError(f"a setup named '{nm}' exists already")
                setups[nm] = copy.deepcopy(st) if body.get("copy", True) else {}
                setups[nm].pop("note", None)
                block["active"] = nm
            elif a == "rename":
                old, new = str(body.get("name", "")), str(body.get("to", "")).strip()
                if old == "baseline" or new == "baseline":
                    raise AlignmentError("the baseline is the CAD geometry: it keeps its name")
                if old not in setups:
                    raise AlignmentError(f"no setup named '{old}'")
                if not NAME_RE.match(new) or (new in setups and new != old):
                    raise AlignmentError(f"'{new}' is not a free setup name")
                block["setups"] = {(new if k == old else k): v for k, v in setups.items()}
                if block.get("active") == old:
                    block["active"] = new
            elif a == "delete":
                nm = str(body.get("name", ""))
                if nm == "baseline":
                    raise AlignmentError("the baseline is the CAD geometry: it cannot be deleted")
                if nm not in setups:
                    raise AlignmentError(f"no setup named '{nm}'")
                if len(setups) == 1:
                    raise AlignmentError("the last setup cannot be deleted")
                setups.pop(nm)
                if block.get("active") == nm:
                    block["active"] = "baseline" if "baseline" in setups else next(iter(setups))
            elif a == "note":
                if name == "baseline":
                    raise AlignmentError("the baseline is the CAD geometry: select or make a setup to note")
                note = str(body.get("note", ""))
                if note:
                    st["note"] = note
                else:
                    st.pop("note", None)
            elif a == "adjusters":
                ax = str(body.get("axle", ""))
                if ax not in ("front", "rear"):
                    raise AlignmentError("axle must be front or rear")
                spec = body.get("adjusters")
                if not isinstance(spec, Mapping):
                    raise AlignmentError("adjusters must be a mapping")
                # merged into the axle's declaration: a key the form does not show (a range, an axis) is kept; a null
                # adjuster (caster: null) or a null key removes it
                adjs = copy.deepcopy(dict(block.get("adjusters") or {}))
                cur = dict(adjs.get(ax) or {})
                for name, v in spec.items():
                    if v is None or v is False:
                        cur.pop(name, None)
                    elif isinstance(v, Mapping):
                        base = dict(cur.get(name) or {}) if isinstance(cur.get(name), Mapping) else {}
                        for kk, vv in v.items():
                            if vv is None:
                                base.pop(kk, None)
                            else:
                                base[kk] = vv
                        cur[name] = base
                    else:
                        cur[name] = v
                adjs[ax] = cur
                block["adjusters"] = adjs
            elif a == "restore":
                blk = body.get("block")
                if not isinstance(blk, Mapping):
                    raise AlignmentError("block must be the alignment block")
                block = copy.deepcopy(dict(blk))
                block.setdefault("setups", {}).setdefault(block.get("active") or "baseline", {})
            else:
                raise AlignmentError(f"unknown action '{a}' (set, solve, unlink, link, symmetric, reset, select, new, "
                                     "rename, delete, note, adjusters, restore)")
            issues = validate_alignment(block)
            if issues:
                raise AlignmentError("; ".join(issues))
        except AlignmentError as exc:
            raise SessionError(str(exc)) from None
        before = s.alignment
        proj_before = copy.deepcopy(s.project.alignment) if s.project is not None else None

        def _back() -> None:
            s.alignment = before
            if s.project is not None:
                s.project.alignment = proj_before
            s._rebuild()
        s.alignment = block
        # the project's block too, before the rebuild: a car with no point moved by the setup (the baseline) is built
        # from the project (``project_vehicle``), which applies the project's active setup (0.3.2 fix: an undo back
        # to the baseline kept the vehicle model of the setup undone)
        if s.project is not None:
            s.project.alignment = copy.deepcopy(block)
        s._rebuild()
        bad = dict(s.align_error)
        if bad:
            _back()
            raise SessionError("The setting was refused: " + "; ".join(f"{ax} axle: {m}" for ax, m in bad.items()))
        # a right corner whose own values do not assemble is refused too (it is not in the kinematic model)
        from suspkin.alignment.apply import left_corner
        for c in ("FR", "RR"):
            _, st2 = active_setup(block)
            if not linked(st2, c):
                ax = CORNER_AXLE[c]
                try:
                    adjust_corner(left_corner(s.cad_file(ax)), axle_adjusters(block, ax), corner_settings(st2, c))
                except AlignmentError as exc:
                    _back()
                    raise SessionError(f"The setting was refused: {c}: {exc}") from None
        s.project_dirty = True
        return {"alignment": state(s), "model": s.describe(), "solved": solved, "before": before,
                "block": copy.deepcopy(block), "created": created}


__all__ = ["READOUT_KEYS", "act", "model_summary", "state"]
