"""Reader for MF-Tyre / Pacejka ``.tir`` tyre property files (the TNO / MSC TeimOrbit format).

A ``.tir`` file is a set of ``[SECTION]`` blocks of ``KEY = value`` lines; ``$`` and ``!`` start comments, strings are
quoted, and a few sections (``[SHAPE]``, ``[FZ_LOAD_CURVE]`` …) hold a table of bare numbers under a ``{header}`` line.

What is accepted (``tyre_model`` names it):

* **MF 5.2** (MF-Tyre 5.x and MSC's PAC2002 key set): ``PROPERTY_FILE_FORMAT`` 'MF_05', 'MF_52', 'MF5.2',
  'PAC2002' or 'MF-TYRE', or ``FITTYP`` 5, 6 or 52. Keys missing from the file take the MF5.2 defaults: scaling
  factors 1, every other coefficient 0 (so a PAC2002 file without PHY3, or an MF 5.2 file without the PAC2002 extras,
  both load).
* **MF 6.1** (``FITTYP`` 61, 'MF_61' …) with ``accept_mf61=True`` (what ``suspkin.tyre.load_tyre`` passes): the file is
  read as ``tyre_model`` 'MF61' and evaluated by ``suspkin.tyre.mf61`` (pressure terms, the 6.1 camber terms). A
  plain ``parse_tir`` / ``load_tir`` still refuses it, because the MF 5.2 class cannot evaluate its equations.
* **MF 6.2** (``FITTYP`` 62), and MF 6.1 without ``accept_mf61``, are *refused* by default; ``allow_mf6=True``
  evaluates such a file with the 5.2 equations at its nominal pressure and records that approximation in
  ``warnings``.
* Everything else (PAC89, PAC94, Fiala, the 5.0-era 'MF_04', MF-Swift with a contact model, FTire, user models) is
  refused with ``UnsupportedTyreModel`` naming what was found.

Units: the ``[UNITS]`` block must give LENGTH meter (or mm, converted), FORCE newton, ANGLE radians (or degrees,
converted for the range keys only), TIME second and PRESSURE pascal (or kPa, bar, psi: converted); anything else is
refused. Values are returned in SI (m, N, rad, Pa).

This module holds no coefficient values: a tyre is a file, the user's own on the user's disk or one of the few that
come with suspkin (``data/tyres/README.md``).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

#: keys whose value is a length (m) and is converted when ``[UNITS] LENGTH`` is mm
LENGTH_KEYS = {"UNLOADED_RADIUS", "WIDTH", "RIM_RADIUS", "RIM_WIDTH", "LONGVL", "VXLOW"}
#: keys that are a stiffness (N/m) or damping (N s/m)
PER_LENGTH_KEYS = {"VERTICAL_STIFFNESS", "VERTICAL_DAMPING"}
#: range keys in angle units
ANGLE_KEYS = {"ALPMIN", "ALPMAX", "CAMMIN", "CAMMAX"}
#: pressure keys (Pa), converted from the [UNITS] PRESSURE unit
PRESSURE_KEYS = {"NOMPRES", "INFLPRES", "PRESMIN", "PRESMAX"}
PRESSURE_UNITS = {"pascal": 1.0, "pa": 1.0, "n/m2": 1.0, "n/m^2": 1.0, "n/m**2": 1.0, "n/m²": 1.0, "kpa": 1e3, "kilopascal": 1e3, "bar": 1e5, "psi": 6894.757293168}

MF52_FORMATS = {"MF_05", "MF_52", "MF5.2", "MF52", "PAC2002", "MF-TYRE", "MF_TYRE", "MFTYRE", "PAC_2002"}
MF6_FORMATS = {"MF_61", "MF_62", "MF6.1", "MF6.2", "MF61", "MF62", "PAC_MF61", "MF-SWIFT_61"}
MF52_FITTYP = {5, 6, 52}
MF6_FITTYP = {61, 62}
MF61_FORMATS = {"MF_61", "MF6.1", "MF61", "PAC_MF61", "MF-SWIFT_61"}


class TyreFileError(ValueError):
    """A ``.tir`` file that cannot be read (syntax, units, missing essentials)."""


class UnsupportedTyreModel(TyreFileError):
    """A tyre model this reader does not evaluate (named in the message)."""


@dataclass
class TirFile:
    """A parsed ``.tir``: ``params`` (KEY -> float or str, upper-case keys, SI units), ``sections`` (section name ->
    its keys), ``tables`` (section name -> rows of numbers), the detected ``tyre_model`` and ``warnings``."""

    params: dict[str, Any]
    sections: dict[str, list[str]] = field(default_factory=dict)
    tables: dict[str, list[list[float]]] = field(default_factory=dict)
    tyre_model: str = "MF52"
    source: str = "<text>"
    warnings: list[str] = field(default_factory=list)
    header_comments: list[str] = field(default_factory=list)

    def get(self, key: str, default: Any = None) -> Any:
        return self.params.get(key.upper(), default)

    def num(self, key: str, default: float = 0.0) -> float:
        """Numeric value of ``key`` (``default`` when absent)."""
        v = self.params.get(key.upper(), default)
        try:
            return float(v)
        except (TypeError, ValueError) as exc:
            raise TyreFileError(f"{self.source}: {key} must be a number") from exc

    @property
    def use_mode(self) -> int:
        return int(self.num("USE_MODE", 14))

    @property
    def tyre_side(self) -> str:
        return str(self.get("TYRESIDE", "LEFT")).strip().upper()


_LINE = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.*?)\s*$")


def _strip_comment(s: str) -> str:
    """Remove a trailing ``$`` or ``!`` comment that is not inside quotes."""
    out, q = [], None
    for ch in s:
        if q:
            out.append(ch)
            if ch == q:
                q = None
            continue
        if ch in "'\"":
            q = ch
            out.append(ch)
            continue
        if ch in "$!":
            break
        out.append(ch)
    return "".join(out).strip()


def _value(raw: str) -> Any:
    raw = raw.strip()
    if len(raw) >= 2 and raw[0] in "'\"" and raw[-1] == raw[0]:
        return raw[1:-1].strip()
    try:
        return float(raw.replace("D", "E").replace("d", "e"))
    except ValueError:
        return raw


def parse_tir(text: str, source: str = "<text>", allow_mf6: bool = False, accept_mf61: bool = False) -> TirFile:
    """Parse ``.tir`` text. Raises ``TyreFileError`` / ``UnsupportedTyreModel`` (see the module docstring)."""
    params: dict[str, Any] = {}
    sections: dict[str, list[str]] = {}
    tables: dict[str, list[list[float]]] = {}
    comments: list[str] = []
    sec = ""
    for n, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if not s:
            continue
        if s[0] in "!$":
            if s[0] == "!" and not sections:
                comments.append(s[1:].strip())
            continue
        if s.startswith("["):
            m = re.match(r"^\[\s*([A-Za-z0-9_ ]+?)\s*\]", s)
            if not m:
                raise TyreFileError(f"{source}: line {n}: not a valid section header")
            sec = m.group(1).upper().replace(" ", "_")
            sections.setdefault(sec, [])
            continue
        if s.startswith("{"):
            tables.setdefault(sec, [])
            continue
        body = _strip_comment(s)
        if not body:
            continue
        m = _LINE.match(body)
        if m:
            key = m.group(1).upper()
            params[key] = _value(m.group(2))
            sections.setdefault(sec, []).append(key)
            continue
        try:
            row = [float(x.replace("D", "E")) for x in body.split()]
        except ValueError as exc:
            raise TyreFileError(f"{source}: line {n} is neither KEY = value nor a table row: not a .tir file?") from None
        tables.setdefault(sec, []).append(row)
    tf = TirFile(params, sections, tables, source=source, header_comments=comments)
    _check_units(tf)
    tf.tyre_model = _detect_model(tf, allow_mf6, accept_mf61)
    _check_pressure_unit(tf)
    _check_essentials(tf)
    return tf


def load_tir(path: str | Path, allow_mf6: bool = False, accept_mf61: bool = False) -> TirFile:
    """Read a ``.tir`` file from disk (see ``parse_tir``)."""
    p = Path(path)
    try:
        text = p.read_text(errors="replace", encoding="utf-8")
    except OSError as exc:
        raise TyreFileError(f"{p}: {exc}") from exc
    return parse_tir(text, str(p), allow_mf6, accept_mf61)


def _unit(tf: TirFile, key: str, default: str) -> str:
    return str(tf.params.get(key, default)).strip().lower()


def _check_units(tf: TirFile) -> None:
    length, force = _unit(tf, "LENGTH", "meter"), _unit(tf, "FORCE", "newton")
    angle, time = _unit(tf, "ANGLE", "radians"), _unit(tf, "TIME", "second")
    if force not in {"newton", "n"}:
        raise TyreFileError(f"{tf.source}: [UNITS] FORCE is not supported (newton only)")
    if time not in {"second", "sec", "s"}:
        raise TyreFileError(f"{tf.source}: [UNITS] TIME is not supported (second only)")
    if length in {"mm", "millimeter", "millimetre"}:
        for k in LENGTH_KEYS:
            if isinstance(tf.params.get(k), float):
                tf.params[k] *= 1e-3
        for k in PER_LENGTH_KEYS:
            if isinstance(tf.params.get(k), float):
                tf.params[k] *= 1e3
        tf.warnings.append("lengths converted from mm to m")
    elif length not in {"meter", "metre", "m"}:
        raise TyreFileError(f"{tf.source}: [UNITS] LENGTH is not supported (meter or mm)")
    if angle in {"deg", "degree", "degrees"}:
        for k in ANGLE_KEYS:
            if isinstance(tf.params.get(k), float):
                tf.params[k] = math.radians(tf.params[k])
    elif angle not in {"radians", "radian", "rad"}:
        raise TyreFileError(f"{tf.source}: [UNITS] ANGLE is not supported (radians or degrees)")


def _check_pressure_unit(tf: TirFile) -> None:
    """Convert the pressures to Pa. Only MF 6.x evaluates pressure, so an unlisted [UNITS] PRESSURE is an error
    there and a warning (pressures left as written, unused) in an MF 5.2 file."""
    pres = _unit(tf, "PRESSURE", "pascal")
    if pres not in PRESSURE_UNITS:
        if tf.tyre_model in ("MF61", "MF6_AS_MF52"):
            raise TyreFileError(f"{tf.source}: [UNITS] PRESSURE is not supported (pascal, N/m2, kPa, bar or psi)")
        tf.warnings.append(f"[UNITS] PRESSURE '{pres}' is not a known unit: the file's pressures are not used "
                           f"(MF 5.2 has no pressure terms)")
        return
    for k in PRESSURE_KEYS:
        if isinstance(tf.params.get(k), float):
            tf.params[k] *= PRESSURE_UNITS[pres]


def _detect_model(tf: TirFile, allow_mf6: bool, accept_mf61: bool = False) -> str:
    fmt = re.sub(r"[^A-Z0-9_.\-]", "", str(tf.params.get("PROPERTY_FILE_FORMAT", "")).strip().upper())[:16]
    fit = tf.params.get("FITTYP")
    fit_i = int(fit) if isinstance(fit, float) and math.isfinite(fit) else None
    is6 = fmt in MF6_FORMATS or fit_i in MF6_FITTYP
    is61 = fit_i == 61 or (fit_i != 62 and fmt in MF61_FORMATS)
    if is6 and is61 and accept_mf61:
        return "MF61"
    is52 = fmt in MF52_FORMATS or (fit_i in MF52_FITTYP and not fmt) or (fit_i in MF52_FITTYP and fmt in MF52_FORMATS)
    if is6:
        if not allow_mf6:
            raise UnsupportedTyreModel(
                f"{tf.source}: this is an MF 6.x file (PROPERTY_FILE_FORMAT {fmt or '-'}, FITTYP {fit_i}). suspkin "
                f"evaluates MF 5.2 (MF-Tyre 5.2 / PAC2002) only: MF 6.1 adds inflation-pressure terms and a "
                f"different cornering-stiffness law. Load it with allow_mf6=True to evaluate it with the 5.2 "
                f"equations at its nominal pressure (an approximation, reported as a warning).")
        tf.warnings.append("MF 6.x file evaluated with the MF 5.2 equations at its nominal pressure: the pressure "
                           "terms (PPX*, PPY*, PPZ*, PPMX*), PKY4-PKY7, PECP* and the turn-slip set are ignored")
        return "MF6_AS_MF52"
    if is52 or (not fmt and fit_i is None and "PCY1" in tf.params):
        if not fmt and fit_i is None:
            tf.warnings.append("no PROPERTY_FILE_FORMAT or FITTYP: assumed MF 5.2 from the coefficient names")
        return "MF52"
    raise UnsupportedTyreModel(
        f"{tf.source}: unsupported tyre model (PROPERTY_FILE_FORMAT {fmt or '-'}, FITTYP {fit_i}). suspkin reads "
        f"MF 5.2 / PAC2002 .tir files ('MF_05', 'MF_52', 'PAC2002', FITTYP 5, 6 or 52); PAC89, PAC94, Fiala, "
        f"MF-Swift contact models and FTire are not evaluated.")


def _check_essentials(tf: TirFile) -> None:
    for k in ("UNLOADED_RADIUS", "FNOMIN"):
        v = tf.params.get(k)
        if not isinstance(v, float) or not (v > 0 and math.isfinite(v)):
            raise TyreFileError(f"{tf.source}: {k} must be a positive number")
    for k in ("PCY1", "PDY1", "PKY1"):
        if not isinstance(tf.params.get(k), float):
            raise TyreFileError(f"{tf.source}: lateral coefficient {k} is missing: not an MF tyre file")
    if not isinstance(tf.params.get("VERTICAL_STIFFNESS"), float):
        tf.warnings.append("no VERTICAL_STIFFNESS: the vertical stiffness must be given in the setup")
    um = tf.use_mode
    if um % 10 not in (3, 4):
        tf.warnings.append(f"USE_MODE {um}: the file does not declare both Fx and Fy; the simulator evaluates "
                           f"combined Fx and Fy anyway and the missing direction uses whatever coefficients exist")
