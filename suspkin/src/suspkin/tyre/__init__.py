"""Tyre models: the MF 5.2 (MF-Tyre 5.2 / PAC2002) Magic Formula from a ``.tir`` file, with combined slip, camber,
load dependence and first-order relaxation (``suspkin.tyre.mf52``), MF 6.1 with the inflation-pressure and 6.1 camber
terms (``suspkin.tyre.mf61``), a lumped tyre thermal model (``suspkin.tyre.thermal``) and the ``.tir`` reader
(``suspkin.tyre.tir``). ``load_tyre`` picks the model from the file's FITTYP / PROPERTY_FILE_FORMAT.

The repository ships invented, clearly labelled synthetic tyres (``data/tyres/synthetic_generic_fs.tir``, MF 5.2,
and ``data/tyres/synthetic_generic_fs_mf61.tir``, MF 6.1) and one tyre from the open literature, published under
CC BY 4.0 with its source in its header (``data/tyres/fs_tyre_harsh_shyrokau_2019.tir``, ``data/tyres/README.md``).
A team's own tyre fit is read from the user's own disk and never committed (``suspkin/.gitignore``)."""
import os
from pathlib import Path
from typing import Any, Mapping

from suspkin.tyre.mf52 import MF52Tyre, TyreForces, inclination_from_camber
from suspkin.tyre.mf61 import MF61Tyre
from suspkin.tyre.tir import TirFile, TyreFileError, UnsupportedTyreModel, load_tir, parse_tir

#: the synthetic generic FS tyres (invented coefficients; tests, examples and screenshots only)
#: (``SUSPKIN_DATA`` first: in the frozen desktop sidecar the data folder is bundled away from the package)
_DATA_DIR = Path(os.environ["SUSPKIN_DATA"]) if os.environ.get("SUSPKIN_DATA") and \
    (Path(os.environ["SUSPKIN_DATA"]) / "tyres" / "synthetic_generic_fs.tir").is_file() \
    else Path(__file__).resolve().parents[3] / "data"
SYNTHETIC_TYRE = _DATA_DIR / "tyres" / "synthetic_generic_fs.tir"
SYNTHETIC_TYRE_MF61 = SYNTHETIC_TYRE.with_name("synthetic_generic_fs_mf61.tir")


def tyre_from_tir(tir: TirFile, scaling: Mapping[str, float] | None = None,
                  vertical_stiffness_N_per_m: float | None = None, pressure_Pa: float | None = None) -> Any:
    """The model a parsed file selects: ``MF61Tyre`` for an MF 6.1 file (at ``pressure_Pa``), else ``MF52Tyre``."""
    if tir.tyre_model == "MF61":
        return MF61Tyre(tir, dict(scaling or {}), vertical_stiffness_N_per_m, pressure_Pa)
    return MF52Tyre(tir, dict(scaling or {}), vertical_stiffness_N_per_m)


def load_tyre(path: str | Path, scaling: Mapping[str, float] | None = None, allow_mf6: bool = False,
              vertical_stiffness_N_per_m: float | None = None, pressure_Pa: float | None = None) -> Any:
    """Read a ``.tir`` and build its model: MF 6.1 files (FITTYP 61, 'MF_61') with ``MF61Tyre`` at ``pressure_Pa``
    (None: the file's INFLPRES), MF 5.2 / PAC2002 files with ``MF52Tyre``; ``allow_mf6`` evaluates an MF 6.2 file
    with the 5.2 equations (an approximation, reported as a warning). ``scaling`` overrides λ factors."""
    return tyre_from_tir(load_tir(path, allow_mf6, accept_mf61=True), scaling, vertical_stiffness_N_per_m,
                         pressure_Pa)


__all__ = ["MF52Tyre", "MF61Tyre", "TyreForces", "inclination_from_camber", "load_tyre", "tyre_from_tir", "TirFile",
           "TyreFileError", "UnsupportedTyreModel", "load_tir", "parse_tir", "SYNTHETIC_TYRE", "SYNTHETIC_TYRE_MF61"]
