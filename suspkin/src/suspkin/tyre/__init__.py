"""Tyre models: the MF 5.2 (MF-Tyre 5.2 / PAC2002) Magic Formula from a ``.tir`` file, with combined slip, camber,
load dependence and first-order relaxation (``suspkin.tyre.mf52``), and the ``.tir`` reader (``suspkin.tyre.tir``).

The repository ships only an invented, clearly labelled synthetic tyre (``data/tyres/synthetic_generic_fs.tir``);
a real tyre fit is read from the user's own disk and never committed (``suspkin/.gitignore``)."""
from pathlib import Path

from suspkin.tyre.mf52 import MF52Tyre, TyreForces, inclination_from_camber, load_tyre
from suspkin.tyre.tir import TirFile, TyreFileError, UnsupportedTyreModel, load_tir, parse_tir

#: the synthetic generic FS tyre (invented coefficients; tests, examples and screenshots only)
SYNTHETIC_TYRE = Path(__file__).resolve().parents[3] / "data" / "tyres" / "synthetic_generic_fs.tir"

__all__ = ["MF52Tyre", "TyreForces", "inclination_from_camber", "load_tyre", "TirFile", "TyreFileError",
           "UnsupportedTyreModel", "load_tir", "parse_tir", "SYNTHETIC_TYRE"]
