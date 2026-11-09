"""Geometry primitives: skew matrix, tripod (Dixon Points3S), Points2SHP, perch / rigid-body evaluation."""
from suspkin.geometry.primitives import column_normalised_cond, foot_on_axis, skew, triple_product
from suspkin.geometry.tripod import TripodResult, points2shp, points3s

__all__ = [
    "skew",
    "triple_product",
    "foot_on_axis",
    "column_normalised_cond",
    "points3s",
    "points2shp",
    "TripodResult",
]
