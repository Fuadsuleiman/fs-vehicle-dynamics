"""Rank decisions and redundancy detection (s06 "Redundant constraints", "Linear algebra"): SVD with a
tolerance relative to the largest singular value, and pivoted QR of Jᵀ to name the redundant rows."""
from __future__ import annotations

import numpy as np
import scipy.linalg as sla
from numpy.typing import ArrayLike


def singular_values(J: ArrayLike) -> np.ndarray:
    """Singular values, largest first. LAPACK's default divide-and-conquer driver (gesdd) can report "SVD did not
    converge" on an exactly rank-deficient matrix with some BLAS builds (seen with Windows OpenBLAS on a duplicated
    link); the slower QR-iteration driver (gesvd) is then used. A non-finite matrix still raises."""
    J = np.atleast_2d(np.asarray(J, dtype=float))
    try:
        return np.linalg.svd(J, compute_uv=False)
    except np.linalg.LinAlgError:
        bad = ~np.isfinite(J)
        if bad.any():
            r, c = np.nonzero(bad)
            raise np.linalg.LinAlgError(f"the matrix has {int(bad.sum())} non-finite entries (rows "
                                        f"{sorted(set(r.tolist()))[:8]}, columns {sorted(set(c.tolist()))[:8]})") from None
    try:
        return sla.svd(J, compute_uv=False, lapack_driver="gesvd")
    except np.linalg.LinAlgError:
        pass
    # last resort, no iteration that can fail to converge: |diag R| of QR with column pivoting (geqp3) reveals the
    # rank like the singular values do, and bounds them (|R_00| <= sigma_max); seen needed on Windows CI runners
    R = sla.qr(J, mode="r", pivoting=True)[0]
    d = np.abs(np.diag(R))
    return np.sort(d)[::-1]


def numerical_rank(J: ArrayLike, rtol: float = 1e-9) -> int:
    """Rank of J: number of singular values above rtol · σ_max (scale-aware; scale rows first)."""
    J = np.atleast_2d(np.asarray(J, dtype=float))
    if J.size == 0:
        return 0
    s = singular_values(J)
    return int(np.sum(s > rtol * s[0])) if s[0] > 0 else 0


def redundant_rows(J: ArrayLike, rtol: float = 1e-9) -> list[int]:
    """Rows of J left out of the pivot set by QR with column pivoting of Jᵀ (s06: "Pivoted QR of Jᵀ
    leaves exactly that row out of the pivot set"). Empty when J has full row rank."""
    J = np.atleast_2d(np.asarray(J, dtype=float))
    r = numerical_rank(J, rtol)
    _, _, piv = sla.qr(J.T, pivoting=True, mode="economic")
    return sorted(int(i) for i in piv[r:])
