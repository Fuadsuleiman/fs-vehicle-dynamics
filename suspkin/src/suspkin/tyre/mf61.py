"""Pacejka Magic Formula 6.1 (MF-Tyre 6.1, Pacejka 2012 *Tire and Vehicle Dynamics* 3rd ed. §4.3.2): the MF 5.2
model of ``suspkin.tyre.mf52`` with the 6.1 additions. A ``.tir`` with ``FITTYP = 61`` (or 'MF_61') selects it
(``suspkin.tyre.load_tyre``).

What 6.1 adds and how it is evaluated here (dpi = (p − p0)/p0, p the inflation pressure, p0 = NOMPRES):

* **inflation pressure**: K_xκ × (1 + PPX1 dpi + PPX2 dpi²); μx × (1 + PPX3 dpi + PPX4 dpi²);
  K_yα = PKY1 F′z0 (1 + PPY1 dpi)(1 − PKY3 |γ|) sin(PKY4 atan(Fz / ((PKY2 + PKY5 γ²)(1 + PPY2 dpi) F′z0)));
  μy × (1 + PPY3 dpi + PPY4 dpi²); K_yγ0 × (1 + PPY5 dpi); the trail D_t0 × (1 − PPZ1 dpi); the residual moment's
  camber term × (1 + PPZ2 dpi); the overturning camber term QSX2 γ (1 + PPMX1 dpi); rolling resistance
  × (p/p0)^QSY8; the vertical stiffness × (1 + PFZ1 dpi). The pressure is a setup value (``tyre.pressure_kPa``),
  default the file's INFLPRES (else NOMPRES).
* **camber (6.1 form)**: camber stiffness K_yγ0 = Fz (PKY6 + PKY7 dfz)(1 + PPY5 dpi) λKyγ with the camber force
  S_Vyγ = Fz (PVY3 + PVY4 dfz) γ λKyγ λ′μy and the shift S_Hy = (PHY1 + PHY2 dfz) λHy + (K_yγ0 γ − S_Vyγ)/K_yα
  (6.1 has no PHY3); E_y × (1 + PEY5 γ² − (PEY3 + PEY4 γ) sgn α_y); B_t × (1 + QBZ5 |γ| + QBZ6 γ²) (no QBZ4);
  D_t × (1 + QDZ3 |γ| + QDZ4 γ²); D_r camber term + (QDZ10 + QDZ11 dfz)|γ| γ; combined slip B_xα + RBX3 γ²,
  B_yκ + RBY4 γ²; M_x with QSX4…QSX11; M_y = −R0 Fz0 λMy {QSY1 + QSY2 Fx/Fz0 + QSY3 |Vx/Vref| + QSY4 (Vx/Vref)⁴
  + (QSY5 + QSY6 Fz/Fz0) γ²} (Fz/Fz0)^QSY7 (p/p0)^QSY8 (eq. 4.E70: led by Fz0, so the load law is QSY7; QSY7 = 1
  is MF 5.2's R0 Fz lead).
* **λ′μ** = A_μ λ*μ / (1 + (A_μ − 1) λ*μ), A_μ = 10, on the vertical shifts (6.1 eq. 4.E8). No speed-dependent
  friction (LMUV is read and not used).
* **turn slip**: off (every ζ factor is 1). A file's PDXP*, PDYP*, PKYP*, PHYP*, PECP*, QDTP*, QCRP*, QBRP*,
  QDRP* coefficients are not used, and the reader says so.
* **relaxation lengths** as for 5.2 (PTX1–PTX3, PTY1–PTY2); a 6.1 file without them uses σ = K/C from
  LONGITUDINAL_STIFFNESS, LATERAL_STIFFNESS (with PCFX1, PCFY1 pressure terms).

Input convention: as the 5.2 implementation in this package, the slip angle and the inclination enter as angles
(rad; the TNO equations write tan α and sin γ, which differ by under 0.4 % below 6°), and the combined-slip
equivalent angles of the aligning moment are formed as atan(√(tan² α_t + (K_xκ/K_yα)² κ²)). So with the pressure at
NOMPRES and every 6.1-only coefficient at its neutral value (zero, PKY4 = 2, QSY7 = 1), the model gives exactly the MF 5.2
result of the same coefficients whenever the 5.2 file has PHY3 = PVY3 = PVY4 = QBZ4 = 0 and QDZ3 γ ≥ 0, and at zero
camber for any 5.2 coefficients (``tests/unit/test_mf61.py``, docs/dynamics_validation.md §12).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import ArrayLike

from suspkin.tyre.mf52 import COEFF_KEYS, EPS, NEUTRAL, SCALING_KEYS, Arr, MF52Tyre, TyreForces

#: MF 6.1 coefficients beyond the 5.2 set
COEFF61_EXTRA = ("PPX1", "PPX2", "PPX3", "PPX4", "PPY1", "PPY2", "PPY3", "PPY4", "PPY5", "PPZ1", "PPZ2", "PPMX1",
                 "PFZ1", "PKY4", "PKY5", "PKY6", "PKY7", "PEY5", "RBX3", "RBY4", "QBZ6", "QDZ10", "QDZ11",
                 "QSX4", "QSX5", "QSX6", "QSX7", "QSX8", "QSX9", "QSX10", "QSX11", "QSY5", "QSY6", "QSY7", "QSY8",
                 "PCFX1", "PCFY1")
#: 5.2 coefficients that MF 6.1 does not have (read as 0 and reported when a 6.1 file sets them)
NOT_IN_61 = ("PHY3", "QBZ4")
COEFF61 = tuple(k for k in COEFF_KEYS if k not in NOT_IN_61) + COEFF61_EXTRA + NOT_IN_61
SCALING61 = SCALING_KEYS + ("LKYC", "LKZC", "LMUV", "LMP")
#: neutral values of the 6.1 additions: the ones that reduce 6.1 to 5.2 (PKY4 = 2; QSY7 = 1, the 5.2 load law of M_y)
NEUTRAL61 = {**NEUTRAL, "PKY4": 2.0, "QSY7": 1.0}
TURN_SLIP_PREFIXES = ("PDXP", "PDYP", "PKYP", "PHYP", "PECP", "QDTP", "QCRP", "QBRP", "QDRP")
A_MU = 10.0
#: 6.1 coefficients that are zero (PKY4 = 2, QSY7 = 1) in a model equivalent to MF 5.2
SIX1_ONLY = tuple(k for k in COEFF61_EXTRA if k not in ("PCFX1", "PCFY1"))


def _lam_prime(lam: float) -> float:
    return A_MU * lam / (1.0 + (A_MU - 1.0) * lam)


@dataclass
class MF61Tyre(MF52Tyre):
    """An MF 6.1 tyre from a ``TirFile`` (``tyre_model`` 'MF61'). ``pressure_Pa`` is the inflation pressure (None:
    the file's INFLPRES, else NOMPRES). Interface as ``MF52Tyre`` (the simulator, QSS and driver use either)."""

    pressure_Pa: float | None = None

    _coeff_keys = COEFF61
    _scaling_keys = SCALING61
    _neutral = NEUTRAL61

    def __post_init__(self) -> None:
        super().__post_init__()
        t = self.tir
        self.p0 = t.num("NOMPRES", 0.0)
        p = self.pressure_Pa if self.pressure_Pa not in (None, "") else t.num("INFLPRES", self.p0)
        self.p = float(p)
        if self.p0 <= 0.0:
            if any(self.c.get(k, 0.0) for k in ("PPX1", "PPX2", "PPX3", "PPX4", "PPY1", "PPY2", "PPY3", "PPY4",
                                                "PPY5", "PPZ1", "PPZ2", "PPMX1", "PFZ1")):
                raise ValueError(f"{t.source}: MF 6.1 pressure coefficients need NOMPRES > 0")
            self.p0 = self.p if self.p > 0 else 1.0
            self.p = self.p0
        if not (self.p > 0 and math.isfinite(self.p)):
            raise ValueError(f"inflation pressure must be > 0 Pa, got {self.p}")
        self.dpi = (self.p - self.p0) / self.p0
        pmin, pmax = t.num("PRESMIN", 0.0), t.num("PRESMAX", 0.0)
        self.pressure_range = (pmin, pmax) if pmax > pmin > 0 else None
        self.pressure_warning = ""
        if self.pressure_range and not (pmin <= self.p <= pmax):
            self.pressure_warning = (f"inflation pressure {self.p / 1e3:.0f} kPa is outside the file's fitted range "
                                     f"{pmin / 1e3:.0f} to {pmax / 1e3:.0f} kPa: the pressure terms are extrapolated")
        # vertical stiffness with pressure (6.1 PFZ1), unless the setup gives its own
        if not self.vertical_stiffness_N_per_m:
            self.Cz = self.Cz * (1.0 + self.c["PFZ1"] * self.dpi)
        for k in NOT_IN_61:
            if self.c[k] != 0.0:
                msg = f"{k} is an MF 5.2 coefficient that MF 6.1 does not have: it is not used"
                if msg not in t.warnings:
                    t.warnings.append(msg)
            self.c[k] = 0.0
            setattr(self, k, 0.0)
        ts = sorted(k for k in t.params if k.startswith(TURN_SLIP_PREFIXES))
        msg = "turn slip is off: the file's turn-slip coefficients are not used"
        if ts and msg not in t.warnings:
            t.warnings.append(msg)
        self.no_sigma_kappa = self.no_sigma_kappa and not t.num("LONGITUDINAL_STIFFNESS", 0.0)

    # ------------------------------------------------------------------ construction
    def with_scaling(self, **scaling: float) -> "MF61Tyre":
        s = dict(self.scaling)
        s.update(scaling)
        return MF61Tyre(self.tir, s, self.vertical_stiffness_N_per_m, self.pressure_Pa)

    def with_pressure(self, pressure_Pa: float) -> "MF61Tyre":
        return MF61Tyre(self.tir, dict(self.scaling), self.vertical_stiffness_N_per_m, float(pressure_Pa))

    # ------------------------------------------------------------------ relaxation
    def relaxation_lengths(self, Fz: ArrayLike, gamma: ArrayLike = 0.0) -> tuple[Arr, Arr]:
        """(σκ, σα) in m: the MF 5.2 lengths (PTX*, PTY*); without PTY1 (a 6.1 fit that gives carcass stiffnesses
        instead) σα = |K_yα|/(C_y (1 + PCFY1 dpi)), σκ = K_xκ/(C_x (1 + PCFX1 dpi)) from LATERAL_STIFFNESS and
        LONGITUDINAL_STIFFNESS."""
        t = self.tir
        cy, cx = t.num("LATERAL_STIFFNESS", 0.0), t.num("LONGITUDINAL_STIFFNESS", 0.0)
        if self.PTY1 != 0.0 or cy <= 0.0:
            return super().relaxation_lengths(Fz, gamma)
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        g = np.asarray(gamma, float) * np.ones_like(Fz)
        y = self.fy0(Fz, np.zeros_like(Fz), g)
        sa = np.maximum(np.abs(y["Ky"]) / (cy * (1.0 + self.PCFY1 * self.dpi)), 0.005)
        if cx > 0.0 and self.PTX1 == 0.0 and self.PTX2 == 0.0:
            kx = self.fx0(Fz, np.zeros_like(Fz), g)[2]
            sk = np.maximum(np.abs(kx) / (cx * (1.0 + self.PCFX1 * self.dpi)), 0.005)
        else:
            sk = super().relaxation_lengths(Fz, gamma)[0]
        return sk, sa

    # ------------------------------------------------------------------ pure slip
    def fx0(self, Fz: Arr, kappa: Arr, gamma: Arr, mu_scale: float = 1.0) -> tuple[Arr, Arr, Arr, Arr, Arr]:
        """Pure longitudinal force (6.1): returns Fx0, μx, K_xκ, Dx, Cx."""
        dfz, _ = self._dfz(Fz)
        dpi = self.dpi
        lmx = self.LMUX * mu_scale
        shx = (self.PHX1 + self.PHX2 * dfz) * self.LHX
        kx = kappa + shx
        cx = self.PCX1 * self.LCX
        mux = (self.PDX1 + self.PDX2 * dfz) * (1.0 + self.PPX3 * dpi + self.PPX4 * dpi * dpi) \
            * (1.0 - self.PDX3 * gamma * gamma) * lmx
        dx = mux * Fz
        ex = (self.PEX1 + self.PEX2 * dfz + self.PEX3 * dfz * dfz) * (1.0 - self.PEX4 * np.sign(kx)) * self.LEX
        ex = np.minimum(ex, 1.0)
        Kx = Fz * (self.PKX1 + self.PKX2 * dfz) * np.exp(self.PKX3 * dfz) * (1.0 + self.PPX1 * dpi + self.PPX2 * dpi
                                                                              * dpi) * self.LKX
        bx = Kx / (cx * dx + EPS * np.sign(cx * dx + EPS))
        svx = Fz * (self.PVX1 + self.PVX2 * dfz) * self.LVX * _lam_prime(lmx)
        bk = bx * kx
        f = dx * np.sin(cx * np.arctan(bk - ex * (bk - np.arctan(bk)))) + svx
        return f, mux, Kx, dx, cx

    def fy0(self, Fz: Arr, alpha: Arr, gamma: Arr, mu_scale: float = 1.0) -> dict[str, Arr]:
        """Pure lateral force (6.1) and the terms the aligning moment needs."""
        dfz, fz0p = self._dfz(Fz)
        dpi = self.dpi
        g = np.asarray(gamma, float)
        lmy = self.LMUY * mu_scale
        lmyp = _lam_prime(lmy)
        den = (self.PKY2 + self.PKY5 * g * g) * (1.0 + self.PPY2 * dpi)
        den = np.where(den == 0.0, 1.0, den)
        ky = self.PKY1 * fz0p * (1.0 + self.PPY1 * dpi) * (1.0 - self.PKY3 * np.abs(g)) \
            * np.sin(self.PKY4 * np.arctan(Fz / (den * fz0p))) * self.LKY
        kys = np.where(np.abs(ky) < EPS, EPS, ky)
        kyg0 = Fz * (self.PKY6 + self.PKY7 * dfz) * (1.0 + self.PPY5 * dpi) * self.LKYC
        svyg = Fz * (self.PVY3 + self.PVY4 * dfz) * g * self.LKYC * lmyp
        svy = Fz * (self.PVY1 + self.PVY2 * dfz) * self.LVY * lmyp + svyg
        shy = (self.PHY1 + self.PHY2 * dfz) * self.LHY + (kyg0 * g - svyg) / kys
        ay = alpha + shy
        cy = self.PCY1 * self.LCY
        muy = (self.PDY1 + self.PDY2 * dfz) * (1.0 + self.PPY3 * dpi + self.PPY4 * dpi * dpi) \
            * (1.0 - self.PDY3 * g * g) * lmy
        dy = muy * Fz
        ey = (self.PEY1 + self.PEY2 * dfz) * (1.0 + self.PEY5 * g * g - (self.PEY3 + self.PEY4 * g) * np.sign(ay)) \
            * self.LEY
        ey = np.minimum(ey, 1.0)
        by = ky / (cy * dy + EPS * np.sign(cy * dy + EPS))
        ba = by * ay
        f = dy * np.sin(cy * np.arctan(ba - ey * (ba - np.arctan(ba)))) + svy
        return {"Fy0": f, "muy": muy, "Ky": ky, "By": by, "Cy": cy, "Dy": dy, "SHy": shy, "SVy": svy, "dfz": dfz,
                "fz0p": fz0p, "Kyg0": kyg0}

    # ------------------------------------------------------------------ combined
    def forces(self, Fz: ArrayLike, kappa: ArrayLike, alpha: ArrayLike, gamma: ArrayLike = 0.0,
               Vx: ArrayLike = 10.0, combined: bool = True, mu_scale: float = 1.0) -> TyreForces:
        """Steady-state forces and moments (ISO-W, as ``MF52Tyre.forces``) with the 6.1 equations."""
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        k = np.asarray(kappa, float)
        a = np.asarray(alpha, float)
        g = np.asarray(gamma, float)
        fx0, mux, Kx, dx, cx = self.fx0(Fz, k, g, mu_scale)
        y = self.fy0(Fz, a, g, mu_scale)
        dfz, fz0p = y["dfz"], y["fz0p"]
        if combined:
            shxa = self.RHX1
            bxa = (self.RBX1 + self.RBX3 * g * g) * np.cos(np.arctan(self.RBX2 * k)) * self.LXAL
            cxa = self.RCX1
            exa = np.minimum(self.REX1 + self.REX2 * dfz, 1.0)
            asl = a + shxa
            g0 = np.cos(cxa * np.arctan(bxa * shxa - exa * (bxa * shxa - np.arctan(bxa * shxa))))
            fx = np.cos(cxa * np.arctan(bxa * asl - exa * (bxa * asl - np.arctan(bxa * asl)))) / g0 * fx0
            shyk = self.RHY1 + self.RHY2 * dfz
            byk = (self.RBY1 + self.RBY4 * g * g) * np.cos(np.arctan(self.RBY2 * (a - self.RBY3))) * self.LYKA
            cyk = self.RCY1
            eyk = np.minimum(self.REY1 + self.REY2 * dfz, 1.0)
            dvyk = y["muy"] * Fz * (self.RVY1 + self.RVY2 * dfz + self.RVY3 * g) * np.cos(np.arctan(self.RVY4 * a))
            svyk = dvyk * np.sin(self.RVY5 * np.arctan(self.RVY6 * k)) * self.LVYKA
            ks = k + shyk
            g0y = np.cos(cyk * np.arctan(byk * shyk - eyk * (byk * shyk - np.arctan(byk * shyk))))
            fy = np.cos(cyk * np.arctan(byk * ks - eyk * (byk * ks - np.arctan(byk * ks)))) / g0y * y["Fy0"] + svyk
        else:
            fx, fy, svyk = fx0, y["Fy0"], np.zeros_like(fx0)
        mz = self._mz61(Fz, k, a, g, fx, fy, svyk, y, Kx, mu_scale)
        mx, my = self._mx_my(Fz, g, fx, fy, np.asarray(Vx, float))
        return TyreForces(fx, fy, Fz, mx, my, mz, mux, y["muy"], Kx, y["Ky"])

    def _mz61(self, Fz: Arr, k: Arr, a: Arr, g: Arr, fx: Arr, fy: Arr, svyk: Arr, y: dict[str, Arr], Kx: Arr,
              mu_scale: float = 1.0) -> Arr:
        dfz, fz0p = y["dfz"], y["fz0p"]
        dpi = self.dpi
        lmy = self.LMUY * mu_scale
        lmys = lmy if lmy != 0 else EPS
        ag = np.abs(g)
        sht = self.QHZ1 + self.QHZ2 * dfz + (self.QHZ3 + self.QHZ4 * dfz) * g
        ky = y["Ky"]
        kys = np.where(np.abs(ky) < EPS, EPS, ky)
        at = a + sht
        ar = a + y["SHy"] + y["SVy"] / kys
        bt = (self.QBZ1 + self.QBZ2 * dfz + self.QBZ3 * dfz * dfz) * (1.0 + self.QBZ5 * ag + self.QBZ6 * g * g) \
            * self.LKY / lmys
        ct = self.QCZ1
        dt = Fz * (self.QDZ1 + self.QDZ2 * dfz) * (1.0 - self.PPZ1 * dpi) * (1.0 + self.QDZ3 * ag + self.QDZ4 * g * g) \
            * (self.R0 / fz0p) * self.LTR
        et = (self.QEZ1 + self.QEZ2 * dfz + self.QEZ3 * dfz * dfz) * \
            (1.0 + (self.QEZ4 + self.QEZ5 * g) * (2.0 / math.pi) * np.arctan(bt * ct * at))
        et = np.minimum(et, 1.0)
        br = self.QBZ9 * self.LKY / lmys + self.QBZ10 * y["By"] * y["Cy"]
        dr = Fz * ((self.QDZ6 + self.QDZ7 * dfz) * self.LRES + ((self.QDZ8 + self.QDZ9 * dfz) * (1.0 + self.PPZ2 * dpi)
                                                               + (self.QDZ10 + self.QDZ11 * dfz) * ag) * g * self.LKZC) \
            * self.R0 * lmy
        r2 = (Kx / kys) ** 2 * k * k
        at_eq = np.arctan(np.sqrt(np.tan(at) ** 2 + r2)) * np.sign(at)
        ar_eq = np.arctan(np.sqrt(np.tan(ar) ** 2 + r2)) * np.sign(ar)
        s = self.R0 * (self.SSZ1 + self.SSZ2 * (fy / fz0p) + (self.SSZ3 + self.SSZ4 * dfz) * g) * self.LS
        bat = bt * at_eq
        t = dt * np.cos(ct * np.arctan(bat - et * (bat - np.arctan(bat)))) * np.cos(a)
        mzr = dr * np.cos(np.arctan(br * ar_eq)) * np.cos(a)
        return -t * (fy - svyk) + mzr + s * fx

    def _mx_my(self, Fz: Arr, g: Arr, fx: Arr, fy: Arr, vx: Arr) -> tuple[Arr, Arr]:
        F0 = self.Fz0
        mx = self.R0 * Fz * (self.QSX1 * self.LVMX - self.QSX2 * g * (1.0 + self.PPMX1 * self.dpi) + self.QSX3 * fy / F0
                             + self.QSX4 * np.cos(self.QSX5 * np.arctan((self.QSX6 * Fz / F0) ** 2))
                             * np.sin(self.QSX7 * g + self.QSX8 * np.arctan(self.QSX9 * fy / F0))
                             + self.QSX10 * np.arctan(self.QSX11 * Fz / F0) * g) * self.LMX
        v = vx / self.LONGVL
        fac = (np.maximum(Fz, 0.0) / F0) ** self.QSY7 * (self.p / self.p0) ** self.QSY8
        # Pacejka 2012 eq. 4.E70: the 6.1 form leads with Fz0 (the load law is (Fz/Fz0)^QSY7; QSY7 = 1 is MF 5.2's Fz)
        my = -self.R0 * F0 * (self.QSY1 + self.QSY2 * fx / F0 + self.QSY3 * np.abs(v) + self.QSY4 * v ** 4
                              + (self.QSY5 + self.QSY6 * Fz / F0) * g * g) * fac * self.LMY * np.sign(vx + EPS)
        return mx, my

    # ------------------------------------------------------------------ fast path
    def _make_scalar(self):  # noqa: ANN202
        return _make_scalar61(self)

    def summary(self) -> dict[str, Any]:
        out = super().summary()
        out.update({"model": "MF61", "pressure_kPa": self.p / 1e3, "nominal_pressure_kPa": self.p0 / 1e3,
                    "pressure_range_kPa": None if not self.pressure_range else
                    [self.pressure_range[0] / 1e3, self.pressure_range[1] / 1e3], "turn_slip": "off"})
        if self.pressure_warning:
            out["warnings"] = list(out.get("warnings", [])) + [self.pressure_warning]
        return out


def _make_scalar61(t: MF61Tyre):  # noqa: ANN202, C901 - a straight transcription of ``MF61Tyre.forces``
    """A float-only closure of the MF 6.1 combined equations (constants bound once)."""
    atan, sin, cos, tan, sqrt, exp = math.atan, math.sin, math.cos, math.tan, math.sqrt, math.exp
    c = dict(t.c)
    c.update(t.lam)
    C = type("C", (), c)
    R0, Fz0, dpi = t.R0, t.Fz0, t.dpi
    fz0p = Fz0 * C.LFZO
    LONGVL = t.LONGVL
    prat = t.p / t.p0
    kx_p = 1.0 + C.PPX1 * dpi + C.PPX2 * dpi * dpi
    mux_p = 1.0 + C.PPX3 * dpi + C.PPX4 * dpi * dpi
    ky_p1, ky_p2 = 1.0 + C.PPY1 * dpi, 1.0 + C.PPY2 * dpi
    muy_p = 1.0 + C.PPY3 * dpi + C.PPY4 * dpi * dpi
    kyg_p = 1.0 + C.PPY5 * dpi
    dt_p, dr_p, mx_p = 1.0 - C.PPZ1 * dpi, 1.0 + C.PPZ2 * dpi, 1.0 + C.PPMX1 * dpi

    def sgn(x: float) -> float:
        return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)

    def f(Fz: float, k: float, a: float, g: float, vx: float, sc: float = 1.0
          ) -> tuple[float, float, float, float, float]:
        if Fz <= 0.0:
            return 0.0, 0.0, 0.0, 0.0, 0.0
        lmx, lmy = C.LMUX * sc, C.LMUY * sc
        lmxp, lmyp = A_MU * lmx / (1.0 + (A_MU - 1.0) * lmx), A_MU * lmy / (1.0 + (A_MU - 1.0) * lmy)
        lmys = lmy if lmy != 0 else EPS
        dfz = (Fz - fz0p) / fz0p
        g2, ag = g * g, abs(g)
        # pure longitudinal
        kx = k + (C.PHX1 + C.PHX2 * dfz) * C.LHX
        cx = C.PCX1 * C.LCX
        mux = (C.PDX1 + C.PDX2 * dfz) * mux_p * (1.0 - C.PDX3 * g2) * lmx
        dx = mux * Fz
        ex = min((C.PEX1 + C.PEX2 * dfz + C.PEX3 * dfz * dfz) * (1.0 - C.PEX4 * sgn(kx)) * C.LEX, 1.0)
        Kx = Fz * (C.PKX1 + C.PKX2 * dfz) * exp(C.PKX3 * dfz) * kx_p * C.LKX
        den = cx * dx
        bx = Kx / (den + EPS * sgn(den + EPS))
        svx = Fz * (C.PVX1 + C.PVX2 * dfz) * C.LVX * lmxp
        bk = bx * kx
        fx0 = dx * sin(cx * atan(bk - ex * (bk - atan(bk)))) + svx
        # pure lateral
        d2 = (C.PKY2 + C.PKY5 * g2) * ky_p2
        d2 = d2 if d2 != 0.0 else 1.0
        ky = C.PKY1 * fz0p * ky_p1 * (1.0 - C.PKY3 * ag) * sin(C.PKY4 * atan(Fz / (d2 * fz0p))) * C.LKY
        kys = EPS if abs(ky) < EPS else ky
        kyg0 = Fz * (C.PKY6 + C.PKY7 * dfz) * kyg_p * C.LKYC
        svyg = Fz * (C.PVY3 + C.PVY4 * dfz) * g * C.LKYC * lmyp
        svy = Fz * (C.PVY1 + C.PVY2 * dfz) * C.LVY * lmyp + svyg
        shy = (C.PHY1 + C.PHY2 * dfz) * C.LHY + (kyg0 * g - svyg) / kys
        ay = a + shy
        cy = C.PCY1 * C.LCY
        muy = (C.PDY1 + C.PDY2 * dfz) * muy_p * (1.0 - C.PDY3 * g2) * lmy
        dy = muy * Fz
        ey = min((C.PEY1 + C.PEY2 * dfz) * (1.0 + C.PEY5 * g2 - (C.PEY3 + C.PEY4 * g) * sgn(ay)) * C.LEY, 1.0)
        den = cy * dy
        by = ky / (den + EPS * sgn(den + EPS))
        ba = by * ay
        fy0 = dy * sin(cy * atan(ba - ey * (ba - atan(ba)))) + svy
        # combined
        shxa = C.RHX1
        bxa = (C.RBX1 + C.RBX3 * g2) * cos(atan(C.RBX2 * k)) * C.LXAL
        exa = min(C.REX1 + C.REX2 * dfz, 1.0)
        asl = a + shxa
        g0 = cos(C.RCX1 * atan(bxa * shxa - exa * (bxa * shxa - atan(bxa * shxa))))
        fx = cos(C.RCX1 * atan(bxa * asl - exa * (bxa * asl - atan(bxa * asl)))) / g0 * fx0
        shyk = C.RHY1 + C.RHY2 * dfz
        byk = (C.RBY1 + C.RBY4 * g2) * cos(atan(C.RBY2 * (a - C.RBY3))) * C.LYKA
        eyk = min(C.REY1 + C.REY2 * dfz, 1.0)
        dvyk = muy * Fz * (C.RVY1 + C.RVY2 * dfz + C.RVY3 * g) * cos(atan(C.RVY4 * a))
        svyk = dvyk * sin(C.RVY5 * atan(C.RVY6 * k)) * C.LVYKA
        ks = k + shyk
        g0y = cos(C.RCY1 * atan(byk * shyk - eyk * (byk * shyk - atan(byk * shyk))))
        fy = cos(C.RCY1 * atan(byk * ks - eyk * (byk * ks - atan(byk * ks)))) / g0y * fy0 + svyk
        # aligning moment
        sht = C.QHZ1 + C.QHZ2 * dfz + (C.QHZ3 + C.QHZ4 * dfz) * g
        at = a + sht
        ar = a + shy + svy / kys
        bt = (C.QBZ1 + C.QBZ2 * dfz + C.QBZ3 * dfz * dfz) * (1.0 + C.QBZ5 * ag + C.QBZ6 * g2) * C.LKY / lmys
        ct = C.QCZ1
        dt = Fz * (C.QDZ1 + C.QDZ2 * dfz) * dt_p * (1.0 + C.QDZ3 * ag + C.QDZ4 * g2) * (R0 / fz0p) * C.LTR
        et = min((C.QEZ1 + C.QEZ2 * dfz + C.QEZ3 * dfz * dfz) *
                 (1.0 + (C.QEZ4 + C.QEZ5 * g) * (2.0 / math.pi) * atan(bt * ct * at)), 1.0)
        br = C.QBZ9 * C.LKY / lmys + C.QBZ10 * by * cy
        dr = Fz * ((C.QDZ6 + C.QDZ7 * dfz) * C.LRES + ((C.QDZ8 + C.QDZ9 * dfz) * dr_p
                                                     + (C.QDZ10 + C.QDZ11 * dfz) * ag) * g * C.LKZC) * R0 * lmy
        r2 = (Kx / kys) ** 2 * k * k
        at_eq = atan(sqrt(tan(at) ** 2 + r2)) * sgn(at)
        ar_eq = atan(sqrt(tan(ar) ** 2 + r2)) * sgn(ar)
        s = R0 * (C.SSZ1 + C.SSZ2 * (fy / fz0p) + (C.SSZ3 + C.SSZ4 * dfz) * g) * C.LS
        bat = bt * at_eq
        ca = cos(a)
        tt = dt * cos(ct * atan(bat - et * (bat - atan(bat)))) * ca
        mzr = dr * cos(atan(br * ar_eq)) * ca
        mz = -tt * (fy - svyk) + mzr + s * fx
        fr = Fz / Fz0
        mx = R0 * Fz * (C.QSX1 * C.LVMX - C.QSX2 * g * mx_p + C.QSX3 * fy / Fz0
                        + C.QSX4 * cos(C.QSX5 * atan((C.QSX6 * fr) ** 2)) * sin(C.QSX7 * g + C.QSX8 * atan(C.QSX9 * fy / Fz0))
                        + C.QSX10 * atan(C.QSX11 * fr) * g) * C.LMX
        v = vx / LONGVL
        fac = fr ** C.QSY7 * prat ** C.QSY8
        my = -R0 * Fz0 * (C.QSY1 + C.QSY2 * fx / Fz0 + C.QSY3 * abs(v) + C.QSY4 * v ** 4 + (C.QSY5 + C.QSY6 * fr) * g2) \
            * fac * C.LMY * sgn(vx + EPS)
        return fx, fy, mz, mx, my

    return f


__all__ = ["MF61Tyre", "COEFF61_EXTRA", "SIX1_ONLY", "NOT_IN_61"]
