"""Pacejka Magic Formula 5.2 (MF-Tyre 5.2 / PAC2002): Fx, Fy, Mz, Mx, My with combined slip, camber, load and the
first-order relaxation lengths.

Equations: Pacejka, *Tire and Vehicle Dynamics*, 2nd ed. (2006), §4.3.2 (eqs 4.E1–4.E78, the "MF-Tyre 5.2" set
written with the Besselink sign conventions), in the form MSC Adams documents for PAC2002. Sign convention ISO-W
(TYDEX), the convention of a TNO / MSC ``.tir``:

* x forward along the wheel heading, y left, z up; Fz > 0 is the load (the reader takes the load, not the ISO −Fz).
* slip ratio κ = −V_sx / |V_cx| (positive when driving), V_sx = V_cx − Ω R_e.
* slip angle α: tan α = V_cy / |V_cx| (positive when the contact centre slides to the left). With the usual negative
  PKY1 of a ``.tir`` a positive α gives a negative (restoring) Fy.
* inclination γ: positive when the wheel top leans to the right (rotation about +x); for a left wheel γ = −camber,
  for a right wheel γ = +camber (camber to ground, top outboard positive, s01).

Scaling factors (λ) are read from the file and can be overridden; ``LMUX`` / ``LMUY`` are the *track grip scaling*
the simulator exposes (rig belts usually give more grip than a track surface).

Everything is vectorised: every input may be a numpy array (the four tyres of a car are evaluated in one call).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from numpy.typing import ArrayLike, NDArray

from suspkin.tyre.tir import TirFile, load_tir

Arr = NDArray[np.float64]

SCALING_KEYS = ("LFZO", "LCX", "LMUX", "LEX", "LKX", "LHX", "LVX", "LGAX", "LCY", "LMUY", "LEY", "LKY", "LHY", "LVY",
                "LGAY", "LTR", "LRES", "LGAZ", "LXAL", "LYKA", "LVYKA", "LS", "LSGKP", "LSGAL", "LGYR", "LMX",
                "LVMX", "LMY")

COEFF_KEYS = (
    "PCX1", "PDX1", "PDX2", "PDX3", "PEX1", "PEX2", "PEX3", "PEX4", "PKX1", "PKX2", "PKX3", "PHX1", "PHX2", "PVX1",
    "PVX2", "RBX1", "RBX2", "RCX1", "REX1", "REX2", "RHX1", "PTX1", "PTX2", "PTX3", "QSX1", "QSX2", "QSX3",
    "PCY1", "PDY1", "PDY2", "PDY3", "PEY1", "PEY2", "PEY3", "PEY4", "PKY1", "PKY2", "PKY3", "PHY1", "PHY2", "PHY3",
    "PVY1", "PVY2", "PVY3", "PVY4", "RBY1", "RBY2", "RBY3", "RCY1", "REY1", "REY2", "RHY1", "RHY2", "RVY1", "RVY2",
    "RVY3", "RVY4", "RVY5", "RVY6", "PTY1", "PTY2", "QSY1", "QSY2", "QSY3", "QSY4",
    "QBZ1", "QBZ2", "QBZ3", "QBZ4", "QBZ5", "QBZ9", "QBZ10", "QCZ1", "QDZ1", "QDZ2", "QDZ3", "QDZ4", "QDZ6", "QDZ7",
    "QDZ8", "QDZ9", "QEZ1", "QEZ2", "QEZ3", "QEZ4", "QEZ5", "QHZ1", "QHZ2", "QHZ3", "QHZ4", "SSZ1", "SSZ2", "SSZ3",
    "SSZ4", "QTZ1", "MBELT")

#: coefficients whose MF5.2 neutral value is not 0 when a file leaves them out
NEUTRAL = {"PCX1": 1.0, "PCY1": 1.0, "QCZ1": 1.0, "RCX1": 1.0, "RCY1": 1.0, "PTX1": 0.0, "PTY1": 0.0}

EPS = 1e-9


@dataclass
class TyreForces:
    """Tyre forces and moments at the contact centre, ISO-W wheel axes (N, N·m): Fx, Fy, Fz (load, +), Mx
    (overturning), My (rolling resistance, negative when rolling forward), Mz (aligning); plus the pure-slip peak
    friction μx, μy and the slip stiffnesses Kx = dFx0/dκ, Ky = dFy0/dα at the operating load and camber."""

    Fx: Arr
    Fy: Arr
    Fz: Arr
    Mx: Arr
    My: Arr
    Mz: Arr
    mux: Arr
    muy: Arr
    Kx: Arr
    Ky: Arr


@dataclass
class MF52Tyre:
    """An MF 5.2 tyre from a ``TirFile``. ``scaling`` overrides the file's λ factors (e.g. ``{"LMUY": 0.7}``);
    ``mirror`` evaluates the tyre mounted on the opposite side to the one it was measured on (``TYRESIDE``): α, γ
    and the lateral outputs are mirrored, as MSC Adams does for a mismatched side."""

    tir: TirFile
    scaling: dict[str, float] = field(default_factory=dict)
    vertical_stiffness_N_per_m: float | None = None

    #: the coefficient and scaling-factor names this model reads (MF 6.1 extends them, ``suspkin.tyre.mf61``)
    _coeff_keys = COEFF_KEYS
    _scaling_keys = SCALING_KEYS
    _neutral = NEUTRAL

    def __post_init__(self) -> None:
        t = self.tir
        self.R0 = t.num("UNLOADED_RADIUS")
        self.Fz0 = t.num("FNOMIN")
        self.width = t.num("WIDTH", 0.2)
        self.Cz = float(self.vertical_stiffness_N_per_m or t.num("VERTICAL_STIFFNESS", 0.0))
        self.Kz = t.num("VERTICAL_DAMPING", 0.0)
        self.BREFF, self.DREFF, self.FREFF = t.num("BREFF", 0.0), t.num("DREFF", 0.0), t.num("FREFF", 0.0)
        self.LONGVL = t.num("LONGVL", 16.7) or 16.7
        self.VXLOW = t.num("VXLOW", 1.0) or 1.0
        self.side = t.tyre_side
        self.c: dict[str, float] = {}
        for k in self._coeff_keys:
            self.c[k] = t.num(k, self._neutral.get(k, 0.0))
        self.lam: dict[str, float] = {k: t.num(k, 1.0) for k in self._scaling_keys}
        for k, v in (self.scaling or {}).items():
            ku = k.upper()
            if ku not in self._scaling_keys:
                raise ValueError(f"unknown MF scaling factor {k!r} (one of {', '.join(self._scaling_keys)})")
            self.lam[ku] = float(v)
        for k, v in self.c.items():
            setattr(self, k, v)
        # a fit without longitudinal relaxation (PTX1 = PTX2 = 0, common in lateral-only fits): say so, and use the
        # lateral relaxation length instead of an instantaneous longitudinal slip
        self.no_sigma_kappa = self.c["PTX1"] == 0.0 and self.c["PTX2"] == 0.0
        msg = ("the file has no longitudinal relaxation fit (PTX1, PTX2): the longitudinal relaxation length is "
               "taken equal to the lateral one")
        if self.no_sigma_kappa and msg not in t.warnings:
            t.warnings.append(msg)
        for k, v in self.lam.items():
            setattr(self, k, v)

    # ------------------------------------------------------------------ construction
    @classmethod
    def from_file(cls, path: str | Path, scaling: Mapping[str, float] | None = None, allow_mf6: bool = False,
                  vertical_stiffness_N_per_m: float | None = None) -> "MF52Tyre":
        return cls(load_tir(path, allow_mf6), dict(scaling or {}), vertical_stiffness_N_per_m)

    def with_scaling(self, **scaling: float) -> "MF52Tyre":
        s = dict(self.scaling)
        s.update(scaling)
        return MF52Tyre(self.tir, s, self.vertical_stiffness_N_per_m)

    # ------------------------------------------------------------------ helpers
    def _dfz(self, Fz: Arr) -> tuple[Arr, float]:
        fz0p = self.Fz0 * self.LFZO
        return (Fz - fz0p) / fz0p, fz0p

    def effective_radius(self, Fz: ArrayLike) -> Arr:
        """Effective rolling radius R_e (m) from BREFF/DREFF/FREFF (MF5.2): R_e = R0 − (Fz0/Cz)(D atan(B ρ_d) + F ρ_d)
        with ρ_d = Fz/Fz0 the normalised deflection of a linear vertical spring. R_e = R0 − Fz/Cz without them."""
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        if self.Cz <= 0:
            return np.full_like(Fz, self.R0)
        rd = Fz / self.Fz0
        if self.DREFF == 0.0 and self.FREFF == 0.0:
            return self.R0 - Fz / self.Cz
        return self.R0 - (self.Fz0 / self.Cz) * (self.DREFF * np.arctan(self.BREFF * rd) + self.FREFF * rd)

    def relaxation_lengths(self, Fz: ArrayLike, gamma: ArrayLike = 0.0) -> tuple[Arr, Arr]:
        """(σκ, σα) in m (MF5.2): σκ = Fz(PTX1 + PTX2 dfz) e^(−PTX3 dfz)(R0/Fz0) λσκ, σα = PTY1 sin(2 atan(Fz/(PTY2 Fz0
        λFz0)))(1 − PKY3|γ|) R0 λFz0 λσα. Floors of 5 mm keep a zero-load tyre finite."""
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        g = np.asarray(gamma, float)
        dfz, fz0p = self._dfz(Fz)
        sk = Fz * (self.PTX1 + self.PTX2 * dfz) * np.exp(-self.PTX3 * dfz) * (self.R0 / self.Fz0) * self.LSGKP
        pty2 = self.PTY2 if self.PTY2 != 0 else 1.0
        sa = self.PTY1 * np.sin(2.0 * np.arctan(Fz / (pty2 * self.Fz0 * self.LFZO))) * (1.0 - self.PKY3 * np.abs(g)) \
            * self.R0 * self.LFZO * self.LSGAL
        sa = np.maximum(np.abs(sa), 0.005)
        if self.no_sigma_kappa:
            return sa.copy(), sa
        return np.maximum(np.abs(sk), 0.005), sa

    # ------------------------------------------------------------------ pure slip
    def fx0(self, Fz: Arr, kappa: Arr, gamma: Arr) -> tuple[Arr, Arr, Arr, Arr, Arr]:
        """Pure longitudinal force Fx0 (N), with (μx, Kx, Bx·Cx·Dx pieces): returns Fx0, μx, Kx, Dx, Cx."""
        dfz, _ = self._dfz(Fz)
        gx = gamma * self.LGAX
        shx = (self.PHX1 + self.PHX2 * dfz) * self.LHX
        kx = kappa + shx
        cx = self.PCX1 * self.LCX
        mux = (self.PDX1 + self.PDX2 * dfz) * (1.0 - self.PDX3 * gx * gx) * self.LMUX
        dx = mux * Fz
        ex = (self.PEX1 + self.PEX2 * dfz + self.PEX3 * dfz * dfz) * (1.0 - self.PEX4 * np.sign(kx)) * self.LEX
        ex = np.minimum(ex, 1.0)
        Kx = Fz * (self.PKX1 + self.PKX2 * dfz) * np.exp(self.PKX3 * dfz) * self.LKX
        bx = Kx / (cx * dx + EPS * np.sign(cx * dx + EPS))
        svx = Fz * (self.PVX1 + self.PVX2 * dfz) * self.LVX * self.LMUX
        bk = bx * kx
        f = dx * np.sin(cx * np.arctan(bk - ex * (bk - np.arctan(bk)))) + svx
        return f, mux, Kx, dx, cx

    def fy0(self, Fz: Arr, alpha: Arr, gamma: Arr) -> dict[str, Arr]:
        """Pure lateral force Fy0 (N) and the intermediate terms the aligning moment needs."""
        dfz, fz0p = self._dfz(Fz)
        gy = gamma * self.LGAY
        shy = (self.PHY1 + self.PHY2 * dfz) * self.LHY + self.PHY3 * gy
        ay = alpha + shy
        cy = self.PCY1 * self.LCY
        muy = (self.PDY1 + self.PDY2 * dfz) * (1.0 - self.PDY3 * gy * gy) * self.LMUY
        dy = muy * Fz
        ey = (self.PEY1 + self.PEY2 * dfz) * (1.0 - (self.PEY3 + self.PEY4 * gy) * np.sign(ay)) * self.LEY
        ey = np.minimum(ey, 1.0)
        pky2 = self.PKY2 if self.PKY2 != 0 else 1.0
        ky0 = self.PKY1 * self.Fz0 * np.sin(2.0 * np.arctan(Fz / (pky2 * fz0p))) * self.LFZO * self.LKY
        ky = ky0 * (1.0 - self.PKY3 * np.abs(gy))
        by = ky / (cy * dy + EPS * np.sign(cy * dy + EPS))
        svy = Fz * ((self.PVY1 + self.PVY2 * dfz) * self.LVY + (self.PVY3 + self.PVY4 * dfz) * gy) * self.LMUY
        ba = by * ay
        f = dy * np.sin(cy * np.arctan(ba - ey * (ba - np.arctan(ba)))) + svy
        return {"Fy0": f, "muy": muy, "Ky": ky, "By": by, "Cy": cy, "Dy": dy, "SHy": shy, "SVy": svy, "dfz": dfz,
                "fz0p": fz0p}

    # ------------------------------------------------------------------ combined
    def forces(self, Fz: ArrayLike, kappa: ArrayLike, alpha: ArrayLike, gamma: ArrayLike = 0.0,
               Vx: ArrayLike = 10.0, combined: bool = True) -> TyreForces:
        """Steady-state forces and moments (ISO-W, see the module docstring) at load Fz (N, ≥ 0), slip ratio κ,
        slip angle α (rad), inclination γ (rad) and forward speed Vx (m/s, rolling resistance only)."""
        Fz = np.maximum(np.asarray(Fz, float), 0.0)
        k = np.asarray(kappa, float)
        a = np.asarray(alpha, float)
        g = np.asarray(gamma, float)
        fx0, mux, Kx, dx, cx = self.fx0(Fz, k, g)
        y = self.fy0(Fz, a, g)
        dfz, fz0p = y["dfz"], y["fz0p"]
        if combined:
            # longitudinal weighting G_xα (4.E50-4.E57)
            shxa = self.RHX1
            bxa = self.RBX1 * np.cos(np.arctan(self.RBX2 * k)) * self.LXAL
            cxa = self.RCX1
            exa = np.minimum(self.REX1 + self.REX2 * dfz, 1.0)
            asl = a + shxa
            g0 = np.cos(cxa * np.arctan(bxa * shxa - exa * (bxa * shxa - np.arctan(bxa * shxa))))
            gxa = np.cos(cxa * np.arctan(bxa * asl - exa * (bxa * asl - np.arctan(bxa * asl)))) / g0
            fx = gxa * fx0
            # lateral weighting G_yκ and the κ-induced side force S_Vyκ (4.E58-4.E67)
            shyk = self.RHY1 + self.RHY2 * dfz
            byk = self.RBY1 * np.cos(np.arctan(self.RBY2 * (a - self.RBY3))) * self.LYKA
            cyk = self.RCY1
            eyk = np.minimum(self.REY1 + self.REY2 * dfz, 1.0)
            dvyk = y["muy"] * Fz * (self.RVY1 + self.RVY2 * dfz + self.RVY3 * g) * np.cos(np.arctan(self.RVY4 * a))
            svyk = dvyk * np.sin(self.RVY5 * np.arctan(self.RVY6 * k)) * self.LVYKA
            ks = k + shyk
            g0y = np.cos(cyk * np.arctan(byk * shyk - eyk * (byk * shyk - np.arctan(byk * shyk))))
            gyk = np.cos(cyk * np.arctan(byk * ks - eyk * (byk * ks - np.arctan(byk * ks)))) / g0y
            fy = gyk * y["Fy0"] + svyk
        else:
            fx, fy, svyk = fx0, y["Fy0"], np.zeros_like(fx0)
        mz = self._mz(Fz, k, a, g, fx, fy, svyk, y, Kx)
        mx = self.R0 * Fz * (self.QSX1 * self.LVMX - self.QSX2 * g + self.QSX3 * fy / self.Fz0) * self.LMX
        vx = np.asarray(Vx, float)
        my = -self.R0 * Fz * (self.QSY1 + self.QSY2 * fx / self.Fz0 + self.QSY3 * np.abs(vx / self.LONGVL)
                              + self.QSY4 * (vx / self.LONGVL) ** 4) * self.LMY * np.sign(vx + EPS)
        return TyreForces(fx, fy, Fz, mx, my, mz, mux, y["muy"], Kx, y["Ky"])

    def _mz(self, Fz: Arr, k: Arr, a: Arr, g: Arr, fx: Arr, fy: Arr, svyk: Arr, y: dict[str, Arr], Kx: Arr) -> Arr:
        """Aligning moment (4.E31-4.E49 pure, 4.E68-4.E78 combined): Mz = −t F′y + M_zr + s Fx."""
        dfz, fz0p = y["dfz"], y["fz0p"]
        gz = g * self.LGAZ
        sht = self.QHZ1 + self.QHZ2 * dfz + (self.QHZ3 + self.QHZ4 * dfz) * gz
        ky = y["Ky"]
        kys = np.where(np.abs(ky) < EPS, EPS, ky)
        shf = y["SHy"] + y["SVy"] / kys
        at = a + sht
        ar = a + shf
        lmuy = self.LMUY if self.LMUY != 0 else EPS
        bt = (self.QBZ1 + self.QBZ2 * dfz + self.QBZ3 * dfz * dfz) * (1.0 + self.QBZ4 * gz + self.QBZ5 * np.abs(gz)) \
            * self.LKY / lmuy
        ct = self.QCZ1
        dt = Fz * (self.QDZ1 + self.QDZ2 * dfz) * (1.0 + self.QDZ3 * gz + self.QDZ4 * gz * gz) * (self.R0 / fz0p) \
            * self.LTR
        et = (self.QEZ1 + self.QEZ2 * dfz + self.QEZ3 * dfz * dfz) * \
            (1.0 + (self.QEZ4 + self.QEZ5 * gz) * (2.0 / math.pi) * np.arctan(bt * ct * at))
        et = np.minimum(et, 1.0)
        br = self.QBZ9 * self.LKY / lmuy + self.QBZ10 * y["By"] * y["Cy"]
        dr = Fz * ((self.QDZ6 + self.QDZ7 * dfz) * self.LRES + (self.QDZ8 + self.QDZ9 * dfz) * gz) * self.R0 * self.LMUY
        r2 = (Kx / kys) ** 2 * k * k
        at_eq = np.arctan(np.sqrt(np.tan(at) ** 2 + r2)) * np.sign(at)
        ar_eq = np.arctan(np.sqrt(np.tan(ar) ** 2 + r2)) * np.sign(ar)
        s = self.R0 * (self.SSZ1 + self.SSZ2 * (fy / fz0p) + (self.SSZ3 + self.SSZ4 * dfz) * g) * self.LS
        bat = bt * at_eq
        t = dt * np.cos(ct * np.arctan(bat - et * (bat - np.arctan(bat)))) * np.cos(a)
        mzr = dr * np.cos(np.arctan(br * ar_eq)) * np.cos(a)
        return -t * (fy - svyk) + mzr + s * fx

    # ------------------------------------------------------------------ fast path for the time loop
    def forces4(self, Fz: Arr, kappa: Arr, alpha: Arr, gamma: Arr, Vx: Arr,
                mu_scale: Arr | None = None) -> tuple[Arr, Arr, Arr, Arr, Arr]:
        """(Fx, Fy, Mz, Mx, My) for a few tyres, the same equations as ``forces`` (combined) evaluated with Python
        floats: for four tyres this is several times faster than the numpy version (the time loop calls it every
        step; ``tests/unit/test_tyre.py`` checks the two agree). ``mu_scale`` (per tyre) multiplies LMUX and LMUY
        (the tyre thermal model's grip scaling, ``suspkin.tyre.thermal``)."""
        f = self.__dict__.get("_scalar")
        if f is None:
            f = self._scalar = self._make_scalar()
        if mu_scale is None:
            out = [f(float(Fz[i]), float(kappa[i]), float(alpha[i]), float(gamma[i]), float(Vx[i]))
                   for i in range(len(Fz))]
        else:
            out = [f(float(Fz[i]), float(kappa[i]), float(alpha[i]), float(gamma[i]), float(Vx[i]),
                     float(mu_scale[i])) for i in range(len(Fz))]
        a = np.array(out)
        return a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4]

    def _make_scalar(self):  # noqa: ANN202
        return _make_scalar(self)

    # ------------------------------------------------------------------ summaries
    def peak_mu(self, Fz: float | None = None, gamma: float = 0.0, direction: str = "y") -> tuple[float, float]:
        """(peak |F|/Fz, slip at the peak) of the pure-slip curve at load Fz (default FNOMIN), found on a fine grid:
        α in rad for 'y', κ for 'x'."""
        fz = float(self.Fz0 if Fz is None else Fz)
        if direction == "y":
            s = np.linspace(-0.4, 0.4, 8001)
            f = self.fy0(np.full_like(s, fz), s, np.full_like(s, gamma))["Fy0"]
        else:
            s = np.linspace(-0.5, 0.5, 10001)
            f = self.fx0(np.full_like(s, fz), s, np.full_like(s, gamma))[0]
        i = int(np.argmax(np.abs(f)))
        return float(abs(f[i]) / fz), float(s[i])

    def summary(self) -> dict[str, Any]:
        """Qualitative description (no coefficients): model, side, radius, nominal load, peak μ at FNOMIN."""
        muy, ay = self.peak_mu()
        mux, kx = self.peak_mu(direction="x")
        return {"model": self.tir.tyre_model, "tyre_side": self.side, "unloaded_radius_m": self.R0,
                "fnomin_N": self.Fz0, "vertical_stiffness_N_per_m": self.Cz, "use_mode": self.tir.use_mode,
                "peak_mu_y": muy, "peak_alpha_deg": math.degrees(ay), "peak_mu_x": mux, "peak_kappa": kx,
                "LMUX": self.LMUX, "LMUY": self.LMUY, "warnings": list(self.tir.warnings)}


def _make_scalar(t: "MF52Tyre"):  # noqa: ANN202, C901 - a straight transcription of ``forces``
    """A float-only closure of the MF 5.2 combined equations (constants bound once)."""
    atan, sin, cos, tan, sqrt, exp = math.atan, math.sin, math.cos, math.tan, math.sqrt, math.exp
    c = dict(t.c)
    c.update(t.lam)
    R0, Fz0 = t.R0, t.Fz0
    fz0p = Fz0 * c["LFZO"]
    LONGVL = t.LONGVL
    pky2 = c["PKY2"] if c["PKY2"] != 0 else 1.0
    C = type("C", (), c)

    def sgn(x: float) -> float:
        return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)

    def f(Fz: float, k: float, a: float, g: float, vx: float, sc: float = 1.0
          ) -> tuple[float, float, float, float, float]:
        if Fz <= 0.0:
            return 0.0, 0.0, 0.0, 0.0, 0.0
        lmux, lmuy_ = C.LMUX * sc, C.LMUY * sc
        lmuy = lmuy_ if lmuy_ != 0 else EPS
        dfz = (Fz - fz0p) / fz0p
        # pure longitudinal
        gx = g * C.LGAX
        kx = k + (C.PHX1 + C.PHX2 * dfz) * C.LHX
        cx = C.PCX1 * C.LCX
        mux = (C.PDX1 + C.PDX2 * dfz) * (1.0 - C.PDX3 * gx * gx) * lmux
        dx = mux * Fz
        ex = min((C.PEX1 + C.PEX2 * dfz + C.PEX3 * dfz * dfz) * (1.0 - C.PEX4 * sgn(kx)) * C.LEX, 1.0)
        Kx = Fz * (C.PKX1 + C.PKX2 * dfz) * exp(C.PKX3 * dfz) * C.LKX
        den = cx * dx
        bx = Kx / (den + EPS * sgn(den + EPS))
        svx = Fz * (C.PVX1 + C.PVX2 * dfz) * C.LVX * lmux
        bk = bx * kx
        fx0 = dx * sin(cx * atan(bk - ex * (bk - atan(bk)))) + svx
        # pure lateral
        gy = g * C.LGAY
        shy = (C.PHY1 + C.PHY2 * dfz) * C.LHY + C.PHY3 * gy
        ay = a + shy
        cy = C.PCY1 * C.LCY
        muy = (C.PDY1 + C.PDY2 * dfz) * (1.0 - C.PDY3 * gy * gy) * lmuy_
        dy = muy * Fz
        ey = min((C.PEY1 + C.PEY2 * dfz) * (1.0 - (C.PEY3 + C.PEY4 * gy) * sgn(ay)) * C.LEY, 1.0)
        ky0 = C.PKY1 * Fz0 * sin(2.0 * atan(Fz / (pky2 * fz0p))) * C.LFZO * C.LKY
        ky = ky0 * (1.0 - C.PKY3 * abs(gy))
        den = cy * dy
        by = ky / (den + EPS * sgn(den + EPS))
        svy = Fz * ((C.PVY1 + C.PVY2 * dfz) * C.LVY + (C.PVY3 + C.PVY4 * dfz) * gy) * lmuy_
        ba = by * ay
        fy0 = dy * sin(cy * atan(ba - ey * (ba - atan(ba)))) + svy
        # combined
        shxa = C.RHX1
        bxa = C.RBX1 * cos(atan(C.RBX2 * k)) * C.LXAL
        exa = min(C.REX1 + C.REX2 * dfz, 1.0)
        asl = a + shxa
        g0 = cos(C.RCX1 * atan(bxa * shxa - exa * (bxa * shxa - atan(bxa * shxa))))
        fx = cos(C.RCX1 * atan(bxa * asl - exa * (bxa * asl - atan(bxa * asl)))) / g0 * fx0
        shyk = C.RHY1 + C.RHY2 * dfz
        byk = C.RBY1 * cos(atan(C.RBY2 * (a - C.RBY3))) * C.LYKA
        eyk = min(C.REY1 + C.REY2 * dfz, 1.0)
        dvyk = muy * Fz * (C.RVY1 + C.RVY2 * dfz + C.RVY3 * g) * cos(atan(C.RVY4 * a))
        svyk = dvyk * sin(C.RVY5 * atan(C.RVY6 * k)) * C.LVYKA
        ks = k + shyk
        g0y = cos(C.RCY1 * atan(byk * shyk - eyk * (byk * shyk - atan(byk * shyk))))
        fy = cos(C.RCY1 * atan(byk * ks - eyk * (byk * ks - atan(byk * ks)))) / g0y * fy0 + svyk
        # aligning moment
        gz = g * C.LGAZ
        sht = C.QHZ1 + C.QHZ2 * dfz + (C.QHZ3 + C.QHZ4 * dfz) * gz
        kys = EPS if abs(ky) < EPS else ky
        at = a + sht
        ar = a + shy + svy / kys
        bt = (C.QBZ1 + C.QBZ2 * dfz + C.QBZ3 * dfz * dfz) * (1.0 + C.QBZ4 * gz + C.QBZ5 * abs(gz)) * C.LKY / lmuy
        ct = C.QCZ1
        dt = Fz * (C.QDZ1 + C.QDZ2 * dfz) * (1.0 + C.QDZ3 * gz + C.QDZ4 * gz * gz) * (R0 / fz0p) * C.LTR
        et = min((C.QEZ1 + C.QEZ2 * dfz + C.QEZ3 * dfz * dfz) *
                 (1.0 + (C.QEZ4 + C.QEZ5 * gz) * (2.0 / math.pi) * atan(bt * ct * at)), 1.0)
        br = C.QBZ9 * C.LKY / lmuy + C.QBZ10 * by * cy
        dr = Fz * ((C.QDZ6 + C.QDZ7 * dfz) * C.LRES + (C.QDZ8 + C.QDZ9 * dfz) * gz) * R0 * lmuy_
        r2 = (Kx / kys) ** 2 * k * k
        at_eq = atan(sqrt(tan(at) ** 2 + r2)) * sgn(at)
        ar_eq = atan(sqrt(tan(ar) ** 2 + r2)) * sgn(ar)
        s = R0 * (C.SSZ1 + C.SSZ2 * (fy / fz0p) + (C.SSZ3 + C.SSZ4 * dfz) * g) * C.LS
        bat = bt * at_eq
        ca = cos(a)
        tt = dt * cos(ct * atan(bat - et * (bat - atan(bat)))) * ca
        mzr = dr * cos(atan(br * ar_eq)) * ca
        mz = -tt * (fy - svyk) + mzr + s * fx
        mx = R0 * Fz * (C.QSX1 * C.LVMX - C.QSX2 * g + C.QSX3 * fy / Fz0) * C.LMX
        v = vx / LONGVL
        my = -R0 * Fz * (C.QSY1 + C.QSY2 * fx / Fz0 + C.QSY3 * abs(v) + C.QSY4 * v ** 4) * C.LMY * sgn(vx + EPS)
        return fx, fy, mz, mx, my

    return f


def load_tyre(path: str | Path, scaling: Mapping[str, float] | None = None, allow_mf6: bool = False,
              vertical_stiffness_N_per_m: float | None = None) -> MF52Tyre:
    """Read a ``.tir`` and build the MF 5.2 tyre (``scaling`` overrides λ factors, e.g. the track-grip LMUX/LMUY)."""
    return MF52Tyre.from_file(path, scaling, allow_mf6, vertical_stiffness_N_per_m)


def inclination_from_camber(camber_ground_rad: ArrayLike, side: Any) -> Arr:
    """ISO-W inclination γ from camber to ground (top outboard +, s01): γ = −camber on a left wheel, +camber on a
    right wheel. ``side`` is +1 (left) / −1 (right), per element."""
    return -np.asarray(camber_ground_rad, float) * np.asarray(side, float)


def as_dict(f: TyreForces) -> dict[str, Any]:
    return {k: getattr(f, k) for k in ("Fx", "Fy", "Fz", "Mx", "My", "Mz", "mux", "muy", "Kx", "Ky")}
