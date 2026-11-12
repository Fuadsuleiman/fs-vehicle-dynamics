"""Electric powertrain of the full-vehicle model: one, two or four motors (hub or inboard, each through a reduction),
a battery pack with voltage sag, regenerative braking, traction control (PI on the slip ratio), torque vectoring
(a yaw-rate reference controller), the energy flow and a lumped motor and inverter thermal model with derating.

Every default is a generic, assumed FS value (``library/dynamics_defaults.yaml``): no product's datasheet map.

Chain per motor, wheel to battery (drive; in regen every efficiency multiplies instead of dividing)::

    wheel  T_w ω_w   --gear η_g-->   shaft T_m ω_m (ω_m = G ω_w)   --motor η_m(T_m, n)-->   AC   --inverter η_i-->   DC

* **Motor**: torque-speed envelope ``T ≤ T_avail``, ``T ω ≤ P_avail (V_dc / V_rated)`` (the corner speed of a
  permanent-magnet motor scales with the DC voltage, so voltage sag lowers the power), ``n ≤ n_max``; peak and
  continuous values, the peak available while the motor and the inverter are cool and derated linearly to the
  continuous envelope between ``derate_start`` and ``derate_end``. Efficiency: a table η(T, n) or, by default, a
  generic loss model P_loss = c_cu T² + c_fe (n/n_max)^1.5 + c_0 turned into a table.
* **Battery**: open-circuit voltage OCV(SOC) per cell times the series count, a pack resistance R: the terminal
  voltage is OCV − I R and the current for a terminal power P is I = (OCV − sqrt(OCV² − 4 R P)) / 2R. The terminal
  power is limited by the rule limit (FS: 80 kW at the accumulator output), the discharge current limit and the
  minimum cell voltage; charging by the charge current limit and the maximum cell voltage.
* **Regen**: the driver's brake torque per wheel is met first by the motors, a share ``front_share`` of the regen on
  the front axle, never more on an axle than that axle's brake demand (so the brake balance is kept), limited by the
  motor envelope, the charge limit and faded out at low speed; the friction brakes supply the rest.
* **Traction control**: the feed-forward cap at ``tc_margin`` of the tyre's peak Fx (``elements.Powertrain``), then
  a PI controller per driven wheel on the slip ratio above ``slip_target``, with anti-windup.
* **Torque vectoring**: a yaw-moment demand M = K (r_ref − r), r_ref = V δ / (L + K_ref V²) (the steady-state yaw rate
  of a car with the reference understeer gradient K_ref), limited by a_y,max / V; per driven axle the left and right
  wheel torques differ by ΔT = M R / t with their sum kept.
* **Energy and thermal**: per model step the wheel work Σ T ω (midpoint wheel speed); every 5 ms it is passed down
  the chain with the efficiencies at the mean operating point; the battery integrates the chemical energy OCV I dt,
  the I²R loss and the SOC; the motor and inverter losses heat lumped masses C dT/dt = P_loss − (T − T_coolant)/R_th.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np
from numpy.typing import NDArray

from suspkin.dynamics.elements import Powertrain

Arr = NDArray[np.float64]
RPM = 60.0 / (2.0 * math.pi)
CORNERS = ("FL", "FR", "RL", "RR")
#: interval of the electrical and thermal update (s); the wheel work is integrated every model step
FLUSH_DT = 1e-2
#: the power limit is held this far below the rule (the wheel speed rises between two torque updates)
POWER_MARGIN = 0.996

#: motors per layout: the wheels each motor drives
GROUPS = {"hub4": [[0], [1], [2], [3]], "rear_hub2": [[2], [3]], "rear_diff": [[2, 3]], "front_diff": [[0, 1]]}

#: labels of the setup keys this module adds (labels.LABELS takes them)
LABELS: dict[str, tuple[str, str]] = {
    "powertrain.motor_location": ("Motor location", ""),
    "powertrain.motor.continuous_torque_Nm": ("Motor continuous torque", "Nm"),
    "powertrain.motor.continuous_power_kW": ("Motor continuous power", "kW"),
    "powertrain.motor.rated_dc_voltage_V": ("Motor rated DC voltage", "V"),
    "powertrain.motor.gear_efficiency": ("Gear efficiency", ""),
    "powertrain.motor.efficiency_map": ("Motor efficiency map", ""),
    "powertrain.motor.loss_model.copper_W_per_Nm2": ("Motor copper loss", "W/Nm²"),
    "powertrain.motor.loss_model.iron_W_at_max_speed": ("Motor iron loss at max speed", "W"),
    "powertrain.motor.loss_model.constant_W": ("Motor constant loss", "W"),
    "powertrain.inverter.efficiency": ("Inverter efficiency", ""),
    "powertrain.battery.series_cells": ("Cells in series", ""),
    "powertrain.battery.capacity_Ah": ("Pack capacity", "Ah"),
    "powertrain.battery.internal_resistance_ohm": ("Pack resistance", "Ω"),
    "powertrain.battery.soc_start": ("Start SOC", ""),
    "powertrain.battery.max_discharge_A": ("Discharge current limit", "A"),
    "powertrain.battery.max_charge_A": ("Charge current limit", "A"),
    "powertrain.battery.cell_min_V": ("Cell minimum voltage", "V"),
    "powertrain.battery.cell_max_V": ("Cell maximum voltage", "V"),
    "powertrain.battery.ocv_curve.soc": ("OCV curve, SOC points", ""),
    "powertrain.battery.ocv_curve.cell_V": ("OCV curve, cell voltage", "V"),
    "powertrain.thermal.coolant_C": ("Coolant temperature", "°C"),
    "powertrain.thermal.motor.heat_capacity_J_per_K": ("Motor heat capacity", "J/K"),
    "powertrain.thermal.motor.resistance_K_per_W": ("Motor thermal resistance", "K/W"),
    "powertrain.thermal.motor.start_C": ("Motor start temperature", "°C"),
    "powertrain.thermal.motor.derate_start_C": ("Motor derating from", "°C"),
    "powertrain.thermal.motor.derate_end_C": ("Motor derating to continuous at", "°C"),
    "powertrain.thermal.inverter.heat_capacity_J_per_K": ("Inverter heat capacity", "J/K"),
    "powertrain.thermal.inverter.resistance_K_per_W": ("Inverter thermal resistance", "K/W"),
    "powertrain.thermal.inverter.start_C": ("Inverter start temperature", "°C"),
    "powertrain.thermal.inverter.derate_start_C": ("Inverter derating from", "°C"),
    "powertrain.thermal.inverter.derate_end_C": ("Inverter derating to continuous at", "°C"),
    "powertrain.regen.enabled": ("Regenerative braking", ""),
    "powertrain.regen.front_share": ("Regen front share", ""),
    "powertrain.regen.max_torque_fraction": ("Regen torque, share of the envelope", ""),
    "powertrain.regen.fade_start_kmh": ("Regen fades below", "km/h"),
    "powertrain.regen.fade_end_kmh": ("Regen zero below", "km/h"),
    "powertrain.traction_control.kp_Nm": ("Traction control P gain", "Nm"),
    "powertrain.traction_control.ki_Nm_per_s": ("Traction control I gain", "Nm/s"),
    "powertrain.torque_vectoring.enabled": ("Torque vectoring", ""),
    "powertrain.torque_vectoring.gain_Nm_s_per_rad": ("Torque vectoring gain", "Nm s/rad"),
    "powertrain.torque_vectoring.reference_understeer_deg_per_g": ("Torque vectoring reference understeer",
                                                                   "deg/g"),
    "powertrain.torque_vectoring.max_ay_g": ("Torque vectoring a_y limit", "g"),
    "powertrain.torque_vectoring.max_yaw_moment_Nm": ("Torque vectoring yaw moment limit", "Nm"),
}

#: logged channels: name -> (unit, description); "_X" names carry one channel per motor (FL…RR, or F / R)
CHANNELS: dict[str, tuple[str, str]] = {
    "battery_voltage": ("V", "battery terminal voltage"), "battery_current": ("A", "battery current (discharge +)"),
    "battery_power": ("kW", "power at the accumulator output (discharge +)"), "soc": ("%", "state of charge"),
    "energy": ("kWh", "net energy from the accumulator output"),
    "tv_yaw_moment": ("N m", "torque-vectoring yaw moment"), "tv_active": ("-", "1 while torque vectoring acts"),
    "yaw_rate_ref": ("deg/s", "torque-vectoring yaw-rate reference"),
    "motor_torque": ("N m", "motor shaft torque"), "motor_speed": ("rpm", "motor speed"),
    "motor_power": ("kW", "motor DC power (inverter input, discharge +)"), "motor_temp": ("°C", "motor temperature"),
    "inverter_temp": ("°C", "inverter temperature"), "tc_cut": ("-", "share of the torque traction control removed"),
    "derate": ("-", "thermal derating, 1 = full peak envelope"),
}


def loss_table(T_peak: float, n_max: float, c_cu: float, c_fe: float, c0: float) -> tuple[Arr, Arr, Arr]:
    """Efficiency table η(T, n) from the generic loss model (torque Nm, speed rpm)."""
    T = np.linspace(0.0, T_peak, 22)
    T[0] = 0.02 * T_peak
    n = np.linspace(0.0, n_max, 41)
    n[0] = 0.005 * n_max
    TT, NN = np.meshgrid(T, n, indexing="ij")
    P = TT * NN / RPM
    L = c_cu * TT ** 2 + c_fe * (NN / n_max) ** 1.5 + c0
    return T, n, P / (P + L)


class EfficiencyMap:
    """Bilinear η(|T|, n) on a grid (torque Nm, speed rpm), clamped at the edges and to ≥ 0.05."""

    def __init__(self, T: Arr, n: Arr, eta: Arr) -> None:
        self.T, self.n = np.asarray(T, float), np.asarray(n, float)
        self.eta = np.clip(np.asarray(eta, float), 0.05, 1.0)
        if self.eta.shape != (len(self.T), len(self.n)) or len(self.T) < 2 or len(self.n) < 2:
            raise ValueError("efficiency_map: efficiency must have one row per torque and one column per speed")
        if np.any(np.diff(self.T) <= 0) or np.any(np.diff(self.n) <= 0):
            raise ValueError("efficiency_map: torque_Nm and speed_rpm must increase")

    def __call__(self, T: Arr, n: Arr) -> Arr:
        x = np.clip(np.abs(T), self.T[0], self.T[-1])
        y = np.clip(np.abs(n), self.n[0], self.n[-1])
        i = np.minimum(np.searchsorted(self.T, x, "right") - 1, len(self.T) - 2)
        j = np.minimum(np.searchsorted(self.n, y, "right") - 1, len(self.n) - 2)
        T0, n0 = self.T[i], self.n[j]
        u = (x - T0) / (self.T[i + 1] - T0)
        v = (y - n0) / (self.n[j + 1] - n0)
        e = self.eta
        a = e[i, j] + (e[i + 1, j] - e[i, j]) * u
        b = e[i, j + 1] + (e[i + 1, j + 1] - e[i, j + 1]) * u
        return a + (b - a) * v


class Battery:
    """Pack: OCV(SOC) per cell × series cells, resistance, current and voltage limits; state SOC (0…1)."""

    def __init__(self, b: dict[str, Any]) -> None:
        c = b["ocv_curve"]
        self.soc_pts = np.asarray(c["soc"], float)
        self.cell_v = np.asarray(c["cell_V"], float)
        self.ns = float(b["series_cells"])
        self.Q = float(b["capacity_Ah"]) * 3600.0          # C
        self.R = float(b["internal_resistance_ohm"])
        self.I_dis = float(b["max_discharge_A"])
        self.I_ch = float(b["max_charge_A"])
        self.V_min = float(b["cell_min_V"]) * self.ns
        self.V_max = float(b["cell_max_V"]) * self.ns
        self.soc = float(b["soc_start"])

    def ocv(self, soc: float | None = None) -> float:
        return float(np.interp(self.soc if soc is None else soc, self.soc_pts, self.cell_v)) * self.ns

    def current(self, P: float, ocv: float | None = None) -> float:
        """Current (A, discharge +) for a terminal power P (W): the smaller root of R I² − OCV I + P = 0."""
        E = self.ocv() if ocv is None else ocv
        if self.R <= 0:
            return P / E
        d = E * E - 4.0 * self.R * P
        return (E - math.sqrt(max(d, 0.0))) / (2.0 * self.R)

    def max_discharge_power(self) -> float:
        """Largest terminal power (W): the current limit or the minimum voltage, whichever comes first."""
        E = self.ocv()
        I = self.I_dis if self.R <= 0 else min(self.I_dis, max((E - self.V_min) / self.R, 0.0))
        return I * (E - I * self.R)

    def max_charge_power(self) -> float:
        """Largest charging power (W, positive) at the terminals: the charge current limit or the maximum voltage."""
        E = self.ocv()
        I = self.I_ch if self.R <= 0 else min(self.I_ch, max((self.V_max - E) / self.R, 0.0))
        return I * (E + I * self.R)


class EVPowertrain(Powertrain):
    """The electric powertrain (see the module docstring). Keeps the ``Powertrain`` interface the model, the driver and
    the QSS envelope use (``wheel_limit``, ``torques``, ``coupling``, ``driven``, ``outboard``) and adds ``observe``
    (the car's state for torque vectoring), ``regen`` (brake blending), ``accumulate`` (the energy flow, every step),
    ``channels_now`` (logging) and ``summarise`` (run KPIs)."""

    def __init__(self, s: Any, tyre: Any = None) -> None:
        g = s.get
        mot = g("powertrain.motor")
        super().__init__(str(g("powertrain.layout")), float(mot["peak_torque_Nm"]), float(mot["reduction"]),
                         float(mot["max_power_kW"]) * 1e3, float(mot["max_speed_rpm"]), float(mot["efficiency"]),
                         float(g("powertrain.total_power_limit_kW") or 0.0) * 1e3, str(g("powertrain.diff")),
                         bool(g("powertrain.traction_control.enabled")),
                         float(g("powertrain.traction_control.slip_target")),
                         split=str(g("powertrain.torque_split")))
        self.location = str(g("powertrain.motor_location"))
        self.groups = GROUPS[self.layout]
        self.nm = len(self.groups)
        self.Gsum = np.zeros((self.nm, 4))                # motor <- its wheels (sum)
        for k, gr in enumerate(self.groups):
            self.Gsum[k, gr] = 1.0
        self.Gavg = self.Gsum / self.Gsum.sum(1, keepdims=True)   # motor speed: the mean of its wheels
        self.Gspread = self.Gavg.T.copy()                  # wheel torques <- motor (an open diff halves it)
        self.T_cont = float(mot["continuous_torque_Nm"])
        self.P_cont = float(mot["continuous_power_kW"]) * 1e3
        self.V_rated = float(mot["rated_dc_voltage_V"])
        self.eta_g = float(mot["gear_efficiency"])
        self.w_max = self.n_max / RPM
        em = mot.get("efficiency_map")
        if em in (None, ""):
            lm = mot["loss_model"]
            self.map = EfficiencyMap(*loss_table(self.T_motor, self.n_max, float(lm["copper_W_per_Nm2"]),
                                                 float(lm["iron_W_at_max_speed"]), float(lm["constant_W"])))
            self.map_source = "generic loss model (assumed)"
        elif em == "constant":
            self.map = EfficiencyMap([0.0, 1e6], [0.0, 1e9], np.full((2, 2), self.eta))
            self.map_source = f"constant {self.eta:g}"
        else:
            self.map = EfficiencyMap(em["torque_Nm"], em["speed_rpm"], em["efficiency"])
            self.map_source = "table"
        self.eta_inv = float(g("powertrain.inverter.efficiency"))
        self.battery = Battery(g("powertrain.battery"))
        th = g("powertrain.thermal")
        self.T_cool = float(th["coolant_C"])
        self.th_m = {k: float(v) for k, v in th["motor"].items()}
        self.th_i = {k: float(v) for k, v in th["inverter"].items()}
        rg = g("powertrain.regen")
        self.regen_on = bool(rg["enabled"])
        self.regen_front = float(rg["front_share"])
        self.regen_frac = float(rg["max_torque_fraction"])
        self.regen_fade = (float(rg["fade_end_kmh"]) / 3.6, float(rg["fade_start_kmh"]) / 3.6)
        tc = g("powertrain.traction_control")
        self.tc_kp, self.tc_ki = float(tc["kp_Nm"]), float(tc["ki_Nm_per_s"])
        tv = g("powertrain.torque_vectoring")
        self.tv_on = bool(tv["enabled"])
        self.tv_gain = float(tv["gain_Nm_s_per_rad"])
        self.tv_Kref = math.radians(float(tv["reference_understeer_deg_per_g"])) / 9.80665   # rad per m/s²
        self.tv_ay = float(tv["max_ay_g"]) * 9.80665
        self.tv_Mmax = float(tv["max_yaw_moment_Nm"])
        # car geometry for torque vectoring (set by build): wheelbase, tracks, rack -> mean road-wheel steer table
        self.L, self.tracks, self.steer_table = 1.55, (1.2, 1.2), (np.array([-1.0, 1.0]), np.array([-1.0, 1.0]))
        # the QSS envelope's drive-system efficiency (battery to wheel) at a mid operating point
        self.eta = self.eta_g * float(self.map(np.array([0.5 * self.T_motor]), np.array([0.5 * self.n_max]))[0]) * \
            self.eta_inv
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        b = self.battery
        self.soc0 = b.soc
        self.I = 0.0
        self.V = b.ocv()
        self.P_term = 0.0
        self.temp_m = np.full(self.nm, self.th_m["start_C"])
        self.temp_i = np.full(self.nm, self.th_i["start_C"])
        self.E = {"chemical": 0.0, "terminal": 0.0, "battery_loss": 0.0, "inverter_loss": 0.0, "motor_loss": 0.0,
                  "gear_loss": 0.0, "wheel": 0.0, "regen_terminal": 0.0}
        self._acc_T = np.zeros(4)                     # ∫ T dt
        self._acc_W = np.zeros(4)                     # ∫ T ω dt (wheel work)
        self._acc_t = 0.0
        self.tc_int = np.zeros(4)
        self.tc_cut = np.zeros(4)
        self.tv_M = 0.0
        self.r_ref = 0.0
        self._ctx = (0.0, 0.0, 0.0)                   # yaw rate, forward speed, road-wheel steer
        self._R_loaded = self.wheel_radius
        self.m_T = np.zeros(self.nm)
        self.m_n = np.zeros(self.nm)
        self.m_P = np.zeros(self.nm)
        self._der = self.derate()
        self._drive = np.zeros(4)

    @property
    def outboard(self) -> bool:
        return self.layout in ("hub4", "rear_hub2") and self.location == "hub"

    @property
    def n_motors(self) -> int:
        return self.nm

    @property
    def total_power(self) -> float:                    # noqa: D401 - the QSS reads it as an attribute
        """Terminal power available now (W): the rule limit and the battery's own limit."""
        rule = self._rule
        bat = self.battery.max_discharge_power()
        return min(rule, bat) if rule > 0 else bat

    @total_power.setter
    def total_power(self, v: float) -> None:
        self._rule = float(v)

    def derate(self) -> Arr:
        """Per motor 1 (peak envelope) … 0 (continuous envelope) from the motor and inverter temperatures."""
        def f(T: Arr, th: dict[str, float]) -> Arr:
            return np.clip((th["derate_end_C"] - T) / max(th["derate_end_C"] - th["derate_start_C"], 1e-6), 0.0, 1.0)
        return np.minimum(f(self.temp_m, self.th_m), f(self.temp_i, self.th_i))

    def motor_speed(self, omega: Arr) -> Arr:
        """Motor speed (rad/s) per motor from the wheel speeds."""
        return self.ratio * (self.Gavg @ np.abs(omega))

    def motor_limit(self, omega: Arr) -> Arr:
        """Motor shaft torque limit (N m) per motor at the wheel speeds: derated peak envelope, the DC-voltage scaled
        power and the speed limit."""
        f = self._der
        Tav = self.T_cont + f * (self.T_motor - self.T_cont)
        Pav = (self.P_cont + f * (self.P_motor - self.P_cont)) * min(max(self.V, 0.0) / self.V_rated, 1.0)
        wm = self.motor_speed(omega)
        return np.where(wm < self.w_max, np.minimum(Tav, Pav / np.maximum(wm, 1e-6)), 0.0)

    def _wheels(self, per_motor: Arr) -> Arr:
        return self.Gspread @ per_motor

    def wheel_limit(self, omega: Arr) -> Arr:
        """Largest drive torque per wheel (N m) at the wheel speeds."""
        return self._wheels(self.motor_limit(omega) * self.ratio * self.eta_g)

    # ------------------------------------------------------------------ electrical power of a torque set
    def _motor_torque(self, Tw: Arr) -> Arr:
        """Motor shaft torque per motor for wheel torques Tw (the gear loss: drive divides by η_g, regen multiplies)."""
        Tg = self.Gsum @ Tw
        return np.where(Tg >= 0.0, Tg / (self.ratio * self.eta_g), Tg * self.eta_g / self.ratio)

    def dc_power(self, Tw: Arr, omega: Arr) -> tuple[float, Arr]:
        """(total DC power W, per motor) for wheel torques Tw at the wheel speeds (signs: discharge +)."""
        Tm = self._motor_torque(Tw)
        wm = self.motor_speed(omega)
        P = Tm * wm
        eta = self.map(Tm, wm * RPM)
        Pe = np.where(P >= 0.0, P / eta / self.eta_inv, P * eta * self.eta_inv)
        return float(Pe.sum()), Pe

    # ------------------------------------------------------------------ driver interface
    def observe(self, st: Any, ev: dict[str, Any] | None) -> None:
        """The car's state the controllers need: yaw rate, forward speed and the mean front road-wheel steer."""
        r, d = self.steer_table
        self._ctx = (float(st.w[2]), float(st.V[0]), float(np.interp(st.rack, r, d)))
        if ev is not None:
            self._R_loaded = float(np.mean(ev["dist"]))        # the lever of the wheel torque at the ground

    def torques(self, throttle: float, omega: Arr, fz: Arr, slip: Arr, dt: float) -> Arr:
        """Wheel torques for the throttle: split by load (``split``), torque vectoring, traction control (feed-forward
        cap and PI on the slip), then the battery's power limit."""
        throttle = min(max(throttle, 0.0), 1.0)
        d = self.driven
        if throttle <= 0.0:
            self.tc_int[:] = 0.0
            self.tc_cut[:] = 0.0
            self.tv_M = 0.0
            return np.zeros(4)
        lim = self.wheel_limit(omega)
        T = self._split(throttle * float(lim.sum()), lim, fz)
        T = self._vector(T, lim)
        if self.tc_enabled:
            T = self._traction(T, fz, slip, dt)
        else:
            self.tc_cut[:] = 0.0
        if self.layout in ("rear_diff", "front_diff"):
            T = d * float(T.sum()) * 0.5
        return self._battery_limit(T, omega)

    def _split(self, demand: float, lim: Arr, fz: Arr) -> Arr:
        d = self.driven
        fzc = np.maximum(fz, 0.0)
        if self.layout in ("rear_diff", "front_diff"):
            share = d * 0.5
        elif self.split == "load":
            share = d * fzc
        else:
            share = d * np.array([fzc[0] + fzc[1], fzc[0] + fzc[1], fzc[2] + fzc[3], fzc[2] + fzc[3]]) * 0.5
        tot = share.sum()
        share = share / tot if tot > 0 else d / d.sum()
        T = demand * share
        if np.all(T <= lim):
            return T
        T = np.zeros(4)
        free = d > 0
        for _ in range(4):                                  # water-filling past saturated wheels
            rest = demand - float(T.sum())
            if rest <= 1e-9 or not free.any():
                break
            w = share * free
            w = w / w.sum() if w.sum() > 0 else free / free.sum()
            T = np.minimum(T + rest * w, lim)
            free = free & (T < lim - 1e-9)
        return T

    def _vector(self, T: Arr, lim: Arr) -> Arr:
        """Torque vectoring: the yaw-moment demand turned into a left/right torque difference on each driven axle with
        individual motors, added to the incoming left/right split (a zero demand leaves it unchanged), the axle sum
        kept, each wheel inside ±its limit."""
        self.tv_M = 0.0
        r, V, delta = self._ctx
        if V > 0.5:
            rr = V * delta / (self.L + self.tv_Kref * V * V)
            cap = self.tv_ay / max(V, 1.0)
            self.r_ref = min(max(rr, -cap), cap)
        else:
            self.r_ref = 0.0
        if not self.tv_on or V < 3.0 or self.layout in ("rear_diff", "front_diff"):
            return T
        M = min(max(self.tv_gain * (self.r_ref - r), -self.tv_Mmax), self.tv_Mmax)
        axles = [(0, 1, self.tracks[0]), (2, 3, self.tracks[1])]
        axles = [a for a in axles if self.driven[a[0]] > 0]
        out = T.copy()
        Mdone = 0.0
        for i, j, t in axles:
            dT = (M / len(axles)) * self._R_loaded / t
            # the vectoring difference on top of the incoming split (``torque_split``; M = 0 keeps it):
            # T_j (right) + dT, T_i (left) − dT, the axle sum kept, both within ±lim
            hi = min(lim[j] - T[j], T[i] + lim[i])
            lo = max(-lim[j] - T[j], T[i] - lim[i])
            dT = min(max(dT, lo), hi) if hi >= lo else 0.0
            out[i], out[j] = T[i] - dT, T[j] + dT
            Mdone += dT * t / self._R_loaded
        self.tv_M = Mdone
        return out

    def _traction(self, T: Arr, fz: Arr, slip: Arr, dt: float) -> Arr:
        """Feed-forward cap at tc_margin × peak Fx(Fz) × R, then PI on the slip ratio above the target (per wheel, the
        reduction kept between 0 and the wheel's torque, the integral frozen at those bounds)."""
        T0 = T.copy()
        if self.fx_peak_table is not None:
            cap = self.tc_margin * np.interp(np.maximum(fz, 0.0), *self.fx_peak_table) * self.wheel_radius
            if self.tyre_thermal is not None:                # the tyres' current grip (tyre thermal model)
                cap = cap * self.tyre_thermal.scale
            T = np.where(T > 0, np.minimum(T, cap), T)
        e = np.asarray(slip, float) - self.slip_target
        act = (e > 0) | (self.tc_int > 0)
        self.tc_int = np.where(act, np.maximum(self.tc_int + e * dt, 0.0), 0.0)
        red = np.where(act, self.tc_kp * np.maximum(e, 0.0) + self.tc_ki * self.tc_int, 0.0)
        pos = np.maximum(T, 0.0)
        sat = red >= pos
        self.tc_int = np.where(sat & (e > 0), self.tc_int - e * dt, self.tc_int)     # anti-windup
        red = np.minimum(red, pos)
        T = T - red * self.driven
        self.tc_cut = np.where(T0 > 1e-6, 1.0 - np.maximum(T, 0.0) / np.maximum(T0, 1e-6), 0.0) * self.driven
        return T

    def _battery_limit(self, T: Arr, omega: Arr) -> Arr:
        Pmax = self.total_power * POWER_MARGIN
        for _ in range(3):
            P, _ = self.dc_power(T, omega)
            if P <= Pmax or P <= 0:
                break
            T = T * (Pmax / P)
        return T

    def regen(self, brake: Arr, omega: Arr, dt: float) -> tuple[Arr, Arr]:
        """(drive torque per wheel, friction brake torque per wheel) for the brake demand ``brake`` (N m magnitude per
        wheel): the motors brake first (see the module docstring)."""
        self.tc_int[:] = 0.0
        self.tc_cut[:] = 0.0
        self.tv_M = 0.0
        brake = np.asarray(brake, float)
        self._vector(np.zeros(4), np.zeros(4))                    # the yaw-rate reference for logging
        if not self.regen_on or brake.sum() <= 0:
            return np.zeros(4), brake
        w = np.abs(np.asarray(omega, float))
        v = float(np.mean(w)) * self.wheel_radius
        lo, hi = self.regen_fade
        fade = min(max((v - lo) / max(hi - lo, 1e-6), 0.0), 1.0)
        if fade <= 0:
            return np.zeros(4), brake
        capw = self.wheel_limit(omega) / self.eta_g ** 2 * self.regen_frac * fade      # regen: T_w = T_m G / η_g
        d = self.driven > 0
        dem = np.where(d, brake, 0.0)
        cap = np.minimum(capw, dem)
        sgn = np.sign(np.where(w > 0, omega, 1.0))
        # the charge limit: the total regen torque scaled down to the power the battery takes
        Pch = self.battery.max_charge_power()
        P, _ = self.dc_power(-cap * sgn, omega)
        tot = float(cap.sum())
        if -P > Pch:
            tot *= max(Pch, 0.0) / -P
        # the front share of the total regen, each axle at most its own demand and envelope
        f_cap, r_cap = float(cap[0] + cap[1]), float(cap[2] + cap[3])
        if f_cap > 0 and r_cap > 0:
            f = min(self.regen_front * tot, f_cap)
            r = min(tot - f, r_cap)
            f = min(tot - r, f_cap)
        else:
            f, r = (tot * f_cap / max(f_cap + r_cap, 1e-9), tot * r_cap / max(f_cap + r_cap, 1e-9))
        rg = np.zeros(4)
        for (i, j), a, c in (((0, 1), f, f_cap), ((2, 3), r, r_cap)):
            if c > 0:
                rg[i], rg[j] = a * cap[i] / c, a * cap[j] / c
        P, _ = self.dc_power(-rg * sgn, omega)          # the split moves torque between efficiencies: re-check
        if -P > Pch:
            rg *= max(Pch, 0.0) / -P
        # torque vectoring on the regenerative torques too (the axle sums kept)
        return self._vector(-rg * sgn, capw), brake - rg

    # ------------------------------------------------------------------ energy flow
    def accumulate(self, ev: dict[str, Any], st_new: Any, drive: Arr, dt: float) -> None:
        """One model step: the wheel work Σ T ω with the step's midpoint wheel speed relative to the upright (the power
        of the drive torque in the model's equations), and every FLUSH_DT the electrical and thermal update (at the
        interval's mean torque and the current wheel speed)."""
        self._acc_T += drive * dt
        self._acc_W += drive * (ev["om_rel"] + st_new.Om - ev["Om_par"] * st_new.sd) * (0.5 * dt)
        self._acc_t += dt
        if self._acc_t >= FLUSH_DT - 1e-12:
            self._om = st_new.Om
            self.flush()

    def flush(self) -> None:
        t = self._acc_t
        if t <= 0:
            return
        Tw = self._acc_T / t
        Ww = self._acc_W
        self._acc_T, self._acc_W, self._acc_t = np.zeros(4), np.zeros(4), 0.0
        Tm = self._motor_torque(Tw)
        wm = self.motor_speed(getattr(self, "_om", np.zeros(4)))
        eta = self.map(Tm, wm * RPM)
        E_w = self.Gsum @ Ww                                                         # wheel work per motor (J)
        E_sh = np.where(E_w >= 0.0, E_w / self.eta_g, E_w * self.eta_g)
        E_el = np.where(E_sh >= 0.0, E_sh / eta, E_sh * eta)
        E_dc = np.where(E_el >= 0.0, E_el / self.eta_inv, E_el * self.eta_inv)
        b = self.battery
        P = float(E_dc.sum()) / t
        E0 = b.ocv()
        I = b.current(P, E0)
        b.soc -= I * t / b.Q
        self.I, self.V, self.P_term = I, E0 - I * b.R, P
        E = self.E
        E["wheel"] += float(E_w.sum())
        E["gear_loss"] += float(np.abs(E_sh - E_w).sum())
        E["motor_loss"] += float(np.abs(E_el - E_sh).sum())
        E["inverter_loss"] += float(np.abs(E_dc - E_el).sum())
        E["terminal"] += P * t
        E["battery_loss"] += I * I * b.R * t
        E["chemical"] += E0 * I * t
        if P < 0:
            E["regen_terminal"] += -P * t
        # lumped thermal masses, exact exponential update over the interval
        for temp, loss, th in ((self.temp_m, np.abs(E_el - E_sh) / t, self.th_m),
                               (self.temp_i, np.abs(E_dc - E_el) / t, self.th_i)):
            tau = th["heat_capacity_J_per_K"] * th["resistance_K_per_W"]
            T_inf = self.T_cool + loss * th["resistance_K_per_W"]
            temp[:] = T_inf + (temp - T_inf) * math.exp(-t / tau)
        self._der = self.derate()
        self.m_T, self.m_n, self.m_P = Tm, wm * RPM, E_dc / t

    # ------------------------------------------------------------------ logging and KPIs
    def motor_labels(self) -> list[str]:
        if self.layout in ("rear_diff", "front_diff"):
            return ["R" if self.layout == "rear_diff" else "F"]
        return [CORNERS[g[0]] for g in self.groups]

    def channel_units(self) -> dict[str, str]:
        out = {}
        for k, (u, _) in CHANNELS.items():
            if k in PER_MOTOR:
                for m in self.motor_labels():
                    out[f"{k}_{m}"] = u
            else:
                out[k] = u
        return out

    def channels_now(self) -> dict[str, float]:
        """One log sample of every powertrain channel."""
        out = {"battery_voltage": self.V, "battery_current": self.I, "battery_power": self.P_term * 1e-3,
               "soc": self.battery.soc * 100.0, "energy": self.E["terminal"] / 3.6e6, "tv_yaw_moment": self.tv_M,
               "tv_active": 1.0 if abs(self.tv_M) > 1.0 else 0.0, "yaw_rate_ref": math.degrees(self.r_ref)}
        der = self._der
        for k, m in enumerate(self.motor_labels()):
            g = self.groups[k]
            out[f"motor_torque_{m}"] = float(self.m_T[k])
            out[f"motor_speed_{m}"] = float(self.m_n[k])
            out[f"motor_power_{m}"] = float(self.m_P[k]) * 1e-3
            out[f"motor_temp_{m}"] = float(self.temp_m[k])
            out[f"inverter_temp_{m}"] = float(self.temp_i[k])
            out[f"tc_cut_{m}"] = float(np.max(self.tc_cut[g]))
            out[f"derate_{m}"] = float(der[k])
        return out

    def summarise(self, run: Any) -> dict[str, Any]:
        """Energy and thermal KPIs of a run; per lap (laps timing) the energy and the SOC at each lap end."""
        self.flush()
        E = self.E
        c = run.channels
        out: dict[str, Any] = {
            "energy_kWh": E["terminal"] / 3.6e6, "energy_chemical_kWh": E["chemical"] / 3.6e6,
            "regen_kWh": E["regen_terminal"] / 3.6e6, "soc_start_pct": self.soc0 * 100.0,
            "soc_end_pct": self.battery.soc * 100.0,
            "losses_kWh": {k: E[k] / 3.6e6 for k in ("battery_loss", "inverter_loss", "motor_loss", "gear_loss")},
            "wheel_work_kWh": E["wheel"] / 3.6e6, "motor_temp_max_C": float(np.max(self.temp_m)),
            "inverter_temp_max_C": float(np.max(self.temp_i))}
        if len(c.get("time", [])):
            out["battery_voltage_min_V"] = float(np.min(c["battery_voltage"]))
            out["battery_power_max_kW"] = float(np.max(c["battery_power"]))
            out["tv_active_share"] = float(np.mean(c["tv_active"]))
            out["tc_active_share"] = float(np.mean(np.max([c[k] for k in c if k.startswith("tc_cut_")], 0) > 0.01))
        cr = run.timing.get("crossings_s") or []
        if run.timing.get("kind") == "laps" and len(cr) >= 2 and len(c.get("time", [])):
            e = np.interp(cr, c["time"], c["energy"])
            soc = np.interp(cr, c["time"], c["soc"])
            out["lap_energy_kWh"] = np.diff(e).tolist()
            out["lap_soc_end_pct"] = soc[1:].tolist()
        return out


PER_MOTOR = ("motor_torque", "motor_speed", "motor_power", "motor_temp", "inverter_temp", "tc_cut", "derate")


def build_powertrain(s: Any, tyre: Any, maps: Any, x_axle: Arr, track: tuple[float, float]) -> EVPowertrain:
    """The setup's electric powertrain, with the car geometry torque vectoring needs."""
    pt = EVPowertrain(s, tyre)
    if hasattr(tyre, "fx0"):
        fzg = np.linspace(0.0, 4.0 * float(getattr(tyre, "Fz0", 1000.0)), 41)
        kk = np.linspace(0.0, 0.5, 101)
        pk = [float(np.max(np.abs(tyre.fx0(np.full(101, f), kk, np.zeros(101))[0]))) if f > 0 else 0.0 for f in fzg]
        pt.fx_peak_table = (fzg, np.asarray(pk))
    pt.wheel_radius = float(tyre.R0)
    pt.L = float(x_axle[0] - x_axle[1])
    pt.tracks = (float(track[0]), float(track[1]))
    mr = float(maps.front.rack.max())
    r = np.linspace(-mr, mr, 41)
    d = np.array([maps.mean_steer(float(x)) for x in r])
    pt.steer_table = (r, d)                              # rack increasing; np.interp needs only that
    return pt


def validate(s: Any) -> None:
    """Range checks of the electric powertrain keys (``setup.validate`` calls it)."""
    from suspkin.dynamics.setup import SetupError, _pos
    for k in ("powertrain.motor.continuous_torque_Nm", "powertrain.motor.continuous_power_kW",
              "powertrain.motor.rated_dc_voltage_V", "powertrain.battery.series_cells",
              "powertrain.battery.capacity_Ah",
              "powertrain.battery.max_discharge_A", "powertrain.thermal.motor.heat_capacity_J_per_K",
              "powertrain.thermal.motor.resistance_K_per_W", "powertrain.thermal.inverter.heat_capacity_J_per_K",
              "powertrain.thermal.inverter.resistance_K_per_W"):
        _pos(s, k)
    for k in ("powertrain.battery.internal_resistance_ohm", "powertrain.battery.max_charge_A",
              "powertrain.traction_control.kp_Nm", "powertrain.traction_control.ki_Nm_per_s",
              "powertrain.torque_vectoring.gain_Nm_s_per_rad", "powertrain.torque_vectoring.max_yaw_moment_Nm"):
        _pos(s, k, allow_zero=True)
    for k in ("powertrain.motor.gear_efficiency", "powertrain.inverter.efficiency"):
        v = float(s.get(k))
        if not 0.3 < v <= 1.0:
            raise SetupError(f"{s.source}: {k} must be between 0.3 and 1, got {v}")
    for k in ("powertrain.battery.soc_start", "powertrain.regen.front_share", "powertrain.regen.max_torque_fraction"):
        v = float(s.get(k))
        if not 0.0 <= v <= 1.0:
            raise SetupError(f"{s.source}: {k} must be between 0 and 1, got {v}")
    if float(s.get("powertrain.motor.continuous_torque_Nm")) > float(s.get("powertrain.motor.peak_torque_Nm")):
        raise SetupError(f"{s.source}: powertrain.motor.continuous_torque_Nm must not exceed the peak torque")
    if s.get("powertrain.motor_location") not in ("hub", "inboard"):
        raise SetupError(f"{s.source}: powertrain.motor_location must be hub or inboard")
    _validate_curve(s)


def _validate_curve(s: Any) -> None:
    from suspkin.dynamics.setup import SetupError
    c = s.get("powertrain.battery.ocv_curve")
    soc, v = c.get("soc") if isinstance(c, dict) else None, c.get("cell_V") if isinstance(c, dict) else None
    if not (isinstance(soc, list) and isinstance(v, list) and len(soc) == len(v) >= 2
            and all(b > a for a, b in zip(soc, soc[1:]))):
        raise SetupError(f"{s.source}: powertrain.battery.ocv_curve needs soc (increasing) and cell_V lists of the "
                         "same length")
    if bool(s.get("powertrain.torque_vectoring.enabled")) and s.get("powertrain.layout") in ("rear_diff", "front_diff"):
        raise SetupError(f"{s.source}: torque vectoring needs a motor per wheel (layout hub4 or rear_hub2), not a "
                         "differential")
    _validate_tables(s)


def _validate_tables(s: Any) -> None:
    from suspkin.dynamics.setup import SetupError
    em = s.get("powertrain.motor.efficiency_map")
    if em not in (None, "", "constant"):
        try:
            EfficiencyMap(em["torque_Nm"], em["speed_rpm"], em["efficiency"])
        except (KeyError, TypeError, ValueError) as exc:
            raise SetupError(f"{s.source}: powertrain.motor.efficiency_map needs torque_Nm, speed_rpm and an "
                             f"efficiency table ({exc})") from exc


def envelope(s: Any, n: int = 60) -> dict[str, Any]:
    """The powertrain at a glance for the app: total wheel force against speed (peak and continuous envelopes and the
    power limit) at the start SOC, the pack's voltage and energy. No car maps needed."""
    pt = EVPowertrain(s)
    R = 0.23
    try:
        from suspkin.tyre import load_tir
        p = s.resolve_path(s.get("tyre.file"))
        R = float(load_tir(p, accept_mf61=True).get("UNLOADED_RADIUS", R)) if p else R
    except Exception:  # noqa: BLE001 - the plot uses a typical radius
        pass
    v_max = pt.w_max / pt.ratio * R
    v = np.linspace(0.5, v_max, n)
    om = np.tile(v[:, None] / R, (1, 4))
    peak = np.array([pt.wheel_limit(w).sum() / R for w in om])
    pt.temp_m[:] = pt.temp_i[:] = 1e3                  # fully derated: the continuous envelope
    pt._der = pt.derate()
    cont = np.array([pt.wheel_limit(w).sum() / R for w in om])
    pt.reset()
    b = pt.battery
    P = pt.total_power
    power_line = np.minimum(P * pt.eta / np.maximum(v, 0.1), peak)
    soc = np.linspace(0, 1, 21)
    ocv = np.array([b.ocv(x) for x in soc])
    return {"speed_kmh": (v * 3.6).tolist(), "peak_N": peak.tolist(), "continuous_N": cont.tolist(),
            "power_limited_N": power_line.tolist(), "motors": pt.nm, "location": pt.location,
            "ocv_V": b.ocv(), "ocv_curve": {"soc": soc.tolist(), "V": ocv.tolist()},
            "pack_energy_kWh": float(np.sum(0.5 * (ocv[1:] + ocv[:-1]) * np.diff(soc)) * b.Q / 3.6e6),
            "power_limit_kW": P * 1e-3, "efficiency_source": pt.map_source, "wheel_radius_m": R,
            "eta_system": pt.eta}
