// Powertrain channel names (suspkin/dynamics/powertrain.py CHANNELS): per motor FL..RR, or F / R for one motor.
export const MOTORS = ['FL', 'FR', 'RL', 'RR', 'F', 'R'];

/** Channels the compare overlays fetch when a run has them. */
export const EV_CHANNELS = ['battery_voltage', 'battery_current', 'soc', 'battery_power', 'energy', 'tv_yaw_moment', 'tv_active', 'yaw_rate_ref',
  ...['motor_torque', 'tc_cut', 'motor_temp'].flatMap((k) => MOTORS.map((m) => `${k}_${m}`))];
