// Simulation workspace: the electric powertrain and racing-line pieces (components/Simulation.tsx places them):
// the powertrain box of the setup panel (wheel-force envelope, pack), the driving-line choice of the run panel,
// the energy and QSS rows of the run summary, and the powertrain plots.
import { fmt } from '../store';
import { sim, simApi, type RunData } from '../sim/simapi';
import { MOTORS } from '../sim/evchannels';
import '../sim/powertrain.css';

/** Tracks whose centreline can be replaced by the optimised line. */
export const LINE_KINDS = ['points', 'csv', 'endurance'];

/** Wheel force against speed: peak and continuous envelopes and the accumulator power limit. */
export function PowertrainBox(p: { pt: any }) {
  const e = p.pt;
  if (!e) return null;
  if (e.error) return <div class="ptbox small err" data-testid="sim-powertrain">{e.error}</div>;
  const W = 290, H = 120, L = 34, B = 18;
  const vmax = Math.max(...e.speed_kmh), fmax = Math.max(...e.peak_N) * 1.08;
  const px = (v: number, f: number) => `${(L + v / vmax * (W - L - 6)).toFixed(1)},${(H - B - f / fmax * (H - B - 6)).toFixed(1)}`;
  const line = (ys: number[]) => e.speed_kmh.map((v: number, i: number) => px(v, ys[i])).join(' ');
  const ticks = [0, 0.5, 1].map((u) => Math.round(fmax * u / 100) * 100);
  return <div class="ptbox" data-testid="sim-powertrain">
    <div class="small"><b>{e.layout_text[0].toUpperCase() + e.layout_text.slice(1)}</b>, {e.location === 'hub' ? 'hub motors' : 'inboard motors'}; pack {fmt(e.ocv_V, 0)} V open circuit, {fmt(e.pack_energy_kWh, 2)} kWh; power limit {fmt(e.power_limit_kW, 0)} kW</div>
    <svg width={W} height={H} class="dplot" data-testid="sim-envelope" aria-label="Total wheel force against speed">
      {ticks.map((t) => { const y = H - B - t / fmax * (H - B - 6); return <><line x1={L} y1={y} x2={W - 4} y2={y} class="padgrid" /><text x={L - 3} y={y + 3} class="dlbl" text-anchor="end">{t}</text></>; })}
      <polyline points={line(e.continuous_N)} class="ptline cont" />
      <polyline points={line(e.power_limited_N)} class="ptline pow" />
      <polyline points={line(e.peak_N)} class="padline" />
      <text x={W - 4} y={H - 4} class="dlbl" text-anchor="end">{fmt(vmax, 0)} km/h</text>
      <text x={L} y={H - 4} class="dlbl">0</text>
      <text x={L + 4} y={12} class="dlbl">wheel force (N)</text>
    </svg>
    <div class="ptkey small"><span><span class="sw" style={{ background: 'var(--accent)' }} />Peak</span>
      <span><span class="sw" style={{ background: 'var(--link-tierod)' }} />At the power limit</span>
      <span><span class="sw" style={{ background: 'var(--text-muted)' }} />Continuous (derated)</span></div>
    <div class="note small">Motor efficiency: {e.efficiency_source}; battery to wheel about {fmt(e.eta_system * 100, 0)} %.</div>
  </div>;
}

/** Driving line for drawn, CSV and endurance tracks: the centreline or the minimum-curvature line. */
export function LineControls(p: { track: any }) {
  const track = p.track;
  if (!LINE_KINDS.includes(track.kind)) return null;
  const set = (patch: any) => void simApi.track({ ...sim.get().track, ...patch });
  return <>
    <div class="gc l">Driving line</div>
    <div class="gc v span2"><select class="gin" value={track.line ?? 'centreline'} aria-label="Driving line" data-testid="sim-line"
      onChange={(e) => set({ line: (e.target as HTMLSelectElement).value })}>
      <option value="centreline">Centreline</option><option value="optimised">Optimised (minimum curvature)</option></select></div>
    {track.line === 'optimised' && <>
      <div class="gc l">Clearance to the cones</div>
      <div class="gc v"><input class="gin num" value={String(track.margin_m ?? 0.3)} aria-label="Clearance to the cones"
        onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); if (isFinite(x) && x >= 0) set({ margin_m: x }); }} /></div>
      <div class="gc u">m</div></>}
  </>;
}

/** Line numbers under the track description. */
export function LineInfo(p: { geo: any }) {
  const i = p.geo?.info;
  if (!p.geo?.racing_line || !i) return null;
  return <div class="gc span3 small muted" data-testid="sim-line-info">Optimised line {fmt(i.line_length_m, 1)} m (centreline {fmt(i.centreline_length_m, 1)} m),
    bending ∫κ²ds {fmt(i.bending_energy_line, 3)} against {fmt(i.bending_energy_centreline, 3)} 1/m; car half width {fmt(i.half_width_m, 2)} m plus {fmt(i.margin_m, 2)} m.</div>;
}

/** Energy, battery and QSS rows of a run's result. */
export function EnergySummary(p: { d: RunData }) {
  const s = p.d.summary ?? {}, t = p.d.timing ?? {};
  const rows: [string, any, string, number][] = [];
  if (s.energy_kWh !== undefined) {
    rows.push(['Energy used', s.energy_kWh, 'kWh', 3], ['Regenerated', s.regen_kWh, 'kWh', 3], ['SOC at the end', s.soc_end_pct, '%', 1],
      ['Lowest battery voltage', s.battery_voltage_min_V, 'V', 0], ['Max motor temperature', s.motor_temp_max_C, '°C', 1]);
  }
  const lapE: number[] | undefined = s.lap_energy_kWh;
  return <>
    {rows.filter((r) => r[1] !== null && r[1] !== undefined).map((r) => <><div class="gc l">{r[0]}</div><div class="gc v num">{fmt(r[1], r[3])}</div><div class="gc u">{r[2]}</div></>)}
    {lapE && lapE.length > 0 && <div class="gc span3 small num" data-testid="sim-lap-energy">Energy per lap: {lapE.map((x) => fmt(x, 3)).join(', ')} kWh; lap times {(t.laps_s ?? []).map((x: number) => fmt(x, 2)).join(', ')} s</div>}
    {s.qss_time_s !== undefined && s.qss_time_s !== null && <div class="gc span3 small" data-testid="sim-qss">
      QSS prediction {fmt(s.qss_time_s, 3)} s at {Math.round((s.qss_pct_of_limit ?? 0.85) * 100)} % of the limit ({fmt(s.qss_time_full_limit_s, 3)} s at the limit), {s.line === 'optimised' ? 'optimised line' : 'centreline'}{s.qss_tyre_grip_scale !== undefined && s.qss_tyre_grip_scale !== null ? <>, on the starting tyre grip ×{fmt(s.qss_tyre_grip_scale, 3)}</> : null}
      {t.time_s !== undefined && t.time_s !== null ? <>; simulated {fmt(t.time_s, 3)} s ({s.sim_vs_qss_pct >= 0 ? '+' : ''}{fmt(s.sim_vs_qss_pct, 1)} %)</> : null}</div>}
  </>;
}

const MOTOR_COLORS: Record<string, string> = { FL: '--link-lower', FR: '--link-upper', RL: '--link-tierod', RR: '--roll-centre', F: '--link-lower', R: '--link-tierod' };

/** Plots of the powertrain channels a run has. */
export function evPlots(d: RunData | undefined) {
  const ch = d?.channels;
  if (!ch || !ch.soc) return [];
  const per = (k: string) => MOTORS.filter((m) => ch[`${k}_${m}`]).map((m) => `${k}_${m}`);
  const cols = (k: string) => per(k).map((c) => MOTOR_COLORS[c.split('_').pop()!]);
  return [
    { title: 'Motor torque', unit: 'N m', ch: per('motor_torque'), colors: cols('motor_torque'), d: 1 },
    { title: 'Battery voltage, power', unit: 'V, kW', ch: ['battery_voltage', 'battery_power'], colors: ['--accent', '--link-tierod'], d: 1 },
    { title: 'State of charge', unit: '%', ch: ['soc'], colors: ['--accent'], d: 2 },
    { title: 'Traction control cut', unit: '-', ch: per('tc_cut'), colors: cols('tc_cut'), d: 2 },
    { title: 'Yaw rate and the torque-vectoring reference', unit: 'deg/s', ch: ['yaw_rate', 'yaw_rate_ref'], colors: ['--accent', '--text-muted'], d: 1 },
    { title: 'Torque-vectoring yaw moment', unit: 'N m', ch: ['tv_yaw_moment'], colors: ['--link-upper'], d: 0 },
  ];
}

/** The line to draw in the replay: the run's own, else the previewed track's. */
export function lineFor(replay: any, geo: any): number[][] | null {
  if (replay?.meta?.line_xy) return replay.meta.line_xy;
  if (geo?.racing_line) return geo.x.map((x: number, i: number) => [x, geo.y[i]]);
  return null;
}
