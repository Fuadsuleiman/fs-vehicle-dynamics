// Lap time: every event timed in seconds of computing on the measured g-g-V envelope of the full model, the
// Formula Student points, and what each parameter is worth (dynamics/quicklap.py). The transient run with a driver
// stays in the Simulation tab; this is the fast answer for design decisions.
import { useEffect, useRef, useState } from 'preact/hooks';
import { api } from '../api';
import { askPath } from '../files';
import { Icon } from '../icons';
import { lab } from '../lab/lab';
import { fmt, store, useStore } from '../store';
import { Chart, type Series } from './Chart';
import '../lab/lab.css';

type Trace = { s_m: number[]; v_kph: number[]; ax_g: number[]; ay_g: number[]; x_m: number[]; y_m: number[] };
type Ev = { track: string; time_s: number; lap_time_s?: number; laps?: number; length_m: number; v_max_kph: number; v_min_kph: number; v_end_kph: number;
  v_mean_kph: number; ay_max_g: number; ax_max_g: number; ax_min_g: number; energy_battery_kWh: number; points: number; points_max: number;
  t_min_s: number; line: string; warnings: string[]; trace?: Trace };
type Events = { events: Record<string, Ev>; assumed_t_min: string[]; rules: string; points_total: number; points_max: number; pct_of_limit: number;
  gg: { speed_kph: number; ay_g: number[]; ax_g: number[] }[]; geometry: string; car: string; criterion: string };
type SensRow = { id: string; label: string; step: number; unit: string; dt?: Record<string, number>; dpoints?: Record<string, number>; dpoints_total?: number; error?: string };
type Sens = { rows: SensRow[]; note: string; base: Events };

const NAMES: Record<string, string> = { acceleration: 'Acceleration', skidpad: 'Skidpad', autocross: 'Autocross', endurance: 'Endurance' };
const ORDER = ['acceleration', 'skidpad', 'autocross', 'endurance'];
const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

type QState = { setup: 'sim' | 'a' | 'b'; pct: string; criterion: string; line: string; autocross: string; endurance: string;
  tmin: Record<string, string>; res: Events | null; sens: Sens | null; busy: string; error: string; sel: string;
  /** the typed steps of the study (camber, ride height, tyre pressure): on or off, and the step of each (blank = left out) */
  geoOn: boolean; geoSteps: Record<string, string>;
  /** the courses that come with suspkin (invented and real), and the width of a chosen one whose file has none */
  courses: Course[]; width: Record<string, number | null> };
type Course = { name: string; label: string; path: string; real: boolean; width_m: number | null; about: string; note: string };
const GEO_FIELDS: [string, string, string][] = [['camber_front', 'Front camber', 'deg'], ['camber_rear', 'Rear camber', 'deg'],
  ['ride_front', 'Front ride height', 'mm'], ['ride_rear', 'Rear ride height', 'mm'], ['pressure', 'Tyre pressure', 'kPa']];
// module state: leaving the tab keeps the results
let Q: QState = { setup: 'sim', pct: '95', criterion: 'axle', line: 'optimised', autocross: '', endurance: '', tmin: {}, res: null, sens: null, busy: '', error: '', sel: 'autocross',
  geoOn: false, geoSteps: { camber_front: '-0.5', camber_rear: '-0.5', ride_front: '-5', ride_rear: '-5', pressure: '10' },
  courses: [], width: {} };

function hex(c: string): [number, number, number] {
  const m = /^#?([0-9a-f]{6})/i.exec(c.trim());
  if (!m) return [128, 128, 128];
  const n = parseInt(m[1], 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}
const mix = (a: [number, number, number], b: [number, number, number], t: number) => `rgb(${a.map((x, i) => Math.round(x + (b[i] - x) * t)).join(',')})`;

/** The track seen from above, coloured from the slowest (blue) to the fastest (red) speed of the lap. */
function TrackMap(p: { tr: Trace; width: number; height: number }) {
  const { x_m: xs, y_m: ys, v_kph: v } = p.tr;
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const pad = 14;
  const s = Math.min((p.width - 2 * pad) / Math.max(x1 - x0, 1), (p.height - 2 * pad - 14) / Math.max(y1 - y0, 1));
  const X = (x: number) => pad + (x - x0) * s + (p.width - 2 * pad - (x1 - x0) * s) / 2;
  const Y = (y: number) => p.height - pad - (y - y0) * s - (p.height - 2 * pad - 14 - (y1 - y0) * s) / 2;
  const lo = Math.min(...v), hi = Math.max(...v);
  const ca = hex(css('--link-lower')), cb = hex(css('--roll-centre'));
  const segs = [];
  for (let i = 1; i < xs.length; i++) {
    const t = hi > lo ? ((v[i] + v[i - 1]) / 2 - lo) / (hi - lo) : 0;
    segs.push(<line x1={X(xs[i - 1])} y1={Y(ys[i - 1])} x2={X(xs[i])} y2={Y(ys[i])} stroke={mix(ca, cb, t)} stroke-width={3} stroke-linecap="round" />);
  }
  return <svg class="chart" width={p.width} height={p.height} role="img" aria-label="Track map coloured by speed" data-testid="quick-map">
    <text x={6} y={12} class="ct">Speed on the track</text>
    {segs}
    <text x={6} y={p.height - 4} class="cl" fill={mix(ca, cb, 0)}>{fmt(lo, 0)} km/h</text>
    <text x={p.width - 6} y={p.height - 4} class="cl" text-anchor="end">{fmt(hi, 0)} km/h</text>
    <rect x={62} y={p.height - 11} width={p.width - 124} height={5} fill="url(#spd)" />
    <defs><linearGradient id="spd"><stop offset="0" stop-color={mix(ca, cb, 0)} /><stop offset="1" stop-color={mix(ca, cb, 1)} /></linearGradient></defs>
  </svg>;
}

export function LapTime() {
  const model = useStore((s) => s.model);
  useStore((s) => s.theme); useStore((s) => s.systemDark);
  const [, force] = useState(0);
  const set = (p: Partial<QState>) => { Q = { ...Q, ...p }; force((n) => n + 1); };
  const host = useRef<HTMLDivElement>(null);
  const [w, setW] = useState(900);
  useEffect(() => {
    const el = host.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setW(el.clientWidth));
    ro.observe(el);
    return () => ro.disconnect();
  }, [model]);
  useEffect(() => { if (!Q.courses.length) void api<any>('/api/quick/info').then((r) => set({ courses: r.courses ?? [] })).catch(() => null); }, []);
  if (!model) return <div class="work lab"><div class="panel" style={{ flex: 1 }}><div class="empty">Open a car to time the events.</div></div></div>;
  const body = () => {
    const tm: Record<string, number> = {};
    for (const [k, v] of Object.entries(Q.tmin)) { const x = parseFloat(v); if (isFinite(x) && x > 0) tm[k] = x; }
    return { pct: parseFloat(Q.pct) || 95, criterion: Q.criterion, line: Q.line, t_min: tm,
      changes: Q.setup === 'sim' ? {} : lab.changes(Q.setup),
      autocross: Q.autocross ? { kind: 'csv', path: Q.autocross, ...(Q.width.autocross ? { width_m: Q.width.autocross } : {}) } : null,
      endurance: Q.endurance ? { kind: 'endurance', path: Q.endurance, ...(Q.width.endurance ? { width_m: Q.width.endurance } : {}) } : null };
  };
  const run = async () => {
    set({ busy: 'Timing the events (the first time measures the grip envelope, about 20 s)…', error: '' });
    try { set({ res: await api<Events>('/api/quick/events', body()), busy: '' }); } catch (e: any) { set({ busy: '', error: e.message }); }
  };
  const study = async () => {
    const sizes: Record<string, number> = {};
    if (Q.geoOn) for (const [id] of GEO_FIELDS) { const x = parseFloat((Q.geoSteps[id] ?? '').replace(',', '.')); if (isFinite(x) && x !== 0) sizes[id] = x; }
    const n = Object.keys(sizes).length;
    set({ busy: `Sensitivity study: each parameter rebuilds the car and its envelope, about a minute in all${n ? `, and about ${Math.max(1, Math.round(n * 0.5))} more for the ${n} alignment and tyre step${n > 1 ? 's' : ''}` : ''}…`, error: '' });
    try { const s = await api<Sens>('/api/quick/sensitivity', { ...body(), ...(n ? { extra_steps: Object.keys(sizes), step_sizes: sizes } : {}) }); set({ sens: s, busy: '' }); } catch (e: any) { set({ busy: '', error: e.message }); }
  };
  const browse = async (key: 'autocross' | 'endurance') => {
    const p = await askPath(`${NAMES[key]} track`, 'Centreline CSV (x, y in metres, optional width)', Q[key], 'open', [{ name: 'CSV', extensions: ['csv'] }]);
    if (p) set({ [key]: p, width: { ...Q.width, [key]: null } } as any);
  };
  const course = (key: 'autocross' | 'endurance', name: string) => {
    const c = Q.courses.find((x) => x.name === name);
    if (c) set({ [key]: c.path, width: { ...Q.width, [key]: c.width_m } } as any);
  };
  const res = Q.res;
  const ev = res?.events[Q.sel] ?? null;
  const tr = ev?.trace;
  const cw = Math.max(260, Math.floor((w - 12) / 3));
  const speed: Series[] = tr ? [{ name: 'Speed', color: css('--accent'), xs: tr.s_m, ys: tr.v_kph }] : [];
  const gg: Series[] = res ? res.gg.map((g, i) => ({ name: `${fmt(g.speed_kph, 0)} km/h`, color: [css('--link-lower'), css('--link-upper'), css('--roll-centre')][i % 3], xs: g.ay_g, ys: g.ax_g })) : [];
  const maxd = Math.max(...(Q.sens?.rows ?? []).map((r) => Math.abs(r.dpoints_total ?? 0)), 1e-9);
  return <div class="work lab" data-testid="lap-time">
    <section class="panel labknobs" aria-label="Events">
      <div class="phead"><span>Events</span><span class="muted small">{model.name}</span></div>
      <div class="simscroll">
        <div class="qform">
          <label>Setup <select class="field" data-testid="quick-setup" value={Q.setup} onChange={(e) => set({ setup: (e.target as HTMLSelectElement).value as any })}>
            <option value="sim">the Simulation tab's setup</option><option value="a">Setup lab, A</option><option value="b">Setup lab, B</option></select></label>
          <label title="A driver does not hold the limit everywhere: 100 % is the car's own limit, a good driver 90 to 97 %">Share of the limit driven
            <input class="field num" style={{ width: '52px' }} data-testid="quick-pct" value={Q.pct} onInput={(e) => set({ pct: (e.target as HTMLInputElement).value })} /> %</label>
          <label title="Between pure cornering and pure braking the limit depends on what counts as the limit">Braking into a corner
            <select class="field" value={Q.criterion} onChange={(e) => set({ criterion: (e.target as HTMLSelectElement).value })}>
              <option value="axle">an inside wheel may lock</option><option value="tyre">no wheel locks or spins</option></select></label>
          <label>Driving line <select class="field" value={Q.line} onChange={(e) => set({ line: (e.target as HTMLSelectElement).value })}>
            <option value="optimised">optimised inside the track</option><option value="centreline">centreline</option></select></label>
          {(['autocross', 'endurance'] as const).map((k) => <div class="qtrack">
            <span>{NAMES[k]} track</span>
            <span class="muted small qpath" title={Q.courses.find((c) => c.path === Q[k])?.note ?? Q[k]}>{Q[k] ? (Q.courses.find((c) => c.path === Q[k])?.label ?? Q[k].split(/[\\/]/).pop()) : 'bundled example (invented)'}</span>
            <select class="field qcourse" aria-label={`${NAMES[k]} track: a course that comes with suspkin`} data-testid={`quick-course-${k}`} value=""
              onChange={(e) => { const v = (e.target as HTMLSelectElement).value; if (v) course(k, v); }}>
              <option value="">Choose…</option>
              {Q.courses.map((c) => <option value={c.name}>{c.label}</option>)}</select>
            <button class="btn" data-testid={`quick-browse-${k}`} onClick={() => void browse(k)}>CSV…</button>
            {Q[k] && <button class="btn link" onClick={() => set({ [k]: '', width: { ...Q.width, [k]: null } } as any)}>example</button>}
          </div>)}
          <div class="shead">Fastest team's time (s)</div>
          {ORDER.map((k) => <label>{NAMES[k]}{k === 'endurance' ? ', whole distance' : ''}
            <input class="field num" style={{ width: '70px' }} data-testid={`quick-tmin-${k}`} placeholder={res ? fmt(res.events[k]?.t_min_s, 2) : 'assumed'}
              value={Q.tmin[k] ?? ''} onInput={(e) => set({ tmin: { ...Q.tmin, [k]: (e.target as HTMLInputElement).value } })} /></label>)}
          <div class="small muted">Left empty, the fastest team is taken as 5 % quicker than this car, and the points say so. Type the best times of your competition for real points.</div>
          <div class="row2">
            <button class="btn primary" data-testid="quick-run" disabled={!!Q.busy} onClick={run}><Icon name="stopwatch" size={13} />Time the events</button>
            <button class="btn" data-testid="quick-sens" disabled={!!Q.busy} onClick={study}><Icon name="chart-dots" size={13} />What is each change worth</button>
          </div>
          {Q.busy && <div class="small labmsg" role="status" data-testid="quick-busy">{Q.busy}</div>}
          {Q.error && <div class="err small" role="alert" data-testid="quick-error">{Q.error}</div>}
        </div>
        <div class="small muted labfoot">Quasi-steady: the car at the edge of its measured grip envelope along the line, no transients and no driver. It is the quick answer for comparing designs;
          run the event in the Simulation tab for the driven lap. Points: {res?.rules ?? 'FS Rules 2027 v1.0, D 9.1.1'} (check your competition's handbook).
          <button class="btn link" onClick={() => store.set({ tab: 'simulation' })}>Open Simulation</button></div>
      </div>
    </section>
    <div class="center" ref={host}>
      {!res && <section class="panel invite-panel" aria-label="Event times">
        <div class="invite" data-testid="quick-empty">
          <span class={'invite-icon' + (Q.busy ? ' busy' : '')}><Icon name={Q.busy ? 'loader-2' : 'stopwatch'} size={26} stroke={1.5} /></span>
          <h2>{Q.busy ? 'Timing the events' : 'Time the four events'}</h2>
          <p>{Q.busy || 'Acceleration, skidpad, autocross and endurance, driven at the edge of this car\'s grip, with the points each one scores.'}</p>
          {!Q.busy && <button class="btn primary" data-testid="quick-run-invite" onClick={run}><Icon name="stopwatch" size={13} />Time the events</button>}
        </div>
      </section>}
      {res && <section class="panel" style={{ flex: '0 0 auto', overflow: 'auto', maxHeight: '45%' }} aria-label="Event times">
        {res && <table class="findings" data-testid="quick-table">
          <thead><tr><th>Event</th><th style={{ textAlign: 'right' }}>Time (s)</th><th style={{ textAlign: 'right' }}>Points</th><th style={{ textAlign: 'right' }}>Top speed (km/h)</th>
            <th style={{ textAlign: 'right' }}>Mean speed (km/h)</th><th style={{ textAlign: 'right' }}>Peak lateral (g)</th><th style={{ textAlign: 'right' }}>Energy (kWh)</th><th>Track</th></tr></thead>
          <tbody>
            {ORDER.filter((k) => res.events[k]).map((k) => { const e = res.events[k]; return <tr class={Q.sel === k ? 'sel' : ''} tabIndex={0} data-testid={`quick-row-${k}`} onClick={() => set({ sel: k })}
              onKeyDown={(x) => { if (x.key === 'Enter') set({ sel: k }); }}>
              <td>{NAMES[k]}</td>
              <td class="val" data-testid={`quick-time-${k}`}>{fmt(e.time_s, k === 'endurance' ? 1 : 3)}{k === 'endurance' ? ` (lap ${fmt(e.lap_time_s, 3)})` : ''}</td>
              <td class="val">{fmt(e.points, 1)} of {fmt(e.points_max, 0)}{res.assumed_t_min.includes(k) ? ' *' : ''}</td>
              <td class="val">{fmt(e.v_max_kph, 0)}</td><td class="val">{fmt(e.v_mean_kph, 1)}</td><td class="val">{fmt(e.ay_max_g, 2)}</td><td class="val">{fmt(e.energy_battery_kWh, 3)}</td>
              <td class="muted desc">{fmt(e.length_m, 0)} m{k === 'endurance' ? ` x ${fmt(e.laps, 1)} laps` : ''}{k === 'autocross' || k === 'endurance' ? `, ${e.line} line` : ''}</td></tr>; })}
            <tr><td><b>Total</b></td><td /><td class="val" data-testid="quick-total">{fmt(res.points_total, 1)} of {fmt(res.points_max, 0)}</td><td colSpan={5} /></tr>
          </tbody>
        </table>}
        {res && <div class="small muted" style={{ padding: '3px 8px' }}>{res.assumed_t_min.length ? '* scored against an assumed fastest team (5 % quicker than this car). ' : ''}At {fmt(res.pct_of_limit * 100, 0)} % of the limit.
          Energy at the accumulator, no recuperation. Car: {res.car}, {res.geometry}.</div>}
        {res && Object.values(res.events).flatMap((e) => e.warnings).map((x) => <div class="small warnnote" style={{ padding: '2px 8px' }}>{x}</div>)}
      </section>}
      {res && <section class="panel" style={{ flex: 1, minHeight: 0, overflow: 'auto' }} aria-label="Lap traces">
        {tr && ev && <div class="quickcharts">
          <Chart width={cw} height={230} title={`${NAMES[Q.sel]}: speed (km/h)`} xLabel="Distance (m)" yLabel="km/h" series={speed} zero testid="quick-speed" />
          <TrackMap tr={tr} width={cw} height={230} />
          <Chart width={cw} height={230} title="Grip envelope and this lap (g)" xLabel="Lateral (g)" yLabel="Longitudinal (g)" equal testid="quick-gg"
            series={[...gg, { name: '', color: css('--text'), xs: tr.ay_g, ys: tr.ax_g, width: 1.1, dots: true }]} />
        </div>}
        {!tr && res && <div class="empty">Select an event above for its traces.</div>}
      </section>}
    </div>
    <section class="panel labkpi" style={{ flex: '0 0 420px' }} aria-label="Sensitivity">
      <div class="phead"><span>What each change is worth</span></div>
      <div class="simscroll">
        <div class="sensextra" data-testid="quick-extra">
          <label class="ab-check"><input type="checkbox" checked={Q.geoOn} data-testid="quick-geo-on" onChange={(e) => set({ geoOn: (e.target as HTMLInputElement).checked })} />
            <span>Also step the alignment and the tyre pressure. Each one is solved to the car's shims and rod turns and mapped again, about half a minute per step.</span></label>
          {Q.geoOn && <div class="sensgrid">
            {GEO_FIELDS.map(([id, label, unit]) => <label>{label}
              <span><input class="field num" data-testid={`quick-step-${id}`} value={Q.geoSteps[id] ?? ''} placeholder="left out" aria-label={`${label} step in ${unit}`}
                onInput={(e) => set({ geoSteps: { ...Q.geoSteps, [id]: (e.target as HTMLInputElement).value } })} /> {unit}</span></label>)}
            <div class="small muted" style={{ gridColumn: '1 / -1' }}>A blank step is left out. Pressure needs a tyre file with pressure terms (MF 6.1).</div>
          </div>}
        </div>
        {!Q.sens && <div class="invite small-invite">
          <span class={'invite-icon' + (Q.busy ? ' busy' : '')}><Icon name={Q.busy ? 'loader-2' : 'chart-dots'} size={22} stroke={1.5} /></span>
          <p>Which change buys the most points? Each parameter is stepped once, the car rebuilt and every event timed again.</p>
          <button class="btn" data-testid="quick-sens-invite" disabled={!!Q.busy} onClick={study}><Icon name="chart-dots" size={13} />What is each change worth</button>
        </div>}
        {Q.sens && <table class="findings kpis" data-testid="quick-sens-table">
          <thead><tr><th>Change</th><th style={{ textAlign: 'right' }}>Autocross (s)</th><th style={{ textAlign: 'right' }}>Endurance lap (s)</th><th style={{ textAlign: 'right' }}>Points</th><th /></tr></thead>
          <tbody>{Q.sens.rows.map((r) => r.error ? <tr data-testid={`sens-${r.id}`}><td>{r.label}</td><td colSpan={4} class="muted">{r.error}</td></tr> : <tr data-testid={`sens-${r.id}`}>
            <td>{r.label} <span class="muted">{r.unit.startsWith('+') || /%$/.test(r.unit) ? r.unit.replace(/^(\d)/, '+$1') : `${r.step > 0 ? '+' : ''}${r.step} ${r.unit}`}</span></td>
            <td class="val">{(r.dt!.autocross > 0 ? '+' : '') + r.dt!.autocross.toFixed(3)}</td>
            <td class="val">{(() => { const laps = Q.sens!.base.events.endurance?.laps ?? 1; const d = r.dt!.endurance / laps; return (d > 0 ? '+' : '') + d.toFixed(3); })()}</td>
            <td class={'val ' + ((r.dpoints_total ?? 0) > 0.05 ? 'dgood' : (r.dpoints_total ?? 0) < -0.05 ? 'dbad' : '')}>{((r.dpoints_total ?? 0) > 0 ? '+' : '') + (r.dpoints_total ?? 0).toFixed(1)}</td>
            <td style={{ width: '70px' }}><div class={'sbar ' + ((r.dpoints_total ?? 0) >= 0 ? 'pos' : 'neg')} style={{ width: `${Math.round(Math.abs(r.dpoints_total ?? 0) / maxd * 100)}%` }} /></td></tr>)}</tbody>
        </table>}
        {Q.sens && <div class="small muted labfoot">{Q.sens.note} Points summed over the four events.</div>}
      </div>
    </section>
  </div>;
}
