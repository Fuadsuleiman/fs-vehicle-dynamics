// Simulation workspace: setup editor, track picker and drawing, run, 3D replay of the car on the track with the
// suspension moving, channel plots synced to the replay cursor, run comparison overlays and the delta table.
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { useEffect, useMemo, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import '../trace.css';
import { fmt, store, useStore } from '../store';
import { ReplayView } from '../sim/replay3d';
import { sim, simApi, type Field, type RunData, type SimState } from '../sim/simapi';
import { EnergySummary, evPlots, LineControls, LineInfo, lineFor, PowertrainBox } from './SimPowertrain';
import '../sim/sim.css';
import { BottomViews, LoadsLegend } from './SimLoads';
import { ExtSummary, LinkStiffness, ManoeuvrePlots, ManoeuvreSummary, RIG_DEFAULT, RigParams, RigPlots, RigSummary, RoadEditor, SweepPanel } from './SimVehicle';

export function useSim<T>(sel: (s: SimState) => T): T {
  const [v, setV] = useState(() => sel(sim.get()));
  useEffect(() => { const l = () => { const n = sel(sim.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = sim.sub(l); l(); return un; }, []);
  return v;
}

const css = (v: string) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const FONT = () => `${(10.5 * devicePixelRatio).toFixed(1)}px "Source Sans 3", "Segoe UI", sans-serif`;
const RUN_COLORS = ['--accent', '--link-tierod', '--link-upper', '--roll-centre'];
const CORNER_COLORS: Record<string, string> = { FL: '--link-lower', FR: '--link-upper', RL: '--link-tierod', RR: '--roll-centre' };

/** Replay controller: one shared view and the play loop. */
export const replayApi = {
  view: null as ReplayView | null,
  raf: 0 as number,
  last: 0,
  listeners: new Set<(t: number) => void>(),
  setT(t: number) {
    sim.set({ t });
    this.view?.show(t);
    this.listeners.forEach((l) => l(t));
  },
  play() {
    const s = sim.get();
    if (!s.replay?.t.length) return;
    if (s.playing) { sim.set({ playing: false }); return; }
    const T = s.replay.t;
    if (s.t >= T[T.length - 1] - 1e-6) this.setT(T[0]);
    sim.set({ playing: true });
    this.last = performance.now();
    const step = (now: number) => {
      const st = sim.get();
      if (!st.playing || !st.replay) return;
      const tt = Math.min(st.t + (now - this.last) / 1000 * st.speed, st.replay.t[st.replay.t.length - 1]);
      this.last = now;
      this.setT(tt);
      if (tt >= st.replay.t[st.replay.t.length - 1]) { sim.set({ playing: false }); return; }
      this.raf = requestAnimationFrame(step);
    };
    this.raf = requestAnimationFrame(step);
  },
};
(window as any).__replay = replayApi;

// ------------------------------------------------------------------ setup editor

function SourceTag(p: { src: string }) {
  if (p.src === 'assumed') return <span class="srctag assumed" title="Not given by the setup or the car's files: a typical value (dynamics_defaults.yaml)">assumed</span>;
  if (p.src === 'car file') return <span class="srctag" title="From the car's hardpoint files">car file</span>;
  if (p.src === 'derived') return <span class="srctag" title="Left empty: derived (ride-height preload, or the tyre file's own value)">derived</span>;
  return null;
}

function tableText(v: any): string {
  return Array.isArray(v) ? v.map((r: number[]) => `${r[0]}:${r[1]}`).join(' ') : '';
}
function parseTable(s: string): number[][] | null {
  const rows = s.trim().split(/[\s;,]+/).filter(Boolean).map((x) => x.split(':').map(Number));
  return rows.every((r) => r.length === 2 && r.every(isFinite)) && rows.length >= 2 ? rows : null;
}

function FieldInput(p: { f: Field }) {
  const f = p.f;
  const [v, setV] = useState<string | null>(null);
  const shown = f.kind === 'table' ? tableText(f.value) : f.value === null || f.value === undefined ? '' : String(f.value);
  const commit = (raw: string) => {
    setV(null);
    if (raw === shown) return;
    if (f.kind === 'number') {
      if (raw.trim() === '' && (f.key.endsWith('preload_N') || f.key === 'tyre.pressure_kPa')) { void simApi.change(f.key, null); return; }
      const x = parseFloat(raw);
      if (isFinite(x)) void simApi.change(f.key, x);
      return;
    }
    if (f.kind === 'table') { const t = parseTable(raw); if (t) void simApi.change(f.key, t); else sim.set({ error: `${f.label}: write velocity:force pairs, e.g. 0:0 0.05:150 0.3:350` }); return; }
    void simApi.change(f.key, raw);
  };
  const cls = 'gin' + (f.kind === 'number' ? ' num' : '') + (f.source === 'assumed' ? ' assumed' : '');
  if (f.kind === 'select') {
    return <select class="gin" value={String(f.value)} aria-label={f.label} data-testid={`sim-field-${f.key}`}
      onChange={(e) => void simApi.change(f.key, (e.target as HTMLSelectElement).value)}>
      {(f.options ?? []).map((o) => <option value={o}>{o}</option>)}
    </select>;
  }
  if (f.kind === 'bool') {
    return <input type="checkbox" checked={!!f.value} aria-label={f.label} data-testid={`sim-field-${f.key}`}
      onChange={(e) => void simApi.change(f.key, (e.target as HTMLInputElement).checked)} />;
  }
  return <input class={cls} aria-label={f.label} data-testid={`sim-field-${f.key}`} value={v ?? shown}
    onFocus={() => setV(shown)} onInput={(e) => setV((e.target as HTMLInputElement).value)}
    onBlur={(e) => { if (v !== null) commit((e.target as HTMLInputElement).value); }}
    onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur(); if (e.key === 'Escape') { setV(null); (e.target as HTMLInputElement).blur(); } }} />;
}

/** Damper editor: velocity against force rows for bump and rebound, and a force-velocity preview (rebound drawn at
 *  negative velocity and force). */
function DamperEditor(p: { axle: 'front' | 'rear'; fields: Field[] }) {
  const get = (side: string) => (p.fields.find((f) => f.key === `dampers.${p.axle}.${side}`)?.value ?? []) as number[][];
  const src = p.fields.find((f) => f.key === `dampers.${p.axle}.bump`)?.source ?? 'setup';
  const bump = get('bump'), reb = get('rebound');
  const commit = (side: string, rows: number[][]) => {
    const v = rows.map((r) => r[0]);
    if (rows.length < 2 || v[0] !== 0 || v.some((x, i) => i > 0 && x <= v[i - 1]) || rows.flat().some((x) => !isFinite(x))) {
      sim.set({ error: `${p.axle === 'front' ? 'Front' : 'Rear'} ${side}: velocities must start at 0 and increase` });
      return;
    }
    void simApi.change(`dampers.${p.axle}.${side}`, rows);
  };
  const cell = (side: string, rows: number[][], i: number, j: number) =>
    <input class="gin num dcell" value={String(rows[i][j])} aria-label={`${p.axle} ${side} row ${i + 1} ${j ? 'force' : 'velocity'}`}
      data-testid={`sim-damper-${p.axle}-${side}-${i}-${j}`}
      onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); const r = rows.map((row) => [...row]); r[i][j] = x; commit(side, r); }} />;
  const W = 320, H = 90;
  const vmax = Math.max(...bump.map((r) => r[0]), ...reb.map((r) => r[0]), 0.1);
  const fmax = Math.max(...bump.map((r) => r[1]), ...reb.map((r) => r[1]), 1);
  const px = (v: number, f: number) => `${(W / 2 + v / vmax * (W / 2 - 4)).toFixed(1)},${(H / 2 - f / fmax * (H / 2 - 4)).toFixed(1)}`;
  const curve = [...reb.map((r) => px(-r[0], -r[1])).reverse(), ...bump.map((r) => px(r[0], r[1]))].join(' ');
  return <div class="damper" data-testid={`sim-damper-${p.axle}`}>
    <div class="dhead">{p.axle === 'front' ? 'Front' : 'Rear'} damper<SourceTag src={src} /></div>
    <div class="dbody">
      <table class="dtab"><thead><tr><th>v (m/s)</th><th>bump F (N)</th><th>v (m/s)</th><th>rebound F (N)</th></tr></thead>
        <tbody>{Array.from({ length: Math.max(bump.length, reb.length) }, (_, i) => <tr>
          <td>{i < bump.length ? cell('bump', bump, i, 0) : null}</td><td>{i < bump.length ? cell('bump', bump, i, 1) : null}</td>
          <td>{i < reb.length ? cell('rebound', reb, i, 0) : null}</td><td>{i < reb.length ? cell('rebound', reb, i, 1) : null}</td>
        </tr>)}</tbody></table>
      <svg width={W} height={H} class="dplot" aria-label={`${p.axle} damper force against velocity`}>
        <line x1={0} y1={H / 2} x2={W} y2={H / 2} class="padgrid" /><line x1={W / 2} y1={0} x2={W / 2} y2={H} class="padgrid" />
        <polyline points={curve} class="padline" />
        <text x={W - 4} y={H / 2 - 4} class="dlbl" text-anchor="end">bump</text><text x={4} y={H / 2 + 12} class="dlbl">rebound</text>
      </svg>
    </div>
    <div class="row2 small">
      <button class="linkbtn" onClick={() => { const l = bump[bump.length - 1]; commit('bump', [...bump, [+(l[0] * 1.5).toFixed(3), Math.round(l[1] * 1.3)]]); }}>Add bump row</button>
      <button class="linkbtn" disabled={bump.length <= 2} onClick={() => commit('bump', bump.slice(0, -1))}>Remove</button>
      <button class="linkbtn" onClick={() => { const l = reb[reb.length - 1]; commit('rebound', [...reb, [+(l[0] * 1.5).toFixed(3), Math.round(l[1] * 1.3)]]); }}>Add rebound row</button>
      <button class="linkbtn" disabled={reb.length <= 2} onClick={() => commit('rebound', reb.slice(0, -1))}>Remove</button>
    </div>
  </div>;
}

/** Which car the setup simulates, and the switch between the opened car and the generic example. */
function CarLine(p: { car: { name?: string; front: string; rear: string; mode?: string; bundled?: boolean; opened?: string; message?: string; unsupported?: string };
  geometry?: { edited: boolean; label: string } }) {
  const c = p.car;
  // a Windows path splits on backslashes too
  const parts = (f: string) => f.split(/[\\/]+/).filter(Boolean);
  const files = `${parts(c.front).slice(-2).join('/')}, ${parts(c.rear).pop() ?? ''}`;
  return <>
    <div class="carline small"><span>Car: <b data-testid="sim-car">{c.name || files}</b></span>
      {c.mode === 'car' && !c.bundled && <button class="linkbtn small" data-testid="sim-use-generic" onClick={() => void simApi.useCar('generic')}>Use generic example car</button>}
      {c.mode === 'generic' && !c.unsupported && c.opened && <button class="linkbtn small" data-testid="sim-use-opened" onClick={() => void simApi.useCar('opened')}>Use {c.opened}</button>}
    </div>
    {c.mode === 'generic' && c.message && <div class="carwarn small" data-testid="sim-car-warning">{c.message}</div>}
    {c.mode === 'car' && c.message && <div class="carnote small" data-testid="sim-car-note">{c.message}</div>}
    <div class="muted small" title={`${c.front}\n${c.rear}`}>Files: {files}</div>
    {p.geometry && <div class={(p.geometry.edited ? 'carnote' : 'muted') + ' small'} data-testid="sim-geometry">Runs simulate {p.geometry.label}.</div>}
  </>;
}

function SetupPanel() {
  const setup = useSim((s) => s.setup);
  const [tyrePath, setTyrePath] = useState('');
  const [showAssumed, setShowAssumed] = useState(false);
  if (!setup) return <aside class="panel simside" aria-label="Setup"><div class="phead">Setup</div><div class="empty">Loading the setup…</div></aside>;
  const groups: Record<string, Field[]> = {};
  for (const f of setup.fields) (groups[f.group] ??= []).push(f);
  const ty = setup.tyre ?? {};
  return <aside class="panel simside" aria-label="Setup" data-testid="sim-setup">
    <div class="phead">Setup<span class="muted" style={{ fontWeight: 400 }} data-testid="sim-setup-name">{setup.name}</span></div>
    <div class="simscroll">
      <div class="who">
        <div class="row2"><select class="gin" aria-label="Example setup" data-testid="sim-example" value=""
          onChange={(e) => { const v = (e.target as HTMLSelectElement).value; if (v) void simApi.loadSetup({ example: v }); }}>
          <option value="">Load an example setup…</option>
          {Object.keys(setup.examples).map((k) => <option value={k}>{k}</option>)}
        </select></div>
        <CarLine car={setup.car as any} geometry={(setup as any).geometry} />
        <button class="linkbtn small" data-testid="sim-assumed-toggle" onClick={() => setShowAssumed(!showAssumed)}>
          {setup.assumed.length + ((setup as any).car_assumed?.length ?? 0)} values assumed{showAssumed ? '' : ': show'}</button>
        {((setup as any).car_assumed ?? []).length > 0 && <div class="small muted" data-testid="sim-car-assumed">The car: {(setup as any).car_assumed.join('; ')}.</div>}
        {showAssumed && <div class="assumedlist small" data-testid="sim-assumed-list">{(setup as any).assumed_labels?.join('; ') ?? setup.assumed.join(', ')}</div>}
      </div>
      {Object.entries(groups).map(([g, fs]) => <div class="grid-sim">
        <div class="gh">{g}</div>
        {g === 'Tyre' && <div class="tyrebox">
          <div class="small"><b>{ty.model ?? '-'}</b>{ty.synthetic ? ', synthetic generic tyre (invented coefficients, not a real tyre)' : ''}</div>
          {ty.error ? <div class="err small">{ty.error}</div> :
            <div class="small num" data-testid="sim-tyre-mu">Peak μy {fmt(ty.peak_mu_y, 2)}, μx {fmt(ty.peak_mu_x, 2)} at {fmt(ty.fnomin_N, 0)} N; R0 {fmt((ty.unloaded_radius_m ?? 0) * 1000, 0)} mm</div>}
          {ty.published && <div class="small tyresource" data-testid="sim-tyre-published">Published tyre: {ty.published}</div>}
          {(ty.warnings ?? []).map((w: string) => <div class="small warnnote" data-testid="sim-tyre-warning">{w}</div>)}
          {ty.thermal_fit && <div class="small tyrefit" data-testid="sim-tyre-thermal-fit">This file carries a temperature fit. {ty.thermal_fit.note}
            <button class="btn" data-testid="sim-tyre-thermal-use" onClick={() => void simApi.tyreThermalFit()}>Use it as the thermal model's grip curve</button></div>}
          {(setup.tyres ?? []).length > 0 && <div class="row2"><select class="gin" aria-label="Tyres that come with suspkin" data-testid="sim-tyre-bundled" value=""
            onChange={(e) => { const v = (e.target as HTMLSelectElement).value; if (v) void simApi.bundledTyre(v); }}>
            <option value="">Tyres that come with suspkin…</option>
            {setup.tyres!.map((t) => <option value={t.name}>{t.label}</option>)}</select></div>}
          <div class="row2"><input class="gin" placeholder="/path/to/your_tyre.tir" aria-label="Tyre file" value={tyrePath} data-testid="sim-tyre-path"
            onInput={(e) => setTyrePath((e.target as HTMLInputElement).value)} />
            <button class="btn" disabled={!tyrePath} onClick={() => void simApi.tyre(tyrePath)}>Load</button></div>
          <div class="note small">{setup.grip_note}</div>
        </div>}
        {g === 'Dampers' && <><DamperEditor axle="front" fields={fs} /><DamperEditor axle="rear" fields={fs} /></>}
        {g === 'Powertrain' && <PowertrainBox pt={(setup as any).powertrain} />}
        {fs.filter((f) => f.kind !== 'file' && f.kind !== 'table').map((f) => <>
          <div class="gc l" title={f.key}>{f.label}</div>
          <div class="gc v"><FieldInput f={f} /></div>
          <div class="gc u">{f.unit}<SourceTag src={f.source} /></div>
        </>)}
        {g === 'Compliance' && <LinkStiffness setup={setup} />}
      </div>)}
    </div>
  </aside>;
}

// ------------------------------------------------------------------ track and run

const PARAMS: Record<string, { key: string; label: string; unit: string; def: number }[]> = {
  step_steer: [{ key: 'speed', label: 'Speed', unit: 'm/s', def: 15 }, { key: 'rack_mm', label: 'Rack step', unit: 'mm', def: -4 }, { key: 'duration_s', label: 'Duration', unit: 's', def: 4 }],
  ramp_steer: [{ key: 'speed', label: 'Speed', unit: 'm/s', def: 15 }, { key: 'rack_mm', label: 'Rack at the end', unit: 'mm', def: -10 }, { key: 'ramp_s', label: 'Ramp time', unit: 's', def: 10 }],
  circle: [{ key: 'radius_m', label: 'Radius', unit: 'm', def: 20 }, { key: 'laps', label: 'Laps', unit: '', def: 4 }],
  bump: [{ key: 'height_mm', label: 'Bump height', unit: 'mm', def: 30 }, { key: 'length_m', label: 'Bump length', unit: 'm', def: 0.5 }, { key: 'speed', label: 'Speed', unit: 'm/s', def: 15 }],
  kerb: [{ key: 'height_mm', label: 'Kerb height', unit: 'mm', def: 40 }, { key: 'speed', label: 'Speed', unit: 'm/s', def: 12 }],
  sine: [{ key: 'amplitude_mm', label: 'Amplitude', unit: 'mm', def: 10 }, { key: 'wavelength_m', label: 'Wavelength', unit: 'm', def: 5 }, { key: 'speed', label: 'Speed', unit: 'm/s', def: 15 }],
  points: [{ key: 'width_m', label: 'Width', unit: 'm', def: 3 }, { key: 'laps', label: 'Laps (closed)', unit: '', def: 1 }],
  straight: [{ key: 'speed', label: 'Speed', unit: 'm/s', def: 15 }, { key: 'duration_s', label: 'Duration', unit: 's', def: 6 }],
  csv: [{ key: 'width_m', label: 'Width (no column)', unit: 'm', def: 3 }],
  endurance: [{ key: 'laps', label: 'Laps', unit: '', def: 2 }],
};

function DrawPad() {
  const pts = useSim((s) => s.drawing);
  const W = 268, H = 170, SC = 2.5;          // px per m
  const toM = (x: number, y: number) => [Math.round(((x - W / 2) / SC) * 10) / 10, Math.round(((H / 2 - y) / SC) * 10) / 10];
  const toPx = (p: number[]) => [W / 2 + p[0] * SC, H / 2 - p[1] * SC];
  const push = (xy: number[][]) => { sim.set({ drawing: xy }); const t = sim.get().track; void simApi.track({ ...t, kind: 'points', xy }); };
  return <div class="drawpad">
    <svg width={W} height={H} data-testid="sim-drawpad" onClick={(e) => { const r = (e.currentTarget as SVGElement).getBoundingClientRect(); push([...pts, toM(e.clientX - r.left, e.clientY - r.top)]); }}>
      {Array.from({ length: 11 }, (_, i) => <line x1={i * W / 10} y1={0} x2={i * W / 10} y2={H} class="padgrid" />)}
      {Array.from({ length: 7 }, (_, i) => <line x1={0} y1={i * H / 6} x2={W} y2={i * H / 6} class="padgrid" />)}
      <polyline points={pts.map((p) => toPx(p).join(',')).join(' ')} class="padline" />
      {pts.map((p) => { const [x, y] = toPx(p); return <circle cx={x} cy={y} r={3} class="padpt" />; })}
    </svg>
    <div class="row2 small"><span class="muted">Click to add centreline points (grid 10 m).</span>
      <button class="btn" onClick={() => push([])} disabled={!pts.length}>Clear</button></div>
  </div>;
}

/** The engine's words when the geometry check refuses a run (dynamics.precheck). */
const REFUSED = 'Run refused:';

function RunPanel() {
  const setup = useSim((s) => s.setup);
  const track = useSim((s) => s.track);
  const geo = useSim((s) => s.trackGeo);
  const pct = useSim((s) => s.pct);
  const job = useSim((s) => s.job);
  const runs = useSim((s) => s.runs);
  const selected = useSim((s) => s.selected);
  const cmpIds = useSim((s) => s.compareIds);
  const data = useSim((s) => s.data);
  const err = useSim((s) => s.error);
  const refused = useSim((s) => s.refused);
  const kinds = setup?.tracks ?? [];
  // a manoeuvre brings its own fields from the engine (dynamics.manoeuvres); the others are the table above
  const fieldsOf = (k: string) => PARAMS[k] ?? kinds.find((x) => x.kind === k)?.fields ?? [];
  const params = fieldsOf(track.kind);
  const groups = [...new Set(kinds.map((k) => k.group ?? ''))];
  const setKind = (k: string) => {
    const spec: any = k === 'rig4' ? { ...RIG_DEFAULT } : { kind: k };
    for (const p of fieldsOf(k)) spec[p.key] = p.def;
    if (k === 'points') spec.xy = sim.get().drawing;
    if (k !== 'rig4' && track.road?.length) spec.road = track.road;      // road features stay on the next track
    void simApi.track(spec);
  };
  const toggle = (id: string) => {
    const ids = cmpIds.includes(id) ? cmpIds.filter((x) => x !== id) : [...cmpIds, id];
    void simApi.compare(ids, true);
  };
  return <aside class="panel simside right" aria-label="Track and runs" data-testid="sim-runpanel">
    <div class="phead">Track and run</div>
    <div class="simscroll">
      <div class="grid-sim">
        <div class="gh">Track</div>
        <div class="gc l">Event or rig</div>
        <div class="gc v span2"><select class="gin" value={track.kind} data-testid="sim-track" aria-label="Track"
          onChange={(e) => setKind((e.target as HTMLSelectElement).value)}>
          {groups.map((g) => g === '' ? kinds.filter((k) => !k.group).map((k) => <option value={k.kind}>{k.label}</option>)
            : <optgroup label={g}>{kinds.filter((k) => k.group === g).map((k) => <option value={k.kind}>{k.label}</option>)}</optgroup>)}
        </select></div>
        {track.kind === 'csv' && <><div class="gc l">CSV file</div><div class="gc v span2">
          <input class="gin" placeholder="/path/to/centreline.csv" value={track.path ?? ''} aria-label="Centreline CSV"
            onChange={(e) => void simApi.track({ ...track, path: (e.target as HTMLInputElement).value })} /></div></>}
        {(track.kind === 'csv' || track.kind === 'endurance') && (setup?.courses ?? []).length > 0 && <>
          <div class="gc l">Course</div><div class="gc v span2"><select class="gin" aria-label="A course that comes with suspkin" data-testid="sim-course"
            value={setup!.courses!.find((c) => c.path === track.path)?.name ?? ''}
            onChange={(e) => { const c = setup!.courses!.find((x) => x.name === (e.target as HTMLSelectElement).value);
              if (c) void simApi.track({ ...track, path: c.path, ...(c.width_m ? { width_m: c.width_m } : {}) }); }}>
            <option value="">{track.kind === 'endurance' && !track.path ? 'Example closed course (invented)' : 'Courses that come with suspkin…'}</option>
            {setup!.courses!.map((c) => <option value={c.name}>{c.label}</option>)}</select></div>
          {(() => { const c = setup!.courses!.find((x) => x.path === track.path);
            return c?.real ? <div class="gc span3 small" data-testid="sim-course-about">
              <div class="tr-course-note">{c.note}</div>
              <details class="tr-course-src muted"><summary>Where this course is from</summary>{c.about}</details></div> : null; })()}
        </>}
        {params.map((p) => <>
          <div class="gc l">{p.label}</div>
          <div class="gc v"><input class="gin num" value={String(track[p.key] ?? p.def)} aria-label={p.label}
            onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); if (isFinite(x)) void simApi.track({ ...track, [p.key]: x }); }} /></div>
          <div class="gc u">{p.unit}</div>
        </>)}
        {/* the pad sits above the rows that appear once the track is known (its line, its length): a pad that moved
            down after the third click took the fourth click somewhere else */}
        {track.kind === 'points' && <div class="gc span3 padcell"><DrawPad /></div>}
        {(track.kind === 'points' || track.kind === 'csv' || track.kind === 'endurance') && <div class="gc span3"><button class="btn icon-text" data-testid="sim-trace-open"
          title="An event's course published only as a map: mark a known distance on the picture and click along the track" onClick={() => store.set({ traceDialog: true })}>
          <Icon name="photo" size={14} />Trace a track from a picture…</button></div>}
        {kinds.find((x) => x.kind === track.kind)?.about && <div class="gc span3 small muted" data-testid="sim-man-about">{kinds.find((x) => x.kind === track.kind)!.about}</div>}
        <LineControls track={track} />
        <LineInfo geo={geo} />
        {geo && <div class="gc span3 small muted" data-testid="sim-track-info">{geo.name}: {fmt(geo.length_m, 1)} m{geo.closed ? ', closed' : ''}{geo.info?.rules ? `. ${geo.info.rules}` : ''}</div>}
      </div>
        {track.kind === 'rig4' && <div class="grid-sim"><RigParams track={track} /></div>}
      {track.kind !== 'rig4' && <RoadEditor track={track} />}
      {kinds.find((x) => x.kind === track.kind)?.group ? <div class="grid-sim">
        <div class="gh">Driver</div>
        <div class="gc span3 small muted" data-testid="sim-man-driver">A manoeuvre is driven as its test says: the speed is held and the inputs are the manoeuvre's own, so the share of the limit does not apply.</div>
      </div> : <div class="grid-sim">
        <div class="gh">Driver</div>
        <div class="gc l">Share of the limit</div>
        <div class="gc v"><input type="range" min="0.5" max="1" step="0.01" value={pct} aria-label="Share of the limit" data-testid="sim-pct"
          onInput={(e) => sim.set({ pct: parseFloat((e.target as HTMLInputElement).value) })} /></div>
        <div class="gc u num">{Math.round(pct * 100)} %</div>
        <div class="gc span3 small muted">Speed target: the GG-V envelope of the full model (quasi-static), times this share. Steering: steady-state feed-forward on the previewed curvature plus course and lateral-error feedback; speed: feed-forward and PI.</div>
      </div>}
      <div class="runrow">
        <button class="btn primary" data-testid="sim-run" disabled={!!job || !setup} onClick={() => void simApi.run()}><Icon name="player-play" size={14} />Run</button>
        <button class="btn" data-testid="sim-cancel" disabled={!job} onClick={() => void simApi.cancel()}>Cancel</button>
        {job && <span class="small num" data-testid="sim-progress">{Math.round(job.fraction * 100)} % {job.message}</span>}
      </div>
      {err && <div class="err small" data-testid="sim-error">{err}</div>}
      {err.startsWith(REFUSED) && !job && <div class="runrow" data-testid="sim-refused">
        <button class="btn" data-testid="sim-run-anyway" title="Run with this geometry regardless: only if you know the points are right (the issues are recorded with the run)"
          onClick={() => void simApi.runAnyway()}><Icon name="alert-triangle" size={14} />{refused?.kind === 'sweep' ? 'Run the sweep anyway' : 'Run anyway'}</button>
        <span class="small muted">Fix the points in the Kinematics tab or the hardpoint files; run anyway only if you know the geometry is right.</span>
      </div>}
      <SweepPanel />
      {data && <RunSummary d={data} />}
      <div class="grid-runs">
        <div class="gh">Runs<span class="muted small" style={{ fontWeight: 400 }}>tick two or more to compare</span></div>
        {runs.length === 0 && <div class="empty small">No runs yet.</div>}
        {runs.map((r) => <div class={'runitem' + (r.id === selected ? ' sel' : '')} data-testid={`sim-runitem`}>
          <input type="checkbox" checked={cmpIds.includes(r.id)} aria-label={`Compare ${r.name}`} onChange={() => toggle(r.id)} data-testid="sim-compare-check" />
          <button class="linkbtn rn" onClick={() => void simApi.select(r.id)} title={r.id}>{r.name}</button>
          <span class={'num small st-' + r.status}>{r.time_s !== null && r.time_s !== undefined ? `${fmt(r.time_s, 3)} s` : statusText(r.status)}</span>
          <button class="iconbtn" aria-label="Delete run" title="Delete run" onClick={() => void simApi.remove(r.id)}><Icon name="x" size={12} /></button>
        </div>)}
      </div>
    </div>
  </aside>;
}

/** A run's status in words: a blown-up model ("model_failed") is not the car's result. */
function statusText(s: string) { return s === 'model_failed' ? 'the model failed' : s.replace('_', ' '); }

/** Which geometry the run simulated (stored with the run; a run of an earlier version says nothing). */
function RunGeometry(p: { d: RunData }) {
  const g = p.d.meta?.geometry;
  if (!g?.label) return null;
  return <div class={'gc span3 small' + (g.edited ? ' carnote' : ' muted')} data-testid="sim-run-geometry">Geometry: {g.label}.</div>;
}

function RunSummary(p: { d: RunData }) {
  const d = p.d;
  const t = d.timing ?? {};
  const s = d.summary ?? {};
  const rows: [string, any, string, number][] = [
    ['Time', t.time_s, 's', 3], ['Max speed', s.v_max_kmh, 'km/h', 1], ['Peak lateral acceleration', s.ay_peak_g, 'g', 2],
    ['Min tyre load', s.Fz_min_N, 'N', 0], ['Sim speed', d.perf?.realtime_factor, '× real time', 2],
  ];
  const grads: [string, any, string, number][] = [['Understeer gradient', s.understeer_gradient_deg_per_g, 'deg/g', 2],
    ['Roll gradient', s.roll_gradient_deg_per_g, 'deg/g', 2], ['LLTD front', s.lltd_front, '', 3]];
  const cones = d.events.filter((e) => e.kind === 'track_limit').length;
  if (d.meta?.track_kind === 'rig4') return <div class="grid-sim" data-testid="sim-summary">
    <div class="gh">Result: <span class={'st-' + d.status}>{statusText(d.status)}</span></div>
    <RunGeometry d={d} />
    <RigSummary s={s} />
    <div class="gc l">Sim speed</div><div class="gc v num">{fmt(d.perf?.realtime_factor, 2)}</div><div class="gc u">× real time</div>
  </div>;
  return <div class="grid-sim" data-testid="sim-summary">
    <div class="gh">Result: <span class={'st-' + d.status}>{statusText(d.status)}</span></div>
    <RunGeometry d={d} />
    {rows.filter((r) => r[1] !== null && r[1] !== undefined).map((r) => <><div class="gc l">{r[0]}</div><div class="gc v num">{fmt(r[1], r[3])}</div><div class="gc u">{r[2]}</div></>)}
    {grads.map((r) => <><div class="gc l">{r[0]}</div><div class="gc v num" data-testid={`sim-kpi-${r[0].split(' ')[0].toLowerCase()}`}>{r[1] === null || r[1] === undefined ? 'not available' : fmt(r[1], r[3])}</div><div class="gc u">{r[1] === null || r[1] === undefined ? '' : r[2]}</div></>)}
    {s.gradients_method && <div class="gc span3 small muted" data-testid="sim-gradient-method">Gradients: {s.gradients_method}</div>}
    <ExtSummary s={s} />
    <ManoeuvreSummary m={s.manoeuvre} />
    {d.meta?.track_kind !== 'rig' && !s.manoeuvre && <div class="gc span3 small" data-testid="sim-cones">{cones === 0 ? 'No cones hit' : `${cones} track-limit contact${cones > 1 ? 's' : ''} (cones)`}</div>}
    <EnergySummary d={d} />
    {s.ground_clearance_line && <div class={'gc span3 small' + ((s.ground_clearance_min_mm ?? 1) <= 0 ? ' err' : '')} data-testid="sim-ground-line">{s.ground_clearance_line}.</div>}
    {t.laps_s && <div class="gc span3 small num">Laps: {t.laps_s.map((x: number) => fmt(x, 3)).join(', ')} s{t.kind === 'skidpad' ? ' (timed: 2nd right, 2nd left)' : ''}</div>}
    {d.events.length > 0 && <div class="gc span3 events" data-testid="sim-events">{d.events.slice(0, 8).map((e) =>
      <div class={'ev ' + e.severity}><Icon name={e.severity === 'error' ? 'circle-x' : e.severity === 'info' ? 'info-circle' : 'alert-triangle'} size={13} />
        <span class="num">{fmt(e.t, 2)} s</span> {e.message}</div>)}</div>}
    {d.setup?.assumed?.length > 0 && <div class="gc span3 small warnnote">This run used {d.setup.assumed.length} assumed values (see the setup panel).</div>}
  </div>;
}

// ------------------------------------------------------------------ replay viewport

function ReplayPanel() {
  const host = useRef<HTMLDivElement>(null);
  const replay = useSim((s) => s.replay);
  const geo = useSim((s) => s.trackGeo);
  const t = useSim((s) => s.t);
  const playing = useSim((s) => s.playing);
  const speed = useSim((s) => s.speed);
  const camera = useSim((s) => s.camera);
  const forces = useSim((s) => s.forces);
  const forceScale = useSim((s) => s.forceScale);
  const big = useSim((s) => s.bigView);
  const data = useSim((s) => s.data);
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  useEffect(() => {
    const v = new ReplayView(host.current!);
    replayApi.view = v;
    (window as any).__replayView = v;
    v.setMode(sim.get().camera);
    v.setTrack(sim.get().trackGeo);
    v.setReplay(sim.get().replay);
    v.show(sim.get().t);
    return () => { v.dispose(); replayApi.view = null; };
  }, []);
  useEffect(() => { replayApi.view?.retheme(); }, [theme, sysDark]);
  useEffect(() => { replayApi.view?.setTrack(geo); }, [geo]);
  useEffect(() => { const v = replayApi.view; if (!v) return; v.setReplay(replay); v.show(sim.get().t); }, [replay]);
  useEffect(() => { const v = replayApi.view; if (v) { v.setMode(camera); v.show(sim.get().t); } }, [camera]);
  useEffect(() => { const v = replayApi.view; if (v) { v.setForces(forces, forceScale); v.show(sim.get().t); } }, [forces, forceScale, replay]);
  useEffect(() => { replayApi.view?.setLine(lineFor(replay, geo)); }, [replay, geo]);
  // the replay's keys, while nothing that takes typing has the focus: Space plays, the arrows step a frame (Shift: ten),
  // Home rewinds, F shows the wheel forces, 1 to 4 pick the camera
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.ctrlKey || e.metaKey || e.altKey || e.isComposing) return;
      const el = e.target as HTMLElement | null;
      if (el && (el.isContentEditable || /^(INPUT|SELECT|TEXTAREA|BUTTON|A)$/.test(el.tagName) || el.getAttribute?.('role') === 'tab')) return;
      if (document.querySelector('.dialog, [role="dialog"], .filemenu, [data-testid="start-screen"], [data-testid="boot-screen"]')) return;
      const s = sim.get(), T = s.replay?.t;
      if (!T?.length) return;
      const step = (n: number) => { sim.set({ playing: false }); const dt = T.length > 1 ? T[1] - T[0] : 0.02; replayApi.setT(Math.min(T[T.length - 1], Math.max(T[0], s.t + n * dt))); };
      const cams = ['track', 'follow', 'chase', 'top'] as const;
      if (e.key === ' ') replayApi.play();
      else if (e.key === 'ArrowRight') step(e.shiftKey ? 10 : 1);
      else if (e.key === 'ArrowLeft') step(e.shiftKey ? -10 : -1);
      else if (e.key === 'Home') { sim.set({ playing: false }); replayApi.setT(T[0]); }
      else if (e.key.toLowerCase() === 'f' && s.replay?.forces) sim.set({ forces: !s.forces });
      else if (/^[1-4]$/.test(e.key)) sim.set({ camera: cams[parseInt(e.key, 10) - 1] });
      else return;
      e.preventDefault();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);
  const T = replay?.t ?? [];
  const t0 = T.length ? T[0] : 0, t1 = T.length ? T[T.length - 1] : 0;
  const ch = data?.channels;
  const at = (k: string) => { if (!ch || !ch.time?.length) return null; const i = Math.min(ch.time.length - 1, Math.max(0, Math.round((t - ch.time[0]) / ((ch.time[1] - ch.time[0]) || 0.01)))); return ch[k]?.[i] ?? null; };
  return <section class="panel replay" aria-label="Replay">
    <div class="viewport simvp" ref={host} data-testid="sim-viewport">
      <div class="vp-info">{replay ? <><div>{data?.name}</div>
        <div class="sub num" data-testid="sim-hud">{data?.meta?.track_kind === 'rig4'
          ? `post FL ${fmt(at('post_FL'), 1)} mm, heave ${fmt(at('heave'), 2)} mm, pitch ${fmt(at('pitch'), 3)}°, load FL ${fmt(at('Fz_FL'), 0)} N`
          : `${fmt(at('speed'), 1)} km/h, a_y ${fmt(at('ay'), 2)} g, roll ${fmt(at('roll'), 2)}°, steer ${fmt(at('steer'), 1)}°`}</div></>
        : <div class="sub">{geo ? `${geo.name}. Run a simulation to replay it here.` : 'Pick a track.'}</div>}</div>
      {replay && <div class="legend"><div><span class="sw" style={{ background: 'var(--link-lower)' }} />Lower wishbone</div><div><span class="sw" style={{ background: 'var(--link-upper)' }} />Upper wishbone</div>
        <div><span class="sw" style={{ background: 'var(--link-tierod)' }} />Tie rod</div><div><span class="sw" style={{ background: 'var(--link-rod)' }} />Pushrod, rocker, damper</div></div>}
      <LoadsLegend />
      {replay?.forces && forces && <WheelForces t={t} />}
      {replay?.forces && forces && <GG t={t} />}
      <button class="iconbtn vp-expand" aria-pressed={big} aria-label={big ? 'Show the plots again' : 'Larger view'} title={big ? 'Show the plots again' : 'Larger view: hide the plots'}
        data-testid="sim-expand" onClick={() => sim.set({ bigView: !big })}><Icon name={big ? 'layout-columns' : 'maximize'} size={15} /></button>
    </div>
    <div class="motionbar">
      <button class="play" aria-label={playing ? 'Pause' : 'Play'} title={(playing ? 'Pause' : 'Play') + ' (Space). Arrow keys step a frame, Home rewinds, 1 to 4 pick the camera'} data-testid="sim-play" disabled={!T.length} onClick={() => replayApi.play()}>
        <Icon name={playing ? 'player-pause' : 'player-play'} size={15} style={{ stroke: 'var(--run)' }} /></button>
      <label>Time</label>
      <input type="range" min={t0} max={t1} step="0.01" value={t} disabled={!T.length} aria-label="Replay time" data-testid="sim-scrub"
        onInput={(e) => { sim.set({ playing: false }); replayApi.setT(parseFloat((e.target as HTMLInputElement).value)); }} />
      <span class="val num" data-testid="sim-time">{fmt(t, 2)} s</span>
      <label>Speed<select value={String(speed)} aria-label="Playback speed" onChange={(e) => sim.set({ speed: parseFloat((e.target as HTMLSelectElement).value) })}>
        {[0.1, 0.25, 0.5, 1, 2, 4].map((x) => <option value={String(x)}>{x}×</option>)}</select></label>
      <label>Camera<select value={camera} aria-label="Camera" data-testid="sim-camera" onChange={(e) => sim.set({ camera: (e.target as HTMLSelectElement).value as any })}>
        <option value="track">Whole track</option><option value="follow">Follow (north up)</option><option value="chase">Chase</option><option value="top">From above</option></select></label>
      <button class="btn" aria-pressed={forces} data-testid="sim-forces" disabled={!replay?.forces}
        title={replay && !replay.forces ? 'This run kept no tyre forces: run it again' : 'Arrows on each wheel: its load, the force its tyre makes, and the grip it has (F)'}
        onClick={() => sim.set({ forces: !forces })}><Icon name="target-arrow" size={14} />Wheel forces</button>
    </div>
  </section>;
}

/** The car's acceleration over the run with the frame shown as a dot: what the four tyre forces add up to.
 *  Up is accelerating, down braking; a left turn is on the left. */
function GG(p: { t: number }) {
  const data = useSim((s) => s.data);
  const ch = data?.channels;
  const ok = !!ch?.ax?.length && !!ch?.ay?.length && !!ch?.time?.length && data?.meta?.track_kind !== 'rig4';
  const S = 118, c = S / 2;
  const { lim, pts } = useMemo(() => {
    if (!ok) return { lim: 1, pts: '' };
    let m = 0.5;
    for (let i = 0; i < ch!.ax.length; i++) m = Math.max(m, Math.abs(ch!.ax[i] ?? 0), Math.abs(ch!.ay[i] ?? 0));
    const lim = Math.ceil(m * 2) / 2;
    const k = (c - 9) / lim, step = Math.max(1, Math.floor(ch!.ax.length / 500));
    const out: string[] = [];
    for (let i = 0; i < ch!.ax.length; i += step) out.push(`${(c - (ch!.ay[i] ?? 0) * k).toFixed(1)},${(c - (ch!.ax[i] ?? 0) * k).toFixed(1)}`);
    return { lim, pts: out.join(' ') };
  }, [ch?.ax, ch?.ay, ok]);
  if (!ok) return null;
  const i = Math.min(ch!.time.length - 1, Math.max(0, Math.round((p.t - ch!.time[0]) / ((ch!.time[1] - ch!.time[0]) || 0.01))));
  const ax = ch!.ax[i] ?? 0, ay = ch!.ay[i] ?? 0, k = (c - 9) / lim;
  const rings = lim <= 2.5 ? Array.from({ length: Math.round(lim / 0.5) }, (_, n) => 0.5 * (n + 1)) : [lim / 2, lim];
  return <div class="ggcard" data-testid="sim-gg" role="img" aria-label={`Acceleration ${fmt(Math.hypot(ax, ay), 2)} g. Up is accelerating, down is braking, a left turn is on the left.`}>
    <div class="wf-head"><span>Acceleration</span><span class="num" data-testid="sim-gg-value">{fmt(Math.hypot(ax, ay), 2)} g</span></div>
    <svg width={S} height={S} viewBox={`0 0 ${S} ${S}`} aria-hidden="true">
      {rings.map((g) => <circle cx={c} cy={c} r={g * k} class={'ring' + (g === lim ? ' outer' : '')} />)}
      <path d={`M${c} 6V${S - 6}M6 ${c}H${S - 6}`} class="axis" />
      <polyline points={pts} class="trace" />
      <line x1={c} y1={c} x2={c - ay * k} y2={c - ax * k} class="vec" />
      <circle cx={c - ay * k} cy={c - ax * k} r="4" class="dot" data-testid="sim-gg-dot" />
      <text x={c + 3} y="13" class="lbl">{fmt(lim, 1)} g</text>
    </svg>
  </div>;
}

/** The numbers behind the arrows at the frame shown, and what the arrows mean. */
function WheelForces(p: { t: number }) {
  void p.t;                                              // redrawn with the replay time
  const [, tick] = useState(0);
  useEffect(() => {                                      // and when the zoom or the camera changes the arrows' scale
    const v = replayApi.view;
    if (!v) return;
    v.onScale = () => tick((x) => x + 1);
    return () => { v.onScale = null; };
  }, []);
  const camera = useSim((s) => s.camera);
  const scale = useSim((s) => s.forceScale);
  const SIZES = [0.5, 0.75, 1, 1.5, 2, 3];
  const si = SIZES.reduce((best, x, k) => (Math.abs(x - scale) < Math.abs(SIZES[best] - scale) ? k : best), 0);
  const w = replayApi.view?.wheelForces ?? [];
  const grip = w.some((x) => x.used !== null);           // none on the 4-post rig: the tyres only carry load there
  const tone = (u: number) => (u >= 0.98 ? 'var(--error)' : u >= 0.75 ? 'var(--warning)' : 'var(--ok)');
  const text = (u: number) => (u >= 0.98 ? 'var(--error-text)' : u >= 0.75 ? 'var(--warning-text)' : 'var(--text)');
  return <div class="wforces" data-testid="sim-wheel-forces">
    <div class="wf-head"><span>Wheel forces</span>
      <span class="wf-scale">
        <button class="iconbtn tiny" aria-label="Shorter arrows" title="Shorter arrows" data-testid="sim-force-smaller" disabled={si <= 0} onClick={() => sim.set({ forceScale: SIZES[si - 1] })}><Icon name="minus" size={12} /></button>
        <span class="num muted" data-testid="sim-force-scale-note">1 kN = {fmt(replayApi.view?.metresPerKN() ?? null, 2)} m</span>
        <button class="iconbtn tiny" aria-label="Longer arrows" title="Longer arrows" data-testid="sim-force-bigger" disabled={si >= SIZES.length - 1} onClick={() => sim.set({ forceScale: SIZES[si + 1] })}><Icon name="plus" size={12} /></button>
      </span></div>
    <table><thead><tr><th /><th>Load</th>{grip && <><th>Tyre force</th><th class="wf-grip">Grip used</th></>}</tr></thead>
      <tbody>{['FL', 'FR', 'RL', 'RR'].map((n, k) => { const u = w[k]?.used ?? null; return <tr data-wheel={n}><th>{n}</th>
        <td class="num">{fmt(w[k]?.Fz ?? null, 0)} N</td>
        {grip && <><td class="num">{fmt(w[k]?.Fh ?? null, 0)} N</td>
          <td class="wf-grip">{u !== null && <><span class="meter" aria-hidden="true"><i style={{ width: `${Math.min(100, 100 * u)}%`, background: tone(u) }} /></span>
            <span class="num pct" style={{ color: text(u) }}>{fmt(100 * u, 0)} %</span></>}</td></>}</tr>; })}</tbody></table>
    <div class="key"><span class="sw" style={{ background: 'var(--text-2)' }} />Load{grip && <><span class="sw" style={{ background: 'var(--ok)' }} />Tyre force, green to red as its grip is used</>}</div>
    {grip && camera !== 'track' && <div class="key"><span class="sw ring" />Grip at this load. An arrow that reaches it is at the limit.</div>}
  </div>;
}

// ------------------------------------------------------------------ plots

type PlotDef = { title: string; unit: string; ch: string[]; colors: string[]; d: number; optional?: boolean };
const PLOTS: PlotDef[] = [
  { title: 'Speed', unit: 'km/h', ch: ['speed', 'v_target'], colors: ['--accent', '--text-muted'], d: 1 },
  { title: 'Lateral and longitudinal acceleration', unit: 'g', ch: ['ay', 'ax'], colors: ['--accent', '--link-tierod'], d: 2 },
  { title: 'Roll, pitch', unit: 'deg', ch: ['roll', 'pitch'], colors: ['--accent', '--link-upper'], d: 2 },
  { title: 'Steer (road wheel), body slip', unit: 'deg', ch: ['steer', 'beta'], colors: ['--link-tierod', '--roll-centre'], d: 2 },
  { title: 'Tyre load', unit: 'N', ch: ['Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 0 },
  { title: 'Damper travel (compression +)', unit: 'mm', ch: ['damper_travel_FL', 'damper_travel_FR', 'damper_travel_RL', 'damper_travel_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 1 },
  { title: 'Slip angle', unit: 'deg', ch: ['slip_angle_FL', 'slip_angle_FR', 'slip_angle_RL', 'slip_angle_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 2 },
  { title: 'Camber to ground', unit: 'deg', ch: ['camber_ground_FL', 'camber_ground_FR', 'camber_ground_RL', 'camber_ground_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 2 },
  // vehicle-model extensions (dynamics/ext.py)
  { title: 'Steering-wheel torque (left +)', unit: 'N m', ch: ['steering_torque'], colors: ['--link-tierod'], d: 2 },
  { title: 'Compliance steer (toe-in +)', unit: 'deg', ch: ['compliance_steer_FL', 'compliance_steer_FR', 'compliance_steer_RL', 'compliance_steer_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 3 },
  { title: 'Ride height change at the axles, above the road', unit: 'mm', ch: ['ride_height_front', 'ride_height_rear'], colors: ['--accent', '--link-upper'], d: 1 },
  // the ground clearance (suspkin/ground/simrun.py): only a car with clearance points has these channels
  { title: 'Ride height at the floor points and the lowest clearance point, above the road', unit: 'mm', ch: ['ride_height_abs_front', 'ride_height_abs_rear', 'ground_clearance_min'], colors: ['--accent', '--link-upper', '--roll-centre'], d: 1, optional: true },
];

function PlotStack() {
  const data = useSim((s) => s.data);
  const cmp = useSim((s) => s.compareData);
  const cmpIds = useSim((s) => s.compareIds);
  const plotX = useSim((s) => s.plotX);
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  const hosts = useRef<(HTMLDivElement | null)[]>([]);
  const vals = useRef<(HTMLDivElement | null)[]>([]);
  const plots = useRef<(uPlot | null)[]>([]);
  const cmpX = useSim((s) => s.compare?.x);
  const comparing = cmpIds.length >= 2 && cmpIds.every((i) => cmp[i]);
  const xKey = comparing ? (cmpX === 'time' ? 'time' : 'distance') : plotX;
  const sources: RunData[] = comparing ? cmpIds.map((i) => cmp[i]) : data ? [data] : [];
  const defs: PlotDef[] = [...PLOTS.filter((p) => !p.optional || sources.some((d) => p.ch.some((c) => d.channels[c]))), ...evPlots(sources[0])];
  const cursorX = () => {
    const d = data ?? sources[0];
    if (!d) return null;
    const t = sim.get().t;
    if (xKey === 'time') return t;
    const tt = d.channels.time, xx = d.channels[xKey];
    if (!tt?.length) return null;
    let lo = 0, hi = tt.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (tt[m] <= t) lo = m; else hi = m; }
    return xx[lo];
  };
  const drawCursor = () => {
    const x = cursorX();
    plots.current.forEach((u, i) => {
      if (!u) return;
      (u as any)._cur = x;
      u.redraw(false, false);
      const el = vals.current[i];
      const d = sources[0];
      if (el && d && x !== null) {
        const xs = d.channels[xKey];
        let k = 0;
        if (xs?.length) { let lo = 0, hi = xs.length - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (xs[m] <= x) lo = m; else hi = m; } k = lo; }
        el.textContent = defs[i].ch.filter((c) => d.channels[c]).map((c) => fmt(d.channels[c][k], defs[i].d)).join(', ') + ` ${defs[i].unit}`;
      }
    });
  };
  useEffect(() => {
    plots.current.forEach((u) => u?.destroy());
    plots.current = [];
    if (!sources.length) return;
    const grid = css('--border-subtle'), axisC = css('--text-2'), acc = css('--accent');
    defs.forEach((p, i) => {
      const host = hosts.current[i];
      if (!host) return;
      // one x axis: the first source's; other runs resampled onto it (overlays)
      const base = sources[0].channels[xKey] ?? [];
      const series: any[] = [{}];
      const cols: (number | null)[][] = [base];
      sources.forEach((src, si) => {
        p.ch.forEach((c, ci) => {
          if (comparing && p.ch.length > 2 && ci > 1) return;       // keep overlays readable: FL and FR only when comparing
          const ys = src.channels[c];
          if (!ys) return;
          let y: (number | null)[];
          if (si === 0) y = ys;
          else {
            const xs = src.channels[xKey];
            y = base.map((x) => { if (!xs?.length || x < xs[0] || x > xs[xs.length - 1]) return null; let lo = 0, hi = xs.length - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (xs[m] <= x) lo = m; else hi = m; } const u = xs[hi] > xs[lo] ? (x - xs[lo]) / (xs[hi] - xs[lo]) : 0; return ys[lo] + (ys[hi] - ys[lo]) * u; });
          }
          cols.push(y);
          const color = comparing ? css(RUN_COLORS[si % RUN_COLORS.length]) : css(p.colors[ci]);
          series.push({ stroke: color, width: si === 0 ? 1.6 : 1.4, dash: comparing && ci > 0 ? [4, 3] : (c === 'v_target' ? [3, 3] : undefined), points: { show: false }, label: comparing ? `${src.name}: ${c}` : c });
        });
      });
      const w = Math.max(160, host.clientWidth), h = Math.max(70, host.clientHeight);
      const u = new uPlot({
        width: w, height: h, legend: { show: false }, cursor: { show: false }, scales: { x: { time: false } },
        axes: [
          { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, size: i === defs.length - 1 ? 30 : 18, font: FONT(), labelFont: FONT(), values: i === defs.length - 1 ? undefined : () => [] },
          { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, size: 44, font: FONT(), labelFont: FONT() },
        ],
        series,
        hooks: { draw: [(uu) => {
          const x = (uu as any)._cur as number | null;
          if (x === null || x === undefined || !isFinite(x)) return;
          const ctx = uu.ctx, dpr = devicePixelRatio, X = uu.valToPos(x, 'x', true);
          ctx.save(); ctx.strokeStyle = acc; ctx.lineWidth = dpr; ctx.setLineDash([3 * dpr, 2 * dpr]);
          ctx.beginPath(); ctx.moveTo(X, uu.bbox.top); ctx.lineTo(X, uu.bbox.top + uu.bbox.height); ctx.stroke(); ctx.restore();
        }] },
      }, cols as any, host);
      // click on a plot moves the replay cursor
      u.over.addEventListener('click', (e: MouseEvent) => {
        const xv = u.posToVal(e.offsetX, 'x');
        const d = data ?? sources[0];
        if (xKey === 'time') replayApi.setT(xv);
        else { const xs = d.channels[xKey]; let k = 0; while (k < xs.length - 1 && xs[k] < xv) k++; replayApi.setT(d.channels.time[k]); }
      });
      plots.current[i] = u;
    });
    drawCursor();
    const ro = new ResizeObserver(() => plots.current.forEach((u, i) => { const hst = hosts.current[i]; if (u && hst) u.setSize({ width: Math.max(160, hst.clientWidth), height: Math.max(70, hst.clientHeight) }); }));
    hosts.current.forEach((hh) => hh && ro.observe(hh));
    return () => ro.disconnect();
  }, [data, cmp, cmpIds.join(','), xKey, theme, sysDark]);
  useEffect(() => { replayApi.listeners.add(drawCursor); return () => { replayApi.listeners.delete(drawCursor); }; });
  return <section class="panel simplots" aria-label="Channels" data-testid="sim-plots">
    <div class="phead">Channels{comparing ? `: ${cmpIds.length} runs against ${xKey}` : ''}
      {!comparing && <span class="muted small" style={{ fontWeight: 400 }}>x <select value={plotX} aria-label="Plot x axis" onChange={(e) => sim.set({ plotX: (e.target as HTMLSelectElement).value as any })}>
        <option value="time">time (s)</option><option value="distance">distance (m)</option></select></span>}</div>
    {!sources.length && <div class="empty">No run selected.</div>}
    {comparing && <div class="cmpkey small">{cmpIds.map((id, i) => <span><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />{cmp[id]?.name}</span>)}</div>}
    <div class="plotstack">
      {defs.map((p, i) => <div class="splot">
        <div class="pt">{p.title}{!comparing && p.ch.length === 4 ? ': FL FR RL RR' : comparing && p.ch.length === 4 ? ': FL solid, FR dashed' : ''}</div>
        <div class="pv num" ref={(el) => { vals.current[i] = el; }} />
        <div class="host" ref={(el) => { hosts.current[i] = el; }} />
      </div>)}
    </div>
  </section>;
}

function DeltaTable() {
  const c = useSim((s) => s.compare);
  if (!c) return null;
  const dec = (u: string) => ({ s: 3, 'km/h': 1, g: 2, deg: 2, 'deg/g': 2, N: 0 } as Record<string, number>)[u] ?? 3;
  const v = (x: any, d = 3) => (typeof x === 'number' ? fmt(x, d) : Array.isArray(x) ? x.map((y) => (typeof y === 'number' ? fmt(y, 3) : String(y))).join(', ') : x === null || x === undefined ? '-' : String(x));
  return <section class="panel deltas" aria-label="Run comparison" data-testid="sim-deltas">
    <div class="phead">Comparison<span class="muted small" style={{ fontWeight: 400 }}>Reference <select aria-label="Reference run" data-testid="sim-reference"
      value={c.ids[0]} onChange={(e) => { const id = (e.target as HTMLSelectElement).value; void simApi.compare([id, ...c.ids.filter((x) => x !== id)]); }}>
      {c.ids.map((id, i) => <option value={id}>Run {i + 1}</option>)}</select></span></div>
    <div class="simscroll">
      <div class="cmpkey small">{c.names.map((n, i) => <span><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />Run {i + 1}: {n}</span>)}</div>
      <table class="dtable">
        <thead><tr><th /> {c.names.map((n, i) => <th title={n}><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />Run {i + 1}</th>)}</tr></thead>
        <tbody>
          <tr class="sec"><td colSpan={c.names.length + 1}>Setup differences</td></tr>
          {c.setup_deltas.length === 0 && <tr><td colSpan={c.names.length + 1} class="muted">The setups are identical.</td></tr>}
          {c.setup_deltas.map((d: any) => <tr data-testid="sim-setup-delta"><td title={d.label}>{d.label}</td>{(d.texts ?? d.values).map((x: any) => <td class="num">{typeof x === 'string' ? x : v(x)}</td>)}</tr>)}
          <tr class="sec"><td colSpan={c.names.length + 1}>Results</td></tr>
          {c.kpis.filter((k) => k.values.some((x) => x !== null && x !== undefined)).map((k) => <tr data-testid="sim-kpi">
            <td>{k.label}{k.unit && k.unit !== '-' ? ` (${k.unit})` : ''}</td>
            {k.values.map((x, i) => <td class="num">{v(x, dec(k.unit))}{k.deltas && i > 0 && k.deltas[i] !== null ? <span class={'dlt ' + ((k.deltas[i] ?? 0) > 0 ? 'up' : 'dn')}> {(k.deltas[i] ?? 0) > 0 ? '+' : ''}{fmt(k.deltas[i], dec(k.unit))}</span> : null}</td>)}
          </tr>)}
          <tr><td>Status</td>{c.status.map((s) => <td class={'st-' + s}>{statusText(s)}</td>)}</tr>
        </tbody>
      </table>
    </div>
  </section>;
}

/** The rig's frequency responses for a 4-post run, else the channel plots. */
function RigOrPlots() {
  const data = useSim((s) => s.data);
  const cmpIds = useSim((s) => s.compareIds);
  // a steering frequency response shows its curves first; "Show the channels" goes to the time histories
  const [channels, setChannels] = useState<string | null>(null);
  if (data?.meta?.track_kind === 'rig4' && cmpIds.length < 2) return <RigPlots d={data} />;
  if (data?.summary?.manoeuvre?.frf && cmpIds.length < 2 && channels !== data.id) return <ManoeuvrePlots d={data} onChannels={() => setChannels(data.id)} />;
  return <PlotStack />;
}

export function Simulation() {
  // an edit (a new generation) changes the geometry a run simulates: the setup panel says which one
  const carKey = useStore((s) => (s.model ? `${s.model.path}|${s.model.name}|${(s.model as any).generation ?? 0}` : ''));
  // the setup follows the car opened in the kinematics workspace (the engine decides which setup that is)
  useEffect(() => { void simApi.loadSetup(); }, [carKey]);
  useEffect(() => {
    void simApi.runs();
    if (!sim.get().trackGeo) void simApi.track(sim.get().track);
  }, []);
  const cmp = useSim((s) => s.compare);
  const big = useSim((s) => s.bigView);
  return <div class="work sim" data-testid="sim-workspace">
    <SetupPanel />
    <div class={'center' + (big ? ' big' : '')}>
      <ReplayPanel />
      <div class="simbottom">
        <BottomViews plots={<RigOrPlots />} />
        {cmp && <DeltaTable />}
      </div>
    </div>
    <RunPanel />
  </div>;
}
