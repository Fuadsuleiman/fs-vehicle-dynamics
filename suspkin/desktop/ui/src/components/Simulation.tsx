// Simulation workspace: setup editor, track picker and drawing, run, 3D replay of the car on the track with the
// suspension moving, channel plots synced to the replay cursor, run comparison overlays and the delta table.
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { useEffect, useRef, useState } from 'preact/hooks';
import { Icon } from '../icons';
import { fmt, useStore } from '../store';
import { ReplayView } from '../sim/replay3d';
import { sim, simApi, type Field, type RunData, type SimState } from '../sim/simapi';
import '../sim/sim.css';

export function useSim<T>(sel: (s: SimState) => T): T {
  const [v, setV] = useState(() => sel(sim.get()));
  useEffect(() => sim.sub(() => { const n = sel(sim.get()); setV((o) => (Object.is(o, n) ? o : n)); }), []);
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
  if (p.src === 'default') return <span class="srctag" title="Not set: the default mode">default</span>;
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
      if (raw.trim() === '' && f.key.endsWith('preload_N')) { void simApi.change(f.key, null); return; }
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

function SetupPanel() {
  const setup = useSim((s) => s.setup);
  const [tyrePath, setTyrePath] = useState('');
  const [showAssumed, setShowAssumed] = useState(false);
  if (!setup) return <aside class="panel simside" aria-label="Setup"><div class="phead">Setup</div><div class="empty">Loading the setup…</div></aside>;
  const groups: Record<string, Field[]> = {};
  for (const f of setup.fields) (groups[f.group] ??= []).push(f);
  const ty = setup.tyre ?? {};
  return <aside class="panel simside" aria-label="Setup" data-testid="sim-setup">
    <div class="phead">Setup<span class="muted" style={{ fontWeight: 400 }}>{setup.name}</span></div>
    <div class="simscroll">
      <div class="who">
        <div class="row2"><select class="gin" aria-label="Example setup" data-testid="sim-example" value=""
          onChange={(e) => { const v = (e.target as HTMLSelectElement).value; if (v) void simApi.loadSetup({ example: v }); }}>
          <option value="">Load an example setup…</option>
          {Object.keys(setup.examples).map((k) => <option value={k}>{k}</option>)}
        </select></div>
        <div class="muted small">Car: {setup.car.front.split('/').slice(-2).join('/')}, {setup.car.rear.split('/').pop()}</div>
        <button class="linkbtn small" data-testid="sim-assumed-toggle" onClick={() => setShowAssumed(!showAssumed)}>
          {setup.assumed.length} values assumed{showAssumed ? '' : ': show'}</button>
        {showAssumed && <div class="assumedlist small" data-testid="sim-assumed-list">{setup.assumed.join(', ')}</div>}
      </div>
      {Object.entries(groups).map(([g, fs]) => <div class="grid-sim">
        <div class="gh">{g}</div>
        {g === 'Tyre' && <div class="tyrebox">
          <div class="small"><b>{ty.model ?? '-'}</b>{ty.synthetic ? ', synthetic generic tyre (invented coefficients, not a real tyre)' : ''}</div>
          {ty.error ? <div class="err small">{ty.error}</div> :
            <div class="small num" data-testid="sim-tyre-mu">Peak μy {fmt(ty.peak_mu_y, 2)}, μx {fmt(ty.peak_mu_x, 2)} at {fmt(ty.fnomin_N, 0)} N; R0 {fmt((ty.unloaded_radius_m ?? 0) * 1000, 0)} mm</div>}
          <div class="row2"><input class="gin" placeholder="/path/to/your_tyre.tir" aria-label="Tyre file" value={tyrePath} data-testid="sim-tyre-path"
            onInput={(e) => setTyrePath((e.target as HTMLInputElement).value)} />
            <button class="btn" disabled={!tyrePath} onClick={() => void simApi.tyre(tyrePath)}>Load</button></div>
          <div class="note small">{setup.grip_note}</div>
        </div>}
        {fs.filter((f) => f.kind !== 'file').map((f) => <>
          <div class="gc l" title={f.key}>{f.label}</div>
          <div class="gc v"><FieldInput f={f} /></div>
          <div class="gc u">{f.unit}<SourceTag src={f.source} /></div>
        </>)}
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
  csv: [{ key: 'width_m', label: 'Width (no column)', unit: 'm', def: 3 }],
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
  const kinds = setup?.tracks ?? [];
  const params = PARAMS[track.kind] ?? [];
  const setKind = (k: string) => {
    const spec: any = { kind: k };
    for (const p of PARAMS[k] ?? []) spec[p.key] = p.def;
    if (k === 'points') spec.xy = sim.get().drawing;
    void simApi.track(spec);
  };
  const toggle = (id: string) => {
    const ids = cmpIds.includes(id) ? cmpIds.filter((x) => x !== id) : [...cmpIds, id];
    void simApi.compare(ids);
  };
  return <aside class="panel simside right" aria-label="Track and runs" data-testid="sim-runpanel">
    <div class="phead">Track and run</div>
    <div class="simscroll">
      <div class="grid-sim">
        <div class="gh">Track</div>
        <div class="gc l">Event or rig</div>
        <div class="gc v span2"><select class="gin" value={track.kind} data-testid="sim-track" aria-label="Track"
          onChange={(e) => setKind((e.target as HTMLSelectElement).value)}>
          {kinds.map((k) => <option value={k.kind}>{k.label}</option>)}
        </select></div>
        {track.kind === 'csv' && <><div class="gc l">CSV file</div><div class="gc v span2">
          <input class="gin" placeholder="/path/to/centreline.csv" value={track.path ?? ''} aria-label="Centreline CSV"
            onChange={(e) => void simApi.track({ ...track, path: (e.target as HTMLInputElement).value })} /></div></>}
        {params.map((p) => <>
          <div class="gc l">{p.label}</div>
          <div class="gc v"><input class="gin num" value={String(track[p.key] ?? p.def)} aria-label={p.label}
            onChange={(e) => { const x = parseFloat((e.target as HTMLInputElement).value); if (isFinite(x)) void simApi.track({ ...track, [p.key]: x }); }} /></div>
          <div class="gc u">{p.unit}</div>
        </>)}
        {geo && <div class="gc span3 small muted" data-testid="sim-track-info">{geo.name}: {fmt(geo.length_m, 1)} m{geo.closed ? ', closed' : ''}{geo.info?.rules ? `. ${geo.info.rules}` : ''}</div>}
      </div>
      {track.kind === 'points' && <DrawPad />}
      <div class="grid-sim">
        <div class="gh">Driver</div>
        <div class="gc l">Share of the limit</div>
        <div class="gc v"><input type="range" min="0.5" max="1" step="0.01" value={pct} aria-label="Share of the limit" data-testid="sim-pct"
          onInput={(e) => sim.set({ pct: parseFloat((e.target as HTMLInputElement).value) })} /></div>
        <div class="gc u num">{Math.round(pct * 100)} %</div>
        <div class="gc span3 small muted">Speed target: the GG-V envelope of the full model (quasi-static), times this share. Path following: pure pursuit; speed: feed-forward and PI.</div>
      </div>
      <div class="runrow">
        <button class="btn primary" data-testid="sim-run" disabled={!!job || !setup} onClick={() => void simApi.run()}><Icon name="player-play" size={14} />Run</button>
        <button class="btn" data-testid="sim-cancel" disabled={!job} onClick={() => void simApi.cancel()}>Cancel</button>
        {job && <span class="small num" data-testid="sim-progress">{Math.round(job.fraction * 100)} % {job.message}</span>}
      </div>
      {err && <div class="err small" data-testid="sim-error">{err}</div>}
      {data && <RunSummary d={data} />}
      <div class="grid-runs">
        <div class="gh">Runs<span class="muted small" style={{ fontWeight: 400 }}>tick two or more to compare</span></div>
        {runs.length === 0 && <div class="empty small">No runs yet.</div>}
        {runs.map((r) => <div class={'runitem' + (r.id === selected ? ' sel' : '')} data-testid={`sim-runitem`}>
          <input type="checkbox" checked={cmpIds.includes(r.id)} aria-label={`Compare ${r.name}`} onChange={() => toggle(r.id)} data-testid="sim-compare-check" />
          <button class="linkbtn rn" onClick={() => void simApi.select(r.id)} title={r.id}>{r.name}</button>
          <span class={'num small st-' + r.status}>{r.time_s !== null && r.time_s !== undefined ? `${fmt(r.time_s, 3)} s` : r.status}</span>
          <button class="iconbtn" aria-label="Delete run" title="Delete run" onClick={() => void simApi.remove(r.id)}><Icon name="x" size={12} /></button>
        </div>)}
      </div>
    </div>
  </aside>;
}

function RunSummary(p: { d: RunData }) {
  const d = p.d;
  const t = d.timing ?? {};
  const s = d.summary ?? {};
  const rows: [string, any, string, number][] = [
    ['Time', t.time_s, 's', 3], ['Max speed', s.v_max_kmh, 'km/h', 1], ['Peak lateral acceleration', s.ay_peak_g, 'g', 2],
    ['Roll gradient', s.roll_gradient_deg_per_g, 'deg/g', 2], ['Understeer gradient', s.understeer_gradient_deg_per_g, 'deg/g', 2],
    ['LLTD front', s.lltd_front, '', 3], ['Min tyre load', s.Fz_min_N, 'N', 0], ['Sim speed', d.perf?.realtime_factor, '× real time', 2],
  ];
  return <div class="grid-sim" data-testid="sim-summary">
    <div class="gh">Result: <span class={'st-' + d.status}>{d.status.replace('_', ' ')}</span></div>
    {rows.filter((r) => r[1] !== null && r[1] !== undefined).map((r) => <><div class="gc l">{r[0]}</div><div class="gc v num">{fmt(r[1], r[3])}</div><div class="gc u">{r[2]}</div></>)}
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
  const chase = useSim((s) => s.chase);
  const data = useSim((s) => s.data);
  const theme = useStore((s) => s.theme);
  const sysDark = useStore((s) => s.systemDark);
  useEffect(() => {
    const v = new ReplayView(host.current!);
    replayApi.view = v;
    (window as any).__replayView = v;
    v.setTrack(sim.get().trackGeo);
    v.setReplay(sim.get().replay);
    v.show(sim.get().t);
    return () => { v.dispose(); replayApi.view = null; };
  }, []);
  useEffect(() => { replayApi.view?.retheme(); }, [theme, sysDark]);
  useEffect(() => { replayApi.view?.setTrack(geo); }, [geo]);
  useEffect(() => { const v = replayApi.view; if (!v) return; v.setReplay(replay); v.show(sim.get().t); }, [replay]);
  useEffect(() => { const v = replayApi.view; if (v) { v.chase = chase; if (!chase && v.dist < 15) v.dist = 30; v.show(sim.get().t); } }, [chase]);
  const T = replay?.t ?? [];
  const t0 = T.length ? T[0] : 0, t1 = T.length ? T[T.length - 1] : 0;
  const ch = data?.channels;
  const at = (k: string) => { if (!ch || !ch.time?.length) return null; const i = Math.min(ch.time.length - 1, Math.max(0, Math.round((t - ch.time[0]) / ((ch.time[1] - ch.time[0]) || 0.01)))); return ch[k]?.[i] ?? null; };
  return <section class="panel replay" aria-label="Replay">
    <div class="viewport simvp" ref={host} data-testid="sim-viewport">
      <div class="vp-info">{replay ? <><div>{data?.name}</div>
        <div class="sub num" data-testid="sim-hud">{fmt(at('speed'), 1)} km/h, a_y {fmt(at('ay'), 2)} g, roll {fmt(at('roll'), 2)}°, steer {fmt(at('steer'), 1)}°</div></>
        : <div class="sub">{geo ? `${geo.name}. Run a simulation to replay it here.` : 'Pick a track.'}</div>}</div>
      {replay && <div class="legend"><div><span class="sw" style={{ background: 'var(--link-lower)' }} />Lower wishbone</div><div><span class="sw" style={{ background: 'var(--link-upper)' }} />Upper wishbone</div>
        <div><span class="sw" style={{ background: 'var(--link-tierod)' }} />Tie rod</div><div><span class="sw" style={{ background: 'var(--link-rod)' }} />Pushrod, rocker, damper</div></div>}
    </div>
    <div class="motionbar">
      <button class="play" aria-label={playing ? 'Pause' : 'Play'} data-testid="sim-play" disabled={!T.length} onClick={() => replayApi.play()}>
        <Icon name={playing ? 'player-pause' : 'player-play'} size={15} style={{ stroke: 'var(--run)' }} /></button>
      <label>Time</label>
      <input type="range" min={t0} max={t1} step="0.01" value={t} disabled={!T.length} aria-label="Replay time" data-testid="sim-scrub"
        onInput={(e) => { sim.set({ playing: false }); replayApi.setT(parseFloat((e.target as HTMLInputElement).value)); }} />
      <span class="val num" data-testid="sim-time">{fmt(t, 2)} s</span>
      <label>Speed<select value={String(speed)} aria-label="Playback speed" onChange={(e) => sim.set({ speed: parseFloat((e.target as HTMLSelectElement).value) })}>
        {[0.1, 0.25, 0.5, 1, 2, 4].map((x) => <option value={String(x)}>{x}×</option>)}</select></label>
      <label><input type="checkbox" checked={chase} data-testid="sim-chase" onChange={(e) => sim.set({ chase: (e.target as HTMLInputElement).checked })} />Chase camera</label>
    </div>
  </section>;
}

// ------------------------------------------------------------------ plots

type PlotDef = { title: string; unit: string; ch: string[]; colors: string[]; d: number };
const PLOTS: PlotDef[] = [
  { title: 'Speed', unit: 'km/h', ch: ['speed', 'v_target'], colors: ['--accent', '--text-muted'], d: 1 },
  { title: 'Lateral and longitudinal acceleration', unit: 'g', ch: ['ay', 'ax'], colors: ['--accent', '--link-tierod'], d: 2 },
  { title: 'Roll, pitch', unit: 'deg', ch: ['roll', 'pitch'], colors: ['--accent', '--link-upper'], d: 2 },
  { title: 'Steer (road wheel), body slip', unit: 'deg', ch: ['steer', 'beta'], colors: ['--link-tierod', '--roll-centre'], d: 2 },
  { title: 'Tyre load', unit: 'N', ch: ['Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 0 },
  { title: 'Damper travel (compression +)', unit: 'mm', ch: ['damper_travel_FL', 'damper_travel_FR', 'damper_travel_RL', 'damper_travel_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 1 },
  { title: 'Slip angle', unit: 'deg', ch: ['slip_angle_FL', 'slip_angle_FR', 'slip_angle_RL', 'slip_angle_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 2 },
  { title: 'Camber to ground', unit: 'deg', ch: ['camber_ground_FL', 'camber_ground_FR', 'camber_ground_RL', 'camber_ground_RR'], colors: ['FL', 'FR', 'RL', 'RR'].map((c) => CORNER_COLORS[c]), d: 2 },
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
  const comparing = cmpIds.length >= 2 && cmpIds.every((i) => cmp[i]);
  const xKey = comparing ? 'distance' : plotX;
  const sources: RunData[] = comparing ? cmpIds.map((i) => cmp[i]) : data ? [data] : [];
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
        el.textContent = PLOTS[i].ch.filter((c) => d.channels[c]).map((c) => fmt(d.channels[c][k], PLOTS[i].d)).join(', ') + ` ${PLOTS[i].unit}`;
      }
    });
  };
  useEffect(() => {
    plots.current.forEach((u) => u?.destroy());
    plots.current = [];
    if (!sources.length) return;
    const grid = css('--border-subtle'), axisC = css('--text-2'), acc = css('--accent');
    PLOTS.forEach((p, i) => {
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
          { stroke: axisC, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, size: i === PLOTS.length - 1 ? 30 : 18, font: FONT(), labelFont: FONT(), values: i === PLOTS.length - 1 ? undefined : () => [] },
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
    <div class="phead">Channels{comparing ? `: ${cmpIds.length} runs against distance` : ''}
      {!comparing && <span class="muted small" style={{ fontWeight: 400 }}>x <select value={plotX} aria-label="Plot x axis" onChange={(e) => sim.set({ plotX: (e.target as HTMLSelectElement).value as any })}>
        <option value="time">time (s)</option><option value="distance">distance (m)</option></select></span>}</div>
    {!sources.length && <div class="empty">No run selected.</div>}
    {comparing && <div class="cmpkey small">{cmpIds.map((id, i) => <span><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />{cmp[id]?.name}</span>)}</div>}
    <div class="plotstack">
      {PLOTS.map((p, i) => <div class="splot">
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
  const v = (x: any, d = 3) => (typeof x === 'number' ? fmt(x, d) : Array.isArray(x) ? x.map((y) => (typeof y === 'number' ? fmt(y, 3) : String(y))).join(', ') : x === null || x === undefined ? '-' : String(x));
  return <section class="panel deltas" aria-label="Run comparison" data-testid="sim-deltas">
    <div class="phead">Comparison<span class="muted small" style={{ fontWeight: 400 }}>delta from the first run</span></div>
    <div class="simscroll">
      <div class="cmpkey small">{c.names.map((n, i) => <span><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />Run {i + 1}: {n}</span>)}</div>
      <table class="dtable">
        <thead><tr><th /> {c.names.map((n, i) => <th title={n}><span class="sw" style={{ background: `var(${RUN_COLORS[i % RUN_COLORS.length]})` }} />Run {i + 1}</th>)}</tr></thead>
        <tbody>
          <tr class="sec"><td colSpan={c.names.length + 1}>Setup differences</td></tr>
          {c.setup_deltas.length === 0 && <tr><td colSpan={c.names.length + 1} class="muted">The setups are identical.</td></tr>}
          {c.setup_deltas.map((d) => <tr data-testid="sim-setup-delta"><td>{d.key}</td>{d.values.map((x) => <td class="num">{v(x)}</td>)}</tr>)}
          <tr class="sec"><td colSpan={c.names.length + 1}>Results</td></tr>
          {c.kpis.filter((k) => k.values.some((x) => x !== null && x !== undefined)).map((k) => <tr data-testid="sim-kpi">
            <td>{k.label}{k.unit && k.unit !== '-' ? ` (${k.unit})` : ''}</td>
            {k.values.map((x, i) => <td class="num">{v(x)}{k.deltas && i > 0 && k.deltas[i] !== null ? <span class={'dlt ' + ((k.deltas[i] ?? 0) > 0 ? 'up' : 'dn')}> {(k.deltas[i] ?? 0) > 0 ? '+' : ''}{fmt(k.deltas[i], 3)}</span> : null}</td>)}
          </tr>)}
          <tr><td>Status</td>{c.status.map((s) => <td class={'st-' + s}>{s.replace('_', ' ')}</td>)}</tr>
        </tbody>
      </table>
    </div>
  </section>;
}

export function Simulation() {
  useEffect(() => {
    if (!sim.get().setup) void simApi.loadSetup();
    void simApi.runs();
    if (!sim.get().trackGeo) void simApi.track(sim.get().track);
  }, []);
  const cmp = useSim((s) => s.compare);
  return <div class="work sim" data-testid="sim-workspace">
    <SetupPanel />
    <div class="center">
      <ReplayPanel />
      <div class="simbottom">
        <PlotStack />
        {cmp && <DeltaTable />}
      </div>
    </div>
    <RunPanel />
  </div>;
}
