// Simulation workspace: state and engine calls (/api/sim/*, see suspkin/server/sim.py). The workspace keeps its own
// small store so the kinematics workspace is untouched.
import { api } from '../api';
import { pushUndo, store } from '../store';
import { EV_CHANNELS } from './evchannels';

export type Field = { group: string; key: string; label: string; unit: string; kind: 'number' | 'text' | 'select' | 'table' | 'file' | 'bool';
  options: string[] | null; value: any; source: 'setup' | 'car file' | 'assumed' | 'default' };
export type SetupDesc = { name: string; source: string; fields: Field[]; assumed: string[]; car: { front: string; rear: string };
  tyre: any; tyres?: { name: string; label: string; synthetic: boolean; published: boolean }[];
  courses?: { name: string; label: string; path: string; real: boolean; width_m: number | null; about: string; note: string }[]; examples: Record<string, string>; tracks: { kind: string; label: string; group?: string; about?: string; fields?: { key: string; label: string; unit: string; def: number; min?: number; max?: number }[] }[]; grip_note: string };
export type RunRow = { id: string; name: string; status: string; time_s: number | null; setup: string; track: string; saved: string };
export type RunData = { id: string; name: string; status: string; units: Record<string, string>; channels: Record<string, number[]>;
  summary: any; timing: any; events: { t: number; kind: string; message: string; severity: string }[]; perf: any; meta: any;
  setup: { name: string; assumed: string[] }; all_channels: string[] };
export type Replay = { id: string; t: number[]; X: number[][]; q: number[][]; s_mm: number[][]; rack_mm: number[]; spin: number[][];
  tables: Record<'front' | 'rear', { s_mm: number[]; rack_mm: number[]; names: string[]; points_mm: number[][][][]; loaded_radius_mm: number }>;
  links: { a: string; b: string; family: string }[]; geometry: any; meta: any;
  posts_mm?: number[][]; surface?: RoadSurface;
  /** each tyre's force per frame (N; FL FR RL RR): Fx along the wheel, Fy to its left, Fz up, and its grip at that load */
  forces?: { Fx: number[][]; Fy: number[][]; Fz: number[][]; cap_x?: number[][]; cap_y?: number[][] } };
/** A road surface sampled along the track (dynamics/road.py RoadSurface.grid): heights in mm at world x, y. */
export type RoadSurface = { s_m: number[]; l_m: number[]; z_mm: number[][]; x: number[][]; y: number[][]; features: any[] };
export type TrackGeo = { name: string; kind: string; closed: boolean; length_m: number; x: number[]; y: number[];
  left: number[][]; right: number[][]; timing: any; start: any; info: any; racing_line?: boolean; centreline?: number[][]; surface?: RoadSurface };
export type Compare = { ids: string[]; names: string[]; x: string; grid: number[]; channels: Record<string, (number[] | null)[]>;
  kpis: { key: string; label: string; unit: string; values: any[]; deltas: (number | null)[] | null }[];
  setup_deltas: { key: string; label: string; values: any[]; texts: string[] }[]; status: string[]; units: Record<string, string> };

export type SimState = {
  setup: SetupDesc | null;
  error: string;
  track: any;
  trackGeo: TrackGeo | null;
  pct: number;
  job: { id: string; name: string; fraction: number; message: string; kind?: string } | null;
  runs: RunRow[];
  selected: string | null;
  data: RunData | null;
  replay: Replay | null;
  compareIds: string[];
  compare: Compare | null;
  compareData: Record<string, RunData>;
  t: number;
  playing: boolean;
  speed: number;
  camera: 'track' | 'follow' | 'chase' | 'top';
  /** the wheel force arrows on the replayed car, and their size (1 = 0.4 m per kN) */
  forces: boolean; forceScale: number;
  /** the replay takes the whole centre column (the plots are hidden) */
  bigView: boolean;
  drawing: number[][];
  plotX: 'time' | 'distance';
  /** the last finished sweep: the swept value per run and each run's KPIs (SweepPanel plots a KPI against it) */
  sweepResult: { key: string; label: string; unit: string; values: (number | null)[]; runs: { id: string; name: string; summary: any }[] } | null;
  /** the action the engine's geometry check refused (Run anyway repeats it with run_anyway) */
  refused: { kind: 'run'; name?: string } | { kind: 'sweep'; key: string; values: any[] } | null;
};

export const simInitial: SimState = {
  setup: null, error: '', track: { kind: 'skidpad' }, trackGeo: null, pct: 0.85, job: null, runs: [], selected: null, data: null,
  replay: null, compareIds: [], compare: null, compareData: {}, t: 0, playing: false, speed: 1, camera: 'track', forces: true, forceScale: 1, bigView: false, drawing: [], plotX: 'time',
  sweepResult: null, refused: null,
};

type L = () => void;
class SimStore {
  s: SimState = simInitial;
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<SimState>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const sim = new SimStore();
(window as any).__sim = sim;

/** Channels the plot stack draws (the compare overlays fetch them as optional: a run stored by an earlier version, or a
 * 4-post rig run, has a different channel set, and its plots then show what it has). */
export const PLOT_CHANNELS = ['time', 'distance', 'speed', 'v_target', 'ay', 'ax', 'roll', 'pitch', 'steer', 'yaw_rate', 'beta',
  'Fz_FL', 'Fz_FR', 'Fz_RL', 'Fz_RR', 'damper_travel_FL', 'damper_travel_FR', 'damper_travel_RL', 'damper_travel_RR',
  'slip_angle_FL', 'slip_angle_FR', 'slip_angle_RL', 'slip_angle_RR', 'camber_ground_FL', 'camber_ground_FR', 'camber_ground_RL',
  'camber_ground_RR', 'bumpstop_contact_FL', 'bumpstop_contact_FR', 'bumpstop_contact_RL', 'bumpstop_contact_RR', 'throttle', 'brake',
  'steering_torque', 'rack_force', 'compliance_steer_FL', 'compliance_steer_FR', 'compliance_steer_RL', 'compliance_steer_RR',
  'ride_height_front', 'ride_height_rear', 'aero_balance', 'ride_height_abs_front', 'ride_height_abs_rear', 'ground_clearance_min'];

/** The setup was replaced as a whole: its changes leave the undo stack (the engine no longer keeps their states). */
export function forgetSetupChanges() {
  const st = store.get();
  if (st.undo.some((e) => e.kind === 'sim') || st.redo.some((e) => e.kind === 'sim'))
    store.set({ undo: st.undo.filter((e) => e.kind !== 'sim'), redo: st.redo.filter((e) => e.kind !== 'sim') });
}

/** A setup change joins the app's undo stack (Ctrl+Z): the engine's id of the state before it. */
export function recordSetupChange(undo: number | null | undefined, label: string) {
  if (undo != null) pushUndo({ kind: 'sim', before: undo, after: null, label });
}

// The engine's answers can arrive in another order than the questions were asked: a slow read of the setup asked
// just before a change, the track of four clicked points after the track of five. The engine numbers the states
// of the setup (rev, per session); an answer that describes an older state than the one shown is dropped. It would
// put back a value the engine has left, and the page would show a setup the engine does not have.
let shown: { session: string; rev: number } | null = null, trackAsked = 0;
async function askSetup<T extends SetupDesc>(call: () => Promise<T>): Promise<T> {
  const d = await call();
  const at = (d as any).session !== undefined && typeof (d as any).rev === 'number' ? { session: String((d as any).session), rev: (d as any).rev as number } : null;
  if (at && shown && at.session === shown.session && at.rev < shown.rev) return d;        // an older state than the one shown
  if (at) shown = at;
  sim.set({ setup: d, error: '' });
  return d;
}

export const simApi = {
  async loadSetup(body?: any) {
    try {
      await askSetup(() => (body ? api<SetupDesc>('/api/sim/setup', body) : api<SetupDesc>('/api/sim/setup')));
      if (body) forgetSetupChanges();                    // another setup: the changes of the old one are not its own
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  async useCar(which: 'generic' | 'opened') {
    try { await askSetup(() => api<SetupDesc>('/api/sim/car', { use: which })); forgetSetupChanges(); }
    catch (e: any) { sim.set({ error: e.message }); }
  },
  /** One setup value changed. The engine keeps the state it replaced, and the change goes on the undo stack. */
  async change(key: string, value: any) {
    try {
      const f = sim.get().setup?.fields.find((x) => x.key === key);
      const d = await askSetup(() => api<SetupDesc & { undo?: number | null }>('/api/sim/setup', { changes: { [key]: value } }));
      recordSetupChange(d.undo, f ? `${f.label.toLowerCase()} in the simulation setup` : 'simulation setup change');
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  async tyre(path: string) {
    try {
      const d = await askSetup(() => api<SetupDesc & { undo?: number | null }>('/api/sim/tyre', { path }));
      recordSetupChange(d.undo, 'tyre file in the simulation setup');
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  /** One of the tyre files that come with suspkin (data/tyres): a synthetic one, or a published one. */
  async bundledTyre(name: string) {
    try {
      const d = await askSetup(() => api<SetupDesc & { undo?: number | null }>('/api/sim/tyre', { bundled: name }));
      recordSetupChange(d.undo, 'tyre file in the simulation setup');
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  /** The tyre file's own grip against temperature becomes the thermal model's curve, and the model is switched on. */
  async tyreThermalFit() {
    try {
      const d = await askSetup(() => api<SetupDesc & { undo?: number | null }>('/api/sim/tyre', { thermal_fit: true }));
      recordSetupChange(d.undo, "the tyre file's grip against temperature");
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  /** Back to a state the engine kept (undo, redo): the id of the state this replaced, or false when refused. */
  async restore(id: number | null): Promise<number | null | false> {
    if (id == null) return false;
    try {
      const d = await askSetup(() => api<SetupDesc & { undo?: number | null }>('/api/sim/setup', { restore: id }));
      return d.undo ?? null;
    } catch (e: any) { sim.set({ error: e.message }); store.set({ message: e.message }); return false; }
  },
  async track(spec: any) {
    const mine = ++trackAsked;                           // only the answer for the track asked last is shown
    sim.set({ track: spec });
    if (spec.kind === 'points' && !(spec.xy?.length >= 3)) { sim.set({ trackGeo: null }); return; }
    if (spec.kind === 'csv' && !spec.path) { sim.set({ trackGeo: null }); return; }
    try { const g = await api<TrackGeo>('/api/sim/track', { track: spec }); if (mine === trackAsked) sim.set({ trackGeo: g, error: '' }); }
    catch (e: any) { if (mine === trackAsked) sim.set({ error: e.message, trackGeo: null }); }
  },
  async runs() { try { sim.set({ runs: (await api<any>('/api/sim/runs')).runs }); } catch { /* engine down handled elsewhere */ } },
  /** Start a run; ``runAnyway`` runs a car the geometry check refused (the issues are recorded with the run). */
  async run(name?: string, runAnyway = false) {
    const s = sim.get();
    sim.set({ refused: { kind: 'run', name } });
    try {
      const j = await api<any>('/api/sim/run', { track: s.track, driver: { pct_of_limit: s.pct }, name: name ?? '', run_anyway: runAnyway });
      sim.set({ job: { id: j.job, name: j.name, fraction: 0, message: 'started' }, error: '' });
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  /** Run the setup with one value changed to each of ``values`` (in parallel processes), then compare the runs. */
  async sweep(key: string, values: any[], runAnyway = false) {
    const s = sim.get();
    sim.set({ refused: { kind: 'sweep', key, values } });
    try {
      const j = await api<any>('/api/sim/sweep', { key, values, track: s.track, driver: { pct_of_limit: s.pct }, run_anyway: runAnyway });
      sim.set({ job: { id: j.job, name: j.name, fraction: 0, message: 'started', kind: 'sweep' }, error: '' });
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  /** Repeat the action the geometry check refused, regardless (the issues are recorded with the runs). */
  async runAnyway() {
    const r = sim.get().refused;
    if (r?.kind === 'sweep') await simApi.sweep(r.key, r.values, true);
    else await simApi.run(r?.name, true);
  },
  async cancel() { const j = sim.get().job; if (j) await api('/api/sim/cancel', { job: j.id }).catch(() => null); },
  async select(id: string) {
    sim.set({ selected: id, playing: false });
    try {
      const [data, replay] = await Promise.all([
        api<RunData>('/api/sim/channels', { id, channels: null }),
        api<Replay>('/api/sim/replay', { id, fps: 50 }),
      ]);
      sim.set({ data, replay, t: replay.t.length ? replay.t[0] : 0, error: '' });
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  async compare(ids: string[], order = false) {
    if (order) {
      // the oldest ticked run is the reference (the runs list is newest first)
      const runs = sim.get().runs.map((r) => r.id);
      ids = [...ids].sort((a, b) => runs.indexOf(b) - runs.indexOf(a));
    }
    sim.set({ compareIds: ids });
    if (ids.length < 2) { sim.set({ compare: null, compareData: {} }); return; }
    try {
      const cmp = await api<Compare>('/api/sim/compare', { ids, channels: ['speed', 'ay', 'roll', 'steer'], x: 'distance' });
      const datas: Record<string, RunData> = {};
      const failed: string[] = [];
      for (const id of ids) {
        try { datas[id] = await api<RunData>('/api/sim/channels', { id, channels: ['time'], optional: [...PLOT_CHANNELS, ...EV_CHANNELS] }); }
        catch (e: any) { failed.push(`${cmp.names[ids.indexOf(id)] ?? id}: ${e.message}`); }
      }
      sim.set({ compare: cmp, compareData: datas, plotX: cmp.x === 'time' ? 'time' : 'distance',
        error: failed.length ? `Could not load the channels of ${failed.join('; ')}` : '' });
    } catch (e: any) { sim.set({ error: e.message }); }
  },
  async remove(id: string) {
    await api('/api/sim/delete', { id }).catch(() => null);
    const s = sim.get();
    sim.set({ selected: s.selected === id ? null : s.selected, data: s.selected === id ? null : s.data,
      replay: s.selected === id ? null : s.replay, compareIds: s.compareIds.filter((x) => x !== id) });
    await simApi.runs();
  },
};

/** Progress and completion events of the engine's simulation jobs. */
export function onSimEvent(e: any): boolean {
  if (!e?.job) return false;
  const j = sim.get().job;
  if (!j || j.id !== e.job) return true;
  if (e.type === 'progress') sim.set({ job: { ...j, fraction: e.fraction ?? 0, message: e.message ?? '' } });
  if (e.type === 'done') {
    sim.set({ job: null, error: e.ok ? '' : (e.state === 'cancelled' ? (e.message || 'Run cancelled.') : e.message || 'The run failed.') });
    if (j.kind === 'sweep') {
      // a sweep: select the first run and compare them all
      void (async () => {
        await simApi.runs();
        const jobs = (await api<any>('/api/sim/jobs').catch(() => ({ jobs: [] }))).jobs as any[];
        const res = jobs.find((x) => x.job === e.job)?.result;
        const ids = ((res?.runs ?? []) as any[]).map((r) => r.id).filter(Boolean);
        if (res?.sweep) {
          const vals = (res.sweep.values as any[]).filter((v) => v !== null && v !== undefined);
          sim.set({ sweepResult: { ...res.sweep, values: vals, runs: res.runs } });
        }
        if (ids.length) { await simApi.select(ids[0]); if (ids.length >= 2) await simApi.compare(ids); }
      })();
      return true;
    }
    void simApi.runs().then(() => { if (e.run) void simApi.select(e.run); });
  }
  return true;
}
