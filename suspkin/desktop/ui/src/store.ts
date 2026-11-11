// Application state: one small observable store. The viewport is driven imperatively (kin.ts) during a drag;
// panels re-render from this store.
import { useEffect, useState } from 'preact/hooks';

export type Corner = 'FL' | 'FR' | 'RL' | 'RR';
export const CORNERS: Corner[] = ['FL', 'FR', 'RL', 'RR'];
export const AXLE_OF: Record<Corner, 'front' | 'rear'> = { FL: 'front', FR: 'front', RL: 'rear', RR: 'rear' };
export const SIDE_OF: Record<Corner, 'left' | 'right'> = { FL: 'left', FR: 'right', RL: 'left', RR: 'right' };
export const CORNER_NAME: Record<Corner, string> = { FL: 'Front left', FR: 'Front right', RL: 'Rear left', RR: 'Rear right' };

export type Vec3 = [number, number, number];
export type PointInfo = { xyz: Vec3; kind: 'inboard' | 'outboard'; family: string; label: string; sheet_id: string;
  source: string; note: string; editable: boolean };
export type AxleModel = { corner_id: string; name: string; file: string; topology: any; has_rack: boolean;
  points: Record<string, PointInfo>; links: { a: string; b: string; family: string }[]; offset: Vec3;
  wheel: { radius_mm: number; width_mm: number; default: boolean; source: string; loaded_radius_mm: number };
  spring_rate_N_per_mm: number | null; max_rack_travel_mm: number | null; damper_travel_mm: [number, number] | null;
  edits: Record<string, Vec3>; upright_keys: string[] };
export type Model = { name: string; path: string; axles: { front: AxleModel; rear: AxleModel }; generation: number;
  frame: string; wheelbase_mm: number; edited: boolean; presets?: Record<string, { label: string; travel: Record<string, number> }> };
export type Readouts = Record<string, number | null>;
export type Points = Record<string, Vec3 | null>;
export type Finding = { id: string; severity: 'critical' | 'warning' | 'info'; title: string; measured: any; unit: string;
  threshold: string; where: { corner?: string; pose?: string }; why: string; remedies: string[]; reference: string;
  data: Record<string, any>; pose: { bump: number; rack: number; roll: number }; area: string; measured_text: string };
export type Report = { subject: string; worst: string; counts: { critical: number; warning: number; info: number };
  findings: Finding[]; evaluated: string[]; skipped: Record<string, string>; meta: any; preset: string;
  preset_label: string; areas_passed: string[]; passed: number };
export type Selection = { type: 'point'; corner: Corner; key: string } | { type: 'corner'; corner: Corner } | null;
export type Edit = { axle: 'front' | 'rear'; key: string; before: Vec3 | null; after: Vec3 | null };

export type State = {
  model: Model | null;
  examples: Record<string, { name: string; path: string }>;
  theme: 'light' | 'dark' | 'system';
  nav: 'creo' | 'solidworks' | 'catia' | 'nx' | 'fusion';
  ortho: boolean;
  tab: 'kinematics' | 'checks' | 'simulation' | 'view';
  motion: 'bump' | 'roll' | 'steer';
  bottom: 'curves' | 'checks';
  selection: Selection;
  active: Corner;
  bump: Record<Corner, number>;
  rack: number;
  roll: number;
  readouts: Partial<Record<Corner, Readouts>>;
  readoutSource: Partial<Record<Corner, 'exact' | 'interpolated' | 'precomputing'>>;
  dragging: boolean;
  playing: boolean;
  limit: string | null;
  message: string;
  progress: { task: string; fraction: number } | null;
  lastSolve: { residual: number | null; cond: number | null; iterations: number | null; corner: string } | null;
  preset: 'fs' | 'club_race' | 'road';
  report: Report | null;
  checking: boolean;
  findingIndex: number;
  areaFilter: string | null;
  sevFilter: { critical: boolean; warning: boolean };
  undo: Edit[];
  redo: Edit[];
  openDialog: boolean;
  error: string | null;
  highlight: string[];
  tablesReady: Record<string, boolean>;
  engineDown: boolean;
  systemDark: boolean;
};

function load<T>(k: string, d: T): T {
  try { const v = localStorage.getItem('suspkin.' + k); return v === null ? d : (JSON.parse(v) as T); } catch { return d; }
}
export function persist(k: string, v: unknown) { try { localStorage.setItem('suspkin.' + k, JSON.stringify(v)); } catch { /* */ } }

const zero = { FL: 0, FR: 0, RL: 0, RR: 0 };
export const initial: State = {
  model: null, examples: {}, theme: load('theme', 'light'), nav: load('nav', 'creo'), ortho: load('ortho', false),
  tab: 'kinematics', motion: 'bump', bottom: 'curves', selection: null, active: 'FL', bump: { ...zero }, rack: 0, roll: 0,
  readouts: {}, readoutSource: {}, dragging: false, playing: false, limit: null, message: 'Ready', progress: null,
  lastSolve: null, preset: load('preset', 'fs'), report: null, checking: false, findingIndex: -1, areaFilter: null,
  sevFilter: { critical: true, warning: true }, undo: [], redo: [], openDialog: false, error: null, highlight: [],
  tablesReady: {}, engineDown: false,
  systemDark: typeof matchMedia !== 'undefined' && matchMedia('(prefers-color-scheme: dark)').matches,
};

type Listener = () => void;
class Store {
  s: State = initial;
  private ls = new Set<Listener>();
  get(): State { return this.s; }
  set(p: Partial<State> | ((s: State) => Partial<State>)) {
    const patch = typeof p === 'function' ? p(this.s) : p;
    this.s = { ...this.s, ...patch };
    this.ls.forEach((l) => l());
  }
  sub(l: Listener) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const store = new Store();
(window as any).__store = store;

export function useStore<T>(sel: (s: State) => T): T {
  const [v, setV] = useState(() => sel(store.get()));
  useEffect(() => store.sub(() => {
    const n = sel(store.get());
    setV((o) => (Object.is(o, n) ? o : n));
  }), []);
  return v;
}

export const fmt = (v: number | null | undefined, d = 3) => (v === null || v === undefined || !isFinite(v) ? '-' : v.toFixed(d).replace(/^-(0\.0*)$/, '$1'));
