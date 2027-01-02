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
export type TyreSpec = { outer_radius_mm: number; section_width_mm: number; aspect_ratio: number; rim_diameter_mm: number;
  default: boolean; source: string };
export type RimSpec = { diameter_mm: number; width_mm: number; offset_mm: number; spokes: number; barrel_radius_mm: number;
  default: boolean; source: string };
export type WheelSpec = { radius_mm: number; width_mm: number; default: boolean; source: string; loaded_radius_mm: number;
  tyre: TyreSpec; rim: RimSpec; spin_sign: number };
/** Row-major 4 x 4 rigid transforms of each body from the design pose (engine, see server/visuals.py). */
export type Transforms = Record<string, number[] | null>;
export type AxleModel = { corner_id: string; name: string; file: string; topology: any; has_rack: boolean;
  points: Record<string, PointInfo>; links: { a: string; b: string; family: string }[]; offset: Vec3;
  wheel: WheelSpec; bodies: Record<string, string[]>;
  anti: { cg_height_mm: number; wheelbase_mm: number; brakes: string; drive: string; brake_front_fraction?: number | null; drive_front_fraction?: number | null; note: string } | null;
  spring_rate_N_per_mm: number | null; max_rack_travel_mm: number | null; damper_travel_mm: [number, number] | null;
  edits: Record<string, Vec3>; upright_keys: string[];
  /** the STEP import's assumed steering: the steering outputs are not measured */
  assumed?: { steering: string[]; note: string; state: 'assumed' | 'stale'; changed?: string[] } | null };
export type Model = { name: string; path: string; axles: { front: AxleModel; rear: AxleModel }; generation: number;
  frame: string; wheelbase_mm: number; edited: boolean; presets?: Record<string, { label: string; travel: Record<string, number> }>;
  cad: { step: string; frame: any; origin_offset_mm: any; deflection_mm: number | null } | null; cad_loaded: boolean };
export type CadPart = { id: number; path: string; display: string; occurrence: number; triangles: number; bbox: [Vec3, Vec3];
  v: [number, number]; t: [number, number]; proposal: { body: string; hits: string[]; reason: string } | null; body: string };
export type CadState = { parts: CadPart[]; bodies: string[]; confirmed: boolean; vertices: number; triangles: number;
  cached: boolean; load_s: number; deflection_mm: number; source: any };
export type ForceCase = { name: string; label: string; description: string; ax_g: number; ay_g: number; vertical_g: number };
export type ForceResult = { ok: boolean; missing?: string[]; message?: string; case?: any;
  corners?: Record<string, { ok: boolean; status: string; members: { name: string; i: string; j: string; axial_N: number | null; label: string }[] }>;
  vehicle?: Record<string, number>; vehicle_sources?: Record<string, string> };
export type ClearanceRow = { pair: string; a: string; b: string; label_a: string; label_b: string; required_mm: number;
  now: { mm: number | null; point_a: Vec3; point_b: Vec3 }; sweep?: { min_mm: number | null; bump: number; rack: number; point_a: Vec3; point_b: Vec3 } | null };
export type MeasureRef = { kind: 'point'; corner: Corner; key: string } | { kind: 'cad'; part: number; local: Vec3 } | { kind: 'world'; xyz: Vec3 };
export type Measurement = { id: number; type: 'p2p' | 'p2l' | 'angle' | 'ground'; refs: MeasureRef[] };
export type Readouts = Record<string, number | null>;
export type Points = Record<string, Vec3 | null>;
export type Finding = { id: string; severity: 'critical' | 'warning' | 'info'; title: string; measured: any; unit: string;
  threshold: string; where: { corner?: string; pose?: string }; why: string; remedies: string[]; reference: string;
  data: Record<string, any>; pose: { bump: number; rack: number; roll: number }; area: string; measured_text: string };
export type Report = { subject: string; worst: string; counts: { critical: number; warning: number; info: number };
  findings: Finding[]; evaluated: string[]; skipped: Record<string, string>; meta: any; preset: string;
  preset_label: string; areas_passed: string[]; passed: number };
export type Selection = { type: 'point'; corner: Corner; key: string } | { type: 'corner'; corner: Corner } | null;
/** One undoable change. A hardpoint move; an alignment change (the whole alignment block before and after); Car data
 * values (the project's own value of each changed field, null = not set); a Simulation setup change (the engine keeps
 * the state it replaced: ``before`` and ``after`` are its ids); a Setup lab change (one setup's values before and
 * after). ``label`` says what it was, for the Undo button's tooltip. */
export type Edit = ({ kind?: 'point'; axle: 'front' | 'rear'; key: string; before: Vec3 | null; after: Vec3 | null }
  | { kind: 'alignment'; axle?: undefined; key?: undefined; before: any; after: any }
  | { kind: 'cardata'; before: Record<string, any>; after: Record<string, any> }
  | { kind: 'sim'; before: number | null; after: number | null }
  | { kind: 'lab'; side: 'a' | 'b'; knob?: string; at?: number; before: Record<string, number>; after: Record<string, number> })
  & { label?: string };

/** What an undo step was, in words. */
export function editLabel(e: Edit | undefined): string {
  if (!e) return '';
  if (e.label) return e.label;
  if (e.kind === 'alignment') return 'alignment change';
  if (e.kind === 'cardata') return 'car data';
  if (e.kind === 'sim') return 'simulation setup change';
  if (e.kind === 'lab') return `Setup ${e.side.toUpperCase()} change`;
  return `move of ${e.key}`;
}

export type State = {
  model: Model | null;
  examples: Record<string, { name: string; path: string }>;
  theme: 'light' | 'dark' | 'system';
  nav: 'creo' | 'solidworks' | 'catia' | 'nx' | 'fusion';
  ortho: boolean;
  tab: 'kinematics' | 'checks' | 'lab' | 'laptime' | 'simulation' | 'view';
  motion: 'bump' | 'roll' | 'steer';
  /** Forces tab: the safety-factor table instead of one corner's member forces */
  strengthView: boolean;
  bottom: 'curves' | 'checks' | 'clearance' | 'forces' | 'measure' | 'compare' | 'alignment' | 'ground' | 'numbers' | 'steering' | 'moves';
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
  // visuals
  views2d: boolean;
  cad: CadState | null;
  cadLoading: boolean;
  cadHidden: Record<number, boolean>;
  cadOpacity: Record<number, number>;
  partSel: number | null;
  showCad: boolean;
  colourBy: 'family' | 'force';
  forceCases: ForceCase[];
  forceCase: ForceCase | null;
  forceVehicle: Record<string, number>;
  forces: ForceResult | null;
  clearance: { corner: Corner; rows: ClearanceRow[]; threshold: number; items: { name: string; label: string; kind: string; body: string }[];
    pairs: string[][]; sweep: boolean; busy: boolean; error: string | null; rim: string;
    /** the pose the sweep minima were measured for (model generation, rack, travel); null: no sweep shown */
    sweepAt?: { generation: number; rack: number; travel: string; lo: number; hi: number } | null } | null;
  measureMode: Measurement['type'] | null;
  measurements: Measurement[];
  section: { on: boolean; axis: 'x' | 'y' | 'z'; offset: number };
  recording: string | null;
  compareDialog: boolean;
  reportDialog: boolean;
  /** the Car data form (components/CarData.tsx); ``focus`` the field to start on */
  carData: { focus?: string; fromImport?: boolean } | null;
  setupSheetDialog: boolean;
  /** after a STEP import saved a car without its car data: the offer to fill the Car data form */
  carDataOffer: boolean;
  // start screen and guided tour (components/Start.tsx, components/Tour.tsx)
  /** true from launch until the engine has answered its first question: the start screen shows, with nothing to press yet */
  booting: boolean;
  aboutDialog: boolean; problemDialog: boolean; keysDialog: boolean; traceDialog: boolean;
  /** the answer of the check for a newer version (About; a note in the title bar when there is one) */
  update: import('./components/About').Update | null;
  /** unsaved work of an earlier session waiting for the open car (asked about at once), and all that wait */
  recovery: import('./components/Recovery').RecoveryInfo | null;
  recoveries: import('./components/Recovery').RecoveryInfo[];
  start: boolean;
  examplesError: string | null;
  cadAvailable: boolean | null;
  /** the engine's home folder and bundled data folder (where a save dialog starts; the bundled one is never written) */
  homeDir?: string;
  bundledDir?: string;
  tour: number | null;
  tourOffer: boolean;
  notice: string | null;
};

export function load<T>(k: string, d: T): T {
  try { const v = localStorage.getItem('suspkin.' + k); return v === null ? d : (JSON.parse(v) as T); } catch { return d; }
}
export function persist(k: string, v: unknown) { try { localStorage.setItem('suspkin.' + k, JSON.stringify(v)); } catch { /* */ } }

const zero = { FL: 0, FR: 0, RL: 0, RR: 0 };
export const initial: State = {
  model: null, examples: {}, theme: load('theme', 'light'), nav: load('nav', 'creo'), ortho: load('ortho', false),
  tab: 'kinematics', motion: 'bump', bottom: 'curves', strengthView: false, selection: null, active: 'FL', bump: { ...zero }, rack: 0, roll: 0,
  readouts: {}, readoutSource: {}, dragging: false, playing: false, limit: null, message: 'Ready', progress: null,
  lastSolve: null, preset: load('preset', 'fs'), report: null, checking: false, findingIndex: -1, areaFilter: null,
  sevFilter: { critical: true, warning: true }, undo: [], redo: [], openDialog: false, error: null, highlight: [],
  tablesReady: {}, engineDown: false,
  views2d: load('views2d', false), cad: null, cadLoading: false, cadHidden: {}, cadOpacity: {}, partSel: null, showCad: true,
  colourBy: 'family', forceCases: [], forceCase: null, forceVehicle: {}, forces: null, clearance: null,
  measureMode: null, measurements: [], section: { on: false, axis: 'x', offset: 0 }, recording: null, compareDialog: false, reportDialog: false, carData: null, setupSheetDialog: false, carDataOffer: false,
  booting: true, recovery: null, recoveries: [], aboutDialog: false, problemDialog: false, keysDialog: false, traceDialog: false, update: null, start: false, examplesError: null, cadAvailable: null, tour: null, tourOffer: false, notice: null,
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

/** Put a change on the undo stack (the last 200 are kept); a new change ends what could be redone. */
export function pushUndo(e: Edit) { store.set((st) => ({ undo: [...st.undo, e].slice(-200), redo: [] })); }

export function useStore<T>(sel: (s: State) => T): T {
  const [v, setV] = useState(() => sel(store.get()));
  // The subscription starts after the first paint. What the store changed between the render and that moment
  // (an answer of the engine that came within the same frame) is read once now: without it the component kept
  // showing the old state until something else changed the store.
  useEffect(() => {
    const l = () => { const n = sel(store.get()); setV((o) => (Object.is(o, n) ? o : n)); };
    const un = store.sub(l);
    l();
    return un;
  }, []);
  return v;
}

export const fmt = (v: number | null | undefined, d = 3) => (v === null || v === undefined || !isFinite(v) ? '-' : v.toFixed(d).replace(/^-(0\.0*)$/, '$1'));
