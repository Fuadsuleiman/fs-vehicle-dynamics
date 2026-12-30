// The STEP import wizard's state and its calls to the engine (server/step_import.py). The engine reads the STEP
// file, proposes every hardpoint from the exact B-rep faces and keeps the checklist; this module holds what the
// wizard shows (step, selection, the clicked face's snap preview) and asks the engine for every change.
import { useEffect, useState } from 'preact/hooks';
import { api, EngineDown } from './api';
import { store } from './store';

export type Alt = { point: number[]; vehicle: number[] | null; confidence: string; evidence: string[]; faces: number[]; mode: string; part: string | null };
export type Row = { key: string; description: string; alias: string; status: 'proposed' | 'confirmed' | 'missing' | 'skipped'; source: string;
  reason: string; relocated: string | null; confidence: 'high' | 'medium' | 'low' | null; point: number[] | null; vehicle: number[] | null;
  mode: string | null; exact: boolean; pick_status: string | null; evidence: string[]; faces: number[]; instance: number | null;
  part: string | null; choice: number; alternatives: Alt[]; suggested?: boolean;
  /** how a typed point came: by hand, filled from a file, mirrored from the other side */
  note?: string; how?: 'hand' | 'file' | 'mirror' | 'assumed' | 'joint' | 'surface' | null; mirror?: string | null;
  /** the engine's own point, accepted unchanged (counted as found automatically) */
  auto?: boolean;
  /** a typed point: the axes it was typed in */
  typed_frame?: 'cad' | 'vehicle' | null;
  /** what 'Skip: not designed yet' does for this row (null: it cannot be skipped) */
  skip?: 'steering' | 'damper' | 'symmetry' | null };
export type Problem = { corner: string; text: string; culprits: string[]; key: string | null; link: string | null; fix: string };
export type Live = { state: 'running' | 'ok' | 'fail' | 'incomplete' | 'error'; corner: string; text: string; problems?: Problem[]; notes?: string[];
  exported?: boolean; proposed?: string[] };
export type Issue = { severity: 'error' | 'warning'; axle: string | null; text: string; fix: string; goto: { step: number; corner: string | null; key: string | null } };
export type Express = { accepted: { corner: string | null; key: string | null; step: number; confidence: string; suggested?: boolean; what: string;
  kind?: 'frame' | 'toe'; axle?: string }[];
  n_accepted: number; missing: { corner: string; key: string; mirror: boolean; low?: boolean; exported?: boolean }[];
  low?: { corner: string; key: string; what: string; exported: boolean }[];
  notes: string[]; next: 2 | 3 | 4; loaded_radius?: { front?: number; rear?: number }; frame?: { confidence: string; why: string };
  steering_only?: string[] };
export type Skipped = Record<string, { steering?: { text: string; hint: string; note: string }; damper?: { text: string } }>;
export type FillReport = { file: string; ok: boolean; poor?: boolean; shifted?: boolean; refused?: string; confidence?: string; message: string; rms_mm?: number; n_shared?: number; filled: string[]; absent: string[];
  worst?: { point: string; mm: number }[]; path?: string };
export type FreeSteer = { corners: Record<string, { cad_toe_deg: number; angle_deg?: number; free: boolean }>; free: string[]; steer_deg: number;
  turned: boolean; default_toe_deg: number; target_toe_deg: number | null; kept: boolean };
export type CornerState = { axle: 'front' | 'rear'; side: 'left' | 'right'; exported: boolean; found: boolean; rows: Row[]; notes: string[];
  links: [string, string, string][] };
export type Frame = { forward: number[]; left: number[]; up: number[]; forward_code: string | null; up_code: string | null;
  angle_to_codes_deg: number; front: number[]; rear: number[]; confidence: string; evidence: string[]; source: string; confirmed: boolean;
  proposed: any };
export type ImportState = { loaded: boolean; worker?: boolean; loading?: boolean; progress?: { path: string; fraction: number; message: string } | null;
  load_error?: string; frame_change?: { moved: string[]; reset: string[] } | null; centre?: number | null; centre_from_wheels?: boolean; path?: string; sha256?: string; units?: any; scale?: number;
  unit_hint?: { ok: boolean; size_mm: number; suggest_scale: number; message: string }; n_parts?: number; n_faces?: number;
  warnings?: string[]; notes?: string[]; frame?: Frame | null; origin?: number[] | null; origin_note?: string;
  loaded_radius?: { front: number | null; rear: number | null }; tyre_radius?: { front: number | null; rear: number | null };
  wheels?: { id: number; centre: number[]; axis: number[]; corner: string | null; tyre_radius_mm: number | null }[];
  topology?: Record<string, any>; topology_proposed?: Record<string, any>; corners?: Record<string, CornerState>;
  summary?: { confirmed: number; proposed: number; missing: number; high: number; skipped?: number; found_auto?: number;
    found_auto_conf?: { high: number; medium: number; low: number } }; use_right?: boolean; relocation?: any; message?: string;
  free_steer?: Record<string, FreeSteer>; toe?: Record<string, number | null>; live?: Record<string, Live>;
  axes?: { aligned: boolean; axes: Record<string, string> }; express?: Express; fill?: FillReport; validation?: any;
  skipped?: Skipped };
export type SnapPreview = { face: number; surface: string; part: string; path: string; hit: number[];
  /** what the first result is ('snapped: sphere centre'), null when several joint features are near: the user chooses */
  snapped?: string | null; choices?: number;
  results: { status: string; mode: string; message: string; point: number[] | null; exact: boolean; radius: number | null;
    residual_rms_mm: number | null; suggestion: string | null; end?: string;
    /** a joint feature of the click (mode 'joint'): its key and what it is; a point on a surface (no joint near) */
    feature?: string; label?: string; distance_mm?: number; direct?: boolean; surface?: boolean }[] };
export type PartRow = { index: number; path: string; display: string; occurrence: number; proposal: { body: string; reason: string } | null;
  body: string | null; changed: boolean };

export type Wiz = {
  open: boolean; step: 1 | 2 | 3 | 4; st: ImportState; busy: string; error: string; corner: string; key: string | null;
  picking: boolean; preview: SnapPreview | null; validation: any; parts: PartRow[] | null; bodies: string[];
  partSel: number[]; meshVersion: number; done: string; reading: boolean;
  /** the express path's answer (what was accepted below high confidence, what was missing) */
  express: Express | null; onlyMissing: boolean; fill: FillReport | null;
  /** the right pane: the corner diagram or the 3D view ('auto': the diagram while points are missing) */
  view: 'auto' | 'diagram' | '3d';
};

type L = () => void;
class WizStore {
  s: Wiz = { open: false, step: 1, st: { loaded: false }, busy: '', error: '', corner: 'FL', key: null, picking: false, preview: null,
    validation: null, parts: null, bodies: [], partSel: [], meshVersion: 0, done: '', reading: false,
    express: null, onlyMissing: false, fill: null, view: 'auto' };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<Wiz>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const wiz = new WizStore();
(window as any).__wiz = wiz;

export function useWiz<T>(sel: (s: Wiz) => T): T {
  const [v, setV] = useState(() => sel(wiz.get()));
  useEffect(() => { const l = () => { const n = sel(wiz.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = wiz.sub(l); l(); return un; }, []);
  return v;
}

export const STEP_FILTERS = [{ name: 'STEP', extensions: ['step', 'stp', 'STEP', 'STP'] }];

// one call at a time, in order: a field's change on blur and the button clicked next must not answer out of order
let chain: Promise<unknown> = Promise.resolve();
let pending = 0;
let loadsInFlight = 0;          // loads sent and not yet answered
function run<T>(what: string, fn: () => Promise<T>): Promise<T | null> {
  pending++;
  wiz.set({ busy: what || wiz.get().busy || 'Working', error: '' });
  const p = chain.then(async () => {
    try { return await fn(); } catch (e: any) {
      wiz.set({ error: e instanceof EngineDown ? 'The engine is not answering.' : e.message || String(e) });
      return null;
    } finally { if (--pending === 0) wiz.set({ busy: '' }); }
  });
  chain = p.catch(() => null);
  return p;
}

function adopt(st: ImportState) {
  const w = wiz.get();
  const corner = st.corners && !st.corners[w.corner] ? Object.keys(st.corners)[0] ?? 'FL' : w.corner;
  wiz.set({ st, corner, parts: null, validation: null });
  if (st.message) store.set({ message: st.message });
  // a change of any point, the frame or the topology re-runs the live checks in the engine: follow them
  if (Object.values(st.live ?? {}).some((l) => l.state === 'running')) void pollLive();
}

export const stepApi = {
  async open() {
    wiz.set({ open: true, error: '' });
    try { const st = await api<ImportState>('/api/step/state'); adopt(st); if (!st.loaded) wiz.set({ step: 1 }); } catch { /* shown when loading */ }
  },
  close() { wiz.set({ open: false, picking: false, preview: null, partSel: [] }); },
  async load(path: string, scale?: number) {
    wiz.set({ reading: true });
    loadsInFlight++;
    const st = await run('Reading the STEP file and recognising the hardpoints', async () => {
      try { return await api<ImportState>('/api/step/load', { path, ...(scale ? { scale } : {}) }); } catch (e: any) {
        if (/^cancelled/.test(e?.message ?? '')) return null;
        throw e;
      } finally { wiz.set({ reading: false }); }
    }).finally(() => { loadsInFlight--; });
    if (st) { adopt(st); wiz.set({ meshVersion: wiz.get().meshVersion + 1, key: null, preview: null, express: null, fill: null, onlyMissing: false, partSel: [] }); }
    return st;
  },
  /** Stop the file being read, at once (not queued behind it: the engine kills its worker). */
  async cancel() {
    // the cancel can reach the engine before the load it cancels: while that load has not answered, ask again
    for (let i = 0; i < 60; i++) {
      try {
        const st = await api<ImportState>('/api/step/cancel', {});
        wiz.set({ st, reading: false, error: '' });
      } catch { return; /* the load's own answer reports it */ }
      if (loadsInFlight === 0) return;
      await new Promise((r) => setTimeout(r, 150));
    }
  },
  async scale(scale: number) {
    const st = await run('Recognising the hardpoints again', () => api<ImportState>('/api/step/scale', { scale }));
    if (st) adopt(st);
  },
  async frame(body: any) {
    const st = await run('Setting the frame', () => api<ImportState>('/api/step/frame', body));
    if (st) adopt(st);
    return st;
  },
  async topology(body: any) { const st = await run('Changing the topology', () => api<ImportState>('/api/step/topology', body)); if (st) adopt(st); },
  async confirm(body: any) { const st = await run('Confirming', () => api<ImportState>('/api/step/confirm', body)); if (st) adopt(st); return st; },
  async unconfirm(corner: string, key: string) { const st = await run('Undoing', () => api<ImportState>('/api/step/unconfirm', { corner, key })); if (st) adopt(st); },
  async choose(corner: string, key: string, index: number) { const st = await run('Choosing', () => api<ImportState>('/api/step/choose', { corner, key, index })); if (st) adopt(st); },
  /** Skip: not designed yet (a steering assumed for zero bump steer, a damper left out, a right-side point). */
  async skip(corner: string, key: string, undo = false) {
    const st = await run(undo ? 'Putting it back' : 'Skipping', () => api<ImportState>('/api/step/skip', { corner, key, undo }));
    if (!st) return st;
    adopt(st);
    const w = wiz.get();
    if (!undo && w.express && w.step === 3 && blocking(w.express, st).length === 0 && !Object.values(st.corners ?? {}).some((c) => c.rows.some((r) => r.status === 'missing')))
      wiz.set({ step: 4, picking: false, preview: null, onlyMissing: false });
    return st;
  },
  async coords(corner: string, key: string, xyz: number[], frame: 'cad' | 'vehicle' = 'cad') {
    const st = await run('Setting the coordinates', () => api<ImportState>('/api/step/coords', { corner, key, xyz, frame }));
    if (st) { adopt(st); void pollLive(); }
  },
  async mirror(corner: string, key: string) {
    const st = await run('Mirroring from the other side', () => api<ImportState>('/api/step/mirror', { corner, key }));
    if (st) { adopt(st); void pollLive(); }
  },
  /** Fill the missing points from a hardpoint file, project or team workbook (aligned on the points both hold). */
  async fill(path: string, acceptPoor = false, acceptShift = false) {
    const st = await run('Filling the missing points from the file', () => api<ImportState>('/api/step/fill', { path, accept_poor: acceptPoor, accept_shift: acceptShift }));
    if (!st) return st;
    adopt(st);
    wiz.set({ fill: st.fill ? { ...st.fill, path } : null });
    // on the quick path, a fill that gives every point left goes straight to the checks (the fill's note is shown there)
    const w = wiz.get();
    const left = Object.values(st.corners ?? {}).some((c) => c.rows.some((r) => r.status === 'missing'))
      || blocking(w.express, st).length > 0;
    if (st.fill?.ok && w.express && !left) wiz.set({ step: 4, picking: false, preview: null, onlyMissing: false });
    return st;
  },
  /** Accept and check: the proposed frame, every proposal, then the checks (step 4), or step 3 with what is missing. */
  /** frameOk: the user looked at a frame proposed below high confidence (step 2, Confirm the frame and continue). */
  async express(loadedRadius: { front?: number; rear?: number }, frameOk = false, skipSteering: string[] = []) {
    const st = await run('Accepting the proposals and checking the car', () => api<ImportState>('/api/step/express', { loaded_radius: loadedRadius, frame_ok: frameOk, skip_steering: skipSteering }));
    if (!st || !st.express) return st;
    adopt(st);
    const ex = st.express;
    const first = ex.missing[0];
    wiz.set({ express: ex, validation: st.validation ?? null, step: ex.next, onlyMissing: ex.next === 3, fill: null,
      picking: false, preview: null, ...(first ? { corner: first.corner, key: first.key } : { key: null }) });
    return st;
  },
  async alias(corner: string, key: string, alias: string) { const st = await run('Renaming', () => api<ImportState>('/api/step/alias', { corner, key, alias })); if (st) adopt(st); },
  async right(use: boolean) { const st = await run('', () => api<ImportState>('/api/step/right', { use })); if (st) adopt(st); },
  /** Go to the point or step a message is about. */
  goTo(g: { step: number; corner?: string | null; key?: string | null }) {
    wiz.set({ step: (g.step || 3) as any, picking: false, preview: null, onlyMissing: false,
      ...(g.corner ? { corner: g.corner, key: g.key ?? null } : {}) });
  },
  async snap(face: number, hit: number[]) {
    const r = await run('Snapping to the exact face', () => api<SnapPreview>('/api/step/snap', { face, hit }));
    if (r) wiz.set({ preview: { ...r, hit } });
  },
  async assign(corner: string, key: string, face: number, hit: number[], mode: string, end?: string, acceptFit = false, feature?: string) {
    const st = await run('Assigning', () => api<ImportState>('/api/step/assign', { corner, key, face, hit, mode, end, accept_fit: acceptFit, ...(feature ? { feature } : {}) }));
    if (st) { adopt(st); wiz.set({ picking: false, preview: null }); }
  },
  async validate() {
    const v = await run('Checking the imported hardpoints', () => api<any>('/api/step/validate', {}));
    if (v) wiz.set({ validation: v });
    return v;
  },
  async parts(body: any = {}) {
    const r = await run('Proposing the body of every CAD part', () => api<{ parts: PartRow[]; bodies: string[] }>('/api/step/parts', body));
    // a selection is only ever made by the user, on the parts shown now (never carried over from another file)
    if (r) wiz.set({ parts: r.parts, bodies: r.bodies, partSel: body && (body.changes || body.pattern) ? [] : wiz.get().partSel.filter((i) => r.parts.some((p) => p.index === i)) });
    return r;
  },
  async exportOpen(path: string, overwrite = false): Promise<any> {
    wiz.set({ busy: 'Writing the hardpoint files and opening the car', error: '' });
    try {
      const out = await api<any>('/api/step/export', { path, overwrite, open: true });
      wiz.set({ busy: '', done: out.path });
      return out;
    } catch (e: any) {
      wiz.set({ busy: '' });
      throw e;
    }
  },
  async savePicks(path: string, overwrite = false) { return api<any>('/api/step/picks/save', { path, overwrite }); },
  async loadPicks(path: string) { const st = await run('Reading the picks file', () => api<ImportState>('/api/step/picks/load', { path })); if (st) adopt(st); return st; },
};

/** The asked-for rows not given yet: missing ones, and low-confidence ones on an exported (left) corner (a right corner
 * is for the symmetry check only, so a low point there is listed but does not hold the import up). */
export function blocking(ex: Express | null | undefined, st: ImportState) {
  return (ex?.missing ?? []).filter((m) => (!m.low || m.exported) && st.corners?.[m.corner]?.rows.find((r) => r.key === m.key)?.status !== 'confirmed');
}

// the live checks run in the engine's background: their results are read until none is running (only the live part of
// the state is taken, so nothing else on screen is reset)
let polling = false;
async function pollLive() {
  if (polling) return;
  polling = true;
  try {
    for (let i = 0; i < 600; i++) {
      const live = wiz.get().st.live ?? {};
      if (!Object.values(live).some((l) => l.state === 'running')) return;
      await new Promise((r) => setTimeout(r, 400));
      try {
        const s = await api<ImportState>('/api/step/state');
        if (s.loaded && s.sha256 === wiz.get().st.sha256) wiz.set({ st: { ...wiz.get().st, live: s.live } });
      } catch { return; }
    }
  } finally { polling = false; }
}

/** The engine's mesh of the loaded STEP file. */
export async function fetchStepMesh(): Promise<ArrayBuffer> {
  const w = window as any;
  let base = '', token = 'dev';
  if (w.SUSPKIN_SERVER) ({ base, token } = w.SUSPKIN_SERVER);
  else { try { token = sessionStorage.getItem('suspkin.token') ?? token; } catch { /* */ } }
  const r = await fetch(`${base}/api/step/mesh`, { headers: { 'X-Suspkin-Token': token } });
  if (!r.ok) throw new Error(`the engine answered HTTP ${r.status} for the STEP mesh`);
  return r.arrayBuffer();
}

/** Plain names of the hardpoints (a user need not know the abbreviations): the short name and what it is. The tie
 *  rod is a toe link on an axle that does not steer; the rod is a pull rod on a pullrod corner. */
const NAMES: Record<string, [string, string]> = {
  LF: ['Lower wishbone, front pivot', 'the front chassis pivot of the lower wishbone'],
  LR: ['Lower wishbone, rear pivot', 'the rear chassis pivot of the lower wishbone'],
  UF: ['Upper wishbone, front pivot', 'the front chassis pivot of the upper wishbone'],
  UR: ['Upper wishbone, rear pivot', 'the rear chassis pivot of the upper wishbone'],
  LBJ: ['Lower ball joint', 'the ball joint between the lower wishbone and the upright'],
  UBJ: ['Upper ball joint', 'the ball joint between the upper wishbone and the upright'],
  TRO: ['Tie rod outer', "ball joint on the upright's steering arm"],
  TRI: ['Tie rod inner', 'ball joint at the end of the steering rack'],
  WC: ['Wheel centre', 'the centre of the wheel on its spin axis'],
  SP: ['Spin axis point', 'a second point on the wheel\'s spin axis, inboard of the wheel centre'],
  CP: ['Contact patch', 'where the tyre touches the ground'],
  PO: ['Pushrod outer', 'the pushrod end on the wishbone or upright'],
  PI: ['Pushrod inner', 'the pushrod end on the rocker'],
  RA1: ['Rocker pivot, rear', 'the rear end of the rocker\'s pivot axis on the chassis'],
  RA2: ['Rocker pivot, front', 'the front end of the rocker\'s pivot axis on the chassis'],
  RD: ['Damper on the rocker', 'the damper eye on the rocker'],
  DC: ['Damper on the chassis', 'the damper eye on the chassis'],
};
/** ``short``: without '(fixed, no steering)' where the text around says it once already (a list, a drawn point). */
export function plainName(key: string, top?: any, short = false): string {
  let n = NAMES[key]?.[0] ?? key;
  // an axle without steering (the rear of most cars): its links are toe links, fixed, never 'steering'
  if ((key === 'TRO' || key === 'TRI') && top?.steering?.type === 'fixed_toe_link') n = n.replace('Tie rod', 'Toe link') + (short ? '' : ' (fixed, no steering)');
  if ((key === 'PO' || key === 'PI') && top?.rod?.type === 'pullrod') n = n.replace('Pushrod', 'Pull rod');
  if ((key === 'RD') && top?.rod?.type === 'none') n = 'Damper on the ' + (String(top?.damper?.attach ?? 'lower_wishbone').replace('_', ' '));
  return n;
}
export function plainWhat(key: string, top?: any): string {
  let w = NAMES[key]?.[1] ?? '';
  if (key === 'TRI' && top?.steering?.type === 'fixed_toe_link') w = 'the toe link\'s ball joint on the chassis';
  if (key === 'TRO' && top?.steering?.type === 'fixed_toe_link') w = 'the toe link\'s ball joint on the upright\'s arm';
  return w;
}
/** "Tie rod outer (TRO)" */
export const named = (key: string, top?: any, short = false) => (NAMES[key] ? `${plainName(key, top, short)} (${key})` : key);
/** Every hardpoint key in an engine message spelled out once: "FL TRO, TRI" becomes "FL Tie rod outer (TRO), Tie rod
 *  inner (TRI)". */
export function spellOut(text: string, top?: any): string {
  // a list of keys: the toe link's '(fixed, no steering)' is said once, after the first one
  let said = false;
  return text.replace(/(?<![A-Za-z0-9_(])(LF|LR|UF|UR|LBJ|UBJ|TRO|TRI|WC|SP|CP|PO|PI|RA1|RA2|RD|DC)(?![A-Za-z0-9_)])/g, (k) => {
    const toe = (k === 'TRO' || k === 'TRI') && top?.steering?.type === 'fixed_toe_link';
    const out = named(k, top, toe && said);
    if (toe) said = true;
    return out;
  });
}

export const FAMILY: Record<string, string> = { LF: 'lower', LR: 'lower', LBJ: 'lower', UF: 'upper', UR: 'upper', UBJ: 'upper',
  TRI: 'tierod', TRO: 'tierod', PO: 'rod', PI: 'rod', RA1: 'rod', RA2: 'rod', RD: 'rod', DC: 'rod', WC: 'wheel', SP: 'wheel', CP: 'wheel' };
export const CORNER_LABEL: Record<string, string> = { FL: 'Front left', FR: 'Front right', RL: 'Rear left', RR: 'Rear right' };
