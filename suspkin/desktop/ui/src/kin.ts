// Kinematics controller: drives the viewport from engine results.
//
// Fast path while dragging: fine tables precomputed by the server in the background (0.25 mm of bump or rack,
// 0.1 deg of roll; every row an exact engine solve) are linearly interpolated here, for the drawn pose and the
// readouts. On release the exact solve at that pose replaces the interpolated values. Before a table is ready a
// drag falls back to exact solves (one request in flight at a time).
import { onSimEvent } from './sim/simapi';
import { rememberProject } from './welcome';
import { api, events, EngineDown, inTauri, onEngineDown, restartEngine, type ServerEvent } from './api';

/** Drag gain in mm of bump per pixel along the screen direction of the wheel's travel: Shift fine, Ctrl coarse. */
export const DRAG_GAIN = { normal: 0.2, fine: 0.05, coarse: 1.0 };
export function dragGain(e: { shiftKey: boolean; ctrlKey: boolean; metaKey?: boolean }) {
  return e.shiftKey ? DRAG_GAIN.fine : e.ctrlKey || e.metaKey ? DRAG_GAIN.coarse : DRAG_GAIN.normal;
}
import type { Viewport } from './viewport/scene';
import { AXLE_OF, CORNERS, SIDE_OF, editLabel, pushUndo, store, type Corner, type Edit, type Model, type Points, type Readouts, type Transforms, type Vec3, type Finding } from './store';

type Limits = { lo: { value: number; status: string; message: string }; hi: { value: number; status: string; message: string } };
export type Table = {
  kind: 'bump' | 'rack'; axle: 'front' | 'rear'; at: number; x: Float64Array; cols: Record<string, Float64Array>;
  pts: Record<string, Float64Array>; tr: Record<string, Float64Array>; status: string[]; limits: Limits; compute_s: number; generation: number;
};
type RollPose = { roll: number; ok: boolean; status: string; corners: Record<string, { ok: boolean; status: string; points?: Points; readouts?: Readouts; transforms?: Transforms }>;
  axles: Record<'front' | 'rear', { krc_y_mm: number | null; krc_z_mm: number | null }>; transform: (number | null)[]; placards: string[] };
type RollTable = { x: number[]; poses: RollPose[]; limits: Limits; compute_s: number; generation: number; rack: number };
type Side = { value_mm: number; source: string; text: string };
/** suspkin/travel.py AxleTravel.to_dict */
export type CarTravel = { bump: Side; rebound: Side; design_bump: Side; design_rebound: Side; known: boolean; range: [number, number];
  design_range: [number, number]; margin_mm: number; summary: string; notes: string[]; known_sides?: string[]; bump_stop_mm?: number | null };

export const STEP_MM = 0.25;
export const STEP_DEG = 0.1;

const r6 = (x: number) => Math.round(x * 1e6) / 1e6;

class Kin {
  vp: Viewport | null = null;
  tables = new Map<string, Table>();
  pending = new Map<string, Promise<Table>>();
  rollTables = new Map<string, RollTable>();
  rollPending = new Map<string, Promise<RollTable>>();
  cursorListeners = new Set<() => void>();
  timings = { sweepPrecompute: [] as { key: string; seconds: number; rows: number }[], readoutLatency: [] as number[],
    exactSolveMs: [] as number[], interpMs: [] as number[] };
  private inflight = false;
  private queued: (() => Promise<void>) | null = null;
  private dragState: { corner: Corner; x: number; y: number; target: number; u: { x: number; y: number } } | null = null;
  /** Last pose of each corner that the engine solved (what is drawn): a failed solve reverts to it. */
  private good: Record<Corner, { bump: number; rack: number }> = { FL: { bump: 0, rack: 0 }, FR: { bump: 0, rack: 0 }, RL: { bump: 0, rack: 0 }, RR: { bump: 0, rack: 0 } };
  private goodRoll = 0;
  private tasks = new Map<string, number>();
  private playTimer: number | null = null;
  private gen = 0;
  /** Points of each corner as last drawn (body frame, mirrored for the right side). */
  points: Partial<Record<Corner, Points>> = {};
  /** Body transforms of each corner as last drawn (body frame, mirrored for the right side). */
  transforms: Partial<Record<Corner, Transforms>> = {};
  /** Called after any corner is drawn (2D views, clearance, measurements). */
  drawListeners = new Set<(c: Corner) => void>();
  /** Called when a car is opened (not after an edit). */
  openListeners = new Set<(m: Model) => void>();
  /** a pose shown from outside the sliders (the ground clearance's worst cases): left on any slider move */
  posed = false;
  poseLeftListeners = new Set<() => void>();
  /** Called after "Show at" moved the car to a finding's pose (the clearance tab shows a clearance finding). */
  findingListeners = new Set<(f: Finding) => void>();

  /** Start listening to the engine (after its address is known). */
  connect() {
    // progress per task: a 'done' event clears only its own task
    events((e: ServerEvent) => {
      onSimEvent(e);
      if (e.type === 'progress') this.tasks.set(e.task, e.fraction ?? 0);
      else this.tasks.delete(e.task);
      const first = this.tasks.entries().next();
      store.set({ progress: first.done ? null : { task: first.value[0], fraction: first.value[1] } });
    });
    onEngineDown(() => {
      this.tasks.clear();
      this.stopPlay();
      store.set({ engineDown: true, progress: null, dragging: false, checking: false,
        message: 'Engine stopped. The last solved pose is shown; restart the engine to continue.' });
    });
  }

  /** Restart (Tauri) or reconnect to the engine, then reopen the car: the new engine has no session. */
  async restart() {
    store.set({ message: 'Restarting the engine…' });
    try {
      await restartEngine();
    } catch {
      store.set({ engineDown: true, message: inTauri() ? 'The engine did not start again. Close and reopen suspkin.'
        : 'The engine is not running. Start it again (python -m suspkin serve) and press Restart.' });
      return;
    }
    events();
    const m = store.get().model;
    store.set({ engineDown: false });
    if (m?.path) {
      await this.open({ path: m.path }).catch((e) => store.set({ message: e.message }));
      // the engine copied the unsaved work aside before it went down: it is put back without asking, since nobody
      // chose to lose it
      const waiting = store.get().recovery;
      if (waiting) {
        store.set({ recovery: null });
        try { await this.recover(waiting.id, 'Engine restarted. '); }
        catch (e: any) { store.set({ message: `Engine restarted and the car reopened from its files. The unsaved changes could not be put back: ${e.message}` }); }
      } else if (m.edited) store.set({ message: 'Engine restarted. The car was reopened from its files; unsaved point moves were lost.' });
      else store.set({ message: 'Engine restarted and the car reopened.' });
    } else store.set({ start: true, message: 'Engine restarted.' });
  }

  attach(vp: Viewport) {
    this.vp = vp;
    vp.onPick = (h, e) => this.onPick(h, e);
    if (store.get().model) { vp.setModel(store.get().model!); this.redrawAll(); vp.view('iso', false); }
  }

  model(): Model { return store.get().model!; }
  /** The wheel travel of an axle from the car (suspkin/travel.py: damper stroke, bump stop, linkage limit, or the
   * project's design travel), for the checker preset; null when the engine could not measure it. */
  carTravel(axle: 'front' | 'rear'): CarTravel | null {
    const t = (this.model().axles[axle] as any).travel;
    const v = t && !t.error ? t[store.get().preset] : null;
    return v ?? null;
  }
  /** The slider span of a corner (mm): the car's real range, or the preset's design travel when nothing is known;
   * ``margin`` beyond each end is drawn shaded (beyond the limit). */
  span(c: Corner): { lo: number; hi: number; dlo: number; dhi: number; margin: number; known: boolean; t: CarTravel | null } {
    const t = this.carTravel(AXLE_OF[c]);
    if (t) return { lo: t.range[0], hi: t.range[1], dlo: t.design_range[0], dhi: t.design_range[1], margin: t.margin_mm, known: t.known, t };
    const p = (this.model() as any).presets?.[store.get().preset]?.travel ?? {};
    const b = p.bump_mm ?? 25, r = p.rebound_mm ?? 25;
    return { lo: -r, hi: b, dlo: -r, dhi: b, margin: 5, known: false, t: null };
  }
  /** Half-width of the precomputed bump tables (mm): both axles' spans with their margins, in 5 mm steps. */
  range(): number {
    let R = 30;
    for (const c of ['FL', 'RL'] as Corner[]) { const s = this.span(c); R = Math.max(R, Math.ceil((Math.max(-s.lo, s.hi) + s.margin) / 5) * 5); }
    return R;
  }
  /** The design travel of a corner (lo, hi in mm): what the checks, the clearance sweep and the bump video use. */
  designRange(c: Corner = store.get().active): [number, number] { const s = this.span(c); return [s.dlo, s.dhi]; }
  /** The design bump travel of the active corner (mm). */
  travel(): number { return this.designRange()[1]; }
  /** A key of the design travel of a corner: a clearance sweep belongs to one travel. */
  travelKey(c: Corner = store.get().active): string { const [a, b] = this.designRange(c); return `${a.toFixed(2)}:${b.toFixed(2)}`; }
  rollRange(): number { const m = this.model() as any; return Math.max(3, (m.presets?.[store.get().preset]?.travel?.roll_deg ?? 2) + 1); }
  rackRange(): number { return this.model().axles.front.max_rack_travel_mm ?? 30; }
  hasRack(c: Corner) { return this.model().axles[AXLE_OF[c]].has_rack; }
  templateRack(c: Corner, rack = store.get().rack) { return this.hasRack(c) ? r6(SIDE_OF[c] === 'left' ? rack : -rack) : 0; }

  // ------------------------------------------------------------------ open
  async open(req: { path?: string; front?: string; rear?: string; example?: string }) {
    store.set({ message: 'Opening…', error: null });
    const model = await api<Model>('/api/open', req);
    this.reset(model);
    store.set({ message: `Opened ${model.name}`, openDialog: false, start: false, undo: [], redo: [], recovery: (model as any).recovery ?? null });
    if (!req.example) rememberProject(req, model);
    await this.exactAll();
    this.precompute();
  }

  /** Put the unsaved work of a recovery copy back (its car is opened as part of it); the car is then unsaved. */
  async recover(id: string, lead = '') {
    store.set({ message: 'Recovering the unsaved changes…', error: null });
    const out = await api<{ model: Model; restored: string[]; skipped: string[]; saved_at: string }>('/api/recovery/apply', { id });
    this.reset(out.model);
    const not = out.skipped.length ? ` Not put back: ${out.skipped.join('; ')}.` : '';
    store.set({ openDialog: false, start: false, undo: [], redo: [], recovery: null,
      message: `${lead}Recovered ${out.restored.join(', ')}. Save to keep ${out.restored.length > 1 ? 'them' : 'it'}.${not}` });
    await this.exactAll();
    this.precompute();
    const { refreshDirty } = await import('./files');
    await refreshDirty();
    const { sim, simApi } = await import('./sim/simapi');
    if (sim.get().setup) await simApi.loadSetup().catch(() => null);   // the Simulation shows the recovered setup
  }

  /** Re-read the open car from the engine (after a save the session works on the saved files). */
  async reload() {
    const model = await api<Model>('/api/model');
    this.reset(model);
    store.set({ undo: [], redo: [] });
    await this.exactAll();
    this.precompute();
  }

  private reset(model: Model) {
    this.tables.clear(); this.pending.clear(); this.rollTables.clear(); this.rollPending.clear();
    this.gen = model.generation;
    for (const c of CORNERS) this.good[c] = { bump: 0, rack: 0 };
    this.goodRoll = 0;
    store.set({ engineDown: false });
    store.set({ model, bump: { FL: 0, FR: 0, RL: 0, RR: 0 }, rack: 0, roll: 0, readouts: {}, readoutSource: {}, limit: null,
      report: null, findingIndex: -1, selection: null, highlight: [], tablesReady: {} });
    this.transforms = {};
    if (this.vp) { this.vp.setModel(model); this.vp.setTransform(null); this.vp.view('iso', false); }
    this.openListeners.forEach((l) => l(model));
  }

  /** Background precompute: bump tables of both axles at the current rack, the front rack table, the roll table. */
  async precompute() {
    const s = store.get();
    // one at a time, the active axle first: parallel requests only share the engine's interpreter lock
    const first = AXLE_OF[s.active];
    await this.bumpTable(first === 'front' ? 'FL' : 'RL', s.rack).catch(() => null);
    if (this.hasRack('FL')) await this.rackTable('front', 0).catch(() => null);
    for (const c of ['FR', first === 'front' ? 'RL' : 'FL'] as Corner[]) await this.bumpTable(c, s.rack).catch(() => null);
    await this.rollTable(s.rack).catch(() => null);
    this.emitCursor();
  }

  // ------------------------------------------------------------------ tables
  private key(kind: string, axle: string, at: number, lo: number, hi: number) { return `${this.gen}:${kind}:${axle}:${r6(at)}:${lo}:${hi}`; }

  bumpTable(c: Corner, rack = store.get().rack): Promise<Table> {
    const R = this.range();
    return this.table('bump', AXLE_OF[c], this.templateRack(c, rack), -R, R);
  }

  rackTable(axle: 'front' | 'rear', bump: number): Promise<Table> {
    const R = this.rackRange();
    return this.table('rack', axle, bump, -R, R);
  }

  peek(kind: 'bump' | 'rack', axle: string, at: number): Table | undefined {
    const R = kind === 'bump' ? this.range() : this.rackRange();
    return this.tables.get(this.key(kind, axle, at, -R, R));
  }

  private table(kind: 'bump' | 'rack', axle: 'front' | 'rear', at: number, lo: number, hi: number): Promise<Table> {
    const k = this.key(kind, axle, at, lo, hi);
    const have = this.tables.get(k);
    if (have) return Promise.resolve(have);
    const p = this.pending.get(k);
    if (p) return p;
    const gen = this.gen;
    const t0 = performance.now();
    const pr = api<any>('/api/table', { kind, axle, at, lo, hi, step: STEP_MM }).then((j) => {
      const t = this.toTable(j);
      this.pending.delete(k);
      if (gen === this.gen) {
        this.tables.set(k, t);
        this.timings.sweepPrecompute.push({ key: `${kind} ${axle} at ${at}`, seconds: j.compute_s, rows: j.rows });
        store.set((s) => ({ tablesReady: { ...s.tablesReady, [`${kind}:${axle}:${at}`]: true } }));
        console.debug(`table ${k}: ${j.rows} rows, engine ${j.compute_s}s, wall ${((performance.now() - t0) / 1000).toFixed(2)}s`);
      }
      return t;
    });
    pr.catch(() => this.pending.delete(k));
    this.pending.set(k, pr);
    return pr;
  }

  private toTable(j: any): Table {
    const n = j.x.length;
    const cols: Record<string, Float64Array> = {};
    for (const [k, v] of Object.entries<any[]>(j.columns)) cols[k] = Float64Array.from(v, (x) => (x === null ? NaN : x));
    const pts: Record<string, Float64Array> = {};
    for (const [k, rows] of Object.entries<any[]>(j.points)) {
      const a = new Float64Array(n * 3).fill(NaN);
      rows.forEach((p, i) => { if (p) { a[3 * i] = p[0]; a[3 * i + 1] = p[1]; a[3 * i + 2] = p[2]; } });
      pts[k] = a;
    }
    const tr: Record<string, Float64Array> = {};
    for (const [k, rows] of Object.entries<any[]>(j.transforms ?? {})) {
      const a = new Float64Array(n * 16).fill(NaN);
      rows.forEach((m, i) => { if (m) a.set(m, 16 * i); });
      tr[k] = a;
    }
    return { kind: j.kind, axle: j.axle, at: j.at, x: Float64Array.from(j.x), cols, pts, tr, status: j.status, limits: j.limits,
      compute_s: j.compute_s, generation: j.generation };
  }

  /** Linear interpolation of a table at x (clamped to the reachable range by the caller). */
  interp(t: Table, x: number): { readouts: Readouts; points: Points; transforms: Transforms } | null {
    const t0 = performance.now();
    const xs = t.x, n = xs.length;
    if (x < xs[0] - 1e-9 || x > xs[n - 1] + 1e-9) return null;
    let i = Math.min(n - 2, Math.max(0, Math.floor((x - xs[0]) / (xs[1] - xs[0]))));
    while (i > 0 && xs[i] > x) i--;
    while (i < n - 2 && xs[i + 1] < x) i++;
    const u = (x - xs[i]) / (xs[i + 1] - xs[i]);
    if (t.status[i] !== 'OK' || t.status[i + 1] !== 'OK') {
      if (u < 1e-9 && t.status[i] === 'OK') return this.row(t, i);
      if (u > 1 - 1e-9 && t.status[i + 1] === 'OK') return this.row(t, i + 1);
      return null;
    }
    const readouts: Readouts = {};
    for (const [k, c] of Object.entries(t.cols)) { const a = c[i], b = c[i + 1]; readouts[k] = isFinite(a) && isFinite(b) ? a + (b - a) * u : null; }
    const points: Points = {};
    for (const [k, a] of Object.entries(t.pts)) {
      const j = 3 * i;
      points[k] = isFinite(a[j]) ? [a[j] + (a[j + 3] - a[j]) * u, a[j + 1] + (a[j + 4] - a[j + 1]) * u, a[j + 2] + (a[j + 5] - a[j + 2]) * u] : null;
    }
    // body transforms between two rows 0.25 mm apart: element-wise interpolation (the rotation changes by
    // micro-radians, so the result is rigid to round-off for drawing)
    const transforms: Transforms = {};
    for (const [k, a] of Object.entries(t.tr)) {
      const j = 16 * i;
      transforms[k] = isFinite(a[j]) && isFinite(a[j + 16]) ? Array.from({ length: 16 }, (_, m) => a[j + m] + (a[j + 16 + m] - a[j + m]) * u) : null;
    }
    this.timings.interpMs.push(performance.now() - t0);
    return { readouts, points, transforms };
  }

  private row(t: Table, i: number) {
    const readouts: Readouts = {};
    for (const [k, c] of Object.entries(t.cols)) readouts[k] = isFinite(c[i]) ? c[i] : null;
    const points: Points = {};
    for (const [k, a] of Object.entries(t.pts)) points[k] = isFinite(a[3 * i]) ? [a[3 * i], a[3 * i + 1], a[3 * i + 2]] : null;
    const transforms: Transforms = {};
    for (const [k, a] of Object.entries(t.tr)) transforms[k] = isFinite(a[16 * i]) ? Array.from(a.subarray(16 * i, 16 * i + 16)) : null;
    return { readouts, points, transforms };
  }

  // ------------------------------------------------------------------ drawing
  mirror(c: Corner, pts: Points): Points {
    if (SIDE_OF[c] === 'left') return pts;
    const o: Points = {};
    for (const [k, p] of Object.entries(pts)) o[k] = p ? [p[0], -p[1], p[2]] : null;
    return o;
  }

  /** Right corner: M T M of the template transform (M = diag(1, -1, 1)), as the points are mirrored. */
  mirrorTransforms(c: Corner, tr: Transforms | undefined): Transforms | undefined {
    if (!tr || SIDE_OF[c] === 'left') return tr;
    const o: Transforms = {};
    // M T M flips the sign of the elements (0,1), (1,0), (1,2), (2,1) and (1,3)
    for (const [k, m] of Object.entries(tr)) o[k] = m ? m.map((x, i) => ([1, 4, 6, 9, 7].includes(i) ? -x : x)) : null;
    return o;
  }

  draw(c: Corner, pts: Points, readouts: Readouts | null, source: 'exact' | 'interpolated', transforms?: Transforms) {
    const m = this.mirror(c, pts);
    this.points[c] = m;
    this.vp?.setCornerPoints(c, m);
    const tr = this.mirrorTransforms(c, transforms);
    if (tr) { this.transforms[c] = tr; this.vp?.setCornerTransforms(c, tr); }
    const st = store.get();
    this.vp?.setGhost(c, Math.abs(st.bump[c]) > 0.05 || (this.hasRack(c) && st.rack !== 0));
    if (readouts) store.set((s) => ({ readouts: { ...s.readouts, [c]: readouts }, readoutSource: { ...s.readoutSource, [c]: source } }));
    this.updateRC();
    this.drawListeners.forEach((l) => l(c));
  }

  private updateRC() {
    const s = store.get();
    if (!this.vp || !s.model) return;
    if (s.roll !== 0) return;
    for (const ax of ['front', 'rear'] as const) {
      const [l, r] = ax === 'front' ? ['FL', 'FR'] as Corner[] : ['RL', 'RR'] as Corner[];
      const ro = s.readouts[l];
      const ok = Math.abs(s.bump[l] - s.bump[r]) < 1e-9 && (s.rack === 0 || !this.hasRack(l)) && ro && ro.krc_z_mm != null;
      const wc = this.points[l]?.WC;
      this.vp.setRC(ax, ok && wc ? wc[0] : null, ok ? ro!.krc_y_mm ?? 0 : null, ok ? ro!.krc_z_mm! : null);
    }
  }

  redrawAll() {
    for (const c of CORNERS) { const p = this.points[c]; if (p) this.vp?.setCornerPoints(c, p); this.vp?.setCornerTransforms(c, this.transforms[c]); }
    this.updateRC();
  }

  emitCursor() { this.cursorListeners.forEach((l) => l()); }

  // ------------------------------------------------------------------ exact solves
  /** Exact solve of a corner at the store's bump and rack. On success it is drawn and becomes the corner's last
   *  good pose; on a failed solve (or a stopped engine) the store goes back to the last good pose, so the drawn
   *  geometry, the readouts and the pose label always belong together. Never throws. */
  async exact(c: Corner): Promise<boolean> {
    const s = store.get();
    const bump = s.bump[c], rack = s.rack;
    const t0 = performance.now();
    let r: any;
    try {
      r = await api<any>('/api/solve', { corner: c, bump, rack });
    } catch (e: any) {
      this.revert(c, e instanceof EngineDown ? null : e.message);
      return false;
    }
    this.timings.exactSolveMs.push(performance.now() - t0);
    if (r.generation !== this.gen) return false;
    if (r.ok) {
      this.good[c] = { bump, rack };
      this.draw(c, r.points, r.readouts, 'exact', r.transforms);
      store.set({ lastSolve: { residual: r.readouts.residual_inf_mm, cond: r.readouts.cond_scaled, iterations: r.readouts.iterations, corner: c } });
    } else {
      this.revert(c, r.message || `${r.status}`);
    }
    this.emitCursor();
    return !!r.ok;
  }

  /** Back to the last pose the engine solved for this corner (store values only; that pose is what is drawn). */
  private revert(c: Corner, message: string | null) {
    const g = this.good[c];
    store.set((st) => ({ bump: { ...st.bump, [c]: g.bump }, ...(this.hasRack(c) ? { rack: g.rack } : {}),
      readoutSource: { ...st.readoutSource, [c]: 'exact' }, ...(message ? { limit: message } : {}) }));
    this.emitCursor();
  }

  /** Run a promise, turning an error into the status message (a stopped engine has its own banner). */
  safe(p: Promise<unknown>) {
    p.catch((e: any) => { if (!(e instanceof EngineDown)) store.set({ message: e.message, error: e.message }); });
  }

  async exactAll() {
    const a = store.get().active;      // the active corner last: the status bar shows its residual and condition
    for (const c of [...CORNERS.filter((x) => x !== a), a]) await this.exact(c);
  }

  /** Throttled exact solve while a table is not ready (fallback fast path). */
  private exactLive(c: Corner) {
    const job = async () => { await this.exact(c); };
    if (this.inflight) { this.queued = job; return; }
    this.inflight = true;
    job().finally(async () => {
      while (this.queued) { const q = this.queued; this.queued = null; await q().catch(() => null); }
      this.inflight = false;
    });
  }

  // ------------------------------------------------------------------ bump
  /** Move one corner to bump b (mm). live: table interpolation (or throttled exact); otherwise exact. */
  setBump(c: Corner, b: number, live: boolean): number {
    this.unpose();
    const s = store.get();
    if (s.roll !== 0) this.leaveRoll();
    const t = this.peek('bump', AXLE_OF[c], this.templateRack(c));
    let limit: string | null = null;
    if (t) {
      const lo = t.limits.lo, hi = t.limits.hi;
      if (b < lo.value) { b = lo.value; limit = lo.message; }
      if (b > hi.value) { b = hi.value; limit = hi.message; }
    } else {
      const R = this.range();
      if (Math.abs(b) > R) { b = Math.sign(b) * R; limit = `Stopped at bump ${b.toFixed(2)} mm: end of the swept range.`; }
    }
    if (!limit) {
      // inside the solved range but beyond the car's travel (damper, bump stop): say which limit it is past
      const sp = this.span(c);
      if (sp.t && sp.t.known && b > sp.hi + 1e-9) limit = `Beyond the bump travel (${sp.hi.toFixed(1)} mm: ${sp.t.bump.text}).`;
      else if (sp.t && sp.t.known && b < sp.lo - 1e-9) limit = `Beyond the rebound travel (${(-sp.lo).toFixed(1)} mm: ${sp.t.rebound.text}).`;
    }
    store.set((st) => ({ bump: { ...st.bump, [c]: b }, limit, active: c }));
    if (live && t) {
      const t0 = performance.now();
      const r = this.interp(t, b);
      if (r) { this.draw(c, r.points, r.readouts, 'interpolated', r.transforms); this.good[c] = { bump: b, rack: store.get().rack }; }
      this.timings.readoutLatency.push(performance.now() - t0);
    } else if (live) {
      this.exactLive(c);                       // no table yet: exact solves, one in flight
      this.bumpTable(c).catch(() => null);
    } else {
      this.safe(this.exact(c));
    }
    this.emitCursor();
    return b;
  }

  // ------------------------------------------------------------------ wheel drag
  private onPick(h: { kind: string; corner: Corner; key?: string } | null, e: PointerEvent): boolean {
    if (!h) { store.set({ selection: null, partSel: null }); this.vp?.highlight(null, []); return false; }
    if (h.kind === 'wheel') {
      store.set({ selection: { type: 'corner', corner: h.corner }, active: h.corner, partSel: null });
      this.startDrag(h.corner, e);
      return true;
    }
    if (h.kind === 'point' && h.key) {
      store.set({ selection: { type: 'point', corner: h.corner, key: h.key }, active: h.corner, partSel: null });
      this.vp?.highlight(h.corner, [], h.key);
    } else {
      store.set({ selection: { type: 'corner', corner: h.corner }, active: h.corner });
    }
    return false;
  }

  private startDrag(c: Corner, e: PointerEvent) {
    const vp = this.vp!;
    const wc = vp.wheelCentre(c);
    if (!wc) return;
    // screen direction of +z (bump) at the wheel centre; the gain is fixed in mm per pixel along it
    const d = vp.screenZ(wc);
    const L = Math.hypot(d.x, d.y);
    const u = L > 1e-9 ? { x: d.x / L, y: d.y / L } : { x: 0, y: -1 };
    this.dragState = { corner: c, x: e.clientX, y: e.clientY, target: store.get().bump[c], u };
    store.set({ dragging: true, motion: 'bump' });
    vp.highlight(c, ['wheel']);
    vp.perf.frameTimes = []; vp.perf.record = true;
    const el = vp.renderer.domElement;
    const move = (ev: PointerEvent) => {
      const d = this.dragState;
      if (!d) return;
      const px = (ev.clientX - d.x) * d.u.x + (ev.clientY - d.y) * d.u.y;
      d.x = ev.clientX; d.y = ev.clientY;
      d.target += px * dragGain(ev);                        // Shift fine, Ctrl coarse
      const R = this.range();
      d.target = Math.max(-R - 5, Math.min(R + 5, d.target));
      this.setBump(c, Math.round(d.target * 100) / 100, true);
    };
    const up = () => {
      el.removeEventListener('pointermove', move);
      el.removeEventListener('pointerup', up);
      el.removeEventListener('pointercancel', up);
      vp.perf.record = false;
      this.dragState = null;
      store.set({ dragging: false });
      this.safe(this.exact(c));              // release: the exact solve replaces the interpolated values
    };
    el.addEventListener('pointermove', move);
    el.addEventListener('pointerup', up);
    el.addEventListener('pointercancel', up);
  }

  // ------------------------------------------------------------------ rack (steer)
  /** Car rack range allowed by both front corners at their current bumps (from the rack tables). */
  rackLimits(): { lo: number; hi: number; loMsg: string; hiMsg: string } | null {
    const s = store.get();
    const tl = this.peek('rack', 'front', r6(s.bump.FL)), tr = this.peek('rack', 'front', r6(s.bump.FR));
    if (!tl || !tr) return null;
    // FL uses template rack r, FR uses -r
    const lo = Math.max(tl.limits.lo.value, -tr.limits.hi.value), hi = Math.min(tl.limits.hi.value, -tr.limits.lo.value);
    const loMsg = tl.limits.lo.value >= -tr.limits.hi.value ? `Front left: ${tl.limits.lo.message}` : `Front right: ${tr.limits.hi.message.replace(/rack ([+-]?)/, (_m, g) => `rack ${g === '-' ? '+' : '-'}`)}`;
    const hiMsg = tl.limits.hi.value <= -tr.limits.lo.value ? `Front left: ${tl.limits.hi.message}` : `Front right: ${tr.limits.lo.message.replace(/rack ([+-]?)/, (_m, g) => `rack ${g === '-' ? '+' : '-'}`)}`;
    return { lo, hi, loMsg, hiMsg };
  }

  setRack(r: number, live: boolean): number {
    this.unpose();
    const s = store.get();
    if (!this.hasRack('FL')) return 0;
    let limit: string | null = null;
    const R = this.rackRange();
    if (r < -R) { r = -R; limit = `Stopped at rack ${r.toFixed(2)} mm: end of the rack travel (${-R} to ${R} mm).`; }
    if (r > R) { r = R; limit = `Stopped at rack +${r.toFixed(2)} mm: end of the rack travel (${-R} to ${R} mm).`; }
    const L = this.rackLimits();
    if (L) {
      if (r < L.lo) { r = L.lo; limit = L.loMsg; }
      if (r > L.hi) { r = L.hi; limit = L.hiMsg; }
    }
    if (s.roll !== 0) {           // in roll: the vehicle solve takes the rack
      store.set({ rack: r, limit });
      if (!live) this.safe(this.exactRoll());
      else this.throttle(() => this.exactRoll());
      return r;
    }
    const tables = (['FL', 'FR'] as Corner[]).map((c) => this.peek('rack', 'front', r6(store.get().bump[c])));
    if (live && tables[0] && tables[1]) {
      store.set({ rack: r, limit });
      (['FL', 'FR'] as Corner[]).forEach((c, i) => {
        const res = this.interp(tables[i]!, this.templateRack(c, r));
        if (res) { this.draw(c, res.points, res.readouts, 'interpolated', res.transforms); this.good[c] = { bump: store.get().bump[c], rack: r }; }
      });
    } else {
      // no table yet (or the release): both front corners exactly, committed only if both solve
      store.set({ limit });
      const job = () => this.rackExact(r, limit);
      if (live) this.throttle(job); else this.safe(job());
      for (const c of ['FL', 'FR'] as Corner[]) this.rackTable('front', r6(store.get().bump[c])).catch(() => null);
    }
    if (!live) for (const c of ['FL', 'FR'] as Corner[]) this.bumpTable(c, r).catch(() => null);  // the drag fast path at this rack
    this.emitCursor();
    return r;
  }

  /** Exact solves of both front corners at rack r; the rack is committed only when both assemble, else it goes
   *  back to the last good rack with the engine's message (which names the axis). */
  private async rackExact(r: number, limit: string | null) {
    const s = store.get();
    const res = await Promise.all((['FL', 'FR'] as Corner[]).map((c) =>
      api<any>('/api/solve', { corner: c, bump: s.bump[c], rack: r }).catch((e) => ({ ok: false, error: e }))));
    if (res.some((x) => x.error instanceof EngineDown)) return;
    if (res.some((x) => x.generation !== undefined && x.generation !== this.gen)) return;
    const bad = res.find((x) => !x.ok);
    if (bad) {
      const back = this.good.FL.rack;
      store.set({ rack: back, limit: bad.message || bad.error?.message || bad.status });
      this.emitCursor();
      return;
    }
    store.set({ rack: r, limit });
    (['FL', 'FR'] as Corner[]).forEach((c, i) => {
      this.good[c] = { bump: s.bump[c], rack: r };
      this.draw(c, res[i].points, res[i].readouts, 'exact', res[i].transforms);
    });
    const a = res[store.get().active === 'FR' ? 1 : 0].readouts;
    store.set({ lastSolve: { residual: a.residual_inf_mm, cond: a.cond_scaled, iterations: a.iterations, corner: store.get().active } });
    this.emitCursor();
  }

  private throttle(fn: () => Promise<void>) {
    if (this.inflight) { this.queued = fn; return; }
    this.inflight = true;
    fn().catch(() => null).finally(async () => {
      while (this.queued) { const q = this.queued; this.queued = null; await q().catch(() => null); }
      this.inflight = false;
    });
  }

  // ------------------------------------------------------------------ roll
  rollTable(rack = store.get().rack): Promise<RollTable> {
    const R = this.rollRange();
    const k = `${this.gen}:${r6(rack)}:${R}`;
    const have = this.rollTables.get(k);
    if (have) return Promise.resolve(have);
    const p = this.rollPending.get(k);
    if (p) return p;
    const gen = this.gen;
    const pr = api<RollTable>('/api/roll_table', { rack, lo: -R, hi: R, step: STEP_DEG }).then((t) => {
      this.rollPending.delete(k);
      if (gen === this.gen) {
        this.rollTables.set(k, t);
        this.timings.sweepPrecompute.push({ key: `roll at rack ${rack}`, seconds: t.compute_s, rows: t.x.length });
      }
      return t;
    });
    pr.catch(() => this.rollPending.delete(k));
    this.rollPending.set(k, pr);
    return pr;
  }

  /** Draw a vehicle pose given by the engine (the shape of /api/vehicle: corners' points and transforms, the body ->
   *  world transform): the ground clearance's worst cases. Any slider move leaves it. */
  showPose(p: RollPose) {
    store.set({ roll: 0 });
    this.drawRoll(p, 'exact');
    for (const c of CORNERS) this.vp?.setGhost(c, true);
    this.posed = true;
  }

  /** Back from a shown pose to the design pose. */
  leavePose() {
    if (!this.posed) return;
    this.posed = false;
    this.leaveRoll();
  }

  private unpose() {
    if (!this.posed) return;
    this.posed = false;
    this.vp?.setTransform(null);
    this.poseLeftListeners.forEach((l) => l());
  }

  private leaveRoll() {
    store.set({ roll: 0 });
    this.vp?.setTransform(null);
    for (const c of CORNERS) store.set((s) => ({ bump: { ...s.bump, [c]: 0 } }));
    this.goodRoll = 0;
    this.safe(this.exactAll());
  }

  setRoll(phi: number, live: boolean): number {
    this.unpose();
    const s = store.get();
    const R = this.rollRange();
    const t = this.rollTables.get(`${this.gen}:${r6(s.rack)}:${R}`);
    let limit: string | null = null;
    if (t) {
      if (phi < t.limits.lo.value) { phi = t.limits.lo.value; limit = t.limits.lo.message; }
      if (phi > t.limits.hi.value) { phi = t.limits.hi.value; limit = t.limits.hi.message; }
    } else phi = Math.max(-R, Math.min(R, phi));
    store.set({ roll: phi, limit });
    if (phi === 0 && !live) { this.leaveRoll(); return 0; }
    if (live && t) { this.drawRoll(this.interpRoll(t, phi), 'interpolated'); this.goodRoll = phi; }
    else if (live) { this.throttle(() => this.exactRoll()); this.rollTable().catch(() => null); }
    else this.safe(this.exactRoll());
    return phi;
  }

  private interpRoll(t: RollTable, phi: number): RollPose {
    const xs = t.x, n = xs.length;
    let i = Math.max(0, Math.min(n - 2, Math.floor((phi - xs[0]) / (xs[1] - xs[0]))));
    const u = Math.max(0, Math.min(1, (phi - xs[i]) / (xs[i + 1] - xs[i])));
    const A = t.poses[i], B = t.poses[i + 1];
    if (!A.ok || !B.ok) return u < 0.5 ? A : B;
    const lerp = (a: number | null, b: number | null) => (a === null || b === null ? null : a + (b - a) * u);
    const corners: RollPose['corners'] = {};
    for (const c of CORNERS) {
      const a = A.corners[c], b = B.corners[c];
      const pts: Points = {};
      for (const k of Object.keys(a.points ?? {})) {
        const p = a.points![k], q = b.points?.[k];
        pts[k] = p && q ? [p[0] + (q[0] - p[0]) * u, p[1] + (q[1] - p[1]) * u, p[2] + (q[2] - p[2]) * u] : null;
      }
      const ro: Readouts = {};
      for (const k of Object.keys(a.readouts ?? {})) ro[k] = lerp(a.readouts![k], b.readouts?.[k] ?? null);
      const tr: Transforms = {};
      for (const k of Object.keys(a.transforms ?? {})) {
        const p = a.transforms![k], q = b.transforms?.[k];
        tr[k] = p && q ? p.map((x, i) => x + (q[i] - x) * u) : null;
      }
      corners[c] = { ok: true, status: 'OK', points: pts, readouts: ro, transforms: tr };
    }
    const axles = { front: { krc_y_mm: lerp(A.axles.front.krc_y_mm, B.axles.front.krc_y_mm), krc_z_mm: lerp(A.axles.front.krc_z_mm, B.axles.front.krc_z_mm) },
      rear: { krc_y_mm: lerp(A.axles.rear.krc_y_mm, B.axles.rear.krc_y_mm), krc_z_mm: lerp(A.axles.rear.krc_z_mm, B.axles.rear.krc_z_mm) } };
    const transform = A.transform.map((x, j) => lerp(x, B.transform[j]));
    return { roll: phi, ok: true, status: 'OK', corners, axles, transform, placards: [] };
  }

  private drawRoll(p: RollPose, source: 'exact' | 'interpolated') {
    const ro: Partial<Record<Corner, Readouts>> = {};
    const bump = { ...store.get().bump };
    for (const c of CORNERS) {
      const cc = p.corners[c];
      if (cc?.ok && cc.points) {
        this.points[c] = cc.points;
        this.vp?.setCornerPoints(c, cc.points);
        if (cc.transforms) { this.transforms[c] = cc.transforms; this.vp?.setCornerTransforms(c, cc.transforms); }
        ro[c] = cc.readouts!;
        bump[c] = cc.readouts?.bump_mm ?? 0;
      }
    }
    this.vp?.setTransform(p.transform);
    for (const c of CORNERS) this.vp?.setGhost(c, p.roll !== 0);
    for (const ax of ['front', 'rear'] as const) {
      const a = p.axles[ax];
      const wc = this.points[ax === 'front' ? 'FL' : 'RL']?.WC;
      this.vp?.setRC(ax, wc ? wc[0] : null, a.krc_y_mm, a.krc_z_mm);
    }
    store.set((s) => ({ readouts: { ...s.readouts, ...ro }, bump,
      readoutSource: Object.fromEntries(CORNERS.map((c) => [c, source])) as any }));
    CORNERS.forEach((c) => this.drawListeners.forEach((l) => l(c)));
    this.emitCursor();
  }

  /** Exact vehicle pose at the store's roll and rack; a pose that does not assemble is not drawn and the roll
   *  goes back to the last good one, with the engine's message (it names the roll). */
  async exactRoll() {
    const s = store.get();
    const roll = s.roll, rack = s.rack;
    let p: RollPose & { generation: number; message?: string };
    try {
      p = await api<RollPose & { generation: number; message?: string }>('/api/vehicle', { roll, rack });
    } catch (e: any) {
      store.set({ roll: this.goodRoll, ...(e instanceof EngineDown ? {} : { limit: e.message }) });
      return;
    }
    if (p.generation !== this.gen) return;
    if (!p.ok) {
      store.set({ roll: this.goodRoll, limit: p.message || `Cannot reach roll ${roll.toFixed(2)} deg: ${p.status}.` });
      this.emitCursor();
      return;
    }
    this.goodRoll = roll;
    this.drawRoll(p, 'exact');
    const c = p.corners[store.get().active];
    if (c?.readouts) store.set({ lastSolve: { residual: c.readouts.residual_inf_mm, cond: c.readouts.cond_scaled, iterations: null, corner: store.get().active } });
  }

  // ------------------------------------------------------------------ play
  play() {
    const s = store.get();
    if (this.playTimer !== null) { this.stop(); return; }
    store.set({ playing: true });
    const motion = s.motion;
    const c = s.active;
    const R = motion === 'bump' ? this.range() : motion === 'roll' ? this.rollRange() : this.rackRange();
    // bump plays over the car's real travel (the design travel's ends), not into the beyond-limit margin
    const sp = this.span(c);
    const lo = motion === 'bump' ? sp.lo : -R, hi = motion === 'bump' ? sp.hi : R;
    let x = motion === 'bump' ? s.bump[c] : motion === 'roll' ? s.roll : s.rack;
    let dir = 1;
    const step = motion === 'roll' ? 0.04 : 0.5;
    const tick = () => {
      x += dir * step;
      if (x > hi || x < lo) { dir = -dir; x = Math.max(lo, Math.min(hi, x)); }
      const got = motion === 'bump' ? this.setBump(c, x, true) : motion === 'roll' ? this.setRoll(x, true) : this.setRack(x, true);
      if (Math.abs(got - x) > 1e-6) { dir = -dir; x = got; }
      this.playTimer = requestAnimationFrame(tick);
    };
    this.playTimer = requestAnimationFrame(tick);
  }

  stop() {
    this.stopPlay();
    const s = store.get();
    if (s.motion === 'bump') this.safe(this.exact(s.active));
    else if (s.motion === 'roll') this.safe(this.exactRoll());
    else this.setRack(s.rack, false);
  }

  stopPlay() {
    if (this.playTimer !== null) cancelAnimationFrame(this.playTimer);
    this.playTimer = null;
    store.set({ playing: false });
  }

  // ------------------------------------------------------------------ edits
  /** Move a hardpoint (or undo a move); true when the engine accepted it. */
  async edit(axle: 'front' | 'rear', key: string, after: Vec3 | null, record = true): Promise<boolean> {
    const m = this.model();
    const before = (m.axles[axle].edits[key] as Vec3 | undefined) ?? null;
    try {
      const model = await api<Model>('/api/edit', { axle, key, xyz: after });
      const s = store.get();
      const keep = { bump: s.bump, rack: s.rack, roll: s.roll, selection: s.selection };
      this.tables.clear(); this.pending.clear(); this.rollTables.clear(); this.rollPending.clear();
      this.gen = model.generation;
      store.set({ model, report: null, ...keep, tablesReady: {} });
      if (record) pushUndo({ axle, key, before, after, label: `move of ${key} (${axle})` });
      this.vp?.setModel(model);
      if (keep.roll !== 0) await this.exactRoll(); else await this.exactAll();
      store.set({ message: `Moved ${key} on the ${axle} axle and re-solved` });
      this.precompute();
      void import('./align').then((m) => m.alignApi.load());   // the alignment readouts are of the new geometry
      return true;
    } catch (e: any) {
      if (!(e instanceof EngineDown)) store.set({ error: e.message, message: e.message });
      return false;
    }
  }

  /** Undo and redo run one after another: a second Ctrl+Z while the first is still re-solving takes the next
   * entry, never the same one again. */
  private history: Promise<unknown> = Promise.resolve();

  undo() { return (this.history = this.history.then(() => this.step('undo')).catch(() => null)); }

  redo() { return (this.history = this.history.then(() => this.step('redo')).catch(() => null)); }

  private async step(dir: 'undo' | 'redo') {
    const s = store.get();
    const from = dir === 'undo' ? s.undo : s.redo;
    const e = from[from.length - 1];
    if (!e) return;
    const target = dir === 'undo' ? e.before : e.after;
    let moved: Edit = e;
    let ok = false;
    if (e.kind === 'alignment') ok = await (await import('./align')).alignApi.restore(target);
    else if (e.kind === 'cardata') ok = await this.restoreCarData(target as Record<string, any>);
    else if (e.kind === 'sim') {
      // the engine goes back to the state it kept and answers with the id of the one it replaced: the way back
      const back = await (await import('./sim/simapi')).simApi.restore(target as number | null);
      ok = back !== false;
      if (ok) moved = dir === 'undo' ? { ...e, after: back as number | null } : { ...e, before: back as number | null };
      else {                                              // the engine no longer keeps that state: the step is dropped
        const t = store.get();
        store.set(dir === 'undo' ? { undo: t.undo.slice(0, -1) } : { redo: t.redo.slice(0, -1) });
        return;
      }
    } else if (e.kind === 'lab') { (await import('./lab/lab')).lab.restore(e.side, target as Record<string, number>); ok = true; }
    else ok = await this.edit(e.axle, e.key, target as Vec3 | null, false);
    if (ok) {
      const t = store.get();
      if (dir === 'undo') store.set({ undo: t.undo.slice(0, -1), redo: [...t.redo, moved] });
      else store.set({ redo: t.redo.slice(0, -1), undo: [...t.undo, moved] });
      const what = editLabel(e);
      store.set({ message: `${dir === 'undo' ? 'Undone' : 'Redone'}: ${what}` });
    }
  }

  /** Car data values put back (undo and redo of the Car data form); true when the engine took them. */
  private async restoreCarData(values: Record<string, any>): Promise<boolean> {
    try {
      const r = await api<any>('/api/car_data', { values });
      await (await import('./align')).adoptModel(r.model);
      return true;
    } catch (e: any) {
      if (!(e instanceof EngineDown)) store.set({ error: e.message, message: e.message });
      return false;
    }
  }

  // ------------------------------------------------------------------ checker
  async check() {
    const s = store.get();
    store.set({ checking: true, message: 'Running checks…' });
    try {
      const report = await api<any>('/api/check', { preset: s.preset });
      store.set({ report, checking: false, findingIndex: -1,
        message: `Checks finished, ${report.counts.critical} errors, ${report.counts.warning} warnings` });
    } catch (e: any) {
      store.set({ checking: false, ...(e instanceof EngineDown ? {} : { message: e.message, error: e.message }) });
    }
  }

  /** Select a finding in 3D at the pose where it happens. */
  async showFinding(f: Finding) {
    const corner = (['FL', 'FR', 'RL', 'RR'] as Corner[]).find((c) => c === f.where.corner) ?? null;
    const fam = f.id.startsWith('damper') ? ['rod'] : f.id.startsWith('steering') ? ['tierod'] :
      f.id.startsWith('geometry') ? ['upright'] : f.id.startsWith('roll_centre') ? ['lower', 'upper'] :
      f.id.startsWith('assembly') ? ['all'] : f.id.startsWith('clearance') ? ['upright'] : [];
    const p = f.pose;
    store.set({ tab: 'kinematics', highlight: fam, selection: corner ? { type: 'corner', corner } : null, active: corner ?? store.get().active });
    if (p.roll) {
      store.set({ motion: 'roll', rack: 0 });
      this.setRoll(p.roll, false);
    } else {
      if (store.get().roll !== 0) this.leaveRoll();
      store.set({ motion: p.rack ? 'steer' : 'bump' });
      store.set({ rack: p.rack });
      if (corner) {
        store.set((s) => ({ bump: { ...s.bump, [corner]: p.bump } }));
        await this.exact(corner);
        const partner: Corner = ({ FL: 'FR', FR: 'FL', RL: 'RR', RR: 'RL' } as const)[corner];
        await this.exact(partner);
      }
    }
    this.vp?.highlight(corner, fam);
    store.set({ message: `${f.title} (${f.id}) at ${f.where.corner ?? ''} ${f.where.pose ?? ''}` });
    this.findingListeners.forEach((l) => l(f));
    this.emitCursor();
  }
}

export const kin = new Kin();
(window as any).__kin = kin;
