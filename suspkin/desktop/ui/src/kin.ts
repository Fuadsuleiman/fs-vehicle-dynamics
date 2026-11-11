// Kinematics controller: drives the viewport from engine results.
//
// Fast path while dragging: fine tables precomputed by the server in the background (0.25 mm of bump or rack,
// 0.1 deg of roll; every row an exact engine solve) are linearly interpolated here, for the drawn pose and the
// readouts. On release the exact solve at that pose replaces the interpolated values. Before a table is ready a
// drag falls back to exact solves (one request in flight at a time).
import { api, events, type ServerEvent } from './api';
import type { Viewport } from './viewport/scene';
import { AXLE_OF, CORNERS, SIDE_OF, store, type Corner, type Model, type Points, type Readouts, type Vec3, type Finding } from './store';

type Limits = { lo: { value: number; status: string; message: string }; hi: { value: number; status: string; message: string } };
export type Table = {
  kind: 'bump' | 'rack'; axle: 'front' | 'rear'; at: number; x: Float64Array; cols: Record<string, Float64Array>;
  pts: Record<string, Float64Array>; status: string[]; limits: Limits; compute_s: number; generation: number;
};
type RollPose = { roll: number; ok: boolean; status: string; corners: Record<string, { ok: boolean; status: string; points?: Points; readouts?: Readouts }>;
  axles: Record<'front' | 'rear', { krc_y_mm: number | null; krc_z_mm: number | null }>; transform: (number | null)[]; placards: string[] };
type RollTable = { x: number[]; poses: RollPose[]; limits: Limits; compute_s: number; generation: number; rack: number };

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
  private dragState: { corner: Corner; x0: number; y0: number; b0: number; dir: { x: number; y: number } } | null = null;
  private playTimer: number | null = null;
  private gen = 0;
  /** Points of each corner as last drawn (body frame, mirrored for the right side). */
  points: Partial<Record<Corner, Points>> = {};

  constructor() {
    events((e: ServerEvent) => {
      if (e.type === 'progress') store.set({ progress: { task: e.task, fraction: e.fraction ?? 0 } });
      else store.set({ progress: null });
    });
  }

  attach(vp: Viewport) {
    this.vp = vp;
    vp.onPick = (h, e) => this.onPick(h, e);
    if (store.get().model) { vp.setModel(store.get().model!); this.redrawAll(); vp.view('iso', false); }
  }

  model(): Model { return store.get().model!; }
  range(): number { const m = this.model() as any; const t = m.presets?.[store.get().preset]?.travel; return Math.max(30, (t?.bump_mm ?? 25) + 5); }
  travel(): number { const m = this.model() as any; return m.presets?.[store.get().preset]?.travel?.bump_mm ?? 25; }
  rollRange(): number { const m = this.model() as any; return Math.max(3, (m.presets?.[store.get().preset]?.travel?.roll_deg ?? 2) + 1); }
  rackRange(): number { return this.model().axles.front.max_rack_travel_mm ?? 30; }
  hasRack(c: Corner) { return this.model().axles[AXLE_OF[c]].has_rack; }
  templateRack(c: Corner, rack = store.get().rack) { return this.hasRack(c) ? r6(SIDE_OF[c] === 'left' ? rack : -rack) : 0; }

  // ------------------------------------------------------------------ open
  async open(req: { path?: string; front?: string; rear?: string; example?: string }) {
    store.set({ message: 'Opening…', error: null });
    const model = await api<Model>('/api/open', req);
    this.reset(model);
    store.set({ message: `Opened ${model.name}`, openDialog: false, undo: [], redo: [] });
    await this.exactAll();
    this.precompute();
  }

  private reset(model: Model) {
    this.tables.clear(); this.pending.clear(); this.rollTables.clear(); this.rollPending.clear();
    this.gen = model.generation;
    store.set({ model, bump: { FL: 0, FR: 0, RL: 0, RR: 0 }, rack: 0, roll: 0, readouts: {}, readoutSource: {}, limit: null,
      report: null, findingIndex: -1, selection: null, highlight: [], tablesReady: {} });
    if (this.vp) { this.vp.setModel(model); this.vp.setTransform(null); this.vp.view('iso', false); }
  }

  /** Background precompute: bump tables of both axles at the current rack, the front rack table, the roll table. */
  async precompute() {
    const s = store.get();
    // one at a time, the active axle first: parallel requests only share the engine's interpreter lock
    const order: Corner[] = AXLE_OF[s.active] === 'front' ? ['FL', 'FR', 'RL'] : ['RL', 'FL', 'FR'];
    for (const c of order) await this.bumpTable(c, s.rack).catch(() => null);
    if (this.hasRack('FL')) await this.rackTable('front', 0).catch(() => null);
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
    return { kind: j.kind, axle: j.axle, at: j.at, x: Float64Array.from(j.x), cols, pts, status: j.status, limits: j.limits,
      compute_s: j.compute_s, generation: j.generation };
  }

  /** Linear interpolation of a table at x (clamped to the reachable range by the caller). */
  interp(t: Table, x: number): { readouts: Readouts; points: Points } | null {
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
    this.timings.interpMs.push(performance.now() - t0);
    return { readouts, points };
  }

  private row(t: Table, i: number) {
    const readouts: Readouts = {};
    for (const [k, c] of Object.entries(t.cols)) readouts[k] = isFinite(c[i]) ? c[i] : null;
    const points: Points = {};
    for (const [k, a] of Object.entries(t.pts)) points[k] = isFinite(a[3 * i]) ? [a[3 * i], a[3 * i + 1], a[3 * i + 2]] : null;
    return { readouts, points };
  }

  // ------------------------------------------------------------------ drawing
  mirror(c: Corner, pts: Points): Points {
    if (SIDE_OF[c] === 'left') return pts;
    const o: Points = {};
    for (const [k, p] of Object.entries(pts)) o[k] = p ? [p[0], -p[1], p[2]] : null;
    return o;
  }

  draw(c: Corner, pts: Points, readouts: Readouts | null, source: 'exact' | 'interpolated') {
    const m = this.mirror(c, pts);
    this.points[c] = m;
    this.vp?.setCornerPoints(c, m);
    if (readouts) store.set((s) => ({ readouts: { ...s.readouts, [c]: readouts }, readoutSource: { ...s.readoutSource, [c]: source } }));
    this.updateRC();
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
    for (const c of CORNERS) { const p = this.points[c]; if (p) this.vp?.setCornerPoints(c, p); }
    this.updateRC();
  }

  emitCursor() { this.cursorListeners.forEach((l) => l()); }

  // ------------------------------------------------------------------ exact solves
  async exact(c: Corner): Promise<void> {
    const s = store.get();
    const t0 = performance.now();
    const r = await api<any>('/api/solve', { corner: c, bump: s.bump[c], rack: s.rack });
    this.timings.exactSolveMs.push(performance.now() - t0);
    if (r.generation !== this.gen) return;
    if (r.ok) {
      this.draw(c, r.points, r.readouts, 'exact');
      store.set({ lastSolve: { residual: r.readouts.residual_inf_mm, cond: r.readouts.cond_scaled, iterations: r.readouts.iterations, corner: c } });
    } else {
      store.set({ limit: r.message || `${r.status}` });
    }
    this.emitCursor();
  }

  async exactAll() {
    const a = store.get().active;      // the active corner last: the status bar shows its residual and condition
    for (const c of [...CORNERS.filter((x) => x !== a), a]) await this.exact(c);
  }

  /** Throttled exact solve while a table is not ready (fallback fast path). */
  private exactLive(c: Corner) {
    const job = async () => { await this.exact(c); store.set((s) => ({ readoutSource: { ...s.readoutSource, [c]: 'exact' } })); };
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
    store.set((st) => ({ bump: { ...st.bump, [c]: b }, limit, active: c }));
    if (live && t) {
      const t0 = performance.now();
      const r = this.interp(t, b);
      if (r) this.draw(c, r.points, r.readouts, 'interpolated');
      this.timings.readoutLatency.push(performance.now() - t0);
    } else if (live) {
      store.set((st) => ({ readoutSource: { ...st.readoutSource, [c]: 'precomputing' } }));
      this.exactLive(c);
      this.bumpTable(c).catch(() => null);
    } else {
      void this.exact(c);
    }
    this.emitCursor();
    return b;
  }

  // ------------------------------------------------------------------ wheel drag
  private onPick(h: { kind: string; corner: Corner; key?: string } | null, e: PointerEvent): boolean {
    if (!h) { store.set({ selection: null }); this.vp?.highlight(null, []); return false; }
    if (h.kind === 'wheel') {
      store.set({ selection: { type: 'corner', corner: h.corner }, active: h.corner });
      this.startDrag(h.corner, e);
      return true;
    }
    if (h.kind === 'point' && h.key) {
      store.set({ selection: { type: 'point', corner: h.corner, key: h.key }, active: h.corner });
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
    const dir = vp.screenZ(wc);
    this.dragState = { corner: c, x0: e.clientX, y0: e.clientY, b0: store.get().bump[c], dir };
    store.set({ dragging: true, motion: 'bump' });
    vp.highlight(c, ['wheel']);
    vp.perf.frameTimes = []; vp.perf.record = true;
    const el = vp.renderer.domElement;
    const move = (ev: PointerEvent) => {
      const d = this.dragState!;
      const dx = ev.clientX - d.x0, dy = ev.clientY - d.y0;
      const L2 = d.dir.x * d.dir.x + d.dir.y * d.dir.y;
      const mm = L2 > 1e-9 ? (dx * d.dir.x + dy * d.dir.y) / L2 : -dy;
      this.setBump(c, Math.round((d.b0 + mm) * 100) / 100, true);
    };
    const up = () => {
      el.removeEventListener('pointermove', move);
      el.removeEventListener('pointerup', up);
      el.removeEventListener('pointercancel', up);
      vp.perf.record = false;
      this.dragState = null;
      store.set({ dragging: false });
      void this.exact(c);                    // release: the exact solve replaces the interpolated values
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
    const s = store.get();
    if (!this.hasRack('FL')) return 0;
    let limit: string | null = null;
    const L = this.rackLimits();
    if (L) {
      if (r < L.lo) { r = L.lo; limit = L.loMsg; }
      if (r > L.hi) { r = L.hi; limit = L.hiMsg; }
    }
    store.set({ rack: r, limit });
    if (s.roll !== 0) {           // in roll: the vehicle solve takes the rack
      if (!live) void this.exactRoll();
      else this.throttle(() => this.exactRoll());
      return r;
    }
    for (const c of ['FL', 'FR'] as Corner[]) {
      const t = this.peek('rack', 'front', r6(store.get().bump[c]));
      const res = live && t ? this.interp(t, this.templateRack(c, r)) : null;
      if (res) this.draw(c, res.points, res.readouts, 'interpolated');
      else if (live) { this.exactLive(c); this.rackTable('front', r6(store.get().bump[c])).catch(() => null); }
    }
    if (!live) {
      void this.exact('FL').then(() => this.exact('FR'));
      for (const c of ['FL', 'FR'] as Corner[]) this.bumpTable(c, r).catch(() => null);  // the drag fast path at this rack
    }
    this.emitCursor();
    return r;
  }

  private throttle(fn: () => Promise<void>) {
    if (this.inflight) { this.queued = fn; return; }
    this.inflight = true;
    fn().finally(async () => {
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

  private leaveRoll() {
    store.set({ roll: 0 });
    this.vp?.setTransform(null);
    for (const c of CORNERS) store.set((s) => ({ bump: { ...s.bump, [c]: 0 } }));
    void this.exactAll();
  }

  setRoll(phi: number, live: boolean): number {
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
    if (live && t) this.drawRoll(this.interpRoll(t, phi), 'interpolated');
    else if (live) { this.throttle(() => this.exactRoll()); this.rollTable().catch(() => null); }
    else void this.exactRoll();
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
      corners[c] = { ok: true, status: 'OK', points: pts, readouts: ro };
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
        ro[c] = cc.readouts!;
        bump[c] = cc.readouts?.bump_mm ?? 0;
      }
    }
    this.vp?.setTransform(p.transform);
    for (const ax of ['front', 'rear'] as const) {
      const a = p.axles[ax];
      const wc = this.points[ax === 'front' ? 'FL' : 'RL']?.WC;
      this.vp?.setRC(ax, wc ? wc[0] : null, a.krc_y_mm, a.krc_z_mm);
    }
    store.set((s) => ({ readouts: { ...s.readouts, ...ro }, bump,
      readoutSource: Object.fromEntries(CORNERS.map((c) => [c, source])) as any }));
    this.emitCursor();
  }

  async exactRoll() {
    const s = store.get();
    const p = await api<RollPose & { generation: number }>('/api/vehicle', { roll: s.roll, rack: s.rack });
    if (p.generation !== this.gen) return;
    if (!p.ok) store.set({ limit: `Roll ${s.roll.toFixed(2)} deg: ${p.status}. ${p.placards.join('; ')}` });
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
    let x = motion === 'bump' ? s.bump[c] : motion === 'roll' ? s.roll : s.rack;
    let dir = 1;
    const step = motion === 'roll' ? 0.04 : 0.5;
    const tick = () => {
      x += dir * step;
      if (x > R || x < -R) { dir = -dir; x = Math.max(-R, Math.min(R, x)); }
      const got = motion === 'bump' ? this.setBump(c, x, true) : motion === 'roll' ? this.setRoll(x, true) : this.setRack(x, true);
      if (Math.abs(got - x) > 1e-6) { dir = -dir; x = got; }
      this.playTimer = requestAnimationFrame(tick);
    };
    this.playTimer = requestAnimationFrame(tick);
  }

  stop() {
    if (this.playTimer !== null) cancelAnimationFrame(this.playTimer);
    this.playTimer = null;
    store.set({ playing: false });
    const s = store.get();
    if (s.motion === 'bump') void this.exact(s.active);
    else if (s.motion === 'roll') void this.exactRoll();
    else this.setRack(s.rack, false);
  }

  // ------------------------------------------------------------------ edits
  async edit(axle: 'front' | 'rear', key: string, after: Vec3 | null, record = true) {
    const m = this.model();
    const before = (m.axles[axle].edits[key] as Vec3 | undefined) ?? null;
    try {
      const model = await api<Model>('/api/edit', { axle, key, xyz: after });
      const s = store.get();
      const keep = { bump: s.bump, rack: s.rack, roll: s.roll, selection: s.selection };
      this.tables.clear(); this.pending.clear(); this.rollTables.clear(); this.rollPending.clear();
      this.gen = model.generation;
      store.set({ model, report: null, ...keep, tablesReady: {} });
      if (record) store.set((st) => ({ undo: [...st.undo, { axle, key, before, after }], redo: [] }));
      this.vp?.setModel(model);
      if (keep.roll !== 0) await this.exactRoll(); else await this.exactAll();
      store.set({ message: `Moved ${key} on the ${axle} axle and re-solved` });
      this.precompute();
    } catch (e: any) {
      store.set({ error: e.message, message: e.message });
    }
  }

  async undo() {
    const s = store.get(); const e = s.undo[s.undo.length - 1];
    if (!e) return;
    store.set({ undo: s.undo.slice(0, -1), redo: [...s.redo, e] });
    await this.edit(e.axle, e.key, e.before, false);
  }

  async redo() {
    const s = store.get(); const e = s.redo[s.redo.length - 1];
    if (!e) return;
    store.set({ redo: s.redo.slice(0, -1), undo: [...s.undo, e] });
    await this.edit(e.axle, e.key, e.after, false);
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
      store.set({ checking: false, message: e.message, error: e.message });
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
    this.emitCursor();
  }
}

export const kin = new Kin();
(window as any).__kin = kin;
