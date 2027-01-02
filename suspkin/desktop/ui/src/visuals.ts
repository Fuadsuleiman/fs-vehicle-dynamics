// Visual extras controller: CAD parts, links coloured by force, clearance dimensions, the measuring tool, the
// section view and video / PNG export. Every number comes from the engine (server/visuals.py) except the
// measurements, which are distances between drawn engine points and CAD vertices.
import * as THREE from 'three';
import { api, EngineDown } from './api';
import { kin } from './kin';
import { CORNERS, SIDE_OF, store, type CadState, type Corner, type ForceCase, type MeasureRef, type Measurement, type Vec3 } from './store';
import { LOD_TRIANGLES, cadOptions, parseMesh } from './viewport/cad';
import { forceColor, forceText, niceMax } from './viewport/forces';
import { fixedRateRecorder, webm } from './viewport/capture';
import type { PickHit, Viewport } from './viewport/scene';
import { sectionRange, type SectionAxis } from './viewport/section';

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

async function token(): Promise<{ base: string; token: string }> {
  const w = window as any;
  if (w.SUSPKIN_SERVER) return w.SUSPKIN_SERVER;
  let t: string | null = null;
  try { t = sessionStorage.getItem('suspkin.token'); } catch { /* */ }
  return { base: '', token: t ?? ((import.meta as any).env?.VITE_SUSPKIN_TOKEN ?? 'dev') };
}

/** One sphere geometry for every clearance end point (shared, never disposed). */
const DOT = new THREE.SphereGeometry(2.5, 10, 8);

/** Remove a group's children and free their GPU buffers (overlays are rebuilt on every update). */
export function disposeChildren(g: THREE.Object3D) {
  for (const o of [...g.children]) {
    const m = o as THREE.Mesh;
    if (m.geometry && m.geometry !== DOT) m.geometry.dispose();
    const mats = Array.isArray(m.material) ? m.material : m.material ? [m.material] : [];
    for (const x of mats) x.dispose();
  }
  g.clear();
}

/** A member's link in the drawing (unordered end pair). */
const pairKey = (a: string, b: string) => (a < b ? `${a}-${b}` : `${b}-${a}`);

export const MEASURE_LABEL: Record<Measurement['type'], string> = {
  p2p: 'Point to point', p2l: 'Point to line', angle: 'Angle between links', ground: 'Distance to the ground plane',
};
const NEEDS: Record<Measurement['type'], number> = { p2p: 2, p2l: 3, angle: 4, ground: 1 };

class Visuals {
  vp: Viewport | null = null;
  private forceTimer: number | null = null;
  private clrInflight = false;
  private clrQueued = false;
  private pending: MeasureRef[] = [];
  private labels = new Map<string, HTMLDivElement>();
  private host: HTMLElement | null = null;
  private tip: HTMLDivElement | null = null;
  private measureLines = new THREE.Group();
  private clrLines = new THREE.Group();
  private nextId = 1;
  perf = { cadFetchMs: 0, cadBuildMs: 0 };

  attach(vp: Viewport, host: HTMLElement) {
    this.vp = vp;
    this.host = host;
    vp.worldOverlay.add(this.measureLines);
    vp.carOverlay.add(this.clrLines);
    vp.onHover = (h, e) => this.hover(h, e);
    kin.drawListeners.add((c) => this.poseChanged(c));
    kin.openListeners.add((m) => this.opened(m));
    kin.findingListeners.add((f) => {
      if (!f.id.startsWith('clearance')) return;
      store.set({ bottom: 'clearance' });
      const c = (f.where.corner as Corner) || store.get().active;
      void this.openClearance(c).then(() => { if (f.data?.pair) this.focusPair(String(f.data.pair)); });
    });
    store.sub(() => this.sync());
    api<any>('/api/forces/cases').then((r) => store.set({ forceCases: r.cases, forceCase: store.get().forceCase ?? r.cases[0] })).catch(() => null);
  }

  // ------------------------------------------------------------------ CAD
  private lastCad: CadState | null = null;
  private applied = { hidden: {} as Record<number, boolean>, opacity: {} as Record<number, number>, show: true };

  /** A car was opened: drop the previous car's parts, analyses and measurements; load its CAD parts if any. */
  private opened(model: any) {
    this.vp?.cad.clear();
    this.pending = [];
    this.vp?.setLinkColours(null);
    store.set({ cad: null, cadHidden: {}, cadOpacity: {}, forces: null, colourBy: 'family', clearance: null, measurements: [],
      measureMode: null });
    this.lastCad = null;
    this.drawClearance();
    if (model?.cad) void this.loadCad(undefined, undefined, !!model.cad_loaded);
  }

  private sync() {
    const s = store.get();
    if (s.cad !== this.lastCad && this.vp) {
      if (this.lastCad && s.cad && s.cad.parts.length === this.lastCad.parts.length) { this.vp.cad.setParts(s.cad.parts); this.reapplyTransforms(); }
      this.lastCad = s.cad;
    }
    if (this.vp && (s.cadHidden !== this.applied.hidden || s.cadOpacity !== this.applied.opacity || s.showCad !== this.applied.show)) {
      const n = this.vp.cad.parts.length;
      for (let k = 0; k < n; k++) {
        if (!!s.cadHidden[k] !== !!this.applied.hidden[k]) this.vp.cad.setVisible(k, !s.cadHidden[k]);
        if ((s.cadOpacity[k] ?? 1) !== (this.applied.opacity[k] ?? 1)) this.vp.cad.setOpacity(k, s.cadOpacity[k] ?? 1);
      }
      this.vp.cad.setAllVisible(s.showCad);
      this.applied = { hidden: s.cadHidden, opacity: s.cadOpacity, show: s.showCad };
      this.vp.request();
    }
  }

  /** Load the car's CAD parts (the project's cad block, or ``step``) and draw them. */
  async loadCad(step?: string, frame?: any, loaded = false) {
    if (!this.vp) return;
    store.set({ cadLoading: true, message: 'Loading the CAD parts…' });
    try {
      // ``loaded``: the engine already holds this car's parts (the STEP import opened it with its assignment)
      const cad = loaded ? await api<CadState>('/api/cad/parts')
        : await api<CadState>('/api/cad/load', step ? { step, ...(frame ? { frame } : {}) } : {});
      const t0 = performance.now();
      const c = await token();
      const r = await fetch(`${c.base}/api/cad/mesh`, { headers: { 'X-Suspkin-Token': c.token } });
      if (!r.ok) throw new Error(`the engine answered HTTP ${r.status} for the CAD mesh`);
      const buf = await r.arrayBuffer();
      this.perf.cadFetchMs = performance.now() - t0;
      const { vertices, triangles } = parseMesh(buf);
      this.vp.cad.load(cad.parts, vertices, triangles);
      this.perf.cadBuildMs = this.vp.cad.stats.buildMs;
      if (cad.triangles >= LOD_TRIANGLES) {
        const rc = await fetch(`${c.base}/api/cad/mesh_coarse`, { headers: { 'X-Suspkin-Token': c.token } });
        if (rc.ok) {
          const lo = parseMesh(await rc.arrayBuffer());
          if (lo.ranges) this.vp.cad.loadCoarse(lo.vertices, lo.triangles, lo.ranges);
        }
      }
      store.set({ cad, cadLoading: false, cadHidden: {}, cadOpacity: {},
        message: `Loaded ${cad.parts.length} CAD parts (${(cad.triangles / 1000).toFixed(0)} k triangles${cad.cached ? ', from the cache' : ''})` });
      this.lastCad = store.get().cad;
      this.reapplyTransforms();
      this.vp.request();
    } catch (e: any) {
      store.set({ cadLoading: false, ...(e instanceof EngineDown ? {} : { message: `CAD parts not loaded: ${e.message}` }) });
    }
  }

  private reapplyTransforms() {
    for (const c of CORNERS) this.vp?.setCornerTransforms(c, kin.transforms[c]);
  }

  /** Change part-to-body assignments and/or confirm them. */
  async assign(changes: Record<number, string>, confirm = false) {
    try {
      const cad = await api<CadState>('/api/cad/assign', { changes, confirm });
      store.set({ cad: { ...store.get().cad!, ...cad }, message: confirm ? 'Part-to-body assignments confirmed' : 'Assignment changed' });
    } catch (e: any) { if (!(e instanceof EngineDown)) store.set({ message: e.message }); }
  }

  // ------------------------------------------------------------------ forces
  setColourBy(mode: 'family' | 'force') {
    store.set({ colourBy: mode });
    if (mode === 'family') { this.vp?.setLinkColours(null); return; }
    void this.fetchForces();
  }

  setForceCase(fc: ForceCase) {
    store.set({ forceCase: fc });
    if (store.get().colourBy === 'force' || store.get().bottom === 'forces') void this.fetchForces();
  }

  async fetchForces() {
    const s = store.get();
    if (!s.model || !s.forceCase) return;
    const poses = Object.fromEntries(CORNERS.map((c) => [c, { bump: s.bump[c], rack: s.rack }]));
    try {
      const f = await api<any>('/api/forces', { case: s.forceCase, vehicle: s.forceVehicle, poses });
      store.set({ forces: f });
      this.colourForces();
    } catch (e: any) { if (!(e instanceof EngineDown)) store.set({ forces: { ok: false, message: e.message } }); }
  }

  /** Scale (N) of the ramp: a round number at or above the largest |axial force| of the drawn links. */
  forceScale(): number {
    const f = store.get().forces;
    let m = 0;
    for (const c of Object.values(f?.corners ?? {})) for (const x of c.members) if (x.axial_N != null && this.drawnMember(x.i, x.j)) m = Math.max(m, Math.abs(x.axial_N));
    return niceMax(m);
  }

  private drawnMember(i: string, j: string): boolean {
    const ax = store.get().model?.axles.front;
    return !!ax?.links.some((l) => pairKey(l.a, l.b) === pairKey(i, j));
  }

  member(corner: Corner, a: string, b: string) {
    const f = store.get().forces;
    return f?.corners?.[corner]?.members.find((m) => pairKey(m.i, m.j) === pairKey(a, b)) ?? null;
  }

  private colourForces() {
    const s = store.get();
    if (s.colourBy !== 'force' || !s.forces?.ok) { this.vp?.setLinkColours(null); return; }
    const scale = this.forceScale();
    this.vp?.setLinkColours((c, a, b) => {
      const m = this.member(c, a, b);
      return m && m.axial_N != null ? forceColor(m.axial_N, scale) : css('--force-none');
    });
  }

  // ------------------------------------------------------------------ hover readout (force mode)
  private hover(h: PickHit | null, e: PointerEvent) {
    const s = store.get();
    if (!this.host) return;
    if (!this.tip) { this.tip = document.createElement('div'); this.tip.className = 'vtip num'; this.tip.dataset.testid = 'force-tip'; this.host.appendChild(this.tip); }
    if (s.colourBy !== 'force' || !h || h.kind !== 'link' || !h.key) { this.tip.style.display = 'none'; return; }
    const [a, b] = h.key.split('-');
    const m = this.member(h.corner, a, b);
    if (!m) { this.tip.style.display = 'none'; return; }
    const r = this.host.getBoundingClientRect();
    this.tip.textContent = `${m.label || m.name}, ${h.corner}: ${forceText(m.axial_N)}`;
    this.tip.style.display = 'block';
    this.tip.style.transform = `translate(${e.clientX - r.left + 14}px, ${e.clientY - r.top + 12}px)`;
  }

  // ------------------------------------------------------------------ clearance
  async openClearance(corner: Corner = store.get().active) {
    const cur = store.get().clearance;
    try {
      const it = await api<any>('/api/clearance/items', { corner });
      const keep = cur && cur.corner === corner ? cur.pairs : null;
      store.set({ clearance: { corner, rows: [], threshold: cur?.threshold ?? 5, items: it.items, pairs: keep ?? it.pairs,
        sweep: false, busy: false, error: null, rim: it.rim, sweepAt: null } });
      await this.measureClearance(true);
    } catch (e: any) { if (!(e instanceof EngineDown)) store.set({ message: e.message }); }
  }

  setPairs(pairs: string[][]) {
    const c = store.get().clearance;
    if (!c) return;
    store.set({ clearance: { ...c, pairs } });
    void this.measureClearance(c.sweep);
  }

  /** Clearance of the nominated pairs now (and over the bump sweep when ``sweep``). */
  async measureClearance(sweep = false) {
    const c = store.get().clearance;
    const s = store.get();
    if (!c || !s.model) return;
    if (this.clrInflight) { this.clrQueued = true; return; }
    this.clrInflight = true;
    store.set({ clearance: { ...c, busy: true } });
    try {
      // the car's design travel of this corner (as the checker sweeps it: suspkin/travel.py)
      const [lo, hi] = kin.designRange(c.corner);
      const travel = kin.travelKey(c.corner);
      // the sweep minima belong to one geometry, rack and travel: an edit or a rack change drops them (the label
      // never describes a sweep that was not run)
      const at = { generation: s.model.generation, rack: s.rack, travel, lo, hi };
      const body: any = { corner: c.corner, bump: s.bump[c.corner], rack: s.rack, pairs: c.pairs };
      if (sweep) body.sweep = { bump: [lo, hi, Math.max(0.5, (hi - lo) / 20)] };
      const r = await api<any>('/api/clearance', body);
      const cur = store.get().clearance!;
      const same = (a: typeof at | null | undefined) => !!a && a.generation === at.generation && a.rack === at.rack && a.travel === at.travel;
      const keep = !sweep && same(cur.sweepAt);
      const rows = sweep ? r.pairs : r.pairs.map((row: any) => ({ ...row, sweep: keep ? cur.rows.find((x) => x.pair === row.pair)?.sweep ?? null : null }));
      const sweepAt = sweep ? at : keep ? cur.sweepAt! : null;
      store.set({ clearance: { ...cur, rows, busy: false, error: null, sweep: !!sweepAt, sweepAt } });
    } catch (e: any) {
      const cur = store.get().clearance;
      if (cur) store.set({ clearance: { ...cur, busy: false, error: e.message } });
    } finally {
      this.clrInflight = false;
      if (this.clrQueued) { this.clrQueued = false; void this.measureClearance(false); }
    }
    this.drawClearance();
  }

  setThreshold(t: number) {
    const c = store.get().clearance;
    if (c) { store.set({ clearance: { ...c, threshold: t } }); this.drawClearance(); }
  }

  /** Status of a clearance against the threshold: below (red), within 2x (amber) or clear. */
  static level(mm: number | null | undefined, thr: number): 'bad' | 'near' | 'ok' | 'none' {
    if (mm == null || !isFinite(mm)) return 'none';
    return mm < thr ? 'bad' : mm < 2 * thr ? 'near' : 'ok';
  }

  drawClearance() {
    disposeChildren(this.clrLines);
    const c = store.get().clearance;
    if (!c || store.get().bottom !== 'clearance') { this.vp?.request(); return; }
    for (const r of c.rows) {
      if (r.now.mm == null) continue;
      const lv = Visuals.level(r.now.mm, c.threshold);
      const col = css(lv === 'bad' ? '--clr-bad' : lv === 'near' ? '--clr-near' : '--clr-ok');
      const a = new THREE.Vector3(...r.now.point_a), b = new THREE.Vector3(...r.now.point_b);
      const g = new THREE.BufferGeometry().setFromPoints([a, b]);
      const line = new THREE.Line(g, new THREE.LineBasicMaterial({ color: col, depthTest: false, transparent: true }));
      line.renderOrder = 10;
      this.clrLines.add(line);
      for (const p of [a, b]) {
        const dot = new THREE.Mesh(DOT, new THREE.MeshBasicMaterial({ color: col, depthTest: false }));
        dot.position.copy(p); dot.renderOrder = 10;
        this.clrLines.add(dot);
      }
    }
    this.vp?.request();
  }

  focusPair(pair: string) {
    const c = store.get().clearance;
    if (c && !c.pairs.some((p) => p.join('~') === pair)) {
      const [a, b] = pair.split('~');
      if (c.items.some((i) => i.name === a) && c.items.some((i) => i.name === b)) this.setPairs([...c.pairs, [a, b]]);
    }
  }

  // ------------------------------------------------------------------ pose changes
  private poseChanged(c: Corner) {
    const s = store.get();
    if (s.colourBy === 'force' || s.bottom === 'forces') {
      if (this.forceTimer !== null) clearTimeout(this.forceTimer);
      this.forceTimer = window.setTimeout(() => { this.forceTimer = null; void this.fetchForces(); }, s.dragging ? 120 : 30);
    }
    if (s.clearance && s.clearance.corner === c && s.bottom === 'clearance') void this.measureClearance(false);
    if (s.section.on) this.vp?.setSection(true);
  }

  // ------------------------------------------------------------------ measuring tool
  setMeasureMode(m: Measurement['type'] | null) {
    this.pending = [];
    store.set({ measureMode: m, message: m ? `${MEASURE_LABEL[m]}: pick ${NEEDS[m] === 4 ? 'two links' : NEEDS[m] === 3 ? 'a point, then a link or two points for the line' : NEEDS[m] === 2 ? 'two points' : 'a point'} (hardpoints and CAD vertices snap)` : 'Ready' });
    if (this.vp) this.vp.pickCad = !!m;
  }

  /** A click in measure mode; true when it was used. */
  measureClick(h: PickHit | null): boolean {
    const mode = store.get().measureMode;
    if (!mode) return false;
    if (!h) return true;
    const refs: MeasureRef[] = [];
    if (h.kind === 'point' && h.key) refs.push({ kind: 'point', corner: h.corner, key: h.key });
    else if (h.kind === 'cad' && h.local && h.part !== undefined) refs.push({ kind: 'cad', part: h.part, local: [h.local.x, h.local.y, h.local.z] });
    else if (h.kind === 'link' && h.key && h.key !== 'upright') {
      const [a, b] = h.key.split('-');
      if (mode === 'angle' || (mode === 'p2l' && this.pending.length >= 1)) refs.push({ kind: 'point', corner: h.corner, key: a }, { kind: 'point', corner: h.corner, key: b });
      else {
        // snap to the nearer end of the link
        const pa = this.vp!.pointWorld(h.corner, a), pb = this.vp!.pointWorld(h.corner, b);
        const k = pa && pb && pa.distanceTo(h.point) > pb.distanceTo(h.point) ? b : a;
        refs.push({ kind: 'point', corner: h.corner, key: k });
      }
    } else if (h.kind === 'wheel') refs.push({ kind: 'point', corner: h.corner, key: 'WC' });
    if (!refs.length) return true;
    this.pending.push(...refs);
    if (this.pending.length >= NEEDS[mode]) {
      const m: Measurement = { id: this.nextId++, type: mode, refs: this.pending.slice(0, NEEDS[mode]) };
      this.pending = [];
      store.set((s) => ({ measurements: [...s.measurements, m], message: `${MEASURE_LABEL[mode]}: ${this.valueText(m)}` }));
      this.vp?.request();
    }
    return true;
  }

  removeMeasurement(id: number) {
    store.set((s) => ({ measurements: s.measurements.filter((m) => m.id !== id) }));
    this.vp?.request();
  }

  private world(r: MeasureRef): THREE.Vector3 | null {
    if (!this.vp) return null;
    if (r.kind === 'point') return this.vp.pointWorld(r.corner, r.key);
    if (r.kind === 'cad') return this.vp.cad.worldOf(r.part, new THREE.Vector3(...r.local));
    return new THREE.Vector3(...r.xyz);
  }

  /** Value of a measurement at the current pose (mm or deg). */
  value(m: Measurement): number | null {
    const P = m.refs.map((r) => this.world(r));
    if (P.some((p) => !p)) return null;
    const p = P as THREE.Vector3[];
    if (m.type === 'p2p') return p[0].distanceTo(p[1]);
    if (m.type === 'ground') return p[0].z;          // the ground plane is z = 0 in the world (roll included)
    if (m.type === 'p2l') {
      const d = p[2].clone().sub(p[1]).normalize();
      const v = p[0].clone().sub(p[1]);
      return v.sub(d.multiplyScalar(v.dot(d))).length();
    }
    const d1 = p[1].clone().sub(p[0]).normalize(), d2 = p[3].clone().sub(p[2]).normalize();
    return Math.acos(Math.max(-1, Math.min(1, d1.dot(d2)))) * 180 / Math.PI;
  }

  valueText(m: Measurement): string {
    const v = this.value(m);
    return v === null ? '-' : m.type === 'angle' ? `${v.toFixed(2)} deg` : `${v.toFixed(2)} mm`;
  }

  refText(r: MeasureRef): string {
    if (r.kind === 'point') return `${r.corner} ${r.key}`;
    if (r.kind === 'cad') return `${store.get().cad?.parts[r.part]?.display ?? 'part'} vertex`;
    return 'point';
  }

  // ------------------------------------------------------------------ per frame: lines and labels
  onFrame() {
    if (!this.vp || !this.host) return;
    const s = store.get();
    const seen = new Set<string>();
    // measurements: lines in the world, labels in the DOM
    disposeChildren(this.measureLines);
    const mcol = css('--measure');
    for (const m of s.measurements) {
      const P = m.refs.map((r) => this.world(r));
      if (P.some((p) => !p)) continue;
      const p = P as THREE.Vector3[];
      let seg: THREE.Vector3[];
      let anchor: THREE.Vector3;
      if (m.type === 'p2p') { seg = [p[0], p[1]]; anchor = p[0].clone().lerp(p[1], 0.5); }
      else if (m.type === 'ground') { const g = p[0].clone().setZ(0); seg = [p[0], g]; anchor = p[0].clone().lerp(g, 0.5); }
      else if (m.type === 'p2l') {
        const d = p[2].clone().sub(p[1]).normalize();
        const foot = p[1].clone().addScaledVector(d, p[0].clone().sub(p[1]).dot(d));
        seg = [p[0], foot, p[1], p[2], foot, p[1]]; anchor = p[0].clone().lerp(foot, 0.5);
      } else { seg = [p[0], p[1], p[2], p[3]]; anchor = p[0].clone().lerp(p[1], 0.5).lerp(p[2].clone().lerp(p[3], 0.5), 0.5); }
      const pts = m.type === 'p2l' ? [seg[0], seg[1], seg[2], seg[3]] : seg;
      const g = new THREE.BufferGeometry().setFromPoints(pts);
      const line = new THREE.LineSegments(g, new THREE.LineDashedMaterial({ color: mcol, dashSize: 6, gapSize: 4, depthTest: false }));
      line.computeLineDistances();
      line.renderOrder = 11;
      this.measureLines.add(line);
      const k = `m${m.id}`;
      seen.add(k);
      this.label(k, anchor, `${this.valueText(m)}`, 'mlabel', m.id);
    }
    // clearance values next to their dimension lines
    const c = s.clearance;
    if (c && s.bottom === 'clearance') for (const r of c.rows) {
      if (r.now.mm == null) continue;
      const a = new THREE.Vector3(...r.now.point_a), b = new THREE.Vector3(...r.now.point_b);
      const mid = a.lerp(b, 0.5).applyMatrix4(this.vp.car.matrixWorld);
      const k = `c${r.pair}`;
      seen.add(k);
      const lv = Visuals.level(r.now.mm, c.threshold);
      this.label(k, mid, `${r.now.mm.toFixed(1)} mm`, `clabel ${lv}`, undefined, r.pair);
    }
    for (const [k, el] of this.labels) if (!seen.has(k)) { el.remove(); this.labels.delete(k); }
  }

  private label(k: string, world: THREE.Vector3, text: string, cls: string, id?: number, pair?: string) {
    let el = this.labels.get(k);
    if (!el) {
      el = document.createElement('div');
      this.host!.appendChild(el);
      this.labels.set(k, el);
    }
    el.className = `olabel num ${cls}`;
    if (id !== undefined) el.dataset.testid = `measure-label-${id}`;
    if (pair) el.dataset.pair = pair;
    if (el.textContent !== text) el.textContent = text;
    const q = this.vp!.toScreen(world);
    el.style.transform = `translate(${q.x + 6}px, ${q.y - 18}px)`;
  }

  // ------------------------------------------------------------------ section
  setSection(on: boolean, axis?: SectionAxis, offset?: number) {
    const cur = store.get().section;
    const a = axis ?? cur.axis;
    let off = offset ?? cur.offset;
    if (axis && axis !== cur.axis && offset === undefined) off = 0;
    store.set({ section: { on, axis: a, offset: off } });
    this.vp?.setSection(on, a, off);
  }

  sectionRange(axis: SectionAxis): [number, number] {
    const b = this.vp?.bodyBox();
    return b ? sectionRange(axis, b) : [-2000, 2000];
  }

  // ------------------------------------------------------------------ export
  private download(blob: Blob, name: string) {
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url; a.download = name;
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10_000);
  }

  async snapshot() {
    if (!this.vp) return;
    const blob = await this.vp.snapshot(2);
    this.download(blob, `${(store.get().model?.name ?? 'suspkin').replace(/[^\w.-]+/g, '_')}-view@2x.png`);
    store.set({ message: 'Saved a PNG snapshot at 2x' });
  }

  private recorder: MediaRecorder | null = null;

  /** Record a bump, roll or steer sweep (or, with 'animation', whatever moves until stopped) to WebM. */
  /** Sweep frames per direction (a sweep video is there and back: 2 x this + 1 frames at 30 fps). */
  recordFrames = 90;

  /** Record a bump, roll or steer sweep to WebM at a fixed 30 fps (each frame drawn, then encoded with its own
   *  timestamp: the video lasts frames / 30 s however slowly the machine draws), or, with 'animation', whatever
   *  moves until Stop recording (real time, MediaRecorder). */
  async record(kind: 'bump' | 'roll' | 'steer' | 'animation') {
    if (!this.vp) return;
    if (this.recorder) { this.recorder.stop(); return; }
    const name = (store.get().model?.name ?? 'suspkin').replace(/[^\w.-]+/g, '_');
    if (kind !== 'animation') {
      store.set({ recording: kind, message: `Recording the ${kind} sweep…` });
      try {
        await this.prepareSweep(kind);
        const rec = await fixedRateRecorder(this.vp.renderer.domElement, 30);
        await this.sweep(kind, async () => { this.vp!.renderNow(); await rec.frame(); });
        const blob = await rec.finish();
        (window as any).__lastVideo = { size: blob.size, type: blob.type, kind, frames: rec.frames, method: rec.method,
          durationMs: rec.frames * 1000 / 30 };
        this.download(blob, `${name}-${kind}.webm`);
        store.set({ recording: null, message: `Saved the ${kind} video (${rec.frames} frames, ${(rec.frames / 30).toFixed(1)} s, ${(blob.size / 1e6).toFixed(1)} MB WebM)` });
      } catch (e: any) {
        store.set({ recording: null, message: `Video not saved: ${e.message}` });
      }
      return;
    }
    const canvas = this.vp.renderer.domElement;
    const stream = (canvas as any).captureStream(30) as MediaStream;
    const mime = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'].find((m) => MediaRecorder.isTypeSupported(m)) ?? 'video/webm';
    const rec = new MediaRecorder(stream, { mimeType: mime, videoBitsPerSecond: 8_000_000 });
    const chunks: Blob[] = [];
    rec.ondataavailable = (e) => { if (e.data.size) chunks.push(e.data); };
    const done = new Promise<void>((res) => { rec.onstop = () => res(); });
    this.recorder = rec;
    store.set({ recording: kind, message: 'Recording: play or drag, then press Stop recording' });
    rec.start(200);
    await done;
    this.recorder = null;
    stream.getTracks().forEach((t) => t.stop());
    const blob = new Blob(chunks, { type: 'video/webm' });
    (window as any).__lastVideo = { size: blob.size, type: blob.type, kind, method: 'MediaRecorder' };
    this.download(blob, `${name}-${kind}.webm`);
    store.set({ recording: null, message: `Saved the ${kind} video (${(blob.size / 1e6).toFixed(1)} MB WebM)` });
  }

  /** The precomputed table of the sweep, so every frame is an interpolated engine pose (no waiting on solves). */
  private async prepareSweep(kind: 'bump' | 'roll' | 'steer') {
    const s = store.get();
    if (kind === 'bump') await kin.bumpTable(s.active);
    else if (kind === 'roll') await kin.rollTable();
    else await Promise.all((['FL', 'FR'] as Corner[]).map((c) => kin.rackTable('front', Math.round(s.bump[c] * 1e6) / 1e6)));
  }

  /** Drive one sweep there and back over its range, ``frame`` after each pose; then back to zero, exactly. */
  private async sweep(kind: 'bump' | 'roll' | 'steer', frame: () => Promise<void>) {
    const s = store.get();
    const c = s.active;
    const R = kind === 'bump' ? kin.travel() : kind === 'roll' ? kin.rollRange() - 1 : kin.rackRange();
    const [lo, hi] = kind === 'bump' ? kin.designRange(c) : [-R, R];
    const set = (x: number) => (kind === 'bump' ? kin.setBump(c, x, true) : kind === 'roll' ? kin.setRoll(x, true) : kin.setRack(x, true));
    if (kind === 'roll') store.set({ motion: 'roll' });
    const n = Math.max(2, Math.round(this.recordFrames));
    for (let i = 0; i <= n * 2; i++) {
      const u = i <= n ? i / n : 2 - i / n;
      set(lo + (hi - lo) * u);
      await frame();
    }
    set(0);
    if (kind === 'bump') await kin.exact(c);
    else if (kind === 'roll') kin.setRoll(0, false);
    else kin.setRack(0, false);
  }

  mirrorSide(c: Corner) { return SIDE_OF[c] === 'right'; }
}

export const visuals = new Visuals();
(window as any).__visuals = visuals;
(window as any).__webm = webm;                 // the WebM writer, for tests
export { Visuals };
export type { Vec3 };
(window as any).__THREE = THREE;
(window as any).__forceColor = forceColor;
(window as any).__cadOptions = cadOptions;
