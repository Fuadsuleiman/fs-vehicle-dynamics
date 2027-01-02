// Ride height and ground clearance (suspkin/server/ground.py, docs/clearance.md). The engine computes every number:
// the static heights, the worst case over the travel limits, the load cases and the FS Rules checks. This module keeps
// the panel's state, draws the clearance points in the 3D view (body frame, coloured by their worst check), shows a
// worst-case pose with the ground under it, and picks a point from a CAD vertex of a STEP car.
import * as THREE from 'three';
import { useEffect, useState } from 'preact/hooks';
import { api, EngineDown } from './api';
import { adoptModel, align } from './align';
import { kin } from './kin';
import { store, type Corner } from './store';
import type { PickHit, Viewport } from './viewport/scene';

export type GPoint = { id: string; name: string; kind: string; xyz: [number, number, number] | null; ride_height?: string;
  source?: string; default: boolean; kind_text: string; where: string; aero: boolean };
export type GCheck = { id: string; severity: 'error' | 'warning' | 'ok' | 'info'; rule: string; point: string | null;
  condition: string; value_mm: number; limit_mm: number; text: string };
export type GRow = { point: string; name: string; kind: string; static: number | null; heights: Record<string, number | null>;
  min_mm: number | null; min_condition: string; min_label: string; combo: string;
  heights_rigid: Record<string, number | null>; min_rigid_mm: number | null; no_driver: number | null };
export type GLoad = { case: string; label: string; ok: boolean; motion: Record<string, number>; heights: Record<string, number | null>;
  lines: string[]; notes: string[]; message: string; assumed: string; loads_N: Record<string, number> };
export type GState = {
  points: GPoint[]; margin_mm: number; head_restraint_x_mm: number | null; static: Record<string, number | null>;
  ride_height: Record<'front' | 'rear', { point: string | null; name: string | null; mm: number | null }>;
  car_data: { values: Record<string, number>; sources: Record<string, string>; assumed: string[] };
  notes: string[]; rules_note: string; conditions: { id: string; label: string; state: string }[];
  envelope?: { rows: GRow[]; overall: { point: string; name: string; condition: string; label: string; mm: number; combo_text?: string } | null;
    checks: GCheck[]; travel: Record<'front' | 'rear', { bump_mm: number; rebound_mm: number; bump_text: string; rebound_text: string; known: boolean }>;
    notes: string[]; tyre: { on: boolean; k_N_per_mm: number; source: string };
    assumed: string[]; assumed_text: string; stop_missing: Record<string, boolean>; no_driver_text: string };
  loads?: GLoad[]; has_loads: boolean; tyre: boolean; generation: number; summary: string; kinds: Record<string, string>; cad: boolean;
};
type View = { label: string; heights: Record<string, number | null>; key: string } | null;
type S = { state: GState | null; busy: boolean; error: string; view: View; picking: { id: string; lowest: boolean } | null;
  tyre: boolean; message: string };

type L = () => void;
class GroundStore {
  s: S = { state: null, busy: false, error: '', view: null, picking: null, tyre: true, message: '' };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<S>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const ground = new GroundStore();
(window as any).__ground = ground;

export function useGround<T>(sel: (s: S) => T): T {
  const [v, setV] = useState(() => sel(ground.get()));
  useEffect(() => { const l = () => { const n = sel(ground.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = ground.sub(l); l(); return un; }, []);
  return v;
}

/** The worst severity of a point's checks: 'bad' (red), 'near' (amber) or 'ok'. */
export function pointLevel(st: GState | null, id: string): 'bad' | 'near' | 'ok' | 'none' {
  const cs = (st?.envelope?.checks ?? []).filter((c) => c.point === id);
  if (!cs.length) return 'none';
  if (cs.some((c) => c.severity === 'error')) return 'bad';
  if (cs.some((c) => c.severity === 'warning')) return 'near';
  return 'ok';
}

/** A height's level against the margin: at or below the ground red, under the margin amber. */
export function heightLevel(v: number | null | undefined, margin: number): 'bad' | 'near' | 'ok' | 'none' {
  if (v === null || v === undefined || !isFinite(v)) return 'none';
  return v <= 0 ? 'bad' : v < margin ? 'near' : 'ok';
}

function css(name: string): THREE.Color {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888888';
  return new THREE.Color(v.slice(0, 7));
}

class GroundOverlay {
  vp: Viewport | null = null;
  host: HTMLElement | null = null;
  group = new THREE.Group();
  labels = new Map<string, HTMLDivElement>();
  private geom = new THREE.SphereGeometry(7, 16, 12);

  attach(vp: Viewport, host: HTMLElement) {
    this.vp = vp; this.host = host;
    vp.carOverlay.add(this.group);
    ground.sub(() => this.rebuild());
    store.sub(() => { const on = store.get().bottom === 'ground' || store.get().bottom === 'alignment'; if (on !== this.shown) this.rebuild(); });
  }

  private shown = false;

  rebuild() {
    if (!this.vp) return;
    for (const o of [...this.group.children]) ((o as THREE.Mesh).material as THREE.Material).dispose();
    this.group.clear();
    const st = ground.get().state;
    const b = store.get().bottom;
    this.shown = b === 'ground' || b === 'alignment';
    if (st && this.shown) for (const p of st.points) {
      if (!p.xyz) continue;
      const lv = pointLevel(st, p.id);
      const col = css(lv === 'bad' ? '--clr-bad' : lv === 'near' ? '--clr-near' : '--measure');
      const m = new THREE.Mesh(this.geom, new THREE.MeshStandardMaterial({ color: col, roughness: 0.5, depthTest: false, transparent: true, opacity: 0.95 }));
      m.position.set(p.xyz[0], p.xyz[1], p.xyz[2]);
      m.renderOrder = 12;
      m.userData = { ground: p.id };
      this.group.add(m);
    }
    this.vp.request();
  }

  /** Per frame: a label beside every point with its height above the ground in the view (the engine's in a
   *  worst-case pose, else the drawn pose's: the ground is z = 0 in the world). */
  onFrame() {
    if (!this.vp || !this.host) return;
    const st = ground.get().state;
    const view = ground.get().view;
    const seen = new Set<string>();
    if (st && this.shown) for (const m of this.group.children) {
      const id = m.userData.ground as string;
      const p = st.points.find((q) => q.id === id);
      if (!p) continue;
      const w = m.position.clone().applyMatrix4(this.vp.car.matrixWorld);
      const h = view ? view.heights[id] ?? null : w.z;
      const lv = heightLevel(h, st.margin_mm);
      let el = this.labels.get(id);
      if (!el) { el = document.createElement('div'); this.host.appendChild(el); this.labels.set(id, el); }
      el.className = `olabel num glabel clabel ${lv === 'bad' ? 'bad' : lv === 'near' ? 'near' : 'ok'}`;
      el.dataset.testid = `ground-label-${id}`;
      const t = `${p.name}: ${h === null ? '-' : h.toFixed(1)} mm`;
      if (el.textContent !== t) el.textContent = t;
      const q = this.vp.toScreen(w);
      el.style.transform = `translate(${q.x + 8}px, ${q.y - 8}px)`;
      seen.add(id);
    }
    for (const [k, el] of this.labels) if (!seen.has(k)) { el.remove(); this.labels.delete(k); }
  }
}
export const groundOverlay = new GroundOverlay();

export const groundApi = {
  async load(loads = false) {
    if (!store.get().model) return;
    try {
      const st = loads ? await api<GState>('/api/ground', { action: 'analyse', loads: true, tyre: ground.get().tyre })
        : await api<GState>('/api/ground', { action: 'analyse', loads: false, tyre: ground.get().tyre });
      ground.set({ state: st, error: '' });
    } catch (e: any) { if (!(e instanceof EngineDown)) ground.set({ error: e.message }); }
  },
  async analyseLoads() {
    ground.set({ busy: true, error: '' });
    try { await groundApi.load(true); } finally { ground.set({ busy: false }); }
  },
  async setTyre(on: boolean) { ground.set({ tyre: on }); await groundApi.load(!!ground.get().state?.has_loads); },
  /** Change points (``suspkin.ground.spec.apply_changes``); true when taken. */
  async points(changes: Record<string, any>, message = ''): Promise<boolean> {
    ground.set({ busy: true, error: '' });
    try {
      const r = await api<GState & { before: any; block: any }>('/api/ground', { action: 'points', tyre: ground.get().tyre, ...changes });
      ground.set({ state: r, message });
      store.set({ message: message || 'Ground clearance points changed (File, Save writes them into the project)' });
      return true;
    } catch (e: any) {
      if (!(e instanceof EngineDown)) ground.set({ error: e.message });
      return false;
    } finally { ground.set({ busy: false }); }
  },
  async showPose(body: { condition?: string; case?: string }) {
    ground.set({ busy: true, error: '' });
    try {
      const p = await api<any>('/api/ground', { action: 'pose', tyre: ground.get().tyre, ...body });
      ground.set({ view: { label: p.label, heights: p.heights, key: body.condition ?? body.case ?? '' } });
      kin.showPose(p);
      store.set({ message: `Showing: ${p.label}` });
    } catch (e: any) { if (!(e instanceof EngineDown)) ground.set({ error: e.message }); } finally { ground.set({ busy: false }); }
  },
  back() {
    if (!ground.get().view) return;
    ground.set({ view: null });
    kin.leavePose();
  },
  startPick(id: string, lowest: boolean) {
    ground.set({ picking: { id, lowest } });
    if (kin.vp) kin.vp.pickCad = true;
    store.set({ message: lowest ? 'Click a CAD part: its lowest vertex becomes the point (Esc to stop)' : 'Click a CAD vertex for the point (Esc to stop)' });
  },
  stopPick() {
    ground.set({ picking: null });
    if (kin.vp && !store.get().measureMode) kin.vp.pickCad = false;
  },
  /** A click while picking; true when it was used. */
  pickClick(h: PickHit | null): boolean {
    const pk = ground.get().picking;
    if (!pk) return false;
    if (!h || h.kind !== 'cad' || h.part === undefined || !h.local) {
      store.set({ message: 'Click a CAD part (a clearance point is picked from the STEP parts)' });
      return true;
    }
    void (async () => {
      try {
        const r = await api<any>('/api/ground', { action: 'pick', part: h.part, xyz: [h.local!.x, h.local!.y, h.local!.z], lowest: pk.lowest });
        groundApi.stopPick();
        const ok = await groundApi.points({ points: [{ id: pk.id, xyz: r.xyz, source: r.source }] },
          `${r.source}: ${r.xyz.map((x: number) => x.toFixed(1)).join(', ')} mm`);
        if (ok && r.warning) ground.set({ error: r.warning });
      } catch (e: any) { if (!(e instanceof EngineDown)) ground.set({ error: e.message }); groundApi.stopPick(); }
    })();
    return true;
  },
  /** The ride height at an axle's floor point typed as a target: the rod turns are solved (undoable). */
  async target(axle: 'front' | 'rear', mm: number) {
    ground.set({ busy: true, error: '' });
    align.set({ busy: true, error: '' });
    try {
      const r = await api<any>('/api/ground', { action: 'target', axle, mm });
      align.set({ state: r.alignment, solved: r.solved && Object.keys(r.solved).length ? r.solved : null });
      store.set((st) => ({ undo: [...st.undo, { kind: 'alignment', before: r.before, after: r.block } as any], redo: [] }));
      await adoptModel(r.model);
      ground.set({ state: r.ground });
      const g = r.solved?.garage?.rod_turns ? ` (rod ${r.solved.garage.rod_turns})` : '';
      store.set({ message: `${axle === 'front' ? 'Front' : 'Rear'} ride height ${r.achieved_mm.toFixed(2)} mm at ${r.ground.ride_height[axle].name}${g}; ${r.note}` });
    } catch (e: any) {
      if (!(e instanceof EngineDown)) { ground.set({ error: e.message }); align.set({ error: e.message }); }
    } finally { ground.set({ busy: false }); align.set({ busy: false }); }
  },
};
(window as any).__groundApi = groundApi;

// a car opened: the panel follows; a rebuilt car (alignment, car data, an edit) is analysed again
kin.openListeners.add(() => { ground.set({ state: null, view: null, picking: null, error: '' }); void groundApi.load(); });
store.sub(() => {
  const m = store.get().model;
  const st = ground.get().state;
  if (m && st && st.generation !== m.generation && !ground.get().busy) {
    ground.set({ state: { ...st, generation: m.generation } });
    void groundApi.load(!!st.has_loads);
  }
});
kin.poseLeftListeners.add(() => ground.set({ view: null }));
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && ground.get().picking) groundApi.stopPick();
});
export type { Corner };
