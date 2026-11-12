// Link loads over a simulation run (/api/sim/loads*, suspkin/server/sim_loads.py): the peak table, the member
// channels, the exports, and the force colouring of the replay's links. A small store of its own, so the
// Simulation workspace's store is untouched.
import * as THREE from 'three';
import { api } from '../api';
import { forceColor, niceMax } from '../viewport/forces';
import { sim } from './simapi';
import type { ReplayView } from './replay3d';

export type Peak = { value_N: number; interpolated_N: number; k: number; t: number; distance_m: number; x_m: number; y_m: number;
  load_case: string; exact: boolean; near_toggle: boolean };
export type PeakRow = { channel: string; corner: string; item: string; kind: 'member' | 'pickup'; label: string;
  tension?: Peak | null; compression?: Peak | null; magnitude?: Peak | null };
export type Instant = { k: number; t: number; distance_m: number; load_case: string; governs: string[]; name: string };
export type LoadsDoc = { id: string; available: boolean; message?: string; peaks: PeakRow[]; instants: Instant[]; checks: any;
  member_ends: Record<string, [string, string]>; series: { channel: string; corner: string; item: string; kind: string; label: string }[];
  rainflow: Record<string, { total_cycles: number; max_range_N: number }> };
export type LoadsState = { doc: LoadsDoc | null; id: string | null; t: number[]; ch: Record<string, number[]>; colour: boolean;
  corner: string; view: 'channels' | 'loads'; error: string; loading: boolean };

type L = () => void;
class Store {
  s: LoadsState = { doc: null, id: null, t: [], ch: {}, colour: true, corner: 'FL', view: 'channels', error: '', loading: false };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<LoadsState>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const loads = new Store();
(window as any).__loads = loads;

export const loadsApi = {
  async fetch(id: string) {
    loads.set({ id, doc: null, t: [], ch: {}, loading: true, error: '' });
    try {
      const doc = await api<LoadsDoc>('/api/sim/loads', { id });
      if (loads.get().id !== id) return;
      if (!doc.available) { loads.set({ doc, loading: false }); return; }
      const names = doc.series.filter((s) => s.kind === 'member').map((s) => s.channel)
        .concat(doc.series.filter((s) => s.kind === 'pickup').map((s) => s.channel));
      const c = await api<any>('/api/sim/loads/channels', { id, channels: names });
      if (loads.get().id !== id) return;
      loads.set({ doc, t: c.t, ch: c.channels, loading: false });
    } catch (e: any) { loads.set({ error: e.message, loading: false }); }
  },
  async download(kind: 'fea' | 'rainflow') {
    const id = loads.get().id;
    if (!id) return;
    try {
      const r = await api<any>('/api/sim/loads/export', { id, kind });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([r.text], { type: 'text/csv' }));
      a.download = r.filename;
      document.body.appendChild(a);
      a.click();
      setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
    } catch (e: any) { loads.set({ error: e.message }); }
  },
};

// follow the selected run
let lastSel: string | null = null;
sim.sub(() => {
  const sel = sim.get().selected;
  if (sel !== lastSel) { lastSel = sel; if (sel) void loadsApi.fetch(sel); else loads.set({ id: null, doc: null, t: [], ch: {} }); }
});

/** Value of a channel at time t (linear between samples). */
export function valueAt(name: string, t: number): number | null {
  const s = loads.get();
  const T = s.t, y = s.ch[name];
  if (!y || !T.length) return null;
  if (t <= T[0]) return y[0];
  if (t >= T[T.length - 1]) return y[y.length - 1];
  let lo = 0, hi = T.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (T[m] <= t) lo = m; else hi = m; }
  const u = (t - T[lo]) / (T[hi] - T[lo] || 1);
  return y[lo] + (y[hi] - y[lo]) * u;
}

const CORNERS = ['FL', 'FR', 'RL', 'RR'];

/** The member drawn by a replay link (its two point names), or null. */
function memberOf(doc: LoadsDoc, a: string, b: string): string | null {
  for (const [name, ends] of Object.entries(doc.member_ends)) {
    if ((ends[0] === a && ends[1] === b) || (ends[0] === b && ends[1] === a)) return name;
  }
  return null;
}

/** Symmetric end of the colour scale: the largest |axial force| of the drawn members over the run (1-2-5 rounded). */
export function forceScale(): number {
  const s = loads.get();
  let m = 0;
  if (s.doc?.available) for (const se of s.doc.series) if (se.kind === 'member') for (const v of s.ch[se.channel] ?? []) m = Math.max(m, Math.abs(v));
  return niceMax(m);
}

/** Colour the replay's links by their axial force at time t (the kinematics workspace's force ramp), or restore
 *  the family colours. */
export function colourLinks(view: ReplayView | null, t: number) {
  if (!view) return;
  const s = loads.get();
  const on = s.colour && !!s.doc?.available && s.t.length > 0;
  const scale = on ? forceScale() : 1;
  view.corners.forEach((vis, k) => {
    for (const l of vis.links) {
      const ud = (l.mesh as any).userData;
      if (!on) {
        if (ud.family) { l.mesh.material = ud.family; ud.family = null; }
        continue;
      }
      if (!ud.family) { ud.family = l.mesh.material; ud.force = new THREE.MeshStandardMaterial({ roughness: 0.6, metalness: 0.05 }); }
      l.mesh.material = ud.force;
      const mb = memberOf(s.doc!, l.na, l.nb);
      const v = mb ? valueAt(`link_${mb}_${CORNERS[k]}`, t) : null;
      const mat = ud.force as THREE.MeshStandardMaterial;
      if (v === null) mat.color.copy(new THREE.Color(getComputedStyle(document.documentElement).getPropertyValue('--force-none').trim().slice(0, 7) || '#888888'));
      else forceColor(v, scale, mat.color);
      ud.axial = v;
    }
  });
  (view as any).dirty = true;
}
