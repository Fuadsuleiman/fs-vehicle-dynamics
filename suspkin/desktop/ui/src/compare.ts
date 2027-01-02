// Compare designs: the open car (A, with its unsaved edits) against a second car or a saved version (B). The engine
// computes every number (suspkin/app/compare.py); this module keeps B's model and the comparison, and gives B's
// design points for the ghost drawn in the 3D and 2D views.
import { useEffect, useState } from 'preact/hooks';
import { api, onApiPost } from './api';
import { AXLE_OF, store, type Corner, type Model, type Points } from './store';

export type CmpRow = { axle: string; key: string; label: string; unit: string; decimals: number; a: number | null; b: number | null; d: number | null };
export type CmpTravel = { axle: string; key: string; label: string; unit: string; decimals: number; a_rebound: number | null; a_bump: number | null;
  b_rebound: number | null; b_bump: number | null; a_change: number | null; b_change: number | null; d_change: number | null; d_max: number | null };
export type CmpDiff = {
  a: { name: string; edited: boolean }; b: { name: string; path: string };
  hardpoints: { axle: string; key: string; a: number[] | null; b: number[] | null; d: number[] | null; dist: number | null; changed: boolean; only: string | null }[];
  /** wheelbase (numbers) and each axle's origin offset (x, y, z), body frame, mm */
  layout?: { axle: string; key: string; label: string; a: number | number[] | null; b: number | number[] | null; d: number | number[] | null; changed: boolean }[];
  results: { design: CmpRow[]; travel: CmpTravel[]; travel_mm: [number, number] };
  curves: { a: Record<string, Record<string, (number | null)[]>>; b: Record<string, Record<string, (number | null)[]>> };
  checks?: { fixed: any[]; new: any[]; unchanged: any[]; counts: any; preset: string };
};
export type CmpState = { model: Model | null; diff: CmpDiff | null; busy: boolean; error: string; changedOnly: boolean };

type L = () => void;
class CmpStore {
  s: CmpState = { model: null, diff: null, busy: false, error: '', changedOnly: true };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<CmpState>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const cmp = new CmpStore();
(window as any).__cmp = cmp;

export function useCmp<T>(sel: (s: CmpState) => T): T {
  const [v, setV] = useState(() => sel(cmp.get()));
  useEffect(() => { const l = () => { const n = sel(cmp.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = cmp.sub(l); l(); return un; }, []);
  return v;
}

const listeners = new Set<(m: Model | null) => void>();
/** Called when the compared design opens or closes (the viewport draws its ghost); returns the unsubscribe. */
export function onCompareModel(l: (m: Model | null) => void): () => void { listeners.add(l); return () => { listeners.delete(l); }; }

// every request carries a number: an answer older than the newest request is dropped
let seq = 0;

export const cmpApi = {
  async open(req: { path?: string; example?: string; front?: string; rear?: string; setup?: string }) {
    const my = ++seq;
    cmp.set({ busy: true, error: '' });
    try {
      const model = await api<Model>('/api/compare/open', req);
      if (my !== seq) return;
      cmp.set({ model, diff: null });
      listeners.forEach((l) => l(model));
      store.set({ compareDialog: false, bottom: 'compare' as any });
      await cmpApi.refresh();
    } catch (e: any) { if (my === seq) cmp.set({ error: e.message }); } finally { if (my === seq) cmp.set({ busy: false }); }
  },
  /** Re-run the comparison (after an edit of A, another car opened as A, or a new preset). */
  async refresh() {
    if (!cmp.get().model) return;
    const my = ++seq;
    cmp.set({ busy: true, error: '' });
    try {
      const diff = await api<CmpDiff>('/api/compare/diff', { preset: store.get().preset });
      if (my === seq) cmp.set({ diff });
    } catch (e: any) { if (my === seq) cmp.set({ error: e.message }); } finally { if (my === seq) cmp.set({ busy: false }); }
  },
  async close() {
    ++seq;
    await api('/api/compare/close', {}).catch(() => null);
    cmp.set({ model: null, diff: null, error: '' });
    listeners.forEach((l) => l(null));
  },
};

/** B's design-pose points of a corner in the body frame (mm), right corners mirrored (as the viewport draws A). */
export function ghostPoints(m: Model, c: Corner): Points {
  const ax = m.axles[AXLE_OF[c]];
  const mirror = c[1] === 'R';
  const out: Points = {};
  for (const [k, p] of Object.entries(ax.points)) out[k] = [p.xyz[0] + ax.offset[0], (mirror ? -1 : 1) * p.xyz[1], p.xyz[2] + ax.offset[2]];
  return out;
}

// A changes (an edit, another car opened as A, a save that reopens it): the comparison follows
let tmr: any = 0;
onApiPost((p) => {
  if (!/^\/api\/(edit|open|save|alignment|car_data)$/.test(p) || !cmp.get().model) return;
  cmp.set({ diff: null });
  clearTimeout(tmr); tmr = setTimeout(() => void cmpApi.refresh(), 300);
});
