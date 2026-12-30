// Alignment: the adjusters and named setups of the open car (suspkin/server/alignment.py). The engine computes every
// number; this module keeps the panel's state, applies an answer to the car (the model is rebuilt on the new
// geometry, so every readout, curve and table follows) and records each change for undo and redo.
import { useEffect, useState } from 'preact/hooks';
import { api, EngineDown } from './api';
import { kin } from './kin';
import { store, type Corner, type Model } from './store';

export type AlignReadouts = Partial<Record<'camber_deg' | 'toe_deg' | 'caster_deg' | 'kpi_deg' | 'ride_height_mm' | 'damper_length_mm', number | null>>;
export type AlignCorner = { axle: 'front' | 'rear'; settings: Record<string, number>; linked: boolean; error: string;
  readouts?: AlignReadouts; baseline?: AlignReadouts; diff?: AlignReadouts; garage: Record<string, string> };
export type AlignState = {
  active: string; setups: Record<string, { note: string; label: string }>;
  adjusters: Record<'front' | 'rear', any>; corners: Record<Corner, AlignCorner>;
  summary: { active: string; label: string; aligned: boolean; unlinked_right: string[]; symmetric: boolean; notes: string[] };
  keys: Record<string, string>; targets: Record<string, string>;
};
type S = { state: AlignState | null; busy: boolean; error: string; solved: any };

type L = () => void;
class AlignStore {
  s: S = { state: null, busy: false, error: '', solved: null };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<S>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const align = new AlignStore();
(window as any).__align = align;

export function useAlign<T>(sel: (s: S) => T): T {
  const [v, setV] = useState(() => sel(align.get()));
  useEffect(() => { const l = () => { const n = sel(align.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = align.sub(l); l(); return un; }, []);
  return v;
}

/** The car after an alignment or car-data change: the model is rebuilt; the pose, roll and selection stay. */
export async function adoptModel(model: Model) {
  const s = store.get();
  const keep = { bump: s.bump, rack: s.rack, roll: s.roll, selection: s.selection };
  kin.tables.clear(); kin.pending.clear(); kin.rollTables.clear(); kin.rollPending.clear();
  (kin as any).gen = model.generation;
  store.set({ model, report: null, ...keep, tablesReady: {} });
  kin.vp?.setModel(model);
  if (keep.roll !== 0) await kin.exactRoll(); else await kin.exactAll();
  kin.precompute();
}

export const alignApi = {
  async load() {
    if (!store.get().model) return;
    try { align.set({ state: await api<AlignState>('/api/alignment'), error: '' }); }
    catch (e: any) { if (!(e instanceof EngineDown)) align.set({ error: e.message }); }
  },
  /** One action (set, solve, unlink, link, reset, select, new, rename, delete, note, adjusters, restore); recorded for
   * undo unless ``record`` is false. True when the engine took it. */
  async act(body: Record<string, any>, record = true, message = ''): Promise<boolean> {
    align.set({ busy: true, error: '' });
    try {
      const r = await api<any>('/api/alignment', body);
      align.set({ state: r.alignment, solved: r.solved && Object.keys(r.solved).length ? r.solved : null });
      if (record) store.set((st) => ({ undo: [...st.undo, { kind: 'alignment', before: r.before, after: r.block } as any], redo: [] }));
      await adoptModel(r.model);
      store.set({ message: r.created ? `The baseline is the CAD geometry: the change went into a new setup, ${r.created}`
        : message || `Alignment: ${r.alignment.summary.label}` });
      return true;
    } catch (e: any) {
      if (!(e instanceof EngineDown)) align.set({ error: e.message });
      return false;
    } finally { align.set({ busy: false }); }
  },
  set(corner: Corner, key: string, value: number) { return alignApi.act({ action: 'set', corner, settings: { [key]: value } }); },
  solve(corner: Corner, target: string, value: number) { return alignApi.act({ action: 'solve', corner, targets: { [target]: value } }); },
  restore(block: any) { return alignApi.act({ action: 'restore', block }, false, 'Alignment change undone'); },
};

// a car opened (or reopened after a save): the panel follows
kin.openListeners.add(() => { align.set({ state: null, solved: null, error: '' }); void alignApi.load(); });
