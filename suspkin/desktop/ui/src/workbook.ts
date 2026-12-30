// The hardpoint workbook (File, New hardpoint workbook… and File, Import hardpoint workbook…): the state of the import
// wizard and its calls to the engine (server/workbook_import.py). The engine reads the workbook, keeps the skips and
// runs the checks; this module holds what the wizard shows.
import { useEffect, useState } from 'preact/hooks';
import { api, EngineDown } from './api';
import { store } from './store';
import type { Issue, Row } from './stepimport';

export type WbRow = Row & { what: string; cell: string };
export type WbCorner = { axle: 'front' | 'rear'; side: 'left' | 'right'; exported: boolean; mirrored: boolean; rows: WbRow[] };
export type WbIssue = Issue & { cell?: string };
export type WbState = { loaded: boolean; path?: string; kind?: 'suspkin' | 'team'; car?: string; topology?: Record<string, any>;
  corners?: Record<string, WbCorner>; summary?: { found: number; missing: number; skipped: number; assumed: number };
  problems?: WbIssue[]; skipped?: Record<string, string[]>; setup?: { key: string; value: any; cell: string }[];
  generated?: Record<string, any> | null; validation?: any; message?: string };
export type WbOptions = { topologies: { value: string; label: string; pictures: boolean; axle: boolean }[];
  layouts: { value: string; label: string }[]; steering: { value: string; label: string }[]; variants: string[];
  units: string[]; axes: string[]; defaults: any };

export type WbWiz = { open: boolean; newOpen: boolean; step: 1 | 2 | 3; st: WbState; busy: string; error: string; corner: string;
  key: string | null; validation: any; done: string };

type L = () => void;
class WbStore {
  s: WbWiz = { open: false, newOpen: false, step: 1, st: { loaded: false }, busy: '', error: '', corner: 'FL', key: null, validation: null, done: '' };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<WbWiz>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const wb = new WbStore();
(window as any).__wb = wb;

export function useWb<T>(sel: (s: WbWiz) => T): T {
  const [v, setV] = useState(() => sel(wb.get()));
  useEffect(() => { const l = () => { const n = sel(wb.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = wb.sub(l); l(); return un; }, []);
  return v;
}

export const XLSX_FILTERS = [{ name: 'Excel workbook', extensions: ['xlsx', 'XLSX'] }];

// one call at a time, in order
let chain: Promise<unknown> = Promise.resolve();
function run<T>(what: string, fn: () => Promise<T>): Promise<T | null> {
  wb.set({ busy: what, error: '' });
  const p = chain.then(async () => {
    try { return await fn(); } catch (e: any) {
      wb.set({ error: e instanceof EngineDown ? 'The engine is not answering.' : e.message || String(e) });
      return null;
    } finally { wb.set({ busy: '' }); }
  });
  chain = p.catch(() => null);
  return p;
}

function adopt(st: WbState) {
  const w = wb.get();
  const corners = Object.keys(st.corners ?? {});
  const corner = corners.includes(w.corner) ? w.corner : corners[0] ?? 'FL';
  wb.set({ st, corner, validation: null });
  if (st.message) store.set({ message: st.message });
}

export const wbApi = {
  options: () => api<WbOptions>('/api/workbook/options'),
  async template(body: any): Promise<any> { return api<any>('/api/workbook/template', body); },
  async open() {
    wb.set({ open: true, error: '', done: '' });
    try { const st = await api<WbState>('/api/workbook/state'); adopt(st); if (!st.loaded) wb.set({ step: 1 }); } catch { /* shown on reading */ }
  },
  close() { wb.set({ open: false }); },
  async load(path: string) {
    const st = await run('Reading the hardpoint workbook', () => api<WbState>('/api/workbook/load', { path }));
    if (st) { adopt(st); wb.set({ key: null }); }
    return st;
  },
  async reload() {
    const st = await run('Reading the workbook again', () => api<WbState>('/api/workbook/reload', {}));
    if (st) { adopt(st); if (wb.get().step === 3) await wbApi.validate(); }
    return st;
  },
  async skip(corner: string, key: string, undo = false) {
    const st = await run(undo ? 'Putting it back' : 'Skipping', () => api<WbState>('/api/workbook/skip', { corner, key, undo }));
    if (st) { adopt(st); if (wb.get().step === 3) await wbApi.validate(); }
    return st;
  },
  async validate() {
    const v = await run('Checking the imported hardpoints', () => api<any>('/api/workbook/validate', {}));
    if (v) wb.set({ validation: v });
    return v;
  },
  async exportOpen(path: string, overwrite = false): Promise<any> {
    wb.set({ busy: 'Writing the hardpoint files and opening the car', error: '' });
    try {
      const out = await api<any>('/api/workbook/export', { path, overwrite });
      wb.set({ busy: '', done: out.path });
      return out;
    } catch (e: any) { wb.set({ busy: '' }); throw e; }
  },
  goTo(g: { step: number; corner?: string | null; key?: string | null }) {
    wb.set({ step: (g.step || 2) as any, ...(g.corner ? { corner: g.corner, key: g.key ?? null } : {}) });
  },
};
