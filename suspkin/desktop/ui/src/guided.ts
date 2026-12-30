// Guided entry (File, New car step by step…): the state of the screen and its calls to the engine
// (server/guided.py). The engine holds the steps and keeps them on disk after every one; this module holds what
// the screen shows.
import { useEffect, useState } from 'preact/hooks';
import { api, EngineDown } from './api';
import { store } from './store';
import type { WbOptions } from './workbook';

export type GStep = { n: number; id: string; kind: 'text' | 'number' | 'choice' | 'point' | 'xyz'; group: string; label: string; unit: string;
  required: boolean; value: any; status: 'todo' | 'done' | 'skipped'; key?: string; sheet?: string; family?: string; warnings: string[] };
export type GTwo = { front: number[]; side: number[]; mm?: number[] };
export type GPicture = { key: string;
  reference: null | { points: Record<string, GTwo>; members: { name: string; family: string; keys: string[]; w: number; soft: boolean; lines: [GTwo, GTwo][] }[] };
  own: { points: Record<string, GTwo>; lines: [string, string][] } };
export type GCurrent = Omit<GStep, 'n'> & { why: string; meaning?: string; choices: string[]; side?: string; axle?: string; picture: GPicture | null };
export type GState = { active: boolean; waiting?: { name: string; done: number; total: number; when: string } | null; at?: number; total?: number;
  steps?: GStep[]; groups?: { name: string; first: number; total: number; done: number; skipped: number }[]; current?: GCurrent | null;
  config?: { units: string; units_words: string; forward: string; up: string; mirror: boolean; axes: Record<string, string>; front: string; rear: string };
  progress?: { done: number; skipped: number; warnings: number }; car?: string; missing_required?: string[]; can_finish?: boolean };
export type GOptions = WbOptions & { waiting: GState['waiting']; active: boolean };

export type GScreen = { open: boolean; st: GState; options: GOptions | null; busy: string; error: string };

type L = () => void;
class GStore {
  s: GScreen = { open: false, st: { active: false }, options: null, busy: '', error: '' };
  private ls = new Set<L>();
  get() { return this.s; }
  set(p: Partial<GScreen>) { this.s = { ...this.s, ...p }; this.ls.forEach((l) => l()); }
  sub(l: L) { this.ls.add(l); return () => { this.ls.delete(l); }; }
}
export const guided = new GStore();
(window as any).__guided = guided;

export function useGuided<T>(sel: (s: GScreen) => T): T {
  const [v, setV] = useState(() => sel(guided.get()));
  useEffect(() => { const l = () => { const n = sel(guided.get()); setV((o) => (Object.is(o, n) ? o : n)); }; const un = guided.sub(l); l(); return un; }, []);
  return v;
}

// one call at a time, in order: a fast typist's Enter, Enter, Enter is three steps, never one lost
let chain: Promise<unknown> = Promise.resolve();
function run<T>(what: string, fn: () => Promise<T>): Promise<T | null> {
  guided.set({ busy: what, error: '' });
  const p = chain.then(async () => {
    try { return await fn(); } catch (e: any) {
      guided.set({ error: e instanceof EngineDown ? 'The engine is not answering.' : e.message || String(e) });
      return null;
    } finally { guided.set({ busy: '' }); }
  });
  chain = p.catch(() => null);
  return p;
}

export const guidedApi = {
  /** Open the screen: the entry in hand when there is one, else the first page with its choices. */
  async open() {
    guided.set({ open: true, error: '' });
    store.set({ start: false, openDialog: false });
    try {
      const [options, st] = await Promise.all([api<GOptions>('/api/guided/options'), api<GState>('/api/guided/state')]);
      guided.set({ options, st });
    } catch (e: any) { guided.set({ error: e.message || String(e) }); }
  },
  close() { guided.set({ open: false }); },
  async start(body: any) { const st = await run('Starting', () => api<GState>('/api/guided/start', body)); if (st) guided.set({ st }); return st; },
  /** Fill a row and go on. `stay: 'warned'` stays on the row when its value draws a warning (one call: a click
   *  on another row right after Enter is then never undone by a second call going on to the next row). */
  async set(id: string, value: any, stay: boolean | 'warned' = false) {
    const st = await run('', () => api<GState>('/api/guided/set', { id, value, stay }));
    if (st) guided.set({ st });
    return st;
  },
  async goto(at: number) { const st = await run('', () => api<GState>('/api/guided/goto', { at })); if (st) guided.set({ st }); return st; },
  async discard() {
    const st = await run('Discarding', () => api<GState>('/api/guided/discard', {}));
    if (st) { guided.set({ st }); try { guided.set({ options: await api<GOptions>('/api/guided/options') }); } catch { /* shown on the next open */ } }
  },
  /** Write the workbook of what was entered and hand it to the workbook import's check and save step. */
  async finish(path: string, overwrite = false): Promise<any> {
    return run('Writing the workbook', () => api<any>('/api/guided/finish', { path, overwrite }));
  },
};
